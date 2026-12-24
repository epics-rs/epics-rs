//! `device(motor,CONSTANT,devMotorSoft,"Soft Channel")` (devSoft.cc,
//! devSoftAux.cc): a motor with no axis. Its moves are puts of DVAL through
//! OUT, its stop a put through STOO; DINP, RDBL and RINP are monitored for
//! the done flag, the readback and the raw position.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard, Weak};
use std::time::Duration;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::background::{CallbackBody, CallbackCell};
use epics_base_rs::runtime::interrupt_accept::{EdgeDone, InterruptGate};
use epics_base_rs::runtime::task::CallbackPriority;
use epics_base_rs::server::database::{AsyncDbHandle, DeviceDoneSource, HeldInstance, RecordBand};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DevicePost, DeviceSupport, IoIntrAction, WriteStart,
};
use epics_base_rs::server::rec_dyn_link::{
    CaType, Io, LinkEvent, LinkHost, LinkSpec, RINGBUFF_PUT_ERROR, RecDynLink,
};
use epics_base_rs::server::recgbl::{EventMask, alarm_status};
use epics_base_rs::server::record::{CommonFields, ParsedLink, Record, ScanType, parse_link_v2};
use epics_base_rs::types::c_cast::{f64_to_i16, f64_to_i32};
use epics_base_rs::types::{EpicsValue, PvString};

use asyn_rs::interfaces::motor::MotorStatus;

use crate::device_state::{SharedDeviceState, StampedStatus, new_shared_state};
use crate::fields::m;
use crate::flags::{MipFlags, MotorCommand, MstaFlags};
use crate::record::MotorRecord;
use crate::trace::MotorTrace;

/// How long a link refused by a full `recDynLink` queue waits.
const ADD_RETRY: Duration = Duration::from_millis(100);

/// C `soft_private.dinp_value`.
#[derive(Clone, Copy, PartialEq)]
enum Dinp {
    /// DINP is 0 in a move of this record.
    SoftMove,
    /// DINP went to 0 with this record at rest: the axis moves on its own.
    HardMove,
    Done,
}

#[derive(Clone, Copy)]
enum Input {
    Dinp,
    Rdbl,
    Rinp,
}

enum Event {
    /// The device layer accepts callbacks: C's `soft_motor_task` after iocInit.
    Open,
    Add(Input),
    Link(Input, u64, LinkEvent),
    /// `callbackRequest(&ptr->callback)`.
    Callback,
    /// The DLY wait of this request is over.
    Settled(u64),
}

/// C `soft_private.callback`, with what it is to do.
struct Callbacks {
    db: AsyncDbHandle,
    record: String,
    inbox: Mutex<VecDeque<Event>>,
}

impl CallbackBody for Callbacks {
    fn run(&self) {
        // Each run of the device takes one event; a later one has its own
        // request.
        let queued = lock(&self.inbox).len();
        for _ in 0..queued {
            self.db.run_io_intr_callback(&self.record);
        }
    }
}

fn request(callbacks: &Weak<CallbackCell<Callbacks>>, event: Event) {
    let Some(callbacks) = callbacks.upgrade() else {
        return;
    };
    let body = callbacks.body();
    if body.db.admits_callback_request() {
        lock(&body.inbox).push_back(event);
        body.db
            .request_callback(CallbackPriority::Medium, &callbacks);
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

fn motor(record: &mut dyn Record) -> Option<&mut MotorRecord> {
    record.as_any_mut()?.downcast_mut()
}

/// The name of a PV link's channel; C monitors no other link.
fn channel(link: &PvString) -> Option<String> {
    match parse_link_v2(link.as_bytes()) {
        ParsedLink::Db(link) => Some(link.pvname().to_string()),
        ParsedLink::Ca(link) => Some(link.pv.to_string()),
        _ => None,
    }
}

/// Stored before the record processes, which a disabled one does not.
fn store_raw_position(rec: &mut MotorRecord, rmp: i32) {
    if rec.pos.rmp != rmp {
        rec.pos.rmp = rmp;
        rec.internal.put_posted |= m::POST_RMP;
    }
}

/// C `struct soft_private`, touched only under the record's lock.
pub(crate) struct SoftMotor {
    record: String,
    db: Option<AsyncDbHandle>,
    band: RecordBand,
    state: SharedDeviceState,
    callbacks: Option<Arc<CallbackCell<Callbacks>>>,
    links: [RecDynLink<()>; 3],
    opened: bool,
    /// The links whose monitor has delivered.
    heard: [bool; 3],
    dinp: Dinp,
    /// Whether a readback has come.
    initialized: bool,
    settle: Option<u64>,
    posts: Vec<DevicePost>,
}

impl SoftMotor {
    pub(crate) const DTYP: &'static str = "Soft Channel";

    pub(crate) fn new() -> Self {
        Self {
            record: String::new(),
            db: None,
            band: RecordBand::default(),
            state: new_shared_state(),
            callbacks: None,
            links: Default::default(),
            opened: false,
            heard: [false; 3],
            dinp: Dinp::Done,
            initialized: false,
            settle: None,
            posts: Vec::new(),
        }
    }

    fn requester(&self) -> Weak<CallbackCell<Callbacks>> {
        self.callbacks
            .as_ref()
            .map_or_else(Weak::new, Arc::downgrade)
    }

    /// Monitor `input`'s PV, RDBL's only for a record that uses it.
    fn add(&mut self, rec: &MotorRecord, input: Input) {
        let link = match input {
            Input::Dinp => &rec.links.dinp,
            Input::Rdbl if rec.conv.urip == 0 => return,
            Input::Rdbl => &rec.links.rdbl,
            Input::Rinp => &rec.links.rinp,
        };
        let (Some(name), Some(handle)) = (channel(link), &self.db) else {
            return;
        };
        let host = LinkHost {
            handle,
            record: self.record.as_bytes(),
        };
        let spec = LinkSpec {
            io: Io::Input,
            ca_type: CaType::Double,
            scalar: true,
            search_callback: None,
            monitor_callback: Some(()),
        };
        let callbacks = self.requester();
        let deliver = {
            let callbacks = callbacks.clone();
            Arc::new(move |generation, event| {
                request(&callbacks, Event::Link(input, generation, event))
            })
        };
        if self.links[input as usize].add(host, &name, spec, deliver) == RINGBUFF_PUT_ERROR {
            handle.spawn_callback_after(CallbackPriority::Medium, ADD_RETRY, async move {
                request(&callbacks, Event::Add(input))
            });
        }
    }

    /// Whether `event` is what `input`'s monitor starts with, of a PV that
    /// has no value yet: UDF alone does not say so, since it is the record's
    /// and its other fields hold values before it processes. C's monitors
    /// start before `interruptAccept`, which drops it; taken, it would be the
    /// first readback in place of the real one, and VAL would stay at 0.
    fn starts_undefined(&mut self, input: Input, event: &LinkEvent) -> bool {
        let LinkEvent::Monitor(new) = event else {
            return false;
        };
        let first = !std::mem::replace(&mut self.heard[input as usize], true);
        first && new.status == alarm_status::UDF_ALARM && new.severity != 0 && new.values == [0.0]
    }

    /// C `soft_dinp_func`, `soft_rdbl_func` and `soft_rinp_func`.
    fn monitored(&mut self, rec: &mut MotorRecord, input: Input, value: f64) -> IoIntrAction {
        match input {
            Input::Dinp if f64_to_i16(value) == 0 => return self.started(rec),
            Input::Dinp => {
                if self.dinp == Dinp::HardMove {
                    rec.internal.pp = 1;
                }
                self.dinp = Dinp::Done;
            }
            Input::Rdbl => {
                if !std::mem::replace(&mut self.initialized, true) {
                    // The first readback resets the target to it.
                    self.moves_on_its_own(rec);
                    self.dinp = Dinp::Done;
                }
                let steps = (value / rec.conv.mres).round();
                store_raw_position(rec, crate::coordinate::to_long(steps));
            }
            Input::Rinp => store_raw_position(rec, f64_to_i32(value)),
        }
        self.process(rec)
    }

    fn started(&mut self, rec: &mut MotorRecord) -> IoIntrAction {
        if rec.stat.dmov == 0 {
            self.dinp = Dinp::SoftMove;
        } else if rec.links.lock != 0 {
            return IoIntrAction::Skip;
        } else {
            self.dinp = Dinp::HardMove;
            self.moves_on_its_own(rec);
        }
        if rec.stat.msta.contains(MstaFlags::DONE) {
            rec.stat.msta.remove(MstaFlags::DONE);
            rec.mark(m::MSTA);
        }
        IoIntrAction::Skip
    }

    fn moves_on_its_own(&mut self, rec: &mut MotorRecord) {
        rec.stat.dmov = 0;
        rec.internal.pp = 1;
        for (field, value) in [("DMOV", 0), ("PP", 1)] {
            self.posts.push(DevicePost {
                field,
                mask: EventMask::VALUE | EventMask::LOG,
                value: EpicsValue::Short(value),
            });
        }
    }

    /// C `soft_process`: the record processed with CALLBACK_DATA.
    fn process(&mut self, rec: &MotorRecord) -> IoIntrAction {
        let done = self.dinp == Dinp::Done;
        let status = MotorStatus {
            done,
            moving: !done,
            ..MotorStatus::default()
        }
        .with_position(f64::from(rec.pos.rmp))
        .with_encoder_position(f64::from(rec.pos.rep));
        let mut ds = lock(&self.state);
        let seq = ds.latest_status.as_ref().map_or(1, |last| last.seq + 1);
        ds.latest_status = Some(StampedStatus { seq, status });
        IoIntrAction::Process
    }
}

impl DeviceSupport for SoftMotor {
    fn dtyp(&self) -> &str {
        Self::DTYP
    }

    fn set_record_info(&mut self, name: &str, _scan: ScanType) {
        self.record = name.to_owned();
    }

    fn set_record_band(&mut self, band: RecordBand) {
        self.band = band;
    }

    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }

    fn init(&mut self, record: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        self.callbacks = self.db.clone().map(|db| {
            CallbackCell::new(Callbacks {
                db,
                record: self.record.clone(),
                inbox: Mutex::default(),
            })
        });
        if let Some(rec) = motor(record) {
            self.dinp = if rec.stat.dmov == 0 {
                Dinp::SoftMove
            } else {
                Dinp::Done
            };
            rec.stat.msta.set(MstaFlags::DONE, self.dinp == Dinp::Done);
            let trace = MotorTrace::default();
            trace.set_record(&self.record);
            rec.set_trace(Arc::new(trace));
            rec.set_device_state(self.state.clone());
            rec.init_without_device();
            rec.set_dial_limit(true);
            rec.set_dial_limit(false);
        }
        Ok(DeviceInitOutcome::ok())
    }

    fn bind_dev_sup_gate(&mut self, gate: &Arc<InterruptGate>) {
        let callbacks = self.requester();
        if gate.is_open() {
            request(&callbacks, Event::Open);
        } else {
            gate.on_open(move || {
                request(&callbacks, Event::Open);
                EdgeDone::Inline
            });
        }
    }

    /// `soft_process` calls `dbProcess` whatever SCAN is.
    fn io_intr_scan_independent(&self) -> bool {
        true
    }

    fn io_intr_callback(
        &mut self,
        record: &mut dyn Record,
        _common: &mut CommonFields,
    ) -> IoIntrAction {
        let next = self
            .callbacks
            .as_ref()
            .and_then(|callbacks| lock(&callbacks.body().inbox).pop_front());
        let (Some(event), Some(rec)) = (next, motor(record)) else {
            return IoIntrAction::Skip;
        };
        match event {
            Event::Open => {
                if !std::mem::replace(&mut self.opened, true) {
                    for input in [Input::Dinp, Input::Rdbl, Input::Rinp] {
                        self.add(rec, input);
                    }
                }
            }
            Event::Add(input) => self.add(rec, input),
            Event::Link(input, generation, event) => {
                let blank = self.starts_undefined(input, &event);
                let link = &mut self.links[input as usize];
                if link.apply(generation, event).is_some()
                    && !blank
                    && let Some(&[value]) = link.get(1)
                {
                    return self.monitored(rec, input, value);
                }
            }
            Event::Callback => return self.process(rec),
            Event::Settled(id) => {
                if self.settle == Some(id) && rec.stat.mip.contains(MipFlags::DELAY_REQ) {
                    lock(&self.state).expired_delay_id = Some(id);
                    return IoIntrAction::Process;
                }
            }
        }
        IoIntrAction::Skip
    }

    fn take_device_posts(&mut self) -> Vec<DevicePost> {
        std::mem::take(&mut self.posts)
    }

    fn lends_held(&self) -> bool {
        true
    }

    /// C `build`, which knows no other command.
    fn write_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        _done: &DeviceDoneSource<'_>,
    ) -> CaResult<WriteStart> {
        let Some(actions) = lock(&self.state).pending_actions.take() else {
            return Ok(WriteStart::Completed);
        };
        let mut call_back = actions.force_poll;
        for command in actions.commands {
            // A failed put raises LINK_ALARM, which is all C makes of it.
            match command {
                MotorCommand::MoveAbsolute { .. } | MotorCommand::MoveRelative { .. } => {
                    let dval = held.with(|record, _| motor(record).map(|rec| rec.pos.dval));
                    if let Some(dval) = dval {
                        let _ = held.put_link("OUT", EpicsValue::Double(dval));
                    }
                }
                MotorCommand::Stop { .. } => {
                    let _ = held.put_link("STOO", EpicsValue::Short(1));
                }
                MotorCommand::SetPosition { .. } => call_back = true,
                MotorCommand::Poll => {
                    call_back |= held.with(|record, _| motor(record).is_some_and(refuse_get_info));
                }
                _ => {}
            }
        }
        if call_back {
            request(&self.requester(), Event::Callback);
        }
        if let (Some(delay), Some(db)) = (actions.schedule_delay, &self.db) {
            self.settle = Some(delay.id);
            let callbacks = self.requester();
            db.spawn_callback_after(self.band.priority(), delay.duration, async move {
                request(&callbacks, Event::Settled(delay.id))
            });
        }
        Ok(WriteStart::Completed)
    }

    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
}

/// `build(GET_INFO)` is an ERROR, which returns STUP to OFF. Whether the
/// record waits for the answer to end its DLY; C's motor waits for ever.
fn refuse_get_info(rec: &mut MotorRecord) -> bool {
    if rec.stat.stup == 2 {
        rec.stat.stup = 0;
        rec.mark(m::STUP);
    }
    rec.stat.mip.contains(MipFlags::DELAY_ACK)
}
