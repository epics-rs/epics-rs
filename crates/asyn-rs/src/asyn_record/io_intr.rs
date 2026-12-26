//! asynRecord `SCAN="I/O Intr"` — the driver-interrupt readback mode.
//!
//! C reference: `asynRecord.c`
//!   * `getIoIntInfo` (:582-597) — the DSET hook `scanAdd`/`scanDelete` call
//!     when SCAN enters / leaves `I/O Intr`: clear `gotValue`, then
//!     `registerInterrupts` / `cancelInterrupts`.
//!   * `registerInterrupts` / `cancelInterrupts` (:599-707) — dispatch on
//!     IFACE, refuse ("No asynXxx interface") when the port does not implement
//!     it, and pass UI32MASK for asynUInt32Digital.
//!   * `callbackInterruptOctet/Int32/UInt32/Float64` (:709-792) — store the
//!     pushed value into TINP / I32INP / UI32INP / F64INP, set `gotValue = 1`
//!     and `scanIoRequest`; a callback that finds `gotValue == 1` **drops** its
//!     value (the record has not processed the previous one yet).
//!   * `process` (:341) — `if (pasynRecPvt->gotValue) goto done`: the cycle an
//!     interrupt drove does no I/O at all, and `gotValue` is cleared at the end
//!     of process (:370).
//!   * `cancelIOInterruptScan` (:794-806) — REASON / IFACE / UI32MASK / PCNCT=0
//!     puts force SCAN back to Passive, which is what cancels the registration.
//!
//! # The slot
//!
//! C's `gotValue` is an `int` beside the field it describes: the callback sets
//! both and asks for a scan, `process` reads the flag to skip its transfer, and
//! `done:` clears it. A put to PROC between the two so does no transfer, and
//! the wake's pass makes up for it. A callback that finds the flag set returns
//! before `scanIoRequest`, so once a pass clears no flag (DISA, a wake refused
//! by `iocPause`) C's record hears no interrupt again.
//!
//! Here value and flag are one [`Slot`], under two rules:
//!
//! MUST: a value that lands has a [`Taker`] on its way when [`Slot::land`]
//! returns, and only one.
//!
//! MUST: a value costs the record no transfer but that of the pass it woke.
//!
//! * the latest value stands, and it rings only when nothing is on its way to
//!   take it, so a burst costs one pass and ends on its last value;
//! * a wake's pass delivers the slot and never does the record's own transfer,
//!   whatever became of the value it was rung for;
//! * every other cycle does its transfer and ends with the value that stands
//!   then, since C's callback has written the field already. A read into the
//!   same field replaces a value older than itself.
//!
//! # The registration invariant
//!
//! MUST: a live driver subscription exists **iff** the record is on the I/O Intr
//! scan list AND it is bound to a port that implements IFACE.
//!
//! Owner: [`IoIntrScan::refresh`]. Every input to that predicate — SCAN
//! membership ([`IoIntrScan::set_active`], driven by the framework's
//! `get_ioint_info` hook), the port binding ([`IoIntrScan::rebind`], driven by
//! `AsynRecord::rebind_io_intr`) — is a write *through* it. It ends the old
//! subscription before it asks for a new one, and a new binding empties the
//! slot too, so neither can come from a binding the record no longer has.

use std::sync::{Arc, Mutex, OnceLock};

use epics_libcom_rs::runtime::interrupt_accept::{EdgeDone, InterruptGate};
use epics_libcom_rs::runtime::sync::mpsc;

use super::InterfaceType;
use crate::adapter::RecordGate;
use crate::interrupt::{InterruptFilter, InterruptValue, SyncCallbackSubscription};
use crate::param::ParamValue;
use crate::port_handle::PortHandle;
use crate::trace::TraceIoMask;

/// Depth of the `scanIoRequest` wakeup channel: the one wake that is out, and
/// beside it one that `iocPause` refused and the pump has not thrown away yet.
const WAKEUP_DEPTH: usize = 2;

/// One interrupt value, in the shape of the record field C's callback writes it
/// to (`asynRecord.c:709-792`).
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum IoIntrSample {
    /// `callbackInterruptOctet` → TINP (escaped), :725.
    Octet(String),
    /// `callbackInterruptInt32` → I32INP, :747.
    Int32(i32),
    /// `callbackInterruptUInt32` → UI32INP, :768.
    UInt32(u32),
    /// `callbackInterruptFloat64` → F64INP, :789.
    Float64(f64),
}

impl IoIntrSample {
    /// The driver value as the record's IFACE-selected callback would receive
    /// it. C has one callback per asyn interface and the driver's per-interface
    /// interrupt list only ever delivers that interface's type, so a value of
    /// another type is not a case C can reach — the interface filter
    /// ([`InterruptFilter::iface`]) already restricts typed fires. A driver that
    /// fires an *untyped* value (`call_param_callbacks`) reaches every
    /// subscriber, so the payload is still matched against IFACE here and a
    /// mismatch is dropped, exactly as C's per-interface lists drop it. A
    /// UInt32 is masked as the C driver masks it for each subscriber
    /// (asynPortDriver.cpp:729).
    fn from_value(iface: InterfaceType, ui32mask: u32, value: &ParamValue) -> Option<Self> {
        match (iface, value) {
            // C `epicsStrSnPrintEscaped(pasynRec->tinp, sizeof(pasynRec->tinp),
            // ...)` (:725) — the same escaping, under the same 40-byte TINP
            // bound, that the polled octet read applies.
            (InterfaceType::Octet, ParamValue::Octet(s)) => Some(Self::Octet(
                crate::escape::escaped_from_raw(s, super::TINP_SIZE),
            )),
            (InterfaceType::Int32, ParamValue::Int32(v)) => Some(Self::Int32(*v)),
            (InterfaceType::UInt32Digital, ParamValue::UInt32Digital(v)) => {
                Some(Self::UInt32(v & ui32mask))
            }
            (InterfaceType::Float64, ParamValue::Float64(v)) => Some(Self::Float64(*v)),
            _ => None,
        }
    }
}

/// Who takes the slot's next value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Taker {
    /// Nobody: a value that lands rings.
    #[default]
    Nobody,
    /// The pass of a wake already sent.
    Wake,
    /// The pass of a wake, begun and not yet at the slot.
    Pass,
    /// The end of the record's own transfer, before the pass of a wake if one
    /// is still out.
    Transfer { wake_out: bool },
}

struct Landed {
    sample: IoIntrSample,
    /// A driver's read has returned since.
    before_read: bool,
}

#[derive(Default)]
struct SlotState {
    value: Option<Landed>,
    taker: Taker,
}

/// What a cycle that starts finds in the slot.
#[derive(Debug, PartialEq)]
pub(crate) enum CycleStart {
    /// An interrupt's value: C's `if (gotValue) goto done` (asynRecord.c:341).
    Deliver(IoIntrSample),
    /// A wake's pass whose value a transfer took or a new binding dropped. It
    /// does no I/O either: no one asked for a transfer.
    Nothing,
    /// The record's own transfer, begun; [`Slot::end_transfer`] ends it.
    Transfer,
}

/// The interrupt value the record has not taken yet, and who will take it.
/// See the module doc.
pub(crate) struct Slot {
    state: Mutex<SlotState>,
    /// C `scanIoRequest(pasynRecPvt->ioScanPvt)`.
    tx: mpsc::Sender<()>,
}

impl Slot {
    fn ring(&self) {
        // Full means an admitted wake is queued.
        let _ = self.tx.try_send(());
    }

    /// C `callbackInterrupt*` (asynRecord.c:709-792), on the driver's thread.
    fn land(&self, sample: IoIntrSample) {
        {
            let mut slot = self.state.lock().unwrap();
            slot.value = Some(Landed {
                sample,
                before_read: false,
            });
            if slot.taker != Taker::Nobody {
                return;
            }
            slot.taker = Taker::Wake;
        }
        self.ring();
    }

    /// `interruptAccept` went true: a wake sent as it went false was refused
    /// and brings no pass.
    fn reopened(&self) {
        {
            let mut slot = self.state.lock().unwrap();
            slot.taker = match slot.taker {
                Taker::Pass => return,
                Taker::Transfer { .. } => Taker::Transfer { wake_out: false },
                _ if slot.value.is_none() => Taker::Nobody,
                _ => Taker::Wake,
            };
            if slot.taker != Taker::Wake {
                return;
            }
        }
        self.ring();
    }

    /// A wake's pass begins. One that meets the record's transfer ends at
    /// PACT and leaves the slot to it.
    pub(crate) fn pass_begins(&self) {
        let mut slot = self.state.lock().unwrap();
        slot.taker = match slot.taker {
            Taker::Transfer { .. } => Taker::Transfer { wake_out: false },
            _ => Taker::Pass,
        };
    }

    /// A wake's pass is over. One that never reached the slot (DISA, a
    /// breakpoint) leaves the value for the next cycle or interrupt: ringing
    /// again would spin on a disabled record.
    pub(crate) fn pass_ends(&self) {
        let mut slot = self.state.lock().unwrap();
        if slot.taker == Taker::Pass {
            slot.taker = Taker::Nobody;
        }
    }

    /// A cycle of the idle record starts.
    pub(crate) fn begin_cycle(&self) -> CycleStart {
        let mut slot = self.state.lock().unwrap();
        if slot.taker == Taker::Pass {
            slot.taker = Taker::Nobody;
            return match slot.value.take() {
                Some(landed) => CycleStart::Deliver(landed.sample),
                None => CycleStart::Nothing,
            };
        }
        slot.taker = Taker::Transfer {
            wake_out: slot.taker == Taker::Wake,
        };
        CycleStart::Transfer
    }

    /// A driver's read returned, which is when C's writes the field.
    pub(crate) fn read_returned(&self) {
        if let Some(landed) = &mut self.state.lock().unwrap().value {
            landed.before_read = true;
        }
    }

    /// Drop a value the read replaced; `wrote` says whether it wrote the
    /// value's field.
    pub(crate) fn drop_replaced(&self, wrote: impl FnOnce(&IoIntrSample) -> bool) {
        let mut slot = self.state.lock().unwrap();
        slot.value.take_if(|v| v.before_read && wrote(&v.sample));
    }

    fn drop_value(&self) {
        self.state.lock().unwrap().value = None;
    }

    /// The transfer is over; the value that stands.
    pub(crate) fn end_transfer(&self) -> Option<IoIntrSample> {
        let mut slot = self.state.lock().unwrap();
        slot.taker = match slot.taker {
            Taker::Transfer { wake_out: true } => Taker::Wake,
            _ => Taker::Nobody,
        };
        slot.value.take().map(|landed| landed.sample)
    }
}

/// What the record's interrupt subscription is bound to — the record fields C's
/// `registerInterrupts` reads off `pasynRec` at registration time
/// (asynRecord.c:599-656).
#[derive(Clone)]
pub(crate) struct IoIntrBinding {
    pub handle: PortHandle,
    pub iface: InterfaceType,
    pub addr: i32,
    pub reason: usize,
    pub ui32mask: u32,
    pub drv_user: Option<crate::port::DrvUser>,
}

#[derive(Default)]
struct Registration {
    /// SCAN == "I/O Intr" (C: the record is on the ioScanPvt list).
    active: bool,
    /// The port/interface the record currently points at; `None` while it is
    /// bound to no port (C `stateNoDevice`).
    binding: Option<IoIntrBinding>,
    /// The live driver registration. RAII — dropping it is C `cancelInterrupts`.
    sub: Option<SyncCallbackSubscription>,
    /// The framework has taken the wakeup receiver, so the record's scan list
    /// exists and a registration may.
    started: bool,
}

/// C `registerInterrupts`' "No %s interface" refusal (asynRecord.c:611-649),
/// carrying the interface's C name so the caller formats it into ERRS without
/// allocating.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct NoInterface(pub(crate) &'static str);

impl std::fmt::Display for NoInterface {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "No {} interface", self.0)
    }
}

/// Why `registerInterrupts` failed (asynRecord.c:599-656).
#[derive(Debug)]
pub(crate) enum RegisterRefusal {
    /// The port lacks IFACE, which C reports into ERRS (:617,:627,:637,:647).
    NoInterface(NoInterface),
    /// The port refused `registerInterruptUser`, which C only prints (:651-653).
    Refused(crate::error::AsynError),
}

/// The record's I/O Intr machinery: the slot, the driver registration, and the
/// `scanIoRequest` wakeup channel. Shared (`Arc`) between
/// the record and its `asynRecordDevice` device support, which is the
/// framework's `get_ioint_info` seam.
pub(crate) struct IoIntrScan {
    reg: Mutex<Registration>,
    /// Its own `Arc` because the driver callback and the record's process
    /// request reach it without a reference to the record.
    slot: Arc<Slot>,
    /// `interruptAccept` of the record's database.
    gate: OnceLock<Arc<InterruptGate>>,
    rx: Mutex<Option<mpsc::Receiver<()>>>,
}

impl IoIntrScan {
    pub(crate) fn new() -> Self {
        let (tx, rx) = mpsc::channel(WAKEUP_DEPTH);
        Self {
            reg: Mutex::new(Registration::default()),
            slot: Arc::new(Slot {
                state: Mutex::default(),
                tx,
            }),
            gate: OnceLock::new(),
            rx: Mutex::new(Some(rx)),
        }
    }

    pub(crate) fn slot(&self) -> &Arc<Slot> {
        &self.slot
    }

    /// Take the database's `interruptAccept`, once, before the receiver is.
    pub(crate) fn bind_gate(&self, gate: &Arc<InterruptGate>) {
        if self.gate.set(gate.clone()).is_ok() {
            let slot = Arc::downgrade(&self.slot);
            gate.on_open(move || {
                if let Some(slot) = slot.upgrade() {
                    slot.reopened();
                }
                EdgeDone::Inline
            });
        }
    }

    /// The framework's `get_ioint_info` seam: hand over the wakeup receiver
    /// (C `*iopvt = pasynRecPvt->ioScanPvt`). Taken once, at `iocInit`; a record
    /// that loaded with SCAN="I/O Intr" registers in [`Self::scan_add`] right
    /// after.
    pub(crate) fn take_receiver(&self) -> Option<mpsc::Receiver<()>> {
        let rx = self.rx.lock().unwrap().take()?;
        self.reg.lock().unwrap().started = true;
        Some(rx)
    }

    /// iocInit's `scanAdd` → `getIoIntInfo(0)` for a record that loaded with
    /// SCAN="I/O Intr": the first moment its registration may exist. On a
    /// refusal `scanAdd`'s demotion clears `active` through
    /// [`Self::set_active`].
    pub(crate) fn scan_add(&self) -> Result<(), RegisterRefusal> {
        self.refresh()
    }

    /// C `getIoIntInfo(cmd)` (asynRecord.c:588-594): the record joined (`true`)
    /// or left (`false`) the I/O Intr scan list. Returns the C
    /// `registerInterrupts` failure, which the caller reports; the record is
    /// then not on the list, since `scanAdd` demotes it to Passive.
    pub(crate) fn set_active(&self, active: bool) -> Result<(), RegisterRefusal> {
        {
            let mut reg = self.reg.lock().unwrap();
            if reg.active == active {
                return Ok(());
            }
            reg.active = active;
        }
        self.refresh()
            .inspect_err(|_| self.reg.lock().unwrap().active = false)
    }

    /// Publish the record's current port binding — C `registerInterrupts`
    /// re-reads PORT / IFACE / ADDR / REASON / UI32MASK off the record every
    /// time it registers, so the port keeps the same fields in the one place the
    /// registration is derived from. `None` = bound to no port.
    pub(crate) fn rebind(&self, binding: Option<IoIntrBinding>) -> Result<(), RegisterRefusal> {
        {
            let mut reg = self.reg.lock().unwrap();
            reg.binding = binding;
            // Dropped first: none of its callbacks runs any more.
            reg.sub = None;
            self.slot.drop_value();
        }
        self.refresh()
    }

    #[cfg(test)]
    pub(crate) fn is_active(&self) -> bool {
        self.reg.lock().unwrap().active
    }

    /// C `cancelIOInterruptScan`'s two tests (asynRecord.c:800,802): the record
    /// is on the scan list, and `interruptAccept` is true.
    pub(crate) fn scans(&self) -> bool {
        let reg = self.reg.lock().unwrap();
        reg.active && reg.started && self.gate.get().is_none_or(|gate| gate.is_open())
    }

    /// The single owner of the registration invariant (see the module doc).
    fn refresh(&self) -> Result<(), RegisterRefusal> {
        let mut reg = self.reg.lock().unwrap();

        // First, whatever comes of the new registration.
        reg.sub = None;

        let binding = match (reg.active && reg.started, reg.binding.clone()) {
            (true, Some(b)) => b,
            // Not on the scan list (or not bound / not yet running): C
            // `cancelInterrupts`.
            _ => return Ok(()),
        };

        // C `registerInterrupts` gates every arm on the interface-valid flag and
        // reports "No asynXxx interface" when the port does not have it
        // (asynRecord.c:611-649). Ask the port's registry, not the record's *IV
        // readback — same rule as `AsynRecord::has_interface`.
        if !binding.handle.has_interface(binding.iface.registry_type()) {
            return Err(RegisterRefusal::NoInterface(NoInterface(
                binding.iface.c_asyn_name(),
            )));
        }

        let filter = InterruptFilter {
            reason: Some(binding.reason),
            addr: Some(binding.handle.param_list(binding.addr)),
            user_addr: Some(binding.addr),
            drv_user: binding.drv_user.clone(),
            // C passes the record's UI32MASK to
            // `pasynUInt32->registerInterruptUser` (:635); the driver then fires
            // only when the changed bits overlap it. No other interface carries
            // a mask.
            uint32_mask: match binding.iface {
                InterfaceType::UInt32Digital => Some(binding.ui32mask),
                _ => None,
            },
            iface: Some(binding.iface.registry_type()),
        };

        let IoIntrBinding {
            iface, ui32mask, ..
        } = binding;
        let slot = self.slot.clone();
        let port = binding.handle.interrupts();
        let gate = RecordGate::new(port.clone(), self.gate.get().cloned());
        let sub = port.register_sync_callback(filter, move |iv: &InterruptValue| {
            if !gate.open() {
                return;
            }
            if let Some(sample) = IoIntrSample::from_value(iface, ui32mask, &iv.value) {
                slot.land(sample);
            }
        });

        reg.sub = Some(sub.map_err(RegisterRefusal::Refused)?);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slot() -> (Slot, mpsc::Receiver<()>) {
        let (tx, rx) = mpsc::channel(WAKEUP_DEPTH);
        let state = Mutex::default();
        (Slot { state, tx }, rx)
    }

    fn deliver(v: i32) -> CycleStart {
        CycleStart::Deliver(IoIntrSample::Int32(v))
    }

    #[test]
    fn a_burst_rings_once_and_its_pass_delivers_the_last_value() {
        let (slot, mut rx) = slot();
        slot.land(IoIntrSample::Int32(1));
        slot.land(IoIntrSample::Int32(2));
        assert_eq!(rx.len(), 1);

        rx.try_recv().unwrap();
        slot.pass_begins();
        slot.land(IoIntrSample::Int32(3));
        assert_eq!(slot.begin_cycle(), deliver(3));
        assert_eq!(rx.len(), 0);

        slot.land(IoIntrSample::Int32(4));
        slot.pass_ends();
        assert_eq!(rx.len(), 1, "landed behind the take, in the same pass");
    }

    #[test]
    fn a_cycle_ahead_of_the_wakes_pass_does_its_transfer() {
        let (slot, rx) = slot();
        slot.land(IoIntrSample::Int32(1));
        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
        assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(1)));

        slot.land(IoIntrSample::Int32(2));
        assert_eq!(rx.len(), 1, "the first wake is still out");
        slot.pass_begins();
        assert_eq!(slot.begin_cycle(), deliver(2));
        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
        slot.end_transfer();
        slot.pass_ends();
        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
    }

    #[test]
    fn a_wake_whose_value_a_transfer_took_does_no_transfer() {
        let (slot, _rx) = slot();
        slot.land(IoIntrSample::Int32(1));
        slot.begin_cycle();
        slot.end_transfer();
        slot.pass_begins();
        assert_eq!(slot.begin_cycle(), CycleStart::Nothing);
        slot.pass_ends();
        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
    }

    /// Of a disabled record.
    #[test]
    fn a_value_whose_pass_was_refused_costs_no_transfer() {
        let (slot, rx) = slot();
        slot.land(IoIntrSample::Int32(1));
        slot.pass_begins();
        slot.pass_ends();
        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
        assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(1)));

        slot.land(IoIntrSample::Int32(2));
        assert_eq!(rx.len(), 2);
    }

    #[test]
    fn a_value_beside_a_transfer_is_the_transfers() {
        for wake_out in [false, true] {
            let (slot, mut rx) = slot();
            if wake_out {
                slot.land(IoIntrSample::Int32(0));
                rx.try_recv().unwrap();
            }
            assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
            slot.land(IoIntrSample::Int32(1));
            slot.pass_begins();
            slot.pass_ends();
            assert_eq!(rx.len(), 0);
            assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(1)));

            slot.land(IoIntrSample::Int32(2));
            assert_eq!(rx.len(), 1);
        }
    }

    #[test]
    fn a_read_replaces_what_landed_before_it_returned() {
        let (slot, _rx) = slot();
        slot.begin_cycle();
        slot.land(IoIntrSample::Int32(1));
        slot.read_returned();
        slot.drop_replaced(|_| false);
        slot.drop_replaced(|_| true);
        assert_eq!(slot.end_transfer(), None);

        slot.begin_cycle();
        slot.land(IoIntrSample::Int32(1));
        slot.read_returned();
        slot.land(IoIntrSample::Int32(2));
        slot.drop_replaced(|_| true);
        assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(2)));
    }

    /// A wake sent as the IOC pauses is refused, and may still be queued when
    /// the IOC runs again.
    #[test]
    fn a_value_whose_wake_a_pause_refused_rings_when_the_ioc_runs() {
        let (slot, rx) = slot();
        slot.reopened();
        assert_eq!(rx.len(), 0, "no value, no wake");

        slot.land(IoIntrSample::Int32(1));
        slot.reopened();
        assert_eq!(rx.len(), 2);

        slot.pass_begins();
        assert_eq!(slot.begin_cycle(), deliver(1));
        slot.pass_ends();
        slot.reopened();
        slot.land(IoIntrSample::Int32(2));
        assert_eq!(slot.state.lock().unwrap().taker, Taker::Wake);
    }

    #[test]
    fn a_gate_that_opens_leaves_a_pass_and_a_transfer_alone() {
        let (slot, rx) = slot();
        slot.pass_begins();
        slot.land(IoIntrSample::Int32(1));
        slot.reopened();
        assert_eq!(slot.begin_cycle(), deliver(1));

        assert_eq!(slot.begin_cycle(), CycleStart::Transfer);
        slot.land(IoIntrSample::Int32(2));
        slot.reopened();
        assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(2)));
        assert_eq!(rx.len(), 0);
    }

    /// The refused wake brings no pass, so what lands behind the transfer
    /// needs one of its own.
    #[test]
    fn a_gate_that_opens_forgets_the_wake_beside_a_transfer() {
        let (slot, rx) = slot();
        slot.land(IoIntrSample::Int32(1));
        slot.begin_cycle();
        slot.reopened();
        assert_eq!(slot.end_transfer(), Some(IoIntrSample::Int32(1)));
        slot.land(IoIntrSample::Int32(2));
        assert_eq!(rx.len(), 2);
    }
}
