//! An asyn record on `SCAN "I/O Intr"` keeps following its driver: C's
//! `gotValue` stands until a pass clears it, so a value whose pass a disabled
//! record or a paused IOC refused silences C's record for good
//! (asynRecord.c:716-719, :341, :370). And a value takes no transfer away but
//! that of the pass it woke.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::AsynRecord;
use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags, QueuePriority};
use asyn_rs::request::RequestOp;
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::server::recgbl::alarm_status::DISABLE_ALARM;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::EpicsValue;

const BESIDE: i32 = 8;
const READ: i32 = 42;
const REASON_READ_FAILS: usize = 1;

/// The value in whose cycle a put to PROC arrives.
const COMMANDS: i32 = 500;

struct Device {
    base: PortDriverBase,
    /// Every transfer has an interrupt of [`BESIDE`] land while it runs.
    posts_beside: bool,
    written: Arc<Mutex<Vec<i32>>>,
}

impl Device {
    fn transfer(&self, user: &AsynUser) {
        if self.posts_beside {
            self.base.interrupts.notify(interrupt(user.reason, BESIDE));
        }
    }
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        self.transfer(user);
        self.written.lock().unwrap().push(value);
        Ok(())
    }
    fn read_int32(&mut self, user: &AsynUser) -> AsynResult<i32> {
        self.transfer(user);
        if user.reason == REASON_READ_FAILS {
            return Err(AsynError::Status {
                status: AsynStatus::Error,
                message: "no answer".into(),
            });
        }
        Ok(READ)
    }
}

/// What a driver read and `notify_interface_value` send, which no port gate
/// holds back.
fn interrupt(reason: usize, value: i32) -> InterruptValue {
    InterruptValue {
        reason,
        value: ParamValue::Int32(value),
        iface: Some(InterfaceType::Int32),
        ..Default::default()
    }
}

fn db_put_field(db: &PvDatabase, record: &str, field: &str, value: i32) {
    let value = EpicsValue::Long(value);
    let held = db.lock_for_put(record, field, &value);
    db.put_record_field_from_ca_no_notify_already_locked(held, value)
        .unwrap();
}

struct Ioc {
    db: Arc<PvDatabase>,
    port: PortRuntimeHandle,
    port_name: String,
    written: Arc<Mutex<Vec<i32>>>,
}

impl Ioc {
    async fn start(port: &str, can_block: bool, fields: &str) -> Self {
        Self::start_with(port, can_block, true, fields).await
    }

    /// `R` on `port`, and `N` counting the cycles of `R` that completed. `L`
    /// has a put to PROC of `R` arrive during the first cycle that shows
    /// [`COMMANDS`], and `P` is a link to it.
    async fn start_with(port: &str, can_block: bool, posts_beside: bool, fields: &str) -> Self {
        let db = Arc::new(PvDatabase::new());
        let mut base = PortDriverBase::new(
            port,
            1,
            PortFlags {
                can_block,
                ..PortFlags::default()
            },
            InterfaceMask::DRV_USER | InterfaceMask::INT32,
            InterfaceMask::INT32,
        );
        base.create_param("I32", ParamType::Int32).unwrap();
        base.create_param("FAILS", ParamType::Int32).unwrap();
        let written = Arc::new(Mutex::new(Vec::new()));
        let device = Device {
            base,
            posts_beside,
            written: written.clone(),
        };
        let (runtime, _actor) =
            create_port_runtime_unclaimed(device, RuntimeConfig::default()).unwrap();
        asyn_rs::registry::register_port(
            port,
            runtime.port_handle().clone(),
            db.scan_control().interrupt_gate(),
        )
        .unwrap();
        let text = format!(
            r#"
record(asyn, "{port}:R") {{ field(DTYP, "asynRecordDevice") field(PORT, "{port}") field(IFACE, "asynInt32") field(SCAN, "I/O Intr") field(FLNK, "{port}:N") {fields} }}
record(calc, "{port}:N") {{ field(CALC, "VAL+1") field(FLNK, "{port}:L") }}
record(sub, "{port}:L") {{ field(INPA, "{port}:R.I32INP") field(SNAM, "command") }}
record(longout, "{port}:P") {{ field(VAL, "1") field(OUT, "{port}:R.PROC") }}
"#
        );
        let commanded = AtomicBool::new(false);
        let (weak, commands) = (Arc::downgrade(&db), format!("{port}:R"));
        let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(
            IocBuilder::new()
                .register_record_type("asyn", || Box::new(AsynRecord::default()))
                .register_subroutine("command", move |record| {
                    if record.get_field("A") == Some(EpicsValue::Double(COMMANDS.into()))
                        && !commanded.swap(true, Ordering::Relaxed)
                    {
                        let (db, record) = (weak.upgrade().unwrap(), commands.clone());
                        let (arrives, arrived) = std::sync::mpsc::channel();
                        std::thread::spawn(move || {
                            arrives.send(()).unwrap();
                            db_put_field(&db, &record, "PROC", 1);
                        });
                        arrived.recv().unwrap();
                    }
                    Ok(0)
                }),
        )
        .with_database(db)
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
        db.ioc_init().await;
        db.scan_control().run();
        Self {
            db,
            port: runtime,
            port_name: port.to_string(),
            written,
        }
    }

    /// `steps` between two passes of the record: its wake's waits for the end.
    fn in_one_hold<T>(&self, steps: impl FnOnce() -> T) -> T {
        let _hold = self.db.lock_records([format!("{}:R", self.port_name)]);
        steps()
    }

    /// A dbPutField.
    fn put_now(&self, name: &str, field: &str, value: i32) {
        db_put_field(
            &self.db,
            &format!("{}:{name}", self.port_name),
            field,
            value,
        );
    }

    /// A put of `value` to I32OUT, then to PROC.
    fn command(&self, value: i32) {
        self.put_now("R", "I32OUT", value);
        self.put_now("R", "PROC", 1);
    }

    /// The device was sent `written`, and the record shows `value`; so it
    /// stays while the record follows its driver on.
    async fn settles(&self, written: &[i32], value: i32) {
        self.until(&format!("{value} shown, {written:?} sent"), |ioc| {
            ioc.i32inp() == EpicsValue::Long(value) && *ioc.written.lock().unwrap() == written
        })
        .await;
        self.fire(-1);
        self.until("the next value", |ioc| ioc.i32inp() == EpicsValue::Long(-1))
            .await;
        assert_eq!(*self.written.lock().unwrap(), written);
    }

    /// Whether the debugger command `line` on `name` went through.
    fn debug(&self, line: &str, name: &str) -> bool {
        let (db, bridge) = (self.db.clone(), BlockingBridge::capture());
        let line = format!("{line} {}:{name}", self.port_name);
        let shell = std::thread::spawn(move || IocShell::new(db, bridge).execute_line(&line));
        matches!(shell.join().unwrap(), Ok(CommandOutcome::Continue))
    }

    fn fire(&self, value: i32) {
        let interrupts = self.port.port_handle().interrupts();
        interrupts.notify(interrupt(0, value));
    }

    async fn put(&self, field: &str, value: i16) {
        let record = format!("{}:R", self.port_name);
        self.db
            .put_record_field_from_ca(&record, field, EpicsValue::Short(value))
            .await
            .unwrap();
    }

    fn i32inp(&self) -> EpicsValue {
        self.db
            .get_pv(format!("{}:R.I32INP", self.port_name))
            .unwrap()
    }

    fn cycles(&self) -> EpicsValue {
        self.db.get_pv(format!("{}:N", self.port_name)).unwrap()
    }

    fn stat(&self) -> u16 {
        let record = self.db.get_record(format!("{}:R", self.port_name));
        record.unwrap().read().common.stat
    }

    async fn until(&self, what: &str, fact: impl Fn(&Self) -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !fact(self) {
            assert!(
                Instant::now() < deadline,
                "{what}: I32INP {:?} after {:?} cycles, {:?} sent",
                self.i32inp(),
                self.cycles(),
                self.written.lock().unwrap()
            );
            epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
        }
    }

    async fn shows(&self, value: i32, cycles: f64) {
        self.until(&format!("{value} in cycle {cycles}"), |ioc| {
            ioc.i32inp() == EpicsValue::Long(value) && ioc.cycles() == EpicsValue::Double(cycles)
        })
        .await;
    }
}

#[epics_base_rs::epics_test]
async fn a_disabled_record_follows_again_once_enabled() {
    let ioc = Ioc::start("HEARDIS", false, "").await;
    ioc.fire(1);
    ioc.shows(1, 1.0).await;

    ioc.put("DISA", 1).await;
    ioc.fire(2);
    ioc.until("the refused pass", |ioc| ioc.stat() == DISABLE_ALARM)
        .await;
    ioc.put("DISA", 0).await;

    ioc.fire(3);
    ioc.shows(3, 2.0).await;
}

/// The record's database holds the callback back, whether or not the port
/// does.
#[epics_base_rs::epics_test]
async fn a_value_of_a_paused_ioc_is_dropped_and_the_next_one_shows() {
    let ioc = Ioc::start("HEARPAUSE", false, "").await;
    ioc.fire(1);
    ioc.shows(1, 1.0).await;

    ioc.db.scan_control().pause();
    ioc.fire(2);
    ioc.db.scan_control().run();

    ioc.fire(3);
    ioc.shows(3, 2.0).await;
}

/// The value the driver posts during the record's own transfer shows at the
/// transfer's end, in no cycle of its own.
#[epics_base_rs::epics_test]
async fn a_value_beside_a_transfer_shows_at_its_end() {
    for can_block in [false, true] {
        for (kind, fields, after) in [
            ("WRITE", r#"field(TMOD, "Write")"#, BESIDE),
            ("READ", r#"field(TMOD, "Read")"#, READ),
            (
                "FAILED",
                r#"field(TMOD, "Read") field(DRVINFO, "FAILS")"#,
                BESIDE,
            ),
        ] {
            let port = format!("HEAR{kind}{}", u8::from(can_block));
            let ioc = Ioc::start(&port, can_block, fields).await;
            ioc.put("PROC", 1).await;
            ioc.shows(after, 1.0).await;

            if kind != "FAILED" {
                ioc.fire(9);
                ioc.shows(9, 2.0).await;
            }
        }
    }
}

/// SCAN leaves the list while a wake is on its way: that wake still has its
/// pass, so the record hears its driver again once it is back.
#[epics_base_rs::epics_test]
async fn a_record_that_left_the_list_with_a_wake_out_follows_again() {
    let ioc = Ioc::start("HEARLEAVE", false, "").await;
    let record = ioc.db.get_record("HEARLEAVE:R").unwrap();
    for value in 1..=20 {
        {
            // No pass begins while the test holds the record.
            let _held = record.read();
            ioc.fire(-value);
        }
        ioc.put("SCAN", 0).await;
        ioc.put("SCAN", 2).await;
        ioc.fire(value);
        ioc.until(&format!("{value} after a rejoin"), |ioc| {
            ioc.i32inp() == EpicsValue::Long(value)
        })
        .await;
    }
}

const WRITES: &str = r#"field(TMOD, "Write")"#;
const READS: &str = r#"field(TMOD, "Read")"#;

/// [`Ioc::start_with`] without values beside a transfer, on a port that
/// completes the transfer in its cycle and on one that does not.
async fn quiet(name: &str, fields: &str) -> [Ioc; 2] {
    [
        Ioc::start_with(&format!("{name}0"), false, false, fields).await,
        Ioc::start_with(&format!("{name}1"), true, false, fields).await,
    ]
}

#[epics_base_rs::epics_test]
async fn a_put_ahead_of_the_value_is_sent() {
    for ioc in quiet("CMDAHEAD", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.command(100);
            ioc.fire(1);
        });
        ioc.settles(&[100], 1).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_between_a_value_and_its_pass_is_sent() {
    for ioc in quiet("CMDBETWEEN", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.command(100);
        });
        ioc.settles(&[100], 1).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_during_the_wakes_pass_is_sent() {
    for ioc in quiet("CMDDURING", WRITES).await {
        ioc.fire(COMMANDS);
        ioc.settles(&[0], COMMANDS).await;
    }
}

#[epics_base_rs::epics_test]
async fn values_ahead_of_one_pass_are_not_transfers_and_the_last_one_shows() {
    for ioc in quiet("CMDTWO", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.fire(2);
        });
        ioc.settles(&[], 2).await;
    }
    for ioc in quiet("CMDTWOPUT", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.command(100);
            ioc.fire(2);
        });
        ioc.settles(&[100], 2).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_callback_beside_a_value_answers_after_its_transfer() {
    for ioc in quiet("CMDNOTIFY", WRITES).await {
        let put = ioc.in_one_hold(|| {
            ioc.fire(1);
            let record = format!("{}:R", ioc.port_name);
            let one = EpicsValue::Char(1);
            let held = ioc.db.lock_for_put(&record, "PROC", &one);
            let put = ioc.db.put_record_field_from_ca_already_locked(held, one);
            put.unwrap()
        });
        if let ProcessCompletion::Async(done) = put {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, done)
                .await
                .expect("the put completes")
                .unwrap();
        }
        assert_eq!(*ioc.written.lock().unwrap(), [0]);
        assert_eq!(ioc.i32inp(), EpicsValue::Long(1));
        ioc.settles(&[0], 1).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_link_to_proc_beside_a_value_is_sent() {
    for ioc in quiet("CMDLINK", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.put_now("P", "PROC", 1);
        });
        ioc.settles(&[0], 1).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_after_scan_left_the_list_is_sent() {
    for ioc in quiet("CMDSCAN", WRITES).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            for (field, value) in [("SCAN", 0), ("PROC", 1), ("SCAN", 2)] {
                ioc.put_now("R", field, value);
            }
        });
        ioc.settles(&[0], 1).await;
    }
}

/// The read is the newer of the two, and the wake's pass leaves it.
#[epics_base_rs::epics_test]
async fn a_value_older_than_the_commanded_read_never_replaces_it() {
    // The wake's pass may find the second port's transfer under way.
    for (ioc, cycles) in quiet("CMDOLDER", READS).await.into_iter().zip([2.0, 1.0]) {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.command(0);
        });
        ioc.until("the cycles", |ioc| ioc.cycles().to_f64().unwrap() >= cycles)
            .await;
        assert_eq!(ioc.i32inp(), EpicsValue::Long(READ));
    }
}

#[epics_base_rs::epics_test]
async fn a_value_newer_than_the_commanded_read_shows() {
    for ioc in quiet("CMDNEWER", READS).await {
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.command(0);
            // The port answers one priority in order: the record's read has
            // returned.
            let port = ioc.port.port_handle().clone();
            let user = AsynUser::new(0)
                .with_addr(0)
                .with_priority(QueuePriority::Low);
            let behind =
                std::thread::spawn(move || port.submit_blocking(RequestOp::Int32Read, user));
            behind.join().unwrap().unwrap();
            ioc.fire(2);
        });
        ioc.settles(&[], 2).await;
    }
}

/// A breakpoint anywhere in the lock set has another thread run the pass in
/// the wake's stead (dbBkpt.c:713-751).
#[epics_base_rs::epics_test]
async fn a_pass_a_breakpoint_put_off_is_still_no_transfer() {
    for ioc in quiet("CMDBKPT", WRITES).await {
        assert!(ioc.debug("dbb", "P"));
        for value in 1..=20 {
            ioc.fire(-value);
            ioc.until("the value", |ioc| ioc.i32inp() == EpicsValue::Long(-value))
                .await;
            ioc.command(value);
            ioc.until("the command", |ioc| {
                ioc.written.lock().unwrap().last() == Some(&value)
            })
            .await;
        }
        ioc.settles(&(1..=20).collect::<Vec<_>>(), -20).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_put_put_off_beside_a_value_is_sent() {
    for ioc in quiet("CMDBKPTPUT", WRITES).await {
        assert!(ioc.debug("dbb", "P"));
        ioc.in_one_hold(|| {
            ioc.fire(1);
            ioc.command(100);
        });
        ioc.until("both", |ioc| {
            ioc.i32inp() == EpicsValue::Long(1) && *ioc.written.lock().unwrap() == [100]
        })
        .await;
    }
}

#[epics_base_rs::epics_test]
async fn a_pass_stopped_at_its_record_shows_the_latest_value() {
    for ioc in quiet("CMDSTOP", WRITES).await {
        assert!(ioc.debug("dbb", "R"));
        ioc.fire(7);
        ioc.until("the stop", |ioc| ioc.debug("dbp", "R")).await;
        assert_ne!(ioc.i32inp(), EpicsValue::Long(7));
        ioc.fire(8);
        assert!(ioc.debug("dbc", "R"));
        ioc.until("the latest value", |ioc| {
            ioc.i32inp() == EpicsValue::Long(8)
        })
        .await;
        assert!(ioc.written.lock().unwrap().is_empty());
    }
}

#[epics_base_rs::epics_test]
async fn a_put_during_a_pass_stopped_at_its_record_is_sent() {
    for ioc in quiet("CMDINSTOP", WRITES).await {
        assert!(ioc.debug("dbb", "R"));
        ioc.fire(7);
        ioc.until("the stop", |ioc| ioc.debug("dbp", "R")).await;
        ioc.command(100);
        assert!(ioc.written.lock().unwrap().is_empty());
        assert!(ioc.debug("dbc", "R"));
        ioc.until("the command and the value", |ioc| {
            *ioc.written.lock().unwrap() == [100] && ioc.i32inp() == EpicsValue::Long(7)
        })
        .await;
    }
}
