//! A request that finds the record's device out in a call fails, and changes
//! nothing of a cycle the record is in.

use std::collections::HashMap;
use std::sync::{Arc, Barrier, Mutex};

use super::processing::{DeviceDone, DeviceDoneSource, HeldInstance, InitHold};
use super::{ProcStack, PvDatabase, RecordLoad};
use crate::error::{CaError, CaResult};
use crate::runtime::sync::mpsc;
use crate::runtime::task::block_on_sync;
use crate::server::DeviceSupportFactory;
use crate::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, IoIntrCmd, LentTo, ReadStart,
    wire_device_to_record,
};
use crate::server::ioc_app::{DeviceFactories, DeviceSupportContext, device_support_resolver};
use crate::server::ioc_builder::IocBuilder;
use crate::server::record::{
    CommonFields, DbLinkType, DevSup, Dset, FieldDesc, ProcessAction, ProcessCompletion,
    ProcessOutcome, Record, ScanType, register_device_object_menu,
};
use crate::types::EpicsValue;

/// PUTF and RPRO after the request, and what it was answered.
type Asked = Arc<Mutex<Vec<(bool, u8, String)>>>;

#[derive(Clone, Default)]
struct Shared {
    db: Arc<Mutex<Option<Arc<PvDatabase>>>>,
    asked: Asked,
    queued: Arc<Mutex<Vec<DeviceDone>>>,
}

/// INP `@self` processes its own record in its read, once; `@queue` answers
/// every read later.
struct Dev {
    inp: String,
    shared: Shared,
    pulses: Option<mpsc::Sender<()>>,
}

impl DeviceSupport for Dev {
    fn lends_held(&self) -> bool {
        true
    }
    fn read_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        done: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        if self.inp == "@queue" && !done.pact() {
            self.shared.queued.lock().unwrap().push(done.device_done());
            return Ok(ReadStart::Pending);
        }
        if self.inp == "@self" && self.shared.asked.lock().unwrap().is_empty() {
            let db = self.shared.db.lock().unwrap().clone().unwrap();
            let put = db.put_record_field_from_ca_no_notify("A", "PROC", EpicsValue::Long(1));
            let put = block_on_sync(put).expect("a plain thread");
            let (putf, rpro) = held.with(|_, common| (common.putf, common.rpro));
            let answer = put.unwrap_err().to_string();
            self.shared.asked.lock().unwrap().push((putf, rpro, answer));
        }
        Ok(ReadStart::Synchronous)
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn handle_command(
        &mut self,
        _: &mut dyn Record,
        command: &str,
        _: &[EpicsValue],
    ) -> CaResult<Vec<&'static str>> {
        panic!("{command}");
    }
    fn get_ioint_info(&mut self, _: &mut dyn Record, _: &mut CommonFields, _: IoIntrCmd) -> bool {
        true
    }
    fn io_intr_receiver(&mut self) -> Option<mpsc::Receiver<()>> {
        let (tx, rx) = mpsc::channel(1);
        self.pulses = Some(tx);
        Some(rx)
    }
    fn has_special_linconv(&self) -> bool {
        true
    }
    fn dtyp(&self) -> &str {
        "dev"
    }
}

static ROWS: [DevSup; 1] = [DevSup {
    name: "devDev",
    choice: "dev",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 3, 4, 5], true),
}];

async fn ioc(records: &str) -> (Arc<PvDatabase>, Shared) {
    let shared = Shared::default();
    let made = shared.clone();
    let devices: Vec<(&str, &[DevSup])> = vec![("ai", &ROWS[..])];
    let ioc = IocBuilder::new()
        .register_dynamic_device_support(&devices, move |ctx: &DeviceSupportContext| {
            (ctx.dtyp == "dev").then(|| {
                Box::new(Dev {
                    inp: ctx.inp.to_owned(),
                    shared: made.clone(),
                    pulses: None,
                }) as Box<dyn DeviceSupport>
            })
        })
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    *shared.db.lock().unwrap() = Some(db.clone());
    (db, shared)
}

fn get(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// The put callback completes with the record the cycle drives, not at the
/// refusal; PUTF and the pending RPRO are the cycle's to clear.
#[epics_macros_rs::epics_test]
async fn a_refusal_inside_the_record_s_own_cycle_leaves_that_cycle_whole() {
    let (db, shared) = ioc(r#"
record(ai, "A") { field(DTYP, "dev") field(INP, "@self") field(FLNK, "P") }
record(ai, "P") { field(DTYP, "dev") field(INP, "@queue") }
"#)
    .await;
    db.get_record("A").unwrap().write().common.rpro = 1;
    let of = db.clone();
    let put = std::thread::spawn(move || {
        block_on_sync(of.put_record_field_from_ca("A", "PROC", EpicsValue::Long(1)))
            .expect("a plain thread")
            .unwrap()
    })
    .join()
    .unwrap();
    assert_eq!(
        *shared.asked.lock().unwrap(),
        [(true, 1, "Request is Blocked".to_string())]
    );
    assert!(matches!(put, ProcessCompletion::Async(_)), "{put:?}");
    for field in ["A.PACT", "A.PUTF", "A.RPRO"] {
        assert_eq!(get(&db, field), 0.0, "{field}");
    }
}

/// C's callback runs `prset->process`, whose end releases PACT, drives FLNK
/// and processes the record again for a put that came meanwhile.
#[epics_macros_rs::epics_test]
async fn a_refused_completion_ends_its_cycle() {
    let (db, shared) = ioc(r#"
record(ai, "A") { field(DTYP, "dev") field(INP, "@queue") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#)
    .await;
    let proc = || db.put_record_field_from_ca_no_notify("A", "PROC", EpicsValue::Long(1));
    proc().await.unwrap();
    proc().await.unwrap();
    assert_eq!((get(&db, "A.PACT"), get(&db, "A.RPRO")), (1.0, 1.0));
    let done = shared.queued.lock().unwrap().pop().unwrap();

    let rec = db.get_record("A").unwrap();
    let hold = rec.lock_record().acquire();
    let dev = rec.write().device.lend(LentTo::Init).unwrap();
    done.reprocess_now();
    for field in ["A.PACT", "A.PUTF", "A.RPRO"] {
        assert_eq!(get(&db, field), 0.0, "{field}");
    }
    assert_eq!(get(&db, "N"), 1.0, "FLNK ran");
    assert!(!rec.read().owes_passes(), "that cycle is over");
    rec.write().device.give_back(dev);
    drop(hold);

    let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while shared.queued.lock().unwrap().is_empty() {
        assert!(std::time::Instant::now() < deadline, "RPRO was lost");
        crate::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_command_that_panics_outside_a_cycle_ends_its_loan() {
    let (db, _) = ioc(r#"record(ai, "A") { field(DTYP, "dev") field(INP, "@x") }"#).await;
    let rec = db.get_record("A").unwrap();
    let command = ProcessAction::DeviceCommand {
        command: "the device's own fault",
        args: Vec::new(),
    };
    let call = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        db.execute_process_actions(b"A", &rec, [command], &mut ProcStack::new());
    }));
    assert!(call.is_err());
    assert!(rec.read().device.is_empty());
}

/// The init call does not hold the record, so another thread may.
#[epics_macros_rs::epics_test]
async fn an_init_that_panics_with_the_record_held_elsewhere_ends_its_loan() {
    struct Fails(Arc<Barrier>);
    impl DeviceSupport for Fails {
        fn lends_held(&self) -> bool {
            true
        }
        fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
            self.0.wait();
            self.0.wait();
            panic!("the device's own fault");
        }
        fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
            Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
        }
        fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
            Ok(())
        }
        fn dtyp(&self) -> &str {
            "dev"
        }
    }

    let (db, _) = ioc(r#"record(ai, "A") { field(DTYP, "dev") field(INP, "@x") }"#).await;
    let rec = db.get_record("A").unwrap();
    let step = Arc::new(Barrier::new(2));
    let (of, its, dev) = (db.clone(), rec.clone(), Box::new(Fails(step.clone())));
    let init = std::thread::spawn(move || wire_device_to_record(&of, &its, dev));
    step.wait();
    let hold = rec.lock_record().acquire();
    let asked = db.process_record_with_links_already_locked("A", &mut ProcStack::new());
    assert!(asked.is_ok() && !rec.read().holds_pact());
    step.wait();
    // absence-window: the init must not end in it
    std::thread::sleep(std::time::Duration::from_millis(50));
    let early = init.is_finished();
    drop(hold);
    assert!(init.join().is_err());
    assert!(!early && rec.read().device.is_empty());
    // C `aiRecord.c:143-147`: no device, PACT for good.
    let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !rec.read().holds_pact() {
        assert!(
            std::time::Instant::now() < deadline,
            "the pass it owes was lost"
        );
        crate::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
}

/// It would end that cycle for the device that has still to complete it.
#[epics_macros_rs::epics_test]
async fn an_owed_callback_leaves_a_cycle_begun_since_alone() {
    let (db, shared) = ioc(r#"
record(ai, "A") { field(DTYP, "dev") field(INP, "@queue") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#)
    .await;
    let rec = db.get_record("A").unwrap();
    let callback = db.async_handle().process_callback("A");
    let dev = rec.write().device.lend(LentTo::Init).unwrap();
    callback.process_now();
    rec.write().device.give_back(dev);
    db.put_record_field_from_ca_no_notify("A", "PROC", EpicsValue::Long(1))
        .await
        .unwrap();
    db.run_owed_passes(&rec);
    assert_eq!((get(&db, "A.PACT"), get(&db, "N")), (1.0, 0.0));

    let done = shared.queued.lock().unwrap().pop().unwrap();
    done.reprocess_now();
    assert_eq!((get(&db, "A.PACT"), get(&db, "N")), (0.0, 1.0));
}

/// `recGblCheckSimm` swaps SCAN and SSCN, and a move across I/O Intr asks the
/// device, as a put to SCAN does.
#[epics_macros_rs::epics_test]
async fn a_simm_put_that_would_ask_the_lent_device_is_refused() {
    let (db, _) = ioc(r#"
record(ai, "IN") { field(DTYP, "dev") field(INP, "@x") field(SSCN, "I/O Intr") }
record(ai, "OUT") { field(DTYP, "dev") field(INP, "@x") field(SSCN, "Passive") field(SCAN, "I/O Intr") }
record(ai, "NONE") { field(DTYP, "dev") field(INP, "@x") field(SCAN, "I/O Intr") }
"#)
    .await;
    let simm = |rec: &'static str| {
        db.put_record_field_from_ca_no_notify(rec, "SIMM", EpicsValue::String("YES".into()))
    };
    for (name, scan, sscn, refused) in [
        ("IN", ScanType::Passive, ScanType::IoIntr, true),
        ("OUT", ScanType::IoIntr, ScanType::Passive, true),
        ("NONE", ScanType::IoIntr, ScanType::IoIntr, false),
    ] {
        let rec = db.get_record(name).unwrap();
        let dev = rec.write().device.lend(LentTo::Init).unwrap();
        let put = simm(name).await.map(drop);
        if refused {
            assert!(
                matches!(&put, Err(CaError::SpecialRefused { field, .. }) if field == "SIMM"),
                "{name}: {put:?}"
            );
            assert_eq!(get(&db, &format!("{name}.SIMM")), 0.0, "{name}");
        } else {
            put.unwrap();
            assert_eq!(get(&db, &format!("{name}.SIMM")), 1.0, "{name}");
        }
        assert_eq!(rec.read().common.scan, scan, "{name}");
        rec.write().device.give_back(dev);
        if refused {
            simm(name).await.unwrap();
            assert_eq!(rec.read().common.scan, sscn, "{name}");
        }
    }
}

/// The device computes ESLO and EOFF for LINR LINEAR, also when this put is
/// the one that sets it.
#[epics_macros_rs::epics_test]
async fn a_refused_conversion_put_stores_nothing() {
    let (db, _) = ioc(r#"
record(ai, "TO") { field(DTYP, "dev") field(INP, "@x") field(EGUL, "3") }
record(ai, "IS") { field(DTYP, "dev") field(INP, "@x") field(EGUL, "3") field(LINR, "LINEAR") }
"#)
    .await;
    for (name, field, value, was, now) in [
        ("TO", "LINR", 2.0, 0.0, 2.0),
        ("IS", "EGUL", 5.0, 3.0, 5.0),
        ("IS", "LINR", 0.0, 2.0, 0.0),
    ] {
        let put = || db.put_record_field_from_ca_no_notify(name, field, EpicsValue::Double(value));
        let pv = format!("{name}.{field}");
        let rec = db.get_record(name).unwrap();
        let dev = rec.write().device.lend(LentTo::Init).unwrap();
        let refused = put().await.map(drop);
        assert!(
            matches!(&refused, Err(CaError::SpecialRefused { field: f, .. }) if f == field),
            "{pv}: {refused:?}"
        );
        assert_eq!(get(&db, &pv), was, "{pv}");
        rec.write().device.give_back(dev);
        put().await.unwrap();
        assert_eq!(get(&db, &pv), now, "{pv}");
    }
    assert_eq!(get(&db, "TO.EOFF"), 3.0);
}

/// The init of `A` asks for a process of its own record.
struct AsksForItself {
    name: String,
    db: PvDatabase,
    ready: bool,
    /// The records whose device was read before its init.
    early: Arc<Mutex<Vec<String>>>,
}

impl DeviceSupport for AsksForItself {
    fn set_record_info(&mut self, name: &str, _: ScanType) {
        self.name = name.to_owned();
    }
    fn lends_held(&self) -> bool {
        true
    }
    fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        if self.name == "A" {
            let db = self.db.clone();
            let asked = std::thread::spawn(move || {
                block_on_sync(db.put_record_field_from_ca_no_notify(
                    "A",
                    "PROC",
                    EpicsValue::Long(1),
                ))
                .expect("a plain thread")
            });
            asked.join().unwrap().unwrap();
        } else {
            // absence-window: no process is made in it
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
        self.ready = true;
        Ok(DeviceInitOutcome::ok())
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        if !self.ready {
            self.early.lock().unwrap().push(self.name.clone());
        }
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn dtyp(&self) -> &str {
        "dev"
    }
}

/// A database whose `dev` devices are [`AsksForItself`], and what they put
/// into `early`.
fn asks_for_itself() -> (PvDatabase, Arc<Mutex<Vec<String>>>) {
    let db = PvDatabase::new();
    let early = Arc::<Mutex<Vec<String>>>::default();
    let of = (db.clone(), early.clone());
    let make: DeviceSupportFactory = Box::new(move || {
        Box::new(AsksForItself {
            name: String::new(),
            db: of.0.clone(),
            ready: false,
            early: of.1.clone(),
        })
    });
    register_device_object_menu("ai", &ROWS);
    let factories = DeviceFactories::from([("ai".into(), HashMap::from([("dev", make)]))]);
    db.install_device_support_resolver(device_support_resolver(factories, None));
    (db, early)
}

async fn add_dev(db: &PvDatabase, name: &str, flnk: &str) {
    let fields = [("DTYP", "dev"), ("INP", "@x"), ("FLNK", flnk)];
    let fields = fields.map(|(f, v)| (f.to_string(), EpicsValue::String(v.into())));
    let ai = Box::new(crate::server::records::ai::AiRecord::new(0.0));
    db.add_loaded_record(name, ai, RecordLoad::from_common_fields(fields.into()))
        .await
        .unwrap();
}

async fn add_count(db: &PvDatabase) {
    let calc = Box::new(crate::server::records::calc::CalcRecord::new("VAL+1"));
    db.add_record("N", calc).await.unwrap();
}

/// Also with no build around the walk.
#[epics_macros_rs::epics_test]
async fn an_owed_pass_waits_for_the_devices_of_the_whole_load() {
    let (db, early) = asks_for_itself();
    db.begin_load().unwrap();
    for (name, flnk) in [("A", "C"), ("B", ""), ("C", "N")] {
        add_dev(&db, name, flnk).await;
    }
    add_count(&db).await;
    db.ioc_init().await;

    let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while get(&db, "N") == 0.0 {
        assert!(
            std::time::Instant::now() < deadline,
            "PACT of A, C: {:?}",
            ["A.PACT", "C.PACT"].map(|pv| get(&db, pv))
        );
        crate::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    assert_eq!(*early.lock().unwrap(), [""; 0]);
    assert_eq!(get(&db, "N"), 1.0);
}

/// Of a record added to a running IOC: its links are opened, and what its
/// `init_record` left to run is run, behind its device's init.
#[epics_macros_rs::epics_test]
async fn an_owed_pass_waits_for_the_rest_of_its_record_s_init() {
    let (db, _) = asks_for_itself();
    db.begin_load().unwrap();
    add_count(&db).await;
    db.ioc_init().await;

    let passes = Arc::new(Mutex::new(None));
    let seen = (db.clone(), passes.clone());
    db.schedule_record_init(b"A", async move {
        // absence-window: no pass is made in it
        crate::runtime::task::sleep(std::time::Duration::from_millis(100)).await;
        *seen.1.lock().unwrap() = Some(get(&seen.0, "N"));
    });
    add_dev(&db, "A", "N").await;
    assert_eq!(*passes.lock().unwrap(), Some(0.0));

    let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while get(&db, "N") == 0.0 {
        assert!(
            std::time::Instant::now() < deadline,
            "{}",
            get(&db, "A.PACT")
        );
        crate::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
    }
    assert_eq!(get(&db, "N"), 1.0);
}

/// An `ai` that logs the last step of a load's init and its processes.
struct Logs(Arc<Mutex<Vec<&'static str>>>);

impl Record for Logs {
    fn record_type(&self) -> &'static str {
        "ai"
    }
    fn init_links(&mut self, _: &CommonFields) {
        // absence-window: no process is made in it
        std::thread::sleep(std::time::Duration::from_millis(100));
        self.0.lock().unwrap().push("links");
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.0.lock().unwrap().push("process");
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, _: &str) -> Option<EpicsValue> {
        None
    }
    fn put_field(&mut self, _: &str, _: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &[]
    }
}

/// Of a record a load finds there already: that load initialises it again.
#[epics_macros_rs::epics_test]
async fn a_pass_refused_in_an_init_in_place_is_made_behind_it() {
    let (db, _) = asks_for_itself();
    let log = Arc::<Mutex<Vec<&'static str>>>::default();
    let init_and_pass = async || {
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while log.lock().unwrap().len() < 2 {
            assert!(std::time::Instant::now() < deadline);
            crate::runtime::task::sleep(std::time::Duration::from_millis(5)).await;
        }
        assert_eq!(
            std::mem::take(&mut *log.lock().unwrap()),
            ["links", "process"]
        );
    };
    let fields = [("DTYP", "dev"), ("INP", "@x")];
    let fields = fields.map(|(f, v)| (f.to_string(), EpicsValue::String(v.into())));
    let load = RecordLoad::from_common_fields(fields.into());
    db.add_loaded_record("A", Box::new(Logs(log.clone())), load)
        .await
        .unwrap();
    init_and_pass().await;

    let again = r#"record(ai, "A") { field(DESC, "again") }"#;
    IocBuilder::new()
        .with_database(Arc::new(db))
        .db_string(again, &HashMap::new())
        .unwrap()
        .load()
        .await
        .unwrap();
    init_and_pass().await;
}

/// An `ai` whose read is answered later: the process owed beside the callback
/// begins a cycle, in which the callback would find nothing to end.
#[epics_macros_rs::epics_test]
async fn an_owed_callback_runs_before_an_owed_process() {
    let (db, shared) = ioc(r#"
record(ai, "A") { field(DTYP, "dev") field(INP, "@queue") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#)
    .await;
    let rec = db.get_record("A").unwrap();
    let callback = db.async_handle().process_callback("A");
    let dev = rec.write().device.lend(LentTo::Init).unwrap();
    let put = db.put_record_field_from_ca_no_notify("A", "PROC", EpicsValue::Long(1));
    put.await.unwrap();
    callback.process_now();
    rec.write().device.give_back(dev);
    db.run_owed_passes(&rec);
    let ended = shared.queued.lock().unwrap().len();
    assert_eq!((get(&db, "A.PACT"), get(&db, "N"), ended), (1.0, 1.0, 1));
}
