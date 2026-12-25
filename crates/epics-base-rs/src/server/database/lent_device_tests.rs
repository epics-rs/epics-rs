//! A request that finds the record's device out in a call fails, and changes
//! nothing of a cycle the record is in.

use std::collections::HashMap;
use std::sync::{Arc, Barrier, Mutex};

use super::processing::{DeviceDone, DeviceDoneSource, HeldInstance, InitHold};
use super::{ProcStack, PvDatabase};
use crate::error::{CaError, CaResult};
use crate::runtime::sync::mpsc;
use crate::runtime::task::block_on_sync;
use crate::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, IoIntrCmd, LentTo, ReadStart,
    wire_device_to_record,
};
use crate::server::ioc_app::DeviceSupportContext;
use crate::server::ioc_builder::IocBuilder;
use crate::server::record::{
    CommonFields, DbLinkType, DevSup, Dset, ProcessAction, ProcessCompletion, Record, ScanType,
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
    step.wait();
    // absence-window: the init must not end in it
    std::thread::sleep(std::time::Duration::from_millis(50));
    let early = init.is_finished();
    drop(hold);
    assert!(init.join().is_err());
    assert!(!early && rec.read().device.is_empty());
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
