//! A record processed while its device support's `init_record` runs, by a line
//! the init runs (a StreamDevice protocol's `@init { exec "dbpf o 7"; }`) or
//! by another thread, is told that it is in its init: nothing stays set on
//! it, a put's value stays in its field, and the next process reaches the
//! device. A C StreamDevice IOC (EPICS 7.0.10.1-DEV) hangs in `iocInit` on
//! that line.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::log::{errlog_add_listener, errlog_flush, errlog_remove_listener};
use epics_base_rs::runtime::task::{BlockingBridge, block_on_sync};
use epics_base_rs::server::database::{FieldPut, InitHold, PvDatabase};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{
    DbLinkType, DevSup, Dset, ProcessCompletion, Record, ScanType,
};
use epics_base_rs::types::EpicsValue;

/// `calcout` is of the types whose C `process()` does not test its dset.
const DB: &str = r#"
record(longout, "o") { field(DTYP, "Lent") field(OUT, "@x") }
record(calcout, "k") { field(DTYP, "Lent") field(OUT, "@x") field(CALC, "7") }
record(ai, "i") { field(DTYP, "Lent") field(INP, "@x") }
record(longout, "no") { field(FLNK, "o") }
record(longout, "nk") { field(FLNK, "k") }
record(longout, "ni") { field(FLNK, "i") }
"#;

const LENT: [(&str, &str, i32); 3] = [("o", "longout", 7), ("k", "calcout", 7), ("i", "ai", 5)];

static LENT_DSET: DevSup = DevSup {
    name: "devLent",
    choice: "Lent",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 3, 4], true),
};

type Init =
    dyn Fn(&str, &mut InitHold<'_>, &Arc<PvDatabase>) -> CaResult<DeviceInitOutcome> + Send + Sync;
/// The records whose device was reached, with what it wrote or read.
type Reached = Arc<Mutex<Vec<(String, f64)>>>;

struct Lent {
    name: String,
    db: Arc<PvDatabase>,
    init: Arc<Init>,
    reached: Reached,
}

impl DeviceSupport for Lent {
    fn set_record_info(&mut self, name: &str, _: ScanType) {
        self.name = name.to_owned();
    }
    fn lends_held(&self) -> bool {
        true
    }
    fn init_held(&mut self, hold: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        (self.init)(&self.name, hold, &self.db)
    }
    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        record.put_field("VAL", EpicsValue::Double(5.0))?;
        self.reached.lock().unwrap().push((self.name.clone(), 5.0));
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, record: &mut dyn Record) -> CaResult<()> {
        let val = record.get_field("VAL").and_then(|v| v.to_f64()).unwrap();
        self.reached.lock().unwrap().push((self.name.clone(), val));
        Ok(())
    }
    fn dtyp(&self) -> &str {
        "Lent"
    }
}

/// `iocInit` over [`DB`] with `init` as every device's init, and what the
/// error log said meanwhile.
async fn ioc_init(init: Arc<Init>) -> (Arc<PvDatabase>, Reached, String) {
    let db = Arc::new(PvDatabase::new());
    let reached = Reached::default();
    let mut builder = IocBuilder::new().with_database(db.clone());
    for (_, record_type, _) in LENT {
        let (db, init, reached) = (db.clone(), init.clone(), reached.clone());
        builder = builder.register_device_support(record_type, &LENT_DSET, move || {
            Box::new(Lent {
                name: String::new(),
                db: db.clone(),
                init: init.clone(),
                reached: reached.clone(),
            })
        });
    }
    let log = Arc::new(Mutex::new(String::new()));
    let sink = log.clone();
    let listener = errlog_add_listener(move |m| sink.lock().unwrap().push_str(m));
    let ioc = builder
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    errlog_flush();
    errlog_remove_listener(listener);
    let log = log.lock().unwrap().clone();
    (db, reached, log)
}

fn get(db: &PvDatabase, pv: impl AsRef<[u8]>) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// Nothing of the refused process is left on `rec`, and its next one reaches
/// the device.
async fn is_alive(db: &PvDatabase, reached: &Reached, rec: &str, val: i32) {
    for field in ["PACT", "PUTF", "RPRO", "LCNT"] {
        assert_eq!(get(db, format!("{rec}.{field}")), 0.0, "{rec}.{field}");
    }
    reached.lock().unwrap().clear();
    db.put_record_field_from_ca_no_notify(rec, "PROC", EpicsValue::Long(1))
        .await
        .unwrap();
    assert_eq!(
        *reached.lock().unwrap(),
        [(rec.to_string(), f64::from(val))],
        "{rec}'s device is reached"
    );
    for field in ["PACT", "SEVR", "STAT", "UDF"] {
        assert_eq!(get(db, format!("{rec}.{field}")), 0.0, "{rec}.{field}");
    }
}

fn says_in_its_init(log: &str, rec: &str) -> usize {
    log.lines()
        .filter(|l| l.contains("Not initialized") && l.ends_with(&format!("PV: {rec}")))
        .count()
}

#[epics_macros_rs::epics_test]
async fn a_put_the_init_makes_through_its_hold_leaves_the_record_alive() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let said = Arc::new(Mutex::new(Vec::new()));
    let puts = said.clone();
    let (db, reached, log) = ioc_init(Arc::new(move |rec, hold, db| {
        let mut put = |pv: String, value| {
            let addr = db.async_handle().name_to_dbaddr(&pv, None).unwrap();
            let status = match hold.held(|held| held.db_put_field(&addr, value)) {
                FieldPut::Done(status) => status.map_err(|e| e.to_string()),
                FieldPut::Unheld(_) => panic!("{pv} is no link"),
            };
            puts.lock().unwrap().push((pv, status));
        };
        if rec == "o" {
            put("o.VAL".into(), EpicsValue::Long(7));
        }
        put(format!("{rec}.PROC"), EpicsValue::Long(1));
        put(format!("n{rec}.PROC"), EpicsValue::Long(1));
        Ok(DeviceInitOutcome::ok())
    }))
    .await;

    let refused = || Err("Not initialized".to_string());
    assert_eq!(
        *said.lock().unwrap(),
        [
            ("i.PROC".to_string(), refused()),
            ("ni.PROC".to_string(), Ok(())),
            ("k.PROC".to_string(), refused()),
            ("nk.PROC".to_string(), Ok(())),
            ("o.VAL".to_string(), refused()),
            ("o.PROC".to_string(), refused()),
            ("no.PROC".to_string(), Ok(())),
        ]
    );
    assert_eq!(get(&db, "o"), 7.0, "the put's value stays");
    for (rec, _, val) in LENT {
        let lines = if rec == "o" { 3 } else { 2 };
        assert_eq!(says_in_its_init(&log, rec), lines, "{rec} in\n{log}");
        is_alive(&db, &reached, rec, val).await;
    }
}

/// `f` on a thread of its own, the init waiting for it.
fn beside<R: Send + 'static>(f: impl FnOnce() -> R + Send + 'static) -> R {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || tx.send(f()).unwrap());
    rx.recv_timeout(fact_budget::FACT_BUDGET)
        .expect("the thread waits for the init")
}

#[epics_macros_rs::epics_test]
async fn another_thread_during_the_init_leaves_the_record_alive() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    // Unquoted in an iocsh line, where a backslash escapes.
    let out = dir.path().join("out").display().to_string();
    let out = out.replace('\\', "/");
    let bridge = BlockingBridge::capture();
    let (db, reached, log) = ioc_init(Arc::new(move |rec, _, db| {
        let (rec, db) = (rec.to_string(), db.clone());
        let (bridge, out) = (bridge.clone(), out.clone());
        beside(move || {
            let shell = IocShell::new(db.clone(), bridge);
            let mut lines = vec![
                format!("dbpf {rec}.PROC 1"),
                format!("dbtr {rec}"),
                format!("dbpf n{rec}.PROC 1"),
            ];
            if rec == "o" {
                lines.push("dbpf o 7".into());
            }
            for line in lines {
                let _ = shell.iocsh_cmd(format!("{line} > {out}"));
            }
            // A put callback completes, with no error for the process.
            let put = db.put_record_field_from_ca(&rec, "PROC", EpicsValue::Long(1));
            let done = block_on_sync(put).expect("a plain thread").unwrap();
            assert!(matches!(done, ProcessCompletion::Sync), "{done:?}");
        });
        Ok(DeviceInitOutcome::ok())
    }))
    .await;

    assert_eq!(get(&db, "o"), 7.0, "the put's value stays");
    for (rec, _, val) in LENT {
        // One for each process, and `dbtr`'s own (dbTest.c:494).
        let lines = if rec == "o" { 6 } else { 5 };
        assert_eq!(says_in_its_init(&log, rec), lines, "{rec} in\n{log}");
        is_alive(&db, &reached, rec, val).await;
    }
}

/// What the init itself answers decides afterwards, as in C: an `Err` leaves
/// PACT clear (`iocInit.c:570` drops the status), a `Dead` sets it.
#[epics_macros_rs::epics_test]
async fn a_failing_init_after_the_put_ends_as_without_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, reached, _) = ioc_init(Arc::new(|rec, hold, db| {
        let addr = db
            .async_handle()
            .name_to_dbaddr(format!("{rec}.PROC"), None)
            .unwrap();
        let _ = hold.held(|held| held.db_put_field(&addr, EpicsValue::Long(1)));
        match rec {
            "o" => Err(CaError::InvalidValue("the init fails".into())),
            "k" => Ok(DeviceInitOutcome::ok()),
            _ => Ok(DeviceInitOutcome::Dead { alarm: None }),
        }
    }))
    .await;
    assert_eq!(get(&db, "o.PACT"), 0.0);
    db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(8))
        .await
        .unwrap();
    assert_eq!(*reached.lock().unwrap(), [("o".to_string(), 8.0)]);
    assert_eq!(get(&db, "i.PACT"), 1.0);
    is_alive(&db, &reached, "k", 7).await;
}

/// A device-link put would hand the record another device while its own is
/// out: it is refused with the link as it was, and the device stays.
#[epics_macros_rs::epics_test]
async fn a_device_link_put_during_the_init_is_refused() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, reached, _) = ioc_init(Arc::new(|rec, _, db| {
        let (rec, db) = (rec.to_string(), db.clone());
        beside(move || {
            let link = if rec == "i" { "INP" } else { "OUT" };
            let put =
                db.put_record_field_from_ca_no_notify(&rec, link, EpicsValue::String("@y".into()));
            let put = block_on_sync(put).expect("a plain thread");
            let refused = put.expect_err("the device is in its init");
            assert!(refused.to_string().contains("Not initialized"), "{refused}");
        });
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    for (rec, _, val) in LENT {
        let link = if rec == "i" { "INP" } else { "OUT" };
        assert_eq!(
            db.get_pv(format!("{rec}.{link}")).unwrap(),
            EpicsValue::String("@x".into())
        );
        if rec == "o" {
            db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(val))
                .await
                .unwrap();
        }
        is_alive(&db, &reached, rec, val).await;
    }
}
