//! A record processed while its device support's `init_record` runs, by a line
//! the init runs (a StreamDevice protocol's `@init { exec "dbpf o 7"; }`) or
//! by another thread, answers as a record with PACT does: a put's value stays
//! in its field and the process is made once when the init is over, a put with
//! completion is answered behind its own. Nothing stays set on the record. A C
//! StreamDevice IOC (EPICS 7.0.10.1-DEV) hangs in `iocInit` on that line.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::log::{errlog_add_listener, errlog_flush, errlog_remove_listener};
use epics_base_rs::runtime::sync::oneshot::error::{RecvError, TryRecvError};
use epics_base_rs::runtime::task::{BlockingBridge, block_on_sync, timeout};
use epics_base_rs::server::database::{FieldPut, InitHold, ProcStack, PvDatabase};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, wire_device_to_record,
};
use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::record::{
    DbLinkType, DevSup, Dset, ProcessCompletion, PutCallback, Record, ScanType,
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
record(calc, "fence") { field(CALC, "VAL+1") }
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
        let five = match record.get_field("VAL") {
            Some(EpicsValue::Long(_)) => EpicsValue::Long(5),
            _ => EpicsValue::Double(5.0),
        };
        record.put_field("VAL", five)?;
        self.reached.lock().unwrap().push((self.name.clone(), 5.0));
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn output_callback_readback(&self) -> bool {
        true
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
    ioc_init_of(DB, init).await
}

async fn ioc_init_of(records: &str, init: Arc<Init>) -> (Arc<PvDatabase>, Reached, String) {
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
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    scan_once_is_through(&db).await;
    errlog_flush();
    errlog_remove_listener(listener);
    let log = log.lock().unwrap().clone();
    (db, reached, log)
}

fn get(db: &PvDatabase, pv: impl AsRef<[u8]>) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// What was queued for the `scanOnce` thread before this call has run.
async fn scan_once_is_through(db: &PvDatabase) {
    let before = get(db, "fence");
    db.async_handle().scan_once("fence");
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while get(db, "fence") == before {
        assert!(std::time::Instant::now() < deadline, "scanOnce stands");
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(2)).await;
    }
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

    assert_eq!(
        *said.lock().unwrap(),
        [
            ("i.PROC".to_string(), Ok(())),
            ("ni.PROC".to_string(), Ok(())),
            ("k.PROC".to_string(), Ok(())),
            ("nk.PROC".to_string(), Ok(())),
            ("o.VAL".to_string(), Ok(())),
            ("o.PROC".to_string(), Ok(())),
            ("no.PROC".to_string(), Ok(())),
        ]
    );
    assert_eq!(get(&db, "o"), 7.0, "the put's value stays");
    assert_eq!(
        *reached.lock().unwrap(),
        LENT.map(|(rec, _, val)| (rec.to_string(), f64::from(val)))
            .into_iter()
            .rev()
            .collect::<Vec<_>>(),
        "one process each when its init is over"
    );
    for (rec, _, val) in LENT {
        assert_eq!(says_in_its_init(&log, rec), 0, "{rec} in\n{log}");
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
    let waiting = Arc::new(Mutex::new(Vec::new()));
    let waits = waiting.clone();
    let (db, reached, log) = ioc_init(Arc::new(move |rec, _, db| {
        let (rec, db) = (rec.to_string(), db.clone());
        let (bridge, out, waits) = (bridge.clone(), out.clone(), waits.clone());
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
            waits
                .lock()
                .unwrap()
                .push(put_callback(&db, &rec, "PROC", 1));
        });
        Ok(DeviceInitOutcome::ok())
    }))
    .await;

    let waiting = std::mem::take(&mut *waiting.lock().unwrap());
    for done in waiting {
        answered(done).await.unwrap();
    }
    assert_eq!(get(&db, "o"), 7.0, "the put's value stays");
    let mut passes = std::mem::take(&mut *reached.lock().unwrap());
    passes.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(
        passes,
        [
            ("i", 5.0),
            ("i", 5.0),
            ("k", 7.0),
            ("k", 7.0),
            ("o", 7.0),
            ("o", 7.0)
        ]
        .map(|(rec, val)| (rec.to_string(), val)),
        "one process each when its init is over, and the put callback's own"
    );
    for (rec, _, val) in LENT {
        assert_eq!(says_in_its_init(&log, rec), 0, "{rec} in\n{log}");
        is_alive(&db, &reached, rec, val).await;
    }
}

async fn answered(done: PutCallback) -> Result<(), RecvError> {
    timeout(fact_budget::FACT_BUDGET, done)
        .await
        .expect("the put callback is never answered")
}

/// A put with completion from a plain thread, to a record that holds it back.
fn put_callback(db: &PvDatabase, rec: &str, field: &str, value: i32) -> PutCallback {
    let put = db.put_record_field_from_ca(rec, field, EpicsValue::Long(value));
    match block_on_sync(put).expect("a plain thread").unwrap() {
        ProcessCompletion::Async(mut done) => {
            let early = done.try_recv();
            assert!(matches!(early, Err(TryRecvError::Empty)), "{early:?}");
            done
        }
        done => panic!("{rec}.{field} is answered in its init: {done:?}"),
    }
}

/// `o` as a relative command: its client puts again what was refused.
#[epics_macros_rs::epics_test]
async fn a_command_put_in_the_init_reaches_the_device_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let refused = Arc::new(Mutex::new(0));
    let says = refused.clone();
    let (db, reached, _) = ioc_init(Arc::new(move |rec, _, db| {
        if rec == "o" {
            let (db, says) = (db.clone(), says.clone());
            beside(move || {
                for _ in 0..2 {
                    let put =
                        db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(7));
                    let put = block_on_sync(put).expect("a plain thread");
                    *says.lock().unwrap() += i32::from(put.is_err());
                }
            });
        }
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    let mut wanted = vec![("o".to_string(), 7.0)];
    let again = async || {
        db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(7))
            .await
            .unwrap()
    };
    if *refused.lock().unwrap() > 0 {
        again().await;
    }
    assert_eq!(*reached.lock().unwrap(), wanted, "one pass for both puts");
    again().await;
    wanted.push(wanted[0].clone());
    assert_eq!(*reached.lock().unwrap(), wanted, "one more");
}

#[epics_macros_rs::epics_test]
async fn an_out_link_into_the_init_is_good() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let records = format!(r#"{DB} record(longout, "lo") {{ field(OUT, "o PP") }}"#);
    let (db, reached, log) = ioc_init_of(
        &records,
        Arc::new(|rec, _, db| {
            if rec == "o" {
                let db = db.clone();
                beside(move || {
                    let put =
                        db.put_record_field_from_ca_no_notify("lo", "VAL", EpicsValue::Long(7));
                    block_on_sync(put).expect("a plain thread").unwrap();
                });
            }
            Ok(DeviceInitOutcome::ok())
        }),
    )
    .await;
    let alarm = ["lo.STAT", "lo.SEVR", "o.SEVR"].map(|pv| get(&db, pv));
    assert_eq!((alarm, says_in_its_init(&log, "o")), ([0.0; 3], 0), "{log}");
    assert_eq!(*reached.lock().unwrap(), [("o".to_string(), 7.0)]);
}

/// C `processNotifyCommon` (`dbNotify.c:225-231`): unwritten until the record
/// is free.
#[epics_macros_rs::epics_test]
async fn a_put_callback_in_the_init_is_answered_behind_its_pass() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let waiting = Arc::new(Mutex::new(None));
    let waits = waiting.clone();
    let (db, reached, _) = ioc_init(Arc::new(move |rec, _, db| {
        if rec == "o" {
            let its = db.clone();
            let mut done = beside(move || put_callback(&its, "o", "VAL", 7));
            // absence-window: no answer comes in it
            std::thread::sleep(std::time::Duration::from_millis(50));
            let early = (done.try_recv(), get(db, "o"));
            assert_eq!(early, (Err(TryRecvError::Empty), 0.0));
            *waits.lock().unwrap() = Some(done);
        }
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    let done = waiting.lock().unwrap().take().unwrap();
    answered(done).await.unwrap();
    assert_eq!(*reached.lock().unwrap(), [("o".to_string(), 7.0)]);
    is_alive(&db, &reached, "o", 7).await;
}

/// A put of 7 to `o`, then a put callback of 9.
fn put_7_and_callback_9(db: &Arc<PvDatabase>) -> PutCallback {
    let db = db.clone();
    beside(move || {
        let put = db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(7));
        block_on_sync(put).expect("a plain thread").unwrap();
        put_callback(&db, "o", "VAL", 9)
    })
}

/// What `o`'s device gets of the two made in its init, with `between` run once
/// that is over and before `scanInit`.
async fn a_put_and_a_put_callback(between: fn(&PvDatabase)) -> Vec<f64> {
    let made = Arc::new(Mutex::new(None::<(Arc<PvDatabase>, PutCallback)>));
    let hook = made.clone();
    init_hook_register(Arc::new(move |state| {
        if state == InitHookState::AfterFinishDevSup {
            between(&hook.lock().unwrap().as_ref().unwrap().0);
        }
    }));
    let makes = made.clone();
    let (db, reached, _) = ioc_init(Arc::new(move |rec, _, db| {
        if rec == "o" {
            *makes.lock().unwrap() = Some((db.clone(), put_7_and_callback_9(db)));
        }
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    let (_, done) = made.lock().unwrap().take().unwrap();
    answered(done).await.unwrap();
    let passes = std::mem::take(&mut *reached.lock().unwrap());
    is_alive(&db, &reached, "o", 9).await;
    passes.into_iter().map(|(_, val)| val).collect()
}

#[epics_macros_rs::epics_test]
async fn a_put_callback_in_the_init_comes_behind_the_put_before_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert_eq!(a_put_and_a_put_callback(|_| ()).await, [7.0, 9.0]);
}

/// The same on a running IOC, where the pass owed is not held back.
#[epics_macros_rs::epics_test]
async fn a_put_callback_in_a_later_init_comes_behind_the_put_before_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let waiting = Arc::new(Mutex::new(None));
    let waits = waiting.clone();
    let (_, reached) = init_anew(Arc::new(move |_, _, db| {
        *waits.lock().unwrap() = Some(put_7_and_callback_9(db));
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    let done = waiting.lock().unwrap().take().unwrap();
    answered(done).await.unwrap();
    assert_eq!(
        *reached.lock().unwrap(),
        [7.0, 9.0].map(|val| ("o".to_string(), val)),
    );
}

/// The end of any cycle restarts what waits for the record, but not before
/// the passes owed to it.
#[epics_macros_rs::epics_test]
async fn a_cycle_before_the_owed_pass_restarts_no_put_callback() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let passes = a_put_and_a_put_callback(|db| {
        let put = db.put_record_field_from_ca_no_notify("o", "PROC", EpicsValue::Long(1));
        std::thread::scope(|on| {
            on.spawn(|| block_on_sync(put).expect("a plain thread").unwrap());
        });
        // absence-window: no restart is made in it
        std::thread::sleep(std::time::Duration::from_millis(100));
    });
    assert_eq!(passes.await, [7.0, 7.0, 9.0]);
}

/// An `Err` leaves the record alive, so the put is made; a `Dead` one has PACT
/// for good, so it is not, and the client is told.
#[epics_macros_rs::epics_test]
async fn a_put_callback_in_an_init_that_fails_is_answered() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let waiting = Arc::new(Mutex::new(Vec::new()));
    let waits = waiting.clone();
    let (db, reached, _) = ioc_init(Arc::new(move |rec, _, db| {
        if rec == "k" {
            return Ok(DeviceInitOutcome::ok());
        }
        let (its, name) = (db.clone(), rec.to_string());
        let done = beside(move || put_callback(&its, &name, "VAL", 7));
        waits.lock().unwrap().push(done);
        match rec {
            "o" => Err(CaError::InvalidValue("the init fails".into())),
            _ => Ok(DeviceInitOutcome::Dead { alarm: None }),
        }
    }))
    .await;
    let waiting = std::mem::take(&mut *waiting.lock().unwrap());
    let [dead, failed] = waiting.try_into().unwrap();
    assert!(answered(dead).await.is_err());
    answered(failed).await.unwrap();
    assert_eq!(["i", "i.PACT"].map(|pv| get(&db, pv)), [0.0, 1.0]);
    assert_eq!(*reached.lock().unwrap(), [("o".to_string(), 7.0)]);
}

/// `o` gets a new device on a running IOC, with `init` as its init.
async fn init_anew(init: Arc<Init>) -> (Arc<PvDatabase>, Reached) {
    let (db, reached, _) = ioc_init(Arc::new(|_, _, _| Ok(DeviceInitOutcome::ok()))).await;
    let dev = Lent {
        name: "o".into(),
        db: db.clone(),
        init,
        reached: reached.clone(),
    };
    wire_device_to_record(&db, &db.get_record("o").unwrap(), Box::new(dev));
    (db, reached)
}

#[epics_macros_rs::epics_test]
async fn a_put_callback_in_the_init_is_answered_when_the_ioc_ends() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let waiting = Arc::new(Mutex::new(None));
    let waits = waiting.clone();
    let (db, reached) = init_anew(Arc::new(move |_, _, db| {
        *waits.lock().unwrap() = Some(put_7_and_callback_9(db));
        db.scan_control().stop();
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    let done = waiting.lock().unwrap().take().unwrap();
    assert!(answered(done).await.is_err());
    assert_eq!((get(&db, "o"), reached.lock().unwrap().len()), (7.0, 0));
    // Nothing is left that a later one would wait for.
    let later = db.put_record_field_from_ca("o", "VAL", EpicsValue::Long(9));
    if let ProcessCompletion::Async(done) = later.await.unwrap() {
        answered(done).await.unwrap();
    }
    assert_eq!(*reached.lock().unwrap(), [("o".to_string(), 9.0)]);
}

/// I/O Intr would ask the device for its list, and that is out.
#[epics_macros_rs::epics_test]
async fn a_refused_scan_put_in_the_init_owes_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, reached) = init_anew(Arc::new(|_, _, db| {
        let db = db.clone();
        beside(move || {
            let value = EpicsValue::String("I/O Intr".into());
            let put = db.put_record_field_from_ca_no_notify("o", "SCAN", value);
            let refused = block_on_sync(put).expect("a plain thread").unwrap_err();
            assert!(refused.to_string().contains("Not initialized"), "{refused}");
        });
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    scan_once_is_through(&db).await;
    let scan = get(&db, "o.SCAN");
    assert_eq!((scan, reached.lock().unwrap().len()), (0.0, 0));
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
    assert_eq!(
        *reached.lock().unwrap(),
        [("k".to_string(), 7.0), ("o".to_string(), 0.0)],
        "the processes asked for in the init"
    );
    db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(8))
        .await
        .unwrap();
    assert_eq!(reached.lock().unwrap()[2..], [("o".to_string(), 8.0)]);
    assert_eq!(get(&db, "i.PACT"), 1.0);
    is_alive(&db, &reached, "k", 7).await;
}

/// By a client, by a callback of the record's own and by a driver's
/// interrupt, which reads an output back.
#[epics_macros_rs::epics_test]
async fn each_kind_of_pass_asked_for_in_the_init_is_made_once_after_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (_, reached, _) = ioc_init(Arc::new(|rec, _, db| {
        let (rec, db) = (rec.to_string(), db.clone());
        beside(move || {
            let read_back = || {
                let mut stack = ProcStack::new();
                let pass = db.process_record_readback(&rec, &mut stack);
                block_on_sync(pass).expect("a plain thread").unwrap();
            };
            let call_back = || db.async_handle().process_callback(&rec).process_now();
            let process = || {
                let put = db.put_record_field_from_ca_no_notify(&rec, "PROC", EpicsValue::Long(1));
                block_on_sync(put).expect("a plain thread").unwrap();
            };
            for _ in 0..2 {
                match rec.as_str() {
                    "o" => {
                        read_back();
                        process();
                    }
                    "k" => call_back(),
                    _ => read_back(),
                }
            }
        });
        Ok(DeviceInitOutcome::ok())
    }))
    .await;
    assert_eq!(
        *reached.lock().unwrap(),
        [("i", 5.0), ("k", 7.0), ("o", 0.0), ("o", 5.0)].map(|(rec, val)| (rec.to_string(), val)),
        "o writes its 0 and reads the device's 5"
    );
}

/// C has no `scanOnce` thread before `scanInit` (`dbScan.c:206`): until then
/// a record later in the load has no device, and autosave has not restored
/// what a process would write.
#[epics_macros_rs::epics_test]
async fn a_pass_owed_by_an_init_waits_for_scan_init() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    // absence-window: no process is made in it
    let window = || std::thread::sleep(std::time::Duration::from_millis(100));
    let seen = Arc::new(Mutex::new((None::<Arc<PvDatabase>>, Vec::new())));
    let hook = seen.clone();
    init_hook_register(Arc::new(move |state| {
        if state == InitHookState::AfterFinishDevSup {
            window();
            let mut seen = hook.lock().unwrap();
            let read = ["a", "b", "c", "d"].map(|rec| get(seen.0.as_ref().unwrap(), rec));
            seen.1.push(read);
        }
    }));
    let its = seen.clone();
    let waiting = Arc::new(Mutex::new(None));
    let waits = waiting.clone();
    let (db, reached, _) = ioc_init_of(
        r#"
record(ai, "a") { field(DTYP, "Lent") field(INP, "@x") field(FLNK, "b") }
record(ai, "b") { field(DTYP, "Lent") field(INP, "@x") field(FLNK, "c") }
record(ai, "c") { field(DTYP, "Lent") field(INP, "@x") }
record(ai, "d") { field(DTYP, "Lent") field(INP, "@x") }
record(calc, "fence") { field(CALC, "VAL+1") }
"#,
        Arc::new(move |rec, _, db| {
            if rec == "a" {
                its.lock().unwrap().0 = Some(db.clone());
                db.async_handle().scan_once("b");
                let db = db.clone();
                beside(move || db.async_handle().process_callback("a").process_now());
            }
            if rec == "d" {
                let db = db.clone();
                *waits.lock().unwrap() = Some(beside(move || put_callback(&db, "d", "PROC", 1)));
            }
            window();
            Ok(DeviceInitOutcome::ok())
        }),
    )
    .await;
    let done = waiting.lock().unwrap().take().unwrap();
    answered(done).await.unwrap();
    assert_eq!(seen.lock().unwrap().1, [[0.0; 4]], "before scanInit");
    assert_eq!(
        *reached.lock().unwrap(),
        ["b", "c", "a", "b", "c", "d"].map(|rec| (rec.to_string(), 5.0)),
        "in the order they were asked for"
    );
    for rec in ["a", "b", "c"] {
        assert_eq!(get(&db, format!("{rec}.PACT")), 0.0, "{rec}");
    }
}

#[epics_macros_rs::epics_test]
async fn an_init_that_refused_nothing_owes_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, reached, _) = ioc_init(Arc::new(|_, _, _| Ok(DeviceInitOutcome::ok()))).await;
    assert_eq!(*reached.lock().unwrap(), []);
    for (rec, _, val) in LENT {
        if rec == "o" {
            db.put_record_field_from_ca_no_notify("o", "VAL", EpicsValue::Long(val))
                .await
                .unwrap();
        }
        is_alive(&db, &reached, rec, val).await;
        scan_once_is_through(&db).await;
        assert_eq!(
            reached.lock().unwrap().len(),
            1,
            "{rec}: asked for after it"
        );
    }
}

/// A device-link put would hand the record another device while its own is
/// out: it is refused with the link as it was, the device stays, and nothing
/// is made later.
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
    assert_eq!(*reached.lock().unwrap(), []);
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
