//! `recDynLink.c`'s two tasks serve no command until `iocRun` sets
//! `interruptAccept` (`:838-842,938-942`), so a swait's links are opened
//! after autosave's second pass and after the PINI pass: no input event can
//! process it, and no output of it can reach its target, before then.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::record::{FieldDesc, Record};
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// Hold the calling thread until `done`, for at most a fifth of a second:
/// long enough for a link to open and its first event to process the swait.
fn hold_until(done: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(Duration::from_millis(200));
    while !done() && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(1));
    }
}

async fn wait_for(db: &PvDatabase, pv: &str, value: f64) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(db, pv) != value {
        assert!(
            Instant::now() < deadline,
            "{pv} is {}, not {value}",
            num(db, pv)
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

/// Two swaits of one start, held after iocInit's device init for as long as
/// links that do not wait would need. `RS:W` (I/O Intr) starts from the
/// value restored then, not from the db file's; `PI:W` (PINI) finds no
/// output link in its PINI pass, and that put is not made up later. If the
/// first process of `RS:W` puts depends, as in C, on its output's search
/// having connected by then.
#[epics_macros_rs::epics_test]
async fn no_swait_link_is_open_before_the_run() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("restored.db");
    std::fs::write(
        &db_file,
        r#"
record(ao, "RS:IN") { field(VAL, "1") }
record(swait, "RS:W") {
    field(SCAN, "I/O Intr") field(INAN, "RS:IN") field(CALC, "A")
    field(OUTN, "RS:T") field(OOPT, "Every Time")
}
record(ao, "RS:T") { field(VAL, "100") }
record(swait, "PI:W") {
    field(PINI, "YES") field(CALC, "5") field(OUTN, "PI:T") field(OOPT, "Every Time")
}
record(ao, "PI:T") { field(VAL, "100") }
"#,
    )
    .unwrap();
    let before_restore = Arc::new(OnceLock::new());
    let seen = before_restore.clone();
    IocApplication::new()
        .port(56143)
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .startup_line(&format!("dbLoadRecords(\"{}\")", db_file.display()))
        .register_after_init_database(move |db| async move {
            hold_until(|| num(&db, "RS:T") != 100.0 && num(&db, "PI:W.OUTV") == 0.0);
            seen.set([num(&db, "RS:W"), num(&db, "RS:T"), num(&db, "PI:W.OUTV")])
                .unwrap();
            db.put_pv("RS:IN", EpicsValue::Double(7.0)).await.unwrap();
        })
        .run(move |config| async move {
            let db = &config.db;
            assert_eq!(
                *before_restore.get().unwrap(),
                [0.0, 100.0, 1.0],
                "RS:W, RS:T and PI:W.OUTV before the restore"
            );
            wait_for(db, "RS:W", 7.0).await;
            assert_ne!(num(db, "RS:T"), 1.0, "the db file's value was put");
            wait_for(db, "RS:W.OUTV", 0.0).await;
            db.put_pv_and_post("RS:IN", EpicsValue::Double(8.0))
                .await
                .unwrap();
            wait_for(db, "RS:T", 8.0).await;

            wait_for(db, "PI:W.OUTV", 0.0).await;
            assert_eq!(num(db, "PI:W"), 5.0, "the PINI pass has run");
            assert_eq!(num(db, "PI:T"), 100.0, "put by the PINI pass");
            db.put_record_field_from_ca("PI:W", "PROC", EpicsValue::Double(1.0))
                .await
                .unwrap();
            wait_for(db, "PI:T", 5.0).await;
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(epics_base_rs::server::ioc_app::ioc_shutdown(), 0);
}

/// Start an IOC of its own on `db_text` and hand its database to `served`,
/// the first thing to run after `iocInit`.
async fn started<F>(port: u16, db_text: &str, served: impl FnOnce(PvDatabase) -> F + Send + 'static)
where
    F: Future<Output = ()> + Send + 'static,
{
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("started.db");
    std::fs::write(&db_file, db_text).unwrap();
    IocApplication::new()
        .port(port)
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("slow", || Box::new(Slow))
        .startup_line(&format!("dbLoadRecords(\"{}\")", db_file.display()))
        .run(move |config| async move {
            served(config.db.as_ref().clone()).await;
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(epics_base_rs::server::ioc_app::ioc_shutdown(), 0);
}

async fn process(db: &PvDatabase, record: &str) {
    db.put_record_field_from_ca(record, "PROC", EpicsValue::Double(1.0))
        .await
        .unwrap();
}

static ASKED: AtomicBool = AtomicBool::new(false);

/// A source whose reads wait, as long as [`hold_until`] does, until a process
/// of its reader has been asked for.
struct Slow;

impl Record for Slow {
    fn record_type(&self) -> &'static str {
        "slow"
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        static VAL: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];
        VAL
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then(|| {
            hold_until(|| ASKED.load(Ordering::Relaxed));
            EpicsValue::Double(3.0)
        })
    }
    fn put_field(&mut self, name: &str, _: EpicsValue) -> CaResult<()> {
        Err(CaError::FieldNotFound(name.into()))
    }
}

/// A process asked for right after `iocInit` finds the links open, as it did
/// when they opened in `iocInit`: it reads its input and puts, once.
#[epics_macros_rs::epics_test]
async fn a_process_right_after_ioc_init_reaches_the_output() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = r#"
record(slow, "PR:IN") { }
record(swait, "PR:W") { field(INAN, "PR:IN") field(CALC, "A") field(OUTN, "PR:N.A") }
record(calc, "PR:N") { field(CALC, "VAL+1") }
"#;
    started(56144, db, |db| async move {
        process(&db, "PR:W").await;
        ASKED.store(true, Ordering::Relaxed);
        wait_for(&db, "PR:N", 1.0).await;
        assert_eq!(num(&db, "PR:N.A"), 3.0);
    })
    .await;
}

/// `iocInit` waits for no link that may never have a value: one whose filter
/// keeps the first back, and one no IOC here serves.
#[epics_macros_rs::epics_test]
async fn no_input_without_a_value_holds_ioc_init_up() {
    use epics_base_rs::server::database::filters::db_state_registry;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    db_state_registry().set("NV:S", false);
    let db = r#"
record(ao, "NV:IN") { field(VAL, "3") }
record(swait, "NV:W") {
    field(SCAN, "I/O Intr") field(CALC, "A")
    field(INAN, "NV:IN.{sync:{while:'NV:S'}}")
}
record(swait, "NV:R") { field(SCAN, "I/O Intr") field(INAN, "NV:REMOTE") field(CALC, "A") }
"#;
    started(56145, db, |db| async move {
        assert_eq!(num(&db, "NV:W"), 0.0);
        wait_for(&db, "NV:W.INAV", 0.0).await;
        db_state_registry().set("NV:S", true);
        db.put_pv_and_post("NV:IN", EpicsValue::Double(4.0))
            .await
            .unwrap();
        wait_for(&db, "NV:W", 4.0).await;
        assert_eq!(num(&db, "NV:R.INAV"), 1.0);
    })
    .await;
}
