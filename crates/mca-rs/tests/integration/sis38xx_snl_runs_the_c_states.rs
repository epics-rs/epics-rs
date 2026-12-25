//! The compiled `SIS38XX_SNL.st` on `SIS38XX_soft.db`, started as
//! `seq SIS38XX_SNL, "P=SIS:,R=mca,NUM_SIGNALS=<n>,FIELD=READ"`. The reads,
//! puts and lines each case checks are the ones a C IOC (seq 2.2.9,
//! `mcaRecord.c`, `devMCA_soft.c`, busy, asyn) gave for the same db, macros
//! and puts.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::{self, BlockingBridge};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

const DEBUG_CHILD: &str = "SIS38XX_SNL_DEBUG_CHILD";

struct Ioc {
    db: Arc<PvDatabase>,
    _scan: ScanOwner,
}

/// `SIS38XX_soft.db` with `P=SIS:,R=mca` past `iocInit`, then the program
/// with `NUM_SIGNALS=num_signals`, started by the shell's `seq`.
async fn boot(num_signals: &str) -> Ioc {
    boot_with(num_signals, "").await
}

/// [`boot`] with the records of `extra` too.
async fn boot_with(num_signals: &str, extra: &str) -> Ioc {
    mca_rs::register_sis38xx_dbd();
    let (mca, mca_factory) = mca_rs::mca_record_factory();
    let (asyn, asyn_factory) = asyn_rs::asyn_record::asyn_record_factory();
    let macros = HashMap::from([("P".into(), "SIS:".into()), ("R".into(), "mca".into())]);
    let (db, _) = IocBuilder::new()
        .register_record_type(mca, mca_factory)
        .register_record_type(asyn, asyn_factory)
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_device_support("mca", &mca_rs::DEV_MCA_SOFT, || Box::new(mca_rs::SoftMca))
        .db_string(include_str!("../SIS38XX_soft.db"), &macros)
        .unwrap()
        .db_string(extra, &macros)
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let scan = ScanOwner::start(db.clone());
    let seq = format!(r#"seq SIS38XX_SNL, "P=SIS:,R=mca,NUM_SIGNALS={num_signals},FIELD=READ""#);
    let shell_db = db.clone();
    let bridge = BlockingBridge::capture();
    let result = task::spawn_blocking(move || IocShell::new(shell_db, bridge).execute_line(&seq))
        .await
        .unwrap();
    match result {
        Ok(CommandOutcome::Continue) => {}
        Ok(_) => panic!("seq: failed"),
        Err(e) => panic!("seq: {e}"),
    }
    Ioc { db, _scan: scan }
}

/// Poll `probe` for up to ten seconds.
async fn eventually(mut probe: impl FnMut() -> bool) -> bool {
    for _ in 0..1000 {
        if probe() {
            return true;
        }
        task::sleep(Duration::from_millis(10)).await;
    }
    false
}

fn value(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

/// How many times each mca record has processed.
fn reads(db: &PvDatabase) -> [f64; 2] {
    [value(db, "SIS:mca1:reads"), value(db, "SIS:mca2:reads")]
}

/// A `caput` of `v` to `record.field`, then a quarter second for the
/// program to answer.
async fn put(db: &PvDatabase, record: &str, field: &str, v: u16) {
    db.put_record_field_from_ca_no_notify(record, field, EpicsValue::Enum(v))
        .await
        .unwrap();
    task::sleep(Duration::from_millis(250)).await;
}

/// Once every channel connects the program sets SNL_Connected and, for the
/// first HardwareAcquiring monitor (Done), reads each array and clears
/// Acquiring. HardwareAcquiring going to Acquiring reads nothing; going back
/// to Done reads each array again and clears Acquiring.
#[epics_base_rs::epics_test]
async fn a_hardware_stop_reads_every_array_and_clears_acquiring() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = boot("2").await;
    let db = &ioc.db;
    assert!(eventually(|| value(db, "SIS:SNL_Connected") == 1.0).await);
    assert!(eventually(|| reads(db) == [1.0, 1.0]).await);
    // The last put of the program's first pass, which would undo the next one.
    assert!(eventually(|| value(db, "SIS:Acquiring.UDF") == 0.0).await);

    put(db, "SIS:Acquiring", "VAL", 1).await;
    put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
    assert_eq!(reads(db), [1.0, 1.0]);
    assert_eq!(value(db, "SIS:Acquiring"), 1.0);

    put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
    assert!(eventually(|| reads(db) == [2.0, 2.0]).await);
    assert!(eventually(|| value(db, "SIS:Acquiring") == 0.0).await);
}

/// A StartAll within the next read of mca1, by the bits of `arm`: 1 the
/// hardware starts, 2 it is done again at once, 4 it starts 0.1 s later only,
/// 8 Acquiring is set, as StartAll does last. The read lasts until then: its
/// put callback waits for `hold`, and for nothing the event scan processes.
const START_IN_A_READ: &str = r#"
record(calc, "$(P)$(R)1:reads") { field(FLNK, "$(P)keep") }
record(ao, "$(P)arm") { }
record(busy, "$(P)hold") { field(ZNAM, "Done") field(ONAM, "Busy") }
record(calcout, "$(P)keep") {
  field(INPA, "$(P)arm") field(CALC, "A") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)hold PP") field(FLNK, "$(P)go")
}
record(calcout, "$(P)go") {
  field(INPA, "$(P)arm") field(CALC, "A") field(OOPT, "When Non-zero") field(OEVT, "start")
}
record(fanout, "$(P)start") {
  field(SCAN, "Event") field(EVNT, "start")
  field(LNK1, "$(P)hw1") field(LNK2, "$(P)hw0") field(LNK3, "$(P)late")
  field(LNK4, "$(P)set") field(LNK5, "$(P)disarm") field(LNK6, "$(P)release")
}
record(calcout, "$(P)release") {
  field(CALC, "0") field(OUT, "$(P)hold PP")
}
record(calcout, "$(P)hw1") {
  field(INPA, "$(P)arm") field(CALC, "A&1") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)HardwareAcquiring PP")
}
record(calcout, "$(P)hw0") {
  field(INPA, "$(P)arm") field(CALC, "A&2") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "0") field(OUT, "$(P)HardwareAcquiring PP")
}
record(calcout, "$(P)late") {
  field(INPA, "$(P)arm") field(CALC, "A&4") field(OOPT, "When Non-zero") field(ODLY, "0.1")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)HardwareAcquiring PP")
}
record(calcout, "$(P)set") {
  field(INPA, "$(P)arm") field(CALC, "A&8") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)Acquiring PP")
}
record(calcout, "$(P)disarm") {
  field(INPA, "$(P)arm") field(CALC, "A") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "0") field(OUT, "$(P)arm")
}
"#;

/// Until the program has served all that was asked of it before.
async fn served(db: &PvDatabase) {
    put(db, "SIS:DoReadAll", "VAL", 1).await;
    assert!(eventually(|| value(db, "SIS:DoReadAll") == 0.0).await);
}

/// The stop of the run before does not end a run that was started while its
/// arrays were read, whether the hardware starts before Acquiring is set or
/// after it; the new run's own stop does. C puts Acquiring to Done at the end
/// of the reads.
#[epics_base_rs::epics_test]
async fn a_run_started_in_the_reads_stays_acquiring() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = boot_with("2", START_IN_A_READ).await;
    let db = &ioc.db;
    assert!(eventually(|| value(db, "SIS:Acquiring.UDF") == 0.0).await);

    for arm in [1 + 8, 4 + 8] {
        put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
        put(db, "SIS:Acquiring", "VAL", 1).await;
        put(db, "SIS:arm", "VAL", arm).await;
        put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
        assert!(eventually(|| value(db, "SIS:HardwareAcquiring") == 1.0).await);
        served(db).await;
        assert_eq!(value(db, "SIS:Acquiring"), 1.0, "start {arm}");

        put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
        assert!(eventually(|| value(db, "SIS:Acquiring") == 0.0).await);
    }
}

/// Acquiring set in the reads goes back to Done also when the hardware is
/// done before it is set, or does not start.
#[epics_base_rs::epics_test]
async fn a_start_in_the_reads_without_a_run_ends() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = boot_with("2", START_IN_A_READ).await;
    let db = &ioc.db;
    assert!(eventually(|| value(db, "SIS:Acquiring.UDF") == 0.0).await);

    for arm in [1 + 2 + 8, 8] {
        put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
        put(db, "SIS:Acquiring", "VAL", 1).await;
        put(db, "SIS:arm", "VAL", arm).await;
        put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
        assert!(eventually(|| value(db, "SIS:arm") == 0.0).await);
        assert!(
            eventually(|| value(db, "SIS:Acquiring") == 0.0).await,
            "start {arm}"
        );
    }
}

/// DoReadAll set to Read reads each array and is put back to Done; set to
/// Done it reads nothing.
#[epics_base_rs::epics_test]
async fn do_read_all_reads_every_array_and_resets() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = boot("2").await;
    let db = &ioc.db;
    assert!(eventually(|| reads(db) == [1.0, 1.0]).await);

    put(db, "SIS:DoReadAll", "VAL", 1).await;
    assert!(eventually(|| reads(db) == [2.0, 2.0]).await);
    assert!(eventually(|| value(db, "SIS:DoReadAll") == 0.0).await);

    put(db, "SIS:DoReadAll", "VAL", 0).await;
    assert_eq!(reads(db), [2.0, 2.0]);
}

/// DoReadAll set to Read again while the arrays are read, in the read of the
/// first and of the last one.
#[epics_base_rs::epics_test]
async fn a_read_asked_for_in_the_reads_is_done_too() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const AGAIN: &str = r#"
record(calc, "$(P)$(R)1:reads") { field(FLNK, "$(P)in1") }
record(calc, "$(P)$(R)2:reads") { field(FLNK, "$(P)in2") }
record(ao, "$(P)arm") { }
record(calcout, "$(P)in1") {
  field(INPA, "$(P)arm") field(CALC, "A=1") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)DoReadAll PP") field(FLNK, "$(P)off1")
}
record(calcout, "$(P)off1") {
  field(INPA, "$(P)arm") field(CALC, "A=1") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "0") field(OUT, "$(P)arm")
}
record(calcout, "$(P)in2") {
  field(INPA, "$(P)arm") field(CALC, "A=2") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "1") field(OUT, "$(P)DoReadAll PP") field(FLNK, "$(P)off2")
}
record(calcout, "$(P)off2") {
  field(INPA, "$(P)arm") field(CALC, "A=2") field(OOPT, "When Non-zero")
  field(DOPT, "Use OCAL") field(OCAL, "0") field(OUT, "$(P)arm")
}
"#;
    let ioc = boot_with("2", AGAIN).await;
    let db = &ioc.db;
    assert!(eventually(|| value(db, "SIS:Acquiring.UDF") == 0.0).await);

    for arm in [1, 2] {
        let before = reads(db)[0];
        put(db, "SIS:arm", "VAL", arm).await;
        put(db, "SIS:DoReadAll", "VAL", 1).await;
        assert!(eventually(|| value(db, "SIS:DoReadAll") == 0.0).await);
        // absence-window: it is read twice, not without end
        task::sleep(Duration::from_millis(300)).await;
        assert_eq!(value(db, "SIS:arm"), 0.0);
        assert_eq!(reads(db), [before + 2.0; 2], "again in read {arm}");
    }
}

/// SIS38XX.template asks for a read at its scan rate while Acquiring is set:
/// with reads that last longer there is always one to do.
#[epics_base_rs::epics_test]
async fn reads_asked_for_without_a_pause_let_the_run_end() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const SCANNED: &str = r#"
record(calc, "$(P)$(R)2:reads") { field(FLNK, "$(P)scanned") }
record(calcout, "$(P)scanned") {
  field(INPA, "$(P)Acquiring") field(CALC, "A") field(OOPT, "When Non-zero")
  field(OUT, "$(P)DoReadAll PP")
}
"#;
    let ioc = boot_with("2", SCANNED).await;
    let db = &ioc.db;
    assert!(eventually(|| value(db, "SIS:Acquiring.UDF") == 0.0).await);
    put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
    put(db, "SIS:Acquiring", "VAL", 1).await;
    put(db, "SIS:DoReadAll", "VAL", 1).await;
    put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
    assert!(eventually(|| value(db, "SIS:Acquiring") == 0.0).await);
}

/// With an array record missing the program waits for it, so it never
/// sets SNL_Connected and answers neither trigger.
#[epics_base_rs::epics_test]
async fn a_missing_array_record_holds_the_program() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = boot("3").await;
    let db = &ioc.db;
    task::sleep(Duration::from_millis(500)).await;
    put(db, "SIS:DoReadAll", "VAL", 1).await;
    put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
    put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
    assert_eq!(value(db, "SIS:SNL_Connected"), 0.0);
    assert_eq!(reads(db), [0.0, 0.0]);
    assert_eq!(value(db, "SIS:DoReadAll"), 1.0);
}

/// The lines the program prints: its connection, and with Asyn.TB1 set,
/// each trigger it takes; for an illegal NUM_SIGNALS, why it stops.
#[epics_base_rs::epics_test]
async fn the_program_prints_what_c_prints() {
    if !own_process::is_child() {
        for (case, lines) in [
            (
                "2",
                &[
                    "SIS: All channels connected.",
                    "SIS.st: Read array data",
                    "SIS.st: HardwareAcquiringMon, HardwareAcquiring=1",
                    "SIS.st: HardwareAcquiringMon, HardwareAcquiring=0",
                ][..],
            ),
            (
                "0",
                &[
                    "NUM_SIGNALS is illegal.",
                    ">>>>>>>>>>>>>> SIS is dead. <<<<<<<<<<<<<<",
                ],
            ),
            (
                "33",
                &[
                    "NUM_SIGNALS is illegal.",
                    ">>>>>>>>>>>>>> SIS is dead. <<<<<<<<<<<<<<",
                ],
            ),
        ] {
            let mut child = own_process::Child::of_this_test();
            child.command().env(DEBUG_CHILD, case);
            let out = child.output();
            let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
            assert!(
                out.status.success(),
                "{stdout}\n{}",
                String::from_utf8_lossy(&out.stderr)
            );
            let printed: Vec<_> = stdout
                .lines()
                .filter(|l| l.starts_with("SIS") || l.contains("NUM_SIGNALS") || l.contains(">>>"))
                .collect();
            assert_eq!(printed, lines, "NUM_SIGNALS={case}\n{stdout}");
        }
        return;
    }
    let case = std::env::var(DEBUG_CHILD).expect("the parent names a case");
    let ioc = boot(&case).await;
    let db = &ioc.db;
    if case != "2" {
        task::sleep(Duration::from_millis(500)).await;
        assert_eq!(reads(db), [0.0, 0.0]);
        return;
    }
    assert!(eventually(|| reads(db) == [1.0, 1.0]).await);
    put(db, "SIS:Asyn", "TB1", 1).await;
    put(db, "SIS:DoReadAll", "VAL", 1).await;
    assert!(eventually(|| reads(db) == [2.0, 2.0]).await);
    put(db, "SIS:HardwareAcquiring", "VAL", 1).await;
    put(db, "SIS:HardwareAcquiring", "VAL", 0).await;
    assert!(eventually(|| reads(db) == [3.0, 3.0]).await);
}
