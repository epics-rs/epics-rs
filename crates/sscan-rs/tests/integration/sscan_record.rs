//! The sscan record driving records of its own database: 1-D and 2-D step
//! scans, table and fly scans, abort and pause, the after-scan move, monitors
//! posted mid-scan, and the C defects the port does not copy.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ScanType;
use epics_base_rs::types::EpicsValue;

const PLANT: &str = r#"
record(ao, "M") {
  field(PREC, "3")
  field(DRVH, "100")
  field(DRVL, "-100")
}
record(ao, "M2") {
  field(PREC, "3")
  field(DRVH, "100")
  field(DRVL, "-100")
}
record(calc, "D") {
  field(INPA, "M NPP")
  field(INPB, "M2 NPP")
  field(CALC, "A*10+B")
}
record(calc, "PEAK") {
  field(INPA, "M NPP")
  field(CALC, "5-ABS(A-3)")
}
"#;

async fn ioc(scans: &str) -> Arc<PvDatabase> {
    let (name, factory) = sscan_rs::sscan_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .db_string(&format!("{PLANT}{scans}"), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

fn f64_of(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn str_of(db: &PvDatabase, pv: &str) -> String {
    db.get_pv(pv).unwrap().text_g()
}

fn arr(db: &PvDatabase, pv: &str, n: usize) -> Vec<f64> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::DoubleArray(v) => v.iter().take(n).copied().collect(),
        EpicsValue::FloatArray(v) => v.iter().take(n).map(|x| f64::from(*x)).collect(),
        other => panic!("{pv}: {other:?}"),
    }
}

fn text_of(db: &PvDatabase, pv: &str) -> String {
    db.get_pv(pv).unwrap().text_g().to_string()
}

async fn wait_until(what: &str, mut f: impl FnMut() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !f() {
        assert!(std::time::Instant::now() < deadline, "{what} never held");
        sleep(Duration::from_millis(10)).await;
    }
}

async fn put(db: &PvDatabase, pv: &str, v: EpicsValue) {
    db.put_pv(pv, v).await.unwrap();
}

async fn connected(db: &PvDatabase, scan: &str, fields: &[&str]) {
    for f in fields {
        let pv = format!("{scan}.{f}");
        wait_until(&pv, || f64_of(db, &pv) == 0.0).await;
    }
}

/// `dbPutField(scan.field, v)`: the put, and the pass `pp(TRUE)` asks for.
async fn put_field(db: &PvDatabase, scan: &str, field: &str, v: EpicsValue) {
    db.put_record_field_from_ca_no_notify(scan, field, v)
        .await
        .unwrap();
}

async fn start(db: &PvDatabase, scan: &str) {
    put_field(db, scan, "EXSC", EpicsValue::Short(1)).await;
}

async fn finished(db: &PvDatabase, scan: &str) {
    // Of a scan that waits for a link DATA and BUSY are still the last one's.
    let exsc = format!("{scan}.EXSC");
    wait_until(&exsc, || f64_of(db, &exsc) == 0.0).await;
    let data = format!("{scan}.DATA");
    let busy = format!("{scan}.BUSY");
    wait_until(&data, || f64_of(db, &data) == 1.0).await;
    wait_until(&busy, || f64_of(db, &busy) == 0.0).await;
}

/// [`finished`] for a scan of many points, with the budget for each of them: a
/// slow machine takes minutes for them all, a deadlock ends them at one.
async fn finished_point_by_point(db: &PvDatabase, scan: &str) {
    let [exsc, cpt] = ["EXSC", "CPT"].map(|field| format!("{scan}.{field}"));
    while f64_of(db, &exsc) != 0.0 {
        let at = f64_of(db, &cpt);
        let next = || f64_of(db, &cpt) != at || f64_of(db, &exsc) == 0.0;
        wait_until(&format!("{cpt} past {at}"), next).await;
    }
    finished(db, scan).await;
}

/// Every value `sub` has queued, oldest first.
fn drain(sub: &mut DbSubscription) -> Vec<f64> {
    let mut out = Vec::new();
    while let Ok(event) = sub.try_recv_event() {
        if let Some(v) = event.value().as_value().and_then(|v| v.to_f64()) {
            out.push(v);
        }
    }
    out
}

const ONE_D: &str = r#"record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "5")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "5")
  field(D01PV, "D")
  field(T1PV, "D.PROC")
}"#;

#[epics_base_rs::epics_test]
async fn a_one_dimensional_scan_fills_positioner_and_detector_arrays() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    assert_eq!(f64_of(&db, "S.P1SI"), 1.0, "adjLinParms set the step");
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(f64_of(&db, "S.CPT"), 5.0);
    assert_eq!(arr(&db, "S.P1RA", 5), [1.0, 2.0, 3.0, 4.0, 5.0]);
    assert_eq!(arr(&db, "S.D01DA", 5), [10.0, 20.0, 30.0, 40.0, 50.0]);
    // PASM STAY leaves the positioner at the last point.
    assert_eq!(f64_of(&db, "M"), 5.0);
    assert_eq!(f64_of(&db, "S.EXSC"), 0.0);
}

/// C's `dbGet` of the scan's own dbCommon field reads it through `prec`.
#[epics_base_rs::epics_test]
async fn a_detector_on_the_scans_own_dbcommon_field_reads_it() {
    let db = ioc(r#"record(sscan, "S") {
  field(PRIO, "HIGH")
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
  field(D01PV, "S.PRIO")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "D01NV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 3), [2.0, 2.0, 2.0]);
}

#[epics_base_rs::epics_test]
async fn a_second_scan_reports_its_own_data() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    put(&db, "S.P1EP", EpicsValue::Double(3.0)).await;
    put(&db, "S.NPTS", EpicsValue::Long(3)).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(f64_of(&db, "S.CPT"), 3.0);
    assert_eq!(arr(&db, "S.D01DA", 3), [10.0, 20.0, 30.0]);
}

#[epics_base_rs::epics_test]
async fn start_pos_returns_the_positioner_after_the_scan() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.PASM", EpicsValue::Enum(1)).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    wait_until("M back at P1SP", || f64_of(&db, "M") == 1.0).await;
}

/// UDF is written only where data is acquired, `psscan->udf = 0`
/// (`sscanRecord.c:3549`, `:3813`), so a client's UDF put stands across a
/// pass that acquires nothing. oracle (oracleSscanIoc): born 1, after the
/// scan 0, `UDF 1` then PROC 1, `UDF 2` then PROC 2, the next scan 0.
#[epics_base_rs::epics_test]
async fn only_an_acquisition_clears_udf() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    let udf = |db: &PvDatabase| db.get_record("S").unwrap().read().common.udf;
    assert_eq!(udf(&db), 1, "born undefined");
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(udf(&db), 0, "the scan acquired");
    for byte in [1.0, 2.0] {
        put_field(&db, "S", "UDF", EpicsValue::Double(byte)).await;
        db.process_record("S").await.unwrap();
        assert_eq!(f64::from(udf(&db)), byte, "an idle pass keeps UDF {byte}");
    }
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(udf(&db), 0, "the next scan acquired");
}

/// A positioner that refuses a target past its limits, 120 and `AT.C`.
const LIMITED: &str = r#"
record(ao, "X") {
}
record(calc, "AT") {
  field(INPA, "X NPP")
  field(INPB, "AT NPP")
  field(CALC, "A>120||A<C?B:A")
}
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "8")
  field(P1PV, "X")
  field(D01PV, "AT")
  field(T1PV, "AT.PROC")
}"#;

async fn scan_from(db: &PvDatabase, from: f64) -> [Vec<f64>; 2] {
    put_field(db, "X", "VAL", EpicsValue::Double(from)).await;
    put_field(db, "AT", "PROC", EpicsValue::Short(1)).await;
    wait_until("S.P1CV", || f64_of(db, "S.P1CV") == from).await;
    assert_eq!(f64_of(db, "AT"), from);
    start(db, "S").await;
    finished(db, "S").await;
    ["S.P1RA", "S.D01DA"].map(|a| arr(db, a, 8))
}

/// Some positioners act on a change alone, so a scan starts a last digit
/// beside the place its positioner stands at. Carried on, the digit would
/// take the last point past a limit the scan ends at.
#[epics_base_rs::epics_test]
async fn the_digit_of_the_start_is_in_no_later_point() {
    let db = ioc(LIMITED).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    for (sp, ep, low, elsewhere) in [
        (113.0, 120.0, -120.0, 110.0),
        (-113.0, -120.0, -120.0, -110.0),
        (7.0, 0.0, 0.0, 10.0),
        (0.1, 0.8, 0.0, 10.0),
    ] {
        put(&db, "AT.C", EpicsValue::Double(low)).await;
        put(&db, "S.P1SP", EpicsValue::Double(sp)).await;
        put(&db, "S.P1EP", EpicsValue::Double(ep)).await;
        let [places, read] = scan_from(&db, elsewhere).await;
        assert_eq!(places[0], sp);
        let [near, read_near] = scan_from(&db, sp).await;
        assert_ne!(near[0], sp);
        assert_eq!(near[1..], places[1..], "{sp} to {ep}");
        assert_eq!(read_near, read, "{sp} to {ep}");
    }
}

/// The points of a scan of `n` steps of `si` from `at`.
fn sums(at: f64, si: f64, n: usize) -> Vec<f64> {
    let next = |at: &f64| Some(at + si);
    std::iter::successors(Some(at), next).take(n + 1).collect()
}

/// Four positioners of a scan as long as `MPTS` allows.
const FOUR: &str = r#"
record(ao, "X1") {}
record(ao, "X2") {}
record(ao, "X3") {}
record(ao, "X4") {}
record(sscan, "S") {
  field(MPTS, "1001")
  field(P1PV, "X1")
  field(P2PV, "X2")
  field(P3PV, "X3")
  field(P4PV, "X4")
}"#;

fn is_past(at: f64, end: f64, si: f64) -> bool {
    (at - end) * si.signum() > 0.0
}

/// The sum of a scan's steps can come out past its end by its rounding, where
/// a motor whose limit is the end does not go.
#[epics_base_rs::epics_test]
async fn a_linear_scan_goes_no_further_than_its_end() {
    let db = ioc(FOUR).await;
    connected(&db, "S", &["P1NV", "P2NV", "P3NV", "P4NV"]).await;
    let end = [
        (113.0, 120.0),
        (-113.0, -120.0),
        (100.0, 120.0),
        (3.0, 11.5),
    ];
    let (from, to) = (10001.865, 10009.126);
    let far = [(from, to), (-from, -to), (119.0, 120.0), (-119.0, -120.0)];
    let wide = [(1e15, 3e15), (-1e15, -3e15), (1e-9, 1e-8), (-1e12, 1e12)];
    let two = [(-6.0, -1.8), (6.0, 1.8), (0.0, 5.0), (5.0, 4.0)];
    let around = [(-0.1, 5.1), (0.1, -5.1), (0.0, 5.2), (0.0, 7.0)];
    // The points, and where the first two positioners stand ahead of it.
    for (npts, ranges, stand) in [
        (6, end, Some(0.0)),
        (11, end, Some(0.0)),
        (11, end, Some(113.0)),
        (1001, far, Some(0.0)),
        (12, wide, Some(0.0)),
        (2, two, Some(0.0)),
        (8, around, None),
    ] {
        put(&db, "S.NPTS", EpicsValue::Long(npts)).await;
        let from = [1.0, -1.0].map(|side| side * stand.unwrap_or(113.0));
        let from = [from[0], from[1], 100.3, 0.0];
        for (i, (sp, ep)) in (1..).zip(ranges) {
            let relative = EpicsValue::Enum(stand.is_none().into());
            put(&db, &format!("S.P{i}AR"), relative).await;
            put(&db, &format!("S.P{i}SP"), EpicsValue::Double(sp)).await;
            put(&db, &format!("S.P{i}EP"), EpicsValue::Double(ep)).await;
            let at = from[i - 1];
            put_field(&db, &format!("X{i}"), "VAL", EpicsValue::Double(at)).await;
            let cv = format!("S.P{i}CV");
            wait_until(&cv, || f64_of(&db, &cv) == at).await;
        }
        start(&db, "S").await;
        finished_point_by_point(&db, "S").await;
        for (i, (sp, ep)) in (1..).zip(ranges) {
            let reference = if stand.is_none() { from[i - 1] } else { 0.0 };
            let si = f64_of(&db, &format!("S.P{i}SI"));
            let mut places = sums(reference + sp, si, npts as usize - 1);
            let (last, end) = (places.last_mut().unwrap(), reference + ep);
            let past = is_past(*last, end, si);
            assert!(past || i > 2, "no case: {sp} to {ep}, {npts} points");
            if past {
                *last = end;
            }
            if places[0] == from[i - 1] {
                places[0] *= 1.0 + f64::EPSILON;
            }
            let driven = arr(&db, &format!("S.P{i}RA"), npts as usize);
            assert_eq!(driven.len(), places.len());
            for (j, (driven, place)) in driven.iter().zip(&places).enumerate() {
                assert_eq!(driven, place, "{sp} to {ep}: point {j} of {npts}");
            }
        }
    }
}

/// The check ahead of a scan sees the places the scan goes to.
#[epics_base_rs::epics_test]
async fn a_scan_to_its_positioners_limit_is_within_the_limits() {
    let mut four = FOUR.to_string();
    for (x, low, high) in [("X1", -7.0, 7.0), ("X2", -7.0, 0.1), ("X3", -0.1, 7.0)] {
        let limits = format!(r#""{x}") {{ field(DRVL, "{low}") field(DRVH, "{high}") }}"#);
        four = four.replace(&format!(r#""{x}") {{}}"#), &limits);
    }
    let db = ioc(&four).await;
    connected(&db, "S", &["P1NV", "P2NV", "P3NV"]).await;
    wait_until("S.P3HR", || f64_of(&db, "S.P3HR") == 7.0).await;
    for (i, npts, sp, ep) in [
        (1, 26, 0.0, 7.0),
        (1, 26, 0.0, -7.0),
        (2, 3, -1.9, 0.1),
        (3, 3, 1.9, -0.1),
    ] {
        put(&db, "S.NPTS", EpicsValue::Long(npts)).await;
        put(&db, &format!("S.P{i}SP"), EpicsValue::Double(sp)).await;
        put(&db, &format!("S.P{i}EP"), EpicsValue::Double(ep)).await;
        put_field(&db, "S", "CMND", EpicsValue::Enum(1)).await;
        assert_eq!(text_of(&db, "S.SMSG"), "SCAN Values within limits");
        start(&db, "S").await;
        finished(&db, "S").await;
        let driven = arr(&db, &format!("S.P{i}RA"), npts as usize);
        assert_eq!(driven.last(), Some(&ep));

        let beyond = EpicsValue::Double(ep * (1.0 + 1e-12));
        put(&db, &format!("S.P{i}EP"), beyond).await;
        put_field(&db, "S", "CMND", EpicsValue::Enum(1)).await;
        assert_ne!(text_of(&db, "S.SMSG"), "SCAN Values within limits");
        put(&db, &format!("S.P{i}SP"), EpicsValue::Double(0.0)).await;
        put(&db, &format!("S.P{i}EP"), EpicsValue::Double(0.0)).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_scan_without_a_step_changes_its_drive_by_no_more_than_a_digit() {
    let db = ioc(LIMITED).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.P1SP", EpicsValue::Double(5.0)).await;
    put(&db, "S.P1EP", EpicsValue::Double(5.0)).await;
    let [places, _] = scan_from(&db, 5.0).await;
    assert!(places.windows(2).all(|w| w[0] != w[1]), "{places:?}");
    let digit = 5.0 * f64::EPSILON;
    assert!(
        places.iter().all(|at| (at - 5.0).abs() <= digit),
        "{places:?}"
    );
}

#[epics_base_rs::epics_test]
async fn a_table_scan_visits_the_table() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(3)).await;
    put(&db, "S.P1SM", EpicsValue::Enum(1)).await;
    put(
        &db,
        "S.P1PA",
        EpicsValue::DoubleArray(vec![3.0, 1.0, 2.0].into()),
    )
    .await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.P1RA", 3), [3.0, 1.0, 2.0]);
    assert_eq!(arr(&db, "S.D01DA", 3), [30.0, 10.0, 20.0]);
}

/// The fly readback of the first point is the start position. C reads the
/// buffer at `cpt - 1` there, the element before the array.
#[epics_base_rs::epics_test]
async fn a_fly_scan_records_the_start_as_its_first_readback() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.P1SM", EpicsValue::Enum(2)).await;
    // Start 3, end 5, five points: a step of 0.5, which no stale buffer
    // element plus the step reproduces.
    put(&db, "S.P1SP", EpicsValue::Double(3.0)).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.P1RA", 5), [3.0, 3.5, 4.0, 4.5, 5.0]);
}

#[epics_base_rs::epics_test]
async fn an_operator_abort_stops_the_scan() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(10)).await;
    put(&db, "S.PDLY", EpicsValue::Float(0.2)).await;
    start(&db, "S").await;
    wait_until("S.CPT >= 1", || f64_of(&db, "S.CPT") >= 1.0).await;
    put_field(&db, "S", "EXSC", EpicsValue::Short(0)).await;
    wait_until("S.BUSY", || f64_of(&db, "S.BUSY") == 0.0).await;
    // endScan's "SCAN Complete" replaces the abort message, as in C.
    assert!(f64_of(&db, "S.CPT") < 10.0);
    assert_eq!(f64_of(&db, "S.EXSC"), 0.0);
}

/// A db-loaded delay skips `special()`'s rounding and reaches
/// `callbackRequestDelayed` as written. One past `Duration`'s range never
/// fires (`duration_from_secs`), so the scan holds at its first point and
/// still answers an abort.
async fn an_unrepresentable_delay_holds_the_scan(field: &str, secs: &str) {
    let scan = ONE_D.replace("}", &format!("  field({field}, \"{secs}\")\n}}"));
    let db = ioc(&scan).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    // The callback pool catches a panic on `cbLow`, so only the hook sees
    // one. Process-global is safe: nextest runs one process per test.
    let panics = Arc::new(std::sync::Mutex::new(Vec::new()));
    let sink = panics.clone();
    std::panic::set_hook(Box::new(move |info| {
        sink.lock().unwrap().push(info.to_string());
    }));
    start(&db, "S").await;
    sleep(Duration::from_millis(300)).await;
    let _ = std::panic::take_hook();
    assert_eq!(*panics.lock().unwrap(), Vec::<String>::new());
    assert_eq!(f64_of(&db, "S.CPT"), 0.0, "{field}={secs} never fires");
    assert_eq!(f64_of(&db, "S.BUSY"), 1.0);
    put_field(&db, "S", "EXSC", EpicsValue::Short(0)).await;
    wait_until("S.BUSY", || f64_of(&db, "S.BUSY") == 0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_finite_pdly_past_duration_range_holds_the_scan() {
    an_unrepresentable_delay_holds_the_scan("PDLY", "1e30").await;
}

#[epics_base_rs::epics_test]
async fn an_infinite_ddly_holds_the_scan() {
    an_unrepresentable_delay_holds_the_scan("DDLY", "inf").await;
}

#[epics_base_rs::epics_test]
async fn a_pause_holds_the_scan_until_rescinded() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.PDLY", EpicsValue::Float(0.1)).await;
    start(&db, "S").await;
    wait_until("S.CPT >= 1", || f64_of(&db, "S.CPT") >= 1.0).await;
    put_field(&db, "S", "PAUS", EpicsValue::Short(1)).await;
    sleep(Duration::from_millis(300)).await;
    let held = f64_of(&db, "S.CPT");
    sleep(Duration::from_millis(300)).await;
    assert_eq!(f64_of(&db, "S.CPT"), held, "no point while paused");
    assert_eq!(f64_of(&db, "S.BUSY"), 1.0);
    put_field(&db, "S", "PAUS", EpicsValue::Short(0)).await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 5), [10.0, 20.0, 30.0, 40.0, 50.0]);
}

/// The positioner monitor takes the record lock while a scan is in flight
/// (`sscanRecord.c:2646` leaves it untaken); the scan completes.
#[epics_base_rs::epics_test]
async fn a_positioner_monitor_lands_during_a_scan() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.PDLY", EpicsValue::Float(0.2)).await;
    let mut cv = DbSubscription::subscribe(&db, "S.P1CV").await.unwrap();
    start(&db, "S").await;
    wait_until("S.CPT >= 1", || f64_of(&db, "S.CPT") >= 1.0).await;
    db.put_pv_and_post("M", EpicsValue::Double(42.0))
        .await
        .unwrap();
    finished(&db, "S").await;
    sleep(Duration::from_millis(50)).await;
    let seen = drain(&mut cv);
    assert!(seen.contains(&42.0), "P1CV events: {seen:?}");
    assert_eq!(f64_of(&db, "S.CPT"), 5.0);
}

/// C stores `scan = 0` (`sscanRecord.c:1571`) without `scanDelete`: SCAN
/// reads and posts Passive while the record stays on its periodic list.
#[epics_base_rs::epics_test]
async fn clear_all_pvs_drops_every_link_and_stores_scan_passive() {
    let db = ioc(&ONE_D.replace("field(MPTS", "field(SCAN, \"10 second\")\n  field(MPTS")).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    let mut scan = DbSubscription::subscribe(&db, "S.SCAN").await.unwrap();
    sleep(Duration::from_millis(50)).await;
    drain(&mut scan);
    put(&db, "S.P1SM", EpicsValue::Enum(1)).await;
    put(&db, "S.CMND", EpicsValue::Enum(3)).await;
    for f in ["P1PV", "D01PV", "T1PV"] {
        assert_eq!(str_of(&db, &format!("S.{f}")), "", "{f}");
    }
    for f in ["P1NV", "D01NV", "T1NV"] {
        assert_eq!(f64_of(&db, &format!("S.{f}")), 1.0, "{f} is NO_PV");
    }
    assert_eq!(f64_of(&db, "S.P1SM"), 0.0);
    assert_eq!(f64_of(&db, "S.SCAN"), 0.0, "stored by the put's special");
    sleep(Duration::from_millis(100)).await;
    assert_eq!(drain(&mut scan), [0.0]);
    let on_list = db
        .records_for_scan(ScanType::SEC10)
        .await
        .iter()
        .any(|n| n.as_bytes() == b"S");
    assert!(on_list, "no scanDelete ran");
}

/// One pass posts FAZE twice — INIT_SCAN, then MOVE_MOTORS — and a monitor
/// sees both values in order, not the last value twice.
#[epics_base_rs::epics_test]
async fn two_posts_of_one_field_in_one_pass_arrive_in_order() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    let mut faze = DbSubscription::subscribe(&db, "S.FAZE").await.unwrap();
    // P1NV is 0 before P1's read link is up: the first scan may wait for it.
    let mut seen = Vec::new();
    for _ in 0..2 {
        start(&db, "S").await;
        seen.clear();
        while seen.last() != Some(&0.0) {
            let event = timeout(fact_budget::FACT_BUDGET, faze.recv_f64()).await;
            seen.push(event.expect("a FAZE event").expect("the monitor"));
        }
    }
    assert!(seen.starts_with(&[1.0, 4.0]), "FAZE events: {seen:?}");
}

/// Centre of mass moves every valid positioner to its own centre. C's
/// nested loop over `i` gives the first positioner its centre and leaves
/// the second where the scan ended.
#[epics_base_rs::epics_test]
async fn centre_of_mass_moves_each_positioner_to_its_own_centre() {
    let db = ioc(r#"record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "5")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "5")
  field(P2PV, "M2")
  field(P2SP, "10")
  field(P2EP, "50")
  field(D01PV, "PEAK")
  field(T1PV, "PEAK.PROC")
  field(PASM, "CNTR OF MASS")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "P2NV", "D01NV", "T1NV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 5), [3.0, 4.0, 5.0, 4.0, 3.0]);
    // The sums run over float detector data: equal to a few ulps.
    let near = |pv: &str, x: f64| (f64_of(&db, pv) - x).abs() < 1e-9;
    wait_until("M at its centre", || near("M", 3.0)).await;
    wait_until("M2 at its centre", || near("M2", 30.0)).await;
}

const LINEAR: u16 = 0;
const TABLE: u16 = 1;
const FLY: u16 = 2;
const PEAK: u16 = 3;
const VALLEY: u16 = 4;
const RISING_EDGE: u16 = 5;
const FALLING_EDGE: u16 = 6;
const CENTRE: u16 = 7;
const FEATURES: [u16; 5] = [PEAK, VALLEY, RISING_EDGE, FALLING_EDGE, CENTRE];

/// Where the detector data has its feature: at the middle point, since the
/// smoothing pulls a centre of mass to the middle.
const ACQM_NORMAL: u16 = 0;
const ACQM_ACC: u16 = 1;
const ACQM_ADD: u16 = 2;
const AT: usize = 6;
const POINTS: usize = 13;

/// The positioners of [`features`]: start and end, and where they stand
/// before the scan. The second and the fourth are relative.
const AXES: [(f64, f64, f64); 4] = [
    (100.0, 112.0, 20.0),
    (-6.0, 6.0, 50.0),
    (0.0, 24.0, 30.0),
    (12.0, -24.0, 70.0),
];

/// Positioner `i`'s place at point `j`, without the start of a relative one.
fn planned(i: usize, j: usize, mode: u16) -> f64 {
    let (first, last, _) = AXES[i];
    let at = first + j as f64 * (last - first) / (POINTS - 1) as f64;
    if mode == TABLE { 2.0 * at + 1.0 } else { at }
}

/// A scan `S` of [`AXES`].
fn features(fields: &str) -> String {
    let axes = AXES.iter().zip(1..).map(|((first, last, _), n)| {
        let relative = if n % 2 == 0 { "RELATIVE" } else { "ABSOLUTE" };
        format!(
            r#"field(P{n}PV, "X{n}") field(P{n}SP, "{first}") field(P{n}EP, "{last}") field(P{n}AR, "{relative}")
"#
        )
    });
    let axes: String = axes.collect();
    let motors: String = (1..=4)
        .map(|n| format!("record(ao, \"X{n}\") {{}}\n"))
        .collect();
    format!(
        r#"{motors}
record(sscan, "S") {{
  field(MPTS, "{POINTS}") field(NPTS, "{POINTS}") field(REFD, "1")
  {axes} {fields}
}}"#
    )
}

/// Runs `S` from [`AXES`]'s places and has where each motor ends.
async fn ends(db: &PvDatabase, mode: u16, feature: u16) -> [f64; 4] {
    for (i, (_, _, stood)) in AXES.iter().enumerate() {
        let n = i + 1;
        put_field(db, &format!("X{n}"), "VAL", EpicsValue::Double(*stood)).await;
        wait_until("the start place seen", || {
            f64_of(db, &format!("S.P{n}CV")) == *stood
        })
        .await;
        put(db, &format!("S.P{n}SM"), EpicsValue::Enum(mode)).await;
        let table: Vec<f64> = (0..POINTS).map(|j| planned(i, j, TABLE)).collect();
        put(
            db,
            &format!("S.P{n}PA"),
            EpicsValue::DoubleArray(table.into()),
        )
        .await;
    }
    put(db, "S.PASM", EpicsValue::Enum(feature)).await;
    start(db, "S").await;
    finished(db, "S").await;
    assert_eq!(f64_of(db, "S.CPT"), POINTS as f64);
    ["X1", "X2", "X3", "X4"].map(|motor| f64_of(db, motor))
}

fn assert_near(ends: [f64; 4], places: [f64; 4], case: &str) {
    let near = |(a, b): (&f64, &f64)| (a - b).abs() < 1e-4;
    let all = ends.iter().zip(&places).all(near);
    assert!(all, "{case}: {ends:?}, not {places:?}");
}

/// Has the feature `OF`, a PASM, at point [`AT`] of a scan that triggers `K`.
const DETECTOR: &str = r#"
record(calc, "K") { field(CALC, "VAL+1") field(FLNK, "ENCODER") }
record(calc, "ENCODER") { field(INPA, "K") field(CALC, "300+3*A") field(FLNK, "G") }
record(calc, "G") { field(INPA, "K") field(CALC, "EXP(-(A-6)*(A-6)/2)") field(FLNK, "E") }
record(calc, "E") { field(INPA, "K") field(CALC, "1/(1+EXP(6-A))") field(FLNK, "FEATURE") }
record(ao, "OF") {}
record(calc, "FEATURE") {
  field(INPA, "G") field(INPB, "E") field(INPC, "OF")
  field(CALC, "C=4?-A:C=5?B:C=6?-B:A")
}
"#;

/// The after-scan move goes to a place of the motor: where the feature was
/// driven to, or where an encoder saw it, and never to the seconds of a
/// `time` readback.
#[epics_base_rs::epics_test]
async fn the_move_to_a_feature_goes_to_no_readback_of_the_time() {
    let scan = features(
        r#"field(R1PV, "time") field(R3PV, "ENCODER") field(R4PV, "time")
           field(D01PV, "FEATURE") field(T1PV, "K.PROC")"#,
    );
    let db = ioc(&format!("{DETECTOR}{scan}")).await;
    connected(
        &db,
        "S",
        &["P1NV", "P2NV", "P3NV", "P4NV", "R3NV", "D01NV", "T1NV"],
    )
    .await;
    for mode in [LINEAR, TABLE, FLY] {
        for feature in FEATURES {
            for acquire in 0..3 {
                put(&db, "S.ACQM", EpicsValue::Enum(acquire)).await;
                put(&db, "K.VAL", EpicsValue::Double(-1.0)).await;
                put(&db, "OF", EpicsValue::Double(f64::from(feature))).await;
                let ends = ends(&db, mode, feature).await;
                let place = |i| planned(i, AT, mode);
                let encoder = |j: usize| 300.0 + 3.0 * j as f64;
                let places = [place(0), 50.0 + place(1), encoder(AT), 70.0 + place(3)];
                let case = format!("mode {mode}, feature {feature}, ACQM {acquire}");
                assert_near(ends, places, &case);
                // The plots stay on the axis they have.
                for time in ["S.P1RA", "S.P4RA"] {
                    let times = arr(&db, time, POINTS);
                    assert!(times.iter().all(|t| (0.0..9.0).contains(t)), "{times:?}");
                }
                let relative: Vec<f64> = (0..POINTS).map(|j| 50.0 + planned(1, j, mode)).collect();
                assert_eq!(arr(&db, "S.P2RA", POINTS), relative, "{case}");
                let encoders: Vec<f64> = (0..POINTS).map(encoder).collect();
                assert_eq!(arr(&db, "S.P3RA", POINTS), encoders, "{case}");
            }
        }
    }
}

/// An edge's sign follows the first positioner. Standing, it has no direction,
/// whatever the last bit the scan adds to a repeated put does to its place; the
/// least step down is one.
#[epics_base_rs::epics_test]
async fn a_positioner_that_stands_turns_no_edge_round() {
    const DATA: &str = r#"
record(calc, "K") { field(CALC, "VAL+1") field(FLNK, "BOX") }
record(calc, "BOX") { field(INPA, "K") field(CALC, "1/(1+EXP(2*(3-A)))-1/(1+EXP(2*(9-A)))") }
record(ao, "X1") { field(FLNK, "OFF") }
record(calc, "OFF") { field(INPA, "X1") field(CALC, "A+5") field(FLNK, "BACK") }
record(calc, "BACK") { field(INPA, "X1") field(CALC, "-A") }
record(ao, "X2") {}
"#;
    // What a readback sees: the place, or its negative, from its own zero.
    let readbacks = [
        ("", 1.0, 0.0),
        ("time", 1.0, 0.0),
        ("X1", 1.0, 0.0),
        ("OFF", 1.0, 5.0),
        ("BACK", -1.0, 0.0),
    ];
    let mut wrong = Vec::new();
    let ways = [-5.0, 0.0, 5.0].map(|at| (at, at));
    let ways = ways
        .into_iter()
        .chain([(0.0, -1.2e-6), (1000.0, 1000.0 - 1.2e-6)]);
    for (from, to) in ways {
        for (readback, sign, zero) in readbacks {
            let sees = |at: f64| sign * at + zero;
            let scan = format!(
                r#"record(sscan, "S") {{
  field(MPTS, "{POINTS}") field(NPTS, "{POINTS}") field(R1PV, "{readback}")
  field(P1PV, "X1") field(P1SP, "{from}") field(P1EP, "{to}")
  field(P2PV, "X2") field(P2SP, "0") field(P2EP, "12")
  field(D01PV, "BOX") field(T1PV, "K.PROC")
}}"#
            );
            let db = ioc(&format!("{DATA}{scan}")).await;
            connected(&db, "S", &["P1NV", "P2NV", "D01NV", "T1NV"]).await;
            for (i, (first, last)) in [(from, to), (0.0, 12.0)].into_iter().enumerate() {
                let step = (last - first) / (POINTS - 1) as f64;
                let table = (0..POINTS)
                    .map(|j| first + j as f64 * step)
                    .collect::<Vec<_>>();
                put(
                    &db,
                    &format!("S.P{}PA", i + 1),
                    EpicsValue::DoubleArray(table.into()),
                )
                .await;
            }
            let falls = sees(to) < sees(from);
            let (up, down) = if falls { (9, 3) } else { (3, 9) };
            for (mode, feature, at) in [
                (LINEAR, RISING_EDGE, up),
                (LINEAR, FALLING_EDGE, down),
                (TABLE, RISING_EDGE, up),
                (TABLE, FALLING_EDGE, down),
                (LINEAR, CENTRE, 6),
                (TABLE, CENTRE, 6),
            ] {
                put_field(&db, "X1", "VAL", EpicsValue::Double(20.0)).await;
                wait_until("S.P1CV", || f64_of(&db, "S.P1CV") == 20.0).await;
                put(&db, "K.VAL", EpicsValue::Double(-1.0)).await;
                put(&db, "S.P1SM", EpicsValue::Enum(mode)).await;
                put(&db, "S.P2SM", EpicsValue::Enum(mode)).await;
                put(&db, "S.PASM", EpicsValue::Enum(feature)).await;
                start(&db, "S").await;
                finished(&db, "S").await;
                let place = from + at as f64 * (to - from) / (POINTS - 1) as f64;
                let ends = ["X1", "X2"].map(|motor| f64_of(&db, motor));
                let case = format!("{from} to {to}, R1PV {readback:?}, mode {mode}, {feature}");
                let places = [sees(place), at as f64];
                if ends
                    .iter()
                    .zip(places)
                    .any(|(end, at)| (end - at).abs() > 1e-5)
                {
                    wrong.push(format!("{case}: {ends:?}, not {places:?}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// A readback that cannot be read names no place: the motor goes to where the
/// feature was driven to, not to the reading of some point before it. A
/// positioner without a PV shows its axis, the point number, as C's does.
#[epics_base_rs::epics_test]
async fn the_move_to_a_feature_goes_to_no_reading_that_failed() {
    let db = ioc(r#"record(stringin, "TEXT") { field(VAL, "none") }
record(sscan, "S") {
  field(MPTS, "10") field(NPTS, "9")
  field(P2PV, "M") field(P2SP, "-1") field(P2EP, "7") field(R2PV, "TEXT")
  field(D01PV, "PEAK") field(T1PV, "PEAK.PROC") field(PASM, "PEAK POS")
}"#)
    .await;
    connected(&db, "S", &["P2NV", "R2NV", "D01NV", "T1NV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.P2RA", 9), [0.0; 9]);
    assert!((f64_of(&db, "M") - 3.0).abs() < 1e-9);
    assert_eq!(f64_of(&db, "S.P1DV"), 4.0);
}

/// A point whose detector could not be read takes the last reading, whatever
/// is added to it: never the sum of the point before.
#[epics_base_rs::epics_test]
async fn a_failed_read_adds_the_last_reading() {
    let db = ioc(r#"record(mbbo, "STEP") {
  field(ZRST, "3") field(ONST, "none") field(TWST, "5") field(THST, "none")
  field(FRST, "7") field(FVST, "none") field(FLNK, "TEXT")
}
record(stringin, "TEXT") { field(INP, "STEP") }
record(sscan, "S") {
  field(MPTS, "10") field(NPTS, "5") field(P1PV, "STEP.VAL") field(D01PV, "TEXT")
  field(P1SM, "TABLE")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "D01NV"]).await;
    let first_read = [0.0, 1.0, 2.0, 3.0, 4.0];
    let first_failed = [5.0, 1.0, 2.0, 3.0, 4.0];
    let last_failed = [0.0, 1.0, 2.0, 3.0, 5.0];
    for (mode, steps, sums) in [
        (ACQM_ADD, first_read, [3.0, 3.0, 5.0, 5.0, 7.0]),
        (ACQM_ADD, first_read, [6.0, 6.0, 10.0, 10.0, 14.0]),
        (ACQM_ADD, last_failed, [9.0, 9.0, 15.0, 15.0, 19.0]),
        (ACQM_ADD, first_failed, [14.0, 14.0, 20.0, 20.0, 26.0]),
        (ACQM_NORMAL, first_failed, [7.0, 7.0, 5.0, 5.0, 7.0]),
        (ACQM_ACC, first_failed, [7.0, 7.0, 5.0, 5.0, 7.0]),
        (ACQM_ACC, first_failed, [14.0, 14.0, 10.0, 10.0, 14.0]),
        (ACQM_ACC, last_failed, [17.0, 17.0, 15.0, 15.0, 19.0]),
    ] {
        if f64_of(&db, "S.ACQM") != f64::from(mode) {
            put(&db, "S.ACQM", EpicsValue::Enum(mode)).await;
        }
        put(
            &db,
            "S.P1PA",
            EpicsValue::DoubleArray(steps.to_vec().into()),
        )
        .await;
        start(&db, "S").await;
        finished(&db, "S").await;
        assert_eq!(arr(&db, "S.D01DA", 5), sums, "ACQM {mode}, steps {steps:?}");
        assert_eq!(f64_of(&db, "S.D01CV"), sums[4]);
    }
}

/// The states of an mbbo, by which a text is told for each point.
const STATES: [&str; POINTS] = [
    "ZR", "ON", "TW", "TH", "FR", "FV", "SX", "SV", "EI", "NI", "TE", "EL", "TV",
];

/// Where an encoder could not be read the feature's place is told from its other
/// readings: they need not have the drive's zero, sign or scale.
#[epics_base_rs::epics_test]
async fn a_failed_encoder_read_moves_no_feature() {
    const TEXTS: &str = r#"
record(mbbo, "TEXTS") { field(DOL, "K") field(OMSL, "closed_loop") field(FLNK, "ENCODED") }
record(stringin, "ENCODED") { field(INP, "TEXTS") }
"#;
    let detector = DETECTOR.replace(
        "300+3*A\") field(FLNK, \"G\")",
        "A\") field(FLNK, \"ENCODING\")",
    );
    let detector = format!(
        r#"{detector}{TEXTS}
record(fanout, "ENCODING") {{ field(LNK1, "TEXTS") field(LNK2, "G") }}"#
    );
    let scan = features(r#"field(R3PV, "ENCODED") field(D01PV, "FEATURE") field(T1PV, "K.PROC")"#);
    let db = ioc(&format!("{detector}{scan}")).await;
    let links = ["P1NV", "P2NV", "P3NV", "P4NV", "R3NV", "D01NV", "T1NV"];
    connected(&db, "S", &links).await;
    let driven = |j: usize| planned(2, j, LINEAR);
    // Point `j` behind the drive, against it, and in units of its own.
    let encoders: [fn(f64) -> f64; 3] = [|at| at - 4.0, |at| -at, |at| 300.0 + 3.0 * at];
    let one_only: Vec<usize> = (0..POINTS).filter(|j| *j != 4).collect();
    let unread: [&[usize]; 6] = [
        &[0],
        &[AT - 1],
        &[AT, AT + 1],
        &[12],
        &[0, 1, 11, 12],
        &one_only,
    ];
    for (n, encoder) in encoders.iter().enumerate() {
        for unread in unread {
            for (j, state) in STATES.iter().enumerate() {
                let text = if unread.contains(&j) {
                    "none".into()
                } else {
                    encoder(driven(j)).to_string()
                };
                put(
                    &db,
                    &format!("TEXTS.{state}ST"),
                    EpicsValue::String(text.into()),
                )
                .await;
            }
            for feature in FEATURES {
                put(&db, "K.VAL", EpicsValue::Double(-1.0)).await;
                put(&db, "OF", EpicsValue::Double(f64::from(feature))).await;
                let [_, _, end, _] = ends(&db, LINEAR, feature).await;
                let place = if unread.len() < POINTS - 1 {
                    encoder(driven(AT))
                } else {
                    encoder(driven(4)) + driven(AT) - driven(4)
                };
                let case = format!("encoder {n}, feature {feature}, unread {unread:?}");
                assert!((end - place).abs() < 1e-4, "{case}: {end}, not {place}");
            }
        }
    }
}

/// The scan `S` of the motor `X` over a table, whose peak the after-scan move
/// goes to, wherever the readback `ENCODED` could not be read.
fn over_a_table(fields: &str) -> String {
    format!(
        r#"record(ao, "X") {{}}
record(sscan, "S") {{
  field(MPTS, "{POINTS}") field(NPTS, "{POINTS}") field(PASM, "PEAK POS")
  field(P1PV, "X") field(P1SM, "TABLE") field(R1PV, "ENCODED") {fields}
}}"#
    )
}

async fn put_table(db: &PvDatabase, table: [f64; POINTS]) {
    let table = EpicsValue::DoubleArray(table.to_vec().into());
    put_field(db, "S", "P1PA", table).await;
}

const UNEVEN: [f64; POINTS] = [
    0.0, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0,
];

/// The steps of a table are no guide to where an unread point is: its own
/// entry is, in uneven steps and where the table turns.
#[epics_base_rs::epics_test]
async fn an_unread_point_of_a_table_is_placed_by_its_entry() {
    let turning: [f64; POINTS] = std::array::from_fn(|j| 12.0 - 2.0 * (j as f64 - AT as f64).abs());
    for table in [UNEVEN, turning] {
        let texts: String = STATES
            .iter()
            .enumerate()
            .filter(|(j, _)| *j != AT)
            .map(|(j, state)| format!("field({state}ST, \"{}\") ", table[j]))
            .collect();
        let scan = over_a_table(r#"field(D01PV, "NEAR") field(T1PV, "K.PROC")"#);
        let db = ioc(&format!(
            r#"record(calc, "K") {{ field(VAL, "-1") field(CALC, "VAL+1") field(FLNK, "TEXTS") }}
record(mbbo, "TEXTS") {{
  field(DOL, "K") field(OMSL, "closed_loop") field(FLNK, "ENCODED")
  {texts} field(SXST, "none")
}}
record(stringin, "ENCODED") {{ field(INP, "TEXTS") field(FLNK, "NEAR") }}
record(calc, "NEAR") {{ field(INPA, "K") field(CALC, "-ABS(A-{AT})") }}
{scan}"#
        ))
        .await;
        connected(&db, "S", &["P1NV", "R1NV", "D01NV", "T1NV"]).await;
        put_table(&db, table).await;
        start(&db, "S").await;
        finished(&db, "S").await;
        assert_eq!(arr(&db, "S.D01DA", POINTS)[AT], 0.0);
        let end = f64_of(&db, "X");
        assert!((end - table[AT]).abs() < 1e-9, "{table:?}: {end}");
    }
}

/// A 1D ARRAY scan over [`UNEVEN`] with its peak at the last point, which its
/// readback does not reach; held before its arrays are read.
async fn an_array_over_a_table() -> Arc<PvDatabase> {
    const SEEN: usize = POINTS - 1;
    let scan = over_a_table(r#"field(D01PV, "W") field(T1PV, "T.PROC") field(ACQT, "1D ARRAY")"#);
    let db = ioc(&format!(
        r#"record(calc, "T") {{}}
record(waveform, "W") {{ field(FTVL, "FLOAT") field(NELM, "{POINTS}") }}
record(waveform, "ENCODED") {{ field(FTVL, "DOUBLE") field(NELM, "{SEEN}") }}
{scan}"#
    ))
    .await;
    connected(&db, "S", &["P1NV", "R1NV", "D01NV", "T1NV"]).await;
    let ramp: Vec<f32> = (0..POINTS).map(|j| j as f32).collect();
    put_field(&db, "W", "VAL", EpicsValue::FloatArray(ramp.into())).await;
    let seen = EpicsValue::DoubleArray(UNEVEN[..SEEN].to_vec().into());
    put_field(&db, "ENCODED", "VAL", seen).await;
    put_table(&db, UNEVEN).await;
    put_field(&db, "S", "AWCT", EpicsValue::Short(1)).await;
    start(&db, "S").await;
    wait_until("S.WTNG", || f64_of(&db, "S.WTNG") == 1.0).await;
    db
}

#[epics_base_rs::epics_test]
async fn a_point_past_an_array_readback_is_placed_by_its_entry() {
    let db = an_array_over_a_table().await;
    put_field(&db, "S", "WAIT", EpicsValue::Short(0)).await;
    finished(&db, "S").await;
    let end = f64_of(&db, "X");
    assert!((end - UNEVEN[POINTS - 1]).abs() < 1e-9, "{end}");
}

/// A table put while the scan runs is the next scan's: this one was not there.
#[epics_base_rs::epics_test]
async fn the_move_to_a_feature_of_an_array_goes_to_no_table_put_since() {
    let db = an_array_over_a_table().await;
    put_table(&db, UNEVEN.map(|at| 2.0 * at)).await;
    put_field(&db, "S", "WAIT", EpicsValue::Short(0)).await;
    finished(&db, "S").await;
    let end = f64_of(&db, "X");
    assert!((end - UNEVEN[POINTS - 1]).abs() < 1e-9, "{end}");
}

/// In a 1D ARRAY scan the places are those of the scan itself, from the start
/// and out of the table too, and an array readback's as far as it reaches.
#[epics_base_rs::epics_test]
async fn the_move_to_a_feature_of_an_array_goes_to_the_place_driven_to() {
    const SEEN: usize = 5;
    let arrays = format!(
        r#"record(waveform, "W") {{ field(FTVL, "FLOAT") field(NELM, "{POINTS}") }}
record(waveform, "ENCODER") {{ field(FTVL, "DOUBLE") field(NELM, "{POINTS}") }}
record(waveform, "SHORT") {{ field(FTVL, "DOUBLE") field(NELM, "{SEEN}") }}
"#
    );
    let scan = features(
        r#"field(R2PV, "time") field(R3PV, "ENCODER") field(R4PV, "SHORT")
           field(D01PV, "W") field(ACQT, "1D ARRAY")"#,
    );
    let db = ioc(&format!("{arrays}{scan}")).await;
    let links = ["P1NV", "P2NV", "P3NV", "P4NV", "R3NV", "R4NV", "D01NV"];
    connected(&db, "S", &links).await;
    let encoders: Vec<f64> = (0..POINTS).map(|j| 300.0 + 3.0 * j as f64).collect();
    put_field(
        &db,
        "ENCODER",
        "VAL",
        EpicsValue::DoubleArray(encoders.clone().into()),
    )
    .await;
    for mode in [LINEAR, TABLE, FLY] {
        let seen: Vec<f64> = (0..SEEN).map(|j| 70.0 + planned(3, j, mode)).collect();
        put_field(
            &db,
            "SHORT",
            "VAL",
            EpicsValue::DoubleArray(seen.clone().into()),
        )
        .await;
        for feature in FEATURES {
            let data = (0..POINTS).map(|j| {
                let x = j as f64 - AT as f64;
                let peak = (-x * x / 2.0).exp();
                let edge = 1.0 / (1.0 + (-x).exp());
                match feature {
                    VALLEY => -peak as f32,
                    RISING_EDGE => edge as f32,
                    FALLING_EDGE => -edge as f32,
                    _ => peak as f32,
                }
            });
            let data: Vec<f32> = data.collect();
            put_field(&db, "W", "VAL", EpicsValue::FloatArray(data.into())).await;
            let ends = ends(&db, mode, feature).await;
            let place = |i| planned(i, AT, mode);
            let places = [place(0), 50.0 + place(1), encoders[AT], 70.0 + place(3)];
            let case = format!("mode {mode}, feature {feature}");
            assert_near(ends, places, &case);
            // The plots stay on the axis they have.
            for axis in ["S.P1", "S.P2"] {
                let field = |name| f64_of(&db, &format!("{axis}{name}"));
                let (first, step) = (field("SP"), field("SI"));
                let steps: Vec<f64> = (0..POINTS).map(|j| first + j as f64 * step).collect();
                assert_eq!(arr(&db, &format!("{axis}RA"), POINTS), steps, "{case}");
            }
            assert_eq!(arr(&db, "S.P3RA", POINTS), encoders, "{case}");
            let padded = [&seen[..], &[0.0; POINTS - SEEN]].concat();
            assert_eq!(arr(&db, "S.P4RA", POINTS), padded, "{case}");
        }
    }
}

/// An array detector's data is read with a get the scan waits for. C counts
/// the get only when queueing it fails, so the scan reads whatever the
/// link's monitor last delivered.
/// C's RDLY branch posts PDLY.
/// adjLinParms' start-changed branch with the increment and centre frozen
/// and the point count free recomputes EP; C posts CP there and EP's monitor misses the change.
/// Detector fields report the detector's units, precision and range. C
/// tests the positioner range first and every detector field falls in it.
/// An outer scan triggers an inner one through `EXSC` and waits for it.
#[epics_base_rs::epics_test]
async fn a_two_dimensional_scan_fills_the_inner_scan_per_outer_point() {
    let db = ioc(r#"record(sscan, "S1") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
  field(D01PV, "D")
  field(T1PV, "D.PROC")
}
record(sscan, "S2") {
  field(MPTS, "10")
  field(NPTS, "2")
  field(P1PV, "M2")
  field(P1SP, "1")
  field(P1EP, "2")
  field(D01PV, "D")
  field(T1PV, "S1.EXSC")
}"#)
    .await;
    connected(&db, "S1", &["P1NV", "D01NV", "T1NV"]).await;
    connected(&db, "S2", &["P1NV", "D01NV", "T1NV"]).await;
    let mut inner = DbSubscription::subscribe(&db, "S1.D01DA").await.unwrap();
    sleep(Duration::from_millis(50)).await;
    while inner.try_recv_event().is_ok() {}
    start(&db, "S2").await;
    finished(&db, "S2").await;
    assert_eq!(f64_of(&db, "S2.CPT"), 2.0);
    assert_eq!(arr(&db, "S2.P1RA", 2), [1.0, 2.0]);
    // The outer detector reads D after each inner scan: M=3, M2=1 then 2.
    assert_eq!(arr(&db, "S2.D01DA", 2), [31.0, 32.0]);
    assert_eq!(arr(&db, "S1.D01DA", 3), [12.0, 22.0, 32.0]);
}

#[epics_base_rs::epics_test]
async fn an_rdly_write_posts_rdly_not_pdly() {
    let db = ioc(ONE_D).await;
    let mut pdly = DbSubscription::subscribe(&db, "S.PDLY").await.unwrap();
    let mut rdly = DbSubscription::subscribe(&db, "S.RDLY").await.unwrap();
    sleep(Duration::from_millis(50)).await;
    drain(&mut pdly);
    drain(&mut rdly);
    put(&db, "S.RDLY", EpicsValue::Float(-1.0)).await;
    sleep(Duration::from_millis(50)).await;
    assert_eq!(drain(&mut pdly), Vec::<f64>::new());
    let seen = drain(&mut rdly);
    assert!(
        !seen.is_empty() && seen.iter().all(|v| *v == 0.0),
        "{seen:?}"
    );
}

/// `special()` rounds a delay put through C's `NINT`, whose `(long)` cast
/// turns NaN or a tick count past `long` into `LONG_MIN`: C serves
/// `LONG_MIN / ticsPerSecond`, a negative delay the scan treats as none.
#[epics_base_rs::epics_test]
async fn an_overflowing_delay_put_is_served_as_cs_long_cast() {
    let db = ioc(ONE_D).await;
    let tics = (1.0 / epics_base_rs::runtime::time::thread_sleep_quantum()).round();
    let served = f64::from((i64::MIN as f64 / tics) as f32);
    for (field, v) in [("DDLY", f32::INFINITY), ("PDLY", f32::NAN), ("RDLY", 1e30)] {
        put(&db, &format!("S.{field}"), EpicsValue::Float(v)).await;
        assert_eq!(f64_of(&db, &format!("S.{field}")), served, "{field}={v}");
    }
}

/// C `fabs(p_si * NINT(r_dl))`: `NINT(-inf)` is `LONG_MIN`, so a zero step
/// gives a zero limit and any readback error ends the scan. An inf limit
/// would give `0 * inf`, NaN, and no error would ever exceed it.
#[epics_base_rs::epics_test]
async fn a_minus_inf_readback_delta_with_a_zero_step_aborts_on_any_error() {
    let db = ioc(r#"record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "1")
  field(R1PV, "M2")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "R1NV"]).await;
    assert_eq!(f64_of(&db, "S.P1SI"), 0.0);
    put(&db, "S.R1DL", EpicsValue::Double(f64::NEG_INFINITY)).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(f64_of(&db, "S.ALRT"), 1.0, "scanErr");
    assert_eq!(f64_of(&db, "S.CPT"), 0.0, "ended at the first point");
}

#[epics_base_rs::epics_test]
async fn a_frozen_centre_start_change_posts_the_new_end() {
    let db = ioc(ONE_D).await;
    put(&db, "S.FPTS", EpicsValue::Enum(0)).await;
    put(&db, "S.P1FI", EpicsValue::Enum(1)).await;
    put(&db, "S.P1FC", EpicsValue::Enum(1)).await;
    let mut ep = DbSubscription::subscribe(&db, "S.P1EP").await.unwrap();
    sleep(Duration::from_millis(50)).await;
    drain(&mut ep);
    // Centre 3, step 1: SP 2 needs 3 points, ending at 4.
    put(&db, "S.P1SP", EpicsValue::Double(2.0)).await;
    sleep(Duration::from_millis(50)).await;
    assert_eq!(f64_of(&db, "S.NPTS"), 3.0);
    assert_eq!(f64_of(&db, "S.P1EP"), 4.0);
    assert_eq!(drain(&mut ep), [4.0]);
}

#[epics_base_rs::epics_test]
async fn an_array_detector_is_read_after_its_get_completes() {
    let db = ioc(r#"record(waveform, "W") {
  field(FTVL, "DOUBLE")
  field(NELM, "5")
}
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "5")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "5")
  field(D01PV, "W")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "D01NV"]).await;
    // A bare dbPut of a pp VAL posts nothing: the link's monitor buffer
    // keeps the connect-time array and only a get sees this one.
    put(
        &db,
        "W",
        EpicsValue::DoubleArray(vec![7.0, 6.0, 5.0, 4.0, 3.0].into()),
    )
    .await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 5), [7.0, 6.0, 5.0, 4.0, 3.0]);
}

#[epics_base_rs::epics_test]
async fn detector_fields_report_the_detector_metadata() {
    let db = ioc(r#"record(sscan, "S") {
  field(D01EU, "counts_long")
  field(D01PR, "2")
  field(D01HR, "100")
  field(D01LR, "-5")
}"#)
    .await;
    let rec = db.get_record("S").unwrap();
    let inst = rec.read();
    let md = inst.record.field_metadata_override("D01CV").unwrap();
    assert_eq!(md.units.unwrap().to_string(), "counts_");
    assert_eq!(md.precision, Some(2));
    assert_eq!(md.disp_limits, Some((100.0, -5.0)));
}

#[epics_base_rs::epics_test]
async fn a_local_readback_and_detector_are_read_by_db_get() {
    let db = ioc(r#"record(ai, "DET") {
  field(EGU, "millimetre")
  field(PREC, "4")
  field(HOPR, "50")
  field(LOPR, "-50")
}
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
}"#)
    .await;
    connected(&db, "S", &["P1NV"]).await;
    // `dbNameToAddr` found them: the search callback ran inside the put,
    // with no link to connect.
    put(&db, "S.R1PV", EpicsValue::String("M".into())).await;
    assert_eq!(f64_of(&db, "S.R1NV"), 0.0);
    put(&db, "S.D01PV", EpicsValue::String("DET".into())).await;
    assert_eq!(f64_of(&db, "S.D01NV"), 0.0);
    // `dbGet`'s DBR_UNITS, not `recDynLinkGetUnits(.., 8)`'s seven bytes.
    assert_eq!(str_of(&db, "S.D01EU"), "millimetre");
    assert_eq!(f64_of(&db, "S.D01PR"), 4.0);
    assert_eq!(
        (f64_of(&db, "S.D01LR"), f64_of(&db, "S.D01HR")),
        (-50.0, 50.0)
    );
    put(&db, "DET", EpicsValue::Double(2.5)).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.P1RA", 3), [1.0, 2.0, 3.0]);
    assert_eq!(arr(&db, "S.D01DA", 3), [2.5, 2.5, 2.5]);
}

/// `dbGet(.., DBR_FLOAT, ..)` of an lso is the number its text spells; one
/// that fails, or finds a `LEN` of 0, leaves the detector's last value.
#[epics_base_rs::epics_test]
async fn a_local_long_string_detector_takes_the_number_in_its_text() {
    let db = ioc(r#"record(lso, "NUM") { field(SIZV, "60") }
record(lso, "NEW") { field(SIZV, "60") }
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "2")
  field(D01PV, "NUM")
  field(D02PV, "NEW")
  field(R1PV, "NUM")
}"#)
    .await;
    connected(&db, "S", &["D01NV", "D02NV", "R1NV"]).await;
    put(&db, "NUM", EpicsValue::String("44.5".into())).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 2), [44.5, 44.5]);
    assert_eq!(arr(&db, "S.D02DA", 2), [0.0, 0.0]);
    assert_eq!(arr(&db, "S.P1RA", 2), [44.5, 44.5]);
    put(&db, "NUM", EpicsValue::String("ON".into())).await;
    put(&db, "NEW", EpicsValue::String("7".into())).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 2), [44.5, 44.5]);
    assert_eq!(arr(&db, "S.D02DA", 2), [7.0, 7.0]);
}

/// Whether a `S:special:connect` line in `errlog` says `what`.
fn logged(errlog: &mut epics_base_rs::runtime::log::ErrlogCapture, what: &str) -> bool {
    errlog
        .lines()
        .iter()
        .any(|l| l.contains("S:special:connect") && l.contains(what))
}

#[epics_base_rs::epics_test]
async fn a_pv_name_written_during_a_connect_that_never_lands_waits_it_out() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc(r#"record(sscan, "S") {}"#).await;
    let mut errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    put(&db, "S.D01PV", EpicsValue::String("NOBODY".into())).await;
    let t0 = std::time::Instant::now();
    put(&db, "S.D01PV", EpicsValue::String("D".into())).await;
    let waited = t0.elapsed();
    assert!(waited >= Duration::from_millis(900), "{waited:?}");
    assert!(logged(&mut errlog, "Waiting..."));
    assert!(logged(&mut errlog, "Trying new PV name."));
    assert_eq!(f64_of(&db, "S.D01NV"), 0.0);
}

#[epics_base_rs::epics_test]
async fn a_pv_name_written_during_a_connect_waits_for_it_to_land() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc(r#"record(sscan, "S") {}"#).await;
    let mut errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
    put(&db, "S.P1PV", EpicsValue::String("M".into())).await;
    let db2 = db.clone();
    let (done, renamed) = tokio::sync::oneshot::channel();
    std::thread::spawn(move || {
        let t0 = std::time::Instant::now();
        epics_base_rs::runtime::task::test_block_on(async move {
            db2.put_pv("S.P1PV", EpicsValue::String("M2".into()))
                .await
                .unwrap()
        });
        let _ = done.send(t0.elapsed());
    });
    let waited = renamed.await.unwrap();
    // The connect lands before the rename, between C's "Waiting..." and its
    // first check (no sleep: links.rs pins it), or inside the first second.
    assert!(waited < Duration::from_millis(1900), "{waited:?}");
    assert!(!logged(&mut errlog, "Trying new PV name."));
    connected(&db, "S", &["P1NV"]).await;
    db.put_pv_and_post("M2", EpicsValue::Double(4.0))
        .await
        .unwrap();
    wait_until("P1CV", || f64_of(&db, "S.P1CV") == 4.0).await;
}

#[epics_base_rs::epics_test]
async fn a_local_detector_writing_into_the_scan_while_it_reads_does_not_deadlock() {
    let db = ioc(r#"record(calcout, "DET") {
  field(INPA, "DET")
  field(CALC, "A+1")
  field(OUT, "S.DDLY CA")
  field(OOPT, "Every Time")
}
record(sscan, "S") {
  field(MPTS, "2000")
  field(NPTS, "2000")
  field(P1PV, "M")
  field(P1SP, "0")
  field(P1EP, "1")
  field(R1PV, "DET")
  field(D01PV, "DET")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "R1NV", "D01NV"]).await;
    let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
    // DET processes, under its own lock, and its OUT puts into S, while the
    // scan holds S and reads DET. The scan starts once the first PROC is
    // past the stop check, so that PROC runs however late the thread does.
    let (begun, first) = tokio::sync::oneshot::channel();
    let hammer = {
        let (db, stop) = (db.clone(), stop.clone());
        std::thread::spawn(move || {
            epics_base_rs::runtime::task::test_block_on(async move {
                let mut begun = Some(begun);
                while !stop.load(std::sync::atomic::Ordering::Relaxed) {
                    if let Some(begun) = begun.take() {
                        begun.send(()).unwrap();
                    }
                    db.put_record_field_from_ca("DET", "PROC", EpicsValue::Short(1))
                        .await
                        .unwrap();
                }
            })
        })
    };
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, first)
        .await
        .expect("the hammer never began a PROC")
        .unwrap();
    start(&db, "S").await;
    finished_point_by_point(&db, "S").await;
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    hammer.join().unwrap();
    assert!(f64_of(&db, "DET") > 0.0);
}

/// Each scan reads the other while both run: no deadlock, and no read
/// fails — a failed `dbGet` leaves the detector at its last value, 0 at the
/// first point.
#[epics_base_rs::epics_test]
async fn two_scans_reading_each_other_locally_do_not_deadlock() {
    let db = ioc(r#"record(sscan, "S1") {
  field(MPTS, "2000")
  field(NPTS, "2000")
  field(P1PV, "M")
  field(P1SP, "0")
  field(P1EP, "1")
  field(D01PV, "S2.CPT")
  field(D02PV, "S2.MPTS")
}
record(sscan, "S2") {
  field(PRIO, "HIGH")
  field(MPTS, "2000")
  field(NPTS, "2000")
  field(P1PV, "M2")
  field(P1SP, "0")
  field(P1EP, "1")
  field(D01PV, "S1.CPT")
  field(D02PV, "S1.MPTS")
}"#)
    .await;
    connected(&db, "S1", &["P1NV", "D01NV", "D02NV"]).await;
    connected(&db, "S2", &["P1NV", "D01NV", "D02NV"]).await;
    start(&db, "S1").await;
    start(&db, "S2").await;
    finished_point_by_point(&db, "S1").await;
    finished_point_by_point(&db, "S2").await;
    for scan in ["S1", "S2"] {
        let mpts = arr(&db, &format!("{scan}.D02DA"), 2000);
        assert!(mpts.iter().all(|v| *v == 2000.0), "{scan}.D02DA");
    }
}

#[epics_base_rs::epics_test]
async fn two_scans_naming_each_other_at_once_do_not_deadlock() {
    let db = ioc(r#"record(sscan, "S1") {}
record(sscan, "S2") {}"#)
    .await;
    // Each `special` holds its own record and resolves the other's field.
    let rename = |me: &'static str, other: &'static str| {
        let db = db.clone();
        std::thread::spawn(move || {
            epics_base_rs::runtime::task::test_block_on(async move {
                for i in 0..20000 {
                    let pv = if i % 2 == 0 { other } else { "" };
                    db.put_pv(me, EpicsValue::String(pv.into())).await.unwrap();
                }
            })
        })
    };
    let renames = [rename("S1.D01PV", "S2.CPT"), rename("S2.D01PV", "S1.CPT")];
    // No limit here: a loaded host only takes long, a deadlock is for the
    // runner's own limit to end.
    for thread in renames {
        thread.join().unwrap();
    }
}

/// Every event `sub` has queued, array or scalar.
fn events(sub: &mut DbSubscription) -> usize {
    let mut n = 0;
    while sub.try_recv_event().is_ok() {
        n += 1;
    }
    n
}

const POSTED: &str = r#"
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "4")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "4")
  field(D01PV, "D")
  field(T1PV, "D.PROC")
  field(PDLY, "0.1")
  field(ATIME, "0.1")
}"#;

/// C's array posts name `posBufPtr[i].pBufA`/`pBufB`, and `PnCA`'s address
/// is `p_ca`, which C never sets (CBUG-AB4, sscanRecord.c:545, :1880,
/// :2212-2213, :5372-5373). Every post of the buffers reaches `PnCA` here.
#[epics_base_rs::epics_test]
async fn every_scan_and_preview_post_reaches_a_positioner_ca() {
    let db = ioc(POSTED).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    let mut ra = DbSubscription::subscribe(&db, "S.P1RA").await.unwrap();
    let mut ca = DbSubscription::subscribe(&db, "S.P1CA").await.unwrap();
    sleep(Duration::from_millis(50)).await;
    events(&mut ra);
    events(&mut ca);
    start(&db, "S").await;
    finished(&db, "S").await;
    sleep(Duration::from_millis(100)).await;
    let scanned = events(&mut ra);
    assert!(scanned > 0);
    assert_eq!(events(&mut ca), scanned, "P1CA through the scan");
    put_field(&db, "S", "CMND", EpicsValue::Enum(2)).await;
    sleep(Duration::from_millis(100)).await;
    let previewed = events(&mut ra);
    assert!(previewed > 0);
    assert_eq!(events(&mut ca), previewed, "P1CA through the preview");
}

/// C's `nullArray` post reaches only detectors without buffers; D01-D04
/// have theirs from `init_record`, so an unacquired D02 hears nothing
/// (sscanRecord.c:836-844, :2213-2221).
#[epics_base_rs::epics_test]
async fn the_null_array_post_reaches_only_detectors_without_buffers() {
    let db = ioc(POSTED).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    let mut subs = Vec::new();
    for f in ["D02DA", "D02CA", "D05DA", "D05CA"] {
        subs.push(
            DbSubscription::subscribe(&db, &format!("S.{f}"))
                .await
                .unwrap(),
        );
    }
    sleep(Duration::from_millis(50)).await;
    for s in &mut subs {
        events(s);
    }
    start(&db, "S").await;
    finished(&db, "S").await;
    put_field(&db, "S", "CMND", EpicsValue::Enum(2)).await;
    sleep(Duration::from_millis(100)).await;
    let n: Vec<usize> = subs.iter_mut().map(events).collect();
    assert_eq!(n[..2], [0, 0], "unacquired D02");
    assert!(n[2] > 0 && n[3] > 0, "bufferless D05: {n:?}");
}

/// Adding to the previous scan, C reads every array detector into one
/// shared `dataBuffer`, and a failed get (a STRING waveform read as
/// DBR_FLOAT) leaves the previous detector's read there to be summed
/// (CBUG-AB5, sscanRecord.c:3777-3806). A failed get reads zeros here.
#[epics_base_rs::epics_test]
async fn a_failed_array_get_while_adding_adds_nothing() {
    let db = ioc(r#"
record(waveform, "W1") {
  field(FTVL, "DOUBLE")
  field(NELM, "4")
}
record(waveform, "WS") {
  field(FTVL, "STRING")
  field(NELM, "4")
}
record(sscan, "S") {
  field(MPTS, "4")
  field(NPTS, "4")
  field(ACQT, "1D ARRAY")
  field(ACQM, "ADD TO PREV")
  field(D01PV, "W1")
  field(D02PV, "WS")
}"#)
    .await;
    put(
        &db,
        "W1",
        EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0, 4.0].into()),
    )
    .await;
    put(
        &db,
        "WS",
        EpicsValue::StringArray(
            ["abc", "def", "ghi", "jkl"]
                .map(epics_base_rs::types::PvString::from)
                .to_vec()
                .into(),
        ),
    )
    .await;
    connected(&db, "S", &["D01NV", "D02NV"]).await;
    for sum in [[1.0, 2.0, 3.0, 4.0], [2.0, 4.0, 6.0, 8.0]] {
        start(&db, "S").await;
        finished(&db, "S").await;
        assert_eq!(arr(&db, "S.D01DA", 4), sum);
        assert_eq!(arr(&db, "S.D02DA", 4), [0.0; 4]);
    }
}

/// The same unchecked get without adding: C reads into the fill buffer, so a
/// failed get leaves the data it held two scans before (CBUG-AB5,
/// sscanRecord.c:3777, :3793-3796). A failed get reads zeros here.
#[epics_base_rs::epics_test]
async fn a_failed_array_get_reads_zeros_not_an_older_scan() {
    let db = ioc(r#"
record(waveform, "WS") {
  field(FTVL, "STRING")
  field(NELM, "4")
}
record(sscan, "S") {
  field(MPTS, "4")
  field(NPTS, "4")
  field(ACQT, "1D ARRAY")
  field(D01PV, "WS")
}"#)
    .await;
    let strings = |s: [&str; 4]| {
        EpicsValue::StringArray(s.map(epics_base_rs::types::PvString::from).to_vec().into())
    };
    connected(&db, "S", &["D01NV"]).await;
    let scans = [
        (["1", "2", "3", "4"], [1.0, 2.0, 3.0, 4.0]),
        (["5", "6", "7", "8"], [5.0, 6.0, 7.0, 8.0]),
        (["abc", "def", "ghi", "jkl"], [0.0; 4]),
    ];
    for (text, read) in scans {
        put(&db, "WS", strings(text)).await;
        start(&db, "S").await;
        finished(&db, "S").await;
        assert_eq!(arr(&db, "S.D01DA", 4), read, "{text:?}");
    }
}

// The record's scanOnce sites (sscanRecord.c's 15 calls), one case each
// where a missing call or a wrong condition hangs or retimes the scan.
// Reached by every step scan above: the trigger notify (2498) and the
// positioner notify (2547); by start_pos_returns_.. the retrace (2538).
// doPuts' DO_PUTS_TRIG (4403) shares the trigger tail with 2498 and needs
// every trigger put to fail or complete inside doPuts, which a connected
// local trigger never does.

const NO_TRIG: &str = r#"record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
  field(D01PV, "M")
}"#;

/// No trigger PV: a step scan falls through to the read and never waits
/// DDLY (contScan, 3388-3395); a fly scan's first point goes through doPuts,
/// which schedules the read itself (4336), at once with DDLY 0 and through
/// delayCallback (2431) after DDLY otherwise. A step scan that waited its DDLY
/// would not finish.
#[epics_base_rs::epics_test]
async fn with_no_trigger_only_a_fly_start_waits_ddly() {
    for (fly, ddly) in [(false, 3600.0f32), (true, 0.0), (true, 0.3)] {
        let db = ioc(NO_TRIG).await;
        connected(&db, "S", &["P1NV", "D01NV"]).await;
        if fly {
            put(&db, "S.P1SM", EpicsValue::Enum(2)).await;
        }
        put(&db, "S.DDLY", EpicsValue::Float(ddly)).await;
        let t0 = std::time::Instant::now();
        start(&db, "S").await;
        finished(&db, "S").await;
        let took = t0.elapsed().as_secs_f32();
        assert!(!fly || took >= ddly, "DDLY {ddly}: took {took}");
    }
}

/// The trigger's notify with DDLY set goes through delayCallback (2498's
/// delayed branch, then 2431).
#[epics_base_rs::epics_test]
async fn a_trigger_notify_with_ddly_reads_after_the_delay() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(3)).await;
    put(&db, "S.DDLY", EpicsValue::Float(0.3)).await;
    let t0 = std::time::Instant::now();
    start(&db, "S").await;
    finished(&db, "S").await;
    assert!(t0.elapsed().as_secs_f64() >= 0.9);
    assert_eq!(arr(&db, "S.D01DA", 3), [10.0, 30.0, 50.0]);
}

/// AWCT holds each point for a client (WTNG); the client's WAIT=0 is what
/// moves the scan on (special WAIT, 1651).
#[epics_base_rs::epics_test]
async fn a_client_wait_holds_each_point_until_the_client_releases_it() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(2)).await;
    put_field(&db, "S", "AWCT", EpicsValue::Short(1)).await;
    start(&db, "S").await;
    for point in 1..=2 {
        wait_until("S.WTNG", || f64_of(&db, "S.WTNG") == 1.0).await;
        sleep(Duration::from_millis(200)).await;
        assert_eq!(f64_of(&db, "S.CPT"), f64::from(point - 1), "held");
        put_field(&db, "S", "WAIT", EpicsValue::Short(0)).await;
        wait_until("S.CPT", || f64_of(&db, "S.CPT") == f64::from(point)).await;
    }
    finished(&db, "S").await;
}

/// AWAIT holds the end of the scan in SAVE_DATA_WAIT; clearing it ends the
/// scan (special AWAIT, 1663).
#[epics_base_rs::epics_test]
async fn await_holds_the_scan_end_until_cleared() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(2)).await;
    put_field(&db, "S", "AWAIT", EpicsValue::Short(1)).await;
    start(&db, "S").await;
    wait_until("S.CPT", || f64_of(&db, "S.CPT") == 2.0).await;
    sleep(Duration::from_millis(300)).await;
    assert_eq!(f64_of(&db, "S.BUSY"), 1.0, "held for the client");
    put_field(&db, "S", "AWAIT", EpicsValue::Short(0)).await;
    finished(&db, "S").await;
}

/// A pause rescinded with RDLY resumes through delayCallback after RDLY,
/// not at once (special PAUS, 1529's delayed branch).
#[epics_base_rs::epics_test]
async fn a_rescinded_pause_waits_rdly_before_resuming() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.PDLY", EpicsValue::Float(0.2)).await;
    put(&db, "S.RDLY", EpicsValue::Float(0.8)).await;
    start(&db, "S").await;
    wait_until("S.CPT >= 1", || f64_of(&db, "S.CPT") >= 1.0).await;
    put_field(&db, "S", "PAUS", EpicsValue::Short(1)).await;
    sleep(Duration::from_millis(500)).await;
    let held = f64_of(&db, "S.CPT");
    put_field(&db, "S", "PAUS", EpicsValue::Short(0)).await;
    sleep(Duration::from_millis(400)).await;
    assert_eq!(f64_of(&db, "S.CPT"), held, "RDLY not yet out");
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 5), [10.0, 20.0, 30.0, 40.0, 50.0]);
}

/// The array-read trigger's notify ends the scan (2518).
#[epics_base_rs::epics_test]
async fn an_array_read_trigger_notify_ends_the_scan() {
    let db = ioc(&format!(
        r#"{ONE_D}
record(ao, "AR") {{}}"#
    ))
    .await;
    put(&db, "S.A1PV", EpicsValue::String("AR".into())).await;
    put(&db, "S.A1CD", EpicsValue::Float(7.0)).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV", "A1NV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(f64_of(&db, "AR"), 7.0);
}

/// An after-scan link with ASWAIT=Wait ends the scan from its notify (2543).
#[epics_base_rs::epics_test]
async fn a_waited_after_scan_link_ends_the_scan_from_its_notify() {
    let db = ioc(&format!(
        r#"{ONE_D}
record(ao, "AS") {{}}"#
    ))
    .await;
    put(&db, "S.ASPV", EpicsValue::String("AS".into())).await;
    put(&db, "S.ASCD", EpicsValue::Float(3.0)).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV", "ASNV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(f64_of(&db, "AS"), 3.0);
}

/// An after-scan link with ASWAIT=NoWait leaves doPuts nothing to wait
/// for: doPuts itself ends the scan (4514).
#[epics_base_rs::epics_test]
async fn an_unwaited_after_scan_link_ends_the_scan_from_do_puts() {
    let db = ioc(&format!(
        r#"{ONE_D}
record(ao, "AS") {{}}"#
    ))
    .await;
    put(&db, "S.ASPV", EpicsValue::String("AS".into())).await;
    put(&db, "S.ASCD", EpicsValue::Float(3.0)).await;
    put(&db, "S.ASWAIT", EpicsValue::Enum(1)).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV", "ASNV"]).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    wait_until("AS", || f64_of(&db, "AS") == 3.0).await;
}

/// A scan started while its trigger link connects is pending; the
/// trigger's search callback starts it (pvSearchCallback, 2939).
#[epics_base_rs::epics_test]
async fn a_scan_pending_its_trigger_starts_from_the_search_callback() {
    let db = ioc(r#"record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
  field(D01PV, "D")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "D01NV"]).await;
    put(&db, "S.T1PV", EpicsValue::String("D.PROC".into())).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 3), [10.0, 20.0, 30.0]);
}

/// A scan started while its positioner connects is pending until the
/// positioner's confirming get lands (posMonCallbackGetCB, 3070).
#[epics_base_rs::epics_test]
async fn a_scan_pending_its_positioner_starts_from_the_monitor_get() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.NPTS", EpicsValue::Long(3)).await;
    put(&db, "S.P1PV", EpicsValue::String("M2".into())).await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 3), [1.0, 3.0, 5.0]);
}

/// A detector the database does not resolve by name (a filtered channel)
/// is an array read through its link; the get's callback ends the scan
/// (userGetCallback, 2612).
#[epics_base_rs::epics_test]
async fn a_linked_array_detector_ends_the_scan_from_its_get_callback() {
    let db = ioc(r#"record(waveform, "W") {
  field(FTVL, "DOUBLE")
  field(NELM, "5")
}
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "5")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "5")
}"#)
    .await;
    put(
        &db,
        "S.D01PV",
        EpicsValue::String(r#"W.VAL{"arr":{}}"#.into()),
    )
    .await;
    connected(&db, "S", &["P1NV", "D01NV"]).await;
    put(
        &db,
        "W",
        EpicsValue::DoubleArray(vec![7.0, 6.0, 5.0, 4.0, 3.0].into()),
    )
    .await;
    start(&db, "S").await;
    finished(&db, "S").await;
    assert_eq!(arr(&db, "S.D01DA", 5), [7.0, 6.0, 5.0, 4.0, 3.0]);
}

/// A trigger still busy with a killed scan's put-callback refuses this one,
/// so no notify will count the triggers down: doPuts schedules the read
/// itself (DO_PUTS_TRIG, 4403) and the scan runs on without the trigger.
#[epics_base_rs::epics_test]
async fn a_busy_trigger_leaves_do_puts_to_schedule_the_read() {
    let db = ioc(r#"record(calcout, "TR") {
  field(CALC, "1")
  field(ODLY, "2")
}
record(sscan, "S") {
  field(MPTS, "10")
  field(NPTS, "3")
  field(P1PV, "M")
  field(P1SP, "1")
  field(P1EP, "3")
  field(D01PV, "D")
  field(T1PV, "TR.PROC")
}"#)
    .await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    start(&db, "S").await;
    // The first point's trigger put waits on TR's two-second ODLY. An abort
    // waits for it; a second EXSC=0 kills the scan without waiting.
    wait_until("TR.PACT", || f64_of(&db, "TR.PACT") == 1.0).await;
    put_field(&db, "S", "EXSC", EpicsValue::Short(0)).await;
    put_field(&db, "S", "EXSC", EpicsValue::Short(0)).await;
    wait_until("S.BUSY", || f64_of(&db, "S.BUSY") == 0.0).await;
    assert_eq!(f64_of(&db, "TR.PACT"), 1.0, "TR still owes its callback");
    let t0 = std::time::Instant::now();
    start(&db, "S").await;
    finished(&db, "S").await;
    assert!(t0.elapsed() < Duration::from_millis(1500), "waited for TR");
    assert_eq!(f64_of(&db, "S.CPT"), 3.0);
    assert_eq!(f64_of(&db, "TR.PACT"), 1.0, "TR never took this scan's put");
}

/// doPuts is a `callbackRequest` (sscanRecord.c:3298), and one made after
/// `iocShutdown`'s `callbackStop` (iocInit.c:733-735) never runs: a scan
/// started then moves nothing.
#[epics_base_rs::epics_test]
async fn a_scan_started_after_shutdown_moves_nothing() {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    db.scan_control().stop();
    start(&db, "S").await;
    // absence-window: a refused doPuts leaves nothing to wait on.
    sleep(Duration::from_millis(500)).await;
    assert_eq!((f64_of(&db, "M"), f64_of(&db, "S.CPT")), (0.0, 0.0));
}

/// WTNG after a client's WAIT=1 lands in the first point's PDLY wait, the
/// IOC stopped in that wait or not: `delayCallback` holds the point for the
/// client (sscanRecord.c:2502), and its request is made when the delay
/// expires (callback.c:404-408).
async fn wtng_after_a_wait_put_in_pdly(stop: bool) -> f64 {
    let db = ioc(ONE_D).await;
    connected(&db, "S", &["P1NV", "D01NV", "T1NV"]).await;
    put(&db, "S.PDLY", EpicsValue::Float(0.3)).await;
    start(&db, "S").await;
    wait_until("M=1", || f64_of(&db, "M") == 1.0).await;
    put_field(&db, "S", "WAIT", EpicsValue::Short(1)).await;
    if stop {
        db.scan_control().stop();
        // absence-window: an expiry refused after the stop holds no point.
        sleep(Duration::from_millis(600)).await;
    } else {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while f64_of(&db, "S.WTNG") != 1.0 && std::time::Instant::now() < deadline {
            sleep(Duration::from_millis(5)).await;
        }
    }
    f64_of(&db, "S.WTNG")
}

#[epics_base_rs::epics_test]
async fn a_pdly_expiry_waits_for_the_client_while_the_ioc_runs() {
    assert_eq!(wtng_after_a_wait_put_in_pdly(false).await, 1.0);
}

#[epics_base_rs::epics_test]
async fn a_pdly_expiry_after_shutdown_never_runs() {
    assert_eq!(wtng_after_a_wait_put_in_pdly(true).await, 0.0);
}

/// C `get_array_info` (`sscanRecord.c:1896-1997`) answers MPTS for a
/// detector array, for every field outside P1PA..P4PA, and for those through
/// its positioner-array branch: whatever the field, never VAL's count.
#[test]
fn every_field_counts_mpts() {
    use epics_base_rs::server::record::Record;
    let mut rec = sscan_rs::records::sscan::SscanRecord::default();
    rec.put_field("MPTS", EpicsValue::Long(7)).unwrap();
    for field in [
        "VAL", "P1PA", "P4PA", "P1RA", "P1CA", "D01DA", "D70CA", "P1PV", "DESC",
    ] {
        assert_eq!(rec.get_array_info(field), Some(7), "{field}");
    }
}
