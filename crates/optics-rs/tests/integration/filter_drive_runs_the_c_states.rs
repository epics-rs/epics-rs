//! The compiled `filterDrive.st` on `filterDrive.db` and
//! `filterBladeNoSensor.db` blades: the `needRecalc`, `externalIO` and
//! `STATUS_BUSY` clauses of `waiting` (`filterDrive.st:413-467`), and C's
//! console lines against snc 2.2.9's build of the same program.

#[cfg(tokio_backend)]
use crate::guarded_motor;
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
#[cfg(tokio_backend)]
use epics_seq_rs::seq_idle_state;
use epics_seq_rs::{SeqThreadId, seq, seq_stop};
use optics_rs::snl::filter_drive::filterDrive;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

const DB: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/db/");

/// Each of `n` blades' output channel, and the energy.
fn outs(n: usize) -> String {
    let mut db: String = (1..=n)
        .map(|i| format!("record(stringout, \"F:o{i}\") {{ field(VAL, \"out\") }}\n"))
        .collect();
    db.push_str("record(ao, \"F:kev\") { field(VAL, \"10\") }\n");
    db
}

fn macros(kv: &[(&str, &str)]) -> HashMap<String, String> {
    kv.iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

/// The program on the IOC; the scan owner keeps the scan threads up.
struct Fd {
    ioc: Arc<PvDatabase>,
    _scan: ScanOwner,
    tid: SeqThreadId,
}

/// The IOC with `n` blades, booted past C's four seconds of `start`/`init`
/// sleeps and the `update_filters` passes they end in.
async fn boot(n: usize) -> Fd {
    boot_with(n, "").await
}

/// [`boot`], with `extra` loaded after the blades.
async fn boot_with(n: usize, extra: &str) -> Fd {
    boot_on(IocBuilder::new(), &filter_db(), n, extra).await
}

fn filter_db() -> String {
    std::fs::read_to_string(format!("{DB}filterDrive.db")).unwrap()
}

/// [`boot_with`] on `builder`, with `filter_db` for `filterDrive.db`.
async fn boot_on(builder: IocBuilder, filter_db: &str, n: usize, extra: &str) -> Fd {
    let mut b = builder
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .db_string(&outs(n), &macros(&[]))
        .unwrap()
        .db_string(
            filter_db,
            &macros(&[("P", "F:"), ("R", "f:"), ("DESC", "fd"), ("KEV", "F:kev")]),
        )
        .unwrap();
    for i in 1..=n {
        let (i, out) = (i.to_string(), format!("F:o{i}"));
        b = b
            .db_file(
                &format!("{DB}filterBladeNoSensor.db"),
                &macros(&[
                    ("P", "F:"),
                    ("R", "f:"),
                    ("N", &i),
                    ("DESC", "b"),
                    ("OUT", &out),
                    ("OUT_STRING", "out"),
                    ("IN_STRING", "in"),
                ]),
            )
            .unwrap();
    }
    let b = b.db_string(extra, &macros(&[])).unwrap();
    let ioc = b.build_served().await.unwrap().0;
    let scan = ScanOwner::start(ioc.clone());
    let tid = seq(
        &filterDrive,
        &format!("NAME=filterDrive,P=F:,R=f:,NUM_FILTERS={n}"),
        0,
        &ioc,
    )
    .expect("filterDrive starts");
    // The first pass computes every blade and clears the busy `init` set;
    // the passes behind it take milliseconds.
    let last = format!("F:f:Fi{}:Transmission", n.min(32));
    let t0 = std::time::Instant::now();
    while f64_of(&ioc, &last).await == 0.0 || f64_of(&ioc, "F:f:Status").await != 0.0 {
        assert!(t0.elapsed() < Duration::from_secs(60), "boot never ended");
        task::sleep(Duration::from_millis(50)).await;
    }
    task::sleep(Duration::from_millis(1000)).await;
    Fd {
        ioc,
        _scan: scan,
        tid,
    }
}

async fn put(ioc: &PvDatabase, pv: &str, v: EpicsValue) {
    let (rec, field) = pv.split_once('.').unwrap_or((pv, "VAL"));
    ioc.put_record_field_from_ca_no_notify(rec, field, v)
        .await
        .unwrap();
}

async fn f64_of(ioc: &PvDatabase, pv: &str) -> f64 {
    ioc.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn string_of(ioc: &PvDatabase, pv: &str) -> String {
    match ioc.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.to_string(),
        v => format!("{v:?}"),
    }
}

/// `init` raises `needRecalc` and the connect monitors raise the rest, so
/// boot ends in `update_filters`: the count is published and the busy record
/// the init puts set is cleared.
#[epics_base_rs::epics_test]
async fn boot_publishes_the_count_and_clears_busy() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    assert_eq!(f64_of(&f.ioc, "F:f:NumFilters").await, 2.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Status").await, 0.0);
    assert_eq!(string_of(&f.ioc, "F:f:Message").await, "OK");
    seq_stop(f.tid);
}

/// A start moves no blade: what the mask setpoint reads then is not a
/// request, and a mask put to the running program drives the blades.
///
/// Not as in C, which drove them to the saved mask.
#[epics_base_rs::epics_test]
async fn a_start_leaves_the_blades_where_they_are() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(2, SAVED).await;
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(2.0)).await;
    assert!(once(async || blades(&f.ioc).await == SECOND_IN).await);
    seq_stop(f.tid);
}

/// A saved mask for the second blade, with the first one in.
const SAVED: &str = r#"
record(stringout, "F:o1") { field(VAL, "in") }
record(ao, "F:f:FilterMaskSetpoint") { field(VAL, "2") }
record(ao, "F:f:TransmissionSetpoint") { field(VAL, "1") }
"#;
const FIRST_IN: &str = "in out 1";
const SECOND_IN: &str = "out in 2";
#[cfg(tokio_backend)]
const BOTH_IN: &str = "in in 3";
#[cfg(tokio_backend)]
const NONE_IN: &str = "out out 0";

/// The outputs of two blades, and the mask read back.
async fn blades(ioc: &PvDatabase) -> String {
    format!(
        "{} {} {}",
        string_of(ioc, "F:o1").await,
        string_of(ioc, "F:o2").await,
        f64_of(ioc, "F:f:FilterMask").await
    )
}

/// Whether `fact` holds within [`fact_budget::FACT_BUDGET`].
async fn once(fact: impl AsyncFn() -> bool) -> bool {
    let deadline = task::deadline_from_now(fact_budget::FACT_BUDGET);
    while !fact().await {
        if task::Instant::now() >= deadline {
            return false;
        }
        task::sleep(Duration::from_millis(50)).await;
    }
    true
}

/// The records of an IOC just started.
#[cfg(tokio_backend)]
async fn load(records: &str) -> Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(records, &macros(&[]))
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

/// The CA server of `db`: dropped, its runtime closes its circuits.
#[cfg(tokio_backend)]
async fn serve(port: u16, db: &Arc<PvDatabase>) -> tokio::runtime::Runtime {
    // RTEMS-EXEC-MODEL-ALLOW(1): not built on the exec backend, by the cfg above.
    let rt = tokio::runtime::Runtime::new().unwrap();
    let db = db.clone();
    let built = rt.spawn(async move {
        epics_ca_rs::server::CaServer::from_parts(db, port, Some(0), None, None)
            .await
            .unwrap()
    });
    let server = built.await.unwrap();
    rt.spawn(async move { server.run().await });
    rt
}

/// [`boot_on`] two blades, with the program's channel `name` on another IOC.
#[cfg(tokio_backend)]
async fn boot_without(name: &str) -> Fd {
    let db = filter_db();
    let away = db.replace(
        &format!(r#""$(P)$(R){name}""#),
        &format!(r#""$(P)$(R)Not{name}""#),
    );
    assert_ne!(away, db);
    let saved = SAVED.replace(&format!("F:f:{name}"), &format!("F:f:Not{name}"));
    boot_on(guarded_motor::client(), &away, 2, &saved).await
}

#[cfg(tokio_backend)]
async fn is_in(f: &Fd, state: &str) -> bool {
    once(async || seq_idle_state(f.tid) == Some(state)).await
}

/// While a channel is away the program waits in `init`. Back again, it
/// leaves the blades where they are, unless a mask was put meanwhile, be it
/// the last one again.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_mask_put_in_an_outage_is_carried_out_after_it() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let debug = load(r#"record(ao, "F:f:Debug") {}"#).await;
    let mut server = serve(port, &debug).await;
    let f = boot_without("Debug").await;
    for (case, mask, want) in [
        ("none", None, FIRST_IN),
        ("a new one", Some(3.0), BOTH_IN),
        ("the last one", Some(3.0), BOTH_IN),
        ("none after these", None, NONE_IN),
    ] {
        assert!(is_in(&f, "waiting").await, "{case}");
        server.shutdown_background();
        assert!(is_in(&f, "init").await, "{case}");
        if let Some(mask) = mask {
            put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(mask)).await;
        }
        server = serve(port, &debug).await;
        assert!(is_in(&f, "waiting").await, "{case}");
        assert_eq!(blades(&f.ioc).await, want, "{case}");
        put(&f.ioc, "F:f:TransmissionSetpoint", EpicsValue::Double(1.0)).await;
        assert!(
            once(async || blades(&f.ioc).await == NONE_IN).await,
            "{case}"
        );
    }
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The mask setpoint of another IOC comes back: with the circuit alone, or
/// with its saved mask after a restart, it is no request. One put there
/// meanwhile is, be it the last one again.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_mask_channel_that_comes_back_moves_no_blade() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let saved = r#"record(ao, "F:f:FilterMaskSetpoint") { field(VAL, "2") field(MDEL, "-1") }"#;
    let mut masks = load(saved).await;
    let mut server = serve(port, &masks).await;
    let f = boot_without("FilterMaskSetpoint").await;
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    for (case, restarted, mask, want) in [
        ("the circuit", false, None, NONE_IN),
        ("the circuit, last mask put", false, Some(3.0), BOTH_IN),
        ("a restart", true, None, NONE_IN),
        ("a restart, mask put after it", true, Some(3.0), BOTH_IN),
    ] {
        for (mask, there) in [(1.0, FIRST_IN), (3.0, BOTH_IN)] {
            put(&masks, "F:f:FilterMaskSetpoint", EpicsValue::Double(mask)).await;
            assert!(once(async || blades(&f.ioc).await == there).await, "{case}");
        }
        put(&f.ioc, "F:f:TransmissionSetpoint", EpicsValue::Double(1.0)).await;
        assert!(
            once(async || blades(&f.ioc).await == NONE_IN).await,
            "{case}"
        );
        assert!(is_in(&f, "waiting").await, "{case}");
        server.shutdown_background();
        assert!(is_in(&f, "init").await, "{case}");
        if restarted {
            masks = load(saved).await;
        }
        if let Some(mask) = mask {
            put(&masks, "F:f:FilterMaskSetpoint", EpicsValue::Double(mask)).await;
        }
        server = serve(port, &masks).await;
        assert!(is_in(&f, "waiting").await, "{case}");
        assert_eq!(blades(&f.ioc).await, want, "{case}");
    }
    server.shutdown_background();
    seq_stop(f.tid);
}

/// `sync THICK needRecalc`: a thickness change recomputes that blade.
#[epics_base_rs::epics_test]
async fn a_thickness_change_recomputes_the_blade() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    let before = f64_of(&f.ioc, "F:f:Fi1:Transmission").await;
    put(&f.ioc, "F:f:Fi1:Thickness", EpicsValue::Double(400.0)).await;
    task::sleep(Duration::from_millis(500)).await;
    let after = f64_of(&f.ioc, "F:f:Fi1:Transmission").await;
    assert!(after < before, "{after} after 400 um, {before} before");
    seq_stop(f.tid);
}

/// `sync OUTGET externalIO`: a blade moved by something else takes its `Set`
/// from the readback, and says so.
#[epics_base_rs::epics_test]
async fn an_external_out_change_takes_the_blade_set() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    put(&f.ioc, "F:o2", EpicsValue::String("in".into())).await;
    task::sleep(Duration::from_millis(500)).await;
    assert_eq!(f64_of(&f.ioc, "F:f:Fi2:Set").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "F:f:FilterMask").await, 2.0);
    assert_eq!(
        string_of(&f.ioc, "F:f:Message").await,
        "Filter state set by external agent."
    );
    seq_stop(f.tid);
}

/// `when (STATUS_BUSY)`: a busy record set from outside runs
/// `update_filters`, whose `changeFlag` clears it.
#[epics_base_rs::epics_test]
async fn an_outside_busy_is_cleared_by_update_filters() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    put(&f.ioc, "F:f:Status", EpicsValue::Enum(1)).await;
    task::sleep(Duration::from_millis(500)).await;
    assert_eq!(f64_of(&f.ioc, "F:f:Status").await, 0.0);
    seq_stop(f.tid);
}

/// With no blade enabled the table is one pattern, all out, and both steps
/// fall back to the current transmission (`filterDrive.st:536-627`).
#[epics_base_rs::epics_test]
async fn no_enabled_blade_leaves_one_pattern() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    assert!(f64_of(&f.ioc, "F:f:TransmissionDown").await < 1.0);
    for pv in ["F:f:Fi1:Enable", "F:f:Fi2:Enable"] {
        put(&f.ioc, pv, EpicsValue::Enum(0)).await;
        task::sleep(Duration::from_millis(1000)).await;
    }
    for pv in [
        "F:f:Transmission",
        "F:f:TransmissionUp",
        "F:f:TransmissionDown",
    ] {
        assert_eq!(f64_of(&f.ioc, pv).await, 1.0, "{pv}");
    }
    seq_stop(f.tid);
}

/// A locked inserted blade is in every pattern and a disabled one in none:
/// of three blades, the table is blade 1 alone and blades 1 and 2.
///
/// The blades go in from the hardware side. A `Set` put races its own
/// readback, in C too: `SetBusy` wakes `update_filters` before the `OutGet`
/// CP link has the new output, and the stale `OUTGET` is put back to `Set`.
#[epics_base_rs::epics_test]
async fn locked_and_disabled_blades_shape_the_patterns() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(3).await;
    for (pv, v) in [
        ("F:o1", EpicsValue::String("in".into())),
        ("F:f:Fi1:Lock", EpicsValue::Enum(1)),
        ("F:o3", EpicsValue::String("in".into())),
        ("F:f:Fi3:Enable", EpicsValue::Enum(0)),
    ] {
        put(&f.ioc, pv, v).await;
        task::sleep(Duration::from_millis(1000)).await;
    }
    let t1 = f64_of(&f.ioc, "F:f:Fi1:Transmission").await;
    let t2 = f64_of(&f.ioc, "F:f:Fi2:Transmission").await;
    assert_eq!(f64_of(&f.ioc, "F:f:FilterMask").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Transmission").await, t1);
    assert_eq!(f64_of(&f.ioc, "F:f:TransmissionUp").await, t1);
    assert_eq!(f64_of(&f.ioc, "F:f:TransmissionDown").await, t1 * t2);
    seq_stop(f.tid);
}

/// A blade in the beam with a NaN thickness leaves the current pattern
/// unfound (`filterDrive.st:576-582`): the steps fall back to it, and a step
/// down selects no pattern and moves nothing. Blade 1 goes in from the
/// hardware side, as in [`locked_and_disabled_blades_shape_the_patterns`].
///
/// C defect fixed: C read and printed `fltrsIn[-1]` there.
#[epics_base_rs::epics_test]
async fn an_unfound_current_pattern_selects_nothing() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    for (pv, v) in [
        ("F:f:Debug", EpicsValue::Double(1.0)),
        ("F:o1", EpicsValue::String("in".into())),
        ("F:f:Fi1:Thickness", EpicsValue::Double(f64::NAN)),
    ] {
        put(&f.ioc, pv, v).await;
        task::sleep(Duration::from_millis(1000)).await;
    }
    assert!(f64_of(&f.ioc, "F:f:TransmissionDown").await.is_nan());
    put(&f.ioc, "F:f:TransmissionStepDown", EpicsValue::Enum(1)).await;
    task::sleep(Duration::from_millis(1000)).await;
    assert_eq!(f64_of(&f.ioc, "F:f:Fi1:Set").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Fi2:Set").await, 0.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Status").await, 0.0);
    seq_stop(f.tid);
}

/// A setpoint below every pattern when none is below 1.0 (both blades 0 um)
/// keeps the current pattern (`filterDrive.st:674-692`).
///
/// C defect fixed: C took `indMin` from the earlier table, where both blades
/// in was the lowest, and put them in.
#[epics_base_rs::epics_test]
async fn no_pattern_below_one_keeps_the_current_one() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    for (pv, v) in [
        ("F:f:TransmissionSetpoint", 0.0001),
        ("F:f:TransmissionSetpoint", 1.0),
        ("F:f:Fi1:Thickness", 0.0),
        ("F:f:Fi2:Thickness", 0.0),
        ("F:f:TransmissionSetpoint", 0.5),
    ] {
        put(&f.ioc, pv, EpicsValue::Double(v)).await;
        task::sleep(Duration::from_millis(2000)).await;
    }
    assert_eq!(f64_of(&f.ioc, "F:f:Fi1:Set").await, 0.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Fi2:Set").await, 0.0);
    assert_eq!(string_of(&f.ioc, "F:f:Message").await, "OK - No change");
    seq_stop(f.tid);
}

/// With `MAX_FILTERS` blades, 16 of them disabled, a mask in range takes
/// its blades (`filterDrive.st:752-799`).
///
/// C defect fixed: C bounded the mask by `(1 << 32) - 1`, which x86 makes
/// `0`, and refused every mask but 0.
#[epics_base_rs::epics_test]
async fn a_mask_with_32_blades_takes_its_blades() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(32).await;
    for i in 17..=32 {
        put(&f.ioc, &format!("F:f:Fi{i}:Enable"), EpicsValue::Enum(0)).await;
        task::sleep(Duration::from_millis(100)).await;
    }
    task::sleep(Duration::from_millis(1000)).await;
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(5.0)).await;
    task::sleep(Duration::from_millis(3000)).await;
    assert_eq!(string_of(&f.ioc, "F:f:Message").await, "OK");
    for (i, set) in [(1, 1.0), (2, 0.0), (3, 1.0)] {
        assert_eq!(
            f64_of(&f.ioc, &format!("F:f:Fi{i}:Set")).await,
            set,
            "blade {i}"
        );
    }
    seq_stop(f.tid);
}

/// `NUM_FILTERS` past `MAX_FILTERS` runs `MAX_FILTERS` blades
/// (`filterDrive.st:342-381`).
///
/// C defect fixed: C assigned `THICK[32]`..`OUTGET[32]`, past the arrays.
#[epics_base_rs::epics_test]
async fn num_filters_past_max_filters_runs_32_blades() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(33).await;
    assert_eq!(f64_of(&f.ioc, "F:f:NumFilters").await, 32.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Status").await, 0.0);
    seq_stop(f.tid);
}

/// The calling test run again in a child whose stdout is not captured, and
/// what it printed from its first stage mark through `=== end`.
fn trace_of() -> Vec<String> {
    let out = own_process::Child::of_this_test().output();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8(out.stdout).unwrap();
    let start = stdout.find("=== ").expect("no stage mark");
    let mut trace: Vec<String> = Vec::new();
    for line in stdout[start..].lines() {
        trace.push(line.to_string());
        if line == "=== end" {
            break;
        }
    }
    trace
}

/// A stage's name, and its puts one second apart and a second after the
/// last.
type Stage = (&'static str, &'static [(&'static str, &'static str)]);

/// The stages of `tests/oracle/filterDrive_debug.txt`.
const STAGES: &[Stage] = &[
    (
        "debug 15, energy 12",
        &[("F:f:Debug", "15"), ("F:kev", "12")],
    ),
    (
        "debug 1, setpoint 0.5",
        &[("F:f:Debug", "1"), ("F:f:TransmissionSetpoint", "0.5")],
    ),
    ("step up", &[("F:f:TransmissionStepUp", "1")]),
    ("step down", &[("F:f:TransmissionStepDown", "1")]),
    ("mask 9", &[("F:f:FilterMaskSetpoint", "9")]),
    ("mask 2", &[("F:f:FilterMaskSetpoint", "2")]),
    ("setpoint 0.5", &[("F:f:TransmissionSetpoint", "0.5")]),
    ("setpoint 0.5 again", &[("F:f:TransmissionSetpoint", "0.5")]),
    (
        "step down at the bottom",
        &[("F:f:TransmissionStepDown", "1")],
    ),
    ("mask 0", &[("F:f:FilterMaskSetpoint", "0")]),
    ("step up at the top", &[("F:f:TransmissionStepUp", "1")]),
    ("energy 1000", &[("F:kev", "1000")]),
    (
        "debug 0, material Xx, energy 10",
        &[
            ("F:f:Debug", "0"),
            ("F:f:Fi1:Material.ZRST", "Xx"),
            ("F:kev", "10"),
        ],
    ),
    (
        "debug 1, material 0",
        &[("F:f:Debug", "1"), ("F:f:Fi1:Material", "0")],
    ),
    // Each `calcTrans` and table bit alone, blade 1 still on `Xx`.
    ("debug 2, energy 12", &[("F:f:Debug", "2"), ("F:kev", "12")]),
    ("debug 4, energy 13", &[("F:f:Debug", "4"), ("F:kev", "13")]),
    ("debug 8, energy 14", &[("F:f:Debug", "8"), ("F:kev", "14")]),
    ("energy 1000 at debug 8", &[("F:kev", "1000")]),
];

/// With `Debug` set, the program prints C's debug lines: the oracle is
/// `filterDrive.st` built by snc 2.2.9 against the same databases, driven by
/// the same puts from `dbpf`.
#[epics_base_rs::epics_test]
async fn debug_prints_c_lines() {
    if !own_process::is_child() {
        let trace = trace_of();
        let c: Vec<&str> = include_str!("../oracle/filterDrive_debug.txt")
            .lines()
            .collect();
        assert_eq!(trace, c);
        return;
    }
    seq_stop(drive(2, STAGES).await.tid);
}

/// `n` blades driven through `stages`, each headed by its mark, and the
/// IOC they ran on.
async fn drive(n: usize, stages: &[Stage]) -> Fd {
    let f = boot(n).await;
    for (stage, puts) in stages {
        println!("=== {stage}");
        for (pv, v) in *puts {
            let value = match v.parse::<f64>() {
                Ok(x) => EpicsValue::Double(x),
                Err(_) => EpicsValue::String((*v).into()),
            };
            put(&f.ioc, pv, value).await;
            task::sleep(Duration::from_millis(1000)).await;
        }
        task::sleep(Duration::from_millis(1000)).await;
    }
    println!("=== end");
    f
}

/// The stages of `tests/oracle/filterDrive_debug7.txt`.
const STAGES7: &[Stage] = &[
    // 128 patterns, of which C prints 100.
    ("debug 3, energy 12", &[("F:f:Debug", "3"), ("F:kev", "12")]),
    // The masks print in hex.
    (
        "debug 1, mask a",
        &[("F:f:Debug", "1"), ("F:f:FilterMaskSetpoint", "10")],
    ),
    // Six free blades of seven: the rows' two widths differ.
    (
        "debug 3, lock blade 2, mask 35",
        &[
            ("F:f:Debug", "3"),
            ("F:f:Fi2:Lock", "1"),
            ("F:f:FilterMaskSetpoint", "53"),
        ],
    ),
    (
        "debug 1, blade 7 in from outside",
        &[("F:f:Debug", "1"), ("F:o7", "in")],
    ),
];

/// Seven blades: the pattern table's 100-row cap, the hex mask lines and
/// the `externalIO` clause, against the same C program on seven blades.
#[epics_base_rs::epics_test]
async fn seven_blades_print_c_lines() {
    if !own_process::is_child() {
        let trace = trace_of();
        let c: Vec<&str> = include_str!("../oracle/filterDrive_debug7.txt")
            .lines()
            .collect();
        assert_eq!(trace, c);
        return;
    }
    seq_stop(drive(7, STAGES7).await.tid);
}

/// More free blades than the table holds: C's line and message, an empty
/// table, and steps and masks that select no pattern
/// (`filterDrive.st:523-541`).
///
/// C defect fixed: C went on to `nPerms = 1 << nEnabled` and filled
/// `transMis`/`fltrsIn`, sized `MAX_PERMS`, past their end.
#[epics_base_rs::epics_test]
async fn seventeen_free_blades_leave_the_table_empty() {
    if !own_process::is_child() {
        let update = [
            "filterDrive: ERROR: Too many filters unlocked (17/16).",
            "ERROR: Could not find current filter index",
        ];
        let busy = [
            "filterDrive: Busy record was set",
            "filterDrive: entering state: update_filters",
            update[0],
            update[1],
            "filterDrive: clearing busy record.",
        ];
        let want: Vec<&str> = [
            &[
                "=== debug 1, energy 12",
                "filterDrive: Energy change detected",
                "filterDrive: entering state: update_filters",
            ][..],
            &update,
            &[
                "=== step up at the top",
                "filterDrive: step up.",
                "Action = 1",
                "filterDrive: No more steps up available!",
            ],
            &busy,
            &[
                "=== mask 1",
                "filterDrive: filter mask setpoint changed.",
                "Action = 3",
                "filterDrive: Required filter mask: 1",
                "filterDrive: Adjusted filter mask: 1",
                "filterDrive: Cannot find the requested filter pattern!",
            ],
            &busy,
            &["=== end"],
        ]
        .concat();
        assert_eq!(trace_of(), want);
        return;
    }
    let stages: &[Stage] = &[
        ("debug 1, energy 12", &[("F:f:Debug", "1"), ("F:kev", "12")]),
        ("step up at the top", &[("F:f:TransmissionStepUp", "1")]),
        ("mask 1", &[("F:f:FilterMaskSetpoint", "1")]),
    ];
    let f = drive(17, stages).await;
    assert_eq!(
        string_of(&f.ioc, "F:f:Message").await,
        "ERROR: Too many unlocked (17/16)"
    );
    assert_eq!(f64_of(&f.ioc, "F:f:Fi1:Set").await, 0.0);
    seq_stop(f.tid);
}
