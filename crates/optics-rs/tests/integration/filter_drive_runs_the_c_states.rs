//! The compiled `filterDrive.st` on `filterDrive.db` and
//! `filterBladeNoSensor.db` blades: the `needRecalc`, `externalIO` and
//! `STATUS_BUSY` clauses of `waiting` (`filterDrive.st:413-467`), and C's
//! console lines against snc 2.2.9's build of the same program.

use crate::cut_line::{self, Line};
use crate::guarded_motor;
use crate::other_ioc::{Hold, Serving, load, serve};
use epics_base_rs::runtime::task;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE};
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
    boot_on(IocBuilder::new(), &dbs(), n, extra).await
}

/// The databases of the program and of a blade.
fn dbs() -> [String; 2] {
    ["filterDrive.db", "filterBladeNoSensor.db"]
        .map(|file| std::fs::read_to_string(format!("{DB}{file}")).unwrap())
}

/// [`boot_with`] on `builder`, with `dbs` for [`dbs`].
async fn boot_on(builder: IocBuilder, dbs: &[String; 2], n: usize, extra: &str) -> Fd {
    let f = start_on(builder, dbs, n, extra).await;
    settle(&f, n).await;
    f
}

/// [`boot_on`] without the wait for the end of the start.
async fn start_on(
    builder: IocBuilder,
    [filter_db, blade_db]: &[String; 2],
    n: usize,
    extra: &str,
) -> Fd {
    let mut b = builder
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_subroutine("linger", |_| {
            // not-a-wait: the program's put, held until it has heard what the put led to
            std::thread::sleep(Duration::from_millis(200));
            Ok(0)
        })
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
            .db_string(
                blade_db,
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
    Fd {
        ioc,
        _scan: scan,
        tid,
    }
}

async fn settle(f: &Fd, n: usize) {
    // The first pass computes every blade and clears the busy `init` set;
    // the passes behind it take milliseconds.
    let last = format!("F:f:Fi{}:Transmission", n.min(32));
    let t0 = std::time::Instant::now();
    while f64_of(&f.ioc, &last).await == 0.0 || f64_of(&f.ioc, "F:f:Status").await != 0.0 {
        assert!(t0.elapsed() < Duration::from_secs(60), "boot never ended");
        task::sleep(Duration::from_millis(50)).await;
    }
    task::sleep(Duration::from_millis(1000)).await;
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
const BOTH_IN: &str = "in in 3";
const NONE_IN: &str = "out out 0";

/// The four seconds of `start` and `init` are over long after `NumFilters`
/// is published; C forgot what was put in them.
async fn put_during_the_start_is_carried_out(name: &str, value: EpicsValue) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = start_on(IocBuilder::new(), &dbs(), 2, SAVED).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:NumFilters").await == 2.0).await);
    put(&f.ioc, &format!("F:f:{name}"), value).await;
    assert!(once(async || blades(&f.ioc).await == NONE_IN).await);
    assert!(once(async || f64_of(&f.ioc, "F:f:Status").await == 0.0).await);
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_setpoint_put_during_the_start_is_carried_out() {
    put_during_the_start_is_carried_out("TransmissionSetpoint", EpicsValue::Double(1.0)).await;
}

#[epics_base_rs::epics_test]
async fn a_step_pressed_during_the_start_is_carried_out() {
    put_during_the_start_is_carried_out("TransmissionStepUp", EpicsValue::Enum(1)).await;
}

/// A button found pressed at the start is no request.
#[epics_base_rs::epics_test]
async fn a_step_that_stood_before_the_start_is_reset() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let stands = r#"record(bo, "F:f:TransmissionStepUp") { field(VAL, "1") }"#;
    let f = boot_with(2, &format!("{SAVED}{stands}")).await;
    assert_eq!(f64_of(&f.ioc, "F:f:TransmissionStepUp").await, 0.0);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    seq_stop(f.tid);
}

/// Two blades in.
const TWO_IN: &str = r#"
record(stringout, "F:o1") { field(VAL, "in") }
record(stringout, "F:o2") { field(VAL, "in") }
"#;

/// Once armed, the program's next put of `after` puts `to` into `into` before
/// it returns, and the program has heard of it by then.
fn put_during(after: &str, into: &str, to: u32) -> String {
    format!(
        r#"
record({after}") {{ field(FLNK, "other") }}
record(ao, "armed") {{}}
record(calcout, "other") {{
    field(INPA, "armed") field(CALC, "A") field(OOPT, "Transition To Non-zero")
    field(DOPT, "Use OCAL") field(OCAL, "{to}")
    field(OUT, "F:f:{into} PP") field(FLNK, "slow")
}}
record(sub, "slow") {{ field(SNAM, "linger") }}
"#
    )
}

/// The buttons were put back at the end of an action, with a press that came
/// during it.
#[epics_base_rs::epics_test]
async fn a_step_pressed_during_an_action_is_carried_out() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let step = put_during(r#"stringin, "F:f:Message"#, "TransmissionStepUp", 1);
    let f = boot_with(2, &format!("{TWO_IN}{step}")).await;
    put(&f.ioc, "armed", EpicsValue::Double(1.0)).await;
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(2.0)).await;
    assert!(once(async || blades(&f.ioc).await == NONE_IN).await);
    seq_stop(f.tid);
}

/// The busy of a request that comes while the one before ends holds until its
/// own blades have moved.
#[epics_base_rs::epics_test]
async fn a_request_that_comes_at_the_end_of_another_stays_busy() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mask = put_during(r#"ai, "F:f:TransmissionDown"#, "FilterMaskSetpoint", 0);
    let early = r#"
record(busy, "F:f:Status") { field(FLNK, "early") }
record(calc, "early") {
    field(INPA, "armed") field(INPB, "F:f:Status") field(INPC, "F:f:FilterMask")
    field(CALC, "VAL||(A&&!B&&C)")
}
"#;
    let f = boot_with(2, &format!("{TWO_IN}{mask}{early}")).await;
    put(&f.ioc, "armed", EpicsValue::Double(1.0)).await;
    put(&f.ioc, "F:f:TransmissionStepUp", EpicsValue::Enum(1)).await;
    assert!(once(async || blades(&f.ioc).await == NONE_IN).await);
    assert!(once(async || f64_of(&f.ioc, "F:f:Status").await == 0.0).await);
    assert_eq!(f64_of(&f.ioc, "early").await, 0.0);
    seq_stop(f.tid);
}

/// A step pressed while the blades of the one before move is a step from
/// where they go; C took it from where they were, so it changed nothing.
#[epics_base_rs::epics_test]
async fn a_step_pressed_while_the_blades_move_is_a_step_more() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot_with(2, TWO_IN).await;
    assert_eq!(blades(&f.ioc).await, BOTH_IN);
    let outs = async || {
        [
            string_of(&f.ioc, "F:o1").await,
            string_of(&f.ioc, "F:o2").await,
        ]
    };
    put(&f.ioc, "F:f:TransmissionStepUp", EpicsValue::Enum(1)).await;
    assert!(once(async || outs().await != ["in", "in"]).await);
    put(&f.ioc, "F:f:TransmissionStepUp", EpicsValue::Enum(1)).await;
    assert!(once(async || blades(&f.ioc).await == NONE_IN).await);
    seq_stop(f.tid);
}

/// Requests that wait for the blades of the first to move are served by the
/// time of their puts: an absolute one makes those before it void, and a step
/// goes from what was asked before it. An invalid mask changes nothing.
///
/// Not as in C, which served a setpoint first, then the steps, then a mask,
/// and took an invalid mask for the blades as they were before the move.
#[epics_base_rs::epics_test]
async fn requests_put_during_a_move_are_served_in_their_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const UP: (&str, f64) = ("TransmissionStepUp", 1.0);
    const DOWN: (&str, f64) = ("TransmissionStepDown", 1.0);
    const NONE: (&str, f64) = ("TransmissionSetpoint", 1.0);
    const ALL: (&str, f64) = ("FilterMaskSetpoint", 3.0);
    const BAD: (&str, f64) = ("FilterMaskSetpoint", 7.0);
    let f = boot_with(2, TWO_IN).await;
    let ask = async |(name, value): (&str, f64)| {
        put(&f.ioc, &format!("F:f:{name}"), EpicsValue::Double(value)).await;
    };
    let at_rest = async || once(async || f64_of(&f.ioc, "F:f:Status").await == 0.0).await;
    let mut ends = Vec::new();
    let cases = [
        ("a step, a setpoint", vec![UP, DOWN, NONE], NONE_IN),
        ("a step, a mask", vec![NONE, UP, ALL], BOTH_IN),
        ("a mask, a setpoint", vec![UP, ALL, NONE], NONE_IN),
        ("a setpoint, a mask", vec![UP, NONE, ALL], BOTH_IN),
        ("a setpoint, a step", vec![UP, NONE, DOWN], FIRST_IN),
        (
            "a step, a setpoint, the step",
            vec![UP, DOWN, NONE, DOWN],
            FIRST_IN,
        ),
        ("a step up, one down", vec![NONE, UP, DOWN], FIRST_IN),
        ("a step down, one up", vec![NONE, DOWN, UP], NONE_IN),
        ("an invalid mask", vec![NONE, BAD], NONE_IN),
        ("a setpoint, an invalid mask", vec![UP, NONE, BAD], NONE_IN),
        ("an invalid mask, a step", vec![NONE, BAD, DOWN], FIRST_IN),
    ];
    for (case, requests, _) in &cases {
        ask(ALL).await;
        assert!(at_rest().await, "{case}");
        assert_eq!(blades(&f.ioc).await, BOTH_IN, "{case}");
        ask(requests[0]).await;
        let still = async || {
            string_of(&f.ioc, "F:o1").await == "in" && string_of(&f.ioc, "F:o2").await == "in"
        };
        assert!(once(async || !still().await).await, "{case}");
        for request in &requests[1..] {
            ask(*request).await;
        }
        assert!(at_rest().await, "{case}");
        ends.push((*case, blades(&f.ioc).await));
    }
    assert_eq!(ends, cases.map(|(case, _, end)| (case, end.to_string())));
    seq_stop(f.tid);
}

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

/// [`dbs`] without the records `names`.
fn dbs_without(names: &[&str]) -> [String; 2] {
    let mut dbs = dbs();
    for name in names {
        let record = format!(r#""$(P)$(R){name}""#);
        assert!(dbs.iter().any(|db| db.contains(&record)));
        dbs = dbs.map(|db| db.replace(&record, &format!(r#""$(P)$(R)Not{name}""#)));
    }
    dbs
}

/// [`boot_on`] two blades, with the program's channel `name` on another IOC.
async fn boot_without(name: &str) -> Fd {
    let saved = SAVED.replace(&format!("F:f:{name}"), &format!("F:f:Not{name}"));
    boot_on(guarded_motor::client(), &dbs_without(&[name]), 2, &saved).await
}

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

/// The setpoint and a button of another IOC, as the mask above.
#[cfg(tokio_backend)]
async fn a_request_channel_that_comes_back(name: &str, record: &str, request: EpicsValue) {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let pv = format!("F:f:{name}");
    let mut there = load(record).await;
    let mut server = serve(port, &there).await;
    let f = boot_without(name).await;
    for (case, restarted, requested, want) in [
        ("the circuit", false, false, FIRST_IN),
        ("a restart", true, false, FIRST_IN),
        ("a request after the restart", true, true, NONE_IN),
    ] {
        server.shutdown_background();
        assert!(is_in(&f, "init").await, "{case}");
        if restarted {
            there = load(record).await;
        }
        if requested {
            put(&there, &pv, request.clone()).await;
        }
        server = serve(port, &there).await;
        assert!(is_in(&f, "waiting").await, "{case}");
        assert_eq!(blades(&f.ioc).await, want, "{case}");
        if name == "TransmissionStepUp" {
            assert!(once(async || f64_of(&there, &pv).await == 0.0).await);
        }
    }
    server.shutdown_background();
    seq_stop(f.tid);
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_setpoint_channel_that_comes_back_moves_no_blade() {
    a_request_channel_that_comes_back(
        "TransmissionSetpoint",
        r#"record(ao, "F:f:TransmissionSetpoint") { field(VAL, "1") field(MDEL, "-1") }"#,
        EpicsValue::Double(1.0),
    )
    .await;
}

#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_button_channel_that_comes_back_moves_no_blade() {
    a_request_channel_that_comes_back(
        "TransmissionStepUp",
        r#"record(bo, "F:f:TransmissionStepUp") { field(VAL, "1") }"#,
        EpicsValue::Enum(1),
    )
    .await;
}

/// With a request record in another IOC no lock holds off a put between the
/// gets of the four: one that shows without an older one beside it is not
/// served before that.
#[epics_base_rs::epics_test]
async fn requests_put_between_the_gets_are_served_in_their_order() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    const UP: &str = "F:f:TransmissionStepUp";
    const DOWN: &str = "F:f:TransmissionStepDown";
    const SETPOINT: &str = "F:f:TransmissionSetpoint";
    const MASK: &str = "F:f:FilterMaskSetpoint";
    let there = load(r#"record(bo, "F:f:TransmissionStepUp") {}"#).await;
    let server = serve(port, &there).await;
    let f = boot_without("TransmissionStepUp").await;
    assert!(is_in(&f, "waiting").await);
    let ask = async |pv: &str, value: f64| put(&f.ioc, pv, EpicsValue::Double(value)).await;
    let reads = async || {
        let reads = async || epics_seq_rs::seq_current_state(f.tid) == Some("request");
        assert!(once(reads).await);
        // not-a-wait: the program goes on to the get of the held record
        task::sleep(Duration::from_millis(100)).await;
    };

    let mut ends = Vec::new();
    let up = Hold::of(&there, UP);
    ask(DOWN, 1.0).await;
    reads().await;
    ask(SETPOINT, 1.0).await;
    ask(MASK, 3.0).await;
    up.release();
    assert!(is_in(&f, "waiting").await);
    ends.push(blades(&f.ioc).await);

    let up = Hold::of(&there, UP);
    ask("F:f:TransmissionSetpoint.TSE", -2.0).await;
    ask("F:f:TransmissionSetpoint.PROC", 1.0).await;
    ask("F:f:TransmissionSetpoint.TSE", 0.0).await;
    reads().await;
    ask(SETPOINT, 1.0).await;
    ask(DOWN, 1.0).await;
    up.release();
    assert!(is_in(&f, "waiting").await);
    ends.push(blades(&f.ioc).await);
    assert_eq!(ends, [BOTH_IN, FIRST_IN]);

    // Both are put behind the setpoint's get of the second look.
    let up = Hold::of(&there, UP);
    ask(SETPOINT, 1.0).await;
    reads().await;
    let mask = Hold::of(&f.ioc, MASK);
    up.release();
    reads().await;
    let up = Hold::of(&there, UP);
    mask.release();
    reads().await;
    ask(SETPOINT, 1.0).await;
    ask(MASK, 3.0).await;
    up.release();
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, BOTH_IN);

    server.shutdown_background();
    seq_stop(f.tid);
}

/// A press made while the four requests are read is a request of its own: the
/// program puts the button back as it reads it, not when it has chosen.
#[epics_base_rs::epics_test]
async fn a_press_made_while_the_requests_are_read_is_a_step_more() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    const UP: &str = "F:f:TransmissionStepUp";
    const MASK: &str = "F:f:FilterMaskSetpoint";
    let there = load(r#"record(bo, "F:f:TransmissionStepUp") {}"#).await;
    let server = serve(port, &there).await;
    // In a lock set of its own: held, it holds nothing else.
    let down = r#"record(bo, "F:f:TransmissionStepDown") { field(FLNK, "") }"#;
    let without = dbs_without(&["TransmissionStepUp"]);
    let f = boot_on(guarded_motor::client(), &without, 2, down).await;
    assert!(is_in(&f, "waiting").await);
    let press = async || put(&there, UP, EpicsValue::Enum(1)).await;
    let mask = async |mask: f64| put(&f.ioc, MASK, EpicsValue::Double(mask)).await;
    for (case, between, behind, want) in [
        ("a press", None, false, NONE_IN),
        ("a press, then a mask", Some(3.0), false, BOTH_IN),
        ("a mask, then a press", Some(3.0), true, FIRST_IN),
    ] {
        mask(3.0).await;
        assert!(
            once(async || blades(&f.ioc).await == BOTH_IN).await,
            "{case}"
        );
        assert!(is_in(&f, "waiting").await, "{case}");
        let down = Hold::of(&f.ioc, "F:f:TransmissionStepDown");
        press().await;
        goes_on_in(&f, "request").await;
        if !behind {
            press().await;
        }
        if let Some(to) = between {
            mask(to).await;
        }
        if behind {
            press().await;
        }
        // not-a-wait: the events of all reach the program, which waits for the lock
        task::sleep(Duration::from_millis(100)).await;
        down.release();
        let over =
            async || f64_of(&there, UP).await == 0.0 && f64_of(&f.ioc, "F:f:Status").await == 0.0;
        assert!(once(over).await, "{case}");
        assert!(is_in(&f, "waiting").await, "{case}");
        assert_eq!(blades(&f.ioc).await, want, "{case}");
    }
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A press counts once, also when the circuit is lost with the put that takes
/// the button back.
#[epics_base_rs::epics_test]
async fn a_press_whose_put_back_is_lost_counts_once() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    const UP: &str = "F:f:TransmissionStepUp";
    let there = load(r#"record(bo, "F:f:TransmissionStepUp") {}"#).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_without("TransmissionStepUp").await;
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    assert!(once(async || blades(&f.ioc).await == BOTH_IN).await);
    assert!(is_in(&f, "waiting").await);
    line.cut_at(CA_PROTO_WRITE, 1);
    put(&there, UP, EpicsValue::Enum(1)).await;
    assert!(is_in(&f, "init").await);
    assert_eq!(f64_of(&there, UP).await, 1.0);
    line.mend();
    assert!(once(async || f64_of(&there, UP).await == 0.0).await);
    assert!(once(async || f64_of(&f.ioc, "F:f:Status").await == 0.0).await);
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The program reads a request before the event of a change put ahead of it.
#[epics_base_rs::epics_test]
async fn a_request_put_right_behind_a_change_is_served_with_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const UP: &str = "F:f:TransmissionStepUp";
    const DOWN: &str = "F:f:TransmissionStepDown";
    const SETPOINT: &str = "F:f:TransmissionSetpoint";
    const MASK: &str = "F:f:FilterMaskSetpoint";
    // Each request in a lock set of its own, the waveforms' behind the step
    // up's: the program waiting for that one leaves the others free.
    let alone = r#"
        record(ao, "F:f:Fi1:Thickness") { field(VAL, "130") }
        record(ao, "F:f:Fi2:Thickness") { field(VAL, "100") }
        record(calcout, "F:f:TransmissionTimesFactor") { field(OUT, "") }
        record(bo, "F:f:TransmissionStepUp") { field(FLNK, "") }
        record(ao, "F:f:TransmissionSetpoint") { field(FLNK, "") }
        record(bo, "F:f:TransmissionStepDown") { field(FLNK, "") }
        record(ao, "F:f:FilterMaskSetpoint") { field(FLNK, "") }
        record(waveform, "F:last1") { field(FLNK, "F:f:TransmissionSetpoint") }
        record(waveform, "F:last2") { field(FLNK, "F:f:TransmissionStepDown") }
        record(waveform, "F:last3") { field(FLNK, "F:f:FilterMaskSetpoint") }
    "#;
    let f = boot_with(2, alone).await;
    assert!(is_in(&f, "waiting").await);
    // The second blade gives it at 10 keV, both are needed at 12.
    let one_blade = f64_of(&f.ioc, "F:f:Fi2:Transmission").await * 1.0001;

    // The program's records of the energy and of the outputs follow a put over
    // a CP link, which a request put to its own record does not wait for.
    let through = async || {
        let read_back = async |out, get| {
            let set = string_of(&f.ioc, out).await == "in";
            f64_of(&f.ioc, get).await == f64::from(set)
        };
        f64_of(&f.ioc, "F:f:Energy").await == f64_of(&f.ioc, "F:kev").await
            && read_back("F:o1", "F:f:Fi1:OutGet").await
            && read_back("F:o2", "F:f:Fi2:OutGet").await
    };
    let out = EpicsValue::String("out".into());
    let mut ends = Vec::new();
    for (change, to, request, value) in [
        (
            "F:f:Fi2:Enable",
            EpicsValue::Double(0.0),
            SETPOINT,
            one_blade,
        ),
        (
            "F:f:Fi2:Enable",
            EpicsValue::Double(1.0),
            SETPOINT,
            one_blade,
        ),
        ("F:kev", EpicsValue::Double(12.0), SETPOINT, one_blade),
        ("F:f:Fi2:Lock", EpicsValue::Double(1.0), SETPOINT, 1.0),
        ("F:o2", out.clone(), MASK, 1.0),
        ("F:f:Fi2:Lock", EpicsValue::Double(0.0), MASK, 3.0),
        ("F:o1", out, DOWN, 1.0),
    ] {
        let up = Hold::of(&f.ioc, UP);
        // An invalid one: it only starts the look.
        put(&f.ioc, MASK, EpicsValue::Double(-1.0)).await;
        let reads = async || epics_seq_rs::seq_current_state(f.tid) == Some("request");
        assert!(once(reads).await);
        put(&f.ioc, change, to).await;
        assert!(once(through).await, "{change}");
        put(&f.ioc, request, EpicsValue::Double(value)).await;
        // not-a-wait: the events of both reach the program, which waits for the lock
        task::sleep(Duration::from_millis(100)).await;
        up.release();
        assert!(is_in(&f, "waiting").await);
        ends.push(blades(&f.ioc).await);
    }
    assert_eq!(
        ends,
        [
            FIRST_IN, SECOND_IN, BOTH_IN, SECOND_IN, FIRST_IN, BOTH_IN, FIRST_IN
        ]
    );
    seq_stop(f.tid);
}

/// The IOC of the requests falls silent between the event of `request` and
/// its get, on a circuit that stays: the blades go to `then` all the same.
async fn its_ioc_is_silent(request: &'static str, value: f64, then: &str) {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let away = [
        "TransmissionSetpoint",
        "TransmissionStepUp",
        "FilterMaskSetpoint",
    ];
    let there: String = away
        .map(|name| format!("record(ao, \"F:f:{name}\") {{ field(MDEL, \"-1\") }}\n"))
        .concat();
    let there = load(&there).await;
    let server = serve(port, &there).await;
    let f = boot_on(
        guarded_motor::client(),
        &dbs_without(&away),
        2,
        r#"record(stringout, "F:o1") { field(VAL, "in") }"#,
    )
    .await;
    // The program is held in a move while the request comes.
    let wait_time = Hold::of(&f.ioc, "F:f:WaitTime");
    put(&there, "F:f:FilterMaskSetpoint", EpicsValue::Double(2.0)).await;
    assert!(once(async || string_of(&f.ioc, "F:o2").await == "in").await);
    put(&there, request, EpicsValue::Double(value)).await;
    // not-a-wait: its event is on the way
    task::sleep(Duration::from_millis(500)).await;
    let silent = Hold::of(&there, request);
    wait_time.release();
    assert!(once(async || blades(&f.ioc).await == SECOND_IN).await);
    assert!(once(async || blades(&f.ioc).await == then).await);
    silent.release();
    assert!(is_in(&f, "waiting").await);
    // not-a-wait: a request served twice would show
    task::sleep(Duration::from_millis(500)).await;
    assert_eq!(blades(&f.ioc).await, then);
    put(&there, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(once(async || blades(&f.ioc).await == FIRST_IN).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_setpoint_is_served_while_its_ioc_is_silent() {
    its_ioc_is_silent("F:f:TransmissionSetpoint", 1.0, NONE_IN).await;
}

#[epics_base_rs::epics_test]
async fn a_step_is_served_while_its_ioc_is_silent() {
    its_ioc_is_silent("F:f:TransmissionStepUp", 1.0, NONE_IN).await;
}

#[epics_base_rs::epics_test]
async fn a_mask_is_served_while_its_ioc_is_silent() {
    its_ioc_is_silent("F:f:FilterMaskSetpoint", 3.0, BOTH_IN).await;
}

/// A blade put in stays in while its readback cannot be read, and is shown
/// where it was before.
#[epics_base_rs::epics_test]
async fn a_silent_readback_takes_no_blade_back() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    const READBACK: &str = "F:f:Fi2:OutGet";
    let there = load(r#"record(ao, "F:f:Fi2:OutGet") {}"#).await;
    let server = serve(port, &there).await;
    let mut dbs = dbs();
    let blade = "$(P)$(R)Fi$(N):OutGet";
    assert!(dbs[1].contains(blade));
    dbs[1] = dbs[1].replace(blade, "$(P)$(R)$(N):OutGet");
    let first = r#"
        record(calc, "F:f:Fi1:OutGet") { field(INPA, "F:f:1:OutGet CP") field(CALC, "A") }
    "#;
    let f = boot_on(guarded_motor::client(), &dbs, 2, &format!("{SAVED}{first}")).await;
    let silent = Hold::of(&there, READBACK);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    let shown = async || f64_of(&f.ioc, "F:f:FilterMask").await;
    let missed =
        async || string_of(&f.ioc, "F:f:Message").await == "ERROR: Filter 2 does not answer";
    assert!(once(async || missed().await || shown().await == 3.0).await);
    assert_eq!(shown().await, 1.0);
    assert_eq!(string_of(&f.ioc, "F:o2").await, "in");
    silent.release();
    put(&there, READBACK, EpicsValue::Double(1.0)).await;
    assert!(once(async || shown().await == 3.0).await);
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, BOTH_IN);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The blades get the last known time to move in before the others leave.
#[epics_base_rs::epics_test]
async fn a_silent_wait_time_is_the_last_one() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(r#"record(ao, "F:f:WaitTime") { field(VAL, "5") }"#).await;
    let server = serve(port, &there).await;
    let f = boot_on(
        guarded_motor::client(),
        &dbs_without(&["WaitTime"]),
        2,
        SAVED,
    )
    .await;
    let silent = Hold::of(&there, "F:f:WaitTime");
    let since = std::time::Instant::now();
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(2.0)).await;
    assert!(once(async || string_of(&f.ioc, "F:o2").await == "in").await);
    assert!(once(async || string_of(&f.ioc, "F:o1").await == "out").await);
    // Ten seconds for the get, and the five.
    assert!(since.elapsed() > Duration::from_secs(14));
    silent.release();
    assert!(once(async || blades(&f.ioc).await == SECOND_IN).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A request looked at in an outage waits for its end: a blade that is lost
/// too would not hear of it.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_request_looked_at_in_an_outage_waits_for_its_end() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(r#"record(bo, "F:f:TransmissionStepUp") {}"#).await;
    let server = serve(port, &there).await;
    let away = ["TransmissionStepUp", "TransmissionStepDown"];
    let down = r#"record(bo, "F:f:TransmissionStepDown") {}"#;
    let f = boot_on(
        guarded_motor::client(),
        &dbs_without(&away),
        2,
        &format!("{SAVED}{down}"),
    )
    .await;
    assert!(is_in(&f, "waiting").await);
    let down = Hold::of(&f.ioc, "F:f:TransmissionStepDown");
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    let looks = async || epics_seq_rs::seq_current_state(f.tid) == Some("request");
    assert!(once(looks).await);
    // not-a-wait: the program goes on to the get of the held record
    task::sleep(Duration::from_millis(100)).await;
    server.shutdown_background();
    assert!(once(async || misses_a_channel()).await);
    down.release();
    assert!(is_in(&f, "init").await);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    let server = serve(port, &there).await;
    assert!(once(async || blades(&f.ioc).await == BOTH_IN).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// [`a_request_looked_at_in_an_outage_waits_for_its_end`], where the outage
/// ends the request's own get.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn a_request_whose_get_an_outage_ends_waits_for_its_end() {
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::SeqCst};
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    const MASK: &str = "F:f:FilterMaskSetpoint";
    static SILENT: AtomicBool = AtomicBool::new(false);
    static ASKED: AtomicU32 = AtomicU32::new(0);
    let there = load("").await;
    there.add_pv(MASK, EpicsValue::Double(0.0)).await.unwrap();
    let mask = there.find_pv(MASK).unwrap();
    let read = mask.clone();
    mask.set_read_hook(Arc::new(move |_| {
        let read = read.clone();
        Box::pin(async move {
            if SILENT.load(SeqCst) {
                ASKED.fetch_add(1, SeqCst);
                std::future::pending::<()>().await;
            }
            Ok(read.snapshot())
        })
    }));
    let server = serve(port, &there).await;
    let f = boot_without("FilterMaskSetpoint").await;
    let before = blades(&f.ioc).await;
    assert_ne!(before, BOTH_IN);
    SILENT.store(true, SeqCst);
    there.put_pv(MASK, EpicsValue::Double(3.0)).await.unwrap();
    assert!(once(async || ASKED.load(SeqCst) == 1).await);
    server.shutdown_background();
    assert!(is_in(&f, "init").await);
    assert_eq!(blades(&f.ioc).await, before);
    SILENT.store(false, SeqCst);
    let server = serve(port, &there).await;
    assert!(once(async || blades(&f.ioc).await == BOTH_IN).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A request whose table is made anew waits out a channel lost meanwhile.
#[cfg(tokio_backend)]
#[epics_base_rs::epics_test]
async fn an_outage_while_the_table_is_made_anew_loses_no_request() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(r#"record(bo, "F:f:TransmissionStepUp") {}"#).await;
    let server = serve(port, &there).await;
    let f = boot_without("TransmissionStepUp").await;
    assert!(is_in(&f, "waiting").await);
    let reads = async |state| {
        let reads = async || epics_seq_rs::seq_current_state(f.tid) == Some(state);
        assert!(once(reads).await);
        // not-a-wait: the program goes on to the get of the held record
        task::sleep(Duration::from_millis(100)).await;
    };
    let up = Hold::of(&there, "F:f:TransmissionStepUp");
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    reads("request").await;
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:Energy").await == 12.0).await);
    let second = Hold::of(&f.ioc, "F:f:Fi2:OutGet");
    up.release();
    reads("update_filters").await;
    server.shutdown_background();
    // not-a-wait: the program hears of the loss
    task::sleep(Duration::from_millis(500)).await;
    second.release();
    assert!(is_in(&f, "init").await);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    let server = serve(port, &there).await;
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, BOTH_IN);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The channels of blade `i` on the other IOC, where it is `at`.
fn blade_there(i: usize, at: u8) -> String {
    format!(
        r#"
        record(bo, "F:f:Fi{i}:Set") {{ field(VAL, "{at}") field(FLNK, "F:f:Fi{i}:OutGet") }}
        record(calc, "F:f:Fi{i}:OutGet") {{
            field(INPA, "F:f:Fi{i}:Set") field(CALC, "A") field(VAL, "{at}")
        }}
        "#
    )
}

const WAIT_THERE: &str = r#"record(ao, "F:f:WaitTime") { field(VAL, "2") }"#;

fn blades_and_wait_there(at: [u8; 2]) -> String {
    blade_there(1, at[0]) + &blade_there(2, at[1]) + WAIT_THERE
}

async fn blades_there(there: &PvDatabase) -> [f64; 2] {
    [
        f64_of(there, "F:f:Fi1:Set").await,
        f64_of(there, "F:f:Fi2:Set").await,
    ]
}

/// [`boot_on`] two blades of 100 and 200 um whose channels, and those `away`,
/// are on another IOC but for those in `here`.
async fn boot_with_blades_there(away: &[&str], here: &str) -> Fd {
    let mut dbs = dbs_without(away);
    dbs[1] = [":Set", ":OutGet"].iter().fold(dbs[1].clone(), |db, name| {
        let record = format!("$(P)$(R)Fi$(N){name}");
        assert!(db.contains(&record));
        db.replace(&record, &format!("$(P)$(R)Not$(N){name}"))
    });
    let thick = r#"record(ao, "F:f:Fi2:Thickness") { field(VAL, "200") }"#;
    let f = boot_on(guarded_motor::client(), &dbs, 2, &format!("{thick}{here}")).await;
    assert!(is_in(&f, "waiting").await);
    f
}

/// Waits until a move to the blades `want` is over and shown.
async fn ends_at(f: &Fd, there: &PvDatabase, want: [f64; 2], case: &str) {
    let ended = async || {
        blades_there(there).await == want
            && f64_of(&f.ioc, "F:f:FilterMask").await == want[0] + 2.0 * want[1]
            && f64_of(&f.ioc, "F:f:Status").await == 0.0
    };
    let is_so = once(ended).await;
    let (blades, message) = (
        blades_there(there).await,
        string_of(&f.ioc, "F:f:Message").await,
    );
    assert!(is_so, "{case}: {blades:?}, {message}");
    assert!(is_in(f, "waiting").await, "{case}");
    assert_eq!(blades_there(there).await, want, "{case}");
}

fn misses_a_channel() -> bool {
    let stats = epics_seq_rs::seq_gather_stats();
    stats.n_conn < stats.n_chans
}

/// The program goes on in `state` to what is held there.
async fn goes_on_in(f: &Fd, state: &str) {
    assert!(once(async || epics_seq_rs::seq_current_state(f.tid) == Some(state)).await);
    // not-a-wait: from the state's start to its call of the held record
    task::sleep(Duration::from_millis(100)).await;
}

/// From the second blade, `request` asks the first: with that in, the
/// circuit is lost before the second is out. Then come `meanwhile`, and the
/// IOC of the blades, started anew with `restarted`, if any.
async fn a_move_cut_off_ends_at(
    request: &str,
    meanwhile: Option<(&str, f64)>,
    restarted: Option<[u8; 2]>,
    want: [f64; 2],
) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let mut there = load(&blades_and_wait_there([0, 1])).await;
    let mut server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["WaitTime"], "").await;
    let first = f64_of(&f.ioc, "F:f:Fi1:Transmission").await;
    let value = if request == "TransmissionSetpoint" {
        first * 1.0001
    } else {
        1.0
    };
    put(&f.ioc, &format!("F:f:{request}"), EpicsValue::Double(value)).await;
    assert!(once(async || blades_there(&there).await == [1.0, 1.0]).await);
    line.cut();
    assert!(is_in(&f, "init").await);
    assert_eq!(blades_there(&there).await, [1.0, 1.0]);
    if let Some((name, value)) = meanwhile {
        put(&f.ioc, &format!("F:f:{name}"), EpicsValue::Double(value)).await;
    }
    if let Some(at) = restarted {
        server.shutdown_background();
        there = load(&blades_and_wait_there(at)).await;
        server = serve(ports[1], &there).await;
    }
    line.mend();
    ends_at(&f, &there, want, request).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A move is carried out when the blades have got all of it: one that a lost
/// circuit cuts off is made after the outage.
#[epics_base_rs::epics_test]
async fn a_move_cut_off_is_made_after_the_outage() {
    a_move_cut_off_ends_at("FilterMaskSetpoint", None, None, [1.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_move_cut_off_is_made_by_blades_started_anew() {
    a_move_cut_off_ends_at("FilterMaskSetpoint", None, Some([0, 1]), [1.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_newer_setpoint_replaces_a_move_cut_off() {
    let all_out = Some(("TransmissionSetpoint", 1.0));
    a_move_cut_off_ends_at("FilterMaskSetpoint", all_out, None, [0.0, 0.0]).await;
}

/// `request` is asked of the blades `at` after the change `before`. Its move is
/// cut off at the first put, once for each of `outages`: the changes made in
/// it, those of a `Set` at the blade itself.
async fn a_request_cut_off_ends_at(
    at: [u8; 2],
    before: Option<&str>,
    request: (&str, f64),
    outages: &[&[(&str, f64)]],
    want: [f64; 2],
) {
    a_request_cut_at(CA_PROTO_WRITE, at, before, request, outages, want).await;
}

/// A refused request puts nothing: its pass is cut at the first blade read.
async fn a_refused_request_cut_off_ends_at(
    at: [u8; 2],
    request: (&str, f64),
    in_outage: &[(&str, f64)],
    want: [f64; 2],
) {
    a_request_cut_at(CA_PROTO_READ_NOTIFY, at, None, request, &[in_outage], want).await;
}

async fn a_request_cut_at(
    command: u16,
    at: [u8; 2],
    before: Option<&str>,
    (request, value): (&str, f64),
    outages: &[&[(&str, f64)]],
    want: [f64; 2],
) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, at[0]) + &blade_there(2, at[1]))).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["Transmission"], PASSES).await;
    let change = async |name: &str, to| {
        let ioc = if name.ends_with(":Set") {
            &there
        } else {
            &f.ioc
        };
        put(ioc, &format!("F:f:{name}"), EpicsValue::Double(to)).await;
    };
    if let Some(before) = before {
        fixes_the_second_blade(&f, before).await;
    }
    let first = f64_of(&f.ioc, "F:f:Fi1:Transmission").await;
    let relative = request == "TransmissionSetpoint";
    line.cut_at(command, 1);
    change(request, if relative { value * first } else { value }).await;
    for (nth, changes) in outages.iter().enumerate() {
        if nth > 0 {
            let before = f64_of(&f.ioc, "F:tables").await;
            line.mend();
            line.cut_at(command, 1);
            assert!(once(async || f64_of(&f.ioc, "F:tables").await > before).await);
        }
        assert!(is_in(&f, "init").await);
        for &(name, to) in *changes {
            change(name, to).await;
        }
    }
    line.mend();
    is_made_with(&f, &there, want).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

/// [`ends_at`] for a blade that the program need not show.
async fn is_made_with(f: &Fd, there: &PvDatabase, want: [f64; 2]) {
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    let made = once(async || message().await == "OK" && blades_there(there).await == want).await;
    let blades = blades_there(there).await;
    assert!(made, "{blades:?}, {}", message().await);
    assert!(is_in(f, "waiting").await);
    assert_eq!(blades_there(there).await, want);
}

/// The table has a pattern that lets more through than the present one.
async fn steps_up(f: &Fd) -> bool {
    let up = f64_of(&f.ioc, "F:f:TransmissionUp").await;
    up != f64_of(&f.ioc, "F:f:Transmission").await
}

/// With the second blade out of the table by the change `by`, and the first
/// out, no step up is left.
async fn fixes_the_second_blade(f: &Fd, by: &str) {
    assert!(steps_up(f).await);
    let to = if by.ends_with("Lock") { 1.0 } else { 0.0 };
    put(&f.ioc, &format!("F:f:{by}"), EpicsValue::Double(to)).await;
    assert!(once(async || !steps_up(f).await).await);
    assert!(is_in(f, "waiting").await);
}

const DISABLED: Option<&str> = Some("Fi2:Enable");
const ENABLED: &[(&str, f64)] = &[("Fi2:Enable", 1.0)];

/// A move is for the blades that were enabled and unlocked as it was chosen,
/// also when it is made again.
#[epics_base_rs::epics_test]
async fn a_blade_enabled_in_the_outage_is_no_part_of_a_mask_cut_off() {
    let mask = ("FilterMaskSetpoint", 1.0);
    a_request_cut_off_ends_at([0, 1], DISABLED, mask, &[ENABLED], [1.0, 1.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_in_the_outage_is_no_part_of_a_transmission_cut_off() {
    let first_in = ("TransmissionSetpoint", 1.0001);
    a_request_cut_off_ends_at([0, 1], DISABLED, first_in, &[ENABLED], [1.0, 1.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_in_the_outage_is_no_part_of_a_step_cut_off() {
    let down = ("TransmissionStepDown", 1.0);
    a_request_cut_off_ends_at([0, 1], DISABLED, down, &[ENABLED], [1.0, 1.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_and_moved_in_the_outage_stays_there() {
    let mask = ("FilterMaskSetpoint", 1.0);
    let moved: &[_] = &[("Fi2:Lock", 0.0), ("Fi2:Set", 0.0)];
    a_request_cut_off_ends_at([0, 1], Some("Fi2:Lock"), mask, &[moved], [1.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_a_step_passed_over_as_locked_stays_where_it_was_moved() {
    let down = ("TransmissionStepDown", 1.0);
    let moved: &[_] = &[("Fi2:Lock", 0.0), ("Fi2:Set", 0.0)];
    a_request_cut_off_ends_at([0, 1], Some("Fi2:Lock"), down, &[moved], [1.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_in_the_outage_stays() {
    let mask = ("FilterMaskSetpoint", 1.0);
    let locked: &[_] = &[("Fi2:Lock", 1.0)];
    a_request_cut_off_ends_at([0, 1], None, mask, &[locked], [1.0, 1.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_in_the_outage_stays() {
    let mask = ("FilterMaskSetpoint", 1.0);
    let disabled: &[_] = &[("Fi2:Enable", 0.0)];
    a_request_cut_off_ends_at([0, 1], None, mask, &[disabled], [1.0, 1.0]).await;
}

/// The try made without the blade does not change what the move wants of it.
#[epics_base_rs::epics_test]
async fn a_blade_disabled_for_one_outage_only_goes_where_it_was_to() {
    let mask = ("FilterMaskSetpoint", 2.0);
    let outages: &[&[_]] = &[&[("Fi2:Enable", 0.0)], ENABLED];
    a_request_cut_off_ends_at([1, 0], None, mask, outages, [0.0, 1.0]).await;
}

/// The blades were chosen by the transmissions of then.
#[epics_base_rs::epics_test]
async fn new_transmissions_in_the_outage_choose_no_other_blades() {
    let first_in = ("TransmissionSetpoint", 1.0001);
    let changes: &[_] = &[("Fi1:Thickness", 20.0), ("Fi2:Material", 6.0)];
    a_request_cut_off_ends_at([0, 1], None, first_in, &[changes], [1.0, 0.0]).await;
}

/// A refused request moves nothing, so there is nothing to make again.
#[epics_base_rs::epics_test]
async fn an_invalid_mask_cut_off_puts_no_blade_back() {
    let moved: &[_] = &[("Fi2:Set", 0.0)];
    a_refused_request_cut_off_ends_at([0, 1], ("FilterMaskSetpoint", 16.0), moved, [0.0; 2]).await;
}

#[epics_base_rs::epics_test]
async fn a_step_up_too_many_cut_off_puts_no_blade_back() {
    let moved: &[_] = &[("Fi1:Set", 1.0)];
    a_refused_request_cut_off_ends_at([0, 0], ("TransmissionStepUp", 1.0), moved, [1.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn a_step_down_too_many_cut_off_puts_no_blade_back() {
    let moved: &[_] = &[("Fi1:Set", 0.0)];
    a_refused_request_cut_off_ends_at([1, 1], ("TransmissionStepDown", 1.0), moved, [0.0, 1.0])
        .await;
}

/// C defect fixed: C put the last pattern with the transmission of now, so of
/// two equal blades the second went in for the first.
#[epics_base_rs::epics_test]
async fn an_invalid_mask_leaves_the_first_of_two_equal_blades_in() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    put(&f.ioc, "F:o1", EpicsValue::String("in".into())).await;
    assert!(once(async || blades(&f.ioc).await == FIRST_IN).await);
    assert!(is_in(&f, "waiting").await);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(4.0)).await;
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    assert!(once(async || message().await == "ERROR! Invalid mask.").await);
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
    seq_stop(f.tid);
}

/// It needs no table, which 17 unlocked blades do not get.
#[epics_base_rs::epics_test]
async fn a_move_cut_off_is_made_with_17_blades_unlocked() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(WAIT_THERE).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let dbs = dbs_without(&["WaitTime"]);
    let f = boot_on(guarded_motor::client(), &dbs, 17, "").await;
    put(&f.ioc, "F:o2", EpicsValue::String("in".into())).await;
    put(&f.ioc, "F:f:Fi17:Enable", EpicsValue::Double(0.0)).await;
    let second_in = async || f64_of(&f.ioc, "F:f:FilterMask").await == 2.0;
    assert!(once(async || second_in().await && steps_up(&f).await).await);
    assert!(is_in(&f, "waiting").await);
    line.cut_at(CA_PROTO_READ_NOTIFY, 1);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(is_in(&f, "init").await);
    assert_eq!(blades_there(&f.ioc).await, [1.0, 1.0]);
    put(&f.ioc, "F:f:Fi17:Enable", EpicsValue::Double(1.0)).await;
    line.mend();
    assert!(once(async || blades_there(&f.ioc).await == [1.0, 0.0]).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The step counts from where the move was to end.
#[epics_base_rs::epics_test]
async fn a_step_behind_a_move_cut_off_is_a_step_more() {
    let again = Some(("TransmissionStepUp", 1.0));
    a_move_cut_off_ends_at("TransmissionStepUp", again, None, [0.0, 0.0]).await;
}

#[epics_base_rs::epics_test]
async fn an_invalid_mask_leaves_a_move_cut_off_as_it_is() {
    let invalid = Some(("FilterMaskSetpoint", 16.0));
    a_move_cut_off_ends_at("TransmissionSetpoint", invalid, None, [1.0, 0.0]).await;
}

/// The circuit is lost with the first put of a move, or with the get behind
/// it, or between two blades that go in together.
#[epics_base_rs::epics_test]
async fn a_move_whose_puts_are_lost_is_made_after_the_outage() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&blades_and_wait_there([0, 0])).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["WaitTime"], "").await;
    for (case, command, nth, mask) in [
        ("the first put", CA_PROTO_WRITE, 1, 3.0),
        ("the second put", CA_PROTO_WRITE, 2, 0.0),
        ("the second put, in", CA_PROTO_WRITE, 2, 3.0),
        ("the get", CA_PROTO_READ_NOTIFY, 1, 1.0),
    ] {
        line.cut_at(command, nth);
        put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(mask)).await;
        assert!(is_in(&f, "init").await, "{case}");
        line.mend();
        let want = [mask % 2.0, (mask / 2.0).floor()];
        ends_at(&f, &there, want, case).await;
    }
    server.shutdown_background();
    seq_stop(f.tid);
}

/// Nothing behind the last put of a move tells of its loss but the reading of
/// the blades, when the wait time is another IOC's.
#[epics_base_rs::epics_test]
async fn a_move_whose_last_put_is_lost_is_made_after_the_outage() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, 0) + &blade_there(2, 0))).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&[], "").await;
    line.cut_at(CA_PROTO_WRITE, 2);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    assert!(is_in(&f, "init").await);
    assert_eq!(
        string_of(&f.ioc, "F:f:Message").await,
        "ERROR: Filter 1 does not answer"
    );
    line.mend();
    ends_at(&f, &there, [1.0, 1.0], "after the outage").await;
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A move from the blades `from` to `mask` whose `nth` put is lost, with the
/// blades back before its wait time, of their own IOC or not, is over.
async fn a_put_lost_in_a_short_outage(from: [u8; 2], mask: u8, nth: usize) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, from[0]) + &blade_there(2, from[1]))).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&[], "").await;
    put(&f.ioc, "F:f:WaitTime", EpicsValue::Double(1.5)).await;
    line.cut_at(CA_PROTO_WRITE, nth);
    put(
        &f.ioc,
        "F:f:FilterMaskSetpoint",
        EpicsValue::Double(mask.into()),
    )
    .await;
    assert!(once(async || line.is_cut()).await);
    line.mend();
    let want = [mask & 1, mask >> 1].map(f64::from);
    ends_at(&f, &there, want, "after the outage").await;
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn the_first_blade_in_is_put_again_after_a_short_outage() {
    a_put_lost_in_a_short_outage([0, 0], 3, 1).await;
}

#[epics_base_rs::epics_test]
async fn the_last_blade_in_is_put_again_after_a_short_outage() {
    a_put_lost_in_a_short_outage([0, 0], 3, 2).await;
}

#[epics_base_rs::epics_test]
async fn the_first_blade_out_is_put_again_after_a_short_outage() {
    a_put_lost_in_a_short_outage([1, 1], 0, 1).await;
}

#[epics_base_rs::epics_test]
async fn the_last_blade_out_is_put_again_after_a_short_outage() {
    a_put_lost_in_a_short_outage([1, 1], 0, 2).await;
}

/// The wait time answers here, and the blade that does not go in is back
/// before it is over.
#[epics_base_rs::epics_test]
async fn a_blade_stays_in_while_the_one_that_replaces_it_is_lost_for_a_moment() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&blade_there(1, 0)).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&[], &blade_there(2, 1)).await;
    put(&f.ioc, "F:f:WaitTime", EpicsValue::Double(1.5)).await;
    line.cut_at(CA_PROTO_WRITE, 1);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(once(async || line.is_cut()).await);
    line.mend();
    assert!(once(async || f64_of(&f.ioc, "F:f:Fi2:Set").await == 0.0).await);
    assert_eq!(f64_of(&there, "F:f:Fi1:Set").await, 1.0);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// No blade leaves the beam before the one that replaces it has answered.
#[epics_base_rs::epics_test]
async fn a_blade_stays_in_while_the_one_that_replaces_it_is_lost() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, 0) + WAIT_THERE)).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["WaitTime"], &blade_there(2, 1)).await;
    let second = async || f64_of(&f.ioc, "F:f:Fi2:Set").await;
    line.cut_at(CA_PROTO_WRITE, 1);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(is_in(&f, "init").await);
    assert_eq!(second().await, 1.0);
    line.mend();
    assert!(once(async || second().await == 0.0).await);
    assert_eq!(f64_of(&there, "F:f:Fi1:Set").await, 1.0);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// Blade 1 with a sensor that does not follow; `F:puts` counts its puts.
const STUCK: &str = r#"
    record(bo, "F:f:Fi1:Set") { field(FLNK, "F:puts") }
    record(calc, "F:puts") { field(CALC, "VAL+1") }
    record(calc, "F:f:Fi1:OutGet") {}
"#;

/// `F:tables` counts the tables made; processed, `F:passes` keeps how many.
const PASSES: &str = r#"
    record(ao, "F:f:Transmission") { field(FLNK, "F:tables") }
    record(calc, "F:tables") { field(CALC, "VAL+1") }
    record(calc, "F:passes") { field(INPA, "F:tables") field(CALC, "A") }
"#;

const CUT_OFF: &str = "ERROR: Move cut off, to be made again";

/// A move whose wait time does not come is made again, and Message keeps
/// saying why. A newer setpoint still takes its place, in an IOC that stays
/// connected too; an invalid mask and a new energy do not hold it.
async fn replaces_a_move_without_its_wait_time(newer: &str, all_out: f64) {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(WAIT_THERE).await;
    let server = serve(port, &there).await;
    let mask = r#"
        record(ao, "F:f:FilterMaskSetpoint") {}
        record(calc, "F:puts") { field(FLNK, "F:passes") }
    "#;
    let here = STUCK.to_owned() + PASSES + &blade_there(2, 0) + mask;
    let away = ["WaitTime", "FilterMaskSetpoint", "Transmission"];
    let f = boot_with_blades_there(&away, &here).await;
    let silent = Hold::of(&there, "F:f:WaitTime");
    let ask = async |pv, to| put(&f.ioc, &format!("F:f:{pv}"), EpicsValue::Double(to)).await;
    ask("FilterMaskSetpoint", 1.0).await;
    let puts = async |n| once(async || f64_of(&f.ioc, "F:puts").await >= n).await;
    assert!(puts(1.0).await);
    let before = f64_of(&f.ioc, "F:tables").await;
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    ask("FilterMaskSetpoint", 16.0).await;
    // In, put back to where it is, and in again: the second try.
    assert!(puts(3.0).await);
    assert_eq!(f64_of(&f.ioc, "F:passes").await, before + 1.0);
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    assert_eq!(message().await, CUT_OFF);
    ask(newer, all_out).await;
    // The pass after it makes "OK" of "OK - No change".
    assert!(once(async || message().await.starts_with("OK")).await);
    assert_eq!(f64_of(&f.ioc, "F:f:Fi1:Set").await, 0.0);
    silent.release();
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_newer_mask_replaces_a_move_without_its_wait_time() {
    replaces_a_move_without_its_wait_time("FilterMaskSetpoint", 0.0).await;
}

#[epics_base_rs::epics_test]
async fn a_newer_transmission_replaces_a_move_without_its_wait_time() {
    replaces_a_move_without_its_wait_time("TransmissionSetpoint", 1.0).await;
}

/// Both blades are out as the first is asked in, and the second, no part of
/// that move by the change `by`, is moved by hand between its halves.
async fn a_blade_moved_by_hand_between_the_halves_stays(
    by: (&str, f64),
    in_outage: Option<(&str, f64)>,
) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, 0) + &blade_there(2, 0))).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["Transmission"], PASSES).await;
    let ask = async |(pv, to)| put(&f.ioc, &format!("F:f:{pv}"), EpicsValue::Double(to)).await;
    let before = f64_of(&f.ioc, "F:tables").await;
    ask(by).await;
    assert!(once(async || f64_of(&f.ioc, "F:tables").await > before).await);
    assert!(is_in(&f, "waiting").await);
    let first_in = ("FilterMaskSetpoint", 1.0);
    let hold = || Hold::of(&f.ioc, "F:f:WaitTime");
    let wait = if let Some(change) = in_outage {
        line.cut_at(CA_PROTO_WRITE, 1);
        ask(first_in).await;
        assert!(is_in(&f, "init").await);
        ask(change).await;
        let wait = hold();
        line.mend();
        wait
    } else {
        let wait = hold();
        ask(first_in).await;
        wait
    };
    assert!(once(async || blades_there(&there).await == [1.0, 0.0]).await);
    put(&there, "F:f:Fi2:Set", EpicsValue::Double(1.0)).await;
    wait.release();
    is_made_with(&f, &there, [1.0, 1.0]).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_locked_blade_moved_by_hand_during_a_move_stays() {
    a_blade_moved_by_hand_between_the_halves_stays(("Fi2:Lock", 1.0), None).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_in_the_outage_and_moved_by_hand_during_the_move_stays() {
    let [off, on] = [0.0, 1.0].map(|to| ("Fi2:Enable", to));
    a_blade_moved_by_hand_between_the_halves_stays(off, Some(on)).await;
}

/// The same with the locked blade in, and moved before the first half.
#[epics_base_rs::epics_test]
async fn a_locked_blade_moved_by_hand_before_a_move_stays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let blades = blade_there(1, 0) + &blade_there(2, 1);
    let f = boot_with_blades_there(&[], &blades).await;
    fixes_the_second_blade(&f, "Fi2:Lock").await;
    let ask = async |pv, to| put(&f.ioc, &format!("F:f:{pv}"), EpicsValue::Double(to)).await;
    let message = Hold::of(&f.ioc, "F:f:Message");
    ask("FilterMaskSetpoint", 1.0).await;
    goes_on_in(&f, "action").await;
    ask("Fi2:Set", 0.0).await;
    message.release();
    is_made_with(&f, &f.ioc, [1.0, 0.0]).await;
    seq_stop(f.tid);
}

/// A move cut off between its halves leaves both blades in, and is shown so
/// for the whole outage.
#[epics_base_rs::epics_test]
async fn a_move_without_its_wait_time_is_shown_as_it_stands() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let message = r#"record(stringout, "F:f:Message") {}"#;
    let there = load(&(WAIT_THERE.to_owned() + message)).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let here = blade_there(1, 0) + &blade_there(2, 1);
    let f = boot_with_blades_there(&["WaitTime", "Message"], &here).await;
    line.cut_at(CA_PROTO_READ_NOTIFY, 1);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(is_in(&f, "init").await);
    assert_eq!(f64_of(&f.ioc, "F:f:FilterMask").await, 3.0);
    line.mend();
    assert!(once(async || string_of(&there, "F:f:Message").await == CUT_OFF).await);
    assert!(once(async || f64_of(&f.ioc, "F:f:Fi2:Set").await == 0.0).await);
    assert!(once(async || string_of(&there, "F:f:Message").await == "OK").await);
    assert_eq!(blades_there(&f.ioc).await, [1.0, 0.0]);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// Where a blade is comes from the blade: while its IOC is silent, a move it
/// has not carried out is not shown as done.
#[epics_base_rs::epics_test]
async fn a_move_to_a_silent_ioc_is_not_shown_as_done() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, 0) + &blade_there(2, 0))).await;
    let server = serve(port, &there).await;
    let f = boot_with_blades_there(&[], "").await;
    let silent = Hold::of(&there, "F:f:Fi1:Set");
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    let mask = async || f64_of(&f.ioc, "F:f:FilterMask").await;
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    const SILENT: &str = "ERROR: Filter 1 does not answer";
    assert!(once(async || message().await == SILENT || mask().await == 1.0).await);
    assert_eq!((message().await.as_str(), mask().await), (SILENT, 0.0));
    assert_eq!(f64_of(&f.ioc, "F:f:Transmission").await, 1.0);
    assert_eq!(f64_of(&f.ioc, "F:f:Status").await, 1.0);
    silent.release();
    ends_at(&f, &there, [1.0, 0.0], "answers again").await;
    assert_eq!(message().await, "OK");
    server.shutdown_background();
    seq_stop(f.tid);
}

/// Message names a silent blade until it answers, not until the move is made.
#[epics_base_rs::epics_test]
async fn a_blade_that_answers_again_is_named_no_more() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(&blade_there(2, 0)).await;
    let server = serve(port, &there).await;
    let f = boot_with_blades_there(&[], &(STUCK.to_owned() + WAIT_THERE)).await;
    let silent = Hold::of(&there, "F:f:Fi2:Set");
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    let says = async |what| once(async || string_of(&f.ioc, "F:f:Message").await == what).await;
    assert!(says("ERROR: Filter 2 does not answer").await);
    silent.release();
    assert!(says(CUT_OFF).await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A move cut off goes out with the first table after it, a new energy or not:
/// else an energy that goes on changing holds the move.
#[epics_base_rs::epics_test]
async fn a_move_cut_off_waits_for_one_table_when_the_energy_changed_too() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let there = load(WAIT_THERE).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let out = r#"
        record(bo, "F:f:Fi2:Set") { field(VAL, "1") field(FLNK, "F:passes") }
        record(calc, "F:f:Fi2:OutGet") { field(INPA, "F:f:Fi2:Set CP") field(CALC, "A") field(VAL, "1") }
    "#;
    let here = blade_there(1, 0) + PASSES + out;
    let f = boot_with_blades_there(&["WaitTime", "Transmission"], &here).await;
    line.cut_at(CA_PROTO_READ_NOTIFY, 1);
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(1.0)).await;
    assert!(is_in(&f, "init").await);
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:Energy").await == 12.0).await);
    let before = f64_of(&f.ioc, "F:tables").await;
    line.mend();
    assert!(once(async || f64_of(&f.ioc, "F:f:Fi2:Set").await == 0.0).await);
    assert_eq!(f64_of(&f.ioc, "F:passes").await, before + 1.0);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A new energy brings one event only: the pass a silent blade ended is made
/// when it answers.
#[epics_base_rs::epics_test]
async fn an_energy_changed_while_a_blade_is_silent_is_shown_when_it_answers() {
    let Some(port) = guarded_motor::rerun() else {
        return;
    };
    let there = load(&(blade_there(1, 1) + &blade_there(2, 0))).await;
    let server = serve(port, &there).await;
    let f = boot_with_blades_there(&[], "").await;
    let transmission = async || f64_of(&f.ioc, "F:f:Transmission").await;
    let before = transmission().await;
    let silent = Hold::of(&there, "F:f:Fi1:Set");
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    let given_up = async || message().await == "ERROR: Filter 1 does not answer";
    assert!(once(given_up).await);
    assert_eq!(transmission().await, before);
    silent.release();
    assert!(once(async || transmission().await > before).await);
    assert!(once(async || message().await == "OK").await);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A request that waits for a new table stays when that pass cannot read a
/// blade.
#[epics_base_rs::epics_test]
async fn a_request_whose_table_misses_a_blade_is_served_after_the_outage() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let up = r#"record(bo, "F:f:TransmissionStepUp") {}"#;
    let there = load(&(blade_there(1, 0) + &blade_there(2, 0) + up)).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["TransmissionStepUp"], "").await;
    let up = Hold::of(&there, "F:f:TransmissionStepUp");
    put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(3.0)).await;
    goes_on_in(&f, "request").await;
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:Energy").await == 12.0).await);
    // The second look at the button, then the four gets of the blades.
    line.silent_at(CA_PROTO_READ_NOTIFY, 5);
    up.release();
    let passed = async || {
        string_of(&f.ioc, "F:f:Message").await == "ERROR: Filter 2 does not answer"
            || f64_of(&f.ioc, "F:f:FilterMask").await == 3.0
    };
    assert!(once(passed).await);
    line.cut();
    assert!(is_in(&f, "init").await);
    line.mend();
    ends_at(&f, &there, [1.0, 1.0], "after the outage").await;
    server.shutdown_background();
    seq_stop(f.tid);
}

/// The first blade is out and the second in, on another IOC, as a mask is taken
/// that waits for the table of a new energy.
struct MaskTaken {
    f: Fd,
    there: Arc<PvDatabase>,
    server: Serving,
    line: Line,
    up: Hold,
}

impl MaskTaken {
    async fn of(ports: [u16; 2], before: Option<&str>, mask: f64) -> Self {
        let up = r#"record(bo, "F:f:TransmissionStepUp") {}"#;
        let there = load(&(blade_there(1, 0) + &blade_there(2, 1) + up)).await;
        let server = serve(ports[1], &there).await;
        let line = Line::lay(ports);
        let away = ["TransmissionStepUp", "Transmission"];
        let f = boot_with_blades_there(&away, PASSES).await;
        if let Some(before) = before {
            fixes_the_second_blade(&f, before).await;
        }
        let up = Hold::of(&there, "F:f:TransmissionStepUp");
        put(&f.ioc, "F:f:FilterMaskSetpoint", EpicsValue::Double(mask)).await;
        goes_on_in(&f, "request").await;
        put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
        assert!(once(async || f64_of(&f.ioc, "F:f:Energy").await == 12.0).await);
        Self {
            f,
            there,
            server,
            line,
            up,
        }
    }
}

async fn enable_the_second(f: &Fd) {
    put(&f.ioc, "F:f:Fi2:Enable", EpicsValue::Double(1.0)).await;
}

/// The pass that makes the table of `mask`, which has the first blade in, is
/// lost, and the put of each move but the last; in each outage a record of
/// the second is put. A mask is for the blades free as it is taken.
async fn a_mask_waiting_for_a_table_leaves_the_second_in(
    before: Option<&str>,
    mask: f64,
    in_outages: &[(&str, f64)],
) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let MaskTaken {
        f,
        there,
        server,
        line,
        up,
    } = MaskTaken::of(ports, before, mask).await;
    // The second look at the button, then the four gets of the blades.
    line.cut_at(CA_PROTO_READ_NOTIFY, 5);
    up.release();
    for (nth, &(record, to)) in in_outages.iter().enumerate() {
        if nth > 0 {
            let before = f64_of(&f.ioc, "F:tables").await;
            line.mend();
            line.cut_at(CA_PROTO_WRITE, 1);
            assert!(once(async || f64_of(&f.ioc, "F:tables").await > before).await);
        }
        assert!(is_in(&f, "init").await);
        put(&f.ioc, &format!("F:f:{record}"), EpicsValue::Double(to)).await;
    }
    line.mend();
    is_made_with(&f, &there, [1.0, 1.0]).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_while_a_mask_waits_for_its_table_stays() {
    a_mask_waiting_for_a_table_leaves_the_second_in(DISABLED, 1.0, ENABLED).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_while_a_mask_waits_for_its_table_stays() {
    let unlocked = [("Fi2:Lock", 0.0)];
    a_mask_waiting_for_a_table_leaves_the_second_in(Some("Fi2:Lock"), 1.0, &unlocked).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_while_a_mask_waits_for_its_table_stays() {
    a_mask_waiting_for_a_table_leaves_the_second_in(None, 1.0, &[("Fi2:Enable", 0.0)]).await;
}

#[epics_base_rs::epics_test]
async fn a_mask_moves_the_others_when_a_blade_is_disabled_before_its_table() {
    a_mask_waiting_for_a_table_leaves_the_second_in(None, 3.0, &[("Fi2:Enable", 0.0)]).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_of_a_mask_disabled_before_its_table_and_enabled_again_stays_in() {
    let outages = [0.0, 1.0].map(|to| ("Fi2:Enable", to));
    a_mask_waiting_for_a_table_leaves_the_second_in(None, 3.0, &outages).await;
}

/// An invalid mask is still refused after the outage.
#[epics_base_rs::epics_test]
async fn an_invalid_mask_cut_off_before_its_table_moves_no_blade() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let MaskTaken {
        f,
        there,
        server,
        line,
        up,
    } = MaskTaken::of(ports, None, 16.0).await;
    line.cut_at(CA_PROTO_READ_NOTIFY, 5);
    up.release();
    assert!(is_in(&f, "init").await);
    line.mend();
    let message = async || string_of(&f.ioc, "F:f:Message").await;
    assert!(once(async || message().await == "ERROR! Invalid mask.").await);
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades_there(&there).await, [0.0, 1.0]);
    server.shutdown_background();
    seq_stop(f.tid);
}

/// A mask whose pass read all blades and lost the line before the move is for
/// the blades of that table, not for one enabled `behind` it or in the outage.
async fn a_blade_enabled_behind_the_table_of_a_mask_stays(behind: bool) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let MaskTaken {
        f,
        there,
        server,
        line,
        up,
    } = MaskTaken::of(ports, DISABLED, 1.0).await;
    let table = Hold::of(&f.ioc, "F:f:Transmission");
    up.release();
    goes_on_in(&f, "update_table").await;
    if behind {
        enable_the_second(&f).await;
        // not-a-wait: the event reaches the program, which waits for the lock
        task::sleep(Duration::from_millis(100)).await;
    }
    line.cut();
    assert!(once(async || misses_a_channel()).await);
    table.release();
    assert!(is_in(&f, "init").await);
    if !behind {
        enable_the_second(&f).await;
    }
    line.mend();
    is_made_with(&f, &there, [1.0, 1.0]).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_while_the_table_of_a_mask_is_made_stays() {
    a_blade_enabled_behind_the_table_of_a_mask_stays(true).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_after_an_outage_during_the_table_of_a_mask_stays() {
    a_blade_enabled_behind_the_table_of_a_mask_stays(false).await;
}

/// The program reads a mask before the event of a change of the second blade,
/// which comes while the blades are read. The mask is for the blades of its
/// table, or, when its pass is `lost_in` that reading, for those free as it was
/// put. A change that fixed the blade is taken back in the outage.
async fn a_mask_and_a_change(change: (&str, f64), put_ahead: bool, lost_in: Option<&str>) {
    let stamp = put_ahead.then_some("F:f:Fi1:Enable.TIME");
    a_mask_and_a_change_at(change, stamp, lost_in).await;
}

/// The change has the time `stamp`, that of its put when `None`.
async fn a_mask_and_a_change_at(change: (&str, f64), stamp: Option<&str>, lost_in: Option<&str>) {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let (by, to) = change;
    let frees = by.ends_with("Enable") == (to == 1.0);
    let MaskTaken {
        f,
        there,
        server,
        line,
        up,
    } = MaskTaken::of(ports, frees.then_some(by), 1.0).await;
    let record = format!("F:f:{by}");
    if let Some(stamp) = stamp {
        let stamp = EpicsValue::String(stamp.into());
        put(&f.ioc, &format!("{record}.TSEL"), stamp).await;
    }
    let blade = Hold::of(&there, "F:f:Fi1:OutGet");
    let table = Hold::of(&f.ioc, "F:f:Fi1:Transmission");
    up.release();
    goes_on_in(&f, "update_filters").await;
    put(&f.ioc, &record, EpicsValue::Double(to)).await;
    // not-a-wait: the event reaches the program, which waits for the lock
    task::sleep(Duration::from_millis(100)).await;
    let misses_a_blade = async || {
        line.cut();
        assert!(once(async || misses_a_channel()).await);
    };
    if lost_in == Some("update_filters") {
        misses_a_blade().await;
    }
    blade.release();
    if lost_in == Some("update_table") {
        goes_on_in(&f, "update_table").await;
        misses_a_blade().await;
    }
    table.release();
    if lost_in.is_some() {
        assert!(is_in(&f, "init").await);
        if !frees {
            put(&f.ioc, &record, EpicsValue::Double(1.0 - to)).await;
        }
        line.mend();
    }
    let counts = stamp.is_some() || lost_in != Some("update_filters");
    is_made_with(&f, &there, [1.0, if frees == counts { 0.0 } else { 1.0 }]).await;
    server.shutdown_background();
    seq_stop(f.tid);
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_ahead_of_a_mask_moves() {
    a_mask_and_a_change(("Fi2:Enable", 1.0), true, None).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_ahead_of_a_mask_moves() {
    a_mask_and_a_change(("Fi2:Lock", 0.0), true, None).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_ahead_of_a_mask_stays() {
    a_mask_and_a_change(("Fi2:Enable", 0.0), true, None).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_ahead_of_a_mask_stays() {
    a_mask_and_a_change(("Fi2:Lock", 1.0), true, None).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_ahead_of_a_mask_whose_blades_are_lost_moves() {
    a_mask_and_a_change(("Fi2:Enable", 1.0), true, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_ahead_of_a_mask_whose_blades_are_lost_moves() {
    a_mask_and_a_change(("Fi2:Lock", 0.0), true, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_ahead_of_a_mask_whose_blades_are_lost_stays() {
    a_mask_and_a_change(("Fi2:Enable", 0.0), true, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_ahead_of_a_mask_whose_blades_are_lost_stays() {
    a_mask_and_a_change(("Fi2:Lock", 1.0), true, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_at_the_time_of_a_mask_whose_blades_are_lost_moves() {
    let mask = Some("F:f:FilterMaskSetpoint.TIME");
    a_mask_and_a_change_at(("Fi2:Enable", 1.0), mask, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_at_the_time_of_a_mask_whose_blades_are_lost_moves() {
    let mask = Some("F:f:FilterMaskSetpoint.TIME");
    a_mask_and_a_change_at(("Fi2:Lock", 0.0), mask, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_at_the_time_of_a_mask_whose_blades_are_lost_stays() {
    let mask = Some("F:f:FilterMaskSetpoint.TIME");
    a_mask_and_a_change_at(("Fi2:Enable", 0.0), mask, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_at_the_time_of_a_mask_whose_blades_are_lost_stays() {
    let mask = Some("F:f:FilterMaskSetpoint.TIME");
    a_mask_and_a_change_at(("Fi2:Lock", 1.0), mask, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_behind_a_mask_whose_blades_are_lost_stays() {
    a_mask_and_a_change(("Fi2:Enable", 1.0), false, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_behind_a_mask_whose_blades_are_lost_stays() {
    a_mask_and_a_change(("Fi2:Lock", 0.0), false, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_behind_a_mask_whose_blades_are_lost_moves() {
    a_mask_and_a_change(("Fi2:Enable", 0.0), false, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_behind_a_mask_whose_blades_are_lost_moves() {
    a_mask_and_a_change(("Fi2:Lock", 1.0), false, Some("update_filters")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_enabled_ahead_of_a_mask_whose_table_is_lost_moves() {
    a_mask_and_a_change(("Fi2:Enable", 1.0), true, Some("update_table")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_unlocked_ahead_of_a_mask_whose_table_is_lost_moves() {
    a_mask_and_a_change(("Fi2:Lock", 0.0), true, Some("update_table")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_disabled_ahead_of_a_mask_whose_table_is_lost_stays() {
    a_mask_and_a_change(("Fi2:Enable", 0.0), true, Some("update_table")).await;
}

#[epics_base_rs::epics_test]
async fn a_blade_locked_ahead_of_a_mask_whose_table_is_lost_stays() {
    a_mask_and_a_change(("Fi2:Lock", 1.0), true, Some("update_table")).await;
}

/// The same with a setpoint whose IOC starts anew: its record shows another
/// value then, but nobody put that one.
#[epics_base_rs::epics_test]
async fn a_setpoint_waiting_for_a_table_outlives_its_ioc() {
    let Some(ports) = cut_line::rerun() else {
        return;
    };
    let requests = r#"record(bo, "F:f:TransmissionStepUp") {}
        record(ao, "F:f:TransmissionSetpoint") { field(PREC, "3") }"#;
    let all = blade_there(1, 1) + &blade_there(2, 1) + requests;
    let mut there = load(&all).await;
    let server = serve(ports[1], &there).await;
    let line = Line::lay(ports);
    let f = boot_with_blades_there(&["TransmissionStepUp", "TransmissionSetpoint"], "").await;
    let up = Hold::of(&there, "F:f:TransmissionStepUp");
    put(&there, "F:f:TransmissionSetpoint", EpicsValue::Double(1.0)).await;
    goes_on_in(&f, "request").await;
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:Energy").await == 12.0).await);
    // The second look at the button, then the four gets of the blades.
    line.cut_at(CA_PROTO_READ_NOTIFY, 5);
    up.release();
    assert!(is_in(&f, "init").await);
    server.shutdown_background();
    there = load(&all).await;
    let server = serve(ports[1], &there).await;
    line.mend();
    ends_at(&f, &there, [0.0, 0.0], "after the outage").await;
    server.shutdown_background();
    seq_stop(f.tid);
}

/// C defect fixed: C dropped the event of a blade that moved while the blades
/// behind it were still read, and showed it where it was before.
#[epics_base_rs::epics_test]
async fn a_blade_moved_while_the_others_are_read_is_taken_over() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let f = boot(2).await;
    assert!(is_in(&f, "waiting").await);
    let second = Hold::of(&f.ioc, "F:f:Fi2:OutGet");
    // It makes one pass; a blade's record makes a second by its Busy.
    put(&f.ioc, "F:kev", EpicsValue::Double(12.0)).await;
    let reads = async || epics_seq_rs::seq_current_state(f.tid) == Some("update_filters");
    assert!(once(reads).await);
    // not-a-wait: the program goes on to the get of the held record
    task::sleep(Duration::from_millis(100)).await;
    put(&f.ioc, "F:o1", EpicsValue::String("in".into())).await;
    assert!(once(async || f64_of(&f.ioc, "F:f:Fi1:OutGet").await == 1.0).await);
    // not-a-wait: its event reaches the program
    task::sleep(Duration::from_millis(100)).await;
    second.release();
    assert!(is_in(&f, "waiting").await);
    assert_eq!(blades(&f.ioc).await, FIRST_IN);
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
