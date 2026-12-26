//! `Io.st`, compiled by snc-rs, run against the shipped `Io.db`, with a
//! stand-in `scaler` record and an `ao` for the monochromator energy.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::general_time;
use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::{ao::AoRecord, bo::BoRecord, mbbo::MbboRecord};
use epics_base_rs::types::{DbFieldType, EpicsValue, WallTime};
use epics_seq_rs::{seq, seq_current_state, seq_stop};
use named_port::{HeldPort, ca_relay::CaRelay};
use optics_rs::snl::io::Io;

use crate::other_ioc::{self, Hold};

static SC_FIELDS: std::sync::LazyLock<Vec<FieldDesc>> = std::sync::LazyLock::new(|| {
    let mut v = vec![
        FieldDesc::new("CNT", DbFieldType::Enum, false),
        FieldDesc::new("FREQ", DbFieldType::Double, false),
    ];
    for n in 1..=15 {
        let s: &'static str = Box::leak(format!("S{n}").into_boxed_str());
        v.push(FieldDesc::new(s, DbFieldType::Double, false));
        let nm: &'static str = Box::leak(format!("NM{n}").into_boxed_str());
        v.push(FieldDesc::new(nm, DbFieldType::String, false));
    }
    v
});

#[derive(Default)]
struct Scaler {
    f: HashMap<String, EpicsValue>,
}

impl Record for Scaler {
    fn record_type(&self) -> &'static str {
        "scaler"
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        let d = SC_FIELDS.iter().find(|d| d.name == name)?;
        Some(self.f.get(name).cloned().unwrap_or(match d.dbf_type {
            DbFieldType::String => EpicsValue::String("".into()),
            DbFieldType::Enum => EpicsValue::Enum(0),
            _ => EpicsValue::Double(1.0),
        }))
    }
    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        self.f.insert(name.to_owned(), value);
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &SC_FIELDS
    }
}

async fn ioc() -> Arc<PvDatabase> {
    ioc_with("").await
}

fn io_db() -> String {
    std::fs::read_to_string(format!("{}/Io.db", optics_rs::OPTICS_DB_DIR)).unwrap()
}

/// The IOC on Io.db with the records `extra`.
async fn ioc_with(extra: &str) -> Arc<PvDatabase> {
    ioc_on(&(io_db() + extra)).await
}

/// The IOC on `db`, which finds other records over CA.
async fn ioc_on(db: &str) -> Arc<PvDatabase> {
    let reactor = Reactor::current().unwrap();
    let macros: HashMap<String, String> = [("P".to_string(), "io:".to_string())].into();
    let (db, _) = IocBuilder::new()
        .register_link_type("ca", move |db| {
            epics_ca_rs::calink::calink_link_set_install(db, reactor)
        })
        .register_record_type("scaler", || Box::new(Scaler::default()))
        .register_record_type("ao", || Box::new(AoRecord::default()))
        .register_record_type("bo", || Box::new(BoRecord::default()))
        .register_record_type("mbbo", || Box::new(MbboRecord::default()))
        .register_subroutine("linger", |_| {
            // not-a-wait: the program's put, held until it has heard what the put led to
            std::thread::sleep(Duration::from_millis(200));
            Ok(0)
        })
        .db_string(
            &format!("{db}\nrecord(scaler, \"sc1\") {{}}\nrecord(ao, \"mono\") {{ field(VAL, \"10\") }}\n"),
            &macros,
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.mark_pini_done();
    db
}

fn desc(db: &PvDatabase) -> String {
    match db.get_pv("io:scaler.DESC").unwrap() {
        EpicsValue::String(v) => v.to_string(),
        other => panic!("{other:?}"),
    }
}

async fn eventually(secs: u64, mut probe: impl FnMut() -> bool) -> bool {
    for _ in 0..secs * 100 {
        if probe() {
            return true;
        }
        sleep(Duration::from_millis(10)).await;
    }
    probe()
}

/// A channel name reaches the scaler DESC as it is, `%` included
/// (Io.st:38, :356).
#[epics_base_rs::epics_test]
async fn a_percent_in_a_channel_name_is_copied() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    db.put_pv("sc1.NM2", EpicsValue::String("I0 50%% %d".into()))
        .await
        .unwrap();
    let tid = seq(&Io, "P=io:,MONO=mono,VSC=sc1", 0, &db).expect("Io starts");
    let ok = eventually(5, || desc(&db) == "I0 50%% %d").await;
    let got = desc(&db);
    seq_stop(tid);
    assert!(ok, "{got:?}");
}

/// Started without a name macro, as io.iocsh starts it, the debug header
/// names the program, not `(null)` (Io.st:151-154).
#[epics_base_rs::epics_test]
async fn debug_lines_name_the_program() {
    if !own_process::is_child() {
        let out = own_process::Child::of_this_test().output();
        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        assert!(
            out.status.success(),
            "{stdout}\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let line = stdout
            .lines()
            .find(|l| l.ends_with("changed debug flag to 1"))
            .expect("no debug line");
        assert!(line.contains(",Io> "), "{line}");
        return;
    }
    let db = ioc().await;
    let tid = seq(&Io, "P=io:,MONO=mono,VSC=sc1", 0, &db).expect("Io starts");
    assert!(eventually(5, || desc(&db).is_empty()).await);
    sleep(Duration::from_millis(500)).await;
    db.put_pv_and_post("io:debug", EpicsValue::Short(1))
        .await
        .unwrap();
    sleep(Duration::from_millis(1000)).await;
    seq_stop(tid);
}

fn f64_of(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn put(db: &PvDatabase, pv: &str, v: f64) {
    db.put_record_field_from_ca_no_notify(pv, "VAL", EpicsValue::Double(v))
        .await
        .unwrap();
}

/// While `when` holds in a pass of `after`, `to` is put into `into` before the
/// program's put of `after` returns, and the program has heard of it by then.
fn put_during(after: &str, when: &str, into: &str, to: u32) -> String {
    format!(
        r#"
record(ao, "io:{after}") {{ field(FLNK, "other") }}
record(ao, "armed") {{}}
record(calcout, "other") {{
    field(INPA, "io:{after}") field(INPB, "armed") field(CALC, "B&&{when}")
    field(OOPT, "When Non-zero") field(DOPT, "Use OCAL") field(OCAL, "{to}")
    field(OUT, "{into} PP") field(FLNK, "slow")
}}
record(sub, "slow") {{ field(SNAM, "linger") }}
"#
    )
}

fn start(db: &Arc<PvDatabase>) -> epics_seq_rs::SeqThreadId {
    seq(&Io, "P=io:,MONO=mono,VSC=sc1", 0, db).expect("Io starts")
}

/// The last thing the program puts is the energy the start took over.
#[epics_base_rs::epics_test]
async fn an_energy_that_changes_during_the_start_is_followed() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&put_during("E_using", "A=10", "mono", 12)).await;
    put(&db, "io:E_using", 10.0).await;
    put(&db, "armed", 1.0).await;
    let tid = start(&db);
    let ok = eventually(5, || f64_of(&db, "io:E_using") == 12.0).await;
    let got = f64_of(&db, "io:E_using");
    seq_stop(tid);
    assert_eq!(f64_of(&db, "mono"), 12.0);
    assert!(ok, "mono at 12, E_using {got}");
}

#[epics_base_rs::epics_test]
async fn an_energy_that_changes_while_one_is_taken_is_followed() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&put_during("E_using", "A=11", "mono", 12)).await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    put(&db, "io:E_using", 11.0).await;
    put(&db, "armed", 1.0).await;
    put(&db, "mono", 11.0).await;
    let ok = eventually(5, || f64_of(&db, "io:E_using") == 12.0).await;
    let got = f64_of(&db, "io:E_using");
    seq_stop(tid);
    assert_eq!(f64_of(&db, "mono"), 12.0);
    assert!(ok, "mono at 12, E_using {got}");
}

/// A box ticked while the program starts gets its efficiency.
#[epics_base_rs::epics_test]
async fn a_tick_during_the_start_is_served() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&put_during("detector", "1", "io:ArPcntr", 1)).await;
    put(&db, "armed", 1.0).await;
    let tid = start(&db);
    let served = || f64_of(&db, "io:ArPcntr") == 1.0 && f64_of(&db, "io:efficiency") != 1.0;
    let ok = eventually(5, served).await;
    let got = (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    seq_stop(tid);
    assert!(ok, "tick and efficiency: {got:?}");
}

/// Also one while the program waits for the efficiency it puts at its start.
#[epics_base_rs::epics_test]
async fn a_tick_during_the_put_of_the_first_efficiency_is_served() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&put_during("efficiency", "A=1", "io:ArPcntr", 1)).await;
    put(&db, "armed", 1.0).await;
    let tid = start(&db);
    let served = || f64_of(&db, "io:ArPcntr") == 1.0 && f64_of(&db, "io:efficiency") != 1.0;
    let ok = eventually(5, served).await;
    let got = (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    seq_stop(tid);
    assert!(ok, "tick and efficiency: {got:?}");
}

#[epics_base_rs::epics_test]
async fn an_energy_during_the_put_of_the_first_efficiency_stays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&put_during("efficiency", "A=1", "io:E_using", 11)).await;
    put(&db, "armed", 1.0).await;
    let tid = start(&db);
    let idle = eventually(5, || seq_current_state(tid) == Some("idle")).await;
    let got = f64_of(&db, "io:E_using");
    seq_stop(tid);
    assert!(idle);
    assert_eq!(got, 11.0);
}

/// What is typed while the scaler is silent at the start stays.
#[test]
fn a_setting_typed_during_the_start_stays() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    other_ioc::on_threads(async {
        let db = ioc().await;
        // The program starts with its last first event.
        let last = Hold::of(&db, "io:ArPcntr");
        let tid = start(&db);
        // not-a-wait: the first events of the other records
        sleep(Duration::from_secs(2)).await;
        let scaler = Hold::of(&db, "sc1");
        last.release();
        // not-a-wait: past what the program puts before it needs the scaler
        sleep(Duration::from_secs(2)).await;
        put(&db, "io:VperA", 1e6).await;
        put(&db, "io:E_using", 11.0).await;
        scaler.release();
        let idle = eventually(60, || seq_current_state(tid) == Some("idle")).await;
        let got = ["io:VperA", "io:E_using"].map(|pv| f64_of(&db, pv));
        seq_stop(tid);
        assert!(idle);
        assert_eq!(got, [1e6, 11.0]);
    });
}

/// The efficiency the program puts for a tick leaves the box ticked; one that
/// is typed takes the tick off.
#[epics_base_rs::epics_test]
async fn only_a_typed_efficiency_takes_the_tick_off() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    for typed in [0.25, 0.5] {
        put(&db, "io:ArPcntr", 1.0).await;
        let set = || ![0.25, 0.5, 1.0].contains(&f64_of(&db, "io:efficiency"));
        assert!(eventually(5, set).await, "no efficiency for the tick");
        // absence-window: the program puts nothing for its own efficiency
        sleep(Duration::from_millis(300)).await;
        assert_eq!(f64_of(&db, "io:ArPcntr"), 1.0, "its own efficiency");
        put(&db, "io:efficiency", typed).await;
        assert!(
            eventually(5, || f64_of(&db, "io:ArPcntr") == 0.0).await,
            "{typed} typed over the program's"
        );
        assert_eq!(f64_of(&db, "io:efficiency"), typed);
    }
    seq_stop(tid);
}

/// The alarm of the record is no failure of the get.
#[epics_base_rs::epics_test]
async fn an_efficiency_in_alarm_takes_the_tick_off() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let limit = r#"record(ao, "io:efficiency") { field(HIHI, "2") field(HHSV, "MAJOR") }"#;
    let db = ioc_with(limit).await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    put(&db, "io:ArPcntr", 1.0).await;
    assert!(eventually(5, || of_argon(f64_of(&db, "io:efficiency"))).await);
    put(&db, "io:efficiency", 3.0).await;
    let shown = || (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    let typed = eventually(5, || shown() == (0.0, 3.0)).await;
    assert!(typed, "{:?}", shown());
    seq_stop(tid);
}

/// The put of 2 waits for the record while the program puts its own
/// efficiency, so it is through before the program looks at what it has put.
#[epics_base_rs::epics_test]
async fn an_efficiency_right_behind_the_program_s_own_takes_the_tick_off() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(
        r#"
record(ao, "io:efficiency") { field(FLNK, "slow") }
record(sub, "slow") { field(SNAM, "linger") }
"#,
    )
    .await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    let shown = || (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    let mut before = 1.0;
    for round in 0..10 {
        put(&db, "io:ArPcntr", 1.0).await;
        assert!(eventually(5, || shown().1 != before).await, "no efficiency");
        put(&db, "io:efficiency", 2.0).await;
        eventually(3, || shown() == (0.0, 2.0)).await;
        assert_eq!(shown(), (0.0, 2.0), "{round}");
        before = 2.0;
    }
    seq_stop(tid);
}

/// Two puts while the program is in its put to `held`: `a` and then `b` with
/// `armed` 1, `b` and then `a` with 2.
fn two_during(held: &str, a: (&str, f64), b: (&str, f64)) -> String {
    let step = |name: &str, calc: &str, value: f64, to: &str, next: &str| {
        format!(
            r#"
record(calcout, "{name}") {{
    field(INPA, "armed") field(CALC, "{calc}") field(OOPT, "When Non-zero")
    field(DOPT, "Use OCAL") field(OCAL, "{value}")
    field(OUT, "{to} PP") field(FLNK, "{next}")
}}"#
        )
    };
    [
        format!(r#"record(ao, "{held}") {{ field(FLNK, "first") }}"#),
        r#"record(ao, "armed") {}"#.to_string(),
        step("first", "A=1", a.1, a.0, "then"),
        step("then", "A>0", b.1, b.0, "last"),
        step("last", "A=2", a.1, a.0, "disarm"),
        step("disarm", "A>0", 0.0, "armed", "slow"),
        r#"record(sub, "slow") { field(SNAM, "linger") }"#.to_string(),
    ]
    .join("\n")
}

/// Of a tick and an efficiency put in one pass the last counts.
#[epics_base_rs::epics_test]
async fn the_last_of_a_tick_and_an_efficiency_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&two_during(
        "io:detector",
        ("io:ArPcntr", 1.0),
        ("io:efficiency", 0.5),
    ))
    .await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    let shown = || (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    put(&db, "io:ArPcntr", 1.0).await;
    assert!(eventually(5, || shown().1 != 1.0).await, "no efficiency");
    let argon = shown().1;
    let mut wrong = Vec::new();
    for (ticked, armed, want) in [
        (0.0, 1.0, (0.0, 0.5)),
        (1.0, 1.0, (0.0, 0.5)),
        (0.0, 2.0, (1.0, argon)),
        (1.0, 2.0, (1.0, argon)),
    ] {
        put(&db, "io:ArPcntr", 0.0).await;
        put(&db, "io:ArPcntr", ticked).await;
        if ticked == 1.0 {
            assert!(eventually(5, || shown() == (1.0, argon)).await);
        }
        put(&db, "armed", armed).await;
        // a new value makes the program go round
        put(&db, "io:HePath", 10.0 * ticked + armed).await;
        assert!(eventually(5, || f64_of(&db, "armed") == 0.0).await);
        eventually(3, || shown() == want).await;
        // absence-window: nothing changes it afterwards
        sleep(Duration::from_millis(700)).await;
        if shown() != want {
            wrong.push(format!("{ticked} {armed}: {:?}, not {want:?}", shown()));
        }
    }
    seq_stop(tid);
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The same for an efficiency typed at the value it has, which posts no event.
#[epics_base_rs::epics_test]
async fn the_last_of_a_tick_and_the_efficiency_it_has_counts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc_with(&two_during(
        "io:detector",
        ("io:ArPcntr", 1.0),
        ("io:efficiency", 1.0),
    ))
    .await;
    let tid = start(&db);
    assert!(eventually(5, || f64_of(&db, "io:E_using") == 10.0).await);
    let shown = || (f64_of(&db, "io:ArPcntr"), f64_of(&db, "io:efficiency"));
    for armed in [1.0, 2.0] {
        put(&db, "armed", armed).await;
        put(&db, "io:HePath", armed).await;
        assert!(eventually(5, || f64_of(&db, "armed") == 0.0).await);
        if armed == 2.0 {
            assert!(eventually(5, || shown().1 != 1.0).await, "no efficiency");
        }
        // absence-window: nothing changes it afterwards
        sleep(Duration::from_millis(700)).await;
        let (box_now, eff) = shown();
        assert_eq!(
            (box_now, eff != 1.0),
            (armed - 1.0, armed == 2.0),
            "{armed}"
        );
    }
    seq_stop(tid);
}

/// A record with TSE 7 or 8 has the clock of another IOC, 5 s behind or ahead
/// of ours.
fn other_clocks() {
    general_time::register_event_provider("other IOCs", 50, |event| match event {
        7 => Some(WallTime::now().saturating_sub(Duration::from_secs(5))),
        // not-a-wait: a clock that is ahead
        8 => Some(WallTime::now() + Duration::from_secs(5)),
        _ => None,
    });
}

async fn mono_on_clock(db: &PvDatabase, tse: i16) {
    db.put_record_field_from_ca_no_notify("mono", "TSE", EpicsValue::Short(tse))
        .await
        .unwrap();
}

/// Each change of the monochromator is followed, also behind a put of the
/// energy that stands, and an energy typed after it stays.
#[epics_base_rs::epics_test]
async fn the_mono_is_followed_whatever_its_clock_says() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    other_clocks();
    let tid = start(&db);
    let shown = || f64_of(&db, "io:E_using");
    assert!(eventually(5, || shown() == 10.0).await);
    let mut wrong = Vec::new();
    for tse in [0, 7, 8] {
        mono_on_clock(&db, tse).await;
        for (pv, v) in [
            ("io:E_using", 10.0),
            ("mono", 12.0),
            ("io:E_using", 8.0),
            ("io:E_using", 8.0),
            ("mono", 10.0),
        ] {
            put(&db, pv, v).await;
            eventually(3, || shown() == v).await;
            // absence-window: nothing changes it afterwards
            sleep(Duration::from_millis(300)).await;
            if shown() != v {
                wrong.push(format!("TSE {tse}, {pv} {v}: {}", shown()));
            }
        }
    }
    seq_stop(tid);
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// Of a change of the monochromator and a put of `typed` in one pass, in
/// either order, the monochromator's is followed. `wake` makes the program put
/// to `held`.
async fn the_mono_is_followed_in_one_pass(held: &str, wake: &str, typed: f64) {
    let chain = two_during(held, ("mono", 12.0), ("io:E_using", typed));
    let db =
        ioc_with(&chain.replace("record(ao, \"io:ArPcntr\")", "record(bo, \"io:ArPcntr\")")).await;
    other_clocks();
    let tid = start(&db);
    let shown = || f64_of(&db, "io:E_using");
    assert!(eventually(5, || shown() == 10.0).await);
    let mut wrong = Vec::new();
    let rounds = [0, 7, 8]
        .into_iter()
        .flat_map(|tse| [(tse, 1.0), (tse, 2.0)]);
    for (round, (tse, armed)) in rounds.enumerate() {
        mono_on_clock(&db, tse).await;
        put(&db, "mono", 10.0).await;
        assert!(eventually(5, || shown() == 10.0).await);
        put(&db, "armed", armed).await;
        put(&db, wake, 0.1 + 0.1 * round as f64).await;
        assert!(eventually(5, || f64_of(&db, "armed") == 0.0).await);
        eventually(3, || shown() == 12.0).await;
        // absence-window: nothing changes it afterwards
        sleep(Duration::from_millis(700)).await;
        if shown() != 12.0 {
            wrong.push(format!("TSE {tse}, armed {armed}: {}", shown()));
        }
    }
    seq_stop(tid);
    assert!(wrong.is_empty(), "{wrong:#?}");
}

#[epics_base_rs::epics_test]
async fn the_mono_is_followed_beside_an_energy_in_the_put_of_the_detector() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    the_mono_is_followed_in_one_pass("io:detector", "io:HePath", 8.0).await;
}

/// The energy typed is the one that stands, so its put posts nothing.
#[epics_base_rs::epics_test]
async fn the_mono_is_followed_beside_the_energy_that_stands() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    the_mono_is_followed_in_one_pass("io:detector", "io:HePath", 10.0).await;
}

#[epics_base_rs::epics_test]
async fn the_mono_is_followed_beside_an_energy_in_the_put_of_the_box() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    the_mono_is_followed_in_one_pass("io:ArPcntr", "io:efficiency", 8.0).await;
}

const EFFICIENCY: &str = "io:efficiency";
const BOX: &str = "io:ArPcntr";

/// The efficiency the program computes for a tick at 10 keV.
fn of_argon(eff: f64) -> bool {
    (eff - 0.6737).abs() < 1e-4
}

/// Io started beside its efficiency and its check box in another IOC, which
/// has the records `extra` too.
struct Beside {
    here: Arc<PvDatabase>,
    there: Arc<PvDatabase>,
    tid: epics_seq_rs::SeqThreadId,
    _serving: epics_ca_rs::server::RsrvServing,
}

impl Beside {
    /// Runs `body` with Io beside such an IOC, in a process of its own.
    fn run(extra: &str, body: impl AsyncFnOnce(&Beside)) {
        let Some([port]) =
            named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search)
        else {
            return;
        };
        other_ioc::on_threads(async {
            let io = Beside::start(port, extra).await;
            body(&io).await;
            seq_stop(io.tid);
        });
    }

    async fn start(port: u16, extra: &str) -> Beside {
        let records = format!(
            r#"
record(ao, "{EFFICIENCY}") {{ field(VAL, "0.25") }}
record(bo, "{BOX}") {{}}
{extra}"#
        );
        let (there, _) = IocBuilder::new()
            .register_subroutine("stall", |_| {
                // not-a-wait: longer than a get of the program waits
                std::thread::sleep(Duration::from_secs(12));
                Ok(0)
            })
            .db_string(&records, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap();
        let _serving = other_ioc::rsrv(port, &there).await;
        let mut db = io_db();
        for name in ["efficiency", "ArPcntr"] {
            let record = format!("$(P){name}\"");
            assert_eq!(db.matches(&record).count(), 1);
            db = db.replace(&record, &format!("$(P)not_{name}\""));
        }
        let here = ioc_on(&db).await;
        let tid = start(&here);
        assert!(eventually(60, || f64_of(&here, "io:E_using") == 10.0).await);
        // not-a-wait: past the first events of the other IOC's records
        sleep(Duration::from_secs(1)).await;
        Beside {
            here,
            there,
            tid,
            _serving,
        }
    }

    /// `puts` in the other IOC while the program is in a get of its own IOC,
    /// so that it finds all of their events after it, and `late` then locked
    /// until a get of the program has given up.
    async fn told_at_once(&self, puts: &[(&str, f64)], late: Option<&'static str>) {
        let busy = Hold::of(&self.here, "io:E_using");
        put(&self.here, "io:HePath", 1.0).await;
        let in_get = || seq_current_state(self.tid) == Some("UpdateDisplay");
        assert!(eventually(60, in_get).await);
        for &(pv, v) in puts {
            put(&self.there, pv, v).await;
        }
        // not-a-wait: the events are on their way
        sleep(Duration::from_secs(1)).await;
        let late = late.map(|record| Hold::of(&self.there, record));
        busy.release();
        if let Some(late) = late {
            // not-a-wait: longer than a get of the program waits
            sleep(Duration::from_secs(12)).await;
            late.release();
        }
    }

    fn shown(&self) -> (f64, f64) {
        (f64_of(&self.there, BOX), f64_of(&self.there, EFFICIENCY))
    }

    async fn shows(&self, what: &str, is: impl Fn(f64, f64) -> bool) {
        let ok = eventually(60, || is(self.shown().0, self.shown().1)).await;
        assert!(ok, "{what}: {:?}", self.shown());
    }
}

/// C read the records once for a tick it had heard of, and lost the tick
/// when they did not answer within its 10 s.
#[test]
fn a_tick_whose_record_answers_late_is_served() {
    Beside::run("", async |io| {
        io.told_at_once(&[(BOX, 1.0)], Some(BOX)).await;
        io.shows("ticked", |ticked, eff| ticked == 1.0 && of_argon(eff))
            .await;
    });
}

#[test]
fn an_efficiency_whose_record_answers_late_takes_the_tick_off() {
    Beside::run("", async |io| {
        put(&io.there, BOX, 1.0).await;
        io.shows("ticked", |ticked, eff| ticked == 1.0 && of_argon(eff))
            .await;
        io.told_at_once(&[(EFFICIENCY, 0.5)], Some(EFFICIENCY))
            .await;
        io.shows("0.5 typed", |ticked, eff| ticked == 0.0 && eff == 0.5)
            .await;
    });
}

/// The program's efficiency for a tick right behind one typed keeps the
/// record busy, and the event of the one typed is still to be served then.
#[test]
fn the_program_s_efficiency_told_late_leaves_the_tick_on() {
    let extra = r#"
record(ao, "io:efficiency") { field(FLNK, "typed") }
record(calc, "typed") {
    field(INPA, "io:efficiency") field(CALC, "A=0.5||A=0.75") field(FLNK, "slow")
}
record(sub, "slow") { field(SNAM, "stall") field(SDIS, "typed") field(DISV, "1") }
"#;
    Beside::run(extra, async |io| {
        io.told_at_once(&[(EFFICIENCY, 0.5), (BOX, 1.0)], None)
            .await;
        io.shows("ticked", |_, eff| of_argon(eff)).await;
        let own = io.shown().1;
        // absence-window: the record answers after 12 s and takes nothing off
        sleep(Duration::from_secs(14)).await;
        assert_eq!(io.shown(), (1.0, own), "its own efficiency");
        put(&io.there, EFFICIENCY, 0.75).await;
        io.shows("0.75 typed", |ticked, eff| ticked == 0.0 && eff == 0.75)
            .await;
    });
}

const ENERGY: &str = "io:E_using";

/// Io and the monochromator, with Io's own records in another IOC, which the
/// test can put out of reach.
struct Apart {
    here: Arc<PvDatabase>,
    there: Arc<PvDatabase>,
    way: CaRelay,
    /// The port of `there` and of an IOC that takes its place.
    servers: [u16; 2],
    /// `io:ionAbs` at each of [`Self::ENERGIES`].
    ion_abs: Vec<f64>,
    tid: epics_seq_rs::SeqThreadId,
    _serving: epics_ca_rs::server::RsrvServing,
}

impl Apart {
    const ENERGIES: [f64; 4] = [6.0, 7.0, 8.0, 10.0];

    /// Runs `body` with Io at 10 keV, in a process of its own.
    fn run(body: impl AsyncFnOnce(&Apart)) {
        let Some([way, there, restarted]) = named_port::rerun_holding_ports(
            [HeldPort::tcp, HeldPort::tcp_and_udp, HeldPort::tcp_and_udp],
            |[way, ..]| own_process::ca_name_servers([way]),
        ) else {
            return;
        };
        other_ioc::on_threads(async {
            let io = Apart::start(way, [there, restarted]).await;
            body(&io).await;
            seq_stop(io.tid);
        });
    }

    async fn start(way: u16, servers: [u16; 2]) -> Apart {
        let there = Self::records().await;
        let _serving = other_ioc::rsrv(servers[0], &there).await;
        let way = CaRelay::start(way, servers[0]);
        let here = ioc_on("").await;
        let tid = start(&here);
        let mut ion_abs = Vec::new();
        for energy in Self::ENERGIES {
            put(&here, "mono", energy).await;
            assert!(eventually(60, || f64_of(&there, ENERGY) == energy).await);
            // not-a-wait: the display of that energy
            sleep(Duration::from_secs(1)).await;
            ion_abs.push(f64_of(&there, "io:ionAbs"));
        }
        assert!(ion_abs.is_sorted_by(|a, b| a < b), "{ion_abs:?}");
        Apart {
            here,
            there,
            way,
            servers,
            ion_abs,
            tid,
            _serving,
        }
    }

    /// Io's own records, with `io:puts` counting what is put to the energy and
    /// `io:shown` how often the display is put.
    async fn records() -> Arc<PvDatabase> {
        ioc_with(&format!(
            r#"
record(ao, "{ENERGY}") {{ field(FLNK, "io:puts") field(ASG, "energy") }}
record(calc, "io:puts") {{ field(INPA, "io:puts") field(CALC, "A+1") }}
record(ao, "io:detector") {{ field(FLNK, "io:shown") }}
record(calc, "io:shown") {{ field(INPA, "io:shown") field(CALC, "A+1") }}"#
        ))
        .await
    }

    async fn mono(&self, energy: f64) {
        put(&self.here, "mono", energy).await;
    }

    async fn typed(&self, energy: f64) {
        put(&self.there, ENERGY, energy).await;
    }

    async fn away(&self, during: &[f64], ms: u64) {
        self.way.cut();
        for &energy in during {
            self.mono(energy).await;
        }
        // not-a-wait: how long the other IOC is away
        sleep(Duration::from_millis(ms)).await;
    }

    /// `energy` is used and stays, and the display is that of it.
    async fn shows(&self, energy: f64, when: &str) {
        let at = Self::ENERGIES.iter().position(|e| *e == energy).unwrap();
        let shown = || {
            (
                f64_of(&self.there, ENERGY),
                f64_of(&self.there, "io:ionAbs"),
            )
        };
        let is = || shown() == (energy, self.ion_abs[at]);
        assert!(eventually(60, is).await, "{when}: {energy}, {:?}", shown());
        // absence-window: nothing changes it afterwards
        sleep(Duration::from_secs(1)).await;
        assert!(is(), "{when}: {energy} did not stay, {:?}", shown());
    }
}

/// C put it to the channel that was away, and stayed at the old energy.
#[test]
fn the_mono_is_followed_at_the_return_of_the_energy() {
    Apart::run(async |io| {
        for (moves, ms) in [(&[7.0][..], 1500), (&[7.0, 8.0, 6.0], 3000)] {
            let before = f64_of(&io.there, "io:puts");
            io.away(moves, ms).await;
            io.way.mend(io.servers[0]);
            io.shows(moves[moves.len() - 1], "moved while it was away")
                .await;
            assert_eq!(f64_of(&io.there, "io:puts") - before, 1.0);
            io.typed(10.0).await;
            io.shows(10.0, "typed after its return").await;
        }
        io.mono(8.0).await;
        io.shows(8.0, "moved after its return").await;
    });
}

/// Nobody can tell whether it was typed before the monochromator moved.
#[test]
fn an_energy_typed_while_the_program_is_cut_off_stays() {
    Apart::run(async |io| {
        io.away(&[7.0], 1500).await;
        io.typed(8.0).await;
        io.way.mend(io.servers[0]);
        io.shows(8.0, "typed while it was away").await;
        io.mono(6.0).await;
        io.shows(6.0, "moved after its return").await;
    });
}

/// What a restarted IOC comes up with, nobody has typed.
#[test]
fn the_mono_is_followed_by_a_restarted_ioc() {
    Apart::run(async |io| {
        let restarted = Apart::records().await;
        let _serving = other_ioc::rsrv(io.servers[1], &restarted).await;
        io.away(&[7.0], 1500).await;
        io.way.mend(io.servers[1]);
        let ok = eventually(60, || f64_of(&restarted, ENERGY) == 7.0).await;
        assert!(ok, "mono at 7, E_using {}", f64_of(&restarted, ENERGY));
    });
}

/// Refused at once, the energy was asked for again without a pause.
#[test]
fn the_mono_is_followed_when_the_energy_can_be_read_again() {
    const OTHERS: &str = "ASG(DEFAULT) { RULE(1, WRITE) } ASG(energy)";
    Apart::run(async |io| {
        let allow = |rules: &str| {
            let policy = parse_acf(format!("{OTHERS} {rules}")).unwrap();
            io.there.acf().store(Some(Arc::new(policy)));
        };
        for energy in [7.0, 6.0] {
            allow("");
            let before = f64_of(&io.there, "io:shown");
            io.mono(energy).await;
            // absence-window: the display is not put again and again
            sleep(Duration::from_secs(3)).await;
            let shown = f64_of(&io.there, "io:shown") - before;
            assert!((1.0..10.0).contains(&shown), "{shown} displays in 3 s");
            allow("{ RULE(1, WRITE) }");
            io.shows(energy, "moved while it was refused").await;
        }
    });
}
