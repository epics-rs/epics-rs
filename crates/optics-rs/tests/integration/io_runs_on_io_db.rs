//! `Io.st`, compiled by snc-rs, run against the shipped `Io.db`, with a
//! stand-in `scaler` record and an `ao` for the monochromator energy.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::general_time;
use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::{ao::AoRecord, bo::BoRecord, mbbo::MbboRecord};
use epics_base_rs::types::{DbFieldType, EpicsValue, WallTime};
use epics_seq_rs::{seq, seq_stop};
use optics_rs::snl::io::Io;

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

/// The IOC on Io.db with the records `extra`.
async fn ioc_with(extra: &str) -> Arc<PvDatabase> {
    let db = std::fs::read_to_string(format!("{}/Io.db", optics_rs::OPTICS_DB_DIR)).unwrap();
    let macros: HashMap<String, String> = [("P".to_string(), "io:".to_string())].into();
    let (db, _) = IocBuilder::new()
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
            &format!("{db}\nrecord(scaler, \"sc1\") {{}}\nrecord(ao, \"mono\") {{ field(VAL, \"10\") }}\n{extra}"),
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
