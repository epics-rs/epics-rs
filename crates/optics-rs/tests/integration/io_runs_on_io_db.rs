//! `Io.st`, compiled by snc-rs, run against the shipped `Io.db`, with a
//! stand-in `scaler` record and an `ao` for the monochromator energy.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::server::records::{ao::AoRecord, bo::BoRecord, mbbo::MbboRecord};
use epics_base_rs::types::{DbFieldType, EpicsValue};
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
