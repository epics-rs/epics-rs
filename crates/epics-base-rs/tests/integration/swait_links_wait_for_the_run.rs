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
    // absence-window: a link that does not wait for the run opens within it.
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
/// output link in its PINI pass, and that put is not made up later.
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
            assert_eq!(num(db, "RS:T"), 100.0, "the start put a value");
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

/// As `dbpf` asks it: of a record in its ODLY wait it is a restart (RPRO).
async fn process(db: &PvDatabase, record: &str) {
    db.put_record_field_from_ca_no_notify(record, "PROC", EpicsValue::Double(1.0))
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

/// Put `value` to `input`, whose monitors see it.
async fn change(db: &PvDatabase, input: &str, value: f64) {
    db.put_pv_and_post(input, EpicsValue::Double(value))
        .await
        .unwrap();
}

/// `N` counts the puts of `W` and holds the last, `F` counts its passes: each
/// input's first value is one, and `F` follows the put of the pass it counts.
const COUNTED: &str = r#"
record(ao, "ST:A") { field(VAL, "1") }
record(ao, "ST:B") { field(VAL, "2") }
record(ao, "ST:C") { field(VAL, "3") }
record(ao, "ST:LATE") { field(VAL, "30") }
record(swait, "ST:W") {
    field(SCAN, "I/O Intr") field(CALC, "A+B+C") field(OEVT, "7")
    field(INAN, "ST:A") field(INBN, "ST:B") field(INCN, "ST:C")
    field(OUTN, "ST:N.A") field(FLNK, "ST:F")
}
record(calc, "ST:N") { field(CALC, "VAL+1") }
record(calc, "ST:F") { field(CALC, "VAL+1") }
"#;

/// C's start of an I/O Intr swait: its inputs' first values process it, and
/// it puts nothing (0 of 17 starts of oracleSwaitIoc). A change of an input
/// puts, also right after the start, and so does the first value of an input
/// whose name was put since.
#[epics_macros_rs::epics_test]
async fn the_first_values_of_a_start_are_not_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    started(56146, COUNTED, |db| async move {
        wait_for(&db, "ST:F", 3.0).await;
        assert_eq!(num(&db, "ST:W"), 6.0);
        assert_eq!(num(&db, "ST:N"), 0.0, "puts of the start");

        change(&db, "ST:A", 10.0).await;
        wait_for(&db, "ST:F", 4.0).await;
        assert_eq!([num(&db, "ST:N"), num(&db, "ST:N.A")], [1.0, 15.0]);

        db.put_pv("ST:W.INCN", EpicsValue::String("ST:LATE".into()))
            .await
            .unwrap();
        wait_for(&db, "ST:N", 2.0).await;
        assert_eq!(num(&db, "ST:N.A"), 42.0);
    })
    .await;
}

/// A process somebody asks for is put, as the first thing after `iocInit`
/// too, and once.
#[epics_macros_rs::epics_test]
async fn a_process_asked_for_at_the_start_is_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    started(56147, COUNTED, |db| async move {
        process(&db, "ST:W").await;
        wait_for(&db, "ST:F", 4.0).await;
        assert_eq!([num(&db, "ST:N"), num(&db, "ST:N.A")], [1.0, 6.0]);
    })
    .await;
}

/// The first values that found the record disabled are not taken for the
/// reason of the next process.
#[epics_macros_rs::epics_test]
async fn a_record_enabled_after_the_start_puts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = r#"
record(ao, "DS:A") { field(VAL, "1") }
record(swait, "DS:W") {
    field(SCAN, "I/O Intr") field(CALC, "A") field(DISA, "1")
    field(INAN, "DS:A") field(OUTN, "DS:N.A")
}
record(calc, "DS:N") { field(CALC, "VAL+1") }
"#;
    started(56148, db, |db| async move {
        db.put_pv("DS:W.DISA", EpicsValue::Double(0.0))
            .await
            .unwrap();
        process(&db, "DS:W").await;
        wait_for(&db, "DS:N", 1.0).await;
        assert_eq!(num(&db, "DS:N.A"), 1.0);
    })
    .await;
}

/// An ODLY that ends in the window puts nothing at the start; the process
/// asked for beside it is put, once, also when it finds the wait under way.
#[epics_macros_rs::epics_test]
async fn a_process_asked_for_in_a_starts_odly_is_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let swait = |name: &str| {
        format!(
            r#"
record(swait, "{name}:W") {{
    field(SCAN, "I/O Intr") field(CALC, "A") field(ODLY, "0.1")
    field(INAN, "AW:IN") field(OUTN, "{name}:N.A") field(FLNK, "{name}:F")
}}
record(calc, "{name}:N") {{ field(CALC, "VAL+1") }}
record(calc, "{name}:F") {{ field(CALC, "VAL+1") }}
"#
        )
    };
    let db = [
        r#"
record(ao, "AW:IN") { field(VAL, "7") }
record(ao, "AW:BY") { field(OUT, "BY:W.PROC") }
"#,
        &swait("NO"),
        &swait("PROC"),
        &swait("BY"),
    ]
    .concat();
    let begun = Instant::now();
    started(56149, &db, move |db| async move {
        process(&db, "PROC:W").await;
        // Not of a put, so its process of the waiting record leaves no RPRO.
        db.process_record("AW:BY").await.unwrap();
        for name in ["PROC", "BY"] {
            wait_for(&db, &format!("{name}:N.A"), 7.0).await;
        }
        wait_for(&db, "NO:F", 1.0).await;
        // A machine that slow ends the 0.1 s past the window.
        let late = begun.elapsed() >= Duration::from_millis(500);
        process(&db, "NO:W").await;
        wait_for(&db, "NO:F", 2.0).await;
        for name in ["NO", "PROC", "BY"] {
            let puts = num(&db, &format!("{name}:N"));
            assert!(late || puts == 1.0, "{puts} puts of {name}:W");
        }
    })
    .await;
}

/// A pause is no start for a link it finds connected: an input changed, or
/// renamed, in it is put after `iocRun`. Input and output renamed in it start
/// with that `iocRun`.
#[epics_macros_rs::epics_test]
async fn a_pause_starts_only_the_links_named_in_it() {
    use epics_base_rs::server::ioc_app::{ioc_pause, ioc_run};
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    started(56151, COUNTED, |db| async move {
        let rename = async |field: &str, name: &str| {
            db.put_pv(field, EpicsValue::String(name.into()))
                .await
                .unwrap();
        };
        wait_for(&db, "ST:F", 3.0).await;

        assert_eq!(ioc_pause(), 0);
        change(&db, "ST:A", 10.0).await;
        assert_eq!(ioc_run(), 0);
        wait_for(&db, "ST:N", 1.0).await;
        assert_eq!(num(&db, "ST:N.A"), 15.0);

        assert_eq!(ioc_pause(), 0);
        rename("ST:W.INCN", "ST:LATE").await;
        assert_eq!(ioc_run(), 0);
        wait_for(&db, "ST:N", 2.0).await;
        assert_eq!(num(&db, "ST:N.A"), 42.0);

        assert_eq!(ioc_pause(), 0);
        rename("ST:W.INCN", "ST:C").await;
        rename("ST:W.OUTN", "ST:N.A").await;
        assert_eq!(ioc_run(), 0);
        wait_for(&db, "ST:W", 15.0).await;
        wait_for(&db, "ST:W.OUTV", 0.0).await;
        assert_eq!(num(&db, "ST:N"), 2.0, "puts of the second start");
        change(&db, "ST:A", 11.0).await;
        wait_for(&db, "ST:N", 3.0).await;
        assert_eq!(num(&db, "ST:N.A"), 16.0);
    })
    .await;
}

/// Boundary of the window, half a second from `iocRun`: the first value of an
/// input that comes up within it is not put, one after it is. A calcout's
/// ODLY is the half second.
#[epics_macros_rs::epics_test]
async fn an_input_that_comes_up_after_the_window_puts() {
    use epics_base_rs::server::database::filters::db_state_registry;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let swait = |up: &str| {
        db_state_registry().set(up, false);
        format!(
            r#"
record(swait, "{up}:W") {{
    field(SCAN, "I/O Intr") field(CALC, "A") field(INAN, "UP:IN.{{sync:{{while:'{up}'}}}}")
    field(OUTN, "{up}:N.A") field(FLNK, "{up}:F")
}}
record(calc, "{up}:N") {{ field(CALC, "VAL+1") }}
record(calc, "{up}:F") {{ field(CALC, "VAL+1") }}
"#
        )
    };
    let db = [
        r#"
record(ao, "UP:IN") { field(VAL, "3") }
record(calcout, "UP:S") { field(CALC, "1") field(ODLY, "0.5") field(OUT, "UP:PAST PP") }
record(ao, "UP:PAST") { }
"#,
        &swait("SOON"),
        &swait("LATE"),
    ]
    .concat();
    let begun = Instant::now();
    started(56152, &db, move |db| async move {
        db_state_registry().set("SOON", true);
        change(&db, "UP:IN", 4.0).await;
        wait_for(&db, "SOON:F", 1.0).await;
        let puts = num(&db, "SOON:N");
        assert!(puts == 0.0 || begun.elapsed() >= Duration::from_millis(500));

        process(&db, "UP:S").await;
        wait_for(&db, "UP:PAST", 1.0).await;
        db_state_registry().set("LATE", true);
        change(&db, "UP:IN", 5.0).await;
        wait_for(&db, "LATE:N", 1.0).await;
        assert_eq!(num(&db, "LATE:N.A"), 5.0);
        wait_for(&db, "SOON:N", puts + 1.0).await;
    })
    .await;
}

/// The start's put is judged when ODLY ends, as C finds OUT searched for by
/// then: one that outlasts the window puts, whatever started it.
#[epics_macros_rs::epics_test]
async fn a_start_puts_what_odly_delays_past_the_window() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let delayed = [
        ("OD1", "field(ODLY, \"0.6\")", 1.0),
        ("OD2", "field(ODLY, \"2\")", 1.0),
        ("ODC", "field(ODLY, \"2\") field(OOPT, \"On Change\")", 1.0),
        // The PINI pass finds no input yet and puts 0.
        ("ODP", "field(ODLY, \"2\") field(PINI, \"YES\")", 2.0),
    ];
    let mut db = String::from("record(ao, \"OD:IN\") { field(VAL, \"7\") }\n");
    for (name, fields, _) in [("OD0", "", 0.0)].iter().chain(&delayed) {
        db += &format!(
            r#"
record(swait, "{name}:W") {{
    field(SCAN, "I/O Intr") field(CALC, "A") field(INAN, "OD:IN") field(OUTN, "{name}:N.A")
    {fields}
}}
record(calc, "{name}:N") {{ field(CALC, "VAL+1") }}
"#
        );
    }
    started(56153, &db, move |db| async move {
        wait_for(&db, "OD0:W", 7.0).await;
        for (name, _, puts) in delayed {
            wait_for(&db, &format!("{name}:N.A"), 7.0).await;
            wait_for(&db, &format!("{name}:N"), puts).await;
        }
        assert_eq!(num(&db, "OD0:N"), 0.0, "puts without ODLY");
    })
    .await;
}

/// A pass that could not read its input, or its DOL, has no value to put at
/// the start: C finds OUT not yet searched for. One that reads none puts.
#[epics_macros_rs::epics_test]
async fn a_pini_pass_without_its_input_is_not_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const INPUT: &str = r#"field(CALC, "A") field(INAN, "PO:IN")"#;
    const DOL: &str = r#"field(CALC, "1") field(DOPT, "Use DOL") field(DOLN, "PO:REMOTE")"#;
    const NONE: &str = r#"field(CALC, "5")"#;
    // Passes of the start: the PINI pass, and the input's first value.
    let unread = [
        ("YI", "YES", "I/O Intr", INPUT, 2.0),
        ("YP", "YES", "Passive", INPUT, 1.0),
        ("RI", "RUN", "I/O Intr", INPUT, 2.0),
        ("RP", "RUN", "Passive", INPUT, 1.0),
        ("DP", "YES", "Passive", DOL, 1.0),
    ];
    let read = [
        ("NI", "YES", "I/O Intr", NONE, 1.0),
        ("NP", "RUN", "Passive", NONE, 1.0),
    ];
    let mut db = String::from("record(ao, \"PO:IN\") { field(VAL, \"7\") }\n");
    let delayed = unread.iter().map(|row| (row, 0.1));
    for ((name, pini, scan, value, _), odly) in delayed.chain(read.iter().map(|row| (row, 0.3))) {
        db += &format!(
            r#"
record(swait, "{name}:W") {{
    field(PINI, "{pini}") field(SCAN, "{scan}") {value} field(ODLY, "{odly}")
    field(OUTN, "{name}:N.A") field(FLNK, "{name}:F")
}}
record(calc, "{name}:N") {{ field(CALC, "VAL+1") }}
record(calc, "{name}:F") {{ field(CALC, "VAL+1") }}
"#
        );
    }
    let begun = Instant::now();
    started(56161, &db, move |db| async move {
        // iocRun returns with the outputs found, or after a second.
        let found = begun.elapsed();
        for (name, .., passes) in unread {
            wait_for(&db, &format!("{name}:F"), passes).await;
            let puts = num(&db, &format!("{name}:N"));
            // A machine that slow ends the 0.1 s past the window.
            let late = begun.elapsed() >= Duration::from_millis(500);
            assert!(late || puts == 0.0, "{puts} puts of {name}:W");
        }
        for (name, .., passes) in read {
            wait_for(&db, &format!("{name}:F"), passes).await;
            let late = found >= Duration::from_millis(300);
            let puts = num(&db, &format!("{name}:N"));
            assert!(late || puts == 1.0, "{puts} puts of {name}:W");
        }
        for (name, ..) in &unread[..4] {
            process(&db, &format!("{name}:W")).await;
            wait_for(&db, &format!("{name}:N.A"), 7.0).await;
        }
    })
    .await;
}

/// Nor does one asked for between the connection of its input and the first
/// value of that.
#[epics_macros_rs::epics_test]
async fn a_pass_ahead_of_its_inputs_first_value_is_not_put() {
    use epics_base_rs::server::database::filters::db_state_registry;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    db_state_registry().set("PV:S", false);
    let rows = [
        ("P", "Passive", "INAP", "INAN", "INAV"),
        ("Y", "I/O Intr", "INAP", "INAN", "INAV"),
        ("N", "I/O Intr", "INBP", "INAN", "INAV"),
        ("D", "Passive", "INAP", "DOLN", "DOLV"),
    ];
    let mut db = String::from("record(ao, \"PV:IN\") { field(VAL, \"7\") }\n");
    for (name, scan, process, link, _) in rows {
        let dopt = if link == "DOLN" { "Use DOL" } else { "Use VAL" };
        db += &format!(
            r#"
record(swait, "PV:{name}") {{
    field(SCAN, "{scan}") field(CALC, "A") field(DOPT, "{dopt}")
    field(INAP, "No") field({process}, "Yes") field(OUTN, "PV:N{name}.A")
    field({link}, "PV:IN.{{sync:{{while:'PV:S'}}}}") field(FLNK, "PV:F{name}")
}}
record(calc, "PV:N{name}") {{ field(CALC, "VAL+1") }}
record(calc, "PV:F{name}") {{ field(CALC, "VAL+1") }}
"#
        );
    }
    let begun = Instant::now();
    started(56163, &db, move |db| async move {
        for (name, .., status) in rows {
            wait_for(&db, &format!("PV:{name}.{status}"), 0.0).await;
            process(&db, &format!("PV:{name}")).await;
            wait_for(&db, &format!("PV:F{name}"), 1.0).await;
            let puts = num(&db, &format!("PV:N{name}"));
            // A machine that slow asks past the window.
            let late = begun.elapsed() >= Duration::from_millis(500);
            assert!(late || puts == 0.0, "{puts} puts of PV:{name}");
        }
        db_state_registry().set("PV:S", true);
        change(&db, "PV:IN", 8.0).await;
        wait_for(&db, "PV:Y", 8.0).await;
        change(&db, "PV:IN", 9.0).await;
        wait_for(&db, "PV:NY.A", 9.0).await;
    })
    .await;
}

/// An input's first value that comes in an ODLY wait is not the reason of the
/// process asked for in the same wait.
#[epics_macros_rs::epics_test]
async fn a_process_asked_for_beside_a_first_value_is_put() {
    use epics_base_rs::server::database::filters::db_state_registry;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    db_state_registry().set("OW:S", false);
    let db = r#"
record(ao, "OW:A") { field(VAL, "1") }
record(ao, "OW:B") { }
record(swait, "OW:W") {
    field(SCAN, "I/O Intr") field(CALC, "A+B") field(ODLY, "0.1") field(OUTN, "OW:T")
    field(INAN, "OW:B.{sync:{while:'OW:S'}}") field(INBN, "OW:A") field(FLNK, "OW:F")
}
record(ao, "OW:T") { }
record(calc, "OW:F") { field(CALC, "VAL+1") }
"#;
    started(56154, db, |db| async move {
        wait_for(&db, "OW:F", 1.0).await;
        process(&db, "OW:W").await;
        db_state_registry().set("OW:S", true);
        change(&db, "OW:B", 4.0).await;
        process(&db, "OW:W").await;
        wait_for(&db, "OW:T", 5.0).await;
    })
    .await;
}

/// The shell's `iocRun` after a pause returns with the links named in it
/// open, as `iocInit` does with a start's.
#[epics_macros_rs::epics_test]
async fn a_process_right_after_a_pause_reaches_the_output() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("paused.db");
    std::fs::write(
        &db_file,
        r#"
record(slow, "PA:IN") { }
record(swait, "PA:W") { field(CALC, "A") }
record(calc, "PA:N") { field(CALC, "VAL+1") }
"#,
    )
    .unwrap();
    let load = format!("dbLoadRecords(\"{}\")", db_file.display());
    let db = Arc::new(OnceLock::new());
    let runner = db.clone();
    [
        &load,
        "iocInit",
        "iocPause",
        "dbpf PA:W.INAN PA:IN",
        "dbpf PA:W.OUTN PA:N.A",
        "iocRun",
        "dbpf PA:W.PROC 1",
    ]
    .iter()
    .fold(IocApplication::new().port(56155), |app, line| {
        app.startup_line(line)
    })
    .register_record_type("swait", || Box::new(SwaitRecord::default()))
    .register_record_type("slow", || Box::new(Slow))
    .run(move |config| async move {
        // The lines after `iocInit` run once this returns.
        let _ = runner.set(config.db);
        Ok(())
    })
    .await
    .unwrap();
    let db = db.get().unwrap();
    wait_for(db, "PA:N", 1.0).await;
    assert_eq!(num(db, "PA:N.A"), 3.0);
    assert_eq!(epics_base_rs::server::ioc_app::ioc_shutdown(), 0);
}

static RELEASED: AtomicBool = AtomicBool::new(false);

/// A source that keeps its reader until [`RELEASED`], and has no 3 for one
/// kept to a budget's end.
struct Kept;

impl Record for Kept {
    fn record_type(&self) -> &'static str {
        "kept"
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        Slow.declared_fields()
    }
    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then(|| {
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET / 4);
            while !RELEASED.load(Ordering::Relaxed) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(1));
            }
            EpicsValue::Double(if RELEASED.load(Ordering::Relaxed) {
                3.0
            } else {
                -1.0
            })
        })
    }
    fn put_field(&mut self, name: &str, _: EpicsValue) -> CaResult<()> {
        Err(CaError::FieldNotFound(name.into()))
    }
}

/// A record its device support keeps does not keep `iocInit`.
#[epics_macros_rs::epics_test]
async fn a_kept_input_does_not_hold_ioc_init_up() {
    use epics_base_rs::server::ioc_app::{InitHookState, init_hook_register};
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    init_hook_register(Arc::new(|state| {
        if state == InitHookState::AfterInterruptAccept {
            RELEASED.store(true, Ordering::Relaxed);
        }
    }));
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("kept.db");
    std::fs::write(
        &db_file,
        r#"
record(kept, "KE:IN") { }
record(swait, "KE:W") { field(SCAN, "I/O Intr") field(INAN, "KE:IN") field(CALC, "A") }
"#,
    )
    .unwrap();
    IocApplication::new()
        .port(56157)
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("kept", || Box::new(Kept))
        .startup_line(&format!("dbLoadRecords(\"{}\")", db_file.display()))
        .run(|config| async move {
            wait_for(&config.db, "KE:W", 3.0).await;
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(epics_base_rs::server::ioc_app::ioc_shutdown(), 0);
}

/// The first value of a record of this IOC that comes long after the start is
/// put, as in C, which has searched for the output by then.
#[epics_macros_rs::epics_test]
async fn a_kept_input_that_is_let_go_after_the_start_puts() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_record_type("kept", || Box::new(Kept))
        .db_string(
            r#"
record(kept, "KL:IN") { }
record(swait, "KL:W") {
    field(SCAN, "I/O Intr") field(CALC, "A") field(INAN, "KL:IN") field(OUTN, "KL:N.A")
}
record(calc, "KL:N") { field(CALC, "VAL+1") }
"#,
            &Default::default(),
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    // Its own thread: the run's last PINI pass looks at the kept record too.
    let release = std::thread::spawn({
        let db = db.clone();
        move || {
            while num(&db, "KL:W.OUTV") != 0.0 {
                std::thread::sleep(Duration::from_millis(1));
            }
            // not-a-wait: how late the input comes, past OUTPUT_SEARCH.
            std::thread::sleep(Duration::from_millis(1100));
            RELEASED.store(true, Ordering::Relaxed);
        }
    });
    assert!(ioc.run().await);
    wait_for(&db, "KL:N", 1.0).await;
    assert_eq!(num(&db, "KL:N.A"), 3.0);
    release.join().unwrap();
}

/// The process asked for in a start's ODLY wait is left out where SCAN has
/// moved off I/O Intr meanwhile, and none of a later input's change is.
#[epics_macros_rs::epics_test]
async fn a_swait_made_passive_in_a_starts_odly_is_left_alone() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = r#"
record(ao, "MP:A") { field(VAL, "1") }
record(swait, "MP:W") {
    field(SCAN, "I/O Intr") field(CALC, "A") field(ODLY, "0.2")
    field(INAN, "MP:A") field(OUTN, "MP:N.A") field(FLNK, "MP:F")
}
record(calc, "MP:N") { field(CALC, "VAL+1") }
record(calc, "MP:F") { field(CALC, "VAL+1") }
record(ao, "MP:BY") { field(OUT, "MP:W.PROC") }
record(swait, "MP:X") {
    field(SCAN, "I/O Intr") field(CALC, "A") field(ODLY, "1")
    field(INAN, "MP:A") field(OUTN, "MP:M.A")
}
record(calc, "MP:M") { field(CALC, "A") }
"#;
    started(56159, db, move |db| async move {
        // The start's pass, from here on in its ODLY wait.
        wait_for(&db, "MP:W", 1.0).await;
        db.process_record("MP:BY").await.unwrap();
        db.put_pv("MP:W.SCAN", EpicsValue::String("Passive".into()))
            .await
            .unwrap();
        let ended = num(&db, "MP:F") != 0.0;
        wait_for(&db, "MP:F", 1.0).await;
        // On a slow machine the wait ends before that, or after the window.
        let late = ended || num(&db, "MP:N") != 0.0;
        change(&db, "MP:A", 2.0).await;
        // MP:X writes the same change later than MP:W would.
        wait_for(&db, "MP:M", 2.0).await;
        assert!(late || num(&db, "MP:N") == 0.0, "MP:W has processed");
    })
    .await;
}

/// The shell's `iocRun` after a pause returns with the work it has started,
/// an asyn port's flush for one, still running.
#[epics_macros_rs::epics_test]
async fn no_job_of_a_resume_holds_the_shell_up() {
    use epics_base_rs::runtime::interrupt_accept::EdgeDone;
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    static NEXT_LINE_SEEN: AtomicBool = AtomicBool::new(false);
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("job.db");
    std::fs::write(&db_file, r#"record(ao, "JR:NEXT") { }"#).unwrap();
    let load = format!("dbLoadRecords(\"{}\")", db_file.display());
    let db = Arc::new(OnceLock::new());
    let runner = db.clone();
    [&load, "iocInit", "iocPause", "iocRun", "dbpf JR:NEXT 1"]
        .iter()
        .fold(IocApplication::new().port(56160), |app, line| {
            app.startup_line(line)
        })
        .run(move |config| async move {
            let gate = config.db.scan_control().interrupt_gate().clone();
            let db = runner.get_or_init(|| config.db).clone();
            gate.on_open(move || {
                let db = db.clone();
                EdgeDone::Job {
                    name: "resume-job",
                    job: Box::new(move || {
                        let deadline = epics_base_rs::runtime::time::deadline_from_now(
                            fact_budget::FACT_BUDGET / 4,
                        );
                        while num(&db, "JR:NEXT") != 1.0 && Instant::now() < deadline {
                            std::thread::sleep(Duration::from_millis(1));
                        }
                        let seen = num(&db, "JR:NEXT") == 1.0;
                        NEXT_LINE_SEEN.store(seen, Ordering::Relaxed);
                    }),
                }
            });
            Ok(())
        })
        .await
        .unwrap();
    let gate = db.get().unwrap().scan_control().interrupt_gate();
    gate.jobs_settled().await;
    assert!(NEXT_LINE_SEEN.load(Ordering::Relaxed));
    assert_eq!(epics_base_rs::server::ioc_app::ioc_shutdown(), 0);
}
