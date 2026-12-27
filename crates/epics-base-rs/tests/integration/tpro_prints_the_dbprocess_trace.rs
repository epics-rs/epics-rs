//! TPRO prints C `dbProcess`'s trace lines.
//!
//! softIoc 8f5015b66, `dbpf L.TPRO 1`, `dbpf Z.TPRO 1`, `dbpf L.PROC 1` on
//! `record(longout,"L"){field(OUT,"Z.PROC")}` and
//! `record(longout,"Z"){field(OUT,"L.PROC")}`:
//!
//! ```text
//! _main_: dbProcess of 'L'
//! _main_: dbProcess of 'Z'
//! _main_: dbProcess of Active 'L' with RPRO=0
//! ```
//!
//! then `L.LCNT 1`, `L.SEVR INVALID`, `Z.LCNT 0`. The same softIoc on
//! `record(ai,"PY"){field(PINI,"YES") field(TPRO,"1")}` and
//! `record(ai,"SC"){field(SCAN,"1 second") field(TPRO,"1")}`, one period:
//!
//! ```text
//! _main_: dbProcess of 'PY'
//! scan-1: dbProcess of 'SC'
//! ```
//!
//! The context before the colon is the thread's name. It is compared for the
//! scan thread, the shell and a thread the port did not create, not for PINI:
//! the port runs PINI on its `scan-owner` thread, not on the thread that
//! called `iocInit`.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// This test run again in a child whose stdout is not captured, and what it
/// printed.
fn stdout_of(test: &str) -> String {
    let out = own_process::Child::new(test).output();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8(out.stdout).unwrap()
}

/// The `dbProcess` lines [`stdout_of`] `test` holds.
fn trace_of(test: &str) -> Vec<String> {
    trace_in(&stdout_of(test))
}

fn trace_in(stdout: &str) -> Vec<String> {
    stdout
        .lines()
        .filter(|l| l.contains(": dbProcess"))
        .map(str::to_string)
        .collect()
}

/// `line` without its context.
fn uncontexted(line: &str) -> &str {
    line.split_once(": ").map_or(line, |(_, r)| r)
}

#[epics_macros_rs::epics_test]
async fn a_longout_loop_through_proc_prints_the_refused_reentry() {
    if !own_process::is_child() {
        let trace = trace_of(
            "tpro_prints_the_dbprocess_trace::a_longout_loop_through_proc_prints_the_refused_reentry",
        );
        assert_eq!(
            trace.iter().map(|l| uncontexted(l)).collect::<Vec<_>>(),
            [
                "dbProcess of 'L'",
                "dbProcess of 'Z'",
                "dbProcess of Active 'L' with RPRO=0",
            ]
        );
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(longout, "L") { field(OUT, "Z.PROC") }
record(longout, "Z") { field(OUT, "L.PROC") }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    for r in ["L", "Z"] {
        db.put_pv(&format!("{r}.TPRO"), EpicsValue::Char(1))
            .await
            .unwrap();
    }
    db.put_record_field_from_ca("L", "PROC", EpicsValue::Char(1))
        .await
        .unwrap();
    let num = |pv: &str| db.get_pv(pv).unwrap().to_f64().unwrap();
    assert_eq!(
        [num("L.LCNT"), num("L.SEVR"), num("Z.LCNT")],
        [1.0, 3.0, 0.0]
    );
}

#[epics_macros_rs::epics_test]
async fn a_pini_record_and_a_scanned_one_print_their_dbprocess_lines() {
    if !own_process::is_child() {
        let stdout = stdout_of(
            "tpro_prints_the_dbprocess_trace::a_pini_record_and_a_scanned_one_print_their_dbprocess_lines",
        );
        let passes = stdout
            .lines()
            .find_map(|l| l.strip_prefix("SC ran "))
            .expect("the child counts SC's passes")
            .parse()
            .unwrap();
        let trace = trace_in(&stdout);
        let (py, sc) = trace.split_first().expect("nothing traced");
        assert_eq!(uncontexted(py), "dbProcess of 'PY'");
        assert_eq!(sc, vec!["scan-1: dbProcess of 'SC'"; passes]);
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(ai, "PY") { field(PINI, "YES") field(TPRO, "1") }
record(calc, "SC") { field(SCAN, "1 second") field(TPRO, "1") field(CALC, "VAL+1") }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let owner = epics_base_rs::server::scan::ScanOwner::start(db.clone());
    let sc_ran = || db.get_pv("SC").unwrap().to_f64().unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while sc_ran() == 0.0 {
        assert!(std::time::Instant::now() < deadline, "SC never scanned");
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(50)).await;
    }
    drop(owner);
    println!("\nSC ran {}", sc_ran());
}

/// The trace is the lock set's (`dbAccess.c:519-526`, `:620-621`): a TPRO
/// record's FLNK chain prints while it runs, and the same chain processed
/// later without it does not. softIoc, `dbpf A.PROC 1` then `dbpf B.PROC 1`:
///
/// ```text
/// _main_: dbProcess of 'A'
/// _main_: dbProcess of 'B'
/// _main_: dbProcess of 'C'
/// ```
#[epics_macros_rs::epics_test]
async fn a_tpro_record_traces_its_forward_link_chain() {
    if !own_process::is_child() {
        let trace = trace_of(
            "tpro_prints_the_dbprocess_trace::a_tpro_record_traces_its_forward_link_chain",
        );
        assert_eq!(
            trace.iter().map(|l| uncontexted(l)).collect::<Vec<_>>(),
            ["dbProcess of 'A'", "dbProcess of 'B'", "dbProcess of 'C'"]
        );
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(calc, "A") { field(TPRO, "1") field(FLNK, "B") }
record(calc, "B") { field(FLNK, "C") }
record(calc, "C") { }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    for r in ["A", "B"] {
        db.put_record_field_from_ca(r, "PROC", EpicsValue::Char(1))
            .await
            .unwrap();
    }
}

/// A continuation is `prset->process` (`callback.c` `ProcessCallback`), not
/// `dbProcess`: a TPRO calcout's ODLY end neither prints nor traces its
/// FLNK target.
#[epics_macros_rs::epics_test]
async fn a_tpro_continuation_does_not_trace() {
    if !own_process::is_child() {
        let trace = trace_of("tpro_prints_the_dbprocess_trace::a_tpro_continuation_does_not_trace");
        assert_eq!(
            trace.iter().map(|l| uncontexted(l)).collect::<Vec<_>>(),
            ["dbProcess of 'D'"]
        );
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(calcout, "D") { field(TPRO, "1") field(CALC, "1") field(ODLY, "0.05") field(FLNK, "E") }
record(calc, "E") { }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.put_record_field_from_ca_no_notify("D", "PROC", EpicsValue::Char(1))
        .await
        .unwrap();
    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(300)).await;
}

/// The context is `epicsThreadGetNameSelf`, the thread-list row: an
/// interactive shell runs on the `_main_` thread (`run_on_main_thread`, as
/// `CaServer::run_with_shell` does), and softIoc's `dbpf SH.PROC 1` prints
/// `_main_: dbProcess of 'SH'`.
#[epics_macros_rs::epics_test]
async fn a_shell_dbpf_prints_the_main_thread_context() {
    if !own_process::is_child() {
        let trace = trace_of(
            "tpro_prints_the_dbprocess_trace::a_shell_dbpf_prints_the_main_thread_context",
        );
        assert_eq!(trace, ["_main_: dbProcess of 'SH'"]);
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(calc, "SH") { field(TPRO, "1") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    epics_base_rs::runtime::task::run_on_main_thread(move || {
        epics_base_rs::server::iocsh::IocShell::new(db, bridge).execute_line("dbpf SH.PROC 1")
    })
    .unwrap()
    .await
    .unwrap()
    .unwrap();
}

/// A thread the port did not create is named by C's `createImplicit`
/// (`osdThread.c:705`) the first time it asks, so a `dbpf` from it prints
/// `non-EPICS_<tid>: dbProcess of 'NE'`.
#[epics_macros_rs::epics_test]
async fn a_non_epics_thread_prints_its_implicit_name() {
    if !own_process::is_child() {
        let trace = trace_of(
            "tpro_prints_the_dbprocess_trace::a_non_epics_thread_prints_its_implicit_name",
        );
        assert_eq!(trace.len(), 1, "{trace:?}");
        let (context, line) = trace[0].split_once(": ").unwrap();
        assert_eq!(line, "dbProcess of 'NE'");
        assert!(
            context
                .strip_prefix("non-EPICS_")
                .is_some_and(|tid| tid.parse::<u64>().is_ok()),
            "{context:?}"
        );
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(calc, "NE") { field(TPRO, "1") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
    std::thread::spawn(move || {
        epics_base_rs::server::iocsh::IocShell::new(db, bridge).execute_line("dbpf NE.PROC 1")
    })
    .join()
    .unwrap()
    .unwrap();
}

/// TPRO first set by a put, after the database loaded with none, traces the
/// record's next `dbProcess` as one set at load does.
#[epics_macros_rs::epics_test]
async fn a_tpro_put_at_run_time_traces_the_next_process() {
    if !own_process::is_child() {
        let trace = trace_of(
            "tpro_prints_the_dbprocess_trace::a_tpro_put_at_run_time_traces_the_next_process",
        );
        assert_eq!(
            trace.iter().map(|l| uncontexted(l)).collect::<Vec<_>>(),
            ["dbProcess of 'R'", "dbProcess of 'S'"]
        );
        return;
    }
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
record(calc, "R") { field(FLNK, "S") }
record(calc, "S") { }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.put_record_field_from_ca("R", "PROC", EpicsValue::Char(1))
        .await
        .unwrap();
    db.put_record_field_from_ca("R", "TPRO", EpicsValue::Char(1))
        .await
        .unwrap();
    db.put_record_field_from_ca("R", "PROC", EpicsValue::Char(1))
        .await
        .unwrap();
}
