//! Each validate program run as its `<stem>.t` runs it under the Perl
//! harness: `seqMain -S -t [-d <stem>.db]`, so `iocInit` when there is a
//! database, 0.2 s, then `seq`; and, in [`ioc`], as `<stem>Ioc.t` runs it,
//! against its database in an IOC of its own. The program's TAP must be
//! C's, kept in `c/<stem>.tap` from a run of the C build; a program's `.t`
//! and `Ioc.t` report the same lines.
//!
//! The run-time is process-wide (one `PvSystem`, one IOC), so each case
//! runs in a process of its own.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::sleep;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::EpicsValue;
use epics_seq_rs::{ProgramVars, SeqProgram, seq};
use seq_validate::support::exited;
use seq_validate::unit_test::{Report, TestResult};

/// The `.db` beside the program's `.st`, in `dir`.
fn db_path(dir: &str, stem: &str) -> String {
    format!("{}/{dir}/{stem}.db", env!("CARGO_MANIFEST_DIR"))
}

/// `subThreadSleep.c`, the `sub` routine of `pvGetSync.db`.
fn sub_thread_sleep(rec: &mut dyn Record) -> epics_base_rs::error::CaResult<i64> {
    std::thread::sleep(Duration::from_secs(1));
    let Some(EpicsValue::Double(val)) = rec.get_field("VAL") else {
        panic!("sub VAL is a double");
    };
    rec.put_field("VAL", EpicsValue::Double(val + 1.0))?;
    Ok(0)
}

/// seqMain's `-d <stem>.db` and `iocInit`: the database, which carries the
/// policy cell its servers enforce.
async fn ioc_init(dir: &str, stem: &str) -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .register_subroutine("subThreadSleep", sub_thread_sleep)
        .db_file(&db_path(dir, stem), &HashMap::new())
        .expect("dbLoadRecords")
        .build_ioc()
        .await
        .expect("iocBuild");
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await, "iocRun");
    db
}

/// A TAP stream's plan, `ok` / `not ok` lines and `# ` diagnostics.
struct Tap {
    plan: i32,
    /// What follows the number: the description after ` - `, or a
    /// `testSkip`'s `# SKIP <why>`.
    results: Vec<(bool, String)>,
    diags: Vec<String>,
}

fn parse_tap(tap: &str) -> Tap {
    let mut plan = None;
    let mut results = Vec::new();
    let mut diags: Vec<String> = Vec::new();
    // Whether the last line was a diagnostic's: `testDiag` is `printf("# ")`,
    // the text, `putchar('\n')`, so a `\n` in the text, a last one too, puts
    // the rest of it on lines of its own.
    let mut in_diag = false;
    for line in tap.lines() {
        if let Some(n) = line.strip_prefix("1..") {
            plan = Some(n.parse().expect("plan"));
            in_diag = false;
        } else if let Some(diag) = line.strip_prefix("# ") {
            diags.push(diag.to_owned());
            in_diag = true;
        } else if let Some((ok, rest)) = line
            .strip_prefix("not ok ")
            .map(|rest| (false, rest))
            .or_else(|| line.strip_prefix("ok ").map(|rest| (true, rest)))
        {
            // `ok %2d - %s` and `testSkip`'s `ok %2d # SKIP %s`.
            let (num, text) = rest.trim_start().split_once(' ').expect("num text");
            let desc = text.strip_prefix("- ").unwrap_or(text);
            assert!(
                text.starts_with("- ") || text.starts_with("# SKIP "),
                "{line}"
            );
            assert_eq!(num.parse::<usize>(), Ok(results.len() + 1), "{line}");
            results.push((ok, desc.to_owned()));
            in_diag = false;
        } else {
            assert!(in_diag, "{line:?} is no TAP line");
            let diag = diags.last_mut().expect("a diagnostic");
            diag.push('\n');
            diag.push_str(line);
        }
    }
    Tap {
        plan: plan.expect("a plan line"),
        results,
        diags,
    }
}

/// `testDiag("a\n")`, `testDiag("b\nc")` and `testSkip(1, "why")` as C
/// prints them.
#[test]
fn parse_tap_reads_multi_line_diagnostics_and_skips() {
    let tap = parse_tap("1..2\n# a\n\nok  1 - x\n# b\nc\nok  2 # SKIP why\n");
    assert_eq!(tap.plan, 2);
    assert_eq!(tap.diags, ["a\n", "b\nc"]);
    assert_eq!(
        tap.results,
        [(true, "x".to_owned()), (true, "# SKIP why".to_owned())]
    );
}

/// Run `prog` as `<stem>.t` does and hold its report to `golden`.
async fn validate<V: ProgramVars>(
    prog: &'static SeqProgram<V>,
    dir: &str,
    stem: &str,
    golden: &str,
    timeout: Duration,
) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = if std::path::Path::new(&db_path(dir, stem)).exists() {
        let db = ioc_init(dir, stem).await;
        sleep(Duration::from_millis(200)).await;
        db
    } else {
        // No `iocInit` in the program's process, so no PINI pass to wait for.
        let db = Arc::new(PvDatabase::new());
        db.mark_pini_done();
        db
    };
    seq(prog, "", 0, &db).expect("seq starts the program");
    check(stem, &wait_for_exit(stem, timeout).await, golden);
}

/// The report once the program has ended the process.
async fn wait_for_exit(stem: &str, timeout: Duration) -> Report {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(timeout);
    loop {
        if let Some(report) = exited() {
            return report;
        }
        assert!(
            Instant::now() < deadline,
            "{stem} did not exit in {timeout:?}: {:?}",
            seq_validate::unit_test::report()
        );
        sleep(Duration::from_millis(20)).await;
    }
}

/// C's text, in a description or a diagnostic, where the rs run-time fixes
/// the C defect that printed it: `(stem, C's, rs's)`.
const C_DEFECTS: &[(&str, &str, &str)] = &[
    // seq_if.c `completion_timeout` picks its message with `pvEventGet ?`,
    // a test of the constant 0, so a get's timeout says "put".
    (
        "pvGetSync",
        "put completion failure",
        "get completion failure",
    ),
];

/// `diag` with each `%p`'s `0x<hex>` as `0x…`.
fn mask_addresses(diag: &str) -> String {
    let mut masked = String::new();
    let mut rest = diag;
    while let Some(at) = rest.find("0x") {
        let digits = rest[at + 2..].trim_start_matches(|c: char| c.is_ascii_hexdigit());
        masked.push_str(&rest[..at + 2]);
        if digits.len() < rest.len() - at - 2 {
            masked.push('…');
        }
        rest = digits;
    }
    masked.push_str(rest);
    masked
}

/// Programs whose numbers are what one state set saw of another's as the
/// threads were scheduled, so they vary in C too: safeMonitor's `cnt` as
/// `read` enters, and how many puts `write` makes before the `exit` (3 of
/// 768 C runs, 384 at a time, differ), and how many rounds flushQueue makes
/// in its time and how long its yields take. Their texts are held to C's with
/// each number masked, the diagnostics as a set.
const SCHEDULED: &[&str] = &["safeMonitor", "flushQueue"];

/// `text` with each number, `26.0` say, as `#`.
fn mask_numbers(text: &str) -> String {
    let mut masked = String::new();
    let mut in_number = false;
    for c in text.chars() {
        let digit = c.is_ascii_digit() || (in_number && c == '.');
        if !digit {
            masked.push(c);
        } else if !in_number {
            masked.push('#');
        }
        in_number = digit;
    }
    masked
}

fn check(stem: &str, report: &Report, golden: &str) {
    let Tap {
        plan,
        results: mut c,
        diags: mut c_diags,
    } = parse_tap(golden);
    for (_, c_text, rs_text) in C_DEFECTS.iter().filter(|(s, ..)| *s == stem) {
        let texts = c.iter_mut().map(|(_, desc)| desc).chain(&mut c_diags);
        for text in texts {
            *text = text.replace(c_text, rs_text);
        }
    }
    assert_eq!(report.planned, plan, "{stem}: testPlan");
    let rs: Vec<_> = report.results.iter().map(|r| r.ok).collect();
    let c_ok: Vec<_> = c.iter().map(|(ok, _)| *ok).collect();
    assert_eq!(rs, c_ok, "{stem}: results {:?}", report.results);
    // Descriptions as a multiset: state sets' results interleave as their
    // threads are scheduled, in C too (evflag's first round varies run to
    // run). C's `testOk1` description is the generated C expression, which
    // has no rs counterpart, so it only counts.
    let scheduled = SCHEDULED.contains(&stem);
    let sampled = |text: &str| {
        if scheduled {
            mask_numbers(text)
        } else {
            text.to_owned()
        }
    };
    let mut c_descs: Vec<String> = c.iter().map(|(_, d)| sampled(d)).collect();
    for desc in report.results.iter().filter_map(|r| r.desc.as_deref()) {
        let desc = sampled(desc.lines().next().unwrap_or(""));
        let at = c_descs.iter().position(|d| *d == desc);
        let at = at.unwrap_or_else(|| panic!("{stem}: {desc:?} is none of C's {c_descs:?}"));
        c_descs.swap_remove(at);
    }
    let testok1 = report.results.iter().filter(|r| r.desc.is_none()).count();
    assert_eq!(testok1, c_descs.len(), "{stem}: testOk1 results");
    // Diagnostics as a multiset for the same reason; each is the same in
    // every C run, rand()'s too, as nothing seeds it, but for a `%p`'s
    // address, which is held only as an address, and a [`SCHEDULED`]
    // program's numbers.
    let mut rs_diags: Vec<_> = report
        .diags
        .iter()
        .map(|d| sampled(&mask_addresses(d)))
        .collect();
    let mut c_diags: Vec<_> = c_diags
        .iter()
        .map(|d| sampled(&mask_addresses(d)))
        .collect();
    rs_diags.sort();
    c_diags.sort();
    if scheduled {
        rs_diags.dedup();
        c_diags.dedup();
    }
    assert_eq!(rs_diags, c_diags, "{stem}: testDiag");
    assert!(report.done.is_some(), "{stem}: testDone");
}

/// Two of the C safeMonitor runs that differ from the golden one: `read`
/// late at its third entry, and `write` late from its second put, with 23
/// puts to the golden's 24.
#[test]
fn check_takes_c_s_other_safe_monitor_runs() {
    for run in [
        include_str!("../c/safeMonitor.read-late.tap"),
        include_str!("../c/safeMonitor.write-late.tap"),
    ] {
        let Tap {
            plan,
            results,
            diags,
        } = parse_tap(run);
        let results = results.into_iter();
        let report = Report {
            planned: plan,
            results: results
                .map(|(ok, desc)| TestResult {
                    ok,
                    desc: Some(desc),
                })
                .collect(),
            diags,
            done: Some(0),
        };
        check("safeMonitor", &report, include_str!("../c/safeMonitor.tap"));
    }
}

macro_rules! validate {
    ($case:ident, $module:ident :: $prog:ident, $stem:literal, $secs:literal) => {
        #[epics_base_rs::epics_test]
        async fn $case() {
            validate(
                &seq_validate::$module::$prog,
                "validate",
                $stem,
                include_str!(concat!("../c/", $stem, ".tap")),
                Duration::from_secs($secs),
            )
            .await;
        }
    };
}

validate!(array, array::arrayTest, "array", 30);
validate!(assign, assign::assignTest, "assign", 30);
validate!(bittypes, bittypes::bittypesTest, "bittypes", 30);
validate!(change, change::changeTest, "change", 30);
validate!(
    comma_operator,
    comma_operator::commaOperatorTest,
    "commaOperator",
    30
);
validate!(entry_opte, entry_opte::entryOpteTest, "entryOpte", 30);
validate!(evflag, evflag::evflagTest, "evflag", 60);
validate!(evflag_ext, evflag_ext::evflagExtTest, "evflagExt", 30);
validate!(exit_optx, exit_optx::exitOptxTest, "exitOptx", 30);
validate!(local, local::localTest, "local", 30);
validate!(
    monitor_evflag,
    monitor_evflag::monitorEvflagTest,
    "monitorEvflag",
    120
);
validate!(norace, norace::noraceTest, "norace", 60);
validate!(optt_var, optt_var::opttVarTest, "opttVar", 30);
validate!(
    pv_assign_stress,
    pv_assign_stress::pvAssignStressTest,
    "pvAssignStress",
    60
);
validate!(
    pv_assign_subst,
    pv_assign_subst::pvAssignSubstTest,
    "pvAssignSubst",
    30
);
validate!(pv_get_async, pv_get_async::pvGetAsyncTest, "pvGetAsync", 30);
validate!(
    pv_put_and_monitor,
    pv_put_and_monitor::pvPutAndMonitorTest,
    "pvPutAndMonitor",
    60
);
validate!(pv_put_async, pv_put_async::pvPutAsyncTest, "pvPutAsync", 60);
validate!(pv_sync_db, pv_sync_db::pvSyncDbTest, "pvSyncDb", 60);
validate!(
    pv_sync_no_db,
    pv_sync_no_db::pvSyncNoDbTest,
    "pvSyncNoDb",
    60
);
validate!(reassign, reassign::reassignTest, "reassign", 30);
validate!(
    safe_mode_not_assigned,
    safe_mode_not_assigned::safeModeNotAssignedTest,
    "safeModeNotAssigned",
    30
);
validate!(
    safe_monitor,
    safe_monitor::safeMonitorTest,
    "safeMonitor",
    30
);
validate!(stop, stop::stopTest, "stop", 30);
validate!(userfunc, userfunc::userfuncTest, "userfunc", 30);
validate!(userfunc_ef, userfunc_ef::userfuncEfTest, "userfuncEf", 30);

/// A program of `own/`, held to the TAP beside it.
macro_rules! own {
    ($case:ident, $module:ident :: $prog:ident, $stem:literal, $secs:literal) => {
        #[epics_base_rs::epics_test]
        async fn $case() {
            validate(
                &seq_validate::$module::$prog,
                "own",
                $stem,
                include_str!(concat!("../../own/", $stem, ".tap")),
                Duration::from_secs($secs),
            )
            .await;
        }
    };
}

own!(own_answer_here, own_answer::ownAnswerTest, "ownAnswer", 60);
own!(own_beat_here, own_beat::ownBeatTest, "ownBeat", 30);
own!(own_echo_here, own_echo::ownEchoTest, "ownEcho", 30);
own!(own_pause_here, own_pause::ownPauseTest, "ownPause", 30);
own!(
    own_pause_safe_here,
    own_pause_safe::ownPauseSafeTest,
    "ownPauseSafe",
    30
);
own!(
    own_put_poll_here,
    own_put_poll::ownPutPollTest,
    "ownPutPoll",
    30
);
own!(
    own_assign_monitor,
    assign_monitor::assignMonitorTest,
    "assignMonitor",
    30
);
own!(own_assign_req, assign_req::assignReqTest, "assignReq", 30);
own!(own_cond_first, cond_first::condFirstTest, "condFirst", 30);
own!(own_cond_text, cond_text::condTextTest, "condText", 30);
own!(
    own_flush_queue,
    flush_queue::flushQueueTest,
    "flushQueue",
    30
);
own!(own_for_scope, for_scope::forScopeTest, "forScope", 30);
own!(
    own_hidden_names,
    hidden_names::seqg_id_None,
    "hiddenNames",
    30
);
own!(
    own_init_foreign,
    init_foreign::initForeignTest,
    "initForeign",
    30
);
own!(own_init_rows, init_rows::initRowsTest, "initRows", 30);
own!(
    own_init_shapes,
    init_shapes::initShapesTest,
    "initShapes",
    30
);
own!(own_init_text, init_text::initTextTest, "initText", 30);
own!(
    own_member_cond,
    member_cond::memberCondTest,
    "memberCond",
    30
);
own!(own_null_const, null_const::nullConstTest, "nullConst", 30);
own!(own_null_name, null_name::nullNameTest, "nullName", 30);
own!(
    own_ptr_foreign,
    ptr_foreign::ptrForeignTest,
    "ptrForeign",
    30
);
own!(own_rust_names, rust_names::r#fn, "rustNames", 30);
own!(own_show_keeps, show_keeps::showKeepsTest, "showKeeps", 30);
own!(own_std_bool, std_bool::stdBoolTest, "stdBool", 30);
own!(own_sync_wait, sync_wait::syncWaitTest, "syncWait", 30);

/// `<stem>Ioc.t`: `seqMain -S -d <stem>.db` serves the database over CA, and
/// `seqMain -S -t`, with no database, runs the program against it.
#[cfg(tokio_backend)]
mod ioc {
    use super::*;

    use epics_base_rs::runtime::task::Reactor;
    use epics_ca_rs::calink::install_calink_resolver;
    use epics_ca_rs::server::CaServerBuilder;

    async fn validate_ioc<V: ProgramVars>(
        prog: &'static SeqProgram<V>,
        dir: &str,
        stem: &str,
        golden: &str,
        timeout: Duration,
    ) {
        let Some([port]) =
            named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
                vec![("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))]
            })
        else {
            return;
        };
        let ioc_db = ioc_init(dir, stem).await;
        let server = CaServerBuilder::serving(ioc_db, None, None)
            .port(port)
            .tcp_port(0)
            .build()
            .await
            .expect("the IOC's CA server");
        tokio::spawn(async move { server.run().await });

        // The program's process: no records, no `iocInit`, every name remote.
        let db = Arc::new(PvDatabase::new());
        install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
        db.mark_pini_done();
        seq(prog, "", 0, &db).expect("seq starts the program");
        check(stem, &wait_for_exit(stem, timeout).await, golden);
    }

    macro_rules! validate_ioc {
        ($case:ident, $module:ident :: $prog:ident, $stem:literal, $secs:literal) => {
            // Multi-thread, as `pvGetSync.db`'s `sub` blocks the server's
            // processing thread for a second.
            #[tokio::test(flavor = "multi_thread")]
            async fn $case() {
                validate_ioc(
                    &seq_validate::$module::$prog,
                    "validate",
                    $stem,
                    include_str!(concat!("../c/", $stem, ".tap")),
                    Duration::from_secs($secs),
                )
                .await;
            }
        };
    }

    validate_ioc!(array, array::arrayTest, "array", 30);
    validate_ioc!(bittypes, bittypes::bittypesTest, "bittypes", 30);
    validate_ioc!(evflag, evflag::evflagTest, "evflag", 60);
    validate_ioc!(
        monitor_evflag,
        monitor_evflag::monitorEvflagTest,
        "monitorEvflag",
        120
    );
    validate_ioc!(norace, norace::noraceTest, "norace", 60);
    validate_ioc!(
        pv_assign_stress,
        pv_assign_stress::pvAssignStressTest,
        "pvAssignStress",
        60
    );
    validate_ioc!(
        pv_assign_subst,
        pv_assign_subst::pvAssignSubstTest,
        "pvAssignSubst",
        30
    );
    // 100000 gets over CA, and 40000 puts and gets: C takes 9 and 8 s, rs
    // optimized 11 and 8 s, unoptimized near a minute.
    validate_ioc!(
        pv_get_async,
        pv_get_async::pvGetAsyncTest,
        "pvGetAsync",
        240
    );
    validate_ioc!(
        pv_get_complete,
        pv_get_complete::pvGetCompleteTest,
        "pvGetComplete",
        240
    );
    validate_ioc!(pv_get_sync, pv_get_sync::pvGetSyncTest, "pvGetSync", 30);
    validate_ioc!(
        pv_put_and_monitor,
        pv_put_and_monitor::pvPutAndMonitorTest,
        "pvPutAndMonitor",
        60
    );
    validate_ioc!(pv_put_async, pv_put_async::pvPutAsyncTest, "pvPutAsync", 60);
    validate_ioc!(pv_sync_db, pv_sync_db::pvSyncDbTest, "pvSyncDb", 60);
    validate_ioc!(reassign, reassign::reassignTest, "reassign", 30);

    macro_rules! own_ioc {
        ($name:ident, $module:ident :: $table:ident, $test:literal, $secs:literal) => {
            #[tokio::test(flavor = "multi_thread")]
            async fn $name() {
                validate_ioc(
                    &seq_validate::$module::$table,
                    "own",
                    $test,
                    include_str!(concat!("../../own/", $test, ".tap")),
                    Duration::from_secs($secs),
                )
                .await;
            }
        };
    }

    own_ioc!(own_own_answer, own_answer::ownAnswerTest, "ownAnswer", 60);
    own_ioc!(own_own_beat, own_beat::ownBeatTest, "ownBeat", 30);
    own_ioc!(own_own_echo, own_echo::ownEchoTest, "ownEcho", 30);
    own_ioc!(own_own_pause, own_pause::ownPauseTest, "ownPause", 30);
    own_ioc!(
        own_own_pause_safe,
        own_pause_safe::ownPauseSafeTest,
        "ownPauseSafe",
        30
    );
    own_ioc!(
        own_own_put_echo,
        own_put_echo::ownPutEchoTest,
        "ownPutEcho",
        30
    );
}
