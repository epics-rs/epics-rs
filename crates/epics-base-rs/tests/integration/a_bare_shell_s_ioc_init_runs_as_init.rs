//! C `iocBuild_2` runs `asInit` after `scanInit` (`iocInit.c:186-191`) in
//! every IOC, so a script that names its ACF and leaves the load to `iocInit`
//! serves with access security on. A bare shell — every `CaServerBuilder` and
//! `PvaServer` binary's — must load it into the cell its servers enforce,
//! which is its database's.
//!
//! Each case changes process-global IOC state, so each is its own process.

use std::io::Write;
use std::sync::Arc;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::access_security::{AccessLevel, AcfCell, parse_acf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocState, get_ioc_state};
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;

const ACF: &str =
    "UAG(ops) { alice }\nASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) { UAG(ops) } }\n";
const READ_ONLY: &str = "ASG(DEFAULT) { RULE(1, READ) }\n";

/// Run `lines` on a bare shell on `db`; give back whether each line
/// succeeded.
fn run(db: &Arc<PvDatabase>, lines: Vec<String>) -> Vec<bool> {
    let (bridge, db) = (BlockingBridge::capture(), db.clone());
    std::thread::spawn(move || {
        let shell = IocShell::new(db, bridge);
        lines
            .iter()
            .map(|line| matches!(shell.execute_line(line), Ok(CommandOutcome::Continue)))
            .collect()
    })
    .join()
    .unwrap()
}

fn acf_file(text: &str) -> tempfile::NamedTempFile {
    let file = tempfile::Builder::new().suffix(".acf").tempfile().unwrap();
    write!(file.as_file(), "{text}").unwrap();
    file
}

fn alice(cell: &AcfCell) -> AccessLevel {
    cell.load_full()
        .expect("a policy is loaded")
        .check_access("DEFAULT", "somehost", "alice")
}

#[epics_macros_rs::epics_test]
async fn ioc_init_loads_the_acf_the_script_named() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "iocInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    let policy = db
        .acf()
        .load_full()
        .expect("iocInit's asInit loaded the ACF");
    assert_eq!(
        policy.check_access("DEFAULT", "somehost", "bob"),
        AccessLevel::Read
    );
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
}

/// C `iocBuild_2` returns -1 on a failed `asInit`, so `iocInit` fails and the
/// IOC never reaches `iocBuilt`.
#[epics_macros_rs::epics_test]
async fn an_unreadable_acf_fails_ioc_init() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", dir.path().join("absent.acf").display()),
            "iocInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(db.acf().load_full().is_none());
    assert_eq!(get_ioc_state(), IocState::Building);
}

/// `iocInit` took C `asInitCommon`'s first call, so an ACF named after it is
/// refused (`asDbLib.c:130-134`).
#[epics_macros_rs::epics_test]
async fn an_acf_named_after_ioc_init_is_not_enabled() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            "iocInit".into(),
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true, false]);
    assert!(db.acf().load_full().is_none());
}

/// A policy loaded into the database's cell before `iocInit` is C's
/// `asActive` set before the first `asInit`, so a later one re-inits it
/// (`asDbLib.c:135-147`).
#[epics_macros_rs::epics_test]
async fn a_policy_loaded_before_ioc_init_is_re_inited() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    db.acf()
        .store(Some(Arc::new(parse_acf(READ_ONLY).unwrap())));
    let ok = run(
        &db,
        vec![
            "iocInit".into(),
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true, true]);
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
}

/// Another database's shell taking its own first `asInit` does not take
/// this IOC's: its `iocInit` still finds the loaded policy active and loads
/// the named file over it.
#[epics_macros_rs::epics_test]
async fn another_database_s_first_as_init_does_not_refuse_this_ioc() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let other = Arc::new(PvDatabase::new());
    assert_eq!(run(&other, vec!["asInit".into()]), [true]);
    let db = Arc::new(PvDatabase::new());
    db.acf()
        .store(Some(Arc::new(parse_acf(READ_ONLY).unwrap())));
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "iocInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
}

/// A cell cleared after its first `asInit` keeps access security on, as C's
/// `asActive` is set only by a load (`asLibRoutines.c:169`) and never
/// cleared, so a later `asInit` re-reads the file (`asDbLib.c:135-147`).
#[epics_macros_rs::epics_test]
async fn a_policy_cleared_after_as_init_is_re_inited_by_the_next() {
    let (first, second) = (acf_file(READ_ONLY), acf_file(ACF));
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", first.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    db.acf().store(None);
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
}

/// The file an IOC names is that IOC's, as C's `pacf` is (`asDbLib.c:39`):
/// another database's shell that named none takes C's silent never-enabled
/// first `asInit`.
#[epics_macros_rs::epics_test]
async fn another_database_s_first_as_init_does_not_load_this_ioc_s_file() {
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
    let other = Arc::new(PvDatabase::new());
    assert_eq!(run(&other, vec!["asInit".into()]), [true]);
    assert!(other.acf().load_full().is_none(), "the other named no file");
}

/// Another database's `asSetFilename` does not redirect this IOC's reload.
#[epics_macros_rs::epics_test]
async fn another_database_s_filename_does_not_redirect_this_ioc_s_reload() {
    let (own, others) = (acf_file(ACF), acf_file(READ_ONLY));
    let db = Arc::new(PvDatabase::new());
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", own.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    let other = Arc::new(PvDatabase::new());
    let ok = run(
        &other,
        vec![
            format!("asSetFilename {}", others.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(run(&db, vec!["asInit".into()]), [true]);
    assert_eq!(
        alice(db.acf()),
        AccessLevel::ReadWrite,
        "reloads its own file"
    );
}

/// A policy loaded and cleared before `iocInit` still set C's `asActive`, so
/// after `iocInit`'s no-file first `asInit` a later one re-inits.
#[epics_macros_rs::epics_test]
async fn a_policy_cleared_before_ioc_init_is_re_inited_after_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    db.acf()
        .store(Some(Arc::new(parse_acf(READ_ONLY).unwrap())));
    db.acf().store(None);
    let ok = run(
        &db,
        vec![
            "iocInit".into(),
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true, true]);
    assert_eq!(alice(db.acf()), AccessLevel::ReadWrite);
}

/// A clear of a cell that never held a policy turns nothing on: C's
/// `asActive` is set only by a load.
#[epics_macros_rs::epics_test]
async fn a_clear_of_a_cell_that_never_held_a_policy_does_not_turn_it_on() {
    let file = acf_file(ACF);
    let db = Arc::new(PvDatabase::new());
    assert_eq!(run(&db, vec!["asInit".into()]), [true]);
    db.acf().store(None);
    let ok = run(
        &db,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(db.acf().load_full().is_none());
}
