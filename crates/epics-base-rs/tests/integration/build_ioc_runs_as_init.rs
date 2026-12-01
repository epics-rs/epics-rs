//! C `iocBuild_2` runs `asInit` after `scanInit` (`iocInit.c:186-191`), so
//! an `IocBuilder` IOC loads the ACF named before its build into its
//! database's policy cell, the one its servers enforce, and a shell `asInit`
//! after the build is C's re-init of that cell (`asDbLib.c:129-148`).
//!
//! Each case changes process-global IOC state, so each is its own process.

use std::io::Write;
use std::sync::Arc;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::access_security::{AccessLevel, AcfCell, parse_acf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocState, get_ioc_state};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;

const ACF: &str =
    "UAG(ops) { alice }\nASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) { UAG(ops) } }\n";
const READ_ONLY: &str = "ASG(DEFAULT) { RULE(1, READ) }\n";

fn acf_file(text: &str) -> tempfile::NamedTempFile {
    let file = tempfile::Builder::new().suffix(".acf").tempfile().unwrap();
    write!(file.as_file(), "{text}").unwrap();
    file
}

/// Run `lines` on a shell on `db`; give back whether each line succeeded.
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

fn alice(cell: &AcfCell) -> AccessLevel {
    cell.load_full()
        .expect("a policy is loaded")
        .check_access("DEFAULT", "somehost", "alice")
}

#[epics_macros_rs::epics_test]
async fn build_ioc_loads_the_acf_named_before_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let ioc = IocBuilder::new()
        .as_set_filename(&file.path().display().to_string())
        .build_ioc()
        .await
        .expect("asInit loaded the ACF");
    let policy = ioc
        .database()
        .acf()
        .load_full()
        .expect("the build's asInit loaded it");
    assert_eq!(
        policy.check_access("DEFAULT", "somehost", "bob"),
        AccessLevel::Read
    );
    assert_eq!(alice(ioc.database().acf()), AccessLevel::ReadWrite);
}

/// C `iocBuild_2` returns -1 on a failed `asInit`: the IOC stays in
/// `iocBuilding` and its servers are never initialised.
#[epics_macros_rs::epics_test]
async fn an_unreadable_acf_fails_build_ioc() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let dir = tempfile::tempdir().unwrap();
    let Err(err) = IocBuilder::new()
        .as_set_filename(&dir.path().join("absent.acf").display().to_string())
        .build_ioc()
        .await
    else {
        panic!("a failed asInit must fail the build");
    };
    assert_eq!(err.to_string(), "invalid value: iocBuild: asInit Failed.");
    assert_eq!(get_ioc_state(), IocState::Building);
}

/// The build took C `asInitCommon`'s first call with no file, so an ACF the
/// shell names after it is refused (`asDbLib.c:130-134`) — the cell the
/// servers enforce stays empty.
#[epics_macros_rs::epics_test]
async fn an_acf_named_after_build_ioc_is_not_enabled() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let ioc = IocBuilder::new().build_ioc().await.unwrap();
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(ioc.database().acf().load_full().is_none());
}

/// Access security the build turned on is re-initialised by a later
/// `asInit` (`asDbLib.c:135-147`), in the cell the servers enforce.
#[epics_macros_rs::epics_test]
async fn a_shell_as_init_reloads_the_build_s_cell() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (first, second) = (acf_file(ACF), acf_file(READ_ONLY));
    let ioc = IocBuilder::new()
        .as_set_filename(&first.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    assert_eq!(alice(ioc.database().acf()), AccessLevel::ReadWrite);
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(ioc.database().acf()), AccessLevel::Read);
}

/// A policy loaded into the IOC's cell after a build that named no file is
/// a load outside `asInit` (`CaServer::reload_acf_from`, POST /reload-acf),
/// which turns access security on as C's `asInitialize` does
/// (`asLibRoutines.c:169`), so a later `asInit` re-inits it.
#[epics_macros_rs::epics_test]
async fn a_policy_loaded_after_the_build_is_re_inited() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let ioc = IocBuilder::new().build_ioc().await.unwrap();
    let cell = ioc.database().acf();
    cell.install_async(parse_acf(READ_ONLY).unwrap()).await;
    assert_eq!(alice(cell), AccessLevel::Read);
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(cell), AccessLevel::ReadWrite);
}

/// Whether `asInit` is refused is the IOC's own cell's state: a policy in
/// another database's cell does not turn this IOC's access security on.
#[epics_macros_rs::epics_test]
async fn a_loaded_policy_on_another_database_does_not_re_init_an_ioc_that_never_turned_on() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let ioc = IocBuilder::new().build_ioc().await.unwrap();
    let other = Arc::new(PvDatabase::new());
    other
        .acf()
        .store(Some(Arc::new(parse_acf(READ_ONLY).unwrap())));
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(ioc.database().acf().load_full().is_none());
    assert_eq!(alice(other.acf()), AccessLevel::Read);
}

/// The converse: another database whose access security is off does not
/// refuse an IOC whose build turned it on, nor does that IOC's re-init turn
/// the other database's on.
#[epics_macros_rs::epics_test]
async fn another_database_s_refused_cell_does_not_refuse_an_ioc_that_turned_on() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (first, second) = (acf_file(ACF), acf_file(READ_ONLY));
    let other = Arc::new(PvDatabase::new());
    assert_eq!(run(&other, vec!["asInit".into()]), [true]);
    let ioc = IocBuilder::new()
        .as_set_filename(&first.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(ioc.database().acf()), AccessLevel::Read);
    assert_eq!(run(&other, vec!["asInit".into()]), [false]);
    assert!(other.acf().load_full().is_none());
}

/// Another database's first `asInit`, on a cell holding a policy, does not
/// take this IOC's first call: the build still loads the file it names.
#[epics_macros_rs::epics_test]
async fn another_database_s_first_as_init_leaves_the_build_s_first() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let other = Arc::new(PvDatabase::new());
    other
        .acf()
        .store(Some(Arc::new(parse_acf(READ_ONLY).unwrap())));
    assert_eq!(run(&other, vec!["asInit".into()]), [true]);
    let ioc = IocBuilder::new()
        .as_set_filename(&file.path().display().to_string())
        .build_ioc()
        .await
        .expect("the build's asInit is this IOC's first");
    assert_eq!(alice(ioc.database().acf()), AccessLevel::ReadWrite);
    assert_eq!(alice(other.acf()), AccessLevel::Read);
}

/// The file a builder names is the file of the database it fills: another
/// database's shell that named none takes C's silent never-enabled first
/// `asInit`.
#[epics_macros_rs::epics_test]
async fn build_ioc_s_file_is_not_another_database_s() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let file = acf_file(ACF);
    let ioc = IocBuilder::new()
        .as_set_filename(&file.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    assert_eq!(alice(ioc.database().acf()), AccessLevel::ReadWrite);
    let other = Arc::new(PvDatabase::new());
    assert_eq!(run(&other, vec!["asInit".into()]), [true]);
    assert!(other.acf().load_full().is_none(), "the other named no file");
}

/// A second shell on the IOC's database administers the cell the IOC's
/// servers enforce, so its `asInit` reaches them.
#[epics_macros_rs::epics_test]
async fn a_second_shell_s_as_init_reaches_the_ioc_s_servers() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (first, second) = (acf_file(ACF), acf_file(READ_ONLY));
    let ioc = IocBuilder::new()
        .as_set_filename(&first.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    // What every server of this database gates on.
    let served = ioc.database().acf().clone();
    assert_eq!(alice(&served), AccessLevel::ReadWrite);
    let ok = run(
        ioc.database(),
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(&served), AccessLevel::Read);
}
