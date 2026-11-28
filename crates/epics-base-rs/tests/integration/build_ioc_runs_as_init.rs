//! C `iocBuild_2` runs `asInit` after `scanInit` (`iocInit.c:186-191`), so
//! an `IocBuilder` IOC loads the ACF named before its build into the policy
//! cell `BareIoc::acf` hands its servers, and a shell `asInit` after the
//! build is C's re-init of that cell (`asDbLib.c:129-148`).
//!
//! Each case changes process-global IOC state, so each is its own process.

use std::io::Write;
use std::sync::Arc;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::access_security::{AccessLevel, AcfCell, new_acf_cell, parse_acf};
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

/// Run `lines` on a shell administering the IOC's `cell`; give back whether
/// each line succeeded.
fn run(db: &Arc<PvDatabase>, cell: &AcfCell, lines: Vec<String>) -> Vec<bool> {
    let (bridge, db, cell) = (BlockingBridge::capture(), db.clone(), cell.clone());
    std::thread::spawn(move || {
        let shell = IocShell::new_with_acf(db, bridge, cell);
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
    let file = acf_file(ACF);
    let ioc = IocBuilder::new()
        .as_set_filename(&file.path().display().to_string())
        .build_ioc()
        .await
        .expect("asInit loaded the ACF");
    let policy = ioc.acf().load_full().expect("the build's asInit loaded it");
    assert_eq!(
        policy.check_access("DEFAULT", "somehost", "bob"),
        AccessLevel::Read
    );
    assert_eq!(alice(ioc.acf()), AccessLevel::ReadWrite);
}

/// C `iocBuild_2` returns -1 on a failed `asInit`: the IOC stays in
/// `iocBuilding` and its servers are never initialised.
#[epics_macros_rs::epics_test]
async fn an_unreadable_acf_fails_build_ioc() {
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
    let file = acf_file(ACF);
    let ioc = IocBuilder::new().build_ioc().await.unwrap();
    let ok = run(
        ioc.database(),
        ioc.acf(),
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(ioc.acf().load().is_none());
}

/// Access security the build turned on is re-initialised by a later
/// `asInit` (`asDbLib.c:135-147`), in the cell the servers enforce.
#[epics_macros_rs::epics_test]
async fn a_shell_as_init_reloads_the_build_s_cell() {
    let (first, second) = (acf_file(ACF), acf_file(READ_ONLY));
    let ioc = IocBuilder::new()
        .as_set_filename(&first.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    assert_eq!(alice(ioc.acf()), AccessLevel::ReadWrite);
    let ok = run(
        ioc.database(),
        ioc.acf(),
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    assert_eq!(alice(ioc.acf()), AccessLevel::Read);
}

/// C's `firstTime` and `asActive` belong to the process, so a shell on a
/// cell of its own after a build that turned nothing on is refused, though
/// its cell holds a policy.
#[epics_macros_rs::epics_test]
async fn a_shell_s_own_loaded_cell_does_not_re_init_an_ioc_that_never_turned_on() {
    let file = acf_file(ACF);
    let ioc = IocBuilder::new().build_ioc().await.unwrap();
    let own = new_acf_cell(Some(parse_acf(READ_ONLY).unwrap()));
    let ok = run(
        ioc.database(),
        &own,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert_eq!(alice(&own), AccessLevel::Read);
}

/// The converse boundary: access security the build turned on is not
/// refused by a shell whose own cell is empty.
#[epics_macros_rs::epics_test]
async fn a_shell_s_own_empty_cell_re_inits_an_ioc_that_turned_on() {
    let (first, second) = (acf_file(ACF), acf_file(READ_ONLY));
    let ioc = IocBuilder::new()
        .as_set_filename(&first.path().display().to_string())
        .build_ioc()
        .await
        .unwrap();
    let ok = run(
        ioc.database(),
        &new_acf_cell(None),
        vec![
            format!("asSetFilename {}", second.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
}
