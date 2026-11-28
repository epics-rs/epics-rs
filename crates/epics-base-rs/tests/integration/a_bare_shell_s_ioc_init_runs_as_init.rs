//! C `iocBuild_2` runs `asInit` after `scanInit` (`iocInit.c:186-191`) in
//! every IOC, so a script that names its ACF and leaves the load to `iocInit`
//! serves with access security on. A bare shell — every `CaServerBuilder` and
//! `PvaServer` binary's — must load it into the cell its servers enforce.
//!
//! Each case changes process-global IOC state, so each is its own process.

use std::io::Write;
use std::sync::Arc;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::access_security::{AccessLevel, AcfCell, new_acf_cell};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocState, get_ioc_state};
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;

const ACF: &str =
    "UAG(ops) { alice }\nASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) { UAG(ops) } }\n";

/// Run `lines` on a bare shell administering `cell`; give back whether each
/// line succeeded.
fn run(cell: &AcfCell, lines: Vec<String>) -> Vec<bool> {
    let (bridge, cell) = (BlockingBridge::capture(), cell.clone());
    std::thread::spawn(move || {
        let shell = IocShell::new_with_acf(Arc::new(PvDatabase::new()), bridge, cell);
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

#[epics_macros_rs::epics_test]
async fn ioc_init_loads_the_acf_the_script_named() {
    let file = acf_file(ACF);
    let cell = new_acf_cell(None);
    let ok = run(
        &cell,
        vec![
            format!("asSetFilename {}", file.path().display()),
            "iocInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    let policy = cell.load_full().expect("iocInit's asInit loaded the ACF");
    assert_eq!(
        policy.check_access("DEFAULT", "somehost", "bob"),
        AccessLevel::Read
    );
    assert_eq!(
        policy.check_access("DEFAULT", "somehost", "alice"),
        AccessLevel::ReadWrite
    );
}

/// C `iocBuild_2` returns -1 on a failed `asInit`, so `iocInit` fails and the
/// IOC never reaches `iocBuilt`.
#[epics_macros_rs::epics_test]
async fn an_unreadable_acf_fails_ioc_init() {
    let dir = tempfile::tempdir().unwrap();
    let cell = new_acf_cell(None);
    let ok = run(
        &cell,
        vec![
            format!("asSetFilename {}", dir.path().join("absent.acf").display()),
            "iocInit".into(),
        ],
    );
    assert_eq!(ok, [true, false]);
    assert!(cell.load().is_none());
    assert_eq!(get_ioc_state(), IocState::Building);
}

/// `iocInit` took C `asInitCommon`'s first call, so an ACF named after it is
/// refused (`asDbLib.c:130-134`).
#[epics_macros_rs::epics_test]
async fn an_acf_named_after_ioc_init_is_not_enabled() {
    let file = acf_file(ACF);
    let cell = new_acf_cell(None);
    let ok = run(
        &cell,
        vec![
            "iocInit".into(),
            format!("asSetFilename {}", file.path().display()),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true, false]);
    assert!(cell.load().is_none());
}
