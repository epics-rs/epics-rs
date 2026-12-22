//! `pvxsi` prints pvxs `target_information` (`ioc/iochooks.cpp:210-214`,
//! `:477`), which `pvinfo -D` prints too, from the startup script as from the
//! prompt.
//!
//! The IOC ends in the iocsh REPL, so it runs in a child (this binary re-run
//! on [`ioc_child`]) whose piped stdin types the command.
#![cfg(feature = "client")]

use std::io::Write;
use std::process::{Command, Output, Stdio};

const CHILD: &str = "PVXSI_CHILD_STCMD";

/// Loopback only, no beacons, every port from the kernel.
const PVAS_ENV: [(&str, &str); 6] = [
    ("EPICS_PVAS_INTF_ADDR_LIST", "127.0.0.1"),
    ("EPICS_PVAS_AUTO_BEACON_ADDR_LIST", "NO"),
    ("EPICS_PVAS_BEACON_ADDR_LIST", ""),
    ("EPICS_PVAS_SERVER_PORT", "0"),
    ("EPICS_PVAS_BROADCAST_PORT", "0"),
    ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
];

/// The child half; a no-op but in the child.
#[test]
fn ioc_child() {
    if !own_process::is_child() {
        return;
    }
    let stcmd = std::env::var(CHILD).expect(CHILD);
    epics_base_rs::runtime::task::test_block_on(epics_pva_rs::server::run_pva_ioc_app(
        epics_base_rs::server::ioc_app::IocApplication::new()
            .port(0)
            .startup_script(&stcmd),
    ))
    .expect("the IOC runs");
}

/// An IOC whose script is `script` and that is typed `input`.
fn run_ioc(script: &str, input: &[u8]) -> Output {
    let dir = tempfile::tempdir().unwrap();
    let stcmd = dir.path().join("st.cmd");
    std::fs::write(&stcmd, script).unwrap();
    let mut child = own_process::Child::new("pvxsi_prints_the_host_report::ioc_child");
    child
        .command()
        .env(CHILD, &stcmd)
        .envs(PVAS_ENV)
        .stdin(Stdio::piped());
    let mut child = child.spawn();
    let mut stdin = child.process().stdin.take().unwrap();
    let _ = stdin.write_all(input);
    drop(stdin);
    child.wait_with_output()
}

/// `pvinfo-rs -D` under the IOC's environment.
fn pvinfo_d() -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_pvinfo-rs"))
        .arg("-D")
        .envs(PVAS_ENV)
        .output()
        .unwrap();
    assert!(out.status.success(), "{out:?}");
    String::from_utf8(out.stdout).unwrap()
}

fn report_count(out: &Output) -> usize {
    let stdout = String::from_utf8_lossy(&out.stdout);
    stdout.matches(&pvinfo_d()).count()
}

#[test]
fn the_script_and_the_prompt_print_what_pvinfo_d_prints() {
    let script = run_ioc("pvxsi\niocInit\n", b"exit\n");
    assert_eq!(report_count(&script), 1, "{script:?}");
    let prompt = run_ioc("iocInit\n", b"pvxsi\nexit\n");
    assert_eq!(report_count(&prompt), 1, "{prompt:?}");
}

/// pvxs's `Config::fromEnv` throws there: the captured report is lost, the
/// `what()` printed (`ioc/iochooks.cpp:55-58`), the line failed.
#[test]
fn a_bad_server_interface_prints_its_error_only() {
    let out = run_ioc(
        "iocInit\nepicsEnvSet EPICS_PVAS_INTF_ADDR_LIST nonsense!\non error break\npvxsi\necho after\n",
        b"exit\n",
    );
    let stderr = String::from_utf8_lossy(&out.stderr);
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(
        stderr.lines().any(|l| l.starts_with("Error: ")),
        "{stderr}\n{stdout}"
    );
    assert!(!stdout.contains("Toolchain"), "{stdout}");
    assert!(!stdout.lines().any(|l| l == "after"), "{stdout}");
}
