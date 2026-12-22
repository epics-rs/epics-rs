//! A gateway whose environment asks for TLS that its server cannot serve says
//! why and exits 1, instead of refusing or misleading every client:
//! `disable_plaintext=true` without a keychain, and a keychain that does not
//! load. `pva-gateway-rs -C` says the same as the startup it stands for.
#![cfg(all(feature = "dual-gateway-bin", tokio_backend))]

use std::io::Read;
use std::process::Stdio;
use std::sync::mpsc;

use fact_budget::FACT_BUDGET;

const PVA_GATEWAY: &str = env!("CARGO_BIN_EXE_pva-gateway-rs");
const DUAL_GATEWAY: &str = env!("CARGO_BIN_EXE_dual-gateway-rs");

const FLAGS: &[&str] = &["--bind", "127.0.0.1", "--tcp-port", "0", "--udp-port", "0"];
const DUAL_FLAGS: &[&str] = &[
    "--no-ca",
    "--pva-bind",
    "127.0.0.1",
    "--pva-tcp-port",
    "0",
    "--pva-udp-port",
    "0",
];

/// What `exe` printed by the time it exited with status 1. One that serves
/// instead never exits, and is killed.
fn refusal(exe: &str, args: &[&str], env: &[(&str, &str)]) -> String {
    let (mut console, out) = std::io::pipe().unwrap();
    let mut command = own_process::command(exe);
    command
        .args(args)
        .envs(env.iter().copied())
        .stdin(Stdio::null())
        .stdout(out.try_clone().unwrap())
        .stderr(out);
    let mut child = command.spawn().unwrap();
    drop(command);
    let (done, printed) = mpsc::channel();
    std::thread::spawn(move || {
        let mut text = String::new();
        console.read_to_string(&mut text).unwrap();
        let _ = done.send(text);
    });
    let text = printed.recv_timeout(FACT_BUDGET);
    if text.is_err() {
        child.kill().unwrap();
    }
    let status = child.wait().unwrap();
    let text = text.unwrap_or_else(|_| panic!("{exe} {args:?} serves"));
    assert_eq!(status.code(), Some(1), "{exe} {args:?}: {text}");
    text
}

#[test]
fn a_gateway_that_cannot_serve_its_tls_does_not_start() {
    let dir = tempfile::tempdir().unwrap();
    let config = dir.path().join("gw.json");
    std::fs::write(
        &config,
        r#"{"version":1,"clients":[{"name":"c","provider":"pva"}],
            "servers":[{"name":"s","clients":["c"],"interface":"127.0.0.1",
                        "serverport":0,"bcastport":0}]}"#,
    )
    .unwrap();
    let config = config.to_str().unwrap();
    let missing = dir.path().join("server.p12");
    let missing = missing.to_str().unwrap();

    for (env, reason) in [
        (
            ("EPICS_PVAS_TLS_OPTIONS", "disable_plaintext=true"),
            "disable_plaintext=true refuses every client without TLS",
        ),
        (("EPICS_PVAS_TLS_KEYCHAIN", missing), missing),
    ] {
        let startup = refusal(PVA_GATEWAY, &[config], &[env]);
        assert!(
            startup.contains("server 's': TLS configuration: "),
            "{startup}"
        );
        assert!(startup.contains(reason), "{startup}");
        assert_eq!(refusal(PVA_GATEWAY, &["-C", config], &[env]), startup);

        for (exe, flags) in [(PVA_GATEWAY, FLAGS), (DUAL_GATEWAY, DUAL_FLAGS)] {
            let console = refusal(exe, flags, &[env]);
            assert!(console.contains("TLS configuration: "), "{exe}: {console}");
            assert!(console.contains(reason), "{exe}: {console}");
        }
    }
}
