//! `-F=` is the separator `=`: `getopt` gives an option whatever follows its
//! letter, where clap drops one leading `=`.

#![cfg(tokio_backend)]

use epics_base_rs::server::records::ao::AoRecord;
use epics_ca_rs::server::CaServer;
use serial_test::serial;

const PV: &str = "EQ:AO";

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[serial]
async fn an_equals_sign_is_a_field_separator() {
    let server = CaServer::builder()
        .port(0)
        .record(PV, AoRecord::new(5.0))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    tokio::spawn(async move { server.run().await });

    for (bin, args, want) in [
        (
            env!("CARGO_BIN_EXE_caget-rs"),
            &["-F=", PV][..],
            "EQ:AO=5\n",
        ),
        (env!("CARGO_BIN_EXE_caget-rs"), &["-F==", PV], "EQ:AO=5\n"),
        (
            env!("CARGO_BIN_EXE_caget-rs"),
            &["-F", "=", PV],
            "EQ:AO=5\n",
        ),
        (
            env!("CARGO_BIN_EXE_caput-rs"),
            &["-F=", PV, "5"],
            "Old : EQ:AO=5\nNew : EQ:AO=5\n",
        ),
    ] {
        let out = tokio::task::spawn_blocking(move || {
            own_process::command(bin)
                .args(args)
                .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
                .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
                .env("EPICS_CA_SERVER_PORT", port.to_string())
                .env(
                    "EPICS_CLI_TIMEOUT",
                    fact_budget::FACT_BUDGET.as_secs().to_string(),
                )
                .output()
                .expect("spawn the CA tool")
        })
        .await
        .expect("child joined");
        assert_eq!(String::from_utf8_lossy(&out.stdout), want, "{bin} {args:?}");
    }
}

#[test]
fn a_timeout_that_begins_with_an_equals_sign_warns() {
    for bin in [
        env!("CARGO_BIN_EXE_caget-rs"),
        env!("CARGO_BIN_EXE_camonitor-rs"),
        env!("CARGO_BIN_EXE_caput-rs"),
        env!("CARGO_BIN_EXE_cainfo-rs"),
    ] {
        let out = own_process::command(bin)
            .args(["-w=1", "-h"])
            .output()
            .expect("spawn the CA tool");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.starts_with("'=1' is not a valid timeout value"),
            "{bin}: {stderr}"
        );
    }
}
