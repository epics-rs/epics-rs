//! Everything after `caput`'s PV name is a value, whatever it begins with:
//! `caput.c:286` sets `POSIXLY_CORRECT`, so getopt stops at the name.

#![cfg(tokio_backend)]

use epics_base_rs::server::records::stringout::StringoutRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::server::CaServer;
use serial_test::serial;

const PV: &str = "TRAIL:SO";

async fn caput(port: u16, args: &[&str]) -> (String, String, i32) {
    let args: Vec<String> = args.iter().map(|s| s.to_string()).collect();
    let out = tokio::task::spawn_blocking(move || {
        own_process::command(env!("CARGO_BIN_EXE_caput-rs"))
            .args(&args)
            .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
            .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
            .env("EPICS_CA_SERVER_PORT", port.to_string())
            .env(
                "EPICS_CLI_TIMEOUT",
                fact_budget::FACT_BUDGET.as_secs().to_string(),
            )
            .output()
            .expect("spawn caput-rs")
    })
    .await
    .expect("caput-rs child joined");
    (
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        out.status.code().unwrap_or(-1),
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[serial]
async fn every_argument_after_the_pv_name_is_a_value() {
    let server = CaServer::builder()
        .port(0)
        .record(PV, StringoutRecord::new(""))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    let server = std::sync::Arc::new(server);
    let running = server.clone();
    tokio::spawn(async move { running.run().await });

    for values in [
        &["-a"][..],
        &["-S"],
        &["-c"],
        &["-l"],
        &["-s"],
        &["-h"],
        &["--help"],
        &["-V"],
        &["-nan"],
        &["-w5"],
        &["-w", "5"],
        &["-c", "5"],
        &["--"],
        &["--", "-5"],
        &["-5"],
    ] {
        let want = values.join(" ");
        let (out, err, code) = caput(port, &[&["-t", PV], values].concat()).await;
        assert_eq!(
            (out.as_str(), err.as_str(), code),
            (format!("{want}\n").as_str(), "", 0),
            "caput -t {PV} {want}"
        );
        assert_eq!(
            server.get(PV).await.expect("read back"),
            EpicsValue::String(want.as_str().into()),
            "caput -t {PV} {want}"
        );
    }

    // An option before the name is still an option.
    let (out, _, code) = caput(port, &["-t", "--", PV, "-a"]).await;
    assert_eq!((out.as_str(), code), ("-a\n", 0));
    let (out, _, code) = caput(port, &["-a", "-t", PV, "1", "-S"]).await;
    assert_eq!((out.as_str(), code), ("-S\n", 0));
}
