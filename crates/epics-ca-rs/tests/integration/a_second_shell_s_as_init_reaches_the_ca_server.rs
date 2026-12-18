//! Every shell on an IOC's database administers the policy cell that IOC's
//! CA server enforces, so an `asInit` in a second shell — not the one the
//! IOC was built from — reaches a connected client as an ACCESS_RIGHTS
//! change.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::io::Write;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::{CommandOutcome, escape_arg};
use epics_ca_rs::client::{CaChannel, CaClient};
use epics_ca_rs::server::CaServerBuilder;

fn acf_file(text: &str) -> tempfile::NamedTempFile {
    let file = tempfile::Builder::new().suffix(".acf").tempfile().unwrap();
    write!(file.as_file(), "{text}").unwrap();
    file
}

/// Run `lines` on a new shell on `db`; give back whether each succeeded.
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

/// The client's cached write bit, which only an ACCESS_RIGHTS frame moves.
async fn await_write_bit(ch: &CaChannel, want: bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while ch.info().await.expect("channel info").access_rights.write != want {
        assert!(
            std::time::Instant::now() < deadline,
            "no CA_PROTO_ACCESS_RIGHTS carrying write={want}"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

/// In a process of its own: `build_ioc` is the process's one `iocBuild`.
#[tokio::test(flavor = "multi_thread")]
async fn a_second_shell_s_as_init_reaches_the_ca_server() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let writable = acf_file("ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE) }\n");
    let read_only = acf_file("ASG(DEFAULT) { RULE(1, READ) }\n");
    let ioc = IocBuilder::new()
        .db_string(r#"record(ai, "X") {}"#, &std::collections::HashMap::new())
        .expect("load db")
        .as_set_filename(&writable.path().display().to_string())
        .build_ioc()
        .await
        .expect("build");
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await, "iocRun");
    let server = CaServerBuilder::serving(db.clone(), None, None)
        .port(port)
        .tcp_port(0)
        .build()
        .await
        .expect("the IOC's CA server");
    tokio::spawn(async move { server.run().await });

    let client = CaClient::new().await.expect("client");
    let x = client.create_channel("X");
    x.wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("X connects");
    await_write_bit(&x, true).await;

    let ok = run(
        &db,
        vec![
            format!(
                "asSetFilename {}",
                escape_arg(read_only.path().to_str().unwrap())
            ),
            "asInit".into(),
        ],
    );
    assert_eq!(ok, [true, true]);
    await_write_bit(&x, false).await;
}
