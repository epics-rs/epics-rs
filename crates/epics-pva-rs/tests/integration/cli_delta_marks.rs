//! `pvget-rs` prints the fields the server marked in its reply, as `pvxget
//! -F delta` (datafmt.cpp:17-120) and `pvget -M raw` (pvget.cpp:85-93) do.
#![cfg(all(feature = "client", tokio_backend))]

use std::net::SocketAddr;
use std::sync::Arc;

use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::{ScalarType, Value};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

fn get(server: SocketAddr, options: &[&str]) -> String {
    let out = own_process::command(env!("CARGO_BIN_EXE_pvget-rs"))
        .args(["-w", &fact_budget::FACT_BUDGET.as_secs().to_string()])
        .args(options)
        .arg("MARKS:X")
        .env("EPICS_PVA_NAME_SERVERS", server.to_string())
        .env("EPICS_PVA_ADDR_LIST", "")
        .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
        .output()
        .expect("run pvget-rs");
    assert_eq!(out.status.code(), Some(0), "{out:?}");
    String::from_utf8(out.stdout).expect("text output")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvget_prints_only_the_fields_the_server_marked() {
    let mut value = Value::create_from(NTScalar::new(ScalarType::Double).build());
    value.set("value", 1.5).unwrap();
    value.set("alarm.severity", 2).unwrap();
    let pv = SharedPV::build_mailbox();
    pv.open_value(value).unwrap();
    let source = SharedSource::new();
    source.add("MARKS:X", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let addr = server.tcp_addr();

    tokio::task::spawn_blocking(move || {
        let delta = "MARKS:X\n    value double = 1.5\n    alarm.severity int32_t = 2\n";
        assert_eq!(get(addr, &["-F", "delta"]), delta);
        assert_eq!(
            get(addr, &["-F", "delta", "-r", "field(value,alarm)"]),
            delta
        );

        let raw = get(addr, &["-M", "raw"]);
        assert!(raw.contains("int severity 2"), "{raw}");
        assert!(!raw.contains("timeStamp"), "{raw}");
        assert!(!raw.contains("message"), "{raw}");
    })
    .await
    .expect("the tool ran");
}
