//! `CaClient::caput` keeps its channel through a readback, as the C `caput`
//! tool reads back before it exits (`caput.c:579-583`), so a write the
//! server rejects reaches the exception handler before `caput` returns:
//! libca raises a plain write's exception only for a channel the client
//! still has (`cac.cpp:1050-1060`).

#![cfg(tokio_backend)]
#![cfg(all(feature = "client-core", not(epics_embedded_target)))]

use std::sync::{Arc, Mutex};

use epics_base_rs::server::records::longout::LongoutRecord;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::server::CaServer;

const PV: &str = "CAPUT:LO";

/// SAFETY: the process reads its environment only through `std::env`.
fn point_client_at(port: u16) {
    unsafe {
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"));
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
        own_process::set_in_own_process("EPICS_CA_SERVER_PORT", port.to_string());
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_rejected_caput_raises_its_exception_before_it_returns() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let server = CaServer::builder()
        .port(0)
        .record(PV, LongoutRecord::new(200))
        .build()
        .await
        .expect("build CA server");
    let port = server.udp_port();
    let _h = tokio::spawn(async move { server.run().await });

    point_client_at(port);
    let client = CaClient::new().await.expect("client");
    let raised = Arc::new(Mutex::new(Vec::new()));
    client.set_exception_handler({
        let raised = raised.clone();
        move |exc| {
            let pv = exc.pv_name.as_ref().map(|pv| pv.as_bytes().to_vec());
            raised.lock().unwrap().push(pv);
        }
    });
    // A write to a read-only field: the put the in-process server refuses.
    let field = format!("{PV}.RTYP");
    client.caput(&field, "foo").await.expect("caput");
    assert_eq!(*raised.lock().unwrap(), [Some(field.into_bytes())]);
}
