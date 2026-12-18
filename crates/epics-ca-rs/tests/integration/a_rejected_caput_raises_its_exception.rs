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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_rejected_caput_raises_its_exception_before_it_returns() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .record(PV, LongoutRecord::new(200))
        .build()
        .await
        .expect("build CA server");
    let _h = tokio::spawn(async move { server.run().await });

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
