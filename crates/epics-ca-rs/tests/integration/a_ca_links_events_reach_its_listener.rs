//! Who listens to a network CA link hears the events its reads are served
//! from (C `dbCaAddLinkCallback`'s monitor, `dbCa.c:989-990`).

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::database::{LinkRef, LinkSet};
use epics_base_rs::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::CaLinkResolver;
use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::server::CaServer;

const PV: &str = "RMT:HEARD";

#[tokio::test(flavor = "multi_thread")]
async fn a_ca_links_events_reach_its_listener() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv(PV, EpicsValue::Double(1.0))
        .build()
        .await
        .expect("CA server");
    tokio::spawn(async move { server.run().await });
    let client = Arc::new(
        CaClient::new_with_config(CaClientConfig::default())
            .await
            .expect("CA client"),
    );
    let resolver = CaLinkResolver::with_client(client.clone());
    let open = OpenLatch::ca(LinkProcessPolicy::NoProcess, LinkFieldType::In);
    let link = LinkRef::new(PV.as_bytes(), &open);
    let (tell, mut told) = mpsc::unbounded_channel();
    open.events().listen(Box::new(move |event| {
        let _ = tell.send(event.value.to_f64());
    }));
    let mut told = async || {
        tokio::time::timeout(fact_budget::FACT_BUDGET, told.recv())
            .await
            .expect("an event")
            .flatten()
    };
    LinkSet::connect_link(&resolver, link, None).await;
    assert_eq!(told().await, Some(1.0));

    let other = client.create_channel(PV);
    other
        .wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connects");
    other
        .put_with_timeout(&EpicsValue::Double(2.0), fact_budget::FACT_BUDGET)
        .await
        .expect("put");
    assert_eq!(told().await, Some(2.0));
    assert_eq!(
        resolver.get_cached_value(link),
        Some(EpicsValue::Double(2.0))
    );
}
