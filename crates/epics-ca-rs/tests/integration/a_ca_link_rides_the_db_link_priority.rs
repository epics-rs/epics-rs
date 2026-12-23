//! C opens a database's CA links at `CA_PRIORITY_DB_LINKS` (`dbCa.c:1208`,
//! 80 in `cadef.h:418`), which puts them on another circuit than a default
//! channel to the same server.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::sync::Arc;

use epics_base_rs::server::database::{LinkRef, LinkSet};
use epics_base_rs::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::CaLinkResolver;
use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::server::CaServer;

const PV: &str = "RMT:IN";

#[tokio::test(flavor = "multi_thread")]
async fn a_ca_link_rides_the_db_link_priority() {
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
    LinkSet::connect_link(&resolver, LinkRef::new(PV.as_bytes(), &open), None).await;
    assert!(
        resolver
            .wait_for_link_connected(PV, fact_budget::FACT_BUDGET)
            .await
    );
    assert_eq!(client.ioc_connection_count().await, 1);

    let db_link = client.create_channel_with_priority(PV, 80);
    db_link
        .wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connects");
    assert_eq!(client.ioc_connection_count().await, 1);

    let default = client.create_channel(PV);
    default
        .wait_connected(fact_budget::FACT_BUDGET)
        .await
        .expect("connects");
    assert_eq!(client.ioc_connection_count().await, 2);
}
