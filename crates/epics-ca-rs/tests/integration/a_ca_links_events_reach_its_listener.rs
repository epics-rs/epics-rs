//! Who listens to a network CA link hears the events its reads are served
//! from (C `dbCaAddLinkCallback`'s monitor, `dbCa.c:989-990`).

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::database::{LinkRef, LinkSet};
use epics_base_rs::server::record::{LinkFieldType, LinkProcessPolicy, OpenLatch};
use epics_base_rs::types::{DbFieldType, EpicsValue};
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

/// A link's events come in the type asked for, converted by the server, which
/// alone knows a `DBF_UCHAR`; a value it cannot convert is no value. A link
/// that asked for none reads as `dbCaGetLink` does.
#[tokio::test(flavor = "multi_thread")]
async fn a_links_events_come_in_the_type_asked_for() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(ao, "F") { field(DISP, "200") }
               record(stringout, "S") { field(VAL, "1.5") field(UDF, "0") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .expect("CA server");
    let sdb = server.database().clone();
    tokio::spawn(async move { server.run().await });
    let client = CaClient::new_with_config(CaClientConfig::default())
        .await
        .expect("CA client");
    let resolver = CaLinkResolver::with_client(Arc::new(client));
    let latch = || OpenLatch::ca(LinkProcessPolicy::NoProcess, LinkFieldType::In);
    let reaches = async |pv: &str, open: &OpenLatch, want: Option<EpicsValue>| {
        let link = LinkRef::new(pv.as_bytes(), open);
        let reached = async {
            while resolver.get_cached_value(link) != want {
                tokio::time::sleep(std::time::Duration::from_millis(1)).await;
            }
        };
        if tokio::time::timeout(fact_budget::FACT_BUDGET, reached)
            .await
            .is_err()
        {
            panic!("{pv}: {:?}, not {want:?}", resolver.get_cached_value(link));
        }
    };
    let says = async |text: &str| {
        let text = EpicsValue::String(text.into());
        sdb.put_record_field_from_ca_no_notify("S", "VAL", text)
            .await
            .unwrap();
    };

    let (byte, long, text, double) = (latch(), latch(), latch(), latch());
    long.events().ask_for(DbFieldType::Long);
    double.events().ask_for(DbFieldType::Double);
    for (pv, open) in [
        ("F.DISP", &byte),
        ("F.DISP", &long),
        ("S", &text),
        ("S", &double),
    ] {
        LinkSet::connect_link(&resolver, LinkRef::new(pv.as_bytes(), open), None).await;
    }
    reaches("F.DISP", &byte, Some(EpicsValue::Char(200))).await;
    reaches("F.DISP", &long, Some(EpicsValue::Long(200))).await;
    reaches("S", &double, Some(EpicsValue::Double(1.5))).await;
    says("away").await;
    reaches("S", &text, Some(EpicsValue::String("away".into()))).await;
    reaches("S", &double, None).await;
    says("3").await;
    reaches("S", &double, Some(EpicsValue::Double(3.0))).await;
}
