//! An `EPICS_PV` attribute made before the program installs its CA client
//! gets its PV's values once it does: C has a client at every
//! `ca_create_channel`.
//!
//! Needs the `ioc` feature.
#![cfg(feature = "ioc")]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use ad_core_rs::attributes::{
    EpicsPvAttributeSource, NDAttrValue, NDAttributeSource, PvAttrDbrType, spawn_ca_monitor,
};
use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::server::database::{CaClientService, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

const PV: &str = "ADLATE:Value";

/// The database's links before its client: counts the searches it can make
/// no channel for.
#[derive(Default)]
struct NoClient(AtomicUsize);

#[async_trait::async_trait]
impl LinkSet for NoClient {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }

    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }

    fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
        self.0.fetch_add(1, Ordering::Relaxed);
        None
    }
}

async fn until(what: impl Fn() -> String, ready: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !ready() {
        assert!(Instant::now() < deadline, "{}", what());
        sleep(Duration::from_millis(5)).await;
    }
}

#[epics_base_rs::epics_test]
async fn an_attribute_made_before_the_client_gets_its_value_with_it() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search);
    let Some([port]) = held else {
        return;
    };
    let remote = Arc::new(PvDatabase::new());
    remote.add_pv(PV, EpicsValue::Double(4.0)).await.unwrap();
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    let _serving = RsrvServing::start(remote.clone(), sockets, None, None)
        .await
        .expect("the other IOC's CA server");

    let db = Arc::new(PvDatabase::new());
    let no_client = Arc::new(NoClient::default());
    db.register_link_set("ca", no_client.clone()).await;
    let source = EpicsPvAttributeSource::new(PV, PvAttrDbrType::Native);
    let _task = spawn_ca_monitor(&db.ca_client(), &source).expect("the database lives");
    until(
        || "the attribute made no search".into(),
        || no_client.0.load(Ordering::Relaxed) > 0,
    )
    .await;

    install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
    until(
        || format!("{:?}", source.evaluate()),
        || source.evaluate() == NDAttrValue::Float64(4.0),
    )
    .await;
}
