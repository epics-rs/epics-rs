//! A busy record keeps a waited put until a later one writes 0, so the later
//! one must not wait for the first to be answered.
#![cfg(feature = "qsrv")]
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::LinkSerial;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::{BridgeProvider, QsrvMount, QsrvPvStore};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::pvalink::{LinkDirection, PvaLink, PvaLinkConfig};
use epics_pva_rs::server_native::{CompositeSource, PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_write_of_zero_ends_a_busy_records_waited_put() {
    let (db, _) = IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(r#"record(busy, "END:BUSY") {}"#, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    let store = QsrvPvStore::new(
        epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
        Arc::new(BridgeProvider::new(db.clone())),
    );
    let composite = CompositeSource::new();
    QsrvMount {
        store: Arc::new(store),
    }
    .install_channel_sources(&db, &composite)
    .expect("qsrv sources mount");
    let server =
        PvaServer::start(composite, PvaServerConfig::isolated()).expect("qsrv server starts");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let link = Arc::new(
        PvaLink::open(
            PvaLinkConfig::defaults_for("END:BUSY", LinkDirection::Out),
            client,
        )
        .await
        .expect("open the link"),
    );
    until("the link connects", || link.is_connected()).await;

    let val = || db.get_pv("END:BUSY").expect("read");
    let first = tokio::spawn({
        let link = link.clone();
        async move { link.write_with_block(LinkSerial::new(), "1", true).await }
    });
    until("the waited put lands", || val() == EpicsValue::Enum(1)).await;
    assert!(!first.is_finished(), "a busy record answers at 0");

    link.write_with_block(LinkSerial::new(), "0", false)
        .await
        .expect("the later write");
    until("the waited put ends", || first.is_finished()).await;
    first
        .await
        .expect("its task")
        .expect("with the later one's answer");
    assert_eq!(val(), EpicsValue::Enum(0));
}

async fn until(what: &str, met: impl Fn() -> bool) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !met() {
        assert!(Instant::now() < deadline, "never happened: {what}");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}
