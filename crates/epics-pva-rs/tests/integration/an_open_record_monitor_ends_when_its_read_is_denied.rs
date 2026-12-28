//! An open monitor of a database record ends with an error at its next update
//! once the policy denies its read, also when no `PvaServer` call changed it.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const PV: &str = "END:ai";
const OPEN: &str = "ASG(DEFAULT) { RULE(1, WRITE) } ASG(SHUT) { RULE(1, NONE) }";
const SHUT: &str = "ASG(DEFAULT) { RULE(1, NONE) }";

async fn ends_denied(deny: impl AsyncFn(&PvDatabase)) {
    let db = Arc::new(PvDatabase::new());
    db.add_record(PV, Box::new(AiRecord::new(1.0)))
        .await
        .unwrap();
    db.acf().store(Some(Arc::new(parse_acf(OPEN).unwrap())));
    let source = Arc::new(PvDatabaseSource::new(db.clone()));
    let server = PvaServer::start(source, PvaServerConfig::isolated()).expect("server starts");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();
    let (seen, mut updates) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor = tokio::spawn(async move {
        client
            .pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
                if let MonitorEvent::Data { .. } = event {
                    let _ = seen.send(());
                }
            })
            .await
    });
    tokio::time::timeout(FACT_BUDGET, updates.recv())
        .await
        .expect("the first update")
        .expect("the monitor is open");

    deny(&db).await;
    db.put_record_field_from_ca(PV, "VAL", EpicsValue::Double(3.0))
        .await
        .expect("post");
    let end = tokio::time::timeout(FACT_BUDGET, monitor)
        .await
        .expect("the monitor ends")
        .expect("the monitor task");
    assert!(updates.recv().await.is_none(), "an update after the denial");
    let Err(PvaError::RemoteError(status)) = end else {
        panic!("{end:?}");
    };
    assert!(
        status
            .to_string()
            .contains("MONITOR denied by access security"),
        "{status}"
    );
}

#[tokio::test]
async fn at_an_as_init() {
    ends_denied(async |db| db.acf().store(Some(Arc::new(parse_acf(SHUT).unwrap())))).await;
}

#[tokio::test]
async fn at_a_put_to_the_records_asg() {
    ends_denied(async |db| {
        db.put_record_field_from_ca(PV, "ASG", EpicsValue::String("SHUT".into()))
            .await
            .expect("ASG put");
    })
    .await;
}
