//! An open monitor of a QSRV channel, record or group, ends with an error at
//! its next update once the policy denies its read, whatever moved the policy.
//! A group's right is that of the group the monitor was opened on, which it
//! serves on after a reload. A right given back before that update was taken
//! costs the client no value.
#![cfg(feature = "qsrv")]
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use async_trait::async_trait;
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::{
    AccessControl, AcfAccessControl, BridgeProvider, QsrvMount, QsrvPvStore,
};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const DB: &str = r#"record(ao, "END:ao") {} record(ao, "END:other") {} record(ao, "END:apart") {}"#;
const GROUP: &str = r#"{"END:G": {
    "v": {"+channel": "END:ao.VAL"},
    "w": {"+channel": "END:other.VAL"}
}}"#;
const OPEN: &str = "ASG(DEFAULT) { RULE(1, WRITE) } ASG(SHUT) { RULE(1, NONE) }";
const SHUT: &str = "ASG(DEFAULT) { RULE(1, NONE) }";

struct DenyAll;

#[async_trait]
impl AccessControl for DenyAll {
    async fn can_read(&self, _: &[u8], _: &[u8], _: &str) -> bool {
        false
    }
}

struct Ioc {
    db: Arc<PvDatabase>,
    provider: Arc<BridgeProvider>,
    _server: PvaServer,
    client: PvaClient,
}

async fn ioc() -> Ioc {
    let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.acf().store(Some(Arc::new(parse_acf(OPEN).unwrap())));
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.set_access_control(Arc::new(AcfAccessControl::new(db.clone())));
    provider
        .load_group_file_tracked("end.json", "", GROUP)
        .expect("load group");
    assert_eq!(provider.process_groups().await, 1);
    let store = QsrvPvStore::new(
        epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
        provider.clone(),
    );
    let composite = epics_pva_rs::server_native::CompositeSource::new();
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
    Ioc {
        db,
        provider,
        _server: server,
        client,
    }
}

type Updates = epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<()>;
type Monitor = tokio::task::JoinHandle<Result<(), PvaError>>;

/// Opens a monitor of `pv` and waits for its first update.
async fn open(ioc: &Ioc, pv: &'static str) -> (Updates, Monitor) {
    let (seen, mut updates) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let client = ioc.client.clone();
    let monitor = tokio::spawn(async move {
        client
            .pvmonitor_events(pv, None, MonitorEventMask::default(), move |event| {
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
    (updates, monitor)
}

async fn post(ioc: &Ioc, value: f64) {
    ioc.db
        .put_record_field_from_ca("END:ao", "VAL", EpicsValue::Double(value))
        .await
        .expect("post");
}

async fn put_asg(ioc: &Ioc, record: &str, asg: &str) {
    ioc.db
        .put_record_field_from_ca(record, "ASG", EpicsValue::String(asg.into()))
        .await
        .expect("ASG put");
}

async fn shut(ioc: &Ioc, record: &str) {
    put_asg(ioc, record, "SHUT").await;
}

/// Opens a monitor of `pv`, lets `deny` change the policy after its first
/// update, posts once more, and gives how the monitor ended.
async fn end_of(pv: &'static str, deny: impl AsyncFn(&Ioc)) -> Result<(), PvaError> {
    let ioc = ioc().await;
    let (mut updates, monitor) = open(&ioc, pv).await;
    deny(&ioc).await;
    post(&ioc, 3.0).await;
    let end = tokio::time::timeout(FACT_BUDGET, monitor)
        .await
        .expect("the monitor ends")
        .expect("the monitor task");
    assert!(
        updates.recv().await.is_none(),
        "{pv}: an update after the denial"
    );
    end
}

async fn ends_denied(pv: &'static str, deny: impl AsyncFn(&Ioc)) {
    let end = end_of(pv, deny).await;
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

async fn as_init(ioc: &Ioc) {
    ioc.db.acf().store(Some(Arc::new(parse_acf(SHUT).unwrap())));
}

#[tokio::test]
async fn a_record_at_an_as_init() {
    ends_denied("END:ao", as_init).await;
}

#[tokio::test]
async fn a_group_at_an_as_init() {
    ends_denied("END:G", as_init).await;
}

#[tokio::test]
async fn a_record_at_a_put_to_its_asg() {
    ends_denied("END:ao", async |ioc| {
        shut(ioc, "END:ao").await;
    })
    .await;
}

#[tokio::test]
async fn a_group_at_a_put_to_one_members_asg() {
    ends_denied("END:G", async |ioc| {
        shut(ioc, "END:other").await;
    })
    .await;
}

#[tokio::test]
async fn a_group_at_a_new_access_control() {
    ends_denied("END:G", async |ioc| {
        ioc.provider.set_access_control(Arc::new(DenyAll))
    })
    .await;
}

/// END:G again, without END:other.
fn reload(ioc: &Ioc) {
    ioc.provider
        .load_group_file_tracked(
            "end.json",
            "",
            r#"{"END:G": {"v": {"+channel": "END:ao.VAL"}}}"#,
        )
        .expect("reload");
}

#[tokio::test]
async fn a_group_reloaded_without_the_member_that_is_shut() {
    ends_denied("END:G", async |ioc| {
        reload(ioc);
        shut(ioc, "END:other").await;
    })
    .await;
}

/// The get goes over the monitor's own connection, whose operations are on the
/// group served now.
#[tokio::test]
async fn a_group_read_again_after_its_reload() {
    ends_denied("END:G", async |ioc| {
        reload(ioc);
        ioc.client.pvget("END:G").await.expect("get");
        shut(ioc, "END:other").await;
    })
    .await;
}

#[tokio::test]
async fn a_monitor_of_the_reloaded_group_goes_on_as_the_older_one_ends() {
    let ioc = ioc().await;
    let (_, older) = open(&ioc, "END:G").await;
    reload(&ioc);
    let (mut updates, newer) = open(&ioc, "END:G").await;
    shut(&ioc, "END:other").await;
    post(&ioc, 3.0).await;
    tokio::time::timeout(FACT_BUDGET, updates.recv())
        .await
        .expect("an update")
        .unwrap_or_else(|| panic!("the monitor ended"));
    let end = tokio::time::timeout(FACT_BUDGET, older)
        .await
        .expect("the older monitor ends");
    assert!(matches!(end, Ok(Err(PvaError::RemoteError(_)))), "{end:?}");
    newer.abort();
}

#[tokio::test]
async fn a_removed_groups_monitor_goes_on_while_its_members_may_be_read() {
    let ioc = ioc().await;
    let (mut updates, monitor) = open(&ioc, "END:G").await;
    assert_eq!(ioc.provider.remove_group_file("end.json", ""), 1);
    shut(&ioc, "END:apart").await;
    post(&ioc, 3.0).await;
    tokio::time::timeout(FACT_BUDGET, updates.recv())
        .await
        .expect("an update")
        .unwrap_or_else(|| panic!("the monitor ended"));
    monitor.abort();
}

/// Posts the last value while `member` is shut and the client takes nothing,
/// and opens `member` again before the client goes on.
async fn ends_on_the_last_value(pv: &'static str, at: &'static str, member: &str) {
    let ioc = ioc().await;
    let client = PvaClient::builder()
        .server_addr(ioc._server.tcp_addr())
        .timeout(FACT_BUDGET)
        .pipeline_size(2)
        .build();
    let (seen, mut values) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (go_on, held) = std::sync::mpsc::channel::<()>();
    let monitor = tokio::spawn(async move {
        client
            .pvmonitor_events(pv, None, MonitorEventMask::default(), move |event| {
                if let MonitorEvent::Data { value, .. } = event {
                    let leaf = at.split('.').try_fold(&value, |v, name| match v {
                        PvField::Structure(s) => s.get_field(name),
                        _ => None,
                    });
                    let _ = seen.send(leaf.cloned());
                    let _ = held.recv();
                }
            })
            .await
    });
    let mut next = async || {
        tokio::time::timeout(FACT_BUDGET, values.recv())
            .await
            .expect("an update")
            .expect("the monitor is open")
    };
    next().await;
    // The client acknowledges nothing before it goes on, so one more update
    // spends the window of 2 and the rest waits.
    let sent = || -> u64 {
        let peers = ioc._server.report().peers.into_iter();
        let channels = peers.flat_map(|(_, p)| p.channels_detail);
        channels.map(|channel| channel.tx).sum()
    };
    let first = sent();
    post(&ioc, 1.0).await;
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while sent() == first {
        assert!(Instant::now() < deadline, "the second update is not sent");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    for v in 2..=6 {
        post(&ioc, f64::from(v)).await;
        ioc.db.events_delivered().await;
    }
    shut(&ioc, member).await;
    post(&ioc, 99.0).await;
    ioc.db.events_delivered().await;
    put_asg(&ioc, member, "DEFAULT").await;
    drop(go_on);
    while next().await != Some(PvField::Scalar(ScalarValue::Double(99.0))) {}
    monitor.abort();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_record_whose_right_is_back_before_the_client_goes_on() {
    ends_on_the_last_value("END:ao", "value", "END:ao").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_group_whose_right_is_back_before_the_client_goes_on() {
    ends_on_the_last_value("END:G", "v.value", "END:other").await;
}
