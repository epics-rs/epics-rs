//! An `EPICS_PV` attribute takes its PV's disconnect in order with the
//! values around it, whenever the connection handler hears of the outage:
//! a late disconnect never undoes the reconnect's first value, and an
//! outage too short for the handler to see is still traced. The tests read
//! the global asyn trace, which is the process's, so each runs in a process
//! of its own.
//!
//! Needs the `ioc` feature.
#![cfg(feature = "ioc")]

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use ad_core_rs::attributes::{
    EpicsPvAttributeSource, NDAttrValue, NDAttributeSource, PvAttrDbrType, spawn_ca_monitor,
};
use asyn_rs::services::PortServices;
use asyn_rs::trace::{TraceFile, TraceMask};
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientSubscription, Connection, GetSlot, InProcessEvents,
    IssuedGet, LinkRef, LinkSet, PutCompletion, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use fact_budget::FACT_BUDGET;

const PV: &str = "ADORDER:Value";

type OnValue = Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>;

/// The one network channel of the IOC: its connection-handler calls and
/// its subscription's values are what the test hands over, in the order the
/// test picks.
struct Script {
    edges: tokio::sync::Mutex<tokio::sync::mpsc::UnboundedReceiver<Connection>>,
    /// Calls of `next_connection` so far.
    waits: AtomicUsize,
    on_value: Mutex<Option<OnValue>>,
}

#[async_trait::async_trait]
impl ClientChannel for Script {
    fn native_type(&self) -> Option<DbFieldType> {
        Some(DbFieldType::Double)
    }

    fn element_count(&self) -> Option<u32> {
        Some(1)
    }

    fn access(&self) -> (bool, bool) {
        (true, true)
    }

    async fn next_connection(&self) -> Option<Connection> {
        self.waits.fetch_add(1, Ordering::SeqCst);
        self.edges.lock().await.recv().await
    }

    fn subscribe_connection(
        &self,
        _: Box<dyn Fn(Connection) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        Ok(ClientSubscription::new(()))
    }

    async fn issue_get<'s>(&self, _: u16, _: u32, slot: &'s mut GetSlot) -> IssuedGet<'s> {
        slot.ready(Err("scripted".into()))
    }

    async fn subscribe(
        &self,
        _: u16,
        _: u32,
        _: u16,
        callback: OnValue,
    ) -> Result<ClientSubscription, String> {
        *self.on_value.lock().unwrap() = Some(callback);
        Ok(ClientSubscription::new(()))
    }

    async fn put(&self, _: EpicsValue, _: bool) -> Result<Option<PutCompletion>, String> {
        Err("scripted".into())
    }
}

/// The `ca` lset's network half: every name the IOC does not serve opens
/// the script's channel.
struct Network(Arc<Script>);

#[async_trait::async_trait]
impl LinkSet for Network {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }

    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }

    fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
        Some(Arc::new(Network(self.0.clone())))
    }
}

#[async_trait::async_trait]
impl CaClientService for Network {
    async fn create_channel(
        &self,
        _: &[u8],
        _: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        Some(self.0.clone())
    }
}

struct Monitored {
    script: Arc<Script>,
    edges: tokio::sync::mpsc::UnboundedSender<Connection>,
    source: Arc<EpicsPvAttributeSource>,
    log: std::path::PathBuf,
    _task: epics_base_rs::runtime::task::TaskHandle<()>,
    _db: Arc<PvDatabase>,
}

impl Monitored {
    /// An IOC whose network half is the script, the attribute monitoring
    /// [`PV`] on its context, and the monitor subscribed after the first
    /// connect.
    async fn start() -> Self {
        let log =
            std::env::temp_dir().join(format!("pv-attribute-order-{}.log", std::process::id()));
        let services = PortServices::global();
        let trace = services.trace();
        trace.set_trace_file(
            None,
            TraceFile::File(Arc::new(Mutex::new(std::fs::File::create(&log).unwrap()))),
        );
        trace.set_trace_mask(None, TraceMask::ERROR | TraceMask::FLOW);

        let (edges, rx) = tokio::sync::mpsc::unbounded_channel();
        let script = Arc::new(Script {
            edges: tokio::sync::Mutex::new(rx),
            waits: AtomicUsize::new(0),
            on_value: Mutex::new(None),
        });
        let network = Network(script.clone());
        let ioc = IocBuilder::new()
            .register_link_type("ca", move |db| async move {
                db.register_link_set("ca", Arc::new(network)).await;
                Vec::new()
            })
            .build_ioc()
            .await
            .expect("iocBuild");
        let db = Arc::clone(ioc.database());
        assert!(ioc.run().await, "iocRun");

        let source = EpicsPvAttributeSource::new(PV, PvAttrDbrType::Native);
        let task = spawn_ca_monitor(&db.ca_client(), &source).expect("the database lives");
        edges.send(Connection::Connected).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while script.on_value.lock().unwrap().is_none() {
            assert!(Instant::now() < deadline, "the monitor never subscribed");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        Self {
            script,
            edges,
            source,
            log,
            _task: task,
            _db: db,
        }
    }

    /// The subscription's next event, as the channel delivers it.
    fn deliver(&self, event: CaResult<Snapshot>) {
        let on_value = self.script.on_value.lock().unwrap();
        on_value.as_ref().unwrap()(event);
    }

    fn value(&self, v: f64) {
        self.deliver(Ok(Snapshot::new(
            EpicsValue::Double(v),
            0,
            0,
            std::time::SystemTime::now(),
        )));
    }

    /// The outage the channel delivered in its values: its disconnect, then
    /// the reconnect's first value.
    fn flap(&self, v: f64) {
        self.deliver(Err(CaError::Disconnected));
        assert_eq!(self.source.evaluate(), NDAttrValue::Undefined);
        self.value(v);
    }

    /// The connection handler's late calls for the outage, and the
    /// monitor done with them.
    async fn late_edges(&self) {
        let waits = self.script.waits.load(Ordering::SeqCst);
        self.edges.send(Connection::Disconnected).unwrap();
        self.edges.send(Connection::Connected).unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while self.script.waits.load(Ordering::SeqCst) < waits + 2 {
            assert!(
                Instant::now() < deadline,
                "the monitor never took the edges"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    fn traced(&self, prefix: &str) -> Vec<String> {
        std::fs::read_to_string(&self.log)
            .unwrap()
            .lines()
            .filter_map(|l| l.find("PVAttribute:").map(|i| l[i..].to_owned()))
            .filter(|l| l.starts_with(prefix))
            .collect()
    }

    fn disconnects(&self) -> Vec<String> {
        self.traced(&format!(
            "PVAttribute:connectCallback: Disconnect event, PV={PV}, chanId="
        ))
    }
}

impl Drop for Monitored {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.log);
    }
}

// RTEMS-EXEC-MODEL-ALLOW(1): no CA server, and its reactor is
// `#[tokio::test]`'s own, which the exec backend does not remove.
#[tokio::test]
async fn a_late_disconnect_leaves_the_reconnect_s_first_value() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let m = Monitored::start().await;
    m.value(1.5);
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(1.5));
    m.flap(2.5);
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(2.5));
    m.late_edges().await;
    assert_eq!(
        m.source.evaluate(),
        NDAttrValue::Float64(2.5),
        "the disconnect came before the value it overwrote"
    );
    let disconnects = m.disconnects();
    assert_eq!(disconnects.len(), 1, "{disconnects:#?}");
}

// RTEMS-EXEC-MODEL-ALLOW(1): as above.
#[tokio::test]
async fn an_outage_the_connection_handler_misses_is_traced_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let m = Monitored::start().await;
    m.value(1.5);
    m.flap(2.5);
    let connect = m.traced(&format!(
        "PVAttribute:connectCallback: Connect event, PV={PV}, chanId="
    ));
    let disconnects = m.disconnects();
    assert_eq!(disconnects.len(), 1, "{disconnects:#?}");
    let id = |l: &str| {
        l.split("chanId=")
            .nth(1)
            .unwrap()
            .split(',')
            .next()
            .unwrap()
            .to_owned()
    };
    assert_eq!(id(&disconnects[0]), id(&connect[0]));
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(2.5));
}
