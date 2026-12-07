//! An `EPICS_PV` attribute takes its PV's disconnect from the connection
//! handler, which the channel calls in its place among the values: the
//! disconnect lands between the values around it, and the subscription's
//! own disconnect event is left to the handler, as libca keeps it from C's
//! monitor callback. The tests read the global asyn trace, which is the
//! process's, so each runs in a process of its own.
//!
//! Needs the `ioc` feature.
#![cfg(feature = "ioc")]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use ad_core_rs::attributes::{
    EpicsPvAttributeSource, NDAttrValue, NDAttributeSource, PvAttrDbrType, spawn_ca_monitor,
};
use asyn_rs::services::PortServices;
use asyn_rs::trace::{TraceFile, TraceMask};
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientSubscription, Connect, Connection, GetSlot,
    InProcessEvents, IssuedGet, LinkRef, LinkSet, PutCompletion, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use fact_budget::FACT_BUDGET;

const PV: &str = "ADORDER:Value";

/// What the script's channel's every connect finds.
const DOUBLE: Connect = Connect {
    native_type: DbFieldType::Double,
    element_count: 1,
    access: (true, true),
};

type OnValue = Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>;
type OnConnection = Box<dyn Fn(Connection) + Send + Sync>;

/// The one network channel of the IOC: the test makes its connection
/// handler's calls and its subscription's values, in the order it picks, as
/// the context's network thread makes them.
#[derive(Default)]
struct Script {
    on_connection: Mutex<Option<Arc<OnConnection>>>,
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

    fn subscribe_connection(&self, handler: OnConnection) -> Result<ClientSubscription, String> {
        *self.on_connection.lock().unwrap() = Some(Arc::new(handler));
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
    on_connection: Arc<OnConnection>,
    source: Arc<EpicsPvAttributeSource>,
    log: std::path::PathBuf,
    _task: epics_base_rs::runtime::task::TaskHandle<()>,
    _db: Arc<PvDatabase>,
}

/// Until `ready` holds, within the budget.
async fn until(what: &str, ready: impl Fn() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !ready() {
        assert!(Instant::now() < deadline, "{what}");
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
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

        let script = Arc::new(Script::default());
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
        until("no connection handler", || {
            script.on_connection.lock().unwrap().is_some()
        })
        .await;
        let on_connection = script.on_connection.lock().unwrap().clone().unwrap();
        on_connection(Connection::Connected(DOUBLE));
        until("the monitor never subscribed", || {
            script.on_value.lock().unwrap().is_some()
        })
        .await;
        Self {
            script,
            on_connection,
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

    fn traced(&self, prefix: &str) -> Vec<String> {
        std::fs::read_to_string(&self.log)
            .unwrap()
            .lines()
            .filter_map(|l| l.find("PVAttribute:").map(|i| l[i..].to_owned()))
            .filter(|l| l.starts_with(prefix))
            .collect()
    }

    fn connects(&self) -> Vec<String> {
        self.traced(&format!(
            "PVAttribute:connectCallback: Connect event, PV={PV}, chanId="
        ))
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

/// The `chanId=` of a trace line.
fn chan_id(line: &str) -> String {
    line.split("chanId=")
        .nth(1)
        .unwrap()
        .split(',')
        .next()
        .unwrap()
        .to_owned()
}

// RTEMS-EXEC-MODEL-ALLOW(1): no CA server, and its reactor is
// `#[tokio::test]`'s own, which the exec backend does not remove.
#[tokio::test]
async fn a_disconnect_lands_between_the_values_around_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let m = Monitored::start().await;
    m.value(1.5);
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(1.5));
    (m.on_connection)(Connection::Disconnected);
    assert_eq!(m.source.evaluate(), NDAttrValue::Undefined);
    (m.on_connection)(Connection::Connected(DOUBLE));
    m.value(2.5);
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(2.5));
    let disconnects = m.disconnects();
    assert_eq!(disconnects.len(), 1, "{disconnects:#?}");
    let connects = m.connects();
    assert_eq!(
        connects.len(),
        2,
        "only the first connect is traced: {connects:#?}"
    );
    assert_eq!(chan_id(&disconnects[0]), chan_id(&connects[0]));
}

// RTEMS-EXEC-MODEL-ALLOW(1): as above.
#[tokio::test]
async fn the_subscriptions_disconnect_is_left_to_the_handler() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let m = Monitored::start().await;
    m.value(1.5);
    m.deliver(Err(CaError::Disconnected));
    assert_eq!(m.source.evaluate(), NDAttrValue::Float64(1.5));
    assert_eq!(m.disconnects(), Vec::<String>::new());
    assert_eq!(
        m.traced("PVAttribute:monitorCallback: CA returns"),
        Vec::<String>::new()
    );
}
