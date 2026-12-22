//! A gateway's ACF `INP*` inputs, read through the gateway's own client:
//! C ca-gateway's `gateAsCa.cc`, and p4p's ACF engine with its client context
//! (`gw.py:620-640`). What an update does to the policy is
//! [`AccessSecurityConfig::deliver_input`]'s; this owns only the channels.

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::{Instant, Reactor, TaskHandle, deadline_from_now, sleep_until};
#[cfg(feature = "pva-gateway")]
use epics_base_rs::server::access_security::InpReading;
use epics_base_rs::server::access_security::{AccessSecurityConfig, InpEvent};
#[cfg(feature = "pva-gateway")]
use epics_base_rs::server::record::AlarmSeverity;
use tokio::sync::{mpsc, watch};

/// How long a new load waits for its inputs' first updates: `gateAsCa.cc`
/// waits `while(count>0 && (cur_time-start_time)<4)`.
const FIRST_READINGS_WAIT: Duration = Duration::from_secs(4);

#[derive(Clone)]
struct Publication {
    policy: Option<Arc<AccessSecurityConfig>>,
    generation: u64,
}

/// The publishing end of a gateway's policy, `None` while it enforces none.
/// The watcher serving it ends when this drops.
pub struct PolicyPublisher {
    feed: watch::Sender<Publication>,
    /// The latest generation whose inputs hold their first readings.
    ready: Arc<watch::Sender<u64>>,
}

/// What an `INP*` watcher serves; see [`spawn_inp_watcher`].
pub struct PolicyFeed {
    policy: watch::Receiver<Publication>,
    ready: Arc<watch::Sender<u64>>,
}

impl PolicyPublisher {
    pub fn new(policy: Option<Arc<AccessSecurityConfig>>) -> Self {
        Self {
            feed: watch::Sender::new(Publication {
                policy,
                generation: 1,
            }),
            ready: Arc::new(watch::Sender::new(0)),
        }
    }

    pub fn subscribe(&self) -> PolicyFeed {
        PolicyFeed {
            policy: self.feed.subscribe(),
            ready: self.ready.clone(),
        }
    }

    /// Publish `policy`, wait for its first readings (see [`Self::served`]),
    /// then run `commit` unless a later publication superseded this one.
    /// Returns whether `commit` ran.
    ///
    /// `gateAs::reInitialize` runs `gateAsCa`, and so its wait, before
    /// `gateServer::newAs` re-adds any client to the new groups: `commit` is
    /// where a gateway hands the policy to its clients.
    pub async fn publish(
        &self,
        policy: Option<Arc<AccessSecurityConfig>>,
        commit: impl FnOnce(),
    ) -> bool {
        let mut generation = 0;
        self.feed.send_modify(|p| {
            p.generation += 1;
            p.policy = policy;
            generation = p.generation;
        });
        self.first_readings(generation).await;
        // Under the feed's lock, so no publication lands between the check
        // and the commit.
        let mut committed = false;
        self.feed.send_if_modified(|p| {
            if p.generation == generation {
                commit();
                committed = true;
            }
            false
        });
        committed
    }

    /// Wait until every input of the latest publication has its first update
    /// or 4 s have passed since its watcher subscribed them (`gateAsCa.cc`'s
    /// wait), or no watcher serves this publisher. `gateServer::mainLoop` runs
    /// `gateAsCa` before it serves a client.
    pub async fn served(&self) {
        let generation = self.feed.borrow().generation;
        self.first_readings(generation).await;
    }

    /// Whether [`Self::served`] would return at once.
    #[cfg(feature = "pva-gateway")]
    pub fn is_served(&self) -> bool {
        *self.ready.borrow() >= self.feed.borrow().generation || self.feed.is_closed()
    }

    async fn first_readings(&self, generation: u64) {
        let mut ready = self.ready.subscribe();
        tokio::select! {
            _ = ready.wait_for(|served| *served >= generation) => {}
            () = self.feed.closed() => {}
        }
    }
}

impl PolicyFeed {
    fn ack(&self, generation: u64) {
        self.ready.send_if_modified(|served| {
            let newer = generation > *served;
            if newer {
                *served = generation;
            }
            newer
        });
    }
}

/// A subscription made by [`InpClient::watch`]; dropping it cancels it.
pub type InpWatch = Box<dyn Send>;

/// Where one channel's updates go.
#[derive(Clone)]
pub struct InpSink {
    channel: usize,
    tx: mpsc::UnboundedSender<(usize, InpEvent)>,
}

impl InpSink {
    pub fn post(&self, event: InpEvent) {
        let _ = self.tx.send((self.channel, event));
    }
}

/// The client a gateway reads its policy's inputs through.
#[async_trait::async_trait]
pub trait InpClient: Send + Sync + 'static {
    /// Subscribe `name`'s value with its alarm severity, as `gateAsCa.cc:176`
    /// does with `DBR_STS_DOUBLE` and `DBE_VALUE|DBE_ALARM`, posting each
    /// update to `sink`, and a lost connection or read access as
    /// [`InpEvent::Disconnected`], until the returned handle drops. `None`
    /// when it could not subscribe: the input stays bad.
    async fn watch(&self, name: &str, sink: InpSink) -> Option<InpWatch>;

    /// Told once a load's wait for its first readings ends, with each input's
    /// channel name and whether it is connected, in
    /// [`AccessSecurityConfig::inputs`] order.
    fn first_readings(&self, _inputs: &[(&str, bool)]) {}
}

/// Serve the inputs of each policy `feed` publishes through `client`, one
/// subscription per distinct channel name, until the publisher drops.
///
/// A new load replaces every subscription, as `gateAs::reInitialize` clears
/// the old channels before it creates the new ones; a republish of the same
/// load keeps them and the state their updates built. A publication is served
/// once its inputs hold their first readings ([`PolicyPublisher::served`]);
/// `changed` runs then (C's `asComputeAllAsg` at the end of `gateAsCa`) and
/// after each later burst of updates, for whatever holds rights computed from
/// the policy. Before then updates reach the policy's state but not `changed`,
/// as `gateAsCa.cc`'s callbacks skip `asComputeAsg` until `ready`.
pub fn spawn_inp_watcher(
    reactor: &Reactor,
    feed: PolicyFeed,
    client: Arc<dyn InpClient>,
    changed: impl Fn() + Send + Sync + 'static,
) -> TaskHandle<()> {
    reactor.spawn(serve_inputs(feed, client, changed))
}

async fn serve_inputs(mut feed: PolicyFeed, client: Arc<dyn InpClient>, changed: impl Fn()) {
    let mut served: Option<Served> = None;
    loop {
        let Publication { policy, generation } = feed.policy.borrow_and_update().clone();
        match (policy, &mut served) {
            (Some(next), Some(s)) if next.same_load(&s.config) => s.config = next,
            (next, _) => {
                served = None;
                if let Some(config) = next {
                    served = Some(Served::attach(config, client.as_ref()).await);
                }
            }
        }
        let mut ready = false;
        loop {
            if !ready
                && served
                    .as_mut()
                    .is_none_or(|s| s.first_readings_in(client.as_ref()))
            {
                ready = true;
                feed.ack(generation);
                changed();
            }
            let due = served.as_ref().and_then(Served::due);
            tokio::select! {
                biased;
                published = feed.policy.changed() => {
                    if published.is_err() {
                        return;
                    }
                    break;
                }
                batch = updates(&mut served) => {
                    if let Some(s) = &mut served {
                        s.deliver(batch);
                    }
                    if ready {
                        changed();
                    }
                }
                () = until(due) => {}
            }
        }
    }
}

async fn until(due: Option<Instant>) {
    match due {
        Some(due) => sleep_until(due).await,
        None => std::future::pending().await,
    }
}

/// The channels serving one load.
struct Served {
    config: Arc<AccessSecurityConfig>,
    channels: Vec<InpChannel>,
    updates: mpsc::UnboundedReceiver<(usize, InpEvent)>,
    /// Until the first readings are in.
    wait: Option<FirstReadings>,
}

/// `gateAsCa.cc`'s `count` and `start_time`.
struct FirstReadings {
    /// Channels whose first update is still awaited.
    awaited: usize,
    due: Instant,
}

struct InpChannel {
    name: String,
    /// `(ASG, INP index)` of every input reading this channel.
    inputs: Vec<(Vec<u8>, u8)>,
    awaiting: bool,
    connected: bool,
    _watch: Option<InpWatch>,
}

impl Served {
    async fn attach(config: Arc<AccessSecurityConfig>, client: &dyn InpClient) -> Self {
        let due = deadline_from_now(FIRST_READINGS_WAIT);
        let mut channels: Vec<InpChannel> = Vec::new();
        for input in config.inputs() {
            let ix = match channels.iter().position(|c| c.name == input.link) {
                Some(ix) => ix,
                None => {
                    channels.push(InpChannel {
                        name: input.link.to_owned(),
                        inputs: Vec::new(),
                        awaiting: false,
                        connected: false,
                        _watch: None,
                    });
                    channels.len() - 1
                }
            };
            channels[ix].inputs.push((input.asg.to_vec(), input.index));
        }
        let (tx, updates) = mpsc::unbounded_channel();
        let mut awaited = 0;
        for (channel, slot) in channels.iter_mut().enumerate() {
            let sink = InpSink {
                channel,
                tx: tx.clone(),
            };
            slot._watch = client.watch(&slot.name, sink).await;
            slot.awaiting = slot._watch.is_some();
            awaited += usize::from(slot.awaiting);
        }
        Self {
            config,
            channels,
            updates,
            wait: Some(FirstReadings { awaited, due }),
        }
    }

    /// Whether the first readings are in; the first time they are, `client`
    /// is told how each input's channel stands.
    fn first_readings_in(&mut self, client: &dyn InpClient) -> bool {
        let Some(wait) = &self.wait else {
            return true;
        };
        if wait.awaited > 0 && Instant::now() < wait.due {
            return false;
        }
        self.wait = None;
        let inputs: Vec<(&str, bool)> = self
            .config
            .inputs()
            .map(|input| {
                let channel = self.channels.iter().find(|c| c.name == input.link);
                (input.link, channel.is_some_and(|c| c.connected))
            })
            .collect();
        client.first_readings(&inputs);
        true
    }

    fn due(&self) -> Option<Instant> {
        self.wait.as_ref().map(|wait| wait.due)
    }

    /// Updates in arrival order, each into every input its channel feeds.
    fn deliver(&mut self, batch: Vec<(usize, InpEvent)>) {
        for (channel, event) in batch {
            let channel = &mut self.channels[channel];
            channel.connected = matches!(event, InpEvent::Reading(_));
            if std::mem::take(&mut channel.awaiting)
                && let Some(wait) = &mut self.wait
            {
                wait.awaited -= 1;
            }
            for (asg, index) in &channel.inputs {
                self.config.deliver_input(asg, *index, event);
            }
        }
    }
}

/// Every update queued once one arrives; pending while nothing is served or
/// every subscription is gone.
async fn updates(served: &mut Option<Served>) -> Vec<(usize, InpEvent)> {
    let Some(s) = served else {
        return std::future::pending().await;
    };
    let Some(first) = s.updates.recv().await else {
        return std::future::pending().await;
    };
    let mut batch = vec![first];
    while let Ok(next) = s.updates.try_recv() {
        batch.push(next);
    }
    batch
}

/// A PVA gateway's [`InpClient`]: p4p reads its ACF inputs through one of
/// its client contexts, `acf_client` (`gw.py:620-640`).
#[cfg(feature = "pva-gateway")]
pub struct PvaInpClient {
    client: epics_pva_rs::client::PvaClient,
}

#[cfg(feature = "pva-gateway")]
impl PvaInpClient {
    pub fn new(client: epics_pva_rs::client::PvaClient) -> Self {
        Self { client }
    }
}

#[cfg(feature = "pva-gateway")]
#[async_trait::async_trait]
impl InpClient for PvaInpClient {
    async fn watch(&self, name: &str, sink: InpSink) -> Option<InpWatch> {
        use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;
        let on_conn = {
            let sink = sink.clone();
            move |event| match event {
                MonitorConnEvent::Disconnected | MonitorConnEvent::Finished => {
                    sink.post(InpEvent::Disconnected)
                }
                _ => {}
            }
        };
        let subscribed = self
            .client
            .pvmonitor_handle(
                name,
                move |_, value| sink.post(InpEvent::Reading(nt_reading(value))),
                on_conn,
            )
            .await;
        match subscribed {
            Ok(handle) => Some(Box::new(handle)),
            Err(e) => {
                tracing::warn!(channel = name, error = %e, "ACF INP monitor failed");
                None
            }
        }
    }
}

/// An NT update as an input reading: [`nt_number`], or INVALID when it holds
/// no number, so no rule goes on matching by the number before it (p4p
/// `_var_update` clears the old value first, `asLib/__init__.py:182-192`).
#[cfg(feature = "pva-gateway")]
fn nt_reading(update: &epics_pva_rs::pvdata::PvField) -> InpReading {
    nt_number(update).unwrap_or(InpReading {
        value: 0.0,
        severity: AlarmSeverity::Invalid,
    })
}

/// `value`, or an NTEnum's `value.index`, with `alarm.severity`, `NO_ALARM`
/// when the structure has no alarm.
#[cfg(feature = "pva-gateway")]
fn nt_number(update: &epics_pva_rs::pvdata::PvField) -> Option<InpReading> {
    use epics_pva_rs::pvdata::{PvField, convert};
    let PvField::Structure(root) = update else {
        return None;
    };
    let value = match root.get_field("value")? {
        PvField::Scalar(value) => scalar_f64(value)?,
        PvField::Structure(choice) => match choice.get_field("index")? {
            PvField::Scalar(index) => scalar_f64(index)?,
            _ => return None,
        },
        _ => return None,
    };
    let severity = match root
        .get_alarm()
        .and_then(|alarm| alarm.get_field("severity"))
    {
        Some(severity) => {
            let severity = convert::as_u64(severity).ok()?;
            AlarmSeverity::from_u16(u16::try_from(severity).unwrap_or(u16::MAX))
        }
        None => AlarmSeverity::NoAlarm,
    };
    Some(InpReading { value, severity })
}

#[cfg(feature = "pva-gateway")]
fn scalar_f64(value: &epics_pva_rs::pvdata::ScalarValue) -> Option<f64> {
    use epics_pva_rs::pvdata::{ScalarValue, convert};
    Some(match value {
        ScalarValue::Boolean(b) => f64::from(u8::from(*b)),
        ScalarValue::Byte(n) => f64::from(*n),
        ScalarValue::Short(n) => f64::from(*n),
        ScalarValue::Int(n) => f64::from(*n),
        ScalarValue::Long(n) => *n as f64,
        ScalarValue::UByte(n) => f64::from(*n),
        ScalarValue::UShort(n) => f64::from(*n),
        ScalarValue::UInt(n) => f64::from(*n),
        ScalarValue::ULong(n) => *n as f64,
        ScalarValue::Float(n) => f64::from(*n),
        ScalarValue::Double(n) => *n,
        ScalarValue::String(s) => convert::parse_to_f64(&s.as_str_lossy()).ok()?,
    })
}

/// An [`InpClient`] with no network behind it: it records each name watched
/// and which handles are still alive, and keeps each sink for the test to post
/// through.
#[cfg(test)]
pub(crate) mod recording {
    use std::collections::HashMap;
    use std::sync::Arc;

    use tokio::sync::watch;

    use super::{InpClient, InpSink, InpWatch};

    pub(crate) struct Recording {
        watched: parking_lot::Mutex<Vec<String>>,
        reports: parking_lot::Mutex<Vec<Vec<(String, bool)>>>,
        live: Arc<watch::Sender<Vec<String>>>,
        sinks: parking_lot::Mutex<HashMap<String, InpSink>>,
    }

    impl Recording {
        pub(crate) fn new() -> Arc<Self> {
            Arc::new(Self {
                watched: Default::default(),
                reports: Default::default(),
                live: Arc::new(watch::channel(Vec::new()).0),
                sinks: Default::default(),
            })
        }

        /// Every name watched, in order.
        pub(crate) fn watched(&self) -> Vec<String> {
            self.watched.lock().clone()
        }

        /// Wait until the live subscriptions are exactly `names`, in watch
        /// order.
        pub(crate) async fn live_until(&self, names: &[&str]) {
            let mut live = self.live.subscribe();
            tokio::time::timeout(
                fact_budget::FACT_BUDGET,
                live.wait_for(|live| live.iter().map(String::as_str).eq(names.iter().copied())),
            )
            .await
            .unwrap_or_else(|_| panic!("live subscriptions never became {names:?}"))
            .expect("the recording client is alive");
        }

        /// Every [`InpClient::first_readings`] report, in order.
        pub(crate) fn reports(&self) -> Vec<Vec<(String, bool)>> {
            self.reports.lock().clone()
        }

        pub(crate) fn sink(&self, name: &str) -> InpSink {
            self.sinks.lock()[name].clone()
        }
    }

    struct Live {
        name: String,
        live: Arc<watch::Sender<Vec<String>>>,
    }

    impl Drop for Live {
        fn drop(&mut self) {
            self.live
                .send_modify(|live| live.retain(|n| *n != self.name));
        }
    }

    #[async_trait::async_trait]
    impl InpClient for Recording {
        async fn watch(&self, name: &str, sink: InpSink) -> Option<InpWatch> {
            self.watched.lock().push(name.to_owned());
            self.sinks.lock().insert(name.to_owned(), sink);
            self.live.send_modify(|live| live.push(name.to_owned()));
            Some(Box::new(Live {
                name: name.to_owned(),
                live: self.live.clone(),
            }))
        }

        fn first_readings(&self, inputs: &[(&str, bool)]) {
            let report = inputs.iter().map(|(n, c)| ((*n).to_owned(), *c)).collect();
            self.reports.lock().push(report);
        }
    }
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "pva-gateway")]
    use epics_base_rs::server::access_security::AccessLevel;
    use epics_base_rs::server::access_security::{InpReading, parse_acf};
    use epics_base_rs::server::record::AlarmSeverity;

    use super::recording::Recording;
    use super::*;

    // RTEMS-EXEC-MODEL-ALLOW(6): checked - these run and pass in the
    // exec-backend suite (`EPICS_RS_BUILD_EXEC_BACKEND=thread`).

    fn watcher(feed: PolicyFeed, client: Arc<Recording>) {
        spawn_inp_watcher(&crate::test_reactor(), feed, client, || {});
    }

    fn reading(value: f64, severity: AlarmSeverity) -> InpEvent {
        InpEvent::Reading(InpReading { value, severity })
    }

    async fn within<T>(what: &str, fut: impl std::future::Future<Output = T>) -> T {
        tokio::time::timeout(fact_budget::FACT_BUDGET, fut)
            .await
            .unwrap_or_else(|_| panic!("{what} never happened"))
    }

    #[tokio::test]
    async fn a_republish_of_the_same_load_keeps_the_subscriptions() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) INPB(y) INPC(x) RULE(1,WRITE) { CALC("A=1") } }"#)
            .unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(cfg.clone())));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        client.live_until(&["x", "y"]).await;
        client.sink("x").post(reading(1.0, AlarmSeverity::NoAlarm));
        client.sink("y").post(reading(1.0, AlarmSeverity::Invalid));
        within("the first readings", publisher.served()).await;
        let group = &cfg.asg[b"G".as_slice()];
        assert_eq!(group.inp_bad(), 0b010, "x feeds A and C, y is INVALID");

        let committed = within(
            "the republish",
            publisher.publish(Some(Arc::new(cfg.clone())), || {}),
        )
        .await;
        assert!(committed);
        assert_eq!(
            client.watched(),
            ["x", "y"],
            "the republish subscribed again"
        );
        client.live_until(&["x", "y"]).await;
        assert_eq!(group.inp_bad(), 0b010, "the republish reset the inputs");
        assert!(group.state().result(0));
    }

    #[tokio::test]
    async fn a_new_load_commits_only_after_each_channel_first_posts() {
        let first = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) }"#).unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(first)));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        client.live_until(&["x"]).await;
        client.sink("x").post(reading(1.0, AlarmSeverity::NoAlarm));
        within("the first readings", publisher.served()).await;

        let next = Arc::new(
            parse_acf(r#"ASG(G) { INPA(x) INPB(y) RULE(1,READ) { CALC("A&&B") } }"#).unwrap(),
        );
        let group = &next.asg[b"G".as_slice()];
        let bad_at_commit = std::cell::Cell::new(None);
        let mut publish = std::pin::pin!(publisher.publish(Some(next.clone()), || {
            bad_at_commit.set(Some(group.inp_bad()))
        }));
        tokio::select! {
            biased;
            _ = &mut publish => panic!("committed before the watcher subscribed"),
            () = client.live_until(&["x", "y"]) => {}
        }
        client.sink("x").post(reading(1.0, AlarmSeverity::NoAlarm));
        within("x's delivery", async {
            while group.inp_bad() != 0b10 {
                tokio::task::yield_now().await;
            }
        })
        .await;
        tokio::select! {
            biased;
            _ = &mut publish => panic!("committed before y posted"),
            () = std::future::ready(()) => {}
        }
        client.sink("y").post(reading(1.0, AlarmSeverity::NoAlarm));
        assert!(within("the commit", &mut publish).await);
        assert_eq!(
            bad_at_commit.get(),
            Some(0),
            "both readings were in at commit"
        );
    }

    #[tokio::test]
    async fn the_first_readings_report_gives_each_input_s_channel_state() {
        let cfg = parse_acf(
            r#"ASG(H) { INPA(z) RULE(1,READ) }
               ASG(G) { INPA(x) INPB(y) INPC(x) RULE(1,READ) }"#,
        )
        .unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(cfg)));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        client.live_until(&["x", "y", "z"]).await;
        client.sink("x").post(reading(1.0, AlarmSeverity::Invalid));
        client.sink("y").post(InpEvent::Disconnected);
        client.sink("z").post(reading(1.0, AlarmSeverity::NoAlarm));
        within("the first readings", publisher.served()).await;
        let report = |pairs: &[(&str, bool)]| {
            pairs
                .iter()
                .map(|(n, c)| ((*n).to_owned(), *c))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            client.reports(),
            [report(&[
                ("x", true),
                ("y", false),
                ("x", true),
                ("z", true)
            ])],
            "one report, ASGs by name, inputs in file order"
        );
    }

    #[tokio::test]
    async fn a_channel_that_never_posts_holds_a_new_load_for_four_seconds() {
        let publisher = PolicyPublisher::new(None);
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        within("the empty policy served", publisher.served()).await;

        let cfg = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) }"#).unwrap();
        let start = Instant::now();
        assert!(within("the commit", publisher.publish(Some(Arc::new(cfg)), || {})).await);
        assert!(
            start.elapsed() >= FIRST_READINGS_WAIT,
            "committed after {:?}",
            start.elapsed()
        );
    }

    #[tokio::test]
    async fn a_publication_nothing_serves_commits_at_once() {
        let publisher = PolicyPublisher::new(None);
        let cfg = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) }"#).unwrap();
        assert!(within("the commit", publisher.publish(Some(Arc::new(cfg)), || {})).await);
    }

    #[tokio::test]
    async fn the_watcher_ends_when_the_publisher_drops() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) }"#).unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(cfg)));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        client.live_until(&["x"]).await;
        drop(publisher);
        client.live_until(&[]).await;
    }

    #[cfg(feature = "pva-gateway")]
    fn nt(
        value: epics_pva_rs::pvdata::PvField,
        severity: Option<i32>,
    ) -> epics_pva_rs::pvdata::PvField {
        use epics_pva_rs::nt::Alarm;
        use epics_pva_rs::pvdata::{PvField, PvStructure};
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields.push(("value".into(), value));
        if let Some(severity) = severity {
            let alarm = Alarm {
                severity,
                ..Alarm::default()
            };
            root.fields
                .push(("alarm".into(), alarm.alarm_to_pv_field()));
        }
        PvField::Structure(root)
    }

    #[cfg(feature = "pva-gateway")]
    #[test]
    fn an_nt_update_reads_its_value_or_enum_index_with_its_severity() {
        use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};
        let double = |v| PvField::Scalar(ScalarValue::Double(v));
        assert_eq!(
            nt_reading(&nt(double(2.5), Some(2))),
            InpReading {
                value: 2.5,
                severity: AlarmSeverity::Major
            }
        );
        assert_eq!(
            nt_reading(&nt(double(1.0), None)),
            InpReading {
                value: 1.0,
                severity: AlarmSeverity::NoAlarm
            },
            "no alarm field reads as NO_ALARM"
        );
        assert_eq!(
            nt_reading(&nt(double(1.0), Some(7))).severity,
            AlarmSeverity::Invalid,
            "an out-of-range severity is INVALID"
        );
        let mut choice = PvStructure::new("enum_t");
        choice
            .fields
            .push(("index".into(), PvField::Scalar(ScalarValue::Int(3))));
        assert_eq!(
            nt_reading(&nt(PvField::Structure(choice), Some(0))).value,
            3.0,
            "an NTEnum reads as its index"
        );
    }

    /// A rule granted by a string input's number stops granting when the
    /// string no longer holds one, and grants again once it does.
    #[cfg(feature = "pva-gateway")]
    #[test]
    fn a_grant_ends_when_its_pva_input_stops_being_a_number() {
        use epics_pva_rs::pvdata::{PvField, ScalarValue};
        let config = parse_acf(
            "ASG(DEFAULT) { INPA(\"x\") RULE(1, READ) RULE(1, WRITE) { CALC(\"A=1\") } }",
        )
        .unwrap();
        let level_after = |text: &str| {
            let update = nt(PvField::Scalar(ScalarValue::String(text.into())), Some(0));
            config.deliver_input(b"DEFAULT", 0, InpEvent::Reading(nt_reading(&update)));
            config.check_access_asl("DEFAULT", "h", "u", 1)
        };
        assert_eq!(level_after("0"), AccessLevel::Read);
        assert_eq!(level_after("1"), AccessLevel::ReadWrite);
        assert_eq!(level_after("off"), AccessLevel::Read);
        assert_eq!(level_after("1"), AccessLevel::ReadWrite);
        assert_eq!(level_after(""), AccessLevel::Read);
    }

    /// A monitored input posts each update with its severity, and the
    /// channel's loss as [`InpEvent::Disconnected`].
    #[cfg(all(feature = "pva-gateway", tokio_backend))]
    #[tokio::test(flavor = "multi_thread")]
    async fn a_pva_input_posts_its_updates_and_its_disconnect() {
        use epics_pva_rs::client::PvaClient;
        use epics_pva_rs::nt::meta::alarm_desc;
        use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("alarm".into(), alarm_desc()),
            ]
            .into(),
        };
        let double = |v| PvField::Scalar(ScalarValue::Double(v));
        let pv = SharedPV::new();
        pv.open(desc, nt(double(1.0), Some(0))).unwrap();
        let source = SharedSource::new();
        source.add("AS:pva", pv.clone());
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated())
            .expect("upstream PVA server");
        let client = PvaInpClient::new(
            PvaClient::builder()
                .server_addr(server.tcp_addr())
                .timeout(fact_budget::FACT_BUDGET)
                .build(),
        );
        let (tx, mut posted) = mpsc::unbounded_channel();
        let _watch = client
            .watch("AS:pva", InpSink { channel: 0, tx })
            .await
            .expect("the monitor starts");
        let mut next = async || within("an INP post", posted.recv()).await.unwrap().1;

        assert_eq!(next().await, reading(1.0, AlarmSeverity::NoAlarm));
        pv.try_post(nt(double(2.0), Some(3)));
        assert_eq!(next().await, reading(2.0, AlarmSeverity::Invalid));
        pv.close();
        assert_eq!(next().await, InpEvent::Disconnected);
    }
}
