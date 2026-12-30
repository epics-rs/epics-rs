//! A gateway's ACF `INP*` inputs, read through the gateway's own client:
//! C ca-gateway's `gateAsCa.cc`, and p4p's ACF engine with its client context
//! (`gw.py:620-640`). What an update does to the policy is
//! [`AccessSecurityConfig::deliver_input`]'s; this owns only the channels.

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Instant, Reactor, TaskHandle, deadline_from_now, sleep_until};
#[cfg(feature = "pva-gateway")]
use epics_base_rs::server::access_security::InpReading;
use epics_base_rs::server::access_security::{AccessSecurityConfig, InpEvent};
#[cfg(feature = "pva-gateway")]
use epics_base_rs::server::record::AlarmSeverity;
use tokio::sync::watch;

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
/// after each later burst of updates that changed a rule, for whatever holds
/// rights computed from the policy. Before then updates reach the policy's
/// state but not `changed`, as `gateAsCa.cc`'s callbacks skip `asComputeAsg`
/// until `ready`.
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
                    let moved = served.as_mut().is_some_and(|s| s.deliver(batch));
                    if ready && moved {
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
            if slot.awaiting {
                // As p4p's `monitor` starts (`client/thread.py:58-61`).
                slot.deliver(&config, InpEvent::Disconnected);
            }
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

    /// Updates in arrival order, each into every input its channel feeds;
    /// true when any changed a rule.
    fn deliver(&mut self, batch: Vec<(usize, InpEvent)>) -> bool {
        let mut changed = false;
        for (channel, event) in batch {
            let channel = &mut self.channels[channel];
            channel.connected = !matches!(event, InpEvent::Disconnected);
            if std::mem::take(&mut channel.awaiting)
                && let Some(wait) = &mut self.wait
            {
                wait.awaited -= 1;
            }
            changed |= channel.deliver(&self.config, event);
        }
        changed
    }
}

impl InpChannel {
    fn deliver(&self, config: &AccessSecurityConfig, event: InpEvent) -> bool {
        self.inputs.iter().fold(false, |changed, (asg, index)| {
            config.deliver_input(asg, *index, event) | changed
        })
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
                move |_, value| {
                    if let Some(event) = nt_event(value) {
                        sink.post(event);
                    }
                },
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

/// What an update is to the policy. One without a `value` field says nothing
/// of the input.
#[cfg(feature = "pva-gateway")]
fn nt_event(update: &epics_pva_rs::pvdata::PvField) -> Option<InpEvent> {
    let epics_pva_rs::pvdata::PvField::Structure(root) = update else {
        return None;
    };
    let value = root.get_field("value")?;
    Some(InpEvent::Pva {
        reading: nt_reading(root, value),
        number: p4p_number(&root.struct_id, value),
    })
}

/// An NT update as an input reading: `value`, or an NTEnum's `value.index`,
/// with `alarm.severity`, `NO_ALARM` when the structure has no alarm.
#[cfg(feature = "pva-gateway")]
fn nt_reading(
    root: &epics_pva_rs::pvdata::PvStructure,
    value: &epics_pva_rs::pvdata::PvField,
) -> Option<InpReading> {
    use epics_pva_rs::pvdata::{PvField, convert};
    let value = match value {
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

/// The number p4p has for the `value` of a structure called `struct_id`: its
/// client makes a Python value of the NT types it knows by name
/// (`nt/__init__.py:26-31`), and `_var_update` calls `float` on that, 0 when
/// it is no number. None where that depends on the numpy it runs on, or where
/// the value does not fit the name, which ends p4p's subscription.
#[cfg(feature = "pva-gateway")]
fn p4p_number(struct_id: &str, value: &epics_pva_rs::pvdata::PvField) -> Option<f64> {
    use epics_pva_rs::pvdata::{PvField, ScalarValue};
    // An array of one is that number to an older numpy and none to a newer.
    let array = |len: usize| (len > 1).then_some(0.0);
    match (struct_id, value) {
        ("epics:nt/NTScalar:1.0" | "epics:nt/NTScalarArray:1.0", value) => match value {
            PvField::Scalar(ScalarValue::String(text)) => python_float(text.as_bytes()),
            PvField::Scalar(number) => scalar_f64(number),
            PvField::ScalarArray(elements) => array(elements.len()),
            PvField::ScalarArrayTyped(elements) => array(elements.len()),
            _ => None,
        },
        ("epics:nt/NTEnum:1.0", PvField::Structure(choice)) => {
            choice.get_field("choices")?;
            match choice.get_field("index")? {
                PvField::Scalar(ScalarValue::Int(index)) => Some(f64::from(*index)),
                _ => None,
            }
        }
        ("epics:nt/NTEnum:1.0" | "epics:nt/NTNDArray:1.0", _) => None,
        _ => Some(0.0),
    }
}

/// Python's `float(text or 0.0)`, 0 when it raises. None for a text with a NUL
/// or one that is not ASCII, whose digits and blanks Python knows more of.
#[cfg(feature = "pva-gateway")]
fn python_float(text: &[u8]) -> Option<f64> {
    let text = std::str::from_utf8(text)
        .ok()
        .filter(|t| t.is_ascii() && !t.contains('\0'))?;
    let text = text.trim_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
    let digit = |at: Option<usize>| {
        at.and_then(|at| text.as_bytes().get(at))
            .is_some_and(u8::is_ascii_digit)
    };
    let underscores_between_digits = text
        .match_indices('_')
        .all(|(at, _)| digit(at.checked_sub(1)) && digit(Some(at + 1)));
    let number = underscores_between_digits
        .then(|| text.replace('_', "").parse().ok())
        .flatten();
    Some(number.unwrap_or(0.0))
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
    use epics_base_rs::server::access_security::{AccessLevel, InpReading, parse_acf};
    use epics_base_rs::server::record::AlarmSeverity;

    use super::recording::Recording;
    use super::*;

    // RTEMS-EXEC-MODEL-ALLOW(12): checked - these run and pass in the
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
    async fn only_updates_that_change_a_rule_are_told() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) INPB(y) RULE(1,WRITE) { CALC("A=1") } }"#).unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(cfg.clone())));
        let client = Recording::new();
        let told = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let count = told.clone();
        spawn_inp_watcher(
            &crate::test_reactor(),
            publisher.subscribe(),
            client.clone(),
            move || {
                count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            },
        );
        let post = |name, value| {
            client
                .sink(name)
                .post(reading(value, AlarmSeverity::NoAlarm))
        };
        client.live_until(&["x", "y"]).await;
        post("x", 1.0);
        post("y", 0.0);
        within("the first readings", publisher.served()).await;
        let mut marks = 0.0;
        for (what, value, count) in [
            ("the first readings", 1.0, 1),
            ("the rule fails", 2.0, 2),
            ("and still does", 3.0, 2),
            ("it passes", 1.0, 3),
        ] {
            post("x", value);
            // `y` is in no rule. Its second value is delivered only after the
            // burst with `x`'s was told.
            for _ in 0..2 {
                marks += 1.0;
                post("y", marks);
                within("y's delivery", async {
                    while cfg.asg[b"G".as_slice()].state().value(1) != marks {
                        tokio::task::yield_now().await;
                    }
                })
                .await;
            }
            assert_eq!(
                told.load(std::sync::atomic::Ordering::SeqCst),
                count,
                "{what}"
            );
        }
    }

    #[tokio::test]
    async fn posts_queued_when_the_last_sink_goes_are_delivered_in_order() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) INPB(y) RULE(1,READ) }"#).unwrap();
        let client = Recording::new();
        let mut served = Some(Served::attach(Arc::new(cfg), client.as_ref()).await);
        let posts = [("x", 0, 1.0), ("y", 1, 2.0), ("x", 0, 3.0)];
        for (name, _, value) in posts {
            client
                .sink(name)
                .post(reading(value, AlarmSeverity::NoAlarm));
        }
        drop(client);
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert_eq!(
            std::pin::pin!(updates(&mut served)).poll(&mut cx),
            std::task::Poll::Ready(
                posts
                    .map(|(_, channel, value)| (channel, reading(value, AlarmSeverity::NoAlarm)))
                    .to_vec()
            )
        );
        assert!(
            std::pin::pin!(updates(&mut served))
                .poll(&mut cx)
                .is_pending(),
            "no sink left is no update"
        );
    }

    /// C `asComputeAsgPvt` runs on every event: with `VAL` in a CALC, one
    /// between two others decides.
    #[tokio::test]
    async fn a_rule_that_reads_its_last_result_sees_every_value_queued() {
        let cfg = Arc::new(
            parse_acf(r#"ASG(G) { INPA(x) RULE(1,WRITE) { CALC("A<10&&(VAL||A<5)") } }"#).unwrap(),
        );
        let client = Recording::new();
        let mut served = Some(Served::attach(cfg.clone(), client.as_ref()).await);
        let mut access = async |values: &[f64]| {
            for &value in values {
                client
                    .sink("x")
                    .post(reading(value, AlarmSeverity::NoAlarm));
            }
            let batch = updates(&mut served).await;
            served.as_mut().unwrap().deliver(batch);
            cfg.check_access_asl("G", "h", "u", 1)
        };
        assert_eq!(access(&[4.0]).await, AccessLevel::ReadWrite);
        assert_eq!(access(&[7.0]).await, AccessLevel::ReadWrite);
        assert_eq!(access(&[12.0, 7.0]).await, AccessLevel::NoAccess);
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

    /// What C's rules get of an update.
    #[cfg(feature = "pva-gateway")]
    fn cs(update: &epics_pva_rs::pvdata::PvField) -> Option<InpReading> {
        match nt_event(update).expect("the update has a value") {
            InpEvent::Pva { reading, .. } => reading,
            other => panic!("{other:?}"),
        }
    }

    #[cfg(feature = "pva-gateway")]
    #[test]
    fn an_nt_update_reads_its_value_or_enum_index_with_its_severity() {
        use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};
        let double = |v| PvField::Scalar(ScalarValue::Double(v));
        assert_eq!(
            cs(&nt(double(2.5), Some(2))),
            Some(InpReading {
                value: 2.5,
                severity: AlarmSeverity::Major
            })
        );
        assert_eq!(
            cs(&nt(double(1.0), None)),
            Some(InpReading {
                value: 1.0,
                severity: AlarmSeverity::NoAlarm
            }),
            "no alarm field reads as NO_ALARM"
        );
        assert_eq!(
            cs(&nt(double(1.0), Some(7))).map(|r| r.severity),
            Some(AlarmSeverity::Invalid),
            "an out-of-range severity is INVALID"
        );
        let mut choice = PvStructure::new("enum_t");
        choice
            .fields
            .push(("index".into(), PvField::Scalar(ScalarValue::Int(3))));
        assert_eq!(
            cs(&nt(PvField::Structure(choice), Some(0))).map(|r| r.value),
            Some(3.0),
            "an NTEnum reads as its index"
        );
        let text = PvField::Scalar(ScalarValue::String("x".into()));
        assert_eq!(cs(&nt(text, Some(0))), None, "no number, no reading");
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
            config.deliver_input(b"DEFAULT", 0, nt_event(&update).unwrap());
            config.check_access_asl("DEFAULT", "h", "u", 1)
        };
        assert_eq!(level_after("0"), AccessLevel::Read);
        assert_eq!(level_after("1"), AccessLevel::ReadWrite);
        assert_eq!(level_after("off"), AccessLevel::Read);
        assert_eq!(level_after("1"), AccessLevel::ReadWrite);
        assert_eq!(level_after(""), AccessLevel::Read);
    }

    /// p4p's number is `float(value or 0.0)` of what its client makes of the
    /// update: measured with p4p 4.2 on Python 3.12.
    #[cfg(feature = "pva-gateway")]
    #[test]
    fn an_nt_update_has_p4ps_number() {
        use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};
        let text = |t: &str| PvField::Scalar(ScalarValue::String(t.into()));
        let int = |n| PvField::Scalar(ScalarValue::Int(n));
        let array = |n| PvField::ScalarArray(vec![ScalarValue::Double(5.0); n]);
        let choice = |fields: Vec<(&str, PvField)>| {
            let mut choice = PvStructure::new("enum_t");
            for (name, field) in fields {
                choice.fields.push((name.into(), field));
            }
            PvField::Structure(choice)
        };
        let choices = || PvField::ScalarArray(vec![ScalarValue::String("a".into())]);
        let (scalar, enumeration) = ("epics:nt/NTScalar:1.0", "epics:nt/NTEnum:1.0");
        for (id, value, number) in [
            (scalar, PvField::Scalar(ScalarValue::Double(2.5)), Some(2.5)),
            (
                scalar,
                PvField::Scalar(ScalarValue::Boolean(true)),
                Some(1.0),
            ),
            (scalar, int(-3), Some(-3.0)),
            (scalar, text("5"), Some(5.0)),
            (scalar, text(" 5.\n"), Some(5.0)),
            (scalar, text("1_0"), Some(10.0)),
            (scalar, text("1e999"), Some(f64::INFINITY)),
            (scalar, text(""), Some(0.0)),
            (scalar, text("on"), Some(0.0)),
            (scalar, text("0x10"), Some(0.0)),
            (scalar, text("1__0"), Some(0.0)),
            (scalar, text("_1"), Some(0.0)),
            (scalar, text("\u{665}"), None),
            (scalar, array(2), Some(0.0)),
            (scalar, array(1), None),
            (scalar, choice(vec![("index", int(3))]), None),
            ("epics:nt/NTScalarArray:1.0", array(2), Some(0.0)),
            (
                enumeration,
                choice(vec![("index", int(3)), ("choices", choices())]),
                Some(3.0),
            ),
            (enumeration, choice(vec![("index", int(3))]), None),
            (enumeration, int(3), None),
            ("epics:nt/NTNDArray:1.0", array(2), None),
            // p4p unwraps no other name: it is no number to `float`.
            ("epics:nt/NTScalar:1.1", int(5), Some(0.0)),
            ("", int(5), Some(0.0)),
        ] {
            let mut root = PvStructure::new(id);
            root.fields.push(("value".into(), value.clone()));
            let event = nt_event(&PvField::Structure(root));
            let Some(InpEvent::Pva { number: ours, .. }) = event else {
                panic!("{event:?}");
            };
            assert_eq!(ours, number, "{id} {value:?}");
        }
        let mut alarm_alone = PvStructure::new(scalar);
        let alarm = epics_pva_rs::nt::Alarm::default().alarm_to_pv_field();
        alarm_alone.fields.push(("alarm".into(), alarm));
        let update = PvField::Structure(alarm_alone);
        assert_eq!(nt_event(&update), None, "it says nothing of the value");
    }

    /// p4p's subscription starts disconnected, which is a 0. Before anybody
    /// subscribes there is no number at all.
    #[cfg(feature = "pva-gateway")]
    #[tokio::test]
    async fn a_watched_input_is_zero_to_p4ps_rules_until_it_posts() {
        use epics_base_rs::server::access_security::{AccessGate, new_acf_cell, parse_p4p_acf};
        let acf = r#"ASG(G) { INPA(x) RULE(1,PUT) { CALC("A==0") } }"#;
        let cfg = parse_p4p_acf(acf, |_| Default::default()).unwrap();
        let gate = AccessGate::required(
            new_acf_cell(Some(cfg.clone())),
            Arc::new(|name| Box::pin(async move { (name.to_string(), 0) })),
        );
        let puts = async || gate.check("G", "h", "u", "ca", "").await.allows_put();
        assert!(!puts().await, "nobody reads x");

        let publisher = PolicyPublisher::new(Some(Arc::new(cfg)));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        within("the zero", async {
            while !puts().await {
                gate.bump_acl_version();
                tokio::task::yield_now().await;
            }
        })
        .await;
        client.sink("x").post(InpEvent::Pva {
            reading: None,
            number: Some(5.0),
        });
        within("the first number", async {
            while puts().await {
                gate.bump_acl_version();
                tokio::task::yield_now().await;
            }
        })
        .await;
    }

    /// A string input that turns from a number to a text ends what the number
    /// granted, by C's words and by p4p's.
    #[cfg(feature = "pva-gateway")]
    #[tokio::test]
    async fn a_text_ends_what_the_number_before_it_granted() {
        use epics_base_rs::server::access_security::{AccessGate, new_acf_cell, parse_p4p_acf};
        use epics_pva_rs::pvdata::{PvField, ScalarValue};
        for word in ["WRITE", "PUT"] {
            let acf = format!(r#"ASG(G) {{ INPA(x) RULE(1,{word}) {{ CALC("A") }} }}"#);
            let cfg = parse_p4p_acf(acf, |_| Default::default()).unwrap();
            let gate = AccessGate::required(
                new_acf_cell(Some(cfg.clone())),
                Arc::new(|name| Box::pin(async move { (name.to_string(), 0) })),
            );
            for (text, puts) in [("1", true), ("abc", false), ("1", true), ("", false)] {
                let update = nt(PvField::Scalar(ScalarValue::String(text.into())), Some(0));
                cfg.deliver_input(b"G", 0, nt_event(&update).unwrap());
                gate.bump_acl_version();
                let checked = gate.check("G", "h", "u", "ca", "").await;
                assert_eq!(checked.allows_put(), puts, "{word} at '{text}'");
            }
        }
    }

    /// A value that is no number is still an update: the channel is connected
    /// and a new load need not wait for it any longer.
    #[cfg(feature = "pva-gateway")]
    #[tokio::test]
    async fn a_value_that_is_no_number_is_a_first_reading() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) INPB(y) RULE(1,READ) }"#).unwrap();
        let publisher = PolicyPublisher::new(Some(Arc::new(cfg)));
        let client = Recording::new();
        watcher(publisher.subscribe(), client.clone());
        client.live_until(&["x", "y"]).await;
        client.sink("x").post(InpEvent::Pva {
            reading: None,
            number: Some(0.0),
        });
        client.sink("y").post(InpEvent::Disconnected);
        within("the first readings", publisher.served()).await;
        assert_eq!(
            client.reports(),
            [[("x".to_owned(), true), ("y".to_owned(), false)]]
        );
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

        let both = |value, severity| InpEvent::Pva {
            reading: Some(InpReading { value, severity }),
            number: Some(value),
        };
        assert_eq!(next().await, both(1.0, AlarmSeverity::NoAlarm));
        pv.try_post(nt(double(2.0), Some(3)));
        assert_eq!(next().await, both(2.0, AlarmSeverity::Invalid));
        // `alarm.severity` alone goes over the wire.
        let mut severity = epics_pva_rs::proto::BitSet::new();
        severity.set(3);
        pv.post_delta(&severity, &nt(double(9.0), Some(1))).unwrap();
        assert_eq!(next().await, both(2.0, AlarmSeverity::Minor));
        pv.close();
        assert_eq!(next().await, InpEvent::Disconnected);
    }
}
