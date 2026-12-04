//! A gateway's ACF `INP*` inputs, read through the gateway's own client:
//! C ca-gateway's `gateAsCa.cc`, and p4p's ACF engine with its client context
//! (`gw.py:620-640`). What an update does to the policy is
//! [`AccessSecurityConfig::deliver_input`]'s; this owns only the channels.

use std::sync::Arc;

use epics_base_rs::runtime::task::{Reactor, TaskHandle};
use epics_base_rs::server::access_security::{AccessSecurityConfig, InpEvent};
use tokio::sync::{mpsc, watch};

/// The policy a gateway publishes, `None` while it enforces none. The
/// watcher serving it ends when the sender drops.
pub type PolicyFeed = watch::Receiver<Option<Arc<AccessSecurityConfig>>>;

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
}

/// Serve the inputs of each policy `policy` publishes through `client`, one
/// subscription per distinct channel name, until the publisher drops.
///
/// A new load replaces every subscription, as `gateAs::reInitialize` clears
/// the old channels before it creates the new ones; a republish of the same
/// load keeps them and the state their updates built. `changed` runs after
/// each publication (C's `asComputeAllAsg` at the end of `gateAsCa`) and after
/// each burst of updates, for whatever holds rights computed from the policy.
pub fn spawn_inp_watcher(
    reactor: &Reactor,
    policy: PolicyFeed,
    client: Arc<dyn InpClient>,
    changed: impl Fn() + Send + Sync + 'static,
) -> TaskHandle<()> {
    reactor.spawn(serve_inputs(policy, client, changed))
}

async fn serve_inputs(mut policy: PolicyFeed, client: Arc<dyn InpClient>, changed: impl Fn()) {
    let mut served: Option<Served> = None;
    loop {
        let next = policy.borrow_and_update().clone();
        match (next, &mut served) {
            (Some(next), Some(s)) if next.same_load(&s.config) => s.config = next,
            (next, _) => {
                served = None;
                if let Some(config) = next {
                    served = Some(Served::attach(config, client.as_ref()).await);
                }
            }
        }
        changed();
        loop {
            tokio::select! {
                biased;
                published = policy.changed() => {
                    if published.is_err() {
                        return;
                    }
                    break;
                }
                batch = updates(&mut served) => {
                    if let Some(s) = &served {
                        s.deliver(batch);
                    }
                    changed();
                }
            }
        }
    }
}

/// The channels serving one load.
struct Served {
    config: Arc<AccessSecurityConfig>,
    channels: Vec<InpChannel>,
    updates: mpsc::UnboundedReceiver<(usize, InpEvent)>,
}

struct InpChannel {
    name: String,
    /// `(ASG, INP index)` of every input reading this channel.
    inputs: Vec<(Vec<u8>, u8)>,
    _watch: Option<InpWatch>,
}

impl Served {
    async fn attach(config: Arc<AccessSecurityConfig>, client: &dyn InpClient) -> Self {
        let mut channels: Vec<InpChannel> = Vec::new();
        for input in config.inputs() {
            let ix = match channels.iter().position(|c| c.name == input.link) {
                Some(ix) => ix,
                None => {
                    channels.push(InpChannel {
                        name: input.link.to_owned(),
                        inputs: Vec::new(),
                        _watch: None,
                    });
                    channels.len() - 1
                }
            };
            channels[ix].inputs.push((input.asg.to_vec(), input.index));
        }
        let (tx, updates) = mpsc::unbounded_channel();
        for (channel, slot) in channels.iter_mut().enumerate() {
            let sink = InpSink {
                channel,
                tx: tx.clone(),
            };
            slot._watch = client.watch(&slot.name, sink).await;
        }
        Self {
            config,
            channels,
            updates,
        }
    }

    /// Updates in arrival order, each into every input its channel feeds.
    fn deliver(&self, batch: Vec<(usize, InpEvent)>) {
        for (channel, event) in batch {
            for (asg, index) in &self.channels[channel].inputs {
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
        live: Arc<watch::Sender<Vec<String>>>,
        sinks: parking_lot::Mutex<HashMap<String, InpSink>>,
    }

    impl Recording {
        pub(crate) fn new() -> Arc<Self> {
            Arc::new(Self {
                watched: Default::default(),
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
                std::time::Duration::from_secs(5),
                live.wait_for(|live| live.iter().map(String::as_str).eq(names.iter().copied())),
            )
            .await
            .unwrap_or_else(|_| panic!("live subscriptions never became {names:?}"))
            .expect("the recording client is alive");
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
    }
}

#[cfg(test)]
mod tests {
    use epics_base_rs::server::access_security::{InpReading, parse_acf};
    use epics_base_rs::server::record::AlarmSeverity;

    use super::recording::Recording;
    use super::*;

    /// A watcher over `policy`, and the count of its change signals.
    fn watcher(policy: PolicyFeed, client: Arc<Recording>) -> watch::Receiver<usize> {
        let (count, signals) = watch::channel(0);
        spawn_inp_watcher(&crate::test_reactor(), policy, client, move || {
            count.send_modify(|n| *n += 1)
        });
        signals
    }

    async fn signalled(signals: &mut watch::Receiver<usize>, n: usize) {
        tokio::time::timeout(
            std::time::Duration::from_secs(5),
            signals.wait_for(|got| *got >= n),
        )
        .await
        .unwrap_or_else(|_| panic!("change signal {n} never came"))
        .expect("the watcher signals");
    }

    #[tokio::test]
    async fn a_republish_of_the_same_load_keeps_the_subscriptions() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) INPB(y) INPC(x) RULE(1,WRITE) { CALC("A=1") } }"#)
            .unwrap();
        let (publish, policy) = watch::channel(Some(Arc::new(cfg.clone())));
        let client = Recording::new();
        let mut signals = watcher(policy, client.clone());
        client.live_until(&["x", "y"]).await;
        signalled(&mut signals, 1).await;

        client.sink("x").post(InpEvent::Reading(InpReading {
            value: 1.0,
            severity: AlarmSeverity::NoAlarm,
        }));
        signalled(&mut signals, 2).await;
        let group = &cfg.asg[b"G".as_slice()];
        assert_eq!(group.inp_bad(), 0b010, "x feeds A and C, y has not posted");

        publish.send_replace(Some(Arc::new(cfg.clone())));
        signalled(&mut signals, 3).await;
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
    async fn the_watcher_ends_when_the_publisher_drops() {
        let cfg = parse_acf(r#"ASG(G) { INPA(x) RULE(1,READ) }"#).unwrap();
        let (publish, policy) = watch::channel(Some(Arc::new(cfg)));
        let client = Recording::new();
        let _signals = watcher(policy, client.clone());
        client.live_until(&["x"]).await;
        drop(publish);
        client.live_until(&[]).await;
    }
}
