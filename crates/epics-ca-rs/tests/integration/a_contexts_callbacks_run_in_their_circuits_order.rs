//! The callbacks of a record's CA client run in the order their circuit
//! delivered what they are called with, whichever of its channels that is
//! for, connects and disconnects among it: libca runs them on the circuit's
//! thread as it reads (`tcpiiu.cpp`, `cac::eventRespAction`). A soft motor
//! that is called with "done" before the position sent ahead of it takes the
//! old position for its last.

#![cfg(feature = "client-core")]

use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder};
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, ClientSubscription, Connection, Ordered, OrderedSubscription,
    PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, EpicsValue};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{ECA_NORMAL, ECA_PUTFAIL};
use fact_budget::FACT_BUDGET;

use raw_ca::scripted::{DBE_VALUE, Hold, Server};

/// A client context and what its callbacks were called with, in their order.
struct Client {
    server: Arc<Server>,
    context: CaClientContext,
    called: Sender<String>,
    calls: Receiver<String>,
    hold: Hold,
    _db: Arc<PvDatabase>,
}

fn says(name: &str, event: CaResult<Snapshot>) -> String {
    match event {
        Ok(event) => format!("{name}={}", event.value.to_f64().expect("a number")),
        Err(CaError::Disconnected) => format!("{name} gone"),
        Err(e) => format!("{name}: {e}"),
    }
}

impl Client {
    async fn new(server: Arc<Server>, hold: &'static str) -> Self {
        let (db, _) = IocBuilder::new().build().await.expect("an IOC");
        install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
        db.scan_control().run();
        let context = db.ca_client();
        let (called, calls) = channel();
        Self {
            hold: Hold::new(server.clone(), &context, hold).await,
            server,
            context,
            called,
            calls,
            _db: db,
        }
    }

    async fn channel(&self, name: &str) -> Arc<dyn ClientChannel> {
        let channel = self.context.create_channel(name).await;
        channel.expect("the network's client")
    }

    async fn subscribe(&self, ch: &dyn ClientChannel, name: &'static str) -> ClientSubscription {
        let called = self.called.clone();
        let callback = move |event| called.send(says(name, event)).unwrap();
        let sub = ch
            .subscribe(DBR_TIME_DOUBLE, 1, DBE_VALUE, Box::new(callback))
            .await
            .expect("a subscription");
        self.expect([format!("{name}=0")]);
        sub
    }

    async fn subscribe_ordered(
        &self,
        ch: &dyn ClientChannel,
        name: &'static str,
    ) -> OrderedSubscription {
        let called = self.called.clone();
        let callback = move |call| {
            let what = match call {
                Ordered::Event(event) => says(name, event),
                Ordered::Read(read) => says(&format!("{name} read"), Ok(read)),
                Ordered::ReadDone(done) => format!("{name} done: {done:?}"),
            };
            called.send(what).unwrap()
        };
        let sub = ch
            .subscribe_ordered(DBR_TIME_DOUBLE, 1, DBE_VALUE, Box::new(callback))
            .await
            .expect("a subscription");
        self.expect([format!("{name}=0")]);
        sub
    }

    fn handler(&self, ch: &dyn ClientChannel, name: &'static str) -> ClientSubscription {
        let called = self.called.clone();
        let handler = move |connection| {
            let is = match connection {
                Connection::Connected(_) => "up",
                Connection::Disconnected => "down",
            };
            called.send(format!("{name} {is}")).unwrap()
        };
        let sub = ch.subscribe_connection(Box::new(handler)).expect("handler");
        self.expect([format!("{name} up")]);
        sub
    }

    /// Sends a get, its answer called as `name`'s.
    async fn get(&self, ch: &dyn ClientChannel, name: &'static str) {
        let called = self.called.clone();
        let done = move |got| {
            let got = match got {
                Ok(got) => says(name, Ok(got)),
                Err(e) => format!("{name}: {e}"),
            };
            called.send(got).unwrap()
        };
        let sent = ch.get_callback(DBR_TIME_DOUBLE, 1, Box::new(done)).await;
        sent.expect("a get sent");
    }

    /// Sends a put, its answer called as `name`'s.
    async fn put(&self, ch: &dyn ClientChannel, name: &'static str) {
        let called = self.called.clone();
        let done = move |put| called.send(format!("{name}: {put:?}")).unwrap();
        let sent = ch.put_callback(EpicsValue::Double(1.0), Box::new(done));
        sent.await.expect("a put sent");
    }

    /// The next calls made.
    fn expect<S: Into<String>>(&self, calls: impl IntoIterator<Item = S>) {
        for expected in calls {
            let made = self.calls.recv_timeout(FACT_BUDGET);
            assert_eq!(made.as_deref(), Ok(expected.into().as_str()));
        }
    }
}

/// Runs `body` with a client of the one server of a process of its own.
fn with_client(behind_reconnect: Option<(&'static str, f64)>, body: impl AsyncFnOnce(&Client)) {
    let Some(server) = Server::start(behind_reconnect) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(async { body(&Client::new(server, "H").await).await });
}

/// The motor's case both ways round: whichever channel was subscribed first,
/// and with one channel subscribed twice.
#[test]
fn the_values_of_two_channels_are_called_in_the_order_sent() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _a = client.subscribe(&*a, "A").await;
        let _b = client.subscribe(&*b, "B").await;
        let _a2 = client.subscribe(&*a, "A2").await;
        let circuit = async || client.server.monitored("AB").await;
        client
            .hold
            .during(async || {
                let circuit = circuit().await;
                let sent = [("A", 1.0), ("A", 2.0), ("B", 1.0), ("A", 3.0)];
                circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
            })
            .await;
        client.expect(["A=1", "A2=1", "A=2", "A2=2", "B=1", "A=3", "A2=3"]);
        client
            .hold
            .during(async || {
                let circuit = circuit().await;
                let sent = [("B", 2.0), ("B", 3.0), ("A", 4.0), ("B", 4.0)];
                circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
            })
            .await;
        client.expect(["B=2", "B=3", "A=4", "A2=4", "B=4"]);
    });
}

/// An ended subscription's waiting events are not called, and the others'
/// keep their order.
#[test]
fn a_subscription_dropped_with_values_waiting_is_not_called() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let sub_a = client.subscribe(&*a, "A").await;
        let _b = client.subscribe(&*b, "B").await;
        let _a2 = client.subscribe(&*a, "A2").await;
        client
            .hold
            .during(async || {
                {
                    let circuit = client.server.monitored("AB").await;
                    let sent = [("A", 1.0), ("B", 1.0), ("A", 2.0)];
                    circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
                }
                client.hold.answered().await;
                drop(sub_a);
            })
            .await;
        client.expect(["A2=1", "B=1", "A2=2"]);
    });
}

/// An ordered subscription's read is called where the circuit answered it.
#[test]
fn a_reads_answer_is_called_in_its_place_among_the_events() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let sub_a = client.subscribe_ordered(&*a, "A").await;
        let _b = client.subscribe(&*b, "B").await;
        client
            .hold
            .during(async || {
                sub_a.read(1).expect("a network read").await;
                let mut circuit = client.server.read("A").await;
                let read = circuit.read("A", 9.0);
                let events = [("A", 1.0), ("B", 1.0), ("A", 2.0), ("B", 2.0)];
                let [a1, b1, a2, b2] = events.map(|(name, value)| circuit.event(name, value));
                circuit.segment([a1, b1, read, b2, a2]);
            })
            .await;
        client.expect(["A=1", "B=1", "A read=9", "A done: Ok(())", "B=2", "A=2"]);
    });
}

/// A get's answer is no newer than the event behind it: stored after it, a
/// sequencer's variable would keep the older value.
#[test]
fn a_gets_answer_is_called_in_its_place_among_the_events() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _a = client.subscribe(&*a, "A").await;
        let _b = client.subscribe(&*b, "B").await;
        client
            .hold
            .during(async || {
                client.get(&*a, "get").await;
                let mut circuit = client.server.read("A").await;
                let get = circuit.read("A", 1.0);
                let events = [("A", 1.0), ("B", 1.0), ("A", 2.0), ("B", 2.0)];
                let [a1, b1, a2, b2] = events.map(|(name, value)| circuit.event(name, value));
                circuit.segment([a1, b1, get, a2, b2]);
            })
            .await;
        client.expect(["A=1", "B=1", "get=1", "A=2", "B=2"]);
    });
}

/// A record put reads done behind the values its processing posted, whether
/// it succeeded or not.
#[test]
fn a_puts_answer_is_called_in_its_place_among_the_events() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        for (status, says) in [
            (ECA_NORMAL, "put: Ok(())".to_string()),
            (
                ECA_PUTFAIL,
                format!(
                    "put: {:?}",
                    Err::<(), _>(CaError::WriteFailed(ECA_PUTFAIL).to_string())
                ),
            ),
        ] {
            client
                .hold
                .during(async || {
                    client.put(&*a, "put").await;
                    let mut circuit = client.server.written("A").await;
                    let put = circuit.written("A", status);
                    let [b1, b2] = [1.0, 2.0].map(|value| circuit.event("B", value));
                    circuit.segment([b1, put, b2]);
                })
                .await;
            client.expect(["B=1", says.as_str(), "B=2"]);
        }
    });
}

/// A get's answer waits for no other circuit's events: the circuits take
/// turns, and the last was A's.
#[test]
fn a_gets_answer_is_not_behind_another_circuits_events() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("b").await);
        let _a = client.subscribe(&*a, "A").await;
        let _b = client.subscribe(&*b, "b").await;
        client
            .hold
            .during(async || {
                {
                    let circuit = client.server.monitored("A").await;
                    circuit.segment([1.0, 2.0, 3.0].map(|value| circuit.event("A", value)));
                }
                client.hold.answered().await;
                client.get(&*b, "get").await;
                {
                    let mut circuit = client.server.read("b").await;
                    let get = circuit.read("b", 1.0);
                    circuit.segment([get]);
                }
                client.server.reads(&*b, "b").await;
            })
            .await;
        client.expect(["get=1", "A=1", "A=2", "A=3"]);
    });
}

/// A callback that waits holds up the answers of its own context only.
#[test]
fn a_waiting_callback_holds_up_no_other_contexts_answers() {
    with_client(None, async |client| {
        let other = Client::new(client.server.clone(), "h").await;
        let b = other.channel("b").await;
        let _b = other.subscribe(&*b, "b").await;
        client
            .hold
            .during(async || {
                other.get(&*b, "get").await;
                other.put(&*b, "put").await;
                {
                    let mut circuit = client.server.written("b").await;
                    let (get, put) = (circuit.read("b", 1.0), circuit.written("b", ECA_NORMAL));
                    circuit.segment([get, put]);
                }
                other.expect(["get=1", "put: Ok(())"]);
            })
            .await;
    });
}

/// A disconnect answers what it left unanswered in the order asked, ahead of
/// the channel's handler and of its next connection.
#[test]
fn a_disconnect_answers_the_requests_before_the_handler_hears_of_it() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        let _handler = client.handler(&*a, "A");
        client
            .hold
            .during(async || {
                for name in ["get 1", "get 2"] {
                    client.get(&*a, name).await;
                }
                client.put(&*a, "put").await;
                client.get(&*a, "get 3").await;
                let circuit = client.server.written("A").await;
                let [b1, b2] = [1.0, 2.0].map(|value| circuit.event("B", value));
                circuit.segment([b1, circuit.disconnect("A"), b2]);
            })
            .await;
        let lost = CaError::Disconnected.to_string();
        client.expect([
            "B=1".to_string(),
            format!("get 1: {lost}"),
            format!("get 2: {lost}"),
        ]);
        client.expect([
            format!("put: {:?}", Err::<(), _>(&lost)),
            format!("get 3: {lost}"),
        ]);
        client.expect(["A down", "B=2", "A up"]);
    });
}

/// A channel dropped with its answers waiting is told none, as one
/// `ca_clear_channel` ends.
#[test]
fn a_dropped_channels_waiting_answers_are_not_called() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        client
            .hold
            .during(async || {
                client.get(&*a, "get").await;
                client.put(&*a, "put").await;
                {
                    let mut circuit = client.server.written("A").await;
                    let get = circuit.read("A", 1.0);
                    circuit.segment([get, circuit.event("B", 1.0)]);
                }
                client.hold.answered().await;
                drop(a);
            })
            .await;
        client.expect(["B=1"]);
    });
}

/// A channel its server takes down and brings back, among another's values.
#[test]
fn a_channels_connection_is_called_in_its_place_among_anothers_values() {
    with_client(Some(("B", 4.0)), async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        let _a = client.subscribe(&*a, "A").await;
        let _handler = client.handler(&*a, "A");
        client
            .hold
            .during(async || {
                {
                    let circuit = client.server.monitored("AB").await;
                    let [b1, b2, b3] = [1.0, 2.0, 3.0].map(|value| circuit.event("B", value));
                    circuit.segment([b1, b2, circuit.disconnect("A"), b3]);
                }
                let circuit = client.server.reconnected("A").await;
                circuit.segment([circuit.event("A", 5.0), circuit.event("B", 5.0)]);
            })
            .await;
        client.expect(["B=1", "B=2", "A gone", "A down", "B=3"]);
        client.expect(["A up", "B=4", "A=5", "B=5"]);
    });
}

/// Both channels' losses are behind what the lost circuit had delivered, and
/// each channel's loss is ahead of what the next circuit delivers for it.
#[test]
fn a_lost_circuit_is_called_behind_its_values() {
    with_client(None, async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        let _a = client.subscribe(&*a, "A").await;
        let _handler = client.handler(&*a, "A");
        client
            .hold
            .during(async || {
                {
                    let mut circuit = client.server.monitored("AB").await;
                    let sent = [("A", 1.0), ("B", 1.0), ("A", 2.0)];
                    circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
                    circuit.close();
                }
                let circuit = client.server.reconnected("HAB").await;
                let sent = [("A", 3.0), ("B", 2.0), ("A", 4.0)];
                circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
            })
            .await;
        client.expect(["A=1", "B=1", "A=2"]);
        let rest: Vec<String> = (0..7)
            .map(|_| client.calls.recv_timeout(FACT_BUDGET).expect("a call"))
            .collect();
        let of = |names: &[&str]| {
            let is_of = |call: &&String| names.iter().any(|name| call.starts_with(name));
            rest.iter().filter(is_of).cloned().collect::<Vec<_>>()
        };
        assert_eq!(of(&["A"]), ["A gone", "A down", "A up", "A=3", "A=4"]);
        assert_eq!(of(&["B"]), ["B gone", "B=2"]);
        assert_eq!(of(&["A=", "B="]), ["A=3", "B=2", "A=4"]);
    });
}
