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
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, timeout};
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, ClientSubscription, Connection, GetSlot, IssuedGet, Ordered,
    OrderedSubscription, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::DBR_TIME_DOUBLE;
use epics_ca_rs::calink::install_calink_resolver;
use fact_budget::FACT_BUDGET;

use crate::scripted_circuit::Server;

const DBE_VALUE: u16 = 1;

/// A client context and what its callbacks were called with, in their order.
/// The callback of the channel "H" waits in each value but its first.
struct Client {
    server: Arc<Server>,
    context: CaClientContext,
    called: Sender<String>,
    calls: Receiver<String>,
    go: Sender<()>,
    held: Option<(ClientSubscription, Arc<dyn ClientChannel>)>,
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
    async fn new(server: Arc<Server>) -> Self {
        let (db, _) = IocBuilder::new().build().await.expect("an IOC");
        install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
        db.scan_control().run();
        let (called, calls) = channel();
        let (go, going) = channel();
        let going = std::sync::Mutex::new(going);
        let mut client = Self {
            server,
            context: db.ca_client(),
            called: called.clone(),
            calls,
            go,
            held: None,
            _db: db,
        };
        let h = client.channel("H").await;
        let hold = move |event| {
            let what = says("H", event);
            let holds = !["H=0", "H gone"].contains(&what.as_str());
            called.send(what).unwrap();
            if holds {
                let _ = going.lock().unwrap().recv();
            }
        };
        let sub = h.subscribe(DBR_TIME_DOUBLE, 1, DBE_VALUE, Box::new(hold));
        client.held = Some((sub.await.expect("a subscription"), h));
        client.expect(["H=0"]);
        client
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

    /// The next calls made.
    fn expect<S: Into<String>>(&self, calls: impl IntoIterator<Item = S>) {
        for expected in calls {
            let made = self.calls.recv_timeout(FACT_BUDGET);
            assert_eq!(made.as_deref(), Ok(expected.into().as_str()));
        }
    }

    /// Runs `deliver` with the context held in a callback of H, then the
    /// calls made of all it had the server send.
    async fn held<T>(&self, deliver: impl AsyncFnOnce() -> T) -> T {
        {
            let circuit = self.server.monitored("H").await;
            circuit.segment([circuit.event("H", 1.0)]);
        }
        self.expect(["H=1"]);
        let delivered = deliver().await;
        self.answered().await;
        self.go.send(()).unwrap();
        delivered
    }

    /// Reads H: with the answer every event sent ahead of it was delivered.
    async fn answered(&self) {
        let (_, h) = self.held.as_ref().expect("H");
        let mut slot = GetSlot::default();
        let IssuedGet::Pending(answer) = h.issue_get(DBR_TIME_DOUBLE, 1, &mut slot).await else {
            panic!("the read of H was not sent");
        };
        {
            let mut circuit = self.server.read("H").await;
            let answer = circuit.read("H", 0.0);
            circuit.segment([answer]);
        }
        let answer = timeout(FACT_BUDGET, answer).await.expect("no answer");
        answer.expect("a value");
    }
}

/// Runs `body` with a client of the one server of a process of its own.
fn with_client(behind_reconnect: Option<(&'static str, f64)>, body: impl AsyncFnOnce(&Client)) {
    let Some(server) = Server::start(behind_reconnect) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(async { body(&Client::new(server).await).await });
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
            .held(async || {
                let circuit = circuit().await;
                let sent = [("A", 1.0), ("A", 2.0), ("B", 1.0), ("A", 3.0)];
                circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
            })
            .await;
        client.expect(["A=1", "A2=1", "A=2", "A2=2", "B=1", "A=3", "A2=3"]);
        client
            .held(async || {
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
            .held(async || {
                {
                    let circuit = client.server.monitored("AB").await;
                    let sent = [("A", 1.0), ("B", 1.0), ("A", 2.0)];
                    circuit.segment(sent.map(|(name, value)| circuit.event(name, value)));
                }
                client.answered().await;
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
            .held(async || {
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

/// A channel its server takes down and brings back, among another's values.
#[test]
fn a_channels_connection_is_called_in_its_place_among_anothers_values() {
    with_client(Some(("B", 4.0)), async |client| {
        let (a, b) = (client.channel("A").await, client.channel("B").await);
        let _b = client.subscribe(&*b, "B").await;
        let _a = client.subscribe(&*a, "A").await;
        let _handler = client.handler(&*a, "A");
        client
            .held(async || {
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
            .held(async || {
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
        let rest: Vec<String> = (0..8)
            .map(|_| client.calls.recv_timeout(FACT_BUDGET).expect("a call"))
            .collect();
        let of = |names: &[&str]| {
            let is_of = |call: &&String| names.iter().any(|name| call.starts_with(name));
            rest.iter().filter(is_of).cloned().collect::<Vec<_>>()
        };
        assert_eq!(of(&["A"]), ["A gone", "A down", "A up", "A=3", "A=4"]);
        assert_eq!(of(&["B"]), ["B gone", "B=2"]);
        assert_eq!(of(&["H"]), ["H gone"]);
        assert_eq!(of(&["A=", "B="]), ["A=3", "B=2", "A=4"]);
    });
}
