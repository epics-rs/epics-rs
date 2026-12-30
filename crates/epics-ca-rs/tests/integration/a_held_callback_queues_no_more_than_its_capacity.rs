//! While a client callback runs, its circuit's updates wait for it, no more
//! of a subscription than `EPICS_CA_MONITOR_QUEUE` in order and the newest
//! after them, whatever else the circuit brought between two of them. libca
//! runs the callback on the thread that reads the circuit, so there the
//! server does the merging (`dbEvent.c`, `db_queue_event_log`).

#![cfg(feature = "client-core")]

use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{ioc_runtime_builder, sleep, timeout};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, DBR_TIME_LONG};
use epics_ca_rs::client::{CaChannel, CaClient, CallbackMonitor, ConnectionEvent, DbrType};
use epics_ca_rs::protocol::{CA_PROTO_ERROR, CA_PROTO_EVENT_CANCEL, CaHeader, ECA_INTERNAL};
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::{DBE_VALUE, Server};
use tokio::sync::broadcast;

/// The least `EPICS_CA_MONITOR_QUEUE` there is.
const QUEUE: usize = 10;
/// The updates a subscription holds at most: those in order and the newest.
const HELD: usize = QUEUE + 1;
/// Many times what may be held.
const FLOOD: u32 = 200;

/// A client whose callbacks wait while [`Client::hold`] has it, and what they
/// were called with, in their order.
struct Client {
    server: Arc<Server>,
    _client: CaClient,
    channels: BTreeMap<char, CaChannel>,
    calls: Arc<Mutex<Vec<String>>>,
}

/// The callback that holds its client's others, until it is let go.
struct Hold {
    go: Sender<()>,
    _monitor: CallbackMonitor,
}

fn says(label: &str, event: CaResult<Snapshot>) -> String {
    match event {
        Ok(event) => format!("{label}={}", event.value.to_f64().expect("a number")),
        Err(CaError::Disconnected) => format!("{label} gone"),
        Err(e) => format!("{label}: {e}"),
    }
}

fn values(label: &str, values: impl IntoIterator<Item = u32>) -> Vec<String> {
    let says = |value| format!("{label}={value}");
    values.into_iter().map(says).collect()
}

/// What is left of the updates `1..=last` once more than fit have waited.
fn merged(label: &str, last: u32) -> Vec<String> {
    values(label, (1..=QUEUE as u32).chain([last]))
}

/// A `CA_PROTO_ERROR` for no channel's request, which a client raises as an
/// exception.
fn exception() -> Vec<u8> {
    let mut head = CaHeader::new(CA_PROTO_ERROR);
    head.available = ECA_INTERNAL;
    let message = *b"told\0\0\0\0";
    head.postsize = (CaHeader::SIZE + message.len()) as u16;
    let echo = CaHeader::new(CA_PROTO_EVENT_CANCEL).to_bytes();
    [&head.to_bytes()[..], &echo, &message].concat()
}

impl Client {
    /// Connected to `A`, `B`, the holder's `H` and `Z`, all of one circuit.
    async fn new(server: Arc<Server>) -> Self {
        let client = CaClient::new().await.expect("a client");
        let calls: Arc<Mutex<Vec<String>>> = Arc::default();
        client.set_exception_handler({
            let calls = calls.clone();
            move |_| calls.lock().unwrap().push("exception".into())
        });
        let mut channels = BTreeMap::new();
        for name in ['A', 'B', 'H', 'Z'] {
            let ch = client.create_channel(name.to_string());
            ch.wait_connected(FACT_BUDGET).await.expect("connected");
            channels.insert(name, ch);
        }
        Self {
            server,
            _client: client,
            channels,
            calls,
        }
    }

    /// Monitors `name`, its first update taken.
    async fn monitor(&self, name: char) -> CallbackMonitor {
        let calls = self.calls.clone();
        let label = name.to_string();
        let callback = move |event| calls.lock().unwrap().push(says(&label, event));
        let monitor = self.channels[&name].subscribe_callback(DBE_VALUE, callback);
        self.first(monitor.await, name).await
    }

    async fn first(&self, monitor: CaResult<CallbackMonitor>, label: char) -> CallbackMonitor {
        let monitor = monitor.expect("a subscription");
        until("a first update", || !self.calls.lock().unwrap().is_empty()).await;
        assert_eq!(self.called(), [format!("{label}=0")]);
        monitor
    }

    /// Holds every callback from here on.
    async fn hold(&self) -> Hold {
        let (go, held): (_, Receiver<()>) = channel();
        let (runs, running) = channel();
        let callback = move |_| {
            let _ = runs.send(());
            let _ = held.recv();
        };
        let monitor = self.channels[&'H'].subscribe_callback(DBE_VALUE, callback);
        let _monitor = monitor.await.expect("a subscription");
        until("the holding callback", || running.try_recv().is_ok()).await;
        Hold { go, _monitor }
    }

    /// Waits until the client has read all its circuit was sent: a right of
    /// `Z` sent behind it is `bits`.
    async fn has_read_all(&self, bits: u32) {
        {
            let circuit = self.server.monitored("H").await;
            circuit.segment([circuit.rights("Z", bits)]);
        }
        let z = &self.channels[&'Z'];
        until("a right behind the flood", || {
            z.access_rights().write == (bits & 2 != 0)
        })
        .await;
    }

    /// Lets the callbacks go and gives what they were called with. A get
    /// settles behind them, so each update's release was counted.
    async fn go(&self, hold: Hold) -> Vec<String> {
        hold.go.send(()).expect("the holding callback");
        let settled = timeout(FACT_BUDGET, self.answered().await).await;
        settled.expect("the get settles");
        self.called()
    }

    /// A get of `Z` its server has answered, and so has read all it was sent
    /// before.
    async fn answered(&self) -> impl Future<Output = ()> {
        let answer = self.channels[&'Z'].get_with_completion(DBR_TIME_DOUBLE, 1);
        let answer = answer.await.expect("a get sent");
        let mut circuit = self.server.read("Z").await;
        let read = circuit.read("Z", 1.0);
        circuit.segment([read]);
        async { drop(answer.await.expect("its answer")) }
    }

    fn called(&self) -> Vec<String> {
        std::mem::take(&mut *self.calls.lock().unwrap())
    }

    /// Sends the updates `values` of `name`, each in a segment of its own and
    /// each with what `behind` makes of it after it.
    async fn send(
        &self,
        name: &str,
        values: RangeInclusive<u32>,
        behind: impl Fn(u32) -> Vec<Vec<u8>>,
    ) {
        let circuit = self.server.monitored(name).await;
        for value in values {
            circuit.segment([circuit.event(name, value.into())]);
            for frame in behind(value) {
                circuit.segment([frame]);
            }
        }
    }
}

async fn until(what: &str, is: impl Fn() -> bool) {
    let polled = async {
        while !is() {
            sleep(Duration::from_millis(5)).await;
        }
    };
    let came = timeout(FACT_BUDGET, polled).await;
    came.unwrap_or_else(|_| panic!("{what} never came"));
}

/// Runs `body` with a client of the one server of a process of its own.
fn with_client(body: impl AsyncFnOnce(&Client)) {
    let queue = QUEUE.to_string();
    let Some(server) = Server::start_with(&[("EPICS_CA_MONITOR_QUEUE", &queue)], None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("a runtime");
    runtime.block_on(async {
        let client = Client::new(server).await;
        body(&client).await;
    });
}

fn of(label: &str, calls: &[String]) -> Vec<String> {
    let of_label = |call: &&String| call.starts_with(label);
    calls.iter().filter(of_label).cloned().collect()
}

#[test]
fn as_many_as_fit_are_all_given_in_the_order_sent() {
    with_client(async |client| {
        let (_a, _b) = (client.monitor('A').await, client.monitor('B').await);
        let hold = client.hold().await;
        for value in 1..=HELD as u32 {
            client.send("A", value..=value, |_| vec![]).await;
            client.send("B", value..=value, |_| vec![]).await;
        }
        client.has_read_all(1).await;
        let sent = (1..=HELD).flat_map(|v| [format!("A={v}"), format!("B={v}")]);
        assert_eq!(client.go(hold).await, sent.collect::<Vec<_>>());
    });
}

#[test]
fn past_that_the_newest_replaces_the_last_of_its_own_subscription() {
    with_client(async |client| {
        let (_a, _b) = (client.monitor('A').await, client.monitor('B').await);
        let calls = client.calls.clone();
        let callback = move |event| calls.lock().unwrap().push(says("long", event));
        let long = DbrType::new(DBR_TIME_LONG).expect("a type");
        let long = client.channels[&'A'].subscribe_callback_dbr_type(DBE_VALUE, long, 1, callback);
        let _long = long.await.expect("a subscription");
        until("a first update", || {
            !client.calls.lock().unwrap().is_empty()
        })
        .await;
        assert_eq!(client.called(), ["long=0"]);
        let hold = client.hold().await;
        for value in 1..=FLOOD {
            client.send("A", value..=value, |_| vec![]).await;
            client.send("B", value..=value, |_| vec![]).await;
        }
        client.has_read_all(1).await;
        let calls = client.go(hold).await;
        for label in ["A", "B", "long"] {
            assert_eq!(of(label, &calls), merged(label, FLOOD));
        }
        client.send("A", 7..=7, |_| vec![]).await;
        until("an update behind the flood", || {
            client.calls.lock().unwrap().len() == 2
        })
        .await;
        assert_eq!(client.called(), ["A=7", "long=7"]);
    });
}

#[test]
fn none_is_given_ahead_of_an_exception_it_was_sent_behind() {
    with_client(async |client| {
        let _a = client.monitor('A').await;
        let hold = client.hold().await;
        client.send("A", 1..=FLOOD, |_| vec![exception()]).await;
        client.send("A", FLOOD + 1..=FLOOD + 1, |_| vec![]).await;
        client.has_read_all(1).await;
        let calls = client.go(hold).await;
        assert_eq!(of("A", &calls), merged("A", FLOOD + 1));
        assert_eq!(of("exception", &calls).len(), FLOOD as usize);
        assert_eq!(calls[..4], ["A=1", "exception", "A=2", "exception"]);
        assert_eq!(calls.last(), Some(&format!("A={}", FLOOD + 1)));
    });
}

/// `name` is the channel read between the updates of `A`.
fn behind_a_get(name: char) {
    with_client(async |client| {
        let _a = client.monitor('A').await;
        let hold = client.hold().await;
        for value in 1..=FLOOD {
            client.send("A", value..=value, |_| vec![]).await;
            let calls = client.calls.clone();
            let done = move |got| calls.lock().unwrap().push(says("got", got));
            let get = client.channels[&name].get_ordered(DBR_TIME_DOUBLE, 1, done);
            get.await;
            let name = name.to_string();
            let mut circuit = client.server.read(&name).await;
            let read = circuit.read(&name, value.into());
            circuit.segment([read]);
        }
        client.send("A", FLOOD + 1..=FLOOD + 1, |_| vec![]).await;
        client.has_read_all(1).await;
        let calls = client.go(hold).await;
        assert_eq!(of("A", &calls), merged("A", FLOOD + 1));
        assert_eq!(of("got", &calls), values("got", 1..=FLOOD));
        assert_eq!(calls[..4], ["A=1", "got=1", "A=2", "got=2"]);
        assert_eq!(calls.last(), Some(&format!("A={}", FLOOD + 1)));
    });
}

#[test]
fn none_is_given_ahead_of_an_ordered_get_it_was_sent_behind() {
    behind_a_get('A');
}

#[test]
fn none_is_given_ahead_of_another_channels_ordered_get_it_was_sent_behind() {
    behind_a_get('B');
}

/// A get another task awaits settles behind the updates read before its
/// answer, and the callback of one read after it can wait for that.
#[test]
fn none_is_given_ahead_of_a_gets_answer_it_was_sent_behind() {
    with_client(async |client| {
        let a = &client.channels[&'A'];
        let (settled, got) = channel();
        let calls = client.calls.clone();
        let callback = move |event| {
            let update = says("A", event);
            if update == format!("A={}", 2 * FLOOD) {
                let got = got.recv_timeout(FACT_BUDGET);
                let got = got.unwrap_or_else(|_| "no get".into());
                calls.lock().unwrap().push(got);
            }
            calls.lock().unwrap().push(update);
        };
        let _a = client.first(a.subscribe_callback(DBE_VALUE, callback).await, 'A');
        let _a = _a.await;
        let hold = client.hold().await;
        let get = a.get_with_completion(DBR_TIME_DOUBLE, 1).await;
        let get = get.expect("a get sent");
        client.send("A", 1..=FLOOD, |_| vec![]).await;
        {
            let mut circuit = client.server.read("A").await;
            let read = circuit.read("A", FLOOD.into());
            circuit.segment([read]);
        }
        client.send("A", FLOOD + 1..=2 * FLOOD, |_| vec![]).await;
        client.has_read_all(1).await;
        let mut expected = values("A", 1..=QUEUE as u32);
        expected.extend([format!("got={FLOOD}"), format!("A={}", 2 * FLOOD)]);
        let settles = async { settled.send(says("got", get.await)).unwrap() };
        assert_eq!(tokio::join!(client.go(hold), settles).0, expected);
    });
}

#[test]
fn none_is_merged_across_a_disconnect() {
    with_client(async |client| {
        let _a = client.monitor('A').await;
        let hold = client.hold().await;
        client.send("A", 1..=FLOOD, |_| vec![]).await;
        {
            let circuit = client.server.monitored("A").await;
            circuit.segment([circuit.disconnect("A")]);
        }
        drop(client.server.reconnected("A").await);
        client.send("A", FLOOD + 1..=2 * FLOOD, |_| vec![]).await;
        client.has_read_all(1).await;
        let calls = of("A", &client.go(hold).await);
        let mut expected = merged("A", FLOOD);
        expected.push("A gone".into());
        expected.extend(values("A", [2 * FLOOD]));
        assert_eq!(calls, expected);
    });
}

/// The rights told since the last look, as a caller of `connection_events`
/// sees them.
fn told(rights: &mut broadcast::Receiver<ConnectionEvent>) -> Vec<String> {
    let mut told = Vec::new();
    while let Ok(event) = rights.try_recv() {
        if let ConnectionEvent::AccessRightsChanged { read, write } = event {
            let right = match (read, write) {
                (_, true) => "write",
                (true, false) => "read",
                (false, false) => "none",
            };
            told.push(right.to_string());
        }
    }
    told
}

/// Sends the updates `1..=last` of `A`, a change of its rights between each
/// two, and gives the calls, a right among them when it is told by then.
async fn with_rights(client: &Client, last: u32) -> Vec<String> {
    let a = &client.channels[&'A'];
    let mut rights = a.connection_events();
    let calls = client.calls.clone();
    let callback = move |event| {
        let mut calls = calls.lock().unwrap();
        calls.extend(told(&mut rights));
        calls.push(says("A", event));
    };
    let _a = client.first(a.subscribe_callback(DBE_VALUE, callback).await, 'A');
    let _a = _a.await;
    let hold = client.hold().await;
    for value in 1..last {
        client.send("A", value..=value, |_| vec![]).await;
        let circuit = client.server.monitored("A").await;
        let bits = if value % 2 == 1 { 1 } else { 3 };
        circuit.segment([circuit.rights("A", bits)]);
    }
    client.send("A", last..=last, |_| vec![]).await;
    client.has_read_all(1).await;
    client.go(hold).await
}

#[test]
fn a_change_of_rights_keeps_its_place_while_there_is_room() {
    with_client(async |client| {
        assert_eq!(with_rights(client, 2).await, ["A=1", "read", "A=2"]);
    });
}

#[test]
fn the_newest_is_given_behind_the_last_change_of_rights() {
    with_client(async |client| {
        let calls = with_rights(client, FLOOD).await;
        assert_eq!(of("A", &calls), merged("A", FLOOD));
        assert!(calls.len() <= HELD + QUEUE, "{calls:?}");
        let last = ["read".to_string(), format!("A={FLOOD}")];
        assert_eq!(calls[calls.len() - 2..], last);
    });
}

/// The first change is the one the second replaces.
#[test]
fn a_right_is_told_behind_the_updates_it_was_sent_behind() {
    with_client(async |client| {
        let a = &client.channels[&'A'];
        let mut rights = a.connection_events();
        let calls = client.calls.clone();
        let callback = move |event| {
            let mut calls = calls.lock().unwrap();
            calls.extend(told(&mut rights));
            calls.push(says("A", event));
        };
        let _a = client.first(a.subscribe_callback(DBE_VALUE, callback).await, 'A');
        let _a = _a.await;
        let hold = client.hold().await;
        let change = |bits| async move {
            let circuit = client.server.monitored("A").await;
            circuit.segment([circuit.rights("A", bits)]);
        };
        client.send("A", 1..=1, |_| vec![]).await;
        change(1).await;
        client.send("A", 2..=FLOOD, |_| vec![]).await;
        change(0).await;
        client.send("A", FLOOD + 1..=FLOOD + 1, |_| vec![]).await;
        client.has_read_all(1).await;
        let mut expected = values("A", 1..=QUEUE as u32);
        expected.extend(["none".into(), format!("A={}", FLOOD + 1)]);
        assert_eq!(client.go(hold).await, expected);
    });
}

#[test]
fn a_subscription_dropped_in_its_callback_is_called_no_more() {
    with_client(async |client| {
        let mine: Arc<Mutex<Option<CallbackMonitor>>> = Arc::default();
        let (calls, own) = (client.calls.clone(), mine.clone());
        let callback = move |event| {
            let call = says("dropped", event);
            if call == "dropped=2" {
                drop(own.lock().unwrap().take());
            }
            calls.lock().unwrap().push(call);
        };
        let dropped = client.channels[&'A'].subscribe_callback(DBE_VALUE, callback);
        *mine.lock().unwrap() = Some(dropped.await.expect("a subscription"));
        until("a first update", || {
            !client.calls.lock().unwrap().is_empty()
        })
        .await;
        assert_eq!(client.called(), ["dropped=0"]);
        let _a = client.monitor('A').await;
        let hold = client.hold().await;
        client.send("A", 1..=FLOOD, |_| vec![]).await;
        client.has_read_all(1).await;
        let calls = client.go(hold).await;
        assert_eq!(of("dropped", &calls), values("dropped", 1..=2));
        assert_eq!(of("A", &calls), merged("A", FLOOD));
        let _again = client.monitor('A').await;
    });
}

#[test]
fn a_subscription_made_behind_a_dropped_one_is_given_only_its_own() {
    with_client(async |client| {
        let dropped = client.monitor('A').await;
        let hold = client.hold().await;
        client.send("A", 1..=FLOOD, |_| vec![]).await;
        client.has_read_all(1).await;
        drop(dropped);
        let calls = client.calls.clone();
        let callback = move |event| calls.lock().unwrap().push(says("new", event));
        let new = client.channels[&'A'].subscribe_callback(DBE_VALUE, callback);
        let _new = new.await.expect("a subscription");
        let _asked_for = client.answered().await;
        client.send("A", FLOOD + 1..=2 * FLOOD, |_| vec![]).await;
        client.has_read_all(3).await;
        let in_order = FLOOD + 1..FLOOD + QUEUE as u32;
        let own = [0].into_iter().chain(in_order).chain([2 * FLOOD]);
        assert_eq!(client.go(hold).await, values("new", own));
    });
}
