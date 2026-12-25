//! Generated updates, answers and losses of two circuits: each circuit's
//! callbacks run in the order it was sent them.

#![cfg(feature = "client-core")]

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, sleep};
use epics_base_rs::server::database::{ClientChannel, Connection};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, EpicsValue};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{ECA_NORMAL, ECA_PUTFAIL};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::{DBE_VALUE, Server};

/// The channels of each circuit.
const NAMES: [[char; 3]; 2] = [['A', 'B', 'C'], ['a', 'b', 'c']];

#[derive(Clone, Debug, PartialEq)]
enum What {
    Update(u64),
    /// Of get `.0`, the value `.1`.
    Got(u64, u64),
    /// Of put `.0`, whether the server took it.
    Put(u64, bool),
    /// A get's or put's answer that its circuit took with it.
    Lost(u64),
    /// The subscription's own disconnect.
    Gone,
    Down,
    Up,
}
use What::*;

type Call = (char, What);

/// What a circuit was sent.
enum Sent {
    Call(Call),
    /// Its loss, and the answers that were waited for.
    Loss(Vec<Call>),
}

/// xorshift64
struct Rng(u64);

impl Rng {
    fn below(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) % n
    }
}

/// The calls made, some of them slow.
struct Log {
    calls: Mutex<Vec<Call>>,
    rng: Mutex<Rng>,
    slow_in_1000: u64,
}

impl Log {
    fn push(&self, name: char, what: What) {
        self.calls.lock().unwrap().push((name, what));
        let r = self.rng.lock().unwrap().below(1000);
        if r < self.slow_in_1000 {
            // not-a-wait: a callback that takes its time.
            std::thread::sleep(Duration::from_micros(100 + r * 20));
        }
    }

    fn has(&self, call: &Call) -> bool {
        self.calls.lock().unwrap().contains(call)
    }

    fn count(&self, counts: impl Fn(&Call) -> bool) -> usize {
        self.calls
            .lock()
            .unwrap()
            .iter()
            .filter(|c| counts(c))
            .count()
    }
}

async fn until(what: &str, ready: impl Fn() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !ready() {
        assert!(Instant::now() < deadline, "never: {what}");
        sleep(Duration::from_millis(1)).await;
    }
}

struct Client {
    log: Arc<Log>,
    channels: BTreeMap<char, Arc<dyn ClientChannel>>,
    requests: u64,
}

impl Client {
    /// A get's or put's number, unless it was refused: then it has no answer.
    async fn request(&mut self, name: char, is_get: bool) -> Result<u64, u64> {
        self.requests += 1;
        let (id, log) = (self.requests, self.log.clone());
        let channel = &self.channels[&name];
        let made = if is_get {
            let done = move |got: Result<Snapshot, String>| {
                let value = got.map(|got| got.value.to_f64().unwrap() as u64);
                log.push(name, value.map_or(Lost(id), |value| Got(id, value)));
            };
            let get = channel.get_callback(DBR_TIME_DOUBLE, 1, Box::new(done));
            get.await.is_ok()
        } else {
            let done = move |put: Result<(), String>| {
                let lost = put.as_ref().is_err_and(|e| e.contains("isconnect"));
                log.push(name, if lost { Lost(id) } else { Put(id, put.is_ok()) });
            };
            let put = channel.put_callback(EpicsValue::Double(1.0), Box::new(done));
            put.await.is_ok()
        };
        if made { Ok(id) } else { Err(id) }
    }
}

/// One circuit: what it was sent, the frames of that still to be written, and
/// the requests it has not answered.
#[derive(Default)]
struct Side {
    sent: Vec<Sent>,
    frames: Vec<Vec<u8>>,
    gets: BTreeMap<char, VecDeque<u64>>,
    puts: BTreeMap<char, VecDeque<u64>>,
}

impl Side {
    fn send(&mut self, name: char, what: What, frame: Vec<u8>) {
        self.frames.push(frame);
        self.sent.push(Sent::Call((name, what)));
    }

    fn waiting(&mut self, name: char, is_get: bool) -> &mut VecDeque<u64> {
        let waiting = if is_get {
            &mut self.gets
        } else {
            &mut self.puts
        };
        waiting.entry(name).or_default()
    }

    fn lose_waiting(&mut self) -> Vec<Call> {
        let of = |waiting: &mut BTreeMap<char, VecDeque<u64>>| {
            let waiting = std::mem::take(waiting).into_iter();
            let lost =
                waiting.flat_map(|(name, ids)| ids.into_iter().map(move |id| (name, Lost(id))));
            lost.collect::<Vec<_>>()
        };
        [of(&mut self.gets), of(&mut self.puts)].concat()
    }
}

struct Round<'a> {
    server: &'a Server,
    rng: Rng,
    client: Client,
    sides: [Side; 2],
    /// The last value sent.
    value: u64,
    refused: Vec<u64>,
}

impl Round<'_> {
    async fn update(&mut self, s: usize, name: char, times: u64) {
        let circuit = self.server.monitored(&all(s)).await;
        for _ in 0..times {
            self.value += 1;
            let frame = circuit.event(&name.to_string(), self.value as f64);
            self.sides[s].send(name, Update(self.value), frame);
        }
    }

    async fn answer(&mut self, s: usize, name: char, is_get: bool, takes: bool) {
        let Some(id) = self.sides[s].waiting(name, is_get).pop_front() else {
            return;
        };
        let n = name.to_string();
        let (what, frame) = if is_get {
            self.value += 1;
            let frame = self.server.read(&n).await.read(&n, self.value as f64);
            (Got(id, self.value), frame)
        } else {
            let status = if takes { ECA_NORMAL } else { ECA_PUTFAIL };
            let frame = self.server.written(&n).await.written(&n, status);
            (Put(id, takes), frame)
        };
        self.sides[s].send(name, what, frame);
    }

    async fn write(&mut self, s: usize) {
        let circuit = self.server.monitored(&all(s)).await;
        circuit.segment(self.sides[s].frames.drain(..));
    }

    async fn request(&mut self, s: usize, name: char, is_get: bool) {
        let id = self.client.request(name, is_get).await;
        let id = id.expect("the circuit is up");
        self.sides[s].waiting(name, is_get).push_back(id);
    }

    /// Ends the circuit, at times with requests made as it goes.
    async fn lose(&mut self, s: usize, name: char) {
        let log = self.client.log.clone();
        let requests = [0, self.rng.below(12)][self.rng.below(2) as usize];
        if requests > 0 {
            // A send that fails takes what is unread with it, as in C.
            self.update(s, name, 1).await;
            self.write(s).await;
            let last = (name, Update(self.value));
            until("the last update before a loss", || log.has(&last)).await;
        }
        let ups = || log.count(|(name, what)| *what == Up && NAMES[s].contains(name));
        let before = ups();
        {
            let mut circuit = self.server.monitored(&all(s)).await;
            circuit.segment(self.sides[s].frames.drain(..));
            if requests > 0 {
                circuit.cut();
            } else {
                circuit.close();
            }
        }
        let mut raced = Vec::new();
        for _ in 0..requests {
            let (name, is_get) = (self.any_of(s), self.rng.below(2) == 0);
            match self.client.request(name, is_get).await {
                Ok(id) => raced.push((name, is_get, id)),
                Err(id) => self.refused.push(id),
            }
            if self.rng.below(3) == 0 {
                // not-a-wait: how far the requests fall behind the loss.
                sleep(Duration::from_micros(self.rng.below(400))).await;
            }
        }
        drop(self.server.reconnected(&all(s)).await);
        until("up again", || ups() == before + 3).await;
        let mut lost = self.sides[s].lose_waiting();
        for (name, is_get, id) in raced {
            let call = (name, Lost(id));
            if log.has(&call) {
                lost.push(call);
            } else {
                self.sides[s].waiting(name, is_get).push_back(id);
            }
        }
        self.sides[s].sent.push(Sent::Loss(lost));
    }

    fn any_of(&mut self, s: usize) -> char {
        NAMES[s][self.rng.below(3) as usize]
    }

    async fn step(&mut self) {
        let s = self.rng.below(2) as usize;
        let name = self.any_of(s);
        match self.rng.below(1000) {
            0..550 => self.update(s, name, 1).await,
            550..565 => self.update(s, name, 400).await,
            565..715 => self.request(s, name, true).await,
            715..795 => self.request(s, name, false).await,
            795..920 => self.answer(s, name, true, true).await,
            920..995 => {
                let takes = self.rng.below(3) > 0;
                self.answer(s, name, false, takes).await;
            }
            _ => self.lose(s, name).await,
        }
        if self.rng.below(5) == 0 {
            self.write(s).await;
        }
    }

    /// Answers what waits; an update ends each circuit.
    async fn settle(&mut self) {
        for (s, names) in NAMES.into_iter().enumerate() {
            for name in names {
                for is_get in [true, false] {
                    while !self.sides[s].waiting(name, is_get).is_empty() {
                        self.answer(s, name, is_get, true).await;
                    }
                }
            }
            let name = names[0];
            self.update(s, name, 1).await;
            self.write(s).await;
            let last = (name, Update(self.value));
            until("the last update", || self.client.log.has(&last)).await;
        }
    }
}

fn all(s: usize) -> String {
    NAMES[s].iter().collect()
}

/// `made` is `sent` in its order. An update may be replaced by a newer one of
/// its channel, but never past a call that is none.
fn check(sent: &[Sent], mut made: &[Call]) -> Result<(), String> {
    let mut updates = Vec::new();
    for (at, sent) in sent.iter().enumerate() {
        if let Sent::Call(update @ (_, Update(_))) = sent {
            updates.push(update);
            continue;
        }
        let near = &made[..made.len().min(6)];
        let wrong = |why: &str| Err(format!("sent {at}: {why}, made next {near:?}"));
        let Some(rest) = after_updates(&std::mem::take(&mut updates), made) else {
            return wrong("the updates before it");
        };
        made = rest;
        match sent {
            Sent::Call(call) => match made.split_first() {
                Some((first, rest)) if first == call => made = rest,
                _ => return wrong(&format!("{call:?}")),
            },
            Sent::Loss(lost) => match after_loss(lost, made) {
                Some(rest) => made = rest,
                None => return wrong(&format!("a loss with {lost:?} waiting")),
            },
        }
    }
    match after_updates(&updates, made) {
        Some([]) => Ok(()),
        _ => Err(format!("the last updates, made {made:?}")),
    }
}

fn after_updates<'a>(sent: &[&Call], made: &'a [Call]) -> Option<&'a [Call]> {
    let updates = made
        .iter()
        .take_while(|(_, what)| matches!(what, Update(_)));
    let (updates, rest) = made.split_at(updates.count());
    let in_order = NAMES.as_flattened().iter().all(|name| {
        let mut sent = sent.iter().filter(|(n, _)| n == name);
        let mut made = updates.iter().filter(|(n, _)| n == name);
        let last = sent.clone().next_back().copied() == made.clone().next_back();
        last && made.all(|made| sent.any(|sent| *sent == made))
    });
    let all = sent.len() == updates.len();
    let replaced_only = !all || sent.iter().copied().eq(updates);
    (in_order && replaced_only).then_some(rest)
}

/// Each channel is told of its lost answers, then its subscription's end, its
/// disconnect and its reconnect.
fn after_loss<'a>(lost: &[Call], mut made: &'a [Call]) -> Option<&'a [Call]> {
    let mut lost = lost.to_vec();
    let mut told = BTreeMap::new();
    while !lost.is_empty() || told.len() < 3 || told.values().any(|told| *told < 3) {
        let (call, rest) = made.split_first()?;
        made = rest;
        let told = told.entry(call.0).or_insert(0);
        match (&call.1, *told) {
            (Lost(_), 0) => {
                let at = lost.iter().position(|lost| lost == call)?;
                lost.swap_remove(at);
            }
            (Gone, 0) | (Down, 1) | (Up, 2) => *told += 1,
            _ => return None,
        }
    }
    Some(made)
}

async fn round(server: &Server, seed: u64, slow_in_1000: u64) {
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let log = Arc::new(Log {
        calls: Mutex::default(),
        slow_in_1000,
        rng: Mutex::new(Rng(rng.below(u64::MAX) | 1)),
    });
    let (db, _) = IocBuilder::new().build().await.expect("an IOC");
    install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
    db.scan_control().run();
    let context = db.ca_client();
    let mut channels = BTreeMap::new();
    let mut held = Vec::new();
    for name in NAMES.into_iter().flatten() {
        let channel = context.create_channel(&name.to_string()).await.unwrap();
        let to = log.clone();
        let event = move |event: CaResult<Snapshot>| {
            let value = event.map(|event| event.value.to_f64().unwrap() as u64);
            to.push(name, value.map_or(Gone, Update));
        };
        let sub = channel.subscribe(DBR_TIME_DOUBLE, 1, DBE_VALUE, Box::new(event));
        held.push(sub.await.unwrap());
        until("a first update", || log.has(&(name, Update(0)))).await;
        let to = log.clone();
        let told = move |state| match state {
            Connection::Connected(_) => to.push(name, Up),
            Connection::Disconnected => to.push(name, Down),
        };
        held.push(channel.subscribe_connection(Box::new(told)).unwrap());
        until("a first connect", || log.has(&(name, Up))).await;
        channels.insert(name, channel);
    }
    log.calls.lock().unwrap().clear();

    let mut round = Round {
        server,
        rng,
        client: Client {
            log: log.clone(),
            channels,
            requests: 0,
        },
        sides: Default::default(),
        value: 0,
        refused: Vec::new(),
    };
    for _ in 0..1500 {
        round.step().await;
    }
    round.settle().await;
    let made = log.calls.lock().unwrap().clone();
    for (side, names) in round.sides.iter().zip(NAMES) {
        let of_side = made.iter().filter(|(name, _)| names.contains(name));
        let of_side: Vec<Call> = of_side.cloned().collect();
        if let Err(e) = check(&side.sent, &of_side) {
            panic!("seed {seed}, circuit of {names:?}: {e}");
        }
    }
    for id in &round.refused {
        let called = |(_, what): &Call| matches!(what, Got(i, _) | Put(i, _) | Lost(i) if i == id);
        assert!(
            !made.iter().any(called),
            "seed {seed}: refused {id} is answered"
        );
    }
}

/// In a process of its own: the server knows its channels by the ids of one
/// client.
fn generated(seed: u64, slow_in_1000: u64) {
    let Some(server) = Server::start(None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(round(&server, seed, slow_in_1000));
}

#[test]
fn with_quick_callbacks() {
    generated(1, 0);
}

#[test]
fn with_some_slow_callbacks() {
    generated(2, 3);
}

#[test]
fn with_many_slow_callbacks() {
    generated(3, 30);
}
