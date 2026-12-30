//! A server whose test writes each segment of its circuits.

use std::collections::{BTreeMap, VecDeque};
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream, UdpSocket};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::sync::Notify;
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, ClientSubscription, GetSlot, IssuedGet,
};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, DBR_TIME_FLOAT, DBR_TIME_LONG, DBR_TIME_SHORT};
use epics_ca_rs::DbFieldType;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CLEAR_CHANNEL, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO,
    CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_SERVER_DISCONN,
    CA_PROTO_VERSION, CA_PROTO_WRITE_NOTIFY, CaHeader, ECA_GETFAIL, ECA_NORDACCESS, ECA_NORMAL,
};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

pub const DBE_VALUE: u16 = 1;

#[derive(Default)]
struct Channel {
    name: String,
    /// The EVENT_ADD of each of its monitors.
    subs: Vec<CaHeader>,
    /// The reads of a DBR_TIME type, which the test answers.
    reads: VecDeque<CaHeader>,
    /// The puts with a callback, which the test answers.
    writes: VecDeque<CaHeader>,
    /// The control gets since [`Server::mute`].
    controls: VecDeque<CaHeader>,
    /// The answer that waits for [`Server::behind_reconnect`]'s own monitor.
    behind_monitor: Vec<u8>,
    creates: u32,
    cleared: bool,
}

#[derive(Default)]
pub struct Circuit {
    socket: Option<TcpStream>,
    /// How many it was before this one.
    ended: u32,
    /// By cid, which is the sid too. A name may have several.
    channels: BTreeMap<u32, Channel>,
    /// Its IOC takes no request.
    stalled: bool,
    /// The [`Circuit::rights`] of the names its IOC denies one.
    denied: Vec<(&'static str, u32)>,
    /// [`Server::mute`].
    mute: Vec<&'static str>,
    /// [`Server::array`].
    arrays: Vec<(&'static str, u16)>,
}

/// A name server and its two IOCs, of DOUBLE channels with names of one
/// letter, the lower-case ones on the second IOC. It answers a channel's
/// first monitor of a first connection with 0, or with its denial; any other
/// event is the test's to send.
pub struct Server {
    circuits: [Mutex<Circuit>; 2],
    changed: Notify,
    /// A [`Stall`] of the IOC ended.
    resumed: [Condvar; 2],
    /// The event sent behind a channel's reconnect, in one segment. The
    /// channel's own answers its monitor, ahead of any other read of it.
    behind_reconnect: Option<(&'static str, f64)>,
}

fn rights(cid: u32, bits: u32) -> Vec<u8> {
    let mut frame = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    frame.cid = cid;
    frame.available = bits;
    frame.to_bytes().to_vec()
}

fn is_time(dbr_type: u16) -> bool {
    [
        DBR_TIME_FLOAT,
        DBR_TIME_DOUBLE,
        DBR_TIME_LONG,
        DBR_TIME_SHORT,
    ]
    .contains(&dbr_type)
}

/// RSRV's `no_read_access_event` to `request`, with `status`.
fn refusal(request: &CaHeader, status: u32) -> Vec<u8> {
    answer_with(request, status, 0.0)
}

/// `value` to `request`, an EVENT_ADD or a READ_NOTIFY of a DBR_TIME type.
fn answer(request: &CaHeader, value: f64) -> Vec<u8> {
    answer_with(request, ECA_NORMAL, value)
}

/// No metadata to `request`, a control get.
fn control_answer(mut request: CaHeader) -> Vec<u8> {
    request.postsize = 0;
    request.cid = ECA_GETFAIL;
    request.to_bytes().to_vec()
}

fn answer_with(request: &CaHeader, status: u32, value: f64) -> Vec<u8> {
    let count = request.count.max(1);
    let mut body = vec![0; 12];
    match request.data_type {
        DBR_TIME_FLOAT => body.extend((value as f32).to_be_bytes().repeat(count.into())),
        DBR_TIME_LONG => body.extend((value as i32).to_be_bytes().repeat(count.into())),
        DBR_TIME_SHORT => {
            body.extend_from_slice(&[0; 2]);
            body.extend((value as i16).to_be_bytes().repeat(count.into()));
        }
        _ => {
            body.extend_from_slice(&[0; 4]);
            body.extend(value.to_be_bytes().repeat(count.into()));
        }
    }
    body.resize(body.len().next_multiple_of(8), 0);
    let mut head = *request;
    head.cid = status;
    head.count = count;
    head.postsize = body.len() as u16;
    [&head.to_bytes()[..], &body].concat()
}

impl Server {
    /// The server of a process of its own, the only one its client searches.
    pub fn start(behind_reconnect: Option<(&'static str, f64)>) -> Option<Arc<Self>> {
        Self::start_with(&[], behind_reconnect)
    }

    /// [`Server::start`] in a process with the variables `env`.
    pub fn start_with(
        env: &[(&'static str, &str)],
        behind_reconnect: Option<(&'static str, f64)>,
    ) -> Option<Arc<Self>> {
        let [port, second, repeater] = named_port::rerun_holding_ports(
            [HeldPort::tcp, HeldPort::tcp, HeldPort::udp],
            |[port, _, repeater]| {
                let mut vars = vec![
                    ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                    ("EPICS_CA_ADDR_LIST", String::new()),
                    ("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}")),
                    ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
                ];
                vars.extend(env.iter().map(|&(name, value)| (name, value.to_string())));
                vars
            },
        )?;
        // Taken for the process's life, so the client starts no repeater.
        let repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");
        std::mem::forget(repeater);
        let ports = [port, second];
        let server = Arc::new(Self {
            circuits: Default::default(),
            changed: Notify::new(),
            resumed: Default::default(),
            behind_reconnect,
        });
        for ioc in 0..ports.len() {
            let address = (Ipv4Addr::LOCALHOST, ports[ioc]);
            let listener = TcpListener::bind(address).expect("bind the server");
            let serving = server.clone();
            thread::spawn(move || {
                for socket in listener.incoming() {
                    let (server, socket) = (serving.clone(), socket.expect("a circuit"));
                    thread::spawn(move || server.serve(socket, ioc, ports));
                }
            });
        }
        Some(server)
    }

    fn serve(&self, mut socket: TcpStream, ioc: usize, ports: [u16; 2]) {
        let mut head = [0u8; CaHeader::SIZE];
        // `Circuit::ended` when its channels were made.
        let mut nth = None;
        while socket.read_exact(&mut head).is_ok() {
            let req = CaHeader::from_bytes(&head).expect("a request header");
            let mut body = vec![0u8; req.postsize.into()];
            socket.read_exact(&mut body).expect("the request's body");
            let circuit = self.circuits[ioc].lock().unwrap();
            let resumed = self.resumed[ioc].wait_while(circuit, |c| c.stalled);
            let mut circuit = resumed.unwrap();
            if nth.is_some_and(|nth| nth != circuit.ended) {
                continue;
            }
            let mut reply = CaHeader::new(req.cmmd);
            let mut frames = Vec::new();
            match req.cmmd {
                CA_PROTO_VERSION => reply.count = 13,
                CA_PROTO_ECHO => {}
                CA_PROTO_SEARCH => {
                    reply.data_type = ports[ioc_of(char::from(body[0]))];
                    reply.cid = Ipv4Addr::LOCALHOST.to_bits();
                    reply.available = req.available;
                }
                CA_PROTO_READ_NOTIFY if is_time(req.data_type) => {
                    circuit.of(req.cid).reads.push_back(req);
                    self.changed.notify_one();
                    continue;
                }
                CA_PROTO_WRITE_NOTIFY => {
                    circuit.of(req.cid).writes.push_back(req);
                    self.changed.notify_one();
                    continue;
                }
                CA_PROTO_READ_NOTIFY if circuit.is_mute(req.cid) => {
                    circuit.of(req.cid).controls.push_back(req);
                    self.changed.notify_one();
                    continue;
                }
                CA_PROTO_READ_NOTIFY => {
                    let answer = control_answer(req);
                    let ch = circuit.of(req.cid);
                    if self.own(ch).is_some() && ch.subs.is_empty() {
                        ch.behind_monitor.extend(answer);
                        continue;
                    }
                    frames.extend(answer);
                }
                CA_PROTO_CREATE_CHAN => {
                    let name = String::from_utf8(body).expect("a channel name");
                    let ch = circuit.channels.entry(req.cid).or_default();
                    ch.name = name.trim_end_matches('\0').to_string();
                    ch.end();
                    ch.creates += 1;
                    let behind = (self.behind_reconnect)
                        .filter(|&(name, _)| ch.creates > 1 && ch.name != name);
                    frames.extend(rights(req.cid, circuit.leaves(req.cid)));
                    reply.data_type = DbFieldType::Double as u16;
                    reply.count = circuit.elements(req.cid);
                    reply.cid = req.cid;
                    reply.available = req.cid;
                    frames.extend_from_slice(&reply.to_bytes());
                    if let Some((name, value)) = behind {
                        frames.extend(circuit.event(name, value));
                    }
                    circuit.socket = Some(socket.try_clone().expect("the circuit"));
                    nth = Some(circuit.ended);
                }
                CA_PROTO_CLEAR_CHANNEL => circuit.of(req.cid).cleared = true,
                CA_PROTO_EVENT_ADD => {
                    assert!(is_time(req.data_type));
                    let ch = circuit.of(req.cid);
                    ch.subs.push(req);
                    let first = match self.own(ch) {
                        Some(value) => value,
                        None if ch.creates == 1 => 0.0,
                        None => {
                            self.changed.notify_one();
                            continue;
                        }
                    };
                    let behind = std::mem::take(&mut ch.behind_monitor);
                    frames.extend(if circuit.leaves(req.cid) & 1 == 0 {
                        refusal(&req, ECA_NORDACCESS)
                    } else {
                        answer(&req, first)
                    });
                    frames.extend(behind);
                }
                _ => continue,
            }
            if frames.is_empty() {
                frames.extend_from_slice(&reply.to_bytes());
            }
            // Written under the lock, so the test's segments come after it.
            if socket.write_all(&frames).is_err() {
                return;
            }
            self.changed.notify_one();
        }
    }

    /// What [`Self::behind_reconnect`] has for `ch` itself, come back.
    fn own(&self, ch: &Channel) -> Option<f64> {
        let (name, value) = self.behind_reconnect?;
        (ch.creates > 1 && ch.name == name).then_some(value)
    }

    /// The circuit once every one of `names` is monitored.
    pub async fn monitored(&self, names: &str) -> MutexGuard<'_, Circuit> {
        self.once("monitored", names, |ch| !ch.subs.is_empty())
            .await
    }

    /// [`Self::monitored`], each since a reconnect.
    pub async fn reconnected(&self, names: &str) -> MutexGuard<'_, Circuit> {
        self.once("reconnected", names, |ch| {
            ch.creates > 1 && !ch.subs.is_empty()
        })
        .await
    }

    /// The circuit once a read of `name` waits on it.
    pub async fn read(&self, name: &str) -> MutexGuard<'_, Circuit> {
        self.once("read", name, |ch| !ch.reads.is_empty()).await
    }

    /// The circuit once a control get of each of `names`, all
    /// [`Self::mute`], waits on it.
    pub async fn asked(&self, names: &str) -> MutexGuard<'_, Circuit> {
        self.once("asked", names, |ch| !ch.controls.is_empty())
            .await
    }

    /// The circuit once a put with a callback to `name` waits on it.
    pub async fn written(&self, name: &str) -> MutexGuard<'_, Circuit> {
        self.once("written", name, |ch| !ch.writes.is_empty()).await
    }

    /// Reads `name` over `ch`: with the answer every frame sent ahead of it
    /// on its circuit was delivered.
    pub async fn reads(&self, ch: &dyn ClientChannel, name: &str) {
        let mut slot = GetSlot::default();
        let IssuedGet::Pending(answer) = ch.issue_get(DBR_TIME_DOUBLE, 1, &mut slot).await else {
            panic!("the read of {name} was not sent");
        };
        {
            let mut circuit = self.read(name).await;
            let answer = circuit.read(name, 0.0);
            circuit.segment([answer]);
        }
        let answer = timeout(FACT_BUDGET, answer).await.expect("no answer");
        answer.expect("a value");
    }

    /// The IOC of `name` takes no request until the [`Stall`] drops.
    pub fn stall(&self, name: char) -> Stall<'_> {
        let ioc = ioc_of(name);
        self.circuits[ioc].lock().unwrap().stalled = true;
        Stall { server: self, ioc }
    }

    /// The IOC of `name` leaves each of its channels made from now on the
    /// [`Circuit::rights`] `bits`, one made again after a disconnect too.
    /// Others sent hold for the channel they are sent to.
    pub fn leave(&self, name: &'static str, bits: u32) {
        let ioc = ioc_of(name.chars().next().expect("a name"));
        self.circuits[ioc].lock().unwrap().denied.push((name, bits));
    }

    /// The IOC of `name` answers no control get of it from now on; see
    /// [`Circuit::control`].
    pub fn mute(&self, name: &'static str) {
        let ioc = ioc_of(name.chars().next().expect("a name"));
        self.circuits[ioc].lock().unwrap().mute.push(name);
    }

    /// The IOC of `name` makes it of `elements`, all with the value the test
    /// sends, from now on. Any other is a scalar.
    pub fn array(&self, name: &'static str, elements: u16) {
        let ioc = ioc_of(name.chars().next().expect("a name"));
        self.circuits[ioc]
            .lock()
            .unwrap()
            .arrays
            .push((name, elements));
    }

    /// The circuit of `name` once it made `channels`, each as often as it was
    /// made again.
    pub async fn made(&self, name: char, channels: u32) -> MutexGuard<'_, Circuit> {
        self.when("made", name, |circuit| {
            let made = circuit.channels.values().map(|ch| ch.creates).sum::<u32>();
            (made < channels).then(|| format!("{channels} channels, but {made}"))
        })
        .await
    }

    /// The circuit of `name` once its client gave back every channel to it.
    pub async fn cleared(&self, name: &str) -> MutexGuard<'_, Circuit> {
        let first = name.chars().next().expect("a name");
        self.when("cleared", first, |circuit| {
            let open = circuit.named(name).filter(|ch| !ch.cleared).count();
            (open > 0).then(|| format!("{open} of {name}"))
        })
        .await
    }

    /// The circuit of `names` once `ready` holds for a channel of each.
    async fn once(
        &self,
        what: &str,
        names: &str,
        ready: impl Fn(&Channel) -> bool,
    ) -> MutexGuard<'_, Circuit> {
        let first = names.chars().next().expect("a name");
        self.when(what, first, |circuit| {
            let is_ready = |n: &char| circuit.named(n.encode_utf8(&mut [0; 4])).any(&ready);
            let missing: String = names.chars().filter(|n| !is_ready(n)).collect();
            (!missing.is_empty()).then_some(missing)
        })
        .await
    }

    /// The circuit of `name` once `missing` finds nothing.
    async fn when(
        &self,
        what: &str,
        name: char,
        missing: impl Fn(&Circuit) -> Option<String>,
    ) -> MutexGuard<'_, Circuit> {
        let circuit = &self.circuits[ioc_of(name)];
        let missing = || missing(&circuit.lock().unwrap());
        timeout(FACT_BUDGET, async {
            while missing().is_some() {
                self.changed.notified().await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("never {what}: {}", missing().unwrap_or_default()));
        circuit.lock().unwrap()
    }
}

/// An IOC that takes no request; its circuits stay up.
pub struct Stall<'a> {
    server: &'a Server,
    ioc: usize,
}

impl Drop for Stall<'_> {
    fn drop(&mut self) {
        self.server.circuits[self.ioc].lock().unwrap().stalled = false;
        self.server.resumed[self.ioc].notify_all();
    }
}

/// Which of the server's IOCs serves `name`.
fn ioc_of(name: char) -> usize {
    usize::from(name.is_ascii_lowercase())
}

impl Channel {
    /// Its connection's requests, which end with it.
    fn end(&mut self) {
        self.subs.clear();
        self.reads.clear();
        self.writes.clear();
        self.controls.clear();
        self.behind_monitor.clear();
    }
}

impl Circuit {
    fn of(&mut self, sid: u32) -> &mut Channel {
        self.channels.get_mut(&sid).expect("a channel")
    }

    fn leaves(&self, sid: u32) -> u32 {
        let name = &self.channels[&sid].name;
        let set = self.denied.iter().rev().find(|(denied, _)| denied == name);
        set.map_or(3, |&(_, bits)| bits)
    }

    fn elements(&self, cid: u32) -> u16 {
        let name = &self.channels[&cid].name;
        let array = self.arrays.iter().find(|(array, _)| array == name);
        array.map_or(1, |&(_, elements)| elements)
    }

    fn is_mute(&self, sid: u32) -> bool {
        self.mute.contains(&self.channels[&sid].name.as_str())
    }

    fn named(&self, name: &str) -> impl Iterator<Item = &Channel> {
        self.channels.values().filter(move |ch| ch.name == name)
    }

    fn cids(&self, name: &str) -> impl Iterator<Item = u32> {
        let of_name = self.channels.iter().filter(move |(_, ch)| ch.name == name);
        of_name.map(|(&cid, _)| cid)
    }

    /// The oldest request of `name` in the queue `of` its channels.
    fn oldest(
        &mut self,
        name: &str,
        of: impl Fn(&mut Channel) -> &mut VecDeque<CaHeader>,
    ) -> CaHeader {
        let mut channels = self.channels.values_mut().filter(|ch| ch.name == name);
        let request = channels.find_map(|ch| of(ch).pop_front());
        request.expect("a request")
    }

    /// `value` to each monitor of `name`.
    pub fn event(&self, name: &str, value: f64) -> Vec<u8> {
        self.to_monitors(name, |sub| answer(sub, value))
    }

    /// `status`, without a value, to each monitor of `name`.
    pub fn refused_event(&self, name: &str, status: u32) -> Vec<u8> {
        self.to_monitors(name, |sub| refusal(sub, status))
    }

    fn to_monitors(&self, name: &str, event: impl Fn(&CaHeader) -> Vec<u8>) -> Vec<u8> {
        let subs: Vec<_> = self.named(name).flat_map(|ch| &ch.subs).collect();
        assert!(!subs.is_empty(), "{name} is not monitored");
        subs.into_iter().flat_map(event).collect()
    }

    /// `value` to the oldest read of `name`.
    pub fn read(&mut self, name: &str, value: f64) -> Vec<u8> {
        answer(&self.oldest(name, |ch| &mut ch.reads), value)
    }

    /// `status`, without a value, to the oldest read of `name`.
    pub fn refused(&mut self, name: &str, status: u32) -> Vec<u8> {
        refusal(&self.oldest(name, |ch| &mut ch.reads), status)
    }

    /// What another channel's control get has at once, to the oldest of `name`.
    pub fn control(&mut self, name: &str) -> Vec<u8> {
        control_answer(self.oldest(name, |ch| &mut ch.controls))
    }

    /// `status` to the oldest put with a callback to `name`.
    pub fn written(&mut self, name: &str, status: u32) -> Vec<u8> {
        let mut frame = self.oldest(name, |ch| &mut ch.writes);
        frame.postsize = 0;
        frame.cid = status;
        frame.to_bytes().to_vec()
    }

    /// `bits`: 1 to read, 2 to write.
    pub fn rights(&self, name: &str, bits: u32) -> Vec<u8> {
        self.cids(name).flat_map(|cid| rights(cid, bits)).collect()
    }

    pub fn disconnect(&self, name: &str) -> Vec<u8> {
        let mut frame = CaHeader::new(CA_PROTO_SERVER_DISCONN);
        let each = self.cids(name).flat_map(|cid| {
            frame.cid = cid;
            frame.to_bytes()
        });
        each.collect()
    }

    pub fn segment(&self, frames: impl IntoIterator<Item = Vec<u8>>) {
        let bytes: Vec<u8> = frames.into_iter().flatten().collect();
        let mut socket = self.socket.as_ref().expect("a circuit");
        socket.write_all(&bytes).expect("the circuit is up");
    }

    /// Ends the circuit behind what it was sent. What the client still sends
    /// is read until it ends its half: a request left unread resets the
    /// circuit, and on Windows a reset takes what the client has not read.
    pub fn close(&mut self) {
        self.end(Shutdown::Write);
    }

    /// Ends the circuit both ways, so a request behind it fails to be sent.
    /// The client must have read what the circuit was sent; see
    /// [`Self::close`].
    pub fn cut(&mut self) {
        self.end(Shutdown::Both);
    }

    fn end(&mut self, how: Shutdown) {
        self.ended += 1;
        self.channels.values_mut().for_each(Channel::end);
        let socket = self.socket.take().expect("a circuit");
        socket.shutdown(how).expect("the circuit is up");
    }
}

/// A client context whose callbacks a test holds up, in the monitor callback
/// of a channel of its own.
pub struct Hold {
    server: Arc<Server>,
    name: &'static str,
    channel: Arc<dyn ClientChannel>,
    entered: Receiver<()>,
    /// Ahead of the subscription, whose end waits for a running callback.
    go: Sender<()>,
    _sub: ClientSubscription,
}

impl Hold {
    pub async fn new(server: Arc<Server>, context: &CaClientContext, name: &'static str) -> Self {
        let ch = context.create_channel(name).await;
        let ch = ch.expect("the network's client");
        let (enters, entered) = channel();
        let (go, going) = channel::<()>();
        let going = Mutex::new(going);
        let callback = move |event: CaResult<Snapshot>| {
            if event.is_ok_and(|event| event.value.to_f64() != Some(0.0)) {
                let _ = enters.send(());
                let _ = going.lock().unwrap().recv();
            }
        };
        let sub = ch.subscribe(DBR_TIME_DOUBLE, 1, DBE_VALUE, Box::new(callback));
        let _sub = sub.await.expect("a subscription");
        Self {
            server,
            name,
            channel: ch,
            entered,
            go,
            _sub,
        }
    }

    /// Runs `deliver` with the callbacks held up, then those of all it had
    /// the server send.
    pub async fn during<T>(&self, deliver: impl AsyncFnOnce() -> T) -> T {
        {
            let circuit = self.server.monitored(self.name).await;
            circuit.segment([circuit.event(self.name, 1.0)]);
        }
        let entered = self.entered.recv_timeout(FACT_BUDGET);
        entered.expect("the callbacks are not held");
        let delivered = deliver().await;
        self.answered().await;
        self.go.send(()).unwrap();
        delivered
    }

    /// Waits until all its circuit was sent is delivered.
    pub async fn answered(&self) {
        self.server.reads(&*self.channel, self.name).await;
    }
}
