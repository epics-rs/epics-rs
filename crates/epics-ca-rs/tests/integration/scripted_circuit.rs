//! A server whose test writes each segment of its circuit.

#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;

use epics_base_rs::runtime::sync::Notify;
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::types::DBR_TIME_DOUBLE;
use epics_ca_rs::DbFieldType;
use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD,
    CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_SERVER_DISCONN, CA_PROTO_VERSION, CaHeader,
    ECA_GETFAIL, ECA_NORMAL,
};
use fact_budget::FACT_BUDGET;

#[derive(Default)]
struct Channel {
    cid: u32,
    /// The EVENT_ADD of each of its monitors.
    subs: Vec<CaHeader>,
    /// A read of DBR_TIME_DOUBLE, which the test answers.
    read: Option<CaHeader>,
    creates: u32,
}

#[derive(Default)]
pub struct Circuit {
    socket: Option<TcpStream>,
    channels: HashMap<String, Channel>,
}

/// A name server and IOC in one, of DOUBLE scalars with names of one letter.
/// It answers a channel's first monitor of a first connection with 0; any
/// other event is the test's to send.
pub struct Server {
    circuit: Mutex<Circuit>,
    changed: Notify,
    /// The event sent behind a channel's reconnect, in one segment.
    behind_reconnect: Option<(&'static str, f64)>,
}

fn rights(cid: u32, bits: u32) -> Vec<u8> {
    let mut frame = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
    frame.cid = cid;
    frame.available = bits;
    frame.to_bytes().to_vec()
}

/// `value` to `request`, an EVENT_ADD or a READ_NOTIFY of DBR_TIME_DOUBLE.
fn answer(request: &CaHeader, value: f64) -> Vec<u8> {
    let mut head = *request;
    head.cid = ECA_NORMAL;
    head.count = 1;
    head.postsize = 24;
    let mut frame = head.to_bytes().to_vec();
    frame.extend_from_slice(&[0; 16]);
    frame.extend_from_slice(&value.to_be_bytes());
    frame
}

impl Server {
    /// The server of a process of its own, the only one its client searches.
    pub fn start(behind_reconnect: Option<(&'static str, f64)>) -> Option<Arc<Self>> {
        let [port, repeater] = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp, named_port::HeldPort::udp],
            |[port, repeater]| {
                vec![
                    ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                    ("EPICS_CA_ADDR_LIST", String::new()),
                    ("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}")),
                    ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
                ]
            },
        )?;
        // Taken for the process's life, so the client starts no repeater.
        let repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater)).expect("bind repeater");
        std::mem::forget(repeater);
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).expect("bind the server");
        let server = Arc::new(Self {
            circuit: Mutex::default(),
            changed: Notify::new(),
            behind_reconnect,
        });
        let serving = server.clone();
        thread::spawn(move || {
            for socket in listener.incoming() {
                let (server, socket) = (serving.clone(), socket.expect("a circuit"));
                thread::spawn(move || server.serve(socket, port));
            }
        });
        Some(server)
    }

    fn serve(&self, mut socket: TcpStream, port: u16) {
        let mut head = [0u8; CaHeader::SIZE];
        while socket.read_exact(&mut head).is_ok() {
            let req = CaHeader::from_bytes(&head).expect("a request header");
            let mut body = vec![0u8; req.postsize.into()];
            socket.read_exact(&mut body).expect("the request's body");
            let mut circuit = self.circuit.lock().unwrap();
            let mut reply = CaHeader::new(req.cmmd);
            let mut frames = Vec::new();
            match req.cmmd {
                CA_PROTO_VERSION => reply.count = 13,
                CA_PROTO_ECHO => {}
                CA_PROTO_SEARCH => {
                    reply.data_type = port;
                    reply.cid = u32::MAX;
                    reply.available = req.available;
                }
                CA_PROTO_READ_NOTIFY if req.data_type == DBR_TIME_DOUBLE => {
                    circuit.of(req.cid).read = Some(req);
                    self.changed.notify_one();
                    continue;
                }
                CA_PROTO_READ_NOTIFY => {
                    reply = req;
                    reply.postsize = 0;
                    reply.cid = ECA_GETFAIL;
                }
                CA_PROTO_CREATE_CHAN => {
                    let name = String::from_utf8(body).expect("a channel name");
                    let name = name.trim_end_matches('\0').to_string();
                    let ch = circuit.channels.entry(name.clone()).or_default();
                    ch.cid = req.cid;
                    ch.subs.clear();
                    ch.read = None;
                    ch.creates += 1;
                    let again = ch.creates > 1;
                    frames.extend(rights(req.cid, 3));
                    reply.data_type = DbFieldType::Double as u16;
                    reply.count = 1;
                    reply.cid = req.cid;
                    reply.available = u32::from(name.as_bytes()[0]);
                    frames.extend_from_slice(&reply.to_bytes());
                    if again && let Some((name, value)) = self.behind_reconnect {
                        frames.extend(circuit.event(name, value));
                    }
                    circuit.socket = Some(socket.try_clone().expect("the circuit"));
                }
                CA_PROTO_EVENT_ADD => {
                    assert_eq!(req.data_type, DBR_TIME_DOUBLE);
                    let ch = circuit.of(req.cid);
                    ch.subs.push(req);
                    if ch.creates > 1 {
                        self.changed.notify_one();
                        continue;
                    }
                    frames.extend(answer(&req, 0.0));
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
        self.once("read", name, |ch| ch.read.is_some()).await
    }

    async fn once(
        &self,
        what: &str,
        names: &str,
        ready: impl Fn(&Channel) -> bool,
    ) -> MutexGuard<'_, Circuit> {
        let missing = || {
            let circuit = self.circuit.lock().unwrap();
            let is_ready = |n: &char| circuit.channels.get(&n.to_string()).is_some_and(&ready);
            names.chars().filter(|n| !is_ready(n)).collect::<String>()
        };
        timeout(FACT_BUDGET, async {
            while !missing().is_empty() {
                self.changed.notified().await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("never {what}: {}", missing()));
        self.circuit.lock().unwrap()
    }
}

impl Circuit {
    fn of(&mut self, sid: u32) -> &mut Channel {
        let sid = u8::try_from(sid).expect("a sid this server gave");
        let name = char::from(sid).to_string();
        self.channels.get_mut(&name).expect("a channel")
    }

    /// `value` to each monitor of `name`.
    pub fn event(&self, name: &str, value: f64) -> Vec<u8> {
        let subs = &self.channels[name].subs;
        assert!(!subs.is_empty(), "{name} is not monitored");
        subs.iter().flat_map(|sub| answer(sub, value)).collect()
    }

    /// `value` to the read of `name`.
    pub fn read(&mut self, name: &str, value: f64) -> Vec<u8> {
        let read = self.channels.get_mut(name).and_then(|ch| ch.read.take());
        answer(&read.expect("a read"), value)
    }

    pub fn rights(&self, name: &str, bits: u32) -> Vec<u8> {
        rights(self.channels[name].cid, bits)
    }

    pub fn disconnect(&self, name: &str) -> Vec<u8> {
        let mut frame = CaHeader::new(CA_PROTO_SERVER_DISCONN);
        frame.cid = self.channels[name].cid;
        frame.to_bytes().to_vec()
    }

    pub fn segment(&self, frames: impl IntoIterator<Item = Vec<u8>>) {
        let bytes: Vec<u8> = frames.into_iter().flatten().collect();
        let mut socket = self.socket.as_ref().expect("a circuit");
        socket.write_all(&bytes).expect("the circuit is up");
    }

    /// Ends the circuit behind what it was sent.
    pub fn close(&mut self) {
        for ch in self.channels.values_mut() {
            ch.subs.clear();
            ch.read = None;
        }
        let socket = self.socket.take().expect("a circuit");
        socket.shutdown(Shutdown::Both).expect("the circuit is up");
    }
}
