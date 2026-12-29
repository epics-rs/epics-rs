//! A line between CA clients and a server on this host, which can be cut or
//! go silent while both go on.

use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread;

const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;

pub struct Line(Arc<Mutex<State>>);

enum Fault {
    Cut,
    Silence,
}

struct State {
    /// `None` while the line is cut.
    circuits: Option<Vec<TcpStream>>,
    /// The command at which it fails, at how many of them, and how.
    fails_at: Option<(u16, usize, Fault)>,
    /// Of the server, as it answers a search.
    tcp_port: u16,
}

impl State {
    fn cut(&mut self) {
        for end in self.circuits.take().into_iter().flatten() {
            let _ = end.shutdown(Shutdown::Both);
        }
    }
}

/// The line's port, on which the clients search, and the server's.
pub fn rerun() -> Option<[u16; 2]> {
    let port = named_port::HeldPort::tcp_and_udp;
    named_port::rerun_holding_ports([port, port], |[line, _]| own_process::ca_search([line]))
}

impl Line {
    pub fn lay([line, server]: [u16; 2]) -> Self {
        let state = Arc::new(Mutex::new(State {
            circuits: Some(Vec::new()),
            fails_at: None,
            tcp_port: 0,
        }));
        let near = UdpSocket::bind((HOST, line)).unwrap();
        let on = state.clone();
        thread::spawn(move || searches(near, line, server, on));
        let listener = TcpListener::bind((HOST, line)).unwrap();
        let on = state.clone();
        thread::spawn(move || {
            for near in listener.incoming() {
                circuit(near.unwrap(), &on);
            }
        });
        Self(state)
    }

    /// Nothing passes until [`Self::mend`].
    pub fn cut(&self) {
        self.0.lock().unwrap().cut();
    }

    /// Is cut when a client says `command` for the `nth` time from now, which
    /// the server does not hear.
    pub fn cut_at(&self, command: u16, nth: usize) {
        self.0.lock().unwrap().fails_at = Some((command, nth, Fault::Cut));
    }

    /// The circuit on which a client says `command` for the `nth` time from
    /// now stays, but the server hears nothing on it from then on.
    pub fn silent_at(&self, command: u16, nth: usize) {
        self.0.lock().unwrap().fails_at = Some((command, nth, Fault::Silence));
    }

    pub fn is_cut(&self) -> bool {
        self.0.lock().unwrap().circuits.is_none()
    }

    pub fn mend(&self) {
        let mut state = self.0.lock().unwrap();
        state.fails_at = None;
        state.circuits.get_or_insert_default();
    }
}

fn searches(near: UdpSocket, line: u16, server: u16, on: Arc<Mutex<State>>) {
    let mut asked = [0; 0x10000];
    let mut clients = HashMap::new();
    loop {
        let (n, client) = near.recv_from(&mut asked).unwrap();
        if on.lock().unwrap().circuits.is_none() {
            continue;
        }
        let far = clients.entry(client).or_insert_with(|| {
            let far = UdpSocket::bind((HOST, 0)).unwrap();
            far.connect((HOST, server)).unwrap();
            let ends = (far.try_clone().unwrap(), near.try_clone().unwrap());
            let on = on.clone();
            thread::spawn(move || replies(ends, client, line, &on));
            far
        });
        let _ = far.send(&asked[..n]);
    }
}

/// Passes on the server's replies as this line's.
fn replies((far, near): (UdpSocket, UdpSocket), client: SocketAddr, line: u16, on: &Mutex<State>) {
    let mut said = [0; 0x10000];
    loop {
        let Ok(n) = far.recv(&mut said) else {
            continue;
        };
        let mut at = 0;
        while at + CaHeader::SIZE <= n {
            let mut header = CaHeader::from_bytes(&said[at..n]).unwrap();
            if header.cmmd == CA_PROTO_SEARCH {
                on.lock().unwrap().tcp_port = header.data_type;
                header.data_type = line;
                said[at..at + CaHeader::SIZE].copy_from_slice(&header.to_bytes());
            }
            at += CaHeader::SIZE + usize::from(header.postsize);
        }
        near.send_to(&said[..n], client).unwrap();
    }
}

fn circuit(near: TcpStream, on: &Arc<Mutex<State>>) {
    let mut state = on.lock().unwrap();
    let port = state.tcp_port;
    let Some(circuits) = &mut state.circuits else {
        return;
    };
    let far = TcpStream::connect((HOST, port)).unwrap();
    circuits.extend([near.try_clone().unwrap(), far.try_clone().unwrap()]);
    let (mut from_server, mut to_client) = (far.try_clone().unwrap(), near.try_clone().unwrap());
    thread::spawn(move || std::io::copy(&mut from_server, &mut to_client));
    let on = on.clone();
    thread::spawn(move || asks(near, far, &on));
}

/// Passes on what the client says, one message at a time.
fn asks(mut near: TcpStream, mut far: TcpStream, on: &Mutex<State>) -> std::io::Result<()> {
    loop {
        let mut said = vec![0; CaHeader::SIZE];
        near.read_exact(&mut said)?;
        let header = CaHeader::from_bytes(&said).unwrap();
        assert_ne!(header.postsize, 0xffff, "an extended header");
        said.resize(CaHeader::SIZE + usize::from(header.postsize), 0);
        near.read_exact(&mut said[CaHeader::SIZE..])?;
        let mut state = on.lock().unwrap();
        if let Some((command, left, fault)) = &mut state.fails_at
            && *command == header.cmmd
        {
            *left -= 1;
            if *left == 0 {
                match fault {
                    Fault::Cut => state.cut(),
                    Fault::Silence => return Ok(()),
                }
            }
        }
        drop(state);
        far.write_all(&said)?;
    }
}
