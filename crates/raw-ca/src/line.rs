//! The line between a program and the IOC its records are in. It can be cut
//! or fall silent, also at a put of one PV, and leave the reads of others
//! without a value.

use epics_base_rs::error::eca::ECA_GETFAIL;
use epics_ca_rs::protocol::{
    CA_PROTO_CREATE_CHAN, CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CA_PROTO_WRITE,
    CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;

pub struct Line(Arc<Mutex<State>>);

struct State {
    /// `None` while the line is cut.
    circuits: Option<Vec<TcpStream>>,
    /// The PV at whose next put it ends, and how.
    ends_at: Option<(String, End)>,
    /// The PVs whose reads are answered with an error.
    unread: Vec<String>,
    /// The PV that connects behind the others, and how far.
    late: Option<(String, Duration)>,
}

#[derive(Clone, Copy)]
enum End {
    Cut,
    Silent,
}

/// The PVs of a circuit, by the client's number and by the server's.
#[derive(Default)]
struct Names {
    asked: HashMap<u32, String>,
    served: HashMap<u32, String>,
}

/// The line's port, on which the client searches, and the server's.
pub fn rerun() -> Option<[u16; 2]> {
    let port = named_port::HeldPort::tcp_and_udp;
    named_port::rerun_holding_ports([port, port], |[line, _]| own_process::ca_search([line]))
}

impl Line {
    pub fn lay([line, server]: [u16; 2]) -> Self {
        let state = Arc::new(Mutex::new(State {
            circuits: Some(Vec::new()),
            ends_at: None,
            unread: Vec::new(),
            late: None,
        }));
        let near = UdpSocket::bind((HOST, line)).unwrap();
        let on = state.clone();
        thread::spawn(move || searches(near, [line, server], &on));
        let listener = TcpListener::bind((HOST, line)).unwrap();
        let on = state.clone();
        thread::spawn(move || {
            for near in listener.incoming() {
                circuit(near.unwrap(), server, &on);
            }
        });
        Self(state)
    }

    /// Nothing passes until [`Self::mend`].
    pub fn cut(&self) {
        self.0.lock().unwrap().cut();
    }

    /// Is cut at the next put of `pv`, which the server does not hear. One of 1
    /// does not count: Moving is put to it again and again.
    pub fn cut_at_a_put_of(&self, pv: &str) {
        self.0.lock().unwrap().ends_at = Some((pv.to_owned(), End::Cut));
    }

    /// The same, but the circuit stays: the server hears nothing more on it.
    pub fn silent_at_a_put_of(&self, pv: &str) {
        self.0.lock().unwrap().ends_at = Some((pv.to_owned(), End::Silent));
    }

    pub fn is_cut(&self) -> bool {
        self.0.lock().unwrap().circuits.is_none()
    }

    /// Every read of these PVs is answered with an error.
    pub fn unread(&self, pvs: &[&str]) {
        self.0.lock().unwrap().unread = pvs.iter().map(|pv| pv.to_string()).collect();
    }

    /// `pv` connects `by` this much behind the others from now on.
    pub fn late(&self, pv: &str, by: Duration) {
        self.0.lock().unwrap().late = Some((pv.to_owned(), by));
    }

    pub fn mend(&self) {
        let mut state = self.0.lock().unwrap();
        state.ends_at = None;
        state.circuits.get_or_insert_default();
    }
}

impl State {
    fn cut(&mut self) {
        for end in self.circuits.take().into_iter().flatten() {
            let _ = end.shutdown(Shutdown::Both);
        }
    }
}

fn searches(near: UdpSocket, [line, server]: [u16; 2], on: &Mutex<State>) {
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
            let (from, to) = (far.try_clone().unwrap(), near.try_clone().unwrap());
            thread::spawn(move || replies(&from, &to, client, line));
            far
        });
        let _ = far.send(&asked[..n]);
    }
}

/// Passes on the server's replies as this line's.
fn replies(far: &UdpSocket, near: &UdpSocket, client: SocketAddr, line: u16) {
    let mut said = [0; 0x10000];
    loop {
        let Ok(n) = far.recv(&mut said) else {
            continue;
        };
        let mut at = 0;
        while at + CaHeader::SIZE <= n {
            let mut header = CaHeader::from_bytes(&said[at..n]).unwrap();
            if header.cmmd == CA_PROTO_SEARCH {
                header.data_type = line;
                said[at..at + CaHeader::SIZE].copy_from_slice(&header.to_bytes());
            }
            at += CaHeader::SIZE + usize::from(header.postsize);
        }
        near.send_to(&said[..n], client).unwrap();
    }
}

fn circuit(near: TcpStream, server: u16, on: &Arc<Mutex<State>>) {
    let mut state = on.lock().unwrap();
    let Some(circuits) = &mut state.circuits else {
        return;
    };
    let far = TcpStream::connect((HOST, server)).unwrap();
    circuits.extend([near.try_clone().unwrap(), far.try_clone().unwrap()]);
    let names = Arc::<Mutex<Names>>::default();
    let to_client = Arc::new(Mutex::new(near.try_clone().unwrap()));
    let says = (far.try_clone().unwrap(), to_client.clone(), names.clone());
    thread::spawn(move || answers(says.0, &says.1, &says.2));
    let on = on.clone();
    thread::spawn(move || asks(near, far, &to_client, &names, &on));
}

fn message(from: &mut TcpStream) -> std::io::Result<(CaHeader, Vec<u8>)> {
    let mut said = vec![0; CaHeader::SIZE];
    from.read_exact(&mut said)?;
    let header = CaHeader::from_bytes(&said).unwrap();
    assert_ne!(header.postsize, 0xffff, "an extended header");
    said.resize(CaHeader::SIZE + usize::from(header.postsize), 0);
    from.read_exact(&mut said[CaHeader::SIZE..])?;
    Ok((header, said))
}

/// Passes on what the server says.
fn answers(
    mut far: TcpStream,
    near: &Mutex<TcpStream>,
    names: &Mutex<Names>,
) -> std::io::Result<()> {
    loop {
        let (header, said) = message(&mut far)?;
        if header.cmmd == CA_PROTO_CREATE_CHAN {
            let names = &mut *names.lock().unwrap();
            let pv = names.asked[&header.cid].clone();
            names.served.insert(header.available, pv);
        }
        near.lock().unwrap().write_all(&said)?;
    }
}

/// Passes on what the client says.
fn asks(
    mut near: TcpStream,
    mut far: TcpStream,
    to_client: &Mutex<TcpStream>,
    names: &Mutex<Names>,
    on: &Mutex<State>,
) -> std::io::Result<()> {
    loop {
        let (mut header, said) = message(&mut near)?;
        let pv = names.lock().unwrap().served.get(&header.cid).cloned();
        match header.cmmd {
            CA_PROTO_CREATE_CHAN => {
                let pv = String::from_utf8_lossy(&said[CaHeader::SIZE..]);
                let pv = pv.trim_end_matches('\0').to_owned();
                let late = on.lock().unwrap().late.clone();
                let late = late.filter(|(name, _)| *name == pv);
                names.lock().unwrap().asked.insert(header.cid, pv);
                if let Some((_, by)) = late {
                    let mut far = far.try_clone()?;
                    thread::spawn(move || {
                        // not-a-wait: how far behind the others it connects.
                        thread::sleep(by);
                        far.write_all(&said)
                    });
                    continue;
                }
            }
            CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
                let mut state = on.lock().unwrap();
                if let Some((at, end)) = &state.ends_at
                    && Some(at) == pv.as_ref()
                    && !said[CaHeader::SIZE..].starts_with(&[0, 1])
                {
                    match end {
                        End::Cut => state.cut(),
                        End::Silent => state.ends_at = None,
                    }
                    return Ok(());
                }
            }
            CA_PROTO_READ_NOTIFY if on.lock().unwrap().unread.contains(&pv.unwrap()) => {
                header.postsize = 0;
                header.cid = ECA_GETFAIL;
                to_client.lock().unwrap().write_all(&header.to_bytes())?;
                continue;
            }
            _ => {}
        }
        far.write_all(&said)?;
    }
}
