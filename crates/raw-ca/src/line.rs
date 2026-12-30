//! The line between a program and the IOC its records are in. It can be cut
//! or fall silent, also at a put of one PV, or blink there, hold back a PV, a
//! read or a put, let a read overtake the events, and leave the reads of others
//! without a value.

use epics_base_rs::error::eca::ECA_GETFAIL;
use epics_ca_rs::protocol::{
    CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_EVENT_CANCEL, CA_PROTO_READ_NOTIFY,
    CA_PROTO_SEARCH, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex, mpsc};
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
    /// The PVs that do not connect yet, and what the client asks of them.
    away: HashMap<String, Vec<(TcpStream, Vec<u8>)>>,
    /// The PV whose next read or put waits, with all the client says behind it.
    held: Option<(u16, String, mpsc::Receiver<()>)>,
    lets_go: Option<mpsc::Sender<()>>,
    /// The PV whose events wait for the next answer to a read of it.
    overtaken: Option<String>,
}

#[derive(Clone, Copy)]
enum End {
    Cut,
    Silent,
    Blink,
}

/// The PVs of a circuit, by the client's number and by the server's.
#[derive(Default)]
struct Names {
    asked: HashMap<u32, String>,
    served: HashMap<u32, String>,
    /// By the client's number of a read or a subscription.
    told: HashMap<(u16, u32), String>,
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
            away: HashMap::new(),
            held: None,
            lets_go: None,
            overtaken: None,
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

    /// The next put of `pv` is lost and every monitor is told anew, as by a cut
    /// that is over before the client's program looks at its channels again.
    pub fn blink_at_a_put_of(&self, pv: &str) {
        self.0.lock().unwrap().ends_at = Some((pv.to_owned(), End::Blink));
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

    /// `pv` connects no more until it [`Self::comes`].
    pub fn keep_away(&self, pv: &str) {
        self.0
            .lock()
            .unwrap()
            .away
            .insert(pv.to_owned(), Vec::new());
    }

    pub fn comes(&self, pv: &str) {
        let asked = self.0.lock().unwrap().away.remove(pv);
        for (mut far, said) in asked.expect("kept away") {
            let _ = far.write_all(&said);
        }
    }

    /// The next read of `pv` reaches the server only once it is let go.
    pub fn hold_a_read_of(&self, pv: &str) {
        self.hold(CA_PROTO_READ_NOTIFY, pv);
    }

    /// The same for the next put with an answer.
    pub fn hold_a_put_of(&self, pv: &str) {
        self.hold(CA_PROTO_WRITE_NOTIFY, pv);
    }

    fn hold(&self, cmmd: u16, pv: &str) {
        let (lets_go, waits) = mpsc::channel();
        let mut state = self.0.lock().unwrap();
        state.held = Some((cmmd, pv.to_owned(), waits));
        state.lets_go = Some(lets_go);
    }

    pub fn is_holding(&self) -> bool {
        let state = self.0.lock().unwrap();
        state.lets_go.is_some() && state.held.is_none()
    }

    pub fn let_go(&self) {
        self.0.lock().unwrap().lets_go = None;
    }

    /// The next answer to a read of `pv` overtakes its events, which a server
    /// tells through a queue.
    pub fn overtake_events_of(&self, pv: &str) {
        self.0.lock().unwrap().overtaken = Some(pv.to_owned());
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
    // Refused on macOS once the client has reset it; `asks` sees its end.
    let _ = near.set_nodelay(true);
    far.set_nodelay(true).unwrap();
    circuits.extend([near.try_clone().unwrap(), far.try_clone().unwrap()]);
    let names = Arc::<Mutex<Names>>::default();
    let to_client = Arc::new(Mutex::new(near.try_clone().unwrap()));
    let says = (far.try_clone().unwrap(), to_client.clone(), names.clone());
    let on = on.clone();
    let state = on.clone();
    thread::spawn(move || answers(says.0, &says.1, &says.2, &state));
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
    on: &Mutex<State>,
) -> std::io::Result<()> {
    let mut overtaken = Vec::new();
    loop {
        let (header, mut said) = message(&mut far)?;
        {
            let names = &mut *names.lock().unwrap();
            if header.cmmd == CA_PROTO_CREATE_CHAN {
                let pv = names.asked[&header.cid].clone();
                names.served.insert(header.available, pv);
            }
            let told = names.told.get(&(header.cmmd, header.available));
            let pv = &mut on.lock().unwrap().overtaken;
            if told.is_some() && told == pv.as_ref() {
                if header.cmmd == CA_PROTO_EVENT_ADD {
                    overtaken.append(&mut said);
                } else {
                    said.append(&mut overtaken);
                    *pv = None;
                }
            }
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
    let mut monitors = Vec::<Vec<u8>>::new();
    loop {
        let (mut header, said) = message(&mut near)?;
        let pv = names.lock().unwrap().served.get(&header.cid).cloned();
        if let (CA_PROTO_EVENT_ADD | CA_PROTO_READ_NOTIFY, Some(pv)) = (header.cmmd, &pv) {
            let told = (header.cmmd, header.available);
            names.lock().unwrap().told.insert(told, pv.clone());
        }
        let held = on
            .lock()
            .unwrap()
            .held
            .take_if(|(cmmd, held, _)| *cmmd == header.cmmd && Some(&*held) == pv.as_ref());
        if let Some((.., let_go)) = held {
            let _ = let_go.recv();
        }
        match header.cmmd {
            CA_PROTO_CREATE_CHAN => {
                let pv = String::from_utf8_lossy(&said[CaHeader::SIZE..]);
                let pv = pv.trim_end_matches('\0').to_owned();
                names.lock().unwrap().asked.insert(header.cid, pv.clone());
                let mut state = on.lock().unwrap();
                if let Some(asked) = state.away.get_mut(&pv) {
                    asked.push((far.try_clone()?, said));
                    continue;
                }
                let late = state.late.clone().filter(|(name, _)| *name == pv);
                drop(state);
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
            CA_PROTO_EVENT_ADD => monitors.push(said.clone()),
            CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
                let mut state = on.lock().unwrap();
                if let Some((at, end)) = &state.ends_at
                    && Some(at) == pv.as_ref()
                    && !said[CaHeader::SIZE..].starts_with(&[0, 1])
                {
                    match end {
                        End::Cut => state.cut(),
                        End::Silent => state.ends_at = None,
                        End::Blink => {
                            state.ends_at = None;
                            for monitor in &monitors {
                                let mut cancel = CaHeader::from_bytes(monitor).unwrap();
                                cancel.cmmd = CA_PROTO_EVENT_CANCEL;
                                cancel.postsize = 0;
                                far.write_all(&cancel.to_bytes())?;
                                far.write_all(monitor)?;
                            }
                            continue;
                        }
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
