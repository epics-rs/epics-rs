//! A line between a CA client and a server on this host, on which what the
//! server says takes [`LAG`] to arrive, and what the client says if asked for.

use epics_base_rs::error::eca::ECA_GETFAIL;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::deadline_from_now;
use epics_ca_rs::protocol::{
    CA_PROTO_CREATE_CHAN, CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH,
    CA_PROTO_SERVER_DISCONN, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::tcp::OwnedReadHalf;
use tokio::net::{TcpListener, TcpStream, UdpSocket};
use tokio::sync::watch;
use tokio::task::JoinSet;
use tokio::time::{Instant, sleep_until};

/// More than any pass of a program takes.
pub const LAG: Duration = Duration::from_millis(200);
/// More than a program asks between its puts and its look at the motors.
pub const EVENT_LAG: Duration = Duration::from_secs(2);
const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;

pub struct SlowLine {
    ends: JoinSet<()>,
    fault: Arc<Fault>,
}

#[derive(Default)]
struct Fault {
    /// While any is named, reads fail and these are not found.
    lost: watch::Sender<Vec<String>>,
    refused: watch::Sender<usize>,
    events_late: AtomicBool,
    events_kept: watch::Sender<bool>,
    quick: AtomicBool,
    /// What the client says takes [`LAG`] too.
    both_ways: AtomicBool,
    /// The puts until the one from which on what the client says is kept.
    keep_in: watch::Sender<Option<usize>>,
    ends_at_a_put: AtomicBool,
    /// Nothing the client says arrives any more.
    ended: watch::Sender<bool>,
    /// Since the last put without a callback.
    reads: watch::Sender<usize>,
}

impl SlowLine {
    pub async fn lay([line, server]: [u16; 2]) -> Self {
        let mut ends = JoinSet::new();
        let fault = Arc::<Fault>::default();
        let near = UdpSocket::bind((HOST, line)).await.unwrap();
        ends.spawn(searches(near, line, server, fault.clone()));
        let listener = TcpListener::bind((HOST, line)).await.unwrap();
        let on = fault.clone();
        ends.spawn(async move {
            let mut circuits = JoinSet::new();
            loop {
                let (near, _) = listener.accept().await.unwrap();
                circuits.spawn(circuit(near, server, on.clone()));
            }
        });
        Self { ends, fault }
    }

    /// The server gives up the channels of these PVs and does not know them,
    /// and refuses every read, until [`Self::mend`].
    pub fn lose(&self, pvs: &[&str]) {
        let pvs = pvs.iter().map(|pv| pv.to_string()).collect();
        self.fault.lost.send_replace(pvs);
    }

    /// Whether what the server says takes [`LAG`], as it does from the start.
    pub fn lags(&self, on: bool) {
        self.fault.quick.store(!on, Ordering::Relaxed);
    }

    /// What a monitor says arrives long after what a read behind it says.
    pub fn events_late(&self) {
        self.fault.events_late.store(true, Ordering::Relaxed);
    }

    /// Whether what a monitor says is kept: all of it arrives, in its order, when
    /// this is over.
    pub fn keeps_events(&self, on: bool) {
        self.fault.events_kept.send_replace(on);
    }

    pub fn both_ways(&self) {
        self.fault.both_ways.store(true, Ordering::Relaxed);
    }

    /// From its `n`th put on, what the client says is kept.
    pub fn keep_from_put(&self, n: usize) {
        self.fault.keep_in.send_replace(Some(n));
    }

    /// Waits until that put is made.
    pub async fn keeps(&self) {
        let mut keep_in = self.fault.keep_in.subscribe();
        keep_in.wait_for(|n| *n == Some(0)).await.unwrap();
    }

    pub fn pass_on(&self) {
        self.fault.keep_in.send_replace(None);
    }

    pub fn mend(&self) {
        self.fault.lost.send_replace(Vec::new());
    }

    /// Waits for `n` more reads to be refused.
    pub async fn refuses(&self, n: usize) {
        let mut refused = self.fault.refused.subscribe();
        let to = *refused.borrow() + n;
        refused.wait_for(|now| *now >= to).await.unwrap();
    }

    /// Waits until the client has asked for `n` values since its last put.
    pub async fn reads_behind_a_put(&self, n: usize) {
        let mut reads = self.fault.reads.subscribe();
        reads.wait_for(|now| *now >= n).await.unwrap();
    }

    pub async fn cut(mut self) {
        self.ends.shutdown().await;
    }

    /// The next put without a callback is lost with the line.
    pub async fn cut_at_a_put(self) {
        self.fault.ends_at_a_put.store(true, Ordering::Relaxed);
        let mut ended = self.fault.ended.subscribe();
        ended.wait_for(|now| *now).await.unwrap();
        self.cut().await;
    }
}

/// The PV a request names.
fn named(request: &[u8]) -> String {
    let pv = String::from_utf8_lossy(&request[CaHeader::SIZE..]);
    pv.trim_end_matches('\0').to_owned()
}

/// Passes on the searches of one client, and the replies as this line's.
async fn searches(near: UdpSocket, line: u16, server: u16, fault: Arc<Fault>) {
    let far = UdpSocket::bind((HOST, 0)).await.unwrap();
    far.connect((HOST, server)).await.unwrap();
    let (mut asked, mut said) = ([0; 0x10000], [0; 0x10000]);
    let mut client = None;
    loop {
        tokio::select! {
            got = near.recv_from(&mut asked) => {
                let (n, from) = got.unwrap();
                client = Some(from);
                let (mut at, mut found) = (0, Vec::new());
                while at + CaHeader::SIZE <= n {
                    let header = CaHeader::from_bytes(&asked[at..n]).unwrap();
                    let end = at + CaHeader::SIZE + usize::from(header.postsize);
                    let request = &asked[at..end];
                    let search = header.cmmd == CA_PROTO_SEARCH;
                    if !(search && fault.lost.borrow().contains(&named(request))) {
                        found.extend_from_slice(request);
                    }
                    at = end;
                }
                let _ = far.send(&found).await;
            }
            got = far.recv(&mut said) => {
                let (Ok(n), Some(client)) = (got, client) else {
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
                near.send_to(&said[..n], client).await.unwrap();
            }
        }
    }
}

/// The next message, or None at the end of the circuit.
async fn message(from: &mut OwnedReadHalf) -> Option<(CaHeader, Vec<u8>)> {
    let mut said = vec![0; CaHeader::SIZE];
    from.read_exact(&mut said).await.ok()?;
    let header = CaHeader::from_bytes(&said).unwrap();
    assert_ne!(header.postsize, 0xffff, "an extended header");
    said.resize(CaHeader::SIZE + usize::from(header.postsize), 0);
    from.read_exact(&mut said[CaHeader::SIZE..]).await.ok()?;
    Some((header, said))
}

type Said = Vec<u8>;

/// Passes on each message when it is due.
async fn lag(mut due: mpsc::UnboundedReceiver<(Instant, Said)>, now: mpsc::UnboundedSender<Said>) {
    while let Some((at, said)) = due.recv().await {
        sleep_until(at).await;
        let _ = now.send(said);
    }
}

async fn circuit(near: TcpStream, server: u16, fault: Arc<Fault>) {
    let Ok(far) = TcpStream::connect((HOST, server)).await else {
        return;
    };
    let (mut from_client, mut to_client) = near.into_split();
    let (mut from_server, mut to_server) = far.into_split();
    let (now, mut due) = mpsc::unbounded_channel::<Said>();
    let (late, answers) = mpsc::unbounded_channel();
    let (later, events) = mpsc::unbounded_channel();
    let mut lost = fault.lost.subscribe();
    let channels = Mutex::new(Vec::new());
    let give_up = async {
        while lost.changed().await.is_ok() {
            let lost = lost.borrow_and_update();
            channels.lock().unwrap().retain(|(cid, pv)| {
                let gone = lost.contains(pv);
                if gone {
                    let mut header = CaHeader::new(CA_PROTO_SERVER_DISCONN);
                    header.cid = *cid;
                    let _ = now.send(header.to_bytes().to_vec());
                }
                !gone
            });
        }
    };
    let (early, asked) = mpsc::unbounded_channel();
    let (passed, mut asks) = mpsc::unbounded_channel::<Said>();
    let listen = async {
        let hear = async {
            let early = early;
            while let Some((_, said)) = message(&mut from_client).await {
                let both_ways = fault.both_ways.load(Ordering::Relaxed);
                let lag = if both_ways { LAG } else { Duration::ZERO };
                let _ = early.send((deadline_from_now(lag), said));
            }
        };
        tokio::join!(hear, lag(asked, passed));
        std::future::pending::<()>().await
    };
    let mut keep_in = fault.keep_in.subscribe();
    let ask = async {
        while let Some(said) = asks.recv().await {
            let header = CaHeader::from_bytes(&said).unwrap();
            if header.cmmd == CA_PROTO_READ_NOTIFY && !fault.lost.borrow().is_empty() {
                let mut refusal = header;
                refusal.postsize = 0;
                refusal.cid = ECA_GETFAIL;
                let _ = now.send(refusal.to_bytes().to_vec());
                fault.refused.send_modify(|n| *n += 1);
                continue;
            }
            if header.cmmd == CA_PROTO_CREATE_CHAN {
                channels.lock().unwrap().push((header.cid, named(&said)));
            }
            if matches!(header.cmmd, CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY) {
                fault.keep_in.send_if_modified(|n| match n {
                    Some(n) if *n > 0 => {
                        *n -= 1;
                        true
                    }
                    _ => false,
                });
            }
            let _ = keep_in.wait_for(|n| *n != Some(0)).await;
            match header.cmmd {
                CA_PROTO_WRITE => _ = fault.reads.send_replace(0),
                CA_PROTO_READ_NOTIFY => fault.reads.send_modify(|n| *n += 1),
                _ => {}
            }
            if header.cmmd == CA_PROTO_WRITE && fault.ends_at_a_put.load(Ordering::Relaxed) {
                fault.ended.send_replace(true);
            }
            if *fault.ended.borrow() {
                continue;
            }
            if to_server.write_all(&said).await.is_err() {
                break;
            }
        }
    };
    let hear = async {
        while let Some((header, said)) = message(&mut from_server).await {
            let event = header.cmmd == CA_PROTO_EVENT_ADD;
            let _ = if event && fault.events_late.load(Ordering::Relaxed) {
                later.send((deadline_from_now(EVENT_LAG), said))
            } else if event && *fault.events_kept.borrow() {
                later.send((deadline_from_now(LAG), said))
            } else if fault.quick.load(Ordering::Relaxed) {
                late.send((deadline_from_now(Duration::ZERO), said))
            } else {
                late.send((deadline_from_now(LAG), said))
            };
        }
    };
    let mut events_kept = fault.events_kept.subscribe();
    let (kept, mut told) = mpsc::unbounded_channel();
    let tell_events = async {
        while let Some(said) = told.recv().await {
            let _ = events_kept.wait_for(|kept| !*kept).await;
            let _ = now.send(said);
        }
    };
    let tell = async {
        while let Some(said) = due.recv().await {
            if to_client.write_all(&said).await.is_err() {
                break;
            }
        }
    };
    tokio::select! {
        _ = give_up => {}
        () = listen => {}
        _ = ask => {}
        _ = hear => {}
        _ = lag(answers, now.clone()) => {}
        _ = lag(events, kept) => {}
        () = tell_events => {}
        _ = tell => {}
    }
}
