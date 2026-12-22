//! A client derived under another identity (`with_asserted_identity`, the
//! gateway's per-peer upstream client) searches where its parent does and with
//! its parent's search engine: a PV the parent reaches only through its own
//! address list, the derived client reaches too, and neither one's leaving
//! costs the other its searches.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::collections::HashSet;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_base_rs::runtime::task::{Instant, Reactor, deadline_from_now, sleep, timeout};
use epics_pva_rs::client_native::context::{AssertedIdentity, PvaClient};
use epics_pva_rs::client_native::search_engine::Discovered;
use epics_pva_rs::config::Endpoint;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::blocking::{BlockingPvaServer, bind_udp_search};
use epics_pva_rs::server_native::{PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "IDENTITY:PV";
const LATER_PV: &str = "IDENTITY:LATER";

/// A server whose own search port is the only route to it, and that port.
struct Served {
    server: Arc<BlockingPvaServer>,
    search_port: u16,
}

impl Served {
    fn start() -> Self {
        let source = SharedSource::new();
        for name in [PV, LATER_PV] {
            let pv = SharedPV::build_mailbox();
            pv.open(
                FieldDesc::Structure {
                    struct_id: "epics:nt/NTScalar:1.0".into(),
                    fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
                },
                PvField::Structure(PvStructure {
                    struct_id: "epics:nt/NTScalar:1.0".into(),
                    fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
                }),
            )
            .expect("open the PV");
            source.add(name, pv);
        }
        let config = PvaServerConfig::isolated();
        let search = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0), &config)
            .expect("bind the search socket");
        let search_port = search.local_addr().expect("search addr").port();
        let server = Arc::new(
            BlockingPvaServer::bind((Ipv4Addr::LOCALHOST, 0), Arc::new(source), config)
                .expect("bind the server"),
        );
        let reactor = Reactor::current().expect("inside the test runtime");
        let serving = server.clone();
        let searching = reactor.clone();
        std::thread::spawn(move || serving.serve(&reactor, || true));
        let answering = server.clone();
        std::thread::spawn(move || answering.serve_udp_search(search, &searching));
        Self {
            server,
            search_port,
        }
    }
}

impl Drop for Served {
    fn drop(&mut self) {
        self.server.shutdown();
    }
}

/// One name of one SEARCH, and the socket it came from.
#[derive(Clone, PartialEq, Eq, Hash)]
struct Asked {
    from: SocketAddr,
    id: u32,
    name: String,
}

/// Notes each SEARCH sent to it and, while open, passes it on to a server,
/// which answers the asker itself.
struct Relay {
    port: u16,
    asked: Arc<Mutex<Vec<Asked>>>,
    open: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
}

impl Relay {
    fn to(served: &Served, open: bool) -> Self {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind the relay");
        socket
            // not-a-wait: how often the relay looks whether to stop
            .set_read_timeout(Some(Duration::from_millis(50)))
            .expect("a read timeout");
        let relay = Self {
            port: socket.local_addr().expect("relay addr").port(),
            asked: Default::default(),
            open: Arc::new(AtomicBool::new(open)),
            stop: Default::default(),
        };
        let (asked, open, stop) = (relay.asked.clone(), relay.open.clone(), relay.stop.clone());
        let server = (Ipv4Addr::LOCALHOST, served.search_port);
        std::thread::spawn(move || {
            let mut frame = [0; 2048];
            while !stop.load(Ordering::Acquire) {
                let Ok((len, from)) = socket.recv_from(&mut frame) else {
                    continue;
                };
                asked.lock().unwrap().extend(names_in(&frame[..len], from));
                if open.load(Ordering::Acquire) {
                    let _ = socket.send_to(&frame[..len], server);
                }
            }
        });
        relay
    }

    fn asked(&self) -> Vec<Asked> {
        self.asked.lock().unwrap().clone()
    }

    /// The searches for `name` so far, one per asker.
    fn searches(&self, name: &str) -> HashSet<u32> {
        let mut asked = self.asked();
        asked.retain(|a| a.name == name);
        asked.into_iter().map(|a| a.id).collect()
    }

    fn sockets(&self) -> HashSet<SocketAddr> {
        self.asked().into_iter().map(|a| a.from).collect()
    }
}

impl Drop for Relay {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
    }
}

/// The names of a SEARCH: header (8), sequence (4), flags and reserved (4),
/// reply address (16) and port (2), protocols, then the searches.
fn names_in(frame: &[u8], from: SocketAddr) -> Vec<Asked> {
    let big = frame[2] & 0x80 != 0;
    let mut at = 34;
    let mut take = |n: usize| {
        at += n;
        &frame[at - n..at]
    };
    for _ in 0..take(1)[0] {
        let len = take(1)[0];
        take(len.into());
    }
    let count = <[u8; 2]>::try_from(take(2)).unwrap();
    let count = if big {
        u16::from_be_bytes(count)
    } else {
        u16::from_le_bytes(count)
    };
    (0..count)
        .map(|_| {
            let id = u32::from_ne_bytes(take(4).try_into().unwrap());
            let len = take(1)[0];
            let name = String::from_utf8(take(len.into()).to_vec()).unwrap();
            Asked { from, id, name }
        })
        .collect()
}

/// A client that searches `port` on this host and nothing else.
fn searching(port: u16, beacons: &named_port::HeldPort) -> PvaClient {
    PvaClient::builder()
        .addr_list(vec![Endpoint::parse("127.0.0.1", port).expect("endpoint")])
        .auto_addr_list(false)
        .name_servers(Vec::new())
        .broadcast_port(beacons.port)
        .timeout(FACT_BUDGET)
        .build()
}

fn asserted() -> AssertedIdentity {
    AssertedIdentity {
        downstream_method: "x509".into(),
        downstream_authority: "Test CA".into(),
    }
}

/// Waits for `holds`, which something outside the test brings about.
async fn until(what: &str, holds: impl Fn() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !holds() {
        assert!(Instant::now() < deadline, "never: {what}");
        sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_identity_client_finds_a_pv_only_its_parents_addr_list_reaches() {
    let served = Served::start();
    let beacons = named_port::HeldPort::udp();
    let parent = searching(served.search_port, &beacons);
    parent.pvget(PV).await.expect("the parent finds the PV");

    let derived = parent.with_asserted_identity("alice", "peer-host", asserted());
    derived
        .pvget(PV)
        .await
        .expect("the identity client searched somewhere its parent does not");
}

/// Every identity's searches leave by the one socket, whichever client is the
/// first to search, and the socket closes with the last of them.
#[epics_macros_rs::epics_test]
async fn identities_open_no_search_socket_and_the_last_to_leave_closes_it() {
    let served = Served::start();
    let relay = Relay::to(&served, true);
    let beacons = named_port::HeldPort::udp();
    let parent = searching(relay.port, &beacons);
    let alice = parent.with_asserted_identity("alice", "peer-host", asserted());
    let anonymous = parent.with_anonymous_identity(asserted());
    for client in [&alice, &parent, &anonymous] {
        client.pvget(PV).await.expect("every identity finds the PV");
    }
    assert_eq!(relay.searches(PV).len(), 3, "each asks for itself");
    let sockets = relay.sockets();
    assert_eq!(sockets.len(), 1, "an identity opened a search socket");

    // Its own address: with more than ten sockets on one port Linux grants the
    // wildcard beside them.
    let socket = sockets.into_iter().next().unwrap();
    let closed = || UdpSocket::bind(socket).is_ok();
    parent.close();
    drop(alice);
    assert!(!closed(), "the anonymous client still searches");
    anonymous.close();
    until("the search socket closes", closed).await;
}

/// A parent that closes, or is only dropped, leaves its identities searching,
/// whether it had searched before or not.
#[epics_macros_rs::epics_test]
async fn an_identity_client_searches_on_when_its_parent_is_gone() {
    let served = Served::start();
    let beacons = named_port::HeldPort::udp();
    for parent_searched in [true, false] {
        for closed in [true, false] {
            let case = format!("parent searched: {parent_searched}, closed: {closed}");
            let parent = searching(served.search_port, &beacons);
            let alice = parent.with_asserted_identity("alice", "peer-host", asserted());
            let first = if parent_searched { &parent } else { &alice };
            first.pvget(PV).await.expect(&case);
            if closed {
                parent.close();
                assert!(parent.pvget(PV).await.is_err(), "{case}");
            }
            drop(parent);
            alice.pvget(LATER_PV).await.expect(&case);
        }
    }
}

/// Clients waiting for the same name each have their answer, and one that
/// leaves takes its own search with it and no other.
#[epics_macros_rs::epics_test]
async fn an_identity_leaving_ends_its_own_search_alone() {
    let served = Served::start();
    let relay = Relay::to(&served, false);
    let beacons = named_port::HeldPort::udp();
    let parent = searching(relay.port, &beacons);
    let [alice, bob] =
        ["alice", "bob"].map(|user| parent.with_asserted_identity(user, "peer-host", asserted()));
    let reactor = Reactor::current().expect("inside the test runtime");
    let get = |client: &PvaClient| {
        let client = client.clone();
        reactor.spawn(async move { client.pvget(PV).await })
    };

    let alices = get(&alice);
    until("alice searches", || relay.searches(PV).len() == 1).await;
    let gone = relay.searches(PV);
    let others = [get(&parent), get(&bob)];
    until("each searches", || relay.searches(PV).len() == 3).await;
    alice.close();
    let left = timeout(FACT_BUDGET, alices)
        .await
        .expect("alice's get ends");
    assert!(left.expect("no panic").is_err());

    let before = relay.asked().len();
    let again = || {
        let asked = relay.asked().split_off(before);
        asked.into_iter().map(|a| a.id).collect::<HashSet<_>>()
    };
    until("the others search again", || again().len() == 2).await;
    assert!(again().is_disjoint(&gone), "alice's search outlived alice");

    relay.open.store(true, Ordering::Release);
    for other in others {
        let found = timeout(FACT_BUDGET, other).await.expect("an answer");
        found.expect("no panic").expect("the PV is found");
    }
}

/// An identity's discovery ends as it closes, its parent's goes on.
#[epics_macros_rs::epics_test]
async fn a_discovery_ends_with_the_client_that_asked_for_it() {
    let served = Served::start();
    let beacons = named_port::HeldPort::udp();
    let parent = searching(served.search_port, &beacons);
    let alice = parent.with_asserted_identity("alice", "peer-host", asserted());
    let mut alices = alice.discover().await.expect("alice listens");
    let mut parents = parent.discover().await.expect("the parent listens");
    alice.close();
    let end = timeout(FACT_BUDGET, alices.recv()).await;
    assert!(end.expect("the stream ends").is_none());

    parent.ping_all().await.expect("the parent asks");
    let heard = timeout(FACT_BUDGET, parents.recv()).await;
    let heard = heard.expect("a server answers");
    assert!(
        matches!(heard, Some(Discovered::Online { .. })),
        "{heard:?}"
    );
}
