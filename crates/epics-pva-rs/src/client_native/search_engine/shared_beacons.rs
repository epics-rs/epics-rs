//! What `share_udp(true)` shares: beacon receive, pvxs's `UDPManager` as a
//! context with `shareUDP()` uses it (`udp_collector.cpp:618-637`). One
//! collector per address family and port, on one thread, hands every datagram
//! to each listening client's engine; the search sockets, the search ring and
//! the name servers stay the client's own, as each pvxs context keeps them on
//! its own worker (`client.cpp:549-562`).

use std::collections::HashMap;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, LazyLock, OnceLock, Weak};

use parking_lot::Mutex;
use tokio::sync::mpsc;
use tokio_util::sync::CancellationToken;

use epics_base_rs::net::search_udp::SearchUdpSocketV6;
use epics_base_rs::runtime::task::Reactor;

use super::{
    BeaconListener, McastJoins, PVA_BEACON_UDP_PRIORITY, bind_beacon_udp, bind_beacon_udp_v6,
    recv_from_v6,
};

/// One beacon datagram, as every listener receives it.
#[derive(Clone)]
pub(super) struct BeaconDatagram {
    pub(super) bytes: Arc<[u8]>,
    pub(super) from: SocketAddr,
}

/// A listener's hold on a collector, pvxs's `UDPListener`: the collector
/// stays open while one is held, and dropping it stops the deliveries.
pub(super) struct Subscription {
    collector: Arc<Collector>,
    id: u64,
}

impl Subscription {
    #[cfg(all(test, tokio_backend))]
    pub(super) fn local_addrs(&self) -> Vec<SocketAddr> {
        match &self.collector.io.socket {
            CollectorSocket::V4(l) => l.socket.local_addrs(),
            CollectorSocket::V6(s) => s.local_addrs(),
        }
    }
}

impl Drop for Subscription {
    fn drop(&mut self) {
        self.collector
            .io
            .listeners
            .lock()
            .retain(|(id, _)| *id != self.id);
    }
}

/// Subscribe to the collectors on `port`, opening those not yet open and
/// joining `joins` on them, and return the queue they deliver to. A family
/// whose socket cannot bind is left out, as a client's own beacon sockets
/// are best-effort.
pub(super) async fn subscribe(
    port: u16,
    joins: &McastJoins,
) -> (mpsc::Receiver<BeaconDatagram>, Vec<Subscription>) {
    let (tx, rx) = mpsc::channel(LISTENER_BACKLOG);
    let mut subscriptions = Vec::new();
    for family in [Family::V4, Family::V6] {
        let Some(collector) = collector(family, port).await else {
            continue;
        };
        collector.io.join(joins);
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        collector.io.listeners.lock().push((id, tx.clone()));
        subscriptions.push(Subscription { collector, id });
    }
    (rx, subscriptions)
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Family {
    V4,
    V6,
}

static NEXT_ID: AtomicU64 = AtomicU64::new(0);

/// Datagrams a listener's queue holds before the collector drops the rest
/// for it, as a full socket buffer would: its engine's runtime may be idle.
const LISTENER_BACKLOG: usize = 256;

/// Open collectors, held weakly: the last [`Subscription`] closes one, as
/// pvxs's last `UDPListener` destroys its `UDPCollector`
/// (`udp_collector.cpp:724-731`). Async so that opening one, which binds on
/// the collectors' thread, keeps a second opener of the same port waiting.
static COLLECTORS: LazyLock<tokio::sync::Mutex<HashMap<(Family, u16), Weak<Collector>>>> =
    LazyLock::new(Default::default);

async fn collector(family: Family, port: u16) -> Option<Arc<Collector>> {
    let mut open = COLLECTORS.lock().await;
    if let Some(collector) = open.get(&(family, port)).and_then(Weak::upgrade) {
        return Some(collector);
    }
    let reactor = reactor()?;
    // Bound there: on tokio a socket joins the runtime it is made in.
    let socket = reactor
        .spawn(async move {
            match family {
                Family::V4 => bind_beacon_udp(port, &[]).await.map(CollectorSocket::V4),
                Family::V6 => bind_beacon_udp_v6(port, &[]).await.map(CollectorSocket::V6),
            }
        })
        .await
        .ok()??;
    let io = Arc::new(Io {
        socket,
        listeners: Mutex::new(Vec::new()),
        joined: Mutex::new(Vec::new()),
    });
    let stop = CancellationToken::new();
    reactor.spawn(receive(Arc::clone(&io), stop.clone()));
    let collector = Arc::new(Collector { io, stop });
    open.retain(|_, c| c.strong_count() > 0);
    open.insert((family, port), Arc::downgrade(&collector));
    Some(collector)
}

struct Collector {
    io: Arc<Io>,
    stop: CancellationToken,
}

impl Drop for Collector {
    fn drop(&mut self) {
        self.stop.cancel();
    }
}

struct Io {
    socket: CollectorSocket,
    listeners: Mutex<Vec<(u64, mpsc::Sender<BeaconDatagram>)>>,
    /// Never left, as pvxs never leaves one (`udp_collector.cpp:208`).
    joined: Mutex<Vec<Group>>,
}

enum CollectorSocket {
    V4(BeaconListener),
    V6(SearchUdpSocketV6),
}

#[derive(PartialEq)]
enum Group {
    V4(Ipv4Addr, Ipv4Addr),
    V6(Ipv6Addr, u32),
}

impl Io {
    /// Join the groups of `joins` this socket's family carries and it has
    /// not joined yet, as pvxs's `addListener` does (`udp_collector.cpp:186-197`).
    fn join(&self, joins: &McastJoins) {
        let mut joined = self.joined.lock();
        match &self.socket {
            CollectorSocket::V4(l) => {
                for &(group, iface) in &joins.v4 {
                    let g = Group::V4(group, iface);
                    if !joined.contains(&g) && l.socket.join_multicast_v4(group, iface).is_ok() {
                        joined.push(g);
                    }
                }
            }
            CollectorSocket::V6(s) => {
                for &(group, index) in &joins.v6 {
                    let g = Group::V6(group, index);
                    if !joined.contains(&g) && s.join_multicast_v6(group, index).is_ok() {
                        joined.push(g);
                    }
                }
            }
        }
    }

    async fn recv(&self, buf: &mut [u8]) -> std::io::Result<(usize, SocketAddr)> {
        match &self.socket {
            CollectorSocket::V4(l) => {
                let d = l.socket.recv(buf).await?;
                // Once per datagram, here, rather than once per client.
                #[cfg(not(epics_embedded_target))]
                l.forward_unicast_search(&buf[..d.n], d.src, d.pktinfo);
                Ok((d.n, d.src))
            }
            CollectorSocket::V6(s) => recv_from_v6(Some(s), buf).await,
        }
    }
}

async fn receive(io: Arc<Io>, stop: CancellationToken) {
    let mut buf = vec![0u8; 64 * 1024];
    loop {
        let res = tokio::select! {
            () = stop.cancelled() => return,
            res = io.recv(&mut buf) => res,
        };
        let (n, from) = match res {
            Ok(received) => received,
            Err(e) if e.kind() == std::io::ErrorKind::BrokenPipe => {
                tracing::warn!("shared PVA beacon receive stopped: {e}");
                return;
            }
            Err(_) => continue,
        };
        let datagram = BeaconDatagram {
            bytes: Arc::from(&buf[..n]),
            from,
        };
        io.listeners.lock().retain(|(_, tx)| {
            !matches!(
                tx.try_send(datagram.clone()),
                Err(mpsc::error::TrySendError::Closed(_))
            )
        });
    }
}

/// The collectors' thread, pvxs's `PVXUDP` at its band
/// (`udp_collector.cpp:93`): it serves every sharing client, so it runs on
/// none of theirs. Its one caller holds `COLLECTORS`, so no start races
/// another, and a start that fails is the next opener's to retry.
#[cfg(exec_backend)]
fn reactor() -> Option<Reactor> {
    use epics_base_rs::runtime::background::DedicatedExecutor;
    static THREAD: OnceLock<DedicatedExecutor> = OnceLock::new();
    let thread = match THREAD.get() {
        Some(thread) => thread,
        None => {
            let started = DedicatedExecutor::new("PVAC-beacon", PVA_BEACON_UDP_PRIORITY, 1).ok()?;
            THREAD.get_or_init(|| started)
        }
    };
    Some(Reactor::default().with_executor(thread))
}

/// A runtime of its own rather than the first sharing client's, whose
/// runtime may end while other clients still listen. On a thread started as
/// the `exec_backend` twin's is: a multi-thread runtime panics where its
/// worker cannot start.
#[cfg(tokio_backend)]
fn reactor() -> Option<Reactor> {
    static RUNTIME: OnceLock<tokio::runtime::Handle> = OnceLock::new();
    if RUNTIME.get().is_none() {
        let (started, handle) = std::sync::mpsc::channel();
        std::thread::Builder::new()
            .name("PVAC-beacon".into())
            .spawn(move || {
                let _ = epics_base_rs::runtime::task::enter_ioc_thread(PVA_BEACON_UDP_PRIORITY);
                let Ok(runtime) = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                else {
                    return;
                };
                let _ = started.send(runtime.handle().clone());
                runtime.block_on(std::future::pending::<()>());
            })
            .ok()?;
        let _ = RUNTIME.set(handle.recv().ok()?);
    }
    let _entered = RUNTIME.get()?.enter();
    Reactor::current()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn free_port() -> u16 {
        std::net::UdpSocket::bind("0.0.0.0:0")
            .and_then(|s| s.local_addr())
            .expect("a free UDP port")
            .port()
    }

    fn no_joins() -> McastJoins {
        McastJoins {
            v4: Vec::new(),
            v6: Vec::new(),
        }
    }

    /// The collectors' thread that cannot start leaves its opener with no
    /// subscription, and the next opener starts it once threads are free.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_collector_thread_that_cannot_start_is_left_to_the_next_opener() {
        use crate::client_native::channel::thread_limit::{NoThreads, in_own_process};
        in_own_process(
            "client_native::search_engine::shared_beacons::tests::\
             a_collector_thread_that_cannot_start_is_left_to_the_next_opener",
            || {
                epics_base_rs::runtime::task::test_block_on(async {
                    let port = free_port();
                    let (_rx, refused) = {
                        let _none = NoThreads::new();
                        subscribe(port, &no_joins()).await
                    };
                    assert!(refused.is_empty(), "a collector opened with no thread");
                    assert!(
                        !subscribe(port, &no_joins()).await.1.is_empty(),
                        "the collectors' thread never started once free"
                    );
                });
            },
        );
    }

    async fn is_open(port: u16) -> bool {
        COLLECTORS
            .lock()
            .await
            .get(&(Family::V4, port))
            .is_some_and(|c| c.strong_count() > 0)
    }

    #[epics_macros_rs::epics_test]
    async fn listeners_on_one_port_share_one_collector_that_closes_with_the_last() {
        let port = free_port();
        let (_a_rx, a) = subscribe(port, &no_joins()).await;
        let (_b_rx, b) = subscribe(port, &no_joins()).await;
        assert!(!a.is_empty(), "the v4 collector binds on the host");
        assert!(Arc::ptr_eq(&a[0].collector, &b[0].collector));
        assert_eq!(a[0].collector.io.listeners.lock().len(), 2);

        drop(a);
        assert_eq!(b[0].collector.io.listeners.lock().len(), 1);
        assert!(is_open(port).await);
        drop(b);
        assert!(!is_open(port).await, "the last listener closes it");
    }

    /// A listener that is not reading holds a bounded backlog, as its own
    /// socket's buffer did, while another listener on the same collector
    /// keeps receiving.
    #[epics_macros_rs::epics_test]
    async fn a_listener_that_does_not_read_holds_a_bounded_backlog() {
        let port = free_port();
        let (idle, _idle) = subscribe(port, &no_joins()).await;
        let (mut busy, _busy) = subscribe(port, &no_joins()).await;
        let sender = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        // One at a time, each confirmed through the reading listener, so no
        // socket buffer drops any and the idle backlog counts every one.
        for i in 0..3 * LISTENER_BACKLOG {
            let tag = i.to_le_bytes();
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                loop {
                    sender.send_to(&tag, ("127.0.0.1", port)).unwrap();
                    let wait = std::time::Duration::from_millis(20);
                    while let Ok(Some(d)) =
                        epics_base_rs::runtime::task::timeout(wait, busy.recv()).await
                    {
                        if *d.bytes == tag {
                            return;
                        }
                    }
                }
            })
            .await
            .expect("the reading listener receives each datagram");
        }
        assert!(
            idle.len() <= LISTENER_BACKLOG,
            "an idle listener holds {} datagrams",
            idle.len()
        );
    }

    /// A collector whose socket's poller has stopped ends its receive loop
    /// rather than re-polling a receive that fails at once.
    #[cfg(all(exec_backend, unix))]
    #[test]
    fn a_collector_whose_poller_stopped_ends_its_receive_loop() {
        use epics_base_rs::runtime::task::ThreadPriority;
        use std::future::Future;
        use std::task::{Context, Waker};
        let poller =
            epics_base_rs::runtime::readiness::Poller::new("TPOLL", ThreadPriority::Medium)
                .expect("poller");
        let socket = super::super::BeaconUdpSocket::bind_on(0, &poller).expect("beacon socket");
        let io = Arc::new(Io {
            socket: CollectorSocket::V4(BeaconListener {
                socket,
                #[cfg(not(epics_embedded_target))]
                forward: None,
            }),
            listeners: Mutex::new(Vec::new()),
            joined: Mutex::new(Vec::new()),
        });
        poller.shutdown();
        let (ended_tx, ended) = std::sync::mpsc::channel();
        // A thread of its own, never joined: a loop that does not yield
        // would hold the test's.
        std::thread::spawn(move || {
            let mut receive = std::pin::pin!(receive(io, CancellationToken::new()));
            let poll = receive
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()));
            let _ = ended_tx.send(poll.is_ready());
        });
        assert!(
            ended
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("one poll of the receive loop returns"),
            "the receive loop ends"
        );
    }

    /// The first listener's runtime ending must not take the collector
    /// with it while another listener remains.
    #[cfg(tokio_backend)]
    #[test]
    fn a_collector_outlives_the_runtime_that_opened_it() {
        let port = free_port();
        let first = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        let (mut rx, held) = first.block_on(subscribe(port, &no_joins()));
        drop(first);

        let second = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        second.block_on(async {
            let sender = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let got = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
                loop {
                    sender.send_to(b"beacon", ("127.0.0.1", port)).unwrap();
                    if let Ok(Some(d)) =
                        tokio::time::timeout(std::time::Duration::from_millis(20), rx.recv()).await
                    {
                        return d;
                    }
                }
            })
            .await
            .expect("the collector still receives");
            assert_eq!(&*got.bytes, b"beacon");
        });
        drop(held);
    }
}
