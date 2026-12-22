//! pvxs's `UDPManager` (`udp_collector.cpp`): one socket per address family
//! and port for the whole process, which its servers and clients share, read
//! on a thread of its own, each datagram handed to the listeners whose
//! destination it was sent to.
//!
//! The kernel gives a unicast datagram to one socket of those bound to its
//! port. With one socket per process, a process running a client and a server
//! on a port has no second socket to lose a SEARCH to; between processes, a
//! SEARCH sent to an address of this host is forwarded to the others through
//! the ORIGIN_TAG group on loopback, and only from here.

use std::collections::HashMap;
use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV6};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, LazyLock, Weak};
use std::thread::JoinHandle;

use parking_lot::Mutex;
use tokio::sync::mpsc;
use tracing::debug;

use epics_base_rs::net::search_udp::{CollectedDatagram, CollectorUdpSocket};
use epics_base_rs::runtime::task::{StackSizeClass, ThreadPriority, enter_ioc_thread};
use epics_base_rs::runtime::worker_pool::ThreadCharge;

use crate::proto::{Command, PvaHeader};
use crate::server_native::search_engine::{Origin, ReplyFrom};

/// The collectors' band, pvxs's `PVXUDP` at `epicsThreadPriorityCAServerLow-4`
/// (`udp_collector.cpp:93`).
pub(crate) const PVXUDP_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::CaServerLow.value() - 4);

/// The bytes a SEARCH listener's queue holds where the socket's receive
/// buffer cannot be read: Linux's default one, `net.core.rmem_default` as
/// `SO_RCVBUF` reports it.
const SEARCH_BYTES_UNREAD: usize = 212_992;

/// What a receive buffer charges a datagram beyond its bytes: on Linux 6.14
/// loopback, 222 SEARCH-sized datagrams fill 212992 bytes. Measured on Linux
/// only; elsewhere a datagram is charged its bytes.
#[cfg(target_os = "linux")]
const DATAGRAM_OVERHEAD: usize = 920;
#[cfg(not(target_os = "linux"))]
const DATAGRAM_OVERHEAD: usize = 0;

/// The age at which a collector reads the host's interfaces again, the
/// period of pvxs's `IfMapDaemon` (`evhelper.cpp:766`).
#[cfg(not(epics_embedded_target))]
const IFACE_RECHECK: std::time::Duration = std::time::Duration::from_secs(15);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Family {
    V4,
    V6,
}

impl Family {
    fn any(self) -> IpAddr {
        match self {
            Self::V4 => Ipv4Addr::UNSPECIFIED.into(),
            Self::V6 => Ipv6Addr::UNSPECIFIED.into(),
        }
    }
}

/// What a listener is sent, pvxs's `UDPListener::dest`: every datagram, or
/// those sent to one of these addresses (`udp_collector.cpp:451`). A datagram
/// whose destination is not known is sent to no listener of addresses, as
/// pvxs's unset `origDest` matches none.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Dests {
    Any,
    Only(Vec<IpAddr>),
}

/// An address and the interface it is on, by index: 0 where none was asked
/// for, or none reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Dest {
    pub(crate) ip: IpAddr,
    pub(crate) ifindex: u32,
}

impl Dest {
    /// `ip` on any interface.
    pub(crate) fn anywhere(ip: impl Into<IpAddr>) -> Self {
        Self {
            ip: ip.into(),
            ifindex: 0,
        }
    }

    fn socket_addr(self, port: u16) -> SocketAddr {
        match self.ip {
            IpAddr::V4(ip) => (ip, port).into(),
            IpAddr::V6(ip) => SocketAddrV6::new(ip, port, 0, self.ifindex).into(),
        }
    }

    fn matches(self, other: Self) -> bool {
        self.ip == other.ip
            && (self.ifindex == other.ifindex || self.ifindex == 0 || other.ifindex == 0)
    }
}

/// [`Dests`], each on its interface.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Takes {
    Any,
    Only(Vec<Dest>),
}

impl From<Dests> for Takes {
    fn from(dests: Dests) -> Self {
        match dests {
            Dests::Any => Self::Any,
            Dests::Only(ips) => Self::Only(ips.into_iter().map(Dest::anywhere).collect()),
        }
    }
}

impl Takes {
    fn take(&self, dest: Option<Dest>) -> bool {
        match self {
            Self::Any => true,
            Self::Only(dests) => {
                dest.is_some_and(|dest| dests.iter().any(|&asked| asked.matches(dest)))
            }
        }
    }

    /// The address the collector for these is bound to, and what its
    /// listener takes there. Where the build reads no destination, a
    /// listener of one address takes it by its own collector bound to it,
    /// and one of several is refused.
    fn scope(self, family: Family, port: u16, reads_dest: bool) -> io::Result<(SocketAddr, Self)> {
        match self {
            Self::Only(dests) if !reads_dest => match dests[..] {
                [dest] => Ok((dest.socket_addr(port), Self::Any)),
                _ => Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "this build reads no UDP destination, so it listens on one address a socket",
                )),
            },
            dests => Ok((SocketAddr::new(family.any(), port), dests)),
        }
    }
}

/// A multicast membership a listener needs on its collector's socket.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Group {
    /// The group, on the interface with this address; `0.0.0.0` lets the
    /// routing table choose.
    V4 { group: Ipv4Addr, iface: Ipv4Addr },
    /// The group, on the interface with this index; 0 lets the routing
    /// table choose.
    V6 { group: Ipv6Addr, index: u32 },
}

impl std::fmt::Display for Group {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Group::V4 { group, iface } => write!(f, "{group} on interface {iface}"),
            Group::V6 { group, index } => write!(f, "{group} on interface index {index}"),
        }
    }
}

/// A SEARCH as a server answers it.
#[derive(Clone, Debug)]
pub struct Search {
    /// The SEARCH, without the ORIGIN_TAG it was forwarded under.
    pub frame: Arc<[u8]>,
    pub src: SocketAddr,
    pub(crate) origin: Origin,
    pub(crate) reply_from: ReplyFrom,
}

impl Search {
    /// The bytes it holds in a queue: what the receive buffer charged it.
    fn held(&self) -> usize {
        DATAGRAM_OVERHEAD + self.frame.len()
    }
}

/// A datagram that opens with a BEACON.
#[derive(Clone, Debug)]
pub struct Beacon {
    pub bytes: Arc<[u8]>,
    pub from: SocketAddr,
}

/// The process's collectors, or a set of its own: pvxs's
/// `UDPManager::instance(share)` (`udp_collector.cpp:618-637`).
#[derive(Clone)]
pub struct UdpManager(Arc<Registry>);

/// Open collectors by bound address, held weakly: the last
/// [`Listener`] of one closes it, as pvxs's last `UDPListener` destroys its
/// `UDPCollector` (`udp_collector.cpp:724-731`).
struct Registry {
    open: Mutex<HashMap<SocketAddr, Weak<Collector>>>,
    reads_dest: bool,
}

impl Default for Registry {
    fn default() -> Self {
        Self {
            open: Mutex::default(),
            reads_dest: CollectorUdpSocket::READS_DEST,
        }
    }
}

static SHARED: LazyLock<Mutex<Weak<Registry>>> = LazyLock::new(Default::default);

static NEXT_ID: AtomicU64 = AtomicU64::new(0);

impl UdpManager {
    /// The process's collectors under `share`; otherwise a set no other
    /// caller reaches, whose sockets share their ports with the process's
    /// as with another process's.
    pub fn instance(share: bool) -> Self {
        if !share {
            return Self(Arc::default());
        }
        let mut shared = SHARED.lock();
        if let Some(registry) = shared.upgrade() {
            return Self(registry);
        }
        let registry = Arc::<Registry>::default();
        *shared = Arc::downgrade(&registry);
        Self(registry)
    }

    /// Receive the SEARCHes sent to `dests` on `port`, joining `joins`.
    /// Port 0 opens a collector on a number the kernel picks.
    pub fn on_search(
        &self,
        family: Family,
        port: u16,
        dests: Dests,
        joins: &[Group],
    ) -> io::Result<SearchListener> {
        self.on_search_of(family, port, dests.into(), joins)
    }

    /// [`Self::on_search`], of destinations each on its interface.
    pub(crate) fn on_search_of(
        &self,
        family: Family,
        port: u16,
        takes: Takes,
        joins: &[Group],
    ) -> io::Result<SearchListener> {
        let (tx, rx) = mpsc::unbounded_channel();
        let held = Arc::<AtomicUsize>::default();
        let queue = SearchQueue {
            tx,
            held: Arc::clone(&held),
            dropped: 0,
            logged: 0,
        };
        let listener = self.listen(family, port, takes, joins, Deliver::Search(queue))?;
        Ok(SearchListener { rx, held, listener })
    }

    /// Send the BEACONs sent to `dests` on `port` to `to`, joining `joins`;
    /// one that finds `to` full is dropped.
    pub fn on_beacon(
        &self,
        family: Family,
        port: u16,
        dests: Dests,
        joins: &[Group],
        to: mpsc::Sender<Beacon>,
    ) -> io::Result<Listener> {
        self.listen(family, port, dests.into(), joins, Deliver::Beacon(to))
    }

    fn listen(
        &self,
        family: Family,
        port: u16,
        takes: Takes,
        joins: &[Group],
        deliver: Deliver,
    ) -> io::Result<Listener> {
        let (bind, takes) = takes.scope(family, port, self.0.reads_dest)?;
        let collector = self.collector(bind)?;
        collector.join(joins);
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        collector
            .listeners
            .lock()
            .push(Entry { id, takes, deliver });
        Ok(Listener { collector, id })
    }

    fn collector(&self, mut bind: SocketAddr) -> io::Result<Arc<Collector>> {
        let mut open = self.0.open.lock();
        if bind.port() != 0
            && let Some(collector) = open.get(&bind).and_then(Weak::upgrade)
        {
            return Ok(collector);
        }
        let collector = Arc::new(Collector::open(bind, Arc::clone(&self.0))?);
        open.retain(|_, c| c.strong_count() > 0);
        bind.set_port(collector.port);
        open.insert(bind, Arc::downgrade(&collector));
        Ok(collector)
    }
}

/// A listener's hold on its collector, pvxs's `UDPListener`: the collector
/// stays open while one is held, and dropping it ends the deliveries.
pub struct Listener {
    collector: Arc<Collector>,
    id: u64,
}

impl Listener {
    /// The port the collector is bound to, the kernel's pick under port 0.
    pub fn port(&self) -> u16 {
        self.collector.port
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        self.collector.listeners.lock().retain(|e| e.id != self.id);
    }
}

/// A [`Listener`] for SEARCH and the queue it is delivered to.
pub struct SearchListener {
    rx: mpsc::UnboundedReceiver<Search>,
    /// The bytes of SEARCH queued, shared with the collector's
    /// [`SearchQueue`].
    held: Arc<AtomicUsize>,
    listener: Listener,
}

impl SearchListener {
    pub async fn recv(&mut self) -> Option<Search> {
        let search = self.rx.recv().await?;
        Some(self.taken(search))
    }

    /// [`Self::recv`] from a thread outside any runtime.
    pub fn blocking_recv(&mut self) -> Option<Search> {
        let search = self.rx.blocking_recv()?;
        Some(self.taken(search))
    }

    #[cfg(test)]
    fn try_recv(&mut self) -> Option<Search> {
        let search = self.rx.try_recv().ok()?;
        Some(self.taken(search))
    }

    fn taken(&self, search: Search) -> Search {
        self.held.fetch_sub(search.held(), Ordering::Relaxed);
        search
    }

    pub fn port(&self) -> u16 {
        self.listener.port()
    }

    /// The SEARCHes delivered and not read yet.
    #[cfg(test)]
    pub(crate) fn queued(&self) -> usize {
        self.rx.len()
    }

    /// Answer a SEARCH from the collector's socket, as pvxs's
    /// `UDPManager::Search::reply` does, leaving from `from` where Linux
    /// lets it be named (`udp_collector.cpp:514-518`) and as the routing
    /// table chooses otherwise. `from` may have left this host since the
    /// interfaces were read, or its interface may have no route to `dest`;
    /// the reply then goes out as the routing table chooses, and the
    /// interfaces are read again.
    pub(crate) fn reply(
        &self,
        bytes: &[u8],
        dest: SocketAddr,
        from: ReplyFrom,
    ) -> io::Result<usize> {
        let socket = &self.listener.collector.socket;
        #[cfg(target_os = "linux")]
        if !from.is_any() {
            return match crate::server_native::search_engine::send_from(
                socket.socket(),
                bytes,
                dest,
                from,
            ) {
                // A kernel before Linux 5.4 says EINVAL. A `dest` that is at
                // fault gives any of these as well, which the second send
                // then reports.
                Err(e)
                    if matches!(
                        e.raw_os_error(),
                        Some(libc::ENETUNREACH | libc::EINVAL | libc::ENODEV)
                    ) =>
                {
                    let sent = socket.send_to(bytes, dest)?;
                    self.listener
                        .collector
                        .ifaces_stale
                        .store(true, Ordering::Release);
                    Ok(sent)
                }
                sent => sent,
            };
        }
        #[cfg(not(target_os = "linux"))]
        let _ = from;
        socket.send_to(bytes, dest)
    }

    /// A [`SearchStop`] for this listener.
    pub fn stop(&self) -> SearchStop {
        SearchStop {
            listeners: Arc::downgrade(&self.listener.collector.listeners),
            id: self.listener.id,
        }
    }
}

/// Ends its [`SearchListener`]'s deliveries when dropped, so that a reader
/// waiting in [`SearchListener::blocking_recv`] gets `None` once the queue
/// is drained, without the reader dropping its listener.
pub struct SearchStop {
    listeners: Weak<Mutex<Vec<Entry>>>,
    id: u64,
}

impl Drop for SearchStop {
    fn drop(&mut self) {
        if let Some(listeners) = self.listeners.upgrade() {
            listeners.lock().retain(|e| e.id != self.id);
        }
    }
}

struct Entry {
    id: u64,
    takes: Takes,
    deliver: Deliver,
}

enum Deliver {
    Search(SearchQueue),
    Beacon(mpsc::Sender<Beacon>),
}

/// The collector's end of a [`SearchListener`]'s queue, which holds at most
/// the bytes the socket's receive buffer does (`SO_RCVBUF`): pvxs answers on
/// the collector's thread (`udp_collector.cpp:452-455`), so its only queue
/// is the kernel's buffer. A SEARCH past it is dropped, so one listener that
/// stops reading holds up none of the others on its port, and the drops are
/// counted and logged as the buffer's overflow is (`:244-247`).
struct SearchQueue {
    tx: mpsc::UnboundedSender<Search>,
    held: Arc<AtomicUsize>,
    dropped: u32,
    logged: u32,
}

impl SearchQueue {
    fn offer(&mut self, search: &Search, bytes: usize, port: u16) {
        let cost = search.held();
        if self.held.load(Ordering::Relaxed) + cost > bytes {
            self.dropped = self.dropped.wrapping_add(1);
            return;
        }
        if self.dropped != self.logged {
            debug!(
                "UDP collector on {port}: a SEARCH listener's queue overflowed: {} -> {}",
                self.logged, self.dropped
            );
            self.logged = self.dropped;
        }
        self.held.fetch_add(cost, Ordering::Relaxed);
        let _ = self.tx.send(search.clone());
    }
}

struct Collector {
    port: u16,
    family: Family,
    socket: Arc<CollectorUdpSocket>,
    listeners: Arc<Mutex<Vec<Entry>>>,
    /// The groups joined on `socket`, none ever left, as pvxs never leaves
    /// one (`udp_collector.cpp:208`).
    joined: Mutex<Vec<Group>>,
    /// Shared with [`HostRoutes::stale`].
    #[cfg(target_os = "linux")]
    ifaces_stale: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    _registry: Arc<Registry>,
}

impl Collector {
    fn open(bind: SocketAddr, registry: Arc<Registry>) -> io::Result<Self> {
        let family = match bind {
            SocketAddr::V4(_) => Family::V4,
            SocketAddr::V6(_) => Family::V6,
        };
        let socket = Arc::new(CollectorUdpSocket::bind(bind)?);
        let port = socket.local_addr()?.port();
        #[cfg(not(epics_embedded_target))]
        let ifaces_stale = Arc::new(AtomicBool::new(false));
        let mut routes = Routes {
            port,
            #[cfg(not(epics_embedded_target))]
            host: (bind.ip() == Family::V4.any())
                .then(|| HostRoutes::new(port, Arc::clone(&ifaces_stale))),
        };
        let search_bytes = socket.recv_buffer_size().unwrap_or_else(|e| {
            debug!(
                "UDP collector on {port}: SO_RCVBUF: {e}; queues hold {SEARCH_BYTES_UNREAD} bytes"
            );
            SEARCH_BYTES_UNREAD
        });
        let listeners: Arc<Mutex<Vec<Entry>>> = Arc::default();
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let (socket, listeners, stop) = (
                Arc::clone(&socket),
                Arc::clone(&listeners),
                Arc::clone(&stop),
            );
            let charge = ThreadCharge::fixed(StackSizeClass::Medium);
            std::thread::Builder::new()
                .name("PVXUDP".into())
                .stack_size(StackSizeClass::Medium.bytes())
                .spawn(move || {
                    let _charge = charge;
                    let _ = enter_ioc_thread(PVXUDP_PRIORITY);
                    receive(&socket, &mut routes, &listeners, &stop, search_bytes);
                })?
        };
        Ok(Self {
            port,
            family,
            socket,
            listeners,
            joined: Mutex::default(),
            #[cfg(target_os = "linux")]
            ifaces_stale,
            stop,
            thread: Some(thread),
            _registry: registry,
        })
    }

    /// Join each of `joins` of this socket's family not joined yet. One that
    /// fails stays out of `joined`, so the next listener tries it again, as
    /// pvxs's `addListener` does (`udp_collector.cpp:186-197`).
    fn join(&self, joins: &[Group]) {
        let mut joined = self.joined.lock();
        for &group in joins {
            if joined.contains(&group) {
                continue;
            }
            let result = match (group, self.family) {
                (Group::V4 { group, iface }, Family::V4) => {
                    self.socket.join_multicast_v4(group, iface)
                }
                (Group::V6 { group, index }, Family::V6) => {
                    self.socket.join_multicast_v6(group, index)
                }
                _ => continue,
            };
            match result {
                Ok(()) => joined.push(group),
                Err(e) => tracing::warn!(
                    "UDP collector on {}: cannot join multicast group {group}: {e}; what is sent \
                     to it is not received there",
                    self.port
                ),
            }
        }
    }
}

impl Drop for Collector {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        self.socket.wake();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn receive(
    socket: &CollectorUdpSocket,
    routes: &mut Routes,
    listeners: &Mutex<Vec<Entry>>,
    stop: &AtomicBool,
    search_bytes: usize,
) {
    let mut buf = vec![0u8; 0x10000];
    let mut drops = 0u32;
    while !stop.load(Ordering::Acquire) {
        let datagram = match socket.recv(&mut buf) {
            Ok(Some(d)) => d,
            Ok(None) => continue,
            Err(e) => {
                debug!("UDP collector on {}: receive: {e}", routes.port);
                continue;
            }
        };
        if datagram.drops != drops {
            debug!(
                "UDP collector on {} overflowed its buffer: {drops} -> {}",
                routes.port, datagram.drops
            );
            drops = datagram.drops;
        }
        match routes.route(&buf[..datagram.n], &datagram) {
            Routed::Drop => {}
            #[cfg(not(epics_embedded_target))]
            Routed::Forward(bytes) => routes.forward(socket, &bytes, datagram.src),
            Routed::Search(search, dest) => {
                for entry in listeners.lock().iter_mut().filter(|e| e.takes.take(dest)) {
                    if let Deliver::Search(queue) = &mut entry.deliver {
                        queue.offer(&search, search_bytes, routes.port);
                    }
                }
            }
            Routed::Beacon(beacon, dest) => {
                for entry in listeners.lock().iter().filter(|e| e.takes.take(dest)) {
                    if let Deliver::Beacon(tx) = &entry.deliver {
                        let _ = tx.try_send(beacon.clone());
                    }
                }
            }
        }
    }
}

/// What a datagram is for, pvxs's `handle_one` and `process_one`.
#[derive(Debug)]
enum Routed {
    Drop,
    /// A SEARCH sent to an address of this host, to go to the ORIGIN_TAG
    /// group instead of its listeners.
    #[cfg(not(epics_embedded_target))]
    Forward(Vec<u8>),
    /// With the destination a listener's [`Takes`] is matched against.
    Search(Search, Option<Dest>),
    Beacon(Beacon, Option<Dest>),
}

/// How a datagram reached the socket, pvxs's `origin_t`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Arrival {
    /// Through the ORIGIN_TAG group on loopback, pvxs `Forwarded`.
    #[cfg(not(epics_embedded_target))]
    Group,
    /// Out of a CMD_ORIGIN_TAG naming this address, pvxs `OriginTag`.
    #[cfg(not(epics_embedded_target))]
    Tagged(Ipv4Addr),
    /// To an address of the interface it arrived on, pvxs `Forwarding`.
    #[cfg(not(epics_embedded_target))]
    Unicast(Ipv4Addr),
    /// To a broadcast or group, or on the IPv6 socket, answered from here,
    /// pvxs `Broadcast`.
    Direct(ReplyFrom),
    /// With no destination to tell: the build or the OS reports none.
    Unknown,
}

struct Routes {
    port: u16,
    /// The v4 socket's; the v6 one forwards nothing and takes no tag.
    #[cfg(not(epics_embedded_target))]
    host: Option<HostRoutes>,
}

/// The host's interfaces, read by the receiving thread alone: before a
/// datagram when the last reading is [`IFACE_RECHECK`] old or found stale.
#[cfg(not(epics_embedded_target))]
struct HostRoutes {
    port: u16,
    ifaces: crate::server_native::search_engine::IfaceRoutes,
    loopback: Vec<u32>,
    local_v4: std::collections::HashSet<Ipv4Addr>,
    /// `None` until a reading succeeds.
    read: Option<std::time::Instant>,
    /// Set by a reply whose source address was gone.
    stale: Arc<AtomicBool>,
}

#[cfg(not(epics_embedded_target))]
impl HostRoutes {
    fn new(port: u16, stale: Arc<AtomicBool>) -> Self {
        let mut routes = Self {
            port,
            ifaces: crate::server_native::search_engine::IfaceRoutes::new(&[]),
            loopback: Vec::new(),
            local_v4: std::collections::HashSet::new(),
            read: None,
            stale,
        };
        routes.refresh();
        routes
    }

    fn due(&self) -> bool {
        self.stale.load(Ordering::Acquire)
            || self.read.is_none_or(|read| read.elapsed() >= IFACE_RECHECK)
    }

    /// A failed reading keeps the last one, and the next datagram reads
    /// again.
    fn refresh(&mut self) {
        match epics_base_rs::net::IfaceMap::new() {
            Ok(map) => self.take(&map.all()),
            Err(e) if self.read.is_none() => tracing::warn!(
                "UDP collector on {}: no interface list ({e}); a SEARCH sent to this host is not \
                 forwarded to its other processes",
                self.port
            ),
            Err(e) => debug!("UDP collector on {}: interface list: {e}", self.port),
        }
    }

    fn take(&mut self, ifaces: &[epics_base_rs::net::IfaceInfo]) {
        self.ifaces = crate::server_native::search_engine::IfaceRoutes::new(ifaces);
        self.loopback = ifaces
            .iter()
            .filter(|i| i.ip.is_loopback() && i.index != 0)
            .map(|i| i.index)
            .collect();
        self.local_v4 = ifaces.iter().map(|i| i.ip).collect();
        self.read = Some(std::time::Instant::now());
        self.stale.store(false, Ordering::Release);
    }

    /// pvxs `handle_one` (`udp_collector.cpp:273-318`); `None` for the group
    /// on any interface but loopback.
    fn arrival(&self, datagram: &CollectedDatagram) -> Option<Arrival> {
        use crate::server_native::search_engine::DestClass;
        let Some(IpAddr::V4(dest)) = datagram.dest else {
            return Some(Arrival::Unknown);
        };
        if dest == epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP {
            return self
                .loopback
                .contains(&datagram.ifindex)
                .then_some(Arrival::Group);
        }
        Some(match self.ifaces.classify(dest, datagram.ifindex) {
            DestClass::Unicast(ip) => Arrival::Unicast(ip),
            DestClass::Broadcast(ip) => Arrival::Direct(ip.into()),
        })
    }
}

/// The interface a datagram came in on, 0 where nothing says.
fn came_in_on(datagram: &CollectedDatagram) -> u32 {
    match (datagram.ifindex, datagram.src) {
        (0, SocketAddr::V6(src)) => src.scope_id(),
        (index, _) => index,
    }
}

/// How a datagram on a socket without `HostRoutes` arrived. One on the IPv6
/// socket is answered from the interface it came in on, and from the address
/// it was sent to unless that is a group.
fn unrouted(datagram: &CollectedDatagram) -> Arrival {
    if datagram.src.is_ipv4() {
        return Arrival::Unknown;
    }
    Arrival::Direct(ReplyFrom {
        ip: datagram
            .dest
            .filter(|dest| !dest.is_multicast())
            .unwrap_or(Ipv6Addr::UNSPECIFIED.into()),
        ifindex: came_in_on(datagram),
    })
}

impl Routes {
    /// `HostRoutes::lacks_address_of`; where no routes are kept, no answer
    /// depends on it.
    fn lacks_address_of(&self, raw: &[u8], datagram: &CollectedDatagram) -> bool {
        #[cfg(not(epics_embedded_target))]
        return (self.host.as_ref()).is_some_and(|host| host.lacks_address_of(raw, datagram));
        #[cfg(epics_embedded_target)]
        {
            let _ = (raw, datagram);
            false
        }
    }

    fn route(&self, raw: &[u8], datagram: &CollectedDatagram) -> Routed {
        let src = datagram.src;
        // A multicast source is forged; answering it would amplify
        // (`udp_collector.cpp:261-265`).
        if src.ip().is_multicast() {
            return Routed::Drop;
        }
        // The v6 socket is v6-only, so a v4-mapped source on it is forged.
        if let IpAddr::V6(ip) = src.ip()
            && ip.to_ipv4_mapped().is_some()
        {
            return Routed::Drop;
        }
        #[cfg(not(epics_embedded_target))]
        let arrival = match &mut self.host {
            Some(host) => {
                if host.due() {
                    host.refresh();
                }
                host.arrival(datagram)
            }
            None => Some(unrouted(datagram)),
        };
        #[cfg(epics_embedded_target)]
        let arrival = Some(unrouted(datagram));
        let Some(arrival) = arrival else {
            return Routed::Drop;
        };
        let dest = datagram.dest.map(|ip| Dest {
            ip,
            ifindex: came_in_on(datagram),
        });
        #[cfg(not(epics_embedded_target))]
        let dest = match arrival {
            Arrival::Group => Some(Dest::anywhere(Ipv4Addr::UNSPECIFIED)),
            _ => dest,
        };
        self.process(raw, src, arrival, dest)
    }

    /// pvxs `process_one` (`udp_collector.cpp:322-470`): the first header
    /// decides, and a datagram that opens otherwise is dropped.
    fn process(&self, raw: &[u8], src: SocketAddr, arrival: Arrival, dest: Option<Dest>) -> Routed {
        let Ok(header) = PvaHeader::decode(&mut std::io::Cursor::new(raw)) else {
            return Routed::Drop;
        };
        if header.flags.is_control() || !header.flags.unsegmented() {
            return Routed::Drop;
        }
        let command = header.command;
        if command == Command::Search.code() {
            let (origin, reply_from) = match arrival {
                #[cfg(not(epics_embedded_target))]
                Arrival::Unicast(ip) => {
                    return crate::server_native::search_engine::origin_tag_forward(raw, src, ip)
                        .map_or(Routed::Drop, Routed::Forward);
                }
                Arrival::Direct(from) => (Origin::Direct, from),
                #[cfg(not(epics_embedded_target))]
                Arrival::Group => (Origin::Forwarded, Ipv4Addr::UNSPECIFIED.into()),
                #[cfg(not(epics_embedded_target))]
                Arrival::Tagged(ip) => (Origin::FromOriginTag, ip.into()),
                Arrival::Unknown => (Origin::Direct, Ipv4Addr::UNSPECIFIED.into()),
            };
            let search = Search {
                frame: Arc::from(raw),
                src,
                origin,
                reply_from,
            };
            return Routed::Search(search, dest);
        }
        if command == Command::Beacon.code() {
            let beacon = Beacon {
                bytes: Arc::from(raw),
                from: src,
            };
            return Routed::Beacon(beacon, dest);
        }
        #[cfg(not(epics_embedded_target))]
        if command == Command::OriginTag.code() {
            return self.peel(raw, src, arrival);
        }
        Routed::Drop
    }

    /// A CMD_ORIGIN_TAG is honoured through the group, or where nothing says
    /// how it came, and only for a wildcard or local origin
    /// (`udp_collector.cpp:496-534`); what it carries is then processed as
    /// sent to that origin.
    #[cfg(not(epics_embedded_target))]
    fn peel(&self, raw: &[u8], src: SocketAddr, arrival: Arrival) -> Routed {
        use crate::server_native::search_engine::{LoopbackClass, classify_loopback_datagram};
        let Some(host) = &self.host else {
            return Routed::Drop;
        };
        if !matches!(arrival, Arrival::Group | Arrival::Unknown) {
            return Routed::Drop;
        }
        match classify_loopback_datagram(raw, &host.local_v4) {
            LoopbackClass::OriginTag {
                reply_iface_ip,
                inner,
            } => self.process(
                inner,
                src,
                Arrival::Tagged(reply_iface_ip),
                Some(Dest::anywhere(reply_iface_ip)),
            ),
            LoopbackClass::BareSearch | LoopbackClass::Drop => Routed::Drop,
        }
    }

    /// pvxs `forwardM` (`udp_collector.cpp:544-567`), from the collector's
    /// own socket, whose multicast leaves on loopback.
    #[cfg(not(epics_embedded_target))]
    fn forward(&self, socket: &CollectorUdpSocket, bytes: &[u8], from: SocketAddr) {
        let group = SocketAddr::from((epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP, self.port));
        if let Err(e) = socket.send_to(bytes, group) {
            debug!("ORIGIN_TAG forward of a SEARCH from {from} failed: {e}");
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::codec::PvaCodec;
    use crate::proto::ByteOrder;
    use std::time::Instant;

    fn search_frame(id: u32) -> Vec<u8> {
        search_frame_named(id, "COLLECTOR:PV")
    }

    fn search_frame_named(id: u32, name: &str) -> Vec<u8> {
        PvaCodec { big_endian: false }.build_search(id, id, name, [0; 4], 9, true)
    }

    fn search_id(frame: &[u8]) -> u32 {
        u32::from_le_bytes(frame[8..12].try_into().expect("a SEARCH payload"))
    }

    fn beacon_frame() -> Vec<u8> {
        let mut frame = Vec::new();
        PvaHeader::application(true, ByteOrder::Little, Command::Beacon.code(), 0)
            .write_into(&mut frame);
        frame
    }

    fn deadline() -> Instant {
        epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET)
    }

    #[test]
    fn a_listener_takes_what_was_sent_to_its_destinations() {
        let ip: IpAddr = "fe80::2".parse().unwrap();
        let at = |ifindex| Dest { ip, ifindex };
        let other = Dest {
            ip: "fe80::3".parse().unwrap(),
            ifindex: 1,
        };
        assert!(Takes::Any.take(Some(other)));
        assert!(Takes::Any.take(None));
        let on_1 = Takes::Only(vec![at(1)]);
        assert!(on_1.take(Some(at(1))));
        assert!(!on_1.take(Some(at(2))), "the address on another interface");
        assert!(on_1.take(Some(at(0))), "an interface no one reported");
        assert!(!on_1.take(Some(other)));
        assert!(
            !on_1.take(None),
            "a datagram with no destination to tell is no address's"
        );
        assert!(Takes::from(Dests::Only(vec![ip])).take(Some(at(2))));
    }

    /// The collectors of a build that reads no destination.
    fn blind() -> UdpManager {
        UdpManager(Arc::new(Registry {
            reads_dest: false,
            ..Registry::default()
        }))
    }

    #[test]
    fn the_address_bound_where_no_destination_is_read_keeps_its_interface() {
        let dest = Dest {
            ip: "fe80::2".parse().unwrap(),
            ifindex: 7,
        };
        let bound = |reads_dest| {
            let takes = Takes::Only(vec![dest]);
            takes.scope(Family::V6, 5076, reads_dest).unwrap()
        };
        let on_7 = "[fe80::2%7]:5076".parse().unwrap();
        assert_eq!(bound(false), (on_7, Takes::Any));
        let wildcard = "[::]:5076".parse().unwrap();
        assert_eq!(bound(true), (wildcard, Takes::Only(vec![dest])));
    }

    /// Where the build reads no destination, a listener of one address has
    /// its own collector bound to it, which takes none of what is sent to
    /// the host's other addresses on the port: the wildcard's.
    #[test]
    fn a_listener_of_one_address_binds_it_where_no_destination_is_read() {
        let blind = blind();
        let two = Ipv4Addr::new(127, 0, 0, 2);
        // The wildcard picks the number: one free on 127.0.0.2 alone may be
        // somebody's on another address.
        let mut wildcard = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("the wildcard binds");
        let port = wildcard.port();
        let mut scoped = blind
            .on_search(Family::V4, port, Dests::Only(vec![two.into()]), &[])
            .expect("127.0.0.2 co-binds");
        let senders = senders(1);
        let (mut got_scoped, mut got_wildcard) = (Vec::new(), Vec::new());
        let until = deadline();
        while !(got_scoped.contains(&2) && got_wildcard.contains(&1)) {
            for (id, to) in [(1, Ipv4Addr::LOCALHOST), (2, two)] {
                senders[0]
                    .send_to(&search_frame(id), (to, port))
                    .expect("send a SEARCH");
            }
            std::thread::yield_now();
            drain(&mut scoped, &mut got_scoped);
            drain(&mut wildcard, &mut got_wildcard);
            assert!(
                Instant::now() < until,
                "127.0.0.2 took {got_scoped:?}, the wildcard {got_wildcard:?}"
            );
        }
        assert!(got_scoped.iter().all(|&id| id == 2), "{got_scoped:?}");
        assert!(
            blind
                .on_search(
                    Family::V4,
                    port,
                    Dests::Only(vec![two.into(), Ipv4Addr::LOCALHOST.into()]),
                    &[],
                )
                .is_err_and(|e| e.kind() == io::ErrorKind::Unsupported),
            "a listener of two addresses has no one address to bind"
        );
    }

    #[cfg(not(epics_embedded_target))]
    mod routing {
        use super::*;
        use std::net::SocketAddrV4;

        const PORT: u16 = 5076;

        fn v4() -> (Routes, u32) {
            let host = HostRoutes::new(PORT, Arc::default());
            let lo = *host.loopback.first().expect("a loopback interface");
            let routes = Routes {
                port: PORT,
                host: Some(host),
            };
            (routes, lo)
        }

        fn arrived(src: SocketAddr, dest: IpAddr, ifindex: u32) -> CollectedDatagram {
            CollectedDatagram {
                n: 0,
                src,
                dest: Some(dest),
                ifindex,
                drops: 0,
            }
        }

        fn peer() -> SocketAddr {
            SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 40000))
        }

        fn group() -> IpAddr {
            IpAddr::V4(epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP)
        }

        fn forwarded() -> (Routes, u32, Vec<u8>) {
            let (mut routes, lo) = v4();
            let to_host = arrived(peer(), IpAddr::V4(Ipv4Addr::LOCALHOST), lo);
            let Routed::Forward(bytes) = routes.route(&search_frame(7), &to_host) else {
                panic!("a SEARCH sent to this host is forwarded");
            };
            (routes, lo, bytes)
        }

        /// pvxs `Forwarding` (`udp_collector.cpp:385-396`): a SEARCH sent to
        /// an address of this host goes to the group tagged with that
        /// address, and not to the listeners, which take it from the group.
        #[test]
        fn a_search_sent_to_this_host_goes_to_the_group_only() {
            let (_, _, bytes) = forwarded();
            let (origin, inner) = PvaCodec::try_peel_origin_tag(&bytes).expect("a tag");
            assert_eq!(origin, Some(Ipv4Addr::LOCALHOST));
            assert_eq!(search_id(inner), 7);
        }

        #[test]
        fn a_tagged_search_through_the_group_is_sent_to_its_origin() {
            let (mut routes, lo, bytes) = forwarded();
            let Routed::Search(search, dest) = routes.route(&bytes, &arrived(peer(), group(), lo))
            else {
                panic!("the forward is delivered");
            };
            assert_eq!(dest, Some(Dest::anywhere(Ipv4Addr::LOCALHOST)));
            assert_eq!(search.origin, Origin::FromOriginTag);
            assert_eq!(search.reply_from, Ipv4Addr::LOCALHOST.into());
            assert_eq!(search_id(&search.frame), 7);
        }

        /// pvxs joins the group on loopback only (`:157`, `:278`).
        #[test]
        fn the_group_on_another_interface_is_dropped() {
            let (mut routes, lo, bytes) = forwarded();
            let elsewhere = arrived(peer(), group(), lo.wrapping_add(1000));
            assert!(matches!(routes.route(&bytes, &elsewhere), Routed::Drop));
        }

        /// Routes read before loopback had `127.0.0.1`, with a SEARCH sent
        /// to it.
        fn renumbered() -> (Routes, CollectedDatagram) {
            let (mut routes, lo) = v4();
            routes
                .host
                .as_mut()
                .expect("the v4 socket's interfaces")
                .take(&[epics_base_rs::net::IfaceInfo {
                    index: lo,
                    name: "lo".into(),
                    ip: Ipv4Addr::new(127, 0, 0, 9),
                    netmask: Ipv4Addr::new(255, 0, 0, 0),
                    broadcast: None,
                    up_non_loopback: false,
                }]);
            let to_host = arrived(peer(), IpAddr::V4(Ipv4Addr::LOCALHOST), lo);
            (routes, to_host)
        }

        #[test]
        fn an_address_gained_since_is_this_hosts_once_the_reading_is_old() {
            let (mut routes, to_host) = renumbered();
            let Routed::Search(search, _) = routes.route(&search_frame(1), &to_host) else {
                panic!("not an address of the last reading");
            };
            assert_eq!(search.reply_from, Ipv4Addr::new(127, 0, 0, 9).into());
            let host = routes.host.as_mut().expect("the interfaces");
            host.read = Instant::now().checked_sub(IFACE_RECHECK);
            assert!(matches!(
                routes.route(&search_frame(2), &to_host),
                Routed::Forward(_)
            ));
        }

        #[test]
        fn an_address_gained_since_is_this_hosts_once_a_reply_found_one_gone() {
            let (mut routes, to_host) = renumbered();
            let host = routes.host.as_ref().expect("the interfaces");
            host.stale.store(true, Ordering::Release);
            assert!(matches!(
                routes.route(&search_frame(1), &to_host),
                Routed::Forward(_)
            ));
            let host = routes.host.as_ref().expect("the interfaces");
            assert!(!host.due(), "read once for it, not before every datagram");
        }

        /// A tag that did not come through the group is not honoured
        /// (`:522-533`).
        #[test]
        fn a_tag_sent_to_an_address_is_dropped() {
            let (mut routes, lo, bytes) = forwarded();
            let direct = arrived(peer(), IpAddr::V4(Ipv4Addr::LOCALHOST), lo);
            assert!(matches!(routes.route(&bytes, &direct), Routed::Drop));
        }

        /// pvxs `Forwarded` without a tag (`:278-284`): sent to the wildcard,
        /// so only a listener on every destination takes it.
        #[test]
        fn an_untagged_search_through_the_group_is_sent_to_the_wildcard() {
            let (mut routes, lo) = v4();
            let Routed::Search(search, dest) =
                routes.route(&search_frame(3), &arrived(peer(), group(), lo))
            else {
                panic!("an untagged SEARCH through the group is delivered");
            };
            assert_eq!(dest, Some(Dest::anywhere(Ipv4Addr::UNSPECIFIED)));
            assert_eq!(search.origin, Origin::Forwarded);
        }

        /// Where the OS tells no destination nothing says the SEARCH was sent
        /// to this host, so it is answered where it arrived, not forwarded.
        #[test]
        fn a_search_with_no_destination_is_delivered_not_forwarded() {
            let (mut routes, _) = v4();
            let unknown = CollectedDatagram {
                n: 0,
                src: peer(),
                dest: None,
                ifindex: 0,
                drops: 0,
            };
            let Routed::Search(search, dest) = routes.route(&search_frame(4), &unknown) else {
                panic!("a SEARCH with no destination is delivered");
            };
            assert_eq!((dest, search.origin), (None, Origin::Direct));
        }

        #[test]
        fn a_beacon_sent_to_this_host_is_delivered_not_forwarded() {
            let (mut routes, lo) = v4();
            let to_host = arrived(peer(), IpAddr::V4(Ipv4Addr::LOCALHOST), lo);
            let Routed::Beacon(beacon, dest) = routes.route(&beacon_frame(), &to_host) else {
                panic!("a BEACON is delivered");
            };
            let ip = Ipv4Addr::LOCALHOST.into();
            assert_eq!(dest, Some(Dest { ip, ifindex: lo }));
            assert_eq!(beacon.from, peer());
        }

        /// pvxs forwards IPv4 only (`:383`); the v6 socket answers what it
        /// is sent.
        #[test]
        fn a_search_on_the_v6_socket_is_delivered_where_it_was_sent() {
            let mut routes = Routes {
                port: PORT,
                host: None,
            };
            let lo6 = IpAddr::V6(Ipv6Addr::LOCALHOST);
            let src = SocketAddr::new(lo6, 40000);
            let Routed::Search(search, dest) =
                routes.route(&search_frame(5), &arrived(src, lo6, 1))
            else {
                panic!("a v6 SEARCH is delivered");
            };
            assert_eq!(
                dest,
                Some(Dest {
                    ip: lo6,
                    ifindex: 1
                })
            );
            assert_eq!(search.origin, Origin::Direct);
        }

        /// The address the search was sent to and the interface it came in on
        /// answer it; a group answers from no address of its own, and a build
        /// that reports no interface leaves the sender's.
        #[test]
        fn a_search_on_the_v6_socket_is_answered_where_it_arrived() {
            let mut routes = Routes {
                port: PORT,
                host: None,
            };
            let host: IpAddr = "fe80::2".parse().unwrap();
            let all: IpAddr = "ff02::1".parse().unwrap();
            let any = IpAddr::V6(Ipv6Addr::UNSPECIFIED);
            let src: SocketAddr = "[fe80::1%7]:40000".parse().unwrap();
            for (dest, ifindex, from) in [
                (Some(host), 7, (host, 7)),
                (Some(all), 7, (any, 7)),
                (None, 0, (any, 7)),
            ] {
                let datagram = CollectedDatagram {
                    dest,
                    ..arrived(src, any, ifindex)
                };
                let Routed::Search(search, sent_to) = routes.route(&search_frame(5), &datagram)
                else {
                    panic!("a v6 SEARCH is delivered");
                };
                assert_eq!(sent_to, dest.map(|ip| Dest { ip, ifindex: 7 }));
                let ReplyFrom { ip, ifindex } = search.reply_from;
                assert_eq!((ip, ifindex), from, "sent to {dest:?}");
            }
        }

        #[test]
        fn forged_and_v4_mapped_sources_are_dropped() {
            let (mut routes, lo) = v4();
            let forged = SocketAddr::new(group(), 40000);
            let to_host = IpAddr::V4(Ipv4Addr::LOCALHOST);
            assert!(matches!(
                routes.route(&search_frame(1), &arrived(forged, to_host, lo)),
                Routed::Drop
            ));
            let mapped = SocketAddr::new(IpAddr::V6(Ipv4Addr::LOCALHOST.to_ipv6_mapped()), 40000);
            let mut v6 = Routes {
                port: PORT,
                host: None,
            };
            assert!(matches!(
                v6.route(
                    &search_frame(1),
                    &arrived(mapped, IpAddr::V6(Ipv6Addr::LOCALHOST), 1)
                ),
                Routed::Drop
            ));
        }
    }

    /// Searches and replies on interfaces of the tests' own.
    #[cfg(target_os = "linux")]
    mod on_the_wire {
        use super::*;
        use crate::server_native::search::Claims;
        use crate::server_native::search_engine::{
            SearchReplier, ServerInterfaces, Transports, answer_search,
        };
        use crate::server_native::source::DynSource;
        use crate::test_netns::{self, CLIENT, SERVER, on};
        use std::net::UdpSocket;
        use std::time::Duration;

        /// Search `to` from `client`, answering what `listener` is sent as a
        /// server does, until `client` has the answer to this one; from where.
        /// A link just set up may drop the first ones sent.
        fn answer_to(
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
            seq: u32,
        ) -> SocketAddr {
            let replier = SearchReplier {
                claims: Arc::new(Claims::new(
                    Arc::new(crate::server_native::SharedSource::new()) as DynSource,
                )),
                reactor: crate::test_reactor(),
                transports: Transports::Tcp(5075),
                guid: [0; 12],
            };
            let port = client.local_addr().expect("the client's address").port();
            let codec = PvaCodec { big_endian: false };
            let search =
                PvaCodec::search_frame_unicast_copy(&codec.build_discover_search(seq, port));
            let mut buf = [0u8; 1024];
            let until = deadline();
            loop {
                assert!(Instant::now() < until, "no answer from {to}");
                client
                    .set_read_timeout(Some(Duration::from_millis(10)))
                    .expect("a read timeout");
                client.send_to(&search, to).expect("send a SEARCH");
                while let Some(search) = listener.try_recv() {
                    answer_search(listener, &search, &[], Some(&replier));
                }
                while let Ok((n, from)) = client.recv_from(&mut buf) {
                    assert_eq!(buf[3], Command::SearchResponse.code());
                    if buf[..n][PvaHeader::SIZE + 12..][..4] == seq.to_le_bytes() {
                        return from;
                    }
                }
            }
        }

        fn v6_listener() -> SearchListener {
            UdpManager::instance(false)
                .on_search(Family::V6, 0, Dests::Any, &[])
                .expect("a collector binds")
        }

        /// Two clients of one address and port, each on its own link to a
        /// server of one address: only the interface tells one's search from
        /// the other's. The client whose link still stands is answered after
        /// the other's link went down.
        #[epics_macros_rs::epics_test]
        async fn a_link_local_search_is_answered_on_the_interface_it_came_in_on() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            let mut listener = v6_listener();
            let first = UdpSocket::bind(on(CLIENT, "c0", 0)).expect("a client on c0");
            let port = first.local_addr().expect("its address").port();
            let second = UdpSocket::bind(on(CLIENT, "c1", port)).expect("a client on c1");
            let mut answered = |client, link, seq| {
                let to = on(SERVER, link, listener.port()).into();
                assert_eq!(answer_to(&mut listener, client, to, seq), to);
            };
            answered(&first, "c0", 1);
            answered(&second, "c1", 2);
            test_netns::ip("link set s0 down\n");
            answered(&second, "c1", 3);
        }

        /// Two servers of one port, each on its own link: only the interface
        /// tells the address and the group of one from the other's.
        #[epics_macros_rs::epics_test]
        async fn a_search_reaches_the_server_of_the_interface_it_came_in_on() {
            const GROUP: &str = "ff02::4242";
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            let manager = UdpManager::instance(false);
            let server = |link, port| {
                let addr = on(SERVER, link, 0);
                let interfaces = ServerInterfaces {
                    addrs: vec![addr.into()],
                    groups_v6: vec![(GROUP.parse().expect("a group"), addr.scope_id())],
                    ..ServerInterfaces::default()
                };
                let listeners = interfaces.listen(&manager, port);
                listeners.expect("a server's listeners").v6.expect("on v6")
            };
            let mut first = server("s0", 0);
            let port = first.port();
            let mut second = server("s1", port);
            let client = |link| UdpSocket::bind(on(CLIENT, link, 0)).expect("a client");
            let clients = [("c0", client("c0")), ("c1", client("c1"))];
            let (mut got_first, mut got_second) = (Vec::new(), Vec::new());
            let until = deadline();
            let all = |got: &[u32], own: [u32; 2]| own.iter().all(|id| got.contains(id));
            while !(all(&got_first, [1, 3]) && all(&got_second, [2, 4])) {
                assert!(
                    Instant::now() < until,
                    "s0's server took {got_first:?}, s1's {got_second:?}"
                );
                for (to, ids) in [(SERVER, [1, 2]), (GROUP, [3, 4])] {
                    for ((link, client), id) in clients.iter().zip(ids) {
                        client
                            .send_to(&search_frame(id), on(to, link, port))
                            .expect("send a SEARCH");
                    }
                }
                std::thread::yield_now();
                drain(&mut first, &mut got_first);
                drain(&mut second, &mut got_second);
            }
            for (got, own) in [(&mut got_first, [1, 3]), (&mut got_second, [2, 4])] {
                got.sort_unstable();
                got.dedup();
                assert_eq!(*got, own);
            }
        }

        /// Where no destination is read each link's address has a socket of
        /// its own, bound to that link.
        #[test]
        fn an_address_binds_on_its_interface_where_no_destination_is_read() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            let blind = blind();
            let server = |link, port| {
                let interfaces = ServerInterfaces {
                    addrs: vec![on(SERVER, link, 0).into()],
                    ..ServerInterfaces::default()
                };
                let listeners = interfaces.listen(&blind, port);
                listeners.expect("a server's listeners").v6.expect("on v6")
            };
            let mut first = server("s0", 0);
            let port = first.port();
            let mut second = server("s1", port);
            let same = server("s0", port);
            let collector = |l: &SearchListener| Arc::clone(&l.listener.collector);
            assert!(Arc::ptr_eq(&collector(&first), &collector(&same)));
            let client = |link| UdpSocket::bind(on(CLIENT, link, 0)).expect("a client");
            let clients = [("c0", client("c0")), ("c1", client("c1"))];
            let (mut got_first, mut got_second) = (Vec::new(), Vec::new());
            let until = deadline();
            while got_first.is_empty() || got_second.is_empty() {
                assert!(
                    Instant::now() < until,
                    "s0's server took {got_first:?}, s1's {got_second:?}"
                );
                for (id, (link, client)) in (1..).zip(&clients) {
                    client
                        .send_to(&search_frame(id), on(SERVER, link, port))
                        .expect("send a SEARCH");
                }
                std::thread::yield_now();
                drain(&mut first, &mut got_first);
                drain(&mut second, &mut got_second);
            }
            assert!(got_first.iter().all(|&id| id == 1), "{got_first:?}");
            assert!(got_second.iter().all(|&id| id == 2), "{got_second:?}");
        }

        /// The client connects to the address an answer came from, so that is
        /// the one it asked, not the one the routing table would choose.
        #[epics_macros_rs::epics_test]
        async fn a_v6_search_is_answered_from_the_address_it_was_sent_to() {
            if !test_netns::enter() {
                return;
            }
            test_netns::ip(
                "addr add fd00::2/64 dev lo nodad\n\
                 addr add fd00::3/64 dev lo nodad\n",
            );
            let mut listener = v6_listener();
            let client = UdpSocket::bind("[::1]:0").expect("a client");
            for (seq, to) in ["fd00::2", "fd00::3", "::1"].iter().enumerate() {
                let to = SocketAddr::new(to.parse().expect("an address"), listener.port());
                assert_eq!(answer_to(&mut listener, &client, to, seq as u32), to);
            }
        }
    }

    /// The searches a listener has queued, by id.
    fn drain(listener: &mut SearchListener, into: &mut Vec<u32>) {
        while let Some(search) = listener.try_recv() {
            into.push(search_id(&search.frame));
        }
    }

    fn send_from_each(senders: &[std::net::UdpSocket], port: u16, ids: impl Fn(usize) -> u32) {
        for (i, sender) in senders.iter().enumerate() {
            sender
                .send_to(&search_frame(ids(i)), (Ipv4Addr::LOCALHOST, port))
                .expect("send a SEARCH");
        }
    }

    fn senders(n: usize) -> Vec<std::net::UdpSocket> {
        (0..n)
            .map(|_| std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a sender"))
            .collect()
    }

    #[test]
    fn listeners_on_one_port_share_one_collector_that_closes_with_the_last() {
        let manager = UdpManager::instance(false);
        let a = manager
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let b = manager
            .on_search(Family::V4, a.port(), Dests::Any, &[])
            .expect("the same collector");
        assert!(Arc::ptr_eq(&a.listener.collector, &b.listener.collector));
        let port = a.port();
        let open = || {
            manager
                .0
                .open
                .lock()
                .get(&SocketAddr::new(Family::V4.any(), port))
                .is_some_and(|c| c.strong_count() > 0)
        };
        drop(a);
        assert!(open());
        let start = Instant::now();
        drop(b);
        assert!(
            start.elapsed() < epics_base_rs::net::COLLECTOR_WAKE,
            "closing waited out the receive's wake tick"
        );
        assert!(!open(), "the last listener closes it");
    }

    /// The forward through the group is what reaches a second socket on the
    /// port, as a second process's would be: every SEARCH sent to this host
    /// reaches both, whichever of them the kernel handed it to.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn every_collector_on_a_port_receives_a_search_sent_to_this_host() {
        let mut first = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let port = first.port();
        let mut second = UdpManager::instance(false)
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("a second collector co-binds");
        let senders = senders(16);
        let all: Vec<u32> = (0..16).collect();
        let (mut got_first, mut got_second) = (Vec::new(), Vec::new());
        let until = deadline();
        loop {
            send_from_each(&senders, port, |i| i as u32);
            std::thread::sleep(std::time::Duration::from_millis(20));
            drain(&mut first, &mut got_first);
            drain(&mut second, &mut got_second);
            got_first.sort_unstable();
            got_first.dedup();
            got_second.sort_unstable();
            got_second.dedup();
            if got_first == all && got_second == all {
                break;
            }
            assert!(
                Instant::now() < until,
                "first took {got_first:?}, second {got_second:?} of {all:?}"
            );
        }
    }

    /// The SEARCHes `listener`'s queue dropped.
    fn dropped(listener: &SearchListener) -> u32 {
        let listeners = listener.listener.collector.listeners.lock();
        let entry = listeners
            .iter()
            .find(|e| e.id == listener.listener.id)
            .expect("the listener's entry");
        match &entry.deliver {
            Deliver::Search(queue) => queue.dropped,
            Deliver::Beacon(_) => unreachable!("a search listener"),
        }
    }

    /// A burst to a listener that is not reading is held whole while it fits
    /// what the socket's receive buffer holds.
    #[test]
    fn a_search_burst_is_held_as_the_socket_buffer_holds_it() {
        const BURST: usize = 128;
        let idle = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let senders = senders(1);
        for id in 0..BURST {
            send_from_each(&senders, idle.port(), |_| id as u32);
        }
        let until = deadline();
        while idle.queued() < BURST {
            assert!(
                Instant::now() < until,
                "{} of {BURST} queued, {} dropped",
                idle.queued(),
                dropped(&idle)
            );
            std::thread::yield_now();
        }
        assert_eq!(dropped(&idle), 0);
    }

    /// A search listener that stops reading holds the SEARCH bytes its
    /// socket's receive buffer does, drops and counts the rest, and holds no
    /// other listener on its port up.
    #[test]
    fn a_full_search_queue_drops_without_holding_the_collector() {
        let manager = UdpManager::instance(false);
        let idle = manager
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let port = idle.port();
        let mut reading = manager
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("the same collector");
        let name = "F".repeat(8000);
        let len = DATAGRAM_OVERHEAD + search_frame_named(0, &name).len();
        let fits = idle
            .listener
            .collector
            .socket
            .recv_buffer_size()
            .expect("SO_RCVBUF")
            / len;
        let total = fits + 16;
        let senders = senders(1);
        let mut got = Vec::new();
        let until = deadline();
        for id in 0..total {
            senders[0]
                .send_to(
                    &search_frame_named(id as u32, &name),
                    (Ipv4Addr::LOCALHOST, port),
                )
                .expect("send a SEARCH");
            while got.len() <= id {
                drain(&mut reading, &mut got);
                assert!(
                    Instant::now() < until,
                    "only {} of {} arrived past the full queue",
                    got.len(),
                    id + 1
                );
            }
        }
        assert_eq!(got, (0..total as u32).collect::<Vec<_>>());
        assert_eq!(idle.queued(), fits);
        assert_eq!(dropped(&idle), 16);
    }

    /// A stopped listener is sent nothing more, and its reader gets `None`
    /// once it has what was queued, with the listener still held.
    #[test]
    fn a_stopped_listener_ends_its_reader_after_what_was_queued() {
        let mut listener = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let port = listener.port();
        let senders = senders(1);
        send_from_each(&senders, port, |_| 1);
        let first = listener.blocking_recv().expect("the queued SEARCH");
        send_from_each(&senders, port, |_| 2);
        let until = deadline();
        while listener.rx.is_empty() {
            assert!(Instant::now() < until, "the second SEARCH never arrived");
            std::thread::yield_now();
        }
        drop(listener.stop());
        send_from_each(&senders, port, |_| 3);
        let mut got = vec![search_id(&first.frame)];
        while let Some(search) = listener.blocking_recv() {
            got.push(search_id(&search.frame));
        }
        assert_eq!(got, [1, 2]);
    }

    /// A reply leaves with the address it is pinned to, an unpinned one with
    /// whatever the route gives; `127.0.0.2` is not what the route to
    /// `127.0.0.1` picks.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_pinned_reply_carries_the_pinned_source_address() {
        let listener = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a client");
        client
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("a read timeout");
        let to = client.local_addr().expect("the client's address");
        let mut buf = [0u8; 8];
        let pinned = Ipv4Addr::new(127, 0, 0, 2);
        listener
            .reply(b"pinned", to, pinned.into())
            .expect("a pinned send");
        let (n, from) = client.recv_from(&mut buf).expect("the pinned reply");
        assert_eq!((&buf[..n], from.ip()), (&b"pinned"[..], IpAddr::V4(pinned)));
        listener
            .reply(b"routed", to, Ipv4Addr::UNSPECIFIED.into())
            .expect("an unpinned send");
        let (n, from) = client.recv_from(&mut buf).expect("the routed reply");
        assert_eq!(
            (&buf[..n], from.ip()),
            (&b"routed"[..], IpAddr::V4(Ipv4Addr::LOCALHOST))
        );
        assert_eq!(from.port(), listener.port(), "from the collector's socket");
    }

    /// `192.0.2.1` is documentation space, so no address of this host.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_reply_whose_source_left_the_host_goes_out_unpinned() {
        let listener = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a client");
        client
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("a read timeout");
        let to = client.local_addr().expect("the client's address");
        let stale = || {
            listener
                .listener
                .collector
                .ifaces_stale
                .load(Ordering::Acquire)
        };
        listener
            .reply(b"held", to, Ipv4Addr::new(127, 0, 0, 2).into())
            .expect("a pinned send");
        assert!(!stale(), "a source of this host");
        // The second is refused with EINVAL by every kernel, as any address
        // that is not the host's is by one before Linux 5.4.
        for (gone, errno) in [
            (Ipv4Addr::new(192, 0, 2, 1), libc::ENETUNREACH),
            (Ipv4Addr::new(224, 0, 0, 1), libc::EINVAL),
        ] {
            let socket = &listener.listener.collector.socket;
            let refused = crate::server_native::search_engine::send_from(
                socket.socket(),
                b"pin",
                to,
                gone.into(),
            );
            assert_eq!(refused.unwrap_err().raw_os_error(), Some(errno));
            let was = &listener.listener.collector.ifaces_stale;
            was.store(false, Ordering::Release);
            listener
                .reply(b"gone", to, gone.into())
                .expect("sent as the routing table chooses");
            assert!(stale(), "the interfaces are read again");
        }
        let mut buf = [0u8; 8];
        let mut got = Vec::new();
        for _ in 0..3 {
            let (n, from) = client.recv_from(&mut buf).expect("a reply");
            got.push((buf[..n].to_vec(), from.ip()));
        }
        assert_eq!(
            got,
            [
                (b"held".to_vec(), IpAddr::V4(Ipv4Addr::new(127, 0, 0, 2))),
                (b"gone".to_vec(), IpAddr::V4(Ipv4Addr::LOCALHOST)),
                (b"gone".to_vec(), IpAddr::V4(Ipv4Addr::LOCALHOST)),
            ]
        );
    }

    /// A collector takes only the groups it joined, from its bind on, so
    /// another process's membership does not hand it a group it never asked
    /// for.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_collector_takes_only_the_groups_it_joined() {
        let listener = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let socket = socket2::SockRef::from(listener.listener.collector.socket.socket());
        assert!(!socket.multicast_all_v4().expect("IP_MULTICAST_ALL"));
    }

    /// A beacon listener that does not read drops what does not fit, and
    /// holds no other listener up.
    #[test]
    fn a_full_beacon_queue_drops_without_holding_the_collector() {
        let manager = UdpManager::instance(false);
        let (idle_tx, idle_rx) = mpsc::channel(4);
        let idle = manager
            .on_beacon(Family::V4, 0, Dests::Any, &[], idle_tx)
            .expect("a collector binds");
        let port = idle.port();
        let (tx, mut rx) = mpsc::channel(256);
        let _reading = manager
            .on_beacon(Family::V4, port, Dests::Any, &[], tx)
            .expect("the same collector");
        let sender = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a sender");
        let until = deadline();
        let mut got = 0;
        while got < 32 {
            sender
                .send_to(&beacon_frame(), (Ipv4Addr::LOCALHOST, port))
                .expect("send a BEACON");
            std::thread::sleep(std::time::Duration::from_millis(1));
            while rx.try_recv().is_ok() {
                got += 1;
            }
            assert!(Instant::now() < until, "the reading listener took {got}");
        }
        assert_eq!(idle_rx.len(), 4);
    }

    /// The WARN messages logged on this thread while `f` runs.
    pub(crate) fn warnings(f: impl FnOnce()) -> Vec<String> {
        use tracing_subscriber::layer::{Context, Layer, SubscriberExt};

        struct Message(String);
        impl tracing::field::Visit for Message {
            fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
                if field.name() == "message" {
                    self.0 = format!("{value:?}");
                }
            }
        }
        struct Warnings(Arc<Mutex<Vec<String>>>);
        impl<S: tracing::Subscriber> Layer<S> for Warnings {
            fn on_event(&self, event: &tracing::Event<'_>, _: Context<'_, S>) {
                if *event.metadata().level() == tracing::Level::WARN {
                    let mut message = Message(String::new());
                    event.record(&mut message);
                    self.0.lock().push(message.0);
                }
            }
        }

        let seen: Arc<Mutex<Vec<String>>> = Arc::default();
        let subscriber = tracing_subscriber::registry().with(Warnings(Arc::clone(&seen)));
        tracing::subscriber::with_default(subscriber, f);
        std::mem::take(&mut *seen.lock())
    }

    /// A join that failed is not recorded, so the next listener tries it
    /// again (`udp_collector.cpp:186-197`), and each attempt says which group
    /// and interface it was; one that went through is not tried twice.
    #[test]
    fn only_a_group_that_joined_is_recorded() {
        let joins = Group::V4 {
            group: Ipv4Addr::new(239, 255, 7, 7),
            iface: Ipv4Addr::LOCALHOST,
        };
        let fails = Group::V4 {
            group: Ipv4Addr::new(239, 255, 7, 8),
            iface: Ipv4Addr::new(192, 0, 2, 1),
        };
        let listener = UdpManager::instance(false)
            .on_beacon(
                Family::V4,
                0,
                Dests::Any,
                &[joins, fails],
                mpsc::channel(1).0,
            )
            .expect("a collector binds");
        for attempt in 1..=2 {
            let warned = warnings(|| listener.collector.join(&[joins, fails]));
            assert_eq!(warned.len(), 1, "attempt {attempt}: {warned:?}");
            assert!(
                warned[0].contains("239.255.7.8 on interface 192.0.2.1"),
                "attempt {attempt}: {warned:?}"
            );
        }
        assert_eq!(*listener.collector.joined.lock(), [joins]);
    }

    /// A collector whose thread cannot start is not registered, so the next
    /// opener starts it.
    #[cfg(all(feature = "client", target_os = "linux"))]
    #[test]
    fn a_collector_whose_thread_cannot_start_is_left_to_the_next_opener() {
        use crate::client_native::channel::thread_limit::NoThreads;
        if own_process::rerun_on_loopback() {
            return;
        }
        let manager = UdpManager::instance(false);
        let refused = {
            let _none = NoThreads::new();
            manager.on_search(Family::V4, 0, Dests::Any, &[])
        };
        assert!(refused.is_err(), "a collector opened with no thread");
        assert!(manager.0.open.lock().is_empty());
        assert!(
            manager.on_search(Family::V4, 0, Dests::Any, &[]).is_ok(),
            "the next opener starts it"
        );
    }

    /// A v6 collector takes no part in its port's v4: it binds beside a v4
    /// holder that shares nothing, and the v4 collector is still refused
    /// there. A dual-stack one would be refused beside the hold on Linux,
    /// and on Darwin and the BSDs would let the v4 bind through.
    #[test]
    fn a_v6_collector_leaves_a_held_v4_port_held() {
        let held = named_port::HeldPort::closed_udp();
        let manager = UdpManager::instance(false);
        let (tx, _beacons) = mpsc::channel(1);
        let _v6 = manager
            .on_beacon(Family::V6, held.port, Dests::Any, &[], tx)
            .expect("a v6 collector binds beside the v4 hold");
        let Err(refused) = manager.on_search(Family::V4, held.port, Dests::Any, &[]) else {
            panic!("a v4 collector bound the held port {}", held.port);
        };
        assert!(epics_base_rs::net::port_held(&refused), "{refused}");
    }
}
