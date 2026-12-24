//! Cross-platform async IPv4 UDP sockets, in two shapes.
//!
//! # A fixed port: one socket per NIC
//!
//! libca's server convention ([`AsyncUdpV4::bind`]): one socket per IPv4
//! interface, each bound to that interface's IP, so the socket a datagram
//! arrives on names the NIC. On receive all sockets are multiplexed.
//!
//! # An ephemeral port: one wildcard socket plus the NIC senders
//!
//! A client's SEARCH socket ([`AsyncUdpV4::bind_ephemeral_same_port`]). A
//! unicast goes from one socket on `0.0.0.0`, as libca binds it
//! (`udpiiu.cpp:244-252`): the routing table picks the egress NIC *and* the
//! source address for each datagram, so a destination no NIC's subnet
//! contains is reached with an address it can answer, and an interface that
//! appears or changes its address after the bind needs nothing here.
//!
//! The routing table sends `255.255.255.255` and multicast out one interface
//! only, so an IOC behind another NIC would never see the SEARCH. Those go
//! from one more socket per up, non-loopback NIC, each bound to that NIC's
//! IP, and that set follows the interfaces (`NicSenders`).
//!
//! # API
//!
//! * [`AsyncUdpV4::send_to`] — one unicast or subnet-broadcast send.
//! * [`AsyncUdpV4::send_via`] — explicit per-NIC send, by interface IP.
//! * [`AsyncUdpV4::fanout_to`] — send the same payload via every NIC.
//!   For `255.255.255.255` and `IPv4` multicast destinations.
//! * [`AsyncUdpV4::recv_with_meta`] — receive on whichever socket
//!   becomes ready first, with the destination and arrival interface in
//!   [`RecvMeta`].

// RTEMS-EXEC-MODEL-ALLOW(31): every test binds tokio::net UDP sockets, and this
// module is itself `#[cfg(tokio_backend)]`, so none of them builds for the exec
// backend. Each keeps its own attribute, so the next one has to be counted.
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4};
use std::sync::Arc;
use std::time::{Duration, Instant};

use socket2::{Domain, Protocol, Socket, Type};
use tokio::net::UdpSocket;
use tokio::sync::watch;

use super::fanout::PortOrigin;
pub use super::fanout::PortUse;
use super::iface_map::{IfaceInfo, IfaceMap};

/// How old the interface list behind a fanout may be, pvxs `IfMapDaemon`'s
/// period (`evhelper.cpp:715-758`).
const IFACE_RECHECK: Duration = Duration::from_secs(15);

/// Metadata returned by [`AsyncUdpV4::recv_with_meta`].
#[derive(Debug, Clone, Copy)]
pub struct RecvMeta {
    /// Number of bytes written into the caller's buffer.
    pub n: usize,
    /// Source address as seen on the wire.
    pub src: SocketAddr,
    /// Destination IP. On a socket bound to an address it is that address,
    /// the only one it takes datagrams for: the NIC's own, or for an
    /// [`NicSocket::rx_only_bcast`] socket its broadcast. On the wildcard
    /// socket it is what the OS attached to the datagram, `None` if nothing.
    pub dst_ip: Option<Ipv4Addr>,
    /// Receiving interface index (kernel ifindex). `None` only if the
    /// platform did not surface an index for this interface.
    pub ifindex: Option<u32>,
    /// [`NicSocket::iface_ip`] of the receiving socket: the NIC's address,
    /// or `0.0.0.0` for the wildcard socket.
    pub iface_ip: Ipv4Addr,
}

/// One bound socket plus its NIC metadata.
#[derive(Clone)]
pub struct NicSocket {
    pub sock: Arc<UdpSocket>,
    /// NIC's unicast IPv4 address (used for routing replies and
    /// per-NIC sends). For an [`Self::rx_only_bcast`] socket this is
    /// still the underlying NIC's unicast IP, NOT the broadcast it's
    /// bound to. `0.0.0.0` for the wildcard socket, which is no one NIC's.
    pub iface_ip: Ipv4Addr,
    /// Kernel interface index (0 = unknown, treat as sentinel).
    pub ifindex: u32,
    /// IPv4 netmask for routing decisions.
    pub netmask: Ipv4Addr,
    /// Subnet broadcast address (e.g. `10.0.0.255`), if reported.
    pub broadcast: Option<Ipv4Addr>,
    /// Whether this is a loopback NIC, whatever its address.
    pub is_loopback: bool,
    /// True for an auxiliary socket bound to the NIC's broadcast
    /// address solely to receive subnet broadcasts (BSD/macOS oddity:
    /// a socket bound to the NIC's unicast IP does NOT receive
    /// packets sent to the subnet broadcast address — see EPICS-base
    /// `rsrv/caservertask.c:671-709`). Send paths skip these sockets.
    pub rx_only_bcast: bool,
}

impl NicSocket {
    fn is_wildcard(&self) -> bool {
        self.iface_ip.is_unspecified()
    }

    /// The destination of every datagram a socket bound to an address
    /// receives.
    fn dest(&self) -> Option<Ipv4Addr> {
        if self.rx_only_bcast {
            self.broadcast
        } else {
            Some(self.iface_ip)
        }
    }

    /// One read of the socket itself, or `WouldBlock`: the datagram and its
    /// `SO_RXQ_OVFL` count, 0 off Linux. The reactor's readiness is neither
    /// read nor cleared.
    fn recv_now(&self, buf: &mut [u8]) -> io::Result<(RecvMeta, u32)> {
        let (n, src, dst_ip, ifindex, drops) = if self.is_wildcard() {
            let dg = super::udp_rx::recv(&*self.sock, buf)?;
            let dest = dg.v4_pktinfo().map(|(dest, _)| dest);
            (dg.len, dg.src, dest, dg.ifindex, dg.drops)
        } else {
            let (n, src, drops) = recv_now_with_drop_count(&self.sock, buf)?;
            (n, src, self.dest(), self.ifindex, drops)
        };
        let meta = RecvMeta {
            n,
            src,
            dst_ip,
            ifindex: (ifindex != 0).then_some(ifindex),
            iface_ip: self.iface_ip,
        };
        Ok((meta, drops))
    }

    /// [`Self::recv_now`] through the reactor: `WouldBlock` clears the
    /// socket's readiness.
    fn try_recv(&self, buf: &mut [u8]) -> io::Result<(RecvMeta, u32)> {
        self.sock
            .try_io(tokio::io::Interest::READABLE, || self.recv_now(buf))
    }

    fn poll_recv(
        &self,
        cx: &mut std::task::Context<'_>,
        buf: &mut [u8],
    ) -> std::task::Poll<io::Result<(RecvMeta, u32)>> {
        loop {
            std::task::ready!(self.sock.poll_recv_ready(cx))?;
            match self.try_recv(buf) {
                // Readiness was stale and is now cleared; the next
                // `poll_recv_ready` registers the waker.
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
                got => return std::task::Poll::Ready(got),
            }
        }
    }
}

impl std::fmt::Debug for NicSocket {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NicSocket")
            .field("iface_ip", &self.iface_ip)
            .field("ifindex", &self.ifindex)
            .field("netmask", &self.netmask)
            .field("broadcast", &self.broadcast)
            .field("is_loopback", &self.is_loopback)
            .field("rx_only_bcast", &self.rx_only_bcast)
            .field(
                "local_addr",
                &self
                    .sock
                    .local_addr()
                    .ok()
                    .unwrap_or_else(|| SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0))),
            )
            .finish()
    }
}

/// The options a caller set on a bundle, for the sockets it has and the ones
/// [`NicSenders`] binds later.
#[derive(Clone, Copy, Default)]
struct SocketOpts {
    rcvbuf: Option<usize>,
    mcast_ttl: Option<u32>,
    rxq_ovfl: bool,
}

impl SocketOpts {
    fn merge(&mut self, new: SocketOpts) {
        self.rcvbuf = new.rcvbuf.or(self.rcvbuf);
        self.mcast_ttl = new.mcast_ttl.or(self.mcast_ttl);
        self.rxq_ovfl |= new.rxq_ovfl;
    }

    fn apply(&self, nic: &NicSocket) -> io::Result<()> {
        let rcvbuf = self.rcvbuf.map_or(Ok(()), |size| {
            socket_ref(&nic.sock).set_recv_buffer_size(size)
        });
        let ttl = self
            .mcast_ttl
            .map_or(Ok(()), |ttl| nic.sock.set_multicast_ttl_v4(ttl));
        let ovfl = if self.rxq_ovfl {
            enable_so_rxq_ovfl_for_socket(&nic.sock)
        } else {
            Ok(())
        };
        let applied = rcvbuf.and(ttl).and(ovfl);
        if let Err(e) = &applied {
            tracing::debug!(
                target: "epics_base_rs::net",
                iface_ip = %nic.iface_ip,
                error = %e,
                "UDP socket option failed"
            );
        }
        applied
    }
}

/// The sockets an ephemeral bundle fans out from: one per up, non-loopback
/// NIC, bound to that NIC's address on a port of its own. Every send takes
/// the set from [`Self::current`], which re-reads the interfaces first when
/// the last look is [`IFACE_RECHECK`] old.
struct NicSenders {
    port_use: PortUse,
    broadcast: bool,
    map: IfaceMap,
    state: parking_lot::Mutex<SendersState>,
    /// Written under `state`; a receiver waiting on the old set is woken.
    set: watch::Sender<Arc<Vec<NicSocket>>>,
}

struct SendersState {
    read_at: Instant,
    opts: SocketOpts,
}

impl NicSenders {
    fn new(map: &IfaceMap, port_use: PortUse, broadcast: bool) -> Self {
        let me = Self {
            port_use,
            broadcast,
            map: map.clone(),
            state: parking_lot::Mutex::new(SendersState {
                read_at: Instant::now(),
                opts: SocketOpts::default(),
            }),
            set: watch::Sender::new(Arc::new(Vec::new())),
        };
        me.follow_map(SocketOpts::default());
        me
    }

    fn current(&self) -> Arc<Vec<NicSocket>> {
        let mut state = self.state.lock();
        if state.read_at.elapsed() >= IFACE_RECHECK {
            state.read_at = Instant::now();
            if let Err(e) = self.map.refresh() {
                tracing::debug!(
                    target: "epics_base_rs::net",
                    error = %e,
                    "interface list not read, keeping the previous one"
                );
            }
            self.follow_map(state.opts);
        }
        self.bound()
    }

    /// The set as it stands, for the receive side: no interface read, so a
    /// receiver polled for every datagram costs none.
    fn bound(&self) -> Arc<Vec<NicSocket>> {
        self.set.borrow().clone()
    }

    /// Bind what the map has gained and drop what it has lost. A NIC that
    /// does not bind is left out until the next look.
    fn follow_map(&self, opts: SocketOpts) {
        let old = self.bound();
        let new: Vec<NicSocket> = self
            .map
            .up_non_loopback()
            .iter()
            .filter_map(|info| {
                let kept = old
                    .iter()
                    .find(|n| n.iface_ip == info.ip && n.ifindex == info.index);
                kept.cloned().or_else(|| self.bind_nic(info, opts))
            })
            .collect();
        let same = |(a, b): (&NicSocket, &NicSocket)| Arc::ptr_eq(&a.sock, &b.sock);
        if new.len() != old.len() || !new.iter().zip(old.iter()).all(same) {
            self.set.send_replace(Arc::new(new));
        }
    }

    fn bind_nic(&self, info: &IfaceInfo, opts: SocketOpts) -> Option<NicSocket> {
        let origin = PortOrigin::Chosen;
        match bind_one_at(
            info,
            info.ip,
            0,
            self.port_use,
            origin,
            self.broadcast,
            false,
        ) {
            Ok(nic) => {
                let _ = opts.apply(&nic);
                Some(nic)
            }
            Err(e) => {
                tracing::debug!(
                    target: "epics_base_rs::net",
                    iface = %info.ip,
                    error = %e,
                    "no fanout socket on this NIC"
                );
                None
            }
        }
    }
}

/// UDP socket bundle. See module docs.
pub struct AsyncUdpV4 {
    /// Bound for the life of the bundle: one per NIC of a fixed-port bundle,
    /// exactly the wildcard of an ephemeral one.
    sockets: Arc<Vec<NicSocket>>,
    /// `Some` for the wildcard shape, which fans out from these.
    senders: Option<NicSenders>,
    /// Admits one multi-socket receive at a time: `poll_recv_ready` keeps a
    /// single waker per socket, so a second concurrent receiver would
    /// take the first one's wakeup.
    rx_gate: tokio::sync::Mutex<()>,
}

impl AsyncUdpV4 {
    fn from_sockets(sockets: Vec<NicSocket>) -> Self {
        Self {
            sockets: Arc::new(sockets),
            senders: None,
            rx_gate: tokio::sync::Mutex::new(()),
        }
    }

    /// Bind one socket per IPv4 interface (incl. loopback) on `port`.
    /// Use `port = 0` for an ephemeral port — each NIC picks its own.
    ///
    /// `broadcast=true` enables `SO_BROADCAST` (required for any
    /// `255.255.255.255` or per-subnet broadcast send).
    ///
    /// Any failed bind, a NIC's unicast or its broadcast-RX socket, fails
    /// the whole call, as pvxs's one wildcard bind throws
    /// (`udp_collector.cpp:151`).
    pub fn bind(port: u16, port_use: PortUse, broadcast: bool) -> io::Result<Self> {
        Self::bind_with_map(&IfaceMap::new()?, port, port_use, broadcast)
    }

    /// Like [`Self::bind`] but binds **only** the interfaces whose
    /// unicast IPv4 address appears in `interfaces`, in list order —
    /// the all-NIC default is *replaced* by exactly the configured set.
    ///
    /// This is how `EPICS_PVA*_INTF_ADDR_LIST` constrains a responder /
    /// search socket to specific interfaces (pvxs `server.cpp:407-439`,
    /// `config.cpp:624-648`): the server binds only the addresses the
    /// operator listed, not every discovered NIC. A listed address that
    /// is not a currently-enumerated local NIC is bound directly as a
    /// unicast-only interface (no broadcast-RX socket), so a
    /// loopback-only list (`127.0.0.1`) binds exactly one loopback
    /// socket and produces no non-loopback exposure. Pass an empty slice
    /// only via the all-NIC entry points ([`Self::bind`]); here an empty
    /// `interfaces` would bind nothing and error.
    pub fn bind_on_interfaces(
        interfaces: &[Ipv4Addr],
        port: u16,
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        Self::bind_with_map_filtered(
            &IfaceMap::new()?,
            port,
            port_use,
            broadcast,
            Some(interfaces),
        )
    }

    /// Like [`Self::bind`] but reuses an existing [`IfaceMap`] —
    /// useful when callers maintain a long-lived shared map.
    pub fn bind_with_map(
        map: &IfaceMap,
        port: u16,
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        Self::bind_with_map_filtered(map, port, port_use, broadcast, None)
    }

    fn bind_with_map_filtered(
        map: &IfaceMap,
        port: u16,
        port_use: PortUse,
        broadcast: bool,
        only: Option<&[Ipv4Addr]>,
    ) -> io::Result<Self> {
        let ifaces = select_ifaces(map, only);
        let mut sockets = Vec::with_capacity(ifaces.len() * 2);
        for info in &ifaces {
            sockets.push(bind_one_at(
                info,
                info.ip,
                port,
                port_use,
                PortOrigin::Configured,
                broadcast,
                false,
            )?);
            bind_bcast_rx(
                &mut sockets,
                info,
                port,
                port_use,
                PortOrigin::Configured,
                broadcast,
            )?;
        }
        if sockets.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::AddrNotAvailable,
                "AsyncUdpV4: failed to bind any interface",
            ));
        }
        Ok(Self::from_sockets(sockets))
    }

    /// One wildcard socket on an ephemeral port, whose number
    /// [`Self::local_addrs`] gives first, plus the per-NIC sockets
    /// [`Self::fanout_to`] sends from; see the module docs.
    ///
    /// Every NIC is reachable at the wildcard's port, so this is the right
    /// choice for a protocol that names its reply port inside the packet (PVA
    /// SEARCH). A protocol answered at the datagram's source (CA SEARCH) is
    /// received on whichever socket sent it.
    pub fn bind_ephemeral_same_port(port_use: PortUse, broadcast: bool) -> io::Result<Self> {
        Self::bind_ephemeral_same_port_with_map(&IfaceMap::new()?, port_use, broadcast)
    }

    /// Like [`Self::bind_ephemeral_same_port`] but reuses a caller-
    /// provided [`IfaceMap`], which it refreshes.
    pub fn bind_ephemeral_same_port_with_map(
        map: &IfaceMap,
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        let any = IfaceInfo {
            index: 0,
            name: String::new(),
            ip: Ipv4Addr::UNSPECIFIED,
            netmask: Ipv4Addr::UNSPECIFIED,
            broadcast: None,
            up_non_loopback: true,
        };
        let origin = PortOrigin::Chosen;
        let wildcard = bind_one_at(&any, any.ip, 0, port_use, origin, broadcast, false)?;
        if let Err(e) = super::udp_rx::enable(&*wildcard.sock, false) {
            tracing::debug!(
                target: "epics_base_rs::net",
                error = %e,
                "SEARCH replies will not name their arrival interface"
            );
        }
        Ok(Self {
            senders: Some(NicSenders::new(map, port_use, broadcast)),
            ..Self::from_sockets(vec![wildcard])
        })
    }

    /// Like [`Self::bind`] but every socket is on the *same* ephemeral port,
    /// and only the interfaces whose unicast IPv4 address appears in
    /// `interfaces` are bound, so a loopback-only list binds a single
    /// loopback socket and nothing on the wildcard. The first up-non-loopback
    /// NIC picks the port (kernel-assigned via `port=0`); the rest bind that
    /// number (allowed without reuse options because each socket binds a
    /// different IP). A NIC that fails the chosen port makes the whole bundle
    /// retry on a fresh one.
    ///
    /// The set is fixed: it does not follow the interfaces.
    pub fn bind_ephemeral_same_port_on_interfaces(
        interfaces: &[Ipv4Addr],
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        let map = IfaceMap::new()?;
        Self::bind_same_port(select_ifaces(&map, Some(interfaces)), port_use, broadcast)
    }

    /// How many distinct ephemeral ports the bundle will try before it accepts
    /// a degraded one. Each attempt is one `bind(0)` plus one bind per
    /// remaining NIC, so the cost of the whole ladder is microseconds; the cost
    /// of accepting the first partial bundle was a channel that never connects.
    const BUNDLE_ATTEMPTS: usize = 8;

    fn bind_same_port(
        ifaces: Vec<IfaceInfo>,
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        let mut up_first: Vec<IfaceInfo> = Vec::with_capacity(ifaces.len());
        // Order matters: pick the port from a non-loopback NIC if one
        // exists, so the kernel assigns from a more meaningful pool
        // (and the loopback bind that reuses it is harmless either
        // way). Loopback and any remaining NICs follow.
        for i in &ifaces {
            if i.up_non_loopback {
                up_first.push(i.clone());
            }
        }
        for i in &ifaces {
            if !i.up_non_loopback {
                up_first.push(i.clone());
            }
        }
        let total_nics = up_first.len();
        let expected_non_loopback = up_first.iter().filter(|i| i.up_non_loopback).count();
        if up_first.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::AddrNotAvailable,
                "no IPv4 NICs",
            ));
        }

        // One port on every NIC is the whole contract of this bundle, and a
        // partial bundle used to be accepted on the first collision: the
        // kernel picks the port from NIC 1 alone, so nothing about it says the
        // number is free on NIC 2, and under a workspace test run — dozens of
        // processes each taking an ephemeral port — a collision is ordinary.
        // The caller then searches on a NIC short of the one the server
        // answers on and the channel never connects, expiring against whatever
        // timeout the surrounding operation happens to own. Retry the *whole*
        // bundle with a fresh port instead, keeping each failed attempt's
        // first socket parked so the kernel cannot hand back the number that
        // just collided.
        // Every attempt is kept until the end: an attempt still holding its
        // colliding port is what stops the next `bind(0)` handing the same
        // number straight back.
        let origin = PortOrigin::Chosen;
        let mut attempts: Vec<(Vec<NicSocket>, usize)> = Vec::new();
        let mut last_drop: Option<(Ipv4Addr, io::Error)> = None;

        for _ in 0..Self::BUNDLE_ATTEMPTS {
            let mut iter = up_first.iter();
            let first_info = iter.next().expect("checked non-empty");
            let first = bind_one_at(
                first_info,
                first_info.ip,
                0,
                port_use,
                origin,
                broadcast,
                false,
            )?;
            let chosen_port = first
                .sock
                .local_addr()
                .ok()
                .map(|sa| sa.port())
                .ok_or_else(|| {
                    io::Error::new(io::ErrorKind::Other, "could not read chosen UDP port")
                })?;
            let mut sockets = vec![first];
            let mut bind_failed = |info: &IfaceInfo, e: io::Error| {
                tracing::debug!(
                    target: "epics_base_rs::net",
                    iface = %info.ip,
                    port = chosen_port,
                    error = %e,
                    "same-port bind failed"
                );
                last_drop = Some((info.ip, e));
            };
            if let Err(e) = bind_bcast_rx(
                &mut sockets,
                first_info,
                chosen_port,
                port_use,
                origin,
                broadcast,
            ) {
                bind_failed(first_info, e);
            }
            for info in iter {
                // The caller's role, not the number: an `Exclusive` bundle's
                // port is ephemeral however non-zero it looks, so a holder is
                // EADDRINUSE here rather than a silent join of its fanout group.
                let bound = bind_one_at(
                    info,
                    info.ip,
                    chosen_port,
                    port_use,
                    origin,
                    broadcast,
                    false,
                )
                .and_then(|nic| {
                    sockets.push(nic);
                    bind_bcast_rx(&mut sockets, info, chosen_port, port_use, origin, broadcast)
                });
                if let Err(e) = bound {
                    bind_failed(info, e);
                }
            }
            // A NIC is dropped when either of its addresses is not bound at
            // the chosen port, so a held broadcast address retries the bundle
            // as a held unicast one does.
            let covered = |info: &&IfaceInfo| {
                bound_at(&sockets, info.ip, false)
                    && bcast_rx_addr(info).is_none_or(|bcast| bound_at(&sockets, bcast, true))
            };
            let dropped = total_nics - up_first.iter().filter(covered).count();
            if dropped == 0 {
                return Ok(Self::from_sockets(sockets));
            }
            attempts.push((sockets, dropped));
        }

        // Every port collided somewhere. Keep the least-degraded attempt and
        // let the rest — and the ports they were holding — go.
        let best = attempts
            .iter()
            .enumerate()
            .min_by_key(|(_, (_, d))| *d)
            .map(|(i, _)| i)
            .expect("at least one attempt ran");
        let (sockets, dropped) = attempts.swap_remove(best);
        drop(attempts);

        // Every port tried collided on the same NIC(s): this is a standing
        // condition on the host, not a race, so report it once and hand back
        // the least-degraded bundle rather than looping forever.
        let bound_non_loopback = sockets.iter().filter(|n| !n.is_loopback).count();
        tracing::warn!(
            target: "epics_base_rs::net",
            port = sockets.first().and_then(|n| n.sock.local_addr().ok()).map(|sa| sa.port()),
            total_nics,
            bound = sockets.len(),
            dropped,
            bound_non_loopback,
            attempts = Self::BUNDLE_ATTEMPTS,
            last_iface = ?last_drop.as_ref().map(|(ip, _)| *ip),
            last_error = ?last_drop.as_ref().map(|(_, e)| e.to_string()),
            "bind_ephemeral_same_port: some NICs failed the same-port bind on every port tried; \
             SEARCH/beacon fanout is degraded"
        );

        // Hard failure: non-loopback NICs were available but none of
        // them bound — the bundle cannot fan out at all. Mirror
        // `bind_with_map_filtered`, which errors when no usable socket
        // is left, instead of returning a silently single-loopback
        // bundle.
        if expected_non_loopback > 0 && bound_non_loopback == 0 {
            return Err(io::Error::new(
                io::ErrorKind::AddrNotAvailable,
                format!(
                    "bind_ephemeral_same_port: {expected_non_loopback} non-loopback NIC(s) \
                     present but none could bind an ephemeral UDP port in {} attempts",
                    Self::BUNDLE_ATTEMPTS
                ),
            ));
        }
        Ok(Self::from_sockets(sockets))
    }

    /// Bind to a single specific interface IP. Useful when the caller
    /// has already decided which NIC should originate traffic (e.g.
    /// per-NIC SEARCH server responder tasks).
    pub fn bind_single(
        iface_ip: Ipv4Addr,
        port: u16,
        port_use: PortUse,
        broadcast: bool,
    ) -> io::Result<Self> {
        let map = IfaceMap::new()?;
        let info = map
            .all()
            .into_iter()
            .find(|i| i.ip == iface_ip)
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::AddrNotAvailable,
                    format!("AsyncUdpV4: iface {iface_ip} not found"),
                )
            })?;
        let nic = bind_one_at(
            &info,
            info.ip,
            port,
            port_use,
            PortOrigin::Configured,
            broadcast,
            false,
        )?;
        Ok(Self::from_sockets(vec![nic]))
    }

    /// The sockets bound for the life of the bundle: one per NIC, or only the
    /// wildcard of an ephemeral bundle.
    pub fn ifaces(&self) -> &[NicSocket] {
        &self.sockets
    }

    /// Every socket the bundle has now, [`Self::ifaces`] first.
    fn all_sockets(&self) -> Vec<NicSocket> {
        let senders = self.senders.as_ref().map(NicSenders::bound);
        let senders = senders.iter().flat_map(|set| set.iter());
        self.sockets.iter().chain(senders).cloned().collect()
    }

    /// The sockets a send through a particular NIC picks from.
    fn per_nic(&self) -> Arc<Vec<NicSocket>> {
        self.senders
            .as_ref()
            .map_or_else(|| self.sockets.clone(), NicSenders::current)
    }

    /// Local addresses, one per socket: of an ephemeral bundle the wildcard's
    /// first, then the fanout sockets', each on a port of its own. The ports
    /// of a fixed bundle differ when `bind(0, ..)` was used.
    pub fn local_addrs(&self) -> Vec<SocketAddr> {
        self.all_sockets()
            .iter()
            .filter_map(|n| n.sock.local_addr().ok())
            .collect()
    }

    /// Send to a unicast or per-subnet-broadcast destination from the socket
    /// [`Self::pick_nic`] names.
    ///
    /// For `255.255.255.255` and IPv4 multicast destinations, prefer
    /// [`Self::fanout_to`] — `send_to` leaves by a single NIC, which
    /// is rarely what you want.
    pub async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
        let v4 = match dest {
            SocketAddr::V4(v) => v,
            SocketAddr::V6(_) => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "AsyncUdpV4 is IPv4-only",
                ));
            }
        };
        let nic = self.pick_nic(*v4.ip())?;
        nic.sock.send_to(buf, dest).await
    }

    /// Send via a specific NIC (matched by interface IP). Returns
    /// [`io::ErrorKind::AddrNotAvailable`] when no socket is bound to
    /// `iface_ip`.
    pub async fn send_via(
        &self,
        buf: &[u8],
        dest: SocketAddr,
        iface_ip: Ipv4Addr,
    ) -> io::Result<usize> {
        let nics = self.per_nic();
        let nic = nics
            .iter()
            .find(|n| n.iface_ip == iface_ip && !n.rx_only_bcast)
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::AddrNotAvailable,
                    format!("AsyncUdpV4: no socket bound to {iface_ip}"),
                )
            })?;
        nic.sock.send_to(buf, dest).await
    }

    /// Send via the NIC whose `ifindex` matches. Fallback for
    /// callers that already track ifindex (e.g. server SEARCH
    /// responder using the cmsg-derived index from a future
    /// IP_PKTINFO upgrade). On Windows ifindex may be 0 for every
    /// NIC; in that case pass `None` and use [`Self::send_via`] with
    /// the iface IP instead.
    pub async fn send_via_ifindex(
        &self,
        buf: &[u8],
        dest: SocketAddr,
        ifindex: u32,
    ) -> io::Result<usize> {
        let nics = self.per_nic();
        let nic = nics
            .iter()
            .find(|n| n.ifindex == ifindex && n.ifindex != 0 && !n.rx_only_bcast)
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::AddrNotAvailable,
                    format!("AsyncUdpV4: no socket with ifindex {ifindex}"),
                )
            })?;
        nic.sock.send_to(buf, dest).await
    }

    /// Send the same payload via every up, non-loopback NIC. Use for
    /// `255.255.255.255` and multicast destinations on multi-NIC
    /// hosts. Returns the number of sockets the send succeeded on
    /// (best-effort — per-NIC send errors are logged at `debug` and
    /// counted as failures).
    pub async fn fanout_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
        let mut ok_count = 0usize;
        let mut last_err: Option<io::Error> = None;
        for nic in self.per_nic().iter() {
            if nic.is_loopback || nic.rx_only_bcast {
                continue;
            }
            match nic.sock.send_to(buf, dest).await {
                Ok(_) => ok_count += 1,
                Err(e) => {
                    tracing::debug!(
                        target: "epics_base_rs::net",
                        iface_ip = %nic.iface_ip,
                        %dest,
                        error = %e,
                        "fanout send failed"
                    );
                    last_err = Some(e);
                }
            }
        }
        if ok_count == 0 {
            return Err(last_err.unwrap_or_else(|| {
                io::Error::new(
                    io::ErrorKind::Other,
                    "AsyncUdpV4: fanout had no eligible NICs",
                )
            }));
        }
        Ok(ok_count)
    }

    /// One send to a multicast group, as pvxs sends it from its wildcard
    /// `searchTx4` (`client.cpp:1182-1194`): [`super::mcast_prep_v4`] with the
    /// endpoint's TTL and `@iface`, then one `sendto`.
    ///
    /// A fixed-port bundle has no wildcard socket, so the NIC socket transmits
    /// whose address the egress interface owns: `iface` when the endpoint
    /// names one, else the source the routing table picks for `dest` — the
    /// interface a wildcard socket with `IP_MULTICAST_IF` `0.0.0.0` leaves
    /// through. A bound source alone selects the egress on Linux for
    /// multicast, so the two agree.
    ///
    /// An `iface` this host does not have is `AddrNotAvailable`; one the system
    /// refuses is an error too, and nothing is sent.
    ///
    /// `IP_MULTICAST_TTL`/`_IF` are sticky per socket: the caller MUST be the
    /// sole multicast sender on this bundle, which the SEARCH engine's one
    /// send loop is.
    pub async fn send_multicast_v4(
        &self,
        buf: &[u8],
        dest: SocketAddrV4,
        ttl: u32,
        iface: Ipv4Addr,
    ) -> io::Result<usize> {
        let src = if self.senders.is_some() {
            Ipv4Addr::UNSPECIFIED
        } else if iface.is_unspecified() {
            routed_source_v4(dest)?
        } else {
            iface
        };
        let nic = self
            .sockets
            .iter()
            .find(|n| !n.rx_only_bcast && n.iface_ip == src)
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::AddrNotAvailable,
                    format!("AsyncUdpV4: no NIC socket bound to {src} for multicast {dest}"),
                )
            })?;
        super::mcast_prep_v4(&*nic.sock, ttl, iface)?;
        nic.sock.send_to(buf, SocketAddr::V4(dest)).await
    }

    /// Receive on whichever socket becomes ready first. A datagram longer
    /// than `buf` is handled as `UdpSocket::recv_from` handles it on the
    /// platform.
    pub async fn recv_with_meta(&self, buf: &mut [u8]) -> io::Result<RecvMeta> {
        let (meta, _) = self.recv_with_meta_with_drops(buf).await?;
        Ok(meta)
    }

    /// Convenience equivalent to `tokio::net::UdpSocket::recv_from`.
    pub async fn recv_from(&self, buf: &mut [u8]) -> io::Result<(usize, SocketAddr)> {
        let m = self.recv_with_meta(buf).await?;
        Ok((m.n, m.src))
    }

    /// The socket [`Self::send_to`] sends from for a given destination IP.
    /// Public for callers (e.g. SEARCH engine) that want to preview the
    /// routing decision before sending.
    ///
    /// An ephemeral bundle sends from its wildcard whatever the destination,
    /// and the kernel routes. A fixed bundle has to name a NIC: the one whose
    /// subnet or subnet broadcast `dest` is in, the loopback NIC for `127/8`,
    /// a `/0` NIC, the NIC the routing table picks, then the first
    /// non-loopback one.
    pub fn pick_nic(&self, dest: Ipv4Addr) -> io::Result<&NicSocket> {
        // RX-only broadcast sockets must never be used for sending.
        let send_eligible = || self.sockets.iter().filter(|n| !n.rx_only_bcast);
        // (1) Subnet match.
        for nic in send_eligible() {
            if subnet_contains(nic.iface_ip, nic.netmask, dest) {
                return Ok(nic);
            }
        }
        // (2) Per-subnet broadcast match.
        for nic in send_eligible() {
            if Some(dest) == nic.broadcast {
                return Ok(nic);
            }
        }
        // (3) Loopback.
        if dest.is_loopback() {
            if let Some(nic) = send_eligible().find(|n| n.is_loopback) {
                return Ok(nic);
            }
        }
        // (4) Default-route NIC — an interface with a `0.0.0.0`
        // netmask matches every destination. `subnet_contains` rejects
        // it in pass (1) so it never shadows a specific subnet; here it
        // is the explicit fallback for an otherwise-unrouted dest.
        if let Some(nic) = send_eligible().find(|n| !n.is_loopback && is_default_route(n.netmask)) {
            return Ok(nic);
        }
        // (5) The NIC the kernel would send from.
        if let Ok(src) = routed_source_v4(SocketAddrV4::new(dest, 9)) {
            if let Some(nic) = send_eligible().find(|n| n.iface_ip == src) {
                return Ok(nic);
            }
        }
        // (6) First non-loopback NIC.
        if let Some(nic) = send_eligible().find(|n| !n.is_loopback) {
            return Ok(nic);
        }
        // Last resort: first send-eligible NIC.
        send_eligible().next().ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::AddrNotAvailable,
                "AsyncUdpV4: no NIC sockets",
            )
        })
    }

    /// Set `opts` on every socket, and on the ones a changed interface adds
    /// later. Fails only when no socket took them.
    fn set_opts(&self, opts: SocketOpts) -> io::Result<()> {
        // Held to the end, so a set bound meanwhile cannot miss the options.
        let _state = self.senders.as_ref().map(|s| {
            let mut state = s.state.lock();
            state.opts.merge(opts);
            state
        });
        let mut result = Err(io::ErrorKind::NotConnected.into());
        for nic in self.all_sockets() {
            let applied = opts.apply(&nic);
            result = result.or(applied);
        }
        result
    }

    /// Apply `SO_RCVBUF` to every socket. CA / PVA SEARCH
    /// bursts can deliver hundreds of responses inside a few ms, so
    /// callers typically bump this above the kernel default.
    /// Per-socket errors are logged at `debug`; the call returns Ok as
    /// long as the request didn't fail on every socket.
    pub fn set_recv_buffer_size(&self, size: usize) -> io::Result<()> {
        self.set_opts(SocketOpts {
            rcvbuf: Some(size),
            ..SocketOpts::default()
        })
    }

    /// Apply an `IP_MULTICAST_TTL` value to every underlying socket.
    ///
    /// Mirrors epics-base 3.16 commit f2a1834d (`EPICS_CA_MCAST_TTL`):
    /// when the destination of a UDP send is a multicast group the OS
    /// uses this TTL for the outgoing packet. Has no effect on unicast
    /// or limited-broadcast traffic, so it's safe to apply unconditionally
    /// on every CA / PVA UDP socket — callers don't have to know whether
    /// any particular send will hit a multicast destination.
    ///
    /// Errors on individual sockets are logged at `debug` and ignored; the
    /// call returns `Err` only when every socket fails (so the caller can
    /// detect "TTL was applied nowhere"). `ttl` must already be in
    /// `1..=255` — pass `runtime::net::ca_mcast_ttl()` to honor the
    /// `EPICS_CA_MCAST_TTL` env var.
    pub fn set_multicast_ttl_v4(&self, ttl: u32) -> io::Result<()> {
        self.set_opts(SocketOpts {
            mcast_ttl: Some(ttl),
            ..SocketOpts::default()
        })
    }

    /// Opt every underlying socket into the Linux `SO_RXQ_OVFL`
    /// receive-queue overflow counter (commit pvxs `a064677e3625`).
    /// When enabled the kernel attaches a `SOL_SOCKET / SO_RXQ_OVFL`
    /// `cmsg` to every received packet carrying a 32-bit running
    /// counter of how many datagrams were dropped because the
    /// per-socket receive buffer was full.
    ///
    /// On non-Linux platforms this is a no-op success — the kernel
    /// has no equivalent counter, so callers don't need to gate on
    /// `cfg(target_os = "linux")` themselves.
    ///
    /// Pair with [`AsyncUdpV4::recv_from_with_drop_count`] to surface
    /// the counter value.
    pub fn enable_so_rxq_ovfl(&self) -> io::Result<()> {
        // `apply` logged a refusal; the counter then reads 0.
        let _ = self.set_opts(SocketOpts {
            rxq_ovfl: true,
            ..SocketOpts::default()
        });
        Ok(())
    }

    /// Receive one datagram and return the kernel's current
    /// `SO_RXQ_OVFL` drop counter alongside the usual `(size, src)`
    /// tuple. Caller is responsible for tracking deltas — the counter
    /// is a monotonically-increasing running total since the socket
    /// was opened (or since the option was enabled).
    ///
    /// On non-Linux platforms or when [`Self::enable_so_rxq_ovfl`]
    /// was never called, returns `drop_count = 0`. Callers should
    /// log only on transitions (`prev != current && current != 0`)
    /// to avoid spamming on every ordinary packet.
    ///
    /// This receives on the FIRST socket only — designed for
    /// the single-binding cases (e.g. PVA UDP collector). For the
    /// multi-NIC fan-in case, see [`Self::recv_with_meta_with_drops`].
    pub async fn recv_from_with_drop_count(
        &self,
        buf: &mut [u8],
    ) -> io::Result<(usize, SocketAddr, u32)> {
        let nic = self
            .sockets
            .first()
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no NIC sockets"))?;
        recv_from_with_drop_count_socket(&nic.sock, buf).await
    }

    /// [`Self::recv_with_meta`] that also returns the receiving socket's
    /// `SO_RXQ_OVFL` drop counter at the moment this packet arrived. Caller
    /// tracks deltas keyed by [`RecvMeta::iface_ip`] — a transition in any
    /// socket's counter signals that the kernel just dropped at least one
    /// earlier datagram on it because the per-socket receive buffer was full.
    ///
    /// The first socket in index order with a datagram queued is read straight
    /// into `buf`. Nothing is consumed unless this returns, so dropping the
    /// future loses no datagram.
    ///
    /// On non-Linux platforms `drop_count` is always 0.
    pub async fn recv_with_meta_with_drops(&self, buf: &mut [u8]) -> io::Result<(RecvMeta, u32)> {
        use std::task::Poll;
        let _gate = self.rx_gate.lock().await;
        let mut senders = self.senders.as_ref().map(|s| s.set.subscribe());
        loop {
            let fanned = senders.as_mut().map(|rx| rx.borrow_and_update().clone());
            let read = std::future::poll_fn(|cx| {
                let fanned = fanned.iter().flat_map(|set| set.iter());
                for nic in self.sockets.iter().chain(fanned) {
                    if let Poll::Ready(got) = nic.poll_recv(cx, buf) {
                        return Poll::Ready(got);
                    }
                }
                Poll::Pending
            });
            let changed = async {
                match senders.as_mut() {
                    Some(rx) => rx.changed().await.is_ok(),
                    None => std::future::pending().await,
                }
            };
            tokio::select! {
                biased;
                got = read => return got,
                _ = changed => {}
            }
        }
    }

    /// [`Self::recv_with_meta_with_drops`] without waiting: the first
    /// socket in index order with a datagram queued, or `WouldBlock`. Each
    /// socket is read itself, whatever the reactor last saw of its
    /// readiness, so a task that has not yielded still sees what arrived.
    /// A socket whose read fails, as one does once for an ICMP error, is
    /// passed over for the rest; its error is returned only when none of
    /// them has a datagram.
    pub fn recv_queued_with_drops(&self, buf: &mut [u8]) -> io::Result<(RecvMeta, u32)> {
        let mut failed = None;
        let senders = self.senders.as_ref().map(NicSenders::bound);
        let senders = senders.iter().flat_map(|set| set.iter());
        for nic in self.sockets.iter().chain(senders) {
            match nic.recv_now(buf) {
                Ok(got) => return Ok(got),
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => {}
                Err(e) => {
                    failed.get_or_insert(e);
                }
            }
        }
        Err(failed.unwrap_or_else(|| io::ErrorKind::WouldBlock.into()))
    }
}

/// The source address the routing table picks for `dest`: `connect(2)` on a
/// throwaway datagram socket, which sends nothing.
fn routed_source_v4(dest: SocketAddrV4) -> io::Result<Ipv4Addr> {
    let probe = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
    probe.connect(dest)?;
    match probe.local_addr()? {
        SocketAddr::V4(a) => Ok(*a.ip()),
        SocketAddr::V6(a) => Err(io::Error::new(
            io::ErrorKind::AddrNotAvailable,
            format!("v4 route probe returned {a}"),
        )),
    }
}

/// Free-function recv that surfaces the `SO_RXQ_OVFL` cmsg value on
/// Linux. Exposed so callers managing their own
/// `tokio::net::UdpSocket` (e.g. the PVA loopback ORIGIN_TAG socket)
/// can use the same overflow detection without going through
/// `AsyncUdpV4`. On non-Linux platforms this is a thin wrapper over
/// `tokio::net::UdpSocket::recv_from` returning `drop_count = 0`.
pub async fn recv_from_with_drop_count_socket(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    recv_from_with_drop_count_one(sock, buf).await
}

/// Companion setter to [`recv_from_with_drop_count_socket`] for
/// callers that bind their own `tokio::net::UdpSocket`. Linux:
/// `setsockopt(SOL_SOCKET, SO_RXQ_OVFL, 1)`. Non-Linux: no-op
/// success.
pub fn enable_so_rxq_ovfl_for_socket(sock: &UdpSocket) -> io::Result<()> {
    #[cfg(target_os = "linux")]
    {
        use std::os::fd::AsRawFd;
        let fd = sock.as_raw_fd();
        let val: libc::c_int = 1;
        // SAFETY: fd is owned by the tokio UdpSocket borrowed for the
        // duration of this call; setsockopt on a non-blocking UDP
        // socket is sound.
        let r = unsafe {
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_RXQ_OVFL,
                &val as *const _ as *const libc::c_void,
                std::mem::size_of_val(&val) as libc::socklen_t,
            )
        };
        if r != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    let _ = sock;
    Ok(())
}

/// Per-socket recv that surfaces the `SO_RXQ_OVFL` cmsg value on
/// Linux. On other platforms this is a thin wrapper over
/// `tokio::net::UdpSocket::recv_from` returning `drop_count = 0`.
#[cfg(target_os = "linux")]
async fn recv_from_with_drop_count_one(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    loop {
        sock.readable().await?;
        match try_recv_with_drop_count(sock, buf) {
            Err(ref e) if e.kind() == io::ErrorKind::WouldBlock => continue,
            res => return res,
        }
    }
}

#[cfg(not(target_os = "linux"))]
async fn recv_from_with_drop_count_one(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    let (n, src) = sock.recv_from(buf).await?;
    Ok((n, src, 0))
}

/// One non-blocking recvmsg with the `SO_RXQ_OVFL` cmsg value, or
/// `WouldBlock` (which clears the socket's readiness).
#[cfg(target_os = "linux")]
fn try_recv_with_drop_count(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    sock.try_io(tokio::io::Interest::READABLE, || {
        recv_now_with_drop_count(sock, buf)
    })
}

/// One recvmsg on the non-blocking socket itself with the `SO_RXQ_OVFL`
/// cmsg value, or `WouldBlock`; the reactor's readiness is neither read
/// nor cleared.
#[cfg(target_os = "linux")]
fn recv_now_with_drop_count(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    use std::os::fd::AsRawFd;
    let raw_fd = sock.as_raw_fd();
    // SAFETY: the iovec / msghdr / cmsghdr scaffolding is
    // local to this block and does not outlive recvmsg.
    // The destination buffers are borrowed for the duration
    // of the call.
    unsafe {
        let mut storage: libc::sockaddr_storage = std::mem::zeroed();
        let mut iov = libc::iovec {
            iov_base: buf.as_mut_ptr() as *mut libc::c_void,
            iov_len: buf.len(),
        };
        // CMSG_SPACE(4) padded for alignment — one 32-bit
        // SO_RXQ_OVFL value is the only ancillary we ask for.
        let mut cbuf = [0u8; 64];
        let mut msg: libc::msghdr = std::mem::zeroed();
        msg.msg_name = &mut storage as *mut _ as *mut libc::c_void;
        msg.msg_namelen = std::mem::size_of::<libc::sockaddr_storage>() as libc::socklen_t;
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cbuf.as_mut_ptr() as *mut libc::c_void;
        msg.msg_controllen = cbuf.len() as _;

        let n = libc::recvmsg(raw_fd, &mut msg, 0);
        if n < 0 {
            return Err(io::Error::last_os_error());
        }

        // Decode the source address.
        let src = sockaddr_storage_to_socketaddr(&storage, msg.msg_namelen)?;

        // Walk the cmsg list for SOL_SOCKET / SO_RXQ_OVFL.
        let mut drops: u32 = 0;
        let mut cmsg_ptr = libc::CMSG_FIRSTHDR(&msg);
        while !cmsg_ptr.is_null() {
            let cmsg = &*cmsg_ptr;
            if cmsg.cmsg_level == libc::SOL_SOCKET
                && cmsg.cmsg_type == libc::SO_RXQ_OVFL
                && cmsg.cmsg_len as usize
                    >= libc::CMSG_LEN(std::mem::size_of::<u32>() as u32) as usize
            {
                let data_ptr = libc::CMSG_DATA(cmsg_ptr) as *const u32;
                drops = std::ptr::read_unaligned(data_ptr);
            }
            cmsg_ptr = libc::CMSG_NXTHDR(&msg, cmsg_ptr);
        }

        Ok((n as usize, src, drops))
    }
}

#[cfg(not(target_os = "linux"))]
fn recv_now_with_drop_count(
    sock: &UdpSocket,
    buf: &mut [u8],
) -> io::Result<(usize, SocketAddr, u32)> {
    recv_now(sock, buf).map(|(n, src)| (n, src, 0))
}

/// One `recvfrom` on the non-blocking socket itself, or `WouldBlock`; the
/// reactor's readiness is neither read nor cleared.
pub(crate) fn recv_now(sock: &UdpSocket, buf: &mut [u8]) -> io::Result<(usize, SocketAddr)> {
    // SAFETY: `recv_from` writes only initialised bytes, so viewing the
    // initialised `buf` as `MaybeUninit` cannot de-initialise it.
    let uninit = unsafe { &mut *(buf as *mut [u8] as *mut [std::mem::MaybeUninit<u8>]) };
    let (n, src) = socket2::SockRef::from(sock).recv_from(uninit)?;
    let src = src.as_socket().ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::InvalidData,
            "a datagram from a non-IP source",
        )
    })?;
    Ok((n, src))
}

#[cfg(target_os = "linux")]
unsafe fn sockaddr_storage_to_socketaddr(
    storage: &libc::sockaddr_storage,
    len: libc::socklen_t,
) -> io::Result<SocketAddr> {
    use std::net::Ipv6Addr;
    match storage.ss_family as libc::c_int {
        libc::AF_INET => {
            if (len as usize) < std::mem::size_of::<libc::sockaddr_in>() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "AF_INET sockaddr too short",
                ));
            }
            // SAFETY: caller guarantees `storage` is initialized and
            // `len` is at least size_of::<sockaddr_in>() (checked above);
            // the cast targets the C-layout struct matching AF_INET.
            let sa = unsafe { &*(storage as *const _ as *const libc::sockaddr_in) };
            let ip = Ipv4Addr::from(u32::from_be(sa.sin_addr.s_addr));
            let port = u16::from_be(sa.sin_port);
            Ok(SocketAddr::V4(SocketAddrV4::new(ip, port)))
        }
        libc::AF_INET6 => {
            if (len as usize) < std::mem::size_of::<libc::sockaddr_in6>() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "AF_INET6 sockaddr too short",
                ));
            }
            // SAFETY: caller guarantees `storage` is initialized and
            // `len` is at least size_of::<sockaddr_in6>() (checked above);
            // the cast targets the C-layout struct matching AF_INET6.
            let sa = unsafe { &*(storage as *const _ as *const libc::sockaddr_in6) };
            let ip = Ipv6Addr::from(sa.sin6_addr.s6_addr);
            let port = u16::from_be(sa.sin6_port);
            Ok(SocketAddr::new(ip.into(), port))
        }
        _ => Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "unsupported sockaddr family",
        )),
    }
}

/// Build a [`socket2::SockRef`] borrowing `sock`'s file descriptor /
/// SOCKET handle. Used to apply socket options after the
/// `tokio::net::UdpSocket` is already constructed.
fn socket_ref(sock: &UdpSocket) -> socket2::SockRef<'_> {
    // socket2 0.5+ implements `From<&T>` for any `T: AsFd` (Unix) or
    // `T: AsSocket` (Windows). `tokio::net::UdpSocket` satisfies both.
    socket2::SockRef::from(sock)
}

/// Resolve which NICs a bind should cover.
///
/// `None` → every NIC `map.all()` enumerates (the all-interface
/// default; `EPICS_PVA*_INTF_ADDR_LIST` unset). `Some(list)` → only the
/// NICs whose unicast IPv4 address appears in `list`, returned in `list`
/// order. A listed address that is not a currently-enumerated local NIC
/// is synthesized as a unicast-only [`IfaceInfo`] (no subnet broadcast),
/// so binding still happens for an address the OS enumerator omitted
/// (e.g. an alias) and a loopback-only list yields exactly the loopback
/// interface. This is the single point where the interface-list
/// constraint is applied, shared by the fixed-port and ephemeral-same-
/// port bind paths.
fn select_ifaces(map: &IfaceMap, only: Option<&[Ipv4Addr]>) -> Vec<IfaceInfo> {
    let all = map.all();
    match only {
        None => all,
        Some(list) => list
            .iter()
            .map(|want| {
                all.iter()
                    .find(|i| i.ip == *want)
                    .cloned()
                    .unwrap_or_else(|| IfaceInfo {
                        index: 0,
                        name: String::new(),
                        ip: *want,
                        netmask: Ipv4Addr::UNSPECIFIED,
                        broadcast: None,
                        up_non_loopback: !want.is_loopback(),
                    })
            })
            .collect(),
    }
}

/// The auxiliary broadcast-RX socket of one NIC, pushed onto `sockets`: the
/// single owner of that rule, shared by the fixed-port and the ephemeral
/// bind so the two cannot drift.
///
/// A UDP socket bound to a specific NIC unicast IP receives only unicasts to
/// that IP on BSD-family hosts *and* Linux — packets sent to the subnet
/// broadcast address are delivered ONLY to a socket bound to the broadcast
/// address itself or to INADDR_ANY. Mirror EPICS-base rsrv
/// (`caservertask.c:671-709`) and bind a second RX-only socket to each NIC's
/// [`bcast_rx_addr`] so PVA/CA SEARCH bursts sent to e.g.
/// `192.168.1.255:5076` reach the responder; pvxs instead takes them on its
/// wildcard collector (`udp_collector.cpp:140-151`). A failure is the
/// caller's: pvxs's broadcast listener rides the collector's one wildcard
/// socket, whose failed bind throws (`udp_collector.cpp:151`).
///
/// Two addresses in one subnet share a broadcast address, which one bundle
/// can bind only once per port. It belongs to the first NIC that bound it, so
/// one that could not leaves it to the next.
fn bind_bcast_rx(
    sockets: &mut Vec<NicSocket>,
    info: &IfaceInfo,
    port: u16,
    port_use: PortUse,
    origin: PortOrigin,
    broadcast: bool,
) -> io::Result<()> {
    if let Some(bcast) = bcast_rx_addr(info)
        && !bound_at(sockets, bcast, true)
    {
        sockets.push(bind_one_at(
            info, bcast, port, port_use, origin, broadcast, true,
        )?);
    }
    Ok(())
}

/// The broadcast address `info` needs a socket of its own on: none on
/// loopback, which has no broadcast, nor on Windows, where Winsock delivers
/// subnet broadcasts to the unicast-bound socket.
fn bcast_rx_addr(info: &IfaceInfo) -> Option<Ipv4Addr> {
    if cfg!(windows) {
        None
    } else {
        info.rx_broadcast()
    }
}

/// Whether one of `sockets` is bound to `ip` in the role `rx_only_bcast` says:
/// one NIC's own address can be another's broadcast address.
fn bound_at(sockets: &[NicSocket], ip: Ipv4Addr, rx_only_bcast: bool) -> bool {
    sockets.iter().any(|n| {
        n.rx_only_bcast == rx_only_bcast && n.sock.local_addr().is_ok_and(|a| a.ip() == ip)
    })
}

/// Bind to an arbitrary IPv4 address while keeping the NIC metadata
/// from `info`. Used by [`AsyncUdpV4::bind_with_map`] to create both the
/// primary unicast socket (`bind_ip = info.ip`) and an auxiliary
/// broadcast-RX socket (`bind_ip = info.broadcast`).
fn bind_one_at(
    info: &IfaceInfo,
    bind_ip: Ipv4Addr,
    port: u16,
    port_use: PortUse,
    origin: PortOrigin,
    broadcast: bool,
    rx_only_bcast: bool,
) -> io::Result<NicSocket> {
    let sock = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
    // Mirror EPICS-base `epicsSocketEnableAddressUseForDatagramFanout`
    // (libcom/src/osi/os/default/osdSockAddrReuse.cpp): on Unix, both
    // SO_REUSEADDR and SO_REUSEPORT are needed so a PVA server and
    // client (or two PVA processes) on the same host can co-bind the
    // same per-NIC (IP, 5076). Without this, the second process gets
    // EADDRINUSE on every NIC except loopback, search packets never
    // reach the server, and reconnect after IOC restart silently
    // fails.
    //
    // The fanout helper carries no `#ifdef _WIN32` — it sets SO_REUSEADDR
    // on every platform, Windows included. (The Windows carve-out in
    // libcom commit 19146a5 belongs to the *other* helper,
    // `epicsSocketEnableAddressReuseDuringTimeWaitState`, which guards TCP
    // time-wait rebinding; WINSOCK's SO_REUSEADDR has port-hijack
    // semantics, and C accepts that cost for datagram fanout but not for
    // TCP.) Skipping it on Windows breaks the co-bind this socket exists
    // to support.
    //
    // Which sockets get it is the caller's `PortUse`, not the number; when,
    // relative to the bind below, is its `PortOrigin`.
    if broadcast {
        sock.set_broadcast(true)?;
    }
    // Linux: a per-NIC bound socket should not pick up multicast
    // delivered on a different NIC. libcom 51191e6155.
    #[cfg(target_os = "linux")]
    {
        let _ = sock.set_multicast_all_v4(false);
    }
    sock.set_nonblocking(true)?;
    let bind_addr: SocketAddr = SocketAddr::V4(SocketAddrV4::new(bind_ip, port));
    #[cfg(test)]
    tests::BEFORE_BIND.with_borrow_mut(|hook| {
        hook.as_mut()
            .map(|h| h(&sock, bind_ip, port, rx_only_bcast))
    });
    port_use.bind(&sock, bind_addr, origin)?;
    let std_sock: std::net::UdpSocket = sock.into();
    let tokio_sock = UdpSocket::from_std(std_sock)?;
    Ok(NicSocket {
        sock: Arc::new(tokio_sock),
        iface_ip: info.ip,
        ifindex: info.index,
        netmask: info.netmask,
        broadcast: info.broadcast,
        is_loopback: !info.up_non_loopback,
        rx_only_bcast,
    })
}

fn subnet_contains(ip: Ipv4Addr, mask: Ipv4Addr, candidate: Ipv4Addr) -> bool {
    let m = u32::from(mask);
    if m == 0 {
        // A 0.0.0.0 netmask matches every destination. Returning
        // `false` here keeps a `/0` interface from shadowing every
        // more-specific subnet in the priority-1 pass; `/0` interfaces
        // are instead matched as a fallback via [`is_default_route`].
        return false;
    }
    (u32::from(ip) & m) == (u32::from(candidate) & m)
}

/// `true` for an interface configured with a `0.0.0.0` netmask — a
/// default-route NIC. Such an interface matches every destination, so
/// it is used only as a fallback after specific subnet/broadcast
/// matches fail, never as a priority-1 match.
fn is_default_route(mask: Ipv4Addr) -> bool {
    u32::from(mask) == 0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::net::fanout::port_held;

    type BindHook = Box<dyn FnMut(&Socket, Ipv4Addr, u16, bool)>;

    thread_local! {
        /// Called with each socket `bind_one_at` is about to bind, its
        /// address and port, and whether it is a broadcast-RX socket.
        pub(super) static BEFORE_BIND: std::cell::RefCell<Option<BindHook>> =
            const { std::cell::RefCell::new(None) };
    }

    // The broadcast-RX tests below are unix-only: Winsock delivers subnet
    // broadcasts to the unicast socket and rsrv binds no broadcast socket on
    // WIN32 (caservertask.c:670-710), so there is no such bind to hold.

    /// The broadcast addresses the ephemeral bundle binds, in its order.
    #[cfg(not(windows))]
    fn bcast_nics() -> Vec<Ipv4Addr> {
        let map = IfaceMap::new().expect("iface map");
        let mut ifaces = select_ifaces(&map, None);
        ifaces.sort_by_key(|i| !i.up_non_loopback);
        let mut bcasts = Vec::new();
        for bcast in ifaces.iter().filter_map(bcast_rx_addr) {
            if !bcasts.contains(&bcast) {
                bcasts.push(bcast);
            }
        }
        bcasts
    }

    /// The one-port bundle on every interface of the host.
    fn same_port_bundle(port_use: PortUse, broadcast: bool) -> io::Result<AsyncUdpV4> {
        let map = IfaceMap::new().expect("iface map");
        let every: Vec<Ipv4Addr> = map.all().iter().map(|i| i.ip).collect();
        AsyncUdpV4::bind_ephemeral_same_port_on_interfaces(&every, port_use, broadcast)
    }

    /// A held NIC address fails a fixed-port bind rather than leaving that
    /// NIC out, as pvxs's wildcard bind throws (`udp_collector.cpp:151`).
    #[tokio::test]
    async fn a_held_nic_address_fails_a_fixed_port_bind() {
        let holder = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("holder");
        let port = holder.local_addr().unwrap().port();
        let err = AsyncUdpV4::bind(port, PortUse::Shared, false).err();
        assert!(err.as_ref().is_some_and(port_held), "{err:?}");
    }

    /// The same for a held broadcast address.
    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_held_broadcast_address_fails_a_fixed_port_bind() {
        let bcast = *bcast_nics().first().expect(
            "this host enumerates no broadcast-capable interface; the run cannot be made here",
        );
        let holder = std::net::UdpSocket::bind((bcast, 0)).expect("holder");
        let port = holder.local_addr().unwrap().port();
        let err = AsyncUdpV4::bind(port, PortUse::Shared, true).err();
        assert!(
            err.as_ref()
                .is_some_and(|e| e.kind() == io::ErrorKind::AddrInUse),
            "{err:?}"
        );
    }

    /// Holds the `n`th broadcast address the bundle binds, at its port, as a
    /// stranger would; returns the binds seen and leaves the hook set.
    #[cfg(not(windows))]
    fn hold_bcast_bind(n: usize) -> std::rc::Rc<std::cell::RefCell<Vec<(Ipv4Addr, u16)>>> {
        let seen = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
        let log = seen.clone();
        let mut held = Vec::new();
        BEFORE_BIND.set(Some(Box::new(move |_, bcast, port, rx_only_bcast| {
            if !rx_only_bcast {
                return;
            }
            log.borrow_mut().push((bcast, port));
            if log.borrow().len() == n {
                held.push(std::net::UdpSocket::bind((bcast, port)).expect("hold"));
            }
        })));
        seen
    }

    /// A held broadcast address drops its NIC from the ephemeral attempt, so
    /// the bundle moves to a port it holds in full.
    #[cfg(not(windows))]
    fn held_broadcast_retries_the_bundle(n: usize) {
        assert!(
            bcast_nics().len() >= n,
            "this host has {} broadcast-capable NIC(s), {n} needed; the run cannot be made here",
            bcast_nics().len()
        );
        let seen = hold_bcast_bind(n);
        let sock = same_port_bundle(PortUse::Exclusive, true);
        BEFORE_BIND.take();
        let sock = sock.expect("bundle");
        let (bcast, held_port) = seen.borrow()[n - 1];
        let port = sock.ifaces()[0].sock.local_addr().unwrap().port();
        assert_ne!(port, held_port, "the bundle kept the port held on {bcast}");
        assert!(
            sock.ifaces()
                .iter()
                .any(|s| s.rx_only_bcast && s.sock.local_addr().unwrap().ip() == bcast),
            "no broadcast-RX socket on {bcast}"
        );
    }

    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_held_broadcast_address_on_the_first_nic_retries_the_bundle() {
        held_broadcast_retries_the_bundle(1);
    }

    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_held_broadcast_address_on_a_later_nic_retries_the_bundle() {
        held_broadcast_retries_the_bundle(2);
    }

    /// Holds the address `at` returns for one of the bundle's binds, with the
    /// fanout flags, just before that bind; `at` sees each bind's address,
    /// port and broadcast-RX flag. Returns the port held and leaves the hook
    /// set.
    #[cfg(not(windows))]
    fn fanout_hold_at(
        mut at: impl FnMut(Ipv4Addr, u16, bool) -> Option<SocketAddr> + 'static,
    ) -> std::rc::Rc<std::cell::Cell<Option<u16>>> {
        let held_port = std::rc::Rc::new(std::cell::Cell::new(None));
        let log = held_port.clone();
        let mut held = None;
        BEFORE_BIND.set(Some(Box::new(move |_, ip, port, rx_only_bcast| {
            if held.is_some() {
                return;
            }
            let Some(addr) = at(ip, port, rx_only_bcast) else {
                return;
            };
            let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
            s.set_reuse_address(true).unwrap();
            #[cfg(unix)]
            s.set_reuse_port(true).unwrap();
            s.bind(&addr.into())
                .unwrap_or_else(|e| panic!("fanout holder on {addr}: {e}"));
            held = Some(s);
            log.set(Some(port));
        })));
        held_port
    }

    /// A shared bundle's later binds are on the number it chose, so a fanout
    /// holder there is `EADDRINUSE` and moves the bundle, never a group the
    /// bundle silently joins.
    #[cfg(not(windows))]
    fn fanout_holder_moves_a_shared_bundle(
        at: impl FnMut(Ipv4Addr, u16, bool) -> Option<SocketAddr> + 'static,
    ) {
        let held_port = fanout_hold_at(at);
        let sock = same_port_bundle(PortUse::Shared, true);
        BEFORE_BIND.take();
        let sock = sock.expect("bundle");
        let held_port = held_port
            .get()
            .expect("the bundle never reached the bind the holder was set for");
        let port = sock.ifaces()[0].sock.local_addr().unwrap().port();
        assert_ne!(port, held_port, "the bundle joined a fanout holder's group");
    }

    /// Holds the `n`th broadcast address the bundle binds, at its port.
    #[cfg(not(windows))]
    fn at_nth_bcast(n: usize) -> impl FnMut(Ipv4Addr, u16, bool) -> Option<SocketAddr> {
        assert!(
            bcast_nics().len() >= n,
            "this host has {} broadcast-capable NIC(s), {n} needed; the run cannot be made here",
            bcast_nics().len()
        );
        let mut seen = 0;
        move |ip, port, rx_only_bcast| {
            seen += usize::from(rx_only_bcast);
            (rx_only_bcast && seen == n).then(|| (ip, port).into())
        }
    }

    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_fanout_holder_on_the_first_broadcast_address_moves_a_shared_bundle() {
        fanout_holder_moves_a_shared_bundle(at_nth_bcast(1));
    }

    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_fanout_holder_on_a_later_broadcast_address_moves_a_shared_bundle() {
        fanout_holder_moves_a_shared_bundle(at_nth_bcast(2));
    }

    /// Held on the second NIC's unicast address at the chosen number, just
    /// before the bundle binds it there. Unix only: Windows sets the fanout
    /// options before every bind, as C does, so the bundle joins the holder.
    #[cfg(not(windows))]
    #[tokio::test]
    async fn a_fanout_holder_on_a_later_nic_moves_a_shared_bundle() {
        let map = IfaceMap::new().expect("iface map");
        let mut ifaces = select_ifaces(&map, None);
        ifaces.sort_by_key(|i| !i.up_non_loopback);
        let second = ifaces.get(1).expect("a second NIC").ip;
        fanout_holder_moves_a_shared_bundle(move |ip, port, rx_only_bcast| {
            (ip == second && port != 0 && !rx_only_bcast).then(|| (ip, port).into())
        });
    }

    /// A subnet-broadcast datagram reaches an ephemeral bundle as it reaches
    /// a fixed-port one: pvxs registers a listener on each interface's
    /// broadcast addresses at the port the interface resolved, `udp_port==0`
    /// included (`server.cpp:421-437`). Linux delivers a subnet broadcast
    /// only to a socket bound to the broadcast address or to the wildcard, so
    /// a bundle of unicast-bound sockets alone never sees it.
    #[tokio::test]
    async fn an_ephemeral_bundle_receives_a_subnet_broadcast() {
        let wildcard = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true)
            .expect("ephemeral bundle");
        receives_subnet_broadcasts(&wildcard).await;
        let listed = same_port_bundle(PortUse::Exclusive, true).expect("listed bundle");
        receives_subnet_broadcasts(&listed).await;
    }

    /// The configured-port half of the same rule: rsrv binds the broadcast
    /// RX socket at `EPICS_CA_SERVER_PORT` (`caservertask.c:671-709`), with
    /// datagram fanout (`caservertask.c:698`), beside whoever holds it.
    #[tokio::test]
    async fn a_configured_port_bundle_receives_a_subnet_broadcast() {
        let (_holder, port) = crate::net::fanout::held_fanout_port();
        let bundle = AsyncUdpV4::bind(port, PortUse::Shared, true).expect("configured-port bundle");
        receives_subnet_broadcasts(&bundle).await;
    }

    /// Send to every broadcast-capable interface's broadcast address at the
    /// bundle's port, and require each datagram to reach the bundle.
    async fn receives_subnet_broadcasts(bundle: &AsyncUdpV4) {
        let map = IfaceMap::new().expect("iface map");
        let targets: Vec<_> = map
            .all()
            .into_iter()
            .filter(|i| i.rx_broadcast().is_some())
            .collect();
        assert!(
            !targets.is_empty(),
            "this host enumerates no broadcast-capable interface; the run cannot be made here"
        );
        let port = bundle.ifaces()[0].sock.local_addr().unwrap().port();
        let sender = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("sender");
        sender.set_broadcast(true).expect("SO_BROADCAST");
        for info in targets {
            let bcast = info.rx_broadcast().unwrap();
            sender
                .send_to(b"bcast-search", (bcast, port))
                .unwrap_or_else(|e| panic!("send to {bcast}:{port}: {e}"));
            let mut buf = [0u8; 64];
            let got = tokio::time::timeout(fact_budget::FACT_BUDGET, bundle.recv_from(&mut buf))
                .await
                .unwrap_or_else(|_| panic!("a datagram to {bcast}:{port} never reached the bundle"))
                .expect("recv");
            assert_eq!(&buf[..got.0], b"bcast-search");
        }
    }

    #[tokio::test]
    async fn loopback_send_and_recv() {
        let sender = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("sender bind");
        let receiver = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("receiver bind");

        // Find the receiver's loopback bound port.
        let lo_addr = receiver
            .ifaces()
            .iter()
            .find(|n| n.is_loopback)
            .map(|n| n.sock.local_addr().unwrap())
            .expect("loopback NIC must exist");

        let payload = b"libca-fanout";
        let _n = sender.send_to(payload, lo_addr).await.expect("send to lo");

        let mut buf = [0u8; 64];
        let meta =
            tokio::time::timeout(fact_budget::FACT_BUDGET, receiver.recv_with_meta(&mut buf))
                .await
                .expect("recv timeout")
                .expect("recv ok");
        assert_eq!(meta.n, payload.len());
        assert_eq!(&buf[..meta.n], payload);
        assert!(
            meta.iface_ip.is_loopback(),
            "expected loopback iface_ip, got {:?}",
            meta.iface_ip
        );
    }

    #[tokio::test]
    async fn send_via_loopback_iface_ip() {
        let sock = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("bind");
        let lo_iface = sock
            .ifaces()
            .iter()
            .find(|n| n.is_loopback)
            .expect("loopback NIC must exist")
            .iface_ip;

        let receiver = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("recv bind");
        let dest = receiver
            .ifaces()
            .iter()
            .find(|n| n.is_loopback)
            .map(|n| n.sock.local_addr().unwrap())
            .unwrap();

        let n = sock.send_via(b"x", dest, lo_iface).await.expect("send_via");
        assert_eq!(n, 1);
    }

    /// The bundle must OWN its ephemeral port on every NIC, not merely hold a
    /// socket there.
    ///
    /// The reuse flags used to be chosen by `port != 0`, so the first NIC —
    /// bound with `0` — got exclusive ownership while every later NIC was
    /// bound with the kernel's answer and therefore with
    /// `SO_REUSEADDR`+`SO_REUSEPORT` on. Any other process whose bundle landed
    /// on the same number joined the group on those NICs, and the kernel then
    /// load-balanced the port's datagrams between the two clients: half this
    /// client's SEARCH replies were delivered to an unrelated socket and
    /// dropped, with nothing logged on either side. This test stands in for
    /// that other process — a reuse-flagged bind that succeeds anywhere in the
    /// bundle is the defect.
    #[tokio::test]
    async fn an_ephemeral_bundle_owns_its_port_on_every_nic() {
        let map = IfaceMap::new().expect("iface map");
        let every: Vec<Ipv4Addr> = map.all().iter().map(|i| i.ip).collect();
        // A BSD kernel lets a socket with the reuse flags bind one address
        // beside anybody's wildcard, and has no option against it.
        let of_wildcard = if cfg!(any(target_os = "linux", windows)) {
            every.clone()
        } else {
            vec![Ipv4Addr::UNSPECIFIED]
        };
        let wildcard = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, false);
        let bundle = same_port_bundle(PortUse::Exclusive, false);
        for (sock, ips) in [(wildcard, of_wildcard), (bundle, every)] {
            let sock = sock.expect("bind");
            let port = sock.local_addrs()[0].port();
            for ip in ips {
                let intruder =
                    Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
                intruder.set_reuse_address(true).expect("reuse addr");
                #[cfg(unix)]
                intruder.set_reuse_port(true).expect("reuse port");
                let addr: SocketAddr = SocketAddr::V4(SocketAddrV4::new(ip, port));
                assert!(
                    intruder.bind(&addr.into()).is_err(),
                    "a stranger's fanout socket joined this bundle's port {port} on {ip}: \
                     the bundle does not own it, and the kernel will split its \
                     SEARCH replies between the two"
                );
            }
        }
    }

    /// The invariant the retry ladder exists to preserve: one socket per
    /// selected NIC. A bundle short of a NIC searches on fewer interfaces than
    /// the caller believes, so a server reachable only on the missing one is
    /// never found — and the operation expires against whatever timeout
    /// surrounds it rather than reporting a bind problem.
    #[tokio::test]
    async fn a_bundle_binds_one_socket_per_selected_nic() {
        let map = IfaceMap::new().expect("iface map");
        let expected = select_ifaces(&map, None).len();
        let sock = same_port_bundle(PortUse::Exclusive, false).expect("bind same-port");
        let covered = sock.ifaces().iter().filter(|n| !n.rx_only_bcast).count();
        assert_eq!(
            covered, expected,
            "bundle covers {covered} of {expected} NICs"
        );
    }

    #[tokio::test]
    async fn the_same_port_bundle_uses_one_port_across_nics() {
        let sock = same_port_bundle(PortUse::Exclusive, false).expect("bind same-port");
        let ports: Vec<u16> = sock
            .ifaces()
            .iter()
            .filter_map(|n| n.sock.local_addr().ok().map(|sa| sa.port()))
            .collect();
        assert!(!ports.is_empty(), "at least one bound port");
        // Every per-NIC socket shares the same port.
        let first = ports[0];
        for p in &ports {
            assert_eq!(*p, first, "all NIC sockets must share one port");
        }
        assert!(first != 0, "ephemeral port must be non-zero");
    }

    #[tokio::test]
    async fn bind_on_interfaces_loopback_only_binds_no_other_nic() {
        // EPICS_PVA*_INTF_ADDR_LIST=127.0.0.1 must restrict the bundle
        // to loopback — no non-loopback NIC may be bound.
        let sock =
            AsyncUdpV4::bind_on_interfaces(&[Ipv4Addr::LOCALHOST], 0, PortUse::Exclusive, true)
                .expect("loopback-only bind");
        assert!(
            sock.ifaces().iter().all(|n| n.is_loopback),
            "loopback-only interface list bound a non-loopback NIC: {:?}",
            sock.ifaces().iter().map(|n| n.iface_ip).collect::<Vec<_>>()
        );
        assert!(
            sock.local_addrs().iter().all(|a| a.ip().is_loopback()),
            "loopback-only interface list produced a non-loopback bind addr"
        );
    }

    #[tokio::test]
    async fn bind_ephemeral_same_port_on_interfaces_loopback_only() {
        // Client active-search socket constrained to loopback: one
        // socket, loopback only, no non-loopback egress interface.
        let sock = AsyncUdpV4::bind_ephemeral_same_port_on_interfaces(
            &[Ipv4Addr::LOCALHOST],
            PortUse::Exclusive,
            true,
        )
        .expect("loopback-only ephemeral bind");
        assert!(
            sock.ifaces().iter().all(|n| n.is_loopback),
            "loopback-only search socket bound a non-loopback NIC: {:?}",
            sock.ifaces().iter().map(|n| n.iface_ip).collect::<Vec<_>>()
        );
        let addrs = sock.local_addrs();
        assert!(!addrs.is_empty(), "must bind at least the loopback socket");
        assert!(
            addrs.iter().all(|a| a.ip().is_loopback()),
            "loopback-only search socket produced a non-loopback bind addr"
        );
    }

    #[tokio::test]
    async fn send_via_unknown_iface_returns_addr_not_available() {
        let sock = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("bind");
        let bogus = Ipv4Addr::new(203, 0, 113, 99);
        let dest = SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 9999));
        let err = sock
            .send_via(b"x", dest, bogus)
            .await
            .expect_err("unknown iface must fail");
        assert_eq!(err.kind(), io::ErrorKind::AddrNotAvailable);
    }

    /// A fixed bundle, then an ephemeral one.
    fn both_shapes() -> [AsyncUdpV4; 2] {
        [
            AsyncUdpV4::bind(0, PortUse::Exclusive, true).expect("fixed"),
            AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).expect("ephemeral"),
        ]
    }

    #[tokio::test]
    async fn send_multicast_v4_unknown_iface_returns_addr_not_available() {
        let bogus = Ipv4Addr::new(203, 0, 113, 99);
        let group = SocketAddrV4::new(Ipv4Addr::new(239, 1, 2, 3), 9999);
        for sock in both_shapes() {
            let err = sock
                .send_multicast_v4(b"x", group, 1, bogus)
                .await
                .expect_err("unknown iface must fail");
            assert_eq!(err.kind(), io::ErrorKind::AddrNotAvailable);
        }
    }

    /// A named `@iface` sends once, from that interface's socket, with the
    /// endpoint's TTL and `IP_MULTICAST_IF` left on it.
    #[tokio::test]
    async fn send_multicast_v4_named_iface_sends_once_from_it() {
        let rx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();
        let group = Ipv4Addr::new(224, 0, 9, 42);
        rx.join_multicast_v4(&group, &Ipv4Addr::LOCALHOST).unwrap();
        rx.set_read_timeout(Some(std::time::Duration::from_secs(2)))
            .unwrap();
        let dest = SocketAddrV4::new(group, rx.local_addr().unwrap().port());

        for sock in both_shapes() {
            let n = sock
                .send_multicast_v4(b"m", dest, 5, Ipv4Addr::LOCALHOST)
                .await
                .unwrap();
            assert_eq!(n, 1);
            let nic = sock.pick_nic(Ipv4Addr::LOCALHOST).unwrap();
            let s = socket2::SockRef::from(&*nic.sock);
            assert_eq!(s.multicast_ttl_v4().unwrap(), 5);
            assert_eq!(s.multicast_if_v4().unwrap(), Ipv4Addr::LOCALHOST);

            let mut buf = [0u8; 8];
            let (n, from) = rx.recv_from(&mut buf).unwrap();
            assert_eq!(&buf[..n], b"m");
            assert_eq!(from, (Ipv4Addr::LOCALHOST, nic_port(nic)).into());
            // macOS delivers on loopback after the send returned, in order.
            rx.send_to(b"end", (Ipv4Addr::LOCALHOST, dest.port()))
                .unwrap();
            let n = rx.recv(&mut buf).unwrap();
            assert_eq!(&buf[..n], b"end", "exactly one datagram");
        }
    }

    #[tokio::test]
    async fn pick_nic_loopback() {
        // `bind` ends up calling `tokio::net::UdpSocket::from_std`, which
        // requires a Tokio runtime — hence #[tokio::test].
        let sock = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("bind");
        let nic = sock.pick_nic(Ipv4Addr::LOCALHOST).expect("pick");
        assert!(nic.is_loopback || nic.iface_ip.is_loopback());
    }

    #[test]
    fn subnet_contains_basic() {
        let ip = Ipv4Addr::new(10, 0, 0, 5);
        let mask = Ipv4Addr::new(255, 255, 255, 0);
        assert!(subnet_contains(ip, mask, Ipv4Addr::new(10, 0, 0, 99)));
        assert!(!subnet_contains(ip, mask, Ipv4Addr::new(10, 0, 1, 1)));
        // Zero mask must NOT match (would otherwise let any dest map
        // to any iface, defeating routing decisions).
        assert!(!subnet_contains(
            Ipv4Addr::UNSPECIFIED,
            Ipv4Addr::UNSPECIFIED,
            Ipv4Addr::new(8, 8, 8, 8)
        ));
    }

    /// L3 C-parity: a `0.0.0.0` netmask identifies a default-route
    /// interface — `subnet_contains` rejects it (so it never shadows a
    /// specific subnet) but `is_default_route` flags it for the
    /// `pick_nic` fallback pass.
    #[test]
    fn default_route_iface_is_recognised() {
        assert!(is_default_route(Ipv4Addr::UNSPECIFIED));
        assert!(!is_default_route(Ipv4Addr::new(255, 255, 255, 0)));
        assert!(!is_default_route(Ipv4Addr::new(255, 0, 0, 0)));
    }

    /// pvxs `a064677e3625` parity: `enable_so_rxq_ovfl` must be a
    /// no-op success on every platform — Linux opts the kernel into
    /// the SO_RXQ_OVFL counter, non-Linux returns Ok with no
    /// behaviour change.
    #[tokio::test]
    async fn enable_so_rxq_ovfl_is_no_op_success_off_linux() {
        let sock = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("bind");
        sock.enable_so_rxq_ovfl()
            .expect("enable_so_rxq_ovfl must succeed on every platform");
    }

    fn nic_port(nic: &NicSocket) -> u16 {
        nic.sock.local_addr().unwrap().port()
    }

    /// An interface table of `127/8` addresses posing as external NICs, for
    /// this thread. Linux has every one of them; other hosts only `127.0.0.1`.
    #[cfg(target_os = "linux")]
    fn set_nics(last_octets: &[u8]) {
        let nic = |&o: &u8| IfaceInfo {
            index: u32::from(o),
            name: format!("nic{o}"),
            ip: Ipv4Addr::new(127, 0, 0, o),
            netmask: Ipv4Addr::BROADCAST,
            broadcast: None,
            up_non_loopback: true,
        };
        let table = last_octets.iter().map(nic).collect();
        crate::net::iface_map::TEST_IFACES.set(Some(table));
    }

    #[cfg(target_os = "linux")]
    impl AsyncUdpV4 {
        /// As if the last look at the interfaces were [`IFACE_RECHECK`] old.
        fn age_interfaces(&self) {
            let mut state = self.senders.as_ref().unwrap().state.lock();
            state.read_at = Instant::now().checked_sub(IFACE_RECHECK).unwrap();
        }
    }

    /// A loopback socket to send to, and its address.
    #[cfg(target_os = "linux")]
    fn peer() -> (std::net::UdpSocket, SocketAddr) {
        let peer = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        peer.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let addr = peer.local_addr().unwrap();
        (peer, addr)
    }

    #[cfg(target_os = "linux")]
    fn source_seen_by(peer: &std::net::UdpSocket) -> SocketAddr {
        peer.recv_from(&mut [0u8; 8])
            .expect("the peer's datagram")
            .1
    }

    #[cfg(target_os = "linux")]
    fn last_octet(addr: SocketAddr) -> u8 {
        match addr {
            SocketAddr::V4(a) => a.ip().octets()[3],
            SocketAddr::V6(a) => panic!("{a}"),
        }
    }

    /// A unicast leaves with the address the routing table picks for its
    /// destination, not that of a NIC whose subnet the destination is not in,
    /// which the peer may have no route to; the reply comes back to it.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn an_ephemeral_unicast_leaves_from_the_routed_source() {
        set_nics(&[2]);
        let sock = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).unwrap();
        let (peer, addr) = peer();
        sock.send_to(b"q", addr).await.unwrap();
        let src = source_seen_by(&peer);
        let port = sock.local_addrs()[0].port();
        assert_eq!(src, (Ipv4Addr::LOCALHOST, port).into());

        peer.send_to(b"a", src).unwrap();
        let mut buf = [0u8; 8];
        let meta = tokio::time::timeout(fact_budget::FACT_BUDGET, sock.recv_with_meta(&mut buf))
            .await
            .expect("the reply")
            .unwrap();
        assert_eq!((&buf[..meta.n], meta.src), (&b"a"[..], addr));
        assert_eq!(meta.dst_ip, Some(Ipv4Addr::LOCALHOST));
    }

    /// A fixed bundle has no wildcard, so it asks the routing table which of
    /// its NICs an off-subnet destination leaves from.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_fixed_bundle_picks_the_routed_nic_for_an_off_subnet_destination() {
        set_nics(&[2, 1]);
        let sock = AsyncUdpV4::bind(0, PortUse::Exclusive, true).unwrap();
        let nic = sock.pick_nic(Ipv4Addr::new(127, 0, 0, 9)).unwrap();
        assert_eq!(nic.iface_ip, Ipv4Addr::LOCALHOST);
    }

    /// The fanout sockets are the NICs of the last look: the same set until
    /// that look is old enough, then the new one, and a receive already
    /// waiting takes what arrives on the new socket.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_fanout_follows_the_interfaces() {
        set_nics(&[2]);
        let sock = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).unwrap();
        let sock = Arc::new(sock);
        let (peer, addr) = peer();
        sock.fanout_to(b"q", addr).await.unwrap();
        assert_eq!(last_octet(source_seen_by(&peer)), 2);

        let receiver = sock.clone();
        let waiting = tokio::spawn(async move { receiver.recv_with_meta(&mut [0u8; 8]).await });
        // One turn of this thread's runtime polls the receive to its wait.
        tokio::task::yield_now().await;

        set_nics(&[3]);
        sock.fanout_to(b"q", addr).await.unwrap();
        assert_eq!(last_octet(source_seen_by(&peer)), 2, "looked too early");

        sock.age_interfaces();
        assert_eq!(sock.fanout_to(b"q", addr).await.unwrap(), 1);
        let src = source_seen_by(&peer);
        assert_eq!(last_octet(src), 3);

        peer.send_to(b"a", src).unwrap();
        let meta = tokio::time::timeout(fact_budget::FACT_BUDGET, waiting)
            .await
            .expect("the reply on a socket bound after the receive began")
            .unwrap()
            .unwrap();
        assert_eq!(
            (meta.src, meta.iface_ip),
            (addr, Ipv4Addr::new(127, 0, 0, 3))
        );
    }

    /// An unchanged NIC keeps its socket, so the replies to a SEARCH already
    /// sent from it still arrive.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_nic_that_stays_keeps_its_fanout_socket() {
        set_nics(&[2]);
        let sock = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).unwrap();
        let (peer, addr) = peer();
        sock.fanout_to(b"q", addr).await.unwrap();
        let before = source_seen_by(&peer);

        set_nics(&[3, 2]);
        sock.age_interfaces();
        assert_eq!(sock.fanout_to(b"q", addr).await.unwrap(), 2);
        let sources = [source_seen_by(&peer), source_seen_by(&peer)];
        assert!(sources.contains(&before), "{sources:?} lost {before}");

        peer.send_to(b"a", before).unwrap();
        let mut buf = [0u8; 8];
        let (meta, _) = sock.recv_queued_with_drops(&mut buf).unwrap();
        assert_eq!(meta.src, addr);
    }

    /// A host with no external NIC yet gets a socket that sends unicasts,
    /// and whose later NICs carry the options set before they existed.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_bundle_made_before_any_nic_is_up_gains_them_with_its_options() {
        set_nics(&[]);
        let sock = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).unwrap();
        sock.set_multicast_ttl_v4(7).unwrap();
        sock.set_recv_buffer_size(50_000).unwrap();
        let (peer, addr) = peer();
        assert!(sock.fanout_to(b"q", addr).await.is_err());
        sock.send_to(b"q", addr).await.unwrap();
        assert_eq!(last_octet(source_seen_by(&peer)), 1);

        set_nics(&[2]);
        sock.age_interfaces();
        assert_eq!(sock.fanout_to(b"q", addr).await.unwrap(), 1);
        let nic = sock.per_nic()[0].clone();
        let opts = socket2::SockRef::from(&*nic.sock);
        assert_eq!(opts.multicast_ttl_v4().unwrap(), 7);
        assert_eq!(opts.recv_buffer_size().unwrap(), 2 * 50_000);
    }

    /// A NIC whose address does not bind is left out of the fanout, not the
    /// end of the bundle.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_nic_that_does_not_bind_is_left_out_of_the_fanout() {
        set_nics(&[2, 3]);
        crate::net::iface_map::TEST_IFACES.with_borrow_mut(|table| {
            table.as_mut().unwrap()[0].ip = Ipv4Addr::new(203, 0, 113, 99);
        });
        let sock = AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true).unwrap();
        let (peer, addr) = peer();
        assert_eq!(sock.fanout_to(b"q", addr).await.unwrap(), 1);
        assert_eq!(last_octet(source_seen_by(&peer)), 3);
    }

    /// A loopback socket labelled with `ifindex`, for a hand-built bundle.
    fn lo_nic(ifindex: u32) -> NicSocket {
        let std_sock = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind");
        std_sock.set_nonblocking(true).expect("nonblocking");
        NicSocket {
            sock: Arc::new(UdpSocket::from_std(std_sock).expect("from_std")),
            iface_ip: Ipv4Addr::LOCALHOST,
            ifindex,
            netmask: Ipv4Addr::new(255, 0, 0, 0),
            broadcast: None,
            is_loopback: true,
            rx_only_bcast: false,
        }
    }

    /// A datagram on a socket other than the first is read into the
    /// caller's buffer and reported with that socket's NIC.
    #[tokio::test]
    async fn recv_with_meta_with_drops_reads_a_later_socket() {
        let bundle = AsyncUdpV4::from_sockets(vec![lo_nic(7), lo_nic(9)]);
        let dest = bundle.sockets[1].sock.local_addr().unwrap();
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        client.send_to(b"second", dest).unwrap();
        let mut buf = [0u8; 64];
        let (meta, _) = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            bundle.recv_with_meta_with_drops(&mut buf),
        )
        .await
        .expect("recv timeout")
        .expect("recv ok");
        assert_eq!(&buf[..meta.n], b"second");
        assert_eq!(meta.ifindex, Some(9));
        assert_eq!(meta.src, client.local_addr().unwrap());
    }

    /// Two tasks receiving on one bundle at once each get a datagram.
    /// `poll_recv_ready` keeps one waker per socket, so without
    /// `rx_gate` the second receiver's registration hides the first.
    #[tokio::test]
    async fn concurrent_receivers_each_get_a_datagram() {
        let bundle = Arc::new(AsyncUdpV4::from_sockets(vec![lo_nic(1), lo_nic(2)]));
        let dest = bundle.sockets[1].sock.local_addr().unwrap();
        // No timer inside the task: a timeout there would re-poll the
        // receive when it fires and hide a lost wakeup.
        let receiver = |b: Arc<AsyncUdpV4>| {
            let (parked_tx, parked_rx) = tokio::sync::oneshot::channel();
            let task = tokio::spawn(async move {
                let mut buf = [0u8; 64];
                let mut parked = Some(parked_tx);
                let n = {
                    let mut recv = std::pin::pin!(b.recv_with_meta(&mut buf));
                    std::future::poll_fn(|cx| {
                        let r = recv.as_mut().poll(cx);
                        if r.is_pending()
                            && let Some(p) = parked.take()
                        {
                            let _ = p.send(());
                        }
                        r
                    })
                    .await
                    .expect("recv ok")
                    .n
                };
                buf[..n].to_vec()
            });
            (task, parked_rx)
        };
        let ((a, a_parked), (b, b_parked)) = (receiver(bundle.clone()), receiver(bundle.clone()));
        // Both receivers wait before anything arrives.
        for parked in [a_parked, b_parked] {
            tokio::time::timeout(fact_budget::FACT_BUDGET, parked)
                .await
                .expect("a receiver never parked")
                .expect("a receiver ended before it parked");
        }
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        client.send_to(b"one", dest).unwrap();
        client.send_to(b"two", dest).unwrap();
        let wait = |h| tokio::time::timeout(fact_budget::FACT_BUDGET, h);
        let mut got =
            [wait(a).await, wait(b).await].map(|r| r.expect("a receiver was never woken").unwrap());
        got.sort();
        assert_eq!(got, [b"one".to_vec(), b"two".to_vec()]);
    }

    /// Multi-NIC variant: `recv_with_meta_with_drops` must round-trip
    /// `RecvMeta` (n / src / iface_ip) identically to the no-drops
    /// `recv_with_meta` and report `drop_count = 0` under normal load.
    #[tokio::test]
    async fn recv_with_meta_with_drops_returns_zero_under_normal_load() {
        let server = AsyncUdpV4::bind(0, PortUse::Exclusive, false).expect("server bind");
        server.enable_so_rxq_ovfl().expect("enable counter");
        // Send to the server's LOOPBACK socket specifically. `bind(0,..)`
        // binds one socket per NIC on independent ephemeral ports, and the
        // loopback socket is not guaranteed to be index 0 — NIC enumeration
        // order differs across platforms (it is last on Windows), so a send
        // to `sockets[0]`'s port over 127.0.0.1 would never arrive there and
        // the recv timed out. Select by `is_loopback`, as `loopback_send_and_recv`.
        let dest = server
            .ifaces()
            .iter()
            .find(|n| n.is_loopback)
            .map(|n| n.sock.local_addr().unwrap())
            .expect("loopback NIC must exist");

        let client = tokio::net::UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("client bind");
        let payload = b"meta-with-drops-payload";
        client.send_to(payload, dest).await.expect("send");

        let mut buf = [0u8; 64];
        let (meta, drops) = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            server.recv_with_meta_with_drops(&mut buf),
        )
        .await
        .expect("recv timeout")
        .expect("recv ok");
        assert_eq!(meta.n, payload.len(), "byte count must match");
        assert_eq!(&buf[..meta.n], payload, "payload must round-trip");
        assert!(meta.iface_ip.is_loopback(), "loopback recv path expected");
        assert_eq!(drops, 0, "freshly-bound socket must report 0 drops");
    }

    /// `recv_from_with_drop_count` returns `drop_count = 0` on a
    /// freshly-bound socket whose receive buffer never overflowed.
    /// The src/n payload must round-trip through the recvmsg path
    /// identically to `recv_from`.
    #[tokio::test]
    async fn recv_from_with_drop_count_returns_zero_under_normal_load() {
        // `recv_from_with_drop_count` reads `sockets.first()` only — its
        // documented single-binding contract. Bind a single loopback socket
        // so the socket the method reads IS the one we send to on every
        // platform. Multi-NIC `bind()` places the loopback at an
        // enumeration-order-dependent index (first on Linux/macOS, not first
        // on Windows); sending to the loopback NIC while the method reads
        // `sockets[0]` would then never deliver off those platforms. (The
        // fan-in `recv_with_meta_with_drops` sibling can send to loopback
        // because it receives across all sockets.)
        let server = AsyncUdpV4::bind_single(Ipv4Addr::LOCALHOST, 0, PortUse::Exclusive, false)
            .expect("server bind");
        server.enable_so_rxq_ovfl().expect("enable counter");
        let dest = server.ifaces()[0].sock.local_addr().expect("loopback addr");

        let client = tokio::net::UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("client bind");
        let payload = b"hello-rxq-ovfl";
        client.send_to(payload, dest).await.expect("send");

        let mut buf = [0u8; 64];
        let (n, src, drops) = tokio::time::timeout(
            fact_budget::FACT_BUDGET,
            server.recv_from_with_drop_count(&mut buf),
        )
        .await
        .expect("recv timeout")
        .expect("recv ok");
        assert_eq!(n, payload.len(), "byte count must match");
        assert_eq!(&buf[..n], payload, "payload must round-trip");
        assert!(
            src.port() != 0,
            "src port must be the client's ephemeral port, got {src:?}"
        );
        assert_eq!(
            drops, 0,
            "freshly-bound socket must report 0 drops; got {drops}"
        );
    }

    /// The interfaces of this thread while it lives: `PORT_NIC`, on which an
    /// ephemeral bundle picks its port, then `FIRST` and `SECOND` in one
    /// subnet, as `ip addr add` twice on one NIC gives.
    #[cfg(target_os = "linux")]
    struct SharedSubnet {
        /// The port of each attempt to bind the shared broadcast address.
        tries: std::rc::Rc<std::cell::RefCell<Vec<u16>>>,
    }

    #[cfg(target_os = "linux")]
    impl SharedSubnet {
        const PORT_NIC: Ipv4Addr = Ipv4Addr::new(198, 51, 100, 1);
        const FIRST: Ipv4Addr = Ipv4Addr::new(203, 0, 113, 5);
        const SECOND: Ipv4Addr = Ipv4Addr::new(203, 0, 113, 6);
        const BCAST: Ipv4Addr = Ipv4Addr::new(203, 0, 113, 255);
        const NICS: [Ipv4Addr; 3] = [Self::PORT_NIC, Self::FIRST, Self::SECOND];

        /// `binds` says of each bind, by its address, whether the host has
        /// that address.
        fn new(mut binds: impl FnMut(Ipv4Addr) -> bool + 'static) -> Self {
            let nic = |ip: Ipv4Addr| IfaceInfo {
                index: 2,
                name: "d0".to_string(),
                ip,
                netmask: Ipv4Addr::new(255, 255, 255, 0),
                broadcast: Some(Ipv4Addr::from(u32::from(ip) | 0xff)),
                up_non_loopback: true,
            };
            crate::net::iface_map::TEST_IFACES.set(Some(Self::NICS.map(nic).to_vec()));
            let tries = std::rc::Rc::new(std::cell::RefCell::new(Vec::new()));
            let log = tries.clone();
            BEFORE_BIND.set(Some(Box::new(move |sock, ip, port, _| {
                if ip == Self::BCAST {
                    log.borrow_mut().push(port);
                }
                sock.set_freebind(binds(ip)).expect("IP_FREEBIND");
            })));
            Self { tries }
        }

        /// The NICs `bundle` has a socket on the shared broadcast address for.
        fn owners(bundle: &AsyncUdpV4) -> Vec<Ipv4Addr> {
            let on_bcast = |n: &&NicSocket| n.sock.local_addr().unwrap().ip() == Self::BCAST;
            bundle
                .ifaces()
                .iter()
                .filter(on_bcast)
                .map(|n| n.iface_ip)
                .collect()
        }

        fn ephemeral() -> AsyncUdpV4 {
            AsyncUdpV4::bind_ephemeral_same_port_on_interfaces(
                &Self::NICS,
                PortUse::Exclusive,
                true,
            )
            .expect("bundle")
        }
    }

    #[cfg(target_os = "linux")]
    impl Drop for SharedSubnet {
        fn drop(&mut self) {
            BEFORE_BIND.take();
            crate::net::iface_map::TEST_IFACES.take();
        }
    }

    // RTEMS-EXEC-MODEL-ALLOW(4): the shared-broadcast tests, for the reason at
    // the head of this file.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_shared_broadcast_passes_on_when_the_first_address_does_not_bind() {
        let _nics = SharedSubnet::new(|ip| ip != SharedSubnet::FIRST);
        let bundle = SharedSubnet::ephemeral();
        assert_eq!(SharedSubnet::owners(&bundle), [SharedSubnet::SECOND]);
    }

    /// The bundle then lacks nothing, so it keeps its port.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_shared_broadcast_passes_on_when_its_first_bind_fails() {
        let mut refused = false;
        let nics = SharedSubnet::new(move |ip| {
            ip != SharedSubnet::BCAST || std::mem::replace(&mut refused, true)
        });
        let bundle = SharedSubnet::ephemeral();
        assert_eq!(SharedSubnet::owners(&bundle), [SharedSubnet::SECOND]);
        let port = bundle.local_addrs()[0].port();
        assert_eq!(*nics.tries.borrow(), [port, port]);
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_shared_broadcast_is_bound_once_by_every_constructor() {
        let nics = SharedSubnet::new(|_| true);
        let once = |bundle: AsyncUdpV4| {
            assert_eq!(SharedSubnet::owners(&bundle), [SharedSubnet::FIRST]);
            assert_eq!(nics.tries.take(), [bundle.local_addrs()[0].port()]);
        };
        let (_holder, port) = crate::net::fanout::held_fanout_port();
        once(AsyncUdpV4::bind(port, PortUse::Shared, true).expect("bind"));
        once(
            AsyncUdpV4::bind_on_interfaces(&SharedSubnet::NICS, port, PortUse::Shared, true)
                .expect("bind_on_interfaces"),
        );
        once(SharedSubnet::ephemeral());
    }

    /// A /32 whose address is another NIC's broadcast address: neither one's
    /// socket there stands in for the other's, whichever is bound first.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_nic_and_the_broadcast_at_its_address_need_a_socket_each() {
        let nics = SharedSubnet::new(|_| true);
        crate::net::iface_map::TEST_IFACES.with_borrow_mut(|ifaces| {
            let last = ifaces.as_mut().unwrap().last_mut().unwrap();
            (last.ip, last.netmask) = (SharedSubnet::BCAST, Ipv4Addr::BROADCAST);
        });
        let (_holder, port) = crate::net::fanout::held_fanout_port();
        for owners in [
            [SharedSubnet::FIRST, SharedSubnet::BCAST],
            [SharedSubnet::BCAST, SharedSubnet::FIRST],
        ] {
            let only = [SharedSubnet::PORT_NIC, owners[0], owners[1]];
            let shared = AsyncUdpV4::bind_on_interfaces(&only, port, PortUse::Shared, true);
            assert_eq!(SharedSubnet::owners(&shared.expect("shared")), owners);
            nics.tries.take();
            AsyncUdpV4::bind_ephemeral_same_port_on_interfaces(&only, PortUse::Exclusive, true)
                .expect("exclusive");
            // Only one of the two can bind, so no attempt is complete.
            assert_eq!(nics.tries.take().len(), 2 * AsyncUdpV4::BUNDLE_ATTEMPTS);
        }
    }

    /// A socket whose read fails is passed over for the rest: a datagram
    /// queued on a later socket is read past an ICMP error on an earlier one,
    /// and the error comes back only when no socket has a datagram.
    // RTEMS-EXEC-MODEL-ALLOW(1): does not build under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`, where `net::async_udp_v4` is
    // compiled out (`#[cfg(tokio_backend)]`); its sockets need tokio's reactor.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn recv_queued_with_drops_reads_past_a_failing_socket() {
        use crate::runtime::socket::{Readiness, poll_ready};
        let bundle = AsyncUdpV4::from_sockets(vec![lo_nic(1), lo_nic(2)]);
        let (failing, later) = (&*bundle.sockets[0].sock, &*bundle.sockets[1].sock);
        let ready = |sock: &UdpSocket| {
            poll_ready(sock, Readiness::Readable, Some(fact_budget::FACT_BUDGET)).unwrap()
        };
        // In the IANA dynamic range outside `ip_local_port_range` and free
        // when bound here, so no `bind(0)` is handed the number before the
        // send; a test that draws its numbers there (named_port does) still
        // can. With nothing free there, or no range to read, the kernel's
        // pick.
        fn bound_for_nobody() -> std::net::UdpSocket {
            use std::hash::BuildHasher;
            const RANGE: &str = "/proc/sys/net/ipv4/ip_local_port_range";
            let range = std::fs::read_to_string(RANGE).ok().and_then(|text| {
                let fields: Result<Vec<u16>, _> = text.split_whitespace().map(str::parse).collect();
                match fields.as_deref() {
                    Ok(&[lo, hi]) if lo <= hi => Some(lo..=hi),
                    _ => None,
                }
            });
            let mut outside: Vec<u16> = match range {
                Some(range) => (49152..=u16::MAX).filter(|p| !range.contains(p)).collect(),
                None => Vec::new(),
            };
            let hash = std::collections::hash_map::RandomState::new().hash_one(());
            let start = hash % outside.len().max(1) as u64;
            outside.rotate_left(start as usize);
            outside
                .into_iter()
                .find_map(
                    |p| match std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, p)) {
                        Ok(sock) => Some(sock),
                        Err(e) if e.kind() == std::io::ErrorKind::AddrInUse => None,
                        Err(e) => panic!("bind 127.0.0.1:{p}: {e}"),
                    },
                )
                .unwrap_or_else(|| std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap())
        }
        let refused = || async {
            let nobody = bound_for_nobody();
            failing.connect(nobody.local_addr().unwrap()).await.unwrap();
            drop(nobody);
            failing.send(b"to nobody").await.unwrap();
            assert!(ready(failing), "no ICMP error came back");
        };
        let mut buf = [0u8; 64];

        refused().await;
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        client
            .send_to(b"reply", later.local_addr().unwrap())
            .unwrap();
        assert!(ready(later), "the reply never arrived");
        let (meta, _) = bundle
            .recv_queued_with_drops(&mut buf)
            .expect("the later socket's datagram");
        assert_eq!((&buf[..meta.n], meta.ifindex), (&b"reply"[..], Some(2)));

        refused().await;
        let kind = |r: io::Result<(RecvMeta, u32)>| r.map(|_| ()).unwrap_err().kind();
        assert_eq!(
            kind(bundle.recv_queued_with_drops(&mut buf)),
            io::ErrorKind::ConnectionRefused
        );
        assert_eq!(
            kind(bundle.recv_queued_with_drops(&mut buf)),
            io::ErrorKind::WouldBlock
        );
    }
}
