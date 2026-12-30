//! The client's UDP SEARCH socket, on **every** target.
//!
//! One type, two implementations, chosen by whether a tokio reactor exists:
//!
//! * `tokio_backend` — `AsyncUdpV4` (`super::async_udp_v4`): one wildcard
//!   socket for unicasts, plus a sender per NIC for `255.255.255.255` and
//!   multicast, with `IP_PKTINFO` receive metadata.
//! * `exec_backend` — **one wildcard socket** plus a receive pump thread.
//!
//! Both have libca's single datagram socket on `INADDR_ANY:0`
//! (`udpiiu.cpp:174`), so the routing table picks each unicast's source
//! address, and one port that every reply comes back to. The embedded targets
//! have neither `tokio::net` nor `socket2`; there, a `255.255.255.255` fanout
//! goes to every subnet's broadcast address instead
//! ([`super::iface_v4::broadcast_addrs`]), the list C's
//! `osiSockDiscoverBroadcastAddresses` builds.
//!
//! # Why the exec arm needs a thread
//!
//! There is no reactor to register the socket with: `runtime::task::spawn` runs
//! futures on a callback-pool worker, and `tokio::net::UdpSocket` panics there
//! ("there is no reactor running"). A blocking `recv_from` on a dedicated
//! thread, feeding a channel the engine's `select!` can await, is the same seam
//! the blocking CA/PVA *servers* already use for their own SEARCH responders
//! (`epics_ca_rs::server::blocking::handle_udp_search_blocking`) and the same
//! one `runtime::blocking_io` uses for TCP circuit pumps.
//!
//! Sends are **not** pumped. A UDP `send_to` either fits the socket buffer or
//! fails with `ENOBUFS`; it does not block on a peer, so it runs inline on the
//! engine's worker, exactly as the blocking server's `send_udp_reply` does.
//! One thread per search engine, and a CA client has one.

use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV4, SocketAddrV6};
use std::sync::atomic::{AtomicBool, Ordering};

use super::McastSocket;

/// One received SEARCH datagram, and what the receiving path knows about it.
///
/// The three things a client's SEARCH-receive arm reads, in one type that is
/// nameable on both backends — which is the whole reason it exists rather than
/// the callers reading `AsyncUdpV4`'s `RecvMeta` directly: `RecvMeta` is part
/// of the host-only UDP stack, and a `select!` branch cannot carry a `#[cfg]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SearchDatagram {
    /// Datagram length written into the caller's buffer. A datagram longer
    /// than the buffer is truncated, as `recvfrom(2)` truncates.
    pub n: usize,
    /// Sender address.
    pub src: SocketAddr,
    /// The bound address of the socket that received it, `0.0.0.0` for the
    /// wildcard one, and what [`Self::drops`] counts for. `None` where the
    /// platform has no drop counter to attribute.
    pub iface_ip: Option<Ipv4Addr>,
    /// The v4 address the datagram was sent to and the index of the interface
    /// it arrived on (0: not reported), when the receive path reports them
    /// (`IP_PKTINFO`, or the bound address of a NIC's own socket):
    /// pvxs's `origDest` and `dstif`, which decide a forward. `None` on the
    /// embedded targets' plain `recv_from` and on v6.
    pub pktinfo: Option<(Ipv4Addr, u32)>,
    /// The receiving socket's kernel drop counter (`SO_RXQ_OVFL`), or 0 where
    /// the platform has no such counter.
    pub drops: u32,
}

/// A client's UDP SEARCH socket.
pub struct SearchUdpSocket(sys::Sock);

impl SearchUdpSocket {
    /// Bind an ephemeral SEARCH socket.
    ///
    /// `pump_name` and `pump_priority` describe the receive thread the
    /// `exec_backend` arm creates; the host arm has no thread and ignores
    /// them. They are unconditional parameters and not `#[cfg]`-gated so that
    /// a caller states its band once, in its own C-derived terms, without a
    /// gate of its own — the CA client passes libca's `CAC-UDP`
    /// (`udpiiu.cpp:128-132`), the PVA client its own.
    pub fn bind_ephemeral(
        broadcast: bool,
        pump_name: &str,
        pump_priority: crate::runtime::task::ThreadPriority,
    ) -> io::Result<Self> {
        sys::Sock::bind_ephemeral(broadcast, pump_name, pump_priority).map(Self)
    }

    /// [`Self::bind_ephemeral`] with no receive thread: `recv` parks on
    /// `poller`, so it is the awaiting task that reads, as pvxs reads from
    /// its event loop.
    #[cfg(all(exec_backend, unix))]
    pub fn bind_ephemeral_on(
        broadcast: bool,
        poller: &std::sync::Arc<crate::runtime::readiness::Poller>,
    ) -> io::Result<Self> {
        sys::Sock::bind_ephemeral_on(broadcast, poller).map(Self)
    }

    /// `SO_RCVBUF`. Best-effort on every platform: a kernel is free to clamp.
    pub fn set_recv_buffer_size(&self, size: usize) -> io::Result<()> {
        self.0.set_recv_buffer_size(size)
    }

    /// `IP_MULTICAST_TTL` — `EPICS_CA_MCAST_TTL` (epics-base 3.16, f2a1834d).
    pub fn set_multicast_ttl_v4(&self, ttl: u32) -> io::Result<()> {
        self.0.set_multicast_ttl_v4(ttl)
    }

    /// Opt into the kernel's per-socket drop counter where one exists
    /// (`SO_RXQ_OVFL`, Linux only). Diagnostic; failure is not fatal.
    pub fn enable_so_rxq_ovfl(&self) -> io::Result<()> {
        self.0.enable_so_rxq_ovfl()
    }

    /// Every local address this socket bound: first the one whose port every
    /// reply comes to, then the host arm's fanout senders.
    pub fn local_addrs(&self) -> Vec<SocketAddr> {
        self.0.local_addrs()
    }

    /// The number every reply comes to.
    fn port(&self) -> u16 {
        self.local_addrs().first().map_or(0, |a| a.port())
    }

    /// The next SEARCH reply datagram.
    ///
    /// `BrokenPipe` means the socket's receive path has stopped, its pump
    /// thread or its poller gone, and every later call fails the same way;
    /// any other error is about one datagram.
    pub async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
        self.0.recv(buf).await
    }

    /// A reply datagram already queued, without waiting: `WouldBlock` when
    /// there is none. The host build and the exec backend's poller-bound
    /// socket (`bind_ephemeral_on`) read the socket itself, so a task that
    /// has not yielded since the datagram arrived still sees it. The exec
    /// backend's [`Self::bind_ephemeral`] socket reads its receive thread's
    /// queue, which holds a datagram only once the thread has taken it from
    /// the socket. Errors otherwise as [`Self::recv`].
    pub fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
        self.0.try_recv(buf)
    }

    /// Send one datagram to one destination.
    pub async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
        self.0.send_to(buf, dest).await
    }

    /// Send the same payload toward every eligible interface — for the
    /// limited broadcast `255.255.255.255` and for multicast groups, which a
    /// single socket would otherwise emit on one interface only.
    ///
    /// `ifaces` is the operator's egress constraint (`EPICS_PVA_INTF_ADDR_LIST`,
    /// pvxs `expandAddrList` over `Config::interfaces`); empty means every
    /// eligible interface, which is the default. It is one parameter rather
    /// than a second `fanout_on_interfaces` entry point because "which
    /// interfaces may this leave through" is one question with a default
    /// answer, and two functions let a caller ask it on one path and forget it
    /// on the other.
    ///
    /// Returns how many sends succeeded; errors only when none did.
    pub async fn fanout_to(
        &self,
        buf: &[u8],
        dest: SocketAddr,
        ifaces: &[Ipv4Addr],
    ) -> io::Result<usize> {
        self.0.fanout_to(buf, dest, ifaces).await
    }

    /// One send to a multicast group, pvxs `mcast_prep_sendto` then `sendto`
    /// (`client.cpp:1182-1194`): `ttl` and the egress `iface` of the
    /// endpoint, `0.0.0.0` leaving the choice to the routing table. An
    /// interface the system refuses is an error and nothing is sent; pvxs
    /// sends by the interface of the destination before.
    pub async fn send_multicast_v4(
        &self,
        buf: &[u8],
        dest: SocketAddrV4,
        ttl: u32,
        iface: Ipv4Addr,
    ) -> io::Result<usize> {
        self.0.send_multicast_v4(buf, dest, ttl, iface).await
    }
}

/// One datagram a [`CollectorUdpSocket`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CollectedDatagram {
    /// Bytes written into the caller's buffer; a longer datagram is
    /// truncated, as `recvfrom(2)` truncates.
    pub n: usize,
    pub src: SocketAddr,
    /// The address it was sent to: unicast, broadcast or group. `None` where
    /// the build reads no destination (the embedded targets) or the OS
    /// attached none.
    pub dest: Option<std::net::IpAddr>,
    /// The arrival interface's index, 0 when none was reported.
    pub ifindex: u32,
    /// `SO_RXQ_OVFL`'s running drop count; 0 off Linux.
    pub drops: u32,
}

/// pvxs's `UDPCollector` socket (`udp_collector.cpp:124-167`), on every
/// target and both backends: the family's wildcard on a port every collector
/// on the host shares (`SO_REUSEADDR` + `SO_REUSEPORT`, as
/// `epicsSocketEnableAddressUseForDatagramFanout`, `:136`), each datagram
/// read with its destination and arrival interface where the build has them
/// (`crate::net::udp_rx`, `:137`).
///
/// The v4 socket is also the ORIGIN_TAG channel where the build has one —
/// joined to `224.0.0.128` on loopback, its multicast sends looped back and
/// kept on the host (`:157-161`) — and receives broadcasts. It may send none,
/// `SO_BROADCAST` being off: a SEARCH names the address of its answer. The v6
/// socket is `IPV6_V6ONLY`, which pvxs leaves at the OS default: Darwin and
/// the BSDs check a v4 bind against only the first socket on the port that
/// takes v4 (`in_pcbbind`), so a dual-stack one there lets the v4 socket bind
/// beside a holder that shares nothing.
///
/// Blocking, read by its owner's thread: a receive returns `Ok(None)` once
/// [`COLLECTOR_WAKE`] passes with nothing, so the reader sees a stop, and
/// [`Self::wake`] ends a waiting receive at once.
pub struct CollectorUdpSocket {
    socket: std::net::UdpSocket,
    woken: AtomicBool,
    /// What a receive waits on beside `socket` on Windows, where no
    /// `shutdown` ends a blocked receive. A datagram to the shared port
    /// could reach another collector's socket instead.
    #[cfg(windows)]
    waker: WakeSocket,
}

/// A loopback socket connected to itself, so that only its own
/// [`Self::wake`] reaches it.
#[cfg(any(windows, test))]
struct WakeSocket(std::net::UdpSocket);

#[cfg(any(windows, test))]
impl WakeSocket {
    fn bind() -> io::Result<Self> {
        let socket = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))?;
        socket.connect(socket.local_addr()?)?;
        socket.set_nonblocking(true)?;
        Ok(Self(socket))
    }

    fn wake(&self) {
        let _ = self.0.send(&[0]);
    }

    fn drain(&self) {
        while self.0.recv(&mut [0u8; 1]).is_ok() {}
    }
}

/// A multicast membership of a [`CollectorUdpSocket`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Membership {
    V4OnIndex { group: Ipv4Addr, index: u32 },
    V4OnAddr { group: Ipv4Addr, iface: Ipv4Addr },
    V6 { group: Ipv6Addr, index: u32 },
}

impl Membership {
    pub fn group(self) -> IpAddr {
        match self {
            Self::V4OnIndex { group, .. } | Self::V4OnAddr { group, .. } => group.into(),
            Self::V6 { group, .. } => group.into(),
        }
    }

    /// The interface it is on, 0 where that is not known.
    pub fn index(self) -> u32 {
        match self {
            Self::V4OnIndex { index, .. } | Self::V6 { index, .. } => index,
            Self::V4OnAddr { .. } => 0,
        }
    }

    /// `group` on interface `index`, whose first IPv4 address is `addr`:
    /// by index where the OS takes one and there is one, else by the
    /// address; `None` where there is neither.
    pub fn v4(group: Ipv4Addr, index: u32, addr: Option<Ipv4Addr>) -> Option<Self> {
        if v4_by_index::SUPPORTED && index != 0 {
            return Some(Self::V4OnIndex { group, index });
        }
        addr.map(|iface| Self::V4OnAddr { group, iface })
    }

    /// Where the routing table puts `group` for a join that names no
    /// interface: the one of `among` that is there, else that join itself.
    pub fn routed(group: IpAddr, among: impl IntoIterator<Item = Self>) -> io::Result<Self> {
        let (any, unnamed) = match group {
            IpAddr::V4(group) => {
                let iface = Ipv4Addr::UNSPECIFIED;
                (IpAddr::V4(iface), Self::V4OnAddr { group, iface })
            }
            IpAddr::V6(group) => (
                IpAddr::V6(Ipv6Addr::UNSPECIFIED),
                Self::V6 { group, index: 0 },
            ),
        };
        // Nothing reads back where a socket joined, but it can only leave there.
        let socket = std::net::UdpSocket::bind((any, 0))?;
        unnamed.set(&socket, true)?;
        let left = among.into_iter().find(|at| at.set(&socket, false).is_ok());
        Ok(left.unwrap_or(unnamed))
    }

    /// Whether a socket that does not have it can take it.
    #[cfg(windows)]
    fn is_open(self) -> bool {
        let any = match self.group() {
            IpAddr::V4(_) => IpAddr::from(Ipv4Addr::UNSPECIFIED),
            IpAddr::V6(_) => Ipv6Addr::UNSPECIFIED.into(),
        };
        std::net::UdpSocket::bind((any, 0)).is_ok_and(|socket| self.set(&socket, true).is_ok())
    }

    fn set(self, socket: &std::net::UdpSocket, member: bool) -> io::Result<()> {
        match self {
            Self::V4OnIndex { group, index } => v4_by_index::set(socket, group, index, member),
            Self::V4OnAddr { group, iface } if member => socket.join_multicast_v4(&group, &iface),
            Self::V4OnAddr { group, iface } => socket.leave_multicast_v4(&group, &iface),
            Self::V6 { group, index } if member => socket.join_multicast_v6(&group, index),
            Self::V6 { group, index } => socket.leave_multicast_v6(&group, index),
        }
    }
}

/// [`mcast_prep_v4`](super::mcast_prep_v4) for interface `index`, which has the
/// address `iface`: by the index where the OS takes one and there is one, since
/// another interface can have that address too, else by the address.
pub fn mcast_prep_v4_on(
    sock: &impl McastSocket,
    ttl: u32,
    iface: Ipv4Addr,
    index: u32,
) -> io::Result<()> {
    if !v4_by_index::SUPPORTED || index == 0 {
        return super::mcast_prep_v4(sock, ttl, iface);
    }
    super::mcast_prep_v4(sock, ttl, Ipv4Addr::UNSPECIFIED)?;
    v4_by_index::leave_by(sock, index, iface)
}

#[cfg(any(
    target_os = "linux",
    target_os = "android",
    target_vendor = "apple",
    target_os = "freebsd",
    target_os = "openbsd"
))]
fn option<T>(
    socket: &impl std::os::fd::AsRawFd,
    level: libc::c_int,
    name: libc::c_int,
    value: &T,
) -> io::Result<()> {
    // SAFETY: `value` is live for the call and its size is the length given.
    let rc = unsafe {
        libc::setsockopt(
            socket.as_raw_fd(),
            level,
            name,
            (&raw const *value).cast(),
            std::mem::size_of::<T>() as libc::socklen_t,
        )
    };
    if rc == 0 {
        Ok(())
    } else {
        Err(io::Error::last_os_error())
    }
}

/// IPv4 multicast options that name their interface by index.
#[cfg(all(
    not(epics_embedded_target),
    any(
        target_os = "linux",
        target_os = "android",
        target_vendor = "apple",
        target_os = "freebsd",
        target_os = "dragonfly",
        target_os = "netbsd",
        target_os = "openbsd",
        windows
    )
))]
mod v4_by_index {
    use super::{Ipv4Addr, McastSocket, io};

    pub(super) const SUPPORTED: bool = true;

    /// What `socket` sends to a group leaves by interface `index`. Linux takes
    /// `source` as well, for the address it is sent from.
    #[cfg(any(
        target_os = "linux",
        target_os = "android",
        target_vendor = "apple",
        target_os = "freebsd",
        target_os = "openbsd"
    ))]
    pub(super) fn leave_by(
        socket: &impl McastSocket,
        index: u32,
        source: Ipv4Addr,
    ) -> io::Result<()> {
        let on = mreqn(Ipv4Addr::UNSPECIFIED, source, index);
        super::option(
            &socket.as_fd(),
            libc::IPPROTO_IP,
            libc::IP_MULTICAST_IF,
            &on,
        )
    }

    #[cfg(any(target_os = "dragonfly", target_os = "netbsd", windows))]
    pub(super) fn leave_by(socket: &impl McastSocket, index: u32, _: Ipv4Addr) -> io::Result<()> {
        socket2::SockRef::from(socket).set_multicast_if_v4(&Ipv4Addr::from(index))
    }

    #[cfg(any(target_os = "linux", target_os = "android", windows))]
    pub(super) fn set(
        socket: &std::net::UdpSocket,
        group: Ipv4Addr,
        index: u32,
        member: bool,
    ) -> io::Result<()> {
        let socket = socket2::SockRef::from(socket);
        let on = socket2::InterfaceIndexOrAddress::Index(index);
        if member {
            socket.join_multicast_v4_n(&group, &on)
        } else {
            socket.leave_multicast_v4_n(&group, &on)
        }
    }

    /// An interface address in `0.0.0.0/8` is an index (RFC 1724, 3.3).
    /// NetBSD has no `ip_mreqn`, and DragonFly drops the first membership of
    /// the group for one whose interface is gone.
    #[cfg(any(target_os = "dragonfly", target_os = "netbsd"))]
    pub(super) fn set(
        socket: &std::net::UdpSocket,
        group: Ipv4Addr,
        index: u32,
        member: bool,
    ) -> io::Result<()> {
        let on = Ipv4Addr::from(index);
        if member {
            socket.join_multicast_v4(&group, &on)
        } else {
            socket.leave_multicast_v4(&group, &on)
        }
    }

    /// `ip_mreqn`, which socket2 does not have for OpenBSD.
    #[cfg(target_os = "openbsd")]
    pub(super) fn set(
        socket: &std::net::UdpSocket,
        group: Ipv4Addr,
        index: u32,
        member: bool,
    ) -> io::Result<()> {
        let name = if member {
            libc::IP_ADD_MEMBERSHIP
        } else {
            libc::IP_DROP_MEMBERSHIP
        };
        let on = mreqn(group, Ipv4Addr::UNSPECIFIED, index);
        super::option(socket, libc::IPPROTO_IP, name, &on)
    }

    #[cfg(any(
        target_os = "linux",
        target_os = "android",
        target_vendor = "apple",
        target_os = "freebsd",
        target_os = "openbsd"
    ))]
    fn mreqn(group: Ipv4Addr, addr: Ipv4Addr, index: u32) -> libc::ip_mreqn {
        let in_addr = |ip: Ipv4Addr| libc::in_addr {
            s_addr: u32::from_ne_bytes(ip.octets()),
        };
        libc::ip_mreqn {
            imr_multiaddr: in_addr(group),
            imr_address: in_addr(addr),
            imr_ifindex: index as libc::c_int,
        }
    }

    /// `struct group_req`, which libc has for these systems, like the options
    /// below, only in versions later than the `0.2` asked for.
    #[cfg(any(target_vendor = "apple", target_os = "freebsd"))]
    #[cfg_attr(target_os = "freebsd", repr(C))]
    #[cfg_attr(not(target_os = "freebsd"), repr(C, packed(4)))]
    struct GroupReq {
        interface: u32,
        group: libc::sockaddr_storage,
    }

    #[cfg(any(target_vendor = "apple", target_os = "freebsd"))]
    const MCAST_JOIN_GROUP: libc::c_int = 80;
    #[cfg(any(target_vendor = "apple", target_os = "freebsd"))]
    const MCAST_LEAVE_GROUP: libc::c_int = 81;

    /// These kernels read no index in `IP_DROP_MEMBERSHIP` and end whichever
    /// membership of the group comes first; XNU reads none in
    /// `IP_ADD_MEMBERSHIP` either and joins where the group is routed.
    #[cfg(any(target_vendor = "apple", target_os = "freebsd"))]
    pub(super) fn set(
        socket: &std::net::UdpSocket,
        group: Ipv4Addr,
        index: u32,
        member: bool,
    ) -> io::Result<()> {
        let len = std::mem::size_of::<libc::sockaddr_in>();
        let addr = libc::sockaddr_in {
            sin_len: len as u8,
            sin_family: libc::AF_INET as libc::sa_family_t,
            sin_port: 0,
            sin_addr: libc::in_addr {
                s_addr: u32::from_ne_bytes(group.octets()),
            },
            sin_zero: [0; 8],
        };
        // SAFETY: integers and byte arrays, for which zero is a value.
        let mut req: GroupReq = unsafe { std::mem::zeroed() };
        req.interface = index;
        // SAFETY: a `sockaddr_storage` has room for a `sockaddr_in`.
        unsafe {
            (&raw mut req.group)
                .cast::<libc::sockaddr_in>()
                .write_unaligned(addr);
        }
        let name = if member {
            MCAST_JOIN_GROUP
        } else {
            MCAST_LEAVE_GROUP
        };
        super::option(socket, libc::IPPROTO_IP, name, &req)
    }
}

#[cfg(not(all(
    not(epics_embedded_target),
    any(
        target_os = "linux",
        target_os = "android",
        target_vendor = "apple",
        target_os = "freebsd",
        target_os = "dragonfly",
        target_os = "netbsd",
        target_os = "openbsd",
        windows
    )
)))]
mod v4_by_index {
    use super::{Ipv4Addr, McastSocket, io};

    pub(super) const SUPPORTED: bool = false;

    pub(super) fn leave_by(_: &impl McastSocket, _: u32, _: Ipv4Addr) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }

    pub(super) fn set(_: &std::net::UdpSocket, _: Ipv4Addr, _: u32, _: bool) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

/// What the interfaces take. Linux keeps the membership of an interface that
/// went on the socket, and one that comes back under the same index does not
/// know of it.
#[cfg(any(target_os = "linux", target_os = "android"))]
mod on_device {
    use super::{IpAddr, Ipv4Addr, Ipv6Addr, Membership, io, option};
    use socket2::SockAddr;
    use std::net::UdpSocket;
    use std::os::fd::AsRawFd;

    /// What `socket` has to leave before it can take `membership`, which it
    /// has, once more: that one, by its interface, if the interface no longer
    /// takes the group. `None` where the kernel does not tell.
    pub(super) fn lost(socket: &UdpSocket, membership: Membership) -> Option<Membership> {
        let group = membership.group();
        let on = match membership.index() {
            0 => {
                let host = crate::net::iface_indexes().ok()?;
                let host = host.into_iter().map(|(_, index)| index);
                having(host, |index| kept_out(socket, group, index)).ok()?
            }
            index => vec![index],
        };
        if on.is_empty() {
            return Some(membership);
        }
        let index = on.into_iter().find(|on| is_lost(socket, group, *on))?;
        Some(match group {
            IpAddr::V4(group) => Membership::V4OnIndex { group, index },
            IpAddr::V6(group) => Membership::V6 { group, index },
        })
    }

    /// The kernel hands its table out in pieces, and one that starts after a
    /// group went skips another: a group it does not name can be there. A
    /// source filter is refused for one that is not, but it is reported on
    /// the link, so the table goes first; and where a host allows no filter,
    /// two readings alike have to do.
    fn is_lost(socket: &UdpSocket, group: IpAddr, index: u32) -> bool {
        let table = listed(group).ok();
        let at = (index, in_hex(group));
        if table.as_ref().is_some_and(|table| table.contains(&at)) {
            return false;
        }
        match keep_out(socket, group, index, 1) {
            Ok(()) => {
                let _ = keep_out(socket, group, index, 0);
                false
            }
            Err(e) => match e.raw_os_error() {
                Some(libc::ESRCH | libc::ENODEV) => true,
                _ => table.is_some() && table == listed(group).ok(),
            },
        }
    }

    /// The interfaces of `host` that a socket has a group on, which
    /// `kept_out` asks it.
    pub(super) fn having(
        host: impl IntoIterator<Item = u32>,
        kept_out: impl Fn(u32) -> io::Result<u32>,
    ) -> io::Result<Vec<u32>> {
        let mut on = Vec::new();
        for index in host {
            match kept_out(index) {
                Ok(_) => on.push(index),
                Err(e) if e.kind() == io::ErrorKind::AddrNotAvailable => {}
                // Linux before 5.13, of an interface without IPv6.
                Err(e) if e.raw_os_error() == Some(libc::ENODEV) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(on)
    }

    /// The groups of `group`'s family that the interfaces take, each with its
    /// interface's index.
    fn listed(group: IpAddr) -> io::Result<Vec<(u32, String)>> {
        let table = |name| std::fs::read_to_string(format!("/proc/thread-self/net/{name}"));
        Ok(match group {
            IpAddr::V4(_) => igmp(&table("igmp")?),
            IpAddr::V6(_) => igmp6(&table("igmp6")?),
        })
    }

    /// A group as the tables have it: IPv4 as the address lies in memory.
    fn in_hex(group: IpAddr) -> String {
        match group {
            IpAddr::V4(group) => format!("{:08X}", u32::from_ne_bytes(group.octets())),
            IpAddr::V6(group) => format!("{:032x}", u128::from(group)),
        }
    }

    /// An interface has a line and each of its groups one below it.
    fn igmp(table: &str) -> Vec<(u32, String)> {
        let mut on = 0;
        let groups = table.lines().skip(1).filter_map(|line| {
            let first = line.split_whitespace().next()?;
            if line.starts_with('\t') {
                return Some((on, first.to_owned()));
            }
            on = first.parse().unwrap_or(0);
            None
        });
        groups.collect()
    }

    /// A line for each group: the interface's index and name, the group.
    fn igmp6(table: &str) -> Vec<(u32, String)> {
        let groups = table.lines().filter_map(|line| {
            let mut fields = line.split_whitespace();
            let on = fields.next()?.parse().ok()?;
            Some((on, fields.nth(1)?.to_owned()))
        });
        groups.collect()
    }

    /// `struct group_filter` with room for one source.
    #[repr(C)]
    struct GroupFilter {
        interface: u32,
        group: libc::sockaddr_storage,
        mode: u32,
        sources: u32,
        source: libc::sockaddr_storage,
    }

    /// `group` from every source, but for the first `sources` of one that no
    /// host has (RFC 5737, RFC 3849).
    fn filter(group: IpAddr, interface: u32, sources: u32) -> (libc::c_int, GroupFilter) {
        const V4: Ipv4Addr = Ipv4Addr::new(192, 0, 2, 1);
        const V6: Ipv6Addr = Ipv6Addr::new(0x2001, 0xdb8, 0, 0, 0, 0, 0, 1);
        let (level, source) = match group {
            IpAddr::V4(_) => (libc::IPPROTO_IP, V4.into()),
            IpAddr::V6(_) => (libc::IPPROTO_IPV6, V6.into()),
        };
        let storage = |ip: IpAddr| SockAddr::from(std::net::SocketAddr::from((ip, 0))).as_storage();
        let filter = GroupFilter {
            interface,
            group: storage(group),
            mode: libc::MCAST_EXCLUDE as u32,
            sources,
            source: storage(source),
        };
        (level, filter)
    }

    fn keep_out(socket: &UdpSocket, group: IpAddr, index: u32, sources: u32) -> io::Result<()> {
        let (level, filter) = filter(group, index, sources);
        option(socket, level, libc::MCAST_MSFILTER, &filter)
    }

    /// How many sources `socket` keeps out of `group` on `index`;
    /// `AddrNotAvailable` where it does not have the group there.
    pub(super) fn kept_out(socket: &UdpSocket, group: IpAddr, index: u32) -> io::Result<u32> {
        let (level, mut filter) = filter(group, index, 0);
        let mut len = std::mem::size_of::<GroupFilter>() as libc::socklen_t;
        // SAFETY: both are live for the call, and `len` is the size of `filter`.
        let rc = unsafe {
            libc::getsockopt(
                socket.as_raw_fd(),
                level,
                libc::MCAST_MSFILTER,
                (&raw mut filter).cast(),
                &mut len,
            )
        };
        if rc == 0 {
            Ok(filter.sources)
        } else {
            Err(io::Error::last_os_error())
        }
    }
}

/// The longest a [`CollectorUdpSocket`] receive waits before returning
/// `Ok(None)`.
pub const COLLECTOR_WAKE: std::time::Duration = std::time::Duration::from_millis(200);

impl CollectorUdpSocket {
    /// Whether a receive reports the address each datagram was sent to:
    /// where it does not, a socket bound to one address is what keeps out
    /// the datagrams sent to the host's others.
    pub const READS_DEST: bool = cfg!(all(not(epics_embedded_target), any(unix, windows)));

    /// Bind `0.0.0.0:port`; 0 is the kernel's pick.
    pub fn bind_v4(port: u16) -> io::Result<Self> {
        Self::bind(SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)))
    }

    /// Bind `[::]:port`. A host with no IPv6 stack fails here.
    pub fn bind_v6(port: u16) -> io::Result<Self> {
        Self::bind(SocketAddr::from((Ipv6Addr::UNSPECIFIED, port)))
    }

    /// Bind `addr`: its family's wildcard, or one address of this host,
    /// sharing the port as the wildcard does.
    pub fn bind(addr: SocketAddr) -> io::Result<Self> {
        Ok(Self {
            socket: collector::bind(addr)?,
            woken: AtomicBool::new(false),
            #[cfg(windows)]
            waker: WakeSocket::bind()?,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    /// The bytes the kernel's receive buffer holds for this socket
    /// (`SO_RCVBUF`), as the kernel reports them.
    pub fn recv_buffer_size(&self) -> io::Result<usize> {
        collector::recv_buffer_size(&self.socket)
    }

    /// `IP_ADD_MEMBERSHIP` on the interface whose address is `iface`;
    /// `0.0.0.0` lets the routing table choose, as pvxs's `INADDR_ANY` join.
    pub fn join_multicast_v4(&self, group: Ipv4Addr, iface: Ipv4Addr) -> io::Result<()> {
        self.socket.join_multicast_v4(&group, &iface)
    }

    /// `IPV6_JOIN_GROUP` on interface index `iface`, 0 for the routing
    /// table's choice.
    pub fn join_multicast_v6(&self, group: Ipv6Addr, iface: u32) -> io::Result<()> {
        self.socket.join_multicast_v6(&group, iface)
    }

    /// Take `membership`. One the socket has already is `AddrInUse`, as long
    /// as its interface takes the group. One more than a socket may have is
    /// `QuotaExceeded`, but not on Windows.
    pub fn join(&self, membership: Membership) -> io::Result<()> {
        match self.add(membership) {
            #[cfg(any(target_os = "linux", target_os = "android"))]
            Err(e) if e.kind() == io::ErrorKind::AddrInUse => {
                let Some(lost) = on_device::lost(&self.socket, membership) else {
                    return Err(e);
                };
                // The one lost can be another interface's. Each round takes a
                // membership of the group off the socket, so they end.
                self.leave(lost)?;
                self.join(membership)
            }
            // WSAEINVAL over IPv4; over IPv6 not seen yet, so both. Windows
            // gives them for a group no socket could take as well.
            #[cfg(windows)]
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::InvalidInput | io::ErrorKind::AddrNotAvailable
                ) && membership.is_open() =>
            {
                Err(io::Error::new(io::ErrorKind::AddrInUse, e))
            }
            done => done,
        }
    }

    fn add(&self, membership: Membership) -> io::Result<()> {
        let done = membership.set(&self.socket, true);
        // Linux: ENOBUFS over `igmp_max_memberships`, ENOMEM over `optmem_max`
        // (IPv6). OpenBSD has the first, FreeBSD the second, the others the third.
        #[cfg(unix)]
        let done = done.map_err(|e| match e.raw_os_error() {
            Some(libc::ENOBUFS | libc::ENOMEM | libc::ETOOMANYREFS) => {
                io::Error::new(io::ErrorKind::QuotaExceeded, e)
            }
            _ => e,
        });
        done
    }

    /// Give `membership` up. Linux does so where the interface no longer
    /// exists too, and counts it against `igmp_max_memberships` until then;
    /// macOS keeps such a one and takes it up again with the interface.
    pub fn leave(&self, membership: Membership) -> io::Result<()> {
        membership.set(&self.socket, false)
    }

    /// The next datagram, or `None` once [`COLLECTOR_WAKE`] passed without
    /// one or [`Self::wake`] ended the wait. A woken socket reads nothing
    /// more: what its shut read side returns is no datagram.
    pub fn recv(&self, buf: &mut [u8]) -> io::Result<Option<CollectedDatagram>> {
        #[cfg(windows)]
        {
            if self.woken.load(Ordering::Acquire) {
                return Ok(None);
            }
            let (readable, wake) = collector::wait(&self.socket, &self.waker.0)?;
            if self.woken.load(Ordering::Acquire) {
                return Ok(None);
            }
            if wake {
                self.waker.drain();
            }
            if !readable {
                return Ok(None);
            }
        }
        let read = collector::recv(&self.socket, buf);
        if self.woken.load(Ordering::Acquire) {
            return Ok(None);
        }
        match read {
            Ok(d) => Ok(Some(d)),
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                Ok(None)
            }
            Err(e) => Err(e),
        }
    }

    /// One datagram to `dest`. On a unix host, a send the stack would have
    /// to wait for fails with `WouldBlock` instead, as from pvxs's
    /// non-blocking collector socket, so neither the reader nor a reactor
    /// task answering from this socket is parked by it.
    pub fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
        #[cfg(all(unix, not(epics_embedded_target)))]
        {
            socket2::SockRef::from(&self.socket).send_to_with_flags(
                buf,
                &dest.into(),
                libc::MSG_DONTWAIT,
            )
        }
        #[cfg(not(all(unix, not(epics_embedded_target))))]
        {
            self.socket.send_to(buf, dest)
        }
    }

    /// The socket, for a send with options of the caller's own.
    pub fn socket(&self) -> &std::net::UdpSocket {
        &self.socket
    }

    /// End a receive waiting on this socket now, for a reader being
    /// stopped. Every later receive returns `Ok(None)` at once, so the
    /// socket is done with: it is shut for reading, or on Windows its waker
    /// holds a datagram.
    pub fn wake(&self) {
        self.woken.store(true, Ordering::Release);
        #[cfg(unix)]
        dislodge_reader(&self.socket);
        #[cfg(windows)]
        self.waker.wake();
    }
}

mod collector {
    use super::{CollectedDatagram, SocketAddr, io};

    /// A shared-port wildcard bind with the options of
    /// [`super::CollectorUdpSocket`], through `socket2`.
    #[cfg(not(epics_embedded_target))]
    pub(super) fn bind(addr: SocketAddr) -> io::Result<std::net::UdpSocket> {
        use crate::net::fanout::{PortOrigin, PortUse};
        use socket2::{Domain, Protocol, SockRef, Socket, Type};
        let v4 = addr.is_ipv4();
        let sock = Socket::new(Domain::for_address(addr), Type::DGRAM, Some(Protocol::UDP))?;
        if v4 {
            crate::net::deny_unjoined_multicast(SockRef::from(&sock));
        } else {
            sock.set_only_v6(true)?;
        }
        PortUse::Shared.bind(&sock, addr, PortOrigin::Configured)?;
        if v4 {
            crate::net::enable_loopback_mcast(SockRef::from(&sock));
        }
        let sock = std::net::UdpSocket::from(sock);
        #[cfg(any(unix, windows))]
        crate::net::udp_rx::enable(&sock, !v4)?;
        #[cfg(target_os = "linux")]
        if let Err(e) = rxq_ovfl(&sock) {
            tracing::debug!(target: "epics_base_rs::net", error = %e, "SO_RXQ_OVFL refused");
        }
        sock.set_read_timeout(Some(super::COLLECTOR_WAKE))?;
        Ok(sock)
    }

    /// The same bind in raw `libc`: `socket2` does not build for the
    /// embedded targets, which read no destination either.
    #[cfg(epics_embedded_target)]
    pub(super) fn bind(addr: SocketAddr) -> io::Result<std::net::UdpSocket> {
        use crate::net::fanout::{PortOrigin, bind_fanout};
        use std::os::fd::AsRawFd;
        let (domain, v4) = match addr {
            SocketAddr::V4(_) => (libc::AF_INET, true),
            SocketAddr::V6(_) => (libc::AF_INET6, false),
        };
        let sock = std::net::UdpSocket::from(crate::runtime::socket::os_socket(
            domain,
            libc::SOCK_DGRAM,
            libc::IPPROTO_UDP,
        )?);
        let fd = sock.as_raw_fd();
        let set = |level: libc::c_int, name: libc::c_int| -> io::Result<()> {
            let on: libc::c_int = 1;
            // SAFETY: `fd` is owned by `sock`, which outlives the call; `on`
            // is a live `c_int` and the length matches it.
            let rc = unsafe {
                libc::setsockopt(
                    fd,
                    level,
                    name,
                    std::ptr::addr_of!(on).cast(),
                    std::mem::size_of::<libc::c_int>() as libc::socklen_t,
                )
            };
            if rc != 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(())
        };
        let bind = || {
            // Zeroed rather than field-by-field: `sin_len`/`sin6_len` exist on
            // the BSD stacks and not on Linux, and all-zero is valid for both.
            // SAFETY: both are plain-old-data, fully initialised below, and
            // each length is exact.
            let rc = unsafe {
                match addr {
                    SocketAddr::V4(a) => {
                        let mut sin: libc::sockaddr_in = std::mem::zeroed();
                        sin.sin_family = libc::AF_INET as libc::sa_family_t;
                        sin.sin_port = a.port().to_be();
                        sin.sin_addr.s_addr = u32::from_ne_bytes(a.ip().octets());
                        libc::bind(
                            fd,
                            std::ptr::addr_of!(sin).cast(),
                            std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
                        )
                    }
                    SocketAddr::V6(a) => {
                        let mut sin6: libc::sockaddr_in6 = std::mem::zeroed();
                        sin6.sin6_family = libc::AF_INET6 as libc::sa_family_t;
                        sin6.sin6_port = a.port().to_be();
                        sin6.sin6_addr.s6_addr = a.ip().octets();
                        sin6.sin6_scope_id = a.scope_id();
                        libc::bind(
                            fd,
                            std::ptr::addr_of!(sin6).cast(),
                            std::mem::size_of::<libc::sockaddr_in6>() as libc::socklen_t,
                        )
                    }
                }
            };
            if rc != 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(())
        };
        if !v4 {
            set(libc::IPPROTO_IPV6, libc::IPV6_V6ONLY)?;
        }
        bind_fanout(
            addr.port(),
            PortOrigin::Configured,
            || {
                set(libc::SOL_SOCKET, libc::SO_REUSEADDR)?;
                set(libc::SOL_SOCKET, libc::SO_REUSEPORT)
            },
            bind,
        )?;
        sock.set_read_timeout(Some(super::COLLECTOR_WAKE))?;
        Ok(sock)
    }

    #[cfg(not(epics_embedded_target))]
    pub(super) fn recv_buffer_size(sock: &std::net::UdpSocket) -> io::Result<usize> {
        socket2::SockRef::from(sock).recv_buffer_size()
    }

    #[cfg(epics_embedded_target)]
    pub(super) fn recv_buffer_size(sock: &std::net::UdpSocket) -> io::Result<usize> {
        use std::os::fd::AsRawFd;
        let mut size: libc::c_int = 0;
        let mut len = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
        // SAFETY: the fd is owned by `sock`, borrowed for the call; `size`
        // and `len` outlive it and `len` is `size`'s length.
        let rc = unsafe {
            libc::getsockopt(
                sock.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RCVBUF,
                std::ptr::addr_of_mut!(size).cast(),
                &mut len,
            )
        };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        usize::try_from(size).map_err(|_| io::Error::from(io::ErrorKind::InvalidData))
    }

    #[cfg(target_os = "linux")]
    fn rxq_ovfl(sock: &std::net::UdpSocket) -> io::Result<()> {
        use std::os::fd::AsRawFd;
        let on: libc::c_int = 1;
        // SAFETY: the fd is owned by `sock`, borrowed for the call; `on`
        // outlives it.
        let rc = unsafe {
            libc::setsockopt(
                sock.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RXQ_OVFL,
                std::ptr::addr_of!(on).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    #[cfg(all(not(epics_embedded_target), any(unix, windows)))]
    pub(super) fn recv(
        sock: &std::net::UdpSocket,
        buf: &mut [u8],
    ) -> io::Result<CollectedDatagram> {
        let d = crate::net::udp_rx::recv(sock, buf)?;
        Ok(CollectedDatagram {
            n: d.len,
            src: d.src,
            dest: d.dest,
            ifindex: d.ifindex,
            drops: d.drops,
        })
    }

    /// Whether `socket` and `waker` have something to read, waiting up to
    /// [`super::COLLECTOR_WAKE`] for either.
    #[cfg(windows)]
    pub(super) fn wait(
        socket: &std::net::UdpSocket,
        waker: &std::net::UdpSocket,
    ) -> io::Result<(bool, bool)> {
        use std::os::windows::io::AsRawSocket;
        use windows_sys::Win32::Networking::WinSock::{
            POLLRDNORM, SOCKET, WSAGetLastError, WSAPOLLFD, WSAPoll,
        };
        let mut fds = [socket, waker].map(|s| WSAPOLLFD {
            fd: s.as_raw_socket() as SOCKET,
            events: POLLRDNORM,
            revents: 0,
        });
        let wait = super::COLLECTOR_WAKE.as_millis() as i32;
        // SAFETY: `fds` is two live entries, borrowed for the call; both
        // sockets outlive it.
        let rc = unsafe { WSAPoll(fds.as_mut_ptr(), fds.len() as u32, wait) };
        if rc < 0 {
            // SAFETY: no precondition.
            return Err(io::Error::from_raw_os_error(unsafe { WSAGetLastError() }));
        }
        Ok((fds[0].revents != 0, fds[1].revents != 0))
    }

    #[cfg(not(all(not(epics_embedded_target), any(unix, windows))))]
    pub(super) fn recv(
        sock: &std::net::UdpSocket,
        buf: &mut [u8],
    ) -> io::Result<CollectedDatagram> {
        let (n, src) = sock.recv_from(buf)?;
        Ok(CollectedDatagram {
            n,
            src,
            dest: None,
            ifindex: 0,
            drops: 0,
        })
    }
}

/// End a receive blocked on `socket` at once with `shutdown(SHUT_RD)`.
/// Linux shuts an unconnected socket's read side, answering `ENOTCONN`, so
/// a socket sharing its port with other collectors stays unconnected there.
/// XNU's `shutdown()` does nothing on an unconnected socket, so elsewhere
/// the socket is first connected to itself.
#[cfg(unix)]
fn dislodge_reader(socket: &std::net::UdpSocket) {
    use std::os::fd::AsRawFd;
    #[cfg(not(any(target_os = "linux", target_os = "android")))]
    if let Ok(mut peer) = socket.local_addr() {
        if peer.ip().is_unspecified() {
            peer.set_ip(match peer {
                SocketAddr::V4(_) => Ipv4Addr::LOCALHOST.into(),
                SocketAddr::V6(_) => Ipv6Addr::LOCALHOST.into(),
            });
        }
        let _ = socket.connect(peer);
    }
    // SAFETY: the fd is owned by `socket` and outlives the call.
    unsafe { libc::shutdown(socket.as_raw_fd(), libc::SHUT_RD) };
}

#[cfg(all(exec_backend, not(unix)))]
fn dislodge_reader(_socket: &std::net::UdpSocket) {}

/// A client's IPv6 UDP SEARCH socket, on **every** target.
///
/// Separate from [`SearchUdpSocket`] rather than a variant of it, because the
/// two families differ in what a socket *is* here and not only in the address
/// it carries: the v4 host arm is a per-NIC bundle with `IP_PKTINFO` receive
/// attribution and a `255.255.255.255` fanout, and v6 has none of the three —
/// no broadcast at all, one socket, and a multicast group that is the same
/// destination on every NIC. Folding them into one type would give four of its
/// methods a second meaning ("unsupported for this variant"), which is the
/// dual meaning both types exist to avoid. What they do share — the
/// `exec_backend` receive pump, its stop flag and its joining `Drop` — is
/// shared as code, not duplicated.
///
/// Both arms bind `IPV6_V6ONLY`, so this socket never sees the v4-mapped
/// traffic [`SearchUdpSocket`] already handles and the two never answer the
/// same datagram.
pub struct SearchUdpSocketV6(sys::SockV6);

impl SearchUdpSocketV6 {
    /// Bind a v6 SEARCH socket beside the client's v4 one, by
    /// [`bind_v6_beside`](super::bind_v6_beside)'s rule.
    ///
    /// `pump_name`/`pump_priority` describe the `exec_backend` receive thread,
    /// exactly as on [`SearchUdpSocket::bind_ephemeral`]; the host arm has no
    /// thread and ignores them.
    ///
    /// A host with no IPv6 stack fails here — `EAFNOSUPPORT` from `socket()`,
    /// or `EADDRNOTAVAIL` from the bind. That is a normal condition and not an
    /// engine error: the caller drops to IPv4-only, which is why this returns
    /// the error rather than deciding the policy itself.
    pub fn bind_search(
        beside: &SearchUdpSocket,
        pump_name: &str,
        pump_priority: crate::runtime::task::ThreadPriority,
    ) -> io::Result<Self> {
        sys::SockV6::bind_search(beside.port(), pump_name, pump_priority).map(Self)
    }

    /// [`Self::bind_search`] with no receive thread, as on
    /// [`SearchUdpSocket::bind_ephemeral_on`].
    #[cfg(all(exec_backend, unix))]
    pub fn bind_search_on(
        beside: &SearchUdpSocket,
        poller: &std::sync::Arc<crate::runtime::readiness::Poller>,
    ) -> io::Result<Self> {
        sys::SockV6::bind_search_on(beside.port(), poller).map(Self)
    }

    /// Join an IPv6 multicast group (`IPV6_JOIN_GROUP`).
    ///
    /// `iface` is a scope index; `0` lets the routing table choose, which is
    /// what a single wildcard socket has to do.
    pub fn join_multicast_v6(&self, group: Ipv6Addr, iface: u32) -> io::Result<()> {
        self.0.join_multicast_v6(group, iface)
    }

    /// `IPV6_MULTICAST_HOPS`. The v6 spelling of the v4 multicast TTL; pvxs
    /// sends its v6 multicast at hop limit 1 (link-local only).
    pub fn set_multicast_hops_v6(&self, hops: u32) -> io::Result<()> {
        self.0.set_multicast_hops_v6(hops)
    }

    /// [`SearchUdpSocket::send_multicast_v4`]'s v6 half: hop limit and egress
    /// interface index, `0` leaving the choice to the routing table.
    pub async fn send_multicast_v6(
        &self,
        buf: &[u8],
        dest: SocketAddrV6,
        hops: u32,
        index: u32,
    ) -> io::Result<usize> {
        self.0.prep_v6(hops, index)?;
        self.0.send_to(buf, SocketAddr::V6(dest)).await
    }

    /// Every local address this socket bound — one entry, both arms.
    pub fn local_addrs(&self) -> Vec<SocketAddr> {
        self.0.local_addrs()
    }

    /// The next datagram. Errors as [`SearchUdpSocket::recv`].
    pub async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
        self.0.recv(buf).await
    }

    /// A datagram already queued, as [`SearchUdpSocket::try_recv`].
    pub fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
        self.0.try_recv(buf)
    }

    /// Send one datagram to one destination.
    pub async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
        self.0.send_to(buf, dest).await
    }
}

// ---------------------------------------------------------------------------
// Host: the per-NIC bundle, unchanged.
// ---------------------------------------------------------------------------

#[cfg(tokio_backend)]
mod sys {
    use super::{SearchDatagram, SocketAddr, io};
    use crate::net::PortOrigin;
    use crate::net::async_udp_v4::{AsyncUdpV4, PortUse};

    pub(super) struct Sock(AsyncUdpV4);

    impl Sock {
        pub(super) fn bind_ephemeral(
            broadcast: bool,
            pump_name: &str,
            pump_priority: crate::runtime::task::ThreadPriority,
        ) -> io::Result<Self> {
            // No pump: the reactor is the pump.
            let _ = (pump_name, pump_priority);
            // A PVA SEARCH advertises the port its reply must be sent to
            // (`response_port`, pvxs `udp_collector.cpp:380`):
            // `local_addrs().first()`, the wildcard's, which receives on
            // every NIC.
            // No reuse options, as pvxs `searchTx4` and libca `udpiiu`.
            AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, broadcast).map(Self)
        }

        pub(super) fn set_recv_buffer_size(&self, size: usize) -> io::Result<()> {
            self.0.set_recv_buffer_size(size)
        }

        pub(super) fn set_multicast_ttl_v4(&self, ttl: u32) -> io::Result<()> {
            self.0.set_multicast_ttl_v4(ttl)
        }

        pub(super) fn enable_so_rxq_ovfl(&self) -> io::Result<()> {
            self.0.enable_so_rxq_ovfl()
        }

        pub(super) fn local_addrs(&self) -> Vec<SocketAddr> {
            self.0.local_addrs()
        }

        pub(super) async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            let (meta, drops) = self.0.recv_with_meta_with_drops(buf).await?;
            Ok(datagram(meta, drops))
        }

        pub(super) fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            let (meta, drops) = self.0.recv_queued_with_drops(buf)?;
            Ok(datagram(meta, drops))
        }

        pub(super) async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
            self.0.send_to(buf, dest).await
        }

        pub(super) async fn fanout_to(
            &self,
            buf: &[u8],
            dest: SocketAddr,
            ifaces: &[std::net::Ipv4Addr],
        ) -> io::Result<usize> {
            if ifaces.is_empty() {
                return self.0.fanout_to(buf, dest).await;
            }
            let mut ok = 0usize;
            let mut last_err: Option<io::Error> = None;
            for ip in ifaces {
                // Loopback carries no broadcast, and a constrained list that
                // names only loopback yields no destination at all — which is
                // the operator asking for nothing to leave the host.
                if ip.is_loopback() {
                    continue;
                }
                match self.0.send_via(buf, dest, *ip).await {
                    Ok(_) => ok += 1,
                    Err(e) => last_err = Some(e),
                }
            }
            if ok == 0 {
                return Err(last_err.unwrap_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::AddrNotAvailable,
                        "SEARCH fanout: no listed interface available",
                    )
                }));
            }
            Ok(ok)
        }

        pub(super) async fn send_multicast_v4(
            &self,
            buf: &[u8],
            dest: std::net::SocketAddrV4,
            ttl: u32,
            iface: std::net::Ipv4Addr,
        ) -> io::Result<usize> {
            self.0.send_multicast_v4(buf, dest, ttl, iface).await
        }
    }

    fn datagram(meta: crate::net::async_udp_v4::RecvMeta, drops: u32) -> SearchDatagram {
        SearchDatagram {
            n: meta.n,
            src: meta.src,
            iface_ip: Some(meta.iface_ip),
            pktinfo: meta.dst_ip.map(|d| (d, meta.ifindex.unwrap_or(0))),
            drops,
        }
    }

    pub(super) struct SockV6(std::sync::Arc<tokio::net::UdpSocket>);

    impl SockV6 {
        pub(super) fn bind_search(
            v4_port: u16,
            pump_name: &str,
            pump_priority: crate::runtime::task::ThreadPriority,
        ) -> io::Result<Self> {
            // No pump: the reactor is the pump.
            let _ = (pump_name, pump_priority);
            let sock = new_v6_socket()?;
            // Link-local hop limit, matching pvxs's v6 send path
            // (`udp_collector.cpp`). Best-effort: a stack that refuses it still
            // reaches the link.
            let _ = sock.set_multicast_hops_v6(1);
            crate::net::bind_v6_beside(v4_port, |port| {
                PortUse::Exclusive.bind(&sock, v6_bind_addr(port), PortOrigin::Chosen)
            })?;
            Self::adopt(sock)
        }

        fn adopt(sock: socket2::Socket) -> io::Result<Self> {
            sock.set_nonblocking(true)?;
            let std_sock: std::net::UdpSocket = sock.into();
            tokio::net::UdpSocket::from_std(std_sock).map(|s| Self(std::sync::Arc::new(s)))
        }

        pub(super) fn join_multicast_v6(
            &self,
            group: std::net::Ipv6Addr,
            iface: u32,
        ) -> io::Result<()> {
            self.0.join_multicast_v6(&group, iface)
        }

        pub(super) fn set_multicast_hops_v6(&self, hops: u32) -> io::Result<()> {
            socket2::SockRef::from(&*self.0).set_multicast_hops_v6(hops)
        }

        pub(super) fn prep_v6(&self, hops: u32, index: u32) -> io::Result<()> {
            crate::net::mcast_prep_v6(&*self.0, hops, index)
        }

        pub(super) fn local_addrs(&self) -> Vec<SocketAddr> {
            self.0.local_addr().into_iter().collect()
        }

        pub(super) async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            let (n, src) = self.0.recv_from(buf).await?;
            Ok(datagram_v6(n, src))
        }

        pub(super) fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            let (n, src) = crate::net::async_udp_v4::recv_now(&self.0, buf)?;
            Ok(datagram_v6(n, src))
        }

        pub(super) async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
            self.0.send_to(buf, dest).await
        }
    }

    fn datagram_v6(n: usize, src: SocketAddr) -> SearchDatagram {
        SearchDatagram {
            n,
            src,
            // `IP_PKTINFO` attribution is the v4 bundle's; a single v6
            // socket reports no receiving NIC, the same `None` the exec
            // arm reports for the same reason.
            iface_ip: None,
            pktinfo: None,
            drops: 0,
        }
    }

    /// An unbound `AF_INET6` datagram socket with `IPV6_V6ONLY` already set.
    ///
    /// Unbound, because `IPV6_V6ONLY` only takes effect before the bind — the
    /// same ordering constraint the v4 arm's shared-port bind has, and the
    /// reason neither family can use `std::net::UdpSocket::bind`, which binds
    /// as it constructs.
    fn new_v6_socket() -> io::Result<socket2::Socket> {
        use socket2::{Domain, Protocol, Socket, Type};
        let sock = Socket::new(Domain::IPV6, Type::DGRAM, Some(Protocol::UDP))?;
        sock.set_only_v6(true)?;
        Ok(sock)
    }

    fn v6_bind_addr(port: u16) -> SocketAddr {
        SocketAddr::V6(std::net::SocketAddrV6::new(
            std::net::Ipv6Addr::UNSPECIFIED,
            port,
            0,
            0,
        ))
    }
}

// ---------------------------------------------------------------------------
// Exec backend: one wildcard socket + one receive pump.
// ---------------------------------------------------------------------------

#[cfg(exec_backend)]
mod sys {
    use super::{Ipv4Addr, SearchDatagram, SocketAddr, dislodge_reader, io};
    use crate::runtime::sync::mpsc;
    use crate::runtime::task::{StackSizeClass, ThreadPriority, spawn_dedicated_thread};
    use std::net::UdpSocket;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::time::Duration;

    /// How long a blocking `recv_from` may sit before the pump re-reads the
    /// stop flag, where `Drop`'s shutdown does not dislodge it. Only a
    /// clean-stop seam — the same 200 ms the blocking CA server's SEARCH
    /// responder uses, and invisible to the protocol.
    pub(super) const PUMP_WAKE_INTERVAL: Duration = Duration::from_millis(200);

    /// IPv4's maximum datagram, matching every other SEARCH receive buffer in
    /// the workspace.
    const RECV_BUF: usize = 64 * 1024;

    /// A v4 `IP_PKTINFO`: the destination and the arrival interface index.
    type PktInfo = (Ipv4Addr, u32);

    /// One datagram the pump read: bytes, source, `IP_PKTINFO`.
    type Pumped = (Vec<u8>, SocketAddr, Option<PktInfo>);

    /// A socket and what receives on it.
    pub(super) enum Sock {
        /// A thread of its own reads it, as libca's `CAC-UDP` thread does.
        Pump(Pump),
        /// The owner's tasks read it, parked on a readiness poller, as pvxs
        /// reads its sockets from its event loop.
        #[cfg(unix)]
        Ready(Ready),
    }

    /// The poller keeps one waker per direction, so each direction takes
    /// turns: a second task parked there would leave the first unwoken.
    #[cfg(unix)]
    pub(super) struct Ready {
        socket: crate::runtime::readiness::ReadyDatagram,
        recv_turn: tokio::sync::Mutex<()>,
        send_turn: tokio::sync::Mutex<()>,
    }

    #[cfg(unix)]
    impl Ready {
        fn socket(&self) -> &UdpSocket {
            self.socket.socket()
        }

        /// `op` until it stops reporting `WouldBlock`. A refused park is the
        /// poller stopping, which fails every later call the same way, so it
        /// is reported as the Pump arm reports its pump gone: `BrokenPipe`.
        async fn io<T>(
            &self,
            interest: crate::runtime::readiness::Interest,
            mut op: impl FnMut(&UdpSocket) -> io::Result<T>,
        ) -> io::Result<T> {
            let turn = match interest {
                crate::runtime::readiness::Interest::Read => &self.recv_turn,
                crate::runtime::readiness::Interest::Write => &self.send_turn,
            };
            let _turn = turn.lock().await;
            self.socket
                .io(interest, |s| match op(s) {
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => Err(e),
                    done => Ok(done),
                })
                .await
                .map_err(|e| {
                    io::Error::new(
                        io::ErrorKind::BrokenPipe,
                        format!("readiness poller stopped: {e}"),
                    )
                })?
        }
    }

    pub(super) struct Pump {
        /// Shared with the pump thread. `Arc`, not `try_clone`: a `dup(2)` on
        /// a libbsd socket fails `ENXIO` on `armv7-rtems-eabihf`.
        socket: Arc<UdpSocket>,
        /// Datagrams the pump has read, awaiting the engine.
        rx: tokio::sync::Mutex<mpsc::UnboundedReceiver<Pumped>>,
        /// Set by `Drop`; the pump observes it between `recv_from` calls.
        stop: Arc<AtomicBool>,
        /// The pump thread, joined by `Drop`. `Option` only so `Drop` can
        /// `take` it; it is `Some` for the whole life of a constructed `Sock`.
        pump: Option<std::thread::JoinHandle<()>>,
    }

    impl Sock {
        pub(super) fn bind_ephemeral(
            broadcast: bool,
            pump_name: &str,
            pump_priority: ThreadPriority,
        ) -> io::Result<Self> {
            Self::with_pump(ephemeral_v4(broadcast)?, pump_name, pump_priority)
        }

        #[cfg(unix)]
        pub(super) fn bind_ephemeral_on(
            broadcast: bool,
            poller: &std::sync::Arc<crate::runtime::readiness::Poller>,
        ) -> io::Result<Self> {
            Self::on_poller(ephemeral_v4(broadcast)?, poller)
        }

        /// The other half every constructor shares: no thread, the socket
        /// registered with `poller` for its owner's tasks to read.
        #[cfg(unix)]
        fn on_poller(
            socket: UdpSocket,
            poller: &std::sync::Arc<crate::runtime::readiness::Poller>,
        ) -> io::Result<Self> {
            #[cfg(not(epics_embedded_target))]
            crate::net::udp_rx::enable(&socket, socket.local_addr()?.is_ipv6())?;
            poller.datagram(socket).map(|socket| {
                Self::Ready(Ready {
                    socket,
                    recv_turn: tokio::sync::Mutex::new(()),
                    send_turn: tokio::sync::Mutex::new(()),
                })
            })
        }

        fn socket(&self) -> &UdpSocket {
            match self {
                Self::Pump(p) => &p.socket,
                #[cfg(unix)]
                Self::Ready(r) => r.socket(),
            }
        }

        /// The half every constructor shares: give the socket its stop-poll
        /// cadence and start the one thread that reads it.
        fn with_pump(
            socket: UdpSocket,
            pump_name: &str,
            pump_priority: ThreadPriority,
        ) -> io::Result<Self> {
            // `SO_RCVTIMEO`, fatal — the same call and the same fatality the
            // blocking PVA server's UDP responder makes
            // (`server_native::blocking`, `UDP_STOP_TICK`), which runs on the
            // embedded target. This socket sets no `SO_SNDTIMEO`: a UDP
            // `send_to` does not block on a peer.
            socket.set_read_timeout(Some(PUMP_WAKE_INTERVAL))?;
            #[cfg(all(not(epics_embedded_target), any(unix, windows)))]
            crate::net::udp_rx::enable(&socket, socket.local_addr()?.is_ipv6())?;
            let socket = Arc::new(socket);

            let (tx, rx) = mpsc::unbounded_channel();
            let stop = Arc::new(AtomicBool::new(false));
            let pump_socket = Arc::clone(&socket);
            let pump_stop = Arc::clone(&stop);
            // `epicsThreadStackMedium`, which is what libca asks for
            // (`udpiiu.cpp:129`). Ours does strictly less than C's CAC-UDP —
            // it copies bytes to a channel where C runs the whole response
            // callback on this stack — but there is one such thread per
            // socket and a client holds at most two, so matching C costs
            // nothing worth deviating for.
            let pump = spawn_dedicated_thread(
                pump_name.to_string(),
                pump_priority,
                StackSizeClass::Medium,
                move || pump(&pump_socket, &pump_stop, &tx),
            )?;

            Ok(Self::Pump(Pump {
                socket,
                rx: tokio::sync::Mutex::new(rx),
                stop,
                pump: Some(pump),
            }))
        }

        pub(super) fn set_recv_buffer_size(&self, size: usize) -> io::Result<()> {
            set_int_opt(
                self.socket(),
                sockopt::SOL_SOCKET,
                sockopt::SO_RCVBUF,
                size as _,
            )
        }

        pub(super) fn set_multicast_ttl_v4(&self, ttl: u32) -> io::Result<()> {
            set_int_opt(
                self.socket(),
                sockopt::IPPROTO_IP,
                sockopt::IP_MULTICAST_TTL,
                ttl as _,
            )
        }

        pub(super) fn enable_so_rxq_ovfl(&self) -> io::Result<()> {
            // `SO_RXQ_OVFL` is a Linux cmsg facility read via `recvmsg`, and
            // this arm's receive path is `recv_from`. Reporting Ok here with
            // `SearchDatagram::drops` always 0 would claim a counter that is
            // never read, so it reports the honest thing instead: the
            // diagnostic is unsupported, which every caller already treats as
            // non-fatal.
            Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "SO_RXQ_OVFL needs a recvmsg receive path; this SEARCH socket uses recv_from",
            ))
        }

        pub(super) fn local_addrs(&self) -> Vec<SocketAddr> {
            self.socket().local_addr().into_iter().collect()
        }

        pub(super) async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            let p = match self {
                Self::Pump(p) => p,
                #[cfg(unix)]
                Self::Ready(r) => {
                    let (n, src, pktinfo) = r
                        .io(crate::runtime::readiness::Interest::Read, |s| {
                            recv_with_pktinfo(s, buf)
                        })
                        .await?;
                    return Ok(SearchDatagram {
                        n,
                        src,
                        iface_ip: None,
                        pktinfo,
                        drops: 0,
                    });
                }
            };
            match p.rx.lock().await.recv().await {
                Some(pumped) => Ok(copied(pumped, buf)),
                None => Err(pump_stopped()),
            }
        }

        pub(super) fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            match self {
                Self::Pump(p) => {
                    let Ok(mut rx) = p.rx.try_lock() else {
                        return Err(io::ErrorKind::WouldBlock.into());
                    };
                    match rx.try_recv() {
                        Ok(pumped) => Ok(copied(pumped, buf)),
                        Err(mpsc::error::TryRecvError::Empty) => {
                            Err(io::ErrorKind::WouldBlock.into())
                        }
                        Err(mpsc::error::TryRecvError::Disconnected) => Err(pump_stopped()),
                    }
                }
                #[cfg(unix)]
                Self::Ready(r) => {
                    let (n, src, pktinfo) = recv_with_pktinfo(r.socket(), buf)?;
                    Ok(SearchDatagram {
                        n,
                        src,
                        iface_ip: None,
                        pktinfo,
                        drops: 0,
                    })
                }
            }
        }

        /// Every send on either arm. The Ready arm's socket is non-blocking,
        /// so a full send buffer parks on write readiness, as the Pump arm's
        /// blocking socket waits for room, instead of failing the datagram.
        pub(super) async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
            match self {
                Self::Pump(p) => p.socket.send_to(buf, dest),
                #[cfg(unix)]
                Self::Ready(r) => {
                    r.io(crate::runtime::readiness::Interest::Write, |s| {
                        #[cfg(test)]
                        if full_send_buffer::take_one() {
                            return Err(io::ErrorKind::WouldBlock.into());
                        }
                        s.send_to(buf, dest)
                    })
                    .await
                }
            }
        }

        pub(super) async fn fanout_to(
            &self,
            buf: &[u8],
            dest: SocketAddr,
            ifaces: &[Ipv4Addr],
        ) -> io::Result<usize> {
            // One socket cannot pick its egress NIC by binding, so the
            // destination does it: each interface's own directed broadcast
            // leaves via that interface by ordinary routing. This is what
            // libca sends to in the first place — `EPICS_CA_AUTO_ADDR_LIST`
            // is exactly this list — so the expansion is C's own, not a
            // substitute for one. `ifaces` narrows which interfaces
            // contribute, the same constraint the host arm applies by
            // choosing which NIC's socket transmits.
            let port = dest.port();
            let dests: Vec<SocketAddr> = match dest {
                SocketAddr::V4(v4) if v4.ip().is_broadcast() => eligible_broadcast_addrs(ifaces)
                    .into_iter()
                    .map(|ip| SocketAddr::from((ip, port)))
                    .collect(),
                // A multicast group has no per-interface rewrite: the group
                // address *is* the destination on every NIC, and one socket
                // emits on the routing table's choice. Sending it once is all
                // this arm can do.
                _ => vec![dest],
            };
            let mut ok = 0usize;
            let mut last_err: Option<io::Error> = None;
            for d in dests {
                match self.send_to(buf, d).await {
                    Ok(_) => ok += 1,
                    Err(e) => {
                        tracing::debug!(
                            target: "epics_base_rs::net",
                            dest = %d,
                            error = %e,
                            "SEARCH fanout send failed"
                        );
                        last_err = Some(e);
                    }
                }
            }
            if ok == 0 {
                return Err(last_err.unwrap_or_else(|| {
                    io::Error::new(
                        io::ErrorKind::AddrNotAvailable,
                        "SEARCH fanout: no eligible broadcast destination",
                    )
                }));
            }
            Ok(ok)
        }

        pub(super) async fn send_multicast_v4(
            &self,
            buf: &[u8],
            dest: std::net::SocketAddrV4,
            ttl: u32,
            iface: Ipv4Addr,
        ) -> io::Result<usize> {
            crate::net::mcast_prep_v4(self.socket(), ttl, iface)?;
            self.send_to(buf, SocketAddr::V4(dest)).await
        }
    }

    /// Test-only: how many of this thread's next Ready-arm send attempts find
    /// the send buffer full. Linux loopback frees a UDP send's buffer as it
    /// transmits, so a test cannot fill one there.
    #[cfg(all(test, unix))]
    pub(super) mod full_send_buffer {
        use std::cell::Cell;

        thread_local! {
            static LEFT: Cell<u32> = const { Cell::new(0) };
        }

        pub(in crate::net::search_udp) fn set(attempts: u32) {
            LEFT.set(attempts);
        }

        pub(in crate::net::search_udp) fn left() -> u32 {
            LEFT.get()
        }

        pub(super) fn take_one() -> bool {
            let left = LEFT.get();
            LEFT.set(left.saturating_sub(1));
            left > 0
        }
    }

    fn ephemeral_v4(broadcast: bool) -> io::Result<UdpSocket> {
        let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
        if broadcast {
            socket.set_broadcast(true)?;
        }
        Ok(socket)
    }

    impl Drop for Pump {
        /// Stop the pump and **wait for it**, so that the socket is closed
        /// before `drop` returns.
        ///
        /// # Invariant
        ///
        /// **A dropped `SearchUdpSocket` MUST hold no port.** The pump shares
        /// ownership of the socket (`Arc`), so the fd outlives this `drop` by
        /// however long the pump takes to notice the stop flag unless `drop`
        /// waits — and a caller that drops one SEARCH socket and binds the
        /// same port again then loses the race with its own teardown. Joining
        /// here makes the release happen by construction rather than
        /// eventually.
        ///
        /// The join must not wait out the pump's read timeout: a client drops
        /// its engine's sockets on the callback band every client shares, so
        /// each wait there stalls every other client's work. `dislodge_reader`
        /// dislodges the blocked receive at once on Linux, libbsd and XNU;
        /// where it cannot (off unix, or where the connect to itself it makes
        /// off Linux fails because a second socket on the same shared port
        /// connected to the same peer at the same moment),
        /// [`PUMP_WAKE_INTERVAL`] still bounds the wait.
        fn drop(&mut self) {
            self.stop.store(true, Ordering::Release);
            dislodge_reader(&self.socket);
            if let Some(pump) = self.pump.take() {
                let _ = pump.join();
            }
        }
    }

    /// The IPv6 socket, over the same pump.
    ///
    /// A newtype over [`Sock`] rather than a second struct: the pump thread,
    /// its stop flag, the unbounded channel and the joining `Drop` are
    /// address-family neutral, and duplicating them would give the port-release
    /// invariant two implementations to hold. Only the bind and the two
    /// multicast options differ, and those are what this type adds.
    pub(super) struct SockV6(Sock);

    impl SockV6 {
        pub(super) fn bind_search(
            v4_port: u16,
            pump_name: &str,
            pump_priority: ThreadPriority,
        ) -> io::Result<Self> {
            Self::search(Sock::with_pump(
                bind_v6(v4_port)?,
                pump_name,
                pump_priority,
            )?)
        }

        #[cfg(unix)]
        pub(super) fn bind_search_on(
            v4_port: u16,
            poller: &std::sync::Arc<crate::runtime::readiness::Poller>,
        ) -> io::Result<Self> {
            Self::search(Sock::on_poller(bind_v6(v4_port)?, poller)?)
        }

        fn search(sock: Sock) -> io::Result<Self> {
            let this = Self(sock);
            // Link-local hop limit, as pvxs sends v6 multicast. Best-effort:
            // a stack that refuses the option still reaches the link.
            let _ = this.set_multicast_hops_v6(1);
            Ok(this)
        }

        pub(super) fn join_multicast_v6(
            &self,
            group: std::net::Ipv6Addr,
            iface: u32,
        ) -> io::Result<()> {
            self.0.socket().join_multicast_v6(&group, iface)
        }

        pub(super) fn set_multicast_hops_v6(&self, hops: u32) -> io::Result<()> {
            set_int_opt(
                self.0.socket(),
                sockopt::IPPROTO_IPV6,
                sockopt::IPV6_MULTICAST_HOPS,
                hops as _,
            )
        }

        pub(super) fn prep_v6(&self, hops: u32, index: u32) -> io::Result<()> {
            crate::net::mcast_prep_v6(self.0.socket(), hops, index)
        }

        pub(super) fn local_addrs(&self) -> Vec<SocketAddr> {
            self.0.local_addrs()
        }

        pub(super) async fn recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            self.0.recv(buf).await
        }

        pub(super) fn try_recv(&self, buf: &mut [u8]) -> io::Result<SearchDatagram> {
            self.0.try_recv(buf)
        }

        pub(super) async fn send_to(&self, buf: &[u8], dest: SocketAddr) -> io::Result<usize> {
            self.0.send_to(buf, dest).await
        }
    }

    /// A pumped datagram in `buf`, truncated as `recvfrom(2)` truncates.
    fn copied((bytes, src, pktinfo): Pumped, buf: &mut [u8]) -> SearchDatagram {
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        SearchDatagram {
            n,
            src,
            iface_ip: None,
            pktinfo,
            drops: 0,
        }
    }

    #[cfg(test)]
    impl Sock {
        /// End the pump once it has queued `after` datagrams.
        pub(super) fn end_pump(&self, after: usize) {
            let Self::Pump(p) = self else {
                panic!("a Ready-arm socket has no pump");
            };
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while p.rx.try_lock().expect("no reader").len() < after {
                assert!(
                    std::time::Instant::now() < deadline,
                    "the pump never queued {after}"
                );
                std::thread::yield_now();
            }
            p.stop.store(true, Ordering::Release);
        }
    }

    fn pump_stopped() -> io::Error {
        io::Error::new(io::ErrorKind::BrokenPipe, "SEARCH receive pump stopped")
    }

    /// An `AF_INET6` datagram socket on `[::]` beside the v4 one on `v4_port`,
    /// with `IPV6_V6ONLY` set **before** the bind, which is the only point at
    /// which it takes effect.
    ///
    /// Hand-rolled for that ordering, as `std::net::UdpSocket::bind` binds as
    /// it constructs. `IPV6_V6ONLY` is not optional here: without it a
    /// dual-stack bind would take the v4-mapped copy of traffic the v4 SEARCH
    /// socket is already receiving, and the engine would see every reply twice.
    #[cfg(unix)]
    fn bind_v6(v4_port: u16) -> io::Result<UdpSocket> {
        use std::os::fd::AsRawFd;
        let socket = UdpSocket::from(crate::runtime::socket::os_socket(
            libc::AF_INET6,
            libc::SOCK_DGRAM,
            libc::IPPROTO_UDP,
        )?);
        let fd = socket.as_raw_fd();
        set_int_opt(&socket, sockopt::IPPROTO_IPV6, sockopt::IPV6_V6ONLY, 1)?;
        // Zeroed rather than field-by-field: `sin6_len` exists on the BSD
        // targets and not on Linux, and all-zero is valid for both.
        // SAFETY: `sockaddr_in6` is plain-old-data.
        let mut sin6: libc::sockaddr_in6 = unsafe { std::mem::zeroed() };
        sin6.sin6_family = libc::AF_INET6 as libc::sa_family_t;
        crate::net::bind_v6_beside(v4_port, |port| {
            sin6.sin6_port = port.to_be();
            // SAFETY: `sin6` is fully initialized and the length is exact.
            let rc = unsafe {
                libc::bind(
                    fd,
                    std::ptr::addr_of!(sin6).cast(),
                    std::mem::size_of::<libc::sockaddr_in6>() as libc::socklen_t,
                )
            };
            if rc != 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(())
        })?;
        Ok(socket)
    }

    #[cfg(not(unix))]
    fn bind_v6(_v4_port: u16) -> io::Result<UdpSocket> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "IPv6 bind on a non-Unix exec-backend socket",
        ))
    }

    /// The directed broadcast of every eligible interface, narrowed to
    /// `ifaces` when that list is non-empty.
    ///
    /// Eligibility and the destination choice are
    /// [`crate::net::iface_v4::IfaceV4::search_destination`]'s — C's own rule
    /// (`osdNetIfAddrs.c:130-151`) — so a down or loopback interface
    /// contributes nothing whether or not the operator listed it.
    fn eligible_broadcast_addrs(ifaces: &[Ipv4Addr]) -> Vec<Ipv4Addr> {
        if ifaces.is_empty() {
            return crate::net::iface_v4::broadcast_addrs();
        }
        let Ok(all) = crate::net::iface_v4::enumerate() else {
            return Vec::new();
        };
        let mut out: Vec<Ipv4Addr> = Vec::new();
        for iface in all {
            if !ifaces.contains(&iface.ip) {
                continue;
            }
            if let Some(dest) = iface.search_destination() {
                if !out.contains(&dest) {
                    out.push(dest);
                }
            }
        }
        out
    }

    /// Read datagrams until asked to stop or the receiver is gone; a recv
    /// error is reported and the loop goes on, as libca's does.
    fn pump(socket: &UdpSocket, stop: &AtomicBool, tx: &mpsc::UnboundedSender<Pumped>) {
        let mut buf = vec![0u8; RECV_BUF];
        while !stop.load(Ordering::Acquire) {
            let received = recv_with_pktinfo(socket, &mut buf);
            // A receive that `Drop`'s shutdown dislodged returns an empty read
            // or an address error, neither of which is a datagram.
            if stop.load(Ordering::Acquire) {
                return;
            }
            match received {
                Ok((n, src, pktinfo)) => {
                    if tx.send((buf[..n].to_vec(), src, pktinfo)).is_err() {
                        return;
                    }
                }
                Err(e) if is_wake_timeout(e.kind()) => continue,
                // libca `udpiiu.cpp:1090-1120` and C `cast_server.c:171-179`
                // both keep receiving after a UDP error: an earlier SEARCH
                // drawing an ICMP port-unreachable surfaces here as
                // ECONNREFUSED/ECONNRESET on the *next* recv and says nothing
                // about this socket's health.
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::ConnectionRefused
                            | io::ErrorKind::ConnectionReset
                            | io::ErrorKind::Interrupted
                    ) =>
                {
                    continue;
                }
                // `udpiiu.cpp:434`, and the loop goes on.
                Err(e) => crate::runtime::log::errlog_vprintf(format_args!(
                    "CAC: UDP recv {} was \"{}\"\n",
                    crate::runtime::log::erl_error(),
                    crate::net::sock_err_string(&e)
                )),
            }
        }
    }

    /// One datagram and its v4 `IP_PKTINFO`, through the one receive path
    /// that reads it where the build has it.
    #[cfg(all(not(epics_embedded_target), any(unix, windows)))]
    fn recv_with_pktinfo(
        socket: &UdpSocket,
        buf: &mut [u8],
    ) -> io::Result<(usize, SocketAddr, Option<PktInfo>)> {
        let d = crate::net::udp_rx::recv(socket, buf)?;
        Ok((d.len, d.src, d.v4_pktinfo()))
    }

    #[cfg(not(all(not(epics_embedded_target), any(unix, windows))))]
    fn recv_with_pktinfo(
        socket: &UdpSocket,
        buf: &mut [u8],
    ) -> io::Result<(usize, SocketAddr, Option<PktInfo>)> {
        let (n, src) = socket.recv_from(buf)?;
        Ok((n, src, None))
    }

    /// A read-timeout expiry, which is a wake and not an error.
    ///
    /// Two kinds because a timed-out socket read reports `EAGAIN` on some
    /// platforms and `EWOULDBLOCK` on others, and Rust maps them to different
    /// `ErrorKind`s.
    fn is_wake_timeout(kind: io::ErrorKind) -> bool {
        matches!(kind, io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut)
    }

    #[cfg(unix)]
    mod sockopt {
        pub(super) const SOL_SOCKET: libc::c_int = libc::SOL_SOCKET;
        pub(super) const SO_RCVBUF: libc::c_int = libc::SO_RCVBUF;
        pub(super) const IPPROTO_IP: libc::c_int = libc::IPPROTO_IP;
        pub(super) const IP_MULTICAST_TTL: libc::c_int = libc::IP_MULTICAST_TTL;
        pub(super) const IPPROTO_IPV6: libc::c_int = libc::IPPROTO_IPV6;
        pub(super) const IPV6_V6ONLY: libc::c_int = libc::IPV6_V6ONLY;
        pub(super) const IPV6_MULTICAST_HOPS: libc::c_int = libc::IPV6_MULTICAST_HOPS;
    }

    #[cfg(unix)]
    fn set_int_opt(
        socket: &UdpSocket,
        level: libc::c_int,
        name: libc::c_int,
        value: libc::c_int,
    ) -> io::Result<()> {
        use std::os::fd::AsRawFd;
        // SAFETY: the fd is owned by `socket` and outlives the call; `value`
        // is a live `c_int` and the length matches it exactly.
        let rc = unsafe {
            libc::setsockopt(
                socket.as_raw_fd(),
                level,
                name,
                std::ptr::addr_of!(value).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }

    // A non-Unix exec backend is a host `EPICS_RS_BUILD_EXEC_BACKEND=thread`
    // build on Windows: it exists to run the target's *scheduling* shape on a
    // developer's machine, not its socket options. Both options this arm sets
    // are performance/reach tuning that the SEARCH protocol does not depend
    // on, so they report unsupported rather than pulling in a second
    // platform's setsockopt spelling.
    #[cfg(not(unix))]
    mod sockopt {
        pub(super) const SOL_SOCKET: i32 = 0;
        pub(super) const SO_RCVBUF: i32 = 0;
        pub(super) const IPPROTO_IP: i32 = 0;
        pub(super) const IP_MULTICAST_TTL: i32 = 0;
        pub(super) const IPPROTO_IPV6: i32 = 0;
        pub(super) const IPV6_V6ONLY: i32 = 0;
        pub(super) const IPV6_MULTICAST_HOPS: i32 = 0;
    }

    #[cfg(not(unix))]
    fn set_int_opt(_socket: &UdpSocket, _level: i32, _name: i32, _value: i32) -> io::Result<()> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "socket options on a non-Unix exec-backend SEARCH socket",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::task::ThreadPriority;

    fn bind() -> SearchUdpSocket {
        SearchUdpSocket::bind_ephemeral(true, "test-CAC-UDP", ThreadPriority::Medium)
            .expect("bind ephemeral SEARCH socket")
    }

    /// The property the whole stage exists for: a SEARCH socket binds on this
    /// backend, whichever backend it is.
    #[epics_macros_rs::epics_test]
    async fn binds_and_reports_a_local_address() {
        let sock = bind();
        let addrs = sock.local_addrs();
        assert!(!addrs.is_empty(), "a bound SEARCH socket has an address");
        for a in &addrs {
            assert_ne!(a.port(), 0, "ephemeral bind assigns a real port: {a}");
        }
    }

    /// Dropping a socket dislodges its pump instead of waiting out the read
    /// timeout.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn a_dropped_socket_does_not_wait_out_its_pump() {
        let searches: Vec<_> = (0..8).map(|_| bind()).collect();
        let start = std::time::Instant::now();
        drop(searches);
        let took = start.elapsed();
        assert!(
            took < sys::PUMP_WAKE_INTERVAL,
            "eight drops took {took:?}, at least one waited out its pump's read timeout"
        );
    }

    /// A collector binds the port it was given while another fanout socket
    /// holds it, the property every collector of a host needs to share one.
    #[test]
    fn a_collector_binds_a_port_another_collector_holds() {
        let (_server, port) = crate::net::fanout::held_fanout_port();
        let collector = CollectorUdpSocket::bind_v4(port).expect("collector bind");
        assert_eq!(collector.local_addr().expect("local address").port(), port);
    }

    /// A membership is given up on the interface it names and on no other.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_group_is_left_on_the_interface_it_was_joined_on() {
        const NO_INTERFACE: u32 = 1 << 20;
        let group = Ipv4Addr::new(224, 0, 9, 42);
        let host = crate::net::IfaceMap::new().expect("the interfaces").all();
        let lo = host.iter().find(|i| i.ip == Ipv4Addr::LOCALHOST);
        let on =
            |index| Membership::v4(group, index, Some(Ipv4Addr::LOCALHOST)).expect("a membership");
        let joined = on(lo.expect("a loopback interface").index);
        let collector = CollectorUdpSocket::bind_v4(0).expect("collector bind");
        collector.join(joined).expect("join on loopback");
        if v4_by_index::SUPPORTED {
            let other = collector.leave(on(NO_INTERFACE));
            assert!(other.is_err(), "left loopback for another interface");
        }
        collector.leave(joined).expect("still joined on loopback");
        assert!(collector.leave(joined).is_err(), "left twice");
    }

    /// The number of a collector that must receive every unicast sent to it:
    /// one picked by `bind(0)` can also be given to a process that sets the
    /// reuse options before its own `bind(0)`.
    fn own_number() -> named_port::HeldPort {
        named_port::HeldPort::udp()
    }

    /// A datagram sent to the port reaches the collector with the address it
    /// was sent to, where the build reads one; a group joined on loopback
    /// reaches it too, as it reaches pvxs's wildcard collector.
    #[test]
    fn a_collector_reads_what_its_port_and_its_groups_receive() {
        let group = Ipv4Addr::new(224, 0, 9, 41);
        let lease = own_number();
        let port = lease.port;
        let collector = CollectorUdpSocket::bind_v4(port).expect("collector bind");
        collector
            .join_multicast_v4(group, Ipv4Addr::LOCALHOST)
            .expect("join on loopback");
        let tx = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("tx");
        socket2::SockRef::from(&tx)
            .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
            .expect("multicast if");
        tx.set_multicast_loop_v4(true).expect("multicast loop");
        for (dest, body) in [
            (Ipv4Addr::LOCALHOST, b"UNICAST".as_slice()),
            (group, b"GROUP".as_slice()),
        ] {
            tx.send_to(body, (dest, port)).expect("send");
            let mut buf = [0u8; 64];
            let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let got = loop {
                if let Some(d) = collector.recv(&mut buf).expect("recv") {
                    break d;
                }
                assert!(
                    std::time::Instant::now() < deadline,
                    "nothing reached {dest}"
                );
            };
            assert_eq!(&buf[..got.n], body);
            #[cfg(all(target_os = "linux", not(epics_embedded_target)))]
            assert_eq!(
                got.dest,
                Some(std::net::IpAddr::V4(dest)),
                "IP_PKTINFO destination"
            );
        }
    }

    /// A caller tells a group the socket has already from one it cannot have.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_second_join_of_a_group_is_in_use_and_one_on_no_interface_is_not() {
        let collector = CollectorUdpSocket::bind_v4(0).expect("collector bind");
        let on = |iface| Membership::V4OnAddr {
            group: Ipv4Addr::new(239, 255, 42, 43),
            iface,
        };
        let loopback = on(Ipv4Addr::LOCALHOST);
        let kind = |at| collector.join(at).map_err(|e| e.kind());
        assert_eq!(kind(loopback), Ok(()));
        assert_eq!(kind(loopback), Err(io::ErrorKind::AddrInUse));
        let nowhere = kind(on(Ipv4Addr::new(192, 0, 2, 1)));
        assert!(
            matches!(nowhere, Err(e) if e != io::ErrorKind::AddrInUse),
            "{nowhere:?}"
        );
        assert_eq!(kind(loopback), Err(io::ErrorKind::AddrInUse));
    }

    /// A group the socket has stays its own while others come and go on the
    /// interface: that moves the lines of the kernel's table under a reader,
    /// and these are too many for one read of it.
    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_held_group_is_in_use_while_others_come_and_go() {
        const SOCKETS: u8 = 8;
        /// Linux gives a socket 20 (`igmp_max_memberships`), and it has the
        /// ORIGIN_TAG group.
        const EACH: u8 = 18;
        const OTHER: u8 = SOCKETS * EACH;
        let host = crate::net::IfaceMap::new().expect("the interfaces").all();
        let lo = host.iter().find(|i| i.ip == Ipv4Addr::LOCALHOST);
        let index = lo.expect("a loopback interface").index;
        let v4 = |n| Membership::V4OnIndex {
            group: Ipv4Addr::new(239, 255, 43, n),
            index,
        };
        let v6 = |n: u8| Membership::V6 {
            group: Ipv6Addr::new(0xff02, 0, 0, 0, 0, 0, 0x43, n.into()),
            index,
        };
        let any: [(IpAddr, &dyn Fn(u8) -> Membership); 2] = [
            (Ipv4Addr::UNSPECIFIED.into(), &v4),
            (Ipv6Addr::UNSPECIFIED.into(), &v6),
        ];
        for (any, at) in any {
            let bind = || CollectorUdpSocket::bind((any, 0).into()).expect("collector bind");
            let sockets: Vec<_> = (0..SOCKETS).map(|_| bind()).collect();
            let held = || (0..OTHER).map(|n| (&sockets[usize::from(n / EACH)], at(n)));
            for (socket, at) in held() {
                socket.join(at).expect("join on loopback");
            }
            let (visitor, other) = (bind(), at(OTHER));
            let done = AtomicBool::new(false);
            let taken_again = std::thread::scope(|s| {
                s.spawn(|| {
                    while !done.load(Ordering::Relaxed) {
                        let _ = visitor.join(other);
                        let _ = visitor.leave(other);
                    }
                });
                let again = (0..10).flat_map(|_| held()).filter(|(socket, at)| {
                    let again = socket.join(*at).map_err(|e| e.kind());
                    again != Err(io::ErrorKind::AddrInUse)
                });
                let again = again.count();
                done.store(true, Ordering::Relaxed);
                again
            });
            assert_eq!(taken_again, 0, "of {any}");
            let kept_out = held().map(|(socket, at)| {
                let kept_out = on_device::kept_out(&socket.socket, at.group(), index);
                kept_out.expect("a filter of a group it has")
            });
            assert_eq!(kept_out.max(), Some(0), "sources of {any}");
        }
    }

    #[cfg(any(target_os = "linux", target_os = "android"))]
    #[test]
    fn a_socket_has_no_group_on_an_interface_without_ipv6() {
        let refused = |errno| Err(io::Error::from_raw_os_error(errno));
        let on = on_device::having(1..=3, |index| match index {
            1 => refused(libc::ENODEV),
            2 => refused(libc::EADDRNOTAVAIL),
            _ => Ok(0),
        });
        assert_eq!(on.map_err(|e| e.kind()), Ok(vec![3]));
        let untold = on_device::having(1..=3, |_| refused(libc::ENOPROTOOPT));
        assert!(untold.is_err(), "{untold:?}");
    }

    /// A woken collector's waiting receive returns `Ok(None)` at once rather
    /// than at its next wake tick, and so does every later receive. A receive
    /// nothing wakes lasts the tick on every round; one the host stalled for
    /// that long says nothing.
    #[test]
    fn a_woken_collector_receive_returns_none_at_once() {
        let at_once = (0..3).any(|_| {
            let collector =
                std::sync::Arc::new(CollectorUdpSocket::bind_v4(0).expect("collector bind"));
            let reader = std::sync::Arc::clone(&collector);
            let (entered, waiting) = std::sync::mpsc::channel();
            let read = std::thread::spawn(move || {
                let mut buf = [0u8; 64];
                entered.send(()).expect("the test waits");
                let start = std::time::Instant::now();
                let got = reader.recv(&mut buf);
                (got, start.elapsed())
            });
            waiting.recv().expect("the reader started");
            collector.wake();
            let (got, took) = read.join().expect("the reader ends");
            assert!(matches!(got, Ok(None)), "a woken receive read {got:?}");
            let start = std::time::Instant::now();
            let later = collector.recv(&mut [0u8; 64]);
            assert!(matches!(later, Ok(None)), "a later receive read {later:?}");
            took < COLLECTOR_WAKE && start.elapsed() < COLLECTOR_WAKE
        });
        assert!(at_once, "a woken receive took its full wake tick");
    }

    /// Only a wake socket's own wake reaches it: a datagram from any other
    /// socket is not read before the wake that follows it, and a wake stays
    /// to be read until drained. On unix the stray's connected sender learns
    /// of the refusal, which orders it before the wake; Windows drops it
    /// without a word.
    #[test]
    fn only_its_own_wake_reaches_a_wake_socket() {
        let waker = WakeSocket::bind().expect("wake socket");
        let stray = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("stray bind");
        stray
            .connect(waker.0.local_addr().expect("local address"))
            .expect("connect");
        stray.send(&[1]).expect("send");
        #[cfg(unix)]
        {
            stray
                .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .expect("read timeout");
            assert_eq!(
                stray.recv(&mut [0u8; 1]).map_err(|e| e.kind()),
                Err(io::ErrorKind::ConnectionRefused),
                "the stray datagram found a receiver"
            );
        }
        let unread = || waker.0.recv(&mut [0u8; 1]).map_err(|e| e.kind());
        assert_eq!(unread(), Err(io::ErrorKind::WouldBlock));

        let read = |remaining| {
            let deadline = crate::runtime::time::deadline_from_now(remaining);
            loop {
                let mut byte = [0u8; 1];
                match waker.0.recv(&mut byte) {
                    Ok(_) => return Some(byte[0]),
                    Err(e)
                        if e.kind() == io::ErrorKind::WouldBlock
                            && std::time::Instant::now() < deadline =>
                    {
                        std::thread::yield_now();
                    }
                    Err(_) => return None,
                }
            }
        };
        waker.wake();
        fact_budget::barrier::until("the wake socket", |b| *b == 1, |b| *b == 0, read);

        waker.wake();
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while let Err(e) = waker.0.peek(&mut [0u8; 1]) {
            assert!(
                e.kind() == io::ErrorKind::WouldBlock && std::time::Instant::now() < deadline,
                "the wake never arrived: {e}"
            );
        }
        waker.drain();
        assert_eq!(unread(), Err(io::ErrorKind::WouldBlock), "drained");
    }

    /// Of two collectors on one port, the one left after the other is woken
    /// and dropped still receives every unicast datagram sent to the port,
    /// from any source port.
    #[test]
    fn a_collector_left_on_its_port_receives_its_unicast() {
        let lease = own_number();
        let port = lease.port;
        let kept = CollectorUdpSocket::bind_v4(port).expect("collector bind");
        let dropped = CollectorUdpSocket::bind_v4(port).expect("second collector bind");
        dropped.wake();
        drop(dropped);
        let sent: Vec<Vec<u8>> = (0..16u8).map(|i| vec![b'U', i]).collect();
        for body in &sent {
            let tx = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("tx");
            tx.send_to(body, (Ipv4Addr::LOCALHOST, port)).expect("send");
        }
        let mut got = Vec::new();
        let mut buf = [0u8; 64];
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while got.len() < sent.len() {
            if let Some(d) = kept.recv(&mut buf).expect("recv") {
                got.push(buf[..d.n].to_vec());
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the kept collector read {} of {}",
                got.len(),
                sent.len()
            );
        }
        got.sort();
        assert_eq!(got, sent);
    }

    /// A Ready-arm send that finds the send buffer full waits for room, as
    /// the Pump arm's blocking socket does, on each send path, and the burst
    /// arrives whole.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn a_ready_arm_send_waits_for_room_in_the_send_buffer() {
        const BURST: u32 = 60;
        let poller = crate::runtime::readiness::Poller::new("TSRCH", ThreadPriority::Medium)
            .expect("poller");
        let sock = SearchUdpSocket::bind_ephemeral_on(false, &poller).expect("Ready-arm socket");
        let group = Ipv4Addr::new(224, 0, 9, 42);
        let rx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("receiver");
        rx.join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
            .expect("join on loopback");
        rx.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("receiver timeout");
        let port = rx.local_addr().expect("receiver address").port();
        let unicast = SocketAddr::from((Ipv4Addr::LOCALHOST, port));

        for n in 0..BURST {
            sys::full_send_buffer::set(2);
            let datagram = n.to_be_bytes();
            let sent = match n % 3 {
                0 => sock.send_to(&datagram, unicast).await,
                1 => sock.fanout_to(&datagram, unicast, &[]).await,
                _ => {
                    let to = std::net::SocketAddrV4::new(group, port);
                    sock.send_multicast_v4(&datagram, to, 1, Ipv4Addr::LOCALHOST)
                        .await
                }
            };
            if let Err(e) = sent {
                panic!("send {n} found the buffer full and failed: {e}");
            }
            assert_eq!(
                sys::full_send_buffer::left(),
                0,
                "send {n} went around the Ready arm's send"
            );
        }

        let mut seen = vec![false; BURST as usize];
        let mut buf = [0u8; 16];
        for _ in 0..BURST {
            let (len, _) = rx.recv_from(&mut buf).expect("every datagram arrives");
            let n = u32::from_be_bytes(buf[..len].try_into().expect("a 4-byte datagram"));
            seen[n as usize] = true;
        }
        assert!(seen.iter().all(|&s| s), "missing: {seen:?}");
    }

    /// Park both `tasks`, each under a waker of its own, run `then`, and
    /// drive each to completion as it is woken. Panics if a parked task is
    /// never woken.
    #[cfg(all(exec_backend, unix))]
    fn two_parked_tasks_complete<F: std::future::Future>(
        mut tasks: [std::pin::Pin<Box<F>>; 2],
        then: impl FnOnce(),
    ) -> Vec<F::Output> {
        use std::task::{Context, Poll, Wake, Waker};

        struct Woken(std::sync::mpsc::Sender<usize>, usize);
        impl Wake for Woken {
            fn wake(self: std::sync::Arc<Self>) {
                let _ = self.0.send(self.1);
            }
        }

        let (woken_tx, woken) = std::sync::mpsc::channel();
        let wakers: Vec<Waker> = (0..2)
            .map(|i| std::sync::Arc::new(Woken(woken_tx.clone(), i)).into())
            .collect();
        for (i, t) in tasks.iter_mut().enumerate() {
            assert!(
                t.as_mut()
                    .poll(&mut Context::from_waker(&wakers[i]))
                    .is_pending(),
                "task {i} parks"
            );
        }
        then();
        let mut done: [Option<F::Output>; 2] = [None, None];
        while done.iter().any(Option::is_none) {
            let i = woken
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| {
                    panic!(
                        "done {:?}; a parked task is never woken",
                        done.each_ref().map(Option::is_some)
                    )
                });
            if done[i].is_none()
                && let Poll::Ready(out) =
                    tasks[i].as_mut().poll(&mut Context::from_waker(&wakers[i]))
            {
                done[i] = Some(out);
            }
        }
        done.into_iter().flatten().collect()
    }

    /// Two receivers parked in `recv` on one Ready-arm socket each take a
    /// datagram, as on the Pump arm: the second to park does not leave the
    /// first unwoken.
    #[cfg(all(exec_backend, unix))]
    #[test]
    fn two_parked_ready_arm_receivers_each_take_a_datagram() {
        let poller = crate::runtime::readiness::Poller::new("TSRCH", ThreadPriority::Medium)
            .expect("poller");
        let sock = SearchUdpSocket::bind_ephemeral_on(false, &poller).expect("Ready-arm socket");
        let port = sock.local_addrs()[0].port();
        let [mut buf0, mut buf1] = [[0u8; 4]; 2];
        let got = two_parked_tasks_complete(
            [
                Box::pin(sock.recv(&mut buf0)),
                Box::pin(sock.recv(&mut buf1)),
            ],
            || {
                let tx = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("sender");
                for n in 0..2u8 {
                    tx.send_to(&[n], (Ipv4Addr::LOCALHOST, port)).expect("send");
                }
            },
        );
        for d in got {
            assert_eq!(d.expect("recv").n, 1);
        }
    }

    /// The send direction of the same: two senders that both found the send
    /// buffer full each send once there is room.
    #[cfg(all(exec_backend, unix))]
    #[test]
    fn two_parked_ready_arm_senders_each_send() {
        let poller = crate::runtime::readiness::Poller::new("TSRCH", ThreadPriority::Medium)
            .expect("poller");
        let sock = SearchUdpSocket::bind_ephemeral_on(false, &poller).expect("Ready-arm socket");
        let rx = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("receiver");
        let to = rx.local_addr().expect("receiver address");
        sys::full_send_buffer::set(2);
        let sent = two_parked_tasks_complete(
            [
                Box::pin(sock.send_to(&[0], to)),
                Box::pin(sock.send_to(&[1], to)),
            ],
            || {},
        );
        for s in sent {
            assert_eq!(s.expect("send"), 1);
        }
    }

    /// A Ready-arm socket whose poller has stopped says so with
    /// `BrokenPipe`, the kind a Pump arm whose pump is gone reports, in each
    /// direction.
    #[cfg(all(exec_backend, unix))]
    #[epics_macros_rs::epics_test]
    async fn a_ready_arm_socket_whose_poller_stopped_reports_broken_pipe() {
        let poller = crate::runtime::readiness::Poller::new("TSRCH", ThreadPriority::Medium)
            .expect("poller");
        let sock = SearchUdpSocket::bind_ephemeral_on(false, &poller).expect("Ready-arm socket");
        poller.shutdown();
        let mut buf = [0u8; 4];
        let recv = sock.recv(&mut buf).await.expect_err("nothing to receive");
        assert_eq!(recv.kind(), io::ErrorKind::BrokenPipe, "{recv}");
        sys::full_send_buffer::set(1);
        let send = sock
            .send_to(&[0], SocketAddr::from((Ipv4Addr::LOCALHOST, 9)))
            .await
            .expect_err("the send buffer is full");
        assert_eq!(send.kind(), io::ErrorKind::BrokenPipe, "{send}");
    }

    /// What the pump queued before it ended is read in order, and then both
    /// reads say that it ended.
    #[cfg(exec_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_pump_that_ended_is_reported_after_what_it_queued() {
        let sock = bind();
        let port = sock.local_addrs()[0].port();
        let tx = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("sender");
        for n in 0..3u8 {
            tx.send_to(&[n], (Ipv4Addr::LOCALHOST, port)).expect("send");
        }
        sock.0.end_pump(3);
        let mut buf = [0u8; 4];
        for n in 0..3u8 {
            let d = sock.recv(&mut buf).await.expect("a queued datagram");
            assert_eq!(buf[..d.n], [n]);
        }
        let awaited = sock.recv(&mut buf).await.expect_err("the pump ended");
        assert_eq!(awaited.kind(), io::ErrorKind::BrokenPipe, "{awaited}");
        let polled = sock.try_recv(&mut buf).expect_err("the pump ended");
        assert_eq!(polled.kind(), io::ErrorKind::BrokenPipe, "{polled}");
    }

    /// The search socket sets no reuse option, as pvxs `searchTx4` and libca
    /// `udpiiu`: a fanout socket cannot join its port and take its replies.
    #[epics_macros_rs::epics_test]
    async fn a_fanout_socket_cannot_join_the_search_port() {
        let sock = bind();
        let addrs: Vec<SocketAddr> = sock
            .local_addrs()
            .into_iter()
            .filter(|a| a.is_ipv4())
            .collect();
        assert!(!addrs.is_empty(), "an IPv4 SEARCH address");
        for addr in addrs {
            let s = socket2::Socket::new(
                socket2::Domain::IPV4,
                socket2::Type::DGRAM,
                Some(socket2::Protocol::UDP),
            )
            .unwrap();
            s.set_reuse_address(true).unwrap();
            #[cfg(unix)]
            s.set_reuse_port(true).unwrap();
            assert!(
                s.bind(&addr.into()).is_err(),
                "a fanout socket joined {addr}"
            );
        }
    }

    /// Round-trip one datagram through the arm this build selected — the
    /// receive path is a reactor registration on one backend and a pump thread
    /// on the other, and this is the assertion that does not care which.
    #[epics_macros_rs::epics_test]
    async fn round_trips_a_datagram_to_itself() {
        let sock = bind();
        let port = sock
            .local_addrs()
            .iter()
            .find(|a| a.is_ipv4())
            .expect("an IPv4 SEARCH address")
            .port();
        let dest = SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, port));

        sock.send_to(b"CA-SEARCH", dest).await.expect("send_to");
        let mut buf = [0u8; 64];
        let dg =
            crate::runtime::task::timeout(std::time::Duration::from_secs(5), sock.recv(&mut buf))
                .await
                .expect("a datagram sent to ourselves arrives")
                .expect("recv");
        assert_eq!(&buf[..dg.n], b"CA-SEARCH");
        assert_eq!(dg.drops, 0, "a single quiet datagram overflows nothing");
    }

    /// A group whose interface is refused does not leave by the one the
    /// socket was last given.
    #[epics_macros_rs::epics_test]
    async fn a_group_whose_interface_is_refused_is_not_sent() {
        let group = Ipv4Addr::new(224, 0, 9, 42);
        let rx = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("receiver");
        rx.join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
            .expect("join on loopback");
        rx.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("receiver timeout");
        let port = rx.local_addr().expect("receiver address").port();
        let to = SocketAddrV4::new(group, port);
        let sock = bind();
        sock.send_multicast_v4(b"by lo", to, 1, Ipv4Addr::LOCALHOST)
            .await
            .expect("loopback takes a group");
        sock.send_multicast_v4(b"by none", to, 1, Ipv4Addr::new(203, 0, 113, 99))
            .await
            .expect_err("no interface has that address");
        sock.send_to(b"end", (Ipv4Addr::LOCALHOST, port).into())
            .await
            .expect("send");
        assert_eq!(datagrams_until_end(&rx), [b"by lo"]);
    }

    /// What `rx` reads before an `end`.
    fn datagrams_until_end(rx: &std::net::UdpSocket) -> Vec<Vec<u8>> {
        let mut buf = [0u8; 16];
        std::iter::from_fn(|| {
            let n = rx.recv(&mut buf).expect("a datagram");
            (&buf[..n] != b"end").then(|| buf[..n].to_vec())
        })
        .collect()
    }

    // ── IPv6 ────────────────────────────────────────────────────────────

    /// The v6 cases need an IPv6 stack and a routable `::1`; a host without
    /// them fails here, because an early return would score as a pass.
    fn bind_v6() -> SearchUdpSocketV6 {
        SearchUdpSocketV6::bind_search(&bind(), "test-PVAC-UDP6", ThreadPriority::Medium)
            .expect("these tests need an IPv6 stack (and `::1` on loopback)")
    }

    /// The v6 counterpart of [`binds_and_reports_a_local_address`], and the
    /// property this whole type was added for: on `exec_backend` the answer
    /// used to be "no socket exists", by construction.
    #[epics_macros_rs::epics_test]
    async fn v6_binds_and_reports_a_local_address() {
        let sock = bind_v6();
        let addrs = sock.local_addrs();
        assert!(!addrs.is_empty(), "a bound v6 SEARCH socket has an address");
        for a in &addrs {
            assert!(a.is_ipv6(), "an AF_INET6 bind reports a v6 address: {a}");
            assert_ne!(a.port(), 0, "ephemeral bind assigns a real port: {a}");
        }
    }

    /// The v6 half of [`a_fanout_socket_cannot_join_the_search_port`], on one
    /// address, where Windows lets a socket bind beside a plain `[::]` one. So
    /// does a BSD kernel, which has no option against it.
    #[epics_macros_rs::epics_test]
    async fn v6_a_fanout_socket_cannot_join_the_search_port() {
        let sock = bind_v6();
        let ip = if cfg!(any(target_os = "linux", windows)) {
            Ipv6Addr::LOCALHOST
        } else {
            Ipv6Addr::UNSPECIFIED
        };
        let addr = SocketAddr::from((ip, sock.local_addrs()[0].port()));
        let s = socket2::Socket::new(
            socket2::Domain::IPV6,
            socket2::Type::DGRAM,
            Some(socket2::Protocol::UDP),
        )
        .unwrap();
        s.set_reuse_address(true).unwrap();
        #[cfg(unix)]
        s.set_reuse_port(true).unwrap();
        assert!(
            s.bind(&addr.into()).is_err(),
            "a fanout socket joined {addr}"
        );
    }

    /// The v6 half of [`a_group_whose_interface_is_refused_is_not_sent`], sent
    /// to `::1`: a loopback without a route for groups takes none.
    #[epics_macros_rs::epics_test]
    async fn v6_an_interface_that_is_refused_sends_nothing() {
        let rx = std::net::UdpSocket::bind((Ipv6Addr::LOCALHOST, 0)).expect("receiver");
        rx.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("receiver timeout");
        let to = SocketAddrV6::new(Ipv6Addr::LOCALHOST, rx.local_addr().unwrap().port(), 0, 0);
        let sock = bind_v6();
        sock.send_multicast_v6(b"by any", to, 1, 0)
            .await
            .expect("no interface is named");
        sock.send_multicast_v6(b"by none", to, 1, i32::MAX as u32)
            .await
            .expect_err("no interface has that index");
        sock.send_to(b"end", to.into()).await.expect("send");
        assert_eq!(datagrams_until_end(&rx), [b"by any"]);
    }

    /// Beside the v4 socket on its number, or, where a stranger holds that, on
    /// another: the search goes on over IPv6.
    #[epics_macros_rs::epics_test]
    async fn v6_binds_beside_the_v4_socket() {
        let beside = |v4: &SearchUdpSocket| {
            let v6 = SearchUdpSocketV6::bind_search(v4, "test-PVAC-UDP6", ThreadPriority::Medium)
                .expect("these tests need an IPv6 stack");
            (v6.local_addrs()[0].port(), v6)
        };
        let hold = |port: u16| {
            let udp = Some(socket2::Protocol::UDP);
            let s = socket2::Socket::new(socket2::Domain::IPV6, socket2::Type::DGRAM, udp).unwrap();
            s.set_only_v6(true).unwrap();
            let held = s.bind(&SocketAddr::from((Ipv6Addr::UNSPECIFIED, port)).into());
            held.map(|()| s)
        };

        let v4 = bind();
        let (port, _v6) = beside(&v4);
        assert!(
            port == v4.port() || hold(v4.port()).is_err(),
            "[::]:{port} beside {}, which is free on IPv6",
            v4.port()
        );

        let v4 = bind();
        let _held = hold(v4.port());
        let (port, v6) = beside(&v4);
        assert_ne!(port, v4.port());
        v6.send_to(b"PVA-SEARCH6", (Ipv6Addr::LOCALHOST, port).into())
            .await
            .expect("send");
        let mut buf = [0u8; 64];
        let dg = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, v6.recv(&mut buf))
            .await
            .expect("a datagram sent to ourselves arrives")
            .expect("recv");
        assert_eq!(&buf[..dg.n], b"PVA-SEARCH6");
    }

    /// Round-trip over `::1`, through whichever receive path this build
    /// selected — the reactor on one arm, the shared pump thread on the other.
    #[epics_macros_rs::epics_test]
    async fn v6_round_trips_a_datagram_to_itself() {
        let sock = bind_v6();
        let port = sock.local_addrs()[0].port();
        let dest = SocketAddr::from((Ipv6Addr::LOCALHOST, port));

        sock.send_to(b"PVA-SEARCH6", dest)
            .await
            .expect("`::1` must be routable on this host");
        let mut buf = [0u8; 64];
        let dg =
            crate::runtime::task::timeout(std::time::Duration::from_secs(5), sock.recv(&mut buf))
                .await
                .expect("a datagram sent to ourselves arrives")
                .expect("recv");
        assert_eq!(&buf[..dg.n], b"PVA-SEARCH6");
        assert_eq!(
            dg.iface_ip, None,
            "a single v6 socket attributes no receiving NIC"
        );
    }

    /// `IPV6_V6ONLY` holds, which is what keeps the v6 SEARCH socket out of
    /// the v4 port space the v4 SEARCH socket owns.
    ///
    /// Asserted through behaviour rather than by reading the option back, and
    /// twice, because either witness alone can pass vacuously: the same port
    /// must still be *bindable* in the v4 family (a dual-stack `[::]` bind
    /// reserves both, so this is `EADDRINUSE` when the option is lost), and a
    /// v4 datagram delivered to it must leave the v6 socket silent.
    #[epics_macros_rs::epics_test]
    async fn v6_socket_does_not_take_v4_mapped_traffic() {
        // The v4 bind below can fail for two unrelated reasons: the v6 socket
        // reserved both halves (the defect under test), or some unrelated
        // process already holds that number in the v4 space — the kernel
        // picks the v6 ephemeral port from the v6 space and does not consult
        // the v4 one. Only the first reproduces on every port, so try several
        // and let the assertion speak for the cause that survives them all.
        const PORTS: usize = 8;
        let mut held = None;
        for attempt in 1..=PORTS {
            let v6 = bind_v6();
            let port = v6.local_addrs()[0].port();
            match std::net::UdpSocket::bind((std::net::Ipv4Addr::LOCALHOST, port)) {
                Ok(v4) => {
                    held = Some((v6, v4, port));
                    break;
                }
                Err(e) => assert!(
                    attempt < PORTS,
                    "the v4 half of the port was unavailable on all {PORTS} ports tried, so \
                     this is not an unrelated v4 socket: the v6 SEARCH socket bound \
                     dual-stack and IPV6_V6ONLY was lost ({e})"
                ),
            }
        }
        let (v6, v4, port) = held.expect("the loop either bound or asserted");
        v4.set_read_timeout(Some(std::time::Duration::from_secs(5)))
            .expect("read timeout");

        let dest = SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, port));
        v4.send_to(b"V4-ONLY", dest).expect("v4 send_to");

        // Blocking, but the datagram is already queued by the send above, so
        // this returns without parking anything.
        let mut buf = [0u8; 64];
        let (n, _) = v4
            .recv_from(&mut buf)
            .expect("the v4 socket receives its own datagram");
        assert_eq!(&buf[..n], b"V4-ONLY");

        let mut v6buf = [0u8; 64];
        let leaked = crate::runtime::task::timeout(
            std::time::Duration::from_millis(300),
            v6.recv(&mut v6buf),
        )
        .await;
        assert!(
            leaked.is_err(),
            "IPV6_V6ONLY must keep the v4-mapped copy off the v6 socket"
        );
    }
}
