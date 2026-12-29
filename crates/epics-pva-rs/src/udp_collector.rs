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
use std::time::{Duration, Instant};

use epics_base_rs::runtime::sync::mpsc;
use parking_lot::Mutex;
use tracing::debug;

#[cfg(target_os = "linux")]
use epics_base_rs::net::iface_map::IfaceChanges;
use epics_base_rs::net::search_udp::{CollectedDatagram, CollectorUdpSocket, Membership};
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
const IFACE_RECHECK: Duration = Duration::from_secs(15);

/// The same after a failed reading or an answer that could not leave from its
/// address, and for a datagram that came in on an interface the last one did
/// not list.
const IFACE_RETRY: Duration = Duration::from_secs(1);

/// The same while a listed address is on no interface, once they changed: a
/// reading takes milliseconds on a host with many. A SEARCH may be answered as
/// if the address still were on none for this long after it is back, and for
/// [`IFACE_RETRY`] where the OS tells of no change.
const IFACE_MISSING: Duration = Duration::from_millis(100);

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

    /// `addr` on the interface its scope names.
    pub(crate) fn of(addr: SocketAddr) -> Self {
        let ifindex = match addr {
            SocketAddr::V4(_) => 0,
            SocketAddr::V6(addr) => addr.scope_id(),
        };
        Self {
            ip: addr.ip(),
            ifindex,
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

/// An address as it was asked for. One that names an interface is on that
/// index whenever it is held there, as what listens for TCP is, and else on
/// the interface that has the name of the one it was on last.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ListedAddr {
    asked: Dest,
    at: Dest,
    /// An address says its interface by index alone.
    iface: Option<String>,
}

impl From<Dest> for ListedAddr {
    fn from(asked: Dest) -> Self {
        Self {
            asked,
            at: asked,
            iface: None,
        }
    }
}

impl ListedAddr {
    /// [`Members::renew`]'s, at each reading.
    fn place(&mut self, host: &Host) {
        if host.has(self.asked) {
            self.at = self.asked;
        }
        let mut indexes = host.indexes.iter();
        match &self.iface {
            Some(iface) if !host.has(self.at) => {
                if let Some((_, index)) = indexes.find(|(name, _)| name == iface) {
                    self.at.ifindex = *index;
                }
            }
            _ => {
                if let Some((name, _)) = indexes.find(|(_, index)| *index == self.at.ifindex) {
                    self.iface = Some(name.clone());
                }
            }
        }
    }

    /// Whether it is on another interface than the one asked for.
    fn moved(&self) -> bool {
        self.at != self.asked
    }
}

/// [`Dests`], each as it was asked for: what it takes is looked up in the
/// interfaces as last read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Takes {
    Any,
    Only(Vec<Asked>),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Asked {
    Addr(ListedAddr),
    /// This address of the host and the broadcast addresses it has there.
    Nic(Ipv4Addr),
    Group(McastGroup),
}

impl Asked {
    fn takes(&self, dest: Dest, host: Option<&Host>) -> bool {
        match self {
            Self::Addr(asked) => asked.at.matches(dest),
            Self::Nic(ip) => {
                dest.ip == *ip || host.is_some_and(|host| host.is_broadcast_of(*ip, dest.ip))
            }
            Self::Group(group) => {
                dest.ip == group.group
                    && match &group.iface {
                        None => true,
                        Some(iface) => {
                            let on = host.and_then(|host| {
                                host.on(group.group, iface).map(Membership::index)
                            });
                            dest.ifindex == 0
                                || on.is_some_and(|index| [0, dest.ifindex].contains(&index))
                        }
                    }
            }
        }
    }

    /// Whether it is an address that takes what it does by the interface it is
    /// on, and is on none.
    fn is_missing(&self, host: &Host) -> bool {
        match self {
            Self::Addr(asked) => asked.at.ifindex != 0 && !host.has(asked.at),
            Self::Nic(ip) => !host.has(Dest::anywhere(*ip)),
            Self::Group(_) => false,
        }
    }

    /// Where a build that reads no destination binds for this alone.
    fn bind_addr(&self, port: u16) -> io::Result<SocketAddr> {
        let dest = match self {
            Self::Addr(asked) => asked.at,
            Self::Nic(ip) => Dest::anywhere(*ip),
            Self::Group(McastGroup { group, iface: None }) => Dest::anywhere(*group),
            Self::Group(McastGroup {
                group,
                iface: Some(iface),
            }) => Dest {
                ip: *group,
                ifindex: Host::read()?.named(iface).map_or(0, |i| i.0),
            },
        };
        Ok(dest.socket_addr(port))
    }
}

/// A multicast group as an address list asks for it: on the interface its
/// `@iface` names, whichever that is now, or on every one. While the host
/// has none of that name it is on the one the group is routed to, where
/// pvxs joins it for good.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub(crate) struct McastGroup {
    pub(crate) group: IpAddr,
    pub(crate) iface: Option<String>,
}

impl McastGroup {
    /// The groups of `listed`, then under `expand` those of `dests`, pvxs
    /// `addGroups` (`config.cpp:310-335`): the server's interfaces and
    /// `auto_beacon` beacon destinations, or the client's interfaces and
    /// `autoAddrList` address list (`:517`, `:642`).
    pub(crate) fn asked(
        listed: &[crate::config::Endpoint],
        dests: &[crate::config::Endpoint],
        expand: bool,
    ) -> Vec<Self> {
        let dests = dests.iter().filter(|_| expand);
        let mut out = Vec::new();
        for ep in listed.iter().chain(dests) {
            let group = Self {
                group: ep.addr.ip(),
                iface: ep.iface.clone(),
            };
            if group.group.is_multicast() && !out.contains(&group) {
                out.push(group);
            }
        }
        out
    }
}

impl std::fmt::Display for McastGroup {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.iface {
            Some(iface) => write!(f, "{} on interface {iface}", self.group),
            None => write!(f, "{}", self.group),
        }
    }
}

impl From<Dests> for Takes {
    fn from(dests: Dests) -> Self {
        match dests {
            Dests::Any => Self::Any,
            Dests::Only(ips) => Self::Only(
                ips.into_iter()
                    .map(|ip| Asked::Addr(Dest::anywhere(ip).into()))
                    .collect(),
            ),
        }
    }
}

impl Takes {
    fn take(&self, dest: Option<Dest>, host: Option<&Host>) -> bool {
        match self {
            Self::Any => true,
            Self::Only(asked) => {
                dest.is_some_and(|dest| asked.iter().any(|asked| asked.takes(dest, host)))
            }
        }
    }

    /// The address the collector for these is bound to, and what its
    /// listener takes there. Where the build reads no destination, a
    /// listener of one address takes it by its own collector bound to it,
    /// and one of several is refused.
    fn scope(self, family: Family, port: u16, reads_dest: bool) -> io::Result<(SocketAddr, Self)> {
        match self {
            Self::Only(asked) if !reads_dest => match &asked[..] {
                [asked] => Ok((asked.bind_addr(port)?, Self::Any)),
                _ => Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    "this build reads no UDP destination, so it listens on one address a socket",
                )),
            },
            takes => Ok((SocketAddr::new(family.any(), port), takes)),
        }
    }
}

/// The addresses a server accepts circuits on: every one, or these. A
/// SEARCH_RESPONSE names none, so a client connects to the one it came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Listened {
    Any,
    /// Of [`Self::only`].
    Only(Vec<ListedAddr>),
}

impl Listened {
    /// The addresses TCP listeners were bound to. The kernel binds one of a
    /// link-local address to the interface, by index and for good, and one of
    /// any other address to none, whatever its scope.
    pub(crate) fn only(addrs: &[SocketAddr]) -> Self {
        let bound = addrs.iter().map(|addr| match addr {
            SocketAddr::V6(on) if on.ip().is_unicast_link_local() => Dest::of(*addr),
            _ => Dest::anywhere(addr.ip()),
        });
        Self::Only(bound.map(ListedAddr::from).collect())
    }

    /// [`Entry::place`]'s.
    fn place(&mut self, host: &Host) {
        if let Self::Only(addrs) = self {
            addrs.iter_mut().for_each(|addr| addr.place(host));
        }
    }

    /// The addresses the answer to `search` may leave from, the best first:
    /// those of these an interface holds, one that accepts circuits there
    /// before one that moved away from its listener, then on the interface it
    /// came in on before any other. An arrival interface that is not known
    /// counts as each. Without an interface list, all are tried.
    fn sources(&self, search: &Received, host: Option<&Host>) -> Vec<IpAddr> {
        let from = search.from;
        let Self::Only(addrs) = self else {
            // The routing table can pick only an address listened on here.
            let from = from.ip;
            let any = match from {
                IpAddr::V4(_) => Family::V4.any(),
                IpAddr::V6(_) => Family::V6.any(),
            };
            return match from == any {
                true => vec![any],
                false => vec![from, any],
            };
        };
        let client = search.src.ip();
        let came_in_on = search.came_in_on();
        let mut usable: Vec<_> = addrs
            .iter()
            .filter(|addr| addr.at.ip.is_ipv4() == from.ip.is_ipv4())
            .filter_map(|addr| {
                let ip = addr.at.ip;
                let sent_to = addr.at.matches(from);
                let Some(host) = host else {
                    return Some((addr.moved(), !sent_to, false, false, ip));
                };
                let mut held = host.holders(addr.at).peekable();
                if !sent_to && held.peek().is_none() {
                    return None;
                }
                let here = came_in_on == 0 || held.any(|index| index == 0 || index == came_in_on);
                // Nothing leads a client on another link to one of these; one
                // on this host needs no link.
                let led_to = || match ip {
                    IpAddr::V6(ip) if ip.is_unicast_link_local() => false,
                    _ => host.has(Dest::anywhere(client)),
                };
                if !sent_to && !here && of_one_link(ip) && !led_to() {
                    return None;
                }
                let fits = match ip {
                    IpAddr::V4(ip) => search.dest.is_some_and(|d| host.is_broadcast_of(ip, d.ip)),
                    ip => of_one_link(ip) == of_one_link(client),
                };
                Some((addr.moved(), !sent_to, !here, !fits, ip))
            })
            .collect();
        usable.sort_by_key(|&(moved, sent_elsewhere, elsewhere, unfit, _)| {
            (moved, sent_elsewhere, elsewhere, unfit)
        });
        usable.into_iter().map(|(.., ip)| ip).collect()
    }

    /// Whether an address of `family` is on no interface.
    fn is_missing(&self, family: Family, host: &Host) -> bool {
        let Self::Only(addrs) = self else {
            return false;
        };
        let mut addrs = addrs.iter().map(|addr| addr.at);
        addrs.any(|at| at.ip.is_ipv4() == (family == Family::V4) && !host.has(at))
    }
}

/// Whether only the interface that holds `ip` leads to it.
fn of_one_link(ip: IpAddr) -> bool {
    ip.is_loopback()
        || match ip {
            IpAddr::V4(ip) => ip.is_link_local(),
            IpAddr::V6(ip) => ip.is_unicast_link_local(),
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

/// A [`Group`] its caller resolved, or one of an address list, which the
/// collector resolves at each reading of the interfaces.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Join {
    At(Group),
    Listed(McastGroup),
}

/// The host's interfaces as last read.
#[derive(Debug, Default)]
struct Host {
    /// Every interface, up or not, with an address or without, so that one
    /// that is down keeps what it joined.
    indexes: Vec<(String, u32)>,
    v4: Vec<HostV4>,
    #[cfg(not(epics_embedded_target))]
    v6: Vec<epics_base_rs::net::ExternalAddr>,
    /// The groups asked for on no interface of the host, where each is
    /// routed: [`Members::renew`]'s.
    routed: Vec<Membership>,
}

#[cfg(not(epics_embedded_target))]
type HostV4 = epics_base_rs::net::IfaceInfo;

/// The embedded targets number no interface: `index` is 0.
#[cfg(epics_embedded_target)]
#[derive(Debug)]
struct HostV4 {
    index: u32,
    name: String,
    ip: Ipv4Addr,
    broadcast: Option<Ipv4Addr>,
}

impl Host {
    #[cfg(not(epics_embedded_target))]
    fn read() -> io::Result<Self> {
        Ok(Self {
            indexes: epics_base_rs::net::iface_indexes()?,
            v4: epics_base_rs::net::IfaceMap::new()?.all(),
            v6: epics_base_rs::net::external_addrs()?
                .into_iter()
                .filter(|a| a.ip.is_ipv6())
                .collect(),
            routed: Vec::new(),
        })
    }

    #[cfg(epics_embedded_target)]
    fn read() -> io::Result<Self> {
        let v4: Vec<HostV4> = epics_base_rs::net::iface_v4::enumerate()?
            .into_iter()
            .map(|i| HostV4 {
                index: 0,
                ip: i.ip,
                broadcast: i.dest.filter(|_| i.is_broadcast()),
                name: i.name,
            })
            .collect();
        Ok(Self {
            indexes: v4.iter().map(|i| (i.name.clone(), i.index)).collect(),
            v4,
            routed: Vec::new(),
        })
    }

    /// The interface called `iface`, or holding the address `iface` spells.
    fn named(&self, iface: &str) -> Option<(u32, &str)> {
        let mut v4 = self.v4.iter().map(|i| (i.ip, i.index, i.name.as_str()));
        match iface.parse::<IpAddr>() {
            Ok(IpAddr::V4(ip)) => v4.find(|i| i.0 == ip).map(|i| (i.1, i.2)),
            #[cfg(not(epics_embedded_target))]
            Ok(ip) => {
                let held = self.v6.iter().find(|a| a.ip == ip);
                held.map(|a| (a.index, a.name.as_str()))
            }
            #[cfg(epics_embedded_target)]
            Ok(_) => None,
            // The second finds the label of an IPv4 alias (`eth0:1`).
            Err(_) => self
                .indexes
                .iter()
                .find(|(name, _)| name == iface)
                .map(|(name, index)| (*index, name.as_str()))
                .or_else(|| v4.find(|i| i.2 == iface).map(|i| (i.1, i.2))),
        }
    }

    /// Whether `dest` is the broadcast address of `ip` on one of the
    /// interfaces that hold it.
    fn is_broadcast_of(&self, ip: Ipv4Addr, dest: IpAddr) -> bool {
        let mut held = self.v4.iter().filter(|i| i.ip == ip);
        held.any(|i| i.broadcast.map(IpAddr::V4) == Some(dest))
    }

    /// The interfaces that hold `addr`.
    fn holders(&self, addr: Dest) -> impl Iterator<Item = u32> {
        let held = self.v4.iter().map(|i| (i.ip.into(), i.index));
        #[cfg(not(epics_embedded_target))]
        let held = held.chain(self.v6.iter().map(|a| (a.ip, a.index)));
        // Those targets list no IPv6 address, so one is taken as held.
        #[cfg(epics_embedded_target)]
        let held = held.chain(addr.ip.is_ipv6().then_some((addr.ip, 0)));
        // An interface with one address of 127.0.0.0/8 takes them all.
        let held_as = |ip: IpAddr| match ip {
            IpAddr::V4(ip) if ip.is_loopback() => Ipv4Addr::LOCALHOST.into(),
            ip => ip,
        };
        let addr = Dest {
            ip: held_as(addr.ip),
            ..addr
        };
        held.map(move |(ip, ifindex)| (held_as(ip), ifindex))
            .filter(move |&(ip, ifindex)| addr.matches(Dest { ip, ifindex }))
            .map(|(_, ifindex)| ifindex)
    }

    fn has(&self, addr: Dest) -> bool {
        self.holders(addr).next().is_some()
    }

    /// Where the caller of the public API asked for: an address stands for
    /// the interface that holds it now, none for the one it is routed to.
    fn at(&self, group: Group) -> Option<Membership> {
        match group {
            Group::V6 { group, index: 0 } => self.routed(group.into()),
            Group::V6 { group, index } => Some(Membership::V6 { group, index }),
            Group::V4 { group, iface } if iface.is_unspecified() => self.routed(group.into()),
            Group::V4 { group, iface } => {
                let on = self.v4.iter().find(|i| i.ip == iface);
                Membership::v4(group, on.map_or(0, |i| i.index), Some(iface))
            }
        }
    }

    /// Where a `group` listed for `iface` is: there, or else where it is
    /// routed.
    fn on(&self, group: IpAddr, iface: &str) -> Option<Membership> {
        self.named_at(group, iface).or_else(|| self.routed(group))
    }

    fn named_at(&self, group: IpAddr, iface: &str) -> Option<Membership> {
        let (index, name) = self.named(iface)?;
        self.membership(group, index, name)
    }

    fn routed(&self, group: IpAddr) -> Option<Membership> {
        let mut routed = self.routed.iter().copied();
        routed.find(|at| at.group() == group)
    }

    /// The group of `join` if that names no interface to join it on.
    fn unplaced(&self, join: &Join) -> Option<IpAddr> {
        match join {
            Join::At(Group::V4 { group, iface }) => {
                iface.is_unspecified().then_some(IpAddr::V4(*group))
            }
            Join::At(Group::V6 { group, index }) => (*index == 0).then_some(IpAddr::V6(*group)),
            Join::Listed(McastGroup { group, iface }) => {
                let iface = iface.as_ref()?;
                self.named_at(*group, iface).is_none().then_some(*group)
            }
        }
    }

    /// Read where `group` is routed now. With no route it stays where it
    /// was, in `before`, as on an interface that is down.
    fn route(&mut self, group: IpAddr, before: &[Membership]) -> io::Result<()> {
        let on = self.indexes.iter();
        let on = on.filter_map(|(name, index)| self.membership(group, *index, name));
        let at = Membership::routed(group, on).or_else(|e| {
            let stays = before.iter().find(|at| {
                let index = at.index();
                at.group() == group && (index == 0 || self.indexes.iter().any(|&(_, i)| i == index))
            });
            stays.copied().ok_or(e)
        })?;
        self.routed.push(at);
        Ok(())
    }

    /// `group` on interface `index`, called `name`.
    fn membership(&self, group: IpAddr, index: u32, name: &str) -> Option<Membership> {
        match group {
            IpAddr::V4(group) => {
                let first = self
                    .v4
                    .iter()
                    .filter(|i| i.index == index && (index != 0 || i.name == name))
                    .map(|i| i.ip)
                    .min_by_key(crate::config::iface::pvxs_v4_order);
                Membership::v4(group, index, first)
            }
            IpAddr::V6(group) => Some(Membership::V6 { group, index }),
        }
    }

    /// Every up interface with an address of `group`'s family.
    fn with_address(&self, group: IpAddr) -> Vec<(u32, &str)> {
        let mut on: Vec<(u32, &str)> = Vec::new();
        let mut push = |index: u32, name| {
            if !on
                .iter()
                .any(|&(i, n)| i == index && (index != 0 || n == name))
            {
                on.push((index, name));
            }
        };
        if group.is_ipv4() {
            self.v4.iter().for_each(|i| push(i.index, i.name.as_str()));
        } else {
            #[cfg(not(epics_embedded_target))]
            self.v6.iter().for_each(|a| push(a.index, a.name.as_str()));
            #[cfg(epics_embedded_target)]
            push(0, "");
        }
        on
    }

    /// The interface the host sends `group` out of, for the order of the
    /// joins: unlike [`Self::route`] this puts nothing on the link.
    fn route_to(&self, group: Ipv4Addr) -> Option<u32> {
        let socket = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).ok()?;
        socket.connect((group, 9)).ok()?;
        let from = socket.local_addr().ok()?.ip();
        self.v4.iter().find(|i| i.ip == from).map(|i| i.index)
    }

    /// What `group` is joined on now. One of `joined` on an interface that
    /// went down stays: the kernel takes it up again with the interface.
    fn resolve(&self, group: &McastGroup, joined: &[Membership]) -> Vec<Wanted> {
        if let Some(iface) = &group.iface {
            let at = self.on(group.group, iface);
            return Vec::from_iter(at.map(|at| Wanted::new(Turn::Named, at, group)));
        }
        let on = self.with_address(group.group);
        let routed = match group.group {
            IpAddr::V4(group) if on.len() > 1 => self.route_to(group),
            _ => None,
        };
        let up = on.iter().filter_map(|&(index, name)| {
            let turn = match routed {
                Some(routed) if routed == index => Turn::Routed,
                _ => Turn::Other(index),
            };
            let named = McastGroup {
                iface: Some(name.into()),
                ..group.clone()
            };
            let at = self.membership(group.group, index, name)?;
            Some(Wanted::new(turn, at, named))
        });
        let down = joined.iter().filter(|at| {
            at.group() == group.group
                && self.indexes.iter().any(|&(_, i)| i == at.index())
                && !on.iter().any(|&(i, _)| i == at.index())
        });
        up.chain(down.map(|&at| Wanted::new(Turn::Down, at, group)))
            .collect()
    }
}

/// Whose membership goes first: Linux gives a socket 20 IPv4 ones
/// (`net.ipv4.igmp_max_memberships`), and a group without an interface asks
/// for as many as the host has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Turn {
    Named,
    Routed,
    Other(u32),
    /// On an interface that is down, where nothing arrives.
    Down,
}

struct Wanted {
    turn: Turn,
    at: Membership,
    /// For the log.
    group: String,
}

impl Wanted {
    fn new(turn: Turn, at: Membership, group: impl std::fmt::Display) -> Self {
        let group = group.to_string();
        Self { turn, at, group }
    }
}

/// A collector's listeners and the memberships they need: the one owner of
/// what its socket is a member of.
#[derive(Default)]
struct Members {
    entries: Vec<Entry>,
    /// `None` until a reading succeeds.
    host: Option<Host>,
    /// Shared with [`Schedule::doubts`].
    doubts: Arc<Doubts>,
    joined: Vec<Membership>,
    /// The joins that failed the last time, so that one is logged once for
    /// as long as it fails.
    said: Vec<String>,
}

impl Members {
    fn add(&mut self, entry: Entry, host: io::Result<Host>, on: &Socket) {
        self.entries.push(entry);
        self.said.clear();
        self.renew(host, on);
    }

    /// Brings the memberships in line with `host`: the ones on an interface
    /// that came joined, those no listener asks for any more left. A failed
    /// reading keeps the last one.
    fn renew(&mut self, host: io::Result<Host>, on: &Socket) {
        let mut failed = Vec::new();
        let mut before = Vec::new();
        if let Some(host) = &mut self.host {
            before = std::mem::take(&mut host.routed);
        }
        match host {
            Ok(host) => self.host = Some(host),
            Err(e) if self.host.is_none() => failed.push(format!(
                "no interface list ({e}); a SEARCH sent to this host is not forwarded to its \
                 other processes, and no multicast group is joined"
            )),
            Err(e) => debug!("UDP collector on {}: interface list: {e}", on.port),
        }
        if let Some(host) = &self.host {
            self.entries.iter_mut().for_each(|e| e.place(host));
            let missing = self.entries.iter().any(|e| e.is_missing(on.family, host));
            self.doubts.missing.store(missing, Ordering::Release);
        }
        let read = self.host.is_some();
        let joins = self.entries.iter().flat_map(|e| &e.joins);
        let joins = joins.filter(|join| {
            let group = match join {
                Join::At(Group::V4 { group, .. }) => IpAddr::V4(*group),
                Join::At(Group::V6 { group, .. }) => IpAddr::V6(*group),
                Join::Listed(_) if !read => return false,
                Join::Listed(listed) => listed.group,
            };
            group.is_ipv4() == (on.family == Family::V4)
        });
        let mut none = Host::default();
        let host = self.host.as_mut().unwrap_or(&mut none);
        for join in joins.clone() {
            let Some(group) = host.unplaced(join) else {
                continue;
            };
            match (join, host.route(group, &before)) {
                (Join::At(_), Ok(())) => {}
                (Join::At(at), Err(e)) => failed.push(not_joined(at, e)),
                (Join::Listed(listed), Ok(())) => failed.push(format!(
                    "multicast group {listed}: no such interface to join it on; until there is \
                     one, it is joined where the routing table sends it"
                )),
                (Join::Listed(listed), Err(e)) => failed.push(not_joined(
                    listed,
                    format!("no such interface, and nowhere it is routed to: {e}"),
                )),
            }
        }
        let host = &*host;
        let mut wanted = Vec::new();
        for join in joins {
            match join {
                Join::At(at) => {
                    let on = host.at(*at);
                    wanted.extend(on.map(|on| Wanted::new(Turn::Named, on, at)));
                }
                Join::Listed(listed) => wanted.extend(host.resolve(listed, &self.joined)),
            }
        }
        wanted.sort_by_key(|w| w.turn);
        let mut asked: Vec<Wanted> = Vec::new();
        for w in wanted {
            if !asked.iter().any(|a| a.at == w.at) {
                asked.push(w);
            }
        }
        self.joined.retain(|at| {
            let wanted = asked.iter().any(|w| w.at == *at);
            if !wanted {
                let _ = on.socket.leave(*at);
            }
            wanted
        });
        // One joined already is asked for again: the kernel ends a membership
        // with its interface, and an index can come back as another one.
        for Wanted { turn, at, group } in &asked {
            let held = self.joined.contains(at);
            let mut done = on.socket.join(*at);
            while let Err(e) = &done
                && e.kind() == io::ErrorKind::QuotaExceeded
            {
                let later = |w: &&Wanted| w.turn > *turn && self.joined.contains(&w.at);
                let Some(last) = asked.iter().rev().find(later) else {
                    break;
                };
                let _ = on.socket.leave(last.at);
                self.joined.retain(|at| *at != last.at);
                done = on.socket.join(*at);
            }
            match done {
                Ok(()) if !held => self.joined.push(*at),
                Ok(()) => {}
                // Held, or not ours to leave: the ORIGIN_TAG group on loopback,
                // or one joined as another spelling of the same interface.
                Err(e) if e.kind() == io::ErrorKind::AddrInUse => {}
                Err(e) => failed.push(not_joined(group, e)),
            }
        }
        let before = std::mem::take(&mut self.said);
        for text in failed {
            if self.said.contains(&text) {
                continue;
            }
            if !before.contains(&text) {
                tracing::warn!("UDP collector on {}: {text}", on.port);
            }
            self.said.push(text);
        }
    }

    /// Queues `search` for each listener it is for that has an address its
    /// answer may leave from.
    fn search(&mut self, search: &Received, bytes: usize, port: u16) {
        let host = self.host.as_ref();
        for entry in &mut self.entries {
            let Deliver::Search(queue) = &mut entry.deliver else {
                continue;
            };
            if !entry.takes.take(search.dest, host) {
                continue;
            }
            let ips = queue.listened.sources(search, host);
            if !ips.is_empty() {
                let ifindex = search.from.ifindex;
                queue.offer(
                    search.answered_from(ReplyFrom { ips, ifindex }),
                    bytes,
                    port,
                );
            }
        }
    }

    fn beacon(&mut self, beacon: &Beacon, dest: Option<Dest>) {
        let host = self.host.as_ref();
        for entry in &mut self.entries {
            if let Deliver::Beacon(tx) = &entry.deliver
                && entry.takes.take(dest, host)
            {
                let _ = tx.try_send(beacon.clone());
            }
        }
    }

    fn remove(&mut self, id: u64) {
        self.entries.retain(|e| e.id != id);
    }
}

fn not_joined(group: impl std::fmt::Display, e: impl std::fmt::Display) -> String {
    format!("cannot join multicast group {group}: {e}; what is sent to it is not received there")
}

/// A SEARCH as a collector received it.
#[derive(Debug)]
struct Received {
    frame: Arc<[u8]>,
    src: SocketAddr,
    origin: Origin,
    /// The address it says to answer from, unspecified for none, and the
    /// interface to answer by, 0 for the one the routing table picks.
    from: Dest,
    dest: Option<Dest>,
}

impl Received {
    /// The interface, 0 where nothing says.
    fn came_in_on(&self) -> u32 {
        self.dest.map_or(self.from.ifindex, |dest| dest.ifindex)
    }

    fn answered_from(&self, reply_from: ReplyFrom) -> Search {
        Search {
            frame: self.frame.clone(),
            src: self.src,
            origin: self.origin,
            reply_from,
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
        self.search(family, port, dests.into(), at(joins), Listened::Any)
    }

    /// [`Self::on_search`], of an address list, by a server that accepts
    /// circuits on `listened`.
    pub(crate) fn on_search_of(
        &self,
        family: Family,
        port: u16,
        takes: Takes,
        joins: &[McastGroup],
        listened: Listened,
    ) -> io::Result<SearchListener> {
        self.search(family, port, takes, listed(joins), listened)
    }

    fn search(
        &self,
        family: Family,
        port: u16,
        takes: Takes,
        joins: Vec<Join>,
        listened: Listened,
    ) -> io::Result<SearchListener> {
        let (tx, rx) = mpsc::unbounded_channel();
        let held = Arc::<AtomicUsize>::default();
        let queue = SearchQueue {
            listened,
            tx,
            held: Arc::clone(&held),
            dropped: 0,
            logged: 0,
        };
        let listener = self.listen(family, port, takes, joins, Deliver::Search(queue))?;
        Ok(SearchListener {
            rx,
            held,
            port: listener.port(),
            hold: Arc::new(Mutex::new(Some(listener))),
        })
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
        self.listen(family, port, dests.into(), at(joins), Deliver::Beacon(to))
    }

    /// [`Self::on_beacon`] of every destination, joining an address list's
    /// groups.
    #[cfg(feature = "client")]
    pub(crate) fn on_beacon_of(
        &self,
        family: Family,
        port: u16,
        joins: &[McastGroup],
        to: mpsc::Sender<Beacon>,
    ) -> io::Result<Listener> {
        self.listen(family, port, Takes::Any, listed(joins), Deliver::Beacon(to))
    }

    fn listen(
        &self,
        family: Family,
        port: u16,
        takes: Takes,
        joins: Vec<Join>,
        deliver: Deliver,
    ) -> io::Result<Listener> {
        let (bind, takes) = takes.scope(family, port, self.0.reads_dest)?;
        let collector = self.collector(bind)?;
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        let entry = Entry {
            id,
            takes,
            joins,
            deliver,
        };
        let mut members = collector.members.lock();
        members.add(entry, Host::read(), &collector.socket);
        drop(members);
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

fn at(joins: &[Group]) -> Vec<Join> {
    joins.iter().copied().map(Join::At).collect()
}

fn listed(joins: &[McastGroup]) -> Vec<Join> {
    joins.iter().cloned().map(Join::Listed).collect()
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
        self.collector.members.lock().remove(self.id);
    }
}

/// A [`Listener`] for SEARCH and the queue it is delivered to.
pub struct SearchListener {
    rx: mpsc::UnboundedReceiver<Search>,
    /// The bytes of SEARCH queued, shared with the collector's
    /// [`SearchQueue`].
    held: Arc<AtomicUsize>,
    port: u16,
    hold: SearchHold,
}

/// A [`SearchListener`]'s [`Listener`], shared with its [`SearchStop`]s;
/// `None` once one of them has let go of it.
type SearchHold = Arc<Mutex<Option<Listener>>>;

/// Answers the SEARCHes of a [`SearchListener`] from its collector's socket.
#[derive(Clone)]
pub(crate) struct SearchAnswers {
    hold: SearchHold,
}

/// The last listener of a collector closes its socket, and does so inside
/// the lock, so that whoever finds `hold` empty finds the port free too.
fn let_go(hold: &SearchHold) {
    *hold.lock() = None;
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
        self.port
    }

    /// The SEARCHes delivered and not read yet.
    #[cfg(test)]
    pub(crate) fn queued(&self) -> usize {
        self.rx.len()
    }

    pub(crate) fn answers(&self) -> SearchAnswers {
        SearchAnswers {
            hold: Arc::clone(&self.hold),
        }
    }
}

impl SearchAnswers {
    /// Answer a SEARCH from the collector's socket, as pvxs's
    /// `UDPManager::Search::reply` does, leaving from the first of `from`
    /// the host still has where Linux lets it be named
    /// (`udp_collector.cpp:514-518`) and as the routing table chooses
    /// otherwise. An address may have left the host since the interfaces
    /// were read, which are then read again. A stopped listener answers
    /// nothing.
    ///
    /// The SEARCH names `dest`, and no answer may be multiplied: a group is
    /// refused here, a broadcast by the OS, the socket having no
    /// `SO_BROADCAST`.
    pub(crate) fn reply(
        &self,
        bytes: &[u8],
        dest: SocketAddr,
        from: &ReplyFrom,
    ) -> io::Result<usize> {
        if dest.ip().is_multicast() {
            return Err(io::ErrorKind::PermissionDenied.into());
        }
        let hold = self.hold.lock();
        let Some(Listener { collector, .. }) = &*hold else {
            return Err(io::ErrorKind::NotConnected.into());
        };
        #[cfg(not(target_os = "linux"))]
        {
            let _ = from;
            collector.socket.socket.send_to(bytes, dest)
        }
        #[cfg(target_os = "linux")]
        {
            use crate::server_native::search_engine::send_from;
            let socket = collector.socket.socket.socket();
            let outdated = || collector.doubts.refused.store(true, Ordering::Release);
            let mut unsent = None;
            for (nth, &ip) in from.ips.iter().enumerate() {
                // The interface it came in on may have no route to `dest`.
                let elsewhere = (from.ifindex != 0).then_some(0);
                for ifindex in std::iter::once(from.ifindex).chain(elsewhere) {
                    match send_from(socket, bytes, dest, ip, ifindex) {
                        // `ip` is gone (EINVAL before Linux 5.4 and for
                        // IPv6), or no route leads to `dest`.
                        Err(e)
                            if matches!(
                                e.raw_os_error(),
                                Some(libc::ENETUNREACH | libc::EINVAL | libc::ENODEV)
                            ) =>
                        {
                            unsent = Some(e);
                        }
                        sent => {
                            if nth > 0 {
                                outdated();
                            }
                            return sent;
                        }
                    }
                }
            }
            outdated();
            Err(unsent.unwrap_or_else(|| io::ErrorKind::AddrNotAvailable.into()))
        }
    }
}

impl SearchListener {
    /// A [`SearchStop`] for this listener.
    pub fn stop(&self) -> SearchStop {
        SearchStop {
            hold: Arc::clone(&self.hold),
        }
    }
}

impl Drop for SearchListener {
    fn drop(&mut self) {
        let_go(&self.hold);
    }
}

/// Stops its [`SearchListener`] when dropped, without the reader dropping
/// it: a reader waiting in [`SearchListener::blocking_recv`] gets `None`
/// once the queue is drained, and the port is free, unless another listener
/// of this process is on it.
pub struct SearchStop {
    hold: SearchHold,
}

impl Drop for SearchStop {
    fn drop(&mut self) {
        let_go(&self.hold);
    }
}

struct Entry {
    id: u64,
    takes: Takes,
    joins: Vec<Join>,
    deliver: Deliver,
}

impl Entry {
    fn place(&mut self, host: &Host) {
        if let Takes::Only(asked) = &mut self.takes {
            for asked in asked {
                if let Asked::Addr(addr) = asked {
                    addr.place(host);
                }
            }
        }
        if let Deliver::Search(queue) = &mut self.deliver {
            queue.listened.place(host);
        }
    }

    /// Whether an address of it on the collector of `family` is on no
    /// interface.
    fn is_missing(&self, family: Family, host: &Host) -> bool {
        let taken = match &self.takes {
            Takes::Any => false,
            Takes::Only(asked) => asked.iter().any(|asked| asked.is_missing(host)),
        };
        taken
            || match &self.deliver {
                Deliver::Search(queue) => queue.listened.is_missing(family, host),
                Deliver::Beacon(_) => false,
            }
    }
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
    listened: Listened,
    tx: mpsc::UnboundedSender<Search>,
    held: Arc<AtomicUsize>,
    dropped: u32,
    logged: u32,
}

impl SearchQueue {
    fn offer(&mut self, search: Search, bytes: usize, port: u16) {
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
        let _ = self.tx.send(search);
    }
}

struct Socket {
    port: u16,
    family: Family,
    socket: CollectorUdpSocket,
}

struct Collector {
    port: u16,
    socket: Arc<Socket>,
    members: Arc<Mutex<Members>>,
    /// Shared with [`Schedule::doubts`].
    #[cfg(target_os = "linux")]
    doubts: Arc<Doubts>,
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
        let socket = CollectorUdpSocket::bind(bind)?;
        let port = socket.local_addr()?.port();
        let doubts = Arc::<Doubts>::default();
        let mut schedule = Schedule::new(Arc::clone(&doubts));
        let mut routes = Routes {
            port,
            #[cfg(not(epics_embedded_target))]
            host: (bind.ip() == Family::V4.any()).then(HostRoutes::default),
        };
        let search_bytes = socket.recv_buffer_size().unwrap_or_else(|e| {
            debug!(
                "UDP collector on {port}: SO_RCVBUF: {e}; queues hold {SEARCH_BYTES_UNREAD} bytes"
            );
            SEARCH_BYTES_UNREAD
        });
        let socket = Arc::new(Socket {
            port,
            family,
            socket,
        });
        let members = Arc::new(Mutex::new(Members {
            doubts: Arc::clone(&doubts),
            ..Members::default()
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let (socket, members, stop) =
                (Arc::clone(&socket), Arc::clone(&members), Arc::clone(&stop));
            let charge = ThreadCharge::fixed(StackSizeClass::Medium);
            std::thread::Builder::new()
                .name("PVXUDP".into())
                .stack_size(StackSizeClass::Medium.bytes())
                .spawn(move || {
                    let _charge = charge;
                    let _ = enter_ioc_thread(PVXUDP_PRIORITY);
                    receive(
                        &socket,
                        &mut schedule,
                        &mut routes,
                        &members,
                        &stop,
                        search_bytes,
                    );
                })?
        };
        Ok(Self {
            port,
            socket,
            members,
            #[cfg(target_os = "linux")]
            doubts,
            stop,
            thread: Some(thread),
            _registry: registry,
        })
    }
}

impl Drop for Collector {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        self.socket.socket.wake();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// When a collector reads the host's interfaces: from the receiving thread,
/// which wakes without a datagram too, since a group on an interface not
/// joined yet brings none.
struct Schedule {
    doubts: Arc<Doubts>,
    last: Option<Reading>,
    /// Those not read yet; `None` where the OS tells of none.
    changes: Option<IfaceChanges>,
}

#[cfg(not(target_os = "linux"))]
enum IfaceChanges {}

#[cfg(not(target_os = "linux"))]
impl IfaceChanges {
    fn watch() -> io::Result<Self> {
        Err(io::ErrorKind::Unsupported.into())
    }

    fn any(&self) -> bool {
        match *self {}
    }
}

/// Why a collector's last reading of the interfaces may not hold for long.
#[derive(Default)]
struct Doubts {
    /// A listed address was on none, as [`Members::renew`] found.
    missing: AtomicBool,
    /// An answer since could not leave from its address, which may be gone or
    /// have no route to the client.
    refused: AtomicBool,
}

struct Reading {
    at: Instant,
    /// The interfaces it listed; `None` where it failed.
    listed: Option<Vec<u32>>,
}

impl Schedule {
    fn new(doubts: Arc<Doubts>) -> Self {
        let changes = IfaceChanges::watch();
        Self {
            doubts,
            last: None,
            changes: changes
                .inspect_err(|e| debug!("no notice of changed interfaces: {e}"))
                .ok(),
        }
    }

    /// Whether to read them now, a datagram having come in on `ifindex`, 0
    /// for none, for an address they had or a new one.
    fn due(&self, ifindex: u32, new_address: bool) -> bool {
        let Some(last) = &self.last else {
            return true;
        };
        let age = last.at.elapsed();
        age >= self.age(last, ifindex, new_address)
            || age >= IFACE_MISSING
                && self.doubts.missing.load(Ordering::Acquire)
                && self.changes.as_ref().is_some_and(IfaceChanges::any)
    }

    /// The age at which `last` is read again though nothing tells of a change.
    /// A peer can bring it down to [`IFACE_RETRY`], no further.
    fn age(&self, last: &Reading, ifindex: u32, new_address: bool) -> Duration {
        let untold = self.changes.is_none() && self.doubts.missing.load(Ordering::Acquire);
        match &last.listed {
            _ if untold || new_address => IFACE_RETRY,
            _ if self.doubts.refused.load(Ordering::Acquire) => IFACE_RETRY,
            Some(listed) if ifindex == 0 || listed.contains(&ifindex) => IFACE_RECHECK,
            _ => IFACE_RETRY,
        }
    }

    fn read(&mut self) -> io::Result<Host> {
        self.doubts.refused.store(false, Ordering::Release);
        let host = Host::read();
        self.last = Some(Reading {
            at: Instant::now(),
            listed: host
                .as_ref()
                .ok()
                .map(|host| host.indexes.iter().map(|&(_, index)| index).collect()),
        });
        host
    }
}

fn read_interfaces(
    on: &Socket,
    schedule: &mut Schedule,
    routes: &mut Routes,
    members: &Mutex<Members>,
) {
    let host = schedule.read();
    #[cfg(not(epics_embedded_target))]
    if let (Some(routes), Ok(host)) = (&mut routes.host, &host) {
        routes.take(&host.v4);
    }
    #[cfg(epics_embedded_target)]
    let _ = routes;
    members.lock().renew(host, on);
}

fn receive(
    on: &Socket,
    schedule: &mut Schedule,
    routes: &mut Routes,
    members: &Mutex<Members>,
    stop: &AtomicBool,
    search_bytes: usize,
) {
    let mut buf = vec![0u8; 0x10000];
    let mut drops = 0u32;
    while !stop.load(Ordering::Acquire) {
        let received = on.socket.recv(&mut buf);
        let (ifindex, new_address) = match &received {
            Ok(Some(datagram)) => (
                datagram.ifindex,
                routes.lacks_address_of(&buf[..datagram.n], datagram),
            ),
            _ => (0, false),
        };
        if schedule.due(ifindex, new_address) {
            read_interfaces(on, schedule, routes, members);
        }
        let datagram = match received {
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
            Routed::Forward(bytes) => routes.forward(&on.socket, &bytes, datagram.src),
            Routed::Search(s) => members.lock().search(&s, search_bytes, routes.port),
            Routed::Beacon(beacon, dest) => members.lock().beacon(&beacon, dest),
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
    Search(Received),
    /// With the destination a listener's [`Takes`] is matched against.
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
    Direct(Dest),
    /// With no destination to tell: the build or the OS reports none.
    Unknown,
}

struct Routes {
    port: u16,
    /// The v4 socket's; the v6 one forwards nothing and takes no tag.
    #[cfg(not(epics_embedded_target))]
    host: Option<HostRoutes>,
}

/// The host's IPv4 interfaces as last read, the receiving thread's.
#[cfg(not(epics_embedded_target))]
#[derive(Default)]
struct HostRoutes {
    ifaces: crate::server_native::search_engine::IfaceRoutes,
    loopback: Vec<u32>,
    local_v4: std::collections::HashSet<Ipv4Addr>,
    broadcasts: std::collections::HashSet<Ipv4Addr>,
}

#[cfg(not(epics_embedded_target))]
impl HostRoutes {
    fn take(&mut self, ifaces: &[epics_base_rs::net::IfaceInfo]) {
        self.ifaces = crate::server_native::search_engine::IfaceRoutes::new(ifaces);
        self.loopback = ifaces
            .iter()
            .filter(|i| i.ip.is_loopback() && i.index != 0)
            .map(|i| i.index)
            .collect();
        self.local_v4 = ifaces.iter().map(|i| i.ip).collect();
        self.broadcasts = ifaces
            .iter()
            .flat_map(|i| [i.broadcast, i.rx_broadcast()])
            .flatten()
            .collect();
    }

    /// Whether the host has an address that these do not: the one the
    /// datagram was sent to, or, by another server's reading, the one its
    /// ORIGIN_TAG names.
    fn lacks_address_of(&self, raw: &[u8], datagram: &CollectedDatagram) -> bool {
        let Some(IpAddr::V4(mut addr)) = datagram.dest else {
            return false;
        };
        if addr == epics_base_rs::net::ORIGIN_TAG_MCAST_GROUP
            && let Some((Some(origin), _)) = crate::codec::PvaCodec::try_peel_origin_tag(raw)
        {
            addr = origin;
        }
        !(addr.is_multicast()
            || addr.is_broadcast()
            || addr.is_loopback()
            || self.local_v4.contains(&addr)
            || self.broadcasts.contains(&addr))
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
            DestClass::Broadcast(ip) => Arrival::Direct(Dest::anywhere(ip)),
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
    Arrival::Direct(Dest {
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
        let arrival = match &self.host {
            Some(host) => host.arrival(datagram),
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
            let (origin, from) = match arrival {
                #[cfg(not(epics_embedded_target))]
                Arrival::Unicast(ip) => {
                    return crate::server_native::search_engine::origin_tag_forward(raw, src, ip)
                        .map_or(Routed::Drop, Routed::Forward);
                }
                Arrival::Direct(from) => (Origin::Direct, from),
                #[cfg(not(epics_embedded_target))]
                Arrival::Group => (Origin::Forwarded, Dest::anywhere(Ipv4Addr::UNSPECIFIED)),
                #[cfg(not(epics_embedded_target))]
                Arrival::Tagged(ip) => (Origin::FromOriginTag, Dest::anywhere(ip)),
                Arrival::Unknown => (Origin::Direct, Dest::anywhere(Ipv4Addr::UNSPECIFIED)),
            };
            return Routed::Search(Received {
                frame: Arc::from(raw),
                src,
                origin,
                from,
                dest,
            });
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

    fn collector_of(listener: &SearchListener) -> Arc<Collector> {
        let hold = listener.hold.lock();
        Arc::clone(&hold.as_ref().expect("not stopped").collector)
    }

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
        assert!(Takes::Any.take(Some(other), None));
        assert!(Takes::Any.take(None, None));
        let on_1 = Takes::Only(vec![Asked::Addr(at(1).into())]);
        assert!(on_1.take(Some(at(1)), None));
        assert!(
            !on_1.take(Some(at(2)), None),
            "the address on another interface"
        );
        assert!(on_1.take(Some(at(0)), None), "an interface no one reported");
        assert!(!on_1.take(Some(other), None));
        assert!(
            !on_1.take(None, None),
            "a datagram with no destination to tell is no address's"
        );
        assert!(Takes::from(Dests::Only(vec![ip])).take(Some(at(2)), None));
    }

    /// Interfaces by index, name, IPv4 address and broadcast address.
    #[cfg(not(epics_embedded_target))]
    fn host(ifaces: &[(u32, &str, [u8; 4], Option<[u8; 4]>)]) -> Host {
        Host {
            indexes: ifaces.iter().map(|i| (i.1.into(), i.0)).collect(),
            v4: ifaces
                .iter()
                .map(|&(index, name, ip, broadcast)| HostV4 {
                    index,
                    name: name.into(),
                    ip: ip.into(),
                    netmask: Ipv4Addr::new(255, 255, 255, 0),
                    broadcast: broadcast.map(Ipv4Addr::from),
                    up_non_loopback: true,
                })
                .collect(),
            v6: ifaces
                .iter()
                .map(|&(index, name, ..)| epics_base_rs::net::ExternalAddr {
                    name: name.into(),
                    index,
                    ip: Ipv6Addr::new(0xfe80, 0, 0, 0, 0, 0, 0, index as u16).into(),
                })
                .collect(),
            routed: Vec::new(),
        }
    }

    /// `group` joined on the interface `index`.
    #[cfg(not(epics_embedded_target))]
    fn to(group: &str, index: u32) -> Membership {
        match group.parse().expect("a group") {
            IpAddr::V4(group) => Membership::V4OnIndex { group, index },
            IpAddr::V6(group) => Membership::V6 { group, index },
        }
    }

    fn group(group: &str, iface: Option<&str>) -> McastGroup {
        McastGroup {
            group: group.parse().expect("a group"),
            iface: iface.map(String::from),
        }
    }

    /// A listed IPv4 address takes the broadcast address it has now, whichever
    /// link of the same address it came in on, and no other's.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_listed_address_takes_the_broadcast_it_has_now() {
        let at = |ip: [u8; 4]| {
            Some(Dest {
                ip: Ipv4Addr::from(ip).into(),
                ifindex: 2,
            })
        };
        let takes = Takes::Only(vec![Asked::Nic(Ipv4Addr::new(10, 1, 0, 1))]);
        let narrow = host(&[
            (1, "s0", [10, 1, 0, 1], Some([10, 1, 0, 255])),
            (2, "s1", [10, 2, 0, 1], Some([10, 2, 0, 255])),
        ]);
        assert!(takes.take(at([10, 1, 0, 1]), None));
        assert!(!takes.take(at([10, 1, 0, 255]), None));
        assert!(takes.take(at([10, 1, 0, 255]), Some(&narrow)));
        assert!(!takes.take(at([10, 2, 0, 255]), Some(&narrow)));
        let wide = host(&[(1, "s0", [10, 1, 0, 1], Some([10, 1, 255, 255]))]);
        assert!(takes.take(at([10, 1, 255, 255]), Some(&wide)));
        assert!(!takes.take(at([10, 1, 0, 255]), Some(&wide)));
        let twice = host(&[
            (1, "tun0", [10, 1, 0, 1], None),
            (2, "s0", [10, 1, 0, 1], Some([10, 1, 0, 255])),
        ]);
        assert!(takes.take(at([10, 1, 0, 255]), Some(&twice)));
    }

    /// A group without an interface is taken from any; one with an interface
    /// from the one of that name as last read, or while there is none from
    /// the one it is routed to.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_listed_group_is_taken_from_the_interface_of_its_name() {
        let nic = [10, 1, 0, 1];
        let dest = |ip: &str, ifindex| {
            Some(Dest {
                ip: ip.parse().unwrap(),
                ifindex,
            })
        };
        for g in ["ff05::4242", "239.1.1.1"] {
            let first = host(&[(4, "s0", nic, None), (5, "s1", nic, None)]);
            let again = host(&[(5, "s1", nic, None), (9, "s0", nic, None)]);
            let gone = Host {
                routed: vec![to(g, 5)],
                ..host(&[(5, "s1", nic, None)])
            };
            let any = Takes::Only(vec![Asked::Group(group(g, None))]);
            let on_s0 = Takes::Only(vec![Asked::Group(group(g, Some("s0")))]);
            assert!(any.take(dest(g, 77), None));
            assert!(!any.take(dest("ff05::4243", 4), Some(&first)));
            for (host, from) in [
                (Some(&first), Some(4)),
                (Some(&again), Some(9)),
                (Some(&gone), Some(5)),
                (None, None),
            ] {
                for index in [4, 5, 9] {
                    let takes = on_s0.take(dest(g, index), host);
                    assert_eq!(takes, from == Some(index), "{g} {index} {host:?}");
                }
                assert!(on_s0.take(dest(g, 0), host), "an interface no one reported");
            }
        }
    }

    /// Where a group is joined, by what the interfaces are: on the one it
    /// names, or where it is routed while there is none, or on all, one that
    /// is down kept and one that is gone not.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_group_is_joined_by_the_interfaces_there_are() {
        let on = |index| to("ff05::4242", index);
        let joins = |host: &Host, asked: &McastGroup, joined: &[Membership]| {
            let wanted = host.resolve(asked, joined);
            wanted.into_iter().map(|w| w.at).collect::<Vec<_>>()
        };
        let mut both = host(&[
            (4, "s0", [10, 1, 0, 1], None),
            (5, "s1", [10, 2, 0, 1], None),
        ]);
        let every = group("ff05::4242", None);
        assert_eq!(joins(&both, &every, &[]), vec![on(4), on(5)]);
        for name in ["s0", "10.1.0.1", "fe80::4"] {
            let named = group("ff05::4242", Some(name));
            assert_eq!(joins(&both, &named, &[]), vec![on(4)], "@{name}");
        }
        for (routed, there) in [
            (vec![], vec![]),
            (vec![to("ff05::4243", 4), on(5)], vec![on(5)]),
        ] {
            both.routed = routed;
            for name in ["s2", "10.3.0.1", "fe80::6"] {
                let named = group("ff05::4242", Some(name));
                assert_eq!(joins(&both, &named, &[on(4)]), there, "@{name}");
            }
        }
        let mut down = host(&[(5, "s1", [10, 2, 0, 1], None)]);
        assert_eq!(joins(&down, &every, &[on(4), on(5)]), vec![on(5)]);
        down.indexes.push(("s0".into(), 4));
        assert_eq!(joins(&down, &every, &[on(5)]), vec![on(5)]);
        assert_eq!(joins(&down, &every, &[on(4), on(5)]), vec![on(5), on(4)]);
        assert_eq!(
            joins(&down, &group("ff05::4242", Some("s0")), &[]),
            vec![on(4)]
        );
        assert_eq!(
            joins(&Host::default(), &every, &[]),
            Vec::new(),
            "no interface yet is no failure"
        );
    }

    /// How old a reading gets, where the OS tells of no change, depends on
    /// what it found and on what came since. No peer brings that under
    /// [`IFACE_RETRY`].
    #[test]
    fn the_interfaces_are_read_again_when_the_last_reading_no_longer_fits() {
        let schedule = |missing: bool, refused: bool| Schedule {
            doubts: Arc::new(Doubts {
                missing: missing.into(),
                refused: refused.into(),
            }),
            last: None,
            changes: None,
        };
        let reading = |listed: Option<Vec<u32>>, ago| Reading {
            at: Instant::now().checked_sub(ago).expect("a host up so long"),
            listed,
        };
        let known = || Some(vec![1, 2]);
        assert!(schedule(false, false).due(0, false), "never read");
        for (listed, missing, refused, ifindex, new_address, age) in [
            (known(), false, false, 0, false, IFACE_RECHECK),
            (known(), false, false, 2, false, IFACE_RECHECK),
            (known(), false, false, 2, true, IFACE_RETRY),
            (known(), false, false, 3, false, IFACE_RETRY),
            (known(), false, true, 0, false, IFACE_RETRY),
            (known(), false, true, 2, false, IFACE_RETRY),
            (known(), false, true, 3, true, IFACE_RETRY),
            (None, false, false, 0, false, IFACE_RETRY),
            (None, false, true, 2, false, IFACE_RETRY),
            (known(), true, false, 0, false, IFACE_RETRY),
            (known(), true, false, 2, false, IFACE_RETRY),
            (known(), true, true, 3, true, IFACE_RETRY),
            (None, true, false, 0, false, IFACE_RETRY),
        ] {
            let case = format!("{listed:?} {missing} {refused} {ifindex} {new_address}");
            let mut schedule = schedule(missing, refused);
            let last = reading(listed.clone(), Duration::ZERO);
            assert_eq!(schedule.age(&last, ifindex, new_address), age, "{case}");
            schedule.last = Some(reading(listed, age));
            assert!(schedule.due(ifindex, new_address), "{case}");
        }
        for (missing, age) in [(false, IFACE_RECHECK), (true, IFACE_RETRY)] {
            let mut schedule = schedule(missing, true);
            schedule.read().expect("the interfaces");
            let last = schedule.last.as_ref().expect("a reading");
            assert_eq!(schedule.age(last, 0, false), age, "read once for a refusal");
        }
    }

    /// What the last reading decides for an address it has on no interface:
    /// which broadcasts it takes, on which link it is, whether it answers.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_listed_address_no_interface_has_is_missing() {
        use crate::server_native::search_engine::ServerInterfaces;
        let host = host(&[
            (1, "lo", [127, 0, 0, 1], None),
            (2, "e0", [10, 0, 0, 1], Some([10, 0, 0, 255])),
        ]);
        let missing = |listener: &SearchListener| {
            let collector = collector_of(listener);
            let members = collector.members.lock();
            members.entries[0].is_missing(collector.socket.family, &host)
        };
        let manager = UdpManager::instance(false);
        for (listed, v4, v6) in [
            (&[][..], false, false),
            (&["10.0.0.1:0", "127.0.0.2:0"], false, false),
            (&["10.0.1.1:0"], true, false),
            (&["10.0.0.1:0", "10.0.1.1:0"], true, false),
            (&["[::]:0", "10.0.1.1:0"], true, false),
            (&["0.0.0.0:0", "10.0.1.1:0"], false, false),
            (&["[fe80::2%2]:0"], false, false),
            (&["[fe80::2%3]:0"], false, true),
            (&["10.0.0.1:0", "[fd00:1::1]:0"], false, true),
            (&["10.0.1.1:0", "[fe80::2%2]:0"], true, false),
            (&["0.0.0.0:0", "[fe80::2%3]:0"], false, true),
            // Taken from any interface, and answered from any address.
            (&["0.0.0.0:0", "[fd00:1::1]:0"], false, false),
        ] {
            let addrs = listed.iter().map(|a| a.parse().expect("an address"));
            let addrs: Vec<SocketAddr> = addrs.collect();
            let interfaces = ServerInterfaces {
                listeners: addrs.clone(),
                addrs,
                ..Default::default()
            };
            let listeners = interfaces.listen(&manager, 0).expect("listeners");
            let got = [listeners.v4, listeners.v6].map(|on| on.is_some_and(|on| missing(&on)));
            assert_eq!(got, [v4, v6], "{listed:?}");
        }
        let public = ["10.0.0.255", "255.255.255.255", "239.1.1.1", "10.0.1.1"];
        let public = public.map(|ip| ip.parse().expect("an address"));
        let listener = manager.on_search(Family::V4, 0, Dests::Only(public.into()), &[]);
        assert!(!missing(&listener.expect("a collector binds")));
    }

    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_listed_address_is_on_the_interface_of_its_name() {
        let ip: IpAddr = "fe80::2".parse().unwrap();
        let mut listed = ListedAddr::from(Dest { ip, ifindex: 1 });
        // Every interface, and the ones that hold the address.
        for (ifaces, holders, index) in [
            (&[(1, "e0"), (2, "e1")][..], &[1][..], 1),
            (&[(1, "e1"), (7, "e0")], &[7], 7),
            // Gone, so on none till it is back.
            (&[(1, "e1")], &[], 7),
            (&[(1, "e1"), (2, "e0")], &[], 2),
            // Renamed, and another took the name.
            (&[(1, "e0"), (2, "e2")], &[2], 2),
            (&[(1, "e0"), (2, "e2")], &[], 2),
            (&[(1, "e0"), (9, "e2")], &[9], 9),
            // Again on the index asked for.
            (&[(1, "e0"), (9, "e2")], &[1, 9], 1),
        ] {
            let named: Vec<_> = ifaces.iter().map(|i| (i.0, i.1, [0; 4], None)).collect();
            let mut host = host(&named);
            host.v6.retain(|a| holders.contains(&a.index));
            host.v6.iter_mut().for_each(|a| a.ip = ip);
            listed.place(&host);
            let at = Dest { ip, ifindex: index };
            assert_eq!(listed.at, at, "{ifaces:?} held on {holders:?}");
        }
    }

    /// A link-local address accepts circuits only on the interface index its
    /// listener was bound to.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn an_answer_leaves_first_from_an_address_that_accepts_circuits_there() {
        const GROUP_V6: &str = "ff02::42";
        const LINK: &str = "fe80::1";
        const PUBLIC: &str = "fd00::1";
        const BOTH: &[&str] = &["[fe80::1%2]:0", "[fd00::1%2]:0"];
        let ip = |ip: &str| ip.parse::<IpAddr>().expect("an address");
        let e1_was_2 = &[(5, "e1")][..];
        for (listed, ifaces, holders, (to, on), answer) in [
            (
                BOTH,
                &[(2, "e1")][..],
                &[(LINK, 2), (PUBLIC, 2)][..],
                (GROUP_V6, 2),
                &[LINK, PUBLIC][..],
            ),
            // Remade: from the other address, also where that one was asked.
            (
                BOTH,
                e1_was_2,
                &[(LINK, 5), (PUBLIC, 5)],
                (GROUP_V6, 5),
                &[PUBLIC, LINK],
            ),
            (
                BOTH,
                e1_was_2,
                &[(LINK, 5), (PUBLIC, 5)],
                (LINK, 5),
                &[PUBLIC, LINK],
            ),
            // Nothing else to answer from.
            (BOTH, e1_was_2, &[(LINK, 5)], (GROUP_V6, 5), &[LINK]),
            (&BOTH[..1], e1_was_2, &[(LINK, 5)], (LINK, 5), &[LINK]),
            // The index has the address again, on another interface.
            (
                &BOTH[..1],
                &[(2, "e2"), (5, "e1")],
                &[(LINK, 2), (LINK, 5)],
                (GROUP_V6, 2),
                &[LINK],
            ),
            (
                BOTH,
                &[(2, "e2"), (5, "e1")],
                &[(LINK, 2), (LINK, 5), (PUBLIC, 5)],
                (LINK, 5),
                &[PUBLIC],
            ),
            // Any interface that has it accepts for any other address.
            (
                &BOTH[1..],
                &[(2, "e1"), (5, "e2")],
                &[(PUBLIC, 5)],
                (GROUP_V6, 2),
                &[PUBLIC],
            ),
            // Sent to one no reading has seen come back yet.
            (BOTH, e1_was_2, &[(LINK, 5)], (PUBLIC, 5), &[PUBLIC, LINK]),
        ] {
            let read = |ifaces: &[(u32, &'static str)], holders: &[(&str, u32)]| {
                let named: Vec<_> = ifaces.iter().map(|i| (i.0, i.1, [0; 4], None)).collect();
                let mut host = host(&named);
                host.v6 = holders
                    .iter()
                    .map(|(addr, index)| epics_base_rs::net::ExternalAddr {
                        name: String::new(),
                        index: *index,
                        ip: ip(addr),
                    })
                    .collect();
                host
            };
            let addrs: Vec<_> = listed.iter().map(|a| a.parse().expect("one")).collect();
            let mut listened = Listened::only(&addrs);
            listened.place(&read(&[(2, "e1")], &[(LINK, 2), (PUBLIC, 2)]));
            let host = read(ifaces, holders);
            listened.place(&host);
            let to = ip(to);
            let from = if to.is_multicast() { ip("::") } else { to };
            let search = Received {
                frame: Arc::new([]),
                src: SocketAddr::new(ip("fe80::9"), 9),
                origin: Origin::Direct,
                from: Dest {
                    ip: from,
                    ifindex: on,
                },
                dest: Some(Dest {
                    ip: to,
                    ifindex: on,
                }),
            };
            let answer: Vec<_> = answer.iter().map(|a| ip(a)).collect();
            assert_eq!(
                listened.sources(&search, Some(&host)),
                answer,
                "{listed:?} held on {holders:?}, asked at {to} on {on}"
            );
        }
    }

    /// A client connects to the address its answer came from.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_search_is_answered_from_the_listed_addresses_an_interface_holds() {
        let host = host(&[
            (1, "lo", [127, 0, 0, 1], None),
            (2, "e0", [10, 0, 0, 1], Some([10, 0, 0, 255])),
            (3, "e1", [10, 0, 1, 1], Some([10, 0, 1, 255])),
            (4, "e2", [10, 0, 2, 1], Some([10, 0, 2, 255])),
        ]);
        let ip = |ip: &str| ip.parse::<IpAddr>().expect("an address");
        let dest = |at: &str| {
            let (addr, index) = at.split_once('%').unwrap_or((at, "0"));
            Dest {
                ip: ip(addr),
                ifindex: index.parse().expect("an index"),
            }
        };
        const GROUP: &str = "239.1.1.1";
        const GROUP_V6: &str = "ff02::42";
        // Listed, the client, what it sent to on which interface, the address
        // to answer from as far as the listed ones do not matter.
        let cases: [(&[&str], &str, (&str, u32), &str, &[&str]); 16] = [
            (
                &["10.0.9.1", "10.0.1.1"],
                "10.0.2.9",
                (GROUP, 4),
                "10.0.2.1",
                &["10.0.1.1"],
            ),
            (
                &["10.0.1.1", "10.0.0.1"],
                "10.0.0.9",
                (GROUP, 2),
                "10.0.0.1",
                &["10.0.0.1", "10.0.1.1"],
            ),
            (
                &["10.0.1.1", "10.0.0.1"],
                "10.0.0.9",
                (GROUP, 0),
                "0.0.0.0",
                &["10.0.1.1", "10.0.0.1"],
            ),
            (
                &["10.0.1.1", "10.0.0.1"],
                "10.0.0.9",
                ("10.0.0.255", 0),
                "0.0.0.0",
                &["10.0.0.1", "10.0.1.1"],
            ),
            (&["10.0.9.1"], "10.0.0.9", (GROUP, 2), "10.0.0.1", &[]),
            // It was there when the search came.
            (
                &["10.0.0.1", "10.0.9.1"],
                "10.0.0.9",
                ("10.0.9.1", 2),
                "10.0.9.1",
                &["10.0.9.1", "10.0.0.1"],
            ),
            (&["127.0.0.1"], "10.0.0.9", (GROUP, 2), "10.0.0.1", &[]),
            (
                &["127.0.0.1"],
                "10.0.0.1",
                (GROUP, 2),
                "10.0.0.1",
                &["127.0.0.1"],
            ),
            (&["fe80::2%2"], "fe80::9", (GROUP_V6, 2), "::", &["fe80::2"]),
            (&["fe80::2%2"], "fe80::9", (GROUP_V6, 3), "::", &[]),
            (&["fe80::2%3"], "fe80::9", (GROUP_V6, 3), "::", &[]),
            (&["fe80::2%2"], "fe80::9", (GROUP_V6, 0), "::", &["fe80::2"]),
            (&["10.0.0.1"], "fe80::9", (GROUP_V6, 2), "::", &[]),
            (&["fe80::2%2"], "10.0.0.9", (GROUP, 2), "10.0.0.1", &[]),
            (
                &[],
                "10.0.0.9",
                (GROUP, 2),
                "10.0.0.1",
                &["10.0.0.1", "0.0.0.0"],
            ),
            (&[], "fe80::9", (GROUP_V6, 2), "::", &["::"]),
        ];
        for (listed, client, (to, came_in_on), from, answer) in cases {
            let listened = match listed {
                [] => Listened::Any,
                _ => Listened::Only(listed.iter().map(|at| dest(at).into()).collect()),
            };
            let search = Received {
                frame: Arc::new([]),
                src: SocketAddr::new(ip(client), 9),
                origin: Origin::Direct,
                from: dest(from),
                dest: Some(Dest {
                    ip: ip(to),
                    ifindex: came_in_on,
                }),
            };
            let answer: Vec<_> = answer.iter().map(|a| ip(a)).collect();
            let got = listened.sources(&search, Some(&host));
            assert_eq!(
                got, answer,
                "{listed:?} asked by {client} at {to} on {came_in_on}"
            );
        }
        // The interfaces of an embedded target have no number.
        let mut unnumbered = host;
        unnumbered.v6.push(epics_base_rs::net::ExternalAddr {
            name: String::new(),
            index: 0,
            ip: ip("fe80::7"),
        });
        let search = Received {
            frame: Arc::new([]),
            src: SocketAddr::new(ip("fe80::9"), 9),
            origin: Origin::Direct,
            from: dest("::%3"),
            dest: None,
        };
        let listed = Listened::Only(vec![dest("fe80::7%2").into()]);
        assert_eq!(listed.sources(&search, Some(&unnumbered)), [ip("fe80::7")]);
        let unread = Listened::Only(vec![dest("10.0.9.1").into(), dest("10.0.1.1").into()]);
        let search = Received {
            frame: Arc::new([]),
            src: SocketAddr::new(ip("10.0.0.9"), 9),
            origin: Origin::Direct,
            from: dest("0.0.0.0"),
            dest: None,
        };
        assert_eq!(
            unread.sources(&search, None),
            [ip("10.0.9.1"), ip("10.0.1.1")]
        );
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
            let takes = Takes::Only(vec![Asked::Addr(dest.into())]);
            takes.scope(Family::V6, 5076, reads_dest).unwrap()
        };
        let on_7 = "[fe80::2%7]:5076".parse().unwrap();
        assert_eq!(bound(false), (on_7, Takes::Any));
        let wildcard = "[::]:5076".parse().unwrap();
        assert_eq!(
            bound(true),
            (wildcard, Takes::Only(vec![Asked::Addr(dest.into())]))
        );
    }

    /// Where the build reads no destination, a listener of one address has
    /// its own collector bound to it, which takes none of what is sent to
    /// the host's other addresses on the port: the wildcard's.
    #[test]
    fn a_listener_of_one_address_binds_it_where_no_destination_is_read() {
        let blind = blind();
        let two = Ipv4Addr::new(127, 0, 0, 2);
        let lease = own_number();
        let port = lease.port;
        let mut wildcard = UdpManager::instance(false)
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("the wildcard binds");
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
            let mut host = HostRoutes::default();
            host.take(&Host::read().expect("the interfaces").v4);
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
            let (routes, lo) = v4();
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
            let (routes, lo, bytes) = forwarded();
            let Routed::Search(search) = routes.route(&bytes, &arrived(peer(), group(), lo)) else {
                panic!("the forward is delivered");
            };
            let host = Dest::anywhere(Ipv4Addr::LOCALHOST);
            assert_eq!((search.dest, search.from), (Some(host), host));
            assert_eq!(search.origin, Origin::FromOriginTag);
            assert_eq!(search_id(&search.frame), 7);
        }

        /// pvxs joins the group on loopback only (`:157`, `:278`).
        #[test]
        fn the_group_on_another_interface_is_dropped() {
            let (routes, lo, bytes) = forwarded();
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
        fn an_address_gained_since_is_this_hosts_after_the_next_reading() {
            let (mut routes, to_host) = renumbered();
            let Routed::Search(search) = routes.route(&search_frame(1), &to_host) else {
                panic!("not an address of the last reading");
            };
            assert_eq!(search.from, Dest::anywhere(Ipv4Addr::new(127, 0, 0, 9)));
            let host = routes.host.as_mut().expect("the interfaces");
            host.take(&Host::read().expect("the interfaces").v4);
            assert!(matches!(
                routes.route(&search_frame(2), &to_host),
                Routed::Forward(_)
            ));
        }

        #[test]
        fn an_address_the_last_reading_lacks_is_a_new_one() {
            let mut routes = HostRoutes::default();
            routes.take(
                &host(&[
                    (1, "lo", [127, 0, 0, 1], None),
                    (2, "e0", [10, 0, 0, 1], Some([10, 0, 0, 255])),
                    // Without `brd`, `ifa_broadaddr` is the address itself.
                    (3, "e1", [10, 0, 1, 1], Some([10, 0, 1, 1])),
                ])
                .v4,
            );
            let lacks =
                |to: IpAddr, raw: &[u8]| routes.lacks_address_of(raw, &arrived(peer(), to, 2));
            let bare = search_frame(1);
            for (to, new) in [
                ([127, 0, 0, 2], false),
                ([10, 0, 0, 1], false),
                ([10, 0, 1, 1], false),
                ([10, 0, 2, 1], true),
                ([10, 0, 0, 255], false),
                #[cfg(target_os = "linux")]
                ([10, 0, 1, 255], false),
                ([10, 0, 2, 255], true),
                ([255; 4], false),
                ([239, 1, 1, 1], false),
                ([224, 0, 0, 128], false),
            ] {
                assert_eq!(lacks(to.into(), &bare), new, "sent to {to:?}");
            }
            for (origin, new) in [
                ([10, 0, 0, 1], false),
                ([10, 0, 2, 1], true),
                ([0; 4], false),
            ] {
                let mut tagged = PvaCodec::build_origin_tag_prefix(origin.into()).to_vec();
                tagged.extend_from_slice(&bare);
                assert_eq!(lacks(group(), &tagged), new, "tagged {origin:?}");
            }
        }

        /// A tag that did not come through the group is not honoured
        /// (`:522-533`).
        #[test]
        fn a_tag_sent_to_an_address_is_dropped() {
            let (routes, lo, bytes) = forwarded();
            let direct = arrived(peer(), IpAddr::V4(Ipv4Addr::LOCALHOST), lo);
            assert!(matches!(routes.route(&bytes, &direct), Routed::Drop));
        }

        /// pvxs `Forwarded` without a tag (`:278-284`): sent to the wildcard,
        /// so only a listener on every destination takes it.
        #[test]
        fn an_untagged_search_through_the_group_is_sent_to_the_wildcard() {
            let (routes, lo) = v4();
            let Routed::Search(search) =
                routes.route(&search_frame(3), &arrived(peer(), group(), lo))
            else {
                panic!("an untagged SEARCH through the group is delivered");
            };
            assert_eq!(search.dest, Some(Dest::anywhere(Ipv4Addr::UNSPECIFIED)));
            assert_eq!(search.origin, Origin::Forwarded);
        }

        /// Where the OS tells no destination nothing says the SEARCH was sent
        /// to this host, so it is answered where it arrived, not forwarded.
        #[test]
        fn a_search_with_no_destination_is_delivered_not_forwarded() {
            let (routes, _) = v4();
            let unknown = CollectedDatagram {
                n: 0,
                src: peer(),
                dest: None,
                ifindex: 0,
                drops: 0,
            };
            let Routed::Search(search) = routes.route(&search_frame(4), &unknown) else {
                panic!("a SEARCH with no destination is delivered");
            };
            assert_eq!((search.dest, search.origin), (None, Origin::Direct));
        }

        #[test]
        fn a_beacon_sent_to_this_host_is_delivered_not_forwarded() {
            let (routes, lo) = v4();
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
            let routes = Routes {
                port: PORT,
                host: None,
            };
            let lo6 = IpAddr::V6(Ipv6Addr::LOCALHOST);
            let src = SocketAddr::new(lo6, 40000);
            let Routed::Search(search) = routes.route(&search_frame(5), &arrived(src, lo6, 1))
            else {
                panic!("a v6 SEARCH is delivered");
            };
            assert_eq!(
                search.dest,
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
            let routes = Routes {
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
                let Routed::Search(search) = routes.route(&search_frame(5), &datagram) else {
                    panic!("a v6 SEARCH is delivered");
                };
                assert_eq!(search.dest, dest.map(|ip| Dest { ip, ifindex: 7 }));
                let Dest { ip, ifindex } = search.from;
                assert_eq!((ip, ifindex), from, "sent to {dest:?}");
            }
        }

        #[test]
        fn forged_and_v4_mapped_sources_are_dropped() {
            let (routes, lo) = v4();
            let forged = SocketAddr::new(group(), 40000);
            let to_host = IpAddr::V4(Ipv4Addr::LOCALHOST);
            assert!(matches!(
                routes.route(&search_frame(1), &arrived(forged, to_host, lo)),
                Routed::Drop
            ));
            let mapped = SocketAddr::new(IpAddr::V6(Ipv4Addr::LOCALHOST.to_ipv6_mapped()), 40000);
            let v6 = Routes {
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
    pub(crate) mod on_the_wire {
        use super::*;
        use crate::config::Endpoint;
        use crate::config::env::{IgnoreList, seed_env_overrides};
        use crate::server_native::driver::DRIVER_ENV;
        use crate::server_native::kept_search::Kept;
        use crate::server_native::report::ServerReport;
        use crate::server_native::search::Claims;
        use crate::server_native::search_engine::{
            SearchReplier, ServerInterfaces, Transports, answer_search,
        };
        use crate::server_native::serving::BoundPva;
        use crate::server_native::source::DynSource;
        use crate::server_native::{PvaServerConfig, SharedSource};
        use crate::test_netns::{self, CLIENT, SERVER, on};
        use std::net::{TcpStream, UdpSocket};
        use std::time::Duration;

        fn replier() -> SearchReplier {
            SearchReplier {
                claims: Arc::new(Claims::new(Arc::new(SharedSource::new()) as DynSource)),
                reactor: crate::test_reactor(),
                transports: Transports::Tcp(5075),
                guid: [0; 12],
            }
        }

        /// Send `to` one datagram of SEARCHes that name each of `replies` as
        /// where the answer goes, until the last one's came; which were
        /// answered, by place. `client` hears every address among them.
        fn answered_at(
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
            replies: &[&str],
        ) -> Vec<u32> {
            let searches: Vec<u8> = (0..)
                .zip(replies)
                .flat_map(|(seq, reply)| search_naming(client, seq, reply))
                .collect();
            let last = replies.len() as u32 - 1;
            let (mut got, mut buf) = (Vec::new(), [0u8; 1024]);
            let until = deadline();
            while !got.contains(&last) {
                assert!(Instant::now() < until, "no answer from {to}");
                client
                    .set_read_timeout(Some(Duration::from_millis(10)))
                    .expect("a read timeout");
                client.send_to(&searches, to).expect("send the SEARCHes");
                while let Some(search) = listener.try_recv() {
                    answer_search(
                        listener,
                        &search,
                        &mut IgnoreList::new(Vec::new()),
                        Some(&replier()),
                        &Kept::default(),
                    );
                }
                while let Ok(n) = client.recv(&mut buf) {
                    if n > PvaHeader::SIZE && buf[3] == Command::SearchResponse.code() {
                        got.push(answered_seq(&buf[..n]));
                    }
                }
            }
            got.sort_unstable();
            got.dedup();
            got
        }

        /// The address a SEARCH names for its answer is anyone's to write,
        /// and one datagram must not become one for every host of a network.
        #[epics_macros_rs::epics_test]
        async fn no_answer_goes_to_a_broadcast_or_a_group() {
            let mut listener = UdpManager::instance(false)
                .on_search(Family::V4, 0, Dests::Any, &[])
                .expect("a collector binds");
            let client = UdpSocket::bind("0.0.0.0:0").expect("a client");
            client
                .join_multicast_v4(&Ipv4Addr::new(239, 255, 9, 9), &Ipv4Addr::LOCALHOST)
                .expect("join the group on loopback");
            let to = (Ipv4Addr::LOCALHOST, listener.port()).into();
            let replies = ["127.255.255.255", "239.255.9.9", "127.0.0.1"];
            assert_eq!(answered_at(&mut listener, &client, to, &replies), [2]);
        }

        /// The same on a link, by each family.
        #[epics_macros_rs::epics_test]
        async fn no_answer_is_multiplied_on_a_link() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            test_netns::ip("addr add 10.1.0.2/24 dev s0\n");
            let mut listener = UdpManager::instance(false)
                .on_search(Family::V4, 0, Dests::Any, &[])
                .expect("a collector binds");
            let client = UdpSocket::bind("0.0.0.0:0").expect("a client");
            client.set_broadcast(true).expect("SO_BROADCAST");
            client
                .join_multicast_v4(&Ipv4Addr::new(239, 255, 9, 9), &Ipv4Addr::LOCALHOST)
                .expect("join the group on loopback");
            let to = (Ipv4Addr::new(10, 1, 0, 255), listener.port()).into();
            let replies = ["10.1.0.255", "255.255.255.255", "239.255.9.9", "10.1.0.2"];
            assert_eq!(answered_at(&mut listener, &client, to, &replies), [3]);

            let mut listener = v6_listener();
            let client = UdpSocket::bind("[::]:0").expect("a client");
            let to = on(SERVER, "c0", listener.port());
            client
                .join_multicast_v6(&"ff02::9".parse().expect("a group"), to.scope_id())
                .expect("join the group on c0");
            let replies = ["ff02::9", CLIENT];
            assert_eq!(
                answered_at(&mut listener, &client, to.into(), &replies),
                [1]
            );
        }

        /// Search `to` from `client`, answering what `listener` is sent as a
        /// server does, until `client` has the answer to this one; from where.
        /// A link just set up may drop the first ones sent.
        fn answer_to(
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
            seq: u32,
        ) -> SocketAddr {
            answer_beside(listener, client, to, &|| {}, seq)
        }

        /// [`answer_to`], doing `beside` before each SEARCH.
        fn answer_beside(
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
            beside: &dyn Fn(),
            seq: u32,
        ) -> SocketAddr {
            let search = search_by(client, seq);
            answer_of(listener, client, to, beside, &search)
        }

        /// A SEARCH that every server answers, to `client`.
        fn search_by(client: &UdpSocket, seq: u32) -> Vec<u8> {
            let port = client.local_addr().expect("the client's address").port();
            let codec = PvaCodec { big_endian: false };
            PvaCodec::search_frame_unicast_copy(&codec.build_discover_search(seq, port))
        }

        /// [`search_by`], answered at `reply`.
        fn search_naming(client: &UdpSocket, seq: u32, reply: &str) -> Vec<u8> {
            let mut search = search_by(client, seq);
            let reply = reply.parse().expect("an address");
            search[PvaHeader::SIZE + 8..][..16].copy_from_slice(&crate::proto::ip_to_bytes(reply));
            search
        }

        /// The number of the SEARCH that `answer` answers.
        fn answered_seq(answer: &[u8]) -> u32 {
            assert_eq!(answer[3], Command::SearchResponse.code());
            let seq = &answer[PvaHeader::SIZE + 12..][..4];
            u32::from_le_bytes(seq.try_into().expect("four bytes"))
        }

        fn answer_of(
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
            beside: &dyn Fn(),
            search: &[u8],
        ) -> SocketAddr {
            let replier = replier();
            let mut buf = [0u8; 1024];
            let until = deadline();
            loop {
                assert!(Instant::now() < until, "no answer from {to}");
                client
                    .set_read_timeout(Some(Duration::from_millis(10)))
                    .expect("a read timeout");
                beside();
                client.send_to(search, to).expect("send a SEARCH");
                while let Some(search) = listener.try_recv() {
                    answer_search(
                        listener,
                        &search,
                        &mut IgnoreList::new(Vec::new()),
                        Some(&replier),
                        &Kept::default(),
                    );
                }
                while let Ok((n, from)) = client.recv_from(&mut buf) {
                    if answered_seq(&buf[..n]) == search_id(search) {
                        return from;
                    }
                }
            }
        }

        /// Whether `listener` answers a SEARCH that `client` sends `to`, where
        /// a server of every address does.
        fn answers(
            manager: &UdpManager,
            listener: &mut SearchListener,
            client: &UdpSocket,
            to: SocketAddr,
        ) -> bool {
            let family = match to {
                SocketAddr::V4(_) => Family::V4,
                SocketAddr::V6(_) => Family::V6,
            };
            let mut witness = manager
                .on_search(family, to.port(), Dests::Any, &[])
                .expect("the collector of the listener");
            let [by_listener, by_witness] = [1, 2].map(|guid| SearchReplier {
                guid: [guid; 12],
                ..replier()
            });
            let mut buf = [0u8; 1024];
            // The witness may be sent one after `listener` was last read here.
            let (mut sent, mut last) = (0, 0);
            let until = deadline();
            while last <= 2 {
                assert!(Instant::now() < until, "no answer from {to}");
                sent += 1;
                client
                    .send_to(&search_by(client, sent), to)
                    .expect("send a SEARCH");
                for (listener, replier) in
                    [(&mut *listener, &by_listener), (&mut witness, &by_witness)]
                {
                    while let Some(search) = listener.try_recv() {
                        answer_search(
                            listener,
                            &search,
                            &mut IgnoreList::new(Vec::new()),
                            Some(replier),
                            &Kept::default(),
                        );
                    }
                }
                client
                    .set_read_timeout(Some(Duration::from_millis(10)))
                    .expect("a read timeout");
                while let Ok(n) = client.recv(&mut buf) {
                    if buf[PvaHeader::SIZE] == 1 {
                        return true;
                    }
                    last = answered_seq(&buf[..n]);
                }
            }
            false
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

        /// A group is answered on an interface that came after the listener,
        /// and again after that was deleted and made anew, whether the list
        /// names it or no interface. What comes in on an interface not read
        /// yet has them read again, so something else is sent there too.
        #[epics_macros_rs::epics_test]
        async fn a_group_is_joined_on_an_interface_made_later() {
            const SERVER_V4: Ipv4Addr = Ipv4Addr::new(10, 1, 0, 2);
            const CLIENT_V4: Ipv4Addr = Ipv4Addr::new(10, 1, 0, 1);
            const GROUP_V4: Ipv4Addr = Ipv4Addr::new(239, 255, 42, 42);
            const GROUP_V6: &str = "ff02::4242";
            if !test_netns::enter() {
                return;
            }
            let manager = UdpManager::instance(false);
            let listen = |addrs: Vec<SocketAddr>, asked| {
                let groups = vec![asked];
                let interfaces = ServerInterfaces {
                    listeners: addrs.clone(),
                    addrs,
                    groups,
                    ..Default::default()
                };
                interfaces.listen(&manager, 0).expect("listeners")
            };
            let v4 = |iface| {
                let asked = group(&GROUP_V4.to_string(), iface);
                let listeners = listen(vec![(SERVER_V4, 0).into()], asked);
                listeners.v4.expect("on v4")
            };
            let v6 = |iface| {
                let listeners = listen(Vec::new(), group(GROUP_V6, iface));
                listeners.v6.expect("on v6")
            };
            let mut on_v4 = [v4(None), v4(Some("s0"))];
            let mut on_v6 = [v6(None), v6(Some("s0"))];
            for seq in 1..=2 {
                test_netns::link(0);
                test_netns::ip(&format!(
                    "addr add {SERVER_V4}/24 brd + dev s0\naddr add {CLIENT_V4}/24 dev c0\n"
                ));
                // Both ends are this host's, whose own addresses it takes
                // from no link.
                std::fs::write("/proc/sys/net/ipv4/conf/s0/accept_local", "1")
                    .expect("accept_local");
                for listener in &mut on_v4 {
                    let port = listener.port();
                    let client = UdpSocket::bind((CLIENT_V4, 0)).expect("a client");
                    let options = socket2::SockRef::from(&client);
                    options
                        .set_multicast_if_v4(&CLIENT_V4)
                        .expect("IP_MULTICAST_IF");
                    let by_link = UdpSocket::bind((CLIENT_V4, 0)).expect("a socket of c0");
                    by_link.set_broadcast(true).expect("SO_BROADCAST");
                    socket2::SockRef::from(&by_link)
                        .bind_device(Some(b"c0"))
                        .expect("SO_BINDTODEVICE");
                    let beside = || {
                        let sent = by_link.send_to(b"?", (Ipv4Addr::new(10, 1, 0, 255), port));
                        sent.expect("send no message");
                    };
                    let to = (GROUP_V4, port).into();
                    answer_beside(listener, &client, to, &beside, seq);
                }
                for listener in &mut on_v6 {
                    let port = listener.port();
                    let client = UdpSocket::bind(on(CLIENT, "c0", 0)).expect("a client");
                    let beside = || {
                        let sent = client.send_to(b"?", on(SERVER, "c0", port));
                        sent.expect("send no message");
                    };
                    let to = on(GROUP_V6, "c0", port).into();
                    answer_beside(listener, &client, to, &beside, seq);
                }
                test_netns::ip("link del s0\n");
            }
        }

        /// A client connects to the address an answer came from, so a group
        /// is answered from one the server listens on.
        #[epics_macros_rs::epics_test]
        async fn a_group_is_answered_from_an_address_the_server_listens_on() {
            const GROUP_V4: Ipv4Addr = Ipv4Addr::new(239, 255, 42, 42);
            const GROUP_V6: &str = "ff02::4242";
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            test_netns::ip(
                "addr add fd00:1::2/64 dev s0 nodad\n\
                 addr add fd00:1::1/64 dev c0 nodad\n\
                 addr add fd00:2::2/64 dev s1 nodad\n\
                 addr add 10.1.0.2/24 dev s0\n\
                 addr add 10.1.0.3/24 dev s0\n\
                 addr add 10.1.0.1/24 dev c0\n\
                 addr add 10.2.0.2/24 dev s1\n",
            );
            // Both ends are this host's, whose own addresses it takes from no
            // link.
            std::fs::write("/proc/sys/net/ipv4/conf/s0/accept_local", "1").expect("accept_local");
            let manager = UdpManager::instance(false);
            let listen = |listed: &[SocketAddr], asked: &str| {
                let interfaces = ServerInterfaces {
                    addrs: listed.to_vec(),
                    listeners: listed.to_vec(),
                    groups: vec![group(asked, None)],
                    ..Default::default()
                };
                interfaces.listen(&manager, 0).expect("listeners")
            };
            let global = |ip: &str| SocketAddr::new(ip.parse().expect("an address"), 0);
            let link = |name| SocketAddr::from(on(SERVER, name, 0));
            let by_link = |name| UdpSocket::bind(on(CLIENT, name, 0)).expect("a client");
            let clients = [
                ("c0", by_link("c0")),
                ("c1", by_link("c1")),
                (
                    "c0",
                    UdpSocket::bind("[fd00:1::1]:0").expect("a global client"),
                ),
            ];
            // The listener has joined the clients' ends as well.
            for (_, client) in &clients {
                client
                    .set_multicast_loop_v6(false)
                    .expect("IPV6_MULTICAST_LOOP");
            }
            let first = global("fd00:1::2");
            let cases = [
                (vec![first], 0, Some(first)),
                (vec![first], 1, Some(first)),
                (vec![first, link("s0")], 0, Some(link("c0"))),
                (vec![link("s0"), first], 2, Some(first)),
                (vec![global("fd00:2::2"), first], 0, Some(first)),
                (vec![global("fd00:2::2")], 0, Some(global("fd00:2::2"))),
                (vec![global("fd00:3::2"), first], 0, Some(first)),
                (vec![global("fd00:3::2")], 0, None),
                (vec![link("s0")], 1, None),
                (vec![global("::1")], 0, None),
                (vec![global("10.1.0.2")], 0, None),
                (vec![first, global("0.0.0.0")], 0, Some(link("c0"))),
            ];
            for (seq, (listed, client, from)) in (0..).zip(cases) {
                let mut listener = listen(&listed, GROUP_V6).v6.expect("on v6");
                let (name, client) = &clients[client];
                let to = on(GROUP_V6, name, listener.port()).into();
                let Some(from) = from else {
                    let answered = answers(&manager, &mut listener, client, to);
                    assert!(!answered, "{listed:?} searched on {name}");
                    continue;
                };
                let mut got = answer_to(&mut listener, client, to, seq);
                got.set_port(0);
                assert_eq!(got, from, "{listed:?} searched on {name}");
            }
            let client = UdpSocket::bind("10.1.0.1:0").expect("a client");
            socket2::SockRef::from(&client)
                .set_multicast_if_v4(&Ipv4Addr::new(10, 1, 0, 1))
                .expect("IP_MULTICAST_IF");
            client
                .set_multicast_loop_v4(false)
                .expect("IP_MULTICAST_LOOP");
            for (seq, (listed, from)) in (0..).zip([
                (vec!["10.1.0.2"], "10.1.0.2"),
                (vec!["10.1.0.3"], "10.1.0.3"),
                (vec!["10.2.0.2"], "10.2.0.2"),
                (vec!["10.2.0.2", "10.1.0.3"], "10.1.0.3"),
                (vec!["10.3.0.2", "10.2.0.2"], "10.2.0.2"),
                // The client is on this host.
                (vec!["127.0.0.1"], "127.0.0.1"),
            ]) {
                let addrs: Vec<_> = listed.iter().map(|ip| global(ip)).collect();
                let mut listener = listen(&addrs, &GROUP_V4.to_string()).v4.expect("on v4");
                let to = (GROUP_V4, listener.port()).into();
                let got = answer_to(&mut listener, &client, to, seq);
                assert_eq!(got.ip(), global(from).ip(), "{listed:?}");
            }
            let mut gone = listen(&[global("10.3.0.2")], SITE_GROUP).v4.expect("on v4");
            let to = (GROUP_V4, gone.port()).into();
            assert!(!answers(&manager, &mut gone, &client, to));
        }

        /// A socket's IPv4 memberships are counted, and an interface that is
        /// gone gives back the ones it took.
        #[epics_macros_rs::epics_test]
        async fn a_group_gives_back_the_membership_of_an_interface_gone() {
            if !test_netns::enter() {
                return;
            }
            let link = |n: usize| {
                format!(
                    "link add d{n} type dummy\nlink set d{n} up\naddr add 10.1.{n}.1/24 dev d{n}\n"
                )
            };
            test_netns::ip(&(0..25).map(link).collect::<String>());
            let groups = [
                group("239.255.42.42", None),
                group("239.255.42.42", Some("d24")),
            ];
            let listener = UdpManager::instance(false)
                .on_search_of(Family::V4, 0, Takes::Any, &groups, Listened::Any)
                .expect("a collector binds");
            let collector = collector_of(&listener);
            let joined = |name: &str| {
                let host = Host::read().expect("the interfaces");
                let (index, name) = host.named(name).expect("the interface");
                let at = host.membership(groups[0].group, index, name);
                let members = collector.members.lock();
                members.joined.contains(&at.expect("a membership"))
            };
            assert!(joined("d24"), "the one named comes first");
            assert!(!joined("d23"), "more than a socket may have");
            test_netns::ip(
                &(0..10)
                    .map(|n| format!("link del d{n}\n"))
                    .collect::<String>(),
            );
            let renewed = |host| collector.members.lock().renew(host, &collector.socket);
            renewed(Host::read());
            assert!(joined("d23"));
        }

        const LINK_GROUP: &str = "ff02::4242";
        const SITE_GROUP: &str = "239.255.42.42";

        /// `s0` and `c0`, with an IPv4 address each too, and `more`.
        fn dual_link(more: &str) {
            test_netns::link(0);
            dual(0, more);
        }

        /// The IPv4 addresses of `s{n}` and `c{n}`, and `more`.
        fn dual(n: usize, more: &str) {
            let net = format!("10.{}.0", n + 1);
            test_netns::ip(&format!(
                "addr add {net}.2/24 brd + dev s{n}\naddr add {net}.1/24 dev c{n}\n{more}"
            ));
            // Both ends are this host's, whose own addresses it takes from no
            // link.
            let accept = format!("/proc/sys/net/ipv4/conf/s{n}/accept_local");
            std::fs::write(accept, "1").expect("accept_local");
        }

        /// `s0` and `c0` made anew, `s0` under the index it has, and `more`.
        fn remake_dual_link(more: &str) {
            remake_dual(0, more);
        }

        fn remake_dual(n: usize, more: &str) {
            let index = on(SERVER, &format!("s{n}"), 0).scope_id();
            test_netns::ip(&format!(
                "link del s{n}\n\
                 link add s{n} index {index} type veth peer name c{n}\n\
                 link set s{n} addrgenmode none up\n\
                 link set c{n} addrgenmode none up\n\
                 addr add {SERVER}/64 dev s{n} nodad\n\
                 addr add {CLIENT}/64 dev c{n} nodad\n"
            ));
            dual(n, more);
        }

        /// Both groups' routes, by `s{n}` alone.
        fn dual_route(n: usize) -> String {
            format!(
                "route replace {SITE_GROUP}/32 dev s{n}\n\
                 route replace {LINK_GROUP}/128 dev s{n} table local metric 1\n"
            )
        }

        /// A client of `c{n}` by each family, and `group` as it sends to it.
        fn dual_clients(n: u8, ports: [u16; 2]) -> [(UdpSocket, SocketAddr); 2] {
            let addr = Ipv4Addr::new(10, n + 1, 0, 1);
            let link = format!("c{n}");
            let v4 = UdpSocket::bind((addr, 0)).expect("a client");
            let options = socket2::SockRef::from(&v4);
            options.set_multicast_if_v4(&addr).expect("IP_MULTICAST_IF");
            v4.set_multicast_loop_v4(false).expect("IP_MULTICAST_LOOP");
            v4.set_broadcast(true).expect("SO_BROADCAST");
            let v6 = UdpSocket::bind(on(CLIENT, &link, 0)).expect("a client");
            v6.set_multicast_loop_v6(false)
                .expect("IPV6_MULTICAST_LOOP");
            let site = SocketAddr::new(SITE_GROUP.parse().expect("a group"), ports[0]);
            [(v4, site), (v6, on(LINK_GROUP, &link, ports[1]).into())]
        }

        /// A listener of a group by each family, `iface` named by both.
        fn dual_listeners(manager: &UdpManager, iface: Option<&str>) -> [SearchListener; 2] {
            dual_listeners_at(manager, [0; 2], iface)
        }

        fn dual_listeners_at(
            manager: &UdpManager,
            ports: [u16; 2],
            iface: Option<&str>,
        ) -> [SearchListener; 2] {
            let [v4, v6] = ports;
            let each = [(Family::V4, v4, SITE_GROUP), (Family::V6, v6, LINK_GROUP)];
            each.map(|(family, port, asked)| {
                let asked = group(asked, iface);
                let takes = Takes::Only(vec![Asked::Group(asked.clone())]);
                manager
                    .on_search_of(family, port, takes, &[asked], Listened::Any)
                    .expect("a collector binds")
            })
        }

        /// The interfaces the collector of `listener` has its groups on.
        fn joined_on(listener: &SearchListener) -> Vec<u32> {
            let collector = collector_of(listener);
            let members = collector.members.lock();
            members.joined.iter().map(|at| at.index()).collect()
        }

        fn renew(listener: &SearchListener) {
            let collector = collector_of(listener);
            let mut members = collector.members.lock();
            members.renew(Host::read(), &collector.socket);
        }

        /// An address can be on a tunnel too, which has no broadcast address.
        #[epics_macros_rs::epics_test]
        async fn a_broadcast_is_answered_where_two_interfaces_hold_the_address() {
            if !test_netns::enter() {
                return;
            }
            test_netns::ip("link add t0 type dummy\nlink set t0 up\naddr add 10.1.0.2/32 dev t0\n");
            dual_link("");
            let interfaces = ServerInterfaces {
                addrs: vec![(Ipv4Addr::new(10, 1, 0, 2), 0).into()],
                ..ServerInterfaces::default()
            };
            let listeners = interfaces.listen(&UdpManager::instance(false), 0);
            let mut listener = listeners.expect("listeners").v4.expect("on v4");
            let [(client, _), _] = dual_clients(0, [0; 2]);
            let to = (Ipv4Addr::new(10, 1, 0, 255), listener.port()).into();
            let from = answer_to(&mut listener, &client, to, 1);
            assert_eq!(from.ip(), Ipv4Addr::new(10, 1, 0, 2));
        }

        /// Linux keeps the membership of an interface that went on the
        /// socket, and one that comes back under the same index before the
        /// next reading does not know of it.
        #[epics_macros_rs::epics_test]
        async fn a_group_is_joined_again_on_an_interface_remade_under_its_index() {
            if !test_netns::enter() {
                return;
            }
            dual_link("");
            let manager = UdpManager::instance(false);
            for iface in [None, Some("s0")] {
                let mut listeners = dual_listeners(&manager, iface);
                remake_dual_link("");
                listeners.iter().for_each(renew);
                let clients = dual_clients(0, listeners.each_ref().map(|l| l.port()));
                for (listener, (client, to)) in listeners.iter_mut().zip(&clients) {
                    answer_to(listener, client, *to, 1);
                }
            }
        }

        /// The same, for each way a membership names its interface, and where
        /// the host allows no source filter.
        #[test]
        fn a_membership_is_in_use_until_its_interface_is_remade() {
            if !test_netns::enter() {
                return;
            }
            // Each of another group: an interface takes one for all its sockets.
            let [by_route, by_index]: [Ipv6Addr; 2] =
                ["ff02::4243", LINK_GROUP].map(|group| group.parse().expect("a group"));
            let route = format!("route replace {by_route}/128 dev s0 table local metric 1\n");
            dual_link(&route);
            let index = on(SERVER, "s0", 0).scope_id();
            let v4 = |n| Ipv4Addr::new(239, 255, 42, n);
            let iface = Ipv4Addr::new(10, 1, 0, 2);
            let held = [
                Membership::V4OnIndex {
                    group: v4(1),
                    index,
                },
                Membership::V4OnAddr {
                    group: v4(2),
                    iface,
                },
                Membership::V6 {
                    group: by_index,
                    index,
                },
                Membership::V6 {
                    group: by_route,
                    index: 0,
                },
            ];
            let held = held.map(|at| {
                let socket = match at.group() {
                    IpAddr::V4(_) => CollectorUdpSocket::bind_v4(0),
                    IpAddr::V6(_) => CollectorUdpSocket::bind_v6(0),
                };
                (socket.expect("a collector binds"), at)
            });
            let joined = || {
                held.each_ref()
                    .map(|(s, at)| s.join(*at).map_err(|e| e.kind()))
            };
            let in_use = [Err(io::ErrorKind::AddrInUse); 4];
            assert_eq!(joined(), [Ok(()); 4]);
            for sources in ["10", "0"] {
                std::fs::write("/proc/sys/net/ipv4/igmp_max_msf", sources).expect("igmp_max_msf");
                assert_eq!(joined(), in_use, "a filter of {sources}");
                remake_dual_link(&route);
                assert_eq!(joined(), [Ok(()); 4], "a filter of {sources}");
                assert_eq!(joined(), in_use, "a filter of {sources}");
            }
            let filters = std::fs::read_to_string("/proc/thread-self/net/mcfilter");
            let filters = filters.expect("the kernel's table of filters");
            assert_eq!(filters.lines().count(), 1, "from every source: {filters}");
            test_netns::ip("link del s0\n");
            let gone = joined();
            assert!(gone.iter().all(|j| j.is_err()), "{gone:?}");
            assert!(gone.iter().all(|j| *j != in_use[0]), "{gone:?}");
        }

        /// Of a group lost on two interfaces, a join that names none by its
        /// index can find the other one lost first.
        #[test]
        fn a_group_lost_on_two_interfaces_is_joined_where_it_is_asked_for() {
            if !test_netns::enter() {
                return;
            }
            dual_link("");
            test_netns::link(1);
            dual(1, &dual_route(1));
            let by_address = |n: u8| Membership::V4OnAddr {
                group: SITE_GROUP.parse().expect("a group"),
                iface: Ipv4Addr::new(10, n + 1, 0, 2),
            };
            let v6 = |index| Membership::V6 {
                group: LINK_GROUP.parse().expect("a group"),
                index,
            };
            let on_s0 = v6(on(SERVER, "s0", 0).scope_id());
            for asked in [
                [by_address(0), by_address(1)],
                [by_address(1), by_address(0)],
                [v6(0), on_s0],
            ] {
                let socket = match asked[0].group() {
                    IpAddr::V4(_) => CollectorUdpSocket::bind_v4(0),
                    IpAddr::V6(_) => CollectorUdpSocket::bind_v6(0),
                };
                let socket = socket.expect("a collector binds");
                let joined = || asked.map(|at| socket.join(at).map_err(|e| e.kind()));
                assert_eq!(joined(), [Ok(()); 2], "{asked:?}");
                remake_dual_link("");
                remake_dual(1, &dual_route(1));
                assert_eq!(joined(), [Ok(()); 2], "{asked:?}");
                let in_use = [Err(io::ErrorKind::AddrInUse); 2];
                assert_eq!(joined(), in_use, "{asked:?}");
            }
        }

        /// A group lost with its interface is one that cannot be joined, and
        /// is said to be once until it can.
        #[test]
        fn a_group_that_cannot_be_joined_again_is_logged_once_an_outage() {
            if !test_netns::enter() {
                return;
            }
            dual_link("");
            let [listener, _v6] = dual_listeners(&UdpManager::instance(false), Some("s0"));
            let collector = collector_of(&listener);
            // The receiving thread may read the interfaces too, and say it.
            let mut members = std::mem::take(&mut *collector.members.lock());
            let mut warned = || warnings(|| members.renew(Host::read(), &collector.socket));
            let room = |n: &str| {
                std::fs::write("/proc/sys/net/ipv4/igmp_max_memberships", n)
                    .expect("igmp_max_memberships");
            };
            for outage in 1..=2 {
                room("0");
                assert_eq!(warned(), [""; 0], "outage {outage}, still joined");
                remake_dual_link("");
                let said = warned();
                assert_eq!(said.len(), 1, "outage {outage}: {said:?}");
                assert!(
                    said[0].contains("239.255.42.42 on interface s0"),
                    "{said:?}"
                );
                assert_eq!(warned(), [""; 0], "outage {outage}, said already");
                room("20");
                assert_eq!(warned(), [""; 0], "outage {outage}, over");
            }
        }

        /// A socket has room for 20 IPv4 memberships, which a group without
        /// an interface can take all of, and keep on interfaces that went
        /// down.
        #[epics_macros_rs::epics_test]
        async fn a_group_on_a_named_interface_takes_the_room_of_one_on_any() {
            if !test_netns::enter() {
                return;
            }
            let link = |n: usize| {
                format!(
                    "link add d{n} type dummy\nlink set d{n} up\naddr add 10.1.{n}.1/24 dev d{n}\n"
                )
            };
            test_netns::ip(&(0..25).map(link).collect::<String>());
            let manager = UdpManager::instance(false);
            let listen = |port, iface| {
                let groups = [group(SITE_GROUP, iface)];
                manager
                    .on_search_of(Family::V4, port, Takes::Any, &groups, Listened::Any)
                    .expect("a collector binds")
            };
            let mut every = listen(0, None);
            let mut named = listen(every.port(), Some("d24"));
            let answered = |listener: &mut SearchListener, n| {
                let addr = Ipv4Addr::new(10, 1, n, 1);
                let client = UdpSocket::bind((addr, 0)).expect("a client");
                socket2::SockRef::from(&client)
                    .set_multicast_if_v4(&addr)
                    .expect("IP_MULTICAST_IF");
                let to = SocketAddr::new(SITE_GROUP.parse().expect("a group"), listener.port());
                answer_to(listener, &client, to, 1);
            };
            answered(&mut named, 24);
            answered(&mut every, 0);
            let down = |n: usize| format!("link set d{n} down\n");
            test_netns::ip(&(0..20).map(down).collect::<String>());
            renew(&every);
            (20..25).for_each(|n| answered(&mut every, n));
        }

        /// What is sent to a group on an interface the host does not have
        /// goes where the routing table says, so the group is taken there
        /// until the interface comes, with a warning.
        #[epics_macros_rs::epics_test]
        async fn a_group_on_no_interface_of_the_host_is_taken_where_it_is_routed() {
            if !test_netns::enter() {
                return;
            }
            dual_link(&dual_route(0));
            let manager = UdpManager::instance(false);
            let mut listeners = None;
            let warned = warnings(|| listeners = Some(dual_listeners(&manager, Some("late0"))));
            let mut listeners = listeners.expect("the listeners");
            for (warned, group) in warned.iter().zip([SITE_GROUP, LINK_GROUP]) {
                let said = format!("{group} on interface late0: no such interface");
                assert!(warned.contains(&said), "{warned}");
            }
            assert_eq!(warned.len(), 2, "{warned:?}");
            let ports = listeners.each_ref().map(|l| l.port());
            let mut more = None;
            let again = warnings(|| more = Some(dual_listeners_at(&manager, ports, Some("late0"))));
            assert_eq!(again, warned, "said once, whoever asks for the same");
            let clients = dual_clients(0, ports);
            for (listener, (client, to)) in listeners.iter_mut().zip(&clients) {
                answer_to(listener, client, *to, 1);
            }
            test_netns::ip("link add late0 type dummy\nlink set late0 up\n");
            for listener in &listeners {
                renew(listener);
                assert_eq!(joined_on(listener), [on(SERVER, "late0", 0).scope_id()]);
            }
        }

        /// The interface a group is routed to is one of the host's like any
        /// other: beside the same group on another, and only for what comes
        /// in on it. It follows the route, and stays where there is none.
        #[epics_macros_rs::epics_test]
        async fn a_routed_group_is_on_the_interface_of_its_route() {
            if !test_netns::enter() {
                return;
            }
            dual_link("");
            test_netns::link(1);
            dual(1, &dual_route(1));
            let manager = UdpManager::instance(false);
            let mut named = dual_listeners(&manager, Some("s0"));
            let ports = named.each_ref().map(|l| l.port());
            let mut routed = dual_listeners_at(&manager, ports, Some("late0"));
            for (listener, (client, to)) in named.iter_mut().zip(&dual_clients(0, ports)) {
                answer_to(listener, client, *to, 1);
            }
            for (listener, (client, to)) in routed.iter_mut().zip(&dual_clients(1, ports)) {
                let from = client.local_addr().expect("the client's address");
                let until = deadline();
                let mut taken = false;
                while !taken {
                    assert!(Instant::now() < until, "nothing taken from {from}");
                    let codec = PvaCodec { big_endian: false };
                    client
                        .send_to(&codec.build_discover_search(1, from.port()), to)
                        .expect("send a SEARCH");
                    std::thread::yield_now();
                    while let Some(search) = listener.try_recv() {
                        let src = (search.src.ip(), search.src.port());
                        assert_eq!(src, (from.ip(), from.port()));
                        taken = true;
                    }
                }
            }
            drop(named);
            let index = |link| on(SERVER, link, 0).scope_id();
            let down = ["s0", "c0", "s1", "c1"].map(|link| format!("link set {link} down\n"));
            for (change, link) in [(dual_route(0), "s0"), (down.concat(), "s0")] {
                test_netns::ip(&change);
                for listener in &routed {
                    renew(listener);
                    assert_eq!(joined_on(listener), [index(link)], "{change}");
                }
            }
        }

        /// As above, where only the routing table names the interface, and
        /// another socket has the group on another one.
        #[epics_macros_rs::epics_test]
        async fn a_routed_group_is_joined_again_on_an_interface_remade_under_its_index() {
            if !test_netns::enter() {
                return;
            }
            dual_link(&dual_route(0));
            test_netns::link(1);
            dual(1, "");
            let other = UdpSocket::bind("0.0.0.0:0").expect("a socket");
            let site = SITE_GROUP.parse().expect("a group");
            let joined = other.join_multicast_v4(&site, &Ipv4Addr::new(10, 2, 0, 2));
            joined.expect("join on s1");
            let other = UdpSocket::bind("[::]:0").expect("a socket");
            let link = on(LINK_GROUP, "s1", 0);
            let joined = other.join_multicast_v6(link.ip(), link.scope_id());
            joined.expect("join on s1");
            let manager = UdpManager::instance(false);
            let mut listeners = dual_listeners(&manager, Some("late0"));
            remake_dual_link(&dual_route(0));
            listeners.iter().for_each(renew);
            let clients = dual_clients(0, listeners.each_ref().map(|l| l.port()));
            for (listener, (client, to)) in listeners.iter_mut().zip(&clients) {
                answer_to(listener, client, *to, 1);
            }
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
                    listeners: vec![addr.into()],
                    groups: vec![group(GROUP, Some(link))],
                    ..Default::default()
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
            assert!(Arc::ptr_eq(&collector_of(&first), &collector_of(&same)));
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

        /// The drivers of this build, as [`serve`] takes them.
        pub(crate) const DRIVERS: &[&str] = &[
            #[cfg(tokio_backend)]
            "tokio",
            "blocking",
            "reactor",
        ];

        /// A server for as long as the first is kept.
        pub(crate) fn serve(
            driver: &str,
            config: PvaServerConfig,
        ) -> (Box<dyn std::any::Any>, ServerReport) {
            let source = Arc::new(SharedSource::new());
            #[cfg(tokio_backend)]
            if driver == "tokio" {
                let server = crate::server_native::PvaServer::start(source, config);
                let server = server.expect("a server");
                let report = server.report();
                return (Box::new(server), report);
            }
            seed_env_overrides(&[(DRIVER_ENV.into(), driver.into())].into(), true);
            let bound = BoundPva::bind(source, config).expect("a server binds");
            let server = bound.serve(&crate::test_reactor()).expect("a server");
            assert_eq!(server.kind().as_str(), driver);
            let report = server.report_handle().report();
            (Box::new(server), report)
        }

        /// The addresses a server listens on leave the host one after the
        /// other, and the last comes back.
        #[epics_macros_rs::epics_test]
        async fn a_server_answers_from_the_listed_addresses_that_are_left() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            for driver in DRIVERS {
                // `s0` keeps an address, or the kernel's reverse path filter
                // drops all that comes in there.
                dual(0, "addr add 10.9.0.2/24 dev s0\n");
                dual(1, "");
                let listed = ["10.1.0.2", "10.2.0.2", "239.255.42.42@s0"]
                    .map(|i| Endpoint::parse(i, 0).expect("an interface"));
                let mut config = PvaServerConfig::isolated();
                config.interfaces = listed.to_vec();
                let (server, report) = serve(driver, config);
                // The server may run on this thread.
                let searches =
                    crate::test_reactor().spawn_blocking(move || search_as_they_leave(&report));
                searches.await.unwrap_or_else(|e| panic!("{driver}: {e}"));
                drop(server);
                for link in ["s0", "s1", "c0", "c1"] {
                    test_netns::ip(&format!("addr flush dev {link} scope global\n"));
                }
            }
        }

        fn search_as_they_leave(server: &ServerReport) {
            let mut witness = UdpManager::instance(true)
                .on_search(Family::V4, server.udp_port, Dests::Any, &[])
                .expect("the server's collector");
            let [(client, to), _] = dual_clients(0, [server.udp_port, 0]);
            let sent = std::cell::Cell::new(0);
            let send = || {
                sent.set(sent.get() + 1);
                let search = search_by(&client, sent.get());
                client.send_to(&search, to).expect("send a SEARCH");
            };
            // The first of the SEARCHes after `last` to be answered, and from
            // where.
            let answered_after = |last: u32| {
                let mut buf = [0u8; 1024];
                let until = deadline();
                loop {
                    assert!(Instant::now() < until, "none after {last} answered");
                    client
                        .set_read_timeout(Some(Duration::from_millis(10)))
                        .expect("a read timeout");
                    send();
                    while let Ok((n, from)) = client.recv_from(&mut buf) {
                        let seq = answered_seq(&buf[..n]);
                        if seq > last {
                            TcpStream::connect((from.ip(), server.tcp_port))
                                .expect("a server where the answer came from");
                            return (seq, from.ip().to_string());
                        }
                    }
                }
            };
            assert_eq!(answered_after(0).1, "10.1.0.2");
            test_netns::ip("addr del 10.1.0.2/24 dev s0\n");
            let last = sent.get();
            assert_eq!(answered_after(last), (last + 1, "10.2.0.2".into()));
            test_netns::ip("addr del 10.2.0.2/24 dev s1\n");
            let last = sent.get();
            let mut seen = Vec::new();
            let until = deadline();
            while !seen.contains(&(last + 3)) {
                assert!(Instant::now() < until, "taken: {seen:?}");
                send();
                std::thread::sleep(Duration::from_millis(1));
                drain(&mut witness, &mut seen);
            }
            test_netns::ip("addr add 10.2.0.2/24 brd + dev s1\n");
            let (answered, from) = answered_after(last);
            assert_eq!(from, "10.2.0.2");
            assert!(answered > last + 3, "SEARCH {answered} answered");
        }

        /// While an address is missing, the interfaces are read again once
        /// they changed in anything a reading lists, not before.
        #[test]
        fn a_missing_address_is_looked_for_once_the_interfaces_changed() {
            if !test_netns::enter() {
                return;
            }
            test_netns::ip("link add d0 type dummy\nlink set d0 addrgenmode none\n");
            let mut schedule = Schedule::new(Arc::default());
            let mut due = |missing: bool, ago| {
                schedule.doubts.missing.store(missing, Ordering::Release);
                schedule.last = Some(Reading {
                    at: Instant::now().checked_sub(ago).expect("a host up so long"),
                    listed: Some(Vec::new()),
                });
                schedule.due(0, false)
            };
            assert!(!due(true, IFACE_RETRY), "nothing changed");
            for change in [
                "addr add 10.1.0.2/24 dev d0",
                "link set d0 up",
                "addr add fd00:1::2/64 dev d0 nodad",
                "link set d0 down",
                "link set d0 name d1",
                "link del d1",
                "link add d0 type dummy",
            ] {
                test_netns::ip(&format!("{change}\n"));
                assert!(!due(false, IFACE_RETRY), "{change}: none missing");
                assert!(!due(true, Duration::ZERO), "{change}: only just read");
                // An IPv6 address is told of once it can be used.
                let until = deadline();
                while !due(true, IFACE_MISSING) {
                    assert!(Instant::now() < until, "{change}: not told");
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
            let many: String = (1..200)
                .map(|n| format!("addr add 10.2.0.{n}/24 dev d0\n"))
                .collect();
            test_netns::ip(&many);
            assert!(due(true, IFACE_MISSING), "more than there is room for");
            assert!(!due(true, IFACE_RETRY), "all of them read");
        }

        /// The first SEARCH [`IFACE_MISSING`] after the last reading, or
        /// [`IFACE_RETRY`] where nothing tells of the change, finds an address
        /// that is back, however it was sent and whichever listener took it.
        #[epics_macros_rs::epics_test]
        async fn a_search_finds_a_listed_address_that_is_back() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            // `s0` keeps an address, or the kernel's reverse path filter drops
            // all that comes in there.
            dual(0, "addr add 10.8.0.2/24 dev s0\n");
            test_netns::ip(
                "addr add 10.9.0.2/24 dev s1\n\
                 addr add fd00:9::2/64 dev s1 nodad\n\
                 addr del 10.1.0.2/24 dev s0\n",
            );
            const V4: &str = "10.1.0.2";
            const V6: &str = "fd00:1::2";
            for (listed, asked, to, told) in [
                (&[V4][..], SITE_GROUP, "10.1.0.255", true),
                (&["10.9.0.2", V4], SITE_GROUP, "10.1.0.255", true),
                (&["10.9.0.2", V4], SITE_GROUP, V4, true),
                (&["10.9.0.2", V4], SITE_GROUP, SITE_GROUP, true),
                (&[V4], SITE_GROUP, SITE_GROUP, true),
                (&["fd00:9::2", V6], LINK_GROUP, LINK_GROUP, true),
                (&["10.9.0.2", V4], SITE_GROUP, "10.1.0.255", false),
            ] {
                let ips = |ip: &&str| ip.parse::<IpAddr>().expect("an address");
                let addrs: Vec<SocketAddr> = listed.iter().map(|ip| (ips(ip), 0).into()).collect();
                let interfaces = ServerInterfaces {
                    listeners: addrs.clone(),
                    addrs,
                    groups: vec![group(asked, Some("s0"))],
                    ..Default::default()
                };
                let manager = UdpManager::instance(false);
                let listeners = interfaces.listen(&manager, 0).expect("listeners");
                let (family, listener, back) = match (listeners.v4, listeners.v6) {
                    (Some(v4), None) => (Family::V4, v4, format!("{V4}/24 brd +")),
                    (None, Some(v6)) => (Family::V6, v6, format!("{V6}/64 nodad")),
                    _ => panic!("listeners of both families"),
                };
                let got = sources_once_back(&manager, family, listener, &back, ips(&to), told);
                test_netns::ip(&format!("addr del {back} dev s0\n"));
                let first = got.first().map(IpAddr::to_string);
                let case = format!("{listed:?} {to} {told}");
                assert_eq!(first.as_deref(), listed.last().copied(), "{case}");
            }
        }

        /// One sent to an address that was on no interface goes to every
        /// server of the host, though none lists it.
        #[epics_macros_rs::epics_test]
        async fn a_search_to_an_address_that_is_new_is_forwarded() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            dual(
                0,
                "addr add 10.8.0.2/24 dev s0\naddr del 10.1.0.2/24 dev s0\n",
            );
            let manager = UdpManager::instance(false);
            let listeners = ServerInterfaces::default().listen(&manager, 0);
            let listener = listeners.expect("listeners").v4.expect("on v4");
            let to = Ipv4Addr::new(10, 1, 0, 2);
            let back = format!("{to}/24 brd +");
            let got = sources_once_back(&manager, Family::V4, listener, &back, to.into(), false);
            // Only the tag of the forward names the address.
            assert_eq!(got, [IpAddr::from(to), Family::V4.any()]);
        }

        /// The addresses to answer a SEARCH sent `to` from, by a collector
        /// with the listeners of that of `listener`, which last read the
        /// interfaces before `s0` had `back`: [`IFACE_MISSING`] ago and `told`
        /// of it, or [`IFACE_RETRY`] ago.
        fn sources_once_back(
            manager: &UdpManager,
            family: Family,
            mut listener: SearchListener,
            back: &str,
            to: IpAddr,
            told: bool,
        ) -> Vec<IpAddr> {
            let witness = manager.on_search(family, listener.port(), Dests::Any, &[]);
            let mut witness = witness.expect("the collector of the listener");
            let members = std::mem::take(&mut *collector_of(&listener).members.lock());
            // The kernel tells the socket bound last first.
            let all_told = IfaceChanges::watch().expect("notices");
            let changes = told.then(|| IfaceChanges::watch().expect("notices"));
            test_netns::ip(&format!("addr add {back} dev s0\n"));
            let until = deadline();
            while !all_told.any() {
                assert!(Instant::now() < until, "{back}: not told");
                std::thread::sleep(Duration::from_millis(1));
            }
            let ago = if told { IFACE_MISSING } else { IFACE_RETRY };
            let bound = CollectorUdpSocket::bind(SocketAddr::new(family.any(), 0));
            let socket = bound.expect("a collector binds");
            let port = socket.local_addr().expect("its address").port();
            let on = Socket {
                port,
                family,
                socket,
            };
            let indexes = Host::read().expect("the interfaces").indexes;
            let mut schedule = Schedule {
                doubts: Arc::clone(&members.doubts),
                last: Some(Reading {
                    at: Instant::now().checked_sub(ago).expect("a host up so long"),
                    listed: Some(indexes.into_iter().map(|(_, index)| index).collect()),
                }),
                changes,
            };
            let mut routes = Routes {
                port,
                host: (family == Family::V4).then(HostRoutes::default),
            };
            for &at in &members.joined {
                on.socket.join(at).expect("a group joined before");
            }
            let members = Mutex::new(members);
            let stop = AtomicBool::new(false);
            let taken = std::thread::scope(|scope| {
                scope.spawn(|| receive(&on, &mut schedule, &mut routes, &members, &stop, 0x10000));
                let [v4, v6] = dual_clients(0, [port; 2]);
                let (client, mut dest) = if to.is_ipv4() { v4 } else { v6 };
                if !to.is_multicast() {
                    dest.set_ip(to);
                }
                let sent = client.send_to(&search_by(&client, 1), dest);
                let until = deadline();
                while sent.is_ok() && witness.queued() == 0 && Instant::now() < until {
                    std::thread::sleep(Duration::from_millis(1));
                }
                stop.store(true, Ordering::Release);
                on.socket.wake();
                sent.expect("send a SEARCH");
                witness.try_recv()
            });
            assert!(taken.is_some(), "no SEARCH sent to {to} was received");
            assert!(!schedule.doubts.missing.load(Ordering::Acquire), "{back}");
            let got = listener.try_recv();
            got.map_or(Vec::new(), |search| search.reply_from.ips)
        }

        /// The interface comes back under another index, which leaves its old
        /// one to another interface that has the same address.
        #[epics_macros_rs::epics_test]
        async fn a_link_local_address_is_on_its_interface_made_again() {
            if !test_netns::enter() {
                return;
            }
            test_netns::link(0);
            let addr = on(SERVER, "s0", 0);
            let interfaces = ServerInterfaces {
                addrs: vec![addr.into()],
                listeners: vec![addr.into()],
                groups: ["s0", "s1"].map(|on| group(LINK_GROUP, Some(on))).into(),
                ..Default::default()
            };
            let manager = UdpManager::instance(false);
            let listeners = interfaces.listen(&manager, 0);
            let mut listener = listeners.expect("listeners").v6.expect("on v6");
            let was = addr.scope_id();
            test_netns::ip(&format!(
                "link del s0\n\
                 link add s1 index {was} type veth peer name c1\n\
                 link set s1 addrgenmode none up\n\
                 link set c1 addrgenmode none up\n\
                 addr add fe80::7/64 dev s1 nodad\n\
                 addr add {CLIENT}/64 dev c1 nodad\n\
                 link add s0 index {} type veth peer name c0\n\
                 link set s0 addrgenmode none up\n\
                 link set c0 addrgenmode none up\n\
                 addr add {SERVER}/64 dev s0 nodad\n\
                 addr add {CLIENT}/64 dev c0 nodad\n",
                was + 50
            ));
            let client = UdpSocket::bind(on(CLIENT, "c0", 0)).expect("a client");
            let port = listener.port();
            for (seq, to) in [(1, SERVER), (2, LINK_GROUP)] {
                let got = answer_to(&mut listener, &client, on(to, "c0", port).into(), seq);
                assert_eq!(got, on(SERVER, "c0", port).into(), "sent to {to}");
            }
            let other = UdpSocket::bind(on(CLIENT, "c1", 0)).expect("a client");
            let to = on(LINK_GROUP, "c1", port).into();
            assert!(!answers(&manager, &mut listener, &other, to));
        }

        /// The listener of a link-local address stays bound to the index the
        /// interface had, so it accepts none of the circuits asked of the one
        /// made again.
        #[epics_macros_rs::epics_test]
        async fn a_client_can_connect_where_an_interface_made_again_answers_from() {
            const PUBLIC: &str = "fd00:1::2";
            if !test_netns::enter() {
                return;
            }
            let link_up = || {
                test_netns::link(0);
                test_netns::ip(&format!("addr add {PUBLIC}/64 dev s0 nodad\n"));
            };
            link_up();
            let on_public: SocketAddr = format!("[{PUBLIC}]:0").parse().expect("an address");
            let bound = [on(SERVER, "s0", 0).into(), on_public]
                .map(|addr: SocketAddr| std::net::TcpListener::bind(addr).expect("a listener"));
            let addrs: Vec<SocketAddr> = bound
                .each_ref()
                .map(|l| l.local_addr().expect("one"))
                .into();
            let interfaces = ServerInterfaces {
                listeners: addrs.clone(),
                addrs,
                groups: vec![group(LINK_GROUP, Some("s0"))],
                ..Default::default()
            };
            let manager = UdpManager::instance(false);
            let listeners = interfaces.listen(&manager, 0);
            let mut listener = listeners.expect("listeners").v6.expect("on v6");
            for made in ["first", "again"] {
                if made == "again" {
                    test_netns::ip("link del s0\n");
                    link_up();
                }
                let client = UdpSocket::bind(on(CLIENT, "c0", 0)).expect("a client");
                for (seq, to) in [(1, SERVER), (2, LINK_GROUP)] {
                    let to = on(to, "c0", listener.port()).into();
                    let from = answer_to(&mut listener, &client, to, seq).ip();
                    let (server, scope) = match from == on_public.ip() {
                        true => (&bound[1], 0),
                        false => (&bound[0], on(SERVER, "s0", 0).scope_id()),
                    };
                    let IpAddr::V6(ip) = from else {
                        panic!("{from} answered on v6");
                    };
                    let port = server.local_addr().expect("one").port();
                    let circuit =
                        std::net::TcpStream::connect(SocketAddrV6::new(ip, port, 0, scope));
                    assert!(circuit.is_ok(), "{made}, {to}: {from} {circuit:?}");
                }
            }
        }

        /// The interface the SEARCH came in on leads nowhere there. No address
        /// is gone, so no interface read is asked for.
        #[epics_macros_rs::epics_test]
        async fn a_reply_address_of_another_link_is_reached_by_that_link() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            test_netns::ip(
                "addr add fd00:1::2/64 dev s0 nodad\n\
                 addr add fd00:2::2/64 dev s1 nodad\n",
            );
            let listener = v6_listener();
            let dest = "[fd00:2::9]:9".parse().expect("an address");
            for ip in ["fd00:1::2", "::"] {
                let from = ReplyFrom {
                    ips: vec![ip.parse().expect("an address")],
                    ifindex: on(SERVER, "s0", 0).scope_id(),
                };
                listener
                    .answers()
                    .reply(&[7; 8], dest, &from)
                    .expect("a route by s1");
                let refused = &collector_of(&listener).doubts.refused;
                assert!(!refused.load(Ordering::Acquire), "from {ip}");
            }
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

    /// The number of a collector that must receive every unicast sent to it.
    /// One picked by `bind(0)` can also be given to a process that sets the
    /// reuse options before its own `bind(0)`, as pvxs does, and that one is
    /// then handed some of them.
    pub(crate) fn own_number() -> named_port::HeldPort {
        named_port::HeldPort::udp()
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
        assert!(Arc::ptr_eq(&collector_of(&a), &collector_of(&b)));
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
        drop(b);
        assert!(!open(), "the last listener closes it");
    }

    /// The receive a closing ends began after the SEARCH before it, so alone
    /// it lasts [`COLLECTOR_WAKE`] from there; a round the host stalled for
    /// that long says nothing.
    ///
    /// [`COLLECTOR_WAKE`]: epics_base_rs::net::COLLECTOR_WAKE
    #[test]
    fn closing_a_collector_wakes_its_receive() {
        let senders = senders(1);
        let woken = (0..3).any(|_| {
            let lease = own_number();
            let mut listener = UdpManager::instance(false)
                .on_search(Family::V4, lease.port, Dests::Any, &[])
                .expect("a collector binds");
            let start = Instant::now();
            send_from_each(&senders, lease.port, |_| 1);
            listener.blocking_recv().expect("the SEARCH");
            drop(listener);
            start.elapsed() < epics_base_rs::net::COLLECTOR_WAKE
        });
        assert!(woken, "closing waited out the receive's wake tick");
    }

    /// The forward through the group is what reaches a second socket on the
    /// port, as a second process's would be: every SEARCH sent to this host
    /// reaches both, whichever of them the kernel handed it to.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn every_collector_on_a_port_receives_a_search_sent_to_this_host() {
        let lease = own_number();
        let port = lease.port;
        let mut first = UdpManager::instance(false)
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("a collector binds");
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
        let hold = listener.hold.lock();
        let Listener { collector, id } = hold.as_ref().expect("the listener is not stopped");
        let listeners = collector.members.lock();
        let entry = listeners
            .entries
            .iter()
            .find(|e| e.id == *id)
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
        let lease = own_number();
        let idle = UdpManager::instance(false)
            .on_search(Family::V4, lease.port, Dests::Any, &[])
            .expect("a collector binds");
        let senders = senders(1);
        for id in 0..BURST {
            send_from_each(&senders, lease.port, |_| id as u32);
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
        let lease = own_number();
        let port = lease.port;
        let idle = manager
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("a collector binds");
        let mut reading = manager
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("the same collector");
        let name = "F".repeat(8000);
        let len = DATAGRAM_OVERHEAD + search_frame_named(0, &name).len();
        let fits = collector_of(&idle)
            .socket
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
        let lease = own_number();
        let port = lease.port;
        let mut listener = UdpManager::instance(false)
            .on_search(Family::V4, port, Dests::Any, &[])
            .expect("a collector binds");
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
            .answers()
            .reply(b"pinned", to, &pinned.into())
            .expect("a pinned send");
        let (n, from) = client.recv_from(&mut buf).expect("the pinned reply");
        assert_eq!((&buf[..n], from.ip()), (&b"pinned"[..], IpAddr::V4(pinned)));
        listener
            .answers()
            .reply(b"routed", to, &Ipv4Addr::UNSPECIFIED.into())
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
    fn a_reply_leaves_from_the_first_of_its_addresses_the_host_has() {
        let listener = UdpManager::instance(false)
            .on_search(Family::V4, 0, Dests::Any, &[])
            .expect("a collector binds");
        let client = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a client");
        client
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("a read timeout");
        let to = client.local_addr().expect("the client's address");
        let collector = collector_of(&listener);
        let reply = |bytes: &[u8], ips: &[Ipv4Addr]| {
            collector.doubts.refused.store(false, Ordering::Release);
            let ips = ips.iter().copied().map(IpAddr::V4).collect();
            let sent = listener
                .answers()
                .reply(bytes, to, &ReplyFrom { ips, ifindex: 0 });
            (sent, collector.doubts.refused.load(Ordering::Acquire))
        };
        let [first, second] = [2, 3].map(|n| Ipv4Addr::new(127, 0, 0, n));
        let gone = Ipv4Addr::new(192, 0, 2, 1);
        // Refused with EINVAL by every kernel, as any address that is not the
        // host's is by one before Linux 5.4.
        let invalid = Ipv4Addr::new(224, 0, 0, 1);
        for (nth, (ips, from, refused)) in (0u8..).zip([
            (&[first, second][..], first, false),
            (&[gone, second], second, true),
            (&[invalid, gone, first], first, true),
        ]) {
            let (sent, found_one_gone) = reply(&[nth], ips);
            sent.expect("a reply");
            assert_eq!(found_one_gone, refused, "{ips:?}");
            let mut buf = [0u8; 8];
            let (n, sender) = client.recv_from(&mut buf).expect("the reply");
            assert_eq!((&buf[..n], sender.ip()), (&[nth][..], from.into()));
        }
        for ips in [&[gone][..], &[invalid, gone]] {
            let (sent, found_one_gone) = reply(b"gone", ips);
            let errno = sent.expect_err("no address to send from").raw_os_error();
            assert_eq!((errno, found_one_gone), (Some(libc::ENETUNREACH), true));
        }
        client.set_nonblocking(true).expect("set_nonblocking");
        let unsent = client.recv(&mut [0u8; 8]).expect_err("nothing was sent");
        assert_eq!(unsent.kind(), io::ErrorKind::WouldBlock);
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
        let hold = listener.hold.lock();
        let collector = &hold
            .as_ref()
            .expect("the listener is not stopped")
            .collector;
        let socket = socket2::SockRef::from(collector.socket.socket.socket());
        assert!(!socket.multicast_all_v4().expect("IP_MULTICAST_ALL"));
    }

    /// A beacon listener that does not read drops what does not fit, and
    /// holds no other listener up.
    #[test]
    fn a_full_beacon_queue_drops_without_holding_the_collector() {
        let manager = UdpManager::instance(false);
        let (idle_tx, idle_rx) = mpsc::channel(4);
        let lease = own_number();
        let port = lease.port;
        let _idle = manager
            .on_beacon(Family::V4, port, Dests::Any, &[], idle_tx)
            .expect("a collector binds");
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

    /// A beacon queue ends when the last of its listeners is dropped, after
    /// what was queued.
    #[test]
    fn a_beacon_queue_ends_with_its_last_listener() {
        let manager = UdpManager::instance(false);
        let (tx, mut rx) = mpsc::channel(4);
        let lease = own_number();
        let port = lease.port;
        let [first, last] = [tx.clone(), tx].map(|tx| {
            manager
                .on_beacon(Family::V4, port, Dests::Any, &[], tx)
                .expect("a collector binds")
        });
        drop(first);
        let sender = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("a sender");
        sender
            .send_to(&beacon_frame(), (Ipv4Addr::LOCALHOST, port))
            .expect("send a BEACON");
        let until = deadline();
        while rx.is_empty() {
            assert!(Instant::now() < until, "the BEACON never arrived");
            std::thread::yield_now();
        }
        drop(last);
        let got = rx.blocking_recv().expect("the queued BEACON");
        assert_eq!(got.bytes[..], beacon_frame()[..]);
        assert!(rx.blocking_recv().is_none(), "one listener was left");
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

    /// A join that fails is said once to each listener that asks for it,
    /// however often it is tried again, and holds up no other.
    #[test]
    fn a_failed_join_is_logged_once_for_each_listener() {
        let joins = Group::V4 {
            group: Ipv4Addr::new(239, 255, 7, 7),
            iface: Ipv4Addr::LOCALHOST,
        };
        let fails = Group::V4 {
            group: Ipv4Addr::new(239, 255, 7, 8),
            iface: Ipv4Addr::new(192, 0, 2, 1),
        };
        let manager = UdpManager::instance(false);
        let listen = |port| {
            manager
                .on_beacon(
                    Family::V4,
                    port,
                    Dests::Any,
                    &[fails, joins],
                    mpsc::channel(1).0,
                )
                .expect("a collector binds")
        };
        let first = listen(0);
        let mut second = None;
        let warned = warnings(|| second = Some(listen(first.port())));
        assert_eq!(warned.len(), 1, "{warned:?}");
        assert!(
            warned[0].contains("239.255.7.8 on interface 192.0.2.1"),
            "{warned:?}"
        );
        let mut members = first.collector.members.lock();
        let again = warnings(|| members.renew(Host::read(), &first.collector.socket));
        assert!(again.is_empty(), "{again:?}");
        let joined = Host::read().expect("the interfaces").at(joins);
        assert_eq!(members.joined, Vec::from_iter(joined));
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
