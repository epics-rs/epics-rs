//! Where the UDP SEARCHes go.

use std::future::poll_fn;
use std::io;
use std::net::{Ipv4Addr, SocketAddr};
use std::task::Poll;
use std::time::{Duration, Instant};

use epics_base_rs::net::iface_v4;
use epics_base_rs::runtime::env_table::{EPICS_CA_ADDR_LIST, EPICS_CA_AUTO_ADDR_LIST};

use super::{AddrEntry, epics_rs_client_ignore};
#[cfg(all(feature = "client", tokio_backend))]
use crate::discovery::DiscoveryEvent;

/// How old the interfaces' broadcast addresses may be when a SEARCH is sent.
const INTERFACE_RECHECK: Duration = Duration::from_secs(15);

/// The SEARCH destinations, one list per source that names addresses, so that
/// a source changing its own list never touches an address another one named.
#[derive(Debug, Default)]
pub(crate) struct SearchDests {
    /// `EPICS_CA_AUTO_ADDR_LIST`: `None` when off, or replaced by
    /// [`Self::set`].
    interfaces: Option<InterfaceDests>,
    /// `EPICS_CA_ADDR_LIST` and the addresses the application gave.
    operator: Vec<AddrEntry>,
    /// What each service discovery backend has now. `None` when replaced by
    /// [`Self::set`].
    #[cfg(all(feature = "client", tokio_backend))]
    discovered: Option<Vec<Discovered>>,
    /// Every address above once, in that order.
    union: Vec<SocketAddr>,
}

/// One backend's address. It leaves with the last instance the backend
/// reported there, or at the first removal when only the startup scan gave
/// it.
#[cfg(all(feature = "client", tokio_backend))]
#[derive(Debug)]
struct Discovered {
    backend: usize,
    addr: SocketAddr,
    instances: usize,
}

/// The broadcast address of every up, non-loopback interface, or loopback on
/// a host that has none (`iocinf.cpp:195-223`), so that an IOC on the same
/// host is found without a network.
#[derive(Debug)]
struct InterfaceDests {
    port: u16,
    read: fn() -> io::Result<Vec<Ipv4Addr>>,
    read_at: Instant,
    addrs: Vec<Ipv4Addr>,
}

impl InterfaceDests {
    fn new(port: u16, read: fn() -> io::Result<Vec<Ipv4Addr>>) -> Self {
        Self {
            port,
            read,
            read_at: Instant::now(),
            addrs: or_loopback(read().unwrap_or_default()),
        }
    }

    /// Whether another look, due after [`INTERFACE_RECHECK`], found other
    /// addresses. A look that fails keeps the last ones.
    fn refresh(&mut self) -> bool {
        if self.read_at.elapsed() < INTERFACE_RECHECK {
            return false;
        }
        self.read_at = Instant::now();
        let Ok(addrs) = (self.read)().map(or_loopback) else {
            return false;
        };
        if addrs == self.addrs {
            return false;
        }
        tracing::info!(old = ?self.addrs, new = ?addrs, "ca-rs: interface broadcast addresses changed");
        self.addrs = addrs;
        true
    }
}

fn or_loopback(mut addrs: Vec<Ipv4Addr>) -> Vec<Ipv4Addr> {
    if addrs.is_empty() {
        addrs.push(Ipv4Addr::LOCALHOST);
    }
    addrs
}

fn interface_broadcasts() -> io::Result<Vec<Ipv4Addr>> {
    let mut addrs = Vec::new();
    for iface in iface_v4::enumerate()? {
        // Two addresses of one subnet have the same broadcast address.
        if let Some(addr) = iface.search_destination().filter(|a| !addrs.contains(a)) {
            addrs.push(addr);
        }
    }
    Ok(addrs)
}

impl SearchDests {
    /// C `configureChannelAccessAddressList` (`iocinf.cpp:166`), which names
    /// on stderr each address its list has twice.
    pub(crate) fn from_env() -> Self {
        let port = epics_base_rs::runtime::net::ca_server_port();
        // C `iocinf.cpp:186-193`: off when the value contains "no" or "NO".
        // The server's variable is read by `envGetBoolConfigParam` instead.
        let auto = EPICS_CA_AUTO_ADDR_LIST.get().unwrap_or_default();
        let interfaces = (!(auto.contains("no") || auto.contains("NO")))
            .then(|| InterfaceDests::new(port, interface_broadcasts));

        let ignored = epics_rs_client_ignore();
        let operator = EPICS_CA_ADDR_LIST.get().map_or_else(Vec::new, |list| {
            crate::iocinf::add_addr_to_channel_access_address_list(
                &list,
                "EPICS_CA_ADDR_LIST",
                port,
            )
        });
        let operator = operator
            .into_iter()
            .filter(|tok| {
                let ignore = matches!(tok.sock, SocketAddr::V4(a) if ignored.contains(a.ip()));
                if ignore {
                    tracing::debug!(
                        target: "epics_ca_rs::client",
                        addr = %tok.sock,
                        "EPICS_RS_CLIENT_IGNORE: dropping ADDR_LIST entry"
                    );
                }
                !ignore
            })
            .map(|tok| AddrEntry::new(tok.sock, tok.hostname, tok.port))
            .collect();

        let mut dests = Self {
            interfaces,
            operator,
            #[cfg(all(feature = "client", tokio_backend))]
            discovered: Some(Vec::new()),
            union: Vec::new(),
        };
        dests.union =
            crate::iocinf::remove_duplicate_addresses(dests.named().collect(), |addr| *addr);
        dests
    }

    /// Exactly `list`, whatever the environment, the interfaces and service
    /// discovery say, now and later: libca `configureChannelAccessAddressList`
    /// (`iocinf.cpp:166`).
    pub(crate) fn set(&mut self, list: Vec<SocketAddr>) {
        tracing::info!(count = list.len(), "ca-rs: addr_list replaced");
        *self = Self {
            operator: list.into_iter().map(literal).collect(),
            ..Self::default()
        };
        self.unite();
    }

    /// The application's address: libca `addAddrToChannelAccessAddressList`
    /// (`iocinf.cpp:45`).
    pub(crate) fn add(&mut self, addr: SocketAddr) {
        // A host name that has `addr` now may move off it.
        let has = |e: &AddrEntry| e.hostname.is_none() && e.sock == addr;
        if !self.operator.iter().any(has) {
            self.operator.push(literal(addr));
            self.unite();
            tracing::info!(?addr, "ca-rs: addr_list += (programmatic)");
        }
    }

    /// What `backend`'s startup scan found.
    #[cfg(all(feature = "client", tokio_backend))]
    pub(crate) fn scanned(&mut self, backend: usize, addrs: Vec<SocketAddr>) {
        let Some(discovered) = &mut self.discovered else {
            return;
        };
        for addr in addrs {
            entry(discovered, backend, addr);
        }
        self.unite();
    }

    /// `backend`'s next live update.
    #[cfg(all(feature = "client", tokio_backend))]
    pub(crate) fn discovery(&mut self, backend: usize, event: &DiscoveryEvent) {
        let Some(discovered) = &mut self.discovered else {
            return;
        };
        match *event {
            DiscoveryEvent::Added { addr, .. } => {
                let at = entry(discovered, backend, addr);
                discovered[at].instances += 1;
                tracing::info!(?addr, "ca-rs: addr_list += (discovery)");
            }
            DiscoveryEvent::Removed { addr, .. } => {
                let Some(at) = position(discovered, backend, addr) else {
                    tracing::debug!(%addr, "discovery Removed for untracked address — ignored");
                    return;
                };
                let instances = &mut discovered[at].instances;
                *instances = instances.saturating_sub(1);
                if *instances == 0 {
                    discovered.remove(at);
                    tracing::info!(?addr, "ca-rs: addr_list -= (discovery removal)");
                }
            }
        }
        self.unite();
    }

    /// Where a SEARCH sent now goes.
    pub(crate) fn current(&mut self) -> &[SocketAddr] {
        if self
            .interfaces
            .as_mut()
            .is_some_and(InterfaceDests::refresh)
        {
            self.unite();
        }
        &self.union
    }

    /// Look the operator's host names up again. [`Self::looked_up`] takes the
    /// answers; until then, or without one, a name keeps its last address.
    pub(crate) fn look_up_hosts(&mut self) {
        for entry in &mut self.operator {
            entry.look_up();
        }
    }

    /// Until a lookup ends, whose answer is then in [`Self::current`]. Never,
    /// while none is under way.
    pub(crate) async fn looked_up(&mut self) {
        poll_fn(|cx| {
            let mut ended = false;
            for entry in &mut self.operator {
                ended |= entry.poll_lookup(cx).is_ready();
            }
            if ended {
                self.unite();
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    fn named(&self) -> impl Iterator<Item = SocketAddr> {
        let interfaces = self.interfaces.iter().flat_map(|i| {
            let port = i.port;
            i.addrs.iter().map(move |ip| SocketAddr::from((*ip, port)))
        });
        let named = interfaces.chain(self.operator.iter().map(|e| e.sock));
        #[cfg(all(feature = "client", tokio_backend))]
        let named = named.chain(self.discovered.iter().flatten().map(|d| d.addr));
        named
    }

    fn unite(&mut self) {
        let mut union = Vec::new();
        for addr in self.named() {
            if !union.contains(&addr) {
                union.push(addr);
            }
        }
        self.union = union;
    }
}

#[cfg(all(feature = "client", tokio_backend))]
fn position(discovered: &[Discovered], backend: usize, addr: SocketAddr) -> Option<usize> {
    discovered
        .iter()
        .position(|d| d.backend == backend && d.addr == addr)
}

/// Where `backend`'s `addr` is in the list, added if it was not.
#[cfg(all(feature = "client", tokio_backend))]
fn entry(discovered: &mut Vec<Discovered>, backend: usize, addr: SocketAddr) -> usize {
    position(discovered, backend, addr).unwrap_or_else(|| {
        discovered.push(Discovered {
            backend,
            addr,
            instances: 0,
        });
        discovered.len() - 1
    })
}

fn literal(addr: SocketAddr) -> AddrEntry {
    AddrEntry::new(addr, None, addr.port())
}

#[cfg(test)]
impl SearchDests {
    /// No address yet, and every source may name one.
    pub(crate) fn empty() -> Self {
        Self {
            #[cfg(all(feature = "client", tokio_backend))]
            discovered: Some(Vec::new()),
            ..Self::default()
        }
    }
}

#[cfg(all(test, tokio_backend))]
impl SearchDests {
    pub(crate) fn of(list: &[SocketAddr]) -> Self {
        let mut dests = Self::default();
        dests.set(list.to_vec());
        dests
    }

    pub(crate) fn push_host(&mut self, entry: AddrEntry) {
        self.operator.push(entry);
        self.unite();
    }
}

#[cfg(test)]
mod tests {
    use super::super::HeldResolver;
    use super::*;
    use std::cell::RefCell;

    const NIC_A: Ipv4Addr = Ipv4Addr::new(192, 168, 1, 255);
    const NIC_B: Ipv4Addr = Ipv4Addr::new(10, 0, 0, 255);

    thread_local! {
        static IFACES: RefCell<Option<Vec<Ipv4Addr>>> = const { RefCell::new(None) };
    }

    fn read() -> io::Result<Vec<Ipv4Addr>> {
        IFACES
            .with_borrow(Clone::clone)
            .ok_or_else(|| io::ErrorKind::Other.into())
    }

    /// The host's interfaces have these broadcast addresses from now on; with
    /// `None`, reading them fails.
    fn ifaces(addrs: Option<&[Ipv4Addr]>) {
        IFACES.set(addrs.map(<[_]>::to_vec));
    }

    fn auto(port: u16) -> SearchDests {
        let mut dests = SearchDests {
            interfaces: Some(InterfaceDests::new(port, read)),
            ..SearchDests::default()
        };
        dests.unite();
        dests
    }

    /// As if the last look at the interfaces were [`INTERFACE_RECHECK`] old.
    #[cfg(unix)]
    fn age(dests: &mut SearchDests) {
        let interfaces = dests.interfaces.as_mut().unwrap();
        interfaces.read_at = Instant::now().checked_sub(INTERFACE_RECHECK).unwrap();
    }

    fn at(ip: Ipv4Addr) -> SocketAddr {
        SocketAddr::from((ip, 5064))
    }

    /// Loopback stands in for the broadcasts only while there are none, and
    /// the port is the configured server port.
    #[test]
    fn loopback_stands_in_only_for_a_host_with_no_broadcast_address() {
        ifaces(Some(&[]));
        assert_eq!(
            auto(5066).current(),
            [SocketAddr::from((Ipv4Addr::LOCALHOST, 5066))]
        );
        ifaces(Some(&[NIC_A, NIC_B]));
        assert_eq!(auto(5064).current(), [at(NIC_A), at(NIC_B)]);
    }

    /// A client made before the network is up searches it once it is, and
    /// stops searching a subnet the host has left.
    #[cfg(unix)]
    #[test]
    fn the_broadcast_addresses_follow_the_interfaces() {
        ifaces(Some(&[]));
        let mut dests = auto(5064);
        ifaces(Some(&[NIC_A]));
        assert_eq!(dests.current(), [at(Ipv4Addr::LOCALHOST)], "read too early");
        age(&mut dests);
        assert_eq!(dests.current(), [at(NIC_A)]);

        ifaces(Some(&[NIC_B]));
        age(&mut dests);
        assert_eq!(dests.current(), [at(NIC_B)]);

        ifaces(None);
        age(&mut dests);
        assert_eq!(
            dests.current(),
            [at(NIC_B)],
            "a failed read is not a change"
        );
    }

    /// An address the operator also named is searched once, and stays when
    /// the interface that had it goes.
    #[cfg(unix)]
    #[test]
    fn an_interface_going_away_leaves_the_operators_address() {
        ifaces(Some(&[NIC_A]));
        let mut dests = auto(5064);
        dests.add(at(NIC_A));
        assert_eq!(dests.current(), [at(NIC_A)]);
        ifaces(Some(&[NIC_B]));
        age(&mut dests);
        assert_eq!(dests.current(), [at(NIC_B), at(NIC_A)]);
    }

    #[cfg(all(feature = "client", tokio_backend))]
    fn added(addr: SocketAddr) -> DiscoveryEvent {
        DiscoveryEvent::Added {
            instance: "ioc".into(),
            addr,
        }
    }

    #[cfg(all(feature = "client", tokio_backend))]
    fn removed(addr: SocketAddr) -> DiscoveryEvent {
        DiscoveryEvent::Removed {
            instance: "ioc".into(),
            addr,
        }
    }

    /// An address leaves with the last source that named it: a removal ends
    /// one instance of one backend.
    #[cfg(all(feature = "client", tokio_backend))]
    #[test]
    fn a_discovered_address_leaves_with_its_last_source() {
        let addr = at(NIC_A);
        let mut dests = SearchDests::empty();
        dests.scanned(0, vec![addr]);
        dests.discovery(0, &added(addr));
        dests.discovery(0, &added(addr));
        dests.discovery(1, &added(addr));
        assert_eq!(dests.current(), [addr]);

        dests.discovery(0, &removed(addr));
        assert_eq!(dests.current(), [addr], "backend 0 has a second instance");
        dests.discovery(0, &removed(addr));
        assert_eq!(dests.current(), [addr], "backend 1 has it");
        dests.discovery(0, &removed(addr));
        assert_eq!(dests.current(), [addr], "backend 0 had no more to remove");
        dests.discovery(1, &removed(addr));
        assert_eq!(dests.current(), []);
    }

    /// No removal, whether of an address the backend had found or not, takes
    /// one the operator or the application named.
    #[cfg(all(feature = "client", tokio_backend))]
    #[test]
    fn a_removal_leaves_the_operators_address() {
        let addr = at(NIC_A);
        let mut dests = SearchDests::empty();
        dests.scanned(0, vec![addr]);
        dests.add(addr);
        dests.discovery(0, &added(addr));
        assert_eq!(dests.current(), [addr]);
        dests.discovery(0, &removed(addr));
        assert_eq!(dests.current(), [addr]);
        dests.discovery(0, &removed(addr));
        assert_eq!(dests.current(), [addr]);
    }

    /// The application's address stays when a host name in
    /// `EPICS_CA_ADDR_LIST` that was at it moves.
    #[epics_macros_rs::epics_test]
    async fn an_added_address_outlives_a_host_name_at_it() {
        let host = AddrEntry::host("ioc", NIC_A, 5064, |_| Ok(NIC_B));
        let mut dests = SearchDests {
            operator: vec![host],
            ..SearchDests::default()
        };
        dests.add(at(NIC_A));
        dests.look_up_hosts();
        dests.looked_up().await;
        assert_eq!(dests.current(), [at(NIC_B), at(NIC_A)]);
    }

    /// A name whose DNS server is silent keeps its address and holds no other
    /// name back.
    #[epics_macros_rs::epics_test]
    async fn a_silent_lookup_delays_no_other_host_name() {
        static DNS: HeldResolver = HeldResolver::new();
        let moved = Ipv4Addr::new(10, 0, 1, 255);
        let mut dests = SearchDests {
            operator: vec![
                AddrEntry::host("silent", NIC_A, 5064, |_| DNS.resolve()),
                AddrEntry::host("ioc", NIC_B, 5064, |_| Ok(Ipv4Addr::LOCALHOST)),
            ],
            ..SearchDests::default()
        };
        dests.look_up_hosts();
        dests.looked_up().await;
        assert_eq!(dests.current(), [at(NIC_A), at(Ipv4Addr::LOCALHOST)]);

        DNS.answer(moved);
        dests.looked_up().await;
        assert_eq!(dests.current(), [at(moved), at(Ipv4Addr::LOCALHOST)]);
    }

    /// A push backend scans once and streams only what changes after.
    #[cfg(all(feature = "client", tokio_backend))]
    #[test]
    fn a_removal_ends_an_address_only_the_scan_gave() {
        let mut dests = SearchDests::empty();
        dests.scanned(0, vec![at(NIC_A), at(NIC_B)]);
        dests.discovery(0, &removed(at(NIC_A)));
        assert_eq!(dests.current(), [at(NIC_B)]);
    }

    /// A list the application set is the whole list from then on.
    #[test]
    fn a_set_list_replaces_the_interfaces() {
        ifaces(Some(&[NIC_A]));
        let mut dests = auto(5064);
        dests.set(vec![at(NIC_B)]);
        assert_eq!(dests.current(), [at(NIC_B)]);
        assert!(dests.interfaces.is_none());
    }

    /// Nor does a discovery backend add to it, however late it reports.
    #[cfg(all(feature = "client", tokio_backend))]
    #[test]
    fn a_set_list_ends_discovery() {
        let mut dests = SearchDests::empty();
        dests.scanned(0, vec![at(NIC_A)]);
        dests.set(vec![at(NIC_B)]);
        dests.scanned(1, vec![at(NIC_A)]);
        dests.discovery(0, &added(at(NIC_A)));
        assert_eq!(dests.current(), [at(NIC_B)]);
    }
}
