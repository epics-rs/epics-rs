//! Where the UDP SEARCHes go.

use std::io;
use std::net::{Ipv4Addr, SocketAddr};
use std::time::{Duration, Instant};

use epics_base_rs::net::iface_v4;
use epics_base_rs::runtime::env_table::{EPICS_CA_ADDR_LIST, EPICS_CA_AUTO_ADDR_LIST};

use super::{AddrEntry, epics_rs_client_ignore};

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
    /// Every address above once, in that order.
    union: Vec<SocketAddr>,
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
            union: Vec::new(),
        };
        dests.union =
            crate::iocinf::remove_duplicate_addresses(dests.named().collect(), |addr| *addr);
        dests
    }

    /// Exactly `list`, whatever the environment and the interfaces say: libca
    /// `configureChannelAccessAddressList` (`iocinf.cpp:166`).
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
        if !self.operator.iter().any(|e| e.sock == addr) {
            self.operator.push(literal(addr));
            self.unite();
            tracing::info!(?addr, "ca-rs: addr_list += (programmatic)");
        }
    }

    #[cfg(feature = "client")]
    pub(crate) fn remove(&mut self, addr: SocketAddr) {
        self.operator.retain(|e| e.sock != addr);
        self.unite();
        tracing::info!(?addr, "ca-rs: addr_list -= (discovery removal)");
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

    /// Resolve the operator's host names again.
    pub(crate) fn refresh_dns(&mut self) {
        for entry in &mut self.operator {
            let old = entry.sock;
            match entry.refresh_dns() {
                Ok(new) if new != old => tracing::info!(
                    hostname = ?entry.hostname,
                    %old,
                    %new,
                    "ca-rs: EPICS_CA_ADDR_LIST entry re-resolved"
                ),
                Ok(_) => {}
                Err(e) => tracing::debug!(
                    hostname = ?entry.hostname,
                    error = %e,
                    "ca-rs: DNS refresh failed; keeping cached IP"
                ),
            }
        }
        self.unite();
    }

    fn named(&self) -> impl Iterator<Item = SocketAddr> {
        let interfaces = self.interfaces.iter().flat_map(|i| {
            let port = i.port;
            i.addrs.iter().map(move |ip| SocketAddr::from((*ip, port)))
        });
        interfaces.chain(self.operator.iter().map(|e| e.sock))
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

fn literal(addr: SocketAddr) -> AddrEntry {
    AddrEntry::new(addr, None, addr.port())
}

#[cfg(all(test, tokio_backend))]
impl SearchDests {
    pub(crate) fn of(list: &[SocketAddr]) -> Self {
        let mut dests = Self::default();
        dests.set(list.to_vec());
        dests
    }
}

#[cfg(test)]
mod tests {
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

    /// A list the application set is the whole list from then on.
    #[test]
    fn a_set_list_replaces_the_interfaces() {
        ifaces(Some(&[NIC_A]));
        let mut dests = auto(5064);
        dests.set(vec![at(NIC_B)]);
        assert_eq!(dests.current(), [at(NIC_B)]);
        assert!(dests.interfaces.is_none());
    }
}
