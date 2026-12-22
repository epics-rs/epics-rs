//! pvxs `IfaceMap` (`evhelper.cpp:818-905`): the one table an endpoint's
//! `@iface`, a name or an address, resolves through, for every group join and
//! every multicast send.
//!
//! pvxs never refuses an interface: a name it does not know joins and sends as
//! the wildcard (`INADDR_ANY`, index 0), so the datagram leaves by another one.
//! Here an address or index asked for by name is that interface's or an error.

use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};
use std::time::Duration;

/// One up interface, as pvxs `IfaceMap::Iface` holds it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Iface {
    pub name: String,
    /// 0 where the OS reports none.
    pub index: u32,
    /// In `pvxs_v4_order`, pvxs's `addrs` order, so the first is
    /// `address_of`'s.
    pub v4: Vec<Ipv4Addr>,
    /// The v4 broadcast addresses; pvxs's `byAddr` names the interface by
    /// these too (`evhelper.cpp:823-829`).
    pub bcast: Vec<Ipv4Addr>,
    /// Lowest first, which is `address_of`'s on a v6-only interface.
    pub v6: Vec<Ipv6Addr>,
}

/// The key pvxs's `std::map<SockAddr>` orders v4 addresses by: `s_addr`
/// compared as a native integer (`evutil_sockaddr_cmp`), so on a
/// little-endian host the last octet ranks first.
pub(crate) fn pvxs_v4_order(ip: &Ipv4Addr) -> u32 {
    u32::from_ne_bytes(ip.octets())
}

/// A snapshot of this host's up interfaces.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct IfaceMap {
    /// In name order, pvxs `all_external`'s.
    ifaces: Vec<Iface>,
}

impl IfaceMap {
    /// How old a map may be that a loop goes on with, the period of pvxs's
    /// `IfMapDaemon` (`evhelper.cpp:766`).
    pub(crate) const RECHECK: Duration = Duration::from_secs(15);

    /// This host's interfaces now. The read takes a file descriptor, so a
    /// process that has none left gets an error, not a host whose interfaces
    /// are all down: a caller that reads again and again keeps its last map with
    /// [`Self::renew`].
    pub fn read() -> io::Result<Self> {
        enumerate().map(Self::from_ifaces)
    }

    /// [`Self::read`] when some endpoint of `eps` names an interface, else the
    /// empty map, which none of them consults.
    pub fn read_for<'a>(mut eps: impl Iterator<Item = &'a super::Endpoint>) -> io::Result<Self> {
        if eps.any(|ep| ep.iface.is_some()) {
            Self::read()
        } else {
            Ok(Self::default())
        }
    }

    /// Go on with `read`, or with this map where it failed: that says nothing
    /// about the interfaces, and what is sent on one by name would stop.
    pub fn renew(&mut self, read: io::Result<Self>) {
        match read {
            Ok(map) => *self = map,
            Err(e) => {
                tracing::debug!(error = %e, "interface enumeration failed; the last one stays");
            }
        }
    }

    /// [`Self::read`] for a caller that reads once: a failure is an empty map,
    /// so every interface reads as unknown.
    pub fn current() -> Self {
        Self::read().unwrap_or_else(Self::unread)
    }

    /// [`Self::read_for`] for a caller that reads once, as [`Self::current`].
    pub fn for_endpoints<'a>(eps: impl Iterator<Item = &'a super::Endpoint>) -> Self {
        Self::read_for(eps).unwrap_or_else(Self::unread)
    }

    fn unread(e: io::Error) -> Self {
        tracing::debug!(error = %e, "interface enumeration failed");
        Self::default()
    }

    pub fn from_ifaces(mut ifaces: Vec<Iface>) -> Self {
        ifaces.sort_by(|a, b| a.name.cmp(&b.name));
        for i in &mut ifaces {
            i.v4.sort_by_key(pvxs_v4_order);
            i.v6.sort();
        }
        Self { ifaces }
    }

    /// A map of v4 interfaces `n0`, `n1`, … holding `(address, index)`.
    #[cfg(test)]
    pub(crate) fn of_v4(nics: &[(Ipv4Addr, u32)]) -> Self {
        Self::from_ifaces(
            nics.iter()
                .enumerate()
                .map(|(n, &(ip, index))| Iface {
                    name: format!("n{n}"),
                    index,
                    v4: vec![ip],
                    bcast: Vec::new(),
                    v6: Vec::new(),
                })
                .collect(),
        )
    }

    /// The interface an `@iface` stands for: the one of that name, else the
    /// one holding the address it spells.
    fn find(&self, iface: &str) -> Option<&Iface> {
        self.ifaces
            .iter()
            .find(|i| i.name == iface)
            .or_else(|| self.holder_of(iface.parse().ok()?))
    }

    /// `name_of(SockAddr)`: the interface owning `addr` as an address or a
    /// broadcast, the lowest index of several.
    fn holder_of(&self, addr: IpAddr) -> Option<&Iface> {
        self.ifaces
            .iter()
            .filter(|i| match addr {
                IpAddr::V4(v4) => i.v4.contains(&v4) || i.bcast.contains(&v4),
                IpAddr::V6(v6) => i.v6.contains(&v6),
            })
            .min_by_key(|i| i.index)
    }

    /// The name of the interface owning `addr` as an address or a broadcast.
    pub fn name_of(&self, addr: IpAddr) -> Option<&str> {
        self.holder_of(addr).map(|i| i.name.as_str())
    }

    /// [`Self::name_of`] a v4 address.
    pub fn name_of_v4(&self, addr: Ipv4Addr) -> Option<&str> {
        self.name_of(addr.into())
    }

    /// `address_of(name)`: the lowest v4 address, else the lowest v6.
    pub fn address_of(&self, name: &str) -> Option<IpAddr> {
        let i = self.find(name)?;
        let v4 = i.v4.first().map(|&v4| v4.into());
        v4.or(i.v6.first().map(|&v6| v6.into()))
    }

    /// [`Self::address_of`] to bind, with a port of 0: a link-local v6 one
    /// with its interface as the scope, as pvxs's `SockAddr` has it.
    pub(crate) fn bind_address_of(&self, name: &str) -> Option<SocketAddr> {
        let addr = SocketAddr::new(self.address_of(name)?, 0);
        self.scope_link_local(addr, name).ok()
    }

    /// `addr` with the interface `name` as its scope if it is a link-local v6
    /// address, which neither binds nor sends without one.
    pub(crate) fn scope_link_local(
        &self,
        mut addr: SocketAddr,
        name: &str,
    ) -> io::Result<SocketAddr> {
        if let SocketAddr::V6(v6) = &mut addr
            && v6.ip().is_unicast_link_local()
        {
            v6.set_scope_id(self.index_of(name)?);
        }
        Ok(addr)
    }

    /// What pvxs puts in `IP_MULTICAST_IF` and `imr_interface` for `name`
    /// (`config.cpp:101-106`, `evhelper.cpp:584-592`): its v4 address, never
    /// `INADDR_ANY`.
    pub fn address_of_v4(&self, name: &str) -> io::Result<Ipv4Addr> {
        let i = self.find(name).ok_or_else(|| not_up(name))?;
        let mut held = i.v4.iter().filter(|ip| !ip.is_unspecified());
        held.next().copied().ok_or_else(|| not_up(name))
    }

    /// `all_external()`'s names, in name order.
    pub fn names(&self) -> Vec<String> {
        self.ifaces.iter().map(|i| i.name.clone()).collect()
    }

    /// `index_of(name)`, never the 0 that stands for any interface.
    pub fn index_of(&self, name: &str) -> io::Result<u32> {
        let index = self.find(name).map_or(0, |i| i.index);
        (index != 0).then_some(index).ok_or_else(|| not_up(name))
    }

    /// `all_external()` resolved for a join: each interface's v4 join
    /// address, `INADDR_ANY` where it has none, and index.
    pub fn external(&self) -> Vec<(Ipv4Addr, u32)> {
        let v4 = |i: &Iface| i.v4.first().copied().unwrap_or(Ipv4Addr::UNSPECIFIED);
        self.ifaces.iter().map(|i| (v4(i), i.index)).collect()
    }

    /// The `SockEndpoint` ctor's `@iface` (`config.cpp:64-85`), as it was
    /// given: pvxs replaces an address by the name of its interface, which is
    /// another one once the address moves or the interface is renamed. One that
    /// no interface has is warned about; the wildcard address names none.
    pub fn normalize(&self, dest: SocketAddr, iface: Option<String>) -> Option<String> {
        let iface = iface?;
        let addr = iface.parse::<IpAddr>().ok();
        if addr.is_some_and(|ip| ip.is_unspecified()) {
            return None;
        }
        if self.find(&iface).is_some() {
            return Some(iface);
        }
        let warn = |message: std::fmt::Arguments<'_>| {
            use crate::pvxs_log::{CONFIG, Level, log};
            log(CONFIG, Level::Warn, message);
        };
        if addr.is_some() && dest.ip().is_multicast() {
            let group = super::env::sock_addr_text(dest);
            warn(format_args!(
                "{group}@{iface}: no interface holds {iface}; where the group is listened for, it \
                 is joined on the interface the system picks"
            ));
        } else {
            warn(format_args!(
                "Invalid interface address or name: \"{iface}\""
            ));
        }
        Some(iface)
    }
}

fn not_up(name: &str) -> io::Error {
    io::Error::new(
        io::ErrorKind::AddrNotAvailable,
        format!("{name} is not up or has no address of this family"),
    )
}

/// The index of the interface `name`, up or not.
#[cfg(not(epics_embedded_target))]
pub(crate) fn index_of_name(name: &str) -> Option<u32> {
    epics_base_rs::net::iface_index(name).ok()?
}

/// The interface a v6 scope id stands for, up or not.
#[cfg(not(epics_embedded_target))]
pub(crate) fn name_of_index(index: u32) -> Option<String> {
    let ifaces = epics_base_rs::net::iface_indexes().ok()?;
    ifaces
        .into_iter()
        .find_map(|(n, i)| (i == index).then_some(n))
}

#[cfg(not(epics_embedded_target))]
fn enumerate() -> io::Result<Vec<Iface>> {
    let mut out = Vec::new();
    for a in epics_base_rs::net::external_addrs()? {
        let i = named(&mut out, &a.name, a.index);
        if let IpAddr::V6(v6) = a.ip {
            i.v6.push(v6);
        }
    }
    add_v4(&mut out)?;
    Ok(out)
}

/// No v6 and no index enumeration on the embedded targets.
#[cfg(epics_embedded_target)]
pub(crate) fn index_of_name(_name: &str) -> Option<u32> {
    None
}

#[cfg(epics_embedded_target)]
pub(crate) fn name_of_index(_index: u32) -> Option<String> {
    None
}

#[cfg(epics_embedded_target)]
fn enumerate() -> io::Result<Vec<Iface>> {
    let mut out = Vec::new();
    add_v4(&mut out)?;
    Ok(out)
}

fn add_v4(out: &mut Vec<Iface>) -> io::Result<()> {
    for v4 in epics_base_rs::net::iface_v4::enumerate()? {
        let i = named(out, &v4.name, 0);
        i.v4.push(v4.ip);
        if let Some(b) = v4.dest.filter(|_| v4.is_broadcast()) {
            i.bcast.push(b);
        }
    }
    Ok(())
}

fn named<'a>(out: &'a mut Vec<Iface>, name: &str, index: u32) -> &'a mut Iface {
    let pos = out.iter().position(|i| i.name == name).unwrap_or_else(|| {
        out.push(Iface {
            name: name.to_string(),
            index,
            v4: Vec::new(),
            bcast: Vec::new(),
            v6: Vec::new(),
        });
        out.len() - 1
    });
    &mut out[pos]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map() -> IfaceMap {
        IfaceMap::from_ifaces(vec![
            Iface {
                name: "d5".into(),
                index: 5,
                v4: vec![
                    Ipv4Addr::new(10, 10, 0, 9),
                    Ipv4Addr::new(10, 10, 1, 1),
                    Ipv4Addr::new(10, 10, 0, 1),
                ],
                bcast: vec![Ipv4Addr::new(10, 10, 0, 255)],
                v6: vec!["fe80::1".parse().unwrap()],
            },
            Iface {
                name: "v6only".into(),
                index: 7,
                v4: Vec::new(),
                bcast: Vec::new(),
                v6: ["fe80::1", "fd00::7", "fe80::7"]
                    .map(|a| a.parse().unwrap())
                    .into(),
            },
        ])
    }

    /// One case per `address_of` boundary: v4 present (lowest wins),
    /// v6-only, unknown.
    #[test]
    fn address_of_takes_the_lowest_v4_else_v6() {
        let m = map();
        // 10.10.1.1 is below 10.10.0.9 by native `s_addr` on little-endian.
        let lowest = Ipv4Addr::new(10, 10, 0, 1);
        assert_eq!(m.address_of("d5"), Some(lowest.into()));
        assert_eq!(m.address_of_v4("d5").unwrap(), lowest);
        assert_eq!(
            m.find("d5").unwrap().v4[1],
            if cfg!(target_endian = "little") {
                Ipv4Addr::new(10, 10, 1, 1)
            } else {
                Ipv4Addr::new(10, 10, 0, 9)
            }
        );
        assert_eq!(m.address_of("v6only"), Some("fd00::7".parse().unwrap()));
        assert_eq!(m.address_of("nosuch"), None);
        assert_eq!(m.index_of("v6only").unwrap(), 7);
    }

    /// What stands for any interface is never the answer for a named one:
    /// one that is not in the table, has no address of the family or no index.
    #[test]
    fn a_named_interface_is_never_any_interface() {
        let mut m = map();
        m.ifaces.push(Iface {
            name: "noindex".into(),
            index: 0,
            v4: vec![Ipv4Addr::UNSPECIFIED],
            bcast: Vec::new(),
            v6: Vec::new(),
        });
        let link_local: SocketAddr = "[fe80::9%3]:5076".parse().unwrap();
        for name in ["nosuch", "192.0.2.7", "fe80::2", "noindex"] {
            let not_up = format!("{name} is not up or has no address of this family");
            for e in [
                m.index_of(name).unwrap_err(),
                m.address_of_v4(name).unwrap_err(),
                m.scope_link_local(link_local, name).unwrap_err(),
            ] {
                assert_eq!(e.kind(), io::ErrorKind::AddrNotAvailable);
                assert_eq!(e.to_string(), not_up);
            }
        }
        assert!(m.address_of_v4("v6only").is_err());
        let scoped = m.scope_link_local(link_local, "v6only").unwrap();
        assert_eq!(scoped, "[fe80::9%7]:5076".parse().unwrap());
        let routed = "[fd00::9]:5076".parse().unwrap();
        assert_eq!(m.scope_link_local(routed, "nosuch").unwrap(), routed);
    }

    /// One case per way an address names its interface: v4, broadcast, any
    /// of several v6, the lowest index of two holders; then what no interface
    /// has. All stay as given, but the wildcard address, which is no interface.
    #[test]
    fn normalize_keeps_an_interface_as_given_beside_any_destination() {
        let m = map();
        for dest in [
            "239.1.1.1:5076",
            "10.10.0.1:5076",
            "[ff02::42:1]:5076",
            "[fe80::9]:5076",
        ] {
            let n = |s: &str| m.normalize(dest.parse().unwrap(), Some(s.to_string()));
            for (iface, name) in [
                ("10.10.0.9", Some("d5")),
                ("10.10.0.255", Some("d5")),
                ("fd00::7", Some("v6only")),
                ("fe80::7", Some("v6only")),
                ("fe80::1", Some("d5")),
                ("v6only", None),
                ("192.0.2.7", None),
                ("fe80::2", None),
                ("nosuch", None),
            ] {
                assert_eq!(n(iface).as_deref(), Some(iface), "{dest}@{iface}");
                let held = iface.parse().ok().and_then(|ip| m.name_of(ip));
                assert_eq!(held, name, "{iface}");
            }
            assert_eq!((n("0.0.0.0"), n("::")), (None, None), "{dest}");
            assert_eq!(m.normalize(dest.parse().unwrap(), None), None);
        }
    }

    /// An endpoint names its interface by an address as well as by name.
    #[test]
    fn an_address_resolves_as_its_interfaces_name_does() {
        let m = map();
        for (addr, name) in [("10.10.0.9", "d5"), ("fe80::7", "v6only")] {
            assert_eq!(m.index_of(addr).unwrap(), m.index_of(name).unwrap());
            assert_eq!(m.address_of(addr), m.address_of(name));
            assert_eq!(m.address_of_v4(addr).ok(), m.address_of_v4(name).ok());
            assert_eq!(m.bind_address_of(addr), m.bind_address_of(name));
        }
        assert_eq!(m.address_of("192.0.2.7"), None);
    }

    /// With no descriptor left the read is an error, a list that names no
    /// interface is read all the same, and the next read has the host again.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_failed_read_is_not_a_host_without_interfaces() {
        if own_process::rerun_with_env(&[("EPICS_PVA_ADDR_LIST", None::<&str>)]) {
            return;
        }
        let group: crate::config::Endpoint = SocketAddr::from(([224, 0, 0, 1], 9)).into();
        let mut named = group.clone();
        named.iface = Some("lo".into());
        let host = IfaceMap::read().expect("descriptors to spare");
        assert!(host.index_of("lo").is_ok());
        {
            let _held = own_process::NoFdLeft::hold();
            for read in [IfaceMap::read(), IfaceMap::read_for([&named].into_iter())] {
                let e = read.expect_err("no descriptor left");
                assert_eq!(e.raw_os_error(), Some(libc::EMFILE));
            }
            let unnamed = IfaceMap::read_for([&group].into_iter());
            assert_eq!(unnamed.expect("nothing to read"), IfaceMap::default());
        }
        assert_eq!(IfaceMap::read_for([&named].into_iter()).unwrap(), host);
    }

    /// A failed read keeps the interfaces of the last one, a good one replaces
    /// them, also with none.
    #[test]
    fn a_map_is_renewed_by_a_good_read_alone() {
        let failed = || Err(io::ErrorKind::Other.into());
        let mut held = IfaceMap::default();
        held.renew(failed());
        assert_eq!(held, IfaceMap::default());
        held.renew(Ok(map()));
        held.renew(failed());
        assert_eq!(held, map());
        held.renew(Ok(IfaceMap::default()));
        assert_eq!(held, IfaceMap::default());
    }

    /// The host table holds loopback with its address and an index.
    #[cfg(target_os = "linux")]
    #[test]
    fn current_holds_loopback() {
        let m = IfaceMap::current();
        assert_eq!(m.name_of_v4(Ipv4Addr::LOCALHOST), Some("lo"));
        assert_eq!(m.address_of_v4("lo").unwrap(), Ipv4Addr::LOCALHOST);
        assert!(m.index_of("lo").is_ok());
    }
}
