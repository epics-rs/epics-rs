//! IPv4 network interface enumeration with periodic refresh.
//!
//! The up interfaces of [`super::iface_v4::enumerate`] (`GetAdaptersAddresses`
//! on Windows) as an [`IfaceMap`] keyed by `ifindex`. Built once at startup and
//! refreshable on demand — multi-NIC environments where interfaces
//! come and go (USB Ethernet, hot-plug iface) need a fresh snapshot
//! per search burst, but the cost is small.
//!
//! Mirrors the data carried by pvxs `IfaceMap::Current` (src/iface.cpp).

use std::io;
use std::net::Ipv4Addr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use parking_lot::Mutex;

/// Snapshot of one IPv4 interface.
#[derive(Debug, Clone)]
pub struct IfaceInfo {
    /// Kernel interface index (`if_nametoindex`). 0 means "let the
    /// kernel pick" — useful as a sentinel when the platform did
    /// not surface an index.
    pub index: u32,
    /// Interface name (`eth0`, `en0`, `Wi-Fi`, ...).
    pub name: String,
    /// IPv4 address bound on this interface.
    pub ip: Ipv4Addr,
    /// IPv4 netmask.
    pub netmask: Ipv4Addr,
    /// `ifa_broadaddr` as the OS reported it, e.g. `10.0.0.255`: where C
    /// and pvxs send to reach this NIC's segment. `None` for point-to-point
    /// links. Not necessarily a local address — see [`Self::rx_broadcast`].
    pub broadcast: Option<Ipv4Addr>,
    /// `true` when the interface is not loopback — the eligibility test for
    /// SEARCH/beacon fanout, C `osiSockDiscoverBroadcastAddresses`
    /// (`osdNetIfConf.c:170-181`). The `IFF_UP` half holds for every entry:
    /// a down interface is not enumerated.
    pub up_non_loopback: bool,
}

impl IfaceInfo {
    /// The local address this NIC's subnet broadcasts arrive at, which a
    /// socket can bind to receive them.
    ///
    /// Not [`Self::broadcast`] on Linux: with `IFF_BROADCAST` set, glibc
    /// fills `ifa_broadaddr` with the peer of a `peer` address, or with the
    /// NIC's own address when no `brd` was given, and binding either fails.
    /// The kernel installs a local broadcast route for `prefix | ~mask` on
    /// every prefix shorter than /31 (`fib_add_ifaddr`), so that is the
    /// address there.
    pub fn rx_broadcast(&self) -> Option<Ipv4Addr> {
        if self.ip.is_loopback() {
            return None;
        }
        #[cfg(target_os = "linux")]
        {
            let mask = u32::from(self.netmask);
            (mask != 0 && mask.leading_ones() < 31)
                .then(|| Ipv4Addr::from(u32::from(self.ip) | !mask))
        }
        #[cfg(not(target_os = "linux"))]
        self.broadcast.filter(|b| !b.is_unspecified())
    }
}

/// Refreshable cache of IPv4 interfaces.
///
/// Cheap to clone (Arc-shared internal state). Spawned tasks share a
/// single map and refresh on demand via [`IfaceMap::refresh_if_stale`].
#[derive(Clone)]
pub struct IfaceMap {
    inner: Arc<Mutex<Inner>>,
}

struct Inner {
    ifaces: Vec<IfaceInfo>,
    last_refresh: Instant,
}

impl IfaceMap {
    /// Build a fresh map by enumerating interfaces now.
    ///
    /// Fails when the OS enumeration fails, so an empty map means exactly
    /// one thing — the host reported no IPv4 interfaces. It used to mean
    /// that *or* that `getifaddrs` had errored, and every caller that asks
    /// "is there an external NIC here?" read the two as the same answer.
    pub fn new() -> io::Result<Self> {
        let me = Self {
            inner: Arc::new(Mutex::new(Inner {
                ifaces: Vec::new(),
                // Overwritten by `refresh()` on the next line, so any valid
                // Instant works. Must NOT back-date with `Instant - Duration`:
                // that panics on Windows (where `Instant` is QPC-since-boot)
                // whenever the machine's uptime is shorter than the span.
                last_refresh: Instant::now(),
            })),
        };
        me.refresh()?;
        Ok(me)
    }

    /// Force-refresh the snapshot.
    ///
    /// The single writer of `Inner.ifaces`, and it writes only what a
    /// successful enumeration returned: on failure the previous snapshot
    /// stands rather than being replaced by an empty one, so a transient
    /// `getifaddrs` error cannot blank the fanout list under a running
    /// sender.
    pub fn refresh(&self) -> io::Result<()> {
        let new = enumerate()?;
        let mut g = self.inner.lock();
        g.ifaces = new;
        g.last_refresh = Instant::now();
        Ok(())
    }

    /// Refresh if the snapshot is older than `max_age`. Returns the
    /// snapshot age before any refresh.
    pub fn refresh_if_stale(&self, max_age: Duration) -> io::Result<Duration> {
        let age = self.inner.lock().last_refresh.elapsed();
        if age > max_age {
            self.refresh()?;
        }
        Ok(age)
    }

    /// Spawn a background tokio task that refreshes the snapshot
    /// every `period` until the returned [`tokio::task::JoinHandle`]
    /// is aborted. Mirrors pvxs `IfMapDaemon` (evhelper.cpp:715-758)
    /// which polls every 15 s.
    ///
    /// Returns the handle so callers that own the runtime can store
    /// it for shutdown; dropping it does NOT cancel the task — abort
    /// it explicitly. Idempotent: multiple background refreshers on
    /// the same map cost extra wakeups but are harmless.
    ///
    /// Without this, dynamic infrastructure (DHCP renewals changing
    /// the broadcast address; K8s pod network re-attach; VM live
    /// migration; cable hot-plug) leaves the snapshot stale, and
    /// any sender that derives a broadcast destination from the
    /// snapshot ends up sending to the wrong subnet.
    pub fn spawn_refresh(
        &self,
        reactor: &crate::runtime::task::Reactor,
        period: crate::runtime::task::Period,
    ) -> crate::runtime::task::TaskHandle<()> {
        let me = self.clone();
        reactor.spawn(async move {
            let mut tick = crate::runtime::task::interval(period);
            // First tick fires immediately — skip it so we don't
            // refresh twice in a row right after `IfaceMap::new()`
            // (which already populated the snapshot).
            tick.tick().await;
            loop {
                tick.tick().await;
                // Keep the previous snapshot when enumeration fails and let
                // the next tick retry — a periodic refresher must not be
                // able to turn a momentary OS error into "this host has no
                // interfaces" for everyone reading the map.
                if let Err(e) = me.refresh() {
                    tracing::debug!("iface map refresh failed, keeping previous snapshot: {e}");
                }
            }
        })
    }

    /// Snapshot of all IPv4 interfaces. Includes loopback unless
    /// callers filter via [`IfaceInfo::up_non_loopback`].
    pub fn all(&self) -> Vec<IfaceInfo> {
        self.inner.lock().ifaces.clone()
    }

    /// Snapshot of up, non-loopback IPv4 interfaces — the typical
    /// fanout target list for SEARCH/beacon traffic.
    pub fn up_non_loopback(&self) -> Vec<IfaceInfo> {
        self.inner
            .lock()
            .ifaces
            .iter()
            .filter(|i| i.up_non_loopback)
            .cloned()
            .collect()
    }

    /// Look up an interface by its kernel index. Returns `None` when
    /// the index isn't known to this snapshot — caller may want to
    /// `refresh()` and retry once.
    pub fn by_index(&self, index: u32) -> Option<IfaceInfo> {
        self.inner
            .lock()
            .ifaces
            .iter()
            .find(|i| i.index == index)
            .cloned()
    }

    /// Pick the interface index that should originate traffic
    /// destined for `dest`. The selection rules (in priority order):
    ///
    /// 1. **Subnet match** — `dest` falls within an interface's
    ///    `(ip, netmask)`. Returned when present.
    /// 2. **Broadcast match** — `dest` equals an interface's
    ///    subnet broadcast.
    /// 3. **Loopback** — `127.0.0.0/8` → loopback interface.
    /// 4. **Default route** — an interface with a `0.0.0.0` netmask
    ///    matches any destination; used only as a fallback so it never
    ///    shadows a specific subnet match.
    /// 5. Otherwise `None` — caller treats this as "no per-NIC
    ///    pinning, let the OS route". For limited broadcast and
    ///    multicast destinations the caller fanouts across all
    ///    interfaces explicitly.
    pub fn route_to(&self, dest: Ipv4Addr) -> Option<IfaceInfo> {
        let g = self.inner.lock();
        // (1) subnet match
        for i in &g.ifaces {
            if subnet_contains(i.ip, i.netmask, dest) {
                return Some(i.clone());
            }
        }
        // (2) explicit subnet broadcast
        for i in &g.ifaces {
            if Some(dest) == i.broadcast {
                return Some(i.clone());
            }
        }
        // (3) loopback
        if dest.is_loopback() {
            return g.ifaces.iter().find(|i| i.ip.is_loopback()).cloned();
        }
        // (4) default-route interface — a `0.0.0.0` netmask matches
        // every destination. `subnet_contains` rejects it in pass (1)
        // so it never shadows a specific subnet; here it is the
        // explicit fallback for an otherwise-unrouted dest.
        if let Some(i) = g
            .ifaces
            .iter()
            .find(|i| !i.ip.is_loopback() && u32::from(i.netmask) == 0)
        {
            return Some(i.clone());
        }
        None
    }
}

fn subnet_contains(ip: Ipv4Addr, mask: Ipv4Addr, candidate: Ipv4Addr) -> bool {
    let net = u32::from(ip) & u32::from(mask);
    let cnet = u32::from(candidate) & u32::from(mask);
    net == cnet && u32::from(mask) != 0
}

#[cfg(test)]
thread_local! {
    /// What this thread's enumerations return in place of the host's
    /// interfaces.
    pub(super) static TEST_IFACES: std::cell::RefCell<Option<Vec<IfaceInfo>>> =
        const { std::cell::RefCell::new(None) };
}

fn enumerate() -> io::Result<Vec<IfaceInfo>> {
    #[cfg(test)]
    if let Some(ifaces) = TEST_IFACES.with_borrow(Clone::clone) {
        return Ok(ifaces);
    }
    enumerate_v4()
}

/// The up IPv4 interfaces, from the one walker every target enumerates
/// through ([`super::iface_v4::enumerate`]), which drops a down NIC.
#[cfg(unix)]
fn enumerate_v4() -> io::Result<Vec<IfaceInfo>> {
    let up = super::iface_v4::enumerate()?;
    let indexes = iface_indexes()?;
    Ok(up
        .into_iter()
        .map(|i| IfaceInfo {
            index: index_in(&indexes, &i.name).unwrap_or(0),
            up_non_loopback: !i.is_loopback() && !i.ip.is_loopback(),
            broadcast: i.dest.filter(|_| i.is_broadcast()),
            netmask: i.netmask.unwrap_or(Ipv4Addr::UNSPECIFIED),
            ip: i.ip,
            name: i.name,
        })
        .collect())
}

/// The index of the interface an address `getifaddrs` names `name` is on,
/// `None` for one that is gone. An IPv4 alias label (`eth0:1`) names the
/// interface before its colon.
fn index_in(indexes: &[(String, u32)], name: &str) -> Option<u32> {
    let on = name.split_once(':').map_or(name, |(on, _)| on);
    indexes
        .iter()
        .find(|(n, _)| n == name || n == on)
        .map(|&(_, index)| index)
}

/// Windows: the up adapters of pvxs's `IfaceMap::_refresh` walk, which
/// carries the index the unix path asks `if_nametoindex` for.
#[cfg(not(unix))]
fn enumerate_v4() -> io::Result<Vec<IfaceInfo>> {
    let mut out = Vec::new();
    for a in super::win_adapters::up_adapter_addrs()? {
        let std::net::IpAddr::V4(ip) = a.ip else {
            continue;
        };
        out.push(IfaceInfo {
            index: a.index,
            netmask: a.netmask_v4(),
            broadcast: a.broadcast_v4(),
            up_non_loopback: !a.loopback && !ip.is_loopback(),
            name: a.name,
            ip,
        });
    }
    Ok(out)
}

/// One interface of pvxs `IfaceMap::all_external()`, with what a multicast
/// join on it takes: `index_of(name)` for v6 and `address_of(name)` for v4
/// (`config.cpp:97-117`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExternalIface {
    /// Interface name.
    pub name: String,
    /// Kernel interface index, 0 when the OS reported none.
    pub index: u32,
    /// The lowest IPv4 address, `address_of`'s first in pvxs's address
    /// order; `None` on a v6-only interface, whose v4 join takes
    /// `INADDR_ANY`.
    pub v4: Option<Ipv4Addr>,
    /// The lowest IPv6 address, which pvxs's `address_of` returns for a
    /// v6-only interface.
    pub v6: Option<std::net::Ipv6Addr>,
}

/// One address of an up interface, loopback included.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExternalAddr {
    /// Interface name.
    pub name: String,
    /// Kernel interface index.
    pub index: u32,
    pub ip: std::net::IpAddr,
}

/// pvxs `IfaceMap::all_external()` (`evhelper.cpp:898-905`): every up
/// interface with an IPv4 or IPv6 address, loopback included, in name
/// order (`osdSockExt.cpp:259-315`).
pub fn all_external() -> io::Result<Vec<ExternalIface>> {
    let mut by_name = std::collections::BTreeMap::<String, ExternalIface>::new();
    for ExternalAddr { name, index, ip } in external_addrs()? {
        let entry = by_name
            .entry(name.clone())
            .or_insert_with(|| ExternalIface {
                name,
                index,
                v4: None,
                v6: None,
            });
        match ip {
            std::net::IpAddr::V4(ip) => entry.v4 = Some(entry.v4.map_or(ip, |cur| cur.min(ip))),
            std::net::IpAddr::V6(ip) => entry.v6 = Some(entry.v6.map_or(ip, |cur| cur.min(ip))),
        }
    }
    Ok(by_name.into_values().collect())
}

/// A list of `getifaddrs`, freed when this drops.
#[cfg(unix)]
struct IfAddrs(*mut libc::ifaddrs);

#[cfg(unix)]
impl IfAddrs {
    fn get() -> io::Result<Self> {
        let mut head = std::ptr::null_mut();
        // SAFETY: `head` is a valid out-pointer for the call.
        if unsafe { libc::getifaddrs(&mut head) } != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self(head))
    }
}

#[cfg(unix)]
impl Drop for IfAddrs {
    fn drop(&mut self) {
        // SAFETY: a list `getifaddrs` returned, freed once; some systems
        // return none, which not every `freeifaddrs` takes.
        if !self.0.is_null() {
            unsafe { libc::freeifaddrs(self.0) };
        }
    }
}

/// The name and index of every interface, up or not, with an address or
/// without. The indexes of this module's addresses come from here and not from
/// `if_nametoindex`: that one makes a request of its own, which a sandbox that
/// lets the interfaces be listed may refuse.
pub fn iface_indexes() -> io::Result<Vec<(String, u32)>> {
    #[cfg(unix)]
    // SAFETY: if_nameindex / if_freenameindex pairing; the array ends in an
    // entry of index 0 and a null name, and is freed exactly once.
    unsafe {
        let head = libc::if_nameindex();
        if head.is_null() {
            return Err(io::Error::last_os_error());
        }
        let mut out = Vec::new();
        let mut cur = head;
        while (*cur).if_index != 0 && !(*cur).if_name.is_null() {
            let name = std::ffi::CStr::from_ptr((*cur).if_name);
            out.push((name.to_string_lossy().into_owned(), (*cur).if_index));
            cur = cur.add(1);
        }
        libc::if_freenameindex(head);
        Ok(out)
    }
    #[cfg(not(unix))]
    super::win_adapters::adapter_indexes()
}

/// The index of the interface `name`, up or not, by the name that an address of
/// it goes by too ([`ExternalAddr::name`]).
pub fn iface_index(name: &str) -> io::Result<Option<u32>> {
    Ok(index_in(&iface_indexes()?, name))
}

/// The changes of the host's interfaces, their flags and their addresses.
/// Asking for them takes microseconds, reading them all milliseconds.
#[cfg(target_os = "linux")]
#[derive(Debug)]
pub struct IfaceChanges(socket2::Socket);

#[cfg(target_os = "linux")]
impl IfaceChanges {
    /// Those from now on.
    pub fn watch() -> io::Result<Self> {
        let notices = socket2::Socket::new(
            libc::AF_NETLINK.into(),
            socket2::Type::RAW.nonblocking(),
            Some(libc::NETLINK_ROUTE.into()),
        )?;
        // One that found no room tells as much as one that did.
        notices.set_recv_buffer_size(0)?;
        let groups = libc::RTMGRP_LINK | libc::RTMGRP_IPV4_IFADDR | libc::RTMGRP_IPV6_IFADDR;
        // SAFETY: the storage is zeroed, aligned and large enough for any
        // socket address, and the length is that of the one written.
        let ((), to) = unsafe {
            socket2::SockAddr::try_init(|storage, len| {
                let to = &mut *storage.cast::<libc::sockaddr_nl>();
                to.nl_family = libc::AF_NETLINK as libc::sa_family_t;
                to.nl_groups = groups as u32;
                *len = size_of::<libc::sockaddr_nl>() as libc::socklen_t;
                Ok(())
            })
        }?;
        notices.bind(&to)?;
        Ok(Self(notices))
    }

    /// Whether there was one since the last call.
    pub fn any(&self) -> bool {
        let mut any = false;
        loop {
            match self.0.recv(&mut [std::mem::MaybeUninit::uninit()]) {
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return any,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) if e.raw_os_error() != Some(libc::ENOBUFS) => return true,
                Ok(_) | Err(_) => any = true,
            }
        }
    }
}

/// Every address of [`all_external`]'s interfaces, in the OS's order. Walks
/// `getifaddrs` itself on unix so that an interface with only an `fe80::`
/// address is kept.
pub fn external_addrs() -> io::Result<Vec<ExternalAddr>> {
    let mut out = Vec::new();
    #[cfg(unix)]
    // SAFETY: every pointer is dereferenced only while non-null and before
    // `list` drops.
    unsafe {
        use std::ffi::CStr;
        let list = IfAddrs::get()?;
        let indexes = iface_indexes()?;
        let mut cur = list.0;
        while !cur.is_null() {
            let ifa = &*cur;
            cur = ifa.ifa_next;
            if ifa.ifa_addr.is_null() || ifa.ifa_name.is_null() {
                continue;
            }
            let family = libc::c_int::from((*ifa.ifa_addr).sa_family);
            if family != libc::AF_INET && family != libc::AF_INET6 {
                continue;
            }
            if (ifa.ifa_flags as libc::c_int & libc::IFF_UP) == 0 {
                continue;
            }
            let Ok(name) = CStr::from_ptr(ifa.ifa_name).to_str() else {
                continue;
            };
            let Some(index) = index_in(&indexes, name) else {
                continue;
            };
            let ip = if family == libc::AF_INET {
                let sin = &*(ifa.ifa_addr as *const libc::sockaddr_in);
                Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr)).into()
            } else {
                let sin6 = &*(ifa.ifa_addr as *const libc::sockaddr_in6);
                std::net::Ipv6Addr::from(sin6.sin6_addr.s6_addr).into()
            };
            out.push(ExternalAddr {
                name: name.to_string(),
                index,
                ip,
            });
        }
    }
    #[cfg(not(unix))]
    out.extend(
        super::win_adapters::up_adapter_addrs()?
            .into_iter()
            .map(|a| ExternalAddr {
                name: a.name,
                index: a.index,
                ip: a.ip,
            }),
    );
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(target_os = "linux")]
    fn nic(ip: [u8; 4], prefix: u32, broadcast: Option<[u8; 4]>) -> IfaceInfo {
        IfaceInfo {
            index: 2,
            name: "d0".to_string(),
            ip: ip.into(),
            netmask: Ipv4Addr::from(u32::MAX.checked_shl(32 - prefix).unwrap_or(0)),
            broadcast: broadcast.map(Ipv4Addr::from),
            up_non_loopback: true,
        }
    }

    /// One case per `ifa_broadaddr` shape `getifaddrs` gives an
    /// `IFF_BROADCAST` NIC on Linux, as `ip addr add` configured it.
    #[cfg(target_os = "linux")]
    #[test]
    fn rx_broadcast_is_the_kernel_local_broadcast() {
        let cases = [
            // `brd +`
            (
                nic([10, 6, 0, 1], 24, Some([10, 6, 0, 255])),
                Some([10, 6, 0, 255]),
            ),
            // no `brd`: glibc reports the NIC's own address
            (
                nic([10, 7, 0, 1], 24, Some([10, 7, 0, 1])),
                Some([10, 7, 0, 255]),
            ),
            // `peer 10.8.0.2`: the peer, and no subnet broadcast at /32
            (nic([10, 8, 0, 1], 32, Some([10, 8, 0, 2])), None),
            // `peer 10.5.0.2/24`: the peer, and the kernel's /24 broadcast
            (
                nic([10, 5, 0, 1], 24, Some([10, 5, 0, 2])),
                Some([10, 5, 0, 255]),
            ),
            // /31 has no broadcast (RFC 3021)
            (nic([10, 4, 0, 0], 31, Some([10, 4, 0, 1])), None),
            (nic([10, 3, 0, 1], 0, Some([255, 255, 255, 255])), None),
            (nic([127, 0, 0, 1], 8, None), None),
        ];
        for (info, want) in cases {
            assert_eq!(info.rx_broadcast(), want.map(Ipv4Addr::from), "{info:?}");
        }
    }

    /// pvxs's set: loopback is in it, with its v4 address and an index, and
    /// the names are in order, each once.
    #[test]
    fn all_external_includes_loopback_in_name_order() {
        let all = all_external().expect("getifaddrs must succeed on the host");
        let lo = all
            .iter()
            .find(|i| i.v4 == Some(Ipv4Addr::LOCALHOST))
            .unwrap_or_else(|| panic!("loopback missing: {all:?}"));
        assert_ne!(lo.index, 0, "{lo:?}");
        assert!(all.windows(2).all(|w| w[0].name < w[1].name), "{all:?}");
    }

    /// An address's own name, an alias label's interface, and one that is gone.
    #[cfg(unix)]
    #[test]
    fn index_in_finds_the_interface_of_an_address() {
        let indexes = [("eth0", 2), ("eth0.1", 3)].map(|(n, i)| (n.to_string(), i));
        let found = ["eth0", "eth0.1", "eth0:1", "eth1", "eth", ""].map(|n| index_in(&indexes, n));
        assert_eq!(found, [Some(2), Some(3), Some(2), None, None, None]);
    }

    /// A process out of descriptors is told so, not that the host has no
    /// interfaces or that they have no index.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_read_without_descriptors_is_an_error() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let _held = own_process::NoFdLeft::hold();
        assert!(enumerate_v4().is_err() && external_addrs().is_err() && iface_indexes().is_err());
    }

    /// Makes `ioctl(SIOCGIFINDEX)`, the request of `if_nametoindex`, fail with
    /// EPERM on this thread.
    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    fn refuse_index_lookup() {
        const LD_W_ABS: u16 = 0x20;
        const JEQ_K: u16 = 0x15;
        const RET_K: u16 = 0x06;
        let op = |code, jt, jf, k| libc::sock_filter { code, jt, jf, k };
        let prog = [
            op(LD_W_ABS, 0, 0, 0), // seccomp_data.nr
            op(JEQ_K, 0, 3, libc::SYS_ioctl as u32),
            op(LD_W_ABS, 0, 0, 24), // .args[1], the request
            op(JEQ_K, 0, 1, libc::SIOCGIFINDEX as u32),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ERRNO | libc::EPERM as u32),
            op(RET_K, 0, 0, libc::SECCOMP_RET_ALLOW),
        ];
        let fprog = libc::sock_fprog {
            len: prog.len() as u16,
            filter: prog.as_ptr() as *mut _,
        };
        // SAFETY: `fprog` points at `prog`, live across both calls.
        unsafe {
            assert_eq!(libc::prctl(libc::PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0);
            let mode = libc::SECCOMP_MODE_FILTER;
            assert_eq!(libc::prctl(libc::PR_SET_SECCOMP, mode, &fprog), 0);
        }
    }

    #[cfg(all(target_os = "linux", target_arch = "x86_64"))]
    #[test]
    fn a_sandbox_that_refuses_the_index_lookup_hides_no_interface() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (v4, all) = (enumerate_v4().unwrap(), external_addrs().unwrap());
        assert!(all.iter().any(|a| a.ip == Ipv4Addr::LOCALHOST), "{all:?}");
        refuse_index_lookup();
        assert_eq!(unsafe { libc::if_nametoindex(c"lo".as_ptr()) }, 0);
        assert_eq!(external_addrs().unwrap(), all);
        let on = |v4: &[IfaceInfo]| v4.iter().map(|i| (i.ip, i.index)).collect::<Vec<_>>();
        assert_eq!(on(&enumerate_v4().unwrap()), on(&v4));
    }

    /// Each address is on an interface [`iface_indexes`] names the same way.
    #[test]
    fn every_address_is_on_a_listed_interface() {
        let addrs = external_addrs().expect("getifaddrs must succeed on the host");
        let indexes = iface_indexes().expect("if_nameindex must succeed on the host");
        assert!(
            addrs.iter().any(|a| a.ip == Ipv4Addr::LOCALHOST),
            "{addrs:?}"
        );
        for a in addrs {
            assert_eq!(iface_index(&a.name).unwrap(), Some(a.index), "{a:?}");
            // An IPv4 alias label (`eth0:1`) is an address's, not an interface's.
            let on = a.name.split(':').next().unwrap_or_default();
            assert!(
                indexes.contains(&(on.to_string(), a.index)),
                "{a:?} {indexes:?}"
            );
        }
    }

    #[test]
    fn enumerate_returns_loopback_at_minimum() {
        let map = IfaceMap::new().expect("getifaddrs must succeed on the host");
        let all = map.all();
        // Every machine has at least one loopback v4 (127.0.0.1).
        assert!(
            all.iter().any(|i| i.ip.is_loopback()),
            "loopback IPv4 interface should be present (got {all:?})"
        );
    }

    #[test]
    fn loopback_routing_lands_on_loopback() {
        let map = IfaceMap::new().expect("getifaddrs must succeed on the host");
        let r = map.route_to(Ipv4Addr::LOCALHOST);
        assert!(r.is_some(), "127.0.0.1 must route to a known interface");
        assert!(r.unwrap().ip.is_loopback());
    }

    #[test]
    fn refresh_updates_timestamp() {
        let map = IfaceMap::new().expect("getifaddrs must succeed on the host");
        std::thread::sleep(Duration::from_millis(20));
        let age = map
            .refresh_if_stale(Duration::from_millis(10))
            .expect("getifaddrs must succeed on the host");
        assert!(
            age >= Duration::from_millis(20),
            "refresh_if_stale should report the pre-refresh age (got {age:?})"
        );
    }

    /// M5 C-parity: loopback is never reported as a fanout target,
    /// and every interface flagged `up_non_loopback` is genuinely
    /// non-loopback (C `osiSockDiscoverBroadcastAddresses` skips
    /// `IFF_LOOPBACK`).
    #[test]
    fn up_non_loopback_excludes_loopback() {
        let map = IfaceMap::new().expect("getifaddrs must succeed on the host");
        for iface in map.all() {
            if iface.ip.is_loopback() {
                assert!(
                    !iface.up_non_loopback,
                    "loopback {iface:?} must not be a fanout target"
                );
            }
        }
        // Everything in up_non_loopback() must be non-loopback.
        for iface in map.up_non_loopback() {
            assert!(
                !iface.ip.is_loopback(),
                "up_non_loopback() must not surface loopback: {iface:?}"
            );
        }
    }

    #[test]
    fn subnet_contains_basic() {
        // 10.0.0.5/24 contains 10.0.0.99 but not 10.0.1.1
        let ip = Ipv4Addr::new(10, 0, 0, 5);
        let mask = Ipv4Addr::new(255, 255, 255, 0);
        assert!(subnet_contains(ip, mask, Ipv4Addr::new(10, 0, 0, 99)));
        assert!(!subnet_contains(ip, mask, Ipv4Addr::new(10, 0, 1, 1)));
    }

    #[test]
    fn subnet_contains_zero_mask_rejects() {
        // 0.0.0.0 mask matches everything, which is meaningless for
        // routing — we explicitly reject it.
        assert!(!subnet_contains(
            Ipv4Addr::UNSPECIFIED,
            Ipv4Addr::UNSPECIFIED,
            Ipv4Addr::new(8, 8, 8, 8)
        ));
    }

    /// `spawn_refresh` actually fires the periodic refresh — verify
    /// the snapshot's `last_refresh` advances. Mirrors pvxs `IfMapDaemon`
    /// 15 s behaviour at a short test cadence (50 ms).
    #[epics_macros_rs::epics_test]
    async fn spawn_refresh_advances_last_refresh() {
        let map = IfaceMap::new().expect("getifaddrs must succeed on the host");
        let initial = map.inner.lock().last_refresh;
        let reactor =
            crate::runtime::task::Reactor::current().expect("the test driver enters an executor");
        let handle = map.spawn_refresh(
            &reactor,
            crate::runtime::task::Period::new(Duration::from_millis(50)).unwrap(),
        );
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while map.inner.lock().last_refresh <= initial {
            assert!(
                Instant::now() < deadline,
                "background refresh must update last_refresh"
            );
            crate::runtime::task::sleep(Duration::from_millis(10)).await;
        }
        handle.abort();
    }
}
