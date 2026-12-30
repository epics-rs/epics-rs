//! Server beacons, pvxs `Server::Pvt::doBeacons` (`server.cpp:751-820`): the
//! destination list, the per-beacon state and the frame. The tokio responder's
//! beacon task and the native drivers' `PVAS-beacon` thread drive the same
//! [`BeaconCycle`], so the two backends put the same stream on the wire.

use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::time::Duration;

use epics_base_rs::net::{McastSocket, mcast_prep_v4_on, mcast_prep_v6};
use tracing::{debug, warn};

use super::search_engine::{Transport, Transports};
use crate::config::Endpoint;
use crate::proto::{ByteOrder, Command, PvaHeader, WriteExt, encode_string_into, ip_to_bytes};

/// Every beacon destination: the explicit list, plus under `auto_beacon` the
/// broadcasts of [`ServerInterfaces::bcast_ifaces`] (pvxs `Config::expand`,
/// `config.cpp:488-516`), deduplicated last (`removeDups`, `config.cpp:523`)
/// so the synthesized entries are too. pvxs synthesizes no v6 destination.
/// Without `auto_beacon` an empty list beacons nowhere, as pvxs's does. The
/// one owner of the list the servers beacon to and `pvxsr` prints.
///
/// The expanded broadcasts carry port 0 through the dedup and take
/// `udp_port` after it (`expandAddrList` `setPort(0u)`, `config.cpp:304`,
/// resolved at `server.cpp:491`), so an explicit `x.255:5076` and the
/// auto `x.255` both stay, and pvxs sends that broadcast twice.
///
/// [`ServerInterfaces::bcast_ifaces`]: super::search_engine::ServerInterfaces::bcast_ifaces
pub(crate) fn beacon_destinations(
    explicit: Vec<Endpoint>,
    auto_beacon: bool,
    bcast_ifaces: &[Ipv4Addr],
    udp_port: u16,
) -> Vec<Endpoint> {
    let mut dests = explicit;
    if auto_beacon {
        dests.extend(
            crate::config::env::expand_addr_list(bcast_ifaces, 0)
                .into_iter()
                .map(Endpoint::from),
        );
    }
    let mut dests = crate::config::env::dedup_endpoints(dests);
    for ep in &mut dests {
        if ep.addr.port() == 0 {
            ep.addr.set_port(udp_port);
        }
    }
    dests
}

/// A beacon destination and whether its last beacon failed, as an entry of
/// pvxs's `beaconDest` holds both (`serverconn.h:250`): one group on two
/// interfaces is two destinations, each with its own outage.
pub(crate) struct BeaconDest {
    pub(crate) ep: Endpoint,
    failing: bool,
}

impl From<Endpoint> for BeaconDest {
    fn from(ep: Endpoint) -> Self {
        Self { ep, failing: false }
    }
}

impl BeaconDest {
    /// Record a send; a failure warns once per outage.
    pub(crate) fn sent(&mut self, result: std::io::Result<()>) {
        let Err(e) = result else {
            self.failing = false;
            return;
        };
        let to = match &self.ep.iface {
            Some(iface) => format!("{}@{iface}", self.ep.addr),
            None => self.ep.addr.to_string(),
        };
        if std::mem::replace(&mut self.failing, true) {
            debug!("beacon TX to {to} failed: {e}");
        } else {
            warn!("beacon TX to {to} failed: {e}");
        }
    }
}

/// One server's beacon stream between two sends.
pub(crate) struct BeaconCycle {
    seq: u8,
    emitted: u32,
    period: Duration,
    period_long: Duration,
    burst: u8,
}

impl BeaconCycle {
    pub(crate) fn new(period: Duration, period_long: Duration, burst: u8) -> Self {
        Self {
            seq: 0,
            emitted: 0,
            period,
            period_long,
            burst,
        }
    }

    /// The beacon to send now; advances the sequence. Its change count is
    /// `beacon_change` truncated, as pvxs writes `uint16_t(beaconChange)`, the
    /// count of every source and PV add/remove since construction
    /// (`server.cpp:761`).
    pub(crate) fn frame(
        &mut self,
        beacon_change: u64,
        guid: [u8; 12],
        transport: Transport,
    ) -> Vec<u8> {
        let beacon = build_beacon(
            guid,
            transport.port,
            self.seq,
            beacon_change as u16,
            transport.protocol,
        );
        self.seq = self.seq.wrapping_add(1);
        self.emitted = self.emitted.saturating_add(1);
        beacon
    }

    /// The wait before the next beacon: `beacon_period` for the first
    /// `beacon_burst_count` waits, then `beacon_period_long`. pvxs reads
    /// `beaconCnt` before its increment (`server.cpp:813-817`), so its 10
    /// short waits put 11 beacons out at the short period.
    pub(crate) fn period(&self) -> Duration {
        if self.emitted <= self.burst as u32 {
            self.period
        } else {
            self.period_long
        }
    }
}

/// Big-endian, as pvxs `doBeacons` builds it (`VectorOutBuf(true)`,
/// `server.cpp:755`).
pub(crate) fn build_beacon(
    guid: [u8; 12],
    tcp_port: u16,
    sequence: u8,
    change_count: u16,
    protocol: &str,
) -> Vec<u8> {
    let order = ByteOrder::Big;
    let mut payload = Vec::new();
    payload.extend_from_slice(&guid);
    // pvxs server.cpp::doBeacons: flags(u8) + seq(u8) + change(u16) = 4 bytes
    payload.put_u8(0); // flags / QoS (undefined, 0)
    payload.put_u8(sequence);
    payload.put_u16(change_count, order);
    let addr = ip_to_bytes(IpAddr::V4(Ipv4Addr::UNSPECIFIED));
    payload.extend_from_slice(&addr);
    payload.put_u16(tcp_port, order);
    encode_string_into(protocol, order, &mut payload);
    payload.put_u8(0xFF); // null serverStatus marker (matches pvxs)
    let header = PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32);
    let mut out = Vec::new();
    header.write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

/// The sockets that beacon to `dests`, bound beside each other: the IPv6 one
/// for an IPv6 destination, and `None` where the host has no IPv6 (the beacons
/// stay IPv4-only).
pub(crate) fn beacon_sockets(
    dests: &[Endpoint],
) -> std::io::Result<(std::net::UdpSocket, Option<std::net::UdpSocket>)> {
    let v4 = beacon_socket_v4()?;
    let v6 = if dests.iter().any(|e| e.addr.is_ipv6()) {
        beacon_socket_v6(v4.local_addr()?.port())
    } else {
        None
    };
    Ok((v4, v6))
}

/// pvxs `beaconSender4`: broadcast on.
fn beacon_socket_v4() -> std::io::Result<std::net::UdpSocket> {
    let sock = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
    sock.set_broadcast(true)?;
    Ok(sock)
}

/// Where to send `ep`'s beacon, once `sock` is ready to send it there: a group
/// takes the endpoint's TTL and leaves by its interface, as pvxs
/// `evsocket::mcast_prep_sendto` has it (`evhelper.cpp:573-609`), and a
/// link-local address takes that interface as its scope.
///
/// An interface that is not up, or that the system refuses, is an error and the
/// caller sends nothing. pvxs asks for none when it is not up, and sends after a
/// refusal by the interface `sock` was given for the destination before.
pub(crate) fn egress(
    sock: &impl McastSocket,
    ep: &Endpoint,
    ifmap: &crate::config::IfaceMap,
) -> std::io::Result<SocketAddr> {
    match ep.addr {
        SocketAddr::V4(v4) if v4.ip().is_multicast() => {
            let index = ep.iface.as_deref().map_or(Ok(0), |n| ifmap.index_of(n))?;
            mcast_prep_v4_on(sock, ep.mcast_ttl(), ep.mcast_iface_v4(ifmap)?, index)?
        }
        SocketAddr::V6(v6) if v6.ip().is_multicast() => {
            mcast_prep_v6(sock, ep.mcast_ttl(), ep.mcast_iface_v6(ifmap)?)?
        }
        _ => {}
    }
    ep.scoped_addr(ifmap)
}

/// pvxs `beaconSender6`: a v6-only socket for the v6 groups.
#[cfg(not(epics_embedded_target))]
fn beacon_socket_v6(v4_port: u16) -> Option<std::net::UdpSocket> {
    use socket2::{Domain, Protocol, Socket, Type};

    let sock = match Socket::new(Domain::IPV6, Type::DGRAM, Some(Protocol::UDP)) {
        Ok(s) => s,
        Err(e) => {
            debug!("v6 beacon socket: socket() failed: {e}; v6 beacon disabled");
            return None;
        }
    };
    if let Err(e) = sock.set_only_v6(true) {
        debug!("v6 beacon socket: set_only_v6 failed: {e}");
    }
    let bound = epics_base_rs::net::bind_v6_beside(v4_port, |port| {
        sock.bind(&SocketAddr::from((std::net::Ipv6Addr::UNSPECIFIED, port)).into())
    });
    if let Err(e) = bound {
        debug!("v6 beacon socket: bind failed: {e}; v6 beacon disabled");
        return None;
    }
    Some(sock.into())
}

#[cfg(epics_embedded_target)]
fn beacon_socket_v6(_v4_port: u16) -> Option<std::net::UdpSocket> {
    None
}

/// The error a v6 destination gets with no v6 send socket.
pub(crate) fn no_v6_socket() -> std::io::Error {
    std::io::Error::new(
        std::io::ErrorKind::AddrNotAvailable,
        "v6 beacon destination configured without a v6 send socket",
    )
}

/// A native server's beacon stream, set up as pvxs's `Server` constructor
/// sets up its senders and destination list (`server.cpp:480-496`), so a
/// failure is the bind's, not the beacon thread's.
pub struct BeaconSender {
    source: super::source::DynSource,
    dests: Vec<BeaconDest>,
    v4: std::net::UdpSocket,
    v6: Option<std::net::UdpSocket>,
    cycle: BeaconCycle,
    guid: [u8; 12],
    transport: Transport,
}

impl BeaconSender {
    /// Beacons for `config`'s bound server, the auto destinations on the
    /// search port `udp_port`.
    pub fn bind(
        source: super::source::DynSource,
        config: &super::config::PvaServerConfig,
        udp_port: u16,
    ) -> std::io::Result<Self> {
        let interfaces = super::search_engine::ServerInterfaces::resolve(
            &config.interfaces,
            &config.beacon_destinations,
            config.auto_beacon,
        )?;
        let dests = beacon_destinations(
            config.beacon_destinations.clone(),
            config.auto_beacon,
            &interfaces.bcast_ifaces(),
            udp_port,
        );
        let (v4, v6) = beacon_sockets(&dests)?;
        Ok(Self {
            source,
            v4,
            v6,
            dests: dests.into_iter().map(BeaconDest::from).collect(),
            cycle: BeaconCycle::new(
                config.beacon_period,
                config.beacon_period_long,
                config.beacon_burst_count,
            ),
            guid: config.guid,
            transport: Transports::Tcp(config.tcp_port).announced(),
        })
    }

    /// The stream on the calling thread, first beacon at once as pvxs arms
    /// its timer `immediate` (`server.cpp:590-592`), until `sleep(period)`
    /// returns `true` because serving ended.
    pub(crate) fn run(mut self, sleep: &mut dyn FnMut(Duration) -> bool) {
        // pvxs sends from the acceptor loop, `PVXTCP` (`server.cpp:388-392`).
        let _ =
            epics_base_rs::runtime::task::enter_ioc_thread(super::blocking::PVA_SERVER_PRIORITY);
        let mut ifmap = crate::config::IfaceMap::default();
        loop {
            let beacon = self
                .cycle
                .frame(self.source.beacon_change(), self.guid, self.transport);
            let named = self.dests.iter().map(|d| &d.ep);
            ifmap.renew(crate::config::IfaceMap::read_for(named));
            self.send(&beacon, &ifmap);
            if sleep(self.cycle.period()) {
                return;
            }
        }
    }

    fn send(&mut self, beacon: &[u8], ifmap: &crate::config::IfaceMap) {
        for dest in &mut self.dests {
            let sock = match dest.ep.addr {
                SocketAddr::V4(_) => Ok(&self.v4),
                SocketAddr::V6(_) => self.v6.as_ref().ok_or_else(no_v6_socket),
            };
            let sent = sock
                .and_then(|sock| sock.send_to(beacon, egress(sock, &dest.ep, ifmap)?))
                .map(|_| ());
            dest.sent(sent);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    fn tcp(port: u16) -> Transport {
        Transports::Tcp(port).announced()
    }

    /// Our IPv6 socket has our IPv4 one's number, unless another socket
    /// holds that on IPv6.
    pub(crate) fn assert_beside(v4: u16, v6: u16) {
        use socket2::{Domain, Protocol, Socket, Type};
        let alone = Socket::new(Domain::IPV6, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        alone.set_only_v6(true).unwrap();
        let addr = SocketAddr::from((std::net::Ipv6Addr::UNSPECIFIED, v4));
        let free = alone.bind(&addr.into()).is_ok();
        assert!(v4 == v6 || !free, "IPv4 on {v4}, IPv6 on {v6}");
    }

    /// The burst runs at `beacon_period`, then the long period; the
    /// sequence advances by one per frame and wraps.
    #[test]
    fn the_cycle_bursts_then_slows_and_counts() {
        let (short, long) = (Duration::from_secs(15), Duration::from_secs(180));
        let mut cycle = BeaconCycle::new(short, long, 2);
        let seq = |b: &[u8]| b[8 + 12 + 1];
        let mut periods = Vec::new();
        for want in 0..3u8 {
            let b = cycle.frame(0, [0; 12], tcp(5075));
            assert_eq!(seq(&b), want);
            periods.push(cycle.period());
        }
        assert_eq!(periods, [short, short, long], "two short waits, then long");
    }

    /// One group on two interfaces: each has its own outage, which warns once
    /// and names its interface, whatever the other's sends do.
    #[test]
    fn an_outage_on_one_interface_is_not_the_others() {
        use crate::udp_collector::tests::warnings;
        let on = |iface: &str| {
            BeaconDest::from(Endpoint {
                addr: "[ff02::1]:5076".parse().unwrap(),
                ttl: -1,
                iface: Some(iface.to_owned()),
                scoped: false,
            })
        };
        let (mut a, mut b) = (on("a"), on("b"));
        let down = || Err(std::io::ErrorKind::NetworkUnreachable.into());
        let warned = |dest: &mut BeaconDest, result| warnings(|| dest.sent(result)).join("\n");

        assert!(warned(&mut a, down()).contains("[ff02::1]:5076@a"));
        assert!(warned(&mut b, down()).contains("[ff02::1]:5076@b"));
        assert_eq!(warned(&mut b, Ok(())), "");
        assert_eq!(warned(&mut a, down()), "", "the same outage of a");
        assert_ne!(warned(&mut b, down()), "", "a new outage of b");
    }

    /// An explicit broadcast and the same broadcast from the auto list are
    /// two destinations, as in pvxs; the auto one takes the UDP port.
    #[test]
    fn an_explicit_broadcast_and_its_auto_twin_both_stay() {
        let Some(bcast) = epics_base_rs::net::iface_v4::enumerate()
            .unwrap_or_default()
            .iter()
            .find_map(|i| i.search_destination().filter(|b| !b.is_loopback()))
        else {
            return;
        };
        let addr = SocketAddr::from((bcast, 5076));
        let dests = beacon_destinations(vec![addr.into()], true, &[Ipv4Addr::UNSPECIFIED], 5076);
        let to_bcast = dests.iter().filter(|e| e.addr == addr).count();
        assert_eq!(to_bcast, 2, "{dests:?}");
        assert!(dests.iter().all(|e| e.addr.port() == 5076), "{dests:?}");
    }

    /// The frame softIocPVX (pvxs 1.5.3) sent as its second beacon to
    /// 127.0.0.1:48412, byte for byte.
    #[test]
    fn the_beacon_is_the_pvxs_frame() {
        let pvxs = "ca02c000000000273b997f141c488a354c6867c10001000200000000\
                    000000000000ffff00000000bd1a03746370ff";
        let pvxs: Vec<u8> = (0..pvxs.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&pvxs[i..i + 2], 16).unwrap())
            .collect();
        let guid: [u8; 12] = pvxs[8..20].try_into().unwrap();
        assert_eq!(build_beacon(guid, 48410, 1, 2, "tcp"), pvxs);
    }

    /// The change count is the source's count itself, not one relative to
    /// the first beacon: softIocPVX's first beacon reads 2.
    #[test]
    fn the_change_count_is_the_absolute_beacon_change() {
        let mut cycle = BeaconCycle::new(Duration::ZERO, Duration::ZERO, 0);
        let change = |b: &[u8]| u16::from_be_bytes([b[8 + 14], b[8 + 15]]);
        assert_eq!(change(&cycle.frame(2, [0; 12], tcp(1))), 2);
        assert_eq!(change(&cycle.frame(0x1_0005, [0; 12], tcp(1))), 5);
    }

    /// A v6 group gets the endpoint's TTL as hops and its interface's
    /// index, as pvxs `mcast_prep_sendto` sets them; a unicast one is left.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_v6_group_destination_takes_its_ttl_and_interface() {
        let Some(sock) = beacon_socket_v6(0) else {
            return;
        };
        let group = std::net::SocketAddrV6::new("ff02::1".parse().unwrap(), 5076, 0, 0);
        let ep = Endpoint {
            addr: SocketAddr::V6(group),
            ttl: 4,
            iface: Some("lo".to_string()),
            scoped: false,
        };
        let sref = socket2::SockRef::from(&sock);
        let ifmap = crate::config::IfaceMap::current();
        let lo = ifmap.index_of("lo").unwrap();
        let on_lo = std::net::SocketAddrV6::new(*group.ip(), 5076, 0, lo);
        assert_eq!(egress(&sock, &ep, &ifmap).unwrap(), on_lo.into());
        assert_eq!(sref.multicast_hops_v6().unwrap(), 4);
        assert_eq!(sref.multicast_if_v6().unwrap(), lo);

        let unicast = std::net::SocketAddrV6::new(std::net::Ipv6Addr::LOCALHOST, 5076, 0, 0);
        let ep = Endpoint {
            addr: SocketAddr::V6(unicast),
            ttl: 9,
            iface: None,
            scoped: false,
        };
        assert_eq!(egress(&sock, &ep, &ifmap).unwrap(), ep.addr);
        assert_eq!(sref.multicast_hops_v6().unwrap(), 4);

        for addr in ["[ff02::1]:5076", "[fe80::1]:5076", "224.0.2.3:5076"] {
            let ep = Endpoint {
                addr: addr.parse().unwrap(),
                ttl: -1,
                iface: Some("nosuch".to_string()),
                scoped: false,
            };
            let e = egress(&sock, &ep, &ifmap).unwrap_err();
            assert_eq!(e.kind(), std::io::ErrorKind::AddrNotAvailable, "{addr}");
        }
    }

    /// A TTL no socket takes is not a reason to be silent, nor to go out with
    /// the one of the destination before.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_ttl_the_system_refuses_goes_out_as_the_default() {
        let ifmap = crate::config::IfaceMap::current();
        let v4 = beacon_socket_v4().unwrap();
        let v6 = beacon_socket_v6(0);
        let group = |addr: &str, ttl| Endpoint {
            addr: addr.parse().unwrap(),
            ttl,
            iface: Some("lo".to_string()),
            scoped: false,
        };
        for ttl in [256, 300, -5] {
            let to = "224.0.2.3:5076";
            egress(&v4, &group(to, 32), &ifmap).unwrap();
            assert_eq!(
                egress(&v4, &group(to, ttl), &ifmap).unwrap(),
                to.parse().unwrap()
            );
            assert_eq!(socket2::SockRef::from(&v4).multicast_ttl_v4().unwrap(), 1);
            let Some(v6) = &v6 else { continue };
            let to = "[ff02::1]:5076";
            egress(v6, &group(to, 32), &ifmap).unwrap();
            egress(v6, &group(to, ttl), &ifmap).unwrap();
            assert_eq!(socket2::SockRef::from(v6).multicast_hops_v6().unwrap(), 1);
        }
    }

    /// A server with no descriptor left cannot ask for the interfaces. Its
    /// beacons to a group on one of them go on.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_server_out_of_descriptors_keeps_its_beacons() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let group = Ipv4Addr::new(224, 0, 2, 78);
        let receiver = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();
        receiver
            .join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
            .unwrap();
        receiver
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let port = receiver.local_addr().unwrap().port();
        let config = crate::server_native::PvaServerConfig {
            beacon_destinations: vec![Endpoint {
                addr: (group, port).into(),
                ttl: -1,
                iface: Some("lo".to_string()),
                scoped: false,
            }],
            auto_beacon: false,
            ..Default::default()
        };
        let source = std::sync::Arc::new(crate::server_native::SharedSource::new());
        let sender = BeaconSender::bind(source, &config, 5076).unwrap();
        let mut none_left = None;
        sender.run(&mut |_| {
            let second = none_left.is_some();
            none_left.get_or_insert_with(own_process::NoFdLeft::hold);
            second
        });
        for sequence in 0..2 {
            let mut beacon = [0; 128];
            receiver.recv(&mut beacon).unwrap();
            assert_eq!(beacon[8 + 12 + 1], sequence);
        }
    }

    /// A destination that needs its interface has nowhere to go while that is
    /// not up; one the routing table can place needs none.
    #[test]
    fn a_destination_on_an_interface_that_is_not_up_is_not_sent_elsewhere() {
        let v4 = beacon_socket_v4().expect("a beacon socket");
        let Some(v6) = beacon_socket_v6(0) else {
            return;
        };
        let to = |addr: &str, iface: Option<&str>| {
            let ep = Endpoint {
                addr: addr.parse().expect("an address"),
                ttl: -1,
                iface: iface.map(str::to_owned),
                scoped: false,
            };
            let sock = if ep.addr.is_ipv4() { &v4 } else { &v6 };
            egress(sock, &ep, &crate::config::IfaceMap::default())
        };
        for addr in ["239.255.7.7:5076", "[ff02::1]:5076", "[fe80::1]:5076"] {
            let refused = to(addr, Some("gone0")).expect_err(addr);
            assert!(refused.to_string().contains("gone0"), "{refused}");
            assert_eq!(to(addr, None).expect(addr).to_string(), addr);
        }
        for addr in ["192.0.2.1:5076", "[2001:db8::1]:5076"] {
            assert_eq!(to(addr, Some("gone0")).expect(addr).to_string(), addr);
        }
        let scoped = "[fe80::1%7]:5076";
        assert_eq!(to(scoped, None).expect(scoped).to_string(), scoped);
    }

    /// A group on an interface that is listed and that the system refuses,
    /// between two destinations it takes.
    #[cfg(unix)]
    pub(crate) struct Refused {
        pub(crate) dests: Vec<Endpoint>,
        pub(crate) ifmap: crate::config::IfaceMap,
        clients: [std::net::UdpSocket; 3],
    }

    #[cfg(unix)]
    impl Refused {
        pub(crate) fn new() -> Self {
            let group = Ipv4Addr::new(239, 255, 7, 7);
            let clients = [(); 3].map(|()| {
                let client = std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).unwrap();
                client
                    .join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
                    .expect("a join on loopback");
                client
                    .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .unwrap();
                client
            });
            let to = |n: usize, addr: Ipv4Addr, iface: Option<&str>| Endpoint {
                addr: (addr, clients[n].local_addr().unwrap().port()).into(),
                ttl: -1,
                iface: iface.map(str::to_owned),
                scoped: false,
            };
            Self {
                dests: vec![
                    to(0, group, Some("n0")),
                    to(1, group, Some("n1")),
                    to(2, Ipv4Addr::LOCALHOST, None),
                ],
                ifmap: crate::config::IfaceMap::of_v4(&[
                    (Ipv4Addr::LOCALHOST, 1),
                    (Ipv4Addr::new(203, 0, 113, 99), i32::MAX as u32),
                ]),
                clients,
            }
        }

        /// `beacon` has come where it can and not to the refused destination.
        pub(crate) fn check(&self, beacon: &[u8]) {
            let end = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
            for (client, had) in self.clients.iter().zip([true, false, true]) {
                let port = client.local_addr().unwrap().port();
                end.send_to(b"end", (Ipv4Addr::LOCALHOST, port)).unwrap();
                let mut buf = [0u8; 256];
                let n = client.recv(&mut buf).expect("a beacon or the end");
                assert_eq!(&buf[..n], if had { beacon } else { b"end" });
            }
        }
    }

    /// A group whose interface is refused does not leave by the one the socket
    /// was given for the destination before, and is an outage said once.
    #[cfg(unix)]
    #[test]
    fn a_beacon_whose_interface_is_refused_is_not_sent() {
        let to = Refused::new();
        let mut config = crate::server_native::PvaServerConfig::isolated();
        config.auto_beacon = false;
        config.beacon_destinations = to.dests.clone();
        let source = std::sync::Arc::new(crate::server_native::SharedSource::new());
        let mut sender = BeaconSender::bind(source, &config, 0).expect("the beacon sockets");
        let mut warned = |beacon: &[u8]| {
            crate::udp_collector::tests::warnings(|| sender.send(beacon, &to.ifmap))
        };
        let first = warned(b"first");
        to.check(b"first");
        assert_eq!(first.len(), 1, "{first:?}");
        assert!(first[0].contains("@n1"), "{first:?}");
        assert_eq!(warned(b"second"), [""; 0]);
    }

    /// The IPv6 half, by what `egress` returns: loopback has no route for a
    /// group.
    #[cfg(unix)]
    #[test]
    fn a_v6_interface_the_system_refuses_is_an_error() {
        let Some(sock) = beacon_socket_v6(0) else {
            return;
        };
        let to = Refused::new();
        let ep = |iface: &str| Endpoint {
            addr: "[ff02::1]:5076".parse().unwrap(),
            ttl: -1,
            iface: Some(iface.to_owned()),
            scoped: false,
        };
        egress(&sock, &ep("n0"), &to.ifmap).expect("loopback");
        egress(&sock, &ep("n1"), &to.ifmap).expect_err("no interface has that index");
    }

    /// An address names the interface that holds it, for either family; one
    /// that none holds is not up.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_destination_may_name_its_interface_by_address() {
        let Some(sock) = beacon_socket_v6(0) else {
            return;
        };
        let ifmap = crate::config::IfaceMap::current();
        let to = |addr: &str, iface: &str| {
            let ep = Endpoint {
                addr: addr.parse().expect("an address"),
                ttl: -1,
                iface: Some(iface.to_owned()),
                scoped: false,
            };
            egress(&sock, &ep, &ifmap)
        };
        let leaves_by = || socket2::SockRef::from(&sock).multicast_if_v6().unwrap();
        let lo = ifmap.index_of("lo").unwrap();

        let group = "[ff02::42]:5076";
        assert_eq!(
            to(group, "127.0.0.1").unwrap().to_string(),
            format!("[ff02::42%{lo}]:5076")
        );
        assert_eq!(leaves_by(), lo);
        for held_by_none in ["192.0.2.7", "2001:db8::7"] {
            let refused = to(group, held_by_none).expect_err("no such interface");
            assert!(refused.to_string().contains(held_by_none), "{refused}");
        }

        let scoped = to("[fe80::1]:5076", "127.0.0.1").unwrap();
        assert_eq!(scoped.to_string(), format!("[fe80::1%{lo}]:5076"));

        let sock = beacon_socket_v4().expect("a beacon socket");
        let ep = Endpoint {
            addr: "239.255.7.7:5076".parse().unwrap(),
            ttl: -1,
            iface: Some("127.0.0.1".to_owned()),
            scoped: false,
        };
        assert_eq!(egress(&sock, &ep, &ifmap).unwrap(), ep.addr);
        let sref = socket2::SockRef::from(&sock);
        assert_eq!(sref.multicast_if_v4().unwrap(), Ipv4Addr::LOCALHOST);
    }

    /// The beacons of destinations that only their interfaces tell apart, on
    /// two links that hold the same addresses.
    #[cfg(target_os = "linux")]
    mod on_the_wire {
        use super::*;
        use crate::server_native::{PvaServerConfig, SharedSource};
        use crate::test_netns::{self, CLIENT, on};
        use crate::udp_collector::tests::on_the_wire::{DRIVERS, serve};
        use crate::udp_collector::tests::warnings;
        use epics_base_rs::runtime::time::deadline_from_now;
        use std::net::UdpSocket;
        use std::time::Instant;

        const GROUP: &str = "ff02::4242";

        /// The sequence numbers of the beacons `sock` has been sent.
        fn received(sock: &UdpSocket) -> Vec<u8> {
            let mut buf = [0u8; 256];
            sock.set_nonblocking(true).expect("a socket to poll");
            std::iter::from_fn(|| sock.recv(&mut buf).ok().map(|_| buf[8 + 12 + 1])).collect()
        }

        /// Beacon to `dests`, twice at least, until all of `clients` have had
        /// one; what each had, a link just set up being free to drop the
        /// first ones.
        fn beacon(dests: &[Endpoint], clients: &[&UdpSocket]) -> Vec<Vec<u8>> {
            let mut config = PvaServerConfig::isolated();
            config.auto_beacon = false;
            config.beacon_destinations = dests.to_vec();
            let source = std::sync::Arc::new(SharedSource::new());
            let sender = BeaconSender::bind(source, &config, 0).expect("the beacon sockets");
            let mut had = vec![Vec::new(); clients.len()];
            let mut cycles = 0;
            let until = deadline_from_now(fact_budget::FACT_BUDGET);
            sender.run(&mut |_| {
                for (had, client) in had.iter_mut().zip(clients) {
                    had.extend(received(client));
                }
                cycles += 1;
                std::thread::yield_now();
                assert!(Instant::now() < until, "after {cycles} beacons: {had:?}");
                cycles >= 2 && had.iter().all(|had| !had.is_empty())
            });
            had
        }

        /// A server beacons to both families from one number. An IPv6-only
        /// socket alone on its own lets the kernel hand that number to a pvxs
        /// client's IPv4 socket, and the client ends.
        #[epics_macros_rs::epics_test]
        async fn the_beacons_of_both_families_leave_from_one_number() {
            for driver in DRIVERS {
                let clients = ["127.0.0.1:0", "[::1]:0"].map(|addr| {
                    let client = UdpSocket::bind(addr).expect("a client");
                    let wait = Some(fact_budget::FACT_BUDGET);
                    client.set_read_timeout(wait).expect("a read timeout");
                    client
                });
                let mut config = PvaServerConfig::isolated();
                config.auto_beacon = false;
                config.beacon_destinations = clients
                    .iter()
                    .map(|c| c.local_addr().unwrap().into())
                    .collect();
                let (server, _) = serve(driver, config);
                // The server may run on this thread.
                let ports = crate::test_reactor().spawn_blocking(move || {
                    clients.map(|c| c.recv_from(&mut [0; 256]).expect("a beacon").1.port())
                });
                let [v4, v6] = ports.await.unwrap_or_else(|e| panic!("{driver}: {e}"));
                assert_beside(v4, v6);
                drop(server);
            }
        }

        fn to(addr: &str, port: u16, iface: &str) -> Endpoint {
            Endpoint {
                addr: SocketAddr::new(addr.parse().expect("an address"), port),
                ttl: -1,
                iface: Some(iface.to_owned()),
                scoped: false,
            }
        }

        #[test]
        fn a_group_on_two_interfaces_is_two_destinations() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            let first = UdpSocket::bind(on(GROUP, "c0", 0)).expect("a client on c0");
            let port = first.local_addr().expect("its address").port();
            let second = UdpSocket::bind(on(GROUP, "c1", port)).expect("a client on c1");
            for (client, link) in [(&first, "c0"), (&second, "c1")] {
                let at = on(GROUP, link, port);
                client
                    .join_multicast_v6(at.ip(), at.scope_id())
                    .expect("a join");
            }
            let dests = [to(GROUP, port, "s0"), to(GROUP, port, "s1")];

            let warned = warnings(|| {
                beacon(&dests, &[&first, &second]);
            });
            assert_eq!(warned, [""; 0]);

            test_netns::ip("link set s0 down\n");
            let mut had = Vec::new();
            let warned = warnings(|| had = beacon(&dests, &[&second]).remove(0));
            assert_eq!(warned.len(), 1, "{warned:?}");
            assert!(warned[0].contains("@s0"), "{warned:?}");
            assert!(
                had.is_sorted_by(|a, b| a < b),
                "{had:?}: s0's beacons on s1"
            );
        }

        #[epics_macros_rs::epics_test]
        async fn a_v4_beacon_leaves_by_its_interface_where_two_have_one_address() {
            if !test_netns::enter() {
                return;
            }
            const V4_GROUP: Ipv4Addr = Ipv4Addr::new(239, 255, 42, 42);
            test_netns::twin_links();
            test_netns::ip(
                "addr add 10.9.0.1/24 dev s0\n\
                 addr add 10.9.0.1/24 dev s1\n\
                 addr add 10.9.0.2/24 dev c0\n\
                 addr add 10.9.0.3/24 dev c1\n",
            );
            for link in ["c0", "c1"] {
                std::fs::write(format!("/proc/sys/net/ipv4/conf/{link}/accept_local"), "1")
                    .expect("accept_local");
            }
            let client = |link: &str| {
                let sock = UdpSocket::bind((V4_GROUP, 0)).expect("a client");
                let at = socket2::InterfaceIndexOrAddress::Index(on(GROUP, link, 0).scope_id());
                let options = socket2::SockRef::from(&sock);
                // Else it hears what comes in on the other's link as well.
                options.set_multicast_all_v4(false).expect("its own link");
                options.join_multicast_v4_n(&V4_GROUP, &at).expect("a join");
                sock
            };
            for driver in DRIVERS {
                for (link, own, other) in [("s0", "c0", "c1"), ("s1", "c1", "c0")] {
                    let clients = [client(own), client(other)];
                    let mut config = PvaServerConfig::isolated();
                    config.beacon_period = Duration::from_millis(5);
                    config.beacon_period_long = Duration::from_millis(10);
                    config.beacon_destinations = clients
                        .iter()
                        .map(|c| c.local_addr().expect("its address").port())
                        .map(|port| to("239.255.42.42", port, link))
                        .collect();
                    let server = serve(driver, config);
                    // The server may run on this thread.
                    let heard = crate::test_reactor().spawn_blocking(move || {
                        let until = deadline_from_now(fact_budget::FACT_BUDGET);
                        let mut had = clients.each_ref().map(received);
                        while had[0].len() < 2 {
                            assert!(Instant::now() < until, "own, other: {had:?}");
                            std::thread::yield_now();
                            for (had, client) in had.iter_mut().zip(&clients) {
                                had.extend(received(client));
                            }
                        }
                        had
                    });
                    let [_, others] = heard
                        .await
                        .unwrap_or_else(|e| panic!("{driver} by {link}: {e}"));
                    assert_eq!(others, [0u8; 0], "{driver} by {link}, on {other}");
                    drop(server);
                }
            }
        }

        #[test]
        fn a_beacon_to_a_link_local_address_leaves_by_the_interface_it_names() {
            if !test_netns::enter() {
                return;
            }
            test_netns::twin_links();
            let first = UdpSocket::bind(on(CLIENT, "c0", 0)).expect("a client on c0");
            let port = first.local_addr().expect("its address").port();
            let second = UdpSocket::bind(on(CLIENT, "c1", port)).expect("a client on c1");
            beacon(&[to(CLIENT, port, "s1")], &[&second]);
            beacon(&[to(CLIENT, port, "s0")], &[&first]);
        }
    }
}
