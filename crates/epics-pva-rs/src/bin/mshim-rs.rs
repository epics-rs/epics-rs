//! `mshim-rs` — beacon multicast shim mirroring pvxs `tools/mshim.cpp`.
//!
//! Listens on one or more `-L <ip[:port]>` endpoints and forwards
//! every SEARCH and BEACON sent to them to one or more
//! `-F <ip[:port]>` destinations. Used to bridge IPv4 multicast to PVA clients /
//! servers that don't speak multicast natively.
//!
//! ```text
//! # 1. Forward local SEARCH packets to a multicast group:
//! mshim-rs -L 127.0.0.1:15076 -F 224.1.1.1:5076
//!
//! # 2. Forward multicast BEACONs back to local clients:
//! mshim-rs -L 224.1.1.1:5076 -F 127.0.0.1:15076
//!
//! # 3. Join / forward via a specific interface, custom TTL:
//! mshim-rs -L 224.1.1.1:5076@eth0 -F 224.1.1.1:5076,32@eth1
//! ```
//!
//! pvxs syntax (`tools/mshim.cpp`): a `-L`/`-F` entry may carry a
//! `,ttl#` TTL override and/or an `@iface` interface override.
//! `@iface` accepts either an interface name (`eth0`) or that
//! interface's IPv4 address; on the listen side it scopes the
//! multicast group join, on the forward side it selects the outbound
//! multicast interface: while that one is down nothing is sent to the
//! destination, where pvxs sends by another. `,ttl#` sets
//! `IP_MULTICAST_TTL` on forwarded multicast packets.

#[cfg(tokio_backend)]
use std::collections::HashSet;
#[cfg(tokio_backend)]
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
#[cfg(tokio_backend)]
use std::sync::{Arc, Mutex, PoisonError};
#[cfg(tokio_backend)]
use std::time::{Duration, Instant};

#[cfg(tokio_backend)]
use clap::Parser;
#[cfg(tokio_backend)]
use epics_base_rs::net::IfaceMap;
#[cfg(tokio_backend)]
use epics_pva_rs::cli;
#[cfg(tokio_backend)]
use epics_pva_rs::server_native::udp::ForwardableDatagram;
#[cfg(tokio_backend)]
use epics_pva_rs::udp_collector::{Dests, Family, Group, UdpManager};
#[cfg(tokio_backend)]
use epics_pva_rs::util::SigInt;
#[cfg(tokio_backend)]
use socket2::SockRef;

#[derive(Parser)]
#[command(
    name = "mshim-rs",
    about = "PVA beacon/search multicast shim",
    disable_version_flag = true
)]
#[cfg(tokio_backend)]
struct Args {
    /// Print version information (pvxs `version_information`, tools
    /// `case 'V'`) and exit. Routed through `cli::version_information`
    /// so every PVA CLI reports the same library + protocol stack
    /// instead of clap's crate-only `<binary> <version>`.
    #[arg(short = 'V', long = "version")]
    version: bool,

    /// Listen endpoint `<ip>[:port][,ttl#][@iface]`. Repeat for
    /// multiple. Multicast groups are joined automatically; `@iface`
    /// scopes the join to one interface.
    #[arg(short = 'L', long = "listen", required_unless_present = "version")]
    listen: Vec<String>,

    /// Forward destination `<ip>[:port][,ttl#][@iface]`. Repeat for
    /// multiple. `,ttl#` / `@iface` apply to multicast destinations.
    #[arg(short = 'F', long = "forward", required_unless_present = "version")]
    forward: Vec<String>,

    /// Default UDP port if a `-L` / `-F` entry omits one (otherwise
    /// `$EPICS_PVAS_BROADCAST_PORT`, then `$EPICS_PVA_BROADCAST_PORT`).
    #[arg(short = 'p', long = "port")]
    port: Option<u16>,
}

#[derive(Debug)]
#[cfg(tokio_backend)]
struct Endpoint {
    ip: Ipv4Addr,
    port: u16,
    /// `,ttl#` override — multicast TTL for forwarded packets.
    ttl: Option<u32>,
    /// `@iface` override — interface name or IPv4 address. The join
    /// (listen side) / outbound interface (forward side) is scoped to
    /// this interface.
    iface: Option<String>,
}

/// Parse the pvxs `<ip>[:port][,ttl#][@iface]` endpoint syntax. The
/// `,ttl#` and `@iface` suffixes may appear in either order after the
/// `ip[:port]` head.
#[cfg(tokio_backend)]
fn parse_endpoint(s: &str, default_port: u16) -> Result<Endpoint, String> {
    // Peel `@iface` and `,ttl#` suffixes off the end. Either may come
    // first; the head (`ip[:port]`) is whatever remains.
    let mut head = s;
    let mut ttl: Option<u32> = None;
    let mut iface: Option<String> = None;
    while let Some(idx) = head.rfind(['@', ',']) {
        let sep = &head[idx..idx + 1];
        let suffix = &head[idx + 1..];
        if sep == "@" {
            if suffix.is_empty() {
                return Err("empty @iface override".into());
            }
            iface = Some(suffix.to_string());
        } else {
            let v: u32 = suffix
                .parse()
                .map_err(|e| format!("ttl {suffix:?} invalid: {e}"))?;
            if v == 0 || v > 255 {
                return Err(format!("ttl {v} out of range 1..=255"));
            }
            ttl = Some(v);
        }
        head = &head[..idx];
    }
    let (ip_str, port) = if let Some((a, b)) = head.rsplit_once(':') {
        let port: u16 = b.parse().map_err(|e| format!("port {b:?} invalid: {e}"))?;
        (a, port)
    } else {
        (head, default_port)
    };
    // pvxs `mshim` routes each `-L`/`-F` endpoint through
    // `SockEndpoint(optarg, udp_port)`, whose body is parsed by
    // `SockAddr::setAddress` (mshim.cpp:60), so a DNS hostname like
    // `localhost` is resolved (IPv4-preferred) rather than rejected as a
    // non-literal-IP. `parseEP` then requires the resolved endpoint to be
    // AF_INET (mshim.cpp:66-68) — a non-IPv4 endpoint is an error — and
    // the port to be non-zero (mshim.cpp:70-72). The shared IPv4-only
    // resolver enforces AF_INET (a name with no IPv4 address fails); the
    // zero-port check stays here so a misconfigured `:0` fails at parse
    // time instead of surviving startup and then failing on every send.
    let ip = cli::resolve_host_ipv4(ip_str)?;
    if port == 0 {
        return Err("non-zero port number required".into());
    }
    // An address no interface holds stays, for `ForwardTarget` to refuse.
    let iface = iface.map(|named| {
        epics_pva_rs::config::IfaceMap::current()
            .normalize((ip, port).into(), Some(named.clone()))
            .unwrap_or(named)
    });
    Ok(Endpoint {
        ip,
        port,
        ttl,
        iface,
    })
}

/// Forwards through `out` what is sent to `ep`, taken from the process's
/// collector as pvxs's mshim does (`tools/mshim.cpp:236-242`): a datagram for
/// another destination that reaches the port is not `ep`'s.
#[cfg(tokio_backend)]
fn listen(manager: &UdpManager, ep: &Endpoint, out: &Arc<Forwarder>) -> std::io::Result<()> {
    let mut joins = Vec::new();
    if ep.ip.is_multicast() {
        // pvxs `SockEndpoint::resolve`: the `@iface` interface's address,
        // the wildcard when it names none or none that resolves.
        let named = ep.iface.as_deref().and_then(|n| {
            let ifmap = epics_pva_rs::config::IfaceMap::current();
            ifmap.address_of_v4(n).ok()
        });
        let iface = named.unwrap_or(Ipv4Addr::UNSPECIFIED);
        // The collector only logs a join that fails.
        UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?.join_multicast_v4(&ep.ip, &iface)?;
        joins.push(Group::V4 {
            group: ep.ip,
            iface,
        });
    }
    let dests = if ep.ip.is_unspecified() {
        Dests::Any
    } else {
        Dests::Only(vec![ep.ip.into()])
    };
    let mut searches = manager.on_search(Family::V4, ep.port, dests.clone(), &joins)?;
    let (tx, mut beacons) = epics_base_rs::runtime::sync::mpsc::channel(256);
    let held = manager.on_beacon(Family::V4, ep.port, dests, &joins, tx)?;
    let to = Arc::clone(out);
    std::thread::spawn(move || {
        while let Some(search) = searches.blocking_recv() {
            to.forward(&search.frame, search.src);
        }
    });
    let to = Arc::clone(out);
    std::thread::spawn(move || {
        let _held = held;
        while let Some(beacon) = beacons.blocking_recv() {
            to.forward(&beacon.bytes, beacon.from);
        }
    });
    Ok(())
}

/// A resolved forward destination, and the socket only it is sent from: the
/// multicast TTL and interface are the socket's, and the listeners forward at
/// the same time.
#[cfg(tokio_backend)]
struct ForwardTarget {
    addr: SocketAddr,
    ttl: Option<u32>,
    iface: Option<String>,
    socket: UdpSocket,
    egress: Mutex<Egress>,
}

#[cfg(tokio_backend)]
struct Egress {
    /// Of the interface named, `None` while it is down.
    iface_v4: Option<Ipv4Addr>,
    looked_up: Instant,
    ttl_refused: Outage,
    not_sent: Outage,
}

/// A failure that is told when it begins, not for each datagram.
#[cfg(tokio_backend)]
#[derive(Default)]
struct Outage(bool);

#[cfg(tokio_backend)]
impl Outage {
    fn note(&mut self, result: std::io::Result<()>, what: std::fmt::Arguments<'_>) {
        let known = std::mem::replace(&mut self.0, result.is_err());
        if let (Err(e), false) = (result, known) {
            epics_libcom_rs::stderr_println!("mshim-rs: {what}: {e}");
        }
    }
}

/// How old pvxs lets its `IfaceMap` grow (`evhelper.cpp:757`).
#[cfg(tokio_backend)]
const IFACES_KEPT: Duration = Duration::from_secs(15);
/// The same for a destination that nothing is sent to until its interface is
/// back.
#[cfg(tokio_backend)]
const IFACES_KEPT_IN_OUTAGE: Duration = Duration::from_secs(1);

/// `None` while the interface is down, an error when the interfaces cannot be
/// read, which says nothing about it.
#[cfg(tokio_backend)]
fn iface_v4(named: &str) -> std::io::Result<Option<Ipv4Addr>> {
    let ifmap = epics_pva_rs::config::IfaceMap::read()?;
    Ok(ifmap.address_of_v4(named).ok())
}

#[cfg(tokio_backend)]
impl ForwardTarget {
    fn new(ep: &Endpoint) -> std::io::Result<Self> {
        let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
        socket.set_broadcast(true)?;
        Ok(Self {
            addr: (ep.ip, ep.port).into(),
            ttl: ep.ttl,
            iface: ep.iface.clone(),
            socket,
            egress: Mutex::new(Egress {
                iface_v4: ep.iface.as_deref().and_then(|n| iface_v4(n).ok()?),
                looked_up: Instant::now(),
                ttl_refused: Outage::default(),
                not_sent: Outage::default(),
            }),
        })
    }

    /// The lock is held until the datagram is out: another listener's would
    /// take the interface it sets.
    fn send(&self, frame: &[u8]) {
        let mut egress = self.egress.lock().unwrap_or_else(PoisonError::into_inner);
        let sent = self
            .prepare(&mut egress)
            .and_then(|()| self.socket.send_to(frame, self.addr).map(drop));
        egress
            .not_sent
            .note(sent, format_args!("forward to {}", self.addr));
    }

    /// Sets the multicast options every time, as pvxs `mcast_prep_sendto`
    /// does: the interface may have gone and come back since. An error is the
    /// interface's, and the datagram must not leave by another.
    fn prepare(&self, egress: &mut Egress) -> std::io::Result<()> {
        if !self.addr.ip().is_multicast() {
            return Ok(());
        }
        let socket = SockRef::from(&self.socket);
        egress.ttl_refused.note(
            socket.set_multicast_ttl_v4(self.ttl.unwrap_or(1)),
            format_args!("set multicast ttl for {}", self.addr),
        );
        let Some(named) = &self.iface else {
            return Ok(());
        };
        let kept = if egress.not_sent.0 {
            IFACES_KEPT_IN_OUTAGE
        } else {
            IFACES_KEPT
        };
        if egress.looked_up.elapsed() >= kept {
            if let Ok(v4) = iface_v4(named) {
                egress.iface_v4 = v4;
            }
            egress.looked_up = Instant::now();
        }
        let refused = |why: &dyn std::fmt::Display| {
            std::io::Error::other(format!("not by interface {named}: {why}"))
        };
        let v4 = egress
            .iface_v4
            .ok_or_else(|| refused(&"it is not up or has no IPv4 address"))?;
        socket.set_multicast_if_v4(&v4).map_err(|e| refused(&e))
    }
}

/// SEARCH `Unicast` flag classification for a forward destination,
/// mirroring pvxs `mshim.cpp:140-146`: the flag is SET for a true
/// unicast target and CLEARED for any multicast or broadcast target.
///
/// pvxs clears the flag when `dest.addr.isMCast() || ifmap.is_broadcast(dest.addr)`.
/// `IfaceMap::is_broadcast` (`evhelper.cpp:866`) recognizes a host
/// interface's *subnet* broadcast (e.g. `192.168.1.255`), not only the
/// limited broadcast `255.255.255.255` that `Ipv4Addr::is_broadcast()`
/// matches. `host_broadcasts` is the set of those subnet broadcasts,
/// snapshotted once at startup from the local interface map (pvxs holds
/// `IfaceMap::instance()` for the `App` lifetime, `mshim.cpp:79,87`).
/// Without that set a SEARCH forwarded to a subnet broadcast is
/// mislabeled unicast, and the limited-broadcast case is kept because
/// `255.255.255.255` is a broadcast target too.
#[cfg(tokio_backend)]
fn dest_is_unicast(dest: SocketAddr, host_broadcasts: &HashSet<Ipv4Addr>) -> bool {
    match dest.ip() {
        IpAddr::V4(v4) => {
            !v4.is_multicast() && !v4.is_broadcast() && !host_broadcasts.contains(&v4)
        }
        IpAddr::V6(v6) => !v6.is_multicast(),
    }
}

/// Snapshot the host's interface subnet-broadcast addresses once at
/// startup (pvxs `IfaceMap::instance()`). Used by [`dest_is_unicast`].
#[cfg(tokio_backend)]
fn host_broadcast_addrs() -> std::io::Result<HashSet<Ipv4Addr>> {
    Ok(IfaceMap::new()?
        .all()
        .into_iter()
        .filter_map(|i| i.broadcast)
        .collect())
}

/// The `-F` destinations.
#[cfg(tokio_backend)]
struct Forwarder {
    targets: Vec<ForwardTarget>,
    host_broadcasts: HashSet<Ipv4Addr>,
}

#[cfg(tokio_backend)]
impl Forwarder {
    /// Send a SEARCH or BEACON from `source` to each destination, rebuilt for
    /// it (`tools/mshim.cpp:95-229`): the SEARCH `Unicast` flag follows the
    /// destination, and an unspecified reply or server address becomes the
    /// source's. Only the first message of a datagram is, as pvxs decodes no
    /// other, and one that does not decode is dropped.
    fn forward(&self, datagram: &[u8], source: SocketAddr) {
        let Some(message) = ForwardableDatagram::decode_first(datagram) else {
            return;
        };
        for tgt in &self.targets {
            let unicast = dest_is_unicast(tgt.addr, &self.host_broadcasts);
            tgt.send(&message.rebuild_for(unicast, source));
        }
    }
}

#[cfg(tokio_backend)]
#[tokio::main]
async fn main() {
    // pvxs's mshim returns 1 from its bad-option arm (`tools/mshim.cpp`);
    // `Args::parse()` would exit with clap's 2.
    let args: Args =
        epics_pva_rs::cli::parse_or_exit_styled(epics_pva_rs::cli::UsageErrorStyle::Pvxs);

    // pvxs `-V` prints version_information and exits before binding any
    // socket (mshim `case 'V'`).
    if args.version {
        epics_libcom_rs::epics_print!("{}", epics_pva_rs::cli::version_information());
        return;
    }

    // The server's port, as pvxs reads it (`tools/mshim.cpp:240`).
    let default_port = args
        .port
        .unwrap_or_else(epics_pva_rs::config::env::server_broadcast_port);

    // pvxs rejects a zero port for the fallback too — a 0 default
    // (`-p 0` or `EPICS_PVAS_BROADCAST_PORT=0`) cannot be a meaningful
    // PVA broadcast/search port (mshim.cpp:70-72).
    if default_port == 0 {
        epics_pva_rs::cli::usage_error(
            "mshim-rs: non-zero port number required (got 0 from -p, \
             EPICS_PVAS_BROADCAST_PORT or EPICS_PVA_BROADCAST_PORT)",
        );
    }

    let endpoints: Vec<Endpoint> = match args
        .listen
        .iter()
        .map(|s| parse_endpoint(s, default_port))
        .collect::<Result<Vec<_>, _>>()
    {
        Ok(v) => v,
        Err(e) => {
            epics_pva_rs::cli::usage_error(format_args!("mshim-rs: {e}"));
        }
    };
    let forward: Vec<Endpoint> = match args
        .forward
        .iter()
        .map(|s| parse_endpoint(s, default_port))
        .collect::<Result<Vec<_>, _>>()
    {
        Ok(v) => v,
        Err(e) => {
            epics_pva_rs::cli::usage_error(format_args!("mshim-rs: {e}"));
        }
    };

    let targets: Vec<ForwardTarget> = match forward.iter().map(ForwardTarget::new).collect() {
        Ok(t) => t,
        Err(e) => {
            epics_libcom_rs::stderr_println!("mshim-rs: open send socket: {e}");
            std::process::exit(1);
        }
    };

    // Snapshot the host's interface subnet-broadcast addresses once so a
    // SEARCH forwarded to e.g. `192.168.1.255` is classified broadcast,
    // not unicast — pvxs `IfaceMap::is_broadcast` parity (mshim.cpp:141).
    let host_broadcasts = match host_broadcast_addrs() {
        Ok(a) => a,
        Err(e) => {
            // Without the snapshot every forwarded broadcast would be
            // misclassified as unicast, so this is fatal rather than an
            // empty set that silently changes the forwarding decision.
            epics_libcom_rs::stderr_println!("mshim-rs: interface enumeration: {e}");
            std::process::exit(1);
        }
    };

    let forwarder = Arc::new(Forwarder {
        targets,
        host_broadcasts,
    });
    let manager = UdpManager::instance(true);
    for ep in &endpoints {
        if let Err(e) = listen(&manager, ep, &forwarder) {
            epics_libcom_rs::stderr_println!("mshim-rs: bind {}:{}: {e}", ep.ip, ep.port);
            std::process::exit(1);
        }
    }

    let stop = SigInt::new();
    epics_libcom_rs::stderr_println!(
        "mshim-rs: listening on {} endpoint(s), forwarding to {} target(s)",
        endpoints.len(),
        forward.len()
    );
    let ifmap = epics_pva_rs::config::IfaceMap::current();
    for ep in &endpoints {
        let mut extras = Vec::new();
        if let Some(i) = &ep.iface {
            let holder = i.parse().ok().and_then(|ip| ifmap.name_of(ip));
            extras.push(format!("iface={}", holder.unwrap_or(i)));
        }
        if extras.is_empty() {
            epics_libcom_rs::stderr_println!("  listen {}:{}", ep.ip, ep.port);
        } else {
            epics_libcom_rs::stderr_println!(
                "  listen {}:{} [{}]",
                ep.ip,
                ep.port,
                extras.join(" ")
            );
        }
    }
    for tgt in &forwarder.targets {
        let mut extras = Vec::new();
        if let Some(t) = tgt.ttl {
            extras.push(format!("ttl={t}"));
        }
        if let Some(i) = &tgt.iface {
            let i = ifmap
                .address_of_v4(i)
                .map_or_else(|_| i.clone(), |v4| v4.to_string());
            extras.push(format!("iface={i}"));
        }
        if extras.is_empty() {
            epics_libcom_rs::stderr_println!("  forward → {}", tgt.addr);
        } else {
            epics_libcom_rs::stderr_println!("  forward → {} [{}]", tgt.addr, extras.join(" "));
        }
    }

    stop.wait().await;
    epics_libcom_rs::stderr_println!("mshim-rs: shutting down");
}

/// The `exec_backend` arm. The shim's whole job is forwarding UDP between
/// interfaces and every collector waits on `server_native::udp`, which is
/// `tokio_backend`-only. Nothing replaces it here: an RTEMS image does not run
/// mshim.
#[cfg(exec_backend)]
fn main() -> std::process::ExitCode {
    epics_base_rs::runtime::task::refuse_backend(
        "mshim-rs: this build selects the reactor-free execution backend \
         (EPICS_RS_BUILD_EXEC_BACKEND=thread), and the UDP forwarder needs a \
         tokio reactor. Unset that variable and rebuild.",
    )
}

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;

    #[test]
    fn parse_endpoint_ipv4_with_port() {
        let ep = parse_endpoint("127.0.0.1:5076", 9999).unwrap();
        assert_eq!(ep.ip.to_string(), "127.0.0.1");
        assert_eq!(ep.port, 5076);
        assert!(ep.ttl.is_none());
        assert!(ep.iface.is_none());
    }

    #[test]
    fn parse_endpoint_default_port_when_omitted() {
        let ep = parse_endpoint("224.1.1.1", 5076).unwrap();
        assert_eq!(ep.ip.to_string(), "224.1.1.1");
        assert_eq!(ep.port, 5076);
    }

    #[test]
    fn parse_endpoint_ttl_modifier_parsed() {
        let ep = parse_endpoint("224.1.1.1,255", 5076).unwrap();
        assert_eq!(ep.ip.to_string(), "224.1.1.1");
        assert_eq!(ep.port, 5076);
        assert_eq!(ep.ttl, Some(255));
        assert!(ep.iface.is_none());
    }

    #[test]
    fn parse_endpoint_iface_modifier_parsed() {
        let ep = parse_endpoint("224.1.1.1@eth0", 5076).unwrap();
        assert_eq!(ep.ip.to_string(), "224.1.1.1");
        assert_eq!(ep.iface.as_deref(), Some("eth0"));
        assert!(ep.ttl.is_none());
    }

    #[test]
    fn parse_endpoint_ipv4_port_with_iface() {
        // pvxs syntax: "224.1.1.1:5076@eth0"
        let ep = parse_endpoint("224.1.1.1:5076@eth0", 9999).unwrap();
        assert_eq!(ep.ip.to_string(), "224.1.1.1");
        assert_eq!(ep.port, 5076);
        assert_eq!(ep.iface.as_deref(), Some("eth0"));
    }

    #[test]
    fn parse_endpoint_ttl_and_iface_together() {
        // pvxs syntax: "<ip>:port,ttl#@iface"
        let ep = parse_endpoint("224.1.1.1:5076,32@eth1", 9999).unwrap();
        assert_eq!(ep.ip.to_string(), "224.1.1.1");
        assert_eq!(ep.port, 5076);
        assert_eq!(ep.ttl, Some(32));
        assert_eq!(ep.iface.as_deref(), Some("eth1"));
    }

    #[test]
    fn parse_endpoint_iface_then_ttl_order() {
        // suffixes accepted in either order
        let ep = parse_endpoint("224.1.1.1@eth0,8", 5076).unwrap();
        assert_eq!(ep.ttl, Some(8));
        assert_eq!(ep.iface.as_deref(), Some("eth0"));
    }

    #[test]
    fn parse_endpoint_rejects_bad_ip() {
        // A name that cannot resolve is an error (the `.invalid` TLD is
        // reserved by RFC 6761 to never resolve, so this is
        // deterministic regardless of the host's DNS).
        assert!(parse_endpoint("no.such.host.invalid", 5076).is_err());
    }

    /// pvxs `mshim` resolves the endpoint body through
    /// `SockEndpoint`/`SockAddr::setAddress` (mshim.cpp:60), so a DNS
    /// hostname like `localhost` is accepted (resolved IPv4-preferred),
    /// not rejected. `localhost:15076` must parse to an IPv4 loopback
    /// address with the explicit port.
    #[test]
    fn parse_endpoint_resolves_hostname() {
        let ep = parse_endpoint("localhost:15076", 5076).expect("localhost resolves");
        assert!(
            ep.ip.is_loopback(),
            "expected IPv4 loopback, got {:?}",
            ep.ip
        );
        assert_eq!(ep.port, 15076);
    }

    #[test]
    fn parse_endpoint_rejects_bad_port() {
        assert!(parse_endpoint("127.0.0.1:notaport", 5076).is_err());
    }

    #[test]
    fn parse_endpoint_rejects_ipv6() {
        // pvxs mshim is IPv4-only (mshim.cpp:56-68).
        assert!(parse_endpoint("::1", 5076).is_err());
        assert!(parse_endpoint("fe80::1", 5076).is_err());
        assert!(parse_endpoint("[::1]:5076", 5076).is_err());
    }

    #[test]
    fn parse_endpoint_rejects_zero_port() {
        // Explicit `:0` endpoint port (mshim.cpp:70-72).
        assert!(parse_endpoint("127.0.0.1:0", 5076).is_err());
        // Zero default port (the `-p 0` fallback) also yields port 0.
        assert!(parse_endpoint("127.0.0.1", 0).is_err());
    }

    #[test]
    fn parse_endpoint_rejects_ttl_out_of_range() {
        assert!(parse_endpoint("224.1.1.1,0", 5076).is_err());
        assert!(parse_endpoint("224.1.1.1,256", 5076).is_err());
    }

    #[test]
    fn parse_endpoint_rejects_bad_ttl() {
        assert!(parse_endpoint("224.1.1.1,abc", 5076).is_err());
    }

    #[test]
    fn parse_endpoint_rejects_empty_iface() {
        assert!(parse_endpoint("224.1.1.1@", 5076).is_err());
    }

    /// Every host is in 224.0.0.1 on every interface, so `here` takes what
    /// leaves by any of them, and a TTL of 0 keeps it on this host.
    #[cfg(target_os = "linux")]
    fn all_hosts(here: &UdpSocket, ttl: u32, iface: &str) -> ForwardTarget {
        ForwardTarget::new(&Endpoint {
            ip: Ipv4Addr::new(224, 0, 0, 1),
            port: here.local_addr().unwrap().port(),
            ttl: Some(ttl),
            iface: Some(iface.to_owned()),
        })
        .unwrap()
    }

    #[cfg(target_os = "linux")]
    fn next(here: &UdpSocket) -> Vec<u8> {
        let mut frame = [0; 16];
        let n = here.recv(&mut frame).unwrap();
        frame[..n].to_vec()
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_group_leaves_by_the_interface_named_or_not_at_all() {
        let here = UdpSocket::bind(("224.0.0.1", 0)).unwrap();
        here.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        for unknown in ["gone0", "192.0.2.7"] {
            all_hosts(&here, 0, unknown).send(b"unknown");
        }
        let lo = all_hosts(&here, 0, "lo");
        lo.send(b"by name");
        assert_eq!(next(&here), b"by name");
        all_hosts(&here, 0, "127.0.0.1").send(b"by address");
        assert_eq!(next(&here), b"by address");

        // The interface has another address since it was looked up `ago`.
        let changed = |ago| {
            let mut egress = lo.egress.lock().unwrap();
            egress.iface_v4 = Some(Ipv4Addr::new(192, 0, 2, 7));
            egress.looked_up = Instant::now() - ago;
        };
        changed(IFACES_KEPT);
        lo.send(b"in time");
        assert_eq!(next(&here), b"in time");
        changed(IFACES_KEPT_IN_OUTAGE);
        lo.send(b"refused");
        lo.egress.lock().unwrap().looked_up =
            epics_base_rs::runtime::time::deadline_from_now(IFACES_KEPT);
        lo.send(b"refused again");
        changed(IFACES_KEPT_IN_OUTAGE);
        lo.send(b"found again");
        assert_eq!(next(&here), b"found again");
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_refused_ttl_alone_still_sends() {
        let here = UdpSocket::bind(("224.0.0.1", 0)).unwrap();
        here.set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let lo = all_hosts(&here, 256, "lo");
        lo.send(b"sent");
        assert!(lo.egress.lock().unwrap().ttl_refused.0);
        assert_eq!(next(&here), b"sent");
    }

    /// pvxs `mshim` clears the SEARCH `Unicast` flag for any destination
    /// `IfaceMap::is_broadcast` recognizes — a host interface's *subnet*
    /// broadcast (e.g. 192.168.1.255), not only the limited broadcast
    /// 255.255.255.255 (mshim.cpp:141, evhelper.cpp:866). The classifier
    /// must therefore consult the host broadcast set, not merely
    /// `Ipv4Addr::is_broadcast()`.
    #[test]
    fn dest_is_unicast_clears_for_subnet_broadcast() {
        let subnet_bcast = Ipv4Addr::new(192, 168, 1, 255);
        let host: HashSet<Ipv4Addr> = std::iter::once(subnet_bcast).collect();

        // Subnet broadcast known to the host map → NOT unicast (the regression).
        assert!(
            !dest_is_unicast(SocketAddr::new(IpAddr::V4(subnet_bcast), 5076), &host),
            "subnet broadcast must clear Unicast"
        );
        // Limited broadcast 255.255.255.255 → NOT unicast (existing case, kept).
        assert!(!dest_is_unicast(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::BROADCAST), 5076),
            &host
        ));
        // Multicast → NOT unicast (existing case).
        assert!(!dest_is_unicast(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(224, 1, 1, 1)), 5076),
            &host
        ));
        // Ordinary unicast not in the host broadcast set → unicast.
        assert!(dest_is_unicast(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 10)), 5076),
            &host
        ));
        // The SAME subnet-broadcast address with an EMPTY host map (the
        // pre-fix `Ipv4Addr::is_broadcast()` behavior) is mislabeled
        // unicast — proves the host set, not a magic constant, drives it.
        assert!(dest_is_unicast(
            SocketAddr::new(IpAddr::V4(subnet_bcast), 5076),
            &HashSet::new()
        ));
    }

    /// End-to-end wire.
    ///
    /// A real SEARCH datagram forwarded to a `-F <subnet-broadcast>`
    /// target must be rebuilt with the wire `Unicast` flag (0x80)
    /// cleared, matching pvxs for `ifmap.is_broadcast(dest)`. The flags
    /// byte is the first payload byte after the 8-byte UDP header and
    /// the 4-byte sequence id (offset 12).
    #[test]
    fn rebuilt_search_to_subnet_broadcast_clears_unicast_flag() {
        use epics_pva_rs::codec::PvaCodec;

        const FLAGS_OFFSET: usize = 12;
        const UNICAST_FLAG: u8 = 0x80;

        let codec = PvaCodec::new();
        // A client SEARCH that announced itself unicast (flag set).
        let frame = codec.build_search(1, 7, "MY:PV", [10, 1, 2, 3], 5076, /*unicast=*/ true);
        let msgs = ForwardableDatagram::decode_all(&frame);
        assert_eq!(msgs.len(), 1, "one SEARCH message decoded");

        let subnet_bcast = Ipv4Addr::new(192, 168, 1, 255);
        let host: HashSet<Ipv4Addr> = std::iter::once(subnet_bcast).collect();
        let source: SocketAddr = "10.1.2.3:1111".parse().unwrap();

        // Forwarded to the subnet broadcast → Unicast cleared.
        let bcast_dest = SocketAddr::new(IpAddr::V4(subnet_bcast), 5076);
        let bcast_frame = msgs[0].rebuild_for(dest_is_unicast(bcast_dest, &host), source);
        assert_eq!(
            bcast_frame[FLAGS_OFFSET] & UNICAST_FLAG,
            0,
            "Unicast must be cleared for a SEARCH forwarded to a subnet broadcast"
        );

        // Contrast: an ordinary unicast dest keeps the flag set.
        let uni_dest = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 10)), 5076);
        let uni_frame = msgs[0].rebuild_for(dest_is_unicast(uni_dest, &host), source);
        assert_eq!(
            uni_frame[FLAGS_OFFSET] & UNICAST_FLAG,
            UNICAST_FLAG,
            "Unicast must be set for a SEARCH forwarded to an ordinary unicast dest"
        );
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
