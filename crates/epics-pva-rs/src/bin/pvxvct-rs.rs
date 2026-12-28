//! `pvxvct-rs` — PV Access Virtual Cable Tester. Mirrors pvxs
//! `tools/pvxvct.cpp`.
//!
//! Listens on the UDP broadcast port for SEARCH (client → server) and
//! BEACON (server → client) frames, decodes the headers + key
//! metadata, and prints to stdout. Useful for diagnosing network
//! configuration issues — replicates `pvxvct` at the operationally
//! relevant level (decoded frames, no raw hex dump).
//!
//! ```text
//! pvxvct-rs                       # listen for both SEARCH and BEACON
//! pvxvct-rs -C                    # only SEARCH
//! pvxvct-rs -S                    # only BEACON
//! pvxvct-rs -H 10.0.0.0/24        # filter by source subnet (repeatable)
//! pvxvct-rs -P somePv             # filter SEARCH by PV name (repeatable)
//! pvxvct-rs -B 192.168.1.5:5076   # bind a specific interface (repeatable)
//! pvxvct-rs -B 224.0.0.1@10.0.0.2 # join a multicast group on an iface
//! ```

use std::io::Cursor;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::sync::Arc;
use std::time::SystemTime;

use clap::Parser;

use epics_libcom_rs::runtime::stdio::stdout_bytes_or_exit;
use epics_pva_rs::config::{Endpoint, IfaceMap};
use epics_pva_rs::decode::{Frame, try_parse_frame};
use epics_pva_rs::proto::{Command, ReadExt, decode_size_nonnull, decode_string, ip_from_bytes};

#[derive(Parser)]
#[command(
    name = "pvxvct-rs",
    about = "PVA Virtual Cable Tester",
    disable_version_flag = true
)]
struct Args {
    /// Print version information (pvxs `version_information`, tools
    /// `case 'V'`) and exit. Routed through `cli::version_information`
    /// so every PVA CLI reports the same library + protocol stack
    /// instead of clap's crate-only `<binary> <version>`. Distinct
    /// from `-v` (raise the sniffer logger to Debug).
    #[arg(short = 'V', long = "version")]
    version: bool,

    /// Show only client SEARCH packets.
    #[arg(short = 'C', conflicts_with = "server_only")]
    client_only: bool,

    /// Show only server BEACON packets.
    #[arg(short = 'S', conflicts_with = "client_only")]
    server_only: bool,

    /// Filter by source host. Accepts a hostname/IP, optionally with a
    /// CIDR prefix (`10.0.0.0/24`) or dotted netmask
    /// (`10.0.0.0/255.255.255.0`). Repeatable; entries OR-combined.
    /// pvxs `tools/pvxvct.cpp:36-78` (`parsePeer`) parses exactly these
    /// forms and matches `(peer & mask) == addr`.
    #[arg(short = 'H', long = "host")]
    hosts: Vec<String>,

    /// Filter SEARCH frames by PV name. Repeatable; a frame is shown if any
    /// of its names matches any `-P` value. pvxs `pvxvct` parity (commit
    /// bb53bb8 "fix pvxvct: actually apply PV name and host/network filters").
    #[arg(short = 'P', long = "pv")]
    pvnames: Vec<String>,

    /// Listen on the given interface(s). Repeatable; one listener per
    /// bind. Form `host[:port]` for a unicast/wildcard interface, or
    /// `mcast[:port][,ttl][@iface]` to join a multicast group; the port may
    /// also come last, `mcast[,ttl][@iface][:port]`. pvxs
    /// `tools/pvxvct.cpp:152-153,171-173,235-241` accepts repeated `-B`
    /// and binds `0.0.0.0:5076` only when none is given. The socket is
    /// always the shared wildcard collector for the port (pvxs `UDPManager`,
    /// `src/udp_collector.cpp:140-151`); the destination address selects
    /// which datagrams this listener is shown — it is never bound directly.
    #[arg(short = 'B', long = "bind")]
    binds: Vec<String>,

    /// Verbose: log bind endpoints and active filters to stderr. pvxs
    /// `tools/pvxvct.cpp:144-145,172` raises the `pvxvct` logger to
    /// Debug under `-v`; the decoded SEARCH/BEACON lines print
    /// regardless.
    #[arg(short = 'v')]
    verbose: bool,

    /// UDP port to bind (Rust-only explicit override). pvxs `pvxvct`
    /// has no `-p` and hard-codes 5076; this defaults to that same
    /// literal when unset and is only used as the default for the
    /// implicit wildcard bind and `-B` endpoints that omit `:port`.
    /// `EPICS_PVA_BROADCAST_PORT` is deliberately not consulted here, so
    /// an unrelated PVA env setting cannot move the cable tester off 5076.
    #[arg(short = 'p', long = "port")]
    port: Option<u16>,
}

/// A parsed `-H` source filter: an address and netmask, both as
/// host-order `u32`, with `addr` already masked. Matching mirrors pvxs
/// `opts.allowPeer` (`tools/pvxvct.cpp:115-126`): `(peer & mask) == addr`,
/// and any non-IPv4 peer is rejected when a filter is present.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct PeerFilter {
    addr: u32,
    mask: u32,
}

/// A parsed `-B` bind endpoint. `iface` is the multicast join
/// interface (none lets the kernel choose); it is ignored for
/// unicast/wildcard binds.
#[derive(Clone, Debug, PartialEq, Eq)]
struct BindEndpoint {
    addr: Ipv4Addr,
    port: u16,
    /// As pvxs `SockEndpoint` holds it: an interface name.
    iface: Option<String>,
}

/// The frame-display filters shared by every listener task.
struct Filters {
    client_only: bool,
    server_only: bool,
    peers: Vec<PeerFilter>,
    pvnames: Vec<String>,
}

impl Filters {
    /// pvxs `allowPeer` (`tools/pvxvct.cpp:115-126`): no filters → allow
    /// all; otherwise the peer must be IPv4 and match one stored
    /// `(addr, mask)` pair. A non-IPv4 peer is dropped when any filter
    /// is set (pvxs `peer.family()!=AF_INET → return false`).
    fn allow_peer(&self, ip: IpAddr) -> bool {
        if self.peers.is_empty() {
            return true;
        }
        match ip {
            IpAddr::V4(v4) => {
                let p = u32::from(v4);
                self.peers.iter().any(|f| (p & f.mask) == f.addr)
            }
            IpAddr::V6(_) => false,
        }
    }
}

/// pvxs `searchCB` PV-name gate (`tools/pvxvct.cpp:201-214`): with no
/// `-P` filter, show every SEARCH; with a filter, show only when some
/// frame name matches. A zero-name discovery SEARCH therefore yields
/// `false` (no name can match) and is hidden — it does NOT bypass the
/// filter. This is the structural rule, not a special case for the
/// empty-name frame.
fn pv_filter_allows(pvnames: &[String], names: &[String]) -> bool {
    if pvnames.is_empty() {
        return true;
    }
    names.iter().any(|n| pvnames.iter().any(|p| p == n))
}

/// The default UDP port for binds: used for the implicit no-`-B`
/// wildcard listener and for any `-B` endpoint that omits `:port`.
///
/// pvxs `pvxvct` hard-codes the well-known PVA UDP port 5076 for both:
/// `-B optarg` builds `SockEndpoint(optarg, 5076)` and the implicit bind
/// is `SockAddr::any(AF_INET, 5076)` (`tools/pvxvct.cpp:155,172`). It has
/// no `-p` option and never reads `EPICS_PVA_BROADCAST_PORT`. Consulting
/// that variable would let an unrelated PVA env setting silently move the
/// cable tester off 5076, so a diagnostic command copied between the C
/// and Rust tools could miss the same SEARCH/BEACON traffic. The default
/// is therefore the literal 5076; the Rust-only `-p` (`port_arg`) is the
/// only override, and it is always explicit, never env-driven.
fn default_bind_port(port_arg: Option<u16>) -> u16 {
    port_arg.unwrap_or(5076)
}

/// Parse a `-H` value (`host[/bits | /dotted.mask]`) into a
/// [`PeerFilter`]. Mirrors pvxs `parsePeer` (`tools/pvxvct.cpp:36-78`):
/// no mask → exact host match (`INADDR_BROADCAST`); `/N` → high-N-bits
/// mask; `/a.b.c.d` → dotted mask. The address is masked at parse time
/// so `1.2.3.4/24` becomes `1.2.3.0/24`.
fn parse_peer(spec: &str) -> Result<PeerFilter, String> {
    let (host, mask_spec) = match spec.split_once('/') {
        Some((h, m)) => (h, Some(m)),
        None => (spec, None),
    };
    let addr = epics_pva_rs::cli::resolve_host_ipv4(host)?;
    let mask: u32 = match mask_spec {
        // pvxs default: INADDR_BROADCAST (all ones) → exact match.
        None => 0xffff_ffff,
        Some(m) if m.contains('.') => {
            let mv4: Ipv4Addr = m
                .parse()
                .map_err(|_| format!("invalid netmask {m:?} in -H {spec:?}"))?;
            u32::from(mv4)
        }
        Some(m) => {
            let nbit: u32 = m
                .parse()
                .map_err(|_| format!("invalid prefix length {m:?} in -H {spec:?}"))?;
            if nbit > 32 {
                return Err(format!("prefix length out of range in -H {spec:?}: {nbit}"));
            }
            // `0xffffffff << 32` panics in Rust (C leaves it UB); pvxs
            // computes the same value, so special-case /0 → match all.
            if nbit == 0 {
                0
            } else {
                0xffff_ffffu32 << (32 - nbit)
            }
        }
    };
    Ok(PeerFilter {
        addr: u32::from(addr) & mask,
        mask,
    })
}

/// Parse a `-B` value into a [`BindEndpoint`]. Grammar mirrors pvxs
/// `SockEndpoint` (`tools/pvxvct.cpp:152-153`): `addr[:port][,ttl][@iface]`,
/// and also takes the port last. The `ttl` is accepted for grammar
/// compatibility but does not affect a pure listener, so it is validated and
/// discarded. An `@iface` nobody has is warned about.
fn parse_bind(spec: &str, default_port: u16) -> Result<BindEndpoint, String> {
    let (spec, default_port) = match spec.rsplit_once(':') {
        Some((head, tail)) if head.contains([',', '@']) => match tail.parse() {
            Ok(port) => (head, port),
            Err(_) => (spec, default_port),
        },
        _ => (spec, default_port),
    };
    let ep = Endpoint::parse(spec, default_port)?;
    let IpAddr::V4(addr) = ep.addr.ip() else {
        return Err(format!("no IPv4 address for {spec:?}"));
    };
    Ok(BindEndpoint {
        addr,
        port: ep.addr.port(),
        iface: ep.iface,
    })
}

impl BindEndpoint {
    /// The interface a group is joined on, by name; `0.0.0.0` is the one the
    /// system picks.
    fn joined_on<'a>(&'a self, ifmap: &'a IfaceMap) -> &'a str {
        let of = |iface: &'a String| match iface.parse() {
            Ok(ip) => ifmap.name_of(ip),
            Err(_) => Some(iface.as_str()),
        };
        self.iface.as_ref().and_then(of).unwrap_or("0.0.0.0")
    }

    /// The collector destination this `-B` requests. pvxvct never binds the
    /// destination address itself: it hands the address to the process's
    /// wildcard collector (`udp_collector::UdpManager`), which binds
    /// `0.0.0.0:port` and fans datagrams out by their original destination. This is
    /// pvxs's rule — "Always bind to wildcard to receive all
    /// uni/broad/multicast" (`src/udp_collector.cpp:140-151`) — so a
    /// broadcast or specific-interface `-B` is received portably instead of
    /// failing to bind a broadcast address (not portable) or silently
    /// missing broadcast traffic on a unicast bind. A multicast endpoint
    /// passes its `@iface` through for the group join; a unicast or
    /// broadcast endpoint carries none — the wildcard bind already receives it.
    fn to_endpoint(&self) -> Endpoint {
        let multicast = self.addr.is_multicast();
        Endpoint {
            addr: SocketAddr::new(IpAddr::V4(self.addr), self.port),
            ttl: -1,
            iface: self.iface.clone().filter(|_| multicast),
            scoped: false,
        }
    }
}

fn fmt_time(now: SystemTime) -> String {
    let t = now
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap_or_default();
    // Cheap formatter: "Tssss.uuuuuu" — fine for a debug tool.
    format!("T{}.{:06}", t.as_secs(), t.subsec_micros())
}

fn fmt_guid(g: &[u8]) -> String {
    let mut s = String::with_capacity(24);
    for b in g {
        use std::fmt::Write;
        write!(&mut s, "{b:02X}").unwrap();
    }
    s
}

/// What is shown of a SEARCH.
#[derive(Debug, PartialEq, Eq)]
struct SearchText {
    seq: u32,
    reply: SocketAddr,
    names: Vec<String>,
}

/// `None` for a frame that ends before what its counts announce, which pvxs
/// drops too (`src/udp_collector.cpp:414-462`): a count alone is no reason to
/// go on reading.
fn decode_search(frame: &Frame) -> Option<SearchText> {
    let order = frame.order();
    let mut cur = frame.cursor();
    let seq = cur.get_u32(order).ok()?;
    cur.get_bytes(4).ok()?; // flags, reserved
    let reply_ip = get_ip(&mut cur)?;
    let reply_port = cur.get_u16(order).ok()?;
    for _ in 0..decode_size_nonnull(&mut cur, order, "search protocol count").ok()? {
        decode_string(&mut cur, order).ok()??;
    }
    let mut names = Vec::new();
    for _ in 0..cur.get_u16(order).ok()? {
        cur.get_u32(order).ok()?; // channel ID
        names.push(decode_string(&mut cur, order).ok()??);
    }
    Some(SearchText {
        seq,
        reply: SocketAddr::new(reply_ip, reply_port),
        names,
    })
}

/// What is shown of a BEACON.
#[derive(Debug, PartialEq, Eq)]
struct BeaconText {
    guid: Vec<u8>,
    server: SocketAddr,
    proto: String,
}

fn decode_beacon(frame: &Frame) -> Option<BeaconText> {
    let order = frame.order();
    let mut cur = frame.cursor();
    let guid = cur.get_bytes(12).ok()?;
    cur.get_bytes(4).ok()?; // flags, sequence, change count
    let server_ip = get_ip(&mut cur)?;
    let server_port = cur.get_u16(order).ok()?;
    let proto = decode_string(&mut cur, order).ok()?;
    Some(BeaconText {
        guid,
        server: SocketAddr::new(server_ip, server_port),
        proto: proto.unwrap_or_else(|| "tcp".into()),
    })
}

/// The next 16 bytes as an address, `0.0.0.0` for one that is none.
fn get_ip(cur: &mut Cursor<&[u8]>) -> Option<IpAddr> {
    let mut bytes = [0u8; 16];
    bytes.copy_from_slice(&cur.get_bytes(16).ok()?);
    Some(ip_from_bytes(&bytes).unwrap_or(IpAddr::V4(Ipv4Addr::UNSPECIFIED)))
}

/// Decode and print a SEARCH or BEACON the collector delivered for one `-B`
/// destination, applying the shared display filters, as pvxvct's
/// `searchCB`/`beaconCB` (`tools/pvxvct.cpp:186-241`).
fn show(bytes: &[u8], peer: SocketAddr, filters: &Filters) {
    if !filters.allow_peer(peer.ip()) {
        return;
    }
    let Ok(Some((frame, _consumed))) = try_parse_frame(bytes) else {
        return;
    };
    match Command::from_code(frame.header.command) {
        Some(Command::Beacon) if !filters.client_only => {
            let Some(beacon) = decode_beacon(&frame) else {
                return;
            };
            let server_ip = if beacon.server.ip().is_unspecified() {
                peer.ip()
            } else {
                beacon.server.ip()
            };
            let line = format!(
                "{} BEACON   peer={peer:21} server={server_ip}:{} proto={} guid={}\n",
                fmt_time(SystemTime::now()),
                beacon.server.port(),
                beacon.proto,
                fmt_guid(&beacon.guid)
            );
            stdout_bytes_or_exit(line.as_bytes());
        }
        Some(Command::Search) if !filters.server_only => {
            let Some(search) = decode_search(&frame) else {
                return;
            };
            // `-P` gate (pvxs `searchCB`): a zero-name discovery
            // SEARCH is hidden when a filter is set, since no name
            // can match — see `pv_filter_allows`.
            if !pv_filter_allows(&filters.pvnames, &search.names) {
                return;
            }
            let line = format!(
                "{} SEARCH   peer={peer:21} seq={} reply={}:{} pvs={:?}\n",
                fmt_time(SystemTime::now()),
                search.seq,
                search.reply.ip(),
                search.reply.port(),
                search.names
            );
            stdout_bytes_or_exit(line.as_bytes());
        }
        _ => {}
    }
}

fn main() {
    // pvxs's pvxvct returns 1 from its bad-option arm (`tools/pvxvct.cpp`);
    // `Args::parse()` would exit with clap's 2.
    let args: Args =
        epics_pva_rs::cli::parse_or_exit_styled(epics_pva_rs::cli::UsageErrorStyle::Pvxs);

    // pvxs `-V` prints version_information and exits before binding any
    // sniffer socket (pvxvct `case 'V'`).
    if args.version {
        epics_libcom_rs::epics_print!("{}", epics_pva_rs::cli::version_information());
        return;
    }

    // pvxs `logger_config_env()` (`tools/pvxvct.cpp:176`); pvxvct has no `-d`.
    epics_pva_rs::log::install_cli_logging(false);

    let default_port = default_bind_port(args.port);

    let peers = match args
        .hosts
        .iter()
        .map(|h| parse_peer(h))
        .collect::<Result<Vec<_>, _>>()
    {
        Ok(p) => p,
        Err(e) => {
            epics_pva_rs::cli::usage_error(format_args!("pvxvct-rs: {e}"));
        }
    };

    // pvxs binds `0.0.0.0:<port>` only when no `-B` is given
    // (`tools/pvxvct.cpp:171-173`).
    let bind_specs: Vec<String> = if args.binds.is_empty() {
        vec!["0.0.0.0".to_string()]
    } else {
        args.binds.clone()
    };
    let endpoints = match bind_specs
        .iter()
        .map(|b| parse_bind(b, default_port))
        .collect::<Result<Vec<_>, _>>()
    {
        Ok(e) => e,
        Err(e) => {
            epics_pva_rs::cli::usage_error(format_args!("pvxvct-rs: {e}"));
        }
    };

    let filters = Arc::new(Filters {
        client_only: args.client_only,
        server_only: args.server_only,
        peers,
        pvnames: args.pvnames,
    });

    if args.verbose {
        for f in &filters.peers {
            epics_libcom_rs::stderr_println!(
                "pvxvct-rs: peer filter {}/{}",
                Ipv4Addr::from(f.addr),
                Ipv4Addr::from(f.mask)
            );
        }
        for p in &filters.pvnames {
            epics_libcom_rs::stderr_println!("pvxvct-rs: pv filter {p:?}");
        }
    }

    sniff(endpoints, &filters);
}

/// Listen on every `-B` endpoint and print what arrives, pvxvct's one
/// search and one beacon listener per endpoint (`tools/pvxvct.cpp:235-241`),
/// each on the process's wildcard collector for its port, which hands it the
/// datagrams sent to that endpoint's address.
fn sniff(endpoints: Vec<BindEndpoint>, filters: &Arc<Filters>) {
    use epics_pva_rs::udp_collector::{Dests, Family, Group, UdpManager};
    let manager = UdpManager::instance(true);
    let ifmap = IfaceMap::current();
    let mut readers = Vec::new();
    let mut held = Vec::new();
    for ep in endpoints {
        let dest = ep.to_endpoint();
        let dests = if ep.addr.is_unspecified() {
            Dests::Any
        } else {
            Dests::Only(vec![IpAddr::V4(ep.addr)])
        };
        let joins: Vec<Group> = ep
            .addr
            .is_multicast()
            .then(|| Group::V4 {
                group: ep.addr,
                iface: dest.mcast_iface_v4(&ifmap).unwrap_or(Ipv4Addr::UNSPECIFIED),
            })
            .into_iter()
            .collect();
        let refused = |e: std::io::Error| -> ! {
            epics_libcom_rs::stderr_println!("pvxvct-rs: bind {}:{}: {e}", ep.addr, ep.port);
            std::process::exit(1)
        };
        if !filters.server_only {
            let mut searches = manager
                .on_search(Family::V4, ep.port, dests.clone(), &joins)
                .unwrap_or_else(|e| refused(e));
            let filters = Arc::clone(filters);
            readers.push(std::thread::spawn(move || {
                while let Some(search) = searches.blocking_recv() {
                    show(&search.frame, search.src, &filters);
                }
            }));
        }
        if !filters.client_only {
            let (tx, mut beacons) = epics_base_rs::runtime::sync::mpsc::channel(256);
            held.push(
                manager
                    .on_beacon(Family::V4, ep.port, dests, &joins, tx)
                    .unwrap_or_else(|e| refused(e)),
            );
            let filters = Arc::clone(filters);
            readers.push(std::thread::spawn(move || {
                while let Some(beacon) = beacons.blocking_recv() {
                    show(&beacon.bytes, beacon.from, &filters);
                }
            }));
        }
        if ep.addr.is_multicast() {
            epics_libcom_rs::stderr_println!(
                "pvxvct-rs: listening on {}:{} (multicast, iface {})",
                ep.addr,
                ep.port,
                ep.joined_on(&ifmap)
            );
        } else {
            epics_libcom_rs::stderr_println!("pvxvct-rs: listening on {}:{}", ep.addr, ep.port);
        }
    }
    for reader in readers {
        let _ = reader.join();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_pva_rs::proto::{ByteOrder, PvaHeader};

    #[test]
    fn a_stamp_s_seconds_and_microseconds_are_of_one_clock_reading() {
        let at =
            |micros| fmt_time(SystemTime::UNIX_EPOCH + std::time::Duration::from_micros(micros));
        assert_eq!(at(1_700_000_000_999_999), "T1700000000.999999");
        assert_eq!(at(1_700_000_001_000_000), "T1700000001.000000");
    }

    /// `-H` with no mask is an exact-host match (pvxs default
    /// `INADDR_BROADCAST`).
    #[test]
    fn parse_peer_exact_host() {
        let f = parse_peer("192.168.1.5").unwrap();
        assert_eq!(f.mask, 0xffff_ffff);
        assert_eq!(f.addr, u32::from(Ipv4Addr::new(192, 168, 1, 5)));
    }

    /// `/N` masks the high N bits and the address is masked at parse
    /// time: `1.2.3.4/24` == `1.2.3.0/24`.
    #[test]
    fn parse_peer_cidr_masks_address() {
        let f = parse_peer("1.2.3.4/24").unwrap();
        assert_eq!(f.mask, 0xffff_ff00);
        assert_eq!(f.addr, u32::from(Ipv4Addr::new(1, 2, 3, 0)));
    }

    /// A dotted netmask is equivalent to the matching prefix length.
    #[test]
    fn parse_peer_dotted_netmask() {
        let cidr = parse_peer("10.0.0.0/16").unwrap();
        let dotted = parse_peer("10.0.0.0/255.255.0.0").unwrap();
        assert_eq!(cidr, dotted);
    }

    /// `/0` matches everything and must not panic on the `<< 32` edge.
    #[test]
    fn parse_peer_zero_prefix_matches_all() {
        let f = parse_peer("0.0.0.0/0").unwrap();
        assert_eq!(f.mask, 0);
        assert_eq!(f.addr, 0);
    }

    #[test]
    fn parse_peer_rejects_bad_prefix() {
        assert!(parse_peer("10.0.0.0/33").is_err());
        assert!(parse_peer("10.0.0.0/abc").is_err());
    }

    /// `allow_peer` mirrors pvxs masked matching, and drops non-IPv4
    /// peers only when a filter is present.
    #[test]
    fn allow_peer_subnet_match() {
        let filters = Filters {
            client_only: false,
            server_only: false,
            peers: vec![parse_peer("10.0.0.0/24").unwrap()],
            pvnames: vec![],
        };
        assert!(filters.allow_peer("10.0.0.42".parse().unwrap()));
        assert!(!filters.allow_peer("10.0.1.42".parse().unwrap()));
        // IPv6 peer is rejected when an IPv4 filter is set.
        assert!(!filters.allow_peer("::1".parse().unwrap()));

        // No filter → allow everything, including IPv6.
        let open = Filters {
            client_only: false,
            server_only: false,
            peers: vec![],
            pvnames: vec![],
        };
        assert!(open.allow_peer("10.0.1.42".parse().unwrap()));
        assert!(open.allow_peer("::1".parse().unwrap()));
    }

    /// The `-P` gate hides zero-name discovery SEARCH frames when a
    /// filter is active — the core finding-19 correctness fix.
    #[test]
    fn pv_filter_hides_zero_name_discovery_when_set() {
        // No filter → show everything, including the discovery frame.
        assert!(pv_filter_allows(&[], &[]));
        assert!(pv_filter_allows(&[], &["any".to_string()]));

        let filter = vec!["wanted".to_string()];
        // Matching name shows.
        assert!(pv_filter_allows(&filter, &["wanted".to_string()]));
        assert!(pv_filter_allows(
            &filter,
            &["other".to_string(), "wanted".to_string()]
        ));
        // Non-matching name hidden.
        assert!(!pv_filter_allows(&filter, &["other".to_string()]));
        // Zero-name discovery SEARCH hidden (was wrongly shown before).
        assert!(!pv_filter_allows(&filter, &[]));
    }

    #[test]
    fn parse_bind_unicast_default_port() {
        let ep = parse_bind("192.168.1.5", 5076).unwrap();
        assert_eq!(ep.addr, Ipv4Addr::new(192, 168, 1, 5));
        assert_eq!(ep.port, 5076);
        assert_eq!(ep.iface, None);
    }

    #[test]
    fn parse_bind_explicit_port() {
        let ep = parse_bind("0.0.0.0:5077", 5076).unwrap();
        assert_eq!(ep.addr, Ipv4Addr::UNSPECIFIED);
        assert_eq!(ep.port, 5077);
    }

    /// Multicast form `mcast,ttl@iface:port` parses all segments; the
    /// ttl is validated and discarded (a listener ignores it). The printed
    /// interface is the one joined on: that of an address, `0.0.0.0` for one
    /// that nobody holds.
    #[cfg(target_os = "linux")]
    #[test]
    fn parse_bind_multicast_full_form() {
        let ep = parse_bind("224.0.1.1,5@127.0.0.1:5078", 5076).unwrap();
        assert_eq!(ep.addr, Ipv4Addr::new(224, 0, 1, 1));
        assert!(ep.addr.is_multicast());
        assert_eq!(ep.port, 5078);
        let ifmap = IfaceMap::current();
        assert_eq!(ep.joined_on(&ifmap), "lo");
        for (spec, on) in [
            ("224.0.1.1@lo", "lo"),
            ("224.0.1.1@nosuch", "nosuch"),
            ("224.0.1.1@192.0.2.77", "0.0.0.0"),
            ("224.0.1.1@0.0.0.0", "0.0.0.0"),
            ("224.0.1.1", "0.0.0.0"),
        ] {
            let ep = parse_bind(spec, 5076).unwrap();
            assert_eq!(ep.joined_on(&ifmap), on, "{spec}");
        }
    }

    /// The order pvxvct takes the parts in, with and without each modifier.
    #[cfg(target_os = "linux")]
    #[test]
    fn parse_bind_multicast_port_before_its_modifiers() {
        for (spec, iface) in [
            ("224.0.0.128:45999,1@127.0.0.1", Some("127.0.0.1")),
            ("224.0.0.128:45999@lo", Some("lo")),
            ("224.0.0.128:45999,1", None),
        ] {
            let ep = parse_bind(spec, 5076).unwrap();
            assert_eq!(ep.addr, Ipv4Addr::new(224, 0, 0, 128), "{spec}");
            assert_eq!((ep.port, ep.iface.as_deref()), (45999, iface), "{spec}");
        }
    }

    #[test]
    fn parse_bind_rejects_bad_ttl() {
        assert!(parse_bind("224.0.1.1,abc", 5076).is_err());
        assert!(parse_bind("224.0.1.1:5078,abc", 5076).is_err());
    }

    /// The multicast `@iface` suffix takes an interface name as given.
    #[test]
    fn parse_bind_iface_accepts_interface_name() {
        let ep = parse_bind("224.0.1.1@lo", 5076).unwrap();
        assert_eq!(ep.addr, Ipv4Addr::new(224, 0, 1, 1));
        assert_eq!(ep.iface.as_deref(), Some("lo"));
    }

    fn frame(command: Command, payload: Vec<u8>) -> Frame {
        let header = PvaHeader::application(
            false,
            ByteOrder::Little,
            command.code(),
            payload.len() as u32,
        );
        Frame {
            header,
            payload: payload.into(),
        }
    }

    /// A SEARCH with one protocol and one name, under announced counts.
    fn search(protocols: &[u8], names: u16) -> Frame {
        let mut p = vec![7, 0, 0, 0, 0x81, 0, 0, 0];
        p.extend([0; 10]);
        p.extend([0xff, 0xff, 127, 0, 0, 1]);
        p.extend(9u16.to_le_bytes());
        p.extend(protocols);
        p.extend(b"\x03tcp");
        p.extend(names.to_le_bytes());
        p.extend([1, 0, 0, 0]);
        p.extend(b"\x04A:PV");
        frame(Command::Search, p)
    }

    #[test]
    fn a_search_shorter_than_its_counts_is_not_shown() {
        let shown = SearchText {
            seq: 7,
            reply: "127.0.0.1:9".parse().unwrap(),
            names: vec!["A:PV".into()],
        };
        assert_eq!(decode_search(&search(&[1], 1)), Some(shown));
        assert_eq!(decode_search(&search(&[1], 2)), None);
        assert_eq!(decode_search(&search(&[1], u16::MAX)), None);
        assert_eq!(decode_search(&search(&[2], 1)), None);
        let all = [0xfe, 0xff, 0xff, 0xff, 0xff];
        assert_eq!(decode_search(&search(&all, 1)), None);
    }

    #[test]
    fn a_beacon_shorter_than_its_fields_is_not_shown() {
        let mut p = vec![0x11; 12];
        p.extend([0; 4 + 10]);
        p.extend([0xff, 0xff, 127, 0, 0, 1]);
        p.extend(5075u16.to_le_bytes());
        p.extend(b"\x03tcp");
        let cut = p[..p.len() - 1].to_vec();
        let shown = BeaconText {
            guid: vec![0x11; 12],
            server: "127.0.0.1:5075".parse().unwrap(),
            proto: "tcp".into(),
        };
        assert_eq!(decode_beacon(&frame(Command::Beacon, p)), Some(shown));
        assert_eq!(decode_beacon(&frame(Command::Beacon, cut)), None);
    }

    /// The bind default is the literal 5076 (pvxs `pvxvct` hard-codes it,
    /// `tools/pvxvct.cpp:155,172`), and `EPICS_PVA_BROADCAST_PORT` must
    /// NOT change it — pvxvct has no env-driven default. `-p` (the
    /// `Some(..)` arm) is the only override.
    fn bind_port_is(broadcast_port: Option<&str>, flag: Option<u16>, want: u16) {
        if own_process::rerun_with_env(&[("EPICS_PVA_BROADCAST_PORT", broadcast_port)]) {
            return;
        }
        assert_eq!(
            default_bind_port(flag),
            want,
            "EPICS_PVA_BROADCAST_PORT={broadcast_port:?} -p {flag:?}"
        );
    }

    #[test]
    fn default_bind_port_without_the_env_is_5076() {
        bind_port_is(None, None, 5076);
    }

    /// pvxs listens on 5076 regardless; the old code bound port 0.
    #[test]
    fn default_bind_port_ignores_a_zero_broadcast_port_env() {
        bind_port_is(Some("0"), None, 5076);
    }

    /// The regression the fix closes: 5099 moved the default off 5076.
    #[test]
    fn default_bind_port_ignores_broadcast_port_env() {
        bind_port_is(Some("5099"), None, 5076);
    }

    #[test]
    fn bind_port_flag_overrides_with_the_env_set() {
        bind_port_is(Some("5099"), Some(5099), 5099);
    }

    /// With the env-free default, `-B 0.0.0.0` (no `:port`) binds 5076
    /// while `-B 0.0.0.0:5099` still honours its explicit per-endpoint
    /// port — the two pvxs-parity boundaries the finding calls out.
    #[test]
    fn parse_bind_uses_env_free_default_but_honours_explicit_port() {
        let dflt = default_bind_port(None);
        assert_eq!(parse_bind("0.0.0.0", dflt).unwrap().port, 5076);
        assert_eq!(parse_bind("0.0.0.0:5099", dflt).unwrap().port, 5099);
    }

    /// Each `-B` is handed to the shared wildcard collector as a
    /// *destination*, never bound directly: `to_endpoint` preserves the
    /// address + port and passes a multicast `@iface` through (as a literal
    /// IPv4 the collector round-trips), while a unicast or broadcast
    /// endpoint carries no interface — the wildcard bind already receives it.
    /// This is the structural change behind the pvxs `UDPManager` parity
    /// (`src/udp_collector.cpp:140-151`): a broadcast `-B` no longer fails to
    /// bind its broadcast address, and a unicast `-B` no longer misses
    /// broadcast traffic.
    #[test]
    fn bind_endpoint_maps_to_collector_destination() {
        // Broadcast destination: the collector dest is the broadcast
        // address + port, with no join interface.
        let bcast = parse_bind("255.255.255.255:5076", 5076).unwrap();
        let dest = bcast.to_endpoint();
        assert_eq!(dest.addr, "255.255.255.255:5076".parse().unwrap());
        assert_eq!(dest.iface, None);

        // Unicast interface destination: address preserved, still no join.
        let uni = parse_bind("192.168.1.5", 5076).unwrap();
        let dest = uni.to_endpoint();
        assert_eq!(dest.addr, "192.168.1.5:5076".parse().unwrap());
        assert_eq!(dest.iface, None);

        // Multicast with `@iface`: the iface is passed to the collector for
        // the group join.
        let mcast = parse_bind("224.0.1.1@eth9:5078", 5076).unwrap();
        let dest = mcast.to_endpoint();
        assert_eq!(dest.addr, "224.0.1.1:5078".parse().unwrap());
        assert_eq!(dest.iface.as_deref(), Some("eth9"));
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
