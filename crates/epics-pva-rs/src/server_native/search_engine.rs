//! The socket-free half of the UDP SEARCH path.
//!
//! Where [`super::search`] owns one SEARCH *message* — parse, name match,
//! response framing — this module owns one UDP *datagram*: the chained-message
//! drain, the ORIGIN_TAG forward decision, the reply-destination resolution,
//! and the source filter that decides whether a datagram is looked at at all.
//! It decides *what* to send and returns it as a `SearchReply` list; the
//! caller owns the sockets and performs the sends.
//!
//! **Why it is its own module.** `aa1af842` already made
//! `process_search_datagram` socket-free, but left it inside
//! `super::udp`, which is gated out of RTEMS (`mod.rs`) because of the
//! `tokio::net` / `socket2` stack around it. A blocking RTEMS
//! driver could therefore not reach the decode even though the decode itself
//! needs no reactor. Lifting it here — un-gated, exactly as the SEARCH
//! protocol was lifted into [`super::search`] (`4da1e04a`) and the accept loop
//! into `super::accept` (`4c75e766`) — is a move, not a copy: a copy would
//! re-open the whole family of SEARCH-parity bugs on a second code path.
//! `super::udp` re-exports every name below, so its own call sites and tests
//! are unchanged and keep exercising this code.
//!
//! Nothing here names a socket type, a runtime, or an address enumerator.

use std::io::{self, Cursor};
#[cfg(target_os = "linux")]
use std::net::SocketAddrV4;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};
use std::sync::Arc;

use tracing::debug;

#[cfg(not(epics_embedded_target))]
use crate::codec::PvaCodec;
use crate::config::Endpoint;
use crate::proto::PvaHeader;
#[cfg(not(epics_embedded_target))]
use crate::proto::{ByteOrder, ip_to_bytes};

use super::search::{Claims, SearchRequest, build_search_response_proto, parse_search_request};
use crate::udp_collector::{Dests, Family, Group, SearchListener, UdpManager};
use epics_base_rs::runtime::task::Reactor;
/// Generate a 12-byte server GUID from the platform's entropy source.
///
/// pvxs `Server::Pvt::randomGUID` parity (commit ca594f40 "server: randomize
/// UUID"): two servers started at the same nanosecond on different machines
/// must get distinct GUIDs, and a client must not be able to predict one from
/// start time + PID.
///
/// # There is no fallback, on purpose
///
/// This used to derive the GUID from `SystemTime::now()` + `process::id()`
/// when the entropy source was unavailable. That is worse than an error,
/// because **every consumer of a GUID collision degrades silently**:
///
/// * pvxs `src/client.cpp:938-943` logs "Duplicate PV name" only when the two
///   GUIDs *differ*, so two servers sharing one GUID and one PV name make the
///   warning disappear — exactly the case an operator most needs told.
/// * pvxs `src/client.cpp:807-824` treats a GUID change as a server restart. A
///   board that reboots into the same GUID is not seen to have restarted, so
///   no `Discovered::Timeout` is emitted and clients keep stale state.
/// * pvxs `src/client.cpp:454-462` + `:880-886` (`ignoreServerGUIDs`) is gateway
///   loop-avoidance. Two servers sharing a GUID means ignoring one silently
///   blackholes the other.
///
/// None of the three fails an acceptance test, a `pvget`, or a connection —
/// a fully green ladder passes with a colliding GUID live. So the failure has
/// to be raised at the only moment it is still visible: server construction.
///
/// The fallback was also *specifically* dangerous on RTEMS, where both of its
/// inputs are near-constant: EPICS base sets a fixed boot wall-clock
/// (`posix/rtems_init.c:958-966`) and there is one process. Two boards, or one board
/// twice, could serve identical GUIDs.
pub fn random_guid() -> io::Result<[u8; 12]> {
    let mut buf = [0u8; 12];
    fill_entropy(&mut buf)?;
    // pvxs XORs the host into the second word (`server.cpp:516-522`) beside
    // time and pid, which stay out (see the guard test below). The host word
    // reads `osiLocalAddr`, which is where softIocPVX on a loopback-only host
    // prints its fallback line.
    let host = epics_base_rs::net::iface_v4::broadcast_addrs()
        .into_iter()
        .fold(
            u32::from(epics_base_rs::net::iface_v4::osi_local_addr()),
            |h, b| h ^ u32::from(b),
        );
    let word = u32::from_ne_bytes(buf[4..8].try_into().unwrap()) ^ host;
    buf[4..8].copy_from_slice(&word.to_ne_bytes());
    Ok(buf)
}

/// RTEMS: `getentropy`, declared for this target by `libc`
/// (`libc-0.2.186/src/unix/newlib/rtems/mod.rs:139`).
///
/// A dedicated arm rather than the Unix one below, because `target_family =
/// "unix"` holds for RTEMS and would otherwise select a `/dev/urandom` open
/// that a BSP need not provide — the silent selection of a Linux-shaped path
/// that made this defect possible.
///
/// `getentropy` reports failure through `errno`, which is why it is used
/// rather than the `arc4random_buf` beside it in the same header: that one
/// returns `void` and so cannot tell us it had nothing to draw on, which is
/// the same silence being removed here.
#[cfg(target_os = "rtems")]
fn fill_entropy(buf: &mut [u8; 12]) -> io::Result<()> {
    // SAFETY: `buf` is a valid, exclusively-borrowed 12-byte region and the
    // length passed is its own; 12 is far below `getentropy`'s 256-byte cap,
    // so a short read is not representable.
    let rc = unsafe { libc::getentropy(buf.as_mut_ptr().cast(), buf.len()) };
    if rc != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Every other Unix: `/dev/urandom`.
#[cfg(all(unix, not(target_os = "rtems")))]
fn fill_entropy(buf: &mut [u8; 12]) -> io::Result<()> {
    use std::io::Read;
    std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(buf))
}

/// Windows: `ProcessPrng` — the per-process user-mode PRNG, the same call
/// `getrandom` makes on this platform, and the one Microsoft documents as the
/// replacement for `RtlGenRandom`. It draws on the kernel pool and needs no
/// algorithm handle to open or close.
#[cfg(windows)]
fn fill_entropy(buf: &mut [u8; 12]) -> io::Result<()> {
    // SAFETY: `buf` is a valid, exclusively-borrowed 12-byte region and the
    // length passed is its own.
    let ok = unsafe {
        windows_sys::Win32::Security::Cryptography::ProcessPrng(buf.as_mut_ptr(), buf.len())
    };
    if ok == 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// Anything else: refuse rather than invent. Reaching this arm is a porting
/// task, and it must read as one at the call site instead of as a server that
/// started and quietly advertised a guessable identity.
#[cfg(not(any(unix, windows)))]
fn fill_entropy(_buf: &mut [u8; 12]) -> io::Result<()> {
    Err(io::Error::new(
        io::ErrorKind::Unsupported,
        "no entropy source is wired for this target; a PVA server cannot be given a GUID",
    ))
}

/// Build a forward-ready copy of `frame`, which opens with a SEARCH. Mirrors pvxs `udp_collector.cpp:387-396`:
/// the recipient of the forwarded message has no access to the
/// original UDP source, so the forwarder rewrites the SEARCH's reply
/// address field with the resolved `reply_dest` (a fully concrete
/// destination) AND clears the Unicast flag before sending. Returns
/// `None` when the frame doesn't open with a SEARCH. Whether to forward is the
/// caller's, by destination (`IfaceRoutes::classify`); the flag is only
/// cleared, as pvxs clears it (`udp_collector.cpp:390`).
///
/// SEARCH payload layout (after the 8-byte PVA header):
///
/// | offset | size | field            |
/// |--------|------|------------------|
/// |   0    |  4   | sequence_id      |
/// |   4    |  1   | flags            |
/// |   5    |  3   | reserved         |
/// |   8    | 16   | response_addr    |
/// |  24    |  2   | response_port    |
#[cfg(not(epics_embedded_target))]
pub(crate) fn try_build_forward_frame(frame: &[u8], reply_dest: SocketAddr) -> Option<Vec<u8>> {
    let req = parse_search_request(frame)?;
    if frame.len() < PvaHeader::SIZE + 26 {
        return None;
    }
    let mut out = frame.to_vec();
    let payload_off = PvaHeader::SIZE;
    // Clear Unicast bit so peers don't re-forward (pvxs uses the flag
    // as a "single-server-targeted" marker).
    out[payload_off + 4] &= !0x80;
    // Overwrite the 16-byte response_addr with the resolved reply
    // destination (`to_wire(replyDest)`, pvxs `udp_collector.cpp:394`):
    // a v4 address as the v4-mapped IPv6 form, a v6 address as its raw
    // 16 bytes. The reply-address field is family-independent even though
    // the ORIGIN_TAG forward transport is IPv4, so an explicit IPv6 reply
    // endpoint must survive the forward. The recipient uses this field as
    // the SEARCH_RESPONSE destination since the original UDP source is the
    // forwarder, not the requester.
    let addr_bytes = ip_to_bytes(reply_dest.ip());
    out[payload_off + 8..payload_off + 24].copy_from_slice(&addr_bytes);
    // Overwrite the 2-byte response_port in the SEARCH's byte order.
    let port_bytes = match req.byte_order {
        ByteOrder::Big => reply_dest.port().to_be_bytes(),
        ByteOrder::Little => reply_dest.port().to_le_bytes(),
    };
    out[payload_off + 24..payload_off + 26].copy_from_slice(&port_bytes);
    Some(out)
}

/// The CMD_ORIGIN_TAG datagram that forwards `frame` to the loopback group,
/// when it opens with a SEARCH (pvxs `forwardM`,
/// `udp_collector.cpp:387-396,544-567`); `None` otherwise, so a datagram that
/// is already an ORIGIN_TAG forward is never forwarded again.
///
/// `orig_dest` is the tag's original destination, which a server's listener
/// predicate matches (`udp_collector.cpp:451,509-523`).
#[cfg(not(epics_embedded_target))]
pub(crate) fn origin_tag_forward(
    frame: &[u8],
    udp_src: SocketAddr,
    orig_dest: Ipv4Addr,
) -> Option<Vec<u8>> {
    let req = parse_search_request(frame)?;
    // The forwarded SEARCH carries a concrete reply destination, since its
    // recipients never see the original UDP source (pvxs
    // `udp_collector.cpp:367-380`). An explicit reply address — v4 OR v6 —
    // is preserved (`replyDest = server`, :378); only the wildcard sentinel
    // falls back to the original UDP source (`replyDest = origSrc`, :372).
    // The 16-byte field is family-independent, so a requester that asks for
    // SEARCH_RESPONSE at its IPv6 endpoint keeps it over the v4 transport.
    let reply_dest = SocketAddr::new(req.reply_addr.unwrap_or(udp_src.ip()), req.reply_port);
    let forward = try_build_forward_frame(frame, reply_dest)?;
    let prefix = PvaCodec::build_origin_tag_prefix(orig_dest);
    let mut out = Vec::with_capacity(prefix.len() + forward.len());
    out.extend_from_slice(&prefix);
    out.extend_from_slice(&forward);
    Some(out)
}

/// Inbound source filter: drop UDP packets whose source IP is itself
/// a multicast group (forged — mcast is dest-only — replying would
/// amplify a DDoS) and any peer in the configured `ignore_addrs`
/// blocklist. Mirrors pvxs `udp_collector.cpp::handle_one` mcast-source
/// drop and `serverconn.cpp` ignoreAddrs check.
///
/// The multicast-source test is family-generic, matching pvxs
/// `SockAddr::isMCast()` which reports multicast for both `AF_INET` and
/// `AF_INET6` (`util.cpp:570-577`). `IpAddr::is_multicast()` dispatches to
/// the V4 or V6 predicate, so IPv6 multicast sources (e.g. `ff02::/16`)
/// are dropped by the same uniform rule rather than slipping past a
/// V4-only branch.
///
/// Returns `true` if the packet should be processed.
pub(crate) fn filter_inbound(peer: SocketAddr, ignore_addrs: &[Endpoint]) -> bool {
    if peer.ip().is_multicast() {
        debug!("ignoring UDP with mcast source {peer}");
        return false;
    }
    !ignore_addrs.iter().any(|entry| entry.is_peer(peer))
}

/// A SEARCH_RESPONSE the decoder decided to send. The decoder does not own
/// a socket, so this is how it says "send this" — see
/// [`process_search_datagram`].
#[derive(Debug, PartialEq, Eq)]
pub(crate) struct SearchReply {
    pub(crate) dest: SocketAddr,
    /// The address to send from; `None` lets the OS route, as for a SEARCH
    /// forwarded under a wildcard ORIGIN_TAG, which names no interface.
    pub(crate) iface_hint: Option<Ipv4Addr>,
    pub(crate) bytes: Vec<u8>,
}

/// The source a [`SearchReply`] leaves with: `iface_hint` when the
/// decode named one (`udp_collector.cpp:514-518` pins a tagged SEARCH's
/// reply to the tag's address). The one wildcard collector has no per-NIC
/// socket to pin with, so the source goes in an `IP_PKTINFO` control message
/// ([`send_from_v4`]).
///
/// Only Linux does this. Elsewhere the OS picks the source from the route to
/// `dest`, which differs from the hint only for a multi-homed host replying
/// to a peer that its routing table reaches through another NIC.
#[cfg(target_os = "linux")]
pub(crate) fn reply_pin(
    dest: SocketAddr,
    iface_hint: Option<Ipv4Addr>,
) -> Option<(SocketAddrV4, Ipv4Addr)> {
    match (iface_hint, dest) {
        (Some(src), SocketAddr::V4(dest)) => Some((dest, src)),
        _ => None,
    }
}

#[cfg(target_os = "linux")]
pub(crate) fn send_from_v4<S: std::os::fd::AsFd>(
    socket: &S,
    bytes: &[u8],
    dest: SocketAddrV4,
    src: Ipv4Addr,
) -> io::Result<usize> {
    use std::mem::{size_of, zeroed};
    use std::os::fd::AsRawFd;

    // SAFETY: every pointer handed to `sendmsg` points at a local that
    // outlives the call, and `cmsg_space` is the `CMSG_SPACE` of the one
    // `in_pktinfo` this fills.
    unsafe {
        let mut addr: libc::sockaddr_in = zeroed();
        addr.sin_family = libc::AF_INET as libc::sa_family_t;
        addr.sin_port = dest.port().to_be();
        addr.sin_addr.s_addr = u32::from(*dest.ip()).to_be();
        let mut iov = libc::iovec {
            iov_base: bytes.as_ptr() as *mut libc::c_void,
            iov_len: bytes.len(),
        };
        let cmsg_space = libc::CMSG_SPACE(size_of::<libc::in_pktinfo>() as u32) as usize;
        // u64 elements give the control buffer the alignment `cmsghdr` needs.
        let mut control = vec![0u64; cmsg_space.div_ceil(size_of::<u64>())];
        let mut msg: libc::msghdr = zeroed();
        msg.msg_name = &mut addr as *mut _ as *mut libc::c_void;
        msg.msg_namelen = size_of::<libc::sockaddr_in>() as libc::socklen_t;
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control.as_mut_ptr() as *mut libc::c_void;
        msg.msg_controllen = cmsg_space as _;
        let cmsg = libc::CMSG_FIRSTHDR(&msg);
        (*cmsg).cmsg_level = libc::IPPROTO_IP;
        (*cmsg).cmsg_type = libc::IP_PKTINFO;
        (*cmsg).cmsg_len = libc::CMSG_LEN(size_of::<libc::in_pktinfo>() as u32) as _;
        let info = libc::in_pktinfo {
            ipi_ifindex: 0,
            ipi_spec_dst: libc::in_addr {
                s_addr: u32::from(src).to_be(),
            },
            ipi_addr: libc::in_addr { s_addr: 0 },
        };
        std::ptr::write(libc::CMSG_DATA(cmsg) as *mut libc::in_pktinfo, info);
        let n = libc::sendmsg(socket.as_fd().as_raw_fd(), &msg, libc::MSG_DONTWAIT);
        if n < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(n as usize)
        }
    }
}

/// The transports a server accepts circuits on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Transports {
    Tcp(u16),
    Tls(u16),
    Both { tcp: u16, tls: u16 },
}

/// A transport and its port, as SEARCH replies and beacons name them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Transport {
    pub(crate) protocol: &'static str,
    pub(crate) port: u16,
}

impl Transports {
    /// Those of a server of `config` whose plaintext port is `tcp`.
    pub(crate) fn of(config: &super::config::PvaServerConfig, tcp: u16) -> Self {
        let tls = config.tls_port;
        match (config.tls.is_some(), !config.disable_plaintext) {
            (false, _) => Self::Tcp(tcp),
            (true, true) => Self::Both { tcp, tls },
            (true, false) => Self::Tls(tls),
        }
    }

    fn tcp(self) -> Option<Transport> {
        match self {
            Self::Tcp(port) | Self::Both { tcp: port, .. } => Some(Transport {
                protocol: "tcp",
                port,
            }),
            Self::Tls(_) => None,
        }
    }

    fn tls(self) -> Option<Transport> {
        match self {
            Self::Tls(port) | Self::Both { tls: port, .. } => Some(Transport {
                protocol: "tls",
                port,
            }),
            Self::Tcp(_) => None,
        }
    }

    /// Where a client whose SEARCH offers `offered` connects: TLS if it
    /// offers it, plaintext if not, and nowhere on a server without
    /// plaintext.
    pub(crate) fn answer(self, offered: &[Vec<u8>]) -> Option<Transport> {
        self.tls()
            .filter(|tls| tls.offered_in(offered))
            .or(self.tcp())
    }

    /// What names the server to everyone: a beacon, or the reply a
    /// MustReply SEARCH gets from a server with no answer for it.
    pub(crate) fn announced(self) -> Transport {
        match self {
            Self::Tcp(port) | Self::Both { tcp: port, .. } => Transport {
                protocol: "tcp",
                port,
            },
            Self::Tls(port) => Transport {
                protocol: "tls",
                port,
            },
        }
    }
}

impl Transport {
    /// Compared as the raw bytes a peer sent, as pvxs does
    /// (`udp_collector.cpp:414-418`): neither an empty list nor an entry that
    /// is not UTF-8 stands for any transport.
    fn offered_in(&self, offered: &[Vec<u8>]) -> bool {
        offered.iter().any(|p| p == self.protocol.as_bytes())
    }
}

/// What a started server answers a SEARCH with: pvxs's search listeners and
/// `onSearch`, which exist only from `Server::Pvt::start`
/// (`server.cpp:555-599`). A bound collector reads without one.
#[derive(Clone)]
pub(crate) struct SearchReplier {
    pub(crate) claims: Arc<Claims>,
    /// Where what a SEARCH answer leaves behind runs.
    pub(crate) reactor: Reactor,
    pub(crate) transports: Transports,
    pub(crate) guid: [u8; 12],
}

/// Answer one SEARCH a collector delivered, from that collector's socket;
/// nothing before the server starts.
pub(crate) fn answer_search(
    listener: &crate::udp_collector::SearchListener,
    search: &crate::udp_collector::Search,
    ignored: &mut crate::config::env::IgnoreList,
    replier: Option<&SearchReplier>,
) {
    let replies = process_search_datagram(
        replier,
        ignored.current(),
        &search.frame,
        search.src,
        search.reply_from,
        search.origin,
    );
    for SearchReply {
        dest,
        iface_hint,
        bytes,
    } in replies
    {
        if let Err(e) = listener.reply(&bytes, dest, iface_hint) {
            debug!(%dest, ?iface_hint, "SEARCH reply: {e}");
        }
    }
}

/// Process one SEARCH datagram: drain it for chained PVA messages (pvxs
/// `udp_collector.cpp::process_one` L329) and reply to each SEARCH that
/// matches a hosted PV. Replies leave from `reply_iface_ip` (with OS
/// fallback), to the SEARCH payload's announced reply addr when present.
///
/// **I/O-free.** It decides *what* to send and returns it; the caller owns
/// the socket and performs the sends ([`answer_search`]), so every driver
/// produces byte-identical replies.
///
/// `origin` controls forwarding-related semantics:
/// - [`Origin::Direct`]: no special handling; reply to the UDP source
///   when the SEARCH announced no specific addr.
/// - `Origin::FromOriginTag` and `Origin::Forwarded`: the SEARCH came in
///   through the ORIGIN_TAG group. Drop SEARCHes that announced
///   `server.isAny()` since they would route the reply back to the
///   forwarder, not the original requester (pvxs warning at
///   `udp_collector.cpp:367-371`).
///
/// `ignore_addrs` drops a SEARCH by its sender. A forwarded one names its
/// sender only in the reply address the forwarder wrote into its body
/// (`udp_collector.cpp:385-396`); its UDP source is a collector of this
/// host, so it is checked by that address.
///
/// `replier` is `None` until the server starts, and nothing is answered.
pub(crate) fn process_search_datagram(
    replier: Option<&SearchReplier>,
    ignore_addrs: &[Endpoint],
    frame: &[u8],
    udp_src: SocketAddr,
    reply_iface_ip: Ipv4Addr,
    origin: Origin,
) -> Vec<SearchReply> {
    let mut out_dgs: Vec<SearchReply> = Vec::new();
    let Some(SearchReplier {
        claims,
        reactor,
        transports,
        guid,
    }) = replier
    else {
        return out_dgs;
    };

    let mut pos = 0usize;
    while pos + PvaHeader::SIZE <= frame.len() {
        let chunk = &frame[pos..];
        let consumed = match parse_search_request(chunk) {
            Some(req) => {
                let consumed = req.consumed;
                // Resolve reply destination per pvxs
                // `udp_collector.cpp:351-371`: prefer the SEARCH
                // payload's announced (addr, port); fall back to the
                // UDP source when the address was the unspecified
                // sentinel; reject the SEARCH outright when the
                // sentinel arrives via ORIGIN_TAG (the forwarder is
                // not the original requester).
                let reply_dest = match req.reply_addr {
                    Some(ip) => SocketAddr::new(ip, req.reply_port),
                    None => {
                        // Any forwarded origin (tagged ORIGIN_TAG or
                        // untagged local forward) cannot reply to the
                        // sender: the UDP source is the forwarder, not the
                        // original requester. pvxs drops these
                        // (`udp_collector.cpp:367-371`,
                        // "Forwarded SEARCH with reply to sender never
                        // works"). Only `Origin::Direct` keeps the UDP
                        // source as the reply target.
                        if origin != Origin::Direct {
                            debug!(
                                "forwarded SEARCH announced isAny() reply addr; dropping per pvxs"
                            );
                            // Abandons the rest of the datagram, as the
                            // pre-refactor `return` did; replies already
                            // decided for earlier chained messages still go
                            // out, as they were already sent before.
                            return out_dgs;
                        }
                        // Direct origin: keep the UDP source's IP
                        // but use the announced reply port (pvxs
                        // `replyDest.setPort(port)`).
                        SocketAddr::new(udp_src.ip(), req.reply_port)
                    }
                };

                let sender = if origin == Origin::Direct {
                    udp_src
                } else {
                    reply_dest
                };
                if filter_inbound(sender, ignore_addrs) {
                    // The requester endpoint is the resolved reply
                    // destination (pvxs fills Search::source from
                    // msg.replyDest, src/server.cpp:674-704).
                    let (transport, matched_cids) =
                        search_matched_cids(claims, &req, *transports, reply_dest, reactor);
                    // pvxs `src/server.cpp:715-717`: when `nreply==0` AND the
                    // SEARCH header did not set `MustReply`, drop the
                    // SEARCH silently. Honouring `MustReply` even with
                    // `nreply==0` is what lets `pvlist` build its server
                    // list — without this, our server stays invisible to
                    // discovery probes.
                    if !matched_cids.is_empty() || req.must_reply {
                        let resp = build_search_response_proto(
                            *guid,
                            req.seq,
                            transport.port,
                            &matched_cids,
                            req.byte_order,
                            transport.protocol,
                        );
                        // `reply_iface_ip = UNSPECIFIED` is the sentinel
                        // we set on FromOriginTag packets whose peeled
                        // origDest was the all-zeros isAny() — there's no
                        // useful NIC pin so go straight to OS routing
                        // instead of paying the AddrNotAvailable round-trip.
                        // Resolved to `None` here so the field the caller reads
                        // means one thing: a NIC to send from.
                        let iface_hint = if reply_iface_ip.is_unspecified() {
                            None
                        } else {
                            Some(reply_iface_ip)
                        };
                        out_dgs.push(SearchReply {
                            dest: reply_dest,
                            iface_hint,
                            bytes: resp,
                        });
                    }
                }
                consumed
            }
            // A message longer than what is left of the datagram ends it;
            // compared, not added, so a length near `u32::MAX` cannot wrap
            // on a 32-bit target into a short step.
            None => match PvaHeader::decode(&mut Cursor::new(chunk)) {
                Ok(h) if h.payload_length as usize <= chunk.len() - PvaHeader::SIZE => {
                    PvaHeader::SIZE + h.payload_length as usize
                }
                _ => break,
            },
        };
        if consumed == 0 {
            break;
        }
        pos = pos.saturating_add(consumed);
    }
    out_dgs
}

/// The CIDs in a UDP SEARCH `req` this server claims, and the transport its
/// reply names. A client is sent only to a transport it offered (pvxs
/// `udp_collector.cpp:411-441` queues a SEARCH's names only under a protocol
/// it knows), so a SEARCH that offers none of the server's claims nothing;
/// MustReply still gets it a `found=0` reply (`server.cpp:715-717`).
///
/// `requester` is the SEARCH's resolved reply destination; it is forwarded to
/// [`ChannelSource::claims`](crate::server_native::ChannelSource::claims) so a source can scope
/// advertisement by client endpoint (pvxs `Search::source()`).
pub(crate) fn search_matched_cids(
    claims: &Claims,
    req: &SearchRequest,
    transports: Transports,
    requester: SocketAddr,
    reactor: &Reactor,
) -> (Transport, Vec<u32>) {
    match transports.answer(&req.protocols) {
        Some(transport) if transport.offered_in(&req.protocols) => {
            (transport, claims.of(req, requester, reactor))
        }
        _ => (transports.announced(), Vec::new()),
    }
}

/// How a SEARCH packet reached us. Mirrors pvxs `udp_collector.cpp`'s
/// `origin_t` (Broadcast / Forwarding / Forwarded / OriginTag), but we
/// only distinguish the cases that change processing rules:
///
/// - [`Origin::Direct`]: arrived on a per-NIC socket. Reply via the
///   same NIC the packet came in on. Treat unicast-flagged SEARCHes
///   as candidates for re-forwarding (sub-phase d).
/// - `Origin::FromOriginTag`: arrived on the loopback mcast socket
///   wrapped in CMD_ORIGIN_TAG. Reply via the NIC matching the peeled
///   destination. Do NOT re-forward (anti-loop) and reject SEARCHes
///   with `server.isAny()` per pvxs `udp_collector.cpp:367-371`
///   ("Forwarded SEARCH with reply to sender never works").
/// - `Origin::Forwarded`: arrived on the loopback mcast socket
///   WITHOUT a CMD_ORIGIN_TAG prefix. pvxs tolerates these because some
///   PVA implementations forward unicast SEARCHes to `224.0.0.128`
///   without adding the tag (`udp_collector.cpp:401-404`), and still
///   parses/matches the SEARCH (`udp_collector.cpp:385-407`). Same
///   processing rules as `FromOriginTag`: do NOT re-forward (anti-loop)
///   and reject `server.isAny()` reply addresses. There is no peeled
///   destination, so the reply NIC is left to OS routing.
///
/// # Why two of the three are `cfg`-gated
///
/// Both forwarded origins exist only where a **loopback multicast socket**
/// does, because that socket is the only thing that can deliver one. A host
/// build's [`crate::udp_collector`] joins `224.0.0.128` on loopback and
/// reads each datagram's destination to tell what arrived there. An embedded
/// target's collector reads no destination and can only ever produce
/// [`Origin::Direct`], because `socket2`, which sets the multicast options,
/// does not build there.
///
/// So on the target these are not merely unused, they are unreachable, and
/// carrying them there made the RTEMS gate print `variants FromOriginTag and
/// Forwarded are never constructed` on every run. The fix is neither
/// `#[allow(dead_code)]` nor deletion: pvxs upstream does distinguish these
/// (`udp_collector.cpp:63-68` `origin_t`, acted on at `:373-374`, `:385-389`,
/// `:508`, `:524`), so the hosted server needs them for parity. Gating instead
/// states the target's actual property in the type — "this server has exactly
/// one search origin" — the same shape `epics-ca-rs` took with
/// `SearchTransport::NameServersOnly` ("no UDP socket is a fact about the
/// type, not a runtime branch").
///
/// A target build that ever grows a loopback multicast socket must bring these
/// back with it; the `cfg` is what makes that a compile error rather than a
/// silently missing anti-loop rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Origin {
    Direct,
    #[cfg(not(epics_embedded_target))]
    FromOriginTag,
    #[cfg(not(epics_embedded_target))]
    Forwarded,
}

/// Classification of a datagram arriving on the loopback `CMD_ORIGIN_TAG`
/// multicast socket, mirroring pvxs `udp_collector.cpp::process_one`,
/// which inspects the FIRST PVA header and routes by command *before*
/// any SEARCH matching:
///
/// - a malformed `CMD_ORIGIN_TAG` is dropped (`:501-506`);
/// - a valid tag whose origin is wildcard or a local interface address
///   is processed as `OriginTag` (`:508-525`);
/// - a tag carrying a non-local origin is warned and dropped (`:527-533`);
/// - a bare (unprefixed) `CMD_SEARCH` is tolerated and processed as
///   `Forwarded` (`:401-404`).
///
/// The prior
/// `try_peel_origin_tag(raw) == None` branch collapsed "malformed tag"
/// and "bare SEARCH" into a single `Origin::Forwarded` path. Because
/// `process_search_datagram` then drains the datagram header-by-header, a
/// `[malformed ORIGIN_TAG][valid SEARCH]` packet skipped the bad tag and
/// still reached the SEARCH matcher — pvxs stops at the malformed tag.
#[cfg(not(epics_embedded_target))]
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum LoopbackClass<'a> {
    /// First message is a valid `CMD_ORIGIN_TAG`; process `inner` as
    /// `Origin::FromOriginTag` with the reply pinned to `reply_iface_ip`
    /// (the `UNSPECIFIED` sentinel when the tag carried the wildcard
    /// origin, leaving the reply NIC to OS routing).
    OriginTag {
        reply_iface_ip: Ipv4Addr,
        inner: &'a [u8],
    },
    /// First message is a bare `CMD_SEARCH` with no tag; process the
    /// whole datagram as `Origin::Forwarded`.
    BareSearch,
    /// Malformed tag, non-local origin tag, or any non-SEARCH first
    /// header — dropped like pvxs.
    Drop,
}

/// Classify a loopback `CMD_ORIGIN_TAG` socket datagram by its first PVA
/// header. See [`LoopbackClass`] for the pvxs parity rules this enforces.
#[cfg(not(epics_embedded_target))]
pub(crate) fn classify_loopback_datagram<'a>(
    raw: &'a [u8],
    local_v4: &std::collections::HashSet<Ipv4Addr>,
) -> LoopbackClass<'a> {
    // pvxs reads exactly one header before its command switch and drops
    // any control or segmented UDP datagram up front
    // (`udp_collector.cpp:332-340`).
    let Ok(header) = PvaHeader::decode(&mut Cursor::new(raw)) else {
        return LoopbackClass::Drop;
    };
    if header.flags.is_control() || !header.flags.unsegmented() {
        return LoopbackClass::Drop;
    }
    if header.command == crate::proto::Command::OriginTag.code() {
        match PvaCodec::try_peel_origin_tag(raw) {
            // Wildcard origin (0.0.0.0 / ::): valid forward, no per-NIC
            // info — accept and leave the reply NIC to OS routing.
            Some((None, inner)) => LoopbackClass::OriginTag {
                reply_iface_ip: Ipv4Addr::UNSPECIFIED,
                inner,
            },
            // Concrete origin: accept only when it names one of our own
            // interface addresses (pvxs `ifinfo.byAddr.find(originaddr)`).
            Some((Some(v4), inner)) if local_v4.contains(&v4) => LoopbackClass::OriginTag {
                reply_iface_ip: v4,
                inner,
            },
            // Concrete but non-local origin (spoofed/foreign tag): drop.
            Some((Some(_), _)) => LoopbackClass::Drop,
            // Malformed tag (too short, payload_length < 16, truncated):
            // drop — do NOT fall back to a bare forwarded SEARCH.
            None => LoopbackClass::Drop,
        }
    } else if header.command == crate::proto::Command::Search.code() {
        LoopbackClass::BareSearch
    } else {
        // Any other first header (BEACON, etc.) is not part of the
        // loopback SEARCH-forwarding contract — drop.
        LoopbackClass::Drop
    }
}

/// pvxs `ifinfo.byIndex` and its destination rule (`udp_collector.cpp:286-313`):
/// the one place that decides whether a datagram was sent to an address of
/// the interface it arrived on, which is what makes a SEARCH `Forwarding`.
/// The unicast flag plays no part in that, in pvxs or here.
#[cfg(not(epics_embedded_target))]
pub(crate) struct IfaceRoutes {
    by_index: std::collections::HashMap<u32, IfaceAddrs>,
}

/// Where [`IfaceRoutes::classify`] puts a datagram's destination.
#[cfg(not(epics_embedded_target))]
#[derive(Debug, PartialEq, Eq)]
pub(crate) enum DestClass {
    /// An address of the arrival interface, pvxs `Forwarding`.
    Unicast(Ipv4Addr),
    /// A broadcast or group, pvxs `Broadcast`: answered from this address.
    Broadcast(Ipv4Addr),
}

/// One interface of [`IfaceRoutes`], pvxs `IfaceMap::Iface`:
/// every address it carries, not one, since an aliased NIC or loopback has
/// several; and each broadcast with the address that owns it.
#[cfg(not(epics_embedded_target))]
#[derive(Default)]
struct IfaceAddrs {
    addrs: Vec<Ipv4Addr>,
    bcast: Vec<(Ipv4Addr, Ipv4Addr)>,
}

#[cfg(not(epics_embedded_target))]
impl IfaceRoutes {
    /// Each interface's addresses in pvxs's `std::map` order
    /// ([`crate::config::iface::pvxs_v4_order`], `evhelper.h:340`), and a
    /// broadcast two addresses share owned by the later one, as
    /// `iface.bcast[bcast] = addr` leaves it (`evhelper.cpp:814`).
    pub(crate) fn new(ifaces: &[epics_base_rs::net::IfaceInfo]) -> Self {
        let mut ifaces: Vec<_> = ifaces.iter().filter(|i| i.index != 0).collect();
        ifaces.sort_by_key(|i| crate::config::iface::pvxs_v4_order(&i.ip));
        // Index 0 is "none reported", on an interface and on a datagram alike.
        let by_index = ifaces
            .into_iter()
            .fold(std::collections::HashMap::new(), |mut map, i| {
                let entry: &mut IfaceAddrs = map.entry(i.index).or_default();
                if !entry.addrs.contains(&i.ip) {
                    entry.addrs.push(i.ip);
                }
                if let Some(b) = i.broadcast {
                    entry.bcast.retain(|&(have, _)| have != b);
                    entry.bcast.push((b, i.ip));
                }
                map
            });
        Self { by_index }
    }

    /// `dest` as it arrived on `ifindex` (0: not reported): its broadcast
    /// answers from the address owning it, its own address from itself, a
    /// group from its first address.
    pub(crate) fn classify(&self, dest: Ipv4Addr, ifindex: u32) -> DestClass {
        let Some(iface) = self.by_index.get(&ifindex) else {
            // An index the last reading does not know (pvxs drops these,
            // `:267-271`): any local address is unicast.
            return if self.by_index.values().any(|i| i.addrs.contains(&dest)) {
                DestClass::Unicast(dest)
            } else {
                DestClass::Broadcast(Ipv4Addr::UNSPECIFIED)
            };
        };
        if let Some(&(_, ip)) = iface.bcast.iter().find(|&&(b, _)| b == dest) {
            DestClass::Broadcast(ip)
        } else if iface.addrs.contains(&dest) {
            DestClass::Unicast(dest)
        } else {
            DestClass::Broadcast(
                iface
                    .addrs
                    .first()
                    .copied()
                    .unwrap_or(Ipv4Addr::UNSPECIFIED),
            )
        }
    }
}

/// The multicast memberships a UDP collector takes, server and client alike:
/// pvxs `addGroups` (`config.cpp:310-335`) resolved by
/// `SockEndpoint::resolve` (`:88-120`).
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct McastJoins {
    /// `(group, interface address)`; `0.0.0.0` where pvxs joins on
    /// `INADDR_ANY`.
    pub(crate) v4: Vec<(Ipv4Addr, Ipv4Addr)>,
    /// `(group, interface index)`; 0 where pvxs's `index_of` finds none
    /// (`evhelper.cpp:852-858`).
    pub(crate) v6: Vec<(Ipv6Addr, u32)>,
}

impl McastJoins {
    /// The multicast entries of `listed` as given, then under `expand` those
    /// of `dests`, one per `all_external` interface when an entry names none
    /// — the server's interfaces and `auto_beacon` beacon destinations, or
    /// the client's interfaces and `autoAddrList` address list (`:517`,
    /// `:642`). An `@iface` joins on what `ifmap` resolves it to, the
    /// wildcard when nothing.
    pub(crate) fn new(
        listed: &[crate::config::Endpoint],
        dests: &[crate::config::Endpoint],
        expand: bool,
        ifmap: &crate::config::IfaceMap,
    ) -> Self {
        let mut out = Self::default();
        let external = ifmap.external();
        let mut push = |ep: &crate::config::Endpoint, wildcard: &[(Ipv4Addr, u32)]| match (
            ep.addr,
            ep.iface.is_some(),
        ) {
            (SocketAddr::V4(g), true) => {
                let on = ep.mcast_iface_v4(ifmap);
                out.v4.push((*g.ip(), on.unwrap_or(Ipv4Addr::UNSPECIFIED)))
            }
            (SocketAddr::V4(g), false) => {
                out.v4.extend(wildcard.iter().map(|&(ip, _)| (*g.ip(), ip)))
            }
            (SocketAddr::V6(g), true) => out
                .v6
                .push((*g.ip(), ep.mcast_iface_v6(ifmap).unwrap_or(0))),
            (SocketAddr::V6(g), false) => out
                .v6
                .extend(wildcard.iter().map(|&(_, index)| (*g.ip(), index))),
        };
        // A listed entry without `@iface` is one `INADDR_ANY` / index-0 join.
        let any = [(Ipv4Addr::UNSPECIFIED, 0)];
        for ep in listed.iter().filter(|ep| ep.addr.ip().is_multicast()) {
            push(ep, &any);
        }
        if expand {
            for ep in dests.iter().filter(|ep| ep.addr.ip().is_multicast()) {
                push(ep, &external);
            }
        }
        // pvxs keys collector memberships by value (`mcast_grps`).
        let mut seen = std::collections::HashSet::new();
        out.v4.retain(|g| seen.insert(*g));
        let mut seen = std::collections::HashSet::new();
        out.v6.retain(|g| seen.insert(*g));
        out
    }

    /// [`Self::new`] against this host's interfaces, for the client's
    /// collector.
    #[cfg(feature = "client")]
    pub(crate) fn resolve(
        listed: &[crate::config::Endpoint],
        dests: &[crate::config::Endpoint],
        expand: bool,
    ) -> Self {
        Self::new(listed, dests, expand, &crate::config::IfaceMap::current())
    }
}

/// The server's interface list after pvxs `server::Config::expand`
/// (`config.cpp:488-523`), the one source every bind, listener, group join
/// and beacon fan-out reads.
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct ServerInterfaces {
    /// The non-multicast entries: the listed ones, then one per multicast
    /// entry — its `@iface` address, else the wildcard of its family
    /// (`:497-509`). Empty is the unconfigured default, pvxs's `0.0.0.0`.
    pub(crate) addrs: Vec<SocketAddr>,
    /// Those of `addrs` the server listens on for TCP: the listed ones and the
    /// [`group_listeners`](crate::config::env::group_listeners).
    pub(crate) listeners: Vec<SocketAddr>,
    /// The groups that alone put a wildcard in `listeners`, as no interface
    /// holds the address given for theirs.
    pub(crate) opened_to_all_by: Vec<Endpoint>,
    /// `(group, interface)` to join: the listed multicast entries, then
    /// under `auto_beacon` the multicast beacon destinations (`addGroups`,
    /// `:310-335`). The interface is `0.0.0.0` where pvxs joins on
    /// `INADDR_ANY` (`SockEndpoint::resolve`, `:88-120`).
    pub(crate) groups: Vec<(Ipv4Addr, Ipv4Addr)>,
    /// The v6 groups the same way, joined on an interface index, 0 where
    /// pvxs's `index_of` finds none (`evhelper.cpp:852-858`).
    pub(crate) groups_v6: Vec<(Ipv6Addr, u32)>,
}

impl ServerInterfaces {
    /// [`Self::new`] against this host's interfaces. A failed read is an error
    /// for an entry on an interface, which would open the server on all.
    pub(crate) fn resolve(
        interfaces: &[crate::config::Endpoint],
        beacon_dests: &[crate::config::Endpoint],
        auto_beacon: bool,
    ) -> io::Result<Self> {
        let on_iface = |ep: &Endpoint| {
            ep.iface.is_some() && ep.addr.ip().is_multicast() || ep.is_scoped_by_iface()
        };
        let ifmap = if interfaces.iter().any(on_iface) {
            crate::config::IfaceMap::read()?
        } else {
            crate::config::IfaceMap::current()
        };
        Self::new(interfaces, beacon_dests, auto_beacon, &ifmap)
    }

    /// A multicast entry adds its [`group_bind_addr`], v4 or v6. An `@iface`
    /// name that owns no address fails the start as pvxs's does: its
    /// `AF_UNSPEC` address prints as `<>` into the expanded list, which the
    /// server then cannot parse back (`config.cpp:505`, `util.cpp:705`).
    ///
    /// [`group_bind_addr`]: crate::config::Endpoint::group_bind_addr
    pub(crate) fn new(
        interfaces: &[crate::config::Endpoint],
        beacon_dests: &[crate::config::Endpoint],
        auto_beacon: bool,
        ifmap: &crate::config::IfaceMap,
    ) -> io::Result<Self> {
        let McastJoins { v4, v6 } = McastJoins::new(interfaces, beacon_dests, auto_beacon, ifmap);
        let mut out = Self {
            groups: v4,
            groups_v6: v6,
            ..Self::default()
        };
        let mut derived = Vec::new();
        let mut unheld = Vec::new();
        let mut asks_for_all = false;
        for ep in interfaces {
            if !ep.addr.ip().is_multicast() {
                let addr = ep.scoped_addr(ifmap)?;
                asks_for_all |= addr.ip().is_unspecified();
                out.addrs.push(addr);
                continue;
            }
            let addr = ep.group_bind_addr(ifmap).ok_or_else(|| {
                // libevent's `evutil_gai_strerror(EAI_NONAME)` text.
                io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "Error resolving \"<>\" : nodename nor servname provided, or not known",
                )
            })?;
            if ep.is_on_unheld_address(ifmap) {
                unheld.push(ep.clone());
            } else {
                asks_for_all |= addr.ip().is_unspecified();
            }
            derived.push(addr);
        }
        if !asks_for_all {
            out.opened_to_all_by = unheld;
        }
        let of_groups = crate::config::env::group_listeners(&out.addrs, &derived, 0);
        out.listeners = [&out.addrs[..], &of_groups].concat();
        out.addrs.extend(derived);
        // pvxs `removeDups`: first appearance kept.
        for addrs in [&mut out.addrs, &mut out.listeners] {
            let mut seen = std::collections::HashSet::new();
            addrs.retain(|a| seen.insert(*a));
        }
        Ok(out)
    }

    /// The v4 entries, the wildcard included.
    pub(crate) fn v4(&self) -> Vec<Ipv4Addr> {
        self.addrs
            .iter()
            .filter_map(|a| match a.ip() {
                IpAddr::V4(v4) => Some(v4),
                IpAddr::V6(_) => None,
            })
            .collect()
    }

    /// Whether pvxs opens its v4 collector at all: some v4 listener, the
    /// unconfigured default's `0.0.0.0` or a v4 group
    /// (`UDPManager::onSearch` per entry, `server.cpp:411-437`).
    pub(crate) fn has_v4(&self) -> bool {
        self.addrs.is_empty() || !self.v4().is_empty() || !self.groups.is_empty()
    }

    /// pvxs `isAny` (`server.cpp:413-418`): the default or a v4 wildcard
    /// entry, so the v4 search listener takes every destination.
    #[cfg(not(epics_embedded_target))]
    pub(crate) fn any(&self) -> bool {
        self.addrs.is_empty() || self.v4().contains(&Ipv4Addr::UNSPECIFIED)
    }

    /// What pvxs's listeners on the v4 collector take (`server.cpp:411-437`):
    /// everything under [`Self::any`], else each listed address, its
    /// broadcasts on `ifaces`, and each joined group.
    #[cfg(not(epics_embedded_target))]
    pub(crate) fn v4_dests(&self, ifaces: &[epics_base_rs::net::IfaceInfo]) -> Dests {
        if self.any() {
            return Dests::Any;
        }
        let listed = self.v4();
        let mut dests: Vec<IpAddr> = listed.iter().map(|&a| a.into()).collect();
        dests.extend(
            ifaces
                .iter()
                .filter(|i| listed.contains(&i.ip))
                .filter_map(|i| i.broadcast.map(IpAddr::V4)),
        );
        dests.extend(self.groups.iter().map(|&(group, _)| IpAddr::V4(group)));
        Dests::Only(dests)
    }

    /// What pvxs's listeners on its `[::]` collector take, `None` when no
    /// entry is v6 and pvxs opens none. pvxs's is dual-stack where the OS
    /// defaults `IPV6_V6ONLY` off (`udp_collector.cpp:124-151`) yet answers
    /// no v4 sender, its reply going from a v6 address (`:299-313`); this one
    /// is v6-only (see [`epics_base_rs::net::search_udp::CollectorUdpSocket`]).
    pub(crate) fn v6(&self) -> Option<Dests> {
        let v6: Vec<Ipv6Addr> = self
            .addrs
            .iter()
            .filter_map(|a| match a.ip() {
                IpAddr::V6(v6) => Some(v6),
                IpAddr::V4(_) => None,
            })
            .collect();
        if v6.is_empty() && self.groups_v6.is_empty() {
            return None;
        }
        if v6.contains(&Ipv6Addr::UNSPECIFIED) {
            return Some(Dests::Any);
        }
        Some(Dests::Only(
            v6.into_iter()
                .chain(self.groups_v6.iter().map(|&(g, _)| g))
                .map(IpAddr::V6)
                .collect(),
        ))
    }

    /// pvxs's v4 search listeners on `manager`'s collector on `port`, its
    /// groups joined.
    pub(crate) fn listen_v4(&self, manager: &UdpManager, port: u16) -> io::Result<SearchListener> {
        #[cfg(not(epics_embedded_target))]
        let dests = self.v4_dests(&epics_base_rs::net::IfaceMap::new()?.all());
        #[cfg(epics_embedded_target)]
        let dests = Dests::Any;
        manager.on_search(Family::V4, port, dests, &self.joins())
    }

    fn joins(&self) -> Vec<Group> {
        let v4 = self
            .groups
            .iter()
            .map(|&(group, iface)| Group::V4 { group, iface });
        let v6 = self
            .groups_v6
            .iter()
            .map(|&(group, index)| Group::V6 { group, index });
        v4.chain(v6).collect()
    }

    /// pvxs's search listeners for these interfaces (`server.cpp:411-438`),
    /// on `manager`'s collector of each family with an entry, all on `port`.
    ///
    /// v4 goes first, so that under port 0 the number is the kernel's pick:
    /// under the fanout flags a guessed one would co-bind silently. v6 then
    /// takes that number, and a start holds both families or fails, as pvxs
    /// throws out of its `Server` constructor (`udp_collector.cpp:151`). A
    /// number held on v6 by a socket without fanout, under port 0, drops the
    /// pair and asks the kernel again; pvxs does not retry.
    pub(crate) fn listen(&self, manager: &UdpManager, port: u16) -> io::Result<SearchListeners> {
        const EPHEMERAL_TRIES: usize = 32;
        let joins = self.joins();
        let v6 = self.v6();
        if !self.has_v4() {
            let dests = v6.ok_or_else(|| io::Error::other("no search interface to bind"))?;
            let v6 = manager.on_search(Family::V6, port, dests, &joins)?;
            return Ok(SearchListeners {
                port: v6.port(),
                v4: None,
                v6: Some(v6),
            });
        }
        let mut tries = 1;
        loop {
            let v4 = self.listen_v4(manager, port)?;
            let bound = v4.port();
            let Some(dests) = v6.clone() else {
                return Ok(SearchListeners {
                    v4: Some(v4),
                    v6: None,
                    port: bound,
                });
            };
            #[cfg(test)]
            BEFORE_V6_BIND.with_borrow_mut(|hook| hook.as_mut().map(|h| h(bound)));
            match manager.on_search(Family::V6, bound, dests, &joins) {
                Ok(v6) => {
                    return Ok(SearchListeners {
                        v4: Some(v4),
                        v6: Some(v6),
                        port: bound,
                    });
                }
                Err(e)
                    if port == 0
                        && epics_base_rs::net::port_held(&e)
                        && tries < EPHEMERAL_TRIES =>
                {
                    debug!("a v6 companion's UDP port is held; choosing another search port");
                    tries += 1;
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// The interfaces whose broadcasts `auto_beacon` adds, pvxs
    /// `expandAddrList` over the expanded list (`config.cpp:284-308`): the
    /// default's `0.0.0.0`, the v4 entries, and on Linux `[::]` as
    /// `0.0.0.0`.
    pub(crate) fn bcast_ifaces(&self) -> Vec<Ipv4Addr> {
        if self.addrs.is_empty() {
            return vec![Ipv4Addr::UNSPECIFIED];
        }
        self.addrs
            .iter()
            .filter_map(|a| match a.ip() {
                IpAddr::V4(v4) => Some(v4),
                IpAddr::V6(v6) if cfg!(target_os = "linux") && v6.is_unspecified() => {
                    Some(Ipv4Addr::UNSPECIFIED)
                }
                IpAddr::V6(_) => None,
            })
            .collect()
    }
}

/// A server's search listeners, pvxs's `Server::Pvt::listeners`: on its v4
/// collector, its v6 one, or both, every one on [`Self::port`].
pub(crate) struct SearchListeners {
    pub(crate) v4: Option<SearchListener>,
    pub(crate) v6: Option<SearchListener>,
    pub(crate) port: u16,
}

#[cfg(test)]
thread_local! {
    /// Called with each number [`ServerInterfaces::listen`] is about to
    /// take on v6.
    pub(crate) static BEFORE_V6_BIND: std::cell::RefCell<Option<Box<dyn FnMut(u16)>>> =
        const { std::cell::RefCell::new(None) };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::IfaceMap;
    use source_guard::{Comments, production};
    use std::collections::HashSet;

    /// A message claiming more than the datagram holds ends the datagram,
    /// however close to `u32::MAX` its length is.
    #[test]
    fn a_message_longer_than_its_datagram_ends_it() {
        for len in [0xFFFF_FFF8u32, 0xFFFF_FFFF] {
            let mut wire = vec![0xCA, 0x02, 0x00, 0x00];
            wire.extend_from_slice(&len.to_le_bytes());
            wire.extend_from_slice(&[0; 16]);
            let out = process_search_datagram(
                None,
                &[],
                &wire,
                "127.0.0.1:5076".parse().unwrap(),
                Ipv4Addr::LOCALHOST,
                Origin::Direct,
            );
            assert!(out.is_empty(), "length {len:#x}");
        }
    }

    /// The GUID is drawn, not defaulted. `[0u8; 12]` is what
    /// `PvaServerConfig::default()` carries, so a `random_guid` that silently
    /// produced it would look like a server that simply had not been stamped.
    #[test]
    fn a_drawn_guid_is_not_the_default_zeros() {
        let guid = random_guid().expect("this host has an entropy source");
        assert_ne!(guid, [0u8; 12], "a drawn GUID must not be the zero default");
        assert!(
            guid.iter().any(|&b| b != guid[0]),
            "12 identical bytes is not a draw: {guid:?}"
        );
    }

    /// Two draws in one process differ — and that is the assertion the old
    /// time+PID fallback would have failed on RTEMS specifically.
    ///
    /// The fallback packed `SystemTime::now()` nanos into bytes 0..8 and the
    /// PID into 8..12. One process has one PID, so two draws differed *only*
    /// by the clock; under EPICS base's fixed RTEMS boot wall-clock
    /// (`posix/rtems_init.c:958-966`) plus a coarse tick, two draws in the same tick
    /// were byte-identical. Drawing many times in a tight loop is what makes
    /// that mechanism visible on any host: a clock-derived GUID collides here,
    /// an entropy-derived one does not.
    #[test]
    fn draws_in_one_process_do_not_collide() {
        const DRAWS: usize = 256;
        let mut seen = HashSet::new();
        for _ in 0..DRAWS {
            let guid = random_guid().expect("this host has an entropy source");
            assert!(
                seen.insert(guid),
                "two GUIDs collided within one process: {guid:?}"
            );
        }
        assert_eq!(seen.len(), DRAWS);
    }

    /// **Proven by inspection, pinned by source guard.** The RTEMS arm cannot
    /// be executed on this host, so what is testable here is that it *exists*
    /// and is selected by the target rather than by the family.
    ///
    /// That distinction is the whole defect: `target_family = "unix"` holds
    /// for RTEMS, so a bare `#[cfg(unix)]` arm would silently route it into a
    /// `/dev/urandom` open it does not provide. A future
    /// "simplification" that merges the arms back together must fail here
    /// rather than on a board.
    #[test]
    fn rtems_selects_entropy_by_target_not_by_family() {
        let prod = production(include_str!("search_engine.rs"), Comments::Strip);
        assert_eq!(
            prod.matches(r#"#[cfg(target_os = "rtems")]"#).count(),
            1,
            "RTEMS must have an entropy arm of its own"
        );
        assert!(
            prod.contains("libc::getentropy("),
            "the RTEMS arm must call getentropy, which reports failure, \
             and not arc4random_buf, which returns void"
        );
        assert_eq!(
            prod.matches(r#"#[cfg(all(unix, not(target_os = "rtems")))]"#)
                .count(),
            1,
            "the /dev/urandom arm must exclude RTEMS explicitly"
        );
        assert_eq!(
            prod.matches(r#"#[cfg(unix)]"#).count(),
            0,
            "a bare cfg(unix) arm would capture RTEMS again — that is the defect"
        );
    }

    /// `FromOriginTag` and `Forwarded` are `cfg`-gated off every embedded
    /// target, and this pins the fact that makes that sound: only the
    /// collector names them, each under the same gate, and every server
    /// responder answers with the origin it was handed. They carry pvxs's
    /// anti-loop rule and its refusal of an `isAny()` reply address
    /// (`udp_collector.cpp:367-371`); a responder that picked an origin of its
    /// own fails here, on a host, rather than as a forwarding loop on a board.
    #[test]
    fn only_the_collector_names_a_forwarded_origin() {
        for (file, src) in [
            ("blocking.rs", include_str!("blocking.rs")),
            ("reactor.rs", include_str!("reactor.rs")),
            ("serving.rs", include_str!("serving.rs")),
            ("udp.rs", include_str!("udp.rs")),
        ] {
            assert_eq!(
                production(src, Comments::Strip).matches("Origin::").count(),
                0,
                "{file} picks a SEARCH origin; only the collector may"
            );
        }
        let collector = production(include_str!("../udp_collector.rs"), Comments::Strip);
        for (named, arm) in [
            ("Origin::Forwarded", "Arrival::Group => (Origin::Forwarded"),
            (
                "Origin::FromOriginTag",
                "Arrival::Tagged(ip) => (Origin::FromOriginTag",
            ),
        ] {
            assert_eq!(collector.matches(named).count(), 1, "{named}");
            assert!(
                collector.contains(&format!(
                    "#[cfg(not(epics_embedded_target))]\n                {arm}"
                )),
                "`{named}` must sit under cfg(not(epics_embedded_target))"
            );
        }
    }

    /// No arm may substitute a derived value for entropy it could not get.
    /// The removed fallback built the GUID from `SystemTime::now()` and
    /// `process::id()`; neither may reappear anywhere in this module, on any
    /// platform, because a near-deterministic GUID fails silently at every
    /// consumer (see [`random_guid`]) while an error does not.
    #[test]
    fn no_arm_derives_a_guid_instead_of_drawing_one() {
        // `Strip`, because the doc on `random_guid` names the removed
        // fallback in order to explain why it is gone — the guard is about
        // what the code does, not about what it documents.
        let prod = production(include_str!("search_engine.rs"), Comments::Strip);
        for banned in ["SystemTime::now", "process::id", "UNIX_EPOCH"] {
            assert_eq!(
                prod.matches(banned).count(),
                0,
                "`{banned}` is a GUID fallback returning: entropy failure must \
                 propagate as an error, not become a guessable identity"
            );
        }
    }

    #[cfg(not(epics_embedded_target))]
    mod loopback_class_tests {
        use super::*;
        use crate::proto::Command;

        // `classify_loopback_datagram` must route a loopback datagram by its
        // first PVA header exactly like pvxs `udp_collector.cpp::process_one`
        // — a malformed/non-local CMD_ORIGIN_TAG is dropped, a valid tag is
        // peeled, and only a genuinely untagged CMD_SEARCH enters the
        // `Forwarded` path. The prior code collapsed every
        // `try_peel_origin_tag == None` reason (including a malformed tag) into
        // `Forwarded`, so a `[malformed ORIGIN_TAG][valid SEARCH]` packet
        // skipped the bad tag and still reached the SEARCH matcher.

        /// Build a `CMD_ORIGIN_TAG` header (little-endian application frame)
        /// declaring `payload_len` payload bytes. Used to forge malformed
        /// tags whose declared length differs from the bytes that follow.
        fn origin_tag_header(payload_len: u32) -> [u8; PvaHeader::SIZE] {
            PvaHeader::application(
                false,
                ByteOrder::Little,
                Command::OriginTag.code(),
                payload_len,
            )
            .encode()
        }

        fn valid_search_bytes() -> Vec<u8> {
            PvaCodec { big_endian: false }.build_search(7, 42, "MY:PV", [127, 0, 0, 1], 9999, false)
        }

        #[test]
        fn classify_bare_unprefixed_search_is_forwarded() {
            let local = HashSet::new();
            let search = valid_search_bytes();
            assert_eq!(
                classify_loopback_datagram(&search, &local),
                LoopbackClass::BareSearch,
                "an untagged CMD_SEARCH on the loopback socket must be Forwarded"
            );
        }

        #[test]
        fn classify_valid_wildcard_origin_tag_peels_to_unspecified() {
            let local = HashSet::new();
            let mut dg = PvaCodec::build_origin_tag_prefix(Ipv4Addr::UNSPECIFIED).to_vec();
            let search = valid_search_bytes();
            dg.extend_from_slice(&search);
            assert_eq!(
                classify_loopback_datagram(&dg, &local),
                LoopbackClass::OriginTag {
                    reply_iface_ip: Ipv4Addr::UNSPECIFIED,
                    inner: &search,
                },
                "wildcard-origin tag must peel with the UNSPECIFIED reply sentinel"
            );
        }

        #[test]
        fn classify_valid_local_origin_tag_peels_to_iface_ip() {
            let iface = Ipv4Addr::new(192, 168, 99, 10);
            let local: HashSet<Ipv4Addr> = [iface].into_iter().collect();
            let mut dg = PvaCodec::build_origin_tag_prefix(iface).to_vec();
            let search = valid_search_bytes();
            dg.extend_from_slice(&search);
            assert_eq!(
                classify_loopback_datagram(&dg, &local),
                LoopbackClass::OriginTag {
                    reply_iface_ip: iface,
                    inner: &search,
                },
                "a tag whose origin is one of our interfaces must peel and pin that NIC"
            );
        }

        #[test]
        fn classify_non_local_origin_tag_is_dropped() {
            // Origin is a concrete address that is NOT in our interface set.
            let local: HashSet<Ipv4Addr> = [Ipv4Addr::new(192, 168, 99, 10)].into_iter().collect();
            let foreign = Ipv4Addr::new(203, 0, 113, 7);
            let mut dg = PvaCodec::build_origin_tag_prefix(foreign).to_vec();
            dg.extend_from_slice(&valid_search_bytes());
            assert_eq!(
                classify_loopback_datagram(&dg, &local),
                LoopbackClass::Drop,
                "a tag whose origin is not a local interface must be dropped (pvxs warns + ignores)"
            );
        }

        #[test]
        fn classify_malformed_origin_tag_with_trailing_search_is_dropped() {
            // First header claims CMD_ORIGIN_TAG with payload_length=8 (< the
            // 16-byte minimum), then 8 junk bytes, then a fully valid SEARCH.
            // The old code took the `None => Forwarded` branch and the
            // header-by-header scanner then skipped the bad tag and answered
            // the SEARCH. pvxs stops at the malformed tag.
            let mut dg = origin_tag_header(8).to_vec();
            dg.extend_from_slice(&[0u8; 8]);
            dg.extend_from_slice(&valid_search_bytes());
            let local = HashSet::new();
            assert_eq!(
                classify_loopback_datagram(&dg, &local),
                LoopbackClass::Drop,
                "a malformed ORIGIN_TAG must drop the whole datagram, not expose the inner SEARCH"
            );
        }

        #[test]
        fn classify_truncated_origin_tag_is_dropped() {
            // Header declares a 16-byte origin payload but only 10 bytes
            // follow, so the datagram is shorter than the declared tag.
            let mut dg = origin_tag_header(16).to_vec();
            dg.extend_from_slice(&[0u8; 10]);
            let local = HashSet::new();
            assert_eq!(
                classify_loopback_datagram(&dg, &local),
                LoopbackClass::Drop,
                "a truncated ORIGIN_TAG must be dropped"
            );
        }

        #[test]
        fn classify_short_and_non_search_first_header_are_dropped() {
            let local = HashSet::new();
            // Too short to even decode a header.
            assert_eq!(
                classify_loopback_datagram(&[], &local),
                LoopbackClass::Drop,
                "empty datagram must be dropped"
            );
            assert_eq!(
                classify_loopback_datagram(&[0xCA, 0x02, 0x00], &local),
                LoopbackClass::Drop,
                "sub-header datagram must be dropped"
            );
            // A first header that is neither SEARCH nor ORIGIN_TAG (here
            // SEARCH_RESPONSE) is not part of the forwarding contract.
            let other =
                PvaHeader::application(true, ByteOrder::Little, Command::SearchResponse.code(), 0)
                    .encode();
            assert_eq!(
                classify_loopback_datagram(&other, &local),
                LoopbackClass::Drop,
                "a non-SEARCH, non-ORIGIN_TAG first header must be dropped"
            );
        }
    }

    /// A multicast entry whose `@iface` owns no address fails the start
    /// with pvxs's text, which `pvxsBaseRegistrar` prints.
    #[test]
    fn a_multicast_interface_on_an_addressless_iface_fails() {
        let intf = [crate::config::Endpoint::parse("239.3.3.6@nosuch", 0).unwrap()];
        let err = ServerInterfaces::new(
            &intf,
            &[],
            false,
            &IfaceMap::of_v4(&[(Ipv4Addr::new(10, 9, 0, 1), 2)]),
        )
        .unwrap_err();
        assert_eq!(
            err.to_string(),
            "Error resolving \"<>\" : nodename nor servname provided, or not known"
        );
    }

    /// A group's `@address` is the interface that holds it, and none while
    /// nobody does: `EPICS_PVAS_INTF_ADDR_LIST` may name one that comes later.
    #[test]
    fn a_group_interface_at_an_address_nobody_holds_takes_the_wildcard() {
        let held = Ipv4Addr::new(10, 9, 0, 1);
        let map = IfaceMap::of_v4(&[(held, 2)]);
        let any = Ipv4Addr::UNSPECIFIED;
        for (entry, bind, join) in [
            ("239.3.3.6@10.9.0.1", held, held),
            ("239.3.3.6@192.0.2.7", any, any),
            ("239.3.3.6@fd00::dead", any, any),
        ] {
            let got = ServerInterfaces::new(&intf(&[entry]), &[], false, &map).unwrap();
            assert_eq!(got.addrs, [SocketAddr::from((bind, 0))], "{entry}");
            assert_eq!(got.groups, [(Ipv4Addr::new(239, 3, 3, 6), join)], "{entry}");
        }
        for entry in ["[ff02::42:1]@192.0.2.7", "[ff02::42:1]@fd00::dead"] {
            let got = ServerInterfaces::new(&intf(&[entry]), &[], false, &map).unwrap();
            let any = SocketAddr::from((Ipv6Addr::UNSPECIFIED, 0));
            assert_eq!((got.addrs, got.groups_v6[0].1), (vec![any], 0), "{entry}");
        }
    }

    /// Interfaces that cannot be read do not count as held by nobody; a list
    /// that needs none of them resolves all the same.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_group_interface_that_cannot_be_looked_up_is_an_error() {
        if own_process::rerun_with_env(&[("EPICS_PVA_ADDR_LIST", None::<&str>)]) {
            return;
        }
        let on_iface = ["239.3.3.6@192.0.2.7", "[ff02::42:1]@fd00::dead"].map(|e| intf(&[e]));
        let plain = intf(&["127.0.0.1", "239.3.3.6", "[::1]"]);
        let resolve = |list: &[_]| ServerInterfaces::resolve(list, &[], false);
        assert!(on_iface.iter().all(|list| resolve(list).is_ok()));
        let _held = own_process::NoFdLeft::hold();
        for list in &on_iface {
            let e = resolve(list).expect_err("no descriptor left");
            assert_eq!(e.raw_os_error(), Some(libc::EMFILE), "{list:?}");
        }
        assert_eq!(resolve(&plain).unwrap().addrs.len(), 3);
    }

    /// A link-local address has the interface its entry names as its scope;
    /// one of any other kind needs none.
    #[test]
    fn a_link_local_interface_is_listed_with_its_scope() {
        let map = IfaceMap::from_ifaces(vec![crate::config::iface::Iface {
            name: "v6only".into(),
            index: 7,
            v4: Vec::new(),
            bcast: Vec::new(),
            v6: vec!["fe80::7".parse().unwrap()],
        }]);
        let v6 = |ip: &str, port, scope| {
            SocketAddr::V6(std::net::SocketAddrV6::new(
                ip.parse().unwrap(),
                port,
                0,
                scope,
            ))
        };
        let scoped = crate::config::Endpoint {
            addr: v6("fe80::1", 0, 3),
            ttl: -1,
            iface: Some("v6only".into()),
            scoped: false,
        };
        for (entry, want) in [
            (vec![scoped], v6("fe80::1", 0, 7)),
            (intf(&["[fe80::1]@v6only"]), v6("fe80::1", 0, 7)),
            (intf(&["[fe80::1]:9@v6only"]), v6("fe80::1", 9, 7)),
            (intf(&["[fe80::1]@fe80::7"]), v6("fe80::1", 0, 7)),
            (intf(&["[fd00::1]@v6only"]), v6("fd00::1", 0, 0)),
            (intf(&["[ff02::42:1]@fe80::7"]), v6("fe80::7", 0, 7)),
            (intf(&["[ff02::42:1]@v6only"]), v6("fe80::7", 0, 7)),
        ] {
            let got = ServerInterfaces::new(&entry, &[], false, &map).unwrap();
            assert_eq!(got.addrs, [want]);
            assert!(got.groups_v6.iter().all(|&(_, index)| index == 7));
        }
    }

    /// pvxs `Config::expand` (`config.cpp:497-509`) for
    /// `EPICS_PVAS_INTF_ADDR_LIST=224.0.9.17`: the group adds the wildcard,
    /// so every destination is listened for and joined on `INADDR_ANY`.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_multicast_interface_without_iface_adds_the_wildcard() {
        let group = Ipv4Addr::new(224, 0, 9, 17);
        let intf = [crate::config::Endpoint::parse("224.0.9.17", 0).unwrap()];
        let got = ServerInterfaces::new(
            &intf,
            &[],
            true,
            &IfaceMap::of_v4(&[(Ipv4Addr::new(10, 9, 0, 1), 2)]),
        )
        .unwrap();
        assert_eq!(
            got,
            ServerInterfaces {
                addrs: vec![SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0))],
                listeners: vec![SocketAddr::from((Ipv4Addr::UNSPECIFIED, 0))],
                groups: vec![(group, Ipv4Addr::UNSPECIFIED)],
                ..Default::default()
            }
        );
        assert!(got.any());
    }

    /// `127.0.0.1 224.0.9.17@<iface>`: the group adds its interface's
    /// address, whose broadcast is then listened for, and is joined there.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_multicast_interface_with_iface_adds_that_address() {
        let (group, nic) = (Ipv4Addr::new(224, 0, 9, 17), Ipv4Addr::new(10, 9, 0, 1));
        let intf = intf(&["127.0.0.1", "224.0.9.17@n0"]);
        let got = ServerInterfaces::new(&intf, &[], false, &IfaceMap::of_v4(&[(nic, 2)])).unwrap();
        let addrs = vec![
            SocketAddr::from((Ipv4Addr::LOCALHOST, 0)),
            SocketAddr::from((nic, 0)),
        ];
        assert_eq!(
            got,
            ServerInterfaces {
                listeners: addrs.clone(),
                addrs,
                groups: vec![(group, nic)],
                ..Default::default()
            }
        );
        assert!(!got.any());
        let bcast = Ipv4Addr::new(10, 9, 0, 255);
        let d0 = epics_base_rs::net::IfaceInfo {
            index: 2,
            name: "d0".into(),
            ip: nic,
            netmask: Ipv4Addr::new(255, 255, 255, 0),
            broadcast: Some(bcast),
            up_non_loopback: true,
        };
        assert_eq!(
            got.v4_dests(&[d0]),
            Dests::Only(
                [Ipv4Addr::LOCALHOST, nic, bcast, group]
                    .map(IpAddr::V4)
                    .to_vec()
            )
        );
    }

    /// `addGroups` (`config.cpp:310-335`) runs only under `auto_beacon`, and
    /// a modifier-less beacon group is joined on every external NIC.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn beacon_groups_join_only_under_auto_beacon() {
        let nics = [
            (Ipv4Addr::new(10, 9, 0, 1), 2),
            (Ipv4Addr::new(10, 8, 0, 1), 3),
        ];
        let map = IfaceMap::of_v4(&nics);
        let dests = [crate::config::Endpoint::parse("224.0.7.7", 5076).unwrap()];
        let group = Ipv4Addr::new(224, 0, 7, 7);
        assert!(
            ServerInterfaces::new(&[], &dests, false, &map)
                .unwrap()
                .groups
                .is_empty()
        );
        let got = ServerInterfaces::new(&[], &dests, true, &map).unwrap();
        assert_eq!(got.groups, vec![(group, nics[0].0), (group, nics[1].0)]);
        assert!(got.addrs.is_empty() && got.any());
    }

    /// The client's joins, pvxs `Config::expand` (`config.cpp:640-643`):
    /// listed interface groups always, address-list groups only under
    /// `autoAddrList`, a modifier-less one on every external interface in
    /// both families, an `@iface` one there alone; unicast joins nothing.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn address_list_groups_join_only_under_auto_addr_list() {
        let nics = [
            (Ipv4Addr::LOCALHOST, 1),
            (Ipv4Addr::new(10, 9, 0, 1), 2),
            (Ipv4Addr::UNSPECIFIED, 3),
        ];
        let map = IfaceMap::of_v4(&nics);
        let addr_list = intf(&["224.0.2.3", "239.1.1.1@n0", "ff02::42", "10.0.0.7"]);
        let listed = intf(&["224.0.9.9", "10.9.0.1"]);
        let (g, e, l) = (
            Ipv4Addr::new(224, 0, 2, 3),
            Ipv4Addr::new(239, 1, 1, 1),
            Ipv4Addr::new(224, 0, 9, 9),
        );
        let v6: Ipv6Addr = "ff02::42".parse().unwrap();
        let off = McastJoins::new(&listed, &addr_list, false, &map);
        assert_eq!(
            off,
            McastJoins {
                v4: vec![(l, Ipv4Addr::UNSPECIFIED)],
                v6: Vec::new(),
            }
        );
        let on = McastJoins::new(&listed, &addr_list, true, &map);
        assert_eq!(
            on,
            McastJoins {
                v4: vec![
                    (l, Ipv4Addr::UNSPECIFIED),
                    (g, nics[0].0),
                    (g, nics[1].0),
                    (g, nics[2].0),
                    (e, Ipv4Addr::LOCALHOST),
                ],
                v6: vec![(v6, 1), (v6, 2), (v6, 3)],
            }
        );
    }

    fn intf(list: &[&str]) -> Vec<crate::config::Endpoint> {
        list.iter()
            .map(|t| crate::config::Endpoint::parse(t, 0).unwrap())
            .collect()
    }

    /// Which collectors each `EPICS_PVAS_INTF_ADDR_LIST` opens, and whose
    /// broadcasts `auto_beacon` adds, per pvxs `onSearch` per entry
    /// (`server.cpp:411-437`) and `expandAddrList` (`config.cpp:284-308`).
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn each_interface_list_opens_the_families_pvxs_opens() {
        let any = Ipv4Addr::UNSPECIFIED;
        let linux_any: Vec<Ipv4Addr> = if cfg!(target_os = "linux") {
            vec![any]
        } else {
            Vec::new()
        };
        let only = |dest: Ipv6Addr| Some(Dests::Only(vec![IpAddr::V6(dest)]));
        let cases: [(&[&str], bool, bool, Option<Dests>, Vec<Ipv4Addr>); 5] = [
            (&[], true, true, None, vec![any]),
            (&["127.0.0.1"], true, false, None, vec![Ipv4Addr::LOCALHOST]),
            (&["[::]"], false, false, Some(Dests::Any), linux_any.clone()),
            (
                &["::1"],
                false,
                false,
                only(Ipv6Addr::LOCALHOST),
                Vec::new(),
            ),
            (
                &["0.0.0.0", "[::]"],
                true,
                true,
                Some(Dests::Any),
                [vec![any], linux_any].concat(),
            ),
        ];
        for (list, has_v4, wildcard, listen, bcast) in cases {
            let got = ServerInterfaces::new(&intf(list), &[], true, &IfaceMap::default()).unwrap();
            assert_eq!(got.has_v4(), has_v4, "{list:?}");
            assert_eq!(got.has_v4() && got.any(), wildcard, "{list:?}");
            assert_eq!(got.v6(), listen, "{list:?}");
            assert_eq!(got.bcast_ifaces(), bcast, "{list:?}");
        }
    }

    /// A v6 group entry joins on its `@iface` index, else 0, and adds the
    /// iface's address or the v6 wildcard (`config.cpp:497-509`); a v6
    /// beacon group joins on every external NIC under `auto_beacon`
    /// (`addGroups`).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_v6_group_joins_on_its_interface_index() {
        let group: Ipv6Addr = "ff02::42:1".parse().unwrap();
        let host = IfaceMap::current();
        let got = ServerInterfaces::new(&intf(&["[ff02::42:1]@lo"]), &[], false, &host).unwrap();
        assert_eq!(got.addrs, vec![SocketAddr::from((Ipv4Addr::LOCALHOST, 0))]);
        assert_eq!(got.groups_v6, vec![(group, host.index_of("lo").unwrap())]);
        let got = ServerInterfaces::new(&intf(&["[ff02::42:1]"]), &[], false, &host).unwrap();
        assert_eq!(
            got.addrs,
            vec![SocketAddr::from((Ipv6Addr::UNSPECIFIED, 0))]
        );
        assert_eq!(got.groups_v6, vec![(group, 0)]);
        assert!(!got.has_v4());
        let dests = intf(&["[ff02::42:1]"]);
        let nics = [
            (Ipv4Addr::new(10, 9, 0, 1), 2),
            (Ipv4Addr::new(10, 8, 0, 1), 3),
        ];
        let got = ServerInterfaces::new(&[], &dests, true, &IfaceMap::of_v4(&nics)).unwrap();
        assert_eq!(got.groups_v6, vec![(group, 2), (group, 3)]);
        assert!(got.groups.is_empty() && got.has_v4());
    }

    /// pvxs classifies against every address of the arrival interface
    /// (`udp_collector.cpp:286-313`). An aliased interface carries several; a
    /// map holding one of them read a SEARCH to another as broadcast, so it
    /// was never forwarded to the servers sharing the port.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn classify_reads_every_address_of_the_arrival_interface() {
        let nic = |index, ip: [u8; 4], broadcast: Option<[u8; 4]>| epics_base_rs::net::IfaceInfo {
            index,
            name: format!("if{index}"),
            ip: ip.into(),
            netmask: Ipv4Addr::new(255, 255, 255, 0),
            broadcast: broadcast.map(Into::into),
            up_non_loopback: true,
        };
        let ifaces = [
            nic(2, [10, 0, 0, 1], Some([10, 0, 0, 255])),
            nic(2, [10, 0, 1, 1], Some([10, 0, 1, 255])),
            nic(3, [10, 9, 0, 1], None),
        ];
        let routes = IfaceRoutes::new(&ifaces);
        let on = |dest: [u8; 4], index| routes.classify(dest.into(), index);
        let ip = |o: [u8; 4]| Ipv4Addr::from(o);
        assert_eq!(on([10, 0, 0, 1], 2), DestClass::Unicast(ip([10, 0, 0, 1])));
        assert_eq!(on([10, 0, 1, 1], 2), DestClass::Unicast(ip([10, 0, 1, 1])));
        assert_eq!(
            on([10, 0, 1, 255], 2),
            DestClass::Broadcast(ip([10, 0, 1, 1]))
        );
        assert_eq!(
            on([10, 0, 0, 255], 2),
            DestClass::Broadcast(ip([10, 0, 0, 1]))
        );
        // Another interface's address arriving here is no unicast to it.
        assert_eq!(
            on([10, 9, 0, 1], 2),
            DestClass::Broadcast(ip([10, 0, 0, 1]))
        );
        assert_eq!(on([10, 9, 0, 1], 3), DestClass::Unicast(ip([10, 9, 0, 1])));
        // An index the map does not know: any local address is unicast.
        assert_eq!(on([10, 0, 1, 1], 9), DestClass::Unicast(ip([10, 0, 1, 1])));
        assert_eq!(
            on([224, 0, 7, 7], 9),
            DestClass::Broadcast(Ipv4Addr::UNSPECIFIED)
        );
    }
    /// A NIC's addresses in pvxs's map order, `s_addr` as a native integer,
    /// whatever order the host lists them in: a group is answered from the
    /// first, a shared broadcast from the last.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn a_nics_addresses_take_pvxs_map_order() {
        let nic = |ip: [u8; 4]| epics_base_rs::net::IfaceInfo {
            index: 2,
            name: "if2".into(),
            ip: ip.into(),
            netmask: Ipv4Addr::new(255, 255, 0, 0),
            broadcast: Some(Ipv4Addr::new(10, 0, 255, 255)),
            up_non_loopback: true,
        };
        let (a, b) = ([10, 0, 0, 2], [10, 0, 1, 1]);
        let (first, last) = if cfg!(target_endian = "little") {
            (b, a)
        } else {
            (a, b)
        };
        for ifaces in [[nic(a), nic(b)], [nic(b), nic(a)]] {
            let routes = IfaceRoutes::new(&ifaces);
            let on = |dest: [u8; 4]| routes.classify(dest.into(), 2);
            assert_eq!(on([224, 0, 2, 3]), DestClass::Broadcast(first.into()));
            assert_eq!(on([10, 0, 255, 255]), DestClass::Broadcast(last.into()));
        }
    }

    /// pvxs forwards a SEARCH by its destination alone
    /// (`udp_collector.cpp:286-306`, `:385-396`): an address of the arrival
    /// interface is `Forwarding`, loopback's included; its broadcast or a
    /// group is not.
    #[cfg(not(epics_embedded_target))]
    #[test]
    fn classify_reads_the_destination_not_the_flag() {
        let nic = |index, ip: [u8; 4], broadcast: Option<[u8; 4]>| epics_base_rs::net::IfaceInfo {
            index,
            name: format!("if{index}"),
            ip: ip.into(),
            netmask: Ipv4Addr::new(255, 255, 255, 0),
            broadcast: broadcast.map(Into::into),
            up_non_loopback: index != 1,
        };
        let ifaces = [
            nic(1, [127, 0, 0, 1], None),
            nic(2, [10, 0, 0, 1], Some([10, 0, 0, 255])),
        ];
        let routes = IfaceRoutes::new(&ifaces);
        let unicast = |dest: [u8; 4], index| {
            routes.classify(dest.into(), index) == DestClass::Unicast(dest.into())
        };
        assert!(unicast([10, 0, 0, 1], 2));
        assert!(unicast([127, 0, 0, 1], 1));
        assert!(!unicast([10, 0, 0, 255], 2));
        assert!(!unicast([224, 0, 2, 3], 2));
    }
}
