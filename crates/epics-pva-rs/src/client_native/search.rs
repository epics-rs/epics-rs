//! UDP search subsystem.
//!
//! Resolves a PV name → server `SocketAddr` by broadcasting a SEARCH
//! request and reading the SEARCH_RESPONSE. Honours the standard EPICS
//! environment variables:
//!
//! - `EPICS_PVA_ADDR_LIST` — comma/whitespace-separated address list
//! - `EPICS_PVA_AUTO_ADDR_LIST` — `YES`/`NO` (default `YES`); add discovered
//!   broadcast addresses
//! - `EPICS_PVA_BROADCAST_PORT` — UDP port to send to (default 5076)

use std::collections::HashSet;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::time::{Duration, Instant};

use epics_base_rs::net::{AsyncUdpV4, PortUse};
// The seam, not `tokio::time`: `exec_backend` is selected on a host build by
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, and this module is compiled into one
// — its gate is `not(epics_embedded_target)`, which is a different question.
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::runtime::time::{deadline_after, deadline_from_now};
use tracing::debug;

use crate::codec::{PvaCodec, SearchFrame};
use crate::config::Endpoint;
use crate::error::{PvaError, PvaResult};

use super::decode::{PeerRole, decode_search_response, try_parse_frame_role};
use super::search_engine::{Egress, advertised_server, egress, nic_broadcasts, read_ifaces};

/// Parse `EPICS_PVA_ADDR_LIST` style strings into a list of `SocketAddr`.
///
/// The grammar of [`crate::config::env::parse_addr_list`]: entries are
/// **whitespace-separated** (pvxs `split_addr_into`, config.cpp:151-183);
/// the comma is per-entry multicast-TTL syntax (`<addr>,<ttl>@<iface>`),
/// never a list separator. Plain IPs get `EPICS_PVA_BROADCAST_PORT`
/// appended; `host:port` and bare hostnames resolve via DNS, IPv4
/// preferred. `$(VAR)`/`${VAR}` refs are expanded first (PVA-466).
pub fn parse_addr_list(env: &str) -> Vec<SocketAddr> {
    crate::config::env::parse_addr_list(env)
}

pub fn default_broadcast_port() -> u16 {
    crate::config::env::broadcast_port()
}

pub fn default_server_port() -> u16 {
    crate::config::env::server_port()
}

fn auto_addr_list_enabled() -> bool {
    crate::config::env::auto_addr_list_enabled()
}

/// Build a list of UDP destinations to broadcast SEARCH to.
pub fn build_search_targets(extra: &[SocketAddr]) -> Vec<SocketAddr> {
    let mut seen = HashSet::new();
    let mut targets = crate::config::env::fixed_addrs(&search_endpoints(extra));
    targets.retain(|a| seen.insert(*a));
    targets
}

/// [`build_search_targets`] with each entry's `,ttl`/`@iface`, which a
/// multicast destination is sent with.
fn search_endpoints(extra: &[SocketAddr]) -> Vec<Endpoint> {
    let mut targets: Vec<Endpoint> = extra.iter().copied().map(Endpoint::from).collect();
    if let Some(env) = epics_base_rs::runtime::env::get_lossy("EPICS_PVA_ADDR_LIST") {
        targets.extend(crate::config::env::split_addr_list(
            "EPICS_PVA_ADDR_LIST",
            &env,
            default_broadcast_port(),
        ));
    }

    if auto_addr_list_enabled() {
        // Auto: limited broadcast 255.255.255.255 (works on most LANs without
        // requiring per-NIC bookkeeping). Multi-NIC users can add EPICS_PVA_ADDR_LIST.
        targets.push(
            SocketAddr::new(IpAddr::V4(Ipv4Addr::BROADCAST), default_broadcast_port()).into(),
        );
    }

    crate::config::env::dedup_endpoints(targets)
}

/// Bind the SEARCH socket: `local_addrs().first()` is the wildcard one the
/// replies come to, on any interface. `Exclusive`: pvxs binds its search
/// socket with no reuse options (`client.cpp:578-590`).
fn bind_broadcast_socket() -> PvaResult<AsyncUdpV4> {
    AsyncUdpV4::bind_ephemeral_same_port(PortUse::Exclusive, true)
        .map_err(|e| PvaError::ResourceExhausted(format!("cannot bind the SEARCH socket: {e}")))
}

/// Datagrams read after a deadline: what was in the socket's buffer came in
/// time. Linux's default 208 KiB holds about 280, and a flood refills it for
/// good.
const LATE_READS: u32 = 1024;

/// Send a SEARCH for `pv_name` and wait for a SEARCH_RESPONSE.
///
/// Retries with exponential-ish backoff up to `timeout`. If a response is
/// received before the deadline, returns the discovered server address.
pub async fn search(pv_name: &str, total_timeout: Duration) -> PvaResult<SocketAddr> {
    let socket = bind_broadcast_socket()?;
    let response_port = socket.local_addrs().first().map(|a| a.port()).unwrap_or(0);

    let mut frame = SearchFrame::new(&PvaCodec { big_endian: false });
    let targets = search_endpoints(&[]);
    if targets.is_empty() {
        return Err(PvaError::Protocol(
            "no search targets (set EPICS_PVA_ADDR_LIST or enable AUTO_ADDR_LIST)".into(),
        ));
    }

    let search_id = 1u32;
    let deadline = deadline_from_now(total_timeout);
    let mut sequence = 0u32;
    let mut attempt: u32 = 0;
    let mut buf = vec![0u8; 64 * 1024];
    let mut ifaces = None;

    loop {
        if Instant::now() >= deadline {
            return Err(PvaError::Timeout);
        }
        sequence = sequence.wrapping_add(1);

        // The address alone goes back, with no way to say it is a TLS port.
        frame.begin(sequence, &["tcp"]);
        frame.push(search_id, pv_name, usize::MAX);
        frame.finish();
        let bcasts = nic_broadcasts(&epics_base_rs::net::iface_v4::enumerate().unwrap_or_default());
        ifaces = read_ifaces(&targets).or(ifaces);
        for ep in &targets {
            let target = ep.addr;
            let unicast = match target.ip() {
                IpAddr::V4(ip) if ip.is_broadcast() => false,
                ip => !ip.is_multicast() && !bcasts.contains(&ip),
            };
            let pkt = frame.addressed(unicast, response_port);
            // The limited broadcast fans out per NIC. Per-subnet broadcast and
            // unicast targets go where the OS routes them.
            let result = match egress(ep, ifaces.as_ref()) {
                Err(e) => Err(e),
                Ok(Egress::GroupV4(to, iface)) => socket
                    .send_multicast_v4(pkt, to, ep.mcast_ttl(), iface)
                    .await
                    .map(|_| ()),
                Ok(Egress::Routed(SocketAddr::V4(v4))) if v4.ip().is_broadcast() => {
                    socket.fanout_to(pkt, target).await.map(|_| ())
                }
                Ok(Egress::Routed(to)) => socket.send_to(pkt, to).await.map(|_| ()),
                Ok(Egress::GroupV6(to, _)) => socket.send_to(pkt, to.into()).await.map(|_| ()),
            };
            // Non-fatal: a single bad NIC shouldn't kill the whole search.
            if let Err(e) = result {
                debug!("search send to {target} failed: {e}");
            }
        }

        let backoff = std::cmp::min(
            Duration::from_millis(100 << attempt.min(5)),
            Duration::from_secs(2),
        );
        let resend_at = std::cmp::min(deadline_after(Instant::now(), backoff), deadline);

        // Anything but the answer waits on for `resend_at`: pvxs resends only
        // on its search tick (`client.cpp:961-970`, `:1143-1160`).
        let mut late = 0;
        while late < LATE_READS {
            let wait = resend_at.saturating_duration_since(Instant::now());
            late += u32::from(wait.is_zero());
            match timeout(wait, socket.recv_from(&mut buf)).await {
                Ok(Ok((n, peer))) => {
                    // UDP SearchResponse/Beacon are server-originated — enforce
                    // the direction bit (pvxs `conn.cpp:160` parity). A UDP
                    // datagram must not be segmented (segment bits are TCP-only);
                    // pvxs drops a segmented UDP SEARCH_RESPONSE (client.cpp:
                    // 973-982).
                    if let Ok(Some((frame, _))) = try_parse_frame_role(&buf[..n], PeerRole::Client)
                        && frame.header.flags.unsegmented()
                        && let Ok(resp) = decode_search_response(&frame)
                        && resp.found
                        && resp.protocol == "tcp"
                        && resp.cids.contains(&search_id)
                    {
                        return Ok(advertised_server(resp.server_addr, peer));
                    }
                }
                Ok(Err(e)) => debug!("search recv error: {e}"),
                Err(_) => break,
            }
        }
        attempt = attempt.saturating_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_simple_list() {
        if own_process::rerun_with_env(&[("EPICS_PVA_BROADCAST_PORT", None::<&str>)]) {
            return;
        }
        // Whitespace-separated (pvxs `split_addr_into`): plain IPs get the
        // default broadcast port, `host:port` keeps its explicit port.
        let v = parse_addr_list("127.0.0.1 192.168.1.1:5076 10.0.0.1");
        assert_eq!(v.len(), 3);
        assert_eq!(v[0].port(), 5076);
        assert_eq!(v[1].port(), 5076);
        assert_eq!(v[1].ip(), IpAddr::V4(Ipv4Addr::new(192, 168, 1, 1)));
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_v6_group_on_two_interfaces_is_two_targets() {
        let lo = crate::config::IfaceMap::current().index_of("lo").unwrap();
        let on = |scope| {
            let group = std::net::Ipv6Addr::new(0xff02, 0, 0, 0, 0, 0, 0x42, 1);
            SocketAddr::V6(std::net::SocketAddrV6::new(group, 5076, 0, scope))
        };
        let targets = build_search_targets(&[on(lo), on(0), on(lo)]);
        assert_eq!(targets[..2], [on(lo), on(0)]);
        assert!(!targets[2..].contains(&on(lo)), "{targets:?}");
    }

    #[test]
    fn comma_is_endpoint_syntax_not_a_list_separator() {
        // The comma introduces a multicast TTL inside ONE endpoint
        // (`<addr>,<ttl>`), so `224.0.0.1,5` is a single address (TTL 5,
        // discarded by this addr-only parser), not two addresses.
        let v = parse_addr_list("224.0.0.1,5");
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].ip(), IpAddr::V4(Ipv4Addr::new(224, 0, 0, 1)));
        // A non-numeric "TTL" makes the whole token malformed → dropped,
        // matching pvxs (it does not silently treat the comma as a split).
        assert!(parse_addr_list("1.2.3.4,5.6.7.8").is_empty());
    }

    /// A datagram that does not answer the search sends nothing: the next
    /// SEARCH waits for its backoff.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_datagram_that_does_not_answer_brings_no_resend() {
        if own_process::rerun_with_env(&[("EPICS_PVA_AUTO_ADDR_LIST", "NO")]) {
            return;
        }
        let target = tokio::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("target");
        let list = target.local_addr().expect("target addr").to_string();
        // SAFETY: this is the test's own process, and nothing else runs yet.
        unsafe { own_process::set_in_own_process("EPICS_PVA_ADDR_LIST", list) };
        let mut searching = tokio::spawn(search("unanswered", Duration::from_millis(600)));
        let mut searches = 0usize;
        let mut buf = [0u8; 2048];
        let outcome = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            let outcome = loop {
                tokio::select! {
                    outcome = &mut searching => break outcome.expect("search task"),
                    got = target.recv_from(&mut buf) => {
                        let (_, from) = got.expect("recv");
                        searches += 1;
                        target.send_to(b"not a reply", from).await.expect("reply");
                    }
                }
            };
            // macOS delivers on loopback after the send returned, in order.
            let own = target.local_addr().expect("target addr");
            target.send_to(b"end", own).await.expect("the end");
            loop {
                match target.recv(&mut buf).await {
                    Ok(n) if &buf[..n] == b"end" => break outcome,
                    Ok(_) => searches += 1,
                    // Windows: a reply above met the search's closed socket.
                    Err(e) => assert_eq!(e.kind(), std::io::ErrorKind::ConnectionReset),
                }
            }
        })
        .await
        .expect("the search ends at its deadline");
        assert!(matches!(outcome, Err(PvaError::Timeout)));
        // Backoff sends at 0, 100 and 300 ms of a 600 ms search.
        assert!(searches <= 4, "{searches} SEARCHes in 600 ms");
    }

    /// A socket that never runs empty does not hold the search past its
    /// deadline. The answers are another search's, and long: they take
    /// longer to read than to send.
    #[epics_macros_rs::epics_test]
    async fn a_flooded_search_ends_at_its_deadline() {
        use std::sync::atomic::{AtomicBool, Ordering};
        if own_process::rerun_with_env(&[("EPICS_PVA_AUTO_ADDR_LIST", "NO")]) {
            return;
        }
        let target = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("target");
        let list = target.local_addr().expect("target addr").to_string();
        // SAFETY: this is the test's own process, and nothing else runs yet.
        unsafe { own_process::set_in_own_process("EPICS_PVA_ADDR_LIST", list) };
        // On its own thread: a search that never waits would keep the test's.
        let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
        let (tx, outcome) = tokio::sync::oneshot::channel();
        let searching = std::thread::spawn(move || {
            let _ = tx.send(bridge.block_on(search("unanswered", Duration::from_millis(600))));
        });
        let others: Vec<u32> = (2..300).collect();
        let answer = crate::server_native::search::build_search_response_proto(
            [0; 12],
            0,
            1,
            &others,
            crate::proto::ByteOrder::Little,
            "tcp",
        );
        let ended = std::sync::Arc::new(AtomicBool::new(false));
        let flood = std::thread::spawn({
            let ended = ended.clone();
            move || {
                let (_, from) = target.recv_from(&mut [0u8; 2048]).expect("the SEARCH");
                std::thread::scope(|senders| {
                    for _ in 0..8 {
                        senders.spawn(|| {
                            let sender = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
                                .expect("sender");
                            while !ended.load(Ordering::Relaxed) {
                                let _ = sender.send_to(&answer, from);
                            }
                        });
                    }
                });
            }
        });
        // Not all of it: a long flood has its gaps, which end the search too.
        let outcome = timeout(fact_budget::FACT_BUDGET / 6, outcome).await;
        ended.store(true, Ordering::Relaxed);
        flood.join().expect("flood");
        searching.join().expect("searching");
        let outcome = outcome.expect("the search ends at its deadline");
        assert!(matches!(outcome, Ok(Err(PvaError::Timeout))));
    }

    /// Each destination is told whether it was asked alone: a server answers
    /// a SEARCH marked unicast for the other servers of its host too.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_search_is_marked_unicast_for_a_unicast_destination_only() {
        if own_process::rerun_with_env(&[("EPICS_PVA_AUTO_ADDR_LIST", "NO")]) {
            return;
        }
        let alone = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("unicast target");
        let group = Ipv4Addr::new(224, 0, 9, 43);
        let member =
            std::net::UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("multicast target");
        member
            .join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
            .expect("join");
        let list = format!(
            "{} {group}:{}@127.0.0.1",
            alone.local_addr().expect("addr"),
            member.local_addr().expect("addr").port()
        );
        // SAFETY: this is the test's own process, and nothing else runs yet.
        unsafe { own_process::set_in_own_process("EPICS_PVA_ADDR_LIST", list) };
        let searching = tokio::spawn(search("flags", fact_budget::FACT_BUDGET));
        let [alone, member] = [alone, member].map(|target| {
            target
                .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .expect("read timeout");
            tokio::task::spawn_blocking(move || {
                let mut buf = [0u8; 2048];
                target.recv(&mut buf).expect("a SEARCH datagram");
                buf[12] & 0x80
            })
        });
        assert_eq!(alone.await.expect("unicast target"), 0x80);
        assert_eq!(member.await.expect("multicast target"), 0);
        searching.abort();
    }

    /// The address it returns is dialled in plaintext, so only a `tcp` reply
    /// gives one.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_reply_for_tls_does_not_answer_a_plaintext_search() {
        if own_process::rerun_with_env(&[("EPICS_PVA_AUTO_ADDR_LIST", "NO")]) {
            return;
        }
        let server = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("server");
        server
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .expect("read timeout");
        let list = server.local_addr().expect("addr").to_string();
        // SAFETY: this is the test's own process, and nothing else runs yet.
        unsafe { own_process::set_in_own_process("EPICS_PVA_ADDR_LIST", list) };
        let replying = tokio::task::spawn_blocking(move || {
            let mut buf = [0u8; 2048];
            let (_, client) = server.recv_from(&mut buf).expect("a SEARCH datagram");
            for (protocol, port) in [("tls", 5076), ("tcp", 5075)] {
                let reply = crate::server_native::search::build_search_response_proto(
                    [0x42; 12],
                    1,
                    port,
                    &[1],
                    crate::proto::ByteOrder::Little,
                    protocol,
                );
                server.send_to(&reply, client).expect("reply");
            }
        });
        let found = search("ONE:SHOT:PV", fact_budget::FACT_BUDGET).await;
        replying.await.expect("server");
        assert_eq!(found.expect("found").port(), 5075);
    }

    #[test]
    fn parse_skips_empty() {
        assert!(parse_addr_list("").is_empty());
        assert!(parse_addr_list("   ").is_empty());
        // Bare commas have no address part → no endpoints.
        assert!(parse_addr_list(" , ,").is_empty());
    }
}
