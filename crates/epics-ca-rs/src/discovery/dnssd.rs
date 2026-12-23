//! Unicast DNS-SD discovery — works across subnets / WAN.
//!
//! Implements the RFC 6763 lookup chain explicitly:
//!
//! 1. **PTR** query on the service-type name `_epics-ca._tcp.<zone>` —
//!    enumerates the service-instance names.
//! 2. **SRV** query on each `<instance>._epics-ca._tcp.<zone>` — yields
//!    the target host and the port a SEARCH is sent to for that instance (the
//!    server's UDP search port, equal to its TCP port in the default setup).
//! 3. **A** query on each SRV record's own `target()` hostname — yields the
//!    IPv4 addresses for *that* instance only; the client sends no SEARCH
//!    over IPv6.
//!
//! This layout matches the records emitted by `zone.rs`
//! (`ZoneSnippet`) and `dns_update.rs` (`DnsUpdater`) in this crate:
//! PTR lives at `_epics-ca._tcp.<zone>`, SRV/TXT at
//! `<instance>._epics-ca._tcp.<zone>`.
//!
//! Uses `hickory-resolver` configured from the system's DNS settings
//! (`/etc/resolv.conf` on Unix, registry on Windows).

#![cfg(feature = "discovery")]

use std::collections::HashSet;
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::timeout;
use futures_util::stream::{FuturesUnordered, StreamExt};
use hickory_resolver::TokioAsyncResolver;
use hickory_resolver::config::{ResolverConfig, ResolverOpts};
use hickory_resolver::proto::rr::{Name, RData, RecordType};

use super::Backend;

/// Cap on service instances processed from a single PTR answer. A
/// hostile or misconfigured zone could return thousands; each instance
/// costs an SRV + A round-trip, so an uncapped count turns
/// `discover()` into a DNS-amplification stall during client startup.
const MAX_INSTANCES: usize = 256;

/// Aggregate wall-clock budget for the whole of `discover()` — the PTR
/// query plus every per-instance SRV/A lookup. `discover()` runs
/// during `CaClient::new()`; this bounds how long an untrusted zone can
/// delay client construction regardless of instance count or per-query
/// latency.
const RESOLVE_BUDGET: Duration = Duration::from_secs(10);

/// Per-lookup timeout, so one unresponsive PTR/SRV/A query cannot
/// consume the entire `RESOLVE_BUDGET` by itself.
const PER_LOOKUP_TIMEOUT: Duration = Duration::from_secs(3);

/// How long an answer is waited for before the question is asked once more.
const ASK_AGAIN: Duration = Duration::from_secs(1);

pub struct DnsSdBackend {
    zone: String,
    resolver: TokioAsyncResolver,
}

impl DnsSdBackend {
    pub fn new(zone: impl Into<String>) -> Result<Self, std::io::Error> {
        // Try the system resolver first; fall back to a default config
        // (Cloudflare DNS) if that fails.
        let (config, options) = match hickory_resolver::system_conf::read_system_conf() {
            Ok(system) => system,
            Err(e) => {
                tracing::warn!(error = %e, "system DNS config unavailable; using defaults");
                (ResolverConfig::default(), ResolverOpts::default())
            }
        };
        Ok(Self {
            zone: zone.into(),
            resolver,
        })
    }
}

/// Ask once more every `ASK_AGAIN` and take the first answer to any of the
/// questions. hickory itself asks again only once it has given the last question
/// up, so with it alone a lost datagram needs a limit that is too short for a
/// slow server.
async fn ask_until_answered<A: Future>(ask: impl Fn() -> A) -> A::Output {
    let mut asked = FuturesUnordered::new();
    loop {
        asked.push(ask());
        if let Ok(Some(answer)) = timeout(ASK_AGAIN, asked.next()).await {
            return answer;
        }
    }
}

#[async_trait::async_trait]
impl Backend for DnsSdBackend {
    async fn discover(&self) -> Vec<SocketAddr> {
        let svc = self.service_fqdn();

        // The whole of `discover()` — the PTR query plus the per-instance
        // SRV/A lookups — is hard-bounded by the aggregate
        // `RESOLVE_BUDGET` deadline: every individual lookup is timed out
        // at `min(PER_LOOKUP_TIMEOUT, remaining budget)`, so total wall
        // time cannot exceed `RESOLVE_BUDGET` plus the latency of at most
        // one in-flight lookup. `discover()` runs during `CaClient::new()`,
        // so this bounds how long an untrusted/slow zone can stall client
        // construction. Whatever resolved before the deadline is returned.
        let deadline = epics_base_rs::runtime::time::deadline_from_now(RESOLVE_BUDGET);
        // Per-lookup timeout clamped to the remaining aggregate budget,
        // so a lookup started late in the phase cannot overshoot it.
        let lookup_timeout =
            || PER_LOOKUP_TIMEOUT.min(deadline.saturating_duration_since(Instant::now()));

        // Step 1: PTR query on the service-type name. RFC 6763 §4.1
        // places PTR records here, one per service instance.
        // `srv_lookup` would NOT work — it issues a single SRV query
        // and does not chase PTR; SRV records do not live at the
        // service-type name.
        let ptr = match tokio::time::timeout(
            lookup_timeout(),
            ask_until_answered(|| self.resolver.lookup(svc.as_str(), RecordType::PTR)),
        )
        .await
        {
            Ok(Ok(r)) => r,
            Ok(Err(e)) => {
                tracing::warn!(zone = %self.zone, error = %e,
                    "DNS-SD: PTR lookup failed");
                return Vec::new();
            }
            Err(_) => {
                tracing::warn!(zone = %self.zone,
                    "DNS-SD: PTR lookup timed out");
                return Vec::new();
            }
        };

        // Collect the instance FQDNs the PTR records point at. They stay
        // `Name`s: hickory reads a `&str` as a host name, which an instance
        // name need not be (`motor_ioc`, `a b`). Dedup via a HashSet (O(1))
        // and cap the count: a hostile zone could return an unbounded PTR
        // answer, and each instance below costs three sequential DNS
        // round-trips.
        let mut seen_instances: HashSet<Name> = HashSet::new();
        let mut instances: Vec<Name> = Vec::new();
        for rdata in ptr.iter() {
            if let RData::PTR(target) = rdata {
                if seen_instances.insert(target.0.clone()) {
                    instances.push(target.0.clone());
                    if instances.len() >= MAX_INSTANCES {
                        tracing::warn!(zone = %self.zone, cap = MAX_INSTANCES,
                            "DNS-SD: PTR answer exceeds instance cap; truncating");
                        break;
                    }
                }
            }
        }
        if instances.is_empty() {
            tracing::debug!(zone = %self.zone, "DNS-SD: no PTR instances found");
            return Vec::new();
        }

        // Step 2+3: for each instance, SRV-resolve to (target host,
        // port), then A-resolve that SRV's *own* target. Pairing
        // each IP with that SRV's port avoids the cartesian-product
        // bug where two IOCs on ports 5064/5066 would each be emitted
        // with both ports. Shares the `deadline`/`lookup_timeout` bound
        // established above.
        let mut out_set: HashSet<SocketAddr> = HashSet::new();
        let mut out: Vec<SocketAddr> = Vec::new();
        for instance in &instances {
            if Instant::now() >= deadline {
                tracing::warn!(zone = %self.zone, budget = ?RESOLVE_BUDGET,
                    "DNS-SD: resolve budget exhausted; returning partial result");
                break;
            }
            let srv = match tokio::time::timeout(
                lookup_timeout(),
                ask_until_answered(|| self.resolver.srv_lookup(instance.clone())),
            )
            .await
            {
                Ok(Ok(r)) => r,
                Ok(Err(e)) => {
                    tracing::warn!(zone = %self.zone, instance = %instance, error = %e,
                        "DNS-SD: SRV lookup failed");
                    continue;
                }
                Err(_) => {
                    tracing::warn!(zone = %self.zone, instance = %instance,
                        "DNS-SD: SRV lookup timed out");
                    continue;
                }
            };
            for record in srv.iter() {
                let port = record.port();
                let target = record.target();
                // A records.
                if let Ok(Ok(v4)) = tokio::time::timeout(
                    lookup_timeout(),
                    ask_until_answered(|| self.resolver.ipv4_lookup(target.clone())),
                )
                .await
                {
                    for ip in v4.iter() {
                        let addr = SocketAddr::new(std::net::IpAddr::V4(**ip), port);
                        if out_set.insert(addr) {
                            out.push(addr);
                        }
                    }
                }
            }
        }

        if out.is_empty() {
            tracing::debug!(zone = %self.zone,
                instances = instances.len(),
                "DNS-SD: instances found but no addresses resolved");
        } else {
            tracing::info!(zone = %self.zone, count = out.len(),
                "DNS-SD discovered IOCs");
        }
        out
    }
}

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;
    use epics_base_rs::runtime::task::sleep;
    use hickory_resolver::config::{NameServerConfig, Protocol};
    use hickory_resolver::proto::op::{Message, MessageType, Query, ResponseCode};
    use hickory_resolver::proto::rr::Record;
    use hickory_resolver::proto::rr::rdata::{A, PTR, SOA, SRV};
    use std::sync::Arc;
    use tokio::net::UdpSocket;

    fn name(labels: &[&[u8]]) -> Name {
        Name::from_labels(labels.iter().copied()).unwrap()
    }

    async fn serve(
        records: Vec<Record>,
        reply: impl FnMut(&Query) -> Option<ResponseCode> + Send + 'static,
    ) -> SocketAddr {
        serve_after(Duration::ZERO, records, reply).await
    }

    /// A DNS server on loopback that takes `delay` to answer. `reply` is the code
    /// of each answer, `None` for no answer; with `NoError` go the `records` that
    /// were asked for, and without any the SOA record that lets hickory keep that
    /// for a day.
    async fn serve_after(
        delay: Duration,
        records: Vec<Record>,
        mut reply: impl FnMut(&Query) -> Option<ResponseCode> + Send + 'static,
    ) -> SocketAddr {
        let socket = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
        let addr = socket.local_addr().unwrap();
        tokio::spawn(async move {
            let mut buf = [0u8; 512];
            while let Ok((n, client)) = socket.recv_from(&mut buf).await {
                let mut answer = Message::from_vec(&buf[..n]).unwrap();
                answer.set_message_type(MessageType::Response);
                let asked = answer.queries()[0].clone();
                let Some(code) = reply(&asked) else {
                    continue;
                };
                answer.set_response_code(code);
                let listed =
                    |r: &&Record| r.name() == asked.name() && r.record_type() == asked.query_type();
                if code == ResponseCode::NoError {
                    answer.add_answers(records.iter().filter(listed).cloned());
                }
                if answer.answers().is_empty() {
                    let soa = SOA::new(Name::root(), Name::root(), 1, 1, 1, 1, 86400);
                    let soa = Record::from_rdata(Name::root(), 86400, RData::SOA(soa));
                    answer.add_name_server(soa);
                }
                let socket = socket.clone();
                tokio::spawn(async move {
                    sleep(delay).await;
                    let _ = socket.send_to(&answer.to_vec().unwrap(), client).await;
                });
            }
        });
        addr
    }

    /// The zone `domain`: each of `instances` on a host of its own
    /// and its own port, from 5000 on.
    fn zone(domain: &str, instances: &[&[u8]]) -> Vec<Record> {
        let service: Name = format!("_epics-ca._tcp.{domain}.").parse().unwrap();
        let mut records = Vec::new();
        for (port, label) in (5000..).zip(instances) {
            let host = name(&[format!("ioc_{port}").as_bytes(), b"test"]);
            let address = RData::A(A::new(127, 0, 0, 1));
            records.push(Record::from_rdata(host.clone(), 60, address));
            let instance = name(&[label]).append_name(&service).unwrap();
            let ptr = RData::PTR(PTR(instance.clone()));
            records.push(Record::from_rdata(service.clone(), 60, ptr));
            let srv = RData::SRV(SRV::new(0, 0, port, host));
            records.push(Record::from_rdata(instance, 60, srv));
        }
        records
    }

    /// The zone `test`, looked up as resolv.conf says that lists `servers` and
    /// `search other site`.
    fn backend(servers: &[SocketAddr]) -> DnsSdBackend {
        let mut config = ResolverConfig::new();
        config.add_search("other".parse().unwrap());
        config.add_search("site".parse().unwrap());
        for &dns in servers {
            let mut server = NameServerConfig::new(dns, Protocol::Udp);
            server.trust_negative_responses = false;
            config.add_name_server(server);
        }
        DnsSdBackend::with_config("test".into(), config, ResolverOpts::default())
    }

    fn ioc(port: u16) -> SocketAddr {
        SocketAddr::from(([127, 0, 0, 1], port))
    }

    fn answers(_: &Query) -> Option<ResponseCode> {
        Some(ResponseCode::NoError)
    }

    fn is_silent(_: &Query) -> Option<ResponseCode> {
        None
    }

    /// A datagram that gets lost costs a question, not the lookup.
    #[tokio::test(start_paused = true)]
    async fn a_lost_datagram_does_not_fail_a_lookup() {
        let mut asked = Vec::new();
        let lossy = move |question: &Query| {
            let first = !asked.contains(question);
            asked.push(question.clone());
            (!first).then_some(ResponseCode::NoError)
        };
        let dns = serve(zone("test", &[b"motor"]), lossy).await;
        assert_eq!(backend(&[dns]).discover().await, [ioc(5000)]);
    }

    /// An answer may take longer than the question waits to be repeated.
    #[tokio::test(start_paused = true)]
    async fn a_slow_dns_server_is_waited_for() {
        let delay = ASK_AGAIN * 3 / 2;
        let dns = serve_after(delay, zone("test", &[b"motor"]), answers).await;
        assert_eq!(backend(&[dns]).discover().await, [ioc(5000)]);
    }

    /// One of two DNS servers is silent: every IOC the other one lists is
    /// found at the start all the same.
    #[tokio::test]
    async fn a_silent_dns_server_delays_no_ioc() {
        let silent = serve(Vec::new(), is_silent).await;
        let instances: [&[u8]; 20] = std::array::from_fn(|i| &b"abcdefghijklmnopqrst"[i..=i]);
        let dns = serve(zone("test", &instances), answers).await;
        let backend = backend(&[silent, dns]);
        assert_eq!(backend.discover().await.len(), instances.len());
    }

    /// An instance is found whatever bytes its name and its host's are made
    /// of: RFC 6763 4.1.1 allows any text in the one, and sites name hosts
    /// with `_`.
    #[tokio::test]
    async fn an_instance_is_found_whatever_its_name() {
        let instances: [&[u8]; 15] = [
            b"motor-ioc",
            b"motor_ioc",
            b"Motor IOC",
            b"\"quoted\"",
            b"a@b",
            b"a\\b",
            b"a\\046b",
            b"BL.10.C",
            b".",
            b" ",
            "\u{e9}\u{baa8}\u{d130}".as_bytes(),
            b"\xff\xfe",
            b"tab\there",
            b"a,b;c",
            &[b'x'; 63],
        ];
        let backend = backend(&[serve(zone("test", &instances), answers).await]);
        let found = backend.discover().await;
        for (port, label) in (5000..).zip(instances) {
            assert!(found.contains(&ioc(port)), "{}", label.escape_ascii());
        }
        assert_eq!(found.len(), instances.len());
    }
}
