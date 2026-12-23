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
//! Only records close a question: [`Backend::discover`] leaves one that gets
//! none to the task of [`Backend::subscribe`], which asks until there are
//! some. "No such record" closes nothing either, because with several DNS
//! servers hickory reports it for a name whose own server was silent.
//!
//! This layout matches the records emitted by `zone.rs`
//! (`ZoneSnippet`) and `dns_update.rs` (`DnsUpdater`) in this crate:
//! PTR lives at `_epics-ca._tcp.<zone>`, SRV/TXT at
//! `<instance>._epics-ca._tcp.<zone>`.
//!
//! Uses `hickory-resolver` configured from the system's DNS settings
//! (`/etc/resolv.conf` on Unix, registry on Windows).

#![cfg(feature = "discovery")]

use std::collections::{HashSet, VecDeque};
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{Instant, deadline_from_now, sleep, timeout};
use futures_util::stream::{FuturesUnordered, StreamExt};
use hickory_resolver::config::{ResolverConfig, ResolverOpts};
use hickory_resolver::proto::error::ProtoError;
use hickory_resolver::proto::rr::{Name, RData, RecordType};
use hickory_resolver::{IntoName, TokioAsyncResolver};
use tokio::sync::mpsc::{UnboundedReceiver, unbounded_channel};

use super::{Backend, DiscoveryEvent};

/// Cap on service instances processed from a single PTR answer. A
/// hostile or misconfigured zone could return thousands; each instance
/// costs an SRV + A round-trip, so an uncapped count turns
/// `discover()` into a DNS-amplification stall during client startup.
const MAX_INSTANCES: usize = 256;

/// Cap on the records taken from all answers of one zone, sixteen for each
/// instance. Without it a hostile zone could keep the lookups that go on
/// after `discover()` busy, and the SEARCH destinations growing, for good.
const MAX_RECORDS: usize = 16 * MAX_INSTANCES;

/// Aggregate wall-clock budget for the whole of `discover()` — the PTR
/// query plus every per-instance SRV/A lookup. `discover()` runs
/// during `CaClient::new()`; this bounds how long an untrusted zone can
/// delay client construction regardless of instance count or per-query
/// latency.
const RESOLVE_BUDGET: Duration = Duration::from_secs(10);

/// Per-lookup timeout of `discover()`, so one unresponsive PTR/SRV/A query
/// cannot consume the entire `RESOLVE_BUDGET` by itself.
const PER_LOOKUP_TIMEOUT: Duration = Duration::from_secs(3);

/// How long an answer is waited for before the question is asked once more.
const ASK_AGAIN: Duration = Duration::from_secs(1);

/// Between the first two rounds of the questions `discover()` left open. Each
/// pause is twice the one before, up to `LONGEST_PAUSE`: a zone can go on
/// listing an IOC that has no address.
const FIRST_PAUSE: Duration = Duration::from_secs(30);
const LONGEST_PAUSE: Duration = Duration::from_secs(300);

pub struct DnsSdBackend {
    zone: String,
    resolver: TokioAsyncResolver,
    /// What the last `discover()` left open, for `subscribe()` to finish.
    unfinished: parking_lot::Mutex<Option<Chain>>,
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

/// A question of the lookup chain that has got no records yet.
struct Question {
    /// Stays a `Name`: hickory reads a `&str` as a host name, which an
    /// instance name need not be (`motor_ioc`, `a b`).
    name: Name,
    asks: Asks,
    /// Got none before; the log says so once.
    failed: bool,
}

enum Asks {
    Instances,
    Server,
    Address { instance: Name, port: u16 },
}

impl Question {
    fn new(name: Name, asks: Asks) -> Self {
        Self {
            name,
            asks,
            failed: false,
        }
    }

    fn kind(&self) -> RecordType {
        match self.asks {
            Asks::Instances => RecordType::PTR,
            Asks::Server => RecordType::SRV,
            Asks::Address { .. } => RecordType::A,
        }
    }
}

#[async_trait::async_trait]
impl Backend for DnsSdBackend {
    async fn discover(&self) -> Vec<SocketAddr> {
        let svc = self.service_fqdn();

        // The whole of `discover()` — the PTR query plus the per-instance
        // SRV/A/AAAA lookups — is hard-bounded by the aggregate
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
            self.resolver.lookup(svc.as_str(), RecordType::PTR),
        )
        .await
        {
            Ok(Ok(r)) => r,
            Ok(Err(e)) => {
                tracing::warn!(zone = %self.zone, error = %e,
                    "DNS-SD: PTR lookup failed");
                return Vec::new();
            }
            let within = match deadline {
                Some(deadline) => {
                    PER_LOOKUP_TIMEOUT.min(deadline.saturating_duration_since(Instant::now()))
                }
                None => RESOLVE_BUDGET,
            };
            if within.is_zero() {
                tracing::warn!(zone = %self.zone, budget = ?RESOLVE_BUDGET,
                    "DNS-SD: resolve budget exhausted; returning partial result");
                asking.push_front(question);
                asking.append(&mut self.open);
                self.open = asking;
                return;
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
                    self.open.push_back(question);
                }
            }
        }
    }

        // Step 2+3: for each instance, SRV-resolve to (target host,
        // port), then A/AAAA-resolve that SRV's *own* target. Pairing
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
            match (&question.asks, record) {
                (Asks::Instances, RData::PTR(instance)) => {
                    if instances.insert(instance.0.clone()) {
                        next.push(Question::new(instance.0, Asks::Server));
                    }
                    if instances.len() >= MAX_INSTANCES {
                        tracing::warn!(zone = %self.zone, cap = MAX_INSTANCES,
                            "DNS-SD: PTR answer exceeds instance cap; truncating");
                        return next;
                    }
                }
                // The addresses are asked for by the SRV record's own target
                // and get its port: two IOCs on ports 5064 and 5066 must not
                // each be found on both.
                (Asks::Server, RData::SRV(server)) => {
                    let asks = Asks::Address {
                        instance: question.name.clone(),
                        port: server.port(),
                    };
                    next.push(Question::new(server.target().clone(), asks));
                }
                (Asks::Address { instance, port }, RData::A(ip)) => {
                    let addr = SocketAddr::from((ip.0, *port));
                    if self.found.insert(addr) {
                        found(instance, addr);
                    }
                }
                _ => {}
            }
        }
        next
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
    /// Bounded by `RESOLVE_BUDGET`, since it runs during `CaClient::new()`:
    /// whatever resolved by then is returned.
    async fn discover(&self) -> Vec<SocketAddr> {
        let deadline = deadline_from_now(RESOLVE_BUDGET);
        let mut chain = match self.chain() {
            Ok(chain) => chain,
            Err(e) => {
                tracing::warn!(zone = %self.zone, error = %e, "DNS-SD: no DNS zone name");
                return Vec::new();
            }
        };
        let mut out = Vec::new();
        chain.round(Some(deadline), |_, addr| out.push(addr)).await;

        if !out.is_empty() {
            tracing::info!(zone = %self.zone, count = out.len(),
                "DNS-SD discovered IOCs");
        }
        *self.unfinished.lock() = (!chain.open.is_empty()).then_some(chain);
        out
    }

    /// The rest of the last `discover()`: the addresses behind the lookups
    /// that got no records or that its budget left no time for. `None` if
    /// there were none; the stream ends once all have found some.
    fn subscribe(&self) -> Option<UnboundedReceiver<DiscoveryEvent>> {
        let mut chain = self.unfinished.lock().take()?;
        let (events, live) = unbounded_channel();
        tokio::spawn(async move {
            let finish = async {
                let mut pause = FIRST_PAUSE;
                loop {
                    let added = |instance: &Name, addr| {
                        let instance = instance.to_string();
                        let _ = events.send(DiscoveryEvent::Added { instance, addr });
                    };
                    chain.round(None, added).await;
                    if chain.open.is_empty() {
                        return;
                    }
                    sleep(pause).await;
                    pause = LONGEST_PAUSE.min(2 * pause);
                }
            };
            tokio::select! {
                () = finish => {}
                () = events.closed() => {}
            }
        });
        Some(live)
    }
}

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;
    use futures_util::future::join_all;
    use hickory_resolver::config::{NameServerConfig, Protocol};
    use hickory_resolver::proto::op::{Message, MessageType, Query, ResponseCode};
    use hickory_resolver::proto::rr::Record;
    use hickory_resolver::proto::rr::rdata::{A, PTR, SOA, SRV};
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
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

    /// An IOC whose lookup finds nothing while the client starts is found once
    /// the DNS server has its records, whichever lookup of the chain it was.
    #[tokio::test(start_paused = true)]
    async fn a_lookup_is_repeated_until_it_finds_records() {
        let failures = [
            None,
            Some(ResponseCode::ServFail),
            Some(ResponseCode::NXDomain),
        ];
        let kinds = [RecordType::PTR, RecordType::SRV, RecordType::A];
        let cases = kinds.into_iter().flat_map(|k| failures.map(|f| (k, f)));
        join_all(cases.map(|(kind, failure)| async move {
            let mut failing = 7;
            let records = zone("test", &[b"motor"]);
            let listed: HashSet<Name> = records.iter().map(|r| r.name().clone()).collect();
            let reply = move |asked: &Query| {
                let fails = asked.query_type() == kind && listed.contains(asked.name());
                if fails && failing > 0 {
                    failing -= 1;
                    return failure;
                }
                Some(ResponseCode::NoError)
            };
            let backend = backend(&[serve(records, reply).await]);
            assert_eq!(backend.discover().await, [], "{kind} {failure:?}");
            let mut live = backend.subscribe().expect("a lookup is open");
            let Some(DiscoveryEvent::Added { instance, addr }) = live.recv().await else {
                panic!("nothing found after {kind} {failure:?}");
            };
            assert_eq!(addr, ioc(5000));
            assert_eq!(instance, "motor._epics-ca._tcp.test.");
            assert!(live.recv().await.is_none(), "all has been found");
        }))
        .await;
    }

    /// A DNS server that does not know the zone says that there is no such
    /// name; the site's own one, silent while the client starts, does.
    #[tokio::test(start_paused = true)]
    async fn another_servers_no_ends_no_lookup() {
        let mut silent = 7;
        let site = move |_: &Query| {
            silent -= i32::from(silent > 0);
            (silent == 0).then_some(ResponseCode::NoError)
        };
        let site = serve(zone("test", &[b"motor"]), site).await;
        let public = serve(Vec::new(), |_| Some(ResponseCode::NXDomain)).await;
        let backend = backend(&[site, public]);
        assert_eq!(backend.discover().await, []);
        let mut live = backend.subscribe().expect("a lookup is open");
        let found = live.recv().await;
        assert!(matches!(found, Some(DiscoveryEvent::Added { addr, .. }) if addr == ioc(5000)));
    }

    /// A zone can list an IOC that has no address for good: it is asked for at
    /// the start, 0, 30, 90, 210 and 450 s later, and then every 300 s.
    #[tokio::test(start_paused = true)]
    async fn a_lookup_in_vain_is_repeated_ever_more_rarely() {
        let asked = Arc::new(AtomicUsize::new(0));
        let count = asked.clone();
        let no_address = move |question: &Query| {
            let address = question.query_type() == RecordType::A;
            count.fetch_add(address.into(), Ordering::Relaxed);
            Some(if address {
                ResponseCode::NXDomain
            } else {
                ResponseCode::NoError
            })
        };
        let dns = serve(zone("test", &[b"motor"]), no_address).await;
        let backend = backend(&[dns]);
        assert_eq!(backend.discover().await, []);
        let mut live = backend.subscribe().expect("a lookup is open");
        let hour = Duration::from_secs(3600);
        assert!(timeout(hour, live.recv()).await.is_err());
        let asked = asked.load(Ordering::Relaxed);
        // A few more if the host loses answers.
        assert!((1 + 5 + 10..24).contains(&asked), "{asked}");
    }

    #[tokio::test]
    async fn a_lookup_the_budget_leaves_no_time_for_stays_open() {
        let dns = serve(zone("test", &[b"motor", b"valve"]), answers).await;
        let mut chain = backend(&[dns]).chain().unwrap();
        let mut found = Vec::new();
        chain
            .round(Some(Instant::now()), |_, addr| found.push(addr))
            .await;
        assert_eq!(chain.open.len(), 1);
        chain.round(None, |_, addr| found.push(addr)).await;
        assert_eq!(found, [ioc(5000), ioc(5001)]);
    }

    /// A list too long for the budget: the start finds its first IOCs, and the
    /// next round goes on with the one whose lookup was cut short.
    #[tokio::test(start_paused = true)]
    async fn a_list_longer_than_the_budget_is_found_in_its_order() {
        let instances: [&[u8]; 20] = std::array::from_fn(|i| &b"abcdefghijklmnopqrst"[i..=i]);
        let delay = Duration::from_millis(300);
        let dns = serve_after(delay, zone("test", &instances), answers).await;
        let backend = backend(&[dns]);
        let mut found = backend.discover().await;
        assert!(!found.is_empty());
        let mut live = backend.subscribe().expect("the budget ran out");
        while let Some(DiscoveryEvent::Added { addr, .. }) = live.recv().await {
            found.push(addr);
        }
        assert_eq!(found, (5000..5020).map(ioc).collect::<Vec<_>>());
    }

    /// `b` to `g` have a DNS server that is silent. The three the first round
    /// waited for in vain come after the rest in the next one.
    #[tokio::test(start_paused = true)]
    async fn what_failed_is_asked_after_what_there_was_no_time_for() {
        let instances: [&[u8]; 8] = std::array::from_fn(|i| &b"abcdefgh"[i..=i]);
        let asked = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let log = asked.clone();
        let part_silent = move |question: &Query| {
            let instance = question.name().iter().next().unwrap()[0];
            if question.query_type() != RecordType::SRV {
                return Some(ResponseCode::NoError);
            }
            log.lock().push(instance);
            (!(b'b'..=b'g').contains(&instance)).then_some(ResponseCode::NoError)
        };
        let dns = serve(zone("test", &instances), part_silent).await;
        let mut chain = backend(&[dns]).chain().unwrap();
        let mut found = Vec::new();
        chain
            .round(Some(deadline_from_now(RESOLVE_BUDGET)), |_, addr| {
                found.push(addr)
            })
            .await;
        assert_eq!(found, [ioc(5000)]);
        chain.round(None, |_, addr| found.push(addr)).await;
        assert_eq!(found, [ioc(5000), ioc(5007)]);
        let mut asked = asked.lock().clone();
        asked.dedup();
        assert_eq!(asked.escape_ascii().to_string(), "abcdefghbcd");
    }

    #[tokio::test]
    async fn an_instances_hosts_and_their_addresses_keep_their_order() {
        let mut records = zone("test", &[b"motor"]);
        let instance = records.pop().unwrap().name().clone();
        records.remove(0);
        for (host, port) in [(b"y", 5001), (b"x", 5000)] {
            let target = name(&[host, b"test"]);
            for ip in [2, 1] {
                let address = RData::A(A::new(127, 0, 0, ip));
                records.push(Record::from_rdata(target.clone(), 60, address));
            }
            let srv = RData::SRV(SRV::new(0, 0, port, target));
            records.push(Record::from_rdata(instance.clone(), 60, srv));
        }
        let found = backend(&[serve(records, answers).await]).discover().await;
        let expected = [
            "127.0.0.2:5001",
            "127.0.0.1:5001",
            "127.0.0.2:5000",
            "127.0.0.1:5000",
        ];
        assert_eq!(found, expected.map(|addr| addr.parse().unwrap()));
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
        assert!(backend.subscribe().is_none());
    }

    #[tokio::test(start_paused = true)]
    async fn an_unreachable_dns_server_delays_the_start_by_one_lookup() {
        let backend = backend(&[serve(Vec::new(), is_silent).await]);
        let start = tokio::time::Instant::now();
        assert_eq!(backend.discover().await, []);
        assert_eq!(start.elapsed().as_secs(), PER_LOOKUP_TIMEOUT.as_secs());
    }

    /// The zone's name can lack one of resolv.conf's search domains. A silent
    /// server makes the names before the right one take longer than
    /// `discover()` waits, but not than a later round does.
    #[tokio::test(start_paused = true)]
    async fn a_search_domain_completes_the_zone() {
        let dns = serve(zone("test.site", &[b"motor"]), answers).await;
        assert_eq!(backend(&[dns]).discover().await, [ioc(5000)]);

        let silent = serve(Vec::new(), is_silent).await;
        let backend = backend(&[silent, dns]);
        assert_eq!(backend.discover().await, []);
        let mut live = backend.subscribe().expect("a lookup is open");
        let found = live.recv().await;
        assert!(matches!(found, Some(DiscoveryEvent::Added { addr, .. }) if addr == ioc(5000)));
    }

    #[tokio::test]
    async fn a_zone_is_followed_only_to_the_record_cap() {
        let host = name(&[b"host", b"test"]);
        let mut chain = backend(&[]).chain().unwrap();
        let mut asking = VecDeque::new();
        for instance in 0..MAX_INSTANCES {
            let question = Question::new(name(&[instance.to_string().as_bytes()]), Asks::Server);
            let servers = (0..1000).map(|port| RData::SRV(SRV::new(0, 0, port, host.clone())));
            asking.extend(chain.follow(&question, servers.collect(), &mut |_, _| {}));
        }
        assert_eq!(asking.len(), MAX_RECORDS);

        chain.open = asking;
        chain.round(None, |_, _| {}).await;
        assert!(chain.open.is_empty(), "no answer would be followed");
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
        assert!(backend.subscribe().is_none());
    }
}
