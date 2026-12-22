//! What a server registers over RFC 2136, and what it says when the DNS
//! server does not take it.
//!
//! A client turns the SRV port it discovers into a UDP SEARCH destination
//! (`discovery_mdns` is the same contract over mDNS), so the registered port
//! must be the UDP search port. With `port(0)` the UDP and TCP ports differ,
//! which is where registering the TCP port goes wrong.

#![cfg(all(feature = "discovery-dns-update", tokio_backend))]

use std::collections::HashMap;
use std::net::SocketAddr;
use std::num::NonZeroU64;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::Period;
use epics_ca_rs::discovery::{DnsRegistration, DnsUpdater, TsigAlgo, TsigKey};
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use hickory_proto::op::{Message, MessageType, ResponseCode};
use hickory_proto::rr::{DNSClass, RData, Record};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Notify;

/// A DNS server for one zone, on a loopback port. `answer` is asked for the
/// response code of each request, and on `None` the connection closes without
/// a reply; the zone changes only on NOERROR.
struct DnsServer {
    addr: SocketAddr,
    zone: Arc<Mutex<Vec<Record>>>,
    requests: Arc<Mutex<Vec<Message>>>,
}

impl DnsServer {
    async fn start(
        answer: impl Fn(&Message) -> Option<ResponseCode> + Send + Sync + 'static,
    ) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("DNS server bind");
        let server = Self {
            addr: listener.local_addr().unwrap(),
            zone: Arc::default(),
            requests: Arc::default(),
        };
        let (zone, requests) = (server.zone.clone(), server.requests.clone());
        let answer = Arc::new(answer);
        tokio::spawn(async move {
            while let Ok((conn, _)) = listener.accept().await {
                tokio::spawn(serve(
                    conn,
                    zone.clone(),
                    requests.clone(),
                    Arc::clone(&answer),
                ));
            }
        });
        server
    }

    /// The zone, one `name type rdata` line per record, sorted.
    fn records(&self) -> Vec<String> {
        let mut lines: Vec<String> = self.zone.lock().unwrap().iter().map(line).collect();
        lines.sort();
        lines
    }
}

fn line(r: &Record) -> String {
    let rdata = r.data().map(|d| d.to_string()).unwrap_or_default();
    format!("{} {} {rdata}", r.name(), r.record_type())
}

/// Each message on the wire is a 2-byte length, then the message.
async fn serve(
    mut conn: TcpStream,
    zone: Arc<Mutex<Vec<Record>>>,
    requests: Arc<Mutex<Vec<Message>>>,
    answer: Arc<impl Fn(&Message) -> Option<ResponseCode>>,
) {
    while let Ok(len) = conn.read_u16().await {
        let mut body = vec![0u8; len.into()];
        conn.read_exact(&mut body).await.expect("read a request");
        let request = Message::from_vec(&body).expect("decode a request");
        let code = answer(&request);
        if code == Some(ResponseCode::NoError) {
            apply(&mut zone.lock().unwrap(), request.name_servers());
        }
        let mut reply = Message::new();
        reply
            .set_id(request.id())
            .set_message_type(MessageType::Response)
            .set_op_code(request.op_code())
            .add_queries(request.queries().iter().cloned());
        requests.lock().unwrap().push(request);
        let Some(code) = code else { return };
        reply.set_response_code(code);
        let reply = reply.to_vec().expect("encode a reply");
        conn.write_u16(reply.len() as u16).await.unwrap();
        conn.write_all(&reply).await.unwrap();
    }
}

/// The UPDATE section, RFC 2136 2.5: class IN adds a record, class NONE
/// deletes the one with that rdata.
fn apply(zone: &mut Vec<Record>, updates: &[Record]) {
    for update in updates {
        zone.retain(|r| !(r.name() == update.name() && r.data() == update.data()));
        match update.dns_class() {
            DNSClass::IN => zone.push(update.clone()),
            DNSClass::NONE => {}
            class => panic!("no test sends an update of class {class}"),
        }
    }
}

/// The log lines and the counters of this thread, on which a
/// `#[tokio::test]` runs every task of its runtime.
#[derive(Clone, Default)]
struct Seen {
    log: Arc<Mutex<Vec<String>>>,
    counters: Arc<Mutex<HashMap<String, Arc<AtomicU64>>>>,
}

impl Seen {
    fn logged(&self, all_of: &[&str]) -> bool {
        let log = self.log.lock().unwrap();
        log.iter()
            .any(|l| all_of.iter().all(|part| l.contains(part)))
    }

    fn count(&self, name: &str) -> u64 {
        let counters = self.counters.lock().unwrap();
        counters.get(name).map_or(0, |c| c.load(Ordering::Relaxed))
    }
}

struct Text(String);

impl tracing::field::Visit for Text {
    fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
        self.0 += &format!(" {}={value:?}", field.name());
    }
}

impl tracing::Subscriber for Seen {
    fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
        true
    }
    fn event(&self, event: &tracing::Event<'_>) {
        let mut text = Text(event.metadata().level().to_string());
        event.record(&mut text);
        self.log.lock().unwrap().push(text.0);
    }
    fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
        tracing::span::Id::from_u64(1)
    }
    fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
    fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
    fn enter(&self, _: &tracing::span::Id) {}
    fn exit(&self, _: &tracing::span::Id) {}
}

impl metrics::Recorder for Seen {
    fn describe_counter(
        &self,
        _: metrics::KeyName,
        _: Option<metrics::Unit>,
        _: metrics::SharedString,
    ) {
    }
    fn describe_gauge(
        &self,
        _: metrics::KeyName,
        _: Option<metrics::Unit>,
        _: metrics::SharedString,
    ) {
    }
    fn describe_histogram(
        &self,
        _: metrics::KeyName,
        _: Option<metrics::Unit>,
        _: metrics::SharedString,
    ) {
    }
    fn register_counter(&self, key: &metrics::Key, _: &metrics::Metadata<'_>) -> metrics::Counter {
        let mut counters = self.counters.lock().unwrap();
        metrics::Counter::from_arc(counters.entry(key.name().to_owned()).or_default().clone())
    }
    fn register_gauge(&self, _: &metrics::Key, _: &metrics::Metadata<'_>) -> metrics::Gauge {
        metrics::Gauge::noop()
    }
    fn register_histogram(
        &self,
        _: &metrics::Key,
        _: &metrics::Metadata<'_>,
    ) -> metrics::Histogram {
        metrics::Histogram::noop()
    }
}

async fn until(what: &str, seen: &Seen, mut fact: impl FnMut() -> bool) {
    let begun = Instant::now();
    while !fact() {
        assert!(
            begun.elapsed() < FACT_BUDGET,
            "never happened: {what}; log {:#?}",
            seen.log.lock().unwrap()
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

const REGISTERED: &str = "ca_server_dns_update_register_total";

fn registration(server: &DnsServer) -> DnsRegistration {
    DnsRegistration {
        server: server.addr,
        zone: "test.local.".into(),
        instance: "motor-ioc".into(),
        host: "motor-host".into(),
        port: 5064,
        ..Default::default()
    }
}

fn is_delete(request: &Message) -> bool {
    request
        .name_servers()
        .iter()
        .any(|r| r.dns_class() == DNSClass::NONE)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_registered_srv_port_is_the_udp_search_port() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let server = CaServer::builder()
        .pv("DNSU:VAL", epics_base_rs::types::EpicsValue::Long(1))
        .port(0)
        // The server overwrites the port with the one it actually serves.
        .register_dns_update(registration(&dns))
        .build()
        .await
        .expect("build");
    let udp_port = server.udp_port();
    let server = Arc::new(server);
    let running = server.clone();
    let task = tokio::spawn(async move {
        let _ = running.run().await;
    });

    until("a record in the zone", &Seen::default(), || {
        !dns.records().is_empty()
    })
    .await;
    let srv_ports: Vec<u16> = srvs(&dns).into_iter().map(|(port, _)| port).collect();
    // Ends the registration, so the records go.
    task.abort();
    assert_eq!(srv_ports, [udp_port], "SRV port in the zone");
}

/// The three records arrive in one UPDATE, so a server that refuses one adds
/// none of them; and a TXT record without a string is a format error to a
/// strict server (RFC 1035 3.3.14).
#[tokio::test]
async fn a_registration_is_one_update_and_its_delete_empties_the_zone() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let _metrics = metrics::set_default_local_recorder(&seen);
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;

    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    assert_eq!(
        dns.records(),
        [
            "_epics-ca._tcp.test.local. PTR motor-ioc._epics-ca._tcp.test.local.",
            "motor-ioc._epics-ca._tcp.test.local. SRV 0 0 5064 motor-host.test.local.",
            "motor-ioc._epics-ca._tcp.test.local. TXT ",
        ]
    );
    for request in dns.requests.lock().unwrap().iter() {
        assert_eq!(request.name_servers().len(), 3, "records in one UPDATE");
        for record in request.name_servers() {
            if let Some(RData::TXT(txt)) = record.data() {
                assert_eq!(txt.txt_data().len(), 1, "strings in an empty TXT");
            }
        }
    }
    assert_eq!(seen.count(REGISTERED), 1);

    drop(updater);
    until("the zone is empty", &seen, || dns.records().is_empty()).await;
    until("the unregister line", &seen, || {
        seen.logged(&["INFO", "unregistered on shutdown"])
    })
    .await;
}

/// Whatever stops an attempt at boot, the IOC is registered once it goes away.
#[tokio::test]
async fn a_registration_that_fails_at_boot_is_tried_until_the_server_takes_it() {
    for (failure, logged) in [
        (Some(ResponseCode::Refused), "Query Refused (rcode 5)"),
        (None, "closed"),
    ] {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let _metrics = metrics::set_default_local_recorder(&seen);
        let healthy = Arc::new(AtomicBool::new(false));
        let dns = DnsServer::start({
            let healthy = healthy.clone();
            move |_| match healthy.load(Ordering::Relaxed) {
                true => Some(ResponseCode::NoError),
                false => failure,
            }
        })
        .await;

        let _updater = DnsUpdater::register(DnsRegistration {
            keepalive: Period::from_millis(NonZeroU64::new(10).unwrap()),
            ..registration(&dns)
        })
        .await
        .expect("a failed attempt is retried");
        let server = dns.addr.to_string();
        until("two failed attempts", &seen, || {
            dns.requests.lock().unwrap().len() >= 2
        })
        .await;
        assert!(seen.logged(&["WARN", "registration failed", &server, logged]));
        assert!(!seen.logged(&["DNS UPDATE: registered"]));
        assert_eq!(seen.count(REGISTERED), 0);

        healthy.store(true, Ordering::Relaxed);
        until("the registration", &seen, || {
            seen.logged(&["INFO", "DNS UPDATE: registered"])
        })
        .await;
        let refreshes = dns.requests.lock().unwrap().len() + 2;
        until("two refreshes", &seen, || {
            dns.requests.lock().unwrap().len() >= refreshes
        })
        .await;
        assert_eq!(dns.records().len(), 3);
        assert_eq!(seen.count(REGISTERED), 1);
    }
}

/// A server that is down may take longer to fail an attempt than the period.
#[tokio::test]
async fn an_attempt_longer_than_the_keepalive_period_is_followed_by_a_whole_period() {
    const KEEPALIVE: Duration = Duration::from_millis(100);
    let dns = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let register = DnsUpdater::register(DnsRegistration {
        server: dns.local_addr().unwrap(),
        keepalive: Period::from_millis(NonZeroU64::new(100).unwrap()),
        ..Default::default()
    });
    let first_two_attempts = async {
        let first = dns.accept().await.unwrap();
        let begun = Instant::now();
        until("three periods", &Seen::default(), || {
            begun.elapsed() > 3 * KEEPALIVE
        })
        .await;
        let ended = Instant::now();
        drop(first);
        let _second = dns.accept().await.unwrap();
        ended.elapsed()
    };
    let (_updater, between) = tokio::join!(register, first_two_attempts);
    assert!(between >= KEEPALIVE, "{between:?}");
}

/// No server could take these, so the caller hears of them at once.
#[tokio::test]
async fn a_registration_dns_cannot_carry_is_an_error_and_sends_nothing() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let label = |len| "i".repeat(len);
    let txt = |len| vec![("k".to_string(), "v".repeat(len - "k=".len()))];

    for (instance, txt) in [(label(64), vec![]), (label(63), txt(256))] {
        let registered = DnsUpdater::register(DnsRegistration {
            instance,
            txt,
            ..registration(&dns)
        })
        .await;
        assert!(registered.is_err());
    }
    assert!(dns.requests.lock().unwrap().is_empty());

    let _updater = DnsUpdater::register(DnsRegistration {
        instance: label(63),
        txt: txt(255),
        ..registration(&dns)
    })
    .await
    .expect("the longest label and TXT string");
    assert_eq!(dns.records().len(), 3);
}

/// A server whose startup is cancelled during the first attempt.
#[tokio::test]
async fn a_register_call_dropped_during_its_attempt_unregisters() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let received = Arc::new(Notify::new());
    let dns = DnsServer::start({
        let received = received.clone();
        move |_| {
            received.notify_one();
            Some(ResponseCode::NoError)
        }
    })
    .await;

    tokio::select! {
        biased;
        _ = received.notified() => {}
        _ = DnsUpdater::register(registration(&dns)) => panic!("registered before the drop"),
    }

    until("the deletes", &seen, || {
        seen.logged(&["INFO", "unregistered on shutdown"])
    })
    .await;
    assert_eq!(dns.records(), [""; 0]);
}

/// A server that does not know the key answers NOTAUTH without a signature
/// (RFC 8945 5.2.1).
#[tokio::test]
async fn an_unsigned_refusal_of_a_signed_update_names_the_code() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| Some(ResponseCode::NotAuth)).await;
    let _updater = DnsUpdater::register(DnsRegistration {
        tsig: Some(TsigKey {
            name: "epics-key".into(),
            algorithm: TsigAlgo::HmacSha256,
            secret: vec![7; 32],
        }),
        ..registration(&dns)
    })
    .await
    .unwrap();

    assert!(seen.logged(&["WARN", "registration failed", "(rcode 9)"]));
    let requests = dns.requests.lock().unwrap();
    assert!(!requests[0].signature().is_empty(), "the UPDATE is signed");
}

#[tokio::test]
async fn a_refused_delete_at_shutdown_is_logged_with_its_code() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|request| {
        Some(if is_delete(request) {
            ResponseCode::Refused
        } else {
            ResponseCode::NoError
        })
    })
    .await;

    drop(DnsUpdater::register(registration(&dns)).await.unwrap());

    until("the refused delete is logged", &seen, || {
        seen.logged(&["WARN", "delete on shutdown failed", "(rcode 5)"])
    })
    .await;
    assert!(!seen.logged(&["unregistered on shutdown"]));
    assert_eq!(dns.records().len(), 3);
}
