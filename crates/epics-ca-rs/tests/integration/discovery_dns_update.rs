//! What a server registers over RFC 2136, and what it says when the DNS
//! server does not take it.
//!
//! A client turns the SRV port it discovers into a UDP SEARCH destination
//! (`discovery_mdns` is the same contract over mDNS), so the registered port
//! must be the UDP search port. With `port(0)` the UDP and TCP ports differ,
//! which is where registering the TCP port goes wrong.

#![cfg(all(feature = "discovery-dns-update", tokio_backend))]

use std::collections::HashMap;
use std::iter;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr, UdpSocket};
use std::num::NonZeroU64;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::task::Poll;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::runtime::task::Period;
use epics_ca_rs::discovery::{DnsRegistration, DnsUpdater, TsigAlgo, TsigKey, ZoneSnippet};
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use hickory_proto::op::{Message, MessageType, OpCode, Query, ResponseCode};
use hickory_proto::rr::dnssec::rdata::DNSSECRData;
use hickory_proto::rr::dnssec::rdata::tsig::{TSIG, make_tsig_record, message_tbs};
use hickory_proto::rr::dnssec::tsig::TSigner;
use hickory_proto::rr::rdata::{A, AAAA, NS, SOA, SRV, TXT};
use hickory_proto::rr::{DNSClass, Name, RData, Record, RecordType};
use named_port::HeldPort;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Notify;

/// A DNS server for one zone, on a loopback port. `answer` is asked for the
/// response code of each request, and on `None` the connection closes without
/// a reply; the zone changes only on NOERROR. [`DnsServer::start_polled`] may
/// also leave a request, and those after it on its connection, for later, with
/// `Poll::Pending`; it is asked again on `ask_again`. `sends` makes the messages
/// that are sent for a request of the reply to it.
struct DnsServer {
    addr: SocketAddr,
    zone: Arc<Mutex<Vec<Record>>>,
    requests: Arc<Mutex<Vec<Message>>>,
    ask_again: Arc<Notify>,
}

impl DnsServer {
    async fn start(
        answer: impl Fn(&Message) -> Option<ResponseCode> + Send + Sync + 'static,
    ) -> Self {
        Self::start_polled(move |request| Poll::Ready(answer(request))).await
    }

    async fn start_polled(
        answer: impl Fn(&Message) -> Poll<Option<ResponseCode>> + Send + Sync + 'static,
    ) -> Self {
        Self::start_sending(answer, |_, reply| vec![bytes(&reply)]).await
    }

    async fn start_sending(
        answer: impl Fn(&Message) -> Poll<Option<ResponseCode>> + Send + Sync + 'static,
        sends: impl Fn(&Message, Message) -> Vec<Vec<u8>> + Send + Sync + 'static,
    ) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("DNS server bind");
        let server = Self {
            addr: listener.local_addr().unwrap(),
            zone: Arc::default(),
            requests: Arc::default(),
            ask_again: Arc::default(),
        };
        let (zone, requests) = (server.zone.clone(), server.requests.clone());
        let ask_again = server.ask_again.clone();
        let (answer, sends) = (Arc::new(answer), Arc::new(sends));
        tokio::spawn(async move {
            while let Ok((conn, _)) = listener.accept().await {
                tokio::spawn(serve(
                    conn,
                    zone.clone(),
                    requests.clone(),
                    Arc::clone(&answer),
                    Arc::clone(&sends),
                    ask_again.clone(),
                ));
            }
        });
        server
    }

    fn updates(&self) -> usize {
        let requests = self.requests.lock().unwrap();
        let updates = requests.iter().filter(|r| r.op_code() == OpCode::Update);
        updates.count()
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
async fn read_request(conn: &mut TcpStream) -> Option<Message> {
    let len = conn.read_u16().await.ok()?;
    let mut body = vec![0u8; len.into()];
    conn.read_exact(&mut body).await.expect("read a request");
    Some(Message::from_vec(&body).expect("decode a request"))
}

fn bytes(message: &Message) -> Vec<u8> {
    message.to_vec().expect("encode a message")
}

async fn send(conn: &mut TcpStream, reply: &[u8]) {
    // The client may be gone; what it sent before that still counts.
    let _ = conn.write_u16(reply.len() as u16).await;
    let _ = conn.write_all(reply).await;
}

fn reply_to(request: &Message, code: ResponseCode) -> Message {
    let mut reply = Message::new();
    reply
        .set_id(request.id())
        .set_message_type(MessageType::Response)
        .set_op_code(request.op_code())
        .set_response_code(code)
        .add_queries(request.queries().iter().cloned());
    reply
}

async fn serve(
    mut conn: TcpStream,
    zone: Arc<Mutex<Vec<Record>>>,
    requests: Arc<Mutex<Vec<Message>>>,
    answer: Arc<impl Fn(&Message) -> Poll<Option<ResponseCode>>>,
    sends: Arc<impl Fn(&Message, Message) -> Vec<Vec<u8>>>,
    ask_again: Arc<Notify>,
) {
    while let Some(request) = read_request(&mut conn).await {
        requests.lock().unwrap().push(request.clone());
        let mut code = loop {
            let asked_again = ask_again.notified();
            match answer(&request) {
                Poll::Ready(code) => break code,
                Poll::Pending => asked_again.await,
            }
        };
        let (mut answers, mut authority) = (Vec::new(), Vec::new());
        if code == Some(ResponseCode::NoError) {
            let mut zone = zone.lock().unwrap();
            if request.op_code() == OpCode::Update {
                code = Some(update(&mut zone, &request));
            } else {
                let asked = request.queries()[0].clone();
                let of_name = zone.iter().filter(|r| r.name() == asked.name());
                // A server for the zone only, asked for a name delegated by it.
                let delegation = |r: &&Record| {
                    r.record_type() == RecordType::NS && r.name().zone_of(asked.name())
                };
                authority.extend(zone.iter().filter(delegation).cloned());
                if of_name.clone().next().is_none() && authority.is_empty() {
                    code = Some(ResponseCode::NXDomain);
                }
                let found = of_name.filter(|r| r.record_type() == asked.query_type());
                answers.extend(found.cloned());
                if answers.is_empty() && authority.is_empty() {
                    authority.push(start_of(asked.name().base_name()));
                }
            }
        }
        let Some(code) = code else { return };
        let mut reply = reply_to(&request, code);
        reply.add_answers(answers);
        reply.add_name_servers(authority);
        for message in sends(&request, reply) {
            send(&mut conn, &message).await;
        }
    }
}

/// The record with which a server proves that a name in the zone has no record
/// of a type (RFC 2308 2.2).
fn start_of(zone: Name) -> Record {
    let soa = SOA::new(zone.clone(), zone.clone(), 1, 60, 60, 60, 60);
    Record::from_rdata(zone, 60, RData::SOA(soa))
}

/// RFC 2136. The only prerequisite any test sends is "RRset does not exist"
/// (2.4.3); an update of class IN adds a record, and one of class NONE deletes
/// the record with that rdata (2.5).
fn update(zone: &mut Vec<Record>, request: &Message) -> ResponseCode {
    for absent in request.answers() {
        assert_eq!((absent.dns_class(), absent.data()), (DNSClass::NONE, None));
        let same =
            |r: &Record| (r.name(), r.record_type()) == (absent.name(), absent.record_type());
        if zone.iter().any(same) {
            return ResponseCode::YXRRSet;
        }
    }
    for update in request.name_servers() {
        zone.retain(|r| !(r.name() == update.name() && r.data() == update.data()));
        match update.dns_class() {
            DNSClass::IN => zone.push(update.clone()),
            DNSClass::NONE => {}
            class => panic!("no test sends an update of class {class}"),
        }
    }
    ResponseCode::NoError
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

pub(crate) struct Text(pub(crate) String);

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

const INSTANCE: &str = "motor-ioc._epics-ca._tcp.test.local.";

fn srv(weight: u16, port: u16, host: &str) -> Record {
    let srv = SRV::new(0, weight, port, host.parse().unwrap());
    Record::from_rdata(INSTANCE.parse().unwrap(), 60, RData::SRV(srv))
}

fn address(host: &str, address: Ipv4Addr) -> Record {
    Record::from_rdata(host.parse().unwrap(), 60, RData::A(A(address)))
}

/// The ports of the SRV records in the zone, with their hosts.
fn srvs(dns: &DnsServer) -> Vec<(u16, String)> {
    let zone = dns.zone.lock().unwrap();
    let mut srvs: Vec<_> = zone
        .iter()
        .filter_map(|r| match r.data() {
            Some(RData::SRV(srv)) => Some((srv.port(), srv.target().to_string())),
            _ => None,
        })
        .collect();
    srvs.sort();
    srvs
}

fn is_delete(request: &Message) -> bool {
    request
        .name_servers()
        .iter()
        .any(|r| r.dns_class() == DNSClass::NONE)
}

fn count(dns: &DnsServer, of: impl Fn(&Message) -> bool) -> usize {
    dns.requests
        .lock()
        .unwrap()
        .iter()
        .filter(|r| of(r))
        .count()
}

/// The delete of the PTR record, if the name has no SRV record.
fn is_shared_delete(request: &Message) -> bool {
    !request.answers().is_empty()
}

fn is_add(request: &Message) -> bool {
    request.op_code() == OpCode::Update && !is_delete(request)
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
    let requests = std::mem::take(&mut *dns.requests.lock().unwrap());
    for request in requests.iter().filter(|r| r.op_code() == OpCode::Update) {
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

/// An IOC that crashed on one port and came back on another. Beside its old
/// record are ones that are not its own to delete.
#[tokio::test]
async fn a_registration_replaces_the_srv_record_of_an_earlier_run_only() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let udp = || UdpSocket::bind("0.0.0.0:0").unwrap();
    let port = |s: &UdpSocket| s.local_addr().unwrap().port();
    let (sibling, ended, own) = (udp(), HeldPort::udp(), udp());
    let (sibling_port, ended_port, own_port) = (port(&sibling), ended.port, port(&own));
    dns.zone.lock().unwrap().extend([
        address("motor-host.test.local.", Ipv4Addr::LOCALHOST),
        srv(0, ended_port, "Motor-Host.test.local."),
        srv(0, ended_port, "other-host.test.local."),
        srv(0, sibling_port, "motor-host.test.local."),
        // Entered by hand: no IOC writes a weight.
        srv(5, ended_port, "motor-host.test.local."),
    ]);

    let _updater = DnsUpdater::register(DnsRegistration {
        port: own_port,
        ..registration(&dns)
    })
    .await
    .unwrap();

    until("the delete", &Seen::default(), || {
        dns.requests.lock().unwrap().iter().any(is_delete)
    })
    .await;
    let zone = dns.records();
    let expected =
        |weight, port, host| format!("{INSTANCE} SRV 0 {weight} {port} {host}.test.local.");
    for kept in [
        expected(0, own_port, "motor-host"),
        expected(0, ended_port, "other-host"),
        expected(0, sibling_port, "motor-host"),
        expected(5, ended_port, "motor-host"),
    ] {
        assert!(zone.contains(&kept), "{kept} not in {zone:#?}");
    }
    assert_eq!(srvs(&dns).len(), 4, "{zone:#?}");
}

/// Up to 0.38.2 the zone was added to the full name of a host in it too.
#[tokio::test]
async fn a_registration_replaces_the_srv_record_with_the_zone_twice_in_its_host() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let (own, sibling, ended) = (
        HeldPort::udp(),
        UdpSocket::bind("0.0.0.0:0"),
        HeldPort::udp(),
    );
    let sibling = sibling.unwrap();
    let sibling_port = sibling.local_addr().unwrap().port();
    let (host, doubled) = (
        "motor-host.test.local.",
        "motor-host.test.local.test.local.",
    );
    let other = "other-host.test.local.test.local.";
    dns.zone.lock().unwrap().extend([
        address(host, Ipv4Addr::LOCALHOST),
        srv(0, own.port, doubled),
        srv(0, ended.port, doubled),
        srv(0, sibling_port, doubled),
        srv(0, own.port, other),
        srv(0, ended.port, other),
    ]);

    let _updater = DnsUpdater::register(DnsRegistration {
        host: host.into(),
        port: own.port,
        ..registration(&dns)
    })
    .await
    .unwrap();

    let mut expected = vec![
        (own.port, host.to_owned()),
        (own.port, other.to_owned()),
        (ended.port, other.to_owned()),
        (sibling_port, doubled.to_owned()),
    ];
    expected.sort();
    until("both old records are gone", &Seen::default(), || {
        srvs(&dns) == expected
    })
    .await;
}

/// Without an address of the host no port can be judged, but the record at our
/// own port is one that this registration replaces.
#[tokio::test]
async fn the_record_of_our_own_port_with_the_zone_twice_goes_without_an_address() {
    let (host, doubled) = (
        "motor-host.test.local.",
        "motor-host.test.local.test.local.",
    );
    let text = RData::TXT(TXT::new(vec!["no address".into()]));
    let text = Record::from_rdata(doubled.parse().unwrap(), 60, text);
    // The server answers NXDOMAIN, or that the name has other records only.
    for of_doubled in [None, Some(text)] {
        let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
        let (own, ended) = (HeldPort::udp(), HeldPort::udp());
        let old = [own.port, ended.port].map(|port| srv(0, port, doubled));
        dns.zone.lock().unwrap().extend(old);
        dns.zone.lock().unwrap().extend(of_doubled);

        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let _updater = DnsUpdater::register(DnsRegistration {
            host: host.into(),
            port: own.port,
            ..registration(&dns)
        })
        .await
        .unwrap();

        until("the other port's record is judged", &seen, || {
            seen.logged(&["INFO", "kept an SRV record", &ended.port.to_string()])
        })
        .await;
        let mut expected = vec![
            (own.port, host.to_owned()),
            (ended.port, doubled.to_owned()),
        ];
        expected.sort();
        assert_eq!(srvs(&dns), expected);
    }
}

/// With a zone of one label, a host may well have the zone's name in its own.
/// It is on this machine here, so nothing but its address tells it is another.
#[tokio::test]
async fn a_host_whose_name_has_the_zone_twice_keeps_its_records() {
    let (host, other) = ("h.lab.", "h.lab.lab.");
    let v6 = RData::AAAA(AAAA(Ipv6Addr::LOCALHOST));
    let v6 = Record::from_rdata(other.parse().unwrap(), 60, v6);
    let v4 = address(other, Ipv4Addr::LOCALHOST);
    let ns = RData::NS(NS("ns.lab.".parse().unwrap()));
    let delegated = Record::from_rdata("lab.lab.".parse().unwrap(), 60, ns);
    let refused = Poll::Ready(Some(ResponseCode::Refused));
    for (of_other, answer, answered) in [
        (Some(v4), None, true),
        (Some(v6), None, true),
        (Some(delegated), None, false),
        (None, Some((RecordType::A, refused)), false),
        (None, Some((RecordType::AAAA, refused)), false),
        (None, Some((RecordType::A, Poll::Ready(None))), false),
        (None, Some((RecordType::A, Poll::Pending)), false),
    ] {
        let case = format!("{of_other:?} {answer:?}");
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start_polled(move |request| {
            let asked = request.queries()[0].clone();
            match answer {
                Some((of, answer))
                    if asked.query_type() == of && asked.name().to_string() == other =>
                {
                    answer
                }
                _ => Poll::Ready(Some(ResponseCode::NoError)),
            }
        })
        .await;
        let (own, ended) = (HeldPort::udp(), HeldPort::udp());
        let srv = |port, host| {
            let mut record = srv(0, port, host);
            record.set_name("motor-ioc._epics-ca._tcp.lab.".parse().unwrap());
            record
        };
        dns.zone.lock().unwrap().extend([
            address(host, Ipv4Addr::LOCALHOST),
            srv(ended.port, host),
            srv(own.port, other),
            srv(ended.port, other),
        ]);
        dns.zone.lock().unwrap().extend(of_other);

        let _updater = DnsUpdater::register(DnsRegistration {
            zone: "lab.".into(),
            host: host.into(),
            port: own.port,
            ..registration(&dns)
        })
        .await
        .unwrap();
        if let Some((_, Poll::Pending)) = answer {
            // The question is given up after 5 s.
            until("the question", &seen, || {
                count(&dns, |r| r.queries()[0].name().to_string() == other) > 0
            })
            .await;
            tokio::time::pause();
            until("no answer", &seen, || seen.logged(&["no answer in time"])).await;
            tokio::time::resume();
        }

        until("our own old record is gone", &seen, || {
            seen.logged(&["INFO", "deleted the SRV record of an earlier run"])
        })
        .await;
        let mut expected = vec![
            (own.port, host.to_owned()),
            (own.port, other.to_owned()),
            (ended.port, other.to_owned()),
        ];
        expected.sort();
        assert_eq!(srvs(&dns), expected, "{case}");
        let said = seen.logged(&["WARN", "kept the SRV records", other, "DNS server"]);
        assert_eq!(said, !answered, "{case}");
        let said = seen.logged(&["INFO", "kept the SRV records", other, "has an address"]);
        assert_eq!(said, answered, "{case}");
    }
}

/// An empty answer says that there is no such record only if it is whole and
/// has the SOA record.
#[tokio::test]
async fn an_answer_that_does_not_prove_there_is_no_record_deletes_none() {
    let (host, doubled) = (
        "motor-host.test.local.",
        "motor-host.test.local.test.local.",
    );
    let v6 = RData::AAAA(AAAA(Ipv6Addr::LOCALHOST));
    let v6 = Record::from_rdata(doubled.parse().unwrap(), 60, v6);
    let cut_short: fn(&mut Message) = |reply| {
        let mut answers = reply.take_answers();
        answers.pop();
        reply.add_answers(answers).set_truncated(true);
    };
    let unproven: fn(&mut Message) = |reply| {
        reply.take_answers();
        reply.take_name_servers();
        reply.set_response_code(ResponseCode::NoError);
    };
    for (name, of, of_doubled) in [
        (INSTANCE, RecordType::SRV, None),
        (doubled, RecordType::A, None),
        (doubled, RecordType::A, Some(&v6)),
        (doubled, RecordType::AAAA, None),
        (doubled, RecordType::AAAA, Some(&v6)),
        (host, RecordType::A, None),
    ] {
        for (says, edit) in [("is cut short", cut_short), ("does not say", unproven)] {
            let case = format!("{name} {of} {of_doubled:?} {says}");
            let seen = Seen::default();
            let _log = tracing::subscriber::set_default(seen.clone());
            let dns = DnsServer::start_sending(
                |_| Poll::Ready(Some(ResponseCode::NoError)),
                move |request, mut reply| {
                    let asked = &request.queries()[0];
                    if asked.name().to_string() == name && asked.query_type() == of {
                        edit(&mut reply);
                    }
                    vec![bytes(&reply)]
                },
            )
            .await;
            let (own, ended) = (HeldPort::udp(), HeldPort::udp());
            dns.zone.lock().unwrap().extend([
                address(host, Ipv4Addr::LOCALHOST),
                // Another machine's, where no port can be judged.
                address(host, Ipv4Addr::new(192, 0, 2, 1)),
                srv(0, ended.port, host),
                srv(0, own.port, doubled),
                srv(0, ended.port, doubled),
            ]);
            dns.zone.lock().unwrap().extend(of_doubled.cloned());

            let _updater = DnsUpdater::register(DnsRegistration {
                host: host.into(),
                port: own.port,
                ..registration(&dns)
            })
            .await
            .unwrap();

            until(&case, &seen, || {
                let judged = seen.logged(&["INFO", "kept an SRV record", &ended.port.to_string()]);
                seen.logged(&["WARN", "DNS server", says]) && (judged || name != doubled)
            })
            .await;
            let mut expected = vec![
                (own.port, host.to_owned()),
                (own.port, doubled.to_owned()),
                (ended.port, host.to_owned()),
                (ended.port, doubled.to_owned()),
            ];
            expected.sort();
            if name == host {
                // Our own port's record is replaced before the host is asked for.
                expected.retain(|record| *record != (own.port, doubled.to_owned()));
            }
            assert_eq!(srvs(&dns), expected, "{case}");
        }
    }
}

/// `motor-host.bl2` may be a host in the zone as well as a full name.
#[tokio::test]
async fn a_host_outside_the_zone_leaves_the_record_of_that_name_in_the_zone() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let (own, ended) = (HeldPort::udp(), HeldPort::udp());
    let (host, in_zone) = ("motor-host.bl2.", "motor-host.bl2.test.local.");
    dns.zone.lock().unwrap().extend([
        address(host, Ipv4Addr::LOCALHOST),
        address(in_zone, Ipv4Addr::LOCALHOST),
        srv(0, ended.port, host),
        srv(0, own.port, in_zone),
        srv(0, ended.port, in_zone),
    ]);

    let _updater = DnsUpdater::register(DnsRegistration {
        host: host.into(),
        port: own.port,
        ..registration(&dns)
    })
    .await
    .unwrap();

    let mut expected = vec![
        (own.port, host.to_owned()),
        (own.port, in_zone.to_owned()),
        (ended.port, in_zone.to_owned()),
    ];
    expected.sort();
    until(
        "the full name's old record is gone",
        &Seen::default(),
        || srvs(&dns) == expected,
    )
    .await;
}

/// A dot in the machine's name does not tell whether the zone belongs to it.
#[tokio::test]
async fn softioc_says_which_host_it_registers_for_a_machine_name_with_a_dot() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    for (name, option, registered, said) in [
        ("ioc7.bl2", None, "ioc7.bl2.test.local.", true),
        ("ioc7.bl2", Some("ioc7.bl2"), "ioc7.bl2.test.local.", false),
        ("ioc7.bl2", Some("ioc7.bl2."), "ioc7.bl2.", false),
        ("ioc7.test.local", None, "ioc7.test.local.", false),
        ("ioc7", None, "ioc7.test.local.", false),
    ] {
        dns.zone.lock().unwrap().clear();
        let mut ioc = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
        ioc.args(["-S", "--port", "0", "--pv", "T:V:double:1"])
            .args(["--dns-update-server", &dns.addr.to_string()])
            .args(["--dns-update-zone", "test.local"])
            .args(["--dns-update-instance", "motor-ioc"])
            .args(option.iter().flat_map(|host| ["--dns-update-host", host]))
            .env("HOSTNAME", name)
            .stdin(std::process::Stdio::null())
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::piped());
        let mut ioc = tokio::process::Command::from(ioc);
        let mut ioc = ioc.kill_on_drop(true).spawn().unwrap();
        until("registered", &Seen::default(), || !srvs(&dns).is_empty()).await;
        assert_eq!(srvs(&dns)[0].1, registered, "{name} {option:?}");

        ioc.start_kill().unwrap();
        let console = ioc.wait_with_output().await.unwrap().stderr;
        let console = String::from_utf8(console).unwrap();
        let lines = console
            .lines()
            .filter(|line| line.contains("the SRV record names"));
        let lines: Vec<&str> = lines.collect();
        assert_eq!(
            lines.len(),
            usize::from(said),
            "{name} {option:?}: {console}"
        );
        for line in lines {
            for part in [registered, "--dns-update-host ioc7.bl2. "] {
                assert!(line.contains(part), "{part} not in {line}");
            }
        }
    }
}

/// The host's name may stand for another machine than the one this runs on, or
/// for several; the port of the old record may be in use there.
#[tokio::test]
async fn an_srv_record_stays_unless_its_host_is_this_machine() {
    // TEST-NET-1 (RFC 5737), no machine's address.
    let elsewhere = Ipv4Addr::new(192, 0, 2, 1);
    let ended_port = {
        let ended = UdpSocket::bind("0.0.0.0:0").unwrap();
        ended.local_addr().unwrap().port()
    };
    for addresses in [
        vec![],
        vec![elsewhere],
        vec![Ipv4Addr::LOCALHOST, elsewhere],
    ] {
        let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
        let host = "motor-host.test.local.";
        dns.zone.lock().unwrap().push(srv(0, ended_port, host));
        let hosts = addresses.iter().map(|a| address(host, *a));
        dns.zone.lock().unwrap().extend(hosts);

        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();
        until("the old record is judged", &seen, || {
            seen.logged(&["INFO", "kept an SRV record", &ended_port.to_string()])
        })
        .await;

        let ports: Vec<u16> = srvs(&dns).into_iter().map(|(port, _)| port).collect();
        assert!(ports.contains(&ended_port), "{addresses:?}: {ports:?}");
    }
}

/// Listening on one address of the machine, not the one its host's name has.
#[cfg(target_os = "linux")]
#[tokio::test]
async fn an_ioc_on_another_address_of_this_machine_keeps_its_record() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let sibling = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = sibling.local_addr().unwrap().port();
    let host = "motor-host.test.local.";
    let records = [
        address(host, Ipv4Addr::new(127, 0, 0, 2)),
        srv(0, port, host),
    ];
    dns.zone.lock().unwrap().extend(records);

    let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();

    until("the record is kept", &seen, || {
        seen.logged(&["INFO", "kept an SRV record", &port.to_string()])
    })
    .await;
}

/// IOCs that start while the records of their ports are judged, which takes a
/// while at so many addresses.
#[cfg(target_os = "linux")]
#[tokio::test]
async fn a_port_can_be_bound_while_its_record_is_judged() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let host = "motor-host.test.local.";
    let leases: Vec<HeldPort> = (0..20).map(|_| HeldPort::udp()).collect();
    let ports: Vec<u16> = leases.iter().map(|lease| lease.port).collect();
    let addresses = (1..=250).map(|n| address(host, Ipv4Addr::new(127, 0, 0, n)));
    dns.zone.lock().unwrap().extend(addresses);
    let old = ports.iter().map(|port| srv(0, *port, host));
    dns.zone.lock().unwrap().extend(old);

    let judged = Arc::new(AtomicBool::new(false));
    let iocs = std::thread::spawn({
        let judged = judged.clone();
        move || {
            while !judged.load(Ordering::Relaxed) {
                for port in &ports {
                    UdpSocket::bind(("0.0.0.0", *port))?;
                }
            }
            std::io::Result::Ok(())
        }
    });
    let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    until("the records are judged", &seen, || {
        iocs.is_finished()
            || seen.logged(&["INFO", "kept an SRV record"])
            || count(&dns, is_delete) > 0
    })
    .await;
    judged.store(true, Ordering::Relaxed);
    iocs.join().unwrap().expect("an IOC binds its port");
}

/// The IOC of the old record comes up again while that is being deleted. Its
/// registration changes nothing in the zone, where the record still is.
#[tokio::test]
async fn an_ioc_that_takes_its_port_during_the_delete_keeps_its_record() {
    for old_host in [
        "motor-host.test.local.",
        "motor-host.test.local.test.local.",
    ] {
        an_ioc_takes_its_port_during_the_delete(old_host).await;
    }
}

async fn an_ioc_takes_its_port_during_the_delete(old_host: &str) {
    let ended = HeldPort::udp();
    let port = ended.port;
    let restarted = Mutex::new(None);
    let dns = DnsServer::start(move |request| {
        if is_delete(request) {
            restarted
                .lock()
                .unwrap()
                .get_or_insert_with(|| UdpSocket::bind(("0.0.0.0", port)).unwrap());
        }
        Some(ResponseCode::NoError)
    })
    .await;
    let host = "motor-host.test.local.";
    let records = [address(host, Ipv4Addr::LOCALHOST), srv(0, port, old_host)];
    dns.zone.lock().unwrap().extend(records);

    let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();

    until("the delete", &Seen::default(), || {
        count(&dns, is_delete) == 1
    })
    .await;
    until("the record is back", &Seen::default(), || {
        srvs(&dns).contains(&(port, old_host.to_owned()))
    })
    .await;
}

/// There is no telling any more whether an IOC has taken the port meanwhile.
#[tokio::test]
async fn a_shutdown_that_overtakes_the_delete_leaves_the_record() {
    let ended = HeldPort::udp();
    let port = ended.port;
    let names_old_record = move |request: &Message, class| {
        request.name_servers().iter().any(|r| {
            r.dns_class() == class
                && matches!(r.data(), Some(RData::SRV(srv)) if srv.port() == port)
        })
    };
    let late = Arc::new(AtomicBool::new(false));
    let dns = DnsServer::start_polled({
        let late = late.clone();
        move |request| match names_old_record(request, DNSClass::NONE) {
            true if !late.load(Ordering::Relaxed) => Poll::Pending,
            _ => Poll::Ready(Some(ResponseCode::NoError)),
        }
    })
    .await;
    let host = "motor-host.test.local.";
    let records = [address(host, Ipv4Addr::LOCALHOST), srv(0, port, host)];
    dns.zone.lock().unwrap().extend(records);
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    until("the delete", &Seen::default(), || {
        count(&dns, is_delete) == 1
    })
    .await;

    updater.shutdown().await;
    late.store(true, Ordering::Relaxed);
    dns.ask_again.notify_waiters();

    // One on a new connection, and one behind the delete.
    until("the record is added back", &Seen::default(), || {
        count(&dns, |r| names_old_record(r, DNSClass::IN)) == 2
    })
    .await;
    until("only the old record is left", &Seen::default(), || {
        srvs(&dns) == [(port, host.to_owned())]
    })
    .await;
}

/// The records to put back do not fit in one message with the deletion of ours,
/// which has the longest TXT record there may be. Once the IOC is gone, the
/// server closes the connection after the first message behind the delete, as
/// BIND does.
#[tokio::test]
async fn a_shutdown_deletes_our_records_and_leaves_every_old_one() {
    let secret = [7; 32];
    for key in [None, Some(tsig_key(secret))] {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let keyed = key.is_some();
        let ended: Vec<HeldPort> = (0..20).map(|_| HeldPort::udp()).collect();
        let late = Arc::new(AtomicBool::new(false));
        let taken_late = AtomicUsize::new(0);
        let deletes = |request: &Message, of: RecordType| {
            let mut changes = request.name_servers().iter();
            changes.any(|r| (r.dns_class(), r.record_type()) == (DNSClass::NONE, of))
        };
        let dns = DnsServer::start_sending(
            {
                let late = late.clone();
                move |request| {
                    let of_old = deletes(request, RecordType::SRV);
                    let of_ours = deletes(request, RecordType::TXT);
                    let late = late.load(Ordering::Relaxed);
                    if of_old && !of_ours && !late {
                        return Poll::Pending;
                    }
                    let gone = late && taken_late.fetch_add(1, Ordering::Relaxed) >= 2;
                    Poll::Ready((!gone).then_some(ResponseCode::NoError))
                }
            },
            move |request, reply| {
                let whole = !request.truncated();
                vec![bytes(&match keyed && whole {
                    true => signed(reply, request, secret),
                    false => reply,
                })]
            },
        )
        .await;
        let host = "motor-host.test.local.";
        let mut old: Vec<_> = ended.iter().map(|p| (p.port, host.to_owned())).collect();
        old.sort();
        let mut records = vec![address(host, Ipv4Addr::LOCALHOST)];
        records.extend(ended.iter().map(|p| srv(0, p.port, host)));
        dns.zone.lock().unwrap().extend(records.clone());
        let with_txt = |bytes| DnsRegistration {
            txt: txt_of(bytes),
            tsig: key.clone(),
            ..registration(&dns)
        };
        let longest = with_txt(most_taken(with_txt));
        let updater = DnsUpdater::register(longest).await.unwrap();
        until("the delete", &seen, || count(&dns, is_delete) == 1).await;

        let begun = Instant::now();
        updater.shutdown().await;

        let took = begun.elapsed();
        assert!(took < Duration::from_millis(2500), "key {keyed}: {took:?}");
        assert_eq!(srvs(&dns), old, "key {keyed}: before the late delete");
        late.store(true, Ordering::Relaxed);
        dns.ask_again.notify_waiters();
        // One on a new connection, and one behind the delete.
        let puts_back = |request: &Message| {
            let mut changes = request.name_servers().iter();
            changes.any(|r| r.dns_class() == DNSClass::IN && *r == records[1])
        };
        until("the records are added back", &seen, || {
            count(&dns, puts_back) == 2
        })
        .await;
        until("the late delete is settled", &seen, || srvs(&dns) == old).await;
        let cut = count(&dns, Message::truncated);
        assert_eq!(cut, 0, "key {keyed}: messages without some records");
        let left = dns.records();
        assert!(!left.iter().any(|r| r.contains(" TXT ")), "key {keyed}");
        let ptr = |r: &&String| r.contains(" PTR ");
        assert_eq!(left.iter().filter(ptr).count(), 1, "key {keyed}");
    }
}

/// More than the 100 that go in one message.
#[tokio::test]
async fn a_shutdown_leaves_only_the_old_records_whose_delete_is_unanswered() {
    let ended: Vec<HeldPort> = (0..101).map(|_| HeldPort::udp()).collect();
    let deletes = |request: &Message| {
        let changes = request.name_servers().iter();
        changes.filter(|r| r.dns_class() == DNSClass::NONE).count()
    };
    let dns = DnsServer::start_polled(move |request| match deletes(request) {
        // Two are ours.
        1 if !is_shared_delete(request) => Poll::Pending,
        _ => Poll::Ready(Some(ResponseCode::NoError)),
    })
    .await;
    let host = "motor-host.test.local.";
    let old = ended.iter().map(|p| srv(0, p.port, host));
    let records = iter::once(address(host, Ipv4Addr::LOCALHOST)).chain(old);
    dns.zone.lock().unwrap().extend(records);
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    until("both deletes", &Seen::default(), || {
        count(&dns, is_delete) == 2
    })
    .await;

    updater.shutdown().await;

    let last = (ended[100].port, host.to_owned());
    assert_eq!(srvs(&dns), [last]);
}

/// The deletes behind the unanswered one are then the only ones it gets.
#[tokio::test]
async fn a_shutdown_deletes_our_records_when_the_server_takes_no_new_connection() {
    let ended = HeldPort::udp();
    let late = Arc::new(AtomicBool::new(false));
    let dns = DnsServer::start_polled({
        let late = late.clone();
        move |request| {
            let ok = Some(ResponseCode::NoError);
            if late.load(Ordering::Relaxed) || !is_delete(request) {
                Poll::Ready(ok)
            } else if request.name_servers().len() == 1 && !is_shared_delete(request) {
                Poll::Pending
            } else {
                Poll::Ready(None)
            }
        }
    })
    .await;
    let host = "motor-host.test.local.";
    let records = [address(host, Ipv4Addr::LOCALHOST), srv(0, ended.port, host)];
    dns.zone.lock().unwrap().extend(records);
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    until("the delete", &Seen::default(), || {
        count(&dns, is_delete) == 1
    })
    .await;

    updater.shutdown().await;
    assert_eq!(srvs(&dns).len(), 2);
    late.store(true, Ordering::Relaxed);
    dns.ask_again.notify_waiters();

    until("only the old record is left", &Seen::default(), || {
        srvs(&dns) == [(ended.port, host.to_owned())]
    })
    .await;
    assert!(!dns.records().iter().any(|r| r.contains(" TXT ")));
}

/// The 101st record goes in another delete than the first 100.
#[tokio::test]
async fn an_ioc_that_takes_its_port_before_the_next_delete_keeps_its_record() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let ended: Vec<HeldPort> = (0..101).map(|_| HeldPort::udp()).collect();
    let port = ended[100].port;
    let restarted = Mutex::new(None);
    let dns = DnsServer::start(move |request| {
        if is_delete(request) {
            restarted
                .lock()
                .unwrap()
                .get_or_insert_with(|| UdpSocket::bind(("0.0.0.0", port)).unwrap());
        }
        Some(ResponseCode::NoError)
    })
    .await;
    let host = "motor-host.test.local.";
    let old = ended.iter().map(|p| srv(0, p.port, host));
    let records = iter::once(address(host, Ipv4Addr::LOCALHOST)).chain(old);
    dns.zone.lock().unwrap().extend(records);

    let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();

    until("the record is kept", &seen, || {
        let log = seen.log.lock().unwrap();
        log.iter()
            .any(|l| l.contains("kept an SRV record") && l.contains(&format!(" {port} ")))
    })
    .await;
    assert_eq!(count(&dns, is_delete), 1);
    assert!(srvs(&dns).contains(&(port, host.to_owned())));
}

/// A server may take UPDATEs from hosts it does not answer lookups of.
#[tokio::test]
async fn a_failed_lookup_does_not_stop_the_registration() {
    for (failure, logged) in [(Some(ResponseCode::Refused), "(rcode 5)"), (None, "closed")] {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start(move |request| match request.op_code() {
            OpCode::Query => failure,
            _ => Some(ResponseCode::NoError),
        })
        .await;

        let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();

        assert!(seen.logged(&["INFO", "DNS UPDATE: registered"]));
        assert_eq!(dns.records().len(), 3);
        until("the failed lookup is logged", &seen, || {
            seen.logged(&["WARN", "earlier run", logged])
        })
        .await;
    }
}

/// Two IOCs under one instance name, on two hosts, share the PTR record.
#[tokio::test]
async fn the_ptr_record_stays_until_the_last_ioc_of_the_name_is_gone() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let register = |host: &str| {
        DnsUpdater::register(DnsRegistration {
            host: host.into(),
            txt: vec![("host".into(), host.into())],
            ..registration(&dns)
        })
    };
    let first = register("a").await.unwrap();
    let second = register("b").await.unwrap();
    assert_eq!(dns.records().len(), 5);

    drop(first);
    until("the first unregisters", &seen, || {
        seen.logged(&["INFO", "unregistered on shutdown"])
    })
    .await;
    assert_eq!(
        dns.records(),
        [
            "_epics-ca._tcp.test.local. PTR motor-ioc._epics-ca._tcp.test.local.",
            "motor-ioc._epics-ca._tcp.test.local. SRV 0 0 5064 b.test.local.",
            "motor-ioc._epics-ca._tcp.test.local. TXT host=b",
        ]
    );

    drop(second);
    until("the zone is empty", &seen, || dns.records().is_empty()).await;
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
        let refreshes = dns.updates() + 2;
        until("two refreshes", &seen, || dns.updates() >= refreshes).await;
        assert_eq!(dns.records().len(), 3);
        assert_eq!(seen.count(REGISTERED), 1);
    }
}

/// `softioc-rs` shows nothing of the log. Each phase below lasts for several
/// attempts.
#[tokio::test]
async fn the_console_says_each_change_of_a_registration_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mut errlog = ErrlogCapture::start();
    let answer = Arc::new(Mutex::new(Poll::Ready(Some(ResponseCode::NoError))));
    let dns = DnsServer::start_polled({
        let answer = answer.clone();
        move |_| *answer.lock().unwrap()
    })
    .await;
    let server = dns.addr.to_string();
    let updater = DnsUpdater::register(DnsRegistration {
        keepalive: Period::from_millis(NonZeroU64::new(10).unwrap()),
        ..registration(&dns)
    })
    .await
    .unwrap();

    let refused = |code| Poll::Ready(Some(code));
    let works = refused(ResponseCode::NoError);
    for (phase, said) in [
        (works, None),
        (
            refused(ResponseCode::Refused),
            Some(
                "failed: DNS server {}: answered Query Refused (rcode 5); check that it is the \
                 zone's primary server and allows this host or its key",
            ),
        ),
        (
            refused(ResponseCode::NotAuth),
            Some(
                "failed: DNS server {}: answered Not authorized (rcode 9); check that it is the \
                 zone's primary server and allows this host or its key, and that a TSIG key and \
                 the clock are the same there",
            ),
        ),
        (works, Some("works again")),
        (
            Poll::Pending,
            Some(
                "failed: DNS server {}: no answer in time; check its address and log, and that \
                 TCP reaches it",
            ),
        ),
        (works, Some("works again")),
    ] {
        *answer.lock().unwrap() = phase;
        dns.ask_again.notify_waiters();
        if phase.is_pending() {
            // An attempt is given up after 5 s.
            tokio::time::pause();
        }
        // The first may have met the phase before, and the last is not done.
        let attempts = dns.updates() + 5;
        until("the attempts", &Seen::default(), || {
            dns.updates() >= attempts
        })
        .await;
        if phase.is_pending() {
            tokio::time::resume();
        }
        let said = said.map(|said| said.replace("{}", &server));
        let said =
            said.map(|said| format!(r#"DNS registration of "motor-ioc" in test.local. {said}"#));
        assert_eq!(console(&mut errlog), Vec::from_iter(said), "{phase:?}");
    }

    *answer.lock().unwrap() = refused(ResponseCode::Refused);
    updater.shutdown().await;
    let said = console(&mut errlog);
    let withdrawal = said.last().expect("a line for the refused withdrawal");
    assert_eq!(
        withdrawal.replace(&server, "SERVER"),
        r#"DNS registration of "motor-ioc" in test.local. may still be in the zone: DNS server SERVER: answered Query Refused (rcode 5); check that it is the zone's primary server and allows this host or its key"#
    );
}

/// What a server does with one attempt to register.
#[derive(Clone, Copy)]
enum Does {
    NotListen,
    Close,
    Reset,
    Hang,
    /// The start of a message that is no response, though it has this code.
    Garbage(ResponseCode),
    /// The first bytes of an answer, signed with the secret if there is one.
    Answer(ResponseCode, Option<[u8; 32]>, usize),
}

fn tsig_key(secret: [u8; 32]) -> TsigKey {
    TsigKey {
        name: "epics-key".into(),
        algorithm: TsigAlgo::HmacSha256,
        secret: secret.into(),
    }
}

/// The reply as a server that has `secret` for the request's key sends it.
fn signed(mut reply: Message, request: &Message, secret: [u8; 32]) -> Message {
    let record = &request.signature()[0];
    let Some(RData::DNSSEC(DNSSECRData::TSIG(asked))) = record.data() else {
        panic!("no TSIG record: {record}");
    };
    let (algorithm, name) = (asked.algorithm().clone(), record.name().clone());
    let signer = TSigner::new(secret.to_vec(), algorithm.clone(), name.clone(), 300).unwrap();
    let tsig = TSIG::new(algorithm, asked.time(), 300, vec![], reply.id(), 0, vec![]);
    // Not given to `message_tbs`, which would move what names are compressed to.
    let mut covered = (asked.mac().len() as u16).to_be_bytes().to_vec();
    covered.extend(asked.mac());
    covered.extend(message_tbs(None, &reply, &tsig, &name).unwrap());
    let tsig = tsig.set_mac(signer.sign(&covered).unwrap());
    reply.add_tsig(make_tsig_record(name, tsig));
    reply
}

/// The reply of a server that does not have the request's key, or has another
/// secret for it. It has nothing to sign with (RFC 8945 5.3.2).
fn rejecting_the_key(mut reply: Message, request: &Message) -> Message {
    const BADSIG: u16 = 16;
    let record = &request.signature()[0];
    let Some(RData::DNSSEC(DNSSECRData::TSIG(asked))) = record.data() else {
        panic!("no TSIG record: {record}");
    };
    let algorithm = asked.algorithm().clone();
    let tsig = TSIG::new(
        algorithm,
        asked.time(),
        300,
        vec![],
        reply.id(),
        BADSIG,
        vec![],
    );
    reply.add_tsig(make_tsig_record(record.name().clone(), tsig));
    reply
}

#[tokio::test]
async fn a_failure_says_what_the_server_did_and_what_to_do() {
    use ResponseCode::{NoError, NotAuth, NotImp, Refused, ServFail};
    const KEY: [u8; 32] = [7; 32];
    let check_silent = "check its address and log, and that TCP reaches it";
    let check_answer = "check that it is the zone's DNS server, and that a TSIG key and the clock \
                        are the same there";
    let check_refused =
        "check that it is the zone's primary server and allows this host or its key";
    let check_key = "check that it is the zone's primary server and allows this host or its key, \
                     and that a TSIG key and the clock are the same there";

    type Form = fn(&Message, Message) -> Vec<Vec<u8>>;
    let own_key: Form = |request, reply| vec![bytes(&signed(reply, request, KEY))];
    let another_key: Form = |request, reply| vec![bytes(&signed(reply, request, [8; 32]))];
    let key_rejected: Form = |request, reply| vec![bytes(&rejecting_the_key(reply, request))];
    let unsigned: Form = |_, reply| vec![bytes(&reply)];
    let cut_off: Form = |_, reply| vec![bytes(&reply)[..12].to_vec()];

    for (code, form, said) in [
        (
            NotAuth,
            key_rejected,
            format!("answered Not authorized (rcode 9); it rejects the TSIG key; {check_key}"),
        ),
        (
            NotAuth,
            own_key,
            format!("answered Not authorized (rcode 9); {check_key}"),
        ),
        (
            Refused,
            own_key,
            format!("answered Query Refused (rcode 5); {check_refused}"),
        ),
        (
            Refused,
            unsigned,
            format!("answered Query Refused (rcode 5); its answer is not signed; {check_refused}"),
        ),
        (
            NotImp,
            own_key,
            "answered Not Implemented (rcode 4); it takes no updates, so name the zone's \
             primary server"
                .into(),
        ),
        (
            ServFail,
            own_key,
            "answered Server Failure (rcode 2); its log may say why".into(),
        ),
        (
            NoError,
            unsigned,
            format!("its answer is not signed; {check_answer}"),
        ),
        (
            NoError,
            another_key,
            format!("its answer's signature is not right for our key and clock; {check_answer}"),
        ),
        (
            NoError,
            cut_off,
            format!("its answer is cut off or garbled; {check_answer}"),
        ),
    ] {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start_sending(move |_| Poll::Ready(Some(code)), form).await;
        let _updater = DnsUpdater::register(DnsRegistration {
            tsig: Some(tsig_key(KEY)),
            ..registration(&dns)
        })
        .await
        .unwrap();
        let line = format!("error=DNS server {}: {said} retry_in=", dns.addr);
        assert!(
            seen.logged(&["registration failed", &line]),
            "{line}: {:#?}",
            seen.log.lock().unwrap()
        );
    }

    // Without an answer.
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| None).await;
    let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    let closed = "the connection closed without an answer";
    let line = format!("error=DNS server {}: {closed}; {check_silent}", dns.addr);
    assert!(seen.logged(&["registration failed", &line]), "{line}");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let server = listener.local_addr().unwrap();
    let to_server = DnsRegistration {
        server,
        ..registration(&dns)
    };
    let (_updater, ()) = tokio::join!(DnsUpdater::register(to_server), async {
        let (mut conn, _) = listener.accept().await.unwrap();
        let request = read_request(&mut conn).await.expect("a request");
        let reply = bytes(&reply_to(&request, NoError));
        conn.write_u16(reply.len() as u16).await.unwrap();
        conn.write_all(&reply[..12]).await.unwrap();
    });
    let closed = "the connection closed within an answer";
    let line = format!("error=DNS server {server}: {closed}; {check_silent}");
    assert!(
        seen.logged(&["registration failed", &line]),
        "{line}: {:#?}",
        seen.log.lock().unwrap()
    );

    let nobody = HeldPort::tcp();
    let server = SocketAddr::from((Ipv4Addr::LOCALHOST, nobody.port));
    let _updater = DnsUpdater::register(DnsRegistration {
        server,
        ..registration(&dns)
    })
    .await
    .unwrap();
    let line = format!("error=DNS server {server}: ");
    assert!(
        seen.logged(&["registration failed", &line, check_silent]),
        "{line}"
    );
}

/// The text of an error tells one way to die from another, and so would each
/// attempt be a change.
async fn the_console_says_once_what_the_server_does(key: Option<[u8; 32]>) {
    use Does::*;
    use ResponseCode::{NoError, Refused, ServFail};

    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mut errlog = ErrlogCapture::start();
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let failures = || {
        let log = seen.log.lock().unwrap();
        let failures = log.iter().filter(|l| l.contains("registration failed"));
        failures.count()
    };
    let held = HeldPort::tcp();
    let server = SocketAddr::from((Ipv4Addr::LOCALHOST, held.port));
    let _updater = DnsUpdater::register(DnsRegistration {
        server,
        zone: "test.local.".into(),
        instance: "motor-ioc".into(),
        host: "motor-host".into(),
        keepalive: Period::from_millis(NonZeroU64::new(10).unwrap()),
        tsig: key.map(tsig_key),
        ..Default::default()
    })
    .await
    .unwrap();

    const WHOLE: usize = usize::MAX;
    let no_answer = [
        Garbage(Refused),
        Garbage(ServFail),
        Answer(NoError, None, 2),
    ];
    let silent = [&[Close, Reset, Hang, NotListen][..], &no_answer].concat();
    let mut invalid = [12, 5, 4].map(|len| Answer(NoError, None, len)).to_vec();
    let mut refused = vec![Answer(Refused, key, WHOLE), Answer(Refused, None, 12)];
    if key.is_some() {
        let wrong = Some([8; 32]);
        invalid.extend([Answer(NoError, None, WHOLE), Answer(NoError, wrong, WHOLE)]);
        refused.extend([Answer(Refused, None, WHOLE), Answer(Refused, wrong, WHOLE)]);
    }
    let mut listener = None;
    let mut hanging = Vec::new();
    for (phase, said) in [
        (silent.repeat(10), "failed: DNS server {}: "),
        (invalid.repeat(2), "failed: DNS server {}: its answer"),
        (
            refused.repeat(2),
            "failed: DNS server {}: answered Query Refused (rcode 5)",
        ),
        (vec![Answer(NoError, key, WHOLE)], "works again"),
    ] {
        for does in phase {
            let failed = failures();
            if let NotListen = does {
                listener = None;
            } else {
                if listener.is_none() {
                    listener = Some(TcpListener::bind(server).await.unwrap());
                }
                let (mut conn, _) = listener.as_ref().unwrap().accept().await.unwrap();
                let request = read_request(&mut conn).await.expect("a request");
                match does {
                    NotListen | Close => {}
                    Reset => conn.set_zero_linger().unwrap(),
                    Hang => hanging.push(conn),
                    Garbage(code) => {
                        let mut message = reply_to(&request, code);
                        message.set_message_type(MessageType::Query);
                        send(&mut conn, &message.to_vec().unwrap()[..12]).await;
                    }
                    Answer(code, secret, len) => {
                        let mut reply = reply_to(&request, code);
                        if let Some(secret) = secret {
                            reply = signed(reply, &request, secret);
                        }
                        let mut reply = reply.to_vec().unwrap();
                        reply.truncate(len);
                        send(&mut conn, &reply).await;
                    }
                }
            }
            // An attempt is given up after 5 s, and Windows tries for 2 s to
            // connect where nothing listens.
            let slow = matches!(does, NotListen | Hang);
            if slow {
                tokio::time::pause();
            }
            until("the attempt ends", &seen, || {
                failures() > failed || seen.logged(&["INFO", "registered"])
            })
            .await;
            if slow {
                tokio::time::resume();
            }
        }
        let said = said.replace("{}", &server.to_string());
        let said = format!(r#"DNS registration of "motor-ioc" in test.local. {said}"#);
        let lines = console(&mut errlog);
        assert!(
            matches!(&lines[..], [line] if line.starts_with(&said)),
            "{said}: {lines:#?}"
        );
    }
}

#[tokio::test]
async fn a_server_that_fails_in_many_ways_is_one_line_on_the_console() {
    the_console_says_once_what_the_server_does(None).await;
}

#[tokio::test]
async fn a_server_with_a_key_that_fails_in_many_ways_is_one_line_on_the_console() {
    the_console_says_once_what_the_server_does(Some([7; 32])).await;
}

/// Messages that are no answer to the request, not even one that is not valid:
/// with another id, whole and cut off, too short to have one or to be a
/// response, the request itself, or a response to something else.
fn strays(request: &Message) -> Vec<Vec<u8>> {
    let own_id = bytes(&reply_to(request, ResponseCode::NoError));
    let mut other_id = reply_to(request, ResponseCode::ServFail);
    other_id.set_id(!request.id());
    let other_id = bytes(&other_id);
    let mut strays = vec![
        other_id.clone(),
        other_id[..12].to_vec(),
        other_id[..2].to_vec(),
        own_id[..1].to_vec(),
        own_id[..3].to_vec(),
        Vec::new(),
        bytes(request),
        bytes(request)[..12].to_vec(),
    ];
    // With the codes that can mean success to us.
    for code in [
        ResponseCode::NoError,
        ResponseCode::NXDomain,
        ResponseCode::YXRRSet,
    ] {
        for op_code in [OpCode::Query, OpCode::Notify, OpCode::Update] {
            let mut other = reply_to(request, code);
            other.set_op_code(op_code);
            strays.extend((op_code != request.op_code()).then(|| bytes(&other)));
        }
    }
    // DNS Stateful Operations (RFC 8490), which hickory cannot read.
    let mut stateful = own_id.clone();
    stateful[2] = 0x80 | 6 << 3;
    strays.push(stateful);
    strays
}

/// How many [`strays`] an UPDATE has.
const STRAYS: usize = 15;

#[tokio::test]
async fn a_message_that_is_no_answer_is_skipped_until_the_answer_comes() {
    for key in [None, Some([7; 32])] {
        // Each on its own, and more of them than hickory reads at once.
        for strays_before in (0..STRAYS)
            .map(|one| one..one + 1)
            .chain(std::iter::once(0..500))
        {
            for code in [ResponseCode::NoError, ResponseCode::Refused] {
                let case = format!("signed {}, {strays_before:?}, {code}", key.is_some());
                let before = strays_before.clone();
                let seen = Seen::default();
                let _log = tracing::subscriber::set_default(seen.clone());
                let dns = DnsServer::start_sending(
                    move |_| Poll::Ready(Some(code)),
                    move |request, mut reply| {
                        if let Some(secret) = key {
                            reply = signed(reply, request, secret);
                        }
                        let strays = strays(request).into_iter().cycle();
                        let before = strays.skip(before.start).take(before.len());
                        before.chain([bytes(&reply)]).collect()
                    },
                )
                .await;

                let _updater = DnsUpdater::register(DnsRegistration {
                    tsig: key.map(tsig_key),
                    ..registration(&dns)
                })
                .await
                .unwrap();

                let refused = seen.logged(&["registration failed", "(rcode 5)"]);
                assert_eq!(refused, code == ResponseCode::Refused, "{case}");
                assert_eq!(seen.logged(&["registration failed"]), refused, "{case}");
                assert_eq!(seen.logged(&["DNS UPDATE: registered"]), !refused, "{case}");
            }
        }
    }
}

#[tokio::test]
async fn messages_that_are_no_answer_do_not_put_off_the_end_of_the_wait() {
    for key in [None, Some([7; 32])] {
        for one in 0..STRAYS {
            let seen = Seen::default();
            let _log = tracing::subscriber::set_default(seen.clone());
            let dns = DnsServer::start_sending(
                |_| Poll::Ready(Some(ResponseCode::NoError)),
                move |request, _| {
                    let strays = strays(request);
                    assert_eq!(strays.len(), STRAYS);
                    vec![strays[one].clone(); 3]
                },
            )
            .await;
            let begun = tokio::time::Instant::now();
            let registration = DnsUpdater::register(DnsRegistration {
                tsig: key.map(tsig_key),
                ..registration(&dns)
            });
            let (_updater, ()) = tokio::join!(registration, async {
                until("the UPDATE", &seen, || dns.updates() == 1).await;
                tokio::time::pause();
            });
            let took = begun.elapsed();
            tokio::time::resume();

            let failed = seen.logged(&["WARN", "registration failed", "no answer in time"]);
            assert!(failed, "signed {}, {one}", key.is_some());
            // Connecting has a bound of its own.
            let bound = Duration::from_secs(5)..Duration::from_secs(6);
            assert!(bound.contains(&took), "{took:?}");
        }
    }
}

/// The forms that BIND, Knot, PowerDNS, NSD, CoreDNS, dnsmasq, unbound and
/// Windows give a reply to an UPDATE.
#[tokio::test]
async fn each_form_of_a_reply_that_servers_send_is_the_answer() {
    use ResponseCode::{FormErr, NoError, NotAuth, NotImp, Refused, ServFail};
    let header_only: fn(&Message, Message) -> Message = |_, mut reply| {
        reply.take_queries();
        reply
    };
    let request_sent_back: fn(&Message, Message) -> Message = |request, reply| {
        let mut back = request.clone();
        back.set_message_type(MessageType::Response)
            .set_response_code(reply.response_code());
        back
    };
    let op_code_0: fn(&Message, Message) -> Message = |_, mut reply| {
        reply.set_op_code(OpCode::Query);
        reply
    };
    let op_code_0_and_header_only: fn(&Message, Message) -> Message = |_, mut reply| {
        reply.set_op_code(OpCode::Query).take_queries();
        reply
    };
    let mut forms = vec![
        ("header only", header_only, NoError),
        ("header only", header_only, Refused),
        ("the request sent back", request_sent_back, NoError),
        ("the request sent back", request_sent_back, Refused),
    ];
    // unbound and the PowerDNS Recursor do so with NOTIMP, servers made with the Go
    // library miekg/dns with FORMERR.
    for code in [FormErr, ServFail, NotImp, Refused, NotAuth] {
        forms.push(("opcode 0", op_code_0, code));
        forms.push(("opcode 0, header only", op_code_0_and_header_only, code));
    }
    for (case, form, code) in forms {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start_sending(
            move |_| Poll::Ready(Some(code)),
            move |request, reply| vec![bytes(&form(request, reply))],
        )
        .await;
        let _updater = DnsUpdater::register(registration(&dns)).await.unwrap();

        let rcode = format!("(rcode {})", u16::from(code));
        let refused = seen.logged(&["registration failed", &rcode]);
        assert_eq!(refused, code != NoError, "{case}, {code}");
        let registered = seen.logged(&["DNS UPDATE: registered"]);
        assert_eq!(registered, !refused, "{case}, {code}");
    }
}

/// What a server answers to the lookup of an instance name, after which the
/// record that an earlier run left there is deleted, or else this is logged.
async fn a_lookup_answered(
    case: &str,
    answers: impl Fn(&Message, Message) -> Vec<Vec<u8>> + Send + Sync + 'static,
    logged: Option<&str>,
) {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start_sending(
        |_| Poll::Ready(Some(ResponseCode::NoError)),
        move |request, reply| match request.queries()[0].query_type() {
            RecordType::SRV => answers(request, reply),
            _ => vec![bytes(&reply)],
        },
    )
    .await;
    let (own, ended) = (HeldPort::udp(), HeldPort::udp());
    dns.zone.lock().unwrap().extend([
        address("motor-host.test.local.", Ipv4Addr::LOCALHOST),
        srv(0, ended.port, "motor-host.test.local."),
    ]);

    let _updater = DnsUpdater::register(DnsRegistration {
        port: own.port,
        ..registration(&dns)
    })
    .await
    .unwrap();

    let ports = || srvs(&dns).into_iter().map(|(port, _)| port);
    match logged {
        Some(why) => {
            const LEFT: &str = "cannot delete the SRV record of an earlier run";
            until(case, &seen, || seen.logged(&[LEFT])).await;
            assert!(
                seen.logged(&[LEFT, why]),
                "{case}, {why}: {:#?}",
                seen.log.lock().unwrap()
            );
            assert!(ports().any(|port| port == ended.port), "{case}");
        }
        None => until(case, &seen, || ports().eq([own.port])).await,
    }
}

#[tokio::test]
async fn an_answer_to_another_question_is_skipped() {
    let about = |edit: fn(&mut Query)| {
        move |request: &Message, reply: Message| {
            let mut other = reply_to(request, ResponseCode::NXDomain);
            edit(&mut other.queries_mut()[0]);
            vec![bytes(&other), bytes(&reply)]
        }
    };
    let name = about(|query| {
        query.set_name("other.test.local.".parse().unwrap());
    });
    a_lookup_answered("another name", name, None).await;
    let of = about(|query| {
        query.set_query_type(RecordType::TXT);
    });
    a_lookup_answered("another type", of, None).await;
    let class = about(|query| {
        query.set_query_class(DNSClass::CH);
    });
    a_lookup_answered("another class", class, None).await;
    let garbled = |request: &Message, reply: Message| {
        let mut other = reply_to(request, ResponseCode::NXDomain);
        other.queries_mut()[0].set_query_type(RecordType::TXT);
        other.add_answer(srv(0, 1, "motor-host."));
        let mut other = bytes(&other);
        other.pop();
        vec![other, bytes(&reply)]
    };
    a_lookup_answered("another type, cut off", garbled, None).await;
    let strays = |request: &Message, reply: Message| {
        let mut messages = strays(request);
        messages.push(bytes(&reply));
        messages
    };
    a_lookup_answered("no answer to the lookup", strays, None).await;
}

#[tokio::test]
async fn an_answer_that_repeats_the_question_in_other_letters_or_not_at_all_counts() {
    let letters = |_: &Message, mut reply: Message| {
        let query = &mut reply.queries_mut()[0];
        query.set_name(query.name().to_ascii().to_uppercase().parse().unwrap());
        vec![bytes(&reply)]
    };
    a_lookup_answered("in capitals", letters, None).await;
    let left_out = |_: &Message, mut reply: Message| {
        reply.take_queries();
        vec![bytes(&reply)]
    };
    a_lookup_answered("left out", left_out, None).await;
    let refused = |request: &Message, _| {
        let mut reply = reply_to(request, ResponseCode::Refused);
        reply.take_queries();
        vec![bytes(&reply)]
    };
    a_lookup_answered("refused", refused, Some("(rcode 5)")).await;
}

/// The server has just taken our UPDATE, so the advice for one is of no use.
#[tokio::test]
async fn a_failed_lookup_says_what_to_do_about_lookups() {
    let let_it = "let it resolve names for this host, or delete old SRV records by hand";
    let name = "motor-ioc._epics-ca._tcp.test.local.";
    for (code, answered) in [
        (ResponseCode::Refused, "answered Query Refused (rcode 5)"),
        (ResponseCode::NotAuth, "answered Not authorized (rcode 9)"),
        (ResponseCode::NotImp, "answered Not Implemented (rcode 4)"),
        (ResponseCode::ServFail, "answered Server Failure (rcode 2)"),
    ] {
        let whole = move |request: &Message, _| vec![bytes(&reply_to(request, code))];
        let said = format!("{answered}; {let_it}");
        a_lookup_answered("whole", whole, Some(&said)).await;
        let cut_off = move |request: &Message, _| {
            let reply = bytes(&reply_to(request, code));
            vec![reply[..12].to_vec()]
        };
        let garbled = "its answer is cut off or garbled";
        let said = format!("{answered}; {garbled}; {let_it}");
        a_lookup_answered("cut off", cut_off, Some(&said)).await;
    }
    let unproven = |_: &Message, mut reply: Message| {
        reply.take_answers();
        vec![bytes(&reply)]
    };
    let said = format!("does not say whether {name} has SRV records; {let_it}");
    a_lookup_answered("unproven", unproven, Some(&said)).await;
}

#[tokio::test]
async fn a_delete_that_the_server_sends_back_is_not_a_deleted_record() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start_sending(
        |_| Poll::Ready(Some(ResponseCode::NoError)),
        |request, reply| match is_delete(request) {
            true => vec![bytes(request)],
            false => vec![bytes(&reply)],
        },
    )
    .await;
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    assert!(seen.logged(&["DNS UPDATE: registered"]));

    let ((), ()) = tokio::join!(updater.shutdown(), async {
        until("the delete", &seen, || count(&dns, is_delete) > 0).await;
        tokio::time::pause();
    });
    tokio::time::resume();

    assert!(seen.logged(&["WARN", "delete on shutdown failed", "no answer in time"]));
    assert!(!seen.logged(&["unregistered on shutdown"]));
}

/// The deletes at a shutdown follow an unanswered UPDATE on its connection.
#[tokio::test]
async fn a_bad_answer_to_a_delete_is_none_to_the_update_before_it() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start_sending(
        |_| Poll::Ready(Some(ResponseCode::NoError)),
        |request, reply| {
            if is_add(request) {
                Vec::new()
            } else {
                vec![bytes(&reply)[..12].to_vec()]
            }
        },
    )
    .await;
    let (updater, ()) = tokio::join!(DnsUpdater::register(registration(&dns)), async {
        until("the UPDATE", &seen, || dns.updates() == 1).await;
        // An attempt is given up after 5 s.
        tokio::time::pause();
    });
    tokio::time::resume();

    updater.unwrap().shutdown().await;

    assert!(seen.logged(&["WARN", "delete on shutdown failed", "still unanswered"]));
}

/// The lines about a DNS registration since the last call, without severity.
/// On a paused clock an attempt may be given up before it is connected.
fn console(errlog: &mut ErrlogCapture) -> Vec<String> {
    let lines = errlog.take().into_iter();
    lines
        .filter_map(|line| {
            let at = line.find("DNS registration")?;
            Some(line[at..].trim_end().replace("no connection", "no answer"))
        })
        .collect()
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

/// An IOC of each name that crashed on one port, came back on another and
/// ended. `written` is the name in the snippet; BIND 9.18 reads it as `label`.
/// 0.38.2 registered the punycode ones as well.
#[tokio::test]
async fn an_instance_is_registered_under_the_name_that_the_zone_snippet_writes() {
    let longest = format!("{} m", "\u{e9}".repeat(30));
    let longest_written = format!(r"{}\032m", r"\195\169".repeat(30));
    for (instance, written, label) in [
        ("BL7 Motor", r"BL7\032Motor", "BL7 Motor"),
        (r"Motor 1\.5", r"Motor\0321\.5", "Motor 1.5"),
        (r"a\\b", r"a\\b", r"a\b"),
        (r"a\", r"a\092", r"a\"),
        (r"a\055b", r"a\055b", "a7b"),
        ("say \"hi\"", r"say\032\034hi\034", "say \"hi\""),
        ("a@b", "a@b", "a@b"),
        ("@", "@", "@"),
        ("mot\u{f6}r", r"mot\195\182r", "mot\u{f6}r"),
        (&longest, &longest_written, &longest),
        (&"i".repeat(63), &"i".repeat(63), &"i".repeat(63)),
        (
            "монохроматор-станция-номер-десять-а",
            "xn-------43dbd4ahc2a8bafiecjbacg9aejrmlen3e1b2omdk",
            "xn-------43dbd4ahc2a8bafiecjbacg9aejrmlen3e1b2omdk",
        ),
        (
            "ビームライン分光器モーター制御サーバー一号機",
            "xn--eck8a3azel2fp8c5e0dfbbb4352ih8k15c3ya57v36m0y2c0nzc",
            "xn--eck8a3azel2fp8c5e0dfbbb4352ih8k15c3ya57v36m0y2c0nzc",
        ),
        (
            "éééééééééééééééééééééééééééééééé",
            "xn--9caaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
            "xn--9caaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
        ),
        (
            "монохроматор-станция-номер-десять-аxxxxxxxxxxx",
            "xn------xxxxxxxxxxx-tlmbd8esac5dyeaftecubacg1dej2amwen6h9byslek",
            "xn------xxxxxxxxxxx-tlmbd8esac5dyeaftecubacg1dej2amwen6h9byslek",
        ),
    ] {
        let snippet = ZoneSnippet::new().instance(instance, "h", 1).render();
        let ptr = format!("PTR    {written}._epics-ca._tcp\n");
        assert!(snippet.contains(&ptr), "{ptr} not in {snippet}");

        let service = ["_epics-ca", "_tcp", "test", "local"].map(str::as_bytes);
        let name = Name::from_labels([&[label.as_bytes()], &service[..]].concat()).unwrap();
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
        let ended = HeldPort::udp();
        let mut old = srv(0, ended.port, "motor-host.test.local.");
        old.set_name(name.clone());
        let host = address("motor-host.test.local.", Ipv4Addr::LOCALHOST);
        dns.zone.lock().unwrap().extend([old, host.clone()]);

        let updater = DnsUpdater::register(DnsRegistration {
            instance: instance.into(),
            ..registration(&dns)
        })
        .await
        .expect(instance);
        until("the old record is deleted", &seen, || {
            seen.logged(&["deleted the SRV record of an earlier run"])
        })
        .await;
        assert_eq!(srvs(&dns), [(5064, "motor-host.test.local.".into())]);
        for record in dns.zone.lock().unwrap().iter().filter(|r| **r != host) {
            let named = match record.data() {
                Some(RData::PTR(target)) => &target.0,
                _ => record.name(),
            };
            assert!(named.iter().eq(name.iter()), "{instance}: {record}");
        }

        updater.shutdown().await;
        assert_eq!(*dns.zone.lock().unwrap(), [host], "{instance}");
    }
}

/// These went out in these letters before an instance could have a space.
#[tokio::test]
async fn a_plain_instance_name_keeps_the_letters_it_was_registered_in() {
    for (instance, zone, on_the_wire) in [
        ("Motor-IOC", "test.local.", &["motor-ioc"][..]),
        ("Motor-IOC", "test.local", &["motor-ioc"]),
        ("Motor-IOC", "site_a.local.", &["Motor-IOC"]),
        ("Motor_IOC", "test.local.", &["Motor_IOC"]),
        ("BL7.motor", "test.local.", &["bl7", "motor"]),
    ] {
        let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
        let _updater = DnsUpdater::register(DnsRegistration {
            instance: instance.into(),
            zone: zone.into(),
            ..registration(&dns)
        })
        .await
        .unwrap();

        let zone_records = dns.zone.lock().unwrap();
        let srv = zone_records.iter().find(|r| r.data().unwrap().is_srv());
        let labels: Vec<_> = srv.unwrap().name().iter().collect();
        let on_the_wire: Vec<_> = on_the_wire.iter().map(|label| label.as_bytes()).collect();
        assert_eq!(
            labels[..labels.len() - 4],
            on_the_wire,
            "{instance} in {zone}"
        );
    }
}

#[tokio::test]
async fn an_instance_name_dns_cannot_carry_is_refused_with_the_reason() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let four_labels = |len| vec!["i".repeat(len); 4].join(".");
    for (instance, reason) in [
        ("i".repeat(64), "more than 63 bytes"),
        (format!("i {}", "\u{e9}".repeat(31)), "more than 63 bytes"),
        // 64 bytes in punycode, one more than another test registers.
        (
            "монохроматор-станция-номер-десять-аxxxxxxxxxxxx".into(),
            "more than 63 bytes",
        ),
        (four_labels(60), "255"),
        // Too long only with the zone.
        (four_labels(58), "255"),
        (String::new(), "empty label"),
        ("bl7..motor".into(), "empty label"),
        ("motor.".into(), "empty label"),
        (r"\[x".into(), r"cannot begin with '\['"),
    ] {
        let registered = DnsUpdater::register(DnsRegistration {
            instance: instance.clone(),
            ..registration(&dns)
        })
        .await;
        let error = registered.err().expect(&instance).to_string();
        let named = format!("bad instance name {instance:?}");
        assert!(error.contains(&named) && error.contains(reason), "{error}");
    }
    assert!(dns.requests.lock().unwrap().is_empty());
}

/// No server could take these, so the caller hears of them at once.
#[tokio::test]
async fn a_registration_dns_cannot_carry_is_an_error_and_sends_nothing() {
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let label = |len| "i".repeat(len);
    let txt = |len| vec![("k".to_string(), "v".repeat(len - "k=".len()))];

    let key = |name: String| TsigKey {
        name,
        algorithm: TsigAlgo::HmacSha256,
        secret: vec![7; 32],
    };

    for (setting, instance, txt, tsig) in [
        ("bad instance name", label(64), vec![], None),
        ("bad TXT record", label(63), txt(256), None),
        ("bad key name", label(63), vec![], Some(key(String::new()))),
        ("bad key name", label(63), vec![], Some(key(label(64)))),
    ] {
        let registered = DnsUpdater::register(DnsRegistration {
            instance,
            txt,
            tsig,
            ..registration(&dns)
        })
        .await;
        let error = registered.err().expect(setting).to_string();
        assert!(error.starts_with(setting), "{error}");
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

/// The first message that goes out for it, as it is on the wire.
async fn first_message(registration: DnsRegistration) -> Vec<u8> {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let registration = DnsRegistration {
        server: listener.local_addr().unwrap(),
        ..registration
    };
    let received = async move {
        let (mut conn, _) = listener.accept().await.unwrap();
        let mut message = vec![0; conn.read_u16().await.unwrap().into()];
        conn.read_exact(&mut message).await.unwrap();
        message
    };
    let (registered, message) = tokio::join!(DnsUpdater::register(registration), received);
    registered.expect("a registration that check() takes");
    message
}

/// TXT strings that take `bytes` in a message. Each has a byte for its length and
/// two for `k=`.
fn txt_of(mut bytes: usize) -> Vec<(String, String)> {
    let mut strings = Vec::new();
    while bytes > 0 {
        let len = if bytes > 256 {
            256.min(bytes - 3)
        } else {
            bytes
        };
        strings.push(("k".to_string(), "v".repeat(len - 3)));
        bytes -= len;
    }
    strings
}

/// How long a TXT record a registration may have.
fn most_taken(with_txt: impl Fn(usize) -> DnsRegistration) -> usize {
    let taken = |bytes: &usize| with_txt(*bytes).check().is_ok();
    (3..=65535).rev().find(taken).expect("a TXT that fits")
}

/// A message over TCP has up to 65535 bytes. A little less can be used, since
/// hickory needs room for a name in full before it shortens it.
#[tokio::test]
async fn an_update_goes_out_whole_or_is_refused() {
    let instance = "i".repeat(63);
    let in_zone = format!("{instance}._epics-ca._tcp.test.local.");
    for key in [None, Some("epics-key"), Some(&*in_zone)] {
        let with_txt = |bytes| DnsRegistration {
            zone: "test.local.".into(),
            instance: instance.clone(),
            host: "motor-host".into(),
            txt: txt_of(bytes),
            tsig: key.map(|name| TsigKey {
                name: name.into(),
                algorithm: TsigAlgo::HmacSha256,
                secret: vec![7; 32],
            }),
            ..Default::default()
        };
        let most = most_taken(with_txt);

        let sent = first_message(with_txt(most)).await;
        let message = Message::from_vec(&sent).unwrap();
        assert!(!message.truncated(), "{key:?}: records left out");
        assert_eq!(message.name_servers().len(), 3, "{key:?}");
        assert_eq!(message.signature().len(), key.iter().len(), "{key:?}");
        let unused = 65535 - sent.len();
        assert!(unused < 255, "{key:?}: {unused}");

        for bytes in [most + 1, 100_000] {
            let refused = DnsUpdater::register(with_txt(bytes)).await.err();
            let error = refused.expect("too long").to_string();
            let named = error.starts_with("bad TXT record: ") && error.contains("65535 bytes");
            assert!(named, "{key:?}, {bytes}: {error}");
        }
    }
}

/// A zone may be bad by itself, or too long only below the service name.
#[test]
fn a_bad_zone_is_quoted_in_the_error() {
    for zone in [
        String::new(),
        "two..dots".to_string(),
        vec!["i".repeat(60); 4].join("."),
    ] {
        let registration = DnsRegistration {
            zone: zone.clone(),
            ..Default::default()
        };
        let error = registration.check().unwrap_err().to_string();
        assert!(error.contains(&format!("bad zone {zone:?}")), "{error}");
    }
}

/// Each last label is the longest one that leaves the full name at 255 bytes,
/// the root's one included.
#[test]
fn a_name_of_256_bytes_is_refused() {
    let name = |last| {
        format!(
            "{}{}",
            format!("{}.", "i".repeat(63)).repeat(3),
            "i".repeat(last)
        )
    };
    let base = || DnsRegistration {
        zone: "test.local.".into(),
        instance: "motor-ioc".into(),
        host: "motor-host".into(),
        ..Default::default()
    };
    for (what, last, registration) in [
        (
            "instance name",
            35,
            &(|last| DnsRegistration {
                instance: name(last),
                ..base()
            }) as &dyn Fn(usize) -> DnsRegistration,
        ),
        ("host name", 50, &|last| DnsRegistration {
            host: name(last),
            ..base()
        }),
        ("host name", 61, &|last| DnsRegistration {
            host: name(last) + ".",
            ..base()
        }),
    ] {
        registration(last).check().unwrap();
        let error = registration(last + 1).check().unwrap_err().to_string();
        let named = error.contains(&format!("bad {what}"));
        assert!(named && error.contains("exceed 255: 256"), "{error}");
    }
}

/// The third is 1 once it is cut to 32 bits.
#[test]
fn a_ttl_that_does_not_fit_is_refused() {
    for (seconds, taken) in [
        (0x7fff_ffff, true),
        (0x8000_0000, false),
        (0x1_0000_0001, false),
    ] {
        let checked = DnsRegistration {
            ttl: Duration::from_secs(seconds),
            ..Default::default()
        }
        .check();
        let named = format!("bad TTL of {seconds} s");
        assert_eq!(checked.is_ok(), taken, "{checked:?}");
        assert!(checked.err().is_none_or(|e| e.to_string().contains(&named)));
    }
}

/// A server whose startup is cancelled during the first attempt.
#[tokio::test]
async fn a_register_call_dropped_during_its_attempt_unregisters() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let received = Arc::new(Notify::new());
    let dns = DnsServer::start({
        let received = received.clone();
        move |request| {
            if request.op_code() == OpCode::Update {
                received.notify_one();
            }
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
    assert_eq!(requests[0].op_code(), OpCode::Update);
    assert!(!requests[0].signature().is_empty(), "the UPDATE is signed");
}

/// The server finds the key by the name on the wire, whose lower case is signed.
#[tokio::test]
async fn an_update_is_signed_under_the_key_name_that_bind_reads() {
    for (name, on_the_wire) in [
        ("Epics-Key.test", &["epics-key", "test"][..]),
        (r"A\101.b\.c", &["ae", "b.c"]),
        ("\"host=a b\"", &["host=a b"]),
        ("*_\u{e9}", &["*_\u{e9}"]),
        ("@", &[]),
    ] {
        let dns = DnsServer::start(|_| Some(ResponseCode::NotAuth)).await;
        let file = format!("key {name} {{ algorithm hmac-sha256; secret \"AAAA\"; }};");
        let _updater = DnsUpdater::register(DnsRegistration {
            tsig: Some(TsigKey::from_bind_str(&file).unwrap()),
            ..registration(&dns)
        })
        .await
        .expect(name);

        let requests = dns.requests.lock().unwrap();
        let signed_under: Vec<_> = requests[0].signature()[0].name().iter().collect();
        let on_the_wire: Vec<_> = on_the_wire.iter().map(|label| label.as_bytes()).collect();
        assert_eq!(signed_under, on_the_wire, "{name}");
    }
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

/// Nothing runs after `shutdown` returns in a process that exits, so what it
/// has not done by then is never done.
#[tokio::test]
async fn the_records_are_gone_when_shutdown_returns() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let dns = DnsServer::start(|_| Some(ResponseCode::NoError)).await;
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    assert_eq!(dns.records().len(), 3);

    updater.shutdown().await;

    assert_eq!(dns.records(), [""; 0]);
    assert!(seen.logged(&["INFO", "unregistered on shutdown"]));
}

/// The lookup for an earlier run's record follows the registration, and a
/// server that leaves it unanswered must not cost the IOC its deletes.
#[tokio::test]
async fn shutdown_does_not_wait_for_an_unanswered_lookup() {
    let dns = DnsServer::start_polled(|request| match request.op_code() {
        OpCode::Query => Poll::Pending,
        _ => Poll::Ready(Some(ResponseCode::NoError)),
    })
    .await;
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    until("the lookup", &Seen::default(), || {
        let requests = dns.requests.lock().unwrap();
        requests.iter().any(|r| r.op_code() == OpCode::Query)
    })
    .await;

    updater.shutdown().await;

    assert_eq!(dns.records(), [""; 0]);
}

/// An attempt whose answer was lost looks failed to the IOC, though its records
/// are in the zone.
#[tokio::test]
async fn shutdown_between_two_attempts_to_register_sends_the_deletes() {
    let dns = DnsServer::start(|request| is_delete(request).then_some(ResponseCode::NoError)).await;
    // Whose period, 30 s, outlasts the test: only the shutdown ends the wait.
    let updater = DnsUpdater::register(registration(&dns)).await.unwrap();
    let applied = srv(0, 5064, "motor-host.test.local.");
    dns.zone.lock().unwrap().push(applied);

    updater.shutdown().await;

    assert_eq!(dns.records(), [""; 0]);
    let requests = dns.requests.lock().unwrap();
    let sent: Vec<bool> = requests.iter().map(is_delete).collect();
    assert_eq!(sent, [false, true, true], "is it a delete");
}

/// A server that takes an UPDATE to register at once if `first`, and leaves each
/// later one until `late` is set.
async fn slow_server(first: bool, late: &Arc<AtomicBool>) -> DnsServer {
    let (first, late) = (AtomicBool::new(first), late.clone());
    DnsServer::start_polled(move |request| {
        if !is_add(request) || late.load(Ordering::Relaxed) || first.swap(false, Ordering::Relaxed)
        {
            Poll::Ready(Some(ResponseCode::NoError))
        } else {
            Poll::Pending
        }
    })
    .await
}

/// A server that is slow, not gone, applies the UPDATE it was sent sooner or
/// later: after the deletes, if they overtake it, and nothing deletes the
/// records of an IOC that has ended.
#[tokio::test]
async fn no_record_comes_back_from_a_registration_that_shutdown_overtook() {
    for (state, registered, keepalive_ms) in [
        ("in a refresh", true, 1),
        ("after an attempt", false, 30_000),
    ] {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let late = Arc::new(AtomicBool::new(false));
        let dns = slow_server(registered, &late).await;
        // An attempt is given up after 5 s.
        tokio::time::pause();
        let updater = DnsUpdater::register(DnsRegistration {
            keepalive: Period::from_millis(NonZeroU64::new(keepalive_ms).unwrap()),
            ..registration(&dns)
        })
        .await
        .unwrap();
        let sent = 1 + usize::from(registered);
        until("the unanswered UPDATE", &seen, || {
            count(&dns, is_add) >= sent
        })
        .await;
        tokio::time::resume();

        updater.shutdown().await;

        assert_eq!(dns.records(), [""; 0], "{state}: after the shutdown");
        assert!(seen.logged(&["WARN", "records are deleted", "still unanswered"]));
        assert!(!seen.logged(&["unregistered on shutdown"]));
        let (adds, deletes) = (count(&dns, is_add), count(&dns, is_delete));
        late.store(true, Ordering::Relaxed);
        dns.ask_again.notify_waiters();
        until("the deletes behind each UPDATE", &seen, || {
            let behind = 2 * (adds - usize::from(registered));
            count(&dns, is_delete) == deletes + behind
        })
        .await;
        assert_eq!(count(&dns, is_add), adds, "{state}");
        assert_eq!(dns.records(), [""; 0], "{state}: after the late UPDATE");
    }
}

#[tokio::test]
async fn shutdown_says_unregistered_once_the_late_registration_is_deleted_too() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let late = Arc::new(AtomicBool::new(false));
    let dns = slow_server(true, &late).await;
    let updater = DnsUpdater::register(DnsRegistration {
        keepalive: Period::from_millis(NonZeroU64::new(1).unwrap()),
        ..registration(&dns)
    })
    .await
    .unwrap();
    until("the unanswered refresh", &seen, || count(&dns, is_add) == 2).await;

    tokio::join!(updater.shutdown(), async {
        until("the deletes", &seen, || dns.records().is_empty()).await;
        late.store(true, Ordering::Relaxed);
        dns.ask_again.notify_waiters();
    });

    assert_eq!(dns.records(), [""; 0]);
    assert!(seen.logged(&["INFO", "unregistered on shutdown"]));
}

/// Each unanswered UPDATE holds a connection open.
#[tokio::test(start_paused = true)]
async fn a_server_that_answers_nothing_is_sent_sixteen_updates_and_no_more() {
    let seen = Seen::default();
    let _log = tracing::subscriber::set_default(seen.clone());
    let late = Arc::new(AtomicBool::new(false));
    let dns = slow_server(false, &late).await;
    let _updater = DnsUpdater::register(DnsRegistration {
        keepalive: Period::from_millis(NonZeroU64::new(1).unwrap()),
        ..registration(&dns)
    })
    .await
    .unwrap();
    until("an attempt that sends nothing", &seen, || {
        seen.logged(&["WARN", "registration failed", "sending no more"])
    })
    .await;
    assert_eq!(count(&dns, is_add), 16);

    late.store(true, Ordering::Relaxed);
    dns.ask_again.notify_waiters();

    until("the registration", &seen, || {
        seen.logged(&["INFO", "DNS UPDATE: registered"])
    })
    .await;
}

/// On a paused clock, which skips to the next deadline when only the network is
/// left to wait for. An attempt that gets no answer is given up after 5 s.
#[tokio::test(start_paused = true)]
async fn a_server_that_never_answers_holds_shutdown_for_two_seconds() {
    for (state, keepalive_ms, attempts) in
        [("between two attempts", 30_000, 1), ("in an attempt", 1, 2)]
    {
        let seen = Seen::default();
        let _log = tracing::subscriber::set_default(seen.clone());
        let dns = DnsServer::start_polled(|_| Poll::Pending).await;
        let updater = DnsUpdater::register(DnsRegistration {
            keepalive: Period::from_millis(NonZeroU64::new(keepalive_ms).unwrap()),
            ..registration(&dns)
        })
        .await
        .unwrap();
        until("the attempts", &seen, || {
            dns.requests.lock().unwrap().len() >= attempts
        })
        .await;

        let begun = tokio::time::Instant::now();
        updater.shutdown().await;

        let took = begun.elapsed();
        let bound = Duration::from_secs(2)..Duration::from_millis(2100);
        assert!(bound.contains(&took), "{state}: {took:?}");
        assert!(seen.logged(&["WARN", "delete on shutdown failed", "no answer in time"]));
    }
}
