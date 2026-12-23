//! Dynamic DNS UPDATE (RFC 2136) for self-registering IOCs.
//!
//! On startup an IOC sends a single UPDATE message to the configured
//! DNS server adding three records:
//!
//! - `_epics-ca._tcp.<zone>           PTR  <instance>._epics-ca._tcp.<zone>`
//! - `<instance>._epics-ca._tcp.<zone> SRV  0 0 <port> <host>.<zone>`
//! - `<instance>._epics-ca._tcp.<zone> TXT  "k=v" "k=v" ...`
//!
//! Once these are in the zone, a second UPDATE deletes the SRV record that an
//! earlier run of the IOC left there for a port it no longer serves. DNS never
//! expires a record by itself: a TTL only limits caching.
//!
//! A background task adds the records again every `keepalive` period, which
//! restores any that the zone lost. When the [`DnsUpdater`] drops, that task
//! sends DELETE updates, which [`DnsUpdater::shutdown`] waits for. A server may
//! still apply an UPDATE it has not answered, so the deletes also follow each of
//! those on its own connection.
//!
//! Authentication is via TSIG (RFC 2845) — a shared symmetric key
//! the DNS admin issues from `tsig-keygen -a hmac-sha256 epics-key`.
//! Without a key the UPDATE is sent unsigned and most production
//! servers will reject it (BIND default `update-policy` requires
//! TSIG). For development with `update-policy { grant local-ddns
//! zonesub ANY; };` the unsigned path works.

#![cfg(feature = "discovery-dns-update")]

use std::convert::Infallible;
use std::fmt::Display;
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr};
use std::num::NonZeroU64;
use std::pin::Pin;
use std::str::FromStr;
use std::sync::Arc;
use std::task::{Context, Poll, ready};
use std::time::Duration;

use epics_base_rs::net::IfaceMap;
use epics_base_rs::runtime::log::{ErrlogSevEnum, errlog_sev_vprintf};
use epics_base_rs::runtime::task::{
    Elapsed, Instant, Period, deadline_from_now, sleep, timeout_at,
};

use bytes::{Buf, BufMut, BytesMut};
use futures_util::future::join_all;
use futures_util::{FutureExt, Stream, StreamExt, TryFutureExt};
use hickory_client::client::AsyncClient;
use hickory_client::error::ClientError;
use hickory_client::op::{Edns, Message, MessageType, OpCode, Query, ResponseCode, UpdateMessage};
use hickory_client::rr::rdata::{PTR, SRV, TXT};
use hickory_client::rr::{DNSClass, Name, RData, Record, RecordType};
use hickory_proto::error::{ProtoError, ProtoErrorKind, ProtoResult};
use hickory_proto::op::{Header, MessageFinalizer, MessageVerifier};
use hickory_proto::rr::dnssec::rdata::DNSSECRData;
use hickory_proto::rr::dnssec::rdata::tsig::TsigAlgorithm;
use hickory_proto::rr::dnssec::tsig::TSigner;
use hickory_proto::serialize::binary::{BinDecodable, BinDecoder};
use hickory_proto::xfer::{
    BufDnsStreamHandle, DnsClientStream, DnsExchangeSend, DnsMultiplexer, SerialMessage,
    StreamReceiver,
};
use hickory_proto::{DnsHandle, TokioTime};

use super::tsig::{TsigAlgo, TsigKey, labels};
use super::zone::instance_name;
use tokio::io::{AsyncRead, AsyncWrite, ReadBuf};
use tokio::net::{TcpStream, UdpSocket};

impl TsigAlgo {
    fn to_proto(self) -> TsigAlgorithm {
        match self {
            TsigAlgo::HmacSha256 => TsigAlgorithm::HmacSha256,
            TsigAlgo::HmacSha512 => TsigAlgorithm::HmacSha512,
        }
    }
}

/// What an IOC wants to register.
#[derive(Debug, Clone)]
pub struct DnsRegistration {
    /// DNS server to send UPDATE messages to (e.g. `10.0.0.1:53`).
    pub server: SocketAddr,
    /// Zone the IOC belongs to (e.g. `facility.local.` — trailing dot recommended).
    pub zone: String,
    /// Service-instance name (e.g. `motor-ioc`), of up to 63 bytes in UTF-8, or
    /// else in punycode. Becomes `<instance>._epics-ca._tcp.<zone>`. As in a zone
    /// file, a dot in it is written `\.` and a backslash `\\`: a plain dot begins
    /// another label.
    pub instance: String,
    /// Hostname target for the SRV record. Must already have an A record
    /// in the same zone (or another resolvable zone). Example: `motor-host`.
    pub host: String,
    /// UDP search port a client sends SEARCH to; a discovering client adds the
    /// SRV `host:port` to its SEARCH destinations. `CaServer` overwrites it
    /// with the port it serves.
    pub port: u16,
    /// Strings of the TXT record (key=value), each of up to 255 bytes. All of them
    /// go out in one message, which has up to 65535 bytes with the names and the
    /// signature.
    pub txt: Vec<(String, String)>,
    /// TTL on every record we add, in whole seconds and up to 2147483647.
    pub ttl: Duration,
    /// How often to add the records again, in case the zone lost them or the
    /// last attempt failed.
    pub keepalive: Period,
    /// Optional TSIG key for authenticated UPDATE.
    pub tsig: Option<TsigKey>,
}

const DEFAULT_KEEPALIVE: Period = Period::from_secs(NonZeroU64::new(30).unwrap());

/// For the server to take a connection, and again to answer a message on it.
const STEP_BOUND: Duration = Duration::from_secs(5);

/// A resolver takes a higher one as 0 (RFC 2181 8).
const MAX_TTL: u32 = i32::MAX as u32;

/// How many connections a server that answers none of them is given.
const MAX_UNANSWERED: usize = 16;

/// SRV records that fit in one message whatever their names are: each takes up
/// to 526 bytes.
const FIT_ONE_MESSAGE: usize = 100;

/// A port of this machine that nothing holds refuses a datagram at once.
const REFUSAL_BOUND: Duration = Duration::from_secs(1);

/// A peer that died without closing its connection is found out by this.
const TCP_KEEPALIVE: Duration = Duration::from_secs(15);

impl Default for DnsRegistration {
    fn default() -> Self {
        Self {
            server: "127.0.0.1:53".parse().unwrap(),
            zone: "local.".to_string(),
            instance: "ioc".to_string(),
            host: "localhost".to_string(),
            port: 5064,
            txt: Vec::new(),
            ttl: Duration::from_secs(60),
            keepalive: DEFAULT_KEEPALIVE,
            tsig: None,
        }
    }
}

impl DnsRegistration {
    /// Refuses, with the reason, what [`DnsUpdater::register`] would refuse:
    /// names, a key, TXT strings or a TTL that DNS cannot carry. Sends nothing.
    pub fn check(&self) -> Result<(), std::io::Error> {
        match Registration::new(self) {
            Ok(_) => Ok(()),
            Err(e) => Err(std::io::Error::new(ErrorKind::InvalidInput, e.to_string())),
        }
    }
}

/// Drop guard that owns the keepalive task and the registration
/// metadata required to send DELETE updates on shutdown.
pub struct DnsUpdater {
    /// Carries the time by which the deletes have to be done. Dropped unsent, it
    /// ends the registration too, with no such time.
    shutdown_tx: tokio::sync::oneshot::Sender<Instant>,
    task: tokio::task::JoinHandle<()>,
}

impl DnsUpdater {
    /// The most that [`Self::shutdown`] takes. Long enough for TCP to send a lost
    /// SYN again, which it does after 1 s.
    pub(crate) const SHUTDOWN_BOUND: Duration = Duration::from_secs(2);

    /// Registers the IOC and keeps it registered until the returned guard
    /// drops.
    ///
    /// Waits for the first attempt, but `Ok` does not mean that it succeeded:
    /// an attempt that fails is logged and made again every
    /// [`keepalive`](DnsRegistration::keepalive). `Err` is a registration no
    /// server could take, such as an instance name of more than 63 bytes.
    pub async fn register(reg: DnsRegistration) -> Result<Self, ClientError> {
        let (attempted_tx, attempted_rx) = tokio::sync::oneshot::channel();
        // Made before the wait, so that a caller that gives up on it
        // unregisters as well.
        let updater = Self::start(reg, attempted_tx)?;
        let _ = attempted_rx.await;
        Ok(updater)
    }

    /// [`Self::register`] without the wait: `attempted` closes after the first
    /// attempt.
    pub(crate) fn start(
        reg: DnsRegistration,
        attempted: tokio::sync::oneshot::Sender<()>,
    ) -> Result<Self, ClientError> {
        let registration = Registration::new(&reg)?;
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel();
        Ok(Self {
            shutdown_tx,
            task: tokio::spawn(run(registration, reg, attempted, shutdown_rx)),
        })
    }

    /// Deletes the IOC's records, also while an attempt to register them is
    /// under way. Returns once the server has answered, or after 2 seconds, when
    /// it may still have the records; the log says what became of them.
    ///
    /// Dropping the guard deletes them too, but without waiting, so a process
    /// that then exits may leave its records in the zone.
    pub async fn shutdown(self) {
        let _ = self
            .shutdown_tx
            .send(deadline_from_now(Self::SHUTDOWN_BOUND));
        let _ = self.task.await;
    }
}

async fn run(
    registration: Registration,
    reg: DnsRegistration,
    attempted_tx: tokio::sync::oneshot::Sender<()>,
    shutdown_rx: tokio::sync::oneshot::Receiver<Instant>,
) {
    let mut open = Open::default();
    let (registered_tx, registered_rx) = tokio::sync::oneshot::channel();
    let registered = keep_registered(
        &registration,
        &reg,
        &mut open.additions,
        attempted_tx,
        registered_tx,
    );
    let stale = async {
        // After the registration, which must not depend on a server that
        // takes UPDATEs also answering lookups.
        let _ = registered_rx.await;
        if let Err(e) = registration
            .delete_stale(&mut open.deletion, &mut open.doubtful)
            .await
        {
            tracing::warn!(error = %e,
                "DNS UPDATE: cannot delete the SRV record of an earlier run");
        }
        open.doubtful.clear();
    };
    // Raced as a whole, so that no wait in it can hold up the deletes.
    let by = tokio::select! {
        (never, ()) = async { tokio::join!(registered, stale) } => match never {},
        by = shutdown_rx => by.ok(),
    };
    match registration.unregister(open, by).await {
        Ok(()) => tracing::info!(zone = %reg.zone, instance = %reg.instance,
            "DNS UPDATE: unregistered on shutdown"),
        Err(e) => {
            tracing::info!(error = %e, "DNS UPDATE delete on shutdown failed");
            errlog_sev_vprintf(
                ErrlogSevEnum::Major,
                format_args!(
                    "DNS registration of {} may still be in the zone: {e}\n",
                    registration.of
                ),
            );
        }
    }
}

/// What a shutdown has to settle before the records are as they should be.
#[derive(Default)]
struct Open {
    /// Our records' additions that the server may still apply: it has neither
    /// answered them nor closed their connections.
    additions: Vec<Sent>,
    /// The deletion of earlier runs' records, if it is still unanswered.
    deletion: Option<Sent>,
    /// The records in it, until it is known that no IOC came up on their ports
    /// meanwhile, whose records they then are.
    doubtful: Vec<Record>,
}

/// Every attempt to register is made here, so that only an UPDATE the server
/// took is logged and counted as a registration. A failure is logged at INFO:
/// [`Registration::register`] warns of it, once and not at every retry.
async fn keep_registered(
    registration: &Registration,
    reg: &DnsRegistration,
    unanswered: &mut Vec<Sent>,
    attempted_tx: tokio::sync::oneshot::Sender<()>,
    registered_tx: tokio::sync::oneshot::Sender<()>,
) -> Infallible {
    let mut attempted_tx = Some(attempted_tx);
    let mut registered_tx = Some(registered_tx);
    loop {
        match registration.register(unanswered).await {
            Ok(()) => {
                if let Some(first) = registered_tx.take() {
                    let _ = first.send(());
                    tracing::info!(zone = %reg.zone, instance = %reg.instance,
                        server = %reg.server, "DNS UPDATE: registered");
                    metrics::counter!("ca_server_dns_update_register_total").increment(1);
                }
            }
            Err(e) if registered_tx.is_none() => {
                tracing::info!(error = %e, "DNS UPDATE refresh failed");
                metrics::counter!("ca_server_dns_update_refresh_failures_total").increment(1);
            }
            Err(e) => {
                tracing::info!(error = %e, retry_in = ?reg.keepalive.get(),
                    "DNS UPDATE registration failed");
            }
        }
        if let Some(tx) = attempted_tx.take() {
            let _ = tx.send(());
        }
        // Counted from the end of an attempt, which may take longer than this.
        sleep(reg.keepalive.get()).await;
    }
}

/// A message, and the connection it went out on. The server gets what is sent
/// there next after it.
struct Sent {
    connection: AsyncClient,
    reply: DnsExchangeSend,
}

impl Sent {
    fn new(connection: AsyncClient, message: Message) -> Self {
        let reply = connection.send(message);
        Self { connection, reply }
    }

    async fn reply(&mut self) -> Result<Message, ProtoError> {
        match self.reply.next().await {
            Some(reply) => Ok(reply?.into_message()),
            None => Err(ProtoError::from("closed")),
        }
    }
}

/// What the server did. The text of the error may differ from one attempt to
/// the next while this stays the same.
#[derive(Clone, Copy, PartialEq)]
enum Cause {
    /// It gave no answer, whatever the reason.
    Silent,
    /// The signature or the form of its answer is wrong.
    BadAnswer,
    /// It answered a lookup, but did not say whether there are such records.
    Unresolved,
    Answered(ResponseCode),
}

impl Cause {
    fn what_to_do(self) -> &'static str {
        match self {
            Self::Silent => "check its address and log, and that TCP reaches it",
            Self::BadAnswer => {
                "check that it is the zone's DNS server, and that a TSIG key and the clock are \
                 the same there"
            }
            Self::Unresolved => {
                "let it resolve names for this host, or delete old SRV records by hand"
            }
            Self::Answered(ResponseCode::Refused) => {
                "check that it is the zone's primary server and allows this host or its key"
            }
            Self::Answered(ResponseCode::NotAuth) => {
                "check that it is the zone's primary server and allows this host or its key, \
                 and that a TSIG key and the clock are the same there"
            }
            Self::Answered(ResponseCode::NotImp) => {
                "it takes no updates, so name the zone's primary server"
            }
            Self::Answered(_) => "its log may say why",
        }
    }
}

struct Failure {
    cause: Cause,
    server: SocketAddr,
    how: String,
}

impl Failure {
    /// A server that turns down a lookup may still take our UPDATEs.
    fn of_lookup(self) -> Self {
        let cause = match self.cause {
            Cause::Answered(_) => Cause::Unresolved,
            cause => cause,
        };
        Self { cause, ..self }
    }
}

impl From<Failure> for ClientError {
    fn from(Failure { cause, server, how }: Failure) -> Self {
        format!("DNS server {server}: {how}; {}", cause.what_to_do()).into()
    }
}

/// A [`DnsRegistration`] whose names, key, TXT strings and TTL DNS can carry.
struct Registration {
    /// Instance and zone as configured, for the console.
    of: String,
    /// Why the last attempt to register failed. `None` before the first too.
    failing: parking_lot::Mutex<Option<Cause>>,
    server: SocketAddr,
    zone: Name,
    srv: Record,
    txt: Record,
    ptr: Record,
    signer: Option<Arc<CodeKeepingSigner>>,
}

impl Registration {
    fn new(reg: &DnsRegistration) -> Result<Self, ClientError> {
        let bad_zone = |e: ProtoError| ClientError::from(format!("bad zone {:?}: {e}", reg.zone));
        if reg.zone.is_empty() {
            // hickory reads it as the root zone, which is ".".
            return Err(bad_zone("it is empty".into()));
        }
        let zone = Name::from_str(&reg.zone).map_err(bad_zone)?;
        let svc_type = Name::from_str(&format!("_epics-ca._tcp.{}", reg.zone))
            .and_then(fits)
            .map_err(bad_zone)?;
        let instance_fqdn = instance_fqdn(reg, &zone)
            .map_err(|e| ClientError::from(format!("bad instance name {:?}: {e}", reg.instance)))?;
        let host_fqdn = if reg.host.ends_with('.') {
            Name::from_str(&reg.host)
        } else {
            Name::from_str(&format!("{}.{}", reg.host, reg.zone))
        }
        .and_then(fits)
        .map_err(|e| ClientError::from(format!("bad host name {:?}: {e}", reg.host)))?;

        let signer = match &reg.tsig {
            Some(key) => {
                // Not `Name::from_str`, to which `\101` is octal. The MAC covers the
                // name in lower case (RFC 8945 4.3.3), and hickory signs it as given.
                let signer_name = labels(&key.name)
                    .ok()
                    .and_then(|labels| Name::from_labels(labels).ok())
                    .map(|name| name.to_lowercase())
                    .ok_or_else(|| ClientError::from(format!("bad key name {:?}", key.name)))?;
                let tsigner = TSigner::new(
                    key.secret.clone(),
                    key.algorithm.to_proto(),
                    signer_name,
                    300, // fudge: 300s skew tolerance per RFC 2845 recommendation
                )
                .map_err(|e| ClientError::from(format!("TSIG init: {e}")))?;
                Some(Arc::new(CodeKeepingSigner(tsigner)))
            }
            None => None,
        };

        let ttl = reg.ttl.as_secs();
        let ttl = u32::try_from(ttl)
            .ok()
            .filter(|&ttl| ttl <= MAX_TTL)
            .ok_or_else(|| {
                ClientError::from(format!("bad TTL of {ttl} s: DNS takes up to {MAX_TTL}"))
            })?;
        let mut txt_strs: Vec<String> = reg.txt.iter().map(|(k, v)| format!("{k}={v}")).collect();
        if txt_strs.is_empty() {
            // TXT rdata is one string or more (RFC 1035 3.3.14, RFC 6763 6.1).
            txt_strs.push(String::new());
        }
        let srv = RData::SRV(SRV::new(0, 0, reg.port, host_fqdn));
        let txt = RData::TXT(TXT::new(txt_strs));
        let ptr = RData::PTR(PTR(instance_fqdn.clone()));
        let registration = Self {
            of: format!("{:?} in {}", reg.instance, reg.zone),
            failing: parking_lot::Mutex::new(None),
            server: reg.server,
            zone,
            srv: Record::from_rdata(instance_fqdn.clone(), ttl, srv),
            txt: Record::from_rdata(instance_fqdn, ttl, txt),
            ptr: Record::from_rdata(svc_type, ttl, ptr),
            signer,
        };
        // Everything else in the UPDATE is short enough by now.
        registration
            .can_send(registration.addition())
            .map_err(|e| ClientError::from(format!("bad TXT record: {e}")))?;
        Ok(registration)
    }

    /// Builds `message` as it would go out. One that is too long would do so
    /// without the records that do not fit, which hickory only marks in it.
    fn can_send(&self, mut message: Message) -> Result<(), String> {
        let signed = match &self.signer {
            Some(signer) => message.finalize(signer.as_ref(), 0).map(drop),
            None => Ok(()),
        };
        let cut = signed
            .and_then(|()| message.to_vec())
            .and_then(|built| Ok(Header::read(&mut BinDecoder::new(&built))?.truncated()));
        match cut {
            Ok(false) => Ok(()),
            Err(e) if !matches!(e.kind(), ProtoErrorKind::MaxBufferSizeExceeded(_)) => {
                Err(e.to_string())
            }
            _ => Err(format!(
                "with it the UPDATE does not fit in the {} bytes of a DNS message",
                u16::MAX
            )),
        }
    }

    /// The console gets one line when this begins to fail, when the cause
    /// changes and when it works again.
    async fn register(&self, unanswered: &mut Vec<Sent>) -> Result<(), ClientError> {
        let attempt = self.attempt(unanswered).await;
        let now = attempt.as_ref().err().map(|failure| failure.cause);
        let attempt = attempt.map_err(ClientError::from);
        let mut failing = self.failing.lock();
        if *failing != now {
            let of = &self.of;
            match &attempt {
                Ok(()) => errlog_sev_vprintf(
                    ErrlogSevEnum::Info,
                    format_args!("DNS registration of {of} works again\n"),
                ),
                Err(e) => errlog_sev_vprintf(
                    ErrlogSevEnum::Major,
                    format_args!("DNS registration of {of} failed: {e}\n"),
                ),
            }
            *failing = now;
        }
        attempt
    }

    async fn attempt(&self, unanswered: &mut Vec<Sent>) -> Result<(), Failure> {
        unanswered.retain_mut(|sent| sent.reply().now_or_never().is_none());
        if unanswered.len() == MAX_UNANSWERED {
            let how = format!(
                "the last {MAX_UNANSWERED} UPDATEs are unanswered, sending no more until one is"
            );
            return Err(self.failed(Cause::Silent, how));
        }
        let connection = self.connect(None).await?;
        unanswered.push(Sent::new(connection, self.addition()));
        // It stays there if this is where the attempt is given up.
        let sent = unanswered.last_mut().expect("pushed above");
        let answer = by_deadline(None, sent.reply()).await;
        let reply = answer.map_err(|_| self.failed(Cause::Silent, NO_ANSWER))?;
        unanswered.pop();
        self.accepted(reply.map_err(|e| self.no_reply(e))?)
    }

    /// Without `by`, each step has its own bound.
    async fn unregister(&self, mut open: Open, by: Option<Instant>) -> Result<(), ClientError> {
        let (own, shared) = self.farewell(&open.doubtful);
        // The server gets these after the UPDATEs, however late it reads them
        // and even if this process is gone by then. BIND then applies the first
        // one only, so that is the one that undoes the UPDATE.
        let mut behind = Vec::new();
        for sent in &open.additions {
            for message in own.iter().chain([&shared]) {
                behind.push(sent.connection.send(message.clone()));
            }
        }
        if let Some(sent) = &open.deletion {
            for message in own.iter().rev().chain([&shared]) {
                behind.push(sent.connection.send(message.clone()));
            }
        }
        // On a new connection too: the ones above may never be read.
        let deleted = self.delete(&own, &shared, by).await;
        let mut unanswered: Vec<_> = open
            .additions
            .iter_mut()
            .chain(&mut open.deletion)
            .collect();
        if unanswered.is_empty() {
            return deleted;
        }
        let replies = join_all(unanswered.iter_mut().map(|sent| sent.reply()));
        if by_deadline(by, replies).await.is_err() {
            let so_far = match deleted {
                Ok(()) => "the records are deleted".to_owned(),
                Err(e) => e.to_string(),
            };
            return Err(ClientError::from(format!(
                "{so_far}; an earlier UPDATE is still unanswered, \
                 and so are the ones sent after it on its connection"
            )));
        }
        // For a server that applies the messages of a connection out of order,
        // which RFC 7766 6.2.1.1 allows.
        self.delete(&own, &shared, by).await
    }

    async fn delete(
        &self,
        own: &[Message],
        shared: &Message,
        by: Option<Instant>,
    ) -> Result<(), ClientError> {
        // Side by side, so that two take no longer than one.
        let replies = join_all(own.iter().map(|message| self.ask(message.clone(), by)));
        for reply in replies.await {
            self.accepted(reply?)?;
        }
        let reply = self.ask(shared.clone(), by).await?;
        match reply.response_code() {
            ResponseCode::YXRRSet => Ok(()),
            _ => Ok(self.accepted(reply)?),
        }
    }

    /// Deletes our records and puts the `doubtful` ones back, in two messages if
    /// one cannot hold both. Each of the two fits: the first is shorter than the
    /// addition, and the second no longer than the deletion it undoes.
    ///
    /// Then deletes the PTR record. That belongs to the instance name, which
    /// another IOC may be registered under too, so it goes only with the name's
    /// last SRV record.
    fn farewell(&self, doubtful: &[Record]) -> (Vec<Message>, Message) {
        let ours = [deletion(&self.srv), deletion(&self.txt)];
        let of = |records: &[&[Record]]| {
            let mut update = self.update();
            update.add_updates(records.concat());
            update
        };
        let mut own = vec![of(&[&ours, doubtful])];
        if self.can_send(own[0].clone()).is_err() {
            own = vec![of(&[&ours]), of(&[doubtful])];
        }

        let mut shared = self.update();
        // "RRset does not exist" (RFC 2136 2.4.3).
        let mut no_srv = Record::with(self.srv.name().clone(), RecordType::SRV, 0);
        no_srv.set_dns_class(DNSClass::NONE);
        shared.add_pre_requisite(no_srv);
        shared.add_update(deletion(&self.ptr));
        (own, shared)
    }

    /// Deletes the SRV records at our instance name that point at our host, on
    /// a port that nothing there holds any more. The rest are other IOCs'.
    ///
    /// Up to 0.38.2 the zone was added to the full name of a host in it too, so
    /// ours may be there under that name as well, unless another host has the
    /// name. At our own port that record is one we have replaced. With the zone
    /// added to a name outside it, such as `ioc7.bl2.`, the record may be the
    /// right one of a host in the zone.
    async fn delete_stale(
        &self,
        unanswered: &mut Option<Sent>,
        doubtful: &mut Vec<Record>,
    ) -> Result<(), ClientError> {
        let Some(RData::SRV(own)) = self.srv.data() else {
            unreachable!("made from SRV rdata")
        };
        let found = self.lookup(self.srv.name(), RecordType::SRV).await?;
        let at = |target: &Name| {
            let ours = |record: &&Record| {
                record.name() == self.srv.name()
                    && matches!(record.data(), Some(RData::SRV(srv))
                        if *srv == SRV::new(0, 0, srv.port(), target.clone()))
            };
            found.iter().filter(ours).cloned().collect::<Vec<_>>()
        };
        let mut doubled = Vec::new();
        if self.zone.zone_of(own.target())
            && let Ok(name) = own.target().clone().append_domain(&self.zone)
        {
            doubled = at(&name);
            if !doubled.is_empty() && self.may_be_a_host(&name).await {
                doubled.clear();
            }
        }
        let on_own_port = |record: &Record| match record.data() {
            Some(RData::SRV(srv)) => srv.port() == own.port(),
            _ => false,
        };
        let mut records = at(own.target());
        records.retain(|record| !on_own_port(record));
        let (replaced, old): (Vec<_>, Vec<_>) = doubled.into_iter().partition(on_own_port);
        records.extend(old);
        for records in replaced.chunks(FIT_ONE_MESSAGE) {
            let mut update = self.update();
            update.add_updates(records.iter().map(deletion));
            self.accepted(self.ask(update, None).await?)?;
            for record in records {
                tracing::info!(%record, "DNS UPDATE: deleted the SRV record of an earlier run");
            }
        }
        if records.is_empty() {
            return Ok(());
        }
        let mut addresses = Vec::new();
        for record in self.lookup(own.target(), RecordType::A).await? {
            if let Some(RData::A(address)) = record.data() {
                addresses.push(address.0);
            }
        }
        if !addresses.is_empty() {
            // An IOC may listen on another address of this machine only.
            let interfaces = IfaceMap::new()
                .map_err(|e| {
                    format!(
                        "cannot list the addresses of this machine: {e}; \
                         delete old SRV records by hand"
                    )
                })?
                .all();
            let interfaces = interfaces.iter().map(|interface| interface.ip);
            addresses = with_refusing(addresses, interfaces).await;
        }
        for records in records.chunks(FIT_ONE_MESSAGE) {
            // Not before the last deletion is answered, which can take long.
            let (kept, stale) = match addresses.is_empty() {
                true => (records.to_vec(), Vec::new()),
                false => by_port_held(records.to_vec(), &addresses).await,
            };
            for record in &kept {
                tracing::info!(%record, "DNS UPDATE: kept an SRV record whose port may be in use");
            }
            if stale.is_empty() {
                continue;
            }
            let mut update = self.update();
            update.add_updates(stale.iter().map(deletion));
            let connection = self.connect(None).await?;
            *doubtful = stale;
            let sent = unanswered.insert(Sent::new(connection, update));
            // Unbounded, since the records are open until then. The registration
            // is kept meanwhile, and a shutdown settles them.
            let reply = sent.reply().await;
            *unanswered = None;
            let deleted = match reply {
                Ok(reply) => {
                    self.accepted(reply)?;
                    Ok(())
                }
                // It may have been applied all the same.
                Err(e) => Err(self.no_reply(e)),
            };

            // An IOC binds its port before it registers, so one whose record this
            // has deleted holds the port by now.
            let (live, gone) = by_port_held(doubtful.clone(), &addresses).await;
            if !live.is_empty() {
                let mut update = self.update();
                update.add_updates(live);
                self.accepted(self.ask(update, None).await?)?;
            }
            deleted?;
            for record in &gone {
                tracing::info!(%record, "DNS UPDATE: deleted the SRV record of an earlier run");
            }
            // Or a shutdown during the next one would put them back.
            doubtful.clear();
        }
        Ok(())
    }

    /// Whether the server has an address of `name` or does not say.
    async fn may_be_a_host(&self, name: &Name) -> bool {
        for of in [RecordType::A, RecordType::AAAA] {
            match self.lookup(name, of).await {
                Ok(answers) if answers.is_empty() => {}
                Ok(_) => {
                    tracing::info!(host = %name,
                        "DNS UPDATE: kept the SRV records of another host, which has an address");
                    return true;
                }
                Err(e) => {
                    tracing::warn!(error = %e, host = %name,
                        "DNS UPDATE: kept the SRV records of what may be another host");
                    return true;
                }
            }
        }
        false
    }

    /// No records only if the server says in full that there are none.
    async fn lookup(&self, name: &Name, of: RecordType) -> Result<Vec<Record>, ClientError> {
        let mut lookup = Message::new();
        // The host may be in a zone that the server only resolves.
        lookup.set_recursion_desired(true);
        lookup.add_query(Query::query(name.clone(), of));
        let reply = self.ask(lookup, None).await;
        let mut reply = reply.map_err(Failure::of_lookup)?;
        let answers = reply.take_answers();
        let authority = reply.name_servers();
        let proves_none = authority.iter().any(|r| r.record_type() == RecordType::SOA);
        let how = match reply.response_code() {
            ResponseCode::NoError | ResponseCode::NXDomain if reply.truncated() => {
                format!("its answer for {name} is cut short")
            }
            ResponseCode::NXDomain => return Ok(Vec::new()),
            // RFC 2308 2.2: without the SOA record it may be a referral.
            ResponseCode::NoError if answers.is_empty() && !proves_none => {
                format!("does not say whether {name} has {of} records")
            }
            _ => {
                self.accepted(reply).map_err(Failure::of_lookup)?;
                return Ok(answers);
            }
        };
        Err(self.failed(Cause::Unresolved, how))?
    }

    fn addition(&self) -> Message {
        let mut update = self.update();
        update.add_updates([self.srv.clone(), self.txt.clone(), self.ptr.clone()]);
        update
    }

    /// An UPDATE that changes nothing yet. The server applies one whole or not
    /// at all (RFC 2136 3.7).
    fn update(&self) -> Message {
        let mut zone_section = Query::new();
        zone_section
            .set_name(self.zone.clone())
            .set_query_class(DNSClass::IN)
            .set_query_type(RecordType::SOA);
        let mut edns = Edns::new();
        edns.set_max_payload(4096).set_version(0);
        let mut update = Message::new();
        update
            .set_message_type(MessageType::Query)
            .set_op_code(OpCode::Update)
            .set_recursion_desired(false)
            .set_edns(edns);
        update.add_zone(zone_section);
        update
    }

    async fn ask(&self, message: Message, by: Option<Instant>) -> Result<Message, Failure> {
        let mut sent = Sent::new(self.connect(by).await?, message);
        let answer = by_deadline(by, sent.reply()).await;
        answer
            .map_err(|_| self.failed(Cause::Silent, NO_ANSWER))?
            .map_err(|e| self.no_reply(e))
    }

    async fn connect(&self, by: Option<Instant>) -> Result<AsyncClient, Failure> {
        // TCP because UPDATE messages can grow, and because it keeps their order.
        let (sender, outgoing) = BufDnsStreamHandle::new(self.server);
        let connection = Connection::open(self.server, outgoing).map_err(ProtoError::from);
        // A message that times out in there is forgotten; `Registration` has to
        // know of it until it is answered.
        let messages = DnsMultiplexer::with_timeout(
            Box::pin(connection),
            sender,
            Duration::MAX,
            self.signer.clone(),
        );
        let (client, background) = by_deadline(by, AsyncClient::connect(messages))
            .await
            .map_err(|_| self.failed(Cause::Silent, "no connection in time"))?
            .map_err(|e| self.no_reply(e))?;
        tokio::spawn(background);
        Ok(client)
    }

    fn accepted(&self, reply: Message) -> Result<(), Failure> {
        match reply.response_code() {
            ResponseCode::NoError => Ok(()),
            code => {
                let how = format!("answered {}", code_text(code));
                Err(self.failed(Cause::Answered(code), how))
            }
        }
    }

    /// `e` is one of [`bad_answer`] if the server did answer. hickory's own words
    /// are not passed on: some ask to report the matter to that project.
    fn no_reply(&self, e: ProtoError) -> Failure {
        let how = match e.kind() {
            ProtoErrorKind::FormError { header, error } => {
                return match header.response_code() {
                    ResponseCode::NoError => self.failed(Cause::BadAnswer, error),
                    code => {
                        let how = format!("answered {}; {error}", code_text(code));
                        self.failed(Cause::Answered(code), how)
                    }
                };
            }
            // hickory keeps the kind of an error, but not its text.
            ProtoErrorKind::Io(e) if e.kind() == ErrorKind::UnexpectedEof => {
                "the connection closed within an answer".to_owned()
            }
            ProtoErrorKind::Io(e) => format!("the connection failed: {e}"),
            ProtoErrorKind::Timeout => "the connection timed out".to_owned(),
            _ => "the connection closed without an answer".to_owned(),
        };
        self.failed(Cause::Silent, how)
    }

    fn failed(&self, cause: Cause, how: impl Display) -> Failure {
        Failure {
            cause,
            server: self.server,
            how: how.to_string(),
        }
    }
}

const NO_ANSWER: &str = "no answer in time";

async fn by_deadline<T>(by: Option<Instant>, step: impl Future<Output = T>) -> Result<T, Elapsed> {
    timeout_at(by.unwrap_or_else(|| deadline_from_now(STEP_BOUND)), step).await
}

/// The host's addresses, and those of this machine's `interfaces` but the ones
/// that never refuse a port, at which every port would look held.
async fn with_refusing(
    mut host: Vec<Ipv4Addr>,
    interfaces: impl Iterator<Item = Ipv4Addr>,
) -> Vec<Ipv4Addr> {
    let others: Vec<_> = interfaces.filter(|ip| !host.contains(ip)).collect();
    let silent = join_all(others.iter().map(async |ip| {
        // More than one port, since another process may be given one before it
        // is asked.
        let asked = (0..3).map(async |_| {
            let free = UdpSocket::bind((*ip, 0)).await?.local_addr()?;
            refuses(*ip, free.port()).await
        });
        never_refuses(&join_all(asked).await)
    }))
    .await;
    let refusing = others.iter().zip(silent).filter(|(_, silent)| !silent);
    host.extend(refusing.map(|(ip, _)| ip));
    host
}

/// Whether what came of asking an address for ports that nothing holds shows
/// that it refuses none. An error that is not about the address, such as no
/// file descriptor left, shows nothing.
fn never_refuses(asked: &[std::io::Result<bool>]) -> bool {
    asked.iter().all(|refused| match refused {
        Ok(refused) => !refused,
        Err(e) => matches!(
            e.kind(),
            ErrorKind::AddrNotAvailable
                | ErrorKind::HostUnreachable
                | ErrorKind::NetworkUnreachable
                | ErrorKind::PermissionDenied
        ),
    })
}

/// The SRV records whose port something at one of `addresses` holds, or may
/// hold, and the rest.
async fn by_port_held(records: Vec<Record>, addresses: &[Ipv4Addr]) -> (Vec<Record>, Vec<Record>) {
    let held = join_all(records.iter().map(async |record| {
        let Some(RData::SRV(srv)) = record.data() else {
            return true;
        };
        for address in addresses {
            if !matches!(refuses(*address, srv.port()).await, Ok(true)) {
                return true;
            }
        }
        false
    }))
    .await;
    let (held, free): (Vec<_>, Vec<_>) = records.into_iter().zip(held).partition(|(_, held)| *held);
    let records = |of: Vec<(Record, bool)>| of.into_iter().map(|(record, _)| record).collect();
    (records(held), records(free))
}

/// Whether nothing holds a UDP port of this machine. False as well when
/// `address` is another machine's, as it is for an IOC in a container, or for
/// one of two hosts behind one name.
///
/// Binding the port would tell too, but an IOC that starts at that moment could
/// then not bind it. An empty datagram means nothing to a CA server.
async fn refuses(address: Ipv4Addr, port: u16) -> std::io::Result<bool> {
    let answer = async {
        let socket = UdpSocket::bind((address, 0)).await?;
        socket.connect((address, port)).await?;
        socket.send(&[]).await?;
        socket.recv(&mut [0]).await
    };
    match timeout_at(deadline_from_now(REFUSAL_BOUND), answer).await {
        Ok(Err(e)) => match e.kind() {
            // Windows calls it a reset.
            ErrorKind::ConnectionRefused | ErrorKind::ConnectionReset => Ok(true),
            _ => Err(e),
        },
        Ok(Ok(_)) | Err(_) => Ok(false),
    }
}

/// "Delete An RR From An RRset": the one with this rdata (RFC 2136 2.5.4).
fn deletion(record: &Record) -> Record {
    let mut record = record.clone();
    record.set_dns_class(DNSClass::NONE).set_ttl(0);
    record
}

fn code_text(code: ResponseCode) -> String {
    format!("{code} (rcode {})", u16::from(code))
}

/// Whether `message` is a response to `question`, valid or not. A server may
/// leave the question out of it, and any section of an UPDATE (RFC 2136 3.8).
fn is_response(message: &[u8], question: &[u8]) -> bool {
    const RESPONSE: u8 = 0x80;
    const OP_CODE: u8 = 0x78;
    let (Some([id @ .., flags, code]), Some([asked_id @ .., asked_flags, _])) =
        (message.first_chunk::<4>(), question.first_chunk::<4>())
    else {
        return false;
    };
    // Some servers turn a message down with opcode 0 whatever it had: unbound and
    // the PowerDNS Recursor with NOTIMP, those made with miekg/dns with FORMERR.
    // The other codes can mean success to us.
    let turned_down = matches!(
        ResponseCode::from(0, code & 0xf),
        ResponseCode::FormErr
            | ResponseCode::ServFail
            | ResponseCode::NotImp
            | ResponseCode::Refused
            | ResponseCode::NotAuth
    );
    id == asked_id
        && flags & RESPONSE != 0
        && (flags & OP_CODE == asked_flags & OP_CODE || turned_down)
        && (asked_flags & OP_CODE != 0
            || queries(message)
                .is_none_or(|of| of.is_empty() || queries(question).as_ref() == Some(&of)))
}

/// `None` if they cannot be read.
fn queries(message: &[u8]) -> Option<Vec<Query>> {
    let mut decoder = BinDecoder::new(message);
    let count = Header::read(&mut decoder).ok()?.query_count().into();
    Message::read_queries(&mut decoder, count).ok()
}

/// The error of a response that is not valid, with its response code if that can
/// be read. hickory's client makes no error of this kind.
fn bad_answer(reply: &[u8], how: &'static str) -> ProtoError {
    // The rest of a message may hold the upper bits of the code (EDNS).
    let header = match Message::from_vec(reply) {
        Ok(message) => *message.header(),
        Err(_) => Header::read(&mut BinDecoder::new(reply)).unwrap_or_default(),
    };
    let error = Box::new(how.into());
    ProtoErrorKind::FormError { header, error }.into()
}

/// What is wrong with the signature of a reply that failed its check.
fn signature_flaw(reply: &[u8]) -> &'static str {
    let reply = Message::from_vec(reply).unwrap_or_default();
    match reply.signature().first().and_then(Record::data) {
        // RFC 8945 5.3.2: the server has no such key, or another secret for it.
        Some(RData::DNSSEC(DNSSECRData::TSIG(tsig))) if tsig.mac().is_empty() => {
            "it rejects the TSIG key"
        }
        Some(_) => "its answer's signature is not right for our key and clock",
        None => "its answer is not signed",
    }
}

/// A connection that reads the response to the first message sent on it, and
/// fails if that is not valid. All else is skipped, while hickory takes any
/// message with the id for the answer. It drops one that it cannot read, as if
/// there were none, and its own connection ends at a message of no bytes.
struct Connection {
    server: SocketAddr,
    socket: TcpStream,
    outgoing: StreamReceiver,
    /// The first message.
    question: Option<Vec<u8>>,
    /// Each message has its length before it, here and in `unread`.
    unwritten: BytesMut,
    unread: BytesMut,
}

impl Connection {
    async fn open(server: SocketAddr, outgoing: StreamReceiver) -> std::io::Result<Self> {
        let socket = TcpStream::connect(server).await?;
        socket.set_nodelay(true)?;
        let keepalive = socket2::TcpKeepalive::new()
            .with_time(TCP_KEEPALIVE)
            .with_interval(TCP_KEEPALIVE);
        let _ = socket2::SockRef::from(&socket).set_tcp_keepalive(&keepalive);
        Ok(Self {
            server,
            socket,
            outgoing,
            question: None,
            unwritten: BytesMut::new(),
            unread: BytesMut::new(),
        })
    }

    fn next_read(&mut self) -> Option<BytesMut> {
        let len = u16::from_be_bytes(*self.unread.first_chunk()?);
        let end = 2 + usize::from(len);
        (end <= self.unread.len()).then(|| self.unread.split_to(end).split_off(2))
    }
}

impl Stream for Connection {
    type Item = Result<SerialMessage, ProtoError>;

    fn poll_next(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Option<Self::Item>> {
        let this = &mut *self;
        while let Poll::Ready(Some(message)) = this.outgoing.poll_next_unpin(cx) {
            let message = message.bytes();
            this.question.get_or_insert_with(|| message.to_vec());
            this.unwritten.put_u16(message.len() as u16);
            this.unwritten.put_slice(message);
        }
        while this.unwritten.has_remaining()
            && let Poll::Ready(written) =
                Pin::new(&mut this.socket).poll_write(cx, &this.unwritten)?
        {
            this.unwritten.advance(written);
        }
        loop {
            while let Some(message) = this.next_read() {
                let question = this.question.as_ref();
                if question.is_some_and(|question| is_response(&message, question)) {
                    return Poll::Ready(Some(match Message::from_vec(&message) {
                        Ok(_) => Ok(SerialMessage::new(message.to_vec(), this.server)),
                        Err(_) => Err(bad_answer(&message, "its answer is cut off or garbled")),
                    }));
                }
            }
            let mut bytes = [0; 4096];
            let mut bytes = ReadBuf::new(&mut bytes);
            ready!(Pin::new(&mut this.socket).poll_read(cx, &mut bytes))?;
            if bytes.filled().is_empty() {
                let cut_off = !this.unread.is_empty();
                let error = std::io::Error::from(ErrorKind::UnexpectedEof);
                return Poll::Ready(cut_off.then(|| Err(error.into())));
            }
            this.unread.extend_from_slice(bytes.filled());
        }
    }
}

impl Display for Connection {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TCP({})", self.server)
    }
}

impl DnsClientStream for Connection {
    type Time = TokioTime;

    fn name_server_addr(&self) -> SocketAddr {
        self.server
    }
}

/// A `TSigner` whose failed check of a reply still names the reply's response
/// code. A server that rejects the key answers unsigned (RFC 8945 5.2), and
/// hickory drops such a reply, code and all.
struct CodeKeepingSigner(TSigner);

impl MessageFinalizer for CodeKeepingSigner {
    fn finalize_message(
        &self,
        message: &Message,
        current_time: u32,
    ) -> ProtoResult<(Vec<Record>, Option<MessageVerifier>)> {
        let (records, verifier) = self.0.finalize_message(message, current_time)?;
        let verifier = verifier.map(|mut verify| -> MessageVerifier {
            Box::new(move |reply| {
                verify(reply).map_err(|_| bad_answer(reply, signature_flaw(reply)))
            })
        });
        Ok((records, verifier))
    }

    /// Lookups are signed too: the key may be what selects the view of the
    /// zone that the UPDATEs change.
    fn should_finalize_message(&self, _: &Message) -> bool {
        true
    }
}

/// hickory counts no byte for the root, so it takes a name of 256 bytes, and
/// sends it if its end can be compressed.
fn fits(name: Name) -> ProtoResult<Name> {
    match name.len() + 1 {
        ..=255 => Ok(name),
        len => Err(ProtoErrorKind::DomainNameTooLong(len).into()),
    }
}

/// The name that the zone snippet gives the instance, in `zone`.
fn instance_fqdn(reg: &DnsRegistration, zone: &Name) -> Result<Name, String> {
    let labels = labels(&instance_name(&reg.instance))?;
    let fqdn = Name::from_labels(labels)
        .and_then(|name| name.append_domain(zone))
        .and_then(fits)
        .map_err(|e| e.to_string())?;
    // hickory reads most plain names as the same name in lower case, and that is
    // how they are registered. It reads others as another name, or refuses them.
    let read = Name::from_str(&format!("{}._epics-ca._tcp.{}", reg.instance, reg.zone));
    Ok(read.ok().filter(|name| *name == fqdn).unwrap_or(fqdn))
}

// RTEMS-EXEC-MODEL-ALLOW(2): the module is built for the tokio backend only
// (discovery/mod.rs), and the port probe is tokio::net.
#[cfg(test)]
mod tests {
    use super::*;
    use named_port::HeldPort;

    const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;
    /// No interface has it, so it cannot be bound, like one in a VRF.
    const UNBINDABLE: Ipv4Addr = Ipv4Addr::new(192, 0, 2, 1);
    /// Can be bound, but no datagram can be sent to it.
    const SILENT: Ipv4Addr = Ipv4Addr::new(127, 255, 255, 255);

    async fn is_kept(port: u16, host: &[Ipv4Addr], interfaces: &[Ipv4Addr]) -> bool {
        let srv = SRV::new(0, 0, port, Name::from_str("motor-host.").unwrap());
        let record = Record::from_rdata(Name::root(), 60, RData::SRV(srv));
        let addresses = with_refusing(host.to_vec(), interfaces.iter().copied()).await;
        let (kept, stale) = by_port_held(vec![record], &addresses).await;
        assert_eq!(kept.len() + stale.len(), 1);
        !kept.is_empty()
    }

    #[tokio::test]
    async fn an_interface_that_never_refuses_a_port_keeps_no_ended_record() {
        let ended = HeldPort::udp();
        assert!(!is_kept(ended.port, &[HOST], &[HOST, UNBINDABLE, SILENT]).await);
        // The host's own addresses may be another machine's.
        for host in [UNBINDABLE, SILENT] {
            assert!(is_kept(ended.port, &[HOST, host], &[HOST, host]).await);
        }
    }

    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn a_port_held_on_an_interface_beside_one_that_never_refuses_keeps_its_record() {
        let other = Ipv4Addr::new(127, 0, 0, 9);
        let lease = HeldPort::udp();
        let port = lease.port;
        let _live = UdpSocket::bind((other, port)).await.unwrap();
        assert!(is_kept(port, &[HOST], &[HOST, UNBINDABLE, SILENT, other]).await);
        assert!(!is_kept(port, &[HOST], &[HOST, UNBINDABLE, SILENT]).await);
    }

    #[test]
    fn an_address_never_refuses_only_if_each_answer_says_so() {
        let silent = || Ok(false);
        let failed = |kind: ErrorKind| Err(std::io::Error::from(kind));
        for of_the_address in [
            silent(),
            failed(ErrorKind::AddrNotAvailable),
            failed(ErrorKind::PermissionDenied),
        ] {
            assert!(never_refuses(&[silent(), of_the_address, silent()]));
        }
        for of_something_else in [
            Ok(true),
            failed(ErrorKind::AddrInUse),
            failed(ErrorKind::OutOfMemory),
            #[cfg(unix)]
            Err(std::io::Error::from_raw_os_error(libc::EMFILE)),
        ] {
            assert!(!never_refuses(&[silent(), of_something_else, silent()]));
        }
    }
}
