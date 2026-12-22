//! Dynamic DNS UPDATE (RFC 2136) for self-registering IOCs.
//!
//! On startup an IOC sends a single UPDATE message to the configured
//! DNS server adding three records:
//!
//! - `_epics-ca._tcp.<zone>           PTR  <instance>._epics-ca._tcp.<zone>`
//! - `<instance>._epics-ca._tcp.<zone> SRV  0 0 <port> <host>.<zone>`
//! - `<instance>._epics-ca._tcp.<zone> TXT  "k=v" "k=v" ...`
//!
//! A background task refreshes those records every `keepalive`
//! period so they don't age out of the zone, and the `Drop` impl
//! sends DELETE updates so a graceful shutdown removes the records
//! immediately.
//!
//! Authentication is via TSIG (RFC 2845) — a shared symmetric key
//! the DNS admin issues from `tsig-keygen -a hmac-sha256 epics-key`.
//! Without a key the UPDATE is sent unsigned and most production
//! servers will reject it (BIND default `update-policy` requires
//! TSIG). For development with `update-policy { grant local-ddns
//! zonesub ANY; };` the unsigned path works.

#![cfg(feature = "discovery-dns-update")]

use std::net::SocketAddr;
use std::num::NonZeroU64;
use std::str::FromStr;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Period;

use futures_util::StreamExt;
use hickory_client::client::AsyncClient;
use hickory_client::error::ClientError;
use hickory_client::op::{Edns, Message, MessageType, OpCode, Query, ResponseCode, UpdateMessage};
use hickory_client::rr::rdata::{PTR, SRV, TXT};
use hickory_client::rr::{DNSClass, Name, RData, Record, RecordType};
use hickory_client::tcp::TcpClientStream;
use hickory_proto::DnsHandle;
use hickory_proto::error::{ProtoError, ProtoResult};
use hickory_proto::iocompat::AsyncIoTokioAsStd;
use hickory_proto::op::{MessageFinalizer, MessageVerifier};
use hickory_proto::rr::dnssec::rdata::tsig::TsigAlgorithm;
use hickory_proto::rr::dnssec::tsig::TSigner;
use hickory_proto::xfer::DnsMultiplexer;

use super::tsig::{TsigAlgo, TsigKey};
use tokio::net::TcpStream as TokioTcpStream;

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
    /// Service-instance label (e.g. `motor-ioc`). Becomes
    /// `<instance>._epics-ca._tcp.<zone>`.
    pub instance: String,
    /// Hostname target for the SRV record. Must already have an A record
    /// in the same zone (or another resolvable zone). Example: `motor-host`.
    pub host: String,
    /// UDP search port a client sends SEARCH to; a discovering client adds the
    /// SRV `host:port` to its SEARCH destinations. `CaServer` overwrites it
    /// with the port it serves.
    pub port: u16,
    /// TXT records (key=value).
    pub txt: Vec<(String, String)>,
    /// TTL on every record we add.
    pub ttl: Duration,
    /// How often to refresh the records to keep them fresh.
    pub keepalive: Period,
    /// Optional TSIG key for authenticated UPDATE.
    pub tsig: Option<TsigKey>,
}

const DEFAULT_KEEPALIVE: Period = Period::from_secs(NonZeroU64::new(30).unwrap());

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

/// Drop guard that owns the keepalive task and the registration
/// metadata required to send DELETE updates on shutdown.
pub struct DnsUpdater {
    shutdown_tx: Option<tokio::sync::oneshot::Sender<()>>,
    handle: Option<tokio::task::JoinHandle<()>>,
}

impl DnsUpdater {
    /// Registers the IOC and keeps it registered until the returned guard
    /// drops.
    ///
    /// Waits for the first attempt, but `Ok` does not mean that it succeeded:
    /// an attempt that fails is logged and made again every
    /// [`keepalive`](DnsRegistration::keepalive). `Err` is a registration no
    /// server could take, such as an instance name that is not a DNS name.
    pub async fn register(reg: DnsRegistration) -> Result<Self, ClientError> {
        let registration = Registration::new(&reg)?;
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel();
        let (attempted_tx, attempted_rx) = tokio::sync::oneshot::channel();
        // Made before the wait, so that a caller that gives up on it
        // unregisters as well.
        let updater = Self {
            shutdown_tx: Some(shutdown_tx),
            handle: Some(tokio::spawn(keep_registered(
                registration,
                reg,
                attempted_tx,
                shutdown_rx,
            ))),
        };
        let _ = attempted_rx.await;
        Ok(updater)
    }
}

/// Every attempt to register is made here, so that only an UPDATE the server
/// took is logged and counted as a registration.
async fn keep_registered(
    registration: Registration,
    reg: DnsRegistration,
    attempted_tx: tokio::sync::oneshot::Sender<()>,
    mut shutdown_rx: tokio::sync::oneshot::Receiver<()>,
) {
    let mut attempted_tx = Some(attempted_tx);
    let mut registered = false;
    loop {
        let attempt = registration.register().await;
        let first = attempt.is_ok() && !registered;
        match attempt {
            Ok(()) if registered => {}
            Ok(()) => {
                registered = true;
                tracing::info!(zone = %reg.zone, instance = %reg.instance,
                    server = %reg.server, "DNS UPDATE: registered");
                metrics::counter!("ca_server_dns_update_register_total").increment(1);
            }
            Err(e) if registered => {
                tracing::warn!(error = %e, "DNS UPDATE refresh failed");
                metrics::counter!("ca_server_dns_update_refresh_failures_total").increment(1);
            }
            Err(e) => {
                tracing::warn!(error = %e, retry_in = ?reg.keepalive.get(),
                    "DNS UPDATE registration failed");
            }
        }
        if let Some(tx) = attempted_tx.take() {
            let _ = tx.send(());
        }
        // After the registration, which must not depend on a server that
        // takes UPDATEs also answering lookups.
        if first && let Err(e) = registration.delete_stale().await {
            tracing::warn!(error = %e,
                "DNS UPDATE: cannot delete the SRV record of an earlier run");
        }
        // Counted from the end of an attempt, which may take longer than this.
        tokio::select! {
            _ = epics_base_rs::runtime::task::sleep(reg.keepalive.get()) => {}
            _ = &mut shutdown_rx => break,
        }
    }
    // Best-effort delete on shutdown.
    if let Err(e) = registration.send(UpdateOp::Delete).await {
        tracing::warn!(error = %e, "DNS UPDATE delete on shutdown failed");
    } else {
        tracing::info!(zone = %reg.zone, instance = %reg.instance,
            "DNS UPDATE: unregistered on shutdown");
    }
}

impl Drop for DnsUpdater {
    fn drop(&mut self) {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
        // Don't .await — Drop is sync. The keepalive task will see the
        // shutdown signal, send DELETE, then exit. Caller can hold the
        // handle to await it explicitly.
        if let Some(h) = self.handle.take() {
            // Detach.
            std::mem::drop(h);
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum UpdateOp {
    Add,
    Delete,
}

/// A [`DnsRegistration`] whose names, key and TXT strings DNS can carry.
struct Registration {
    server: SocketAddr,
    zone: Name,
    records: [Record; 3],
    signer: Option<Arc<CodeKeepingSigner>>,
}

impl Registration {
    fn new(reg: &DnsRegistration) -> Result<Self, ClientError> {
        let zone =
            Name::from_str(&reg.zone).map_err(|e| ClientError::from(format!("bad zone: {e}")))?;
        let svc_type = parse_or_err(&format!("_epics-ca._tcp.{}", reg.zone))?;
        let instance_fqdn = parse_or_err(&format!("{}._epics-ca._tcp.{}", reg.instance, reg.zone))?;
        let host_fqdn = if reg.host.ends_with('.') {
            parse_or_err(&reg.host)?
        } else {
            parse_or_err(&format!("{}.{}", reg.host, reg.zone))?
        };

        let signer = match &reg.tsig {
            Some(key) => {
                let signer_name = parse_or_err(&key.name)?;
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

        let ttl = reg.ttl.as_secs() as u32;
        let mut txt_strs: Vec<String> = reg.txt.iter().map(|(k, v)| format!("{k}={v}")).collect();
        if txt_strs.is_empty() {
            // TXT rdata is one string or more (RFC 1035 3.3.14, RFC 6763 6.1).
            txt_strs.push(String::new());
        }
        let srv = RData::SRV(SRV::new(0, 0, reg.port, host_fqdn));
        let txt = RData::TXT(TXT::new(txt_strs));
        let ptr = RData::PTR(PTR(instance_fqdn.clone()));
        let registration = Self {
            server: reg.server,
            zone,
            records: [
                Record::from_rdata(instance_fqdn.clone(), ttl, srv),
                Record::from_rdata(instance_fqdn, ttl, txt),
                Record::from_rdata(svc_type, ttl, ptr),
            ],
            signer,
        };
        // A TXT string over 255 bytes is found only by encoding it.
        registration
            .update(UpdateOp::Add)
            .to_vec()
            .map_err(|e| ClientError::from(format!("bad registration: {e}")))?;
        Ok(registration)
    }

    fn update(&self, op: UpdateOp) -> Message {
        let mut records = self.records.clone();
        if let UpdateOp::Delete = op {
            // "Delete An RR From An RRset": this rdata only (RFC 2136 2.5.4).
            for record in &mut records {
                record.set_dns_class(DNSClass::NONE).set_ttl(0);
            }
        }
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
        update.add_updates(records);
        update
    }

    /// Sends one UPDATE, which the server applies whole or not at all (RFC
    /// 2136 3.7), so `Ok` means every record of `op` is in the zone or out of
    /// it.
    async fn send(&self, op: UpdateOp) -> Result<(), ClientError> {
        let reply = exchange(self.server, self.signer.clone(), self.update(op))
            .await
            .map_err(|e| ClientError::from(format!("DNS server {}: {e}", self.server)))?;
        match reply.response_code() {
            ResponseCode::NoError => Ok(()),
            code => Err(ClientError::from(format!(
                "DNS server {} answered {}",
                self.server,
                code_text(code)
            ))),
        }
    }
}

async fn exchange(
    server: SocketAddr,
    signer: Option<Arc<CodeKeepingSigner>>,
    message: Message,
) -> Result<Message, ProtoError> {
    // TCP because UPDATE messages can grow.
    let (stream, sender) = TcpClientStream::<AsyncIoTokioAsStd<TokioTcpStream>>::new(server);
    let (client, bg) = AsyncClient::connect(DnsMultiplexer::new(stream, sender, signer)).await?;
    tokio::spawn(bg);
    match client.send(message).next().await {
        Some(reply) => Ok(reply?.into_message()),
        None => Err(ProtoError::from("the connection closed without a reply")),
    }
}

fn code_text(code: ResponseCode) -> String {
    format!("{code} (rcode {})", u16::from(code))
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
                verify(reply).map_err(|e| match Message::from_vec(reply) {
                    Ok(m) if m.response_code() != ResponseCode::NoError => {
                        ProtoError::from(format!("answered {}; {e}", code_text(m.response_code())))
                    }
                    _ => e,
                })
            })
        });
        Ok((records, verifier))
    }
}

fn parse_or_err(s: &str) -> Result<Name, ClientError> {
    Name::from_str(s).map_err(|e| ClientError::from(format!("bad name {s:?}: {e}")))
}
