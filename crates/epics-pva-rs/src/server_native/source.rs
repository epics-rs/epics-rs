//! [`ChannelSource`] — the trait every native PVA server is generic over.
//!
//! Uses our own [`crate::pvdata`] types, so only native types appear in the
//! public surface.

use epics_base_rs::error::CaError;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::sync::mpsc::error::TryRecvError;
use epics_base_rs::server::database::{ClientPutStarted, PvDatabase};
use epics_base_rs::types::RecordName;
use futures_util::FutureExt;
use std::borrow::Cow;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, Weak};

use super::update_queue::{QueueBudget, held_bytes};
use crate::proto::{BitSet, MessageType, Status};
use crate::pv_request::PvRequest;
use crate::pvdata::encode::{changed_bitset_paths, marked_changed_bitset};
use crate::pvdata::flat::FlatValue;
use crate::pvdata::{
    FieldDesc, NoConvert, PvField, PvStructure, Renumber, RpcReply, ScalarValue, convert,
    copy_marked, copy_marked_paths, marked_paths_alone,
};
use crate::server_native::shared_pv::{MonitorOutbox, SealQueue};
pub use epics_base_rs::server::access_security::{AccessChecked, AccessGate};
pub use epics_base_rs::server::database::ProcessMode;

/// One pvxs `RemoteLogger::logRemote()` diagnostic recorded by a source
/// while serving an operation. The wire layer turns each into an
/// IOID-tagged `CMD_MESSAGE` frame (`serverconn.cpp:146-160`:
/// `ioid:u32 + messageType:u8 + message:string`), so `level` is the
/// PVA `messageType` byte (`level2mtype`, `pvaproto.h:715`): pvxs
/// `Level::Warn` → [`MessageType::Warning`] (1), `Level::Crit` →
/// [`MessageType::Fatal`] (3).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RemoteLogMessage {
    pub level: MessageType,
    pub message: String,
}

/// pvxs `server::RemoteLogger` (`src/pvxs/srvcommon.h:97`) — the
/// source→client diagnostic channel every pvxs operation handle
/// (`ConnectOp`, `ExecOp`, `MonitorSetupOp`) implements.
///
/// A source records a diagnostic while it serves an operation; the wire
/// layer drains this sink once the source call returns and emits one
/// IOID-tagged `CMD_MESSAGE` Warning/Fatal frame per message *before*
/// that operation's reply (see `tcp.rs` `message_frames`). This is the
/// only path by which a source can talk to the client outside the
/// operation's own status/value — pvxs's IOC source layer uses it for
/// "present but unusable option" diagnostics that do NOT change the
/// negotiated outcome (`ioc/groupsource.cpp:560`,
/// `ioc/singlesource.cpp:129`, `ioc/iocsource.cpp:447`).
///
/// Cheap to clone (one `Arc`); every clone of a [`ChannelContext`] shares
/// the same sink, so a source may hand the context down through its own
/// layers and still have its diagnostics reach the connection that owns
/// the IOID. Messages recorded on a context that belongs to no operation
/// (channel lifecycle / watermark edges, where pvAccess has no IOID to
/// tag and pvxs correspondingly exposes no `RemoteLogger`) are never
/// drained and are dropped with the context.
#[derive(Debug, Clone)]
pub struct RemoteLog {
    /// `None` where nobody drains it.
    queued: Option<Arc<Mutex<Vec<RemoteLogMessage>>>>,
}

impl Default for RemoteLog {
    fn default() -> Self {
        Self {
            queued: Some(Arc::default()),
        }
    }
}

impl RemoteLog {
    /// The log of a context nobody drains.
    pub(crate) const fn unread() -> Self {
        Self { queued: None }
    }

    /// pvxs `logRemote(Level::Warn, msg)` — a `messageType=1` frame.
    pub fn warn(&self, message: impl Into<String>) {
        self.push(MessageType::Warning, message.into());
    }

    /// pvxs `logRemote(Level::Crit, msg)` — a `messageType=3` frame.
    pub fn crit(&self, message: impl Into<String>) {
        self.push(MessageType::Fatal, message.into());
    }

    pub(crate) fn push(&self, level: MessageType, message: String) {
        if let Some(queued) = &self.queued {
            queued
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(RemoteLogMessage { level, message });
        }
    }

    /// Drain every recorded diagnostic, in the order the source recorded
    /// them. The wire layer is the single caller; a source never drains
    /// its own sink.
    pub fn take(&self) -> Vec<RemoteLogMessage> {
        self.queued.as_ref().map_or_else(Vec::new, |queued| {
            std::mem::take(&mut *queued.lock().unwrap_or_else(|e| e.into_inner()))
        })
    }
}

/// Per-operation context surfaced to [`ChannelSource`] implementors
/// that need the downstream peer's identity (audit, ACL, gateway
/// credential pass-through). Fields mirror what `CONNECTION_VALIDATION`
/// established at handshake time, plus the peer's TCP socket address.
///
/// gateways use this to pick the correct upstream client
/// when the gateway maintains a per-credential connection pool to
/// the upstream IOC. Default trait methods that don't take a context
/// remain available so existing implementations are unaffected.
#[derive(Clone, Debug)]
pub struct ChannelContext {
    /// Downstream client TCP socket address.
    pub peer: SocketAddr,
    /// Peer identity in force for this operation — account, method,
    /// host, authority, and roles, exactly as CONNECTION_VALIDATION /
    /// the TLS handshake established them (see the
    /// [`ClientCredentials`](super::config::ClientCredentials) field
    /// docs for the security derivation rules: `host` and `roles` are
    /// server-derived and never wire-supplied). One immutable block is
    /// shared by refcount across every context minted under the same
    /// connection auth state, so per-operation contexts clone in O(1)
    /// and all layers read the same strings.
    pub creds: Arc<super::config::ClientCredentials>,
    /// Decoded INIT pvRequest value for the current operation, when
    /// the wire layer captured one. PVA PUT INIT carries
    /// `record._options.process`/`block`; the data-phase payload is
    /// just the delta, so sources that interpret per-operation
    /// options must consult this rather than the value. For RPC this is
    /// the create-time pvRequest, kept distinct from the EXEC argument
    /// (`request_desc`/`request_value` of [`ChannelSource::rpc_checked`])
    /// so a source — or a gateway forwarding
    /// `createChannelRPC(..., pvRequest)` — can inspect it.
    ///
    /// `None` for op kinds / paths where no pvRequest was captured (GET,
    /// where the request was consumed for masking) or when the wire
    /// decoder could not parse it. Sources that don't need per-op options
    /// can ignore the field.
    pub pv_request: Option<PvRequest>,
    /// pvxs `RemoteLogger` for this operation ([`RemoteLog`]). A source
    /// records "present but unusable option" diagnostics here; the wire
    /// layer drains them and emits IOID-tagged `CMD_MESSAGE` frames
    /// before the operation's reply. Contexts for edges with no IOID
    /// (channel open/close, watermark) carry a sink that is never
    /// drained — pvxs exposes no `RemoteLogger` there either.
    pub log: RemoteLog,
}

/// The WRITE denial an access-gated source reports for a token that is
/// not `ReadWrite` — one wording for every source, so a client sees the
/// same refusal whichever one served its channel. Named here because
/// sources that override [`ChannelSource::put_value_checked`] (to bracket
/// the write, to route it upstream) still owe the same denial as the
/// default arm above them.
pub fn put_denied(checked: &AccessChecked, ctx: &ChannelContext) -> OpError {
    OpError::denied(format!(
        "PUT denied by access security: '{}' from {}/{}/{}",
        checked.pv_name(),
        ctx.creds.host,
        ctx.creds.account,
        ctx.creds.method,
    ))
}

// ── PUT pvRequest options ─────────────────────────────────────────────────

/// Per-operation options decoded from a PUT INIT pvRequest, the write-side
/// sibling of [`MonitorOptions`].
///
/// pvxs reads both terms off the INIT pvRequest inside `onPut`
/// (`ioc/singlesource.cpp:347-352`), never off the data-phase value, and
/// hands them to the same `IOCSource` routing every IOC source shares.
/// This is that decode, owned once for the native `PvDatabaseSource` and
/// the QSRV bridge alike; [`ProcessMode`] belongs to the database, whose
/// `put_field_from_client` is what routes on it.
#[derive(Debug, Clone)]
pub struct PutOptions {
    pub process: ProcessMode,
    /// If true, block until record processing completes (uses put_notify).
    /// A blocking put without a value waits for the record and does not
    /// process it.
    pub block: bool,
}

impl Default for PutOptions {
    fn default() -> Self {
        Self {
            process: ProcessMode::Passive,
            block: false,
        }
    }
}

/// What a record channel's PUT does to the record, decided once for every
/// IOC source: a value the client did not send is never written, and the
/// record then processes as the options ask, as in pvxs 1.5.4
/// (`iocsource.cpp:589`). A blocking put without a value is `processRequest`,
/// which waits for the record and does not process it (`dbNotify.c:233-252`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordPutKind {
    Write,
    PostProcess,
    Nothing,
}

impl RecordPutKind {
    /// `value_sent` is whether the client marked the leaf that is written:
    /// `value`, or an NTEnum's `value.index`.
    pub fn decide(value_sent: bool, opts: &PutOptions) -> Self {
        // `forceProcessing == False` clears `doWait` (`singlesource.cpp:349-351`).
        let waits = opts.block && opts.process != ProcessMode::Inhibit;
        match (value_sent, waits) {
            (true, _) => Self::Write,
            (false, true) => Self::Nothing,
            (false, false) => Self::PostProcess,
        }
    }
}

/// Map a present `record._options.process` field to a [`ProcessMode`],
/// mirroring pvxs `setForceProcessingFlag` (ioc/iocsource.cpp:426-448)
/// including which values it reports to the client:
///
/// ```text
///   proc.as<bool>() succeeds  -> forceProc = True | False   (silent)
///   else "passive"            -> forceProc = Unset          (silent)
///   else                      -> forceProc left Unset, logRemote(Warn)
/// ```
///
/// `True`/`False`/`Unset` map to Force/Inhibit/Passive here. The `as<bool>`
/// coercion is the *same* one `record._options.atomic`/`block` use, so it
/// routes through the shared [`as_bool`](crate::pvdata::convert::as_bool) owner
/// rather than being re-derived: a bool, any signed/unsigned integer or real
/// scalar maps by nonzero truthiness (`copyOutScalar` `bool(src)`,
/// src/data.cpp:402-408), and a string is accepted only as the exact tokens
/// `"true"`/`"false"` — no trim, case sensitive (src/data.cpp:459-461).
///
/// The third arm is what this function exists for: `"passive"` is a
/// SUPPORTED spelling of the default and is silent, while a
/// whitespace-wrapped `" false "`, a typo, or a non-scalar field is an
/// UNSUPPORTED value — same passive outcome, but pvxs names it to the
/// client. Collapsing both into a silent passive (as this did) loses that
/// distinction, which is the only thing the client can act on: the PUT it
/// asked to force will silently not process.
fn process_mode_from_field(field: &PvField, log: &RemoteLog) -> ProcessMode {
    match convert::as_bool(field) {
        Ok(true) => return ProcessMode::Force,
        Ok(false) => return ProcessMode::Inhibit,
        // NoConvert — pvxs falls through to its `proc.as(s)` check.
        Err(_) => {
            if matches!(field, PvField::Scalar(ScalarValue::String(s)) if s.as_str_lossy() == "passive")
            {
                return ProcessMode::Passive;
            }
        }
    }
    // pvxs iocsource.cpp:446-447 — "oops, unsupported type or unexpected
    // value". `forceProc` keeps its incoming default (Unset ⇒ Passive) and
    // the client is told which option was ignored, and with what value.
    log.warn(format!(
        "Ignoring unsupported record._options.process: {}",
        render_option_value(field)
    ));
    ProcessMode::Passive
}

/// Render a pvRequest option value the way pvxs's `SB()<<value` does —
/// [`epics_pva_rs::pvdata::render_value`], the single owner of that
/// rendering, shared with the native PVA server's monitor-option
/// diagnostics.
///
/// This used to be a second, divergent copy: it invented the pvData type
/// spellings (`int32`, `float64`) where pvxs's `TypeCode::name()` prints the
/// C-ish `int32_t` / `double` (`src/type.cpp:126-166`), and it collapsed every
/// non-scalar to `<non-scalar>` (R10-36).
use crate::pvdata::render_value as render_option_value;

impl PutOptions {
    /// Extract process/block options from a PvStructure.
    ///
    /// Looks for `record._options.process` (bool / integer / "true" /
    /// "false" / "passive") and `record._options.block` (bool / integer /
    /// unsigned / real / "true" / "false", via pvxs `as<bool>` coercion).
    ///
    /// `log` is the operation's [`RemoteLog`]: a `process` value pvxs
    /// cannot interpret is reported to the client rather than silently
    /// defaulted (see `process_mode_from_field`).
    pub fn from_pv_request(request: &PvStructure, log: &RemoteLog) -> Self {
        let mut opts = Self::default();

        // Navigate: record -> _options -> process/block
        let options = request
            .get_field("record")
            .and_then(|f| match f {
                PvField::Structure(s) => s.get_field("_options"),
                _ => None,
            })
            .and_then(|f| match f {
                PvField::Structure(s) => Some(s),
                _ => None,
            });

        if let Some(opt_struct) = options {
            // process option. pvxs reads `record._options.process` via
            // `Value::as<bool>` first — accepting an actual bool, an
            // integer, or a bool-parsable string — then falls back to the
            // literal string "passive"; anything else keeps the passive
            // default AND is reported to the client
            // (ioc/iocsource.cpp:426-448). An ABSENT option is not a value
            // at all: pvxs returns before the log, so the field must be
            // matched on presence, not on being a scalar — a non-scalar
            // `process` is a present-but-unsupported value and draws the
            // same warning.
            if let Some(field) = opt_struct.get_field("process") {
                opts.process = process_mode_from_field(field, log);
            }

            // block option. pvxs reads `record._options.block` via
            // `Value::as<bool>` (ioc/singlesource.cpp:347-352), which
            // coerces bool / integer / unsigned / real / `"true"` /
            // `"false"` through `copyOutScalar`. The earlier path matched
            // only `Boolean`, silently dropping the integer and string
            // forms a PVA client can legally send — so a `block=1` or
            // `block="true"` lost the put-notify completion barrier.
            if let Some(field) = opt_struct.get_field("block")
                && let Ok(b) = convert::as_bool(field)
            {
                opts.block = b;
            }
            // No point blocking if processing is inhibited
            // (singlesource.cpp:350-352: `doWait` is cleared whenever the
            // PUT does not process). Applied uniformly after parsing, so
            // the invariant `process == Inhibit ⇒ !block` holds for every
            // accepted `block` encoding, not only the boolean one.
            if opts.process == ProcessMode::Inhibit {
                opts.block = false;
            }
        }

        opts
    }
}

/// Event-affecting options decoded from a downstream MONITOR INIT
/// pvRequest, surfaced to [`ChannelSource`] implementors that need to
/// reason about whether they can honor them.
///
/// a PVA-to-PVA gateway fans one upstream monitor out to N
/// downstream subscribers. The upstream monitor is opened with the
/// gateway's *default* pvRequest, so a downstream option that changes
/// *upstream event production* is not transparent through the fanout:
/// the events the gateway has on the shared stream are not the events
/// a direct upstream monitor would produce for that option. The only
/// such option is a server-side `record._options._filter` chain (a
/// stateful `dbnd` deadband / `arr` slice run per subscription) —
/// [`Self::server_filter`]. A source that cannot honor it must be able
/// to see it and reject the subscription rather than silently serving
/// fanout events that differ from a direct upstream monitor.
///
/// The pvxs pipeline flow-control options are deliberately NOT in this
/// "affects upstream" set, because each is pure downstream credit/ACK/
/// buffer flow control between the client and *its* server, terminated
/// locally by the gateway and transparent through the fanout:
/// `pipeline` (`servermon.cpp:523`, sets `op->pipeline`), `queueSize`
/// (`:533`, sets `op->limit`), and `ackAny` (`:546-582`, parsed only
/// inside `if(op->pipeline)`, sets the ACK-refill threshold `op->ackAt`
/// that feeds the window watermarks at `:332`). None of them change
/// which events the source produces, so none belongs here — flagging
/// them would make every pipelined PVA client unable to monitor
/// through the gateway. `ackAny` therefore has no field: it is
/// transparent like `pipeline`/`queueSize`, not an upstream-event
/// option the gateway must detect.
///
/// Field projection (the pvRequest field mask) is intentionally NOT
/// represented here: it is pure downstream-local masking the server
/// applies after fanout, and is transparent through a gateway.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MonitorOptions {
    /// `record._options.pipeline` — the client requested the
    /// flow-controlled credit/ACK monitor sub-protocol. This is flow
    /// control between the client and *its* server, not a change to
    /// which events are produced: a fanout gateway terminates the
    /// downstream pipeline on its own downstream connection and
    /// propagates backpressure upstream via the per-PV `Pauser`
    ///. It therefore does NOT make a monitor non-transparent.
    pub pipeline: bool,
    /// The NEGOTIATED per-operation monitor queue limit — pvxs
    /// `MonitorOp::limit` (`servermon.cpp:66`, initialised to `4u`),
    /// overridden by a valid `record._options.queueSize >= 2`
    /// (`:533-543`) whether or not pipeline flow control is on.
    ///
    /// ALWAYS resolved: this is the one representation of the depth, so
    /// no consumer re-derives it and none of them can disagree. It is
    /// what pvxs squashes against (`queue.size() < limit`, `:273`), what
    /// its `ackAt` arithmetic is a fraction of (`:564,578,581`), and what
    /// it reports as `stats().limitQueue` (`:313`). The port used to
    /// carry `Option<u32>` — `None` meaning "consult the server-wide
    /// default" — alongside a SECOND, separately-defaulted copy inside
    /// the pipeline options; the two defaults were different numbers
    /// (server 64 vs pipeline 4), so a plain monitor squashed at a depth
    /// the ACK arithmetic never saw (R11-31).
    ///
    /// Like `pipeline`, this is downstream buffer depth: a gateway honors
    /// it on its per-downstream outbox and it does not change upstream
    /// event production.
    pub queue_size: u32,
    /// True when the downstream pvRequest carried a server-side
    /// `record._options._filter` chain. A stateful filter (e.g.
    /// deadband) changes which events are *produced*; running it at a
    /// fanout gateway on a shared upstream stream is not equivalent to
    /// the upstream server running it per subscription.
    pub server_filter: bool,
    /// The RESOLVED `DBE_*` value-class mask the value subscription runs
    /// with — `record._options.DBE` reduced through
    /// [`dbe_mask_from_pv_request`], or pvxs's `DBE_VALUE | DBE_ALARM`
    /// fallback (`singlesource.cpp:142-144`). Never empty and never
    /// carrying `DBE_PROPERTY`: the property subscription is separate and
    /// unconditional (`:161-167`), so a source ORs that bit in itself.
    ///
    /// Resolved ONCE, by the wire layer at MONITOR INIT, exactly like
    /// [`Self::queue_size`] — a source reads this field instead of
    /// re-parsing the pvRequest, so the mask a source subscribes with and
    /// the mask the INIT hook validated cannot disagree.
    pub dbe: u16,
}

/// pvxs `MonitorOp::limit = 4u` (`servermon.cpp:66`) — the depth a
/// server-side monitor queue starts with, before the client's
/// `record._options.queueSize` gets a say. It is a PER-OPERATION
/// initializer, not a server-wide capacity: pvxs has no server knob for
/// it at all, and [`crate::server_native::PvaServerConfig::monitor_queue_depth`]
/// is exactly this initializer made configurable.
pub const DEFAULT_MONITOR_QUEUE_LIMIT: u32 = 4;

impl Default for MonitorOptions {
    /// A plain monitor with no negotiated options: no pipeline, no
    /// server-side filter, and the pvxs per-op default depth. The depth
    /// is never 0 — [`MonitorOptions::queue_size`] is a resolved limit by
    /// construction, so a `default()` used for a non-MONITOR operation
    /// still names a legal one.
    fn default() -> Self {
        Self {
            pipeline: false,
            queue_size: DEFAULT_MONITOR_QUEUE_LIMIT,
            server_filter: false,
            dbe: DEFAULT_DBE_MASK,
        }
    }
}

impl MonitorOptions {
    /// True when an option here changes *upstream event production*
    /// and therefore cannot be honored transparently by a fanout
    /// gateway that shares one upstream monitor across downstreams.
    ///
    /// Only a server-side `_filter` chain qualifies. `pipeline`,
    /// `queueSize`, and `ackAny` are downstream client↔gateway flow
    /// control the gateway terminates locally (see the struct docs), so
    /// they are transparent and must NOT trigger a fanout-gateway
    /// rejection — rejecting them would make every default-configured
    /// PVA client (which enables pipeline by default) unable to monitor
    /// through the gateway.
    pub fn affects_upstream_events(&self) -> bool {
        self.server_filter
    }

    /// Resolve [`Self::dbe`] from a MONITOR INIT pvRequest.
    ///
    /// The `NoConvert` an array-typed `DBE` raises is deliberately NOT
    /// reported here: whether an unconvertible `DBE` fails the operation
    /// is the SOURCE's call, because it depends on the name — pvxs reads
    /// `DBE` only in `SingleSource::onSubscribe`, while `GroupSource` and
    /// the `SharedPV` server API never look at it — and each source makes
    /// that call in [`ChannelSource::check_monitor_request`], which the
    /// wire layer runs at INIT before the reply. This resolves the mask
    /// the surviving request subscribes with, and takes pvxs's own
    /// `dbe = 0` fallback for the request that a source lets through.
    pub fn resolve_dbe(request: Option<&PvField>) -> u16 {
        let Some(PvField::Structure(req)) = request else {
            return DEFAULT_DBE_MASK;
        };
        dbe_mask_from_pv_request(req, &RemoteLog::default())
            .unwrap_or(None)
            .unwrap_or(DEFAULT_DBE_MASK)
    }
}

/// pvxs's `dbe = DBE_VALUE | DBE_ALARM` fallback for a MONITOR whose
/// pvRequest names no usable `record._options.DBE`
/// (`ioc/singlesource.cpp:142-144`).
pub const DEFAULT_DBE_MASK: u16 = {
    use epics_base_rs::server::recgbl::EventMask;
    EventMask::VALUE.bits() | EventMask::ALARM.bits()
};

/// Reduce a parsed numeric DBE mask to pvxs's value-subscription
/// class. pvxs masks `record._options.DBE` down to the value-class
/// bits `DBE_VALUE | DBE_ARCHIVE | DBE_ALARM` and falls back to
/// `DBE_VALUE | DBE_ALARM` when nothing in that class survives
/// (ioc/singlesource.cpp:142-144). PROPERTY and any out-of-class bits
/// must never reach the value subscription — the property
/// subscription is opened separately and unconditionally
/// (singlesource.cpp:162-167). EPICS `DBE_*` bit values coincide with
/// [`epics_base_rs::server::recgbl::EventMask`] bits (VALUE=1, ARCHIVE/LOG=2, ALARM=4), so the raw
/// client mask maps straight through.
fn dbe_value_class_mask(raw: u16) -> u16 {
    use epics_base_rs::server::recgbl::EventMask;
    let m = raw & (EventMask::VALUE | EventMask::LOG | EventMask::ALARM).bits();
    if m == 0 {
        (EventMask::VALUE | EventMask::ALARM).bits()
    } else {
        m
    }
}

/// parse `record._options.DBE` from a MONITOR INIT pvRequest into the
/// value-subscription mask. `Ok(None)` only when the option is
/// absent; a present option always resolves to a non-empty value-class
/// mask (pvxs's `VALUE|ALARM` fallback applies when nothing in the
/// value class is selected).
///
/// pvxs dispatches DBE on the field's KIND — `fld.type().kind()`
/// (singlesource.cpp:118), the class nibble of the type code (`code & 0xe0`,
/// data.h:140-147) — and then CONVERTS. Exactly two arms read a value:
///
/// * `Kind::String` → `fld.as<std::string>()`, then the sloppy substring scan
///   (`singlesource.cpp:119-133`);
/// * `Kind::Integer` / `Kind::Real` → `dbe = fld.as<uint8_t>()`
///   (`singlesource.cpp:134-137`).
///
/// Every other kind — `Kind::Bool` and `Kind::Compound` (struct / union / any)
/// included — hits `default: break` (`singlesource.cpp:138-139`) with `dbe`
/// still 0, so the value class selects nothing and the `DBE_VALUE |
/// DBE_ALARM` fallback applies (`singlesource.cpp:142-144`). `as<uint8_t>()`
/// *could* convert bool storage (data.cpp:428-435); pvxs simply never calls
/// it for a bool.
///
/// Both value-reading arms use the THROWING `as<T>()`, and KIND IS NOT STORAGE:
/// `Int32A` is `Kind::Integer` but stores as an array, and `Value::copyOut` has
/// no scalar arm for array storage (`data.cpp:466-499`). So an ARRAY-typed
/// `DBE` of integer, real, or string element kind reaches the conversion and
/// raises `NoConvert` — `Err` here, which the caller
/// (`ChannelSource::check_monitor_request`(epics_pva_rs::server_native::source::ChannelSource::check_monitor_request))
/// turns into an op-level error reply. pvxs instead lets the throw reset the
/// whole TCP circuit; that is CBUG-C2 and the port deliberately does not
/// reproduce it. A BOOLEAN array does not throw: `Kind::Bool` never reaches a
/// conversion. (R9-35 — the port used to serve VALUE|ALARM for every array.)
///
/// String form mirrors pvxs's "sloppy" substring parse
/// (singlesource.cpp:122-127): only `VALUE`, `ARCHIVE`, and `ALARM` are
/// recognized for the value mask. `LOG` is not a recognized spelling,
/// and `PROPERTY` is deliberately excluded — the property subscription
/// is separate and unconditional (singlesource.cpp:162-167).
///
/// `log` is the operation's [`RemoteLog`]: a string DBE that selects
/// NOTHING in the value class still falls back to `VALUE|ALARM`, but pvxs
/// tells the client so first (singlesource.cpp:128-131) rather than
/// letting the fallback pass for an honored request.
pub fn dbe_mask_from_pv_request(
    request: &PvStructure,
    log: &RemoteLog,
) -> Result<Option<u16>, NoConvert> {
    use epics_base_rs::server::recgbl::EventMask;

    let options = request
        .get_field("record")
        .and_then(|f| match f {
            PvField::Structure(s) => s.get_field("_options"),
            _ => None,
        })
        .and_then(|f| match f {
            PvField::Structure(s) => Some(s),
            _ => None,
        });
    let Some(options) = options else {
        return Ok(None);
    };
    let Some(dbe) = options.get_field("DBE") else {
        return Ok(None);
    };
    // pvxs `switch(fld.type().kind())`, through the shared kind owner
    // (`convert::kind` IS `Value::type().kind()`). Every arm converges on the
    // single value-class mask + `VALUE|ALARM` fallback below
    // (singlesource.cpp:142-144), so PROPERTY / out-of-class bits are stripped
    // in one place and cannot leak into the value subscription.
    let raw = match convert::kind(dbe) {
        // `fld.as<std::string>()` — throws on a string ARRAY.
        convert::Kind::String => convert::as_string(dbe)?,
        // `dbe = fld.as<uint8_t>()` — throws on an integer / real ARRAY. The
        // narrowing to `u8` is C's `(uint8_t)` truncation in `copyOutScalar`
        // (data.cpp:402-416); DBE bits live in the low nibble, so the high bits
        // pvxs discards are irrelevant.
        convert::Kind::Integer | convert::Kind::Real => {
            return Ok(Some(dbe_value_class_mask(u16::from(convert::as_u8(dbe)?))));
        }
        // pvxs's `default: break` — Bool and Compound select no DBE bit and
        // never reach a conversion, so they cannot throw. This is NOT `None`
        // (which the caller reads as "the option is absent"): the option is
        // present, it just selects nothing.
        convert::Kind::Bool | convert::Kind::Compound | convert::Kind::Null => {
            return Ok(Some(dbe_value_class_mask(0)));
        }
    };

    // A String-typed DBE is NEVER parsed numerically. pvxs switches on the
    // field's *kind* (singlesource.cpp:117-140): `Kind::String` runs the
    // substring scan below and nothing else, while only `Kind::Integer` /
    // `Kind::Real` reach `fld.as<uint8_t>()`. So `DBE="1"` selects no bit,
    // draws the empty-mask warning, and falls back to VALUE|ALARM — it does
    // NOT mean DBE_VALUE. (This is unlike `queueSize`/`block`/`atomic`, which
    // pvxs reads with `as<T>()` regardless of kind; `Value::as` does
    // `parseTo<int64_t>` on string storage, data.cpp:442-449, so their
    // numeric-string parse is correct.) The port used to parse the string
    // first, so `DBE="1"` selected VALUE-only where pvxs gives VALUE|ALARM,
    // and the warning never fired.

    // String DBE: pvxs does "sloppy" substring matching for only VALUE,
    // ARCHIVE, and ALARM (singlesource.cpp:122-127). `LOG` is NOT a
    // recognized spelling — the DBE_LOG/DBE_ARCHIVE bit (they are the
    // same EPICS bit) is selected only by the substring `ARCHIVE`. And
    // PROPERTY is deliberately excluded from the value mask
    // (`CASE(PROPERTY)` is commented out): the property subscription is
    // opened separately and unconditionally (singlesource.cpp:162-167),
    // so a `PROPERTY` token must never reach the value subscription.
    // Unknown text is ignored (pure substring search). The value-class
    // mask + VALUE|ALARM fallback (singlesource.cpp:142-144) then
    // applies, so a present `DBE` that selects an empty value mask
    // (PROPERTY-only, or unrecognized text like `LOG`) falls back to
    // VALUE|ALARM rather than leaving the value subscription empty.
    // Case-SENSITIVE substring search on the original string, exactly like
    // pvxs `mask.find("VALUE"/"ARCHIVE"/"ALARM")` (singlesource.cpp:122-125).
    // pvxs does NOT case-fold the option, so a lowercase token such as
    // `"alarm"` or `"value"` matches nothing, selects an empty value mask,
    // and falls through to the `VALUE|ALARM` fallback below — whereas an
    // uppercase substring (including a prefixed spelling like `"DBE_VALUE"`)
    // selects its bit. Folding to uppercase first (as Rust previously did)
    // made lowercase tokens select a narrower mask than pvxs, hiding value
    // changes from clients that used lowercase option strings.
    let mut raw_mask = 0u16;
    if raw.contains("VALUE") {
        raw_mask |= EventMask::VALUE.bits();
    }
    if raw.contains("ARCHIVE") {
        raw_mask |= EventMask::LOG.bits();
    }
    if raw.contains("ALARM") {
        raw_mask |= EventMask::ALARM.bits();
    }
    // pvxs `singlesource.cpp:128-131` — `if(!dbe && !mask.empty())`. The
    // client named an event class the substring parse recognized nothing in
    // (`"LOG"`, a lowercase `"value"`, `"PROPERTY"` alone), so the request
    // is honored by the `VALUE|ALARM` fallback below rather than by what was
    // asked for. pvxs reports that before falling back; an empty string
    // (`DBE=""`) is not a selection at all and draws no warning.
    if raw_mask == 0 && !raw.is_empty() {
        log.warn(format!("record._options.DBE=\"{raw}\" selects empty mask"));
    }
    Ok(Some(dbe_value_class_mask(raw_mask)))
}

/// which pipeline-window watermark transition a downstream
/// monitor op just made. A gateway fans ONE upstream monitor out to N
/// downstream subscribers of the same PV+credential and must
/// reference-count their pause votes — pausing the shared upstream only
/// when *every* live downstream op wants pause, resuming as soon as any
/// has room — so a single op's transition is not enough; the op
/// identity and its disposition are both required.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatermarkKind {
    /// The op's window drained to `<= low`: it wants the upstream paused.
    Pause,
    /// The op's window refilled above `high`: it no longer needs a pause.
    Resume,
    /// The op has ended (DESTROY / disconnect / completion):
    /// withdraw its vote entirely so a torn-down op cannot strand the
    /// shared upstream paused for its co-subscribers. Terminal — not
    /// ordered by `seq`.
    Withdraw,
}

/// a downstream monitor op's pipeline-window watermark
/// transition, carrying the op identity + ordering token a gateway needs
/// to compose pause votes across co-subscribers of one shared upstream
/// entry. See [`ChannelSource::notify_watermark`].
#[derive(Debug, Clone, Copy)]
pub struct WatermarkEvent {
    /// Process-unique downstream monitor op id (one per subscriber task).
    /// The aggregation key: distinct ops voting on one shared upstream.
    pub op_id: u64,
    /// Strictly-monotonic per-op number of this crossing. The server hands
    /// over the crossings of one op one after the other, in this order; a
    /// consumer that passes them on to a task of its own can discard by it
    /// one that a newer one has overtaken. `0` for
    /// [`WatermarkKind::Withdraw`], which is terminal and not seq-gated.
    pub seq: u64,
    pub kind: WatermarkKind,
}

/// Why a [`ChannelSource`] mutating op (`put_value*`, `rpc*`) failed, carried as a typed value so audit / forwarding
/// layers classify the outcome from a discriminant rather than
/// substring-matching the human message. pvxs buckets the audit log
/// into "Denied" (access-control refusal) vs "Failed" (everything
/// else); [`OpErrorKind`] is that bucket.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpError {
    /// Classification bucket — drives the audit Denied/Failed split.
    pub kind: OpErrorKind,
    /// Human-readable message; the text serialised into the PVA `Status`
    /// sent to the client when this error carries no `status` of its own.
    pub message: String,
    /// The `Status` a proxying source received from ITS upstream, to be sent
    /// downstream unchanged. `None` for an error this server originated.
    ///
    /// Set only through [`OpError::remote`]; read only through
    /// [`OpError::wire_status`], which is the single owner of "what Status
    /// does a failed op put on the wire".
    pub status: Option<Status>,
}

/// Outcome bucket for an [`OpError`]. Distinct from a free-text
/// message so that a layer never has to guess "was this a denial?"
/// from the words in the string.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpErrorKind {
    /// Access-control / policy refusal — ACF gate, gateway ACL, or
    /// read-only mode. Maps to pvxs's audit "Denied" bucket.
    Denied,
    /// Any other operation failure: PV not found, malformed value,
    /// upstream timeout, backend error. Maps to pvxs's "Failed".
    Failed,
}

impl From<epics_base_rs::error::DbStatus> for OpError {
    fn from(status: epics_base_rs::error::DbStatus) -> Self {
        Self::failed(status.text())
    }
}

impl OpError {
    /// An access-control / policy refusal (`Denied` bucket).
    pub fn denied(message: impl Into<String>) -> Self {
        Self {
            kind: OpErrorKind::Denied,
            message: message.into(),
            status: None,
        }
    }

    /// A non-policy operation failure (`Failed` bucket).
    pub fn failed(message: impl Into<String>) -> Self {
        Self {
            kind: OpErrorKind::Failed,
            message: message.into(),
            status: None,
        }
    }

    /// The refusal of a read a source does not make: the GET reply for a
    /// [`ChannelSource::read_flat_checked`] that returns `None`.
    pub fn not_found() -> Self {
        Self::failed("PV not found")
    }

    /// An upstream `Status`, to be forwarded downstream **verbatim** — the
    /// error a proxying source (the PVA gateway) returns when its upstream
    /// refused the operation.
    ///
    /// pva2pva does not re-author an upstream Status because it cannot: it
    /// hands the downstream requester straight to the upstream channel
    /// (`p2pApp/channel.cpp:117-127`), so the upstream's own reply reaches the
    /// downstream client. Here the two legs are separate ops, so the Status is
    /// carried across explicitly instead — kind, message, and stack intact.
    /// The audit bucket stays `Failed`: a refusal by SOMEONE ELSE'S access
    /// control is, to this server, an upstream failure, and its own ACL
    /// denials are what the `Denied` bucket counts.
    pub fn remote(status: Status) -> Self {
        Self {
            kind: OpErrorKind::Failed,
            message: status.message().unwrap_or_default().to_string(),
            status: Some(status),
        }
    }

    /// The `Status` this error puts on the wire — the upstream's own when this
    /// is a forwarded [`Self::remote`], else an `Error` status carrying the
    /// message. Single owner: every server reply path for a failed op goes
    /// through here, so no path can flatten a forwarded Status into text.
    pub fn wire_status(&self) -> Status {
        self.status
            .clone()
            .unwrap_or_else(|| Status::error(self.message.clone()))
    }
}

impl std::fmt::Display for OpError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for OpError {}

/// A bare string error is an operation **Failure**, not a policy
/// denial — denials must be built explicitly via [`OpError::denied`].
/// This lets existing `?` / `Err(string)` failure paths convert
/// unchanged while the audit layer still distinguishes refusals.
impl From<String> for OpError {
    fn from(message: String) -> Self {
        Self::failed(message)
    }
}

impl From<&str> for OpError {
    fn from(message: &str) -> Self {
        Self::failed(message)
    }
}

// NOTE: no `impl From<OpError> for String`. It existed so that
// `Status::error(op_err)` compiled — which is exactly the flattening R18-27
// is about: it discarded a forwarded upstream `Status` (kind, stack) and
// re-authored it as a local ERROR carrying the rendered text. The wire path
// is [`OpError::wire_status`] and nothing else; removing the conversion makes
// the lossy path fail to compile rather than fail on the wire.

/// Server-wide channel-invalidation fan-out. An operator-driven cache
/// removal (PVA gateway `<prefix>:drop` / `:flush`) publishes the set of
/// removed PV names through [`Self::publish`]; every per-connection task
/// owns a receiver from [`Self::subscribe`] and force-disconnects the
/// downstream channels it serves under those names with a server-initiated
/// `DESTROY_CHANNEL`. That is the downstream effect of pva2pva dropping a
/// `ChannelCacheEntry`: `channel->destroy()` → `channelStateChange(DESTROYED)`
/// fanout to every interested `GWChannel`
/// (`p2pApp/chancache.cpp:34-99`, `src/server.cpp:130-135`).
///
/// **Lossless by construction.** pva2pva's fanout iterates a live
/// listener vector under lock — there is no queue between removal and
/// `DESTROYED`, so no force-disconnect is ever dropped. This type matches
/// that property two ways, replacing the earlier bounded
/// `tokio::broadcast<String>` whose 1024-deep ring could silently drop
/// names on a large `:flush`:
///
/// 1. **Per-connection unbounded queues.** Each connection holds its own
///    [`mpsc::UnboundedReceiver`] — there is no shared ring buffer to
///    overflow, so a slow connection can never make another connection
///    (or itself) miss an invalidation.
/// 2. **One command, one batch.** A removal publishes the whole removed
///    set as a single [`Arc<[RecordName]>`], so a `:flush` of the full
///    50,000-entry cache is one message per connection, not one per name.
///
/// Memory is bounded by connection lifetime: a wedged connection that
/// never drains is itself torn down by the op timeout / TCP keepalive,
/// dropping its receiver; dead senders are pruned on the next
/// [`Self::publish`] / [`Self::subscribe`]. Cheap to clone (one `Arc`).
#[derive(Clone, Default)]
pub struct ChannelInvalidator {
    subscribers: Arc<std::sync::Mutex<Vec<mpsc::UnboundedSender<Arc<[RecordName]>>>>>,
}

impl ChannelInvalidator {
    /// A fresh invalidator with no subscribers. The server creates one per
    /// `PvaServer` and hands a clone to the source
    /// (which `publish`es) and to every per-connection task (which
    /// `subscribe`s).
    pub fn new() -> Self {
        Self::default()
    }

    /// Register a per-connection receiver. Closed subscribers (their
    /// receiver dropped) are pruned here so a high connection-churn
    /// workload cannot grow the registry between publishes.
    pub fn subscribe(&self) -> mpsc::UnboundedReceiver<Arc<[RecordName]>> {
        let (tx, rx) = mpsc::unbounded_channel();
        let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        subs.retain(|s| !s.is_closed());
        subs.push(tx);
        rx
    }

    /// Publish one removal batch to every live connection. Unbounded
    /// queues never drop, so no force-disconnect is lost; senders whose
    /// receiver has gone are pruned in passing. An empty batch is a no-op.
    pub fn publish(&self, names: Arc<[RecordName]>) {
        if names.is_empty() {
            return;
        }
        let mut subs = self.subscribers.lock().unwrap_or_else(|e| e.into_inner());
        subs.retain(|s| s.send(names.clone()).is_ok());
    }
}

/// One open channel of a connection, as pvxs `ServerChannelControl`: equal
/// only to itself and its clones, so a source can keep the channels it
/// serves, as p4p's `GWUpstream::dschans` does, and force-disconnect exactly
/// one with [`Self::close`] (`pvxs_gw.cpp:111-123`). The server hands the
/// same one to [`ChannelSource::notify_channel_open`] and
/// [`ChannelSource::notify_channel_close`].
#[derive(Clone)]
pub struct ChannelControl(Arc<ChannelControlInner>);

struct ChannelControlInner {
    sid: u32,
    /// Its CREATE_CHANNEL is answered once this is over.
    opening: AtomicBool,
    monitors: Mutex<ChannelMonitors>,
}

/// What [`ChannelControl::close`] ends at the source's call, ahead of the
/// connection destroying the channel, and where that call goes. The control is
/// what it sends there, so it gives up its sender with the first: a close its
/// connection never takes is freed with the last sender.
enum ChannelMonitors {
    /// The channel's monitors.
    Open(
        Vec<Weak<dyn SealQueue>>,
        mpsc::UnboundedSender<ChannelControl>,
    ),
    /// Ended by [`ChannelControl::close_when_answered`].
    Answering(mpsc::WeakUnboundedSender<ChannelControl>),
    Closed,
}

impl ChannelControl {
    /// Channel `sid` of a connection that takes its [`Self::close`]
    /// requests from `close`, and its source's word that an open it put off
    /// is over.
    pub fn new(sid: u32, close: mpsc::UnboundedSender<ChannelControl>) -> Self {
        Self(Arc::new(ChannelControlInner {
            sid,
            opening: AtomicBool::new(false),
            monitors: Mutex::new(ChannelMonitors::Open(Vec::new(), close)),
        }))
    }

    /// The source, in its [`ChannelSource::notify_channel_open`], puts the
    /// answer to the channel's CREATE_CHANNEL off until [`Self::opened`].
    pub(crate) fn hold_open(&self) {
        self.0.opening.store(true, Ordering::Relaxed);
    }

    /// Ends what [`Self::hold_open`] began. The connection answers a channel
    /// closed before this for the close.
    pub(crate) fn opened(&self) {
        if !self.0.opening.swap(false, Ordering::Relaxed) {
            return;
        }
        let monitors = self.0.monitors.lock().unwrap_or_else(|e| e.into_inner());
        if let ChannelMonitors::Open(_, changed) = &*monitors {
            let _ = changed.send(self.clone());
        }
    }

    pub(crate) fn is_opening(&self) -> bool {
        self.0.opening.load(Ordering::Relaxed)
    }

    /// The source opened a monitor on the channel, which `queue` ends.
    /// On a channel closed before that there is nothing to end: the server
    /// drops the monitor with its INIT.
    pub(crate) fn adopt_monitor(&self, queue: Arc<dyn SealQueue>) {
        let mut monitors = self.0.monitors.lock().unwrap_or_else(|e| e.into_inner());
        if let ChannelMonitors::Open(queues, _) = &mut *monitors {
            if queues.len() == queues.capacity() {
                queues.retain(|q| q.strong_count() > 0);
            }
            queues.push(Arc::downgrade(&queue));
        }
    }

    /// The channel's server id on its connection.
    pub fn sid(&self) -> u32 {
        self.0.sid
    }

    /// Force-disconnects the channel with a server-initiated
    /// `DESTROY_CHANNEL`, as pvxs `ServerChannelControl::close`
    /// (`serverchan.cpp:130-157`); a no-op once the channel or its
    /// connection has closed.
    ///
    /// The channel's monitors take nothing more from here on: a source that
    /// drops them next has not ended their streams, so the client sees a
    /// disconnect and searches for the name again. Close a name's channels
    /// before serving it with another type: an operation the source opens
    /// after its channel closed is dropped unanswered, and the client gets the
    /// new type on the channel it connects next.
    pub fn close(&self) {
        self.end(false);
    }

    /// [`Self::close`], put off until each PUT and RPC running on the channel
    /// has its answer queued to the client: a pvxs client would send an
    /// unanswered one again on its next channel, and this crate's would not
    /// know whether it ran. The channel's monitors end now and it takes no new
    /// operation; its DESTROY_CHANNEL waits for as long as the source takes to
    /// answer, unless [`Self::close`] is called meanwhile.
    pub fn close_when_answered(&self) {
        self.end(true);
    }

    fn end(&self, when_answered: bool) {
        let mut monitors = self.0.monitors.lock().unwrap_or_else(|e| e.into_inner());
        let close = match &*monitors {
            ChannelMonitors::Open(queues, close) => {
                for queue in queues.iter().filter_map(Weak::upgrade) {
                    queue.seal();
                }
                Some(close.clone())
            }
            ChannelMonitors::Answering(close) if !when_answered => close.upgrade(),
            _ => return,
        };
        *monitors = match &close {
            Some(close) if when_answered => ChannelMonitors::Answering(close.downgrade()),
            _ => ChannelMonitors::Closed,
        };
        if let Some(close) = close {
            let _ = close.send(self.clone());
        }
    }

    /// Whether the source ended the channel, by [`Self::close`] or
    /// [`Self::close_when_answered`]: its DESTROY_CHANNEL is due or sent.
    pub(crate) fn is_closed(&self) -> bool {
        let monitors = self.0.monitors.lock().unwrap_or_else(|e| e.into_inner());
        !matches!(*monitors, ChannelMonitors::Open(..))
    }

    /// Whether the channel's DESTROY_CHANNEL waits for its answers.
    pub(crate) fn is_answering(&self) -> bool {
        let monitors = self.0.monitors.lock().unwrap_or_else(|e| e.into_inner());
        matches!(*monitors, ChannelMonitors::Answering(_))
    }

    /// Whether an operation's error reaches the client, which takes it as the
    /// last word, where it asks again after a destroyed channel. `ran`: the
    /// error is of a PUT or RPC that ran, and that a pvxs client would run
    /// again.
    pub(crate) fn tells_error(&self, ran: bool) -> bool {
        match *self.0.monitors.lock().unwrap_or_else(|e| e.into_inner()) {
            ChannelMonitors::Open(..) => true,
            ChannelMonitors::Answering(_) => ran,
            ChannelMonitors::Closed => false,
        }
    }
}

impl PartialEq for ChannelControl {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Eq for ChannelControl {}

impl std::hash::Hash for ChannelControl {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        std::ptr::hash(Arc::as_ptr(&self.0), state);
    }
}

impl std::fmt::Debug for ChannelControl {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ChannelControl")
            .field("sid", &self.0.sid)
            .finish()
    }
}

/// `serverget.cpp:486` — the text pvxs sends when an RPC EXEC lands on a
/// channel whose source installed no `onRPC` handler.
pub const RPC_NOT_IMPLEMENTED: &str = "RPC Not Implemented";

/// A `record._options` field whose storage no conversion arm accepts (an
/// ARRAY-typed `DBE`, say) fails the operation that named it — and only that
/// operation.
///
/// pvxs sources read their `record._options` inside `onSubscribe`, through the
/// THROWING `Value::as<T>()`. `SingleSource` dispatches on the field's KIND and
/// then converts (`ioc/singlesource.cpp:117-140`): `Kind::String` runs
/// `fld.as<std::string>()`, `Kind::Integer`/`Kind::Real` run
/// `fld.as<uint8_t>()`. Kind is the type-code class, so an ARRAY of those kinds
/// (`Int32A` is `Kind::Integer`) reaches the conversion — and `Value::copyOut`
/// has no scalar arm for array storage, so it raises `NoConvert`
/// (`data.cpp:466-499`).
///
/// See [`ChannelSource::check_monitor_request`] for what the port does with
/// that (an op-level error `Status`, circuit intact) and why it does NOT do
/// what QSRV does (CBUG-C2: `bev.reset()`, every channel on the circuit gone).
impl From<crate::pvdata::NoConvert> for OpError {
    fn from(e: crate::pvdata::NoConvert) -> Self {
        OpError::failed(e.message().to_string())
    }
}

/// The target of every PUT on one op, opened by [`ChannelSource::open_put`]
/// at the op's INIT: pvxs's `onPut` and `onGet` handlers, held by the op
/// instead of resolved per PUT. The server owns it with the op and drops it
/// when the client destroys the op or its channel, or the connection ends.
pub trait PutSink: Send {
    /// The op's type, pvxs's `ConnectOp::connect(prototype)`: the INIT reply
    /// carries it, the op's pvRequest mask is taken against it, and every
    /// PUT delta and readback on the op is numbered against it. Read once,
    /// when the sink opens.
    fn desc(&self) -> Arc<FieldDesc>;

    /// One PUT on the op, under [`ChannelSource::put_delta_checked`]'s
    /// contract: only the `changed`-marked leaves of `delta` carry client
    /// data, and a `checked` that does not allow writing is refused here.
    fn put<'a>(
        &'a mut self,
        checked: AccessChecked,
        changed: crate::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>;

    /// The op's readback (a PUT frame with subcmd `0x40`), a value of
    /// [`Self::desc`]'s type, under [`ChannelSource::read_checked`]'s
    /// contract: a `checked` that does not allow reading is refused here.
    fn get<'a>(
        &'a mut self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>;
}

/// A PUT as [`ChannelSource::start_put_delta_checked`] leaves it.
pub enum PutStarted {
    /// Over: its answer.
    Ended(Result<(), OpError>),
    /// Begun, and answered once it settled.
    Owed(OwedPut),
}

impl PutStarted {
    /// A put to a record of `db`, `refused` wording its error.
    pub fn of_record(
        put: ClientPutStarted<'_>,
        db: &PvDatabase,
        refused: fn(CaError) -> OpError,
    ) -> Self {
        let mut put = put.into_owned();
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        let stage = match put.poll_settled(&mut cx) {
            std::task::Poll::Ready(result) => {
                let result = result.map_err(refused);
                if !db.has_event_drains() {
                    return Self::Ended(result);
                }
                OwedStage::Settled(result)
            }
            std::task::Poll::Pending => OwedStage::Settling(put, refused),
        };
        let db = db.clone();
        Self::Owed(OwedPut { stage, db })
    }

    /// The put's answer, once it settled and the updates it posted are on
    /// their way ([`PvDatabase::events_delivered`]).
    pub async fn settled(self) -> Result<(), OpError> {
        match self {
            Self::Ended(result) => result,
            Self::Owed(mut put) => {
                let result = std::future::poll_fn(|cx| put.poll_settled(cx)).await;
                put.db.events_delivered().await;
                result
            }
        }
    }
}

/// A begun put of a record. Dropped, it is cancelled.
pub struct OwedPut {
    stage: OwedStage,
    db: PvDatabase,
}

enum OwedStage {
    Settling(ClientPutStarted<'static>, fn(CaError) -> OpError),
    Settled(Result<(), OpError>),
    Taken,
}

impl OwedPut {
    /// The put's answer; not again once it is ready. The updates it posted
    /// may still be queued on [`Self::database`]'s drains.
    pub(crate) fn poll_settled(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Result<(), OpError>> {
        if let OwedStage::Settling(put, refused) = &mut self.stage {
            return put.poll_settled(cx).map_err(*refused);
        }
        match std::mem::replace(&mut self.stage, OwedStage::Taken) {
            OwedStage::Settled(result) => std::task::Poll::Ready(result),
            _ => unreachable!("a put's answer is taken once"),
        }
    }

    pub(crate) fn database(&self) -> &PvDatabase {
        &self.db
    }
}

/// A backend that can answer pvAccess GET / PUT / MONITOR requests for a
/// set of named PVs.
///
/// Its methods run on threads that serve other clients too, and code in them
/// that blocks holds those: put it in
/// [`run_blocking`](epics_base_rs::runtime::task::run_blocking), or await a
/// [`spawn_blocking`](epics_base_rs::runtime::task::spawn_blocking).
pub trait ChannelSource: Send + Sync + 'static {
    /// Per-source access policy. Returns the [`AccessGate`] used by
    /// the wire layer to mint [`AccessChecked`] tokens for the typed
    /// op methods (`*_checked` family). Default impl returns a
    /// process-wide singleton `Open` gate — sources that need ACF
    /// enforcement override to install a `Required` gate wrapping
    /// their `AcfCell`.
    ///
    /// Type-state ACF gate: the typed op methods take
    /// `AccessChecked` instead of `name: &[u8] + ctx`. Because
    /// `AccessChecked` is unforgeable outside this gate's `check`,
    /// every wire op MUST flow through it — closing the missed-path
    /// pattern that surfaced across rounds 32-39.
    fn access(&self) -> &AccessGate {
        static OPEN_GATE: std::sync::OnceLock<AccessGate> = std::sync::OnceLock::new();
        OPEN_GATE.get_or_init(AccessGate::open)
    }

    /// Monotonic counter of source-registry topology changes, mirroring
    /// pvxs `Server::pvt->beaconChange` (src/server.cpp:90-115). pvxs bumps
    /// this on every `addSource`/`removeSource`/`addPV`/`removePV` and
    /// writes it into every BEACON frame (src/server.cpp:751-767), so a
    /// client can detect a server-side registry change even when the
    /// enumerated PV-name set is unchanged (a source replaced by another
    /// serving the same names, or a priority change).
    ///
    /// Default `0` for leaf sources whose registry never changes; the
    /// registry owner ([`crate::server_native::CompositeSource`])
    /// overrides this to return its live counter. The beacon carries it as
    /// its `change_count`; a source that changes its PV list without
    /// bumping it does not move the beacon, as in pvxs.
    fn beacon_change(&self) -> u64 {
        0
    }

    /// The entries this source puts in pvxs's one `Server` source map, which
    /// `pvxsr` lists (`src/server.cpp:293-305`). `None` for a leaf, which is
    /// the single entry it was added under; a
    /// [`crate::server_native::CompositeSource`] nested as one entry stands
    /// for its own entries, which pvxs would have added to the server.
    fn registry_entries(&self) -> Option<Vec<RegistryEntry>> {
        None
    }

    /// pvxs `Source::show` (`src/server.cpp:837-847`), which `pvxsr` prints
    /// after the source's `prio=` from detail 1: `Source` and the `onList`
    /// names, which [`Self::list_pvs`] is, unless the source says otherwise.
    fn show(&self) -> SourceShow {
        SourceShow {
            kind: "Source",
            names: self.list_pvs(),
            nested: true,
        }
    }

    /// Enumerate every PV name this source can serve.
    ///
    /// A plain call, as pvxs `Source::onList` is: `pvxsr` asks it from the
    /// iocsh thread, which must not wait on the runtime to answer.
    fn list_pvs(&self) -> Vec<RecordName>;

    /// True iff `name` resolves to a known PV.
    fn has_pv(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send;

    /// True iff `name` should be answered to a UDP SEARCH broadcast.
    ///
    /// Independent of [`Self::has_pv`] in BOTH directions — pvxs models
    /// `onSearch` and `onCreate` as separate callbacks, and this is the
    /// `onSearch` half. It is asked on its own; the caller never ANDs
    /// `has_pv` into it.
    ///
    /// - *Narrower* than `has_pv`: a name may be reachable via a direct
    ///   TCP connect (`has_pv` true) yet deliberately NOT be advertised on
    ///   UDP discovery (`searchable` false). pvxs's built-in `ServerSource`
    ///   does exactly this — `onSearch` is empty so the `server` PV resolves
    ///   only by direct connect, never by broadcast SEARCH
    ///   (`serversource.cpp`); the built-in
    ///   [`crate::server_native::ServerInfoSource`] overrides this to `false`.
    /// - *Wider* than `has_pv`: a source may advertise a name it will then
    ///   REFUSE at CREATE_CHANNEL. pvxs's `SingleSource` claims every name
    ///   `dbChannelTest` resolves (`singlesource.cpp:467-472`) and only
    ///   discovers at `onCreate` that the field has no NT, answering
    ///   `Refused to create Channel`. Withholding the search reply instead
    ///   would turn that prompt refusal into a client-side timeout — a
    ///   different observable, not the same one. See
    ///   [`PvDatabaseSource`](crate::server::PvDatabaseSource).
    ///
    /// The default impl delegates to `has_pv`, so a source that does not
    /// distinguish the two questions is unaffected.
    fn searchable(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send {
        self.has_pv(name)
    }

    /// True iff `name` should be answered to a SEARCH from `requester`.
    ///
    /// pvxs exposes the requester endpoint to a source's `onSearch` as
    /// `Search::source()` — filled from `msg.replyDest` for UDP
    /// (src/server.cpp:674-704) and from the established TCP peer for
    /// circuit search (serverchan.cpp:197-222) — so a source can scope
    /// advertisement by requester (claim a PV only for a local subnet,
    /// hide private aliases from some peers, pick a redirect policy that
    /// depends on the client endpoint).
    ///
    /// Default ignores the endpoint and defers to [`Self::searchable`],
    /// so simple sources keep answering every requester the same way.
    /// A source that wants endpoint-scoped advertisement overrides this.
    ///
    /// The server's SEARCH never awaits this future: it asks
    /// [`Self::claims`], whose default polls it once per SEARCH and drops
    /// it, so an answer not ready on that poll is "not found".
    fn searchable_from(
        &self,
        name: &[u8],
        requester: SocketAddr,
    ) -> impl std::future::Future<Output = bool> + Send {
        let _ = requester;
        self.searchable(name)
    }

    /// Whether `name` is claimed for `search`, answered on the spot: the
    /// server asks once per requester and name while it handles the SEARCH,
    /// as pvxs asks `onSearch` (`server.cpp:654-748`), and does not wait.
    ///
    /// The default polls [`Self::searchable_from`] once and drops it, so
    /// only an answer ready on that poll claims the name. A source whose
    /// answer needs async work (an upstream lookup, a round trip to another
    /// task) must override this: answer from what it already knows, start
    /// the work itself through a
    /// [`SearchWork`](crate::server_native::SearchWork) on `search`'s
    /// reactor, and have the server ask again once its result is known
    /// ([`SearchContext::ask_again`](crate::server_native::SearchContext::ask_again)).
    /// Otherwise the name is never found by SEARCH. A source that wraps
    /// another forwards this to it.
    fn claims(&self, name: &[u8], search: &crate::server_native::SearchContext<'_>) -> bool {
        let mut answer = std::pin::pin!(self.searchable_from(name, search.requester()));
        crate::server_native::search_work::poll_now(&mut answer) == std::task::Poll::Ready(true)
    }

    /// Fetch the type descriptor for a PV (used by GET-INIT and GET_FIELD).
    fn get_introspection(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send;

    /// Credential-aware [`Self::has_pv`], called at CREATE_CHANNEL time
    /// with the downstream connection's [`ChannelContext`].
    ///
    /// a gateway must resolve a credentialed downstream
    /// channel's existence against that peer's own upstream identity, not
    /// the shared gateway identity — otherwise the upstream cache/monitor
    /// is opened under the wrong audit identity as a side effect of
    /// channel setup. pvxs constructs `ServerChannelControl` with
    /// `conn->cred` (`serverchan.cpp:62`) for exactly this reason. The
    /// default delegates to the credential-free [`Self::has_pv`], so
    /// non-gateway sources (which ignore credentials) are unaffected.
    fn has_pv_checked(
        &self,
        name: &[u8],
        _ctx: ChannelContext,
    ) -> impl std::future::Future<Output = bool> + Send {
        self.has_pv(name)
    }

    /// Credential-aware [`Self::get_introspection`], called with the
    /// downstream connection's [`ChannelContext`] when the first operation or
    /// GET_FIELD on a channel needs its type.
    ///
    /// descriptor discovery for a credentialed downstream
    /// peer must open/refresh upstream state under that peer's identity,
    /// not the shared gateway identity (pvxs builds the GET_FIELD
    /// `ConnectOp` with `conn->cred`, `serverintrospect.cpp:66`). The
    /// default delegates to the credential-free
    /// [`Self::get_introspection`].
    fn get_introspection_checked(
        &self,
        name: &[u8],
        _ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send {
        self.get_introspection(name)
    }

    /// [`Self::get_introspection_checked`], but allowed to WAIT for a
    /// descriptor this source has not published yet.
    ///
    /// pvxs answers an operation on a `SharedPV` that has not been
    /// `open()`ed by PARKING it, not by refusing it: `onOp` inserts the
    /// `ConnectOp` into `pending` (`sharedpv.cpp:239-249`), `onSubscribe`
    /// puts the `MonitorSetupOp` into `mpending` (`:259-275`), and
    /// `SharedPV::open` runs `connectOp`/`connectSub` over both sets
    /// (`:348-384`). GET_FIELD parks through the same channel callback
    /// (`serverintrospect.cpp:174-176`), and the search answers
    /// regardless of open state (`sharedpv.cpp:478-488`) — which is why a
    /// pvxs client gets its channel and then simply waits.
    ///
    /// `None` here is "never", not "not yet": the operation is refused, which
    /// ends it for good at the client. A source that bounds
    /// [`Self::get_introspection_checked`] in time, or that can publish later
    /// (a [`SharedPV`](crate::server_native::SharedPV)), overrides this and
    /// waits. The default resolves immediately, for a source whose
    /// descriptor is decided at channel creation, as the IOC database's is.
    /// The wait is cancelled by dropping the future, which is all pvxs's
    /// `conn->onClose` erase amounts to.
    fn await_introspection(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<FieldDesc>> + Send {
        self.get_introspection_checked(name, ctx)
    }

    /// Resolve the source that OWNS `name` for this peer, to be bound
    /// into the channel at CREATE_CHANNEL so every later operation
    /// dispatches to the same source that accepted the channel — never
    /// re-resolving the registry per operation.
    ///
    /// pvxs iterates server sources at CREATE_CHANNEL and stops at the
    /// first that accepts, then installs THAT source's `onOp`/`onRPC`/
    /// `onSubscribe` callbacks into the `ServerChan`
    /// (`serverchan.cpp:295-322`, `serverchan.cpp:70-112`); a later
    /// `Server::removeSource` does not rewrite callbacks already
    /// installed on existing channels (`src/server.cpp:100-112`).
    ///
    /// This is the only lookup CREATE_CHANNEL makes: `None` means that nothing
    /// here serves `name`, and refuses the channel. The default is for a source
    /// that serves its own names, and asks [`Self::has_pv_checked`].
    /// [`CompositeSource`](crate::server_native::CompositeSource)
    /// overrides this to return the matched inner source (descending
    /// through nested composites to the leaf), so a live channel never
    /// silently changes owner when the registry is mutated.
    fn resolve_owner(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<ChannelOwner>> + Send {
        let served = self.has_pv_checked(name, ctx);
        async move { served.await.then_some(ChannelOwner::Itself) }
    }

    /// Source-supplied contextual info to attach to a channel at
    /// CREATE_CHANNEL, surfaced verbatim in the server report's
    /// per-channel `info` field.
    ///
    /// pvxs lets a Source stash an opaque `ReportInfo`
    /// (`netcommon.h:70`) on the channel control it is handed during
    /// `onCreate`, via `ServerChannelControl::updateInfo`
    /// (`source.h:192`); `Server::report()` then copies that pointer
    /// into `Report::Channel::info` (`netcommon.h:75`). The Rust server
    /// simplifies the opaque base class to an `Option<String>` and
    /// queries it ONCE at channel admission from the bound owner — the
    /// source resolved by [`Self::resolve_owner`] — rather than handing
    /// the source a mutable control handle. Default returns `None` (a
    /// source that attaches no per-channel info, like pvxs leaving
    /// `chan->reportInfo` null).
    fn channel_report_info(
        &self,
        _name: &[u8],
        _ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<String>> + Send {
        async { None }
    }

    /// Fetch the current value of a PV.
    fn get_value(&self, name: &[u8]) -> impl std::future::Future<Output = Option<PvField>> + Send;

    /// **The read handoff the server FRAMES.** Every value the server
    /// serializes with a changed-bitset — the GET reply, the PUT
    /// readback, the connect-time monitor seed — comes back through here as
    /// a [`SourceRead`]: the value plus, optionally, the leaves the source
    /// ACTUALLY assigned into it.
    ///
    /// pvxs frames a read as `to_wire_valid(R, value, &pvMask)`
    /// (`serverget.cpp:104`), and that value is a `cloneEmpty()` the source
    /// filled in: `IOCSource::initialize` + `IOCSource::get`
    /// (`singlesource.cpp:283`, `groupsource.cpp:484`) assign a SUBSET of
    /// the structure, so only those leaves carry `valid` and only they reach
    /// the wire. `getProperties` (`iocsource.cpp:253-310`) never assigns
    /// `control.minStep`, `valueAlarm.active`, the four `valueAlarm.*Severity`
    /// leaves or `valueAlarm.hysteresis` — pinned by pvxs's own
    /// `testqsingle.cpp:129-149` delta, where those seven are absent while
    /// `display.form.index` / `.choices` (from `initialize`) are present.
    ///
    /// The port's `PvField` has no "unassigned" state — every NT leaf is
    /// populated — so a source that assigns a subset says so with `marked`.
    /// `marked: None` means "everything the request selected", which is what
    /// a source posting a wholly-assigned value means (a `SharedPV`'s
    /// `open()`-ed Value, a gateway's upstream snapshot).
    ///
    /// The default routes through [`Self::get_value_checked`], so every
    /// ACL / credential-routing override a source already has still applies;
    /// a source overrides THIS method only to declare its marks.
    fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<SourceRead>> + Send {
        async move {
            self.get_value_checked(checked, ctx)
                .await
                .map(SourceRead::from)
        }
    }

    /// [`Self::read_checked`] for the GET reply, which frames a
    /// [`FlatRead::Flat`] without building a tree. Only the GET reply takes
    /// this; the PUT readback and the monitor seed take `read_checked`.
    ///
    /// The default is `read_checked`'s tree, so every gate a source puts on
    /// that read still applies. A source overrides this only to serve flat
    /// storage, and must then gate it as `read_checked` does.
    fn read_flat_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<FlatRead>> + Send {
        async move { self.read_checked(checked, ctx).await.map(FlatRead::Tree) }
    }

    /// [`Self::read_flat_checked`] with why a read failed, for the GET reply
    /// to send as the error's [`OpError::wire_status`], as pvxs answers a GET
    /// with the error its source gave.
    ///
    /// The default refuses a read `read_flat_checked` does not make with
    /// [`OpError::not_found`]. A source overrides this only to say why a
    /// read failed, and must then gate it as `read_flat_checked` does.
    fn try_read_flat_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Result<FlatRead, OpError>> + Send {
        async move {
            self.read_flat_checked(checked, ctx)
                .await
                .ok_or_else(OpError::not_found)
        }
    }

    /// Re-check READ access for
    /// `(pv_name, ctx)` through the SOURCE-SPECIFIC ACL gate that
    /// served the original subscription. Returns `Some(token)` on
    /// allow, `None` on deny. A subscription that brings its own
    /// [`SubscriptionSeed::judge`] is asked there instead.
    ///
    /// Invariant (closed by this method): every monitor event
    /// after an ACL version mismatch MUST re-check READ through
    /// the same gate that originally produced its `AccessChecked`.
    /// For terminal sources (`PvDatabaseSource`,
    /// `GatewayChannelSource`) `self.access()` IS that gate, so the
    /// default impl below is correct. For `CompositeSource` the
    /// top-level `access()` is an `open_with_aggregator` —
    /// permissive on every call — and the override MUST resolve
    /// the matched inner source and route the check through THAT
    /// source's gate. Without the override, a monitor whose
    /// subscribe-time inner-gate said allow would re-check against
    /// the composite's Open gate on reload and keep streaming
    /// after the inner flipped to deny.
    fn revalidate_read(
        &self,
        pv_name: &[u8],
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<AccessChecked>> + Send {
        let gate = self.access();
        // one refcount carries host/account/method/authority and the
        // peer's role claims (so `role/<name>` UAG members can match).
        let creds = ctx.creds.clone();
        let name = RecordName::from(pv_name);
        async move {
            let checked = gate
                .check_with_roles(
                    name,
                    &creds.host,
                    &creds.account,
                    &creds.roles,
                    &creds.method,
                    &creds.authority,
                )
                .await;
            if checked.allows_read() {
                Some(checked)
            } else {
                None
            }
        }
    }

    /// Type-state-enforced GET. The wire layer mints `checked` via
    /// `self.access().check(...)` once per op; the source then
    /// inspects `checked.allows_read()` and dispatches. The legacy
    /// `get_value_ctx` path was deleted — every credential-
    /// aware GET now flows through this method and the AccessGate.
    /// The ctx is still passed so gateway-style sources can route
    /// to per-credential upstream connection pools.
    fn get_value_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<PvField>> + Send {
        let _ = ctx;
        async move {
            if !checked.allows_read() {
                return None;
            }
            self.get_value(checked.pv_name()).await
        }
    }

    /// Apply a PUT. `value` lacks the fields the client did not send when
    /// this PV's value cannot be read ([`Self::put_delta_checked`]).
    fn put_value(
        &self,
        name: &[u8],
        value: PvField,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send;

    /// Type-state-enforced PUT. Refuses non-`ReadWrite` tokens; on
    /// `ReadWrite` it delegates to the legacy ctx-less `put_value`.
    /// Sources that need credential-aware PUT routing (e.g. gateway
    /// per-credential upstream client pool) override this directly
    /// and consume `ctx` themselves.
    fn put_value_checked(
        &self,
        checked: AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        async move {
            if !checked.allows_write() {
                return Err(put_denied(&checked, &ctx));
            }
            self.put_value(checked.pv_name(), value).await
        }
    }

    /// Type-state-enforced **BitSet-delta PUT**.
    ///
    /// PVA PUT data frames carry only the changed fields plus
    /// a changed-BitSet. Applying the delta is a read-merge-write:
    /// read the PV's current complete value, overlay the marked
    /// fields, store the result. The default impl below does that as
    /// `get_value` + `fill_unmarked_from_prior` + `put_value_checked`,
    /// which is correct for a single client but has a TOCTOU
    /// lost-update window under concurrent partial PUTs to the same
    /// PV (two writers read the same prior; the second write drops
    /// the first's disjoint fields).
    ///
    /// A PV whose value cannot be read has nothing to merge with: the value
    /// handed on then holds the marked fields alone, so a field that is
    /// missing from it was not sent.
    ///
    /// The default impl forwards to [`Self::put_value_checked`] (not
    /// the ctx-less `put_value`) so credential-aware sources — the
    /// pva-gateway routes PUTs through a per-`(account, method)`
    /// upstream client — keep their identity propagation. The
    /// `put_value_checked` call performs the `allows_write()` gate.
    ///
    /// Sources whose backing store can merge under a single lock
    /// override this to close the TOCTOU window —
    /// [`crate::server_native::shared_pv::SharedSource`] forwards to
    /// [`crate::server_native::shared_pv::SharedPV::put_delta`], which
    /// reads + merges + stores under one mutex acquisition.
    ///
    /// `desc` is the PV introspection (per-field bit numbering);
    /// `changed` is the wire changed-BitSet; `delta` is the decoded
    /// sparse value, borrowed because the wire layer reuses it as the
    /// channel's decode scratch across EXECs. Only `changed`-marked
    /// fields carry client data; unmarked slots hold type defaults or
    /// stale values from an earlier EXEC and MUST NOT be read.
    fn put_delta_checked(
        &self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        use crate::pvdata::encode::{fill_unmarked_from_prior, prune_to_marked};
        async move {
            // Default (non-atomic) merge for sources without a
            // contained merge primitive. Single-client correct.
            //
            // the prior-value read MUST run under the same
            // authenticated identity as the write. Reading the prior
            // through the ctx-less `get_value` would let an
            // access-controlled or credential-routed source resolve
            // the prior under an anonymous/default context — a denied
            // or differently-resolved read then loses the unmarked leaves.
            // Route the prior read through
            // `get_value_checked` with a clone of the same `checked`
            // token and `ctx`, so credential-aware sources merge under
            // their own identity. `put_value_checked` below still
            // enforces the WRITE gate.
            let prior = self.get_value_checked(checked.clone(), ctx.clone()).await;
            let value = match &prior {
                Some(prior) => {
                    let delta = delta.clone();
                    fill_unmarked_from_prior(&desc, &changed, 0, delta, prior)
                }
                None => {
                    prune_to_marked(&desc, &changed, 0, delta).unwrap_or_else(|| match &*desc {
                        FieldDesc::Structure { struct_id, .. } => {
                            PvField::Structure(PvStructure::new(struct_id))
                        }
                        _ => PvField::Null,
                    })
                }
            };
            self.put_value_checked(checked, value, ctx).await
        }
    }

    /// [`Self::put_delta_checked`] as far as the put is begun: what it still
    /// waits for then is the server's to follow, with no task of its own. A
    /// source that puts to a record's notify answers [`PutStarted::of_record`].
    fn start_put_delta_checked(
        &self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = PutStarted> + Send {
        async move {
            PutStarted::Ended(
                self.put_delta_checked(checked, desc, changed, delta, ctx)
                    .await,
            )
        }
    }

    /// Open the [`PutSink`] every PUT on one op goes to, at the op's INIT:
    /// `desc` is the channel's introspection and `ctx.pv_request` the INIT
    /// pvRequest; the op then takes the sink's own [`PutSink::desc`].
    /// `Ok(None)`, the default, keeps the channel's type and sends each PUT
    /// through [`Self::put_delta_checked`] instead; `Err` answers the INIT
    /// with that error and creates no op. The INIT reply waits for it on the
    /// connection's read loop.
    fn open_put(
        &self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Result<Option<Box<dyn PutSink>>, OpError>> + Send {
        let _ = (checked, desc, ctx);
        async { Ok(None) }
    }

    /// True iff PUT is allowed against this PV (for ACL gating).
    fn is_writable(&self, name: &[u8]) -> impl std::future::Future<Output = bool> + Send;

    /// pvxs's `onSubscribe` pvRequest read, run at MONITOR INIT — the part of
    /// it that can FAIL.
    ///
    /// A pvxs source parses its `record._options` at the top of `onSubscribe`,
    /// before `connect()` sends the INIT reply, using the throwing
    /// `Value::as<T>()`. An option whose storage no `copyOut` arm converts
    /// raises `NoConvert`. The port splits the two halves of `onSubscribe`:
    /// this check runs first, and the subscription itself is opened by
    /// [`Self::subscribe_seeded`] once it passes.
    ///
    /// DEVIATION from C++, deliberate — CBUG-C2. In pvxs's QSRV sources
    /// (`ioc/singlesource.cpp:147`, `ioc/groupsource.cpp:399`) that `NoConvert`
    /// is thrown out of a bare `connect()`, is caught by nobody on the way out
    /// of `servermon.cpp:592`, and reaches the command-dispatch `catch` in
    /// `conn.cpp:277-282`, which calls `bev.reset()`: ONE client's malformed
    /// `record._options` tears down the whole TCP circuit, killing every other
    /// channel multiplexed on it. A per-operation failure must stay per-
    /// operation, so this hook's `Err` is an [`OpError`] — the INIT reply
    /// carries an error `Status`, the op is not registered, and the circuit and
    /// every other channel on it survive. There is deliberately no way for a
    /// source to reset the circuit from here: the outcome is not representable.
    /// (pvxs's own library source agrees with us — `SharedPV::Impl::connectSub`,
    /// `sharedpv.cpp:94-101`, catches around `connect()` and calls
    /// `conn->error(msg)`, "not re-throwing for consistency". Only QSRV's
    /// sources leave the throw bare.)
    ///
    /// The default is `Ok(())`: a source that reads no `record._options` — the
    /// pvxs server API's `SharedPV`, and `GroupSource`, neither of which looks
    /// at `DBE` — has nothing to fail on. Only a source that reads an option
    /// through the throwing conversion overrides this, and it must return `Ok`
    /// for the names it does NOT read that option for.
    fn check_monitor_request(
        &self,
        checked: &AccessChecked,
        ctx: &ChannelContext,
    ) -> impl std::future::Future<Output = Result<(), OpError>> + Send {
        let _ = (checked, ctx);
        async { Ok(()) }
    }

    /// Subscribe to value-change notifications. Returns `None` if unknown.
    fn subscribe(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<MonitorStream<PvField>>> + Send;

    /// Type-state-enforced MONITOR. Refuses `NoAccess` tokens; on
    /// any READ-class level delegates to the legacy ctx-less
    /// `subscribe`. Sources that need credential-aware MONITOR
    /// routing override this directly.
    fn subscribe_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<MonitorStream<PvField>>> + Send {
        let _ = ctx;
        async move {
            if !checked.allows_read() {
                return None;
            }
            self.subscribe(checked.pv_name()).await
        }
    }

    /// Optional **raw-frame subscribe**. When the source can
    /// hand the server pre-encoded MONITOR DATA payloads (e.g. the
    /// pva_gateway upstream-monitor task already received them on the
    /// wire and never decoded them), the server skips its own
    /// `encode_pv_field` step and writes the cached bytes straight
    /// onto the downstream socket — pvxs / pva2pva style raw frame
    /// forwarding. Default returns `None`, which keeps the regular
    /// `subscribe` decoded-PvField path active.
    ///
    /// Each [`RawMonitorEvent`] holds the **changed bitset + value
    /// bytes + overrun bitset** verbatim from upstream. The dispatch
    /// layer prepends the per-subscription PVA header (with the
    /// downstream IOID + subcmd 0) and emits.
    fn subscribe_raw(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send {
        let _ = name;
        async { None }
    }

    /// Type-state-enforced raw MONITOR fast path. NoAccess → None;
    /// otherwise delegates to ctx-less `subscribe_raw`.
    fn subscribe_raw_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send {
        let _ = ctx;
        async move {
            if !checked.allows_read() {
                return None;
            }
            self.subscribe_raw(checked.pv_name()).await
        }
    }

    /// MONITOR with the downstream's event-affecting pvRequest
    /// options, decoded-`PvField` form. The default impl ignores `opts`
    /// and delegates to [`Self::subscribe_checked`] — correct for any
    /// source that owns the record directly, since it applies pipeline /
    /// filter semantics itself on the same stream.
    ///
    /// A fanout source (the PVA gateway) overrides this to reject a
    /// subscription whose options cannot be honored transparently
    /// across a shared upstream monitor, instead of silently serving
    /// fanout events that diverge from a direct upstream monitor.
    ///
    /// The server's monitor dispatch uses the cooked
    /// [`Self::subscribe_checked_opts_marked`] variant (which carries the
    /// trigger `marked` bitset); this `PvField`-returning method is the
    /// stable entry point retained for API compatibility and for callers
    /// that do not need the marked metadata.
    fn subscribe_checked_opts(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> impl std::future::Future<Output = Option<MonitorStream<PvField>>> + Send {
        let _ = opts;
        self.subscribe_checked(checked, ctx)
    }

    /// MONITOR with event-affecting pvRequest options,
    /// **cooked** form — the stream carries [`MonitorUpdate`] so a
    /// `+trigger` graph can mark which members changed. The default impl
    /// delegates to [`Self::subscribe_checked_opts`] and wraps each value
    /// with `marked: None`, so the server derives the changed-bitset as
    /// before (full mask / value-diff). The server's monitor dispatch
    /// calls this method; a fanout source (the PVA gateway) overrides it
    /// to apply trigger selection over a shared upstream monitor.
    fn subscribe_checked_opts_marked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> impl std::future::Future<Output = Option<MonitorStream<MonitorUpdate>>> + Send {
        async move {
            self.subscribe_checked_opts(checked, ctx, opts)
                .await
                .map(plain_monitor_updates)
        }
    }

    /// Raw-path counterpart of [`Self::subscribe_checked_opts`].
    /// Default impl ignores `opts` and delegates to
    /// [`Self::subscribe_raw_checked`].
    fn subscribe_raw_checked_opts(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> impl std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send {
        let _ = opts;
        self.subscribe_raw_checked(checked, ctx)
    }

    /// **Single MONITOR seed owner.** The server's monitor INIT
    /// calls this (not [`Self::subscribe_checked_opts_marked`]
    /// directly) so the connect-time seed and the post-seed update
    /// stream come back together as one [`SubscriptionSeed`]; the server
    /// emits `initial` then drains `updates` and never issues its own
    /// `get_value` seed. This removes the prior double-seed where the
    /// server's initial `get_value_checked` and a self-seeding source's
    /// stream both delivered the connect-time value (pvxs posts the
    /// current value exactly once at attach, `sharedpv.cpp:69-92`;
    /// pva2pva copies one `lastelem` per `start()`, `moncache.cpp:270-320`).
    ///
    /// The default seeds from the ACF-aware [`Self::read_checked`]
    /// (server-equivalent) and treats the source's
    /// [`Self::subscribe_checked_opts_marked`] stream as updates-only —
    /// correct for every source whose subscription does not itself
    /// replay the current value. It reads after it subscribes, and an
    /// update the stream already holds once the read is taken is folded
    /// into the seed, not delivered after it: the client's first value is
    /// the newest of them, and it sees none of them on its own. A read that
    /// returns `None` leaves them queued and seeds nothing. A source that
    /// must capture the seed atomically with subscriber registration (the
    /// PVA gateway's shared upstream-monitor `snapshot`) overrides this to
    /// return both from one critical section.
    ///
    /// The server opens the subscription at the op's INIT and answers the
    /// INIT with how it went, as a pvxs `onSubscribe` does through
    /// `connect()` or `error()`: `Err` refuses the op with that error, and
    /// `Ok(None)`, a subscription the source did not open, refuses it with
    /// pvxs's `Monitor Create implied error` (`servermon.cpp:393-395`).
    fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> impl std::future::Future<Output = MonitorOpen<MonitorUpdate>> + Send {
        async move {
            let Some(updates) = self
                .subscribe_checked_opts_marked(checked.clone(), ctx.clone(), opts)
                .await
            else {
                return Ok(None);
            };
            let read = self.read_checked(checked, ctx).await;
            Ok(Some(SubscriptionSeed::read_after(
                updates,
                read,
                SourceRead::fold,
            )))
        }
    }

    /// Raw fast-path counterpart of [`Self::subscribe_seeded`]. Returns
    /// a decoded [`SourceRead`] seed (the server encodes the START frame
    /// through the regular path even on the raw path) plus the raw
    /// update stream. Default seeds via [`Self::read_checked`] and
    /// delegates the stream to [`Self::subscribe_raw_checked_opts`], folding
    /// what it holds by then into the seed as [`Self::subscribe_seeded`] does.
    /// `Ok(None)` is a source with no raw path, for which the server opens
    /// [`Self::subscribe_seeded`] instead; `Err` refuses the op's INIT.
    fn subscribe_raw_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> impl std::future::Future<Output = MonitorOpen<RawMonitorEvent>> + Send {
        async move {
            let Some(updates) = self
                .subscribe_raw_checked_opts(checked.clone(), ctx.clone(), opts)
                .await
            else {
                return Ok(None);
            };
            let intro = self
                .get_introspection_checked(checked.pv_name(), ctx.clone())
                .await
                .map(Arc::new);
            let read = self.read_checked(checked, ctx).await;
            Ok(Some(SubscriptionSeed::read_after(
                updates,
                read,
                |read, event| read.fold_raw(event, intro.as_ref()),
            )))
        }
    }

    /// Dispatch an RPC. The default impl is the "source installed no RPC
    /// handler" case, which pvxs answers with the fixed text
    /// `"RPC Not Implemented"` (`!chan->onRPC`, serverget.cpp:482-486);
    /// implementors override to provide actual RPC behaviour.
    ///
    /// Returns an [`RpcReply`] on success — pvxs's two `ExecOp::reply()`
    /// overloads (`pvxs/srvcommon.h:108`): `RpcReply::Value(desc, value)` for
    /// `reply(Value)`, and `RpcReply::Empty` for the no-argument `reply()`,
    /// which puts a bare `0xFF` NULL type code on the wire with no value body
    /// (`serverget.cpp:105-109`, `dataencode.cpp:29-33`). A
    /// `(FieldDesc, PvField)` pair converts into the former via `.into()`.
    fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> impl std::future::Future<Output = Result<RpcReply, OpError>> + Send {
        let _ = (name, request_desc, request_value);
        async move { Err(OpError::failed(RPC_NOT_IMPLEMENTED)) }
    }

    /// Type-state-enforced RPC. pvxs treats RPC as READ-class for
    /// ACF; refuse `NoAccess` tokens with an error and otherwise
    /// delegate to the legacy ctx-less `rpc`.
    fn rpc_checked(
        &self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> impl std::future::Future<Output = Result<RpcReply, OpError>> + Send {
        async move {
            if !checked.allows_read() {
                return Err(OpError::denied(format!(
                    "RPC denied by access security: '{}' from {}/{}/{}",
                    checked.pv_name(),
                    ctx.creds.host,
                    ctx.creds.account,
                    ctx.creds.method,
                )));
            }
            self.rpc(checked.pv_name(), request_desc, request_value)
                .await
        }
    }

    /// A downstream monitor op of `name` crossed a pipeline-window
    /// watermark (`ev.kind`: [`WatermarkKind::Pause`] on the LOW edge,
    /// [`WatermarkKind::Resume`] on the HIGH edge) or ended
    /// ([`WatermarkKind::Withdraw`]). Default no-op;
    /// [`crate::server_native::shared_pv::SharedSource`] overrides to fire
    /// its per-PV `on_high_mark`/`on_low_mark` callbacks. Mirrors pvxs
    /// `MonitorControlOp::onHighMark`/`onLowMark`, plus a teardown signal
    /// the gateway needs.
    ///
    /// `ctx` is the firing downstream subscription's credential context: a
    /// gateway routes per-credential upstreams into separate caches, so it
    /// must scope the resulting upstream resume/pause to the layer this
    /// subscription's upstream lives in rather than every layer.
    /// `ev.op_id` lets a fanout gateway reference-count pause votes across
    /// the N downstream ops sharing one upstream entry (pause only when every
    /// live op wants pause; a `Withdraw` removes a torn-down op's vote).
    ///
    /// Everything of one op is told one after the other, each call waiting for
    /// the one before it: its marks between `notify_monitor_start(true)` and
    /// its end, a `Withdraw` last.
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        let _ = (name, ctx, ev);
    }

    /// a downstream MONITOR op crossed the Executing<->Idle
    /// boundary. `start == true` when the op begins or resumes producing
    /// (MONITOR START / RESUME); `start == false` when it stops (MONITOR
    /// PAUSE / CANCEL_REQUEST / DESTROY / disconnect). Mirrors pvxs
    /// `MonitorControlOp::onStart(std::function<void(bool)>)`
    /// (`source.h:130`, `servermon.cpp:677-683`).
    ///
    /// A source uses this to gate work that only matters while a client
    /// is actually consuming: a gateway suspends its single upstream
    /// subscription when every downstream op pauses and resumes it on the
    /// first restart; a hardware/poller source stops sampling. The wire
    /// layer fires it exactly once per edge through one
    /// `MonitorStartControl` per op (see `tcp.rs`), so implementors never
    /// see a duplicate `true`/`false` or a stop without a prior start.
    /// `ctx` is credential-scoped (no `pv_request`) like
    /// [`Self::notify_watermark`] so a fanout gateway can scope the
    /// suspend/resume to the firing credential's upstream cache layer.
    /// Default impl ignores it.
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        let _ = (name, ctx, start);
    }

    /// A peer channel to `name` has been admitted — CREATE_CHANNEL
    /// resolved the PV and the channel was inserted into the connection's
    /// channel table. Fired exactly once per opened channel by the
    /// channel-lifecycle owner, matching pvxs `SharedPV::attach()` which
    /// inserts each `ChannelControl` into `impl->channels` and runs
    /// `onFirstConnect` on the empty→non-empty transition
    /// (`sharedpv.cpp:299-313`). This is a *channel* edge, distinct from
    /// the *monitor-operation* edge [`Self::notify_monitor_start`]: it
    /// fires for a channel that only ever carries GET/PUT/RPC/GET_FIELD
    /// traffic and never opens a monitor, which is exactly the
    /// lazy-resource pattern pvxs tests (`testget.cpp:204-234`). A source
    /// uses it to acquire per-channel leases or open lazily on first
    /// attach. `ctx` is credential-scoped (no `pv_request`). `channel` is
    /// the channel itself, which [`Self::notify_channel_close`] is handed
    /// again. Default impl ignores it.
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        let _ = (name, ctx, channel);
    }

    /// A peer channel to `name` has closed — the client sent
    /// `DESTROY_CHANNEL` or the TCP connection dropped. Fired exactly
    /// once per opened channel by the channel-lifecycle owner AFTER the
    /// channel's operations have been torn down, matching pvxs
    /// `ServerChan::cleanup()` which cleans every channel op and then
    /// invokes the moved `onClose` callback once
    /// (`serverchan.cpp:43-60`, `:115-127`). Unlike
    /// [`Self::notify_monitor_start`] — a *monitor-operation* edge — this
    /// is a *channel* edge: it fires even for a channel that only ever
    /// carried GET/PUT/RPC traffic and never had a monitor. A source uses
    /// it to release per-channel leases, upstream identities, diagnostics,
    /// or credential-scoped caches. `ctx` is credential-scoped (no
    /// `pv_request`) like [`Self::notify_monitor_start`]; `channel` is the
    /// one [`Self::notify_channel_open`] was handed. Default impl ignores
    /// it.
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        let _ = (name, ctx, channel);
    }

    /// An operation of `channel` is about to reach this source: a GET, a PUT
    /// or its readback, an RPC, or the open of a MONITOR or a PUT, its access
    /// checked just before under `ctx`; or an RPC is about to be opened, which
    /// asks for no access and whose `ctx` carries no pvRequest. A source that
    /// has to end the channel before it serves another operation there, as a
    /// name it now serves from elsewhere, ends it here with
    /// [`ChannelControl::close_when_answered`]: the operation is then dropped
    /// unanswered. Its client opens it on the channel it connects next, but may
    /// not send a PUT or RPC again that it had handed over by then. Default
    /// impl ignores it.
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &ChannelControl,
    ) {
        let _ = (name, ctx, channel);
    }

    /// Register the server's [`ChannelInvalidator`] with this source. The
    /// server creates one per `PvaServer` and hands
    /// it here before accepting connections, or when the source is added to a
    /// running server. A source served by several servers is handed one of
    /// each. A source that can invalidate a
    /// channel out-of-band keeps the handle and `publish`es the PV name of
    /// every channel that must be force-disconnected; each per-connection
    /// task holds a receiver and, for a name it currently serves, tears that
    /// channel down with a server-initiated `DESTROY_CHANNEL`. That is the
    /// downstream effect of pva2pva dropping a `ChannelCacheEntry` —
    /// `channel->destroy()` → `channelStateChange(DESTROYED)` fanout to
    /// every interested downstream `GWChannel` (`p2pApp/server.cpp:130-135`,
    /// `chancache.cpp:34-99`). The PVA gateway uses this so an operator
    /// `<prefix>:drop` / `:flush` actually disconnects the live downstream
    /// channels instead of leaving them bound to a silently re-created
    /// upstream entry. The invalidation is lossless by construction (see
    /// [`ChannelInvalidator`]) — a large `:flush` cannot drop names.
    /// Default impl ignores it (a source that never invalidates channels
    /// out of band).
    fn set_channel_invalidator(&self, invalidator: ChannelInvalidator) {
        let _ = invalidator;
    }

    /// the per-PV pipeline-window watermark levels `(low,
    /// high)` for `name`, in window-credit units. The monitor loop fires
    /// [`Self::notify_watermark`] with [`WatermarkKind::Resume`] when an
    /// ACK refills the window above `high` and [`WatermarkKind::Pause`]
    /// when a DATA emission drains it to `<= low` — pvxs `servermon.cpp`
    /// flow-control semantics, not server-queue occupancy. Default
    /// `None` (no per-PV levels);
    /// [`crate::server_native::shared_pv::SharedSource`] overrides to
    /// return its `SharedPV` levels.
    ///
    /// Async because a [`crate::server_native::CompositeSource`] must
    /// resolve the source that actually serves `name` (via `has_pv`, the
    /// same single-owner resolution every other op uses) before reading
    /// its levels — a catch-all source that returns levels for every
    /// name (the PVA gateway) must not preempt the name-scoped owner.
    fn monitor_watermarks(
        &self,
        name: &[u8],
    ) -> impl std::future::Future<Output = Option<(usize, usize)>> + Send {
        let _ = name;
        async { None }
    }
}

/// One MONITOR DATA event in **raw wire form** — the bytes the
/// upstream server emitted, ready to be re-emitted downstream after
/// the per-subscription PVA header has been prepended. Used by
/// [`ChannelSource::subscribe_raw`] to skip the server-side
/// `encode_pv_field` round-trip.
///
/// `body_bytes` is the **`changed bitset | value bytes | overrun
/// bitset`** triplet exactly as it sat on the upstream wire (after
/// the upstream server's IOID + subcmd, which we discard and
/// replace with the downstream IOID + subcmd 0).
///
/// `byte_order` records what byte order the producer encoded with,
/// so the dispatch layer can refuse the fast path when the
/// downstream connection negotiated the opposite endian (rare, but
/// matters for cross-host gateways). On mismatch, dispatch falls
/// back to the decoded `subscribe` path.
/// a cooked MONITOR update — the new value plus an
/// optional explicit set of changed field paths.
///
/// `marked == None` means the source declares no leaf set, so the server
/// frames the full request mask — a source whose every event carries a
/// whole value (pvxs's fully-marked `Value`).
///
/// `marked == Some(marks)` carries an *explicit* marked-leaf set
/// ([`Marks`]): the fields the source declares changed for this event,
/// marked whether or not their value differs from the previous snapshot. A
/// QSRV group monitor uses this to honor `+trigger` target graphs (pvxs
/// `groupsource.cpp:328-346` marks each trigger target
/// assigned-not-changed).
#[derive(Debug, Clone)]
pub struct MonitorUpdate {
    /// The value of this event. It is defined at the leaves `marked` names,
    /// and everywhere where `marked` is `None` or the monitor asked for a
    /// [server filter](MonitorOptions::server_filter): a member outside may
    /// be missing or of another moment. Who needs the whole keeps the first
    /// update, which is complete, and lays the marked leaves of each that
    /// follows over it.
    pub value: PostValue,
    /// Explicit changed fields, or `None` to let the server derive the
    /// changed-bitset.
    pub marked: Option<Marks>,
    /// When `true`, this event signals an upstream **descriptor
    /// change** — a subscription boundary, not a value. `value`/`marked`
    /// are meaningless and MUST NOT be encoded under the monitor's
    /// negotiated INIT descriptor: the next decoded value is shaped for
    /// the new upstream descriptor and would be mis-encoded against the
    /// stale one. The decoded monitor dispatch loop checks this flag
    /// FIRST and emits `MONITOR FINISH` before reading `value`, so the
    /// client reopens with a fresh INIT — the decoded-path counterpart of
    /// [`RawMonitorEvent::type_changed`]. pvxs treats reconnect /
    /// type-change as a subscription boundary
    /// (pvxs/ioc/pvalink_channel.cpp:342-351 `onTypeChange()`). Only the PVA
    /// gateway's fanout sets this; sources that own their descriptor
    /// leave it `false`.
    pub type_changed: bool,
    /// When `true`, this event is the place in the stream at which the
    /// source's access rights changed, not a value: the server re-checks
    /// read access here, after what was posted before it and before what
    /// is posted after it, and ends the monitor with an error when the check
    /// denies. `value`/`marked` are meaningless. A stream whose seed declares
    /// [`RightsChanges::InStream`] carries one for every change; one that
    /// declares [`RightsChanges::Polled`] may carry one as well.
    pub rights_changed: bool,
    /// Dot-separated field paths whose intermediate transitions were
    /// LOST before this event — the port's own loss accounting, NOT a
    /// wire field.
    ///
    /// **It does not reach the cooked wire.** Every cooked MONITOR DATA
    /// frame this server builds ends in a hard-empty overrun bitset,
    /// because pvxs's does: `servermon.cpp:174-176` writes one
    /// unconditionally (`// TODO: placeholder for overrun mask`), and a
    /// pvxs client that sees overrun bits sets `servSquash` / bumps
    /// `nSrvSquash` (`clientmon.cpp:554-564`), a counter that stays 0
    /// against a real pvxs server. Only the RAW forwarder puts overrun
    /// bits on the wire, and only the ones an UPSTREAM server's frame
    /// already carried.
    ///
    /// The server's own queue overflow is one producer: when the
    /// monitor queue coalesces (squashes) a dropped intermediate into
    /// the surviving value, every leaf that
    /// changed in BOTH the dropped and the surviving update is recorded
    /// here, and the two updates' overrun sets union — pva2pva
    /// `moncache.cpp:160-168`
    /// (`overrun |= upstream_overrun | (changed & lastelem.changed)`).
    /// A fanout gateway is the other producer: it sets this when its
    /// downstream broadcast receiver lags. Sources with no loss to
    /// report leave it empty.
    pub overrun: Vec<String>,
}

/// A post's value: handed over by its producer, or shared with a source that
/// keeps pvxs's per-subscription `currentValue` (`singlesource.cpp:54-67`)
/// and fills it in place. A `Shared` value is never changed: the source writes
/// into a copy while anyone holds it. To need none for what is only queued, it
/// has the queue let go of it first ([`MonitorOutbox::release`]).
#[derive(Debug, Clone, PartialEq)]
pub enum PostValue {
    Owned(PvField),
    Shared(Arc<PvField>),
}

impl PostValue {
    /// The value by move; a `Shared` one is copied only while its source
    /// still holds the slot.
    pub fn into_owned(self) -> PvField {
        match self {
            Self::Owned(v) => v,
            Self::Shared(v) => Arc::unwrap_or_clone(v),
        }
    }

    /// The value to change; a `Shared` one is copied while another holds it.
    fn to_mut(&mut self) -> &mut PvField {
        match self {
            Self::Owned(v) => v,
            Self::Shared(v) => Arc::make_mut(v),
        }
    }
}

impl std::ops::Deref for PostValue {
    type Target = PvField;
    fn deref(&self) -> &PvField {
        match self {
            Self::Owned(v) => v,
            Self::Shared(v) => v,
        }
    }
}

impl PartialEq<PvField> for PostValue {
    fn eq(&self, other: &PvField) -> bool {
        **self == *other
    }
}

impl From<PvField> for PostValue {
    fn from(v: PvField) -> Self {
        Self::Owned(v)
    }
}

impl From<Arc<PvField>> for PostValue {
    fn from(v: Arc<PvField>) -> Self {
        Self::Shared(v)
    }
}

/// The fields a post marks: dot-separated paths handed over by its producer,
/// one of the sets of paths a subscription fixed at subscribe, or the bits of
/// a changed bitset. The server resolves a `Shared` set, by its identity, and
/// equal `Bits` of one `desc` against the descriptor once, not once per post.
#[derive(Debug, Clone)]
pub enum Marks {
    Owned(Vec<String>),
    Shared(Arc<[String]>),
    /// As [`ReadMarks::Bits`]. The only form that tells a member named `a.b`
    /// from the member `b` of `a` in a type that has both.
    Bits {
        desc: Arc<FieldDesc>,
        bits: Arc<BitSet>,
    },
}

impl Marks {
    /// The marks as paths, to show: read back they may name other fields,
    /// see [`Self::Bits`].
    pub fn into_vec(self) -> Vec<String> {
        match self {
            Self::Owned(v) => v,
            Self::Shared(v) => v.to_vec(),
            Self::Bits { desc, bits } => changed_bitset_paths(&desc, &bits),
        }
    }

    /// The paths the producer gave, `None` for bits.
    pub fn paths(&self) -> Option<&[String]> {
        match self {
            Self::Owned(v) => Some(v),
            Self::Shared(v) => Some(v),
            Self::Bits { .. } => None,
        }
    }

    /// Whether `self` and `other` are one shared set, or equal bits of one
    /// descriptor.
    #[inline]
    pub fn same_set(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Shared(a), Self::Shared(b)) => Arc::ptr_eq(a, b),
            (Self::Bits { desc, bits }, Self::Bits { desc: of, bits: b }) => {
                Arc::ptr_eq(desc, of) && (Arc::ptr_eq(bits, b) || bits == b)
            }
            _ => false,
        }
    }

    /// The marks in `desc`'s numbering.
    pub(crate) fn bits_in(&self, desc: &FieldDesc) -> Cow<'_, BitSet> {
        match self {
            Self::Owned(paths) => Cow::Owned(marked_changed_bitset(desc, paths)),
            Self::Shared(paths) => Cow::Owned(marked_changed_bitset(desc, paths)),
            Self::Bits { desc: of, bits } => Renumber::between(of, desc).apply(bits),
        }
    }

    /// The type to read both marks in, unless both are paths: the newer's
    /// where it has one.
    fn common_type<'a>(&'a self, newer: &'a Self) -> Option<&'a Arc<FieldDesc>> {
        match (self, newer) {
            (_, Self::Bits { desc, .. }) | (Self::Bits { desc, .. }, _) => Some(desc),
            _ => None,
        }
    }

    /// The marks of both.
    fn union(self, newer: &Self) -> Self {
        if self.same_set(newer) {
            return self;
        }
        if let Some(desc) = self.common_type(newer) {
            let mut bits = self.bits_in(desc).into_owned();
            bits.union_with(&newer.bits_in(desc));
            return Self::Bits {
                desc: desc.clone(),
                bits: bits.into(),
            };
        }
        let mut paths = self.into_vec();
        union_paths(&mut paths, newer.paths().unwrap_or_default());
        paths.into()
    }

    /// The paths of what is in both, and whether that is all of `self`.
    fn in_both(&self, newer: &Self) -> (Vec<String>, bool) {
        if let Some(desc) = self.common_type(newer) {
            let (older, newer) = (self.bits_in(desc), newer.bits_in(desc));
            let mut both = BitSet::new();
            for bit in older.iter().filter(|&bit| newer.get(bit)) {
                both.set(bit);
            }
            let all = both.count() == older.count();
            return (changed_bitset_paths(desc, &both), all);
        }
        let newer = newer.paths().unwrap_or_default();
        let older = self.paths().unwrap_or_default();
        if older == newer {
            return (older.to_vec(), true);
        }
        let both: Vec<_> = older
            .iter()
            .filter(|p| newer.contains(p))
            .cloned()
            .collect();
        let all = both.len() == older.len();
        (both, all)
    }

    /// Whether a leaf is marked in both. A mark covers all that lies under
    /// it, and the root bit counts as every leaf.
    fn share_leaf(&self, newer: &Self) -> bool {
        fn below(desc: &FieldDesc, bit: usize, a: &BitSet, b: &BitSet) -> bool {
            let all = bit..bit + desc.total_bits();
            if !a.any_in(all.clone()) || !b.any_in(all) {
                return false;
            }
            let FieldDesc::Structure { fields, .. } = desc else {
                return true;
            };
            let mut child = bit + 1;
            a.get(bit)
                || b.get(bit)
                || fields.iter().any(|(_, desc)| {
                    child += desc.total_bits();
                    below(desc, child - desc.total_bits(), a, b)
                })
        }
        if let Some(desc) = self.common_type(newer) {
            return below(desc, 0, &self.bits_in(desc), &newer.bits_in(desc));
        }
        let under = |path: &str, of: &str| {
            path.strip_prefix(of)
                .is_some_and(|rest| rest.is_empty() || rest.starts_with(['.', '[']))
        };
        let newer = newer.paths().unwrap_or_default();
        let mut older = self.paths().unwrap_or_default().iter();
        older.any(|a| newer.iter().any(|b| under(a, b) || under(b, a)))
    }

    /// Copy the marked leaves of `newer`, and no other, into `value`, pvxs
    /// `Value::assign`. A value without members is one leaf.
    fn assign(&self, newer: &PvField, value: &mut PvField) {
        if newer.members().is_none() || value.members().is_none() {
            value.clone_from(newer);
            return;
        }
        match self {
            Self::Bits { desc, bits } if bits.get(0) => {
                let mut bits = BitSet::clone(bits);
                bits.clear(0);
                copy_marked(desc, &bits, 0, newer, value);
            }
            Self::Bits { desc, bits } => copy_marked(desc, bits, 0, newer, value),
            Self::Owned(paths) => copy_marked_paths(paths, newer, value),
            Self::Shared(paths) => copy_marked_paths(paths, newer, value),
        }
    }

    /// The marked leaves of `value` and no other, `None` where these marks do
    /// not tell them: bits, whose type may repeat a name, so that a member is
    /// known by those before it, or a path [`marked_paths_alone`] refuses.
    fn alone(&self, value: &PvField) -> Option<PvField> {
        marked_paths_alone(self.paths()?, value)
    }
}

impl PartialEq for Marks {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Bits { desc, bits }, Self::Bits { desc: of, bits: b }) => {
                desc == of && bits == b
            }
            _ => self.paths() == other.paths(),
        }
    }
}

impl PartialEq<Vec<String>> for Marks {
    fn eq(&self, other: &Vec<String>) -> bool {
        self.paths() == Some(other)
    }
}

impl From<Vec<String>> for Marks {
    fn from(v: Vec<String>) -> Self {
        Self::Owned(v)
    }
}

impl FromIterator<String> for Marks {
    fn from_iter<I: IntoIterator<Item = String>>(iter: I) -> Self {
        Self::Owned(iter.into_iter().collect())
    }
}

impl From<Arc<[String]>> for Marks {
    fn from(v: Arc<[String]>) -> Self {
        Self::Shared(v)
    }
}

impl MonitorUpdate {
    /// A descriptor-change boundary marker. Carries a placeholder value
    /// that consumers MUST NOT encode — the decoded monitor loop emits
    /// `MONITOR FINISH` on `type_changed` before any value read.
    pub fn type_change() -> Self {
        Self {
            value: PvField::Null.into(),
            marked: None,
            type_changed: true,
            rights_changed: false,
            overrun: Vec::new(),
        }
    }

    /// A rights-change marker ([`Self::rights_changed`]).
    pub fn rights_change() -> Self {
        Self {
            value: PvField::Null.into(),
            marked: None,
            type_changed: false,
            rights_changed: true,
            overrun: Vec::new(),
        }
    }
}

impl From<PvField> for MonitorUpdate {
    /// A plain value with no explicit marked set — the server frames the
    /// full request mask, as it does for any wholly-assigned value. No
    /// overrun: a freshly produced value reports no lost intermediate.
    fn from(value: PvField) -> Self {
        Self {
            value: value.into(),
            marked: None,
            type_changed: false,
            rights_changed: false,
            overrun: Vec::new(),
        }
    }
}

/// Append every path of `from` that `into` does not already hold.
fn union_paths(into: &mut Vec<String>, from: &[String]) {
    if *into == from {
        return;
    }
    for p in from {
        if !into.contains(p) {
            into.push(p.clone());
        }
    }
}

impl MonitorOutbox<MonitorUpdate> {
    /// The source is about to write into `value`: if the update queued last
    /// still shares it, that update keeps a copy of its marked leaves instead.
    /// It stays as it is where all of it may be read: with no marks, and in a
    /// [`MonitorRing::whole`] ring. Worth it where the marks are little of the
    /// value, which the source would copy whole otherwise.
    ///
    /// [`MonitorRing::whole`]: super::shared_pv::MonitorRing::whole
    pub fn release(&self, value: &Arc<PvField>) {
        self.change_last(|last| last.let_go(value));
    }
}

impl MonitorUpdate {
    /// Hold a copy of the marked leaves alone, if this shares `value`; whether
    /// it did.
    pub(crate) fn let_go(&mut self, value: &Arc<PvField>) -> bool {
        let alone = match (&self.value, &self.marked) {
            (PostValue::Shared(held), Some(marks)) if Arc::ptr_eq(held, value) => {
                marks.alone(value)
            }
            _ => None,
        };
        let Some(alone) = alone else {
            return false;
        };
        self.value = alone.into();
        true
    }
}

impl crate::server_native::shared_pv::SquashTail for MonitorUpdate {
    /// pvxs `queue.back().assign(val)`: the leaves the newer post marks are
    /// copied into the tail's value, and the changed sets union, because the
    /// tail's own marks were never delivered — dropping them would tell the
    /// client those leaves are unchanged. A leaf only the tail marks keeps
    /// the tail's value: what the newer post holds there may run ahead of the
    /// posts that are still to mark it. A newer post that marks every leaf
    /// the tail does is taken whole. `None` means every leaf. A
    /// leaf changed in BOTH updates lost a transition, which is what
    /// `overrun` records (pva2pva `moncache.cpp:160-168`); with `None` on
    /// one side that is the other side's whole set, and with `None` on
    /// both there is no path list to name it by, so nothing is added. A
    /// descriptor-change boundary stays set once seen: the loop emits
    /// FINISH for it before it would read the (superseded) value.
    fn squash(&mut self, newer: Self) {
        let (marked, both, whole) = match (self.marked.take(), &newer.marked) {
            (Some(a), Some(b)) => {
                let (both, whole) = a.in_both(b);
                (Some(a.union(b)), both, whole)
            }
            (None, Some(b)) => (None, b.clone().into_vec(), false),
            (a, None) => (None, a.map(Marks::into_vec).unwrap_or_default(), true),
        };
        self.marked = marked;
        union_paths(&mut self.overrun, &newer.overrun);
        union_paths(&mut self.overrun, &both);
        match &newer.marked {
            Some(marks) if !whole => marks.assign(&newer.value, self.value.to_mut()),
            _ => self.value = newer.value,
        }
        self.type_changed |= newer.type_changed;
    }

    fn shares_leaf(&self, newer: &Self) -> bool {
        match (&self.marked, &newer.marked) {
            (Some(older), Some(newer)) => older.share_leaf(newer),
            _ => true,
        }
    }

    fn is_terminal(&self) -> bool {
        self.type_changed
    }

    fn is_rights_change(&self) -> bool {
        self.rights_changed
    }

    fn queued_bytes(&self) -> usize {
        let paths = |set: &[String]| size_of_val(set) + set.iter().map(String::len).sum::<usize>();
        let marked = match &self.marked {
            Some(Marks::Owned(set)) => paths(set),
            Some(Marks::Bits { bits, .. }) => bits.byte_size(),
            Some(Marks::Shared(_)) | None => 0,
        };
        size_of_val(self) + held_bytes(&self.value) + marked + paths(&self.overrun)
    }
}

/// A value the server is about to FRAME with a changed-bitset — a GET
/// reply, a PUT readback, or a connect-time monitor seed — plus the
/// leaves the source assigned into it. The read-side mirror of
/// [`MonitorUpdate`]'s `value` + `marked` pair, and `marked` carries the
/// identical meaning on both: the leaves the source actually wrote
/// ([`ReadMarks`]), or `None` for "everything the request selected".
///
/// This exists because pvxs reads a `cloneEmpty()` that its source only
/// partially fills (`IOCSource::initialize` + `IOCSource::get`), so
/// `to_wire_valid(R, value, &pvMask)` frames a SUBSET of the request mask.
/// The port's `PvField` is always fully populated, so the subset has to be
/// stated. See [`ChannelSource::read_checked`].
#[derive(Debug, Clone)]
pub struct SourceRead {
    /// The value to serialize.
    pub value: PvField,
    /// The leaves the source assigned, or `None` for "all of them".
    pub marked: Option<ReadMarks>,
}

/// The leaves a [`SourceRead`]'s source assigned into its value.
#[derive(Debug, Clone)]
pub enum ReadMarks {
    /// Dot-separated field paths, resolved against the channel's descriptor.
    Paths(Vec<String>),
    /// A changed bitset in `desc`'s wire numbering: a set node marks its
    /// whole subtree, the root bit marks nothing. When the channel's
    /// descriptor is another, they mark its members of the same names.
    Bits { desc: Arc<FieldDesc>, bits: BitSet },
}

impl ReadMarks {
    /// The marks as dot-separated field paths, to show: read back they may
    /// name other fields, see [`Marks::Bits`].
    pub fn into_paths(self) -> Vec<String> {
        self.into_marks().into_vec()
    }

    fn into_marks(self) -> Marks {
        match self {
            Self::Paths(paths) => paths.into(),
            Self::Bits { desc, bits } => Marks::Bits {
                desc,
                bits: bits.into(),
            },
        }
    }
}

impl SourceRead {
    /// Take on what `update` marks, a post no older than this read. Hands back
    /// one that has no value in this read's type.
    pub(crate) fn fold(&mut self, update: MonitorUpdate) -> Option<MonitorUpdate> {
        if update.type_changed {
            return Some(update);
        }
        if !update.rights_changed {
            match &update.marked {
                Some(marks) => marks.assign(&update.value, &mut self.value),
                None => self.value = update.value.into_owned(),
            }
            self.mark(update.marked);
        }
        None
    }

    /// [`Self::fold`] for a raw body, which holds only the fields it marks;
    /// `intro` reads one that carries no introspection of its own. Hands back
    /// a malformed body too, for the server's malformed-raw policy.
    fn fold_raw(
        &mut self,
        event: RawMonitorEvent,
        intro: Option<&Arc<FieldDesc>>,
    ) -> Option<RawMonitorEvent> {
        if event.rights_changed {
            return None;
        }
        if event.type_changed {
            return Some(event);
        }
        let mut body = std::io::Cursor::new(&event.body_bytes[..]);
        let mut apply = || {
            let intro = event.intro.as_ref().or(intro)?;
            let changed = BitSet::decode(&mut body, event.byte_order).ok()?;
            crate::pvdata::encode::decode_pv_field_with_bitset_into(
                &mut self.value,
                intro,
                &changed,
                0,
                &mut body,
                event.byte_order,
                &mut crate::pvdata::encode::TypeCache::new(),
            )
            .ok()?;
            BitSet::decode(&mut body, event.byte_order).ok()?;
            Some((!changed.get(0)).then(|| Marks::Bits {
                desc: intro.clone(),
                bits: changed.into(),
            }))
        };
        match apply() {
            Some(marked) => {
                self.mark(marked);
                None
            }
            None => Some(event),
        }
    }

    /// Mark `newer` too; `None`, on either side, is every leaf.
    fn mark(&mut self, newer: Option<Marks>) {
        self.marked = self.marked.take().zip(newer).map(|(marked, newer)| {
            match marked.into_marks().union(&newer) {
                Marks::Bits { desc, bits } => ReadMarks::Bits {
                    desc,
                    bits: Arc::unwrap_or_clone(bits),
                },
                paths => ReadMarks::Paths(paths.into_vec()),
            }
        });
    }

    /// A read whose marked leaves the source declares explicitly.
    pub fn marked(value: PvField, marked: Vec<String>) -> Self {
        Self {
            value,
            marked: Some(ReadMarks::Paths(marked)),
        }
    }

    /// A read whose marked leaves are `bits`, numbered against `desc`, the
    /// descriptor the value was read under (a GET reply's changed bitset).
    pub fn marked_bits(value: PvField, desc: Arc<FieldDesc>, bits: BitSet) -> Self {
        Self {
            value,
            marked: Some(ReadMarks::Bits { desc, bits }),
        }
    }
}

/// A GET read, from [`ChannelSource::read_flat_checked`].
#[derive(Debug, Clone)]
pub enum FlatRead {
    /// Flat storage; its marks are the leaves the source assigned, and a
    /// marked root is a wholly-assigned value.
    Flat(FlatValue),
    /// A tree read, as [`ChannelSource::read_checked`] returns it.
    Tree(SourceRead),
}

impl FlatRead {
    /// The same read as a tree.
    pub(crate) fn into_tree(self) -> SourceRead {
        match self {
            Self::Tree(read) => read,
            Self::Flat(v) => SourceRead {
                value: v.to_tree(),
                marked: (!v.marks().get(0)).then(|| ReadMarks::Bits {
                    desc: v.ty().desc().clone(),
                    bits: v.marks().clone(),
                }),
            },
        }
    }
}

impl From<PvField> for SourceRead {
    /// A wholly-assigned value: the server frames every leaf the request
    /// selected, which is what pvxs's fully-marked `Value` frames.
    fn from(value: PvField) -> Self {
        Self {
            value,
            marked: None,
        }
    }
}

impl From<SourceRead> for MonitorUpdate {
    /// The connect-time seed IS the monitor's first post (pvxs's `first`),
    /// so it enters the queue as one — carrying the same marked set the
    /// source declared for the read.
    fn from(read: SourceRead) -> Self {
        Self {
            value: read.value.into(),
            marked: read.marked.map(ReadMarks::into_marks),
            type_changed: false,
            rights_changed: false,
            overrun: Vec::new(),
        }
    }
}

/// Adapt a plain `PvField` monitor stream into a [`MonitorUpdate`]
/// stream that carries no explicit marked set (`marked: None`). Used by
/// every cooked source without a `+trigger` graph so the
/// [`ChannelSource::subscribe_checked_opts_marked`] item type is uniform
/// while the source keeps producing bare `PvField`s on its own channel.
///
/// Costs no task: [`MonitorStream::Mapped`] applies `MonitorUpdate::from`
/// as the consumer pulls. Before the ring widening this spawned a copy
/// loop purely because the trait pinned the return type to
/// `mpsc::Receiver`.
pub fn plain_monitor_updates(rx: MonitorStream<PvField>) -> MonitorStream<MonitorUpdate> {
    rx.map_plain(MonitorUpdate::from)
}

// ── MonitorStream — the monitor transport the ChannelSource trait carries ───

/// One PVA monitor update stream, whatever is actually producing it.
///
/// # Why this replaced `mpsc::Receiver<T>` in the trait
///
/// `ChannelSource`'s monitor methods used to return `mpsc::Receiver<T>`.
/// That pinned the *transport*, not just the element type, so every source
/// whose events arrive some other way had to spawn a task whose entire body
/// was "read from my real stream, push into an mpsc". Six such tasks existed
/// (two in `shared_pv`, one here, three in `server/native_source`), which put
/// a db-backed MONITOR at 2–3 tasks instead of 1 — the RTEMS task-count
/// problem.
///
/// Widening the trait to this enum removes the reason those tasks existed:
/// a source hands back whatever it actually has, and the consumer pulls.
///
/// # Cost
///
/// Allocation-free, per event *and* per subscription. Every variant holds its
/// producer inline — `Mapped` too, because its inner is the non-recursive
/// [`PlainMonitor`] rather than another `MonitorStream`, so no `Box` is needed
/// — and transforms are `fn` pointers rather than boxed closures, so there is
/// no per-event dispatch allocation either.
///
/// # Surface
///
/// Deliberately exactly the two operations the server performs — `recv().await`
/// and [`try_recv`](Self::try_recv) (`tcp.rs` uses these and nothing else).
/// `try_recv` is what lets the RTEMS operation thread drain every monitor
/// without a reactor and park only when all are empty.
pub enum MonitorStream<T> {
    /// A source that pushes into a channel: the PVA gateway's fanout, the
    /// service framework, and every test source. A channel does not squash,
    /// so the server keeps this op's queue itself: it moves what the channel
    /// holds into a queue of `queueSize` that squashes into its tail (pvxs
    /// `doPost`) whether or not the client can take a frame, so a client that
    /// stopped the monitor never holds the producer up and gets the newest
    /// value.
    Channel(mpsc::Receiver<T>),
    /// A `SharedPV` monitor ring, consumed directly. Squash-to-tail
    /// (pvxs `servermon.cpp:283-286`) lives in the ring itself, so serving it
    /// through here preserves the exact queue semantics the bridge task
    /// forwarded.
    Ring(crate::server_native::shared_pv::MonitorRing<T>),
    /// A database/PV subscription owned by this stream, with the source's
    /// per-event transform applied on pull. Replaces the three
    /// `server/native_source` bridge tasks. Its event queue is C's
    /// `dbEvent` queue, not the op's, so the server drains it into the op's
    /// queue as it does a [`Self::Channel`].
    Upstream(UpstreamMonitor<T>),
    /// A `PvField` producer served through an infallible per-item map. Only
    /// ever `PvField -> MonitorUpdate` ([`plain_monitor_updates`]).
    ///
    /// The inner producer is a [`PlainMonitor`], **not** another
    /// `MonitorStream`. That is what makes a mapped-mapped stream
    /// unrepresentable rather than merely unused: there is no variant to nest,
    /// so `recv` needs no recursion and therefore no `Box::pin` per call — the
    /// allocation this shape exists to avoid, since this is the default
    /// monitor path for every source without a `+trigger` graph.
    Mapped {
        inner: PlainMonitor,
        map: fn(PvField) -> T,
        /// The op's first post, which `seat_first` seated ahead of a
        /// ring `inner`, with its element type's fold: it holds one of the
        /// ring's slots until taken, and what the ring folded into it
        /// meanwhile is folded in then.
        seated: Option<(T, fn(&mut T, T))>,
    },
}

/// A `PvField` monitor producer with no map applied — the inner half of
/// [`MonitorStream::Mapped`].
///
/// Deliberately a separate type rather than a reuse of `MonitorStream<PvField>`:
/// it holds exactly the producing variants and no `Mapped`, so "a map is applied
/// at most once" is a property of the type instead of a rule someone has to
/// remember.
///
/// The name is public because it appears in a public enum variant, but the
/// inner kind is private, so no caller outside this module can build one — and
/// therefore cannot build a [`MonitorStream::Mapped`] either. The single
/// construction site is `MonitorStream::map_plain`.
pub struct PlainMonitor(PlainMonitorKind);

enum PlainMonitorKind {
    Channel(mpsc::Receiver<PvField>),
    Ring(crate::server_native::shared_pv::MonitorRing<PvField>),
    Upstream(UpstreamMonitor<PvField>),
}

impl PlainMonitor {
    async fn recv(&mut self) -> Option<PvField> {
        match &mut self.0 {
            PlainMonitorKind::Channel(rx) => rx.recv().await,
            PlainMonitorKind::Ring(ring) => ring.recv().await,
            PlainMonitorKind::Upstream(up) => up.recv().await,
        }
    }

    fn try_recv(&mut self) -> Result<PvField, TryRecvError> {
        match &mut self.0 {
            PlainMonitorKind::Channel(rx) => rx.try_recv(),
            PlainMonitorKind::Ring(ring) => ring.try_recv(),
            PlainMonitorKind::Upstream(up) => up.try_recv(),
        }
    }

    fn report_into(&self, stat: &Arc<super::peers::MonitorStat>) {
        if let PlainMonitorKind::Ring(ring) = &self.0 {
            ring.report_into(stat);
        }
    }

    fn producer_done(&self) -> bool {
        match &self.0 {
            PlainMonitorKind::Channel(rx) => rx.is_closed(),
            PlainMonitorKind::Ring(ring) => ring.producer_done(),
            PlainMonitorKind::Upstream(_) => false,
        }
    }

    fn drain_bound(&self) -> Option<usize> {
        match &self.0 {
            PlainMonitorKind::Ring(_) => None,
            _ => Some(self.queued()),
        }
    }

    fn sealer(&self) -> Option<Arc<dyn SealQueue>> {
        match &self.0 {
            PlainMonitorKind::Ring(ring) => Some(ring.sealer()),
            PlainMonitorKind::Upstream(up) => Some(up.sealed.clone()),
            PlainMonitorKind::Channel(_) => None,
        }
    }

    fn close(&mut self) {
        match &mut self.0 {
            PlainMonitorKind::Channel(rx) => rx.close(),
            PlainMonitorKind::Upstream(up) => up.close(),
            PlainMonitorKind::Ring(_) => {}
        }
    }

    fn queued(&self) -> usize {
        match &self.0 {
            PlainMonitorKind::Channel(rx) => rx.len(),
            PlainMonitorKind::Ring(ring) => ring.queued(),
            PlainMonitorKind::Upstream(up) => up.held(),
        }
    }

    fn front_behind(&self) -> Option<u64> {
        match &self.0 {
            PlainMonitorKind::Ring(ring) => ring.front_behind(),
            PlainMonitorKind::Channel(_) | PlainMonitorKind::Upstream(_) => None,
        }
    }

    fn poll_holds(&self, cx: &std::task::Context<'_>) -> bool {
        match &self.0 {
            PlainMonitorKind::Ring(ring) => ring.poll_holds(cx),
            PlainMonitorKind::Channel(_) | PlainMonitorKind::Upstream(_) => false,
        }
    }

    fn charge_to(&self, budget: &Arc<QueueBudget>) {
        if let PlainMonitorKind::Ring(ring) = &self.0 {
            ring.charge_to(budget);
        }
    }

    fn admit_only(&self, first: bool, wholly: bool) {
        if let PlainMonitorKind::Ring(ring) = &self.0 {
            ring.admit_only(first, Box::new(move |_| wholly));
        }
    }

    /// The seed `seated` with what the ring folded into it, giving its slot
    /// back.
    fn take_seated<T>(
        &self,
        map: fn(PvField) -> T,
        seated: &mut Option<(T, fn(&mut T, T))>,
    ) -> Option<T> {
        let (mut seed, fold) = seated.take()?;
        if let PlainMonitorKind::Ring(ring) = &self.0
            && let Some(folded) = ring.release_first()
        {
            fold(&mut seed, map(folded));
        }
        Some(seed)
    }
}

impl<T> MonitorStream<T> {
    /// Await the next update. `None` = the producer is gone and everything it
    /// queued has been delivered.
    pub async fn recv(&mut self) -> Option<T> {
        match self {
            Self::Channel(rx) => rx.recv().await,
            Self::Ring(ring) => ring.recv().await,
            Self::Upstream(up) => up.recv().await,
            Self::Mapped { inner, map, seated } => match inner.take_seated(*map, seated) {
                Some(seed) => Some(seed),
                None => inner.recv().await.map(*map),
            },
        }
    }

    /// Non-blocking [`Self::recv`]. `Empty` = nothing right now but the
    /// producer is alive (park); `Disconnected` = terminal (tear down).
    ///
    /// Every variant bottoms out on a non-blocking primitive —
    /// `mpsc::Receiver::try_recv`, `MonitorRing::try_recv`, or
    /// `EventReader::try_recv` via the subscription — so a blocking drain
    /// loop can service any source shape without entering async.
    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        match self {
            Self::Channel(rx) => rx.try_recv(),
            Self::Ring(ring) => ring.try_recv(),
            Self::Upstream(up) => up.try_recv(),
            Self::Mapped { inner, map, seated } => match inner.take_seated(*map, seated) {
                Some(seed) => Ok(seed),
                None => inner.try_recv().map(*map),
            },
        }
    }

    /// Count this stream's queue depth and squashes into the op's `stat`: a
    /// [`MonitorStream::Ring`]'s, the queue a source keeps per op. Another
    /// stream's queue is not the op's and reports nothing.
    pub(crate) fn report_into(&self, stat: &Arc<super::peers::MonitorStat>) {
        match self {
            Self::Ring(ring) => ring.report_into(stat),
            Self::Mapped { inner, .. } => inner.report_into(stat),
            Self::Channel(_) | Self::Upstream(_) => {}
        }
    }

    /// What closes the op's own queue when the op ends; a stream the server
    /// drains is closed by its reader ([`Self::close`]), and what an
    /// [`UpstreamMonitor`] has here only keeps the end of its subscription
    /// from being the end of the monitor.
    pub(crate) fn sealer(&self) -> Option<Arc<dyn SealQueue>>
    where
        T: Send + 'static,
    {
        match self {
            Self::Ring(ring) => Some(ring.sealer()),
            Self::Mapped { inner, .. } => inner.sealer(),
            Self::Upstream(up) => Some(up.sealed.clone()),
            Self::Channel(_) => None,
        }
    }

    /// Take nothing more into a stream the server drains, so its drain ends.
    /// What it holds still comes. A ring's op does this ([`Self::sealer`]).
    pub(crate) fn close(&mut self) {
        match self {
            Self::Channel(rx) => rx.close(),
            Self::Upstream(up) => up.close(),
            Self::Mapped { inner, .. } => inner.close(),
            Self::Ring(_) => {}
        }
    }

    /// Whether the producer has closed, so what is queued is all that will
    /// come. `false` when the stream cannot tell before it drains.
    pub(crate) fn producer_done(&self) -> bool {
        match self {
            Self::Channel(rx) => rx.is_closed(),
            Self::Ring(ring) => ring.producer_done(),
            Self::Mapped { inner, .. } => inner.producer_done(),
            Self::Upstream(_) => false,
        }
    }

    /// `None` for a [`MonitorStream::Ring`], which is the op's queue: the
    /// server takes from it only the frame it sends next. Otherwise the
    /// stream's queue is not the op's and the server drains it into its own,
    /// taking per pass at most this, what the stream holds now, so that a
    /// producer outrunning the drain cannot keep the pass from its send.
    pub(crate) fn drain_bound(&self) -> Option<usize> {
        match self {
            Self::Ring(_) => None,
            Self::Mapped { inner, .. } => inner.drain_bound(),
            _ => Some(self.queued()),
        }
    }

    /// The updates this stream holds now.
    pub(crate) fn queued(&self) -> usize {
        match self {
            Self::Channel(rx) => rx.len(),
            Self::Ring(ring) => ring.queued(),
            Self::Upstream(up) => up.held(),
            Self::Mapped { inner, seated, .. } => usize::from(seated.is_some()) + inner.queued(),
        }
    }

    /// The reply the next update of a [`MonitorStream::Ring`], the op's queue,
    /// stands behind.
    pub(crate) fn front_behind(&self) -> Option<u64> {
        match self {
            Self::Ring(ring) => ring.front_behind(),
            Self::Mapped { inner, seated, .. } if seated.is_none() => inner.front_behind(),
            _ => None,
        }
    }

    /// Whether a [`MonitorStream::Ring`], the op's queue, holds an update or
    /// its end, taking nothing; `cx` is woken by its next post. A stream the
    /// server drains holds nothing the op's queue has not taken.
    pub(crate) fn poll_holds(&self, cx: &std::task::Context<'_>) -> bool {
        match self {
            Self::Ring(ring) => ring.poll_holds(cx),
            Self::Mapped { inner, seated, .. } => seated.is_some() || inner.poll_holds(cx),
            Self::Channel(_) | Self::Upstream(_) => false,
        }
    }

    /// Have a [`MonitorStream::Ring`], the op's queue, take only what the op's
    /// request mask `selects` (pvxs `doPost`, `servermon.cpp:261-265`); a
    /// mapped ring holds wholly-changed values, which the mask takes iff
    /// `wholly`. A stream the server drains is tested as it enters the
    /// server's queue instead. `first`: no seed was the op's first post.
    pub(crate) fn admit_only(
        &self,
        first: bool,
        wholly: bool,
        selects: impl FnMut(&T) -> bool + Send + 'static,
    ) where
        T: crate::server_native::shared_pv::SquashTail,
    {
        match self {
            Self::Ring(ring) => ring.admit_only(first, Box::new(selects)),
            Self::Mapped { inner, .. } => inner.admit_only(first, wholly),
            Self::Channel(_) | Self::Upstream(_) => {}
        }
    }

    /// Have a [`MonitorStream::Ring`], the op's queue, count what it holds
    /// against the connection's `budget`. What the server drains out of
    /// another stream it counts in its own queue.
    pub(crate) fn charge_to(&self, budget: &Arc<QueueBudget>)
    where
        T: crate::server_native::shared_pv::SquashTail,
    {
        match self {
            Self::Ring(ring) => ring.charge_to(budget),
            Self::Mapped { inner, .. } => inner.charge_to(budget),
            Self::Channel(_) | Self::Upstream(_) => {}
        }
    }

    /// Post the connect-time `seed` as the op's first, into the op's queue:
    /// pvxs's initial post takes one of its `queueSize` slots
    /// (`servermon.cpp:273`). A ring is the op's queue and takes the seed at
    /// its head; a mapped ring holds its slot while this stream keeps it.
    /// `Err(seed)`: this stream's queue is not the op's, the server's is.
    pub(crate) fn seat_first(&mut self, seed: T) -> Result<(), T>
    where
        T: crate::server_native::shared_pv::SquashTail,
    {
        match self {
            Self::Ring(ring) => ring.put_first(seed),
            Self::Mapped {
                inner: PlainMonitor(PlainMonitorKind::Ring(ring)),
                seated,
                ..
            } => {
                ring.hold_first();
                *seated = Some((seed, T::squash));
            }
            _ => return Err(seed),
        }
        Ok(())
    }
}

impl MonitorStream<RawMonitorEvent> {
    /// [`Self::seat_first`] for a seed the server keeps, not encoded yet: a
    /// ring holds its slot until [`Self::release_first`].
    pub(crate) fn hold_first(&self) {
        if let Self::Ring(ring) = self {
            ring.hold_first();
        }
    }

    /// What a ring folded into the seed [`Self::hold_first`] seated.
    pub(crate) fn release_first(&self) -> Option<RawMonitorEvent> {
        match self {
            Self::Ring(ring) => ring.release_first(),
            _ => None,
        }
    }
}

impl MonitorStream<PvField> {
    /// Serve this `PvField` stream as a `U` stream through `map`. The `fn`
    /// pointer (not a boxed closure) and the non-nesting [`PlainMonitor`] inner
    /// keep the result allocation-free per event.
    ///
    /// The `Mapped` arm below is unreachable by construction, not by luck: the
    /// only site that builds a `Mapped` is this function, and it always yields
    /// `MonitorStream<U>` for the caller's `U` — the port's single use is
    /// `U = MonitorUpdate`. A `MonitorStream<PvField>::Mapped` would require
    /// `map_plain::<PvField>`, which nothing calls.
    fn map_plain<U>(self, map: fn(PvField) -> U) -> MonitorStream<U> {
        let inner = match self {
            Self::Channel(rx) => PlainMonitor(PlainMonitorKind::Channel(rx)),
            Self::Ring(ring) => PlainMonitor(PlainMonitorKind::Ring(ring)),
            Self::Upstream(up) => PlainMonitor(PlainMonitorKind::Upstream(up)),
            Self::Mapped {
                inner,
                map: identity,
                seated,
            } => {
                // Collapsing rather than nesting keeps the "at most one map"
                // property total: apply the existing map into a channel-free
                // producer is impossible without a closure, so this arm simply
                // cannot arise — see the doc comment above.
                let _ = (identity, seated);
                inner
            }
        };
        MonitorStream::Mapped {
            inner,
            map,
            seated: None,
        }
    }
}

/// A source that produces `T` on a channel serves it as is, and the server
/// keeps the op's squashing queue for it ([`MonitorStream::Channel`]) — this
/// is what turns the ~60 existing `Some(rx)` returns into `Some(rx.into())`.
impl<T> From<mpsc::Receiver<T>> for MonitorStream<T> {
    fn from(rx: mpsc::Receiver<T>) -> Self {
        Self::Channel(rx)
    }
}

/// A database or process-variable subscription serving a PVA monitor
/// directly, with the source's per-event transform applied as the consumer
/// pulls.
///
/// Owning the subscription here is what deletes the three
/// `server/native_source` bridge tasks. It also preserves their two
/// behaviours that a blind deletion would have dropped:
///
/// * **the empty-mask filter** — `map` returns `None` for an event that marks
///   no leaf (C would have assigned none either), and both `recv` and
///   `try_recv` skip to the next event rather than reporting it. `try_recv`
///   must loop for the same reason `DbSubscription::try_next_event` does: a
///   filtered event is not "nothing available".
/// * **the initial seed** — `seed` is handed out once, ahead of the
///   subscription, reproducing the `tx.send(initial)` the `PvSubscription`
///   bridge performed before entering its loop.
///
/// Dropping this drops the subscription, whose own `Drop` unregisters the
/// subscriber slot — exactly what dropping the bridge task's captured
/// subscription did.
pub struct UpstreamMonitor<T> {
    upstream: UpstreamSub<T>,
    /// Connect-time value delivered before the subscription's own events.
    seed: Option<T>,
    /// Once closed, the subscription's events still to hand out.
    left: Option<usize>,
    sealed: Arc<Sealed>,
}

/// Set once the channel of an [`UpstreamMonitor`] closed. The monitor has no
/// end from then on: its subscription ends next, with the PV, and its reader
/// stops it, and neither is the source finishing it.
#[derive(Default)]
struct Sealed(std::sync::atomic::AtomicBool);

impl SealQueue for Sealed {
    fn seal(&self) {
        self.0.store(true, std::sync::atomic::Ordering::Release);
    }
}

impl Sealed {
    fn is_set(&self) -> bool {
        self.0.load(std::sync::atomic::Ordering::Acquire)
    }
}

/// A subscription's transform. `None` = this event marks nothing and is
/// skipped (the bridge's `continue`). Boxed once per subscription, not a
/// `fn`: a transform may own per-subscription state, the value it fills in
/// place.
type UpstreamMap<T> = Box<dyn FnMut(epics_base_rs::server::pv::MonitorEvent) -> Option<T> + Send>;

/// A mailbox PV's transform, of the read its subscription makes at delivery.
type DeliveredMap<T> =
    Box<dyn FnMut(epics_base_rs::server::snapshot::Snapshot) -> Option<T> + Send>;

enum UpstreamSub<T> {
    Db(
        epics_base_rs::server::database::db_access::DbSubscription,
        UpstreamMap<T>,
    ),
    /// Read through `PvSubscription::recv_snapshot`, which reads the PV's
    /// metadata at delivery as `dbGet` does; the event carries none.
    Pv(epics_base_rs::server::pv::PvSubscription, DeliveredMap<T>),
}

/// `epics-base-rs`'s event queue defines its own `TryRecvError` mirror
/// (`event_queue.rs:527-535`) rather than depending on tokio's in a
/// signature. The orphan rule forbids a `From` impl here — both types are
/// foreign — so the two-variant mapping is spelled once, at the single seam
/// where an upstream subscription feeds a [`MonitorStream`].
fn from_queue_err(e: epics_base_rs::server::event_queue::TryRecvError) -> TryRecvError {
    match e {
        epics_base_rs::server::event_queue::TryRecvError::Empty => TryRecvError::Empty,
        epics_base_rs::server::event_queue::TryRecvError::Disconnected => {
            TryRecvError::Disconnected
        }
    }
}

impl<T> UpstreamMonitor<T> {
    /// Serve a PVA monitor straight off a record subscription.
    pub fn from_db(
        sub: epics_base_rs::server::database::db_access::DbSubscription,
        map: impl FnMut(epics_base_rs::server::pv::MonitorEvent) -> Option<T> + Send + 'static,
    ) -> Self {
        Self {
            upstream: UpstreamSub::Db(sub, Box::new(map)),
            seed: None,
            left: None,
            sealed: Default::default(),
        }
    }

    /// Serve a PVA monitor straight off a `ProcessVariable` subscription.
    pub fn from_pv(
        sub: epics_base_rs::server::pv::PvSubscription,
        map: impl FnMut(epics_base_rs::server::snapshot::Snapshot) -> Option<T> + Send + 'static,
    ) -> Self {
        Self {
            upstream: UpstreamSub::Pv(sub, Box::new(map)),
            seed: None,
            left: None,
            sealed: Default::default(),
        }
    }

    /// Deliver `value` once, before any subscription event.
    pub fn with_seed(mut self, value: T) -> Self {
        self.seed = Some(value);
        self
    }

    /// The seed still to hand out and the events queued behind it.
    fn held(&self) -> usize {
        let queued = self.queued();
        usize::from(self.seed.is_some()) + self.left.map_or(queued, |left| left.min(queued))
    }

    fn queued(&self) -> usize {
        match &self.upstream {
            UpstreamSub::Db(s, _) => s.npend(),
            UpstreamSub::Pv(s, _) => s.npend(),
        }
    }

    /// Hand out what is queued now and then end. The subscription goes on
    /// queueing until it is dropped.
    fn close(&mut self) {
        if self.left.is_none() {
            self.left = Some(self.queued());
        }
    }

    /// Count off the next event; `false` when a closed subscription has none
    /// left.
    fn next_is_due(&mut self) -> bool {
        match &mut self.left {
            Some(0) => false,
            Some(left) => {
                *left -= 1;
                true
            }
            None => true,
        }
    }

    async fn recv(&mut self) -> Option<T> {
        if let Some(v) = self.seed.take() {
            return Some(v);
        }
        while self.next_is_due() {
            let mapped = match &mut self.upstream {
                UpstreamSub::Db(s, map) => s.recv_event().await.map(map),
                UpstreamSub::Pv(s, map) => s.recv_snapshot().await.map(map),
            };
            match mapped {
                Some(Some(v)) => return Some(v),
                Some(None) => {}
                None => break,
            }
        }
        if self.sealed.is_set() {
            return std::future::pending().await;
        }
        None
    }

    fn try_recv(&mut self) -> Result<T, TryRecvError> {
        if let Some(v) = self.seed.take() {
            return Ok(v);
        }
        while self.next_is_due() {
            let mapped = match &mut self.upstream {
                UpstreamSub::Db(s, map) => s.try_recv_event().map(map),
                UpstreamSub::Pv(s, map) => s.try_recv_snapshot().map(map),
            };
            match mapped.map_err(from_queue_err) {
                Ok(Some(v)) => return Ok(v),
                Ok(None) => {}
                Err(TryRecvError::Empty) => return Err(TryRecvError::Empty),
                Err(TryRecvError::Disconnected) => break,
            }
        }
        Err(match self.sealed.is_set() {
            true => TryRecvError::Empty,
            false => TryRecvError::Disconnected,
        })
    }
}

#[derive(Debug, Clone)]
pub struct RawMonitorEvent {
    /// Body of the MONITOR DATA frame: `changed | value | overrun`.
    /// Refcounted via `bytes::Bytes` so fan-out across N
    /// downstream subscribers is N atomic increments, no copies.
    pub body_bytes: bytes::Bytes,
    /// Byte order the producer encoded with. `Little` is the
    /// default for both pva-rs and pvxs; only relevant when the
    /// server's downstream connection negotiated `Big`.
    pub byte_order: crate::proto::ByteOrder,
    /// when `true`, this event signals an upstream
    /// descriptor change. `body_bytes` is meaningless (and may be
    /// empty); the downstream wire layer must NOT forward it under
    /// the original MONITOR INIT descriptor. The downstream
    /// dispatch path emits `MONITOR FINISH` instead so the client
    /// can reopen with the new descriptor. pvxs treats reconnect /
    /// type-change as a subscription boundary (pvxs/ioc/pvalink_channel.cpp:
    /// 342-351 `onTypeChange()`); the gateway mirrors that here.
    pub type_changed: bool,
    /// [`MonitorUpdate::rights_changed`]: a rights-change marker, whose
    /// `body_bytes` are meaningless.
    pub rights_changed: bool,
    /// The introspection `body_bytes` is encoded against; `None` on a
    /// boundary. A full monitor queue merges the next body into this one by
    /// it, as pvxs assigns the newer value into its queue's tail
    /// (`servermon.cpp:283-286`).
    pub intro: Option<Arc<FieldDesc>>,
}

impl RawMonitorEvent {
    /// A rights-change marker ([`Self::rights_changed`]).
    pub fn rights_change() -> Self {
        Self {
            body_bytes: bytes::Bytes::new(),
            byte_order: crate::proto::ByteOrder::Little,
            type_changed: false,
            rights_changed: true,
            intro: None,
        }
    }
}

impl crate::server_native::shared_pv::SquashTail for RawMonitorEvent {
    /// `monitor_squash::squash_monitor_bodies`: the changed
    /// sets union and the newer value wins on a leaf both marked. A body that
    /// does not merge, malformed or with no introspection to read it by,
    /// leaves the newer one verbatim, so the downstream's malformed-raw
    /// policy still applies to it rather than to a frame made out of it.
    fn squash(&mut self, newer: Self) {
        use crate::pvdata::monitor_squash::{MonitorBody, Squashed, squash_monitor_bodies};
        if self.type_changed {
            return;
        }
        let merged = match newer.intro.as_ref().or(self.intro.as_ref()) {
            Some(intro) => squash_monitor_bodies(
                intro,
                MonitorBody {
                    bytes: &self.body_bytes,
                    order: self.byte_order,
                },
                MonitorBody {
                    bytes: &newer.body_bytes,
                    order: newer.byte_order,
                },
                newer.byte_order,
            ),
            None => Err("no introspection".into()),
        };
        *self = match merged {
            Ok(Squashed::Newer) => newer,
            Ok(Squashed::Body(body)) => RawMonitorEvent {
                body_bytes: crate::peer_buf::into_exact_bytes(body),
                ..newer
            },
            Err(reason) => {
                tracing::debug!(%reason, "raw monitor squash fell back to last-wins");
                newer
            }
        };
    }

    fn is_terminal(&self) -> bool {
        self.type_changed
    }

    fn is_rights_change(&self) -> bool {
        self.rights_changed
    }

    fn queued_bytes(&self) -> usize {
        size_of_val(self) + self.body_bytes.len()
    }
}

/// The single MONITOR seeding contract for [`ChannelSource`]. A
/// `subscribe_seeded` / `subscribe_raw_seeded` call returns exactly one
/// connect-time seed (`initial`) alongside the post-seed `updates`
/// stream. The server emits `initial` (if `Some`) as the MONITOR START
/// frame and then drains `updates`; it performs **no** independent
/// `get_value` seed, so a source cannot double-seed (the defect
/// [`ChannelSource::subscribe_seeded`] closes).
///
/// `updates` MUST carry only events that occur *after* the `initial`
/// snapshot. For sources whose initial value must be captured
/// atomically with subscriber registration (the PVA gateway shares one
/// upstream monitor and reads its cached `snapshot`), the seed is taken
/// inside the same critical section as the subscribe, which is why the
/// seed travels back with the stream rather than via a separate
/// `get_value` call the server would issue out of band.
///
/// `initial` is a decoded [`SourceRead`] even on the raw fast path: the
/// server always encodes the first frame through the regular encode
/// path (raw bodies may not be cached yet at START — see the raw seed
/// note in the server monitor task), so the seed value type is uniform
/// across cooked and raw subscriptions.
pub struct SubscriptionSeed<T> {
    /// The connect-time value to emit as the MONITOR START frame, or
    /// `None` when the source has no current value yet (e.g. an
    /// unopened `SharedPV` or a gateway entry awaiting its first
    /// upstream event) — the server then emits nothing until the first
    /// `updates` item.
    pub initial: Option<SourceRead>,
    /// Post-seed update stream. By contract this MUST NOT repeat
    /// `initial`.
    pub updates: MonitorStream<T>,
    /// Optional per-op MONITOR START/STOP gate. When the source backs
    /// this op with real upstream subscriptions it can no longer serve
    /// while the client has the monitor *stopped* (QSRV's per-record
    /// `DbSubscription`s), it returns a [`MonitorGate`] here. The wire
    /// layer drives it on this op's Executing↔Idle edge (the same edge
    /// that fires [`ChannelSource::notify_monitor_start`]) so the source
    /// disables those subscriptions on STOP/PAUSE and re-enables on
    /// START/RESUME — pvxs `MonitorControlOp::onStart` ⇒ `db_event_enable`
    /// / `db_event_disable` parity (`singlesource.cpp:151`). `None` (the
    /// default for sources that own no suspendable upstream — direct
    /// records, the fanout gateway) leaves the stream ungated.
    pub on_start: Option<MonitorGate>,
    /// How the subscription learns of a change to the source's access
    /// rights.
    pub rights: RightsChanges,
    /// Who answers whether the client may still read this subscription. A
    /// monitor is judged by what it was opened on, carried by the
    /// subscription itself, not looked up by name: a source that can put
    /// something else under a name while monitors of it are open returns a
    /// [`ReadJudge`] here. `None`: the name says it, and the server asks
    /// [`ChannelSource::revalidate_read`].
    pub judge: Option<ReadJudge>,
}

impl<T> SubscriptionSeed<T> {
    /// The seed of `updates`, a subscription registered before `read` was
    /// taken. A post it already holds is one `read` saw or a newer one, so
    /// each is folded into the seed and none may follow it. One that `fold`
    /// hands back is the end of the stream. Without a `read` the posts stay
    /// queued: none of them passed its access check.
    pub(crate) fn read_after(
        mut updates: MonitorStream<T>,
        read: Option<SourceRead>,
        fold: impl Fn(&mut SourceRead, T) -> Option<T>,
    ) -> Self {
        let mut initial = read;
        if let Some(seed) = &mut initial {
            for _ in 0..updates.queued() {
                let Ok(update) = updates.try_recv() else {
                    break;
                };
                if let Some(last) = fold(seed, update) {
                    let (tx, rx) = mpsc::channel(1);
                    let _ = tx.try_send(last);
                    (initial, updates) = (None, MonitorStream::Channel(rx));
                    break;
                }
            }
        }
        Self {
            initial,
            updates,
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }
    }
}

/// A source's answer to a MONITOR's subscription open
/// ([`ChannelSource::subscribe_seeded`]), which the op's INIT reply carries.
pub type MonitorOpen<T> = Result<Option<SubscriptionSeed<T>>, OpError>;

/// How a subscription learns that its source's access rights changed
/// ([`AccessGate::acl_version`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RightsChanges {
    /// The server re-checks read access as it takes an update, once the
    /// gate's version has moved, whenever the update was posted.
    Polled,
    /// The stream carries a marker ([`MonitorUpdate::rights_change`],
    /// [`RawMonitorEvent::rights_change`]) in its place among the posts for
    /// every change made after the subscription registered.
    /// `stale_check`: the [`AccessChecked`] the source was handed is no
    /// longer current ([`AccessChecked::is_current`]) once the subscription
    /// registered, so read access is checked again before the seed.
    InStream { stale_check: bool },
}

/// Per-op MONITOR START/STOP gate carried on a [`SubscriptionSeed`]. Wraps
/// a type-erased async setter the source supplies (e.g. QSRV toggling its
/// value+PROPERTY `DbSubscription`s); the wire layer's per-op edge owner
/// invokes [`Self::set_active`] with `true` on START/RESUME and `false` on
/// STOP/PAUSE. The setter is boxed (not a concrete handle) so this crate
/// stays free of any backend/record dependency.
#[derive(Clone)]
pub struct MonitorGate {
    set: Arc<
        dyn Fn(bool) -> std::pin::Pin<Box<dyn std::future::Future<Output = ()> + Send>>
            + Send
            + Sync,
    >,
}

impl MonitorGate {
    /// Build a gate from an async setter. `set(true)` resumes / `set(false)`
    /// suspends the source's backing event flow for this op.
    pub fn new<F, Fut>(set: F) -> Self
    where
        F: Fn(bool) -> Fut + Send + Sync + 'static,
        Fut: std::future::Future<Output = ()> + Send + 'static,
    {
        Self {
            set: Arc::new(move |active| Box::pin(set(active))),
        }
    }

    /// Drive the gate: `active == true` resumes, `false` suspends.
    pub async fn set_active(&self, active: bool) {
        (self.set)(active).await
    }
}

impl std::fmt::Debug for MonitorGate {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MonitorGate").finish_non_exhaustive()
    }
}

/// A subscription's own answer to whether its client may read it now, asked
/// instead of [`ChannelSource::revalidate_read`]. See
/// [`SubscriptionSeed::judge`].
///
/// A source that wraps another and refuses reads by a rule of its own that
/// can change asks both in the judge it passes on.
#[derive(Clone)]
pub struct ReadJudge {
    allows: Arc<
        dyn Fn() -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send>> + Send + Sync,
    >,
}

impl ReadJudge {
    pub fn new<F, Fut>(allows: F) -> Self
    where
        F: Fn() -> Fut + Send + Sync + 'static,
        Fut: std::future::Future<Output = bool> + Send + 'static,
    {
        Self {
            allows: Arc::new(move || Box::pin(allows())),
        }
    }

    pub async fn allows(&self) -> bool {
        (self.allows)().await
    }
}

impl std::fmt::Debug for ReadJudge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ReadJudge").finish_non_exhaustive()
    }
}

/// Type-erased handle so the server runtime can hold heterogeneous sources
/// without monomorphising every async path. Most callers pass an
/// `Arc<MySource>` directly; this is mainly for the runtime internals.
pub type DynSource = Arc<dyn ChannelSourceObj>;

/// Who serves a channel, as [`ChannelSource::resolve_owner`] answers it.
#[derive(Clone)]
pub enum ChannelOwner {
    /// The source that was asked.
    Itself,
    /// A source behind the one that was asked.
    Source(DynSource),
}

impl ChannelOwner {
    /// The owning source, where `asked` gave this answer.
    pub fn of(self, asked: DynSource) -> DynSource {
        match self {
            Self::Itself => asked,
            Self::Source(owner) => owner,
        }
    }
}

/// One `(order, name)` entry of pvxs's `Server` source map and the source
/// added under it.
#[derive(Clone)]
pub struct RegistryEntry {
    pub name: String,
    pub order: i32,
    pub source: DynSource,
}

/// What a source's [`ChannelSource::show`] prints: a word, then one name per
/// line. pvxs keeps the names in a `std::set`, so the report sorts them.
pub struct SourceShow {
    pub kind: &'static str,
    pub names: Vec<RecordName>,
    /// The base `Source::show` indents its names once more than the IOC and
    /// static sources' own `show` do (`src/server.cpp:841`).
    pub nested: bool,
}

/// Ask source `T` one thing, containing a panic in it: `None` is a source that
/// gave no answer.
///
/// INVARIANT: a panic out of user source code MUST NOT reach the server, which
/// serves other sources and other channels beside this one. It answers as the
/// source that says no: it does not claim the name, has no such channel, type
/// or registry. pvxs lets a throw from `onSubscribe`, `onStart`, `onCancel` or
/// `onClose` reach `ConnBase::bevRead`, which `reset()`s the circuit under
/// every other channel on it, or escape `ServerOp::cleanup` short of `Dead`,
/// which `~ServerOp` asserts on (pvxs `cfcdff4`, `serverchan.cpp` /
/// `serverconn.cpp` / `servermon.cpp`). Here two of the notifications run
/// inside a `Drop`, where an unwind aborts the process or loses every remaining
/// channel's close.
///
/// OWNER: this function and [`contained_future`], reached only through the
/// [`ChannelSourceObj`] forwarders below and
/// [`SearchContext::ask_again`](crate::server_native::SearchContext::ask_again). The
/// server holds every source as [`DynSource`], so that vtable and the futures
/// a source gives `ask_again` are the only ways into user code, and no caller
/// contains these itself. The methods an operation runs (its access check, its
/// open, read, write, call and subscription) are not contained there: their
/// panic is that operation's error, which `catch_handler_panic` makes of it.
fn contained<T: ?Sized, R>(what: &'static str, name: &[u8], f: impl FnOnce() -> R) -> Option<R> {
    epics_base_rs::runtime::background::facility::contain(std::panic::AssertUnwindSafe(f))
        .inspect_err(|_| PANICS.report(std::any::type_name::<T>(), what, name))
        .ok()
}

/// [`contained`] for a question the source answers with a future: `fut` makes
/// the source's future as well as polling it, since a method may panic before
/// it returns one.
pub(super) fn contained_future<'a, T: ?Sized, R: Default>(
    what: &'static str,
    name: &'a [u8],
    fut: impl std::future::Future<Output = R> + Send + 'a,
) -> impl std::future::Future<Output = R> + Send + 'a {
    epics_base_rs::runtime::background::facility::contain_future(std::panic::AssertUnwindSafe(fut))
        .map(move |answer| {
            answer
                .inspect_err(|_| PANICS.report(std::any::type_name::<T>(), what, name))
                .unwrap_or_default()
        })
}

static PANICS: std::sync::LazyLock<PanicLog> = std::sync::LazyLock::new(PanicLog::default);

/// What a source panicking in one method has logged. A client repeats a SEARCH
/// many times a second, so a method that panics each time logs one line per
/// [`Self::EVERY`], with the count it left out.
#[derive(Default)]
struct PanicLog {
    /// Per source type and method, so no larger than the program.
    seen: parking_lot::Mutex<
        std::collections::HashMap<(&'static str, &'static str), (std::time::Instant, u64)>,
    >,
}

impl PanicLog {
    const EVERY: std::time::Duration = std::time::Duration::from_secs(10);

    /// How many panics of `source` in `what` have gone unlogged, when the one
    /// at `now` is to be logged.
    fn admit(
        &self,
        source: &'static str,
        what: &'static str,
        now: std::time::Instant,
    ) -> Option<u64> {
        let mut seen = self.seen.lock();
        let Some((last, unlogged)) = seen.get_mut(&(source, what)) else {
            seen.insert((source, what), (now, 0));
            return Some(0);
        };
        if now.duration_since(*last) < Self::EVERY {
            *unlogged += 1;
            return None;
        }
        *last = now;
        Some(std::mem::take(unlogged))
    }

    fn report(&self, source: &'static str, what: &'static str, name: &[u8]) {
        if let Some(unlogged) = self.admit(source, what, std::time::Instant::now()) {
            tracing::error!(
                source,
                pv = %String::from_utf8_lossy(name),
                unlogged,
                "source panicked in {what}; the server goes on without its answer"
            );
        }
    }
}

/// Object-safe variant of [`ChannelSource`]. Auto-implemented via blanket
/// for any `T: ChannelSource`.
pub trait ChannelSourceObj: Send + Sync {
    fn list_pvs(&self) -> Vec<RecordName>;
    fn has_pv<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>>;
    /// Dyn forwarder for [`ChannelSource::searchable`].
    fn searchable<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>>;
    /// Dyn forwarder for [`ChannelSource::searchable_from`].
    fn searchable_from<'a>(
        &'a self,
        name: &'a [u8],
        requester: SocketAddr,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>>;
    fn claims(&self, name: &[u8], search: &crate::server_native::SearchContext<'_>) -> bool;
    fn get_introspection<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>>;
    /// dyn forwarder for credential-aware existence.
    fn has_pv_checked<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>>;
    /// dyn forwarder for credential-aware introspection.
    fn get_introspection_checked<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>>;
    /// dyn forwarder for the parking introspection wait.
    fn await_introspection<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>>;
    /// dyn forwarder for CREATE_CHANNEL owner resolution.
    fn resolve_owner<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<ChannelOwner>> + Send + 'a>>;
    /// dyn forwarder for the channel's source-supplied report info.
    fn channel_report_info<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<String>> + Send + 'a>>;
    fn get_value<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<PvField>> + Send + 'a>>;
    /// Type-state-gated GET. Dyn forwarder.
    fn get_value_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<PvField>> + Send + 'a>>;
    /// The framed read handoff (value + assigned leaves). Dyn forwarder.
    fn read_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<SourceRead>> + Send + 'a>>;
    fn read_flat_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FlatRead>> + Send + 'a>> {
        Box::pin(async move { self.read_checked(checked, ctx).await.map(FlatRead::Tree) })
    }
    fn try_read_flat_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<FlatRead, OpError>> + Send + 'a>>;
    /// Per-source access gate. Dyn forwarder.
    fn access_gate(&self) -> &AccessGate;
    /// Source-registry beacon-change counter. Dyn forwarder.
    fn beacon_change(&self) -> u64;
    /// Registry entries for `pvxsr`. Dyn forwarder.
    fn registry_entries(&self) -> Option<Vec<RegistryEntry>>;
    /// Dyn forwarder for [`ChannelSource::show`].
    fn show(&self) -> SourceShow;
    /// Monitor reload revalidation owner.
    fn revalidate_read<'a>(
        &'a self,
        pv_name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<AccessChecked>> + Send + 'a>>;
    fn put_value<'a>(
        &'a self,
        name: &'a [u8],
        value: PvField,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>;
    /// Dyn forwarder for type-state PUT.
    fn put_value_checked<'a>(
        &'a self,
        checked: AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>;
    /// Dyn forwarder for type-state atomic BitSet-delta PUT.
    fn put_delta_checked<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>;
    /// Dyn forwarder for [`ChannelSource::start_put_delta_checked`].
    fn start_put_delta_checked<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = PutStarted> + Send + 'a>>;
    /// Dyn forwarder for [`ChannelSource::open_put`].
    fn open_put<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<
            dyn std::future::Future<Output = Result<Option<Box<dyn PutSink>>, OpError>> + Send + 'a,
        >,
    >;
    fn is_writable<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>>;
    /// Dyn forwarder for the MONITOR INIT pvRequest check
    /// ([`ChannelSource::check_monitor_request`]).
    fn check_monitor_request<'a>(
        &'a self,
        checked: &'a AccessChecked,
        ctx: &'a ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>;
    fn subscribe<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    >;
    /// Dyn forwarder for type-state MONITOR.
    fn subscribe_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    >;
    fn subscribe_raw<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    >;
    /// Dyn forwarder for type-state raw MONITOR.
    fn subscribe_raw_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    >;
    /// dyn forwarder for MONITOR with event-affecting options
    /// (decoded `PvField` form; the stable entry point retained for API
    /// compatibility).
    fn subscribe_checked_opts<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    >;
    /// dyn forwarder for the cooked (`MonitorUpdate`) MONITOR
    /// with event-affecting options. The server's monitor dispatch uses this.
    fn subscribe_checked_opts_marked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<MonitorUpdate>>> + Send + 'a>,
    >;
    /// dyn forwarder for raw MONITOR with event-affecting options.
    fn subscribe_raw_checked_opts<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    >;
    /// dyn forwarder for the single-seed cooked MONITOR. The server's
    /// monitor INIT uses this.
    fn subscribe_seeded<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = MonitorOpen<MonitorUpdate>> + Send + 'a>>;
    /// dyn forwarder for the single-seed raw MONITOR fast path.
    fn subscribe_raw_seeded<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = MonitorOpen<RawMonitorEvent>> + Send + 'a>,
    >;
    fn rpc<'a>(
        &'a self,
        name: &'a [u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<RpcReply, OpError>> + Send + 'a>>;
    /// Dyn forwarder for type-state RPC.
    fn rpc_checked<'a>(
        &'a self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<RpcReply, OpError>> + Send + 'a>>;
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent);
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool);
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl);
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl);
    fn notify_channel_operation(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl);
    fn set_channel_invalidator(&self, invalidator: ChannelInvalidator);
    fn monitor_watermarks<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<(usize, usize)>> + Send + 'a>>;
}

impl<T: ChannelSource + 'static> ChannelSourceObj for T {
    fn list_pvs(&self) -> Vec<RecordName> {
        contained::<T, _>("list_pvs", b"", || <Self as ChannelSource>::list_pvs(self))
            .unwrap_or_default()
    }
    fn has_pv<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>> {
        Box::pin(contained_future::<T, _>("has_pv", name, async move {
            <Self as ChannelSource>::has_pv(self, name).await
        }))
    }
    fn searchable<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>> {
        Box::pin(contained_future::<T, _>("searchable", name, async move {
            <Self as ChannelSource>::searchable(self, name).await
        }))
    }
    fn searchable_from<'a>(
        &'a self,
        name: &'a [u8],
        requester: SocketAddr,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "searchable_from",
            name,
            async move { <Self as ChannelSource>::searchable_from(self, name, requester).await },
        ))
    }
    fn claims(&self, name: &[u8], search: &crate::server_native::SearchContext<'_>) -> bool {
        contained::<T, _>("claims", name, || {
            <Self as ChannelSource>::claims(self, name, search)
        })
        .unwrap_or_default()
    }
    fn get_introspection<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "get_introspection",
            name,
            async move { <Self as ChannelSource>::get_introspection(self, name).await },
        ))
    }
    fn has_pv_checked<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "has_pv_checked",
            name,
            async move { <Self as ChannelSource>::has_pv_checked(self, name, ctx).await },
        ))
    }
    fn get_introspection_checked<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "get_introspection_checked",
            name,
            async move { <Self as ChannelSource>::get_introspection_checked(self, name, ctx).await },
        ))
    }
    fn await_introspection<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FieldDesc>> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "await_introspection",
            name,
            async move { <Self as ChannelSource>::await_introspection(self, name, ctx).await },
        ))
    }
    fn resolve_owner<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<ChannelOwner>> + Send + 'a>>
    {
        Box::pin(contained_future::<T, _>(
            "resolve_owner",
            name,
            async move { <Self as ChannelSource>::resolve_owner(self, name, ctx).await },
        ))
    }
    fn channel_report_info<'a>(
        &'a self,
        name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<String>> + Send + 'a>> {
        Box::pin(contained_future::<T, _>(
            "channel_report_info",
            name,
            async move { <Self as ChannelSource>::channel_report_info(self, name, ctx).await },
        ))
    }
    fn get_value<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<PvField>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::get_value(self, name))
    }
    fn get_value_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<PvField>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::get_value_checked(
            self, checked, ctx,
        ))
    }
    fn read_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<SourceRead>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::read_checked(self, checked, ctx))
    }
    fn read_flat_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<FlatRead>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::read_flat_checked(
            self, checked, ctx,
        ))
    }
    fn try_read_flat_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<FlatRead, OpError>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::try_read_flat_checked(
            self, checked, ctx,
        ))
    }
    fn access_gate(&self) -> &AccessGate {
        <Self as ChannelSource>::access(self)
    }
    fn beacon_change(&self) -> u64 {
        contained::<T, _>("beacon_change", b"", || {
            <Self as ChannelSource>::beacon_change(self)
        })
        .unwrap_or_default()
    }
    fn registry_entries(&self) -> Option<Vec<RegistryEntry>> {
        contained::<T, _>("registry_entries", b"", || {
            <Self as ChannelSource>::registry_entries(self)
        })
        .flatten()
    }
    fn show(&self) -> SourceShow {
        contained::<T, _>("show", b"", || <Self as ChannelSource>::show(self)).unwrap_or(
            SourceShow {
                kind: "Source",
                names: Vec::new(),
                nested: true,
            },
        )
    }
    fn revalidate_read<'a>(
        &'a self,
        pv_name: &'a [u8],
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<AccessChecked>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::revalidate_read(self, pv_name, ctx))
    }
    fn put_value<'a>(
        &'a self,
        name: &'a [u8],
        value: PvField,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::put_value(self, name, value))
    }
    fn put_value_checked<'a>(
        &'a self,
        checked: AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::put_value_checked(
            self, checked, value, ctx,
        ))
    }
    fn put_delta_checked<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::put_delta_checked(
            self, checked, desc, changed, delta, ctx,
        ))
    }
    fn start_put_delta_checked<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: crate::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = PutStarted> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::start_put_delta_checked(
            self, checked, desc, changed, delta, ctx,
        ))
    }
    fn open_put<'a>(
        &'a self,
        checked: AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<
            dyn std::future::Future<Output = Result<Option<Box<dyn PutSink>>, OpError>> + Send + 'a,
        >,
    > {
        Box::pin(<Self as ChannelSource>::open_put(self, checked, desc, ctx))
    }
    fn is_writable<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = bool> + Send + 'a>> {
        Box::pin(contained_future::<T, _>("is_writable", name, async move {
            <Self as ChannelSource>::is_writable(self, name).await
        }))
    }
    fn check_monitor_request<'a>(
        &'a self,
        checked: &'a AccessChecked,
        ctx: &'a ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(<Self as ChannelSource>::check_monitor_request(
            self, checked, ctx,
        ))
    }
    fn subscribe<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe(self, name))
    }
    fn subscribe_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_checked(
            self, checked, ctx,
        ))
    }
    fn subscribe_raw<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_raw(self, name))
    }
    fn subscribe_raw_checked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_raw_checked(
            self, checked, ctx,
        ))
    }
    fn subscribe_checked_opts<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<PvField>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_checked_opts(
            self, checked, ctx, opts,
        ))
    }
    fn subscribe_checked_opts_marked<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<MonitorUpdate>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_checked_opts_marked(
            self, checked, ctx, opts,
        ))
    }
    fn subscribe_raw_checked_opts<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = Option<MonitorStream<RawMonitorEvent>>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_raw_checked_opts(
            self, checked, ctx, opts,
        ))
    }
    fn subscribe_seeded<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = MonitorOpen<MonitorUpdate>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::subscribe_seeded(
            self, checked, ctx, opts,
        ))
    }
    fn subscribe_raw_seeded<'a>(
        &'a self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> std::pin::Pin<
        Box<dyn std::future::Future<Output = MonitorOpen<RawMonitorEvent>> + Send + 'a>,
    > {
        Box::pin(<Self as ChannelSource>::subscribe_raw_seeded(
            self, checked, ctx, opts,
        ))
    }
    fn rpc<'a>(
        &'a self,
        name: &'a [u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<RpcReply, OpError>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::rpc(
            self,
            name,
            request_desc,
            request_value,
        ))
    }
    fn rpc_checked<'a>(
        &'a self,
        checked: AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<RpcReply, OpError>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::rpc_checked(
            self,
            checked,
            request_desc,
            request_value,
            ctx,
        ))
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        contained::<T, _>("notify_watermark", name, || {
            <Self as ChannelSource>::notify_watermark(self, name, ctx, ev)
        });
    }
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        contained::<T, _>("notify_monitor_start", name, || {
            <Self as ChannelSource>::notify_monitor_start(self, name, ctx, start)
        });
    }
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        contained::<T, _>("notify_channel_open", name, || {
            <Self as ChannelSource>::notify_channel_open(self, name, ctx, channel)
        });
    }
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        contained::<T, _>("notify_channel_close", name, || {
            <Self as ChannelSource>::notify_channel_close(self, name, ctx, channel)
        });
    }
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &ChannelControl,
    ) {
        contained::<T, _>("notify_channel_operation", name, || {
            <Self as ChannelSource>::notify_channel_operation(self, name, ctx, channel)
        });
    }
    fn set_channel_invalidator(&self, invalidator: ChannelInvalidator) {
        contained::<T, _>("set_channel_invalidator", b"", || {
            <Self as ChannelSource>::set_channel_invalidator(self, invalidator)
        });
    }
    fn monitor_watermarks<'a>(
        &'a self,
        name: &'a [u8],
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Option<(usize, usize)>> + Send + 'a>>
    {
        Box::pin(<Self as ChannelSource>::monitor_watermarks(self, name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server_native::shared_pv::{MonitorRing, SquashTail};

    /// A close its connection never takes is freed with the queue it is in,
    /// so it must not hold that queue open.
    #[test]
    fn a_queued_close_does_not_hold_its_queue_open() {
        use mpsc::error::TryRecvError::Disconnected;

        for close in [ChannelControl::close, ChannelControl::close_when_answered] {
            let (tx, mut rx) = mpsc::unbounded_channel();
            let channel = ChannelControl::new(1, tx.clone());
            close(&channel);
            let queued = rx.try_recv().expect("the close");
            assert!(queued == channel);
            drop((channel, tx));
            assert_eq!(rx.try_recv().err(), Some(Disconnected));
        }
    }

    /// Closing a stream fed by a subscription keeps the seed and what was
    /// queued, and takes nothing posted after it.
    #[epics_macros_rs::epics_test]
    async fn a_closed_upstream_ends_after_what_it_held() {
        use epics_base_rs::server::pv::{ProcessVariable, PvSubscription};
        use epics_base_rs::types::EpicsValue;
        for queued in [false, true] {
            let pv = Arc::new(ProcessVariable::new("dut", EpicsValue::Long(0)));
            let sub = PvSubscription::subscribe(pv.clone()).await.expect("sub");
            let mut stream = MonitorStream::Upstream(
                UpstreamMonitor::from_pv(sub, |snap| match snap.value {
                    EpicsValue::Long(v) => Some(v),
                    _ => None,
                })
                .with_seed(-1),
            );
            if queued {
                pv.set(EpicsValue::Long(1))
                    .expect("a value of the PV's type");
            }
            stream.close();
            pv.set(EpicsValue::Long(2))
                .expect("a value of the PV's type");
            let mut got = Vec::new();
            while let Some(v) = stream.recv().await {
                got.push(v);
            }
            assert_eq!(got, if queued { vec![-1, 1] } else { vec![-1] });
        }
    }

    /// Boundary, one case per lifecycle callback: every synchronous
    /// notification a source can override is contained at the
    /// [`ChannelSourceObj`] forwarder, so a panicking one returns normally to
    /// the connection state machine and the *next* notification still runs.
    ///
    /// Stated per callback rather than per scenario because the containment is
    /// what makes the four call sites in `server_native` safe without any of
    /// them knowing: a fifth callback added to the trait without a wrapper here
    /// is the regression this catches.
    #[test]
    fn a_panicking_lifecycle_callback_never_reaches_the_connection() {
        #[derive(Default)]
        struct PanickyLifecycle {
            /// Which callbacks were entered, in order — proof the panic came
            /// from user code and not from the harness.
            seen: Mutex<Vec<&'static str>>,
        }
        impl ChannelSource for PanickyLifecycle {
            fn list_pvs(&self) -> Vec<RecordName> {
                Vec::new()
            }
            async fn has_pv(&self, _n: &[u8]) -> bool {
                false
            }
            async fn get_introspection(&self, _n: &[u8]) -> Option<FieldDesc> {
                None
            }
            async fn get_value(&self, _n: &[u8]) -> Option<PvField> {
                None
            }
            async fn put_value(&self, _n: &[u8], _v: PvField) -> Result<(), OpError> {
                Ok(())
            }
            async fn is_writable(&self, _n: &[u8]) -> bool {
                false
            }
            async fn subscribe(&self, _n: &[u8]) -> Option<MonitorStream<PvField>> {
                None
            }
            fn notify_watermark(&self, _n: &[u8], _c: &ChannelContext, _e: WatermarkEvent) {
                self.seen.lock().expect("seen").push("notify_watermark");
                panic!("notify_watermark");
            }
            fn notify_monitor_start(&self, _n: &[u8], _c: &ChannelContext, _s: bool) {
                self.seen.lock().expect("seen").push("notify_monitor_start");
                panic!("notify_monitor_start");
            }
            fn notify_channel_open(&self, _n: &[u8], _c: &ChannelContext, _ch: &ChannelControl) {
                self.seen.lock().expect("seen").push("notify_channel_open");
                panic!("notify_channel_open");
            }
            fn notify_channel_close(&self, _n: &[u8], _c: &ChannelContext, _ch: &ChannelControl) {
                self.seen.lock().expect("seen").push("notify_channel_close");
                panic!("notify_channel_close");
            }
            fn notify_channel_operation(
                &self,
                _n: &[u8],
                _c: &ChannelContext,
                _ch: &ChannelControl,
            ) {
                self.seen
                    .lock()
                    .expect("seen")
                    .push("notify_channel_operation");
                panic!("notify_channel_operation");
            }
        }

        let src = Arc::new(PanickyLifecycle::default());
        let dyn_src: DynSource = src.clone();
        let ctx = ChannelContext {
            peer: "127.0.0.1:5075".parse().expect("peer"),
            creds: Arc::new(crate::server_native::config::ClientCredentials {
                account: Default::default(),
                method: "anonymous".into(),
                host: String::new(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        };

        let channel = ChannelControl::new(1, mpsc::unbounded_channel().0);
        // Each call must return; reaching the line after it IS the assertion.
        dyn_src.notify_channel_open(b"dut", &ctx, &channel);
        dyn_src.notify_channel_operation(b"dut", &ctx, &channel);
        dyn_src.notify_monitor_start(b"dut", &ctx, true);
        dyn_src.notify_watermark(
            b"dut",
            &ctx,
            WatermarkEvent {
                op_id: 1,
                seq: 1,
                kind: WatermarkKind::Pause,
            },
        );
        dyn_src.notify_channel_close(b"dut", &ctx, &channel);

        assert_eq!(
            *src.seen.lock().expect("seen"),
            vec![
                "notify_channel_open",
                "notify_channel_operation",
                "notify_monitor_start",
                "notify_watermark",
                "notify_channel_close",
            ],
            "every callback ran, and a panic in one did not skip the next"
        );
    }

    #[test]
    fn a_repeated_panic_logs_one_line_an_interval() {
        use epics_base_rs::runtime::time::deadline_after;
        let log = PanicLog::default();
        let start = std::time::Instant::now();
        let next = deadline_after(start, PanicLog::EVERY);
        let just = std::time::Duration::from_nanos(1);
        assert_eq!(log.admit("source", "claims", start), Some(0));
        assert_eq!(log.admit("source", "claims", start), None);
        assert_eq!(log.admit("source", "claims", next - just), None);
        assert_eq!(log.admit("source", "has_pv", start), Some(0));
        assert_eq!(log.admit("other", "claims", start), Some(0));

        assert_eq!(log.admit("source", "claims", next), Some(2));
        assert_eq!(log.admit("source", "claims", next), None);
        assert_eq!(
            log.admit("source", "claims", deadline_after(next, PanicLog::EVERY)),
            Some(1)
        );
    }

    /// A post of a two-field PV: its value, and the fields it marks.
    #[derive(Clone, Copy)]
    enum Post {
        Value((i32, i32), &'static [&'static str]),
        TypeChange,
    }

    fn pair_desc() -> FieldDesc {
        use crate::pvdata::ScalarType::Int;
        FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(Int)),
                ("b".into(), FieldDesc::Scalar(Int)),
            ]
            .into(),
        }
    }

    fn pair((a, b): (i32, i32)) -> PvField {
        let mut s = crate::pvdata::PvStructure::new("");
        for (name, v) in [("a", a), ("b", b)] {
            s.fields
                .push((name.into(), PvField::Scalar(ScalarValue::Int(v))));
        }
        PvField::Structure(s)
    }

    /// A source on the default `subscribe_seeded` / `subscribe_raw_seeded`,
    /// `posts` being what it posts while the seed read runs. It names its type
    /// only to a client, as a source with an access rule of its own may.
    struct PostsDuringRead {
        posts: Vec<Post>,
        read: Option<(i32, i32)>,
        decoded: Mutex<Option<mpsc::Sender<MonitorUpdate>>>,
        raw: Mutex<Option<mpsc::Sender<RawMonitorEvent>>>,
    }

    impl PostsDuringRead {
        fn post(&self, post: Post) {
            if let Some(tx) = &*self.decoded.lock().unwrap() {
                let update = match post {
                    Post::Value(v, paths) => MonitorUpdate {
                        value: pair(v).into(),
                        ..marked(0, paths)
                    },
                    Post::TypeChange => MonitorUpdate::type_change(),
                };
                tx.try_send(update).unwrap();
            }
            if let Some(tx) = &*self.raw.lock().unwrap() {
                tx.try_send(raw_event(post)).unwrap();
            }
        }
    }

    /// `post` as an upstream server's frame body, the marked fields only.
    fn raw_event(post: Post) -> RawMonitorEvent {
        let mut event = RawMonitorEvent {
            rights_changed: false,
            ..RawMonitorEvent::rights_change()
        };
        match post {
            Post::Value(v, marked) => {
                let marked: Vec<_> = marked.iter().map(|m| m.to_string()).collect();
                let desc = pair_desc();
                let changed = crate::pvdata::encode::marked_changed_bitset(&desc, &marked);
                let mut body = Vec::new();
                changed.write_into(event.byte_order, &mut body);
                crate::pvdata::encode::encode_pv_field_with_bitset(
                    &pair(v),
                    &desc,
                    &changed,
                    0,
                    event.byte_order,
                    &mut body,
                )
                .unwrap();
                crate::proto::BitSet::new().write_into(event.byte_order, &mut body);
                event.body_bytes = body.into();
            }
            Post::TypeChange => event.type_changed = true,
        }
        event
    }

    impl ChannelSource for PostsDuringRead {
        fn list_pvs(&self) -> Vec<RecordName> {
            Vec::new()
        }
        async fn has_pv(&self, _n: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _n: &[u8]) -> Option<FieldDesc> {
            None
        }
        async fn get_introspection_checked(
            &self,
            _n: &[u8],
            _ctx: ChannelContext,
        ) -> Option<FieldDesc> {
            Some(pair_desc())
        }
        async fn get_value(&self, _n: &[u8]) -> Option<PvField> {
            self.posts.iter().for_each(|p| self.post(*p));
            self.read.map(pair)
        }
        async fn put_value(&self, _n: &[u8], _v: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _n: &[u8]) -> bool {
            false
        }
        async fn subscribe(&self, _n: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn subscribe_checked_opts_marked(
            &self,
            _checked: AccessChecked,
            _ctx: ChannelContext,
            _opts: MonitorOptions,
        ) -> Option<MonitorStream<MonitorUpdate>> {
            let (tx, rx) = mpsc::channel(8);
            *self.decoded.lock().unwrap() = Some(tx);
            Some(rx.into())
        }
        async fn subscribe_raw(&self, _n: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
            let (tx, rx) = mpsc::channel(8);
            *self.raw.lock().unwrap() = Some(tx);
            Some(rx.into())
        }
    }

    /// The seed of a monitor opened on the default path, then every update
    /// queued behind it once the PV has posted `(9, 9)`: the value a client
    /// holds after each, or `None` for a type change.
    async fn opened(
        raw: bool,
        posts: &[Post],
        read: Option<(i32, i32)>,
    ) -> (Option<PvField>, Vec<Option<PvField>>) {
        let source = PostsDuringRead {
            posts: posts.to_vec(),
            read,
            decoded: Default::default(),
            raw: Default::default(),
        };
        let ctx = ChannelContext {
            peer: ([127, 0, 0, 1], 0).into(),
            creds: Arc::new(crate::server_native::config::ClientCredentials {
                account: Default::default(),
                method: "anonymous".into(),
                host: String::new(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        };
        let checked = source.access().check("dut", "", "", "anonymous", "").await;
        let last = Post::Value((9, 9), &["a", "b"]);
        let mut seen = Vec::new();
        if raw {
            let open =
                ChannelSource::subscribe_raw_seeded(&source, checked, ctx, Default::default());
            let mut seed = open.await.unwrap().unwrap();
            let ended = source.raw.lock().unwrap().as_ref().unwrap().is_closed();
            if !ended {
                source.post(last);
            }
            let initial = seed.initial.map(|r| r.value);
            let mut held = SourceRead::from(initial.clone().unwrap_or_else(|| pair((0, 0))));
            while let Ok(event) = seed.updates.try_recv() {
                let folded = held.fold_raw(event, Some(&pair_desc().into())).is_none();
                seen.push(folded.then(|| held.value.clone()));
            }
            (initial, seen)
        } else {
            let open = ChannelSource::subscribe_seeded(&source, checked, ctx, Default::default());
            let mut seed = open.await.unwrap().unwrap();
            let ended = source.decoded.lock().unwrap().as_ref().unwrap().is_closed();
            if !ended {
                source.post(last);
            }
            while let Ok(update) = seed.updates.try_recv() {
                seen.push((!update.type_changed).then(|| update.value.into_owned()));
            }
            (seed.initial.map(|r| r.value), seen)
        }
    }

    /// Each value once and none older than the seed, whichever of the store
    /// and the post of a value the read fell between.
    #[epics_macros_rs::epics_test]
    async fn a_post_during_the_seed_read_is_delivered_once() {
        const A: Post = Post::Value((2, 1), &["a"]);
        const B: Post = Post::Value((2, 3), &["b"]);
        for raw in [false, true] {
            for (posts, read, seed) in [
                (&[][..], (1, 1), (1, 1)),
                (&[A], (2, 1), (2, 1)),
                (&[A], (1, 1), (2, 1)),
                (&[A, B], (1, 1), (2, 3)),
            ] {
                assert_eq!(
                    opened(raw, posts, Some(read)).await,
                    (Some(pair(seed)), vec![Some(pair((9, 9)))]),
                    "raw {raw}, {} posts, read {read:?}",
                    posts.len()
                );
            }
        }
    }

    /// A read that returned nothing, denied or without a value, seeds nothing
    /// and leaves the posts to the server's check of each update.
    #[epics_macros_rs::epics_test]
    async fn a_post_is_no_seed_when_the_read_returned_none() {
        let post = Post::Value((2, 1), &["a", "b"]);
        for raw in [false, true] {
            assert_eq!(
                opened(raw, &[post], None).await,
                (None, vec![Some(pair((2, 1))), Some(pair((9, 9)))]),
                "raw {raw}"
            );
        }
    }

    /// A type change during the read ends the monitor before any value.
    #[epics_macros_rs::epics_test]
    async fn a_type_change_during_the_seed_read_is_kept() {
        let posts = [
            Post::Value((2, 1), &["a"]),
            Post::TypeChange,
            Post::Value((3, 1), &["a"]),
        ];
        for raw in [false, true] {
            assert_eq!(
                opened(raw, &posts, Some((3, 1))).await,
                (None, vec![None]),
                "raw {raw}"
            );
        }
    }

    /// The seed marks what the read or a folded post marked; `None`, on
    /// either side, is every leaf.
    #[test]
    fn a_folded_post_adds_its_marks_to_the_seed() {
        for (read, post, want) in [
            (Some("a"), &["b"][..], Some(vec!["a", "b"])),
            (Some("a"), &["a"], Some(vec!["a"])),
            (None, &["b"], None),
        ] {
            let mut decoded = SourceRead {
                value: pair((1, 1)),
                marked: read.map(|m| ReadMarks::Paths(vec![m.into()])),
            };
            let mut raw = decoded.clone();
            let update = MonitorUpdate {
                value: pair((1, 3)).into(),
                ..marked(0, post)
            };
            assert!(decoded.fold(update).is_none());
            let event = raw_event(Post::Value((1, 3), post));
            assert!(raw.fold_raw(event, Some(&pair_desc().into())).is_none());
            for seed in [decoded, raw] {
                let paths = seed.marked.map(ReadMarks::into_paths);
                assert_eq!(
                    paths,
                    want.clone()
                        .map(|w| w.iter().map(|p| p.to_string()).collect::<Vec<_>>())
                );
            }
        }
    }

    /// A post brings the leaves it marks and no other: its value is the
    /// source's of now, whose unmarked leaves run ahead of the posts that
    /// still wait to tell them.
    #[test]
    fn a_folded_post_brings_only_the_leaves_it_marks() {
        let mut decoded = SourceRead {
            value: pair((1, 1)),
            marked: Some(ReadMarks::Paths(vec!["a".into()])),
        };
        let mut raw = decoded.clone();
        let update = MonitorUpdate {
            value: pair((9, 3)).into(),
            ..marked(0, &["b"])
        };
        assert!(decoded.fold(update).is_none());
        let event = raw_event(Post::Value((9, 3), &["b"]));
        assert!(raw.fold_raw(event, Some(&pair_desc().into())).is_none());
        assert_eq!(raw.value, pair((1, 3)), "raw");
        assert_eq!(decoded.value, pair((1, 3)), "decoded");
    }

    /// A raw body that does not decode reaches the server as it came.
    #[test]
    fn a_malformed_raw_body_is_handed_back() {
        let mut event = raw_event(Post::Value((2, 1), &["a"]));
        event.body_bytes.truncate(event.body_bytes.len() - 1);
        let bytes = event.body_bytes.clone();
        let mut read = SourceRead::from(pair((1, 1)));
        let back = read
            .fold_raw(event, Some(&pair_desc().into()))
            .expect("handed back");
        assert_eq!(back.body_bytes, bytes);
    }

    fn batch(names: &[&str]) -> Arc<[RecordName]> {
        names.iter().map(|s| RecordName::from(*s)).collect()
    }

    fn marked(v: i32, paths: &[&str]) -> MonitorUpdate {
        MonitorUpdate {
            value: PvField::Scalar(ScalarValue::Int(v)).into(),
            marked: Some(paths.iter().map(|p| p.to_string()).collect()),
            type_changed: false,
            rights_changed: false,
            overrun: Vec::new(),
        }
    }

    fn paths(u: &MonitorUpdate) -> Option<Vec<&str>> {
        u.marked
            .as_ref()
            .and_then(Marks::paths)
            .map(|m| m.iter().map(String::as_str).collect())
    }

    /// Boundary: both sides carry a marked set. The tail keeps every leaf
    /// either update changed, the newest value, and records the leaf that
    /// changed twice as overrun.
    #[test]
    fn squash_unions_marks_and_records_the_overlap_as_overrun() {
        let mut tail = marked(1, &["value", "alarm.severity"]);
        tail.squash(marked(2, &["value", "timeStamp.secondsPastEpoch"]));
        assert_eq!(tail.value, PvField::Scalar(ScalarValue::Int(2)));
        assert_eq!(
            paths(&tail).unwrap(),
            ["value", "alarm.severity", "timeStamp.secondsPastEpoch"]
        );
        assert_eq!(tail.overrun, ["value"]);
        assert!(!tail.type_changed);
    }

    /// Bits are united in the newer's type, or the older's where the newer
    /// has paths, and a member named `a.b` stays apart from the `b` of `a`.
    #[test]
    fn squash_unites_bits_by_the_members_they_mark() {
        use crate::pvdata::ScalarType::Int;
        let int = FieldDesc::Scalar(Int);
        let of = |members: &[(&str, &FieldDesc)]| {
            let fields: Vec<_> = members
                .iter()
                .map(|&(n, d)| (n.to_string(), d.clone()))
                .collect();
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: fields.into(),
            }
        };
        let b = of(&[("b", &int)]);
        let one = Arc::new(of(&[("a.b", &int), ("a", &b), ("c", &int)]));
        let other = Arc::new(of(&[("c", &int), ("a", &b), ("a.b", &int)]));
        let bits = |desc: &Arc<FieldDesc>, of: &[usize]| {
            let mut bits = BitSet::new();
            of.iter().for_each(|&bit| bits.set(bit));
            Some(Marks::Bits {
                desc: desc.clone(),
                bits: bits.into(),
            })
        };
        let paths = |of: &[&str]| Some(Marks::from_iter(of.iter().map(|p| p.to_string())));
        for (older, newer, want, twice) in [
            (
                bits(&one, &[1]),
                bits(&one, &[3]),
                bits(&one, &[1, 3]),
                &[][..],
            ),
            (
                bits(&one, &[1, 4]),
                bits(&one, &[1]),
                bits(&one, &[1, 4]),
                &["a.b"],
            ),
            (
                bits(&one, &[1]),
                bits(&other, &[3]),
                bits(&other, &[3, 4]),
                &[],
            ),
            (
                bits(&one, &[3, 4]),
                bits(&other, &[1, 4]),
                bits(&other, &[1, 3, 4]),
                &["c"],
            ),
            (bits(&one, &[1]), paths(&["a.b"]), bits(&one, &[1, 3]), &[]),
            (
                paths(&["c"]),
                bits(&one, &[1, 4]),
                bits(&one, &[1, 4]),
                &["c"],
            ),
            (bits(&one, &[4]), None, None, &["c"]),
            (None, bits(&one, &[1]), None, &["a.b"]),
        ] {
            let update = |marked: &Option<Marks>| MonitorUpdate {
                marked: marked.clone(),
                ..self::marked(0, &[])
            };
            let mut tail = update(&older);
            tail.squash(update(&newer));
            assert_eq!(tail.marked, want, "{older:?} {newer:?}");
            assert_eq!(tail.overrun, twice, "{older:?} {newer:?}");
        }
    }

    /// The joined update has each leaf from the last post that marks it, as
    /// pvxs assigns the marked fields into the tail (`servermon.cpp:285`).
    #[test]
    fn squash_takes_only_the_leaves_the_newer_post_marks() {
        let post = |v, paths: &[&str]| MonitorUpdate {
            value: pair(v).into(),
            ..marked(0, paths)
        };
        let mut tail = post((2, 1), &["a"]);
        tail.squash(post((9, 5), &["b"]));
        assert_eq!(*tail.value, pair((2, 5)));
        tail.squash(post((3, 9), &["a"]));
        assert_eq!(*tail.value, pair((3, 5)));
    }

    /// A newer post that marks all the tail marks is taken by a move, no value
    /// copied; one that does not leaves a value others hold as it was.
    #[test]
    fn squash_copies_a_value_only_for_a_leaf_the_newer_post_leaves_unmarked() {
        let post = |v, paths: &[&str]| MonitorUpdate {
            value: PostValue::Shared(Arc::new(pair(v))),
            ..marked(0, paths)
        };
        let shared = |update: &MonitorUpdate| match &update.value {
            PostValue::Shared(v) => v.clone(),
            PostValue::Owned(_) => panic!("a shared value"),
        };
        for newer in [&["a"][..], &["a", "b"]] {
            let mut tail = post((1, 1), &["a"]);
            let newer = post((2, 2), newer);
            let value = shared(&newer);
            tail.squash(newer);
            assert!(Arc::ptr_eq(&shared(&tail), &value));
        }

        let mut tail = post((1, 1), &["a", "b"]);
        let held = shared(&tail);
        tail.squash(post((2, 2), &["b"]));
        assert_eq!(*tail.value, pair((1, 2)));
        assert_eq!(*held, pair((1, 1)));
    }

    /// Paths and bits name the same leaves: one below a member, a whole
    /// member, and one whose own name has a dot.
    #[test]
    fn squash_takes_the_leaves_that_paths_and_bits_name() {
        let structure = |fields: Vec<(&str, PvField)>| {
            let mut s = crate::pvdata::PvStructure::new("");
            s.fields = fields.into_iter().map(|(n, v)| (n.into(), v)).collect();
            PvField::Structure(s)
        };
        let value = |v: [i32; 5]| {
            let [x, y, w, z, d] = v.map(|v| PvField::Scalar(ScalarValue::Int(v)));
            structure(vec![
                ("s", structure(vec![("x", x), ("y", y)])),
                ("t", structure(vec![("w", w), ("z", z)])),
                ("s.d", d),
            ])
        };
        let desc = Arc::new(value([0; 5]).descriptor());
        for (names, want) in [
            (&["s.y"][..], [1, 2, 1, 1, 1]),
            (&["t"], [1, 1, 2, 2, 1]),
            (&["s.d", "t.w"], [1, 1, 2, 1, 2]),
            (&["none", "s.none"], [1; 5]),
        ] {
            let paths = Marks::from(names.iter().map(|p| p.to_string()).collect::<Vec<_>>());
            let bits = Marks::Bits {
                bits: Arc::new(paths.bits_in(&desc).into_owned()),
                desc: desc.clone(),
            };
            for marks in [paths, bits] {
                let mut tail = MonitorUpdate::from(value([1; 5]));
                tail.squash(MonitorUpdate {
                    marked: Some(marks.clone()),
                    ..MonitorUpdate::from(value([2; 5]))
                });
                assert_eq!(*tail.value, value(want), "{marks:?}");
            }
        }
    }

    /// Boundary: `None` (every leaf) on either side. The union is every
    /// leaf, and the overlap is the other side's whole set; with `None` on
    /// both there is no list to name the overlap by.
    #[test]
    fn squash_treats_none_as_every_leaf() {
        let mut tail = MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(1)));
        tail.squash(marked(2, &["value"]));
        assert_eq!(paths(&tail), None);
        assert_eq!(tail.overrun, ["value"]);

        let mut tail = marked(1, &["value"]);
        tail.squash(MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(2))));
        assert_eq!(paths(&tail), None);
        assert_eq!(tail.overrun, ["value"]);

        let mut tail = MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(1)));
        tail.squash(MonitorUpdate::from(PvField::Scalar(ScalarValue::Int(2))));
        assert_eq!(paths(&tail), None);
        assert!(tail.overrun.is_empty());
    }

    /// Boundary: a descriptor-change boundary is never squashed away, in
    /// either position.
    #[test]
    fn squash_keeps_a_type_change_boundary() {
        let mut tail = marked(1, &["value"]);
        tail.squash(MonitorUpdate::type_change());
        assert!(tail.type_changed);

        let mut tail = MonitorUpdate::type_change();
        tail.squash(marked(2, &["value"]));
        assert!(tail.type_changed);
        assert_eq!(tail.value, PvField::Scalar(ScalarValue::Int(2)));
    }

    /// The ring applies the element rule at its limit: three posts into a
    /// two-deep ring leave the first intact and the last two folded.
    #[epics_macros_rs::epics_test]
    async fn bounded_ring_squashes_marked_updates_at_its_limit() {
        let (outbox, mut ring) = MonitorRing::<MonitorUpdate>::bounded(2);
        assert!(outbox.post(marked(1, &["value"]), false));
        assert!(outbox.post(marked(2, &["value"]), false));
        assert!(outbox.post(marked(3, &["alarm.severity"]), false));
        let first = ring.recv().await.unwrap();
        assert_eq!(first.value, PvField::Scalar(ScalarValue::Int(1)));
        assert_eq!(paths(&first).unwrap(), ["value"]);
        let folded = ring.recv().await.unwrap();
        assert_eq!(folded.value, PvField::Scalar(ScalarValue::Int(3)));
        assert_eq!(paths(&folded).unwrap(), ["value", "alarm.severity"]);
        assert!(folded.overrun.is_empty());
        drop(ring);
        assert!(outbox.is_closed());
        assert!(!outbox.post(marked(4, &["value"]), false));
    }

    /// A raw-forwarding ring folds at its limit as the decoded one does: the
    /// third post into a two-deep ring merges into the tail, keeping the
    /// leaf only the folded-away body changed. Without an introspection to
    /// read the bodies by, the newer body stands.
    #[epics_macros_rs::epics_test]
    async fn bounded_raw_ring_merges_bodies_at_its_limit() {
        use crate::proto::{BitSet, ByteOrder};
        use crate::pvdata::ScalarType;
        let desc = Arc::new(FieldDesc::Structure {
            struct_id: "t".into(),
            fields: vec![
                ("a".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        });
        let value = |a: i32, b: i32| {
            let mut s = PvStructure::new("t");
            s.fields
                .push(("a".into(), PvField::Scalar(ScalarValue::Int(a))));
            s.fields
                .push(("b".into(), PvField::Scalar(ScalarValue::Int(b))));
            PvField::Structure(s)
        };
        let raw = |a: i32, b: i32, bits: &[usize], intro: bool| {
            let mut changed = BitSet::new();
            bits.iter().for_each(|&b| changed.set(b));
            let mut body = Vec::new();
            changed.write_into(ByteOrder::Little, &mut body);
            crate::pvdata::encode::encode_pv_field_with_bitset(
                &value(a, b),
                &desc,
                &changed,
                0,
                ByteOrder::Little,
                &mut body,
            )
            .unwrap();
            BitSet::new().write_into(ByteOrder::Little, &mut body);
            RawMonitorEvent {
                body_bytes: body.into(),
                byte_order: ByteOrder::Little,
                type_changed: false,
                rights_changed: false,
                intro: intro.then(|| desc.clone()),
            }
        };
        let decoded = |ev: &RawMonitorEvent| {
            let mut cur = std::io::Cursor::new(&ev.body_bytes[..]);
            let changed = BitSet::decode(&mut cur, ev.byte_order).unwrap();
            let v = crate::pvdata::encode::decode_pv_field_with_bitset(
                &desc,
                &changed,
                0,
                &mut cur,
                ev.byte_order,
            )
            .unwrap();
            (changed.iter().collect::<Vec<_>>(), v)
        };

        let (outbox, mut ring) = MonitorRing::<RawMonitorEvent>::bounded(2);
        assert!(outbox.post(raw(1, 0, &[1, 2], true), false));
        assert!(outbox.post(raw(2, 7, &[2], true), false));
        assert!(outbox.post(raw(3, 0, &[1], true), false));
        assert_eq!(decoded(&ring.recv().await.unwrap()).1, value(1, 0));
        assert_eq!(
            decoded(&ring.recv().await.unwrap()),
            (vec![1, 2], value(3, 7))
        );

        let (outbox, mut ring) = MonitorRing::<RawMonitorEvent>::bounded(1);
        assert!(outbox.post(raw(2, 7, &[2], false), false));
        assert!(outbox.post(raw(3, 0, &[1], false), false));
        assert_eq!(decoded(&ring.recv().await.unwrap()).0, vec![1]);
    }

    /// The channel invalidator must be lossless under backlog: a connection
    /// that has not yet drained must still see every published name, no matter
    /// how many a `:flush` produced. The pre-fix bounded `broadcast::<String>`
    /// (capacity 1024, one message per name) silently dropped names past the
    /// ring on a large flush; this unbounded per-connection queue cannot. Far
    /// exceed the old 1024 cap before draining, then assert nothing was lost.
    #[epics_macros_rs::epics_test]
    async fn invalidator_never_drops_under_backlog() {
        let inv = ChannelInvalidator::new();
        let mut rx = inv.subscribe();

        // 5000 single-name removals published with the receiver never polled —
        // 3976 past the old 1024-deep broadcast ring.
        const N: usize = 5000;
        for i in 0..N {
            inv.publish(batch(&[&format!("PV:{i}")]));
        }

        // Every one arrives, in order; none were dropped.
        for i in 0..N {
            let got = rx.try_recv().expect("no invalidation may be dropped");
            assert_eq!(got.to_vec(), vec![format!("PV:{i}")]);
        }
        assert!(rx.try_recv().is_err(), "exactly N batches, no more");
    }

    /// One removal command publishes its whole removed set as a single batch,
    /// regardless of how many entries it cleared — the per-name → snapshot
    /// shape change that lets a full-cache `:flush` ride in one message.
    #[epics_macros_rs::epics_test]
    async fn invalidator_delivers_one_batch_per_command() {
        let inv = ChannelInvalidator::new();
        let mut rx = inv.subscribe();

        inv.publish(batch(&["A", "B", "C"]));
        assert_eq!(
            rx.try_recv().expect("batch delivered").to_vec(),
            vec!["A".to_string(), "B".to_string(), "C".to_string()]
        );
        assert!(rx.try_recv().is_err(), "one command = one batch");
    }

    /// Fan-out reaches every live subscriber, and an empty batch is a no-op
    /// (a `:flush` of an empty cache publishes nothing).
    #[epics_macros_rs::epics_test]
    async fn invalidator_fans_out_and_skips_empty() {
        let inv = ChannelInvalidator::new();
        let mut a = inv.subscribe();
        let mut b = inv.subscribe();

        inv.publish(batch(&[])); // empty: no-op
        inv.publish(batch(&["X"]));

        assert_eq!(
            a.try_recv().expect("a sees X").to_vec(),
            vec!["X".to_string()]
        );
        assert_eq!(
            b.try_recv().expect("b sees X").to_vec(),
            vec!["X".to_string()]
        );
        assert!(a.try_recv().is_err(), "empty batch was not delivered");
        assert!(b.try_recv().is_err(), "empty batch was not delivered");
    }

    /// A subscriber whose receiver was dropped is pruned on the next publish,
    /// so a high connection-churn workload does not grow the registry. The
    /// surviving subscriber keeps receiving.
    #[epics_macros_rs::epics_test]
    async fn invalidator_prunes_dropped_subscribers() {
        let inv = ChannelInvalidator::new();
        let dead = inv.subscribe();
        let mut live = inv.subscribe();
        drop(dead);

        // Publish prunes the dead sender (its send fails) but still reaches the
        // live one.
        inv.publish(batch(&["Y"]));
        assert_eq!(
            live.try_recv().expect("live sees Y").to_vec(),
            vec!["Y".to_string()]
        );
    }

    #[test]
    fn put_options_default() {
        let opts = PutOptions::default();
        assert_eq!(opts.process, ProcessMode::Passive);
        assert!(!opts.block);
    }

    #[test]
    fn put_options_from_empty_request() {
        let req = PvStructure::new("empty");
        let opts = PutOptions::from_pv_request(&req, &RemoteLog::default());
        assert_eq!(opts.process, ProcessMode::Passive);
        assert!(!opts.block);
    }

    #[test]
    fn put_options_process_true() {
        let mut options = PvStructure::new("");
        options.fields.push((
            "process".into(),
            PvField::Scalar(ScalarValue::String("true".into())),
        ));
        options
            .fields
            .push(("block".into(), PvField::Scalar(ScalarValue::Boolean(true))));

        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));

        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));

        let opts = PutOptions::from_pv_request(&req, &RemoteLog::default());
        assert_eq!(opts.process, ProcessMode::Force);
        assert!(opts.block);
    }

    #[test]
    fn put_options_inhibit_disables_block() {
        let mut options = PvStructure::new("");
        options.fields.push((
            "process".into(),
            PvField::Scalar(ScalarValue::String("false".into())),
        ));
        options
            .fields
            .push(("block".into(), PvField::Scalar(ScalarValue::Boolean(true))));

        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));

        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));

        let opts = PutOptions::from_pv_request(&req, &RemoteLog::default());
        assert_eq!(opts.process, ProcessMode::Inhibit);
        assert!(!opts.block); // block disabled when process=false
    }

    fn req_with_process(value: PvField) -> PvStructure {
        let mut options = PvStructure::new("");
        options.fields.push(("process".into(), value));
        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));
        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));
        req
    }

    /// pvxs reads `record._options.process` via `as<bool>` (bool,
    /// integer, or bool-parsable string) before the "passive" string
    /// (iocsource.cpp:426-448). Boolean and integer scalar forms must
    /// map to Force/Inhibit, not silently fall back to passive.
    #[test]
    fn put_options_process_accepts_boolean_and_integer_scalars() {
        let f = |v| {
            PutOptions::from_pv_request(
                &req_with_process(PvField::Scalar(v)),
                &RemoteLog::default(),
            )
            .process
        };

        assert_eq!(f(ScalarValue::Boolean(true)), ProcessMode::Force);
        assert_eq!(f(ScalarValue::Boolean(false)), ProcessMode::Inhibit);
        assert_eq!(f(ScalarValue::Int(1)), ProcessMode::Force);
        assert_eq!(f(ScalarValue::Int(0)), ProcessMode::Inhibit);
        assert_eq!(f(ScalarValue::Long(5)), ProcessMode::Force);
        // String forms still resolve; "passive" stays passive.
        assert_eq!(f(ScalarValue::String("true".into())), ProcessMode::Force);
        assert_eq!(f(ScalarValue::String("false".into())), ProcessMode::Inhibit);
        assert_eq!(
            f(ScalarValue::String("passive".into())),
            ProcessMode::Passive
        );
    }

    /// pvxs reads `record._options.process` through the SAME `proc.as<bool>`
    /// coercion as `atomic`/`block` (iocsource.cpp:436 → copyOutScalar /
    /// string store). Real scalars therefore coerce by nonzero truthiness
    /// (`bool(src)`, data.cpp:402-408), and the string store is exact:
    /// `" true "`/`" false "` are NoConvert and stay passive (data.cpp:
    /// 459-461). The earlier parser forced real scalars to passive and
    /// `.trim()`-ed strings, so `Double(1.0)` was dropped to passive and a
    /// whitespace-wrapped `" false "` wrongly inhibited processing.
    #[test]
    fn put_options_process_real_truthiness_and_no_trim() {
        let f = |v| {
            PutOptions::from_pv_request(
                &req_with_process(PvField::Scalar(v)),
                &RemoteLog::default(),
            )
            .process
        };

        // real scalars coerce by nonzero truthiness, not silently passive
        assert_eq!(f(ScalarValue::Double(1.0)), ProcessMode::Force);
        assert_eq!(f(ScalarValue::Double(0.0)), ProcessMode::Inhibit);
        assert_eq!(f(ScalarValue::Float(2.5)), ProcessMode::Force);
        assert_eq!(f(ScalarValue::Float(0.0)), ProcessMode::Inhibit);
        // unsigned integer truthiness
        assert_eq!(f(ScalarValue::UInt(1)), ProcessMode::Force);
        // strings are matched exactly: surrounding whitespace is NoConvert,
        // so the mode stays passive (pvxs never trims before the
        // "true"/"false" store) instead of the trimmed parser's
        // Force/Inhibit.
        assert_eq!(
            f(ScalarValue::String(" true ".into())),
            ProcessMode::Passive
        );
        assert_eq!(
            f(ScalarValue::String(" false ".into())),
            ProcessMode::Passive
        );
        // case-sensitive, like pvxs's exact string store
        assert_eq!(f(ScalarValue::String("TRUE".into())), ProcessMode::Passive);
    }

    fn req_with_block(value: PvField) -> PvStructure {
        let mut options = PvStructure::new("");
        // A non-Inhibit process so the block flag is not cleared by the
        // `process == Inhibit ⇒ !block` rule — isolates the block parse.
        options.fields.push((
            "process".into(),
            PvField::Scalar(ScalarValue::Boolean(true)),
        ));
        options.fields.push(("block".into(), value));
        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));
        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));
        req
    }

    /// pvxs reads `record._options.block` via `as<bool>`
    /// (singlesource.cpp:347-352), coercing bool, integer, unsigned,
    /// real, and the exact strings `"true"`/`"false"` (data.cpp:399-409,
    /// 459-462). The earlier parser accepted only a boolean scalar, so a
    /// client sending `block=1` or `block="true"` lost the put-notify
    /// completion barrier.
    #[test]
    fn put_options_block_accepts_integer_and_string_forms() {
        let f = |v| {
            PutOptions::from_pv_request(&req_with_block(PvField::Scalar(v)), &RemoteLog::default())
                .block
        };

        // boolean (already worked)
        assert!(f(ScalarValue::Boolean(true)));
        assert!(!f(ScalarValue::Boolean(false)));
        // integer 1 / 0
        assert!(f(ScalarValue::Int(1)));
        assert!(!f(ScalarValue::Int(0)));
        // unsigned + 64-bit integer
        assert!(f(ScalarValue::UInt(1)));
        assert!(f(ScalarValue::Long(5)));
        // real
        assert!(f(ScalarValue::Double(1.0)));
        assert!(!f(ScalarValue::Double(0.0)));
        // exact "true" / "false" strings
        assert!(f(ScalarValue::String("true".into())));
        assert!(!f(ScalarValue::String("false".into())));
        // unconvertible string keeps the default (false)
        assert!(!f(ScalarValue::String("yes".into())));
    }

    /// The `process == Inhibit ⇒ !block` rule (singlesource.cpp:350-352)
    /// must hold for every accepted `block` encoding, not only boolean.
    #[test]
    fn put_options_inhibit_disables_integer_block() {
        let mut options = PvStructure::new("");
        options.fields.push((
            "process".into(),
            PvField::Scalar(ScalarValue::String("false".into())),
        ));
        options
            .fields
            .push(("block".into(), PvField::Scalar(ScalarValue::Int(1))));
        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));
        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));

        let opts = PutOptions::from_pv_request(&req, &RemoteLog::default());
        assert_eq!(opts.process, ProcessMode::Inhibit);
        assert!(!opts.block, "block=1 must be cleared when process=false");
    }

    /// Unwrap the DBE mask, asserting the option CONVERTED. An `Err` here is
    /// pvxs throwing out of `onSubscribe` and resetting the circuit — see
    /// [`dbe_array_typed_throws_and_resets_the_circuit`].
    fn dbe_mask(req: &PvStructure, log: &RemoteLog) -> Option<u16> {
        dbe_mask_from_pv_request(req, log)
            .expect("DBE must convert; an Err would reset the circuit in pvxs")
    }

    fn req_with_dbe(value: PvField) -> PvStructure {
        let mut options = PvStructure::new("");
        options.fields.push(("DBE".into(), value));
        let mut record = PvStructure::new("");
        record
            .fields
            .push(("_options".into(), PvField::Structure(options)));
        let mut req = PvStructure::new("request");
        req.fields
            .push(("record".into(), PvField::Structure(record)));
        req
    }

    /// pvxs-style flag string with `|`-separated tokens
    /// resolves to the corresponding EPICS event mask bits.
    #[test]
    fn dbe_mask_parses_value_alarm() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::String("VALUE | ALARM".into())));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, (EventMask::VALUE | EventMask::ALARM).bits());
    }

    /// String DBE substring-matches VALUE and ARCHIVE (the DBE_LOG bit),
    /// but a `PROPERTY` token must NOT enter the value mask — pvxs
    /// comments out `CASE(PROPERTY)` because the property subscription is
    /// separate (singlesource.cpp:126,162-167). `DBE_`-prefixed spellings
    /// still match by substring.
    #[test]
    fn dbe_string_archive_selected_property_excluded() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::String(
            "DBE_VALUE,DBE_ARCHIVE,PROPERTY".into(),
        )));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(
            mask,
            (EventMask::VALUE | EventMask::LOG).bits(),
            "ARCHIVE selects the LOG bit; PROPERTY is excluded from the value mask"
        );
    }

    /// A `PROPERTY`-only string carries no value-class bit, so pvxs warns
    /// and falls back to VALUE|ALARM for the value subscription
    /// (singlesource.cpp:128-131,142-144). Before the fix the Rust value
    /// subscription became PROPERTY-only, so VALUE/ALARM posts stopped
    /// waking the monitor.
    #[test]
    fn dbe_string_property_only_falls_back_to_value_alarm() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::String("PROPERTY".into())));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, (EventMask::VALUE | EventMask::ALARM).bits());
    }

    /// The `LOG` spelling is NOT recognized by pvxs's string parser (only
    /// `ARCHIVE` selects the DBE_LOG bit); a lone `LOG` selects an empty
    /// value class and falls back to VALUE|ALARM, unlike the prior Rust
    /// behavior that treated `LOG` as the archive bit.
    #[test]
    fn dbe_string_log_spelling_not_recognized() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::String("LOG".into())));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, (EventMask::VALUE | EventMask::ALARM).bits());
    }

    /// pvxs's string DBE parse is
    /// case-SENSITIVE (`mask.find("VALUE"/"ARCHIVE"/"ALARM")`,
    /// singlesource.cpp:122-125), so a lowercase token selects an empty value
    /// mask and falls back to `VALUE|ALARM`. Before the fix Rust uppercased
    /// the option first, so `"alarm"` subscribed alarm-only and `"archive"`
    /// archive/log-only — narrower than pvxs and hiding value changes.
    #[test]
    fn dbe_string_lowercase_tokens_fall_back_to_value_alarm() {
        use epics_base_rs::server::recgbl::EventMask;
        let fallback = (EventMask::VALUE | EventMask::ALARM).bits();
        for token in ["alarm", "value", "archive", "value | alarm", "dbe_value"] {
            let req = req_with_dbe(PvField::Scalar(ScalarValue::String(token.into())));
            let mask = dbe_mask(&req, &RemoteLog::default()).expect("present option must parse");
            assert_eq!(
                mask, fallback,
                "lowercase DBE token {token:?} matches no uppercase substring, so pvxs falls back to VALUE|ALARM"
            );
        }
    }

    /// An uppercase substring inside
    /// mixed-case text still selects its bit, because pvxs searches for the
    /// exact uppercase substring rather than tokenizing. `"alarmALARM"`
    /// therefore selects ALARM (the embedded uppercase `ALARM`), proving the
    /// match is a case-sensitive substring search, not a case fold.
    #[test]
    fn dbe_string_uppercase_substring_in_mixed_case_still_selects() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::String("alarmALARM".into())));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("present option must parse");
        assert_eq!(mask, EventMask::ALARM.bits());
    }

    /// numeric integer DBE within the value class passes through
    /// unchanged (`5` = VALUE|ALARM).
    #[test]
    fn dbe_mask_accepts_integer_form() {
        let req = req_with_dbe(PvField::Scalar(ScalarValue::Int(5)));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, 5);
    }

    /// A numeric DBE selecting only PROPERTY (8) carries no
    /// value-class bit, so pvxs falls back to VALUE|ALARM for the value
    /// subscription (singlesource.cpp:142-144); PROPERTY is delivered
    /// by the separate property subscription.
    #[test]
    fn dbe_numeric_property_only_falls_back_to_value_alarm() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::Int(
            EventMask::PROPERTY.bits() as i32,
        )));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, (EventMask::VALUE | EventMask::ALARM).bits());
    }

    /// numeric DBE=0 still yields the pvxs value-class fallback, not
    /// an empty value subscription.
    #[test]
    fn dbe_numeric_zero_falls_back_to_value_alarm() {
        use epics_base_rs::server::recgbl::EventMask;
        let req = req_with_dbe(PvField::Scalar(ScalarValue::Int(0)));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, (EventMask::VALUE | EventMask::ALARM).bits());
    }

    /// numeric DBE with an out-of-class PROPERTY bit alongside VALUE
    /// (9 = VALUE|PROPERTY) keeps only the value-class VALUE bit.
    #[test]
    fn dbe_numeric_strips_property_bit_from_value_mask() {
        use epics_base_rs::server::recgbl::EventMask;
        let raw = (EventMask::VALUE | EventMask::PROPERTY).bits();
        let req = req_with_dbe(PvField::Scalar(ScalarValue::Int(raw as i32)));
        let mask = dbe_mask(&req, &RemoteLog::default()).expect("must parse");
        assert_eq!(mask, EventMask::VALUE.bits());
    }

    /// A String-typed DBE is never parsed numerically. pvxs switches on the
    /// field's kind (singlesource.cpp:117-140): `Kind::String` does the
    /// substring scan and nothing else — only `Kind::Integer`/`Kind::Real`
    /// reach `fld.as<uint8_t>()`. So `"1"` does NOT mean DBE_VALUE: it
    /// matches no token, selects an empty mask, draws the warning, and falls
    /// back to VALUE|ALARM. The port used to parse it, giving VALUE-only and
    /// no warning. Boundary cases: `"1"`/`"2"` (would have been a strict
    /// subset of the fallback), `"7"` (would have equalled it silently),
    /// `"8"` (PROPERTY-only), `"0"`.
    #[test]
    fn dbe_numeric_string_is_not_parsed_numerically() {
        use epics_base_rs::server::recgbl::EventMask;
        let fallback = (EventMask::VALUE | EventMask::ALARM).bits();
        for raw in ["0", "1", "2", "7", "8", " 5 "] {
            let log = RemoteLog::default();
            let req = req_with_dbe(PvField::Scalar(ScalarValue::String(raw.into())));
            let mask = dbe_mask(&req, &log).expect("must parse");
            assert_eq!(
                mask, fallback,
                "a numeric string selects no event class, so DBE={raw:?} falls back to VALUE|ALARM"
            );
            let logged = log.take();
            assert_eq!(
                logged.len(),
                1,
                "an empty-mask selection owes the client one warning, DBE={raw:?}: {logged:?}"
            );
            assert_eq!(
                logged[0].message,
                format!("record._options.DBE=\"{raw}\" selects empty mask")
            );
        }
    }

    /// missing DBE option resolves to None so the monitor
    /// falls back to the pvxs-parity default mask.
    #[test]
    fn dbe_mask_absent_returns_none() {
        let req = PvStructure::new("request");
        assert!(dbe_mask(&req, &RemoteLog::default()).is_none());
    }

    /// A numeric `record._options.DBE`
    /// option must select the requested value class regardless of which PVA
    /// numeric scalar type carries it. pvxs reads the field as
    /// `fld.as<uint8_t>()` (singlesource.cpp:134-137) for the `Kind::Integer`
    /// and `Kind::Real` arms of its kind switch, coercing every such storage
    /// through one `copyOutScalar()` path (data.cpp:402-416). Before the fix
    /// only `Int`/`Long` were handled and every other numeric scalar fell to
    /// `None`, so the monitor silently used the default `VALUE|ALARM` (5)
    /// mask. Each value below resolves to a class distinct from that default,
    /// proving the coercion actually ran.
    ///
    /// `Boolean` is deliberately NOT in this list: it is `Kind::Bool`, which
    /// pvxs's switch does not route to `as<uint8_t>()` at all — see
    /// [`dbe_bool_is_unselected_and_falls_back`].
    #[test]
    fn dbe_numeric_coerces_every_scalar_variant() {
        use epics_base_rs::server::recgbl::EventMask;
        let cases = [
            (PvField::Scalar(ScalarValue::UInt(2)), EventMask::LOG.bits()),
            (
                PvField::Scalar(ScalarValue::UByte(4)),
                EventMask::ALARM.bits(),
            ),
            (
                PvField::Scalar(ScalarValue::Short(2)),
                EventMask::LOG.bits(),
            ),
            (
                PvField::Scalar(ScalarValue::Double(2.0)),
                EventMask::LOG.bits(),
            ),
        ];
        for (field, expected) in cases {
            let label = format!("{field:?}");
            let req = req_with_dbe(field);
            let mask = dbe_mask(&req, &RemoteLog::default())
                .unwrap_or_else(|| panic!("DBE {label} must coerce to a value-class mask"));
            assert_eq!(
                mask, expected,
                "DBE {label} resolved to the wrong value mask"
            );
        }
    }

    /// R9-31. A BOOLEAN `record._options.DBE` is `Kind::Bool`, which pvxs's
    /// kind switch (singlesource.cpp:118-140) does not read: it falls to
    /// `default: break` with `dbe` still 0, so `dbe &= 7` leaves 0 and the
    /// `DBE_VALUE | DBE_ALARM` fallback fires (`:141-144`). `Value::as<uint8_t>()`
    /// *can* convert bool storage (data.cpp:428-435) — pvxs just never calls it
    /// for this kind.
    ///
    /// The port used to map `Boolean(b)` through the numeric arm as `b as u8`,
    /// so `DBE=true` became mask 1 = DBE_VALUE: a VALUE-only subscription that
    /// never delivers the alarm-only transitions pvxs sends. `DBE=false`
    /// coincidentally agreed (0 → fallback), which is why only the `true`
    /// boundary showed the defect. A prior version of
    /// `dbe_numeric_coerces_every_scalar_variant` asserted the buggy
    /// `Boolean(true) → VALUE`; that expectation was invented, not taken from
    /// pvxs, and is corrected here.
    #[test]
    fn dbe_bool_is_unselected_and_falls_back() {
        use epics_base_rs::server::recgbl::EventMask;
        let fallback = (EventMask::VALUE | EventMask::ALARM).bits();
        for b in [true, false] {
            let req = req_with_dbe(PvField::Scalar(ScalarValue::Boolean(b)));
            let mask = dbe_mask(&req, &RemoteLog::default())
                .expect("a present DBE option always resolves to a mask");
            assert_eq!(
                mask, fallback,
                "DBE={b} (Kind::Bool) must hit pvxs's `default: break` and fall back to \
                 VALUE|ALARM, not select DBE_VALUE"
            );
        }
    }

    /// R9-35. pvxs dispatches DBE on KIND but converts through STORAGE, and the
    /// two disagree for arrays: `Int32A` is `Kind::Integer` (`code & 0xe0`), so
    /// it reaches `fld.as<uint8_t>()` (singlesource.cpp:134-137) — and
    /// `Value::copyOut` has no scalar arm for array storage, so it raises
    /// `NoConvert` (data.cpp:466-499). Same for a real array, and for a STRING
    /// array (`StringA` is `Kind::String` → `fld.as<std::string>()`).
    ///
    /// Nothing catches that inside `onSubscribe`; `conn.cpp:277-282` does
    /// `bev.reset()`. The port used to fall into its non-scalar `_ =>` arm and
    /// serve VALUE|ALARM — handing the client a working monitor where pvxs hangs
    /// the circuit up.
    #[test]
    fn dbe_array_typed_throws_and_resets_the_circuit() {
        use crate::pvdata::TypedScalarArray;
        let throwing = [
            // Kind::Integer, array storage.
            PvField::ScalarArrayTyped(TypedScalarArray::Int(vec![1].into())),
            PvField::ScalarArrayTyped(TypedScalarArray::UByte(vec![4].into())),
            // Kind::Real, array storage.
            PvField::ScalarArrayTyped(TypedScalarArray::Double(vec![2.0].into())),
            // Kind::String, array storage.
            PvField::ScalarArrayTyped(TypedScalarArray::String(vec!["VALUE".into()].into())),
            // An empty array is still array storage — the throw is about the
            // storage class, not the element count.
            PvField::ScalarArrayTyped(TypedScalarArray::Int(Vec::new().into())),
        ];
        for field in throwing {
            let label = format!("{field:?}");
            let req = req_with_dbe(field);
            assert!(
                dbe_mask_from_pv_request(&req, &RemoteLog::default()).is_err(),
                "DBE {label} must throw NoConvert (circuit reset), not serve a mask"
            );
        }
    }

    /// R9-35, the kind boundary. `BoolA` is `Kind::Bool` and a struct / union is
    /// `Kind::Compound`; BOTH hit pvxs's `default: break` and never reach a
    /// conversion, so they cannot throw — they select nothing and take the
    /// `VALUE|ALARM` fallback. Only the Integer / Real / String kinds convert,
    /// and only those can therefore reset the circuit.
    #[test]
    fn dbe_bool_array_and_compound_do_not_throw() {
        use crate::pvdata::TypedScalarArray;
        use epics_base_rs::server::recgbl::EventMask;
        let fallback = (EventMask::VALUE | EventMask::ALARM).bits();
        let non_throwing = [
            PvField::ScalarArrayTyped(TypedScalarArray::Boolean(vec![true].into())),
            PvField::Structure(PvStructure::new("")),
            PvField::Union {
                selector: -1,
                variant_name: String::new(),
                value: Box::new(PvField::Null),
            },
        ];
        for field in non_throwing {
            let label = format!("{field:?}");
            let req = req_with_dbe(field);
            let mask = dbe_mask(&req, &RemoteLog::default())
                .expect("a present DBE option always resolves to a mask");
            assert_eq!(
                mask, fallback,
                "DBE {label} is a `default: break` kind: no conversion, no throw, VALUE|ALARM"
            );
        }
    }
}
