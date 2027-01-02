//! Channel-aware ops with automatic reconnect.
//!
//! These replace the older `ops::*` functions which operated on a one-shot
//! `Connection` with no reconnect logic. The v2 versions take a
//! [`Channel`] and:
//!
//! - GET / PUT / RPC: re-issued when the channel is lost mid-op, bounded by
//!   the caller's `op_timeout`, but a PUT's or RPC's command goes out at most
//!   once — see `requeue_on_disconnect`. A one-call PUT or RPC that ends with
//!   [`PvaError::Disconnected`] was sent, and may have been executed.
//! - MONITOR: re-issues INIT + START on every reconnect transparently. The
//!   `callback` continues firing as long as the channel isn't closed.
//!
//! Pipeline flow control: if `pipeline_size > 0`, the client periodically
//! sends MONITOR_ACK (subcmd `0x80`) to keep the server's send window
//! open. The ACK is sent at the HALF-window mark (`ack_threshold`),
//! matching pvxs's default `ackAt = queueSize/2` — replenishing only at
//! the full window let the server window drain to 0 and stalled ~1 RTT
//! every `pipeline_size` updates.

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::task::{Context, Poll};
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Instant, deadline_from_now, timeout, timeout_at};
use epics_base_rs::types::PvString;
use tokio::sync::Notify;
use tracing::debug;

use crate::codec::PvaCodec;
use crate::error::{PvaError, PvaResult};
use crate::proto::{BitSet, ByteOrder, Command, PvaHeader, QosFlags, WriteExt};
use crate::pv_request::{build_pv_request_fields, build_pv_request_value_only};
use crate::pvdata::encode::{
    default_value_for, encode_pv_field, encode_pv_field_with_bitset, encode_type_desc,
};
use crate::pvdata::{
    FieldDesc, Pairing, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, UnionItem,
    VariantValue, member_bit, member_with_bit,
};

use super::channel::{Binding, Channel, OpAt, OwedPut, Sent};
use super::decode::{
    Frame, GetFieldResponse, OpDataResponse, OpResponse, decode_get_field_response,
    decode_op_response,
};
use super::monitor_queue::{DeliveryTask, FencePoint};
use super::put_line::{PutPlace, Taken};
use super::pvput_text::{
    bracket_elements, holds_exactly, parse_elements, parse_index, parse_to_pod,
};
use super::server_conn::{Circuit, CircuitId, OpEnd, PutTold, Reply, ServerConn, ToldEnd};
use super::turns::Number;

/// The one way a reply or MONITOR frame faults its circuit: pvxs `M.fault()` and
/// `bev.reset()` (`clientget.cpp:487-503`), whose `Connection::cleanup`
/// disconnects every channel on the circuit (`clientconn.cpp:176-205`). The
/// op sees what a dropped circuit shows it, and [`requeue_on_disconnect`]
/// treats it so.
pub(super) fn fault_circuit(server: &ServerConn, why: impl std::fmt::Display) -> CircuitFault {
    tracing::warn!(addr = %server.addr, "{why}; resetting the circuit");
    server.close();
    CircuitFault(why.to_string())
}

/// A reply that faulted its circuit, and why. To an op it is the lost circuit
/// ([`fault_circuit`]); to [`PutEnd`] it is an answer.
#[derive(Debug)]
pub(crate) struct CircuitFault(pub(crate) String);

impl From<CircuitFault> for PvaError {
    fn from(_: CircuitFault) -> Self {
        PvaError::Disconnected
    }
}

/// How a PUT failed: whether the server answered it says whether it may go
/// again.
#[derive(Debug)]
pub(crate) enum PutEnd {
    /// No reply came: the circuit was lost, or the put did not go out.
    NoReply(PvaError),
    Answered(PutAnswer),
}

/// The reply that failed a PUT.
#[derive(Debug)]
pub(crate) enum PutAnswer {
    Refused(PvaError),
    Unreadable(CircuitFault),
}

/// What the op shows a caller that has no use for the difference: an
/// unreadable reply as the lost circuit it is to any other op.
impl From<PutEnd> for PvaError {
    fn from(end: PutEnd) -> Self {
        match end {
            PutEnd::NoReply(e) | PutEnd::Answered(PutAnswer::Refused(e)) => e,
            PutEnd::Answered(PutAnswer::Unreadable(fault)) => fault.into(),
        }
    }
}

impl From<PutAnswer> for PutEnd {
    fn from(answer: PutAnswer) -> Self {
        PutEnd::Answered(answer)
    }
}

impl From<PvaError> for PutEnd {
    fn from(e: PvaError) -> Self {
        PutEnd::NoReply(e)
    }
}

/// GET_FIELD analog: pvxs resets the circuit on a bad GET_FIELD reply
/// (`clientintrospect.cpp:129-134`) and `InfoOp::disconnected` re-queues the
/// op (`:100-109`). A non-success `Status` or a NULL type decodes to `Ok`
/// (no introspection) and stays per-op at the caller.
fn decode_get_field_or_reset(
    server: &ServerConn,
    frame: &Frame,
) -> Result<GetFieldResponse, CircuitFault> {
    decode_get_field_response(frame).map_err(|e| fault_circuit(server, e))
}

/// The type a successful INIT or GET_FIELD reply carries. pvxs reads a NULL
/// type as an empty `Value` and keeps the circuit (`dataencode.cpp:80-81`,
/// `:729-745`); a `FieldDesc` has no empty form, so the op fails alone.
fn reply_type(desc: Option<FieldDesc>, op: &str) -> PvaResult<FieldDesc> {
    desc.ok_or_else(|| PvaError::Protocol(format!("{op}: a NULL type in a successful reply")))
}

/// Default credit window (`queueSize`) used **once a monitor is
/// pipelined** but the pvRequest names no `queueSize` — pvxs
/// `MonitorBuilder`'s `queueSize=4` default (`clientmon.cpp:50`). This is
/// the fallback queue depth, NOT a default that turns pipelining on: the
/// default monitor is non-pipelined (`PvaClientBuilder::pipeline_size`
/// defaults to 0, matching pvxs `pipeline=false`).
pub const DEFAULT_PIPELINE_SIZE: u32 = 4;

/// MONITOR_ACK replenishment threshold for a pipeline window of
/// `pipeline_size`. pvxs resolves `ackAt` to `queueSize/2` by default
/// then clamps it to `[1, queueSize]` (`clientmon.cpp:801-808`), so the
/// server's send window is replenished at the HALF-window mark — not
/// when it has fully drained. Acking only at the full window let the
/// window reach 0 and cost ~1 RTT of stall every `pipeline_size`
/// updates under a sustained pipelined monitor. The `ackAny` pvRequest
/// option (a server-chosen count / percent override) is not yet parsed
/// by this client; the half-window default is the common case.
fn ack_threshold(pipeline_size: u32) -> u32 {
    (pipeline_size / 2).max(1)
}

/// Negotiated monitor flow control for one subscription cycle.
///
/// It holds three wire decisions: whether the MONITOR INIT carries the
/// pipeline bit, the initial `nack` (credit window) trailer value, and the
/// MONITOR_ACK refill cadence. When a caller supplies a custom pvRequest
/// all three come from the request's `record._options` (pvxs
/// `clientmon.cpp:761-808`), not from the builder default, or the wire
/// `queueSize`/`pipeline` and the client's local accounting disagree.
/// Deriving them into one struct, once, makes that disagreement
/// unrepresentable.
#[derive(Clone, Copy, Debug)]
pub struct MonitorFlow {
    /// pvxs `op->pipeline`. When false no credit window is negotiated:
    /// INIT carries no pipeline bit / `nack` trailer and no ACK is sent.
    pub pipeline: bool,
    /// pvxs `op->queueSize` (`clientmon.cpp:52`, default 4) — the NEGOTIATED
    /// monitor queue depth. Reported as `SubscriptionStat::limit_queue` (pvxs
    /// `ret.limitQueue = queueSize`, `clientmon.cpp:152`) and, when `pipeline`,
    /// written as the INIT `nack` trailer.
    ///
    /// This is resolved whether or not pipelining is on, exactly as pvxs
    /// resolves it — the `queueSize` block sits outside any `if(pipeline)`
    /// (`clientmon.cpp:761-773`), so a non-pipelined `record[queueSize=16]`
    /// monitor reports `limit_queue = 16`. `pipeline` alone gates the wire.
    pub queue_size: u32,
    /// pvxs `op->ackAt` (`clientmon.cpp:796-808`) — refill the server's window
    /// after this many delivered events. Resolved unconditionally, as pvxs
    /// does; consumed only when `pipeline`.
    pub ack_at: u32,
}

impl MonitorFlow {
    /// Default-path flow control: the client's configured pipeline
    /// window is the single source of truth (no caller pvRequest to
    /// honor). `pipeline_size == 0` disables pipelining entirely,
    /// matching the pre-`MonitorFlow` `pipeline_size > 0` gate.
    ///
    /// A non-pipelined monitor still has a queue depth — pvxs's builder
    /// default `queueSize = 4` stands whatever `pipeline` is
    /// (`clientmon.cpp:52`), and it is what `stats()` reports. So the
    /// `pipeline_size == 0` arm keeps [`DEFAULT_PIPELINE_SIZE`] as the depth
    /// rather than reporting `0`.
    ///
    /// A window of 1 takes the same depth: servers refuse a pipelined
    /// `queueSize` below 2 (`servermon.cpp:533-540`), and
    /// [`Self::from_record_options`] applies the same `Q > 1` rule.
    pub fn window(pipeline_size: u32) -> Self {
        let queue_size = if pipeline_size > 1 {
            pipeline_size
        } else {
            DEFAULT_PIPELINE_SIZE
        };
        Self {
            pipeline: pipeline_size > 0,
            queue_size,
            ack_at: ack_threshold(queue_size),
        }
    }

    /// Derive flow control from a caller-supplied pvRequest's
    /// `record._options`, mirroring pvxs `MonitorBuilder::exec()`
    /// (`clientmon.cpp:761-808`): `pipeline` defaults false; `queueSize`
    /// is honored only when present, parseable, and `> 1`, otherwise the
    /// builder default stands; `ackAny` resolves to a percent of, or an
    /// absolute count within, the window. This is the structural fix for
    /// the custom-request path — the wire `pipeline`/`queueSize`/`nack`
    /// and the ACK cadence now share one origin instead of the wire
    /// coming from the request and the accounting from the builder
    /// default.
    ///
    /// `default_window` is the client's configured pipeline window
    /// (`PvaClientBuilder::pipeline_size`), used as the `queueSize`
    /// fallback the way pvxs uses its `MonitorBuilder` default of 4.
    ///
    /// Every option is read through the CONVERSION owner
    /// ([`crate::pvdata::convert`], the port's `Value::copyOut`), because that
    /// is what pvxs's `Value::as<T>()` is, never through its display string:
    ///
    /// * `pipeline` is `as(bool)`: bool, ANY non-zero integer or real is true
    ///   (`data.cpp:405`), while a STRING converts only as the exact tokens
    ///   `"true"`/`"false"` (`data.cpp:466-469`). `Int(2)` is true and `"yes"`
    ///   is not.
    /// * `queueSize` is `as(uint32)`, which casts a real and parses a string
    ///   with `parseTo<uint64_t>` = `stoull(s, &idx, 0)` — BASE 0. `"0x10"` is
    ///   16 and `Double(8.5)` is 8.
    /// * `ackAny` takes the percent branch only when
    ///   `ackAny.type()==TypeCode::String` (`clientmon.cpp:777`), and only
    ///   then reads the `"N%"` form.
    ///
    /// Note this is the CLIENT's conversion topology, which is NOT the
    /// server's: `servermon.cpp:556` runs the THROWING `ackAny.as<std::string>()`
    /// ahead of both branches, so a non-convertible `ackAny` resets the circuit
    /// there. The client's `type()==String` guard means nothing here can throw.
    pub fn from_record_options(
        record_options: &[(String, crate::pvdata::ScalarValue)],
        default_window: u32,
    ) -> Self {
        use crate::pvdata::{PvField, convert};
        // An option given twice goes out at its last value, so that is the one
        // the server negotiates.
        let last = |key: &str| {
            record_options
                .iter()
                .rfind(|(k, _)| k == key)
                .map(|(_, v)| v)
        };
        // The extractor only lifts SCALAR leaves out of `record._options`, so a
        // non-scalar option arrives as absent. That matches pvxs's outcome for
        // one: every `as<T>()` it would run on an array / struct is `NoConvert`,
        // and `as(x)` answers false, leaving the default in place.
        let get = |key: &str| last(key).map(|v| PvField::Scalar(v.clone()));

        // `clientmon.cpp:761-773` — `if(queueSize.as(Q) && Q>1) op->queueSize = Q;`
        // else keep the default. Resolved OUTSIDE any pipeline gate, exactly
        // where pvxs resolves it. A pipeline window must be >= 2, so a 0/1
        // configured default falls back to pvxs's 4.
        let fallback = if default_window > 1 {
            default_window
        } else {
            DEFAULT_PIPELINE_SIZE
        };
        let queue_size = get("queueSize")
            .and_then(|f| convert::as_u32(&f).ok())
            .filter(|&q| q > 1)
            .unwrap_or(fallback);

        // `clientmon.cpp:775` — `(void)options["pipeline"].as(op->pipeline);`
        // An absent or unconvertible value leaves the `false` default.
        let pipeline = get("pipeline")
            .and_then(|f| convert::as_bool(&f).ok())
            .unwrap_or(false);

        // `clientmon.cpp:777-808`. Resolved unconditionally, as pvxs does;
        // only a pipelined monitor ever consumes it.
        let ack_at = ack_at_from_request(last("ackAny"), queue_size);

        Self {
            pipeline,
            queue_size,
            ack_at,
        }
    }
}

/// pvxs `clientmon.cpp:777-808` — derive the ACK-refill threshold `ackAt`
/// from `record._options.ackAny` and the negotiated `queue_size`.
///
/// pvxs's order, which this mirrors exactly:
///
/// 1. `if(ackAny.type()==TypeCode::String)` — ONLY a string-STORED value can
///    take the percent branch, and only in the `"N%"` shape (`size()>1` and a
///    trailing `%`). The percent must land in `(0, 100]`, else pvxs throws to
///    its own `catch` and leaves `ackAt` at 0. Note the branch is chosen by
///    STORAGE, not by how the value happens to render.
/// 2. `if(ackAt==0) { if(ackAny.as(count)) ackAt = count; }` — the integer
///    conversion, run for EVERY storage including string. That is `as(uint32)`,
///    so a string parses BASE 0 (`"0x10"` → 16), a real casts (`Double(3.7)` →
///    3), and a bool converts (`true` → 1).
/// 3. `if(ackAt==0) ackAt = queueSize/2;` then clamp to `[1, queueSize]`.
///
/// The distinction between the string that FAILS the percent parse and one
/// that never had a `%` is invisible in the result: both fall through to step
/// 2, which re-reads the WHOLE string as an integer (`"50%"` fails that too),
/// then to the half-window default.
///
/// `queue_size` is always `>= 2` here (the caller's `Q > 1` filter and its
/// `>= 2` fallback), so the clamp cannot invert.
fn ack_at_from_request(ack_any: Option<&crate::pvdata::ScalarValue>, queue_size: u32) -> u32 {
    use crate::pvdata::{PvField, ScalarValue, convert};

    let mut ack_at: u32 = 0;
    if let Some(v) = ack_any {
        // Step 1 — `ackAny.type()==TypeCode::String`, the STORAGE test.
        if let ScalarValue::String(s) = v {
            let s = s.as_str_lossy();
            if s.len() > 1
                && let Some(pct) = s.strip_suffix('%')
                && let Ok(percent) = convert::parse_to_f64(pct)
                && percent > 0.0
                && percent <= 100.0
            {
                ack_at = (percent / 100.0 * queue_size as f64) as u32;
            }
        }
        // Step 2 — `ackAny.as(count)`, the conversion owner, every storage.
        if ack_at == 0
            && let Ok(count) = convert::as_u32(&PvField::Scalar(v.clone()))
        {
            ack_at = count;
        }
    }
    // Step 3.
    if ack_at == 0 {
        ack_at = queue_size / 2;
    }
    ack_at.clamp(1, queue_size)
}

/// The one owner of an op's end: every exit forgets the ioid, and an op the
/// server holds is sent its DESTROY_REQUEST at most once.
///
/// [`Self::done`] ends an op on the server's last reply or refusal through
/// [`OpEnd::Finish`]. Drop ends it any other way — a dropped
/// future, a timeout, a lost circuit — through [`OpEnd::Cancel`],
/// whether or not the INIT was answered. pvxs's client sends none before
/// the answer (`clientget.cpp:198-209`), which leaves the op on the server
/// until its channel closes; its server takes one at any stage
/// (`serverconn.cpp:297-321`).
/// A GET_FIELD's reply ends it on the server too, which leaves its Drop
/// nothing to destroy. [`Self::keep`] hands the ioid to the warm-GET cache
/// instead, and [`Self::hold`] to a two-phase PUT's caller.
pub(super) struct IoidGuard {
    server: Arc<super::server_conn::ServerConn>,
    ioid: u32,
    stage: OpStage,
    turn: Turn,
    /// Of a PUT whose caller is told of it: the circuit's reader asks for its
    /// readback then.
    told: Option<ToldEnd>,
}

#[cfg(test)]
thread_local! {
    /// How many requests this thread's ops made, sent or waiting their turn.
    pub(crate) static REQUESTS_MADE: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// When an op's next request goes out.
#[derive(Clone, Copy)]
enum Turn {
    /// At once: the op is no link's put.
    None,
    /// In its turn ([`ServerConn::send_in_turn`]), or past the places open
    /// ahead of it once it waited this long.
    Next(Duration),
    /// As [`Self::Next`], from a new place that [`PutOp::goes_first`] opens:
    /// it gave its own back, to wait for the put before it.
    Last(Duration),
    /// At once, the op's place kept for its DATA.
    Data(Duration),
}

#[derive(Clone, Copy)]
enum OpStage {
    /// Nothing sent: the server has not heard of the ioid.
    Unsent,
    /// The op's first request sent: the server holds the op, or will once
    /// it reads that far.
    Live,
    /// Ended, or handed to the warm-GET cache.
    Ended,
}

impl IoidGuard {
    fn new(server: Arc<super::server_conn::ServerConn>, ioid: u32) -> Self {
        Self {
            server,
            ioid,
            stage: OpStage::Unsent,
            turn: Turn::None,
            told: None,
        }
    }

    /// Queues the op's next request: `Some` when it waits its turn, until
    /// then at most.
    fn send(&self, sid: u32, frame: Vec<u8>) -> PvaResult<Option<Instant>> {
        #[cfg(test)]
        REQUESTS_MADE.set(REQUESTS_MADE.get() + 1);
        match self.turn {
            Turn::Next(bound) | Turn::Last(bound) => {
                let due = deadline_from_now(bound);
                let waits = (self.server).send_in_turn(sid, self.ioid, frame, Some(due))?;
                Ok(waits.then_some(due))
            }
            Turn::Data(_) => (self.server.send_in_turn(sid, self.ioid, frame, None)).map(|_| None),
            Turn::None => (self.server.send_for_channel_sync(sid, frame)).map(|()| None),
        }
    }

    /// The answer to its last request is not there at the time [`Self::send`]
    /// or [`PutOp::again`] set: the request goes out past the places it waits
    /// behind, one an op's task holds for good among them, and a place kept
    /// for the DATA goes back.
    fn overdue(&mut self) {
        match self.turn {
            Turn::None => {}
            Turn::Next(_) | Turn::Last(_) => self.server.pass_turns(self.ioid),
            Turn::Data(bound) => {
                self.server.leave_turn(self.ioid);
                self.turn = Turn::Next(bound);
            }
        }
    }

    fn end(&mut self, how: OpEnd) {
        // First, so the reader asks for no readback behind the op's DESTROY.
        self.told = None;
        match self.turn {
            Turn::None => self.server.end_op(self.ioid, how),
            _ => self.server.end_in_turn(self.ioid, how),
        }
    }

    /// The op's first request sent: its INIT, or a GET_FIELD.
    fn sent(&mut self) {
        self.stage = OpStage::Live;
    }

    /// End the op on the server's reply.
    fn done(&mut self) {
        match std::mem::replace(&mut self.stage, OpStage::Ended) {
            OpStage::Live => self.end(OpEnd::Finish),
            OpStage::Unsent | OpStage::Ended => self.end(OpEnd::Forget),
        }
    }

    /// `outcome`, after ending the op when it failed as pvxs ends one in
    /// `Done`: the server's refusal, or a PUT builder's error
    /// (`clientget.cpp:295-301`).
    fn done_on_err<T>(&mut self, outcome: PvaResult<T>) -> PvaResult<T> {
        if outcome.is_err() {
            self.done();
        }
        outcome
    }

    /// Leave the router slot and the server op to the warm-GET cache.
    fn keep(&mut self) {
        self.stage = OpStage::Ended;
    }

    /// Hand the op the server answered to its caller as a [`HeldIoid`].
    fn hold(self) -> HeldIoid {
        HeldIoid { op: self }
    }
}

/// A two-phase PUT in its caller's hands: pvxs's `autoExec(false)` op,
/// which an exec reply, a refusal included, returns to `Idle`
/// (`clientget.cpp:518-527`, `:573-582`). It has no [`IoidGuard::done`]:
/// its one end is the caller's release, `_cancel`, whose DESTROY is not
/// counted (`:201-203`).
struct HeldIoid {
    op: IoidGuard,
}

impl Drop for IoidGuard {
    fn drop(&mut self) {
        match std::mem::replace(&mut self.stage, OpStage::Ended) {
            OpStage::Ended => {}
            OpStage::Unsent => self.end(OpEnd::Forget),
            OpStage::Live => self.end(OpEnd::Cancel),
        }
    }
}

// ── GET ────────────────────────────────────────────────────────────────

/// A GET reply plus the leaves the SERVER marked in it.
///
/// A PVA data reply is `changed | value`: the server frames only the
/// leaves it assigned (`to_wire_valid`, `serverget.cpp:104`), and the
/// decoder zero-fills the rest. The zero-fill is invisible in the decoded
/// [`PvField`], so a consumer that must re-publish the reply — a gateway
/// forwarding an upstream read downstream — has to be told which leaves
/// were real. `marked` is that fact, as the reply's own changed bitset,
/// which a server re-framing the value takes as it is
/// (`SourceRead::marked_bits`); dropping it and re-framing a full mask
/// would put fabricated zeros on the wire for leaves the upstream never
/// sent.
#[derive(Debug, Clone)]
pub struct MarkedRead {
    /// Reply introspection (the GET-side descriptor), shared with the op
    /// that read it rather than copied per reply.
    pub desc: Arc<FieldDesc>,
    /// The decoded value.
    pub value: PvField,
    /// The reply's changed bitset, numbered against `desc`, or `None` for
    /// the whole structure: the root bit (0) was set, or the client filled
    /// the fields the reply left out from the op's earlier ones.
    pub marked: Option<BitSet>,
    /// The server that answered, pvxs `Result::peerName`
    /// (`clientget.cpp:568`): the channel may be bound elsewhere by now.
    pub server_addr: std::net::SocketAddr,
}

impl MarkedRead {
    /// The marked nodes as dot-separated field paths.
    pub fn marked_paths(&self) -> Option<Vec<String>> {
        let bits = self.marked.as_ref()?;
        Some(crate::pvdata::encode::changed_bitset_paths(
            &self.desc, bits,
        ))
    }
}

pub async fn op_get(
    channel: &Arc<Channel>,
    fields: &[&str],
    op_timeout: Duration,
) -> PvaResult<(FieldDesc, PvField)> {
    op_get_inner(channel, fields, None, op_timeout)
        .await
        .map(|r| (Arc::unwrap_or_clone(r.desc), r.value))
}

/// [`op_get`] for a caller that keeps only the value, which leaves the op's
/// shared descriptor uncopied.
pub(crate) async fn op_get_value(
    channel: &Arc<Channel>,
    op_timeout: Duration,
) -> PvaResult<PvField> {
    op_get_inner(channel, &[], None, op_timeout)
        .await
        .map(|r| r.value)
}

/// [`op_get`] keeping the reply's marked leaves — for a caller that
/// re-frames the value with a changed-bitset of its own (the PVA gateway).
pub async fn op_get_marked(
    channel: &Arc<Channel>,
    fields: &[&str],
    op_timeout: Duration,
) -> PvaResult<MarkedRead> {
    op_get_inner(channel, fields, None, op_timeout).await
}

/// [`op_get_raw`] keeping the reply's marked leaves. See [`MarkedRead`].
pub async fn op_get_raw_marked(
    channel: &Arc<Channel>,
    pv_req: &dyn EncodePvRequest,
    op_timeout: Duration,
) -> PvaResult<MarkedRead> {
    op_get_inner(channel, &[], Some(pv_req), op_timeout).await
}

/// `op_get` variant carrying a caller pvRequest (a
/// [`crate::pv_request::PvRequestExpr`] or a decoded [`PvField`]). Lets
/// callers feed `record[pipeline=true,queueSize=N]` etc. through the
/// convenience surface — pvxs `Context::get(name).pvRequest(...)` parity.
pub async fn op_get_raw(
    channel: &Arc<Channel>,
    pv_req: &dyn EncodePvRequest,
    op_timeout: Duration,
) -> PvaResult<(FieldDesc, PvField)> {
    op_get_inner(channel, &[], Some(pv_req), op_timeout)
        .await
        .map(|r| (Arc::unwrap_or_clone(r.desc), r.value))
}

/// Bound a resolve by `op_timeout`, for an op that is nothing but the
/// resolve (`pvconnect`). `Channel::ensure_active` has no timeout of its
/// own: `Initial` and `Reconnect` both stay pending until a
/// SEARCH_RESPONSE arrives (pvxs `Channel::disconnect` parity), so a
/// never-existed server would hang the caller forever. An op with phases
/// after the resolve resolves inside [`requeue_on_disconnect`]'s deadline
/// instead, which bounds them all. `pvmonitor*` loops use the bare
/// `ensure_active` because their cancel path is `SubscriptionHandle`
/// drop, not a timeout; so does `op_put_begin_unbounded`, which its owner
/// drops at the disconnect.
pub(crate) async fn ensure_active_with_op_timeout(
    channel: &Arc<Channel>,
    op_timeout: Duration,
) -> PvaResult<(Arc<super::server_conn::ServerConn>, u32)> {
    // Fast path: avoid allocating a timer future if the channel is already active.
    if let Some(active) = channel.try_get_active() {
        return Ok(active);
    }
    match epics_base_rs::runtime::task::timeout(op_timeout, channel.ensure_active()).await {
        Ok(result) => result,
        Err(_) => Err(PvaError::Timeout),
    }
}

/// The single re-queue owner: pvxs `OperationBase::disconnected`
/// (`clientimpl.h:62`), reached from `Channel::disconnect`
/// (`src/client.cpp:198-204`) on a circuit drop AND on a server-initiated
/// `CMD_DESTROY_CHANNEL`.
///
/// pvxs does not fail an in-flight one-shot when its channel goes away.
/// `GPROp::disconnected` (`clientget.cpp:380-404`) pushes the op back into
/// `chan->pending` and returns it to `Connecting`, the channel re-enters a
/// search bucket (`src/client.cpp:209-213`), and `Channel::createOperations`
/// (`src/client.cpp:120-146`) re-issues every pending op once the channel is
/// Active again; the caller's future stays pending across all of it. So here,
/// up to the command: pvxs also sends an `autoExec` PUT's or RPC's again
/// after it went out, which executes it twice when only the reply was lost.
/// Here it goes to a connection at most once, and [`CommandError`] carries
/// which side of that an attempt failed on.
///
/// `attempt` is re-run from the top, including its
/// `Channel::ensure_active` — that is what re-searches, since
/// `Channel::ensure_active` forces a fresh search once the server has
/// destroyed the SID. Only [`PvaError::Disconnected`] re-queues, a reply
/// that faulted the circuit ([`fault_circuit`]) among them, and for a command
/// only as [`CommandError::NotSent`]: a remote `Status` or an expired deadline
/// is the op's answer. `Disconnected` out of here therefore always means a
/// command that was sent.
///
/// `op_timeout` is the whole operation's budget, as pvxs waits once per op
/// (`client.cpp:288-299`): one deadline, fixed here, bounds every attempt
/// and every phase in it, so neither a server that keeps dropping the
/// channel nor one that answers each phase just in time outlasts it.
pub(crate) async fn requeue_on_disconnect<F, Fut, T, E>(
    channel: &Arc<Channel>,
    op_timeout: Duration,
    attempt: F,
) -> PvaResult<T>
where
    F: Fn() -> Fut,
    Fut: std::future::Future<Output = Result<T, E>>,
    E: AttemptError,
{
    use epics_base_rs::runtime::task::yield_now;
    let deadline = deadline_from_now(op_timeout);
    loop {
        if deadline <= Instant::now() {
            return Err(PvaError::Timeout);
        }
        match timeout_at(deadline, attempt()).await {
            Err(_) => return Err(PvaError::Timeout),
            Ok(Err(e)) if e.goes_again() => {
                debug!(
                    pv = %channel.pv_name,
                    "channel lost mid-op, no command sent — re-queueing"
                );
                // An attempt can fail without once suspending, and what ends
                // or replaces its circuit may need this thread to run.
                yield_now().await;
            }
            Ok(ended) => return ended.map_err(E::into),
        }
    }
}

/// What an attempt under [`requeue_on_disconnect`] fails with. The type
/// decides what may go again: an attempt that sends no command fails with
/// [`PvaError`], one that may send it with [`CommandError`].
pub(crate) trait AttemptError: Into<PvaError> {
    /// `e` ended the attempt ahead of its exec.
    fn before_exec(e: PvaError) -> Self;
    /// `e` ended the attempt with its exec queued on the circuit.
    fn after_exec(e: PvaError) -> Self;
    /// Whether a lost channel ended it and nothing would be done twice.
    fn goes_again(&self) -> bool;
}

impl AttemptError for PvaError {
    fn before_exec(e: PvaError) -> Self {
        e
    }

    fn after_exec(e: PvaError) -> Self {
        e
    }

    fn goes_again(&self) -> bool {
        matches!(self, PvaError::Disconnected)
    }
}

impl AttemptError for CommandError {
    fn before_exec(e: PvaError) -> Self {
        CommandError::NotSent(e)
    }

    fn after_exec(e: PvaError) -> Self {
        CommandError::Sent(e)
    }

    fn goes_again(&self) -> bool {
        matches!(self, CommandError::NotSent(PvaError::Disconnected))
    }
}

/// A failed command (a PUT or an RPC, which can change something on the
/// server) by whether it went out: one that did not can go again without
/// being executed twice.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum CommandError {
    /// Nothing went out: the op ended first, with its channel or circuit
    /// ([`PvaError::Disconnected`]), or the value is not of its type.
    #[error(transparent)]
    NotSent(PvaError),
    /// The command was queued on the circuit: the server refused it, or its
    /// answer was lost and it may have been executed.
    #[error("{}", after_sending(.0))]
    Sent(PvaError),
}

impl From<CommandError> for PvaError {
    fn from(e: CommandError) -> Self {
        match e {
            CommandError::NotSent(e) | CommandError::Sent(e) => e,
        }
    }
}

/// The text of `e` for a command that was sent.
fn after_sending(e: &PvaError) -> String {
    match e {
        PvaError::Disconnected => "channel disconnected after the command was sent; \
             it is not known whether it was executed"
            .into(),
        e => e.to_string(),
    }
}

async fn op_get_inner(
    channel: &Arc<Channel>,
    fields: &[&str],
    request: Option<&dyn EncodePvRequest>,
    op_timeout: Duration,
) -> PvaResult<MarkedRead> {
    let get = OneShotGet { fields, request };
    requeue_on_disconnect(channel, op_timeout, || op_get_attempt(channel, get)).await
}

/// One attempt of [`op_get_inner`]: the warm GET when the channel holds an
/// op opened with this GET's INIT pvRequest, else the cold op, which
/// caches the next warm GET.
async fn op_get_attempt(channel: &Arc<Channel>, get: OneShotGet<'_>) -> PvaResult<MarkedRead> {
    let (server, sid) = channel.ensure_active().await?;
    let order = server.byte_order();
    let pv_req = get.pv_request(order)?;

    if let Some(mut warm) = take_warm_get(channel, &server, sid, &pv_req) {
        let codec = PvaCodec {
            big_endian: matches!(order, ByteOrder::Big),
        };
        // A refusal is the caller's answer, as pvxs hands a refused re-exec
        // its RemoteError and keeps the op `Idle` (`clientget.cpp:520-526`):
        // neither pvxs nor this crate's server answers an ioid it forgot
        // (`serverget.cpp:421-428`), so a cold retry would run the source's
        // GET twice. The op is not kept, and its drop ends it as `_cancel`.
        if let Some(d) = try_warm_get(&server, &codec, &mut warm).await?? {
            let read = marked_read(&warm.intro, d, server.addr);
            channel.cached_get.lock().keep(warm);
            return Ok(read);
        }
    }
    one_shot_on(channel, server, sid, order, get, &pv_req, None).await
}

/// The GET through [`one_shot_on`]. `request` wins over `fields`; with
/// neither it is the default GET. Its success caches the warm GET.
#[derive(Clone, Copy)]
struct OneShotGet<'a> {
    fields: &'a [&'a str],
    request: Option<&'a dyn EncodePvRequest>,
}

impl<'a> OneShotOp for OneShotGet<'a> {
    type Request = std::borrow::Cow<'a, [u8]>;
    type Intro = Arc<FieldDesc>;
    type Out = MarkedRead;
    type Error = PvaError;
    const COMMAND: Command = Command::Get;
    const NAME: &'static str = "GET";

    fn pv_request(&self, order: ByteOrder) -> PvaResult<Self::Request> {
        Ok(match self.request {
            Some(req) => std::borrow::Cow::Owned(req.encode_pv_request(order)?),
            None if self.fields.is_empty() => std::borrow::Cow::Borrowed(sentinel_all_fields()),
            None => std::borrow::Cow::Owned(build_pv_request_fields(self.fields, order.is_big())),
        })
    }

    fn init_frame(codec: &PvaCodec, sid: u32, ioid: u32, pv_request: &[u8]) -> Vec<u8> {
        codec.build_get_init(sid, ioid, pv_request)
    }

    fn intro(init: Option<FieldDesc>) -> PvaResult<Arc<FieldDesc>> {
        reply_type(init, Self::NAME).map(Arc::new)
    }

    fn exec_frame(
        &self,
        codec: &PvaCodec,
        sid: u32,
        ioid: u32,
        _: ByteOrder,
        _: &Arc<FieldDesc>,
        _: Option<&PvField>,
    ) -> PvaResult<Vec<u8>> {
        Ok(codec.build_get(sid, ioid))
    }

    fn exec_reply(
        server: &ServerConn,
        sid: u32,
        frame: &Frame,
        intro: &Arc<FieldDesc>,
    ) -> Result<PvaResult<MarkedRead>, CircuitFault> {
        Ok(get_exec_reply(server, sid, frame, intro)?.map(|d| marked_read(intro, d, server.addr)))
    }

    /// Cache (sid, ioid, intro, pvRequest) so the next GET on this channel
    /// with the same INIT pvRequest can take the warm path: the op's slot is
    /// re-armed for it, and the server keeps the binding alive for our
    /// reuse.
    fn keep(
        &self,
        channel: &Arc<Channel>,
        op: &IoidGuard,
        sid: u32,
        intro: &Arc<FieldDesc>,
        pv_request: &[u8],
        read: &MarkedRead,
    ) -> bool {
        // A field option such as pvDatabase's `deadband` or `ignore` has
        // the op's later replies leave out changes, not only what is
        // unchanged.
        if self.request.is_some() && has_field_options(pv_request, op.server.byte_order()) {
            return false;
        }
        if !op.server.make_ioid_reusable(op.ioid) {
            return false;
        }
        channel.cached_get.lock().keep(super::channel::CachedGet {
            server: Arc::downgrade(&op.server),
            sid,
            ioid: op.ioid,
            intro: intro.clone(),
            sent: match &read.marked {
                Some(marks) => Sent::Marks(marks.clone()),
                None => Sent::Whole(read.value.clone()),
            },
            request: pv_request.into(),
        });
        true
    }
}

/// Whether an encoded pvRequest sets an option on a field
/// (`field(value[deadband=abs:1.0])`). The field tree is the request's
/// `field` structure, or without one the whole request, as pvDatabase's
/// `PVCopy::create` has it.
fn has_field_options(pv_request: &[u8], order: ByteOrder) -> bool {
    fn any(desc: &FieldDesc) -> bool {
        matches!(desc, FieldDesc::Structure { fields, .. }
            if fields.iter().any(|(name, member)| name == "_options" || any(member)))
    }
    let mut cur = std::io::Cursor::new(pv_request);
    let Ok(request) = crate::pvdata::encode::decode_type_desc(&mut cur, order) else {
        return false;
    };
    let field = match &request {
        FieldDesc::Structure { fields, .. } => fields.iter().find_map(|(name, member)| {
            (name == "field" && matches!(member, FieldDesc::Structure { .. })).then_some(member)
        }),
        _ => None,
    };
    any(field.unwrap_or(&request))
}

/// Take the channel's cached GET op opened with `pv_request`, if any.
pub(super) fn take_cached_get(
    channel: &Channel,
    pv_request: &[u8],
) -> Option<super::channel::CachedGet> {
    channel.cached_get.lock().take(pv_request)
}

/// [`take_cached_get`], if the op is still bound to the same (server, sid).
/// Lazy invalidation: a stale cache (different sid / dropped server /
/// disconnected) silently returns None and the caller falls through to the
/// cold path.
fn take_warm_get(
    channel: &Arc<Channel>,
    server: &Arc<super::server_conn::ServerConn>,
    sid: u32,
    pv_request: &[u8],
) -> Option<super::channel::CachedGet> {
    let cached = take_cached_get(channel, pv_request)?;
    let cached_server = cached.server.upgrade()?;
    if Arc::ptr_eq(&cached_server, server) && cached.sid == sid && server.is_alive() {
        Some(cached)
    } else {
        // Wrong server / sid: dropping `cached` ends its op.
        None
    }
}

/// Warm-GET fast path: send GET only (no INIT) and await its reply, which
/// takes the cold GET's own check ([`get_exec_reply`]); the inner error is
/// the server's refusal. A reply of another kind faults the circuit and the
/// GET re-queues.
async fn try_warm_get(
    server: &Arc<super::server_conn::ServerConn>,
    codec: &PvaCodec,
    warm: &mut super::channel::CachedGet,
) -> PvaResult<PvaResult<Option<OpDataResponse>>> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    server.arm_ioid_reusable(warm.ioid, tx)?;
    server.send_for_channel_sync(warm.sid, codec.build_get(warm.sid, warm.ioid))?;
    let frame = await_oneshot_frame(rx).await?;
    warm_exec_reply(server, warm, &frame)
}

/// A kept op's exec reply ([`get_exec_reply`]), completed from what the op
/// has [`Sent`]; `None` when only a fresh op's reply tells the fields it
/// leaves out.
pub(super) fn warm_exec_reply(
    server: &ServerConn,
    warm: &mut super::channel::CachedGet,
    frame: &Frame,
) -> PvaResult<PvaResult<Option<OpDataResponse>>> {
    let reply = get_exec_reply(server, warm.sid, frame, &warm.intro)?;
    Ok(reply.map(|mut d| {
        match &mut warm.sent {
            // Twice whole: this server sends the whole value each time, so
            // the copy is not needed.
            Sent::Whole(_) if d.changed.get(0) => warm.sent = Sent::Marks(d.changed.clone()),
            Sent::Whole(value) => {
                crate::pvdata::copy_marked(&warm.intro, &d.changed, 0, &d.value, value);
                d.value.clone_from(value);
                d.changed.set(0);
            }
            Sent::Marks(marks) if d.changed.covers(marks) => marks.union_with(&d.changed),
            Sent::Marks(_) => return None,
        }
        Some(d)
    }))
}

/// The complete value a [`PutSession`]'s readbacks have read. A server may
/// answer a later one with only the changes since the earlier one, so each
/// goes through [`Self::complete`], as pvxs keeps `info->prototype`
/// (`clientget.cpp:464-470`).
struct LastValue {
    value: Complete,
    /// Every leaf a reply of the op marked.
    marked: BitSet,
}

enum Complete {
    /// A data reply that marked all the replies before it did, undecoded: a
    /// server that sends its whole value each time sends no other.
    Reply(Frame),
    Merged(PvField),
}

impl LastValue {
    /// After the op's first data reply, which marked `marked`.
    fn of(reply: Frame, marked: BitSet) -> Self {
        Self {
            value: Complete::Reply(reply),
            marked,
        }
    }

    /// Fills the fields `d`, decoded from the op's next `reply`, left out
    /// with what the earlier replies brought. `d.changed` stays the reply's.
    fn complete(
        &mut self,
        intro: &FieldDesc,
        reply: Frame,
        d: &mut OpDataResponse,
    ) -> PvaResult<()> {
        let before = std::mem::replace(&mut self.value, Complete::Reply(reply));
        let whole = d.changed.covers(&self.marked);
        self.marked.union_with(&d.changed);
        if whole {
            return Ok(());
        }
        let mut value = match before {
            Complete::Merged(value) => value,
            Complete::Reply(reply) => match decode_op_response(&reply, Some(intro))? {
                OpResponse::Data(d) => d.value,
                other => unreachable!("kept as a data reply: {other:?}"),
            },
        };
        crate::pvdata::copy_marked(intro, &d.changed, 0, &d.value, &mut value);
        d.value.clone_from(&value);
        self.value = Complete::Merged(value);
        Ok(())
    }
}

/// The one check of a GET exec reply, cold or warm: pvxs takes only a data
/// reply for an op in `Exec` and faults the circuit on any other kind
/// (`clientget.cpp:487-503`). The inner error is the server's refusal: a
/// data-phase failure arrives as a status-only reply (the request subcmd
/// echoed, no bitset or value), which decodes to `OpResponse::Status`.
fn get_exec_reply(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
    intro: &FieldDesc,
) -> Result<PvaResult<OpDataResponse>, CircuitFault> {
    accept_op_reply(server, sid, frame, Some(intro), "GET data", |r| match r {
        OpResponse::Data(d) if d.status.is_success() => Ok(Ok(d)),
        OpResponse::Data(d) => Ok(Err(PvaError::RemoteError(d.status))),
        OpResponse::Status(s) => Ok(Err(PvaError::RemoteError(s.status))),
        other => Err(Box::new(other)),
    })
}

/// The one point where a GET/PUT/RPC op takes its reply: the frame decodes
/// and `take` finds it the kind the op's state expects ([`read_op_reply`]),
/// else the circuit faults (`clientget.cpp:456-494`). Only a reply
/// past both checks counts in the channel's receive bytes, where pvxs adds
/// it to `statRx` (`:496`).
fn accept_op_reply<T>(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
    intro: Option<&FieldDesc>,
    expected: impl std::fmt::Display,
    take: impl FnOnce(OpResponse) -> Result<T, Box<OpResponse>>,
) -> Result<T, CircuitFault> {
    let taken = read_op_reply(frame, intro, expected, take);
    let taken = taken.map_err(|why| fault_circuit(server, why))?;
    server.count_chan_rx(sid, frame);
    Ok(taken)
}

/// `frame` as `take` finds it, or why the circuit it came on is to fault: a
/// body that does not decode or another state's, as pvxs's `M.fault()`
/// (`clientget.cpp:456-493`). A failure `Status` is data, the op's own to
/// tell.
///
/// The type cache is empty: the circuit's reader has flattened every
/// 0xFD/0xFE marker against its own, in the INIT's descriptor and inside
/// `any` values
/// ([`flatten_type_cache_markers`](super::decode::flatten_type_cache_markers)),
/// so ops share no decode state whatever order they decode in.
fn read_op_reply<T>(
    frame: &Frame,
    intro: Option<&FieldDesc>,
    expected: impl std::fmt::Display,
    take: impl FnOnce(OpResponse) -> Result<T, Box<OpResponse>>,
) -> Result<T, String> {
    take(decode_op_response(frame, intro).map_err(|e| e.to_string())?)
        .map_err(|other| format!("expected {expected}, got {other:?}"))
}

fn marked_read(
    intro: &Arc<FieldDesc>,
    d: OpDataResponse,
    server_addr: std::net::SocketAddr,
) -> MarkedRead {
    // Root bit ⇒ `None` (whole structure), matching the gateway's
    // monitor-cache decode of the same wire field.
    MarkedRead {
        marked: (!d.changed.get(0)).then_some(d.changed),
        desc: intro.clone(),
        value: d.value,
        server_addr,
    }
}

// ── GET_FIELD (introspection only) ────────────────────────────────────

/// Fetch the channel's introspection (FieldDesc) without transferring
/// any value. pvxs `Context::info(name)` parity. Much cheaper than a
/// full GET for large PVs (NTNDArray, multi-MiB arrays) since the
/// server replies with descriptor bytes only — no value encoding,
/// no payload bandwidth proportional to the PV size.
///
/// `subfield` (typically the empty string) selects a sub-tree of the
/// channel's structure; pass "" for the root-level introspection.
pub async fn op_get_field(
    channel: &Arc<Channel>,
    subfield: &str,
    op_timeout: Duration,
) -> PvaResult<FieldDesc> {
    op_get_field_info(channel, subfield, op_timeout)
        .await
        .map(|info| info.desc)
}

/// A GET_FIELD reply and the server that answered it, pvxs
/// `Result::peerName` (`clientintrospect.cpp:167`): the channel may be bound
/// elsewhere by now.
#[derive(Debug, Clone)]
pub struct FieldInfo {
    pub desc: FieldDesc,
    pub server_addr: std::net::SocketAddr,
    /// The answering server's verified X.509 identity, on a `pvas://`
    /// circuit.
    pub server_identity: Option<crate::auth::X509Credentials>,
}

/// [`op_get_field`] keeping the server that answered.
pub async fn op_get_field_info(
    channel: &Arc<Channel>,
    subfield: &str,
    op_timeout: Duration,
) -> PvaResult<FieldInfo> {
    requeue_on_disconnect(channel, op_timeout, || {
        op_get_field_attempt(channel, subfield)
    })
    .await
}

/// One attempt of [`op_get_field_info`]; [`requeue_on_disconnect`] runs it
/// again from the top when the channel is lost mid-op.
async fn op_get_field_attempt(channel: &Arc<Channel>, subfield: &str) -> PvaResult<FieldInfo> {
    let (server, sid) = channel.ensure_active().await?;
    let order = server.byte_order();
    let big_endian = matches!(order, ByteOrder::Big);
    let codec = PvaCodec { big_endian };
    let (ioid, reply) = server.register_ioid_oneshot(sid, Command::GetField.code());
    let mut ioid_guard = IoidGuard::new(server.clone(), ioid);

    let req = codec.build_get_field(sid, ioid, subfield);
    server.send_for_channel(sid, req).await?;
    ioid_guard.sent();
    let frame = await_oneshot_frame(reply).await?;
    let resp = decode_get_field_or_reset(&server, &frame)?;
    // pvxs counts the reply once it decodes (`clientintrospect.cpp:151`).
    server.count_chan_rx(sid, &frame);
    if !resp.status.is_success() {
        return Err(PvaError::RemoteError(resp.status));
    }
    // pvxs hands a NULL type to the caller as an empty `Value`
    // (`clientintrospect.cpp:165-166`).
    Ok(FieldInfo {
        desc: reply_type(resp.introspection, "GET_FIELD")?,
        server_addr: server.addr,
        server_identity: server.server_identity().cloned(),
    })
}

// ── PUT ────────────────────────────────────────────────────────────────

pub async fn op_put(
    channel: &Arc<Channel>,
    value_str: &str,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, plain_put(value_str, None)).await
}

/// `op_put` variant carrying a caller pvRequest. Lets callers thread
/// `record[process=true]` (RPC-like blocking puts) or custom field-mask
/// selections through, typically built via
/// [`crate::pv_request::PvRequestBuilder::build`]. pvxs
/// `Context::put(name).pvRequest(...)` parity.
pub async fn op_put_raw(
    channel: &Arc<Channel>,
    pv_req: &dyn EncodePvRequest,
    value_str: &str,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, plain_put(value_str, Some(pv_req))).await
}

/// The put of a plain value. No get-first snapshot: the programmatic
/// single-value put stays one round trip, so an enum `.value` takes an index,
/// not a label.
pub(super) fn plain_put(
    value_str: &str,
    request: Option<&dyn EncodePvRequest>,
) -> impl OneShotOp<Out = ()> {
    built_put(
        request,
        without_present,
        move |intro: &FieldDesc, previous: Option<&PvField>| {
            build_put_value_mode(intro, PlainValue::Text(value_str), previous)
        },
    )
}

/// PUT that writes no field: the DATA phase carries an EMPTY changed
/// bitset, so no value bytes reach the wire and the server applies only
/// the INIT pvRequest's `record._options`.
///
/// This is the interoperable spelling of "make the remote record
/// process". pvxs implements no CMD_PROCESS handler at all — the
/// constant exists once, in `src/pvaproto.h:632`, and `ConnBase`'s
/// command switch (`src/conn.cpp:249-276`) drops an unrecognised command
/// to `default:`, which debug-logs and `evbuffer_drain`s the body
/// without replying. pvxs's own pvalink forward link is this PUT:
/// `pvaScanForward` calls `lchan->put(true)` (`pvxs/ioc/pvalink_lset.cpp:683`)
/// and `linkBuildPut` returns the prototype untouched when no link
/// staged a value (`ioc/pvalink_channel.cpp:127-184`), under a pvRequest
/// carrying `record._options.process = "true"`
/// (`ioc/pvalink_channel.cpp:257-263`).
pub async fn op_put_empty(
    channel: &Arc<Channel>,
    pv_req: &dyn EncodePvRequest,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, empty_put(pv_req)).await
}

/// [`op_put_empty`]'s op.
pub(super) fn empty_put(pv_req: &dyn EncodePvRequest) -> impl OneShotOp<Out = ()> {
    built_put(
        Some(pv_req),
        // Nothing is written, so no snapshot can inform the build.
        without_present,
        // The empty bitset is the payload: `encode_pv_field_with_bitset`
        // emits no bytes for an unset bit, so the member-less value only
        // satisfies the builder signature and never reaches the wire.
        |intro: &FieldDesc, _: Option<&PvField>| Ok((delta_root(intro), BitSet::new())),
    )
}

/// PUT the legacy pvAccessCPP positional bare-token form, classified
/// against the PUT prototype once the server returns it. Mirrors
/// `pvtoolsSrc/pvput.cpp:144-178`: a scalar-array `.value` drops the
/// first token (the compatibility length, ignored) and writes the
/// rest; a lone `[...]` token is the JSON-array `value=[...]` shortcut;
/// a scalar `.value` takes exactly one token (more than one is an
/// error, matching upstream's "Can't assign multiple values to
/// scalar"). Token classification is deferred to `built_put`
/// because the array-vs-scalar decision needs the prototype.
pub async fn op_put_tokens(
    channel: &Arc<Channel>,
    tokens: &[String],
    request: Option<&dyn EncodePvRequest>,
    op_timeout: Duration,
) -> PvaResult<()> {
    let tokens: Vec<&[u8]> = tokens.iter().map(String::as_bytes).collect();
    run_one_shot(channel, op_timeout, tokens_put(&tokens, request)).await
}

/// [`op_put_tokens`]'s op.
pub(super) fn tokens_put(
    tokens: &[&[u8]],
    request: Option<&dyn EncodePvRequest>,
) -> impl OneShotOp<Out = ()> {
    built_put(
        request,
        value_target_is_enum,
        move |intro: &FieldDesc, previous: Option<&PvField>| {
            build_put_value_mode(intro, PlainValue::Tokens(tokens), previous)
        },
    )
}

/// PUT the raw CLI value tokens, deferring every field-vs-bare
/// classification to the server PUT prototype. This is the single
/// prototype-aware classifier the `pvput-rs` CLI uses: a `field=value`
/// token is a field assignment only when `field` exists in the
/// prototype, otherwise it is a bare string value (when `.value` is a
/// string) or warned-and-ignored — exactly pvAccessCPP
/// `pvtoolsSrc/pvput.cpp:109-235`. No CLI-side guess is made before the
/// structure is known. When `request` is `None` the INIT pvRequest
/// selects all fields (pvAccessCPP's empty default request), so the
/// full writable prototype is available to classify against.
pub async fn op_put_args(
    channel: &Arc<Channel>,
    tokens: &[String],
    request: Option<&dyn EncodePvRequest>,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, args_put(tokens, request)).await
}

/// [`op_put_args`]'s op, of tokens that need not be UTF-8.
pub(super) fn args_put<T: AsRef<[u8]>>(
    tokens: &[T],
    request: Option<&dyn EncodePvRequest>,
) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        // Default to the select-all sentinel (not value-only) so the
        // server returns every writable field for classification,
        // matching pvAccessCPP's empty default request (pvutils.cpp:31).
        pv_request: move |order: ByteOrder| {
            Ok(match request {
                Some(req) => std::borrow::Cow::Owned(req.encode_pv_request(order)?),
                None => std::borrow::Cow::Borrowed(sentinel_all_fields()),
            })
        },
        fetch_present: value_target_is_enum,
        delta: move |intro: &FieldDesc, previous: Option<&PvField>| {
            build_put_from_args(intro, tokens, previous)
        },
    }
}

/// The parts of a one-call PUT that differ between the `op_put_*` entry
/// points; [`run_one_shot`] owns the rest. All run again on every attempt:
/// a re-queued op may land on a server of the other byte order, and its
/// value is rebuilt against the prototype the new channel returns. All
/// borrow the caller's arguments, so each attempt takes its own copy.
#[derive(Clone, Copy)]
struct OneShotPut<R, W, D> {
    /// The INIT pvRequest, for the server's byte order.
    pv_request: R,
    /// Whether this INIT prototype needs the present value before the
    /// delta is built.
    fetch_present: W,
    /// The value and the changed bitset that selects it, from the INIT
    /// prototype and, when fetched, the present value.
    delta: D,
}

/// [`OneShotPut::fetch_present`] for a delta built from the prototype alone.
fn without_present(_: &FieldDesc) -> bool {
    false
}

impl<R, Q, W, D> OneShotOp for OneShotPut<R, W, D>
where
    R: Fn(ByteOrder) -> PvaResult<Q> + Copy,
    Q: AsRef<[u8]> + Send + Sync,
    W: Fn(&FieldDesc) -> bool + Copy,
    D: Fn(&FieldDesc, Option<&PvField>) -> PvaResult<(PvField, BitSet)> + Copy,
{
    type Request = Q;
    type Intro = FieldDesc;
    type Out = ();
    type Error = CommandError;
    const COMMAND: Command = Command::Put;
    const NAME: &'static str = "PUT";

    fn pv_request(&self, order: ByteOrder) -> PvaResult<Q> {
        (self.pv_request)(order)
    }

    fn init_frame(codec: &PvaCodec, sid: u32, ioid: u32, pv_request: &[u8]) -> Vec<u8> {
        codec.build_put_init(sid, ioid, pv_request)
    }

    fn intro(init: Option<FieldDesc>) -> PvaResult<FieldDesc> {
        reply_type(init, Self::NAME)
    }

    fn fetch_present<'i>(&self, intro: &'i FieldDesc) -> Option<&'i FieldDesc> {
        (self.fetch_present)(intro).then_some(intro)
    }

    fn exec_frame(
        &self,
        _: &PvaCodec,
        sid: u32,
        ioid: u32,
        order: ByteOrder,
        intro: &FieldDesc,
        present: Option<&PvField>,
    ) -> PvaResult<Vec<u8>> {
        let (value, changed) = (self.delta)(intro, present)?;
        put_data_frame(sid, ioid, order, intro, &value, &changed)
    }

    fn exec_reply(
        server: &ServerConn,
        sid: u32,
        frame: &Frame,
        intro: &FieldDesc,
    ) -> Result<PvaResult<()>, CircuitFault> {
        put_done_reply(server, sid, frame, intro)
    }
}

/// What a GET or PUT brings to [`one_shot_on`]: the branches pvxs's `GPROp`
/// takes on its `op` (`clientget.cpp:110`). Every hook is sync, so the
/// engine stays one async body. Its types are `Send` here, as the future of an
/// `impl OneShotOp` is `Send` by these bounds alone.
pub(super) trait OneShotOp: Copy {
    type Request: AsRef<[u8]> + Send + Sync;
    /// The INIT prototype as the exec reply is decoded against it.
    type Intro: Send + Sync;
    type Out: Send;
    /// [`PvaError`] for an op that only reads.
    type Error: AttemptError + Send;
    /// The command the op's frames carry.
    const COMMAND: Command;
    /// The command, as the op's error texts name it.
    const NAME: &'static str;

    /// The INIT pvRequest, for the server's byte order.
    fn pv_request(&self, order: ByteOrder) -> PvaResult<Self::Request>;

    fn init_frame(codec: &PvaCodec, sid: u32, ioid: u32, pv_request: &[u8]) -> Vec<u8>;

    /// The INIT reply's type as the op holds it. A NULL type fails the op
    /// alone ([`reply_type`]).
    fn intro(init: Option<FieldDesc>) -> PvaResult<Self::Intro>;

    /// The type to read the present value against when the exec needs it
    /// first: pvxs's `GetOPut` phase, a PUT's alone.
    fn fetch_present<'i>(&self, _: &'i Self::Intro) -> Option<&'i FieldDesc> {
        None
    }

    fn exec_frame(
        &self,
        codec: &PvaCodec,
        sid: u32,
        ioid: u32,
        order: ByteOrder,
        intro: &Self::Intro,
        present: Option<&PvField>,
    ) -> PvaResult<Vec<u8>>;

    /// The exec reply. The outer error is a reply that faulted the circuit
    /// ([`fault_circuit`]); the inner result is the op's own outcome.
    fn exec_reply(
        server: &ServerConn,
        sid: u32,
        frame: &Frame,
        intro: &Self::Intro,
    ) -> Result<PvaResult<Self::Out>, CircuitFault>;

    /// Whether an op whose exec succeeded keeps its ioid, router slot and
    /// server op past this attempt instead of destroying them.
    fn keep(
        &self,
        _: &Arc<Channel>,
        _: &IoidGuard,
        _: u32,
        _: &Self::Intro,
        _: &[u8],
        _: &Self::Out,
    ) -> bool {
        false
    }
}

/// The one-call op: INIT, exec, completion and DESTROY on one ioid, as
/// pvxs's `GPROp` runs it (`clientget.cpp:110`), re-queued by
/// [`requeue_on_disconnect`] on a channel lost before the exec. The ioid's
/// [`IoidGuard`] releases its router slot on every exit but a kept op's.
async fn run_one_shot<O: OneShotOp>(
    channel: &Arc<Channel>,
    op_timeout: Duration,
    op: O,
) -> PvaResult<O::Out> {
    let place = PutPlace::take(&channel.put_line, op_timeout, Taken::AtFirstPoll);
    run_in_place(channel, op_timeout, op, &place).await
}

/// [`run_one_shot`] in the `place` its caller took.
pub(super) fn run_in_place<O: OneShotOp>(
    channel: &Arc<Channel>,
    op_timeout: Duration,
    op: O,
    place: &PutPlace,
) -> impl Future<Output = PvaResult<O::Out>> {
    requeue_on_disconnect(channel, op_timeout, move || {
        one_shot_attempt(channel, op, place)
    })
}

/// One attempt of [`run_in_place`].
async fn one_shot_attempt<O: OneShotOp>(
    channel: &Arc<Channel>,
    op: O,
    place: &PutPlace,
) -> Result<O::Out, O::Error> {
    let unsent = O::Error::before_exec;
    let (server, sid) = channel.ensure_active().await.map_err(unsent)?;
    let order = server.byte_order();
    let pv_req = op.pv_request(order).map_err(unsent)?;
    let pv_req = pv_req.as_ref();
    one_shot_on(channel, server, sid, order, op, pv_req, Some(place)).await
}

/// The op on the circuit and SID the attempt resolved, with its INIT
/// pvRequest encoded in `order`.
async fn one_shot_on<O: OneShotOp>(
    channel: &Arc<Channel>,
    server: Arc<ServerConn>,
    sid: u32,
    order: ByteOrder,
    op: O,
    pv_req: &[u8],
    place: Option<&PutPlace>,
) -> Result<O::Out, O::Error> {
    let big_endian = matches!(order, ByteOrder::Big);
    let codec = PvaCodec { big_endian };
    let (ioid, init_rx, mut reply_rx) = server.register_ioid_twoshot(sid, O::COMMAND.code());
    let mut ioid_guard = IoidGuard::new(server.clone(), ioid);
    let unsent = O::Error::before_exec;

    // INIT alone: the exec goes out only after the INIT reply lands. A pvxs
    // server dispatches every complete message in its receive buffer in one
    // pass (`ConnBase::bevRead`, conn.cpp:152-153), and an exec that finds
    // the op still `ServerOp::Creating` — a Source that does not connect
    // inline, a gateway or an un-`open()`ed `SharedPV` (sharedpv.cpp:243) —
    // gets the whole circuit reset with no MESSAGE and no Status
    // (serverget.cpp:429-434). The INIT reply is the proof the op left
    // `Creating`.
    server
        .send_for_channel_sync(sid, O::init_frame(&codec, sid, ioid, pv_req))
        .map_err(unsent)?;
    ioid_guard.sent();
    let init_frame = await_oneshot_frame(init_rx).await.map_err(unsent)?;
    let init = op_init_reply(&server, sid, &init_frame, O::NAME).map_err(|e| unsent(e.into()))?;
    let intro = ioid_guard
        .done_on_err(init.and_then(O::intro))
        .map_err(unsent)?;

    // A transport failure (send / timeout / malformed reply) fails the op:
    // a late snapshot reply on this op's ioid would desync the exec
    // done-frame await.
    let present = if let Some(desc) = op.fetch_present(&intro) {
        let readback_rx = std::mem::replace(&mut reply_rx, server.queue_ioid_reply(ioid));
        server
            .send_for_channel_sync(sid, codec.build_put_get(sid, ioid))
            .map_err(unsent)?;
        let snap_frame = await_oneshot_frame(readback_rx).await.map_err(unsent)?;
        let readback =
            put_readback_reply(&server, sid, &snap_frame, desc).map_err(|e| unsent(e.into()))?;
        Some(ioid_guard.done_on_err(readback).map_err(unsent)?.value)
    } else {
        None
    };

    let exec = op.exec_frame(&codec, sid, ioid, order, &intro, present.as_ref());
    let exec = ioid_guard.done_on_err(exec).map_err(unsent)?;
    let sent = match place {
        Some(place) => place.send(|| server.queue_for_channel(sid, exec)).await,
        None => server.send_for_channel_sync(sid, exec),
    };
    sent.map_err(unsent)?;

    let sent = O::Error::after_exec;
    let reply_frame = await_oneshot_frame(reply_rx).await.map_err(sent)?;
    let result = O::exec_reply(&server, sid, &reply_frame, &intro).map_err(|e| sent(e.into()))?;

    // Free the router slot before this attempt's frames: freed after them,
    // glibc's free lists cost a multi-field PUT 0.4% more instructions.
    if let Ok(out) = &result
        && op.keep(channel, &ioid_guard, sid, &intro, pv_req, out)
    {
        ioid_guard.keep();
    } else {
        ioid_guard.done();
    }
    drop(ioid_guard);
    result.map_err(sent)
}

/// An op's INIT reply. The outer error is a reply that faulted the circuit
/// ([`fault_circuit`]); the inner result is the prototype, `None` for no
/// type, or the server's refusal.
fn op_init_reply(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
    op: &str,
) -> Result<PvaResult<Option<FieldDesc>>, CircuitFault> {
    let init = accept_op_reply(
        server,
        sid,
        frame,
        None,
        format_args!("{op} INIT"),
        |r| match r {
            OpResponse::Init(i) => Ok(i),
            other => Err(Box::new(other)),
        },
    )?;
    if !init.status.is_success() {
        return Ok(Err(PvaError::RemoteError(init.status)));
    }
    Ok(Ok(init.introspection))
}

/// A PUT's `GetOPut` readback reply. pvxs reads the present value with a
/// CMD_PUT data-phase frame (`subcmd=0x40`, no value body) on the put's own
/// `ioid`, so the server returns it through the put's own pvRequest mask
/// before the exec (clientget.cpp:258,299-300,536). The outer error is a
/// reply that faulted the circuit ([`fault_circuit`]); the inner result is
/// the present value or the server's refusal, which ends the op
/// (`:520-529`).
fn put_readback_reply(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
    intro: &FieldDesc,
) -> Result<PvaResult<OpDataResponse>, CircuitFault> {
    accept_op_reply(
        server,
        sid,
        frame,
        Some(intro),
        "PUT readback",
        |r| match r {
            OpResponse::Data(d) => Ok(Ok(d)),
            OpResponse::Status(s) if s.subcmd & 0x40 != 0 => {
                Ok(Err(PvaError::RemoteError(s.status)))
            }
            other => Err(Box::new(other)),
        },
    )
}

/// A PUT's DATA frame: `value` as the delta `changed` selects against `intro`.
fn put_data_frame(
    sid: u32,
    ioid: u32,
    order: ByteOrder,
    intro: &FieldDesc,
    value: &PvField,
    changed: &BitSet,
) -> PvaResult<Vec<u8>> {
    let mut payload = crate::proto::FrameBuf::new();
    payload.put_u32(sid, order);
    payload.put_u32(ioid, order);
    payload.put_u8(0x00);
    changed.write_into(order, &mut payload);
    // pvxs `from_wire_valid` (serverget.cpp:451) decodes a BitSet delta —
    // only the fields whose bit is set. Encode consistently so a desync
    // does not corrupt the server-side decode.
    encode_pv_field_with_bitset(value, intro, changed, 0, order, &mut payload)?;
    Ok(payload.seal(false, order, Command::Put.code()))
}

/// A PUT's completion reply. The outer error is a reply that faulted the
/// circuit ([`fault_circuit`]); the inner result is the put's own outcome,
/// after which the op is destroyed.
fn put_done_reply(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
    intro: &FieldDesc,
) -> Result<PvaResult<()>, CircuitFault> {
    accept_op_reply(server, sid, frame, Some(intro), PUT_DONE, put_done)
}

const PUT_DONE: &str = "PUT done";

fn put_done(reply: OpResponse) -> Result<PvaResult<()>, Box<OpResponse>> {
    match reply {
        OpResponse::Status(s) if s.status.is_success() => Ok(Ok(())),
        OpResponse::Status(s) => Ok(Err(PvaError::RemoteError(s.status))),
        other => Err(Box::new(other)),
    }
}

/// PUT a single dotted-path field of the channel's structure (e.g.
/// `"alarm.severity"`, `"value"`, `"display.units"`). pvxs
/// `PutBuilder::set("path", val)` parity. Server receives a value
/// where only `field_path` carries the parsed string and every other
/// field is a default; the changed bitset has only the path's bit
/// set so the server applies just that one field.
///
/// pvRequest is forced to `field(<path>)` so the server INIT
/// negotiation matches the field layout we'll send.
pub async fn op_put_field(
    channel: &Arc<Channel>,
    field_path: &str,
    value_str: &str,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, field_put(field_path, value_str)).await
}

/// [`op_put_field`]'s op.
pub(super) fn field_put(field_path: &str, value_str: &str) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        // pvRequest selects exactly the target field so server-side bitset
        // bookkeeping aligns with the descriptor we'll get back.
        pv_request: move |order: ByteOrder| {
            Ok(if field_path.is_empty() {
                std::borrow::Cow::Borrowed(sentinel_all_fields())
            } else {
                std::borrow::Cow::Owned(build_pv_request_fields(&[field_path], order.is_big()))
            })
        },
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| {
            build_field_delta(
                intro,
                &[(field_path.to_string(), PutLeaf::Str(value_str.to_string()))],
            )
        },
    }
}

/// Clone the member each of `names` leads to out of a value tree.
fn value_at_path(root: &PvField, names: &[&str]) -> Option<PvField> {
    let mut at = root;
    for name in names {
        let PvField::Structure(s) = at else {
            return None;
        };
        at = s.get_field(name)?;
    }
    Some(at.clone())
}

/// The field at `bit` of a value tree of shape `desc`, if the tree has it.
fn field_at_bit<'a>(root: &'a PvField, desc: &FieldDesc, bit: usize) -> Option<&'a PvField> {
    if bit == 0 {
        return Some(root);
    }
    let (PvField::Structure(s), FieldDesc::Structure { fields, .. }) = (root, desc) else {
        return None;
    };
    let (at, bit) = member_with_bit(fields, bit)?;
    let held = Pairing::default().find(fields, at, &s.fields)?;
    field_at_bit(&s.fields[held].1, &fields[at].1, bit)
}

/// Write what `leaf` makes of the field at `bit` of a value tree of shape
/// `desc`, if the tree has it, over what is there with [`write_over`], adding
/// each member on the way that the tree lacks: whether it made anything. An
/// `Err` leaves the tree as it was.
fn assign_at_bit(
    root: &mut PvField,
    desc: &FieldDesc,
    bit: usize,
    leaf: impl FnOnce(Option<&PvField>) -> PvaResult<Option<PvField>>,
) -> PvaResult<bool> {
    if bit == 0 {
        let made = leaf(Some(root))?;
        return Ok(made.map(|made| write_over(root, desc, made)).is_some());
    }
    if let (PvField::Structure(s), FieldDesc::Structure { fields, .. }) = (root, desc)
        && let Some((at, bit)) = member_with_bit(fields, bit)
    {
        let (name, desc) = &fields[at];
        if let Some(held) = Pairing::default().find(fields, at, &s.fields) {
            return assign_at_bit(&mut s.fields[held].1, desc, bit, leaf);
        }
        let made = leaf(None)?.map(|made| (name.clone(), with_at_bit(desc, bit, made)));
        let any = made.is_some();
        s.fields.extend(made);
        return Ok(any);
    }
    Ok(leaf(None)?.is_some())
}

/// A value tree of shape `desc` that has `leaf` at `bit` and nothing beside.
fn with_at_bit(desc: &FieldDesc, bit: usize, leaf: PvField) -> PvField {
    if bit == 0 {
        return leaf;
    }
    let mut root = delta_root(desc);
    if let (PvField::Structure(s), FieldDesc::Structure { fields, .. }) = (&mut root, desc)
        && let Some((at, bit)) = member_with_bit(fields, bit)
    {
        let (name, desc) = &fields[at];
        (s.fields).push((name.clone(), with_at_bit(desc, bit, leaf)));
    }
    root
}

/// Write `leaf` over `dst`, a field of shape `desc`. A structure goes member
/// by member, so no assignment removes a member another wrote, as pvxs's
/// struct-to-struct `copyIn` fills members and removes none
/// (`data.cpp:731-760`); anything else replaces `dst`. Kept out of line:
/// inlined into its caller, it cost a one-field PUT +0.4-0.6% cycles.
#[inline(never)]
fn write_over(dst: &mut PvField, desc: &FieldDesc, leaf: PvField) {
    let (PvField::Structure(to), FieldDesc::Structure { fields, .. }) = (&mut *dst, desc) else {
        *dst = leaf;
        return;
    };
    let PvField::Structure(mut src) = leaf else {
        *dst = leaf;
        return;
    };
    let (mut typed, mut held) = (Pairing::default(), Pairing::default());
    for i in 0..src.fields.len() {
        let Some(at) = typed.find(&src.fields, i, fields) else {
            continue;
        };
        let member = std::mem::replace(&mut src.fields[i].1, PvField::Null);
        match held.find(fields, at, &to.fields) {
            Some(k) => write_over(&mut to.fields[k].1, &fields[at].1, member),
            None => to.fields.push((fields[at].0.clone(), member)),
        }
    }
}

/// The value a PUT delta's assignments go into: the prototype's structure
/// with no members, or a leaf prototype's default. A member left out is
/// never read, because the encoder looks a member up only once its bits
/// test set (`encode_marked`).
fn delta_root(desc: &FieldDesc) -> PvField {
    match desc {
        FieldDesc::Structure { struct_id, .. } => PvField::Structure(PvStructure::new(struct_id)),
        _ => crate::pvdata::encode::default_value_for(desc),
    }
}

/// PUT multiple `field=value` assignments as a single delta. Mirrors
/// pvxs `pvxput` (`tools/put.cpp:115-134`): build from the channel
/// prototype, assign every requested field by dotted path, and mark
/// only the assigned fields in the changed BitSet. `request`
/// supplies the INIT pvRequest (e.g. `-r record[process=true]`); when
/// `None`, the request selects exactly the assigned field paths.
///
/// one prototype-based PUT, not one round-trip per field and
/// not a single string concatenated into `.value`.
///
/// Text leaves only — each value is parsed against its target
/// descriptor. Use [`op_put_fields_typed`] to assign already-typed
/// pvData payloads (e.g. typed arrays staged by pvalink OUT links).
pub async fn op_put_fields(
    channel: &Arc<Channel>,
    assignments: &[(String, String)],
    request: Option<&dyn EncodePvRequest>,
    op_timeout: Duration,
) -> PvaResult<()> {
    let typed = text_leaves(assignments);
    run_one_shot(channel, op_timeout, fields_put(&typed, request)?).await
}

/// The leaves of an [`op_put_fields`].
pub(super) fn text_leaves(assignments: &[(String, String)]) -> Vec<(String, PutLeaf)> {
    assignments
        .iter()
        .map(|(p, v)| (p.clone(), PutLeaf::Str(v.clone())))
        .collect()
}

/// PUT multiple field assignments as a single delta, with each leaf
/// either a parsed text value or an already-typed pvData payload (see
/// [`PutLeaf`]). The typed counterpart of [`op_put_fields`]: a typed
/// leaf is placed into the selected descriptor without serializing
/// through `Display`/`ScalarValue::parse`, so a scalar array keeps its
/// element type and byte content. pvxs `linkBuildPut` combined
/// sibling-field PUT parity (`pvxs/ioc/pvalink_channel.cpp:127-184`).
pub async fn op_put_fields_typed(
    channel: &Arc<Channel>,
    assignments: &[(String, PutLeaf)],
    request: Option<&dyn EncodePvRequest>,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, fields_put(assignments, request)?).await
}

/// The op of [`op_put_fields`] and [`op_put_fields_typed`]: INIT with the
/// caller's `request` or one derived from the assigned paths, and the delta
/// built from the prototype by [`build_field_delta`].
pub(super) fn fields_put(
    assignments: &[(String, PutLeaf)],
    request: Option<&dyn EncodePvRequest>,
) -> PvaResult<impl OneShotOp<Out = ()>> {
    if assignments.is_empty() {
        return Err(PvaError::InvalidValue("no field assignments".into()));
    }
    Ok(OneShotPut {
        pv_request: move |order: ByteOrder| match request {
            Some(req) => req.encode_pv_request(order),
            None => {
                let paths: Vec<&str> = assignments.iter().map(|(p, _)| p.as_str()).collect();
                Ok(build_pv_request_fields(&paths, order.is_big()))
            }
        },
        // Build the delta from the prototype default, marking only the
        // assigned fields' bits. Shared with the deferred CLI token
        // classifier (`build_put_from_args`) so both produce identical wire
        // deltas for the same assignments.
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| build_field_delta(intro, assignments),
    })
}

/// PUT a single dotted-path field using a caller-provided pvRequest.
/// Like [`op_put_field`] but INIT uses the `pv_req` supplied by the
/// caller (typically `field() record[process=..,block=..]`) instead of
/// a derived `field(<path>)` selector. The DATA phase still targets
/// `field_path` exclusively. `field_path` must be non-empty.
///
/// pvxs parity: `pvxs/ioc/pvalink_channel.cpp:31-38` (putReq template carries
/// record options) + `linkBuildPut:138` (field targeting via
/// `top[fieldName]`).
pub async fn op_put_field_with_request(
    channel: &Arc<Channel>,
    field_path: &str,
    pv_req: &dyn EncodePvRequest,
    value_str: &str,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(
        channel,
        op_timeout,
        field_put_with_request(field_path, pv_req, value_str),
    )
    .await
}

/// [`op_put_field_with_request`]'s op.
pub(super) fn field_put_with_request(
    field_path: &str,
    pv_req: &dyn EncodePvRequest,
    value_str: &str,
) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        pv_request: move |order: ByteOrder| pv_req.encode_pv_request(order),
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| {
            build_field_delta(
                intro,
                &[(field_path.to_string(), PutLeaf::Str(value_str.to_string()))],
            )
        },
    }
}

/// PUT a pre-built [`PvField`] into a single dotted-path field of the
/// channel's structure, using a caller-provided pvRequest. Combines
/// the typed-value path of [`op_put_value_raw`] with the
/// field-targeting of [`op_put_field_with_request`]: the typed
/// `value` is placed at `field_path` and only that path's bit is set
/// in the changed BitSet.
///
/// `field_path` must be non-empty. If the introspected leaf at
/// `field_path` is itself an NT-style structure with a `value`
/// sub-field, the typed `value` is placed at `<field_path>.value` —
/// mirroring pvxs `linkBuildPut` (`pvxs/ioc/pvalink_channel.cpp:138-143`):
/// `auto value(top[fieldName]); if(struct) value = value["value"]`.
///
/// pvxs parity: `pvxs/ioc/pvalink_channel.cpp:127-180` typed array/scalar PUT
/// into the link's `fieldName` target.
pub async fn op_put_value_field_with_request(
    channel: &Arc<Channel>,
    field_path: &str,
    pv_req: &dyn EncodePvRequest,
    value: &PvField,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(
        channel,
        op_timeout,
        value_field_put(field_path, pv_req, value),
    )
    .await
}

/// [`op_put_value_field_with_request`]'s op.
pub(super) fn value_field_put(
    field_path: &str,
    pv_req: &dyn EncodePvRequest,
    value: &PvField,
) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        pv_request: move |order: ByteOrder| pv_req.encode_pv_request(order),
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| {
            let (target, _) = typed_put_target(intro, field_path)?;
            let (mut delta, mut changed) = (delta_root(intro), BitSet::new());
            let leaf = PutLeaf::Typed(value.clone());
            assign_field(intro, &mut delta, &mut changed, target, &leaf)?;
            Ok((delta, changed))
        },
    }
}

/// The field a typed PUT to `field_path` writes, as pvxs `linkBuildPut` finds
/// it (`pvalink_channel.cpp:138-154`), and the names it is below that path: a
/// structure with a `value` sub-field drills into it, and an `enum_t` there
/// drills into its `index`.
pub(crate) fn typed_put_target<'a>(
    intro: &'a FieldDesc,
    field_path: &str,
) -> PvaResult<((usize, &'a FieldDesc), Vec<&'static str>)> {
    let named: Vec<&str> = field_path.split('.').collect();
    let mut target = put_target(intro, &named)?;
    let mut drilled = Vec::new();
    for name in ["value", "index"] {
        let (bit, FieldDesc::Structure { struct_id, fields }) = target else {
            break;
        };
        if name == "index" && struct_id != "enum_t" {
            break;
        }
        if let Some(at) = member_named(fields, name)? {
            target = (bit + member_bit(fields, at), &fields[at].1);
            drilled.push(name);
        }
    }
    if drilled.is_empty() {
        // Empty names are passed over only on the way to a drilled one.
        target = put_target(intro, &[field_path])?;
    }
    Ok((target, drilled))
}

/// The path of the field a typed PUT to `field_path` writes, to be shown or
/// given to [`PutOp::send_fields_typed`]: a structure with a `value` sub-field
/// drills into it, and an `enum_t` there drills into its `index`.
pub fn effective_typed_put_path(intro: &FieldDesc, field_path: &str) -> String {
    match typed_put_target(intro, field_path) {
        Ok((_, drilled)) if !drilled.is_empty() => {
            let named = field_path.split('.').filter(|name| !name.is_empty());
            named.chain(drilled).collect::<Vec<_>>().join(".")
        }
        _ => field_path.to_string(),
    }
}

/// The delta a whole-value PUT sends: `value` assigned through
/// [`build_field_delta`] from a bare leaf, or from the `value` member of a
/// structure given whole, so it meets the same field rule as every
/// addressed PUT; a prototype without `value` takes either at its root.
fn value_put_delta(intro: &FieldDesc, value: &PvField) -> PvaResult<(PvField, BitSet)> {
    let (path, leaf) = match (intro.bit_for_path("value"), value) {
        (None, _) => ("", value),
        (Some(_), PvField::Structure(s)) => {
            let at = member_named(&s.fields, "value")?.ok_or_else(|| {
                PvaError::InvalidValue("whole-value PUT structure has no 'value' member".into())
            })?;
            ("value", &s.fields[at].1)
        }
        (Some(_), _) => ("value", value),
    };
    build_field_delta(intro, &[(path.to_string(), PutLeaf::Typed(leaf.clone()))])
}

/// PUT a pre-built [`PvField`] (typed-NT path). Skips the
/// string-form round-trip used by [`op_put`] / [`op_put_raw`] —
/// `value` is encoded directly against the server-supplied
/// introspection. The caller's typed-NT shape MUST match the
/// server's introspection at the wire level; mismatch surfaces as
/// the standard "PUT failed" status from the server.
///
/// Used by [`crate::client_native::context::PvaClient::pvput_typed`].
pub async fn op_put_value(
    channel: &Arc<Channel>,
    value: &PvField,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, value_put(value)).await
}

/// [`op_put_value`]'s op.
pub(super) fn value_put(value: &PvField) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        pv_request: move |order: ByteOrder| Ok(build_pv_request_value_only(order.is_big())),
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| value_put_delta(intro, value),
    }
}

/// PUT a pre-built [`PvField`] with a caller-provided pvRequest.
/// Like [`op_put_value`] but INIT uses the caller's `pv_req`
/// (for `record._options` like `process` / `block`) instead of the
/// default `field(value)` selector. DATA still targets the `"value"`
/// bit. pvxs `pvxs/ioc/pvalink_channel.cpp:268` parity for typed OUT arrays.
pub async fn op_put_value_raw(
    channel: &Arc<Channel>,
    pv_req: &dyn EncodePvRequest,
    value: &PvField,
    op_timeout: Duration,
) -> PvaResult<()> {
    run_one_shot(channel, op_timeout, value_put_with_request(pv_req, value)).await
}

/// [`op_put_value_raw`]'s op.
pub(super) fn value_put_with_request(
    pv_req: &dyn EncodePvRequest,
    value: &PvField,
) -> impl OneShotOp<Out = ()> {
    OneShotPut {
        pv_request: move |order: ByteOrder| pv_req.encode_pv_request(order),
        fetch_present: without_present,
        delta: move |intro: &FieldDesc, _: Option<&PvField>| value_put_delta(intro, value),
    }
}

/// The op of a PUT whose value the caller builds. The value to send is produced by `build_value` *after* the server returns the
/// prototype introspection, so callers whose value parsing depends on
/// the prototype (e.g. the legacy positional array form, where
/// "scalar array" vs "scalar" decides whether the first token is a
/// length to drop) get the prototype before they commit. `build_value`
/// runs synchronously between the INIT reply and the DATA send — no
/// await crosses it.
///
/// When `wants_previous(&intro)` is true, a get-first snapshot is fetched
/// between INIT and the build and handed to `build_value` as
/// `Some(&previous)`. pvput always issues the PUT with get=true
/// (pvput.cpp:409) so it can resolve an enum write by choice label
/// (pvput.cpp:186-188); here the snapshot is fetched only for the
/// prototypes that need it, so an ordinary scalar PUT keeps its single
/// round trip and a write-only PV is not gated on a GET. The snapshot rides
/// the put's own op as pvxs's `GPROp::GetOPut` phase (`subcmd=0x40` on the
/// same `ioid`), not a separate `ChannelGet`. A snapshot the server refuses
/// fails the op with that refusal before the builder runs, as pvxs ends a
/// refused `GetOPut` (`clientget.cpp:520-529`). A transport failure (send /
/// timeout / malformed reply) fails the op too, because the snapshot shares
/// the op's ioid and a late reply would desync the exec await.
pub(super) fn built_put<W, D>(
    request: Option<&dyn EncodePvRequest>,
    wants_previous: W,
    build_value: D,
) -> impl OneShotOp<Out = ()>
where
    W: Fn(&FieldDesc) -> bool + Copy,
    D: Fn(&FieldDesc, Option<&PvField>) -> PvaResult<(PvField, BitSet)> + Copy,
{
    OneShotPut {
        pv_request: move |order: ByteOrder| match request {
            Some(req) => req.encode_pv_request(order),
            None => Ok(build_pv_request_value_only(order.is_big())),
        },
        fetch_present: wants_previous,
        delta: build_value,
    }
}

// ── Two-phase PUT ──────────────────────────────────────────────────────

/// A PUT held open between its INIT (plus the optional `GetOPut` readback)
/// and its DATA phase, for a caller that builds the value outside the
/// library — a binding assigning fields under its own interpreter lock —
/// and still wants the readback on the put's own op rather than a
/// separate GET. This is pvxs's two-phase application API
/// (`PutBuilder::fetchPresent` + `build`, client.h), and it keeps pvxs's
/// rule for it: [`op_put_begin`] is re-queued on a lost circuit like every
/// other op, [`PutOp::commit`] is not (`clientget.cpp:380-404`,
/// `state==Exec && !autoExec`) — a circuit lost between the phases answers
/// [`PvaError::Disconnected`] and the caller decides whether to begin again.
/// `op_put_begin_unbounded`'s op is neither re-queued nor timed.
///
/// Dropping an uncommitted `PutOp` sends DESTROY_REQUEST and releases the
/// ioid through its `HeldIoid`.
pub struct PutOp {
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    ioid: u32,
    stream: mpsc::UnboundedReceiver<Reply>,
    held: HeldIoid,
    order: ByteOrder,
    intro: Arc<FieldDesc>,
    present: Option<(PvField, BitSet)>,
    /// `None` for `op_put_begin_unbounded`'s op.
    op_timeout: Option<Duration>,
    /// Held as pvxs's `OperationBase::chan` is (`clientimpl.h:50`): the
    /// cache sweep collects only a channel no op holds.
    channel: Arc<Channel>,
    /// The SID's, as the op began.
    binding: Arc<Binding>,
}

/// A put op, by its SID's binding on its circuit.
#[derive(Clone)]
pub(crate) struct OpLife {
    circuit: Arc<std::sync::atomic::AtomicBool>,
    binding: Arc<Binding>,
    op: (std::sync::Weak<ServerConn>, u32),
}

impl OpLife {
    pub(crate) fn is_alive(&self) -> bool {
        self.circuit.load(Ordering::SeqCst) && !self.binding.is_destroyed()
    }

    /// End the link put now, its DESTROY_REQUEST queued when this returns,
    /// behind its DATA if that waits its turn, though its owner still waits on
    /// it. One that has ended sends nothing.
    pub(crate) fn cancel(&self) {
        if let Some(server) = self.op.0.upgrade() {
            server.end_in_turn(self.op.1, OpEnd::Cancel);
        }
    }
}

#[cfg(test)]
impl OpLife {
    /// A binding of its own on `circuit`.
    pub(crate) fn for_test(circuit: Arc<std::sync::atomic::AtomicBool>) -> Self {
        Self {
            circuit,
            binding: Arc::default(),
            op: Default::default(),
        }
    }

    /// Another op, `ioid`, on this one's binding.
    pub(crate) fn op_for_test(&self, ioid: u32) -> Self {
        Self {
            op: (Default::default(), ioid),
            ..self.clone()
        }
    }

    pub(crate) fn ioid(&self) -> u32 {
        self.op.1
    }

    pub(crate) fn same_binding(&self, other: &OpLife) -> bool {
        Arc::ptr_eq(&self.binding, &other.binding)
    }
}

impl std::fmt::Debug for PutOp {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PutOp")
            .field("sid", &self.sid)
            .field("ioid", &self.ioid)
            .field("present", &self.present.is_some())
            .finish()
    }
}

/// Open a PUT: INIT with `request` (`None` selects every field, as pvxs
/// `Put` with no pvRequest does — the DATA frame's changed bitset says what
/// is written), and when `fetch_present` the `GetOPut` readback on the same
/// ioid (`subcmd=0x40`, pvxs `clientget.cpp:299-300`). A readback the
/// server refuses ends the op with that refusal.
pub async fn op_put_begin(
    channel: &Arc<Channel>,
    request: Option<&crate::pv_request::PvRequestExpr>,
    fetch_present: bool,
    op_timeout: Duration,
) -> PvaResult<PutOp> {
    op_put_begin_told(channel, request, fetch_present, op_timeout, None).await
}

/// [`op_put_begin`] for a caller that is `told` of its replies
/// ([`PvaClient::pvput_begin_told`](super::PvaClient::pvput_begin_told)).
pub(crate) async fn op_put_begin_told(
    channel: &Arc<Channel>,
    request: Option<&crate::pv_request::PvRequestExpr>,
    fetch_present: bool,
    op_timeout: Duration,
    told: Option<&PutTold>,
) -> PvaResult<PutOp> {
    requeue_on_disconnect(channel, op_timeout, || {
        let request = request.map(|r| r as &dyn EncodePvRequest);
        let attempt = op_put_begin_attempt(channel, request, fetch_present, Some(op_timeout), told);
        async { attempt.await.map_err(PvaError::from) }
    })
    .await
}

/// [`op_put_begin`] with no deadline and no re-queue, its [`PutOp::commit`]
/// untimed too: for an owner that itself ends the put or begins it again
/// when the circuit is lost, the event a re-queue would wait out. pvxs's
/// client puts carry no deadline.
pub(crate) async fn op_put_begin_unbounded(
    channel: &Arc<Channel>,
    request: Option<&crate::pv_request::PvRequestExpr>,
    fetch_present: bool,
) -> Result<PutOp, PutEnd> {
    op_put_begin_attempt(
        channel,
        request.map(|r| r as &dyn EncodePvRequest),
        fetch_present,
        None,
        None,
    )
    .await
}

/// One attempt of [`op_put_begin`]; [`requeue_on_disconnect`] runs it again
/// from the top when the channel is lost mid-INIT or mid-readback, and
/// bounds it. `commit_timeout` is the [`PutOp`]'s own, for its commit.
async fn op_put_begin_attempt(
    channel: &Arc<Channel>,
    request: Option<&dyn EncodePvRequest>,
    fetch_present: bool,
    commit_timeout: Option<Duration>,
    told: Option<&PutTold>,
) -> Result<PutOp, PutEnd> {
    let at = channel.ensure_active().await?;
    let claimed = match told {
        None => PutClaim::new(channel.clone(), at, None),
        Some(told) => PutClaim::told(channel.clone(), at, told, fetch_present),
    };
    (claimed.begin(request, fetch_present, commit_timeout, || {})).await
}

/// A PUT op with nothing sent yet. A link put claims its own where it starts,
/// ahead of the task that sends it: with it goes the place of its INIT among
/// its circuit's requests.
pub(crate) struct PutClaim {
    channel: Arc<Channel>,
    server: Arc<ServerConn>,
    sid: u32,
    stream: mpsc::UnboundedReceiver<Reply>,
    op: IoidGuard,
    /// Of a put that asks again, when its readback is late.
    late: Option<Instant>,
}

impl PutClaim {
    /// `turn` is of a link's put: [`Turn::Next`]'s, and the place of its
    /// first request.
    pub(crate) fn new(
        channel: Arc<Channel>,
        (server, sid): (Arc<ServerConn>, u32),
        turn: Option<(Duration, Number)>,
    ) -> Self {
        let (ioid, stream) = match turn {
            Some((_, at)) => server.register_ioid_in_turn(sid, Command::Put.code(), Some(at)),
            None => server.register_ioid_stream(sid, Command::Put.code()),
        };
        let mut op = IoidGuard::new(server.clone(), ioid);
        op.turn = turn.map_or(Turn::None, |(bound, _)| Turn::Next(bound));
        Self {
            channel,
            server,
            sid,
            stream,
            op,
            late: None,
        }
    }

    /// Of a put whose caller is `told` of it.
    fn told(
        channel: Arc<Channel>,
        (server, sid): (Arc<ServerConn>, u32),
        told: &PutTold,
        fetch_present: bool,
    ) -> Self {
        let (ioid, stream, told) = server.register_put_told(sid, told.clone(), fetch_present);
        let mut op = IoidGuard::new(server.clone(), ioid);
        op.told = Some(told);
        Self {
            channel,
            server,
            sid,
            stream,
            op,
            late: None,
        }
    }

    pub(super) fn at(&self) -> OpAt {
        (Arc::downgrade(&self.server), self.op.ioid)
    }

    /// See [`op_put_begin_attempt`].
    pub(crate) async fn begin(
        self,
        request: Option<&dyn EncodePvRequest>,
        fetch_present: bool,
        commit_timeout: Option<Duration>,
        reads: impl FnOnce(),
    ) -> Result<PutOp, PutEnd> {
        let PutClaim {
            channel,
            server,
            sid,
            mut stream,
            op: mut ioid_guard,
            late,
        } = self;
        let ioid = ioid_guard.ioid;
        // `Channel::activate` registers the binding before the channel is
        // active: none is a channel letting its SID go.
        let binding = channel
            .binding_of(&server, sid)
            .ok_or(PvaError::Disconnected)?;
        let order = server.byte_order();
        let big_endian = matches!(order, ByteOrder::Big);
        let codec = PvaCodec { big_endian };

        // Encoded per attempt: a reconnect may land on a server of the other
        // byte order.
        let pv_req = match request {
            Some(req) => req.encode_pv_request(order)?,
            None => sentinel_all_fields().to_vec(),
        };
        let waits = ioid_guard.send(sid, codec.build_put_init(sid, ioid, &pv_req))?;
        ioid_guard.sent();
        let init_frame =
            await_put_reply(&mut ioid_guard, &mut stream, None, waits.or(late)).await?;
        let init =
            op_init_reply(&server, sid, &init_frame, "PUT").map_err(PutAnswer::Unreadable)?;
        let intro = init.and_then(|d| reply_type(d, "PUT"));
        let intro = Arc::new((ioid_guard.done_on_err(intro)).map_err(PutAnswer::Refused)?);

        let present = if fetch_present {
            reads();
            let waits = match ioid_guard.told {
                Some(_) => None,
                None => ioid_guard.send(sid, codec.build_put_get(sid, ioid))?,
            };
            let snap_frame =
                await_put_reply(&mut ioid_guard, &mut stream, None, waits.or(late)).await?;
            let readback = put_readback_reply(&server, sid, &snap_frame, &intro)
                .map_err(PutAnswer::Unreadable)?;
            let d = (ioid_guard.done_on_err(readback)).map_err(PutAnswer::Refused)?;
            Some((d.value, d.changed))
        } else {
            None
        };
        if let Turn::Data(bound) = ioid_guard.turn {
            ioid_guard.turn = Turn::Next(bound);
        }
        if late.is_some_and(|late| Instant::now() < late) {
            binding.readback_owed.store(false, Ordering::Relaxed);
        }

        Ok(PutOp {
            server,
            sid,
            ioid,
            stream,
            held: ioid_guard.hold(),
            order,
            intro,
            present,
            op_timeout: commit_timeout,
            channel,
            binding,
        })
    }
}

impl PutOp {
    pub(crate) fn life(&self) -> OpLife {
        OpLife {
            circuit: self.server.alive_flag(),
            binding: self.binding.clone(),
            op: (Arc::downgrade(&self.server), self.ioid),
        }
    }

    /// It is the channel's first put, with its next request ahead of that of
    /// the `second`: behind all others now if it gave its place back.
    pub(crate) fn goes_first(&mut self, second: Option<&OwedPut>) {
        if let Turn::Last(bound) = self.held.op.turn {
            self.server.open_last(self.ioid);
            self.held.op.turn = Turn::Next(bound);
        }
        if let Some(second) = second {
            second.goes_behind(&self.server, self.ioid);
        }
    }

    /// Until when to wait for `first`, whose request [`OwedPut::holds`] this one
    /// while [`OwedPut::is_ahead`] and unless this one `passes` it. For the
    /// latter it gives its place back: nothing else waits for the two.
    pub(crate) fn is_behind(
        &mut self,
        first: &OwedPut,
        passes: bool,
        gone: &Arc<Notify>,
    ) -> Option<Instant> {
        let turn = &mut self.held.op.turn;
        let (Turn::Next(bound) | Turn::Last(bound)) = *turn else {
            return None;
        };
        let is_ahead = first.is_ahead((&self.server, self.ioid), gone);
        if passes && !is_ahead {
            return None;
        }
        let until = first.holds(bound)?;
        if let (Turn::Next(_), false) = (*turn, is_ahead) {
            self.server.leave_turn(self.ioid);
            *turn = Turn::Last(bound);
        }
        Some(until)
    }

    /// The claim to ask this link's put again in a new op. It is late by as
    /// much as this one took, so its INIT and readback go out at once and its
    /// DATA in the place of this one's, if the readback is there within a
    /// tenth of the time a request waits its turn: the other links' puts wait
    /// behind that place. Until one was, the channel's next has no such place
    /// and goes behind the others from its INIT on.
    pub(crate) fn again(self, owed: &OwedPut) -> PutClaim {
        let (server, sid, cmd) = (&self.server, self.sid, Command::Put.code());
        let (turn, late, op, stream) = owed.goes_by(|| {
            let (turn, late, (ioid, stream)) = match self.held.op.turn {
                Turn::None => (Turn::None, None, server.register_ioid_stream(sid, cmd)),
                Turn::Next(bound) | Turn::Last(bound) | Turn::Data(bound) => {
                    let late = Some(deadline_from_now(bound / 10));
                    if self.binding.readback_owed.swap(true, Ordering::Relaxed) {
                        let op = server.register_ioid_in_turn(sid, cmd, None);
                        (Turn::Next(bound), late, op)
                    } else {
                        let op = server.register_ioid_in_place_of(self.ioid, sid, cmd);
                        (Turn::Data(bound), late, op)
                    }
                }
            };
            ((Arc::downgrade(server), ioid), (turn, late, ioid, stream))
        });
        let mut op = IoidGuard::new(self.server.clone(), op);
        op.turn = turn;
        PutClaim {
            channel: self.channel,
            server: self.server,
            sid: self.sid,
            stream,
            op,
            late,
        }
    }

    /// The server's PUT-side introspection (the INIT reply).
    pub fn introspection(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    /// The readback: the current value and the leaves the server marked in
    /// it. `None` when the op was begun without `fetch_present`, or once
    /// taken.
    pub fn take_present(&mut self) -> Option<(PvField, BitSet)> {
        self.present.take()
    }

    /// DATA phase: send `value` as the delta `changed` selects, await the
    /// completion status, and destroy the op. Its error does not tell whether
    /// DATA went out: [`Self::send`] fails only when it did not,
    /// [`PutSent::wait`] only when it did.
    pub async fn commit(self, value: &PvField, changed: &BitSet) -> PvaResult<()> {
        self.send(value, changed).await?.wait().await
    }

    /// The send half of [`Self::commit`]: returns once DATA is queued on the
    /// circuit, so puts sent one after another reach the server in that
    /// order, and the [`PutSent`] awaits the completion — pvxs's `reExecPut`
    /// on an `autoExec(false)` op, whose callback is the completion
    /// (`client.h:157-161`).
    pub async fn send(self, value: &PvField, changed: &BitSet) -> PvaResult<PutSent> {
        self.send_now(value, changed)
    }

    /// [`Self::send`], the DATA queued when it returns.
    pub(crate) fn send_now(self, value: &PvField, changed: &BitSet) -> PvaResult<PutSent> {
        self.send_over(value, changed, &[])
    }

    /// [`Self::send_now`], the ops `superseded` cancelled ahead of the DATA:
    /// none of them if it does not encode.
    fn send_over(
        self,
        value: &PvField,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<PutSent> {
        let PutOp {
            server,
            sid,
            ioid,
            stream,
            mut held,
            order,
            intro,
            op_timeout,
            channel,
            ..
        } = self;

        // A `?` here drops `held`, which sends DESTROY and releases the
        // ioid — the same finalizer every abandoned op reaches.
        let frame = put_data_frame(sid, ioid, order, &intro, value, changed)?;
        superseded.iter().for_each(OpLife::cancel);
        let waits = held.op.send(sid, frame)?;
        if let Some(told) = held.op.told.take() {
            told.sent();
        }
        Ok(PutSent {
            reply: PutReply {
                circuit: server.circuit().clone(),
                sid,
                ioid,
                stream,
                intro,
            },
            hold: PutHold {
                held,
                op_timeout,
                waits,
                _channel: channel,
            },
        })
    }

    /// [`Self::commit`] of a delta built from dotted-path assignments against
    /// the prototype — the same single owner (`build_field_delta`) the
    /// one-call multi-field PUTs use, so both produce identical wire deltas.
    /// [`Self::send_fields_typed`] and [`PutSent::wait`] tell apart, as for
    /// [`Self::commit`], a put that failed unsent and one that was sent.
    pub async fn commit_fields_typed(self, assignments: &[(String, PutLeaf)]) -> PvaResult<()> {
        self.send_fields_typed(assignments).await?.wait().await
    }

    /// [`Self::send`] of the delta [`Self::commit_fields_typed`] builds.
    pub async fn send_fields_typed(self, assignments: &[(String, PutLeaf)]) -> PvaResult<PutSent> {
        let (value, changed) = build_field_delta(&self.intro, assignments)?;
        self.send(&value, &changed).await
    }

    /// [`Self::commit`] of the readback with `assignments` applied on top:
    /// every leaf the readback marked goes back, plus each assigned leaf.
    /// pvxs's `build()` put hands the `GetOPut` readback to the builder as
    /// the prototype (`clientget.cpp:286-291`), so its marks ride the PUT.
    /// With no readback it sends what [`Self::commit_fields_typed`] sends.
    /// [`Self::send_fields_onto_present`] and [`PutSent::wait`] tell apart, as
    /// for [`Self::commit`], a put that failed unsent and one that was sent.
    pub async fn commit_fields_onto_present(
        self,
        assignments: &[(String, PutLeaf)],
    ) -> PvaResult<()> {
        self.send_fields_onto_present(assignments)
            .await?
            .wait()
            .await
    }

    /// [`Self::send`] of the delta [`Self::commit_fields_onto_present`]
    /// builds.
    pub async fn send_fields_onto_present(
        mut self,
        assignments: &[(String, PutLeaf)],
    ) -> PvaResult<PutSent> {
        let (value, changed) = match self.present.take() {
            Some((base, marked)) => assign_fields(&self.intro, base, marked, assignments)?,
            None => build_field_delta(&self.intro, assignments)?,
        };
        self.send_now(&value, &changed)
    }

    /// What the readback marked.
    pub(crate) fn present_marks(&self) -> BitSet {
        (self.present.as_ref()).map_or_else(BitSet::new, |(_, marks)| marks.clone())
    }

    /// Assign `leaf` to the field `target`, its bit and type, of the readback,
    /// or of an empty delta with no readback, for [`Self::send_present_now`]:
    /// the bits it assigned, none for an empty array into a scalar field. An
    /// `Err` leaves the op as it was, to take the next.
    pub(crate) fn assign(
        &mut self,
        target: (usize, &FieldDesc),
        leaf: &PutLeaf,
    ) -> PvaResult<BitSet> {
        let (value, _) =
            (self.present).get_or_insert_with(|| (delta_root(&self.intro), BitSet::new()));
        let mut assigned = BitSet::new();
        assign_field(&self.intro, value, &mut assigned, target, leaf)?;
        Ok(assigned)
    }

    /// Whether the readback has in the field `target` what [`Self::assign`]
    /// would make of `leaf` there.
    pub(crate) fn holds(&self, (bit, desc): (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        let present = self.present.as_ref();
        let Some(cur) = present.and_then(|(held, _)| field_at_bit(held, &self.intro, bit)) else {
            return false;
        };
        // Another put or a record writing to the channel may wait for this: an
        // array is not converted whole first.
        if let (FieldDesc::ScalarArray(t), PutLeaf::Typed(pv) | PutLeaf::Declared(_, pv)) =
            (desc, leaf)
            && let Some(holds) = crate::pvdata::holds_cast(pv, *t, cur)
        {
            return holds;
        }
        leaf_into_field(desc, Some(cur), leaf, bit, &mut BitSet::new())
            .is_ok_and(|made| made.is_some_and(|made| made.same_value(cur)))
    }

    /// Send what `changed` selects of the readback as [`Self::assign`] left
    /// it, the ops `superseded` cancelled ahead of it, the DATA queued when
    /// it returns.
    pub(crate) fn send_present_now(
        mut self,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<PutSent> {
        let value = (self.present.take()).map_or_else(|| delta_root(&self.intro), |(v, _)| v);
        self.send_over(&value, changed, superseded)
    }
}

/// A [`PutOp`] whose DATA is sent ([`PutOp::send`]). Dropping it, which
/// [`Self::wait`] does on the completion, sends DESTROY_REQUEST and
/// releases the ioid through its `HeldIoid`, as dropping an uncommitted
/// [`PutOp`] does.
pub struct PutSent {
    reply: PutReply,
    hold: PutHold,
}

/// The reply half of a [`PutSent`], for an owner that asks under a lock
/// whether it has come: asking waits for nothing, and neither the half nor
/// asking keeps the circuit open or ends it.
pub(crate) struct PutReply {
    circuit: Arc<Circuit>,
    sid: u32,
    ioid: u32,
    stream: mpsc::UnboundedReceiver<Reply>,
    intro: Arc<FieldDesc>,
}

/// How a PUT was answered, and the monitor frames read before the answer:
/// whoever waits for the PUT is told of it behind them ([`Reply::settle`]).
pub(crate) type PutAnswered = (Result<(), PutAnswer>, FencePoint);

impl PutReply {
    /// The answer once it has come, `None` where the op ended without one.
    /// With `cx`, that one is woken when either happens, whoever then takes the
    /// answer: only one may ask so. `tokio`'s channel does not hold to that; one
    /// that takes a message and goes, before its sender woke, leaves it asleep.
    pub(crate) fn poll(&mut self, cx: Option<&mut Context<'_>>) -> Poll<Option<PutAnswered>> {
        let reply = match cx {
            Some(cx) => std::task::ready!(self.stream.poll_recv(cx)),
            None => match self.stream.try_recv() {
                Ok(reply) => Some(reply),
                Err(mpsc::error::TryRecvError::Empty) => return Poll::Pending,
                Err(mpsc::error::TryRecvError::Disconnected) => None,
            },
        };
        let Some(reply) = reply else {
            let fault = self.circuit.unreadable_reply(self.ioid);
            let answer = fault.map(|fault| Err(PutAnswer::Unreadable(fault)));
            return Poll::Ready(answer.map(|answer| (answer, FencePoint::default())));
        };
        let (frame, after) = reply.unsettled();
        let answer = match read_op_reply(&frame, Some(&self.intro), PUT_DONE, put_done) {
            Ok(done) => {
                self.circuit.count_chan_rx(self.sid, &frame);
                done.map_err(PutAnswer::Refused)
            }
            Err(why) => Err(PutAnswer::Unreadable(CircuitFault(why))),
        };
        Poll::Ready(Some((answer, after)))
    }
}

/// The op of a [`PutSent`], which lasts as long as this.
pub(crate) struct PutHold {
    held: HeldIoid,
    /// `None` for `op_put_begin_unbounded`'s op.
    op_timeout: Option<Duration>,
    /// [`IoidGuard::send`]'s, of the DATA.
    waits: Option<Instant>,
    /// See [`PutOp`]'s.
    _channel: Arc<Channel>,
}

impl PutHold {
    /// Runs while its reply is awaited: the op may become overdue.
    pub(crate) async fn waits(&mut self) -> std::convert::Infallible {
        if let Some(due) = self.waits {
            let _ = timeout_at(due, std::future::pending::<()>()).await;
            self.waits = None;
            self.held.op.overdue();
        }
        std::future::pending().await
    }

    /// Its reply could not be read, `why`: the circuit faults, unless its
    /// reader ended it over that.
    pub(crate) fn fault(&self, why: &CircuitFault) {
        let server = &self.held.op.server;
        if server.is_alive() {
            fault_circuit(server, &why.0);
        }
    }
}

impl std::fmt::Debug for PutSent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PutSent")
            .field("sid", &self.reply.sid)
            .field("ioid", &self.reply.ioid)
            .finish()
    }
}

impl PutSent {
    /// Await the completion status and destroy the op. The put was sent, so
    /// a lost channel leaves open whether it was executed
    /// ([`CommandError::Sent`]).
    pub async fn wait(self) -> PvaResult<()> {
        let PutSent {
            mut reply,
            hold:
                PutHold {
                    mut held,
                    op_timeout,
                    waits,
                    _channel,
                },
        } = self;
        let done = await_put_reply(&mut held.op, &mut reply.stream, op_timeout, waits).await?;
        put_done_reply(&held.op.server, reply.sid, &done, &reply.intro)?
    }

    pub(crate) fn split(self) -> (PutReply, PutHold) {
        (self.reply, self.hold)
    }
}

// ── Persistent PUT ─────────────────────────────────────────────────────

/// Open a PUT op that stays open across puts: INIT with `pv_request`, a
/// pvRequest VALUE sent as it is (a server forwarding its own client's PUT
/// passes the value it decoded from that client's INIT; `None` selects
/// every field), then any number of [`PutSession::put`]s on the one ioid —
/// pvxs's `reExecPut` (`client.h:157-161`). The INIT is bounded by
/// `op_timeout` and re-queued on a lost circuit, as [`op_put_begin`]'s is.
pub async fn op_put_open(
    channel: &Arc<Channel>,
    pv_request: Option<&PvField>,
    op_timeout: Duration,
) -> PvaResult<PutSession> {
    let op = requeue_on_disconnect(channel, op_timeout, || {
        let request = pv_request.map(|r| r as &dyn EncodePvRequest);
        let attempt = op_put_begin_attempt(channel, request, false, None, None);
        async { attempt.await.map_err(PvaError::from) }
    })
    .await?;
    let PutOp {
        server,
        sid,
        ioid,
        stream,
        held,
        order,
        intro,
        channel,
        ..
    } = op;
    Ok(PutSession {
        server,
        sid,
        ioid,
        stream,
        _held: held,
        order,
        intro,
        last: None,
        owed: BitSet::new(),
        unanswered: None,
        _channel: channel,
    })
}

/// A PUT op held open for any number of puts ([`op_put_open`]). A put has
/// no deadline and is not re-queued: a circuit lost before its completion
/// answers [`PvaError::Disconnected`], and the session is spent. Dropping
/// the session sends DESTROY_REQUEST and releases the ioid through its
/// `HeldIoid`.
pub struct PutSession {
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    ioid: u32,
    stream: mpsc::UnboundedReceiver<Reply>,
    _held: HeldIoid,
    order: ByteOrder,
    intro: Arc<FieldDesc>,
    /// `None` before the first readback.
    last: Option<LastValue>,
    /// Marked by a readback and not yet returned by [`Self::get`].
    owed: BitSet,
    /// A request went out and its reply is still on `stream`: the call that
    /// sent it was dropped before taking it. Written only by
    /// [`PutSession::send_request`] and [`PutSession::take_reply`], each in
    /// the same step as the send or the take it records.
    unanswered: Option<Unanswered>,
    /// See [`PutOp`]'s.
    _channel: Arc<Channel>,
}

/// Which request a [`PutSession`] left unanswered.
#[derive(Debug, Clone, Copy)]
enum Unanswered {
    Put,
    Get,
}

impl std::fmt::Debug for PutSession {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PutSession")
            .field("sid", &self.sid)
            .field("ioid", &self.ioid)
            .finish()
    }
}

impl PutSession {
    /// The server's PUT-side introspection (the INIT reply).
    pub fn introspection(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    /// One PUT on the session's op: `value` as the delta `changed` selects,
    /// so exactly the marked leaves are sent; returns the completion status
    /// and leaves the op open for the next put.
    pub async fn put(&mut self, value: &PvField, changed: &BitSet) -> Result<(), PutError> {
        let frame = put_data_frame(self.sid, self.ioid, self.order, &self.intro, value, changed)
            .map_err(PutError::FixValue)?;
        self.read_past_unanswered().await?;
        self.send_request(frame, Unanswered::Put)?;
        let done = self
            .take_reply()
            .await
            .map_err(PutError::Sent)?
            .settle()
            .await;
        put_done_reply(&self.server, self.sid, &done, &self.intro)
            .map_err(PvaError::from)
            .and_then(|r| r)
            .map_err(PutError::Sent)
    }

    /// The op's readback, pvxs's `reExecGet` (`client.h:150-154`): the
    /// present value, of [`Self::introspection`]'s type, and the leaves the
    /// server marked since the last readback returned. Leaves the op open.
    pub async fn get(&mut self) -> Result<(PvField, BitSet), PutError> {
        self.read_past_unanswered().await?;
        let codec = PvaCodec {
            big_endian: self.order.is_big(),
        };
        self.send_request(codec.build_put_get(self.sid, self.ioid), Unanswered::Get)?;
        let reply = self.take_reply().await.map_err(PutError::Sent)?;
        let read = self.readback(&reply);
        reply.settle().await;
        let d = read.and_then(|r| r).map_err(PutError::Sent)?;
        Ok((d.value, std::mem::take(&mut self.owed)))
    }

    /// A readback's reply, completed in the step that took it: the server
    /// counts it as sent though the call that asked for it is dropped.
    fn readback(&mut self, reply: &Reply) -> PvaResult<PvaResult<OpDataResponse>> {
        let mut read = put_readback_reply(&self.server, self.sid, reply.frame(), &self.intro)?;
        if let Ok(d) = &mut read {
            let reply = reply.frame().clone();
            match &mut self.last {
                Some(last) => last.complete(&self.intro, reply, d)?,
                None => self.last = Some(LastValue::of(reply, d.changed.clone())),
            }
            self.owed.union_with(&d.changed);
        }
        Ok(read)
    }

    /// Whether [`Self::read_past_unanswered`] has a reply to wait for.
    pub fn is_unanswered(&self) -> bool {
        self.unanswered.is_some()
    }

    /// Waits for the reply an earlier [`Self::put`] or [`Self::get`], dropped
    /// before it came, left on the op; a wait that is dropped can be made
    /// again. After `Ok` the next call queues its frame on its first poll or
    /// fails without sending it; an error here spends the session.
    pub async fn read_past_unanswered(&mut self) -> Result<(), PutError> {
        let Some(kind) = self.unanswered else {
            return Ok(());
        };
        let stale = self.take_reply().await.map_err(PutError::NotSent)?;
        let read = match kind {
            Unanswered::Put => put_done_reply(&self.server, self.sid, stale.frame(), &self.intro)
                .map(drop)
                .map_err(PvaError::from),
            Unanswered::Get => self.readback(&stale).map(drop),
        };
        stale.settle().await;
        read.map_err(PutError::NotSent)
    }

    /// Queues `frame`, a request the server answers on the op, and records
    /// it as unanswered.
    fn send_request(&mut self, frame: Vec<u8>, kind: Unanswered) -> Result<(), PutError> {
        self.server
            .send_for_channel_sync(self.sid, frame)
            .map_err(PutError::NotSent)?;
        self.unanswered = Some(kind);
        Ok(())
    }

    /// Takes the next reply off the op, and with it the request it answers:
    /// a call dropped later, while the reply settles, leaves the next call
    /// nothing to wait for.
    async fn take_reply(&mut self) -> PvaResult<Reply> {
        let reply = self.stream.recv().await.ok_or(PvaError::Disconnected)?;
        self.unanswered = None;
        Ok(reply)
    }
}

/// A failed [`PutSession::put`], by whether its DATA went out: one that did
/// not can be retried without writing twice.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum PutError {
    /// Nothing went out: the op ended first, with its channel or circuit,
    /// and the session is spent. A reopened session can take the put.
    #[error(transparent)]
    NotSent(PvaError),
    /// Nothing went out and the session stays open: the value does not
    /// convert into the op's type (pvxs `copyIn` throws `NoConvert`,
    /// `data.cpp:442-463`). A value that does can be put on this session.
    #[error(transparent)]
    FixValue(PvaError),
    /// DATA was queued on the circuit: the server refused the put, or its
    /// answer was lost and the put may have been applied.
    #[error("{}", after_sending(.0))]
    Sent(PvaError),
}

impl From<PutError> for PvaError {
    fn from(e: PutError) -> Self {
        match e {
            PutError::NotSent(e) | PutError::FixValue(e) | PutError::Sent(e) => e,
        }
    }
}

// ── MONITOR (with reconnect) ───────────────────────────────────────────

/// Typed monitor event delivered to callers of [`op_monitor_events`].
/// Mirrors pvxs's separation of `Connected` / `Disconnect` / `Finished`
/// / data exceptions thrown from `Subscription::pop()` (client.h:209).
#[derive(Debug, Clone)]
pub enum MonitorEvent {
    /// The channel reached Active and the monitor's INIT is going out,
    /// unanswered, as pvxs queues `Connected` when it sends INIT
    /// (`clientmon.cpp:362-377`). Fires once per connect cycle. Carries
    /// the server endpoint so callers can report `Connected to <peer>`
    /// like pvxs (`tools/monitor.cpp:152`).
    Connected { peer: std::net::SocketAddr },
    /// Server pushed a value update. `value` is the full prior-merged
    /// snapshot; `marked` is what the server marked in *this* update, as
    /// the dotted paths `format::format_value` takes: every leaf sent, and
    /// each structure marked by its own bit, the top one as `""`, which
    /// stands for the whole value. It is `Some` for every update, the first
    /// of a connect cycle included: a server need not mark every field
    /// there, and one never marked has its type's default in `value`.
    Data {
        intro: Arc<FieldDesc>,
        value: PvField,
        marked: Option<std::collections::HashSet<String>>,
    },
    /// Channel left Active (TCP closed, op error, channel closed).
    Disconnected,
    /// Server signalled end-of-stream via subcmd=0x10 (no further
    /// updates will arrive for this monitor). Not sent when the INIT reply
    /// carries the FINISH, as pvxs sends none then.
    Finished,
}

/// Per-call configuration for [`op_monitor_events`] / handle variants.
/// Mirrors pvxs `MonitorBuilder::maskConnected/maskDisconnected`.
#[derive(Debug, Clone, Copy)]
pub struct MonitorEventMask {
    /// When true, suppress [`MonitorEvent::Connected`].
    pub mask_connected: bool,
    /// When true, suppress [`MonitorEvent::Disconnected`]. It does NOT
    /// suppress [`MonitorEvent::Finished`]: pvxs gates only the
    /// `Disconnect()` push on `maskDiscon` (clientmon.cpp:409), and pushes
    /// `Finished()` for a clean end-of-stream past INIT whatever it says
    /// (`:719-724`).
    pub mask_disconnected: bool,
}

impl Default for MonitorEventMask {
    fn default() -> Self {
        // pvxs defaults: maskConnected=true, maskDisconnected=false.
        Self {
            mask_connected: true,
            mask_disconnected: false,
        }
    }
}

/// A monitor's CONNECTION-STATE transition — the transition-only subset of
/// [`MonitorEvent`], carried by the handle-based monitors
/// ([`op_monitor_handle`], [`op_monitor_raw_frames_handle`],
/// [`op_monitor_raw_frames_handle_with_request`]).
///
/// **Invariant.** A monitor consumer MUST learn connection transitions from
/// this stream and MUST NOT infer them from the subscription
/// handle/future terminating. The handle loops re-subscribe INTERNALLY on
/// `MonitorEnd::ConnectionLost` (deliver the transition, sleep 200 ms,
/// loop), so a dead upstream never makes the handle's task return — a
/// consumer that watches only the task reports a dead upstream as connected
/// and keeps serving its last value. That was the defect family closed
/// here; [`SubscriptionHandle::wait_terminal`] returns a
/// [`MonitorTermination`], which by type is not a connection state.
///
/// pvxs shape: `pvaLinkChannel` drives its connected/disconnected state from
/// the monitor's event stream and its `catch(client::Disconnect&)` branch
/// (`pvxs/ioc/pvalink_channel.cpp:335-373`), never from a subscription call returning.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum MonitorConnEvent {
    /// The subscription's channel reached Active and its INIT is going out,
    /// unanswered, as in pvxs (`clientmon.cpp:362-377`). Fires once per
    /// connect cycle, carrying the server endpoint (pvxs
    /// `tools/monitor.cpp:152`) and the circuit to it, which pvxs does not
    /// report: a reconnect on the circuit it had keeps it.
    Connected {
        peer: std::net::SocketAddr,
        circuit: CircuitId,
    },
    /// The server answered this cycle's INIT with success: its updates, or
    /// its end, follow, every update of the cycle under `introspection`, the
    /// type the INIT carried. pvxs calls `onInit` here with that type, before
    /// it starts the subscription (`clientmon.cpp:634-650`). A refused INIT,
    /// or one ending the stream with no type, ends the subscription without it.
    Initialized { introspection: Arc<FieldDesc> },
    /// The subscription left Active without a clean end-of-stream: the
    /// circuit died (an invalid MONITOR frame resets it), the channel
    /// closed, or the loop hit a remote error. The loop re-subscribes
    /// transparently after a lost circuit unless the channel is closed for
    /// good.
    Disconnected,
    /// The server signalled a clean end-of-stream (subcmd `0x10`); no
    /// further updates arrive on this subscription.
    Finished,
}

/// Why a handle monitor's inner loop ended — the return of
/// [`SubscriptionHandle::wait_terminal`].
///
/// **This is NOT a connection-state transition** and must never be read as
/// one: the loop re-subscribes internally on connection loss, so it does not
/// return when the upstream merely goes away. Connect / disconnect
/// transitions come from [`MonitorConnEvent`] — the only sanctioned source.
/// The type exists so that reading is not expressible: there is no
/// `Disconnected` variant to match and no `Err` arm to mistake for one.
#[derive(Debug)]
#[must_use]
pub enum MonitorTermination {
    /// The loop finished for a non-error reason: a clean server
    /// end-of-stream, the channel closed, or [`SubscriptionHandle::stop`]
    /// was called.
    Ended,
    /// The loop died on a remote (per-subscription) error or a panic of the
    /// subscriber's callback, and will not re-subscribe.
    Failed(PvaError),
}

impl MonitorTermination {
    fn from_result(r: PvaResult<()>) -> Self {
        match r {
            Ok(()) => Self::Ended,
            Err(e) => Self::Failed(e),
        }
    }
}

/// The single owner of a handle monitor's connection-state transitions.
///
/// Every [`MonitorConnEvent`] a handle monitor emits goes through this
/// type, and it makes the alternation an invariant BY CONSTRUCTION rather
/// than by convention spread over the loops' match arms:
///
/// * `Connected` is emitted only from the disconnected state, so a
///   reconnect cycle cannot double-announce;
/// * `Initialized` is emitted only while connected, so it falls between a
///   `Connected` and its departure;
/// * exactly one of `Disconnected` / `Finished` is emitted per `Connected`,
///   so a consumer that treats either as "the upstream is gone" can neither
///   miss an outage nor see a phantom one.
///
/// Both handle kinds (typed and raw-frames) drive it through the same
/// [`MonitorCycle`] hooks — one uniform rule, no per-path special case.
struct ConnEventOwner<C> {
    callback: C,
    connected: bool,
}

impl<C: FnMut(MonitorConnEvent)> ConnEventOwner<C> {
    fn new(callback: C) -> Self {
        Self {
            callback,
            connected: false,
        }
    }

    /// The server accepted the INIT of the active subscription, which
    /// carried `introspection`.
    fn initialized(&mut self, introspection: Arc<FieldDesc>) {
        if self.connected {
            (self.callback)(MonitorConnEvent::Initialized { introspection });
        }
    }

    /// The subscription became active on `server`.
    fn enter_connected(&mut self, server: &ServerConn) {
        if self.connected {
            return;
        }
        self.connected = true;
        (self.callback)(MonitorConnEvent::Connected {
            peer: server.addr,
            circuit: server.id(),
        });
    }

    /// The subscription left Active for any reason other than a clean
    /// end-of-stream (circuit lost, channel closed, remote error).
    fn leave_disconnected(&mut self) {
        if !self.connected {
            return;
        }
        self.connected = false;
        (self.callback)(MonitorConnEvent::Disconnected);
    }

    /// The server closed the stream cleanly (subcmd `0x10`).
    fn leave_finished(&mut self) {
        if !self.connected {
            return;
        }
        self.connected = false;
        (self.callback)(MonitorConnEvent::Finished);
    }
}

impl ConnEventOwner<fn(MonitorConnEvent)> {
    /// For a callback monitor, which has no connection observer.
    fn unobserved() -> Self {
        Self::new(|_| {})
    }
}

/// Per-subscription metrics, mirroring pvxs `SubscriptionStat`
/// (client.h:165-178).
///
/// pvxs's queue fields describe the client-side monitor queue a consumer
/// pops from (`Subscription::pop()`). This client delivers each update
/// through the user callback instead of a `pop()`, but the queue is the
/// same object: the per-IOID backlog
/// (`MonitorBacklog`) the connection
/// reader fills and the monitor loop drains, bounded at `queueSize` and
/// squashed at the tail exactly as pvxs's `std::deque<Entry>` is. So
/// `n_queue`, `n_cli_squash` and `max_queue` carry pvxs's `nQueue`,
/// `nCliSquash` and `queueMax` — they were hardwired 0 while the backlog
/// was an unbounded channel that could neither overflow nor squash.
///
/// The remaining counters are Rust-specific delivery / ACK telemetry pvxs
/// does not define and are named distinctly so they are not mistaken for
/// the pvxs queue surface — in particular `max_events_per_ack` is the
/// ACK-window high-water mark that the previous `max_queue` field
/// conflated with pvxs `maxQueue`.
#[derive(Debug, Clone, Default)]
pub struct SubscriptionStat {
    // ── pvxs `SubscriptionStat` surface ──
    /// pvxs `nQueue`: updates currently queued awaiting delivery — the
    /// depth of this subscription's bounded backlog when `stats` reads it.
    pub n_queue: u32,
    /// pvxs `nSrvSquash`: count of value updates where the server reported
    /// at least one update dropped/squashed (overrun bitset non-empty).
    /// Populated by the decoded monitor loop. The RAW monitor loop forwards
    /// bytes without decoding the trailing overrun bitset, so raw-handle
    /// stats leave this 0 (the raw stream still carries the overrun bits to
    /// the consumer; see `op_monitor_raw*`).
    pub n_srv_squash: u64,
    /// pvxs `nCliSquash`: updates merged into the queue tail because the
    /// backlog was full — a consumer slower than the update rate.
    pub n_cli_squash: u64,
    /// pvxs `maxQueue`: max client backlog depth observed. For the
    /// ACK-window high-water mark see `max_events_per_ack`.
    pub max_queue: u32,
    /// pvxs `limitQueue`: the configured pipeline/queue limit
    /// (`pipeline_size`). Preserved across `stats(reset)`.
    pub limit_queue: u32,

    // ── Rust-specific delivery / ACK telemetry (not in pvxs) ──
    /// Total updates delivered to the user callback.
    pub n_delivered: u64,
    /// Number of MONITOR_ACK frames sent (pipelined window cycles).
    pub n_acks: u64,
    /// Highest `events_since_ack` value the loop observed between ACKs.
    /// This is ACK-window telemetry, NOT pvxs `maxQueue`; with a healthy
    /// `pipeline_size` it stays close to `pipeline_size`.
    pub max_events_per_ack: u32,
}

/// Internal shared state — the monitor loop publishes to this on every
/// reconnect / event / pause toggle, and [`SubscriptionHandle`] reads
/// from it.
struct SubscriptionState {
    /// The handle's pause wish and the started cycle's op, under one lock:
    /// a pause or resume and a cycle's START take one order, as pvxs runs
    /// both on its loop (`clientmon.cpp:125-152`).
    control: parking_lot::Mutex<Control>,
    stop: std::sync::atomic::AtomicBool,
    stats: parking_lot::Mutex<SubscriptionStat>,
    /// Kept across cycles, which each count into them.
    counters: Arc<super::monitor_queue::MonitorCounters>,
    /// What each cycle's backlog is lengthened to; 0 leaves it at queueSize.
    local_depth: usize,
    /// Wakes a monitor loop that is parked in `stream.recv().await` so a
    /// cancel issued while no server data is arriving takes effect
    /// immediately instead of waiting for the next (possibly never)
    /// frame. `Notify` stores a single permit, so a cancel that races
    /// ahead of the loop reaching its `select!` is not lost.
    cancel: tokio::sync::Notify,
}

/// See [`SubscriptionState::control`].
#[derive(Default)]
struct Control {
    paused: bool,
    /// The current cycle's op, from its START until the cycle ends.
    op: Option<Arc<MonitorOp>>,
}

impl SubscriptionState {
    fn new(limit_queue: u32) -> Self {
        Self {
            control: parking_lot::Mutex::new(Control::default()),
            stop: std::sync::atomic::AtomicBool::new(false),
            stats: parking_lot::Mutex::new(SubscriptionStat {
                limit_queue,
                ..Default::default()
            }),
            counters: Arc::default(),
            local_depth: 0,
            cancel: tokio::sync::Notify::new(),
        }
    }

    /// Single teardown owner for an active subscription. Mirrors pvxs
    /// `SubscriptionImpl::_cancel` (clientmon.cpp:295-317): it sets the
    /// terminal stop flag, takes the started cycle's op and cancels it
    /// ([`MonitorOp::end`]), and finally wakes the monitor loop, which
    /// cancels an op not yet started itself.
    ///
    /// Nothing here awaits, so this is callable from both `Drop` (no async
    /// context) and the async cancel paths through the same owner. The
    /// destroy frame is enqueued to the writer task before any caller
    /// blocks on the loop — pvxs likewise performs the cancel operation
    /// before `syncCancel(true)` waits.
    fn teardown(&self) {
        self.stop.store(true, std::sync::atomic::Ordering::Relaxed);
        let op = self.control.lock().op.take();
        if let Some(op) = op {
            op.end();
        }
        // Wake any loop parked in `stream.recv().await`. Even if the loop
        // has not reached its `select!` yet, `Notify` holds the permit so
        // the next `notified()` completes at once.
        self.cancel.notify_one();
    }

    /// pvxs `pause(p)` (`clientmon.cpp:125-152`): record the wish, and move
    /// a started op to it.
    fn set_paused(&self, paused: bool) {
        let mut c = self.control.lock();
        if c.paused == paused {
            return;
        }
        c.paused = paused;
        if let Some(op) = &c.op {
            op.run(!paused);
        }
    }
}

/// Where one monitor cycle's op stands: pvxs `SubscriptionImpl::state`.
#[derive(Clone, Copy, PartialEq, Eq)]
enum MonStage {
    /// INIT not sent: the server has not heard of the ioid.
    Unsent,
    /// INIT sent, unanswered.
    Creating,
    /// The server holds the op, stopped (pvxs `Idle`).
    Idle,
    /// The server holds the op, started (pvxs `Running`).
    Running,
    Ended,
}

/// One monitor cycle's op on its server, and the one owner of its end: the
/// drain loop's every exit, a handle's teardown from any thread, and a
/// dropped future all end it here, whichever of them comes first. An op
/// whose INIT went out is destroyed at every stage, where pvxs `_cancel`
/// leaves a `Creating` one to the server (`clientmon.cpp:305-318`).
struct MonitorOp {
    server: Arc<ServerConn>,
    sid: u32,
    ioid: u32,
    stage: parking_lot::Mutex<MonStage>,
}

impl MonitorOp {
    fn new(server: Arc<ServerConn>, sid: u32, ioid: u32) -> Self {
        Self {
            server,
            sid,
            ioid,
            stage: parking_lot::Mutex::new(MonStage::Unsent),
        }
    }

    fn codec(&self) -> PvaCodec {
        PvaCodec {
            big_endian: self.server.byte_order().is_big(),
        }
    }

    /// Send the cycle's INIT, `frame`.
    fn init(&self, frame: Vec<u8>) -> PvaResult<()> {
        let mut stage = self.stage.lock();
        self.server.send_for_channel_sync(self.sid, frame)?;
        *stage = MonStage::Creating;
        Ok(())
    }

    /// The INIT reply decoded, refused or not.
    fn answered(&self) {
        let mut stage = self.stage.lock();
        if *stage == MonStage::Creating {
            *stage = MonStage::Idle;
        }
    }

    /// The cycle's START. A paused subscription leaves the op `Idle` for its
    /// resume to start: the server holds it stopped, and pvxs sends STOP
    /// only from `Running` (`clientmon.cpp:133`). `false` when the op was
    /// cancelled first. An op the server ended first gets no START, and its
    /// stream tells how it ended.
    fn start(&self, paused: bool) -> bool {
        let mut stage = self.stage.lock();
        if *stage != MonStage::Idle {
            return false;
        }
        if !paused {
            let frame = self.codec().build_monitor_start(self.sid, self.ioid);
            self.server.send_for_op(self.ioid, frame);
            *stage = MonStage::Running;
        }
        true
    }

    /// Start or stop a started op: pvxs sends only from `Idle` to start and
    /// from `Running` to stop (`clientmon.cpp:131-150`).
    fn run(&self, running: bool) {
        let mut stage = self.stage.lock();
        let codec = self.codec();
        let frame = match (*stage, running) {
            (MonStage::Idle, true) => codec.build_monitor_resume(self.sid, self.ioid),
            (MonStage::Running, false) => codec.build_monitor_pause(self.sid, self.ioid),
            _ => return,
        };
        if self.server.send_for_op(self.ioid, frame) {
            *stage = if running {
                MonStage::Running
            } else {
                MonStage::Idle
            };
        }
    }

    /// Return `credits` of a pipelined op's window. A stopped op still does,
    /// for the updates queued before its STOP (`clientmon.cpp:438`). `false`
    /// when nothing went out.
    fn ack(&self, credits: u32) -> bool {
        let stage = self.stage.lock();
        matches!(*stage, MonStage::Idle | MonStage::Running) && {
            let frame = self.codec().build_monitor_ack(self.sid, self.ioid, credits);
            self.server.send_for_op(self.ioid, frame)
        }
    }

    /// End the op, with a DESTROY_REQUEST once its INIT went out, answered
    /// or not (see [`IoidGuard`]), a refused one's included
    /// (`clientmon.cpp:743-753`). [`ServerConn::cancel_op`] sends none once
    /// the server ended the op or took it with its channel or circuit.
    fn end(&self) {
        let was = std::mem::replace(&mut *self.stage.lock(), MonStage::Ended);
        match was {
            MonStage::Ended => {}
            MonStage::Unsent => self.server.unregister_ioid(self.ioid),
            MonStage::Creating | MonStage::Idle | MonStage::Running => {
                self.server.cancel_op(self.ioid)
            }
        }
    }
}

/// A dropped monitor future ends its op as a stop does.
impl Drop for MonitorOp {
    fn drop(&mut self) {
        self.end();
    }
}

/// User-facing handle returned by [`op_monitor_handle`]. Dropping it ends
/// the subscription as [`Self::stop`] does. Mirrors pvxs `Subscription` at
/// the public-method level.
pub struct SubscriptionHandle {
    state: Arc<SubscriptionState>,
    task: Option<epics_base_rs::runtime::background::JoinFuture<PvaResult<()>>>,
}

impl SubscriptionHandle {
    /// Pause server emissions on this subscription. Safe to call
    /// multiple times; second call is a no-op when already paused.
    /// Mirrors pvxs `Subscription::pause(true)` (clientmon.cpp:121).
    /// Best-effort — if the underlying connection is gone we set the
    /// flag and the loop applies it on next reconnect.
    pub async fn pause(&self) {
        self.state.set_paused(true);
    }

    /// Resume a paused subscription. Mirrors pvxs
    /// `Subscription::pause(false)`.
    pub async fn resume(&self) {
        self.state.set_paused(false);
    }

    /// Snapshot the per-subscription metrics. pvxs `Subscription::stats`
    /// equivalent. The optional `reset` flag (pvxs 1.1.0+) zeros
    /// counters after read.
    pub fn stats(&self, reset: bool) -> SubscriptionStat {
        let mut lock = self.state.stats.lock();
        let mut snap = lock.clone();
        (snap.n_cli_squash, snap.max_queue, snap.n_queue) = self.state.counters.read(reset);
        if reset {
            *lock = SubscriptionStat {
                limit_queue: lock.limit_queue,
                ..Default::default()
            };
        }
        snap
    }

    /// Signal the inner task to terminate (async — pvxs
    /// `syncCancel(false)` analog). Routes through the single teardown
    /// owner so the server-side IOID is released and a loop parked in
    /// `stream.recv().await` is woken immediately; does not await the
    /// task, which [`Self::stop_sync`] does.
    pub fn stop(&self) {
        self.state.teardown();
    }

    /// Stop and await termination. pvxs `syncCancel(true)` analog —
    /// once this returns no further callbacks will fire.
    ///
    /// The teardown (DESTROY_REQUEST + IOID unregister + loop wake) runs
    /// **before** awaiting the task, matching pvxs `_cancel`, which
    /// performs the cancel operation before `syncCancel(true)` blocks
    /// (clientmon.cpp:295-317, 810-824). Without this the task could be
    /// parked forever in `stream.recv().await` on an idle monitor and
    /// the await would never return.
    pub async fn stop_sync(mut self) {
        self.state.teardown();
        if let Some(t) = self.task.take() {
            let _ = t.await;
        }
    }

    /// Await the inner task without signalling stop, and report WHY it
    /// ended. Used by long-lived consumers (the bridge gateway) that want
    /// to observe the natural lifetime of the subscription while still
    /// holding a [`Pauser`] cloned out beforehand.
    ///
    /// **Not a disconnect signal.** The loop re-subscribes internally on
    /// `MonitorEnd::ConnectionLost`, so this does NOT return when the
    /// upstream goes away — a consumer that infers "the upstream is gone"
    /// from this returning learns nothing and serves a stale value as good.
    /// Connection transitions come from the handle's [`MonitorConnEvent`]
    /// callback, and [`MonitorTermination`] carries no variant that could
    /// stand in for one. Named `wait_terminal` (and not `wait`) so the
    /// distinction is at the call site, not only in this doc comment.
    pub async fn wait_terminal(mut self) -> MonitorTermination {
        if let Some(t) = self.task.take() {
            match t.await {
                Ok(r) => MonitorTermination::from_result(r),
                Err(e) if e.is_cancelled() => MonitorTermination::Ended,
                Err(_) => MonitorTermination::Failed(PvaError::Protocol(
                    "monitor callback panicked".into(),
                )),
            }
        } else {
            MonitorTermination::Ended
        }
    }

    /// True if the inner task has finished (channel closed, remote
    /// error, or `stop()` was called and the loop drained). Use to
    /// drive an auto-restart wrapper without consuming the handle.
    pub fn is_done(&self) -> bool {
        self.task.as_ref().map(|t| t.is_finished()).unwrap_or(true)
    }

    /// A cheap clone-able handle that can pause/resume the
    /// subscription from an unrelated task (no ownership of the
    /// underlying JoinHandle). Used by the PVA gateway to forward
    /// downstream watermark events into upstream pipeline-pause
    /// control messages — pvxs `MonitorControlOp::pipeline` parity.
    pub fn pauser(&self) -> Pauser {
        Pauser {
            state: self.state.clone(),
        }
    }
}

/// Drop-time cleanup: when a SubscriptionHandle is dropped without an
/// explicit `stop()` / `stop_sync()`, signal the inner loop to bail and
/// fire a best-effort DESTROY_REQUEST so the server releases the IOID
/// slot rather than waiting for the TCP circuit to die. The send is
/// non-blocking (`try_send`) because Drop runs on whichever runtime the
/// handle was dropped on, and we'd rather drop the cleanup frame than
/// stall a runtime worker.
impl Drop for SubscriptionHandle {
    fn drop(&mut self) {
        // Route through the single teardown owner: sets stop, takes the
        // live (server, sid, ioid) triple, sends a best-effort
        // DESTROY_REQUEST, unregisters the IOID, and wakes the loop.
        // Reconnect-gap drops have nothing to send (active is None),
        // which is fine — the next reconnect cycle won't fire because
        // `stop` is now set. Idempotent, so a drop after `stop_sync`
        // (which already tore down) is a no-op.
        self.state.teardown();
        // Don't await/abort the task here — letting it run to a clean
        // exit on the woken `select!` matches the existing
        // `stop()`-then-drop semantics. Callers that need synchronous
        // teardown should call `stop_sync().await`.
    }
}

/// Detached pause/resume handle — see [`SubscriptionHandle::pauser`].
#[derive(Clone)]
pub struct Pauser {
    state: Arc<SubscriptionState>,
}

impl Pauser {
    /// Same semantics as [`SubscriptionHandle::pause`]. Async because
    /// it sends a control message to the server.
    pub async fn pause(&self) {
        self.state.set_paused(true);
    }

    /// Same semantics as [`SubscriptionHandle::resume`].
    pub async fn resume(&self) {
        self.state.set_paused(false);
    }
}

/// classification of a frame arriving on the raw MONITOR
/// stream. The control-frame policy lives here as one pure, testable
/// decision so a malformed or out-of-state control frame cannot be
/// silently skipped or reported as a clean end-of-stream: a frame shorter
/// than `ioid + subcmd`, a FINISH whose Status does not decode, and a second
/// INIT or any unexpected subcmd are each invalid.
#[derive(Debug)]
enum RawMonitorFrameKind {
    /// subcmd `0x00` — a DATA frame; the caller forwards `payload[5..]`.
    Data,
    /// FINISH (`subcmd & 0x10`) carrying a success Status — clean end of
    /// stream.
    FinishOk,
    /// FINISH carrying a success Status AND one last update after it
    /// (`decode::monitor_finish_body`, pvxs `clientmon.cpp:557-566`). The
    /// caller forwards `payload[body_start..]` — the same
    /// `changed | value | overrun` shape a DATA body has — and then ends the
    /// stream, matching pvxs queueing the update ahead of its `Finished()`
    /// marker (`clientmon.cpp:715-724`).
    FinishData { body_start: usize },
    /// An INVALID MONITOR frame: a truncated frame (shorter than `ioid +
    /// subcmd`), a FINISH whose required Status cannot be decoded, a second
    /// INIT (`subcmd & 0x08`) on a running subscription, or any other subcmd
    /// a server never emits on a monitor stream. pvxs faults the buffer and
    /// resets the whole circuit for each of these (`clientmon.cpp:601-605`),
    /// so the caller routes it through [`MonitorTeardown::invalid`].
    Invalid(PvaError),
    /// A well-formed FINISH carrying a NON-SUCCESS Status. This is a remote
    /// error, not a wire fault: pvxs decodes it fine, hands the subscription
    /// a `RemoteError` and leaves the circuit up (`clientmon.cpp:612-614`).
    /// Kept apart from [`Self::Invalid`] so the shared teardown owner cannot
    /// tear down a healthy circuit over an error status.
    FinishError(PvaError),
}

/// classify a raw MONITOR stream frame. Mirrors the typed path's
/// `Status::decode` owner — a missing/malformed FINISH Status is an
/// error, not a clean end. pvxs resets the connection when a monitor
/// message decode is not good (`clientmon.cpp:596`).
fn classify_raw_monitor_frame(payload: &[u8], order: ByteOrder) -> RawMonitorFrameKind {
    // A MONITOR application frame always carries ioid (4) + subcmd (1).
    // A shorter payload is a truncated control frame, not one to skip.
    if payload.len() < 5 {
        return RawMonitorFrameKind::Invalid(PvaError::Decode(format!(
            "MONITOR frame too short: {} bytes (need >= 5 for ioid+subcmd)",
            payload.len()
        )));
    }
    let subcmd = payload[4];
    if subcmd == 0x00 {
        return RawMonitorFrameKind::Data;
    }
    // pvxs reads `init = subcmd & 0x08` (clientmon.cpp:479) and gates on it
    // BEFORE the FINISH/data branches: a monitor that is no longer Creating
    // but receives an INIT subcmd is a state-machine violation — the buffer
    // faults and pvxs resets the connection (clientmon.cpp:589-605). The raw
    // loop runs only post-START (the monitor is Running), so any INIT here is
    // an invalid frame, never a skippable control frame; the caller closes the
    // circuit through `MonitorTeardown::invalid`. Checked before 0x10 to
    // mirror pvxs's init-first precedence.
    if subcmd & 0x08 != 0 {
        return RawMonitorFrameKind::Invalid(PvaError::Protocol(format!(
            "MONITOR INIT (subcmd {subcmd:#04x}) on a running subscription"
        )));
    }
    if subcmd & 0x10 != 0 {
        // FINISH carries a required Status after the subcmd, and MAY append a
        // final update after it. Both questions are answered by the one owner
        // of the FINISH rule so this loop and the typed decode cannot disagree
        // about whether a body exists. A Status that cannot be DECODED is a
        // wire fault (circuit-fatal, like pvxs's `!M.good()`); a Status that
        // decodes to a non-success value is a remote ERROR carried by a
        // well-formed frame — pvxs keeps the circuit and hands the
        // subscription a `RemoteError` (clientmon.cpp:612-614). Neither may
        // degrade to a clean end-of-stream: that would hide an upstream
        // protocol error from a forwarding gateway.
        return match crate::client_native::decode::monitor_finish_body(payload, order) {
            Ok((st, _)) if !st.is_success() => {
                RawMonitorFrameKind::FinishError(PvaError::RemoteError(st))
            }
            Ok((_, Some(body_start))) => RawMonitorFrameKind::FinishData { body_start },
            Ok((_, None)) => RawMonitorFrameKind::FinishOk,
            Err(e) => RawMonitorFrameKind::Invalid(PvaError::Decode(e)),
        };
    }
    // A server emits only DATA (0x00), INIT (0x08), and FINISH (0x10) on a
    // monitor stream (pvxs servermon.cpp:133-149); START/STOP/ACK subcmds
    // are client->server only. Any other subcmd from the server is a
    // protocol violation, not a benign control frame: this loop forwards
    // bodies without decoding, so swallowing it would desync the stream and
    // hide the violation from a forwarding gateway. pvxs decode-faults such a
    // frame and resets the connection (clientmon.cpp:601-605) — the caller
    // does the same via `MonitorTeardown::invalid`.
    RawMonitorFrameKind::Invalid(PvaError::Protocol(format!(
        "MONITOR unexpected subcmd {subcmd:#04x} on a running subscription"
    )))
}

/// A caller pvRequest the op engines serialize themselves, for the byte
/// order of the connection each INIT goes out on, as pvxs encodes it per
/// INIT with the circuit's current `sendBE` (`clientget.cpp:364-370`,
/// `clientmon.cpp:352-358`). Bytes encoded ahead of the INIT would be
/// replayed onto a re-queued op's or a reconnected monitor's new server.
pub trait EncodePvRequest: Send + Sync {
    /// The request's `descriptor + value` wire form in `order`, or why it
    /// cannot be sent as it was given, which is what the op fails with.
    fn encode_pv_request(&self, order: ByteOrder) -> PvaResult<Vec<u8>>;
}

impl EncodePvRequest for crate::pv_request::PvRequestExpr {
    fn encode_pv_request(&self, order: ByteOrder) -> PvaResult<Vec<u8>> {
        Ok(self.encode(order.is_big()))
    }
}

impl EncodePvRequest for PvField {
    fn encode_pv_request(&self, order: ByteOrder) -> PvaResult<Vec<u8>> {
        encode_pv_request_value(self, order)
    }
}

/// A request as it goes out: unchanged under the type an `any` declares for
/// it, with its own type otherwise.
fn typed_pv_request(
    req: &PvField,
) -> PvaResult<(
    std::borrow::Cow<'_, FieldDesc>,
    std::borrow::Cow<'_, PvField>,
)> {
    use std::borrow::Cow;
    if let PvField::Variant(any) = req
        && let Some(desc) = &any.desc
    {
        return Ok((Cow::Borrowed(desc), Cow::Borrowed(&any.value)));
    }
    super::request_type::with_type(req)
        .map(|(desc, value)| (Cow::Owned(desc), value))
        .map_err(|e| PvaError::InvalidValue(format!("pvRequest: {e}")))
}

/// A monitor's request, checked once and held as its bytes, since each
/// reconnect may be to a server of the other byte order.
struct MonitorRequest {
    little: Vec<u8>,
    big: Vec<u8>,
}

impl MonitorRequest {
    fn new(req: &dyn EncodePvRequest) -> PvaResult<Self> {
        Ok(Self {
            little: req.encode_pv_request(ByteOrder::Little)?,
            big: req.encode_pv_request(ByteOrder::Big)?,
        })
    }

    fn bytes(&self, order: ByteOrder) -> &[u8] {
        match order {
            ByteOrder::Little => &self.little,
            ByteOrder::Big => &self.big,
        }
    }
}

/// A caller's value as it goes out, or, for a value that would go out only
/// in part, the refusal of `what`.
fn encode_type_and_value(
    desc: &FieldDesc,
    value: &PvField,
    order: ByteOrder,
    what: &str,
) -> PvaResult<Vec<u8>> {
    let mut out = Vec::new();
    encode_type_desc(desc, order, &mut out);
    encode_pv_field(value, desc, order, &mut out)
        .map_err(|e| PvaError::InvalidValue(format!("{what}: {e}")))?;
    Ok(out)
}

/// Serialize a pvRequest VALUE to its on-wire `descriptor + value`
/// form in `order`. This is the byte shape a MONITOR INIT pvRequest
/// takes (pvxs `clientmon.cpp:345-346` writes `desc(pvRequest)` then
/// `to_wire_full(R, pvRequest)`), so the result is suitable both as a
/// [`crate::codec::PvaCodec::build_monitor_init`] argument and as
/// a stable cache key for "same pvRequest" deduplication: for a fixed
/// `order`, equal requests have equal bytes, and requests that differ in
/// what they hold have different ones.
///
/// A request given as an `any` that declares its type goes out under it, as
/// it is: so is one read off the wire sent on. Otherwise the type is worked
/// out from the value. A union lists the members the request holds, so its
/// selector may be another number on the wire, of the same member name.
///
/// # Errors
///
/// [`PvaError::InvalidValue`] if no one type describes `req`, such as an
/// array whose elements differ in type, naming the member and the clash.
pub fn encode_pv_request_value(req: &PvField, order: ByteOrder) -> PvaResult<Vec<u8>> {
    let (desc, value) = typed_pv_request(req)?;
    encode_type_and_value(&desc, &value, order, "pvRequest")
}

/// Extract the `record._options` scalar entries from a decoded pvRequest
/// VALUE into the `(name, ScalarValue)` pairs
/// [`MonitorFlow::from_record_options`] consumes. Mirrors the server's
/// pvRequest navigation (`server_native::tcp::monitor_pipeline_options`):
/// root → `record` → `_options` → scalar leaves. A request with no
/// `record._options` structure (a plain monitor) yields an empty list,
/// which `from_record_options` reads as pipeline-disabled — so a forwarded
/// gateway request that never asked for a pipeline opens a plain upstream
/// monitor, matching pvxs.
fn record_options_from_request(req: &PvField) -> Vec<(String, crate::pvdata::ScalarValue)> {
    let root = match crate::pv_request::value_of(req) {
        PvField::Structure(s) => s,
        _ => return Vec::new(),
    };
    let record = match root
        .fields
        .iter()
        .find_map(|(k, v)| (k == "record").then_some(v))
    {
        Some(PvField::Structure(s)) => s,
        _ => return Vec::new(),
    };
    let options = match record
        .fields
        .iter()
        .find_map(|(k, v)| (k == "_options").then_some(v))
    {
        Some(PvField::Structure(s)) => s,
        _ => return Vec::new(),
    };
    options
        .fields
        .iter()
        .filter_map(|(k, v)| match v {
            PvField::Scalar(sv) => Some((k.clone(), sv.clone())),
            _ => None,
        })
        .collect()
}

/// Run a callback monitor's drain on a client-owned task and await its end,
/// so a reply the caller awaits beside this future never waits on the
/// caller to poll it. Dropping the future aborts the task, which ends the
/// subscription as dropping the inline drain did.
async fn drain_on_client_task<D, Fut>(channel: &Channel, drain: D) -> PvaResult<()>
where
    D: FnOnce(DeliveryTask) -> Fut,
    Fut: std::future::Future<Output = PvaResult<()>> + Send + 'static,
{
    struct AbortOnDrop(epics_base_rs::runtime::background::JoinFuture<PvaResult<()>>);
    impl Drop for AbortOnDrop {
        fn drop(&mut self) {
            self.0.abort();
        }
    }
    let mut task = AbortOnDrop(DeliveryTask::spawn(channel, drain)?);
    match (&mut task.0).await {
        Ok(end) => end,
        Err(e) if e.is_cancelled() => Err(PvaError::Protocol("monitor task cancelled".into())),
        // The callback panicked on the client task; raise it in the caller,
        // where it surfaced when the drain ran inline.
        Err(e) => panic!("monitor callback: {e}"),
    }
}

/// `fut`, or `None` once `channel` is closed or the handle owning `state` is
/// stopped: a session's waits between cycles end there, as pvxs `_cancel`
/// ends an op in any state (`clientmon.cpp:305-330`).
async fn until_cancelled<T>(
    channel: &Channel,
    state: &Option<Arc<SubscriptionState>>,
    fut: impl std::future::Future<Output = T>,
) -> Option<T> {
    if state
        .as_ref()
        .is_some_and(|s| s.stop.load(Ordering::Relaxed))
    {
        return None;
    }
    let stopped = async {
        match state {
            Some(s) => s.cancel.notified().await,
            None => std::future::pending().await,
        }
    };
    tokio::select! {
        biased;
        () = channel.until_closed() => None,
        () = stopped => None,
        v = fut => Some(v),
    }
}

/// One kind of monitor subscription as [`run_monitor_session`] drives it: the
/// MONITOR cycle it runs on each connection, and what it announces as the
/// session moves between connections.
trait MonitorCycle {
    /// Names the subscription kind in the session's debug lines.
    const LABEL: &'static str;

    /// One INIT / START / frames cycle on `server`, whose fence tells `end`
    /// an end it hands on.
    fn run<'a>(
        &'a mut self,
        server: Arc<ServerConn>,
        sid: u32,
        on: &'a DeliveryTask,
        state: Option<Arc<SubscriptionState>>,
        end: &CycleEnd,
    ) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>> + Send + 'a;

    /// The cycle about to run is active on `server`.
    fn connected(&mut self, server: &ServerConn);

    /// What the subscriber is told of the cycle about to run's end.
    fn end(&self) -> CycleEnd;
}

/// Drives one monitor subscription across connections: resubscribe after a
/// lost circuit, end on a closed channel, a clean FINISH, `stop()` (when
/// `state` is a handle's) or a remote error.
async fn run_monitor_session<M>(
    channel: Arc<Channel>,
    state: Option<Arc<SubscriptionState>>,
    on: DeliveryTask,
    mut cycle: M,
) -> PvaResult<()>
where
    M: MonitorCycle + Send,
{
    loop {
        let Some(resolved) = until_cancelled(&channel, &state, channel.ensure_active()).await
        else {
            return Ok(());
        };
        let (server, sid) = match resolved {
            Ok(p) => p,
            Err(e) => {
                if channel.is_closed() {
                    return Ok(());
                }
                debug!(pv = %channel.pv_name, err = %e,
                    "{} reconnect failed; retrying in 500ms", M::LABEL);
                let pause = epics_base_rs::runtime::task::sleep(Duration::from_millis(500));
                if until_cancelled(&channel, &state, pause).await.is_none() {
                    return Ok(());
                }
                continue;
            }
        };
        if state
            .as_ref()
            .is_some_and(|s| s.stop.load(Ordering::Relaxed))
        {
            return Ok(());
        }
        cycle.connected(&server);
        let end = cycle.end();
        let ended = cycle.run(server, sid, &on, state.clone(), &end).await;
        end.tell(&ended);
        match ended {
            Ok(_) | Err(MonitorEnd::ChannelClosed) => return Ok(()),
            Err(MonitorEnd::ConnectionLost) => {
                debug!(pv = %channel.pv_name, "{} lost connection; will retry", M::LABEL);
                let pause = epics_base_rs::runtime::task::sleep(Duration::from_millis(200));
                if until_cancelled(&channel, &state, pause).await.is_none() {
                    return Ok(());
                }
            }
            // The only error that ends the subscription: pvxs `RemoteError`
            // sets it Done (`clientmon.cpp:612-614`); an invalid frame took the
            // lost-circuit arm above.
            Err(MonitorEnd::Remote(e)) => return Err(e),
        }
    }
}

/// A subscriber's callback, shared by its session, which runs it with the
/// subscription's transitions, and each cycle's [`Running`] step, which runs
/// it with the updates; both run on the client's callback thread.
type Shared<F> = Arc<parking_lot::Mutex<F>>;

fn shared<F>(callback: F) -> Shared<F> {
    Arc::new(parking_lot::Mutex::new(callback))
}

type TellEnd = Box<dyn FnOnce(&Result<Finish, MonitorEnd>) + Send>;

/// A cycle's end, told its subscriber once: by the fence for an end it hands
/// on, in wire order with the updates and replies around it, as pvxs queues
/// `Finished()` or the disconnect on its loop; by the session otherwise.
#[derive(Clone)]
struct CycleEnd(Shared<Option<TellEnd>>);

impl CycleEnd {
    fn new(tell: impl FnOnce(&Result<Finish, MonitorEnd>) + Send + 'static) -> Self {
        Self(shared(Some(Box::new(tell))))
    }

    fn tell(&self, end: &Result<Finish, MonitorEnd>) {
        let tell = self.0.lock().take();
        if let Some(tell) = tell {
            tell(end);
        }
    }
}

/// A handle kind's end: Finished for a clean one, else Disconnected, a remote
/// error included, since a handle consumer reads no connection state from
/// its `MonitorTermination`.
fn conn_end<C>(conn: &Shared<ConnEventOwner<C>>) -> CycleEnd
where
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    let conn = Arc::clone(conn);
    CycleEnd::new(move |end| {
        let mut conn = conn.lock();
        match end {
            Ok(_) => conn.leave_finished(),
            Err(_) => conn.leave_disconnected(),
        }
    })
}

/// A raw-frames subscription: each update's body is relayed undecoded.
struct RawCycle<F, C> {
    fields: Vec<String>,
    request: Option<MonitorRequest>,
    flow: MonitorFlow,
    callback: Shared<F>,
    conn: Shared<ConnEventOwner<C>>,
}

impl<F, C> MonitorCycle for RawCycle<F, C>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    const LABEL: &'static str = "raw monitor";

    fn run<'a>(
        &'a mut self,
        server: Arc<ServerConn>,
        sid: u32,
        on: &'a DeliveryTask,
        state: Option<Arc<SubscriptionState>>,
        end: &CycleEnd,
    ) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>> + Send + 'a {
        let callback = Arc::clone(&self.callback);
        let relay = move |intro: &Arc<FieldDesc>, body: bytes::Bytes, order: ByteOrder| {
            (callback.lock())(intro, body, order)
        };
        let conn = Arc::clone(&self.conn);
        run_raw_monitor_loop(
            server,
            sid,
            &self.fields,
            self.request.as_ref(),
            self.flow,
            Deliver {
                callback: relay,
                initialized: move |introspection| conn.lock().initialized(introspection),
                end: end.clone(),
                on,
            },
            state,
        )
    }

    fn connected(&mut self, server: &ServerConn) {
        self.conn.lock().enter_connected(server);
    }

    fn end(&self) -> CycleEnd {
        conn_end(&self.conn)
    }
}

/// A decoded subscription delivering the merged value.
struct TypedCycle<F, C> {
    fields: Vec<String>,
    request: Option<MonitorRequest>,
    flow: MonitorFlow,
    callback: Shared<F>,
    conn: Shared<ConnEventOwner<C>>,
}

impl<F, C> MonitorCycle for TypedCycle<F, C>
where
    F: FnMut(&FieldDesc, &PvField) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    const LABEL: &'static str = "monitor";

    fn run<'a>(
        &'a mut self,
        server: Arc<ServerConn>,
        sid: u32,
        on: &'a DeliveryTask,
        state: Option<Arc<SubscriptionState>>,
        end: &CycleEnd,
    ) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>> + Send + 'a {
        let callback = Arc::clone(&self.callback);
        // Adapt the public `FnMut(&FieldDesc, &PvField)` callback to the inner
        // loop's marked-set-carrying signature; these whole-PV / raw / handle
        // monitor APIs deliver the merged value and do not surface the
        // changed set.
        let adapter = move |intro: &Arc<FieldDesc>, value: &PvField, _: UpdateMarks<'_>| {
            (callback.lock())(intro, value)
        };
        let conn = Arc::clone(&self.conn);
        run_monitor_loop(
            server,
            sid,
            &self.fields,
            self.request.as_ref(),
            self.flow,
            Deliver {
                callback: adapter,
                initialized: move |introspection| conn.lock().initialized(introspection),
                end: end.clone(),
                on,
            },
            state,
        )
    }

    fn connected(&mut self, server: &ServerConn) {
        self.conn.lock().enter_connected(server);
    }

    fn end(&self) -> CycleEnd {
        conn_end(&self.conn)
    }
}

/// A [`MonitorEvent`] subscription: data and the transitions pvxs pushes,
/// through one callback, with the pvxs `maskConnected` / `maskDisconnected`
/// gates.
struct EventsCycle<F> {
    request: Option<MonitorRequest>,
    flow: MonitorFlow,
    mask: MonitorEventMask,
    callback: Shared<F>,
}

impl<F> MonitorCycle for EventsCycle<F>
where
    F: FnMut(MonitorEvent) + Send + 'static,
{
    const LABEL: &'static str = "monitor";

    fn run<'a>(
        &'a mut self,
        server: Arc<ServerConn>,
        sid: u32,
        on: &'a DeliveryTask,
        state: Option<Arc<SubscriptionState>>,
        end: &CycleEnd,
    ) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>> + Send + 'a {
        let callback = Arc::clone(&self.callback);
        let data = move |intro: &Arc<FieldDesc>, value: &PvField, marks: UpdateMarks<'_>| {
            (callback.lock())(MonitorEvent::Data {
                intro: Arc::clone(intro),
                value: value.clone(),
                marked: Some(marks.paths()),
            });
        };
        run_monitor_loop(
            server,
            sid,
            &[],
            self.request.as_ref(),
            self.flow,
            Deliver {
                callback: data,
                initialized: |_| {},
                end: end.clone(),
                on,
            },
            state,
        )
    }

    fn connected(&mut self, server: &ServerConn) {
        if !self.mask.mask_connected {
            (self.callback.lock())(MonitorEvent::Connected { peer: server.addr });
        }
    }

    fn end(&self) -> CycleEnd {
        let (callback, mask) = (Arc::clone(&self.callback), self.mask);
        CycleEnd::new(move |end| match end {
            // pvxs pushes `Finished()` on a clean end-of-stream past INIT
            // whatever `maskDiscon` says (clientmon.cpp:409, :719-724), and
            // none for a FINISH on the INIT reply (:677-681).
            Ok(Finish::InStream) => (callback.lock())(MonitorEvent::Finished),
            Err(MonitorEnd::ChannelClosed | MonitorEnd::ConnectionLost)
                if !mask.mask_disconnected =>
            {
                (callback.lock())(MonitorEvent::Disconnected)
            }
            // A remote error reaches the caller in-band, as the future
            // resolves `Err`.
            _ => {}
        })
    }
}

/// Raw-frame monitor entry: like [`op_monitor`] but the
/// callback receives the **raw MONITOR DATA body bytes** (the
/// `changed | value | overrun` triplet from the wire) instead of a
/// decoded [`PvField`]. Bridge gateways feed these directly into
/// [`crate::server_native::RawMonitorEvent`] for downstream
/// re-emission without an intermediate decode.
///
/// Callback shape: `(intro: &Arc<FieldDesc>, body: bytes::Bytes,
/// byte_order: ByteOrder)`. Body is refcount-shared (cheap clone). Every
/// frame of one INIT cycle carries the same `intro` Arc, and each INIT
/// (the first and every reopen) allocates a new one, so `Arc::ptr_eq`
/// tells whether two frames were described by the same INIT.
#[deprecated(
    note = "reports no disconnect, so a server that goes away leaves its last value standing; use `op_monitor_raw_frames_handle`, whose `on_conn` reports it"
)]
pub async fn op_monitor_raw_frames<F>(
    channel: &Arc<Channel>,
    fields: &[&str],
    pipeline_size: u32,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
{
    monitor_raw_frame_values(channel, fields, pipeline_size, callback).await
}

/// The value-only raw-frames monitor behind the deprecated
/// [`op_monitor_raw_frames`] and `PvaClient::pvmonitor_raw_frames`.
pub(crate) async fn monitor_raw_frame_values<F>(
    channel: &Arc<Channel>,
    fields: &[&str],
    pipeline_size: u32,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
{
    let fields_owned: Vec<String> = fields.iter().map(|s| s.to_string()).collect();
    let ch = channel.clone();
    drain_on_client_task(channel, move |on| {
        run_monitor_session(
            ch,
            None,
            on,
            RawCycle {
                fields: fields_owned,
                request: None,
                flow: MonitorFlow::window(pipeline_size),
                callback: shared(callback),
                conn: shared(ConnEventOwner::unobserved()),
            },
        )
    })
    .await
}

/// Like [`op_monitor_raw_frames`] but returns a
/// [`SubscriptionHandle`] for pause/resume/stats. The inner raw
/// monitor loop runs in a spawned task so the bridge gateway can wire
/// downstream watermark events into upstream pipeline-pause control
/// messages without an intermediate decode/encode pass.
///
/// `on_conn` receives this subscription's connection-state transitions
/// ([`MonitorConnEvent`]) — the ONLY place a consumer may learn that the
/// upstream came or went. It is a required parameter, not an option, so no
/// call site can open a raw monitor with no way to observe a disconnect
/// (the shape that produced the §12.8 defect family).
///
/// Every frame of one INIT cycle carries the same descriptor `Arc`, and
/// each INIT (the first and every reopen) allocates a new one. Fails if the
/// client's callback thread cannot start.
pub fn op_monitor_raw_frames_handle<F, C>(
    channel: Arc<Channel>,
    fields: &[&str],
    pipeline_size: u32,
    callback: F,
    on_conn: C,
) -> PvaResult<SubscriptionHandle>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    let fields_owned: Vec<String> = fields.iter().map(|s| s.to_string()).collect();
    spawn_raw_frames_handle(
        channel,
        fields_owned,
        None,
        pipeline_size,
        0,
        callback,
        on_conn,
    )
}

/// Raw-frame monitor handle that forwards a caller-supplied pvRequest
/// VALUE verbatim (re-encoded per upstream connection) instead of
/// deriving the request from a field-name list. The PVA gateway uses
/// this to open an upstream monitor carrying the DOWNSTREAM client's
/// MONITOR INIT pvRequest, so the upstream server applies the same field
/// projection / `record._options._filter` chain the client asked for —
/// pva2pva `p2pApp/channel.cpp:157-193` forwards the serialized
/// downstream pvRequest rather than a gateway-default request, and
/// `moncache.cpp:34-37` caches one upstream monitor per distinct
/// request.
///
/// Every frame of one INIT cycle carries the same descriptor `Arc`, and
/// each INIT (the first and every reopen) allocates a new one. Fails if the
/// client's callback thread cannot start, or if no one type describes
/// `pv_request`.
pub fn op_monitor_raw_frames_handle_with_request<F, C>(
    channel: Arc<Channel>,
    pv_request: PvField,
    pipeline_size: u32,
    callback: F,
    on_conn: C,
) -> PvaResult<SubscriptionHandle>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    spawn_raw_frames_handle(
        channel,
        Vec::new(),
        Some(pv_request),
        pipeline_size,
        0,
        callback,
        on_conn,
    )
}

pub(crate) fn spawn_raw_frames_handle<F, C>(
    channel: Arc<Channel>,
    fields_owned: Vec<String>,
    pv_request: Option<PvField>,
    pipeline_size: u32,
    local_depth: usize,
    callback: F,
    on_conn: C,
) -> PvaResult<SubscriptionHandle>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    let request = pv_request
        .as_ref()
        .map(|req| MonitorRequest::new(req))
        .transpose()?;
    // Flow control shares one origin with the wire request: a forwarded
    // pvRequest's own `record._options.{pipeline,queueSize,ackAny}` drive
    // the INIT pipeline bit / `nack` trailer and ACK cadence (pvxs
    // MonitorBuilder::exec, clientmon.cpp:761-808), exactly as the typed
    // `op_monitor_raw` path. A gateway forwarding a downstream request that
    // omits `pipeline=true` therefore opens a plain upstream monitor and
    // sends no ACKs — matching pvxs, whose servers enable pipeline only
    // from the pvRequest (servermon.cpp:523-552). With no forwarded request
    // the client's configured window stands (the auto-built request injects
    // the matching options).
    let flow = match &pv_request {
        Some(req) => {
            MonitorFlow::from_record_options(&record_options_from_request(req), pipeline_size)
        }
        None => MonitorFlow::window(pipeline_size),
    };
    let state = Arc::new(SubscriptionState {
        local_depth,
        ..SubscriptionState::new(flow.queue_size)
    });
    let state_for_task = state.clone();

    let task = DeliveryTask::spawn(&Arc::clone(&channel), move |on| {
        run_monitor_session(
            channel,
            Some(state_for_task),
            on,
            RawCycle {
                fields: fields_owned,
                request,
                flow,
                callback: shared(callback),
                // Single owner of this subscription's connection-state transitions.
                conn: shared(ConnEventOwner::new(on_conn)),
            },
        )
    })?;

    Ok(SubscriptionHandle {
        state,
        task: Some(task),
    })
}

/// A cycle's update callback, with the client's callback thread its
/// circuit's fence runs it on.
struct Deliver<'a, F, I> {
    callback: F,
    /// Called once the server accepts the cycle's INIT, before its START,
    /// with the type it carried.
    initialized: I,
    end: CycleEnd,
    on: &'a DeliveryTask,
}

fn run_raw_monitor_loop<F, I>(
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    fields: &[String],
    request: Option<&MonitorRequest>,
    flow: MonitorFlow,
    deliver: Deliver<'_, F, I>,
    state: Option<Arc<SubscriptionState>>,
) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send + 'static,
    I: FnOnce(Arc<FieldDesc>) + Send,
{
    let Deliver {
        callback,
        initialized,
        end,
        on,
    } = deliver;
    let order = server.byte_order();
    let big_endian = matches!(order, ByteOrder::Big);
    // Flow control and the wire request share one origin. A caller-
    // supplied pvRequest is sent as given, and `flow` was derived from
    // that SAME request's `record._options` (see `spawn_raw_frames_handle`
    // / `record_options_from_request`), so the INIT pipeline bit + `nack`
    // trailer and the ACK cadence below cannot disagree with the wire
    // `queueSize`/`pipeline` the server negotiates. Servers enable pipeline
    // only from the pvRequest (pvxs servermon.cpp:523-552), not the INIT
    // subcmd bit, so a forwarded request without `pipeline=true` opens a
    // plain upstream monitor here too. With no caller request the
    // auto-built pvRequest injects the pipeline options iff `flow.pipeline`
    // (the client's configured window).
    let refs: Vec<&str> = fields.iter().map(|s| s.as_str()).collect();
    let pv_req: std::borrow::Cow<'_, [u8]> = match request {
        Some(req) => std::borrow::Cow::Borrowed(req.bytes(order)),
        None if flow.pipeline => {
            // Empty field list → empty `field {}` sub-structure, which
            // `request_to_mask` reads as "select the whole structure"
            // (pv_request.rs `request_field.is_empty()`). Forcing a
            // `field(value)` here narrowed the default monitor to the
            // `value` leaf and broke any PV whose top-level descriptor is
            // not a structure with a `value` member (e.g. a bare-scalar
            // `SharedPV`): the server rejects `field(value)` with
            // `RequestMaskError::EmptyMask`.
            std::borrow::Cow::Owned(crate::pv_request::build_pv_request_pipeline(
                &refs,
                flow.queue_size,
                big_endian,
            ))
        }
        None if fields.is_empty() => std::borrow::Cow::Borrowed(sentinel_all_fields()),
        None => std::borrow::Cow::Owned(build_pv_request_fields(&refs, big_endian)),
    };
    run_monitor_engine(
        server,
        sid,
        pv_req,
        flow,
        on,
        state,
        MonitorSinks {
            frames: RawFrameSink { callback },
            initialized,
            end,
        },
    )
}

/// What one post-START MONITOR frame produced.
enum FrameStep {
    /// An update reached the subscriber. `srv_squash`: the server's overrun
    /// bitset was non-empty. `last`: the update rode on the FINISH frame, so
    /// the stream ends after it.
    Delivered { srv_squash: bool, last: bool },
    /// The subscription ended, already routed through the teardown owner.
    End(Result<Finish, MonitorEnd>),
}

/// What [`run_monitor_engine`] hands a cycle's answers to: `initialized` once
/// the server accepts the INIT, on the cycle's own task; `frames` from START
/// on, and `end` an end there, on the circuit's fence.
struct MonitorSinks<S, I> {
    frames: S,
    initialized: I,
    end: CycleEnd,
}

/// The per-frame classify-and-deliver step: the only part of a MONITOR cycle
/// the typed and raw paths do not share. `Err` is a frame invalid for this
/// subscription, which [`run_monitor_engine`] faults the circuit on.
trait FrameSink {
    fn on_frame(
        &mut self,
        frame: &Frame,
        intro: &Arc<FieldDesc>,
        order: ByteOrder,
        td: &MonitorTeardown<'_>,
    ) -> Result<FrameStep, PvaError>;
}

/// Relays each update's `changed | value | overrun` body undecoded.
struct RawFrameSink<F> {
    callback: F,
}

impl<F> FrameSink for RawFrameSink<F>
where
    F: FnMut(&Arc<FieldDesc>, bytes::Bytes, ByteOrder) + Send,
{
    #[inline]
    fn on_frame(
        &mut self,
        frame: &Frame,
        intro: &Arc<FieldDesc>,
        order: ByteOrder,
        td: &MonitorTeardown<'_>,
    ) -> Result<FrameStep, PvaError> {
        // classify the frame through the single control-frame
        // owner. A too-short frame and a FINISH with a missing/malformed
        // Status are INVALID — never silently skipped (`continue`) nor
        // degraded to a clean end (`Ok(())`), which would hide upstream
        // protocol corruption from a forwarding gateway.
        // `body_start` is where this frame's `changed | value | overrun` body
        // begins; `last` marks the FINISH that ends the stream after it.
        let (body_start, last) = match classify_raw_monitor_frame(&frame.payload, order) {
            // subcmd 0x00: DATA — body follows ioid+subcmd directly.
            RawMonitorFrameKind::Data => (5, false),
            // FINISH carrying a last update: relay the body, then end — pvxs
            // queues the update before its `Finished()` marker
            // (`clientmon.cpp:557-566,715-724`), so a downstream subscriber
            // must see it rather than have it dropped with the frame.
            RawMonitorFrameKind::FinishData { body_start } => (body_start, true),
            // The owner's release unpublishes the op on FINISH
            // so a later `pause()` / `resume()` / `drop()` doesn't act on a
            // (sid, ioid) the client has already unregistered and the server
            // has already finalised. pvxs `clientmon.cpp:743-754` treats
            // FINISH as the operation-owner cleanup path: state→Done, IOID
            // maps erased, no DESTROY sent.
            RawMonitorFrameKind::FinishOk => {
                return Ok(FrameStep::End(td.finished(Finish::InStream)));
            }
            // Remote error status on a well-formed FINISH — op-local, the
            // circuit keeps serving its other channels.
            RawMonitorFrameKind::FinishError(e) => return Ok(FrameStep::End(Err(td.remote(e)))),
            // Invalid MONITOR frame — pvxs `bev.reset()` (clientmon.cpp:601-605).
            RawMonitorFrameKind::Invalid(e) => return Err(e),
        };
        // Body = changed | value | overrun (raw), a view of the frame's own
        // allocation that every downstream subscriber shares.
        let body = frame.payload.slice(body_start..);
        (self.callback)(intro, body, order);
        // this raw forwarding path's contract is to relay
        // the body (changed | value | overrun) downstream WITHOUT an
        // intermediate decode, so it does not parse the trailing
        // overrun bitset and `n_srv_squash` is not derived here.
        // The overrun travels intact in `body` and is decoded by the
        // downstream consumer; the typed `run_monitor_loop` path
        // populates `n_srv_squash`. Adding a full value decode purely
        // to read the overrun would defeat this path's purpose.
        Ok(FrameStep::Delivered {
            srv_squash: false,
            last,
        })
    }
}

/// Decodes each update into the subscription's complete value.
struct TypedFrameSink<F> {
    callback: F,
    /// The value every update of this cycle decodes into, so unmarked leaves
    /// keep what earlier updates set (pvxs cc5d382 "complete" updates, kept
    /// by `cache_sync` into the subscription's prototype). `None` until the
    /// cycle's first update.
    value: Option<PvField>,
}

impl<F> FrameSink for TypedFrameSink<F>
where
    F: FnMut(&Arc<FieldDesc>, &PvField, UpdateMarks<'_>) + Send,
{
    #[inline]
    fn on_frame(
        &mut self,
        frame: &Frame,
        shared: &Arc<FieldDesc>,
        _order: ByteOrder,
        td: &MonitorTeardown<'_>,
    ) -> Result<FrameStep, PvaError> {
        let intro: &FieldDesc = shared;
        let value = self
            .value
            .get_or_insert_with(|| crate::pvdata::encode::default_value_for(intro));
        // Decode with no shared cache. The reader side
        // (`flatten_type_cache_markers`) has already flattened every
        // `0xFD`/`0xFE` type-cache marker — both the INIT descriptor and
        // any `any`/`variant` value markers — into a single self-contained
        // frame in wire order, so this DATA frame embeds its own inline types
        // and needs no connection-level registry to resolve.
        match crate::decode::decode_monitor_frame_into(frame, intro, value) {
            Ok(crate::decode::MonitorFrame::Update {
                changed,
                overrun,
                last,
            }) => {
                let changed = &changed;
                (self.callback)(shared, value, UpdateMarks { intro, changed });
                // A non-empty overrun bitset means the server coalesced
                // updates because we fell behind. An update riding on a
                // FINISH is queued ahead of the `Finished()` marker
                // (`clientmon.cpp:557-566,715-724`): the subscriber sees the
                // last value, then end-of-stream.
                Ok(FrameStep::Delivered {
                    srv_squash: !overrun.is_empty(),
                    last,
                })
            }
            Ok(crate::decode::MonitorFrame::Finish(status)) => {
                if status.is_success() {
                    return Ok(FrameStep::End(td.finished(Finish::InStream)));
                }
                // A non-success Status on a well-formed frame is data, not a
                // wire fault: pvxs delivers it as a per-subscription
                // `RemoteError` and keeps the circuit (clientmon.cpp:612-614).
                Ok(FrameStep::End(
                    Err(td.remote(PvaError::RemoteError(status))),
                ))
            }
            Ok(crate::decode::MonitorFrame::Init) => {
                // A second INIT while the monitor is already Running is a
                // state-machine violation. pvxs accepts only Creating+INIT,
                // Idle+non-INIT, or Running+non-INIT, and resets the
                // connection otherwise (clientmon.cpp:568-605) — so this goes
                // through the same `invalid` owner the raw path's
                // `RawMonitorFrameKind::Invalid` uses, instead of being
                // treated as harmless.
                Err(PvaError::Protocol(
                    "MONITOR: unexpected second INIT on a running subscription".into(),
                ))
            }
            Err(e) => {
                // A decode fault on a post-INIT MONITOR frame (truncated DATA
                // body, missing trailing overrun bitset, malformed FINISH
                // Status) is a CONNECTION-level protocol fault: pvxs logs
                // "sends invalid MONITOR.  Disconnecting..." and drops the
                // circuit — `bev.reset()` (clientmon.cpp:601-605). The frame
                // was decoded against the connection's shared reader type
                // cache, so a half-decoded frame can leave that cache
                // mutated; ending only THIS subscription would leave the
                // circuit serving its other channels from it. Route it
                // through the teardown owner, which closes the circuit first.
                // (Ending only the subscription also desyncs pipeline ACK
                // accounting — the skipped frame's credit is never returned,
                // stalling a window-limited server.)
                Err(PvaError::Protocol(format!("MONITOR decode error: {e}")))
            }
        }
    }
}

/// One MONITOR subscription cycle on one connection: INIT, START, then the
/// frame loop, with the per-frame step supplied by `sink`. The typed and raw
/// paths share it, so a lifecycle rule lands on both at once.
async fn run_monitor_engine<S, I>(
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    pv_req: std::borrow::Cow<'_, [u8]>,
    flow: MonitorFlow,
    on: &DeliveryTask,
    state: Option<Arc<SubscriptionState>>,
    sinks: MonitorSinks<S, I>,
) -> Result<Finish, MonitorEnd>
where
    S: FrameSink + Send + 'static,
    I: FnOnce(Arc<FieldDesc>) + Send,
{
    let MonitorSinks {
        frames: sink,
        initialized,
        end,
    } = sinks;
    let order = server.byte_order();
    let codec = PvaCodec {
        big_endian: matches!(order, ByteOrder::Big),
    };
    // MONITOR is the one server-driven slot, so it is the one slot that
    // needs a bound: `queueSize` deep, squashing the tail on overflow
    // (pvxs `clientmon.cpp:52,683-699`). Armed with the INIT
    // introspection below, before START — a squash is a changed-bitset
    // merge and needs the descriptor.
    let (ioid, stream) = server.register_ioid_monitor(
        sid,
        Command::Monitor.code(),
        flow.queue_size as usize,
        flow.pipeline,
    );
    if let Some(state) = &state {
        stream.lengthen(state.local_depth, on.work());
    }
    let op = Arc::new(MonitorOp::new(server.clone(), sid, ioid));
    // Single teardown owner for every exit below (see `MonitorTeardown`).
    let td = MonitorTeardown {
        op: &op,
        state: state.as_ref(),
    };
    if state
        .as_ref()
        .is_some_and(|s| s.stop.load(Ordering::Relaxed))
    {
        return Err(td.cancelled());
    }

    // INIT — the pipeline bit + initial `nack` (credit window) trailer
    // are written iff `flow.pipeline`, carrying the negotiated
    // `queue_size` (pvxs `clientmon.cpp:333-348` writes `queueSize` only
    // `if(pipeline)`).
    let init_req =
        codec.build_monitor_init(sid, ioid, &pv_req, flow.pipeline.then_some(flow.queue_size));
    op.init(init_req).map_err(|_| td.lost())?;
    let init_frame = match recv_monitor_init(&state, &stream).await {
        MonitorInit::Reply(f) => f,
        MonitorInit::Cancelled => return Err(td.cancelled()),
        MonitorInit::Lost => return Err(td.lost()),
    };
    let init = match decode_op_response(&init_frame, None) {
        Ok(OpResponse::Init(i)) => {
            // pvxs counts a MONITOR frame once it fits the op's state
            // (`clientmon.cpp:608`), the refusing INIT included.
            server.count_chan_rx(sid, &init_frame);
            i
        }
        // A reply that is not the INIT this Creating monitor expects is a
        // state-machine violation: pvxs faults the buffer and resets the
        // circuit (clientmon.cpp:581-605).
        Ok(other) => {
            return Err(td.invalid(PvaError::Protocol(format!(
                "expected MONITOR INIT, got {other:?}"
            ))));
        }
        // Decode fault in the INIT body — circuit-fatal, exactly as for the
        // one-shot ops (`accept_op_reply`).
        Err(e) => return Err(td.invalid(e)),
    };
    op.answered();
    let last = init.subcmd & 0x10 != 0;
    if !init.status.is_success() {
        // A non-success INIT Status is data, not a wire fault: pvxs sets
        // `update.exc = RemoteError` and leaves the circuit alive
        // (clientmon.cpp:612-614).
        return Err(td.remote(PvaError::RemoteError(init.status)));
    }
    let intro = reply_type(init.introspection, "MONITOR");
    if last {
        // pvxs hands `onInit` an empty prototype for a NULL type; there is
        // no type to tell here.
        if let Ok(d) = intro {
            initialized(Arc::new(d));
        }
        return td.finished(Finish::AtInit);
    }
    let intro = match intro {
        Ok(d) => Arc::new(d),
        Err(e) => return Err(td.remote(e)),
    };
    // The backlog can merge only once it knows the descriptor. Armed
    // HERE — after the INIT reply, before START — so the invariant
    // "a squashable DATA frame implies an armed backlog" holds by the
    // protocol handshake, not by timing: the server may not send DATA
    // before it receives the START below.
    let counters = state
        .as_ref()
        .map_or_else(Arc::default, |s| s.counters.clone());
    stream.arm(intro.clone(), counters);
    initialized(intro.clone());
    // From START on, the circuit's fence hands each update to this step on
    // the client's callback thread; attached first, so none can arrive
    // before it.
    let (landed, mut ended) = tokio::sync::oneshot::channel();
    stream.attach(
        Box::new(Running {
            sink,
            intro,
            order,
            op: Arc::clone(&op),
            state: state.clone(),
            ack_at: flow.ack_at,
            // A failed ACK means the channel or circuit is ending, which
            // closes the stream: the updates already read are still
            // delivered, ahead of the end read after them
            // (`clientmon.cpp:409-421`, `:743-747`).
            acking: flow.pipeline,
            events_since_ack: 0,
            end,
            landed: Some(landed),
        }),
        on,
    );
    // START with pipeline ack window — unless the handle was paused
    // before this cycle, which leaves the op Idle for resume() to start.
    // The op is published to pause()/resume() and teardown() in one step.
    let started = match &state {
        Some(s) => {
            let mut c = s.control.lock();
            if s.stop.load(Ordering::Relaxed) {
                false
            } else {
                let started = op.start(c.paused);
                if started {
                    c.op = Some(op.clone());
                }
                started
            }
        }
        None => op.start(false),
    };
    if !started {
        return Err(td.cancelled());
    }
    // Handle present: race the cycle's end against an explicit cancel so
    // a stop issued while no server data is arriving ends the cycle
    // immediately instead of parking forever on an idle monitor. pvxs
    // wakes the worker the same way — `_cancel` runs through
    // `loop.tryInvoke` (clientmon.cpp:810-824). The handle's teardown may
    // already have ended the op; `MonitorOp::end` ends it once, so both
    // orders send the one DESTROY.
    let stopped = async {
        match &state {
            Some(s) if !s.stop.load(Ordering::Relaxed) => s.cancel.notified().await,
            Some(_) => {}
            None => std::future::pending().await,
        }
    };
    let landed = tokio::select! {
        biased;
        () = stopped => None,
        landed = &mut ended => Some(landed),
    };
    let ended = match landed {
        Some(landed) => landed,
        None => {
            stream.cancel();
            ended.await
        }
    };
    match ended {
        Ok(Ended::Cycle(end)) => end,
        // The callback panicked on the fence's task; raise it in this
        // cycle's, where it surfaced when the cycle ran its callbacks.
        Ok(Ended::Panicked(panic)) => epics_base_rs::runtime::background::facility::resume(panic),
        Err(_) => Err(td.lost()),
    }
}

/// How a [`Running`] step ended its cycle.
enum Ended {
    Cycle(Result<Finish, MonitorEnd>),
    Panicked(Box<dyn std::any::Any + Send>),
}

/// One cycle's post-START step, which its circuit's fence runs for each
/// update on the client's callback thread.
struct Running<S> {
    sink: S,
    intro: Arc<FieldDesc>,
    order: ByteOrder,
    op: Arc<MonitorOp>,
    state: Option<Arc<SubscriptionState>>,
    ack_at: u32,
    acking: bool,
    events_since_ack: u32,
    end: CycleEnd,
    landed: Option<tokio::sync::oneshot::Sender<Ended>>,
}

impl<S: FrameSink> Running<S> {
    /// The cycle's end, if `frame` ended it.
    fn step(&mut self, frame: &Frame) -> Option<Result<Finish, MonitorEnd>> {
        let td = MonitorTeardown {
            op: &self.op,
            state: self.state.as_ref(),
        };
        // Honour stop() — caller dropped the handle or called stop_sync().
        if self
            .state
            .as_ref()
            .is_some_and(|s| s.stop.load(Ordering::Relaxed))
        {
            return Some(Err(td.cancelled()));
        }
        let step = match self.sink.on_frame(frame, &self.intro, self.order, &td) {
            Ok(step) => step,
            Err(e) => return Some(Err(td.invalid(e))),
        };
        self.op.server.count_chan_rx(self.op.sid, frame);
        let (srv_squash, last) = match step {
            FrameStep::Delivered { srv_squash, last } => (srv_squash, last),
            FrameStep::End(end) => return Some(end),
        };
        self.events_since_ack += 1;
        if let Some(s) = &self.state {
            let mut st = s.stats.lock();
            st.n_delivered += 1;
            if srv_squash {
                st.n_srv_squash += 1;
            }
            if self.events_since_ack > st.max_events_per_ack {
                st.max_events_per_ack = self.events_since_ack;
            }
        }
        if last {
            // The update was this stream's last; finish exactly as a
            // status-only FINISH does (no ACK — the op is over).
            return Some(td.finished(Finish::InStream));
        }
        if self.acking && self.events_since_ack >= self.ack_at {
            if self.op.ack(self.events_since_ack) {
                if let Some(s) = &self.state {
                    s.stats.lock().n_acks += 1;
                }
                self.events_since_ack = 0;
            } else {
                self.acking = false;
            }
        }
        None
    }

    fn land(&mut self, ended: Ended) {
        let ended = match ended {
            Ended::Cycle(end) => match epics_base_rs::runtime::background::facility::contain(
                std::panic::AssertUnwindSafe(|| self.end.tell(&end)),
            ) {
                Ok(()) => Ended::Cycle(end),
                Err(panic) => Ended::Panicked(panic),
            },
            // The cycle raises the panic and never reaches the session's
            // tell: the subscriber hears of the end as of a lost circuit.
            Ended::Panicked(panic) => {
                let _ = epics_base_rs::runtime::background::facility::contain(
                    std::panic::AssertUnwindSafe(|| {
                        self.end.tell(&Err(MonitorEnd::ConnectionLost))
                    }),
                );
                Ended::Panicked(panic)
            }
        };
        if let Some(landed) = self.landed.take() {
            let _ = landed.send(ended);
        }
    }
}

impl<S: FrameSink + Send> super::monitor_queue::Deliver for Running<S> {
    fn deliver(&mut self, frame: &Frame) -> bool {
        let ended = match epics_base_rs::runtime::background::facility::contain(
            std::panic::AssertUnwindSafe(|| self.step(frame)),
        ) {
            Ok(None) => return true,
            Ok(Some(end)) => Ended::Cycle(end),
            Err(panic) => {
                let td = MonitorTeardown {
                    op: &self.op,
                    state: self.state.as_ref(),
                };
                td.cancelled();
                Ended::Panicked(panic)
            }
        };
        self.land(ended);
        false
    }

    fn closed(&mut self) {
        let td = MonitorTeardown {
            op: &self.op,
            state: self.state.as_ref(),
        };
        let end = Err(td.lost());
        self.land(Ended::Cycle(end));
    }

    fn cancelled(&mut self) {
        let td = MonitorTeardown {
            op: &self.op,
            state: self.state.as_ref(),
        };
        let end = Err(td.cancelled());
        self.land(Ended::Cycle(end));
    }
}

#[deprecated(
    note = "reports no disconnect, so a server that goes away leaves its last value standing; use `op_monitor_events`, whose `MonitorEvent::Data` carries the descriptor and the value"
)]
pub async fn op_monitor<F>(
    channel: &Arc<Channel>,
    fields: &[&str],
    pipeline_size: u32,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(&FieldDesc, &PvField) + Send + 'static,
{
    let fields = fields.iter().map(|s| s.to_string()).collect();
    monitor_values(
        channel,
        fields,
        None,
        MonitorFlow::window(pipeline_size),
        callback,
    )
    .await
}

/// `op_monitor` variant carrying a caller pvRequest. Threads
/// `record[queueSize=N,pipeline=true,...]` and custom field-mask
/// selections through to MONITOR INIT. pvxs
/// `Context::monitor(name).pvRequest(...)` parity. Every reconnect cycle
/// sends the request in the new connection's byte order.
#[deprecated(
    note = "reports no disconnect, so a server that goes away leaves its last value standing; use `op_monitor_events` with `Some(request)`"
)]
pub async fn op_monitor_raw<F>(
    channel: &Arc<Channel>,
    pv_req: Box<dyn EncodePvRequest>,
    flow: MonitorFlow,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(&FieldDesc, &PvField) + Send + 'static,
{
    monitor_values(channel, Vec::new(), Some(pv_req), flow, callback).await
}

/// The value-only monitor behind the deprecated [`op_monitor`],
/// [`op_monitor_raw`] and their `PvaClient` wrappers.
pub(crate) async fn monitor_values<F>(
    channel: &Arc<Channel>,
    fields: Vec<String>,
    request: Option<Box<dyn EncodePvRequest>>,
    flow: MonitorFlow,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(&FieldDesc, &PvField) + Send + 'static,
{
    let request = request.map(|req| MonitorRequest::new(&*req)).transpose()?;
    let ch = channel.clone();
    drain_on_client_task(channel, move |on| {
        run_monitor_session(
            ch,
            None,
            on,
            TypedCycle {
                fields,
                request,
                flow,
                callback: shared(callback),
                conn: shared(ConnEventOwner::unobserved()),
            },
        )
    })
    .await
}

/// Like [`op_monitor`] but returns a [`SubscriptionHandle`] for
/// pause/resume/stats. The inner monitor loop runs in a spawned task
/// and stops when the handle's `stop()` is called or when the channel
/// is closed.
///
/// `on_conn` receives this subscription's connection-state transitions
/// ([`MonitorConnEvent`]) — the ONLY place a consumer may learn that the
/// upstream came or went. It is a required parameter, not an option, so no
/// call site can open a handle monitor with no way to observe a disconnect
/// (the shape that produced the §12.8 defect family). Fails if the client's
/// callback thread cannot start.
pub fn op_monitor_handle<F, C>(
    channel: Arc<Channel>,
    fields: &[&str],
    pipeline_size: u32,
    callback: F,
    on_conn: C,
) -> PvaResult<SubscriptionHandle>
where
    F: FnMut(&FieldDesc, &PvField) + Send + 'static,
    C: FnMut(MonitorConnEvent) + Send + 'static,
{
    let fields_owned: Vec<String> = fields.iter().map(|s| s.to_string()).collect();
    let flow = MonitorFlow::window(pipeline_size);
    let state = Arc::new(SubscriptionState::new(flow.queue_size));
    let state_for_task = state.clone();

    let task = DeliveryTask::spawn(&Arc::clone(&channel), move |on| {
        run_monitor_session(
            channel,
            Some(state_for_task),
            on,
            TypedCycle {
                fields: fields_owned,
                request: None,
                flow,
                callback: shared(callback),
                // Single owner of this subscription's connection-state transitions.
                conn: shared(ConnEventOwner::new(on_conn)),
            },
        )
    })?;

    Ok(SubscriptionHandle {
        state,
        task: Some(task),
    })
}

/// Run a monitor and deliver [`MonitorEvent`] values to `callback`.
/// Bridges the per-update `(FieldDesc, PvField)` shape of the inner
/// loop to pvxs's typed event stream. The mask flags control whether
/// `Connected`/`Disconnected`/`Finished` events surface or stay
/// suppressed (pvxs `maskConnected` / `maskDisconnected`).
///
/// `request` is the caller's pvRequest (`None` = the
/// default all-fields request); `flow` carries the negotiated
/// `record._options.{pipeline,queueSize}` window. The descriptor handed
/// to every [`MonitorEvent::Data`] is the monitor's own INIT
/// introspection, so a projected request (`field(alarm)`) yields the
/// projected shape — no separate GET_FIELD is needed.
pub async fn op_monitor_events<F>(
    channel: &Arc<Channel>,
    request: Option<Box<dyn EncodePvRequest>>,
    flow: MonitorFlow,
    mask: MonitorEventMask,
    callback: F,
) -> PvaResult<()>
where
    F: FnMut(MonitorEvent) + Send + 'static,
{
    let request = request.map(|req| MonitorRequest::new(&*req)).transpose()?;
    let ch = channel.clone();
    drain_on_client_task(channel, move |on| {
        run_monitor_session(
            ch,
            None,
            on,
            EventsCycle {
                request,
                flow,
                mask,
                callback: shared(callback),
            },
        )
    })
    .await
}

/// Which reply carried the FINISH, with a success Status, that ended a cycle.
#[derive(Debug)]
enum Finish {
    /// The INIT reply, for which pvxs queues no `Finished()`
    /// (`clientmon.cpp:677-681` against `:719-724`).
    AtInit,
    /// A later reply.
    InStream,
}

/// How a MONITOR loop ended.
///
/// pvxs splits monitor failures into two classes and the port must not blur
/// them:
///
/// * A frame that fails to decode, or that violates the subscription state
///   machine, is a CONNECTION-level protocol violation. pvxs logs "sends
///   invalid MONITOR.  Disconnecting..." and drops the whole virtual circuit
///   — `bev.reset()` (`clientmon.cpp:601-605`) — because the frame was
///   decoded against the connection's shared `rxRegistry` type cache, which a
///   half-decoded frame may already have mutated. Every subscription on that
///   circuit, this one included, then sees a lost circuit and resubscribes
///   (`SubscriptionImpl::disconnected`, `:379-416`). → [`MonitorEnd::ConnectionLost`].
/// * A non-success `Status` inside a well-formed reply is *data*, not a
///   fault: pvxs turns it into a per-subscription `RemoteError`
///   (`clientmon.cpp:612-614`) and leaves the circuit serving. →
///   [`MonitorEnd::Remote`]. So does a successful INIT with a NULL type,
///   after its DESTROY ([`MonitorTeardown::remote`]).
#[derive(Debug)]
enum MonitorEnd {
    ChannelClosed,
    ConnectionLost,
    /// Op-local: the peer reported an error `Status` on a well-formed frame.
    /// The circuit is intact and still serving its other channels.
    Remote(PvaError),
}

/// The single teardown owner for one MONITOR subscription.
///
/// MUST: every exit from [`run_monitor_loop`] / [`run_raw_monitor_loop`] —
/// clean end, cancel, callback panic, connection loss, remote error, invalid
/// frame — passes through exactly one method here, which ends the cycle's [`MonitorOp`] and
/// unpublishes it from the handle.
struct MonitorTeardown<'a> {
    op: &'a MonitorOp,
    state: Option<&'a Arc<SubscriptionState>>,
}

impl MonitorTeardown<'_> {
    /// End the cycle's op and unpublish it from the handle.
    fn release(&self) {
        self.op.end();
        if let Some(s) = self.state {
            s.control.lock().op.take();
        }
    }

    /// Clean end of stream (FINISH with a success Status): the server ended
    /// the op (`clientmon.cpp:743-754`).
    fn finished(&self, at: Finish) -> Result<Finish, MonitorEnd> {
        self.release();
        Ok(at)
    }

    /// The subscriber cancelled (`stop()` / handle dropped), or its callback
    /// panicked.
    fn cancelled(&self) -> MonitorEnd {
        self.release();
        MonitorEnd::ChannelClosed
    }

    /// The circuit went away underneath us; the driver re-searches and
    /// resubscribes.
    fn lost(&self) -> MonitorEnd {
        self.release();
        MonitorEnd::ConnectionLost
    }

    /// Op-local: the server's error, on the FINISH that ends the stream or
    /// on the INIT reply, which pvxs delivers as a `RemoteError` to this
    /// subscription, keeping the circuit (`clientmon.cpp:612-614`), or an
    /// INIT reply with a NULL type. pvxs keeps a NULL-typed subscription and
    /// faults the circuit at its first update, which has no type to decode
    /// against (`clientmon.cpp:550`, `dataencode.cpp:703-705`); ending it
    /// here fails it alone.
    fn remote(&self, e: PvaError) -> MonitorEnd {
        self.release();
        MonitorEnd::Remote(e)
    }

    /// An undecodable or out-of-state MONITOR frame faults the circuit
    /// (`clientmon.cpp:601-605`), which this subscription then loses like
    /// every other on it.
    fn invalid(&self, e: PvaError) -> MonitorEnd {
        fault_circuit(&self.op.server, e);
        self.lost()
    }
}

/// What one update marked, resolved to paths only for a consumer that asks.
struct UpdateMarks<'a> {
    intro: &'a FieldDesc,
    changed: &'a BitSet,
}

impl UpdateMarks<'_> {
    fn paths(&self) -> std::collections::HashSet<String> {
        changed_bitset_to_marked_paths(self.intro, self.changed)
    }
}

/// Resolve a decoded monitor changed `BitSet` to the set of dotted paths it
/// marks — the shape `format::format_value`'s `marked` argument expects:
/// every leaf (`value` / `alarm.severity` / `timeStamp.userTag`), and each
/// structure whose own bit is set, the top as `""`.
///
/// `bit_offset` uses the same depth-first numbering as
/// `decode_pv_field_with_bitset` / `fill_unmarked_from_prior` (pvData spec
/// §5.4): a structure occupies its own bit and its children follow. A
/// structure whose own bit is set means the whole subtree was sent fresh
/// (pvData BitSet compression), so every descendant leaf is marked — the
/// same propagation `prune_to_marked` applies. A bit under a marked structure
/// says nothing more, and pvxs does not read it (dataencode.cpp:729-737).
fn changed_bitset_to_marked_paths(
    desc: &FieldDesc,
    bitset: &BitSet,
) -> std::collections::HashSet<String> {
    fn walk(
        desc: &FieldDesc,
        bit_offset: usize,
        path: &mut String,
        ancestor_marked: bool,
        bitset: &BitSet,
        out: &mut std::collections::HashSet<String>,
    ) {
        match desc {
            FieldDesc::Structure { fields, .. } => {
                let own = !ancestor_marked && bitset.get(bit_offset);
                if own {
                    out.insert(path.clone());
                }
                let here_marked = ancestor_marked || own;
                let mut child_bit = bit_offset + 1;
                for (name, child) in fields {
                    let span = child.total_bits();
                    // A subtree with no bit set and no marked ancestor
                    // marks nothing; skip it without building its paths.
                    if here_marked || bitset.any_in(child_bit..child_bit + span) {
                        let len = path.len();
                        if len != 0 {
                            path.push('.');
                        }
                        path.push_str(name);
                        walk(child, child_bit, path, here_marked, bitset, out);
                        path.truncate(len);
                    }
                    child_bit += span;
                }
            }
            // Leaf (scalar/array/union/any/struct-array): marked iff its own
            // bit or any enclosing structure bit is set.
            _ => {
                if ancestor_marked || bitset.get(bit_offset) {
                    out.insert(path.clone());
                }
            }
        }
    }
    let mut out = std::collections::HashSet::new();
    walk(desc, 0, &mut String::new(), false, bitset, &mut out);
    out
}

fn run_monitor_loop<F, I>(
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    fields: &[String],
    request: Option<&MonitorRequest>,
    flow: MonitorFlow,
    deliver: Deliver<'_, F, I>,
    state: Option<Arc<SubscriptionState>>,
) -> impl std::future::Future<Output = Result<Finish, MonitorEnd>>
where
    F: FnMut(&Arc<FieldDesc>, &PvField, UpdateMarks<'_>) + Send + 'static,
    I: FnOnce(Arc<FieldDesc>) + Send,
{
    let Deliver {
        callback,
        initialized,
        end,
        on,
    } = deliver;
    let order = server.byte_order();
    let big_endian = matches!(order, ByteOrder::Big);

    // A caller-supplied `request` is sent as given — `flow`
    // was derived from that same request's `record._options`, so the wire
    // pipeline/queueSize and the INIT `nack` trailer below share one
    // origin. The auto-built pvRequest (no caller request) injects the
    // pipeline options only when `flow.pipeline`, i.e. the client's
    // configured window is on.
    let pv_req: std::borrow::Cow<'_, [u8]> = match request {
        Some(req) => std::borrow::Cow::Borrowed(req.bytes(order)),
        None if flow.pipeline => {
            // Empty field list → empty `field {}` (= whole structure);
            // see `op_monitor_raw_frames`. Forcing `field(value)` broke
            // bare-scalar PVs with a server-side `EmptyMask` reject.
            let refs: Vec<&str> = fields.iter().map(|s| s.as_str()).collect();
            std::borrow::Cow::Owned(crate::pv_request::build_pv_request_pipeline(
                &refs,
                flow.queue_size,
                big_endian,
            ))
        }
        None if fields.is_empty() => std::borrow::Cow::Borrowed(sentinel_all_fields()),
        None => {
            let refs: Vec<&str> = fields.iter().map(|s| s.as_str()).collect();
            std::borrow::Cow::Owned(build_pv_request_fields(&refs, big_endian))
        }
    };
    let frames = TypedFrameSink {
        callback,
        value: None,
    };
    let sinks = MonitorSinks {
        frames,
        initialized,
        end,
    };
    run_monitor_engine(server, sid, pv_req, flow, on, state, sinks)
}

// ── RPC ────────────────────────────────────────────────────────────────

/// RPC DATA-phase argument.
///
/// pvxs distinguishes a *top-level null* argument
/// (`Context::rpc(name, Value())`) from a present value whose type is
/// `any`. The null argument serializes as the single `0xff` "null
/// type" descriptor tag with no value body
/// (`dataencode.cpp:30-35` + `clientget.cpp:307-311` — the value body
/// is written only when the arg is valid); a present argument
/// serializes as `type(arg) + full_value(arg)`. This is distinct from
/// `FieldDesc::Variant` plus an empty `PvField::Variant`, which is the
/// "present `any` whose selected value is null" shape.
#[derive(Clone, Copy)]
pub enum RpcArg<'a> {
    /// pvxs top-level null argument — the single `0xff` type tag, no
    /// value body.
    Null,
    /// A present argument carrying its own descriptor and value.
    Typed {
        desc: &'a FieldDesc,
        value: &'a PvField,
    },
}

/// Serialize the RPC DATA-phase argument — the single owner of the
/// RPC-argument wire shape, so the null/typed distinction lives in
/// exactly one place. pvxs `clientget.cpp:307-311`.
fn encode_rpc_exec_arg(arg: &RpcArg<'_>, order: ByteOrder) -> PvaResult<Vec<u8>> {
    match arg {
        // pvxs `dataencode.cpp:30-35` — a null `FieldDesc*` is the
        // single `0xff` byte; no value body follows.
        RpcArg::Null => Ok(vec![0xff]),
        RpcArg::Typed { desc, value } => encode_type_and_value(desc, value, order, "RPC argument"),
    }
}

/// What an RPC sends, encoded before its channel is asked for, so that a
/// value that cannot go out is refused before anything does.
struct RpcBody<F> {
    encode: F,
    little: Vec<u8>,
}

impl<F: Fn(ByteOrder) -> PvaResult<Vec<u8>>> RpcBody<F> {
    fn new(encode: F) -> PvaResult<Self> {
        let little = encode(ByteOrder::Little)?;
        Ok(Self { encode, little })
    }

    fn bytes(&self, order: ByteOrder) -> PvaResult<std::borrow::Cow<'_, [u8]>> {
        Ok(match order {
            ByteOrder::Little => (&self.little).into(),
            ByteOrder::Big => (self.encode)(order)?.into(),
        })
    }
}

/// One RPC frame of the op on `ioid`.
fn rpc_frame(sid: u32, ioid: u32, subcmd: u8, order: ByteOrder, body: &[u8]) -> Vec<u8> {
    let len = 4 + 4 + 1 + body.len();
    let mut frame = Vec::with_capacity(PvaHeader::SIZE + len);
    PvaHeader::application(false, order, Command::Rpc.code(), len as u32).write_into(&mut frame);
    frame.put_u32(sid, order);
    frame.put_u32(ioid, order);
    frame.put_u8(subcmd);
    frame.extend_from_slice(body);
    frame
}

pub async fn op_rpc(
    channel: &Arc<Channel>,
    request_desc: &FieldDesc,
    request_value: &PvField,
    arg: RpcArg<'_>,
    op_timeout: Duration,
) -> PvaResult<RpcReply> {
    run_rpc(channel, request_desc, request_value, arg, op_timeout).await
}

/// [`op_rpc`] with a pvRequest given without a type, sent under its own.
pub(crate) async fn op_rpc_with_request_value(
    channel: &Arc<Channel>,
    request: &PvField,
    arg: RpcArg<'_>,
    op_timeout: Duration,
) -> PvaResult<RpcReply> {
    let (desc, value) = typed_pv_request(request)?;
    run_rpc(channel, &desc, &value, arg, op_timeout).await
}

/// The one-call RPC: an [`RpcOp`] opened and executed, both again on a
/// channel lost before its argument went out.
async fn run_rpc(
    channel: &Arc<Channel>,
    request_desc: &FieldDesc,
    request_value: &PvField,
    arg: RpcArg<'_>,
    op_timeout: Duration,
) -> PvaResult<RpcReply> {
    let request = RpcBody::new(|order| {
        encode_type_and_value(request_desc, request_value, order, "pvRequest")
    })?;
    let arg = RpcBody::new(|order| encode_rpc_exec_arg(&arg, order))?;
    requeue_on_disconnect(channel, op_timeout, || async {
        let op = op_rpc_open_attempt(channel, &request).await;
        let op = op.map_err(CommandError::NotSent)?;
        let arg = arg.bytes(op.order).map_err(CommandError::NotSent)?;
        op.exec(&arg).await
    })
    .await
}

/// Open an RPC for [`RpcOp::execute`]: the channel and the INIT with
/// `request`, bounded by `op_timeout` and re-queued on a lost circuit, as
/// [`op_put_open`]'s are.
pub(crate) async fn op_rpc_open(
    channel: &Arc<Channel>,
    request: &PvField,
    op_timeout: Duration,
) -> PvaResult<RpcOp> {
    let request = RpcBody::new(|order| encode_pv_request_value(request, order))?;
    requeue_on_disconnect(channel, op_timeout, || {
        op_rpc_open_attempt(channel, &request)
    })
    .await
}

/// One attempt of [`op_rpc_open`].
async fn op_rpc_open_attempt(
    channel: &Arc<Channel>,
    request: &RpcBody<impl Fn(ByteOrder) -> PvaResult<Vec<u8>>>,
) -> PvaResult<RpcOp> {
    let (server, sid) = channel.ensure_active().await?;
    let order = server.byte_order();
    let request = request.bytes(order)?;
    let (ioid, init_rx, reply_rx) = server.register_ioid_twoshot(sid, Command::Rpc.code());
    let mut guard = IoidGuard::new(server.clone(), ioid);

    // pvxs serverget.cpp:369 calls from_wire_type_value (type+value);
    // type-only fails.
    let init = rpc_frame(sid, ioid, QosFlags::INIT, order, &request);
    server.send_for_channel_sync(sid, init)?;
    guard.sent();
    let init_frame = await_oneshot_frame(init_rx).await?;
    // An RPC INIT reply carries no prototype: the data reply brings its own
    // type.
    guard.done_on_err(op_init_reply(&server, sid, &init_frame, "RPC")?)?;
    Ok(RpcOp {
        server,
        sid,
        ioid,
        order,
        reply_rx,
        guard,
        _channel: channel.clone(),
    })
}

/// An RPC held open between its INIT and its argument
/// ([`PvaClient::pvrpc_open`]). Dropping it sends DESTROY_REQUEST and
/// releases the ioid.
///
/// [`PvaClient::pvrpc_open`]: super::context::PvaClient::pvrpc_open
pub struct RpcOp {
    server: Arc<super::server_conn::ServerConn>,
    sid: u32,
    ioid: u32,
    order: ByteOrder,
    reply_rx: tokio::sync::oneshot::Receiver<Reply>,
    guard: IoidGuard,
    /// See [`PutOp`]'s.
    _channel: Arc<Channel>,
}

impl std::fmt::Debug for RpcOp {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RpcOp")
            .field("sid", &self.sid)
            .field("ioid", &self.ioid)
            .finish()
    }
}

impl RpcOp {
    /// Send `arg` and await the answer, with no deadline. The first poll
    /// queues the frame or, once the channel is lost, answers
    /// [`CommandError::NotSent`]: it never waits for a reconnect.
    pub async fn execute(self, arg: RpcArg<'_>) -> Result<RpcReply, CommandError> {
        let arg = encode_rpc_exec_arg(&arg, self.order).map_err(CommandError::NotSent)?;
        self.exec(&arg).await
    }

    /// [`Self::execute`] of an argument encoded in the circuit's order.
    async fn exec(self, arg: &[u8]) -> Result<RpcReply, CommandError> {
        let Self {
            server,
            sid,
            ioid,
            order,
            reply_rx,
            mut guard,
            _channel,
        } = self;
        let frame = rpc_frame(sid, ioid, 0x00, order, arg);
        if !server.send_for_op(ioid, frame) {
            return Err(CommandError::NotSent(PvaError::Disconnected));
        }
        let reply = await_oneshot_frame(reply_rx)
            .await
            .map_err(CommandError::Sent)?;
        let result = rpc_reply(&server, sid, &reply).map_err(|f| CommandError::Sent(f.into()))?;
        guard.done();
        result.map_err(CommandError::Sent)
    }
}

/// The exec reply. The outer error is a reply that faulted the circuit
/// ([`fault_circuit`]); the inner result is the call's own outcome.
fn rpc_reply(
    server: &ServerConn,
    sid: u32,
    frame: &Frame,
) -> Result<PvaResult<RpcReply>, CircuitFault> {
    accept_op_reply(server, sid, frame, None, "RPC data", |r| match r {
        // An RPC DATA response carries its own type descriptor, so
        // `response_desc == None` here means the server sent the NULL
        // (`0xFF`) type code — pvxs's no-argument `ExecOp::reply()`,
        // which its client decodes to an empty `Value`
        // (`clientget.cpp:415-421`).
        OpResponse::Data(d) if d.status.is_success() => Ok(Ok(match d.response_desc {
            Some(desc) => RpcReply::Value(desc, d.value),
            None => RpcReply::Empty,
        })),
        OpResponse::Data(d) => Ok(Err(PvaError::RemoteError(d.status))),
        OpResponse::Status(s) => Ok(Err(PvaError::RemoteError(s.status))),
        other => Err(Box::new(other)),
    })
}

// ── Helpers ────────────────────────────────────────────────────────────

/// [`await_reply`], failing at `op_timeout` when it is `Some`.
async fn await_frame_within(
    stream: &mut mpsc::UnboundedReceiver<Reply>,
    op_timeout: Option<Duration>,
) -> PvaResult<super::decode::Frame> {
    match op_timeout {
        Some(op_timeout) => timeout(op_timeout, await_reply(stream))
            .await
            .map_err(|_| PvaError::Timeout)?,
        None => await_reply(stream).await,
    }
}

/// [`await_frame_within`] for a PUT, whose reply counts as its answer when
/// the circuit's reader could not read it. `waits` is when `op` is
/// [`IoidGuard::overdue`].
async fn await_put_reply(
    op: &mut IoidGuard,
    stream: &mut mpsc::UnboundedReceiver<Reply>,
    op_timeout: Option<Duration>,
    waits: Option<Instant>,
) -> Result<super::decode::Frame, PutEnd> {
    let mut reply = std::pin::pin!(await_frame_within(stream, op_timeout));
    let reply = match waits {
        None => reply.await,
        Some(due) => match timeout_at(due, reply.as_mut()).await {
            Ok(reply) => reply,
            Err(_) => {
                op.overdue();
                reply.await
            }
        },
    };
    reply.map_err(|e| match op.server.circuit().unreadable_reply(op.ioid) {
        Some(fault) => PutAnswer::Unreadable(fault).into(),
        None => e.into(),
    })
}

/// The next reply, settled behind the monitor frames read before it. The
/// op's deadline covers the settle: pvxs runs the result callback on the
/// same loop as the monitor callbacks, so a waiter times out the same way.
///
/// A closed router slot means this op lost its transport, and that is
/// [`PvaError::Disconnected`] — pvxs's `Disconnect` exception — not a
/// protocol error. The two producers are `Channel::disconnect`
/// (`src/client.cpp:198-204`), which drops the IOID maps on a server-initiated
/// `CMD_DESTROY_CHANNEL`, and the reader task's exit. The DESTROY case
/// leaves the TCP circuit up and still serving this connection's other
/// channels. [`requeue_on_disconnect`] is what acts on this variant.
async fn await_reply(
    stream: &mut mpsc::UnboundedReceiver<Reply>,
) -> PvaResult<super::decode::Frame> {
    let reply = stream.recv().await.ok_or(PvaError::Disconnected)?;
    Ok(reply.settle().await)
}

/// Outcome of [`recv_monitor_init`].
enum MonitorInit {
    /// The server's MONITOR INIT reply arrived.
    Reply(super::decode::Frame),
    /// A stop()/teardown fired (or `stop` was already set) before the
    /// reply: the caller must cancel the op and end ChannelClosed.
    Cancelled,
    /// The frame stream closed before any reply: connection lost.
    Lost,
}

/// Race a monitor's INIT reply against the subscription's cancel signal.
///
/// This is the await that sits after `register_ioid_monitor` but before
/// the op is published. A stop()/teardown issued in that window must
/// complete the caller's cancel promptly instead of parking forever on a
/// silent or withholding server — the same hazard the data loops guard.
/// With no handle (`state` is `None`) the op cannot be cancelled, so it
/// simply awaits the reply. Shared by `run_monitor_loop`
/// and `run_raw_monitor_loop` so both honour the same rule.
async fn recv_monitor_init(
    state: &Option<Arc<SubscriptionState>>,
    stream: &super::monitor_queue::MonitorBacklog,
) -> MonitorInit {
    match state {
        Some(s) => {
            // A teardown that raced just ahead of this await already set
            // `stop`; honour it before parking on the stream.
            if s.stop.load(Ordering::Relaxed) {
                return MonitorInit::Cancelled;
            }
            tokio::select! {
                biased;
                _ = s.cancel.notified() => MonitorInit::Cancelled,
                f = stream.recv() => match f {
                    Some(f) => MonitorInit::Reply(f),
                    None => MonitorInit::Lost,
                },
            }
        }
        None => match stream.recv().await {
            Some(f) => MonitorInit::Reply(f),
            None => MonitorInit::Lost,
        },
    }
}

/// Single-shot variant of [`await_reply`]. Avoids the per-op
/// `unbounded_channel` allocation — the reader task pops oneshots FIFO
/// from the op's `ReplyTo::Each` VecDeque, so each GET / PUT response
/// lands directly on a stack-allocated oneshot future.
async fn await_oneshot_frame(
    rx: tokio::sync::oneshot::Receiver<Reply>,
) -> PvaResult<super::decode::Frame> {
    let reply = rx.await.map_err(|_| PvaError::Disconnected)?;
    Ok(reply.settle().await)
}

pub(super) fn sentinel_all_fields() -> &'static [u8] {
    &[0xFD, 0x02, 0x00, 0x80, 0x00, 0x00]
}

/// The descriptor a bare `.value` write targets: the `value` member of
/// a structure prototype, or the prototype itself when it is already a
/// bare leaf. Used to classify legacy positional PUT tokens against the
/// shape the server actually exposes.
fn value_target_desc(intro: &FieldDesc) -> &FieldDesc {
    if let FieldDesc::Structure { fields, .. } = intro {
        if let Some((_, child)) = fields.iter().find(|(n, _)| n == "value") {
            return child;
        }
    }
    intro
}

/// Classify the legacy pvAccessCPP positional bare-token PUT form
/// against the prototype and lower it to a full [`PvField`]. pvAccessCPP
/// `pvtoolsSrc/pvput.cpp:144-178`:
///
/// - a lone `[...]` token is `value=[...]` whatever `.value` is: the
///   elements of a number or bool array are texts ([`bracketed_numbers`]),
///   any other is parsed as JSON as pvxs `put.cpp:132-133` does, so `"a,b"`
///   is one element and a union takes its member as `json.cpp:362-399`
///   assigns one.
/// - scalar-array `.value`: the first token is the compatibility length
///   and is dropped (`bare.slice(1)`), the rest are the elements.
/// - scalar `.value`: exactly one token (more than one is rejected,
///   matching upstream's "Can't assign multiple values to scalar").
/// - any other shape: tokens are space-joined and lowered as the JSON they
///   stand for ([`text_as_json`]); a structure refuses them
///   (pvput.cpp:205-206).
///
/// The decision needs the prototype, so this runs from inside the PUT
/// op after INIT (see [`built_put`]).
fn build_put_value_from_tokens<T: AsRef<[u8]>>(
    intro: &FieldDesc,
    tokens: &[T],
) -> PvaResult<PvField> {
    // The first character, untrimmed, as pvput.cpp:144 tests it.
    if let [token] = tokens
        && token.as_ref().starts_with(b"[")
    {
        return with_value(intro, |desc| {
            if let Some(numbers) = bracketed_numbers(desc, token.as_ref()) {
                return numbers;
            }
            let json = parse_pvput_json(token.as_ref()).map_err(PvaError::InvalidValue)?;
            parse_json_into_field(desc, &json, 0, &mut BitSet::new())
        });
    }
    match value_target_desc(intro) {
        FieldDesc::ScalarArray(st) => {
            // Legacy positional: the first token is the length, ignored, and
            // each one after it is an element, whole, as pvput.cpp:172-176
            // hands `bare` to putFrom: `a,b` is one string and ` a` keeps
            // its space.
            let items = parse_elements(*st, tokens.iter().skip(1))?;
            with_value(intro, |_| Ok(items))
        }
        FieldDesc::Scalar(st) => {
            let [token] = tokens else {
                return Err(PvaError::InvalidValue(
                    "Can't assign multiple values to scalar".to_string(),
                ));
            };
            let v = parse_to_pod(*st, token)?;
            with_value(intro, |_| Ok(PvField::Scalar(v)))
        }
        _ => {
            let tokens: Vec<&[u8]> = tokens.iter().map(AsRef::as_ref).collect();
            let text = tokens.join(&b' ');
            with_value(intro, |desc| match desc {
                // Bytes that are no text are no number: only a string holds them.
                FieldDesc::Variant | FieldDesc::Union { .. } if utf8(&text).is_err() => {
                    build_put_bytes(desc, &text)
                }
                _ => {
                    let json = text_as_json(desc, utf8(&text)?)?;
                    parse_json_into_field(desc, &json, 0, &mut BitSet::new())
                }
            })
        }
    }
}

/// A `[…]` into an array of numbers or bools, whose elements pvput reads as
/// text (`pvput.cpp:222-231`); `None` for any other field or spelling, which
/// takes JSON.
fn bracketed_numbers(desc: &FieldDesc, text: &[u8]) -> Option<PvaResult<PvField>> {
    match desc {
        FieldDesc::ScalarArray(st) if *st != ScalarType::String => {
            let elements = bracket_elements(std::str::from_utf8(text).ok()?)?;
            Some(parse_elements(*st, elements.into_iter()))
        }
        _ => None,
    }
}

/// The JSON a bare text stands for in a field of type `desc`, split as
/// [`build_put_value`] splits it; a structure takes none.
fn text_as_json(desc: &FieldDesc, text: &str) -> PvaResult<PutJson> {
    let string = |text: &str| Ok(PutJson::String(text.into()));
    let items = |sep, item: &dyn Fn(&str) -> PvaResult<PutJson>| {
        let items: PvaResult<_> = list_items(text, sep).map(item).collect();
        Ok(PutJson::Array(items?))
    };
    match desc {
        FieldDesc::Scalar(_) | FieldDesc::Variant | FieldDesc::Union { .. } => string(text),
        FieldDesc::ScalarArray(_) | FieldDesc::VariantArray => items(',', &string),
        FieldDesc::UnionArray { .. } => items(';', &string),
        FieldDesc::StructureArray { fields, .. } => items(';', &|text| {
            let mut pairs = Vec::new();
            if let Some(i) = struct_element_target(fields)? {
                let (name, member) = &fields[i];
                pairs.push((name.clone(), text_as_json(member, text)?));
            }
            Ok(PutJson::Object(pairs))
        }),
        FieldDesc::Structure { .. } => Err(struct_refuses(&FieldDesc::Scalar(ScalarType::String))),
    }
}

/// `text` parsed into the prototype's `.value`, which is the only member a
/// plain value marks ([`value_only_bit_set`]): pvxs `lookup("value").from()`
/// (`put.cpp:128-135`). A structured `.value`, or a structure without one,
/// refuses it in [`build_put_value`].
fn plain_value(intro: &FieldDesc, text: &[u8]) -> PvaResult<PvField> {
    with_value(intro, |desc| build_put_bytes(desc, text))
}

/// `value` built for the prototype's `.value`, every other member at its
/// default; a bare leaf, or a structure without `value`, is built whole.
fn with_value(
    intro: &FieldDesc,
    value: impl FnOnce(&FieldDesc) -> PvaResult<PvField>,
) -> PvaResult<PvField> {
    let FieldDesc::Structure { fields, struct_id } = intro else {
        return value(intro);
    };
    let Some(at) = member_named(fields, "value")? else {
        return value(intro);
    };
    let mut s = PvStructure::new(struct_id);
    for (name, child) in &fields[..at] {
        s.fields.push((name.clone(), default_value_for(child)));
    }
    s.fields.push((fields[at].0.clone(), value(&fields[at].1)?));
    for (name, child) in &fields[at + 1..] {
        s.fields.push((name.clone(), default_value_for(child)));
    }
    Ok(PvField::Structure(s))
}

/// The changed-bitset for a bare `.value` write: the `value` field's
/// bit, or the root bit (0) when the prototype is itself a bare leaf
/// with no `value` member.
fn value_only_bit_set(intro: &FieldDesc) -> BitSet {
    let mut changed = BitSet::new();
    if let Some(bit) = intro.bit_for_path("value") {
        changed.set(bit);
    } else {
        changed.set(0);
    }
    changed
}

/// True when the prototype's writable `.value` is an `enum_t` structure
/// (NTEnum) — the case pvput handles by writing `value.index` rather than
/// the whole `.value` (pvput.cpp:180). The `index` member is required so a
/// degenerate `enum_t`-named structure without it is not mistaken for one.
fn value_target_is_enum(intro: &FieldDesc) -> bool {
    matches!(
        value_target_desc(intro),
        FieldDesc::Structure { struct_id, fields }
            if struct_id == "enum_t" && fields.iter().any(|(n, _)| n == "index")
    )
}

/// The `value.choices` labels from a previously-fetched value snapshot, used
/// to resolve an enum write by label. `None` when the snapshot is absent or
/// does not carry a `value.choices` string array.
///
/// A decoded wire value carries a string array as the canonical typed form
/// [`PvField::ScalarArrayTyped`] — both the GET snapshot path and the in-PUT
/// `GetOPut` path go through `decode_pv_field_with_bitset_cached`, which
/// emits `ScalarArrayTyped` for `string[]`. Locally-built values may instead
/// use the untyped [`PvField::ScalarArray`]. Resolving the label must accept
/// either, else an enum-by-label put silently falls through to the integer
/// fallback and rejects every real label.
fn enum_choices_from_previous(previous: &PvField) -> Option<Vec<PvString>> {
    let labels = |items: &[ScalarValue]| {
        items
            .iter()
            .map(|sv| match sv {
                ScalarValue::String(label) => label.clone(),
                other => other.to_string().into(),
            })
            .collect::<Vec<_>>()
    };
    match value_at_path(previous, &["value", "choices"])? {
        PvField::ScalarArray(items) => Some(labels(&items)),
        PvField::ScalarArrayTyped(a) => Some(labels(&a.to_scalar_values())),
        _ => None,
    }
}

/// Resolve a bare enum token to its `index`, matching the current choice
/// labels first and falling back to an integer index — pvput.cpp:190-202:
/// a token equal to a choice writes that choice's position, otherwise it is
/// parsed as the integer index directly. `choices` is `None` when no
/// get-first snapshot is available (the integer fallback still applies).
fn resolve_enum_index(token: &[u8], choices: Option<&[PvString]>) -> PvaResult<i32> {
    if let Some(choices) = choices {
        if let Some(i) = choices.iter().position(|c| c == token) {
            return Ok(i as i32);
        }
    }
    // `idxfld->putFrom(bare[0])`.
    let token = String::from_utf8_lossy(token);
    parse_index(&token).ok_or_else(|| {
        PvaError::InvalidValue(format!(
            "enum value '{token}' is neither a choice label nor an integer index"
        ))
    })
}

/// Build the `(value, changed-bits)` delta for a bare write to an `enum_t`
/// `.value`: set `value.index` to the resolved index and mark ONLY that bit
/// (pvput.cpp:180-204, `args.tosend.set(idxfld->getFieldOffset())`). Leaving
/// `value.choices` unmarked means the server keeps the menu it already
/// holds — marking the whole `.value` would clobber `choices` with an empty
/// array.
fn build_enum_value_delta(intro: &FieldDesc, index: i32) -> PvaResult<(PvField, BitSet)> {
    let mut value = delta_root(intro);
    let (bit, _) = put_target(intro, &["value", "index"])?;
    let index = PvField::Scalar(ScalarValue::Int(index));
    assign_at_bit(&mut value, intro, bit, |_| Ok(Some(index)))?;
    let mut changed = BitSet::new();
    changed.set(bit);
    Ok((value, changed))
}

/// Plain-value (bare token) PUT mode against the `.value` member, the single
/// owner of pvput.cpp:155-207. An `enum_t` `.value` resolves the lone token
/// to `value.index` (by choice label, then integer) using the optional
/// get-first snapshot `previous`, marking only `value.index`; every other
/// shape lowers through [`build_put_value_from_tokens`] or [`plain_value`]
/// and marks the `.value` bit. Shared by the deferred CLI classifier
/// ([`build_put_from_args`]), the legacy positional token form
/// ([`op_put_tokens`]) and the programmatic text put ([`op_put`]).
fn build_put_value_mode(
    intro: &FieldDesc,
    value: PlainValue<'_>,
    previous: Option<&PvField>,
) -> PvaResult<(PvField, BitSet)> {
    if value_target_is_enum(intro) {
        let token = match value {
            PlainValue::Tokens([token]) => token,
            PlainValue::Text(text) => text.as_bytes(),
            PlainValue::Tokens(_) => {
                return Err(PvaError::InvalidValue(
                    "Can't assign multiple values to enum".to_string(),
                ));
            }
        };
        let choices = previous.and_then(enum_choices_from_previous);
        let index = resolve_enum_index(token, choices.as_deref())?;
        return build_enum_value_delta(intro, index);
    }
    let value = match value {
        PlainValue::Tokens(tokens) => build_put_value_from_tokens(intro, tokens)?,
        PlainValue::Text(text) => plain_value(intro, text.as_bytes())?,
    };
    Ok((value, value_only_bit_set(intro)))
}

/// A plain value for [`build_put_value_mode`]: CLI tokens, classified
/// against the prototype as pvput does, or one programmatic string, parsed
/// whole.
#[derive(Clone, Copy)]
enum PlainValue<'a> {
    Tokens(&'a [&'a [u8]]),
    Text(&'a str),
}

/// One leaf of a multi-field PUT assignment. The leaf kind is explicit
/// so the single delta owner (`build_field_delta`) places each value
/// the right way: a [`PutLeaf::Str`] is parsed against the target
/// descriptor by the CLI parser, while a [`PutLeaf::Typed`] is assigned
/// as pvData with no `Display`/parse round trip — so a typed scalar
/// array travels as its original payload instead of a bracketed string.
///
/// pvxs `linkBuildPut` stages each OUT link's DBR payload typed and
/// moves it into the selected field directly (`pvxs/ioc/pvalink_channel.cpp:127`);
/// [`PutLeaf::Typed`] is the client-side primitive for that combined
/// sibling-field PUT path.
pub enum PutLeaf {
    /// CLI/text leaf, parsed against the target descriptor by
    /// `leaf_into_field`.
    Str(String),
    /// Already-typed pvData leaf, assigned directly into the selected
    /// descriptor leaf.
    Typed(PvField),
    /// A [`PutLeaf::Typed`] leaf of declared type, as a pvxs `Value`
    /// carries its type: a union member or compound-array element is
    /// copied as that type, which its value alone may not name.
    Declared(FieldDesc, PvField),
}

/// Build a `(value, changed-bits)` delta from explicit dotted-path
/// assignments against the prototype: build each assigned leaf and the
/// structures above it, and mark the bit of each leaf written.
/// Single owner of "assignments → wire delta", shared by the text
/// multi-field PUT ([`op_put_fields`]), the typed multi-field PUT
/// ([`op_put_fields_typed`]), and the deferred CLI token classifier
/// ([`build_put_from_args`]). The [`PutLeaf`] kind decides whether a leaf
/// is parsed from text or assigned as already-typed pvData.
fn build_field_delta(
    intro: &FieldDesc,
    assignments: &[(String, PutLeaf)],
) -> PvaResult<(PvField, BitSet)> {
    assign_fields(intro, delta_root(intro), BitSet::new(), assignments)
}

/// Apply `assignments` onto `value`, adding to `changed` the bit of each
/// leaf they write. They go in key order whatever their call order, so a
/// structure lands before its members, as pvxs walks its put's `std::map`
/// (`clientget.cpp:22`, `:30-42`); a path given twice keeps call order.
fn assign_fields(
    intro: &FieldDesc,
    mut value: PvField,
    mut changed: BitSet,
    assignments: &[(String, PutLeaf)],
) -> PvaResult<(PvField, BitSet)> {
    // (bit, call index): a field's bit precedes its members', the one
    // order key order decides, and the index keeps call order within a bit.
    let mut stack = [(0, 0, intro); 4];
    let mut heap;
    let order: &mut [(usize, usize, &FieldDesc)] = match stack.get_mut(..assignments.len()) {
        Some(order) => order,
        None => {
            heap = vec![(0, 0, intro); assignments.len()];
            &mut heap
        }
    };
    for (slot, (i, (path, _))) in order.iter_mut().zip(assignments.iter().enumerate()) {
        let (bit, desc) = put_target(intro, &[path])?;
        *slot = (bit, i, desc);
    }
    if order.len() > 1 {
        order.sort_unstable_by_key(|&(bit, i, _)| (bit, i));
    }
    for &(bit, i, desc) in &*order {
        let (_, leaf) = &assignments[i];
        assign_field(intro, &mut value, &mut changed, (bit, desc), leaf)?;
    }
    Ok((value, changed))
}

/// Assign `leaf` to the field at `bit`, of shape `desc`, marking in `changed`
/// each leaf it writes: whether it wrote any. An `Err` leaves `value` as it
/// was.
fn assign_field(
    intro: &FieldDesc,
    value: &mut PvField,
    changed: &mut BitSet,
    (bit, desc): (usize, &FieldDesc),
    leaf: &PutLeaf,
) -> PvaResult<bool> {
    assign_at_bit(value, intro, bit, |cur| {
        leaf_into_field(desc, cur, leaf, bit, changed)
    })
}

/// What `leaf` assigns into a field of shape `desc` at `bit`, holding
/// `cur`, marking in `changed` each leaf it writes: pvxs `Value::copyIn` on
/// the field a PUT addresses, which the put builder rethrows for a named
/// field (`clientget.cpp:31-38`). A structure takes no scalar, array or
/// text (`data.cpp:765`), so naming one is an error, never its defaults.
/// Text parses as the CLI does, into a union as [`build_put_union`] puts
/// it; typed pvData as [`typed_into_field`].
fn leaf_into_field(
    desc: &FieldDesc,
    cur: Option<&PvField>,
    leaf: &PutLeaf,
    bit: usize,
    changed: &mut BitSet,
) -> PvaResult<Option<PvField>> {
    match leaf {
        PutLeaf::Str(text) => {
            let pv = match desc {
                FieldDesc::Union { .. } => build_put_union(desc, cur, text)?,
                _ => build_put_value(desc, text)?,
            };
            changed.set(bit);
            Ok(Some(pv))
        }
        PutLeaf::Typed(pv) => typed_into_field(desc, cur, pv, None, bit, changed),
        PutLeaf::Declared(ty, pv) => typed_into_field(desc, cur, pv, Some(ty), bit, changed),
    }
}

fn struct_refuses(source: &FieldDesc) -> PvaError {
    PvaError::InvalidValue(format!("Unable to assign struct with {source}"))
}

/// Typed structure `src` copied into a structure of `fields` at `bit`,
/// leaf by leaf: pvxs's struct-to-struct `copyIn` copies each marked
/// source leaf into the target member of its name, which marks it, so
/// each goes through [`typed_into_field`] at its own bit, and throws
/// `NoField` for one the target lacks (`data.cpp:746-756`). A structure
/// it only marks, when the source's is marked (`:739-744`, `:759-760`),
/// and no typed structure is, so none is marked and one holding no leaf
/// may be absent or sit over a leaf. The members of a name the types repeat
/// go in order, the nth into the nth.
fn members_into(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    cur: Option<&PvField>,
    src: &PvStructure,
    src_ty: Option<&FieldDesc>,
    bit: usize,
    changed: &mut BitSet,
) -> PvaResult<PvStructure> {
    let absent = |name: &str| {
        PvaError::InvalidValue(format!("field '{name}' not present in target structure"))
    };
    let mut out = PvStructure::new(struct_id);
    let (mut typed, mut target, mut held) =
        (Pairing::default(), Pairing::default(), Pairing::default());
    for (i, (name, member)) in src.fields.iter().enumerate() {
        let member_ty = match src_ty {
            Some(FieldDesc::Structure { fields, .. }) => {
                typed.find(&src.fields, i, fields).map(|at| &fields[at].1)
            }
            _ => None,
        };
        let at = target.find(&src.fields, i, fields);
        let child_cur = match (at, cur) {
            (Some(at), Some(PvField::Structure(c))) => {
                held.find(fields, at, &c.fields).map(|k| &c.fields[k].1)
            }
            _ => None,
        };
        let value = match (at, member) {
            (Some(at), _)
                if matches!(fields[at].1, FieldDesc::Structure { .. })
                    || !matches!(member, PvField::Structure(_)) =>
            {
                let before: usize = fields[..at].iter().map(|(_, d)| d.total_bits()).sum();
                let child_bit = bit + 1 + before;
                let child = &fields[at].1;
                typed_into_field(child, child_cur, member, member_ty, child_bit, changed)?
            }
            (_, PvField::Structure(s)) => match first_leaf(s) {
                Some(leaf) => return Err(absent(leaf)),
                None => None,
            },
            _ => return Err(absent(name)),
        };
        let value = match (value, at) {
            (Some(value), _) => value,
            // Its place is kept, unmarked, for a later member of its name.
            (None, Some(at)) if fields[at + 1..].iter().any(|(n, _)| n == name) => child_cur
                .cloned()
                .unwrap_or_else(|| default_value_for(&fields[at].1)),
            (None, _) => continue,
        };
        out.fields.push((name.clone(), value));
    }
    Ok(out)
}

/// The name of the first leaf `s` holds at any depth.
pub(crate) fn first_leaf(s: &PvStructure) -> Option<&str> {
    s.fields.iter().find_map(|(name, member)| match member {
        PvField::Structure(inner) => first_leaf(inner),
        _ => Some(name.as_str()),
    })
}

/// What typed `pv` assigns into a field of shape `desc` at `bit`, marking
/// in `changed` each leaf it writes: a structure leaf by leaf
/// ([`members_into`]), a leaf as [`typed_leaf_into_field`] converts it.
fn typed_into_field(
    desc: &FieldDesc,
    cur: Option<&PvField>,
    pv: &PvField,
    src_ty: Option<&FieldDesc>,
    bit: usize,
    changed: &mut BitSet,
) -> PvaResult<Option<PvField>> {
    match (desc, pv) {
        (FieldDesc::Structure { struct_id, fields }, PvField::Structure(src)) => {
            members_into(struct_id, fields, cur, src, src_ty, bit, changed)
                .map(|s| Some(PvField::Structure(s)))
        }
        (FieldDesc::Structure { .. }, _) => Err(struct_refuses(&pv.descriptor())),
        _ => {
            let out = typed_leaf_into_field(desc, cur, pv, src_ty)?;
            if out.is_some() {
                changed.set(bit);
            }
            Ok(out)
        }
    }
}

/// What typed leaf `pv` of type `src_ty` assigns into a field of shape
/// `desc`, not a structure, as `linkBuildPut` does
/// (`pvalink_channel.cpp:147-178`): an array field takes the array, a
/// scalar field the first element converted (`data.cpp:535-593`), and
/// `None` for an empty array, which pvxs skips. A scalar field takes no
/// compound (`data.cpp:518-532`); any other field, holding `cur`, takes
/// `pv` as pvxs `copyIn` copies it
/// ([`copy_in_field`](crate::pvdata::copy_in_field)), a scalar into an
/// array field as the one-element array a pvalink's put queue holds
/// (`pvalink_channel.cpp:149`).
fn typed_leaf_into_field(
    desc: &FieldDesc,
    cur: Option<&PvField>,
    pv: &PvField,
    src_ty: Option<&FieldDesc>,
) -> PvaResult<Option<PvField>> {
    let FieldDesc::Scalar(t) = desc else {
        if let (FieldDesc::ScalarArray(_), PvField::Scalar(sv)) = (desc, pv) {
            let one = PvField::ScalarArray(vec![sv.clone()]);
            return crate::pvdata::copy_in_field(desc, cur, None, &one)
                .map(Some)
                .ok_or_else(|| refused(desc, &one));
        }
        return crate::pvdata::copy_in_field(desc, cur, src_ty, pv)
            .map(Some)
            .ok_or_else(|| refused(desc, pv));
    };
    let sv = match pv {
        PvField::Scalar(sv) => sv.clone(),
        PvField::ScalarArray(items) => match items.first() {
            Some(sv) => sv.clone(),
            None => return Ok(None),
        },
        PvField::ScalarArrayTyped(arr) => match arr.get(0) {
            Some(sv) => sv,
            None => return Ok(None),
        },
        PvField::Structure(_)
        | PvField::StructureArray(_)
        | PvField::Union { .. }
        | PvField::UnionArray(_)
        | PvField::Variant(_)
        | PvField::VariantArray(_)
        | PvField::Null => return Err(refused(desc, pv)),
    };
    crate::pvdata::coerce_scalar(&sv, *t, crate::pvdata::ScalarCopy::In)
        .map(|v| Some(PvField::Scalar(v)))
        .ok_or_else(|| {
            PvaError::InvalidValue(format!(
                "Unable to assign {t:?} with {:?}",
                sv.scalar_type()
            ))
        })
}

/// pvxs `NoConvert` for `pv` into field `desc`, worded as `copyIn`
/// words it (`data.cpp:659`, `:702`, `:721`).
#[cold]
fn refused(desc: &FieldDesc, pv: &PvField) -> PvaError {
    PvaError::InvalidValue(match desc {
        FieldDesc::Union { .. } => "Unsupported assignment to unselected union".into(),
        _ => format!("Unable to assign {desc} with {}", pv.descriptor()),
    })
}

/// The position of the member called `name`. A type may repeat a name, and
/// the name alone then does not say which member is meant: an error.
fn member_named<T>(fields: &[(String, T)], name: &str) -> PvaResult<Option<usize>> {
    let at = fields.iter().position(|(n, _)| n == name);
    at.map(|at| one_of_its_name(fields, at)).transpose()
}

/// `at`, unless a later member has the same name.
fn one_of_its_name<T>(fields: &[(String, T)], at: usize) -> PvaResult<usize> {
    let name = &fields[at].0;
    if fields[at + 1..].iter().any(|(n, _)| n == name) {
        return Err(PvaError::InvalidValue(format!(
            "field name '{name}' is ambiguous: the type has more than one of that name"
        )));
    }
    Ok(at)
}

/// The bit and shape of the field a PUT names by dotted `path`, in one piece
/// or more.
pub(crate) fn put_target<'a>(
    intro: &'a FieldDesc,
    path: &[&str],
) -> PvaResult<(usize, &'a FieldDesc)> {
    let mut one = Ok(0);
    let target = intro.member_of_text(path, |fields, at| {
        if let Err(e) = one_of_its_name(fields, at) {
            one = Err(e);
        }
    });
    let target = target.ok_or_else(|| {
        let path = path.join(".");
        PvaError::InvalidValue(format!("field path '{path}' not present in introspection"))
    })?;
    one.map(|_| target)
}

/// One JSON scalar into a field of type `st`: its text, as [`parse_to_pod`]
/// reads any.
fn json_scalar_to_value(st: ScalarType, j: &PutJson) -> PvaResult<ScalarValue> {
    match j {
        PutJson::Number(n) if st == ScalarType::String => {
            Ok(ScalarValue::String(number_as_text(n).into()))
        }
        PutJson::Number(text) => parse_to_pod(st, text),
        PutJson::String(text) => parse_to_pod(st, text),
        PutJson::Bool(b) => parse_to_pod(st, b.to_string()),
        _ => Err(PvaError::InvalidValue(format!(
            "cannot assign JSON {j} to a {st:?} field"
        ))),
    }
}

/// What a string field takes for a JSON number: pvxs's print of it
/// (`data.cpp:602`), or as written when that, of six digits, is another
/// number.
fn number_as_text(written: &str) -> String {
    use crate::pvdata::{ScalarCopy, coerce_scalar};
    let double = |text: &str| parse_to_pod(ScalarType::Double, text).ok();
    let st = json_number_type(written);
    parse_to_pod(st, written)
        .ok()
        .and_then(|v| coerce_scalar(&v, ScalarType::String, ScalarCopy::In))
        .map(|v| v.to_string())
        .filter(|printed| printed == "nan" || double(printed) == double(written))
        .unwrap_or_else(|| written.to_string())
}

/// The type yajl gives a JSON number by its spelling (`yajl_lex.c:497-523`).
fn json_number_type(written: &str) -> ScalarType {
    let digits = written.strip_prefix('-').unwrap_or(written);
    if digits.bytes().all(|b| b.is_ascii_digit()) {
        ScalarType::Long
    } else {
        ScalarType::Double
    }
}

/// The type of a JSON scalar on its own.
fn json_scalar_type(j: &PutJson) -> Option<ScalarType> {
    match j {
        PutJson::Bool(_) => Some(ScalarType::Boolean),
        PutJson::Number(n) => Some(json_number_type(n)),
        PutJson::String(_) => Some(ScalarType::String),
        _ => None,
    }
}

/// Infer an `any` (variant) value from a JSON scalar — narrowest type that
/// holds it, mirroring pvData's variant-union assignment which wraps the
/// JSON token's native scalar type (parseinto.cpp:99-104).
fn json_to_variant(j: &PutJson) -> PvaResult<(FieldDesc, PvField)> {
    let st = json_scalar_type(j).ok_or_else(|| {
        PvaError::InvalidValue(
            "cannot infer an 'any' value from a JSON array, object, or null".to_string(),
        )
    })?;
    let v = json_scalar_to_value(st, j)?;
    Ok((FieldDesc::Scalar(st), PvField::Scalar(v)))
}

/// pvxs `type_from_ast` and `apply_ast` of a JSON value with no field type
/// to go by (`json.cpp:274-350`): a scalar as its own type, `null` as a null
/// `any`, an object as a structure of its keys, and an array as the scalar
/// array of its widest element, a double above an integer above a bool
/// (an empty one is a double[]). An array holding a null, an array, an
/// object or a string beside a number has no type, nor has an object with
/// a repeated key, on which pvxs asserts.
fn json_infer(j: &PutJson) -> PvaResult<(FieldDesc, PvField)> {
    let untyped = |why: &str| {
        Err(PvaError::InvalidValue(format!(
            "no type for JSON {j}: {why}"
        )))
    };
    match j {
        PutJson::Null => Ok((
            FieldDesc::Variant,
            PvField::Variant(Box::new(VariantValue {
                desc: None,
                value: PvField::Null,
            })),
        )),
        PutJson::Object(pairs) => {
            let mut fields = Vec::with_capacity(pairs.len());
            let mut s = PvStructure::new("");
            for (name, v) in pairs {
                if fields.iter().any(|(n, _)| n == name) {
                    return untyped(&format!("key '{name}' repeats"));
                }
                let (d, value) = json_infer(v)?;
                fields.push((name.clone(), d));
                s.fields.push((name.clone(), value));
            }
            Ok((
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: fields.into(),
                },
                PvField::Structure(s),
            ))
        }
        PutJson::Array(items) => {
            let mut widest = ScalarType::Double;
            for (i, e) in items.iter().enumerate() {
                let Some(t) = json_scalar_type(e) else {
                    return untyped("an array of a null, an array or an object");
                };
                widest = match (i, widest, t) {
                    (0, _, t) => t,
                    (_, w, t) if w == t => w,
                    (_, ScalarType::String, _) | (_, _, ScalarType::String) => {
                        return untyped("an array of a string beside a number");
                    }
                    (_, ScalarType::Double, _) | (_, _, ScalarType::Double) => ScalarType::Double,
                    (_, ScalarType::Boolean, t) | (_, t, ScalarType::Boolean) => t,
                    (_, w, _) => w,
                };
            }
            let elems = items
                .iter()
                .map(|e| json_scalar_to_value(widest, e))
                .collect::<PvaResult<_>>()?;
            Ok((FieldDesc::ScalarArray(widest), PvField::ScalarArray(elems)))
        }
        _ => json_to_variant(j),
    }
}

/// Lower a parsed JSON value into a [`PvField`] matching `desc`, marking
/// each assigned leaf in `changed` at its depth-first bit offset
/// (`base_bit` is `desc`'s own offset). This is the descriptor-driven
/// counterpart of pvData `parseJSON(strm, dest, assigned)`
/// (parseinto.cpp): a structure holds only its named JSON keys, so written
/// over a field it leaves the other members as they are, and marks each
/// assigned leaf (not the container — so unmentioned siblings keep
/// their server value); a scalar / scalar-array / array element marks its
/// own bit. An unknown JSON key is an error, like pvData's
/// `getSubFieldT` (parseinto.cpp:212). A union is assigned as pvxs
/// `json::Parse().into()` assigns one ([`json_into_union`]).
fn parse_json_into_field(
    desc: &FieldDesc,
    j: &PutJson,
    base_bit: usize,
    changed: &mut BitSet,
) -> PvaResult<PvField> {
    match desc {
        FieldDesc::Scalar(st) => {
            let v = json_scalar_to_value(*st, j)?;
            changed.set(base_bit);
            Ok(PvField::Scalar(v))
        }
        FieldDesc::ScalarArray(st) => {
            let arr = j.as_array().ok_or_else(|| {
                PvaError::InvalidValue(format!(
                    "expected a JSON array for a scalar-array field, got {j}"
                ))
            })?;
            let mut items = Vec::with_capacity(arr.len());
            for e in arr {
                items.push(json_scalar_to_value(*st, e)?);
            }
            changed.set(base_bit);
            Ok(PvField::ScalarArray(items))
        }
        FieldDesc::Structure { struct_id, fields } => {
            let obj = j.as_object().ok_or_else(|| {
                PvaError::InvalidValue(format!(
                    "expected a JSON object for a structure field, got {j}"
                ))
            })?;
            json_into_struct(struct_id, fields, obj, None, base_bit, changed)
                .map(PvField::Structure)
        }
        FieldDesc::StructureArray { struct_id, fields } => {
            let arr = j.as_array().ok_or_else(|| {
                PvaError::InvalidValue(format!(
                    "expected a JSON array for a structure-array field, got {j}"
                ))
            })?;
            let elem_desc = FieldDesc::Structure {
                struct_id: struct_id.clone(),
                fields: fields.clone(),
            };
            let mut items = Vec::with_capacity(arr.len());
            for e in arr {
                // Element-internal bits are not part of the top BitSet — pvData
                // pushes structureArray-element frames with a null `assigned`
                // and marks only the array field's own offset
                // (parseinto.cpp:191,267). A scratch set absorbs them. A
                // member the element lacks is encoded at its default, as a
                // new pvData element holds it (parseinto.cpp:189).
                let mut scratch = BitSet::new();
                match parse_json_into_field(&elem_desc, e, 0, &mut scratch)? {
                    PvField::Structure(st) => items.push(Some(st)),
                    other => {
                        return Err(PvaError::InvalidValue(format!(
                            "internal: structure-array element built as {other:?}"
                        )));
                    }
                }
            }
            changed.set(base_bit);
            Ok(PvField::StructureArray(items))
        }
        FieldDesc::Variant => {
            let (vdesc, vval) = json_to_variant(j)?;
            changed.set(base_bit);
            Ok(PvField::Variant(Box::new(VariantValue {
                desc: Some(vdesc),
                value: vval,
            })))
        }
        FieldDesc::VariantArray => {
            let arr = j.as_array().ok_or_else(|| {
                PvaError::InvalidValue(format!("expected a JSON array for an any[] field, got {j}"))
            })?;
            let mut items = Vec::with_capacity(arr.len());
            for e in arr {
                // pvxs leaves a `null` element empty, and its parser asserts
                // on an array directly in an array (`json.cpp:240`).
                let item = match e {
                    PutJson::Null => None,
                    PutJson::Array(_) => {
                        return Err(PvaError::InvalidValue(format!(
                            "an any[] element cannot be a JSON array, got {e}"
                        )));
                    }
                    _ => {
                        let (desc, value) = json_infer(e)?;
                        Some(VariantValue {
                            desc: Some(desc),
                            value,
                        })
                    }
                };
                items.push(item);
            }
            changed.set(base_bit);
            Ok(PvField::VariantArray(items))
        }
        FieldDesc::Union { .. } => {
            let u = json_into_union(desc, j, None)?;
            changed.set(base_bit);
            Ok(u)
        }
        FieldDesc::UnionArray {
            struct_id,
            variants,
        } => {
            let arr = j.as_array().ok_or_else(|| {
                PvaError::InvalidValue(format!(
                    "expected a JSON array for a union[] field, got {j}"
                ))
            })?;
            let elem_desc = FieldDesc::Union {
                struct_id: struct_id.clone(),
                variants: variants.clone(),
            };
            let mut items = Vec::with_capacity(arr.len());
            for e in arr {
                // A `null` is a null element (json.cpp:392).
                if matches!(e, PutJson::Null) {
                    items.push(None);
                    continue;
                }
                match json_into_union(&elem_desc, e, None)? {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } => items.push(Some(UnionItem {
                        selector,
                        variant_name,
                        value: *value,
                    })),
                    other => {
                        return Err(PvaError::InvalidValue(format!(
                            "internal: union element built as {other:?}"
                        )));
                    }
                }
            }
            changed.set(base_bit);
            Ok(PvField::UnionArray(items))
        }
    }
}

/// pvxs `apply_ast` of an object into a structure (`json.cpp:377-383`): each
/// key in document order assigns its member over `cur`, a repeated one over
/// what it assigned before. An unknown key is an error, as pvData
/// `getSubFieldT` throws (`parseinto.cpp:212`). Only assigned leaves are
/// marked, so unmentioned siblings keep their server-side value.
fn json_into_struct(
    struct_id: &str,
    fields: &[(String, FieldDesc)],
    obj: &[(String, PutJson)],
    cur: Option<PvStructure>,
    base_bit: usize,
    changed: &mut BitSet,
) -> PvaResult<PvStructure> {
    let mut held: Vec<Option<PvField>> = fields
        .iter()
        .map(|(n, _)| cur.as_ref().and_then(|c| c.get_field(n).cloned()))
        .collect();
    for (key, jv) in obj {
        let i = member_named(fields, key)?.ok_or_else(|| {
            PvaError::InvalidValue(format!(
                "JSON field '{key}' not present in target structure"
            ))
        })?;
        let bit = base_bit
            + 1
            + fields[..i]
                .iter()
                .map(|(_, d)| d.total_bits())
                .sum::<usize>();
        held[i] = Some(json_onto(&fields[i].1, jv, held[i].take(), bit, changed)?);
    }
    let mut s = PvStructure::new(struct_id);
    s.fields = fields
        .iter()
        .zip(held)
        .filter_map(|((name, _), v)| Some((name.clone(), v?)))
        .collect();
    Ok(s)
}

/// [`parse_json_into_field`] over `cur`, what an earlier key of the same name
/// assigned to the field: a structure or union takes the later one into what
/// it holds, anything else is overwritten.
fn json_onto(
    desc: &FieldDesc,
    j: &PutJson,
    cur: Option<PvField>,
    base_bit: usize,
    changed: &mut BitSet,
) -> PvaResult<PvField> {
    match (desc, cur, j) {
        (
            FieldDesc::Structure { struct_id, fields },
            Some(PvField::Structure(c)),
            PutJson::Object(obj),
        ) => json_into_struct(struct_id, fields, obj, Some(c), base_bit, changed)
            .map(PvField::Structure),
        (FieldDesc::Union { .. }, Some(c), _) => {
            let u = json_into_union(desc, j, Some(&c))?;
            changed.set(base_bit);
            Ok(u)
        }
        _ => parse_json_into_field(desc, j, base_bit, changed),
    }
}

/// pvxs `apply_ast` into a union holding `cur` (`json.cpp:362-380`): `null`
/// unselects it, each key of an object selects that member, keeping what it
/// held if it was selected, and assigns into it, so the last key stands, and
/// a scalar goes into the selected member, or else the first member it
/// converts into (`data.cpp:708-727`) that holds it, a number not into one
/// that rounds or wraps it, as pvxs would, while another holds it exactly. An
/// array assigns none.
fn json_into_union(desc: &FieldDesc, j: &PutJson, cur: Option<&PvField>) -> PvaResult<PvField> {
    let FieldDesc::Union { variants, .. } = desc else {
        return Err(PvaError::InvalidValue(format!(
            "internal: json_into_union on {desc}"
        )));
    };
    if let Some(members) = j.as_object() {
        let mut u = cur.cloned().unwrap_or_else(|| default_value_for(desc));
        for (name, jv) in members {
            let selector = member_named(variants, name)?
                .ok_or_else(|| PvaError::InvalidValue(format!("no member '{name}' in union")))?;
            let member = &variants[selector].1;
            let held = match std::mem::replace(&mut u, PvField::Null) {
                PvField::Union {
                    selector: s, value, ..
                } if s == selector as i32 => Some(*value),
                _ => None,
            };
            let value = json_onto(member, jv, held, 0, &mut BitSet::new())?;
            u = PvField::Union {
                selector: selector as i32,
                variant_name: name.clone(),
                value: Box::new(value),
            };
        }
        return Ok(u);
    }
    match j {
        PutJson::Null => Ok(default_value_for(desc)),
        PutJson::Array(_) => Err(PvaError::InvalidValue(format!(
            "a JSON array assigns no member of a union, got {j}"
        ))),
        _ => {
            let select = |selector: usize, value: PvField| PvField::Union {
                selector: selector as i32,
                variant_name: variants[selector].0.clone(),
                value: Box::new(value),
            };
            if let Some(PvField::Union {
                selector, value, ..
            }) = cur
                && let Ok(i) = usize::try_from(*selector)
                && let Some((_, member)) = variants.get(i)
            {
                let held = Some((**value).clone());
                return Ok(select(
                    i,
                    json_onto(member, j, held, 0, &mut BitSet::new())?,
                ));
            }
            // A member that takes it only as another type's spelling (`1` for
            // a bool, `1.0` for an integer) comes after those pvxs converts it
            // into.
            let own = json_to_variant(j).ok();
            let converts = |member: &FieldDesc| {
                own.as_ref().is_some_and(|(ty, v)| {
                    crate::pvdata::copy_in_field(member, None, Some(ty), v).is_some()
                })
            };
            let exact = |value: &PvField| match (value, j) {
                (PvField::Scalar(held), PutJson::Number(text)) => holds_exactly(held, text),
                (PvField::Scalar(held), PutJson::String(text)) => {
                    holds_exactly(held, &text.as_str_lossy())
                }
                _ => None,
            };
            let mut takers: Vec<_> = variants
                .iter()
                .enumerate()
                .filter_map(|(i, (_, member))| {
                    let value = parse_json_into_field(member, j, 0, &mut BitSet::new()).ok()?;
                    Some((exact(&value), !converts(member), i, value))
                })
                .collect();
            takers.sort_by_key(|(_, respelled, ..)| *respelled);
            let taker = match takers.first() {
                Some((Some(false), ..)) => takers
                    .iter()
                    .position(|(exact, ..)| *exact == Some(true))
                    .unwrap_or(0),
                _ => 0,
            };
            takers
                .into_iter()
                .nth(taker)
                .map(|(_, _, i, value)| select(i, value))
                .ok_or_else(|| PvaError::InvalidValue(format!("no member of the union takes {j}")))
        }
    }
}

/// Field=value mode lowering (pvput.cpp:209-244): a pair whose value starts
/// with `[` or `{` is JSON (an array lowers into a scalar/struct array, an
/// object into a (sub)structure — pvData `parseJSON`/`jarray`), marking the
/// assigned leaves; every other pair is a scalar text assignment marking
/// the field's own bit. Single owner of the CLI field-mode delta, kept
/// distinct from the programmatic [`build_field_delta`] (pvxs
/// `PutBuilder::set`) so the pvput-only JSON lowering does not leak into
/// the typed-setter path.
/// Parse one piece of `pvput` JSON input the way C parses it: in yajl's
/// JSON5 dialect, not in strict JSON.
///
/// `pvput` hands its input to `parseJSON` (`pvAccess/pvtoolsSrc/pvput.cpp:150-153`),
/// which drives a handle from `yajl_alloc`, and that handle's flags are
/// already `yajl_allow_json5 | yajl_allow_comments`
/// (`libcom/src/yajl/yajl.c:77`). Nothing on the path clears them —
/// `pvData/src/json/parseinto.cpp:315-345` only re-enables comments. So
/// `{value:1}`, a `// comment` or a single-quoted string are input C
/// accepts, and `serde_json` alone rejected every one of them. The
/// conversion is `epics_base_rs::json5`, the workspace's single reader of
/// that dialect, read whole so `NaN` and `Infinity` stay doubles as yajl
/// lexes them (`yajl_lex.c:673-693`).
fn parse_pvput_json(raw: &[u8]) -> Result<PutJson, String> {
    let invalid = |e: &dyn std::fmt::Display| format!("invalid JSON value: {e}");
    let raw = std::str::from_utf8(raw).map_err(|e| invalid(&e))?;
    epics_base_rs::json5::parse_as_written(raw.trim()).map_err(|e| invalid(&e))
}

/// Its numbers are text, for [`parse_to_pod`] to read.
type PutJson = epics_base_rs::json5::Tree<String>;

fn build_put_field_pairs(
    intro: &FieldDesc,
    pairs: &[(&str, &[u8])],
) -> PvaResult<(PvField, BitSet)> {
    let mut value = delta_root(intro);
    let mut changed = BitSet::new();
    for (fname, raw) in pairs {
        let (bit, desc) = put_target(intro, &[fname])?;
        let fv = if let Some(numbers) = bracketed_numbers(desc, raw) {
            changed.set(bit);
            numbers?
        } else if raw.starts_with(b"[") || raw.starts_with(b"{") {
            // pvput.cpp:222 tests the untrimmed first character: ` [1]` is a
            // plain value.
            let json = parse_pvput_json(raw)
                .map_err(|e| PvaError::InvalidValue(format!("{fname} : {e}")))?;
            // `parse_json_into_field` marks the assigned leaves (or the
            // array/leaf bit) — do not also blanket-mark the field bit.
            parse_json_into_field(desc, &json, bit, &mut changed)?
        } else if let FieldDesc::Scalar(st) = desc {
            let v = parse_to_pod(*st, raw)?;
            changed.set(bit);
            PvField::Scalar(v)
        } else {
            // pvput.cpp:233-236: a plain value writes only a scalar field;
            // any other is reported and left out of the put.
            epics_libcom_rs::stderr_println!("{fname} : Error: need a scalar field");
            continue;
        };
        assign_at_bit(&mut value, intro, bit, |_| Ok(Some(fv)))?;
    }
    Ok((value, changed))
}

/// Classify the raw CLI PUT tokens against the server prototype and
/// build the `(value, changed-bits)` delta — deferring every
/// field-vs-bare decision until the prototype is known, exactly like
/// pvAccessCPP `pvtoolsSrc/pvput.cpp:109-235`. It runs inside the PUT op
/// after INIT, where `intro` is the real structure, so no `=` token is
/// judged before the server's type is known.
///
/// Rules (pvput.cpp:109-148):
/// - a token without `=` is a bare value;
/// - `f=v` where `f` resolves in the prototype is a field assignment;
/// - `f=v` where `f` does NOT resolve is a bare value carrying a literal
///   `=` IF the prototype's `.value` is a `string` scalar (pvput.cpp:123-130),
///   otherwise a warning is printed and the token is ignored
///   (pvput.cpp:131-134);
/// - bare values and field pairs both present → "Can't mix" (pvput.cpp:139-140);
/// - everything ignored → "No valid value(s)" (pvput.cpp:141-143).
///
/// A lone `{...}` is JSON top mode (the whole object parsed into the root
/// structure with leaf-level marking); every other bare value, the lone
/// `[...]` shorthand among them, lowers through
/// [`build_put_value_from_tokens`] and field pairs lower through
/// [`build_put_field_pairs`] (JSON-aware).
fn build_put_from_args<T: AsRef<[u8]>>(
    intro: &FieldDesc,
    tokens: &[T],
    previous: Option<&PvField>,
) -> PvaResult<(PvField, BitSet)> {
    // pvput.cpp:124-130: an unresolved `f=v` is a bare string value only
    // when the writable `.value` target is a `string` scalar.
    let value_is_string = matches!(
        value_target_desc(intro),
        FieldDesc::Scalar(crate::pvdata::ScalarType::String)
    );

    let mut bare: Vec<&[u8]> = Vec::new();
    let mut pairs: Vec<(&str, &[u8])> = Vec::new();
    for tok in tokens.iter().map(AsRef::as_ref) {
        // No `=`: a plain bare value (pvput.cpp:112-114).
        let Some(eq) = tok.iter().position(|&b| b == b'=') else {
            bare.push(tok);
            continue;
        };
        let (fname, val) = (&tok[..eq], &tok[eq + 1..]);
        match std::str::from_utf8(fname) {
            // `f=v` with `f` present in the prototype: a field assignment
            // (pvput.cpp:116-121).
            Ok(fname) if !fname.is_empty() && intro.bit_for_path(fname).is_some() => {
                pairs.push((fname, val));
            }
            // `f=v` with `f` absent (or an empty field name): either a
            // bare string value containing `=`, or warn-and-ignore.
            _ if value_is_string => bare.push(tok),
            _ => epics_libcom_rs::stderr_println!(
                "{} : Warning: no such field. Ignoring it.",
                String::from_utf8_lossy(fname)
            ),
        }
    }

    if !bare.is_empty() && !pairs.is_empty() {
        return Err(PvaError::InvalidValue(
            "Can't mix bare values and field=value pairs".to_string(),
        ));
    }
    if bare.is_empty() && pairs.is_empty() {
        return Err(PvaError::InvalidValue(
            "No valid value(s) specified".to_string(),
        ));
    }

    // pvput.cpp:150-153: a lone `{...}` is JSON top mode — parse the whole
    // object into the root structure, marking each assigned leaf
    // (`parseJSON(strm, root, &args.tosend)`). pvput's root is always a
    // structure, so this only applies to a structure prototype. The test
    // reads the untrimmed first character, as pvput.cpp's `bare[0][0]`
    // does: a value led by a space is a plain value.
    if bare.len() == 1 && bare[0].starts_with(b"{") && matches!(intro, FieldDesc::Structure { .. })
    {
        let json = parse_pvput_json(bare[0]).map_err(PvaError::InvalidValue)?;
        let mut changed = BitSet::new();
        let value = parse_json_into_field(intro, &json, 0, &mut changed)?;
        return Ok((value, changed));
    }

    if pairs.is_empty() {
        // Plain value mode → `.value` (pvput.cpp:155-207), enum-aware: an
        // `enum_t` `.value` resolves the token to `value.index` against the
        // get-first `previous` snapshot.
        build_put_value_mode(intro, PlainValue::Tokens(&bare), previous)
    } else {
        // Field=value mode (pvput.cpp:209-244), JSON-aware.
        build_put_field_pairs(intro, &pairs)
    }
}

/// The items of an array PUT's text: none in blank text, else what stands
/// around each `sep`. An empty item is the element type's to take or refuse;
/// skipping it would shift the items after it.
fn list_items(text: &str, sep: char) -> impl Iterator<Item = &str> {
    let text = text.trim();
    (!text.is_empty())
        .then(|| text.split(sep).map(str::trim))
        .into_iter()
        .flatten()
}

/// `bytes` as text, for a value that has to be parsed.
fn utf8(bytes: &[u8]) -> PvaResult<&str> {
    std::str::from_utf8(bytes)
        .map_err(|e| PvaError::InvalidValue(format!("'{}': {e}", String::from_utf8_lossy(bytes))))
}

/// [`build_put_value`] of a CLI argument, which need not be UTF-8: what can
/// hold a string takes its bytes as they are, the rest parse text.
fn build_put_bytes(desc: &FieldDesc, bytes: &[u8]) -> PvaResult<PvField> {
    match desc {
        FieldDesc::Scalar(ScalarType::String) => {
            Ok(PvField::Scalar(ScalarValue::String(bytes.into())))
        }
        FieldDesc::Union { .. } => build_put_union(desc, None, bytes),
        FieldDesc::Variant => Ok(PvField::Variant(Box::new(build_put_variant(bytes)))),
        _ => build_put_value(desc, utf8(bytes)?),
    }
}

fn build_put_value(desc: &FieldDesc, value_str: &str) -> PvaResult<PvField> {
    match desc {
        FieldDesc::Scalar(st) => ScalarValue::parse(*st, value_str)
            .map(PvField::Scalar)
            .map_err(PvaError::InvalidValue),
        FieldDesc::ScalarArray(st) => {
            let mut items = Vec::new();
            for tok in list_items(value_str, ',') {
                items.push(ScalarValue::parse(*st, tok).map_err(PvaError::InvalidValue)?);
            }
            Ok(PvField::ScalarArray(items))
        }
        // pvxs `copyIn` takes no text into a structure (`data.cpp:765`);
        // filling one member would send the rest at their defaults.
        FieldDesc::Structure { .. } => Err(struct_refuses(&FieldDesc::Scalar(ScalarType::String))),
        FieldDesc::Union { .. } => build_put_union(desc, None, value_str),
        FieldDesc::UnionArray {
            struct_id,
            variants,
        } => {
            // Element-per-token: each `;`-separated token becomes one
            // union element built via `build_put_union`. An empty input
            // is a legal zero-length array.
            let element = FieldDesc::Union {
                struct_id: struct_id.clone(),
                variants: variants.clone(),
            };
            let mut items = Vec::new();
            for tok in list_items(value_str, ';') {
                let elem = build_put_union(&element, None, tok)?;
                match elem {
                    PvField::Union {
                        selector,
                        variant_name,
                        value,
                    } => items.push(Some(UnionItem {
                        selector,
                        variant_name,
                        value: *value,
                    })),
                    other => {
                        return Err(PvaError::InvalidValue(format!(
                            "internal: build_put_union yielded {other:?}"
                        )));
                    }
                }
            }
            Ok(PvField::UnionArray(items))
        }
        FieldDesc::Variant => Ok(PvField::Variant(Box::new(build_put_variant(value_str)))),
        FieldDesc::VariantArray => {
            // Comma-separated tokens, each one Any.
            let items = list_items(value_str, ',')
                .map(|tok| Some(build_put_variant(tok)))
                .collect();
            Ok(PvField::VariantArray(items))
        }
        FieldDesc::StructureArray { struct_id, fields } => {
            // Each `;`-separated token builds one element structure; the
            // token is routed into the element's `value` field (or, if
            // there is none, its first scalar leaf). An empty input yields
            // a zero-length array.
            let mut items = Vec::new();
            for tok in list_items(value_str, ';') {
                let element_desc = FieldDesc::Structure {
                    struct_id: struct_id.clone(),
                    fields: fields.clone(),
                };
                match build_put_struct_element(&element_desc, tok)? {
                    PvField::Structure(s) => items.push(Some(s)),
                    other => {
                        return Err(PvaError::InvalidValue(format!(
                            "internal: structure-array element built as {other:?}"
                        )));
                    }
                }
            }
            Ok(PvField::StructureArray(items))
        }
    }
}

/// A union PUT value from text: pvxs `copyIn` of a string into the put's
/// union holding `cur`, which converts it into the member `cur` selects,
/// else selects the first member it converts into (`data.cpp:708-727`).
/// The text is never split and never null.
fn build_put_union(
    union: &FieldDesc,
    cur: Option<&PvField>,
    value_str: impl Into<PvString>,
) -> PvaResult<PvField> {
    let text = PvField::Scalar(ScalarValue::String(value_str.into()));
    crate::pvdata::copy_in_field(union, cur, None, &text).ok_or_else(|| refused(union, &text))
}

/// Build a variant ("any") PUT value. pvxs `put.cpp:135` assigns the text
/// with `fld.from(sv)`, and an Any assigned a string holds that string
/// (`data.cpp:668-680`), verbatim.
fn build_put_variant(value_str: impl Into<PvString>) -> VariantValue {
    VariantValue {
        desc: Some(FieldDesc::Scalar(ScalarType::String)),
        value: PvField::Scalar(ScalarValue::String(value_str.into())),
    }
}

/// The member of a structure-array element that takes its text: one named
/// `value`, else the first scalar or scalar array.
fn struct_element_target(fields: &[(String, FieldDesc)]) -> PvaResult<Option<usize>> {
    Ok(member_named(fields, "value")?.or_else(|| {
        fields
            .iter()
            .position(|(_, d)| matches!(d, FieldDesc::Scalar(_) | FieldDesc::ScalarArray(_)))
    }))
}

/// Build one element of a structure array. The token is routed
/// into the element's `value` field if present, otherwise into its
/// first scalar / scalar-array leaf; every other field is default-
/// filled, which overwrites nothing because a structure array is sent
/// whole.
fn build_put_struct_element(desc: &FieldDesc, value_str: &str) -> PvaResult<PvField> {
    let FieldDesc::Structure { fields, struct_id } = desc else {
        return build_put_value(desc, value_str);
    };
    let target = struct_element_target(fields)?;
    let mut s = PvStructure::new(struct_id);
    for (idx, (name, child)) in fields.iter().enumerate() {
        if Some(idx) == target {
            s.fields
                .push((name.clone(), build_put_value(child, value_str)?));
        } else {
            s.fields.push((
                name.clone(),
                crate::pvdata::encode::default_value_for(child),
            ));
        }
    }
    Ok(PvField::Structure(s))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pvdata::encode::{decode_pv_field, encode_pv_field, encode_pv_field_with_bitset};
    use std::io::Cursor;

    /// `op_timeout` bounds the whole operation: an attempt after a lost one
    /// gets what is left of it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread", start_paused = true)]
    async fn attempts_after_a_loss_share_one_deadline() {
        let channel = Arc::new(Channel::new_direct(
            crate::test_reactor(),
            "PV".into(),
            "user".into(),
            "host".into(),
            Duration::from_secs(1),
            crate::client_native::channel::ConnectionPool::new(),
            "127.0.0.1:5075".parse().unwrap(),
        ));
        let attempts = std::cell::Cell::new(0);
        let begun = tokio::time::Instant::now();
        let ended = requeue_on_disconnect(&channel, Duration::from_secs(10), || async {
            attempts.set(attempts.get() + 1);
            // not-a-wait: virtual time, how long this attempt takes to be lost
            tokio::time::sleep(Duration::from_secs(4)).await;
            if attempts.get() > 3 {
                return Ok(());
            }
            Err(PvaError::Disconnected)
        })
        .await;
        assert!(matches!(ended, Err(PvaError::Timeout)), "{ended:?}");
        assert_eq!(attempts.get(), 3);
        assert_eq!(begun.elapsed(), Duration::from_secs(10));
    }

    /// Monitor `-F delta` must mark only the leaves the server flagged
    /// changed in *this* update. `changed_bitset_to_marked_paths` resolves
    /// the decoded changed `BitSet` to the dotted leaf paths
    /// `format::format_value`'s `marked` argument consumes, with pvData
    /// BitSet-compression propagation (a set structure bit marks its whole
    /// subtree) — pvxs `Value::imarked()` (datafmt.cpp:112-120).
    mod monitor_delta_marks {
        use super::*;

        // NTScalar-shaped prototype: value + alarm{severity,status,message}
        // + timeStamp{secondsPastEpoch,nanoseconds,userTag}. Depth-first
        // bits: 0 root, 1 value, 2 alarm, 3 severity, 4 status, 5 message,
        // 6 timeStamp, 7 secondsPastEpoch, 8 nanoseconds, 9 userTag.
        fn nt_scalar() -> FieldDesc {
            let sub = |fields: Vec<(&str, FieldDesc)>, id: &str| FieldDesc::Structure {
                struct_id: id.to_string(),
                fields: fields
                    .into_iter()
                    .map(|(n, d)| (n.to_string(), d))
                    .collect(),
            };
            sub(
                vec![
                    ("value", FieldDesc::Scalar(ScalarType::Double)),
                    (
                        "alarm",
                        sub(
                            vec![
                                ("severity", FieldDesc::Scalar(ScalarType::Int)),
                                ("status", FieldDesc::Scalar(ScalarType::Int)),
                                ("message", FieldDesc::Scalar(ScalarType::String)),
                            ],
                            "alarm_t",
                        ),
                    ),
                    (
                        "timeStamp",
                        sub(
                            vec![
                                ("secondsPastEpoch", FieldDesc::Scalar(ScalarType::Long)),
                                ("nanoseconds", FieldDesc::Scalar(ScalarType::Int)),
                                ("userTag", FieldDesc::Scalar(ScalarType::Int)),
                            ],
                            "time_t",
                        ),
                    ),
                ],
                "epics:nt/NTScalar:1.0",
            )
        }

        fn marks(bits: &[usize]) -> std::collections::HashSet<String> {
            let mut bs = BitSet::new();
            for &b in bits {
                bs.set(b);
            }
            changed_bitset_to_marked_paths(&nt_scalar(), &bs)
        }

        fn set_of(paths: &[&str]) -> std::collections::HashSet<String> {
            paths.iter().map(|s| s.to_string()).collect()
        }

        /// A value-only update (bit 1) marks exactly `value` — not the
        /// untouched alarm/timeStamp leaves. This is the reprint bug the
        /// fix closes.
        #[test]
        fn value_only_marks_only_value() {
            assert_eq!(marks(&[1]), set_of(&["value"]));
        }

        /// A single nested leaf (bit 3 = alarm.severity) marks only that
        /// leaf.
        #[test]
        fn single_nested_leaf() {
            assert_eq!(marks(&[3]), set_of(&["alarm.severity"]));
        }

        /// A set structure bit (bit 2 = the `alarm` sub-struct) marks the
        /// struct and every descendant leaf (BitSet compression).
        #[test]
        fn struct_bit_marks_whole_subtree() {
            assert_eq!(
                marks(&[2]),
                set_of(&["alarm", "alarm.severity", "alarm.status", "alarm.message"])
            );
        }

        /// The root bit (bit 0) marks the top, `""`, and every leaf, and a
        /// bit set beside it adds nothing.
        #[test]
        fn root_bit_marks_the_top_and_all_leaves() {
            let whole = set_of(&[
                "",
                "value",
                "alarm.severity",
                "alarm.status",
                "alarm.message",
                "timeStamp.secondsPastEpoch",
                "timeStamp.nanoseconds",
                "timeStamp.userTag",
            ]);
            assert_eq!(marks(&[0]), whole);
            assert_eq!(marks(&[0, 1, 2, 9]), whole);
        }

        /// A value that is no structure is its own top.
        #[test]
        fn a_scalar_top_is_marked_as_the_top() {
            let of = |bits: &BitSet| {
                changed_bitset_to_marked_paths(&FieldDesc::Scalar(ScalarType::Int), bits)
            };
            let mut top = BitSet::new();
            assert_eq!(of(&top), set_of(&[]));
            top.set(0);
            assert_eq!(of(&top), set_of(&[""]));
        }

        /// A multi-leaf update (value + timeStamp.userTag) marks exactly
        /// those two and nothing else.
        #[test]
        fn disjoint_leaves() {
            assert_eq!(marks(&[1, 9]), set_of(&["value", "timeStamp.userTag"]));
        }

        /// An empty changed set marks nothing.
        #[test]
        fn empty_marks_nothing() {
            assert!(marks(&[]).is_empty());
        }

        /// The resolved paths match `format::format_value`'s `marked`
        /// contract: feeding the set into the Delta formatter prints only
        /// the marked leaves and omits the unmarked ones.
        #[test]
        fn marked_paths_drive_delta_formatter() {
            let desc = nt_scalar();
            // Full value so every leaf is present to (potentially) print.
            let value = crate::pvdata::encode::default_value_for(&desc);
            let mut bs = BitSet::new();
            bs.set(1); // value only
            let marked = changed_bitset_to_marked_paths(&desc, &bs);
            let fmt = crate::format::ValueFmt {
                format: crate::format::ValueFormat::Delta,
                array_limit: 0,
                show_value: true,
            };
            let out = crate::format::format_value(&desc, Some(&value), &fmt, Some(&marked), 0);
            assert!(out.contains("value"), "value leaf must print: {out:?}");
            assert!(
                !out.contains("severity"),
                "unmarked alarm.severity must not print: {out:?}"
            );
            assert!(
                !out.contains("secondsPastEpoch"),
                "unmarked timeStamp leaf must not print: {out:?}"
            );
        }
    }

    /// `pvput`'s JSON input is yajl's JSON5 dialect, not strict JSON:
    /// `parseJSON` (`pvput.cpp:150-153`) drives a `yajl_alloc` handle whose
    /// flags are `yajl_allow_json5 | yajl_allow_comments`
    /// (`yajl.c:77`), and `parseinto.cpp:315-345` never clears them.
    ///
    /// By dialect feature, not by scenario, on BOTH input routes — the
    /// lone-`{...}` JSON-top mode and the `field=<json>` pairs mode.
    mod put_json5_input {
        use super::*;
        use crate::pvdata::ScalarType;

        fn proto() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::ScalarArray(ScalarType::Double),
                )]
                .into(),
            }
        }
        fn tok(args: &[&str]) -> Vec<String> {
            args.iter().map(|s| s.to_string()).collect()
        }
        fn elems(v: &PvField) -> Vec<f64> {
            match v {
                PvField::Structure(s) => {
                    match &s.fields.iter().find(|(n, _)| n == "value").unwrap().1 {
                        PvField::ScalarArray(items) => items
                            .iter()
                            .map(|sv| match sv {
                                ScalarValue::Double(d) => *d,
                                other => panic!("expected Double, got {other:?}"),
                            })
                            .collect(),
                        other => panic!("expected ScalarArray, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }

        #[test]
        fn json_top_mode_takes_bare_keys_and_comments() {
            for input in [
                r#"{"value":[1.0,2.0]}"#,       // strict JSON still works
                r#"{value:[1.0,2.0]}"#,         // unquoted identifier key
                "{value:[1.0,2.0]} // two",     // line comment
                "{/* lead */ value:[1.0,2.0]}", // block comment
            ] {
                let (v, _) = build_put_from_args(&proto(), &tok(&[input]), None)
                    .unwrap_or_else(|e| panic!("pvput accepts {input:?}, we must too: {e}"));
                assert_eq!(elems(&v), vec![1.0, 2.0], "input {input:?}");
            }
        }

        #[test]
        fn field_pairs_mode_takes_the_same_dialect() {
            let intro = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("m".to_string(), proto())].into(),
            };
            for input in [
                r#"m={"value":[1.0,2.0]}"#,
                "m={value:[1.0,2.0]} // two",
                "m={/* lead */ value:[1.0,2.0]}",
            ] {
                let (v, _) = build_put_from_args(&intro, &tok(&[input]), None)
                    .unwrap_or_else(|e| panic!("pvput accepts {input:?}, we must too: {e}"));
                let PvField::Structure(top) = v else {
                    panic!("expected Structure")
                };
                assert_eq!(elems(&top.fields[0].1), vec![1.0, 2.0], "input {input:?}");
            }
        }
    }

    /// Legacy pvAccessCPP positional bare-token PUT classification
    /// (`pvput.cpp:144-178`): the array-vs-scalar decision is made
    /// against the prototype, so these exercise `build_put_value_from_tokens`
    /// directly with both an NTScalarArray-shaped and a scalar prototype.
    mod put_tokens {
        use super::*;
        use crate::pvdata::ScalarType;

        fn nt_scalar_array() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::ScalarArray(ScalarType::Double),
                )]
                .into(),
            }
        }
        fn nt_scalar() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".to_string(),
                fields: vec![("value".to_string(), FieldDesc::Scalar(ScalarType::Double))].into(),
            }
        }
        fn value_array(v: &PvField) -> Vec<f64> {
            match v {
                PvField::Structure(s) => {
                    match &s.fields.iter().find(|(n, _)| n == "value").unwrap().1 {
                        PvField::ScalarArray(items) => items
                            .iter()
                            .map(|sv| match sv {
                                ScalarValue::Double(d) => *d,
                                other => panic!("expected Double element, got {other:?}"),
                            })
                            .collect(),
                        other => panic!("expected ScalarArray .value, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }
        fn t(args: &[&str]) -> Vec<String> {
            args.iter().map(|s| s.to_string()).collect()
        }

        /// `pvput arr:pv 3 1.0 2.0` — the leading `3` is the legacy
        /// length and is dropped; `[1.0, 2.0]` is written.
        #[test]
        fn scalar_array_drops_leading_length_token() {
            let v =
                build_put_value_from_tokens(&nt_scalar_array(), &t(&["3", "1.0", "2.0"])).unwrap();
            assert_eq!(value_array(&v), vec![1.0, 2.0]);
        }

        /// A lone `[...]` token is the JSON-array shortcut `value=[...]`
        /// — the brackets are NOT treated as a length-then-element list.
        #[test]
        fn scalar_array_json_bracket_shortcut() {
            let v =
                build_put_value_from_tokens(&nt_scalar_array(), &t(&["[1.0,2.0,3.0]"])).unwrap();
            assert_eq!(value_array(&v), vec![1.0, 2.0, 3.0]);
        }

        /// Degenerate single non-bracket token: the only token is the
        /// length, so the element list is empty (matches upstream
        /// `bare.slice(1)` on a one-element vector).
        #[test]
        fn scalar_array_single_length_token_is_empty() {
            let v = build_put_value_from_tokens(&nt_scalar_array(), &t(&["5"])).unwrap();
            assert!(value_array(&v).is_empty());
        }

        fn nt_string_array() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::ScalarArray(ScalarType::String),
                )]
                .into(),
            }
        }
        fn string_array(v: &PvField) -> Vec<String> {
            let PvField::Structure(s) = v else {
                panic!("expected Structure, got {v:?}");
            };
            match &s.fields.iter().find(|(n, _)| n == "value").unwrap().1 {
                PvField::ScalarArray(items) => items.iter().map(|sv| sv.to_string()).collect(),
                other => panic!("expected ScalarArray .value, got {other:?}"),
            }
        }

        /// pvput.cpp:172-176 hands each token to putFrom whole: `pvput SWF
        /// 2 a,b c` writes `["a,b", "c"]`, and spaces and an empty token
        /// are elements as given.
        #[test]
        fn each_token_is_one_whole_string_element() {
            let v =
                build_put_value_from_tokens(&nt_string_array(), &t(&["2", "a,b", "c"])).unwrap();
            assert_eq!(string_array(&v), ["a,b", "c"]);
            let v = build_put_value_from_tokens(&nt_string_array(), &t(&["3", " a", "b ", ""]))
                .unwrap();
            assert_eq!(string_array(&v), [" a", "b ", ""]);
        }

        /// A lone `[...]` is JSON into `.value` whatever its shape, as pvxs
        /// parses it (`put.cpp:132-133`, `json.cpp:389-412`), on both input
        /// routes: never the text split, or held whole, as elements.
        #[test]
        fn a_bracket_token_is_json_for_every_array_shape() {
            let nt = |value: FieldDesc| FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
                fields: vec![("value".to_string(), value)].into(),
            };
            let value_of = |v: PvField| match v {
                PvField::Structure(mut s) => s.fields.remove(0).1,
                other => panic!("expected Structure, got {other:?}"),
            };
            let any = nt(FieldDesc::VariantArray);
            let tok = t(&["[1,2]"]);
            for v in [
                build_put_value_from_tokens(&any, &tok).unwrap(),
                build_put_from_args(&any, &tok, None).unwrap().0,
            ] {
                let PvField::VariantArray(items) = value_of(v) else {
                    panic!("expected any[]")
                };
                let held: Vec<PvField> = items.into_iter().map(|i| i.unwrap().value).collect();
                assert_eq!(
                    held,
                    [
                        PvField::Scalar(ScalarValue::Long(1)),
                        PvField::Scalar(ScalarValue::Long(2))
                    ]
                );
            }
            let structs = nt(FieldDesc::StructureArray {
                struct_id: "s".to_string(),
                fields: vec![("x".to_string(), FieldDesc::Scalar(ScalarType::Double))].into(),
            });
            let PvField::StructureArray(items) =
                value_of(build_put_value_from_tokens(&structs, &t(&["[{x:1.5}]"])).unwrap())
            else {
                panic!("expected struct[]")
            };
            assert_eq!(
                items[0].as_ref().unwrap().fields,
                [("x".to_string(), PvField::Scalar(ScalarValue::Double(1.5)))]
            );
        }

        /// A lone `[...]` assigns a union[] as pvxs `json::Parse().into()`
        /// does (`json.cpp:362-399`, the case `test/testjson.cpp:157-183`
        /// pins): an object selects its member, a scalar goes to the first
        /// member it converts into, `null` is a null element. A `value=`
        /// pair assigns it the same way, as pvxs `put.cpp:131-133` does.
        #[test]
        fn a_bracket_token_assigns_union_elements_as_pvxs_does() {
            use ScalarValue as S;
            let unions = FieldDesc::Structure {
                struct_id: "epics:nt/NTUnionArray:1.0".to_string(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::UnionArray {
                        struct_id: String::new(),
                        variants: vec![
                            ("bval".to_string(), FieldDesc::Scalar(ScalarType::Boolean)),
                            ("ival".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ("sval".to_string(), FieldDesc::Scalar(ScalarType::String)),
                            ("aval".to_string(), FieldDesc::ScalarArray(ScalarType::Int)),
                        ],
                    },
                )]
                .into(),
            };
            let elems = |v: PvField| -> Vec<Option<(i32, PvField)>> {
                let PvField::Structure(mut s) = v else {
                    panic!("expected Structure")
                };
                let PvField::UnionArray(items) = s.fields.remove(0).1 else {
                    panic!("expected union[]")
                };
                items
                    .into_iter()
                    .map(|i| i.map(|u| (u.selector, u.value)))
                    .collect()
            };
            let one = |js: &str| {
                let tok = t(&[js]);
                let got = elems(build_put_value_from_tokens(&unions, &tok).unwrap());
                for args in [tok, t(&[&format!("value={js}")])] {
                    let sent = build_put_from_args(&unions, &args, None).unwrap().0;
                    assert_eq!(got, elems(sent), "{args:?}");
                }
                got
            };
            assert_eq!(
                one(r#"[{"ival":1},true,null,{"aval":[4,5,6]}]"#),
                [
                    Some((1, PvField::Scalar(S::Int(1)))),
                    Some((0, PvField::Scalar(S::Boolean(true)))),
                    None,
                    Some((
                        3,
                        PvField::ScalarArray(vec![S::Int(4), S::Int(5), S::Int(6)])
                    )),
                ]
            );
            assert_eq!(
                one(r#"[1, 2.5, "x", "7", {"ival":1,"sval":"z"}]"#),
                [
                    Some((0, PvField::Scalar(S::Boolean(true)))),
                    Some((2, PvField::Scalar(S::String("2.5".into())))),
                    Some((2, PvField::Scalar(S::String("x".into())))),
                    Some((1, PvField::Scalar(S::Int(7)))),
                    Some((2, PvField::Scalar(S::String("z".into())))),
                ]
            );
            assert_eq!(one("[{}]"), [Some((-1, PvField::Null))]);
            for refused in [r#"[{"nope":1}]"#, r#"[{"ival":"abc"}]"#, "[[1]]"] {
                build_put_value_from_tokens(&unions, &t(&[refused])).unwrap_err();
            }
        }

        /// A lone `[...]` on an any[] types each element as pvxs
        /// `type_from_ast` does (`json.cpp:274-350`, `:401-412`): `null` is
        /// an empty element, an object a structure of its keys, and an array
        /// member the scalar array of its widest element.
        #[test]
        fn a_bracket_token_types_any_elements_as_pvxs_does() {
            use ScalarValue as S;
            let anys = FieldDesc::Structure {
                struct_id: "s".to_string(),
                fields: vec![("value".to_string(), FieldDesc::VariantArray)].into(),
            };
            let elems = |js: &str| -> PvaResult<Vec<Option<(FieldDesc, PvField)>>> {
                let PvField::Structure(mut s) = build_put_value_from_tokens(&anys, &t(&[js]))?
                else {
                    panic!("expected Structure")
                };
                let PvField::VariantArray(items) = s.fields.remove(0).1 else {
                    panic!("expected any[]")
                };
                Ok(items
                    .into_iter()
                    .map(|i| i.map(|v| (v.desc.expect("typed"), v.value)))
                    .collect())
            };
            let scalar = |v: S| Some((FieldDesc::Scalar(v.scalar_type()), PvField::Scalar(v)));
            let member = |js: &str| -> (FieldDesc, PvField) {
                let mut got = elems(js).unwrap();
                let Some((FieldDesc::Structure { fields, .. }, PvField::Structure(mut s))) =
                    got.remove(0)
                else {
                    panic!("{js}: not a structure")
                };
                (fields.to_vec().remove(0).1, s.fields.remove(0).1)
            };
            let array =
                |t: ScalarType, v: Vec<S>| (FieldDesc::ScalarArray(t), PvField::ScalarArray(v));
            assert_eq!(elems("[1,null]").unwrap(), [scalar(S::Long(1)), None]);
            assert_eq!(
                elems(r#"[1.5,true,"s"]"#).unwrap(),
                [
                    scalar(S::Double(1.5)),
                    scalar(S::Boolean(true)),
                    scalar(S::String("s".into()))
                ]
            );
            assert_eq!(
                member(r#"[{"l":[1,2.5]}]"#),
                array(ScalarType::Double, vec![S::Double(1.0), S::Double(2.5)])
            );
            assert_eq!(
                member(r#"[{"l":[true,2]}]"#),
                array(ScalarType::Long, vec![S::Long(1), S::Long(2)])
            );
            assert_eq!(member(r#"[{"l":[]}]"#), array(ScalarType::Double, vec![]));
            assert_eq!(
                member(r#"[{"n":null}]"#),
                (
                    FieldDesc::Variant,
                    PvField::Variant(Box::new(VariantValue {
                        desc: None,
                        value: PvField::Null
                    }))
                )
            );
            let (d, v) = member(r#"[{"s":{"x":1,"y":"z"}}]"#);
            assert_eq!(
                d,
                FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![
                        ("x".to_string(), FieldDesc::Scalar(ScalarType::Long)),
                        ("y".to_string(), FieldDesc::Scalar(ScalarType::String)),
                    ]
                    .into(),
                }
            );
            let PvField::Structure(s) = v else {
                panic!("{v:?}")
            };
            assert_eq!(
                s.fields,
                [
                    ("x".to_string(), PvField::Scalar(S::Long(1))),
                    ("y".to_string(), PvField::Scalar(S::String("z".into()))),
                ]
            );
            for refused in [
                r#"[{"l":[1,"x"]}]"#,
                r#"[{"l":[null]}]"#,
                r#"[{"l":[{"a":1}]}]"#,
                "[[1,2]]",
            ] {
                assert!(elems(refused).is_err(), "{refused}");
            }
        }

        fn value_struct(t: FieldDesc) -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "s".to_string(),
                fields: vec![("value".to_string(), t)].into(),
            }
        }

        /// `.value` as `pvput` lowers `args` into a field of type `t`.
        fn put(t: FieldDesc, args: &[&str]) -> PvaResult<PvField> {
            let args: Vec<String> = args.iter().map(|a| a.to_string()).collect();
            let intro = value_struct(t);
            let (whole, _) = build_put_from_args(&intro, &args, None)?;
            // `pvput_tokens` takes the bare forms.
            if !args[0].starts_with("value=") && !args[0].starts_with('{') {
                let tokens: Vec<&[u8]> = args.iter().map(|a| a.as_bytes()).collect();
                let (tokens, _) =
                    build_put_value_mode(&intro, PlainValue::Tokens(&tokens), None).unwrap();
                assert_eq!(tokens, whole, "{args:?}");
            }
            let PvField::Structure(mut s) = whole else {
                panic!("expected Structure")
            };
            Ok(s.fields.remove(0).1)
        }

        /// A number is stored or refused by what the field holds, not by the
        /// form it is given in.
        #[test]
        fn a_number_is_held_or_refused_alike_in_every_form() {
            use ScalarType as T;
            use ScalarValue as S;
            let cases = [
                (T::Boolean, "1", Some(S::Boolean(true))),
                (T::Boolean, "0", Some(S::Boolean(false))),
                (T::Boolean, "true", Some(S::Boolean(true))),
                (T::Boolean, "2", None),
                (T::Int, "1.0", Some(S::Int(1))),
                (T::Int, "1e3", Some(S::Int(1000))),
                (T::Int, "true", Some(S::Int(1))),
                (T::Int, "0x10", Some(S::Int(16))),
                (T::Int, "1.5", None),
                (T::Int, "2147483648", None),
                (T::Int, "Infinity", None),
                (T::UByte, "255", Some(S::UByte(255))),
                (T::UByte, "300", None),
                (T::UByte, "-1", Some(S::UByte(255))),
                (T::UByte, "-256", None),
                (T::Long, "9007199254740993.0", Some(S::Long((1 << 53) + 1))),
                (T::ULong, "18446744073709551615", Some(S::ULong(u64::MAX))),
                (T::ULong, "18446744073709551616", None),
                (T::Float, "1e-39", Some(S::Float(1e-39))),
                (T::Float, "1e-46", None),
                (T::Float, "1e39", None),
                (
                    T::Double,
                    "18446744073709551616",
                    Some(S::Double(2f64.powi(64))),
                ),
                (T::Double, "Infinity", Some(S::Double(f64::INFINITY))),
                (T::Double, "1e999", None),
                (T::Double, "1e-400", None),
                (T::Double, "null", None),
            ];
            for (st, text, want) in cases {
                let quoted = format!("\"{text}\"");
                let scalars = [
                    text.to_string(),
                    format!("value={text}"),
                    format!("{{\"value\":{text}}}"),
                    format!("{{\"value\":{quoted}}}"),
                ];
                for arg in &scalars {
                    let got = put(FieldDesc::Scalar(st), &[arg]).ok();
                    assert_eq!(got, want.clone().map(PvField::Scalar), "{arg} into {st:?}");
                }
                let arrays = [
                    vec!["1".to_string(), text.to_string()],
                    vec![format!("[{text}]")],
                    vec![format!("value=[ {quoted}, ]")],
                    vec![format!("['{text}']")],
                    vec![format!("[/* one */ {text}]")],
                    vec![format!("{{\"value\":[{text}]}}")],
                ];
                for args in &arrays {
                    let args: Vec<&str> = args.iter().map(String::as_str).collect();
                    let got = put(FieldDesc::ScalarArray(st), &args).ok();
                    let want = want.clone().map(|v| PvField::ScalarArray(vec![v]));
                    assert_eq!(got, want, "{args:?} into {st:?}[]");
                }
            }
        }

        /// `jtree_string` (`parseinto.cpp:166-174`) puts the bytes yajl
        /// decodes, so `\xHH` is one.
        #[test]
        fn a_hex_escape_in_json_is_one_byte() {
            let bytes = || ScalarValue::String(b"\xb0C"[..].into());
            assert_eq!(
                put(
                    FieldDesc::Scalar(ScalarType::String),
                    &[r#"{"value":"\xb0C"}"#]
                )
                .unwrap(),
                PvField::Scalar(bytes())
            );
            assert_eq!(
                put(
                    FieldDesc::ScalarArray(ScalarType::String),
                    &[r#"["\xb0C"]"#]
                )
                .unwrap(),
                PvField::ScalarArray(vec![bytes()])
            );
        }

        /// A JSON number goes into a string as pvxs prints it, if that is the
        /// same number.
        #[test]
        fn a_json_number_into_a_string_stays_the_number() {
            for (json, text) in [
                ("1e10", "1e+10"),
                ("2.50", "2.5"),
                ("-0", "0"),
                ("NaN", "nan"),
                ("true", "true"),
                ("1.23456789", "1.23456789"),
                ("18446744073709551615", "18446744073709551615"),
                ("1e-400", "1e-400"),
            ] {
                let arg = format!("{{\"value\":{json}}}");
                assert_eq!(
                    put(FieldDesc::Scalar(ScalarType::String), &[&arg]).unwrap(),
                    PvField::Scalar(ScalarValue::String(text.into())),
                    "{json}"
                );
            }
        }

        /// A union takes a value into the first member pvxs converts it into
        /// that holds it, and only then into one that takes another type's
        /// spelling, in JSON and bare.
        #[test]
        fn a_union_member_is_one_that_holds_the_value() {
            use ScalarType as T;
            use ScalarValue as S;
            let union = |members: &[FieldDesc]| FieldDesc::Union {
                struct_id: String::new(),
                variants: ('a'..)
                    .zip(members)
                    .map(|(n, m)| (n.to_string(), m.clone()))
                    .collect(),
            };
            let pair = |a, b| union(&[FieldDesc::Scalar(a), FieldDesc::Scalar(b)]);
            let cases = [
                (T::Boolean, T::Int, r#"{"value":1}"#, 0, S::Boolean(true)),
                (T::Boolean, T::Int, r#"{"value":1.0}"#, 1, S::Int(1)),
                (T::Boolean, T::Int, r#"{"value":"1"}"#, 1, S::Int(1)),
                (T::Boolean, T::Int, "1", 1, S::Int(1)),
                (T::Boolean, T::Byte, "300", -1, S::Int(0)),
                (T::Int, T::Boolean, r#"{"value":true}"#, 0, S::Int(1)),
                (T::Int, T::Boolean, "true", 1, S::Boolean(true)),
                (T::Int, T::Double, "1.0", 1, S::Double(1.0)),
                (T::Int, T::Double, r#"{"value":1.5}"#, 1, S::Double(1.5)),
                (T::Short, T::Double, "40000", 1, S::Double(40000.0)),
                (
                    T::Short,
                    T::Double,
                    r#"{"value":40000}"#,
                    1,
                    S::Double(40000.0),
                ),
                (T::Short, T::Byte, "1.0", 0, S::Short(1)),
            ];
            for (a, b, arg, selector, want) in cases {
                let got = put(pair(a, b), &[arg]);
                if selector < 0 {
                    got.unwrap_err();
                    continue;
                }
                assert_eq!(
                    got.unwrap(),
                    PvField::Union {
                        selector,
                        variant_name: ["a", "b"][selector as usize].to_string(),
                        value: Box::new(PvField::Scalar(want)),
                    },
                    "{arg} into {a:?}, {b:?}"
                );
            }
            let any = union(&[FieldDesc::Variant]);
            let PvField::Union { selector: 0, .. } = put(any, &["text"]).unwrap() else {
                panic!("a string goes into an `any` member")
            };
        }

        /// A number goes past a member that rounds or wraps it to one that
        /// holds it exactly, in JSON and bare. One that none holds goes as
        /// pvxs converts it, and a string or an `any` is no number.
        #[test]
        fn a_union_member_that_holds_the_number_goes_before_one_that_rounds_it() {
            use ScalarType as T;
            use ScalarValue as S;
            let scalars = |types: &[T]| types.iter().map(|t| FieldDesc::Scalar(*t)).collect();
            let past_53: f64 = 9007199254740992.0;
            let past_24: f32 = 16777216.0;
            let cases: [(Vec<FieldDesc>, &str, i32, S); 17] = [
                (
                    scalars(&[T::Double, T::Long]),
                    "9007199254740992",
                    0,
                    S::Double(past_53),
                ),
                (
                    scalars(&[T::Double, T::Long]),
                    "9007199254740993",
                    1,
                    S::Long((1 << 53) + 1),
                ),
                (
                    scalars(&[T::Double, T::Long]),
                    "-9007199254740993",
                    1,
                    S::Long(-(1 << 53) - 1),
                ),
                (
                    scalars(&[T::Byte, T::Float, T::ULong]),
                    "18446744073709551615",
                    2,
                    S::ULong(u64::MAX),
                ),
                (scalars(&[T::UByte, T::Short]), "-1", 1, S::Short(-1)),
                (scalars(&[T::UByte, T::Float]), "-1", 1, S::Float(-1.0)),
                (scalars(&[T::UByte]), "-1", 0, S::UByte(255)),
                (
                    scalars(&[T::Float, T::Double]),
                    "16777217",
                    1,
                    S::Double(16777217.0),
                ),
                (
                    scalars(&[T::Float, T::Double]),
                    "16777216.5",
                    1,
                    S::Double(16777216.5),
                ),
                (scalars(&[T::Float, T::Double]), "0.1", 0, S::Float(0.1)),
                (
                    scalars(&[T::Float, T::Double]),
                    "9007199254740993",
                    0,
                    S::Float(past_53 as f32),
                ),
                (
                    scalars(&[T::Float, T::String]),
                    "16777217",
                    0,
                    S::Float(past_24),
                ),
                (
                    vec![FieldDesc::Scalar(T::Float), FieldDesc::Variant],
                    "16777217",
                    0,
                    S::Float(past_24),
                ),
                (
                    scalars(&[T::Float, T::String, T::Double]),
                    "16777217",
                    2,
                    S::Double(16777217.0),
                ),
                (
                    scalars(&[T::String, T::Long]),
                    "5",
                    0,
                    S::String("5".into()),
                ),
                (scalars(&[T::Double, T::Long]), "010", 0, S::Double(10.0)),
                (scalars(&[T::Long, T::Double]), "010", 0, S::Long(8)),
            ];
            for (members, number, selector, want) in cases {
                let names = ["a", "b", "c"].map(String::from);
                let desc = FieldDesc::Union {
                    struct_id: String::new(),
                    variants: names.iter().cloned().zip(members).collect(),
                };
                // JSON has no number that starts with 0.
                let quote = if number == "010" { "\"" } else { "" };
                for arg in [number, &format!("{{\"value\":{quote}{number}{quote}}}")] {
                    assert_eq!(
                        put(desc.clone(), &[arg]).unwrap(),
                        PvField::Union {
                            selector,
                            variant_name: names[selector as usize].clone(),
                            value: Box::new(PvField::Scalar(want.clone())),
                        },
                        "{arg} into {desc}"
                    );
                }
            }
        }

        /// A bare text into an array of unions or structures is held or
        /// refused by the member that takes it.
        #[test]
        fn a_bare_text_is_not_cut_into_a_compound_array() {
            let byte = || vec![("x".to_string(), FieldDesc::Scalar(ScalarType::Byte))];
            let unions = FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: byte(),
            };
            let structs = FieldDesc::StructureArray {
                struct_id: String::new(),
                fields: byte().into(),
            };
            for desc in [unions, structs] {
                put(desc.clone(), &["1; 300"]).unwrap_err();
                let len = match put(desc, &["1; 2.0"]).unwrap() {
                    PvField::UnionArray(items) => items.len(),
                    PvField::StructureArray(items) => items.len(),
                    other => panic!("{other:?}"),
                };
                assert_eq!(len, 2);
            }
        }

        /// A repeated JSON key assigns its field again, in document order,
        /// as pvxs applies each pair it keeps (`json.cpp:33`, `:377-383`): a
        /// union ends on the last key's member, a structure takes both
        /// objects, and a scalar goes into the member the earlier key
        /// selected. An `any[]` element with a repeated key has no type.
        #[test]
        fn a_repeated_json_key_assigns_its_field_again() {
            use ScalarValue as S;
            let int = || FieldDesc::Scalar(ScalarType::Int);
            let desc = FieldDesc::Structure {
                struct_id: "top".to_string(),
                fields: vec![
                    (
                        "value".to_string(),
                        FieldDesc::Union {
                            struct_id: String::new(),
                            variants: vec![("a".to_string(), int()), ("b".to_string(), int())],
                        },
                    ),
                    (
                        "s".to_string(),
                        FieldDesc::Structure {
                            struct_id: "xy".to_string(),
                            fields: vec![("x".to_string(), int()), ("y".to_string(), int())].into(),
                        },
                    ),
                    ("v".to_string(), int()),
                    ("anys".to_string(), FieldDesc::VariantArray),
                ]
                .into(),
            };
            let sent = |tok: &str| {
                let (v, changed) = build_put_from_args(&desc, &t(&[tok]), None).unwrap();
                let PvField::Structure(s) = v else {
                    panic!("{v:?}")
                };
                (s, changed.iter().collect::<Vec<_>>())
            };
            let held = |s: &PvStructure| match s.get_field("value") {
                Some(PvField::Union {
                    selector, value, ..
                }) => (*selector, (**value).clone()),
                other => panic!("{other:?}"),
            };
            let (s, _) = sent("value={a:1,b:2,a:3}");
            assert_eq!(held(&s), (0, PvField::Scalar(S::Int(3))));
            let (s, _) = sent(r#"{"value":{"b":1},"value":5}"#);
            assert_eq!(held(&s), (1, PvField::Scalar(S::Int(5))));
            let (s, changed) = sent(r#"{"s":{"x":1},"s":{"y":2},"v":1,"v":2}"#);
            let mut xy = PvStructure::new("xy");
            xy.fields
                .push(("x".to_string(), PvField::Scalar(S::Int(1))));
            xy.fields
                .push(("y".to_string(), PvField::Scalar(S::Int(2))));
            assert_eq!(s.get_field("s"), Some(&PvField::Structure(xy)));
            assert_eq!(s.get_field("v"), Some(&PvField::Scalar(S::Int(2))));
            assert_eq!(changed, [3, 4, 5]);
            build_put_from_args(&desc, &t(&[r#"anys=[{"a":1,"a":"x"}]"#]), None).unwrap_err();
        }

        /// The lone `[...]` token is JSON, not a comma list: `"a,b"` is one
        /// element, with or without a `.value` member to hold it.
        #[test]
        fn a_bracket_token_is_parsed_as_json() {
            let tok = t(&[r#"["a,b","c"]"#]);
            let v = build_put_value_from_tokens(&nt_string_array(), &tok).unwrap();
            assert_eq!(string_array(&v), ["a,b", "c"]);
            let bare = FieldDesc::ScalarArray(ScalarType::String);
            let v = build_put_value_from_tokens(&bare, &tok).unwrap();
            assert_eq!(
                v,
                PvField::ScalarArray(vec![
                    ScalarValue::String("a,b".into()),
                    ScalarValue::String("c".into()),
                ])
            );
        }

        /// yajl lexes `NaN` and `Infinity` as doubles (`yajl_lex.c:673-693`),
        /// so a JSON array carries them whole, on both input routes; a
        /// bareword is no JSON value (`yajl_lex.c:740-744`).
        #[test]
        fn a_bracket_token_keeps_non_finite_doubles() {
            let all = |v: &[f64]| {
                assert_eq!(v.len(), 4, "{v:?}");
                assert_eq!(v[0], 1.0);
                assert!(v[1].is_nan());
                assert_eq!(v[2], f64::INFINITY);
                assert_eq!(v[3], f64::NEG_INFINITY);
            };
            let text = "[1,NaN,Infinity,-Infinity]";
            let v = build_put_value_from_tokens(&nt_scalar_array(), &t(&[text])).unwrap();
            all(&value_array(&v));
            let (v, _) = build_put_from_args(&nt_scalar_array(), &t(&[text]), None).unwrap();
            all(&value_array(&v));
            let pair = format!("value={text}");
            let (v, _) = build_put_from_args(&nt_scalar_array(), &t(&[&pair]), None).unwrap();
            all(&value_array(&v));
            build_put_value_from_tokens(&nt_string_array(), &t(&["[a,b]"])).unwrap_err();
        }

        /// A numeric element is one token too: `1,2` and an empty token do
        /// not parse, as C's `epicsParseDouble` refuses them; spaces around
        /// a number are skipped as it skips them.
        #[test]
        fn a_numeric_token_is_one_element() {
            build_put_value_from_tokens(&nt_scalar_array(), &t(&["2", "1,2", "3"])).unwrap_err();
            build_put_value_from_tokens(&nt_scalar_array(), &t(&["1", ""])).unwrap_err();
            let v =
                build_put_value_from_tokens(&nt_scalar_array(), &t(&["2", " 1", "2 "])).unwrap();
            assert_eq!(value_array(&v), vec![1.0, 2.0]);
        }

        /// A scalar `.value` takes exactly one token; more than one is
        /// rejected ("Can't assign multiple values to scalar").
        #[test]
        fn scalar_rejects_multiple_tokens() {
            assert!(build_put_value_from_tokens(&nt_scalar(), &t(&["1.0"])).is_ok());
            let err = build_put_value_from_tokens(&nt_scalar(), &t(&["1.0", "2.0"])).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("multiple values to scalar")),
                "got: {err:?}"
            );
        }

        /// A plain value assigns only into a leaf-shaped `.value`: a
        /// structured `.value`, or a structure with none, refuses the CLI
        /// tokens and the programmatic text alike, as pvxs `copyIn`
        /// (`data.cpp:765`) and pvput.cpp:205-206 do, rather than sending
        /// that structure's other members at their defaults.
        #[test]
        fn a_plain_value_into_a_structure_is_refused() {
            let int = || FieldDesc::Scalar(ScalarType::Int);
            let structured = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::Structure {
                        struct_id: String::new(),
                        fields: vec![("value".to_string(), int()), ("b".to_string(), int())].into(),
                    },
                )]
                .into(),
            };
            let no_value = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("b".to_string(), int())].into(),
            };
            let tokens = [b"1".as_slice()];
            for intro in [&structured, &no_value] {
                for value in [PlainValue::Tokens(&tokens), PlainValue::Text("1")] {
                    let err = build_put_value_mode(intro, value, None).unwrap_err();
                    assert!(
                        matches!(err, PvaError::InvalidValue(ref m) if m.starts_with("Unable to assign struct")),
                        "got: {err:?}"
                    );
                }
            }
        }
    }

    /// Deferred CLI PUT-token classification (`build_put_from_args`):
    /// the field-vs-bare decision is made against the server prototype,
    /// NOT guessed at parse time. pvAccessCPP `pvtoolsSrc/pvput.cpp:109-235`.
    mod put_from_args {
        use super::*;
        use crate::pvdata::ScalarType;

        /// NTScalar with a typed `.value` plus an `alarm.severity` field,
        /// so `alarm.severity=2` resolves to a real field while an
        /// unknown name does not.
        fn nt(value_type: ScalarType) -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".to_string(),
                fields: vec![
                    ("value".to_string(), FieldDesc::Scalar(value_type)),
                    (
                        "alarm".to_string(),
                        FieldDesc::Structure {
                            struct_id: "alarm_t".to_string(),
                            fields: vec![
                                ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                                ("status".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ]
                            .into(),
                        },
                    ),
                ]
                .into(),
            }
        }
        fn t(args: &[&str]) -> Vec<String> {
            args.iter().map(|s| s.to_string()).collect()
        }
        fn scalar_at<'a>(v: &'a PvField, path: &[&str]) -> &'a ScalarValue {
            let mut cur = v;
            for seg in path {
                match cur {
                    PvField::Structure(s) => {
                        cur = &s.fields.iter().find(|(n, _)| n == seg).unwrap().1;
                    }
                    other => panic!("expected structure at {seg}, got {other:?}"),
                }
            }
            match cur {
                PvField::Scalar(sv) => sv,
                other => panic!("expected scalar at {path:?}, got {other:?}"),
            }
        }

        /// A bare token (no `=`) writes `.value` and marks only the
        /// value bit (pvput.cpp:155-169).
        #[test]
        fn bare_token_targets_value() {
            let intro = nt(ScalarType::Double);
            let (value, changed) = build_put_from_args(&intro, &t(&["42"]), None).unwrap();
            assert_eq!(scalar_at(&value, &["value"]), &ScalarValue::Double(42.0));
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
            assert!(!changed.get(intro.bit_for_path("alarm.severity").unwrap()));
        }

        /// A token that is not UTF-8 lands in a string byte for byte, bare,
        /// after an `=` or as an array element, and names an enum choice by
        /// its bytes; a number and JSON refuse it.
        #[test]
        fn a_token_that_is_not_utf8_keeps_its_bytes() {
            let string = |b: &[u8]| ScalarValue::String(b.into());
            let text = nt(ScalarType::String);
            for tok in [&b"a\xe9 b"[..], b"\xe9=b"] {
                let (value, _) = build_put_from_args(&text, &[tok], None).unwrap();
                assert_eq!(scalar_at(&value, &["value"]), &string(tok));
            }
            let (value, _) = build_put_from_args(&text, &[b"value=\xe9"], None).unwrap();
            assert_eq!(scalar_at(&value, &["value"]), &string(b"\xe9"));

            let of = |value: FieldDesc| FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("value".to_string(), value)].into(),
            };
            let put = |desc: &FieldDesc, tokens: &[&[u8]], previous: Option<&PvField>| {
                let (value, _) = build_put_from_args(desc, tokens, previous)?;
                Ok::<_, PvaError>(value_at_path(&value, &["value"]).unwrap())
            };
            let strings = of(FieldDesc::ScalarArray(ScalarType::String));
            assert_eq!(
                put(&strings, &[b"2", b"\xe9", b"b"], None).unwrap(),
                PvField::ScalarArray(vec![string(b"\xe9"), string(b"b")])
            );
            let any = put(&of(FieldDesc::Variant), &[b"\xe9"], None).unwrap();
            assert!(
                matches!(&any, PvField::Variant(v) if v.value == PvField::Scalar(string(b"\xe9"))),
                "{any:?}"
            );

            let number = of(FieldDesc::Scalar(ScalarType::Double));
            for (desc, token) in [(&number, &b"1\xe9"[..]), (&strings, b"[\"\xe9\"]")] {
                let refused = put(desc, &[token], None).unwrap_err();
                assert!(matches!(refused, PvaError::InvalidValue(_)), "{refused:?}");
            }

            let menu = of(FieldDesc::Structure {
                struct_id: "enum_t".to_string(),
                fields: vec![
                    ("index".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                    (
                        "choices".to_string(),
                        FieldDesc::ScalarArray(ScalarType::String),
                    ),
                ]
                .into(),
            });
            let mut previous = delta_root(&menu);
            let choices = PvField::ScalarArray(vec![string(b"\xe8"), string(b"\xe9")]);
            let (at, _) = put_target(&menu, &["value", "choices"]).unwrap();
            assign_at_bit(&mut previous, &menu, at, |_| Ok(Some(choices))).unwrap();
            let (value, _) = build_put_from_args(&menu, &[b"\xe9"], Some(&previous)).unwrap();
            assert_eq!(scalar_at(&value, &["value", "index"]), &ScalarValue::Int(1));
        }

        /// pvxs `put.cpp:135` parses the text with `parseTo` at base 0.
        #[test]
        fn bare_token_parses_as_pvxs_put_does() {
            for (tok, want) in [("010", 8), ("0x10", 16), (" 5", 5)] {
                let intro = nt(ScalarType::Int);
                let (value, _) = build_put_from_args(&intro, &t(&[tok]), None).unwrap();
                assert_eq!(
                    scalar_at(&value, &["value"]),
                    &ScalarValue::Int(want),
                    "{tok:?}"
                );
            }
        }

        /// THE PVA-08 case: `a=b` where `a` is not a field and `.value`
        /// is a string scalar is a bare string value, not a field
        /// assignment — `pvput STR:PV a=b` writes the literal `"a=b"`
        /// (pvput.cpp:123-130).
        #[test]
        fn equals_token_on_string_value_is_bare_string() {
            let intro = nt(ScalarType::String);
            let (value, changed) = build_put_from_args(&intro, &t(&["a=b"]), None).unwrap();
            assert_eq!(
                scalar_at(&value, &["value"]),
                &ScalarValue::String("a=b".into())
            );
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// `field=value` whose field resolves in the prototype is a real
        /// assignment, marking only that field's bit (pvput.cpp:116-121).
        #[test]
        fn existing_field_is_assignment() {
            let intro = nt(ScalarType::Double);
            let (value, changed) =
                build_put_from_args(&intro, &t(&["alarm.severity=2"]), None).unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(2)
            );
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// An unknown field on a NON-string `.value` is warned-and-ignored,
        /// not a hard error mid-classification; with nothing left it is
        /// "No valid value(s)" (pvput.cpp:131-134,141-143).
        #[test]
        fn unknown_field_on_nonstring_value_is_ignored() {
            let intro = nt(ScalarType::Double);
            let err = build_put_from_args(&intro, &t(&["nope=1"]), None).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("No valid value")),
                "got: {err:?}"
            );
        }

        /// Genuine bare values and genuine field pairs cannot mix
        /// (pvput.cpp:139-140) — but this is decided AFTER prototype-aware
        /// classification, not by the mere presence of `=`.
        #[test]
        fn mix_bare_and_field_pair_is_rejected() {
            let intro = nt(ScalarType::Double);
            let err =
                build_put_from_args(&intro, &t(&["42", "alarm.severity=2"]), None).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("Can't mix")),
                "got: {err:?}"
            );
        }

        /// Multiple field pairs each mark their own bit in one delta.
        #[test]
        fn multiple_field_pairs_each_marked() {
            let intro = nt(ScalarType::Double);
            let (value, changed) =
                build_put_from_args(&intro, &t(&["alarm.severity=2", "alarm.status=1"]), None)
                    .unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(2)
            );
            assert_eq!(
                scalar_at(&value, &["alarm", "status"]),
                &ScalarValue::Int(1)
            );
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
            assert!(changed.get(intro.bit_for_path("alarm.status").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// A quoted value goes to the first scalar member of a union that holds
        /// it, and an array member is passed over, as C pvput answered.
        #[test]
        fn a_quoted_number_goes_to_the_union_member_that_holds_it() {
            use ScalarType::{Boolean, Double, Short, String as Text, UShort};
            use ScalarValue as V;
            let member = |st| FieldDesc::Scalar(st);
            let words = FieldDesc::ScalarArray(ScalarType::Int);
            let cases = [
                (
                    vec![member(Short), member(Text)],
                    "7",
                    Some((0, V::Short(7))),
                ),
                (
                    vec![member(Short), member(Text)],
                    "40000",
                    Some((1, V::String("40000".into()))),
                ),
                (
                    vec![member(Short), member(Double)],
                    "40000",
                    Some((1, V::Double(40000.0))),
                ),
                (vec![words, member(Short)], "7", Some((1, V::Short(7)))),
                (vec![member(Short)], "40000", None),
                (vec![member(UShort), member(Boolean)], "5000000000", None),
            ];
            for (members, text, want) in cases {
                let variants = (0..)
                    .zip(members)
                    .map(|(i, m)| (format!("m{i}"), m))
                    .collect();
                let intro = FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![(
                        "value".to_string(),
                        FieldDesc::Union {
                            struct_id: String::new(),
                            variants,
                        },
                    )]
                    .into(),
                };
                let put =
                    build_put_from_args(&intro, &t(&[&format!("{{\"value\":\"{text}\"}}")]), None);
                let got = put.ok().map(|(v, _)| match v {
                    PvField::Structure(s) => s.fields[0].1.clone(),
                    other => panic!("expected a structure, got {other:?}"),
                });
                let want = want.map(|(selector, v)| PvField::Union {
                    selector,
                    variant_name: format!("m{selector}"),
                    value: Box::new(PvField::Scalar(v)),
                });
                assert_eq!(got, want, "{text}");
            }
        }

        /// Every integer type at its limits and one past them, in every form
        /// pvput reads as text, as C pvput answered. An unsigned type takes a
        /// negative whose magnitude it can hold, and wraps it.
        #[test]
        fn an_integer_the_type_cannot_hold_is_refused() {
            use ScalarValue as V;
            type Limits = (ScalarType, i128, i128, fn(i128) -> ScalarValue);
            let types: [Limits; 8] = [
                (ScalarType::Byte, i8::MIN.into(), i8::MAX.into(), |v| {
                    V::Byte(v as i8)
                }),
                (ScalarType::Short, i16::MIN.into(), i16::MAX.into(), |v| {
                    V::Short(v as i16)
                }),
                (ScalarType::Int, i32::MIN.into(), i32::MAX.into(), |v| {
                    V::Int(v as i32)
                }),
                (ScalarType::Long, i64::MIN.into(), i64::MAX.into(), |v| {
                    V::Long(v as i64)
                }),
                (ScalarType::UByte, 0, u8::MAX.into(), |v| V::UByte(v as u8)),
                (ScalarType::UShort, 0, u16::MAX.into(), |v| {
                    V::UShort(v as u16)
                }),
                (ScalarType::UInt, 0, u32::MAX.into(), |v| V::UInt(v as u32)),
                (ScalarType::ULong, 0, u64::MAX.into(), |v| {
                    V::ULong(v as u64)
                }),
            ];
            let put = |field: FieldDesc, args: &[String]| {
                let intro = FieldDesc::Structure {
                    struct_id: String::new(),
                    fields: vec![("value".to_string(), field)].into(),
                };
                build_put_from_args(&intro, args, None)
                    .map(|(v, _)| match v {
                        PvField::Structure(s) => s.fields[0].1.clone(),
                        other => panic!("expected a structure, got {other:?}"),
                    })
                    .map_err(|e| e.to_string())
            };
            for (st, min, max, value) in types {
                let lowest = if min == 0 { -max } else { min };
                for v in [lowest - 1, lowest, -1, 0, 1, max, max + 1] {
                    let answer = |ok: PvField, element: &str| match v {
                        v if v < lowest || v > max => Err(format!(
                            "invalid value: {element}parseToPOD: Too large to represent"
                        )),
                        _ => Ok(ok),
                    };
                    let scalar = PvField::Scalar(value(v));
                    for arg in [
                        format!("{v}"),
                        format!("value={v}"),
                        format!("{{\"value\":\"{v}\"}}"),
                    ] {
                        assert_eq!(
                            put(FieldDesc::Scalar(st), &t(&[&arg])),
                            answer(scalar.clone(), ""),
                            "{st:?} {arg}"
                        );
                    }
                    let v = v.to_string();
                    let array = PvField::ScalarArray(vec![value(1), value(v.parse().unwrap())]);
                    let element = "failed to parse element at index 1: ";
                    for args in [
                        t(&["2", "1", &v]),
                        t(&[&format!("[1,{v}]")]),
                        t(&[&format!("[\"1\",\"{v}\"]")]),
                        t(&[&format!("value=[1,{v}]")]),
                    ] {
                        assert_eq!(
                            put(FieldDesc::ScalarArray(st), &args),
                            answer(array.clone(), element),
                            "{st:?}[] {args:?}"
                        );
                    }
                }
            }
        }
    }

    /// JSON value parsing for the CLI PUT classifier (`build_put_from_args`):
    /// a lone `{...}` is JSON top mode, a lone `[...]` is the `value=[...]`
    /// shorthand, and a `field={...}`/`field=[...]` pair lowers JSON into
    /// that field — each marking only the assigned leaves
    /// (pvAccessCPP `pvput.cpp:144-244`, pvData `parseJSON`/`jarray`).
    mod put_json_values {
        use super::*;
        use crate::pvdata::ScalarType;

        /// `{ value: <T>, alarm: { severity: int, status: int } }`.
        fn nt(value_type: ScalarType) -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".to_string(),
                fields: vec![
                    ("value".to_string(), FieldDesc::Scalar(value_type)),
                    (
                        "alarm".to_string(),
                        FieldDesc::Structure {
                            struct_id: "alarm_t".to_string(),
                            fields: vec![
                                ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                                ("status".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ]
                            .into(),
                        },
                    ),
                ]
                .into(),
            }
        }
        /// `{ value: <T>[], alarm: { severity: int, status: int } }`.
        fn nt_array(elem: ScalarType) -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".to_string(),
                fields: vec![
                    ("value".to_string(), FieldDesc::ScalarArray(elem)),
                    (
                        "alarm".to_string(),
                        FieldDesc::Structure {
                            struct_id: "alarm_t".to_string(),
                            fields: vec![
                                ("severity".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                                ("status".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                            ]
                            .into(),
                        },
                    ),
                ]
                .into(),
            }
        }
        fn t(args: &[&str]) -> Vec<String> {
            args.iter().map(|s| s.to_string()).collect()
        }
        fn scalar_at<'a>(v: &'a PvField, path: &[&str]) -> &'a ScalarValue {
            let mut cur = v;
            for seg in path {
                match cur {
                    PvField::Structure(s) => {
                        cur = &s.fields.iter().find(|(n, _)| n == seg).unwrap().1;
                    }
                    other => panic!("expected structure at {seg}, got {other:?}"),
                }
            }
            match cur {
                PvField::Scalar(sv) => sv,
                other => panic!("expected scalar at {path:?}, got {other:?}"),
            }
        }
        fn array_at<'a>(v: &'a PvField, name: &str) -> &'a [ScalarValue] {
            match v {
                PvField::Structure(s) => {
                    match &s.fields.iter().find(|(n, _)| n == name).unwrap().1 {
                        PvField::ScalarArray(items) => items,
                        other => panic!("expected ScalarArray at {name}, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }

        /// JSON top mode (`pvput.cpp:150-153`): a lone `{...}` parses into the
        /// root, assigning each named leaf and marking ONLY those leaves — an
        /// unmentioned sibling (`alarm.status`) stays unmarked so the server
        /// keeps its current value.
        #[test]
        fn json_top_mode_marks_only_named_leaves() {
            let intro = nt(ScalarType::Double);
            let (value, changed) = build_put_from_args(
                &intro,
                &t(&[r#"{"value":42,"alarm":{"severity":2}}"#]),
                None,
            )
            .unwrap();
            assert_eq!(scalar_at(&value, &["value"]), &ScalarValue::Double(42.0));
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(2)
            );
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
            // The unmentioned sibling is NOT marked.
            assert!(!changed.get(intro.bit_for_path("alarm.status").unwrap()));
            // The container bit is not blanket-marked either.
            assert!(!changed.get(intro.bit_for_path("alarm").unwrap()));
        }

        /// Field-mode JSON object (`pvput.cpp:231-233`): `alarm={...}` lowers
        /// the object into the `alarm` sub-structure, marking each assigned
        /// leaf — `value` and `alarm.status` stay unmarked.
        #[test]
        fn json_field_object_marks_assigned_leaves() {
            let intro = nt(ScalarType::Double);
            let (value, changed) =
                build_put_from_args(&intro, &t(&[r#"alarm={"severity":3}"#]), None).unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(3)
            );
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
            assert!(!changed.get(intro.bit_for_path("alarm.status").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// A JSON object parses into the field as the earlier pairs left it
        /// (`pvput.cpp:231-233`, `parseJSON(strm, fld, ...)`), so a member it
        /// does not name keeps the value an earlier pair gave it.
        #[test]
        fn json_object_keeps_a_member_an_earlier_pair_set() {
            let intro = nt(ScalarType::Double);
            let (value, changed) = build_put_from_args(
                &intro,
                &t(&["alarm.status=3", r#"alarm={"severity":1}"#]),
                None,
            )
            .unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "status"]),
                &ScalarValue::Int(3)
            );
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(1)
            );
            assert!(changed.get(intro.bit_for_path("alarm.status").unwrap()));
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
        }

        /// A structure-array element is a new structure, not one parsed
        /// into (pvData `createPVStructure`, parseinto.cpp:189): a member
        /// its JSON leaves out goes out at its default.
        #[test]
        fn json_structure_array_element_sends_unnamed_members_at_default() {
            use crate::pvdata::encode::encode_pv_field_with_bitset;
            let int = |i| PvField::Scalar(ScalarValue::Int(i));
            let elem = [
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
            ];
            let intro = FieldDesc::Structure {
                struct_id: "top_t".to_string(),
                fields: vec![(
                    "value".to_string(),
                    FieldDesc::StructureArray {
                        struct_id: "elem_t".to_string(),
                        fields: elem.to_vec().into(),
                    },
                )]
                .into(),
            };
            let (value, changed) =
                build_put_from_args(&intro, &t(&[r#"value=[{"a":1}]"#]), None).unwrap();
            let mut whole = PvStructure::new("elem_t");
            whole
                .fields
                .extend([("a".into(), int(1)), ("b".into(), int(0))]);
            let mut expected = PvStructure::new("top_t");
            expected
                .fields
                .push(("value".into(), PvField::StructureArray(vec![Some(whole)])));
            let wire = |v: &PvField| {
                let mut out = Vec::new();
                encode_pv_field_with_bitset(v, &intro, &changed, 0, ByteOrder::Little, &mut out)
                    .unwrap();
                out
            };
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
            assert_eq!(wire(&value), wire(&PvField::Structure(expected)));
        }

        /// Field-mode JSON array (`pvput.cpp:219-229`, jarray → scalarArray):
        /// `value=[...]` writes the typed array and marks the value bit.
        #[test]
        fn json_field_array_writes_scalar_array() {
            let intro = nt_array(ScalarType::Double);
            let (value, changed) =
                build_put_from_args(&intro, &t(&["value=[1.0,2.0,3.0]"]), None).unwrap();
            let got: Vec<f64> = array_at(&value, "value")
                .iter()
                .map(|sv| match sv {
                    ScalarValue::Double(d) => *d,
                    other => panic!("expected Double, got {other:?}"),
                })
                .collect();
            assert_eq!(got, vec![1.0, 2.0, 3.0]);
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// A lone `[...]` is the `value=[...]` shorthand (`pvput.cpp:144-148`)
        /// — routed through the JSON-array field path, not the legacy
        /// length-then-element list.
        #[test]
        fn lone_bracket_is_value_shorthand() {
            let intro = nt_array(ScalarType::Int);
            let (value, changed) = build_put_from_args(&intro, &t(&["[10,20,30]"]), None).unwrap();
            let got: Vec<i32> = array_at(&value, "value")
                .iter()
                .map(|sv| match sv {
                    ScalarValue::Int(i) => *i,
                    other => panic!("expected Int, got {other:?}"),
                })
                .collect();
            assert_eq!(got, vec![10, 20, 30]);
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// An unknown JSON key is a hard error, like pvData `getSubFieldT`
        /// (`parseinto.cpp:212`) — silently dropping it would lose a value
        /// the user asked to write.
        #[test]
        fn json_unknown_key_is_error() {
            let intro = nt(ScalarType::Double);
            let err = build_put_from_args(&intro, &t(&[r#"{"nope":1}"#]), None).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("not present")),
                "got: {err:?}"
            );
        }

        /// JSON string coercion into a numeric leaf matches pvData
        /// `putFrom` (`parseinto.cpp:60-66`): `"7"` lands in an int field.
        #[test]
        fn json_string_coerces_into_numeric_field() {
            let intro = nt(ScalarType::Double);
            let (value, changed) =
                build_put_from_args(&intro, &t(&[r#"alarm={"severity":"7"}"#]), None).unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(7)
            );
            assert!(changed.get(intro.bit_for_path("alarm.severity").unwrap()));
        }

        /// A plain (non-JSON) pair writes only a scalar field: pvput.cpp:233-240
        /// prints "need a scalar field" for any other and leaves it out of the
        /// put, so `value=10,20` does not write the array and `alarm=5` does
        /// not reset the alarm structure to its defaults.
        #[test]
        fn plain_pair_into_a_non_scalar_field_writes_nothing() {
            let intro = nt_array(ScalarType::Int);
            let (_, changed) = build_put_from_args(&intro, &t(&["value=10,20"]), None).unwrap();
            assert!(changed.is_empty());
            let intro = nt(ScalarType::Double);
            let (_, changed) =
                build_put_from_args(&intro, &t(&["alarm=5", "value=1"]), None).unwrap();
            assert!(!changed.get(intro.bit_for_path("alarm").unwrap()));
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// pvput.cpp tests a value's first character, untrimmed, for `[` and
        /// `{` (:144, :150, :222). A bare ` [10,20]` is therefore a plain
        /// array value, whose first token is the dropped length.
        #[test]
        fn a_bare_bracket_after_a_space_is_a_plain_array() {
            let intro = nt_array(ScalarType::Int);
            let (value, changed) = build_put_from_args(&intro, &t(&[" [10,20]"]), None).unwrap();
            assert!(array_at(&value, "value").is_empty());
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
        }

        /// A bare ` {"value":1}` is a plain scalar value, not JSON top mode,
        /// and no double.
        #[test]
        fn a_bare_brace_after_a_space_is_a_plain_scalar() {
            let intro = nt(ScalarType::Double);
            build_put_from_args(&intro, &t(&[r#" {"value":1}"#]), None).unwrap_err();
        }

        /// `value= [10,20]` is a plain pair, which writes no array.
        #[test]
        fn a_pair_bracket_after_a_space_is_a_plain_pair() {
            let intro = nt_array(ScalarType::Int);
            let (_, changed) = build_put_from_args(&intro, &t(&["value= [10,20]"]), None).unwrap();
            assert!(changed.is_empty());
        }

        /// A JSON string lands through `Value::from(std::string)`
        /// (pvxs `json.cpp:375`), so it parses at base 0 too.
        #[test]
        fn json_string_parses_at_base_zero() {
            let intro = nt(ScalarType::Double);
            let (value, _) =
                build_put_from_args(&intro, &t(&[r#"alarm={"severity":" 0x10"}"#]), None).unwrap();
            assert_eq!(
                scalar_at(&value, &["alarm", "severity"]),
                &ScalarValue::Int(16)
            );
        }
    }

    /// NTEnum bare-token PUT (`build_put_from_args` plain value mode):
    /// a bare token writes `value.index` — matched against the current
    /// `value.choices` by label first, then parsed as an integer index —
    /// and marks ONLY `value.index`, so the server keeps its choice menu
    /// (pvAccessCPP `pvput.cpp:180-204`).
    mod put_enum_value {
        use super::*;
        use crate::pvdata::ScalarType;

        /// `{ value: enum_t{ index: int, choices: string[] }, alarm: {...} }`.
        fn nt_enum() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "epics:nt/NTEnum:1.0".to_string(),
                fields: vec![
                    (
                        "value".to_string(),
                        FieldDesc::Structure {
                            struct_id: "enum_t".to_string(),
                            fields: vec![
                                ("index".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                                (
                                    "choices".to_string(),
                                    FieldDesc::ScalarArray(ScalarType::String),
                                ),
                            ]
                            .into(),
                        },
                    ),
                    (
                        "alarm".to_string(),
                        FieldDesc::Structure {
                            struct_id: "alarm_t".to_string(),
                            fields: vec![(
                                "severity".to_string(),
                                FieldDesc::Scalar(ScalarType::Int),
                            )]
                            .into(),
                        },
                    ),
                ]
                .into(),
            }
        }
        /// pvxs `linkBuildPut` (`pvalink_channel.cpp:138-154`): the link's
        /// field drills into `value`, and an `enum_t` there into `index`.
        #[test]
        fn a_typed_put_to_an_enum_lands_on_the_index() {
            let desc = nt_enum();
            assert_eq!(effective_typed_put_path(&desc, ""), "value.index");
            assert_eq!(effective_typed_put_path(&desc, "value"), "value.index");
            assert_eq!(
                effective_typed_put_path(&desc, "alarm.severity"),
                "alarm.severity"
            );
            assert_eq!(effective_typed_put_path(&desc, "nosuch"), "nosuch");
        }

        /// Empty names are passed over where the path is drilled, and refused
        /// where it is the whole path.
        #[test]
        fn a_typed_put_takes_an_empty_name_only_where_it_drills() {
            let desc = nt_enum();
            let index = desc.bit_for_path("value.index").unwrap();
            for path in ["value", "value.", ".value", "."] {
                let ((bit, _), drilled) = typed_put_target(&desc, path).unwrap();
                assert_eq!((bit, drilled.last()), (index, Some(&"index")), "{path}");
            }
            for path in ["value.index.", ".value.index", "value..index", "alarm."] {
                assert!(typed_put_target(&desc, path).is_err(), "{path}");
            }
        }

        /// A get-first snapshot whose `value.choices` are the given labels.
        fn previous_with_choices(choices: &[&str]) -> PvField {
            let mut enum_v = PvStructure::new("enum_t");
            enum_v
                .fields
                .push(("index".to_string(), PvField::Scalar(ScalarValue::Int(0))));
            enum_v.fields.push((
                "choices".to_string(),
                PvField::ScalarArray(
                    choices
                        .iter()
                        .map(|c| ScalarValue::String((*c).into()))
                        .collect(),
                ),
            ));
            let mut root = PvStructure::new("epics:nt/NTEnum:1.0");
            root.fields
                .push(("value".to_string(), PvField::Structure(enum_v)));
            PvField::Structure(root)
        }
        fn t(args: &[&str]) -> Vec<String> {
            args.iter().map(|s| s.to_string()).collect()
        }
        /// `value=1` names the `enum_t` structure, not `value.index`, and
        /// pvput.cpp:233-240 writes no non-scalar field from a plain value, so
        /// nothing is sent where a default `enum_t` would zero the index and
        /// empty the choices.
        #[test]
        fn plain_pair_on_the_enum_structure_writes_nothing() {
            let intro = nt_enum();
            let (_, changed) = build_put_from_args(&intro, &t(&["value=1"]), None).unwrap();
            assert!(changed.is_empty());
        }

        /// A field PUT naming the `enum_t` structure with a scalar is
        /// refused, as pvxs `Value::copyIn` refuses it (`data.cpp:765`),
        /// instead of sending a default `enum_t` that zeroes the index and
        /// empties the choices; `value.index` takes the same scalar.
        #[test]
        fn a_scalar_naming_the_enum_structure_is_refused() {
            let intro = nt_enum();
            let leaves = [
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Int(1))),
                PutLeaf::Typed(PvField::Scalar(ScalarValue::String("Peaks".into()))),
                PutLeaf::Str("1".to_string()),
                PutLeaf::Str("Peaks".to_string()),
            ];
            for leaf in leaves {
                let err = build_field_delta(&intro, &[("value".to_string(), leaf)]).unwrap_err();
                assert!(
                    matches!(err, PvaError::InvalidValue(ref m) if m.starts_with("Unable to assign struct")),
                    "got: {err:?}"
                );
            }
            for leaf in [
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Int(1))),
                PutLeaf::Str("1".to_string()),
            ] {
                let (value, changed) =
                    build_field_delta(&intro, &[("value.index".to_string(), leaf)]).unwrap();
                assert_eq!(index_of(&value), 1);
                assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
                assert!(!changed.get(intro.bit_for_path("value").unwrap()));
            }
        }

        /// The programmatic text put reaches the enum through the plain-value
        /// owner: an index lands on `value.index` alone, and a label, with
        /// no snapshot to match it against, is refused.
        #[test]
        fn a_text_put_to_an_enum_marks_only_the_index() {
            let intro = nt_enum();
            let (value, changed) =
                build_put_value_mode(&intro, PlainValue::Text("1"), None).unwrap();
            assert_eq!(index_of(&value), 1);
            assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value").unwrap()));
            assert!(build_put_value_mode(&intro, PlainValue::Text("Peaks"), None).is_err());
        }

        /// A bare leaf PUT to the whole value meets the same rule: an
        /// NTEnum `value`, or the root of a prototype with no `value`,
        /// refuses it rather than sending that structure's defaults.
        #[test]
        fn a_bare_leaf_value_put_naming_a_structure_is_refused() {
            let one = PvField::Scalar(ScalarValue::Int(1));
            assert!(value_put_delta(&nt_enum(), &one).is_err());
            let no_value = FieldDesc::Structure {
                struct_id: "alarm_t".to_string(),
                fields: vec![("severity".to_string(), FieldDesc::Scalar(ScalarType::Int))].into(),
            };
            assert!(value_put_delta(&no_value, &one).is_err());
        }

        fn index_of(v: &PvField) -> i32 {
            match v {
                PvField::Structure(s) => {
                    let value = &s.fields.iter().find(|(n, _)| n == "value").unwrap().1;
                    match value {
                        PvField::Structure(e) => {
                            match &e.fields.iter().find(|(n, _)| n == "index").unwrap().1 {
                                PvField::Scalar(ScalarValue::Int(i)) => *i,
                                other => panic!("expected Int index, got {other:?}"),
                            }
                        }
                        other => panic!("expected enum_t value, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }

        /// A token equal to a choice label writes that choice's position
        /// (pvput.cpp:190-197) and marks ONLY `value.index` — `value` and
        /// `value.choices` stay unmarked so the menu is preserved.
        #[test]
        fn label_resolves_to_index_marking_only_value_index() {
            let intro = nt_enum();
            let previous = previous_with_choices(&["OFF", "ON", "AUTO"]);
            let (value, changed) =
                build_put_from_args(&intro, &t(&["AUTO"]), Some(&previous)).unwrap();
            assert_eq!(index_of(&value), 2);
            assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
            // The container and the choices array must NOT be marked — else
            // the server would overwrite its menu with an empty array.
            assert!(!changed.get(intro.bit_for_path("value").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value.choices").unwrap()));
        }

        /// The wire decode yields `value.choices` as the canonical typed
        /// array ([`PvField::ScalarArrayTyped`]), not the untyped
        /// [`PvField::ScalarArray`] the other fixtures hand-build. Label
        /// resolution must accept it too — otherwise an enum-by-label put
        /// over the wire (where the get-first snapshot always decodes typed)
        /// silently falls through to the integer fallback and rejects every
        /// real label.
        #[test]
        fn label_resolves_via_typed_choices_array() {
            let intro = nt_enum();
            let mut enum_v = PvStructure::new("enum_t");
            enum_v
                .fields
                .push(("index".to_string(), PvField::Scalar(ScalarValue::Int(0))));
            enum_v.fields.push((
                "choices".to_string(),
                PvField::ScalarArrayTyped(crate::pvdata::TypedScalarArray::String(
                    ["OFF", "ON", "AUTO"]
                        .into_iter()
                        .map(epics_base_rs::types::PvString::from)
                        .collect(),
                )),
            ));
            let mut root = PvStructure::new("epics:nt/NTEnum:1.0");
            root.fields
                .push(("value".to_string(), PvField::Structure(enum_v)));
            let previous = PvField::Structure(root);

            let (value, changed) =
                build_put_from_args(&intro, &t(&["AUTO"]), Some(&previous)).unwrap();
            assert_eq!(
                index_of(&value),
                2,
                "typed-array choices must resolve the label to its position"
            );
            assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value.choices").unwrap()));
        }

        /// A token that is not a choice label is parsed as the integer index
        /// (pvput.cpp:199-202), still marking only `value.index`.
        #[test]
        fn integer_token_falls_back_to_index() {
            let intro = nt_enum();
            let previous = previous_with_choices(&["OFF", "ON", "AUTO"]);
            let (value, changed) =
                build_put_from_args(&intro, &t(&["1"]), Some(&previous)).unwrap();
            assert_eq!(index_of(&value), 1);
            assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
            assert!(!changed.get(intro.bit_for_path("value.choices").unwrap()));
        }

        /// A choice label that happens to be numeric still wins over the
        /// integer fallback (pvput matches the label first): choice `"1"`
        /// at position 0 resolves to index 0, not index 1.
        #[test]
        fn numeric_label_wins_over_integer_parse() {
            let intro = nt_enum();
            let previous = previous_with_choices(&["1", "2"]);
            let (value, _changed) =
                build_put_from_args(&intro, &t(&["1"]), Some(&previous)).unwrap();
            assert_eq!(index_of(&value), 0);
        }

        /// Without a get-first snapshot a label cannot be resolved, so a
        /// non-integer token is a clear error rather than a silent index 0.
        #[test]
        fn label_without_snapshot_is_error() {
            let intro = nt_enum();
            let err = build_put_from_args(&intro, &t(&["AUTO"]), None).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("neither a choice label")),
                "got: {err:?}"
            );
        }

        /// The integer fallback is `putFrom(bare[0])` (pvput.cpp:200), pvData
        /// `parseToPOD` at base 0.
        #[test]
        fn integer_token_parses_at_base_zero() {
            let intro = nt_enum();
            let (value, _) = build_put_from_args(&intro, &t(&["010"]), None).unwrap();
            assert_eq!(index_of(&value), 8);
        }

        /// An integer token still works with no snapshot (the fallback path
        /// needs no choices).
        #[test]
        fn integer_token_without_snapshot_ok() {
            let intro = nt_enum();
            let (value, changed) = build_put_from_args(&intro, &t(&["2"]), None).unwrap();
            assert_eq!(index_of(&value), 2);
            assert!(changed.get(intro.bit_for_path("value.index").unwrap()));
        }

        /// More than one bare token is rejected for an enum
        /// (pvput.cpp:181-183).
        #[test]
        fn multiple_tokens_rejected() {
            let intro = nt_enum();
            let previous = previous_with_choices(&["OFF", "ON"]);
            let err = build_put_from_args(&intro, &t(&["ON", "OFF"]), Some(&previous)).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("multiple values to enum")),
                "got: {err:?}"
            );
        }
    }

    /// Typed multi-field PUT delta (`build_field_delta` with `PutLeaf`):
    /// a typed pvData leaf is assigned as-is, a text leaf is parsed —
    /// the combined sibling-field PUT path used by pvalink OUT links.
    mod field_delta_typed {
        use super::*;
        use crate::pvdata::ScalarType;

        /// `{ value: Double[], gain: Int }` — an array field plus a
        /// scalar sibling, so a combined PUT can carry one typed array
        /// and one parsed scalar.
        fn proto() -> FieldDesc {
            FieldDesc::Structure {
                struct_id: "test:array_plus_scalar".to_string(),
                fields: vec![
                    (
                        "value".to_string(),
                        FieldDesc::ScalarArray(ScalarType::Double),
                    ),
                    ("gain".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ]
                .into(),
            }
        }

        fn array_at<'a>(v: &'a PvField, name: &str) -> &'a [ScalarValue] {
            match v {
                PvField::Structure(s) => {
                    match &s.fields.iter().find(|(n, _)| n == name).unwrap().1 {
                        PvField::ScalarArray(items) => items,
                        other => panic!("expected ScalarArray at {name}, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }
        fn scalar_at<'a>(v: &'a PvField, name: &str) -> &'a ScalarValue {
            match v {
                PvField::Structure(s) => {
                    match &s.fields.iter().find(|(n, _)| n == name).unwrap().1 {
                        PvField::Scalar(sv) => sv,
                        other => panic!("expected Scalar at {name}, got {other:?}"),
                    }
                }
                other => panic!("expected Structure, got {other:?}"),
            }
        }

        /// A typed array leaf is assigned verbatim — its element type and
        /// values survive intact — while a sibling text leaf is parsed.
        /// Stringifying the array would destroy it: `Display` renders it as
        /// `[1, 2, 3]`, which the field parser splits on commas into `"[1"`,
        /// `"2"`, `"3]"`.
        #[test]
        fn typed_array_leaf_assigned_verbatim_with_str_sibling() {
            let intro = proto();
            let arr = PvField::ScalarArray(vec![
                ScalarValue::Double(1.0),
                ScalarValue::Double(2.0),
                ScalarValue::Double(3.0),
            ]);
            let assignments = vec![
                ("value".to_string(), PutLeaf::Typed(arr)),
                ("gain".to_string(), PutLeaf::Str("7".to_string())),
            ];
            let (value, changed) = build_field_delta(&intro, &assignments).unwrap();

            assert_eq!(
                array_at(&value, "value"),
                &[
                    ScalarValue::Double(1.0),
                    ScalarValue::Double(2.0),
                    ScalarValue::Double(3.0),
                ],
                "typed array leaf must reach the delta unchanged, not stringified",
            );
            assert_eq!(scalar_at(&value, "gain"), &ScalarValue::Int(7));
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
            assert!(changed.get(intro.bit_for_path("gain").unwrap()));

            // The typed delta must encode/decode against the prototype —
            // proves the assigned array is wire-valid, not merely typed.
            for order in [ByteOrder::Little, ByteOrder::Big] {
                let mut buf = Vec::new();
                encode_pv_field_with_bitset(&value, &intro, &changed, 0, order, &mut buf).unwrap();
                assert!(!buf.is_empty(), "typed delta encoded empty ({order:?})");
            }
        }

        /// A typed scalar converts into the leaf's type as pvxs
        /// `Value::copyIn` does: a real into an int leaf truncates.
        #[test]
        fn typed_scalar_leaf_converts_to_the_leaf_type() {
            let intro = FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            };
            let assignments = vec![(
                "value".to_string(),
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(3.7))),
            )];
            let (value, _) = build_field_delta(&intro, &assignments).unwrap();
            assert_eq!(
                value_at_path(&value, &["value"]),
                Some(PvField::Scalar(ScalarValue::Int(3)))
            );
        }

        /// pvxs `linkBuildPut` writes an array's first element into a
        /// scalar field and skips an empty one; a scalar into an array
        /// field is a one-element array. A real into a bool has no
        /// `copyIn` arm and is refused.
        #[test]
        fn typed_leaf_follows_link_build_put_shapes() {
            let nt = |value: FieldDesc| FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), value)].into(),
            };
            let put = |intro: &FieldDesc, pv: PvField| {
                build_field_delta(intro, &[("value".to_string(), PutLeaf::Typed(pv))])
            };
            let int = nt(FieldDesc::Scalar(ScalarType::Int));
            let arr = PvField::ScalarArrayTyped(crate::pvdata::TypedScalarArray::Double(
                vec![2.5, 9.0].into(),
            ));
            let (value, changed) = put(&int, arr).unwrap();
            assert_eq!(
                value_at_path(&value, &["value"]),
                Some(PvField::Scalar(ScalarValue::Int(2)))
            );
            assert!(changed.get(int.bit_for_path("value").unwrap()));
            let empty = PvField::ScalarArrayTyped(crate::pvdata::TypedScalarArray::Double(
                Vec::<f64>::new().into(),
            ));
            let (_, changed) = put(&int, empty).unwrap();
            assert!(!changed.get(int.bit_for_path("value").unwrap()));

            let dbl_arr = nt(FieldDesc::ScalarArray(ScalarType::Double));
            let (value, _) = put(&dbl_arr, PvField::Scalar(ScalarValue::Double(3.7))).unwrap();
            assert_eq!(
                value_at_path(&value, &["value"]),
                Some(PvField::ScalarArray(vec![ScalarValue::Double(3.7)]))
            );

            let boolean = nt(FieldDesc::Scalar(ScalarType::Boolean));
            assert!(put(&boolean, PvField::Scalar(ScalarValue::Double(1.0))).is_err());
        }

        /// A scalar into an array field is converted to the element type,
        /// and one that does not convert is refused rather than put as 0.
        #[test]
        fn typed_scalar_into_an_array_field_converts_or_is_refused() {
            let intro = FieldDesc::Structure {
                struct_id: "epics:nt/NTScalarArray:1.0".into(),
                fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
            };
            let put = |pv: PvField| {
                build_field_delta(&intro, &[("value".to_string(), PutLeaf::Typed(pv))])
            };
            let (value, _) = put(PvField::Scalar(ScalarValue::Int(3))).unwrap();
            assert_eq!(
                value_at_path(&value, &["value"]),
                Some(PvField::ScalarArray(vec![ScalarValue::Double(3.0)]))
            );
            assert!(put(PvField::Scalar(ScalarValue::String("abc".into()))).is_err());
        }

        /// A union or `any` field is no structure: it still takes a
        /// scalar, as text or typed (`data.cpp:683-730`).
        #[test]
        fn a_union_or_any_field_still_takes_a_scalar() {
            let intro = FieldDesc::Structure {
                struct_id: "test:compound".to_string(),
                fields: vec![
                    ("any".to_string(), FieldDesc::Variant),
                    (
                        "u".to_string(),
                        FieldDesc::Union {
                            struct_id: String::new(),
                            variants: vec![("i".to_string(), FieldDesc::Scalar(ScalarType::Int))],
                        },
                    ),
                ]
                .into(),
            };
            let five = || PvField::Scalar(ScalarValue::Int(5));
            for (path, leaf) in [
                ("any", PutLeaf::Str("5".to_string())),
                ("any", PutLeaf::Typed(five())),
                ("u", PutLeaf::Str("5".to_string())),
                ("u", PutLeaf::Typed(five())),
            ] {
                let (_, changed) = build_field_delta(&intro, &[(path.to_string(), leaf)]).unwrap();
                assert!(changed.get(intro.bit_for_path(path).unwrap()), "{path}");
            }
        }

        /// A bare leaf PUT to the whole value converts into `value` and
        /// marks its bit; an empty array into a scalar `value` marks
        /// nothing, as `linkBuildPut` skips it.
        #[test]
        fn a_bare_leaf_value_put_converts_into_value() {
            let intro = FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
            };
            let (value, changed) =
                value_put_delta(&intro, &PvField::Scalar(ScalarValue::Double(3.7))).unwrap();
            assert_eq!(
                value_at_path(&value, &["value"]),
                Some(PvField::Scalar(ScalarValue::Int(3)))
            );
            assert!(changed.get(intro.bit_for_path("value").unwrap()));
            let (_, changed) = value_put_delta(&intro, &PvField::ScalarArray(Vec::new())).unwrap();
            assert!(changed.is_empty());
        }

        /// A structure PUT whole meets the field rule through its `value`
        /// member, as an addressed typed PUT of `value` does: each leaf
        /// converts, one `value` lacks is refused, and so is a structure
        /// with no `value` member.
        #[test]
        fn a_structure_value_put_goes_leaf_by_leaf_into_value() {
            let int = |i| PvField::Scalar(ScalarValue::Int(i));
            let structure = |members: Vec<(&str, PvField)>| {
                let mut s = PvStructure::new("");
                for (name, v) in members {
                    s.fields.push((name.into(), v));
                }
                PvField::Structure(s)
            };
            let inner = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![
                    ("a".into(), FieldDesc::Scalar(ScalarType::Int)),
                    ("b".into(), FieldDesc::Scalar(ScalarType::Int)),
                ]
                .into(),
            };
            let intro = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![("value".into(), inner)].into(),
            };
            let put =
                |members| value_put_delta(&intro, &structure(vec![("value", structure(members))]));
            let (value, _) = put(vec![("a", PvField::Scalar(ScalarValue::Double(1.9)))]).unwrap();
            assert_eq!(value_at_path(&value, &["value", "a"]), Some(int(1)));
            for (members, said) in [
                (vec![("a", int(1)), ("bogus", int(2))], "'bogus'"),
                (
                    vec![("a", PvField::Scalar(ScalarValue::from("abc")))],
                    "Unable to assign Int",
                ),
            ] {
                let err = put(members).unwrap_err();
                assert!(
                    matches!(err, PvaError::InvalidValue(ref m) if m.contains(said)),
                    "{err:?}"
                );
            }
            let err = value_put_delta(&intro, &structure(vec![("a", int(1))])).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("no 'value'")),
                "{err:?}"
            );
        }

        /// A typed leaf for a path absent from the prototype is rejected,
        /// same as the text path (no silent drop).
        #[test]
        fn typed_leaf_unknown_path_rejected() {
            let intro = proto();
            let assignments = vec![(
                "nope".to_string(),
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Int(1))),
            )];
            let err = build_field_delta(&intro, &assignments).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains("not present in introspection")),
                "got: {err:?}"
            );
        }

        /// A union[] read by GET puts back as is, typed or declared: an
        /// element holding a nested union, an empty `string[]` (decoded
        /// untyped), or the second of two members of one type. Declared,
        /// a union holding either goes into an `any`, and the union[]
        /// into an `any[]`.
        #[test]
        fn a_union_array_read_by_get_puts_back_as_is() {
            let int = |i| PvField::Scalar(ScalarValue::Int(i));
            let variants = vec![
                ("a".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                ("b".to_string(), FieldDesc::Scalar(ScalarType::Int)),
                (
                    "u".to_string(),
                    FieldDesc::Union {
                        struct_id: String::new(),
                        variants: vec![("x".into(), FieldDesc::Scalar(ScalarType::Int))],
                    },
                ),
                ("s".to_string(), FieldDesc::ScalarArray(ScalarType::String)),
            ];
            let field = FieldDesc::UnionArray {
                struct_id: String::new(),
                variants: variants.clone(),
            };
            let one = FieldDesc::Union {
                struct_id: String::new(),
                variants: variants.clone(),
            };
            let intro = FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![
                    ("value".to_string(), field.clone()),
                    ("any".to_string(), FieldDesc::Variant),
                    ("anys".to_string(), FieldDesc::VariantArray),
                ]
                .into(),
            };
            let item = |selector: usize, value| {
                Some(UnionItem {
                    selector: selector as i32,
                    variant_name: variants[selector].0.clone(),
                    value,
                })
            };
            let nested = PvField::Union {
                selector: 0,
                variant_name: "x".into(),
                value: Box::new(int(7)),
            };
            let sent = PvField::UnionArray(vec![
                item(1, int(5)),
                item(2, nested),
                item(3, PvField::ScalarArray(Vec::new())),
                None,
            ]);
            let mut wire = Vec::new();
            encode_pv_field(&sent, &field, ByteOrder::Little, &mut wire).unwrap();
            let got =
                decode_pv_field(&field, &mut Cursor::new(&wire[..]), ByteOrder::Little).unwrap();
            let put = |path: &str, leaf| {
                let (value, _) = build_field_delta(&intro, &[(path.to_string(), leaf)]).unwrap();
                value_at_path(&value, &[path])
            };
            for leaf in [
                PutLeaf::Typed(got.clone()),
                PutLeaf::Declared(field.clone(), got.clone()),
            ] {
                assert_eq!(put("value", leaf), Some(got.clone()));
            }
            let PvField::UnionArray(items) = &got else {
                panic!("{got:?}")
            };
            for u in items[1..3].iter().flatten() {
                let held = PvField::Union {
                    selector: u.selector,
                    variant_name: u.variant_name.clone(),
                    value: Box::new(u.value.clone()),
                };
                let want = VariantValue {
                    desc: Some(variants[u.selector as usize].1.clone()),
                    value: u.value.clone(),
                };
                assert_eq!(
                    put("any", PutLeaf::Declared(one.clone(), held)),
                    Some(PvField::Variant(Box::new(want)))
                );
            }
            let anys = items
                .iter()
                .map(|it| {
                    it.as_ref().map(|u| VariantValue {
                        desc: Some(one.clone()),
                        value: PvField::Union {
                            selector: u.selector,
                            variant_name: u.variant_name.clone(),
                            value: Box::new(u.value.clone()),
                        },
                    })
                })
                .collect();
            assert_eq!(
                put("anys", PutLeaf::Declared(field.clone(), got.clone())),
                Some(PvField::VariantArray(anys))
            );
        }
    }

    /// A PUT delta holds only its assigned leaves and the structures above
    /// them. Its wire bytes must equal those of the prototype default with
    /// the same leaves written over it, because the encoder reads a member
    /// only once its bits test set and substitutes the default for a
    /// member a set bit finds absent.
    mod put_delta_wire {
        use super::*;
        use crate::nt::{NTEnum, NTScalar};

        fn nt() -> FieldDesc {
            NTScalar::new(ScalarType::Double).with_display().build()
        }

        fn wire(value: &PvField, desc: &FieldDesc, bits: &BitSet) -> [Vec<u8>; 2] {
            [ByteOrder::Little, ByteOrder::Big].map(|order| {
                let mut out = Vec::new();
                encode_pv_field_with_bitset(value, desc, bits, 0, order, &mut out).unwrap();
                out
            })
        }

        /// `src` written over `dst` leaf by leaf; a member `src` lacks keeps
        /// `dst`'s value.
        fn overlay(dst: &mut PvField, src: &PvField) {
            match (dst, src) {
                (PvField::Structure(d), PvField::Structure(s)) => {
                    for (name, v) in &s.fields {
                        let slot = d
                            .get_field_mut(name)
                            .unwrap_or_else(|| panic!("{name} is not in the prototype"));
                        overlay(slot, v);
                    }
                }
                (dst, src) => *dst = src.clone(),
            }
        }

        fn assert_wire_as_on_full_default(intro: &FieldDesc, (value, bits): &(PvField, BitSet)) {
            let mut full = default_value_for(intro);
            overlay(&mut full, value);
            let sent = wire(value, intro, bits);
            assert!(!sent[0].is_empty(), "the delta sends nothing");
            assert_eq!(sent, wire(&full, intro, bits));
        }

        /// The delta as pvxs `PRBase::Args::build` makes it, each leaf
        /// written over the full default tree (clientget.cpp:26-43); a
        /// structure member by member and each member marked, as
        /// `Value::assign` copies one (data.cpp:731-760), which PutBuilder
        /// refuses (data.cpp:765).
        fn full_tree_delta(
            intro: &FieldDesc,
            assignments: &[(String, PutLeaf)],
        ) -> (PvField, BitSet) {
            fn mark_leaves(intro: &FieldDesc, path: &str, pv: &PvField, bits: &mut BitSet) {
                match pv {
                    PvField::Structure(s) => {
                        for (name, member) in &s.fields {
                            let path = match path {
                                "" => name.clone(),
                                _ => format!("{path}.{name}"),
                            };
                            mark_leaves(intro, &path, member, bits);
                        }
                    }
                    _ => bits.set(intro.bit_for_path(path).unwrap()),
                }
            }
            let mut value = default_value_for(intro);
            let mut bits = BitSet::new();
            for (path, leaf) in assignments {
                let parts: Vec<&str> = path.split('.').filter(|s| !s.is_empty()).collect();
                let (_, desc) = intro.member_of_text(&parts, |_, _| ()).unwrap();
                if let Some(pv) = leaf_into_field(desc, None, leaf, 0, &mut BitSet::new()).unwrap()
                {
                    let mut slot = &mut value;
                    for part in &parts {
                        let PvField::Structure(s) = slot else {
                            panic!("{path} crosses a non-structure")
                        };
                        slot = s.get_field_mut(part).unwrap();
                    }
                    overlay(slot, &pv);
                    mark_leaves(intro, path, &pv, &mut bits);
                }
            }
            (value, bits)
        }

        fn typed(path: &str, pv: PvField) -> (String, PutLeaf) {
            (path.to_string(), PutLeaf::Typed(pv))
        }
        fn text(path: &str, s: &str) -> (String, PutLeaf) {
            (path.to_string(), PutLeaf::Str(s.to_string()))
        }

        #[test]
        fn an_absent_member_under_clear_bits_sends_nothing_of_it() {
            let intro = nt();
            let mut alarm = PvStructure::new("alarm_t");
            alarm
                .fields
                .push(("severity".into(), PvField::Scalar(ScalarValue::Int(2))));
            let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
            root.fields
                .push(("alarm".into(), PvField::Structure(alarm)));
            let mut bits = BitSet::new();
            bits.set(intro.bit_for_path("alarm.severity").unwrap());
            assert_wire_as_on_full_default(&intro, &(PvField::Structure(root), bits));
        }

        #[test]
        fn an_absent_member_under_a_set_bit_sends_its_default() {
            let intro = nt();
            let empty = PvField::Structure(PvStructure::new("epics:nt/NTScalar:1.0"));
            for path in ["value", "alarm", "display.units"] {
                let mut bits = BitSet::new();
                bits.set(intro.bit_for_path(path).unwrap());
                assert_wire_as_on_full_default(&intro, &(empty.clone(), bits));
            }
        }

        #[test]
        fn field_deltas_send_what_the_full_default_tree_sends() {
            let intro = nt();
            let mut alarm = PvStructure::new("alarm_t");
            alarm
                .fields
                .push(("status".into(), PvField::Scalar(ScalarValue::Int(3))));
            let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
            root.fields
                .push(("value".into(), PvField::Scalar(ScalarValue::Double(4.0))));
            let int = |i| PvField::Scalar(ScalarValue::Int(i));
            let alarm = PvField::Structure(alarm);
            let cases: Vec<Vec<(String, PutLeaf)>> = vec![
                // A member the placed structure lacks is still written.
                vec![
                    typed("alarm", alarm.clone()),
                    typed("alarm.severity", int(2)),
                ],
                vec![typed("alarm", alarm.clone()), typed("alarm.status", int(5))],
                vec![
                    typed("alarm.severity", int(2)),
                    typed("alarm", alarm.clone()),
                ],
                vec![
                    typed("", PvField::Structure(root)),
                    typed("alarm.severity", int(2)),
                    typed("value", PvField::Scalar(ScalarValue::Double(6.0))),
                ],
                vec![text("value", "1.5")],
                vec![typed(
                    "alarm.severity",
                    PvField::Scalar(ScalarValue::Int(2)),
                )],
                // Assigned out of declaration order, so members sit at
                // other indices than the prototype's.
                vec![
                    text("timeStamp.userTag", "7"),
                    text("display.units", "mm"),
                    text("value", "-3"),
                    text("alarm.message", "hi"),
                ],
                vec![typed("alarm", alarm)],
                vec![
                    text("display.limitHigh", "9"),
                    text("display.limitLow", "1"),
                ],
            ];
            for assignments in &cases {
                let (value, bits) = build_field_delta(&intro, assignments).unwrap();
                let (full, full_bits) = full_tree_delta(&intro, assignments);
                assert_eq!(bits, full_bits);
                let sent = wire(&value, &intro, &bits);
                assert!(!sent[0].is_empty(), "the delta sends nothing");
                assert_eq!(sent, wire(&full, &intro, &bits));
            }
        }

        #[test]
        fn cli_pairs_send_what_the_full_default_tree_sends() {
            let intro = nt();
            for args in [
                &["value=1.5"][..],
                &["alarm.status=3", "value=2"],
                &[
                    "alarm={\"severity\":1,\"message\":\"m\"}",
                    "timeStamp.nanoseconds=5",
                ],
            ] {
                let args: Vec<String> = args.iter().map(|s| s.to_string()).collect();
                assert_wire_as_on_full_default(
                    &intro,
                    &build_put_from_args(&intro, &args, None).unwrap(),
                );
            }
        }

        #[test]
        fn an_enum_index_sends_what_the_full_default_tree_sends() {
            let intro = NTEnum::new().build();
            assert_wire_as_on_full_default(&intro, &build_enum_value_delta(&intro, 1).unwrap());
        }
    }

    /// A member assigned after a typed structure that lacks it is still
    /// written: pvxs `PRBase::Args::build` (clientget.cpp:26-43) copies each
    /// assignment into one full `cloneEmpty()` tree, and the structure is
    /// copied member by member as `Value::assign` does (data.cpp:731-760),
    /// removing none; PutBuilder itself refuses it (data.cpp:765).
    #[test]
    fn a_member_set_after_its_partial_structure_is_sent() {
        use crate::nt::NTScalar;
        use crate::pvdata::encode::decode_pv_field_with_bitset;

        let intro = NTScalar::new(ScalarType::Double).build();
        let mut alarm = PvStructure::new("alarm_t");
        alarm
            .fields
            .push(("status".into(), PvField::Scalar(ScalarValue::Int(3))));
        let assignments = vec![
            (
                "alarm".to_string(),
                PutLeaf::Typed(PvField::Structure(alarm)),
            ),
            (
                "alarm.severity".to_string(),
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Int(2))),
            ),
        ];
        let (value, bits) = build_field_delta(&intro, &assignments).unwrap();
        let order = ByteOrder::Little;
        let mut wire = Vec::new();
        encode_pv_field_with_bitset(&value, &intro, &bits, 0, order, &mut wire).unwrap();
        let mut cur = Cursor::new(wire.as_slice());
        let sent = decode_pv_field_with_bitset(&intro, &bits, 0, &mut cur, order).unwrap();
        let PvField::Structure(root) = &sent else {
            panic!("not a structure: {sent:?}")
        };
        let Some(PvField::Structure(alarm)) = root.get_field("alarm") else {
            panic!("no alarm sent: {sent:?}")
        };
        assert_eq!(
            alarm.get_field("severity"),
            Some(&PvField::Scalar(ScalarValue::Int(2))),
            "alarm.severity=2 was dropped",
        );
        assert_eq!(
            alarm.get_field("status"),
            Some(&PvField::Scalar(ScalarValue::Int(3)))
        );
    }

    /// A partial structure written onto a readback keeps the readback's
    /// other members: it is copied member by member as pvxs `Value::assign`
    /// does (data.cpp:731-760), removing none; PutBuilder refuses it
    /// (data.cpp:765).
    #[test]
    fn a_partial_structure_onto_a_readback_keeps_its_other_members() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let int = |i| PvField::Scalar(ScalarValue::Int(i));
        let mut base = crate::pvdata::encode::default_value_for(&intro);
        let (severity, _) = put_target(&intro, &["alarm", "severity"]).unwrap();
        assign_at_bit(&mut base, &intro, severity, |_| Ok(Some(int(1)))).unwrap();
        let mut marked = BitSet::new();
        marked.set(intro.bit_for_path("alarm.severity").unwrap());
        let mut alarm = PvStructure::new("alarm_t");
        alarm.fields.push(("status".into(), int(3)));
        let (value, _) = assign_fields(
            &intro,
            base,
            marked,
            &[("alarm".into(), PutLeaf::Typed(PvField::Structure(alarm)))],
        )
        .unwrap();
        assert_eq!(value_at_path(&value, &["alarm", "severity"]), Some(int(1)));
        assert_eq!(value_at_path(&value, &["alarm", "status"]), Some(int(3)));
    }

    /// A union the readback holds selected takes a scalar or text into that
    /// member (data.cpp:724-727), as pvalink's `linkBuildPut` assigns into
    /// its readback (`pvalink_channel.cpp:147-178`); one nothing selects
    /// takes it into the first member it converts into (`:708-719`).
    #[test]
    fn a_scalar_onto_a_readback_union_goes_into_its_selected_member() {
        let s = |n: &str| n.to_string();
        let intro = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(
                s("value"),
                FieldDesc::Union {
                    struct_id: String::new(),
                    variants: vec![
                        (s("s"), FieldDesc::Scalar(ScalarType::String)),
                        (s("d"), FieldDesc::Scalar(ScalarType::Double)),
                    ],
                },
            )]
            .into(),
        };
        let d = |v: f64| PvField::Union {
            selector: 1,
            variant_name: s("d"),
            value: Box::new(PvField::Scalar(ScalarValue::Double(v))),
        };
        let mut base = PvStructure::new("");
        base.fields.push((s("value"), d(1.0)));
        let base = PvField::Structure(base);
        let two_and_a_half = PvField::Scalar(ScalarValue::Double(2.5));
        for leaf in [
            PutLeaf::Typed(two_and_a_half.clone()),
            PutLeaf::Str(s("2.5")),
        ] {
            let (value, _) =
                assign_fields(&intro, base.clone(), BitSet::new(), &[(s("value"), leaf)]).unwrap();
            assert_eq!(value_at_path(&value, &["value"]), Some(d(2.5)));
        }
        let (value, _) =
            build_field_delta(&intro, &[(s("value"), PutLeaf::Typed(two_and_a_half))]).unwrap();
        let Some(PvField::Union { selector: 0, .. }) = value_at_path(&value, &["value"]) else {
            panic!("an unselected union takes 2.5 into `s`: {value:?}")
        };
    }

    /// A typed structure leaf the prototype lacks, at any depth (under a
    /// leaf too), fails the PUT, as pvxs `Value::assign` throws `NoField`
    /// for it (data.cpp:755); PutBuilder refuses the structure whole
    /// (data.cpp:765). Each leaf meets the rule of a leaf assigned at its
    /// path: none over a structure, and a conversion that fails is refused.
    #[test]
    fn a_typed_structure_member_the_prototype_lacks_is_refused() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let int = |i| PvField::Scalar(ScalarValue::Int(i));
        let structure = |id: &str, members: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            for (name, v) in members {
                s.fields.push((name.into(), v));
            }
            PvField::Structure(s)
        };
        let cases = [
            (
                "alarm",
                structure("alarm_t", vec![("status", int(3)), ("bogus", int(1))]),
                "'bogus'",
            ),
            (
                "",
                structure(
                    "epics:nt/NTScalar:1.0",
                    vec![("alarm", structure("alarm_t", vec![("bogus", int(1))]))],
                ),
                "'bogus'",
            ),
            (
                "",
                structure(
                    "epics:nt/NTScalar:1.0",
                    vec![("value", structure("", vec![("x", int(1))]))],
                ),
                "'x'",
            ),
            (
                "",
                structure("epics:nt/NTScalar:1.0", vec![("alarm", int(1))]),
                "Unable to assign struct",
            ),
            (
                "",
                structure(
                    "epics:nt/NTScalar:1.0",
                    vec![("value", PvField::Scalar(ScalarValue::from("abc")))],
                ),
                "Unable to assign Double",
            ),
        ];
        for (path, pv, said) in cases {
            let err = build_field_delta(&intro, &[(path.into(), PutLeaf::Typed(pv))]).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.contains(said)),
                "{path:?}: {err:?}"
            );
        }
    }

    /// A typed structure goes leaf by leaf, each converting into its member
    /// as a leaf assigned there would (data.cpp:746-756).
    #[test]
    fn a_typed_structure_converts_each_leaf() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let mut root = PvStructure::new("epics:nt/NTScalar:1.0");
        root.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Int(7))));
        let assigned = [(String::new(), PutLeaf::Typed(PvField::Structure(root)))];
        let value = build_field_delta(&intro, &assigned).unwrap().0;
        assert_eq!(
            value_at_path(&value, &["value"]),
            Some(PvField::Scalar(ScalarValue::Double(7.0)))
        );
    }

    /// A typed structure holding no leaf is skipped wherever it sits, absent
    /// from the prototype or over a leaf: pvxs's struct-to-struct `copyIn`
    /// visits only marked fields, and no typed structure is marked
    /// (data.cpp:738-744).
    #[test]
    fn a_typed_structure_holding_no_leaf_is_skipped() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let int = |i| PvField::Scalar(ScalarValue::Int(i));
        let structure = |id: &str, members: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            for (name, v) in members {
                s.fields.push((name.into(), v));
            }
            PvField::Structure(s)
        };
        let root = |members| structure("epics:nt/NTScalar:1.0", members);
        let put = |path: &str, pv| {
            build_field_delta(&intro, &[(path.into(), PutLeaf::Typed(pv))])
                .unwrap()
                .0
        };
        for (path, pv) in [
            (
                "",
                root(vec![("value", int(7)), ("bogus", structure("", vec![]))]),
            ),
            ("", root(vec![("value", structure("", vec![]))])),
            (
                "alarm",
                structure(
                    "alarm_t",
                    vec![
                        ("status", int(3)),
                        (
                            "extra",
                            structure("", vec![("deeper", structure("", vec![]))]),
                        ),
                    ],
                ),
            ),
        ] {
            let value = put(path, pv);
            assert_eq!(value_at_path(&value, &["bogus"]), None, "{path:?}");
            assert_eq!(value_at_path(&value, &["alarm", "extra"]), None, "{path:?}");
        }
    }

    /// A typed structure marks each member it holds, at any depth, and
    /// never itself: pvxs's struct-to-struct `copyIn` marks each source
    /// member it copies, and the structure only when the source structure
    /// is marked (data.cpp:738-760), which no typed structure is.
    #[test]
    fn a_typed_structure_marks_only_the_members_it_holds() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let int = |i| PvField::Scalar(ScalarValue::Int(i));
        let structure = |id: &str, members: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            for (name, v) in members {
                s.fields.push((name.into(), v));
            }
            PvField::Structure(s)
        };
        let cases = [
            (
                "alarm",
                structure("alarm_t", vec![("status", int(3))]),
                vec!["alarm.status"],
            ),
            (
                "",
                structure(
                    "epics:nt/NTScalar:1.0",
                    vec![
                        ("value", PvField::Scalar(ScalarValue::Double(4.0))),
                        ("alarm", structure("alarm_t", vec![("severity", int(1))])),
                    ],
                ),
                vec!["value", "alarm.severity"],
            ),
            ("alarm", structure("alarm_t", vec![]), vec![]),
            (
                "",
                structure(
                    "epics:nt/NTScalar:1.0",
                    vec![("value", structure("", vec![]))],
                ),
                vec![],
            ),
        ];
        for (path, pv, marked) in cases {
            let (_, bits) =
                build_field_delta(&intro, &[(path.into(), PutLeaf::Typed(pv))]).unwrap();
            let mut want = BitSet::new();
            for m in marked {
                want.set(intro.bit_for_path(m).unwrap());
            }
            assert_eq!(bits, want, "{path:?}");
        }
    }

    #[test]
    fn a_put_by_path_writes_the_member_meant() {
        use crate::pvdata::made_up_types::{meant, paths, types, written, zeros};
        for desc in types() {
            for path in paths() {
                let seven = PutLeaf::Typed(PvField::Scalar(ScalarValue::Int(7)));
                let put = [(path.clone(), seven)];
                let onto = |value| assign_fields(&desc, value, BitSet::new(), &put);
                let Some((bit, FieldDesc::Scalar(_))) = meant(&desc, &path) else {
                    assert!(onto(zeros(&desc)).is_err(), "{path} in {desc}");
                    continue;
                };
                let (value, changed) = onto(zeros(&desc)).unwrap();
                assert_eq!(written(&value), [bit], "{path} in {desc}");
                assert_eq!(changed.iter().collect::<Vec<_>>(), [bit]);
                let (delta, changed) = onto(delta_root(&desc)).unwrap();
                let mut sent = zeros(&desc);
                crate::pvdata::apply_marked_delta(&desc, &changed, 0, &delta, &mut sent).unwrap();
                assert_eq!(written(&sent), [bit], "{path} in {desc}");
            }
        }
    }

    /// A type may repeat a member name. A structure's members go in order, the
    /// nth of a name into the nth; a name given alone means no one of them.
    mod a_type_that_repeats_a_name {
        use super::*;

        fn structure_of(fields: Vec<(&str, FieldDesc)>) -> FieldDesc {
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: fields
                    .into_iter()
                    .map(|(n, d)| (n.to_string(), d))
                    .collect::<Vec<_>>()
                    .into(),
            }
        }
        fn structure(members: Vec<(&str, PvField)>) -> PvField {
            let mut s = PvStructure::new("");
            s.fields = members
                .into_iter()
                .map(|(n, v)| (n.to_string(), v))
                .collect();
            PvField::Structure(s)
        }
        fn int(v: i32) -> PvField {
            PvField::Scalar(ScalarValue::Int(v))
        }
        fn none() -> PvField {
            PvField::ScalarArray(vec![])
        }
        const INT: FieldDesc = FieldDesc::Scalar(ScalarType::Int);

        /// What the server reads of a PUT delta onto `held`.
        fn put_onto(
            intro: &FieldDesc,
            held: &PvField,
            (value, changed): (PvField, BitSet),
        ) -> PvField {
            use crate::pvdata::encode::{decode_pv_field_with_bitset, fill_unmarked_from_prior};
            let mut wire = Vec::new();
            encode_pv_field_with_bitset(&value, intro, &changed, 0, ByteOrder::Little, &mut wire)
                .unwrap();
            let mut cur = Cursor::new(&wire[..]);
            let read = decode_pv_field_with_bitset(intro, &changed, 0, &mut cur, ByteOrder::Little)
                .unwrap();
            assert_eq!(cur.position() as usize, wire.len());
            fill_unmarked_from_prior(intro, &changed, 0, read, held)
        }

        #[test]
        fn takes_each_member_of_a_structure_in_order() {
            let intro = structure_of(vec![
                ("x", INT),
                ("s", structure_of(vec![("x", INT), ("x", INT)])),
                ("x", INT),
            ]);
            let value = |a, b, c, d| {
                structure(vec![
                    ("x", int(a)),
                    ("s", structure(vec![("x", int(b)), ("x", int(c))])),
                    ("x", int(d)),
                ])
            };
            let held = value(-1, -2, -3, -4);
            let put = |sources: Vec<PvField>| {
                let assignments: Vec<_> = sources
                    .into_iter()
                    .map(|v| (String::new(), PutLeaf::Typed(v)))
                    .collect();
                let fresh = put_onto(
                    &intro,
                    &held,
                    build_field_delta(&intro, &assignments).unwrap(),
                );
                let onto = assign_fields(&intro, held.clone(), BitSet::new(), &assignments);
                assert_eq!(put_onto(&intro, &held, onto.unwrap()), fresh);
                fresh
            };
            assert_eq!(put(vec![value(1, 2, 3, 4)]), value(1, 2, 3, 4));
            assert_eq!(
                put(vec![value(1, 2, 3, 4), value(5, 6, 7, 8)]),
                value(5, 6, 7, 8)
            );
            // An empty array assigns a scalar nothing, as an empty structure.
            for nothing in [none, || structure(vec![])] {
                let second = |a, b| {
                    structure(vec![
                        ("x", nothing()),
                        ("s", structure(vec![("x", nothing()), ("x", int(a))])),
                        ("x", int(b)),
                    ])
                };
                assert_eq!(put(vec![second(3, 4)]), value(-1, -2, 3, 4));
                assert_eq!(
                    put(vec![value(1, 2, 3, 4), second(7, 8)]),
                    value(1, 2, 7, 8)
                );
                let first = structure(vec![("x", int(9))]);
                assert_eq!(put(vec![first.clone(), second(7, 8)]), value(9, -2, 7, 8));
                assert_eq!(put(vec![second(7, 8), first]), value(9, -2, 7, 8));
            }
        }

        #[test]
        fn refuses_a_structure_with_more_of_the_name() {
            let intro = structure_of(vec![("x", INT), ("y", INT)]);
            let source = structure(vec![("x", int(1)), ("x", int(2))]);
            let e = build_field_delta(&intro, &[(String::new(), PutLeaf::Typed(source))]);
            assert!(e.unwrap_err().to_string().contains("'x' not present"));
        }

        #[test]
        fn takes_each_member_as_its_own_declared_type() {
            let intro = structure_of(vec![
                ("any", FieldDesc::Variant),
                ("any", FieldDesc::Variant),
            ]);
            let ty = structure_of(vec![
                ("any", FieldDesc::ScalarArray(ScalarType::Int)),
                ("any", FieldDesc::ScalarArray(ScalarType::String)),
            ]);
            let source = structure(vec![("any", none()), ("any", none())]);
            let delta =
                build_field_delta(&intro, &[(String::new(), PutLeaf::Declared(ty, source))]);
            let PvField::Structure(got) = delta.unwrap().0 else {
                panic!("not a structure")
            };
            let types: Vec<_> = got
                .fields
                .iter()
                .map(|(_, v)| match v {
                    PvField::Variant(v) => v.desc.clone(),
                    v => panic!("{v:?}"),
                })
                .collect();
            assert_eq!(
                types,
                [ScalarType::Int, ScalarType::String].map(|t| Some(FieldDesc::ScalarArray(t)))
            );
        }

        #[test]
        fn refuses_the_name_given_alone() {
            let intro = structure_of(vec![
                ("x", INT),
                ("y", INT),
                ("x", INT),
                ("value", structure_of(vec![("x", INT), ("x", INT)])),
                (
                    "u",
                    FieldDesc::Union {
                        struct_id: String::new(),
                        variants: vec![("x".into(), INT), ("y".into(), INT), ("x".into(), INT)],
                    },
                ),
            ]);
            let refused = |what: &str, got: PvaResult<(PvField, BitSet)>| {
                let e = got.expect_err(what).to_string();
                assert!(e.contains("'x' is ambiguous"), "{what}: {e}");
            };
            for arg in [
                "x=1",
                "value.x=1",
                r#"{"x":1}"#,
                r#"{"value":{"x":1}}"#,
                r#"value={"x":1}"#,
                r#"{"u":{"x":1}}"#,
            ] {
                refused(arg, build_put_from_args(&intro, &[arg], None));
            }
            for path in ["x", "value.x"] {
                for leaf in [PutLeaf::Str("1".into()), PutLeaf::Typed(int(1))] {
                    refused(path, build_field_delta(&intro, &[(path.into(), leaf)]));
                }
            }
            // The one `y` beside them is no such name.
            for (arg, bit) in [("y=1", 2), (r#"{"y":1}"#, 2), (r#"{"u":{"y":1}}"#, 7)] {
                let (_, changed) = build_put_from_args(&intro, &[arg], None).expect(arg);
                assert_eq!(changed.iter().collect::<Vec<_>>(), [bit], "{arg}");
            }
        }

        /// A plain value goes to `value`, unless there are two.
        #[test]
        fn refuses_a_plain_value_for_two_values() {
            let enum_t = FieldDesc::Structure {
                struct_id: "enum_t".into(),
                fields: vec![
                    ("index".into(), INT),
                    ("choices".into(), FieldDesc::ScalarArray(ScalarType::String)),
                ]
                .into(),
            };
            for ty in [INT, FieldDesc::ScalarArray(ScalarType::Int), enum_t] {
                let intro = structure_of(vec![("value", ty.clone()), ("value", ty)]);
                let whole = structure(vec![("value", int(1)), ("value", int(2))]);
                for (how, got) in [
                    ("tokens", build_put_from_args(&intro, &["1"], None)),
                    (
                        "text",
                        build_put_value_mode(&intro, PlainValue::Text("1"), None),
                    ),
                    ("typed", value_put_delta(&intro, &int(1))),
                    ("whole", value_put_delta(&intro, &whole)),
                ] {
                    let e = got.expect_err(how).to_string();
                    assert!(e.contains("'value' is ambiguous"), "{how}: {e}");
                }
            }
        }
    }

    /// A full `alarm_t`, as its descriptor and as a typed value.
    fn typed_alarm() -> (FieldDesc, PvField) {
        let desc = FieldDesc::Structure {
            struct_id: "alarm_t".into(),
            fields: vec![
                ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("message".into(), FieldDesc::Scalar(ScalarType::String)),
            ]
            .into(),
        };
        let mut s = PvStructure::new("alarm_t");
        s.fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(1))));
        s.fields
            .push(("status".into(), PvField::Scalar(ScalarValue::Int(2))));
        s.fields.push((
            "message".into(),
            PvField::Scalar(ScalarValue::String("m".into())),
        ));
        (desc, PvField::Structure(s))
    }

    /// A scalar field takes a scalar or an array's first element, and an
    /// array field no structure: pvxs `copyIn` refuses any compound for a
    /// scalar (data.cpp:518-532) and a non-array for an array (:659) with
    /// `NoConvert`, where the field would go out as 0 or empty.
    #[test]
    fn a_compound_into_a_scalar_or_array_field_is_refused() {
        let (alarm_desc, alarm) = typed_alarm();
        let PvField::Structure(alarm_s) = alarm.clone() else {
            unreachable!()
        };
        let intro = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("s".into(), FieldDesc::Scalar(ScalarType::String)),
                ("arr".into(), FieldDesc::ScalarArray(ScalarType::Double)),
                (
                    "sa".into(),
                    FieldDesc::StructureArray {
                        struct_id: "alarm_t".into(),
                        fields: match &alarm_desc {
                            FieldDesc::Structure { fields, .. } => fields.clone(),
                            _ => unreachable!(),
                        },
                    },
                ),
                (
                    "ua".into(),
                    FieldDesc::UnionArray {
                        struct_id: String::new(),
                        variants: vec![("a".into(), alarm_desc.clone())],
                    },
                ),
                ("va".into(), FieldDesc::VariantArray),
            ]
            .into(),
        };
        let union = PvField::Union {
            selector: 0,
            variant_name: "a".into(),
            value: Box::new(alarm.clone()),
        };
        let variant = PvField::Variant(Box::new(crate::pvdata::VariantValue {
            desc: Some(alarm_desc.clone()),
            value: alarm.clone(),
        }));
        let cases = [
            ("value", alarm.clone()),
            ("s", alarm.clone()),
            ("arr", alarm.clone()),
            ("sa", alarm.clone()),
            ("ua", alarm.clone()),
            ("va", alarm.clone()),
            ("value", union),
            ("value", variant),
            ("value", PvField::StructureArray(vec![Some(alarm_s)])),
        ];
        for (path, pv) in cases {
            let err = build_field_delta(&intro, &[(path.into(), PutLeaf::Typed(pv))]).unwrap_err();
            assert!(
                matches!(err, PvaError::InvalidValue(ref m) if m.starts_with("Unable to assign")),
                "{path}: {err:?}"
            );
        }
    }

    /// A typed structure into a union selects the member of its type, not
    /// the first structure member, as pvxs `copyIn` compares member types
    /// (data.cpp:683-702), and is refused when no member has its type; an
    /// `any` holds it whole.
    #[test]
    fn a_typed_structure_selects_the_union_member_of_its_type() {
        use crate::pvdata::encode::decode_pv_field_with_bitset;

        let (alarm_desc, alarm) = typed_alarm();
        let time_t = FieldDesc::Structure {
            struct_id: "time_t".into(),
            fields: vec![(
                "secondsPastEpoch".into(),
                FieldDesc::Scalar(ScalarType::Long),
            )]
            .into(),
        };
        let intro = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![
                (
                    "u".into(),
                    FieldDesc::Union {
                        struct_id: String::new(),
                        variants: vec![
                            ("t".into(), time_t),
                            ("a".into(), alarm_desc),
                            ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ],
                    },
                ),
                ("any".into(), FieldDesc::Variant),
            ]
            .into(),
        };
        let sent = |path: &str, pv: PvField| -> PvaResult<PvField> {
            let (value, bits) = build_field_delta(&intro, &[(path.into(), PutLeaf::Typed(pv))])?;
            let order = ByteOrder::Little;
            let mut wire = Vec::new();
            encode_pv_field_with_bitset(&value, &intro, &bits, 0, order, &mut wire).unwrap();
            let mut cur = Cursor::new(wire.as_slice());
            let sent = decode_pv_field_with_bitset(&intro, &bits, 0, &mut cur, order).unwrap();
            let PvField::Structure(root) = sent else {
                panic!("not a structure: {sent:?}")
            };
            Ok(root.get_field(path).cloned().unwrap())
        };
        match sent("u", alarm.clone()).unwrap() {
            PvField::Union {
                variant_name,
                value,
                ..
            } => {
                assert_eq!(variant_name, "a");
                assert_eq!(*value, alarm);
            }
            other => panic!("not a union: {other:?}"),
        }
        match sent("any", alarm.clone()).unwrap() {
            PvField::Variant(v) => assert_eq!(v.value, alarm),
            other => panic!("not an any: {other:?}"),
        }
        let mut partial = PvStructure::new("alarm_t");
        partial
            .fields
            .push(("severity".into(), PvField::Scalar(ScalarValue::Int(1))));
        let err = sent("u", PvField::Structure(partial)).unwrap_err();
        assert!(
            matches!(err, PvaError::InvalidValue(ref m) if m.contains("unselected union")),
            "{err:?}"
        );
    }

    /// A typed leaf into an array or union field of another kind is not
    /// sent as an empty array or a null union: pvxs `copyIn` refuses the
    /// first two (data.cpp:659) and stores the third into the first union
    /// member it converts into (data.cpp:704-721).
    #[test]
    fn b109_typed_put_into_a_mismatched_compound_is_not_sent_empty() {
        use crate::pvdata::encode::encode_pv_field;
        let s = |n: &str| n.to_string();
        let union_desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                (s("d"), FieldDesc::Scalar(ScalarType::Double)),
                (s("s"), FieldDesc::Scalar(ScalarType::String)),
            ],
        };
        let fields = vec![
            (
                s("sa"),
                FieldDesc::StructureArray {
                    struct_id: String::new(),
                    fields: vec![(s("a"), FieldDesc::Scalar(ScalarType::Int))].into(),
                },
            ),
            (s("arr"), FieldDesc::ScalarArray(ScalarType::Double)),
            (s("u"), union_desc.clone()),
        ];
        let intro = FieldDesc::Structure {
            struct_id: String::new(),
            fields: fields.clone().into(),
        };
        let desc_of = |name: &str| fields.iter().find(|(n, _)| n == name).unwrap().1.clone();
        // The bytes `name` goes out as in the delta built from `leaf`.
        let wire = |name: &str, leaf: PvField| -> PvaResult<Vec<u8>> {
            let (v, _) = build_field_delta(&intro, &[(s(name), PutLeaf::Typed(leaf))])?;
            let PvField::Structure(st) = v else {
                panic!("delta is not a structure")
            };
            let mut out = Vec::new();
            encode_pv_field(
                st.get_field(name).unwrap(),
                &desc_of(name),
                ByteOrder::Little,
                &mut out,
            )
            .unwrap();
            Ok(out)
        };
        let int7 = || PvField::Scalar(ScalarValue::Int(7));
        let union_val = PvField::Union {
            selector: 0,
            variant_name: s("d"),
            value: Box::new(PvField::Scalar(ScalarValue::Double(1.0))),
        };
        let mut wrong = Vec::new();
        for (name, leaf) in [("sa", int7()), ("arr", union_val)] {
            if let Ok(bytes) = wire(name, leaf) {
                wrong.push(format!("{name}: Ok, sent as {bytes:02x?}, want NoConvert"));
            }
        }
        let mut want = vec![0x00];
        want.extend_from_slice(&7.0f64.to_le_bytes());
        match wire("u", int7()) {
            Ok(bytes) if bytes == want => {}
            other => wrong.push(format!(
                "u: {other:02x?}, want {want:02x?} (member d = 7.0)"
            )),
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// A union takes the first member a value converts into
    /// (data.cpp:704-721): the text "2" selects `d` as 2.0, and a
    /// double[] converts into neither scalar member, so NoConvert.
    #[test]
    fn b109_scalar_or_array_into_a_union_selects_the_first_member_it_converts_into() {
        use crate::pvdata::encode::encode_pv_field;
        let s = |n: &str| n.to_string();
        let union_desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                (s("d"), FieldDesc::Scalar(ScalarType::Double)),
                (s("s"), FieldDesc::Scalar(ScalarType::String)),
            ],
        };
        let intro = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![(s("u"), union_desc.clone())].into(),
        };
        let wire = |leaf: PvField| -> PvaResult<Vec<u8>> {
            let (v, _) = build_field_delta(&intro, &[(s("u"), PutLeaf::Typed(leaf))])?;
            let PvField::Structure(st) = v else {
                panic!("delta is not a structure")
            };
            let mut out = Vec::new();
            encode_pv_field(
                st.get_field("u").unwrap(),
                &union_desc,
                ByteOrder::Little,
                &mut out,
            )
            .unwrap();
            Ok(out)
        };
        let mut wrong = Vec::new();
        let mut want = vec![0x00];
        want.extend_from_slice(&2.0f64.to_le_bytes());
        match wire(PvField::Scalar(ScalarValue::String("2".into()))) {
            Ok(bytes) if bytes == want => {}
            other => wrong.push(format!(
                "\"2\": {other:02x?}, want {want:02x?} (member d = 2.0)"
            )),
        }
        if let Ok(bytes) = wire(PvField::ScalarArray(vec![ScalarValue::Double(1.0)])) {
            wrong.push(format!(
                "double[]: Ok, sent as {bytes:02x?}, want NoConvert"
            ));
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// A PUT applies its assignments in key order whatever their call
    /// order, so a structure lands before its members: pvxs keeps them in a
    /// `std::map` (clientget.cpp:22) that `build` walks (:30-42). A path
    /// given twice keeps call order, the later winning.
    #[test]
    fn assignments_apply_in_key_order_not_call_order() {
        let intro = crate::nt::NTScalar::new(ScalarType::Double).build();
        let int = |i| PvField::Scalar(ScalarValue::Int(i));
        let alarm = || {
            let mut s = PvStructure::new("alarm_t");
            s.fields.push(("severity".into(), int(1)));
            ("alarm".to_string(), PutLeaf::Typed(PvField::Structure(s)))
        };
        let severity = || ("alarm.severity".to_string(), PutLeaf::Typed(int(2)));
        for (call_order, assignments) in [
            ("alarm first", [alarm(), severity()]),
            ("alarm.severity first", [severity(), alarm()]),
        ] {
            let (value, _) = build_field_delta(&intro, &assignments).unwrap();
            assert_eq!(
                value_at_path(&value, &["alarm", "severity"]),
                Some(int(2)),
                "{call_order}"
            );
        }
        let text = |v: &str| ("value".to_string(), PutLeaf::Str(v.into()));
        let (value, _) = build_field_delta(&intro, &[text("1"), text("2")]).unwrap();
        assert_eq!(
            value_at_path(&value, &["value"]),
            Some(PvField::Scalar(ScalarValue::Double(2.0)))
        );
        // More assignments than the order's stack slots.
        let many = [severity(), text("3"), text("4"), text("5"), alarm()];
        let (value, _) = build_field_delta(&intro, &many).unwrap();
        assert_eq!(value_at_path(&value, &["alarm", "severity"]), Some(int(2)));
        assert_eq!(
            value_at_path(&value, &["value"]),
            Some(PvField::Scalar(ScalarValue::Double(5.0)))
        );
    }

    /// Round-trip a built PUT value through encode/decode against its
    /// descriptor — proves the value built by `build_put_value` is
    /// wire-valid, not merely well-typed.
    fn assert_round_trips(desc: &FieldDesc, value: &PvField) {
        for order in [ByteOrder::Little, ByteOrder::Big] {
            let mut buf = Vec::new();
            encode_pv_field(value, desc, order, &mut buf).unwrap();
            let mut cur = Cursor::new(buf.as_slice());
            let decoded = decode_pv_field(desc, &mut cur, order)
                .unwrap_or_else(|e| panic!("decode failed ({order:?}): {e:?}"));
            assert_eq!(
                cur.position() as usize,
                buf.len(),
                "trailing bytes after decode"
            );
            assert_eq!(
                format!("{decoded}"),
                format!("{value}"),
                "round-trip mismatch order={order:?}"
            );
        }
    }

    fn union_desc() -> FieldDesc {
        FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("intValue".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("doubleValue".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("stringValue".into(), FieldDesc::Scalar(ScalarType::String)),
            ],
        }
    }

    /// Text is never split on a member name: pvxs `copyIn` gives the whole
    /// string to the first member it converts into (`data.cpp:708-719`).
    #[test]
    fn put_union_text_is_not_split_on_a_member_name() {
        let desc = union_desc();
        for text in ["doubleValue=2.5", "stringValue:hello world", "d:n/a"] {
            let v = build_put_value(&desc, text).unwrap();
            match &v {
                PvField::Union {
                    selector, value, ..
                } => {
                    assert_eq!(*selector, 2, "{text}");
                    assert_eq!(**value, PvField::Scalar(ScalarValue::String(text.into())));
                }
                other => panic!("expected union, got {other:?}"),
            }
            assert_round_trips(&desc, &v);
        }
    }

    #[test]
    fn put_union_implicit_first_matching_variant() {
        let desc = union_desc();
        // "7" parses as Int (the first variant) — selector 0.
        let v = build_put_value(&desc, "7").unwrap();
        match &v {
            PvField::Union { selector, .. } => assert_eq!(*selector, 0),
            other => panic!("expected union, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    /// Empty text selects the first member it converts into, as any text
    /// does; it is not a null union.
    #[test]
    fn put_union_empty_text_selects_the_string_member() {
        let desc = union_desc();
        let v = build_put_value(&desc, "").unwrap();
        match &v {
            PvField::Union {
                selector, value, ..
            } => {
                assert_eq!(*selector, 2);
                assert_eq!(**value, PvField::Scalar(ScalarValue::String("".into())));
            }
            other => panic!("expected union, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    #[test]
    fn put_union_unknown_name_falls_back_to_implicit() {
        let desc = union_desc();
        // "1:2:3" — no variant named "1"; the bare string matches the
        // String variant via implicit fallback.
        let v = build_put_value(&desc, "1:2:3").unwrap();
        match &v {
            PvField::Union {
                selector, value, ..
            } => {
                assert_eq!(*selector, 2, "string variant");
                assert_eq!(
                    **value,
                    PvField::Scalar(ScalarValue::String("1:2:3".into()))
                );
            }
            other => panic!("expected union, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    /// pvxs `put.cpp:135` stores the text with `fld.from(sv)`; an Any
    /// assigned a string holds a string (`data.cpp:668-680`), verbatim.
    #[test]
    fn put_variant_stores_the_text_as_a_string() {
        for input in ["true", "-42", "3.5", "text", "010", "0x10", " 5", ""] {
            let v = build_put_value(&FieldDesc::Variant, input).unwrap();
            match &v {
                PvField::Variant(vv) => {
                    assert_eq!(
                        vv.desc,
                        Some(FieldDesc::Scalar(ScalarType::String)),
                        "input {input:?}"
                    );
                    assert_eq!(
                        vv.value,
                        PvField::Scalar(ScalarValue::String(input.into())),
                        "input {input:?}"
                    );
                }
                other => panic!("expected variant, got {other:?}"),
            }
            assert_round_trips(&FieldDesc::Variant, &v);
        }
    }

    #[test]
    fn put_structure_array_elements() {
        let desc = FieldDesc::StructureArray {
            struct_id: "elem_t".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("flag".into(), FieldDesc::Scalar(ScalarType::Boolean)),
            ]
            .into(),
        };
        let v = build_put_value(&desc, "10; 20; 30").unwrap();
        match &v {
            PvField::StructureArray(items) => {
                assert_eq!(items.len(), 3);
                assert_eq!(
                    items[1].as_ref().unwrap().get_field("value"),
                    Some(&PvField::Scalar(ScalarValue::Int(20)))
                );
            }
            other => panic!("expected structure array, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    #[test]
    fn put_structure_array_first_scalar_leaf_when_no_value_field() {
        // Element struct has no field named "value"; the token routes
        // into the first scalar leaf — here "n", declared before the
        // non-scalar nested struct.
        let desc = FieldDesc::StructureArray {
            struct_id: "pair_t".into(),
            fields: vec![
                (
                    "meta".into(),
                    FieldDesc::Structure {
                        struct_id: "m_t".into(),
                        fields: vec![("tag".into(), FieldDesc::Scalar(ScalarType::String))].into(),
                    },
                ),
                ("n".into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let v = build_put_value(&desc, "5; 6").unwrap();
        match &v {
            PvField::StructureArray(items) => {
                assert_eq!(items.len(), 2);
                assert_eq!(
                    items[0].as_ref().unwrap().get_field("n"),
                    Some(&PvField::Scalar(ScalarValue::Int(5)))
                );
                assert_eq!(
                    items[1].as_ref().unwrap().get_field("n"),
                    Some(&PvField::Scalar(ScalarValue::Int(6)))
                );
            }
            other => panic!("expected structure array, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    #[test]
    fn put_structure_array_empty() {
        let desc = FieldDesc::StructureArray {
            struct_id: "elem_t".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        };
        let v = build_put_value(&desc, "").unwrap();
        assert!(matches!(&v, PvField::StructureArray(items) if items.is_empty()));
        assert_round_trips(&desc, &v);
    }

    #[test]
    fn put_union_array_elements() {
        let desc = FieldDesc::UnionArray {
            struct_id: String::new(),
            variants: vec![
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
                ("s".into(), FieldDesc::Scalar(ScalarType::String)),
            ],
        };
        let v = build_put_value(&desc, "1; hi; 2").unwrap();
        match &v {
            PvField::UnionArray(items) => {
                assert_eq!(items.len(), 3);
                assert_eq!(items[0].as_ref().unwrap().selector, 0);
                assert_eq!(items[1].as_ref().unwrap().selector, 1);
                assert_eq!(
                    items[2].as_ref().unwrap().selector,
                    0,
                    "bare '2' matches Int variant"
                );
            }
            other => panic!("expected union array, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    #[test]
    fn put_variant_array_elements() {
        let desc = FieldDesc::VariantArray;
        let v = build_put_value(&desc, "1, 2.5, hello").unwrap();
        match &v {
            PvField::VariantArray(items) => {
                let texts: Vec<_> = items
                    .iter()
                    .map(|i| {
                        let i = i.as_ref().unwrap();
                        assert_eq!(i.desc, Some(FieldDesc::Scalar(ScalarType::String)));
                        i.value.clone()
                    })
                    .collect();
                assert_eq!(
                    texts,
                    ["1", "2.5", "hello"].map(|t| PvField::Scalar(ScalarValue::String(t.into())))
                );
            }
            other => panic!("expected variant array, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    /// An empty item of a list keeps its place: a string takes it, a number
    /// refuses the put. Only blank text is a zero-length array.
    #[test]
    fn put_list_text_keeps_an_empty_item() {
        let int = FieldDesc::Scalar(ScalarType::Int);
        let string = FieldDesc::Scalar(ScalarType::String);
        let of = |element: &FieldDesc| {
            [
                FieldDesc::UnionArray {
                    struct_id: String::new(),
                    variants: vec![("v".into(), element.clone())],
                },
                FieldDesc::StructureArray {
                    struct_id: "elem_t".into(),
                    fields: vec![("value".into(), element.clone())].into(),
                },
            ]
        };
        let len = |v: PvField| match v {
            PvField::ScalarArray(items) => items.len(),
            PvField::UnionArray(items) => items.len(),
            PvField::VariantArray(items) => items.len(),
            PvField::StructureArray(items) => items.len(),
            other => panic!("expected an array, got {other:?}"),
        };
        let string_lists = [
            FieldDesc::ScalarArray(ScalarType::String),
            FieldDesc::VariantArray,
        ]
        .map(|d| (d, ","))
        .into_iter()
        .chain(of(&string).map(|d| (d, ";")));
        for (desc, sep) in string_lists {
            for (text, n) in [
                ("", 0),
                (" ", 0),
                ("a", 1),
                ("a,,b", 3),
                (",a", 2),
                ("a, ", 2),
            ] {
                let text = text.replace(',', sep);
                assert_eq!(
                    len(build_put_value(&desc, &text).unwrap()),
                    n,
                    "{desc:?} {text:?}"
                );
            }
        }
        let int_lists = [(FieldDesc::ScalarArray(ScalarType::Int), ",")]
            .into_iter()
            .chain(of(&int).map(|d| (d, ";")));
        for (desc, sep) in int_lists {
            assert_eq!(len(build_put_value(&desc, "").unwrap()), 0, "{desc:?}");
            let two = "1,2".replace(',', sep);
            assert_eq!(len(build_put_value(&desc, &two).unwrap()), 2, "{desc:?}");
            for text in ["1,,3", ",1", "1,"] {
                let text = text.replace(',', sep);
                let put = build_put_value(&desc, &text);
                assert!(
                    matches!(put, Err(PvaError::InvalidValue(_))),
                    "{desc:?} {text:?}: {put:?}"
                );
            }
        }
    }

    #[test]
    fn put_union_value_field_inside_structure() {
        // NT-style wrapper: { value: union, alarm: ... } — the plain value
        // lands in the `value` field, which is itself a union.
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTUnion:1.0".into(),
            fields: vec![
                ("value".into(), union_desc()),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![("severity".into(), FieldDesc::Scalar(ScalarType::Int))]
                            .into(),
                    },
                ),
            ]
            .into(),
        };
        let (v, _) = build_put_value_mode(&desc, PlainValue::Text("99"), None).unwrap();
        match &v {
            PvField::Structure(s) => match s.get_field("value") {
                Some(PvField::Union {
                    selector, value, ..
                }) => {
                    assert_eq!(*selector, 0);
                    assert_eq!(**value, PvField::Scalar(ScalarValue::Int(99)));
                }
                other => panic!("expected union in value field, got {other:?}"),
            },
            other => panic!("expected structure, got {other:?}"),
        }
        assert_round_trips(&desc, &v);
    }

    /// A marked field goes out as pvxs `copyIn` makes it of the value
    /// (`data.cpp:536-772`): an empty array of any kind clears, a structure
    /// selects the union member of its type, a scalar the first member it
    /// converts into, and an `any` takes an array whose elements all convert
    /// into its first one's type.
    #[test]
    fn put_data_frame_sends_what_copy_in_makes_of_a_marked_field() {
        let int = |x: i32| PvField::Scalar(ScalarValue::Int(x));
        let pt = |id: &str, a: &str, b: &str| FieldDesc::Structure {
            struct_id: id.into(),
            fields: vec![
                (a.into(), FieldDesc::Scalar(ScalarType::Int)),
                (b.into(), FieldDesc::Scalar(ScalarType::Int)),
            ]
            .into(),
        };
        let structs = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("p".into(), pt("p_t", "a", "b")),
                ("q".into(), pt("q_t", "x", "y")),
            ],
        };
        let scalars = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![
                ("d".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("i".into(), FieldDesc::Scalar(ScalarType::Int)),
            ],
        };
        let sent = |field: FieldDesc, value: PvField| {
            let desc = FieldDesc::Structure {
                struct_id: "s".into(),
                fields: vec![("value".into(), field.clone())].into(),
            };
            let mut s = PvStructure::new("s");
            s.fields.push(("value".into(), value));
            let mut changed = BitSet::new();
            changed.set(1);
            let frame = put_data_frame(
                1,
                2,
                ByteOrder::Little,
                &desc,
                &PvField::Structure(s),
                &changed,
            )?;
            let mut cur = Cursor::new(&frame[17..]);
            let marks = BitSet::decode(&mut cur, ByteOrder::Little).unwrap();
            match crate::pvdata::encode::decode_pv_field_with_bitset(
                &desc,
                &marks,
                0,
                &mut cur,
                ByteOrder::Little,
            )
            .unwrap()
            {
                PvField::Structure(mut s) => Ok(s.fields.remove(0).1),
                other => panic!("not a structure: {other:?}"),
            }
        };
        let empty = || PvField::ScalarArray(Vec::new());
        let mut q = PvStructure::new("");
        q.fields.push(("x".into(), int(1)));
        q.fields.push(("y".into(), int(2)));
        let mut q_sent = q.clone();
        q_sent.struct_id = "q_t".into();
        let cases = [
            (
                "empty into struct[]",
                sent(
                    FieldDesc::StructureArray {
                        struct_id: "p_t".into(),
                        fields: Vec::new().into(),
                    },
                    empty(),
                ),
                PvField::StructureArray(Vec::new()),
            ),
            (
                "empty into union[]",
                sent(
                    FieldDesc::UnionArray {
                        struct_id: String::new(),
                        variants: Vec::new(),
                    },
                    empty(),
                ),
                PvField::UnionArray(Vec::new()),
            ),
            (
                "structure into a union of structures",
                sent(structs, PvField::Structure(q)),
                PvField::Union {
                    selector: 1,
                    variant_name: "q".into(),
                    value: Box::new(PvField::Structure(q_sent)),
                },
            ),
            (
                "int into a union of double and int",
                sent(scalars, int(1)),
                PvField::Union {
                    selector: 0,
                    variant_name: "d".into(),
                    value: Box::new(PvField::Scalar(ScalarValue::Double(1.0))),
                },
            ),
        ];
        let mut wrong = Vec::new();
        for (what, got, want) in cases {
            match got {
                Ok(got) if got == want => {}
                got => wrong.push(format!("{what}: {got:?}")),
            }
        }
        let mixed = PvField::ScalarArray(vec![
            ScalarValue::Double(1.0),
            ScalarValue::String("x".into()),
        ]);
        match sent(FieldDesc::Variant, mixed) {
            Err(PvaError::InvalidValue(_)) => {}
            got => wrong.push(format!("mixed array into an any: {got:?}")),
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// A marked leaf whose value does not convert into its field is
    /// refused, where the encoder sent a zero or an empty array; pvxs
    /// `copyIn` throws `NoConvert` (`data.cpp:442-463`, `:614-659`). One
    /// that converts goes out converted, and an unmarked one is not read.
    #[test]
    fn put_data_frame_refuses_a_marked_leaf_that_does_not_convert() {
        let desc = FieldDesc::Structure {
            struct_id: "s".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                ("arr".into(), FieldDesc::ScalarArray(ScalarType::Int)),
            ]
            .into(),
        };
        let frame = |value: PvField, arr: PvField, bit: usize| {
            let mut s = PvStructure::new("s");
            s.fields.push(("value".into(), value));
            s.fields.push(("arr".into(), arr));
            let mut changed = BitSet::new();
            changed.set(bit);
            put_data_frame(
                1,
                2,
                ByteOrder::Little,
                &desc,
                &PvField::Structure(s),
                &changed,
            )
        };
        let text = |t: &str| PvField::Scalar(ScalarValue::String(t.into()));
        let ints = PvField::ScalarArray(vec![ScalarValue::Int(1)]);
        let refused = [
            ("text into a double", frame(text("abc"), ints.clone(), 1)),
            ("scalar into an int[]", frame(text("1"), text("1"), 2)),
            (
                "unparsable element",
                frame(
                    text("1"),
                    PvField::ScalarArray(vec![ScalarValue::String("x".into())]),
                    2,
                ),
            ),
        ];
        for (what, got) in refused {
            assert!(
                matches!(got, Err(PvaError::InvalidValue(_))),
                "{what}: {got:?}"
            );
        }
        frame(PvField::Scalar(ScalarValue::Int(3)), text("unread"), 1).unwrap();
        frame(text("2.5"), ints, 1).unwrap();
    }

    /// The PUT EXEC DATA frame encodes a BitSet *delta* — only the fields
    /// whose bit is set — so a pvxs server's `from_wire_valid`
    /// (serverget.cpp:451) decodes the exact bytes the client emitted; a
    /// full structure under a `value`-only BitSet desyncs that decode.
    #[test]
    fn put_data_frame_bitset_matches_encoded_field_set() {
        use crate::pvdata::encode::decode_pv_field_with_bitset;

        // NT-style wrapper with several non-`value` siblings.
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![
                ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
                (
                    "alarm".into(),
                    FieldDesc::Structure {
                        struct_id: "alarm_t".into(),
                        fields: vec![
                            ("severity".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("status".into(), FieldDesc::Scalar(ScalarType::Int)),
                            ("message".into(), FieldDesc::Scalar(ScalarType::String)),
                        ]
                        .into(),
                    },
                ),
                (
                    "timeStamp".into(),
                    FieldDesc::Structure {
                        struct_id: "time_t".into(),
                        fields: vec![
                            (
                                "secondsPastEpoch".into(),
                                FieldDesc::Scalar(ScalarType::Long),
                            ),
                            ("nanoseconds".into(), FieldDesc::Scalar(ScalarType::Int)),
                        ]
                        .into(),
                    },
                ),
            ]
            .into(),
        };
        let (value, _) = build_put_value_mode(&desc, PlainValue::Text("42.5"), None).unwrap();

        // Same BitSet the PUT ops build: only the `value` bit.
        let mut changed = BitSet::new();
        let value_bit = desc.bit_for_path("value").expect("value bit");
        changed.set(value_bit);

        for order in [ByteOrder::Little, ByteOrder::Big] {
            // Delta encode — what op_put_inner / op_put_value now emit.
            let mut delta = Vec::new();
            encode_pv_field_with_bitset(&value, &desc, &changed, 0, order, &mut delta).unwrap();

            // Full encode — the previous (buggy) emission.
            let mut full = Vec::new();
            encode_pv_field(&value, &desc, order, &mut full).unwrap();

            // The delta must be strictly smaller — siblings are omitted.
            assert!(
                delta.len() < full.len(),
                "delta ({}) must omit unmarked fields vs full ({}), order={order:?}",
                delta.len(),
                full.len()
            );

            // Decoding the delta with the SAME BitSet must consume every
            // byte and reproduce the marked field — this is exactly the
            // pvxs `from_wire_valid` contract.
            let mut cur = Cursor::new(delta.as_slice());
            let decoded = decode_pv_field_with_bitset(&desc, &changed, 0, &mut cur, order)
                .unwrap_or_else(|e| panic!("delta decode failed ({order:?}): {e:?}"));
            assert_eq!(
                cur.position() as usize,
                delta.len(),
                "BitSet-driven decode left trailing bytes, order={order:?}"
            );
            match &decoded {
                PvField::Structure(s) => {
                    assert_eq!(
                        s.get_field("value"),
                        Some(&PvField::Scalar(ScalarValue::Double(42.5))),
                        "value field mismatch, order={order:?}"
                    );
                }
                other => panic!("expected structure, got {other:?}"),
            }
        }
    }

    // ---- raw monitor control-frame classification ----------
    //
    // `classify_raw_monitor_frame` is the single owner of that policy: a
    // frame shorter than `ioid + subcmd`, and a FINISH whose required Status
    // fails to decode, are both `Invalid` (circuit-fatal), never a skip or a
    // clean end-of-stream.

    #[test]
    fn bfr11_too_short_frame_is_invalid_decode() {
        // < 5 bytes: no room for ioid (4) + subcmd (1).
        match classify_raw_monitor_frame(&[0, 0, 0], ByteOrder::Little) {
            RawMonitorFrameKind::Invalid(PvaError::Decode(msg)) => {
                assert!(msg.contains("too short"), "msg: {msg}");
            }
            other => panic!("too-short frame must be Invalid(Decode), got {other:?}"),
        }
    }

    #[test]
    fn bfr11_finish_truncated_status_is_invalid_decode() {
        // subcmd 0x10 (FINISH) but NO status bytes after it → the
        // required Status cannot decode.
        let payload = [0u8, 0, 0, 0, 0x10];
        match classify_raw_monitor_frame(&payload, ByteOrder::Little) {
            RawMonitorFrameKind::Invalid(PvaError::Decode(msg)) => {
                assert!(msg.contains("FINISH status"), "msg: {msg}");
            }
            other => panic!("truncated FINISH status must be Invalid(Decode), got {other:?}"),
        }
    }

    #[test]
    fn bfr11_finish_success_status_is_clean_end() {
        let mut payload = vec![0u8, 0, 0, 0, 0x10];
        crate::proto::Status::ok().write_into(ByteOrder::Little, &mut payload);
        assert!(matches!(
            classify_raw_monitor_frame(&payload, ByteOrder::Little),
            RawMonitorFrameKind::FinishOk
        ));
    }

    /// R6-35: a FINISH frame whose Status is followed by more bytes carries one
    /// last monitor update. pvxs decodes it (`clientmon.cpp:557-566`:
    /// `else if(!final || !M.empty())`) and queues it before the `Finished()`
    /// marker, so the raw-forwarding loop must relay that body downstream
    /// instead of dropping the frame as a bare end-of-stream.
    #[test]
    fn finish_with_a_trailing_update_carries_a_body() {
        let mut payload = vec![0u8, 0, 0, 0, 0x10];
        crate::proto::Status::ok().write_into(ByteOrder::Little, &mut payload);
        let status_end = payload.len();
        // changed | value | overrun — opaque to this loop, relayed verbatim.
        payload.extend_from_slice(&[0x01, 0x02, 0x2a, 0x00]);
        match classify_raw_monitor_frame(&payload, ByteOrder::Little) {
            RawMonitorFrameKind::FinishData { body_start } => {
                assert_eq!(body_start, status_end);
                assert_eq!(&payload[body_start..], &[0x01, 0x02, 0x2a, 0x00]);
            }
            other => panic!("FINISH with a trailing update must be FinishData, got {other:?}"),
        }
    }

    /// The boundary either side of it: a FINISH with NOTHING after the Status is
    /// still the plain end-of-stream, not a zero-length body.
    #[test]
    fn finish_with_no_trailing_bytes_stays_a_clean_end() {
        let mut payload = vec![0u8, 0, 0, 0, 0x10];
        crate::proto::Status::ok().write_into(ByteOrder::Little, &mut payload);
        assert!(matches!(
            classify_raw_monitor_frame(&payload, ByteOrder::Little),
            RawMonitorFrameKind::FinishOk
        ));
    }

    /// A FINISH whose Status DECODES but reports an error is a remote error on
    /// a well-formed frame, not a wire fault: pvxs hands the subscription a
    /// `RemoteError` and leaves the circuit up (clientmon.cpp:612-614). It must
    /// classify as `FinishError`, NOT `Invalid` — an `Invalid` here would take
    /// the whole circuit (and every other channel on it) down over one
    /// subscription's error status.
    #[test]
    fn bfr11_finish_error_status_is_op_local_finish_error() {
        let mut payload = vec![0u8, 0, 0, 0, 0x10];
        crate::proto::Status::error("boom".to_string()).write_into(ByteOrder::Little, &mut payload);
        match classify_raw_monitor_frame(&payload, ByteOrder::Little) {
            // The peer's own Status, not a rendering of it — a forwarding
            // gateway sends it downstream unchanged (R18-27).
            RawMonitorFrameKind::FinishError(PvaError::RemoteError(st)) => {
                assert_eq!(st, crate::proto::Status::error("boom".to_string()));
            }
            other => panic!("non-success FINISH must be FinishError, got {other:?}"),
        }
    }

    #[test]
    fn bfr11_data_frame_is_data() {
        // subcmd 0x00 = DATA, with a body trailing the header.
        let payload = [0u8, 0, 0, 0, 0x00, 1, 2, 3];
        assert!(matches!(
            classify_raw_monitor_frame(&payload, ByteOrder::Little),
            RawMonitorFrameKind::Data
        ));
    }

    /// A second INIT
    /// (`subcmd & 0x08`) on a running raw monitor is a state-machine
    /// violation: pvxs faults the buffer and resets the connection
    /// (clientmon.cpp:589-605). The classifier must surface it as
    /// `Invalid`, never swallow it as a benign skipped control frame.
    #[test]
    fn raw_monitor_second_init_is_invalid_protocol() {
        // subcmd 0x08 (INIT) with a trailing body (Status + descriptor
        // shape) — irrelevant, since the frame is rejected on the subcmd.
        let payload = [0u8, 0, 0, 0, 0x08, 0xff, 0x00];
        match classify_raw_monitor_frame(&payload, ByteOrder::Little) {
            RawMonitorFrameKind::Invalid(PvaError::Protocol(msg)) => {
                assert!(msg.contains("INIT"), "msg: {msg}");
            }
            other => panic!("second INIT must be Invalid(Protocol), got {other:?}"),
        }
    }

    /// Structural. A
    /// server emits only DATA (0x00), INIT (0x08), and FINISH (0x10) on a
    /// monitor stream (servermon.cpp:133-149); START/STOP/ACK are
    /// client->server only. An unexpected subcmd is a protocol violation,
    /// not a benign skip, matching
    /// pvxs's decode-fault + reset on an out-of-state monitor frame.
    #[test]
    fn raw_monitor_unexpected_subcmd_is_invalid_protocol() {
        // subcmd 0x04 (STOP) is a client->server control byte; a server
        // never sends it on the monitor stream.
        let payload = [0u8, 0, 0, 0, 0x04];
        match classify_raw_monitor_frame(&payload, ByteOrder::Little) {
            RawMonitorFrameKind::Invalid(PvaError::Protocol(msg)) => {
                assert!(msg.contains("unexpected subcmd"), "msg: {msg}");
            }
            other => panic!("unexpected subcmd must be Invalid(Protocol), got {other:?}"),
        }
    }

    #[test]
    fn ack_threshold_is_half_window_clamped_to_one() {
        // pvxs default ackAt = queueSize/2, clamped to [1, queueSize].
        assert_eq!(ack_threshold(1), 1); // 1/2 = 0 -> max(1, 0)
        assert_eq!(ack_threshold(2), 1);
        assert_eq!(ack_threshold(4), 2); // the DEFAULT_PIPELINE_SIZE case
        assert_eq!(ack_threshold(8), 4);
        assert_eq!(ack_threshold(33), 16);
    }

    fn opts(pairs: &[(&str, &str)]) -> Vec<(String, crate::pvdata::ScalarValue)> {
        // The parsed-text option form: every value is string-typed.
        // `from_record_options` normalises typed and string options
        // through `to_string()`, so these still exercise the same paths.
        pairs
            .iter()
            .map(|(k, v)| {
                (
                    k.to_string(),
                    crate::pvdata::ScalarValue::String(v.to_string().into()),
                )
            })
            .collect()
    }

    /// An option given twice goes out at its last value, so the window the
    /// client keeps is that one's too.
    #[test]
    fn a_repeated_record_option_counts_at_its_last_value() {
        let flow = |pairs: &[(&str, &str)]| {
            let f = MonitorFlow::from_record_options(&opts(pairs), DEFAULT_PIPELINE_SIZE);
            (f.pipeline, f.queue_size, f.ack_at)
        };
        assert_eq!(
            flow(&[
                ("pipeline", "false"),
                ("queueSize", "16"),
                ("ackAny", "4"),
                ("pipeline", "true"),
                ("queueSize", "8"),
                ("ackAny", "2"),
            ]),
            (true, 8, 2)
        );
        // The last value stands alone: one that says nothing leaves the
        // default, not the value before it.
        assert_eq!(
            flow(&[("queueSize", "16"), ("queueSize", "many")]),
            flow(&[])
        );
    }

    /// A custom monitor pvRequest's pipeline
    /// options must drive the wire pipeline bit / `nack` trailer and ACK
    /// cadence — not the client's fixed builder window. Boundary cases
    /// from the finding, plus the pvxs `clientmon.cpp:761-808` defaults.
    #[test]
    fn monitor_flow_from_record_options_matches_pvxs() {
        // pipeline=true,queueSize=16,ackAny=75% → window 16, ackAt 12.
        let f = MonitorFlow::from_record_options(
            &opts(&[("pipeline", "true"), ("queueSize", "16"), ("ackAny", "75%")]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert!(f.pipeline);
        assert_eq!(f.queue_size, 16);
        assert_eq!(f.ack_at, 12); // 0.75 * 16

        // pipeline=true,queueSize=2 → window 2, ackAt = 2/2 = 1.
        let f = MonitorFlow::from_record_options(
            &opts(&[("pipeline", "true"), ("queueSize", "2")]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert!(f.pipeline);
        assert_eq!(f.queue_size, 2);
        assert_eq!(f.ack_at, 1);

        // pipeline=false → no trailer and no ACK, but the queue depth is
        // still resolved: pvxs's `queueSize` block sits outside any pipeline
        // gate (clientmon.cpp:761-773) and its value is what `stats()` reports
        // as `limitQueue` (:156).
        let f = MonitorFlow::from_record_options(&opts(&[("pipeline", "false")]), 4);
        assert!(!f.pipeline);
        assert_eq!(f.queue_size, 4, "the builder default depth still stands");

        // No pipeline option at all → pvxs default false, and an explicit
        // queueSize is STILL honored (it is the client's queue depth, and it
        // travels in the pvRequest as the server's squash depth).
        let f = MonitorFlow::from_record_options(&opts(&[("queueSize", "16")]), 4);
        assert!(!f.pipeline);
        assert_eq!(f.queue_size, 16);

        // pipeline=true, no queueSize → builder default window.
        let f = MonitorFlow::from_record_options(&opts(&[("pipeline", "true")]), 8);
        assert!(f.pipeline);
        assert_eq!(f.queue_size, 8);
        assert_eq!(f.ack_at, 4);

        // pipeline=true, invalid queueSize=1 (< 2) → builder default.
        let f = MonitorFlow::from_record_options(
            &opts(&[("pipeline", "true"), ("queueSize", "1")]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert!(f.pipeline);
        assert_eq!(f.queue_size, DEFAULT_PIPELINE_SIZE);

        // ackAny as an absolute count is honored and clamped to window.
        let f = MonitorFlow::from_record_options(
            &opts(&[("pipeline", "true"), ("queueSize", "8"), ("ackAny", "2")]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert_eq!(f.ack_at, 2);
        let f = MonitorFlow::from_record_options(
            &opts(&[("pipeline", "true"), ("queueSize", "4"), ("ackAny", "99")]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert_eq!(f.ack_at, 4); // clamp to queue_size

        // The percentage is `parseTo<double>` (clientmon.cpp:801): a hex
        // float is 25%, so ackAt 2 of 8 rather than the 8/2 fallback.
        let f = MonitorFlow::from_record_options(
            &opts(&[
                ("pipeline", "true"),
                ("queueSize", "8"),
                ("ackAny", "0x19%"),
            ]),
            DEFAULT_PIPELINE_SIZE,
        );
        assert_eq!(f.ack_at, 2);
    }

    /// On the default (no-custom-request) path the builder window is the
    /// single source of truth.
    #[test]
    fn monitor_flow_window_preserves_default_behavior() {
        let f = MonitorFlow::window(0);
        assert!(!f.pipeline);

        let f = MonitorFlow::window(4);
        assert!(f.pipeline);
        assert_eq!(f.queue_size, 4);
        assert_eq!(f.ack_at, ack_threshold(4));
    }

    /// `pipeline_size(1)` must not put a pipelined `queueSize=1` on the wire:
    /// pvxs and this crate's server refuse it (`servermon.cpp:533-540`).
    #[test]
    fn monitor_flow_window_of_one_is_raised_to_the_default_depth() {
        let f = MonitorFlow::window(1);
        assert!(f.pipeline);
        assert_eq!(f.queue_size, DEFAULT_PIPELINE_SIZE);
        assert_eq!(f.ack_at, ack_threshold(DEFAULT_PIPELINE_SIZE));
    }

    /// Build a decoded pvRequest VALUE carrying `record._options.<pairs>`,
    /// the shape the gateway forwards into the raw-frame monitor path.
    fn pv_request_with_options(pairs: &[(&str, PvField)]) -> PvField {
        use crate::pvdata::PvStructure;
        let options_value = PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: pairs
                .iter()
                .map(|(k, v)| (k.to_string(), v.clone()))
                .collect(),
        });
        let record_value = PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: vec![("_options".to_string(), options_value)],
        });
        PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: vec![("record".to_string(), record_value)],
        })
    }

    /// The raw-frame monitor path must derive its `MonitorFlow` from the
    /// forwarded request's own `record._options` — including TYPED values a
    /// pvxs builder client sends (`Boolean`/`UInt`), not just the parsed
    /// string form — so the wire pipeline/queueSize and the ACK cadence
    /// share one origin. `ackAny=75%` of 16 → ackAt 12 (pvxs parity).
    #[test]
    fn record_options_from_request_extracts_typed_pipeline_options() {
        let req = pv_request_with_options(&[
            ("pipeline", PvField::Scalar(ScalarValue::Boolean(true))),
            ("queueSize", PvField::Scalar(ScalarValue::UInt(16))),
            ("ackAny", PvField::Scalar(ScalarValue::String("75%".into()))),
        ]);
        let extracted = record_options_from_request(&req);
        assert_eq!(
            extracted.len(),
            3,
            "all three scalar options must be extracted"
        );
        let flow = MonitorFlow::from_record_options(&extracted, 4);
        assert!(flow.pipeline);
        assert_eq!(flow.queue_size, 16);
        assert_eq!(flow.ack_at, 12);
    }

    /// A forwarded plain monitor request (no `record._options`) must
    /// extract nothing and derive a plain (non-pipeline) flow — pvxs
    /// servers enable pipeline only from the pvRequest, so the client must
    /// not send a `nack` trailer / ACKs the server would ignore. The queue
    /// depth is still the caller's default (pvxs `SubscriptionImpl` seeds
    /// `queueSize=4` and only `pipeline` gates the trailer).
    #[test]
    fn record_options_from_request_plain_request_yields_no_pipeline() {
        let req = PvField::Structure(crate::pvdata::PvStructure {
            struct_id: String::new(),
            fields: vec![],
        });
        assert!(record_options_from_request(&req).is_empty());
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert!(!flow.pipeline);
        assert_eq!(flow.queue_size, 4);
    }

    /// A forwarded request naming `queueSize` but NOT `pipeline` must stay
    /// plain (pvxs `clientmon.cpp` defaults `pipeline` false): the gateway
    /// forwarding such a request opens a plain upstream monitor, not a
    /// pipelined one driven by the client's builder default. The depth it
    /// asks for is still honored — `queueSize` is parsed outside the
    /// `pipeline` gate in pvxs (clientmon.cpp:761-773).
    #[test]
    fn record_options_queue_size_without_pipeline_stays_plain() {
        let req = pv_request_with_options(&[("queueSize", PvField::Scalar(ScalarValue::UInt(16)))]);
        let extracted = record_options_from_request(&req);
        assert_eq!(extracted.len(), 1);
        let flow = MonitorFlow::from_record_options(&extracted, 4);
        assert!(!flow.pipeline);
        assert_eq!(flow.queue_size, 16);
    }

    /// The option values are CONVERTED (pvxs `Value::as<T>()`), not
    /// string-matched against a display-normalized rendering.
    #[test]
    fn record_options_convert_like_pvxs_value_as() {
        // `pipeline` goes through `as(bool)`: any non-zero integer or real is
        // true.
        for truthy in [
            ScalarValue::Int(2),
            ScalarValue::Int(-1),
            ScalarValue::Double(0.5),
            ScalarValue::UByte(7),
        ] {
            let req = pv_request_with_options(&[("pipeline", PvField::Scalar(truthy.clone()))]);
            let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
            assert!(flow.pipeline, "{truthy:?} must convert to pipeline=true");
        }
        // ... and a zero of any storage is false (negative control).
        for falsy in [ScalarValue::Int(0), ScalarValue::Double(0.0)] {
            let req = pv_request_with_options(&[("pipeline", PvField::Scalar(falsy.clone()))]);
            let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
            assert!(!flow.pipeline, "{falsy:?} must convert to pipeline=false");
        }

        // `queueSize` goes through `as(uint32)`: strings are base-0 (so `0x10`
        // is 16, matching `stoull(s, &idx, 0)`), and reals truncate.
        let req = pv_request_with_options(&[(
            "queueSize",
            PvField::Scalar(ScalarValue::String("0x10".into())),
        )]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.queue_size, 16, "string queueSize is base-0 like pvxs");

        let req =
            pv_request_with_options(&[("queueSize", PvField::Scalar(ScalarValue::Double(8.5)))]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.queue_size, 8, "real queueSize truncates like a C cast");

        // An unconvertible `queueSize` falls back to the caller's default —
        // pvxs's `catch(std::exception&)` around the conversion (:769-772).
        let req = pv_request_with_options(&[(
            "queueSize",
            PvField::Scalar(ScalarValue::String("garbage".into())),
        )]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.queue_size, 4);

        // `ackAny` percent syntax applies ONLY to String storage
        // (clientmon.cpp:783 checks `ackAny.type()==TypeCode::String` first);
        // every other storage is an absolute count via `as(uint32)`.
        let req = pv_request_with_options(&[
            ("queueSize", PvField::Scalar(ScalarValue::UInt(16))),
            ("ackAny", PvField::Scalar(ScalarValue::UInt(2))),
        ]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.ack_at, 2);

        // A typed real ackAny converts too.
        let req = pv_request_with_options(&[
            ("queueSize", PvField::Scalar(ScalarValue::UInt(16))),
            ("ackAny", PvField::Scalar(ScalarValue::Double(3.0))),
        ]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.ack_at, 3);

        // Unconvertible `ackAny` → pvxs's `ackAt = queueSize/2` fallback,
        // clamped into [1, queueSize].
        let req = pv_request_with_options(&[
            ("queueSize", PvField::Scalar(ScalarValue::UInt(16))),
            (
                "ackAny",
                PvField::Scalar(ScalarValue::String("junk".into())),
            ),
        ]);
        let flow = MonitorFlow::from_record_options(&record_options_from_request(&req), 4);
        assert_eq!(flow.ack_at, 8);
    }

    fn idle_sub_state() -> Arc<SubscriptionState> {
        Arc::new(SubscriptionState::new(0))
    }

    /// A monitor loop parked in
    /// `stream.recv().await` waits on `cancel` via `select!`. The single
    /// teardown owner must wake it. Model the loop's wait with a task
    /// that only awaits `cancel.notified()`; `teardown()` must make it
    /// return promptly instead of hanging forever.
    #[epics_macros_rs::epics_test]
    async fn teardown_wakes_a_parked_monitor_loop() {
        let state = idle_sub_state();
        let task_state = state.clone();
        let task = crate::test_reactor().spawn(async move {
            task_state.cancel.notified().await;
        });
        // Give the task a chance to reach `.notified().await`.
        epics_base_rs::runtime::task::yield_now().await;
        state.teardown();
        epics_base_rs::runtime::task::timeout(std::time::Duration::from_secs(1), task)
            .await
            .expect("parked loop must wake on teardown, not hang")
            .expect("loop task panicked");
        assert!(
            state.stop.load(std::sync::atomic::Ordering::Relaxed),
            "teardown must set the terminal stop flag"
        );
    }

    /// `Notify` stores a single permit, so a cancel that races ahead of
    /// the loop reaching its `select!` is not lost: a later `notified()`
    /// completes immediately. Without this guarantee `stop_sync()` issued
    /// on a not-yet-parked loop could still hang.
    #[epics_macros_rs::epics_test]
    async fn teardown_before_park_is_not_lost() {
        let state = idle_sub_state();
        state.teardown(); // notify_one() with no waiter -> stored permit.
        epics_base_rs::runtime::task::timeout(
            std::time::Duration::from_secs(1),
            state.cancel.notified(),
        )
        .await
        .expect("stored cancel permit must satisfy a later notified()");
    }

    /// `teardown()` is the shared owner for `stop()`, `stop_sync()`, and
    /// `Drop`; calling it more than once (e.g. `stop_sync` then `Drop`)
    /// must be a harmless no-op.
    #[epics_macros_rs::epics_test]
    async fn teardown_is_idempotent() {
        let state = idle_sub_state();
        state.teardown();
        state.teardown();
        assert!(state.stop.load(std::sync::atomic::Ordering::Relaxed));
        assert!(state.control.lock().op.is_none());
    }

    fn dummy_monitor_frame() -> Frame {
        let payload = vec![0u8; 4];
        let header = PvaHeader::application(
            true,
            ByteOrder::Little,
            Command::Monitor.code(),
            payload.len() as u32,
        );
        Frame {
            header,
            payload: payload.into(),
        }
    }

    /// The MONITOR INIT receive is the await between `register_ioid_monitor`
    /// and publishing the op. A `stop_sync()`/teardown issued while the
    /// server withholds the INIT reply must complete the cancel promptly
    /// (return `Cancelled`) rather than hang the spawned monitor task
    /// forever.
    #[epics_macros_rs::epics_test]
    async fn recv_monitor_init_cancels_on_teardown_during_wait() {
        let state = idle_sub_state();
        let task_state = Some(state.clone());
        let (tx, rx) = super::super::monitor_queue::MonitorSink::new(
            4,
            false,
            &super::super::monitor_queue::DeliveryFence::new(),
        );
        let task =
            crate::test_reactor().spawn(async move { recv_monitor_init(&task_state, &rx).await });
        // Let the task reach its `select!` (silent-but-open server).
        epics_base_rs::runtime::task::yield_now().await;
        state.teardown();
        let out = epics_base_rs::runtime::task::timeout(std::time::Duration::from_secs(1), task)
            .await
            .expect("INIT recv must wake on teardown, not hang on a silent server")
            .expect("task panicked");
        assert!(
            matches!(out, MonitorInit::Cancelled),
            "a teardown during the INIT wait must yield Cancelled"
        );
        // Keep the sender alive until here so the stream modelled an open
        // (silent) server, not a closed one.
        drop(tx);
    }

    /// A teardown that races just ahead of the INIT receive sets `stop`
    /// before the loop reaches the await; the pre-check must short-circuit
    /// to `Cancelled` WITHOUT consuming a reply that may already be queued.
    #[epics_macros_rs::epics_test]
    async fn recv_monitor_init_cancels_when_stop_preset() {
        let state = idle_sub_state();
        state.stop.store(true, Ordering::Relaxed);
        let opt = Some(state.clone());
        let (tx, rx) = super::super::monitor_queue::MonitorSink::new(
            4,
            false,
            &super::super::monitor_queue::DeliveryFence::new(),
        );
        tx.push(dummy_monitor_frame()); // a reply is even available
        match recv_monitor_init(&opt, &rx).await {
            MonitorInit::Cancelled => {}
            _ => panic!("a preset stop must short-circuit to Cancelled"),
        }
        assert_eq!(
            rx.counters().2,
            1,
            "preset stop must not consume the queued INIT reply"
        );
    }

    /// The happy path: a queued INIT reply is delivered as `Reply`.
    #[epics_macros_rs::epics_test]
    async fn recv_monitor_init_returns_reply_when_frame_arrives() {
        let state = Some(idle_sub_state());
        let (tx, rx) = super::super::monitor_queue::MonitorSink::new(
            4,
            false,
            &super::super::monitor_queue::DeliveryFence::new(),
        );
        tx.push(dummy_monitor_frame());
        match recv_monitor_init(&state, &rx).await {
            MonitorInit::Reply(_) => {}
            _ => panic!("a queued INIT reply must yield Reply"),
        }
    }

    /// A frame stream closed before any reply is `Lost` (connection lost),
    /// distinct from a cancel — the caller maps it to ConnectionLost and
    /// lets the reconnect loop retry.
    #[epics_macros_rs::epics_test]
    async fn recv_monitor_init_lost_when_stream_closed() {
        let state = Some(idle_sub_state());
        let (tx, rx) = super::super::monitor_queue::MonitorSink::new(
            4,
            false,
            &super::super::monitor_queue::DeliveryFence::new(),
        );
        drop(tx); // server connection gone, no reply will arrive
        match recv_monitor_init(&state, &rx).await {
            MonitorInit::Lost => {}
            _ => panic!("a closed stream before the reply must yield Lost"),
        }
    }

    /// The no-handle path (plain `op_monitor`, `state == None`) cannot be
    /// cancelled, so it still simply awaits and delivers the reply.
    #[epics_macros_rs::epics_test]
    async fn recv_monitor_init_no_handle_awaits_reply() {
        let state: Option<Arc<SubscriptionState>> = None;
        let (tx, rx) = super::super::monitor_queue::MonitorSink::new(
            4,
            false,
            &super::super::monitor_queue::DeliveryFence::new(),
        );
        tx.push(dummy_monitor_frame());
        match recv_monitor_init(&state, &rx).await {
            MonitorInit::Reply(_) => {}
            _ => panic!("the no-handle path must still deliver the reply"),
        }
    }

    #[test]
    fn rpc_arg_null_encodes_single_null_type_tag() {
        // pvxs dataencode.cpp:30-35 — a null FieldDesc* is the single
        // 0xff byte; clientget.cpp:307-311 omits the value body. The
        // server's decode_rpc_exec_arg reads exactly this as a
        // top-level null argument.
        let out = encode_rpc_exec_arg(&RpcArg::Null, ByteOrder::Little).unwrap();
        assert_eq!(
            out,
            vec![0xff],
            "null RPC arg must be exactly the 0xff null-type tag with no value body"
        );
    }

    #[test]
    fn rpc_arg_typed_encodes_type_then_full_value() {
        let desc = FieldDesc::Scalar(ScalarType::Int);
        let value = PvField::Scalar(ScalarValue::Int(7));
        let got = encode_rpc_exec_arg(
            &RpcArg::Typed {
                desc: &desc,
                value: &value,
            },
            ByteOrder::Little,
        )
        .unwrap();
        let mut want = Vec::new();
        encode_type_desc(&desc, ByteOrder::Little, &mut want);
        encode_pv_field(&value, &desc, ByteOrder::Little, &mut want).unwrap();
        assert_eq!(
            got, want,
            "typed RPC arg must serialize as type(arg) + full_value(arg)"
        );
        assert_ne!(
            got,
            vec![0xff],
            "a typed arg must not collapse to the null tag"
        );
    }

    #[test]
    fn rpc_top_level_null_is_distinct_from_present_any_null() {
        // The finding's invariant: a top-level null argument (0xff) is
        // a different wire shape than a present `any` whose selected
        // value is null (variant tag 0x82, then the inner any-null
        // marker). Providers can tell the two apart.
        let null_arg = encode_rpc_exec_arg(&RpcArg::Null, ByteOrder::Little).unwrap();

        let variant_desc = FieldDesc::Variant;
        let variant_null = build_put_value(&FieldDesc::Variant, "").unwrap();
        let any_arg = encode_rpc_exec_arg(
            &RpcArg::Typed {
                desc: &variant_desc,
                value: &variant_null,
            },
            ByteOrder::Little,
        )
        .unwrap();

        assert_eq!(null_arg, vec![0xff]);
        assert_ne!(
            any_arg, null_arg,
            "present any-null must not collapse to the top-level 0xff null tag"
        );
        assert_eq!(
            any_arg.first(),
            Some(&0x82),
            "a present any starts with the variant type tag, not 0xff"
        );
    }

    /// A GET that ends in a DESTROY counts the DESTROY in its channel's
    /// transmit bytes, as pvxs's `GPROp` does (clientget.cpp:339). A GET that
    /// succeeds keeps its op for the next GET with its request and sends
    /// none; a kept op the cache drops is cancelled, which pvxs leaves
    /// uncounted (`_cancel`, clientget.cpp:198-204).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_destroyed_get_counts_its_destroy_in_the_channel_tx() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let pv = SharedPV::build_mailbox();
        pv.open(
            desc,
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("OPS:GET", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let chan_tx = || {
            let r = client.report_zeroed(true);
            r.connections[0]
                .channels
                .iter()
                .find(|c| c.name == "OPS:GET")
                .expect("the channel is on the connection")
                .bytes_tx
        };

        // Connects the channel and keeps the fields GET's op.
        client.pvget_fields("OPS:GET", &["value"]).await.unwrap();
        chan_tx();

        // Frame lengths do not depend on the byte order or the ids.
        let codec = PvaCodec { big_endian: false };
        let exec = codec.build_get(0, 0).len();
        let destroy = codec.build_destroy_request(0, 0).len();

        client.pvget_fields("OPS:GET", &["value"]).await.unwrap();
        assert_eq!(chan_tx(), exec as u64);

        client.pvget("OPS:GET").await.unwrap();
        let init = codec.build_get_init(0, 0, sentinel_all_fields()).len();
        assert_eq!(chan_tx(), (init + exec) as u64);

        let refused = client.pvget_fields("OPS:GET", &["nosuch"]).await;
        let init = codec
            .build_get_init(0, 0, &build_pv_request_fields(&["nosuch"], false))
            .len();
        assert!(refused.is_err(), "{refused:?}");
        assert_eq!(chan_tx(), (init + destroy) as u64);
    }

    /// A request given with a type is held to that type.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_rpc_request_not_of_its_type_is_refused() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::new();
        pv.on_rpc(|_, desc, arg| Ok((desc, arg)));
        let source = SharedSource::new();
        source.add("OPS:RPC", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();

        let double = FieldDesc::Scalar(ScalarType::Double);
        let arg = PvField::Scalar(ScalarValue::Double(2.5));
        let request = |held| PvField::Union {
            selector: 0,
            variant_name: "a".into(),
            value: Box::new(held),
        };
        let desc = FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![("a".into(), double.clone())],
        };
        client
            .pvrpc_with_request("OPS:RPC", &desc, &request(arg.clone()), &double, &arg)
            .await
            .unwrap();
        let not_a_number = PvField::Scalar(ScalarValue::String("x".into()));
        let refused = client
            .pvrpc_with_request("OPS:RPC", &desc, &request(not_a_number), &double, &arg)
            .await;
        assert!(
            matches!(refused, Err(PvaError::InvalidValue(_))),
            "{refused:?}"
        );
    }

    /// An RPC argument arrives with all it holds, converted to its type, or
    /// is refused.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_rpc_argument_arrives_converted_or_is_refused() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::new();
        pv.on_rpc(|_, desc, arg| Ok((desc, arg)));
        let source = SharedSource::new();
        source.add("OPS:RPC", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();

        let double = || FieldDesc::Scalar(ScalarType::Double);
        let real = |v| PvField::Scalar(ScalarValue::Double(v));
        let int = |v| PvField::Scalar(ScalarValue::Int(v));
        let text = |v: &str| PvField::Scalar(ScalarValue::String(v.into()));
        let texts = |v: &[&str]| {
            PvField::ScalarArray(v.iter().map(|v| ScalarValue::String((*v).into())).collect())
        };
        let structure = |id: &str, members: Vec<(&str, PvField)>| {
            let mut s = PvStructure::new(id);
            s.fields = members.into_iter().map(|(n, v)| (n.into(), v)).collect();
            PvField::Structure(s)
        };
        let pair = || FieldDesc::Structure {
            struct_id: "pair".into(),
            fields: vec![("a".into(), double()), ("b".into(), double())].into(),
        };
        let choice = || FieldDesc::Union {
            struct_id: String::new(),
            variants: vec![("d".into(), double()), ("p".into(), pair())],
        };
        let chosen = |selector, name: &str, value| PvField::Union {
            selector,
            variant_name: name.into(),
            value: Box::new(value),
        };
        let any = |desc, value| PvField::Variant(Box::new(VariantValue { desc, value }));
        let anys =
            |desc, value| PvField::VariantArray(vec![None, Some(VariantValue { desc, value })]);
        let int_type = || Some(FieldDesc::Scalar(ScalarType::Int));

        let whole = || structure("pair", vec![("a", real(1.0)), ("b", real(0.0))]);
        for (desc, given, arrives) in [
            (double(), real(2.5), real(2.5)),
            (double(), int(2), real(2.0)),
            (double(), text("2.5"), real(2.5)),
            (
                FieldDesc::ScalarArray(ScalarType::Double),
                texts(&["1", "2.5"]),
                PvField::scalar_array_double(vec![1.0, 2.5]),
            ),
            (pair(), structure("pair", vec![("a", int(1))]), whole()),
            (
                pair(),
                structure("other", vec![("b", real(0.0)), ("a", real(1.0))]),
                whole(),
            ),
            (choice(), real(1.0), chosen(0, "d", real(1.0))),
            (choice(), int(1), chosen(0, "d", real(1.0))),
            (
                choice(),
                chosen(2, "d", real(1.0)),
                chosen(0, "d", real(1.0)),
            ),
            (
                choice(),
                chosen(1, "p", structure("", vec![("a", int(1))])),
                chosen(1, "p", whole()),
            ),
            (choice(), PvField::Null, chosen(-1, "", PvField::Null)),
            (
                FieldDesc::Variant,
                real(1.0),
                any(Some(double()), real(1.0)),
            ),
            (
                FieldDesc::Variant,
                any(None, int(1)),
                any(int_type(), int(1)),
            ),
            (
                FieldDesc::Variant,
                any(int_type(), real(1.0)),
                any(int_type(), int(1)),
            ),
            (
                FieldDesc::Variant,
                any(Some(FieldDesc::Variant), any(None, int(1))),
                any(Some(FieldDesc::Variant), any(int_type(), int(1))),
            ),
            (
                FieldDesc::Variant,
                chosen(0, "d", real(1.0)),
                any(Some(double()), real(1.0)),
            ),
            (FieldDesc::Variant, PvField::Null, any(None, PvField::Null)),
            (
                FieldDesc::VariantArray,
                anys(None, whole()),
                anys(Some(pair()), whole()),
            ),
        ] {
            let echoed = client.pvrpc("OPS:RPC", &desc, &given).await;
            let echoed = echoed.unwrap_or_else(|e| panic!("{given:?}: {e}"));
            assert_eq!(echoed.into_value().unwrap().1, arrives, "{given:?}");
        }

        for (desc, given, reason) in [
            (double(), text("abc"), "Unable to assign double with string"),
            (
                FieldDesc::ScalarArray(ScalarType::Double),
                texts(&["1", "x"]),
                "Unable to assign double[] with string[]",
            ),
            (double(), PvField::Null, "Unable to assign double with any"),
            (
                double(),
                whole(),
                "Unable to assign double with structure pair",
            ),
            (
                pair(),
                structure("pair", vec![("a", real(1.0)), ("c", int(3))]),
                "Unable to assign: the type has no field 'c'",
            ),
            (
                pair(),
                structure("pair", vec![("a", text("abc"))]),
                "Unable to assign double with string in field 'a'",
            ),
            (choice(), text("abc"), "Unable to assign union with string"),
            (
                choice(),
                chosen(1, "p", real(1.0)),
                "Unable to assign structure pair with double in field '->p'",
            ),
            (
                FieldDesc::Variant,
                any(int_type(), text("abc")),
                "Unable to assign int with string",
            ),
            (
                FieldDesc::Variant,
                any(None, texts(&[])),
                "Unable to assign any with any: an `any` holds a value \
                 without its type: an array without elements has no type",
            ),
            (
                FieldDesc::VariantArray,
                anys(None, texts(&[])),
                "Unable to assign any with any: an `any` holds a value \
                 without its type: an array without elements has no type in field '[1]'",
            ),
        ] {
            match client.pvrpc("OPS:RPC", &desc, &given).await {
                Err(PvaError::InvalidValue(e)) => assert_eq!(e, format!("RPC argument: {reason}")),
                other => panic!("{given:?}: {other:?}"),
            }
        }
    }

    /// A marked GET hands out the op's descriptor, not a copy: the cold GET
    /// and the warm GET it caches return one `Arc`.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn marked_gets_share_the_op_descriptor() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("OPS:MARKED", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let cold = client.pvget_marked("OPS:MARKED").await.unwrap();
        let warm = client.pvget_marked("OPS:MARKED").await.unwrap();
        assert!(Arc::ptr_eq(&cold.desc, &warm.desc));
        assert_eq!(warm.marked_paths(), Some(vec!["value".to_string()]));
    }

    /// A monitor pinned to a server holds a channel outside its client's
    /// map, which `PvaClient::close` reaches only through the pool; it ends
    /// with its client rather than retrying the closed pool.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_server_pinned_monitor_ends_when_its_client_closes() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("OPS:PINNED", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let (tx, mut rx) = mpsc::unbounded_channel();
        let handle = client
            .pvmonitor_handle_from(
                "OPS:PINNED",
                server.tcp_addr(),
                move |_, _| {
                    let _ = tx.send(());
                },
                |_| {},
            )
            .await
            .unwrap();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rx.recv())
            .await
            .expect("the first update in time")
            .expect("the monitor runs");

        client.close();
        let end =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, handle.wait_terminal())
                .await
                .expect("the monitor ends with its client");
        assert!(matches!(end, MonitorTermination::Ended), "{end:?}");
    }

    /// Every raw frame of one INIT cycle carries that cycle's descriptor
    /// `Arc`; a reopen on a new circuit allocates a new one.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn raw_frames_of_one_init_cycle_share_one_descriptor() {
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        let value = |v: f64| {
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(v)))],
            })
        };
        let pv = SharedPV::build_mailbox();
        pv.open(desc, value(1.0)).unwrap();
        let source = SharedSource::new();
        source.add("OPS:RAW", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let ch = client.channel("OPS:RAW").await.unwrap();

        let (tx, mut rx) = mpsc::unbounded_channel::<Arc<FieldDesc>>();
        let _handle = op_monitor_raw_frames_handle(
            ch.clone(),
            &[],
            4,
            move |intro, _body, _order| {
                let _ = tx.send(intro.clone());
            },
            |_| {},
        )
        .unwrap();
        let mut next = async || {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rx.recv())
                .await
                .expect("a frame in time")
                .expect("the monitor runs")
        };

        let first = next().await;
        pv.try_post(value(2.0));
        let second = next().await;
        assert!(Arc::ptr_eq(&first, &second), "one INIT, one descriptor");

        let (conn, _) = ch.ensure_active().await.unwrap();
        conn.close();
        let reopened = next().await;
        assert!(
            !Arc::ptr_eq(&first, &reopened),
            "a reopen's INIT allocates its own descriptor"
        );
        pv.try_post(value(3.0));
        let after = next().await;
        assert!(Arc::ptr_eq(&reopened, &after));
    }
}
