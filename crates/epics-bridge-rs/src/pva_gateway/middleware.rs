//! Tower-style middleware for the PVA gateway.
//!
//! Wraps the underlying [`epics_pva_rs::server_native::ChannelSource`]
//! ([`super::source::GatewayChannelSource`] in practice) with
//! composable [`Layer`]s that add cross-cutting concerns:
//!
//! - [`AclLayer`] — refuse `has_pv` / `put_value` for PV names that
//!   match the deny list. Patterns may be glob (`*` wildcard) or,
//!   via [`AclConfig::deny_regex`] / [`AclConfig::allow_regex`],
//!   full anchored regular expressions (B7).
//! - [`ReadOnlyLayer`] — fail every PUT, even if upstream allows
//!   it. Mirrors the existing `read_only` flag but as a composable
//!   layer so operators can stack it with audit / ACL.
//! - [`AuditLayer`] — emit a structured event for every PUT,
//!   reusing the existing audit pipeline shape
//! - [`GetHoldoffLayer`] — p4p's `getholdoff`: per PV, combine GETs
//!   into one upstream GET and space upstream GETs `holdoff` apart.
//!
//! Design constraint: the inner [`ChannelSource`] is the gateway's
//! own [`super::source::GatewayChannelSource`], and we want the
//! `Layer` chain to short-circuit BEFORE the call reaches it (so an
//! ACL deny doesn't trigger an upstream search). Each [`Layer`]
//! implementation forwards calls verbatim by default; override the
//! method to insert pre/post hooks.

// RTEMS-EXEC-MODEL-ALLOW(12): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway` (the gateway's spawns/timers ride the runtime::task
// seam; 739 run, 739 passed on this tree). The default exec-backend gate omits
// `pva-gateway`, so re-run that combo when touching this module.

use std::collections::{BTreeMap, HashMap};
use std::future::Future;
use std::net::SocketAddr;
use std::panic::AssertUnwindSafe;
use std::pin::Pin;
use std::sync::{Arc, OnceLock};
use std::task::{Context, Poll, Wake, Waker};
use std::time::Duration;

use epics_base_rs::runtime::background::facility::contain_future;
use epics_base_rs::runtime::task::{Instant, Reactor};
use epics_base_rs::runtime::turn;
use epics_base_rs::types::RecordName;
use epics_pva_rs::pvdata::{FieldDesc, PvField, RpcReply};
use epics_pva_rs::server_native::config::ClientCredentials;
use epics_pva_rs::server_native::{ChannelContext, SearchContext};

use super::source::GatewayChannelSource;
use epics_pva_rs::server_native::source::{
    ChannelSource, FlatRead, MonitorStream, OpError, OpErrorKind, PutSink, RawMonitorEvent,
    SourceRead, SourceShow, WatermarkEvent,
};
// Follows `layer_access_control`, its only user.
#[cfg(any(tokio_backend, test))]
use epics_pva_rs::server_native::source::DynSource;

/// Wrap a [`ChannelSource`] and produce a new one with extra
/// behaviour. Implementations override only the methods they need;
/// the default forwards every call unchanged.
pub trait Layer<S: ChannelSource>: Send + Sync + 'static {
    type Wrapped: ChannelSource;
    fn layer(self, inner: S) -> Self::Wrapped;
}

// ── ReadOnlyLayer ────────────────────────────────────────────────

/// Reject every PUT regardless of upstream policy. Composable
/// with audit / ACL — stacking `ReadOnlyLayer` last in the chain
/// guarantees no PUT can reach the underlying source even if a
/// later layer would have allowed it.
pub struct ReadOnlyLayer;

pub struct ReadOnly<S> {
    inner: Arc<S>,
}

impl<S: ChannelSource> Layer<S> for ReadOnlyLayer {
    type Wrapped = ReadOnly<S>;
    fn layer(self, inner: S) -> ReadOnly<S> {
        ReadOnly {
            inner: Arc::new(inner),
        }
    }
}

impl<S: ChannelSource> ChannelSource for ReadOnly<S> {
    // forward the inner source's AccessGate so the wire
    // layer's `gate.check` flows to the actual policy holder, not
    // a permissive Open singleton.
    fn access(&self) -> &epics_pva_rs::server_native::source::AccessGate {
        self.inner.access()
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        self.inner.list_pvs()
    }
    fn show(&self) -> SourceShow {
        self.inner.show()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.inner.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.inner.get_introspection(name).await
    }
    // forward the credential-aware existence/introspection
    // variants to the inner. Without these, the trait default would
    // delegate to THIS layer's ctx-less `has_pv`/`get_introspection`,
    // dropping the downstream peer's identity before it reaches a
    // gateway inner source — the same ctx-severing bug the typed-op
    // forwarders below already guard against.
    async fn has_pv_checked(&self, name: &[u8], ctx: ChannelContext) -> bool {
        self.inner.has_pv_checked(name, ctx).await
    }
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        self.inner.get_introspection_checked(name, ctx).await
    }
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        self.inner.await_introspection(name, ctx).await
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.inner.get_value(name).await
    }
    async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
        Err(super::error::put_denied())
    }
    async fn put_value_checked(
        &self,
        _checked: epics_pva_rs::server_native::source::AccessChecked,
        _value: PvField,
        _ctx: ChannelContext,
    ) -> Result<(), OpError> {
        Err(super::error::put_denied())
    }
    // A BitSet-delta PUT is still a PUT. Reject it here exactly the
    // way `put_value_checked` does — without this override the trait
    // default would run get_value + merge + put_value_checked, which
    // happens to still reject (put_value_checked above), but only
    // after a wasted read-merge and after bypassing the inner
    // source's atomic `put_delta_checked`. Short-circuit instead.
    async fn put_delta_checked(
        &self,
        _checked: epics_pva_rs::server_native::source::AccessChecked,
        _desc: std::sync::Arc<FieldDesc>,
        _changed: epics_pva_rs::proto::BitSet,
        _delta: &PvField,
        _ctx: ChannelContext,
    ) -> Result<(), OpError> {
        Err(super::error::put_denied())
    }
    async fn is_writable(&self, _name: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe(name).await
    }
    // Forward type-state op variants to the inner. Without these,
    // the trait defaults would route through this layer's ctx-less
    // (`get_value`/`subscribe`/`subscribe_raw`/`rpc`) — silently
    // skipping any ctx-aware behaviour the inner installs (gateway
    // per-credential routing, audit ctx fields).
    async fn get_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        self.inner.get_value_checked(checked, ctx).await
    }
    // Every layer that forwards `get_value_checked` MUST forward
    // `read_checked` the same way: the read-FRAMING path (GET reply,
    // PUT readback, monitor seed) goes through `read_checked`, and its
    // trait default re-derives the value from THIS layer's
    // `get_value_checked` as `marked: None` — discarding the marked leaves
    // the inner source declared and framing a full mask over them. For the
    // gateway that means shipping leaves the upstream never assigned.
    // Reads are permitted under read-only mode, so this is a plain forward.
    async fn read_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.inner.read_checked(checked, ctx).await
    }
    async fn try_read_flat_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Result<FlatRead, OpError> {
        self.inner.try_read_flat_checked(checked, ctx).await
    }
    async fn subscribe_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe_checked(checked, ctx).await
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner.subscribe_raw(name).await
    }
    async fn subscribe_raw_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner.subscribe_raw_checked(checked, ctx).await
    }
    // forward the cooked (marked) event-affecting-options
    // MONITOR — the entry point the PVA server dispatches on — to the
    // inner. Without this the wrapper's `_marked` falls to the trait
    // default, which routes through this layer's own
    // `subscribe_checked_opts` and would hide the inner gateway's options
    // (which it must reject) and its marked set. A read-only gateway
    // places no extra constraint on a (read) MONITOR — pure pass-through.
    async fn subscribe_checked_opts_marked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::MonitorUpdate>> {
        self.inner
            .subscribe_checked_opts_marked(checked, ctx, opts)
            .await
    }
    async fn subscribe_raw_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner
            .subscribe_raw_checked_opts(checked, ctx, opts)
            .await
    }
    // Forward the single-seed MONITOR to the inner source so a
    // self-seeding inner (a gateway's atomic cached snapshot) supplies
    // the connect-time seed; the default would seed via the inner's
    // `read_checked` and bypass that atomic seed.
    async fn subscribe_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::source::MonitorUpdate,
    > {
        self.inner.subscribe_seeded(checked, ctx, opts).await
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<RawMonitorEvent> {
        self.inner.subscribe_raw_seeded(checked, ctx, opts).await
    }
    // RPC is commonly state-mutating and pva2pva blocks
    // `createChannelRPC` under `p2pReadOnly` exactly the way it blocks
    // Put/Process/PutGet (`p2pApp/channel.cpp:140-149`, the `if(!p2pReadOnly)`
    // guard; only Get/Monitor are unconditional). Reject it here as
    // PUT is, rather than forwarding to the inner source —
    // without this override a read-only gateway forwarded downstream
    // RPCs straight to the upstream server.
    async fn rpc(
        &self,
        _name: &[u8],
        _request_desc: FieldDesc,
        _request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        Err(super::error::rpc_denied())
    }
    async fn rpc_checked(
        &self,
        _checked: epics_pva_rs::server_native::source::AccessChecked,
        _request_desc: FieldDesc,
        _request_value: PvField,
        _ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        Err(super::error::rpc_denied())
    }
    // forward the per-PV watermark levels so the inner
    // gateway source's `monitor_watermarks` override is reachable
    // through the wrapper stack. Without this the server's monitor loop
    // sees the trait default `None` and never fires the pause/resume
    // callbacks — the same wrapper-severs-override defect family as
    // FR-8's `has_pv_checked`/`get_introspection_checked`.
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.inner.monitor_watermarks(name).await
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        self.inner.notify_watermark(name, ctx, ev);
    }
    // same wrapper-severs-override defect family as
    // `notify_watermark`/`monitor_watermarks` above — a transparent
    // middleware layer that forwards one notify_* sibling but not the
    // other would sever the inner source's monitor-start (onStart)
    // callback (e.g. a wrapped `SharedPV::set_on_start`). Forward the
    // Idle↔Executing edge unchanged.
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        self.inner.notify_monitor_start(name, ctx, start);
    }
    // Same wrapper-severs-override defect family as the `notify_*` and
    // `*_checked` forwards above: a transparent middleware layer must
    // delegate every descriptive / advertisement / channel-lifecycle
    // method whose inner override the trait default would otherwise mask.
    // All of these are queried or fired on the BOUND OWNER, which for a
    // middleware wrapper is the wrapper itself (`resolve_owner` keeps the
    // default `None` so every op keeps routing through this layer).
    // Forwarding them preserves a wrapped source's SEARCH advertisement
    // (`searchable`/`searchable_from`, e.g. a ServerInfoSource that hides
    // from UDP discovery), its registry beacon-change signal, its
    // per-channel report info (captured once at admission and surfaced in
    // the server report), and its channel open/close lifecycle callbacks
    // (e.g. a SharedPV acquiring/releasing a per-channel lease).
    // `resolve_owner` is deliberately NOT forwarded — doing so would bind
    // the inner as the channel owner and bypass this layer entirely.
    fn beacon_change(&self) -> u64 {
        self.inner.beacon_change()
    }
    async fn searchable(&self, name: &[u8]) -> bool {
        self.inner.searchable(name).await
    }
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        self.inner.searchable_from(name, requester).await
    }
    fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
        self.inner.claims(name, search)
    }
    async fn channel_report_info(&self, name: &[u8], ctx: ChannelContext) -> Option<String> {
        self.inner.channel_report_info(name, ctx).await
    }
    fn notify_channel_open(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_close(name, ctx, channel);
    }
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_operation(name, ctx, channel);
    }
    // R17-33: the delegation contract of a transparent layer — EVERY
    // trait method whose behaviour an inner source can override must be
    // forwarded, or the trait default silently replaces the inner's
    // implementation. The server hands its ChannelInvalidator to the BOUND
    // source (`runtime.rs`), which in a real gateway is this wrapper stack;
    // the trait default drops it, so an inner source that invalidates
    // channels out of band never got a handle. Same class: `revalidate_read` (the
    // per-event ACL re-check on policy reload), `check_monitor_request`
    // (the INIT-time `record._options` validation a source may reject the
    // circuit on), and `subscribe_checked_opts` (the negotiated
    // MonitorOptions — the trait default re-routes to `subscribe_checked`
    // and DROPS them).
    fn set_channel_invalidator(
        &self,
        invalidator: epics_pva_rs::server_native::source::ChannelInvalidator,
    ) {
        self.inner.set_channel_invalidator(invalidator);
    }
    async fn revalidate_read(
        &self,
        pv_name: &[u8],
        ctx: ChannelContext,
    ) -> Option<epics_pva_rs::server_native::source::AccessChecked> {
        // Read-only adds no READ policy — the inner's gate decides.
        self.inner.revalidate_read(pv_name, ctx).await
    }
    async fn check_monitor_request(
        &self,
        checked: &epics_pva_rs::server_native::source::AccessChecked,
        ctx: &ChannelContext,
    ) -> Result<(), epics_pva_rs::server_native::source::OpError> {
        self.inner.check_monitor_request(checked, ctx).await
    }
    async fn subscribe_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe_checked_opts(checked, ctx, opts).await
    }
}

// ── AclLayer ─────────────────────────────────────────────────────

/// Pattern-matched access control. PV names matching any `deny`
/// pattern are rejected at the layer before reaching the upstream
/// proxy. `allow_only` (when non-empty) flips the policy — only
/// names matching one of these patterns get through.
///
/// B7: two pattern syntaxes are supported and may be mixed freely.
///
/// * **Glob** — the `deny` / `allow_only` `Vec<String>` fields.
///   `*` matches any run of characters; a pattern with no `*` is an
///   exact match. Backward-compatible with the original AclConfig.
/// * **Regex** — added via [`AclConfig::deny_regex`] /
///   [`AclConfig::allow_regex`]. The pattern is a full
///   [`regex`]-crate regular expression, **anchored** at both ends
///   (the matcher wraps it as `^(?:pattern)$`) so `BL10C:.*`
///   matches the same names a `BL10C:*` glob would, and a bare
///   `MOTOR:VAL` regex matches only that exact name. In a name that
///   is not valid UTF-8, a class that takes `U+FFFD`, such as `.` or
///   `[^:]`, also takes an undecodable byte. Regexes are
///   compiled once at config-build time, not per PV check.
///
/// A name is allowed iff it matches **no** deny pattern (glob or
/// regex) AND, when any allow pattern is configured, matches **at
/// least one** allow pattern (glob or regex). Deny always wins.
#[derive(Clone, Default)]
pub struct AclConfig {
    /// Glob deny patterns (`*` wildcard / exact match).
    pub deny: Vec<String>,
    /// Glob allow-only patterns (`*` wildcard / exact match).
    pub allow_only: Vec<String>,
    /// B7: compiled regex deny patterns. Built via
    /// [`AclConfig::deny_regex`]; anchored at both ends.
    deny_re: Vec<AclRegex>,
    /// B7: compiled regex allow-only patterns. Built via
    /// [`AclConfig::allow_regex`]; anchored at both ends.
    allow_re: Vec<AclRegex>,
}

impl AclConfig {
    /// B7: add a regex pattern to the deny list. The pattern is
    /// anchored (`^(?:pattern)$`) and compiled immediately; an
    /// invalid pattern returns the [`regex::Error`] so the operator
    /// learns about the typo at config time, not on the first PV
    /// check.
    pub fn deny_regex(mut self, pattern: &str) -> Result<Self, regex::Error> {
        self.deny_re.push(compile_anchored(pattern)?);
        Ok(self)
    }

    /// B7: add a regex pattern to the allow-only list. Anchored and
    /// compiled like [`Self::deny_regex`]. As with glob
    /// `allow_only`, a non-empty allow list flips the policy to
    /// default-deny.
    pub fn allow_regex(mut self, pattern: &str) -> Result<Self, regex::Error> {
        self.allow_re.push(compile_anchored(pattern)?);
        Ok(self)
    }

    /// True iff any allow pattern (glob or regex) is configured —
    /// i.e. the policy is default-deny.
    fn has_allow_list(&self) -> bool {
        !self.allow_only.is_empty() || !self.allow_re.is_empty()
    }

    pub fn allowed(&self, name: &[u8]) -> bool {
        // Deny always wins — glob or regex.
        if self.deny.iter().any(|p| matches_pattern(p, name))
            || self.deny_re.iter().any(|re| re.is_match(name))
        {
            return false;
        }
        // Allow-only: when configured, the name must match at least
        // one allow pattern (glob or regex).
        if self.has_allow_list() {
            let allowed = self.allow_only.iter().any(|p| matches_pattern(p, name))
                || self.allow_re.iter().any(|re| re.is_match(name));
            if !allowed {
                return false;
            }
        }
        true
    }
}

/// B7: per-pattern compiled-program size limit for operator-supplied
/// ACL regexes. 256 KiB is far more than any realistic PV-name
/// pattern needs (a generous allow/deny list compiles to a few KiB)
/// while still rejecting a pathological pattern up front instead of
/// letting it consume unbounded memory at compile time.
const ACL_REGEX_SIZE_LIMIT: usize = 256 * 1024;

/// The limit of [`AclRegex::undecodable`], which is up to 5.7 times the size
/// of the pattern it is made from: a repeated undecodable byte's.
const ACL_UNDECODABLE_SIZE_LIMIT: usize = 6 * ACL_REGEX_SIZE_LIMIT;

/// B7: a pattern compiled as a both-ends-anchored regex so a regex
/// ACL entry matches whole PV names, mirroring glob semantics
/// (`BL10C:*` ≡ `BL10C:.*`, bare token ≡ exact match).
#[derive(Clone, Debug)]
struct AclRegex {
    pattern: regex::bytes::Regex,
    /// For a name that is not valid UTF-8, as [`mark_undecodable`] spells it:
    /// [`taking_undecodable`] of the pattern. `None` if it takes no
    /// undecodable byte.
    undecodable: Option<regex::bytes::Regex>,
}

impl AclRegex {
    fn is_match(&self, name: &[u8]) -> bool {
        match &self.undecodable {
            Some(re) if std::str::from_utf8(name).is_err() => re.is_match(&mark_undecodable(name)),
            _ => self.pattern.is_match(name),
        }
    }
}

/// Wrapping `pattern` in a
/// non-capturing group keeps top-level alternation (`a|b`) anchored
/// as `^(?:a|b)$` rather than `^a|b$`.
///
/// Compiled via [`regex::bytes::RegexBuilder`] with explicit `size_limit`
/// and `dfa_size_limit` so an operator-supplied pathological pattern
/// fails fast with a bounded `regex::Error` rather than compiling
/// with the crate defaults (which allow far larger programs).
fn compile_anchored(pattern: &str) -> Result<AclRegex, regex::Error> {
    let compile = |pattern: &str, limit: usize| {
        regex::bytes::RegexBuilder::new(pattern)
            .size_limit(limit)
            .dfa_size_limit(limit)
            .build()
    };
    let anchored = format!("^(?:{pattern})$");
    let pattern = compile(&anchored, ACL_REGEX_SIZE_LIMIT)?;
    let hir = regex_syntax::ParserBuilder::new()
        .utf8(false)
        .build()
        .parse(&anchored)
        .map_err(|e| regex::Error::Syntax(e.to_string()))?;
    let widened = taking_undecodable(&hir);
    let undecodable = (widened != hir)
        .then(|| compile(&widened.to_string(), ACL_UNDECODABLE_SIZE_LIMIT))
        .transpose()?;
    Ok(AclRegex {
        pattern,
        undecodable,
    })
}

/// Stands before each undecodable byte in [`mark_undecodable`]: a byte that is
/// in no character's UTF-8, so what follows it is not a character's either.
const UNDECODABLE: u8 = 0xFF;

fn mark_undecodable(name: &[u8]) -> Vec<u8> {
    let mut marked = Vec::with_capacity(2 * name.len());
    for chunk in name.utf8_chunks() {
        marked.extend_from_slice(chunk.valid().as_bytes());
        for byte in chunk.invalid() {
            marked.extend([UNDECODABLE, *byte]);
        }
    }
    marked
}

/// `hir` for a name spelled by [`mark_undecodable`]. What names bytes takes
/// them marked too, and so does every class that takes U+FFFD, the character
/// a lossy decode puts for an undecodable byte.
fn taking_undecodable(hir: &regex_syntax::hir::Hir) -> regex_syntax::hir::Hir {
    use regex_syntax::hir::{Capture, Class, ClassBytes, ClassBytesRange, Hir, HirKind};
    let bytes = |start, end| ClassBytes::new([ClassBytesRange::new(start, end)]);
    let or_marked = |unmarked: Hir, marked: ClassBytes| {
        let marked = Hir::class(Class::Bytes(marked));
        Hir::alternation(vec![
            unmarked,
            Hir::concat(vec![Hir::literal([UNDECODABLE]), marked]),
        ])
    };
    let bytes_or_marked = |class: &ClassBytes| {
        let mut marked = class.clone();
        marked.intersect(&bytes(0x80, 0xFF));
        let mut unmarked = class.clone();
        unmarked.difference(&bytes(UNDECODABLE, UNDECODABLE));
        or_marked(Hir::class(Class::Bytes(unmarked)), marked)
    };
    let all = |subs: &[Hir]| subs.iter().map(taking_undecodable).collect();
    match hir.kind() {
        HirKind::Class(Class::Unicode(class))
            if class.iter().any(|range| {
                (range.start()..=range.end()).contains(&char::REPLACEMENT_CHARACTER)
            }) =>
        {
            or_marked(hir.clone(), bytes(0x80, 0xFF))
        }
        HirKind::Class(Class::Bytes(class)) if !class.is_ascii() => bytes_or_marked(class),
        HirKind::Literal(literal) if std::str::from_utf8(&literal.0).is_err() => {
            let mut parts = Vec::new();
            for chunk in literal.0.utf8_chunks() {
                parts.push(Hir::literal(chunk.valid().as_bytes()));
                parts.extend(
                    chunk
                        .invalid()
                        .iter()
                        .map(|byte| bytes_or_marked(&bytes(*byte, *byte))),
                );
            }
            Hir::concat(parts)
        }
        HirKind::Repetition(repetition) => {
            Hir::repetition(repetition.with(taking_undecodable(&repetition.sub)))
        }
        HirKind::Capture(capture) => Hir::capture(Capture {
            index: capture.index,
            name: capture.name.clone(),
            sub: Box::new(taking_undecodable(&capture.sub)),
        }),
        HirKind::Concat(subs) => Hir::concat(all(subs)),
        HirKind::Alternation(subs) => Hir::alternation(all(subs)),
        HirKind::Empty | HirKind::Literal(_) | HirKind::Class(_) | HirKind::Look(_) => hir.clone(),
    }
}

/// Match `name` against a glob `pattern` where each `*` matches any
/// (possibly empty) run of characters and every other character is a
/// literal. Supports leading, trailing, interior, and multiple `*`
/// (e.g. `MOTOR:*:JOG`, `A*B*C`), matching ca-gateway's regex-backed
/// pvlist semantics for `*` (`gateAs.cc` compiles each pvlist pattern
/// to an anchored regex). Only `*` is special — for full regular
/// expressions use the `allow_regex` / `deny_regex` lists.
fn matches_pattern(pattern: &str, name: &[u8]) -> bool {
    let pattern = pattern.as_bytes();
    // No wildcard → exact match.
    if !pattern.contains(&b'*') {
        return name == pattern;
    }

    // Split on `*`; N stars yield N+1 literal segments. An empty
    // segment comes from a leading/trailing/consecutive `*` and imposes
    // no constraint. Non-empty segments must appear in order; a
    // non-empty first segment is anchored to the start, a non-empty
    // last segment to the end.
    let segments: Vec<&[u8]> = pattern.split(|&b| b == b'*').collect();
    let last = segments.len() - 1;
    let mut pos = 0; // byte offset into `name` already consumed

    for (i, seg) in segments.iter().enumerate() {
        if seg.is_empty() {
            continue;
        }
        if i == 0 {
            // Leading literal (pattern does not start with `*`).
            if !name.starts_with(seg) {
                return false;
            }
            pos = seg.len();
        } else if i == last {
            // Trailing literal (pattern does not end with `*`): pin to
            // the end, ensuring it does not overlap the consumed prefix.
            if name.len() < pos + seg.len() || !name[pos..].ends_with(seg) {
                return false;
            }
        } else {
            // Interior literal: must occur at or after `pos`.
            match name[pos..].windows(seg.len()).position(|w| w == *seg) {
                Some(off) => pos += off + seg.len(),
                None => return false,
            }
        }
    }
    true
}

pub struct AclLayer {
    config: AclConfig,
}

impl AclLayer {
    pub fn new(config: AclConfig) -> Self {
        Self { config }
    }
}

pub struct Acl<S> {
    inner: Arc<S>,
    config: Arc<AclConfig>,
}

fn acl_denied(name: &RecordName) -> OpError {
    OpError::denied(format!("ACL: PV '{name}' denied"))
}

/// The inner source's PUT sink behind an [`Acl`]: every put passes the
/// allowlist before it reaches the inner sink.
struct AclPutSink {
    inner: Box<dyn PutSink>,
    config: Arc<AclConfig>,
}

impl PutSink for AclPutSink {
    fn desc(&self) -> std::sync::Arc<FieldDesc> {
        self.inner.desc()
    }

    fn get<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            let denied = acl_denied(checked.pv_name());
            return Box::pin(async move { Err(denied) });
        }
        self.inner.get(checked, ctx)
    }

    fn put<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        changed: epics_pva_rs::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            let denied = acl_denied(checked.pv_name());
            return Box::pin(async move { Err(denied) });
        }
        self.inner.put(checked, changed, delta, ctx)
    }
}

impl<S: ChannelSource> Layer<S> for AclLayer {
    type Wrapped = Acl<S>;
    fn layer(self, inner: S) -> Acl<S> {
        Acl {
            inner: Arc::new(inner),
            config: Arc::new(self.config),
        }
    }
}

impl<S: ChannelSource> ChannelSource for Acl<S> {
    fn list_pvs(&self) -> Vec<RecordName> {
        // Filter the underlying list so introspection sweeps don't
        // leak the names of denied PVs.
        let mut names = self.inner.list_pvs();
        names.retain(|n| self.config.allowed(n));
        names
    }
    fn show(&self) -> SourceShow {
        let mut show = self.inner.show();
        show.names.retain(|n| self.config.allowed(n));
        show
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        if !self.config.allowed(name) {
            return false;
        }
        self.inner.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.get_introspection(name).await
    }
    // gate the credential-aware existence/introspection
    // variants by the same static allowlist as `has_pv`/
    // `get_introspection`, then forward to the inner's `*_checked` so a
    // gateway inner source resolves under THIS peer's identity. Without
    // these the trait default would delegate to this layer's ctx-less
    // `has_pv`/`get_introspection`, dropping the downstream credentials.
    async fn has_pv_checked(&self, name: &[u8], ctx: ChannelContext) -> bool {
        if !self.config.allowed(name) {
            return false;
        }
        self.inner.has_pv_checked(name, ctx).await
    }
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.get_introspection_checked(name, ctx).await
    }
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.await_introspection(name, ctx).await
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.get_value(name).await
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        if !self.config.allowed(name) {
            return Err(OpError::denied(format!(
                "ACL: PV '{}' denied",
                String::from_utf8_lossy(name)
            )));
        }
        self.inner.put_value(name, value).await
    }
    // type-state op variants gate by the layer's static
    // allowlist BEFORE delegating. The inner source still gets the
    // full AccessChecked + ctx and may apply its own ACF / per-
    // credential routing on top.
    fn access(&self) -> &epics_pva_rs::server_native::source::AccessGate {
        self.inner.access()
    }
    async fn get_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner.get_value_checked(checked, ctx).await
    }
    /// Same allowlist gate as `get_value_checked`, on the read-FRAMING path
    /// (GET reply / PUT readback / monitor seed). Without this override
    /// the trait default would re-read through this layer's
    /// `get_value_checked` and drop the inner's marked leaves — see the note
    /// on `ReadOnlyLayer::read_checked`.
    async fn read_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner.read_checked(checked, ctx).await
    }
    async fn try_read_flat_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Result<FlatRead, OpError> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Err(OpError::not_found());
        }
        self.inner.try_read_flat_checked(checked, ctx).await
    }
    async fn put_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Err(OpError::denied(format!(
                "ACL: PV '{}' denied",
                checked.pv_name()
            )));
        }
        self.inner.put_value_checked(checked, value, ctx).await
    }
    // A BitSet-delta PUT is a PUT — gate it by the same static
    // allowlist as `put_value_checked`, then forward to the inner's
    // `put_delta_checked`. Without this override the trait default
    // would run get_value + merge + put_value_checked on THIS layer,
    // bypassing the inner source's atomic `put_delta_checked`
    // (`SharedSource` / `CompositeSource` merge under one lock) and
    // re-opening the concurrent-partial-PUT lost-update window.
    async fn put_delta_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: epics_pva_rs::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Err(OpError::denied(format!(
                "ACL: PV '{}' denied",
                checked.pv_name()
            )));
        }
        self.inner
            .put_delta_checked(checked, desc, changed, delta, ctx)
            .await
    }
    async fn open_put(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Err(acl_denied(checked.pv_name()));
        }
        let sink = self.inner.open_put(checked, desc, ctx).await?;
        Ok(sink.map(|inner| {
            Box::new(AclPutSink {
                inner,
                config: self.config.clone(),
            }) as Box<dyn PutSink>
        }))
    }
    async fn is_writable(&self, name: &[u8]) -> bool {
        self.config.allowed(name) && self.inner.is_writable(name).await
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.subscribe(name).await
    }
    async fn subscribe_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<PvField>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner.subscribe_checked(checked, ctx).await
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        if !self.config.allowed(name) {
            return None;
        }
        self.inner.subscribe_raw(name).await
    }
    async fn subscribe_raw_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner.subscribe_raw_checked(checked, ctx).await
    }
    // forward the cooked (marked) event-affecting-options
    // MONITOR — the server's dispatch entry point — applying the same ACL
    // deny-list gate as `subscribe_*_checked`.
    async fn subscribe_checked_opts_marked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::MonitorUpdate>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner
            .subscribe_checked_opts_marked(checked, ctx, opts)
            .await
    }
    async fn subscribe_raw_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner
            .subscribe_raw_checked_opts(checked, ctx, opts)
            .await
    }
    // Gate the single-seed MONITOR by the same allowlist, then forward
    // to the inner so a self-seeding inner (gateway atomic snapshot)
    // supplies the seed.
    async fn subscribe_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::source::MonitorUpdate,
    > {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Ok(None);
        }
        self.inner.subscribe_seeded(checked, ctx, opts).await
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<RawMonitorEvent> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Ok(None);
        }
        self.inner.subscribe_raw_seeded(checked, ctx, opts).await
    }
    async fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        if !self.config.allowed(name) {
            return Err(OpError::denied(format!(
                "ACL: PV '{}' denied",
                String::from_utf8_lossy(name)
            )));
        }
        self.inner.rpc(name, request_desc, request_value).await
    }
    async fn rpc_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return Err(OpError::denied(format!(
                "ACL: PV '{}' denied",
                checked.pv_name()
            )));
        }
        self.inner
            .rpc_checked(checked, request_desc, request_value, ctx)
            .await
    }
    /// SEARCH advertisement is gated by the same static allowlist as
    /// [`Self::has_pv`] and [`Self::list_pvs`] — a denied name must not be
    /// answered on UDP discovery.
    ///
    /// The gate lives HERE rather than in the caller. `searchable` is the sole
    /// SEARCH predicate: `CompositeSource` asks it alone, because pvxs's
    /// `onSearch`/`onCreate` are independent callbacks and a source may
    /// legitimately advertise a name it later refuses at create (a
    /// `DBF_NOACCESS` field). While the composite still ANDed `has_pv` into
    /// the search reply, this layer's deny reached SEARCH only as a side
    /// effect of that conjunction, so forwarding `searchable` bare was safe by
    /// accident, not by policy. It is not defensible on its own terms: an ACL
    /// that filters `list_pvs` so an introspection sweep cannot "leak the
    /// names of denied PVs" must not then answer a SEARCH for one.
    async fn searchable(&self, name: &[u8]) -> bool {
        if !self.config.allowed(name) {
            return false;
        }
        self.inner.searchable(name).await
    }
    /// Endpoint-scoped [`Self::searchable`] — same allowlist gate, same reason.
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        if !self.config.allowed(name) {
            return false;
        }
        self.inner.searchable_from(name, requester).await
    }
    /// The server's SEARCH answer behind the same allowlist gate.
    fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
        self.config.allowed(name) && self.inner.claims(name, search)
    }
    // forward the per-PV watermark levels so the inner
    // gateway source's `monitor_watermarks` override is reachable
    // through the wrapper stack. Without this the server's monitor loop
    // sees the trait default `None` and never fires the pause/resume
    // callbacks — the same wrapper-severs-override defect family as
    // FR-8's `has_pv_checked`/`get_introspection_checked`.
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.inner.monitor_watermarks(name).await
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        self.inner.notify_watermark(name, ctx, ev);
    }
    // same wrapper-severs-override defect family as
    // `notify_watermark`/`monitor_watermarks` above — a transparent
    // middleware layer that forwards one notify_* sibling but not the
    // other would sever the inner source's monitor-start (onStart)
    // callback (e.g. a wrapped `SharedPV::set_on_start`). Forward the
    // Idle↔Executing edge unchanged.
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        self.inner.notify_monitor_start(name, ctx, start);
    }
    // Same wrapper-severs-override defect family as the `notify_*` and
    // `*_checked` forwards above: a transparent middleware layer must
    // delegate every descriptive / advertisement / channel-lifecycle
    // method whose inner override the trait default would otherwise mask.
    // All of these are queried or fired on the BOUND OWNER, which for a
    // middleware wrapper is the wrapper itself (`resolve_owner` keeps the
    // default `None` so every op keeps routing through this layer).
    // Forwarding them preserves a wrapped source's registry beacon-change
    // signal, its per-channel report info (captured once at admission and
    // surfaced in the server report), and its channel open/close lifecycle
    // callbacks (e.g. a SharedPV acquiring/releasing a per-channel lease).
    // The SEARCH advertisement pair (`searchable`/`searchable_from`) is
    // forwarded too, but only after this layer's allowlist gate — see those
    // methods above.
    // `resolve_owner` is deliberately NOT forwarded — doing so would bind
    // the inner as the channel owner and bypass this layer entirely.
    fn beacon_change(&self) -> u64 {
        self.inner.beacon_change()
    }
    async fn channel_report_info(&self, name: &[u8], ctx: ChannelContext) -> Option<String> {
        self.inner.channel_report_info(name, ctx).await
    }
    fn notify_channel_open(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_close(name, ctx, channel);
    }
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_operation(name, ctx, channel);
    }
    // R17-33 (see `ReadOnly`): forward every method whose inner override
    // the trait default would mask — applying this layer's deny-list where
    // the method is a READ gate, so forwarding never widens access.
    fn set_channel_invalidator(
        &self,
        invalidator: epics_pva_rs::server_native::source::ChannelInvalidator,
    ) {
        self.inner.set_channel_invalidator(invalidator);
    }
    async fn revalidate_read(
        &self,
        pv_name: &[u8],
        ctx: ChannelContext,
    ) -> Option<epics_pva_rs::server_native::source::AccessChecked> {
        if !self.config.allowed(pv_name) {
            return None;
        }
        self.inner.revalidate_read(pv_name, ctx).await
    }
    async fn check_monitor_request(
        &self,
        checked: &epics_pva_rs::server_native::source::AccessChecked,
        ctx: &ChannelContext,
    ) -> Result<(), epics_pva_rs::server_native::source::OpError> {
        self.inner.check_monitor_request(checked, ctx).await
    }
    async fn subscribe_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        if !self.config.allowed(checked.pv_name().as_bytes()) {
            return None;
        }
        self.inner.subscribe_checked_opts(checked, ctx, opts).await
    }
}

// ── AuditLayer ───────────────────────────────────────────────────

/// Hook fired on every PUT, and on the other operations the sink
/// [audits](Self::audits). Ops typically wire this into a file
/// sink (line-based JSON, libca-asLib text, etc.) — the layer
/// stays format-agnostic.
///
/// **Implementation contract**: `record` is called synchronously
/// from inside the operation's async path. Any blocking I/O the
/// implementation does (file write, network send) blocks the
/// calling tokio worker thread for the duration of the record, so
/// real-world implementations should either:
/// - keep `record` purely in-memory (counter increment, mpsc
///   try_send into a background drain task), or
/// - use the bundled mpsc-buffered wrapper (see
///   `epics_ca_rs::audit::AuditLogger` for the same pattern).
///
/// The default `ClosureAudit` is fine for tests and counters.
pub trait AuditSink: Send + Sync + 'static {
    fn record(&self, event: AuditEvent);

    /// Whether a layer over this sink also audits operations of `event`'s
    /// kind. Asked once, when the layer is built; a PUT is audited whatever
    /// the answer.
    fn audits(&self, event: AuditEventKind) -> bool {
        event == AuditEventKind::Put
    }
}

/// The kinds of operation a layer audits. A PUT always is.
#[derive(Clone, Copy)]
struct AuditedKinds {
    get: bool,
    subscribe: bool,
    rpc: bool,
}

impl AuditedKinds {
    fn of(sink: &impl AuditSink) -> Self {
        Self {
            get: sink.audits(AuditEventKind::Get),
            subscribe: sink.audits(AuditEventKind::Subscribe),
            rpc: sink.audits(AuditEventKind::Rpc),
        }
    }

    fn contains(self, event: AuditEventKind) -> bool {
        match event {
            AuditEventKind::Put => true,
            AuditEventKind::Get => self.get,
            AuditEventKind::Subscribe => self.subscribe,
            AuditEventKind::Rpc => self.rpc,
        }
    }
}

/// Default no-op sink — useful when wiring a layer chain in tests.
pub struct NoopAudit;

impl AuditSink for NoopAudit {
    fn record(&self, _event: AuditEvent) {}
}

/// Forward through a shared / type-erased sink. Lets a config carry an
/// `Arc<dyn AuditSink>` (the gateway's audit-sink plumbing) and still
/// satisfy `AuditLayer::new`'s concrete `A: AuditSink` bound. Covers
/// both `Arc<ConcreteSink>` and `Arc<dyn AuditSink>`.
impl<A: AuditSink + ?Sized> AuditSink for Arc<A> {
    fn record(&self, event: AuditEvent) {
        (**self).record(event);
    }
    fn audits(&self, event: AuditEventKind) -> bool {
        (**self).audits(event)
    }
}

/// Boxed-closure audit sink — convenient for inline tests +
/// custom integrations without a dedicated trait impl.
pub struct ClosureAudit<F: Fn(AuditEvent) + Send + Sync + 'static>(pub F);

impl<F: Fn(AuditEvent) + Send + Sync + 'static> AuditSink for ClosureAudit<F> {
    fn record(&self, event: AuditEvent) {
        (self.0)(event);
    }
}

/// Bounded-mpsc adapter that hands audit events to the runtime's
/// blocking pool, one at a time. Use this when the underlying sink does blocking I/O
/// (file write, network send, syslog) — the AuditLayer's
/// `record()` becomes a non-blocking `try_send` that drops on
/// queue overflow rather than stalling the PUT path.
///
/// The drainer task keeps running until both: (a) every clone of
/// this sink has been dropped, and (b) the receiver has drained.
/// Drop order matters in shutdown — drop the gateway / `Arc<Audited>`
/// chain BEFORE waiting on `.flush()` to avoid leaving events
/// in flight.
///
/// Mirrors the pattern in `epics_ca_rs::audit::AuditLogger` but
/// generalised to the gateway's `AuditEvent` shape.
pub struct MpscAuditSink {
    tx: epics_base_rs::runtime::sync::mpsc::Sender<AuditEvent>,
    /// Counter of events dropped due to a full queue. Read via
    /// [`Self::drops`] for diagnostics. Drops happen when the
    /// blocking sink can't keep up — losing audit events under
    /// sustained overload is strictly better than pinning a
    /// downstream PUT.
    drops: Arc<std::sync::atomic::AtomicU64>,
    /// What the wrapped sink audits.
    audits: AuditedKinds,
}

impl MpscAuditSink {
    /// Wrap a blocking sink (anything that impls AuditSink) in a
    /// bounded queue. `capacity` is the max in-flight events; past
    /// that the layer's `record()` becomes a no-op + drop counter
    /// increment. `inner` runs on the blocking pool, so its `record()`
    /// is allowed to block; one that panics loses only its own event.
    pub fn wrap<A: AuditSink>(reactor: &Reactor, capacity: usize, inner: A) -> Self {
        let (tx, mut rx) =
            epics_base_rs::runtime::sync::mpsc::channel::<AuditEvent>(capacity.max(1));
        let audits = AuditedKinds::of(&inner);
        let inner = Arc::new(inner);
        let blocking = reactor.clone();
        reactor.spawn(async move {
            while let Some(ev) = rx.recv().await {
                let sink = inner.clone();
                if let Err(e) = blocking.spawn_blocking(move || sink.record(ev)).await {
                    tracing::error!(error = %e, "the audit sink failed to record an event");
                }
            }
        });
        Self {
            tx,
            drops: Arc::new(std::sync::atomic::AtomicU64::new(0)),
            audits,
        }
    }

    /// Number of audit events dropped due to a full queue. Stays
    /// at 0 in normal operation; growing values mean the sink is
    /// slower than the PUT rate and the operator should look at
    /// the underlying I/O stack.
    pub fn drops(&self) -> u64 {
        self.drops.load(std::sync::atomic::Ordering::Relaxed)
    }
}

impl AuditSink for MpscAuditSink {
    fn record(&self, event: AuditEvent) {
        if self.tx.try_send(event).is_err() {
            self.drops
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
    }
    fn audits(&self, event: AuditEventKind) -> bool {
        self.audits.contains(event)
    }
}

#[derive(Debug, Clone)]
pub struct AuditEvent {
    /// PV name the operation targeted.
    pub pv: String,
    /// Operation type.
    pub event: AuditEventKind,
    /// Authenticated user from the downstream peer's
    /// `ChannelContext`. Empty for `put_value` (non-credentialed)
    /// path.
    pub user: String,
    /// Authenticated host. Same caveat as `user`.
    pub host: String,
    /// Outcome — see [`AuditResult`].
    pub result: AuditResult,
    /// Wall-clock at the moment `record()` was called. Useful for
    /// log shippers that need their own canonical timestamp rather
    /// than the time-of-write.
    pub timestamp: std::time::SystemTime,
    /// Error message body when `result` is `Failed` / `Denied`.
    /// Empty otherwise.
    pub error: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuditEventKind {
    /// PUT operation — the layer always audits these.
    Put,
    /// GET operation. Audited only when the sink
    /// [audits](AuditSink::audits) it or [`AuditLayer::with_get`]
    /// is enabled; defaults off because GET frequency is
    /// typically much higher than PUT.
    Get,
    /// Subscribe / monitor INIT, distinct from individual update
    /// events. Audited only when the sink audits it or
    /// [`AuditLayer::with_subscribe`] is enabled.
    Subscribe,
    /// RPC dispatch. Audited only when the sink audits it or
    /// [`AuditLayer::with_rpc`] is enabled.
    Rpc,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuditResult {
    Ok,
    Denied,
    /// Failed, or cancelled by its client before the gateway learned its
    /// outcome: a cancelled PUT or RPC may have been applied upstream.
    Failed,
}

/// Build an [`AuditEvent`] from the inner-call outcome. The
/// `Denied`-vs-`Failed` bucket is read directly from the typed
/// [`OpErrorKind`] the inner layer set — an access-control refusal
/// ([`AclLayer`] / [`ReadOnlyLayer`] / source-level gateway ACF) is
/// constructed as [`OpErrorKind::Denied`], everything else as
/// [`OpErrorKind::Failed`]. No substring matching of the message:
/// an upstream failure whose text happens to contain "denied" is
/// classified `Failed`, because only a gateway access decision sets
/// the `Denied` kind.
fn make_audit_event(
    event: AuditEventKind,
    name: impl AsRef<[u8]>,
    user: impl AsRef<[u8]>,
    host: &str,
    result: &Result<(), OpError>,
) -> AuditEvent {
    let (kind, error) = match result {
        Ok(_) => (AuditResult::Ok, String::new()),
        Err(e) => {
            let bucket = match e.kind {
                OpErrorKind::Denied => AuditResult::Denied,
                OpErrorKind::Failed => AuditResult::Failed,
            };
            (bucket, e.message.clone())
        }
    };
    AuditEvent {
        // The gateway audit record is Rust-only and text.
        pv: String::from_utf8_lossy(name.as_ref()).into_owned(),
        event,
        user: String::from_utf8_lossy(user.as_ref()).into_owned(),
        host: host.to_string(),
        result: kind,
        timestamp: std::time::SystemTime::now(),
        error,
    }
}

/// The error of a row whose operation was cancelled.
const CANCELLED: &str = "cancelled before the gateway learned its outcome";

/// The one row an audited operation leaves, recorded when this drops: with
/// the outcome given to [`Self::end`], or as an operation whose outcome the
/// gateway never learned, because the client cancelled it or closed its
/// connection. A cancelled PUT or RPC may have been applied upstream.
struct AuditRow<'a, A: AuditSink> {
    sink: &'a A,
    event: AuditEventKind,
    pv: RecordName,
    /// `None` on the ctx-less paths, which have no peer.
    creds: Option<Arc<ClientCredentials>>,
    outcome: Result<(), OpError>,
}

impl<'a, A: AuditSink> AuditRow<'a, A> {
    fn open(
        sink: &'a A,
        event: AuditEventKind,
        pv: RecordName,
        creds: Option<Arc<ClientCredentials>>,
    ) -> Self {
        Self {
            sink,
            event,
            pv,
            creds,
            outcome: Err(OpError::failed(CANCELLED)),
        }
    }

    fn end(mut self, outcome: Result<(), OpError>) {
        self.outcome = outcome;
    }
}

impl<A: AuditSink> Drop for AuditRow<'_, A> {
    fn drop(&mut self) {
        let (user, host) = match &self.creds {
            Some(creds) => (creds.account.as_bytes(), creds.host.as_str()),
            None => (&b""[..], ""),
        };
        let row = make_audit_event(self.event, &self.pv, user, host, &self.outcome);
        // A panic here would end an operation already done, or the process
        // when the operation itself is unwinding.
        let recorded = epics_base_rs::runtime::background::facility::contain(
            std::panic::AssertUnwindSafe(|| self.sink.record(row)),
        );
        if recorded.is_err() {
            tracing::error!(pv = %self.pv, "the audit sink panicked on an event");
        }
    }
}

/// A result's audited outcome.
fn outcome<T>(result: &Result<T, OpError>) -> Result<(), OpError> {
    result.as_ref().map(drop).map_err(OpError::clone)
}

/// The audited outcome of an operation that answers only whether it was
/// served: a miss is `Failed`, since the read gate refuses a denied peer
/// before the operation.
fn served<T>(result: &Option<T>, pv: impl AsRef<[u8]>, unserved: &str) -> Result<(), OpError> {
    match result {
        Some(_) => Ok(()),
        None => Err(OpError::failed(format!(
            "PV '{}' {unserved}",
            String::from_utf8_lossy(pv.as_ref())
        ))),
    }
}

pub struct AuditLayer<A: AuditSink> {
    sink: Arc<A>,
    audits: AuditedKinds,
}

impl<A: AuditSink> AuditLayer<A> {
    /// New layer that audits every PUT and the other operations `sink`
    /// [audits](AuditSink::audits), by default none.
    ///
    /// **Note**: `sink.record()` runs synchronously inside the operation's
    /// path. If your sink does blocking I/O (file write, syslog,
    /// HTTP), wrap it with [`MpscAuditSink::wrap`] first or use the
    /// [`AuditLayer::with_blocking_sink`] convenience constructor —
    /// otherwise gateway worker threads stall under sustained load. A
    /// `record()` that panics loses only its own event.
    pub fn new(sink: A) -> Self {
        Self {
            audits: AuditedKinds::of(&sink),
            sink: Arc::new(sink),
        }
    }
}

impl AuditLayer<MpscAuditSink> {
    /// Construct an audit layer where the user-supplied sink may
    /// block (file write, syslog, etc.). Wraps `inner` in an
    /// [`MpscAuditSink`] of `capacity`; the layer's `record()`
    /// becomes a non-blocking try_send and the runtime's blocking pool
    /// services the I/O. Audit events past `capacity` are
    /// dropped (counted via [`MpscAuditSink::drops`]).
    pub fn with_blocking_sink<I: AuditSink>(reactor: &Reactor, capacity: usize, inner: I) -> Self {
        Self::new(MpscAuditSink::wrap(reactor, capacity, inner))
    }
}

impl<A: AuditSink> AuditLayer<A> {
    /// Also emit an audit event on every GET. Off by default
    /// because GET frequency dominates real workloads (a Phoebus
    /// dashboard polls dozens per second).
    pub fn with_get(mut self) -> Self {
        self.audits.get = true;
        self
    }

    /// Also audit subscribe (monitor INIT). One event per
    /// subscriber connect — distinct from per-update events.
    pub fn with_subscribe(mut self) -> Self {
        self.audits.subscribe = true;
        self
    }

    /// Also audit RPC dispatch.
    pub fn with_rpc(mut self) -> Self {
        self.audits.rpc = true;
        self
    }
}

pub struct Audited<S, A> {
    inner: Arc<S>,
    sink: Arc<A>,
    audits: AuditedKinds,
}

/// The inner source's PUT sink behind an [`Audited`]: every put records the
/// row `put_delta_checked` records, and a readback the row `read_checked`
/// records.
struct AuditedPutSink<A> {
    inner: Box<dyn PutSink>,
    audit: Arc<A>,
    audit_get: bool,
}

impl<A: AuditSink> PutSink for AuditedPutSink<A> {
    fn desc(&self) -> std::sync::Arc<FieldDesc> {
        self.inner.desc()
    }

    fn get<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        let row = self.audit_get.then(|| {
            let pv = checked.pv_name().clone();
            AuditRow::open(
                &*self.audit,
                AuditEventKind::Get,
                pv,
                Some(ctx.creds.clone()),
            )
        });
        let get = self.inner.get(checked, ctx);
        Box::pin(async move {
            let result = get.await;
            if let Some(row) = row {
                row.end(outcome(&result));
            }
            result
        })
    }

    fn put<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        changed: epics_pva_rs::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        let row = AuditRow::open(
            &*self.audit,
            AuditEventKind::Put,
            checked.pv_name().clone(),
            Some(ctx.creds.clone()),
        );
        let put = self.inner.put(checked, changed, delta, ctx);
        Box::pin(async move {
            let result = put.await;
            row.end(result.clone());
            result
        })
    }
}

impl<S: ChannelSource, A: AuditSink> Layer<S> for AuditLayer<A> {
    type Wrapped = Audited<S, A>;
    fn layer(self, inner: S) -> Audited<S, A> {
        Audited {
            inner: Arc::new(inner),
            sink: self.sink,
            audits: self.audits,
        }
    }
}

impl<S, A: AuditSink> Audited<S, A> {
    /// The row of an operation of `event`'s kind, if this layer audits it.
    fn row(
        &self,
        event: AuditEventKind,
        pv: impl Into<RecordName>,
        creds: Option<&Arc<ClientCredentials>>,
    ) -> Option<AuditRow<'_, A>> {
        self.audits
            .contains(event)
            .then(|| AuditRow::open(&*self.sink, event, pv.into(), creds.cloned()))
    }
}

impl<S: ChannelSource, A: AuditSink> ChannelSource for Audited<S, A> {
    fn access(&self) -> &epics_pva_rs::server_native::source::AccessGate {
        self.inner.access()
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        self.inner.list_pvs()
    }
    fn show(&self) -> SourceShow {
        self.inner.show()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.inner.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.inner.get_introspection(name).await
    }
    // pure pass-through of the credential-aware variants,
    // matching the unaudited `has_pv`/`get_introspection` above
    // (existence/descriptor probes carry no audit row). Without these
    // the trait default would route through this layer's ctx-less
    // `has_pv`/`get_introspection`, dropping the downstream peer's
    // identity before it reaches a gateway inner source.
    async fn has_pv_checked(&self, name: &[u8], ctx: ChannelContext) -> bool {
        self.inner.has_pv_checked(name, ctx).await
    }
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        self.inner.get_introspection_checked(name, ctx).await
    }
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        self.inner.await_introspection(name, ctx).await
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        let row = self.row(AuditEventKind::Get, name, None);
        let result = self.inner.get_value(name).await;
        if let Some(row) = row {
            row.end(served(&result, name, "not found"));
        }
        result
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        let row = self.row(AuditEventKind::Put, name, None);
        let result = self.inner.put_value(name, value).await;
        if let Some(row) = row {
            row.end(result.clone());
        }
        result
    }
    // typed PUT — emits a credential-aware audit row and
    // forwards through the inner's gate-enforced path.
    async fn put_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        let row = self.row(
            AuditEventKind::Put,
            checked.pv_name().clone(),
            Some(&ctx.creds),
        );
        let result = self.inner.put_value_checked(checked, value, ctx).await;
        if let Some(row) = row {
            row.end(result.clone());
        }
        result
    }
    // A BitSet-delta PUT records the same audit row shape as
    // `put_value_checked` (event kind Put, peer credentials) and
    // forwards through the inner's `put_delta_checked`. Without this
    // override the trait default would run get_value_checked + merge +
    // put_value_checked on THIS layer: it would still audit (via the
    // put_value_checked above) but bypass the inner source's atomic
    // `put_delta_checked`, re-opening the concurrent-partial-PUT
    // lost-update window.
    async fn put_delta_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: epics_pva_rs::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        let row = self.row(
            AuditEventKind::Put,
            checked.pv_name().clone(),
            Some(&ctx.creds),
        );
        let result = self
            .inner
            .put_delta_checked(checked, desc, changed, delta, ctx)
            .await;
        if let Some(row) = row {
            row.end(result.clone());
        }
        result
    }
    async fn open_put(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        let pv = checked.pv_name().clone();
        let creds = ctx.creds.clone();
        let opened = self.inner.open_put(checked, desc, ctx).await;
        // The op a refused INIT would have opened never comes to a PUT, so
        // the refusal is the PUT's outcome.
        if let Err(e) = &opened
            && let Some(row) = self.row(AuditEventKind::Put, pv, Some(&creds))
        {
            row.end(Err(e.clone()));
        }
        Ok(opened?.map(|inner| {
            Box::new(AuditedPutSink {
                inner,
                audit: self.sink.clone(),
                audit_get: self.audits.get,
            }) as Box<dyn PutSink>
        }))
    }
    async fn get_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Get, pv.clone(), Some(&ctx.creds));
        let result = self.inner.get_value_checked(checked, ctx).await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not found"));
        }
        result
    }
    /// The read-FRAMING path (GET reply / PUT readback / monitor seed)
    /// carries the same Get audit row as `get_value_checked` and forwards the
    /// inner's marked leaves. Without this override the trait default would
    /// re-read through this layer's `get_value_checked` — one extra upstream
    /// GET, and the marks dropped (see `ReadOnlyLayer::read_checked`).
    async fn read_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Get, pv.clone(), Some(&ctx.creds));
        let result = self.inner.read_checked(checked, ctx).await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not found"));
        }
        result
    }
    /// The GET reply's read, audited with the error it fails with.
    async fn try_read_flat_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Result<FlatRead, OpError> {
        let row = self.row(
            AuditEventKind::Get,
            checked.pv_name().clone(),
            Some(&ctx.creds),
        );
        let result = self.inner.try_read_flat_checked(checked, ctx).await;
        if let Some(row) = row {
            row.end(outcome(&result));
        }
        result
    }
    async fn subscribe_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<PvField>> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self.inner.subscribe_checked(checked, ctx).await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not subscribable"));
        }
        result
    }
    async fn is_writable(&self, name: &[u8]) -> bool {
        self.inner.is_writable(name).await
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        let row = self.row(AuditEventKind::Subscribe, name, None);
        let result = self.inner.subscribe(name).await;
        if let Some(row) = row {
            row.end(served(&result, name, "not subscribable"));
        }
        result
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        let row = self.row(AuditEventKind::Subscribe, name, None);
        let result = self.inner.subscribe_raw(name).await;
        if let Some(row) = row {
            row.end(served(&result, name, "not subscribable (raw)"));
        }
        result
    }
    // typed raw MONITOR — populate audit row with peer
    // credentials and forward through the inner's gate-enforced
    // path.
    async fn subscribe_raw_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: epics_pva_rs::server_native::source::ChannelContext,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self.inner.subscribe_raw_checked(checked, ctx).await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not subscribable (raw)"));
        }
        result
    }
    // forward the cooked (marked) event-affecting-options
    // MONITOR — the server's dispatch entry point — recording the same
    // Subscribe audit row as `subscribe_*_checked`. The audit layer is
    // outermost, so it records the attempt even when the inner gateway
    // source rejects an unsupported option.
    async fn subscribe_checked_opts_marked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::MonitorUpdate>> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self
            .inner
            .subscribe_checked_opts_marked(checked, ctx, opts)
            .await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not subscribable"));
        }
        result
    }
    async fn subscribe_raw_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self
            .inner
            .subscribe_raw_checked_opts(checked, ctx, opts)
            .await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not subscribable (raw)"));
        }
        result
    }
    // Single-seed MONITOR — the server's dispatch entry point. Record
    // the same Subscribe audit row and forward to the inner so a
    // self-seeding inner (gateway atomic snapshot) supplies the seed.
    // Without this override the server's seeded dispatch would bypass
    // the audit layer entirely.
    async fn subscribe_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::source::MonitorUpdate,
    > {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self.inner.subscribe_seeded(checked, ctx, opts).await;
        if let Some(row) = row {
            row.end(match &result {
                Ok(open) => served(open, &pv, "not subscribable"),
                Err(e) => Err(e.clone()),
            });
        }
        result
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<RawMonitorEvent> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self.inner.subscribe_raw_seeded(checked, ctx, opts).await;
        if let Some(row) = row {
            row.end(match &result {
                Ok(open) => served(open, &pv, "not subscribable (raw)"),
                Err(e) => Err(e.clone()),
            });
        }
        result
    }
    async fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        let row = self.row(AuditEventKind::Rpc, name, None);
        let result = self.inner.rpc(name, request_desc, request_value).await;
        if let Some(row) = row {
            row.end(outcome(&result));
        }
        result
    }
    // typed RPC — populate audit row with peer
    // credentials and forward through the inner's gate-enforced
    // path.
    async fn rpc_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: epics_pva_rs::server_native::source::ChannelContext,
    ) -> Result<RpcReply, OpError> {
        let row = self.row(
            AuditEventKind::Rpc,
            checked.pv_name().clone(),
            Some(&ctx.creds),
        );
        let result = self
            .inner
            .rpc_checked(checked, request_desc, request_value, ctx)
            .await;
        if let Some(row) = row {
            row.end(outcome(&result));
        }
        result
    }
    // forward the per-PV watermark levels so the inner
    // gateway source's `monitor_watermarks` override is reachable
    // through the wrapper stack. Without this the server's monitor loop
    // sees the trait default `None` and never fires the pause/resume
    // callbacks — the same wrapper-severs-override defect family as
    // FR-8's `has_pv_checked`/`get_introspection_checked`.
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.inner.monitor_watermarks(name).await
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        self.inner.notify_watermark(name, ctx, ev);
    }
    // same wrapper-severs-override defect family as
    // `notify_watermark`/`monitor_watermarks` above — a transparent
    // middleware layer that forwards one notify_* sibling but not the
    // other would sever the inner source's monitor-start (onStart)
    // callback (e.g. a wrapped `SharedPV::set_on_start`). Forward the
    // Idle↔Executing edge unchanged.
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        self.inner.notify_monitor_start(name, ctx, start);
    }
    // Same wrapper-severs-override defect family as the `notify_*` and
    // `*_checked` forwards above: a transparent middleware layer must
    // delegate every descriptive / advertisement / channel-lifecycle
    // method whose inner override the trait default would otherwise mask.
    // All of these are queried or fired on the BOUND OWNER, which for a
    // middleware wrapper is the wrapper itself (`resolve_owner` keeps the
    // default `None` so every op keeps routing through this layer).
    // Forwarding them preserves a wrapped source's SEARCH advertisement
    // (`searchable`/`searchable_from`, e.g. a ServerInfoSource that hides
    // from UDP discovery), its registry beacon-change signal, its
    // per-channel report info (captured once at admission and surfaced in
    // the server report), and its channel open/close lifecycle callbacks
    // (e.g. a SharedPV acquiring/releasing a per-channel lease). These are
    // transparent pass-throughs, not audit events, so they are forwarded
    // verbatim like the `notify_*` siblings. `resolve_owner` is
    // deliberately NOT forwarded — doing so would bind the inner as the
    // channel owner and bypass this layer entirely.
    fn beacon_change(&self) -> u64 {
        self.inner.beacon_change()
    }
    async fn searchable(&self, name: &[u8]) -> bool {
        self.inner.searchable(name).await
    }
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        self.inner.searchable_from(name, requester).await
    }
    fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
        self.inner.claims(name, search)
    }
    async fn channel_report_info(&self, name: &[u8], ctx: ChannelContext) -> Option<String> {
        self.inner.channel_report_info(name, ctx).await
    }
    fn notify_channel_open(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_close(name, ctx, channel);
    }
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_operation(name, ctx, channel);
    }
    // R17-33 (see `ReadOnly`): forward every method whose inner override
    // the trait default would mask; the subscribe path keeps recording its
    // audit row, so forwarding never loses an event.
    fn set_channel_invalidator(
        &self,
        invalidator: epics_pva_rs::server_native::source::ChannelInvalidator,
    ) {
        self.inner.set_channel_invalidator(invalidator);
    }
    async fn revalidate_read(
        &self,
        pv_name: &[u8],
        ctx: ChannelContext,
    ) -> Option<epics_pva_rs::server_native::source::AccessChecked> {
        self.inner.revalidate_read(pv_name, ctx).await
    }
    async fn check_monitor_request(
        &self,
        checked: &epics_pva_rs::server_native::source::AccessChecked,
        ctx: &ChannelContext,
    ) -> Result<(), epics_pva_rs::server_native::source::OpError> {
        self.inner.check_monitor_request(checked, ctx).await
    }
    async fn subscribe_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        let pv = checked.pv_name().clone();
        let row = self.row(AuditEventKind::Subscribe, pv.clone(), Some(&ctx.creds));
        let result = self.inner.subscribe_checked_opts(checked, ctx, opts).await;
        if let Some(row) = row {
            row.end(served(&result, &pv, "not subscribable"));
        }
        result
    }
}

// ── GetHoldoffLayer ──────────────────────────────────────────────

/// p4p's `servers[].getholdoff`: per upstream PV, one upstream GET at a
/// time, and none issued within `holdoff` of the last.
///
/// As p4p's cached GET (`onGetCached`, `src/pvxs_gw.cpp`): a GET finding an
/// upstream GET held off, or in flight and not answered yet, joins it and gets
/// its value or error; one finding none issues one at once, or after a full
/// `holdoff` when the last was issued less than `holdoff` ago, so a zero
/// `holdoff`, p4p's default, still joins a GET made while one is in flight. An
/// upstream GET that every GET has left goes on (p4p drops it), so that a
/// client whose timeout is shorter than the answer takes gets it on a retry.
/// The upstream GET is made for no downstream peer; each GET it answers is
/// admitted by the inner source on its own.
pub struct GetHoldoffLayer {
    holdoff: Duration,
    reactor: Reactor,
    upstream: Arc<dyn HeldUpstream>,
}

/// The upstream a [`GetHoldoffLayer`] holds GETs off for.
pub trait HeldUpstream: Send + Sync {
    /// The upstream PV `name` forwards to for `peer`, or `None` when it is
    /// not served to that peer.
    fn upstream_name(&self, name: &[u8], peer: SocketAddr) -> Option<RecordName>;

    /// [`Self::upstream_name`] of the PV of `checked`, as it was when
    /// `checked` was made: an upstream whose ACF and names change together
    /// must not answer one by the old and the other by the new.
    fn upstream_name_checked(
        &self,
        checked: &epics_pva_rs::server_native::source::AccessChecked,
        peer: SocketAddr,
    ) -> Option<RecordName> {
        self.upstream_name(checked.pv_name().as_bytes(), peer)
    }

    /// One GET of upstream PV `name`.
    fn read(&self, name: RecordName) -> UpstreamRead;
}

pub type UpstreamRead =
    std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send>>;

impl GetHoldoffLayer {
    pub fn new(holdoff: Duration, reactor: Reactor, upstream: Arc<dyn HeldUpstream>) -> Self {
        Self {
            holdoff,
            reactor,
            upstream,
        }
    }

    /// [`Self::new`] over the upstream PVs the live pvlist of `source`
    /// forwards to, read through its upstream client.
    pub fn for_source(holdoff: Duration, reactor: Reactor, source: &GatewayChannelSource) -> Self {
        Self::new(holdoff, reactor, Arc::new(source.clone()))
    }
}

pub struct GetHoldoff<S> {
    inner: Arc<S>,
    upstream: Arc<dyn HeldUpstream>,
    gets: Arc<UpstreamGets>,
}

struct UpstreamGets {
    holdoff: Duration,
    reactor: Reactor,
    by_name: parking_lot::Mutex<HashMap<RecordName, UpstreamGet>>,
}

enum UpstreamGet {
    /// Held off or in flight.
    Pending(Arc<JoinedGet>),
    /// Done, issued at this instant.
    Idle(Instant),
}

impl<S: ChannelSource> Layer<S> for GetHoldoffLayer {
    type Wrapped = GetHoldoff<S>;
    fn layer(self, inner: S) -> GetHoldoff<S> {
        GetHoldoff {
            inner: Arc::new(inner),
            upstream: self.upstream,
            gets: Arc::new(UpstreamGets {
                holdoff: self.holdoff,
                reactor: self.reactor,
                by_name: Default::default(),
            }),
        }
    }
}

impl<S: ChannelSource> GetHoldoff<S> {
    /// The upstream PV a GET of `name` by `ctx`'s peer reads, if the inner
    /// source admits that GET now.
    async fn admit(&self, name: &RecordName, ctx: &ChannelContext) -> Option<RecordName> {
        let checked = self
            .inner
            .revalidate_read(name.as_bytes(), ctx.clone())
            .await?;
        self.upstream.upstream_name_checked(&checked, ctx.peer)
    }

    /// The upstream GET a GET joins or issues, answered only while the inner
    /// source admits it, as it is made for no peer.
    async fn read(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Result<SourceRead, OpError> {
        if !checked.allows_read() {
            return Err(OpError::not_found());
        }
        let name = checked.pv_name().clone();
        let upstream = self
            .admit(&name, &ctx)
            .await
            .ok_or_else(OpError::not_found)?;
        let read = loop {
            if let Some(read) = self.join(&upstream).await {
                break read;
            }
        };
        match self.admit(&name, &ctx).await {
            Some(admitted) if admitted == upstream => read,
            _ => Err(OpError::not_found()),
        }
    }
}

impl<S> GetHoldoff<S> {
    /// Joins the GET of upstream PV `name` pending, or makes one pending.
    fn join(&self, name: &RecordName) -> Joined {
        let mut gets = self.gets.by_name.lock();
        let last = match gets.get(name) {
            Some(UpstreamGet::Pending(get)) => return Joined::new(&self.gets, get),
            Some(UpstreamGet::Idle(issued)) => Some(*issued),
            None => None,
        };
        let holdoff = self.gets.holdoff;
        let delay = last
            .filter(|issued| issued.elapsed() < holdoff)
            .map(|_| holdoff);
        let issued = Arc::new(OnceLock::new());
        let read = held_read(self.upstream.clone(), name.clone(), delay, issued.clone());
        let get = Arc::new(JoinedGet {
            name: name.clone(),
            issued,
            read: parking_lot::Mutex::new(Reading::Underway(Box::pin(read))),
            waiting: Default::default(),
        });
        gets.insert(name.clone(), UpstreamGet::Pending(get.clone()));
        Joined::new(&self.gets, &get)
    }
}

impl UpstreamGets {
    /// Leaves the entry of `get`, answered, idle until its hold-off has passed.
    fn end(self: &Arc<Self>, get: &JoinedGet) {
        let issued = get.issued.get().copied();
        let mut gets = self.by_name.lock();
        let Some(issued) = issued.filter(|issued| issued.elapsed() < self.holdoff) else {
            gets.remove(&get.name);
            return;
        };
        gets.insert(get.name.clone(), UpstreamGet::Idle(issued));
        self.reactor
            .spawn(forget(self.clone(), get.name.clone(), issued));
    }
}

/// The upstream GET of a [`JoinedGet`], `issued` after `delay`.
async fn held_read(
    upstream: Arc<dyn HeldUpstream>,
    name: RecordName,
    delay: Option<Duration>,
    issued: Arc<OnceLock<Instant>>,
) -> Result<SourceRead, OpError> {
    if let Some(delay) = delay {
        epics_base_rs::runtime::task::sleep(delay).await;
    }
    let _ = issued.set(Instant::now());
    let read = async { upstream.read(name.clone()).await };
    contain_future(AssertUnwindSafe(read))
        .await
        .unwrap_or_else(|_| {
            Err(OpError::failed(format!(
                "the upstream GET of '{name}' panicked"
            )))
        })
}

/// Forgets the entry of `name` once the hold-off of its last upstream GET has
/// passed.
async fn forget(gets: Arc<UpstreamGets>, name: RecordName, issued: Instant) {
    let holdoff = gets.holdoff;
    let expiry = epics_base_rs::runtime::task::deadline_after(issued, holdoff);
    epics_base_rs::runtime::task::sleep_until(expiry).await;
    let mut gets = gets.by_name.lock();
    if matches!(gets.get(&name), Some(UpstreamGet::Idle(issued)) if issued.elapsed() >= holdoff) {
        gets.remove(&name);
    }
}

/// An upstream GET, made by the polls of the GETs that joined it: a task of its
/// own would tell them of the answer after the upstream's next events are on
/// their way to the clients.
struct JoinedGet {
    name: RecordName,
    issued: Arc<OnceLock<Instant>>,
    read: parking_lot::Mutex<Reading>,
    waiting: Arc<JoinedBy>,
}

enum Reading {
    Underway(UpstreamRead),
    /// The answer, and the first seat it is not for.
    Done(Result<SourceRead, OpError>, u64),
}

/// The waker of a [`JoinedGet`]: wakes each GET that joined it, in that order.
#[derive(Default)]
struct JoinedBy(parking_lot::Mutex<Seats>);

struct Seats {
    wakers: BTreeMap<u64, Waker>,
    next: u64,
    /// Set by a wake no poll has followed yet, to the `next` of that time. Who
    /// joins later may have seen events that came after the answer.
    woken: Option<u64>,
}

impl Default for Seats {
    fn default() -> Self {
        Self {
            wakers: BTreeMap::new(),
            next: 0,
            woken: Some(1),
        }
    }
}

impl JoinedBy {
    fn join(&self) -> u64 {
        let mut seats = self.0.lock();
        let seat = seats.next;
        seats.next += 1;
        seats.wakers.insert(seat, Waker::noop().clone());
        seat
    }
}

impl Wake for JoinedBy {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        let wakers: Vec<Waker> = {
            let mut seats = self.0.lock();
            let next = seats.next;
            seats.woken.get_or_insert(next);
            seats.wakers.values().cloned().collect()
        };
        wakers.into_iter().for_each(Waker::wake);
    }
}

/// One GET's part in a [`JoinedGet`]. `None` when the answer had come before
/// this GET joined.
struct Joined {
    gets: Arc<UpstreamGets>,
    get: Arc<JoinedGet>,
    seat: u64,
    /// Taken by a task when the last GET left.
    deserted: bool,
}

impl Joined {
    fn new(gets: &Arc<UpstreamGets>, get: &Arc<JoinedGet>) -> Self {
        Self {
            gets: gets.clone(),
            get: get.clone(),
            seat: get.waiting.join(),
            deserted: false,
        }
    }
}

impl Future for Joined {
    type Output = Option<Result<SourceRead, OpError>>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        let get = &self.get;
        let waker = cx.waker().clone();
        let _former = get.waiting.0.lock().wakers.insert(self.seat, waker);
        let mut reading = get.read.lock();
        if let Reading::Underway(read) = &mut *reading {
            let Some(seats) = get.waiting.0.lock().woken.take() else {
                return Poll::Pending;
            };
            let waker = Waker::from(get.waiting.clone());
            let own = &mut Context::from_waker(&waker);
            let Poll::Ready(read) = turn::poll_under(cx, own, |cx| read.as_mut().poll(cx)) else {
                // Refused for want of units, with the answer there perhaps.
                if turn::spent(cx) {
                    get.waiting.0.lock().woken = Some(seats);
                    waker.wake_by_ref();
                }
                return Poll::Pending;
            };
            self.gets.end(get);
            *reading = Reading::Done(read, seats);
        }
        Poll::Ready(match &*reading {
            Reading::Done(read, seats) if self.seat < *seats => Some(read.clone()),
            _ => None,
        })
    }
}

impl Drop for Joined {
    fn drop(&mut self) {
        let _waker = self.get.waiting.0.lock().wakers.remove(&self.seat);
        let mut gets = self.gets.by_name.lock();
        let pending = matches!(gets.get(&self.get.name),
            Some(UpstreamGet::Pending(get)) if Arc::ptr_eq(get, &self.get));
        if !pending || !self.get.waiting.0.lock().wakers.is_empty() {
            return;
        }
        if self.deserted {
            gets.remove(&self.get.name);
            return;
        }
        let mut task = Joined::new(&self.gets, &self.get);
        task.deserted = true;
        drop(gets);
        self.gets.reactor.spawn(task);
    }
}

/// The PUT sink of an op the inner source opens none for: it reads back and
/// puts as the server does without a sink, the read never held off.
struct ReadBack<S> {
    inner: Arc<S>,
    desc: Arc<FieldDesc>,
}

impl<S: ChannelSource> PutSink for ReadBack<S> {
    fn desc(&self) -> Arc<FieldDesc> {
        self.desc.clone()
    }

    fn get<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        let name = checked.pv_name().clone();
        Box::pin(async move {
            self.inner
                .read_checked(checked, ctx)
                .await
                .ok_or_else(|| OpError::failed(format!("PV '{name}' not found")))
        })
    }

    fn put<'a>(
        &'a mut self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        changed: epics_pva_rs::proto::BitSet,
        delta: &'a PvField,
        ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        Box::pin(
            self.inner
                .put_delta_checked(checked, self.desc.clone(), changed, delta, ctx),
        )
    }
}

impl<S: ChannelSource> ChannelSource for GetHoldoff<S> {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.inner.list_pvs()
    }
    fn show(&self) -> SourceShow {
        self.inner.show()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.inner.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.inner.get_introspection(name).await
    }
    async fn has_pv_checked(&self, name: &[u8], ctx: ChannelContext) -> bool {
        self.inner.has_pv_checked(name, ctx).await
    }
    async fn get_introspection_checked(
        &self,
        name: &[u8],
        ctx: ChannelContext,
    ) -> Option<FieldDesc> {
        self.inner.get_introspection_checked(name, ctx).await
    }
    async fn await_introspection(&self, name: &[u8], ctx: ChannelContext) -> Option<FieldDesc> {
        self.inner.await_introspection(name, ctx).await
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.inner.get_value(name).await
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        self.inner.put_value(name, value).await
    }
    fn access(&self) -> &epics_pva_rs::server_native::source::AccessGate {
        self.inner.access()
    }
    async fn get_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<PvField> {
        self.inner.get_value_checked(checked, ctx).await
    }
    async fn read_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        self.read(checked, ctx).await.ok()
    }
    async fn try_read_flat_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Result<FlatRead, OpError> {
        self.read(checked, ctx).await.map(FlatRead::Tree)
    }
    async fn put_value_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        value: PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        self.inner.put_value_checked(checked, value, ctx).await
    }
    async fn put_delta_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        changed: epics_pva_rs::proto::BitSet,
        delta: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        self.inner
            .put_delta_checked(checked, desc, changed, delta, ctx)
            .await
    }
    // Without a sink the server reads a PUT back through `read_checked`,
    // where it would be held off as a GET.
    async fn open_put(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        desc: std::sync::Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        let sink = self.inner.open_put(checked, desc.clone(), ctx).await?;
        Ok(Some(sink.unwrap_or_else(|| {
            Box::new(ReadBack {
                inner: self.inner.clone(),
                desc,
            })
        })))
    }
    async fn is_writable(&self, name: &[u8]) -> bool {
        self.inner.is_writable(name).await
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe(name).await
    }
    async fn subscribe_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe_checked(checked, ctx).await
    }
    async fn subscribe_raw(&self, name: &[u8]) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner.subscribe_raw(name).await
    }
    async fn subscribe_raw_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner.subscribe_raw_checked(checked, ctx).await
    }
    async fn subscribe_checked_opts_marked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<epics_pva_rs::server_native::MonitorUpdate>> {
        self.inner
            .subscribe_checked_opts_marked(checked, ctx, opts)
            .await
    }
    async fn subscribe_raw_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<RawMonitorEvent>> {
        self.inner
            .subscribe_raw_checked_opts(checked, ctx, opts)
            .await
    }
    async fn subscribe_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<
        epics_pva_rs::server_native::source::MonitorUpdate,
    > {
        self.inner.subscribe_seeded(checked, ctx, opts).await
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> epics_pva_rs::server_native::source::MonitorOpen<RawMonitorEvent> {
        self.inner.subscribe_raw_seeded(checked, ctx, opts).await
    }
    async fn rpc(
        &self,
        name: &[u8],
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> Result<RpcReply, OpError> {
        self.inner.rpc(name, request_desc, request_value).await
    }
    async fn rpc_checked(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        request_desc: FieldDesc,
        request_value: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        self.inner
            .rpc_checked(checked, request_desc, request_value, ctx)
            .await
    }
    async fn searchable(&self, name: &[u8]) -> bool {
        self.inner.searchable(name).await
    }
    async fn searchable_from(&self, name: &[u8], requester: SocketAddr) -> bool {
        self.inner.searchable_from(name, requester).await
    }
    fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
        self.inner.claims(name, search)
    }
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.inner.monitor_watermarks(name).await
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        self.inner.notify_watermark(name, ctx, ev);
    }
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        self.inner.notify_monitor_start(name, ctx, start);
    }
    fn beacon_change(&self) -> u64 {
        self.inner.beacon_change()
    }
    async fn channel_report_info(&self, name: &[u8], ctx: ChannelContext) -> Option<String> {
        self.inner.channel_report_info(name, ctx).await
    }
    fn notify_channel_open(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_close(name, ctx, channel);
    }
    fn notify_channel_operation(
        &self,
        name: &[u8],
        ctx: &ChannelContext,
        channel: &epics_pva_rs::server_native::ChannelControl,
    ) {
        self.inner.notify_channel_operation(name, ctx, channel);
    }
    fn set_channel_invalidator(
        &self,
        invalidator: epics_pva_rs::server_native::source::ChannelInvalidator,
    ) {
        self.inner.set_channel_invalidator(invalidator);
    }
    async fn revalidate_read(
        &self,
        pv_name: &[u8],
        ctx: ChannelContext,
    ) -> Option<epics_pva_rs::server_native::source::AccessChecked> {
        self.inner.revalidate_read(pv_name, ctx).await
    }
    async fn check_monitor_request(
        &self,
        checked: &epics_pva_rs::server_native::source::AccessChecked,
        ctx: &ChannelContext,
    ) -> Result<(), epics_pva_rs::server_native::source::OpError> {
        self.inner.check_monitor_request(checked, ctx).await
    }
    async fn subscribe_checked_opts(
        &self,
        checked: epics_pva_rs::server_native::source::AccessChecked,
        ctx: ChannelContext,
        opts: epics_pva_rs::server_native::MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        self.inner.subscribe_checked_opts(checked, ctx, opts).await
    }
}
/// Wrap a gateway proxy source in the canonical access-control chain
/// `Audit( GetHoldoff?( ReadOnly?( Acl( source ) ) ) )` and type-erase it to
/// a [`DynSource`].
///
/// This is the single owner of the chain *shape*, so every gateway
/// topology that registers a proxy source through a `CompositeSource`
/// enforces ACL / read-only / audit identically:
///
/// - `Acl` is innermost so a denied PV name short-circuits before the
///   call reaches the proxy (no upstream search for a denied PV).
/// - `ReadOnly` (only when `read_only`) sits above `Acl` so it rejects
///   every PUT regardless of upstream policy.
/// - `Audit` is outermost so it records the *final* outcome, including
///   ACL / read-only denials, not just PUTs that reached the upstream.
/// - `GetHoldoff` sits under `Audit`, which records
///   each GET it combines, and above `ReadOnly`, so it opens the sink a
///   read-only PUT op reads back through rather than hold that read off.
///
/// `Acl` and `Audit` are always present (a permissive [`AclConfig`] /
/// [`NoopAudit`] when not configured) so the chain shape is uniform;
/// only `read_only` is a genuine branch. The single-tenant
/// [`super::PvaGateway`] builds the same chain inline because its
/// non-composite path threads the concrete layered type into
/// `PvaServer::start::<S>` (which requires `S: ChannelSource`, a bound
/// the type-erased `DynSource` does not satisfy); this helper serves
/// the composite-only topologies such as the multi-tenant gateway.
///
/// `cfg` because that sole production consumer is `multi_gateway`, which is
/// `tokio_backend`; the chain shape it builds is backend-neutral, so the unit
/// test below still exercises it on the reactor-free backend.
#[cfg(any(tokio_backend, test))]
pub(crate) fn layer_access_control<S>(
    source: S,
    acl: AclConfig,
    read_only: bool,
    holdoff: GetHoldoffLayer,
    audit: Arc<dyn AuditSink>,
) -> DynSource
where
    S: ChannelSource + 'static,
{
    let acl_layer = AclLayer::new(acl).layer(source);
    if read_only {
        audited(ReadOnlyLayer.layer(acl_layer), holdoff, audit)
    } else {
        audited(acl_layer, holdoff, audit)
    }
}

#[cfg(any(tokio_backend, test))]
fn audited<S: ChannelSource>(
    source: S,
    holdoff: GetHoldoffLayer,
    audit: Arc<dyn AuditSink>,
) -> DynSource {
    Arc::new(AuditLayer::new(audit).layer(holdoff.layer(source)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pattern_matching() {
        assert!(matches_pattern("MOTOR:*", b"MOTOR:VAL"));
        assert!(matches_pattern("*VAL", b"MOTOR:VAL"));
        assert!(matches_pattern("EXACT", b"EXACT"));
        assert!(!matches_pattern("EXACT", b"EXACT2"));
        assert!(!matches_pattern("MOTOR:*", b"OTHER:VAL"));
    }

    /// The ACL sees the name's bytes: a Latin-1 name is matched by its
    /// literal segments and denied by a regex, never via a lossy spelling.
    #[test]
    fn a_latin1_name_is_matched_by_its_bytes() {
        assert!(matches_pattern("M\u{b5}*", "M\u{b5}:VAL".as_bytes()));
        assert!(!matches_pattern("M\u{b5}*", b"M\xb5:VAL"));
        assert!(matches_pattern("M*VAL", b"M\xb5:VAL"));
        let cfg = AclConfig::default().deny_regex(r"(?-u:M\xB5):.*").unwrap();
        assert!(!cfg.allowed(b"M\xb5:VAL"));
        assert!(cfg.allowed("M\u{b5}:VAL".as_bytes()));
    }

    /// `(pattern, name, whether the pattern matches it)`, for a deny and an
    /// allow list alike.
    #[test]
    fn a_regex_takes_an_undecodable_byte_where_it_takes_any_character() {
        let latin1 = b"BL10C:\xb5".as_slice();
        let cases: [(&str, &[u8], bool); 34] = [
            // As the glob `BL10C:*` does.
            ("BL10C:.*", latin1, true),
            ("BL10C:.", latin1, true),
            ("BL10C:[^:]+", latin1, true),
            (r"BL10C:\W", latin1, true),
            (r"(BL\d+C):(?:x|(?P<rest>.)){1,2}", latin1, true),
            // Beside a byte the pattern names.
            (r"(?-u:BL10C:\xB5).*", b"BL10C:\xb5:\xb6", true),
            (r"BL10C:.(?-u:\xB6)", b"BL10C:\xb5\xb6", true),
            // Beside a character that does decode.
            ("M.:.", b"M\xc2\xb5:\xb5", true),
            // A class, literal or byte that does not take any character.
            (r"BL10C:\w", latin1, false),
            ("BL10C:[a-z]*", latin1, false),
            ("BL10C:\u{fffd}", latin1, false),
            ("BL10C:\u{b5}", latin1, false),
            (r"BL10C:(?-u:\xB6)", latin1, false),
            // The anchors, and the line end `.` does not take.
            ("L10C:.*", latin1, false),
            ("BL10C:.*", b"BL10C:\n\xb5", false),
            // A name that decodes is matched by its characters alone.
            ("BL10C:.", "BL10C:\u{b5}".as_bytes(), true),
            ("BL10C:..", "BL10C:\u{b5}".as_bytes(), false),
            ("BL10C:.*", b"BL10C:VAL", true),
            // A character that decodes is not taken by its bytes, whatever
            // else the name holds.
            ("BL10C:[^\u{b5}]*", b"BL10C:\xc2\xb5\xff", false),
            ("BL10C:[^\u{b5}]*", b"BL10C:\xff\xc2\xb5", false),
            ("BL10C:[^\u{b5}]*", b"BL10C:\xc2\xb6\xff\xb5", true),
            ("BL10C:..", b"BL10C:\xc2\xb5\xff", true),
            ("BL10C:...", b"BL10C:\xc2\xb5\xff", false),
            // Each byte of a character cut short is one that does not decode.
            ("BL10C:..", b"BL10C:\xe2\x82", true),
            ("BL10C:.", b"BL10C:\xe2\x82", false),
            // Bytes are taken whether they decode or not, 0xFF among them.
            (r"BL10C:(?-u:\xC2\xB5).", b"BL10C:\xc2\xb5\xff", true),
            (r"BL10C:(?-u:\xC2(?:x|\xB5)).", b"BL10C:\xc2\xb5\xff", true),
            (r"BL10C:(?-u:\xB5\xC2\xB5)", b"BL10C:\xb5\xc2\xb5", true),
            (r"BL10C:(?-u:[\x80-\xFE]{2})\W", b"BL10C:\xc2\xb5\xff", true),
            (r"BL10C:(?-u:[^a]{3})", b"BL10C:\xc2\xb5\xff", true),
            (r"BL10C:(?-u:[^a]{4})", b"BL10C:\xc2\xb5\xff", false),
            (r"BL10C:(?-u:\xFF)", b"BL10C:\xff", true),
            (r"BL10C:(?-u:\xFF)", b"BL10C:\xfe", false),
            (r"BL10C:(?-u:\xFF\xB5)", b"BL10C:\xb5", false),
        ];
        for (pattern, name, matches) in cases {
            let shown = name.escape_ascii();
            let deny = AclConfig::default().deny_regex(pattern).unwrap();
            assert_eq!(!deny.allowed(name), matches, "deny {pattern} {shown}");
            let allow = AclConfig::default().allow_regex(pattern).unwrap();
            assert_eq!(allow.allowed(name), matches, "allow {pattern} {shown}");
        }
    }

    /// Whatever pattern the size limit takes is still taken now that it is
    /// compiled a second time: the smallest class, one byte, grows the most.
    #[test]
    fn a_pattern_at_the_size_limit_compiles_for_undecodable_names() {
        for class in [
            ".",
            "[^:]",
            "[a\u{fffd}]",
            r"\W",
            r"(?-u:\xB5)",
            r"(?-u:[\x80-\xFF])",
        ] {
            let pattern = |n: usize| format!("{class}{{{n}}}");
            let fits = |n: usize| {
                regex::bytes::RegexBuilder::new(&format!("^(?:{})$", pattern(n)))
                    .size_limit(ACL_REGEX_SIZE_LIMIT)
                    .dfa_size_limit(ACL_REGEX_SIZE_LIMIT)
                    .build()
                    .is_ok()
            };
            let (mut low, mut high) = (1, 1 << 16);
            while high - low > 1 {
                let mid = (low + high) / 2;
                if fits(mid) { low = mid } else { high = mid }
            }
            let largest = compile_anchored(&pattern(low)).map(|re| re.undecodable.is_some());
            assert_eq!(largest, Ok(true), "{class}{{{low}}}");
            assert!(
                compile_anchored(&pattern(high)).is_err(),
                "{class}{{{high}}}"
            );
        }
    }

    #[test]
    fn pattern_matching_interior_wildcard() {
        // an interior `*` must behave as a wildcard, not a
        // literal. Previously `MOTOR:*:JOG` matched only the literal
        // string `MOTOR:*:JOG`.
        assert!(matches_pattern("MOTOR:*:JOG", b"MOTOR:X:JOG"));
        assert!(matches_pattern("MOTOR:*:JOG", b"MOTOR:AXIS1:JOG"));
        // `*` matches the empty run too.
        assert!(matches_pattern("MOTOR:*:JOG", b"MOTOR::JOG"));
        // Trailing literal must still be present and pinned to the end.
        assert!(!matches_pattern("MOTOR:*:JOG", b"MOTOR:X:VAL"));
        assert!(!matches_pattern("MOTOR:*:JOG", b"MOTOR:X:JOGGER"));
        // The leading literal stays anchored to the start.
        assert!(!matches_pattern("MOTOR:*:JOG", b"PUMP:X:JOG"));
        // Multiple `*`.
        assert!(matches_pattern("A*B*C", b"AxxByyC"));
        assert!(matches_pattern("A*B*C", b"ABC"));
        assert!(!matches_pattern("A*B*C", b"AxxByy"));
        // The literal `*`-as-text meaning is gone: a pattern with `*`
        // no longer matches a name that literally contains `*` unless
        // the glob does.
        assert!(!matches_pattern("MOTOR:*:JOG", b"MOTOR:*:JOGX"));
    }

    /// an interior-wildcard glob now works directly in the
    /// allow/deny lists, without needing the `deny_regex` workaround.
    #[test]
    fn acl_interior_glob_in_allow_and_deny() {
        let cfg = AclConfig {
            allow_only: vec!["MOTOR:*".into()],
            deny: vec!["MOTOR:*:JOG".into()],
            ..Default::default()
        };
        assert!(cfg.allowed(b"MOTOR:X:VAL"));
        // Interior-glob deny now actually fires (was a literal before).
        assert!(!cfg.allowed(b"MOTOR:X:JOG"));
        assert!(!cfg.allowed(b"MOTOR:AXIS1:JOG"));
    }

    #[test]
    fn acl_allow_only() {
        let cfg = AclConfig {
            allow_only: vec!["BL10C:*".into()],
            ..Default::default()
        };
        assert!(cfg.allowed(b"BL10C:VG-01:PRESSURE"));
        assert!(!cfg.allowed(b"RFP:HV"));
    }

    #[test]
    fn acl_deny_overrides_allow() {
        let cfg = AclConfig {
            allow_only: vec!["MOTOR:*".into()],
            deny: vec!["MOTOR:JOG:*".into()],
            ..Default::default()
        };
        assert!(cfg.allowed(b"MOTOR:VAL"));
        assert!(!cfg.allowed(b"MOTOR:JOG:UP"));
        assert!(!cfg.allowed(b"OTHER:PV"));
    }

    // ── B7: regex ACL ────────────────────────────────────────────

    /// A regex deny entry is anchored at both ends, so `BL10C:.*`
    /// matches the same names a `BL10C:*` glob would.
    #[test]
    fn acl_regex_deny_anchored() {
        let cfg = AclConfig::default().deny_regex(r"BL10C:.*:HV").unwrap();
        assert!(!cfg.allowed(b"BL10C:RFP:HV"));
        assert!(!cfg.allowed(b"BL10C::HV"));
        // Anchored: the regex must match the WHOLE name.
        assert!(cfg.allowed(b"X:BL10C:RFP:HV"));
        assert!(cfg.allowed(b"BL10C:RFP:HV:SETPOINT"));
        assert!(cfg.allowed(b"BL10D:RFP:HV"));
    }

    /// A regex allow-only entry flips the policy to default-deny,
    /// exactly like a glob allow-only entry.
    #[test]
    fn acl_regex_allow_only_default_denies() {
        let cfg = AclConfig::default().allow_regex(r"(SR|BL)\d+:.*").unwrap();
        assert!(cfg.allowed(b"SR01:CURRENT"));
        assert!(cfg.allowed(b"BL10:SHUTTER"));
        assert!(!cfg.allowed(b"RFP:HV"));
        // Alternation stays anchored as ^(?:(SR|BL)\d+:.*)$ — a name
        // that merely contains a branch must not slip through.
        assert!(!cfg.allowed(b"X-SR01:CURRENT"));
    }

    /// Glob and regex patterns may be mixed in the same config;
    /// deny (glob or regex) always wins over allow (glob or regex).
    #[test]
    fn acl_glob_and_regex_mixed() {
        let cfg = AclConfig {
            allow_only: vec!["MOTOR:*".into()],
            ..Default::default()
        }
        .allow_regex(r"TEMP:\d+")
        .unwrap()
        .deny_regex(r"MOTOR:.*:JOG")
        .unwrap();
        // Glob allow.
        assert!(cfg.allowed(b"MOTOR:X:VAL"));
        // Regex allow.
        assert!(cfg.allowed(b"TEMP:42"));
        assert!(!cfg.allowed(b"TEMP:hot")); // \d+ requires digits
        // Regex deny beats glob allow.
        assert!(!cfg.allowed(b"MOTOR:X:JOG"));
        // Not in any allow list → default-deny.
        assert!(!cfg.allowed(b"RFP:HV"));
    }

    /// An invalid regex is reported at config-build time, not on the
    /// first PV check.
    #[test]
    fn acl_invalid_regex_rejected_at_build() {
        assert!(AclConfig::default().deny_regex(r"BL10C:[").is_err());
        assert!(AclConfig::default().allow_regex(r"(unclosed").is_err());
    }

    /// B7: a pathological operator-supplied ACL regex whose compiled
    /// program exceeds `ACL_REGEX_SIZE_LIMIT` must fail fast at build
    /// time with a bounded `regex::Error` rather than compiling with
    /// the crate's larger defaults. A bounded counted repetition of a
    /// large bounded inner repetition blows the program size well
    /// past 256 KiB while staying a syntactically valid pattern.
    #[test]
    fn acl_oversized_regex_rejected_by_size_limit() {
        // `(?:a{1000}){1000}` — syntactically valid, but the compiled
        // program is far larger than the 256 KiB ACL limit.
        let pathological = r"(?:a{1000}){1000}";

        // `compile_anchored` is the single funnel both `deny_regex`
        // and `allow_regex` route through — test it directly so the
        // failing error variant is observable (`AclConfig` is not
        // `Debug`, so `expect_err` on the builder is unavailable).
        match compile_anchored(pathological) {
            Err(regex::Error::CompiledTooBig(_)) => {}
            other => panic!("expected CompiledTooBig, got {other:?}"),
        }
        // Both ACL builder entry points reject it.
        assert!(
            AclConfig::default().deny_regex(pathological).is_err(),
            "oversized deny regex must be rejected"
        );
        assert!(
            AclConfig::default().allow_regex(pathological).is_err(),
            "oversized allow regex must be rejected"
        );

        // A realistic ACL pattern still compiles fine under the limit.
        assert!(compile_anchored(r"BL\d+C:.*:HV").is_ok());
        assert!(AclConfig::default().deny_regex(r"BL\d+C:.*:HV").is_ok());
    }

    /// The regex ACL still gates through the `AclLayer` wrapper on a
    /// real `ChannelSource`, not just the bare `AclConfig::allowed`.
    #[tokio::test]
    async fn acl_layer_applies_regex_via_channel_source() {
        use super::super::channel_cache::{ChannelCache, DEFAULT_CLEANUP_INTERVAL};
        use super::super::source::GatewayChannelSource;
        use epics_pva_rs::client::PvaClient;

        let client = Arc::new(PvaClient::builder().build());
        let cache = ChannelCache::new(crate::test_reactor(), client, DEFAULT_CLEANUP_INTERVAL);
        let inner = GatewayChannelSource::new(cache);

        let cfg = AclConfig::default().deny_regex(r"SECRET:.*").unwrap();
        let acl = AclLayer::new(cfg).layer(inner);

        // Denied name short-circuits at the layer — has_pv is false
        // and no upstream search is triggered.
        assert!(!acl.has_pv(b"SECRET:KEY").await);
        // put_value on a denied name returns the ACL error without
        // reaching the upstream.
        let err = acl
            .put_value(
                b"SECRET:KEY",
                PvField::Scalar(epics_pva_rs::pvdata::ScalarValue::Double(0.0)),
            )
            .await
            .expect_err("regex-denied PUT must fail at the ACL layer");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "ACL denial must classify as Denied: {err:?}"
        );
        assert!(err.message.contains("denied"));
    }

    /// A denied PV must not be SEARCH-advertised, and the ACL layer must
    /// enforce that ITSELF rather than inherit it from a caller.
    ///
    /// `CompositeSource` asks `searchable` alone — it no longer ANDs
    /// `has_pv(name) && searchable(name)`, because pvxs's `onSearch` and
    /// `onCreate` are independent and a source may legitimately advertise a
    /// name it refuses at create (a `DBF_NOACCESS` field). Under the old
    /// conjunction this layer's deny reached SEARCH only as a side effect of
    /// `has_pv` being consulted, so forwarding `searchable` bare to the inner
    /// looked correct. It was safe by accident: an inner that advertises the
    /// name (below) would have leaked it the moment the caller stopped ANDing.
    /// `list_pvs` is already filtered here so introspection cannot "leak the
    /// names of denied PVs"; SEARCH is the same disclosure, so it is gated at
    /// the same place.
    #[tokio::test]
    async fn acl_denied_pv_is_not_search_advertised() {
        /// Advertises every name — so only the ACL's own gate can deny.
        struct AdvertisesEverything;
        impl ChannelSource for AdvertisesEverything {
            fn list_pvs(&self) -> Vec<RecordName> {
                vec!["SECRET:KEY".into(), "PUBLIC:PV".into()]
            }
            async fn has_pv(&self, _name: &[u8]) -> bool {
                true
            }
            async fn searchable(&self, _name: &[u8]) -> bool {
                true
            }
            async fn searchable_from(&self, _name: &[u8], _requester: SocketAddr) -> bool {
                true
            }
            async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
                Some(FieldDesc::Scalar(ScalarType::Double))
            }
            async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
                Some(PvField::Scalar(ScalarValue::Double(0.0)))
            }
            async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
                Ok(())
            }
            async fn is_writable(&self, _name: &[u8]) -> bool {
                true
            }
            async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
                None
            }
        }

        let requester: SocketAddr = "10.0.0.5:5076".parse().unwrap();
        let cfg = AclConfig::default().deny_regex(r"SECRET:.*").unwrap();
        let acl = AclLayer::new(cfg).layer(AdvertisesEverything);

        assert!(
            !acl.searchable(b"SECRET:KEY").await,
            "a denied PV must not be UDP-search-advertised, even when the \
             inner source advertises it"
        );
        assert!(
            !acl.searchable_from(b"SECRET:KEY", requester).await,
            "a denied PV must not be TCP-circuit search-advertised either"
        );
        let reactor = crate::test_reactor();
        let search = SearchContext::new(requester, &reactor);
        assert!(
            !acl.claims(b"SECRET:KEY", &search),
            "a denied PV must not be claimed by the server's SEARCH"
        );
        assert!(
            !acl.list_pvs().contains(&RecordName::from("SECRET:KEY")),
            "the sibling advertisement surface must stay filtered"
        );

        // An allowed name still reaches the inner's own answer — the gate
        // must deny, not blanket-suppress.
        assert!(acl.searchable(b"PUBLIC:PV").await);
        assert!(acl.searchable_from(b"PUBLIC:PV", requester).await);
        assert!(acl.claims(b"PUBLIC:PV", &search));
    }

    /// Audit-event classifier tags ACL/read-only error messages
    /// as Denied; other errors as Failed; Ok results as Ok.
    #[test]
    fn audit_event_classifies_results() {
        let denied = make_audit_event(
            AuditEventKind::Put,
            "MOTOR:VAL",
            "alice",
            "host1",
            &Err(OpError::denied("ACL: PV 'MOTOR:VAL' denied")),
        );
        assert_eq!(denied.result, AuditResult::Denied);
        assert!(!denied.error.is_empty());

        let read_only = make_audit_event(
            AuditEventKind::Put,
            "MOTOR:VAL",
            "",
            "",
            &Err(crate::pva_gateway::error::put_denied()),
        );
        assert_eq!(read_only.result, AuditResult::Denied);

        let failed = make_audit_event(
            AuditEventKind::Put,
            "MOTOR:VAL",
            "alice",
            "host1",
            &Err("upstream timeout".into()),
        );
        assert_eq!(failed.result, AuditResult::Failed);

        let ok = make_audit_event(AuditEventKind::Put, "MOTOR:VAL", "alice", "host1", &Ok(()));
        assert_eq!(ok.result, AuditResult::Ok);
        assert!(ok.error.is_empty());
    }

    // ── put_delta_checked forwarding through the wrappers ────────────

    use epics_pva_rs::pvdata::{ScalarType, ScalarValue};
    use epics_pva_rs::server_native::source::{AccessChecked, AccessGate};
    use std::sync::atomic::{AtomicBool, Ordering};

    /// Minimal `ChannelSource` stub that records which PUT method
    /// the wrapper routed a delta PUT to. `put_delta_checked` is
    /// overridden (atomic merge stand-in); the default
    /// `put_value_checked` chains through it. If a wrapper bypasses
    /// `put_delta_checked` and runs the non-atomic default merge, it
    /// lands in `put_value_checked` and `delta_reached` stays false.
    struct RecordingSource {
        delta_reached: Arc<AtomicBool>,
        value_reached: Arc<AtomicBool>,
    }

    impl ChannelSource for RecordingSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn put_value_checked(
            &self,
            _checked: AccessChecked,
            _value: PvField,
            _ctx: ChannelContext,
        ) -> Result<(), OpError> {
            self.value_reached.store(true, Ordering::SeqCst);
            Ok(())
        }
        async fn put_delta_checked(
            &self,
            _checked: AccessChecked,
            _desc: std::sync::Arc<FieldDesc>,
            _changed: epics_pva_rs::proto::BitSet,
            _delta: &PvField,
            _ctx: ChannelContext,
        ) -> Result<(), OpError> {
            self.delta_reached.store(true, Ordering::SeqCst);
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
    }

    fn test_ctx() -> ChannelContext {
        ChannelContext {
            peer: "127.0.0.1:5075".parse().unwrap(),
            creds: std::sync::Arc::new(epics_pva_rs::server_native::config::ClientCredentials {
                account: "alice".into(),
                method: "anonymous".into(),
                host: "host1".into(),
                authority: String::new(),
                roles: Vec::new(),
            }),
            pv_request: None,
            log: Default::default(),
        }
    }

    async fn checked_for(name: &str) -> AccessChecked {
        AccessGate::open()
            .check(name, "host1", "alice", "anonymous", "")
            .await
    }

    /// A delta PUT through the `Acl` wrapper must reach the inner
    /// source's `put_delta_checked` — not the non-atomic
    /// get+put_value_checked default merge.
    #[tokio::test]
    async fn acl_forwards_put_delta_checked_to_inner() {
        let delta_reached = Arc::new(AtomicBool::new(false));
        let value_reached = Arc::new(AtomicBool::new(false));
        let inner = RecordingSource {
            delta_reached: delta_reached.clone(),
            value_reached: value_reached.clone(),
        };
        let acl = AclLayer::new(AclConfig::default()).layer(inner);

        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(0);
        let res = acl
            .put_delta_checked(
                checked_for("X").await,
                std::sync::Arc::new(FieldDesc::Scalar(ScalarType::Double)),
                changed,
                &PvField::Scalar(ScalarValue::Double(1.0)),
                test_ctx(),
            )
            .await;
        assert!(res.is_ok());
        assert!(
            delta_reached.load(Ordering::SeqCst),
            "Acl must route delta PUT to inner put_delta_checked"
        );
        assert!(
            !value_reached.load(Ordering::SeqCst),
            "Acl must NOT fall back to the non-atomic put_value_checked merge"
        );
    }

    /// An `Acl`-denied delta PUT must be rejected at the layer and
    /// never reach the inner source at all.
    #[tokio::test]
    async fn acl_denied_put_delta_checked_short_circuits() {
        let delta_reached = Arc::new(AtomicBool::new(false));
        let value_reached = Arc::new(AtomicBool::new(false));
        let inner = RecordingSource {
            delta_reached: delta_reached.clone(),
            value_reached: value_reached.clone(),
        };
        let cfg = AclConfig::default().deny_regex(r"SECRET:.*").unwrap();
        let acl = AclLayer::new(cfg).layer(inner);

        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(0);
        let err = acl
            .put_delta_checked(
                checked_for("SECRET:KEY").await,
                std::sync::Arc::new(FieldDesc::Scalar(ScalarType::Double)),
                changed,
                &PvField::Scalar(ScalarValue::Double(1.0)),
                test_ctx(),
            )
            .await
            .expect_err("ACL-denied delta PUT must fail at the layer");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "ACL denial must classify as Denied: {err:?}"
        );
        assert!(err.message.contains("denied"));
        assert!(!delta_reached.load(Ordering::SeqCst));
        assert!(!value_reached.load(Ordering::SeqCst));
    }

    /// A delta PUT through the `Audited` wrapper must reach the
    /// inner's `put_delta_checked` and emit one `Put` audit row
    /// carrying the peer credentials.
    #[tokio::test]
    async fn audited_forwards_put_delta_checked_and_records() {
        let delta_reached = Arc::new(AtomicBool::new(false));
        let value_reached = Arc::new(AtomicBool::new(false));
        let inner = RecordingSource {
            delta_reached: delta_reached.clone(),
            value_reached: value_reached.clone(),
        };
        let events: Arc<std::sync::Mutex<Vec<AuditEvent>>> =
            Arc::new(std::sync::Mutex::new(Vec::new()));
        let events_sink = events.clone();
        let audited = AuditLayer::new(ClosureAudit(move |ev| {
            events_sink.lock().unwrap().push(ev);
        }))
        .layer(inner);

        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(0);
        let res = audited
            .put_delta_checked(
                checked_for("X").await,
                std::sync::Arc::new(FieldDesc::Scalar(ScalarType::Double)),
                changed,
                &PvField::Scalar(ScalarValue::Double(1.0)),
                test_ctx(),
            )
            .await;
        assert!(res.is_ok());
        assert!(
            delta_reached.load(Ordering::SeqCst),
            "Audited must route delta PUT to inner put_delta_checked"
        );
        assert!(
            !value_reached.load(Ordering::SeqCst),
            "Audited must NOT fall back to the non-atomic put_value_checked merge"
        );
        let recorded = events.lock().unwrap();
        assert_eq!(recorded.len(), 1, "exactly one audit row per delta PUT");
        assert_eq!(recorded[0].event, AuditEventKind::Put);
        assert_eq!(recorded[0].result, AuditResult::Ok);
        assert_eq!(recorded[0].pv, "X");
        assert_eq!(recorded[0].user, "alice");
        assert_eq!(recorded[0].host, "host1");
    }

    /// An upstream that never answers a PUT or an RPC.
    struct UnansweringSource;

    struct UnansweringPut;

    impl PutSink for UnansweringPut {
        fn desc(&self) -> Arc<FieldDesc> {
            Arc::new(FieldDesc::Scalar(ScalarType::Double))
        }
        fn get<'a>(
            &'a mut self,
            _checked: AccessChecked,
            _ctx: ChannelContext,
        ) -> std::pin::Pin<
            Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>,
        > {
            Box::pin(std::future::pending())
        }
        fn put<'a>(
            &'a mut self,
            _checked: AccessChecked,
            _changed: epics_pva_rs::proto::BitSet,
            _delta: &'a PvField,
            _ctx: ChannelContext,
        ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>>
        {
            Box::pin(std::future::pending())
        }
    }

    impl ChannelSource for UnansweringSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            std::future::pending().await
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            std::future::pending().await
        }
        async fn open_put(
            &self,
            _checked: AccessChecked,
            _desc: Arc<FieldDesc>,
            _ctx: ChannelContext,
        ) -> Result<Option<Box<dyn PutSink>>, OpError> {
            Ok(Some(Box::new(UnansweringPut)))
        }
        async fn rpc(
            &self,
            _name: &[u8],
            _desc: FieldDesc,
            _value: PvField,
        ) -> Result<RpcReply, OpError> {
            std::future::pending().await
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            std::future::pending().await
        }
    }

    /// Records the kinds of operation it is handed, and audits every one.
    struct EveryKind(Arc<parking_lot::Mutex<Vec<AuditEventKind>>>);

    impl AuditSink for EveryKind {
        fn record(&self, event: AuditEvent) {
            self.0.lock().push(event.event);
        }
        fn audits(&self, _event: AuditEventKind) -> bool {
            true
        }
    }

    /// A gateway's chain takes its sink type-erased, so the sink is what
    /// says which operations it audits, a buffered one for the sink it wraps.
    #[epics_base_rs::epics_test]
    async fn a_sink_names_the_operations_its_layer_audits() {
        use AuditEventKind::{Get, Put, Rpc, Subscribe};
        let every = [Put, Get, Subscribe, Rpc].as_slice();
        let rows = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let (buffered, by_default) = (rows.clone(), rows.clone());
        let sinks: [(&str, Arc<dyn AuditSink>, &[AuditEventKind]); 3] = [
            ("direct", Arc::new(EveryKind(rows.clone())), every),
            (
                "buffered",
                Arc::new(MpscAuditSink::wrap(
                    &crate::test_reactor(),
                    8,
                    EveryKind(buffered),
                )),
                every,
            ),
            (
                "default",
                Arc::new(ClosureAudit(move |ev| by_default.lock().push(ev.event))),
                &[Put],
            ),
        ];
        for (label, sink, audited) in sinks {
            let desc = FieldDesc::Scalar(ScalarType::Double);
            let value = PvField::Scalar(ScalarValue::Double(1.0));
            let pv = epics_pva_rs::server_native::SharedPV::new();
            pv.open(desc.clone(), value.clone()).unwrap();
            pv.on_put(|_, _| Ok(()));
            pv.on_rpc(|_, desc, value| Ok((desc, value)));
            let source = epics_pva_rs::server_native::SharedSource::new();
            source.add("X", pv);
            let layered = layer_access_control(
                source,
                AclConfig::default(),
                false,
                GetHoldoffLayer::new(
                    Duration::ZERO,
                    crate::test_reactor(),
                    Arc::new(CountingUpstream::new()),
                ),
                sink,
            );
            layered.put_value(b"X", value.clone()).await.expect("PUT");
            layered.get_value(b"X").await.expect("GET");
            drop(layered.subscribe(b"X").await.expect("MONITOR"));
            layered.rpc(b"X", desc, value).await.expect("RPC");
            let deadline =
                epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
            while rows.lock().len() < audited.len() {
                assert!(
                    epics_base_rs::runtime::task::Instant::now() < deadline,
                    "{label}: {rows:?}"
                );
                epics_base_rs::runtime::task::sleep(Duration::from_millis(2)).await;
            }
            assert_eq!(std::mem::take(&mut *rows.lock()), audited, "{label}");
        }
    }

    fn put_row(pv: &str) -> AuditEvent {
        AuditEvent {
            pv: pv.to_string(),
            event: AuditEventKind::Put,
            user: String::new(),
            host: String::new(),
            result: AuditResult::Ok,
            timestamp: std::time::SystemTime::now(),
            error: String::new(),
        }
    }

    /// The runtime's one thread goes on while a buffered sink blocks: it is
    /// that thread which lets the sink go.
    #[epics_base_rs::epics_test]
    async fn a_blocking_sink_leaves_the_runtime_running() {
        let (entered, mut recording) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let released = parking_lot::Mutex::new(released);
        let (ended, mut end) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let sink = MpscAuditSink::wrap(
            &crate::test_reactor(),
            8,
            ClosureAudit(move |ev: AuditEvent| {
                let _ = entered.send(());
                let let_go = released.lock().recv_timeout(fact_budget::FACT_BUDGET);
                let _ = ended.send((ev.pv, let_go.is_ok()));
            }),
        );
        sink.record(put_row("A"));
        recording.recv().await.expect("the sink is called");
        let _ = release.send(());
        assert_eq!(end.recv().await, Some(("A".to_string(), true)));
        assert_eq!(sink.drops(), 0);
    }

    #[epics_base_rs::epics_test]
    async fn a_sink_that_panics_records_the_next_event() {
        let (recorded, mut rows) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let sink = MpscAuditSink::wrap(
            &crate::test_reactor(),
            8,
            ClosureAudit(move |ev: AuditEvent| {
                assert_ne!(ev.pv, "BAD", "the sink cannot take this one");
                let _ = recorded.send(ev.pv);
            }),
        );
        for pv in ["BAD", "GOOD"] {
            sink.record(put_row(pv));
        }
        let next = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rows.recv());
        assert_eq!(next.await.expect("a row"), Some("GOOD".to_string()));
    }

    /// A sink that panics costs its row alone: the operation keeps its
    /// outcome, and one that panics itself still unwinds.
    #[epics_base_rs::epics_test]
    async fn a_sink_that_panics_leaves_the_operation_its_outcome() {
        use epics_base_rs::runtime::background::facility::contain;
        let refusing = || ClosureAudit(|ev: AuditEvent| panic!("no room for {}", ev.pv));
        let pv = epics_pva_rs::server_native::SharedPV::build_mailbox();
        let value = PvField::Scalar(ScalarValue::Double(1.0));
        pv.open(FieldDesc::Scalar(ScalarType::Double), value.clone())
            .expect("open");
        let source = epics_pva_rs::server_native::SharedSource::new();
        source.add("X", pv.clone());
        let audited = AuditLayer::new(refusing()).layer(source);
        let written = PvField::Scalar(ScalarValue::Double(2.0));
        audited
            .put_value(b"X", written.clone())
            .await
            .expect("the PUT was applied");
        assert_eq!(pv.current(), Some(written));

        let sink = refusing();
        let unwound = contain(std::panic::AssertUnwindSafe(|| {
            let _row = AuditRow::open(&sink, AuditEventKind::Put, "X".into(), None);
            panic!("the operation");
        }));
        let payload = unwound.expect_err("the operation panicked");
        assert_eq!(payload.downcast_ref::<&str>(), Some(&"the operation"));
    }

    /// Every operation an audit layer audits leaves one row when it is
    /// cancelled before the upstream answers, naming its PV and its peer.
    #[epics_base_rs::epics_test]
    async fn a_cancelled_operation_leaves_its_row() {
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let recorded = events.clone();
        let audited = AuditLayer::new(ClosureAudit(move |ev| recorded.lock().push(ev)))
            .with_get()
            .with_subscribe()
            .with_rpc()
            .layer(UnansweringSource);
        let desc = || FieldDesc::Scalar(ScalarType::Double);
        let value = || PvField::Scalar(ScalarValue::Double(1.0));
        let marked = || {
            let mut changed = epics_pva_rs::proto::BitSet::new();
            changed.set(0);
            changed
        };
        let checked = checked_for("X").await;
        let mut sink = audited
            .open_put(checked.clone(), Arc::new(desc()), test_ctx())
            .await
            .expect("PUT INIT")
            .expect("a sink");
        assert!(events.lock().is_empty(), "an opened op is no operation yet");

        let expect_row = |op: &str, event: AuditEventKind, user: &str, pending: bool| {
            assert!(pending, "{op} is waiting for the upstream");
            let rows = std::mem::take(&mut *events.lock());
            assert_eq!(rows.len(), 1, "{op}: {rows:?}");
            assert_eq!(rows[0].pv, "X", "{op}");
            assert_eq!(rows[0].event, event, "{op}");
            assert_eq!(rows[0].user, user, "{op}");
            assert_eq!(rows[0].result, AuditResult::Failed, "{op}");
            assert_eq!(rows[0].error, CANCELLED, "{op}");
        };
        macro_rules! cancelled {
            ($event:ident, $user:literal, $op:expr) => {
                expect_row(
                    stringify!($op),
                    AuditEventKind::$event,
                    $user,
                    futures_util::FutureExt::now_or_never($op).is_none(),
                )
            };
        }
        let delta = value();
        cancelled!(
            Put,
            "alice",
            sink.put(checked.clone(), marked(), &delta, test_ctx())
        );
        cancelled!(Get, "alice", sink.get(checked.clone(), test_ctx()));
        cancelled!(Put, "", audited.put_value(b"X", value()));
        cancelled!(
            Put,
            "alice",
            audited.put_value_checked(checked.clone(), value(), test_ctx())
        );
        cancelled!(
            Put,
            "alice",
            audited.put_delta_checked(
                checked.clone(),
                Arc::new(desc()),
                marked(),
                &delta,
                test_ctx()
            )
        );
        cancelled!(Rpc, "", audited.rpc(b"X", desc(), value()));
        cancelled!(
            Rpc,
            "alice",
            audited.rpc_checked(checked.clone(), desc(), value(), test_ctx())
        );
        cancelled!(
            Get,
            "alice",
            audited.read_checked(checked.clone(), test_ctx())
        );
        cancelled!(
            Subscribe,
            "alice",
            audited.subscribe_checked(checked, test_ctx())
        );
    }

    /// A delta PUT through the `ReadOnly` wrapper must be rejected
    /// at the layer and never reach the inner source.
    #[tokio::test]
    async fn read_only_rejects_put_delta_checked() {
        let delta_reached = Arc::new(AtomicBool::new(false));
        let value_reached = Arc::new(AtomicBool::new(false));
        let inner = RecordingSource {
            delta_reached: delta_reached.clone(),
            value_reached: value_reached.clone(),
        };
        let ro = ReadOnlyLayer.layer(inner);

        let mut changed = epics_pva_rs::proto::BitSet::new();
        changed.set(0);
        let err = ro
            .put_delta_checked(
                checked_for("X").await,
                std::sync::Arc::new(FieldDesc::Scalar(ScalarType::Double)),
                changed,
                &PvField::Scalar(ScalarValue::Double(1.0)),
                test_ctx(),
            )
            .await
            .expect_err("read-only delta PUT must be rejected");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "read-only refusal must classify as Denied: {err:?}"
        );
        assert_eq!(err.message, "Put permission denied by gateway");
        assert!(!delta_reached.load(Ordering::SeqCst));
        assert!(!value_reached.load(Ordering::SeqCst));
    }

    // ── credentialed existence / introspection forwarding ──

    /// Records whether the credential-free (`has_pv`/`get_introspection`)
    /// or the credentialed (`*_checked`) path was reached, plus the
    /// account the checked path observed. A wrapper that omits the
    /// `_checked` forwarders lets the trait default delegate to its own
    /// ctx-less `has_pv`/`get_introspection`, so `plain_*` flips and the
    /// recorded account stays `None`.
    struct ExistenceRecordingSource {
        plain_has_pv: Arc<AtomicBool>,
        plain_intro: Arc<AtomicBool>,
        checked_has_pv_account: Arc<std::sync::Mutex<Option<String>>>,
        checked_intro_account: Arc<std::sync::Mutex<Option<String>>>,
    }
    impl ChannelSource for ExistenceRecordingSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            self.plain_has_pv.store(true, Ordering::SeqCst);
            true
        }
        async fn has_pv_checked(&self, _name: &[u8], ctx: ChannelContext) -> bool {
            *self.checked_has_pv_account.lock().unwrap() = Some(ctx.creds.account.to_string());
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            self.plain_intro.store(true, Ordering::SeqCst);
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_introspection_checked(
            &self,
            _name: &[u8],
            ctx: ChannelContext,
        ) -> Option<FieldDesc> {
            *self.checked_intro_account.lock().unwrap() = Some(ctx.creds.account.to_string());
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
    }

    /// The full production wrapper stack `Audited<ReadOnly<Acl<S>>>`
    /// (gateway.rs `Audit( ReadOnly?( Acl( source ) ) )`) must forward
    /// BOTH credentialed existence/introspection variants down to the
    /// inner source carrying the downstream account — never collapse to
    /// the ctx-less `has_pv`/`get_introspection` via the trait default.
    /// Without the per-layer `*_checked` forwarders the credentials die
    /// at the first wrapper boundary, re-opening the FR-8 leak.
    #[tokio::test]
    async fn fr8_wrapper_stack_threads_checked_existence_and_introspection() {
        let plain_has_pv = Arc::new(AtomicBool::new(false));
        let plain_intro = Arc::new(AtomicBool::new(false));
        let checked_has_pv_account = Arc::new(std::sync::Mutex::new(None));
        let checked_intro_account = Arc::new(std::sync::Mutex::new(None));
        let inner = ExistenceRecordingSource {
            plain_has_pv: plain_has_pv.clone(),
            plain_intro: plain_intro.clone(),
            checked_has_pv_account: checked_has_pv_account.clone(),
            checked_intro_account: checked_intro_account.clone(),
        };
        let stack = AuditLayer::new(NoopAudit)
            .layer(ReadOnlyLayer.layer(AclLayer::new(AclConfig::default()).layer(inner)));

        let found = stack.has_pv_checked(b"X", test_ctx()).await;
        let intro = stack.get_introspection_checked(b"X", test_ctx()).await;

        assert!(
            found,
            "credentialed existence must resolve through the stack"
        );
        assert!(
            intro.is_some(),
            "credentialed introspection must resolve through the stack"
        );
        assert_eq!(
            checked_has_pv_account.lock().unwrap().as_deref(),
            Some("alice"),
            "has_pv_checked must reach the inner carrying ctx.creds.account through every wrapper"
        );
        assert_eq!(
            checked_intro_account.lock().unwrap().as_deref(),
            Some("alice"),
            "get_introspection_checked must reach the inner carrying ctx.creds.account"
        );
        assert!(
            !plain_has_pv.load(Ordering::SeqCst),
            "no wrapper may collapse has_pv_checked to credential-free has_pv"
        );
        assert!(
            !plain_intro.load(Ordering::SeqCst),
            "no wrapper may collapse get_introspection_checked to credential-free get_introspection"
        );
    }

    /// a source's `monitor_watermarks` levels must survive
    /// the full `Audited<ReadOnly<Acl<S>>>` wrapper stack. Without the
    /// per-layer forwarder each wrapper returns the trait default `None`,
    /// so the server's monitor loop never fires the pause/resume
    /// callbacks — the same wrapper-severs-override defect family as FR-8.
    struct WatermarkSource;
    impl ChannelSource for WatermarkSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn monitor_watermarks(&self, _name: &[u8]) -> Option<(usize, usize)> {
            Some((2, 5))
        }
    }

    #[tokio::test]
    async fn fr11_wrapper_stack_forwards_monitor_watermarks() {
        let stack = AuditLayer::new(NoopAudit)
            .layer(ReadOnlyLayer.layer(AclLayer::new(AclConfig::default()).layer(WatermarkSource)));
        assert_eq!(
            stack.monitor_watermarks(b"X").await,
            Some((2, 5)),
            "monitor_watermarks must forward through every wrapper, not collapse to the default None"
        );
    }

    /// A source's descriptive / advertisement / channel-lifecycle methods
    /// must survive the full `Audited<ReadOnly<Acl<S>>>` wrapper stack.
    /// `channel_report_info`, `searchable`/`searchable_from`,
    /// `beacon_change`, and
    /// `notify_channel_open`/`notify_channel_close`/`notify_channel_operation`
    /// are all queried or fired on the BOUND OWNER — the wrapper itself,
    /// since `resolve_owner` stays the default `None`. Without the per-layer
    /// forwarders each wrapper returns the trait default (None / has_pv / 0
    /// / no-op) and the inner override is severed — the same
    /// wrapper-severs-override defect family as FR-8 and FR-11.
    struct ReportInfoSource {
        opened: Arc<AtomicBool>,
        closed: Arc<AtomicBool>,
        operated: Arc<AtomicBool>,
    }
    impl ChannelSource for ReportInfoSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            true
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn channel_report_info(&self, _name: &[u8], _ctx: ChannelContext) -> Option<String> {
            Some("gw-upstream".into())
        }
        // Deliberately distinct from `has_pv` (true) so a wrapper that
        // collapses to the `searchable` default (→ has_pv) is caught.
        async fn searchable(&self, _name: &[u8]) -> bool {
            false
        }
        async fn searchable_from(&self, _name: &[u8], _requester: SocketAddr) -> bool {
            false
        }
        // Distinct from `searchable_from` (false), the default's first poll.
        fn claims(&self, _name: &[u8], _search: &SearchContext<'_>) -> bool {
            true
        }
        fn beacon_change(&self) -> u64 {
            7
        }
        fn notify_channel_open(
            &self,
            _name: &[u8],
            _ctx: &ChannelContext,
            _channel: &epics_pva_rs::server_native::ChannelControl,
        ) {
            self.opened.store(true, Ordering::SeqCst);
        }
        fn notify_channel_close(
            &self,
            _name: &[u8],
            _ctx: &ChannelContext,
            _channel: &epics_pva_rs::server_native::ChannelControl,
        ) {
            self.closed.store(true, Ordering::SeqCst);
        }
        fn notify_channel_operation(
            &self,
            _name: &[u8],
            _ctx: &ChannelContext,
            _channel: &epics_pva_rs::server_native::ChannelControl,
        ) {
            self.operated.store(true, Ordering::SeqCst);
        }
    }

    #[tokio::test]
    async fn wrapper_stack_forwards_channel_report_info_and_lifecycle_family() {
        let opened = Arc::new(AtomicBool::new(false));
        let closed = Arc::new(AtomicBool::new(false));
        let operated = Arc::new(AtomicBool::new(false));
        let inner = ReportInfoSource {
            opened: opened.clone(),
            closed: closed.clone(),
            operated: operated.clone(),
        };
        let stack = GetHoldoffLayer::new(
            Duration::ZERO,
            crate::test_reactor(),
            Arc::new(CountingUpstream::new()),
        )
        .layer(
            AuditLayer::new(NoopAudit)
                .layer(ReadOnlyLayer.layer(AclLayer::new(AclConfig::default()).layer(inner))),
        );

        // The named finding: per-channel report info captured at admission
        // must reach the inner through every wrapper, not collapse to None.
        assert_eq!(
            stack.channel_report_info(b"X", test_ctx()).await,
            Some("gw-upstream".to_string()),
            "channel_report_info must forward through every wrapper, not collapse to None"
        );

        // Same family: SEARCH advertisement, beacon signal, and channel
        // open/close lifecycle callbacks must also forward to the inner.
        assert!(
            !stack.searchable(b"X").await,
            "searchable must forward the inner override, not collapse to the has_pv default"
        );
        let requester: SocketAddr = "127.0.0.1:5075".parse().unwrap();
        assert!(
            !stack.searchable_from(b"X", requester).await,
            "searchable_from must forward the inner override, not collapse to searchable/has_pv"
        );
        let reactor = crate::test_reactor();
        assert!(
            stack.claims(b"X", &SearchContext::new(requester, &reactor)),
            "claims must forward the inner override, not collapse to a poll of searchable_from"
        );
        assert_eq!(
            stack.beacon_change(),
            7,
            "beacon_change must forward through every wrapper, not collapse to 0"
        );
        let channel = epics_pva_rs::server_native::ChannelControl::new(
            1,
            epics_base_rs::runtime::sync::mpsc::unbounded_channel().0,
        );
        stack.notify_channel_open(b"X", &test_ctx(), &channel);
        stack.notify_channel_operation(b"X", &test_ctx(), &channel);
        stack.notify_channel_close(b"X", &test_ctx(), &channel);
        assert!(
            opened.load(Ordering::SeqCst),
            "notify_channel_open must reach the inner through every wrapper"
        );
        assert!(
            closed.load(Ordering::SeqCst),
            "notify_channel_close must reach the inner through every wrapper"
        );
        assert!(
            operated.load(Ordering::SeqCst),
            "notify_channel_operation must reach the inner through every wrapper"
        );
    }

    /// A PUT refused at its INIT leaves one row, whether the upstream refused
    /// it or the `Acl` did; one whose sink opens leaves none until it puts.
    #[epics_base_rs::epics_test]
    async fn a_put_refused_at_its_init_leaves_its_row() {
        struct RefusingInit;
        impl ChannelSource for RefusingInit {
            fn list_pvs(&self) -> Vec<RecordName> {
                vec!["X".into()]
            }
            async fn has_pv(&self, _name: &[u8]) -> bool {
                true
            }
            async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
                Some(FieldDesc::Scalar(ScalarType::Double))
            }
            async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
                None
            }
            async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
                Ok(())
            }
            async fn open_put(
                &self,
                _checked: AccessChecked,
                _desc: Arc<FieldDesc>,
                _ctx: ChannelContext,
            ) -> Result<Option<Box<dyn PutSink>>, OpError> {
                Err(OpError::failed("the upstream refused the INIT"))
            }
            async fn is_writable(&self, _name: &[u8]) -> bool {
                true
            }
            async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
                None
            }
        }

        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let recorded = events.clone();
        let acl = AclConfig {
            deny: vec!["DENIED".to_string()],
            ..AclConfig::default()
        };
        let audited = AuditLayer::new(ClosureAudit(move |ev| recorded.lock().push(ev)))
            .layer(AclLayer::new(acl).layer(RefusingInit));
        for (pv, result, error) in [
            ("X", AuditResult::Failed, "the upstream refused the INIT"),
            ("DENIED", AuditResult::Denied, "ACL: PV 'DENIED' denied"),
        ] {
            let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
            let opened = audited
                .open_put(checked_for(pv).await, desc, test_ctx())
                .await;
            assert_eq!(opened.err().expect("refused").message, error);
            let rows = std::mem::take(&mut *events.lock());
            assert_eq!(rows.len(), 1, "{pv}: {rows:?}");
            assert_eq!(rows[0].event, AuditEventKind::Put, "{pv}");
            assert_eq!(rows[0].pv, pv);
            assert_eq!(rows[0].user, "alice", "{pv}");
            assert_eq!(rows[0].result, result, "{pv}");
            assert_eq!(rows[0].error, error, "{pv}");
        }
    }

    /// An operation on a PV its source has not opened yet waits through every
    /// layer for the `open()`, except on a name the `Acl` denies.
    #[epics_base_rs::epics_test]
    async fn every_layer_waits_for_an_unopened_pv() {
        use epics_pva_rs::server_native::{SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        use std::time::Duration;

        let desc = FieldDesc::Scalar(ScalarType::Double);
        let unopened = || {
            let pv = SharedPV::new();
            let source = SharedSource::new();
            source.add("X", pv.clone());
            source.add("DENIED", SharedPV::new());
            (pv, source)
        };
        let acl = AclConfig {
            deny: vec!["DENIED".to_string()],
            ..AclConfig::default()
        };
        let holdoff = || {
            GetHoldoffLayer::new(
                Duration::ZERO,
                crate::test_reactor(),
                Arc::new(CountingUpstream::new()),
            )
        };
        macro_rules! waits {
            ($layer:expr) => {{
                let (pv, source) = unopened();
                let layered = $layer.layer(source);
                let mut wait = Box::pin(layered.await_introspection(b"X", test_ctx()));
                assert!(
                    futures_util::poll!(&mut wait).is_pending(),
                    "{} refused an unopened PV",
                    stringify!($layer)
                );
                pv.open(desc.clone(), PvField::Scalar(ScalarValue::Double(1.0)))
                    .unwrap();
                let opened = epics_base_rs::runtime::task::timeout(FACT_BUDGET, wait).await;
                assert_eq!(opened, Ok(Some(desc.clone())), "{}", stringify!($layer));
                layered
            }};
        }
        waits!(ReadOnlyLayer);
        waits!(AuditLayer::new(NoopAudit));
        waits!(holdoff());
        let denying = waits!(AclLayer::new(acl));
        assert_eq!(
            futures_util::FutureExt::now_or_never(
                denying.await_introspection(b"DENIED", test_ctx())
            ),
            Some(None),
            "a denied name is refused, not waited for"
        );
    }

    /// The report shows the source a layer wraps, less the names it denies.
    #[test]
    fn a_layered_source_shows_as_the_source_it_wraps() {
        use epics_pva_rs::server_native::{SharedPV, SharedSource};
        let source = SharedSource::new();
        source.add("X", SharedPV::new());
        source.add("DENIED", SharedPV::new());
        let kind = source.show().kind;
        let acl = AclConfig {
            deny: vec!["DENIED".to_string()],
            ..AclConfig::default()
        };
        let stack =
            AuditLayer::new(NoopAudit).layer(ReadOnlyLayer.layer(AclLayer::new(acl).layer(source)));
        let show = stack.show();
        assert_eq!(show.kind, kind);
        assert_eq!(show.names, [RecordName::from("X")]);
        assert!(!show.nested);
    }

    /// RPC through the `ReadOnly` wrapper must be rejected at the layer.
    /// pva2pva blocks `createChannelRPC` under `p2pReadOnly` the same way
    /// it blocks Put/Process (`p2pApp/channel.cpp:140-149`). The override
    /// returns the read-only error without touching the inner source, so
    /// the "read-only" message distinguishes rejection from forwarding
    /// (a forwarded RPC would surface the inner source's own error).
    #[tokio::test]
    async fn read_only_rejects_rpc() {
        let inner = RecordingSource {
            delta_reached: Arc::new(AtomicBool::new(false)),
            value_reached: Arc::new(AtomicBool::new(false)),
        };
        let ro = ReadOnlyLayer.layer(inner);
        let desc = FieldDesc::Scalar(ScalarType::Double);
        let val = PvField::Scalar(ScalarValue::Double(1.0));

        let err = ro
            .rpc_checked(
                checked_for("X").await,
                desc.clone(),
                val.clone(),
                test_ctx(),
            )
            .await
            .expect_err("read-only RPC must be rejected");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "read-only refusal must classify as Denied: {err:?}"
        );
        assert_eq!(err.message, "RPC permission denied by gateway");

        let err = ro
            .rpc(b"X", desc, val)
            .await
            .expect_err("read-only ctx-less RPC must be rejected");
        assert_eq!(
            err.kind,
            OpErrorKind::Denied,
            "read-only refusal must classify as Denied: {err:?}"
        );
        assert_eq!(err.message, "RPC permission denied by gateway");
    }

    /// Regression: minimal source that records whether its
    /// event-affecting-options MONITOR variant was reached.
    struct OptsRecordingSource {
        opts_reached: Arc<AtomicBool>,
    }

    impl ChannelSource for OptsRecordingSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            vec!["X".into()]
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            Some(PvField::Scalar(ScalarValue::Double(0.0)))
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            false
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn subscribe_checked_opts_marked(
            &self,
            _checked: AccessChecked,
            _ctx: ChannelContext,
            _opts: epics_pva_rs::server_native::MonitorOptions,
        ) -> Option<MonitorStream<epics_pva_rs::server_native::MonitorUpdate>> {
            self.opts_reached.store(true, Ordering::SeqCst);
            None
        }
        async fn subscribe_raw_checked_opts(
            &self,
            _checked: AccessChecked,
            _ctx: ChannelContext,
            _opts: epics_pva_rs::server_native::MonitorOptions,
        ) -> Option<MonitorStream<RawMonitorEvent>> {
            self.opts_reached.store(true, Ordering::SeqCst);
            None
        }
    }

    /// the `Audit` / `ReadOnly` / `Acl` middleware wrappers
    /// must forward `subscribe_checked_opts_marked` (the server's cooked
    /// dispatch entry point) / `subscribe_raw_checked_opts` to the inner
    /// source. Without the override the wrapper inherits the trait
    /// default, which drops the inner source's own marked path — so the
    /// gateway source (the innermost layer) never sees the downstream's
    /// event-affecting monitor options and cannot reject an unsupported
    /// set.
    #[tokio::test]
    async fn middleware_layers_forward_subscribe_opts_to_inner() {
        use epics_pva_rs::server_native::MonitorOptions;

        for raw in [false, true] {
            let opts_reached = Arc::new(AtomicBool::new(false));
            let inner = OptsRecordingSource {
                opts_reached: opts_reached.clone(),
            };
            // Production gateway stack shape: Audit( ReadOnly( Acl( inner ) ) ).
            let acl = AclLayer::new(AclConfig::default()).layer(inner);
            let read_only = ReadOnlyLayer.layer(acl);
            let layered = AuditLayer::new(NoopAudit).layer(read_only);

            let opts = MonitorOptions {
                server_filter: true,
                ..MonitorOptions::default()
            };
            if raw {
                let _ = layered
                    .subscribe_raw_checked_opts(checked_for("X").await, test_ctx(), opts)
                    .await;
            } else {
                let _ = layered
                    .subscribe_checked_opts_marked(checked_for("X").await, test_ctx(), opts)
                    .await;
            }
            assert!(
                opts_reached.load(Ordering::SeqCst),
                "middleware stack must forward subscribe{}_checked_opts to the inner source",
                if raw { "_raw" } else { "" },
            );
        }
    }

    /// R17-33 regression: the REAL downstream stack is
    /// `Audit(ReadOnly(Acl(GatewayChannelSource)))`, and the server hands
    /// each channel's open to that stack — not to the bare gateway source.
    /// Every layer must forward `notify_channel_open`, or the channel stops
    /// at the outermost wrapper (trait default = drop it) and an operator
    /// `<prefix>:drop` / `:flush` ends the upstream entry while the live
    /// downstream channels stay bound, never receiving the server-initiated
    /// DESTROY_CHANNEL pva2pva sends (`p2pApp/server.cpp:130-135`).
    #[tokio::test]
    async fn r17_33_layered_stack_routes_a_drop_to_the_open_channel() {
        use crate::pva_gateway::{ChannelCache, GatewayChannelSource};
        use epics_base_rs::runtime::task::Period;
        use epics_pva_rs::client::PvaClient;
        use epics_pva_rs::server_native::ChannelControl;
        use std::time::Duration;

        // Both production chain shapes: read_only adds the ReadOnly layer,
        // so the handle has to survive three wrappers in the longest one.
        for (read_only, holdoff) in [(false, 0), (true, 0), (false, 60), (true, 60)] {
            let client = Arc::new(PvaClient::builder().build());
            let cache = ChannelCache::new(
                crate::test_reactor(),
                client,
                Period::new(Duration::from_secs(60)).unwrap(),
            );
            let gw = GatewayChannelSource::new(cache.clone());
            let holdoff = GetHoldoffLayer::for_source(
                Duration::from_secs(holdoff),
                crate::test_reactor(),
                &gw,
            );
            let layered: DynSource = layer_access_control(
                gw.clone(),
                AclConfig::default(),
                read_only,
                holdoff,
                Arc::new(NoopAudit) as Arc<dyn AuditSink>,
            );

            let (tx, mut closed) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let channel = ChannelControl::new(1, tx);
            // The server calls this on the BOUND source — the layered stack.
            layered.notify_channel_open(b"GW:LAYERED:PV", &test_ctx(), &channel);

            cache.insert_test_entry("GW:LAYERED:PV").await;
            assert!(
                gw.cache().drop_entry("GW:LAYERED:PV").await,
                "the entry must be dropped (read_only={read_only})"
            );
            assert_eq!(
                closed.try_recv().ok(),
                Some(channel),
                "an operator drop through a LAYERED gateway must close the \
                 open channel (read_only={read_only})"
            );
        }
    }

    // ── GetHoldoff ───────────────────────────────────────────────────

    // RTEMS-EXEC-MODEL-ALLOW(17): checked to pass on the exec backend under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
    // --features pva-gateway`.

    /// What a failing [`CountingUpstream`] fails every read with.
    const REFUSED: &str = "the upstream refused the GET";

    /// Counts the upstream reads of each PV and answers each with its count,
    /// once `open` holds true; refuses the `refused` peer, as a pvlist
    /// `DENY FROM` does, and, when `fails`, every read. Forwards each of
    /// `aliases` to its upstream PV, any other name to itself.
    #[derive(Clone)]
    struct CountingUpstream {
        reads: Arc<parking_lot::Mutex<HashMap<RecordName, u32>>>,
        open: tokio::sync::watch::Receiver<bool>,
        fails: bool,
        refused: Arc<parking_lot::Mutex<Option<SocketAddr>>>,
        aliases: &'static [(&'static str, &'static str)],
    }

    impl CountingUpstream {
        /// Answers every read at once.
        fn new() -> Self {
            Self::with_gate(tokio::sync::watch::channel(true).1)
        }

        /// Holds every read until the returned sender sends true.
        fn held() -> (Self, tokio::sync::watch::Sender<bool>) {
            let (open, gate) = tokio::sync::watch::channel(false);
            (Self::with_gate(gate), open)
        }

        fn with_gate(open: tokio::sync::watch::Receiver<bool>) -> Self {
            Self {
                reads: Default::default(),
                open,
                fails: false,
                refused: Default::default(),
                aliases: &[],
            }
        }

        async fn read_upstream(&self, name: RecordName) -> Result<SourceRead, OpError> {
            let count = {
                let mut reads = self.reads.lock();
                let count = reads.entry(name).or_insert(0);
                *count += 1;
                *count
            };
            let _ = self.open.clone().wait_for(|open| *open).await;
            match self.fails {
                true => Err(OpError::failed(REFUSED)),
                false => Ok(SourceRead::from(PvField::Scalar(ScalarValue::Double(
                    count.into(),
                )))),
            }
        }

        fn refuses(&self, peer: SocketAddr) -> bool {
            *self.refused.lock() == Some(peer)
        }
    }

    impl HeldUpstream for CountingUpstream {
        fn upstream_name(&self, name: &[u8], _peer: SocketAddr) -> Option<RecordName> {
            let name = std::str::from_utf8(name).unwrap();
            let up = self
                .aliases
                .iter()
                .find(|(a, _)| *a == name)
                .map_or(name, |(_, u)| u);
            Some(RecordName::from(up))
        }

        fn read(&self, name: RecordName) -> UpstreamRead {
            let this = self.clone();
            Box::pin(async move { this.read_upstream(name).await })
        }
    }

    impl ChannelSource for CountingUpstream {
        fn list_pvs(&self) -> Vec<RecordName> {
            Vec::new()
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<FieldDesc> {
            Some(FieldDesc::Scalar(ScalarType::Double))
        }
        async fn get_value(&self, _name: &[u8]) -> Option<PvField> {
            None
        }
        async fn put_value(&self, _name: &[u8], _value: PvField) -> Result<(), OpError> {
            Ok(())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            false
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<PvField>> {
            None
        }
        async fn read_checked(
            &self,
            checked: AccessChecked,
            ctx: ChannelContext,
        ) -> Option<SourceRead> {
            let read = self.read_upstream(checked.pv_name().clone()).await;
            read.ok().filter(|_| !self.refuses(ctx.peer))
        }
        async fn try_read_flat_checked(
            &self,
            checked: AccessChecked,
            ctx: ChannelContext,
        ) -> Result<FlatRead, OpError> {
            let read = self.read_upstream(checked.pv_name().clone()).await;
            if self.refuses(ctx.peer) {
                return Err(OpError::not_found());
            }
            read.map(FlatRead::Tree)
        }
        async fn revalidate_read(
            &self,
            pv_name: &[u8],
            ctx: ChannelContext,
        ) -> Option<AccessChecked> {
            if self.refuses(ctx.peer) {
                return None;
            }
            Some(checked_for(std::str::from_utf8(pv_name).unwrap()).await)
        }
    }

    fn holdoff(holdoff: Duration, upstream: CountingUpstream) -> GetHoldoff<CountingUpstream> {
        aliased_holdoff(holdoff, upstream, &[])
    }

    /// Each `(alias, upstream)` forwards `alias` to `upstream`; any other
    /// name to itself.
    fn aliased_holdoff(
        holdoff: Duration,
        upstream: CountingUpstream,
        aliases: &'static [(&'static str, &'static str)],
    ) -> GetHoldoff<CountingUpstream> {
        let upstream = CountingUpstream {
            aliases,
            ..upstream
        };
        GetHoldoffLayer::new(holdoff, crate::test_reactor(), Arc::new(upstream.clone()))
            .layer(upstream)
    }

    async fn get_from<S: ChannelSource>(
        layer: &GetHoldoff<S>,
        name: &str,
        ctx: ChannelContext,
    ) -> Option<f64> {
        match layer
            .read_checked(checked_for(name).await, ctx)
            .await?
            .value
        {
            PvField::Scalar(ScalarValue::Double(v)) => Some(v),
            other => panic!("unexpected read {other:?}"),
        }
    }

    /// The error a GET of `name` fails with through `layer`, if it fails.
    async fn try_get<S: ChannelSource>(layer: &GetHoldoff<S>, name: &str) -> Option<OpError> {
        layer
            .try_read_flat_checked(checked_for(name).await, test_ctx())
            .await
            .err()
    }

    async fn get(layer: &GetHoldoff<CountingUpstream>, name: &str) -> Option<f64> {
        get_from(layer, name, test_ctx()).await
    }

    fn reads(layer: &GetHoldoff<CountingUpstream>, name: &str) -> u32 {
        layer
            .inner
            .reads
            .lock()
            .get(&RecordName::from(name))
            .copied()
            .unwrap_or(0)
    }

    /// How many GETs wait on the upstream GET of `name`.
    fn waiting<S>(layer: &GetHoldoff<S>, name: &str) -> usize {
        match layer.gets.by_name.lock().get(&RecordName::from(name)) {
            Some(UpstreamGet::Pending(get)) => get.waiting.0.lock().wakers.len(),
            _ => 0,
        }
    }

    /// Returns once `n` GETs wait on the upstream GET of `name`.
    async fn joined<S>(layer: &GetHoldoff<S>, name: &str, n: usize) {
        let deadline = epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
        while waiting(layer, name) < n {
            assert!(Instant::now() < deadline, "{n} GETs of {name} never joined");
            epics_base_rs::runtime::task::yield_now().await;
        }
    }

    /// Open `gate` once `n` GETs wait on the upstream GET of `name`.
    async fn release_when_joined(
        layer: &GetHoldoff<CountingUpstream>,
        name: &str,
        n: usize,
        gate: &tokio::sync::watch::Sender<bool>,
    ) {
        joined(layer, name, n).await;
        gate.send_replace(true);
    }

    /// As p4p's default `getholdoff` of 0: a GET made while an upstream GET
    /// is in flight joins it; one made after issues the next at once.
    #[tokio::test]
    async fn a_zero_holdoff_joins_a_get_in_flight() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::ZERO, upstream);
        let (a, b, ()) = tokio::join!(
            get(&layer, "PV"),
            get(&layer, "PV"),
            release_when_joined(&layer, "PV", 2, &gate)
        );
        assert_eq!((a, b), (Some(1.0), Some(1.0)));
        let next =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, get(&layer, "PV"));
        assert_eq!(next.await.ok(), Some(Some(2.0)));
    }

    #[tokio::test]
    async fn concurrent_gets_share_one_upstream_get() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::from_millis(300), upstream);
        let (a, b, c, ()) = tokio::join!(
            get(&layer, "PV"),
            get(&layer, "PV"),
            get(&layer, "PV"),
            release_when_joined(&layer, "PV", 3, &gate)
        );
        assert_eq!((a, b, c), (Some(1.0), Some(1.0), Some(1.0)));
        assert_eq!(reads(&layer, "PV"), 1);
    }

    /// p4p holds a GET made within the hold-off for a full hold-off from
    /// when it is made, not until the hold-off of the last upstream GET
    /// expires; the GETs made meanwhile join it.
    #[tokio::test]
    async fn a_get_within_the_holdoff_waits_a_full_holdoff_and_joins() {
        let hold = Duration::from_millis(400);
        let layer = holdoff(hold, CountingUpstream::new());
        assert_eq!(get(&layer, "PV").await, Some(1.0));
        let issued = Instant::now()
            .checked_sub(hold / 2)
            .expect("the clock runs past half a hold-off");
        layer
            .gets
            .by_name
            .lock()
            .insert(RecordName::from("PV"), UpstreamGet::Idle(issued));

        let made = Instant::now();
        let (a, b, c) = tokio::join!(get(&layer, "PV"), get(&layer, "PV"), get(&layer, "PV"));
        assert!(
            made.elapsed() >= hold,
            "answered after {:?}",
            made.elapsed()
        );
        assert_eq!((a, b, c), (Some(2.0), Some(2.0), Some(2.0)));
        assert_eq!(reads(&layer, "PV"), 2);
    }

    /// A gateway source whose pvlist is replaced before and after each check
    /// it makes, over counted upstream reads.
    #[derive(Clone)]
    struct Reloading {
        src: GatewayChannelSource,
        upstream: CountingUpstream,
    }

    impl Reloading {
        fn send_gw_n_to(&self, ioc: &str) {
            let list = format!(".* ALLOW\nGW:N ALIAS {ioc}\n");
            let list = crate::pvlist::parse_pvlist(list, crate::pvlist::PvListSyntax::P4P).unwrap();
            self.src.set_pvlist(Some(Arc::new(list)));
        }
    }

    impl HeldUpstream for Reloading {
        fn upstream_name(&self, name: &[u8], peer: SocketAddr) -> Option<RecordName> {
            HeldUpstream::upstream_name(&self.src, name, peer)
        }

        fn upstream_name_checked(
            &self,
            checked: &AccessChecked,
            peer: SocketAddr,
        ) -> Option<RecordName> {
            self.src.upstream_name_checked(checked, peer)
        }

        fn read(&self, name: RecordName) -> UpstreamRead {
            self.upstream.read(name)
        }
    }

    impl ChannelSource for Reloading {
        fn list_pvs(&self) -> Vec<RecordName> {
            self.upstream.list_pvs()
        }
        async fn has_pv(&self, name: &[u8]) -> bool {
            self.upstream.has_pv(name).await
        }
        async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
            self.upstream.get_introspection(name).await
        }
        async fn get_value(&self, name: &[u8]) -> Option<PvField> {
            self.upstream.get_value(name).await
        }
        async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
            self.upstream.put_value(name, value).await
        }
        async fn is_writable(&self, name: &[u8]) -> bool {
            self.upstream.is_writable(name).await
        }
        async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
            self.upstream.subscribe(name).await
        }
        async fn revalidate_read(&self, name: &[u8], ctx: ChannelContext) -> Option<AccessChecked> {
            self.send_gw_n_to("US:CHECKED");
            let checked = self.src.revalidate_read(name, ctx).await;
            self.send_gw_n_to("US:AFTER");
            checked
        }
    }

    /// A GET reads the upstream PV of the pvlist that admitted it, not of the
    /// one a reload put in force just before or after.
    #[tokio::test]
    async fn a_held_get_reads_what_the_pvlist_of_its_check_names() {
        use crate::pva_gateway::ChannelCache;
        use epics_base_rs::runtime::task::Period;

        let client = Arc::new(epics_pva_rs::client::PvaClient::builder().build());
        let cache = ChannelCache::new(
            crate::test_reactor(),
            client,
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let source = Reloading {
            src: GatewayChannelSource::new(cache),
            upstream: CountingUpstream::new(),
        };
        source.send_gw_n_to("US:BEFORE");
        let layer = GetHoldoffLayer::new(
            Duration::ZERO,
            crate::test_reactor(),
            Arc::new(source.clone()),
        )
        .layer(source.clone());
        assert_eq!(get_from(&layer, "GW:N", test_ctx()).await, Some(1.0));
        let reads = source.upstream.reads.lock().clone();
        assert_eq!(reads, HashMap::from([(RecordName::from("US:CHECKED"), 1)]));
    }

    #[tokio::test]
    async fn different_pvs_are_held_off_independently() {
        let layer = holdoff(Duration::from_secs(60), CountingUpstream::new());
        assert_eq!(get(&layer, "X").await, Some(1.0));

        let other =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, get(&layer, "Y"));
        assert_eq!(other.await.ok(), Some(Some(1.0)));
        let same =
            // absence-window: the 60 s hold-off has no event before it ends.
            epics_base_rs::runtime::task::timeout(Duration::from_millis(200), get(&layer, "X"));
        assert!(same.await.is_err(), "a second GET of X within the hold-off");
    }

    /// Polls `get` once, with a waker that counts its wakes.
    fn poll_counted<F: Future>(get: Pin<&mut F>) -> (Poll<F::Output>, Arc<Wakes>) {
        let wakes = Arc::new(Wakes::default());
        let read = get.poll(&mut Context::from_waker(&wakes.clone().into()));
        (read, wakes)
    }

    #[derive(Default)]
    struct Wakes(std::sync::atomic::AtomicUsize);

    impl Wake for Wakes {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
    }

    impl Wakes {
        fn count(&self) -> usize {
            self.0.load(std::sync::atomic::Ordering::SeqCst)
        }
    }

    /// The server takes a GET's place among the monitor events at the wake that
    /// brings its answer: that wake is the upstream answer's own.
    #[tokio::test]
    async fn an_upstream_answer_wakes_every_get_that_joined_it() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::ZERO, upstream);
        let (mut a, mut b) = (Box::pin(get(&layer, "PV")), Box::pin(get(&layer, "PV")));
        let (first, woken_a) = poll_counted(a.as_mut());
        let (joined, woken_b) = poll_counted(b.as_mut());
        assert!(first.is_pending() && joined.is_pending());

        gate.send_replace(true);
        assert_eq!((woken_a.count(), woken_b.count()), (1, 1));
        assert_eq!((a.await, b.await), (Some(1.0), Some(1.0)));
    }

    /// Who asks once the answer has come may have seen a later event: it gets
    /// an answer of its own, also when it is the one that takes the first in.
    #[tokio::test]
    async fn a_get_made_after_the_upstream_answer_does_not_share_it() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::ZERO, upstream);
        let (mut a, mut late) = (Box::pin(get(&layer, "PV")), Box::pin(get(&layer, "PV")));
        assert!(poll_counted(a.as_mut()).0.is_pending());
        gate.send_replace(true);
        assert_eq!(late.as_mut().await, Some(2.0));
        assert_eq!(a.await, Some(1.0));
    }

    /// A poll refused for want of units has not looked for the answer: who joined
    /// after it still gets one of its own.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_refused_poll_shares_the_upstream_answer_with_none_that_joined_after_it() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::ZERO, upstream);
        let (mut a, mut late) = (Box::pin(get(&layer, "PV")), Box::pin(get(&layer, "PV")));
        assert!(poll_counted(a.as_mut()).0.is_pending());
        gate.send_replace(true);
        std::future::poll_fn(|cx| {
            while let Poll::Ready(unit) = tokio::task::coop::poll_proceed(cx) {
                unit.made_progress();
            }
            assert!(late.as_mut().poll(cx).is_pending());
            Poll::Ready(())
        })
        .await;
        assert_eq!(waiting(&layer, "PV"), 2);
        assert_eq!((late.await, a.await), (Some(2.0), Some(1.0)));
    }

    /// The GET that made an upstream GET can go in its hold-off: the one that
    /// joined it still gets its answer, and so does the next when both are gone.
    #[tokio::test]
    async fn a_get_dropped_in_its_holdoff_leaves_it_to_those_that_joined() {
        let budget = fact_budget::FACT_BUDGET;
        let layer = holdoff(Duration::from_millis(300), CountingUpstream::new());
        assert_eq!(get(&layer, "PV").await, Some(1.0));
        for (stays, answer) in [(true, 2.0), (false, 3.0)] {
            let mut first = Box::pin(get(&layer, "PV"));
            let mut second = Box::pin(get(&layer, "PV"));
            assert!(poll_counted(first.as_mut()).0.is_pending());
            assert!(poll_counted(second.as_mut()).0.is_pending());
            drop(first);
            if !stays {
                drop(second);
                assert_eq!(waiting(&layer, "PV"), 1);
                second = Box::pin(get(&layer, "PV"));
            }
            let read = epics_base_rs::runtime::task::timeout(budget, second).await;
            assert_eq!(read.ok(), Some(Some(answer)));
        }
        assert_eq!(reads(&layer, "PV"), 3);
    }

    /// A client whose timeout is shorter than the upstream takes to answer gets
    /// the answer of its first GET on the retry; who asks after it, a new one.
    #[tokio::test]
    async fn an_upstream_get_goes_on_when_the_last_get_that_waits_leaves() {
        let (upstream, gate) = CountingUpstream::held();
        let layer = holdoff(Duration::ZERO, upstream);
        for _ in 0..2 {
            assert!(
                poll_counted(Box::pin(get(&layer, "PV")).as_mut())
                    .0
                    .is_pending()
            );
        }
        let mut retry = Box::pin(get(&layer, "PV"));
        assert!(poll_counted(retry.as_mut()).0.is_pending());
        gate.send_replace(true);
        assert_eq!(retry.await, Some(1.0));
        assert_eq!(get(&layer, "PV").await, Some(2.0));
        assert_eq!(waiting(&layer, "PV"), 0);
    }

    /// With its runtime gone nothing can carry the upstream GET on: it is given
    /// up.
    #[cfg(tokio_backend)]
    #[test]
    fn a_get_that_leaves_after_its_runtime_leaves_nothing_behind() {
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let (upstream, _gate) = CountingUpstream::held();
        let layer = runtime.block_on(async { holdoff(Duration::ZERO, upstream) });
        let mut left = Box::pin(get(&layer, "PV"));
        assert!(poll_counted(left.as_mut()).0.is_pending());
        drop(runtime);
        drop(left);
        assert!(layer.gets.by_name.lock().is_empty());
    }

    /// An upstream GET that panics fails every GET that joined it, and the next
    /// one issues its own.
    #[tokio::test]
    async fn an_upstream_get_that_panics_fails_the_gets_that_joined() {
        struct Panicking;
        impl HeldUpstream for Panicking {
            fn upstream_name(&self, name: &[u8], _peer: SocketAddr) -> Option<RecordName> {
                Some(RecordName::from(name))
            }
            fn read(&self, _name: RecordName) -> UpstreamRead {
                Box::pin(async { panic!("the upstream GET") })
            }
        }
        let layer =
            GetHoldoffLayer::new(Duration::ZERO, crate::test_reactor(), Arc::new(Panicking))
                .layer(CountingUpstream::new());
        for _ in 0..2 {
            let (a, b) = tokio::join!(try_get(&layer, "PV"), try_get(&layer, "PV"));
            assert!(a.is_some() && b.is_some());
            assert_eq!(waiting(&layer, "PV"), 0);
        }
    }

    /// A PUT op is read back at once, never held off as a GET, also when the
    /// source under the hold-off opens no sink: a read-only gateway, or a
    /// peer its ACF denies write.
    #[tokio::test]
    async fn a_put_read_back_is_not_held_off() {
        for read_only in [false, true] {
            let upstream = CountingUpstream::new();
            let reads = upstream.reads.clone();
            let holdoff = GetHoldoffLayer::new(
                Duration::from_secs(60),
                crate::test_reactor(),
                Arc::new(upstream.clone()),
            );
            let chain = layer_access_control(
                upstream,
                AclConfig::default(),
                read_only,
                holdoff,
                Arc::new(NoopAudit),
            );
            let read = chain.read_checked(checked_for("PV").await, test_ctx());
            assert!(read.await.is_some(), "the GET that starts the hold-off");

            let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));
            let mut sink = chain
                .open_put(checked_for("PV").await, desc, test_ctx())
                .await
                .expect("PUT INIT")
                .expect("a sink");
            let back = epics_base_rs::runtime::task::timeout(
                fact_budget::FACT_BUDGET,
                sink.get(checked_for("PV").await, test_ctx()),
            );
            assert!(
                back.await.expect("not held off").is_ok(),
                "read_only={read_only}"
            );
            assert_eq!(reads.lock().get(&RecordName::from("PV")), Some(&2));

            // absence-window: the 60 s hold-off has no event before it ends.
            let held = epics_base_rs::runtime::task::timeout(
                Duration::from_millis(200),
                chain.read_checked(checked_for("PV").await, test_ctx()),
            );
            assert!(held.await.is_err(), "a GET is still held off");
            let delta = PvField::Scalar(ScalarValue::Double(1.0));
            let put = sink
                .put(
                    checked_for("PV").await,
                    epics_pva_rs::proto::BitSet::new(),
                    &delta,
                    test_ctx(),
                )
                .await;
            assert_eq!(put.is_err(), read_only, "read_only={read_only}");
        }
    }

    /// A failed PUT read-back is audited naming its PV through the sink the
    /// hold-off opens, as through `Audit::read_checked` without one.
    #[tokio::test]
    async fn a_failed_read_back_is_audited_with_its_pv() {
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let audit = |events: Arc<parking_lot::Mutex<Vec<_>>>| {
            AuditLayer::new(ClosureAudit(move |ev: AuditEvent| {
                events.lock().push((ev.event, ev.result, ev.error))
            }))
            .with_get()
        };
        let failing = || {
            let mut upstream = CountingUpstream::new();
            upstream.fails = true;
            ReadOnlyLayer.layer(upstream)
        };
        let desc = Arc::new(FieldDesc::Scalar(ScalarType::Double));

        let unheld = audit(events.clone()).layer(failing());
        let sink = unheld
            .open_put(checked_for("PV").await, desc.clone(), test_ctx())
            .await
            .expect("PUT INIT");
        assert!(sink.is_none(), "the server reads back through read_checked");
        let back = unheld
            .read_checked(checked_for("PV").await, test_ctx())
            .await;
        assert!(back.is_none());

        let holdoff = GetHoldoffLayer::new(
            Duration::from_secs(60),
            crate::test_reactor(),
            Arc::new(CountingUpstream::new()),
        );
        let held = audit(events.clone()).layer(holdoff.layer(failing()));
        let mut sink = held
            .open_put(checked_for("PV").await, desc, test_ctx())
            .await
            .expect("PUT INIT")
            .expect("a sink");
        let back = sink.get(checked_for("PV").await, test_ctx()).await;
        assert_eq!(
            back.err().map(|e| e.message).as_deref(),
            Some("PV 'PV' not found")
        );

        let entry = (
            AuditEventKind::Get,
            AuditResult::Failed,
            "PV 'PV' not found".to_string(),
        );
        assert_eq!(*events.lock(), [entry.clone(), entry]);
    }

    /// As in p4p, whose hold-off belongs to the upstream channel: downstream
    /// aliases of one upstream PV share one hold-off and one upstream GET.
    #[tokio::test]
    async fn aliases_of_one_upstream_pv_share_its_holdoff() {
        let aliases = &[("A1", "UP"), ("A2", "UP")];
        let (upstream, gate) = CountingUpstream::held();
        let layer = aliased_holdoff(Duration::from_secs(60), upstream, aliases);
        let (a1, a2, ()) = tokio::join!(
            get(&layer, "A1"),
            get(&layer, "A2"),
            release_when_joined(&layer, "UP", 2, &gate)
        );
        assert_eq!((a1, a2), (Some(1.0), Some(1.0)));
        assert_eq!(reads(&layer, "UP"), 1);

        let held =
            // absence-window: the 60 s hold-off has no event before it ends.
            epics_base_rs::runtime::task::timeout(Duration::from_millis(200), get(&layer, "A2"));
        assert!(
            held.await.is_err(),
            "A2 within the hold-off of the GET A1 made"
        );
    }

    #[tokio::test]
    async fn an_upstream_error_reaches_every_combined_get() {
        let (mut upstream, gate) = CountingUpstream::held();
        upstream.fails = true;
        let layer = holdoff(Duration::from_millis(300), upstream);
        let (a, b, c, ()) = tokio::join!(
            try_get(&layer, "PV"),
            try_get(&layer, "PV"),
            try_get(&layer, "PV"),
            release_when_joined(&layer, "PV", 3, &gate)
        );
        let refused = Some(OpError::failed(REFUSED));
        assert_eq!((a, b, c), (refused.clone(), refused.clone(), refused));
        assert_eq!(reads(&layer, "PV"), 1);
    }

    /// The access layers answer a GET with the error the source under them
    /// fails it with, and audit that error; one they refuse is not found.
    #[tokio::test]
    async fn the_access_layers_carry_the_reads_error() {
        let events = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let audit = {
            let events = events.clone();
            AuditLayer::new(ClosureAudit(move |ev: AuditEvent| {
                events.lock().push((ev.event, ev.result, ev.error))
            }))
            .with_get()
        };
        let mut upstream = CountingUpstream::new();
        upstream.fails = true;
        let acl = AclConfig {
            deny: vec!["DENIED".into()],
            ..Default::default()
        };
        let chain = audit.layer(ReadOnlyLayer.layer(AclLayer::new(acl).layer(upstream)));
        let get = |name: &'static str| {
            let chain = &chain;
            async move {
                let read = chain.try_read_flat_checked(checked_for(name).await, test_ctx());
                read.await.err()
            }
        };

        assert_eq!(get("PV").await, Some(OpError::failed(REFUSED)));
        assert_eq!(get("DENIED").await, Some(OpError::not_found()));
        let failed = |error: &str| (AuditEventKind::Get, AuditResult::Failed, error.to_string());
        assert_eq!(*events.lock(), [failed(REFUSED), failed("PV not found")]);
    }

    /// The gateway answers every combined GET with the upstream's own error
    /// Status, not one of its own.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_failed_upstream_get_reaches_every_combined_get_with_its_status() {
        use crate::pva_gateway::{ChannelCache, GatewayChannelSource};
        use epics_base_rs::runtime::task::Period;
        use epics_pva_rs::client::PvaClient;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};

        let (mut upstream, gate) = CountingUpstream::held();
        upstream.fails = true;
        let us = PvaServer::start(Arc::new(upstream), PvaServerConfig::isolated()).unwrap();
        let client = PvaClient::builder()
            .server_addr(us.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let gw = GatewayChannelSource::new(cache);
        let layer =
            GetHoldoffLayer::for_source(Duration::from_secs(60), crate::test_reactor(), &gw)
                .layer(gw.clone());
        let release = async {
            joined(&layer, "PV", 2).await;
            gate.send_replace(true);
        };
        let (a, b, ()) = tokio::join!(try_get(&layer, "PV"), try_get(&layer, "PV"), release);
        for e in [a, b] {
            let e = e.expect("the upstream GET fails");
            assert!(e.status.is_some(), "the upstream's Status: {e:?}");
        }
    }

    /// A reload revoking a peer's READ while its GET waits on another's
    /// upstream GET refuses it that read, which still answers the peer the
    /// reload admits.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_reload_revoking_read_during_the_holdoff_refuses_the_read() {
        use crate::pva_gateway::{ChannelCache, GatewayChannelSource};
        use epics_base_rs::runtime::task::Period;
        use epics_base_rs::server::access_security::parse_acf;
        use epics_pva_rs::client::PvaClient;
        use epics_pva_rs::server_native::config::ClientCredentials;
        use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};

        let (upstream, gate) = CountingUpstream::held();
        let reads = upstream.reads.clone();
        let us = PvaServer::start(Arc::new(upstream), PvaServerConfig::isolated()).unwrap();
        let client = PvaClient::builder()
            .server_addr(us.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let cache = ChannelCache::new(
            crate::test_reactor(),
            Arc::new(client),
            Period::new(Duration::from_secs(60)).unwrap(),
        );
        let readers = |users: &str| {
            parse_acf(format!(
                "UAG(readers) {{ {users} }}\nASG(DEFAULT) {{\n RULE(1, READ) {{ UAG(readers) }}\n}}\n"
            ))
            .unwrap()
        };
        let gw = GatewayChannelSource::enforcing(
            cache,
            Some(Arc::new(readers("alice, bob"))),
            None,
            None,
        );
        let layer =
            GetHoldoffLayer::for_source(Duration::from_secs(60), crate::test_reactor(), &gw)
                .layer(gw.clone());
        let as_user = |account: &str, port: u16| ChannelContext {
            peer: SocketAddr::from(([127, 0, 0, 1], port)),
            creds: Arc::new(ClientCredentials {
                account: account.into(),
                method: "ca".into(),
                ..(*test_ctx().creds).clone()
            }),
            ..test_ctx()
        };

        let deadline = epics_base_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
        let reload = async {
            while waiting(&layer, "PV") < 2 {
                assert!(Instant::now() < deadline, "two GETs never joined");
                epics_base_rs::runtime::task::yield_now().await;
            }
            gw.set_acf(Some(readers("alice"))).await;
            gate.send_replace(true);
        };
        let (alice, bob, ()) = tokio::join!(
            get_from(&layer, "PV", as_user("alice", 40001)),
            get_from(&layer, "PV", as_user("bob", 40002)),
            reload
        );
        assert_eq!((alice, bob), (Some(1.0), None));
        assert_eq!(reads.lock().get(&RecordName::from("PV")), Some(&1));
    }

    /// The upstream GET is made for no peer: a reload refusing the peer whose
    /// GET issued it, while that GET is held, still answers every other.
    #[tokio::test]
    async fn a_reload_refusing_the_issuing_peer_answers_the_others() {
        let bob: SocketAddr = "10.0.0.9:40000".parse().unwrap();
        let (upstream, gate) = CountingUpstream::held();
        let refused = upstream.refused.clone();
        let layer = holdoff(Duration::from_millis(300), upstream);
        let bob_ctx = ChannelContext {
            peer: bob,
            ..test_ctx()
        };
        let alice = async {
            joined(&layer, "PV", 1).await;
            get(&layer, "PV").await
        };
        let reload = async {
            joined(&layer, "PV", 2).await;
            *refused.lock() = Some(bob);
            gate.send_replace(true);
        };
        let (bob, alice, ()) = tokio::join!(get_from(&layer, "PV", bob_ctx), alice, reload);
        assert_eq!((bob, alice), (None, Some(1.0)));
        assert_eq!(reads(&layer, "PV"), 1);
    }

    /// A GET may be answered with a read issued for another peer, so one the
    /// inner source no longer admits neither joins nor issues one.
    #[tokio::test]
    async fn a_get_the_inner_source_refuses_does_not_join() {
        let refused: SocketAddr = "10.0.0.9:40000".parse().unwrap();
        let (upstream, gate) = CountingUpstream::held();
        *upstream.refused.lock() = Some(refused);
        let layer = holdoff(Duration::from_millis(300), upstream);
        let refused_ctx = ChannelContext {
            peer: refused,
            ..test_ctx()
        };

        assert_eq!(get_from(&layer, "PV", refused_ctx.clone()).await, None);
        assert_eq!(reads(&layer, "PV"), 0);
        let (admitted, other, ()) = tokio::join!(
            get(&layer, "PV"),
            get_from(&layer, "PV", refused_ctx),
            release_when_joined(&layer, "PV", 1, &gate)
        );
        assert_eq!((admitted, other), (Some(1.0), None));
        assert_eq!(reads(&layer, "PV"), 1);
    }
}
