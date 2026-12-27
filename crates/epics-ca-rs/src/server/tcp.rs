// Every `#[tokio::test]` in this file drives the async CA TCP server — the
// tokio::net accept front-end and the tasks it spawns — so none of them can be
// gated out of the exec-backend suite without gating out the server's own
// coverage. Each carries its own census marker on the line above it, vouching
// for that one test: checked to run and pass under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread` on the tokio driver.
//
// The count sits beside the test rather than in one total up here because a
// total is invalidated by an edit anywhere in a 10,000-line file, and the
// number that then disagrees is nowhere near the line that broke it.
use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::Duration;

use futures_util::{FutureExt, StreamExt};
// These `tokio::io` traits/wrappers are used only by the async accept/read
// front-end (`handle_client`, `run_circuit_writer`); the shared read helper takes
// a `tokio::io::AsyncReadExt` bound by full path. Gated to `tokio_backend`,
// with the rest of the async front-end.
#[cfg(tokio_backend)]
use tokio::io::{AsyncRead, AsyncWrite, AsyncWriteExt};
// `tokio::net::TcpListener` (and the `socket2` keepalive setup) back only the
// async accept path; a reactor-free build serves TCP through
// `server::blocking` (`std::net`), so the accept front-end is gated out there.
#[cfg(tokio_backend)]
use tokio::net::TcpListener;
use tokio::sync::broadcast;

/// The floor a positive `EPICS_CAS_INACTIVITY_TMO` is raised to.
const MIN_INACTIVITY_TMO_SECS: f64 = 30.0;

/// Application-level idle cap before forcibly closing a TCP client, on both
/// drivers. C rsrv has none: `caservertask.c:1457-1463` sets `SO_KEEPALIVE`
/// and refuses the connection if it fails, its only half-open detector. The
/// cap backs up keepalive (set in `accept_loop`, 15s idle + 5s probes) where
/// it is unreliable, such as behind NAT.
///
/// A C client receiving a continuous monitor stream may never send
/// `CA_PROTO_ECHO` (libca resets its echo timer on every received frame from
/// the server), so an inactivity timeout based purely on incoming reads
/// produces false-positive disconnects on healthy connections; the cap runs
/// from the last byte read or written instead ([`CircuitActivity`]).
///
/// `None`, the cap off as in C, unless a positive value is set.
pub(crate) fn inactivity_timeout() -> Option<Duration> {
    static RESOLVED: std::sync::OnceLock<Option<Duration>> = std::sync::OnceLock::new();
    *RESOLVED.get_or_init(resolve_inactivity_timeout)
}

/// The uncached resolution behind [`inactivity_timeout`].
fn resolve_inactivity_timeout() -> Option<Duration> {
    match crate::estdlib::env_double("EPICS_CAS_INACTIVITY_TMO") {
        Ok(v) if v > 0.0 => Some(crate::estdlib::duration_from_secs(
            v.max(MIN_INACTIVITY_TMO_SECS),
        )),
        _ => None,
    }
}

/// The one place both drivers report a circuit's reads and writes: it keeps
/// when a byte last moved either way, which is what [`inactivity_timeout`]
/// measures idleness from, and counts the bytes into
/// `ServerStats::bytes_in` / `bytes_out`. rsrv stamps `time_at_last_send` and
/// `time_at_last_recv` at the same two sites (`caserverio.c:72`,
/// `camsgtask.c:113`).
pub(crate) struct CircuitActivity {
    since: epics_base_rs::runtime::task::Instant,
    /// Nanoseconds from `since` to the latest byte read or written.
    last: std::sync::atomic::AtomicU64,
    /// `None` counts nothing (dispatch fixtures without a server).
    stats: Option<Arc<super::stats::ServerStats>>,
}

impl CircuitActivity {
    pub(crate) fn new(stats: Option<Arc<super::stats::ServerStats>>) -> Self {
        Self {
            since: epics_base_rs::runtime::task::Instant::now(),
            last: std::sync::atomic::AtomicU64::new(0),
            stats,
        }
    }

    /// A read took `n` bytes off the circuit.
    pub(crate) fn received(&self, n: usize) {
        self.moved(n, |s| &s.bytes_in);
    }

    /// A write put `n` bytes on the circuit.
    pub(crate) fn sent(&self, n: usize) {
        self.moved(n, |s| &s.bytes_out);
    }

    fn moved(
        &self,
        n: usize,
        counter: impl FnOnce(&super::stats::ServerStats) -> &std::sync::atomic::AtomicU64,
    ) {
        if n == 0 {
            return;
        }
        let at = u64::try_from(self.since.elapsed().as_nanos()).unwrap_or(u64::MAX);
        self.last.fetch_max(at, Ordering::Relaxed);
        if let Some(stats) = &self.stats {
            counter(stats).fetch_add(n as u64, Ordering::Relaxed);
        }
    }

    /// What is left of `cap` since bytes last moved; `None` once it has run out.
    pub(crate) fn idle_remaining(&self, cap: Duration) -> Option<Duration> {
        let idle = self
            .since
            .elapsed()
            .saturating_sub(Duration::from_nanos(self.last.load(Ordering::Relaxed)));
        cap.checked_sub(idle).filter(|left| !left.is_zero())
    }
}

#[cfg(tokio_backend)]
impl CircuitActivity {
    /// Resolves once `cap` passes with no byte moved.
    async fn idle_for(&self, cap: Duration) {
        while let Some(left) = self.idle_remaining(cap) {
            tokio::time::sleep(left).await;
        }
    }
}

/// Read into `buf` with an optional idle cap. If `cap` is `None`, the read
/// is unbounded (matches C `recv()` blocking semantics in `camsgtask.c`);
/// if `cap` is `Some(d)`, returns `Err(d)` once `d` passes with no byte
/// moved on the circuit either way.
#[cfg(tokio_backend)]
async fn read_with_optional_timeout<R: tokio::io::AsyncReadExt + Unpin>(
    reader: &mut R,
    buf: &mut [u8],
    cap: Option<Duration>,
    activity: &CircuitActivity,
) -> Result<std::io::Result<usize>, Duration> {
    let read = match cap {
        None => reader.read(buf).await,
        Some(d) => tokio::select! {
            biased;
            read = reader.read(buf) => read,
            () = activity.idle_for(d) => return Err(d),
        },
    };
    if let Ok(n) = read {
        activity.received(n);
    }
    Ok(read)
}

/// Parse an opt-in resource cap from an env value. `None` (variable
/// unset, empty, or unparseable) means **unbounded** — C rsrv imposes
/// no per-client channel count limit in `claim_ciu_action`
/// (`camessage.c:1182-1291`) and no per-channel subscription count
/// limit in `event_add_action` (`camessage.c:1762-1866`); both refuse
/// only on genuine memory exhaustion (`casCreateChannel` /
/// `freeListCalloc` / `db_add_event` returning NULL → `ECA_ALLOCMEM`),
/// never on a fixed count. A default cap diverged from this: a single
/// legitimate client (e.g. `caget` over a 5000-PV database) creating
/// more than the cap on one circuit was refused with `ECA_ALLOCMEM`,
/// producing a hard latency cliff at the cap boundary. A present value
/// clamps to `>= 1` (a zero cap would refuse every request).
fn parse_opt_cap(raw: Option<String>) -> Option<usize> {
    raw.and_then(|s| s.parse::<usize>().ok()).map(|n| n.max(1))
}

/// The circuit caps a server reads from its environment when it is built, as
/// `rsrv_init` reads its own variables inside `iocBuild`
/// (`caservertask.c:491-534`). C has none of these caps, so none is an
/// `rsrv_init` variable.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ServerCaps {
    /// `EPICS_CAS_MAX_CHANNELS`, per circuit. Default-unbounded (C
    /// `claim_ciu_action` parity); opt-in only.
    pub(crate) channels_per_client: Option<usize>,
    /// `EPICS_CAS_MAX_SUBS_PER_CHAN`. Default-unbounded (C `event_add_action`
    /// parity); opt-in only.
    pub(crate) subs_per_channel: Option<usize>,
    /// `EPICS_CAS_MAX_SUBSCRIBERS_PER_PV`, carried by each circuit's
    /// `EventUser`.
    subscribers_per_pv: usize,
}

impl ServerCaps {
    pub(crate) fn from_env() -> Self {
        let read = |name| parse_opt_cap(epics_base_rs::runtime::env::get_lossy(name));
        Self {
            channels_per_client: read("EPICS_CAS_MAX_CHANNELS"),
            subs_per_channel: read("EPICS_CAS_MAX_SUBS_PER_CHAN"),
            subscribers_per_pv: epics_base_rs::server::pv::max_subscribers_per_pv(),
        }
    }
}

#[cfg(test)]
mod cap_parse_tests {
    use super::parse_opt_cap;

    /// C rsrv parity: with the env var unset there is **no** cap, so a
    /// legitimate client can create unboundedly many channels /
    /// subscriptions on one circuit. This is the regression guard for
    /// the 4096-channel (and 100-subscription) latency cliff: the prior
    /// code returned a fixed default (`4096` / `100`) here.
    #[test]
    fn unset_env_is_unbounded() {
        assert_eq!(parse_opt_cap(None), None);
    }

    /// An unparseable / empty value is treated as "no valid cap
    /// configured" → unbounded, consistent with unset.
    #[test]
    fn unparseable_or_empty_is_unbounded() {
        assert_eq!(parse_opt_cap(Some(String::new())), None);
        assert_eq!(parse_opt_cap(Some("not-a-number".into())), None);
    }

    /// An explicit value still opts into a cap and clamps to `>= 1` so a
    /// stray `0` cannot refuse every request.
    #[test]
    fn explicit_value_caps_and_clamps_to_one() {
        assert_eq!(parse_opt_cap(Some("4096".into())), Some(4096));
        assert_eq!(parse_opt_cap(Some("1".into())), Some(1));
        assert_eq!(parse_opt_cap(Some("0".into())), Some(1));
    }
}

/// Per-socket send timeout. Without this, a client that stops
/// reading (frozen GUI, dead viewer holding the socket open) causes
/// every server `write` to block once the kernel send buffer fills,
/// stalling the whole per-client dispatcher task.
///
/// **This has no C counterpart.** `SO_SNDTIMEO` appears nowhere in epics-base,
/// and rsrv's `create_tcp_client` sets only `TCP_NODELAY` and `SO_KEEPALIVE`
/// (`caservertask.c:1445-1490` — the `SO_SNDBUF`/`SO_RCVBUF` pair below them is
/// inside `#if 0` and has been since 1998, so it is not set either);
/// `cas_send_bs_msg`
/// then loops on a blocking `send()` under `SEND_LOCK` with no bound at all
/// (`caserverio.c:43`), and it is the keepalive probe that eventually ends such
/// a client. So the 5 s here is this port's own choice and
/// `EPICS_CAS_SEND_TMO` its own knob — [`crate::estdlib`] classifies it as
/// exactly that, a variable outside C's `ENV_PARAM` table.
#[cfg(tokio_backend)]
fn send_timeout() -> Duration {
    static RESOLVED: std::sync::OnceLock<Duration> = std::sync::OnceLock::new();
    *RESOLVED.get_or_init(resolve_send_timeout)
}

/// The uncached resolution behind [`send_timeout`]. Resolving once per
/// process keeps a rejected value from re-printing its diagnostic on every
/// client connect.
#[cfg(tokio_backend)]
fn resolve_send_timeout() -> Duration {
    crate::estdlib::env_double("EPICS_CAS_SEND_TMO")
        .ok()
        .map(|v| crate::estdlib::duration_from_secs(v.max(0.1)))
        .unwrap_or(Duration::from_secs(5))
}

/// Cap on `TlsAcceptor::accept` duration. Without this
/// a peer that completes TCP but stalls during ClientHello holds a
/// connection slot until OS-level keepalive (15s/5s probes) reaps it
/// (~30s); coordinated peers can tie up listener resources. Default
/// 10 s, override via `EPICS_CAS_TLS_HANDSHAKE_TMO`. Floored at 1s.
///
/// `tokio_backend` as well as the TLS feature: its only callers are in
/// `handle_client`'s accept path, which is the async front-end, so with the
/// feature on and the reactor-free backend selected this function had no
/// caller left at all.
#[cfg(all(feature = "experimental-rust-tls", tokio_backend))]
fn tls_handshake_timeout() -> Duration {
    static RESOLVED: std::sync::OnceLock<Duration> = std::sync::OnceLock::new();
    *RESOLVED.get_or_init(|| {
        crate::estdlib::env_double("EPICS_CAS_TLS_HANDSHAKE_TMO")
            .ok()
            .map(|v| crate::estdlib::duration_from_secs(v.max(1.0)))
            .unwrap_or(Duration::from_secs(10))
    })
}

/// Connection lifecycle event broadcast by the TCP listener.
///
/// Marked `#[non_exhaustive]` so subsequent variants (e.g. per-monitor
/// events) can be added without breaking downstream `match` arms.
#[derive(Debug, Clone)]
#[non_exhaustive]
pub enum ServerConnectionEvent {
    /// New client connection accepted.
    Connected(SocketAddr),
    /// Client connection closed.
    Disconnected(SocketAddr),
    /// `CA_PROTO_CREATE_CHAN` succeeded for `pv_name` on `peer`. The
    /// `cid` is the client-supplied channel id from the request — pass
    /// it through to consumers so multiple channels for the same
    /// `(peer, pv_name)` pair don't collapse into one refcount slot.
    /// Used by the CA gateway to drive per-PV `Inactive` → `Active`
    /// transitions (see `ca_gateway::cache::GwPvEntry::add_subscriber`).
    ChannelCreated {
        peer: SocketAddr,
        pv_name: Arc<[u8]>,
        cid: u32,
    },
    /// `CA_PROTO_CLEAR_CHANNEL` (or implicit teardown) closed a channel
    /// for `pv_name` on `peer`. The `cid` matches the corresponding
    /// [`Self::ChannelCreated`] event one-to-one. Reverse of that event.
    ChannelCleared {
        peer: SocketAddr,
        pv_name: Arc<[u8]>,
        cid: u32,
    },
    /// `CA_PROTO_EVENT_ADD` accepted; a new subscription is live.
    ///
    /// `mask` is the validated `DBE_*` event-select mask the client
    /// requested (`1..=255`). The CA gateway consults `mask & DBE_PROPERTY`
    /// to decide, in no-cache mode, whether to spawn the upstream property
    /// monitor for this PV — mirroring C ca-gateway gating `propMonitor()`
    /// on `needPosting() && client_mask == DBE_PROPERTY`
    /// (`gatePv.cc:1749-1752`).
    SubscriptionOpened {
        peer: SocketAddr,
        pv_name: Arc<[u8]>,
        sub_id: u32,
        mask: u16,
    },
    /// `CA_PROTO_EVENT_CANCEL` or channel teardown closed a
    /// subscription.
    SubscriptionClosed {
        peer: SocketAddr,
        pv_name: Arc<[u8]>,
        sub_id: u32,
    },
}

use super::LongStringMode;
use crate::protocol::*;
use crate::server::outbox::{Credit, FrameSink, LastSent, Outbox};
pub(crate) use epics_base_rs::server::database::dbr_delivery::prepare_read;
// The accumulator is shared with the blocking driver, but this file's only
// user of it is the async `handle_client`; same gate as that fn, which is
// `tokio_backend` and not the target. Every reactor-free build reaches the
// same primitive from `server::blocking` — the two embedded targets, and a
// host `exec_backend` build with them.
#[cfg(tokio_backend)]
use crate::server::recv::{Admit, Gate, RecvAccumulator};
// `OutboxDrain` is consumed only by the async `run_circuit_writer`; same gate.
use crate::server::frame::{FrameBuf, PooledFrame, size_dbr_reply};
#[cfg(tokio_backend)]
use crate::server::outbox::OutboxDrain;
#[cfg(tokio_backend)]
use crate::server::pause;
use crate::server::udp::{Asked, LookUp, Over, WaitingSearches};
use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::channel_io::{
    CreateRefusal, get_full_snapshot, read_ack_state, try_get_read_snapshot_local,
};
// The accept backoff is shared with the blocking driver, but this file's only
// user of it is the async `accept_loop`; same gate as that fn. Reactor-free
// builds reach the same primitive from `server::blocking`.
#[cfg(tokio_backend)]
use epics_base_rs::runtime::accept::AcceptBackoff;
use epics_base_rs::runtime::sync::{HandOverMutex, mpsc};
use epics_base_rs::runtime::time::deadline_after;
use epics_base_rs::server::access_security::{AccessLevel, AccessSecurityConfig};
use epics_base_rs::server::database::filters::ChannelCreateError;
use epics_base_rs::server::database::{Lookup, NameSearch, PvDatabase};
use epics_base_rs::server::pv::{IoBlocked, WriteEnd};
use epics_base_rs::types::{DbFieldType, EpicsValue, encode_dbr_into, native_type_for_dbr};

pub(crate) use epics_base_rs::server::database::channel_io::ChannelTarget;

/// The CA status a *database put* reports to the client.
///
/// C decides this by LAYER, not by which database error came back:
/// `write_action` (`rsrv/camessage.c:773-789`) answers a failed
/// `dbChannel_put` with `ECA_PUTFAIL` whatever the `dbStatus` was, and
/// `write_notify_reply` (`camessage.c:1386-1390`) maps every
/// `status != notifyOK` to the same `ECA_PUTFAIL`. The type errors —
/// `ECA_BADTYPE` — belong to the gates ABOVE the put (`caNetConvert`,
/// `camessage.c:753-766`; the standalone `INVALID_DB_REQ` gate above it is
/// not at the pin — `4128a7c07` adds it), which run first and tear the
/// connection down; a *value* that the field's converter refuses is not a
/// wire-type error and can never be reported as one.
///
/// Constructing the reply status only through this type is what keeps that
/// true. [`CaError::to_eca_status`](epics_base_rs::error::CaError::to_eca_status)
/// is the CLIENT-side table and is deliberately wider: it also answers for
/// libca's own local statuses — `ECA_TIMEOUT`, `ECA_TOLARGE`, `ECA_BADTYPE`
/// — which by the time rsrv reaches `dbChannel_put` have already been
/// answered by the gates above it. Every error left at this point is a
/// database refusal: C's `SPC_NOMOD` refusal is `rsrvCheckPut`'s, above the
/// put, and here that is the channel's access gate, not this table.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct PutStatus(u32);

impl PutStatus {
    /// The put reached the database and was accepted.
    const OK: Self = Self(ECA_NORMAL);

    /// The status for a put the database refused.
    fn of_failure(err: &epics_base_rs::error::CaError) -> Self {
        use epics_base_rs::error::CaError;
        Self(match err {
            // Not an rsrv case — its database is local. A target removed
            // under the put, record or simple PV, is a refusal below instead.
            CaError::Disconnected | CaError::Shutdown | CaError::Io(_) => ECA_DISCONN,
            // Every way the database can refuse a put — a value the field's
            // converter rejects, a menu string that names no choice, a
            // record-side veto or `S_db_noMod` raised inside `dbPutField`,
            // the status a plain put's process cycle returned — is C's
            // `dbStatus < 0`. A second put-callback for the record is not
            // among them: the database queues it on the record's restart
            // list, so [`PutNotifySlot`] is this server's only source of
            // ECA_PUTCBINPROG and it answers a timed-out predecessor.
            _ => ECA_PUTFAIL,
        })
    }

    /// The status of a completed put, ready for the wire.
    fn eca(self) -> u32 {
        self.0
    }
}

#[cfg(test)]
mod put_status_tests {
    //! The boundary this type exists to hold: a refusal from INSIDE the
    //! database put is `ECA_PUTFAIL` no matter which error the record layer
    //! raised.
    //!
    //! Measured on the C softIoc (`record(ai,"MEAS:A") {}`):
    //! `caput MEAS:A.PHAS 32768` and `caput MEAS:A.RVAL notanumber` both print
    //! "Channel write request failed" (`ECA_PUTFAIL`).

    use super::*;
    use epics_base_rs::error::{CaError, DbStatus};

    /// Every way the database can refuse a value is C's `dbStatus < 0`, and
    /// C answers all of them with one status. In particular none of them may
    /// answer `ECA_BADTYPE`: the wire type was already accepted by the gate
    /// above (C `caNetConvert`), so "the data type specified is invalid" is a
    /// statement the put path is not entitled to make.
    #[test]
    fn every_database_refusal_is_putfail_and_never_badtype() {
        let refusals = [
            CaError::InvalidValue("32768 overflows DBF_SHORT".into()),
            CaError::TypeMismatch("string into a numeric field".into()),
            CaError::UnsupportedType(epics_base_rs::types::DBR_STRING),
            CaError::BadField("S_db_badField".into()),
            CaError::BadChoice("S_db_badChoice".into()),
            CaError::PutDisabled("DISP".into()),
            CaError::FieldNotFound("NOSUCH".into()),
            // `S_db_noMod` from inside `dbPutField` (`dbAccess.c:1254-1255`):
            // only `SPC_NOMOD` is refused above the put.
            CaError::ReadOnlyField("RTYP".into()),
            // A positive status too: `dbChannel_put` folds every non-zero
            // `dbPutField` status to -1 before rsrv tests `< 0`
            // (`db_access.c:980`).
            CaError::ProcessStatus(DbStatus::new(-1).unwrap()),
            CaError::ProcessStatus(DbStatus::new((514 << 16) | 5).unwrap()),
        ];
        for err in &refusals {
            let status = PutStatus::of_failure(err).eca();
            assert_ne!(
                status, ECA_BADTYPE,
                "{err:?}: the wire type passed `caNetConvert` — a value the field \
                 refuses is not a type error"
            );
            assert_eq!(
                status, ECA_PUTFAIL,
                "{err:?}: C `write_action` answers every failed dbChannel_put with \
                 ECA_PUTFAIL (camessage.c:781-789)"
            );
        }
    }

    /// An accepted put is not a failure status.
    #[test]
    fn an_accepted_put_is_normal() {
        assert_eq!(PutStatus::OK.eca(), ECA_NORMAL);
    }
}

/// How long C lets a channel's previous put-callback stay busy before it
/// gives up on it — `epicsEventWaitWithTimeout(client->blockSem, 60.0)` in
/// `write_notify_action` (`camessage.c:1668`). Reaching it is the ONLY
/// condition under which this layer emits ECA_PUTCBINPROG.
const PUT_NOTIFY_BLOCK_TIMEOUT: Duration = Duration::from_secs(60);

/// Who owns one in-flight put-callback's single client reply — and, with it,
/// that put's put-log bracket.
///
/// C carries both on `pciu->pPutNotify`: `busy` says the put-callback is still
/// outstanding, and `asWritePvt` is the `asTrapWriteWithData` handle whichever
/// path answers the request must close — `camessage.c:1691-1703` lifts it out
/// of the record and calls `asTrapWriteAfter` itself. Holding them in one cell
/// is what stops a reply and its bracket from being closed by different paths:
/// [`claim`](Self::claim) hands out both together, once.
///
/// "Still busy" is the negation of "reply claimed", so it is one atomic with
/// one meaning rather than a `busy` flag and a `responded` flag that can
/// disagree.
struct PutNotifyCompletion {
    replied: AtomicBool,
    log: std::sync::Mutex<PutLog>,
    /// Sender of the "this put-callback is answered" signal the channel's next
    /// WRITE_NOTIFY waits on. [`claim`](Self::claim) moves it into the
    /// [`PutNotifyReply`] it hands out, so the successor is released when that
    /// token dies — which is AFTER the circuit's event consumer has staged the
    /// reply it owns, the token riding with the frame as its hold. C
    /// signals `client->blockSem` from the tail of `write_notify_reply`
    /// (`camessage.c:1429`), once every queued reply is committed, for exactly
    /// that reason: a successor woken at claim time can put its own reply on
    /// the socket ahead of the predecessor's.
    settled: std::sync::Mutex<Option<tokio::sync::watch::Sender<()>>>,
}

/// What a put still owes the logs when it ends: its trap-write AfterWrite and,
/// if the PV had not settled the write when the request was served, its audit
/// line. A record's put-callback dropped before [`end`](Self::end) was
/// cancelled, and its AfterWrite says so; a PV's write goes on without its
/// client, so its log goes to [`LeftWrites`].
#[derive(Default)]
struct PutLog {
    trap: Option<epics_base_rs::server::access_security::TrapWriteGuard>,
    audit: Option<HeldAudit>,
}

impl PutLog {
    /// The put ended with ECA `status`.
    fn end(&mut self, status: u32) {
        let ok = status == ECA_NORMAL;
        if let Some(mut line) = self.audit.take() {
            line.result = if ok { "ok" } else { "fail" };
        }
        if let Some(mut guard) = self.trap.take() {
            if ok {
                guard.complete("ok");
            } else {
                guard.complete(&format!("eca:0x{status:04x}"));
            }
        }
    }

    /// Nobody is left to hear how the put ends; its value may be written.
    fn end_unknown(&mut self) {
        self.audit = None;
        if let Some(mut guard) = self.trap.take() {
            guard.complete("unknown");
        }
    }

    fn is_ended(&self) -> bool {
        self.trap.is_none() && self.audit.is_none()
    }
}

/// The PV writes their clients no longer wait for, each kept until it ends,
/// so that its log says what became of the value. One per server: once the
/// server and its circuits have let go of it, what is left ends "unknown".
/// Each PV bounds its share by the writes it takes before it postpones the
/// next, whoever sent them.
pub(crate) struct LeftWrites {
    server: tokio::sync::watch::Sender<()>,
    /// Closed once the last write is logged; see [`Self::new`].
    owed: tokio::sync::mpsc::Sender<std::convert::Infallible>,
}

impl Default for LeftWrites {
    fn default() -> Self {
        Self::new().0
    }
}

/// A write in [`LeftWrites`]. However the wait for it ends, its log does.
struct LeftWrite {
    end: WriteEnd,
    log: PutLog,
    _owed: tokio::sync::mpsc::Sender<std::convert::Infallible>,
}

impl Drop for LeftWrite {
    fn drop(&mut self) {
        self.log.end_unknown();
    }
}

impl LeftWrites {
    /// With what closes when every circuit is gone and every write logged.
    fn new() -> (Self, tokio::sync::mpsc::Receiver<std::convert::Infallible>) {
        let (owed, all_logged) = tokio::sync::mpsc::channel(1);
        let server = tokio::sync::watch::Sender::default();
        (Self { server, owed }, all_logged)
    }

    fn keep(&self, end: WriteEnd, log: PutLog) {
        if log.is_ended() {
            return;
        }
        let mut write = LeftWrite {
            end,
            log,
            _owed: self.owed.clone(),
        };
        if let Some(status) = write.end.try_end() {
            write.log.end(posted_status(status));
            return;
        }
        let mut server = self.server.subscribe();
        // Not in the waker of the write's end: it runs under the PV's lock,
        // and a trap-write listener may use the PV.
        epics_base_rs::runtime::task::spawn_background(
            epics_base_rs::runtime::task::CallbackPriority::Low,
            async move {
                tokio::select! {
                    biased;
                    status = &mut write.end => write.log.end(posted_status(status)),
                    _ = server.changed() => {}
                }
            },
        );
    }
}

/// The ECA status of a write its PV's write IO ended.
fn posted_status(status: Result<(), epics_base_rs::error::DbStatus>) -> u32 {
    match status {
        Ok(()) => ECA_NORMAL,
        Err(_) => ECA_PUTFAIL,
    }
}

/// What the circuits of one server share.
#[cfg(tokio_backend)]
#[cfg_attr(test, derive(Default))]
pub(crate) struct ServerWide {
    pub(crate) left_writes: Arc<LeftWrites>,
    /// Shared with the searches that come as datagrams.
    pub(crate) waiting: Arc<WaitingSearches>,
    /// Held by each circuit's writer while it runs; see
    /// [`ServerLeaves::all_sent`]. `None` only in tests.
    pub(crate) sending: Option<tokio::sync::mpsc::Sender<std::convert::Infallible>>,
}

/// What a server that stops waits for.
#[cfg(tokio_backend)]
pub(crate) struct ServerLeaves {
    /// Closes when every circuit is gone and every write logged.
    pub(crate) all_logged: tokio::sync::mpsc::Receiver<std::convert::Infallible>,
    /// Closes when every circuit has sent what it had staged. Dropping it
    /// cuts off, all at once, those whose peers have not taken it by then.
    pub(crate) all_sent: tokio::sync::mpsc::Receiver<std::convert::Infallible>,
}

#[cfg(tokio_backend)]
impl ServerWide {
    pub(crate) fn new() -> (Self, ServerLeaves) {
        let (left_writes, all_logged) = LeftWrites::new();
        let (sending, all_sent) = tokio::sync::mpsc::channel(1);
        let shared = Self {
            left_writes: Arc::new(left_writes),
            waiting: Arc::default(),
            sending: Some(sending),
        };
        let leaves = ServerLeaves {
            all_logged,
            all_sent,
        };
        (shared, leaves)
    }
}

/// A `caput` audit line whose result is not known yet. It is written when this
/// drops, with the `result` it holds then.
struct HeldAudit {
    logger: crate::audit::AuditLogger,
    peer: String,
    user: String,
    host: String,
    pv: String,
    value: String,
    result: &'static str,
}

impl Drop for HeldAudit {
    fn drop(&mut self) {
        self.logger.log(crate::audit::AuditEvent {
            event: "caput",
            peer: &self.peer,
            user: &self.user,
            host: &self.host,
            pv: &self.pv,
            value: &self.value,
            result: self.result,
        });
    }
}

/// Proof that its holder owns a put-callback's one client reply, carrying the
/// two things that must be released with it: the put's [`PutLog`], whose
/// trap-write bracket C closes with `asTrapWriteAfter`, and the signal that
/// frees the channel's waiting successor. Dropping a record's without ending
/// the log fires the guard's cancel AfterWrite, the balance C gets from
/// `asTrapWriteAfter` on a cancelled put.
///
/// Both ride in the token rather than being released by whoever remembers to,
/// so every path that can own a reply — the completion tail, the
/// overdue-predecessor supersede, an unwind between the claim and the frame —
/// releases them exactly once.
struct PutNotifyReply {
    log: PutLog,
    /// Dropped, never sent: the waiter asks only whether this token died.
    /// Carrying no value is what lets a sender dropped un-sent — a cancelled
    /// notify, an unwind, a registration torn down with its channel — end the
    /// wait exactly as a reply does.
    _settled: Option<tokio::sync::watch::Sender<()>>,
}

impl PutNotifyCompletion {
    /// The completion and the handle a successor on the same channel waits on.
    /// One call because the two ends of that signal are only ever created
    /// together; the receiver goes to the registration this completion is
    /// installed with ([`InFlightPutNotify::settled`]).
    fn new(log: PutLog) -> (Arc<Self>, tokio::sync::watch::Receiver<()>) {
        let (settled, wait) = tokio::sync::watch::channel(());
        (
            Arc::new(Self {
                replied: AtomicBool::new(false),
                log: std::sync::Mutex::new(log),
                settled: std::sync::Mutex::new(Some(settled)),
            }),
            wait,
        )
    }

    /// [`Self::new`] for a put-callback answered as it registers: the reply is
    /// owned from the start, so no other path can claim it, and its log is
    /// already ended.
    fn new_claimed() -> (Arc<Self>, tokio::sync::watch::Receiver<()>, PutNotifyReply) {
        let (settled, wait) = tokio::sync::watch::channel(());
        (
            Arc::new(Self {
                replied: AtomicBool::new(true),
                log: std::sync::Mutex::default(),
                settled: std::sync::Mutex::new(None),
            }),
            wait,
            PutNotifyReply {
                log: PutLog::default(),
                _settled: Some(settled),
            },
        )
    }

    /// Take this put-callback's reply. `None` for every caller after the
    /// first, so one ioid can never draw two replies.
    fn claim(&self) -> Option<PutNotifyReply> {
        if self.replied.swap(true, Ordering::AcqRel) {
            return None;
        }
        Some(PutNotifyReply {
            log: std::mem::take(&mut *self.log.lock().expect("put-notify log poisoned")),
            _settled: self
                .settled
                .lock()
                .expect("put-notify settle signal poisoned")
                .take(),
        })
    }
}

/// A channel's registered in-flight `CA_PROTO_WRITE_NOTIFY` put-callback — C
/// `pciu->pPutNotify` once `busy = TRUE` (`camessage.c:1729`).
struct InFlightPutNotify {
    completion: Arc<PutNotifyCompletion>,
    /// Reply shape the overdue branch echoes: C
    /// `putNotifyErrorReply(client, &pPutNotify->msg, ECA_PUTCBINPROG)`
    /// (`camessage.c:1701`) frames it from the SAVED request, never from the
    /// one that just arrived.
    reply: WriteNotifyReply,
    /// When it was registered — `camessage.c:1668` measures its 60 s
    /// `blockSem` wait from here.
    busy_since: std::time::Instant,
    /// Closes once this put-callback's reply has been written, or once its
    /// completion is destroyed without one; nothing is ever sent on it. The
    /// channel's next WRITE_NOTIFY waits on a clone while this stays
    /// registered, so the re-run it is postponed into tests the same signal.
    settled: tokio::sync::watch::Receiver<()>,
}

/// The wait a WRITE_NOTIFY is postponed on while its channel's previous
/// put-callback is unanswered: C's `blockSem` wait, measured from when the
/// predecessor registered.
pub(crate) struct PutNotifyWait {
    settled: tokio::sync::watch::Receiver<()>,
    deadline: std::time::Instant,
}

impl PutNotifyWait {
    async fn signalled(&mut self) {
        // `changed` returns only once every sender is gone: nothing is sent.
        let _ = epics_base_rs::runtime::task::timeout(
            self.deadline
                .saturating_duration_since(std::time::Instant::now()),
            self.settled.changed(),
        )
        .await;
    }
}

/// What a postponed request waits for before it runs again, and where it
/// runs again from.
///
/// A request handler never waits: the blocking driver holds its client lock
/// across the handler, and the event thread needs that lock to retire a
/// destroyed channel, so a wait in there can stall the very reply it waits
/// for. Each wait is returned as one of these instead and taken by the driver
/// with the client let go — pcas lets `casClientMutex` go with the request
/// held (casStrmClient.cc:115-125), and C rsrv lets `putNotifyLock` go before
/// its `blockSem` wait (camessage.c:1667-1668).
pub(crate) enum Blocked {
    /// The PV ended no IO yet (pcas `S_casApp_postponeAsyncIO`). The request
    /// runs again from the top, gates included, as pcas re-processes it
    /// (casStrmClient.cc:1133-1167).
    Pv(IoBlocked),
    /// The channel's previous put-callback is unanswered (C `blockSem`). The
    /// put resumes at that wait with what its gates admitted.
    PutNotify(PutNotifyWait, AdmittedPut),
    /// A cleared channel's answered put-callback reply is not staged yet
    /// ([`PutNotifySlot::flush`]). The CLEAR_CHANNEL is served; its reply,
    /// held here, is written once that one is. It closes as
    /// [`InFlightPutNotify::settled`] does.
    Flush(tokio::sync::watch::Receiver<()>, Vec<u8>),
}

/// Where a postponed request picks up once its [`Blocked`] signals.
pub(crate) enum Resume {
    /// From the top, gates included: a request just read, or one a PV
    /// postponed.
    Dispatch,
    /// At its channel's put-callback wait, with what its gates admitted.
    Put(AdmittedPut),
    /// Nowhere: the request is served, and this is the reply it still owes.
    Reply(Vec<u8>),
}

impl Blocked {
    pub(crate) async fn signalled(&mut self) {
        match self {
            Self::Pv(blocked) => blocked.signalled().await,
            Self::PutNotify(wait, _) => wait.signalled().await,
            Self::Flush(settled, _) => {
                let _ = settled.changed().await;
            }
        }
    }

    pub(crate) fn into_resume(self) -> Resume {
        match self {
            Self::Pv(_) => Resume::Dispatch,
            Self::PutNotify(_, put) => Resume::Put(put),
            Self::Flush(_, reply) => Resume::Reply(reply),
        }
    }
}

/// A write that passed every gate of [`serve_write_head`] — SID, type, count
/// clamp, write access, size — on arrival. Only that function makes one, so a
/// put callback resumed from its channel's put-callback wait through
/// [`write_admitted`] meets none of them again: C `write_notify_action` runs
/// `rsrvCheckPut` once, before its `blockSem` wait (camessage.c:1653, :1668),
/// and an access change during the wait does not refuse it.
pub(crate) struct AdmittedPut {
    grant: crate::server::access_token::WriteGranted,
    wire_type: AcceptedWriteType,
    /// Clamped to the channel's element count.
    count: u32,
}

/// Single owner of a channel's in-flight put-callback registration, and of the
/// one rule this layer has about ECA_PUTCBINPROG.
///
/// C `write_notify_action` (`camessage.c:1660-1706`) does not refuse a
/// WRITE_NOTIFY that arrives while the channel's previous put-callback is
/// still busy, and it does not run it either: the client's receive thread
/// WAITS on `client->blockSem` until the predecessor has been answered. Only
/// when that wait runs out does it `dbNotifyCancel` the predecessor and send
/// ECA_PUTCBINPROG, addressed to the PREDECESSOR's saved `msg`
/// (`camessage.c:1701` — the sole site that status has in all of rsrv). The
/// arriving request is never the one refused.
///
/// That wait is the whole of the ordering guarantee for two put-callbacks on
/// ONE channel: the second is not submitted until the first's reply is out, so
/// there is no race for the outbox for anything downstream to decide. Two on
/// one *record* are a different pair, ordered by the database's restart list.
///
/// So the rule here is "emit only on C's timeout path": a predecessor that
/// settles within [`PUT_NOTIFY_BLOCK_TIMEOUT`] draws no frame at all.
/// A second put-callback is not a database-level refusal either — the database
/// queues it on the record's restart list — so this slot is the server's only
/// source of the status.
///
/// Both receive loops reach this through [`serve_write_head`], which also
/// performs the registration, so neither can serialise on its own terms.
#[derive(Clone, Default)]
pub(crate) struct PutNotifySlot {
    inner: Arc<parking_lot::Mutex<Option<InFlightPutNotify>>>,
}

impl PutNotifySlot {
    /// Register a freshly forked put-callback as the channel's in-flight one,
    /// replacing whatever the slot held — C overwrites the single
    /// `pciu->pPutNotify` the same way.
    fn install(&self, inflight: InFlightPutNotify) {
        *self.inner.lock() = Some(inflight);
    }

    /// C `db_flush_extra_labor_event` for a channel being cleared
    /// (`camessage.c:1906`): the wait for a reply its put-callback was
    /// answered with that the circuit's event consumer has not staged yet,
    /// which the CLEAR_CHANNEL reply must not overtake. `None` once it is
    /// staged, or while the put-callback is unanswered: C's flush waits only
    /// on labor already queued (`dbEvent.c:647`). It has no time limit, as
    /// `db_sync_event` has none: [`PUT_NOTIFY_BLOCK_TIMEOUT`] bounds a wait
    /// for a put that may never complete, and this one has.
    fn flush(&self) -> Option<tokio::sync::watch::Receiver<()>> {
        let slot = self.inner.lock();
        let reg = slot.as_ref()?;
        let owed =
            reg.completion.replied.load(Ordering::Acquire) && reg.settled.has_changed().is_ok();
        owed.then(|| reg.settled.clone())
    }

    /// C `write_notify_action`'s serialisation block (`camessage.c:1660-1706`),
    /// run before this WRITE_NOTIFY's first side effect. `None` lets the
    /// arriving request proceed: nothing is registered, the predecessor is
    /// answered, or it has outstayed [`PUT_NOTIFY_BLOCK_TIMEOUT`] and has just
    /// drawn ECA_PUTCBINPROG for its own ioid. `Some` postpones the request
    /// ([`Blocked::PutNotify`]) until one of those holds; it then resumes
    /// here, C's `while (busy)` loop, and not at its gates.
    ///
    /// The held request parks everything behind it, which is what C's
    /// `epicsEventWaitWithTimeout` does to the client's receive thread — so a
    /// `CA_PROTO_ECHO` queued behind a second put-callback is answered late on
    /// both. The database below is reached only once this returns `None`.
    ///
    /// `peer` and `paddr` are what C's `log_header` prints for a timed-out
    /// predecessor: the client and the address of the channel the saved `msg`
    /// addresses.
    fn serialize(
        &self,
        writer: &impl FrameSink,
        peer: &str,
        paddr: usize,
        client_minor: u16,
    ) -> CaResult<Option<PutNotifyWait>> {
        let reg = {
            let mut slot = self.inner.lock();
            match slot.take() {
                // Nothing registered — C's `else` arm, which allocates a fresh
                // `pPutNotify` and sends nothing.
                None => return Ok(None),
                // `has_changed` errs once every sender is gone: a reply token
                // that died after its frame was written, or a completion
                // destroyed without one (a cancelled notify, a registration
                // torn down with its channel). The deadline is measured from
                // when the predecessor registered rather than from this
                // arrival, so a channel cannot extend C's 60 s by writing
                // again.
                Some(reg)
                    if reg.settled.has_changed().is_ok()
                        && reg.busy_since.elapsed() < PUT_NOTIFY_BLOCK_TIMEOUT =>
                {
                    let wait = PutNotifyWait {
                        settled: reg.settled.clone(),
                        deadline: deadline_after(reg.busy_since, PUT_NOTIFY_BLOCK_TIMEOUT),
                    };
                    *slot = Some(reg);
                    return Ok(Some(wait));
                }
                Some(reg) => reg,
            }
        };
        // Deregistered either way, and `claim` tells the two apart: a
        // predecessor that answered itself has spent its reply and draws
        // nothing — C's second `busy` re-test under `putNotifyLock`
        // (`camessage.c:1684-1686`) — while the timed-out one is still
        // claimable, which is this layer's sole source of ECA_PUTCBINPROG.
        let Some(reply_token) = reg.completion.claim() else {
            return Ok(None);
        };
        // C logs the saved `msg`, copied after the count clamp
        // (`camessage.c:1731`), before the frame (`:1698-1701`).
        let mut msg = reg.reply.req_hdr;
        if msg.extended_count.is_some() {
            msg.extended_count = Some(reg.reply.write_count);
        } else {
            msg.count = reg.reply.write_count as u16;
        }
        print_log_header(
            peer,
            &msg,
            "put call back time out",
            0,
            Some(std::ptr::without_provenance(paddr)),
        );
        // Dropping the token un-completed closes the put-log bracket with the
        // guard's cancel AfterWrite — C `asTrapWriteAfter(asWritePvtTmp)`.
        drop(reply_token);
        send_put_notify_response(
            writer,
            NotifyReplyKind::Error,
            reg.reply.write_type,
            reg.reply.write_count,
            ECA_PUTCBINPROG,
            reg.reply.ioid,
            ReplyContext {
                req_hdr: reg.reply.req_hdr,
                client_minor,
            },
        )?;
        Ok(None)
    }
}

type TableCounter = fn(&super::stats::ServerStats) -> &std::sync::atomic::AtomicU64;

/// One channel or monitor in a circuit's table as `ServerStats` counts it:
/// opened when it enters the table, closed when it is dropped, so every way
/// out (CLEAR_CHANNEL, EVENT_CANCEL, destruction, disconnect, either driver
/// dropping its [`ClientState`]) closes it exactly once.
struct TableCount {
    /// `None` counts nothing (dispatch fixtures without a server).
    stats: Option<Arc<super::stats::ServerStats>>,
    closed: TableCounter,
}

impl TableCount {
    fn channel(stats: &Option<Arc<super::stats::ServerStats>>) -> Self {
        Self::open(
            stats,
            |s| &s.channels_opened_total,
            |s| &s.channels_closed_total,
        )
    }

    fn subscription(stats: &Option<Arc<super::stats::ServerStats>>) -> Self {
        Self::open(
            stats,
            |s| &s.subscriptions_opened_total,
            |s| &s.subscriptions_closed_total,
        )
    }

    fn open(
        stats: &Option<Arc<super::stats::ServerStats>>,
        opened: TableCounter,
        closed: TableCounter,
    ) -> Self {
        if let Some(s) = stats {
            opened(s).fetch_add(1, Ordering::Relaxed);
        }
        Self {
            stats: stats.clone(),
            closed,
        }
    }
}

impl Drop for TableCount {
    fn drop(&mut self) {
        if let Some(s) = &self.stats {
            (self.closed)(s).fetch_add(1, Ordering::Relaxed);
        }
    }
}

struct ChannelEntry {
    _counted: TableCount,
    target: ChannelTarget,
    /// This channel's asLib client; each of its monitors holds a clone.
    rights: Arc<ChannelRights>,
    /// A put was refused while the client held the write right by the last
    /// notice sent. Set by [`ClientState::put_access`], taken by
    /// [`reeval_access_rights`].
    put_refused: AtomicBool,
    cid: u32,
    /// PV name as the client originally requested it (with any
    /// `.FIELD` suffix). Retained so the `ChannelCleared` lifecycle
    /// event can emit the same name as `ChannelCreated`, and shared with
    /// every lifecycle event rather than copied into it.
    pv_name: Arc<[u8]>,
    /// Raw channel-filter JSON suffix the client appended after the
    /// record (epics-base 3.15.7). `None` for ordinary channels;
    /// `Some` when the client requested `REC.{"dbnd":{"d":0.5}}`
    /// etc. Validated by `try_parse_filter_chain` at
    /// `CA_PROTO_CREATE_CHAN` (a bad suffix is rejected with
    /// `CREATE_CH_FAIL` and no `ChannelEntry` is stored), then re-parsed
    /// per delivery via `ChannelEntry::filter_chain` so each subscriber
    /// and the READ path get a fresh stateful chain.
    filter_suffix: Option<String>,
    /// Single owner of this channel's in-flight `CA_PROTO_WRITE_NOTIFY`
    /// put-callback registration — C `pciu->pPutNotify`, one per channel
    /// (`rsrv/camessage.c:1660-1732`). Registered and consulted by
    /// [`serve_write_head`], so both receive loops get the same rule. See
    /// [`PutNotifySlot`]. `Arc`-backed so the completion path and a later
    /// request share it without re-borrowing `state.channels`.
    put_notify_slot: PutNotifySlot,
    /// long-string boundary conversion this channel applies on every
    /// GET/monitor delivery (and the matching native-type override set
    /// at channel-create time). `DollarChar` = client appended `$` to a
    /// string or link field (C `dbAccess.c:682-701`): delivered as a
    /// `DBR_CHAR` array. `NativeString` = plain access to a
    /// long-string *record* field (lsi/lso VAL & OVAL, printf VAL),
    /// which C `cvt_dbaddr` presents as a scalar `DBF_STRING`. `Plain`
    /// for every other channel.
    long_string_mode: LongStringMode,
    /// `pciu->dbch` as a trapped put's listeners get it.
    trap_channel: epics_base_rs::server::access_security::TrapWriteChannel,
    /// Final (post-filter) element count announced to the client at
    /// `CA_PROTO_CREATE_CHAN` — the port's `dbChannelFinalElements`
    /// equivalent. Every request's wire element count is clamped to this
    /// ceiling on READ / READ_NOTIFY / EVENT_ADD so an oversized
    /// `m_count` cannot drive the reply zero-fill
    /// (`size_dbr_reply` / the steady-state monitor
    /// producer) past the channel's real capacity. Mirrors epics-base
    /// PR #934's `if (mp->m_count > dbChannelFinalElements(pciu->dbch))
    /// mp->m_count = dbChannelFinalElements(pciu->dbch);` clamp. This is
    /// the channel's true capacity (NELM), NOT the live value length
    /// (`snapshot.value.count()`, which is NORD for a partially-filled
    /// waveform) — clamping to the live length would truncate a
    /// legitimate `caget -# NELM` on a dynamic waveform.
    final_element_count: u32,
    /// The field's own element count, C `paddr->no_elements`: what an
    /// autosize request reads, whatever the filters make of the log
    /// (`camessage.c:507-509`).
    field_element_count: u32,
    /// The subscriptions installed on this channel, and their one owner on
    /// either driver — C `pciu->eventq`, the per-channel `event_ext` list
    /// `clear_channel_reply` drains (`camessage.c:1891-1904`). In install
    /// order: a sub_id may be installed twice and EVENT_CANCEL takes the first.
    subscriptions: Vec<ChannelMonitor>,
    /// The deferred writes made on this channel, C `pciu->pPutNotify`: taking
    /// one off frees it, as [`ChannelWrite`] says. After `subscriptions`, the
    /// order C's teardown frees them in (`destroyAllChannels`,
    /// `caservertask.c:1163-1180`).
    writes: Vec<ChannelWrite>,
    /// The channel as its PV's attach hook counts it, closed after its
    /// monitors. See [`AttachHook`](epics_base_rs::server::pv::AttachHook).
    _attached: Option<epics_base_rs::server::pv::Attached>,
}

/// One subscription as its channel owns it, C's `event_ext`. Taking it off
/// the channel is its whole teardown, whatever takes it: the drop revokes the
/// gate, then the fields go in declaration order.
pub(crate) struct ChannelMonitor {
    /// What its updates are framed from, and its gate.
    pub monitor: Arc<CircuitMonitor>,
    /// Its slot on the circuit's queue (C `evSubscrip`). Dropping it is C
    /// `db_cancel_event`: the slot and its queued entries go at once.
    reader: epics_base_rs::server::event_queue::EventReader,
    _producer: ProducerRow,
    _counted: TableCount,
    /// The monitor as its PV's attach hook counts it.
    _attached: Option<epics_base_rs::server::pv::Attached>,
}

/// What a channel or monitor on `target` holds open on its PV's attach hook.
fn attach(
    target: &ChannelTarget,
    what: epics_base_rs::server::pv::Attach,
) -> Option<epics_base_rs::server::pv::Attached> {
    match target {
        ChannelTarget::SimplePv(pv) => pv.attachment(what),
        ChannelTarget::RecordField { .. } => None,
    }
}

impl ChannelMonitor {
    pub(crate) fn id(&self) -> epics_base_rs::server::event_queue::AttachId {
        self.reader.id()
    }
}

impl Drop for ChannelMonitor {
    /// Before whatever the removal confirms is queued, so no frame for this
    /// monitor follows it: see [`MonitorGate`](crate::server::outbox::MonitorGate).
    fn drop(&mut self) {
        self.monitor.gate.revoke();
    }
}

/// A monitor's subscriber row on its record or PV, removed on drop.
struct ProducerRow {
    target: ChannelTarget,
    id: epics_base_rs::server::event_queue::AttachId,
}

impl Drop for ProducerRow {
    fn drop(&mut self) {
        match &self.target {
            ChannelTarget::SimplePv(pv) => {
                pv.remove_subscriber(self.id);
            }
            ChannelTarget::RecordField { record, .. } => {
                record.write().remove_subscriber(self.id);
            }
        }
    }
}

impl ChannelEntry {
    /// Cancel every subscription on this channel, as C walks `pciu->eventq`
    /// (`clear_channel_reply`, `camessage.c:1891-1904`; `destroyAllChannels`,
    /// `caservertask.c:1163-1179`).
    fn cancel_subscriptions(
        &mut self,
        peer: SocketAddr,
        conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
    ) {
        for sub in std::mem::take(&mut self.subscriptions) {
            let sub_id = sub.monitor.sub_id;
            drop(sub);
            if let Some(tx) = conn_events {
                let _ = tx.send(ServerConnectionEvent::SubscriptionClosed {
                    peer,
                    pv_name: self.pv_name.clone(),
                    sub_id,
                });
            }
        }
    }

    fn refusal_channel(&self) -> RefusalChannel<'_> {
        RefusalChannel::new(&self.cid, &self.target)
    }

    fn read_channel(&self) -> ReadChannel<'_> {
        ReadChannel {
            cid: &self.cid,
            target: &self.target,
            filter_suffix: self.filter_suffix.as_deref(),
            long_string_mode: self.long_string_mode,
            field_element_count: self.field_element_count,
        }
    }

    /// parse a FRESH channel-filter chain from this channel's
    /// stored `.{...}` suffix. A fresh chain per call is REQUIRED:
    /// stateful filters (`dbnd` last-value, `dec` counter, `sync` state)
    /// must not share state across the READ path and each monitor
    /// subscriber, nor across two subscribers on one channel.
    ///
    /// Uses the STRICT `try_parse_filter_chain`. The suffix stored on a
    /// `ChannelEntry` was already validated by the same strict parser at
    /// `CA_PROTO_CREATE_CHAN` (a `ChannelEntry` exists only if its suffix
    /// parsed — a bad suffix is rejected with `CREATE_CH_FAIL` and no
    /// entry is inserted). Parsing is deterministic, so this re-parse
    /// always succeeds; the empty fallback is unreachable, kept only so a
    /// delivery path never panics. This holds the invariant by
    /// construction — delivery never silently downgrades to an unfiltered
    /// stream the way the permissive parser would.
    ///
    /// This is the single owner of filter parsing for every delivery
    /// path — READ / READ_NOTIFY, the monitor initial snapshot, and
    /// monitor updates — so the chain is applied uniformly instead of
    /// only on the record-field `EVENT_ADD` path (the prior gap).
    fn filter_chain(&self) -> epics_base_rs::server::database::filters::FilterChain {
        self.read_channel().filter_chain()
    }
}

/// What the reply to a read takes from its channel.
#[derive(Clone, Copy)]
struct ReadChannel<'a> {
    cid: &'a u32,
    target: &'a ChannelTarget,
    filter_suffix: Option<&'a str>,
    long_string_mode: LongStringMode,
    field_element_count: u32,
}

impl<'a> ReadChannel<'a> {
    fn refusal_channel(self) -> RefusalChannel<'a> {
        RefusalChannel::new(self.cid, self.target)
    }

    /// See [`ChannelEntry::filter_chain`].
    fn filter_chain(self) -> epics_base_rs::server::database::filters::FilterChain {
        epics_base_rs::server::database::channel_io::filter_chain_of(self.filter_suffix)
            .open(self.field_element_count as usize)
    }
}

/// The circuit's minor version, C `client->minor_version_number`: VERSION and
/// CREATE_CHAN write it, and every frame reads it as it is built
/// (`cas_copy_in_header`, `caserverio.c:266-270`), a deferred one included.
#[derive(Clone)]
pub(crate) struct CircuitMinor(Arc<std::sync::atomic::AtomicU16>);

impl CircuitMinor {
    pub(crate) fn new(minor: u16) -> Self {
        Self(Arc::new(std::sync::atomic::AtomicU16::new(minor)))
    }

    pub(crate) fn get(&self) -> u16 {
        self.0.load(Ordering::Relaxed)
    }

    fn set(&self, minor: u16) {
        self.0.store(minor, Ordering::Relaxed);
    }
}

/// Per-circuit CA server state. `pub(crate)` so the blocking
/// thread-per-client driver (`crate::server::blocking`, the RTEMS CA
/// server front-end) can construct one and drive [`dispatch_message`]
/// against it exactly as the async `handle_client` loop does — the two
/// front-ends share this state and the dispatch handlers verbatim.
pub(crate) struct ClientState {
    channels: HashMap<u32, ChannelEntry>,
    /// Per SID, the rights the client was last sent in
    /// `CA_PROTO_ACCESS_RIGHTS`. [`reeval_access_rights`] compares against it
    /// to send a notice on a transition, and a channel's monitors are enabled
    /// while it grants read ([`read_advertised`]); no check decides by it.
    advertised_access: HashMap<u32, AccessLevel>,
    /// Each sid [`retire_destroyed_channels`] retired with
    /// `CA_PROTO_SERVER_DISCONN`, and its channel's element count. A request
    /// still naming one crossed that frame, and gets [`answer_pcas_refusal`];
    /// every other unknown sid keeps rsrv's answer. Freed with the circuit.
    retired: HashMap<u32, u32>,
    /// Who the peer is and the ACF in force; each channel's
    /// [`ChannelRights`] holds a clone.
    rights: Arc<CircuitRights>,
    /// The record database.
    db: Arc<PvDatabase>,
    tcp_port: u16,
    caps: ServerCaps,
    minor: CircuitMinor,
    /// C `client->evuser` (`rsrv/server.h`): this circuit's event user — the
    /// owner of `flowCtrlMode` (EVENTS_OFF/EVENTS_ON) and of the event queue
    /// every subscription on this circuit posts into (`db_init_events`).
    event_user: Arc<epics_base_rs::server::event_queue::EventUser>,
    /// One-shot flag — set when channels.len() crosses 90% of the
    /// per-client cap. Prevents log spam on every subsequent
    /// CREATE_CHAN once the warning has fired.
    channel_limit_warned: bool,
    /// Peer address as a string, retained for audit events.
    peer: String,
    /// Optional audit logger. When None the audit hot path is a single
    /// branch test and no allocation.
    audit: Option<crate::audit::AuditLogger>,
    /// Where a PV's write goes that outlives its channel.
    pub(crate) left_writes: Arc<LeftWrites>,
    /// Capability-token verifier shared across all clients on this
    /// listener. When set, CLIENT_NAME payloads beginning with `cap:`
    /// are verified before the resolved subject is used as the ACF
    /// username.
    #[cfg(feature = "cap-tokens")]
    cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
    /// TLS channel binding (SHA-256 of the peer's leaf certificate DER)
    /// for this connection. `Some(..)` only when the peer connected
    /// over mTLS and presented a client certificate; `None` for
    /// plaintext circuits. A cap-token presented over a plaintext
    /// circuit (`None`) is rejected by `TokenVerifier::verify` —
    /// mTLS-gating, so a stolen token cannot be replayed off-channel.
    #[cfg(feature = "cap-tokens")]
    tls_channel_binding: Option<crate::cap_token::ChannelBinding>,
    /// This circuit's SEARCHes still resolving. See [`CircuitSearches`].
    pub(crate) searches: CircuitSearches,
    /// This circuit's GETs that could not answer at once. See
    /// [`ParkedReads`].
    parked_reads: ParkedReads,
    own_writes: Arc<OwnWrites>,
    /// This circuit's event task — C `event_task`, the one consumer of
    /// `event_user`. `None` until the first EVENT_ADD. See
    /// [`run_circuit_monitors`].
    circuit_monitors: Option<CircuitMonitors>,
    /// Server-wide stats handle, cloned into each monitor's context so the
    /// `subscription_events_posted` / `subscription_events_processed`
    /// counters (PCAS `caServer` parity, feeding the gateway's
    /// `serverPostRate` / `serverEventRate`) advance from the delivery
    /// layer, and into each channel's and monitor's [`TableCount`].
    /// `None` in unit tests that drive the TCP path without a full
    /// `ServerStats` wired up.
    stats: Option<Arc<super::stats::ServerStats>>,
}

/// The access-security host identity of one CA circuit, and — by
/// construction — whether the client may still set it.
///
/// C keeps this in `client->pHostName` and decides at accept time, from
/// the global `asCheckClientIP` (`asLibRoutines.c:34`, default 0), which
/// of two things that pointer means:
///
/// * `asCheckClientIP == 0` (**C's default**) — `create_tcp_client` leaves
///   it NULL and `host_name_action` stores whatever name the client sends
///   in `CA_PROTO_HOST_NAME`, unconditionally (`camessage.c:849-872`).
///   Until then the identity is `""` (`camessage.c:1245-1250` passes
///   `pHostName ? pHostName : ""` to `asAddClient`), which matches no HAG.
///   HAG entries are host *names* in this mode, so this is the identity
///   `HOST(...)` rules are written against.
/// * `asCheckClientIP == 1` — `create_tcp_client` fills it with the peer's
///   dotted-quad IP (`caservertask.c:1425-1439`) and `host_name_action`
///   returns early without storing the claimed name
///   (`camessage.c:838-844`).
///
/// The port adds a third source with no C counterpart: an mTLS-verified
/// certificate identity, which likewise cannot be overwritten by a
/// client-supplied name.
///
/// Modelling this as two variants rather than a `String` plus an "is it
/// allowed to change?" check at the write site is what makes the illegal
/// transition unrepresentable: [`Self::claim`] is the only writer, and it
/// is a no-op on a [`Self::Pinned`] identity.
#[derive(Debug, Clone, PartialEq, Eq)]
enum HostIdentity {
    /// C's default: the name the client claims. Empty until
    /// `CA_PROTO_HOST_NAME` arrives.
    Claimed(Vec<u8>),
    /// Derived from the connection itself — the peer IP under
    /// `asCheckClientIP`, or an mTLS-verified cert identity. A
    /// client-supplied name never replaces it.
    Pinned(Vec<u8>),
}

impl HostIdentity {
    /// The identity bytes ACF/HAG matching runs against.
    fn as_bytes(&self) -> &[u8] {
        match self {
            Self::Claimed(h) | Self::Pinned(h) => h,
        }
    }

    /// Apply a `CA_PROTO_HOST_NAME` claim. Returns whether it was taken —
    /// `false` on a [`Self::Pinned`] identity, which is C's
    /// `host_name_action` early return under `asCheckClientIP`.
    fn claim(&mut self, name: Vec<u8>) -> bool {
        match self {
            Self::Claimed(h) => {
                *h = name;
                true
            }
            Self::Pinned(_) => false,
        }
    }
}

/// The user of a circuit, replaced whole by each `CA_PROTO_CLIENT_NAME`: a
/// token's issuer vouches for that token's subject and for no other name.
#[derive(Debug, Clone, PartialEq, Eq)]
enum UserIdentity {
    /// C `client_name_action` keeps the `CLIENT_NAME` bytes as sent.
    Claimed(Vec<u8>),
    /// A verified capability token's `sub` and `iss`.
    #[cfg(feature = "cap-tokens")]
    Token { subject: Vec<u8>, issuer: String },
}

/// Who the peer is to access security: the arguments of C `asAddClient`
/// and `asChangeClient`.
#[derive(Debug, Clone)]
struct ClientIdentity {
    /// See [`HostIdentity`] — the variant, not a runtime check at the write
    /// site, decides whether `CA_PROTO_HOST_NAME` may replace it.
    hostname: HostIdentity,
    user: UserIdentity,
    /// The issuer DN of an mTLS peer's certificate (epics-base PR #641).
    tls_authority: Option<String>,
}

impl ClientIdentity {
    fn username(&self) -> &[u8] {
        match &self.user {
            UserIdentity::Claimed(name) => name,
            #[cfg(feature = "cap-tokens")]
            UserIdentity::Token { subject, .. } => subject,
        }
    }

    /// What ACF `METHOD()` and `AUTHORITY()` clauses match: the token's
    /// issuer, else the certificate's, else nothing for a plaintext peer.
    fn auth(&self) -> (&str, &str) {
        match (&self.user, &self.tls_authority) {
            #[cfg(feature = "cap-tokens")]
            (UserIdentity::Token { issuer, .. }, _) => ("cap-token", issuer),
            (UserIdentity::Claimed(_), Some(authority)) => ("x509", authority),
            (UserIdentity::Claimed(_), None) => ("", ""),
        }
    }
}

/// The circuit's asLib identity and policy, which every channel's
/// [`ChannelRights`] computes from.
pub(crate) struct CircuitRights {
    /// Written only through [`ClientState::update_identity`], whose `&mut`
    /// receiver makes the circuit's client loop its single writer. Each
    /// change stores a new `Arc`, which is what [`ChannelRights`] keys on.
    identity: arc_swap::ArcSwap<ClientIdentity>,
    /// The served database's policy cell.
    acf: epics_base_rs::server::access_security::AcfCell,
}

impl CircuitRights {
    /// C's default identity: `""` for host and user until the client
    /// names them, under `db`'s policy.
    pub(crate) fn new(db: &PvDatabase) -> Self {
        Self {
            identity: arc_swap::ArcSwap::from_pointee(ClientIdentity {
                hostname: HostIdentity::Claimed(Vec::new()),
                user: UserIdentity::Claimed(Vec::new()),
                tls_authority: None,
            }),
            acf: db.acf().clone(),
        }
    }

    /// Evaluate `cfg`'s rules for `asg_name`.
    ///
    /// The rule walk and the CALC results both belong to `epics-base-rs`:
    /// `AccessSecurityConfig::compute_rules` reads the results its `INP*`
    /// watcher published, as C's `asComputePvt` reads `pasgrule->result`.
    /// This server used to carry its own evaluator, and then its own link
    /// reads; both drifted from C.
    fn access_for_asg(
        cfg: &AccessSecurityConfig,
        asg_name: &str,
        asl: u8,
        id: &ClientIdentity,
    ) -> (AccessLevel, bool) {
        let (method, authority) = id.auth();
        cfg.compute_for_name(
            asg_name,
            id.hostname.as_bytes(),
            id.username(),
            &[],
            asl,
            method,
            authority,
        )
    }

    /// C `asComputePvt`: the level the ACF grants `id` on `target`, with the
    /// write-trap mask of the rule that resolved it. The trap flag is `false`
    /// when no `TRAPWRITE` rule resolved the level, including the no-ACF
    /// permissive fallback.
    fn compute(&self, target: &ChannelTarget, id: &ClientIdentity) -> (AccessLevel, bool) {
        let (asg, asl) = match target {
            // A simple PV declares no field, so its level is the lowest.
            ChannelTarget::SimplePv(_) => ("DEFAULT".to_owned(), 0),
            ChannelTarget::RecordField { record, field } => record.access_security(field),
        };
        match self.acf.load_full() {
            // PR #641: method/authority for mTLS rules. CALC rules are
            // evaluated against resolved INP* links.
            Some(cfg) => Self::access_for_asg(&cfg, &asg, asl, id),
            // No ACF attached: permissive ReadWrite, no rule resolved
            // access, so no TRAPWRITE applies.
            None => (AccessLevel::ReadWrite, false),
        }
    }
}

/// One channel's asLib client, C `ASGCLIENT` (`pciu->asClientPVT`).
///
/// C `asCheckGet`/`asCheckPut` read the access `asComputePvt` cached in it
/// (`asLib.h:46-49`), recomputed by `asChangeClient` on a new identity, by
/// `asComputeAsg` on an `INP*` event and by `asComputeAllAsg`/`asChangeGroup`
/// on a load or an ASG put (`asLibRoutines.c:411`, `asCa.c:161`, `:205`,
/// `asDbLib.c:109`). Here those last three bump the policy generation
/// after publishing, and an identity change stores a new snapshot, so a
/// check recomputes exactly when either moved since the cached result.
pub(crate) struct ChannelRights {
    circuit: Arc<CircuitRights>,
    target: ChannelTarget,
    computed: parking_lot::Mutex<Option<Computed>>,
}

/// What [`CircuitRights::compute`] returned, with what it was computed from.
struct Computed {
    policy: u64,
    /// Held, so a later identity cannot reuse its address.
    identity: Arc<ClientIdentity>,
    level: AccessLevel,
    rule_was_trap: bool,
}

impl ChannelRights {
    pub(crate) fn new(circuit: Arc<CircuitRights>, target: ChannelTarget) -> Self {
        Self {
            circuit,
            target,
            computed: parking_lot::Mutex::new(None),
        }
    }

    /// C `asCheckGet`, which `read_reply` calls per event
    /// (`camessage.c:493`).
    pub(crate) fn can_read(&self) -> bool {
        matches!(self.level().0, AccessLevel::Read | AccessLevel::ReadWrite)
    }

    /// C `asCheckGet` and `rsrvCheckPut` together, as `access_rights_reply`
    /// and every request handler see them.
    pub(crate) fn access(&self) -> crate::server::access_token::CaAccessChecked {
        let (level, rule_was_trap) = self.level();
        let level = match (level, &self.target) {
            // C `rsrvCheckPut` (rsrv/camessage.c:2540-2551):
            //
            //     /* SPC_NOMOD fields are always unwritable */
            //     if (dbChannelSpecial(pciu->dbch) == SPC_NOMOD) return 0;
            //
            // and its `0` clears the ACCESS_RIGHTS write bit at
            // camessage.c:1123-1125. The declaration has one owner
            // (`RecordInstance::is_no_mod`), shared with the `dbPut`
            // gate — reading `field_list().read_only` alone here saw
            // neither the dbCommon NOMOD set (NAME/STAT/SEVR/ACKS/…,
            // which no record's field_list declares) nor the
            // state-raised NOMOD of `Record::field_no_mod` (compress
            // VAL under BALG=LIFO), so the server advertised WRITE on
            // fields it would then refuse. It strips only the WRITE bit
            // and leaves the trap mask of the rule that matched; being
            // state-raised, it is read live rather than cached.
            (AccessLevel::ReadWrite, ChannelTarget::RecordField { record, field })
                if record.read().is_no_mod(field) =>
            {
                AccessLevel::Read
            }
            (level, _) => level,
        };
        crate::server::access_token::CaAccessChecked::from_level(level, rule_was_trap)
    }

    /// The `CA_PROTO_ACCESS_RIGHTS` word for `level`: read bit 0, write
    /// bit 1 (`access_rights_reply`, camessage.c:1117-1127).
    fn wire_bits(level: AccessLevel) -> u32 {
        match level {
            AccessLevel::ReadWrite => 3,
            AccessLevel::Read => 1,
            AccessLevel::NoAccess => 0,
        }
    }

    fn level(&self) -> (AccessLevel, bool) {
        let identity = self.circuit.identity.load();
        if let ChannelTarget::SimplePv(pv) = &self.target
            && let Some(hook) = pv.access_hook()
        {
            // a gateway shadow PV carries an access hook routing the
            // decision through the gateway's own ACF (`.pvlist` ASG +
            // `AccessConfig::can_read/write`) for this downstream
            // `(user, host)`. When present it is authoritative for this PV
            // — the server's own ACF never saw the `.pvlist` ASG. It reads
            // the gateway's ACL and the upstream's rights, which move under
            // no generation here, so it is asked every time. The gateway
            // audits/traps writes in its own write hook, so no TRAPWRITE
            // rule resolves here.
            let decision = hook(identity.username(), identity.hostname.as_bytes());
            let level = match (decision.read, decision.write) {
                (true, true) => AccessLevel::ReadWrite,
                (true, false) => AccessLevel::Read,
                (false, _) => AccessLevel::NoAccess,
            };
            return (level, false);
        }
        // Read before the policy: a change published after this read
        // leaves a newer generation, so its result is never kept as current.
        let policy = epics_base_rs::server::access_security::asg_change_generation();
        if let Some(c) = &*self.computed.lock()
            && c.policy == policy
            && Arc::ptr_eq(&c.identity, &identity)
        {
            return (c.level, c.rule_was_trap);
        }
        let identity = arc_swap::Guard::into_inner(identity);
        let (level, rule_was_trap) = self.circuit.compute(&self.target, &identity);
        *self.computed.lock() = Some(Computed {
            policy,
            identity,
            level,
            rule_was_trap,
        });
        (level, rule_was_trap)
    }
}

impl ClientState {
    /// The circuit is ending: cancel every subscription it holds before its
    /// event task is told to exit, C `destroy_tcp_client`
    /// (`caservertask.c:1221-1226`).
    pub(crate) fn cancel_all_subscriptions(
        &mut self,
        peer: SocketAddr,
        conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
    ) {
        for entry in self.channels.values_mut() {
            entry.cancel_subscriptions(peer, conn_events);
        }
    }

    pub(crate) fn new(
        tcp_port: u16,
        db: Arc<PvDatabase>,
        stats: Option<Arc<super::stats::ServerStats>>,
        caps: ServerCaps,
    ) -> Self {
        Self {
            channels: HashMap::new(),
            advertised_access: HashMap::new(),
            retired: HashMap::new(),
            rights: Arc::new(CircuitRights::new(&db)),
            db,
            tcp_port,
            caps,
            minor: CircuitMinor::new(0),
            event_user: Arc::new(
                epics_base_rs::server::event_queue::EventUser::with_subscriber_cap(
                    caps.subscribers_per_pv,
                ),
            ),
            channel_limit_warned: false,
            peer: String::new(),
            audit: None,
            left_writes: Arc::default(),
            #[cfg(feature = "cap-tokens")]
            cap_token_verifier: None,
            #[cfg(feature = "cap-tokens")]
            tls_channel_binding: None,
            searches: CircuitSearches::new(Arc::default()),
            parked_reads: ParkedReads::default(),
            own_writes: Arc::default(),
            circuit_monitors: None,
            stats,
        }
    }

    /// Start this circuit's event task, the one that answers its puts and
    /// delivers its monitors, if it is not running. Lazily: most circuits
    /// have neither.
    fn start_circuit_monitors(
        &mut self,
        outbox: &Outbox,
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) {
        if self.circuit_monitors.is_none() {
            let task = reactor
                .spawn(run_circuit_monitors(
                    self.event_user.clone(),
                    outbox.clone(),
                    self.minor.clone(),
                ))
                .abort_handle();
            self.circuit_monitors = Some(CircuitMonitors { task });
        }
    }

    /// Decide this circuit's ACF host identity + mTLS auth context, once,
    /// from the connection itself. C decides the same in `create_tcp_client`
    /// (`caservertask.c:1425-1439`). Extracted from `handle_client` so the
    /// async loop and the blocking thread-per-client driver
    /// (`crate::server::blocking`) derive identity byte-identically. See
    /// [`HostIdentity`].
    pub(crate) fn apply_connection_identity(
        &mut self,
        peer: SocketAddr,
        initial_hostname: Option<String>,
        tls_authority: Option<String>,
    ) {
        let hostname = match initial_hostname {
            // Port extension, no C counterpart: an mTLS-verified cert identity
            // outranks both of C's modes and no client-supplied name replaces
            // it.
            Some(verified) => HostIdentity::Pinned(verified.into_bytes()),
            // C `asCheckClientIP == 1`: the peer's address is the identity and
            // CA_PROTO_HOST_NAME is ignored.
            None if epics_base_rs::server::access_security::as_check_client_ip() => {
                HostIdentity::Pinned(peer.ip().to_string().into_bytes())
            }
            // C's default: NULL `pHostName` — i.e. `""` to `asAddClient` —
            // until the client claims a name over CA_PROTO_HOST_NAME.
            None => HostIdentity::Claimed(Vec::new()),
        };
        // PR #641: surface the mTLS authentication context to the ACF
        // check. Plaintext peers stay with empty fields — every legacy
        // rule (no METHOD/AUTHORITY clause) ignores them.
        self.update_identity(|id| {
            id.hostname = hostname;
            id.tls_authority = tls_authority;
        });
        self.peer = peer.to_string();
    }

    /// The negotiated CA minor protocol version of the peer. Needed by the
    /// blocking driver's receive loop, which feeds it to the shared gate
    /// (`RecvAccumulator::next_message`) and to its error replies
    /// (`send_ca_error`) from outside this module.
    pub(crate) fn client_minor_version(&self) -> u16 {
        self.minor.get()
    }

    /// The circuit's minor cell, for the owners that frame its deferred
    /// replies.
    pub(crate) fn circuit_minor(&self) -> CircuitMinor {
        self.minor.clone()
    }

    /// C `vsend_err`'s `m_cid` (`camessage.c:162-191`): the client's cid of
    /// the live channel a channel request names, the request's own cid for a
    /// SEARCH, and `0xffffffff` for anything else.
    pub(crate) fn send_err_cid(&self, hdr: &CaHeader) -> u32 {
        match hdr.cmmd {
            CA_PROTO_EVENT_ADD
            | CA_PROTO_EVENT_CANCEL
            | CA_PROTO_READ
            | CA_PROTO_READ_NOTIFY
            | CA_PROTO_WRITE
            | CA_PROTO_WRITE_NOTIFY => self
                .channels
                .get(&hdr.cid)
                .map_or(0xFFFF_FFFF, |entry| entry.cid),
            CA_PROTO_SEARCH => hdr.cid,
            _ => 0xFFFF_FFFF,
        }
    }

    /// C `MPTOPCIU` for [`print_log_header`]: the channel `sid` names on
    /// this circuit, as an address.
    pub(crate) fn channel_addr(&self, sid: u32) -> Option<*const ()> {
        self.channels
            .get(&sid)
            .map(|entry| std::ptr::from_ref(entry).cast())
    }

    /// [`Self::audit`] for channel `sid`, naming it `REC.FIELD`. The name is
    /// built only when an audit logger is installed.
    fn audit_channel(&self, event: &str, sid: u32, value: &str, result: &str) {
        if self.audit.is_some() {
            let pv = self.channels.get(&sid).map(|e| e.target.audit_name());
            self.audit(event, pv.as_deref().unwrap_or_default(), value, result);
        }
    }

    /// The `caput` line of a put to channel `sid` that is still to end; as
    /// made, it says that nothing is known of it.
    fn hold_audit(&self, sid: u32, value: &str) -> Option<HeldAudit> {
        let logger = self.audit.clone()?;
        let id = self.identity();
        let pv = self.channels.get(&sid).map(|e| e.target.audit_name());
        Some(HeldAudit {
            logger,
            peer: self.peer.clone(),
            user: String::from_utf8_lossy(id.username()).into_owned(),
            host: String::from_utf8_lossy(id.hostname.as_bytes()).into_owned(),
            pv: String::from_utf8_lossy(pv.as_deref().unwrap_or_default()).into_owned(),
            value: value.to_string(),
            result: "unknown",
        })
    }

    /// The circuit's event user, for the event task that drains it.
    pub(crate) fn event_user(&self) -> Arc<epics_base_rs::server::event_queue::EventUser> {
        self.event_user.clone()
    }

    fn audit(&self, event: &str, pv: impl AsRef<[u8]>, value: &str, result: &str) {
        if let Some(ref logger) = self.audit {
            let id = self.identity();
            logger.log(crate::audit::AuditEvent {
                event,
                peer: &self.peer,
                // The audit log is Rust-only JSON, which needs text.
                user: &String::from_utf8_lossy(id.username()),
                host: &String::from_utf8_lossy(id.hostname.as_bytes()),
                pv: &String::from_utf8_lossy(pv.as_ref()),
                value,
                result,
            });
        }
    }

    /// C `claim_ciu_action` (`camessage.c:997-1011`): one process-wide
    /// `bucketID++` from 0, skipping an id still in use — here also one this
    /// circuit retired, which a request in flight can still name.
    fn alloc_sid(&self) -> u32 {
        static BUCKET_ID: AtomicU32 = AtomicU32::new(0);
        loop {
            let sid = BUCKET_ID.fetch_add(1, Ordering::Relaxed);
            if !self.channels.contains_key(&sid) && !self.retired.contains_key(&sid) {
                return sid;
            }
        }
    }

    /// The type-state-wrapped access token for a SID, which every op
    /// handler checks through: [`ChannelRights::access`] for its channel
    /// (`camessage.c:2540-2551`). A SID with no channel is denied.
    fn current_access(&self, sid: u32) -> crate::server::access_token::CaAccessChecked {
        use crate::server::access_token::CaAccessChecked;
        let Some(entry) = self.channels.get(&sid) else {
            return CaAccessChecked::denied();
        };
        entry.rights.access()
    }

    /// [`Self::current_access`] for a put. A refusal the client could not
    /// expect is marked in [`ChannelEntry::put_refused`].
    fn put_access(
        &self,
        sid: u32,
    ) -> Result<crate::server::access_token::WriteGranted, crate::server::access_token::AccessDenied>
    {
        self.current_access(sid).require_write().inspect_err(|_| {
            if self.advertised_access.get(&sid) == Some(&AccessLevel::ReadWrite)
                && let Some(entry) = self.channels.get(&sid)
            {
                entry.put_refused.store(true, Ordering::Relaxed);
            }
        })
    }

    /// The user a `cap:<token>` CLIENT_NAME stands for: the subject and issuer
    /// of a verified token, else the fixed name `unverified`. Never the raw
    /// bytes, with or without a verifier: a token refused here (audience,
    /// binding, expiry) may still be a live credential elsewhere, and the name
    /// goes to the ACF, the audit log and put-log.
    fn cap_token_user(&self, raw: &[u8]) -> UserIdentity {
        #[cfg(feature = "cap-tokens")]
        let refused = match &self.cap_token_verifier {
            // A token is base64 after the prefix, so non-UTF-8 bytes fail
            // verification like any other malformed token.
            Some(v) => match std::str::from_utf8(raw)
                .map_err(|_| crate::cap_token::TokenError::Malformed)
                .and_then(|t| v.verify(t, self.tls_channel_binding.as_ref()))
            {
                Ok(claims) => {
                    tracing::debug!(peer = %self.peer, sub = %claims.sub, "cap-token verified");
                    return UserIdentity::Token {
                        subject: claims.sub.into_bytes(),
                        issuer: claims.iss,
                    };
                }
                Err(e) => e.to_string(),
            },
            None => "no verifier is configured".to_owned(),
        };
        #[cfg(not(feature = "cap-tokens"))]
        let refused = {
            let _ = raw;
            "this server is built without cap-tokens"
        };
        tracing::warn!(peer = %self.peer, error = %refused, "cap-token refused");
        UserIdentity::Claimed(b"unverified".to_vec())
    }

    /// C `asChangeClient`, run by the client thread alone: the `&mut`
    /// receiver is what keeps the circuit's client loop the identity's
    /// single writer while its monitors read it.
    fn update_identity<R>(&mut self, change: impl FnOnce(&mut ClientIdentity) -> R) -> R {
        let mut identity = ClientIdentity::clone(&self.rights.identity.load());
        let out = change(&mut identity);
        self.rights.identity.store(Arc::new(identity));
        out
    }

    fn identity(&self) -> Arc<ClientIdentity> {
        self.rights.identity.load_full()
    }
}

/// TCP listeners that are already bound and listening, one per
/// `EPICS_CAS_INTF_ADDR_LIST` entry, all sharing one port.
///
/// This type is the server's readiness guarantee: it can only be
/// produced by [`bind_tcp_listeners`], and every `CaServer`
/// construction path produces one before handing the server back. A
/// bound-and-listening socket already completes TCP handshakes in the
/// kernel, so a client that connects before `CaServer::run()` is even
/// polled is queued rather than refused — owning a `CaServer` implies
/// "listening", with no readiness handshake for the caller to get
/// wrong.
#[cfg(tokio_backend)]
#[derive(Clone)]
pub struct BoundTcp {
    listeners: Vec<(Arc<TcpListener>, std::net::Ipv4Addr)>,
    port: u16,
    /// Read with the bind, so a server's caps are those of its build.
    caps: ServerCaps,
}

#[cfg(tokio_backend)]
impl BoundTcp {
    /// The port every listener in this set is bound to. This is the
    /// port SEARCH replies and beacons advertise — it differs from the
    /// requested port when the ephemeral fallback fired.
    pub fn port(&self) -> u16 {
        self.port
    }

    #[cfg(test)]
    pub(in crate::server) async fn loopback() -> Self {
        let (listeners, port) = bind_tcp_set(vec![std::net::Ipv4Addr::LOCALHOST], 0)
            .await
            .expect("bind");
        Self {
            listeners,
            port,
            caps: ServerCaps::from_env(),
        }
    }

    /// The interfaces this set listens on. `rsrv_grab_tcp` deletes an address
    /// that is no interface of this host from `casIntfAddrList`
    /// (`caservertask.c:225-226`), so this is the list the UDP responders take.
    pub(crate) fn interfaces(&self) -> Vec<std::net::Ipv4Addr> {
        self.listeners.iter().map(|(_, ip)| *ip).collect()
    }

    /// Close the listener of every interface not in `keep`. An interface whose
    /// UDP bind failed is dropped whole in C: `cleanup:` frees the conf with
    /// its TCP socket (`caservertask.c:744-749`).
    pub(crate) fn retain_interfaces(&mut self, keep: &[std::net::Ipv4Addr]) {
        self.listeners.retain(|(_, ip)| keep.contains(ip));
    }
}

/// Bind one TCP listener per `EPICS_CAS_INTF_ADDR_LIST` interface.
///
/// Tries the configured port first; falls back to an ephemeral port
/// (port 0) for the whole set if any interface finds it in use.
///
/// C `rsrv_init` (caservertask.c:604-750) iterates `casIntfAddrList`
/// and spawns one `CAS-TCP` accept thread per entry, all bound to the
/// same TCP port. Binding to a *specific* interface IP (vs
/// `INADDR_ANY`) and binding to a *different* specific IP on the same
/// port is allowed by POSIX; only two 0.0.0.0 binds collide. Empty
/// list → single `0.0.0.0` listener (default).
///
/// The first successful bind decides the port and every other interface
/// takes it; `bind_tcp_set` holds what a failing interface does.
#[cfg(tokio_backend)]
pub async fn bind_tcp_listeners(port: u16) -> CaResult<BoundTcp> {
    let intf_addrs = rsrv_intf_addrs()?;

    let (listeners, bound_port) = bind_tcp_set(intf_addrs, port).await?;
    announce_tcp_port(port, bound_port);
    Ok(BoundTcp {
        listeners,
        port: bound_port,
        caps: ServerCaps::from_env(),
    })
}

/// C's line for an address that is no interface (`caservertask.c:222`);
/// `ipAddrToDottedIP` prints `a.b.c.d:port` (`osiSock.c:168-170`).
fn skipping_line(ip: std::net::Ipv4Addr, port: u16) -> String {
    format!("Skipping {ip}:{port} which is not an interface address")
}

/// The interfaces RSRV binds: `EPICS_CAS_INTF_ADDR_LIST`, or the wildcard
/// when it is empty.
pub(crate) fn rsrv_intf_addrs() -> CaResult<Vec<std::net::Ipv4Addr>> {
    let cfg = super::addr_list::from_env()?;
    Ok(if cfg.intf_addrs.is_empty() {
        vec![std::net::Ipv4Addr::UNSPECIFIED]
    } else {
        cfg.intf_addrs
    })
}

#[cfg(tokio_backend)]
async fn bind_tcp_set(
    intf_addrs: Vec<std::net::Ipv4Addr>,
    port: u16,
) -> CaResult<(Vec<(Arc<TcpListener>, std::net::Ipv4Addr)>, u16)> {
    // `TcpListener::bind`, spelled out so the bind is the synchronous call
    // the shared rule takes.
    bind_tcp_set_with(
        intf_addrs,
        port,
        |addr| {
            let socket = tokio::net::TcpSocket::new_v4()?;
            #[cfg(not(windows))]
            socket.set_reuseaddr(true)?;
            socket.bind(addr.into())?;
            let backlog = epics_base_rs::runtime::socket::LISTEN_BACKLOG as u32;
            Ok(Arc::new(socket.listen(backlog)?))
        },
        |l| Ok(l.local_addr()?.port()),
    )
    .map_err(Into::into)
}

/// `rsrv_grab_tcp` (`caservertask.c:155-267`): bind every interface on one
/// port. `EADDRINUSE` or `EACCES` on any interface closes the whole set and
/// starts over on one OS-picked port; an interface that is no address of this
/// host (`EADDRNOTAVAIL`) is dropped with C's line and the set restarted on an
/// OS-picked port too (`:266`); any other error fails. C loops until it succeeds; the OS-picked
/// restarts are bounded here.
///
/// Generic over the listener so the async server and the blocking driver bind
/// their sets by the one rule.
pub(crate) fn bind_tcp_set_with<L>(
    mut intf_addrs: Vec<std::net::Ipv4Addr>,
    port: u16,
    mut bind: impl FnMut(std::net::SocketAddrV4) -> std::io::Result<L>,
    port_of: impl Fn(&L) -> std::io::Result<u16>,
) -> std::io::Result<(Vec<(L, std::net::Ipv4Addr)>, u16)> {
    const OS_PICKED_TRIES: usize = 16;
    let mut want = port;
    let mut os_picked = 0;
    'set: loop {
        if intf_addrs.is_empty() {
            // `cantProceed("Error: RSRV has empty interface list ...")`,
            // `caservertask.c:271`.
            return Err(std::io::Error::new(
                std::io::ErrorKind::AddrNotAvailable,
                "RSRV has empty interface list: the CA server can't function \
                 without binding to at least one network interface",
            ));
        }
        let mut listeners: Vec<(L, std::net::Ipv4Addr)> = Vec::new();
        for (i, ip) in intf_addrs.iter().enumerate() {
            match bind(std::net::SocketAddrV4::new(*ip, want)) {
                Ok(l) => {
                    if want == 0 {
                        // The first socket picks the number for the rest.
                        want = port_of(&l)?;
                    }
                    listeners.push((l, *ip));
                }
                Err(e) if e.kind() == std::io::ErrorKind::AddrNotAvailable => {
                    // `ipAddrToDottedIP` prints `a.b.c.d:port` (`osiSock.c:168-170`).
                    epics_libcom_rs::epics_println!("{}", skipping_line(*ip, want));
                    intf_addrs.remove(i);
                    // C leaves `ok = 0`, so the next pass starts on port 0
                    // (`caservertask.c:266`).
                    want = 0;
                    continue 'set;
                }
                Err(e)
                    if epics_base_rs::net::bind_falls_back(&e) && os_picked < OS_PICKED_TRIES =>
                {
                    os_picked += 1;
                    want = 0;
                    continue 'set;
                }
                Err(e) => return Err(e),
            }
        }
        return Ok((listeners, want));
    }
}

/// What C does the moment it knows which TCP port the server actually got
/// (`caservertask.c:578-595`): tell the operator when it is not the port they
/// configured, and publish it as `RSRV_SERVER_PORT` either way.
///
/// The port did neither. A `softIoc` whose configured TCP port was taken came
/// up silently on a random one — its SEARCH replies pointed at a port nobody
/// had been told about, and any `st.cmd` that reads `RSRV_SERVER_PORT` (the
/// documented way to learn it) got nothing.
///
/// `configured == 0` is the caller asking for an ephemeral port outright
/// (`softioc-rs --port 0`); C cannot express that — `envGetInetPortConfigParam`
/// rejects any port at or below 5000 — so getting one back is what was asked
/// for, not a fallback, and C's warning has nothing to say about it.
pub(crate) fn announce_tcp_port(configured: u16, bound: u16) {
    if configured != 0 && bound != configured {
        // C `caservertask.c:585-590`, five `errlogPrintf` lines, verbatim —
        // including the trailing comma on line 2 and the missing period on
        // line 5. Captured from the compiled `softIoc` with its configured TCP
        // port held by another process.
        let w = epics_base_rs::runtime::log::erl_warning();
        epics_libcom_rs::stderr_println!("cas {w}: Configured TCP port was unavailable.");
        epics_libcom_rs::stderr_println!("cas {w}: Using dynamically assigned TCP port {bound},");
        epics_libcom_rs::stderr_println!(
            "cas {w}: but now two or more servers share the same UDP port."
        );
        epics_libcom_rs::stderr_println!(
            "cas {w}: Depending on your IP kernel this server may not be"
        );
        epics_libcom_rs::stderr_println!(
            "cas {w}: reachable with UDP unicast (a host's IP in EPICS_CA_ADDR_LIST)"
        );
    }
    // C `caservertask.c:594`: `epicsEnvSet("RSRV_SERVER_PORT", buf)`,
    // unconditional — the variable always names the port the server ended up
    // on, which is the only reason a startup script can find a `--port 0` IOC.
    //
    // SAFETY: C's `epicsEnvSet` is the same process-wide `putenv`, called from
    // `rsrv_init` during IOC startup. This runs on the same startup path,
    // before the server has spawned the tasks that read the environment.
    unsafe { std::env::set_var("RSRV_SERVER_PORT", bound.to_string()) };
}

/// Serve CA connections on listeners already bound by
/// [`bind_tcp_listeners`].
///
/// The TCP path does NOT touch the beacon ramp. C `rsrv` sets the ramp's
/// initial period once, when `rsrv_online_notify_task` starts
/// (`online_notify.c:66` `delay = 0.02`), and restarts it in exactly one other
/// place: the `beacon_ctl == ctlPause` wait loop (`online_notify.c:126-129`).
/// A client connect or disconnect never restarts it — accepting a connection
/// is not a server state change other clients need to hear about. Besides an
/// `iocPause`, the beacon-reset signal is reachable solely through
/// [`CaServer::trigger_beacon_anomaly`](super::ca_server::CaServer::trigger_beacon_anomaly)
/// — the ca-gateway's `generateBeaconAnomaly` analogue.
#[cfg(tokio_backend)]
#[allow(clippy::too_many_arguments)]
pub async fn run_tcp_listener(
    db: Arc<PvDatabase>,
    bound: BoundTcp,
    acf_reload_tx: broadcast::Sender<()>,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
    audit: Option<crate::audit::AuditLogger>,
    drain: Arc<std::sync::atomic::AtomicBool>,
    // PR #592 dbServerStats: per-connection byte counters feed the
    // `casr` iocsh command's `bytes in=… out=…` line. Optional so unit
    // tests of the TCP path don't need a full ServerStats wired up.
    stats: Option<Arc<super::stats::ServerStats>>,
    #[cfg(feature = "experimental-rust-tls")] tls: Option<
        Arc<std::sync::RwLock<Arc<tokio_rustls::rustls::ServerConfig>>>,
    >,
    #[cfg(feature = "cap-tokens")] cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
) -> CaResult<()> {
    let (shared, mut circuits) = ServerWide::new();
    // Dropped with this future, starts the time its circuits have left.
    let (_serving, stopped) = tokio::sync::oneshot::channel::<std::convert::Infallible>();
    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("run_tcp_listener needs a tokio runtime");
    reactor.spawn(async move {
        let _ = stopped.await;
        let _ = tokio::time::timeout(
            super::ca_server::LastLines::WITHIN,
            circuits.all_sent.recv(),
        )
        .await;
    });
    serve_tcp(
        Arc::new(shared),
        db,
        bound,
        acf_reload_tx,
        conn_events,
        audit,
        drain,
        stats,
        #[cfg(feature = "experimental-rust-tls")]
        tls,
        #[cfg(feature = "cap-tokens")]
        cap_token_verifier,
    )
    .await
}

/// [`run_tcp_listener`], its circuits sharing `shared`.
#[cfg(tokio_backend)]
#[allow(clippy::too_many_arguments)]
pub(crate) async fn serve_tcp(
    shared: Arc<ServerWide>,
    db: Arc<PvDatabase>,
    bound: BoundTcp,
    acf_reload_tx: broadcast::Sender<()>,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
    audit: Option<crate::audit::AuditLogger>,
    drain: Arc<std::sync::atomic::AtomicBool>,
    stats: Option<Arc<super::stats::ServerStats>>,
    #[cfg(feature = "experimental-rust-tls")] tls: Option<
        Arc<std::sync::RwLock<Arc<tokio_rustls::rustls::ServerConfig>>>,
    >,
    #[cfg(feature = "cap-tokens")] cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
) -> CaResult<()> {
    let BoundTcp {
        listeners,
        port: actual_port,
        caps,
    } = bound;

    // One accept-loop task per bound interface. When the parent
    // `run_tcp_listener` future is dropped (CaServer shutdown via
    // `tcp_abort.abort()`), this JoinSet is dropped which aborts all
    // accept loops as a unit. No task returns, so the first to end has
    // panicked; the rest are aborted via JoinSet::Drop.
    let mut accept_tasks: tokio::task::JoinSet<std::convert::Infallible> =
        tokio::task::JoinSet::new();

    // ASG-field-change forwarder. C
    // `database/src/ioc/as/asDbLib.c:107-110,144` `asSpcAsCallback`
    // is wired by `asInitCommon` as the per-record `ASG` field
    // special callback and re-evaluates access rights for every
    // affected client on `dbPut record.ASG NEW_ASG`. Re-using the
    // existing `acf_reload_tx` broadcast is coarser than libca's
    // per-client dispatch but the downstream `oldaccess != access`
    // filter in `reeval_access_rights` keeps wire traffic bounded.
    //
    // the forwarder is spawned INTO the `accept_tasks`
    // JoinSet so it's cancelled together with the accept loops on
    // `run_tcp_listener` cancellation. Pre-fix Rust did
    // `tokio::spawn(...)` and dropped the JoinHandle, leaving the
    // task running forever (its `recv()` loop only exits on
    // `RecvError::Closed`, which the process-lifetime `OnceLock`
    // Sender can never raise). Long-running processes that restart
    // their CA server (test fixtures, fault-tolerant supervisors)
    // accumulated one zombie forwarder per restart cycle, each
    // holding a stale `acf_reload_tx_t` clone.
    {
        use broadcast::error::RecvError;
        let mut asg_rx = epics_base_rs::server::access_security::subscribe_asg_changes();
        let acf_reload_tx_t = acf_reload_tx.clone();
        accept_tasks.spawn(async move {
            while !matches!(asg_rx.recv().await, Err(RecvError::Closed)) {
                let _ = acf_reload_tx_t.send(());
            }
            std::future::pending().await
        });
    }

    for (listener, intf) in listeners {
        let db_t = db.clone();
        let acf_reload_tx_t = acf_reload_tx.clone();
        let conn_events_t = conn_events.clone();
        let audit_t = audit.clone();
        let drain_t = drain.clone();
        let stats_t = stats.clone();
        #[cfg(feature = "experimental-rust-tls")]
        let tls_t = tls.clone();
        #[cfg(feature = "cap-tokens")]
        let cap_token_verifier_t = cap_token_verifier.clone();
        accept_tasks.spawn(accept_loop(
            shared.clone(),
            listener,
            intf,
            actual_port,
            caps,
            db_t,
            acf_reload_tx_t,
            conn_events_t,
            audit_t,
            drain_t,
            stats_t,
            #[cfg(feature = "experimental-rust-tls")]
            tls_t,
            #[cfg(feature = "cap-tokens")]
            cap_token_verifier_t,
        ));
    }

    match accept_tasks.join_next().await {
        Some(Err(join_err)) => Err(epics_base_rs::error::CaError::Io(std::io::Error::new(
            std::io::ErrorKind::Other,
            join_err.to_string(),
        ))),
        None => unreachable!("the ASG forwarder never ends"),
    }
}

/// Per-interface accept loop. Owned by `run_tcp_listener` via a
/// `JoinSet` — one task per `EPICS_CAS_INTF_ADDR_LIST` entry. Spawns a
/// `handle_client` task into the local `conn_tasks` `JoinSet` per
/// accepted connection, or closes the connection while the shared `drain`
/// flag is set. It never returns: `conn_tasks` belongs to this future, so
/// an exit would abort every connected client, which drain must keep.
///
/// `intf` is the bound interface IP; recorded on accept-error logs so
/// multi-NIC hosts can tell which listener saw the failure. The
/// `actual_port` parameter is the TCP port shared across all
/// listeners (decided in `bind_tcp_listeners`).
#[cfg(tokio_backend)]
#[allow(clippy::too_many_arguments)]
async fn accept_loop(
    shared: Arc<ServerWide>,
    listener: Arc<TcpListener>,
    intf: std::net::Ipv4Addr,
    actual_port: u16,
    caps: ServerCaps,
    db: Arc<PvDatabase>,
    acf_reload_tx: broadcast::Sender<()>,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
    audit: Option<crate::audit::AuditLogger>,
    drain: Arc<std::sync::atomic::AtomicBool>,
    stats: Option<Arc<super::stats::ServerStats>>,
    #[cfg(feature = "experimental-rust-tls")] tls: Option<
        Arc<std::sync::RwLock<Arc<tokio_rustls::rustls::ServerConfig>>>,
    >,
    #[cfg(feature = "cap-tokens")] cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
) -> std::convert::Infallible {
    // track per-connection tasks in a JoinSet so they're
    // aborted as a unit when this accept-loop future is dropped (e.g.
    // CaServer shutdown via tcp_abort.abort()). Without this, every
    // per-conn task ran detached and lingered until its internal
    // idle/op timeout. The select! arm on `conn_tasks.join_next()`
    // also reaps completed tasks so the set doesn't accumulate
    // finished JoinHandles.
    let mut conn_tasks: tokio::task::JoinSet<()> = tokio::task::JoinSet::new();
    // C's per-interface `req_server` registers with the watchdog before its
    // accept loop (`caservertask.c:67`). Unbounded: the loop parks in `accept`,
    // and C's watchdog likewise reports nothing for a thread blocked there.
    let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
        format!("CAS-TCP {intf}:{actual_port}"),
        epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
        None,
    );
    let mut backoff = AcceptBackoff::new();

    loop {
        let (stream, peer) = tokio::select! {
            biased;
            // Was `res?`. A single transient failure — `ECONNABORTED` from a
            // client that resets between SYN and accept is routine on a busy
            // network — returned from the whole loop, and this interface
            // stopped accepting CA circuits for the life of the server. Same
            // primitive as the three other accept loops.
            res = listener.accept() => match res {
                Ok(accepted) => {
                    backoff.accepted();
                    accepted
                }
                Err(e) => {
                    tracing::warn!(intf = %intf, error = %e, "CA accept failed");
                    tokio::time::sleep(backoff.failed()).await;
                    continue;
                }
            },
            // Drain finished connection tasks. Returns None when the
            // set is empty — that branch resolves immediately, but
            // `biased` makes the listener arm preferred so we never
            // starve incoming accepts.
            Some(_) = conn_tasks.join_next() => continue,
        };
        // C closes this one client and leaves the rest in the backlog
        // (`caservertask.c:78-88`); held, it is served when the IOC runs again.
        while pause::paused() {
            tokio::time::sleep(pause::RECHECK).await;
        }
        // Reap finished connection tasks promptly. The select! arm on
        // `conn_tasks.join_next()` only fires when `listener.accept()`
        // is Pending, but `biased` makes the accept arm strictly
        // preferred — so under a sustained connect storm completed
        // `JoinHandle`s would accumulate in the set unbounded. A
        // non-blocking `try_join_next` drain after every accept caps
        // the set at the count of genuinely in-flight connections.
        while conn_tasks.try_join_next().is_some() {}
        if drain.load(std::sync::atomic::Ordering::Acquire) {
            tracing::info!(peer = %peer, "drain mode: rejecting new connection");
            drop(stream);
            continue;
        }
        tracing::info!(peer = %peer, intf = %intf, "CA client connected");
        metrics::counter!("ca_server_accepts_total").increment(1);
        let served = ServedClient::new(peer, conn_events.clone(), stats.clone());
        let db = db.clone();
        let conn_events = conn_events.clone();
        let acf_reload_rx = acf_reload_tx.subscribe();
        let audit = audit.clone();
        let shared = shared.clone();
        let stats_for_client = stats.clone();
        // Read the latest server config under the RwLock so a
        // concurrent reload_tls() takes effect for the *next* accept
        // without restarting the listener. Cheap read lock — only
        // contended against rare reload write locks.
        #[cfg(feature = "experimental-rust-tls")]
        let tls_acceptor = tls
            .as_ref()
            .and_then(|slot| slot.read().ok().map(|guard| crate::tls::acceptor(&guard)));

        // Enable OS-level TCP keepalive on accepted socket so half-open
        // connections (e.g. NAT timeout, gateway down) are detected within
        // ~30s. Mirrors client-side keepalive in client/transport.rs.
        {
            let sock = socket2::SockRef::from(&stream);
            let keepalive = socket2::TcpKeepalive::new()
                .with_time(Duration::from_secs(15))
                .with_interval(Duration::from_secs(5));
            let _ = sock.set_keepalive(true);
            let _ = sock.set_tcp_keepalive(&keepalive);
            // SO_SNDTIMEO is set as a defence-in-depth — this port's own
            // 5 s, not C's; rsrv sets no send timeout anywhere (see
            // `send_timeout`) — but on a non-blocking tokio socket the
            // kernel does NOT
            // apply it — a stuck client where the kernel send buffer
            // fills would still leave `poll_write` Pending forever.
            //
            // This used to name the `tokio::time::timeout` wrapping
            // `dispatch_message` as "the actual stall guard". It is not one:
            // `dispatch_message` takes `&Outbox` and cannot touch the socket,
            // so no socket stall can make it late. Every server write now
            // happens in `run_circuit_writer`, which is not wrapped. **The
            // hosted driver therefore has no stall
            // guard**, which happens to match the blocking driver and C — both
            // block in the write for as long as the peer takes. Whether to
            // keep that or restore a bound is an open decision, not an
            // oversight to patch silently.
            let _ = sock.set_write_timeout(Some(send_timeout()));
        }
        let _ = stream.set_nodelay(true);

        #[cfg(feature = "cap-tokens")]
        let cap_token_verifier_for_client = cap_token_verifier.clone();
        conn_tasks.spawn(async move {
            let _served = served;
            // TLS dispatch: when configured, wrap the accepted TCP
            // stream in a TlsAcceptor handshake. The client cert (if
            // any) is harvested afterwards for mTLS identity.
            let result: CaResult<()> = {
                #[cfg(feature = "experimental-rust-tls")]
                {
                    if let Some(acceptor) = tls_acceptor {
                        // cap the TLS handshake. A peer that
                        // completes TCP but stalls during ClientHello
                        // would otherwise hold a connection slot until
                        // OS keepalive reaps it (~30s).
                        let hs =
                            tokio::time::timeout(tls_handshake_timeout(), acceptor.accept(stream))
                                .await;
                        match hs {
                            Err(_) => Err(epics_base_rs::error::CaError::Protocol(format!(
                                "TLS handshake timed out after {:?}",
                                tls_handshake_timeout()
                            ))),
                            Ok(Ok(tls_stream)) => {
                                // Extract verified peer identity + issuer
                                // from the client certificate, if presented.
                                let leaf_cert = tls_stream
                                    .get_ref()
                                    .1
                                    .peer_certificates()
                                    .and_then(|chain| chain.first().cloned());
                                let (identity, authority) = leaf_cert
                                    .as_ref()
                                    .map(|cert| {
                                        (
                                            crate::tls::identity_from_cert(cert),
                                            crate::tls::issuer_from_cert(cert),
                                        )
                                    })
                                    .map(|(id, auth)| (Some(id), auth))
                                    .unwrap_or((None, None));
                                // TLS channel binding: SHA-256 of the
                                // peer's leaf certificate DER. Threaded
                                // into `handle_client` so cap-token
                                // verification is bound to this circuit.
                                #[cfg(feature = "cap-tokens")]
                                let tls_channel_binding = leaf_cert.as_ref().map(|cert| {
                                    crate::cap_token::ChannelBinding::from_peer_cert_der(
                                        cert.as_ref(),
                                    )
                                });
                                if let Some(ref id) = identity {
                                    tracing::info!(
                                        peer = %peer,
                                        identity = %id,
                                        authority = authority.as_deref().unwrap_or("<none>"),
                                        "mTLS identity verified"
                                    );
                                }
                                handle_client(
                                    shared,
                                    tls_stream,
                                    peer,
                                    db,
                                    acf_reload_rx,
                                    actual_port,
                                    caps,
                                    identity,
                                    authority,
                                    audit,
                                    conn_events.clone(),
                                    stats_for_client.clone(),
                                    #[cfg(feature = "cap-tokens")]
                                    cap_token_verifier_for_client.clone(),
                                    #[cfg(feature = "cap-tokens")]
                                    tls_channel_binding,
                                )
                                .await
                            }
                            Ok(Err(e)) => Err(epics_base_rs::error::CaError::Io(
                                std::io::Error::new(e.kind(), format!("TLS handshake failed: {e}")),
                            )),
                        }
                    } else {
                        handle_client(
                            shared,
                            stream,
                            peer,
                            db,
                            acf_reload_rx,
                            actual_port,
                            caps,
                            None,
                            None,
                            audit,
                            conn_events.clone(),
                            stats_for_client.clone(),
                            #[cfg(feature = "cap-tokens")]
                            cap_token_verifier_for_client.clone(),
                            // Plaintext circuit: no channel binding.
                            #[cfg(feature = "cap-tokens")]
                            None,
                        )
                        .await
                    }
                }
                #[cfg(not(feature = "experimental-rust-tls"))]
                {
                    handle_client(
                        shared,
                        stream,
                        peer,
                        db,
                        acf_reload_rx,
                        actual_port,
                        caps,
                        None,
                        None,
                        audit,
                        conn_events.clone(),
                        stats_for_client.clone(),
                        #[cfg(feature = "cap-tokens")]
                        cap_token_verifier_for_client.clone(),
                        // No TLS compiled in: never a channel binding.
                        #[cfg(feature = "cap-tokens")]
                        None,
                    )
                    .await
                }
            };
            if let Err(e) = result {
                // Suppress normal disconnection errors (client closed connection)
                let is_disconnect = matches!(
                    e,
                    epics_base_rs::error::CaError::Io(ref io) if is_peer_disconnect(io.kind())
                );
                if is_disconnect {
                    tracing::debug!(peer = %peer, "client disconnected");
                } else {
                    tracing::warn!(peer = %peer, error = %e, "client handler error");
                }
            } else {
                tracing::debug!(peer = %peer, "client disconnected cleanly");
            }
        });
    }
}

/// An accepted client as the counters and [`ServerConnectionEvent`] report it,
/// until the task that serves it ends, aborted or not.
#[cfg(tokio_backend)]
struct ServedClient {
    peer: SocketAddr,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
    slot: Option<super::stats::ClientSlot>,
}

#[cfg(tokio_backend)]
impl ServedClient {
    fn new(
        peer: SocketAddr,
        conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
        stats: Option<Arc<super::stats::ServerStats>>,
    ) -> Self {
        metrics::gauge!("ca_server_clients_active").increment(1.0);
        let slot = stats.map(|stats| super::stats::ClientSlot::take(stats, peer));
        if let Some(tx) = &conn_events {
            let _ = tx.send(ServerConnectionEvent::Connected(peer));
        }
        Self {
            peer,
            conn_events,
            slot,
        }
    }
}

#[cfg(tokio_backend)]
impl Drop for ServedClient {
    fn drop(&mut self) {
        // Out of the counts before the event, whose reader may look at them.
        drop(self.slot.take());
        metrics::gauge!("ca_server_clients_active").decrement(1.0);
        metrics::counter!("ca_server_disconnects_total").increment(1);
        if let Some(tx) = &self.conn_events {
            let _ = tx.send(ServerConnectionEvent::Disconnected(self.peer));
        }
    }
}

/// A socket error that means the peer went away (closed or reset the
/// connection) rather than a genuine server-side failure.
///
/// Single owner of the peer-vanished classification: the client loop's
/// socket I/O break sites and the accept-loop logger must all consult
/// this predicate, so a client that disappears mid-write is uniformly a
/// *disconnect* (loop result `Ok`, audit reason "ok"), never a server
/// error. RSRV behaves the same way — a send failure terminates
/// `camsgtask` as a client disconnect, not an IOC error. Before the
/// outbox migration the spawned monitor tasks swallowed their own
/// EPIPEs; with every write centralized in the client loop, the loop
/// itself must classify them.
pub(crate) fn is_peer_disconnect(kind: std::io::ErrorKind) -> bool {
    matches!(
        kind,
        std::io::ErrorKind::ConnectionReset
            | std::io::ErrorKind::BrokenPipe
            | std::io::ErrorKind::UnexpectedEof
    )
}

/// How a circuit ends on an error of its socket.
pub(crate) fn socket_end(error: std::io::Error) -> CaResult<()> {
    match is_peer_disconnect(error.kind()) {
        true => Ok(()),
        false => Err(error.into()),
    }
}

/// What a client loop still takes from its client: a lost connection ends
/// sending, not serving. Every whole request that came is served, as C
/// `camessage` finishes the buffer it received whatever `cas_send_bs_msg` met.
pub(crate) enum CircuitInput {
    Open,
    /// A send found the client gone. What it sent before is read to the end of
    /// the socket, which C `camsgtask` does before it sends.
    Rest,
    Ended(CaResult<()>),
}

impl CircuitInput {
    /// A send failed. A peer that is not gone could go on sending for ever.
    pub(crate) fn note_lost(&mut self, end: CaResult<()>) {
        if let Self::Open = self {
            *self = match end {
                Ok(()) => Self::Rest,
                end => Self::Ended(end),
            };
        }
    }

    /// How the circuit ends, once nothing is left to read and serve. pcas
    /// deletes a request that its PV postponed with the client.
    pub(crate) fn over(&mut self, held: Option<&Blocked>) -> Option<CaResult<()>> {
        match (&*self, held) {
            (Self::Open, _) | (Self::Rest, None) => return None,
            (_, Some(Blocked::PutNotify(..) | Blocked::Flush(..))) => return None,
            _ => {}
        }
        match std::mem::replace(self, Self::Open) {
            Self::Ended(end) => Some(end),
            _ => Some(Ok(())),
        }
    }
}

/// The circuit's socket writer: the single drain owner that replaces every
/// former out-of-band `writer.lock().await` write. Once a send is due — a
/// flush was asked for, or a send's worth is staged — it takes everything the
/// circuit's producers appended to the send buffer and writes it in one go,
/// so a frame an out-of-loop producer flushed does not wait for the
/// connection loop's read batch (see `super::outbox`).
///
/// It is *not* the only place server bytes reach the socket: `handle_client`
/// writes the unsolicited `CA_PROTO_VERSION` greeting directly before starting
/// it. What is genuinely single-owner is the *policy* the two share — `sock`'s
/// innermost writer is a [`crate::server::send::RetryTransientAsync`], so both
/// inherit C's transient-failure handling without a branch.
///
/// Once the circuit is over it sends what is staged and shuts the socket
/// down, which over TLS sends `close_notify` as the last thing.
#[cfg(tokio_backend)]
async fn run_circuit_writer<W: AsyncWrite + Unpin>(
    mut sock: W,
    mut drain: OutboxDrain,
) -> std::io::Result<()> {
    while let Some(mut batch) = drain.next().await {
        for piece in batch.pieces() {
            sock.write_all(&piece).await?;
        }
        sock.flush().await?;
        batch.written();
    }
    sock.shutdown().await
}

/// The circuit's socket write half, reporting to the circuit's
/// [`CircuitActivity`] what each write puts on the wire, so a write cut off
/// by an abort or an error still counts the part that went out.
#[cfg(tokio_backend)]
struct CountedWrites<W> {
    inner: W,
    activity: Arc<CircuitActivity>,
}

#[cfg(tokio_backend)]
impl<W: AsyncWrite + Unpin> AsyncWrite for CountedWrites<W> {
    fn poll_write(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        let me = self.get_mut();
        let written = std::pin::Pin::new(&mut me.inner).poll_write(cx, buf);
        if let std::task::Poll::Ready(Ok(n)) = written {
            me.activity.sent(n);
        }
        written
    }

    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().inner).poll_flush(cx)
    }

    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.get_mut().inner).poll_shutdown(cx)
    }
}

/// `handle_client`'s handle on its [`run_circuit_writer`].
#[cfg(tokio_backend)]
enum CircuitWriter {
    Running(WriterTask),
    /// The error the writer stopped on, which every later caller sees too.
    Failed(std::io::Error),
}

/// Dropping it ends the circuit as [`CircuitWriter::stop`] does, so one that is
/// aborted still sends the replies it has staged.
#[cfg(tokio_backend)]
struct WriterTask {
    task: epics_base_rs::runtime::task::TaskHandle<std::io::Result<()>>,
    outbox: Outbox,
    /// Dropped, starts the time the writer has left.
    open: Option<tokio::sync::oneshot::Sender<std::convert::Infallible>>,
}

#[cfg(tokio_backend)]
impl WriterTask {
    fn end(&mut self) {
        self.outbox.end();
        self.open = None;
    }
}

#[cfg(tokio_backend)]
impl Drop for WriterTask {
    fn drop(&mut self) {
        self.end();
    }
}

#[cfg(tokio_backend)]
impl CircuitWriter {
    /// Run the writer until its circuit is over. A peer that stopped reading
    /// then gets the send timeout to take what is staged, or less when the
    /// server stops, and the writer is cut off mid-frame. The task limits
    /// itself, so it needs nobody once its circuit is gone.
    fn start<W: AsyncWrite + Unpin + Send + 'static>(
        reactor: &epics_base_rs::runtime::task::Reactor,
        sock: W,
        outbox: Outbox,
        drain: OutboxDrain,
        sending: Option<tokio::sync::mpsc::Sender<std::convert::Infallible>>,
    ) -> Self {
        let (open, over) = tokio::sync::oneshot::channel();
        let task = reactor.spawn(async move {
            let server_gives_up = async {
                match &sending {
                    Some(sending) => sending.closed().await,
                    None => std::future::pending().await,
                }
            };
            let out_of_time = async {
                let _ = over.await;
                tokio::select! {
                    () = tokio::time::sleep(send_timeout()) => {}
                    () = server_gives_up => {}
                }
            };
            tokio::select! {
                biased;
                ended = run_circuit_writer(sock, drain) => ended,
                () = out_of_time => Err(std::io::ErrorKind::TimedOut.into()),
            }
        });
        Self::Running(WriterTask {
            task,
            outbox,
            open: Some(open),
        })
    }

    /// Wait until every frame queued in `outbox` before this call is on the
    /// wire.
    async fn flushed(&mut self, outbox: &Outbox) -> std::io::Result<()> {
        match outbox.flushed().await {
            Ok(()) => Ok(()),
            Err(_) => Err(self.failed().await),
        }
    }

    /// Wait until `outbox` has room for a reply: C `cas_copy_in_header` sends
    /// what is buffered before it stages more (`caserverio.c:280-286`).
    async fn make_room(&mut self, outbox: &Outbox) -> std::io::Result<()> {
        if outbox.has_room() {
            return Ok(());
        }
        outbox.make_room(self.flushed(outbox)).await
    }

    /// Start the time the writer has left: once its peer sends nothing more,
    /// one that reads nothing either must not hold up the requests that are
    /// still served.
    fn limit(&mut self) {
        if let CircuitWriter::Running(writer) = self {
            writer.open = None;
        }
    }

    /// The error the writer stopped on; pending while it runs.
    async fn failed(&mut self) -> std::io::Error {
        let error = match self {
            CircuitWriter::Failed(error) => return copy_error(error),
            CircuitWriter::Running(writer) => {
                match (&mut writer.task).await {
                    Ok(Err(e)) => e,
                    // The writer ends cleanly only once this handle has ended
                    // the circuit.
                    Ok(Ok(())) => {
                        std::io::Error::other("the circuit writer ended on an open circuit")
                    }
                    Err(join) => std::io::Error::other(join),
                }
            }
        };
        let seen = copy_error(&error);
        *self = CircuitWriter::Failed(error);
        seen
    }

    /// End the circuit and wait until the writer has let go of the socket.
    async fn stop(self) {
        if let CircuitWriter::Running(mut writer) = self {
            writer.end();
            let _ = (&mut writer.task).await;
        }
    }
}

/// `error` again, for a caller after the first: `io::Error` is not `Clone`.
pub(crate) fn copy_error(error: &std::io::Error) -> std::io::Error {
    match error.raw_os_error() {
        Some(code) => std::io::Error::from_raw_os_error(code),
        None => std::io::Error::new(error.kind(), error.to_string()),
    }
}

/// A postponed request, held by the connection loop until what it waits
/// for signals.
#[cfg(tokio_backend)]
struct PostponedRequest {
    hdr: CaHeader,
    payload: Vec<u8>,
    blocked: Blocked,
}

#[cfg(tokio_backend)]
impl PostponedRequest {
    /// The held request's signal; never, with none held.
    async fn signalled(held: &mut Option<Self>) {
        match held {
            // The client loop builds this future at every turn, so it stays
            // small while nothing is held.
            Some(held) => Box::pin(held.blocked.signalled()).await,
            None => std::future::pending().await,
        }
    }
}

/// Handle one CA client over the supplied stream.
///
/// `initial_hostname` is the verified peer identity from the TLS
/// handshake (mTLS only). When `Some`, it takes precedence over
/// `peer.ip()` for the `state.hostname` ACF key — the
/// cryptographically authenticated identity is always more
/// trustworthy than the network address.
#[cfg(tokio_backend)]
#[allow(clippy::too_many_arguments)]
async fn handle_client<S>(
    shared: Arc<ServerWide>,
    stream: S,
    peer: SocketAddr,
    db: Arc<PvDatabase>,
    acf_reload_rx: broadcast::Receiver<()>,
    tcp_port: u16,
    caps: ServerCaps,
    initial_hostname: Option<String>,
    // PR #641 — mTLS issuer DN of the peer's cert. `Some(...)` only
    // when the peer was authenticated via mTLS; gets paired with
    // `auth_method = "x509"` on the ClientState so ACF
    // METHOD()/AUTHORITY() rules can gate by issuer.
    tls_authority: Option<String>,
    audit: Option<crate::audit::AuditLogger>,
    conn_events: Option<broadcast::Sender<ServerConnectionEvent>>,
    // PR #592 dbServerStats: bytes_in/bytes_out counters, counted by the
    // circuit's `CircuitActivity` on every read and write.
    // `None` skips all counter bookkeeping — used by the unit-test
    // dispatch fixtures that don't spin up a full CaServer.
    stats: Option<Arc<super::stats::ServerStats>>,
    #[cfg(feature = "cap-tokens")] cap_token_verifier: Option<Arc<crate::cap_token::TokenVerifier>>,
    // TLS channel binding (SHA-256 of the peer's leaf cert DER),
    // computed at the mTLS accept site. `None` for plaintext peers —
    // a cap-token presented on a `None` circuit is rejected by
    // `TokenVerifier::verify`, so the token is cryptographically
    // bound to the TLS channel it was issued for.
    #[cfg(feature = "cap-tokens")] tls_channel_binding: Option<crate::cap_token::ChannelBinding>,
) -> CaResult<()>
where
    S: AsyncRead + AsyncWrite + Unpin + Send + 'static,
{
    // The async server's own executor, minted once per circuit at the driver
    // entry rather than per subscription. `handle_client` is spawned by the
    // accept loop, so a reactor is always entered here; every monitor producer
    // this circuit starts is spawned on it, carried in
    // `SubscriptionDelivery::AsyncSpawn`.
    let conn_reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("handle_client is spawned by the CA accept loop, which runs on the server runtime");
    // C registers each client's thread in `casAttachThreadToClient`
    // (`caservertask.c:1323`) and removes it when the circuit ends. Here the
    // circuit is a task rather than a thread, so the entry is dropped when this
    // future completes or is aborted, which is the same lifetime.
    let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
        format!("CAS-client {peer}"),
        epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
        None,
    );
    let (reader, write_half) = tokio::io::split(stream);
    // The circuit writer is the SOLE owner of the socket writer — no
    // `Arc<Mutex<..>>`, so no other task can write the socket. The dispatch
    // hot-path does not write the socket at all: handlers append framed bytes
    // to `outbox`, and this loop has the writer send them once per outer read
    // iteration — turning N small TCP writes into one.
    // Each half is wrapped so every read, `write_all` and `flush` sits above
    // C's transient-failure policy: an `ENOBUFS` burst parks this circuit for
    // 15 s and retries, and does not disconnect the client. See
    // `crate::server::send`.
    let mut reader = crate::server::send::RetryTransientAsync::new(reader);
    let activity = Arc::new(CircuitActivity::new(stats.clone()));
    let mut sock = crate::server::send::RetryTransientAsync::new(CountedWrites {
        inner: write_half,
        activity: activity.clone(),
    });
    // The single per-connection outbox. `outbox` is the cloneable producer
    // handle every emit site holds (dispatch handlers in this task, plus
    // the spawned monitor / put-notify tasks); `outbox_drain` goes to the
    // circuit writer. See `super::outbox` for the invariant this establishes.
    let (outbox, outbox_drain) = crate::server::outbox::channel();
    let mut state = ClientState::new(tcp_port, db.clone(), stats.clone(), caps);
    #[cfg(feature = "cap-tokens")]
    {
        state.cap_token_verifier = cap_token_verifier;
        state.tls_channel_binding = tls_channel_binding;
    }
    // The circuit's ACF host identity + mTLS auth context are decided once,
    // here — C decides them in `create_tcp_client`
    // (`caservertask.c:1425-1439`) for the same reason. Shared with the
    // blocking thread-per-client driver (`crate::server::blocking`) so both
    // server front-ends derive identity identically. See `HostIdentity`.
    state.apply_connection_identity(peer, initial_hostname, tls_authority);
    state.audit = audit;
    state.left_writes = shared.left_writes.clone();
    state.searches = CircuitSearches::new(shared.waiting.clone());
    state.audit("connect", "", "", "ok");

    // C `rsrv/caservertask.c::create_tcp_client:1525` calls
    // `rsrv_version_reply(client)` immediately after `db_start_events`,
    // so the server's first wire frame on any new TCP connection is
    // an unsolicited `CA_PROTO_VERSION` (cmmd=0, count=
    // CA_MINOR_PROTOCOL_REVISION, all other fields zero). libca's
    // `tcpRecvWatchdog::messageArrivalNotify` uses every received
    // frame as a liveness beat; without this, the server's first byte
    // is delayed until the client sends its own CA_PROTO_VERSION,
    // which can drift slow handshakes toward CA_ECHO_TIMEOUT. Also
    // restores wire-trace parity with rsrv (the first byte from the
    // server matches).
    {
        // Pre-loop, single-task: the owner writes the unsolicited VERSION
        // greeting directly to its own socket buffer.
        let mut hdr = CaHeader::new(CA_PROTO_VERSION);
        hdr.count = CA_MINOR_VERSION;
        sock.write_all(&hdr.to_bytes()).await?;
        sock.flush().await?;
    }
    let mut writer = CircuitWriter::start(
        &conn_reactor,
        sock,
        outbox.clone(),
        outbox_drain,
        shared.sending.clone(),
    );

    let mut buf = vec![0u8; 8192];
    let mut accumulated = RecvAccumulator::new();
    let inactivity = inactivity_timeout();

    // CRITICAL: every exit path from the read loop — graceful EOF
    // (`break`), propagated I/O / protocol error, rate-limit disconnect,
    // send-timeout disconnect — MUST pass through the single teardown
    // block below (subscription cancel, write-notify abort,
    // SubscriptionClosed / ChannelCleared emission). Previously the
    // in-loop `return Ok(())` / `return Err(..)` sites bypassed the
    // teardown, leaking write-notify tasks and inflating consumer
    // refcounts permanently after any non-graceful disconnect.
    //
    // The loop is wrapped in a labeled block: in-loop exits use
    // `break 'client_loop <CaResult>` so control always reaches the
    // teardown, and the captured result, which names the exit for the audit
    // log, is returned only afterwards.
    let mut changes = table_changes(db.pv_destroyed_events(), acf_reload_rx);
    // Set by a walk of the channel table: the next waits until a request was
    // read or none was there, so changes that come faster than a walk cannot
    // hold the client off.
    let mut requests_turn = false;
    // The request a PV postponed, held with everything behind it until the PV
    // signals (pcas `ioBlockedList`). Monitors, replies and the other arms
    // keep running meanwhile, as pcas keeps sending to a blocked client.
    let mut postponed: Option<PostponedRequest> = None;
    let mut input = CircuitInput::Open;
    let loop_result: CaResult<CircuitEnd> = 'client_loop: {
        loop {
            if !matches!(input, CircuitInput::Open) {
                if let Some(end) = input.over(postponed.as_ref().map(|held| &held.blocked)) {
                    break 'client_loop end.map(|()| CircuitEnd::PeerClosed);
                }
                writer.limit();
            }
            // A postponed client's bytes wait in the buffer, which takes only
            // what it has room for: pcas stops reading once its in-buffer is
            // full (`casStreamOS::recvCB`), so sending on cannot overflow it.
            let room = match postponed {
                Some(_) => buf.len().min(accumulated.room()),
                None => buf.len(),
            };
            // Bound read with inactivity timeout so a fully-silent half-open
            // connection eventually gets cleaned up even if OS keepalive failed.
            // A client whose put waits for the one before it is not idle, and
            // that wait has a limit of its own.
            let cap = match &postponed {
                Some(held) if matches!(held.blocked, Blocked::PutNotify(..)) => None,
                _ => inactivity,
            };
            let read = tokio::select! {
                biased;
                // Raced against the socket read: an idle client learns of a
                // withdrawn right (RSRV's `sendAllUpdateAS`), or that its PV
                // left the database (CAS `casPV` destruction, which ca-gateway
                // drives with `delete vc` on upstream death,
                // `gatePv.cc:600-601`), without first sending a frame.
                wake = changes.next(), if !requests_turn => {
                    let Some(TableWake { destroyed, access }) = wake else {
                        // Sender dropped — the server is going away.
                        break 'client_loop Ok(CircuitEnd::ServerGone);
                    };
                    requests_turn = true;
                    if destroyed {
                        sweep_destroyed_channels(
                            &mut state,
                            peer,
                            conn_events.as_ref(),
                            &outbox,
                            &conn_reactor,
                        );
                    }
                    if access {
                        reeval_access_rights(&mut state, &outbox);
                    }
                    note_sent(&mut input, writer.flushed(&outbox).await);
                    continue;
                }
                // The postponing PV ended an IO: serve the held request again
                // (`casStreamIOWakeup::expire` → `processMsg`). A destroy's
                // signal can beat its broadcast, so its channels retire
                // first, as pcas drains the `channelDestroyEvent`s queued
                // with the canceled IO before that timer fires.
                () = PostponedRequest::signalled(&mut postponed), if postponed.is_some() => {
                    sweep_destroyed_channels(
                        &mut state,
                        peer,
                        conn_events.as_ref(),
                        &outbox,
                        &conn_reactor,
                    );
                    None
                }
                read = read_with_optional_timeout(&mut reader, &mut buf[..room], cap, &activity), if room > 0 && !matches!(input, CircuitInput::Ended(_)) => {
                    match read {
                        Ok(Ok(n)) => Some(n),
                        Ok(Err(e)) => {
                            input = CircuitInput::Ended(socket_end(e));
                            continue;
                        }
                        Err(idle) => {
                            // Inactivity timeout — close the connection.
                            tracing::warn!(
                                target: "epics_ca_rs::server",
                                peer = %state.peer,
                                idle_secs = idle.as_secs(),
                                "CA server: client idle, closing"
                            );
                            break 'client_loop Ok(CircuitEnd::Idle);
                        }
                    }
                }
                // The writer stopped on a socket error while this loop was idle
                // on the read, writing what a spawned monitor / put-notify task
                // flushed.
                e = writer.failed(), if matches!(input, CircuitInput::Open) => {
                    input.note_lost(socket_end(e));
                    continue;
                }
                // Pending until the runtime has looked at the sockets once.
                () = tokio::task::yield_now(), if requests_turn => {
                    requests_turn = false;
                    continue;
                }
            };
            if let Some(n) = read {
                requests_turn = false;
                if n == 0 {
                    input = CircuitInput::Ended(Ok(()));
                    continue;
                }

                // Chaos: optional stall + simulated read drop. Compiles to a
                // single branch when EPICS_CA_RS_CHAOS is unset.
                if crate::chaos::enabled() {
                    crate::chaos::maybe_stall().await;
                    if crate::chaos::should_drop_read() {
                        continue;
                    }
                }

                // The single growth point. `accept` runs C's drain preamble
                // (`camessage.c:2374-2385` — bytes owed to an already-refused
                // message are discarded before any header parsing) and enforces
                // the accumulation ceiling before appending.
                match accumulated.accept(&buf[..n]) {
                    Admit::Parse | Admit::Draining => {}
                    Admit::Overflow(cap) => {
                        log_circuit(&state.peer, format_args!("receive buffer past {cap} bytes"));
                        break 'client_loop Ok(CircuitEnd::Overflow);
                    }
                }
                if postponed.is_some() {
                    continue;
                }
            }

            // Every protocol gate between "a header parsed" and "dispatch
            // this message" belongs to `RecvAccumulator::next_message`, which
            // the blocking driver's loop calls too. Neither loop can see the
            // individual tests, reorder them, skip one, or move the parse
            // cursor itself — which is what stopped these two loops carrying
            // two hand-maintained lists that drift.
            let mut parsed_any = false;
            loop {
                // Only the signalled arm gets here with a request held, and
                // only after its sweep has retired what was destroyed.
                let (mut next, resume) = match postponed.take() {
                    Some(held) => {
                        let (hdr, payload) = (held.hdr, held.payload);
                        (Gate::Deliver { hdr, payload }, held.blocked.into_resume())
                    }
                    None => {
                        let next = accumulated.next_message(state.client_minor_version());
                        (next, Resume::Dispatch)
                    }
                };
                // For a message that is there, not behind the last one: what a
                // batch leaves staged goes out once the pause is looked for.
                if !outbox.has_room() && !matches!(next, Gate::NeedMore) {
                    // Moved aside, or every message is stored in the task for
                    // the few that wait.
                    let waiting = next;
                    note_sent(&mut input, writer.make_room(&outbox).await);
                    next = waiting;
                }
                let (hdr, payload) = match next {
                    Gate::NeedMore => break,
                    Gate::Deliver { hdr, payload } => (hdr, payload),
                    Gate::Refuse(err) => {
                        // C `RSRV_OK`: the peer keeps every channel and
                        // subscription it holds; only this message is lost.
                        parsed_any = true;
                        report_gate_error(&outbox, &state, peer, &err);
                        continue;
                    }
                    Gate::TearDown { error, reason } => {
                        // C `RSRV_ERROR`: send what C sends, then close.
                        if let Some(err) = error {
                            report_gate_error(&outbox, &state, peer, &err);
                        }
                        let _ = writer.flushed(&outbox).await;
                        print_forcing_disconnect(peer);
                        break 'client_loop Err(reason);
                    }
                    Gate::Discard => {
                        // The rate policy dropped it. The cursor is already
                        // past the message, so this is just the next one.
                        parsed_any = true;
                        continue;
                    }
                    Gate::RateLimited { strikes } => {
                        log_circuit(
                            &state.peer,
                            format_args!("rate limit: {strikes} messages discarded in a row"),
                        );
                        break 'client_loop Ok(CircuitEnd::RateLimited);
                    }
                };
                parsed_any = true;

                let delivery = SubscriptionDelivery::AsyncSpawn(conn_reactor.clone());
                let dispatched = match resume {
                    Resume::Put(put) => {
                        resume_dispatch(&hdr, &payload, put, &mut state, &db, &outbox, delivery)
                            .await
                    }
                    Resume::Reply(frame) => {
                        outbox.push(frame);
                        Ok(Dispatched::Done)
                    }
                    Resume::Dispatch => {
                        dispatch_message(
                            &hdr,
                            &payload,
                            &mut state,
                            &db,
                            &outbox,
                            peer,
                            conn_events.as_ref(),
                            delivery,
                        )
                        .await
                    }
                };
                match dispatched {
                    Ok(Dispatched::Done) => {}
                    Ok(Dispatched::Postponed(blocked)) => {
                        postponed = Some(PostponedRequest {
                            hdr,
                            payload,
                            blocked,
                        });
                        break;
                    }
                    Err(e) => {
                        // Regression defence: dispatch_message no longer
                        // flushes per response (batched at the bottom of
                        // this outer loop). On a propagated dispatch
                        // error, exit-via-`?` would stop the writer
                        // before the outer flush fires, so any responses
                        // queued by earlier successful handlers in this
                        // batch — or by an error-path `send_cmd_error`
                        // call inside the failing handler — would be
                        // lost. Best-effort flush before propagating so
                        // the client sees them; ignore errors here
                        // because the underlying TCP is most likely
                        // already broken (which is why dispatch failed).
                        let _ = writer.flushed(&outbox).await;
                        print_forcing_disconnect(peer);
                        break 'client_loop Err(e);
                    }
                }
            }

            // C `camsgtask.c:47`, which it gets to with every byte it received
            // served: a request that must wait is waited for inside the batch.
            // Taken before the answers go out, as there: a client that sees one
            // before the pause has its next request served.
            let paused = postponed.is_none() && pause::paused();
            if parsed_any {
                // Batched flush: dispatch_message pushed all responses for
                // this read iteration into the outbox without touching the
                // socket. Have the writer send them now so the kernel sees a
                // single TCP write per inbound burst. Cuts
                // e2e_bulk_get_many(100) from ~225µs → batched single write
                // (server-side throughput floor was ~2.2µs/PV due to
                // per-message flush; this collapses it to one syscall).
                //
                // The flush also covers any monitor / put-notify frames
                // pushed by spawned tasks during this dispatch burst and not
                // yet flushed by them, so those ride out on the same syscall.
                //
                // Errors here mean the TCP write stalled / peer closed —
                // surface as the read loop's normal disconnect path.
                //
                // PR #592 dbServerStats: bytes_out mirrors RSRV's
                // `caServerBytes_out`; `CountedWrites` counts it per write.
                // CA-over-TLS counts post-decrypt plaintext since the rustls
                // layer wraps the writer externally — matches what the
                // comment on ServerStats::bytes_out already documents.
                note_sent(&mut input, writer.flushed(&outbox).await);
            }
            if paused {
                break 'client_loop Ok(CircuitEnd::Paused);
            }
        }
    };
    // Its gets end with the circuit, not with the time the writer has left.
    state.free_parked_reads();
    writer.stop().await;

    // Cleanup: cancel all subscriptions. PR #592 dbServerStats —
    // emit `SubscriptionClosed` for each so the running close-count
    // matches the open-count when a client disconnects without
    // explicit EVENT_CANCEL (TCP RST, network drop, panic). Without
    // this, `active_subscriptions` reports a permanent leak after
    // every ungraceful disconnect.
    state.cancel_all_subscriptions(peer, conn_events.as_ref());

    // Stop the circuit's event task here rather than at the end of the
    // scope, so that it is gone before the events below are emitted.
    drop(state.circuit_monitors.take());

    // Emit a `ChannelCleared` event for every channel still open at
    // disconnect time. Without this, a client that drops without
    // sending `CA_PROTO_CLEAR_CHANNEL` (TCP RST, network drop, panic)
    // leaks its channel refcount in any consumer that uses these
    // events for refcounting (e.g. ca_gateway's per-PV `Active` →
    // `Inactive` transition). Done here so the events fire BEFORE
    // the listener emits `Disconnected(peer)`, preserving the
    // ordering invariant "clears precede disconnect".
    //
    // Drained with no consumer too: a put that has ended is audited as its
    // channel goes, which must precede the disconnect line.
    for (_sid, entry) in state.channels.drain() {
        if let Some(tx) = &conn_events {
            let _ = tx.send(ServerConnectionEvent::ChannelCleared {
                peer,
                pv_name: entry.pv_name,
                cid: entry.cid,
            });
        }
    }

    // Audit with the outcome the loop exited on, then return that
    // outcome. The teardown above ran unconditionally regardless of
    // whether `loop_result` is Ok or Err.
    let result = match &loop_result {
        Ok(end) => end.audit_result(),
        Err(_) => "error",
    };
    state.audit("disconnect", "", "", result);
    loop_result.map(drop)
}

#[cfg(tokio_backend)]
#[inline]
fn note_sent(input: &mut CircuitInput, sent: std::io::Result<()>) {
    if let Err(e) = sent {
        input.note_lost(socket_end(e));
    }
}

/// Why a circuit ended, when not on an error.
#[cfg(tokio_backend)]
enum CircuitEnd {
    PeerClosed,
    /// Nothing moved for `EPICS_CAS_INACTIVITY_TMO`.
    Idle,
    /// More bytes behind one message than a legal peer sends.
    Overflow,
    RateLimited,
    /// The IOC is paused, and the client sent a request.
    Paused,
    ServerGone,
}

#[cfg(tokio_backend)]
impl CircuitEnd {
    /// Its word in the audit log: "ok" is a client that left by itself.
    fn audit_result(&self) -> &'static str {
        match self {
            Self::PeerClosed => "ok",
            Self::Idle => "idle",
            Self::Overflow => "overflow",
            Self::RateLimited => "rate_limited",
            Self::Paused => "paused",
            Self::ServerGone => "shutdown",
        }
    }
}

/// The single owner of "this channel is gone".
///
/// Index cleanup (channel table, access token, trap mask),
/// pending put-callback free (C `rsrvFreePutNotify`, `camessage.c:1889`)
/// and subscription cancel all live here, so the two events that retire a
/// channel — the client asking with `CA_PROTO_CLEAR_CHANNEL`, and the
/// database destroying what the channel serves — cannot drift apart by one
/// of them growing a cleanup step the other lacks.
///
/// Returns the removed entry, or `None` when the SID names no channel.
/// The caller owns the wire reply, which is the one thing that differs:
/// `CLEAR_CHANNEL` echoes the request, destruction sends
/// `CA_PROTO_SERVER_DISCONN`.
fn destroy_channel(
    state: &mut ClientState,
    sid: u32,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
) -> Option<ChannelEntry> {
    let mut entry = state.channels.remove(&sid)?;
    state.advertised_access.remove(&sid);
    if let Some(tx) = conn_events {
        let _ = tx.send(ServerConnectionEvent::ChannelCleared {
            peer,
            pv_name: entry.pv_name.clone(),
            cid: entry.cid,
        });
    }

    // C `clear_channel_reply` frees the put-callback first
    // (`rsrvFreePutNotify`, `camessage.c:1889`): a busy record is cancelled
    // and handed to the client queued on it, and the cleared ioid is never
    // answered. The free is out of line, and a channel seldom has a write.
    if !entry.writes.is_empty() {
        entry.writes.clear();
    }
    state.parked_reads.free_channel(sid);

    // Before the caller queues CLEAR_CHANNEL's delete-confirmed echo (or
    // SERVER_DISCONN), as C `clear_channel_reply` calls `db_cancel_event` for
    // every pevext on the channel before SEND_LOCK (`camessage.c:1891-1904`).
    entry.cancel_subscriptions(peer, conn_events);
    Some(entry)
}

/// Retire every channel on this circuit whose target the database has
/// destroyed, answering each with `CA_PROTO_SERVER_DISCONN`.
///
/// The CAS `casPV` deletion path: ca-gateway drops the downstream virtual
/// channel outright when its upstream dies (`gatePvData::death` →
/// `delete vc`, `gatePv.cc:600-601`) rather than posting one more event on
/// a channel it keeps alive, so the client's monitor STOPS and `camonitor`
/// reports the disconnect instead of latching the last value at NO_ALARM.
///
/// `tokio_backend`-only, so the docs that mention it — `server_disconn_frame`'s
/// below — name it in a code span: those items are compiled on every target and
/// an intra-doc link to this one resolves in no embedded configuration.
#[cfg(tokio_backend)]
fn sweep_destroyed_channels(
    state: &mut ClientState,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
    writer: &Outbox,
    reactor: &epics_base_rs::runtime::task::Reactor,
) {
    let retired = retire_destroyed_channels(state, peer, conn_events);
    if !retired.is_empty() {
        state.start_circuit_monitors(writer, reactor);
    }
    for channel in retired {
        channel.post(&state.event_user);
    }
}

/// A channel the database destroyed, as its driver retires it: its client
/// cid, owed a [`server_disconn_frame`], and the writes it still owed, in
/// arrival order.
pub(crate) struct RetiredChannel {
    cid: u32,
    owed: Vec<ChannelWrite>,
}

impl RetiredChannel {
    /// Owe the circuit the answers to the channel's writes, then its
    /// `CA_PROTO_SERVER_DISCONN`. C posts a dying vc's writes
    /// (`~gateVcData`, gateVc.cc:426-433) onto the client's queue before
    /// `~casPV` queues the channel's destroy; after it, libca would give the
    /// put-callback ECA_DISCONN instead. Both drivers retire through here.
    fn post(self, events: &epics_base_rs::server::event_queue::EventUser) {
        for write in self.owed {
            if let Some(route) = write.route() {
                OwedAnswer::Retired(write).post(events, route);
            }
        }
        events.post_reply(server_disconn_frame(self.cid), None);
    }
}

/// Both drivers' half of retiring the channels whose target the database has
/// destroyed: each channel's owed writes are taken from it, then it is torn
/// down and its sid kept for [`pcas_verify_request`]. What each
/// [`RetiredChannel`] owes is the driver's to post.
///
/// A postponed request runs again only after this, on either driver: pcas
/// drains the `channelDestroyEvent`s queued with the canceled IO before the
/// IO's wakeup fires, so the re-run finds the channel gone.
pub(crate) fn retire_destroyed_channels(
    state: &mut ClientState,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
) -> Vec<RetiredChannel> {
    let gone: Vec<u32> = state
        .channels
        .iter()
        .filter(|(_, entry)| entry.target.is_destroyed())
        .map(|(&sid, _)| sid)
        .collect();
    let mut retired = Vec::with_capacity(gone.len());
    for sid in gone {
        // Before `destroy_channel`, which frees what is left unanswered.
        let owed = state
            .channels
            .get_mut(&sid)
            .map(|entry| std::mem::take(&mut entry.writes))
            .unwrap_or_default();
        if let Some(entry) = destroy_channel(state, sid, peer, conn_events) {
            state.retired.insert(sid, entry.final_element_count);
            retired.push(RetiredChannel {
                cid: entry.cid,
                owed,
            });
        }
    }
    retired
}

/// The wire bytes retiring one channel.
///
/// `cid` is the CLIENT's id for the channel — what libca demultiplexes
/// `CA_PROTO_SERVER_DISCONN` on (`cac::verifyAndDisconnectChan` looks it up in
/// `chanTable`, `modules/ca/src/client/cac.cpp:1168-1181` at R7.0.10) — not
/// the server's SID.
fn server_disconn_frame(cid: u32) -> Vec<u8> {
    let mut resp = CaHeader::new(CA_PROTO_SERVER_DISCONN);
    resp.cid = cid;
    resp.to_bytes().to_vec()
}

/// What [`dispatch_message`] did with a request.
pub(crate) enum Dispatched {
    /// Served; any reply is queued to the outbox.
    Done,
    /// Postponed: the caller holds it, and every request after it, until
    /// [`Blocked`] signals, then picks it up where [`Blocked::into_resume`]
    /// says.
    Postponed(Blocked),
}

/// The READ / READ_NOTIFY arm of [`dispatch_message`], which every driver
/// calls without a runtime: only the fetch of a PV that cannot answer now
/// waits, and parking it is the driver's.
pub(crate) fn on_read(
    hdr: &CaHeader,
    state: &ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
) -> CaResult<ReadStep> {
    let is_notify = hdr.cmmd == CA_PROTO_READ_NOTIFY;
    let sid = hdr.cid;
    let ioid = hdr.available;
    let requested_type = hdr.data_type;
    let mut requested_count = hdr.actual_count();

    // A simple PV's channel is PCAS's, which verifies the request
    // before anything else (`readAction`, `readNotifyAction`).
    if let Err(refusal) = pcas_verify_request(state, hdr, state.client_minor_version() >= 13) {
        return answer_pcas_refusal(writer, hdr, state, refusal).map(|()| ReadStep::Done);
    }

    // the two read commands differ in WHERE the
    // `INVALID_DB_REQ(m_dataType)` type check sits relative to
    // the channel lookup.
    //
    // C `read_notify_action` (`rsrv/camessage.c:695-697`) checks
    // the type BEFORE the lookup and returns RSRV_ERROR with no
    // wire frame, so READ_NOTIFY is handled here, silently.
    //
    // C `read_action` (`rsrv/camessage.c:601-616`) resolves the
    // channel FIRST (`if(!pciu){logBadId;return}` — `logBadId`
    // sends an ECA_INTERNAL "Bad Resource ID" frame with a
    // cid=0xFFFFFFFF sentinel) and only THEN, if the type is
    // invalid, sends ECA_BADTYPE carrying the channel's real cid
    // + record name. So the deprecated-READ bad-type frame must
    // be gated on the channel existing: it is emitted below,
    // after the lookup, never with a `u32::MAX` sentinel here.
    // Otherwise an unknown SID + bad type drew a spurious
    // ECA_BADTYPE where C sends the bad-SID ECA_INTERNAL frame.
    //
    // `LAST_BUFFER_TYPE = 38` (caProto.h); request types above
    // that are not encodable.
    const LAST_BUFFER_TYPE: u16 = 38;
    if is_notify && requested_type > LAST_BUFFER_TYPE {
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "READ_NOTIFY with unsupported DBR type {} > LAST_BUFFER_TYPE \
             (matches C read_notify_action INVALID_DB_REQ RSRV_ERROR)",
            requested_type
        )));
    }

    let entry = match state.channels.get(&sid) {
        Some(e) => e,
        None => {
            // C `read_action` (camessage.c:608-611) and
            // `read_notify_action` (700-703) bad-SID:
            // `if (!pciu) { logBadId; return RSRV_ERROR; }`.
            // `logBadId` (camessage.c:307-320) is NOT log-only —
            // it calls `send_err(ECA_INTERNAL, "Bad Resource ID
            // at %s.%d")`, buffering a CA_PROTO_ERROR frame that
            // camsgtask.c:142-143 flushes ("flush any queued messages
            // before shutdown") before the disconnect. Since
            // `MPTOPCIU` returned NULL, `vsend_err` stamps
            // cid=0xFFFFFFFF (camessage.c:162-168). So C emits one
            // ECA_INTERNAL frame, then drops the connection.
            send_bad_resource_id(
                writer,
                hdr,
                if hdr.cmmd == CA_PROTO_READ_NOTIFY {
                    LogBadId::ReadNotify
                } else {
                    LogBadId::Read
                },
                state,
            )?;
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "READ on unknown SID {} (matches C read_action logBadId + RSRV_ERROR)",
                sid
            )));
        }
    };

    // PR #934 (epics-base) parity: clamp the wire element count to
    // the channel's final element count so an oversized `m_count`
    // cannot drive the reply zero-fill (`size_dbr_reply`)
    // past the channel's real capacity. C `read_action`
    // (`camessage.c`) / `read_notify_action`:
    // `if (mp->m_count > dbChannelFinalElements(pciu->dbch))
    //     mp->m_count = dbChannelFinalElements(pciu->dbch);`.
    // `requested_count == 0` is autosize and is preserved untouched.
    if requested_count != 0 && requested_count > entry.final_element_count {
        requested_count = entry.final_element_count;
    }

    // Deprecated READ: C `read_action` (`rsrv/camessage.c:616-619`)
    // checks `INVALID_DB_REQ` AFTER resolving the channel and
    // BEFORE the access check, sending ECA_BADTYPE with the
    // channel's real cid + record name (`vsend_err` uses
    // `pciu->cid`). READ_NOTIFY already returned above (its type
    // check is pre-lookup and silent), so reaching here with a
    // bad type means the deprecated READ command.
    // `LAST_BUFFER_TYPE = 38`.
    if requested_type > LAST_BUFFER_TYPE {
        let record_name = entry.target.rsrv_record_name();
        send_ca_error(
            writer,
            hdr,
            ECA_BADTYPE,
            entry.cid,
            record_name,
            state.client_minor_version(),
        )?;
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "READ with unsupported DBR type {} > LAST_BUFFER_TYPE \
             (matches C read_action INVALID_DB_REQ ECA_BADTYPE)",
            requested_type
        )));
    }

    // C `read_action` and `read_reply` frame the header from the
    // request before the access check and the get
    // (`camessage.c:622-631`, `:510-528`); a READ_NOTIFY autosize
    // stands for every element of the field.
    let item_count = match requested_count {
        0 if is_notify => entry.field_element_count,
        n => n,
    };
    if crate::server::frame::header_refused(
        requested_type,
        item_count,
        state.client_minor_version(),
    ) {
        return send_16k_array_client_err(
            writer,
            hdr,
            entry.refusal_channel(),
            if is_notify {
                UnloadedReply::ReadReply
            } else {
                UnloadedReply::Read
            },
            item_count,
            state.client_minor_version(),
        )
        .map(|()| ReadStep::Done);
    }

    // Type-state:
    // `state.current_access(sid)` is the only path to the
    // current rights. `require_read()` returns a witness on
    // success and an `AccessDenied` carrying the matching
    // ECA code on failure — no `if access ==` ad-hoc
    // comparison, no missing-entry default to argue about.
    let _read_grant = match state.current_access(sid).require_read() {
        Ok(g) => g,
        Err(denied) => {
            if is_notify {
                // C `read_notify_action` →
                // `read_reply` → `no_read_access_event`
                // (`rsrv/camessage.c:450-480`) builds a
                // CA_PROTO_READ_NOTIFY frame with the
                // ORIGINAL requested count and a
                // `dbr_size_n`-sized zero payload, abusing
                // `m_cid` to carry the ECA status. Pre-fix
                // Rust used `send_cmd_error` which always
                // emits `count = 0` + zero-byte payload — a
                // libca-style client validating callback
                // metadata saw the wrong shape for the same
                // no-read-access `caget` path. The helper
                // mirrors the C wire format.
                send_no_read_access_event(
                    writer,
                    entry.refusal_channel(),
                    StatusEvent {
                        cmd: CA_PROTO_READ_NOTIFY,
                        data_type: requested_type,
                        count: requested_count,
                        available: ioid,
                        eca_status: denied.eca_code(),
                    },
                    ReplyContext {
                        req_hdr: *hdr,
                        client_minor: state.client_minor_version(),
                    },
                )?;
            } else {
                // C `read_action` (`rsrv/camessage.c:636-642`)
                // sends `send_err(mp, ECA_NORDACCESS, client,
                // RECORD_NAME(pciu->dbch))` — i.e.
                // CA_PROTO_ERROR — for the deprecated
                // CA_PROTO_READ on read denial. Pre-fix Rust
                // silently returned, so a libca client saw a
                // timeout instead of the C error callback.
                // outer cid is `pciu->cid` per
                // `vsend_err` (camessage.c:162-165).
                let record_name = entry.target.rsrv_record_name();
                send_ca_error(
                    writer,
                    hdr,
                    denied.eca_code(),
                    entry.cid,
                    record_name,
                    state.client_minor_version(),
                )?;
            }
            return Ok(ReadStep::Done);
        }
    };

    let read = ReadRequest {
        hdr: *hdr,
        count: requested_count,
    };
    // PCAS `readAction` (`casStrmClient.cc:450-480`): a read the PV
    // answers now is replied to now; one it cannot — a no-cache
    // gateway GET, or a gateway PV still waiting for its first event
    // (`S_casApp_asyncCompletion`) — completes later through
    // `casAsyncReadIOI`, and the circuit serves its next request
    // meanwhile. A channel with a read still parked parks this one
    // too, so one channel's replies leave in request order. So does a read
    // behind a write of this client's that the stored value may not show yet.
    let refresh = state.own_writes.awaited(&entry.target);
    if !refresh && !state.parked_reads.holds(sid) {
        let minor = state.client_minor_version();
        if let Some(answered) = read_and_answer(writer, db, &read, entry.read_channel(), minor) {
            return answered.map(|()| ReadStep::Done);
        }
    }
    Ok(ReadStep::Park(Arc::new(ParkedRead {
        read,
        refresh,
        cid: entry.cid,
        target: entry.target.clone(),
        rights: entry.rights.clone(),
        filter_suffix: entry.filter_suffix.clone(),
        long_string_mode: entry.long_string_mode,
        field_element_count: entry.field_element_count,
        minor: state.minor.clone(),
        db: db.clone(),
        outbox: writer.clone(),
    })))
}

#[allow(clippy::too_many_arguments)] // the `delivery` model is the 8th
pub(crate) async fn dispatch_message(
    hdr: &CaHeader,
    payload: &[u8],
    state: &mut ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
    // Who delivers this circuit's monitors and async put callbacks: the async
    // server passes `AsyncSpawn` with its own executor, the blocking driver
    // `HandOff`.
    delivery: SubscriptionDelivery,
) -> CaResult<Dispatched> {
    // The "client version too old" (ECA_DEFUNCT) gate is not here: it is
    // `RecvAccumulator::next_message`'s, shared with the blocking driver.
    // C runs it at `camessage.c:2427` — before the alignment test at 2452 —
    // and it needs the receive buffer's drain bookkeeping
    // (`client->recvBytesToDrain`) to swallow the rest of the rejected
    // message. Running it here would put it after alignment, giving a
    // pre-V44 peer the V44+ peer's ECA_INTERNAL disconnect for the same
    // bytes.

    match hdr.cmmd {
        CA_PROTO_VERSION => {
            // C `tcp_version_action` (camessage.c:366-369): rejects
            // clients whose minor version < CA_MINIMUM_SUPPORTED_VERSION
            // (=4) with RSRV_ERROR, which tears the connection down.
            // Without this gate, an ancient client could complete the
            // VERSION handshake and proceed to CREATE_CHAN with a
            // wire format we no longer fully support — silently
            // diverging from C IOC behaviour.
            if !declares_supported_version(hdr) {
                return Err(epics_base_rs::error::CaError::Protocol(format!(
                    "unsupported CA minor version {} (matches C tcp_version_action drop)",
                    hdr.actual_count()
                )));
            }
            // C `tcp_version_action` (`rsrv/camessage.c:371-373`) drops
            // the connection (`return RSRV_ERROR`) when the client's
            // requested priority (`m_dataType`) exceeds
            // `CA_PROTO_PRIORITY_MAX` (= 99u in `caProto.h:71`). The
            // priority drives the IOC's per-client epicsThread
            // scheduling-priority assignment downstream, so a value
            // outside the legal 0..=99 range is rejected hard rather
            // than silently clamped.
            const CA_PROTO_PRIORITY_MAX: u16 = 99;
            if hdr.data_type > CA_PROTO_PRIORITY_MAX {
                return Err(epics_base_rs::error::CaError::Protocol(format!(
                    "VERSION priority {} > {} (matches C tcp_version_action drop)",
                    hdr.data_type, CA_PROTO_PRIORITY_MAX
                )));
            }
            // No reply: C's one VERSION is `rsrv_version_reply` at connect
            // (`caservertask.c:1525`), which each driver sends before its loop.
            state.minor.set(crate::protocol::declared_minor(hdr));
        }

        CA_PROTO_HOST_NAME => {
            // C `camessage.c::host_name_action` (line ~795 onward)
            // rejects HOST_NAME messages that arrive after the first
            // channel has been created — once the client claims any
            // channel, the host identity is fixed for the connection.
            // Reuse the same wire response: CA_PROTO_ERROR with
            // ECA_INTERNAL and a descriptive message.
            if !state.channels.is_empty() {
                send_ca_error(
                    writer,
                    hdr,
                    ECA_INTERNAL,
                    0xFFFF_FFFF,
                    "attempts to use protocol to set host name \
                     after creating first channel ignored by server",
                    state.client_minor_version(),
                )?;
                return Ok(Dispatched::Done);
            }
            // C `camessage.c:824-825`: `size = strnlen(pName, m_postsize)
            // + 1; if (size > 512 || size > m_postsize) reject`.
            // The second condition rejects payloads with no null
            // terminator within m_postsize bytes (strnlen returns
            // m_postsize, then +1 overflows). Rust's
            // `position(|&b| b == 0)` returns Some(idx) for
            // terminated names and `None` (mapped to payload.len())
            // for unterminated ones — check explicitly so we don't
            // silently accept unterminated names that C would
            // reject as "very long".
            let null_pos = payload.iter().position(|&b| b == 0);
            let end = null_pos.unwrap_or(payload.len());
            if null_pos.is_none() || end >= 512 {
                // C `host_name_action` (camessage.c:823-836): a name
                // longer than 511 bytes is a protocol violation —
                // send_err + return RSRV_ERROR (disconnect). The
                // post-claim freeze branch above returns RSRV_OK
                // (recoverable misuse), but the size cap is a
                // wire-malformation reject.
                log_request(state, hdr, "bad (very long) host name");
                send_ca_error(
                    writer,
                    hdr,
                    ECA_INTERNAL,
                    0xFFFF_FFFF,
                    "bad (very long) host name",
                    state.client_minor_version(),
                )?;
                return Err(epics_base_rs::error::CaError::Protocol(
                    "HOST_NAME exceeds 511-byte cap (matches C host_name_action RSRV_ERROR)".into(),
                ));
            }

            // C `host_name_action` (`camessage.c:797-878`) stores the
            // client-supplied name **unconditionally** — the whole of C's
            // gating is the `asCheckClientIP` early return above it
            // (`:839-843`), which this port models as a pinned identity.
            // So: hand the claim to `HostIdentity`, which takes it only if
            // the identity is not pinned to the peer address or an
            // mTLS-verified cert.
            //
            // This is C's trust model, quirk included: rsrv believes the
            // name and leaves verification to the operator, who is expected
            // to set `asCheckClientIP=1` on an untrusted network. A HOST()
            // rule in an .acf therefore grants exactly what it grants under
            // C. Pre-R7-16 the port defaulted to the peer IP behind a
            // fictitious `EPICS_CAS_USE_HOST_NAMES` knob (no such variable
            // exists anywhere in epics-base), so a `HOST(node)` HAG that
            // granted WRITE under C granted nothing here.
            let claimed = payload[..end].to_vec();
            if state.update_identity(|id| id.hostname.claim(claimed.clone())) {
                // Re-evaluate access rights for all existing channels.
                reeval_access_rights(state, writer);
            } else {
                let claimed = String::from_utf8_lossy(&claimed);
                tracing::debug!(
                    peer = %peer,
                    claimed_host = %claimed,
                    identity = %String::from_utf8_lossy(state.identity().hostname.as_bytes()),
                    "HOST_NAME ignored: identity is pinned (asCheckClientIP or mTLS)"
                );
                state.audit("host_name", "", &claimed, "ignored_pinned");
            }
        }

        CA_PROTO_CLIENT_NAME => {
            // C `camessage.c::client_name_action` rejects CLIENT_NAME
            // after the first channel has been created (line ~898).
            if !state.channels.is_empty() {
                send_ca_error(
                    writer,
                    hdr,
                    ECA_INTERNAL,
                    0xFFFF_FFFF,
                    "attempts to use protocol to set user name \
                     after creating first channel ignored by server",
                    state.client_minor_version(),
                )?;
                return Ok(Dispatched::Done);
            }
            // C `camessage.c:911-912`: same 512-byte cap as host
            // name, AND same null-termination requirement. C
            // computes `size = strnlen(pName, m_postsize) + 1`
            // then rejects on `size > m_postsize`, which catches
            // names with no null terminator within m_postsize
            // bytes. Match by treating "no null found" as a
            // reject.
            let null_pos = payload.iter().position(|&b| b == 0);
            let end = null_pos.unwrap_or(payload.len());
            if null_pos.is_none() || end >= 512 {
                // C `client_name_action` (camessage.c:910-923): same
                // 511-byte cap as host_name; send_err + RSRV_ERROR
                // (disconnect). Post-claim freeze branch returns
                // RSRV_OK; size cap returns RSRV_ERROR.
                log_request(state, hdr, "a very long user name was specified");
                send_ca_error(
                    writer,
                    hdr,
                    ECA_INTERNAL,
                    0xFFFF_FFFF,
                    "a very long user name was specified",
                    state.client_minor_version(),
                )?;
                return Err(epics_base_rs::error::CaError::Protocol(
                    "CLIENT_NAME exceeds 511-byte cap (matches C client_name_action RSRV_ERROR)"
                        .into(),
                ));
            }
            let raw = payload[..end].to_vec();
            let user = if raw.starts_with(b"cap:") {
                state.cap_token_user(&raw)
            } else {
                UserIdentity::Claimed(raw)
            };
            state.update_identity(|id| id.user = user);
            // Re-evaluate access rights for all existing channels
            reeval_access_rights(state, writer);
        }

        CA_PROTO_CREATE_CHAN => {
            // C `claim_ciu_action` (camessage.c:1204-1208): logged, circuit kept.
            if hdr.actual_postsize() <= 1 {
                log_request(state, hdr, crate::server::udp::EMPTY_PV_NAME);
                return Ok(Dispatched::Done);
            }
            // C `rsrv/camessage.c:1196` `claim_ciu_action` writes
            // `client->minor_version_number = mp->m_available;`
            // UNCONDITIONALLY, then rejects the channel outright if the
            // result is below 4.4 (`if (!CA_V44(...)) return RSRV_ERROR;`).
            // The protocol comment there is explicit: "The available field
            // is used (abused) here to communicate the minor version number
            // starting with CA 4.1. The field was set to zero prior to 4.1."
            // So a conformant libca client always carries its true version
            // in CREATE_CHAN `m_available` (== the VERSION `m_count` it
            // already handshook), and for such a client this upgrade-only
            // write is IDENTICAL to C's unconditional one — both leave the
            // negotiated version in place. The two differ only for a
            // non-conformant peer whose `m_available` is *lower* than the
            // version it handshook, where C downgrades-then-rejects and we
            // instead keep the handshook version; we deliberately do NOT
            // copy C's downgrade+reject for that malformed case (see the
            // 2026-07-01 R2-55 disposition). The upgrade path itself
            // (v4.4 handshake → v4.13 CREATE_CHAN) is applied here, which
            // downstream `CA_V49` extended-form framing (nElem >= 0xffff)
            // then honours; pre-fix Rust ignored `hdr.available` entirely,
            // so a peer using the upgrade pattern saw truncated large arrays.
            let claimed = crate::protocol::minor_from(hdr.available);
            if claimed > state.client_minor_version() {
                state.minor.set(claimed);
            }

            // C `claim_ciu_action` (`rsrv/camessage.c`) forces
            // `pName[mp->m_postsize - 1] = '\0'` after rejecting
            // `m_postsize <= 1`. Effect: an unterminated name of
            // exactly `postsize` non-NUL bytes is treated as a
            // `postsize - 1` byte name. Pre-fix Rust used all
            // `payload.len()` bytes on the unterminated path, so a
            // malformed peer could resolve a different name than
            // rsrv would.
            let scan_end = payload.len().saturating_sub(1);
            let end = payload[..scan_end]
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(scan_end);
            let client_cid = hdr.cid;
            let pv_name = &payload[..end];
            // C `claim_ciu_action` (`camessage.c:1211-1220`): a channel
            // `dbChannel_create` refuses is CREATE_CH_FAIL, and the sid is
            // claimed only after it succeeds (`casCreateChannel`).
            let (created, attached) = loop {
                let created = epics_base_rs::server::database::channel_io::channel_create(
                    db,
                    pv_name,
                    Some(peer),
                )
                .await;
                let created = match created {
                    Ok(channel) => channel,
                    Err(refusal) => {
                        let reason = match refusal {
                            CreateRefusal::NotFound
                            | CreateRefusal::Channel(ChannelCreateError::NotFound) => {
                                Some("not_found")
                            }
                            CreateRefusal::Channel(ChannelCreateError::Filter(_)) => {
                                Some("filter_parse_fail")
                            }
                            CreateRefusal::Refused => None,
                        };
                        refuse_create(writer, state, pv_name, client_cid, reason);
                        return Ok(Dispatched::Done);
                    }
                };
                let attached = attach(&created.target, epics_base_rs::server::pv::Attach::Channel);
                // Asked once attached: the CA gateway retires an idle PV in the
                // step that counts its channels, so a lookup before it can hand
                // out a PV that no attach after it may keep.
                match still_served(db, &created.target, pv_name, peer).await {
                    StillServed::Yes => break (created, attached),
                    StillServed::No => {
                        drop(attached);
                        refuse_create(writer, state, pv_name, client_cid, Some("not_found"));
                        return Ok(Dispatched::Done);
                    }
                    StillServed::Removed => {}
                }
            };
            let trap_channel =
                epics_base_rs::server::access_security::TrapWriteChannel::of_db_channel(
                    db, &created,
                );
            let epics_base_rs::server::database::channel_io::DbAccessChannel {
                target,
                filter_suffix,
                native_type: dbr_type,
                final_element_count: element_count,
                field_element_count,
                long_string_mode,
            } = created;

            // DoS guard: refuse new channels once an opt-in per-client
            // cap is hit, where C's `casCreateChannel` fails: after
            // `dbChannel_create`, with `RECORD_NAME(dbch)`
            // (`camessage.c:1233`). Default-unbounded (`None`) — C
            // `claim_ciu_action` imposes no per-client channel count
            // limit (see `ServerCaps`). When no cap is configured the
            // whole block is inert, so a legitimate large-fan-out client
            // (e.g. `caget` over thousands of PVs on one circuit) is never
            // refused at a fixed boundary.
            if let Some(cap) = state.caps.channels_per_client {
                // Pre-warning at 90% — fired once per crossing, not once per
                // CREATE_CHAN, to avoid log spam.
                let warn_threshold = (cap * 9) / 10;
                if !state.channel_limit_warned && state.channels.len() >= warn_threshold {
                    log_request(
                        state,
                        hdr,
                        &format!(
                            "approaching the channel limit: {} of {cap}",
                            state.channels.len()
                        ),
                    );
                    metrics::counter!("ca_server_channel_limit_warnings_total").increment(1);
                    state.channel_limit_warned = true;
                }
                if state.channels.len() >= cap {
                    metrics::counter!("ca_server_channel_limit_rejects_total").increment(1);
                    log_request(state, hdr, "no memory to create new channel");
                    // C parity: `claim_ciu_action` (rsrv/camessage.c:1225-1240)
                    // routes channel-allocation failure through
                    // `send_err(mp, ECA_ALLOCMEM, …)`, NOT
                    // CREATE_CH_FAIL. CREATE_CH_FAIL is reserved for the
                    // `dbChannel_create` (PV/field not found) branch
                    // (camessage.c:1211-1220). libca
                    // `exceptionRespAction` surfaces the ECA_ALLOCMEM
                    // status to the user-level callback so the client
                    // knows "server out of resources" vs CREATE_CH_FAIL's
                    // "PV does not exist on this server" — the existing
                    // Rust path conflated the two, leading clients to
                    // remove our address from their resolution cache on
                    // a transient server saturation. Per `vsend_err`'s
                    // switch, CA_PROTO_CREATE_CHAN falls to `default`
                    // and uses `0xffffffff` for `m_cid`.
                    send_ca_error(
                        writer,
                        hdr,
                        ECA_ALLOCMEM,
                        u32::MAX,
                        target.rsrv_record_name(),
                        state.client_minor_version(),
                    )?;
                    // C `claim_ciu_action` (camessage.c:1225-1240): when
                    // the server's channel-allocation pool is exhausted,
                    // send_err(ECA_ALLOCMEM) is followed by RSRV_ERROR
                    // which tears the connection down. The Rust per-
                    // client cap is the closest analogue: same root
                    // cause (this client requested more channels than
                    // the server is willing to hold) and the same
                    // ECA_ALLOCMEM wire byte. Match C by dropping the
                    // connection so a misbehaving client doesn't sit
                    // and spam CREATE_CHAN frames against a saturated
                    // cap; the next reconnect re-baselines.
                    return Err(epics_base_rs::error::CaError::Protocol(
                        "CREATE_CHAN per-client cap reached \
                             (matches C claim_ciu_action ECA_ALLOCMEM + RSRV_ERROR)"
                            .into(),
                    ));
                }
            }

            let rights = Arc::new(ChannelRights::new(state.rights.clone(), target.clone()));
            let access_level = rights.access().level();
            let access = ChannelRights::wire_bits(access_level);

            let sid = state.alloc_sid();
            let shared_name: Arc<[u8]> = pv_name.into();
            state.channels.insert(
                sid,
                ChannelEntry {
                    _counted: TableCount::channel(&state.stats),
                    target,
                    rights,
                    put_refused: AtomicBool::new(false),
                    cid: client_cid,
                    pv_name: shared_name.clone(),
                    filter_suffix: filter_suffix.clone(),
                    put_notify_slot: PutNotifySlot::default(),
                    long_string_mode,
                    trap_channel,
                    // The post-filter capacity computed above and
                    // announced in the CREATE_CHAN reply — the ceiling
                    // a later request's element count is clamped to.
                    final_element_count: element_count,
                    field_element_count,
                    subscriptions: Vec::new(),
                    writes: Vec::new(),
                    _attached: attached,
                },
            );
            state.advertised_access.insert(sid, access_level);

            let mut ar = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
            ar.cid = client_cid;
            ar.available = access;

            // C `claim_ciu_reply` (camessage.c:1157-1164): clients
            // whose minor version is below CA_V49 (= 9) cannot parse
            // extended-form headers. For those peers, `nElem` is
            // capped at 0xfffe so the CREATE_CHAN reply stays in
            // normal-form (16-byte) layout; V4.9+ clients receive
            // the true count via the extended header.
            let nelem = if state.client_minor_version() < 9 && element_count >= 0xffff {
                0xfffe
            } else {
                element_count
            };
            let mut resp = CaHeader::new(CA_PROTO_CREATE_CHAN);
            resp.data_type = dbr_type.ca_wire_type();
            resp.cid = client_cid;
            resp.available = sid;
            resp.set_payload_size(0, nelem, state.client_minor_version())
                .expect("nelem is capped at 0xfffe for pre-V49 clients above");

            // Two independent, complete frames (ACCESS_RIGHTS then
            // CREATE_CHAN); push in order. FIFO drain preserves the
            // access-rights-before-create ordering C emits.
            writer.push(ar.to_bytes().to_vec());
            writer.push(resp.to_bytes_extended().to_vec());

            let result = match access_level {
                AccessLevel::NoAccess => "denied",
                _ => "ok",
            };
            state.audit("create_chan", pv_name, "", result);

            // Notify subscribers (e.g. ca_gateway tracking PV → client
            // attachments for `Active`/`Inactive` state transitions).
            // `cid` is included so consumers can refcount per
            // (peer, pv_name, cid) — same client opening N channels
            // to the same PV must increment N times.
            if let Some(tx) = &conn_events {
                let _ = tx.send(ServerConnectionEvent::ChannelCreated {
                    peer,
                    pv_name: shared_name,
                    cid: client_cid,
                });
            }
        }

        CA_PROTO_READ | CA_PROTO_READ_NOTIFY => match on_read(hdr, state, db, writer)? {
            ReadStep::Done => {}
            ReadStep::Park(read) => state.park_read(&delivery, hdr.cid, read).await,
        },

        CA_PROTO_WRITE | CA_PROTO_WRITE_NOTIFY => {
            start_reply_owner(hdr, state, writer, &delivery);
            let outcome = serve_write_head(hdr, payload, state, db, writer).await?;
            return Ok(finish_write(outcome, state, writer, &delivery));
        }

        CA_PROTO_EVENT_ADD => {
            on_event_add(hdr, payload, state, writer, peer, conn_events, &delivery)?
        }

        CA_PROTO_EVENT_CANCEL => on_event_cancel(hdr, state, writer, peer, conn_events)?,

        CA_PROTO_EVENTS_OFF | CA_PROTO_EVENTS_ON => {
            // C `db_event_flow_ctrl_mode_on/off` on this circuit's event user
            // (`camessage.c:425-440`). Under EVENTS_OFF each post replaces the
            // monitor's last queued entry in place and readers suspend once the
            // queue holds no duplicates — the queue owns both rules.
            if hdr.cmmd == CA_PROTO_EVENTS_OFF {
                state.event_user.flow_ctrl_on();
            } else {
                state.event_user.flow_ctrl_off();
            }
        }

        CA_PROTO_READ_SYNC => {
            // C `read_sync_reply` (camessage.c:2053-2067): server
            // echoes the request header back with cmmd=CA_PROTO_READ_SYNC,
            // m_postsize=0, and the request's m_dataType / m_count /
            // m_cid / m_available preserved. libca client treats this
            // as ECHO (`cac.cpp:72-73`: "legacy READ_SYNC used as
            // echo with legacy server" — dispatched through
            // echoRespAction). Without the reply, a client using
            // READ_SYNC as a keepalive probe (legacy V3 / pre-V4.3
            // protocol behavior) sees no response and may trigger
            // its connection-timeout watchdog.
            //
            // The outer batched flush still fires, so any prior queued
            // responses ship along with this echo — preserving the
            // barrier semantic. Pre-fix Rust silently no-op-ed; this
            // restores wire parity.
            let Ok(frame) = copy_in_header(
                CA_PROTO_READ_SYNC,
                hdr.data_type,
                hdr.actual_count(),
                hdr.cid,
                hdr.available,
                &[],
                state.client_minor_version(),
            ) else {
                // `read_sync_reply` (`camessage.c:2057-2062`).
                return Err(epics_base_rs::error::CaError::Protocol(format!(
                    "READ_SYNC count {} needs an extended header (C read_sync_reply RSRV_ERROR)",
                    hdr.actual_count()
                )));
            };
            writer.push(frame);
        }

        CA_PROTO_ECHO => {
            // C `tcp_echo_action` (`rsrv/camessage.c:405-420`) echoes
            // the *full* request back to the client — same m_cmmd,
            // m_postsize, m_dataType, m_count, m_cid, m_available, and
            // the m_postsize-byte payload. Real clients (libca
            // `tcpiiu::echoRequest`) issue zero-payload echos with
            // every field zero, in which case our previous
            // `CaHeader::new(CA_PROTO_ECHO).to_bytes()` happened to be
            // byte-identical to C. But a diagnostic / probe client
            // that sends ECHO with a marker payload (e.g. to measure
            // RTT or to verify the server isn't a TCP transparent
            // proxy) gets a stripped, all-zero reply from us — wire
            // divergence that breaks the documented round-trip
            // semantics.
            //
            // Abort-safety: header and payload are ONE frame in a single
            // `push`, so a `send_timeout` cancel can never enqueue an orphan
            // header for the connection loop to write.
            //
            // A pre-V49 client's 16-bit count of 0xffff needs the extended
            // form it cannot parse; C sends nothing and keeps the circuit
            // (`camessage.c:411-419`).
            if let Ok(frame) = copy_in_header(
                CA_PROTO_ECHO,
                hdr.data_type,
                hdr.actual_count(),
                hdr.cid,
                hdr.available,
                payload,
                state.client_minor_version(),
            ) {
                writer.push(frame);
            }
        }

        CA_PROTO_SEARCH => {
            // C `search_reply_tcp` (`camessage.c:2238-2241`) gates on the
            // SEARCH frame's own `m_count` and answers `RSRV_ERROR`, which
            // tears the circuit down. The searcher's version rides in the
            // frame because a SEARCH is not bound to the handshake that
            // opened the circuit; reading the negotiated version here served
            // an ancient searcher a v4.13 reply it cannot parse whenever some
            // other peer's handshake had raised the circuit.
            if !declares_supported_version(hdr) {
                return Err(epics_base_rs::error::CaError::Protocol(format!(
                    "TCP SEARCH declaring minor {} (< {CA_MINIMUM_SUPPORTED_VERSION}) — \
                     C search_reply_tcp RSRV_ERROR parity",
                    hdr.actual_count()
                )));
            }
            // C `search_reply_tcp` (rsrv/camessage.c:2246-2250) rejects
            // SEARCH whose `m_postsize <= 1` with `log_header` and returns
            // RSRV_OK, so an empty-name SEARCH burst cannot drive
            // `db.has_name("")` per frame nor a NOT_FOUND reply.
            if hdr.postsize <= 1 {
                log_request(state, hdr, crate::server::udp::EMPTY_PV_NAME);
                return Ok(Dispatched::Done);
            }
            // C `search_reply_tcp` forces NUL at postsize-1.
            let scan_end = payload.len().saturating_sub(1);
            let end = payload[..scan_end]
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(scan_end);
            let pv_name = &payload[..end];

            // Thread the connection peer into the existence check just
            // like TCP CREATE_CHANNEL (`find_entry_from(.., Some(peer))`)
            // and UDP SEARCH (`has_name_from(.., Some(src))`). Without it
            // the CA gateway resolver received `peer: None` and skipped
            // host-scoped `.pvlist` `DENY FROM host` admission, so a denied
            // host's TCP SEARCH could resolve (and lazily instantiate) a
            // PV the pvlist forbids — parity with C `pvExistTest` passing
            // the client host to `gateAs::findEntry`.
            let (tcp_port, minor) = (state.tcp_port, state.client_minor_version());
            let found = match db.search(pv_name, Some(peer)) {
                NameSearch::Answered(found) => found,
                lookup => {
                    let known = db.has_name_no_resolve(pv_name);
                    match state.searches.look_up(lookup, known, hdr, peer, pv_name) {
                        LookUp::Answered(found) => found,
                        LookUp::Waits(search) => {
                            #[cfg(tokio_backend)]
                            if let Some(reactor) = delivery.spawn_on() {
                                let hdr = *hdr;
                                let answer =
                                    move |found| search_answer_tcp(&hdr, found, tcp_port, minor);
                                state
                                    .searches
                                    .spawn(reactor, search, answer, writer.clone());
                                return Ok(Dispatched::Done);
                            }
                            let Some((found, _)) = search.resolve().await else {
                                return Ok(Dispatched::Done);
                            };
                            found
                        }
                        LookUp::Dropped => return Ok(Dispatched::Done),
                    }
                }
            };
            if let Some(frame) = search_answer_tcp(hdr, found, tcp_port, minor) {
                writer.push(frame);
            }
        }

        CA_PROTO_CLEAR_CHANNEL => {
            let sid = hdr.cid;
            let cid = hdr.available;
            // C `clear_channel_reply` (camessage.c:1883-1887)
            // disconnects on a bad SID via `logBadId` + RSRV_ERROR;
            // `logBadId` emits an ECA_INTERNAL "Bad Resource ID" frame
            // (cid=0xFFFFFFFF) flushed before the close. Channels in this
            // Rust state are per-client by construction, so the "foreign
            // channel" sub-case of the C check (`pciu->client != client`)
            // can't happen — the only failure mode is unknown SID.
            // Pre-fix Rust silently skipped without disconnecting,
            // so a probing peer could send CLEAR_CHANNEL on random
            // SIDs indefinitely.
            if !state.channels.contains_key(&sid) {
                if let Some(refusal) = retired_refusal(state, sid) {
                    return answer_pcas_refusal(writer, hdr, state, refusal)
                        .map(|()| Dispatched::Done);
                }
                send_bad_resource_id(writer, hdr, LogBadId::ClearChannel, state)?;
                return Err(epics_base_rs::error::CaError::Protocol(format!(
                    "CLEAR_CHANNEL on unknown SID {} (matches C clear_channel_reply logBadId + RSRV_ERROR)",
                    sid
                )));
            }
            if let Some(entry) = destroy_channel(state, sid, peer, conn_events) {
                let Ok(frame) = copy_in_header(
                    CA_PROTO_CLEAR_CHANNEL,
                    hdr.data_type,
                    hdr.actual_count(),
                    sid,
                    cid,
                    &[],
                    state.client_minor_version(),
                ) else {
                    // `clear_channel_reply` (`camessage.c:1912-1917`); the
                    // teardown takes the rest of the circuit's channels.
                    return Err(epics_base_rs::error::CaError::Protocol(format!(
                        "CLEAR_CHANNEL count {} needs an extended header (C clear_channel_reply \
                         RSRV_ERROR)",
                        hdr.actual_count()
                    )));
                };
                // C frees the put-callback, flushes the event task's extra
                // labor and only then commits this, on the receive thread
                // (`camessage.c:1889`, `:1906`, `:1911`): a WRITE_NOTIFY
                // answered first goes out first, and nothing read after the
                // CLEAR_CHANNEL is answered ahead of it.
                if let Some(settled) = entry.put_notify_slot.flush() {
                    return Ok(Dispatched::Postponed(Blocked::Flush(settled, frame)));
                }
                writer.push(frame);
            }
        }

        _ => {
            // The arms above are every `is_legal_tcp_command` opcode and the
            // receive gate tears down the rest, so only a routing table that
            // fell behind the protocol lands here; C has no such opcode, and
            // its answer to any unhandled one is `bad_tcp_cmd_action`.
            return Err(refuse_bad_tcp_command(
                writer,
                hdr,
                peer,
                state.channel_addr(hdr.cid),
                state.client_minor_version(),
            ));
        }
    }

    Ok(Dispatched::Done)
}

/// The tail of the WRITE / WRITE_NOTIFY arm of [`dispatch_message`], after
/// [`start_reply_owner`] and the head ([`serve_write_head`], or
/// [`resume_write`] for the put callback a [`Blocked::PutNotify`] held); a
/// driver that runs those itself finishes here. Small so it inlines: out of
/// line, or as an async wrapper around the head, it costs every WRITE 80-130
/// instructions of copying the outcome.
#[inline]
pub(crate) fn finish_write(
    outcome: WriteHeadOutcome,
    state: &mut ClientState,
    writer: &Outbox,
    delivery: &SubscriptionDelivery,
) -> Dispatched {
    match outcome {
        WriteHeadOutcome::Done => Dispatched::Done,
        WriteHeadOutcome::Postponed(blocked) => Dispatched::Postponed(blocked),
        WriteHeadOutcome::AsyncPending(pending) => {
            hand_off_write_completion(pending, state, writer, delivery);
            Dispatched::Done
        }
    }
}

/// Registration and the ECA_PUTCBINPROG rule both live in the head; all this
/// owes the put callback is to have its end take its place among the
/// circuit's answers ([`DeferredWrite::watch`]). Out of line so that
/// [`finish_write`] stays small.
#[inline(never)]
fn hand_off_write_completion(
    pending: PendingWriteNotify,
    state: &mut ClientState,
    writer: &Outbox,
    delivery: &SubscriptionDelivery,
) {
    if let Some(reactor) = delivery.spawn_on() {
        state.start_circuit_monitors(writer, reactor);
    }
    let Some(entry) = state.channels.get_mut(&pending.sid) else {
        return;
    };
    let route = pending.reply.route();
    let write = DeferredWrite::new(pending);
    entry.writes.retain(ChannelWrite::is_owed);
    entry.writes.push(ChannelWrite(write.clone()));
    write.watch(&state.put_answers(writer), route);
}

/// The EVENT_ADD arm of [`dispatch_message`]; a driver may call it directly
/// for that opcode. A subscription to a destroyed channel is answered by the
/// sweep the destruction's wake-up runs.
pub(crate) fn on_event_add(
    hdr: &CaHeader,
    payload: &[u8],
    state: &mut ClientState,
    writer: &Outbox,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
    delivery: &SubscriptionDelivery,
) -> CaResult<()> {
    if let Some(reactor) = delivery.spawn_on() {
        state.start_circuit_monitors(writer, reactor);
    }
    if let SubscriptionOutcome::Installed { mask } =
        register_subscription(hdr, payload, state, writer)?
        && let Some(tx) = conn_events
    {
        let pv_name = state
            .channels
            .get(&hdr.cid)
            .map(|e| e.pv_name.clone())
            .unwrap_or_default();
        let _ = tx.send(ServerConnectionEvent::SubscriptionOpened {
            peer,
            pv_name,
            sub_id: hdr.available,
            mask,
        });
    }
    Ok(())
}

/// The EVENT_CANCEL arm of [`dispatch_message`]; a driver may call it directly
/// for that opcode.
pub(crate) fn on_event_cancel(
    hdr: &CaHeader,
    state: &mut ClientState,
    writer: &Outbox,
    peer: SocketAddr,
    conn_events: Option<&broadcast::Sender<ServerConnectionEvent>>,
) -> CaResult<()> {
    cancel_subscription_reply(hdr, state, writer)?;
    if let Some(tx) = conn_events {
        let pv_name = state
            .channels
            .get(&hdr.cid)
            .map(|e| e.pv_name.clone())
            .unwrap_or_default();
        let _ = tx.send(ServerConnectionEvent::SubscriptionClosed {
            peer,
            pv_name,
            sub_id: hdr.available,
        });
    }
    Ok(())
}

/// The WRITE arm of [`dispatch_message`] for a held put callback's head, as its
/// own future: awaited inline, it grows `handle_client`'s and every request
/// pays for that.
#[cfg(tokio_backend)]
async fn resume_dispatch(
    hdr: &CaHeader,
    payload: &[u8],
    put: AdmittedPut,
    state: &mut ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
    delivery: SubscriptionDelivery,
) -> CaResult<Dispatched> {
    start_reply_owner(hdr, state, writer, &delivery);
    let outcome = resume_write(hdr, payload, put, state, db, writer).await?;
    Ok(finish_write(outcome, state, writer, &delivery))
}

/// A WRITE_NOTIFY's Completion is staged by the circuit's event consumer
/// ([`EventUser::post_reply`]), so the async server starts it before the head
/// can post one. The blocking driver's event thread always runs.
///
/// [`EventUser::post_reply`]: epics_base_rs::server::event_queue::EventUser::post_reply
pub(crate) fn start_reply_owner(
    hdr: &CaHeader,
    state: &mut ClientState,
    writer: &Outbox,
    delivery: &SubscriptionDelivery,
) {
    if hdr.cmmd == CA_PROTO_WRITE_NOTIFY {
        if let Some(reactor) = delivery.spawn_on() {
            state.start_circuit_monitors(writer, reactor);
        }
    }
}

/// A wire `data_type` that a `CA_PROTO_WRITE` / `CA_PROTO_WRITE_NOTIFY` may
/// legally carry, split by what this server can do with it.
///
/// The out-of-range case is deliberately not a variant: [`Self::classify`]
/// returns `None` for it, so a value of this type only exists once the frame
/// has passed C's protocol bound and the circuit is no longer at risk.
///
/// C's bound is `LAST_BUFFER_TYPE` (= `DBR_CLASS_NAME`, 38), applied in
/// `write_notify_action` (`rsrv/camessage.c:1647`, spelled `m_dataType >
/// LAST_BUFFER_TYPE` at the pin and `INVALID_DB_REQ` after `4128a7c07`) and by
/// `caNetConvert` (`ca/src/client/convert.cpp:1421`) on the `write_action`
/// path. Anything above it is a protocol violation and RSRV drops the circuit;
/// anything at or below it keeps the circuit whatever the put then does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AcceptedWriteType {
    /// 0..=6 — a native DBR the payload decoder converts directly.
    Native(DbFieldType),
    /// 7..=34 — a value preceded by metadata (`DBR_STS_*`, `DBR_TIME_*`,
    /// `DBR_GR_*`, `DBR_CTRL_*`), carrying the base native type it decodes to.
    ///
    /// On `CA_PROTO_WRITE` C writes these: `dbChannel_put`
    /// (`db/db_access.c:820`) skips the metadata header and puts the `.value`
    /// member, discarding the status/severity/timestamp the client sent —
    /// which are unwritable by any path anyway (`.TIME` is `DBF_NOACCESS`,
    /// `STAT`/`SEVR`/`UTAG` are `SPC_NOMOD`). On `CA_PROTO_WRITE_NOTIFY` even
    /// C fails the put: `mapOldType` (`db_access.c:986-1023`) maps only the native
    /// types and returns -1 for these, which `db_put_process` turns into
    /// `notifyError` → `ECA_PUTFAIL`.
    Compound,
    /// 35/36 (`DBR_PUT_ACKT`, `DBR_PUT_ACKS`): an acknowledgement of the
    /// record's alarm, whichever field the channel names, as C `dbPut`
    /// dispatches on the request type (`dbAccess.c:1333-1336`).
    AlarmAck(epics_base_rs::server::record::AlarmAck),
    /// 37/38 (`DBR_STSACK_STRING`, `DBR_CLASS_NAME`) — inside C's protocol
    /// bound but outside `dbChannel_put`'s switch, so its `default:` arm
    /// returns -1 and the put fails on both opcodes.
    MetadataOnly,
}

/// The text of the error a write the access check refused carries: rsrv's
/// record name (camessage.c:741-750), pcas's fixed string
/// (casStrmClient.cc:1067-1077).
fn write_denied_text(target: &ChannelTarget) -> &[u8] {
    match target {
        ChannelTarget::SimplePv(_) => b"write access denied",
        ChannelTarget::RecordField { record, .. } => record.name(),
    }
}

/// The status a simple PV's server fails a put of `data_type` with before the
/// PV sees the value: pcas `write()` refuses every buffer with a metadata
/// header (`dbr_value_offset`, casStrmClient.cc:2419-2422), and ca-gateway's
/// `write()` a class name (gateVc.cc:1446-1458).
fn simple_pv_refusal(data_type: u16) -> Option<epics_base_rs::error::DbStatus> {
    use epics_base_rs::error::DbStatus;
    use epics_base_rs::types::{
        DBR_CLASS_NAME, DBR_CTRL_DOUBLE, DBR_STS_STRING, DBR_STSACK_STRING,
    };
    match data_type {
        DBR_STS_STRING..=DBR_CTRL_DOUBLE | DBR_STSACK_STRING => Some(DbStatus::CAS_BAD_TYPE),
        DBR_CLASS_NAME => Some(DbStatus::CAS_APP_NO_SUPPORT),
        _ => None,
    }
}

impl AcceptedWriteType {
    /// `None` for a `data_type` above C's `LAST_BUFFER_TYPE` — the caller must
    /// answer `ECA_BADTYPE` and drop, as RSRV does.
    fn classify(data_type: u16) -> Option<Self> {
        if let Ok(native) = DbFieldType::from_u16(data_type) {
            return Some(Self::Native(native.wire_carrier()));
        }
        use epics_base_rs::server::record::AlarmAck;
        match data_type {
            epics_base_rs::types::DBR_PUT_ACKT => return Some(Self::AlarmAck(AlarmAck::Transient)),
            epics_base_rs::types::DBR_PUT_ACKS => return Some(Self::AlarmAck(AlarmAck::Severity)),
            _ => {}
        }
        if data_type > epics_base_rs::types::LAST_BUFFER_TYPE {
            return None;
        }
        // `native_type_for_dbr` names a base type for every code up to the
        // bound, so the upper limit — not the lookup — is what separates the
        // types `dbChannel_put` writes from the ones it drops into `default:`.
        Some(match epics_base_rs::types::native_type_for_dbr(data_type) {
            Ok(_) if data_type <= epics_base_rs::types::DBR_CTRL_DOUBLE => Self::Compound,
            _ => Self::MetadataOnly,
        })
    }

    /// The value this WRITE payload puts, in the carrier `dbChannel_put`
    /// gives it. `None` for [`Self::MetadataOnly`]: those buffers carry no
    /// value member.
    ///
    /// Both arms take the carrier from
    /// [`DbFieldType::wire_carrier`](epics_base_rs::types::DbFieldType::wire_carrier)
    /// — `classify` composes it for the native codes and `decode_dbr` for
    /// the compound ones — so the CHAR row cannot answer differently here
    /// than it does on the client's read and monitor paths.
    ///
    /// That row is where C's two maps disagree: `dbChannel_put`
    /// (`db/db_access.c:820-983`) puts `oldDBR_CHAR` — and each of its
    /// `STS_`/`TIME_`/`GR_`/`CTRL_` compounds, and `mapOldType` (`:986-1023`) on
    /// the WRITE_NOTIFY path — as `DBR_UCHAR`, so the widening row it
    /// reaches is `putUcharLong` (`dbConvert.c`, `PUT` body
    /// `*pdst = (typeb) *psrc`) and 0xC8 widens to 200; the signed
    /// `putCharLong` is unreachable from CA.
    fn decode(self, data_type: u16, payload: &[u8], count: usize) -> Option<CaResult<EpicsValue>> {
        Some(match self {
            Self::Native(native) => EpicsValue::from_bytes_array(native, payload, count),
            // C `dbChannel_put`'s per-type arms are a header skip plus a put
            // of the base type. `decode_dbr` performs exactly that skip — one
            // owner for the compound layouts, shared with the read/monitor
            // path, and bounds-checked where C casts the struct unchecked.
            Self::Compound => epics_base_rs::types::decode_dbr(data_type, payload, count)
                .map(|snapshot| snapshot.value),
            Self::AlarmAck(_) => EpicsValue::from_bytes_array(DbFieldType::Short, payload, count),
            Self::MetadataOnly => return None,
        })
    }
}

/// What the put stage does with a frame that has cleared both gates.
///
/// Both variants are *put results*, reached only after the trap-write bracket
/// is armed: C runs `asTrapWriteWithData` before `dbChannel_put` /
/// `dbProcessNotify` unconditionally (`rsrv/camessage.c:768-773`, `:1745-1752`), so
/// a put-log listener sees the attempt whether or not the buffer type has a
/// put arm. Deciding refusal *here* rather than at the type gate is what keeps
/// that bracket around it.
enum PutPlan {
    /// Hand `write` to the record or PV. The decoded value carries its own
    /// native type — the buffer's own for a native put, the compound buffer's
    /// base type once `decode_dbr` has skipped its metadata header — so no
    /// separate type travels with it.
    Write {
        write: epics_base_rs::server::pv::PvWrite,
    },
    /// `dbChannel_put` has no arm for this buffer type, so the put fails with
    /// `ECA_PUTFAIL` on either opcode. `logged_value` is what the put-log
    /// renders: C hands `asTrapWriteWithData` the converted payload, which
    /// carries a value for a compound buffer and none for the metadata-only
    /// types.
    Refuse { logged_value: Option<EpicsValue> },
    /// A simple PV's put fails with this status before the PV sees the
    /// value ([`simple_pv_refusal`]).
    Fail(epics_base_rs::error::DbStatus),
}

/// The shared synchronous head of `CA_PROTO_WRITE` / `CA_PROTO_WRITE_NOTIFY`.
///
/// This is the whole wire path both front-ends run in ONE copy: the SID /
/// DBR-type / write-access gates (in the C-observable order per opcode), the
/// alarm-acknowledge (ACKT/ACKS) branch, the payload conversion, the
/// trap-write bracket, the database/PV write, and every synchronous reply or
/// error frame. It drives the write to the point C `dbProcessNotify` forks
/// sync-vs-async and returns that fork as a typed [`WriteHeadOutcome`]:
///
/// * [`WriteHeadOutcome::Done`] — fully handled; any reply/error is already
///   queued to `writer` (sync WRITE_NOTIFY reply, fire-and-forget WRITE,
///   ACKT/ACKS, and all refusal/error frames).
/// * [`WriteHeadOutcome::AsyncPending`] — a WRITE_NOTIFY whose record chain is
///   still running. The caller watches it ([`DeferredWrite::watch`]), and the
///   circuit's event consumer answers it once it has ended. The message
///   thread MUST NOT block on `rx` — C `camsgtask` never waits for the
///   put-callback it just forked.
/// * [`WriteHeadOutcome::Postponed`] — the PV, or a PREDECESSOR put-callback
///   still busy on the same channel ([`PutNotifySlot::serialize`], C's
///   `blockSem`), holds the request before its first side effect. The caller
///   waits it out with the client let go, then calls this again for the PV
///   ([`Blocked::Pv`]) and [`resume_write`] for the put callback.
///
/// `state` is borrowed shared: the per-channel `put_notify_slot` is `Arc`-
/// backed, so the supersede/install of an in-flight put-callback needs no
/// `&mut`.
pub(crate) async fn serve_write_head(
    hdr: &CaHeader,
    payload: &[u8],
    state: &ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
) -> CaResult<WriteHeadOutcome> {
    let sid = hdr.cid;
    let ioid = hdr.available;
    let is_notify = hdr.cmmd == CA_PROTO_WRITE_NOTIFY;

    // A simple PV's channel is PCAS's, which verifies the request before
    // anything else (`writeAction`, `writeNotifyAction`).
    if let Err(refusal) = pcas_verify_request(state, hdr, false) {
        return answer_pcas_refusal(writer, hdr, state, refusal).map(|()| WriteHeadOutcome::Done);
    }

    // C `write_action` (`rsrv/camessage.c:735-739`) and
    // `write_notify_action` (`camessage.c:1641-1645`) call
    // `MPTOPCIU(mp)` BEFORE any DBR-type check, so a bad SID
    // path goes through `logBadId` + RSRV_ERROR — emitting the
    // ECA_INTERNAL "Bad Resource ID" frame (cid=0xFFFFFFFF)
    // regardless of whether the type is also invalid. Pre-fix
    // Rust ran the type check first and emitted an ECA_BADTYPE
    // error frame for the SID+type combo where rsrv sends the
    // bad-SID ECA_INTERNAL frame instead. Reorder to match C.
    let entry = match state.channels.get(&sid) {
        Some(e) => e,
        None => {
            // Same C logBadId + RSRV_ERROR family as the
            // ACKT/ACKS branch above and the READ branch: an
            // ECA_INTERNAL "Bad Resource ID" frame (cid=0xFFFFFFFF)
            // is buffered then flushed ahead of the disconnect.
            send_bad_resource_id(
                writer,
                hdr,
                if is_notify {
                    LogBadId::WriteNotify
                } else {
                    LogBadId::Write
                },
                state,
            )?;
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "WRITE on unknown SID {} (matches C write_action logBadId + RSRV_ERROR)",
                sid
            )));
        }
    };
    // channel-scoped CA_PROTO_ERROR replies must echo
    // `pciu->cid` (the CLIENT cid the libca peer allocated),
    // not the server-side SID we received in `hdr.cid`. C
    // `vsend_err` (`rsrv/camessage.c:150-160`) looks up the
    // `channel_in_use` and uses its `cid` field for the outer
    // error header.
    let entry_cid = entry.cid;

    // Post-#934 (epics-base 4128a7c07) BOTH opcodes gate the TYPE first,
    // then clamp `m_count` to `dbChannelFinalElements`, then cross-check
    // `dbr_size_n(m_dataType, m_count)` against `m_postsize`; only the
    // reply shapes and the size-vs-access order still differ:
    //
    // * `write_notify_action`: type (`putNotifyErrorReply` ECA_BADTYPE →
    //   RSRV_ERROR/drop), clamp, access (ECA_NOWTACCESS → RSRV_OK/keep),
    //   size cross-check (silent RSRV_ERROR/drop).
    // * `write_action`: type (`log_header` only — SILENT RSRV_ERROR/drop;
    //   #934 moved this ahead of the access gate, which pre-#934 ran
    //   first with no standalone type check), clamp, size cross-check
    //   (silent RSRV_ERROR/drop), access (ECA_NOWTACCESS → RSRV_OK/keep).
    //
    // The observable both-fail case therefore inverted with #934: a
    // deprecated WRITE carrying a bad type to a channel the peer cannot
    // write is now a silent drop, not ECA_NOWTACCESS + keep.
    //
    // A type-state WRITE gate: `current_access` is the only path to the
    // rights; the witness ensures the matching ECA code reaches the wire.
    let wire_type = match AcceptedWriteType::classify(hdr.data_type) {
        Some(t) => t,
        None => {
            // A peer sending a DBR above `LAST_BUFFER_TYPE` has a
            // corrupted dispatcher or is probing, so C drops. A compound
            // type is BELOW that bound and therefore never reaches here.
            log_request(
                state,
                hdr,
                if is_notify {
                    "bad put notify data type"
                } else {
                    "bad put data type"
                },
            );
            if is_notify {
                // C `putNotifyErrorReply` (camessage.c:1482-1502)
                // preserves `m_dataType`/`m_count` from the request —
                // the count is pre-clamp here, as in C.
                send_put_notify_response(
                    &state.put_answers(writer),
                    NotifyReplyKind::Error,
                    hdr.data_type,
                    hdr.actual_count(),
                    ECA_BADTYPE,
                    ioid,
                    ReplyContext {
                        req_hdr: *hdr,
                        client_minor: state.client_minor_version(),
                    },
                )?;
            }
            // `write_action` sends nothing after its `log_header`.
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "{} with unsupported DBR type {} (matches C INVALID_DB_REQ RSRV_ERROR)",
                if is_notify { "WRITE_NOTIFY" } else { "WRITE" },
                hdr.data_type
            )));
        }
    };

    // #934 count clamp. C mutates `mp->m_count` in place, so the size
    // cross-check, the payload decode, the DB put and every later reply
    // echo all see the clamped count.
    let mut write_count = hdr.actual_count();
    if write_count > entry.final_element_count {
        write_count = entry.final_element_count;
    }

    // `dbr_size_n(m_dataType, m_count)` vs `m_postsize` (`payload` is
    // the postsize-long buffer). The count reaches the sizer unclamped:
    // `dbr_size_n`'s special arm is `(COUNT) < 0` (`db_access.h:533-534`)
    // and `mp->m_count` is unsigned, so a zero-length array write sizes
    // `dbr_size[t] + (0-1)*dbr_value_size[t]` = 0 and passes against an
    // empty payload. Clamping to one element instead made every
    // `caput -a PV 0` a short frame, and a short frame is RSRV_ERROR —
    // the port dropped the circuit where C accepts the put.
    //
    // Scalar DBR_STRING is checked for a NUL within the received bytes
    // instead (camessage.c:761-766, :1696-1701 @8f5015b66): libca frames it
    // as `CA_MESSAGE_ALIGN(strlen + 1)` (comQueSend.cpp:332-341), not 40
    // bytes.
    let size_check = || -> CaResult<()> {
        if hdr.data_type == epics_base_rs::types::DBR_STRING && write_count == 1 {
            if payload.contains(&0) {
                return Ok(());
            }
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "scalar DBR_STRING payload of {} bytes has no NUL \
                 (matches C epicsStrnLen >= m_postsize RSRV_ERROR)",
                payload.len()
            )));
        }
        let native = epics_base_rs::types::native_type_for_dbr(hdr.data_type)?;
        let size =
            epics_base_rs::types::dbr_buffer_size(hdr.data_type, native, write_count as usize);
        if size > payload.len() {
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "WRITE payload {} bytes < dbr_size_n {} for type {} count {} \
                 (matches C size > m_postsize silent RSRV_ERROR)",
                payload.len(),
                size,
                hdr.data_type,
                write_count
            )));
        }
        Ok(())
    };

    let write_grant = if is_notify {
        let write_grant = match state.put_access(sid) {
            Ok(g) => g,
            Err(denied) => {
                // route through the refinement helper so
                // large-array put-callbacks refused by ACF carry
                // the extended-form count instead of the u16
                // marker. The echoed type is the REQUEST's
                // (`putNotifyErrorReply` preserves `m_dataType`,
                // camessage.c:1482-1502); the count is the CLAMPED
                // one — C reads the mutated `mp->m_count`.
                send_put_notify_response(
                    &state.put_answers(writer),
                    NotifyReplyKind::Error,
                    hdr.data_type,
                    write_count,
                    denied.eca_code(),
                    ioid,
                    ReplyContext {
                        req_hdr: *hdr,
                        client_minor: state.client_minor_version(),
                    },
                )?;
                state.audit_channel("caput", sid, "", "denied");
                return Ok(WriteHeadOutcome::Done);
            }
        };
        size_check()?;
        write_grant
    } else {
        size_check()?;
        // C `write_action` emits `send_err(mp, ECA_NOWTACCESS, ...)` and
        // returns RSRV_OK (keep). Without surfacing this the Rust server
        // dropped denied PROTO_WRITEs silently — libca's
        // `cac::exception` never fired, so a `caput` from a read-only
        // peer looked like it had succeeded even though the value never
        // reached the DB.
        match state.put_access(sid) {
            Ok(g) => g,
            Err(denied) => {
                send_ca_error(
                    writer,
                    hdr,
                    denied.eca_code(),
                    entry_cid,
                    write_denied_text(&entry.target),
                    state.client_minor_version(),
                )?;
                state.audit_channel("caput", sid, "", "denied");
                return Ok(WriteHeadOutcome::Done);
            }
        }
    };

    let put = AdmittedPut {
        grant: write_grant,
        wire_type,
        count: write_count,
    };
    write_admitted(hdr, payload, put, entry, state, db, writer).await
}

/// Resume `put`, held at its channel's put-callback wait, where it was held.
///
/// Its channel can have been retired while it waited — never cleared, as the
/// circuit reads nothing behind a held request. It is then answered as a
/// request arriving after the retirement is: ECA_BADCHID, circuit kept.
pub(crate) async fn resume_write(
    hdr: &CaHeader,
    payload: &[u8],
    put: AdmittedPut,
    state: &ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
) -> CaResult<WriteHeadOutcome> {
    if let Some(entry) = state.channels.get(&hdr.cid) {
        return write_admitted(hdr, payload, put, entry, state, db, writer).await;
    }
    match retired_refusal(state, hdr.cid) {
        Some(refusal) => {
            answer_pcas_refusal(writer, hdr, state, refusal).map(|()| WriteHeadOutcome::Done)
        }
        None => Err(epics_base_rs::error::CaError::Protocol(format!(
            "held WRITE_NOTIFY on SID {} lost a channel that was not retired",
            hdr.cid
        ))),
    }
}

/// The rest of an admitted write, from C `write_notify_action`'s wait on the
/// channel's previous put callback (`camessage.c:1660-1706`) on: entered once
/// from [`serve_write_head`], and again from [`resume_write`] each time that
/// wait holds it.
async fn write_admitted(
    hdr: &CaHeader,
    payload: &[u8],
    put: AdmittedPut,
    entry: &ChannelEntry,
    state: &ClientState,
    db: &Arc<PvDatabase>,
    writer: &Outbox,
) -> CaResult<WriteHeadOutcome> {
    let sid = hdr.cid;
    let ioid = hdr.available;
    let is_notify = hdr.cmmd == CA_PROTO_WRITE_NOTIFY;

    // Serialise against this channel's previous put-callback here — after
    // the SID/type/access checks and *before* any side effect (payload
    // conversion, trap-write `BeforeWrite` dispatch, the database/PV write,
    // the alarm acknowledgement, or the async device kickoff). C
    // `write_notify_action` reaches the same boundary, after `rsrvCheckPut`
    // and before `caNetConvert` / `asTrapWriteWithData` / `dbProcessNotify`,
    // and a DBR_PUT_ACKT/ACKS put callback travels it too. This request is
    // postponed here while the channel's previous put-callback is still
    // busy — C blocks the client's receive thread on `blockSem` — and only a
    // predecessor past that deadline is cancelled and answered
    // ECA_PUTCBINPROG, for its own ioid. The deprecated fire-and-forget
    // CA_PROTO_WRITE path is not serialised in C, so it is left untouched.
    if is_notify {
        if let Some(wait) = entry.put_notify_slot.serialize(
            &state.put_answers(writer),
            &state.peer,
            std::ptr::from_ref(entry).addr(),
            state.client_minor_version(),
        )? {
            return Ok(WriteHeadOutcome::Postponed(Blocked::PutNotify(wait, put)));
        }
    }

    let entry_cid = entry.cid;
    let (wire_type, write_count) = (put.wire_type, put.count);

    // The text a refused request carries in its `CA_PROTO_ERROR`: C sends
    // `RECORD_NAME(pciu->dbch)`, the record without its field.
    let rsrv_name = entry.target.rsrv_record_name();

    // the write-trap mask of the ACF rule that
    // authorised this write. C `asTrapWriteWithData`
    // (`rsrv/camessage.c:768-771`) consults
    // `pasgclient->trapMask` so a `NOTRAPWRITE` rule — or a
    // rule with no trap option — is not reported to
    // put-logging listeners. Pre-fix Rust hard-coded
    // `rule_was_trap: true` for every accepted write.
    let rule_was_trap = put.grant.rule_was_trap();

    // The CLAMPED full 32-bit count flows to the decode, the put and the
    // reply echo (pre-fix the echo used `hdr.count`, which is the 0
    // marker for extended requests and therefore lost the count on large
    // array put-callbacks; then the raw wire count, which #934 clamps).
    let count = write_count as usize;

    // Whatever the buffer type carries, only the value reaches the
    // record. The metadata a compound put brings along is discarded —
    // as it is in C, and as it must be: `.TIME` is `DBF_NOACCESS` and
    // `STAT`/`SEVR`/`UTAG` are `SPC_NOMOD`, so no client can set them
    // through any path.
    //
    // The refusals below land HERE, at the put, rather than at the type
    // gate — which is why those gates kept their C-observable positions:
    // a compound WRITE_NOTIFY to a channel the peer cannot write must
    // still report ECA_NOWTACCESS from the access gate, must still
    // supersede the channel's in-flight put-callback (both done above),
    // and must still be bracketed by the trap-write pair below, as C's
    // unconditional `asTrapWriteWithData` does. ECA_PUTFAIL is C's answer
    // on either opcode — `send_err(mp, ECA_PUTFAIL, ...)` + RSRV_OK
    // (`camessage.c:781-789`) and `notifyError` → `ECA_PUTFAIL`
    // (`camessage.c:1386-1388`) — and neither drops the circuit.

    // A malformed payload is a protocol violation on every buffer type: C
    // sizes the frame against `dbr_size_n` of the WIRE type and returns
    // RSRV_ERROR before it looks at the put. Neither of those two gates is at
    // the pin: `4128a7c07` adds the `write_notify_action` one and PR #944 the
    // `write_action` one, which is not merged upstream at all — at `R7.0.10`
    // only `caNetConvert` failure (`camessage.c:753-766`) drops the circuit.
    // This port carries both, so they are named by commit. One closure so
    // that drop rule cannot fork between the native and compound decoders.
    //
    // A decode failure is C's `caNetConvert` failure (`camessage.c:757`,
    // `:1738`), which logs where the size checks above stay silent. Neither
    // can run: `size_check` guarantees every length the decoders test, and
    // caNetConvert refuses only the types the type gate already dropped.
    let value_or_drop = |decoded: CaResult<EpicsValue>| -> CaResult<EpicsValue> {
        if decoded.is_ok() {
            return decoded;
        }
        log_request(state, hdr, "invalid data type");
        if is_notify {
            // Same `putNotifyErrorReply` shape; count post-clamp, as C's
            // mutated `mp->m_count` is at this point.
            send_put_notify_response(
                &state.put_answers(writer),
                NotifyReplyKind::Error,
                hdr.data_type,
                write_count,
                ECA_BADTYPE,
                ioid,
                ReplyContext {
                    req_hdr: *hdr,
                    client_minor: state.client_minor_version(),
                },
            )?;
        } else {
            send_ca_error(
                writer,
                hdr,
                ECA_BADTYPE,
                entry_cid,
                rsrv_name,
                state.client_minor_version(),
            )?;
        }
        Err(epics_base_rs::error::CaError::Protocol(format!(
            "WRITE payload conversion failed for type {} count {} (matches C caNetConvert RSRV_ERROR)",
            hdr.data_type, count
        )))
    };

    let simple_refusal = match &entry.target {
        ChannelTarget::SimplePv(_) => simple_pv_refusal(hdr.data_type),
        ChannelTarget::RecordField { .. } => None,
    };
    let plan = match simple_refusal {
        // Refused before the payload is converted, as pcas does.
        Some(status) => PutPlan::Fail(status),
        None => match wire_type.decode(hdr.data_type, payload, count) {
            // C's `default:` arm on either opcode; these buffers carry no value
            // member for the put-log to render.
            None => PutPlan::Refuse { logged_value: None },
            Some(decoded) => {
                let value = value_or_drop(decoded)?;
                if is_notify && wire_type == AcceptedWriteType::Compound {
                    // `mapOldType` (`db_access.c:986-1023`) maps only the native
                    // types, so this one reaches `notifyError`.
                    PutPlan::Refuse {
                        logged_value: Some(value),
                    }
                } else {
                    use epics_base_rs::server::pv::PvWrite;
                    PutPlan::Write {
                        write: match wire_type {
                            AcceptedWriteType::AlarmAck(ack) => PvWrite::AlarmAck(ack, value),
                            _ => PvWrite::Value(value),
                        },
                    }
                }
            }
        },
    };

    // Stringify the value once for the audit log; skipped when
    // audit is off. Use the truncated renderer so a malicious
    // peer can't pin the dispatch task on `format!`-ing a
    // peer-controlled array of millions of elements.
    //
    // TRAPWRITE listeners also need a string form. We
    // render once when *either* audit or a trap-write listener
    // is registered; the truncated form is cheap and lets
    // listeners avoid touching the raw `EpicsValue`.
    let trap_listeners_active = epics_base_rs::server::access_security::has_trap_write_listeners();
    let display_value = if state.audit.is_some() || trap_listeners_active {
        match &plan {
            PutPlan::Write {
                write:
                    epics_base_rs::server::pv::PvWrite::Value(value)
                    | epics_base_rs::server::pv::PvWrite::AlarmAck(_, value),
            } => value.display_truncated(64),
            PutPlan::Refuse { logged_value } => logged_value
                .as_ref()
                .map(|v| v.display_truncated(64))
                .unwrap_or_default(),
            PutPlan::Fail(_) => String::new(),
        }
    } else {
        String::new()
    };

    // One RAII guard owns this put's BeforeWrite/AfterWrite
    // pair. `begin` fires BeforeWrite now; the matching
    // AfterWrite fires from `complete` (the synchronous paths
    // and the async completion task, once the real status is
    // known) or — if neither runs because the put was aborted
    // first, a superseding WRITE_NOTIFY or a client teardown
    // calling `abort` on the completion task — from the guard's
    // Drop. This makes the C invariant hold by construction:
    // every `asTrapWriteWithData` is matched by exactly one
    // `asTrapWriteAfter` on all rsrv exit paths — completion
    // (`camessage.c:1400`), still-busy teardown
    // (`rsrvFreePutNotify`, :1620), and supersede-cancel
    // (`write_notify_action`, :1700). Pre-fix the AfterWrite was
    // an explicit dispatch that the abort paths skipped, leaving
    // a BeforeWrite with no match in the put-log.
    //
    // BeforeWrite still sits here (not inside each write arm):
    // C `asTrapWriteWithData` (`camessage.c:768-771`) fires
    // before `dbChannel_put`, and narrowing the bracket into the
    // match arms would not remove the pre-storage over-log
    // (RecordField pre-rejections happen inside the called
    // function) without a deeper refactor.
    let mut trap_guard = trap_listeners_active.then(|| {
        let id = state.identity();
        let entry = state.channels.get(&sid);
        epics_base_rs::server::access_security::TrapWriteGuard::begin(
            epics_base_rs::server::access_security::TrapWriteFields {
                // C passes `pciu->dbch`, whose name is the one the client
                // opened (`dbChannel.c:467-472`).
                pv_name: entry.map(|e| e.pv_name.to_vec()).unwrap_or_default(),
                user: id.username().to_vec(),
                host: id.hostname.as_bytes().to_vec(),
                peer: state.peer.clone(),
                value_str: display_value.clone(),
                // C `asTrapWriteWithData` (`camessage.c:768-771`) logs
                // `mp->m_dataType` — the type the client SENT, which for a
                // compound put differs from the base type the record took.
                dbr_type: hdr.data_type,
                no_elements: write_count,
                event_id: epics_base_rs::server::access_security::next_trap_write_event_id(),
                rule_was_trap,
                // C carries no status on the cancelled-put
                // `asTrapWriteAfter`; this Rust enrichment marks
                // the supersede / teardown tail so listeners can
                // tell it from a clean completion.
                cancel_status: "cancel".to_string(),
                channel: entry.map(|e| e.trap_channel.clone()),
            },
        )
    });

    // Where the write's end is: known now (reply inline), or with the
    // owner that awaits the record's chain or the PV's write IO.
    //
    // `audit_result` is decided alongside the put rather than re-derived from
    // its error, so the reason C had for failing a refused buffer type — no
    // `dbChannel_put` arm, as opposed to a value the field rejected — survives
    // into both the audit line and the trap-write AfterWrite status.
    //
    // A refused put callback can still be pending: its record processed
    // (`db_put_process` returns 1), so the PUTFAIL waits for that process.
    use epics_base_rs::server::pv::PutStarted;
    let (tail, write_result, audit_result): (WriteTail, CaResult<()>, &str) = match plan {
        PutPlan::Refuse { .. } => (
            WriteTail::Now(WriteEnded::Done),
            Err(epics_base_rs::error::CaError::UnsupportedType(
                hdr.data_type,
            )),
            "dbr-type-not-puttable",
        ),
        PutPlan::Fail(status) => (
            WriteTail::Now(WriteEnded::Refused(status)),
            Ok(()),
            "dbr-type-not-puttable",
        ),
        PutPlan::Write { write } => {
            let id = state.identity();
            let put = epics_base_rs::server::database::channel_io::put(
                db,
                &entry.target,
                entry.long_string_mode,
                write,
                is_notify,
                || epics_base_rs::server::pv::WriteContext {
                    user: id.username().to_vec(),
                    host: id.hostname.as_bytes().to_vec(),
                    peer: state.peer.clone(),
                },
            );
            let result =
                crate::server::current_client::attached(id.username(), id.hostname.as_bytes(), put)
                    .await;
            let taken_by = match (&result, &entry.target) {
                (
                    Ok(PutStarted::Started(_) | PutStarted::Posted(_)),
                    ChannelTarget::SimplePv(pv),
                ) => Some(pv),
                _ => None,
            };
            let (tail, result) = match result {
                Ok(PutStarted::Started(completion)) => (WriteTail::chain(completion), Ok(())),
                Ok(PutStarted::Posted(end)) => (WriteTail::posted(end), Ok(())),
                Ok(PutStarted::Failed(status)) => {
                    (WriteTail::Now(WriteEnded::Refused(status)), Ok(()))
                }
                // Neither audited nor answered: the request runs again
                // whole, as pcas re-processes it (casStreamOS.cc:255-283).
                Ok(PutStarted::Postponed(blocked)) => {
                    return Ok(WriteHeadOutcome::Postponed(Blocked::Pv(blocked)));
                }
                Err(refused) => (WriteTail::chain(refused.completion), Err(refused.error)),
            };
            // Behind the look at its end, so that it stands for an end that
            // is answered below too.
            if let Some(pv) = taken_by {
                state.own_writes.mark(pv);
            }
            let failed = result.is_err()
                || matches!(
                    tail,
                    WriteTail::Now(
                        WriteEnded::Aborted | WriteEnded::Refused(_) | WriteEnded::Failed(_)
                    ) | WriteTail::Posted(WriteEnded::Failed(_), _)
                );
            let tag = if failed { "fail" } else { "ok" };
            (tail, result, tag)
        }
    };

    // A record holds the value by now, whatever its processing still does; a
    // simple PV's write IO has yet to write it, so its line waits for the end.
    let held_audit = if matches!(tail, WriteTail::Later(PutEnd::Posted(_))) {
        state.hold_audit(sid, &display_value)
    } else {
        state.audit_channel("caput", sid, &display_value, audit_result);
        None
    };

    // SYNCHRONOUS write paths (nothing pending): fire AfterWrite now with the
    // known status via the guard. The async path instead hands the guard to
    // the completion token so AfterWrite reflects real device-side completion
    // timing (C `write_notify_reply:1400`).
    if !matches!(tail, WriteTail::Later(_)) {
        if let Some(guard) = &mut trap_guard {
            guard.complete(audit_result);
        }
    }

    // C `write_action` (`rsrv/camessage.c:781-789`):
    // even the deprecated fire-and-forget `CA_PROTO_WRITE`
    // surfaces a failed `dbChannel_put` to the client via
    // `send_err(mp, ECA_PUTFAIL, ...)`. Pre-fix Rust dropped
    // the failure silently for the non-notify path, so a
    // `caput` against a read-only-by-rule field that bypassed
    // earlier access checks (e.g. record-side `PutDisabled`)
    // looked successful to the libca peer even though the
    // value never reached the DB. is_notify already replies
    // via WRITE_NOTIFY below.
    if !is_notify {
        if let Err(e) = &write_result {
            let eca = PutStatus::of_failure(e);
            send_ca_error(
                writer,
                hdr,
                eca.eca(),
                entry_cid,
                rsrv_name,
                state.client_minor_version(),
            )?;
        }
    }

    // CA_PROTO_WRITE (cmd=4) is fire-and-forget — no response. A
    // WRITE_NOTIFY replies inline when the write settled synchronously;
    // when the record's process cycle or the PV's write IO is still running
    // it hands what to await back to the caller. C `write_notify_action`
    // never blocks the message thread on the put-callback — completion is
    // delivered later (`dbNotify.c` callDone on a background thread) — so
    // the caller decides HOW to await it (async server: a spawned task;
    // blocking driver: its event thread).
    let reply = if is_notify {
        let eca_status = match &write_result {
            Ok(_) => PutStatus::OK,
            Err(e) => PutStatus::of_failure(e),
        }
        .eca();
        DeferredReply::WriteNotify {
            reply: WriteNotifyReply {
                // C `write_notify_reply` (`camessage.c:1386-1403`) frames the
                // completion from the saved request header, so the echoed
                // type is always the one the client SENT — the same value as
                // the native type for a native put, and the only available
                // answer for the compound and refused ones.
                write_type: hdr.data_type,
                write_count,
                ioid,
                req_hdr: *hdr,
            },
            eca_status,
            cid: entry_cid,
            route: CompletionRoute::of(&entry.target),
        }
    } else {
        // A plain WRITE goes async only when a simple PV held it (a gateway
        // PV not ready yet), and still owes the error its failure sends then,
        // as PCAS `writeResponse` (`casStrmClient.cc:1112-1128`).
        DeferredReply::WriteFailure {
            req_hdr: *hdr,
            cid: entry_cid,
            name: rsrv_name.to_vec(),
        }
    };
    // A put answered now is registered as answered: its reply token goes out
    // with the frame. The trap-write bracket closed above, with the audit
    // status.
    let rx = match tail {
        WriteTail::Now(ended) => {
            let owned = reply
                .write_notify()
                .and_then(|r| register_answered_put_notify(entry, r));
            reply.send_now(ended, owned, &state.put_answers(writer), state);
            return Ok(WriteHeadOutcome::Done);
        }
        WriteTail::Posted(ended, end) => {
            let owned = reply
                .write_notify()
                .and_then(|r| register_answered_put_notify(entry, r));
            reply.send_now(ended, owned, &state.put_answers(writer), state);
            drop(end);
            return Ok(WriteHeadOutcome::Done);
        }
        WriteTail::Later(rx) => rx,
    };
    // What the put still owes the logs moves into the completion token rather
    // than travelling with the receiver, so that whichever path answers this
    // ioid ends it — C keeps `asWritePvt` on `pciu->pPutNotify` for the same
    // reason.
    let (completion, settled) = PutNotifyCompletion::new(PutLog {
        trap: trap_guard,
        audit: held_audit,
    });
    if let Some(r) = reply.write_notify() {
        register_put_notify(entry, r, completion.clone(), settled);
    }
    let called_back_by = match &entry.target {
        ChannelTarget::SimplePv(pv) if is_notify => Arc::downgrade(pv),
        _ => std::sync::Weak::new(),
    };
    Ok(WriteHeadOutcome::AsyncPending(PendingWriteNotify {
        rx,
        reply,
        completion,
        sid,
        left_writes: state.left_writes.clone(),
        own_writes: state.own_writes.clone(),
        called_back_by,
    }))
}

/// Everything the deferred WRITE_NOTIFY completion reply echoes: the framed
/// type/count, the request ioid, and the request header. Not the minor: C
/// frames the reply at the circuit's as it stands then (`write_notify_reply`,
/// `camessage.c:1407`). One value so the shared completion tail and the
/// in-flight-slot install pass a single descriptor rather than four loose
/// scalars. `Copy` so it can be captured by an `async move` completion task
/// and still be read by the in-flight-slot install afterwards.
#[derive(Clone, Copy)]
pub(crate) struct WriteNotifyReply {
    pub write_type: u16,
    pub write_count: u32,
    pub ioid: u32,
    pub req_hdr: CaHeader,
}

/// Where a put's answer stands among the circuit's replies, by the server C
/// answers the channel's put from.
#[derive(Clone, Copy)]
enum CompletionRoute {
    /// RSRV, for a record: `write_notify_done_callback` hands the reply to
    /// `event_task`'s extra labor, behind the monitor updates the put posted
    /// (`camessage.c:1342-1346`).
    Events,
    /// pcas, for a simple PV: a write IO's end joins `ioQue`, which
    /// `casEventSys::process` empties before the queued monitor updates
    /// (casEventSys.cc:85-150), and a write done as it is made is answered
    /// on the stream (casStrmClient.cc:1213-1233).
    Stream,
}

impl CompletionRoute {
    fn of(target: &ChannelTarget) -> Self {
        match target {
            ChannelTarget::RecordField { .. } => CompletionRoute::Events,
            ChannelTarget::SimplePv(_) => CompletionRoute::Stream,
        }
    }
}

/// The stream for a put's answer given as the request is served: behind the
/// answers the circuit's event consumer has yet to stage, if any, so that no
/// put answered now overtakes one that ended before it.
struct PutAnswers<'a> {
    writer: &'a Outbox,
    events: &'a Arc<epics_base_rs::server::event_queue::EventUser>,
}

impl PutAnswers<'_> {
    /// Queue `frame` for the circuit's event consumer to stage on `route`,
    /// counted as owed to the client until it has; `with` drops then too.
    fn queue(&self, route: CompletionRoute, frame: Vec<u8>, with: impl Send + 'static) {
        let hold = Some(Box::new((with, self.writer.queued(frame.len())))
            as epics_base_rs::server::event_queue::ReplyHold);
        match route {
            CompletionRoute::Events => self.events.post_reply(frame, hold),
            CompletionRoute::Stream => self.events.post_io_reply(frame, hold),
        }
    }
}

impl ClientState {
    fn put_answers<'a>(&'a self, writer: &'a Outbox) -> PutAnswers<'a> {
        PutAnswers {
            writer,
            events: &self.event_user,
        }
    }
}

impl FrameSink for PutAnswers<'_> {
    fn frame_with(
        &self,
        hdr_len: usize,
        len_hint: usize,
        credit: crate::server::outbox::Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        let mut frame = Vec::with_capacity(len_hint);
        FrameBuf::build_at_end(&mut frame, hdr_len, build);
        if !frame.is_empty() {
            self.push_with(frame, credit);
        }
    }

    fn push_with(&self, frame: impl Into<PooledFrame>, credit: crate::server::outbox::Credit) {
        let frame = frame.into();
        if self.events.owes_reply() {
            self.queue(CompletionRoute::Stream, frame.to_vec(), ());
        } else {
            self.writer.push_with(frame, credit);
        }
    }
}

/// The sync-vs-async fork [`serve_write_head`] returns (C `dbProcessNotify`).
pub(crate) enum WriteHeadOutcome {
    /// Fully handled; any reply/error is already queued to the outbox.
    Done,
    /// A WRITE_NOTIFY whose record chain is still running; the caller hands
    /// it to [`finish_write`].
    AsyncPending(PendingWriteNotify),
    /// The PV, or the channel's previous put-callback, postponed the write:
    /// the circuit reads no further request until it signals, then serves
    /// this one again as the [`Blocked`] says (pcas
    /// `S_casApp_postponeAsyncIO`, casStrmClient.cc:115-125).
    Postponed(Blocked),
}

/// What a deferred write waits on: a record's chain (C `dbNotify`), or a
/// simple PV's write IO, which posts a status (pcas `casAsyncIOI`).
/// Cancel-safe.
pub(crate) enum PutEnd {
    /// Dropped with the client's teardown, whatever path that takes, it
    /// cancels the put as C `rsrvFreePutNotify` does (`camessage.c:1599-1607`).
    Chain(epics_base_rs::server::record::PutCallback),
    /// A chain that has reported, kept so the end reads the same however
    /// often it is asked: the receiver yields it once.
    ChainEnded(WriteEnded),
    Posted(WriteEnd),
}

/// How a deferred write ended.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum WriteEnded {
    Done,
    /// The chain's sender was dropped un-fired: processing aborted.
    Aborted,
    /// The PV failed the write at once with this status (pcas `write()`).
    Refused(epics_base_rs::error::DbStatus),
    /// The PV's write IO posted this failure.
    Failed(epics_base_rs::error::DbStatus),
}

impl std::future::Future for PutEnd {
    type Output = WriteEnded;

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<WriteEnded> {
        match &mut *self {
            Self::Chain(rx) => {
                let ended = match std::task::ready!(std::pin::Pin::new(rx).poll(cx)) {
                    Ok(()) => WriteEnded::Done,
                    Err(_) => WriteEnded::Aborted,
                };
                *self = Self::ChainEnded(ended);
                std::task::Poll::Ready(ended)
            }
            Self::ChainEnded(ended) => std::task::Poll::Ready(*ended),
            Self::Posted(end) => std::pin::Pin::new(end).poll(cx).map(|status| match status {
                Ok(()) => WriteEnded::Done,
                Err(status) => WriteEnded::Failed(status),
            }),
        }
    }
}

impl PutEnd {
    /// How this write ended, or how it ends now that its channel is retired
    /// under it: `~gateVcData` posts every write still held or in flight
    /// `S_casApp_canceledAsyncIO` (gateVc.cc:426-433).
    fn end_now(&mut self) -> WriteEnded {
        match self {
            Self::Chain(rx) => match rx.try_recv() {
                Ok(()) => WriteEnded::Done,
                Err(_) => WriteEnded::Aborted,
            },
            Self::ChainEnded(ended) => *ended,
            Self::Posted(end) => match end.try_end() {
                Some(Ok(())) => WriteEnded::Done,
                Some(Err(status)) => WriteEnded::Failed(status),
                None => WriteEnded::Failed(epics_base_rs::error::DbStatus::CANCELED_ASYNC_IO),
            },
        }
    }
}

/// Where a write's end is: known when the head returns, or with the owner
/// that awaits it.
enum WriteTail {
    Now(WriteEnded),
    /// Write IO the PV posted before the head returned. Its end, which
    /// signals the PV's postponed writes, goes after the answer
    /// (`cbFuncAsyncIO`, casAsyncWriteIOI.cpp:50-63).
    Posted(WriteEnded, WriteEnd),
    Later(PutEnd),
}

impl WriteTail {
    fn chain(completion: epics_base_rs::server::record::ProcessCompletion) -> Self {
        match completion.into_handle() {
            Some(rx) => Self::Later(PutEnd::Chain(rx)),
            None => Self::Now(WriteEnded::Done),
        }
    }

    /// Write IO the PV posted before the head returns is answered inline, as
    /// pcas answers `S_casApp_success`.
    fn posted(mut end: WriteEnd) -> Self {
        match end.try_end() {
            Some(Ok(())) => Self::Posted(WriteEnded::Done, end),
            Some(Err(status)) => Self::Posted(WriteEnded::Failed(status), end),
            None => Self::Later(PutEnd::Posted(end)),
        }
    }
}

/// One in-flight async `CA_PROTO_WRITE_NOTIFY` handed back by
/// [`serve_write_head`] for the caller to await. The channel registration is
/// already done by the head, so all a receive loop owes this value is
/// [`settle`](Self::settle) once `rx` reports. `sid` is the channel
/// [`hand_off_write_completion`] gives it to.
pub(crate) struct PendingWriteNotify {
    pub rx: PutEnd,
    reply: DeferredReply,
    completion: Arc<PutNotifyCompletion>,
    pub sid: u32,
    left_writes: Arc<LeftWrites>,
    own_writes: Arc<OwnWrites>,
    /// The simple PV whose write IO a put callback awaits.
    called_back_by: std::sync::Weak<epics_base_rs::server::pv::ProcessVariable>,
}

/// Register a put-callback as `entry`'s in-flight one, HERE in the head both
/// receive loops run rather than in a caller: an unregistered channel
/// silently opts out of [`PutNotifySlot::serialize`], which is exactly how the
/// two loops came to answer a concurrent put-callback differently. A simple
/// PV's put callback is a PCAS one (`writeNotifyAction`,
/// `casStrmClient.cc:1133-1190`), which no later request waits on.
fn register_put_notify(
    entry: &ChannelEntry,
    reply: &WriteNotifyReply,
    completion: Arc<PutNotifyCompletion>,
    settled: tokio::sync::watch::Receiver<()>,
) {
    if let ChannelTarget::RecordField { .. } = entry.target {
        entry.put_notify_slot.install(InFlightPutNotify {
            completion,
            reply: *reply,
            busy_since: std::time::Instant::now(),
            settled,
        });
    }
}

/// [`register_put_notify`] for a put-callback answered as it is made: C sets
/// `busy` for every one (`camessage.c:1729`) and clears it only once the
/// reply is committed, so the channel's next put-callback waits for that
/// reply as it would for a deferred one. The reply token, for the reply to
/// carry; `None` for a simple PV, which registers nothing.
fn register_answered_put_notify(
    entry: &ChannelEntry,
    reply: &WriteNotifyReply,
) -> Option<PutNotifyReply> {
    let ChannelTarget::RecordField { .. } = entry.target else {
        return None;
    };
    let (completion, settled, owned) = PutNotifyCompletion::new_claimed();
    register_put_notify(entry, reply, completion, settled);
    Some(owned)
}

/// What a write sends once it ends.
enum DeferredReply {
    /// A WRITE_NOTIFY's completion reply: `eca_status` on success,
    /// ECA_PUTFAIL on failure.
    WriteNotify {
        reply: WriteNotifyReply,
        eca_status: u32,
        cid: u32,
        route: CompletionRoute,
    },
    /// A plain WRITE's: an ECA_PUTFAIL error on failure, nothing on success.
    WriteFailure {
        req_hdr: CaHeader,
        cid: u32,
        name: Vec<u8>,
    },
}

impl DeferredReply {
    /// The completion a WRITE_NOTIFY owes; `None` for a plain WRITE.
    fn write_notify(&self) -> Option<&WriteNotifyReply> {
        match self {
            DeferredReply::WriteNotify { reply, .. } => Some(reply),
            DeferredReply::WriteFailure { .. } => None,
        }
    }

    /// The put's ECA status, now that it `ended`: a write its record refused
    /// while processing keeps the refusal's however the processing ends.
    fn status(&self, ended: WriteEnded) -> u32 {
        match (ended, self) {
            (WriteEnded::Done, DeferredReply::WriteNotify { eca_status, .. }) => *eca_status,
            (WriteEnded::Done, DeferredReply::WriteFailure { .. }) => ECA_NORMAL,
            (WriteEnded::Aborted | WriteEnded::Refused(_) | WriteEnded::Failed(_), _) => {
                ECA_PUTFAIL
            }
        }
    }

    fn route(&self) -> CompletionRoute {
        match self {
            DeferredReply::WriteNotify { route, .. } => *route,
            DeferredReply::WriteFailure { .. } => CompletionRoute::Stream,
        }
    }

    /// Answer a put that `ended` as it was served. `owned` is the reply's
    /// [`PutNotifyReply`], when the put registered one: it goes out with the
    /// frame, which releases the channel's next put-callback once it is
    /// staged, as C signals `blockSem` after `cas_commit_msg`
    /// (`camessage.c:1421-1429`).
    fn send_now(
        &self,
        ended: WriteEnded,
        owned: Option<PutNotifyReply>,
        answers: &PutAnswers<'_>,
        state: &ClientState,
    ) {
        let Some(frame) = self.frame(ended, state.client_minor_version()) else {
            return;
        };
        match self.route() {
            CompletionRoute::Events => answers.queue(CompletionRoute::Events, frame, owned),
            CompletionRoute::Stream => answers.push(frame),
        }
    }

    /// The bytes answering the put, on both front-ends and whether or not it
    /// had `ended` when it was served; `None` when it is owed none, or, for
    /// the 16k-array boundary, when they cannot be framed.
    fn frame(&self, ended: WriteEnded, client_minor: u16) -> Option<Vec<u8>> {
        match self {
            DeferredReply::WriteNotify { reply, cid, .. } => {
                let mut frame = put_notify_response_frame(
                    NotifyReplyKind::Completion,
                    reply.write_type,
                    reply.write_count,
                    self.status(ended),
                    reply.ioid,
                    client_minor,
                )?;
                match ended {
                    WriteEnded::Done | WriteEnded::Aborted => {}
                    // pcas `writeNotifyResponse` sends the status's text after
                    // the reply, at most once and under the client lock, so
                    // in one frame (casStrmClient.cc:1213-1233).
                    WriteEnded::Refused(status) | WriteEnded::Failed(status) => {
                        frame.extend_from_slice(&build_ca_error_frame(
                            &reply.req_hdr,
                            ECA_NOCONVERT,
                            *cid,
                            &*status.text(),
                            client_minor,
                        ));
                    }
                }
                Some(frame)
            }
            DeferredReply::WriteFailure { req_hdr, cid, name } => {
                // pcas answers a failed write with its status's text:
                // `writeActionSendFailureStatus` at once, `writeResponse`,
                // which also logs it, when write IO posts it
                // (casStrmClient.cc:1007-1028, 1112-1128).
                let (eca, status) = match ended {
                    WriteEnded::Done => return None,
                    WriteEnded::Aborted => {
                        return Some(build_ca_error_frame(
                            req_hdr,
                            ECA_PUTFAIL,
                            *cid,
                            name.as_slice(),
                            client_minor,
                        ));
                    }
                    // The S_cas_noMemory that `writeActionSendFailureStatus`
                    // also maps never arises here.
                    WriteEnded::Refused(status) => {
                        use epics_base_rs::error::DbStatus;
                        let eca = match status {
                            DbStatus::CAS_BAD_TYPE => ECA_BADTYPE,
                            DbStatus::CAS_NO_CONVERT => ECA_NOCONVERT,
                            _ => ECA_PUTFAIL,
                        };
                        (eca, status)
                    }
                    WriteEnded::Failed(status) => {
                        let symbol = if status.get() > 0 {
                            status.text()
                        } else {
                            "".into()
                        };
                        epics_base_rs::runtime::log::errlog_vprintf(format_args!(
                            "{symbol} filename=\"../casStrmClient.cc\" line number=1119  write failed\n"
                        ));
                        (ECA_PUTFAIL, status)
                    }
                };
                Some(build_ca_error_frame(
                    req_hdr,
                    eca,
                    *cid,
                    &*status.text(),
                    client_minor,
                ))
            }
        }
    }
}

/// C `rsrvFreePutNotify` (`rsrv/camessage.c:1599-1607`): a client torn down
/// with `pNotify->busy` still set has its put-callback cancelled, then its
/// put-log bracket closed. The [`PutCallback`] in `rx` cancels as it goes, and
/// [`leave`](PendingWriteNotify::leave) lets it go before the log.
///
/// A PV's write is not cancelled with its client, so its log is closed by its
/// end.
///
/// A `Drop`, because every way out of the put owes this: a closed socket, a
/// read error, a cancelled task, an unwind. Nothing is left to do for one that
/// `settle`d.
///
/// [`PutCallback`]: epics_base_rs::server::record::PutCallback
impl Drop for PendingWriteNotify {
    fn drop(&mut self) {
        if let Some(mut owned) = self.completion.claim() {
            self.leave(std::mem::take(&mut owned.log));
        }
    }
}

impl PendingWriteNotify {
    /// Answer this put-callback now that its record chain has reported — the
    /// ONE completion tail both receive loops run, so neither can decide on
    /// its own whether a reply is still owed.
    ///
    /// `ended` is how the write ended: an aborted chain surfaces as
    /// ECA_PUTFAIL so the client never sees a false success — C rsrv.
    ///
    /// The reply token dies once the reply is staged, which releases the
    /// channel's next put-callback: C signals `blockSem` after
    /// `cas_commit_msg` (`camessage.c:1421-1429`). `true` when a frame went
    /// to `writer`.
    fn settle(&mut self, ended: WriteEnded, writer: &impl FrameSink, client_minor: u16) -> bool {
        // Losing the claim means a predecessor-timeout supersede already
        // answered this ioid with ECA_PUTCBINPROG and closed its put-log
        // bracket with it. One ioid, one reply.
        let Some(mut owned) = self.completion.claim() else {
            return false;
        };
        let mut log = std::mem::take(&mut owned.log);
        match &mut self.rx {
            // A retired channel answers for a write the PV may still make.
            PutEnd::Posted(end) => {
                if let Some(status) = end.try_end() {
                    log.end(posted_status(status));
                }
            }
            PutEnd::Chain(_) | PutEnd::ChainEnded(_) => log.end(self.reply.status(ended)),
        }
        if let Some(pv) = self.called_back_by.upgrade() {
            self.own_writes.mark(&pv);
        }
        let frame = self.reply.frame(ended, client_minor);
        let staged = frame.is_some();
        if let Some(frame) = frame {
            writer.push(frame);
        }
        drop(owned);
        self.leave(log);
        staged
    }

    /// Give up the write with the `log` it still owes: a PV's own end closes
    /// it, a record's put-callback was cancelled.
    fn leave(&mut self, log: PutLog) {
        let given_up = PutEnd::ChainEnded(WriteEnded::Aborted);
        if let PutEnd::Posted(end) = std::mem::replace(&mut self.rx, given_up) {
            self.left_writes.keep(end, log);
        }
    }
}

/// A deferred write as its two holders share it: its channel, which frees it
/// ([`ChannelWrite`]), and the circuit's event consumer, which answers it
/// once it ends ([`OwedAnswer`]). Whichever takes it from the cell does its
/// part, so it is answered or freed, once.
#[derive(Clone)]
pub(crate) struct DeferredWrite(Arc<WriteCell>);

type WriteCell = HandOverMutex<parking_lot::Mutex<Option<PendingWriteNotify>>>;

impl DeferredWrite {
    fn new(pending: PendingWriteNotify) -> Self {
        let cell = parking_lot::Mutex::new(Some(pending));
        Self(Arc::new(HandOverMutex::new(cell)))
    }

    fn lock(&self) -> parking_lot::MutexGuard<'_, Option<PendingWriteNotify>> {
        self.0.lock()
    }

    /// Answer the write as it stands, unless its channel freed it first.
    /// `true` when a frame went to `writer`.
    fn settle(&self, writer: &impl FrameSink, client_minor: u16) -> bool {
        let mut cell = self.lock();
        let Some(mut p) = cell.take() else {
            return false;
        };
        let ended = p.rx.end_now();
        p.settle(ended, writer, client_minor)
    }

    /// Have the write take its place among the replies `events` owes when it
    /// ends, now if it has. From here nothing but its end, or its channel,
    /// moves it.
    fn watch(&self, answers: &PutAnswers<'_>, route: CompletionRoute) {
        let watch = Arc::new(WriteWatch {
            events: Arc::downgrade(answers.events),
            outbox: answers.writer.clone(),
            write: Arc::downgrade(&self.0),
            route,
            joined: AtomicBool::new(false),
        });
        if watch.ended(self) == Some(true) {
            watch.join();
        }
    }
}

/// A deferred write as its channel owns it, C `pciu->pPutNotify`. Taking it
/// off the channel frees the write, whatever takes it (see
/// [`PendingWriteNotify`]'s `Drop`): C `rsrvFreePutNotify`
/// (`camessage.c:1590-1629`) cancels a busy notify, takes it off the
/// completion queue, then closes its put-log bracket.
pub(crate) struct ChannelWrite(DeferredWrite);

impl ChannelWrite {
    /// Whether the completion owner has yet to answer it.
    fn is_owed(&self) -> bool {
        self.0.lock().is_some()
    }

    /// Where its answer goes, if it is still owed.
    fn route(&self) -> Option<CompletionRoute> {
        self.0.lock().as_ref().map(|p| p.reply.route())
    }

    /// The write, if still owed, for its channel to free.
    fn take(&self) -> Option<PendingWriteNotify> {
        self.0.lock().take()
    }
}

impl Drop for ChannelWrite {
    fn drop(&mut self) {
        drop(self.take());
    }
}

/// A deferred write's place among its circuit's replies, held as the
/// [`ReplyHold`](epics_base_rs::server::event_queue::ReplyHold) of an empty
/// frame: C's per-client `putNotifyQue`, which the put callback's completion
/// appends to (`rsrv/camessage.c:1342`), and pcas's `ioQue`, which a write
/// IO's `postIOCompletion` adds to (`casEventSys.cc:251-266`). The circuit's
/// event consumer builds the answer at its turn, as `write_notify_reply`
/// does (`camessage.c:1376-1422`).
///
/// A write is queued at most once more than its channel retires it, so the
/// writes in flight bound the queue. A place dropped with the queue answers
/// nothing: the write is its channel's to free.
enum OwedAnswer {
    /// The write ended, and its end queued it on the thread that ended it,
    /// counted as the header it is answered with.
    Ended(Arc<WriteWatch>, crate::server::outbox::QueuedAnswer),
    /// The write's channel is retired: it is answered however it stands.
    Retired(ChannelWrite),
}

impl OwedAnswer {
    fn post(self, events: &epics_base_rs::server::event_queue::EventUser, route: CompletionRoute) {
        let hold = Some(Box::new(self) as epics_base_rs::server::event_queue::ReplyHold);
        match route {
            CompletionRoute::Events => events.post_reply(Vec::new(), hold),
            CompletionRoute::Stream => events.post_io_reply(Vec::new(), hold),
        }
    }

    fn settle(self, writer: &impl FrameSink, client_minor: u16) -> bool {
        match self {
            Self::Ended(watch, _owed) => {
                let Some(cell) = watch.write.upgrade() else {
                    return false;
                };
                let write = DeferredWrite(cell);
                // Cleared before the look, so an end that lands during it
                // joins again rather than being lost.
                watch.joined.store(false, Ordering::Release);
                watch.ended(&write) == Some(true) && write.settle(writer, client_minor)
            }
            Self::Retired(write) => write.0.settle(writer, client_minor),
        }
    }
}

/// Stage a due reply, a put's answer built now if it is an [`OwedAnswer`]'s
/// place, then drop `hold`. `true` when a frame went to `writer`.
fn stage_reply(
    frame: Vec<u8>,
    hold: Option<epics_base_rs::server::event_queue::ReplyHold>,
    writer: &impl FrameSink,
    client_minor: u16,
) -> bool {
    let staged = !frame.is_empty();
    if staged {
        writer.push(frame);
    }
    match hold.map(|hold| hold.downcast::<OwedAnswer>()) {
        Some(Ok(owed)) => owed.settle(writer, client_minor) || staged,
        Some(Err(_)) | None => staged,
    }
}

/// The waker a handed-over write's end fires. It holds the write weakly: its
/// channel holds every write still owed, and one the channel let go of was
/// freed. The circuit weakly too: this waits in its queue.
struct WriteWatch {
    events: std::sync::Weak<epics_base_rs::server::event_queue::EventUser>,
    outbox: Outbox,
    write: std::sync::Weak<WriteCell>,
    route: CompletionRoute,
    joined: AtomicBool,
}

impl WriteWatch {
    fn join(self: &Arc<Self>) {
        if self.joined.swap(true, Ordering::AcqRel) {
            return;
        }
        if let Some(events) = self.events.upgrade() {
            OwedAnswer::Ended(self.clone(), self.outbox.queued(CaHeader::SIZE))
                .post(&events, self.route);
        }
    }

    /// Whether `write` has ended, `None` if its channel freed it; until it
    /// ends, its end wakes this.
    fn ended(self: &Arc<Self>, write: &DeferredWrite) -> Option<bool> {
        use std::future::Future;
        let waker = std::task::Waker::from(self.clone());
        let mut cell = write.lock();
        let p = cell.as_mut()?;
        // Outside the caller's coop budget: a spent budget answers Pending and
        // wakes the waker, which would join the write before it ends.
        let end = std::pin::pin!(tokio::task::unconstrained(&mut p.rx));
        Some(
            end.poll(&mut std::task::Context::from_waker(&waker))
                .is_ready(),
        )
    }
}

impl std::task::Wake for WriteWatch {
    fn wake(self: Arc<Self>) {
        self.join();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.join();
    }
}

/// Who delivers a circuit's monitors, answers its async put callbacks and sends
/// its parked reads on. The async TCP server starts the circuit's tasks
/// ([`run_circuit_monitors`], [`ReadOwner::Reactor`]); the blocking (RTEMS)
/// driver has no async runtime, so its one event thread does all three.
#[derive(Clone)]
pub(crate) enum SubscriptionDelivery {
    /// C `event_add_action` async path: the circuit's event task, started on
    /// the carried executor, delivers. The capability rides in the variant so a driver
    /// with no reactor cannot ask for a spawn — the illegal pairing is
    /// unrepresentable rather than checked.
    ///
    /// `handle_client`, the async accept front-end, is the only thing that
    /// builds one, and it does not exist on the embedded targets — so
    /// neither does this variant there, and the same rule ("no async
    /// front-end, no spawn") holds by construction on both.
    ///
    /// Which is also why `spawn_on` names it in a code span rather than
    /// linking it: it is compiled on every target and this variant is not, so
    /// an intra-doc link to it resolves in no embedded configuration.
    #[cfg(tokio_backend)]
    AsyncSpawn(epics_base_rs::runtime::task::Reactor),
    /// Blocking driver: its own event thread delivers and answers.
    HandOff,
}

impl SubscriptionDelivery {
    /// The executor the circuit's tasks belong on, or `None` when the caller
    /// drives delivery itself. Always `None` on the embedded targets, which
    /// have no `AsyncSpawn` to ask with.
    fn spawn_on(&self) -> Option<&epics_base_rs::runtime::task::Reactor> {
        match self {
            #[cfg(tokio_backend)]
            SubscriptionDelivery::AsyncSpawn(reactor) => Some(reactor),
            SubscriptionDelivery::HandOff => None,
        }
    }
}

/// The result of [`register_subscription`].
pub(crate) enum SubscriptionOutcome {
    /// The monitor is on its channel, which owns it from here; the circuit's
    /// event task delivers it.
    Installed { mask: u16 },
    /// PCAS `verifyRequest` refused it; [`answer_pcas_refusal`] has answered
    /// and the circuit stays.
    Refused,
    /// The channel's PV is destroyed and the channel not yet retired. Nothing
    /// is sent: as PCAS queues its `channelDestroyEvent` behind a request it
    /// has accepted, the retirement's own `CA_PROTO_SERVER_DISCONN` is the
    /// answer, staged by the sweep the destruction's wake-up runs on either
    /// driver ([`retire_destroyed_channels`]).
    ChannelGone,
}

/// Validate and install a CA subscription on its channel (C
/// `event_add_action`, `rsrv/camessage.c:1762-1866`): the caps / dedup /
/// DBR-type / mask / PR-#934 count-clamp / access / filter-chain parity logic
/// plus the initial `db_post_single_event` snapshot, shared by the async TCP
/// dispatch and the blocking (RTEMS) driver. It emits no connection events —
/// the caller owns those.
pub(crate) fn register_subscription(
    hdr: &CaHeader,
    payload: &[u8],
    state: &mut ClientState,
    writer: &Outbox,
) -> CaResult<SubscriptionOutcome> {
    let sid = hdr.cid;
    let sub_id = hdr.available;
    let requested_type = hdr.data_type;
    // store the request's element count so each monitor
    // delivery and the EVENT_CANCEL ack can echo it (matches
    // C `event_add_action` capturing `pevext->msg` for later
    // `read_reply` / `event_cancel_reply` use).
    let mut requested_count = hdr.actual_count();

    // A simple PV's channel is PCAS's, which verifies the request before
    // anything else (`eventAddAction`).
    if let Err(refusal) = pcas_verify_request(state, hdr, state.client_minor_version() >= 13) {
        return answer_pcas_refusal(writer, hdr, state, refusal)
            .map(|()| SubscriptionOutcome::Refused);
    }

    let native_type = match native_type_for_dbr(requested_type) {
        Ok(t) => t,
        Err(_) => {
            // C `event_add_action` (camessage.c:1769-1771):
            // `INVALID_DB_REQ` (data_type > LAST_BUFFER_TYPE = 38)
            // returns RSRV_ERROR with NO error reply — the
            // connection just drops. Unlike WRITE / READ where
            // C emits CA_PROTO_ERROR + drops, EVENT_ADD is
            // silent. Match that wire shape: no send, just
            // disconnect. Clients see EOF without an ECA hint;
            // this matches C IOC behaviour exactly.
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "EVENT_ADD with unsupported DBR type {} (matches C event_add_action silent drop)",
                requested_type
            )));
        }
    };

    // C `event_add_action` (epics-base #934, 4128a7c07):
    // `INVALID_DB_REQ(m_dataType) || m_postsize < sizeof(*pmi)` is ONE
    // silent pre-lookup gate — a truncated `struct mon_info` (16 bytes:
    // three f32 dead-band fields, u16 mask, u16 pad) is RSRV_ERROR with
    // no reply frame, exactly like the bad-type arm above. Pre-fix a
    // short payload was accepted with a DBE_VALUE|DBE_ALARM default
    // mask C never applies.
    if payload.len() < 16 {
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "EVENT_ADD with truncated mon_info payload ({} < 16 bytes; matches C event_add_action silent drop)",
            payload.len()
        )));
    }
    let mask = u16::from_be_bytes([payload[12], payload[13]]);
    let entry = match state.channels.get(&sid) {
        Some(e) => e,
        None => {
            // C `event_add_action` (camessage.c:1773-1777):
            // `logBadId` + RSRV_ERROR on missing channel.
            // `logBadId` emits an ECA_INTERNAL "Bad Resource ID"
            // frame (cid=0xFFFFFFFF) before the disconnect — the
            // genuinely-silent EVENT_ADD path is only the
            // pre-lookup INVALID_DB_REQ (bad-TYPE) branch above,
            // which returns RSRV_ERROR with no send. This MUST run
            // before the mask==0 ALLOCMEM check below: in C the
            // missing-channel branch precedes the `db_add_event`
            // NULL (select==0) path, so an unknown SID draws the
            // ECA_INTERNAL frame regardless of mask.
            send_bad_resource_id(writer, hdr, LogBadId::EventAdd, state)?;
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "EVENT_ADD on unknown SID {} (matches C event_add_action logBadId + RSRV_ERROR)",
                sid
            )));
        }
    };

    // DoS guard: cap subscriptions per channel, where C's `event_ext`
    // allocation fails: after `MPTOPCIU`, with `RECORD_NAME(dbch)`
    // (`camessage.c:1790-1801`). Default-unbounded
    // (`None`) — C `event_add_action` imposes no per-channel
    // subscription count limit (see `ServerCaps`).
    if let Some(cap) = state.caps.subs_per_channel {
        if entry.subscriptions.len() >= cap {
            return Err(refuse_install(
                writer,
                hdr,
                state,
                entry,
                InstallFailure::EventExt,
            ));
        }
    }

    // PR #934 (epics-base) parity: clamp the wire element count to
    // the channel's final element count BEFORE it is stored on the
    // subscription (`CircuitMonitor::data_count`), so neither the
    // initial snapshot (`size_dbr_reply`) nor every
    // steady-state monitor delivery (the producer in `monitor.rs`)
    // can zero-fill past the channel's real capacity. C
    // `event_add_action`:
    // `if (mp->m_count > dbChannelFinalElements(pciu->dbch))
    //     mp->m_count = dbChannelFinalElements(pciu->dbch);`.
    // `requested_count == 0` is autosize and is preserved untouched.
    if requested_count != 0 && requested_count > entry.final_element_count {
        requested_count = entry.final_element_count;
    }

    // C `db_add_event` (dbEvent.c:437-439) returns NULL when
    // `select == 0 || select > UCHAR_MAX`, which propagates as
    // ECA_ALLOCMEM + disconnect (`camessage.c:1812-1823`). A zero mask
    // installs a subscription that never triggers; a mask above
    // UCHAR_MAX (the CA wire mask is a `u16`, so 256..=65535 is
    // reachable) is not a valid event select. Reject both immediately.
    // This is the `db_add_event` NULL path, which in C only runs for
    // a *valid* channel (after the missing-channel check above), so
    // `entry.cid` is always known here — no `u32::MAX` fallback.
    if mask == 0 || mask > u16::from(u8::MAX) {
        return Err(refuse_install(
            writer,
            hdr,
            state,
            entry,
            InstallFailure::DbAddEvent,
        ));
    }
    let long_string_mode = entry.long_string_mode;
    // C's `dbChannel` order whatever the JSON order: the pre chain runs on
    // the post, the post chain as each event is read (`dbEvent.c:901,923`,
    // `:984-985`).
    let (pre_chain, post_chain) = entry.filter_chain().split();
    let stage = super::DeliveryStage::new(
        &entry.target,
        post_chain,
        long_string_mode,
        entry.field_element_count,
        requested_type,
    );
    // Each delivery's retirement frame is addressed by the CLIENT's cid.
    let entry_cid = entry.cid;

    // EVENT_ADD must also consult the
    // channel's access_rights. A NoAccess peer mounting a
    // subscription would receive every value update —
    // identical leak to the `subscribe_raw` ACF
    // bypass on the PVA side. C IOC's `event_add_NoAccess`
    // returns ECA_NORDACCESS for the same reason.
    // Type-state EVENT_ADD gate. This closed the
    // missing per-op check; the typed `require_read` shape
    // is the path every future MONITOR-class op should
    // mirror.
    // C `event_add_action` (`rsrv/camessage.c:1762-1866`)
    // installs the event unconditionally and conditionally
    // enables it via `db_event_enable` only when
    // `asCheckGet(pciu->asClientPVT)` allows reads; on no-read
    // access the subscription stays installed but disabled
    // and the initial event is `no_read_access_event`. Pre-fix
    // Rust returned `ECA_NORDACCESS` here without installing —
    // a subscription opened while denied was permanently
    // absent, so a later ACF reload that granted access could
    // not re-arm anything.
    let target = entry.target.clone();
    // C `pevext`, handed to `db_add_event` as `user_arg`: every entry of this
    // monitor, the initial one included, is framed from it. C stores the
    // EVENT_ADD request (`pevext->msg`) with it, so each delivery is framed for
    // this client's negotiated version and echoes this header if unbuildable.
    // Its gate is revoked when its channel drops it (C `db_cancel_event`).
    let monitor = Arc::new(CircuitMonitor {
        gate: crate::server::outbox::MonitorGate::open(read_advertised(state, sid)),
        rights: entry.rights.clone(),
        ended: AtomicBool::new(false),
        data_type: requested_type,
        sub_id,
        data_count: requested_count,
        stats: state.stats.clone(),
        stage,
        target: target.clone(),
        req_hdr: *hdr,
        cid: entry_cid,
        db: state.db.clone(),
    });
    let context: epics_base_rs::server::event_queue::DeliveryContext = monitor.clone();
    // Counted before its initial value can reach the client.
    let attached = attach(&target, epics_base_rs::server::pv::Attach::Monitor { mask });
    // C `event_add_action` queues the initial value with
    // `db_post_single_event` (`camessage.c:1853`), through the monitor's own
    // pre-chain and into the circuit's ring, so EVENTS_OFF holds it like any
    // update and `read_reply` answers it with `no_read_access_event` when
    // read access is denied.
    let Ok(rx) = epics_base_rs::server::database::channel_io::add_event(
        &state.db,
        &target,
        &state.event_user,
        sub_id,
        native_type,
        mask,
        &context,
        pre_chain,
    ) else {
        if target.is_destroyed() {
            return Ok(SubscriptionOutcome::ChannelGone);
        }
        return Err(refuse_install(
            writer,
            hdr,
            state,
            entry,
            InstallFailure::DbAddEvent,
        ));
    };

    let id = rx.id();
    if !read_advertised(state, sid) {
        set_monitor_active(&target, id, false);
    }
    // C `event_add_action` links the new `event_ext` onto `pciu->eventq`
    // (`camessage.c:1809`).
    let sub = ChannelMonitor {
        monitor,
        reader: rx,
        _attached: attached,
        _producer: ProducerRow { target, id },
        _counted: TableCount::subscription(&state.stats),
    };
    if let Some(chan) = state.channels.get_mut(&sid) {
        chan.subscriptions.push(sub);
    }
    Ok(SubscriptionOutcome::Installed { mask })
}

/// Shared EVENT_CANCEL (C `event_cancel_reply`, `rsrv/camessage.c:1981-2048`):
/// validates the addressed channel and monitor id, cancels the monitor and
/// queues the cancel acknowledgement. Bad SID / bad mon-id already pushed the
/// CA_PROTO_ERROR frame and return `Err` (C `RSRV_ERROR` → the circuit ends).
fn cancel_subscription_reply(
    hdr: &CaHeader,
    state: &mut ClientState,
    writer: &Outbox,
) -> CaResult<()> {
    let sub_id = hdr.available;
    let req_channel_sid = hdr.cid;
    let minor = state.client_minor_version();
    // C `event_cancel_reply` resolves the channel first (`MPTOPCIU`); an unknown
    // channel id draws `logBadId` (ECA_INTERNAL "Bad Resource ID") + RSRV_ERROR.
    let Some(entry) = state.channels.get_mut(&req_channel_sid) else {
        if state.retired.contains_key(&req_channel_sid) {
            // PCAS `eventCancelAction` (`casStrmClient.cc:2252-2258`): unlike
            // the other requests, `logBadId` and the end of the circuit.
            pcas_log_bad_id(writer, hdr, state, 2257)?;
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "EVENT_CANCEL on retired SID {req_channel_sid} (PCAS eventCancelAction \
                 S_cas_badResourceId)"
            )));
        }
        send_bad_resource_id(writer, hdr, LogBadId::EventCancel, state)?;
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "EVENT_CANCEL on unknown SID {} (matches C event_cancel_reply \
             logBadId + RSRV_ERROR)",
            req_channel_sid
        )));
    };
    // C walks the channel's eventq for the first matching sub-id
    // (`camessage.c:2003-2009`); one not on it draws ECA_BADMONID + RSRV_ERROR.
    let Some(at) = entry
        .subscriptions
        .iter()
        .position(|m| m.monitor.sub_id == sub_id)
    else {
        tracing::debug!(
            sub_id,
            sid = req_channel_sid,
            "EVENT_CANCEL sub-id not on this channel; ECA_BADMONID"
        );
        send_ca_error(
            writer,
            hdr,
            ECA_BADMONID,
            entry.cid,
            entry.target.rsrv_record_name(),
            minor,
        )?;
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "EVENT_CANCEL sub-id {} not on sid {} (matches C event_cancel_reply \
             'not on this channel's eventq' RSRV_ERROR)",
            sub_id, req_channel_sid
        )));
    };
    // C unlinks it, then `db_cancel_event` (`camessage.c:2007-2033`), and only
    // then takes SEND_LOCK for the echo, so no monitor frame for it can follow.
    let sub = entry.subscriptions.remove(at);
    let (data_type, data_count) = (sub.monitor.data_type, sub.monitor.data_count);
    drop(sub);
    // C `event_cancel_reply` (`camessage.c:2035-2041`): echo the stored
    // EVENT_ADD request — m_dataType / m_count / m_cid (the SID) / m_available —
    // with a zero payload. A pre-V49 client's 16-bit count of 0xffff needs the
    // extended form, which ends the circuit.
    let Ok(frame) = copy_in_header(
        CA_PROTO_EVENT_ADD,
        data_type,
        data_count,
        req_channel_sid,
        sub_id,
        &[],
        minor,
    ) else {
        return Err(epics_base_rs::error::CaError::Protocol(format!(
            "EVENT_CANCEL count {} needs an extended header (C event_cancel_reply RSRV_ERROR)",
            data_count
        )));
    };
    writer.push(frame);
    Ok(())
}

/// Control messages from the blocking dispatch thread to its single event
/// thread. Dropping the sender is the disconnect signal (C `db_close_events`).
pub(crate) enum EventTaskControl {
    /// Retire the circuit's destroyed channels now and answer once their
    /// frames are staged. A request a destruction postponed runs again only
    /// after this, so its reply follows the `CA_PROTO_SERVER_DISCONN`: pcas
    /// drains the `channelDestroyEvent`s queued with the canceled IO before
    /// the IO's wakeup fires.
    Sweep(tokio::sync::oneshot::Sender<()>),
}

/// What one `select` cycle of [`run_event_task`] resolved to.
enum EventStep {
    /// The circuit's oldest entry, the monitor it is for, and C's
    /// `eventsRemaining`. Not boxed: a step lives on this task's stack for
    /// one turn, and a box is one allocation per delivered event.
    Delivered(bool),
    /// The channel table is due a walk.
    Walk(TableWake),
    /// A control message (`None` = the dispatch thread dropped the sender).
    Control(Option<EventTaskControl>),
    /// A reply posted to the circuit is due, left in the slot.
    Reply,
}

/// Resolves with the event thread's next step, in this order: a sweep the
/// dispatch thread waits for, a walk of the channel table, the circuit's oldest
/// entry or reply, the end of the circuit. A walk waits for the `turn` of what
/// was queued at the end of the walk before it. So however fast rights change,
/// each walk is followed by one pass over the queues, as C's `event_task` runs
/// its extra labor (`sendAllUpdateAS`) once ahead of each pass of `event_read`
/// (`dbEvent.c:1051`, `:1059`), and a backlog of updates does not hold a rights
/// notice back. Cancel-safe.
async fn next_event_step(
    events: &epics_base_rs::server::event_queue::EventUser,
    table: &mut impl ChannelTable,
    turn: &mut Option<epics_base_rs::server::event_queue::QueueTurn>,
    control: &mut mpsc::UnboundedReceiver<EventTaskControl>,
    slot: &mut Option<epics_base_rs::server::event_queue::CircuitEvent>,
) -> EventStep {
    use epics_base_rs::server::event_queue::CircuitEvent;
    use std::task::Poll;

    // C `event_read`: the circuit's oldest entry, whichever monitor it is for,
    // framed from its slot's context. An ended monitor needs nothing here: its
    // channel owns its reader, and drops it when it cancels or retires it.
    let mut oldest = |cx: &mut std::task::Context<'_>| {
        while events.poll_next_into(cx, slot).is_ready() {
            match slot {
                Some(CircuitEvent::Event { remaining, .. }) => {
                    return Poll::Ready(EventStep::Delivered(*remaining));
                }
                Some(CircuitEvent::Reply { .. }) => return Poll::Ready(EventStep::Reply),
                Some(CircuitEvent::Ended(_)) => *slot = None,
                None => unreachable!("a ready poll fills the slot"),
            }
        }
        Poll::Pending
    };
    let turn_over = turn.as_ref().is_none_or(|turn| events.turn_over(turn));
    if turn_over {
        *turn = None;
    }
    let mut wake = std::pin::pin!(table.wake());
    std::future::poll_fn(|cx| {
        let leaving = match control.poll_recv(cx) {
            Poll::Ready(Some(message)) => return Poll::Ready(EventStep::Control(Some(message))),
            Poll::Ready(None) => true,
            Poll::Pending => false,
        };
        // A leaving client is still told what was destroyed before; rights
        // that keep changing would hold up its end.
        let mut walk = |cx: &mut std::task::Context<'_>| match wake.as_mut().poll(cx) {
            Poll::Ready(wake) if wake.destroyed || !leaving => Some(EventStep::Walk(wake)),
            _ => None,
        };
        if turn_over && let Some(step) = walk(cx) {
            return Poll::Ready(step);
        }
        let step = oldest(cx);
        if step.is_ready() {
            return step;
        }
        // The rest of the turn was of cancelled monitors, or is withheld by now.
        if !turn_over && let Some(step) = walk(cx) {
            return Poll::Ready(step);
        }
        if leaving {
            return Poll::Ready(EventStep::Control(None));
        }
        Poll::Pending
    })
    .await
}

/// [`run_event_task`]'s hold on the circuit's channel table, for the blocking
/// driver, whose dispatch thread is parked in `read` and cannot take a
/// wake-up.
///
/// pcas retires a destroyed channel from its event system, under the client
/// mutex the request path holds for each batch (`casEventSys::process`,
/// `casEventSys.cc:85-123`, run by `eventSysProcess`,
/// `casCoreClient.h:173-177`): `channelDestroyEventNotify` takes the channel
/// out of the table and commits its `CA_PROTO_SERVER_DISCONN` in one step
/// (`casStrmClient.cc:2171-2209`), monitored or not. libca fails every IO on
/// it with `ECA_DISCONN` (`cac::disconnectAllIO`,
/// `modules/ca/src/client/cac.cpp:676-694` at R7.0.10).
///
/// rsrv's event task is also where an access change lands: asLib's
/// `casAccessRightsCB` queues the channel and posts extra labor, and the
/// event task sends its `CA_PROTO_ACCESS_RIGHTS` (`rsrv_extra_labor`,
/// `camessage.c:1039-1107`, `:1471-1477`).
pub(crate) trait ChannelTable {
    /// Resolves once there is reason to walk the table. Cancel-safe.
    async fn wake(&mut self) -> TableWake;
    /// With the table held, retire every channel whose target is destroyed
    /// ([`retire_destroyed_channels`]) and hand them to `post` before
    /// letting go.
    async fn retire(&mut self, post: impl FnOnce(Vec<RetiredChannel>));
    /// With the table held, re-evaluate every channel's rights
    /// ([`reeval_access_rights`]) and stage what moved.
    async fn reevaluate_access(&mut self);
}

/// Why a circuit's channel table is walked.
pub(crate) struct TableWake {
    /// The database destroyed something since the last walk for this.
    destroyed: bool,
    /// Access security changed since the last walk for this.
    access: bool,
}

/// The changes that make a circuit walk its channel table, as a state: one
/// item answers every change told before it, of either kind, and one told
/// during the walk makes the next. Ends when a teller is gone. Every request
/// and every update of the circuit asks this stream first, and `SelectAll`
/// looks into it only once it was woken.
pub(crate) type TableChanges =
    futures_util::stream::SelectAll<futures_util::stream::BoxStream<'static, TableWake>>;

/// `destroyed` is
/// [`PvDatabase::pv_destroyed_events`](epics_base_rs::server::database::PvDatabase::pv_destroyed_events),
/// `access` is
/// [`subscribe_asg_changes`](epics_base_rs::server::access_security::subscribe_asg_changes)
/// or what a server forwards of it.
pub(crate) fn table_changes(
    destroyed: broadcast::Receiver<()>,
    access: broadcast::Receiver<()>,
) -> TableChanges {
    fn take_all(changes: &mut broadcast::Receiver<()>) -> bool {
        let told = !changes.is_empty();
        if told {
            *changes = changes.resubscribe();
        }
        told
    }
    let changes = futures_util::stream::unfold(
        (destroyed, access),
        |(mut destroyed, mut access)| async move {
            let (told, mut wake) = tokio::select! {
                biased;
                told = access.recv() => (told, TableWake { destroyed: false, access: true }),
                told = destroyed.recv() => (told, TableWake { destroyed: true, access: false }),
            };
            if let Err(broadcast::error::RecvError::Closed) = told {
                return None;
            }
            wake.destroyed |= take_all(&mut destroyed);
            wake.access |= take_all(&mut access);
            Some((wake, (destroyed, access)))
        },
    );
    futures_util::stream::select_all([changes.boxed()])
}

/// The blocking driver's [`ChannelTable`]: the client lock, and the wake-ups
/// that send the event thread to it.
pub(crate) struct ClientTable {
    pub(crate) client: Arc<tokio::sync::Mutex<ClientState>>,
    pub(crate) changes: TableChanges,
    /// The client's outbox, which `reevaluate_access` stages into.
    pub(crate) outbox: Outbox,
    pub(crate) peer: SocketAddr,
}

impl ChannelTable for ClientTable {
    async fn wake(&mut self) -> TableWake {
        match self.changes.next().await {
            Some(wake) => wake,
            // The circuit's end is told on the control channel.
            None => std::future::pending().await,
        }
    }

    async fn retire(&mut self, post: impl FnOnce(Vec<RetiredChannel>)) {
        let mut client = self.client.lock().await;
        post(retire_destroyed_channels(&mut client, self.peer, None));
    }

    async fn reevaluate_access(&mut self) {
        let mut client = self.client.lock().await;
        reeval_access_rights(&mut client, &self.outbox);
    }
}

/// The channels a test says were destroyed, by client cid, each with the
/// writes made on it; none by default.
#[cfg(test)]
#[derive(Clone, Default)]
pub(crate) struct DestroyedCids(
    Arc<std::sync::Mutex<Vec<(u32, Vec<ChannelWrite>)>>>,
    Arc<tokio::sync::Notify>,
);

#[cfg(test)]
impl DestroyedCids {
    /// Destroy the channel `cid`, and wake the sweep as the database would.
    pub(crate) fn destroy(&self, cid: u32) {
        self.destroy_with(cid, Vec::new());
    }

    /// Destroy the channel `cid`, which `writes` were made on.
    pub(crate) fn destroy_with(&self, cid: u32, writes: Vec<ChannelWrite>) {
        self.0.lock().unwrap().push((cid, writes));
        self.1.notify_one();
    }

    /// Destroy the channel `cid` without the wake-up yet: the window between
    /// a PV's destroy and the database's signal.
    pub(crate) fn destroy_unannounced(&self, cid: u32) {
        self.0.lock().unwrap().push((cid, Vec::new()));
    }
}

#[cfg(test)]
impl ChannelTable for DestroyedCids {
    async fn wake(&mut self) -> TableWake {
        self.1.notified().await;
        TableWake {
            destroyed: true,
            access: false,
        }
    }
    async fn retire(&mut self, post: impl FnOnce(Vec<RetiredChannel>)) {
        let destroyed = std::mem::take(&mut *self.0.lock().unwrap());
        post(
            destroyed
                .into_iter()
                .map(|(cid, owed)| RetiredChannel { cid, owed })
                .collect(),
        );
    }
    async fn reevaluate_access(&mut self) {}
}

/// Retire every channel the database destroyed on this circuit. With the
/// table held, the control messages the dispatch thread sent before letting
/// go of it are taken too, so a sweep it asked for is answered after this
/// one.
async fn retire_destroyed(
    table: &mut impl ChannelTable,
    control: &mut mpsc::UnboundedReceiver<EventTaskControl>,
    events: &epics_base_rs::server::event_queue::EventUser,
) {
    table
        .retire(|retired| {
            let mut acks = Vec::new();
            while let Ok(EventTaskControl::Sweep(ack)) = control.try_recv() {
                acks.push(ack);
            }
            for channel in retired {
                channel.post(events);
            }
            for ack in acks {
                let _ = ack.send(());
            }
        })
        .await
}

/// [`run_event_task`]'s side of the client's send buffer — C `client->send`
/// under `SEND_LOCK`, which the dispatch thread appends its replies to as
/// well, so the order of the two writers' frames is the order they were
/// staged in.
///
/// Nothing here reports a lost connection: C `cas_send_bs_msg` returns
/// nothing, and `event_task` outlives the peer.
pub(crate) trait EventSink {
    /// C `cas_copy_in_header` + `cas_commit_msg`: append one complete frame,
    /// first sending what is buffered when the frame does not fit.
    fn stage(&mut self, frame: PooledFrame);
    /// C `cas_copy_in_header` … `cas_commit_msg` with the payload converted in
    /// between, as [`FrameSink::frame_with`]. This default builds the frame
    /// apart and stages the copy.
    fn stage_with(
        &mut self,
        hdr_len: usize,
        len_hint: usize,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        let mut frame = Vec::with_capacity(len_hint);
        FrameBuf::build_at_end(&mut frame, hdr_len, build);
        if !frame.is_empty() {
            self.stage(frame.into());
        }
    }
    /// C `cas_send_bs_msg`: put everything staged on the wire.
    fn send(&mut self);
}

/// [`run_event_task`]'s [`FrameSink`]: a monitor update is built straight into
/// the client's send buffer and any other frame staged as it is sealed, so
/// the event thread's frames join the one ordered reply stream the dispatch
/// thread stages into, in build order.
struct StageNow<'a, S: EventSink>(std::cell::RefCell<&'a mut S>);

impl<'a, S: EventSink> StageNow<'a, S> {
    fn new(sink: &'a mut S) -> Self {
        Self(std::cell::RefCell::new(sink))
    }
}

impl<S: EventSink> FrameSink for StageNow<'_, S> {
    fn frame_with(
        &self,
        hdr_len: usize,
        len_hint: usize,
        _credit: crate::server::outbox::Credit,
        build: impl FnOnce(&mut FrameBuf) -> Option<CaHeader>,
    ) {
        self.0.borrow_mut().stage_with(hdr_len, len_hint, build);
    }

    // The socket, not credit, bounds this thread.
    fn push_with(&self, frame: impl Into<PooledFrame>, _credit: crate::server::outbox::Credit) {
        self.0.borrow_mut().stage(frame.into());
    }
}

/// [`run_event_task`]'s one exit path for staged frames: whatever ends the
/// task — the end of the circuit, the future dropped — what is staged still
/// goes out, as it did when every frame was written at once.
struct FlushOnExit<S: EventSink>(S);

impl<S: EventSink> Drop for FlushOnExit<S> {
    fn drop(&mut self) {
        self.0.send();
    }
}

/// The blocking (RTEMS) driver's monitor event thread — the analogue of C
/// `event_task` (`dbEvent.c:1016`): ONE second thread per client that blocks
/// on the client's monitor event queue and, when `db_post_events` posts an
/// update, frames it and writes it to the client's TCP socket under the same
/// send lock the dispatch thread holds (C `client->lock`, `server.h:83`).
/// `db_post_events` stays enqueue-only; this thread is the sole consumer.
///
/// It takes the circuit's queued entries in post order
/// ([`EventUser::poll_next`](epics_base_rs::server::event_queue::EventUser::poll_next)) for the subscriptions the circuit's
/// channels hold, and frames each delivery with [`super::monitor::send_event`] — the same builder
/// the async `deliver_monitor_event` uses — so a blocking-driver monitor update
/// is byte-identical to the async server's. The record-field DBR_CLASS_NAME
/// override (C `event_add_action` populates `record_type` per event) is applied
/// here for parity with the async `deliver_record_field_event`.
///
/// It is ALSO the single owner of async WRITE_NOTIFY completion writes: the
/// dispatch thread, forbidden from blocking on a put-callback (C `camsgtask`),
/// watches each [`PendingWriteNotify`], whose end queues it among the
/// circuit's replies ([`OwedAnswer`]); this thread answers it at its turn,
/// under the send lock. So there is no third socket writer — monitors and
/// write completions share this one owner. A destroyed channel's retirement
/// is queued the same way, through [`ChannelTable`], behind the writes it
/// owes, and an access change's `CA_PROTO_ACCESS_RIGHTS` is staged here. A
/// parked read ([`ParkedReads`]) waits here too, and what completes it from
/// another thread has this one send the reply it staged ([`ReadOwner`]).
///
/// Frames are staged into the client's send buffer and sent at the end of a
/// drained queue, or once nothing more is ready (see [`EventSink`]). It ends
/// only when the dispatch thread drops the control sender, so that a request
/// received before the connection was lost still finds its put-callback
/// answered here and its channel's retirement made.
pub(crate) async fn run_event_task(
    events: Arc<epics_base_rs::server::event_queue::EventUser>,
    mut control: mpsc::UnboundedReceiver<EventTaskControl>,
    mut table: impl ChannelTable,
    sink: impl EventSink,
    minor: CircuitMinor,
) {
    // The shared `send_event` / `send_put_notify_response` builders stage
    // through a [`StageNow`].
    let mut sink = FlushOnExit(sink);
    // The circuit's oldest entry, moved here from its ring slot once and
    // framed in place; emptied before the next poll.
    let mut slot = None;
    let mut turn = None;
    let _closed = CloseReplies(&events);
    loop {
        // C `read_reply` sends a delivered frame only `if (!eventsRemaining)`
        // (`camessage.c:520`, `:531`, `:588`), below. The frames the other
        // arms stage go out when the task is about to wait, never per frame
        // and never on a timer.
        let step = {
            let next = next_event_step(&events, &mut table, &mut turn, &mut control, &mut slot);
            let mut next = std::pin::pin!(next);
            std::future::poll_fn(|cx| {
                let step = next.as_mut().poll(cx);
                if step.is_pending() {
                    sink.0.send();
                }
                step
            })
            .await
        };
        match step {
            // The dispatch thread dropped the control sender.
            EventStep::Control(None) => break,
            EventStep::Control(Some(EventTaskControl::Sweep(ack))) => {
                retire_destroyed(&mut table, &mut control, &events).await;
                let _ = ack.send(());
            }
            EventStep::Walk(TableWake { destroyed, access }) => {
                if destroyed {
                    retire_destroyed(&mut table, &mut control, &events).await;
                }
                // C `rsrv_extra_labor` sends what it framed itself
                // (`cas_send_bs_msg`): the task may not wait for a long time.
                if access {
                    table.reevaluate_access().await;
                    sink.0.send();
                }
                turn = Some(events.turn());
            }
            EventStep::Delivered(remaining) => {
                use epics_base_rs::server::event_queue::CircuitEvent;
                use std::borrow::Cow;
                // The update is framed from the slot it was polled into; only a
                // post chain, which rewrites the log, takes it out.
                let Some(CircuitEvent::Event { context, event, .. }) = &slot else {
                    unreachable!("a delivered step leaves its event in the slot")
                };
                let delivered = match context.downcast_ref::<CircuitMonitor>() {
                    Some(m) if m.stage.is_identity() => {
                        deliver_update(m, Cow::Borrowed(event), &mut sink.0, minor.get())
                    }
                    Some(_) => {
                        let Some(CircuitEvent::Event { context, event, .. }) = slot.take() else {
                            unreachable!()
                        };
                        let m = context
                            .downcast_ref::<CircuitMonitor>()
                            .expect("downcast above");
                        deliver_update(m, Cow::Owned(event), &mut sink.0, minor.get())
                    }
                    None => false,
                };
                slot = None;
                // Cancelled mid-flight, the frame is dropped: C runs no
                // callback for it, so it sends nothing either.
                if delivered && !remaining {
                    sink.0.send();
                }
            }
            EventStep::Reply => {
                let Some(epics_base_rs::server::event_queue::CircuitEvent::Reply { frame, hold }) =
                    slot.take()
                else {
                    unreachable!("a reply step leaves its reply in the slot")
                };
                match hold.map(|hold| hold.downcast::<Arc<ReadWatch>>()) {
                    // The source's own code runs here: what is staged waits
                    // neither for it nor for a queue that it keeps full.
                    Some(Ok(read)) => {
                        sink.0.send();
                        read.send_on();
                    }
                    // Staged in the buffer the dispatch thread shares, so the
                    // successor its hold releases stages behind it.
                    other => {
                        let to = StageNow::new(&mut sink.0);
                        stage_reply(frame, other.and_then(Result::err), &to, minor.get());
                    }
                }
            }
        }
    }
}

/// Test shim: the frame a monitor entry carrying `snapshot` gets, built by
/// the one builder every entry, the initial value included, goes through.
#[cfg(test)]
fn send_monitor_snapshot(
    writer: &Outbox,
    sub_id: u32,
    data_type: u16,
    requested_count: u32,
    snapshot: &epics_base_rs::server::snapshot::Snapshot,
    reply: ReplyContext,
) -> CaResult<()> {
    let mut read = snapshot.clone();
    super::monitor::send_event(
        RefusalChannel::UNNAMED,
        data_type,
        requested_count,
        sub_id,
        super::monitor::Update::of_read(&mut read),
        writer,
        crate::server::outbox::Credit::none(),
        &super::DeliveryStage::plain(),
        reply.client_minor,
        &reply.req_hdr,
    );
    Ok(())
}

fn has_read(level: AccessLevel) -> bool {
    matches!(level, AccessLevel::ReadWrite | AccessLevel::Read)
}

/// Whether the channel's monitors are enabled. Keyed on the rights last sent
/// rather than the ones in force: [`reeval_access_rights`] re-enables on a
/// change from the former, so a monitor disabled on a denial that was never
/// sent, and is over by the next look, would stay silent.
fn read_advertised(state: &ClientState, sid: u32) -> bool {
    state
        .advertised_access
        .get(&sid)
        .is_some_and(|&level| has_read(level))
}

/// C `db_event_enable` / `db_event_disable`: whether posts reach the monitor.
fn set_monitor_active(
    target: &ChannelTarget,
    id: epics_base_rs::server::event_queue::AttachId,
    active: bool,
) {
    match target {
        ChannelTarget::SimplePv(pv) => pv.set_subscriber_active(id, active),
        ChannelTarget::RecordField { record, .. } => {
            record.write().set_subscriber_active(id, active)
        }
    }
}

/// Re-evaluate the rights of every open channel after a change of the ACF,
/// host or user, as C `casAccessRightsCB` (`rsrv/camessage.c:1039-1107`).
///
/// The client is sent `CA_PROTO_ACCESS_RIGHTS` for a channel whose rights are
/// not the last ones sent, and each of the channel's monitors is posted one
/// event, whichever right moved. Losing the read right disables them after
/// it, and it goes out as `no_read_access_event`; gaining it enables them
/// first.
///
/// C runs on every change. This runs once for the changes since it last
/// looked, so a right can be back where it was and compare equal, with a word
/// sent in between that no longer holds. The event is therefore posted for
/// equal rights too when a put was refused under a write right the client had
/// been told of ([`ChannelEntry::put_refused`]), and to a monitor whose gate
/// sent "no read access" for a channel that may be read now, or a value for
/// one that may not ([`MonitorGate::take_owed`]).
///
/// Neither the write right nor a refused put posts an event of a relay
/// ([`ProcessVariable::relaying`]): what it relays posts its own, and the
/// client would be sent both. C's gateway sends the rights alone too (pcas
/// `postAccessRightsEvent`).
///
/// [`ProcessVariable::relaying`]: epics_base_rs::server::pv::ProcessVariable::relaying
/// [`MonitorGate::take_owed`]: crate::server::outbox::MonitorGate::take_owed
fn reeval_access_rights(state: &mut ClientState, writer: &Outbox) {
    if state.channels.is_empty() {
        return;
    }
    let chan_info: Vec<(u32, u32, Arc<ChannelRights>)> = state
        .channels
        .iter()
        .map(|(&sid, entry)| (sid, entry.cid, entry.rights.clone()))
        .collect();

    // (sid, old_level, new_level) — old defaults to NoAccess for a
    // sid the access cache has not seen before (parity with the
    // pre-fix `insert`-without-comparison behaviour for freshly
    // created channels).
    //
    // C `libcom/src/as/asLibRoutines.c:1047-1051` fires
    // `pclient->pcallback(... asClientCOAR)` (the COAR callback
    // that calls `casAccessRightsCB` → `access_rights_reply`)
    // ONLY when `oldaccess != access`. An ACF reload that leaves
    // every channel at the same level emits zero ACCESS_RIGHTS
    // frames in C. Pre-fix Rust unconditionally pushed a frame per
    // channel, generating an O(N) burst per connection on routine
    // reloads (typo fix, new UAG that doesn't intersect, etc.).
    // Mirror C: only emit on actual transition.
    let mut levels: Vec<(u32, AccessLevel, AccessLevel)> = Vec::with_capacity(chan_info.len());
    for (sid, cid, rights) in chan_info {
        let new_level = rights.access().level();
        let old_level = state
            .advertised_access
            .insert(sid, new_level)
            .unwrap_or(AccessLevel::NoAccess);
        levels.push((sid, old_level, new_level));
        if old_level == new_level {
            continue;
        }
        // Each CA_PROTO_ACCESS_RIGHTS frame is a complete header; push it
        // into the outbox for the connection loop to drain and flush.
        let mut ar = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
        ar.cid = cid;
        ar.available = ChannelRights::wire_bits(new_level);
        writer.push(ar.to_bytes().to_vec());
    }

    for (sid, old_level, new_level) in levels {
        let Some(entry) = state.channels.get(&sid) else {
            continue;
        };
        let (old_read, new_read) = (has_read(old_level), has_read(new_level));
        let refused = entry.put_refused.swap(false, Ordering::Relaxed);
        let moved = match &entry.target {
            ChannelTarget::SimplePv(pv) if pv.is_relay() => old_read != new_read,
            _ => old_level != new_level || refused,
        };
        // The posts take the monitor's pre-chain and ring like any update.
        for sub in &entry.subscriptions {
            let owed = sub.monitor.gate.take_owed(new_read);
            if !moved && !owed {
                continue;
            }
            let id = sub.id();
            if new_read && !old_read {
                set_monitor_active(&entry.target, id, true);
            }
            match &entry.target {
                ChannelTarget::SimplePv(pv) => pv.post_single_event(id),
                ChannelTarget::RecordField { record, field } => {
                    epics_base_rs::server::database::channel_io::post_single_event(
                        &state.db, record, field, id,
                    )
                }
            }
            if old_read && !new_read {
                set_monitor_active(&entry.target, id, false);
            }
        }
    }
}

/// Which C function frames a WRITE_NOTIFY reply. A count a pre-V49 client
/// cannot take is sent as nothing in both, under different reports.
#[derive(Clone, Copy)]
enum NotifyReplyKind {
    /// `putNotifyErrorReply`.
    Error,
    /// `write_notify_reply`, the put's completion.
    Completion,
}

impl NotifyReplyKind {
    fn unframed_report(self) -> &'static str {
        match self {
            // `camessage.c:1496`, `__FILE__`/`__LINE__` as softIoc prints them.
            NotifyReplyKind::Error => {
                "../rsrv/camessage.c at 1528: should always get sufficient space for put \
                 notify error reply\n"
            }
            // `camessage.c:1416`.
            NotifyReplyKind::Completion => "CA server corrupted - put call back(s) discarded\n",
        }
    }
}

/// C `cas_copy_in_header` (`caserverio.c:250-326`) for a reply that echoes a
/// request: `count` is the request's annex `m_count` when it had one, and the
/// header goes extended when the count or `payload` needs 32 bits. `Err` is
/// C's `ECA_16KARRAYCLIENT`, which each C handler answers in its own way.
fn copy_in_header(
    cmmd: u16,
    data_type: u16,
    count: u32,
    cid: u32,
    available: u32,
    payload: &[u8],
    client_minor: u16,
) -> Result<Vec<u8>, ExtendedHeaderUnsupported> {
    let mut hdr = CaHeader::new(cmmd);
    hdr.data_type = data_type;
    hdr.cid = cid;
    hdr.available = available;
    hdr.set_payload_size(payload.len(), count, client_minor)?;
    let mut frame = hdr.to_bytes_extended().to_vec();
    frame.extend_from_slice(payload);
    Ok(frame)
}

/// CA_PROTO_WRITE_NOTIFY reply with extended-form
/// count support. C `putNotifyErrorReply` / `write_notify_reply`
/// (`rsrv/camessage.c:1482-1502` / `1407-1410`) call
/// `cas_copy_in_header` with `mp->m_count` / `msgtmp.m_count` from
/// `caHdrLargeArray`, which is the decoded 32-bit count for
/// extended requests and re-emits in extended form when needed.
/// Pre-fix Rust set `resp.count = hdr.count as u16` and serialised
/// with `to_bytes()`, so a `ca_array_put_callback()` on a
/// `>= 0xFFFF`-element array received a normal-form Rust reply
/// with `count = 0` (the extended marker) where rsrv preserves
/// the count with an extended header.
fn send_put_notify_response(
    writer: &impl FrameSink,
    kind: NotifyReplyKind,
    data_type: u16,
    count: u32,
    eca_status: u32,
    ioid: u32,
    reply: ReplyContext,
) -> CaResult<()> {
    if let Some(frame) =
        put_notify_response_frame(kind, data_type, count, eca_status, ioid, reply.client_minor)
    {
        writer.push(frame);
    }
    Ok(())
}

/// The frame [`send_put_notify_response`] sends; `None`, reported, when the
/// count cannot be framed at `client_minor`.
fn put_notify_response_frame(
    kind: NotifyReplyKind,
    data_type: u16,
    count: u32,
    eca_status: u32,
    ioid: u32,
    client_minor: u16,
) -> Option<Vec<u8>> {
    let mut resp = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
    resp.data_type = data_type;
    // postsize = 0 (WRITE_NOTIFY replies have no payload);
    // set_payload_size promotes to extended form when count >= 0xFFFF.
    if resp.set_payload_size(0, count, client_minor).is_err() {
        epics_base_rs::runtime::log::errlog_printf(kind.unframed_report());
        return None;
    }
    resp.cid = eca_status;
    resp.available = ioid;
    Some(resp.to_bytes_extended().to_vec())
}

/// C `send_err` then `log_header` for a message the receive gate refused.
pub(crate) fn report_gate_error(
    outbox: &Outbox,
    state: &ClientState,
    peer: impl std::fmt::Display,
    err: &crate::server::recv::GateError,
) {
    let _ = send_ca_error(
        outbox,
        &err.hdr,
        err.status,
        state.send_err_cid(&err.hdr),
        &err.diagnostic,
        state.client_minor_version(),
    );
    print_log_header(
        peer,
        &err.hdr,
        err.context,
        err.mnum,
        state.channel_addr(err.hdr.cid),
    );
}

/// C `log_header` (`camessage.c:272-302`), which every receive-gate refusal
/// prints after its `send_err`. `paddr` is the channel `m_cid` names on this
/// circuit, as `MPTOPCIU` finds it; glibc prints a NULL one as `(nil)`.
pub(crate) fn print_log_header(
    peer: impl std::fmt::Display,
    hdr: &CaHeader,
    context: &str,
    mnum: u32,
    paddr: Option<*const ()>,
) {
    use epics_base_rs::runtime::log::errlog_vprintf;
    let paddr = paddr.map_or_else(|| "(nil)".to_string(), |p| format!("{p:p}"));
    errlog_vprintf(format_args!("CAS: request from {peer} => {context}\n"));
    errlog_vprintf(format_args!(
        "CAS: Request from {peer} => cmmd={} cid={:#x} type={} count={} postsize={}\n",
        hdr.cmmd,
        hdr.cid,
        hdr.data_type,
        hdr.actual_count(),
        hdr.actual_postsize()
    ));
    errlog_vprintf(format_args!(
        "CAS: Request from {peer} =>   available={:#x} \tN={mnum} paddr={paddr}\n",
        hdr.available
    ));
}

/// `log_header`'s first line for a refusal of this port's own that has no
/// request header to print, on the errlog beside C's so `eltc 0` silences it.
pub(crate) fn log_circuit(peer: impl std::fmt::Display, context: impl std::fmt::Display) {
    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
        "CAS: request from {peer} => {context}\n"
    ));
}

/// C `log_header` from a message handler, which passes `mnum` 0 and finds
/// the channel by `MPTOPCIU`.
fn log_request(state: &ClientState, hdr: &CaHeader, context: &str) {
    print_log_header(&state.peer, hdr, context, 0, state.channel_addr(hdr.cid));
}

/// C `bad_tcp_cmd_action` for an opcode a driver does not route: the
/// gate's frame and `log_header` lines; the caller ends the circuit.
fn refuse_bad_tcp_command(
    writer: &Outbox,
    hdr: &CaHeader,
    peer: SocketAddr,
    paddr: Option<*const ()>,
    client_minor: u16,
) -> epics_base_rs::error::CaError {
    let err = crate::server::recv::GateError::bad_tcp_command(*hdr);
    let _ = send_ca_error(
        writer,
        hdr,
        err.status,
        0xFFFF_FFFF,
        &err.diagnostic,
        client_minor,
    );
    print_log_header(peer, &err.hdr, err.context, err.mnum, paddr);
    epics_base_rs::error::CaError::Protocol(format!("unrouted TCP command {}", hdr.cmmd))
}

/// C `camsgtask.c:151`: the line every RSRV_ERROR from message handling
/// prints as it ends the circuit, whichever handler refused.
pub(crate) fn print_forcing_disconnect(peer: SocketAddr) {
    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
        "CAS: forcing disconnect from {peer}\n"
    ));
}

/// C `read_reply` without read access (`camessage.c:529-530`): a monitor
/// entry is answered with `no_read_access_event`. While denied the subscriber
/// is disabled, so what reaches here is the single-event post the access
/// change queued, and entries queued before it. The frame is sized from the
/// subscription's own count, so an autosize request is denied with count 0
/// (`event_add_action` `camessage.c:1803-1805`, `no_read_access_event`
/// `:468-470`), not read_reply's `no_elements`.
pub(crate) fn send_denied_event(
    m: &CircuitMonitor,
    outbox: &impl FrameSink,
    minor: u16,
    last: &mut LastSent,
) {
    if refuse_unframeable_update(
        outbox,
        m.refusal_channel(),
        m.data_type,
        m.data_count,
        &m.stage,
        minor,
        &m.req_hdr,
    ) {
        return;
    }
    let _ = send_no_read_access_event(
        outbox,
        m.refusal_channel(),
        StatusEvent {
            cmd: CA_PROTO_EVENT_ADD,
            data_type: m.data_type,
            count: m.data_count,
            available: m.sub_id,
            eca_status: ECA_NORDACCESS,
        },
        m.reply(minor),
    );
    *last = LastSent::Denied;
}

/// A delivery for a subscription already without read access: its
/// [`send_denied_event`], neither waiting for room nor reading the channel.
/// `false` when access came back before the send lock was taken, and the
/// update is the caller's to deliver.
pub(crate) fn deliver_denied(m: &CircuitMonitor, outbox: &Outbox, minor: u16) -> bool {
    m.gate
        .deliver(|last| {
            outbox.with_send_lock(|sink| {
                let denied = m.read_denied();
                if denied {
                    send_denied_event(m, sink, minor, last);
                }
                denied
            })
        })
        .unwrap_or(true)
}

/// Send a `no_read_access_event`-shaped reply: same wire frame as the
/// original READ_NOTIFY / EVENT_ADD command, with `m_cid` carrying the
/// ECA status and a `dbr_buffer_size`-sized zero payload. C
/// `no_read_access_event` (`rsrv/camessage.c:450-480`) and `read_reply`
/// (`camessage.c:540-557`) use this shape for READ_NOTIFY denials and
/// dbChannel_get failures — preserving the requested count and DBR
/// type so libca-style clients see the correct callback metadata even
/// on the error path.
/// C `read_reply` on a subscription update whose `dbChannel_get` failed
/// (`camessage.c:540-557`): a zeroed update, count 0 when autosized, with
/// `m_cid = ECA_GETFAIL`. The subscription stays.
pub(crate) fn send_get_fail_event(
    writer: &impl FrameSink,
    chan: RefusalChannel<'_>,
    data_type: u16,
    data_count: u32,
    sub_id: u32,
    reply: ReplyContext,
) {
    let _ = send_no_read_access_event(
        writer,
        chan,
        StatusEvent {
            cmd: CA_PROTO_EVENT_ADD,
            data_type,
            count: data_count,
            available: sub_id,
            eca_status: ECA_GETFAIL,
        },
        reply,
    );
}

/// The header fields of a zero-filled status update; `eca_status` rides in
/// `m_cid`, as C `read_reply` frames a refused read.
#[derive(Clone, Copy)]
pub(crate) struct StatusEvent {
    pub cmd: u16,
    pub data_type: u16,
    pub count: u32,
    pub available: u32,
    pub eca_status: u32,
}

fn send_no_read_access_event(
    writer: &impl FrameSink,
    chan: RefusalChannel<'_>,
    ev: StatusEvent,
    reply: ReplyContext,
) -> CaResult<()> {
    let (request_hdr, client_minor) = (&reply.req_hdr, reply.client_minor);
    match status_event_frame(ev, client_minor) {
        Some(frame) => {
            writer.push(frame);
            Ok(())
        }
        None => send_16k_array_client_err(
            writer,
            request_hdr,
            chan,
            UnloadedReply::ReadReply,
            ev.count,
            client_minor,
        ),
    }
}

/// The [`send_no_read_access_event`] frame, or `None` when `count` does not
/// fit the peer's header.
pub(crate) fn status_event_frame(ev: StatusEvent, client_minor: u16) -> Option<Vec<u8>> {
    let StatusEvent {
        cmd,
        data_type,
        count,
        available,
        eca_status,
    } = ev;
    let native = epics_base_rs::types::native_type_for_dbr(data_type)
        .unwrap_or(epics_base_rs::types::DbFieldType::Char);
    let payload_size = epics_base_rs::types::dbr_buffer_size(data_type, native, count as usize);
    let padded_size = align8(payload_size);
    let mut hdr = CaHeader::new(cmd);
    hdr.set_payload_size(padded_size, count, client_minor)
        .ok()?;
    hdr.data_type = data_type;
    hdr.cid = eca_status;
    hdr.available = available;
    let hdr_bytes = hdr.to_bytes_extended();
    // Build header + zero payload as one contiguous frame so a
    // task abort can only land at a frame boundary (same abort-
    // safety invariant as `send_event`).
    let mut frame = Vec::with_capacity(hdr_bytes.len() + padded_size);
    frame.extend_from_slice(&hdr_bytes);
    frame.resize(frame.len() + padded_size, 0);
    Some(frame)
}

/// Why a READ / READ_NOTIFY reply could not be framed. The two variants
/// mirror C's two framing-time failures; the async dispatch handler maps
/// each to its C-parity wire response (see the `build_read_reply` call site).
#[derive(Debug)]
enum ReadReplyError {
    /// `encode_dbr` rejected the requested DBR type — the direct parallel of
    /// C `read_action`'s `INVALID_DB_REQ(m_dataType)` (`camessage.c:616-620`).
    /// The deprecated READ answers `ECA_BADTYPE`; READ_NOTIFY stays silent.
    BadType,
    /// The framed payload needs the extended (24-byte) header but the client
    /// is pre-V49 and cannot parse it — C answers `ECA_16KARRAYCLIENT` and
    /// keeps the circuit (`camessage.c:622-631`). `count` is the header's.
    Oversize { count: u32 },
    /// `dbChannel_get`'s conversion returned a non-zero status — C
    /// `read_reply` answers with a zeroed payload and `m_cid = ECA_GETFAIL`
    /// (`camessage.c:540-557`), keeping the circuit. Distinct from
    /// [`Self::BadType`], which is a request the server can never serve and
    /// which tears the connection down.
    GetFail,
}

/// Sans-io core of the READ / READ_NOTIFY reply: turn a fully-materialized
/// snapshot plus the request parameters into the exact wire frame (extended
/// header + 8-aligned DBR payload), with no socket, database, or async.
///
/// The async dispatch handler is responsible for every I/O step first —
/// channel lookup, access checks, fetching the snapshot and applying the
/// filter chain, long-string mode, and STSACK / CLASS_NAME field reads. Once
/// the snapshot is finished, the wire bytes are a pure function of it and of
/// (`requested_type`, `requested_count`, `is_notify`, `cid`, `ioid`,
/// `client_minor`), which is exactly this function. That makes the READ
/// reply byte-production testable against a hand-built snapshot with no
/// socket in the loop.
// The send buffer joins seven request parameters that are all genuinely
// independent; grouping them into a single-use struct to satisfy the lint would
// hide the sans-io signature this function exists to expose.
#[allow(clippy::too_many_arguments)]
fn build_read_reply(
    pool: &std::sync::Arc<crate::server::frame::FramePool>,
    requested_type: u16,
    requested_count: u32,
    is_notify: bool,
    snapshot: &epics_base_rs::server::snapshot::Snapshot,
    cid: u32,
    ioid: u32,
    client_minor: u16,
) -> Result<PooledFrame, ReadReplyError> {
    // Header space reserved up front, payload encoded straight into it — see
    // `server::frame` for the C `cas_copy_in_header` shape this ports.
    let mut frame = FrameBuf::acquire(pool, 0);
    match encode_dbr_into(frame.dst(), requested_type, snapshot) {
        Ok(()) => {}
        Err(epics_base_rs::error::CaError::GetConvertFailed(_)) => {
            return Err(ReadReplyError::GetFail);
        }
        Err(_) => return Err(ReadReplyError::BadType),
    }
    // C `read_reply` (`rsrv/camessage.c:507-571`) keeps
    // the request count in the header and zero-fills the
    // payload when fewer elements are returned than requested
    // (`autosize = mp->m_count == 0` is the exception:
    // request count 0 means "all available"; otherwise the
    // response carries the requested count and pads with
    // zeros). Pre-fix Rust dropped the requested count on
    // a short array, so a `ca_array_get_callback(type,
    // count > native, ...)` saw a shorter response from
    // Rust than from rsrv.
    let actual_count = snapshot.value.count() as u32;
    // ORDER MATTERS: the deprecated-READ count==0 branch MUST
    // precede the DBR_CLASS_NAME normalization. C `read_action`
    // (rsrv/camessage.c:622-645) sizes EVERY type — including
    // DBR_CLASS_NAME — with `dbr_size_n(type, m_count)` and writes
    // the header count as `m_count` VERBATIM, with no class-name
    // special case. `dbr_size_n(DBR_CLASS_NAME, 0) = dbr_size[38]
    // - dbr_value_size[38] = 40 - 40 = 0`, so a deprecated READ of
    // DBR_CLASS_NAME at count==0 ships count=0 and a 0-byte
    // payload. Only the READ_NOTIFY / EVENT_ADD path (`read_reply`)
    // forces the fixed 40-byte class string at count 1 (CA-268).
    let element_count = if !is_notify && requested_count == 0 {
        // The deprecated synchronous CA_PROTO_READ (cmd 3) does
        // NOT treat m_count==0 as autosize. C `read_action`
        // (rsrv/camessage.c:622-645) sizes the reply with
        // `dbr_size_n(type, m_count)`, writes the header count as
        // `m_count`, and calls `dbChannel_get(.., m_count, ..)`
        // — all VERBATIM. Only `read_reply` (READ_NOTIFY /
        // EVENT_ADD, camessage.c:504-509) interprets m_count==0 as
        // "all available elements". So a deprecated READ with
        // count==0 must ship count=0 and a value-less payload of
        // `dbr_size_n(type, 0)` bytes == the type's metadata only
        // (0 bytes for a plain DBR type; the STS/TIME/GR/CTRL
        // header for a compound type, since `dbr_size_n(t,0)` ==
        // `dbr_size[t] - dbr_value_size[t]`). Pre-fix Rust shared
        // the autosize path for both opcodes and returned the full
        // native array with count=actual_native_count, diverging
        // from rsrv on both the wire count field and the payload
        // length.
        match epics_base_rs::types::native_type_for_dbr(requested_type) {
            Ok(native) => {
                // `dbr_buffer_size(.., 0)` equals `dbr_size_n(t, 0)`
                // for every type EXCEPT DBR_CLASS_NAME, where it
                // reports the fixed 40-byte string (the count>=1
                // framing size) rather than `dbr_size_n(38,0)=0`.
                // Use 0 for CLASS_NAME to match C's value-less
                // count==0 payload.
                let meta_size = if requested_type == epics_base_rs::types::DBR_CLASS_NAME {
                    0
                } else {
                    epics_base_rs::types::dbr_buffer_size(requested_type, native, 0)
                };
                if frame.payload_len() > meta_size {
                    frame.truncate_payload(meta_size);
                }
                0
            }
            // Unreachable for a type that already encoded above
            // (<= LAST_BUFFER_TYPE). If it ever weren't, fall back
            // to the autosize sizing so the header count still
            // matches the payload rather than shipping count=0
            // with a value-bearing body.
            // Unreachable for a type that already encoded above
            // (<= LAST_BUFFER_TYPE), and unreachable for
            // DBR_CLASS_NAME (whose native lookup succeeds). If it
            // ever weren't, fall through to the shared sizing so the
            // header count still matches the payload rather than
            // shipping count=0 with a value-bearing body.
            Err(_) => size_dbr_reply(&mut frame, requested_type, actual_count, requested_count),
        }
    } else {
        // Every other count — including DBR_CLASS_NAME's fixed single
        // element — is the shared `read_reply` sizing. Only the
        // deprecated-READ count==0 case above deviates from it.
        size_dbr_reply(&mut frame, requested_type, actual_count, requested_count)
    };
    // Deprecated CA_PROTO_READ (cmd 3) contracts a scalar
    // DBR_STRING payload to its NUL-terminated length before the
    // 8-byte alignment. C `read_action` (rsrv/camessage.c:666-680)
    // recomputes `payloadSize = epicsStrnLen(pStr, 40) + 1` for
    // `DBR_STRING && m_count == 1` when a NUL is found within the
    // 40-byte slot (otherwise it force-terminates byte 39 and keeps
    // the full 40), then `cas_commit_msg` (caserverio.c:350-366)
    // aligns the shortened size to 8 and rewrites m_postsize while
    // leaving the header count at 1. So `"OK"` commits an 8-byte
    // payload, not the fixed 40-byte slot. READ_NOTIFY / EVENT_ADD
    // never run this branch — C `read_reply` keeps the full slot —
    // so gate on `!is_notify`. `element_count == 1` is the scalar
    // case; arrays / count!=1 keep their full per-element slots.
    if !is_notify && requested_type == epics_base_rs::types::DBR_STRING && element_count == 1 {
        // epicsStrnLen(pStr, 40): the first NUL index, capped at the
        // 40-byte slot. Trim to value + its NUL only when a NUL
        // exists within the slot; the encoder always NUL-bounds a
        // scalar string at <= 39 chars (value.rs to_bytes), so the
        // no-NUL else-branch C guards against cannot arise here and
        // the full 40-byte slot is kept untouched if it ever did.
        let slot = frame.payload_len().min(40);
        if let Some(nul) = frame.payload()[..slot].iter().position(|&b| b == 0) {
            frame.truncate_payload(nul + 1);
        }
    }
    frame.align_payload();

    // For deprecated CA_PROTO_READ (cmd=3), the response carries
    // the *client-side* CID (`pciu->cid` in C `read_action`
    // — `camessage.c:623-624` passes `pciu->cid`, NOT
    // `pciu->sid`, to `cas_copy_in_header`). Modern libca's
    // `readRespAction` demuxes by ioid (`m_available`) and
    // ignores `m_cid` for READ responses, but pre-3.14 clients
    // and stricter wire validators (Wireshark CA dissector,
    // packet-level fuzzers) cross-check the field. Notify
    // clients (cmd=15) get ECA_NORMAL since READ_NOTIFY's cid
    // slot carries status, not the channel CID.
    let mut resp = if is_notify {
        let mut r = CaHeader::new(CA_PROTO_READ_NOTIFY);
        r.cid = ECA_NORMAL;
        r
    } else {
        let mut r = CaHeader::new(CA_PROTO_READ);
        r.cid = cid;
        r
    };
    // C client TCP parser requires 8-byte aligned postsize.
    // C `read_action` (`camessage.c:625-631`): a reply needing the
    // extended header for a pre-V49 client is not framed — the server
    // answers ECA_16KARRAYCLIENT and keeps the circuit.
    if resp
        .set_payload_size(frame.payload_len(), element_count, client_minor)
        .is_err()
    {
        return Err(ReadReplyError::Oversize {
            count: element_count,
        });
    }
    resp.data_type = requested_type;
    resp.available = ioid;

    // Abort-safety: `seal` yields the whole READ/READ_NOTIFY frame as ONE
    // contiguous buffer so the caller can hand it to the outbox in a
    // single `push`. A `send_timeout` cancel can only land at a frame
    // boundary — a partial frame can never be enqueued, so it can never
    // reach the connection loop's socket writer and mis-frame the
    // following messages. Same shape as the monitor path (`monitor.rs`).
    Ok(frame.seal(&resp))
}

/// Send a CA_PROTO_ERROR response with the original header echoed
/// into the payload and an error message.
///
/// Layout follows C `vsend_err` (`rsrv/camessage.c:139-245`):
///   * outer `m_cid` carries the *channel client cid* (i.e. the
///     client-side identifier of the channel the error relates to),
///     or `0xFFFFFFFF` for commands that aren't channel-scoped.
///   * outer `m_available` carries the ECA status code.
///   * payload is the original request header followed by a
///     NUL-terminated diagnostic string.
///
/// The previous implementation put the ECA status in `m_cid` and left
/// `m_available` zero, so libca's `exceptionRespAction`
/// (`cac.cpp:1116`) — which reads the status from `hdr.m_available` —
/// would surface every server-emitted CA_PROTO_ERROR as ECA_NORMAL
/// (status 0), silently masking the failure.
/// C `vsend_err` (rsrv/camessage.c:147,215-223) allocates a fixed
/// 512-byte buffer for the entire reply (outer header + echoed
/// request header + diagnostic + NUL), and `epicsVsnprintf` truncates
/// the formatted diagnostic if it would overflow. Mirror that bound
/// so a buggy caller (or future translated message catalog) can't
/// ship a CA_PROTO_ERROR whose payload exceeds the libca per-server
/// recv buffer or the extended-header threshold. 480 = 512 −
/// 2*sizeof(caHdr) matches the diagnostic budget C grants
/// `epicsVsnprintf`.
const CA_PROTO_ERROR_MAX_DIAG_LEN: usize = 480;

/// The two facts every reply needs about the request it answers, and they
/// are never meaningful apart: the request header C keeps for the reply
/// (`pevext->msg` for a subscription, the in-flight request for a
/// one-shot) and the peer's minor protocol version, which decides whether
/// the reply may use the extended (24-byte) header at all
/// (`caserverio.c:266-270` — a pre-V49 peer gets ECA_16KARRAYCLIENT
/// instead).
#[derive(Debug, Clone, Copy)]
pub(crate) struct ReplyContext {
    pub(crate) req_hdr: CaHeader,
    pub(crate) client_minor: u16,
}

/// One async monitor's delivery context — C `user_sub`/`user_arg` — handed
/// to the circuit's event task with each queued entry
/// ([`attach_with`](epics_base_rs::server::event_queue::attach_with)).
///
/// The one owner of the subscription's gate: the channel, the circuit's
/// registry and the cancel path hold this `Arc`, not copies of it. Every
/// field an update frames from comes first, on one 64-byte line (C's
/// `event_ext` is freelist-allocated and walked in order instead); see the
/// `circuit_monitor_layout` test.
#[repr(C, align(64))]
pub(crate) struct CircuitMonitor {
    pub(crate) gate: crate::server::outbox::MonitorGate,
    /// The monitor's frame could not be built; its later entries are dropped.
    /// Only the event task touches it.
    pub(crate) ended: AtomicBool,
    pub(crate) data_type: u16,
    pub(crate) sub_id: u32,
    pub(crate) data_count: u32,
    pub(crate) stats: Option<Arc<super::stats::ServerStats>>,
    pub(crate) stage: super::DeliveryStage,
    pub(crate) target: ChannelTarget,
    /// The channel's, asked per update as C `read_reply` calls `asCheckGet`
    /// per event (`camessage.c:493`). Off the first line: the check reads
    /// the circuit's identity and the policy generation from lines of their
    /// own anyway.
    pub(crate) rights: Arc<ChannelRights>,
    // Cold: read only to refuse an update or by an option read.
    /// The EVENT_ADD request, echoed by a refusal.
    pub(crate) req_hdr: CaHeader,
    /// The client's id for the channel, which a refusal carries.
    pub(crate) cid: u32,
    /// The database a record-field delivery reads its options from.
    pub(crate) db: Arc<PvDatabase>,
}

#[cfg(test)]
pub(crate) static LIVE_OPTION_READS: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(0);

impl CircuitMonitor {
    /// Whether this update goes out as `no_read_access_event`.
    pub(crate) fn read_denied(&self) -> bool {
        !self.rights.can_read()
    }

    /// The channel's options at delivery, through the door the monitor's
    /// initial value takes; a monitor never reads through a gateway read
    /// hook (`SimplePv::read_snapshot`). CLASS_NAME is the record's type.
    pub(crate) fn live_options(&self) -> Option<epics_base_rs::server::snapshot::Snapshot> {
        #[cfg(test)]
        LIVE_OPTION_READS.fetch_add(1, Ordering::Relaxed);
        let mut snap = get_full_snapshot(&self.db, &self.target)?;
        if self.data_type == epics_base_rs::types::DBR_STSACK_STRING {
            read_ack_state(&self.target, &mut snap.alarm);
        }
        if self.data_type == epics_base_rs::types::DBR_CLASS_NAME {
            if let ChannelTarget::RecordField { record, .. } = &self.target {
                snap.class_name = Some(record.read().record.record_type().to_string());
            }
        }
        Some(snap)
    }

    pub(crate) fn refusal_channel(&self) -> RefusalChannel<'_> {
        RefusalChannel::new(&self.cid, &self.target)
    }

    /// The reply context a refusal frames, assembled only on that path, at
    /// the minor its delivery read.
    pub(crate) fn reply(&self, client_minor: u16) -> ReplyContext {
        ReplyContext {
            req_hdr: self.req_hdr,
            client_minor,
        }
    }
}

#[cfg(test)]
mod circuit_monitor_layout {
    use super::*;
    use std::mem::{align_of, offset_of, size_of};

    #[test]
    fn every_field_an_update_frames_from_is_on_the_first_line() {
        assert_eq!(align_of::<CircuitMonitor>(), 64);
        let ends = [
            (
                "gate",
                offset_of!(CircuitMonitor, gate) + size_of::<crate::server::outbox::MonitorGate>(),
            ),
            ("ended", offset_of!(CircuitMonitor, ended) + 1),
            ("data_type", offset_of!(CircuitMonitor, data_type) + 2),
            ("sub_id", offset_of!(CircuitMonitor, sub_id) + 4),
            ("data_count", offset_of!(CircuitMonitor, data_count) + 4),
            (
                "stats",
                offset_of!(CircuitMonitor, stats)
                    + size_of::<Option<Arc<super::super::stats::ServerStats>>>(),
            ),
            (
                "stage",
                offset_of!(CircuitMonitor, stage) + size_of::<super::super::DeliveryStage>(),
            ),
            (
                "target",
                offset_of!(CircuitMonitor, target) + size_of::<ChannelTarget>(),
            ),
        ];
        for (field, end) in ends {
            assert!(end <= 64, "{field} ends at byte {end}");
        }
    }
}

/// C `event_task` for the async server: the one consumer of this circuit's
/// event queues, so monitor updates reach the outbox in the order they were
/// posted across every monitor on the circuit, as `event_read` walks the
/// ring (`dbEvent.c:957-1006`).
pub(crate) async fn run_circuit_monitors(
    events: Arc<epics_base_rs::server::event_queue::EventUser>,
    outbox: Outbox,
    minor: CircuitMinor,
) {
    use epics_base_rs::server::event_queue::CircuitEvent;
    // The connection loop aborts this task when the circuit ends.
    let _closed = CloseReplies(&events);
    let mut owed = crate::server::outbox::Owed::Nothing;
    loop {
        let next = std::future::poll_fn(|cx| events.poll_next(cx));
        let (context, event) = match outbox.flush_before_waiting(&mut owed, next).await {
            CircuitEvent::Event { context, event, .. } => (context, event),
            CircuitEvent::Reply { frame, hold } => {
                if stage_reply(frame, hold, &outbox, minor.get()) {
                    owed.pushed();
                }
                continue;
            }
            // An ended stream needs nothing here: the connection loop retires
            // a destroyed channel itself (`sweep_destroyed_channels`).
            CircuitEvent::Ended(_) => continue,
        };
        let Some(m) = context.downcast_ref::<CircuitMonitor>() else {
            continue;
        };
        if m.ended.load(Ordering::Relaxed) {
            continue;
        }
        match &m.target {
            ChannelTarget::SimplePv(_) => {
                super::monitor::deliver_monitor_event(m, event, &outbox, minor.get()).await
            }
            ChannelTarget::RecordField { .. } => {
                deliver_record_field_event(m, event, &outbox, minor.get()).await
            }
        }
        owed.pushed();
    }
}

/// Closes a circuit's reply queue when its event consumer exits by any path,
/// so a reply posted after that is dropped with its hold rather than owed
/// forever: a hold is a put-callback's busy state, and a successor waits on
/// it ([`PutNotifySlot::serialize`]).
struct CloseReplies<'a>(&'a epics_base_rs::server::event_queue::EventUser);

impl Drop for CloseReplies<'_> {
    fn drop(&mut self) {
        self.0.close_replies();
    }
}

/// Every reply `events` has due now, in order, as the circuit's consumer
/// would stage them; their holds are released. The circuit has no monitor.
#[cfg(test)]
pub(crate) fn due_replies(events: &epics_base_rs::server::event_queue::EventUser) -> Vec<Vec<u8>> {
    use epics_base_rs::server::event_queue::CircuitEvent;
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    let mut out = Vec::new();
    while let std::task::Poll::Ready(e) = events.poll_next(&mut cx) {
        match e {
            CircuitEvent::Reply { frame, hold } => {
                let mut frames = Collected::default();
                let to = StageNow::new(&mut frames);
                if stage_reply(frame, hold, &to, crate::protocol::CA_MINOR_VERSION) {
                    out.push(frames.0);
                }
            }
            CircuitEvent::Event { .. } | CircuitEvent::Ended(_) => {
                panic!("a monitor entry on a circuit with no monitor")
            }
        }
    }
    out
}

/// Deliver one queued entry of a record-field monitor.
async fn deliver_record_field_event(
    m: &CircuitMonitor,
    event: epics_base_rs::server::pv::MonitorEvent,
    outbox: &Outbox,
    minor: u16,
) {
    // One subscription update committed for delivery this cycle
    // (post-coalesce). PCAS `subscriptionEventsPosted` parity —
    // counted before the read-access gate so a suppressed
    // delivery reads as posted-but-not-processed, the same
    // `serverPostRate` > `serverEventRate` divergence the gateway
    // expects.
    if let Some(ref s) = m.stats {
        s.subscription_events_posted.fetch_add(1, Ordering::Relaxed);
    }
    if m.read_denied() && deliver_denied(m, outbox, minor) {
        return;
    }
    if refuse_unframeable_update(
        outbox,
        m.refusal_channel(),
        m.data_type,
        m.data_count,
        &m.stage,
        minor,
        &m.req_hdr,
    ) {
        return;
    }
    let mut read = None;
    let prepared = match super::monitor::with_live_options(
        m.data_type,
        std::borrow::Cow::Owned(event),
        &mut read,
        || m.live_options(),
    ) {
        Some(update) => match EventFrame::encode(m, update, outbox, minor) {
            Some(prepared) => prepared,
            None => return,
        },
        None => Err(EventUnsent::GetFail),
    };

    // Back-pressure, taken once this event is known to become a
    // frame (`super::outbox` invariant). With the outbox full this
    // parks the circuit's event task and later posts coalesce in the
    // ring instead of queueing.
    let credit = outbox.reserve().await;
    // The append happens inside the gate, so a cancel confirmation queued
    // after `revoke` cannot be overtaken by this frame (C `db_cancel_event`
    // before SEND_LOCK); and the read check shares the send lock with it, as
    // `read_reply`'s `asCheckGet` does (`camessage.c:493-530`), so no value
    // follows a no-read `CA_PROTO_ACCESS_RIGHTS`.
    let delivered = m
        .gate
        .deliver(|last| append_event(m, outbox, prepared, credit, minor, last));
    if delivered == Some(true) {
        // Frame handed to the outbox — PCAS
        // `subscriptionEventsProcessed` parity (gateway
        // `serverEventRate`).
        if let Some(ref s) = m.stats {
            s.subscription_events_processed
                .fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Append a monitor's encoded update, or the error event it goes out as,
/// under the send lock; `false` when no value went out. The read check
/// shares the lock with the append, as `read_reply`'s `asCheckGet` does
/// (`camessage.c:493-530`), so no value follows a no-read
/// `CA_PROTO_ACCESS_RIGHTS`; the encode stays outside it.
pub(crate) fn append_event(
    m: &CircuitMonitor,
    outbox: &Outbox,
    prepared: Result<EventFrame, EventUnsent>,
    credit: Credit,
    minor: u16,
    last: &mut LastSent,
) -> bool {
    outbox.with_send_lock(|sink| {
        if m.read_denied() {
            send_denied_event(m, sink, minor, last);
            return false;
        }
        *last = LastSent::Update;
        match prepared {
            Ok(EventFrame { frame, hdr }) => {
                sink.push_with(frame.seal(&hdr), credit);
                true
            }
            Err(EventUnsent::GetFail) => {
                send_get_fail_event(
                    sink,
                    m.refusal_channel(),
                    m.data_type,
                    m.data_count,
                    m.sub_id,
                    m.reply(minor),
                );
                false
            }
            Err(EventUnsent::TooLarge(element_count)) => {
                let _ = send_16k_array_client_err(
                    sink,
                    &m.req_hdr,
                    m.refusal_channel(),
                    UnloadedReply::ReadReply,
                    element_count,
                    minor,
                );
                false
            }
        }
    })
}

/// A monitor update encoded ahead of its delivery decision.
pub(crate) struct EventFrame {
    frame: FrameBuf,
    hdr: CaHeader,
}

/// Why a monitor update goes out as an error event instead.
pub(crate) enum EventUnsent {
    /// C `read_reply`'s `dbChannel_get` failed (`camessage.c:540-557`).
    GetFail,
    /// A pre-V49 client cannot take the update's size
    /// (`camessage.c:515-524`); the element count it would have carried.
    TooLarge(u32),
}

impl EventFrame {
    /// Encode `update` for `m`; `None` when the channel's post chain drops it.
    pub(crate) fn encode(
        m: &CircuitMonitor,
        update: super::monitor::Update<'_>,
        outbox: &Outbox,
        minor: u16,
    ) -> Option<Result<Self, EventUnsent>> {
        // The post chain and the long-string conversion, a per-subscription
        // rewrite of a snapshot every other subscriber shares, so it takes the
        // copy-on-write path — and only when it has something to write, so an
        // identity stage (the common case) never copies.
        let mut log = None;
        let delivery = update.prepare(&m.stage, m.data_count, &mut log)?;
        // Header space reserved up front, payload encoded straight into
        // it — see `server::frame` for the C `cas_copy_in_header` shape
        // this ports.
        let count = super::frame::reply_count(m.data_type, delivery.count(), m.data_count);
        let mut frame = FrameBuf::acquire(
            outbox.pool(),
            super::frame::payload_size(m.data_type, count),
        );
        if delivery.encode_dbr_into(frame.dst(), m.data_type).is_err() {
            return Some(Err(EventUnsent::GetFail));
        }
        // CA-268: an EVENT_ADD with explicit `count=1` on a waveform
        // gets one element, not the live N; `size_dbr_reply` owns the
        // request-count rule.
        let element_count = size_dbr_reply(&mut frame, m.data_type, delivery.count(), m.data_count);
        frame.align_payload();

        let mut hdr = CaHeader::new(CA_PROTO_EVENT_ADD);
        // C client TCP parser requires 8-byte aligned postsize.
        if hdr
            .set_payload_size(frame.payload_len(), element_count, minor)
            .is_err()
        {
            return Some(Err(EventUnsent::TooLarge(element_count)));
        }
        hdr.data_type = m.data_type;
        hdr.cid = 1; // ECA_NORMAL
        hdr.available = m.sub_id;
        Some(Ok(Self { frame, hdr }))
    }
}

/// The connection loop's handle on its [`run_circuit_monitors`] task.
/// Dropping it aborts the task: a circuit can end by the teardown, an error
/// return further up, or `handle_client`'s future being dropped, and only
/// this handle's drop is on all of those paths.
/// The options a record-field update encodes are read at delivery, as
/// `dbGet` reads them (`dbAccess.c:336-414`); the event supplies value,
/// alarm, time and utag only.
#[cfg(test)]
mod denied_event_frame {
    use super::*;
    use epics_base_rs::types::{DBR_DOUBLE, DBR_TIME_DOUBLE};

    /// A count-0 EVENT_ADD without read access is answered with count 0 and a
    /// `dbr_size_n(type, 0)` body. softIoc R7.0.10 with `RULE(1,NONE)`, a raw
    /// client's reply on an ai and a 4-element waveform alike:
    ///
    /// ```text
    /// dbr=6:  cmd=1 postsize=0  type=6  count=0 cid(status)=0x170
    /// dbr=20: cmd=1 postsize=16 type=20 count=0 cid(status)=0x170 body=0*16
    /// ```
    #[epics_macros_rs::epics_test]
    async fn an_autosize_denial_is_count_0_with_a_zero_count_body() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "X") { field(VAL, "1.5") }
record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "4") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        for name in ["X", "W"] {
            for (data_type, postsize) in [(DBR_DOUBLE, 0), (DBR_TIME_DOUBLE, 16)] {
                let target = ChannelTarget::RecordField {
                    record: db.get_record(name).unwrap(),
                    field: "VAL".into(),
                };
                let m = super::delivery_reads_options::monitor(&db, target, data_type);
                let (outbox, mut drain) = crate::server::outbox::channel();
                send_denied_event(
                    &m,
                    &outbox,
                    crate::protocol::CA_MINOR_VERSION,
                    &mut LastSent::Update,
                );
                let frame = drain.try_next().expect("one frame");
                let word = |i: usize| u16::from_be_bytes([frame[i], frame[i + 1]]);
                assert_eq!(
                    (word(0), word(2), word(4), word(6)),
                    (CA_PROTO_EVENT_ADD, postsize, data_type, 0),
                    "{name} dbr={data_type}"
                );
                assert_eq!(
                    u32::from_be_bytes(frame[8..12].try_into().unwrap()),
                    ECA_NORDACCESS
                );
                assert_eq!(frame.len(), 16 + postsize as usize);
                assert!(frame[16..].iter().all(|&b| b == 0));
            }
        }
    }
}

#[cfg(test)]
mod delivery_reads_options {
    use super::*;
    use epics_base_rs::server::pv::MonitorEvent;
    use epics_base_rs::server::recgbl::EventMask;
    use epics_base_rs::server::snapshot::Snapshot;
    use epics_base_rs::types::{
        DBR_CLASS_NAME, DBR_CTRL_DOUBLE, DBR_DOUBLE, DBR_GR_DOUBLE, DBR_STS_DOUBLE,
        DBR_TIME_DOUBLE, DBR_TIME_STRING, EpicsValue, decode_dbr,
    };

    async fn ai_db() -> Arc<PvDatabase> {
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "X",
            Box::new(epics_base_rs::server::records::ai::AiRecord::new(1.0)),
        )
        .await
        .unwrap();
        db.put_pv("X.PREC", EpicsValue::Short(4)).await.unwrap();
        db.put_pv("X.EGU", EpicsValue::String("mm".into()))
            .await
            .unwrap();
        db
    }

    pub(super) fn monitor(
        db: &Arc<PvDatabase>,
        target: ChannelTarget,
        data_type: u16,
    ) -> CircuitMonitor {
        CircuitMonitor {
            rights: Arc::new(ChannelRights::new(
                Arc::new(CircuitRights::new(db)),
                target.clone(),
            )),
            target,
            db: db.clone(),
            cid: 0,
            sub_id: 1,
            data_type,
            data_count: 0,
            gate: crate::server::outbox::MonitorGate::open(true),
            stage: super::super::DeliveryStage::plain(),
            req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
            stats: None,
            ended: AtomicBool::new(false),
        }
    }

    fn field(db: &PvDatabase) -> ChannelTarget {
        ChannelTarget::RecordField {
            record: db.get_record("X").unwrap(),
            field: "VAL".into(),
        }
    }

    /// X's live snapshot with what the poster saw: PREC 0, EGU "in", and
    /// the value, alarm, time and utag given.
    fn posted(db: &PvDatabase, value: f64, status: u16, severity: u16) -> MonitorEvent {
        let mut snap = get_full_snapshot(db, &field(db)).unwrap();
        let display = snap.display.as_mut().unwrap();
        display.precision = 0;
        display.units = "in".into();
        snap.value = EpicsValue::Double(value);
        snap.alarm.status = status;
        snap.alarm.severity = severity;
        snap.timestamp = epics_base_rs::types::WallTime::from_unix(1_700_000_000, 500);
        snap.user_tag = 5;
        MonitorEvent::read_log(&mut snap, EventMask::VALUE)
    }

    async fn deliver(m: &CircuitMonitor, event: MonitorEvent) -> Snapshot {
        let (outbox, mut drain) = crate::server::outbox::channel();
        match &m.target {
            ChannelTarget::SimplePv(_) => {
                crate::server::monitor::deliver_monitor_event(
                    m,
                    event,
                    &outbox,
                    crate::protocol::CA_MINOR_VERSION,
                )
                .await
            }
            ChannelTarget::RecordField { .. } => {
                deliver_record_field_event(m, event, &outbox, crate::protocol::CA_MINOR_VERSION)
                    .await
            }
        }
        let frame = drain.try_next().expect("one frame");
        assert_eq!(u16::from_be_bytes([frame[0], frame[1]]), CA_PROTO_EVENT_ADD);
        let count = u16::from_be_bytes([frame[6], frame[7]]) as usize;
        decode_dbr(m.data_type, &frame[16..], count).unwrap()
    }

    /// An update for a subscription already without read access sends its
    /// no-read notice at once, though the send buffer has no room for a
    /// value.
    #[epics_macros_rs::epics_test]
    async fn a_denied_update_does_not_wait_for_room() {
        use crate::protocol::CA_PROTO_ECHO;
        use crate::server::outbox::MONITOR_CREDIT;
        let db = ai_db().await;
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(
                "UAG(ops) { ops }\nASG(DEFAULT) {\n    RULE(1, READ) { UAG(ops) }\n}\n",
            )
            .unwrap(),
        )));
        let pv = Arc::new(epics_base_rs::server::pv::ProcessVariable::new(
            "S",
            EpicsValue::Double(0.0),
        ));
        for target in [field(&db), ChannelTarget::SimplePv(pv.clone())] {
            let m = monitor(&db, target, DBR_DOUBLE);
            assert!(m.read_denied());
            let (outbox, mut drain) = crate::server::outbox::channel();
            for _ in 0..MONITOR_CREDIT {
                let credit = outbox.reserve().await;
                outbox.push_with(CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec(), credit);
            }
            let minor = crate::protocol::CA_MINOR_VERSION;
            let mut delivery: std::pin::Pin<Box<dyn std::future::Future<Output = ()>>> =
                match &m.target {
                    ChannelTarget::SimplePv(pv) => {
                        let event = MonitorEvent::read_log(&mut pv.snapshot(), EventMask::VALUE);
                        Box::pin(crate::server::monitor::deliver_monitor_event(
                            &m, event, &outbox, minor,
                        ))
                    }
                    ChannelTarget::RecordField { .. } => Box::pin(deliver_record_field_event(
                        &m,
                        posted(&db, 2.5, 0, 0),
                        &outbox,
                        minor,
                    )),
                };
            assert!(
                futures_util::poll!(delivery.as_mut()).is_ready(),
                "the notice does not wait for room"
            );
            let last = std::iter::from_fn(|| drain.try_next())
                .last()
                .expect("frames");
            assert_eq!(u16::from_be_bytes([last[0], last[1]]), CA_PROTO_EVENT_ADD);
            assert_eq!(
                u32::from_be_bytes(last[8..12].try_into().unwrap()),
                ECA_NORDACCESS
            );
        }
    }

    /// A `SimplePv` update larger than a send is encoded with the send buffer
    /// free, so the writer and the circuit's other replies do not wait for
    /// its encode: the delivery starts its frame while the send buffer is
    /// held.
    #[epics_macros_rs::epics_test]
    async fn a_large_simple_pv_update_is_encoded_with_the_send_buffer_free() {
        use futures_util::FutureExt;
        const ELEMENTS: usize = crate::protocol::MAX_TCP;
        let db = ai_db().await;
        let pv = Arc::new(epics_base_rs::server::pv::ProcessVariable::new(
            "W",
            EpicsValue::DoubleArray(vec![1.0; ELEMENTS].into()),
        ));
        let m = Arc::new(monitor(
            &db,
            ChannelTarget::SimplePv(pv.clone()),
            DBR_DOUBLE,
        ));
        let (outbox, mut drain) = crate::server::outbox::channel();
        let deliver = {
            let outbox = outbox.clone();
            move || {
                let event = MonitorEvent::read_log(&mut pv.snapshot(), EventMask::VALUE);
                crate::server::monitor::deliver_monitor_event(
                    &m,
                    event,
                    &outbox,
                    crate::protocol::CA_MINOR_VERSION,
                )
                .now_or_never()
                .expect("credit is free");
            }
        };
        let idle = Arc::strong_count(outbox.pool());

        let held = outbox.hold_send_buffer();
        let delivering = std::thread::spawn(deliver);
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while Arc::strong_count(outbox.pool()) == idle {
            assert!(
                std::time::Instant::now() < deadline,
                "the update waits for the send buffer before it is encoded"
            );
            std::thread::yield_now();
        }
        drop(held);
        delivering.join().expect("the delivery");
        assert!(drain.take().sent_bytes().len() > ELEMENTS * 8);
    }

    /// The record-field delivery decides read access under the send lock
    /// too: an update waiting for room while access is revoked goes out as
    /// `no_read_access_event`, not as a value behind the no-read notice.
    #[epics_macros_rs::epics_test]
    async fn a_record_update_waiting_for_room_is_denied_once_access_is_revoked() {
        use crate::protocol::{CA_PROTO_ACCESS_RIGHTS, CA_PROTO_ECHO};
        use crate::server::outbox::MONITOR_CREDIT;
        let db = ai_db().await;
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(
                "UAG(ops) { ops }\nASG(DEFAULT) {\n    RULE(1, READ) { UAG(ops) }\n}\n",
            )
            .unwrap(),
        )));
        let m = monitor(&db, field(&db), DBR_DOUBLE);
        let identity = |user: &str| {
            let mut id = ClientIdentity::clone(&m.rights.circuit.identity.load());
            id.user = UserIdentity::Claimed(user.into());
            m.rights.circuit.identity.store(Arc::new(id));
        };
        identity("ops");
        let (outbox, mut drain) = crate::server::outbox::channel();
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec(), credit);
        }
        let mut delivery = Box::pin(deliver_record_field_event(
            &m,
            posted(&db, 2.5, 0, 0),
            &outbox,
            crate::protocol::CA_MINOR_VERSION,
        ));
        assert!(
            futures_util::poll!(delivery.as_mut()).is_pending(),
            "the update waits for room"
        );

        identity("nobody");
        let mut notice = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
        notice.cid = m.cid;
        outbox.push(notice.to_bytes().to_vec());
        let mut wire: Vec<Vec<u8>> = std::iter::from_fn(|| drain.try_next()).collect();
        assert!(futures_util::poll!(delivery.as_mut()).is_ready());
        wire.extend(std::iter::from_fn(|| drain.try_next()));

        let cmmd = |f: &[u8]| u16::from_be_bytes([f[0], f[1]]);
        let statuses: Vec<u32> = wire
            .iter()
            .skip_while(|f| cmmd(f) != CA_PROTO_ACCESS_RIGHTS)
            .filter(|f| cmmd(f) == CA_PROTO_EVENT_ADD)
            .map(|f| u32::from_be_bytes(f[8..12].try_into().unwrap()))
            .collect();
        assert_eq!(statuses, [ECA_NORDACCESS]);
    }

    #[epics_macros_rs::epics_test]
    async fn a_ctrl_update_carries_the_records_prec_not_the_events() {
        let db = ai_db().await;
        let m = monitor(&db, field(&db), DBR_CTRL_DOUBLE);
        let got = deliver(&m, posted(&db, 1.5, 0, 0)).await;
        assert_eq!(got.precision(), Some(4));
        assert_eq!(got.value, EpicsValue::Double(1.5));
    }

    /// A value-mode `ts` log is a DBF_ULONG, so `dbGet` turns DBR_PRECISION
    /// off and keeps units and limits (`dbAccess.c:387-394`). softIoc
    /// R7.0.10, `caget -d DBR_CTRL_DOUBLE 'T.VAL{"ts":{"num":"sec"}}'` on an
    /// ai with PREC 3, EGU mm, HOPR 10, LOPR -10: `Units: mm`,
    /// `Precision: 0`, `Hi disp limit: 10`; `{"num":"dbl"}`: `Precision: 3`.
    #[epics_macros_rs::epics_test]
    async fn a_ts_seconds_ctrl_update_carries_no_prec() {
        use epics_base_rs::server::database::filters::{
            FilterChain,
            ts::{TimestampFilter, TsMode},
        };
        let db = ai_db().await;
        db.put_pv("X.HOPR", EpicsValue::Double(10.0)).await.unwrap();
        for (mode, prec) in [(TsMode::Seconds, 0), (TsMode::Double, 4)] {
            let mut chain = FilterChain::new();
            chain.push(Arc::new(TimestampFilter::with_mode(mode)));
            let mut m = monitor(&db, field(&db), DBR_CTRL_DOUBLE);
            m.stage = super::super::DeliveryStage::new(
                &m.target,
                chain,
                super::super::LongStringMode::Plain,
                1,
                DBR_CTRL_DOUBLE,
            );
            let got = deliver(&m, posted(&db, 1.5, 0, 0)).await;
            assert_eq!(got.precision(), Some(prec), "{mode:?}");
            let display = got.display.as_ref().unwrap();
            assert_eq!(display.units, "mm", "{mode:?}");
            assert_eq!(display.upper_disp_limit, 10.0, "{mode:?}");
        }
    }

    /// A string conversion reads the record's PREC too (`getDoubleString`).
    #[epics_macros_rs::epics_test]
    async fn a_time_string_update_formats_with_the_records_prec() {
        let db = ai_db().await;
        let m = monitor(&db, field(&db), DBR_TIME_STRING);
        let got = deliver(&m, posted(&db, 1.5, 0, 0)).await;
        assert_eq!(got.value, EpicsValue::String("1.5000".into()));
    }

    #[epics_macros_rs::epics_test]
    async fn a_time_update_reads_nothing_from_the_record() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let db = ai_db().await;
        let m = monitor(&db, field(&db), DBR_TIME_DOUBLE);
        let before = LIVE_OPTION_READS.load(Ordering::Relaxed);
        for v in 0..5 {
            deliver(&m, posted(&db, f64::from(v), 0, 0)).await;
        }
        assert_eq!(LIVE_OPTION_READS.load(Ordering::Relaxed) - before, 0);
    }

    /// `caput X.EGU` posts no DBE_PROPERTY on an ai, yet the next GR update
    /// carries the new units, as `getOptions` reads them at delivery.
    #[epics_macros_rs::epics_test]
    async fn a_gr_update_after_an_egu_put_carries_the_new_units() {
        let db = ai_db().await;
        let m = monitor(&db, field(&db), DBR_GR_DOUBLE);
        let event = posted(&db, 2.0, 0, 0);
        db.put_pv("X.EGU", EpicsValue::String("km".into()))
            .await
            .unwrap();
        let got = deliver(&m, event).await;
        assert_eq!(
            got.units().map(|u| u.as_str_lossy().into_owned()),
            Some("km".into())
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_class_name_update_carries_the_record_type_and_a_simple_pv_none() {
        let db = ai_db().await;
        let m = monitor(&db, field(&db), DBR_CLASS_NAME);
        let got = deliver(&m, posted(&db, 2.0, 0, 0)).await;
        assert_eq!(got.class_name.as_deref(), Some("ai"));

        let pv = Arc::new(epics_base_rs::server::pv::ProcessVariable::new(
            "S",
            EpicsValue::Double(0.0),
        ));
        let m = monitor(&db, ChannelTarget::SimplePv(pv.clone()), DBR_CLASS_NAME);
        let (outbox, mut drain) = crate::server::outbox::channel();
        let event = MonitorEvent::read_log(&mut pv.snapshot(), EventMask::VALUE);
        crate::server::monitor::deliver_monitor_event(
            &m,
            event,
            &outbox,
            crate::protocol::CA_MINOR_VERSION,
        )
        .await;
        let frame = drain.try_next().expect("one frame");
        assert_eq!(&frame[16..56], &[0u8; 40][..]);
    }

    /// A STSACK update carries the record's ACKT/ACKS (`dbAccess.c:361-362`),
    /// whatever the event holds. softIoc R7.0.10, `caget -d
    /// DBR_STSACK_STRING` after PINI on the same records:
    ///
    /// ```text
    /// X   Status: HIHI  Severity: MAJOR    Ack transient?: YES  Ack severity: MAJOR
    /// SI  Status: LINK  Severity: INVALID  Ack transient?: YES  Ack severity: INVALID
    /// ```
    #[epics_macros_rs::epics_test]
    async fn a_stsack_update_carries_the_records_ackt_and_acks() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ai, "X") { field(HIHI, "5") field(HHSV, "MAJOR") field(VAL, "10") }
record(stringin, "SI") { field(SIMM, "YES") field(SIOL, "abc") field(SIMS, "MAJOR") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        for (name, want) in [("X", (1, 2)), ("SI", (1, 3))] {
            db.process_record(name)
                .await
                .or_else(epics_base_rs::error::CaError::unless_process_status)
                .unwrap();
            let target = ChannelTarget::RecordField {
                record: db.get_record(name).unwrap(),
                field: "VAL".into(),
            };
            let mut snap = get_full_snapshot(&db, &target).unwrap();
            snap.alarm.ackt = Some(0);
            snap.alarm.acks = Some(0);
            let event = MonitorEvent::read_log(&mut snap, EventMask::ALARM);
            let m = monitor(&db, target, epics_base_rs::types::DBR_STSACK_STRING);
            let (outbox, mut drain) = crate::server::outbox::channel();
            deliver_record_field_event(&m, event, &outbox, crate::protocol::CA_MINOR_VERSION).await;
            let frame = drain.try_next().expect("one frame");
            let word = |i: usize| u16::from_be_bytes([frame[16 + i], frame[17 + i]]);
            assert_eq!((word(4), word(6)), want, "{name} ackt/acks");
        }
    }

    /// Value, status, severity and time are the posted ones on every class,
    /// whatever the record holds by delivery.
    #[epics_macros_rs::epics_test]
    async fn value_alarm_and_time_are_the_events_on_every_class() {
        let db = ai_db().await;
        let event = posted(&db, 7.0, 3, 1);
        db.put_pv("X.VAL", EpicsValue::Double(9.0)).await.unwrap();
        for data_type in [
            DBR_DOUBLE,
            DBR_STS_DOUBLE,
            DBR_TIME_DOUBLE,
            DBR_GR_DOUBLE,
            DBR_CTRL_DOUBLE,
        ] {
            let m = monitor(&db, field(&db), data_type);
            let got = deliver(&m, event.clone()).await;
            assert_eq!(got.value, EpicsValue::Double(7.0), "{data_type}");
            if data_type != DBR_DOUBLE {
                assert_eq!(
                    (got.alarm.status, got.alarm.severity),
                    (3, 1),
                    "{data_type}"
                );
            }
            if data_type == DBR_TIME_DOUBLE {
                assert_eq!(got.timestamp, event.time());
            }
        }
        // utag rides no CA DBR, so it is held at the source.
        let m = monitor(&db, field(&db), DBR_CTRL_DOUBLE);
        let mut read = None;
        crate::server::monitor::with_live_options(
            m.data_type,
            std::borrow::Cow::Owned(event),
            &mut read,
            || m.live_options(),
        )
        .unwrap();
        let read = read.expect("a CTRL update encodes the channel read");
        assert_eq!(read.user_tag, 5);
    }
}

/// C `search_reply_tcp`'s answer to `hdr` once whether its name exists is
/// known, which pcas gives the same way when the exist test completes later
/// (`casStrmClient.cc:1257-1287`): a reply when it exists, NOT_FOUND when it
/// does not and the client asked for one.
fn search_answer_tcp(hdr: &CaHeader, found: bool, tcp_port: u16, minor: u16) -> Option<Vec<u8>> {
    if found {
        // C parity: `search_reply_tcp`
        // (`rsrv/camessage.c:2275-2277`) sends:
        //   m_postsize  = 0  (no payload — TCP search reply
        //                 carries no minor-version trailer,
        //                 unlike UDP)
        //   m_dataType  = ca_server_port (carries the port)
        //   m_count     = 0
        //   m_cid       = ~0U (INADDR_BROADCAST — tells client
        //                 to use TCP peer addr as server IP;
        //                 libca `tcpiiu::searchRespNotify`
        //                 explicitly checks `msg.m_cid !=
        //                 INADDR_BROADCAST` and falls back to
        //                 `this->address()` on the sentinel)
        //   m_available = client's m_available (the cid)
        //
        // The previous code wrote `m_cid = 0` (INADDR_ANY) and
        // an 8-byte minor-version payload. C libca client at
        // `tcpiiu.cpp:2209` treats anything != INADDR_BROADCAST
        // as a literal IP, so `m_cid = 0` would surface as a
        // server at 0.0.0.0:port — unroutable. With this fix
        // the reply is now byte-equivalent to the C softIoc.
        let mut resp = CaHeader::new(CA_PROTO_SEARCH);
        resp.data_type = tcp_port;
        resp.set_payload_size(0, 0, minor)
            .expect("a zero-payload, zero-count reply is never extended");
        resp.cid = u32::MAX; // ~0U — "use TCP peer addr"
        resp.available = hdr.available;
        return Some(resp.to_bytes().to_vec());
    }
    if hdr.data_type != CA_DO_REPLY {
        // Otherwise silent — clients without CA_DO_REPLY treat absence
        // as "this server doesn't have it" and move on.
        return None;
    }
    // Explicit negative reply requested — send NOT_FOUND so
    // the client doesn't have to wait for a search timeout.
    //
    // C parity: `search_fail_reply` (rsrv/camessage.c:2075-2089)
    // copies the request's `m_dataType`/`m_count`/`m_cid`/
    // `m_available` verbatim into the response. The previous
    // Rust path overwrote `count` with the server's
    // CA_MINOR_VERSION and `cid` with the request's
    // `m_available` (which happens to equal `m_cid` for
    // libca search frames, but the parity intent is
    // "echo m_cid"). With this fix the reply is byte-
    // equivalent to a C softIoc fail reply.
    match copy_in_header(
        CA_PROTO_NOT_FOUND,
        hdr.data_type,
        hdr.actual_count(),
        hdr.cid,
        hdr.available,
        &[],
        minor,
    ) {
        Ok(frame) => Some(frame),
        // `camessage.c:2079-2085`, `__FILE__`/`__LINE__` as softIoc
        // prints them; the circuit stays.
        Err(ExtendedHeaderUnsupported) => {
            epics_base_rs::runtime::log::errlog_printf(
                "../rsrv/camessage.c at 2138: should always get sufficient space for \
                 search fail reply?\n",
            );
            None
        }
    }
}

/// A circuit's SEARCHes whose lookup did not answer at once, held in the
/// server's [`WaitingSearches`]. Each resolves on a task of its own, so it
/// holds up no other request, and ends with the circuit.
pub(crate) struct CircuitSearches {
    waiting: Arc<WaitingSearches>,
    circuit: usize,
    /// Closed with the circuit.
    #[cfg(tokio_backend)]
    open: tokio::sync::watch::Sender<()>,
}

impl CircuitSearches {
    pub(crate) fn new(waiting: Arc<WaitingSearches>) -> Self {
        Self {
            circuit: waiting.circuit(),
            waiting,
            #[cfg(tokio_backend)]
            open: tokio::sync::watch::Sender::default(),
        }
    }

    fn look_up(
        &self,
        lookup: NameSearch,
        known: bool,
        hdr: &CaHeader,
        peer: SocketAddr,
        name: &[u8],
    ) -> LookUp {
        let asked = || Asked {
            over: Over::Circuit {
                circuit: self.circuit,
                echoed: (hdr.data_type, hdr.actual_count(), hdr.cid),
            },
            peer,
            cid: hdr.available,
            name: name.into(),
        };
        self.waiting.look_up(lookup, known, asked, None)
    }

    #[cfg(tokio_backend)]
    fn spawn(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        search: crate::server::udp::DeferredSearch,
        answer: impl FnOnce(bool) -> Option<Vec<u8>> + Send + 'static,
        outbox: Outbox,
    ) {
        let mut open = self.open.subscribe();
        reactor.spawn(async move {
            tokio::select! {
                biased;
                _ = open.changed() => {}
                () = async {
                    let Some((found, place)) = search.resolve().await else {
                        return;
                    };
                    if let Some(frame) = answer(found) {
                        let credit = outbox.reserve().await;
                        // Before the answer, which the client may ask again on.
                        drop(place);
                        outbox.push_with(frame, credit);
                        outbox.flush();
                    }
                } => {}
            }
        });
    }
}

struct CircuitMonitors {
    task: epics_base_rs::runtime::task::TaskAbortHandle,
}

impl Drop for CircuitMonitors {
    fn drop(&mut self) {
        self.task.abort();
    }
}

/// What a READ / READ_NOTIFY keeps while its snapshot is fetched: the request
/// header, and its element count after the gates' clamp.
#[derive(Clone, Copy)]
pub(crate) struct ReadRequest {
    hdr: CaHeader,
    count: u32,
}

/// What [`on_read`] did with a READ / READ_NOTIFY.
pub(crate) enum ReadStep {
    /// Answered, or refused, now; any reply is queued to the outbox.
    Done,
    /// The PV cannot answer now, or an earlier read of its channel is still
    /// parked: the driver parks it ([`ClientState::park_read`]).
    Park(Arc<ParkedRead>),
}

/// A GET's snapshot, as `get_read_snapshot` gives it.
type ReadResult =
    Result<Option<epics_base_rs::server::snapshot::Snapshot>, epics_base_rs::error::CaError>;

/// PCAS `casAsyncReadIOI`: this circuit's GETs that could not answer at once.
///
/// Each is answered where its value arrives, by whoever completes the PV's
/// read: with a [`ReadForward`](epics_base_rs::server::pv::ReadForward) that
/// is the task that posts the PV's updates, so the reply enters the send
/// buffer before any update that follows it is posted.
///
/// One channel's replies leave in request order, so a read that settles ahead
/// of an earlier one on its channel waits for it. A channel retired with reads
/// still parked takes them unanswered, as `casChannelI`'s destructor does with
/// `destroyAllIO`.
#[derive(Default)]
pub(crate) struct ParkedReads {
    parked: Arc<Parked>,
    next_token: u64,
}

/// The PVs that followed a source when this client last heard of a write of
/// its own to them, whichever channel it used: its next GET of one asks the
/// source, until the stored value shows what the client may know. Each is
/// kept by its address, which the entry keeps from being another's. Unset on
/// a circuit with no such write.
#[derive(Default)]
struct OwnWrites(std::sync::OnceLock<parking_lot::Mutex<HashMap<usize, OwnWrite>>>);

struct OwnWrite {
    pv: std::sync::Weak<epics_base_rs::server::pv::ProcessVariable>,
    mark: epics_base_rs::server::pv::WriteMark,
}

impl OwnWrites {
    /// The client is about to hear of its write to `pv`: it was taken, or its
    /// put callback is answered, however it ended.
    fn mark(&self, pv: &Arc<epics_base_rs::server::pv::ProcessVariable>) {
        let Some(mark) = pv.mark_write() else {
            return;
        };
        let mut writes = self.0.get_or_init(Default::default).lock();
        if writes.len() == writes.capacity() {
            writes.retain(|_, write| write.pv.strong_count() > 0);
            let kept = writes.len();
            writes.reserve(kept);
        }
        let pv = Arc::downgrade(pv);
        writes
            .entry(pv.as_ptr() as usize)
            .and_modify(|write| write.mark = write.mark.max(mark))
            .or_insert(OwnWrite { pv, mark });
    }

    /// Whether a GET of `target` has to ask its source first.
    fn awaited(&self, target: &ChannelTarget) -> bool {
        let (Some(writes), ChannelTarget::SimplePv(pv)) = (self.0.get(), target) else {
            return false;
        };
        let key = Arc::as_ptr(pv) as usize;
        let mut writes = writes.lock();
        let Some(write) = writes.get(&key) else {
            return false;
        };
        let shown = pv.shows(write.mark);
        if shown {
            writes.remove(&key);
        }
        !shown
    }
}

/// The parked reads as those who complete them see them.
#[derive(Default)]
struct Parked {
    /// Per channel, in request order. Never held while a lock is waited for:
    /// the connection loop takes it for every read. A read answered leaves
    /// under the send lock that its reply is appended under, so whoever finds
    /// its channel empty and takes that lock is behind the reply.
    channels: parking_lot::Mutex<HashMap<u32, std::collections::VecDeque<ParkedSlot>>>,
}

/// A read [`on_read`] left to be answered later, with all its reply takes from
/// the channel and the circuit.
pub(crate) struct ParkedRead {
    read: ReadRequest,
    /// The stored value may not show the client's own write yet, so it is
    /// fetched anew first.
    refresh: bool,
    cid: u32,
    target: ChannelTarget,
    rights: Arc<ChannelRights>,
    filter_suffix: Option<String>,
    long_string_mode: LongStringMode,
    field_element_count: u32,
    minor: CircuitMinor,
    db: Arc<PvDatabase>,
    outbox: Outbox,
}

struct ParkedSlot {
    token: u64,
    read: Arc<ParkedRead>,
    owner: ReadOwner,
    /// Keeps the read asked for; a record's needs none.
    _asker: Option<epics_base_rs::server::pv::ReadAsker>,
    /// Sends the read, where that could not be done at once.
    sender: Option<ReadSender>,
    /// The result, held while an earlier read of the channel is still
    /// unanswered.
    settled: Option<ReadResult>,
}

/// A parked read leaves by being answered, by its channel's retirement or
/// with the circuit; each drops it, off every lock, and with it all that is
/// kept for the read elsewhere: its sender stops here, and its
/// [`ReadAsker`](epics_base_rs::server::pv::ReadAsker) takes it out of the
/// line it waits in.
impl Drop for ParkedSlot {
    fn drop(&mut self) {
        if let Some(ReadSender::Task(task)) = &self.sender {
            task.abort();
        }
    }
}

/// What is left of sending a parked read once its first poll has given it its
/// place.
type ReadSending = futures_util::future::BoxFuture<'static, ()>;

enum ReadSender {
    Task(epics_base_rs::runtime::task::TaskAbortHandle),
    /// Polled by the event thread, which has it out of here meanwhile.
    Waiting(ReadSending),
}

/// Who sends a circuit's parked reads on, and puts their replies on the wire.
#[derive(Clone)]
enum ReadOwner {
    /// The async server: a task for each, and the circuit's writer.
    Reactor(epics_base_rs::runtime::task::Reactor),
    /// The blocking driver: its event thread does both, so that no source
    /// holds up the client's requests.
    EventThread(std::sync::Weak<epics_base_rs::server::event_queue::EventUser>),
}

impl ReadOwner {
    /// Go on with `sending` until it is done or its read is gone.
    fn send_on(&self, parked: &Arc<Parked>, sid: u32, token: u64, sending: ReadSending) {
        match self {
            Self::Reactor(reactor) => {
                let task = reactor.spawn(sending).abort_handle();
                parked.with_slot(sid, token, |slot| {
                    slot.sender = Some(ReadSender::Task(task));
                });
            }
            Self::EventThread(events) => {
                parked.with_slot(sid, token, |slot| {
                    slot.sender = Some(ReadSender::Waiting(sending));
                });
                let watch = ReadWatch {
                    events: events.clone(),
                    parked: Arc::downgrade(parked),
                    sid,
                    token,
                    joined: AtomicBool::new(false),
                };
                Arc::new(watch).join();
            }
        }
    }

    /// Put the replies appended to `outbox` on the wire.
    fn flush(&self, outbox: &Outbox) {
        match self {
            Self::Reactor(_) => outbox.flush(),
            // The event thread sends what is staged before it waits again.
            Self::EventThread(events) => {
                if let Some(events) = events.upgrade() {
                    events.post_io_reply(Vec::new(), None);
                }
            }
        }
    }
}

/// The waker of a read the event thread sends on: it queues the read among the
/// circuit's replies, behind the monitor updates queued before, so that a
/// source that keeps waking itself does not hold them up. It holds the circuit
/// and its reads weakly, as [`WriteWatch`] does.
struct ReadWatch {
    events: std::sync::Weak<epics_base_rs::server::event_queue::EventUser>,
    parked: std::sync::Weak<Parked>,
    sid: u32,
    token: u64,
    joined: AtomicBool,
}

impl ReadWatch {
    fn join(self: Arc<Self>) {
        if self.joined.swap(true, Ordering::AcqRel) {
            return;
        }
        if let Some(events) = self.events.upgrade() {
            events.post_reply(Vec::new(), Some(Box::new(self)));
        }
    }

    fn send_on(self: Arc<Self>) {
        // Cleared before the poll, so a wake-up during it joins again.
        self.joined.store(false, Ordering::Release);
        let sender = self.with_slot(|slot| slot.sender.take()).flatten();
        let Some(ReadSender::Waiting(mut sending)) = sender else {
            return;
        };
        let waker = std::task::Waker::from(self.clone());
        let mut cx = std::task::Context::from_waker(&waker);
        if sending.as_mut().poll(&mut cx).is_pending() {
            self.with_slot(|slot| slot.sender = Some(ReadSender::Waiting(sending)));
        }
    }

    fn with_slot<R>(&self, f: impl FnOnce(&mut ParkedSlot) -> R) -> Option<R> {
        self.parked.upgrade()?.with_slot(self.sid, self.token, f)
    }
}

impl std::task::Wake for ReadWatch {
    fn wake(self: Arc<Self>) {
        self.join();
    }
}

impl ParkedRead {
    /// PCAS `casAsyncReadIOI::cbFuncAsyncIO`: the reply, from the channel and
    /// its rights as they stand now. Rights lost since the request refuse it,
    /// since the notice may have left already.
    fn answer(self: &Arc<Self>, sink: &crate::server::outbox::SendLocked<'_>, fetched: ReadResult) {
        // C's `delete vc` drops the read unanswered (gatePv.cc:599), and
        // the channel retires with SERVER_DISCONN.
        if self.target.is_destroyed() {
            return;
        }
        let minor = self.minor.get();
        let result = self.rights.can_read().then(|| {
            let fetched = fetched?;
            Ok(try_get_read_snapshot_local(&self.db, &self.target).unwrap_or(fetched))
        });
        if sink.has_room_for(self.reply_len(&result)) {
            return self.reply(sink, sink.pool(), result, minor);
        }
        let read = self.clone();
        sink.push_unbuilt(Box::new(move |sink| {
            read.reply(sink, sink.pool(), result, minor)
        }));
    }

    /// Without a `result` the read is refused: its access is gone. Nothing
    /// ends the circuit here: only a request type that no reply can carry
    /// does, and [`on_read`] parks none.
    fn reply(
        &self,
        writer: &impl FrameSink,
        pool: &Arc<crate::server::frame::FramePool>,
        result: Option<ReadResult>,
        minor: u16,
    ) {
        let answered = match result {
            Some(read) => answer_read(writer, pool, &self.read, self.channel(), read, minor),
            None => refuse_read(writer, &self.read, self.channel(), ECA_NORDACCESS, minor),
        };
        debug_assert!(answered.is_ok(), "{answered:?}");
    }

    fn channel(&self) -> ReadChannel<'_> {
        ReadChannel {
            cid: &self.cid,
            target: &self.target,
            filter_suffix: self.filter_suffix.as_deref(),
            long_string_mode: self.long_string_mode,
            field_element_count: self.field_element_count,
        }
    }

    /// About how many bytes the reply takes: one without a value carries the
    /// count asked for in zeros ([`status_event_frame`]).
    fn reply_len(&self, result: &Option<ReadResult>) -> usize {
        let count = match result {
            Some(Ok(Some(snapshot))) => snapshot.value.count(),
            _ => 0,
        };
        let dbr_type = self.read.hdr.data_type;
        epics_base_rs::types::native_type_for_dbr(dbr_type).map_or(0, |native| {
            let count = count.max(self.read.count) as usize;
            epics_base_rs::types::dbr_buffer_size(dbr_type, native, count)
        })
    }
}

impl Parked {
    /// Record a read's `result`, and answer every read of its channel that
    /// lets answer, in request order. The caller holds no lock.
    fn settle(&self, sid: u32, token: u64, result: ReadResult) {
        let Some(outbox) = self.record(sid, token, result) else {
            return;
        };
        let answered = outbox.with_send_lock(|sink| {
            let mut answered = self.take_settled(sid);
            for slot in &mut answered {
                if let Some(result) = slot.settled.take() {
                    slot.read.answer(sink, result);
                }
            }
            answered
        });
        if let Some(slot) = answered.first() {
            slot.owner.flush(&outbox);
        }
    }

    /// The circuit to answer on, if the channel's next read has its result.
    fn record(&self, sid: u32, token: u64, result: ReadResult) -> Option<Outbox> {
        let mut channels = self.channels.lock();
        let queue = channels.get_mut(&sid)?;
        let slot = queue.iter_mut().find(|slot| slot.token == token)?;
        slot.settled = Some(result);
        let next = queue.front()?;
        next.settled.is_some().then(|| next.read.outbox.clone())
    }

    /// Run `f` on the read `token` of `sid`, if it is still kept. If not, `f`
    /// drops off the lock: a dropped sending may answer its read.
    fn with_slot<R>(
        &self,
        sid: u32,
        token: u64,
        f: impl FnOnce(&mut ParkedSlot) -> R,
    ) -> Option<R> {
        let mut channels = self.channels.lock();
        let queue = channels.get_mut(&sid)?;
        let slot = queue.iter_mut().find(|slot| slot.token == token)?;
        Some(f(slot))
    }

    /// The reads of `sid` that let answer, off the channel.
    fn take_settled(&self, sid: u32) -> Vec<ParkedSlot> {
        let mut settled = Vec::new();
        let mut channels = self.channels.lock();
        if let Some(queue) = channels.get_mut(&sid) {
            while queue.front().is_some_and(|slot| slot.settled.is_some()) {
                settled.extend(queue.pop_front());
            }
            if queue.is_empty() {
                channels.remove(&sid);
            }
        }
        settled
    }
}

impl ClientState {
    /// Park the `read` of channel `sid` that [`on_read`] could not answer.
    pub(crate) async fn park_read(
        &mut self,
        delivery: &SubscriptionDelivery,
        sid: u32,
        read: Arc<ParkedRead>,
    ) {
        let owner = match delivery.spawn_on() {
            Some(reactor) => ReadOwner::Reactor(reactor.clone()),
            None => ReadOwner::EventThread(Arc::downgrade(&self.event_user)),
        };
        self.parked_reads.park(owner, sid, read).await;
    }

    /// The circuit ends: its parked reads go unanswered.
    pub(crate) fn free_parked_reads(&mut self) {
        drop(std::mem::take(&mut self.parked_reads));
    }
}

impl ParkedReads {
    /// Whether a read of `sid` is still unanswered. A circuit that never
    /// parked one takes no lock.
    fn holds(&self, sid: u32) -> bool {
        self.next_token != 0 && self.parked.channels.lock().contains_key(&sid)
    }

    /// Park `read` at the tail of its channel, and send it. The first poll,
    /// made here, gives it its place in the source's send order
    /// ([`read_with`](epics_base_rs::server::pv::ProcessVariable::read_with)),
    /// so requests are sent in the order the client made them; `owner` sends
    /// what is left.
    async fn park(&mut self, owner: ReadOwner, sid: u32, read: Arc<ParkedRead>) {
        let token = self.next_token;
        self.next_token += 1;
        let parked = Arc::downgrade(&self.parked);
        let settle = move |result: CaResult<epics_base_rs::server::snapshot::Snapshot>| {
            if let Some(parked) = parked.upgrade() {
                parked.settle(sid, token, result.map(Some));
            }
        };
        let (pv, asker) = match &read.target {
            ChannelTarget::SimplePv(pv) => {
                let (done, asker) = epics_base_rs::server::pv::ReadDone::new(settle);
                (Some((pv.clone(), done)), Some(asker))
            }
            ChannelTarget::RecordField { .. } => (None, None),
        };
        let (dbr_type, refresh) = (read.read.hdr.data_type, read.refresh);
        self.parked
            .channels
            .lock()
            .entry(sid)
            .or_default()
            .push_back(ParkedSlot {
                token,
                read,
                owner: owner.clone(),
                _asker: asker,
                sender: None,
                settled: None,
            });
        let Some((pv, done)) = pv else {
            // A record answers at once: `answer` reads it.
            return self.parked.settle(sid, token, Ok(None));
        };
        let fetch = async move {
            if refresh {
                pv.refresh_with(dbr_type, done).await
            } else {
                pv.read_with(dbr_type, done).await
            }
        };
        let mut sending = epics_base_rs::runtime::background::facility::contain_future(
            std::panic::AssertUnwindSafe(fetch),
        )
        .map(drop)
        .boxed();
        let sent =
            std::future::poll_fn(|cx| std::task::Poll::Ready(sending.as_mut().poll(cx).is_ready()))
                .await;
        if !sent {
            owner.send_on(&self.parked, sid, token, sending);
        }
    }

    /// PCAS `destroyAllIO`: `sid`'s parked reads go unanswered.
    fn free_channel(&mut self, sid: u32) {
        let freed = self.parked.channels.lock().remove(&sid);
        drop(freed);
    }
}

/// One queued update of `m`, framed into the send buffer under its gate:
/// `false` when EVENT_CANCEL confirmed it while in flight.
fn deliver_update(
    m: &CircuitMonitor,
    event: std::borrow::Cow<'_, epics_base_rs::server::pv::MonitorEvent>,
    sink: &mut impl EventSink,
    client_minor: u16,
) -> bool {
    // Read before the gate, which a cancel can hold this thread
    // in; `None` is a failed get, framed inside it.
    let mut read = None;
    let source =
        super::monitor::with_live_options(m.data_type, event, &mut read, || m.live_options());
    // The gate spans BUILD AND STAGING here, not just the enqueue
    // as on the async path: this driver's frames reach the wire
    // through the client's send buffer, shared with the dispatch
    // thread, so that is where the cancel confirmation could
    // overtake them. Holding it across
    // the stage can park the dispatch thread inside `revoke`, which
    // is what C does too: `db_cancel_event` blocks in
    // `db_sync_event` while the event task is inside a callback
    // that is itself writing under SEND_LOCK.
    //
    // `None` from `deliver` means EVENT_CANCEL confirmed this
    // subscription while the update was in flight; C discards
    // every log still queued for a cancelled subscription
    // (`user_sub == NULL` under LOCKEVQUE), so dropping it is the
    // C answer, not an approximation of one.
    m.gate
        .deliver(|last| {
            // C `db_event_get_field`: one subscription update committed
            // this cycle (PCAS `subscriptionEventsPosted`), counted
            // before the read-access gate.
            if let Some(ref s) = m.stats {
                s.subscription_events_posted.fetch_add(1, Ordering::Relaxed);
            }
            let to = StageNow::new(sink);
            let denied = m.read_denied();
            if denied {
                send_denied_event(m, &to, client_minor, last);
            } else if let Some(update) = source {
                let sent = super::monitor::send_event(
                    m.refusal_channel(),
                    m.data_type,
                    m.data_count,
                    m.sub_id,
                    update,
                    &to,
                    crate::server::outbox::Credit::none(),
                    &m.stage,
                    client_minor,
                    &m.req_hdr,
                );
                if sent {
                    *last = LastSent::Update;
                }
            } else {
                *last = LastSent::Update;
                send_get_fail_event(
                    &to,
                    m.refusal_channel(),
                    m.data_type,
                    m.data_count,
                    m.sub_id,
                    m.reply(client_minor),
                );
            }
            // Frame written (PCAS `subscriptionEventsProcessed`).
            if !denied {
                if let Some(ref s) = m.stats {
                    s.subscription_events_processed
                        .fetch_add(1, Ordering::Relaxed);
                }
            }
        })
        .is_some()
}

/// C `claim_ciu_action`'s answer to a channel it cannot make
/// (`camessage.c:1211-1220`); `reason` is what the audit log records.
fn refuse_create(
    writer: &Outbox,
    state: &ClientState,
    pv_name: &[u8],
    cid: u32,
    reason: Option<&str>,
) {
    let mut fail = CaHeader::new(CA_PROTO_CREATE_CH_FAIL);
    fail.cid = cid;
    writer.push(fail.to_bytes().to_vec());
    if let Some(reason) = reason {
        state.audit("create_chan", pv_name, "", reason);
    }
}

/// What [`still_served`] finds of a channel's target.
enum StillServed {
    Yes,
    /// The existence gate refuses it.
    No,
    /// The PV is gone; its name may be served by another by now.
    Removed,
}

/// Whether the database still serves `target` as `pv_name` to `peer`: a
/// simple PV that the existence gate, if one is installed, still admits, and
/// that was not removed while the gate decided. A record field is never
/// withdrawn.
async fn still_served(
    db: &PvDatabase,
    target: &ChannelTarget,
    pv_name: &[u8],
    peer: SocketAddr,
) -> StillServed {
    let ChannelTarget::SimplePv(pv) = target else {
        return StillServed::Yes;
    };
    let admitted = match db.existence_gate() {
        Some(gate) => gate(pv_name.into(), Some(peer), Lookup::Create).await,
        None => true,
    };
    if pv.is_destroyed() {
        StillServed::Removed
    } else if admitted {
        StillServed::Yes
    } else {
        StillServed::No
    }
}

/// A `CA_PROTO_ERROR` diagnostic. C `vsend_err` formats it with `%s`, so a
/// record name goes on the wire as its bytes.
pub(crate) trait CaDiag {
    fn write_to(&self, out: &mut Vec<u8>);
}

impl CaDiag for [u8] {
    fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(self);
    }
}

impl CaDiag for str {
    fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(self.as_bytes());
    }
}

impl CaDiag for String {
    fn write_to(&self, out: &mut Vec<u8>) {
        out.extend_from_slice(self.as_bytes());
    }
}

impl CaDiag for std::fmt::Arguments<'_> {
    fn write_to(&self, out: &mut Vec<u8>) {
        std::io::Write::write_fmt(out, *self).expect("writing to a Vec cannot fail");
    }
}

impl<T: CaDiag + ?Sized> CaDiag for &T {
    fn write_to(&self, out: &mut Vec<u8>) {
        (**self).write_to(out);
    }
}

impl<A: CaDiag, B: CaDiag, C: CaDiag> CaDiag for (A, B, C) {
    fn write_to(&self, out: &mut Vec<u8>) {
        self.0.write_to(out);
        self.1.write_to(out);
        self.2.write_to(out);
    }
}

/// C `read_reply` frames an update's header from the request before it checks
/// access or reads (`camessage.c:510-528`), so an autosize request stands for
/// every element of the field whatever the value holds. `true` when that
/// header is refused and the refusal has been queued in the update's place.
pub(crate) fn refuse_unframeable_update(
    outbox: &impl FrameSink,
    chan: RefusalChannel<'_>,
    data_type: u16,
    data_count: u32,
    stage: &super::DeliveryStage,
    client_minor: u16,
    // Read only when the update is refused.
    req_hdr: &CaHeader,
) -> bool {
    let count = stage.item_count(data_count);
    if !crate::server::frame::header_refused(data_type, count, client_minor) {
        return false;
    }
    let _ = send_16k_array_client_err(
        outbox,
        req_hdr,
        chan,
        UnloadedReply::ReadReply,
        count,
        client_minor,
    );
    true
}

/// The channel a refusal names, as C `send_err` does: `pciu->cid` in `m_cid`
/// and `RECORD_NAME` in the context. Both are read only when a refusal is
/// reported, as C reads them only inside `send_err`: a monitor update builds
/// one of these per post, and an eager read cost the event thread a line.
#[derive(Clone, Copy)]
pub(crate) struct RefusalChannel<'a> {
    cid: &'a u32,
    target: Option<&'a ChannelTarget>,
}

impl<'a> RefusalChannel<'a> {
    pub(crate) fn new(cid: &'a u32, target: &'a ChannelTarget) -> Self {
        Self {
            cid,
            target: Some(target),
        }
    }

    /// No channel: cid 0 and an empty name.
    #[cfg(test)]
    pub(crate) const UNNAMED: RefusalChannel<'static> = RefusalChannel {
        cid: &0,
        target: None,
    };

    fn pv(&self) -> &'a [u8] {
        self.target.map_or(b"", ChannelTarget::rsrv_record_name)
    }
}

/// Which C reply a refused frame was: the two `send_err` texts differ.
#[derive(Clone, Copy)]
pub(crate) enum UnloadedReply {
    /// `read_action` (`camessage.c:625-631`).
    Read,
    /// `read_reply` (`camessage.c:511-524`), for an update and a READ_NOTIFY.
    /// Its check precedes the access check, so a denied reply draws this text
    /// and `no_read_access_event`'s own is never reached.
    ReadReply,
}

/// Answer `read` with what the PV holds now; `None` when the read must wait.
/// The value is read and its reply appended under one hold of the send lock,
/// as C's `read_reply` calls `dbChannel_get` under `SEND_LOCK`
/// (`camessage.c:504-530`): an update posted after the read cannot leave ahead
/// of the reply.
fn read_and_answer(
    writer: &Outbox,
    db: &PvDatabase,
    read: &ReadRequest,
    chan: ReadChannel<'_>,
    client_minor: u16,
) -> Option<CaResult<()>> {
    writer.with_send_lock(|sink| {
        let snapshot = try_get_read_snapshot_local(db, chan.target)?;
        Some(answer_read(
            sink,
            sink.pool(),
            read,
            chan,
            Ok(snapshot),
            client_minor,
        ))
    })
}

/// C refuses a READ_NOTIFY in the reply's own frame, `m_cid` carrying the
/// status over a zeroed body (`read_reply`, `camessage.c:540-557`), and a
/// READ with an error frame (`read_action`, `camessage.c:634-640`).
fn refuse_read(
    writer: &impl FrameSink,
    read: &ReadRequest,
    chan: ReadChannel<'_>,
    eca_status: u32,
    client_minor: u16,
) -> CaResult<()> {
    let hdr = &read.hdr;
    if hdr.cmmd == CA_PROTO_READ_NOTIFY {
        send_no_read_access_event(
            writer,
            chan.refusal_channel(),
            StatusEvent {
                cmd: CA_PROTO_READ_NOTIFY,
                data_type: hdr.data_type,
                count: read.count,
                available: hdr.available,
                eca_status,
            },
            ReplyContext {
                req_hdr: *hdr,
                client_minor,
            },
        )
    } else {
        send_ca_error(
            writer,
            hdr,
            eca_status,
            *chan.cid,
            chan.target.rsrv_record_name(),
            client_minor,
        )
    }
}

/// The reply to one READ / READ_NOTIFY whose snapshot is in hand: C
/// `read_action` / `read_reply` past `dbChannel_get`, and PCAS `readResponse`
/// / `readNotifyResponse` for one that completed through `ParkedReads`. One
/// function, so a read answered late cannot answer differently from one
/// answered at once.
fn answer_read(
    writer: &impl FrameSink,
    pool: &Arc<crate::server::frame::FramePool>,
    read: &ReadRequest,
    chan: ReadChannel<'_>,
    snapshot: ReadResult,
    client_minor: u16,
) -> CaResult<()> {
    let hdr = &read.hdr;
    let is_notify = hdr.cmmd == CA_PROTO_READ_NOTIFY;
    let requested_type = hdr.data_type;
    let requested_count = read.count;
    let ioid = hdr.available;
    let refuse = |eca_status| refuse_read(writer, read, chan, eca_status, client_minor);
    let snapshot = match snapshot {
        Ok(Some(s)) => s,
        // The PV died under the read: C's `delete vc` drops it
        // unanswered (gatePv.cc:599) and the channel retires with
        // SERVER_DISCONN.
        Err(_) if chan.target.is_destroyed() => return Ok(()),
        Err(e) => {
            tracing::debug!(error = %e, "ca server: read hook (no-cache get) failed");
            return refuse(ECA_GETFAIL);
        }
        // A record field with no value to serve.
        Ok(None) => return refuse(ECA_BADCHID),
    };
    // run the channel filter chain on the read value
    // before DBR encoding. epics-base `dbChannelRunPreChain`
    // (db_access.c:160-168 / dbChannel.c:641-648) runs the same
    // pre-chain on a filtered read channel. `apply_to_read_snapshot`
    // uses read context, so stream-only filters (`dec`/`sync`)
    // pass through while `arr`/`ts`/`dbnd` transform; an empty
    // chain (no suffix / malformed) is the identity. Applied
    // BEFORE the requested-count truncate so the client's `-#`
    // count caps the FILTERED result, matching C (arr slices
    // first, then the count limits).
    // C's `dbChannel` order whatever the JSON order: the pre chain,
    // then the post chain on a `$` channel's char image.
    // `Err` is a request type `dbGet` refuses (`S_db_badDbrtype`).
    let snapshot = prepare_read(
        chan.target,
        chan.filter_chain(),
        chan.long_string_mode,
        chan.field_element_count,
        requested_type,
        requested_count,
        snapshot,
    );

    // Sans-io boundary: `snapshot` is now fully materialized — the
    // filter chain, long-string mode, and the STSACK / CLASS_NAME
    // field reads (all above) are the only I/O this command needs.
    // `build_read_reply` turns the finished snapshot and the request
    // parameters into the exact wire frame as a pure, socket-free
    // computation; the connection loop's outbox owner is the only
    // code that touches the socket. Emit by pushing the bytes.
    let reply = snapshot
        .map_err(|_| ReadReplyError::GetFail)
        .and_then(|snapshot| {
            build_read_reply(
                pool,
                requested_type,
                requested_count,
                is_notify,
                &snapshot,
                *chan.cid,
                ioid,
                client_minor,
            )
        });
    match reply {
        Ok(frame) => writer.push(frame),
        Err(ReadReplyError::BadType) => {
            // C `read_action` (camessage.c:616-620) checks
            // `INVALID_DB_REQ(m_dataType)` (type >
            // LAST_BUFFER_TYPE = 38) BEFORE any DB lookup and
            // returns `RSRV_ERROR` which tears the connection
            // down. Other read-path failures (cas_copy_in_header
            // budget, access denied, dbChannel_get, caNetConvert
            // host-net) all return RSRV_OK and keep the
            // connection — those don't apply here.
            //
            // Rust `encode_dbr` failure with `UnsupportedType`
            // is the direct parallel of INVALID_DB_REQ —
            // emit the error + drop the connection.
            //
            // C `read_notify_action`
            // (`rsrv/camessage.c:695-697`) returns
            // `RSRV_ERROR` on `INVALID_DB_REQ` WITHOUT
            // emitting any wire frame — only the deprecated
            // `read_action` (camessage.c:616-620) calls
            // `send_err(ECA_BADTYPE)` here. Pre-fix Rust
            // sent a CA_PROTO_READ_NOTIFY error frame for
            // the notify path too, an extra wire frame
            // before EOF that rsrv never produces. Mirror C:
            // notify path is silent; only the deprecated
            // READ path emits CA_PROTO_ERROR.
            // outer cid is `pciu->cid`.
            if !is_notify {
                send_ca_error(
                    writer,
                    hdr,
                    ECA_BADTYPE,
                    *chan.cid,
                    chan.target.rsrv_record_name(),
                    client_minor,
                )?;
            }
            return Err(epics_base_rs::error::CaError::Protocol(format!(
                "READ with unsupported DBR type {} (matches C read_action RSRV_ERROR)",
                requested_type
            )));
        }
        Err(ReadReplyError::GetFail) => {
            // The conversion itself refused the field.
            return refuse(ECA_GETFAIL);
        }
        Err(ReadReplyError::Oversize { count }) => {
            // C client TCP parser requires 8-byte aligned postsize.
            // C `read_action` (`camessage.c:622-631`): a reply needing
            // the extended header for a pre-V49 client is not framed —
            // the server answers ECA_16KARRAYCLIENT and keeps the
            // circuit.
            return send_16k_array_client_err(
                writer,
                hdr,
                chan.refusal_channel(),
                if is_notify {
                    UnloadedReply::ReadReply
                } else {
                    UnloadedReply::Read
                },
                count,
                client_minor,
            );
        }
    }
    Ok(())
}

/// C `read_reply` and `read_action`: when `cas_copy_in_header` refuses to
/// frame a reply because the client is pre-CA_V49 and the payload/count needs
/// the 24-byte extended header (`caserverio.c:266-270` returns
/// `ECA_16KARRAYCLIENT`), the server does NOT put the frame on the wire. It
/// answers CA_PROTO_ERROR with that status, echoing the request header, and
/// keeps the circuit. `count` is the element count the refused header carried.
pub(crate) fn send_16k_array_client_err(
    writer: &impl FrameSink,
    request_hdr: &CaHeader,
    chan: RefusalChannel<'_>,
    reply: UnloadedReply,
    count: u32,
    client_minor: u16,
) -> CaResult<()> {
    let what = match reply {
        UnloadedReply::Read => "read",
        UnloadedReply::ReadReply => "read (or subscription update)",
    };
    send_ca_error(
        writer,
        request_hdr,
        ECA_16KARRAYCLIENT,
        *chan.cid,
        (
            format_args!("server unable to load {what} response into protocol buffer PV=\""),
            chan.pv(),
            format_args!(
                "\" dbf={} count={count} avail={} max bytes={}",
                request_hdr.data_type,
                request_hdr.available,
                crate::protocol::max_array_bytes_buffer(),
            ),
        ),
        client_minor,
    )
}

/// The rsrv handler whose `logBadId` (`camessage.c:58-59`) refused a request
/// naming no channel of this client.
#[derive(Clone, Copy)]
pub(crate) enum LogBadId {
    Read,
    ReadNotify,
    Write,
    WriteNotify,
    EventAdd,
    ClearChannel,
    EventCancel,
}

/// C `logBadIdWithFileAndLineno` (`camessage.c:307-320`): `log_header`,
/// then ECA_INTERNAL, cid 0xffffffff, and the `__FILE__.__LINE__` of the
/// handler's `logBadId` as softIoc 8f5015b66 sends them.
pub(crate) fn send_bad_resource_id(
    writer: &Outbox,
    hdr: &CaHeader,
    site: LogBadId,
    state: &ClientState,
) -> CaResult<()> {
    log_request(state, hdr, "bad resource ID");
    let ctx = match site {
        LogBadId::Read => "Bad Resource ID at ../rsrv/camessage.c.614",
        LogBadId::ReadNotify => "Bad Resource ID at ../rsrv/camessage.c.709",
        LogBadId::Write => "Bad Resource ID at ../rsrv/camessage.c.749",
        LogBadId::WriteNotify => "Bad Resource ID at ../rsrv/camessage.c.1674",
        LogBadId::EventAdd => "Bad Resource ID at ../rsrv/camessage.c.1825",
        LogBadId::ClearChannel => "Bad Resource ID at ../rsrv/camessage.c.1939",
        LogBadId::EventCancel => "Bad Resource ID at ../rsrv/camessage.c.2048",
    };
    send_ca_error(
        writer,
        hdr,
        ECA_INTERNAL,
        0xFFFF_FFFF,
        ctx,
        state.client_minor_version(),
    )
}

/// What PCAS `verifyRequest` (`casStrmClient.cc:401-431`) refused a request
/// on a simple PV's channel with.
#[derive(Debug, Clone, Copy)]
struct PcasRefusal {
    /// ECA_BADCHID, ECA_BADTYPE or ECA_BADCOUNT.
    status: u32,
    /// The channel's client cid; `invalidResID` for a retired one.
    cid: u32,
    /// The channel's element count.
    elements: u32,
    /// The channel was retired: its `CA_PROTO_SERVER_DISCONN` is owed on the
    /// circuit's reply queue, and this answer goes behind it.
    retired: bool,
}

/// PCAS `verifyRequest`, which READ, READ_NOTIFY, WRITE, WRITE_NOTIFY and
/// EVENT_ADD run before anything else. `Ok` also for a sid that names no
/// simple PV's channel, live or retired here: rsrv's order holds for it.
/// `allowdyn` admits a count of zero.
fn pcas_verify_request(
    state: &ClientState,
    hdr: &CaHeader,
    allowdyn: bool,
) -> Result<(), PcasRefusal> {
    let entry = match state.channels.get(&hdr.cid) {
        Some(entry) if matches!(entry.target, ChannelTarget::SimplePv(_)) => entry,
        Some(_) => return Ok(()),
        None => return retired_refusal(state, hdr.cid).map_or(Ok(()), Err),
    };
    let count = hdr.actual_count();
    let status = if hdr.data_type > epics_base_rs::types::LAST_BUFFER_TYPE {
        ECA_BADTYPE
    } else if count > entry.final_element_count || (!allowdyn && count == 0) {
        ECA_BADCOUNT
    } else {
        return Ok(());
    };
    Err(PcasRefusal {
        status,
        cid: entry.cid,
        elements: entry.final_element_count,
        retired: false,
    })
}

/// PCAS's refusal of a request naming a channel this server retired: its
/// `chanTable` lookup misses (ECA_BADCHID, `invalidResID`).
fn retired_refusal(state: &ClientState, sid: u32) -> Option<PcasRefusal> {
    state.retired.get(&sid).map(|&elements| PcasRefusal {
        status: ECA_BADCHID,
        cid: 0xFFFF_FFFF,
        elements,
        retired: true,
    })
}

/// PCAS's answer to a request its `chanTable` lookup or `verifyRequest`
/// refused, which each `casStrmClient.cc` (v4.13.3) handler reports with the
/// circuit kept. EVENT_CANCEL, which ends it, is
/// [`cancel_subscription_reply`]'s.
fn answer_pcas_refusal(
    writer: &Outbox,
    hdr: &CaHeader,
    state: &ClientState,
    refusal: PcasRefusal,
) -> CaResult<()> {
    if !refusal.retired {
        return if hdr.cmmd == CA_PROTO_WRITE_NOTIFY {
            refuse_pcas_request(&state.put_answers(writer), hdr, state, refusal)
        } else {
            refuse_pcas_request(writer, hdr, state, refusal)
        };
    }
    // pcas commits a retired channel's SERVER_DISCONN as it leaves the table
    // (`casStrmClient.cc:2171-2209`), so no answer naming it can go ahead.
    let mut frames = Collected::default();
    let refused = refuse_pcas_request(&StageNow::new(&mut frames), hdr, state, refusal);
    if !frames.0.is_empty() {
        state
            .put_answers(writer)
            .queue(CompletionRoute::Events, frames.0, ());
    }
    refused
}

/// Frames gathered for one [`EventUser::post_reply`].
///
/// [`EventUser::post_reply`]: epics_base_rs::server::event_queue::EventUser::post_reply
#[derive(Default)]
struct Collected(Vec<u8>);

impl EventSink for Collected {
    fn stage(&mut self, frame: PooledFrame) {
        self.0.extend_from_slice(&frame);
    }
    fn send(&mut self) {}
}

/// [`answer_pcas_refusal`]'s frames, written to `writer`.
fn refuse_pcas_request(
    writer: &impl FrameSink,
    hdr: &CaHeader,
    state: &ClientState,
    refusal: PcasRefusal,
) -> CaResult<()> {
    let minor = state.client_minor_version();
    let PcasRefusal {
        status,
        cid,
        elements,
        retired: _,
    } = refusal;
    let reply = |frame: Result<Vec<u8>, ExtendedHeaderUnsupported>| {
        writer.push(frame.map_err(|_| {
            epics_base_rs::error::CaError::Protocol(format!(
                "refused SID {}: reply needs the extended header",
                hdr.cid
            ))
        })?);
        Ok(())
    };
    match hdr.cmmd {
        // `readAction`, `writeAction` (`:456-466`, `:1041-1049`); the write's
        // says get.
        CA_PROTO_READ | CA_PROTO_WRITE => {
            send_ca_error(writer, hdr, status, cid, "get request", minor)
        }
        // `eventAddAction` (`:2016-2025`): no context string at all.
        CA_PROTO_EVENT_ADD => {
            writer.push(error_frame(hdr, status, cid, Vec::new(), minor));
            Ok(())
        }
        // `readNotifyFailureResponse` (`:749-762`): `dbr_size_n` zeros, the
        // status in `m_cid`. PCAS sizes them from the request's count alone,
        // bounded only by `malloc` (`clientBufMemoryManager::allocate`), so
        // one request asks it for up to 4 GiB; that C defect is not copied,
        // and the count stops at the channel's, as a live read's does.
        CA_PROTO_READ_NOTIFY => {
            let count = hdr.actual_count().min(elements);
            let zeros = vec![0; align8(dbr_size_n(hdr.data_type, count))];
            reply(copy_in_header(
                CA_PROTO_READ_NOTIFY,
                hdr.data_type,
                count,
                status,
                hdr.available,
                &zeros,
                minor,
            ))
        }
        // `writeNotifyResponseECA_XXX` (`:1240-1251`).
        CA_PROTO_WRITE_NOTIFY => reply(copy_in_header(
            CA_PROTO_WRITE_NOTIFY,
            hdr.data_type,
            hdr.actual_count(),
            status,
            hdr.available,
            &[],
            minor,
        )),
        // `clearChannelAction` (`:2127-2152`): the confirmation, then `logBadId`.
        CA_PROTO_CLEAR_CHANNEL => {
            reply(copy_in_header(
                CA_PROTO_CLEAR_CHANNEL,
                hdr.data_type,
                hdr.actual_count(),
                hdr.cid,
                hdr.available,
                &[],
                minor,
            ))?;
            pcas_log_bad_id(writer, hdr, state, 2151)
        }
        cmmd => unreachable!("command {cmmd} names no channel"),
    }
}

/// PCAS `logBadIdWithFileAndLineno` (`casStrmClient.cc:2925-2950`) for the
/// `logBadId` at `line`, with `__FILE__` as the pcas module build spells it.
fn pcas_log_bad_id(
    writer: &impl FrameSink,
    hdr: &CaHeader,
    state: &ClientState,
    line: u32,
) -> CaResult<()> {
    use std::io::Write;
    const FILE: &str = "../../../../src/pcas/generic/casStrmClient.cc";
    epics_base_rs::runtime::log::errlog_vprintf(format_args!(
        "CAS: bad resource id in \"{FILE}\" at line {line}\n"
    ));
    // `caServerI::dumpMsg` (`caServerI.cc:312-321`) puts this one on stderr.
    let id = state.identity();
    let mut request = b"CAS Request: ".to_vec();
    request.extend_from_slice(id.username());
    request.extend_from_slice(b" on ");
    request.extend_from_slice(id.hostname.as_bytes());
    let _ = writeln!(
        request,
        ": cmd={} cid={} typ={} cnt={} psz={} avail={:x}",
        hdr.cmmd,
        hdr.cid,
        hdr.data_type,
        hdr.actual_count(),
        hdr.actual_postsize(),
        hdr.available
    );
    let _ = epics_libcom_rs::runtime::log::StagedStderr.write_all(&request);
    send_ca_error(
        writer,
        hdr,
        ECA_BADCHID,
        0xFFFF_FFFF,
        format_args!("Bad Resource ID={} detected at {FILE}.{line}", hdr.cid),
        state.client_minor_version(),
    )
}

/// C `dbr_size_n` (`db_access.h:533-534`), whose unsigned arithmetic makes a
/// count of 0 `dbr_size - dbr_value_size`. A `data_type` above 38, where
/// PCAS's ECA_BADTYPE reply reads past `dbr_size`, sizes nothing.
fn dbr_size_n(data_type: u16, count: u32) -> usize {
    let Ok(native) = epics_base_rs::types::native_type_for_dbr(data_type) else {
        return 0;
    };
    let size = epics_base_rs::types::dbr_buffer_size(data_type, native, 1);
    let value_size = native.element_size();
    match count {
        0 => size - value_size,
        n => size + (n as usize - 1) * value_size,
    }
}

/// The two `event_add_action` install failures, each `log_header`, an
/// `ECA_ALLOCMEM` frame and `RSRV_ERROR`; this port's subscription caps
/// fail at the same stages.
#[derive(Clone, Copy)]
enum InstallFailure {
    /// The `event_ext` allocation (`camessage.c:1790-1801`).
    EventExt,
    /// `db_add_event` returning NULL (`camessage.c:1814-1823`).
    DbAddEvent,
}

/// C's answer to an [`InstallFailure`]; the caller ends the circuit.
fn refuse_install(
    writer: &Outbox,
    hdr: &CaHeader,
    state: &ClientState,
    entry: &ChannelEntry,
    failure: InstallFailure,
) -> epics_base_rs::error::CaError {
    let pv = entry.target.rsrv_record_name();
    let (context, before, after) = match failure {
        InstallFailure::EventExt => ("no memory to add subscription", "", ""),
        InstallFailure::DbAddEvent => (
            "no memory to add subscription to db",
            "subscription install into record ",
            " failed",
        ),
    };
    log_request(state, hdr, context);
    let _ = send_ca_error(
        writer,
        hdr,
        ECA_ALLOCMEM,
        entry.cid,
        (before, pv, after),
        state.client_minor_version(),
    );
    epics_base_rs::error::CaError::Protocol(format!(
        "EVENT_ADD on {}: {context}",
        String::from_utf8_lossy(pv)
    ))
}

/// Push a `CA_PROTO_ERROR` reply into the connection outbox. The circuit's
/// writer is the sole owner that drains the outbox to the socket, so this
/// only builds one framed message and enqueues it — see
/// [`build_ca_error_frame`]. Synchronous: enqueueing is a pure buffer
/// push with no I/O, so callers do not `.await` it.
pub(crate) fn send_ca_error(
    writer: &impl FrameSink,
    original_hdr: &CaHeader,
    eca_status: u32,
    chan_cid: u32,
    message: impl CaDiag,
    client_minor: u16,
) -> CaResult<()> {
    writer.push(build_ca_error_frame(
        original_hdr,
        eca_status,
        chan_cid,
        message,
        client_minor,
    ));
    Ok(())
}

/// Build the contiguous wire bytes of a `CA_PROTO_ERROR` reply
/// (response header + echoed request header + diagnostic string). Pure and
/// socket-free — the connection loop writes the returned frame.
pub(crate) fn build_ca_error_frame(
    original_hdr: &CaHeader,
    eca_status: u32,
    chan_cid: u32,
    message: impl CaDiag,
    client_minor: u16,
) -> Vec<u8> {
    // Formatted straight into the one buffer `pad_string` used to allocate, so
    // a `format_args!` context costs nothing beyond it. Cut at a byte count,
    // as `epicsVsnprintf` does.
    let mut error_msg_bytes = Vec::new();
    message.write_to(&mut error_msg_bytes);
    error_msg_bytes.truncate(CA_PROTO_ERROR_MAX_DIAG_LEN);
    error_msg_bytes.push(0);
    error_frame(
        original_hdr,
        eca_status,
        chan_cid,
        error_msg_bytes,
        client_minor,
    )
}

/// [`build_ca_error_frame`] from the diagnostic's bytes, NUL included: PCAS
/// `sendErr` (`casStrmClient.cc:2807-2829`) sends none for a NULL format.
fn error_frame(
    original_hdr: &CaHeader,
    eca_status: u32,
    chan_cid: u32,
    mut error_msg_bytes: Vec<u8>,
    client_minor: u16,
) -> Vec<u8> {
    error_msg_bytes.resize(align8(error_msg_bytes.len()), 0);
    // C `vsend_err` (`rsrv/camessage.c:201-223`) picks the echo's form from
    // the request's ACTUAL size and count — `(m_postsize >= 0xffff ||
    // m_count >= 0xffff) && CA_V49(minor)` — never from the form the request
    // arrived in. Those are different questions in both directions: a
    // normal-form request may carry `m_count == 0xffff`, and an extended
    // request may declare a size and count that both fit in 16 bits.
    //
    // `set_payload_size` is that rule's owner already, which is why the echo
    // is re-derived through it rather than asking the parsed header whether
    // it happened to carry an annex.
    let mut echo = *original_hdr;
    let orig_bytes = match echo.set_payload_size(
        original_hdr.actual_postsize(),
        original_hdr.actual_count(),
        client_minor,
    ) {
        Ok(()) => echo.to_bytes_extended().to_vec(),
        // A pre-V49 peer has no code to parse the 8-byte annex, so C does not
        // withhold the reply: it keeps the 16-byte form and truncates the two
        // fields to `u16` (`htons((ca_uint16_t) curp->m_postsize)`,
        // `camessage.c:215-223`).
        Err(ExtendedHeaderUnsupported) => {
            echo.postsize = original_hdr.actual_postsize() as u16;
            echo.count = original_hdr.actual_count() as u16;
            echo.extended_postsize = None;
            echo.extended_count = None;
            echo.to_bytes().to_vec()
        }
    };
    // payload_size must use the echo header's ACTUAL byte length (16 or 24
    // for extended), not the constant CaHeader::SIZE=16.
    let payload_size = orig_bytes.len() + error_msg_bytes.len();

    let mut resp = CaHeader::new(CA_PROTO_ERROR);
    // A CA_PROTO_ERROR body is a header echo plus a bounded diagnostic
    // string, so it can never reach 0xffff; `set_payload_size` cannot fail
    // here for any peer version.
    resp.set_payload_size(payload_size, 0, client_minor)
        .expect("CA_PROTO_ERROR payload is bounded well below 0xffff");
    resp.cid = chan_cid;
    resp.available = eca_status;

    // Abort-safety: a CA_PROTO_ERROR reply is response-header +
    // echoed-request-header + diagnostic string. Build all three as ONE
    // contiguous frame and issue a single `write_all` so a `send_timeout`
    // cancel cannot leave a partial frame (orphan header) in the shared
    // BufWriter and mis-frame every following message.
    //
    // For a V49 client the echoed request header is emitted in extended form
    // when the original request used the extended layout: a 16-byte header
    // with `m_postsize = 0xffff` plus an 8-byte annex carrying the full
    // 32-bit postsize / count. libca `cac::exceptionRespAction`
    // (`modules/ca/src/client/cac.cpp:1092-1102`) parses the annex first when
    // it sees the 0xffff marker, then walks the diag string from the
    // post-annex offset — so an extended READ/WRITE error round-trips
    // byte-for-byte with libca. `orig_bytes` (computed above) already carries
    // the version-correct 16- or 24-byte form.
    let resp_bytes = resp.to_bytes_extended();
    let mut frame = Vec::with_capacity(resp_bytes.len() + orig_bytes.len() + error_msg_bytes.len());
    frame.extend_from_slice(&resp_bytes);
    frame.extend_from_slice(&orig_bytes);
    frame.extend_from_slice(&error_msg_bytes);
    frame
}

#[cfg(test)]
mod put_answer_order_tests {
    //! The circuit's put answers: what decides the ORDER two of them reach
    //! the wire in, and what `CA_PROTO_CLEAR_CHANNEL` takes out of it.

    use super::{
        CA_PROTO_SERVER_DISCONN, CA_PROTO_WRITE_NOTIFY, CaHeader, ChannelWrite, CompletionRoute,
        DeferredWrite, FrameSink, PendingWriteNotify, PooledFrame, PutLog, PutNotifyCompletion,
        RetiredChannel, WriteNotifyReply,
    };
    use epics_base_rs::server::event_queue::{CircuitEvent, EventUser};
    use std::sync::Arc;

    /// [`pending`], as its channel and the completion owner share it.
    fn deferred(ioid: u32) -> (DeferredWrite, tokio::sync::oneshot::Sender<()>) {
        let (p, tx) = pending(ioid);
        (DeferredWrite::new(p), tx)
    }

    /// One in-flight put-callback plus the sender that ends it, as
    /// `serve_write_head` would have handed it over.
    fn pending(ioid: u32) -> (PendingWriteNotify, tokio::sync::oneshot::Sender<()>) {
        let (tx, rx) = tokio::sync::oneshot::channel();
        let p = PendingWriteNotify {
            rx: super::PutEnd::Chain(rx.into()),
            reply: super::DeferredReply::WriteNotify {
                reply: WriteNotifyReply {
                    write_type: 6,
                    write_count: 1,
                    ioid,
                    req_hdr: CaHeader::new(CA_PROTO_WRITE_NOTIFY),
                },
                eca_status: crate::protocol::ECA_NORMAL,
                cid: 1,
                route: super::CompletionRoute::Events,
            },
            completion: PutNotifyCompletion::new(PutLog::default()).0,
            sid: 1,
            left_writes: Arc::default(),
            own_writes: Arc::default(),
            called_back_by: std::sync::Weak::new(),
        };
        (p, tx)
    }

    /// A channel frees its write once the answer that waits for the send
    /// buffer is out, without keeping its worker.
    #[cfg(tokio_backend)]
    #[test]
    fn the_tasks_behind_a_freed_write_go_on() {
        let (write, _end) = deferred(1);
        let freed = ChannelWrite(write.clone());
        crate::server::outbox::tasks_behind_go_on(write.lock(), move || drop(freed));
        assert!(write.lock().is_none());
    }

    /// Watch `write` for a circuit whose bytes nobody looks at.
    fn watch(write: &DeferredWrite, events: &Arc<EventUser>, route: CompletionRoute) {
        let answers = super::PutAnswers {
            writer: &crate::server::outbox::channel().0,
            events,
        };
        write.watch(&answers, route);
    }

    /// The circuit's next event, which must be a reply.
    fn next_reply(
        events: &EventUser,
    ) -> (
        Vec<u8>,
        Option<epics_base_rs::server::event_queue::ReplyHold>,
    ) {
        match events.poll_next(&mut std::task::Context::from_waker(std::task::Waker::noop())) {
            std::task::Poll::Ready(CircuitEvent::Reply { frame, hold }) => (frame, hold),
            _ => panic!("a reply is due"),
        }
    }

    /// A put's answer is built at its turn, and the channel's next
    /// put-callback is released once it is staged, not by the put's end: the
    /// consumer's staging is what fixes the wire order.
    #[test]
    fn the_successor_is_released_once_the_reply_is_staged() {
        let events = Arc::new(EventUser::new());
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        let (mut p, tx) = pending(0x1111);
        p.completion = completion;
        let write = DeferredWrite::new(p);
        watch(&write, &events, CompletionRoute::Events);
        tx.send(()).unwrap();
        let (frame, hold) = next_reply(&events);
        assert!(
            frame.is_empty() && settled.has_changed().is_ok(),
            "the successor must still be waiting while the reply is owed"
        );
        let mut sink = Staged {
            successor: Some(settled.clone()),
            ..Staged::default()
        };
        let log = sink.log.clone();
        let to = super::StageNow::new(&mut sink);
        assert!(super::stage_reply(
            frame,
            hold,
            &to,
            crate::protocol::CA_MINOR_VERSION
        ));
        assert_eq!(
            *log.lock().unwrap(),
            [(CA_PROTO_WRITE_NOTIFY, 0x1111, true)],
            "nor while the consumer is staging it"
        );
        assert!(
            settled.has_changed().is_err(),
            "and released once it is staged"
        );
    }

    /// The command and `available` of every frame in `bytes`.
    fn frames(mut bytes: &[u8]) -> Vec<(u16, u32)> {
        let mut out = Vec::new();
        while !bytes.is_empty() {
            let hdr = CaHeader::from_bytes(bytes).expect("a whole header");
            out.push((hdr.cmmd, hdr.available));
            bytes = &bytes[CaHeader::SIZE + usize::from(hdr.postsize)..];
        }
        out
    }

    /// The ioid of every WRITE_NOTIFY reply `events` owes, in wire order.
    fn completions(events: &EventUser) -> Vec<u32> {
        super::due_replies(events)
            .iter()
            .flat_map(|f| frames(f))
            .filter(|(cmmd, _)| *cmmd == CA_PROTO_WRITE_NOTIFY)
            .map(|(_, ioid)| ioid)
            .collect()
    }

    /// Two put-callbacks that had both ended when they were handed over leave
    /// in the order they were handed over in, whatever their ioids.
    #[test]
    fn writes_ended_before_the_hand_over_leave_in_hand_over_order() {
        let events = Arc::new(EventUser::new());
        let (second, tx_second) = deferred(0x2222);
        let (first, tx_first) = deferred(0x1111);
        tx_second.send(()).expect("receiver alive");
        tx_first.send(()).expect("receiver alive");
        watch(&second, &events, CompletionRoute::Events);
        watch(&first, &events, CompletionRoute::Events);
        assert_eq!(completions(&events), [0x2222, 0x1111]);
    }

    /// Handed over first does not mean answered first: the write that ended
    /// first does, as C's `putNotifyQue` takes each completion as it comes.
    #[test]
    fn writes_leave_in_the_order_they_ended() {
        let events = Arc::new(EventUser::new());
        let (first, tx_first) = deferred(0x1111);
        let (second, tx_second) = deferred(0x2222);
        watch(&first, &events, CompletionRoute::Events);
        watch(&second, &events, CompletionRoute::Events);
        assert!(completions(&events).is_empty(), "neither has ended");
        tx_second.send(()).expect("receiver alive");
        tx_first.send(()).expect("receiver alive");
        assert_eq!(completions(&events), [0x2222, 0x1111]);
    }

    /// A put served and answered while an earlier one's answer is still owed
    /// goes behind it, by either route: the owed one is given first.
    #[test]
    fn an_answer_in_place_goes_behind_the_ones_owed() {
        for route in [CompletionRoute::Events, CompletionRoute::Stream] {
            let (outbox, _drain) = crate::server::outbox::channel();
            let events = Arc::new(EventUser::new());
            let (earlier, tx) = deferred(0x1111);
            watch(&earlier, &events, route);
            tx.send(()).unwrap();
            let in_place = super::put_notify_response_frame(
                super::NotifyReplyKind::Completion,
                6,
                1,
                crate::protocol::ECA_NORMAL,
                0x2222,
                crate::protocol::CA_MINOR_VERSION,
            )
            .unwrap();
            super::PutAnswers {
                writer: &outbox,
                events: &events,
            }
            .push(in_place);
            assert_eq!(completions(&events), [0x1111, 0x2222]);
        }
    }

    /// The same while the consumer holds the earlier answer, taken off the
    /// queue but not staged yet; once it is back for its next event, an
    /// answer in place goes straight to the stream.
    #[test]
    fn an_answer_in_place_waits_for_the_one_being_staged() {
        let (outbox, mut drain) = crate::server::outbox::channel();
        let events = Arc::new(EventUser::new());
        let answers = super::PutAnswers {
            writer: &outbox,
            events: &events,
        };
        let frame = |ioid| {
            super::put_notify_response_frame(
                super::NotifyReplyKind::Completion,
                6,
                1,
                crate::protocol::ECA_NORMAL,
                ioid,
                crate::protocol::CA_MINOR_VERSION,
            )
            .unwrap()
        };
        let (earlier, tx) = deferred(0x1111);
        watch(&earlier, &events, CompletionRoute::Stream);
        tx.send(()).unwrap();
        let taken = next_reply(&events);
        answers.push(frame(0x2222));
        assert!(drain.try_next().is_none(), "it would overtake 0x1111");
        assert!(super::stage_reply(
            taken.0,
            taken.1,
            &outbox,
            crate::protocol::CA_MINOR_VERSION
        ));
        assert_eq!(completions(&events), [0x2222]);
        answers.push(frame(0x3333));
        let wire: Vec<u8> = std::iter::from_fn(|| drain.try_next()).flatten().collect();
        assert_eq!(
            frames(&wire),
            [
                (CA_PROTO_WRITE_NOTIFY, 0x1111),
                (CA_PROTO_WRITE_NOTIFY, 0x3333)
            ]
        );
    }

    /// Answers that wait in the event queue are owed as staged ones are: a
    /// send's worth of them stops the connection loop until they leave it.
    #[test]
    fn an_answer_waiting_in_the_queue_is_owed() {
        const SEND: u32 = (crate::protocol::MAX_TCP / CaHeader::SIZE) as u32;
        for route in [CompletionRoute::Events, CompletionRoute::Stream] {
            let (outbox, mut drain) = crate::server::outbox::channel();
            let events = Arc::new(EventUser::new());
            let answers = super::PutAnswers {
                writer: &outbox,
                events: &events,
            };
            let ended = |ioid| {
                let (write, tx) = deferred(ioid);
                write.watch(&answers, route);
                tx.send(()).unwrap();
                write
            };
            let refused = |ioid| {
                let frame = super::put_notify_response_frame(
                    super::NotifyReplyKind::Completion,
                    6,
                    1,
                    crate::protocol::ECA_NORMAL,
                    ioid,
                    crate::protocol::CA_MINOR_VERSION,
                );
                answers.push(frame.unwrap());
            };
            let first = ended(0);
            (1..SEND).for_each(refused);
            assert!(outbox.has_room(), "one send may be owed");
            refused(SEND);
            assert!(!outbox.has_room(), "answers in place, {SEND} of them");
            assert!(completions(&events).into_iter().eq(0..=SEND));
            assert!(outbox.has_room(), "they have left the queue");

            let writes: Vec<_> = (0..=SEND).map(ended).collect();
            assert!(!outbox.has_room(), "ended writes");
            assert!(completions(&events).into_iter().eq(0..=SEND));
            assert!(outbox.has_room(), "they have left the queue");
            assert!(drain.try_next().is_none(), "none of them went past it");

            let left: Vec<_> = (0..=SEND).map(ended).collect();
            (0..=SEND).for_each(refused);
            assert!(!outbox.has_room(), "both kinds");
            events.close_replies();
            assert!(outbox.has_room(), "the circuit ended with them unsent");
            let late: Vec<_> = (0..=SEND).map(ended).collect();
            assert!(outbox.has_room(), "writes that end after it");
            drop((first, writes, left, late));
        }
    }

    /// A destroyed channel's writes are answered before its
    /// `CA_PROTO_SERVER_DISCONN`: the one that had ended at the place its end
    /// took, the others behind it in arrival order. Each is answered once.
    #[test]
    fn a_retired_channels_ended_write_keeps_its_place() {
        let events = Arc::new(EventUser::new());
        let (stuck, _never) = deferred(0x1111);
        let (ended, tx) = deferred(0x2222);
        let (other, tx_other) = deferred(0x3333);
        for write in [&stuck, &ended, &other] {
            watch(write, &events, CompletionRoute::Events);
        }
        tx.send(()).unwrap();
        tx_other.send(()).unwrap();
        RetiredChannel {
            cid: 1,
            owed: vec![ChannelWrite(stuck.clone()), ChannelWrite(ended.clone())],
        }
        .post(&events);
        let wire: Vec<_> = super::due_replies(&events)
            .iter()
            .flat_map(|f| frames(f))
            .collect();
        assert_eq!(
            wire,
            [
                (CA_PROTO_WRITE_NOTIFY, 0x2222),
                (CA_PROTO_WRITE_NOTIFY, 0x3333),
                (CA_PROTO_WRITE_NOTIFY, 0x1111),
                (CA_PROTO_SERVER_DISCONN, 0),
            ]
        );
    }

    /// `CA_PROTO_CLEAR_CHANNEL` takes out the cleared channel's pending
    /// put-callbacks and nothing else — C `rsrvFreePutNotify`
    /// (`rsrv/camessage.c:1889`). The freed ones answer nothing, whether they
    /// had ended or not, so a stuck record cannot later emit a completion
    /// carrying a freed channel's ioid.
    #[test]
    fn clearing_a_channel_drops_only_that_channels_put_callbacks() {
        let events = Arc::new(EventUser::new());
        let (stuck, tx_stuck) = deferred(0xAAAA);
        let (kept, tx_kept) = deferred(0xBBBB);
        let (ended, tx_ended) = deferred(0xCCCC);
        for write in [&stuck, &kept, &ended] {
            watch(write, &events, CompletionRoute::Events);
        }
        tx_ended.send(()).expect("receiver alive");
        drop([ChannelWrite(stuck), ChannelWrite(ended)]);
        assert!(tx_stuck.is_closed(), "the record is told nobody waits");
        tx_kept.send(()).expect("receiver alive");
        assert_eq!(completions(&events), [0xBBBB]);
    }

    /// A circuit that ends with an answer queued drops it and leaves the
    /// write to its channel; one that ends later is answered to nobody.
    #[test]
    fn a_closed_circuit_answers_nothing() {
        let events = Arc::new(EventUser::new());
        let (queued, tx_queued) = deferred(0x1111);
        let (running, tx_running) = deferred(0x2222);
        watch(&queued, &events, CompletionRoute::Events);
        watch(&running, &events, CompletionRoute::Events);
        tx_queued.send(()).unwrap();
        events.close_replies();
        tx_running.send(()).unwrap();
        assert!(completions(&events).is_empty());
        assert!(queued.lock().is_some() && running.lock().is_some());
        let cells = [queued, running].map(|write| {
            let cell = Arc::downgrade(&write.0);
            drop(ChannelWrite(write));
            cell
        });
        assert!(cells.iter().all(|cell| cell.upgrade().is_none()));
        drop(events);
    }

    /// What the event task asked of its sink, with each staged frame's
    /// command and `available` and whether the put-callback behind it was
    /// still held then.
    #[derive(Clone, Default)]
    struct Staged {
        log: std::sync::Arc<std::sync::Mutex<Vec<(u16, u32, bool)>>>,
        successor: Option<tokio::sync::watch::Receiver<()>>,
    }

    impl super::EventSink for Staged {
        fn stage(&mut self, frame: PooledFrame) {
            let held = self
                .successor
                .as_ref()
                .is_some_and(|s| s.has_changed().is_ok());
            self.log.lock().unwrap().push((
                u16::from_be_bytes([frame[0], frame[1]]),
                u32::from_be_bytes(frame[12..16].try_into().unwrap()),
                held,
            ));
        }
        fn send(&mut self) {}
    }

    /// Hand `write` to the blocking driver's event task, with `destroyed` the
    /// channels a destroy left, and run the task until it waits.
    fn settle_on_event_task(
        write: DeferredWrite,
        sink: Staged,
        destroyed: super::DestroyedCids,
    ) -> bool {
        use std::future::Future;
        let (ctl_tx, ctl_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let user = std::sync::Arc::new(epics_base_rs::server::event_queue::EventUser::new());
        watch(&write, &user, CompletionRoute::Events);
        let mut task = std::pin::pin!(super::run_event_task(
            user,
            ctl_rx,
            destroyed,
            sink,
            crate::server::tcp::CircuitMinor::new(crate::protocol::CA_MINOR_VERSION)
        ));
        let ended = task
            .as_mut()
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            .is_ready();
        drop(ctl_tx);
        ended
    }

    /// A put-callback on a channel the database destroyed is answered ahead
    /// of the channel's `CA_PROTO_SERVER_DISCONN`, though it has not ended:
    /// the sweep takes it from the channel. pcas has one `out` buffer, and the reply is
    /// in it before `channelDestroyEventNotify` commits the disconnect
    /// (`casStrmClient.cc:2171-2209`).
    #[test]
    fn a_write_handed_over_before_a_sweep_is_answered_ahead_of_the_retirement() {
        let (write, _never_fires) = deferred(0x2222);
        let destroyed = super::DestroyedCids::default();
        destroyed.destroy_with(1, vec![ChannelWrite(write.clone())]);
        let sink = Staged::default();
        assert!(!settle_on_event_task(write, sink.clone(), destroyed));
        assert_eq!(
            *sink.log.lock().unwrap(),
            [
                (CA_PROTO_WRITE_NOTIFY, 0x2222, false),
                (CA_PROTO_SERVER_DISCONN, 0, false)
            ]
        );
    }

    /// The event task stages a completion before the channel's next
    /// put-callback is released, so the dispatch thread's reply to that one
    /// cannot be staged ahead of it (C signals `blockSem` after
    /// `cas_commit_msg`, `camessage.c:1421-1429`).
    #[test]
    fn a_completion_is_staged_before_its_successor_is_released() {
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        let (tx, rx) = tokio::sync::oneshot::channel();
        tx.send(()).unwrap();
        let p = PendingWriteNotify {
            rx: super::PutEnd::Chain(rx.into()),
            reply: super::DeferredReply::WriteNotify {
                reply: WriteNotifyReply {
                    write_type: 6,
                    write_count: 1,
                    ioid: 0x1111,
                    req_hdr: CaHeader::new(CA_PROTO_WRITE_NOTIFY),
                },
                eca_status: crate::protocol::ECA_NORMAL,
                cid: 1,
                route: super::CompletionRoute::Events,
            },
            completion,
            sid: 1,
            left_writes: Arc::default(),
            own_writes: Arc::default(),
            called_back_by: std::sync::Weak::new(),
        };
        let sink = Staged {
            successor: Some(settled.clone()),
            ..Staged::default()
        };
        assert!(!settle_on_event_task(
            DeferredWrite::new(p),
            sink.clone(),
            super::DestroyedCids::default()
        ));
        assert_eq!(
            *sink.log.lock().unwrap(),
            [(CA_PROTO_WRITE_NOTIFY, 0x1111, true)],
            "staged while the successor was held"
        );
        assert!(settled.has_changed().is_err(), "and released after");
    }
}

#[cfg(test)]
mod put_notify_serialize_tests {
    //! The boundaries of the ONE rule this layer has about ECA_PUTCBINPROG:
    //! a channel's registered put-callback draws the status only once it has
    //! outstayed C's `blockSem` wait, and it draws it for its own ioid
    //! (`putNotifyErrorReply(client, &pPutNotify->msg, ECA_PUTCBINPROG)`,
    //! `camessage.c:1701`). One case per boundary — registered vs not,
    //! inside the wait vs past it, still busy vs already answered.
    use super::{
        ECA_NORMAL, ECA_PUTCBINPROG, InFlightPutNotify, PUT_NOTIFY_BLOCK_TIMEOUT, PutLog,
        PutNotifyCompletion, PutNotifySlot, ReplyContext, WriteNotifyReply,
        send_put_notify_response,
    };
    use crate::server::outbox::{Outbox, OutboxDrain};
    use epics_base_rs::runtime::task::{block_on_sync, timeout};
    use std::time::{Duration, Instant};

    /// Drive the gate as a driver does: wait out each postponement, then
    /// run it again. `park_on`, since no runtime is entered here — the same
    /// way the blocking driver waits.
    fn serialize(slot: &PutNotifySlot, outbox: &Outbox) {
        while let Some(mut wait) = slot
            .serialize(outbox, "", 0, crate::protocol::CA_MINOR_VERSION)
            .expect("serialize")
        {
            block_on_sync(wait.signalled()).expect("no async runtime on this thread");
        }
    }

    fn live_outbox() -> (Outbox, OutboxDrain) {
        crate::server::outbox::channel()
    }

    /// Every frame pushed to the outbox, in push order (one push == one
    /// complete frame).
    fn drain_frames(drain: &mut OutboxDrain) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        while let Some(f) = drain.try_next() {
            frames.push(f.to_vec());
        }
        frames
    }

    fn reply_shape(ioid: u32) -> WriteNotifyReply {
        WriteNotifyReply {
            write_type: epics_base_rs::types::DBR_LONG,
            write_count: 1,
            ioid,
            req_hdr: crate::protocol::CaHeader::new(crate::protocol::CA_PROTO_WRITE_NOTIFY),
        }
    }

    /// A slot holding one registered put-callback, registered `age` ago and
    /// never answered.
    fn slot_registered_for(ioid: u32, age: Duration) -> PutNotifySlot {
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion,
            reply: reply_shape(ioid),
            busy_since: Instant::now() - age,
            settled,
        });
        slot
    }

    /// The ECA status and ioid a WRITE_NOTIFY-shaped reply frame carries:
    /// param1 at `[8..12]`, param2 at `[12..16]`.
    fn status_and_ioid(frame: &[u8]) -> (u32, u32) {
        (
            u32::from_be_bytes([frame[8], frame[9], frame[10], frame[11]]),
            u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]),
        )
    }

    /// Boundary: nothing registered. C reaches the `else` arm and allocates a
    /// fresh `pPutNotify` without sending anything.
    #[test]
    fn an_unregistered_channel_draws_no_frame() {
        let (outbox, mut drain) = live_outbox();
        serialize(&PutNotifySlot::default(), &outbox);
        assert!(drain_frames(&mut drain).is_empty());
    }

    /// Boundary: registered, still busy, still inside the wait. C's
    /// `epicsEventWaitWithTimeout` has not returned, so the arriving request
    /// has not reached its first side effect — the gate postpones it, and
    /// the postponement does not end while the predecessor is busy.
    #[test]
    fn a_predecessor_inside_the_wait_holds_the_arrival() {
        let (outbox, mut drain) = live_outbox();
        let slot = slot_registered_for(0x1234, PUT_NOTIFY_BLOCK_TIMEOUT / 2);
        let mut wait = slot
            .serialize(&outbox, "", 0, crate::protocol::CA_MINOR_VERSION)
            .expect("serialize")
            .expect("the arrival must not proceed while the channel's put-callback is busy");
        assert!(
            block_on_sync(timeout(Duration::from_millis(200), wait.signalled()))
                .expect("no async runtime on this thread")
                .is_err(),
            "nor run again while it stays busy"
        );
        assert!(
            slot.inner.lock().is_some(),
            "it stays registered for the re-run to test again"
        );
        assert!(
            drain_frames(&mut drain).is_empty(),
            "C sends nothing while the blockSem wait is still running"
        );
    }

    /// The wait ends when the predecessor's reply does — and the reply is on
    /// the outbox first, which is the ordering the gate exists for. Answering
    /// from another thread is the real shape: the completion tail runs on the
    /// write-notify queue task (async server) or the event thread (blocking
    /// driver), never on the receive loop that waits here.
    #[test]
    fn the_predecessors_reply_precedes_the_arrivals() {
        let (outbox, mut drain) = live_outbox();
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion: completion.clone(),
            reply: reply_shape(0x1111),
            busy_since: Instant::now(),
            settled,
        });

        let answerer = {
            let outbox = outbox.clone();
            std::thread::spawn(move || {
                // Long enough that the gate below is parked, not merely
                // entered; the assertion holds either way, this is what makes
                // the parked path the one measured.
                std::thread::sleep(Duration::from_millis(50));
                let _owned = completion.claim().expect("the completion path replies");
                send_put_notify_response(
                    &outbox,
                    super::NotifyReplyKind::Completion,
                    epics_base_rs::types::DBR_LONG,
                    1,
                    ECA_NORMAL,
                    0x1111,
                    ReplyContext {
                        req_hdr: crate::protocol::CaHeader::new(
                            crate::protocol::CA_PROTO_WRITE_NOTIFY,
                        ),
                        client_minor: crate::protocol::CA_MINOR_VERSION,
                    },
                )
                .expect("push the predecessor reply");
                // `_owned` dies here, AFTER the push — that drop is the wake.
            })
        };
        serialize(&slot, &outbox);
        // What the released request does next, standing in for its own put.
        send_put_notify_response(
            &outbox,
            super::NotifyReplyKind::Completion,
            epics_base_rs::types::DBR_LONG,
            1,
            ECA_NORMAL,
            0x2222,
            ReplyContext {
                req_hdr: crate::protocol::CaHeader::new(crate::protocol::CA_PROTO_WRITE_NOTIFY),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("push the arrival's reply");
        answerer.join().expect("answerer");

        let ioids: Vec<u32> = drain_frames(&mut drain)
            .iter()
            .map(|f| status_and_ioid(f).1)
            .collect();
        assert_eq!(
            ioids,
            vec![0x1111, 0x2222],
            "the predecessor's reply must already be queued when the arrival proceeds"
        );
    }

    /// Boundary: registered and past the wait. C cancels it and answers the
    /// SAVED request — `&pPutNotify->msg`, not the arriving one.
    #[test]
    fn an_overdue_predecessor_draws_putcbinprog_for_its_own_ioid() {
        let (outbox, mut drain) = live_outbox();
        let slot = slot_registered_for(0x1234, PUT_NOTIFY_BLOCK_TIMEOUT);
        serialize(&slot, &outbox);

        let frames = drain_frames(&mut drain);
        assert_eq!(frames.len(), 1, "exactly one reply");
        assert_eq!(
            status_and_ioid(&frames[0]),
            (ECA_PUTCBINPROG, 0x1234),
            "the timed-out predecessor's ioid hears ECA_PUTCBINPROG"
        );
        assert!(
            slot.inner.lock().is_none(),
            "and it is deregistered, so it cannot be answered twice"
        );
    }

    /// Boundary: registered, past the wait, but already answered by its own
    /// completion. C re-tests `busy` under `putNotifyLock` before replying
    /// (`camessage.c:1684-1686`); a put that finished keeps its real reply.
    #[test]
    fn an_already_answered_predecessor_draws_no_second_frame() {
        let (outbox, mut drain) = live_outbox();
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        assert!(completion.claim().is_some(), "the completion path replies");
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion,
            reply: reply_shape(0x55),
            busy_since: Instant::now() - PUT_NOTIFY_BLOCK_TIMEOUT,
            settled,
        });

        serialize(&slot, &outbox);
        assert!(
            drain_frames(&mut drain).is_empty(),
            "no second reply for an already-answered ioid"
        );
    }

    /// A settled predecessor is deregistered on the way past, so the slot
    /// tracks "may still be busy" and nothing else. Its reply is already
    /// spent, so the wait returns at once rather than running out C's 60 s.
    #[test]
    fn a_settled_predecessor_is_deregistered() {
        let (outbox, _drain) = live_outbox();
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        completion.claim();
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion,
            reply: reply_shape(0x55),
            busy_since: Instant::now(),
            settled,
        });
        serialize(&slot, &outbox);
        assert!(slot.inner.lock().is_none());
    }

    /// An answered put-callback whose reply is still queued holds its
    /// channel's CLEAR_CHANNEL reply until that reply is staged, however long
    /// ago the put was made.
    #[test]
    fn a_clear_waits_for_the_reply_of_a_put_that_took_longer_than_the_wait() {
        use super::Blocked;
        use futures_util::FutureExt;

        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion: completion.clone(),
            reply: reply_shape(0x55),
            busy_since: Instant::now() - PUT_NOTIFY_BLOCK_TIMEOUT - Duration::from_secs(1),
            settled,
        });
        assert!(slot.flush().is_none(), "an unanswered put holds nothing");

        let reply = completion.claim().expect("the put completes");
        let mut blocked = Blocked::Flush(slot.flush().expect("its reply is queued"), Vec::new());
        assert!(
            blocked.signalled().now_or_never().is_none(),
            "the CLEAR_CHANNEL reply overtakes the put-callback's"
        );
        drop(reply);
        assert!(blocked.signalled().now_or_never().is_some());
        assert!(slot.flush().is_none(), "a staged reply holds nothing");
    }

    /// `claim` hands out the reply and the put-log bracket together, once —
    /// the property that keeps a reply and its `asTrapWriteAfter` from being
    /// closed by different paths.
    #[test]
    fn claim_grants_a_single_reply_owner() {
        let (completion, settled) = PutNotifyCompletion::new(PutLog::default());
        assert!(completion.claim().is_some(), "the first caller owns it");
        assert!(completion.claim().is_none(), "every later caller does not");
        // The token the first caller took has been dropped, which is what the
        // channel's successor waits for — C `epicsEventSignal(blockSem)`.
        assert!(
            settled.has_changed().is_err(),
            "answering a put-callback releases the channel's next one"
        );
    }

    /// Cancelling an overdue predecessor fires its cancel AfterWrite, so the
    /// put-log carries a balanced Before/After — C `asTrapWriteAfter` on the
    /// cancelled put (`camessage.c:1700`). The bracket rides in the
    /// completion token, so it goes wherever the reply goes.
    #[test]
    fn an_overdue_predecessor_closes_its_put_log_bracket() {
        use epics_base_rs::server::access_security::{
            TrapWriteFields, TrapWriteGuard, TrapWriteOp, next_trap_write_event_id,
            register_trap_write_listener,
        };
        use std::sync::{Arc, Mutex};

        // The listener registry is process-global; filter to this test's pv.
        let events = Arc::new(Mutex::new(Vec::new()));
        let sink = events.clone();
        let _handle = register_trap_write_listener(Arc::new(move |msg| {
            if msg.pv_name == b"overdue:trap" {
                sink.lock()
                    .unwrap()
                    .push((msg.op, msg.status.map(str::to_owned)));
            }
        }));

        let guard = TrapWriteGuard::begin(TrapWriteFields {
            pv_name: b"overdue:trap".to_vec(),
            user: b"u".to_vec(),
            host: b"h".to_vec(),
            peer: "h:5064".to_string(),
            value_str: "1".to_string(),
            dbr_type: epics_base_rs::types::DBR_LONG,
            no_elements: 1,
            event_id: next_trap_write_event_id(),
            rule_was_trap: true,
            cancel_status: "cancel".to_string(),
            channel: None,
        });
        let (completion, settled) = PutNotifyCompletion::new(PutLog {
            trap: Some(guard),
            ..Default::default()
        });
        let slot = PutNotifySlot::default();
        slot.install(InFlightPutNotify {
            completion,
            reply: reply_shape(0x77),
            busy_since: Instant::now() - PUT_NOTIFY_BLOCK_TIMEOUT,
            settled,
        });

        serialize(&slot, &live_outbox().0);

        assert_eq!(
            events.lock().unwrap().clone(),
            vec![
                (TrapWriteOp::BeforeWrite, None),
                (TrapWriteOp::AfterWrite, Some("cancel".to_string())),
            ]
        );
    }
}

#[cfg(all(test, tokio_backend))]
mod postponed_put_resume_tests {
    //! A put callback held behind its channel's predecessor resumes where it
    //! was held: rsrv `write_notify_action` runs `rsrvCheckPut` once, before
    //! the `blockSem` wait (camessage.c:1653, :1668), so what changes while
    //! it waits does not refuse it.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::error::CaError;
    use epics_base_rs::server::access_security::parse_acf;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record, RecordProcessResult};
    use epics_base_rs::types::{DbFieldType, EpicsValue};
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

    /// Its first process goes async and ends on `complete_async_record`, so
    /// the first put callback holds the channel until the test lets it go.
    pub(super) struct AsyncOnce {
        pub(super) val: f64,
        pub(super) pending: bool,
    }

    impl Record for AsyncOnce {
        fn record_type(&self) -> &'static str {
            "asynconce_resume"
        }

        fn process(&mut self) -> CaResult<ProcessOutcome> {
            if std::mem::take(&mut self.pending) {
                Ok(ProcessOutcome {
                    result: RecordProcessResult::AsyncPending,
                    actions: Vec::new(),
                    device_did_compute: false,
                    status: Ok(()),
                })
            } else {
                Ok(ProcessOutcome::complete())
            }
        }

        fn get_field(&self, name: &str) -> Option<EpicsValue> {
            (name == "VAL").then_some(EpicsValue::Double(self.val))
        }

        fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
            match (name, value) {
                ("VAL", EpicsValue::Double(v)) => {
                    self.val = v;
                    Ok(())
                }
                _ => Err(CaError::FieldNotFound(name.to_string())),
            }
        }

        fn declared_fields(&self) -> &'static [FieldDesc] {
            FIELDS
        }

        fn process_passive_fields(&self) -> &'static [&'static str] {
            &["VAL"]
        }
    }

    pub(super) fn write_notify_frame(sid: u32, ioid: u32, value: f64) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        h.data_type = epics_base_rs::types::DBR_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(8, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&value.to_be_bytes());
        f
    }

    /// The next frame's header.
    async fn next_header(client: &mut tokio::io::DuplexStream) -> CaHeader {
        let mut frame = vec![0u8; CaHeader::SIZE];
        tokio::time::timeout(Duration::from_secs(5), client.read_exact(&mut frame))
            .await
            .expect("answered")
            .expect("header");
        let (h, _) = CaHeader::from_bytes_extended(&frame).expect("header parses");
        let mut body = vec![0u8; h.actual_postsize()];
        client.read_exact(&mut body).await.expect("body");
        h
    }

    /// A circuit with one channel open on `name`, an async-once record; the
    /// ACF reload sender stands in for `asInit`.
    pub(super) async fn open_circuit(
        db: &Arc<PvDatabase>,
        name: &str,
    ) -> (
        tokio::io::DuplexStream,
        broadcast::Sender<()>,
        tokio::task::JoinHandle<CaResult<()>>,
        u32,
    ) {
        db.add_record(
            name,
            Box::new(AsyncOnce {
                val: 0.0,
                pending: true,
            }),
        )
        .await
        .expect("add record");
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(8192);
        let handle = tokio::spawn({
            let db = db.clone();
            async move {
                handle_client(
                    Arc::default(),
                    server_io,
                    "127.0.0.1:55312".parse().unwrap(),
                    db,
                    acf_reload_rx,
                    5064,
                    ServerCaps::from_env(),
                    None,
                    None,
                    None,
                    None,
                    None,
                    #[cfg(feature = "cap-tokens")]
                    None,
                    #[cfg(feature = "cap-tokens")]
                    None,
                )
                .await
            }
        });
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, name))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        (client, acf_reload_tx, handle, sid)
    }

    /// Put callback ioid 1 in flight on `sid`, and ioid 2 held behind it.
    async fn hold_second_put(client: &mut tokio::io::DuplexStream, sid: u32) {
        for (ioid, value) in [(1, 1.0), (2, 2.0)] {
            client
                .write_all(&write_notify_frame(sid, ioid, value))
                .await
                .expect("write_notify");
            client.flush().await.expect("flush");
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
    }

    /// reviewer10's probe: WRITE is revoked while ioid 2 waits behind ioid 1.
    /// Both were granted when they arrived, so both are written and answered
    /// ECA_NORMAL; ioid 2 is not refused ECA_NOWTACCESS on its resumption.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_callback_granted_before_its_wait_survives_a_revoke_during_it() {
        let db = Arc::new(PvDatabase::new());
        let acf = db.acf().clone();
        acf.store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }").unwrap(),
        )));
        let (mut client, acf_reload_tx, handle, sid) = open_circuit(&db, "PR:ASY").await;
        hold_second_put(&mut client, sid).await;

        acf.store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, READ) }").unwrap(),
        )));
        acf_reload_tx.send(()).expect("circuit listening");
        let rights = next_header(&mut client).await;
        assert_eq!(
            (rights.cmmd, rights.available),
            (CA_PROTO_ACCESS_RIGHTS, 1),
            "the revoke reached the circuit while ioid 2 waited"
        );
        db.complete_async_record("PR:ASY").await.expect("completed");

        let mut answered = Vec::new();
        while answered.len() < 2 {
            let h = next_header(&mut client).await;
            match h.cmmd {
                CA_PROTO_WRITE_NOTIFY => answered.push((h.cid, h.available)),
                cmmd => assert_eq!(cmmd, CA_PROTO_ACCESS_RIGHTS),
            }
        }
        assert_eq!(answered, [(ECA_NORMAL, 1), (ECA_NORMAL, 2)]);
        assert_eq!(db.get_pv("PR:ASY").unwrap(), EpicsValue::Double(2.0));
        drop((client, acf_reload_tx));
        handle.abort();
    }

    /// A put callback whose channel is retired while it waits is answered as
    /// a request arriving after the retirement is: ECA_BADCHID, behind the
    /// `CA_PROTO_SERVER_DISCONN`, with the circuit kept.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_callback_whose_channel_retires_during_its_wait_is_refused_badchid() {
        let db = Arc::new(PvDatabase::new());
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }").unwrap(),
        )));
        let (mut client, acf_reload_tx, handle, sid) = open_circuit(&db, "PR:RET").await;
        hold_second_put(&mut client, sid).await;

        assert!(db.remove_record("PR:RET").await, "record was registered");
        let mut frames = Vec::new();
        loop {
            let h = next_header(&mut client).await;
            frames.push((h.cmmd, h.cid, h.available));
            if (h.cmmd, h.available) == (CA_PROTO_WRITE_NOTIFY, 2) {
                break;
            }
        }
        assert_eq!(
            frames,
            [
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 1),
                (CA_PROTO_SERVER_DISCONN, 1, 0),
                (CA_PROTO_WRITE_NOTIFY, ECA_BADCHID, 2),
            ]
        );

        client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("echo");
        client.flush().await.expect("flush");
        assert_eq!(next_header(&mut client).await.cmmd, CA_PROTO_ECHO);
        drop((client, acf_reload_tx));
        handle.abort();
    }
}

#[cfg(all(test, tokio_backend))]
mod put_reply_order_tests {
    //! rsrv answers a record's put callback from `event_task`'s extra labor
    //! (`camessage.c:1342-1346`), which runs once `event_read` has taken the
    //! updates queued before it (`dbEvent.c:1038-1053`): the client reads the
    //! update its put posted before the put's completion.
    use super::non_graceful_disconnect_teardown_tests::event_add_frame;
    use super::postponed_put_resume_tests::{open_circuit, write_notify_frame};
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// The next frame's header and payload.
    async fn next_frame(client: &mut tokio::io::DuplexStream) -> (CaHeader, Vec<u8>) {
        let mut head = vec![0u8; CaHeader::SIZE];
        tokio::time::timeout(Duration::from_secs(5), client.read_exact(&mut head))
            .await
            .expect("answered")
            .expect("header");
        let (h, _) = CaHeader::from_bytes_extended(&head).expect("header parses");
        let mut body = vec![0u8; h.actual_postsize()];
        client.read_exact(&mut body).await.expect("body");
        (h, body)
    }

    /// The value of every DBR_TIME_DOUBLE update read before `ioid`'s
    /// completion, which must be ECA_NORMAL.
    async fn updates_before(client: &mut tokio::io::DuplexStream, ioid: u32) -> Vec<f64> {
        let mut values = Vec::new();
        loop {
            let (h, body) = next_frame(client).await;
            match h.cmmd {
                // status, severity, stamp, RISC_pad, then the value.
                CA_PROTO_EVENT_ADD => {
                    values.push(f64::from_be_bytes(body[16..24].try_into().unwrap()))
                }
                CA_PROTO_WRITE_NOTIFY if h.available == ioid => {
                    assert_eq!(h.cid, ECA_NORMAL);
                    return values;
                }
                _ => {}
            }
        }
    }

    /// A circuit subscribed to an async-once record, its first update read.
    async fn subscribed(
        db: &Arc<PvDatabase>,
        name: &str,
    ) -> (
        tokio::io::DuplexStream,
        tokio::sync::broadcast::Sender<()>,
        tokio::task::JoinHandle<CaResult<()>>,
        u32,
    ) {
        let (mut client, acf_reload_tx, handle, sid) = open_circuit(db, name).await;
        client
            .write_all(&event_add_frame(sid, 1))
            .await
            .expect("event_add");
        loop {
            if next_frame(&mut client).await.0.cmmd == CA_PROTO_EVENT_ADD {
                return (client, acf_reload_tx, handle, sid);
            }
        }
    }

    /// Boundary: the record's chain goes async, and the completion comes from
    /// the write-notify queue.
    #[tokio::test]
    async fn an_async_put_callback_is_answered_after_the_update_it_posted() {
        let db = Arc::new(PvDatabase::new());
        let (mut client, _acf, handle, sid) = subscribed(&db, "PO:ASY").await;
        client
            .write_all(&write_notify_frame(sid, 1, 1.0))
            .await
            .expect("write_notify");
        tokio::time::sleep(Duration::from_millis(100)).await;
        db.complete_async_record("PO:ASY").await.expect("completed");
        assert_eq!(updates_before(&mut client, 1).await.last(), Some(&1.0));
        handle.abort();
    }

    /// Boundary: the put is answered as it is made.
    #[tokio::test]
    async fn a_sync_put_callback_is_answered_after_the_update_it_posted() {
        let db = Arc::new(PvDatabase::new());
        let (mut client, _acf, handle, sid) = subscribed(&db, "PO:SYN").await;
        // The record's one async process, spent first.
        client
            .write_all(&write_notify_frame(sid, 1, 1.0))
            .await
            .expect("write_notify");
        tokio::time::sleep(Duration::from_millis(100)).await;
        db.complete_async_record("PO:SYN").await.expect("completed");
        updates_before(&mut client, 1).await;

        client
            .write_all(&write_notify_frame(sid, 2, 2.0))
            .await
            .expect("write_notify");
        assert_eq!(updates_before(&mut client, 2).await.last(), Some(&2.0));
        handle.abort();
    }
}

#[cfg(test)]
mod ca_diag_tests {
    use super::{CA_PROTO_ERROR_MAX_DIAG_LEN, build_ca_error_frame};
    use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_READ_NOTIFY, CaHeader, ECA_INTERNAL};

    /// The diagnostic a `CA_PROTO_ERROR` frame carries, up to its NUL.
    fn diag(message: impl super::CaDiag) -> Vec<u8> {
        let frame = build_ca_error_frame(
            &CaHeader::new(CA_PROTO_READ_NOTIFY),
            ECA_INTERNAL,
            0,
            message,
            CA_MINOR_VERSION,
        );
        let body = &frame[2 * CaHeader::SIZE..];
        body[..body.iter().position(|b| *b == 0).unwrap()].to_vec()
    }

    #[test]
    fn passes_through_short_message() {
        assert_eq!(diag("channel limit reached"), b"channel limit reached");
    }

    #[test]
    fn truncates_oversize_to_limit() {
        let s = "x".repeat(CA_PROTO_ERROR_MAX_DIAG_LEN + 100);
        assert_eq!(diag(&s), s.as_bytes()[..CA_PROTO_ERROR_MAX_DIAG_LEN]);
    }

    /// `epicsVsnprintf` cuts at a byte count, inside a UTF-8 sequence too.
    #[test]
    fn truncation_is_by_bytes() {
        let mut s = "a".repeat(479);
        s.push('\u{e9}');
        assert_eq!(diag(&s), s.as_bytes()[..480]);
    }

    /// A record name goes out as its bytes, as `%s` prints it.
    #[test]
    fn a_record_name_is_sent_as_its_bytes() {
        let name: &[u8] = b"nu\xe9b";
        assert_eq!(
            diag(("subscription install into record ", name, " failed")),
            b"subscription install into record nu\xe9b failed"
        );
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod multi_nic_listener_tests {
    //! C-parity regression: `run_tcp_listener` must honour every entry
    //! in `EPICS_CAS_INTF_ADDR_LIST`, not just the first.
    //!
    //! C `rsrv_init` (caservertask.c:604-750) iterates `casIntfAddrList`
    //! and spawns one accept thread per entry, all on the same TCP
    //! port. The previous Rust implementation bound only the first
    //! interface, so a server configured with `INTF_ADDR_LIST="A B"`
    //! silently dropped TCP accepts on interface B.
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::sync::atomic::AtomicBool;
    use std::time::Duration;
    use tokio::net::TcpStream;
    use tokio::sync::broadcast;

    /// Bind an ephemeral listener set and spawn `run_tcp_listener` on it
    /// against a per-test database; return the (port, abort-handle).
    /// Honours whatever EPICS_CAS_INTF_ADDR_LIST is currently set in the
    /// process env (caller manages it).
    async fn start_listener() -> (u16, tokio::task::JoinHandle<()>) {
        let db = Arc::new(PvDatabase::new());
        let (acf_reload_tx, _) = broadcast::channel::<()>(4);
        let drain = Arc::new(AtomicBool::new(false));
        let bound = bind_tcp_listeners(0).await.expect("listener bound");
        let port = bound.port();
        let handle = tokio::spawn(async move {
            let _ = run_tcp_listener(
                db,
                bound,
                acf_reload_tx,
                None,
                None,
                drain,
                None,
                #[cfg(feature = "experimental-rust-tls")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await;
        });
        (port, handle)
    }

    /// R18-22, the half a stderr capture cannot see: C publishes the port the
    /// server ACTUALLY bound as `RSRV_SERVER_PORT` (`caservertask.c:593-594`),
    /// unconditionally — which is the only way a startup script can find an
    /// IOC that was given an ephemeral port. The port never set it, so
    /// `RSRV_SERVER_PORT` was unset in every Rust IOC that ever ran.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_bound_tcp_port_is_published_as_rsrv_server_port() {
        // Every bind in a shared process publishes its own port.
        if own_process::rerun_with_env(&[("RSRV_SERVER_PORT", None::<&str>)]) {
            return;
        }
        let bound = bind_tcp_listeners(0).await.expect("listener bound");
        assert_eq!(
            std::env::var("RSRV_SERVER_PORT").ok(),
            Some(bound.port().to_string())
        );
    }

    /// Confirm `INTF_ADDR_LIST=127.0.0.1` results in a listener that
    /// accepts on 127.0.0.1. This is the "single specific IP" path
    /// which already worked before — the test guards against a
    /// regression in the refactor.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn single_specific_intf_binds_and_accepts() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")]) {
            return;
        }

        let (port, listener_task) = start_listener().await;
        // Connect — TCP handshake completes only if the listener bound
        // to 127.0.0.1 and is accepting.
        let stream = tokio::time::timeout(
            Duration::from_secs(2),
            TcpStream::connect(("127.0.0.1", port)),
        )
        .await
        .expect("connect within timeout")
        .expect("connect succeeded");
        drop(stream);

        listener_task.abort();
        let _ = listener_task.await;
    }

    /// Two-entry `INTF_ADDR_LIST`: the first valid interface decides
    /// the port; the second must bind on the same port. Use
    /// `127.0.0.1` for both — POSIX rejects two identical
    /// (addr,port) binds, so the second bind on the same loopback IP
    /// fails. The contract is that a failed *subsequent* bind is
    /// logged-and-skipped (matching C `cleanup: continue;`), and the
    /// listener as a whole still serves the first interface.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn duplicate_intf_subsequent_skipped_not_fatal() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1 127.0.0.1")]) {
            return;
        }

        let (port, listener_task) = start_listener().await;
        // First listener still accepts.
        let stream = tokio::time::timeout(
            Duration::from_secs(2),
            TcpStream::connect(("127.0.0.1", port)),
        )
        .await
        .expect("connect within timeout")
        .expect("connect succeeded — first listener serves");
        drop(stream);

        listener_task.abort();
        let _ = listener_task.await;
    }

    /// Empty list → falls back to single 0.0.0.0 bind (default).
    /// Asserts the empty-list path didn't regress.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn empty_intf_list_binds_wildcard() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", None::<&str>)]) {
            return;
        }

        let (port, listener_task) = start_listener().await;
        // 0.0.0.0 binds accept connections on every local IP including
        // 127.0.0.1.
        let stream = tokio::time::timeout(
            Duration::from_secs(2),
            TcpStream::connect(("127.0.0.1", port)),
        )
        .await
        .expect("connect within timeout")
        .expect("connect succeeded");
        drop(stream);

        listener_task.abort();
        let _ = listener_task.await;
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod drain_tests {
    //! Drain (SIGTERM under `EPICS_CAS_DRAIN_GRACE_SECS`, POST /drain) closes
    //! admission and keeps serving the clients already connected.
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use tokio::io::AsyncReadExt;
    use tokio::net::TcpStream;

    /// Whether `client` gets its `CA_PROTO_ECHO` answered, skipping whatever
    /// the server sent first; `false` on EOF, reset or silence.
    async fn echo_answered(client: &mut TcpStream) -> bool {
        if client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .is_err()
        {
            return false;
        }
        let exchange = async {
            loop {
                let mut frame = [0u8; CaHeader::SIZE];
                client.read_exact(&mut frame).await?;
                let (h, _) = CaHeader::from_bytes_extended(&frame).expect("header parses");
                let mut body = vec![0u8; h.actual_postsize()];
                client.read_exact(&mut body).await?;
                if h.cmmd == CA_PROTO_ECHO {
                    return std::io::Result::Ok(());
                }
            }
        };
        matches!(
            tokio::time::timeout(fact_budget::FACT_BUDGET, exchange).await,
            Ok(Ok(()))
        )
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_connected_client_keeps_being_served_after_a_connect_during_drain() {
        let (acf_reload_tx, _) = broadcast::channel::<()>(4);
        let drain = Arc::new(AtomicBool::new(false));
        let bound = bind_tcp_listeners(0).await.expect("listener bound");
        let port = bound.port();
        let server = tokio::spawn(run_tcp_listener(
            Arc::new(PvDatabase::new()),
            bound,
            acf_reload_tx,
            None,
            None,
            drain.clone(),
            None,
            #[cfg(feature = "experimental-rust-tls")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));

        let mut served = TcpStream::connect(("127.0.0.1", port))
            .await
            .expect("first client connects");
        let mut ver = CaHeader::new(CA_PROTO_VERSION);
        ver.count = CA_MINOR_VERSION;
        served.write_all(&ver.to_bytes()).await.expect("version");
        assert!(echo_answered(&mut served).await, "served before drain");

        drain.store(true, Ordering::Release);

        let mut refused = TcpStream::connect(("127.0.0.1", port))
            .await
            .expect("the kernel completes the handshake");
        let mut byte = [0u8; 1];
        let read = tokio::time::timeout(fact_budget::FACT_BUDGET, refused.read(&mut byte))
            .await
            .expect("the server closes a connection made during drain");
        assert!(
            matches!(read, Ok(0) | Err(_)),
            "a connection made during drain is closed unserved, got {read:?}"
        );

        assert!(
            echo_answered(&mut served).await,
            "the client connected before drain is still served"
        );
        server.abort();
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod aborted_listener_tests {
    use super::*;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Aborting the listener lets go of a peer that reads nothing, whatever
    /// the send timeout.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_aborted_listener_lets_go_of_a_peer_that_reads_nothing() {
        const VALUES: usize = 12_500;
        const READS: usize = 100;
        if own_process::rerun_with_env(&[("EPICS_CAS_SEND_TMO", "inf")]) {
            return;
        }
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", EpicsValue::DoubleArray(vec![1.0; VALUES].into()))
            .await
            .expect("add pv");
        let bound = BoundTcp::loopback().await;
        let addr = std::net::SocketAddr::from(([127, 0, 0, 1], bound.port()));
        let stats = Arc::new(super::super::stats::ServerStats::default());
        let server = tokio::spawn(run_tcp_listener(
            db,
            bound,
            broadcast::Sender::new(4),
            None,
            None,
            Arc::default(),
            Some(stats.clone()),
            #[cfg(feature = "experimental-rust-tls")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));

        let socket = tokio::net::TcpSocket::new_v4().expect("socket");
        socket.set_recv_buffer_size(4096).expect("SO_RCVBUF");
        let mut peer = socket.connect(addr).await.expect("connect");
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.postsize = 8;
        create.available = u32::from(CA_MINOR_VERSION);
        let ask = [
            &version.to_bytes()[..],
            &create.to_bytes(),
            b"BIG\0\0\0\0\0",
        ];
        peer.write_all(&ask.concat()).await.expect("connect BIG");
        // VERSION, ACCESS_RIGHTS, CREATE_CHAN.
        let mut answers = [0; 3 * CaHeader::SIZE];
        peer.read_exact(&mut answers).await.expect("connected");
        let sid = answers[answers.len() - 4..].try_into().expect("a sid");
        let mut read = CaHeader::new(CA_PROTO_READ_NOTIFY);
        read.data_type = epics_base_rs::types::DBR_DOUBLE;
        read.cid = u32::from_be_bytes(sid);
        read.set_payload_size(0, VALUES as u32, CA_MINOR_VERSION)
            .expect("a size");
        let reads = read.to_bytes_extended().repeat(READS);
        peer.write_all(&reads).await.expect("READ_NOTIFY");
        let mut sent = 0;
        while sent != stats.bytes_out.load(Ordering::Relaxed) {
            sent = stats.bytes_out.load(Ordering::Relaxed);
            // not-a-wait: sampled until the server can send no more.
            tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        }
        assert!(sent < (READS * VALUES * 8) as u64, "{sent}");

        server.abort();
        let refused = async {
            while peer.write_all(&[0]).await.is_ok() {
                // not-a-wait: written until nothing holds the server's end.
                tokio::time::sleep(std::time::Duration::from_millis(10)).await;
            }
        };
        tokio::time::timeout(fact_budget::FACT_BUDGET, refused)
            .await
            .expect("the server closes the connection");
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod pre_v49_peer_tests {
    //! R6-18 — the server must never speak the extended (24-byte) CA
    //! header to a peer that has not announced CA_V49, in either
    //! direction:
    //!
    //! * receive: `m_postsize == 0xffff` from a pre-V49 peer is NOT an
    //!   extended marker. C reads it as a plain header with a 65,535-byte
    //!   body (`camessage.c:2421-2424` else-branch), so `msgsize = 65551` fails
    //!   the `msgsize & 0x7` test at `camessage.c:2452` →
    //!   ECA_INTERNAL "CAS: Missaligned protocol rejected" + disconnect.
    //! * send: an error echo for a pre-V49 peer is the 16-byte form
    //!   (`vsend_err`, `camessage.c:215-223`).
    use super::single_write_all_framing_tests::{drain_frames, live_outbox};
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// The ACF-reload sender must outlive the handler: `handle_client`
    /// treats a closed reload channel as "server shutting down" and exits
    /// its read loop, so a dropped sender would end the session before the
    /// first byte is parsed. Hand it back to the caller.
    async fn spawn_handler() -> (
        tokio::io::DuplexStream,
        broadcast::Sender<()>,
        tokio::task::JoinHandle<CaResult<()>>,
    ) {
        let db = Arc::new(PvDatabase::new());
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (client_io, server_io) = tokio::io::duplex(64 * 1024);
        let peer: SocketAddr = "127.0.0.1:55987".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, acf_reload_tx, handle)
    }

    /// Read from `client` until a `CA_PROTO_ERROR` frame appears, and
    /// return its ECA status. The server emits an unsolicited VERSION
    /// greeting on connect, so the error frame is never at offset zero —
    /// walk the header chain.
    async fn read_until_error(
        client: &mut tokio::io::DuplexStream,
        peer_minor: u16,
    ) -> Option<(u32, String)> {
        let mut rx: Vec<u8> = Vec::new();
        let mut buf = vec![0u8; 512];
        loop {
            let mut offset = 0;
            while offset + CaHeader::SIZE <= rx.len() {
                let (hdr, consumed) =
                    CaHeader::from_bytes_for_peer(&rx[offset..], CA_MINOR_VERSION)
                        .expect("server frames parse");
                if hdr.cmmd == CA_PROTO_ERROR {
                    let body_start = offset + consumed;
                    let body_end = body_start + hdr.actual_postsize();
                    if body_end > rx.len() {
                        break; // body still in flight
                    }
                    // Body = echoed request header (16 or 24 bytes) + the
                    // NUL-terminated diagnostic string.
                    let body = &rx[body_start..body_end];
                    // The echoed request header is 24 bytes only for a V49
                    // peer (`vsend_err`, camessage.c:201-223) — a pre-V49
                    // echo is 16 bytes even when its truncated postsize
                    // happens to read 0xffff, which is precisely why the
                    // real client keys this off its own version, not off
                    // the bytes.
                    let echo_len = if crate::protocol::ca_v49(peer_minor) && body.len() >= 24 {
                        24
                    } else {
                        16
                    };
                    let diag = String::from_utf8_lossy(&body[echo_len..])
                        .trim_end_matches('\0')
                        .to_string();
                    return Some((hdr.available, diag));
                }
                let msg_len = consumed + hdr.actual_postsize();
                if offset + msg_len > rx.len() {
                    break;
                }
                offset += msg_len;
            }
            let n = match tokio::time::timeout(Duration::from_secs(2), client.read(&mut buf)).await
            {
                Ok(Ok(0)) | Err(_) => return None,
                Ok(Ok(n)) => n,
                Ok(Err(_)) => return None,
            };
            rx.extend_from_slice(&buf[..n]);
        }
    }

    /// A peer that identifies as CA minor 8 (V44+, so it is not the
    /// "too old" ECA_DEFUNCT case, but pre-V49) sends a header with
    /// `m_postsize == 0xffff`. C never treats that as an extended
    /// marker for this peer, so it becomes a 65,535-byte body →
    /// misaligned → ECA_INTERNAL + disconnect. Pre-fix Rust parsed the
    /// annex unconditionally and happily accepted the frame.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn pre_v49_extended_marker_rejected_as_misaligned() {
        let (mut client, _acf_reload_tx, handle) = spawn_handler().await;

        let mut ver = CaHeader::new(CA_PROTO_VERSION);
        ver.count = 8; // V44 <= 8 < V49
        client
            .write_all(&ver.to_bytes())
            .await
            .expect("write version");

        // Extended-form READ_NOTIFY, exactly as a V49 peer would frame a
        // 200,000-element read. All 24 bytes are present, so the only
        // thing that can reject it is the version gate.
        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.set_payload_size(0, 200_000, CA_MINOR_VERSION)
            .expect("frame it as a V49 peer would");
        client
            .write_all(&hdr.to_bytes_extended())
            .await
            .expect("write extended header");
        client.flush().await.expect("flush");

        let (eca, diag) = read_until_error(&mut client, 8)
            .await
            .expect("server must reply CA_PROTO_ERROR");
        assert_eq!(
            diag, "CAS: Missaligned protocol rejected",
            "C reads the pre-V49 0xffff postsize as a 65,551-byte message and \
             rejects it at the alignment test (camessage.c:2452)"
        );
        assert_eq!(
            eca, ECA_INTERNAL,
            "C sends ECA_INTERNAL for a misaligned message"
        );

        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handler exits")
            .expect("join ok");
        assert!(
            res.is_err(),
            "C disconnects the client after the misaligned rejection"
        );
    }

    /// A V49 peer sending the SAME bytes is served normally — the
    /// rejection above must be attributable to the version gate, not to
    /// the frame itself. The read targets a non-existent channel, so the
    /// reply is ECA_BADCHID / a channel error, never ECA_INTERNAL.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn v49_peer_extended_marker_accepted() {
        let (mut client, _acf_reload_tx, handle) = spawn_handler().await;

        let mut ver = CaHeader::new(CA_PROTO_VERSION);
        ver.count = CA_MINOR_VERSION;
        client
            .write_all(&ver.to_bytes())
            .await
            .expect("write version");

        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.set_payload_size(0, 200_000, CA_MINOR_VERSION)
            .expect("V49 peer accepts the extended header");
        client
            .write_all(&hdr.to_bytes_extended())
            .await
            .expect("write extended header");
        client.flush().await.expect("flush");

        // The read targets a channel that was never created, so C answers
        // with its bad-resource-id error and drops the circuit either way.
        // What must differ is WHY: the V49 peer's header is parsed as an
        // extended header, never rejected as a misaligned plain one.
        let (_eca, diag) = read_until_error(&mut client, CA_MINOR_VERSION)
            .await
            .expect("server replies with an error for the unknown sid");
        assert_ne!(
            diag, "CAS: Missaligned protocol rejected",
            "a V49 peer's extended header must be parsed, not rejected as misaligned"
        );
        drop(client);
        let _ = tokio::time::timeout(Duration::from_secs(2), handle).await;
    }

    /// C `vsend_err` (`camessage.c:201-223`) echoes the request header in
    /// extended form only when `CA_V49(minor)`. For a pre-V49 peer the
    /// echo is the plain 16-byte header — a 24-byte echo would de-sync a
    /// client with no annex parser.
    #[epics_macros_rs::epics_test]
    async fn pre_v49_error_echo_is_sixteen_bytes() {
        let (outbox, mut drain) = live_outbox();
        let mut original = CaHeader::new(CA_PROTO_READ_NOTIFY);
        original
            .set_payload_size(0, 0x1_0000, CA_MINOR_VERSION)
            .expect("extended original");
        assert!(original.is_extended());

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "boom",
            8, // pre-V49 peer
        )
        .expect("send_ca_error succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let diag = pad_string("boom");
        assert_eq!(
            frame.len(),
            CaHeader::SIZE + 16 + diag.len(),
            "pre-V49 echo must be the 16-byte header form"
        );
        let echo_postsize = u16::from_be_bytes([frame[18], frame[19]]);
        assert_eq!(
            echo_postsize, 0,
            "the echoed 16-bit postsize is the truncated original \
             (C: htons((ca_uint16_t) curp->m_postsize))"
        );
    }

    /// The same error to a V49 peer keeps the 24-byte extended echo.
    #[epics_macros_rs::epics_test]
    async fn v49_error_echo_is_twenty_four_bytes() {
        let (outbox, mut drain) = live_outbox();
        let mut original = CaHeader::new(CA_PROTO_READ_NOTIFY);
        original
            .set_payload_size(0, 0x1_0000, CA_MINOR_VERSION)
            .expect("extended original");

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "boom",
            CA_MINOR_VERSION,
        )
        .expect("send_ca_error succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let diag = pad_string("boom");
        assert_eq!(
            frame.len(),
            CaHeader::SIZE + 24 + diag.len(),
            "V49 echo carries the 8-byte annex"
        );
    }

    /// C `vsend_err` chooses the echo's form from the request's real size
    /// and count, and its condition is an OR over BOTH
    /// (`camessage.c:201-202`). A normal-form request carrying
    /// `m_count == 0xffff` therefore gets the 24-byte echo, even though it
    /// arrived in 16 bytes with no annex of its own.
    ///
    /// The port asked the parsed header whether it had arrived extended, so
    /// this request was echoed in 16 bytes: eight bytes shorter than a C
    /// softIoc's answer to the identical frame, with the diagnostic starting
    /// at a different offset.
    #[epics_macros_rs::epics_test]
    async fn a_max_count_request_in_normal_form_is_echoed_extended() {
        let (outbox, mut drain) = live_outbox();
        // Normal form on the wire: no annex, `m_count` at its 16-bit ceiling.
        let mut original = CaHeader::new(CA_PROTO_EVENT_ADD);
        original.count = 0xFFFF;
        assert!(!original.is_extended(), "the request arrived in 16 bytes");

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "boom",
            CA_MINOR_VERSION,
        )
        .expect("send_ca_error succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let diag = pad_string("boom");
        assert_eq!(
            frame.len(),
            CaHeader::SIZE + 24 + diag.len(),
            "m_count >= 0xffff alone selects the extended echo"
        );
        assert_eq!(
            u16::from_be_bytes([frame[18], frame[19]]),
            0xFFFF,
            "the echo carries the extended marker C writes"
        );
        assert_eq!(
            u16::from_be_bytes([frame[22], frame[23]]),
            0,
            "C zeroes the 16-bit m_count when the annex carries the real one"
        );
        assert_eq!(
            u32::from_be_bytes([frame[36], frame[37], frame[38], frame[39]]),
            0xFFFF,
            "the annex carries the request's real count"
        );
    }

    /// The converse, from the same OR: an extended request whose real size
    /// and count both fit in 16 bits is echoed in the SHORT form, because C
    /// reads the values and not the layout they arrived in.
    #[epics_macros_rs::epics_test]
    async fn an_extended_request_with_small_values_is_echoed_short() {
        let (outbox, mut drain) = live_outbox();
        // Extended on the wire, but neither value needs the annex.
        let mut original = CaHeader::new(CA_PROTO_READ_NOTIFY);
        original.postsize = 0xFFFF;
        original.extended_postsize = Some(8);
        original.extended_count = Some(3);
        assert!(original.is_extended(), "the request arrived in 24 bytes");

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "boom",
            CA_MINOR_VERSION,
        )
        .expect("send_ca_error succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let diag = pad_string("boom");
        assert_eq!(
            frame.len(),
            CaHeader::SIZE + 16 + diag.len(),
            "neither value reaches 0xffff, so C echoes the 16-byte form"
        );
        assert_eq!(
            u16::from_be_bytes([frame[18], frame[19]]),
            8,
            "the echoed postsize is the request's real one, not the marker"
        );
        assert_eq!(
            u16::from_be_bytes([frame[22], frame[23]]),
            3,
            "the echoed count is the request's real one"
        );
    }

    /// A response too large for the 16-bit header cannot be framed for a
    /// pre-V49 peer. C `read_reply` / `read_action` answer with
    /// `send_err(ECA_16KARRAYCLIENT)` (`camessage.c:622-631`) rather than
    /// emitting an extended header the peer cannot parse.
    #[epics_macros_rs::epics_test]
    async fn oversize_reply_to_pre_v49_peer_is_eca_16karrayclient() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{DBR_LONG, EpicsValue};

        let (outbox, mut drain) = live_outbox();
        // 20,000 LONG elements = 80,000 payload bytes → needs the
        // extended header (>= 0xffff).
        let values: Vec<i32> = vec![7; 20_000];
        let snapshot = Snapshot::new(
            EpicsValue::LongArray(values.into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let req = CaHeader::new(CA_PROTO_READ_NOTIFY);

        send_monitor_snapshot(
            &outbox,
            9,
            DBR_LONG,
            20_000,
            &snapshot,
            ReplyContext {
                req_hdr: req,
                client_minor: 8,
            },
        )
        .expect("the error reply itself must succeed");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let cmmd = u16::from_be_bytes([frame[0], frame[1]]);
        let eca = u32::from_be_bytes([frame[12], frame[13], frame[14], frame[15]]);
        assert_eq!(cmmd, CA_PROTO_ERROR, "pre-V49 peer gets an error, not data");
        assert_eq!(
            eca, ECA_16KARRAYCLIENT,
            "C answers an unframeable large array with ECA_16KARRAYCLIENT"
        );
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod extended_header_split_tests {
    //! C-parity regression: a TCP segment that ends in the middle of an
    //! extended-form header (16..24 bytes, `m_postsize == 0xffff`) must
    //! make the framing loop *wait* for the rest of the header, not
    //! disconnect the client. C `rsrv/camessage.c:2412-2415` does
    //! `status = RSRV_OK; break;` for this partial-header case.
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::AsyncWriteExt;

    /// Feed exactly 20 bytes of an extended-form header (a 16-byte base
    /// header with `postsize == 0xFFFF`, plus 4 of the 8 extended
    /// bytes) and assert `handle_client` does NOT return early with an
    /// error: it must block awaiting the remaining 4 bytes. Pre-fix,
    /// `from_bytes_extended` returned `Err("extended header
    /// incomplete")` and the `?` closed the connection.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn partial_extended_header_waits_not_disconnects() {
        let db = Arc::new(PvDatabase::new());
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        // A ONE-byte pipe, so the write below cannot outrun the handler. On a
        // roomier pipe the whole prefix lands in the buffer at once and the
        // handler may parse it in a single read — the 20-byte state under test
        // would never occur, and the test would pass without entering it.
        let (client_io, server_io) = tokio::io::duplex(1);
        let peer: SocketAddr = "127.0.0.1:55123".parse().unwrap();

        let mut handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        // Build a CA_PROTO_READ_NOTIFY header in extended form:
        // postsize=0xFFFF marks extended; write only 20 of the 24
        // header bytes so the framing loop sees a partial ext header.
        let mut hdr = CaHeader::new(CA_PROTO_READ_NOTIFY);
        hdr.postsize = 0xFFFF;
        let base = hdr.to_bytes();
        let mut prefix = base.to_vec();
        // 4 of the 8 extended bytes (extended postsize = 0).
        prefix.extend_from_slice(&[0u8, 0, 0, 0]);
        assert_eq!(prefix.len(), 20);

        // Identify as V49 first: C only parses the extended annex when
        // `CA_V49(client->minor_version_number)` (`camessage.c:2410`), so
        // the partial-annex wait is reachable only for a V49 peer. A
        // pre-V49 peer sending the same bytes is rejected — see
        // `pre_v49_extended_marker_rejected_as_misaligned`.
        let mut ver = CaHeader::new(CA_PROTO_VERSION);
        ver.count = CA_MINOR_VERSION;
        let mut stream = ver.to_bytes().to_vec();
        stream.extend_from_slice(&prefix);
        assert_eq!(stream.len(), 36);

        /// What this absence claim can observe: the handler returning, or the
        /// pipe having drained past the point where it would have.
        #[derive(Debug)]
        enum Seen {
            HandlerReturned,
            PrefixDrained,
        }

        // The barrier is the pipe draining: through a 1-byte buffer this write
        // completes only once the handler has taken 35 of the 36 bytes, so it
        // has parsed the VERSION and been round the partial-annex branch at
        // 16, 17, 18 and 19 prefix bytes and chosen to read on. A handler that
        // returned stops reading, the write stalls, and its return arrives
        // first. A window only ever proved the return was slower than it.
        // The pipe is bidirectional and both directions share the 1-byte
        // buffer, so the server's VERSION greeting would wedge it the moment
        // nobody reads: keep the reverse direction moving in its own task.
        let (mut client_rd, mut client_wr) = tokio::io::split(client_io);
        let reply_drain = tokio::spawn(async move {
            use tokio::io::AsyncReadExt as _;
            let mut sink = [0u8; 256];
            while matches!(client_rd.read(&mut sink).await, Ok(n) if n > 0) {}
        });

        fact_budget::barrier::until_async(
            "handle_client returned on a partial extended header — must wait \
             for more bytes (C camessage.c RSRV_OK; break)",
            |s: &Seen| matches!(s, Seen::HandlerReturned),
            |s: &Seen| matches!(s, Seen::PrefixDrained),
            async |remaining| {
                tokio::time::timeout(remaining, async {
                    tokio::select! {
                        biased;
                        _ = &mut handle => Some(Seen::HandlerReturned),
                        w = client_wr.write_all(&stream) => match w {
                            Ok(()) => Some(Seen::PrefixDrained),
                            // The handler dropped its end mid-write: the same
                            // event as it returning, seen from this side.
                            Err(_) => Some(Seen::HandlerReturned),
                        },
                    }
                })
                .await
                .ok()?
            },
        )
        .await;

        // Close the write half: a clean EOF on a partial frame must
        // resolve to Ok(()), never an Err.
        client_wr.shutdown().await.expect("shut the write half");
        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after EOF")
            .expect("join ok");
        assert!(
            res.is_ok(),
            "clean EOF after partial extended header must be Ok, got {res:?}"
        );
        reply_drain.abort();
    }
}

#[cfg(test)]
mod host_identity_tests {
    //! R7-16: the ACF host identity of a circuit.
    //!
    //! C rsrv's default (`asCheckClientIP == 0`, `asLibRoutines.c:34`) is to
    //! store the hostname the client claims over `CA_PROTO_HOST_NAME`
    //! unconditionally (`camessage.c:849-872`) and match HAGs against that
    //! name (`asLibRoutines.c:1031`). The port instead keyed ACF on the peer
    //! IP unless a fictitious `EPICS_CAS_USE_HOST_NAMES=YES` was set — a
    //! variable that does not exist anywhere in epics-base — so a
    //! `HOST(node)` rule that granted WRITE under C granted nothing here.
    use super::*;

    #[test]
    fn claimed_identity_takes_the_client_supplied_name() {
        // C's default path: `create_tcp_client` leaves pHostName NULL, so
        // the identity is "" until the client claims one.
        let mut id = HostIdentity::Claimed(Vec::new());
        assert_eq!(
            id.as_bytes(),
            b"",
            "no claim yet — C passes \"\" to asAddClient"
        );

        assert!(id.claim("opi-01.lab".into()), "a claimed identity takes it");
        assert_eq!(
            id.as_bytes(),
            b"opi-01.lab",
            "C stores the client-supplied name unconditionally (camessage.c:849-872)"
        );
        // `host_name_action` keeps the name's bytes as the client sent them.
        assert!(id.claim(b"opi\xff".to_vec()));
        assert_eq!(id.as_bytes(), b"opi\xff");
    }

    #[test]
    fn pinned_identity_ignores_the_client_supplied_name() {
        // C's `asCheckClientIP == 1` path: the peer IP is the identity and
        // `host_name_action` returns early without storing the claim
        // (camessage.c:838-844). The port's mTLS identity is pinned the
        // same way.
        let mut id = HostIdentity::Pinned("10.0.0.7".into());
        assert!(
            !id.claim("privileged-console".into()),
            "a pinned identity refuses the claim"
        );
        assert_eq!(
            id.as_bytes(),
            b"10.0.0.7",
            "a client cannot spoof its way past a pinned identity"
        );
    }

    /// The connection-setup decision, made where C makes it
    /// (`create_tcp_client`, `caservertask.c:1425-1439`). Reproduces the
    /// same three-way match `handle_client` runs, pinning the mapping from
    /// (mTLS identity, asCheckClientIP) to variant.
    #[test]
    fn identity_source_is_decided_once_at_connection_setup() {
        use epics_base_rs::server::access_security::{as_check_client_ip, set_as_check_client_ip};

        let peer: SocketAddr = "192.168.4.9:44321".parse().unwrap();
        let decide = |verified: Option<String>| match verified {
            Some(v) => HostIdentity::Pinned(v.into_bytes()),
            None if as_check_client_ip() => {
                HostIdentity::Pinned(peer.ip().to_string().into_bytes())
            }
            None => HostIdentity::Claimed(Vec::new()),
        };

        // C default: claimable, empty until CA_PROTO_HOST_NAME.
        set_as_check_client_ip(false);
        assert_eq!(decide(None), HostIdentity::Claimed(Vec::new()));

        // asCheckClientIP=1: pinned to the peer's dotted-quad address.
        set_as_check_client_ip(true);
        assert_eq!(
            decide(None),
            HostIdentity::Pinned("192.168.4.9".into()),
            "C fills pHostName with the peer IP (caservertask.c:1432)"
        );

        // An mTLS-verified identity outranks both modes.
        assert_eq!(
            decide(Some("CN=alice".into())),
            HostIdentity::Pinned("CN=alice".into())
        );
        set_as_check_client_ip(false);
        assert_eq!(
            decide(Some("CN=alice".into())),
            HostIdentity::Pinned("CN=alice".into()),
            "the cert identity is pinned regardless of asCheckClientIP"
        );
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod oversize_request_tests {
    //! R7-18: an oversize inbound request must NOT tear the circuit down.
    //!
    //! C `camessage.c:2471-2488` answers a message it cannot buffer with
    //! `send_err(ECA_TOLARGE)`, sets `recvBytesToDrain` to skip the body,
    //! and returns `RSRV_OK` — the circuit and every channel and
    //! subscription on it survive. The port used to `break 'client_loop
    //! Err(..)` here, so one oversize array caput destroyed the whole
    //! client. Server-side sibling of the client-side R6-21 fix.
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// End-to-end: an oversize extended-form request draws ECA_TOLARGE,
    /// its body is drained, and the circuit keeps serving — the ECHO that
    /// follows the oversize body is answered.
    ///
    /// The bound is only a *bound* when `EPICS_CA_AUTO_ARRAY_BYTES` is off:
    /// that is the sole configuration in which C's server allocates a fixed
    /// `rsrvSizeofLargeBufTCP` buffer and answers ECA_TOLARGE past it
    /// (`caservertask.c:535-541`, `camessage.c:2471-2488`). With it ON — the
    /// compiled default — C grows the buffer to whatever the peer announced and
    /// refuses nothing, so an oversize request is not a thing that exists.
    ///
    /// This test used to set `EPICS_CA_MAX_ARRAY_BYTES` **alone** and expect a
    /// refusal, which pinned the defect it was written under: that variable was
    /// also standing in as the port's DoS cap, so it bounded a path C does not
    /// bound with it. It sets both parameters now, and takes the ceiling from
    /// [`crate::protocol::max_frame_body_bytes`] rather than assuming the raw
    /// env value is the ceiling — C floors it at `MAX_TCP` and adds the 24-byte
    /// extended header, so a 4 KiB request really yields a 16 KiB buffer.
    ///
    /// It runs in a process of its own, started with both parameters.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn oversize_request_draws_eca_tolarge_and_keeps_the_circuit() {
        if own_process::rerun_with_env(&[
            ("EPICS_CA_AUTO_ARRAY_BYTES", "NO"),
            ("EPICS_CA_MAX_ARRAY_BYTES", "4096"),
        ]) {
            return;
        }
        let ceiling = crate::protocol::max_frame_body_bytes();
        assert_eq!(
            ceiling,
            crate::protocol::MAX_TCP,
            "C rounds a sub-MAX_TCP EPICS_CA_MAX_ARRAY_BYTES up to MAX_TCP"
        );

        let db = Arc::new(PvDatabase::new());
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (client_io, server_io) = tokio::io::duplex(64 * 1024);
        let peer: SocketAddr = "127.0.0.1:55124".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;

        // Identify as V49 — C only reads the extended annex for a V49 peer.
        let mut ver = CaHeader::new(CA_PROTO_VERSION);
        ver.count = CA_MINOR_VERSION;
        client.write_all(&ver.to_bytes()).await.unwrap();

        // Extended-form WRITE with a body one element past the ceiling.
        let ext_post: u32 = (ceiling + 8) as u32;
        let mut hdr = CaHeader::new(CA_PROTO_WRITE);
        hdr.postsize = 0xFFFF;
        let mut frame = hdr.to_bytes().to_vec();
        frame.extend_from_slice(&ext_post.to_be_bytes());
        frame.extend_from_slice(&1u32.to_be_bytes()); // extended count
        client.write_all(&frame).await.unwrap();
        client.flush().await.unwrap();

        // Read one whole CA frame (header + declared payload) so the next
        // read starts on a frame boundary.
        async fn read_frame(c: &mut tokio::io::DuplexStream) -> [u8; 16] {
            let mut hdr = [0u8; 16];
            tokio::time::timeout(Duration::from_secs(2), c.read_exact(&mut hdr))
                .await
                .expect("server must answer, not hang")
                .expect("server must answer, not close the circuit");
            let postsize = u16::from_be_bytes([hdr[2], hdr[3]]) as usize;
            if postsize > 0 {
                let mut body = vec![0u8; postsize];
                c.read_exact(&mut body).await.expect("frame body");
            }
            hdr
        }

        // Skip the VERSION handshake frames, then the ECA_TOLARGE error
        // must come back on the wire — not an EOF.
        let reply = loop {
            let f = read_frame(&mut client).await;
            if u16::from_be_bytes([f[0], f[1]]) != CA_PROTO_VERSION {
                break f;
            }
        };
        assert_eq!(
            u16::from_be_bytes([reply[0], reply[1]]),
            CA_PROTO_ERROR,
            "oversize request must draw a CA_PROTO_ERROR"
        );
        assert_eq!(
            u32::from_be_bytes([reply[12], reply[13], reply[14], reply[15]]),
            ECA_TOLARGE,
            "C answers an unbufferable request with ECA_TOLARGE (camessage.c:2476)"
        );

        // The circuit must still be up: pre-fix this had already been torn
        // down with a Protocol error.
        assert!(
            !handle.is_finished(),
            "an oversize request must not close the circuit (C keeps serving)"
        );

        // Ship the oversize body — the server drains it — then an ECHO.
        // The ECHO is only answered if the drain consumed exactly the body.
        client
            .write_all(&vec![0u8; ext_post as usize])
            .await
            .unwrap();
        let echo = CaHeader::new(CA_PROTO_ECHO);
        client.write_all(&echo.to_bytes()).await.unwrap();
        client.flush().await.unwrap();

        let echo_reply = read_frame(&mut client).await;
        assert_eq!(
            u16::from_be_bytes([echo_reply[0], echo_reply[1]]),
            CA_PROTO_ECHO,
            "the message after a drained oversize body must be parsed normally — \
             the drain must consume the body exactly, no more and no less"
        );

        handle.abort();
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod non_graceful_disconnect_teardown_tests {
    //! CRITICAL regression: every exit path out of `handle_client`'s
    //! read loop — not just the graceful `break` — must run the single
    //! teardown block (subscription cancel + `SubscriptionClosed`
    //! emission + write-notify abort + `ChannelCleared` emission).
    //!
    //! Before the fix, an in-loop `return Err(..)` (misaligned payload,
    //! payload-too-large, dispatch error, send-timeout, rate-limit
    //! disconnect, batched-flush error) bypassed the teardown. A client
    //! that established a subscription and then disconnected
    //! non-gracefully (TCP RST, malformed frame) would leave its
    //! `SubscriptionClosed` event unfired forever — inflating consumer
    //! refcounts that key off these events (e.g. ca_gateway).
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Build a CA_PROTO_VERSION request (minor version 13).
    pub(super) fn version_frame() -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        h.to_bytes().to_vec()
    }

    /// Build a CA_PROTO_CREATE_CHAN request for `pv_name` with the
    /// given client cid. Payload is the 8-aligned, NUL-terminated name.
    pub(super) fn create_chan_frame(cid: u32, pv_name: impl AsRef<[u8]>) -> Vec<u8> {
        let name = crate::protocol::pad_bytes(pv_name.as_ref());
        let mut h = CaHeader::new(CA_PROTO_CREATE_CHAN);
        h.cid = cid;
        h.available = CA_MINOR_VERSION as u32;
        h.set_payload_size(name.len(), 0, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes().to_vec();
        frame.extend_from_slice(&name);
        frame
    }

    /// Build a CA_PROTO_EVENT_ADD request: subscribe `sub_id` on `sid`.
    /// Payload is the 16-byte monitor request (low/high/to f32 + mask).
    pub(super) fn event_add_frame(sid: u32, sub_id: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = epics_base_rs::types::DBR_TIME_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.set_payload_size(16, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes().to_vec();
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&3u16.to_be_bytes()); // mask: value+alarm
        frame.extend_from_slice(&0u16.to_be_bytes()); // pad
        frame
    }

    /// Drain `rx` for up to `timeout`, returning the first event that
    /// satisfies `pred`, or `None` on timeout.
    pub(super) async fn await_event(
        rx: &mut broadcast::Receiver<ServerConnectionEvent>,
        timeout: Duration,
        mut pred: impl FnMut(&ServerConnectionEvent) -> bool,
    ) -> Option<ServerConnectionEvent> {
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            if remaining.is_zero() {
                return None;
            }
            match tokio::time::timeout(remaining, rx.recv()).await {
                Ok(Ok(ev)) => {
                    if pred(&ev) {
                        return Some(ev);
                    }
                }
                Ok(Err(broadcast::error::RecvError::Lagged(_))) => continue,
                Ok(Err(broadcast::error::RecvError::Closed)) | Err(_) => return None,
            }
        }
    }

    /// Read from `client` until a CA_PROTO_CREATE_CHAN response frame is
    /// seen, then return its server-assigned sid (`m_available`). The
    /// EVENT_ADD request must address the channel by this sid, not by
    /// the client cid.
    pub(super) async fn read_create_chan_sid<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        timeout: Duration,
    ) -> u32 {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 512];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for CREATE_CHAN response"
            );
            let n = tokio::time::timeout(remaining, client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed before CREATE_CHAN response");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) = CaHeader::from_bytes_extended(&acc[offset..])
                    .expect("server response header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                if hdr.cmmd == CA_PROTO_CREATE_CHAN {
                    return hdr.available;
                }
                offset += msg_len;
            }
        }
    }

    /// Read frames until a CREATE_CHAN (success) or CREATE_CH_FAIL response
    /// is seen, then return that header so the caller can distinguish the
    /// two outcomes and inspect the advertised type/count.
    pub(super) async fn read_create_chan_result<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        timeout: Duration,
    ) -> CaHeader {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 512];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for CREATE_CHAN result"
            );
            let n = tokio::time::timeout(remaining, client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed before CREATE_CHAN result");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) = CaHeader::from_bytes_extended(&acc[offset..])
                    .expect("server response header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                if hdr.cmmd == CA_PROTO_CREATE_CHAN || hdr.cmmd == CA_PROTO_CREATE_CH_FAIL {
                    return hdr;
                }
                offset += msg_len;
            }
        }
    }

    /// A CA name is bytes: softIoc R7.0.10 serves `caget` on a record named
    /// `nu\xe9b` and answers its UTF-8 spelling `not found`, on SEARCH (UDP
    /// and TCP) and on CREATE_CHAN alike.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_latin1_name_is_found_and_its_utf8_spelling_is_not() {
        use epics_base_rs::server::records::stringin::StringinRecord;
        const LATIN1: &[u8] = b"nu\xe9b";
        const UTF8: &[u8] = b"nu\xc3\xa9b";

        let db = Arc::new(PvDatabase::new());
        db.add_record(LATIN1, Box::new(StringinRecord::new("d")))
            .await
            .expect("add stringin record");

        let search = |cid: u32, name: &[u8]| {
            let padded = crate::protocol::pad_bytes(name);
            let mut h = CaHeader::new(CA_PROTO_SEARCH);
            h.data_type = CA_DO_REPLY;
            h.count = CA_MINOR_VERSION;
            h.cid = cid;
            h.available = cid;
            h.postsize = padded.len() as u16;
            [h.to_bytes().as_slice(), &padded].concat()
        };
        let peer: SocketAddr = "127.0.0.1:55225".parse().unwrap();
        for (name, found) in [(LATIN1, true), (UTF8, false)] {
            let mut batch = crate::server::udp::SearchReplyBatch::default();
            let mut ready = Vec::new();
            crate::server::udp::parse_search_datagram(
                &[version_frame(), search(1, name)].concat(),
                &db,
                5064,
                peer,
                &mut batch,
                &mut ready,
                &mut crate::server::udp::Deferred::new(Arc::default(), peer.ip()),
            );
            let replied = !ready.is_empty() || batch.shape_trailing().is_some();
            assert_eq!(replied, found, "UDP SEARCH {name:?}");
        }

        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, mut conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);
        let (client_io, server_io) = tokio::io::duplex(4096);
        let server_db = db.clone();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                server_db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");

        for (cid, name, want) in [(1, LATIN1, CA_PROTO_SEARCH), (2, UTF8, CA_PROTO_NOT_FOUND)] {
            client.write_all(&search(cid, name)).await.expect("search");
            let hdr = read_reply(&mut client, &[CA_PROTO_SEARCH, CA_PROTO_NOT_FOUND]).await;
            assert_eq!(hdr.cmmd, want, "TCP SEARCH {name:?}");
        }

        for (cid, name, want) in [
            (0xA1, LATIN1, CA_PROTO_CREATE_CHAN),
            (0xA2, UTF8, CA_PROTO_CREATE_CH_FAIL),
        ] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
            assert_eq!(hdr.cmmd, want, "CREATE_CHAN {name:?}");
        }
        let created = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::ChannelCreated { .. })
        })
        .await;
        assert!(
            matches!(
                created,
                Some(ServerConnectionEvent::ChannelCreated { ref pv_name, .. }) if **pv_name == *LATIN1
            ),
            "{created:?}"
        );

        drop(client);
        handle.abort();
    }

    /// The next reply whose command is one of `cmmds`.
    async fn read_reply<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        cmmds: &[u16],
    ) -> CaHeader {
        loop {
            let mut head = [0u8; CaHeader::SIZE];
            tokio::time::timeout(Duration::from_secs(3), client.read_exact(&mut head))
                .await
                .expect("reply within timeout")
                .expect("read ok");
            let hdr = CaHeader::from_bytes(&head).expect("header parses");
            let mut body = vec![0u8; hdr.postsize as usize];
            client.read_exact(&mut body).await.expect("body");
            if cmmds.contains(&hdr.cmmd) {
                return hdr;
            }
        }
    }

    /// Regression: a record-level `$` long-string channel — `REC$` with no
    /// explicit `.FIELD` — must resolve and create as a CHAR[40] channel.
    /// C dbChannel.c:486-505 strips the `$` modifier AFTER the record/field
    /// name lookup (`dbEntryToAddr`, `:478`), so it applies to the default
    /// VAL field. The port
    /// previously stripped `$` only from an explicit `.FIELD`, leaving it on
    /// the record key so `find_entry_from` missed the record and returned
    /// CREATE_CH_FAIL where C serves the field's long string.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn record_level_dollar_creates_long_string_channel() {
        use epics_base_rs::server::records::stringin::StringinRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("longstr:rec", Box::new(StringinRecord::new("hello")))
            .await
            .expect("add stringin record");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55223".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        // Record-level `$`: no explicit `.FIELD`.
        client
            .write_all(&create_chan_frame(0xAA, "longstr:rec$"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");

        let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.cmmd, CA_PROTO_CREATE_CHAN,
            "record-level `REC$` must create the channel, not CREATE_CH_FAIL"
        );
        // A `$` long string is served as CHAR[40] (DbFieldType::Char == 4).
        assert_eq!(hdr.data_type, 4, "long-string channel advertises DBR_CHAR");
        assert_eq!(hdr.count, 40, "long-string channel advertises 40 elements");

        drop(client);
        handle.abort();
    }

    /// Regression: a `$` long-string channel on a string SimplePv must
    /// advertise CHAR[40], not the native DBR_STRING/1. The channel stores
    /// `long_string` and every delivery path reads its `DollarView` to
    /// emit CHAR[40], so the SimplePv arm must override the advertised
    /// type/count to match — like the RecordField arm and C
    /// dbChannel.c:486-505.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn simple_pv_dollar_advertises_char_array() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("longstr:simple", EpicsValue::String("hi".into()))
            .await
            .expect("add string pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55224".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xA1, "longstr:simple$"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");

        let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.cmmd, CA_PROTO_CREATE_CHAN,
            "string SimplePv `$` must create the channel"
        );
        assert_eq!(hdr.data_type, 4, "long-string SimplePv advertises DBR_CHAR");
        assert_eq!(hdr.count, 40, "long-string SimplePv advertises 40 elements");

        drop(client);
        handle.abort();
    }

    /// A SimplePv monitor whose get fails keeps its subscription, as softIoc
    /// does for `stringin GF "abc"` under a DBR_DOUBLE count-0 EVENT_ADD
    /// (`camessage.c:540-557`): two zeroed count-0 ECA_GETFAIL updates for
    /// "abc" and "def", then the value of "1.5".
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn simple_pv_failed_get_keeps_the_monitor() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("gf:simple", EpicsValue::String("abc".into()))
            .await
            .expect("add string pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55226".parse().unwrap();
        let server_db = db.clone();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                server_db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xA2, "gf:simple"))
            .await
            .expect("create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let mut add = event_add_frame(sid, 7);
        add[4..6].copy_from_slice(&epics_base_rs::types::DBR_DOUBLE.to_be_bytes());
        add[6..8].copy_from_slice(&0u16.to_be_bytes());
        client.write_all(&add).await.expect("event_add");

        async fn next_event_add(c: &mut tokio::io::DuplexStream) -> Vec<u8> {
            loop {
                let mut frame = vec![0u8; 16];
                tokio::time::timeout(Duration::from_secs(3), c.read_exact(&mut frame))
                    .await
                    .expect("an EVENT_ADD within 3 s")
                    .expect("read header");
                let size = u16::from_be_bytes([frame[2], frame[3]]) as usize;
                frame.resize(16 + size, 0);
                c.read_exact(&mut frame[16..]).await.expect("read body");
                if u16::from_be_bytes([frame[0], frame[1]]) == CA_PROTO_EVENT_ADD {
                    return frame;
                }
            }
        }
        let get_fail = vec![0, 1, 0, 0, 0, 6, 0, 0, 0, 0, 0, 152, 0, 0, 0, 7];
        assert_eq!(next_event_add(&mut client).await, get_fail);
        let pv = db.find_pv("gf:simple").expect("simple pv");
        pv.set(EpicsValue::String("def".into()))
            .expect("a value of the PV's type");
        assert_eq!(next_event_add(&mut client).await, get_fail);
        pv.set(EpicsValue::String("1.5".into()))
            .expect("a value of the PV's type");
        let value = next_event_add(&mut client).await;
        assert_eq!(&value[2..12], &[0, 8, 0, 6, 0, 1, 0, 0, 0, 1]);
        assert_eq!(&value[16..], &1.5f64.to_be_bytes());

        drop(client);
        handle.abort();
    }

    /// Regression: a `$` long-string channel on a non-string SimplePv must
    /// be rejected with CREATE_CH_FAIL — C dbChannel.c:500-503 returns
    /// S_dbLib_fieldNotFound for a `$` modifier on a field that is neither
    /// DBF_STRING nor a link, matching the RecordField arm.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn simple_pv_dollar_on_non_string_fails() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("num:simple", EpicsValue::Double(1.0))
            .await
            .expect("add double pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55225".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xA2, "num:simple$"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");

        let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.cmmd, CA_PROTO_CREATE_CH_FAIL,
            "`$` on a non-string SimplePv must be rejected with CREATE_CH_FAIL"
        );

        drop(client);
        handle.abort();
    }

    /// A CREATE_CHAN that skipped the search still finds a field by its
    /// declared spelling only (C `dbFindFieldPart`'s `strncmp`).
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_lower_case_field_fails_create_chan() {
        use epics_base_rs::server::records::stringin::StringinRecord;

        let db = Arc::new(PvDatabase::new());
        db.add_record("spell:rec", Box::new(StringinRecord::new("abc")))
            .await
            .expect("add stringin record");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55226".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        for (cid, name, cmmd) in [
            (0xB0, "spell:rec.VAL", CA_PROTO_CREATE_CHAN),
            (0xB1, "spell:rec.val", CA_PROTO_CREATE_CH_FAIL),
            (0xB2, "spell:rec.val$", CA_PROTO_CREATE_CH_FAIL),
        ] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            client.flush().await.expect("flush create_chan");
            let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
            assert_eq!(hdr.cmmd, cmmd, "{name}");
        }

        drop(client);
        handle.abort();
    }

    /// rsrv looks the CREATE_CHAN name up by its bytes, so `a\xff` does not
    /// find a PV named `a\u{FFFD}`.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_non_utf8_create_chan_name_is_not_decoded_lossily() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("a\u{FFFD}", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55227".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        for (cid, name, cmmd) in [
            (0xC0, "a\u{FFFD}".as_bytes(), CA_PROTO_CREATE_CHAN),
            (0xC1, b"a\xff".as_slice(), CA_PROTO_CREATE_CH_FAIL),
        ] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            client.flush().await.expect("flush create_chan");
            let hdr = read_create_chan_result(&mut client, Duration::from_secs(3)).await;
            assert_eq!(hdr.cmmd, cmmd, "{name:?}");
        }

        drop(client);
        handle.abort();
    }

    /// A client that opens a subscription and then sends a misaligned
    /// frame (postsize not 8-aligned) MUST still have its
    /// `SubscriptionClosed` event emitted. The misaligned frame drives
    /// the `break 'client_loop Err(..)` path that previously bypassed
    /// the teardown block.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn misaligned_frame_after_subscribe_still_emits_subscription_closed() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("teardown:test:pv", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, mut conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55222".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        // Establish the channel first; read back the server-assigned sid.
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xAA, "teardown:test:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        // Now subscribe, addressing the channel by its server sid.
        client
            .write_all(&event_add_frame(sid, 0xBB))
            .await
            .expect("event_add");
        client.flush().await.expect("flush event_add");

        // The server must accept the subscription before we test the
        // teardown — otherwise the test would pass vacuously.
        let opened = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::SubscriptionOpened { .. })
        })
        .await;
        assert!(
            matches!(opened, Some(ServerConnectionEvent::SubscriptionOpened { sub_id, .. }) if sub_id == 0xBB),
            "subscription must open before the disconnect test (got {opened:?})"
        );

        // Now send a definitively malformed frame: a header whose
        // postsize is not 8-byte aligned. The server rejects it with
        // ECA_INTERNAL and `break 'client_loop Err(..)` — a NON-graceful
        // exit. Before the fix this `return Err` bypassed the teardown.
        let mut bad = CaHeader::new(CA_PROTO_READ_NOTIFY);
        bad.postsize = 5; // not a multiple of 8 — misaligned
        client
            .write_all(&bad.to_bytes())
            .await
            .expect("misaligned frame");
        client.flush().await.expect("flush misaligned");

        // The teardown MUST emit SubscriptionClosed for sub_id 0xBB even
        // though the connection ended via the error path.
        let closed = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::SubscriptionClosed { .. })
        })
        .await;
        assert!(
            matches!(closed, Some(ServerConnectionEvent::SubscriptionClosed { sub_id, .. }) if sub_id == 0xBB),
            "SubscriptionClosed must fire on a non-graceful (error-path) \
             disconnect — teardown was bypassed (got {closed:?})"
        );

        // The handler returns Err for the misaligned-frame path.
        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes")
            .expect("join ok");
        assert!(
            res.is_err(),
            "misaligned frame must close the connection with Err, got {res:?}"
        );
        drop(client);
    }

    /// Control case: a graceful EOF disconnect must ALSO emit
    /// `SubscriptionClosed` (the path that always worked) — guards
    /// against the restructure regressing the `break` path.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn graceful_eof_after_subscribe_emits_subscription_closed() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("teardown:test:pv2", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, mut conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55223".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xCC, "teardown:test:pv2"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&event_add_frame(sid, 0xDD))
            .await
            .expect("event_add");
        client.flush().await.expect("flush event_add");

        let opened = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::SubscriptionOpened { .. })
        })
        .await;
        assert!(opened.is_some(), "subscription must open");

        // Graceful close: drop the write half → server reads EOF →
        // `break 'client_loop Ok(())`.
        drop(client);

        let closed = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::SubscriptionClosed { .. })
        })
        .await;
        assert!(
            matches!(closed, Some(ServerConnectionEvent::SubscriptionClosed { sub_id, .. }) if sub_id == 0xDD),
            "SubscriptionClosed must fire on graceful EOF too (got {closed:?})"
        );

        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes")
            .expect("join ok");
        assert!(res.is_ok(), "graceful EOF must be Ok, got {res:?}");
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod write_gate_order_tests {
    //! Both the deprecated `CA_PROTO_WRITE` (cmd 4) and
    //! `CA_PROTO_WRITE_NOTIFY` (cmd 19) run their DBR-type gate BEFORE
    //! their write-access gate. What differs is what the peer is told when
    //! the type fails, and that is observable when BOTH gates would fail:
    //!
    //! * `write_action`: TYPE first, and a bad type is `log_header` +
    //!   RSRV_ERROR with no frame at all — the access gate at
    //!   `camessage.c:741-751` is never reached, so the peer sees silence
    //!   and a dropped connection. That order is not the one at the pin:
    //!   `R7.0.10` runs the access gate first and reaches the type only
    //!   through `caNetConvert` (`:753-766`). `4128a7c07` (141 commits past
    //!   the tag, on `7.0`) lifts the standalone `INVALID_DB_REQ` above it,
    //!   and this port carries that, so the citation names the commit
    //!   rather than a line the pinned revision does not have.
    //! * `write_notify_action` (rsrv/camessage.c:1647-1651): TYPE first
    //!   too — this half IS at the pin, spelled `m_dataType >
    //!   LAST_BUFFER_TYPE` rather than `INVALID_DB_REQ` — and it answers
    //!   `putNotifyErrorReply(ECA_BADTYPE)` before RSRV_ERROR, so the peer
    //!   sees the status and then the drop.
    //!
    //! Neither opcode answers ECA_NOWTACCESS in that case. These two tests
    //! pin each opcode's outcome.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::access_security::parse_acf;
    use epics_base_rs::server::database::PvDatabase;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// An unsupported DBR type code: far above `LAST_BUFFER_TYPE`, and
    /// neither `DBR_PUT_ACKT` (35) nor `DBR_PUT_ACKS` (36) — so it falls
    /// through to the regular `DbFieldType::from_u16` gate and fails it.
    const BAD_DBR_TYPE: u16 = 9999;

    /// Build a write frame (`cmmd` = `CA_PROTO_WRITE` or
    /// `CA_PROTO_WRITE_NOTIFY`) addressed to `sid`, carrying `data_type`
    /// and an 8-byte (one DBR_DOUBLE) payload. `count == 1`.
    fn write_frame(cmmd: u16, sid: u32, ioid: u32, data_type: u16) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = data_type;
        h.count = 1;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(8, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes().to_vec();
        frame.extend_from_slice(&0f64.to_be_bytes());
        frame
    }

    /// Read frames from `client` until one whose command is `want_cmmd`
    /// is seen; return it. Times out (panics) otherwise.
    async fn read_frame_of_cmmd<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        want_cmmd: u16,
        timeout: Duration,
    ) -> CaHeader {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 512];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for cmmd {want_cmmd}"
            );
            let n = tokio::time::timeout(remaining, client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed before cmmd {want_cmmd}");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("response header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                if hdr.cmmd == want_cmmd {
                    return hdr;
                }
                offset += msg_len;
            }
        }
    }

    /// Spawn `handle_client` over a duplex pair with a read-only ACF
    /// (`RULE(0, READ)` — unconditional, write denied to every peer) and
    /// a single `ao` `caput:ro`: a simple PV's channel follows pcas. Returns the client half, the
    /// join handle, and the ACF-reload sender — the caller MUST keep the
    /// sender alive for the test's duration: the read loop polls
    /// `acf_reload_rx.recv()` biased-first, and a dropped sender resolves
    /// to `Closed`, which makes `handle_client` exit `Ok(())` before it
    /// ever reads a client frame.
    async fn spawn_read_only_server(
        peer_port: u16,
    ) -> (
        tokio::io::DuplexStream,
        tokio::task::JoinHandle<CaResult<()>>,
        broadcast::Sender<()>,
    ) {
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "caput:ro",
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        )
        .await
        .expect("add record");
        let cfg = parse_acf("ASG(DEFAULT) { RULE(0, READ) }").expect("parse acf");
        db.acf().store(Some(Arc::new(cfg)));
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = format!("127.0.0.1:{peer_port}").parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, handle, acf_reload_tx)
    }

    /// Drive version + create-chan and return the server-assigned sid.
    async fn handshake(client: &mut tokio::io::DuplexStream) -> u32 {
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xC1, "caput:ro"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        read_create_chan_sid(client, Duration::from_secs(3)).await
    }

    /// Deprecated `CA_PROTO_WRITE`, access-denied AND bad type: post-#934
    /// (epics-base 4128a7c07) C `write_action` checks the TYPE first —
    /// `INVALID_DB_REQ` is `log_header` + RSRV_ERROR with NO frame, so
    /// the access gate (and its ECA_NOWTACCESS reply) is never reached.
    /// Pre-#934 C ran access first and replied ECA_NOWTACCESS + keep,
    /// which the pre-fix code mirrored.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn deprecated_write_bad_type_drops_silently_before_access() {
        let (mut client, mut handle, _acf_reload_tx) = spawn_read_only_server(55330).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&write_frame(CA_PROTO_WRITE, sid, 0x42, BAD_DBR_TYPE))
            .await
            .expect("write");
        client.flush().await.expect("flush write");

        // RSRV_ERROR with no reply — the connection drops without a frame.
        let res = tokio::time::timeout(Duration::from_secs(2), &mut handle)
            .await
            .expect("handle_client completes after WRITE bad type")
            .expect("join ok");
        assert!(
            res.is_err(),
            "deprecated WRITE bad type must DROP the connection \
             (C write_action INVALID_DB_REQ RSRV_ERROR), got {res:?}"
        );
        let mut rest = Vec::new();
        tokio::io::AsyncReadExt::read_to_end(&mut client, &mut rest)
            .await
            .expect("read to EOF");
        assert!(
            rest.is_empty(),
            "C write_action sends nothing before this RSRV_ERROR, got {} bytes",
            rest.len()
        );

        drop(client);
    }

    /// `CA_PROTO_WRITE_NOTIFY`, same access-denied + bad type: C
    /// `write_notify_action` checks the TYPE FIRST → ECA_BADTYPE +
    /// RSRV_ERROR (drop). The error rides a `CA_PROTO_WRITE_NOTIFY` reply
    /// (`m_cid` = ECA status). This pins the opposite ordering so a future
    /// "unify the two opcodes" refactor cannot silently re-invert either.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn write_notify_bad_type_reports_badtype_and_drops_conn() {
        let (mut client, handle, _acf_reload_tx) = spawn_read_only_server(55331).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, 0x43, BAD_DBR_TYPE))
            .await
            .expect("write_notify");
        client.flush().await.expect("flush write_notify");

        let reply =
            read_frame_of_cmmd(&mut client, CA_PROTO_WRITE_NOTIFY, Duration::from_secs(3)).await;
        // send_put_notify_response carries the ECA status in `m_cid`.
        assert_eq!(
            reply.cid, ECA_BADTYPE,
            "WRITE_NOTIFY must report the type error first (ECA_BADTYPE), \
             not access (ECA_NOWTACCESS={ECA_NOWTACCESS}); got {}",
            reply.cid
        );

        // RSRV_ERROR after ECA_BADTYPE — the connection must drop.
        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after WRITE_NOTIFY bad type")
            .expect("join ok");
        assert!(
            res.is_err(),
            "WRITE_NOTIFY bad type must DROP the connection (C write_notify_action RSRV_ERROR), \
             got {res:?}"
        );

        drop(client);
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod deprecated_read_autosize_tests {
    //! The deprecated synchronous CA_PROTO_READ (cmd 3) does NOT
    //! autosize a zero element count. C `read_action`
    //! (rsrv/camessage.c:622-645) sizes the reply with
    //! `dbr_size_n(type, m_count)`, writes the header count as `m_count`,
    //! and calls `dbChannel_get(.., m_count, ..)` — all verbatim. Only
    //! `read_reply` (READ_NOTIFY / EVENT_ADD, camessage.c:504-509) treats
    //! `m_count == 0` as "all available elements". So a deprecated READ
    //! with count==0 against a 3-element waveform must reply count=0 with
    //! a value-less payload, while a READ_NOTIFY with count==0 autosizes
    //! to the full 3-element array.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Build a READ / READ_NOTIFY request for `sid` at `data_type` with
    /// the given element `count` (0 means "autosize" only on the NOTIFY
    /// opcode). No payload.
    fn read_request(cmmd: u16, sid: u32, ioid: u32, data_type: u16, count: u32) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = data_type;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(0, count, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        h.to_bytes_extended().to_vec()
    }

    /// Read frames until one whose command is `want_cmmd` arrives; return
    /// its header. Panics on timeout / EOF.
    async fn read_frame_of_cmmd<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        want_cmmd: u16,
        timeout: Duration,
    ) -> CaHeader {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 512];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for cmmd {want_cmmd}"
            );
            let n = tokio::time::timeout(remaining, client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed before cmmd {want_cmmd}");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("response header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                if hdr.cmmd == want_cmmd {
                    return hdr;
                }
                offset += msg_len;
            }
        }
    }

    /// Spawn `handle_client` over a duplex pair with a permissive (no
    /// ACF) server holding one waveform SimplePv `rd:arr` of `elems`.
    /// Returns the client half, the join handle, and the ACF-reload
    /// sender — the caller MUST keep the sender alive (a dropped sender
    /// makes the biased-first `acf_reload_rx.recv()` resolve `Closed`,
    /// exiting `handle_client` before it reads a client frame).
    async fn spawn_array_server(
        peer_port: u16,
        elems: Vec<f64>,
    ) -> (
        tokio::io::DuplexStream,
        tokio::task::JoinHandle<CaResult<()>>,
        broadcast::Sender<()>,
    ) {
        // A waveform: a simple PV's channel follows pcas, not rsrv.
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "rd:arr",
            Box::new(
                epics_base_rs::server::records::waveform::WaveformRecord::new(
                    elems.len() as i32,
                    epics_base_rs::types::DbFieldType::Double,
                ),
            ),
        )
        .await
        .expect("add waveform record");
        db.put_pv("rd:arr", EpicsValue::DoubleArray(elems.into()))
            .await
            .expect("seed waveform");
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = format!("127.0.0.1:{peer_port}").parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, handle, acf_reload_tx)
    }

    async fn handshake(client: &mut tokio::io::DuplexStream) -> u32 {
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xD1, "rd:arr"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        read_create_chan_sid(client, Duration::from_secs(3)).await
    }

    /// Deprecated CA_PROTO_READ (cmd 3), count==0 against a 3-element
    /// DBR_DOUBLE waveform: C ships count=0 + a value-less (0-byte for a
    /// plain DBR type) payload. Pre-fix Rust autosized to count=3 + 24
    /// payload bytes.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn deprecated_read_count0_ships_verbatim_zero() {
        let (mut client, handle, _acf_reload_tx) =
            spawn_array_server(55340, vec![1.0, 2.0, 3.0]).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&read_request(CA_PROTO_READ, sid, 0x11, DBR_DOUBLE, 0))
            .await
            .expect("read");
        client.flush().await.expect("flush read");

        let resp = read_frame_of_cmmd(&mut client, CA_PROTO_READ, Duration::from_secs(3)).await;
        assert_eq!(
            resp.actual_count(),
            0,
            "deprecated READ must echo m_count==0 verbatim (no autosize); got {}",
            resp.actual_count()
        );
        assert_eq!(
            resp.actual_postsize(),
            0,
            "deprecated READ count==0 of a plain DBR_DOUBLE ships a value-less \
             (dbr_size_n(type,0)==0) payload; got {} bytes",
            resp.actual_postsize()
        );

        drop(client);
        handle.abort();
    }

    /// Contrast: CA_PROTO_READ_NOTIFY (cmd 15), count==0 against the same
    /// waveform DOES autosize to the full 3-element array (C `read_reply`,
    /// camessage.c:507-509). Pins that the fix did not touch the NOTIFY
    /// autosize path.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn read_notify_count0_autosizes_to_full_array() {
        let (mut client, handle, _acf_reload_tx) =
            spawn_array_server(55341, vec![1.0, 2.0, 3.0]).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&read_request(
                CA_PROTO_READ_NOTIFY,
                sid,
                0x12,
                DBR_DOUBLE,
                0,
            ))
            .await
            .expect("read_notify");
        client.flush().await.expect("flush read_notify");

        let resp =
            read_frame_of_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            resp.actual_count(),
            3,
            "READ_NOTIFY count==0 must autosize to the full native array; got {}",
            resp.actual_count()
        );
        assert_eq!(
            resp.actual_postsize(),
            24,
            "READ_NOTIFY count==0 ships all 3 DBR_DOUBLE elements (3*8=24 bytes); got {}",
            resp.actual_postsize()
        );

        drop(client);
        handle.abort();
    }

    /// Build a CA_PROTO_EVENT_ADD subscribing `sub_id` on `sid` with an
    /// explicit element `count` (the stock `event_add_frame` pins count=1).
    fn event_add_request_count(sid: u32, sub_id: u32, count: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = DBR_DOUBLE;
        h.cid = sid;
        h.available = sub_id;
        h.set_payload_size(16, count, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes_extended().to_vec();
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&3u16.to_be_bytes()); // mask: value+alarm
        frame.extend_from_slice(&0u16.to_be_bytes()); // pad
        frame
    }

    /// Build a fire-and-forget CA_PROTO_WRITE of `values` so a test can
    /// seed a waveform's NORD below its NELM before reading it back.
    fn write_doubles_request(sid: u32, values: &[f64]) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_WRITE);
        h.data_type = DBR_DOUBLE;
        h.cid = sid;
        h.available = 0;
        let mut body = Vec::with_capacity(values.len() * 8);
        for v in values {
            body.extend_from_slice(&v.to_be_bytes());
        }
        h.set_payload_size(
            body.len(),
            values.len() as u32,
            crate::protocol::CA_MINOR_VERSION,
        )
        .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes_extended().to_vec();
        frame.extend_from_slice(&body);
        frame
    }

    /// Spawn `handle_client` over a duplex pair holding one waveform record
    /// `wf:rec` of buffer capacity `nelm` (NELM). A partial write leaves
    /// NORD < NELM, so this fixture separates the two — the clamp ceiling
    /// must be NELM, never the live NORD.
    async fn spawn_waveform_server(
        peer_port: u16,
        nelm: i32,
    ) -> (
        tokio::io::DuplexStream,
        tokio::task::JoinHandle<CaResult<()>>,
        broadcast::Sender<()>,
    ) {
        use epics_base_rs::server::records::waveform::WaveformRecord;
        use epics_base_rs::types::DbFieldType;
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "wf:rec",
            Box::new(WaveformRecord::new(nelm, DbFieldType::Double)),
        )
        .await
        .expect("add waveform record");
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = format!("127.0.0.1:{peer_port}").parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, handle, acf_reload_tx)
    }

    /// SECURITY — epics-base PR #934 (Item 2) parity. An oversized wire
    /// element count on READ_NOTIFY must clamp to the channel's final
    /// element count, never drive the reply zero-fill
    /// (`size_dbr_reply`) to a `count * element_size`
    /// allocation. Pre-fix an extended-header count of 0xFFFFFFFF on a
    /// DBR_DOUBLE channel sized the reply to ~34 GB and the `Vec` zero-fill
    /// aborted the whole process — a remote, unauthenticated DoS.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn read_notify_oversized_count_clamps_to_channel_capacity() {
        let (mut client, handle, _acf_reload_tx) =
            spawn_array_server(55342, vec![1.0, 2.0, 3.0]).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&read_request(
                CA_PROTO_READ_NOTIFY,
                sid,
                0x21,
                DBR_DOUBLE,
                0xFFFF_FFFF,
            ))
            .await
            .expect("read_notify");
        client.flush().await.expect("flush read_notify");

        let resp =
            read_frame_of_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            resp.actual_count(),
            3,
            "0xFFFFFFFF must clamp to the 3-element channel capacity, not the wire count; got {}",
            resp.actual_count()
        );
        assert_eq!(
            resp.actual_postsize(),
            24,
            "clamped reply ships exactly 3 DBR_DOUBLE elements (24 bytes), not a count-sized \
             buffer; got {}",
            resp.actual_postsize()
        );

        drop(client);
        handle.abort();
    }

    /// SECURITY — same PR #934 clamp on the EVENT_ADD path. The count is
    /// clamped BEFORE it is stored on the subscription, so both the initial
    /// snapshot and every steady-state monitor delivery (the producer in
    /// `monitor.rs`, a second copy of the unbounded zero-fill) are bounded.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn event_add_oversized_count_clamps_to_channel_capacity() {
        let (mut client, handle, _acf_reload_tx) =
            spawn_array_server(55343, vec![1.0, 2.0, 3.0]).await;
        let sid = handshake(&mut client).await;

        client
            .write_all(&event_add_request_count(sid, 0x31, 0xFFFF_FFFF))
            .await
            .expect("event_add");
        client.flush().await.expect("flush event_add");

        let resp =
            read_frame_of_cmmd(&mut client, CA_PROTO_EVENT_ADD, Duration::from_secs(3)).await;
        assert_eq!(
            resp.actual_count(),
            3,
            "EVENT_ADD 0xFFFFFFFF must clamp to the 3-element capacity; got {}",
            resp.actual_count()
        );
        assert_eq!(
            resp.actual_postsize(),
            24,
            "clamped monitor frame ships 3 DBR_DOUBLE elements (24 bytes); got {}",
            resp.actual_postsize()
        );

        drop(client);
        handle.abort();
    }

    /// SECURITY + parity boundary — the clamp ceiling is the channel's
    /// final element count (NELM, buffer capacity), NOT the live value
    /// length (NORD). A dynamic waveform (NELM=8) written to only 3
    /// elements (NORD=3) must still frame a `caget -# 8` at 8 padded
    /// elements — a NORD ceiling would wrongly truncate it to 3 — while an
    /// oversized 0xFFFFFFFF request clamps to 8, not 3.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn read_notify_count_clamps_to_waveform_nelm_not_nord() {
        let (mut client, handle, _acf_reload_tx) = spawn_waveform_server(55344, 8).await;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xE1, "wf:rec"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // Seed NORD=3 (< NELM=8) with a fire-and-forget WRITE.
        client
            .write_all(&write_doubles_request(sid, &[1.0, 2.0, 3.0]))
            .await
            .expect("write");
        client.flush().await.expect("flush write");

        // A request AT the NELM ceiling (8 > NORD 3) pads up to 8 — proving
        // the ceiling is NELM, not NORD (which would truncate to 3).
        client
            .write_all(&read_request(
                CA_PROTO_READ_NOTIFY,
                sid,
                0x41,
                DBR_DOUBLE,
                8,
            ))
            .await
            .expect("read at nelm");
        client.flush().await.expect("flush read at nelm");
        let at_nelm =
            read_frame_of_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            at_nelm.actual_count(),
            8,
            "count=8 (NELM) must pad up from NORD=3, not clamp to 3; got {}",
            at_nelm.actual_count()
        );
        assert_eq!(
            at_nelm.actual_postsize(),
            64,
            "8 DBR_DOUBLE elements = 64 bytes; got {}",
            at_nelm.actual_postsize()
        );

        // An oversized request clamps to NELM (8), never NORD (3).
        client
            .write_all(&read_request(
                CA_PROTO_READ_NOTIFY,
                sid,
                0x42,
                DBR_DOUBLE,
                0xFFFF_FFFF,
            ))
            .await
            .expect("read oversized");
        client.flush().await.expect("flush read oversized");
        let oversized =
            read_frame_of_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            oversized.actual_count(),
            8,
            "0xFFFFFFFF must clamp to NELM=8, not NORD=3; got {}",
            oversized.actual_count()
        );
        assert_eq!(
            oversized.actual_postsize(),
            64,
            "clamped to 8 DBR_DOUBLE elements = 64 bytes; got {}",
            oversized.actual_postsize()
        );

        drop(client);
        handle.abort();
    }
}

#[cfg(test)]
mod single_write_all_framing_tests {
    //! BUG 4: GET/READ_NOTIFY, introspection (`send_monitor_snapshot`)
    //! and CA_PROTO_ERROR (`send_ca_error`) replies must reach the wire as
    //! ONE contiguous frame. A split across two writes lets a `send_timeout`
    //! cancel land between header and payload, leaving an orphan header that
    //! mis-frames every following message. A true cancel-race is
    //! non-deterministic; this asserts the structural property that makes
    //! the race impossible: exactly one pushed frame per reply. The outbox
    //! makes this stronger than the old shared-`BufWriter` invariant — each
    //! emit site builds one `Vec<u8>` and `push`es it as an atomic unit, so
    //! "one push == one frame" holds by construction, not by discipline.
    use super::*;
    use crate::server::outbox::{Outbox, OutboxDrain};

    /// Build a live outbox + its drain for a test emit site.
    pub(super) fn live_outbox() -> (Outbox, OutboxDrain) {
        crate::server::outbox::channel()
    }

    /// Drain every frame pushed to the outbox, in push order. Each push is
    /// one complete contiguous frame, so `frames.len()` is exactly the
    /// former `write_all` count this module asserts on.
    pub(super) fn drain_frames(drain: &mut OutboxDrain) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        while let Some(f) = drain.try_next() {
            frames.push(f.to_vec());
        }
        frames
    }

    /// `send_ca_error` builds response-header + echoed-request-header +
    /// diagnostic string. All three must leave in a single `write_all`.
    #[epics_macros_rs::epics_test]
    async fn send_ca_error_writes_single_frame() {
        let (outbox, mut drain) = live_outbox();
        let original = CaHeader::new(CA_PROTO_READ_NOTIFY);

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "CAS: Missaligned protocol rejected",
            crate::protocol::CA_MINOR_VERSION,
        )
        .expect("send_ca_error succeeds");

        let batches = drain_frames(&mut drain);
        assert_eq!(
            batches.len(),
            1,
            "send_ca_error must issue exactly one write_all (got {} batches: {:?})",
            batches.len(),
            batches.iter().map(|b| b.len()).collect::<Vec<_>>(),
        );
        // The one batch must be the complete frame: response header +
        // 16-byte echoed request header + padded diagnostic string.
        let frame = &batches[0];
        let payload_size = u16::from_be_bytes([frame[2], frame[3]]) as usize;
        assert_eq!(
            16 + payload_size,
            frame.len(),
            "CA_PROTO_ERROR header-declared size must match the contiguous frame",
        );
    }

    /// READ_NOTIFY get-failure / no-snapshot wire shape: C `read_reply`
    /// `status < 0` branch (`rsrv/camessage.c:540-557`) keeps the
    /// CA_PROTO_READ_NOTIFY reply at the requested count, abuses `m_cid`
    /// to carry the ECA status, and commits a `dbr_size_n(type, count)`
    /// ZEROED body. The pre-fix `send_cmd_error` shipped `count=0` + an
    /// empty body; this locks the corrected `send_no_read_access_event`
    /// shape the get-failure and no-snapshot paths now use.
    #[epics_macros_rs::epics_test]
    async fn read_notify_get_failure_frame_keeps_count_and_zero_body() {
        let (outbox, mut drain) = live_outbox();
        let requested_count = 3u32;
        // DBR_TIME_DOUBLE = compound type with 16-byte metadata, so the
        // get-failure body is non-empty even though every byte is zero —
        // exactly where `count=0`/empty diverged from C.
        send_no_read_access_event(
            &outbox,
            RefusalChannel::UNNAMED,
            StatusEvent {
                cmd: CA_PROTO_READ_NOTIFY,
                data_type: epics_base_rs::types::DBR_TIME_DOUBLE,
                count: requested_count,
                available: 0x4242_4242, // ioid echoed into m_available
                eca_status: ECA_GETFAIL,
            },
            ReplyContext {
                req_hdr: CaHeader::new(CA_PROTO_READ_NOTIFY),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("send_no_read_access_event succeeds");

        let batches = drain_frames(&mut drain);
        assert_eq!(batches.len(), 1, "one contiguous write_all");
        let frame = &batches[0];
        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse READ_NOTIFY header");
        assert_eq!(hdr.cmmd, CA_PROTO_READ_NOTIFY, "stays a READ_NOTIFY reply");
        assert_eq!(hdr.data_type, epics_base_rs::types::DBR_TIME_DOUBLE);
        assert_eq!(
            hdr.actual_count(),
            requested_count,
            "C preserves the requested count, not 0"
        );
        assert_eq!(hdr.cid, ECA_GETFAIL, "m_cid abused to carry the ECA status");
        assert_eq!(hdr.available, 0x4242_4242);

        // body = dbr_size_n(type, count), 8-aligned, all zero.
        let native =
            epics_base_rs::types::native_type_for_dbr(epics_base_rs::types::DBR_TIME_DOUBLE)
                .expect("native type");
        let body_size = epics_base_rs::types::dbr_buffer_size(
            epics_base_rs::types::DBR_TIME_DOUBLE,
            native,
            requested_count as usize,
        );
        let padded = align8(body_size);
        assert!(
            padded > 0,
            "compound DBR get-failure body must be non-empty"
        );
        assert_eq!(
            hdr.actual_postsize(),
            padded,
            "m_postsize is dbr_size_n(type, count), not 0"
        );
        assert_eq!(
            frame.len(),
            16 + padded,
            "single frame = header + zero body"
        );
        assert!(
            frame[16..].iter().all(|&b| b == 0),
            "the get-failure body is entirely zero-filled"
        );
    }

    /// Regression: when the original request used an extended
    /// 24-byte header, the outer CA_PROTO_ERROR reply must declare
    /// `m_postsize = 24 + diag_len`, not `16 + diag_len`.
    #[epics_macros_rs::epics_test]
    async fn send_ca_error_extended_original_declares_correct_payload_size() {
        let (outbox, mut drain) = live_outbox();
        // Build an extended original header: set_payload_size triggers
        // extended form when count >= 0xFFFF.
        let mut original = CaHeader::new(CA_PROTO_READ_NOTIFY);
        original
            .set_payload_size(0, 0x1_0000, crate::protocol::CA_MINOR_VERSION)
            .expect("V49 peer accepts the extended header"); // count >= 0xFFFF → extended (24 bytes)
        assert!(
            original.is_extended(),
            "test requires an extended original header"
        );

        send_ca_error(
            &outbox,
            &original,
            ECA_INTERNAL,
            0xFFFF_FFFF,
            "Regression test",
            crate::protocol::CA_MINOR_VERSION,
        )
        .expect("send_ca_error succeeds");

        let batches = drain_frames(&mut drain);
        assert_eq!(batches.len(), 1, "must issue exactly one write_all");
        let frame = &batches[0];
        // Outer CA_PROTO_ERROR response header is normal form (payload < 0xFFFF);
        // m_postsize lives at bytes [2..4].
        let declared = u16::from_be_bytes([frame[2], frame[3]]) as usize;
        assert_eq!(
            16 + declared,
            frame.len(),
            "declared m_postsize must account for the full payload (echo hdr + diag)"
        );
        // With an extended original, the echoed header contributes 24 bytes.
        // Any diagnostic shorter than 0xFFFF − 24 keeps the outer header normal.
        // Echo header occupies frame bytes [16..40]; those 24 bytes must round-trip
        // the extended marker (postsize field = 0xFFFF at echo-hdr offset 2..4).
        let echo_postsize = u16::from_be_bytes([frame[18], frame[19]]);
        assert_eq!(
            echo_postsize, 0xFFFF,
            "echoed request header must preserve the extended marker (m_postsize = 0xFFFF)"
        );
    }

    /// `send_monitor_snapshot` (the introspection EVENT_ADD reply) must
    /// emit header + padded payload as a single `write_all`.
    #[epics_macros_rs::epics_test]
    async fn send_monitor_snapshot_writes_single_frame() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{DBR_LONG, EpicsValue};

        let (outbox, mut drain) = live_outbox();
        let snapshot = Snapshot::new(
            EpicsValue::Long(123),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );

        // requested_count 0 = autosize: frame the live element count.
        send_monitor_snapshot(
            &outbox,
            9,
            DBR_LONG,
            0,
            &snapshot,
            ReplyContext {
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("send_monitor_snapshot succeeds");

        let batches = drain_frames(&mut drain);
        assert_eq!(
            batches.len(),
            1,
            "send_monitor_snapshot must issue exactly one write_all (got {} batches: {:?})",
            batches.len(),
            batches.iter().map(|b| b.len()).collect::<Vec<_>>(),
        );
    }

    /// an initial monitor snapshot for an EVENT_ADD whose
    /// request count exceeds the live element count must be framed at
    /// the requested count with a zero-padded payload — the same
    /// shape the READ path and later monitor updates use. Pre-fix the
    /// initial frame was framed at `snapshot.value.count()`, so a
    /// client saw a count/size discontinuity inside one subscription.
    #[epics_macros_rs::epics_test]
    async fn ex_r9_initial_snapshot_pads_over_requested_count() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{DBR_LONG, DbFieldType, EpicsValue};

        // Live PV holds 3 LONG elements; the client requested 8.
        let snapshot = Snapshot::new(
            EpicsValue::LongArray(vec![10, 20, 30].into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let requested_count = 8u32;

        let (outbox, mut drain) = live_outbox();
        send_monitor_snapshot(
            &outbox,
            9,
            DBR_LONG,
            requested_count,
            &snapshot,
            ReplyContext {
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("send_monitor_snapshot succeeds");

        let batches = drain_frames(&mut drain);
        assert_eq!(batches.len(), 1, "exactly one contiguous frame");
        let frame = &batches[0];

        // Standard 16-byte CA header: count 8 and the resulting
        // payload both fit under the 0xFFFF extended-form threshold.
        let postsize = u16::from_be_bytes([frame[2], frame[3]]) as usize;
        let count = u16::from_be_bytes([frame[6], frame[7]]) as u32;
        assert_eq!(
            count, requested_count,
            "the initial monitor frame must carry the REQUESTED \
             element count (8), not the live count (3)"
        );

        // DBR_LONG is a plain type (no metadata); the payload must
        // hold the requested element count of value bytes, zero-
        // padded for the elements the PV does not have.
        let elem = DbFieldType::Long.element_size();
        let value_bytes = requested_count as usize * elem;
        assert!(
            postsize >= value_bytes,
            "payload ({postsize}) must be padded to at least the \
             requested {requested_count} elements ({value_bytes} bytes)"
        );
        // The three live elements come first, then zero padding.
        let body = &frame[16..16 + postsize];
        assert_eq!(&body[0..4], &10i32.to_be_bytes(), "element 0 preserved");
        assert_eq!(&body[8..12], &30i32.to_be_bytes(), "element 2 preserved");
        assert!(
            body[3 * elem..value_bytes].iter().all(|&b| b == 0),
            "over-requested elements must be zero-filled"
        );
    }

    /// a request count SMALLER than the live element count
    /// still truncates — `send_monitor_snapshot` must own both
    /// directions of the count contract.
    #[epics_macros_rs::epics_test]
    async fn ex_r9_initial_snapshot_truncates_under_requested_count() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{DBR_LONG, EpicsValue};

        let snapshot = Snapshot::new(
            EpicsValue::LongArray(vec![1, 2, 3, 4, 5].into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let (outbox, mut drain) = live_outbox();
        send_monitor_snapshot(
            &outbox,
            9,
            DBR_LONG,
            2,
            &snapshot,
            ReplyContext {
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("send_monitor_snapshot succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let count = u16::from_be_bytes([frame[6], frame[7]]) as u32;
        assert_eq!(count, 2, "under-requested count must truncate to 2");
    }

    /// `requested_count == 0` is autosize — the frame keeps the
    /// live element count, unchanged behaviour.
    #[epics_macros_rs::epics_test]
    async fn ex_r9_autosize_keeps_live_count() {
        use epics_base_rs::server::snapshot::Snapshot;
        use epics_base_rs::types::{DBR_LONG, EpicsValue};

        let snapshot = Snapshot::new(
            EpicsValue::LongArray(vec![7, 8, 9, 10].into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let (outbox, mut drain) = live_outbox();
        send_monitor_snapshot(
            &outbox,
            9,
            DBR_LONG,
            0,
            &snapshot,
            ReplyContext {
                req_hdr: CaHeader::new(CA_PROTO_EVENT_ADD),
                client_minor: crate::protocol::CA_MINOR_VERSION,
            },
        )
        .expect("send_monitor_snapshot succeeds");

        let frames = drain_frames(&mut drain);
        let frame = &frames[0];
        let count = u16::from_be_bytes([frame[6], frame[7]]) as u32;
        assert_eq!(count, 4, "autosize (count==0) keeps the live count");
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod bfr7_event_context_filter_tests {
    //! a CA monitor initial single-event post
    //! (`db_post_single_event`, `rsrv/camessage.c:1853`) runs the
    //! channel filter chain in EVENT context (`db_create_event_log` →
    //! `dbfl_context_event`), NOT in one-shot READ context. `dec`/`sync`
    //! therefore decimate/gate the initial event, and a chain that drops
    //! the post sends NO initial `EVENT_ADD` frame (C
    //! `db_queue_event_log` fires only `if(pLog)`) — never an unfiltered
    //! fallback.
    //!
    //! These drive the full `handle_client` EVENT_ADD path; the
    //! deterministic context split (read bypasses `sync`, event gates it)
    //! is also unit-proven in
    //! `epics_base_rs::server::database::filters` tests.
    use super::non_graceful_disconnect_teardown_tests::{
        await_event, create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Read frames from `client` for `window`, returning the
    /// `(cmd, postsize)` of every COMPLETE CA frame observed. Used to
    /// assert presence/absence of an initial `CA_PROTO_EVENT_ADD` data
    /// frame.
    async fn collect_frames<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        window: Duration,
    ) -> Vec<(u16, usize)> {
        let mut acc: Vec<u8> = Vec::new();
        let mut frames: Vec<(u16, usize)> = Vec::new();
        let mut buf = [0u8; 512];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(window);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            if remaining.is_zero() {
                break;
            }
            match tokio::time::timeout(remaining, client.read(&mut buf)).await {
                Ok(Ok(0)) => break, // EOF
                Ok(Ok(n)) => {
                    acc.extend_from_slice(&buf[..n]);
                    let mut offset = 0;
                    while offset + CaHeader::SIZE <= acc.len() {
                        let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[offset..])
                        else {
                            break;
                        };
                        let msg_len = hdr_size + hdr.actual_postsize();
                        if offset + msg_len > acc.len() {
                            break;
                        }
                        frames.push((hdr.cmmd, hdr.actual_postsize()));
                        offset += msg_len;
                    }
                    acc.drain(0..offset);
                }
                Ok(Err(_)) | Err(_) => break,
            }
        }
        frames
    }

    /// Spawn `handle_client` over a duplex socket; returns the client
    /// half, the join handle, the connection-event receiver, and the
    /// ACF-reload sender. The caller MUST keep the sender alive for the
    /// connection's lifetime — dropping it closes the ACF-reload
    /// broadcast, which `handle_client` treats as a shutdown signal.
    fn spawn_server(
        db: Arc<PvDatabase>,
        port: u16,
    ) -> (
        tokio::io::DuplexStream,
        tokio::task::JoinHandle<CaResult<()>>,
        broadcast::Receiver<ServerConnectionEvent>,
        broadcast::Sender<()>,
    ) {
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);
        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, handle, conn_rx, acf_reload_tx)
    }

    /// Open a subscription on `pv_name` and return every frame the
    /// server emits in the `window` after the subscription opens.
    /// Asserts the subscription actually opened so a missing initial
    /// frame is never a vacuous pass.
    async fn subscribe_and_collect(pv_name: &str, port: u16) -> Vec<(u16, usize)> {
        subscribe_then_put(pv_name, port, &[]).await
    }

    /// [`subscribe_and_collect`] plus values written to the PV once the
    /// subscription is open, so a test can observe what the filter chain
    /// does to the monitor stream and not only to the initial post.
    async fn subscribe_then_put(pv_name: &str, port: u16, then_put: &[f64]) -> Vec<(u16, usize)> {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("bfr7:pv", EpicsValue::Double(42.0))
            .await
            .expect("add pv");
        let put_db = Arc::clone(&db);
        let (mut client, handle, mut conn_rx, _acf_reload_tx) = spawn_server(db, port);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xA1, pv_name))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        client
            .write_all(&event_add_frame(sid, 0xB1))
            .await
            .expect("event_add");
        client.flush().await.expect("flush event_add");

        let opened = await_event(&mut conn_rx, Duration::from_secs(3), |ev| {
            matches!(ev, ServerConnectionEvent::SubscriptionOpened { .. })
        })
        .await;
        assert!(
            matches!(opened, Some(ServerConnectionEvent::SubscriptionOpened { sub_id, .. }) if sub_id == 0xB1),
            "subscription must open (else the no-initial-frame assertion is vacuous): got {opened:?}"
        );

        for v in then_put {
            put_db
                .put_pv_and_post("bfr7:pv", EpicsValue::Double(*v))
                .await
                .expect("put bfr7:pv");
        }

        let frames = collect_frames(&mut client, Duration::from_millis(700)).await;
        drop(client);
        let _ = tokio::time::timeout(Duration::from_secs(2), handle).await;
        frames
    }

    /// Regression: a `sync` filter gating `while` a never-set
    /// state drops the initial monitor post in EVENT context, so the
    /// server sends NO `CA_PROTO_EVENT_ADD` data frame. Pre-fix the
    /// initial post ran in READ context, where
    /// `sync` is bypassed, so an initial frame WAS sent — this test
    /// fails against that behaviour.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn event_context_sync_gate_suppresses_initial_event() {
        // `sync.c`'s `parse_ok` resolves the state with `dbStateFind`, so
        // the state has to be declared for the channel to open at all; it
        // is simply never set.
        epics_base_rs::server::database::filters::db_state_registry()
            .get_or_create("BFR7:NEVERSET");
        let pv = r#"bfr7:pv.{"sync":{"while":"BFR7:NEVERSET"}}"#;
        let frames = subscribe_and_collect(pv, 55301).await;
        let event_adds: Vec<_> = frames
            .iter()
            .filter(|(cmd, _)| *cmd == CA_PROTO_EVENT_ADD)
            .collect();
        assert!(
            event_adds.is_empty(),
            "the event-context `sync` gate must suppress the \
             initial EVENT_ADD post — no fallback to the unfiltered \
             value (got {event_adds:?})"
        );
    }

    /// Control: an unfiltered channel still sends exactly one initial
    /// `CA_PROTO_EVENT_ADD` data frame — proving the harness/timing is
    /// sound and the suppression above is the filter's doing, not a
    /// dropped read.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn plain_channel_sends_initial_event() {
        let frames = subscribe_and_collect("bfr7:pv", 55302).await;
        let event_adds = frames
            .iter()
            .filter(|(cmd, _)| *cmd == CA_PROTO_EVENT_ADD)
            .count();
        assert!(
            event_adds >= 1,
            "control: an unfiltered channel must send an initial \
             EVENT_ADD frame (got frames {frames:?})"
        );
    }

    /// The monitor stream runs through the decimator: C forwards window
    /// slot 0 and drops the rest (`filters/decimate.c:67` in `filter()`,
    /// `if (i++ == 0)`), so
    /// with `n=2` the first of two value changes is sent and the second is
    /// not. The initial post carries its own chain (see
    /// `ChannelEntry::filter_chain`) and takes slot 0 of that one, so three
    /// posts reach the client as two frames.
    ///
    /// `offset` is deliberately absent: `decimate.c`'s opts table defines
    /// `n` alone, so the port's old `offset` extension — which is what let
    /// an earlier version of this test suppress the initial post — no
    /// longer parses.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn event_context_decimator_drops_the_second_update() {
        let pv = r#"bfr7:pv.{"dec":{"n":2}}"#;
        let frames = subscribe_then_put(pv, 55303, &[43.0, 44.0]).await;
        let event_adds: Vec<_> = frames
            .iter()
            .filter(|(cmd, _)| *cmd == CA_PROTO_EVENT_ADD)
            .collect();
        assert_eq!(
            event_adds.len(),
            2,
            "initial post plus the first update; the second update is \
             decimated away: got {frames:?}"
        );
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod r46_zero_mask_event_add_tests {
    //! EVENT_ADD with mask=0 must be rejected with CA_PROTO_ERROR
    //! (ECA_ALLOCMEM) + connection close.
    //!
    //! C reference: `db_add_event` (dbEvent.c:437-439) returns NULL when
    //! `select==0`; `event_add_action` (camessage.c:1814-1822) then calls
    //! `send_err(ECA_ALLOCMEM)` and returns `RSRV_ERROR`, closing the
    //! connection.  Previously the Rust server silently installed a dead
    //! subscription whose `Subscriber::accepts` always returned false, so
    //! no events ever arrived after the initial snapshot.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Build a CA_PROTO_EVENT_ADD request with mask=0 (the defect input).
    fn event_add_zero_mask_frame(sid: u32, sub_id: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = epics_base_rs::types::DBR_TIME_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.set_payload_size(16, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes().to_vec();
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0u16.to_be_bytes()); // mask = 0 — the defect input
        frame.extend_from_slice(&0u16.to_be_bytes()); // pad
        frame
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn zero_mask_event_add_replies_eca_allocmem_and_disconnects() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("r46:pv", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55400".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "r46:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // Send the defect input: EVENT_ADD with mask=0.
        client
            .write_all(&event_add_zero_mask_frame(sid, 0xC0DE))
            .await
            .expect("zero-mask event_add");
        client.flush().await.expect("flush zero-mask event_add");

        // Read server output until EOF; expect at least one CA_PROTO_ERROR
        // frame before the connection closes.
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 256];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for server to close"
            );
            match tokio::time::timeout(remaining, client.read(&mut buf)).await {
                Ok(Ok(0)) => break, // EOF — server closed
                Ok(Ok(n)) => acc.extend_from_slice(&buf[..n]),
                Ok(Err(_)) | Err(_) => break,
            }
        }

        // Scan the accumulated bytes for a CA_PROTO_ERROR frame.
        let mut got_error = false;
        let mut offset = 0;
        while offset + CaHeader::SIZE <= acc.len() {
            if let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[offset..]) {
                if hdr.cmmd == CA_PROTO_ERROR {
                    got_error = true;
                    break;
                }
                let msg_len = hdr_size + hdr.actual_postsize();
                if msg_len == 0 {
                    break;
                }
                offset += msg_len;
            } else {
                break;
            }
        }
        assert!(
            got_error,
            "zero-mask EVENT_ADD must produce a CA_PROTO_ERROR (ECA_ALLOCMEM) \
             reply before the connection closes (received {} bytes: {acc:?})",
            acc.len()
        );

        // The handler must exit with Err (RSRV_ERROR path, not graceful EOF).
        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after zero-mask rejection")
            .expect("join ok");
        assert!(
            res.is_err(),
            "zero-mask EVENT_ADD must close the connection with Err \
             (matches C RSRV_ERROR), got {res:?}"
        );
    }

    /// Build a CA_PROTO_EVENT_ADD request with an arbitrary `mask`.
    fn event_add_mask_frame(sid: u32, sub_id: u32, mask: u16) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = epics_base_rs::types::DBR_TIME_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.set_payload_size(16, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut frame = h.to_bytes().to_vec();
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&0f32.to_be_bytes());
        frame.extend_from_slice(&mask.to_be_bytes());
        frame.extend_from_slice(&0u16.to_be_bytes()); // pad
        frame
    }

    /// Regression: a mask above UCHAR_MAX (256, reachable because the CA
    /// wire mask is a `u16`) must be rejected exactly like mask==0. C
    /// `db_add_event` (dbEvent.c:437) returns NULL for
    /// `select == 0 || select > UCHAR_MAX`, which `event_add_action` turns
    /// into ECA_ALLOCMEM + RSRV_ERROR (camessage.c:1812-1823). The previous
    /// guard checked only mask==0, so a mask in 256..=65535 silently
    /// installed a never-firing subscription.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn over_max_mask_event_add_replies_eca_allocmem_and_disconnects() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("r46:pv", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55402".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "r46:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // mask = 256 — one past UCHAR_MAX.
        client
            .write_all(&event_add_mask_frame(sid, 0xC0DE, 256))
            .await
            .expect("over-max event_add");
        client.flush().await.expect("flush over-max event_add");

        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 256];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(3));
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for server to close"
            );
            match tokio::time::timeout(remaining, client.read(&mut buf)).await {
                Ok(Ok(0)) => break, // EOF — server closed
                Ok(Ok(n)) => acc.extend_from_slice(&buf[..n]),
                Ok(Err(_)) | Err(_) => break,
            }
        }

        let mut got_error = false;
        let mut offset = 0;
        while offset + CaHeader::SIZE <= acc.len() {
            if let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[offset..]) {
                if hdr.cmmd == CA_PROTO_ERROR {
                    got_error = true;
                    break;
                }
                let msg_len = hdr_size + hdr.actual_postsize();
                if msg_len == 0 {
                    break;
                }
                offset += msg_len;
            } else {
                break;
            }
        }
        assert!(
            got_error,
            "mask>UCHAR_MAX EVENT_ADD must produce a CA_PROTO_ERROR (ECA_ALLOCMEM) \
             reply before the connection closes (received {} bytes: {acc:?})",
            acc.len()
        );

        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after over-max-mask rejection")
            .expect("join ok");
        assert!(
            res.is_err(),
            "mask>UCHAR_MAX EVENT_ADD must close the connection with Err \
             (matches C RSRV_ERROR), got {res:?}"
        );
    }

    /// Guard-ordering regression: an EVENT_ADD carrying an unknown/stale
    /// SID *and* mask==0 must emit the bad-SID `ECA_INTERNAL` "Bad
    /// Resource ID" frame, NOT the spurious `ECA_ALLOCMEM` mask frame. In
    /// C `event_add_action` the missing-channel branch (`if (!pciu) {
    /// logBadId; return RSRV_ERROR; }`, camessage.c:1773-1777) runs
    /// *before* the `db_add_event` NULL (select==0) ALLOCMEM path
    /// (camessage.c:1812-1823). `logBadId` (camessage.c:307-320) sends
    /// `send_err(ECA_INTERNAL, "Bad Resource ID")` with the cid=0xFFFFFFFF
    /// sentinel (MPTOPCIU→NULL), flushed by camsgtask.c:142-143 before the
    /// disconnect — so an unknown SID draws ECA_INTERNAL regardless of
    /// mask. The defective guard ran the mask==0 check before the channel
    /// lookup and replied `CA_PROTO_ERROR(ECA_ALLOCMEM, m_cid=0xFFFF_FFFF)`
    /// here.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn unknown_sid_zero_mask_event_add_sends_bad_resource_id() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("r46:pv", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55401".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "r46:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // Target a SID the server never assigned: unknown/stale channel.
        let unknown_sid = sid.wrapping_add(0xDEAD);
        assert_ne!(
            unknown_sid, sid,
            "test must use a SID distinct from the real one"
        );
        client
            .write_all(&event_add_zero_mask_frame(unknown_sid, 0xC0DE))
            .await
            .expect("unknown-sid zero-mask event_add");
        client
            .flush()
            .await
            .expect("flush unknown-sid zero-mask event_add");

        // Read server output until EOF; the unknown SID must produce the
        // bad-SID `ECA_INTERNAL` frame, then the server closes.
        let acc = drain_to_eof(&mut client, Duration::from_secs(3)).await;

        // The first CA_PROTO_ERROR frame must be the bad-SID ECA_INTERNAL
        // ("Bad Resource ID") frame with the 0xFFFFFFFF cid sentinel — NOT
        // the mask-path ECA_ALLOCMEM frame the defective guard emitted.
        let err = first_ca_proto_error(&acc).unwrap_or_else(|| {
            panic!(
                "EVENT_ADD on an unknown SID with mask=0 must emit the bad-SID \
                 ECA_INTERNAL frame (C logBadId), but no CA_PROTO_ERROR was emitted \
                 (received {} bytes: {acc:?})",
                acc.len()
            )
        });
        assert_eq!(
            err.available, ECA_INTERNAL,
            "Guard ordering: unknown-SID EVENT_ADD must reply ECA_INTERNAL \
             (bad-SID logBadId), not ECA_ALLOCMEM (mask path); got eca={:#x}",
            err.available
        );
        assert_eq!(
            err.cid, 0xFFFF_FFFF,
            "bad-SID ECA_INTERNAL frame echoes the 0xFFFFFFFF cid sentinel \
             (MPTOPCIU→NULL ⇒ vsend_err cid=0xffffffff), got {:#x}",
            err.cid
        );

        // The handler still closes the connection with Err (RSRV_ERROR).
        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after unknown-sid event_add")
            .expect("join ok");
        assert!(
            res.is_err(),
            "Guard ordering: unknown-SID EVENT_ADD must close the connection with \
             Err (matches C RSRV_ERROR), got {res:?}"
        );
    }

    /// Build a deprecated CA_PROTO_READ (cmd=3) request addressing
    /// `sid` with DBR `data_type`, element `count`, and read `ioid`.
    fn read_frame(sid: u32, data_type: u16, count: u16, ioid: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_READ);
        h.data_type = data_type;
        h.count = count;
        h.cid = sid;
        h.available = ioid;
        h.to_bytes().to_vec()
    }

    /// Read all server output until EOF (server closed) or `timeout`.
    async fn drain_to_eof<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        timeout: Duration,
    ) -> Vec<u8> {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 256];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(
                !remaining.is_zero(),
                "timed out waiting for server to close"
            );
            match tokio::time::timeout(remaining, client.read(&mut buf)).await {
                Ok(Ok(0)) => break,
                Ok(Ok(n)) => acc.extend_from_slice(&buf[..n]),
                Ok(Err(_)) | Err(_) => break,
            }
        }
        acc
    }

    /// Scan `acc` for the first CA_PROTO_ERROR frame and return its
    /// parsed header, or `None` if there is none.
    fn first_ca_proto_error(acc: &[u8]) -> Option<CaHeader> {
        let mut offset = 0;
        while offset + CaHeader::SIZE <= acc.len() {
            if let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[offset..]) {
                if hdr.cmmd == CA_PROTO_ERROR {
                    return Some(hdr);
                }
                let msg_len = hdr_size + hdr.actual_postsize();
                if msg_len == 0 {
                    break;
                }
                offset += msg_len;
            } else {
                break;
            }
        }
        None
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn deprecated_read_unknown_sid_bad_type_sends_bad_resource_id() {
        // C `read_action` (`rsrv/camessage.c:601-616`) resolves the
        // channel BEFORE checking the DBR type, so an unknown SID takes
        // the bad-SID `logBadId` branch even when the requested type is
        // also invalid. `logBadId` (camessage.c:307-320) sends
        // ECA_INTERNAL ("Bad Resource ID", cid=0xFFFFFFFF), flushed by
        // camsgtask.c:142-143 before the disconnect — NOT the post-lookup
        // ECA_BADTYPE. Pre-fix Rust checked the type first and emitted a
        // spurious ECA_BADTYPE(cid=0xFFFFFFFF) ahead of the lookup.
        let db = Arc::new(PvDatabase::new());
        db.add_pv("a41:pv", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55411".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "a41:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        let unknown_sid = sid.wrapping_add(0xDEAD);
        assert_ne!(
            unknown_sid, sid,
            "test must use a SID distinct from the real one"
        );
        // Bad DBR type (99 > LAST_BUFFER_TYPE = 38) on the unknown SID.
        client
            .write_all(&read_frame(unknown_sid, 99, 1, 0x4141))
            .await
            .expect("read unknown sid bad type");
        client.flush().await.expect("flush read");

        let acc = drain_to_eof(&mut client, Duration::from_secs(3)).await;
        let err = first_ca_proto_error(&acc).unwrap_or_else(|| {
            panic!(
                "deprecated READ on an unknown SID with a bad type must emit the \
                 bad-SID ECA_INTERNAL frame (C read_action logBadId), but no \
                 CA_PROTO_ERROR was emitted (received {} bytes: {acc:?})",
                acc.len()
            )
        });
        assert_eq!(
            err.available, ECA_INTERNAL,
            "unknown-SID READ takes the bad-SID logBadId branch (ECA_INTERNAL), \
             not the post-lookup ECA_BADTYPE; got eca={:#x}",
            err.available
        );
        assert_eq!(
            err.cid, 0xFFFF_FFFF,
            "bad-SID ECA_INTERNAL frame echoes the 0xFFFFFFFF cid sentinel, got {:#x}",
            err.cid
        );

        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after unknown-sid read")
            .expect("join ok");
        assert!(
            res.is_err(),
            "unknown-SID READ must close the connection with Err (C RSRV_ERROR), got {res:?}"
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn deprecated_read_known_sid_bad_type_sends_badtype_with_real_cid() {
        // with a VALID channel, C `read_action`
        // (`rsrv/camessage.c:616-619`) sends ECA_BADTYPE carrying the
        // channel's real cid (`pciu->cid`) + record name — never the
        // 0xFFFFFFFF sentinel the pre-fix code used. An `ao`: a simple PV's
        // channel follows pcas.
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "a41:pv",
            Box::new(epics_base_rs::server::records::ao::AoRecord::new(0.0)),
        )
        .await
        .expect("add record");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, _conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);

        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55412".parse().unwrap();

        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        // create_chan client cid = 1; the BADTYPE error must echo it.
        client
            .write_all(&create_chan_frame(1, "a41:pv"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush create_chan");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // Bad DBR type (99 > LAST_BUFFER_TYPE = 38) on the VALID sid.
        client
            .write_all(&read_frame(sid, 99, 1, 0x4242))
            .await
            .expect("read known sid bad type");
        client.flush().await.expect("flush read");

        let acc = drain_to_eof(&mut client, Duration::from_secs(3)).await;
        let err = first_ca_proto_error(&acc)
            .expect("deprecated READ with a valid SID + bad type must emit a CA_PROTO_ERROR");
        assert_eq!(
            err.available, ECA_BADTYPE,
            "status must be ECA_BADTYPE, got {:#x}",
            err.available
        );
        assert_ne!(
            err.cid,
            u32::MAX,
            "BADTYPE cid must be the channel's real cid, not the 0xFFFFFFFF sentinel"
        );
        assert_eq!(
            err.cid, 1,
            "BADTYPE cid must echo the create_chan client cid (pciu->cid)"
        );

        let res = tokio::time::timeout(Duration::from_secs(2), handle)
            .await
            .expect("handle_client completes after known-sid bad-type read")
            .expect("join ok");
        assert!(
            res.is_err(),
            "bad-type READ must close the connection with Err (C RSRV_ERROR), got {res:?}"
        );
    }
}

#[cfg(test)]
mod send_tmo_env_tests {
    //! Per-boundary coverage of the server's env-derived timeouts (R15-16),
    //! one test per value, each reading it in a process of its own.
    //!
    //! `EPICS_CAS_SEND_TMO=inf` used to panic `send_timeout()` on the
    //! FIRST client connect, taking the whole server down — a remotely
    //! triggerable DoS on a misconfigured host.
    use super::resolve_inactivity_timeout;
    #[cfg(tokio_backend)]
    use super::resolve_send_timeout;
    use epics_base_rs::runtime::time::FAR_FUTURE;
    use std::time::Duration;

    #[cfg(tokio_backend)]
    const SEND_DEFAULT: Duration = Duration::from_secs(5);
    /// Sub-0.1 s, and NaN, which `f64::max` discards, clamp up to this.
    #[cfg(tokio_backend)]
    const SEND_FLOOR: Duration = Duration::from_millis(100);

    #[cfg(tokio_backend)]
    fn send_tmo_is(raw: Option<&str>, want: Duration) {
        if own_process::rerun_with_env(&[("EPICS_CAS_SEND_TMO", raw)]) {
            return;
        }
        assert_eq!(
            resolve_send_timeout(),
            want,
            "EPICS_CAS_SEND_TMO={raw:?} must resolve to {want:?}"
        );
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_unset_is_the_default() {
        send_tmo_is(None, SEND_DEFAULT);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_empty_is_the_default() {
        send_tmo_is(Some(""), SEND_DEFAULT);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_fraction_is_honoured() {
        send_tmo_is(Some("2.5"), Duration::from_millis(2500));
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_padded_is_honoured() {
        send_tmo_is(Some(" 2.5 "), Duration::from_millis(2500));
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_hex_is_honoured() {
        send_tmo_is(Some("0x10"), Duration::from_secs(16));
    }

    /// Never-expiring send deadline instead of an abort.
    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_inf_never_expires() {
        send_tmo_is(Some("inf"), FAR_FUTURE);
    }

    // Rejected by `epicsScanDouble` → default.
    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_out_of_range_is_the_default() {
        send_tmo_is(Some("1e400"), SEND_DEFAULT);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_letters_are_the_default() {
        send_tmo_is(Some("abc"), SEND_DEFAULT);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_trailing_junk_is_the_default() {
        send_tmo_is(Some("2x"), SEND_DEFAULT);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_below_the_floor_is_raised() {
        send_tmo_is(Some("0.01"), SEND_FLOOR);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_zero_is_raised_to_the_floor() {
        send_tmo_is(Some("0"), SEND_FLOOR);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn send_tmo_nan_is_raised_to_the_floor() {
        send_tmo_is(Some("nan"), SEND_FLOOR);
    }

    // `doc/08-environment.md`: off by default, minimum 30, 0 disables.
    const INACTIVITY_DEFAULT: Option<Duration> = None;
    const INACTIVITY_FLOOR: Option<Duration> = Some(Duration::from_secs(30));

    fn inactivity_tmo_is(raw: Option<&str>, want: Option<Duration>) {
        if own_process::rerun_with_env(&[("EPICS_CAS_INACTIVITY_TMO", raw)]) {
            return;
        }
        assert_eq!(
            resolve_inactivity_timeout(),
            want,
            "EPICS_CAS_INACTIVITY_TMO={raw:?} must resolve to {want:?}"
        );
    }

    // Unset, empty or unreadable, NaN included: the default.
    #[test]
    fn inactivity_tmo_unset_is_the_default() {
        inactivity_tmo_is(None, INACTIVITY_DEFAULT);
    }

    #[test]
    fn inactivity_tmo_empty_is_the_default() {
        inactivity_tmo_is(Some(""), INACTIVITY_DEFAULT);
    }

    #[test]
    fn inactivity_tmo_letters_are_the_default() {
        inactivity_tmo_is(Some("abc"), INACTIVITY_DEFAULT);
    }

    #[test]
    fn inactivity_tmo_out_of_range_is_the_default() {
        inactivity_tmo_is(Some("1e400"), INACTIVITY_DEFAULT);
    }

    #[test]
    fn inactivity_tmo_nan_is_the_default() {
        inactivity_tmo_is(Some("nan"), INACTIVITY_DEFAULT);
    }

    // 0 or below turns the cap off.
    #[test]
    fn inactivity_tmo_zero_turns_the_cap_off() {
        inactivity_tmo_is(Some("0"), None);
    }

    #[test]
    fn inactivity_tmo_negative_turns_the_cap_off() {
        inactivity_tmo_is(Some("-1"), None);
    }

    // A positive value is honoured, raised to the 30 s floor.
    #[test]
    fn inactivity_tmo_below_the_floor_is_raised() {
        inactivity_tmo_is(Some("10"), INACTIVITY_FLOOR);
    }

    #[test]
    fn inactivity_tmo_at_the_floor_is_honoured() {
        inactivity_tmo_is(Some("30"), INACTIVITY_FLOOR);
    }

    #[test]
    fn inactivity_tmo_above_the_floor_is_honoured() {
        inactivity_tmo_is(Some("60"), Some(Duration::from_secs(60)));
    }

    #[test]
    fn inactivity_tmo_of_600_is_honoured() {
        inactivity_tmo_is(Some("600"), Some(Duration::from_secs(600)));
    }

    #[test]
    fn inactivity_tmo_hex_is_honoured() {
        inactivity_tmo_is(Some("0x40"), Some(Duration::from_secs(64)));
    }

    #[test]
    fn inactivity_tmo_inf_never_expires() {
        inactivity_tmo_is(Some("inf"), Some(FAR_FUTURE));
    }
}

#[cfg(test)]
mod read_reply_sans_io_tests {
    //! Sans-io proof for the READ / READ_NOTIFY reply: `build_read_reply`
    //! produces the exact wire frame from a hand-built [`Snapshot`] and the
    //! request parameters, with NO socket, NO `DuplexStream`, NO database,
    //! and NO async. Every assertion here inspects the returned frame's bytes
    //! directly. This is the increment-1 demonstration that the reply's
    //! byte production is a pure function of `(snapshot, request)` — the
    //! whole point of the sans-io split. The frame buffer it borrows is an
    //! allocator, not I/O: a test supplies its own.
    use super::*;
    use epics_base_rs::server::snapshot::Snapshot;
    use epics_base_rs::types::{DBR_LONG, DBR_STRING, EpicsValue};

    fn pool() -> std::sync::Arc<crate::server::frame::FramePool> {
        std::sync::Arc::new(crate::server::frame::FramePool::new())
    }

    fn scalar_long(v: i32) -> Snapshot {
        Snapshot::new(EpicsValue::Long(v), 0, 0, std::time::SystemTime::UNIX_EPOCH)
    }

    /// A refused get conversion is `ReadReplyError::GetFail`, which the
    /// dispatch answers with C's zeroed ECA_GETFAIL frame
    /// (`camessage.c:540-556`) and a live circuit — NOT `BadType`, which tears
    /// the connection down for a request the server can never serve.
    #[test]
    fn unparseable_string_field_read_as_double_is_err_getfail() {
        let snap = Snapshot::new(
            EpicsValue::String("hello".into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let err = build_read_reply(
            &pool(),
            epics_base_rs::types::DBR_DOUBLE,
            1,
            true,
            &snap,
            0,
            0x11,
            CA_MINOR_VERSION,
        )
        .expect_err("a string that is not a number cannot be served as DBR_DOUBLE");
        assert!(matches!(err, ReadReplyError::GetFail));

        // A parseable one still frames normally.
        let ok = Snapshot::new(
            EpicsValue::String("3.125".into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let frame = build_read_reply(
            &pool(),
            epics_base_rs::types::DBR_DOUBLE,
            1,
            true,
            &ok,
            0,
            0x11,
            CA_MINOR_VERSION,
        )
        .expect("a numeric string frames");
        assert_eq!(f64::from_be_bytes(frame[16..24].try_into().unwrap()), 3.125);
    }

    /// A `DBF_CHAR` waveform read as `DBR_STRING` ships one MAX_STRING_SIZE
    /// slot per element, so the declared count and the body agree: C
    /// `getCharString` (`dbConvert.c:417-437`) gives `m_count = 10` with
    /// `m_postsize = 400`. The collapsed conversion declared ten elements over
    /// a 40-byte body, and `size_dbr_reply` cannot repair that — it resizes
    /// only when the requested count differs from the live one, which here it
    /// does not.
    #[test]
    fn read_notify_char_waveform_as_string_is_forty_bytes_per_element() {
        let snap = Snapshot::new(
            EpicsValue::CharArray(b"ABCDEFGHIJ".to_vec().into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let frame = build_read_reply(
            &pool(),
            DBR_STRING,
            0, // notify autosize -> the live count, 10
            true,
            &snap,
            0,
            0x99,
            CA_MINOR_VERSION,
        )
        .expect("char waveform as DBR_STRING frames");

        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.count, 10, "one element per waveform byte");
        assert_eq!(hdr.postsize, 400, "ten MAX_STRING_SIZE slots");
        assert_eq!(frame.len(), 16 + 400);
        assert_eq!(&frame[16..18], b"65", "element 0 is cvtCharToString('A')");
        assert_eq!(&frame[16 + 360..16 + 362], b"74", "element 9 is 'J'");
    }

    /// A scalar READ_NOTIFY frame is header + the 8-aligned value payload,
    /// with the notify opcode, `cid == ECA_NORMAL` (the status slot), the
    /// echoed ioid, and count 1.
    #[test]
    fn read_notify_scalar_long_is_header_plus_padded_value() {
        let frame = build_read_reply(
            &pool(),
            DBR_LONG,
            0, // notify autosize → live count (scalar ⇒ 1)
            true,
            &scalar_long(0x0102_0304),
            0xAAAA_BBBB, // ignored for notify (cid slot carries status)
            0x1234_5678,
            CA_MINOR_VERSION,
        )
        .expect("scalar long read reply frames");

        assert_eq!(frame.len(), 16 + 8, "16-byte header + 8-aligned i32 body");
        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.cmmd, CA_PROTO_READ_NOTIFY);
        assert_eq!(hdr.data_type, DBR_LONG);
        assert_eq!(hdr.actual_count(), 1);
        assert_eq!(hdr.cid, ECA_NORMAL, "notify cid slot is ECA_NORMAL");
        assert_eq!(hdr.available, 0x1234_5678, "ioid echoed into m_available");
        assert_eq!(hdr.actual_postsize(), 8);
        assert_eq!(&frame[16..20], &0x0102_0304i32.to_be_bytes(), "value bytes");
        assert_eq!(&frame[20..24], &[0, 0, 0, 0], "alignment padding is zero");
    }

    /// The deprecated synchronous CA_PROTO_READ carries the READ opcode and
    /// the channel's client-side CID (`pciu->cid`), not `ECA_NORMAL`.
    #[test]
    fn deprecated_read_uses_channel_cid_and_read_opcode() {
        let frame = build_read_reply(
            &pool(),
            DBR_LONG,
            1, // non-zero ⇒ ordinary scalar, not the count==0 metadata path
            false,
            &scalar_long(42),
            0x00C0_FFEE,
            0x9,
            CA_MINOR_VERSION,
        )
        .expect("deprecated scalar read frames");

        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.cmmd, CA_PROTO_READ, "deprecated READ opcode");
        assert_eq!(
            hdr.cid, 0x00C0_FFEE,
            "deprecated READ echoes the channel CID"
        );
        assert_eq!(hdr.actual_count(), 1);
        assert_eq!(&frame[16..20], &42i32.to_be_bytes());
    }

    /// A deprecated CA_PROTO_READ with `m_count == 0` is NOT autosize: C
    /// sizes it with `dbr_size_n(type, 0)`, so a plain type ships count 0
    /// and a zero-length body (header only).
    #[test]
    fn deprecated_read_count_zero_ships_header_only_for_plain_type() {
        let frame = build_read_reply(
            &pool(),
            DBR_LONG,
            0,
            false,
            &scalar_long(7),
            0x1,
            0x2,
            CA_MINOR_VERSION,
        )
        .expect("count==0 deprecated read frames");

        assert_eq!(frame.len(), 16, "plain-type count==0 body is empty");
        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.cmmd, CA_PROTO_READ);
        assert_eq!(hdr.actual_count(), 0, "count==0 stays 0 (not autosize)");
        assert_eq!(hdr.actual_postsize(), 0);
    }

    /// A short array framed at a LARGER requested count keeps the requested
    /// count in the header and zero-fills the missing elements.
    #[test]
    fn read_notify_array_pads_to_requested_count() {
        let snap = Snapshot::new(
            EpicsValue::LongArray(vec![10, 20, 30].into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let frame = build_read_reply(&pool(), DBR_LONG, 5, true, &snap, 0, 0x7, CA_MINOR_VERSION)
            .expect("padded array frames");

        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.actual_count(), 5, "header carries the requested count");
        // 5 * 4 = 20 value bytes, 8-aligned to 24.
        assert_eq!(hdr.actual_postsize(), 24);
        assert_eq!(frame.len(), 16 + 24);
        assert_eq!(&frame[16..20], &10i32.to_be_bytes(), "element 0");
        assert_eq!(&frame[20..24], &20i32.to_be_bytes(), "element 1");
        assert_eq!(&frame[24..28], &30i32.to_be_bytes(), "element 2");
        assert!(
            frame[28..].iter().all(|&b| b == 0),
            "over-requested elements + alignment are zero-filled"
        );
    }

    /// An array framed at a SMALLER requested count truncates to it.
    #[test]
    fn read_notify_array_truncates_under_requested_count() {
        let snap = Snapshot::new(
            EpicsValue::LongArray(vec![1, 2, 3, 4, 5].into()),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let frame = build_read_reply(&pool(), DBR_LONG, 2, true, &snap, 0, 0x7, CA_MINOR_VERSION)
            .expect("truncated array frames");

        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        assert_eq!(hdr.actual_count(), 2, "count truncated to the requested 2");
        assert_eq!(frame.len(), 16 + 8, "2 * 4 = 8, already 8-aligned");
        assert_eq!(&frame[16..20], &1i32.to_be_bytes());
        assert_eq!(&frame[20..24], &2i32.to_be_bytes());
    }

    /// A reply that needs the extended (24-byte) header cannot be framed for
    /// a pre-V49 client — `build_read_reply` reports `Oversize`, which the
    /// dispatch handler maps to ECA_16KARRAYCLIENT.
    #[test]
    fn oversize_array_to_pre_v49_client_is_err_oversize() {
        let snap = Snapshot::new(
            EpicsValue::LongArray(vec![7; 20_000].into()), // 80 000 bytes > 0xFFFF
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let err = build_read_reply(&pool(), DBR_LONG, 20_000, true, &snap, 0, 0x7, 8)
            .expect_err("pre-V49 client cannot frame an extended reply");
        assert!(matches!(err, ReadReplyError::Oversize { .. }));
    }

    /// An unencodable DBR type is `BadType` (C `INVALID_DB_REQ`), which the
    /// handler turns into ECA_BADTYPE (deprecated READ) or a silent drop
    /// (READ_NOTIFY).
    #[test]
    fn unsupported_dbr_type_is_err_badtype() {
        let err = build_read_reply(
            &pool(),
            99,
            1,
            false,
            &scalar_long(0),
            0x1,
            0x2,
            CA_MINOR_VERSION,
        )
        .expect_err("type 99 > LAST_BUFFER_TYPE cannot encode");
        assert!(matches!(err, ReadReplyError::BadType));
    }

    /// Deprecated scalar DBR_STRING contracts to its NUL-terminated length
    /// (value + NUL, 8-aligned), not the fixed 40-byte slot — C `read_action`
    /// `epicsStrnLen(pStr, 40) + 1`.
    #[test]
    fn deprecated_scalar_string_contracts_to_nul_terminated_length() {
        let snap = Snapshot::new(
            EpicsValue::String(epics_base_rs::types::PvString::from("OK")),
            0,
            0,
            std::time::SystemTime::UNIX_EPOCH,
        );
        let frame = build_read_reply(
            &pool(),
            DBR_STRING,
            1,
            false,
            &snap,
            0x1,
            0x2,
            CA_MINOR_VERSION,
        )
        .expect("scalar string frames");
        let hdr = CaHeader::from_bytes(&frame[..16]).expect("parse header");
        // "OK" + NUL = 3 bytes, 8-aligned to 8 — not the 40-byte slot.
        assert_eq!(
            hdr.actual_postsize(),
            8,
            "contracted to value + NUL, 8-aligned"
        );
        assert_eq!(&frame[16..18], b"OK");
        assert_eq!(frame[18], 0, "NUL terminator");
    }
}

#[cfg(test)]
mod destroyed_channel_teardown_tests {
    //! BR-3: when the database destroys what a channel serves, the channel
    //! is RETIRED — `CA_PROTO_SERVER_DISCONN` on the wire and the monitor
    //! stops — instead of staying connected and taking one more event.
    //!
    //! C ca-gateway does exactly this on upstream death: `gatePvData::death`
    //! deletes the downstream virtual channel (`delete vc; vc = NULL;`,
    //! gatePv.cc:600-601), which is what makes `camonitor` report the
    //! disconnect. Posting an INVALID/LINK_ALARM event instead leaves the
    //! channel connected, so the client latches the last value.
    #[cfg(tokio_backend)]
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    #[cfg(tokio_backend)]
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Read frames until one carries `cmmd`, returning its header.
    #[cfg(tokio_backend)]
    async fn read_until_cmmd<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        cmmd: u16,
        timeout: Duration,
    ) -> CaHeader {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 1024];
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(timeout);
        loop {
            let remaining = deadline.saturating_duration_since(tokio::time::Instant::now());
            assert!(!remaining.is_zero(), "timed out waiting for command {cmmd}");
            let n = tokio::time::timeout(remaining, client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed before command {cmmd}");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                if hdr.cmmd == cmmd {
                    return hdr;
                }
                offset += msg_len;
            }
            acc.drain(..offset);
        }
    }

    #[cfg(tokio_backend)]
    /// The ACF sender is handed back, not dropped: `handle_client` treats a
    /// closed ACF broadcast as "the server is going away" and ends the
    /// circuit, so a helper that let it fall out of scope would close every
    /// connection before the first frame.
    pub(super) fn spawn_server(
        db: Arc<PvDatabase>,
        peer: SocketAddr,
    ) -> (
        tokio::io::DuplexStream,
        broadcast::Receiver<ServerConnectionEvent>,
        broadcast::Sender<()>,
        tokio::task::JoinHandle<CaResult<()>>,
    ) {
        let (acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (conn_tx, conn_rx) = broadcast::channel::<ServerConnectionEvent>(64);
        let (client_io, server_io) = tokio::io::duplex(8192);
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                Some(conn_tx),
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        (client_io, conn_rx, acf_reload_tx, handle)
    }

    /// The wire half: destroying a simple PV retires its channel with
    /// `CA_PROTO_SERVER_DISCONN` carrying the CLIENT's cid, on an idle
    /// circuit that sends nothing to prompt it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn destroying_a_simple_pv_sends_server_disconn_for_its_cid() {
        const CID: u32 = 0x0BAD_C0DE;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BR3:val", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let peer: SocketAddr = "127.0.0.1:55301".parse().unwrap();
        let (mut client, mut conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(CID, "BR3:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&event_add_frame(sid, 1))
            .await
            .expect("event_add");
        client.flush().await.expect("flush");
        // The initial monitor event proves the subscription is live before
        // the destruction, so the disconnect below cannot be mistaken for a
        // subscription that never started.
        read_until_cmmd(&mut client, CA_PROTO_EVENT_ADD, Duration::from_secs(3)).await;

        db.remove_simple_pv("BR3:val").await.expect("was there");

        let hdr =
            read_until_cmmd(&mut client, CA_PROTO_SERVER_DISCONN, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.cid, CID,
            "SERVER_DISCONN carries the client's cid, which is what libca \
             demultiplexes on — not the server's sid"
        );

        let cleared = super::non_graceful_disconnect_teardown_tests::await_event(
            &mut conn_rx,
            Duration::from_secs(3),
            |ev| matches!(ev, ServerConnectionEvent::ChannelCleared { cid, .. } if *cid == CID),
        )
        .await;
        assert!(
            cleared.is_some(),
            "the destruction sweep must route through the same teardown owner \
             as CLEAR_CHANNEL, so it emits ChannelCleared too"
        );

        drop(client);
        handle.abort();
    }

    /// A GET parked on a pending PV that is then destroyed gets no reply:
    /// C's `delete vc` drops the vc's queued reads (gatePv.cc:599-601), and
    /// the channel's SERVER_DISCONN is what the client sees.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_get_parked_on_a_pending_pv_that_dies_is_not_answered() {
        const CID: u32 = 0x0BAD_F00D;
        let db = Arc::new(PvDatabase::new());
        db.add_simple_pv(
            epics_base_rs::server::pv::ProcessVariable::new("BR3:pending", EpicsValue::Double(1.0))
                .pending(),
        )
        .expect("add pv");
        let peer: SocketAddr = "127.0.0.1:55303".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(CID, "BR3:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let mut get = CaHeader::new(CA_PROTO_READ_NOTIFY);
        get.data_type = epics_base_rs::types::DBR_DOUBLE;
        get.count = 1;
        get.cid = sid;
        get.available = 1;
        client
            .write_all(&get.to_bytes())
            .await
            .expect("read_notify");
        client.flush().await.expect("flush");
        tokio::time::sleep(Duration::from_millis(200)).await;

        db.remove_simple_pv("BR3:pending").await.expect("was there");

        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 1024];
        'frames: loop {
            let n = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("SERVER_DISCONN within 3 s")
                .expect("read ok");
            assert!(n > 0, "server closed before SERVER_DISCONN");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                assert_ne!(
                    hdr.cmmd, CA_PROTO_READ_NOTIFY,
                    "a destroyed PV answered the parked GET"
                );
                if hdr.cmmd == CA_PROTO_SERVER_DISCONN {
                    assert_eq!(hdr.cid, CID);
                    break 'frames;
                }
                offset += msg_len;
            }
            acc.drain(..offset);
        }

        drop(client);
        handle.abort();
    }

    #[cfg(tokio_backend)]
    fn read_notify_frame(sid: u32, ioid: u32) -> Vec<u8> {
        let mut get = CaHeader::new(CA_PROTO_READ_NOTIFY);
        get.data_type = epics_base_rs::types::DBR_DOUBLE;
        get.count = 1;
        get.cid = sid;
        get.available = ioid;
        get.to_bytes().to_vec()
    }

    /// A database holding one pending PV, `AR4:pending`, and one ready one,
    /// `AR4:val`; the pending PV is handed back to ready it.
    #[cfg(tokio_backend)]
    pub(super) async fn parked_read_db() -> (
        Arc<PvDatabase>,
        Arc<epics_base_rs::server::pv::ProcessVariable>,
    ) {
        let db = Arc::new(PvDatabase::new());
        db.add_simple_pv(
            epics_base_rs::server::pv::ProcessVariable::new("AR4:pending", EpicsValue::Double(1.0))
                .pending(),
        )
        .expect("add pv");
        db.add_pv("AR4:val", EpicsValue::Double(2.0))
            .await
            .expect("add pv");
        let Some(epics_base_rs::server::database::PvEntry::Simple(pending)) =
            db.find_entry("AR4:pending").await
        else {
            panic!("AR4:pending is a simple PV");
        };
        (db, pending)
    }

    /// Ready `pv` with [`ready_snapshot`], its held writes sent from the
    /// test's runtime.
    #[cfg(tokio_backend)]
    pub(super) fn ready(pv: &epics_base_rs::server::pv::ProcessVariable) {
        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("a runtime");
        pv.make_ready(ready_snapshot(), &reactor);
    }

    #[cfg(tokio_backend)]
    fn ready_snapshot() -> epics_base_rs::server::snapshot::Snapshot {
        epics_base_rs::server::snapshot::Snapshot::new(
            EpicsValue::Double(9.0),
            0,
            0,
            std::time::SystemTime::now(),
        )
    }

    /// Dispatch one frame as the async server does.
    #[cfg(tokio_backend)]
    async fn dispatch_async(
        state: &mut ClientState,
        db: &Arc<PvDatabase>,
        outbox: &Outbox,
        frame: Vec<u8>,
    ) -> CaResult<()> {
        let (hdr, hdr_size) =
            CaHeader::from_bytes_for_peer(&frame, state.client_minor_version()).unwrap();
        dispatch_message(
            &hdr,
            &frame[hdr_size..],
            state,
            db,
            outbox,
            "127.0.0.1:55305".parse().unwrap(),
            None,
            SubscriptionDelivery::AsyncSpawn(
                epics_base_rs::runtime::task::Reactor::current().expect("a runtime"),
            ),
        )
        .await
        .map(|_| ())
    }

    /// The ioids of every READ_NOTIFY reply queued so far.
    #[cfg(tokio_backend)]
    fn read_notify_ioids(drain: &mut crate::server::outbox::OutboxDrain) -> Vec<u32> {
        let mut ioids = Vec::new();
        while let Some(f) = drain.try_next() {
            if u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_READ_NOTIFY {
                ioids.push(u32::from_be_bytes([f[12], f[13], f[14], f[15]]));
            }
        }
        ioids
    }

    /// The frames of the next send that is due, one at a time.
    #[cfg(tokio_backend)]
    async fn next_sent(drain: &mut crate::server::outbox::OutboxDrain) -> Vec<Vec<u8>> {
        let sent = tokio::time::timeout(fact_budget::FACT_BUDGET, drain.next())
            .await
            .expect("a send is due")
            .expect("the circuit is up")
            .sent_bytes();
        frames_of(&sent)
    }

    #[cfg(tokio_backend)]
    fn frames_of(mut rest: &[u8]) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        while !rest.is_empty() {
            let (hdr, len) = CaHeader::from_bytes_extended(rest).expect("header");
            let (frame, after) = rest.split_at(len + hdr.actual_postsize());
            frames.push(frame.to_vec());
            rest = after;
        }
        frames
    }

    /// The ioids of the READ_NOTIFY replies in the next send that holds any.
    #[cfg(tokio_backend)]
    async fn next_read_notify_ioids(drain: &mut crate::server::outbox::OutboxDrain) -> Vec<u32> {
        loop {
            let ioids: Vec<u32> = next_sent(drain)
                .await
                .iter()
                .map(|frame| CaHeader::from_bytes_extended(frame).expect("header").0)
                .filter(|hdr| hdr.cmmd == CA_PROTO_READ_NOTIFY)
                .map(|hdr| hdr.available)
                .collect();
            if !ioids.is_empty() {
                return ioids;
            }
        }
    }

    /// A circuit with one channel on `AR4:pending`, whose sid is returned.
    #[cfg(tokio_backend)]
    async fn circuit_on_pending(
        db: &Arc<PvDatabase>,
    ) -> (ClientState, Outbox, crate::server::outbox::OutboxDrain, u32) {
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, drain) = crate::server::outbox::channel();
        for frame in [version_frame(), create_chan_frame(1, "AR4:pending")] {
            dispatch_async(&mut state, db, &outbox, frame)
                .await
                .expect("served");
        }
        let sid = *state.channels.keys().next().expect("the channel");
        (state, outbox, drain, sid)
    }

    /// PCAS `casAsyncReadIOI`: a GET that cannot answer now leaves the circuit
    /// serving. A second channel's GET is answered while the first waits, and
    /// the first is answered when its PV readies.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_parked_get_leaves_the_circuit_serving() {
        let (db, pending) = parked_read_db().await;
        let peer: SocketAddr = "127.0.0.1:55304".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let parked_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let live_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        client
            .write_all(&read_notify_frame(parked_sid, 1))
            .await
            .expect("read_notify");
        client
            .write_all(&read_notify_frame(live_sid, 2))
            .await
            .expect("read_notify");
        client.flush().await.expect("flush");
        let hdr = read_until_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.available, 2,
            "the second channel's GET is answered while the first waits"
        );

        ready(&pending);
        let hdr = read_until_cmmd(&mut client, CA_PROTO_READ_NOTIFY, Duration::from_secs(3)).await;
        assert_eq!(
            hdr.available, 1,
            "the parked GET is answered when its PV readies"
        );
        assert_eq!(hdr.cid, ECA_NORMAL, "with its value");

        drop(client);
        handle.abort();
    }

    /// Every frame header read until `until` of them carry a command in
    /// `want`.
    #[cfg(tokio_backend)]
    async fn read_headers_until<R: tokio::io::AsyncRead + Unpin>(
        client: &mut R,
        want: &[u16],
        until: usize,
    ) -> Vec<CaHeader> {
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 1024];
        let mut seen: Vec<CaHeader> = Vec::new();
        while seen.iter().filter(|h| want.contains(&h.cmmd)).count() < until {
            let n = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(n > 0, "server closed");
            acc.extend_from_slice(&buf[..n]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("header parses");
                let msg_len = hdr_size + hdr.actual_postsize();
                if offset + msg_len > acc.len() {
                    break;
                }
                seen.push(hdr);
                offset += msg_len;
            }
            acc.drain(..offset);
        }
        seen
    }

    /// A one-DBR_DOUBLE `cmmd` write to `sid`.
    #[cfg(tokio_backend)]
    fn put_frame(cmmd: u16, sid: u32, ioid: u32) -> Vec<u8> {
        let mut put = CaHeader::new(cmmd);
        put.data_type = epics_base_rs::types::DBR_DOUBLE;
        put.count = 1;
        put.cid = sid;
        put.available = ioid;
        put.postsize = 8;
        let mut frame = put.to_bytes().to_vec();
        frame.extend_from_slice(&5f64.to_be_bytes());
        frame
    }

    /// A write to a PV that is not ready waits for it off the circuit, and
    /// completes as ca-gateway posts it from `vcNew` (gateVc.cc:956,
    /// 984-1012): a put callback with its reply, a plain write that fails with
    /// PCAS `writeResponse`'s ECA_PUTFAIL error.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_write_to_a_pending_pv_waits_for_it_off_the_circuit() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pending) = parked_read_db().await;
        let sent = Arc::new(std::sync::Mutex::new(Vec::new()));
        pending.set_write_hook(Arc::new({
            let sent = sent.clone();
            move |_value, _ctx| {
                let sent = sent.clone();
                Box::pin(async move {
                    // A put callback completes; a plain write fails.
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            sent.lock().unwrap().push(done.is_some());
                            let done = done.ok_or(epics_base_rs::error::CaError::Disconnected)?;
                            done.succeed();
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55306".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let held_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let live_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        for frame in [
            put_frame(CA_PROTO_WRITE, held_sid, 0),
            put_frame(CA_PROTO_WRITE_NOTIFY, held_sid, 7),
            read_notify_frame(live_sid, 2),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");
        let early = read_headers_until(&mut client, &[CA_PROTO_READ_NOTIFY], 1).await;
        assert!(
            early
                .iter()
                .all(|h| h.cmmd != CA_PROTO_ERROR && h.cmmd != CA_PROTO_WRITE_NOTIFY),
            "both writes wait for the PV, and the other channel answers"
        );
        assert!(
            sent.lock().unwrap().is_empty(),
            "nothing sent while pending"
        );

        ready(&pending);
        let done = read_headers_until(&mut client, &[CA_PROTO_ERROR, CA_PROTO_WRITE_NOTIFY], 2)
            .await
            .into_iter()
            .filter(|h| h.cmmd == CA_PROTO_ERROR || h.cmmd == CA_PROTO_WRITE_NOTIFY)
            .map(|h| match h.cmmd {
                CA_PROTO_ERROR => (h.cmmd, h.cid, h.available),
                _ => (h.cmmd, h.available, h.cid),
            })
            .collect::<Vec<_>>();
        assert_eq!(
            done,
            [
                (CA_PROTO_ERROR, 1, ECA_PUTFAIL),
                (CA_PROTO_WRITE_NOTIFY, 7, ECA_NORMAL)
            ]
        );
        assert_eq!(
            *sent.lock().unwrap(),
            [false, true],
            "sent in arrival order"
        );

        drop(client);
        handle.abort();
    }

    /// With ca-gateway's `maxSimlWriteIO` (100) put callbacks in flight, the
    /// next write is postponed and the circuit serves nothing behind it until
    /// one ends; then the write goes, and the request after it is answered
    /// (gateVc.cc:1483, casStrmClient.cc:115-125).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_postponed_write_holds_the_circuit_until_the_pv_signals() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        pv.set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55307".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let write_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let read_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        for ioid in 1..=101 {
            client
                .write_all(&put_frame(CA_PROTO_WRITE_NOTIFY, write_sid, ioid))
                .await
                .expect("write_notify");
        }
        client
            .write_all(&read_notify_frame(read_sid, 500))
            .await
            .expect("read_notify");
        client.flush().await.expect("flush");
        let mut buf = [0u8; 64];
        assert!(
            tokio::time::timeout(Duration::from_millis(500), client.read(&mut buf))
                .await
                .is_err(),
            "nothing is answered behind the postponed write"
        );
        assert_eq!(open.lock().unwrap().len(), 100, "the 101st is not sent");

        let first = open.lock().unwrap().remove(0);
        first.succeed();
        let answered: Vec<_> = read_headers_until(
            &mut client,
            &[CA_PROTO_WRITE_NOTIFY, CA_PROTO_READ_NOTIFY],
            2,
        )
        .await
        .into_iter()
        .filter(|h| h.cmmd == CA_PROTO_WRITE_NOTIFY || h.cmmd == CA_PROTO_READ_NOTIFY)
        .map(|h| (h.cmmd, h.available))
        .collect();
        assert_eq!(
            answered,
            [(CA_PROTO_WRITE_NOTIFY, 1), (CA_PROTO_READ_NOTIFY, 500)]
        );
        assert_eq!(open.lock().unwrap().len(), 100, "the 101st went");

        drop(client);
        handle.abort();
    }

    /// A put callback the PV posts failed is answered ECA_PUTFAIL, then once
    /// with the status's text as an ECA_NOCONVERT exception, whether it fails
    /// sending or later (casStrmClient.cc:1213-1233).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_failed_put_callback_sends_its_status_text_once() {
        use epics_base_rs::error::DbStatus;
        use epics_base_rs::server::pv::WriteForward;
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        pv.set_write_hook(Arc::new({
            let open = open.clone();
            let calls = Arc::new(AtomicU32::new(0));
            move |_value, _ctx| {
                let (open, first) = (open.clone(), calls.fetch_add(1, Ordering::SeqCst) == 0);
                Box::pin(async move {
                    // The first is not sent; the rest stay in flight.
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            if first {
                                return Err(epics_base_rs::error::CaError::Disconnected);
                            }
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55309".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let write_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let read_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // (command, ioid or cid, status, diagnostic) of each answer, in order.
        async fn answers(
            client: &mut tokio::io::DuplexStream,
            n: usize,
        ) -> Vec<(u16, u32, u32, String)> {
            let mut got = Vec::new();
            while got.len() < n {
                let frame = next_frame(client).await.expect("answered");
                let (h, size) = CaHeader::from_bytes_extended(&frame).expect("header");
                let answer = match h.cmmd {
                    CA_PROTO_WRITE_NOTIFY => (h.cmmd, h.available, h.cid, String::new()),
                    CA_PROTO_READ_NOTIFY => (h.cmmd, h.available, 0, String::new()),
                    CA_PROTO_ERROR => {
                        let diag = &frame[size + CaHeader::SIZE..];
                        let end = diag.iter().position(|&b| b == 0).unwrap_or(diag.len());
                        let diag = String::from_utf8_lossy(&diag[..end]).into_owned();
                        (h.cmmd, h.cid, h.available, diag)
                    }
                    _ => continue,
                };
                got.push(answer);
            }
            got
        }

        for frame in [
            put_frame(CA_PROTO_WRITE_NOTIFY, write_sid, 1),
            put_frame(CA_PROTO_WRITE_NOTIFY, write_sid, 2),
            read_notify_frame(read_sid, 500),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");
        let unsent = String::from("Error (65535,65535)");
        assert_eq!(
            answers(&mut client, 3).await,
            [
                (CA_PROTO_WRITE_NOTIFY, 1, ECA_PUTFAIL, String::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, unsent),
                (CA_PROTO_READ_NOTIFY, 500, 0, String::new()),
            ]
        );

        let in_flight = open.lock().unwrap().pop().expect("in flight");
        in_flight.fail(DbStatus::CANCELED_ASYNC_IO);
        assert_eq!(
            answers(&mut client, 2).await,
            [
                (CA_PROTO_WRITE_NOTIFY, 2, ECA_PUTFAIL, String::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, "Error (523,7)".into()),
            ]
        );
        client
            .write_all(&read_notify_frame(read_sid, 501))
            .await
            .expect("read_notify");
        client.flush().await.expect("flush");
        assert_eq!(
            answers(&mut client, 1).await,
            [(CA_PROTO_READ_NOTIFY, 501, 0, String::new())],
            "one exception"
        );

        drop(client);
        handle.abort();
    }

    /// A plain write a simple PV fails is answered ECA_PUTFAIL with its
    /// status's text: at once when it cannot be sent, and, logged, when a
    /// held one fails later (casStrmClient.cc:1007-1028, 1112-1128).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_failed_plain_write_sends_its_status_text() {
        use epics_base_rs::server::pv::WriteForward;

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let mut errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let mut logged = || -> Vec<String> {
            errlog
                .lines()
                .iter()
                .filter(|l| l.contains("casStrmClient"))
                .cloned()
                .collect()
        };
        let (db, pending) = parked_read_db().await;
        pending.set_write_hook(Arc::new(|_value, _ctx| {
            Box::pin(async move {
                let forward: WriteForward = epics_base_rs::server::pv::forward_at_once(|_done| {
                    Err(epics_base_rs::error::CaError::Disconnected)
                });
                Ok(forward)
            })
        }));
        let peer: SocketAddr = "127.0.0.1:55310".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let live_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // (cid, status, diagnostic) of the next error.
        async fn error(client: &mut tokio::io::DuplexStream) -> (u32, u32, String) {
            loop {
                let frame = next_frame(client).await.expect("answered");
                let (h, size) = CaHeader::from_bytes_extended(&frame).expect("header");
                if h.cmmd != CA_PROTO_ERROR {
                    continue;
                }
                let diag = &frame[size + CaHeader::SIZE..];
                let end = diag.iter().position(|&b| b == 0).unwrap_or(diag.len());
                return (
                    h.cid,
                    h.available,
                    String::from_utf8_lossy(&diag[..end]).into(),
                );
            }
        }
        let unsent = (1, ECA_PUTFAIL, String::from("Error (65535,65535)"));

        for frame in [
            put_frame(CA_PROTO_WRITE, sid, 0),
            read_notify_frame(live_sid, 2),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");
        let early = read_headers_until(&mut client, &[CA_PROTO_READ_NOTIFY], 1).await;
        assert!(early.iter().all(|h| h.cmmd != CA_PROTO_ERROR), "held");
        ready(&pending);
        assert_eq!(error(&mut client).await, unsent, "held, then failed");
        assert_eq!(
            logged(),
            [" filename=\"../casStrmClient.cc\" line number=1119  write failed\n"]
        );

        client
            .write_all(&put_frame(CA_PROTO_WRITE, sid, 0))
            .await
            .expect("write");
        client.flush().await.expect("flush");
        assert_eq!(error(&mut client).await, unsent, "failed at once");
        assert_eq!(logged().len(), 1, "unlogged");

        drop(client);
        handle.abort();
    }

    /// Every frame up to and including the first `last`, as (cmmd, cid,
    /// available, body): an error's diagnostic text, any other frame's payload.
    #[cfg(tokio_backend)]
    async fn answers_until(
        client: &mut tokio::io::DuplexStream,
        last: u16,
    ) -> Vec<(u16, u32, u32, Vec<u8>)> {
        let mut seen = Vec::new();
        loop {
            let frame = next_frame(client).await.expect("answered");
            let (h, size) = CaHeader::from_bytes_extended(&frame).expect("header");
            let mut body = frame[size..].to_vec();
            if h.cmmd == CA_PROTO_ERROR {
                body.drain(..CaHeader::SIZE);
                body.truncate(body.iter().position(|&b| b == 0).unwrap_or(body.len()));
            }
            seen.push((h.cmmd, h.cid, h.available, body));
            if h.cmmd == last {
                return seen;
            }
        }
    }

    /// A simple PV's put of a buffer with a metadata header fails
    /// S_cas_badType before the PV sees it, and of a class name ca-gateway's
    /// S_casApp_noSupport: a plain write is answered by
    /// `writeActionSendFailureStatus`, a put callback by `writeNotifyResponse`
    /// (casStrmClient.cc:1007-1028, 1213-1233, 2419-2422; gateVc.cc:1446-1458).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_simple_pv_refuses_a_put_with_metadata_as_pcas() {
        use epics_base_rs::types::{DBR_CLASS_NAME, DBR_STS_DOUBLE, DBR_TIME_DOUBLE};
        let (db, _pending) = parked_read_db().await;
        let peer: SocketAddr = "127.0.0.1:55396".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let typed = |cmmd: u16, data_type: u16, ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = data_type;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 40;
            let mut frame = put.to_bytes().to_vec();
            frame.extend_from_slice(&[0; 40]);
            frame
        };
        for frame in [
            typed(CA_PROTO_WRITE, DBR_TIME_DOUBLE, 0),
            typed(CA_PROTO_WRITE_NOTIFY, DBR_STS_DOUBLE, 7),
            typed(CA_PROTO_WRITE, DBR_CLASS_NAME, 0),
            read_notify_frame(sid, 9),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");

        let bad_type = b"Error (521,14)".to_vec();
        assert_eq!(
            answers_until(&mut client, CA_PROTO_READ_NOTIFY).await,
            [
                (CA_PROTO_ERROR, 1, ECA_BADTYPE, bad_type.clone()),
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7, Vec::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, bad_type),
                (CA_PROTO_ERROR, 1, ECA_PUTFAIL, b"Error (523,4)".to_vec()),
                (
                    CA_PROTO_READ_NOTIFY,
                    ECA_NORMAL,
                    9,
                    2f64.to_be_bytes().to_vec()
                ),
            ]
        );

        drop(client);
        handle.abort();
    }

    /// A simple PV's write the access check refuses carries pcas's text, an
    /// alarm acknowledgement's too; a put callback is answered NOWTACCESS
    /// with no exception (casStrmClient.cc:1067-1077, 1157-1161).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_simple_pv_write_denied_carries_pcas_text() {
        use epics_base_rs::server::pv::AccessDecision;
        use epics_base_rs::types::{DBR_DOUBLE, DBR_PUT_ACKT};
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        pv.set_access_hook(Arc::new(|_user, _host| AccessDecision {
            read: true,
            write: false,
        }));
        let peer: SocketAddr = "127.0.0.1:55397".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let typed = |cmmd: u16, data_type: u16, ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = data_type;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 8;
            let mut frame = put.to_bytes().to_vec();
            frame.extend_from_slice(&[0; 8]);
            frame
        };
        for frame in [
            typed(CA_PROTO_WRITE, DBR_DOUBLE, 0),
            typed(CA_PROTO_WRITE, DBR_PUT_ACKT, 0),
            typed(CA_PROTO_WRITE_NOTIFY, DBR_DOUBLE, 7),
            read_notify_frame(sid, 9),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");

        let denied = b"write access denied".to_vec();
        assert_eq!(
            answers_until(&mut client, CA_PROTO_READ_NOTIFY).await,
            [
                (CA_PROTO_ERROR, 1, ECA_NOWTACCESS, denied.clone()),
                (CA_PROTO_ERROR, 1, ECA_NOWTACCESS, denied),
                (CA_PROTO_WRITE_NOTIFY, ECA_NOWTACCESS, 7, Vec::new()),
                (
                    CA_PROTO_READ_NOTIFY,
                    ECA_NORMAL,
                    9,
                    9f64.to_be_bytes().to_vec()
                ),
            ]
        );

        drop(client);
        handle.abort();
    }

    /// A put is stored in the type a simple PV was opened with. One that does
    /// not convert is answered S_cas_noConvert and one of more elements than
    /// the PV has ECA_BADCOUNT, both leaving the value (casStrmClient.cc:422-425,
    /// 1007-1028, 1213-1233).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_keeps_the_type_of_a_simple_pv() {
        use epics_base_rs::types::{DBR_DOUBLE, DBR_STRING};
        let (db, _pending) = parked_read_db().await;
        let peer: SocketAddr = "127.0.0.1:55398".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let text = |cmmd: u16, value: &[u8], ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = DBR_STRING;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 40;
            let mut frame = put.to_bytes().to_vec();
            frame.extend_from_slice(value);
            frame.resize(CaHeader::SIZE + 40, 0);
            frame
        };
        let mut two = CaHeader::new(CA_PROTO_WRITE);
        two.data_type = DBR_DOUBLE;
        two.count = 2;
        two.cid = sid;
        two.postsize = 16;
        let mut two = two.to_bytes().to_vec();
        two.extend_from_slice(&[0x40; 16]);
        for frame in [
            text(CA_PROTO_WRITE, b"3.5", 0),
            text(CA_PROTO_WRITE, b"abc", 0),
            text(CA_PROTO_WRITE_NOTIFY, b"abc", 7),
            two,
            read_notify_frame(sid, 9),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");

        let no_convert = b"Error (521,7)".to_vec();
        let mut answers = answers_until(&mut client, CA_PROTO_READ_NOTIFY).await;
        let bad_count = answers.remove(3);
        assert_eq!((bad_count.0, bad_count.2), (CA_PROTO_ERROR, ECA_BADCOUNT));
        assert_eq!(
            answers,
            [
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, no_convert.clone()),
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7, Vec::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, no_convert),
                (
                    CA_PROTO_READ_NOTIFY,
                    ECA_NORMAL,
                    9,
                    3.5f64.to_be_bytes().to_vec()
                ),
            ]
        );
        assert_eq!(db.get_pv("AR4:val").unwrap(), EpicsValue::Double(3.5));

        drop(client);
        handle.abort();
    }

    /// A simple PV whose write hook refuses is answered as pcas answers a
    /// `write()` that returns the status: a plain write with its text, a put
    /// callback with ECA_PUTFAIL and its text after (casStrmClient.cc:1007-1028,
    /// 1180-1187, 1213-1233).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_write_hook_refusal_is_answered_as_pcas() {
        use epics_base_rs::error::DbStatus;
        use epics_base_rs::server::pv::WriteForward;
        use epics_base_rs::types::DBR_DOUBLE;
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        pv.set_write_hook(Arc::new(|_value, _ctx| {
            Box::pin(async { Err::<WriteForward, _>(DbStatus::CAS_NO_WRITE) })
        }));
        let peer: SocketAddr = "127.0.0.1:55395".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let typed = |cmmd: u16, ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = DBR_DOUBLE;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 8;
            let mut frame = put.to_bytes().to_vec();
            frame.extend_from_slice(&2f64.to_be_bytes());
            frame
        };
        for frame in [
            typed(CA_PROTO_WRITE, 0),
            typed(CA_PROTO_WRITE_NOTIFY, 7),
            read_notify_frame(sid, 9),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");

        let no_write = b"Error (521,20)".to_vec();
        assert_eq!(
            answers_until(&mut client, CA_PROTO_READ_NOTIFY).await,
            [
                (CA_PROTO_ERROR, 1, ECA_PUTFAIL, no_write.clone()),
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7, Vec::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, no_write),
                (
                    CA_PROTO_READ_NOTIFY,
                    ECA_NORMAL,
                    9,
                    9f64.to_be_bytes().to_vec()
                ),
            ]
        );

        drop(client);
        handle.abort();
    }

    /// An alarm acknowledgement to a simple PV is a `write()` like any other,
    /// so one with no write hook gets pcas's own `casPV::write` status
    /// (casPV.cc:107-110), answered as every refused write is.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_alarm_ack_to_a_simple_pv_is_a_write() {
        use epics_base_rs::types::{DBR_PUT_ACKS, DBR_PUT_ACKT};
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        let peer: SocketAddr = "127.0.0.1:55391".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let typed = |cmmd: u16, data_type: u16, ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = data_type;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 8;
            let mut frame = put.to_bytes().to_vec();
            frame.extend_from_slice(&[0, 1, 0, 0, 0, 0, 0, 0]);
            frame
        };
        for frame in [
            typed(CA_PROTO_WRITE, DBR_PUT_ACKT, 0),
            typed(CA_PROTO_WRITE_NOTIFY, DBR_PUT_ACKS, 7),
            read_notify_frame(sid, 9),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");

        let no_support = b"Error (523,4)".to_vec();
        assert_eq!(
            answers_until(&mut client, CA_PROTO_READ_NOTIFY).await,
            [
                (CA_PROTO_ERROR, 1, ECA_PUTFAIL, no_support.clone()),
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7, Vec::new()),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT, no_support),
                (
                    CA_PROTO_READ_NOTIFY,
                    ECA_NORMAL,
                    9,
                    9f64.to_be_bytes().to_vec()
                ),
            ]
        );

        drop(client);
        handle.abort();
    }

    /// A client that sends on behind a postponed write is kept: the circuit
    /// stops reading once its buffer is full, as pcas does
    /// (`casStreamOS::recvCB`), and serves it all when the PV signals.
    ///
    /// It runs in a process of its own, started with the parameters that
    /// bound the buffer.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_client_sending_on_behind_a_postponed_write_is_kept() {
        use epics_base_rs::server::pv::WriteForward;
        if own_process::rerun_with_env(&[
            ("EPICS_CA_AUTO_ARRAY_BYTES", "NO"),
            ("EPICS_CA_MAX_ARRAY_BYTES", "4096"),
        ]) {
            return;
        }
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        pv.set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55308".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let write_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&create_chan_frame(2, "AR4:val"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let read_sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        for ioid in 1..=101 {
            client
                .write_all(&put_frame(CA_PROTO_WRITE_NOTIFY, write_sid, ioid))
                .await
                .expect("write_notify");
        }

        // More than the receive buffer and the pipe between them hold.
        let ceiling = crate::server::recv::RecvAccumulator::new().accumulation_ceiling();
        let reads = ((ceiling + 8192) / 16 + 64) as u32;
        let (mut rd, mut wr) = tokio::io::split(client);
        let writer = tokio::spawn(async move {
            for ioid in 0..reads {
                wr.write_all(&read_notify_frame(read_sid, ioid))
                    .await
                    .expect("read_notify");
            }
            wr.flush().await.expect("flush");
            wr
        });
        tokio::time::sleep(Duration::from_millis(500)).await;
        assert!(!writer.is_finished(), "the circuit stopped reading");
        assert!(!handle.is_finished(), "and kept the client");

        open.lock().unwrap().remove(0).succeed();
        let answered = read_headers_until(&mut rd, &[CA_PROTO_READ_NOTIFY], reads as usize)
            .await
            .iter()
            .filter(|h| h.cmmd == CA_PROTO_READ_NOTIFY)
            .count();
        assert_eq!(
            answered, reads as usize,
            "every request behind it is served"
        );
        let wr = writer.await.expect("writer");

        drop((rd, wr));
        handle.abort();
    }

    /// Every frame up to and including the first `last`, as (cmmd, cid,
    /// available).
    #[cfg(tokio_backend)]
    async fn frames_until(client: &mut tokio::io::DuplexStream, last: u16) -> Vec<(u16, u32, u32)> {
        let mut seen = Vec::new();
        loop {
            let frame = next_frame(client).await.expect("answered");
            let (h, _) = CaHeader::from_bytes_extended(&frame).expect("header");
            seen.push((h.cmmd, h.cid, h.available));
            if h.cmmd == last {
                return seen;
            }
        }
    }

    /// A held plain write that is sent is not answered: pcas `writeResponse`
    /// answers only a failure (casStrmClient.cc:1112-1128), so the put
    /// callback held behind it is the next frame.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_held_plain_write_that_is_sent_is_not_answered() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pending) = parked_read_db().await;
        pending.set_write_hook(Arc::new(|_value, _ctx| {
            Box::pin(async {
                let forward: WriteForward = epics_base_rs::server::pv::forward_at_once(|done| {
                    if let Some(done) = done {
                        done.succeed();
                    }
                    Ok(())
                });
                Ok(forward)
            })
        }));
        let peer: SocketAddr = "127.0.0.1:55397".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        let mut sids = Vec::new();
        for (cid, name) in [(1, "AR4:pending"), (2, "AR4:val")] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            client.flush().await.expect("flush");
            sids.push(read_create_chan_sid(&mut client, Duration::from_secs(3)).await);
        }
        let [sid, live_sid] = sids[..] else {
            unreachable!()
        };
        for frame in [
            put_frame(CA_PROTO_WRITE, sid, 0),
            put_frame(CA_PROTO_WRITE_NOTIFY, sid, 7),
            read_notify_frame(live_sid, 2),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");
        read_headers_until(&mut client, &[CA_PROTO_READ_NOTIFY], 1).await;
        ready(&pending);

        assert_eq!(
            frames_until(&mut client, CA_PROTO_WRITE_NOTIFY).await,
            [(CA_PROTO_WRITE_NOTIFY, ECA_NORMAL, 7)]
        );
        drop(client);
        handle.abort();
    }

    /// The writes a pending PV holds when it is destroyed are answered before
    /// its channel is retired: `~gateVcData` posts each
    /// `S_casApp_canceledAsyncIO` (gateVc.cc:426-433) ahead of `~casPV`'s
    /// channel destroy. Past `CA_PROTO_SERVER_DISCONN` libca would give the put
    /// callback ECA_DISCONN.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn held_writes_on_a_destroyed_pv_are_answered_before_it_retires() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pending) = parked_read_db().await;
        pending.set_write_hook(Arc::new(|_value, _ctx| {
            Box::pin(async {
                let forward: WriteForward = epics_base_rs::server::pv::forward_at_once(|done| {
                    if let Some(done) = done {
                        done.succeed();
                    }
                    Ok(())
                });
                Ok(forward)
            })
        }));
        let peer: SocketAddr = "127.0.0.1:55399".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        let mut sids = Vec::new();
        for (cid, name) in [(1, "AR4:pending"), (2, "AR4:val")] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            client.flush().await.expect("flush");
            sids.push(read_create_chan_sid(&mut client, Duration::from_secs(3)).await);
        }
        let [sid, live_sid] = sids[..] else {
            unreachable!()
        };
        for frame in [
            put_frame(CA_PROTO_WRITE, sid, 0),
            put_frame(CA_PROTO_WRITE_NOTIFY, sid, 7),
            read_notify_frame(live_sid, 2),
        ] {
            client.write_all(&frame).await.expect("request");
        }
        client.flush().await.expect("flush");
        // Both writes are held once the READ behind them is answered.
        read_headers_until(&mut client, &[CA_PROTO_READ_NOTIFY], 1).await;
        db.remove_simple_pv("AR4:pending").await.expect("was there");

        assert_eq!(
            frames_until(&mut client, CA_PROTO_SERVER_DISCONN).await,
            [
                (CA_PROTO_ERROR, 1, ECA_PUTFAIL),
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT),
                (CA_PROTO_SERVER_DISCONN, 1, 0),
            ]
        );
        drop(client);
        handle.abort();
    }

    /// A put callback in flight on a PV that is destroyed is answered
    /// canceled before its channel is retired, as `~gateVcData` posts its
    /// `pendWio` (gateVc.cc:430-433), not dropped unanswered.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_put_callback_in_flight_on_a_destroyed_pv_is_answered_before_it_retires() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pending) = parked_read_db().await;
        ready(&pending);
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        pending.set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55398".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        client
            .write_all(&put_frame(CA_PROTO_WRITE_NOTIFY, sid, 7))
            .await
            .expect("write_notify");
        client.flush().await.expect("flush");
        tokio::time::timeout(Duration::from_secs(3), async {
            while open.lock().unwrap().is_empty() {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("sent upstream");
        db.remove_simple_pv("AR4:pending").await.expect("was there");

        assert_eq!(
            frames_until(&mut client, CA_PROTO_SERVER_DISCONN).await,
            [
                (CA_PROTO_WRITE_NOTIFY, ECA_PUTFAIL, 7),
                (CA_PROTO_ERROR, 1, ECA_NOCONVERT),
                (CA_PROTO_SERVER_DISCONN, 1, 0),
            ]
        );
        drop(client);
        handle.abort();
    }

    /// A write postponed on a PV that is destroyed runs again only after its
    /// channel is retired, and is refused ECA_BADCHID: pcas sends the
    /// `channelDestroyEvent` queued with the canceled IO before
    /// `casStreamIOWakeup` re-runs it (casEventSys.cc:85-123). The destroy's
    /// wake-up is held back until the re-run is answered, so the broadcast
    /// arm cannot retire the channel first.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_write_postponed_on_a_destroyed_pv_runs_again_after_it_retires() {
        use epics_base_rs::server::pv::WriteForward;
        let (db, pending) = parked_read_db().await;
        ready(&pending);
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        pending.set_write_hook(Arc::new({
            let open = open.clone();
            move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    let forward: WriteForward =
                        epics_base_rs::server::pv::forward_at_once(move |done| {
                            open.lock().unwrap().extend(done);
                            Ok(())
                        });
                    Ok(forward)
                })
            }
        }));
        let peer: SocketAddr = "127.0.0.1:55311".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(1, "AR4:pending"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        for ioid in 1..=101 {
            client
                .write_all(&put_frame(CA_PROTO_WRITE_NOTIFY, sid, ioid))
                .await
                .expect("write_notify");
        }
        client.flush().await.expect("flush");
        let mut buf = [0u8; 64];
        assert!(
            tokio::time::timeout(Duration::from_millis(500), client.read(&mut buf))
                .await
                .is_err(),
            "the 101st is postponed"
        );
        assert_eq!(open.lock().unwrap().len(), 100);
        let (go, held) = std::sync::mpsc::channel::<()>();
        let remover = std::thread::spawn({
            let db = db.clone();
            move || {
                let _armed = epics_base_rs::server::database::destroy_signal_hook::arm(move || {
                    let _ = held.recv();
                });
                epics_base_rs::runtime::task::block_on_sync(db.remove_simple_pv("AR4:pending"))
                    .expect("no async runtime on this thread")
                    .expect("was there");
            }
        });

        let mut seen = Vec::new();
        loop {
            let frames = frames_until(&mut client, CA_PROTO_WRITE_NOTIFY).await;
            let rerun = frames.last().is_some_and(|&(.., ioid)| ioid == 101);
            seen.extend(frames);
            if rerun {
                break;
            }
        }
        assert!(
            !remover.is_finished(),
            "the re-run was answered while the destroy's wake-up was held back"
        );
        let retired = seen
            .iter()
            .position(|&(cmmd, ..)| cmmd == CA_PROTO_SERVER_DISCONN)
            .unwrap_or_else(|| panic!("the channel is retired before the re-run, got {seen:?}"));
        let canceled: Vec<_> = seen[..retired]
            .iter()
            .filter(|&&(cmmd, ..)| cmmd == CA_PROTO_WRITE_NOTIFY)
            .map(|&(_, status, ioid)| (status, ioid))
            .collect();
        assert_eq!(
            canceled,
            (1..=100)
                .map(|ioid| (ECA_PUTFAIL, ioid))
                .collect::<Vec<_>>(),
            "the put callbacks in flight, canceled, and not the postponed one"
        );
        assert_eq!(
            seen[retired..],
            [
                (CA_PROTO_SERVER_DISCONN, 1, 0),
                (CA_PROTO_WRITE_NOTIFY, ECA_BADCHID, 101)
            ]
        );
        go.send(()).expect("the hook waits");
        remover.join().expect("removed");
        drop(client);
        handle.abort();
    }

    /// A GET behind a parked one on its channel waits for it, even when it
    /// could answer at once: one channel's replies leave in request order.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_get_behind_a_parked_one_on_its_channel_answers_after_it() {
        let (db, pending) = parked_read_db().await;
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;

        // On this thread alone, so the first GET's sender has not run when
        // the second is served.
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 1))
            .await
            .expect("parked");
        ready(&pending);
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 2))
            .await
            .expect("served");
        assert_eq!(
            read_notify_ioids(&mut drain),
            Vec::<u32>::new(),
            "the second GET waits for the first"
        );

        let mut answered = Vec::new();
        while answered.len() < 2 {
            answered.extend(next_read_notify_ioids(&mut drain).await);
        }
        assert_eq!(answered, [1, 2]);
        assert!(!state.parked_reads.holds(sid), "the channel has none left");
    }

    /// A parked GET answers with what the PV holds when the reply is appended,
    /// not with what its fetch brought: a value set in between has already left
    /// as an update.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_parked_get_answers_with_the_value_set_after_its_fetch() {
        let (db, pending) = parked_read_db().await;
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 1))
            .await
            .expect("parked");
        ready(&pending);
        pending.set(EpicsValue::Double(10.0)).expect("set");

        let answer = loop {
            if let Some(answer) = next_sent(&mut drain)
                .await
                .into_iter()
                .find(|frame| u16::from_be_bytes([frame[0], frame[1]]) == CA_PROTO_READ_NOTIFY)
            {
                break answer;
            }
        };
        let value = answer.last_chunk::<8>().expect("a double");
        assert_eq!(f64::from_be_bytes(*value), 10.0);
    }

    /// Read access lost while a GET is parked: the GET is refused, so no value
    /// follows the notice that access is gone.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_parked_get_is_refused_once_read_access_is_lost() {
        let (db, pending) = parked_read_db().await;
        let granted = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let read = granted.clone();
        pending.set_access_hook(Arc::new(move |_, _| {
            epics_base_rs::server::pv::AccessDecision {
                read: read.load(Ordering::SeqCst),
                write: true,
            }
        }));
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 1))
            .await
            .expect("parked");
        while drain.try_next().is_some() {}

        granted.store(false, Ordering::SeqCst);
        reeval_access_rights(&mut state, &outbox);
        ready(&pending);
        let mut told = Vec::new();
        while told.len() < 2 {
            for frame in next_sent(&mut drain).await {
                let (hdr, len) = CaHeader::from_bytes_extended(&frame).expect("header");
                told.push((
                    hdr.cmmd,
                    hdr.cid,
                    frame[len..].iter().all(|&byte| byte == 0),
                ));
            }
        }
        assert_eq!(
            told,
            [
                (CA_PROTO_ACCESS_RIGHTS, 1, true),
                (CA_PROTO_READ_NOTIFY, ECA_NORDACCESS, true)
            ]
        );
    }

    /// A PV that follows a source: it keeps each refresh it is asked for, and
    /// takes every put.
    #[cfg(tokio_backend)]
    async fn followed_db() -> (
        Arc<PvDatabase>,
        Arc<epics_base_rs::server::pv::ProcessVariable>,
        Arc<parking_lot::Mutex<Vec<epics_base_rs::server::pv::ReadDone>>>,
    ) {
        use epics_base_rs::server::pv::forward_at_once;
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        pv.set_write_hook(Arc::new(|_, _| {
            Box::pin(async { Ok(forward_at_once(|_| Ok(()))) })
        }));
        let owed = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let asked = owed.clone();
        pv.set_read_refresh(Arc::new(move |_, done| {
            asked.lock().push(done);
            Box::pin(std::future::ready(()))
        }));
        (db, pv, owed)
    }

    /// Read access lost while a GET behind the client's own put is out: the
    /// GET is refused, whether its refresh has a value or fails.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_get_behind_the_client_s_put_is_refused_once_read_access_is_lost() {
        for fetched in [Some(ready_snapshot()), None] {
            let (db, pv, owed) = followed_db().await;
            let granted = Arc::new(std::sync::atomic::AtomicBool::new(true));
            let read = granted.clone();
            pv.set_access_hook(Arc::new(move |_, _| {
                epics_base_rs::server::pv::AccessDecision {
                    read: read.load(Ordering::SeqCst),
                    write: true,
                }
            }));
            let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
            for frame in [put_frame(CA_PROTO_WRITE, sid, 0), read_notify_frame(sid, 1)] {
                dispatch_async(&mut state, &db, &outbox, frame)
                    .await
                    .expect("served");
            }
            let done = owed.lock().pop().expect("a refresh is out");
            while drain.try_next().is_some() {}

            granted.store(false, Ordering::SeqCst);
            reeval_access_rights(&mut state, &outbox);
            match fetched {
                Some(snapshot) => done.answer(Ok(snapshot)),
                None => drop(done),
            }
            let mut told = Vec::new();
            while told.len() < 2 {
                for frame in next_sent(&mut drain).await {
                    let (hdr, len) = CaHeader::from_bytes_extended(&frame).expect("header");
                    let zeroed = frame[len..].iter().all(|&byte| byte == 0);
                    told.push((hdr.cmmd, hdr.cid, zeroed));
                }
            }
            assert_eq!(
                told,
                [
                    (CA_PROTO_ACCESS_RIGHTS, 1, true),
                    (CA_PROTO_READ_NOTIFY, ECA_NORDACCESS, true)
                ]
            );
        }
    }

    /// The circuit keeps a put until a GET has shown it, through whichever of
    /// the client's channels.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_put_of_the_client_is_kept_until_it_is_shown() {
        let (db, _pv, owed) = followed_db().await;
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        let kept = |state: &ClientState| {
            let own_writes = state.own_writes.0.get();
            own_writes.map(|own_writes| own_writes.lock().len())
        };
        assert_eq!(kept(&state), None, "a circuit that put nothing");
        for frame in [put_frame(CA_PROTO_WRITE, sid, 0), read_notify_frame(sid, 1)] {
            dispatch_async(&mut state, &db, &outbox, frame)
                .await
                .expect("served");
        }
        assert_eq!(kept(&state), Some(1));
        let done = owed.lock().pop().expect("a refresh is out");
        done.answer(Ok(ready_snapshot()));
        assert_eq!(next_read_notify_ioids(&mut drain).await, [1]);
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 2))
            .await
            .expect("served");
        assert_eq!(kept(&state), Some(0));
        assert!(owed.lock().is_empty(), "the stored value answers");

        dispatch_async(
            &mut state,
            &db,
            &outbox,
            create_chan_frame(2, "AR4:pending"),
        )
        .await
        .expect("served");
        let mut sids = state.channels.keys().copied();
        let other = sids.find(|other| *other != sid).expect("the second");
        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        (clear.cid, clear.available) = (sid, 1);
        for frame in [
            put_frame(CA_PROTO_WRITE, sid, 0),
            clear.to_bytes().to_vec(),
            read_notify_frame(other, 3),
        ] {
            dispatch_async(&mut state, &db, &outbox, frame)
                .await
                .expect("served");
        }
        assert_eq!(owed.lock().len(), 1, "a refresh is out");
    }

    /// What the circuit keeps of the puts is bounded by the PVs there are.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_put_to_a_pv_that_is_gone_is_let_go() {
        use epics_base_rs::server::database::channel_io::{LongStringMode, put};
        use epics_base_rs::server::pv::WriteContext;
        let own_writes = super::OwnWrites::default();
        for _ in 0..100 {
            let (db, pv, _owed) = followed_db().await;
            let target = ChannelTarget::SimplePv(pv.clone());
            let (plain, value) = (LongStringMode::Plain, EpicsValue::Double(5.0));
            let put = put(&db, &target, plain, value, false, WriteContext::default);
            assert!(put.await.is_ok());
            own_writes.mark(&pv);
            assert!(own_writes.awaited(&target));
        }
        let own_writes = own_writes.0.get().expect("its puts").lock();
        assert!(own_writes.len() < 10, "{} are kept", own_writes.len());
    }

    /// A GET of a field with no value is refused in the frame its command is
    /// answered in, so a client that sent the deprecated READ hears of it too.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_get_with_no_value_is_refused_whichever_command_asked() {
        let (db, _pending) = parked_read_db().await;
        let (state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        while drain.try_next().is_some() {}

        let refused = |cmmd, drain: &mut crate::server::outbox::OutboxDrain| {
            let mut hdr = CaHeader::new(cmmd);
            hdr.data_type = epics_base_rs::types::DBR_DOUBLE;
            hdr.count = 1;
            hdr.cid = sid;
            hdr.available = 7;
            let read = ReadRequest { hdr, count: 1 };
            let chan = state.channels[&sid].read_channel();
            outbox
                .with_send_lock(|sink| {
                    answer_read(
                        sink,
                        sink.pool(),
                        &read,
                        chan,
                        Ok(None),
                        state.client_minor_version(),
                    )
                })
                .expect("answered");
            let frame = drain.try_next().expect("a refusal").to_vec();
            assert!(drain.try_next().is_none(), "one frame");
            frame
        };
        let notify = refused(CA_PROTO_READ_NOTIFY, &mut drain);
        let (hdr, _) = CaHeader::from_bytes_extended(&notify).expect("header");
        assert_eq!(
            (hdr.cmmd, hdr.cid, hdr.available),
            (CA_PROTO_READ_NOTIFY, ECA_BADCHID, 7)
        );
        let read = refused(CA_PROTO_READ, &mut drain);
        let (hdr, len) = CaHeader::from_bytes_extended(&read).expect("header");
        assert_eq!((hdr.cmmd, hdr.available), (CA_PROTO_ERROR, ECA_BADCHID));
        let (echoed, _) = CaHeader::from_bytes_extended(&read[len..]).expect("the request");
        assert_eq!((echoed.cmmd, echoed.available), (CA_PROTO_READ, 7));
    }

    /// The settle rules alone: a read that settles ahead of an earlier one on
    /// its channel is held until that one settles, and one whose channel was
    /// freed is dropped.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_read_settled_out_of_order_waits_for_the_earlier_one() {
        let (db, _pending) = parked_read_db().await;
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        for ioid in [1, 2] {
            dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, ioid))
                .await
                .expect("parked");
        }
        let settle = |token| {
            state
                .parked_reads
                .parked
                .settle(sid, token, Ok(Some(ready_snapshot())))
        };
        settle(1);
        assert_eq!(
            read_notify_ioids(&mut drain),
            Vec::<u32>::new(),
            "the second waits for the first"
        );
        settle(0);
        assert_eq!(read_notify_ioids(&mut drain), [1, 2]);
        assert!(!state.parked_reads.holds(sid));

        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 3))
            .await
            .expect("parked");
        state.parked_reads.free_channel(sid);
        state
            .parked_reads
            .parked
            .settle(sid, 2, Ok(Some(ready_snapshot())));
        assert_eq!(read_notify_ioids(&mut drain), Vec::<u32>::new());
    }

    /// An answer may wait for the send buffer as long as another producer reads
    /// a held record. The client's next request is served meanwhile, and its
    /// reply comes behind that answer.
    #[cfg(tokio_backend)]
    #[test]
    fn an_answer_waiting_for_the_send_buffer_holds_up_no_request() {
        let one = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let (db, _pending) = one.block_on(parked_read_db());
        let (mut state, outbox, mut drain, sid) = one.block_on(circuit_on_pending(&db));
        one.block_on(dispatch_async(
            &mut state,
            &db,
            &outbox,
            read_notify_frame(sid, 1),
        ))
        .expect("parked");
        let parked = state.parked_reads.parked.clone();

        let held = outbox.hold_send_buffer();
        let asked = outbox.asked_for_send_buffer();
        let answering = one.spawn({
            let parked = parked.clone();
            async move { parked.settle(sid, 0, Ok(Some(ready_snapshot()))) }
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while outbox.asked_for_send_buffer() == asked {
            assert!(
                std::time::Instant::now() < deadline,
                "the answer asks for the send buffer"
            );
            std::thread::yield_now();
        }
        let (served, next) = std::sync::mpsc::channel();
        one.spawn({
            let outbox = outbox.clone();
            async move {
                dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 2))
                    .await
                    .expect("parked");
                served.send(state).unwrap();
            }
        });
        let next = next.recv_timeout(fact_budget::FACT_BUDGET);
        let waited = !answering.is_finished();
        drop(held);
        let state = next.expect("the next request was served while the answer waited");
        assert!(waited);
        one.block_on(answering).unwrap();
        assert!(state.parked_reads.holds(sid), "the second get is parked");
        parked.settle(sid, 1, Ok(Some(ready_snapshot())));
        assert_eq!(read_notify_ioids(&mut drain), [1, 2]);
    }

    /// A circuit's answers, the clear of one of its channels and its end meet at
    /// the send buffer in whatever order: all three come to an end, and a
    /// channel's answers leave in request order, none behind the clear's reply.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn answers_a_clear_and_a_hang_up_meet_on_one_circuit() {
        const ROUNDS: usize = 300;
        let (db, _pending) = parked_read_db().await;
        for _ in 0..ROUNDS {
            let (mut state, outbox, mut drain, cleared) = circuit_on_pending(&db).await;
            dispatch_async(
                &mut state,
                &db,
                &outbox,
                create_chan_frame(2, "AR4:pending"),
            )
            .await
            .expect("served");
            let other = *state
                .channels
                .keys()
                .find(|sid| **sid != cleared)
                .expect("the second channel");
            let gets = [(cleared, 1), (other, 2), (cleared, 3)];
            for (sid, ioid) in gets {
                dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, ioid))
                    .await
                    .expect("parked");
            }
            while drain.try_next().is_some() {}
            let parked = state.parked_reads.parked.clone();

            let start = Arc::new(std::sync::Barrier::new(4));
            let (ends, ended) = std::sync::mpsc::channel();
            let beside = |run: Box<dyn FnOnce() + Send>| {
                let (start, ends) = (start.clone(), ends.clone());
                std::thread::spawn(move || {
                    start.wait();
                    run();
                    let _ = ends.send(());
                });
            };
            let held = outbox.hold_send_buffer();
            beside(Box::new({
                let parked = parked.clone();
                move || {
                    for ((sid, _), token) in gets.into_iter().zip(0..) {
                        parked.settle(sid, token, Ok(Some(ready_snapshot())));
                    }
                }
            }));
            beside(Box::new({
                let (db, outbox) = (db.clone(), outbox.clone());
                let runtime = tokio::runtime::Handle::current();
                move || {
                    let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
                    clear.cid = cleared;
                    clear.available = 1;
                    let clear = clear.to_bytes().to_vec();
                    runtime
                        .block_on(dispatch_async(&mut state, &db, &outbox, clear))
                        .expect("cleared");
                }
            }));
            beside(Box::new({
                let outbox = outbox.clone();
                move || outbox.end()
            }));
            start.wait();
            drop(held);
            for _ in 0..3 {
                ended
                    .recv_timeout(fact_budget::FACT_BUDGET)
                    .expect("the answers, the clear and the hang-up all end");
            }

            assert!(parked.channels.lock().is_empty());
            let told: Vec<(u16, u32)> = frames_of(&drain.take().sent_bytes())
                .iter()
                .map(|frame| CaHeader::from_bytes_extended(frame).expect("header").0)
                .map(|hdr| (hdr.cmmd, hdr.available))
                .collect();
            let of_other = |(cmd, ioid): &(u16, u32)| *cmd == CA_PROTO_READ_NOTIFY && *ioid == 2;
            assert!(told.iter().filter(|frame| of_other(frame)).count() <= 1);
            let mut of_cleared: Vec<_> = told.iter().filter(|frame| !of_other(frame)).collect();
            of_cleared.pop_if(|(cmd, _)| *cmd == CA_PROTO_CLEAR_CHANNEL);
            let answers = [(CA_PROTO_READ_NOTIFY, 1), (CA_PROTO_READ_NOTIFY, 3)];
            assert!(
                of_cleared.len() <= 2 && of_cleared.iter().zip(&answers).all(|(a, b)| *a == b),
                "{told:?}"
            );
        }
    }

    /// PCAS `destroyAllIO`: clearing a channel stops its parked GET, which is
    /// never answered. On one thread, so the fetch cannot be mid-poll when
    /// the clear aborts it.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn clearing_a_channel_drops_its_parked_get() {
        let (db, pending) = parked_read_db().await;
        let held = Arc::strong_count(&pending);
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;

        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 1))
            .await
            .expect("parked");
        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = sid;
        clear.available = 1;
        dispatch_async(&mut state, &db, &outbox, clear.to_bytes().to_vec())
            .await
            .expect("cleared");
        assert!(
            !state.parked_reads.holds(sid),
            "the channel's reads went with it"
        );
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while Arc::strong_count(&pending) > held {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("the cleared channel's read lets go of its PV");
        ready(&pending);
        assert_eq!(read_notify_ioids(&mut drain), Vec::<u32>::new());
    }

    /// A GET its PV still holds goes with its channel, and is not sent for
    /// nobody once the PV can.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn clearing_a_channel_takes_back_the_get_its_pv_holds() {
        let (db, pending) = parked_read_db().await;
        let sent = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let sending = sent.clone();
        pending.set_read_forward(Arc::new(move |_, done| {
            let sending = sending.clone();
            Box::pin(async move {
                sending.fetch_add(1, Ordering::SeqCst);
                done.answer(Ok(ready_snapshot()));
            })
        }));
        let (mut left, left_outbox, _left_drain, left_sid) = circuit_on_pending(&db).await;
        dispatch_async(&mut left, &db, &left_outbox, read_notify_frame(left_sid, 1))
            .await
            .expect("parked");
        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = left_sid;
        clear.available = 1;
        dispatch_async(&mut left, &db, &left_outbox, clear.to_bytes().to_vec())
            .await
            .expect("cleared");

        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 2))
            .await
            .expect("parked");
        ready(&pending);
        assert_eq!(next_read_notify_ioids(&mut drain).await, [2]);
        assert_eq!(sent.load(Ordering::SeqCst), 1);
    }

    /// The places its reads left.
    #[cfg(tokio_backend)]
    #[derive(Default)]
    pub(super) struct Line(pub(super) parking_lot::Mutex<Vec<u64>>);

    #[cfg(tokio_backend)]
    impl epics_base_rs::server::pv::ReadLine for Line {
        fn leave(&self, place: u64) {
            self.0.lock().push(place);
        }
    }

    /// The reads of `pv` that are sent, none answered.
    #[cfg(tokio_backend)]
    pub(super) fn sent_reads(
        pv: &epics_base_rs::server::pv::ProcessVariable,
    ) -> Arc<parking_lot::Mutex<Vec<epics_base_rs::server::pv::ReadDone>>> {
        let sent = Arc::new(parking_lot::Mutex::new(Vec::new()));
        let reads = sent.clone();
        pv.set_read_forward(Arc::new(move |_, done| {
            reads.lock().push(done);
            Box::pin(std::future::ready(()))
        }));
        sent
    }

    #[cfg(tokio_backend)]
    async fn until(what: &str, holds: impl Fn() -> bool) {
        tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while !holds() {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{what}"))
    }

    /// However a channel ends, its GET leaves the line it waits in upstream,
    /// and one still on its way there has no line to wait in once it comes.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_get_upstream_ends_with_its_channel() {
        #[derive(Clone, Copy, Debug)]
        enum End {
            Clear,
            HangUp,
            PvRemoved,
        }

        for end in [End::Clear, End::HangUp, End::PvRemoved] {
            let (db, pv) = parked_read_db().await;
            ready(&pv);
            let sent = sent_reads(&pv);
            let peer: SocketAddr = "127.0.0.1:55309".parse().unwrap();
            let (mut client, _conn_rx, _acf_tx, circuit) = spawn_server(db.clone(), peer);
            let opening = [version_frame(), create_chan_frame(1, "AR4:pending")].concat();
            client.write_all(&opening).await.expect("sent");
            let sid = read_create_chan_sid(&mut client, fact_budget::FACT_BUDGET).await;
            let gets = [read_notify_frame(sid, 1), read_notify_frame(sid, 2)].concat();
            client.write_all(&gets).await.expect("sent");
            until("both are sent", || sent.lock().len() == 2).await;
            let line = Arc::new(Line::default());
            let waits = |get: usize| sent.lock()[get].waits_in(&line, get as u64);
            assert!(waits(0));

            let mut client = Some(client);
            match end {
                End::Clear => {
                    let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
                    clear.cid = sid;
                    clear.available = 1;
                    let client = client.as_mut().expect("it stays");
                    client.write_all(&clear.to_bytes()).await.expect("sent");
                }
                End::HangUp => drop(client.take()),
                End::PvRemoved => {
                    assert!(db.remove_simple_pv("AR4:pending").await.is_some());
                }
            }
            let left = format!("{end:?}: the get leaves its line");
            until(&left, || *line.0.lock() == [0]).await;
            let ended = format!("{end:?}: the get on its way ends");
            until(&ended, || !waits(1)).await;
            drop(client);
            let _ = circuit.await;
        }
    }

    /// C's `delete vc` drops the reads it finds waiting (gatePv.cc:599). The
    /// PV is removed under the registration gate, which a thread may take
    /// inside a record's lock, so nothing there may ask for the send lock.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn removing_a_pv_asks_no_client_s_send_lock_for_its_parked_get() {
        let (db, pending) = parked_read_db().await;
        pending.set_read_forward(Arc::new(|_, _| unreachable!("the PV never readies")));
        let (mut state, outbox, mut drain, sid) = circuit_on_pending(&db).await;
        dispatch_async(&mut state, &db, &outbox, read_notify_frame(sid, 1))
            .await
            .expect("parked");
        assert!(state.parked_reads.holds(sid));

        let asked = outbox.asked_for_send_buffer();
        assert!(db.remove_simple_pv("AR4:pending").await.is_some());
        assert_eq!(outbox.asked_for_send_buffer(), asked);
        assert_eq!(read_notify_ioids(&mut drain), Vec::<u32>::new());
    }

    /// The same rule for a record-backed channel: one uniform sweep, not a
    /// simple-PV special case.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn destroying_a_record_sends_server_disconn_for_its_cid() {
        use epics_base_rs::server::records::stringin::StringinRecord;

        const CID: u32 = 0x0BAD_BEEF;
        let db = Arc::new(PvDatabase::new());
        db.add_record("BR3:rec", Box::new(StringinRecord::new("hello")))
            .await
            .expect("add record");
        let peer: SocketAddr = "127.0.0.1:55302".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(CID, "BR3:rec"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let _sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        assert!(db.remove_record("BR3:rec").await, "record was registered");

        let hdr =
            read_until_cmmd(&mut client, CA_PROTO_SERVER_DISCONN, Duration::from_secs(3)).await;
        assert_eq!(hdr.cid, CID);

        drop(client);
        handle.abort();
    }

    /// C `claim_ciu_action` takes each sid from `bucketID++`
    /// (`camessage.c:997-1011`), so a retired channel's sid does not come
    /// back for the next channel, and a request already in flight when
    /// `CA_PROTO_SERVER_DISCONN` left cannot land on it.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_retired_sid_is_not_handed_to_the_next_channel() {
        const GONE: u32 = 0x2222_2222;
        const NEXT: u32 = 0x3333_3333;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BR3:gone", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        db.add_pv("BR3:next", EpicsValue::Double(2.0))
            .await
            .expect("add pv");
        let peer: SocketAddr = "127.0.0.1:55304".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(GONE, "BR3:gone"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let retired = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        db.remove_simple_pv("BR3:gone").await.expect("was there");
        read_until_cmmd(&mut client, CA_PROTO_SERVER_DISCONN, Duration::from_secs(3)).await;

        client
            .write_all(&create_chan_frame(NEXT, "BR3:next"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let next = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        assert_ne!(next, retired, "the retired sid names the next channel");

        drop(client);
        handle.abort();
    }

    /// A channel on a PV that was NOT destroyed survives the sweep — the
    /// wake-up carries no name, so the sweep has to be the thing that
    /// discriminates, and it must discriminate by target identity.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_untouched_channel_survives_a_neighbours_destruction() {
        const KEEP: u32 = 0x1111_1111;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BR3:gone", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        db.add_pv("BR3:keep", EpicsValue::Double(2.0))
            .await
            .expect("add pv");
        let peer: SocketAddr = "127.0.0.1:55303".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);

        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(KEEP, "BR3:keep"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        db.remove_simple_pv("BR3:gone").await.expect("was there");

        // The surviving channel still serves: an EVENT_ADD on it answers with a
        // monitor event, which a retired channel could not do.
        client
            .write_all(&event_add_frame(sid, 9))
            .await
            .expect("event_add");
        client.flush().await.expect("flush");
        let hdr = read_until_cmmd(&mut client, CA_PROTO_EVENT_ADD, Duration::from_secs(3)).await;
        assert_eq!(hdr.available, 9, "the surviving channel's monitor answers");

        drop(client);
        handle.abort();
    }

    /// A stream that ends after its channel was retired stages nothing: the
    /// sweep retired the channel, once.
    ///
    /// A client can see an EVENT_ADD's initial snapshot, destroy the PV, and
    /// have the stream's end reach the event thread after the retirement. A
    /// second `CA_PROTO_SERVER_DISCONN` for one cid makes libca re-run
    /// `cac::disconnectChannel` on a channel already moved to its search
    /// list. Forced here by ending the streams only once the first frame is
    /// out.
    #[test]
    fn a_stream_ended_after_retirement_does_not_retire_the_channel_again() {
        use epics_base_rs::runtime::task::block_on_sync;
        use epics_base_rs::server::event_queue::EventUser;
        use epics_base_rs::server::recgbl::EventMask;
        use epics_base_rs::types::DbFieldType;
        use std::task::{Context, Waker};

        const CID: u32 = 0x0BAD_1A7E;
        let db = Arc::new(PvDatabase::new());
        block_on_sync(db.add_pv("BR3:LATEEND", EpicsValue::Double(1.0)))
            .unwrap()
            .expect("add_pv");
        let pv = db.find_pv("BR3:LATEEND").expect("just added");

        let user = Arc::new(EventUser::new());
        let mask = (EventMask::VALUE | EventMask::LOG).bits();
        // Held as the channel would hold them.
        let _readers: Vec<_> = [1u32, 2]
            .into_iter()
            .map(|sub_id| {
                pv.add_subscriber_on(
                    &user,
                    sub_id,
                    DbFieldType::Double,
                    mask,
                    epics_base_rs::server::event_queue::no_context(),
                )
                .expect("under the per-PV cap")
            })
            .collect();
        let destroyed = DestroyedCids::default();
        destroyed.destroy(CID);

        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
        let (frame_tx, mut frame_rx) = tokio::sync::mpsc::unbounded_channel::<Vec<u8>>();
        struct Frames(tokio::sync::mpsc::UnboundedSender<Vec<u8>>);
        impl EventSink for Frames {
            fn stage(&mut self, bytes: PooledFrame) {
                let _ = self.0.send(bytes.to_vec());
            }
            fn send(&mut self) {}
        }
        let mut task = std::pin::pin!(run_event_task(
            user.clone(),
            ctl_rx,
            destroyed,
            Frames(frame_tx),
            crate::server::tcp::CircuitMinor::new(crate::protocol::CA_MINOR_VERSION),
        ));
        let mut cx = Context::from_waker(Waker::noop());

        assert!(task.as_mut().poll(&mut cx).is_pending());
        let first = frame_rx.try_recv().expect("the sweep retires the channel");
        assert_eq!(
            u16::from_be_bytes([first[0], first[1]]),
            CA_PROTO_SERVER_DISCONN
        );

        block_on_sync(db.remove_simple_pv("BR3:LATEEND"))
            .unwrap()
            .expect("was registered");
        assert!(task.as_mut().poll(&mut cx).is_pending());
        drop(ctl_tx);
        assert!(task.as_mut().poll(&mut cx).is_ready());

        let mut extra: Vec<Vec<u8>> = Vec::new();
        while let Ok(frame) = frame_rx.try_recv() {
            extra.push(frame);
        }
        assert!(
            extra.is_empty(),
            "a channel is retired once, whenever its streams end: {extra:?}"
        );
    }

    /// What an [`EventSink`] was asked to do, by frame command.
    #[derive(Debug, PartialEq)]
    enum Op {
        Stage(u16),
        Send,
    }

    struct Record(tokio::sync::mpsc::UnboundedSender<Op>);

    impl EventSink for Record {
        fn stage(&mut self, bytes: PooledFrame) {
            let _ = self
                .0
                .send(Op::Stage(u16::from_be_bytes([bytes[0], bytes[1]])));
        }
        fn send(&mut self) {
            let _ = self.0.send(Op::Send);
        }
    }

    /// C `read_reply` sends only once `eventsRemaining` is 0
    /// (`camessage.c:588-589`): frames that are ready together are staged
    /// together and go out in ONE send, made when the event thread is about
    /// to wait. `k` channels one sweep retires are `k` ready frames; the
    /// boundary is one frame against several.
    // RTEMS-EXEC-MODEL-ALLOW(1): drives `run_event_task` on the test runtime
    // with a recording sink, no socket.
    #[tokio::test]
    async fn ready_frames_are_staged_and_sent_once_before_the_event_thread_waits() {
        use epics_base_rs::server::event_queue::EventUser;
        use epics_base_rs::server::recgbl::EventMask;
        use epics_base_rs::types::DbFieldType;

        for k in [1u32, 3] {
            let db = Arc::new(PvDatabase::new());
            let user = Arc::new(EventUser::new());
            let mask = (EventMask::VALUE | EventMask::LOG).bits();
            let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
            let destroyed = DestroyedCids::default();
            // Held as their channels would hold them.
            let mut readers = Vec::new();
            for cid in 0..k {
                let name = format!("BATCH:{k}:{cid}");
                db.add_pv(&name, EpicsValue::Double(1.0))
                    .await
                    .expect("add_pv");
                let pv = db.find_pv(&name).expect("just added");
                readers.push(
                    pv.add_subscriber_on(
                        &user,
                        cid + 1,
                        DbFieldType::Double,
                        mask,
                        epics_base_rs::server::event_queue::no_context(),
                    )
                    .expect("under the per-PV cap"),
                );
                db.remove_simple_pv(&name).await.expect("was registered");
                destroyed.destroy(cid);
            }

            let (op_tx, mut op_rx) = tokio::sync::mpsc::unbounded_channel();
            let task = tokio::spawn(run_event_task(
                user.clone(),
                ctl_rx,
                destroyed,
                Record(op_tx),
                crate::server::tcp::CircuitMinor::new(crate::protocol::CA_MINOR_VERSION),
            ));
            let mut ops = Vec::new();
            loop {
                let op = tokio::time::timeout(Duration::from_secs(5), op_rx.recv())
                    .await
                    .expect("the event thread sends before it waits")
                    .expect("the event thread holds the sink");
                let sent = op == Op::Send;
                ops.push(op);
                if sent {
                    break;
                }
            }
            let mut want: Vec<Op> = (0..k).map(|_| Op::Stage(CA_PROTO_SERVER_DISCONN)).collect();
            want.push(Op::Send);
            assert_eq!(ops, want, "{k} ready frames: staged, then one send");

            drop(ctl_tx);
            task.await.expect("event task ends when the sender drops");
        }
    }

    /// A frame staged just before the control sender drops still reaches
    /// the wire: the task ends without ever waiting, so only its exit path
    /// can send it.
    // RTEMS-EXEC-MODEL-ALLOW(1): drives `run_event_task` on the test runtime
    // with a recording sink, no socket.
    #[tokio::test]
    async fn r3_probe_staged_frames_reach_the_wire_when_the_control_sender_drops() {
        use epics_base_rs::server::event_queue::EventUser;

        // The reply and the sender's drop are both pending before the task
        // first runs, so it stages the reply and then sees `None`.
        let events = Arc::new(EventUser::new());
        events.post_reply(super::server_disconn_frame(7), None);
        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel::<EventTaskControl>();
        drop(ctl_tx);

        let (op_tx, mut op_rx) = tokio::sync::mpsc::unbounded_channel();
        run_event_task(
            events,
            ctl_rx,
            DestroyedCids::default(),
            Record(op_tx),
            crate::server::tcp::CircuitMinor::new(crate::protocol::CA_MINOR_VERSION),
        )
        .await;
        let mut ops = Vec::new();
        while let Ok(op) = op_rx.try_recv() {
            ops.push(op);
        }
        assert_eq!(ops, [Op::Stage(CA_PROTO_SERVER_DISCONN), Op::Send]);
    }

    /// One CA header as the wire carries it.
    #[cfg(tokio_backend)]
    fn wire_hdr(
        cmmd: u16,
        postsize: u16,
        data_type: u16,
        count: u16,
        cid: u32,
        available: u32,
    ) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.postsize = postsize;
        h.data_type = data_type;
        h.count = count;
        h.cid = cid;
        h.available = available;
        h.to_bytes().to_vec()
    }

    /// The `CA_PROTO_ERROR` echoing `request`'s header, with `diag` if any.
    #[cfg(tokio_backend)]
    fn error_reply(request: &[u8], status: u32, diag: Option<&str>) -> Vec<u8> {
        let mut body = request[..CaHeader::SIZE].to_vec();
        if let Some(diag) = diag {
            body.extend_from_slice(diag.as_bytes());
            body.push(0);
        }
        body.resize(align8(body.len()), 0);
        let mut frame = wire_hdr(CA_PROTO_ERROR, body.len() as u16, 0, 0, u32::MAX, status);
        frame.extend_from_slice(&body);
        frame
    }

    /// The next whole frame, or `None` once the server has closed.
    #[cfg(tokio_backend)]
    async fn next_frame<R: tokio::io::AsyncRead + Unpin>(client: &mut R) -> Option<Vec<u8>> {
        let mut frame = vec![0u8; CaHeader::SIZE];
        let read = tokio::time::timeout(Duration::from_secs(3), client.read_exact(&mut frame))
            .await
            .expect("a frame or the close within 3 s");
        read.ok()?;
        let postsize = usize::from(u16::from_be_bytes([frame[2], frame[3]]));
        frame.resize(CaHeader::SIZE + postsize, 0);
        client
            .read_exact(&mut frame[CaHeader::SIZE..])
            .await
            .expect("frame body");
        Some(frame)
    }

    /// A circuit whose channel on `name` the server has retired, and its
    /// sid. The ACF sender is held: its drop ends the circuit.
    #[cfg(tokio_backend)]
    async fn retired_circuit(
        db: &Arc<PvDatabase>,
        name: &str,
        peer: SocketAddr,
    ) -> (
        tokio::io::DuplexStream,
        (tokio::task::JoinHandle<CaResult<()>>, broadcast::Sender<()>),
        u32,
    ) {
        db.add_pv(name, EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let (mut client, _conn_rx, acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0x4444_4444, name))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        db.remove_simple_pv(name).await.expect("was there");
        read_until_cmmd(&mut client, CA_PROTO_SERVER_DISCONN, Duration::from_secs(3)).await;
        (client, (handle, acf_tx), sid)
    }

    /// The br3 race: the gateway's EVENT_ADD crosses the
    /// `CA_PROTO_SERVER_DISCONN` retiring its channel. PCAS `eventAddAction`
    /// answers ECA_BADCHID and keeps the circuit (`casStrmClient.cc:2023`);
    /// rsrv's bad-resource-id disconnect cost the gateway ~10 s to reconnect.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_event_add_crossing_server_disconn_keeps_the_circuit() {
        let db = Arc::new(PvDatabase::new());
        let peer: SocketAddr = "127.0.0.1:55305".parse().unwrap();
        let (mut client, handle, sid) = retired_circuit(&db, "BR3:race", peer).await;

        let add = event_add_frame(sid, 1);
        client.write_all(&add).await.expect("event_add");
        assert_eq!(
            next_frame(&mut client).await,
            Some(error_reply(&add, ECA_BADCHID, None))
        );
        client
            .write_all(&wire_hdr(CA_PROTO_ECHO, 0, 0, 0, 0, 0))
            .await
            .expect("echo");
        let echo = next_frame(&mut client).await.expect("the circuit is kept");
        assert_eq!(u16::from_be_bytes([echo[0], echo[1]]), CA_PROTO_ECHO);

        drop(client);
        handle.0.abort();
    }

    /// Each request on a retired sid, answered as PCAS v4.13.3 `excas`
    /// answers a sid its `chanTable` does not hold (captured on the wire).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn each_request_on_a_retired_sid_gets_the_pcas_answer() {
        const FILE: &str = "../../../../src/pcas/generic/casStrmClient.cc";

        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let db = Arc::new(PvDatabase::new());
        let peer: SocketAddr = "127.0.0.1:55306".parse().unwrap();
        let (mut client, handle, sid) = retired_circuit(&db, "BR3:pcas", peer).await;
        let double = 1.0f64.to_be_bytes();
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let with = |hdr: Vec<u8>, payload: &[u8]| [hdr, payload.to_vec()].concat();
        let get = Some("get request");
        let bad_id = |line| format!("Bad Resource ID={sid} detected at {FILE}.{line}");

        let read = wire_hdr(CA_PROTO_READ, 0, 6, 1, sid, 7);
        let write = with(wire_hdr(CA_PROTO_WRITE, 8, 6, 1, sid, 7), &double);
        let add = with(wire_hdr(CA_PROTO_EVENT_ADD, 16, 6, 1, sid, 9), &mon_info);
        let clear = wire_hdr(CA_PROTO_CLEAR_CHANNEL, 0, 0, 0, sid, 0x55);
        // `verifyRequest` looks the sid up before it reads the type.
        let add_bad_type = with(wire_hdr(CA_PROTO_EVENT_ADD, 16, 39, 1, sid, 9), &mon_info);
        let cases: [(Vec<u8>, Vec<Vec<u8>>); 9] = [
            (read.clone(), vec![error_reply(&read, ECA_BADCHID, get)]),
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 6, 1, sid, 7),
                vec![with(
                    wire_hdr(CA_PROTO_READ_NOTIFY, 8, 6, 1, ECA_BADCHID, 7),
                    &[0; 8],
                )],
            ),
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 0, 1, sid, 7),
                vec![with(
                    wire_hdr(CA_PROTO_READ_NOTIFY, 40, 0, 1, ECA_BADCHID, 7),
                    &[0; 40],
                )],
            ),
            (write.clone(), vec![error_reply(&write, ECA_BADCHID, get)]),
            (
                with(wire_hdr(CA_PROTO_WRITE_NOTIFY, 8, 6, 1, sid, 7), &double),
                vec![wire_hdr(CA_PROTO_WRITE_NOTIFY, 0, 6, 1, ECA_BADCHID, 7)],
            ),
            (add.clone(), vec![error_reply(&add, ECA_BADCHID, None)]),
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 39, 1, sid, 7),
                vec![wire_hdr(CA_PROTO_READ_NOTIFY, 0, 39, 1, ECA_BADCHID, 7)],
            ),
            (
                add_bad_type.clone(),
                vec![error_reply(&add_bad_type, ECA_BADCHID, None)],
            ),
            (
                clear.clone(),
                vec![
                    clear.clone(),
                    error_reply(&clear, ECA_BADCHID, Some(&bad_id(2151))),
                ],
            ),
        ];
        for (request, want) in cases {
            client.write_all(&request).await.expect("request");
            for frame in want {
                assert_eq!(next_frame(&mut client).await, Some(frame), "{request:02x?}");
            }
        }
        // `eventCancelAction` alone ends the circuit.
        let cancel = wire_hdr(CA_PROTO_EVENT_CANCEL, 0, 6, 1, sid, 9);
        client.write_all(&cancel).await.expect("event_cancel");
        assert_eq!(
            next_frame(&mut client).await,
            Some(error_reply(&cancel, ECA_BADCHID, Some(&bad_id(2257))))
        );
        assert_eq!(
            next_frame(&mut client).await,
            None,
            "closed after EVENT_CANCEL"
        );
        let mut logged = errlog.finish();
        logged.retain(|l| l.contains(FILE));
        assert_eq!(
            logged,
            [2151, 2257].map(|line| format!("CAS: bad resource id in \"{FILE}\" at line {line}\n"))
        );
        handle.0.abort();
    }

    /// A request on a simple PV's channel that PCAS `verifyRequest`
    /// (`casStrmClient.cc:401-431`) refuses for its type or count gets the
    /// handler's answer with the channel's cid, and the circuit is kept. The
    /// channel holds one element; READ_NOTIFY and EVENT_ADD admit a count of
    /// zero from a v4.13 client, the writes never.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_request_pcas_verify_refuses_on_a_simple_pv_keeps_the_circuit() {
        const CID: u32 = 0x4444_4444;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BR3:verify", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let peer: SocketAddr = "127.0.0.1:55392".parse().unwrap();
        let (mut client, _conn_rx, _acf_tx, handle) = spawn_server(db.clone(), peer);
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(CID, "BR3:verify"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        let double = 1.0f64.to_be_bytes();
        let two = [double, double].concat();
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let with = |hdr: Vec<u8>, payload: &[u8]| [hdr, payload.to_vec()].concat();
        // `sendErr` names the channel's cid.
        let refused = |request: &[u8], status: u32, diag: Option<&str>| {
            let mut frame = error_reply(request, status, diag);
            frame[8..12].copy_from_slice(&CID.to_be_bytes());
            frame
        };
        let get = Some("get request");

        let read_type = wire_hdr(CA_PROTO_READ, 0, 39, 1, sid, 7);
        let write_type = with(wire_hdr(CA_PROTO_WRITE, 8, 39, 1, sid, 7), &double);
        let write_zero = wire_hdr(CA_PROTO_WRITE, 0, 6, 0, sid, 7);
        let add_type = with(wire_hdr(CA_PROTO_EVENT_ADD, 16, 39, 1, sid, 9), &mon_info);
        let add_two = with(wire_hdr(CA_PROTO_EVENT_ADD, 16, 6, 2, sid, 9), &mon_info);
        let cases: [(Vec<u8>, Vec<u8>); 10] = [
            (read_type.clone(), refused(&read_type, ECA_BADTYPE, get)),
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 39, 1, sid, 7),
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 39, 1, ECA_BADTYPE, 7),
            ),
            // The zeros stop at the channel's count, as `answer_pcas_refusal`
            // says.
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 6, 2, sid, 7),
                with(
                    wire_hdr(CA_PROTO_READ_NOTIFY, 8, 6, 1, ECA_BADCOUNT, 7),
                    &[0; 8],
                ),
            ),
            (
                wire_hdr(CA_PROTO_READ_NOTIFY, 0, 6, 0, sid, 7),
                with(
                    wire_hdr(CA_PROTO_READ_NOTIFY, 8, 6, 1, ECA_NORMAL, 7),
                    &double,
                ),
            ),
            (write_type.clone(), refused(&write_type, ECA_BADTYPE, get)),
            (write_zero.clone(), refused(&write_zero, ECA_BADCOUNT, get)),
            (
                with(wire_hdr(CA_PROTO_WRITE_NOTIFY, 16, 6, 2, sid, 7), &two),
                wire_hdr(CA_PROTO_WRITE_NOTIFY, 0, 6, 2, ECA_BADCOUNT, 7),
            ),
            (
                wire_hdr(CA_PROTO_WRITE_NOTIFY, 0, 6, 0, sid, 7),
                wire_hdr(CA_PROTO_WRITE_NOTIFY, 0, 6, 0, ECA_BADCOUNT, 7),
            ),
            (add_type.clone(), refused(&add_type, ECA_BADTYPE, None)),
            (add_two.clone(), refused(&add_two, ECA_BADCOUNT, None)),
        ];
        for (request, want) in cases {
            client.write_all(&request).await.expect("request");
            assert_eq!(next_frame(&mut client).await, Some(want), "{request:02x?}");
        }
        client
            .write_all(&wire_hdr(CA_PROTO_ECHO, 0, 0, 0, 0, 0))
            .await
            .expect("echo");
        let echo = next_frame(&mut client).await.expect("the circuit is kept");
        assert_eq!(u16::from_be_bytes([echo[0], echo[1]]), CA_PROTO_ECHO);

        drop(client);
        handle.abort();
    }

    /// A sid this circuit never issued still gets softIoc's answer beside a
    /// retired one: ECA_INTERNAL "Bad Resource ID" and the disconnect.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_garbage_sid_beside_a_retired_one_gets_the_softioc_answer() {
        let db = Arc::new(PvDatabase::new());
        let peer: SocketAddr = "127.0.0.1:55307".parse().unwrap();
        let (mut client, handle, _retired) = retired_circuit(&db, "BR3:garbage", peer).await;

        let add = event_add_frame(0xFFFF_FFF0, 1);
        client.write_all(&add).await.expect("event_add");
        assert_eq!(
            next_frame(&mut client).await,
            Some(error_reply(
                &add,
                ECA_INTERNAL,
                Some("Bad Resource ID at ../rsrv/camessage.c.1825")
            ))
        );
        assert_eq!(
            next_frame(&mut client).await,
            None,
            "softIoc ends the circuit"
        );
        handle.0.abort();
    }

    /// An EVENT_ADD on a channel whose PV is destroyed but not yet swept
    /// sends nothing: the sweep's `CA_PROTO_SERVER_DISCONN` answers it, as
    /// PCAS's queued `channelDestroyEvent` follows a request it accepted.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn an_event_add_on_an_unswept_destroyed_channel_is_left_to_the_retirement() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BR3:unswept", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, mut drain) = crate::server::outbox::channel();
        let peer: SocketAddr = "127.0.0.1:55308".parse().unwrap();
        let version = CaHeader::from_bytes(&version_frame()).expect("header");
        let create = create_chan_frame(0x1234, "BR3:unswept");
        let create_hdr = CaHeader::from_bytes(&create).expect("header");
        for (hdr, payload) in [(version, &[][..]), (create_hdr, &create[CaHeader::SIZE..])] {
            dispatch_message(
                &hdr,
                payload,
                &mut state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .expect("dispatch");
        }
        let sid = *state.channels.keys().next().expect("the channel");
        while drain.try_next().is_some() {}
        db.remove_simple_pv("BR3:unswept").await.expect("was there");

        let add = event_add_frame(sid, 1);
        let outcome = register_subscription(
            &CaHeader::from_bytes(&add).expect("header"),
            &add[CaHeader::SIZE..],
            &mut state,
            &outbox,
        );
        assert!(matches!(outcome, Ok(SubscriptionOutcome::ChannelGone)));
        assert!(state.channels[&sid].subscriptions.is_empty());
        assert!(drain.try_next().is_none(), "nothing on the wire");
    }

    /// [`EventTaskControl::Sweep`] is answered once the retirements it finds
    /// are owed, though no wake-up announced them: a postponing PV is
    /// signalled by its destroy before the destroy's wake-up is sent, and the
    /// request it held runs again on the ack. What that run answers is
    /// staged behind the `CA_PROTO_SERVER_DISCONN`.
    // RTEMS-EXEC-MODEL-ALLOW(1): drives `run_event_task` on the test runtime
    // with a recording sink, no socket.
    #[tokio::test]
    async fn a_sweep_request_is_answered_after_the_retirements_it_finds() {
        use epics_base_rs::server::event_queue::EventUser;

        /// Records each staged frame's command.
        #[derive(Default)]
        struct Commands(Vec<u16>);
        impl EventSink for &mut Commands {
            fn stage(&mut self, bytes: PooledFrame) {
                self.0.push(u16::from_be_bytes([bytes[0], bytes[1]]));
            }
            fn send(&mut self) {}
        }

        let destroyed = DestroyedCids::default();
        destroyed.destroy_unannounced(7);
        let events = Arc::new(EventUser::new());
        let (ack, swept) = tokio::sync::oneshot::channel();
        let (ctl_tx, ctl_rx) = mpsc::unbounded_channel();
        ctl_tx
            .send(EventTaskControl::Sweep(ack))
            .expect("receiver is held");
        // The held request, run again once the sweep is answered.
        let rerun = tokio::spawn({
            let events = events.clone();
            async move {
                swept.await.expect("the sweep is answered");
                events.post_reply(CaHeader::new(CA_PROTO_ERROR).to_bytes().to_vec(), None);
                drop(ctl_tx);
            }
        });
        let mut sink = Commands::default();
        run_event_task(
            events,
            ctl_rx,
            destroyed,
            &mut sink,
            crate::server::tcp::CircuitMinor::new(crate::protocol::CA_MINOR_VERSION),
        )
        .await;
        rerun.await.expect("the rerun ends");
        assert_eq!(sink.0, [CA_PROTO_SERVER_DISCONN, CA_PROTO_ERROR]);
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod cancel_confirmation_ordering_tests {
    //! C `event_cancel_reply` (`rsrv/camessage.c:2022-2040`) runs
    //! `db_cancel_event` — which nulls `pevent->user_sub` under LOCKEVQUE and
    //! waits out any callback already in progress — BEFORE it takes SEND_LOCK
    //! to write the delete-confirmed echo. So a CA client can never see an
    //! `EVENT_ADD` update for a subscription after that subscription's cancel
    //! confirmation, and every update still queued for it is discarded.
    //!
    //! The port's producer runs on its own task, `abort()` only lands at the
    //! next await point, and the confirmation used to be pushed before the
    //! teardown ran at all — so an update could be enqueued behind the echo.
    //! [`MonitorGate`](crate::server::outbox::MonitorGate) is the barrier;
    //! this exercises it through the real dispatch path over a socket.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Build a CA_PROTO_EVENT_CANCEL for `sub_id` on `sid`, echoing the
    /// EVENT_ADD's type/count as libca does.
    fn event_cancel_frame(sid: u32, sub_id: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_EVENT_CANCEL);
        h.data_type = epics_base_rs::types::DBR_TIME_DOUBLE;
        h.count = 1;
        h.cid = sid;
        h.available = sub_id;
        h.to_bytes().to_vec()
    }

    /// Split a byte stream into (cmmd, available, payload_len) triples.
    fn frames(acc: &[u8]) -> Vec<(u16, u32, usize)> {
        let mut out = Vec::new();
        let mut off = 0;
        while off + CaHeader::SIZE <= acc.len() {
            let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[off..]) else {
                break;
            };
            let len = hdr_size + hdr.actual_postsize();
            if off + len > acc.len() {
                break;
            }
            out.push((hdr.cmmd, hdr.available, hdr.actual_postsize()));
            off += len;
        }
        out
    }

    /// A monitor update MUST NOT follow its own EVENT_CANCEL confirmation.
    ///
    /// The confirmation is the zero-payload `CA_PROTO_EVENT_ADD` echo; a real
    /// delivery on a DBR_TIME_DOUBLE monitor always carries a payload, so the
    /// two are distinguishable on the wire. Each round posts a burst while the
    /// cancel is in flight, which is the window the barrier closes: without it
    /// the event task is inside a delivery when the connection loop queues
    /// the echo, and the frame lands behind it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn no_monitor_update_follows_its_cancel_confirmation() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("cancel:mon", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let pv = db.find_pv("cancel:mon").expect("pv present");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        let (client_io, server_io) = tokio::io::duplex(1 << 20);
        let peer: SocketAddr = "127.0.0.1:55931".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xC1, "cancel:mon"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        // One subscription per round, so a round's cancel cannot be confused
        // with the next round's deliveries.
        const ROUNDS: u32 = 40;
        for sub_id in 1..=ROUNDS {
            client
                .write_all(&event_add_frame(sid, sub_id))
                .await
                .expect("event_add");
            client.flush().await.expect("flush add");
            // Let the subscription install and its initial value go out.
            tokio::task::yield_now().await;
            // Post while the cancel is on its way: this is what puts the
            // producer inside a delivery at the moment the echo is queued.
            for i in 0..64 {
                pv.set(EpicsValue::Double(f64::from(i)))
                    .expect("a value of the PV's type");
            }
            client
                .write_all(&event_cancel_frame(sid, sub_id))
                .await
                .expect("event_cancel");
            client.flush().await.expect("flush cancel");

            // Read until this round's confirmation has been seen and the
            // stream has gone quiet, so a late frame has had its chance.
            let mut acc: Vec<u8> = Vec::new();
            let mut buf = [0u8; 8192];
            let deadline =
                epics_libcom_rs::runtime::task::deadline_from_now(Duration::from_secs(5));
            loop {
                let seen = frames(&acc);
                let confirmed = seen
                    .iter()
                    .any(|&(c, a, len)| c == CA_PROTO_EVENT_ADD && a == sub_id && len == 0);
                let remaining = if confirmed {
                    Duration::from_millis(50)
                } else {
                    deadline.saturating_duration_since(tokio::time::Instant::now())
                };
                assert!(
                    confirmed || !remaining.is_zero(),
                    "round {sub_id}: no EVENT_CANCEL confirmation within the deadline"
                );
                match tokio::time::timeout(remaining, client.read(&mut buf)).await {
                    Ok(Ok(0)) => break,
                    Ok(Ok(n)) => acc.extend_from_slice(&buf[..n]),
                    Ok(Err(e)) => panic!("round {sub_id}: read error {e}"),
                    // Quiet for the settle window after the confirmation.
                    Err(_) if confirmed => break,
                    Err(_) => panic!("round {sub_id}: timed out before the confirmation"),
                }
            }

            let seen = frames(&acc);
            let confirm_at = seen
                .iter()
                .position(|&(c, a, len)| c == CA_PROTO_EVENT_ADD && a == sub_id && len == 0)
                .unwrap_or_else(|| panic!("round {sub_id}: confirmation never arrived"));
            let late = seen[confirm_at + 1..]
                .iter()
                .find(|&&(c, a, len)| c == CA_PROTO_EVENT_ADD && a == sub_id && len > 0);
            assert!(
                late.is_none(),
                "round {sub_id}: monitor update {late:?} arrived after its own \
                 EVENT_CANCEL confirmation; C `db_cancel_event` makes that \
                 impossible (frames: {seen:?})"
            );
        }

        drop(client);
        handle.abort();
    }
    /// Under overflow a CA client must still converge on the newest value,
    /// and must not be handed one frame per post.
    ///
    /// C never drops a value monitor's update on a full ring: the quota
    /// reserves a free slot (`dbEvent.c:833`) and `db_queue_event_log`
    /// replaces the monitor's LAST queued entry in place once the ring is
    /// within `EVENTSPERQUE` of full (`dbEvent.c:812-852`), so a client that
    /// stops reading sees fewer frames, never a gap and never a stale tail.
    /// The port's producer is a task per subscription rather than C's one
    /// event task, so this drives the whole path — outbox credit, the parked
    /// producer, the ring's replace branch — and asserts the two properties a
    /// client can actually observe.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_client_that_stops_reading_still_converges_on_the_newest_value() {
        const POSTS: u32 = 5_000;

        let db = Arc::new(PvDatabase::new());
        db.add_pv("overflow:mon", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let pv = db.find_pv("overflow:mon").expect("pv present");
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);

        // Small enough that the server's writer blocks almost at once, which
        // is what parks the producer and pushes the backlog into the ring.
        let (client_io, server_io) = tokio::io::duplex(4096);
        let peer: SocketAddr = "127.0.0.1:55932".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });

        let mut client = client_io;
        client.write_all(&version_frame()).await.expect("version");
        client
            .write_all(&create_chan_frame(0xE1, "overflow:mon"))
            .await
            .expect("create_chan");
        client.flush().await.expect("flush");
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;

        let sub_id = 7;
        client
            .write_all(&event_add_frame(sid, sub_id))
            .await
            .expect("event_add");
        client.flush().await.expect("flush add");

        // Wait for the initial `db_post_single_event` snapshot, so the burst
        // below is measured against a subscription that is actually attached.
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 8192];
        while !acc
            .windows(2)
            .any(|w| u16::from_be_bytes([w[0], w[1]]) == CA_PROTO_EVENT_ADD)
        {
            let n = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("initial monitor value within the deadline")
                .expect("read ok");
            assert!(n > 0, "server closed before the initial monitor value");
            acc.extend_from_slice(&buf[..n]);
        }

        // Post without reading a byte. The producer parks on outbox credit
        // after the first few frames; every later post coalesces in the ring.
        for i in 1..=POSTS {
            pv.set(EpicsValue::Double(f64::from(i)))
                .expect("a value of the PV's type");
            if i % 256 == 0 {
                tokio::task::yield_now().await;
            }
        }

        // Now read until the stream goes quiet.
        loop {
            match tokio::time::timeout(Duration::from_millis(300), client.read(&mut buf)).await {
                Ok(Ok(0)) | Err(_) => break,
                Ok(Ok(n)) => acc.extend_from_slice(&buf[..n]),
                Ok(Err(e)) => panic!("read error {e}"),
            }
        }

        // Decode every DBR_TIME_DOUBLE monitor payload: status/severity/stamp
        // occupy the first 16 bytes, the value the last 8.
        let mut values: Vec<f64> = Vec::new();
        let mut off = 0;
        while off + CaHeader::SIZE <= acc.len() {
            let Ok((hdr, hdr_size)) = CaHeader::from_bytes_extended(&acc[off..]) else {
                break;
            };
            let len = hdr_size + hdr.actual_postsize();
            if off + len > acc.len() {
                break;
            }
            if hdr.cmmd == CA_PROTO_EVENT_ADD
                && hdr.available == sub_id
                && hdr.actual_postsize() == 24
            {
                let body = &acc[off + hdr_size..off + len];
                values.push(f64::from_be_bytes(body[16..24].try_into().unwrap()));
            }
            off += len;
        }

        assert!(!values.is_empty(), "the subscription delivered nothing");
        assert_eq!(
            values[0], 0.0,
            "delivery starts at the EVENT_ADD snapshot, not partway in"
        );
        // Replacing the LAST queued entry never reorders what is already
        // queued, so the values a client sees are monotonic even though most
        // of them were coalesced away. A side slot holding "the newest" would
        // break this by delivering a newer value ahead of a queued older one.
        assert!(
            values.windows(2).all(|w| w[0] < w[1]),
            "monitor values must arrive in post order, got {values:?}"
        );
        assert_eq!(
            *values.last().unwrap(),
            f64::from(POSTS),
            "a coalescing queue must still leave the client on the newest \
             value; got {:?} (last 8 of {})",
            &values[values.len().saturating_sub(8)..],
            values.len()
        );
        // Bound: C's ring is 144 entries with 4 reserved for this monitor, and
        // the outbox holds 64 more. Anything near POSTS means nothing
        // coalesced and the server queued one frame per post.
        assert!(
            values.len() < 1_000,
            "{POSTS} posts produced {} frames — the ring is not coalescing",
            values.len()
        );

        drop(client);
        handle.abort();
    }
}

#[cfg(test)]
mod snapshot_scan_lock_tests {
    //! The CA server's record-field snapshot reads (initial monitor event,
    //! one-shot GET, access re-post) serialise against `dbPutField` through the
    //! record's `dbScanLock` analogue (L1), exactly as C's `dbGet`/
    //! `db_post_single_event` do — so a snapshot can never capture a put's new
    //! VAL beside the pre-put TIME.

    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::database::channel_io::record_field_snapshot_scan_locked;
    use epics_base_rs::server::records::ai::AiRecord;
    use epics_base_rs::types::EpicsValue;
    use std::sync::{Arc, Barrier};
    use std::time::Duration;

    /// A put commits VAL under one record write-lock and stamps TIME under a
    /// SECOND — `put_record_field_from_ca_body` drops the put guard between them
    /// (`field_io.rs`), and only L1, held across the whole put+process by
    /// `acquire_put_gate`, spans both. A snapshot that took only the record's
    /// `RwLock` reads VAL and TIME atomically w.r.t. each other but not w.r.t.
    /// the put: landing in that gap it captures the new VAL with the stale TIME
    /// — the torn `(newVAL, oldTIME)` initial subscription event this fix
    /// closes. The reader below is released the instant the writer has committed
    /// the new VAL under L1 but not yet stamped TIME; taking L1,
    /// `record_field_snapshot_scan_locked` must block behind the whole put and
    /// so observe the post-stamp `(newVAL, newTIME)`, never the tear. Without
    /// the L1 acquisition it reads straight through the open window and the
    /// timestamp assertion fails.
    #[epics_macros_rs::epics_test]
    async fn initial_snapshot_never_tears_val_from_time_across_a_put() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("SCAN:ai", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let rec = db.get_record("SCAN:ai").expect("record");

        // Capture how the snapshot renders each of the two stamps, so the
        // assertion names the exact `WallTime` a torn read could not produce —
        // independent of whatever `set_val` does to `common.time`.
        let t0 = epics_base_rs::types::WallTime::from_unix(1_000, 0);
        let t1 = epics_base_rs::types::WallTime::from_unix(2_000, 0);
        let stamp = |t: epics_base_rs::types::WallTime| {
            rec.write().common.time = t;
            record_field_snapshot_scan_locked(&db, &rec, "VAL", false)
                .expect("snapshot")
                .timestamp
        };
        let stale_ts = stamp(t0);
        let fresh_ts = stamp(t1);
        assert_ne!(stale_ts, fresh_ts, "the two stamps must render differently");

        // Pre-race state: old VAL, old TIME.
        {
            let mut inst = rec.write();
            inst.record.set_val(EpicsValue::Double(1.0)).unwrap();
            inst.common.time = t0;
        }

        let barrier = Arc::new(Barrier::new(2));
        let writer = {
            let db = db.clone();
            let rec = rec.clone();
            let barrier = barrier.clone();
            std::thread::spawn(move || {
                // L1 spans lock A .. lock B, as `acquire_put_gate` does.
                let _l1 = db.lock_record("SCAN:ai");
                {
                    // lock A: VAL only.
                    rec.write().record.set_val(EpicsValue::Double(2.0)).unwrap();
                }
                // New VAL committed, TIME still t0, L1 held: open the window.
                barrier.wait();
                // Widen it so an L1-less reader would certainly land inside.
                std::thread::sleep(Duration::from_millis(100));
                {
                    // lock B: TIME stamp, closing the put.
                    rec.write().common.time = t1;
                }
                // _l1 dropped here.
            })
        };

        barrier.wait();
        let snap =
            record_field_snapshot_scan_locked(&db, &rec, "VAL", false).expect("raced snapshot");
        writer.join().expect("writer thread");

        assert_eq!(
            snap.value,
            EpicsValue::Double(2.0),
            "the put's new VAL is visible"
        );
        assert_eq!(
            snap.timestamp, fresh_ts,
            "the snapshot must carry the put's stamped TIME, not the pre-put one \
             — L1 serialises the read behind the whole put+process"
        );
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod string_as_enum_getfail_tests {
    //! A scalar `DBF_STRING` read as `DBR_ENUM` goes through `cvt_st_e`
    //! (`dbFastLinkConv.c:247`), which needs the record's `put_enum_str`;
    //! stringin has none, so `dbChannel_get` fails and RSRV answers
    //! ECA_GETFAIL. Every expectation below is softIoc R7.0.10-146-g8f5015b66
    //! serving `record(stringin,"SI"){field(VAL,"abc")}` and
    //! `record(stringin,"SN"){field(VAL,"3")}` to a raw socket.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::records::stringin::StringinRecord;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    const DBR_FLOAT: u16 = 2;
    const DBR_ENUM: u16 = 3;
    const DBR_STS_ENUM: u16 = 10;
    const DBR_CTRL_ENUM: u16 = 31;

    fn request(cmmd: u16, sid: u32, ioid: u32, data_type: u16, body: &[u8]) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = data_type;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(body.len(), 1, crate::protocol::CA_MINOR_VERSION)
            .unwrap();
        let mut frame = h.to_bytes_extended().to_vec();
        frame.extend_from_slice(body);
        frame
    }

    /// EVENT_ADD body: three zero deadbands, mask DBE_VALUE | DBE_ALARM.
    const EVENT_ADD_BODY: [u8; 16] = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 0];

    async fn next_frame(
        client: &mut tokio::io::DuplexStream,
        acc: &mut Vec<u8>,
    ) -> (CaHeader, Vec<u8>) {
        loop {
            if acc.len() >= CaHeader::SIZE {
                let (hdr, hdr_size) = CaHeader::from_bytes_extended(acc).unwrap();
                let len = hdr_size + hdr.actual_postsize();
                if acc.len() >= len {
                    let payload = acc[hdr_size..len].to_vec();
                    acc.drain(..len);
                    return (hdr, payload);
                }
            }
            let mut buf = [0u8; 1024];
            let n = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("reply within 3 s")
                .unwrap();
            assert!(n > 0, "server closed the circuit");
            acc.extend_from_slice(&buf[..n]);
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_stringin_read_as_dbr_enum_is_getfail() {
        let db = Arc::new(PvDatabase::new());
        db.add_record("SI", Box::new(StringinRecord::new("abc")))
            .await
            .unwrap();
        db.add_record("SN", Box::new(StringinRecord::new("3")))
            .await
            .unwrap();
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(1 << 16);
        let peer: SocketAddr = "127.0.0.1:55360".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        client.write_all(&version_frame()).await.unwrap();
        for (cid, name, float_value) in [(1, "SI", None), (2, "SN", Some(3.0f32))] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .unwrap();
            client.flush().await.unwrap();
            let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
            let mut acc = Vec::new();

            client
                .write_all(&request(CA_PROTO_READ, sid, 7, DBR_ENUM, &[]))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            assert_eq!(
                (hdr.cmmd, hdr.cid, hdr.available),
                (CA_PROTO_ERROR, cid, ECA_GETFAIL),
                "{name} READ"
            );
            assert_eq!(&payload[16..], format!("{name}\0\0\0\0\0\0").as_bytes());

            for (cmmd, dt, size) in [
                (CA_PROTO_READ_NOTIFY, DBR_ENUM, 8),
                (CA_PROTO_READ_NOTIFY, DBR_STS_ENUM, 8),
                (CA_PROTO_READ_NOTIFY, DBR_CTRL_ENUM, 424),
                (CA_PROTO_EVENT_ADD, DBR_ENUM, 8),
            ] {
                let body: &[u8] = if cmmd == CA_PROTO_EVENT_ADD {
                    &EVENT_ADD_BODY
                } else {
                    &[]
                };
                client
                    .write_all(&request(cmmd, sid, 10 * cid, dt, body))
                    .await
                    .unwrap();
                let (hdr, payload) = next_frame(&mut client, &mut acc).await;
                assert_eq!(
                    (hdr.cmmd, hdr.data_type, hdr.cid, payload.len()),
                    (cmmd, dt, ECA_GETFAIL, size),
                    "{name} cmd {cmmd} type {dt}"
                );
                assert!(
                    payload.iter().all(|&b| b == 0),
                    "{name} cmd {cmmd} type {dt}"
                );
            }

            client
                .write_all(&request(CA_PROTO_READ_NOTIFY, sid, 9, DBR_FLOAT, &[]))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            match float_value {
                None => assert_eq!(hdr.cid, ECA_GETFAIL, "{name} DBR_FLOAT"),
                Some(v) => assert_eq!(
                    (hdr.cid, &payload[..4]),
                    (ECA_NORMAL, &v.to_be_bytes()[..]),
                    "{name} DBR_FLOAT"
                ),
            }

            // The update a put fans out to the DBR_ENUM subscription is the
            // same zeroed GETFAIL, and the subscription survives it.
            for text in [b"xyz", b"uvw"] {
                let mut value = [0u8; 40];
                value[..3].copy_from_slice(text);
                client
                    .write_all(&request(CA_PROTO_WRITE, sid, 0, 0, &value))
                    .await
                    .unwrap();
                let (hdr, payload) = next_frame(&mut client, &mut acc).await;
                assert_eq!(
                    (hdr.cmmd, hdr.cid, hdr.available, payload),
                    (CA_PROTO_EVENT_ADD, ECA_GETFAIL, 10 * cid, vec![0; 8]),
                    "{name} update"
                );
            }
        }
        handle.abort();
    }

    /// A bi's DESC read as `DBR_ENUM` answers the state its `put_enum_str`
    /// names, or a number below `no_str`; anything else is GETFAIL, on a
    /// READ_NOTIFY and on each monitor update. softIoc stores the state into
    /// `B.VAL` and replies the unwritten buffer — a defect not copied: the
    /// reply carries the index and `B.VAL` stays 0.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_state_name_read_as_dbr_enum_is_its_index() {
        use epics_base_rs::server::record::Record;
        use epics_base_rs::server::records::bi::BiRecord;
        use epics_base_rs::types::DBR_TIME_ENUM;
        let db = Arc::new(PvDatabase::new());
        let mut bi = BiRecord::new(0);
        bi.put_field("ZNAM", EpicsValue::String("Low".into()))
            .unwrap();
        bi.put_field("ONAM", EpicsValue::String("High".into()))
            .unwrap();
        db.add_record("B", Box::new(bi)).await.unwrap();
        db.put_pv("B.DESC", EpicsValue::String("High".into()))
            .await
            .unwrap();
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(1 << 16);
        let peer: SocketAddr = "127.0.0.1:55361".parse().unwrap();
        let served = db.clone();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                served,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        client.write_all(&version_frame()).await.unwrap();
        client
            .write_all(&create_chan_frame(1, "B.DESC"))
            .await
            .unwrap();
        client.flush().await.unwrap();
        let sid = read_create_chan_sid(&mut client, Duration::from_secs(3)).await;
        let mut acc = Vec::new();

        for (dt, at) in [(DBR_ENUM, 0), (DBR_TIME_ENUM, 14)] {
            client
                .write_all(&request(CA_PROTO_READ_NOTIFY, sid, 3, dt, &[]))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            assert_eq!(
                (hdr.cid, &payload[at..at + 2]),
                (ECA_NORMAL, &1u16.to_be_bytes()[..]),
                "type {dt}"
            );
        }

        client
            .write_all(&request(
                CA_PROTO_EVENT_ADD,
                sid,
                10,
                DBR_ENUM,
                &EVENT_ADD_BODY,
            ))
            .await
            .unwrap();
        let (hdr, payload) = next_frame(&mut client, &mut acc).await;
        assert_eq!((hdr.cid, &payload[..2]), (ECA_NORMAL, &[0, 1][..]));
        for (text, want) in [(&b"Low"[..], Some(0u16)), (b"7", None), (b"1", Some(1))] {
            let mut value = [0u8; 40];
            value[..text.len()].copy_from_slice(text);
            client
                .write_all(&request(CA_PROTO_WRITE, sid, 0, 0, &value))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            match want {
                Some(i) => assert_eq!(
                    (hdr.cid, &payload[..2]),
                    (ECA_NORMAL, &i.to_be_bytes()[..]),
                    "{text:?}"
                ),
                None => assert_eq!((hdr.cid, payload), (ECA_GETFAIL, vec![0; 8]), "{text:?}"),
            }
        }
        assert_eq!(db.get_pv("B").unwrap(), EpicsValue::Enum(0));
        handle.abort();
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod link_field_read_tests {
    //! `dbGet` reads a link field through `getLinkValue` and an attribute
    //! through `getAttrValue` (`dbAccess.c:817-895,944-952`), whatever the
    //! text: `DBR_STRING` and `DBR_CHAR` take the text, a link's `DBR_DOUBLE`
    //! is NaN, every other type is `S_db_badDbrtype`. softIoc
    //! R7.0.10-146-g8f5015b66 with AO, `AI.INP "AO"`, `AK.INP "5"`:
    //! `caget -d DBR_DOUBLE AI.INP` and `AK.INP` read nan, `-d DBR_FLOAT
    //! AK.INP` fails, `-d DBR_CHAR AI.INP` and `AI.RTYP` read 0, `-# 12 -d
    //! DBR_DOUBLE AI.INP$` reads `nan 0 0 ...`, `-# 12 -d DBR_LONG AI.INP$`
    //! fails; a DBR_DOUBLE monitor of AI.INP posts nan.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::types::{DBR_DOUBLE, DBR_STRING};
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    const DBR_FLOAT: u16 = 2;
    const DBR_CHAR: u16 = 4;
    const DBR_LONG: u16 = 5;

    fn request(cmmd: u16, sid: u32, ioid: u32, data_type: u16, count: u32, body: &[u8]) -> Vec<u8> {
        let mut h = CaHeader::new(cmmd);
        h.data_type = data_type;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(body.len(), count, crate::protocol::CA_MINOR_VERSION)
            .unwrap();
        let mut frame = h.to_bytes_extended().to_vec();
        frame.extend_from_slice(body);
        frame
    }

    /// EVENT_ADD body: three zero deadbands, mask DBE_VALUE | DBE_ALARM.
    const EVENT_ADD_BODY: [u8; 16] = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 0];

    async fn next_frame(
        client: &mut tokio::io::DuplexStream,
        acc: &mut Vec<u8>,
    ) -> (CaHeader, Vec<u8>) {
        loop {
            if acc.len() >= CaHeader::SIZE {
                let (hdr, hdr_size) = CaHeader::from_bytes_extended(acc).unwrap();
                let len = hdr_size + hdr.actual_postsize();
                if acc.len() >= len {
                    let payload = acc[hdr_size..len].to_vec();
                    acc.drain(..len);
                    return (hdr, payload);
                }
            }
            let mut buf = [0u8; 4096];
            let n = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("reply within 3 s")
                .unwrap();
            assert!(n > 0, "server closed the circuit");
            acc.extend_from_slice(&buf[..n]);
        }
    }

    fn double(payload: &[u8], i: usize) -> f64 {
        f64::from_be_bytes(payload[8 * i..8 * i + 8].try_into().unwrap())
    }

    #[epics_macros_rs::epics_test]
    async fn a_link_or_attribute_reads_as_get_link_value() {
        let (db, _) = epics_base_rs::server::ioc_builder::IocBuilder::new()
            .db_string(
                r#"record(ao, "AO") { field(VAL, "2") }
record(ai, "AI") { field(INP, "AO") }
record(ai, "AK") { field(INP, "5") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(1 << 16);
        let peer: SocketAddr = "127.0.0.1:55361".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        client.write_all(&version_frame()).await.unwrap();
        let mut sids = Vec::new();
        for (cid, name) in [(1, "AI.INP"), (2, "AK.INP"), (3, "AI.INP$"), (4, "AI.RTYP")] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .unwrap();
            client.flush().await.unwrap();
            sids.push(read_create_chan_sid(&mut client, Duration::from_secs(3)).await);
        }
        let [inp, konst, dollar, rtyp] = sids[..] else {
            unreachable!()
        };
        let mut acc = Vec::new();
        let mut read = async |sid, data_type, count| {
            client
                .write_all(&request(
                    CA_PROTO_READ_NOTIFY,
                    sid,
                    9,
                    data_type,
                    count,
                    &[],
                ))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            (hdr.cid, payload)
        };

        let (status, payload) = read(inp, DBR_DOUBLE, 1).await;
        assert!(
            status == ECA_NORMAL && double(&payload, 0).is_nan(),
            "AI.INP DBR_DOUBLE"
        );
        let (status, payload) = read(konst, DBR_DOUBLE, 1).await;
        assert!(
            status == ECA_NORMAL && double(&payload, 0).is_nan(),
            "AK.INP DBR_DOUBLE"
        );
        assert_eq!(
            read(konst, DBR_FLOAT, 1).await,
            (ECA_GETFAIL, vec![0; 8]),
            "AK.INP DBR_FLOAT"
        );
        assert_eq!(
            read(inp, DBR_CHAR, 1).await,
            (ECA_NORMAL, vec![0; 8]),
            "AI.INP DBR_CHAR"
        );
        assert_eq!(
            read(rtyp, DBR_CHAR, 1).await,
            (ECA_NORMAL, vec![0; 8]),
            "AI.RTYP DBR_CHAR"
        );

        let (status, payload) = read(dollar, DBR_STRING, 12).await;
        let mut text = b"AO NPP NMS".to_vec();
        text.resize(12 * 40, 0);
        assert_eq!((status, payload), (ECA_NORMAL, text), "AI.INP$ DBR_STRING");
        let (status, payload) = read(dollar, DBR_DOUBLE, 12).await;
        assert!(
            status == ECA_NORMAL && double(&payload, 0).is_nan(),
            "AI.INP$ DBR_DOUBLE"
        );
        assert_eq!(&payload[8..], &[0; 88][..], "AI.INP$ DBR_DOUBLE pad");
        assert_eq!(
            read(dollar, DBR_LONG, 12).await,
            (ECA_GETFAIL, vec![0; 48]),
            "AI.INP$ DBR_LONG"
        );

        for (sub, data_type) in [(20, DBR_DOUBLE), (21, DBR_LONG)] {
            client
                .write_all(&request(
                    CA_PROTO_EVENT_ADD,
                    inp,
                    sub,
                    data_type,
                    1,
                    &EVENT_ADD_BODY,
                ))
                .await
                .unwrap();
            let (hdr, payload) = next_frame(&mut client, &mut acc).await;
            assert_eq!((hdr.cmmd, hdr.available), (CA_PROTO_EVENT_ADD, sub));
            match data_type {
                DBR_DOUBLE => assert!(
                    hdr.cid == ECA_NORMAL && double(&payload, 0).is_nan(),
                    "DBR_DOUBLE monitor"
                ),
                _ => assert_eq!(
                    (hdr.cid, payload),
                    (ECA_GETFAIL, vec![0; 8]),
                    "DBR_LONG monitor"
                ),
            }
        }
        handle.abort();
    }
}

#[cfg(tokio_backend)]
#[cfg(test)]
mod scalar_string_without_nul_tests {
    //! The six raw-socket rows of softIoc 8f5015b66 (qa's long-string pins):
    //! a DBR_STRING count-1 put whose 40-byte body holds no NUL, then an
    //! ECHO. C answers neither, drops the circuit (camessage.c:764, :1696
    //! @8f5015b66) and keeps `"x"` (LEN 2 on an lso).
    use super::non_graceful_disconnect_teardown_tests::{create_chan_frame, version_frame};
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::records::lso::LsoRecord;
    use epics_base_rs::server::records::stringout::StringoutRecord;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// Every errlog line since the last call that starts with `CAS: forcing`.
    fn forcing_lines(errlog: &mut epics_base_rs::runtime::log::ErrlogCapture) -> Vec<String> {
        errlog
            .take()
            .into_iter()
            .filter(|l| l.starts_with("CAS: forcing"))
            .collect()
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_40_byte_string_put_without_a_nul_drops_the_circuit() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let mut errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        for (port, name, cmmd) in [
            (55370, "L41", CA_PROTO_WRITE_NOTIFY),
            (55371, "L128", CA_PROTO_WRITE_NOTIFY),
            (55372, "SO", CA_PROTO_WRITE_NOTIFY),
            (55373, "L41", CA_PROTO_WRITE),
            (55374, "L128", CA_PROTO_WRITE),
            (55375, "SO", CA_PROTO_WRITE),
        ] {
            let db = Arc::new(PvDatabase::new());
            for (rec, sizv) in [("L41", 41), ("L128", 128)] {
                let mut lso = LsoRecord::new("");
                lso.sizv = sizv;
                db.add_record(rec, Box::new(lso)).await.unwrap();
                // After init_record, which empties VAL as C's calloc does.
                db.put_pv(rec, EpicsValue::String("x".into()))
                    .await
                    .unwrap();
            }
            db.add_record("SO", Box::new(StringoutRecord::new("x")))
                .await
                .unwrap();
            let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
            let (mut client, server_io) = tokio::io::duplex(1 << 16);
            let peer: SocketAddr = format!("127.0.0.1:{port}").parse().unwrap();
            let served = db.clone();
            let handle = tokio::spawn(async move {
                handle_client(
                    Arc::default(),
                    server_io,
                    peer,
                    served,
                    acf_reload_rx,
                    5064,
                    ServerCaps::from_env(),
                    None,
                    None,
                    None,
                    None,
                    None,
                    #[cfg(feature = "cap-tokens")]
                    None,
                    #[cfg(feature = "cap-tokens")]
                    None,
                )
                .await
            });

            let mut put = CaHeader::new(cmmd);
            put.data_type = 0;
            put.cid = 1;
            put.available = 9;
            put.set_payload_size(40, 1, crate::protocol::CA_MINOR_VERSION)
                .unwrap();
            let mut frames = version_frame();
            frames.extend_from_slice(&create_chan_frame(1, name));
            frames.extend_from_slice(&put.to_bytes_extended());
            frames.extend_from_slice(&b"abcdefghij".repeat(4));
            frames.extend_from_slice(&CaHeader::new(CA_PROTO_ECHO).to_bytes_extended());
            client.write_all(&frames).await.unwrap();

            let res = tokio::time::timeout(Duration::from_secs(3), handle)
                .await
                .expect("the circuit closes")
                .unwrap();
            assert!(res.is_err(), "{name} cmd {cmmd}: RSRV_ERROR");
            assert_eq!(
                forcing_lines(&mut errlog),
                vec![format!("CAS: forcing disconnect from 127.0.0.1:{port}\n")],
                "{name} cmd {cmmd}"
            );
            let mut wire = Vec::new();
            client.read_to_end(&mut wire).await.unwrap();
            let mut cmds = Vec::new();
            while let Ok((hdr, size)) = CaHeader::from_bytes_extended(&wire) {
                cmds.push(hdr.cmmd);
                wire.drain(..size + hdr.actual_postsize());
            }
            assert!(
                !cmds.contains(&cmmd) && !cmds.contains(&CA_PROTO_ECHO),
                "{name} cmd {cmmd}: no reply, got {cmds:?}"
            );
            let val = match db.get_pv(name).unwrap() {
                EpicsValue::String(s) => s.to_string(),
                EpicsValue::CharArray(b) => {
                    String::from_utf8_lossy(b.split(|&c| c == 0).next().unwrap()).into_owned()
                }
                v => format!("{v:?}"),
            };
            assert_eq!(val, "x", "{name} cmd {cmmd}");
            if name != "SO" {
                assert_eq!(
                    db.get_pv(format!("{name}.LEN")).unwrap().to_f64(),
                    Some(2.0),
                    "{name} cmd {cmmd}"
                );
            }
        }
    }

    /// The receive gate's refusals end the circuit with the same line:
    /// softIoc 8f5015b66 answers an ECHO with postsize 4 with
    /// "CAS: Missaligned protocol rejected", prints `log_header`'s three
    /// lines and then the disconnect. N=1 counts the VERSION read with it.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_receive_gate_teardown_prints_forcing_disconnect() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }

        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let db = Arc::new(PvDatabase::new());
        let (_acf_reload_tx, acf_reload_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(1 << 16);
        let peer: SocketAddr = "127.0.0.1:55376".parse().unwrap();
        let handle = tokio::spawn(async move {
            handle_client(
                Arc::default(),
                server_io,
                peer,
                db,
                acf_reload_rx,
                5064,
                ServerCaps::from_env(),
                None,
                None,
                None,
                None,
                None,
                #[cfg(feature = "cap-tokens")]
                None,
                #[cfg(feature = "cap-tokens")]
                None,
            )
            .await
        });
        let mut frames = version_frame();
        let mut echo = CaHeader::new(CA_PROTO_ECHO);
        echo.postsize = 4;
        echo.data_type = 7;
        echo.count = 3;
        echo.cid = 0x1234;
        echo.available = 0x55;
        frames.extend_from_slice(&echo.to_bytes());
        frames.extend_from_slice(b"abcd");
        client.write_all(&frames).await.unwrap();
        let res = tokio::time::timeout(Duration::from_secs(3), handle)
            .await
            .expect("the circuit closes")
            .unwrap();
        assert!(res.is_err());
        let mut seen = errlog.finish();
        seen.retain(|l| l.starts_with("CAS: ") && l.contains("127.0.0.1:55376"));
        assert_eq!(
            seen,
            [
                "CAS: request from 127.0.0.1:55376 => CAS: Missaligned protocol rejected\n",
                "CAS: Request from 127.0.0.1:55376 => cmmd=23 cid=0x1234 type=7 count=3 postsize=4\n",
                "CAS: Request from 127.0.0.1:55376 =>   available=0x55 \tN=1 paddr=(nil)\n",
                "CAS: forcing disconnect from 127.0.0.1:55376\n",
            ]
        );
    }
}

#[cfg(all(test, tokio_backend))]
mod circuit_event_order_tests {
    //! C `event_read` delivers a circuit's monitors in the order their posts
    //! were queued (`dbEvent.c:957-1006`), not one monitor's backlog after
    //! another's.
    use super::non_graceful_disconnect_teardown_tests::{
        create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
    };
    use super::*;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use std::sync::Arc;
    use std::time::Duration;
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    /// The monitor ids of the next `n` EVENT_ADD frames, in wire order.
    async fn event_add_ids(client: &mut tokio::io::DuplexStream, n: usize) -> Vec<u32> {
        let mut ids = Vec::new();
        let mut acc: Vec<u8> = Vec::new();
        let mut buf = [0u8; 1024];
        while ids.len() < n {
            let got = tokio::time::timeout(Duration::from_secs(3), client.read(&mut buf))
                .await
                .expect("read within timeout")
                .expect("read ok");
            assert!(got > 0, "server closed after {ids:?}");
            acc.extend_from_slice(&buf[..got]);
            let mut offset = 0;
            while offset + CaHeader::SIZE <= acc.len() {
                let (hdr, hdr_size) =
                    CaHeader::from_bytes_extended(&acc[offset..]).expect("header parses");
                let len = hdr_size + hdr.actual_postsize();
                if offset + len > acc.len() {
                    break;
                }
                if hdr.cmmd == CA_PROTO_EVENT_ADD {
                    ids.push(hdr.available);
                }
                offset += len;
            }
            acc.drain(..offset);
        }
        ids
    }

    /// Posts to two monitors of one circuit, interleaved before the server
    /// runs again, reach the wire interleaved. A task per monitor drained
    /// each monitor's whole backlog in turn: 1, 1, 2, 2.
    #[tokio::test]
    async fn interleaved_posts_on_two_monitors_reach_the_wire_in_post_order() {
        let db = Arc::new(PvDatabase::new());
        for name in ["ORD:a", "ORD:b"] {
            db.add_pv(name, EpicsValue::Double(0.0))
                .await
                .expect("add pv");
        }
        let (_acf_tx, acf_rx) = broadcast::channel::<()>(4);
        let (mut client, server_io) = tokio::io::duplex(8192);
        let server = tokio::spawn(handle_client(
            Arc::default(),
            server_io,
            "127.0.0.1:55401".parse().unwrap(),
            db.clone(),
            acf_rx,
            5064,
            ServerCaps::from_env(),
            None,
            None,
            None,
            None,
            None,
            #[cfg(feature = "cap-tokens")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));

        client.write_all(&version_frame()).await.expect("version");
        let mut sids = Vec::new();
        for (cid, name) in [(1, "ORD:a"), (2, "ORD:b")] {
            client
                .write_all(&create_chan_frame(cid, name))
                .await
                .expect("create_chan");
            client.flush().await.expect("flush");
            sids.push(read_create_chan_sid(&mut client, Duration::from_secs(3)).await);
        }
        for (sub_id, sid) in [(1, sids[0]), (2, sids[1])] {
            client
                .write_all(&event_add_frame(sid, sub_id))
                .await
                .expect("event_add");
        }
        client.flush().await.expect("flush");
        assert_eq!(
            event_add_ids(&mut client, 2).await,
            [1, 2],
            "initial values"
        );

        let a = db.find_pv("ORD:a").expect("added");
        let b = db.find_pv("ORD:b").expect("added");
        a.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        b.set(EpicsValue::Double(1.0))
            .expect("a value of the PV's type");
        a.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        b.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        assert_eq!(event_add_ids(&mut client, 4).await, [1, 2, 1, 2]);

        drop(client);
        server.abort();
    }
}

#[cfg(test)]
mod attach_hook_tests {
    //! A PV's attach hook sees each channel and monitor from its creation
    //! until whatever ends it, as C counts a vc's channels as cas creates
    //! and destroys them (ca-gateway gateVc.cc `addChan` / `removeChan`).
    use super::*;
    use crate::protocol::{
        CA_MINOR_VERSION, CA_PROTO_CLEAR_CHANNEL, CA_PROTO_EVENT_ADD, CA_PROTO_EVENT_CANCEL,
        CA_PROTO_VERSION, pad_string,
    };
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::pv::{Attach, Attached};
    use epics_base_rs::types::EpicsValue;
    use std::sync::atomic::{AtomicIsize, AtomicUsize};

    #[derive(Default)]
    struct Open {
        channels: AtomicIsize,
        monitors: AtomicIsize,
    }

    struct Close(Arc<Open>, Attach);

    impl Drop for Close {
        fn drop(&mut self) {
            match self.1 {
                Attach::Channel => self.0.channels.fetch_sub(1, Ordering::Relaxed),
                Attach::Monitor { .. } => self.0.monitors.fetch_sub(1, Ordering::Relaxed),
            };
        }
    }

    fn counted(open: &Arc<Open>) -> epics_base_rs::server::pv::AttachHook {
        let open = open.clone();
        Arc::new(move |what| -> Attached {
            match what {
                Attach::Channel => open.channels.fetch_add(1, Ordering::Relaxed),
                Attach::Monitor { mask } => {
                    assert_eq!(mask, 5, "the monitor's requested mask");
                    open.monitors.fetch_add(1, Ordering::Relaxed)
                }
            };
            Box::new(Close(open.clone(), what))
        })
    }

    async fn send(state: &mut ClientState, db: &Arc<PvDatabase>, hdr: CaHeader, payload: Vec<u8>) {
        let (outbox, _drain) = crate::server::outbox::channel();
        dispatch_message(
            &hdr,
            &payload,
            state,
            db,
            &outbox,
            "127.0.0.1:55993".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
    }

    async fn create(state: &mut ClientState, db: &Arc<PvDatabase>, cid: u32, pv: &str) -> u32 {
        let name = pad_string(pv);
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = cid;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        send(state, db, create, name).await;
        state
            .channels
            .iter()
            .find(|(_, entry)| entry.cid == cid)
            .map(|(&sid, _)| sid)
            .expect("created")
    }

    fn monitor(state: &mut ClientState, sid: u32, sub_id: u32) {
        let (outbox, _drain) = crate::server::outbox::channel();
        let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
        add.data_type = epics_base_rs::types::DBR_DOUBLE;
        add.count = 1;
        add.cid = sid;
        add.available = sub_id;
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let Ok(SubscriptionOutcome::Installed { .. }) =
            register_subscription(&add, &mon_info, state, &outbox)
        else {
            panic!("EVENT_ADD refused");
        };
    }

    /// A cancel ends a monitor; a clear ends a channel with its monitors;
    /// the PV's destruction ends its channels; the circuit's end ends the
    /// rest.
    #[epics_macros_rs::epics_test]
    async fn the_attach_hook_sees_every_channel_and_monitor_until_it_ends() {
        let open = Arc::new(Open::default());
        let db = Arc::new(PvDatabase::new());
        for name in ["AT:A", "AT:B"] {
            db.add_pv(name, EpicsValue::Double(1.0)).await.unwrap();
            db.find_pv(name).unwrap().set_attach_hook(counted(&open));
        }
        let counts = || {
            (
                open.channels.load(Ordering::Relaxed),
                open.monitors.load(Ordering::Relaxed),
            )
        };
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        send(&mut state, &db, version, Vec::new()).await;
        let a1 = create(&mut state, &db, 1, "AT:A").await;
        let a2 = create(&mut state, &db, 2, "AT:A").await;
        let b = create(&mut state, &db, 3, "AT:B").await;
        monitor(&mut state, a1, 0xA);
        monitor(&mut state, a1, 0xB);
        monitor(&mut state, a2, 0xC);
        monitor(&mut state, b, 0xD);
        assert_eq!(counts(), (3, 4));

        let mut cancel = CaHeader::new(CA_PROTO_EVENT_CANCEL);
        cancel.data_type = epics_base_rs::types::DBR_DOUBLE;
        cancel.count = 1;
        cancel.cid = a1;
        cancel.available = 0xA;
        send(&mut state, &db, cancel, Vec::new()).await;
        assert_eq!(counts(), (3, 3), "the canceled monitor");

        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = a1;
        clear.available = 1;
        send(&mut state, &db, clear, Vec::new()).await;
        assert_eq!(counts(), (2, 2), "the cleared channel and its monitor");

        db.remove_simple_pv("AT:B").await;
        retire_destroyed_channels(&mut state, "127.0.0.1:55993".parse().unwrap(), None);
        assert_eq!(counts(), (1, 1), "the destroyed PV's channel and monitor");

        drop(state);
        assert_eq!(counts(), (0, 0), "the circuit's");
    }

    /// A create whose PV stops being served between its lookup and its
    /// attach is refused, as C `claim_ciu_action` refuses a channel
    /// `dbChannel_create` cannot make (`camessage.c:1211-1220`): the CA
    /// gateway retires an idle PV in the step that judges its channels, so
    /// a channel attaching after the judgment finds its name withdrawn.
    #[epics_macros_rs::epics_test]
    async fn a_create_whose_pv_is_withdrawn_as_it_attaches_is_refused() {
        use crate::protocol::CA_PROTO_CREATE_CH_FAIL;
        let open = Arc::new(Open::default());
        let withdrawn = Arc::new(AtomicBool::new(false));
        let db = Arc::new(PvDatabase::new());
        db.add_pv("AT:W", EpicsValue::Double(1.0)).await.unwrap();
        let counting = counted(&open);
        db.find_pv("AT:W").unwrap().set_attach_hook({
            let withdrawn = withdrawn.clone();
            Arc::new(move |what| {
                withdrawn.store(true, Ordering::SeqCst);
                counting(what)
            })
        });
        db.set_existence_gate({
            let withdrawn = withdrawn.clone();
            Arc::new(move |_, _, _| {
                let served = !withdrawn.load(Ordering::SeqCst);
                Box::pin(async move { served })
            })
        })
        .await;
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        send(&mut state, &db, version, Vec::new()).await;

        let name = pad_string("AT:W");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 7;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        let (outbox, mut drain) = crate::server::outbox::channel();
        dispatch_message(
            &create,
            &name,
            &mut state,
            &db,
            &outbox,
            "127.0.0.1:55993".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
        let answers: Vec<(u16, u32)> = std::iter::from_fn(|| drain.try_next())
            .map(|f| {
                let hdr = CaHeader::from_bytes(&f).expect("a header");
                (hdr.cmmd, hdr.cid)
            })
            .collect();
        assert_eq!(answers, [(CA_PROTO_CREATE_CH_FAIL, 7)]);
        assert!(state.channels.is_empty(), "a channel on the withdrawn PV");
        assert_eq!(open.channels.load(Ordering::Relaxed), 0, "its attachment");
    }

    /// A PV removed as the gate is asked about its channel takes the answer
    /// with it: the create is served by the PV that has the name now, or
    /// refused if none has.
    #[epics_macros_rs::epics_test]
    async fn a_create_whose_pv_is_removed_at_the_gate_is_looked_up_again() {
        for (admitted, replaced) in [(true, true), (true, false), (false, true), (false, false)] {
            let case = format!("admitted {admitted}, replaced {replaced}");
            let db = Arc::new(PvDatabase::new());
            db.add_pv("AT:R", EpicsValue::Double(1.0)).await.unwrap();
            let asked = Arc::new(AtomicUsize::new(0));
            db.set_existence_gate({
                let (db, asked) = (Arc::downgrade(&db), asked.clone());
                Arc::new(move |_, _, _| {
                    let db = db.upgrade().expect("the test's");
                    let attached = asked.fetch_add(1, Ordering::SeqCst) == 1;
                    Box::pin(async move {
                        if attached {
                            db.remove_simple_pv("AT:R").await.expect("the first PV");
                            if replaced {
                                db.add_pv("AT:R", EpicsValue::Double(2.0)).await.unwrap();
                            }
                        }
                        admitted || !attached
                    })
                })
            })
            .await;
            let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            send(&mut state, &db, version, Vec::new()).await;

            let name = pad_string("AT:R");
            let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
            create.cid = 7;
            create.available = CA_MINOR_VERSION as u32;
            create.postsize = name.len() as u16;
            send(&mut state, &db, create, name).await;
            let on = state.channels.values().next().map(|c| match &c.target {
                ChannelTarget::SimplePv(pv) => (pv.is_destroyed(), pv.get()),
                ChannelTarget::RecordField { .. } => panic!("no record here"),
            });
            let expected = replaced.then_some((false, EpicsValue::Double(2.0)));
            assert_eq!(on, expected, "{case}");
        }
    }

    /// The gate decides a channel by the PV it is on, asked by the name the
    /// client gave, when a record has taken that name since the lookup.
    #[epics_macros_rs::epics_test]
    async fn a_create_the_gate_refuses_is_refused_when_a_record_takes_its_name() {
        let db = Arc::new(PvDatabase::new());
        let text = EpicsValue::String("text".into());
        db.add_pv("AT:S", text).await.unwrap();
        let asked = Arc::new(parking_lot::Mutex::new(Vec::new()));
        db.set_existence_gate({
            let (db, asked) = (Arc::downgrade(&db), asked.clone());
            Arc::new(move |name, _, lookup| {
                let db = db.upgrade().expect("the test's");
                asked.lock().push((name, lookup));
                let found = asked.lock().len() == 1;
                Box::pin(async move {
                    if found {
                        let record = epics_base_rs::server::records::ai::AiRecord::new(1.0);
                        db.add_record("AT:S$", Box::new(record)).await.unwrap();
                    }
                    found
                })
            })
        })
        .await;
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        send(&mut state, &db, version, Vec::new()).await;

        let name = pad_string("AT:S$");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 7;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        send(&mut state, &db, create, name).await;
        let twice = [(); 2].map(|_| ("AT:S$".into(), Lookup::Create));
        assert_eq!(*asked.lock(), twice, "at the lookup and once attached");
        assert!(state.channels.is_empty(), "a channel the gate refused");
    }
}

#[cfg(test)]
mod access_change_walk_tests {
    //! C `casAccessRightsCB` walks the channel's own `pciu->eventq`
    //! (`camessage.c:1080-1095`), so a monitor whose producer the blocking
    //! driver holds, outside `ClientState::subscriptions`, is re-armed too.
    use super::*;
    use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_VERSION, pad_string};
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::server::event_queue::CircuitEvent;
    use epics_base_rs::server::pv::LogValue;
    use epics_base_rs::types::EpicsValue;
    use futures_util::FutureExt;

    const ACF: &str = "UAG(ops) { ops }\nASG(DEFAULT) {\n    RULE(1, READ) { UAG(ops) }\n    RULE(1, WRITE) { UAG(ops) }\n}\n";

    fn frames(drain: &mut crate::server::outbox::OutboxDrain) -> Vec<Vec<u8>> {
        std::iter::from_fn(|| drain.try_next().map(|f| f.to_vec())).collect()
    }

    /// The next queued entry, with the read-access verdict the event thread
    /// reads from its delivery context when it frames it.
    fn next_event(state: &ClientState) -> Option<(bool, f64)> {
        let events = state.event_user();
        std::future::poll_fn(|cx| events.poll_next(cx))
            .now_or_never()
            .map(|e| match e {
                CircuitEvent::Event { context, event, .. } => {
                    let m = context
                        .downcast_ref::<CircuitMonitor>()
                        .expect("a CA monitor");
                    match event.value() {
                        LogValue::Val(EpicsValue::Double(v)) => (m.read_denied(), v),
                        v => panic!("unexpected value {v:?}"),
                    }
                }
                CircuitEvent::Ended(_) => panic!("monitor ended"),
                CircuitEvent::Reply { .. } => panic!("no reply is owed"),
            })
    }

    fn access_rights(frame: &[u8]) -> (u32, u32) {
        assert_eq!(
            u16::from_be_bytes([frame[0], frame[1]]),
            CA_PROTO_ACCESS_RIGHTS
        );
        (
            u32::from_be_bytes(frame[8..12].try_into().unwrap()),
            u32::from_be_bytes(frame[12..16].try_into().unwrap()),
        )
    }

    /// Through `register_subscription`, not `handle_client_blocking`: nothing
    /// reaches `reeval_access_rights` on that driver once a channel exists
    /// (HOST_NAME and CLIENT_NAME are refused after the first channel, and it
    /// has no ACF-reload listener), so this pins its link, not the wire.
    // RTEMS-EXEC-MODEL-ALLOW(5): all five run and pass under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn an_access_change_reaches_a_monitor_on_its_channel() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("AR:VAL", EpicsValue::Double(1.5)).await.unwrap();
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(ACF).unwrap(),
        )));
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        state.update_identity(|id| id.user = UserIdentity::Claimed("ops".into()));
        let (outbox, mut drain) = crate::server::outbox::channel();
        let peer: SocketAddr = "127.0.0.1:55990".parse().unwrap();

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let name = pad_string("AR:VAL");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x1234;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        for (hdr, payload) in [(version, Vec::new()), (create, name)] {
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
        }
        let sid = *state.channels.keys().next().unwrap();

        let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
        add.data_type = epics_base_rs::types::DBR_DOUBLE;
        add.count = 1;
        add.cid = sid;
        add.available = 0xAB;
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let Ok(SubscriptionOutcome::Installed { .. }) =
            register_subscription(&add, &mon_info, &mut state, &outbox)
        else {
            panic!("EVENT_ADD refused");
        };
        let _ = frames(&mut drain);
        assert_eq!(next_event(&state), Some((false, 1.5)), "initial value");

        // Revoke: AR 0, then one post, delivered as `no_read_access_event`.
        state.update_identity(|id| id.user = UserIdentity::Claimed("nobody".into()));
        reeval_access_rights(&mut state, &outbox);
        let out = frames(&mut drain);
        assert_eq!(out.len(), 1);
        assert_eq!(access_rights(&out[0]), (0x1234, 0));
        assert_eq!(
            next_event(&state),
            Some((true, 1.5)),
            "the revoke's single post"
        );

        // Restore: AR 3, then the current value.
        state.update_identity(|id| id.user = UserIdentity::Claimed("ops".into()));
        reeval_access_rights(&mut state, &outbox);
        let out = frames(&mut drain);
        assert_eq!(out.len(), 1);
        assert_eq!(access_rights(&out[0]), (0x1234, 3));
        assert_eq!(next_event(&state), Some((false, 1.5)), "the restore frame");
        assert_eq!(next_event(&state), None);
    }
    /// C `read_reply` checks `asCheckGet` under `SEND_LOCK`
    /// (`camessage.c:493-530`), the lock `access_rights_reply` sends under:
    /// an update waiting for room in the send buffer while read access is
    /// revoked goes out as `no_read_access_event`, not as a value behind the
    /// no-read notice.
    #[epics_macros_rs::epics_test]
    async fn a_revocation_during_a_delivery_puts_no_value_after_the_no_read_notice() {
        use crate::protocol::{CA_PROTO_ECHO, CA_PROTO_EVENT_ADD};
        use crate::server::outbox::MONITOR_CREDIT;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("AR:VAL", EpicsValue::Double(1.5)).await.unwrap();
        db.acf().store(Some(Arc::new(
            epics_base_rs::server::access_security::parse_acf(ACF).unwrap(),
        )));
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        state.update_identity(|id| id.user = UserIdentity::Claimed("ops".into()));
        let (outbox, mut drain) = crate::server::outbox::channel();
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let name = pad_string("AR:VAL");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x1234;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        for (hdr, payload) in [(version, Vec::new()), (create, name)] {
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                "127.0.0.1:55992".parse().unwrap(),
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
        }
        let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
        add.data_type = epics_base_rs::types::DBR_DOUBLE;
        add.count = 1;
        add.cid = *state.channels.keys().next().unwrap();
        add.available = 0xAB;
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let Ok(SubscriptionOutcome::Installed { .. }) =
            register_subscription(&add, &mon_info, &mut state, &outbox)
        else {
            panic!("EVENT_ADD refused");
        };
        assert_eq!(next_event(&state), Some((false, 1.5)), "initial value");
        let mut wire = frames(&mut drain);

        // The client has stopped reading: the send buffer is full.
        for _ in 0..MONITOR_CREDIT {
            let credit = outbox.reserve().await;
            outbox.push_with(CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec(), credit);
        }
        db.find_pv("AR:VAL")
            .expect("added")
            .set(EpicsValue::Double(2.5))
            .expect("a value of the PV's type");
        let events = state.event_user();
        let Some(CircuitEvent::Event { context, event, .. }) =
            std::future::poll_fn(|cx| events.poll_next(cx)).now_or_never()
        else {
            panic!("the update is queued");
        };
        let m = context
            .downcast_ref::<CircuitMonitor>()
            .expect("a CA monitor");
        let mut delivery = Box::pin(crate::server::monitor::deliver_monitor_event(
            m,
            event,
            &outbox,
            CA_MINOR_VERSION,
        ));
        assert!(
            futures_util::poll!(delivery.as_mut()).is_pending(),
            "the update waits for room"
        );

        state.update_identity(|id| id.user = UserIdentity::Claimed("nobody".into()));
        reeval_access_rights(&mut state, &outbox);
        wire.extend(frames(&mut drain));
        assert!(futures_util::poll!(delivery.as_mut()).is_ready());
        wire.extend(frames(&mut drain));

        let cmmd = |f: &[u8]| u16::from_be_bytes([f[0], f[1]]);
        let after: Vec<_> = wire
            .iter()
            .skip_while(|f| cmmd(f) != CA_PROTO_ACCESS_RIGHTS || access_rights(f) != (0x1234, 0))
            .collect();
        assert!(!after.is_empty(), "the no-read notice is sent");
        let statuses: Vec<u32> = after
            .iter()
            .filter(|f| cmmd(f) == CA_PROTO_EVENT_ADD)
            .map(|f| u32::from_be_bytes(f[8..12].try_into().unwrap()))
            .collect();
        assert_eq!(statuses, [ECA_NORDACCESS]);
    }

    /// The two ways a queued update reaches a client.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Driver {
        Async,
        Blocking,
    }

    /// What a client is sent, as it reads it.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Told {
        Rights(u32),
        Value(f64),
        NoReadAccess,
        PutRefused,
    }

    /// One monitor on `pv`, with the three steps of an access change taken one
    /// by one: the rights in force, the circuit's look at them and the
    /// delivery of what is queued.
    struct OneMonitor {
        driver: Driver,
        db: Arc<PvDatabase>,
        pv: &'static str,
        state: ClientState,
        outbox: Outbox,
        drain: crate::server::outbox::OutboxDrain,
    }

    const PVS: [&str; 2] = ["AR:SIMPLE", "AR:REC"];
    const RELAY: &str = "AR:RELAY";
    const RIGHTS_ACF: &str = "UAG(ops) { ops }\nUAG(readers) { ops, reader }\nASG(DEFAULT) {\n    RULE(1, READ) { UAG(readers) }\n    RULE(1, WRITE) { UAG(ops) }\n}\n";

    impl OneMonitor {
        /// Subscribed as `ops`, who may read and write, with the first value
        /// of 1.5 delivered.
        async fn on(driver: Driver, pv: &'static str) -> Self {
            let mut m = Self::opened_as("ops", driver, pv).await;
            m.deliver().await;
            m
        }

        /// Subscribed as `name`, with the first event still queued.
        async fn opened_as(name: &str, driver: Driver, pv: &'static str) -> Self {
            use epics_base_rs::server::records::ai::AiRecord;
            let db = Arc::new(PvDatabase::new());
            db.add_pv("AR:SIMPLE", EpicsValue::Double(1.5))
                .await
                .unwrap();
            db.add_record("AR:REC", Box::new(AiRecord::new(1.5)))
                .await
                .unwrap();
            db.add_simple_pv(
                epics_base_rs::server::pv::ProcessVariable::new(RELAY, EpicsValue::Double(1.5))
                    .relaying(),
            )
            .unwrap();
            db.acf().store(Some(Arc::new(
                epics_base_rs::server::access_security::parse_acf(RIGHTS_ACF).unwrap(),
            )));
            let (outbox, drain) = crate::server::outbox::channel();
            let mut m = OneMonitor {
                driver,
                pv,
                state: ClientState::new(5064, db.clone(), None, ServerCaps::from_env()),
                db,
                outbox,
                drain,
            };
            m.user(name);
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            let name = pad_string(pv);
            let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
            create.cid = 0x1234;
            create.available = CA_MINOR_VERSION as u32;
            create.postsize = name.len() as u16;
            for (hdr, payload) in [(version, Vec::new()), (create, name)] {
                dispatch_message(
                    &hdr,
                    &payload,
                    &mut m.state,
                    &m.db,
                    &m.outbox,
                    "127.0.0.1:55993".parse().unwrap(),
                    None,
                    SubscriptionDelivery::HandOff,
                )
                .await
                .unwrap();
            }
            m.subscribe(0xAB);
            let _ = frames(&mut m.drain);
            m
        }

        fn sid(&self) -> u32 {
            *self.state.channels.keys().next().unwrap()
        }

        fn subscribe(&mut self, sub_id: u32) {
            let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
            add.data_type = epics_base_rs::types::DBR_DOUBLE;
            add.count = 1;
            add.cid = self.sid();
            add.available = sub_id;
            let mut mon_info = vec![0u8; 16];
            mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
            let Ok(SubscriptionOutcome::Installed { .. }) =
                register_subscription(&add, &mon_info, &mut self.state, &self.outbox)
            else {
                panic!("EVENT_ADD refused");
            };
        }

        /// A put of 9.0 by this client, by `cmmd`.
        async fn put(&mut self, cmmd: u16) -> Vec<Told> {
            let mut put = CaHeader::new(cmmd);
            put.data_type = epics_base_rs::types::DBR_DOUBLE;
            put.count = 1;
            put.cid = self.sid();
            put.available = 7;
            put.postsize = 8;
            dispatch_message(
                &put,
                &9.0f64.to_be_bytes(),
                &mut self.state,
                &self.db,
                &self.outbox,
                "127.0.0.1:55993".parse().unwrap(),
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
            self.told()
        }

        /// Puts `name`'s rights in force, which the circuit has yet to look at.
        fn user(&mut self, name: &str) {
            self.state
                .update_identity(|id| id.user = UserIdentity::Claimed(name.into()));
        }

        fn look(&mut self) -> Vec<Told> {
            reeval_access_rights(&mut self.state, &self.outbox);
            self.told()
        }

        fn told(&mut self) -> Vec<Told> {
            let word = |f: &[u8], at: usize| u32::from_be_bytes(f[at..at + 4].try_into().unwrap());
            frames(&mut self.drain)
                .iter()
                .map(|f| match u16::from_be_bytes([f[0], f[1]]) {
                    CA_PROTO_ACCESS_RIGHTS => Told::Rights(word(f, 12)),
                    CA_PROTO_EVENT_ADD if word(f, 8) == ECA_NORMAL => {
                        Told::Value(f64::from_be_bytes(f[16..24].try_into().unwrap()))
                    }
                    CA_PROTO_EVENT_ADD if word(f, 8) == ECA_NORDACCESS => Told::NoReadAccess,
                    CA_PROTO_WRITE_NOTIFY if word(f, 8) == ECA_NOWTACCESS => Told::PutRefused,
                    CA_PROTO_ERROR if word(f, 12) == ECA_NOWTACCESS => Told::PutRefused,
                    _ => panic!("unexpected frame {f:?}"),
                })
                .collect()
        }

        async fn post(&self, value: f64) {
            self.db
                .put_pv_and_post(self.pv, EpicsValue::Double(value))
                .await
                .unwrap();
        }

        /// Delivers what is queued, as this driver does.
        async fn deliver(&mut self) -> Vec<Told> {
            let events = self.state.event_user();
            let mut told = Vec::new();
            while let Some(CircuitEvent::Event { context, event, .. }) =
                std::future::poll_fn(|cx| events.poll_next(cx)).now_or_never()
            {
                let m = context
                    .downcast_ref::<CircuitMonitor>()
                    .expect("a CA monitor");
                let minor = self.state.client_minor_version();
                match (self.driver, &m.target) {
                    (Driver::Blocking, _) => {
                        let mut sent = Collected::default();
                        deliver_update(m, std::borrow::Cow::Owned(event), &mut sent, minor);
                        if !sent.0.is_empty() {
                            self.outbox.push(sent.0);
                        }
                    }
                    (Driver::Async, ChannelTarget::SimplePv(_)) => {
                        crate::server::monitor::deliver_monitor_event(m, event, &self.outbox, minor)
                            .await
                    }
                    (Driver::Async, ChannelTarget::RecordField { .. }) => {
                        deliver_record_field_event(m, event, &self.outbox, minor).await
                    }
                }
                told.extend(self.told());
            }
            told
        }

        /// Queues an update of 2.0 and delivers it while nobody may read, with
        /// the circuit yet to look at the change.
        async fn told_no_access(driver: Driver, pv: &'static str) -> Self {
            let mut m = Self::on(driver, pv).await;
            m.post(2.0).await;
            m.user("nobody");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m
        }

        /// Looks and deliveries with nothing changed send nothing.
        async fn quiet(&mut self) {
            for _ in 0..2 {
                assert_eq!(self.look(), [], "{:?} {}", self.driver, self.pv);
                assert_eq!(self.deliver().await, [], "{:?} {}", self.driver, self.pv);
            }
        }
    }

    fn drivers_and_pvs() -> impl Iterator<Item = (Driver, &'static str)> {
        [Driver::Async, Driver::Blocking]
            .into_iter()
            .flat_map(|driver| PVS.map(|pv| (driver, pv)))
    }

    /// C `asComputePvt` calls `casAccessRightsCB` on a change of the level
    /// alone, and that posts one event to every monitor of the channel,
    /// whichever right moved.
    #[epics_macros_rs::epics_test]
    async fn each_change_of_the_rights_posts_one_event_to_every_monitor() {
        const LEVELS: [(&str, u32, Told); 3] = [
            ("nobody", 0, Told::NoReadAccess),
            ("reader", 1, Told::Value(1.5)),
            ("ops", 3, Told::Value(1.5)),
        ];
        for (driver, pv) in drivers_and_pvs() {
            for (from, had, _) in LEVELS {
                for (to, rights, word) in LEVELS.into_iter().filter(|&(to, ..)| to != from) {
                    let mut m = OneMonitor::opened_as(from, driver, pv).await;
                    m.subscribe(0xAC);
                    assert_eq!(m.deliver().await.len(), 2, "the first events");
                    m.quiet().await;
                    m.user(to);
                    let what = format!("{had} to {rights}, {driver:?} {pv}");
                    assert_eq!(m.look(), [Told::Rights(rights)], "{what}");
                    assert_eq!(m.deliver().await, [word; 2], "{what}");
                    m.quiet().await;
                }
            }
        }
    }

    /// The write right goes and is back before the circuit looks. A put
    /// refused in between leaves the client to be told what the record holds,
    /// as the event of C's grant does; without one it noticed nothing.
    #[epics_macros_rs::epics_test]
    async fn a_put_refused_in_a_loss_no_look_saw_is_followed_by_an_event() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.user("reader");
            m.user("ops");
            m.quiet().await;
            for cmmd in [CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY] {
                m.user("reader");
                assert_eq!(m.put(cmmd).await, [Told::PutRefused], "{driver:?} {pv}");
                m.user("ops");
                assert_eq!(m.look(), [], "the rights last sent are in force");
                assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
                m.quiet().await;
            }
        }
    }

    /// What the PV relays posts the event of a write right that moved.
    #[epics_macros_rs::epics_test]
    async fn a_relay_posts_no_event_for_the_write_right() {
        for driver in [Driver::Async, Driver::Blocking] {
            let mut m = OneMonitor::on(driver, RELAY).await;
            for (to, rights) in [("reader", 1), ("ops", 3)] {
                m.user(to);
                assert_eq!(m.look(), [Told::Rights(rights)], "{driver:?}");
                m.quiet().await;
            }
            m.user("reader");
            assert_eq!(m.put(CA_PROTO_WRITE).await, [Told::PutRefused]);
            m.user("ops");
            m.quiet().await;
        }
    }

    /// The events of the loss and of the return, and none for the refusal.
    #[epics_macros_rs::epics_test]
    async fn a_put_refused_in_a_loss_a_look_saw_adds_no_event() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.user("reader");
            assert_eq!(m.put(CA_PROTO_WRITE).await, [Told::PutRefused]);
            assert_eq!(m.look(), [Told::Rights(1)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            assert_eq!(m.put(CA_PROTO_WRITE).await, [Told::PutRefused]);
            m.quiet().await;
            m.user("ops");
            assert_eq!(m.look(), [Told::Rights(3)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// C `casAccessRightsCB` runs on every change, so its grant posts the
    /// value again however soon it follows the revoke. The circuit here looks
    /// once, after both: the rights compare equal and only the denial the
    /// delivery sent in between tells that the client is owed the value.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_told_no_access_between_a_revoke_and_its_grant_gets_the_value() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.user("ops");
            assert_eq!(m.look(), [], "the rights last sent are in force");
            assert_eq!(m.look(), [], "a second look owes no second value");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// An update delivered after the grant has already told the client.
    #[epics_macros_rs::epics_test]
    async fn an_update_delivered_after_the_grant_leaves_nothing_owed() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.user("ops");
            m.post(3.0).await;
            assert_eq!(m.deliver().await, [Told::Value(3.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// The grant may leave the write right behind.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_told_no_access_gets_the_value_when_only_reading_comes_back() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.user("reader");
            assert_eq!(m.look(), [Told::Rights(1)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// A revoke and grant over before the delivery told the client nothing, so
    /// it is sent the queued update alone.
    #[epics_macros_rs::epics_test]
    async fn a_revoke_and_grant_before_the_delivery_send_only_the_update() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.post(2.0).await;
            m.user("nobody");
            m.user("ops");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// A grant the circuit sees apart from the revoke posts the value once,
    /// not once for the rights and once for the denial.
    #[epics_macros_rs::epics_test]
    async fn a_grant_after_a_seen_revoke_sends_the_value_once() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.quiet().await;
            m.user("nobody");
            assert_eq!(m.look(), [Told::Rights(0)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.quiet().await;
            m.user("ops");
            assert_eq!(m.look(), [Told::Rights(3)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// A grant revoked before the circuit looked is no grant: the client gets
    /// no value until the next one.
    #[epics_macros_rs::epics_test]
    async fn a_grant_revoked_at_once_sends_no_value() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.user("ops");
            m.user("nobody");
            assert_eq!(m.look(), [Told::Rights(0)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.user("ops");
            m.user("nobody");
            m.quiet().await;
            m.user("ops");
            assert_eq!(m.look(), [Told::Rights(3)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// The value posted for a grant is delivered after another revoke: the
    /// client is told so again and is owed the value again.
    #[epics_macros_rs::epics_test]
    async fn a_value_owed_for_a_grant_stays_owed_through_another_revoke() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.user("ops");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            m.user("nobody");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.user("ops");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// C posts the denial again on every revoke. The circuit here looks once
    /// before the grant and once after the next revoke: both find no right,
    /// and only the value the delivery sent in between tells that the client
    /// is owed the denial.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_told_a_value_between_two_revokes_gets_the_denial() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.user("nobody");
            assert_eq!(m.look(), [Told::Rights(0)], "{driver:?} {pv}");
            m.user("ops");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.user("nobody");
            assert_eq!(m.look(), [], "the rights last sent are in force");
            assert_eq!(m.look(), [], "a second look owes no second denial");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.quiet().await;
            m.user("ops");
            assert_eq!(m.look(), [Told::Rights(3)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// The monitor was never disabled in a loss the circuit did not see, so an
    /// update posted in it reaches the client once the right is back.
    #[epics_macros_rs::epics_test]
    async fn an_update_posted_in_a_loss_no_look_saw_is_the_last_word() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.post(3.0).await;
            m.user("ops");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            let told = m.deliver().await;
            assert_eq!(told.last(), Some(&Told::Value(3.0)), "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_monitor_opened_without_access_is_told_so_once() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::opened_as("nobody", driver, pv).await;
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_monitor_opened_without_access_and_told_a_value_gets_the_denial() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::opened_as("nobody", driver, pv).await;
            m.user("ops");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.user("nobody");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::NoReadAccess], "{driver:?} {pv}");
            m.quiet().await;
        }
    }

    /// The monitor was disabled when the value changed, so the value it was
    /// last sent is an old one.
    #[epics_macros_rs::epics_test]
    async fn a_grant_sends_the_value_to_a_monitor_whose_last_word_was_a_value() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            m.user("nobody");
            assert_eq!(m.look(), [Told::Rights(0)], "{driver:?} {pv}");
            m.user("ops");
            assert_eq!(m.deliver().await, [Told::Value(1.5)], "{driver:?} {pv}");
            m.post(2.0).await;
            assert_eq!(m.deliver().await, [], "disabled: {driver:?} {pv}");
            assert_eq!(m.look(), [Told::Rights(3)], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;
            m.post(3.0).await;
            assert_eq!(m.deliver().await, [Told::Value(3.0)], "enabled again");
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_second_look_before_the_delivery_posts_nothing_more() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::on(driver, pv).await;
            for (user, rights, word) in [
                ("nobody", 0, Told::NoReadAccess),
                ("ops", 3, Told::Value(1.5)),
            ] {
                m.user(user);
                assert_eq!(m.look(), [Told::Rights(rights)], "{driver:?} {pv}");
                assert_eq!(m.look(), [], "{driver:?} {pv}");
                assert_eq!(m.deliver().await, [word], "{driver:?} {pv}");
                m.quiet().await;
            }
        }
    }

    /// Under EVENTS_OFF the value waits in the monitor's queue with the rest,
    /// and a queue already full of updates takes it in place of its last one.
    #[epics_macros_rs::epics_test]
    async fn the_value_owed_waits_for_events_on_and_for_a_full_queue() {
        for (driver, pv) in drivers_and_pvs() {
            let mut m = OneMonitor::told_no_access(driver, pv).await;
            m.state.event_user().flow_ctrl_on();
            m.user("ops");
            assert_eq!(m.look(), [], "{driver:?} {pv}");
            assert_eq!(m.deliver().await, [], "masked: {driver:?} {pv}");
            m.state.event_user().flow_ctrl_off();
            assert_eq!(m.deliver().await, [Told::Value(2.0)], "{driver:?} {pv}");
            m.quiet().await;

            let filled = |looks: bool| async move {
                let mut m = OneMonitor::told_no_access(driver, pv).await;
                for value in 0..1000 {
                    m.post(f64::from(value)).await;
                }
                m.user("ops");
                if looks {
                    assert_eq!(m.look(), [], "{driver:?} {pv}");
                }
                m.deliver().await
            };
            let updates = filled(true).await;
            assert_eq!(updates.last(), Some(&Told::Value(999.0)), "{driver:?} {pv}");
            assert_eq!(updates, filled(false).await, "{driver:?} {pv}");
        }
    }

    /// `host_name_action` stores the HOST_NAME bytes as sent, and asCompute
    /// compares a HAG host with them byte for byte.
    #[tokio::test]
    async fn a_non_utf8_host_name_reaches_the_acf_check_byte_for_byte() {
        use epics_base_rs::server::access_security::{AccessLevel, parse_acf};
        let db = Arc::new(PvDatabase::new());
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, _drain) = crate::server::outbox::channel();
        let payload = b"h\xff\0\0\0\0\0\0".to_vec();
        let mut hdr = CaHeader::new(CA_PROTO_HOST_NAME);
        hdr.postsize = payload.len() as u16;
        dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            "127.0.0.1:55991".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
        assert_eq!(state.identity().hostname.as_bytes(), b"h\xff");
        let access = |acf: &[u8]| {
            CircuitRights::access_for_asg(&parse_acf(acf).unwrap(), "DEFAULT", 0, &state.identity())
                .0
        };
        let rule = b"ASG(DEFAULT) {\n    RULE(1, WRITE) { HAG(hs) }\n}\n";
        let exact = [b"HAG(hs) { \"h\xff\" }\n".as_slice(), rule].concat();
        let lossy = [b"HAG(hs) { \"h\xef\xbf\xbd\" }\n".as_slice(), rule].concat();
        assert_eq!(access(&exact), AccessLevel::ReadWrite);
        assert_eq!(access(&lossy), AccessLevel::NoAccess);
    }

    /// `search_reply_tcp` looks the name up by its bytes (camessage.c:2254),
    /// so `a\xff` does not find a PV named `a\u{FFFD}`.
    #[tokio::test]
    async fn a_non_utf8_tcp_search_name_is_not_decoded_lossily() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("a\u{FFFD}", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, mut drain) = crate::server::outbox::channel();
        for (name, want) in [
            ("a\u{FFFD}".as_bytes(), CA_PROTO_SEARCH),
            (b"a\xff".as_slice(), CA_PROTO_NOT_FOUND),
        ] {
            let mut payload = name.to_vec();
            payload.resize(name.len().next_multiple_of(8) + 8, 0);
            let mut hdr = CaHeader::new(CA_PROTO_SEARCH);
            hdr.postsize = payload.len() as u16;
            hdr.data_type = CA_DO_REPLY;
            hdr.count = CA_MINOR_VERSION;
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                "127.0.0.1:55991".parse().unwrap(),
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
            let out = frames(&mut drain);
            assert_eq!(out.len(), 1, "{name:?}");
            assert_eq!(u16::from_be_bytes([out[0][0], out[0][1]]), want, "{name:?}");
        }
    }

    #[tokio::test]
    async fn a_non_utf8_client_name_reaches_the_acf_check_byte_for_byte() {
        use epics_base_rs::server::access_security::{AccessLevel, parse_acf};
        // The member is what a lossy decode of the name would produce.
        let acf =
            "UAG(ops) { \"op\u{fffd}\" }\nASG(DEFAULT) {\n    RULE(1, WRITE) { UAG(ops) }\n}\n";
        let db = Arc::new(PvDatabase::new());
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, _drain) = crate::server::outbox::channel();
        let payload = b"op\xff\0\0\0\0\0".to_vec();
        let mut hdr = CaHeader::new(CA_PROTO_CLIENT_NAME);
        hdr.postsize = payload.len() as u16;
        dispatch_message(
            &hdr,
            &payload,
            &mut state,
            &db,
            &outbox,
            "127.0.0.1:55991".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
        assert_eq!(state.identity().username(), b"op\xff");
        assert_eq!(
            CircuitRights::access_for_asg(
                &parse_acf(acf).unwrap(),
                "DEFAULT",
                0,
                &state.identity()
            )
            .0,
            AccessLevel::NoAccess
        );
        // The member spelled with the same bytes is the one that matches.
        let exact: &[u8] =
            b"UAG(ops) { \"op\xff\" }\nASG(DEFAULT) {\n    RULE(1, WRITE) { UAG(ops) }\n}\n";
        assert_eq!(
            CircuitRights::access_for_asg(
                &parse_acf(exact).unwrap(),
                "DEFAULT",
                0,
                &state.identity()
            )
            .0,
            AccessLevel::ReadWrite
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_token_no_verifier_reads_is_not_the_user_name() {
        let db = Arc::new(PvDatabase::new());
        for (name, want) in [
            ("cap:payload.signature", &b"unverified"[..]),
            ("cap:", b"unverified"),
            ("cap", b"cap"),
            ("Cap:x", b"Cap:x"),
        ] {
            let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
            let (outbox, _drain) = crate::server::outbox::channel();
            let payload = pad_string(name);
            let mut hdr = CaHeader::new(CA_PROTO_CLIENT_NAME);
            hdr.postsize = payload.len() as u16;
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                "127.0.0.1:55991".parse().unwrap(),
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
            assert_eq!(state.identity().username(), want, "{name}");
        }
    }
}

#[cfg(all(test, feature = "cap-tokens"))]
mod cap_token_identity_tests {
    use super::*;
    use crate::cap_token::{ChannelBinding, TokenIssuer, TokenVerifier};
    use epics_base_rs::server::access_security::parse_acf;

    const NAME_AND_TOKEN: &str = "UAG(admins) { admin }\nASG(DEFAULT) {\n    RULE(1, READ)\n    \
        RULE(1, WRITE) { UAG(admins) METHOD(\"cap-token\") AUTHORITY(\"iss1\") }\n}\n";
    const ANY_TOKEN: &str =
        "ASG(DEFAULT) {\n    RULE(1, READ)\n    RULE(1, WRITE) { METHOD(\"cap-token\") }\n}\n";
    const CERT: &str = "ASG(DEFAULT) {\n    RULE(1, READ)\n    \
        RULE(1, WRITE) { METHOD(\"x509\") AUTHORITY(\"CN=site-ca\") }\n}\n";
    const RO: u32 = 1;
    const RW: u32 = 3;

    /// The rights an mTLS peer is sent for a channel it creates after giving
    /// `names` in turn. `{bob}` and `{admin}` stand for tokens issued to them.
    async fn rights_after(acf: &str, names: &[&str]) -> u32 {
        let issuer = TokenIssuer::generate("iss1");
        let mut verifier = TokenVerifier::new();
        verifier.trust("iss1", issuer.verifying_key());
        let binding = ChannelBinding::from_peer_cert_der(b"peer");
        let token = |sub| issuer.issue(sub, &[], 3600, "ioc", Some(&binding));

        let db = Arc::new(PvDatabase::new());
        db.add_pv("CT:VAL", EpicsValue::Double(1.5)).await.unwrap();
        db.acf().store(Some(Arc::new(parse_acf(acf).unwrap())));
        let peer: SocketAddr = "127.0.0.1:55993".parse().unwrap();
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        state.apply_connection_identity(peer, Some("opi".into()), Some("CN=site-ca".into()));
        state.cap_token_verifier = Some(Arc::new(verifier));
        state.tls_channel_binding = Some(binding);
        let (outbox, mut drain) = crate::server::outbox::channel();

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let mut requests = vec![(version, Vec::new())];
        for name in names {
            let name = match *name {
                "{bob}" => token("bob"),
                "{admin}" => token("admin"),
                plain => plain.to_owned(),
            };
            requests.push((CaHeader::new(CA_PROTO_CLIENT_NAME), pad_string(&name)));
        }
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 7;
        create.available = CA_MINOR_VERSION as u32;
        requests.push((create, pad_string("CT:VAL")));
        for (mut hdr, payload) in requests {
            hdr.postsize = payload.len() as u16;
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
        }
        let sent = drain.take().sent_bytes();
        let rights = sent
            .as_chunks::<16>()
            .0
            .iter()
            .find(|f| f[..2] == CA_PROTO_ACCESS_RIGHTS.to_be_bytes())
            .expect("ACCESS_RIGHTS precedes the CREATE_CHAN reply");
        u32::from_be_bytes(rights[12..16].try_into().unwrap())
    }

    #[epics_macros_rs::epics_test]
    async fn a_token_vouches_for_its_own_subject_only() {
        for (names, want) in [
            (&["{admin}"][..], RW),
            (&["admin"], RO),
            (&["{bob}"], RO),
            (&["{bob}", "admin"], RO),
            (&["{admin}", "admin"], RO),
            (&["{bob}", "{admin}"], RW),
            (&["{admin}", "{bob}"], RO),
        ] {
            assert_eq!(rights_after(NAME_AND_TOKEN, names).await, want, "{names:?}");
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_refused_token_drops_the_one_before_it() {
        assert_eq!(rights_after(ANY_TOKEN, &["{bob}"]).await, RW);
        assert_eq!(rights_after(ANY_TOKEN, &["{bob}", "cap:bad"]).await, RO);
    }

    #[epics_macros_rs::epics_test]
    async fn a_plain_name_after_a_token_is_back_on_the_certificate() {
        assert_eq!(rights_after(CERT, &["{bob}"]).await, RO);
        assert_eq!(rights_after(CERT, &["{bob}", "bob"]).await, RW);
    }
}

#[cfg(test)]
mod unrouted_command_tests {
    use super::*;
    use epics_base_rs::server::database::PvDatabase;

    /// The `_` arm answers with the frame the receive gate sends for an
    /// illegal opcode, which `an_illegal_command_names_the_damaged_request`
    /// pins against softIoc, and ends the circuit.
    #[tokio::test]
    async fn an_unrouted_command_is_answered_as_bad_tcp_cmd_action() {
        let db = Arc::new(PvDatabase::new());
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        state.minor.set(13);
        let (outbox, mut drain) = crate::server::outbox::channel();
        let mut hdr = CaHeader::new(5);
        hdr.cid = 7;
        hdr.available = 9;
        let res = dispatch_message(
            &hdr,
            &[],
            &mut state,
            &db,
            &outbox,
            "127.0.0.1:55991".parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await;
        assert!(res.is_err());
        let frames: Vec<Vec<u8>> =
            std::iter::from_fn(|| drain.try_next().map(|f| f.to_vec())).collect();
        assert_eq!(
            frames,
            [build_ca_error_frame(
                &hdr,
                ECA_INTERNAL,
                0xFFFF_FFFF,
                "invalid (damaged?) request code from TCP",
                13
            )]
        );
    }

    /// Both drivers route every opcode they have no shortcut for here, so a
    /// legal one reaching the `_` arm would cost its peer the circuit.
    // RTEMS-EXEC-MODEL-ALLOW(1): measured — passes under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn every_legal_tcp_command_has_an_arm() {
        let db = Arc::new(PvDatabase::new());
        let diag = crate::protocol::BAD_TCP_COMMAND_DIAGNOSTIC.as_bytes();
        let mut refused = Vec::new();
        for cmmd in (0..=u16::MAX).filter(|&c| c == 5 || crate::protocol::is_legal_tcp_command(c)) {
            let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
            state.minor.set(13);
            let (outbox, mut drain) = crate::server::outbox::channel();
            let _ = dispatch_message(
                &CaHeader::new(cmmd),
                &[],
                &mut state,
                &db,
                &outbox,
                "127.0.0.1:55991".parse().unwrap(),
                None,
                SubscriptionDelivery::HandOff,
            )
            .await;
            if std::iter::from_fn(|| drain.try_next().map(|f| f.to_vec()))
                .any(|f| f.windows(diag.len()).any(|w| w == diag))
            {
                refused.push(cmmd);
            }
        }
        // 5 is unrouted, the case that shows the check can see a refusal.
        assert_eq!(refused, [5]);
    }
}

#[cfg(test)]
mod access_change_tests {
    //! asLib updates a client's access before it notifies anyone
    //! (`asLibRoutines.c:1056-1059`): rsrv's checks read the new value at
    //! once (`camessage.c:2540-2551`), and the event task sends the
    //! `CA_PROTO_ACCESS_RIGHTS` ahead of its queued updates
    //! (`dbEvent.c:1051`, `:1059`).
    use super::*;
    use crate::protocol::{
        CA_MINOR_VERSION, CA_PROTO_ERROR, CA_PROTO_VERSION, ECA_NORDACCESS, ECA_NORMAL,
        ECA_NOWTACCESS, pad_string,
    };
    use epics_base_rs::server::access_security::{AcfCell, parse_acf};
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};

    const READ_WRITE: &str = "ASG(DEFAULT) {\n    RULE(1, READ)\n    RULE(1, WRITE)\n}\n";
    const READ_ONLY: &str = "ASG(DEFAULT) {\n    RULE(1, READ)\n}\n";
    const NO_ACCESS: &str = "ASG(DEFAULT) {\n    RULE(1, NONE)\n}\n";
    const PEER: &str = "127.0.0.1:55992";

    fn frames(drain: &mut crate::server::outbox::OutboxDrain) -> Vec<Vec<u8>> {
        std::iter::from_fn(|| drain.try_next().map(|f| f.to_vec())).collect()
    }

    fn word(frame: &[u8], at: usize) -> u32 {
        u32::from_be_bytes(frame[at..at + 4].try_into().unwrap())
    }

    async fn dispatch(
        state: &mut ClientState,
        db: &Arc<PvDatabase>,
        outbox: &Outbox,
        hdr: CaHeader,
        payload: &[u8],
    ) {
        dispatch_message(
            &hdr,
            payload,
            state,
            db,
            outbox,
            PEER.parse().unwrap(),
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
    }

    /// A circuit with channel cid 0x1234 open on `AR:LIVE` (1.5) under a
    /// read-write ACF, its replies drained. Returns the channel's sid.
    async fn open(
        db: &Arc<PvDatabase>,
    ) -> (
        AcfCell,
        ClientState,
        Outbox,
        crate::server::outbox::OutboxDrain,
        u32,
    ) {
        db.add_pv("AR:LIVE", EpicsValue::Double(1.5)).await.unwrap();
        let acf = db.acf().clone();
        acf.store(Some(Arc::new(parse_acf(READ_WRITE).unwrap())));
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, mut drain) = crate::server::outbox::channel();
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        dispatch(&mut state, db, &outbox, version, &[]).await;
        let name = pad_string("AR:LIVE");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x1234;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        dispatch(&mut state, db, &outbox, create, &name).await;
        let sid = *state.channels.keys().next().unwrap();
        let _ = frames(&mut drain);
        (acf, state, outbox, drain, sid)
    }

    /// Nothing re-evaluates this circuit after `asInit`, as nothing does
    /// while its event thread is stuck sending to a client that stopped
    /// reading: the checks alone must see the change.
    // RTEMS-EXEC-MODEL-ALLOW(2): both run and pass under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn a_revoked_right_is_refused_before_its_notice_is_sent() {
        let db = Arc::new(PvDatabase::new());
        let (acf, mut state, outbox, mut drain, sid) = open(&db).await;
        let mut read = CaHeader::new(CA_PROTO_READ_NOTIFY);
        read.data_type = DBR_DOUBLE;
        read.count = 1;
        read.cid = sid;
        read.available = 7;
        // The ECA status a READ_NOTIFY reply carries in its cid word.
        async fn read_status(
            state: &mut ClientState,
            db: &Arc<PvDatabase>,
            outbox: &Outbox,
            drain: &mut crate::server::outbox::OutboxDrain,
            read: CaHeader,
        ) -> u32 {
            dispatch(state, db, outbox, read, &[]).await;
            let out = frames(drain);
            assert_eq!(out.len(), 1);
            assert_eq!(
                u16::from_be_bytes([out[0][0], out[0][1]]),
                CA_PROTO_READ_NOTIFY
            );
            word(&out[0], 8)
        }

        acf.install_async(parse_acf(READ_ONLY).unwrap()).await;
        let mut write = CaHeader::new(CA_PROTO_WRITE);
        write.data_type = DBR_DOUBLE;
        write.count = 1;
        write.cid = sid;
        write.available = 1;
        write.postsize = 8;
        dispatch(&mut state, &db, &outbox, write, &42.0f64.to_be_bytes()).await;
        let out = frames(&mut drain);
        assert_eq!(out.len(), 1, "one reply to the write");
        assert_eq!(u16::from_be_bytes([out[0][0], out[0][1]]), CA_PROTO_ERROR);
        assert_eq!(word(&out[0], 12), ECA_NOWTACCESS);
        assert_eq!(
            db.find_pv("AR:LIVE").unwrap().get(),
            EpicsValue::Double(1.5)
        );
        assert_eq!(
            read_status(&mut state, &db, &outbox, &mut drain, read).await,
            ECA_NORMAL
        );

        acf.install_async(parse_acf(NO_ACCESS).unwrap()).await;
        assert_eq!(
            read_status(&mut state, &db, &outbox, &mut drain, read).await,
            ECA_NORDACCESS
        );
    }

    /// The event thread's end of the client's one send buffer, as
    /// `EventSendBuf` is.
    struct Shared(Outbox);

    impl EventSink for Shared {
        fn stage(&mut self, frame: PooledFrame) {
            self.0.push(frame);
        }
        fn send(&mut self) {}
    }

    /// An access change that lands with monitor updates queued is sent
    /// first, however many are queued.
    #[tokio::test]
    async fn an_access_change_is_sent_ahead_of_queued_updates() {
        use std::future::Future;
        let db = Arc::new(PvDatabase::new());
        let (acf, mut state, outbox, mut drain, sid) = open(&db).await;
        monitor(&mut state, &outbox, sid);
        // The initial value, then two updates.
        let pv = db.find_pv("AR:LIVE").unwrap();
        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        pv.set(EpicsValue::Double(3.0))
            .expect("a value of the PV's type");

        let (access_tx, access) = broadcast::channel(4);
        acf.install_async(parse_acf(READ_ONLY).unwrap()).await;
        access_tx.send(()).unwrap();

        let events = state.event_user();
        let sink = Shared(outbox.clone());
        let table = ClientTable {
            client: Arc::new(tokio::sync::Mutex::new(state)),
            changes: table_changes(db.pv_destroyed_events(), access),
            outbox,
            peer: PEER.parse().unwrap(),
        };
        let (task_tx, task_rx) = mpsc::unbounded_channel();
        let mut task = std::pin::pin!(run_event_task(
            events,
            task_rx,
            table,
            sink,
            CircuitMinor::new(CA_MINOR_VERSION),
        ));
        // Run the event thread until it waits.
        assert!(
            task.as_mut()
                .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
                .is_pending()
        );
        let sent: Vec<u16> = frames(&mut drain)
            .iter()
            .map(|frame| u16::from_be_bytes([frame[0], frame[1]]))
            .collect();
        assert_eq!(sent.first(), Some(&CA_PROTO_ACCESS_RIGHTS), "{sent:?}");
        assert!(
            sent.len() > 1 && sent[1..].iter().all(|&c| c == CA_PROTO_EVENT_ADD),
            "the queued updates follow: {sent:?}"
        );
        drop(task_tx);
        task.await;
    }

    /// Makes the write right of simple PV `name` turn over at each look, so
    /// that every walk of a circuit's channel table sends one
    /// `CA_PROTO_ACCESS_RIGHTS`: no write at the first, write at the second.
    /// `at_walk` runs in the walk it is given the number of. Returns the walks
    /// so far.
    fn turn_over_at_each_walk(
        db: &PvDatabase,
        name: &str,
        at_walk: impl Fn(usize) + Send + Sync + 'static,
    ) -> Arc<std::sync::atomic::AtomicUsize> {
        let walks = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let counted = walks.clone();
        db.find_pv(name)
            .unwrap()
            .set_access_hook(Arc::new(move |_, _| {
                let walk = counted.fetch_add(1, Ordering::SeqCst) + 1;
                at_walk(walk);
                epics_base_rs::server::pv::AccessDecision {
                    read: true,
                    write: walk.is_multiple_of(2),
                }
            }));
        walks
    }

    /// Opens a channel on a new simple PV `name`, its replies drained.
    async fn open_another(
        state: &mut ClientState,
        db: &Arc<PvDatabase>,
        outbox: &Outbox,
        drain: &mut crate::server::outbox::OutboxDrain,
        name: &str,
    ) {
        db.add_pv(name, EpicsValue::Double(0.0)).await.unwrap();
        let payload = pad_string(name);
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x5678;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = payload.len() as u16;
        dispatch(state, db, outbox, create, &payload).await;
        let _ = frames(drain);
    }

    fn monitor(state: &mut ClientState, outbox: &Outbox, sid: u32) {
        let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
        add.data_type = DBR_DOUBLE;
        add.count = 1;
        add.cid = sid;
        add.available = 0xAB;
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        assert!(matches!(
            register_subscription(&add, &mon_info, state, outbox),
            Ok(SubscriptionOutcome::Installed { .. })
        ));
    }

    /// Runs the event thread of `state`'s circuit until it waits, and returns
    /// the commands it sent.
    fn event_thread_sends(
        db: &Arc<PvDatabase>,
        state: ClientState,
        access: broadcast::Receiver<()>,
        sink: impl EventSink,
        outbox: Outbox,
        drain: &mut crate::server::outbox::OutboxDrain,
    ) -> Vec<u16> {
        let changes = table_changes(db.pv_destroyed_events(), access);
        let (waits, sent) = run_event_thread(state, changes, sink, outbox, drain, false);
        assert!(waits, "the event thread ended after {sent:?}");
        sent
    }

    /// Runs the event thread of `state`'s circuit, the client `leaving` or not,
    /// and returns whether it waits and the commands it sent.
    fn run_event_thread(
        state: ClientState,
        changes: TableChanges,
        sink: impl EventSink,
        outbox: Outbox,
        drain: &mut crate::server::outbox::OutboxDrain,
        leaving: bool,
    ) -> (bool, Vec<u16>) {
        use std::future::Future;
        let events = state.event_user();
        let table = ClientTable {
            client: Arc::new(tokio::sync::Mutex::new(state)),
            changes,
            outbox,
            peer: PEER.parse().unwrap(),
        };
        let (task_tx, task_rx) = mpsc::unbounded_channel();
        let _task_tx = (!leaving).then_some(task_tx);
        let task = std::pin::pin!(tokio::task::unconstrained(run_event_task(
            events,
            task_rx,
            table,
            sink,
            CircuitMinor::new(CA_MINOR_VERSION),
        )));
        let waits = task
            .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
            .is_pending();
        let sent = frames(drain)
            .iter()
            .map(|frame| u16::from_be_bytes([frame[0], frame[1]]))
            .collect();
        (waits, sent)
    }

    /// Rights that change during each walk of the channel table leave the
    /// event thread its queue between two walks.
    // RTEMS-EXEC-MODEL-ALLOW(8): all eight run and pass under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn rights_that_keep_changing_leave_the_event_thread_its_queue() {
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, sid) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;
        monitor(&mut state, &outbox, sid);
        db.find_pv("AR:LIVE")
            .unwrap()
            .set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk < 4 {
                access_tx.send(()).unwrap();
            }
        });
        let sink = Shared(outbox.clone());
        assert_eq!(
            event_thread_sends(&db, state, access, sink, outbox, &mut drain),
            [
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_EVENT_ADD,
                CA_PROTO_EVENT_ADD,
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_ACCESS_RIGHTS,
            ],
        );
    }

    /// Posts an update of AR:LIVE for each one framed, as many as are left.
    struct Posting(Shared, Arc<PvDatabase>, usize);

    impl EventSink for Posting {
        fn stage(&mut self, frame: PooledFrame) {
            if frame[..2] == CA_PROTO_EVENT_ADD.to_be_bytes() && self.2 > 0 {
                self.2 -= 1;
                self.1
                    .find_pv("AR:LIVE")
                    .unwrap()
                    .set(EpicsValue::Double(self.2 as f64))
                    .expect("a value of the PV's type");
            }
            self.0.stage(frame);
        }
        fn send(&mut self) {
            self.0.send();
        }
    }

    /// Updates posted as fast as they are framed do not hold back a rights
    /// change that waits for the queue's turn.
    #[tokio::test]
    async fn updates_that_keep_coming_leave_the_event_thread_its_walks() {
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, sid) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;
        monitor(&mut state, &outbox, sid);

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk < 2 {
                access_tx.send(()).unwrap();
            }
        });
        let sink = Posting(Shared(outbox.clone()), db.clone(), 20);
        let sent = event_thread_sends(&db, state, access, sink, outbox, &mut drain);
        assert_eq!(
            sent[..3],
            [
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_EVENT_ADD,
                CA_PROTO_ACCESS_RIGHTS
            ],
            "{sent:?}"
        );
        assert_eq!(sent.len(), 23, "{sent:?}");
    }

    /// Nor with more monitors than one queue takes, when the updates in the
    /// second wait behind a first that never runs empty; and neither do they
    /// hold back the `CA_PROTO_SERVER_DISCONN` of a PV that went.
    #[tokio::test]
    async fn updates_on_two_queues_leave_the_event_thread_its_walks() {
        use epics_base_rs::server::event_queue::{event_que_size, events_per_que};
        use futures_util::FutureExt;
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, sid) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:GONE").await;
        for _ in 0..events_per_que() + 4 {
            monitor(&mut state, &outbox, sid);
        }

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        let of = db.clone();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk == 1 {
                of.remove_simple_pv("AR:GONE")
                    .now_or_never()
                    .expect("nothing to wait for")
                    .expect("was there");
                access_tx.send(()).unwrap();
            }
        });
        // What one pass can take of a queue: its ring, renewed 16 times.
        let pass = 17 * event_que_size();
        let sink = Posting(Shared(outbox.clone()), db.clone(), 6 * pass);
        let sent = event_thread_sends(&db, state, access, sink, outbox, &mut drain);
        let at = |cmd| sent.iter().rposition(|&c| c == cmd).expect("was sent");
        assert!(sent.len() > 6 * pass, "{} frames", sent.len());
        assert!(at(CA_PROTO_ACCESS_RIGHTS) <= 2 * pass + 1);
        assert!(at(CA_PROTO_SERVER_DISCONN) <= 4 * pass + 2);
    }

    /// EVENTS_OFF ends updates that come as fast as they are framed, and
    /// nothing else: what waits for a turn goes out while an update of another
    /// queue is withheld, a put's answer with it.
    #[tokio::test]
    async fn events_off_ends_the_updates_and_nothing_else() {
        use epics_base_rs::server::event_queue::{EventUser, event_que_size, events_per_que};
        use futures_util::FutureExt;
        const QUEUED: f64 = 0.25;
        const HELD: f64 = 0.75;
        struct Withholding {
            sink: Posting,
            events: Arc<EventUser>,
            answer: Option<CaHeader>,
        }
        impl EventSink for Withholding {
            fn stage(&mut self, frame: PooledFrame) {
                assert!(!frame.ends_with(&HELD.to_be_bytes()), "withheld");
                if frame.ends_with(&QUEUED.to_be_bytes())
                    && let Some(answer) = self.answer.take()
                {
                    self.events.flow_ctrl_on();
                    self.sink
                        .1
                        .find_pv("AR:HELD")
                        .unwrap()
                        .set(EpicsValue::Double(HELD))
                        .expect("a value of the PV's type");
                    PutAnswers {
                        writer: &self.sink.0.0,
                        events: &self.events,
                    }
                    .push(answer.to_bytes().to_vec());
                }
                self.sink.stage(frame);
            }
            fn send(&mut self) {
                self.sink.send();
            }
        }
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, sid) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:HELD").await;
        let held = *state.channels.keys().find(|&&at| at != sid).unwrap();
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:GONE").await;
        for _ in 1..events_per_que() {
            monitor(&mut state, &outbox, held);
        }
        for _ in 0..4 {
            monitor(&mut state, &outbox, sid);
        }
        db.find_pv("AR:LIVE")
            .unwrap()
            .set(EpicsValue::Double(QUEUED))
            .expect("a value of the PV's type");

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        let of = db.clone();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk < 3 {
                access_tx.send(()).unwrap();
            }
            if walk == 2 {
                of.remove_simple_pv("AR:GONE")
                    .now_or_never()
                    .expect("nothing to wait for")
                    .expect("was there");
            }
        });
        let ring = event_que_size();
        let sink = Withholding {
            sink: Posting(Shared(outbox.clone()), db.clone(), 12 * ring),
            events: state.event_user(),
            answer: Some(CaHeader::new(CA_PROTO_WRITE_NOTIFY)),
        };
        let sent = event_thread_sends(&db, state, access, sink, outbox, &mut drain);
        assert!(sent.len() < 2 * ring, "{} frames", sent.len());
        for cmd in [
            CA_PROTO_ACCESS_RIGHTS,
            CA_PROTO_WRITE_NOTIFY,
            CA_PROTO_SERVER_DISCONN,
        ] {
            assert!(sent.contains(&cmd), "{cmd} in {sent:?}");
        }
    }

    /// A rights change that waits for the queue's turn is no answer owed: a
    /// put answered meanwhile is sent at once.
    #[tokio::test]
    async fn a_put_is_answered_ahead_of_the_turn_a_walk_waits_for() {
        struct Answering {
            sink: Shared,
            events: Arc<epics_base_rs::server::event_queue::EventUser>,
            answer: Option<CaHeader>,
        }
        impl EventSink for Answering {
            fn stage(&mut self, frame: PooledFrame) {
                if frame[..2] == CA_PROTO_EVENT_ADD.to_be_bytes()
                    && let Some(answer) = self.answer.take()
                {
                    PutAnswers {
                        writer: &self.sink.0,
                        events: &self.events,
                    }
                    .push(answer.to_bytes().to_vec());
                }
                self.sink.stage(frame);
            }
            fn send(&mut self) {
                self.sink.send();
            }
        }
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, sid) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;
        monitor(&mut state, &outbox, sid);
        db.find_pv("AR:LIVE")
            .unwrap()
            .set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk < 2 {
                access_tx.send(()).unwrap();
            }
        });
        let sink = Answering {
            sink: Shared(outbox.clone()),
            events: state.event_user(),
            answer: Some(CaHeader::new(CA_PROTO_WRITE_NOTIFY)),
        };
        assert_eq!(
            event_thread_sends(&db, state, access, sink, outbox, &mut drain),
            [
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_WRITE_NOTIFY,
                CA_PROTO_EVENT_ADD,
                CA_PROTO_EVENT_ADD,
                CA_PROTO_ACCESS_RIGHTS,
            ],
        );
    }

    /// Rights that change during each walk do not hold back the
    /// `CA_PROTO_SERVER_DISCONN` of a PV that went.
    #[tokio::test]
    async fn rights_that_keep_changing_do_not_hide_a_destroyed_pv() {
        use futures_util::FutureExt;
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, _) = open(&db).await;
        open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;

        let (access_tx, access) = broadcast::channel(4);
        access_tx.send(()).unwrap();
        let of = db.clone();
        turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk == 2 {
                of.remove_simple_pv("AR:LIVE")
                    .now_or_never()
                    .expect("nothing to wait for")
                    .expect("was there");
            }
            if walk < 4 {
                access_tx.send(()).unwrap();
            }
        });
        let sink = Shared(outbox.clone());
        assert_eq!(
            event_thread_sends(&db, state, access, sink, outbox, &mut drain),
            [
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_ACCESS_RIGHTS,
                CA_PROTO_SERVER_DISCONN,
                CA_PROTO_ACCESS_RIGHTS,
            ],
        );
    }

    /// A client that leaves is told of the PV that went before, and rights that
    /// keep changing do not hold up its end.
    #[tokio::test]
    async fn a_leaving_client_is_told_of_a_pv_that_went_before() {
        for (gone, told) in [
            (false, vec![]),
            (true, vec![CA_PROTO_ACCESS_RIGHTS, CA_PROTO_SERVER_DISCONN]),
        ] {
            let db = Arc::new(PvDatabase::new());
            let (_acf, mut state, outbox, mut drain, _) = open(&db).await;
            open_another(&mut state, &db, &outbox, &mut drain, "AR:MOVES").await;

            let (access_tx, access) = broadcast::channel(4);
            access_tx.send(()).unwrap();
            turn_over_at_each_walk(&db, "AR:MOVES", move |_| {
                access_tx.send(()).unwrap();
            });
            let changes = table_changes(db.pv_destroyed_events(), access);
            if gone {
                db.remove_simple_pv("AR:LIVE").await.expect("was there");
            }
            let sink = Shared(outbox.clone());
            assert_eq!(
                run_event_thread(state, changes, sink, outbox, &mut drain, true),
                (false, told),
            );
        }
    }

    /// One wake answers all that was told before it, more than the channel
    /// holds too, and none of what is told after it.
    #[tokio::test]
    async fn a_wake_takes_every_change_told_before_it() {
        use futures_util::FutureExt;
        for (destroyed, access) in [(1, 0), (0, 1), (1, 1), (3, 0), (0, 9), (9, 9)] {
            let (destroyed_tx, destroyed_rx) = broadcast::channel(4);
            let (access_tx, access_rx) = broadcast::channel(4);
            let mut changes = table_changes(destroyed_rx, access_rx);
            let mut next = || {
                let wake = changes.next().now_or_never()?.expect("both tellers live");
                Some((wake.destroyed, wake.access))
            };
            assert_eq!(next(), None);
            for _ in 0..destroyed {
                destroyed_tx.send(()).unwrap();
            }
            for _ in 0..access {
                access_tx.send(()).unwrap();
            }
            assert_eq!(
                next(),
                Some((destroyed > 0, access > 0)),
                "{destroyed} {access}"
            );
            assert_eq!(next(), None, "{destroyed} {access}");
            access_tx.send(()).unwrap();
            assert_eq!(next(), Some((false, true)), "{destroyed} {access}");
        }
        let (tell, told) = broadcast::channel(4);
        let mut changes = table_changes(tell.subscribe(), told);
        drop(tell);
        assert!(changes.next().await.is_none());
    }

    /// Rights that change during each walk of the channel table leave the
    /// client a request between two walks, ten that wait make one walk, and
    /// the last is answered.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn rights_that_keep_changing_leave_the_client_its_requests() {
        use super::destroyed_channel_teardown_tests::spawn_server;
        use super::non_graceful_disconnect_teardown_tests::{
            create_chan_frame, read_create_chan_sid, version_frame,
        };
        use fact_budget::FACT_BUDGET;
        use futures_util::FutureExt;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        async fn next_frame(client: &mut tokio::io::DuplexStream) -> (u16, u32) {
            let mut header = [0u8; CaHeader::SIZE];
            tokio::time::timeout(FACT_BUDGET, client.read_exact(&mut header))
                .await
                .expect("a frame")
                .expect("the circuit is up");
            let mut payload = vec![0u8; u16::from_be_bytes([header[2], header[3]]) as usize];
            client.read_exact(&mut payload).await.unwrap();
            (
                u16::from_be_bytes([header[0], header[1]]),
                word(&header, 12),
            )
        }

        let db = Arc::new(PvDatabase::new());
        db.add_pv("AR:LIVE", EpicsValue::Double(1.5)).await.unwrap();
        db.add_pv("AR:MOVES", EpicsValue::Double(1.5))
            .await
            .unwrap();
        let (mut client, _events, access_tx, server) =
            spawn_server(db.clone(), PEER.parse().unwrap());
        client.write_all(&version_frame()).await.unwrap();
        client
            .write_all(&create_chan_frame(1, "AR:LIVE"))
            .await
            .unwrap();
        let sid = read_create_chan_sid(&mut client, FACT_BUDGET).await;
        client
            .write_all(&create_chan_frame(2, "AR:MOVES"))
            .await
            .unwrap();
        read_create_chan_sid(&mut client, FACT_BUDGET).await;

        let of = db.clone();
        let tell = access_tx.clone();
        let walks = turn_over_at_each_walk(&db, "AR:MOVES", move |walk| {
            if walk == 3 {
                of.remove_simple_pv("AR:LIVE")
                    .now_or_never()
                    .expect("nothing to wait for")
                    .expect("was there");
            }
            if walk < 5 {
                tell.send(()).unwrap();
            }
        });
        let mut read = CaHeader::new(CA_PROTO_READ_NOTIFY);
        read.data_type = DBR_DOUBLE;
        read.count = 1;
        read.cid = sid;
        read.available = 7;
        // The server runs once this test waits.
        for _ in 0..10 {
            access_tx.send(()).unwrap();
        }
        client.write_all(&read.to_bytes()).await.unwrap();
        let mut sent = Vec::new();
        while sent.len() < 7 {
            sent.push(next_frame(&mut client).await);
        }
        // Sent by the circuit's deliverer, a task of its own.
        let gone = sent.iter().position(|&f| f == (CA_PROTO_SERVER_DISCONN, 0));
        sent.remove(gone.unwrap_or_else(|| panic!("the PV that went is told: {sent:?}")));
        assert_eq!(
            sent,
            [
                (CA_PROTO_ACCESS_RIGHTS, 1),
                (CA_PROTO_READ_NOTIFY, 7),
                (CA_PROTO_ACCESS_RIGHTS, 3),
                (CA_PROTO_ACCESS_RIGHTS, 1),
                (CA_PROTO_ACCESS_RIGHTS, 3),
                (CA_PROTO_ACCESS_RIGHTS, 1),
            ]
        );
        assert_eq!(walks.load(Ordering::SeqCst), 5);
        server.abort();
    }

    /// A put to a record's `special(SPC_NOMOD)` field under a read-write ACF
    /// never reaches `dbPut`: `rsrvCheckPut` refuses it first
    /// (`camessage.c:741-750`, `:1653-1656`), so both opcodes answer
    /// ECA_NOWTACCESS rather than `dbPut`'s `S_db_noMod` folded to ECA_PUTFAIL.
    // RTEMS-EXEC-MODEL-ALLOW(1): runs and passes under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn a_nomod_field_put_is_refused_by_the_access_gate() {
        use crate::protocol::{CA_PROTO_ACCESS_RIGHTS, CA_PROTO_WRITE_NOTIFY};
        use epics_base_rs::server::records::ai::AiRecord;
        let db = Arc::new(PvDatabase::new());
        let (_acf, mut state, outbox, mut drain, _) = open(&db).await;
        db.add_record("NM:ai", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        let before = db.get_pv("NM:ai.AFVL").unwrap();

        let name = pad_string("NM:ai.AFVL");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x5678;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        dispatch(&mut state, &db, &outbox, create, &name).await;
        let out = frames(&mut drain);
        let cmmd = |f: &[u8]| u16::from_be_bytes([f[0], f[1]]);
        let rights = out.iter().find(|f| cmmd(f) == CA_PROTO_ACCESS_RIGHTS);
        assert_eq!(rights.map(|f| word(f, 12)), Some(1), "read, no write");
        let sid = word(
            out.iter()
                .find(|f| cmmd(f) == CA_PROTO_CREATE_CHAN)
                .expect("channel created"),
            12,
        );

        let put = |cmmd: u16, ioid: u32| {
            let mut put = CaHeader::new(cmmd);
            put.data_type = DBR_DOUBLE;
            put.count = 1;
            put.cid = sid;
            put.available = ioid;
            put.postsize = 8;
            put
        };
        dispatch(
            &mut state,
            &db,
            &outbox,
            put(CA_PROTO_WRITE, 1),
            &2.0f64.to_be_bytes(),
        )
        .await;
        dispatch(
            &mut state,
            &db,
            &outbox,
            put(CA_PROTO_WRITE_NOTIFY, 7),
            &2.0f64.to_be_bytes(),
        )
        .await;
        let out = frames(&mut drain);
        assert_eq!(
            out.iter()
                .map(|f| (cmmd(f), word(f, 8), word(f, 12)))
                .collect::<Vec<_>>(),
            [
                (CA_PROTO_ERROR, 0x5678, ECA_NOWTACCESS),
                (CA_PROTO_WRITE_NOTIFY, ECA_NOWTACCESS, 7),
            ]
        );
        assert_eq!(db.get_pv("NM:ai.AFVL").unwrap(), before);
    }

    /// `RULE(0, WRITE)` reaches the fields declared `asl(ASL0)` and no
    /// other: C `asAddClient` takes `asDbGetAsl` of the channel's own field
    /// (`camessage.c`, `asDbLib.c:213-216`).
    // RTEMS-EXEC-MODEL-ALLOW(1): runs and passes under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`.
    #[tokio::test]
    async fn a_channel_is_granted_access_at_its_field_s_level() {
        use crate::protocol::CA_PROTO_ACCESS_RIGHTS;
        use epics_base_rs::server::records::ao::AoRecord;
        let db = Arc::new(PvDatabase::new());
        let (acf, mut state, outbox, mut drain, _) = open(&db).await;
        acf.store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, READ) RULE(0, WRITE) }").unwrap(),
        )));
        db.add_record("FL:ao", Box::new(AoRecord::new(0.0)))
            .await
            .unwrap();
        for (name, rights) in [
            ("FL:ao", 3),
            ("FL:ao.VAL", 3),
            ("FL:ao.HOPR", 1),
            ("FL:ao.PHAS", 1),
            ("FL:ao.DESC$", 1),
        ] {
            let payload = pad_string(name);
            let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
            create.cid = 0x5678;
            create.available = CA_MINOR_VERSION as u32;
            create.postsize = payload.len() as u16;
            dispatch(&mut state, &db, &outbox, create, &payload).await;
            let out = frames(&mut drain);
            let sent = out
                .iter()
                .find(|f| u16::from_be_bytes([f[0], f[1]]) == CA_PROTO_ACCESS_RIGHTS)
                .map(|f| word(f, 12));
            assert_eq!(sent, Some(rights), "{name}");
        }
    }

    /// Every frame read until `done` holds, as (command, cid word).
    #[cfg(tokio_backend)]
    async fn read_until(
        client: &mut tokio::io::DuplexStream,
        acc: &mut Vec<u8>,
        seen: &mut Vec<(u16, u32)>,
        done: impl Fn(&[(u16, u32)]) -> bool,
    ) {
        use tokio::io::AsyncReadExt;
        let mut buf = [0u8; 256];
        while !done(seen) {
            let n = tokio::time::timeout(fact_budget::FACT_BUDGET, client.read(&mut buf))
                .await
                .expect("a frame within the budget")
                .expect("read ok");
            assert!(n > 0, "server closed: {seen:?}");
            acc.extend_from_slice(&buf[..n]);
            let mut at = 0;
            while at + CaHeader::SIZE <= acc.len() {
                let (hdr, size) = CaHeader::from_bytes_extended(&acc[at..]).unwrap();
                if at + size + hdr.actual_postsize() > acc.len() {
                    break;
                }
                seen.push((hdr.cmmd, hdr.cid));
                at += size + hdr.actual_postsize();
            }
            acc.drain(..at);
        }
    }

    /// A circuit whose loop is parked writing to a client that stopped
    /// reading cannot take an ACF change's notice; a value posted after the
    /// revoke still reaches that client only as a no-read-access event, as C
    /// `read_reply` checks `asCheckGet` per event (`camessage.c:493`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn a_value_posted_after_a_revoke_is_withheld_while_the_loop_is_parked() {
        use super::non_graceful_disconnect_teardown_tests::{
            create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
        };
        use crate::protocol::{CA_PROTO_ACCESS_RIGHTS, CA_PROTO_ECHO};
        use std::time::Duration;
        use tokio::io::AsyncWriteExt;

        let db = Arc::new(PvDatabase::new());
        let (acf, _, _, _, _) = open(&db).await;
        let pv = db.find_pv("AR:LIVE").unwrap();
        let stats = Arc::new(super::super::stats::ServerStats::default());
        let (acf_tx, acf_rx) = broadcast::channel(4);
        // Room for two 16-byte echo replies each way.
        let (mut client, server_io) = tokio::io::duplex(32);
        let server = tokio::spawn(handle_client(
            Arc::default(),
            server_io,
            PEER.parse().unwrap(),
            db.clone(),
            acf_rx,
            5064,
            ServerCaps::from_env(),
            None,
            None,
            None,
            None,
            Some(stats.clone()),
            #[cfg(feature = "cap-tokens")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));

        let (mut acc, mut seen) = (Vec::new(), Vec::new());
        for frame in [version_frame(), create_chan_frame(1, "AR:LIVE")] {
            client.write_all(&frame).await.unwrap();
        }
        let sid = read_create_chan_sid(&mut client, fact_budget::FACT_BUDGET).await;
        client.write_all(&event_add_frame(sid, 0xAB)).await.unwrap();
        read_until(&mut client, &mut acc, &mut seen, |s| {
            s.iter().any(|&(c, _)| c == CA_PROTO_EVENT_ADD)
        })
        .await;
        seen.clear();

        // Stop reading and keep sending echoes: once the server no longer
        // takes them, its loop is parked in a write to this client.
        let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
        'park: loop {
            let mut rest = &echo[..];
            while !rest.is_empty() {
                // absence-window: a parked loop takes nothing, so no reply can
                // mark it parked.
                match tokio::time::timeout(Duration::from_millis(300), client.write(rest)).await {
                    Ok(n) => rest = &rest[n.unwrap()..],
                    Err(_) => break 'park,
                }
            }
        }

        acf.install_async(parse_acf(NO_ACCESS).unwrap()).await;
        acf_tx.send(()).unwrap();
        let posted = stats.subscription_events_posted.load(Ordering::Relaxed);
        pv.set(EpicsValue::Double(2.0))
            .expect("a value of the PV's type");
        // The delivery counts the post right before it checks read access.
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while stats.subscription_events_posted.load(Ordering::Relaxed) == posted {
            assert!(
                std::time::Instant::now() < deadline,
                "the post was never delivered"
            );
            tokio::time::sleep(Duration::from_millis(5)).await;
        }

        // The loop, unparked, takes the notice and posts the denial too.
        read_until(&mut client, &mut acc, &mut seen, |s| {
            s.iter()
                .skip_while(|&&(c, _)| c != CA_PROTO_ACCESS_RIGHTS)
                .any(|&(c, _)| c == CA_PROTO_EVENT_ADD)
        })
        .await;
        let events: Vec<u32> = seen
            .iter()
            .filter(|&&(c, _)| c == CA_PROTO_EVENT_ADD)
            .map(|&(_, status)| status)
            .collect();
        assert!(
            events.len() >= 2 && events.iter().all(|&s| s == ECA_NORDACCESS),
            "every update after the revoke is a denial: {seen:?}"
        );
        server.abort();
    }

    /// An `INP*` value that turns a CALC rule off reaches the monitor's next
    /// update, as C `asComputeAsg` recomputes the group's clients on the
    /// event (`asCa.c:161`) that `read_reply`'s `asCheckGet` then reads.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_inp_change_that_revokes_read_reaches_the_next_update() {
        use super::non_graceful_disconnect_teardown_tests::{
            create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
        };
        use epics_base_rs::server::access_security::serve_acf;
        use epics_base_rs::server::records::ai::AiRecord;
        use tokio::io::AsyncWriteExt;

        let db = Arc::new(PvDatabase::new());
        db.add_pv("AR:LIVE", EpicsValue::Double(1.5)).await.unwrap();
        db.add_record("AR:GATE", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.put_record_field_from_ca("AR:GATE", "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        let acf = serve_acf(&db, None);
        acf.install_async(
            parse_acf(r#"ASG(DEFAULT) { INPA("AR:GATE") RULE(1, READ) { CALC("A=1") } }"#).unwrap(),
        )
        .await;
        let (_acf_tx, acf_rx) = broadcast::channel(4);
        let (mut client, server_io) = tokio::io::duplex(4096);
        let server = tokio::spawn(handle_client(
            Arc::default(),
            server_io,
            PEER.parse().unwrap(),
            db.clone(),
            acf_rx,
            5064,
            ServerCaps::from_env(),
            None,
            None,
            None,
            None,
            None,
            #[cfg(feature = "cap-tokens")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));
        for frame in [version_frame(), create_chan_frame(1, "AR:LIVE")] {
            client.write_all(&frame).await.unwrap();
        }
        let sid = read_create_chan_sid(&mut client, fact_budget::FACT_BUDGET).await;
        client.write_all(&event_add_frame(sid, 0xAB)).await.unwrap();
        let (mut acc, mut seen) = (Vec::new(), Vec::new());
        let updates = |s: &[(u16, u32)]| {
            s.iter()
                .filter(|&&(c, _)| c == CA_PROTO_EVENT_ADD)
                .map(|&(_, status)| status)
                .collect::<Vec<_>>()
        };
        read_until(&mut client, &mut acc, &mut seen, |s| !updates(s).is_empty()).await;
        assert_eq!(updates(&seen), [ECA_NORMAL], "the initial value");

        db.put_record_field_from_ca("AR:GATE", "VAL", EpicsValue::Double(0.0))
            .await
            .unwrap();
        // The watcher takes the value on its own task, so post until an
        // update carries the denial.
        let pv = db.find_pv("AR:LIVE").unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        for value in 2.. {
            assert!(
                std::time::Instant::now() < deadline,
                "none of {} updates after the INP change was a denial",
                updates(&seen).len()
            );
            let before = updates(&seen).len();
            pv.set(EpicsValue::Double(value as f64))
                .expect("a value of the PV's type");
            read_until(&mut client, &mut acc, &mut seen, |s| {
                updates(s).len() > before
            })
            .await;
            if updates(&seen).last() == Some(&ECA_NORDACCESS) {
                break;
            }
        }
        server.abort();
    }

    /// A `dbPut` of the record's ASG reaches the monitor's next update, as C
    /// `asChangeGroup` recomputes the record's clients (`asDbLib.c:109`).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn an_asg_put_that_revokes_read_reaches_the_next_update() {
        use super::non_graceful_disconnect_teardown_tests::{
            create_chan_frame, event_add_frame, read_create_chan_sid, version_frame,
        };
        use epics_base_rs::server::records::ai::AiRecord;
        use tokio::io::AsyncWriteExt;

        let db = Arc::new(PvDatabase::new());
        db.add_record("AR:REC", Box::new(AiRecord::new(1.0)))
            .await
            .unwrap();
        db.acf().store(Some(Arc::new(
            parse_acf(
                "ASG(DEFAULT) {\n    RULE(1, READ)\n}\nASG(LOCKED) {\n    RULE(1, NONE)\n}\n",
            )
            .unwrap(),
        )));
        let (_acf_tx, acf_rx) = broadcast::channel(4);
        let (mut client, server_io) = tokio::io::duplex(4096);
        let server = tokio::spawn(handle_client(
            Arc::default(),
            server_io,
            PEER.parse().unwrap(),
            db.clone(),
            acf_rx,
            5064,
            ServerCaps::from_env(),
            None,
            None,
            None,
            None,
            None,
            #[cfg(feature = "cap-tokens")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));
        for frame in [version_frame(), create_chan_frame(1, "AR:REC")] {
            client.write_all(&frame).await.unwrap();
        }
        let sid = read_create_chan_sid(&mut client, fact_budget::FACT_BUDGET).await;
        client.write_all(&event_add_frame(sid, 0xAB)).await.unwrap();
        let (mut acc, mut seen) = (Vec::new(), Vec::new());
        let updates = |s: &[(u16, u32)]| {
            s.iter()
                .filter(|&&(c, _)| c == CA_PROTO_EVENT_ADD)
                .map(|&(_, status)| status)
                .collect::<Vec<_>>()
        };
        read_until(&mut client, &mut acc, &mut seen, |s| !updates(s).is_empty()).await;
        assert_eq!(updates(&seen), [ECA_NORMAL], "the initial value");
        seen.clear();

        db.put_record_field_from_ca("AR:REC", "ASG", EpicsValue::String("LOCKED".into()))
            .await
            .unwrap();
        db.put_record_field_from_ca("AR:REC", "VAL", EpicsValue::Double(2.0))
            .await
            .unwrap();
        read_until(&mut client, &mut acc, &mut seen, |s| !updates(s).is_empty()).await;
        assert_eq!(
            updates(&seen)[0],
            ECA_NORDACCESS,
            "the first update after the ASG put"
        );
        server.abort();
    }
}

#[cfg(test)]
mod clear_channel_revoke_tests {
    //! C `clear_channel_reply` runs `db_cancel_event` for every monitor on
    //! the channel before it writes the delete-confirmed echo
    //! (`camessage.c:1891-1904`), so no update can follow the confirmation.
    use super::*;
    use crate::protocol::{CA_MINOR_VERSION, CA_PROTO_VERSION, pad_string};
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;

    // RTEMS-EXEC-MODEL-ALLOW(1): measured — passes under
    // `EPICS_RS_BUILD_EXEC_BACKEND=thread`; nothing it awaits needs a reactor.
    #[tokio::test]
    async fn clear_channel_closes_its_monitors_gate_before_the_echo() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("CC:VAL", EpicsValue::Double(1.5)).await.unwrap();
        let mut state = ClientState::new(5064, db.clone(), None, ServerCaps::from_env());
        let (outbox, mut drain) = crate::server::outbox::channel();
        let peer: SocketAddr = "127.0.0.1:55991".parse().unwrap();

        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let name = pad_string("CC:VAL");
        let mut create = CaHeader::new(CA_PROTO_CREATE_CHAN);
        create.cid = 0x1234;
        create.available = CA_MINOR_VERSION as u32;
        create.postsize = name.len() as u16;
        for (hdr, payload) in [(version, Vec::new()), (create, name)] {
            dispatch_message(
                &hdr,
                &payload,
                &mut state,
                &db,
                &outbox,
                peer,
                None,
                SubscriptionDelivery::HandOff,
            )
            .await
            .unwrap();
        }
        let sid = *state.channels.keys().next().unwrap();

        let mut add = CaHeader::new(CA_PROTO_EVENT_ADD);
        add.data_type = epics_base_rs::types::DBR_DOUBLE;
        add.count = 1;
        add.cid = sid;
        add.available = 0xAB;
        let mut mon_info = vec![0u8; 16];
        mon_info[12..14].copy_from_slice(&5u16.to_be_bytes());
        let Ok(SubscriptionOutcome::Installed { .. }) =
            register_subscription(&add, &mon_info, &mut state, &outbox)
        else {
            panic!("EVENT_ADD refused");
        };
        let monitor = state.channels[&sid].subscriptions[0].monitor.clone();
        assert!(monitor.gate.deliver(|_| ()).is_some(), "a live monitor");
        while drain.try_next().is_some() {}

        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = sid;
        clear.available = 0x1234;
        dispatch_message(
            &clear,
            &[],
            &mut state,
            &db,
            &outbox,
            peer,
            None,
            SubscriptionDelivery::HandOff,
        )
        .await
        .unwrap();
        let echo = drain.try_next().expect("the delete-confirmed echo");
        assert_eq!(
            u16::from_be_bytes([echo[0], echo[1]]),
            CA_PROTO_CLEAR_CHANNEL
        );
        assert!(
            monitor.gate.deliver(|_| ()).is_none(),
            "a delivery after the echo was queued must not emit"
        );
    }
}

#[cfg(test)]
#[cfg(tokio_backend)]
mod bind_tcp_set_tests {
    use super::*;
    use std::net::Ipv4Addr;

    const LO: Ipv4Addr = Ipv4Addr::new(127, 0, 0, 1);
    const LO2: Ipv4Addr = Ipv4Addr::new(127, 0, 0, 2);

    fn ports(l: &[(Arc<TcpListener>, Ipv4Addr)]) -> Vec<(Ipv4Addr, u16)> {
        l.iter()
            .map(|(l, ip)| (*ip, l.local_addr().unwrap().port()))
            .collect()
    }

    /// A requested number held on any interface moves the whole set to one
    /// OS-picked number (`caservertask.c:266`), not just the first interface.
    #[tokio::test]
    async fn a_requested_port_held_on_a_later_interface_moves_every_interface() {
        // Held, so no other socket on the box was handed the number on LO.
        let held = named_port::HeldPort::tcp();
        let port = held.port;
        let _taken_on_lo2 = std::net::TcpListener::bind((LO2, port)).unwrap();
        let (listeners, bound) = bind_tcp_set(vec![LO, LO2], port).await.expect("bind");
        assert_ne!(bound, port);
        assert_eq!(ports(&listeners), [(LO, bound), (LO2, bound)]);
        // The first interface's socket on the old number was closed. Not a
        // rebind: a child another test spawns holds a copy of the socket until
        // its exec, and only the last copy's close resets a queued dial.
        match std::net::TcpStream::connect((LO, port)) {
            Err(e) => assert_eq!(e.kind(), std::io::ErrorKind::ConnectionRefused),
            Ok(mut c) => {
                c.set_read_timeout(Some(fact_budget::FACT_BUDGET)).unwrap();
                crate::server::blocking_serving::tests::assert_listener_closed(
                    &mut c,
                    "the old number on LO",
                );
            }
        }
    }

    /// Skipping an address that is no interface restarts the set on an
    /// OS-picked number, not the requested one (`caservertask.c:266`).
    #[tokio::test]
    async fn skipping_an_address_that_is_not_an_interface_restarts_on_port_zero() {
        // Held, so the number is the test's own and an OS pick never repeats it.
        let held = named_port::HeldPort::tcp();
        // Without the skip the set takes the number, so a move below is the skip's.
        let (listeners, bound) = bind_tcp_set(vec![LO], held.port).await.expect("bind");
        assert_eq!(bound, held.port);
        drop(listeners);
        let (_, bound) = bind_tcp_set(vec![Ipv4Addr::new(192, 0, 2, 1), LO], held.port)
            .await
            .expect("bind");
        assert_ne!(bound, held.port);
    }

    /// An address that is no interface of this host is skipped; the rest
    /// serve.
    #[tokio::test]
    async fn an_address_that_is_not_an_interface_is_skipped() {
        // 192.0.2.1 (TEST-NET-1) is on no interface of this host.
        let (listeners, bound) = bind_tcp_set(vec![LO, Ipv4Addr::new(192, 0, 2, 1)], 0)
            .await
            .expect("bind");
        assert_eq!(ports(&listeners), [(LO, bound)]);
    }

    #[test]
    fn the_skip_line_carries_the_port_as_ipaddrtodottedip_prints_it() {
        assert_eq!(
            skipping_line(Ipv4Addr::new(192, 0, 2, 1), 5064),
            "Skipping 192.0.2.1:5064 which is not an interface address"
        );
    }

    #[tokio::test]
    async fn an_empty_set_fails() {
        let r = bind_tcp_set(vec![Ipv4Addr::new(192, 0, 2, 1)], 0).await;
        assert!(r.is_err());
    }
}

#[cfg(all(test, tokio_backend))]
mod circuit_writer_tests {
    //! What the peer and the operator see when the circuit's socket writer
    //! fails or stops.
    use super::*;
    use crate::audit::{AuditLogger, AuditSink, AuditWriter};
    use epics_base_rs::error::CaError;
    use epics_base_rs::runtime::sync::mpsc;
    use epics_base_rs::server::database::PvDatabase;
    use epics_base_rs::types::EpicsValue;
    use fact_budget::FACT_BUDGET;
    use std::pin::Pin;
    use std::sync::atomic::AtomicUsize;
    use std::task::{Context, Poll};
    use tokio::io::{AsyncReadExt, DuplexStream, ReadBuf};

    /// The server end of a circuit whose writes fail once `budget` more bytes
    /// have been accepted, and whose reads fail as `read_faults` says before
    /// they reach the peer's bytes.
    struct Budgeted {
        io: DuplexStream,
        budget: Arc<AtomicUsize>,
        /// Beyond the budget the peer is gone, not the write at fault.
        gone: Arc<AtomicBool>,
        read_faults: std::vec::IntoIter<std::io::Error>,
    }

    impl AsyncRead for Budgeted {
        fn poll_read(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &mut ReadBuf<'_>,
        ) -> Poll<std::io::Result<()>> {
            if let Some(fault) = self.read_faults.next() {
                return Poll::Ready(Err(fault));
            }
            Pin::new(&mut self.io).poll_read(cx, buf)
        }
    }

    impl AsyncWrite for Budgeted {
        fn poll_write(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            let left = self.budget.load(Ordering::SeqCst);
            if left == 0 && self.gone.load(Ordering::SeqCst) {
                return Poll::Ready(Err(std::io::ErrorKind::BrokenPipe.into()));
            }
            if left == 0 {
                return Poll::Ready(Err(std::io::Error::other("injected write failure")));
            }
            let take = buf.len().min(left);
            let written = Pin::new(&mut self.io).poll_write(cx, &buf[..take]);
            if let Poll::Ready(Ok(n)) = written {
                self.budget.fetch_sub(n, Ordering::SeqCst);
            }
            written
        }

        fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Pin::new(&mut self.io).poll_flush(cx)
        }

        fn poll_shutdown(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
        ) -> Poll<std::io::Result<()>> {
            Pin::new(&mut self.io).poll_shutdown(cx)
        }
    }

    /// The peer's end of a circuit, counting what it reads.
    struct Peer {
        io: DuplexStream,
        received: usize,
    }

    impl AsyncRead for Peer {
        fn poll_read(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &mut ReadBuf<'_>,
        ) -> Poll<std::io::Result<()>> {
            let before = buf.filled().len();
            let read = Pin::new(&mut self.io).poll_read(cx, buf);
            self.received += buf.filled().len() - before;
            read
        }
    }

    impl AsyncWrite for Peer {
        fn poll_write(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            Pin::new(&mut self.io).poll_write(cx, buf)
        }

        fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Pin::new(&mut self.io).poll_flush(cx)
        }

        fn poll_shutdown(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
        ) -> Poll<std::io::Result<()>> {
            Pin::new(&mut self.io).poll_shutdown(cx)
        }
    }

    /// A socket in a flood of updates: until `left` writes are done, more than a
    /// send is staged again while one is on its way.
    struct Flooded {
        outbox: Outbox,
        left: Arc<AtomicUsize>,
        on_its_way: bool,
    }

    impl AsyncWrite for Flooded {
        fn poll_write(
            mut self: Pin<&mut Self>,
            cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            self.on_its_way = !self.on_its_way;
            if !self.on_its_way {
                return Poll::Ready(Ok(buf.len()));
            }
            let left = self.left.load(Ordering::SeqCst);
            if left > 0 {
                self.left.store(left - 1, Ordering::SeqCst);
                self.outbox.push(vec![0; crate::protocol::MAX_TCP + 1]);
            }
            cx.waker().wake_by_ref();
            Poll::Pending
        }

        fn poll_flush(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    /// The connection loop waits for what was staged before its request, not
    /// for a moment without updates to send.
    #[epics_macros_rs::epics_test]
    async fn a_request_does_not_wait_for_the_end_of_a_flood() {
        let (outbox, drain) = crate::server::outbox::channel();
        outbox.push(vec![0; crate::protocol::MAX_TCP + 1]);
        let left = Arc::new(AtomicUsize::new(1000));
        let mut writer = CircuitWriter::start(
            &epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
            Flooded {
                outbox: outbox.clone(),
                left: left.clone(),
                on_its_way: false,
            },
            outbox.clone(),
            drain,
            None,
        );
        writer.make_room(&outbox).await.unwrap();
        assert_ne!(left.load(Ordering::SeqCst), 0, "it waited the flood out");
    }

    /// Audit lines, in the order the logger wrote them.
    struct Lines(mpsc::UnboundedSender<String>);

    #[async_trait::async_trait]
    impl AuditWriter for Lines {
        async fn write_line(&self, line: &str) {
            let _ = self.0.send(line.to_string());
        }
    }

    struct Circuit {
        client: Peer,
        server: tokio::task::JoinHandle<CaResult<()>>,
        audit: mpsc::UnboundedReceiver<String>,
        budget: Arc<AtomicUsize>,
        gone: Arc<AtomicBool>,
        stats: Arc<super::super::stats::ServerStats>,
        /// The server's hold on what the circuit leaves behind.
        left_writes: Arc<super::LeftWrites>,
        /// What the server waits for when it stops.
        leaves: super::ServerLeaves,
        _acf_reload: broadcast::Sender<()>,
    }

    fn circuit(db: Arc<PvDatabase>, duplex: usize) -> Circuit {
        circuit_reading(db, duplex, Vec::new())
    }

    /// A [`circuit`] whose first reads fail with `read_faults`.
    fn circuit_reading(
        db: Arc<PvDatabase>,
        duplex: usize,
        read_faults: Vec<std::io::Error>,
    ) -> Circuit {
        let budget = Arc::new(AtomicUsize::new(usize::MAX));
        let gone = Arc::new(AtomicBool::new(false));
        let (lines, audit) = mpsc::unbounded_channel();
        let logger = AuditLogger::new(
            &epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
            AuditSink::Custom(Box::new(Lines(lines))),
        );
        let (acf_reload, acf_reload_rx) = broadcast::channel::<()>(4);
        let stats = Arc::new(super::super::stats::ServerStats::default());
        let (client, server_io) = tokio::io::duplex(duplex);
        let (shared, leaves) = super::ServerWide::new();
        let left_writes = shared.left_writes.clone();
        let server = tokio::spawn(handle_client(
            Arc::new(shared),
            Budgeted {
                io: server_io,
                budget: budget.clone(),
                gone: gone.clone(),
                read_faults: read_faults.into_iter(),
            },
            "127.0.0.1:55501".parse().unwrap(),
            db,
            acf_reload_rx,
            5064,
            ServerCaps::from_env(),
            None,
            None,
            Some(logger),
            None,
            Some(stats.clone()),
            #[cfg(feature = "cap-tokens")]
            None,
            #[cfg(feature = "cap-tokens")]
            None,
        ));
        Circuit {
            client: Peer {
                io: client,
                received: 0,
            },
            server,
            audit,
            budget,
            gone,
            stats,
            left_writes,
            leaves,
            _acf_reload: acf_reload,
        }
    }

    /// The circuit's `disconnect` audit line.
    async fn disconnect_line(audit: &mut mpsc::UnboundedReceiver<String>) -> String {
        loop {
            let line = tokio::time::timeout(FACT_BUDGET, audit.recv())
                .await
                .expect("a disconnect audit line")
                .expect("the audit logger is up");
            if line.contains("\"ev\":\"disconnect\"") {
                return line;
            }
        }
    }

    /// One whole frame: its header and its payload.
    async fn read_frame(client: &mut Peer) -> (CaHeader, Vec<u8>) {
        let mut head = vec![0u8; CaHeader::SIZE];
        tokio::time::timeout(FACT_BUDGET, client.read_exact(&mut head))
            .await
            .expect("a frame within the budget")
            .expect("a frame header");
        if u16::from_be_bytes([head[2], head[3]]) == 0xffff {
            let mut ext = [0u8; 8];
            client.read_exact(&mut ext).await.expect("extended header");
            head.extend_from_slice(&ext);
        }
        let (hdr, _) = CaHeader::from_bytes_extended(&head).expect("header parses");
        let mut payload = vec![0u8; hdr.actual_postsize()];
        tokio::time::timeout(FACT_BUDGET, client.read_exact(&mut payload))
            .await
            .expect("a payload within the budget")
            .expect("a frame payload");
        (hdr, payload)
    }

    /// A circuit that subscribed `pv` as DBR_DOUBLE × `count` and read its
    /// initial value.
    async fn monitoring(c: &mut Circuit, pv: &str, count: u32) {
        let (hdr, _) = read_frame(&mut c.client).await;
        assert_eq!(hdr.cmmd, CA_PROTO_VERSION, "the greeting comes first");
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::version_frame())
            .await
            .expect("write VERSION");
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::create_chan_frame(1, pv))
            .await
            .expect("write CREATE_CHAN");
        let sid = loop {
            let (hdr, _) = read_frame(&mut c.client).await;
            if hdr.cmmd == CA_PROTO_CREATE_CHAN {
                break hdr.available;
            }
        };
        let mut h = CaHeader::new(CA_PROTO_EVENT_ADD);
        h.data_type = epics_base_rs::types::DBR_DOUBLE;
        h.cid = sid;
        h.available = 7;
        h.set_payload_size(16, count, CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut add = h.to_bytes().to_vec();
        add.extend_from_slice(&[0; 12]);
        add.extend_from_slice(&3u16.to_be_bytes());
        add.extend_from_slice(&[0; 2]);
        c.client.write_all(&add).await.expect("write EVENT_ADD");
        loop {
            let (hdr, _) = read_frame(&mut c.client).await;
            if hdr.cmmd == CA_PROTO_EVENT_ADD {
                return;
            }
        }
    }

    fn read_notify(sid: u32, count: u32, ioid: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_READ_NOTIFY);
        h.data_type = epics_base_rs::types::DBR_DOUBLE;
        h.cid = sid;
        h.available = ioid;
        h.set_payload_size(0, count, CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        h.to_bytes_extended().to_vec()
    }

    /// A circuit with a channel to each of `pvs`, and their sids.
    async fn connected<const N: usize>(c: &mut Circuit, pvs: [&str; N]) -> [u32; N] {
        let (hdr, _) = read_frame(&mut c.client).await;
        assert_eq!(hdr.cmmd, CA_PROTO_VERSION, "the greeting comes first");
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::version_frame())
            .await
            .expect("write VERSION");
        let mut sids = [0; N];
        for (cid, (pv, sid)) in (1..).zip(pvs.iter().zip(&mut sids)) {
            c.client
                .write_all(
                    &super::non_graceful_disconnect_teardown_tests::create_chan_frame(cid, pv),
                )
                .await
                .expect("write CREATE_CHAN");
            *sid = loop {
                let (hdr, _) = read_frame(&mut c.client).await;
                if hdr.cmmd == CA_PROTO_CREATE_CHAN {
                    break hdr.available;
                }
            };
        }
        sids
    }

    /// C `camsgtask` (`camsgtask.c:85-95`): an interrupted read is made again,
    /// and one the host had no buffers for is made again 15 s later.
    #[tokio::test(start_paused = true)]
    async fn a_read_that_fails_for_a_moment_does_not_end_the_client() {
        let started = tokio::time::Instant::now();
        let db = Arc::new(PvDatabase::new());
        db.add_pv("PV", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        let mut c = circuit_reading(
            db,
            4096,
            vec![
                std::io::ErrorKind::Interrupted.into(),
                std::io::Error::from_raw_os_error(crate::server::send::OUT_OF_BUFFERS),
                std::io::ErrorKind::Interrupted.into(),
            ],
        );
        let [_sid] = connected(&mut c, ["PV"]).await;
        assert_eq!(started.elapsed().as_secs(), 15);
        assert!(!c.server.is_finished());
    }

    /// A client that sends a GET of each of `counts` elements and then one of
    /// a scalar, and changes the scalar once it sees the first byte of the
    /// answers: the value its last GET returns.
    async fn last_get_after(counts: &[u32]) -> f64 {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", EpicsValue::DoubleArray(vec![0.0; 4096].into()))
            .await
            .expect("add pv");
        db.add_pv("LAST", EpicsValue::Double(1.0))
            .await
            .expect("add pv");
        // On this one-thread runtime nothing is on the wire until the circuit
        // waits, so the first byte shows it has served all it will without.
        let mut c = circuit(db.clone(), 64);
        let [big, last] = connected(&mut c, ["BIG", "LAST"]).await;

        let mut batch = Vec::new();
        for (ioid, count) in (1..).zip(counts) {
            batch.extend(read_notify(big, *count, ioid));
        }
        batch.extend(read_notify(last, 1, 99));
        assert!(batch.len() <= 64, "the circuit reads the batch at once");
        c.client.write_all(&batch).await.expect("write the GETs");

        let mut replies =
            vec![0u8; counts.iter().map(|n| 16 + 8 * *n as usize).sum::<usize>() + 16 + 8];
        for part in [0..1, 1..replies.len()] {
            tokio::time::timeout(FACT_BUDGET, c.client.read_exact(&mut replies[part]))
                .await
                .expect("the replies within the budget")
                .expect("the replies");
            db.find_pv("LAST")
                .expect("pv")
                .set(EpicsValue::Double(2.0))
                .expect("a value of the PV's type");
        }
        let (_, reply) = replies.split_at(replies.len() - 24);
        assert_eq!(reply[12..16], 99u32.to_be_bytes(), "the last GET's reply");
        f64::from_be_bytes(reply[16..].try_into().unwrap())
    }

    /// C `cas_copy_in_header` (`caserverio.c:280-286`): a circuit with more
    /// than a send's worth of replies staged serves no further request until
    /// the peer takes them, so a peer that reads nothing cannot make the
    /// server hold a reply per request.
    #[tokio::test]
    async fn a_request_waits_for_the_peer_once_a_send_s_worth_is_staged() {
        const FILLS: u32 = ((MAX_TCP - 16) / 8) as u32;
        assert_eq!(last_get_after(&[FILLS]).await, 1.0, "exactly a send");
        assert_eq!(last_get_after(&[FILLS, 1]).await, 2.0, "one reply past it");
        assert_eq!(last_get_after(&[FILLS + 1]).await, 2.0, "one large reply");
    }

    /// GETs parked behind a slow one are answered as the peer takes the
    /// replies, not all encoded at once when it settles.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn parked_gets_are_answered_as_the_peer_reads() {
        parked_gets_end_as_the_peer_reads(ECA_NORMAL).await;
    }

    /// Likewise their refusals once read access is lost: each carries the
    /// count asked for in zeros.
    #[cfg(target_os = "linux")]
    #[tokio::test]
    async fn parked_gets_without_access_are_answered_as_the_peer_reads() {
        parked_gets_end_as_the_peer_reads(ECA_NORDACCESS).await;
    }

    #[cfg(target_os = "linux")]
    async fn parked_gets_end_as_the_peer_reads(status: u32) {
        const COUNT: usize = 512 * 1024;
        const GETS: u32 = 32;
        const REPLY: usize = COUNT * 8;

        fn peak_rss() -> usize {
            let status = std::fs::read_to_string("/proc/self/status").expect("status");
            let line = status.lines().find_map(|l| l.strip_prefix("VmHWM:"));
            let kb = line.and_then(|l| l.split_whitespace().next());
            kb.expect("VmHWM").parse::<usize>().expect("a number") * 1024
        }

        let db = Arc::new(PvDatabase::new());
        let value = EpicsValue::DoubleArray(vec![1.0; COUNT].into());
        db.add_pv("BIG", value.clone()).await.expect("add pv");
        let fetched = Arc::new(AtomicUsize::new(0));
        let first = Arc::new(tokio::sync::Notify::new());
        let big_pv = db.find_pv("BIG").expect("pv");
        let granted = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let read = granted.clone();
        big_pv.set_access_hook(Arc::new(move |_, _| {
            epics_base_rs::server::pv::AccessDecision {
                read: read.load(Ordering::SeqCst),
                write: true,
            }
        }));
        big_pv.set_read_hook({
            let (fetched, first) = (fetched.clone(), first.clone());
            Arc::new(move |_| {
                let nth = fetched.fetch_add(1, Ordering::SeqCst);
                let (value, first) = (value.clone(), first.clone());
                Box::pin(async move {
                    if nth == 0 {
                        first.notified().await;
                    }
                    Ok(epics_base_rs::server::snapshot::Snapshot::new(
                        value,
                        0,
                        0,
                        std::time::SystemTime::now(),
                    ))
                })
            })
        });
        let mut c = circuit(db, 64 * 1024);
        let [big] = connected(&mut c, ["BIG"]).await;
        for ioid in 1..=GETS {
            c.client
                .write_all(&read_notify(big, COUNT as u32, ioid))
                .await
                .expect("write the GET");
        }
        // The circuit takes settled GETs ahead of what it reads, so the ECHO
        // sent after they all settled is answered with every one recorded.
        tokio::time::timeout(FACT_BUDGET, async {
            while fetched.load(Ordering::SeqCst) < GETS as usize {
                tokio::task::yield_now().await;
            }
        })
        .await
        .expect("every GET fetched within the budget");
        c.client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write ECHO");
        assert_eq!(read_frame(&mut c.client).await.0.cmmd, CA_PROTO_ECHO);

        granted.store(status != ECA_NORDACCESS, Ordering::SeqCst);
        let before = peak_rss();
        first.notify_one();
        for ioid in 1..=GETS {
            let (hdr, payload) = read_frame(&mut c.client).await;
            assert_eq!(
                (hdr.cmmd, hdr.available, hdr.cid),
                (CA_PROTO_READ_NOTIFY, ioid, status)
            );
            assert_eq!(payload.len(), REPLY);
        }
        let grown = peak_rss() - before;
        assert!(
            grown < GETS as usize * REPLY / 2,
            "answering {GETS} GETs of {REPLY} bytes took {grown} more bytes"
        );
    }

    /// A circuit that ends while a monitor frame is half on the wire still
    /// hands its peer the whole frame: a cut frame would leave a partial
    /// message as the last thing the peer reads.
    #[tokio::test]
    async fn a_circuit_ending_mid_frame_finishes_the_frame_first() {
        const COUNT: usize = 2000;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", EpicsValue::DoubleArray(vec![0.0; COUNT].into()))
            .await
            .expect("add pv");
        // A pipe far smaller than the frame, so the frame is still being
        // written when the peer hangs up.
        let mut c = circuit(db.clone(), 1024);
        monitoring(&mut c, "BIG", COUNT as u32).await;

        db.find_pv("BIG")
            .expect("pv")
            .set(EpicsValue::DoubleArray(vec![1.0; COUNT].into()))
            .expect("a value of the PV's type");
        let mut head = [0u8; CaHeader::SIZE];
        tokio::time::timeout(FACT_BUDGET, c.client.read_exact(&mut head))
            .await
            .expect("the monitor frame starts within the budget")
            .expect("the monitor frame's header");
        let (hdr, _) = CaHeader::from_bytes_extended(&head).expect("header parses");
        assert_eq!(hdr.cmmd, CA_PROTO_EVENT_ADD);
        let payload = hdr.actual_postsize();
        assert!(payload > 1024 * 2, "the frame must outsize the pipe");
        c.client.shutdown().await.expect("hang up");

        let mut rest = Vec::new();
        tokio::time::timeout(FACT_BUDGET, c.client.read_to_end(&mut rest))
            .await
            .expect("the circuit closes within the budget")
            .expect("read to the close");
        assert_eq!(
            rest.len(),
            payload,
            "the peer must read the frame's whole {payload}-byte payload before the close"
        );
    }

    /// A peer that hangs up and stops reading mid-frame does not hold the
    /// circuit's teardown: the writer gets the send timeout to finish the
    /// frame, then is cut off.
    #[tokio::test]
    async fn a_circuit_ending_mid_frame_to_a_peer_that_stopped_reading_still_ends() {
        const COUNT: usize = 2000;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", EpicsValue::DoubleArray(vec![0.0; COUNT].into()))
            .await
            .expect("add pv");
        let mut c = circuit(db.clone(), 1024);
        monitoring(&mut c, "BIG", COUNT as u32).await;

        db.find_pv("BIG")
            .expect("pv")
            .set(EpicsValue::DoubleArray(vec![1.0; COUNT].into()))
            .expect("a value of the PV's type");
        let mut head = [0u8; CaHeader::SIZE];
        tokio::time::timeout(FACT_BUDGET, c.client.read_exact(&mut head))
            .await
            .expect("the monitor frame starts within the budget")
            .expect("the monitor frame's header");
        c.client.shutdown().await.expect("hang up");

        tokio::time::timeout(send_timeout() + FACT_BUDGET, c.server)
            .await
            .expect("the circuit ends though its peer reads nothing more")
            .expect("handle_client does not panic")
            .expect("a hang-up ends the circuit cleanly");
        // What the cut-off writer got onto the wire still counts.
        let mut rest = Vec::new();
        c.client
            .read_to_end(&mut rest)
            .await
            .expect("read to the close");
        assert_eq!(
            c.stats.bytes_out.load(Ordering::Relaxed),
            c.client.received as u64
        );
    }

    /// The puts of a peer that hung up are performed though it takes no more
    /// answers, and its circuit ends.
    #[tokio::test(start_paused = true)]
    async fn a_put_held_for_a_peer_that_stopped_reading_is_performed() {
        use super::postponed_put_resume_tests::AsyncOnce;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", big(0.0)).await.expect("add pv");
        let busy = AsyncOnce {
            val: 0.0,
            pending: true,
        };
        db.add_record("BUSY", Box::new(busy)).await.expect("add");
        let mut c = circuit(db.clone(), 1024);
        monitoring(&mut c, "BIG", BIG as u32).await;
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::create_chan_frame(2, "BUSY"))
            .await
            .expect("write CREATE_CHAN");
        let sid = answer(&mut c, CA_PROTO_CREATE_CHAN).await.available;
        for n in 1..=3 {
            c.client
                .write_all(&write_notify_frame(sid, n, f64::from(n)))
                .await
                .expect("write WRITE_NOTIFY");
        }
        settled().await;
        db.put_pv("BIG", big(1.0)).await.expect("post");
        settled().await;
        c.client.shutdown().await.expect("hang up");
        settled().await;

        let value = || db.get_pv("BUSY").expect("the record");
        assert_eq!(value(), EpicsValue::Double(1.0));
        db.complete_async_record("BUSY").await.expect("it is busy");
        tokio::time::timeout(FACT_BUDGET, c.server)
            .await
            .expect("the circuit ends though its peer reads nothing more")
            .expect("handle_client does not panic")
            .expect("a hang-up ends the circuit cleanly");
        assert_eq!(value(), EpicsValue::Double(3.0));
    }

    /// A circuit whose next send finds its peer gone, and that send.
    async fn lost(c: &mut Circuit, sid: u32) {
        c.gone.store(true, Ordering::SeqCst);
        c.budget.store(0, Ordering::SeqCst);
        let get = read_notify(sid, 1, 1);
        c.client.write_all(&get).await.expect("write READ_NOTIFY");
        settled().await;
    }

    /// What a peer sent before a send found it gone is served to the end of its
    /// socket, and its channels and monitors go there, once.
    #[tokio::test(start_paused = true)]
    async fn a_circuit_whose_peer_is_gone_is_read_to_its_end() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", big(0.0)).await.expect("add pv");
        db.add_pv("VAL", EpicsValue::Double(0.0)).await.expect("pv");
        let mut c = circuit(db.clone(), 1 << 16);
        monitoring(&mut c, "BIG", BIG as u32).await;
        let create = super::non_graceful_disconnect_teardown_tests::create_chan_frame(2, "VAL");
        c.client
            .write_all(&create)
            .await
            .expect("write CREATE_CHAN");
        let sid = answer(&mut c, CA_PROTO_CREATE_CHAN).await.available;
        lost(&mut c, sid).await;
        let sent = c.stats.bytes_out.load(Ordering::Relaxed);

        for n in 1..=3 {
            db.put_pv("BIG", big(f64::from(n))).await.expect("post");
            for frame in [
                write_notify_frame(sid, n, f64::from(n)),
                read_notify(sid, 1, n),
            ] {
                c.client.write_all(&frame).await.expect("write");
            }
            settled().await;
            assert_eq!(db.get_pv("VAL").unwrap(), EpicsValue::Double(f64::from(n)));
        }
        let watchers = || db.find_pv("BIG").expect("pv").subscriber_count();
        assert_eq!(watchers(), 1);
        assert!(!c.server.is_finished());

        c.client.shutdown().await.expect("the socket's end");
        c.server
            .await
            .expect("handle_client does not panic")
            .expect("a peer that is gone ends the circuit cleanly");
        assert_eq!(watchers(), 0);
        assert_eq!(c.stats.bytes_out.load(Ordering::Relaxed), sent);
        let line = disconnect_line(&mut c.audit).await;
        assert!(line.contains("ok"), "{line}");
    }

    /// A request its PV postponed goes with the peer, as pcas deletes it with
    /// the client, though more is still in the socket.
    #[tokio::test(start_paused = true)]
    async fn a_postponed_request_goes_with_the_peer_that_is_gone() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", big(0.0)).await.expect("add pv");
        db.add_pv("HELD", EpicsValue::Double(0.0))
            .await
            .expect("pv");
        let open = Arc::new(std::sync::Mutex::new(Vec::new()));
        db.find_pv("HELD")
            .expect("pv")
            .set_write_hook(Arc::new(move |_value, _ctx| {
                let open = open.clone();
                Box::pin(async move {
                    Ok(epics_base_rs::server::pv::forward_at_once(move |done| {
                        open.lock().unwrap().extend(done);
                        Ok(())
                    }))
                })
            }));
        let mut c = circuit(db.clone(), 1 << 16);
        monitoring(&mut c, "BIG", 1).await;
        let create = super::non_graceful_disconnect_teardown_tests::create_chan_frame(2, "HELD");
        c.client
            .write_all(&create)
            .await
            .expect("write CREATE_CHAN");
        let sid = answer(&mut c, CA_PROTO_CREATE_CHAN).await.available;
        for ioid in 1..=101 {
            c.client
                .write_all(&write_notify_frame(sid, ioid, 1.0))
                .await
                .expect("write WRITE_NOTIFY");
        }
        settled().await;
        assert!(!c.server.is_finished());

        c.gone.store(true, Ordering::SeqCst);
        c.budget.store(0, Ordering::SeqCst);
        db.put_pv("BIG", big(1.0)).await.expect("post");
        tokio::time::timeout(FACT_BUDGET, c.server)
            .await
            .expect("the circuit ends though its PV ends no IO")
            .expect("handle_client does not panic")
            .expect("a peer that is gone ends the circuit cleanly");
    }

    /// The gets of a peer that hung up end with its circuit, not with the time
    /// the writer has left for what the peer no longer takes.
    #[tokio::test(start_paused = true)]
    async fn a_get_upstream_does_not_wait_for_the_writer_to_give_up() {
        use super::destroyed_channel_teardown_tests::{Line, parked_read_db, ready, sent_reads};
        let (db, pv) = parked_read_db().await;
        ready(&pv);
        let sent = sent_reads(&pv);
        db.add_pv("BIG", big(0.0)).await.expect("add pv");
        let mut c = circuit(db.clone(), 1024);
        monitoring(&mut c, "BIG", BIG as u32).await;
        let create =
            super::non_graceful_disconnect_teardown_tests::create_chan_frame(2, "AR4:pending");
        c.client
            .write_all(&create)
            .await
            .expect("write CREATE_CHAN");
        let sid = answer(&mut c, CA_PROTO_CREATE_CHAN).await.available;
        let get = read_notify(sid, 1, 1);
        c.client.write_all(&get).await.expect("write READ_NOTIFY");
        settled().await;
        let line = Arc::new(Line::default());
        assert!(sent.lock()[0].waits_in(&line, 0));

        db.put_pv("BIG", big(1.0)).await.expect("post");
        settled().await;
        c.client.shutdown().await.expect("hang up");
        settled().await;
        assert_eq!(*line.0.lock(), [0]);
        assert!(!c.server.is_finished(), "the writer still has its time");
        let _ = c.server.await;
    }

    /// A put may end the server, as one to a gateway's quit PV does. The
    /// circuit cut under it still sends the put's answer.
    #[tokio::test]
    async fn a_put_that_ends_the_server_is_answered() {
        use epics_base_rs::server::pv::forward_at_once;
        let db = Arc::new(PvDatabase::new());
        db.add_pv("QUIT", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let mut c = circuit(db.clone(), 8192);
        let [sid] = connected(&mut c, ["QUIT"]).await;
        let server = c.server.abort_handle();
        db.find_pv("QUIT")
            .expect("pv")
            .set_write_hook(Arc::new(move |_value, _ctx| {
                let server = server.clone();
                Box::pin(async move {
                    Ok(forward_at_once(move |done| {
                        server.abort();
                        done.expect("a put callback").succeed();
                        Ok(())
                    }))
                })
            }));
        c.client
            .write_all(&write_notify_frame(sid, 9, 1.0))
            .await
            .expect("write WRITE_NOTIFY");
        let answered = answer(&mut c, CA_PROTO_WRITE_NOTIFY).await;
        assert_eq!((answered.available, answered.cid), (9, ECA_NORMAL));
        let mut rest = Vec::new();
        tokio::time::timeout(FACT_BUDGET, c.client.read_to_end(&mut rest))
            .await
            .expect("the circuit closes within the budget")
            .expect("read to the close");
        assert!(rest.is_empty(), "{rest:?}");
        assert!(c.server.await.expect_err("aborted").is_cancelled());
    }

    const BIG: usize = 2000;

    fn big(value: f64) -> EpicsValue {
        EpicsValue::DoubleArray(vec![value; BIG].into())
    }

    /// Until every task waits for something, on the paused clock.
    async fn settled() {
        // not-a-wait: this clock only advances once no task can run.
        tokio::time::sleep(Duration::from_millis(1)).await;
    }

    /// A circuit whose writer is part way through the monitor frame of
    /// `big(1.0)`, which its peer has read the header of.
    async fn stuck_mid_frame() -> (Circuit, Arc<PvDatabase>) {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("BIG", big(0.0)).await.expect("add pv");
        let mut c = circuit(db.clone(), 1024);
        monitoring(&mut c, "BIG", BIG as u32).await;
        db.put_pv("BIG", big(1.0)).await.expect("post");
        let mut head = [0u8; CaHeader::SIZE];
        tokio::time::timeout(FACT_BUDGET, c.client.read_exact(&mut head))
            .await
            .expect("the monitor frame starts within the budget")
            .expect("the monitor frame's header");
        (c, db)
    }

    /// A circuit cut while its peer reads nothing lets go of the socket after
    /// the send timeout.
    #[tokio::test(start_paused = true)]
    async fn a_circuit_cut_mid_frame_to_a_peer_that_stopped_reading_lets_go() {
        let (mut c, _db) = stuck_mid_frame().await;
        c.server.abort();
        let cut = tokio::time::Instant::now();
        assert!(c.leaves.all_sent.recv().await.is_none());
        assert_eq!(cut.elapsed(), send_timeout());
        c.client
            .write_all(&[0])
            .await
            .expect_err("nothing holds the socket");
    }

    /// The server's stop waits for what a circuit has staged, but no longer
    /// than the peer takes to read it or to go.
    #[tokio::test(start_paused = true)]
    async fn a_stopping_server_waits_for_what_a_circuit_has_staged() {
        let (mut c, _db) = stuck_mid_frame().await;
        c.server.abort();
        let mut frame = vec![0; 8 * BIG];
        c.client.read_exact(&mut frame).await.expect("the rest");
        assert_eq!(c.client.read(&mut [0]).await.expect("the close"), 0);
        assert!(c.leaves.all_sent.recv().await.is_none());

        let (mut gone, _db) = stuck_mid_frame().await;
        let cut = tokio::time::Instant::now();
        gone.server.abort();
        settled().await;
        drop(gone.client);
        assert!(gone.leaves.all_sent.recv().await.is_none());

        let mut idle = circuit(Arc::new(PvDatabase::new()), 1024);
        read_frame(&mut idle.client).await;
        idle.server.abort();
        assert!(idle.leaves.all_sent.recv().await.is_none());
        assert!(cut.elapsed() < Duration::from_millis(10), "{cut:?}");
    }

    /// Once the server gives up on its circuits, each is cut at once.
    #[tokio::test(start_paused = true)]
    async fn a_server_that_gives_up_cuts_a_circuit_short() {
        let (mut c, _db) = stuck_mid_frame().await;
        c.server.abort();
        settled().await;
        assert!(
            c.leaves.all_sent.try_recv() == Err(mpsc::error::TryRecvError::Empty),
            "the frame is not out yet"
        );
        let gave_up = tokio::time::Instant::now();
        drop(c.leaves);
        settled().await;
        let mut rest = Vec::new();
        c.client.read_to_end(&mut rest).await.expect("the close");
        assert!(rest.len() < 8 * BIG, "{}", rest.len());
        assert!(gave_up.elapsed() < Duration::from_millis(10));
    }

    /// Whoever ends a circuit, a value posted before still goes out, and one
    /// posted after does not.
    #[tokio::test(start_paused = true)]
    async fn the_end_of_a_circuit_divides_its_events() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        enum By {
            HangUp,
            ServerStop,
            IocPause,
        }
        // The pause last: the process stays paused.
        for by in [By::HangUp, By::ServerStop, By::IocPause] {
            let (mut c, db) = stuck_mid_frame().await;
            db.put_pv("BIG", big(2.0)).await.expect("post");
            settled().await;
            match by {
                By::HangUp => c.client.shutdown().await.expect("hang up"),
                By::ServerStop => c.server.abort(),
                By::IocPause => {
                    init_hook_announce(InitHookState::AfterCaServerPaused);
                    c.client.write_all(&[0]).await.expect("a byte to look at");
                }
            }
            settled().await;
            db.put_pv("BIG", big(3.0)).await.expect("post");
            settled().await;

            let mut frame = vec![0; 8 * BIG];
            c.client.read_exact(&mut frame).await.expect("the rest");
            assert_eq!(frame[..8], 1f64.to_be_bytes());
            let (hdr, value) = read_frame(&mut c.client).await;
            assert_eq!(hdr.cmmd, CA_PROTO_EVENT_ADD);
            assert_eq!(value[..8], 2f64.to_be_bytes());
            let mut after = Vec::new();
            c.client.read_to_end(&mut after).await.expect("the close");
            assert!(after.is_empty(), "{} bytes more", after.len());
        }
    }

    /// Bytes a write put on the wire before it failed count in `bytes_out`:
    /// the counter is what the peers got.
    #[tokio::test]
    async fn bytes_out_counts_what_reached_the_peer_before_a_write_failed() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("PV", EpicsValue::Double(0.0))
            .await
            .expect("add pv");
        let mut c = circuit(db, 8192);
        let (hdr, _) = read_frame(&mut c.client).await;
        assert_eq!(hdr.cmmd, CA_PROTO_VERSION, "the greeting comes first");
        // Less than the CREATE_CHAN replies, which then fail part way.
        c.budget.store(20, Ordering::SeqCst);
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::version_frame())
            .await
            .expect("write VERSION");
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::create_chan_frame(1, "PV"))
            .await
            .expect("write CREATE_CHAN");

        let mut rest = Vec::new();
        tokio::time::timeout(FACT_BUDGET, c.client.read_to_end(&mut rest))
            .await
            .expect("the circuit closes within the budget")
            .expect("read to the close");
        assert_eq!(rest.len(), 20, "the failing write's part reached the peer");
        assert_eq!(
            c.stats.bytes_out.load(Ordering::Relaxed),
            c.client.received as u64
        );
    }

    /// A write failure met while answering a refused message ends the circuit
    /// as the error it is, not as a peer that hung up.
    #[tokio::test]
    async fn a_write_failure_answering_a_refused_message_is_audited_as_an_error() {
        let mut c = circuit(Arc::new(PvDatabase::new()), 8192);
        let mut greeting = [0u8; CaHeader::SIZE];
        tokio::time::timeout(FACT_BUDGET, c.client.read_exact(&mut greeting))
            .await
            .expect("the greeting within the budget")
            .expect("the greeting");
        c.budget.store(0, Ordering::SeqCst);
        // Before its VERSION the peer is minor 0, so this ECHO is refused.
        c.client
            .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
            .await
            .expect("write the ECHO");

        let ended = tokio::time::timeout(FACT_BUDGET, c.server)
            .await
            .expect("the circuit ends within the budget")
            .expect("handle_client does not panic");
        match ended {
            Err(CaError::Io(e)) => assert_eq!(e.kind(), std::io::ErrorKind::Other, "{e}"),
            other => panic!("the circuit must end on the write error, got {other:?}"),
        }
        let line = disconnect_line(&mut c.audit).await;
        assert!(line.contains("\"result\":\"error\""), "{line}");
    }

    /// Every frame up to the first `cmmd`, which it returns.
    async fn answer(c: &mut Circuit, cmmd: u16) -> CaHeader {
        loop {
            let (hdr, _) = read_frame(&mut c.client).await;
            if hdr.cmmd == cmmd {
                return hdr;
            }
        }
    }

    /// The `result` of the next `ev` line, if it comes before a `barrier` one.
    async fn result_before(
        audit: &mut mpsc::UnboundedReceiver<String>,
        ev: &str,
        barrier: &str,
    ) -> Option<String> {
        loop {
            let line = tokio::time::timeout(FACT_BUDGET, audit.recv())
                .await
                .expect("an audit line")
                .expect("the audit logger is up");
            let field = |name: &str| {
                let (_, rest) = line.split_once(&format!("\"{name}\":\""))?;
                rest.split_once('"').map(|(value, _)| value.to_string())
            };
            let event = field("ev").expect("an event");
            if event == ev {
                return field("result");
            }
            if event == barrier {
                return None;
            }
        }
    }

    type OpenWrites = Arc<std::sync::Mutex<Vec<epics_base_rs::server::pv::WriteDone>>>;

    /// A PV that forwards a write upstream, as a gateway's does: a put
    /// callback ends when the test ends the
    /// [`WriteDone`](epics_base_rs::server::pv::WriteDone) it finds in the
    /// list, a plain write when it is sent, which fails for all but the first.
    /// "aud:side" is a plain channel to ask about meanwhile.
    async fn gateway_db(name: &str, pending: bool) -> (Arc<PvDatabase>, OpenWrites) {
        use epics_base_rs::server::pv::{ProcessVariable, WriteForward, forward_at_once};
        let db = Arc::new(PvDatabase::new());
        let mut pv = ProcessVariable::new(name, EpicsValue::Double(0.0));
        if pending {
            pv = pv.pending();
        }
        db.add_simple_pv(pv).expect("a new PV");
        db.add_pv("aud:side", EpicsValue::Double(0.0))
            .await
            .expect("a new PV");
        let open = OpenWrites::default();
        let sent = open.clone();
        let plain = Arc::new(AtomicUsize::new(0));
        db.find_pv(name)
            .expect("the PV")
            .set_write_hook(Arc::new(move |_value, _ctx| {
                let (sent, plain) = (sent.clone(), plain.clone());
                Box::pin(async move {
                    let forward: WriteForward = forward_at_once(move |done| {
                        match done {
                            Some(done) => sent.lock().unwrap().push(done),
                            None if plain.fetch_add(1, Ordering::SeqCst) > 0 => {
                                return Err(CaError::Disconnected);
                            }
                            None => {}
                        }
                        Ok(())
                    });
                    Ok(forward)
                })
            }));
        (db, open)
    }

    /// The write the PV has forwarded and not ended.
    async fn forwarded(open: &OpenWrites) -> epics_base_rs::server::pv::WriteDone {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        loop {
            if let Some(done) = open.lock().unwrap().pop() {
                return done;
            }
            assert!(std::time::Instant::now() < deadline, "never forwarded");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    }

    use super::non_graceful_disconnect_teardown_tests::create_chan_frame;
    use super::postponed_put_resume_tests::{AsyncOnce, write_notify_frame};

    fn plain_write(sid: u32, value: f64) -> Vec<u8> {
        let mut frame = write_notify_frame(sid, 0, value);
        frame[..2].copy_from_slice(&CA_PROTO_WRITE.to_be_bytes());
        frame
    }

    /// A put callback a gateway forwards is audited when upstream ends it,
    /// with the way it ended, whether or not its channel or its client is
    /// still there to be told.
    #[tokio::test]
    async fn a_forwarded_put_is_audited_when_it_ends() {
        use epics_base_rs::server::pv::WriteDone;
        let (db, open) = gateway_db("aud:gw", false).await;
        let mut c = circuit(db, 8192);
        let [sid] = connected(&mut c, ["aud:gw"]).await;
        assert_eq!(
            result_before(&mut c.audit, "create_chan", "disconnect").await,
            Some("ok".into())
        );

        let ends: [(fn(WriteDone), &str, u32); 2] = [
            (WriteDone::succeed, "ok", ECA_NORMAL),
            (drop, "fail", ECA_PUTFAIL),
        ];
        for (cid, (end, result, status)) in (10..).zip(ends) {
            for frame in [
                write_notify_frame(sid, cid, 1.0),
                create_chan_frame(cid, "aud:side"),
            ] {
                c.client.write_all(&frame).await.expect("request");
            }
            let done = forwarded(&open).await;
            assert_eq!(
                result_before(&mut c.audit, "caput", "create_chan").await,
                None,
                "nothing is known of the put yet"
            );
            end(done);
            assert_eq!(answer(&mut c, CA_PROTO_WRITE_NOTIFY).await.cid, status);
            assert_eq!(
                result_before(&mut c.audit, "caput", "disconnect").await,
                Some(result.into())
            );
        }

        let mut clear = CaHeader::new(CA_PROTO_CLEAR_CHANNEL);
        clear.cid = sid;
        clear.available = 1;
        for frame in [
            write_notify_frame(sid, 20, 1.0),
            clear.to_bytes().to_vec(),
            create_chan_frame(2, "aud:gw"),
        ] {
            c.client.write_all(&frame).await.expect("request");
        }
        assert_eq!(
            result_before(&mut c.audit, "caput", "create_chan").await,
            None,
            "the client cleared the channel, upstream still writes"
        );
        forwarded(&open).await.succeed();
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            Some("ok".into())
        );

        let sid = answer(&mut c, CA_PROTO_CREATE_CHAN).await.available;
        c.client
            .write_all(&write_notify_frame(sid, 21, 1.0))
            .await
            .expect("request");
        let done = forwarded(&open).await;
        drop(c.client);
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            None,
            "the client left, upstream still writes"
        );
        drop(done);
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            Some("fail".into())
        );
    }

    /// The put log's AfterWrite statuses of `pv`, whose writes `db` traps.
    fn trapped(
        db: &PvDatabase,
        pv: &'static str,
    ) -> (impl Drop, mpsc::UnboundedReceiver<Option<String>>) {
        use epics_base_rs::server::access_security::{
            TrapWriteOp, parse_acf, register_trap_write_listener,
        };
        db.acf().store(Some(Arc::new(
            parse_acf("ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE, TRAPWRITE) }").expect("policy"),
        )));
        let (puts_tx, puts) = mpsc::unbounded_channel();
        // The registry is process-global, so `pv` is one test's own.
        let listener = register_trap_write_listener(Arc::new(move |msg| {
            if msg.pv_name == pv.as_bytes() && msg.op == TrapWriteOp::AfterWrite {
                let _ = puts_tx.send(msg.status.map(str::to_owned));
            }
        }));
        (listener, puts)
    }

    /// The next put's result in the audit log and its status in the put log.
    async fn logged(
        audit: &mut mpsc::UnboundedReceiver<String>,
        puts: &mut mpsc::UnboundedReceiver<Option<String>>,
    ) -> (String, String) {
        let result = result_before(audit, "caput", "disconnect").await;
        let status = tokio::time::timeout(FACT_BUDGET, puts.recv())
            .await
            .expect("an AfterWrite");
        (
            result.expect("a caput line"),
            status.flatten().expect("a status"),
        )
    }

    fn make_ready(db: &PvDatabase, pv: &str) {
        db.find_pv(pv).expect("the PV").make_ready(
            epics_base_rs::server::snapshot::Snapshot::new(
                EpicsValue::Double(9.0),
                0,
                0,
                std::time::SystemTime::now(),
            ),
            &epics_base_rs::runtime::task::Reactor::current().expect("a runtime"),
        );
    }

    /// A plain write its PV holds is logged when it ends too, in the audit
    /// log and in the put log.
    #[tokio::test]
    async fn a_held_plain_write_is_logged_when_it_ends() {
        let (db, _) = gateway_db("aud:held", true).await;
        let (_listener, mut puts) = trapped(&db, "aud:held");
        let mut c = circuit(db.clone(), 8192);
        let [sid] = connected(&mut c, ["aud:held"]).await;
        result_before(&mut c.audit, "create_chan", "disconnect").await;

        for frame in [
            plain_write(sid, 1.0),
            plain_write(sid, 2.0),
            create_chan_frame(2, "aud:side"),
        ] {
            c.client.write_all(&frame).await.expect("request");
        }
        assert_eq!(
            result_before(&mut c.audit, "caput", "create_chan").await,
            None,
            "the PV holds both"
        );
        assert!(puts.try_recv().is_err(), "the PV holds both");

        make_ready(&db, "aud:held");
        let failed = format!("eca:0x{ECA_PUTFAIL:04x}");
        for (result, status) in [("ok", "ok"), ("fail", &failed)] {
            assert_eq!(
                logged(&mut c.audit, &mut puts).await,
                (result.into(), status.into())
            );
        }
    }

    /// A client's writes outlive it, so both logs say how each ended, not that
    /// the client left.
    #[tokio::test]
    async fn a_write_outlives_its_client_and_is_logged_when_it_ends() {
        let (db, open) = gateway_db("aud:left", true).await;
        let (_listener, mut puts) = trapped(&db, "aud:left");
        let mut c = circuit(db.clone(), 8192);
        let [sid] = connected(&mut c, ["aud:left"]).await;
        for frame in [
            plain_write(sid, 1.0),
            plain_write(sid, 2.0),
            write_notify_frame(sid, 3, 3.0),
        ] {
            c.client.write_all(&frame).await.expect("request");
        }
        drop(c.client);
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            None,
            "the PV holds them all"
        );
        assert!(puts.try_recv().is_err(), "the PV holds them all");

        make_ready(&db, "aud:left");
        // The first two are kept apart, so they are logged in either order.
        let mut plain = [
            logged(&mut c.audit, &mut puts).await,
            logged(&mut c.audit, &mut puts).await,
        ];
        plain.sort();
        let (results, statuses): (Vec<_>, Vec<_>) = plain.into_iter().unzip();
        assert_eq!(results, ["fail", "ok"]);
        assert!(statuses.contains(&"ok".into()), "{statuses:?}");
        assert!(
            statuses.contains(&format!("eca:0x{ECA_PUTFAIL:04x}")),
            "{statuses:?}"
        );

        let done = forwarded(&open).await;
        assert!(c.audit.try_recv().is_err(), "in flight");
        done.succeed();
        assert_eq!(
            logged(&mut c.audit, &mut puts).await,
            ("ok".into(), "ok".into())
        );
    }

    /// Only a server that stops gives up on a write, one its PV holds as one
    /// in flight, and its log says that nobody knows.
    #[tokio::test]
    async fn a_server_that_stops_does_not_know_how_its_open_writes_end() {
        let (db, open) = gateway_db("aud:stop", true).await;
        let (_listener, mut puts) = trapped(&db, "aud:stop");
        for pending in [true, false] {
            if !pending {
                make_ready(&db, "aud:stop");
                forwarded(&open).await.succeed();
            }
            let mut c = circuit(db.clone(), 8192);
            let [sid, _] = connected(&mut c, ["aud:stop", "aud:side"]).await;
            for frame in [
                write_notify_frame(sid, 3, 3.0),
                CaHeader::new(CA_PROTO_ECHO).to_bytes().to_vec(),
            ] {
                c.client.write_all(&frame).await.expect("request");
            }
            answer(&mut c, CA_PROTO_ECHO).await;

            c.server.abort();
            let _ = c.server.await;
            assert!(
                puts.try_recv().is_err(),
                "the circuit is gone, not the server"
            );
            drop(c.left_writes);
            assert_eq!(
                logged(&mut c.audit, &mut puts).await,
                ("unknown".into(), "unknown".into()),
                "pending: {pending}"
            );
        }
        forwarded(&open).await.succeed();
        assert!(puts.try_recv().is_err(), "each put is logged once");
    }

    /// What clients leave behind counts against the PV's limit, so no number
    /// of clients can make the server keep more.
    #[tokio::test]
    async fn the_writes_clients_leave_fill_their_pv_s_limit() {
        const LIMIT: usize = 100;
        let (db, open) = gateway_db("aud:full", false).await;
        for left in 1..=LIMIT {
            let mut c = circuit(db.clone(), 8192);
            let [sid] = connected(&mut c, ["aud:full"]).await;
            c.client
                .write_all(&write_notify_frame(sid, 1, 1.0))
                .await
                .expect("request");
            drop(c.client);
            disconnect_line(&mut c.audit).await;
            assert_eq!(open.lock().unwrap().len(), left);
        }

        let mut last = circuit(db.clone(), 8192);
        let [sid] = connected(&mut last, ["aud:full"]).await;
        last.client
            .write_all(&write_notify_frame(sid, 1, 1.0))
            .await
            .expect("request");
        // On this one-thread runtime a circuit asked later is served later.
        connected(&mut circuit(db, 8192), ["aud:side"]).await;
        assert_eq!(open.lock().unwrap().len(), LIMIT, "the PV takes no more");

        forwarded(&open).await.succeed();
        while open.lock().unwrap().len() < LIMIT {
            tokio::task::yield_now().await;
        }
        forwarded(&open).await.succeed();
        assert_eq!(
            answer(&mut last, CA_PROTO_WRITE_NOTIFY).await.cid,
            ECA_NORMAL
        );
    }

    /// A record holds the value once the put is served, so its line does not
    /// wait for the processing the put callback waits for.
    #[tokio::test]
    async fn a_record_put_callback_is_audited_when_it_is_served() {
        let db = Arc::new(PvDatabase::new());
        db.add_record(
            "aud:rec",
            Box::new(AsyncOnce {
                val: 0.0,
                pending: true,
            }),
        )
        .await
        .expect("a new record");
        let mut c = circuit(db.clone(), 8192);
        let [sid] = connected(&mut c, ["aud:rec"]).await;
        c.client
            .write_all(&write_notify_frame(sid, 1, 1.0))
            .await
            .expect("request");
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            Some("ok".into())
        );
        db.complete_async_record("aud:rec")
            .await
            .expect("still processing");
        assert_eq!(answer(&mut c, CA_PROTO_WRITE_NOTIFY).await.cid, ECA_NORMAL);
    }

    /// The audit log says why the server closed a circuit.
    #[tokio::test]
    async fn a_circuit_the_rate_limit_closes_is_audited_as_rate_limited() {
        if own_process::rerun_with_env(&[
            ("EPICS_CAS_RATE_LIMIT_MSGS_PER_SEC", "1"),
            ("EPICS_CAS_RATE_LIMIT_BURST", "1"),
            ("EPICS_CAS_RATE_LIMIT_STRIKES", "1"),
        ]) {
            return;
        }
        let mut c = circuit(Arc::new(PvDatabase::new()), 8192);
        for _ in 0..3 {
            c.client
                .write_all(&super::non_graceful_disconnect_teardown_tests::version_frame())
                .await
                .expect("request");
        }
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("rate_limited".into())
        );
    }

    #[tokio::test(start_paused = true)]
    async fn a_circuit_the_idle_timeout_closes_is_audited_as_idle() {
        if own_process::rerun_with_env(&[("EPICS_CAS_INACTIVITY_TMO", "30")]) {
            return;
        }
        let mut c = circuit(Arc::new(PvDatabase::new()), 8192);
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("idle".into())
        );
    }

    #[tokio::test]
    async fn a_circuit_a_paused_ioc_closes_is_audited_as_paused() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        let mut c = circuit(Arc::new(PvDatabase::new()), 8192);
        init_hook_announce(InitHookState::AfterCaServerPaused);
        c.client
            .write_all(&super::non_graceful_disconnect_teardown_tests::version_frame())
            .await
            .expect("request");
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("paused".into())
        );
    }

    /// What a circuit received is served before a paused IOC ends it, a put
    /// callback that waits for the last one and what is behind it included.
    #[tokio::test]
    async fn a_paused_ioc_serves_what_a_circuit_sent() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        let (db, _) = gateway_db("aud:gw", false).await;
        db.add_record(
            "aud:rec",
            Box::new(AsyncOnce {
                val: 0.0,
                pending: true,
            }),
        )
        .await
        .expect("a new record");
        let mut c = circuit(db.clone(), 8192);
        let [rec, side] = connected(&mut c, ["aud:rec", "aud:side"]).await;
        c.client
            .write_all(&write_notify_frame(rec, 1, 1.0))
            .await
            .expect("request");
        assert_eq!(
            result_before(&mut c.audit, "caput", "disconnect").await,
            Some("ok".into()),
            "the first put callback is served and holds its channel"
        );

        init_hook_announce(InitHookState::AfterCaServerPaused);
        let received = c.stats.bytes_in.load(Ordering::Relaxed);
        let batch = [write_notify_frame(rec, 2, 2.0), plain_write(side, 7.0)].concat();
        c.client.write_all(&batch).await.expect("request");
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while c.stats.bytes_in.load(Ordering::Relaxed) < received + batch.len() as u64 {
            assert!(std::time::Instant::now() < deadline, "never received");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        db.complete_async_record("aud:rec")
            .await
            .expect("still processing");

        let served = [
            result_before(&mut c.audit, "caput", "disconnect").await,
            result_before(&mut c.audit, "caput", "disconnect").await,
        ];
        assert_eq!(served, [Some("ok".into()), Some("ok".into())]);
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("paused".into())
        );
        let value = |name: &str| db.get_pv(name).expect("the PV");
        assert_eq!(value("aud:rec"), EpicsValue::Double(2.0));
        assert_eq!(value("aud:side"), EpicsValue::Double(7.0));
    }

    /// C looks for the pause before it sends (`camsgtask.c:47`), so a client
    /// with an answer from before it has its next request served.
    #[tokio::test]
    async fn a_pause_while_an_answer_goes_out_waits_for_the_next_request() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        let mut circuits = Vec::new();
        // Less than a send, and more.
        for count in [64, 4096] {
            let db = Arc::new(PvDatabase::new());
            db.add_pv("PV", EpicsValue::DoubleArray(vec![1.0; count].into()))
                .await
                .expect("add pv");
            // The answer outgrows the pipe: it is being sent until it is read.
            let mut c = circuit(db, 64);
            let [sid] = connected(&mut c, ["PV"]).await;
            c.client
                .write_all(&read_notify(sid, count as u32, 1))
                .await
                .expect("request");
            let mut header = [0; CaHeader::SIZE];
            c.client.read_exact(&mut header).await.expect("the answer");
            circuits.push((count, c));
        }

        init_hook_announce(InitHookState::AfterCaServerPaused);
        for (count, mut c) in circuits {
            let mut values = vec![0; count * size_of::<f64>()];
            c.client.read_exact(&mut values).await.expect("its values");
            c.client
                .write_all(&CaHeader::new(CA_PROTO_ECHO).to_bytes())
                .await
                .unwrap_or_else(|e| panic!("behind {count} values: {e}"));
            answer(&mut c, CA_PROTO_ECHO).await;
            assert_eq!(
                result_before(&mut c.audit, "disconnect", "caput").await,
                Some("paused".into())
            );
        }
    }

    /// A refused message is part of what was received, body and all, so a
    /// client still sending one does not keep its circuit through a pause.
    #[tokio::test]
    async fn a_paused_ioc_ends_a_circuit_that_sends_a_refused_message() {
        use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        pause::follow_ioc();
        let (db, _) = gateway_db("aud:gw", false).await;
        let mut c = circuit(db, 8192);
        let [sid] = connected(&mut c, ["aud:side"]).await;
        let mut huge = CaHeader::new(CA_PROTO_WRITE);
        huge.cid = sid;
        huge.set_payload_size(1 << 30, 1, CA_MINOR_VERSION)
            .expect("a wire header");
        c.client
            .write_all(&huge.to_bytes_extended())
            .await
            .expect("request");
        answer(&mut c, CA_PROTO_ERROR).await;

        init_hook_announce(InitHookState::AfterCaServerPaused);
        c.client.write_all(&[0; 64]).await.expect("request");
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("paused".into())
        );
    }

    #[tokio::test]
    async fn a_circuit_that_ends_with_its_server_is_audited_as_shutdown() {
        let mut c = circuit(Arc::new(PvDatabase::new()), 8192);
        drop(c._acf_reload);
        assert_eq!(
            result_before(&mut c.audit, "disconnect", "caput").await,
            Some("shutdown".into())
        );
    }
}
