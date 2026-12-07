// The remaining #[tokio::test]s here are mod-gated to `tokio_backend`: they
// drive the UDP SEARCH transport, which only exists there. The one per-test
// #[cfg(tokio_backend)] site
// (stage_c1_name_servers_only_resolves_without_binding_udp) cannot run on the
// exec backend until Stage C2/C3.

use std::collections::{BTreeMap, HashMap};
use std::net::{Ipv4Addr, SocketAddr};
use std::num::NonZeroU64;
use std::time::{Duration, Instant};

// The UDP SEARCH transport is available on **every** backend.
//
// It was host-only until `epics_base_rs::net::search_udp` existed, for two
// reasons that were both about `AsyncUdpV4` rather than about UDP:
//
//   * `AsyncUdpV4` does not compile for the embedded target — it is built
//     on `tokio::net` and `socket2`, and neither crosses to
//     `armv7-rtems-eabihf`.
//   * On any backend-free build the engine runs on a callback-pool worker
//     (`runtime::task::spawn`), where `tokio::net::UdpSocket` panics — "there
//     is no reactor running" — even when the process has a runtime somewhere
//     else, because it is not entered on that worker. Gating on
//     `not(target_os = "rtems")` named only the first reason, so a hosted
//     `EPICS_RS_BUILD_EXEC_BACKEND=thread` build compiled the UDP transport in,
//     selected it, and panicked at the first search (measured).
//
// `SearchUdpSocket` answers both: on `exec_backend` it is one wildcard socket
// with a blocking receive pump — libca's own model (one `epicsSocketCreate` at
// `udpiiu.cpp:171`, one blocking `recvfrom` at `:409`) — so
// nothing here needs a reactor and nothing here needs a gate.
// `SearchTransport::NameServersOnly` remains for C's documented UDP-free mode
// (design §4.2, §4.5); it is no longer the only mode the target has.
use bytes::{Buf, BytesMut};
use epics_base_rs::net::search_udp::{SearchDatagram, SearchUdpSocket};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::time::deadline_after;
use epics_base_rs::types::PvString;
use tokio::io::AsyncReadExt;
// The `runtime::task` seam, not `tokio::time::interval`: this engine is
// compiled for the RTEMS target, where the periodic ticker is the delayed
// callback timer and there is no tokio timer to drive tokio's own.
use epics_base_rs::runtime::task::{Period, interval};

use crate::protocol::*;

use super::circuit_breaker::CircuitBreakerRegistry;
use super::types::{ReplySetUp, SearchAttempts, SearchReason, SearchRequest, SearchResponse};
use epics_libcom_rs::cfmt::CFloat;
use std::sync::atomic::{AtomicU32, Ordering};

/// Snippet of a UDP/TCP search-response datagram, plus the address it
/// arrived from and the minor its name-service circuit's server declared
/// before it. Used to feed nameserver TCP responses through the same
/// `handle_udp_response` parser as plain UDP search replies.
type ParsedDatagram = (Vec<u8>, SocketAddr, u16);

/// Send `buf` toward `addr`, expanding to a per-interface fanout when the
/// destination is the limited broadcast `255.255.255.255` or an IPv4
/// multicast group (`224.0.0.0/4`). Per-subnet broadcasts and
/// unicast destinations route via the interface [`SearchUdpSocket`] chooses.
async fn send_with_fanout(
    socket: &SearchUdpSocket,
    buf: &[u8],
    addr: SocketAddr,
    site: &'static str,
    send_errors: &mut HashMap<SocketAddr, std::io::ErrorKind>,
) {
    let needs_fanout = match addr {
        SocketAddr::V4(v4) => v4.ip().is_broadcast() || v4.ip().is_multicast(),
        SocketAddr::V6(_) => false,
    };
    let result = if needs_fanout {
        socket.fanout_to(buf, addr, &[]).await.map(|_| ())
    } else {
        socket.send_to(buf, addr).await.map(|_| ())
    };
    match result {
        Ok(()) => {
            // libca cae597d: log once-on-recovery so operators know
            // when a broken destination came back.
            if let Some(prev) = send_errors.remove(&addr) {
                tracing::info!(
                    target: "epics_ca_rs::search",
                    %addr, site, prev_error = ?prev,
                    "search send_to: recovered"
                );
            }
        }
        Err(e) => {
            // P-7 + libca cae597d (`udpiiu::SearchDestUDP::_lastError`):
            // log on first occurrence and on error-kind change; suppress
            // repeated identical errors so a persistent EHOSTUNREACH
            // doesn't flood the log at search rate.
            let kind = e.kind();
            let prev = send_errors.insert(addr, kind);
            if prev != Some(kind) {
                tracing::warn!(
                    target: "epics_ca_rs::search",
                    %addr,
                    site,
                    error = %e,
                    "search send_to failed"
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Configuration constants
// ---------------------------------------------------------------------------

/// pvxs `client.cpp::nBuckets`. 30 buckets at 1 s normal interval gives
/// each pending search a 30-second slot rotation — cooperative tick
/// caps UDP search traffic at roughly `pending.len() / 30` packets per
/// second instead of letting every channel fire on its own backoff.
const N_SEARCH_BUCKETS: usize = 30;

/// How far past the bucket it is due in a search may spill: half the ring,
/// so one entering it goes out within half the max search period.
const RING_SPILL_WINDOW: usize = N_SEARCH_BUCKETS / 2;

/// The searches a bucket holds before the next one is used, whatever the
/// ring holds: about five datagrams.
const RING_BUCKET_FLOOR: usize = 100;

mod ring {
    use std::collections::BTreeSet;

    use super::{N_SEARCH_BUCKETS, RING_BUCKET_FLOOR, RING_SPILL_WINDOW};

    /// The ring's buckets. A tick sends its bucket all at once, so a search
    /// goes in only through [`Self::insert`], which holds every bucket to the
    /// cap: entering the ring or re-armed in it, one due in a full bucket
    /// spills to the next, and cohorts escalating in step cannot meet in one
    /// tick.
    pub(super) struct SearchRing {
        /// Sets, so a beacon anomaly that takes every channel out of the ring
        /// does not scan a bucket per channel.
        buckets: Vec<BTreeSet<u32>>,
        len: usize,
    }

    impl SearchRing {
        pub(super) fn new() -> Self {
            Self {
                buckets: (0..N_SEARCH_BUCKETS).map(|_| BTreeSet::new()).collect(),
                len: 0,
            }
        }

        /// `cid`, in no bucket, goes in the first bucket from `due` holding
        /// fewer than `ceil((len + 1) / RING_SPILL_WINDOW)`, or the floor,
        /// which is returned. The window's buckets cannot all hold that many.
        pub(super) fn insert(&mut self, cid: u32, due: usize) -> usize {
            let cap = (self.len + 1)
                .div_ceil(RING_SPILL_WINDOW)
                .max(RING_BUCKET_FLOOR);
            let b = (0..RING_SPILL_WINDOW)
                .map(|k| (due + k) % N_SEARCH_BUCKETS)
                .find(|&b| self.buckets[b].len() < cap)
                .expect("the window's buckets hold at most the ring, below window * cap");
            if self.buckets[b].insert(cid) {
                self.len += 1;
            }
            b
        }

        pub(super) fn remove(&mut self, cid: u32, bucket: usize) {
            if self.buckets[bucket].remove(&cid) {
                self.len -= 1;
            }
        }

        /// `bucket`'s searches for which `pred` holds, taken out in order.
        #[cfg(ca_beacon_monitor)]
        pub(super) fn take_if(
            &mut self,
            bucket: usize,
            mut pred: impl FnMut(u32) -> bool,
        ) -> Vec<u32> {
            let taken: Vec<u32> = self.buckets[bucket]
                .extract_if(.., |&cid| pred(cid))
                .collect();
            self.len -= taken.len();
            taken
        }

        /// `bucket`'s searches, taken out for its tick.
        pub(super) fn take(&mut self, bucket: usize) -> BTreeSet<u32> {
            let taken = std::mem::take(&mut self.buckets[bucket]);
            self.len -= taken.len();
            taken
        }

        pub(super) fn buckets(&self) -> &[BTreeSet<u32>] {
            &self.buckets
        }
    }
}
use ring::SearchRing;

/// Compute the next-retry bucket for a search that just transmitted.
/// Mirrors pvxs `tickSearch` (client.cpp:1193-1206):
///
///   `next = (idx + nSearch) % nBuckets`, where `nSearch` is the
///   per-channel attempt counter, capped at `nBuckets`. Each retry
///   pushes the search forward by one more bucket: 1 s, 2 s, 3 s,
///   ..., capping at the 30 s ring period.
///
/// Cascade smoothing (line 1199-1206 in pvxs): when the chosen
/// `next` bucket is overloaded relative to the bucket immediately
/// after it (>100 entries more), defer to that one. Distributes a
/// mass-disconnect across two ticks instead of one. Threshold is
/// strictly `>` 100, matching pvxs.
///
/// `attempt` is 1-based (1 means "this is the first retransmit
/// after the initial bucket-fire"). The earlier
/// `RETRY_HOLDOFF_CYCLES = 10` mechanism conflated pvxs's pre-
/// CREATE_CHANNEL holdoff (which only applies to the
/// `Channel::Connecting` state) with the steady-state retry
/// cadence; pvxs uses the `nSearch` increment for the latter.
fn cascade_smoothed_next(
    current_bucket: usize,
    attempt: u32,
    bucket_sizes: impl Fn(usize) -> usize,
) -> usize {
    let n_search = (attempt as usize).min(N_SEARCH_BUCKETS);
    let next = (current_bucket + n_search) % N_SEARCH_BUCKETS;
    let nextnext = (next + 1) % N_SEARCH_BUCKETS;
    let next_n = bucket_sizes(next);
    let nextnext_n = bucket_sizes(nextnext);
    if next_n > nextnext_n && next_n - nextnext_n > 100 {
        nextnext
    } else {
        next
    }
}

/// C default for `EPICS_CA_MAX_SEARCH_PERIOD`
/// (`epics-base:modules/ca/src/client/udpiiu.h:87`,
/// `maxSearchPeriodDefault = 5.0 * 60.0`) — a hand-copy, in C, of the parameter's
/// compiled default. Here it comes from the generated `ENV_PARAM` table, so the
/// two cannot disagree.
fn max_search_period_default_secs() -> f64 {
    epics_base_rs::runtime::env_table::EPICS_CA_MAX_SEARCH_PERIOD
        .default_str()
        .parse()
        .expect("EPICS_CA_MAX_SEARCH_PERIOD's compiled default is a number")
}

/// C lower bound for `EPICS_CA_MAX_SEARCH_PERIOD`
/// (`epics-base:modules/ca/src/client/udpiiu.h:88`,
/// `maxSearchPeriodLowerLimit = 60.0`).
const MAX_SEARCH_PERIOD_LOWER_LIMIT_SECS: f64 = 60.0;

/// C `minRoundTripEstimate` (`epics-base:modules/ca/src/client/udpiiu.h:85`,
/// `32e-3`) — the bottom rung of C's search-timer ladder, and the unit the
/// upper bound below is expressed in.
const MIN_ROUND_TRIP_ESTIMATE_SECS: f64 = 32e-3;

/// C `channelNode::getMaxSearchTimerCount()`
/// (`epics-base:modules/ca/src/client/nciu.cpp:606-611`): the channel-state
/// enum holds `cs_searchReqPending0 .. cs_searchReqPending17`, so the ladder
/// is 18 rungs and cannot express a period past
/// `(1 << 17) * minRoundTripEstimate`.
const MAX_SEARCH_TIMER_COUNT: u32 = 18;

/// The period C's ladder tops out at: `(1 << (nTimers - 1)) * RTT`
/// = `131072 * 0.032` = 4194.304 s. C prints exactly this figure when it
/// clamps (`udpiiu.cpp:105-107`).
fn max_search_period_upper_limit_secs() -> f64 {
    f64::from(1u32 << (MAX_SEARCH_TIMER_COUNT - 1)) * MIN_ROUND_TRIP_ESTIMATE_SECS
}

/// C `getNTimers` (`epics-base:modules/ca/src/client/udpiiu.cpp:96-99`):
/// `static_cast<unsigned>(1.0 + log(maxPeriod / minRoundTripEstimate) / log(2.0))`.
///
/// Written with the same `ln(x) / ln(2)` C uses rather than `log2`, which is a
/// different libm routine and can land the boundary case on the other side of
/// the truncation.
fn search_timer_count(period_secs: f64) -> u32 {
    (1.0 + (period_secs / MIN_ROUND_TRIP_ESTIMATE_SECS).ln() / std::f64::consts::LN_2) as u32
}

/// `EPICS_CA_MAX_SEARCH_PERIOD` resolution, faithful
/// to C `udpiiu.cpp::getMaxPeriod` (`epics-base:modules/ca/src/client/udpiiu.cpp:68-94`):
///
/// - env unset → the documented default of 300 s.
/// - env set to a finite positive real number → that value, clamped *up*
///   to the 60 s lower limit if below it. C applies no upper clamp
///   to the period itself (the upper bound is on the derived timer
///   count, not the period).
/// - env set to anything else — not a number, `nan`, `inf`, zero or
///   negative → the 300 s default, said out loud.
///
/// Called once per search engine, by its entry point: C `udpiiu`'s
/// constructor calls `getMaxPeriod` once per context and keeps the result.
fn resolve_max_search_period_secs() -> f64 {
    let param = epics_base_rs::runtime::env_table::EPICS_CA_MAX_SEARCH_PERIOD;
    let name = param.name();
    let default_secs = max_search_period_default_secs();
    // Unset resolves to the compiled default string and parses, silently — so
    // only a set-but-bad value reaches the error arm.
    let v = match param.double() {
        Ok(v) if v.is_finite() && v > 0.0 => v,
        // C `getMaxPeriod` (`udpiiu.cpp:77`, `:86-92`), verbatim.
        _ => {
            epics_libcom_rs::stderr_println!("EPICS \"{name}\" was not a positive real number");
            epics_libcom_rs::stderr_println!(
                "Setting \"{name}\" = {:.6} seconds",
                CFloat(default_secs)
            );
            return default_secs;
        }
    };
    // C `udpiiu.cpp:78-84`: below the 60 s lower limit, say so and clamp.
    if v < MAX_SEARCH_PERIOD_LOWER_LIMIT_SECS {
        epics_libcom_rs::stderr_println!("\"{name}\" out of range (low)");
        epics_libcom_rs::stderr_println!(
            "Setting \"{name}\" = {:.6} seconds",
            CFloat(MAX_SEARCH_PERIOD_LOWER_LIMIT_SECS)
        );
        return MAX_SEARCH_PERIOD_LOWER_LIMIT_SECS;
    }
    // C's upper bound is not on the period: `getNTimers` (`udpiiu.cpp:96-111`)
    // turns the period into a rung count on the RTT-doubling ladder and clamps
    // THAT to 18, so a period the ladder cannot reach is refused with the
    // "(high)" pair and the search cadence tops out at the 18th rung. Recompute
    // the count with C's expression — `1.0 + log(period/RTT)/log(2.0)`,
    // truncated by `static_cast<unsigned>` — rather than a threshold in
    // seconds, so the boundary lands on the same side as C's for every input:
    // 8388.607 passes, 8388.608 (== 0.032 * 2^18) clamps, verified against the
    // compiled caget.
    if search_timer_count(v) > MAX_SEARCH_TIMER_COUNT {
        let capped = max_search_period_upper_limit_secs();
        epics_libcom_rs::stderr_println!("\"{name}\" out of range (high)");
        epics_libcom_rs::stderr_println!("Setting \"{name}\" = {:.6} seconds", CFloat(capped));
        return capped;
    }
    v
}

/// Normal tick cadence. Rust's search model is structurally
/// different from C's per-cid exponential-backoff timer wheel — a
/// fixed `N_SEARCH_BUCKETS = 30` ring advancing one bucket per tick
/// caps the per-cid retry period at `N_SEARCH_BUCKETS * tick`. To
/// honour `EPICS_CA_MAX_SEARCH_PERIOD` we derive the tick so that
/// one full ring revolution equals the resolved period:
/// `tick = period / N_SEARCH_BUCKETS`.
///
/// With the C-faithful period (default 300 s, lower-limited at
/// 60 s — see [`resolve_max_search_period_secs`]) the tick is always
/// `>= 60/30 = 2 s`; the default 300 s yields a 10 s tick.
///
/// DESIGN NOTE — intentional cadence deviation from libca. Upstream CA
/// seeds each channel's UDP search timer from `minRoundTripEstimate`
/// (32 ms; `epics-base:modules/ca/src/client/udpiiu.h:85`) and doubles
/// the period per miss — `(1 << index) * RTT`
/// (`searchTimer.cpp:391-395`) — up to `maxSearchPeriod`. This client
/// keeps that ladder only below this tick: a new or reconnecting channel
/// climbs the early rungs ([`EarlyRung`]), libca's timers whose period is
/// below the tick, up to 8.192 s, with libca's round-trip estimate and
/// frames-per-try congestion control, so a lost initial SEARCH is re-sent
/// within the first second and a burst of new channels is paced as libca
/// paces it. A search unanswered on the top early rung, or one a rung held
/// through a round that lost a reply and would send only after the ring
/// would, goes to the max-period-derived 30-bucket ring, which re-sends every
/// search it holds within the period, in place
/// of libca's upper timers: with nothing answering those send one datagram
/// an expiry and leave a backlog unsearched for hours, past the bound
/// CAref.html gives `EPICS_CA_MAX_SEARCH_PERIOD`. A search due in a ring bucket that
/// holds a fifteenth of the ring, or 100, entering the ring or re-armed in
/// it, spills to the next ([`SearchRing::insert`]). The disconnect governor
/// releases a channel onto the first early rung, as C installs it
/// in the first timer. A beacon anomaly moves the ring's searches to the
/// eighth rung, as `udpiiu::beaconAnomalyNotify` moves the channels of the
/// timers above it (`udpiiu.cpp:1201-1209`), but one an earlier anomaly moved
/// that nothing has sent since, and leaves the early rungs, and so new
/// channels, alone; while the eighth rung is not faster than the tick, they
/// enter the ring again.
fn normal_tick_for(period_secs: f64) -> Period {
    Period::at_least(
        crate::estdlib::duration_from_secs(period_secs / N_SEARCH_BUCKETS as f64),
        MIN_NORMAL_TICK,
    )
}

/// The tick at the resolver's 60 s lower limit: 60 / `N_SEARCH_BUCKETS`.
const MIN_NORMAL_TICK: Period = Period::from_secs(NonZeroU64::new(2).unwrap());

/// C `maxRoundTripEstimate` (`udpiiu.h:86`).
const MAX_ROUND_TRIP_ESTIMATE_SECS: f64 = 30.0;

/// C `initialTriesPerFrame` and `maxTriesPerFrame` (`searchTimer.cpp:36-37`):
/// the datagrams one rung's expiry may send, before and at most after the
/// congestion control has raised it.
const INITIAL_TRIES_PER_FRAME: f64 = 1.0;
const MAX_TRIES_PER_FRAME: f64 = 64.0;

/// C `sequenceNoIsValid` (`caProto.h:128`): a datagram's VERSION header
/// carries a sequence number the server echoes.
const SEQUENCE_NO_IS_VALID: u16 = 1;

/// C `udpiiu::beaconAnomalyTimerIndex` (`udpiiu.cpp:158-162`), 8.192 s at
/// the round-trip floor: where a beacon anomaly moves the ring's searches,
/// and the slowest timer C never boosts (`searchTimer.cpp:138`,
/// `boostPossible`).
const BEACON_ANOMALY_RUNG: usize = 8;

/// The early rungs below the ring's `tick` at the round-trip floor: libca's
/// timers whose period, `(1 << i) * 32 ms`, the ring's first tick would not
/// beat, up to the slowest one C never boosts, so no early rung needs C's
/// boost.
fn early_rung_count(tick: Duration) -> usize {
    (0..=BEACON_ANOMALY_RUNG)
        .take_while(|&i| f64::from(1u32 << i) * MIN_ROUND_TRIP_ESTIMATE_SECS < tick.as_secs_f64())
        .count()
        .max(1)
}

/// C `disconnectGovernorPeriod` (`disconnectGovernorTimer.cpp:27`): the
/// period of the free-running timer that releases governed channels.
const DISCONNECT_GOVERNOR_PERIOD: Period = Period::from_secs(NonZeroU64::new(10).unwrap());

/// `EPICS_CA_DNS_REFRESH_SECS` when unset, zero or not a number.
const DEFAULT_DNS_REFRESH: Period = Period::from_secs(NonZeroU64::new(60).unwrap());

/// Maximum bytes per outbound UDP datagram.
const MAX_UDP_SEND: usize = 1024;

/// Penalty hold-off after a failed connect to a server.
const PENALTY_DURATION: Duration = Duration::from_secs(30);

// ---------------------------------------------------------------------------
// Per-channel search state
// ---------------------------------------------------------------------------

/// Where a pending search waits for its next SEARCH.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slot {
    /// In early rung `rung`'s request list (C `cs_searchReqPending<n>`), at
    /// list position `key`: sent at one of the rung's next expiries, or
    /// moved to the ring if the ring would send it sooner.
    EarlyReq { rung: usize, key: i64 },
    /// Sent at early rung `rung`'s last expiry (C `cs_searchRespPending<n>`),
    /// and `replied` once a reply has counted toward that round: a reply
    /// this client drops leaves the search here, and a later one must not
    /// count again.
    EarlyResp {
        rung: usize,
        key: i64,
        replied: bool,
    },
    /// In `buckets[i]`: sent when the bucket tick reaches it.
    Bucket(usize),
    /// Held by the disconnect governor (C `cs_disconnGov`): in no bucket, so
    /// neither a bucket tick nor an early rung sends it, until the
    /// governor's next tick releases it as a new search
    /// ([`release_governed`]).
    Governed,
}

struct PendingSearch {
    #[allow(dead_code)]
    cid: u32,
    #[allow(dead_code)]
    pv_name: PvString,
    /// Pre-built payload: SEARCH header + padded PV name (no VERSION prefix).
    search_payload: Vec<u8>,
    /// Where this search waits for its next SEARCH.
    slot: Slot,
    /// Number of times this search has been broadcast. 0 before the
    /// first transmit; doubles as the pvxs `nSearch` counter that
    /// controls retry-bucket escalation in `cascade_smoothed_next`
    /// — each retry pushes the search forward by `min(attempt,
    /// nBuckets)` buckets, giving the 1 s, 2 s, 3 s, ..., 30 s
    /// pattern.
    attempt: u32,
    #[allow(dead_code)]
    last_attempt: Option<Instant>,
    /// A beacon anomaly moved it to the eighth rung and nothing has sent it
    /// since: a later anomaly leaves it where it is.
    #[cfg(ca_beacon_monitor)]
    moved_unsent: bool,
}

impl PendingSearch {
    fn new(cid: u32, pv_name: PvString, slot: Slot) -> Self {
        Self {
            cid,
            search_payload: build_search_payload(cid, pv_name.as_bytes()),
            pv_name,
            slot,
            attempt: 0,
            last_attempt: None,
            #[cfg(ca_beacon_monitor)]
            moved_unsent: false,
        }
    }

    /// A SEARCH for it went out at `now`.
    fn sent(&mut self, now: Instant) {
        self.last_attempt = Some(now);
        #[cfg(ca_beacon_monitor)]
        {
            self.moved_unsent = false;
        }
    }
}

// ---------------------------------------------------------------------------
// Early rungs
// ---------------------------------------------------------------------------

/// C `udpiiu::rtteMean` / `rtteMeanDev` (`udpiiu.cpp:1308-1329`): the search
/// round-trip estimate every early rung's period is a power-of-two multiple
/// of.
struct RoundTripEstimate {
    mean: f64,
    mean_dev: f64,
}

impl RoundTripEstimate {
    fn new() -> Self {
        Self {
            mean: MIN_ROUND_TRIP_ESTIMATE_SECS,
            mean_dev: 0.0,
        }
    }

    fn update(&mut self, measured: f64) {
        let measured = measured.clamp(MIN_ROUND_TRIP_ESTIMATE_SECS, MAX_ROUND_TRIP_ESTIMATE_SECS);
        let error = measured - self.mean;
        self.mean += 0.125 * error;
        self.mean_dev += 0.25 * (error.abs() - self.mean_dev);
    }

    fn get(&self) -> f64 {
        self.mean + 4.0 * self.mean_dev
    }
}

/// The datagrams one send round carried, C `dgSeqNoAtTimerExpireBegin` /
/// `End`, and when it went out, C `timeAtLastSend`.
#[derive(Clone, Copy)]
struct SendRound {
    seq_begin: u32,
    seq_end: u32,
    at: Instant,
}

impl SendRound {
    /// C `searchTimer`'s constructor (`searchTimer.cpp:45-56`).
    fn new(at: Instant) -> Self {
        Self {
            seq_begin: 0,
            seq_end: 0,
            at,
        }
    }

    /// C `searchTimer::uninstallChanDueToSuccessfulSearchResponse`
    /// (`searchTimer.cpp:335-346`): the round trip a reply times when it
    /// echoes one of this round's datagrams, or echoes none.
    fn round_trip(&self, seq: Option<u32>, now: Instant) -> Option<f64> {
        seq.is_none_or(|s| self.seq_begin <= s && s <= self.seq_end)
            .then(|| now.saturating_duration_since(self.at).as_secs_f64())
    }
}

/// C `searchTimer::period` (`searchTimer.cpp:391-395`), at most the ring's
/// `tick`: a channel joins an early rung only while the rung is faster than
/// the ring, and a later rise in the round-trip estimate must not hold it
/// past a tick, where C's uncapped period can hold it for minutes.
fn rung_period(index: usize, rtte: &RoundTripEstimate, tick: Duration) -> Duration {
    crate::estdlib::duration_from_secs(f64::from(1u32 << index) * rtte.get()).min(tick)
}

/// One of libca's search timers (`searchTimer.cpp`) below the ring's tick.
/// Its lists map a list position to a cid; the cid's [`PendingSearch::slot`]
/// names the list.
struct EarlyRung {
    /// C `chanListReqPending`.
    req: BTreeMap<i64, u32>,
    /// C `chanListRespPending`.
    resp: BTreeMap<i64, u32>,
    /// A period after the last round, or earlier per
    /// [`Self::restart_if_answered`].
    next_expiry: Instant,
    /// The last expiry's round.
    last: SendRound,
    frames_per_try: f64,
    frames_per_try_congest_thresh: f64,
    search_attempts: u32,
    search_responses: u32,
    /// Every search of the last round answered, set by the reply completing
    /// it; a round that sent none is answered, one that sent any is not
    /// until then.
    answered: bool,
    /// The request list's keys below this were in line when the last round
    /// went out: the searches its rating speaks for.
    held_below: i64,
}

impl EarlyRung {
    fn new(index: usize, rtte: &RoundTripEstimate, tick: Duration, now: Instant) -> Self {
        Self {
            req: BTreeMap::new(),
            resp: BTreeMap::new(),
            next_expiry: deadline_after(now, rung_period(index, rtte, tick)),
            last: SendRound::new(now),
            frames_per_try: INITIAL_TRIES_PER_FRAME,
            frames_per_try_congest_thresh: f64::MAX,
            search_attempts: 0,
            search_responses: 0,
            answered: true,
            held_below: 0,
        }
    }

    fn is_idle(&self) -> bool {
        self.req.is_empty() && self.resp.is_empty()
    }

    /// Expire now if channels wait and the last round is answered. C
    /// restarts its timer only when the completing reply lands while
    /// channels wait (`searchTimer.cpp:349-356`) and otherwise holds a later
    /// channel to the timer's phase, a period for each channel of a caller
    /// creating them one at a time; a round with a search lost or withdrawn
    /// still spaces the next by a period.
    fn restart_if_answered(&mut self, now: Instant) {
        if self.answered && !self.req.is_empty() {
            self.next_expiry = self.next_expiry.min(now);
        }
    }

    /// The searches past the first `keep` of the request list that were in
    /// line when the last round went out, taken out in list order. They lead
    /// the list, so any that joined since keep their place.
    fn take_held_past(&mut self, keep: usize) -> Vec<u32> {
        let Some(&from) = self.req.keys().nth(keep) else {
            return Vec::new();
        };
        let mut past = self.req.split_off(&from);
        self.req.append(&mut past.split_off(&self.held_below));
        past.into_values().collect()
    }

    /// C `searchTimer::expire`'s congestion control
    /// (`searchTimer.cpp:209-238`): a round answered in full doubles the
    /// frames per try up to the threshold and creeps past it; any loss halves
    /// the threshold and restarts from one frame.
    fn rate_last_round(&mut self) {
        if self.search_attempts == 0 {
            return;
        }
        if self.search_responses == self.search_attempts {
            if self.frames_per_try < MAX_TRIES_PER_FRAME {
                if self.frames_per_try < self.frames_per_try_congest_thresh {
                    self.frames_per_try =
                        (2.0 * self.frames_per_try).min(self.frames_per_try_congest_thresh);
                } else {
                    self.frames_per_try += 1.0 / self.frames_per_try;
                }
            }
        } else {
            self.frames_per_try_congest_thresh = self.frames_per_try / 2.0;
            self.frames_per_try = INITIAL_TRIES_PER_FRAME;
        }
    }
}

/// C `udpiiu::xmitBuf`: a SEARCH datagram being filled behind the VERSION
/// header that carries its sequence number.
struct Datagram {
    buf: Vec<u8>,
    seq: u32,
}

impl Datagram {
    fn new(seq: u32) -> Self {
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        version.data_type = SEQUENCE_NO_IS_VALID;
        version.cid = seq;
        let mut buf = Vec::with_capacity(MAX_UDP_SEND);
        buf.extend_from_slice(&version.to_bytes());
        Self { buf, seq }
    }

    fn is_empty(&self) -> bool {
        self.buf.len() <= CaHeader::SIZE
    }

    /// C `udpiiu::pushDatagramMsg`, except that an empty datagram takes any
    /// search, so one too long for `MAX_UDP_SEND` goes alone instead of
    /// stalling its rung.
    fn push(&mut self, payload: &[u8]) -> bool {
        if !self.is_empty() && self.buf.len() + payload.len() > MAX_UDP_SEND {
            return false;
        }
        self.buf.extend_from_slice(payload);
        true
    }
}

/// C `udpiiu::datagramFlush` (`udpiiu.cpp:1120-1141`): a datagram holding a
/// search is sent, its sequence number becomes the last one used, and the
/// next datagram carries the one after.
fn flush(frame: &mut Datagram, last_seq: &mut u32, frames: &mut Vec<Vec<u8>>) -> bool {
    if frame.is_empty() {
        return false;
    }
    *last_seq = frame.seq;
    let next = Datagram::new(frame.seq.wrapping_add(1));
    frames.push(std::mem::replace(frame, next).buf);
    true
}

// ---------------------------------------------------------------------------
// Penalty box
// ---------------------------------------------------------------------------

struct PenaltyEntry {
    until: Instant,
}

// ---------------------------------------------------------------------------
// Top-level engine state
// ---------------------------------------------------------------------------

struct SearchEngineState {
    pending: HashMap<u32, PendingSearch>,
    /// The early rungs, C `udpiiu::ppSearchTmr` below the ring's tick.
    rungs: Vec<EarlyRung>,
    rtte: RoundTripEstimate,
    /// The ring's tick: a search whose next early rung would be as slow
    /// hands over to the ring.
    tick: Duration,
    /// The next list position at an early rung list's tail, and the last
    /// one used at a head. All lists share them, so a key taken at a tail
    /// sorts after every key in its list and one taken at a head before.
    tail_key: i64,
    head_key: i64,
    ring: SearchRing,
    current_bucket: usize,
    /// The ring's last tick: every tick opens a window, as C
    /// `searchTimer::expire` does whether or not it sends.
    ring_last: SendRound,
    /// Shared per-channel SEARCH attempt counter — bumped on every
    /// fanout (each early-rung and bucket-tick send) so
    /// [`super::CaChannel::search_attempts`] (CA-035) returns the
    /// same number `ca_search_attempts(chid)` returns in libca.
    /// Entry is removed on Cancel and on successful CREATE_CHANNEL
    /// reply (mirrors C reset on circuit attach).
    attempts: SearchAttempts,
    penalty: HashMap<SocketAddr, PenaltyEntry>,
    /// Per-server failure-pattern tracker. Sits on top of the single-shot
    /// `penalty` box: when failures repeat within a window, the breaker
    /// trips OPEN with an exponentially-doubled cooldown so we don't
    /// hammer a flapping server.
    breakers: CircuitBreakerRegistry,
    /// The last sequence number a SEARCH datagram's VERSION header carried
    /// with the `sequenceNoIsValid` marker (C `udpiiu::sequenceNumber`). The
    /// server echoes it, and an echo from the last round of the rung or ring
    /// holding the search times the round trip; resolution never depends on
    /// it (see `handle_search_response`).
    dgram_seq: u32,
    /// `EPICS_RS_CLIENT_IGNORE` filter snapshot taken at startup.
    /// Rust-only client-side extension — NOT the C
    /// `EPICS_IOC_IGNORE_SERVERS` (server-side; see
    /// `client::epics_rs_client_ignore` docstring for the naming
    /// rationale). Any SEARCH reply whose announced server IP — or
    /// the datagram source IP — appears here is dropped before the
    /// per-channel attempt counter is consulted. Held in `HashSet`
    /// for O(1) lookup; updated only at engine start (env changes
    /// mid-run are not picked up to keep the hot path lock-free).
    ignored_servers: std::collections::HashSet<Ipv4Addr>,
    /// Per-cid resolved-server tracker for
    /// multiply-defined-PV detection. libca
    /// `cac.cpp::transferChanToVirtCircuit` (lines 591-661) consults
    /// the channel's currently-resolved circuit address on EVERY
    /// SEARCH reply for a known cid — the detection window extends
    /// until the `nciu` is destroyed (Cancel / channel drop), not
    /// just until first CREATE_CHAN ack. Earlier Rust cleared this
    /// map on `remove_channel` which fired from `ConnectResult{
    /// success:true}` too, closing the detection window at the very
    /// moment the duplicate-detect was most useful (a slower second
    /// IOC replying after the connect handshake completed). Now
    /// `Cancel`-only clears. Bounded at
    /// `MULTIPLY_DEFINED_RESOLVED_CAP` to cap memory.
    resolved: HashMap<u32, Resolved>,
    /// EPICS_CA_SERVER_PORT at engine start (C `udpiiu::serverPort`): the
    /// port a reply older than CA 4.5 is dialled at.
    server_port: u16,
}

const MULTIPLY_DEFINED_RESOLVED_CAP: usize = 1024;

/// libca keeps a multiply-defined report only while its host-name lookup is
/// queued, and queues at most 16 (`ipAddrToAsciiAsynchronous.cpp:434`); a
/// report past them still goes out, at once.
const MULTIPLY_DEFINED_REPORTED_CAP: usize = 16;

/// The server a channel's search resolved to, and each other server whose
/// reply for it was reported multiply defined.
struct Resolved {
    pv_name: PvString,
    server: SocketAddr,
    /// One IOC on several interfaces answers one search once per path;
    /// libca warns once for it, so each server is reported once. A server
    /// past [`MULTIPLY_DEFINED_REPORTED_CAP`] is reported on every reply,
    /// as libca reports them all.
    reported: Vec<SocketAddr>,
}

impl SearchEngineState {
    #[cfg(test)]
    fn new() -> Self {
        Self::with_attempts(
            std::sync::Arc::new(dashmap::DashMap::new()),
            normal_tick_for(max_search_period_default_secs()).get(),
            Instant::now(),
        )
    }

    /// The early rungs start together, as C `udpiiu`'s constructor starts
    /// its timers (`udpiiu.cpp:305-308`).
    fn with_attempts(attempts: SearchAttempts, tick: Duration, now: Instant) -> Self {
        let rtte = RoundTripEstimate::new();
        let rungs = (0..early_rung_count(tick))
            .map(|i| EarlyRung::new(i, &rtte, tick, now))
            .collect();
        Self {
            pending: HashMap::new(),
            rungs,
            rtte,
            tick,
            tail_key: 1,
            head_key: 0,
            ring: SearchRing::new(),
            current_bucket: 0,
            ring_last: SendRound::new(now),
            attempts,
            penalty: HashMap::new(),
            breakers: CircuitBreakerRegistry::new(),
            dgram_seq: 0,
            ignored_servers: super::epics_rs_client_ignore().into_iter().collect(),
            resolved: HashMap::new(),
            server_port: epics_base_rs::runtime::net::ca_server_port(),
        }
    }

    /// Take `cid` out of `pending` and out of the list that holds it.
    fn take_pending(&mut self, cid: u32) -> Option<PendingSearch> {
        let p = self.pending.remove(&cid)?;
        self.delist(cid, p.slot);
        Some(p)
    }

    /// Take `cid` out of the list `slot` names.
    fn delist(&mut self, cid: u32, slot: Slot) {
        match slot {
            Slot::EarlyReq { rung, key } => {
                self.rungs[rung].req.remove(&key);
            }
            Slot::EarlyResp { rung, key, .. } => {
                self.rungs[rung].resp.remove(&key);
            }
            Slot::Bucket(b) => self.ring.remove(cid, b),
            Slot::Governed => {}
        }
    }

    /// C `searchTimer::installChannel`: `cid` joins the tail of early rung
    /// `rung`'s request list.
    fn install_early(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        let key = self.tail_key;
        self.tail_key += 1;
        let r = &mut self.rungs[rung];
        r.req.insert(key, cid);
        r.restart_if_answered(now);
        Slot::EarlyReq { rung, key }
    }

    /// Put `cid`, in no list, on early rung `rung`, or in the ring when that
    /// rung is past the top or as slow as the ring's tick.
    fn enlist_from(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        if rung < self.rungs.len() && rung_period(rung, &self.rtte, self.tick) < self.tick {
            self.install_early(rung, cid, now)
        } else {
            self.enter_ring(cid)
        }
    }

    /// `cid`, in no list, enters the ring due in the bucket the next tick
    /// sends, so a mass of searches entering together spills over the window
    /// instead of going out in one burst.
    fn enter_ring(&mut self, cid: u32) -> Slot {
        Slot::Bucket(self.ring.insert(cid, self.current_bucket))
    }

    /// [`Self::enlist_from`] for a pending `cid`, its ring escalation
    /// starting over.
    fn climb_to(&mut self, rung: usize, cid: u32, now: Instant) {
        let slot = self.enlist_from(rung, cid, now);
        self.relisted(cid, slot);
    }

    /// A pending `cid` now waits in `slot`, its ring escalation starting
    /// over.
    fn relisted(&mut self, cid: u32, slot: Slot) {
        if let Some(p) = self.pending.get_mut(&cid) {
            p.slot = slot;
            p.attempt = 0;
        }
    }

    /// C `udpiiu::beaconAnomalyNotify` (`udpiiu.cpp:1201-1209`): the
    /// searches the ring holds move to the tail of the eighth rung, in the
    /// order the ring would send them, their escalation starting over, as C
    /// moves the channels of every timer above `beaconAnomalyTimerIndex`.
    /// One an earlier anomaly moved that nothing has sent since stays: the
    /// rung that held it through a lost round handed it back, and moving it
    /// again at every anomaly would keep it from the ring for good. Searches
    /// on the early rungs keep their places, as C's lower timers keep theirs,
    /// and governed ones stay governed.
    #[cfg(ca_beacon_monitor)]
    fn beacon_anomaly(&mut self, now: Instant) {
        let current = self.current_bucket;
        let Self { ring, pending, .. } = self;
        let moved: Vec<u32> = (0..N_SEARCH_BUCKETS)
            .flat_map(|k| {
                ring.take_if((current + k) % N_SEARCH_BUCKETS, |cid| {
                    !pending.get(&cid).is_some_and(|p| p.moved_unsent)
                })
            })
            .collect();
        for cid in moved {
            self.climb_to(BEACON_ANOMALY_RUNG, cid, now);
            if let Some(p) = self.pending.get_mut(&cid) {
                p.moved_unsent = true;
            }
        }
    }

    /// When the earliest early rung holding a channel expires.
    fn next_due(&self) -> Option<Instant> {
        self.rungs
            .iter()
            .filter(|r| !r.is_idle())
            .map(|r| r.next_expiry)
            .min()
    }

    /// Every due early rung's expiry, earliest first as C's timer queue runs
    /// them. Returns the datagrams to send.
    fn expire_due(&mut self, now: Instant) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        while let Some(rung) = (0..self.rungs.len())
            .filter(|&i| !self.rungs[i].is_idle() && self.rungs[i].next_expiry <= now)
            .min_by_key(|&i| self.rungs[i].next_expiry)
        {
            frames.append(&mut self.expire(rung, now));
        }
        frames
    }

    /// C `searchTimer::expire` (`searchTimer.cpp:132-292`): the unanswered
    /// channels climb a rung, or hand over to the ring from the top one; the
    /// round is rated; and the waiting channels are packed into at most
    /// `frames_per_try` datagrams, the rest staying in line. When the rated
    /// round lost a reply, those it held in line that the rung, sending this
    /// round's count a period, would reach only after the ring's
    /// [`RING_SPILL_WINDOW`] ticks go to the ring, which sends them sooner. C
    /// leaves them all in line (`searchTimer.cpp:253-257`), and with nothing
    /// answering one datagram an expiry holds a backlog for hours on its
    /// slowest timers. A round answered in full keeps the backlog: its last
    /// reply sends the next round at once, at twice the datagrams. Returns
    /// the datagrams to send.
    fn expire(&mut self, rung: usize, now: Instant) -> Vec<Vec<u8>> {
        let period = rung_period(rung, &self.rtte, self.tick);
        self.rungs[rung].next_expiry = deadline_after(now, period);
        // C `udpiiu::noSearchRespNotify`.
        for cid in std::mem::take(&mut self.rungs[rung].resp).into_values() {
            self.climb_to(rung + 1, cid, now);
        }

        let Self {
            pending,
            rungs,
            tail_key,
            head_key,
            dgram_seq,
            attempts,
            ..
        } = self;
        let r = &mut rungs[rung];
        let lost = r.search_responses < r.search_attempts;
        r.rate_last_round();
        let seq_begin = dgram_seq.wrapping_add(1);
        r.search_attempts = 0;
        r.search_responses = 0;
        let mut frames = Vec::new();
        let mut frame = Datagram::new(seq_begin);
        let mut frames_sent = 0u32;
        while let Some((_, cid)) = r.req.pop_first() {
            let Some(p) = pending.get_mut(&cid) else {
                continue;
            };
            let mut packed = frame.push(&p.search_payload);
            if !packed {
                if flush(&mut frame, dgram_seq, &mut frames) {
                    frames_sent += 1;
                    if f64::from(frames_sent) < r.frames_per_try {
                        packed = frame.push(&p.search_payload);
                    }
                }
                if !packed {
                    *head_key -= 1;
                    r.req.insert(*head_key, cid);
                    p.slot = Slot::EarlyReq {
                        rung,
                        key: *head_key,
                    };
                    break;
                }
            }
            let key = *tail_key;
            *tail_key += 1;
            r.resp.insert(key, cid);
            p.slot = Slot::EarlyResp {
                rung,
                key,
                replied: false,
            };
            p.sent(now);
            r.search_attempts = r.search_attempts.saturating_add(1);
            attempts
                .entry(cid)
                .or_insert_with(|| AtomicU32::new(0))
                .fetch_add(1, Ordering::Relaxed);
        }
        flush(&mut frame, dgram_seq, &mut frames);
        r.answered = r.search_attempts == 0;
        r.last = SendRound {
            seq_begin,
            seq_end: *dgram_seq,
            at: now,
        };
        let reach = (self.tick * RING_SPILL_WINDOW as u32).as_nanos() / period.as_nanos();
        let keep = (r.search_attempts as usize).saturating_mul(reach as usize);
        let past = if lost {
            r.take_held_past(keep)
        } else {
            Vec::new()
        };
        r.held_below = *tail_key;
        for cid in past {
            let slot = self.enter_ring(cid);
            self.relisted(cid, slot);
        }
        frames
    }

    /// C `uninstallChanDueToSuccessfulSearchResponse` (`udpiiu.cpp:1211-1226`,
    /// `searchTimer.cpp:323-361`): a reply resolving its search. One to a ring
    /// search echoing the ring's last datagrams, or echoing none, times the
    /// round trip; one to a search on a rung counts as [`Self::count_reply`]
    /// says. A governed search, in no timer, times nothing.
    fn take_found(&mut self, cid: u32, seq: Option<u32>, now: Instant) -> Option<PendingSearch> {
        if let Slot::Bucket(_) = self.pending.get(&cid)?.slot {
            if let Some(measured) = self.ring_last.round_trip(seq, now) {
                self.rtte.update(measured);
            }
        } else {
            self.count_reply(cid, seq, now);
        }
        self.take_pending(cid)
    }

    /// A reply to `cid`'s search on a rung, found or dropped. One echoing a
    /// datagram of the round that sent the search, or echoing none, times the
    /// round trip and counts toward the round (`searchTimer.cpp:335-361`),
    /// and the one completing a fully answered round sends the rung's
    /// waiting channels at once. A dropped reply, from a server in the
    /// penalty box, behind an open breaker or on `EPICS_RS_CLIENT_IGNORE`,
    /// counts too: it came back, and C, which drops none, counts every one.
    /// Only a search sent in the round counts, and once, so a round never
    /// counts more replies than searches.
    fn count_reply(&mut self, cid: u32, seq: Option<u32>, now: Instant) {
        let Some(p) = self.pending.get_mut(&cid) else {
            return;
        };
        let Slot::EarlyResp {
            rung,
            key,
            replied: false,
        } = p.slot
        else {
            return;
        };
        let r = &mut self.rungs[rung];
        let Some(measured) = r.last.round_trip(seq, now) else {
            return;
        };
        p.slot = Slot::EarlyResp {
            rung,
            key,
            replied: true,
        };
        self.rtte.update(measured);
        r.search_responses += 1;
        r.answered |= r.search_responses == r.search_attempts;
        r.restart_if_answered(now);
    }

    /// Remove a channel entirely (Cancel, channel drop).
    fn remove_channel(&mut self, cid: u32) {
        self.take_pending(cid);
        self.attempts.remove(&cid);
        // drop the multiply-defined tracker only on Cancel /
        // channel destruction. A new CREATE_CHAN for the same cid
        // (which only happens via reuse after cancel) is a fresh
        // lifecycle. NOT cleared on `ConnectResult{success:true}`
        // alone — that path now calls `mark_connected` instead so
        // the duplicate-detect window stays open for the channel's
        // connected lifetime (matches libca
        // `cac.cpp:621-641`).
        self.resolved.remove(&cid);
    }

    /// bookkeeping hook called on connect-success (the cid
    /// stays in `resolved` so post-handshake duplicate SEARCH replies
    /// from a *different* server still fire the multiply-defined
    /// diagnostic, matching libca's connected-lifetime detection
    /// window).
    fn mark_connected(&mut self, _cid: u32) {
        // Intentionally a no-op today — the `resolved` entry is
        // already kept past Found. The helper exists so the
        // coordinator's `ConnectResult{success:true}` path can
        // declare intent (vs. silently calling `remove_channel`).
    }
}

/// The disconnect governor's tick (C `disconnectGovernorTimer::expire`): every
/// governed channel searches again as a new one, as
/// `udpiiu::govExpireNotify` installs it in the first search timer.
fn release_governed(state: &mut SearchEngineState, now: Instant) {
    let governed: Vec<u32> = state
        .pending
        .iter()
        .filter(|(_, p)| p.slot == Slot::Governed)
        .map(|(cid, _)| *cid)
        .collect();
    for cid in governed {
        state.climb_to(0, cid, now);
    }
}

// ---------------------------------------------------------------------------
// Search transport
// ---------------------------------------------------------------------------

/// The UDP half of the search transport: the SEARCH socket, plus the
/// destination policy and the per-destination diagnostics that only mean
/// anything while that socket exists.
///
/// Bundled into one value so a socket and the addresses it would transmit
/// to cannot be configured independently. The membership test is whether a
/// field can outlive the socket it describes: `addr_list` holds UDP SEARCH
/// destinations (CA never opens a TCP circuit to an `EPICS_CA_ADDR_LIST`
/// entry — only `EPICS_CA_NAME_SERVERS` entries get one), `send_errors`
/// keys the libca `_lastError` suppression by those same destinations, and
/// `prev_drops_per_iface` keys the `SO_RXQ_OVFL` transition log by the NIC
/// of the socket that received the datagram. None of the three survives the
/// socket's absence.
struct UdpTransport {
    /// The SEARCH socket this backend has: a per-NIC bound bundle on the host,
    /// one wildcard socket with a receive pump on `exec_backend`.
    socket: SearchUdpSocket,
    /// Working UDP SEARCH destination list — `EPICS_CA_ADDR_LIST` as
    /// parsed at startup, plus any discovery / programmatic mutation
    /// applied since (libca `addAddrToChannelAccessAddressList`,
    /// `configureChannelAccessAddressList`, `iocinf.cpp:45`, `:166`).
    addr_list: Vec<super::AddrEntry>,
    /// Per-destination last UDP send-error kind. Mirrors libca cae597d
    /// (`udpiiu::SearchDestUDP::_lastError`): a persistent sendto()
    /// failure (e.g. firewall, unreachable broadcast) repeats at search
    /// rate (~30 ms) and would otherwise spam logs. We log on first
    /// occurrence, on errno change, and on recovery; suppress repeats.
    send_errors: HashMap<SocketAddr, std::io::ErrorKind>,
    /// pvxs parity: per-NIC `SO_RXQ_OVFL` counters, logged on transitions
    /// only. Keyed on the receiving NIC's `iface_ip`, which
    /// [`SearchDatagram`] carries whenever the receive path reports one — the
    /// per-NIC bundle always does, a single wildcard socket never does.
    prev_drops_per_iface: HashMap<Ipv4Addr, u32>,
}

/// How the search engine reaches servers.
///
/// These are two transports, not "a socket, optionally". Every UDP-only
/// piece of state lives inside the variant that owns the sockets, and every
/// UDP operation is a method on this type — so "a UDP socket is bound" and
/// "the arm that reads it is armed" are the same match rather than two facts
/// that can disagree. An `Option<SearchUdpSocket>` plus an `if let` at each of
/// the fanout sites is the patch; this is the fix, mirroring the PVA client's
/// `SearchTransport`.
///
/// The configuration that needs the second variant is C's documented
/// TCP-only name resolution mode (`modules/ca/src/client/CAref.html:515-520`):
/// `EPICS_CA_NAME_SERVERS` set, `EPICS_CA_ADDR_LIST` empty and
/// `EPICS_CA_AUTO_ADDR_LIST=NO`. It is a configuration on every backend now;
/// it used to be the only mode `exec_backend` had.
enum SearchTransport {
    /// UDP SEARCH fanout and reply receive, alongside any TCP name servers.
    Udp(Box<UdpTransport>),
    /// No UDP socket is bound at all. Every SEARCH goes out over the
    /// configured TCP name servers (`run_nameserver_connection`), replies
    /// arrive on those same circuits, and the UDP `select!` arm parks
    /// forever.
    NameServersOnly,
}

/// One line for a UDP-only address-list mutation that arrived at an engine
/// with no UDP socket.
///
/// `site` names the caller so the record says *which* operation was dropped.
/// Callers that legitimately do nothing without UDP and would repeat per tick
/// (the SEARCH fanout, the DNS refresh) match on the variant without logging.
fn log_dropped_udp_mutation(site: &'static str) {
    tracing::debug!(
        target: "epics_ca_rs::client::search",
        site,
        "ignoring UDP address-list change: this search engine binds \
         no UDP socket (EPICS_CA_NAME_SERVERS-only mode)"
    );
}

/// The EPICS priority the SEARCH socket's receive path runs at.
///
/// C parity, derived rather than chosen, exactly as `CAC_RECV_PRIORITY` and
/// `CAC_SEND_PRIORITY` are (`client/transport.rs`): libca creates `CAC-UDP` at
/// `lowestPriorityLevelAbove(lowestPriorityLevelAbove(initializing thread))`
/// (`udpiiu.cpp:128-132`), and the thread that initializes the CA context for
/// record links is C's `dbCaLink` worker at `epicsThreadPriorityMedium`
/// (`dbCa.c:327`). `epicsThreadLowestPriorityLevelAbove` is `p + 1`
/// (`os/posix/osdThread.c:883-899`, the file an RTEMS 6 build compiles — its
/// one adjustment applies only when the scheduler's priority span is under
/// 100, and SCHED_FIFO's is 1..254), so this is **52**: two bands above the
/// link worker and one above the circuits' send pumps, because a SEARCH reply
/// that is not read is a channel that never connects at all.
///
/// Only the `exec_backend` arm of [`SearchUdpSocket`] creates a thread to
/// apply it to; the host arm receives on the reactor and ignores it. Stated
/// unconditionally anyway, so the band is a fact about the CA client rather
/// than about one build of it.
const CAC_UDP_PRIORITY: epics_base_rs::runtime::task::ThreadPriority =
    epics_base_rs::runtime::task::ThreadPriority::Custom(
        epics_base_rs::runtime::task::ThreadPriority::Medium.value() + 2,
    );

impl SearchTransport {
    /// Bind the SEARCH socket and take ownership of the UDP destination list,
    /// so that binding a socket and deciding where it transmits are one step.
    ///
    /// `None` when the bind fails — the caller's only sane response is to
    /// abandon the engine, which is what `run_search_engine` did before this
    /// type existed.
    fn bind_udp(addr_list: Vec<super::AddrEntry>) -> Option<Self> {
        // SO_REUSEADDR + (Linux) IP_MULTICAST_ALL=0 are applied to every
        // per-NIC socket inside the host arm's `AsyncUdpV4::bind`.
        let socket = SearchUdpSocket::bind_ephemeral(true, "CAC-UDP", CAC_UDP_PRIORITY).ok()?;
        // Larger receive buffer absorbs multi-PV SEARCH response bursts.
        let _ = socket.set_recv_buffer_size(256 * 1024);
        // Apply `EPICS_CA_MCAST_TTL` (epics-base 3.16, f2a1834d). Affects
        // outgoing packets only when the destination falls in 224.0.0.0/4;
        // setting it unconditionally is safe and lets sites that
        // multicast SEARCH across routed segments raise the TTL via env.
        let _ = socket.set_multicast_ttl_v4(epics_base_rs::runtime::net::ca_mcast_ttl());
        // pvxs `client.cpp` parity (commit a064677e3625): opt every per-NIC
        // SEARCH socket into SO_RXQ_OVFL so a sustained reply backlog
        // (slow main-loop, undersized SO_RCVBUF, mass-disconnect storm)
        // surfaces as a debug log instead of silent reply loss. No-op on
        // non-Linux. Failure is logged at trace and ignored — the
        // counter is diagnostic-only.
        if let Err(e) = socket.enable_so_rxq_ovfl() {
            tracing::trace!(
                target: "epics_ca_rs::client::search",
                error = %e,
                "SO_RXQ_OVFL enable on per-NIC SEARCH bundle failed (non-fatal)"
            );
        }
        Some(Self::Udp(Box::new(UdpTransport {
            socket,
            addr_list,
            send_errors: HashMap::new(),
            prev_drops_per_iface: HashMap::new(),
        })))
    }

    /// Select C's TCP-only name resolution mode: bind **no** UDP socket and
    /// reach every server over `EPICS_CA_NAME_SERVERS` alone.
    ///
    /// Refused with an empty `nameserver_addrs`, because the result would be
    /// an engine with no way to reach anything: every SEARCH would be built,
    /// fanned to nobody, and retried forever. That is a configuration error
    /// and it fails here — before any task is spawned — rather than
    /// presenting as every channel timing out.
    fn name_servers_only(
        nameserver_entries: &[super::AddrEntry],
    ) -> epics_base_rs::error::CaResult<Self> {
        if nameserver_entries.is_empty() {
            return Err(epics_base_rs::error::CaError::InvalidValue(
                "name-servers-only search engine requires a non-empty \
                 EPICS_CA_NAME_SERVERS: with no UDP socket and no name server \
                 the engine can reach no server at all"
                    .to_string(),
            ));
        }
        Ok(Self::NameServersOnly)
    }

    /// Append a unicast UDP SEARCH destination — libca
    /// `addAddrToChannelAccessAddressList` (`iocinf.cpp:45`).
    fn add_address(&mut self, addr: SocketAddr) {
        match self {
            Self::Udp(u) => {
                if !u.addr_list.iter().any(|e| e.sock == addr) {
                    let port = match addr {
                        SocketAddr::V4(a) => a.port(),
                        SocketAddr::V6(a) => a.port(),
                    };
                    u.addr_list.push(super::AddrEntry::new(addr, None, port));
                    tracing::info!(?addr, "ca-rs: addr_list += (programmatic)");
                }
            }
            Self::NameServersOnly => {
                let _ = addr;
                log_dropped_udp_mutation("AddAddress");
            }
        }
    }

    /// Drop a unicast UDP SEARCH destination (a discovery backend reporting
    /// `DiscoveryEvent::Removed`).
    #[cfg(feature = "client")]
    fn remove_address(&mut self, addr: SocketAddr) {
        match self {
            Self::Udp(u) => {
                let before = u.addr_list.len();
                u.addr_list.retain(|e| e.sock != addr);
                if u.addr_list.len() != before {
                    tracing::info!(?addr, "ca-rs: addr_list -= (discovery removal)");
                }
            }
            Self::NameServersOnly => {
                let _ = addr;
                log_dropped_udp_mutation("RemoveAddress");
            }
        }
    }

    /// Replace the whole UDP SEARCH destination list — libca
    /// `configureChannelAccessAddressList` (`iocinf.cpp:166`).
    fn set_address_list(&mut self, list: Vec<SocketAddr>) {
        match self {
            Self::Udp(u) => {
                tracing::info!(count = list.len(), "ca-rs: addr_list replaced");
                u.addr_list = list
                    .into_iter()
                    .map(|sock| {
                        let port = match sock {
                            SocketAddr::V4(a) => a.port(),
                            SocketAddr::V6(a) => a.port(),
                        };
                        super::AddrEntry::new(sock, None, port)
                    })
                    .collect();
            }
            Self::NameServersOnly => {
                let _ = list;
                log_dropped_udp_mutation("SetAddressList");
            }
        }
    }

    /// `select!` arm: the next SEARCH reply datagram, with its receiving-NIC
    /// metadata and that NIC's kernel drop counter.
    ///
    /// Parks forever without a UDP transport — the degradation shape the
    /// PVA client's optional beacon socket already used, and the reason the
    /// arm needs no `if` of its own.
    async fn recv(&self, buf: &mut [u8]) -> std::io::Result<SearchDatagram> {
        match self {
            Self::Udp(u) => u.socket.recv(buf).await,
            Self::NameServersOnly => {
                let _ = buf;
                std::future::pending().await
            }
        }
    }

    /// Record this NIC's `SO_RXQ_OVFL` counter and log the transitions —
    /// pvxs `udp_collector.cpp:55-67` logs at debug on
    /// `prev != current && current != 0`.
    ///
    /// `iface_ip` is `None` when the receive path does not report which NIC a
    /// datagram arrived on, which is every single-socket receive path. There
    /// is nothing to key the counter under then, so the datagram carries no
    /// drop record — as opposed to keying every NIC's drops under one
    /// stand-in address, which would report transitions that did not happen.
    fn note_drops(&mut self, iface_ip: Option<Ipv4Addr>, drops: u32) {
        let Some(iface_ip) = iface_ip else { return };
        match self {
            Self::Udp(u) => {
                let prev = u.prev_drops_per_iface.insert(iface_ip, drops).unwrap_or(0);
                if drops != 0 && drops != prev {
                    tracing::debug!(
                        target: "epics_ca_rs::client::search",
                        %iface_ip,
                        prev,
                        drops,
                        "CA client SEARCH per-NIC socket buffer overflow"
                    );
                }
            }
            Self::NameServersOnly => {
                let _ = (iface_ip, drops);
            }
        }
    }

    /// Send one built SEARCH datagram to every UDP destination.
    ///
    /// Nothing is sent without a UDP transport: the destinations a datagram
    /// would go to live inside [`UdpTransport`], so there is no list to walk
    /// rather than a list that must be checked for emptiness.
    async fn fanout(&mut self, frame: &[u8], site: &'static str) {
        match self {
            Self::Udp(u) => {
                // Split-borrow so the per-destination error-suppression map can
                // be updated while the socket is borrowed for the send.
                let UdpTransport {
                    socket,
                    addr_list,
                    send_errors,
                    ..
                } = &mut **u;
                for entry in addr_list.iter() {
                    send_with_fanout(socket, frame, entry.sock, site, send_errors).await;
                }
            }
            Self::NameServersOnly => {
                let _ = (frame, site);
            }
        }
    }

    /// Re-resolve every `EPICS_CA_ADDR_LIST` entry that was configured as a
    /// hostname rather than an IP literal. No-op without a UDP transport —
    /// the entries being refreshed are UDP destinations.
    fn refresh_dns(&mut self) {
        match self {
            // `refresh_dns()` is a no-op for IP-literal entries; for DNS
            // entries it does a fresh `to_socket_addrs()` and replaces the
            // cached IP when it differs. Changes are logged at info so
            // operators can correlate an IOC migration with the client's
            // discovery of the new address.
            Self::Udp(u) => {
                for entry in u.addr_list.iter_mut() {
                    let prev_sock = entry.sock;
                    match entry.refresh_dns() {
                        Ok(new_sock) if new_sock != prev_sock => {
                            tracing::info!(
                                hostname = ?entry.hostname,
                                old = %prev_sock,
                                new = %new_sock,
                                "ca-rs: EPICS_CA_ADDR_LIST entry re-resolved"
                            );
                        }
                        Ok(_) => {}
                        Err(e) => {
                            tracing::debug!(
                                hostname = ?entry.hostname,
                                error = %e,
                                "ca-rs: DNS refresh failed; keeping cached IP"
                            );
                        }
                    }
                }
            }
            Self::NameServersOnly => {}
        }
    }

    /// Every UDP address this transport bound. Empty for
    /// [`Self::NameServersOnly`] because that variant holds no socket — the
    /// "bound no UDP socket" property is a fact about the type, and this is
    /// the runtime read of it.
    ///
    /// Test-only: nothing in the engine needs to know its own bound
    /// addresses, so this exists for the stage-C1 gate
    /// (`stage_c1_name_servers_only_resolves_without_binding_udp`) rather
    /// than being production surface that happens to be tested. Scoped to the
    /// configuration that actually runs that gate — it is per-test gated off
    /// under `exec_backend`, so the method would be dead there.
    #[cfg(all(test, tokio_backend))]
    fn bound_udp_addrs(&self) -> Vec<SocketAddr> {
        match self {
            Self::NameServersOnly => Vec::new(),
            Self::Udp(u) => u.socket.local_addrs(),
        }
    }

    /// How many UDP SEARCH destinations this transport holds. Zero for
    /// [`Self::NameServersOnly`] by construction.
    ///
    /// Separate from [`Self::addr_list`] because it answers the question
    /// without handing out `AddrEntry`: a test that asserts "this transport
    /// holds no UDP destinations" wants the count, not the list.
    #[cfg(test)]
    fn udp_dest_count(&self) -> usize {
        match self {
            Self::NameServersOnly => 0,
            Self::Udp(u) => u.addr_list.len(),
        }
    }

    /// The current UDP SEARCH destinations. Empty for
    /// [`Self::NameServersOnly`], which has none by construction.
    ///
    /// `feature = "client"` because its one caller —
    /// `add_then_remove_address_round_trip` — is the runtime address-list
    /// mutation path, which `client-core` does not have.
    #[cfg(all(test, feature = "client"))]
    fn addr_list(&self) -> &[super::AddrEntry] {
        match self {
            Self::NameServersOnly => &[],
            Self::Udp(u) => &u.addr_list,
        }
    }
}

// ---------------------------------------------------------------------------
// Main entry point
// ---------------------------------------------------------------------------

/// The ordinary client engine: bind the UDP SEARCH socket and additionally
/// use any `EPICS_CA_NAME_SERVERS` TCP circuits.
///
/// Available on every backend since `SearchUdpSocket` existed. It used to be
/// host-only, and the embedded targets took [`name_servers_only_search_engine`]
/// whatever their configuration said (design §4.5) — which resolved a PV only
/// if an operator had named its server in `EPICS_CA_NAME_SERVERS`, and
/// silently never resolved one reachable by broadcast alone.
pub(crate) async fn run_search_engine(
    reactor: epics_base_rs::runtime::task::Reactor,
    addr_list: Vec<super::AddrEntry>,
    nameserver_entries: Vec<super::AddrEntry>,
    request_rx: mpsc::UnboundedReceiver<SearchRequest>,
    response_tx: mpsc::UnboundedSender<SearchResponse>,
    attempts: SearchAttempts,
    conn_tmo: Duration,
) {
    let normal_tick = normal_tick_for(resolve_max_search_period_secs());
    let Some(transport) = SearchTransport::bind_udp(addr_list) else {
        return;
    };
    run_engine(
        reactor,
        transport,
        NameServers {
            entries: nameserver_entries,
            conn_tmo,
        },
        request_rx,
        response_tx,
        attempts,
        normal_tick,
    )
    .await;
}

/// Build a search engine that binds **no UDP socket at all** and resolves
/// every PV over the `EPICS_CA_NAME_SERVERS` TCP circuits alone.
///
/// This is C's documented UDP-free mode
/// (`modules/ca/src/client/CAref.html:515-520`): "When used in combination
/// with an empty EPICS_CA_ADDR_LIST and EPICS_CA_AUTO_ADDR_LIST set to
/// \"NO\", Channel Access can be run without using UDP for name
/// resolution." libca reaches it by registering a `SearchDestTCP` per
/// `EPICS_CA_NAME_SERVERS` address (`cac.cpp:250-280`).
///
/// Selection is an **explicit entry point**, not derived from the address
/// list being empty — deriving it would silently drop UDP search for every
/// host client that already runs with an empty `EPICS_CA_ADDR_LIST` and
/// `AUTO_ADDR_LIST=NO` but still expects a later `AddAddress` / discovery
/// event to work. Same reasoning as the PVA client's
/// `SearchEngine::spawn_name_servers_only`.
///
/// The cost, stated plainly: no UDP SEARCH at all, so no reply can arrive
/// from a server that is not behind one of the configured name servers, and
/// runtime `AddAddress` / `SetAddressList` mutations have nowhere to go
/// (they are logged and dropped).
///
/// Returns the engine future rather than running it, so the empty-name-server
/// refusal is observed by the caller **before** anything is spawned.
///
/// `conn_tmo` is the caller's `EPICS_CA_CONN_TMO`, which every name-service
/// circuit runs on, as C's read `cac::connTMO`.
///
/// Capability-only on every backend: `CaClient` binds UDP, so nothing in this
/// crate calls it outside the gate tests. It was the sole engine on
/// `exec_backend` while `SearchTransport` had no UDP variant there.
#[cfg_attr(
    not(test),
    expect(
        dead_code,
        reason = "\
    every client binds UDP; this entry point exists for C's documented \
    UDP-free name-resolution mode (CAref.html:515-520), which no caller in \
    this crate selects"
    )
)]
pub(crate) fn name_servers_only_search_engine(
    reactor: epics_base_rs::runtime::task::Reactor,
    nameserver_entries: Vec<super::AddrEntry>,
    request_rx: mpsc::UnboundedReceiver<SearchRequest>,
    response_tx: mpsc::UnboundedSender<SearchResponse>,
    attempts: SearchAttempts,
    conn_tmo: Duration,
) -> epics_base_rs::error::CaResult<impl std::future::Future<Output = ()> + Send + 'static> {
    let normal_tick = normal_tick_for(resolve_max_search_period_secs());
    let transport = SearchTransport::name_servers_only(&nameserver_entries)?;
    Ok(run_engine(
        reactor,
        transport,
        NameServers {
            entries: nameserver_entries,
            conn_tmo,
        },
        request_rx,
        response_tx,
        attempts,
        normal_tick,
    ))
}

/// The `EPICS_CA_NAME_SERVERS` circuits an engine opens, and the
/// `EPICS_CA_CONN_TMO` they run on.
struct NameServers {
    entries: Vec<super::AddrEntry>,
    conn_tmo: Duration,
}

async fn run_engine(
    reactor: epics_base_rs::runtime::task::Reactor,
    mut transport: SearchTransport,
    name_servers: NameServers,
    mut request_rx: mpsc::UnboundedReceiver<SearchRequest>,
    response_tx: mpsc::UnboundedSender<SearchResponse>,
    attempts: SearchAttempts,
    normal_tick: Period,
) {
    // Spawn a connection task per EPICS_CA_NAME_SERVERS entry.
    // Each task auto-reconnects on C's EPICS_CA_CONN_TMO cadence and
    // forwards outgoing search bytes to its TCP socket. Incoming responses are
    // queued via tcp_response_tx for the main loop to process through
    // the shared handle_udp_response parser.
    let (tcp_response_tx, mut tcp_response_rx) = mpsc::unbounded_channel::<ParsedDatagram>();
    // Reproducer for Launchpad bug #739789: pre-fix, this was an
    // unbounded mpsc — when the nameserver TCP socket was unresponsive
    // the per-tick search frames piled up indefinitely (each frame
    // ~MAX_UDP_SEND bytes), eventually consuming process memory. Use
    // a bounded mpsc so a stuck TCP peer drops messages instead of
    // leaking. Cap is per-nameserver, not global. Override via
    // EPICS_CA_NAMESERVER_QUEUE_DEPTH; default 256 is large enough to
    // ride out a few-second TCP stall without observable search loss
    // and small enough to bound RSS at a few MB worst-case.
    let ns_queue_cap = epics_base_rs::runtime::env::get_lossy("EPICS_CA_NAMESERVER_QUEUE_DEPTH")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(256)
        .max(8);
    let mut nameserver_send_txs: Vec<mpsc::Sender<Vec<u8>>> = Vec::new();
    let NameServers { entries, conn_tmo } = name_servers;
    for entry in entries {
        let (tx, rx) = mpsc::channel::<Vec<u8>>(ns_queue_cap);
        nameserver_send_txs.push(tx);
        let resp_tx = tcp_response_tx.clone();
        let conn_reactor = reactor.clone();
        reactor.spawn(async move {
            run_nameserver_connection(conn_reactor, entry, rx, resp_tx, conn_tmo).await;
        });
    }

    let mut state = SearchEngineState::with_attempts(attempts, normal_tick.get(), Instant::now());
    let mut recv_buf = [0u8; 65536];

    // pvxs `client.cpp::tickSearch`: a single steady tick advances the
    // bucket cursor.
    let mut tick = interval(normal_tick);
    tick.tick().await; // skip immediate fire

    // Periodic DNS refresh for `EPICS_CA_ADDR_LIST`
    // entries whose `hostname` was set at startup (i.e. non-IP-literal
    // entries). On each tick the engine walks `addr_list` and calls
    // `AddrEntry::refresh_dns`; a changed resolution updates the
    // entry's `sock` so subsequent `fire_searches` use the new IP.
    // Period is operator-tunable via `EPICS_CA_DNS_REFRESH_SECS`;
    // default 60 s balances responsiveness against DNS load. Literal
    // IP entries (`hostname == None`) short-circuit inside
    // `refresh_dns` so the cost is bounded by hostname count.
    let dns_refresh = epics_base_rs::runtime::env::get_lossy("EPICS_CA_DNS_REFRESH_SECS")
        .and_then(|s| s.parse().ok())
        .map_or(DEFAULT_DNS_REFRESH, Period::from_secs);
    let mut dns_refresh = interval(dns_refresh);
    dns_refresh.tick().await; // skip immediate fire

    // Free-running from the engine's start, as C starts `govTmr` with the
    // `udpiiu`: a governed channel waits for the next tick, not a period.
    let mut governor = interval(DISCONNECT_GOVERNOR_PERIOD);
    governor.tick().await; // skip immediate fire

    loop {
        tokio::select! {
            req = request_rx.recv() => {
                let Some(req) = req else { return };
                handle_request_or_addr(&mut state, &mut transport, req);
                // Drain any additional queued requests so a burst of
                // Schedule messages all land before the next expiry.
                drain_pending_requests(&mut state, &mut transport, &mut request_rx);
            }

            result = transport.recv(&mut recv_buf) => {
                let Ok(meta) = result else { continue };
                // drain any queued `SearchRequest` before parsing
                // this datagram. A `Schedule{Reconnect}` enqueued by the
                // coordinator (mod.rs ServerDisconnect / TcpClosed paths)
                // invalidates the `resolved` multiply-defined tracker via
                // `remove_channel`. `tokio::select!` picks a ready arm at
                // random, so without this drain a SEARCH reply for a
                // legitimately-migrated PV could be parsed while the
                // stale `resolved` entry still names the old server,
                // emitting a false `ECA_DBLCHNL`. libca processes the
                // circuit teardown and the SEARCH reply on one thread
                // under one mutex (`cac.cpp:589-659`), so the disconnect
                // is always observed first; this drain restores that
                // ordering for the decoupled search-engine task.
                drain_pending_requests(&mut state, &mut transport, &mut request_rx);
                // Surface per-NIC kernel drop transitions.
                transport.note_drops(meta.iface_ip, meta.drops);
                handle_udp_response(&mut state, &recv_buf[..meta.n], meta.src, &response_tx);
            }

            tcp_dgram = tcp_response_rx.recv() => {
                let Some((bytes, src, minor)) = tcp_dgram else { continue };
                // same ordering guarantee as the UDP arm — drain
                // queued `SearchRequest`s (notably `Schedule{Reconnect}`)
                // so a stale `resolved` entry cannot survive into the
                // multiply-defined check for this nameserver reply.
                drain_pending_requests(&mut state, &mut transport, &mut request_rx);
                // TCP nameserver path uses the libca-equivalent
                // SEARCH-reply contract (no per-reply VERSION header).
                handle_tcp_response(&mut state, &bytes, src, minor, &response_tx);
            }

            _ = sleep_until_due(state.next_due()) => {
                let frames = state.expire_due(Instant::now());
                for frame in frames {
                    transport.fanout(&frame, "early").await;
                    for ns_tx in &nameserver_send_txs {
                        ns_try_send(ns_tx, frame.clone());
                    }
                }
            }

            _ = tick.tick() => {
                process_bucket(&mut state, Instant::now(), &mut transport, &nameserver_send_txs)
                    .await;
            }

            _ = governor.tick() => release_governed(&mut state, Instant::now()),

            _ = dns_refresh.tick() => {
                transport.refresh_dns();
            }
        }
    }
}

/// Until `due`, or forever while no early rung holds a channel.
async fn sleep_until_due(due: Option<Instant>) {
    match due {
        Some(due) => {
            epics_base_rs::runtime::task::sleep(due.saturating_duration_since(Instant::now()))
                .await;
        }
        None => std::future::pending().await,
    }
}

/// Long-lived task: maintain a TCP connection to one nameserver, forward
/// outgoing search bytes from `outgoing_rx`, and feed parsed response
/// frames into `response_tx`.
///
/// This is libca's name-service circuit (`tcpiiu::isNameService()`), and
/// C's retry rule for it is a fixed cadence, not a backoff:
/// `tcpRecvThread::connect` (`tcpiiu.cpp:606-661`) issues a *blocking*
/// `::connect()` — bounded by the OS, never by an application deadline —
/// and on failure sleeps `cacRef.connectionTimeout()` (EPICS_CA_CONN_TMO,
/// default 30 s) before trying the same address again, indefinitely. The
/// port's 5 s connect cap plus 1→30 s exponential backoff diverged in
/// both directions: it abandoned a slow-but-live name server C would have
/// reached, and it hammered a down one far harder than C does.
///
/// One deliberate deviation from that rule: C redials the address it
/// resolved at startup forever, so a name server that moves behind a
/// stable DNS name is lost until client restart (the epics-base#488
/// family, which C fixed for neither list). The entry arrives here as an
/// [`AddrEntry`](super::AddrEntry) and every redial re-resolves its
/// hostname first — the same deviation, same primitive, and same
/// keep-cached-IP-on-failure policy as the `EPICS_CA_ADDR_LIST` refresh
/// (`SearchTransport::refresh_dns`). Literal-IP entries re-resolve to
/// themselves; the extra lookup per redial is bounded by the CONN_TMO
/// cadence.
async fn run_nameserver_connection(
    reactor: epics_base_rs::runtime::task::Reactor,
    mut entry: super::AddrEntry,
    mut outgoing_rx: mpsc::Receiver<Vec<u8>>,
    response_tx: mpsc::UnboundedSender<ParsedDatagram>,
    conn_tmo: Duration,
) {
    loop {
        let prev_sock = entry.sock;
        let addr = match entry.refresh_dns() {
            Ok(new_sock) => {
                if new_sock != prev_sock {
                    tracing::info!(
                        target: "epics_ca_rs::client::search",
                        hostname = ?entry.hostname,
                        old = %prev_sock,
                        new = %new_sock,
                        "ca-rs: EPICS_CA_NAME_SERVERS entry re-resolved"
                    );
                }
                new_sock
            }
            Err(e) => {
                tracing::debug!(
                    target: "epics_ca_rs::client::search",
                    hostname = ?entry.hostname,
                    error = %e,
                    "ca-rs: name-server DNS refresh failed; keeping cached IP"
                );
                entry.sock
            }
        };
        // The client's one dial (`transport::dial_ca`), which is also what
        // decides the transport: on a target with no reactor this circuit
        // comes up on the same two pump threads an upstream circuit does. The
        // receive-queue probe it returns belongs to libca's flow control,
        // which is a property of a *data* circuit — a name-service circuit
        // carries only SEARCH and its reply, so it is dropped here rather than
        // threaded through the inline reader below.
        let Some(dialled) =
            dropping_searches(&mut outgoing_rx, super::transport::dial_ca(addr, conn_tmo)).await
        else {
            return;
        };
        let Some((stream, _bytes_pending_in_os)) = dialled else {
            // `dial_ca` already logged the OS error.
            tracing::debug!(
                target: "epics_ca_rs::client::search",
                nameserver = %addr,
                "EPICS_CA_NAME_SERVERS connect failed; retrying after EPICS_CA_CONN_TMO"
            );
            if dropping_searches(
                &mut outgoing_rx,
                epics_base_rs::runtime::task::sleep(conn_tmo),
            )
            .await
            .is_none()
            {
                return;
            }
            continue;
        };

        // The watchdog arrives with the halves — see
        // `transport::CircuitWatchdog`. This circuit is retired on the same
        // `echo_idle_secs(conn_tmo) + ECHO_TIMEOUT_SECS` bound a data circuit is,
        // because it is the same rule object, not a second copy of the rule.
        match serve_nameserver_circuit(
            &reactor,
            addr,
            super::transport::split_circuit(stream, conn_tmo),
            &mut outgoing_rx,
            &response_tx,
            conn_tmo,
        )
        .await
        {
            // Outgoing channel closed → no more senders ever → don't
            // reconnect; exit the per-nameserver task.
            NameserverCircuitEnd::Shutdown => return,
            NameserverCircuitEnd::Retired => {}
        }

        // Both halves of the circuit were locals of the call above, so they are
        // already gone here — the descriptor is released at the instant the
        // circuit is retired, not one reconnect interval later.
        //
        // Same cadence as a failed connect, whichever half gave out: one knob
        // (CONN_TMO), so a nameserver that accepts and immediately drops — or
        // one the watchdog just retired for not answering CA_PROTO_ECHO —
        // cannot be hammered any harder than one that refuses outright.
        // Applied to the read-side exits too since the watchdog started
        // producing them; before that, only a failed write waited, and a peer
        // that closed on us was redialled at once.
        if dropping_searches(
            &mut outgoing_rx,
            epics_base_rs::runtime::task::sleep(conn_tmo),
        )
        .await
        .is_none()
        {
            return;
        }
    }
}

/// `wait`, dropping every search queued for this name server meanwhile:
/// libca queues a search on a name server only over a connected circuit
/// (`SearchDestTCP::searchRequest`, `tcpiiu.cpp:2163-2187`). Replayed on
/// the next circuit, searches queued while there was none are answered at
/// once and time the round trip from rounds up to a tick old. `None` once
/// the engine is gone.
async fn dropping_searches<T>(
    outgoing_rx: &mut mpsc::Receiver<Vec<u8>>,
    wait: impl std::future::Future<Output = T>,
) -> Option<T> {
    let mut wait = std::pin::pin!(wait);
    loop {
        tokio::select! {
            out = &mut wait => return Some(out),
            frame = outgoing_rx.recv() => drop(frame?),
        }
    }
}

/// Why a name-service circuit ended, and therefore whether to redial.
enum NameserverCircuitEnd {
    /// The outgoing channel closed: the client is shutting down and no sender
    /// can ever appear again.
    Shutdown,
    /// The circuit is gone — the watchdog retired it, a half failed, or the
    /// peer sent a frame this client will not parse. Redial after CONN_TMO.
    Retired,
}

/// Serve one dialled name-service circuit until it ends.
///
/// **This function is the circuit's lifetime.** Both halves and the
/// [`CircuitWatchdog`](super::transport::CircuitWatchdog) are locals of it, so
/// returning releases the descriptor — there is no reachable state in which the
/// watchdog has retired the circuit and the socket is still open. That is why
/// the reconnect backoff lives in the caller: written here it would hold the
/// send half across `EPICS_CA_CONN_TMO`, which on a hosted build (`into_split`,
/// no shutdown-on-reader-drop) keeps the connection ESTABLISHED for 30 s after
/// the peer was declared unresponsive, and on the blocking backend keeps the
/// descriptor allocated for the same 30 s after `ReaderPumpGuard` has already
/// shut the socket down.
///
/// The data circuit gets the same guarantee from a different owner:
/// `transport::close::store`'s pumps' `CircuitDeathGuard` reports the first half
/// to exit, and the transport manager drops the whole `ServerConnection`, which
/// aborts the other half.
async fn serve_nameserver_circuit<R, W>(
    reactor: &epics_base_rs::runtime::task::Reactor,
    addr: SocketAddr,
    (mut reader, mut writer, mut watchdog): (R, W, super::transport::CircuitWatchdog),
    outgoing_rx: &mut mpsc::Receiver<Vec<u8>>,
    response_tx: &mpsc::UnboundedSender<ParsedDatagram>,
    conn_tmo: Duration,
) -> NameserverCircuitEnd
where
    R: tokio::io::AsyncRead + Unpin + Send + 'static,
    W: tokio::io::AsyncWrite + Unpin,
{
    // Send initial VERSION + HOST_NAME + CLIENT_NAME so the nameserver
    // accepts our search frames (mirrors transport.rs handshake).
    // libca handshake order (`tcpiiu.cpp:755-762`):
    // VERSION → CLIENT_NAME → HOST_NAME. Mirror exactly.
    let mut handshake = Vec::new();
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    handshake.extend_from_slice(&version.to_bytes());
    let identity = super::types::ClientIdentity::from_os();
    // extended-form headers when the USER / hostname
    // payload exceeds 16-bit postsize (libca's
    // `insertRequestHeader` parity). See the matching note in
    // `client/transport.rs` connect path.
    handshake.extend_from_slice(&super::transport::build_identity_frame(
        CA_PROTO_CLIENT_NAME,
        &identity.user,
    ));
    handshake.extend_from_slice(&super::transport::build_identity_frame(
        CA_PROTO_HOST_NAME,
        &identity.host,
    ));
    // `OnStall::Stop`, and only here: the read task below does not exist yet,
    // so this circuit has no receive watchdog to own the "keep the socket"
    // verdict that C's send watchdog defers to. A peer that will not take the
    // handshake inside `EPICS_CA_CONN_TMO` is retired, and the caller redials.
    if !matches!(
        super::transport::send_on_circuit(&mut writer, &handshake, conn_tmo, &mut || {
            super::transport::OnStall::Stop
        })
        .await,
        super::transport::SendEnd::OnWire
    ) {
        return NameserverCircuitEnd::Retired;
    }

    let resp_tx = response_tx.clone();
    // The watchdog lives with the reader and the writer lives with the
    // pump, so the probe crosses between them. That is the shape
    // `read_loop` already has — it holds the watchdog and pushes the echo
    // bytes out through `write_tx` — and it is why the reader can own the
    // liveness rule without owning the socket's send half.
    let (echo_tx, mut echo_rx) = mpsc::unbounded_channel::<super::transport::ProbeFrame>();
    // And the other way: the pump's send tells the reader's watchdog.
    let (stall_tx, mut stall_rx) = mpsc::unbounded_channel::<PumpNotice>();
    // Dropped with the reader, however it ends; see `pump_send`.
    let (reader_alive, mut reader_gone) = tokio::sync::oneshot::channel::<()>();
    let read_task = reactor.spawn(async move {
        let _reader_alive = reader_alive;
        let mut accumulated = BytesMut::new();
        // What the message at the head of `accumulated` still lacks, as on
        // the data circuit.
        let mut awaiting = 0usize;
        // The client's one receive-side body limit
        // (`transport::RecvBodyPolicy`), shared with the upstream
        // circuit's `read_loop`. C applies `processIncoming`'s
        // over-`EPICS_CA_MAX_ARRAY_BYTES` ignore-and-drain to a
        // name-service `tcpiiu` exactly as to a data one; pre-fix this
        // reader had no limit at all, so with
        // `EPICS_CA_AUTO_ARRAY_BYTES=NO` one 24-byte extended header
        // from a misbehaving name server could grow `accumulated`
        // toward the announced 4 GiB while the data circuit refused
        // the same frame.
        let mut body_policy = super::transport::RecvBodyPolicy::new();
        // libca `tcpiiu::minorProtocolVersion` of a name-service circuit:
        // 11 until its VERSION, as `cac::cac` creates it (`cac.cpp:269-276`).
        // C's redial (`tcpiiu.cpp:2168-2172`) starts at 0 and sends no search
        // until VERSION; every dial here sends them at once, as the first does.
        let mut circuit_minor: u16 = 11;
        loop {
            watchdog.note_iteration();
            body_policy.make_room(addr, &mut accumulated, &mut awaiting);
            tokio::select! {
                // C `recvDog.sendTimeoutNotify` (`tcpRecvWatchdog.cpp:
                // 200-214`), as on the data circuit, but without the
                // transition's cancel: this circuit is retired on the
                // watchdog's verdict rather than held unresponsive, so a
                // cancelled watchdog would hold a dead name server forever.
                Some(notice) = stall_rx.recv() => {
                    match notice {
                        PumpNotice::Stalled => {
                            let frame = super::transport::ProbeFrame::for_minor(circuit_minor);
                            if watchdog.send_timeout(frame) && echo_tx.send(frame).is_err() {
                                break;
                            }
                        }
                        PumpNotice::BacklogMoved => watchdog.send_backlog_progress(),
                    }
                    continue;
                }
                () = watchdog.due(), if watchdog.is_armed() =>
                {
                    let frame = super::transport::ProbeFrame::for_minor(circuit_minor);
                    match watchdog.expired(frame) {
                        super::transport::WatchdogExpiry::SendEcho {
                            suspend_wake,
                            wall_skip,
                        } => {
                            if suspend_wake {
                                tracing::info!(
                                    nameserver = %addr,
                                    wall_skip_secs = wall_skip.as_secs(),
                                    "suspend wake detected; probing with shortened \
                                     echo timeout"
                                );
                            }
                            // The pump writes it; a closed channel means
                            // the pump is already gone.
                            if echo_tx.send(frame).is_err() {
                                break;
                            }
                            continue;
                        }
                        super::transport::WatchdogExpiry::Unresponsive => {
                            // The probe went unanswered. C reaches the same
                            // verdict on a name-service `tcpiiu` — its
                            // `recvDog` is armed with no `isNameService()`
                            // branch — and this port's recovery for a
                            // name server is the redial its outer loop
                            // already owns, on the one CONN_TMO knob.
                            tracing::warn!(
                                nameserver = %addr,
                                bound_secs = super::transport::CircuitWatchdog::retire_bound(
                                    conn_tmo
                                )
                                .as_secs(),
                                "EPICS_CA_NAME_SERVERS peer did not answer \
                                 CA_PROTO_ECHO; retiring the circuit"
                            );
                            break;
                        }
                    }
                }
                // Rebuilt each iteration like the data circuit's, and safe
                // for the same reason: nothing lives in the read future
                // between polls, and rustls hands back buffered plaintext
                // even when the socket poll is `Pending`. See the matching
                // note in `transport.rs::read_loop` for the two sources.
                read_result = reader.read_buf(&mut accumulated) => {
                    if let Ok(0) | Err(_) = read_result {
                        break;
                    }
                }
            }
            watchdog.message_arrived();
            // Bytes owed to an already-refused oversize message are
            // consumed before framing resumes.
            accumulated.advance(body_policy.arrived(accumulated.len()));
            if body_policy.draining() {
                continue;
            }
            awaiting = 0;
            // Forward only the prefix that contains complete CA
            // messages. Without this framing, the kernel splitting a
            // server response across read syscalls causes the
            // dispatcher to miss leading frames (when the partial
            // buffer is < 16 bytes) and misalign subsequent parses.
            //
            // Where the message boundaries are is NOT decided here —
            // `transport::next_frame` is the client's one framing step,
            // shared with the upstream circuit's `read_loop`. This loop
            // only measures how long a prefix of
            // whole messages it can hand on.
            let mut consumed = 0usize;
            // Distinguishes "wait for more bytes" from "the bytes we
            // have are definitively malformed". Pre-fix every exit path
            // used the same `break`, so a parse error or a misaligned
            // `m_postsize` left the bad prefix sitting at the head of
            // `accumulated`; the next socket read appended fresh bytes
            // but the inner loop re-parsed the same bad prefix on every
            // iteration, wedging the circuit. C client
            // `tcpiiu.cpp::processIncoming:1197-1202` returns `false` on
            // a misaligned payload — the surrounding tcpiiu shuts the
            // connection. We mirror by exiting the outer read loop,
            // which drops the read_task and lets the reconnect path
            // rebuild.
            let mut bad_frame = None;
            let mut reprobe = None;
            loop {
                match super::transport::next_frame(&accumulated[consumed..]) {
                    super::transport::Frame::Incomplete => break,
                    super::transport::Frame::Malformed(e) => {
                        bad_frame = Some(e);
                        break;
                    }
                    super::transport::Frame::Header {
                        hdr, body_len, len, ..
                    } => {
                        // Over-limit message: ignored, never fatal —
                        // the same `RecvBodyPolicy` rule as the data
                        // circuit. Ship the clean prefix first so the
                        // refused bytes never reach the dispatcher,
                        // then drop the message (across reads if its
                        // body is still arriving).
                        let Some(msg_size) = body_policy.admit(addr, body_len, len) else {
                            if consumed > 0 {
                                let frame_bytes = accumulated[..consumed].to_vec();
                                let _ = resp_tx.send((frame_bytes, addr, circuit_minor));
                                accumulated.advance(consumed);
                                consumed = 0;
                            }
                            accumulated.advance(body_policy.refuse(len, accumulated.len()));
                            if body_policy.draining() {
                                break;
                            }
                            continue;
                        };
                        if accumulated.len() - consumed < msg_size {
                            awaiting = msg_size - (accumulated.len() - consumed);
                            break;
                        }
                        // As on the data circuit, only the ECHO reply (or a
                        // pre-V4.3 server's READ_SYNC) answers the probe.
                        if hdr.cmmd == CA_PROTO_ECHO || hdr.cmmd == CA_PROTO_READ_SYNC {
                            let frame = super::transport::ProbeFrame::for_minor(circuit_minor);
                            if matches!(
                                watchdog.probe_answered(frame),
                                super::transport::ProbeAnswer::Late
                            ) {
                                reprobe = Some(frame);
                            }
                        }
                        // `versionRespNotify` (`tcpiiu.cpp:2196-2199`): the
                        // replies before this VERSION go out under the old
                        // minor, so each batch carries one minor.
                        if hdr.cmmd == CA_PROTO_VERSION {
                            if consumed > 0 {
                                let frame_bytes = accumulated[..consumed].to_vec();
                                let _ = resp_tx.send((frame_bytes, addr, circuit_minor));
                                accumulated.advance(consumed);
                                consumed = 0;
                            }
                            circuit_minor = declared_minor(&hdr);
                        }
                        consumed += msg_size;
                    }
                }
            }
            if consumed > 0 {
                let frame_bytes = accumulated[..consumed].to_vec();
                let _ = resp_tx.send((frame_bytes, addr, circuit_minor));
                accumulated.advance(consumed);
            }
            if let Some(frame) = reprobe
                && echo_tx.send(frame).is_err()
            {
                break;
            }
            if let Some(reason) = bad_frame {
                tracing::warn!(
                    addr = ?addr,
                    %reason,
                    "TCP nameserver framing error; closing circuit \
                     (C tcpiiu.cpp:1197-1202 parity)"
                );
                break;
            }
        }
    });

    // Pipe outgoing search frames to the TCP writer until the reader
    // task ends or the channel closes.
    // Closed outgoing channel = client shutdown. Track it so we
    // fall through to read_task cleanup, then exit the outer
    // reconnect loop. Earlier code `return`-ed directly which
    // skipped the cleanup and leaked the read task per
    // nameserver on every shutdown.
    let mut shutdown = false;
    // The pump's send policy, shared by both send sites below.
    let mut watch = PumpWatch {
        addr,
        notices: &stall_tx,
        stall_warned: false,
    };
    'pump: loop {
        tokio::select! {
            msg = outgoing_rx.recv() => {
                let Some(bytes) = msg else {
                    shutdown = true;
                    break 'pump;
                };
                if !pump_send(&mut writer, &bytes, conn_tmo, &mut watch, &mut reader_gone).await {
                    break 'pump;
                }
            }
            probe = echo_rx.recv() => {
                // The reader's watchdog asked for a probe. Pre-fix this
                // arm was a hardcoded 60 s `sleep` whose echo nobody ever
                // looked for a reply to, which is why a name server that
                // accepted and went silent was held indefinitely.
                let Some(probe) = probe else {
                    // Reader gone; the `read_task.is_finished()` check
                    // below ends the pump.
                    break 'pump;
                };
                if !pump_send(&mut writer, &probe.bytes(), conn_tmo, &mut watch, &mut reader_gone).await {
                    break 'pump;
                }
            }
        }
        if read_task.is_finished() {
            break 'pump;
        }
    }
    read_task.abort();
    let _ = read_task.await;
    if shutdown {
        NameserverCircuitEnd::Shutdown
    } else {
        NameserverCircuitEnd::Retired
    }
}

/// One pump send, ended early by the reader's exit: its echo watchdog is the
/// one thing entitled to retire the circuit, and a send to a peer that has
/// stopped reading must not hold the pump past that verdict. `true` once the
/// bytes are on the wire.
async fn pump_send<W: tokio::io::AsyncWrite + Unpin>(
    writer: &mut W,
    bytes: &[u8],
    send_timeout: Duration,
    watch: &mut PumpWatch<'_>,
    reader_gone: &mut tokio::sync::oneshot::Receiver<()>,
) -> bool {
    tokio::select! {
        end = super::transport::send_on_circuit(writer, bytes, send_timeout, watch) => {
            matches!(end, super::transport::SendEnd::OnWire)
        }
        _ = reader_gone => false,
    }
}

/// What the name-service pump's send tells its reader's watchdog.
enum PumpNotice {
    Stalled,
    BacklogMoved,
}

/// The name-service pump's answers to `send_on_circuit`. A name server has
/// no `connectedList` to move, so C falls through the marking block in
/// `unresponsiveCircuitNotify` (`tcpiiu.cpp:922-940`) and there is nothing to
/// mark here: the stall goes to the reader's watchdog and one warning to the
/// log.
struct PumpWatch<'a> {
    addr: SocketAddr,
    notices: &'a mpsc::UnboundedSender<PumpNotice>,
    stall_warned: bool,
}

impl super::transport::SendWatch for PumpWatch<'_> {
    fn stalled(&mut self) -> super::transport::OnStall {
        let _ = self.notices.send(PumpNotice::Stalled);
        if !self.stall_warned {
            self.stall_warned = true;
            tracing::warn!(
                nameserver = %self.addr,
                "EPICS_CA_NAME_SERVERS peer did not drain our send within \
                 EPICS_CA_CONN_TMO; keeping the circuit while the receive \
                 watchdog decides"
            );
        }
        super::transport::OnStall::Wait
    }

    fn backlog_moved(&mut self) {
        let _ = self.notices.send(PumpNotice::BacklogMoved);
    }
}

// ---------------------------------------------------------------------------
// Request handling
// ---------------------------------------------------------------------------

/// Wrapper that handles the address-list mutation variants
/// inline (they need mutable access to `addr_list` which
/// `handle_request` doesn't have) and delegates everything else.
///
/// `addr_list` is `Vec<AddrEntry>` so the
/// engine carries the original hostname (if any) for DNS
/// re-resolution. Programmatic adds via `SearchRequest::AddAddress`
/// arrive as `SocketAddr` (no hostname context) and are wrapped
/// as `AddrEntry` with `hostname=None` — they're effectively IP
/// literals on the wire.
fn handle_request_or_addr(
    state: &mut SearchEngineState,
    transport: &mut SearchTransport,
    req: SearchRequest,
) {
    match req {
        SearchRequest::AddAddress(addr) => transport.add_address(addr),
        #[cfg(feature = "client")]
        SearchRequest::RemoveAddress(addr) => transport.remove_address(addr),
        SearchRequest::SetAddressList(list) => transport.set_address_list(list),
        other => handle_request(state, other, Instant::now()),
    }
}

/// drain every `SearchRequest` already queued on `request_rx`
/// into `state`.
///
/// Called both from the request-handling `select!` arm (so a burst of
/// `Schedule` messages all land before the next expiry) and at the top of
/// the UDP / TCP response arms. The latter use: it
/// guarantees a `Schedule{Reconnect}` — which invalidates the
/// `resolved` multiply-defined tracker through `remove_channel` — is
/// applied before a SEARCH reply for the same cid is parsed, so a
/// legitimate server migration cannot surface as a false `ECA_DBLCHNL`.
/// This restores libca's single-threaded ordering (`cac.cpp:589-659`),
/// where circuit teardown and SEARCH-reply handling share one mutex.
fn drain_pending_requests(
    state: &mut SearchEngineState,
    transport: &mut SearchTransport,
    request_rx: &mut mpsc::UnboundedReceiver<SearchRequest>,
) {
    while let Ok(req) = request_rx.try_recv() {
        handle_request_or_addr(state, transport, req);
    }
}

/// Apply a search request at `now`.
fn handle_request(state: &mut SearchEngineState, req: SearchRequest, now: Instant) {
    match req {
        SearchRequest::Schedule {
            cid,
            pv_name,
            reason,
        } => {
            // A governed channel stays governed whatever re-schedules it, as
            // C puts every disconnect, a governed one's included, back on
            // the governor (`cac::disconnectChannel`).
            let governed = state
                .pending
                .get(&cid)
                .is_some_and(|p| p.slot == Slot::Governed);

            // Drop any stale entry before re-scheduling.
            state.remove_channel(cid);

            // A new or reconnecting channel starts on the first early rung,
            // as C's `installNewChannel` puts it on the first timer; it
            // reaches the ring only if the early rungs go unanswered.
            let slot = match reason {
                _ if governed => Slot::Governed,
                SearchReason::Initial | SearchReason::Reconnect => state.enlist_from(0, cid, now),
                SearchReason::Refused => Slot::Governed,
            };
            state
                .pending
                .insert(cid, PendingSearch::new(cid, pv_name, slot));
        }

        SearchRequest::Cancel { cid } => state.remove_channel(cid),

        #[cfg(ca_beacon_monitor)]
        SearchRequest::BeaconAnomaly => state.beacon_anomaly(now),

        SearchRequest::ConnectResult {
            cid,
            success,
            server_addr,
        } => {
            if success {
                // take this cid out of the *search* state
                // (pending, its rung or bucket, attempts) but KEEP the
                // multiply-defined `resolved` entry so a late SEARCH
                // reply from a second IOC announcing the same PV
                // still triggers ECA_DBLCHNL. libca
                // `cac.cpp:621-641` runs the duplicate-detect for
                // the connected-channel lifetime, not just until
                // first CREATE_CHAN ack.
                state.take_pending(cid);
                state.attempts.remove(&cid);
                state.mark_connected(cid);
                state.penalty.remove(&server_addr);
                state.breakers.record_success(server_addr);
            } else {
                state.penalty.insert(
                    server_addr,
                    PenaltyEntry {
                        until: epics_base_rs::runtime::time::deadline_from_now(PENALTY_DURATION),
                    },
                );
                let was_open = state.breakers.is_open(server_addr);
                state.breakers.record_failure(server_addr);
                if !was_open && state.breakers.is_open(server_addr) {
                    tracing::warn!(server = %server_addr, "circuit breaker tripped OPEN");
                    metrics::counter!("ca_client_circuit_breaker_open_total",
                        "server" => server_addr.to_string())
                    .increment(1);
                }
            }
        }
        // Address-list variants are intercepted by
        // `handle_request_or_addr` before they reach this match.
        // Defensive no-op so adding new variants doesn't crash if
        // future code paths plumb them straight to handle_request.
        SearchRequest::AddAddress(_) | SearchRequest::SetAddressList(_) => {}
        #[cfg(feature = "client")]
        SearchRequest::RemoveAddress(_) => {}
    }
}

// ---------------------------------------------------------------------------
// UDP response handling
// ---------------------------------------------------------------------------

fn handle_udp_response(
    state: &mut SearchEngineState,
    data: &[u8],
    src: SocketAddr,
    response_tx: &mpsc::UnboundedSender<SearchResponse>,
) {
    handle_search_response(state, data, src, ReplyMinor::Payload, response_tx);
}

/// C `libca/tcpiiu.cpp::searchRespNotify` accepts TCP search replies
/// directly — TCP search replies from
/// `rsrv/camessage.c::search_reply_tcp` carry no per-reply VERSION
/// header. Since `handle_search_response` now resolves every reply
/// unconditionally (matching C `searchRespAction`), the TCP and UDP
/// paths are identical; this wrapper remains as the named TCP entry
/// point for the nameserver read loop.
fn handle_tcp_response(
    state: &mut SearchEngineState,
    data: &[u8],
    src: SocketAddr,
    circuit_minor: u16,
    response_tx: &mpsc::UnboundedSender<SearchResponse>,
) {
    handle_search_response(
        state,
        data,
        src,
        ReplyMinor::Circuit(circuit_minor),
        response_tx,
    );
}

/// Where a SEARCH reply's server minor, which seeds the circuit the reply
/// finds (`tcpiiu.cpp:697`), comes from.
#[derive(Clone, Copy)]
enum ReplyMinor {
    /// The reply's first two payload bytes, `CA_UKN_MINOR_VERSION` for a
    /// payload shorter than 4 bytes: `udpiiu::searchRespAction`
    /// (`udpiiu.cpp:691-705`).
    Payload,
    /// The name-service circuit's own minor: `tcpiiu::searchRespNotify`
    /// (`tcpiiu.cpp:2203-2220`).
    Circuit(u16),
}

impl ReplyMinor {
    /// The reply's minor and the layout its fields follow. A name server's
    /// reply is read as CA 4.8 lays it out at every minor
    /// (`tcpiiu::searchRespNotify`).
    fn read(self, hdr: &CaHeader, body: &[u8]) -> (u16, ReplyLayout) {
        match self {
            Self::Payload => {
                let minor = match body.get(..2) {
                    Some(b) if hdr.postsize >= 4 => u16::from_be_bytes([b[0], b[1]]),
                    _ => CA_UKN_MINOR_VERSION,
                };
                (minor, ReplyLayout::for_minor(minor))
            }
            Self::Circuit(minor) => (minor, ReplyLayout::V48),
        }
    }
}

/// What a SEARCH reply's fields mean, chosen by its minor:
/// `udpiiu::searchRespAction` reads `m_cid` as the server address only from
/// CA 4.8 on and `m_dataType` as its port only from CA 4.5 on, and otherwise
/// dials the reply's UDP source at EPICS_CA_SERVER_PORT (`udpiiu.cpp:713-728`);
/// below CA 4.2 `m_dataType` and `m_count` are the channel's native type and
/// count (`udpiiu.cpp:730-740`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ReplyLayout {
    V48,
    V45,
    Pre45,
    Pre42,
}

impl ReplyLayout {
    fn for_minor(minor: u16) -> Self {
        match minor {
            8.. => Self::V48,
            5.. => Self::V45,
            2.. => Self::Pre45,
            _ => Self::Pre42,
        }
    }

    fn set_up(self, minor: u16, hdr: &CaHeader) -> ReplySetUp {
        let (type_code, count) = match self {
            Self::Pre42 => (hdr.data_type, u32::from(hdr.count)),
            Self::V48 | Self::V45 | Self::Pre45 => (u16::MAX, 0),
        };
        ReplySetUp {
            minor,
            sid: hdr.cid,
            type_code,
            count,
        }
    }

    fn server(self, hdr: &CaHeader, src: SocketAddr, server_port: u16) -> SocketAddr {
        match self {
            // 0 (INADDR_ANY) and ~0 (libca's "address unknown") both mean
            // the reply's source.
            Self::V48 if hdr.cid != 0 && hdr.cid != u32::MAX => SocketAddr::new(
                std::net::IpAddr::V4(Ipv4Addr::from(hdr.cid.to_be_bytes())),
                hdr.data_type,
            ),
            Self::V48 | Self::V45 => SocketAddr::new(src.ip(), hdr.data_type),
            Self::Pre45 | Self::Pre42 => SocketAddr::new(src.ip(), server_port),
        }
    }
}

fn handle_search_response(
    state: &mut SearchEngineState,
    data: &[u8],
    src: SocketAddr,
    reply_minor: ReplyMinor,
    response_tx: &mpsc::UnboundedSender<SearchResponse>,
) {
    if data.len() < CaHeader::SIZE {
        return;
    }

    // C `udpiiu.cpp::searchRespAction` transfers the channel to its
    // virtual circuit on EVERY SEARCH reply, and `cac.cpp:649-650` /
    // `searchTimer.cpp:323` uninstall the channel from the search list
    // unconditionally — the per-datagram sequence number
    // (`lastReceivedSeqNo`, recorded by `versionAction`) gates only
    // the round-trip estimate and the immediate resend, never whether
    // the channel is found. So a reply resolves its cid whenever the cid
    // is still `pending`, and a legacy or third-party reply that arrives
    // without a leading VERSION, which libca still accepts, resolves too.
    // A name server's reply carries no datagram sequence number.

    let recv_time = Instant::now();
    let mut offset = 0;
    // C `udpiiu::postMsg` forgets the last datagram's sequence number.
    let mut seq = None;

    while offset + CaHeader::SIZE <= data.len() {
        let Ok(hdr) = CaHeader::from_bytes(&data[offset..]) else {
            break;
        };

        // C `rsrv/camessage.c:2452` rejects misaligned `m_postsize`.
        // For UDP (where this loop runs), C silently drops the
        // datagram without emitting an error — we do the same by
        // breaking out of the chained-message parse. Without this
        // guard, the `align8(postsize)` advancement would walk into
        // the middle of the next message and stale parses would
        // poison search/beacon state.
        if (hdr.postsize as usize) & 0x7 != 0 {
            break;
        }

        match hdr.cmmd {
            // C `udpiiu::versionAction`.
            CA_PROTO_VERSION => {
                if matches!(reply_minor, ReplyMinor::Payload)
                    && hdr.data_type & SEQUENCE_NO_IS_VALID != 0
                {
                    seq = Some(hdr.cid);
                }
            }
            CA_PROTO_SEARCH => {
                let (minor, layout) = reply_minor.read(&hdr, &data[offset + CaHeader::SIZE..]);
                metrics::counter!("ca_client_search_responses_total").increment(1);
                let server_addr = layout.server(&hdr, src, state.server_port);
                let server_ip = server_addr.ip();
                let cid = hdr.available;

                // EPICS_RS_CLIENT_IGNORE: drop SEARCH replies
                // announcing a quarantined server so a beacon-
                // discovered server can't sneak past the
                // EPICS_CA_ADDR_LIST filter. Both the announced
                // server IP and the source IP are checked — most
                // upstream IOCs announce ~0 ("use UDP src"), but a
                // misconfigured server announcing its own IP must
                // also be filtered. Rust-only extension; NOT the C
                // EPICS_IOC_IGNORE_SERVERS — see
                // client::epics_rs_client_ignore docstring.
                if let std::net::IpAddr::V4(v4) = server_ip {
                    if state.ignored_servers.contains(&v4) {
                        state.count_reply(cid, seq, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                }
                if let std::net::IpAddr::V4(v4) = src.ip() {
                    if state.ignored_servers.contains(&v4) {
                        state.count_reply(cid, seq, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                }

                // multiply-defined-PV detection runs
                // BEFORE the penalty / breaker gates. libca
                // `cac.cpp:589-659` runs this check on
                // every SEARCH reply for a known cid with no per-
                // server filtering and no seq-number gating between.
                // Pre-fix Rust put the duplicate-detect after those
                // gates, so a flaky/penalized duplicate server's
                // reply was silently discarded — exactly when the
                // diagnostic is most operationally valuable. Emit
                // does not consume any reply state, so it is safe to
                // fire even on stale/penalized datagrams. Note:
                // resolved entries live past `ConnectResult{success}`
                // for the channel's connected lifetime.
                if let Some(resolved) = state.resolved.get_mut(&cid) {
                    if resolved.server != server_addr && !resolved.reported.contains(&server_addr) {
                        if resolved.reported.len() < MULTIPLY_DEFINED_REPORTED_CAP {
                            resolved.reported.push(server_addr);
                        }
                        let pv_name = resolved.pv_name.clone();
                        let prev_addr = resolved.server;
                        tracing::warn!(
                            target: "epics_ca_rs::client::search",
                            pv = %pv_name,
                            cid,
                            connected_to = %prev_addr,
                            but_also_on = %server_addr,
                            "Channel multiply defined: PV is also hosted on a second server"
                        );
                        metrics::counter!("ca_client_multiply_defined_pv_total").increment(1);
                        // dispatch ECA_DBLCHNL via the
                        // exception-handler path so library users
                        // who registered a `set_exception_handler`
                        // (the documented analog of libca
                        // `ca_add_exception_event`) see this
                        // condition. The coordinator translates the
                        // SearchResponse into a CaException of kind
                        // ServerError with status=ECA_DBLCHNL.
                        let _ = response_tx.send(SearchResponse::MultiplyDefined {
                            pv_name,
                            prev_addr,
                            new_addr: server_addr,
                        });
                    }
                }

                // Check penalty box — skip penalized servers so the channel
                // can potentially find a non-penalized one.
                let penalized = state
                    .penalty
                    .get(&server_addr)
                    .map(|p| p.until > recv_time)
                    .unwrap_or(false);

                // Circuit breaker hard-blocked → reject responses from this
                // server entirely. This is a READ-ONLY check: `is_blocking()`
                // does not perform the OPEN→HALF_OPEN transition or consume
                // the single HALF_OPEN probe slot.
                //
                // `is_blocking()` (not `is_open()`) is deliberate: it returns
                // false once an OPEN breaker's cooldown has elapsed, so a
                // probe-ready breaker falls through to the `allow()` call
                // below. `is_open()` here would reject probe-ready breakers
                // too — and since `allow()` is the only code that leaves
                // OPEN, the breaker would be stranded OPEN forever.
                //
                // Probe-slot consumption is still deferred until we confirm
                // a real connect will follow (the cid is in `state.pending`);
                // a passive SEARCH reply for an unknown cid must not burn the
                // probe slot, which would strand the breaker in HALF_OPEN for
                // up to `probe_timeout` (30s) with no connect to resolve it.
                if penalized || state.breakers.is_blocking(server_addr) {
                    // Don't consume this response — let the channel keep
                    // searching for a better server.
                    state.count_reply(cid, seq, recv_time);
                    offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                    continue;
                }

                if let Some(p) = state.pending.get(&cid) {
                    // A connect normally follows this Found — consume the
                    // breaker probe slot here. `allow()` performs the
                    // OPEN→HALF_OPEN transition (a probe-ready breaker
                    // passed the `is_blocking()` gate above) and returns
                    // false when a probe is already in flight; in that case
                    // leave the cid pending so a later round can retry.
                    // Caveat: if the downstream `Found` handler drops this
                    // event (e.g. the channel already advanced to
                    // Connecting via another server), the probe slot is
                    // consumed without a paired record_success/_failure —
                    // `allow()`'s `probe_timeout` self-heal admits a fresh
                    // probe after 30s, so the breaker is delayed, not
                    // stranded.
                    if !state.breakers.allow(server_addr) {
                        state.count_reply(cid, seq, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                    let pv_name = p.pv_name.clone();
                    state.take_found(cid, seq, recv_time);
                    tracing::debug!(
                        pv = %pv_name, cid, server = %server_addr,
                        "PV search resolved"
                    );
                    // record the resolved server so a second
                    // SEARCH reply for the same cid (from a different
                    // IOC) can be diagnosed as multiply-defined.
                    if state.resolved.len() >= MULTIPLY_DEFINED_RESOLVED_CAP {
                        if let Some(&victim) = state.resolved.keys().next() {
                            state.resolved.remove(&victim);
                        }
                    }
                    state.resolved.insert(
                        cid,
                        Resolved {
                            pv_name,
                            server: server_addr,
                            reported: Vec::new(),
                        },
                    );
                    let _ = response_tx.send(SearchResponse::Found {
                        cid,
                        server_addr,
                        set_up: layout.set_up(minor, &hdr),
                    });
                }
                // Duplicate-detect was here; moved above the
                // penalty / breaker gates.
            }
            CA_PROTO_NOT_FOUND => {
                // Server explicitly told us the PV is not on it. We don't
                // remove the channel — another server in the addr list may
                // still answer Found.
            }
            _ => {}
        }

        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
    }
}

// ---------------------------------------------------------------------------
// Per-tick bucket processing
// ---------------------------------------------------------------------------

/// Process exactly one search bucket. Each pending in this bucket
/// gets a UDP retransmit and is then re-armed into a future bucket
/// using pvxs's `nSearch+1` escalation (`tickSearch` line 1193-1196):
///
/// ```text
/// next = (idx + min(attempt, nBuckets)) % nBuckets
/// ```
///
/// `attempt` is bumped immediately after the send so the first
/// retry lands at idx+1 (1 s later), the second at idx+2 (2 s
/// after that), the third at idx+3 (4 s total), …, capping at
/// idx+30 (one full ring = 30 s steady-state). The earlier
/// `holdoff_cycles=10` design conflated pvxs's pre-CREATE_CHANNEL
/// holdoff with the Active-disconnect retry path; pvxs only uses
/// the 10-bucket holdoff for `Channel::Connecting` drops, never
/// for the steady reconnect cadence.
///
/// Cascade smoothing: when the chosen `next` bucket is overloaded
/// vs `next+1` by 100+ entries, defer to `next+1` (mirrors pvxs
/// `client.cpp:1199-1206`). Lets a mass-disconnect spread across
/// two ticks instead of one.
///
/// The re-arm goes through [`SearchRing::insert`], as a search entering
/// the ring does: one due in a bucket that holds a fifteenth of the ring,
/// or 100, spills to the next. The previous lane-based scheduler had every
/// channel fire on its own deadline and relied on AIMD to dampen storms after
/// the fact; the bucket scheduler prevents storms by construction.
async fn process_bucket(
    state: &mut SearchEngineState,
    now: Instant,
    transport: &mut SearchTransport,
    nameserver_txs: &[mpsc::Sender<Vec<u8>>],
) {
    // Expire old penalties.
    state.penalty.retain(|_, entry| entry.until > now);

    let current = state.current_bucket;
    let bucket_ids = state.ring.take(current);

    let mut to_send: Vec<u32> = Vec::new();
    for sid in bucket_ids {
        let Some(p) = state.pending.get_mut(&sid) else {
            continue;
        };
        p.sent(now);
        p.attempt = p.attempt.saturating_add(1);
        let attempt = p.attempt;
        // Diagnostic counter (CaChannel::search_attempts) is bumped
        // by fire_searches when the SEARCH actually goes on the
        // wire.
        to_send.push(sid);

        let due = cascade_smoothed_next(current, attempt, |b| state.ring.buckets()[b].len());
        let b = state.ring.insert(sid, due);
        if let Some(p) = state.pending.get_mut(&sid) {
            p.slot = Slot::Bucket(b);
        }
    }

    state.current_bucket = (state.current_bucket + 1) % N_SEARCH_BUCKETS;

    let seq_begin = state.dgram_seq.wrapping_add(1);
    if !to_send.is_empty() {
        fire_searches(state, &to_send, transport, nameserver_txs).await;
    }
    state.ring_last = SendRound {
        seq_begin,
        seq_end: state.dgram_seq,
        at: now,
    };
}

/// Build batched UDP SEARCH datagrams for `cids` and send via every
/// destination + nameserver channel. One VERSION header per datagram
/// carries the rolling sequence number with the `sequenceNoIsValid`
/// marker (matches C EPICS `dgSeqNo`); the server echoes it, and the
/// echo times the round trip as libca's `searchTimer` does. Replies
/// resolve unconditionally (see `handle_search_response`).
async fn fire_searches(
    state: &mut SearchEngineState,
    cids: &[u32],
    transport: &mut SearchTransport,
    nameserver_txs: &[mpsc::Sender<Vec<u8>>],
) {
    state.dgram_seq = state.dgram_seq.wrapping_add(1);
    let version_hdr = {
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        // C `caProto.h:128` defines `sequenceNoIsValid = 1`: this
        // marker in the per-datagram VERSION header's `m_dataType`
        // tells the server its `m_cid` carries a valid seqno that
        // must be echoed in the reply VERSION (C `cas_send_dg_msg`,
        // `caserverio.c:194-197`). Pre-fix Rust sent `0x8000`, which
        // libca never recognises — the server then never echoed the
        // seqno. Its echo times the round trip while it falls in the
        // ring's last window (`take_found`), and replies resolve
        // unconditionally, matching C `searchRespAction`.
        h.data_type = 1;
        h.cid = state.dgram_seq;
        h.to_bytes()
    };

    // Build batched UDP datagrams (multi-search per packet, MTU-bounded).
    // Bucket distribution caps per-tick load at ~pending/N_SEARCH_BUCKETS,
    // so no AIMD throttling is needed.
    let mut current_frame = Vec::with_capacity(MAX_UDP_SEND);
    current_frame.extend_from_slice(&version_hdr);

    for sid in cids {
        let Some(p) = state.pending.get(sid) else {
            continue;
        };
        let payload = p.search_payload.clone();
        // CA-035 diagnostic counter: bump per-cid each time we
        // commit to fanning a SEARCH out. Single fire_searches call
        // == one logical attempt for the cid regardless of how many
        // UDP datagrams the addr_list / nameserver fanout produces
        // (matches libca ca_search_attempts(chid) "attempt" semantic).
        // Use fetch_add so a beacon anomaly's restart (which resets
        // p.attempt to 0)
        // does NOT make this counter regress.
        state
            .attempts
            .entry(*sid)
            .or_insert_with(|| AtomicU32::new(0))
            .fetch_add(1, Ordering::Relaxed);

        if current_frame.len() + payload.len() > MAX_UDP_SEND
            && current_frame.len() > CaHeader::SIZE
        {
            transport.fanout(&current_frame, "bucket").await;
            for ns_tx in nameserver_txs {
                ns_try_send(ns_tx, current_frame.clone());
            }
            current_frame.clear();
            current_frame.extend_from_slice(&version_hdr);
        }

        if CaHeader::SIZE + payload.len() > MAX_UDP_SEND {
            // Single payload exceeds MTU — solo send.
            let mut solo = Vec::with_capacity(CaHeader::SIZE + payload.len());
            solo.extend_from_slice(&version_hdr);
            solo.extend_from_slice(&payload);
            transport.fanout(&solo, "solo").await;
            for ns_tx in nameserver_txs {
                ns_try_send(ns_tx, solo.clone());
            }
        } else {
            current_frame.extend_from_slice(&payload);
        }
    }

    // Flush the final frame.
    if current_frame.len() > CaHeader::SIZE {
        transport.fanout(&current_frame, "flush").await;
        for ns_tx in nameserver_txs {
            ns_try_send(ns_tx, current_frame.clone());
        }
    }
}

/// Drop-on-full helper for nameserver TCP send queues. Mirrors libca
/// behavior under TCP stall: bounded queue, drop excess, log + bump
/// the metric so operators can see queue pressure. Lp #739789.
fn ns_try_send(ns_tx: &mpsc::Sender<Vec<u8>>, frame: Vec<u8>) {
    use tokio::sync::mpsc::error::TrySendError;
    match ns_tx.try_send(frame) {
        Ok(()) => {}
        Err(TrySendError::Full(_)) => {
            metrics::counter!("ca_client_nameserver_queue_drops_total").increment(1);
            tracing::warn!(
                "EPICS_CA_NAME_SERVERS queue full — dropping search frame \
                 (peer is slow/unresponsive; raise EPICS_CA_NAMESERVER_QUEUE_DEPTH \
                 if the peer is healthy)"
            );
        }
        Err(TrySendError::Closed(_)) => {
            // Receiver task exited — nothing more we can do here.
        }
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Build per-channel search payload (SEARCH header + padded PV name).
/// Does NOT include the VERSION header — that is prepended once per datagram.
fn build_search_payload(cid: u32, pv_name: &[u8]) -> Vec<u8> {
    let pv_payload = pad_bytes(pv_name);

    let mut search_hdr = CaHeader::new(CA_PROTO_SEARCH);
    search_hdr.postsize = pv_payload.len() as u16;
    // C `libca/udpiiu.cpp::searchMsg()` sets
    // `m_dataType = DONTREPLY`. The TCP search path on the server
    // only sends CA_PROTO_NOT_FOUND when `DOREPLY` is set, and
    // libca's TCP response table treats CA_PROTO_NOT_FOUND as a
    // bad TCP response. Pre-fix Rust used `CA_DO_REPLY` for every
    // search, eliciting negative replies that libca never asks
    // for and that the Rust parser then ignores.
    search_hdr.data_type = CA_DONT_REPLY;
    search_hdr.count = CA_MINOR_VERSION;
    search_hdr.cid = cid;
    search_hdr.available = cid;

    let mut payload = Vec::with_capacity(CaHeader::SIZE + pv_payload.len());
    payload.extend_from_slice(&search_hdr.to_bytes());
    payload.extend_from_slice(&pv_payload);
    payload
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    /// A literal-IP name-server entry — what every test here configures;
    /// `refresh_dns` is a no-op for it.
    fn ns_entry(addr: SocketAddr) -> crate::client::AddrEntry {
        crate::client::AddrEntry::new(addr, None, addr.port())
    }

    /// C `getNTimers` (`udpiiu.cpp:96-111`) caps the search-timer ladder at 18
    /// rungs, so the effective ceiling on `EPICS_CA_MAX_SEARCH_PERIOD` is
    /// `(1 << 17) * 32e-3 == 4194.304 s` and the boundary sits at
    /// `(1 << 18) * 32e-3 == 8388.608 s`. Every row here was run against the
    /// compiled `caget`: 8388.607 is silent, 8388.608 prints the "(high)" pair.
    #[test]
    fn search_timer_ladder_bounds_the_max_search_period() {
        assert_eq!(max_search_period_upper_limit_secs(), 4194.304);

        // Inside the ladder: no clamp, no diagnostic.
        for period in [60.0, 300.0, 4194.304, 8388.607] {
            assert!(
                search_timer_count(period) <= MAX_SEARCH_TIMER_COUNT,
                "{period} s fits C's 18-rung ladder"
            );
        }
        // Past it: C clamps and says so.
        for period in [8388.608, 8389.0, 100_000.0, f64::INFINITY] {
            assert!(
                search_timer_count(period) > MAX_SEARCH_TIMER_COUNT,
                "{period} s is past C's 18-rung ladder"
            );
        }
    }

    fn schedule_initial(state: &mut SearchEngineState, cid: u32, pv_name: &str) {
        handle_request(
            state,
            SearchRequest::Schedule {
                cid,
                pv_name: pv_name.into(),
                reason: SearchReason::Initial,
            },
            Instant::now(),
        );
    }

    /// `EPICS_CA_MAX_SEARCH_PERIOD` must follow the C
    /// `udpiiu.cpp::getMaxPeriod` semantics — default 300 s when
    /// unset, lower-limited at 60 s when explicitly set below it,
    /// default kept on a value that is not a finite positive number.
    ///
    /// Pre-fix Rust defaulted to 30 s when unset (not the documented
    /// C 300 s) and accepted any positive value verbatim, so a
    /// configured `45` was honoured as 45 s instead of being clamped
    /// up to C's 60 s lower bound. `normal_tick` is the consumer:
    /// `tick = period / N_SEARCH_BUCKETS`.
    #[test]
    fn ex_r2_max_search_period_matches_c_default_and_lower_bound() {
        if own_process::rerun_with_env(&[("EPICS_CA_MAX_SEARCH_PERIOD", None)]) {
            return;
        }

        // Unset → documented C default of 300 s (NOT the pre-fix
        // historical Rust 30 s). tick = 300/30 = 10 s.
        assert_eq!(
            resolve_max_search_period_secs(),
            300.0,
            "unset env must default to C's 300 s, not the old 30 s"
        );
        assert_eq!(
            normal_tick_for(resolve_max_search_period_secs()).get(),
            Duration::from_secs(10)
        );

        // Configured value below the 60 s lower limit → clamped up
        // to 60 s (C `maxPeriod < maxSearchPeriodLowerLimit`).
        // SAFETY: this test's own process, which reads no env on another
        // thread.
        unsafe { own_process::set_in_own_process("EPICS_CA_MAX_SEARCH_PERIOD", "45") };
        assert_eq!(
            resolve_max_search_period_secs(),
            60.0,
            "a configured 45 s must clamp UP to C's 60 s lower bound"
        );
        assert_eq!(
            normal_tick_for(resolve_max_search_period_secs()).get(),
            Duration::from_secs(2)
        );

        // Configured value at/above the lower limit → honoured.
        unsafe { own_process::set_in_own_process("EPICS_CA_MAX_SEARCH_PERIOD", "120") };
        assert_eq!(resolve_max_search_period_secs(), 120.0);
        assert_eq!(
            normal_tick_for(resolve_max_search_period_secs()).get(),
            Duration::from_secs(4)
        );

        // The documented C default expressed explicitly.
        unsafe { own_process::set_in_own_process("EPICS_CA_MAX_SEARCH_PERIOD", "300") };
        assert_eq!(resolve_max_search_period_secs(), 300.0);

        // Non-numeric value → C keeps the default (longStatus != 0).
        unsafe { own_process::set_in_own_process("EPICS_CA_MAX_SEARCH_PERIOD", "not-a-number") };
        assert_eq!(
            resolve_max_search_period_secs(),
            300.0,
            "a non-numeric value must fall back to the 300 s default"
        );

        // Values that parse but are not finite and positive fail C's
        // `finite(maxPeriod) && maxPeriod > 0.0` gate (`udpiiu.cpp:77`) and
        // reset to the default, not to the lower bound.
        for value in ["-5", "0", "nan", "inf", "-inf"] {
            unsafe { own_process::set_in_own_process("EPICS_CA_MAX_SEARCH_PERIOD", value) };
            assert_eq!(
                resolve_max_search_period_secs(),
                300.0,
                "{value} must fall back to the 300 s default"
            );
        }
    }

    /// Reproducer for Launchpad bug #739789 (TCP nameserver send queue
    /// memory leak): a stuck/slow TCP peer caused libca's `sendQue` to
    /// grow unbounded as the UDP search agent kept pushing frames.
    /// In epics-rs the nameserver-send channel is now bounded via
    /// `EPICS_CA_NAMESERVER_QUEUE_DEPTH` (default 256), and
    /// `ns_try_send` drops the frame instead of blocking or queuing.
    /// This test exercises the helper directly: with a 2-slot channel
    /// and no consumer, the third send must drop.
    #[epics_macros_rs::epics_test]
    async fn nameserver_queue_drops_when_full_no_leak() {
        let (tx, mut rx) = mpsc::channel::<Vec<u8>>(2);
        ns_try_send(&tx, vec![1, 2, 3]);
        ns_try_send(&tx, vec![4, 5, 6]);
        // Capacity is exhausted — third call must drop, not block.
        ns_try_send(&tx, vec![7, 8, 9]);
        // Drain: only the first two frames are present. The third was
        // dropped, not queued — that is the regression guard.
        assert_eq!(rx.try_recv().unwrap(), vec![1, 2, 3]);
        assert_eq!(rx.try_recv().unwrap(), vec![4, 5, 6]);
        assert!(
            rx.try_recv().is_err(),
            "third frame must be dropped, not queued (lp #739789)"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn nameserver_queue_handles_closed_receiver() {
        // Receiver dropped — ns_try_send must not panic.
        let (tx, rx) = mpsc::channel::<Vec<u8>>(2);
        drop(rx);
        ns_try_send(&tx, vec![1, 2, 3]);
        // Reaching this line means the call did not panic.
    }

    #[test]
    fn build_search_payload_size() {
        let payload = build_search_payload(42, b"TEST:PV");
        // CaHeader::SIZE (16) + pad_string("TEST:PV") = 16 + 8 = 24
        assert_eq!(payload.len(), 24);
    }

    /// libca's search carries `pName` as its bytes (`udpiiu::pushDatagramMsg`).
    #[test]
    fn build_search_payload_carries_a_non_utf8_name_byte_for_byte() {
        let payload = build_search_payload(1, b"T:\xff");
        assert_eq!(&payload[CaHeader::SIZE..], b"T:\xff\0\0\0\0\0");
    }

    #[test]
    fn build_search_payload_alignment() {
        let payload = build_search_payload(1, b"A");
        // pad_string("A") = 8 bytes (1 char + null + 6 padding)
        assert_eq!(payload.len(), CaHeader::SIZE + 8);
        assert_eq!(payload.len() % 8, 0);
    }

    /// The default engine: a 10 s ring tick, early rungs started at `t0`.
    fn engine(t0: Instant) -> SearchEngineState {
        SearchEngineState::with_attempts(
            std::sync::Arc::new(dashmap::DashMap::new()),
            normal_tick_for(max_search_period_default_secs()).get(),
            t0,
        )
    }

    fn schedule(state: &mut SearchEngineState, cid: u32, reason: SearchReason, now: Instant) {
        handle_request(
            state,
            SearchRequest::Schedule {
                cid,
                pv_name: format!("PV:{cid}").into(),
                reason,
            },
            now,
        );
    }

    /// A datagram's sequence number and the cids it searches for.
    fn searches(frame: &[u8]) -> (u32, Vec<u32>) {
        assert!(frame.len() <= MAX_UDP_SEND, "{} bytes", frame.len());
        let version = CaHeader::from_bytes(frame).expect("VERSION header");
        assert_eq!(version.cmmd, CA_PROTO_VERSION);
        assert_eq!(version.data_type, SEQUENCE_NO_IS_VALID);
        let mut cids = Vec::new();
        let mut offset = CaHeader::SIZE;
        while offset < frame.len() {
            let hdr = CaHeader::from_bytes(&frame[offset..]).expect("SEARCH header");
            assert_eq!(hdr.cmmd, CA_PROTO_SEARCH);
            cids.push(hdr.cid);
            offset += CaHeader::SIZE + hdr.postsize as usize;
        }
        (version.cid, cids)
    }

    /// Runs the early rungs on their own clock, each step at the next due
    /// expiry, with nothing answering, until `stop` holds after a step;
    /// returns that step's moment.
    fn step_until(
        state: &mut SearchEngineState,
        cid: u32,
        mut stop: impl FnMut(&SearchEngineState, bool) -> bool,
    ) -> Instant {
        for _ in 0..1_000 {
            let due = state.next_due().expect("an early search stays on a rung");
            let sent = state
                .expire_due(due)
                .iter()
                .any(|f| searches(f).1.contains(&cid));
            if stop(state, sent) {
                return due;
            }
        }
        panic!("the early rungs never got there");
    }

    /// When, after `t0`, each of the next `n` searches for `cid` was sent.
    fn send_times(state: &mut SearchEngineState, cid: u32, t0: Instant, n: usize) -> Vec<Duration> {
        (0..n)
            .map(|_| step_until(state, cid, |_, sent| sent) - t0)
            .collect()
    }

    /// Answers every search in `frames` at `now`, echoing its datagram.
    fn answer(state: &mut SearchEngineState, frames: &[Vec<u8>], now: Instant) {
        for frame in frames {
            let (seq, cids) = searches(frame);
            for cid in cids {
                state.take_found(cid, Some(seq), now);
            }
        }
    }

    /// The ring's ticks, sent to a name server's queue that the test reads.
    struct TestRing {
        transport: SearchTransport,
        ns_tx: mpsc::Sender<Vec<u8>>,
        ns_rx: mpsc::Receiver<Vec<u8>>,
    }

    impl TestRing {
        fn new() -> Self {
            let ns: SocketAddr = "127.0.0.1:5064".parse().unwrap();
            let (ns_tx, ns_rx) = mpsc::channel(4096);
            Self {
                transport: SearchTransport::name_servers_only(&[ns_entry(ns)])
                    .expect("non-empty NS list"),
                ns_tx,
                ns_rx,
            }
        }

        /// One ring tick at `now`: the cids it searched.
        async fn tick(&mut self, state: &mut SearchEngineState, now: Instant) -> Vec<u32> {
            self.tick_frames(state, now)
                .await
                .into_iter()
                .flat_map(|(_, cids)| cids)
                .collect()
        }

        /// One ring tick at `now`: each datagram's sequence number and cids.
        async fn tick_frames(
            &mut self,
            state: &mut SearchEngineState,
            now: Instant,
        ) -> Vec<(u32, Vec<u32>)> {
            process_bucket(
                state,
                now,
                &mut self.transport,
                std::slice::from_ref(&self.ns_tx),
            )
            .await;
            let mut frames = Vec::new();
            while let Ok(frame) = self.ns_rx.try_recv() {
                frames.push(searches(&frame));
            }
            frames
        }
    }

    /// The early rungs and the ring on one clock, nothing answering.
    struct Run {
        clock: Instant,
        next_tick: Instant,
        ring: TestRing,
    }

    impl Run {
        fn new(state: &SearchEngineState, t0: Instant) -> Self {
            Self {
                clock: t0,
                next_tick: deadline_after(t0, state.tick),
                ring: TestRing::new(),
            }
        }

        /// When [`Self::step`] runs next: the earliest rung expiry before the
        /// ring's next tick, or else that tick.
        fn next_at(&self, state: &SearchEngineState) -> Instant {
            match state.next_due() {
                Some(due) if due < self.next_tick => self.clock.max(due),
                _ => self.next_tick,
            }
        }

        /// Runs the next rung expiry or ring tick: the cids it searched.
        async fn step(&mut self, state: &mut SearchEngineState) -> Vec<u32> {
            self.step_frames(state)
                .await
                .into_iter()
                .flat_map(|(_, cids)| cids)
                .collect()
        }

        /// [`Self::step`], each datagram's sequence number and cids.
        async fn step_frames(&mut self, state: &mut SearchEngineState) -> Vec<(u32, Vec<u32>)> {
            self.clock = self.next_at(state);
            if self.clock < self.next_tick {
                state
                    .expire_due(self.clock)
                    .iter()
                    .map(|f| searches(f))
                    .collect()
            } else {
                self.next_tick = deadline_after(self.clock, state.tick);
                self.ring.tick_frames(state, self.clock).await
            }
        }
    }

    /// A name as long as a facility's PVs: 25 searches fill a datagram.
    #[cfg(ca_beacon_monitor)]
    fn facility_pv(cid: u32) -> String {
        format!("BL01:DEV{cid:05}:VALUE_RBV")
    }

    /// The early rungs and the ring on one clock, beside a server that
    /// answers every search sent from `up` on, `rtt` later, echoing its
    /// datagram, and whose first beacon at `up` raises an anomaly. Returns
    /// when each search was answered, after `up`.
    #[cfg(ca_beacon_monitor)]
    async fn answered_after(
        state: &mut SearchEngineState,
        t0: Instant,
        up: Instant,
        rtt: Duration,
    ) -> Vec<Duration> {
        let mut run = Run::new(state, t0);
        let mut replies: std::collections::VecDeque<(Instant, u32, Vec<u32>)> =
            std::collections::VecDeque::new();
        let mut anomaly = Some(up);
        let mut found = Vec::new();
        let end = deadline_after(up, state.tick * N_SEARCH_BUCKETS as u32);
        while !state.pending.is_empty() && run.clock < end {
            let next = run.next_at(state);
            if let Some(at) = anomaly.filter(|&at| at <= next) {
                run.clock = run.clock.max(at);
                state.beacon_anomaly(at);
                anomaly = None;
                continue;
            }
            if let Some(&(at, ..)) = replies.front()
                && at <= next
            {
                run.clock = run.clock.max(at);
                while let Some((_, seq, cids)) = replies.pop_front_if(|(t, ..)| *t == at) {
                    for cid in cids {
                        if state.take_found(cid, Some(seq), at).is_some() {
                            found.push(at - up);
                        }
                    }
                }
                continue;
            }
            for (seq, cids) in run.step_frames(state).await {
                if run.clock >= up {
                    replies.push_back((deadline_after(run.clock, rtt), seq, cids));
                }
            }
        }
        found
    }

    /// C `installNewChannel`: a new channel goes on the first early rung, as
    /// does a reconnecting one, and a rung that has sent nothing sends them
    /// at once.
    #[test]
    fn a_new_or_reconnecting_channel_is_searched_on_the_first_early_rung() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        schedule(&mut state, 2, SearchReason::Reconnect, t0);
        for cid in [1, 2] {
            assert!(matches!(
                state.pending[&cid].slot,
                Slot::EarlyReq { rung: 0, .. }
            ));
        }
        assert_eq!(state.next_due(), Some(t0));
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    /// A channel joining a rung whose last round is answered is searched at
    /// once, so a caller creating one channel after another's reply, as the
    /// gateway resolves its searches, pays a round trip each and not the
    /// rung's period; one joining while a search is unanswered waits for the
    /// period.
    #[test]
    fn a_channel_joining_an_answered_rung_is_searched_at_once() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let mut now = t0;
        for cid in 0..100 {
            schedule(&mut state, cid, SearchReason::Initial, now);
            assert_eq!(state.next_due(), Some(now), "channel {cid}");
            let frames = state.expire_due(now);
            assert_eq!(searches(&frames[0]).1, [cid]);
            answer(
                &mut state,
                &frames,
                deadline_after(now, Duration::from_micros(500)),
            );
            now = deadline_after(now, Duration::from_millis(1));
        }

        schedule(&mut state, 100, SearchReason::Initial, now);
        assert_eq!(searches(&state.expire_due(now)[0]).1, [100]);
        schedule(
            &mut state,
            101,
            SearchReason::Initial,
            deadline_after(now, Duration::from_millis(1)),
        );
        assert_eq!(
            state.next_due(),
            Some(deadline_after(now, rung_period(0, &state.rtte, state.tick)))
        );
    }

    #[test]
    fn cancel_takes_the_channel_off_its_rung() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        handle_request(&mut state, SearchRequest::Cancel { cid: 1 }, t0);
        assert!(state.pending.is_empty());
        assert!(state.rungs.iter().all(EarlyRung::is_idle));
        assert_eq!(state.next_due(), None);
    }

    /// The gap this lane closes: nothing answers the first search, and the
    /// early rungs resend it on libca's schedule, the first retry a period of
    /// the first rung after the first search and no gap longer than the two
    /// rungs' periods,
    /// where the ring alone waited two ticks, 20 s at the default period.
    #[test]
    fn a_lost_first_search_is_retried_within_libcas_schedule() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let sent = send_times(&mut state, 1, t0, 6);
        let period = |i: usize| rung_period(i, &state.rtte, state.tick);
        assert!(sent[0] <= period(0), "first search at {:?}", sent[0]);
        for k in 1..sent.len() {
            let gap = sent[k] - sent[k - 1];
            assert!(
                gap <= period(k - 1) + period(k),
                "retry {k} came {gap:?} after the search before it; sent at {sent:?}"
            );
        }
        assert_eq!(
            sent[..2],
            [Duration::ZERO, Duration::from_millis(32)],
            "sent at {sent:?}"
        );
    }

    /// A search the top early rung leaves unanswered joins the ring in the
    /// bucket the next tick sends, its pvxs escalation starting over.
    #[test]
    fn an_unanswered_early_search_hands_over_to_the_ring() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.current_bucket = 7;
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let top = state.rungs.len() - 1;
        let handed_over = step_until(&mut state, 1, |state, _| {
            matches!(state.pending[&1].slot, Slot::Bucket(_))
        });
        assert_eq!(state.pending[&1].slot, Slot::Bucket(7));
        assert_eq!(state.ring.buckets()[7], BTreeSet::from([1]));
        assert_eq!(state.pending[&1].attempt, 0);
        assert!(state.rungs.iter().all(EarlyRung::is_idle));
        assert_eq!(state.next_due(), None);
        assert!(
            handed_over - t0 > rung_period(top, &state.rtte, state.tick),
            "handed over at {:?}",
            handed_over - t0
        );
    }

    /// A channel waiting on the top early rung, admitted at the round-trip
    /// floor, is searched within a tick after one slow reply lifts the
    /// estimate, not after 2^8 times the new estimate. It waits behind a
    /// search that rung sent a moment earlier and nothing answered.
    #[test]
    fn a_rise_in_the_round_trip_holds_no_early_rung_past_a_tick() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let top = state.rungs.len() - 1;
        schedule(&mut state, 3, SearchReason::Initial, t0);
        assert_eq!(searches(&state.expire_due(t0)[0]).1, [3]);
        schedule(
            &mut state,
            1,
            SearchReason::Initial,
            deadline_after(t0, Duration::from_millis(1)),
        );
        let climbed = step_until(
            &mut state,
            1,
            |state, _| matches!(state.pending[&1].slot, Slot::EarlyReq { rung, .. } if rung == top),
        );

        schedule(&mut state, 2, SearchReason::Initial, climbed);
        let sent_at = state.next_due().unwrap();
        let frames = state.expire_due(sent_at);
        let (seq, _) = frames
            .iter()
            .map(|f| searches(f))
            .find(|(_, cids)| cids.contains(&2))
            .expect("the first rung sends the new search");
        state.take_found(
            2,
            Some(seq),
            deadline_after(sent_at, Duration::from_secs(2)),
        );
        assert!(state.rtte.get() > 2.0, "{} s", state.rtte.get());

        let due = step_until(&mut state, 1, |_, sent| sent);
        let next = state.next_due().expect("the top rung awaits its reply");
        assert!(
            next - due <= state.tick,
            "the top rung next acts {:?} after it sent",
            next - due
        );
    }

    /// A search for `cid` in no list yet.
    fn pending_search(cid: u32) -> PendingSearch {
        PendingSearch::new(cid, format!("PV:{cid}").into(), Slot::Governed)
    }

    /// A backlog that joins a rung after a lost round stays in line through
    /// the next: answered in full, its last reply sends the next round at
    /// once at twice the datagrams, which clears the backlog before the
    /// ring's next tick would send any of it.
    #[test]
    fn an_answered_rung_keeps_a_backlog_that_joined_after_a_lost_round() {
        const N: u32 = 2_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.pending.insert(0, pending_search(0));
        state.climb_to(BEACON_ANOMALY_RUNG, 0, t0);
        let lost_round = state.next_due().expect("the eighth rung holds it");
        assert_eq!(state.expire_due(lost_round).len(), 1);
        for cid in 1..=N {
            state.pending.insert(cid, pending_search(cid));
            state.climb_to(BEACON_ANOMALY_RUNG, cid, lost_round);
        }

        let first = state.next_due().expect("the eighth rung holds the backlog");
        let mut now = first;
        while (1..=N).any(|cid| state.pending.contains_key(&cid)) {
            let frames = state.expire_due(now);
            let handed: Vec<u32> = (1..=N)
                .filter(|cid| {
                    state
                        .pending
                        .get(cid)
                        .is_some_and(|p| matches!(p.slot, Slot::Bucket(_)))
                })
                .collect();
            assert!(
                handed.is_empty(),
                "{} of the backlog handed to the ring at {:?}",
                handed.len(),
                now - first
            );
            assert!(
                !frames.is_empty(),
                "the rung sent nothing at {:?}",
                now - first
            );
            now = deadline_after(now, Duration::from_millis(1));
            answer(&mut state, &frames, now);
            if let Some(due) = state.next_due() {
                now = now.max(due);
            }
        }
        assert!(
            now - first < state.tick,
            "the backlog took {:?}",
            now - first
        );
    }

    /// Ten thousand searches nothing answers, all on the early rungs, where
    /// one datagram an expiry (`rate_last_round`) would hold the last of them
    /// on the eighth rung for half an hour: none waits longer than the max
    /// search period between searches.
    #[epics_macros_rs::epics_test]
    async fn a_backlog_on_the_early_rungs_is_searched_within_the_max_search_period() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let max_search_period = state.tick * N_SEARCH_BUCKETS as u32;
        let end = deadline_after(t0, state.tick * 80);
        let mut run = Run::new(&state, t0);
        let mut last: HashMap<u32, Instant> = (0..N).map(|cid| (cid, t0)).collect();
        let mut worst = Duration::ZERO;
        while run.clock < end {
            for cid in run.step(&mut state).await {
                let before = last.insert(cid, run.clock).expect("a scheduled search");
                worst = worst.max(run.clock - before);
            }
        }
        worst = last.values().map(|&at| end - at).fold(worst, Duration::max);
        assert!(
            worst <= max_search_period,
            "a search waited {worst:?} between searches, past {max_search_period:?}"
        );
    }

    /// Twenty thousand new channels nothing answers: the first rung, at one
    /// datagram an expiry, sends them all long before the ring would, so each
    /// is first searched at its pace, none handed to the ring.
    #[epics_macros_rs::epics_test]
    async fn a_burst_of_new_channels_is_first_searched_at_the_first_rungs_pace() {
        const N: u32 = 20_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let longest = build_search_payload(N - 1, format!("PV:{}", N - 1).as_bytes()).len();
        let datagrams = (N as usize).div_ceil((MAX_UDP_SEND - CaHeader::SIZE) / longest);
        let paced = rung_period(0, &state.rtte, state.tick) * datagrams as u32;
        let end = deadline_after(t0, state.tick * N_SEARCH_BUCKETS as u32);
        let mut run = Run::new(&state, t0);
        let mut first: HashMap<u32, Duration> = HashMap::new();
        while first.len() < N as usize && run.clock < end {
            for cid in run.step(&mut state).await {
                first.entry(cid).or_insert(run.clock - t0);
            }
        }
        let last = first.values().max().copied();
        assert!(
            first.len() == N as usize && last <= Some(paced),
            "{} of {N} searched, the last at {last:?}, past the first rung's {paced:?}",
            first.len()
        );
    }

    /// C's congestion control paces a burst of new channels: a rung starts at
    /// one datagram per expiry, doubles it each time a round is answered in
    /// full, sending again at once, and stops at 64.
    #[test]
    fn a_fully_answered_round_doubles_the_datagrams_up_to_64() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..10_000 {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let now = t0;
        let mut per_expiry = Vec::new();
        let mut searched = 0;
        while !state.pending.is_empty() {
            assert_eq!(state.next_due(), Some(now), "after {per_expiry:?}");
            let frames = state.expire_due(now);
            per_expiry.push(frames.len());
            searched += frames.iter().map(|f| searches(f).1.len()).sum::<usize>();
            answer(&mut state, &frames, now);
        }
        assert_eq!(searched, 10_000);
        assert_eq!(per_expiry[..7], [1, 2, 4, 8, 16, 32, 64]);
        let (last, steady) = per_expiry[7..].split_last().unwrap();
        assert!(steady.iter().all(|&n| n == 64), "{per_expiry:?}");
        assert!((1..=64).contains(last), "{per_expiry:?}");
    }

    /// A round with a reply missing halves the threshold and restarts from
    /// one datagram, a period later; the unanswered channel climbs to a rung
    /// that has sent nothing, which sends it at once.
    #[test]
    fn a_lost_reply_restarts_from_one_datagram() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..10_000 {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let now = deadline_after(t0, rung_period(0, &state.rtte, state.tick));
        for datagrams in [1, 2, 4] {
            let frames = state.expire_due(now);
            assert_eq!(frames.len(), datagrams);
            answer(&mut state, &frames, now);
        }
        let frames = state.expire_due(now);
        assert_eq!(frames.len(), 8);
        let lost = searches(&frames[0]).1[0];
        for frame in &frames {
            let (seq, cids) = searches(frame);
            for cid in cids.into_iter().filter(|&cid| cid != lost) {
                state.take_found(cid, Some(seq), now);
            }
        }

        let next = state.next_due().unwrap();
        assert_eq!(
            next,
            deadline_after(now, rung_period(0, &state.rtte, state.tick))
        );
        let frames = state.expire_due(next);
        assert_eq!(frames.len(), 2);
        assert!(!searches(&frames[0]).1.contains(&lost));
        assert_eq!(searches(&frames[1]).1, [lost]);
        assert_eq!(state.rungs[0].frames_per_try_congest_thresh, 4.0);
        assert!(matches!(
            state.pending[&lost].slot,
            Slot::EarlyResp { rung: 1, .. }
        ));
    }

    /// A reply this client drops, from a server in the penalty box or on
    /// `EPICS_RS_CLIENT_IGNORE`, still came back: it counts toward the round
    /// that sent its search, once however many arrive, so a round every
    /// search came back from doubles the rung's datagrams. Counted as lost,
    /// it would halve the threshold and send new channels one datagram at a
    /// time.
    #[test]
    fn a_dropped_reply_counts_once_toward_its_round() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let penalized: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let ignored: SocketAddr = "10.0.0.2:5064".parse().unwrap();
        let open: SocketAddr = "10.0.0.3:5064".parse().unwrap();
        state.penalty.insert(
            penalized,
            PenaltyEntry {
                until: deadline_after(t0, Duration::from_secs(60)),
            },
        );
        state.ignored_servers.insert(Ipv4Addr::new(10, 0, 0, 2));
        for cid in 1..=3 {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let frames = state.expire_due(t0);
        assert_eq!(frames.len(), 1);
        let (seq, cids) = searches(&frames[0]);
        assert_eq!(cids, [1, 2, 3]);

        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel();
        for (cid, server) in [
            (1, penalized),
            (1, penalized),
            (1, ignored),
            (2, ignored),
            (3, open),
        ] {
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.data_type = SEQUENCE_NO_IS_VALID;
            version.cid = seq;
            version.count = CA_MINOR_VERSION;
            let mut dgram = version.to_bytes().to_vec();
            dgram.extend_from_slice(&search_reply(cid, server));
            handle_udp_response(&mut state, &dgram, server, &resp_tx);
        }
        assert!(matches!(
            resp_rx.try_recv(),
            Ok(SearchResponse::Found { cid: 3, .. })
        ));
        assert!(resp_rx.try_recv().is_err());

        let t1 = deadline_after(t0, Duration::from_millis(1));
        for cid in 10..210 {
            schedule(&mut state, cid, SearchReason::Initial, t1);
        }
        assert_eq!(state.next_due(), Some(t1));
        let new_searched: usize = state
            .expire_due(t1)
            .iter()
            .map(|f| searches(f).1.into_iter().filter(|&cid| cid >= 10).count())
            .sum();
        assert_eq!(new_searched, 2 * 42, "two datagrams of new channels");
    }

    /// C `updateRTTE`: a reply echoing one of the datagrams its rung last
    /// sent times the round trip, and the rungs' periods follow; one echoing
    /// an older datagram does not.
    #[test]
    fn a_reply_to_the_last_round_times_the_round_trip() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        schedule(&mut state, 2, SearchReason::Initial, t0);
        let sent_at = deadline_after(t0, rung_period(0, &state.rtte, state.tick));
        let frames = state.expire_due(sent_at);
        let (seq, _) = searches(&frames[0]);
        let replied_at = deadline_after(sent_at, Duration::from_millis(100));

        state.take_found(1, Some(seq.wrapping_sub(1)), replied_at);
        assert_eq!(state.rtte.get(), MIN_ROUND_TRIP_ESTIMATE_SECS);

        state.take_found(2, Some(seq), replied_at);
        let error = 0.1 - MIN_ROUND_TRIP_ESTIMATE_SECS;
        let expected = MIN_ROUND_TRIP_ESTIMATE_SECS + error / 8.0 + 4.0 * (error / 4.0);
        assert!(
            (state.rtte.get() - expected).abs() < 1e-9,
            "{} s, not {expected} s",
            state.rtte.get()
        );
        assert!(rung_period(0, &state.rtte, state.tick) > Duration::from_millis(100));
    }

    /// Three slow replies push the round-trip estimate to the ring's tick, so
    /// new searches go to the ring; replies to the ring's searches time the
    /// round trip too (`searchTimer.cpp:323-361`), and once they come fast
    /// new searches start on the first early rung again.
    #[epics_macros_rs::epics_test]
    async fn ring_replies_bring_new_searches_back_to_the_first_rung() {
        let tick = MIN_NORMAL_TICK.get();
        let mut now = Instant::now();
        let mut state = SearchEngineState::with_attempts(
            std::sync::Arc::new(dashmap::DashMap::new()),
            tick,
            now,
        );
        let slow = Duration::from_secs(1);
        for cid in 1..=3 {
            schedule(&mut state, cid, SearchReason::Initial, now);
            let (sent_at, seq) = (0..1_000)
                .find_map(|_| {
                    let due = state.next_due()?;
                    let frames = state.expire_due(due);
                    let answerable = matches!(
                        state.pending[&cid].slot,
                        Slot::EarlyResp { rung, .. } if rung_period(rung, &state.rtte, state.tick) > slow
                    );
                    frames
                        .iter()
                        .map(|f| searches(f))
                        .find(|(_, cids)| answerable && cids.contains(&cid))
                        .map(|(seq, _)| (due, seq))
                })
                .expect("sent on a rung slower than the reply");
            now = deadline_after(sent_at, slow);
            state.take_found(cid, Some(seq), now);
        }
        assert!(
            rung_period(0, &state.rtte, state.tick) >= tick,
            "{} s",
            state.rtte.get()
        );

        let ns: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let mut transport =
            SearchTransport::name_servers_only(&[ns_entry(ns)]).expect("non-empty NS list");
        let (ns_tx, mut ns_rx) = mpsc::channel(4);
        let mut cid = 3;
        let mut fast_replies = 0;
        loop {
            cid += 1;
            schedule(&mut state, cid, SearchReason::Initial, now);
            if !matches!(state.pending[&cid].slot, Slot::Bucket(_)) {
                break;
            }
            assert!(
                fast_replies < 10,
                "{fast_replies} fast replies left the estimate at {} s",
                state.rtte.get()
            );
            now = deadline_after(now, tick);
            process_bucket(
                &mut state,
                now,
                &mut transport,
                std::slice::from_ref(&ns_tx),
            )
            .await;
            let (seq, cids) = searches(&ns_rx.try_recv().expect("the ring sent the search"));
            assert!(cids.contains(&cid));
            state.take_found(
                cid,
                Some(seq),
                deadline_after(now, Duration::from_millis(1)),
            );
            fast_replies += 1;
        }
        assert!(matches!(
            state.pending[&cid].slot,
            Slot::EarlyReq { rung: 0, .. }
        ));
        let due = state.next_due().expect("an early rung holds it");
        assert!(due < deadline_after(now, tick));
        assert!(
            state
                .expire_due(due)
                .iter()
                .any(|f| searches(f).1.contains(&cid))
        );
    }

    /// A ring search with this payload and escalation, due in `bucket`.
    #[cfg(ca_beacon_monitor)]
    fn ring_search(state: &mut SearchEngineState, cid: u32, bucket: usize, attempt: u32) {
        let bucket = state.ring.insert(cid, bucket);
        let mut p = PendingSearch::new(cid, format!("PV:{cid}").into(), Slot::Bucket(bucket));
        p.attempt = attempt;
        state.pending.insert(cid, p);
    }

    /// C `beaconAnomalyNotify` moves the channels of every timer above
    /// `beaconAnomalyTimerIndex`: a beacon anomaly moves the searches the
    /// ring holds, sent or not, to the eighth rung in the order the ring would
    /// send them, their escalation starting over. It leaves one on an early
    /// rung, a governed one, and one an earlier anomaly moved that nothing has
    /// sent since where they are.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_moves_the_ring_searches_to_the_eighth_rung_in_turn() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let now = step_until(&mut state, 1, |state, _| {
            matches!(state.pending[&1].slot, Slot::EarlyResp { rung: 3, .. })
        });
        let on_rung = state.pending[&1].slot;
        schedule(&mut state, 3, SearchReason::Refused, now);
        state.current_bucket = 3;
        for (cid, bucket, attempt) in [(5, 2, 2), (4, 6, 0), (2, 5, 4), (6, 3, 1), (7, 4, 0)] {
            ring_search(&mut state, cid, bucket, attempt);
        }
        state.pending.get_mut(&7).unwrap().moved_unsent = true;

        handle_request(&mut state, SearchRequest::BeaconAnomaly, now);

        assert_eq!(state.pending[&7].slot, Slot::Bucket(4));
        assert_eq!(state.pending[&1].slot, on_rung);
        assert_eq!(state.rungs[3].search_attempts, 1);
        assert_eq!(state.pending[&3].slot, Slot::Governed);
        let rung: Vec<u32> = state.rungs[BEACON_ANOMALY_RUNG]
            .req
            .values()
            .copied()
            .collect();
        assert_eq!(rung, [6, 2, 4, 5]);
        for cid in rung {
            assert!(
                matches!(
                    state.pending[&cid].slot,
                    Slot::EarlyReq {
                        rung: BEACON_ANOMALY_RUNG,
                        ..
                    }
                ),
                "{cid}: {:?}",
                state.pending[&cid].slot
            );
            assert_eq!(state.pending[&cid].attempt, 0, "{cid}");
        }
        assert_eq!(
            state
                .ring
                .buckets()
                .iter()
                .map(BTreeSet::len)
                .sum::<usize>(),
            1
        );
    }

    /// An IOC with five thousand PVs is down for ten minutes, long enough
    /// for the ring to hold every search, and its first beacon raises an
    /// anomaly. The eighth rung takes the ring's searches and, its rounds
    /// answered, doubles its datagrams each round trip, so all are answered
    /// by its next expiry, but the round it had out before the IOC returned,
    /// which climbs to the ring and is answered at the ring's next tick
    /// (libca: its ninth timer, 16.384 s on).
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn every_search_is_answered_within_a_tick_of_an_ioc_reboot() {
        const N: u32 = 5_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            handle_request(
                &mut state,
                SearchRequest::Schedule {
                    cid,
                    pv_name: facility_pv(cid).into(),
                    reason: SearchReason::Reconnect,
                },
                t0,
            );
        }
        let up = deadline_after(t0, Duration::from_secs(607));
        let answered = answered_after(&mut state, t0, up, Duration::from_millis(1)).await;
        let bound = rung_period(BEACON_ANOMALY_RUNG, &state.rtte, state.tick) + state.tick;
        let last = answered.iter().max().copied();
        assert!(
            answered.len() == N as usize && last < Some(bound),
            "{} of {N} answered, the last {last:?} after the IOC returned, past {bound:?}",
            answered.len()
        );
    }

    /// An IOC crash-looping under procServ raises a beacon anomaly every
    /// 30 s over five thousand ring searches nothing answers. The eighth
    /// rung, after a round it held them through goes unanswered, hands most
    /// back to the ring in the order the ring would have sent them, so none
    /// waits past the max search period.
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn recurring_beacon_anomalies_leave_no_ring_search_unsent() {
        const N: u32 = 5_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 10);
        }
        let max_search_period = state.tick * N_SEARCH_BUCKETS as u32;
        let end = deadline_after(t0, max_search_period * 3);
        let mut run = Run::new(&state, t0);
        let mut anomaly = deadline_after(t0, Duration::from_secs(5));
        let mut last: HashMap<u32, Instant> = (0..N).map(|cid| (cid, t0)).collect();
        let mut worst = Duration::ZERO;
        while run.clock < end {
            if anomaly <= run.next_at(&state) {
                state.beacon_anomaly(anomaly);
                anomaly = deadline_after(anomaly, Duration::from_secs(30));
                continue;
            }
            for cid in run.step(&mut state).await {
                let before = last.insert(cid, run.clock).expect("a ring search");
                worst = worst.max(run.clock - before);
            }
        }
        worst = last.values().map(|&at| end - at).fold(worst, Duration::max);
        assert!(
            worst <= max_search_period,
            "a search waited {worst:?} between searches, past {max_search_period:?}"
        );
    }

    /// After a beacon anomaly over two thousand unresolved searches, a channel
    /// created next is searched at once: the anomaly leaves the first rung,
    /// which sends one datagram an expiry once a search goes unanswered, to
    /// new channels.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_new_channel_is_searched_ahead_of_a_beacon_anomaly() {
        const N: u32 = 2_000;
        let now = Instant::now();
        let mut state = engine(now);
        for cid in 0..N {
            ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 10);
        }
        state.beacon_anomaly(now);
        schedule(&mut state, N, SearchReason::Initial, now);

        assert_eq!(state.next_due(), Some(now));
        let sent: Vec<u32> = state
            .expire_due(now)
            .iter()
            .flat_map(|f| searches(f).1)
            .collect();
        assert!(
            sent.contains(&N),
            "{} searches went out, the new channel not among them",
            sent.len()
        );
    }

    /// At the 60 s max search period the eighth rung is above the tick, so a
    /// beacon anomaly's ring searches enter the ring again, through
    /// `enter_ring`: within the window, no bucket past the cap, their
    /// escalation starting over.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_above_the_early_rungs_spreads_the_ring_searches() {
        const N: u32 = 3_000;
        let t0 = Instant::now();
        let mut state = SearchEngineState::with_attempts(
            std::sync::Arc::new(dashmap::DashMap::new()),
            MIN_NORMAL_TICK.get(),
            t0,
        );
        assert!(state.rungs.len() <= BEACON_ANOMALY_RUNG);
        let far = (state.current_bucket + 20) % N_SEARCH_BUCKETS;
        for cid in 0..N {
            ring_search(&mut state, cid, far, 20);
        }
        state.beacon_anomaly(t0);

        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        for cid in 0..N {
            let p = &state.pending[&cid];
            let Slot::Bucket(b) = p.slot else {
                panic!("search {cid} left the ring for {:?}", p.slot);
            };
            let ahead = (b + N_SEARCH_BUCKETS - state.current_bucket) % N_SEARCH_BUCKETS;
            assert!(
                ahead < RING_SPILL_WINDOW,
                "search {cid} {ahead} ticks ahead"
            );
            assert_eq!(p.attempt, 0);
        }
        assert!(state.ring.buckets().iter().all(|b| b.len() <= cap));
    }

    /// A beacon anomaly takes every search out of a ring at the cap; a scan
    /// of the bucket per search moved does not finish within the budget.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_over_a_full_ring_is_not_quadratic() {
        const N: u32 = 300_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            let bucket = state.ring.insert(cid, 5);
            state.pending.insert(
                cid,
                PendingSearch {
                    cid,
                    pv_name: "PV".into(),
                    search_payload: Vec::new(),
                    slot: Slot::Bucket(bucket),
                    attempt: 4,
                    last_attempt: None,
                    moved_unsent: false,
                },
            );
        }
        let (done_tx, done) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            state.beacon_anomaly(t0);
            let in_ring: usize = state.ring.buckets().iter().map(BTreeSet::len).sum();
            let _ = done_tx.send(in_ring);
        });
        assert_eq!(done.recv_timeout(fact_budget::FACT_BUDGET), Ok(0));
    }

    /// One server's beacon ramp raises an anomaly every few seconds. With ten
    /// thousand new searches and five thousand the ring has sent, nothing
    /// answering, the resends stay paced by frames-per-try: no second sees
    /// more datagrams than each early rung's expiries in it, one apiece.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn repeated_beacon_anomalies_stay_paced_by_frames_per_try() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..10_000 {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        for cid in 10_000..15_000 {
            ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 3);
        }
        let mut moved = 0;
        let anomalies = [5.5, 6.1, 6.8, 8.0, 10.6, 15.7]
            .map(|s| deadline_after(t0, Duration::from_secs_f64(s)));
        let end = deadline_after(t0, Duration::from_secs(21));
        let mut sends: Vec<(Instant, usize)> = Vec::new();
        let mut next_anomaly = anomalies.iter().peekable();
        loop {
            let due = state
                .next_due()
                .expect("unanswered searches stay on a rung");
            if let Some(&&at) = next_anomaly.peek()
                && at <= due
            {
                let waiting = state.rungs[BEACON_ANOMALY_RUNG].req.len();
                state.beacon_anomaly(at);
                moved += state.rungs[BEACON_ANOMALY_RUNG].req.len() - waiting;
                next_anomaly.next();
                continue;
            }
            if due >= end {
                break;
            }
            sends.push((due, state.expire_due(due).len()));
        }
        assert!(next_anomaly.peek().is_none());
        assert!(moved >= 5_000, "the anomalies moved {moved} searches");
        let bound: usize = (0..state.rungs.len())
            .map(|i| {
                (Duration::from_secs(1).as_secs_f64()
                    / rung_period(i, &state.rtte, state.tick).as_secs_f64())
                .ceil() as usize
            })
            .sum();
        for &(from, _) in &sends {
            let in_second: usize = sends
                .iter()
                .filter(|&&(at, _)| at >= from && at < deadline_after(from, Duration::from_secs(1)))
                .map(|&(_, n)| n)
                .sum();
            assert!(
                in_second <= bound,
                "{in_second} datagrams in the second from {:?}, past {bound}",
                from - t0
            );
        }
    }

    /// `SearchRequest::RemoveAddress` must drop an entry that
    /// `AddAddress` previously appended — this is the path a discovery
    /// backend's `DiscoveryEvent::Removed` feeds. A removal for an
    /// address not in the list is a silent no-op.
    ///
    /// Async because the destination list now lives inside `UdpTransport`,
    /// whose construction binds the SEARCH socket — the point of the sum type
    /// is that there is no way to hold UDP destinations without the socket
    /// that would transmit to them. Runs on both backends, which is what makes
    /// it the mutation-path coverage for the exec backend's pumped socket too.
    #[cfg(feature = "client")]
    #[epics_macros_rs::epics_test]
    async fn add_then_remove_address_round_trip() {
        let mut state = SearchEngineState::new();
        let mut transport = SearchTransport::bind_udp(Vec::new()).expect("bind UDP transport");
        let a: SocketAddr = "10.0.0.7:5064".parse().unwrap();
        let b: SocketAddr = "10.0.0.8:5064".parse().unwrap();

        handle_request_or_addr(&mut state, &mut transport, SearchRequest::AddAddress(a));
        handle_request_or_addr(&mut state, &mut transport, SearchRequest::AddAddress(b));
        assert_eq!(transport.addr_list().len(), 2);

        handle_request_or_addr(&mut state, &mut transport, SearchRequest::RemoveAddress(a));
        assert_eq!(transport.addr_list().len(), 1);
        assert!(transport.addr_list().iter().all(|e| e.sock == b));

        // Removing an address not present is a no-op, not a panic.
        handle_request_or_addr(&mut state, &mut transport, SearchRequest::RemoveAddress(a));
        assert_eq!(transport.addr_list().len(), 1);
    }

    /// The same three requests on a [`SearchTransport::NameServersOnly`]
    /// engine have nowhere to go: an `EPICS_CA_ADDR_LIST` entry is a UDP
    /// SEARCH destination, and that variant binds no UDP socket. They must
    /// be dropped (with a debug line) rather than accumulating in a list
    /// nothing will ever transmit to.
    #[test]
    fn name_servers_only_drops_address_list_mutations() {
        let mut state = SearchEngineState::new();
        let ns: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        let mut transport =
            SearchTransport::name_servers_only(&[ns_entry(ns)]).expect("non-empty NS list");
        let a: SocketAddr = "10.0.0.7:5064".parse().unwrap();

        handle_request_or_addr(&mut state, &mut transport, SearchRequest::AddAddress(a));
        handle_request_or_addr(
            &mut state,
            &mut transport,
            SearchRequest::SetAddressList(vec![a]),
        );
        #[cfg(feature = "client")]
        handle_request_or_addr(&mut state, &mut transport, SearchRequest::RemoveAddress(a));
        assert_eq!(
            transport.udp_dest_count(),
            0,
            "NameServersOnly must hold no UDP SEARCH destinations"
        );
        assert!(
            matches!(transport, SearchTransport::NameServersOnly),
            "an address-list mutation must not promote the transport to Udp"
        );
    }

    /// A name-servers-only engine with an empty `EPICS_CA_NAME_SERVERS` can
    /// reach nothing at all — no UDP socket and no TCP circuit. Refuse it at
    /// construction rather than spawning a task that resolves nothing
    /// forever.
    #[test]
    fn name_servers_only_refuses_empty_name_server_list() {
        let err = SearchTransport::name_servers_only(&[])
            .err()
            .expect("empty name-server list must be refused");
        assert!(
            err.to_string().contains("EPICS_CA_NAME_SERVERS"),
            "the refusal must name the parameter the operator has to set; got {err}"
        );
    }

    #[test]
    fn connect_success_clears_pending_and_penalty() {
        let mut state = SearchEngineState::new();
        let server: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        schedule_initial(&mut state, 1, "PV:1");
        state.penalty.insert(
            server,
            PenaltyEntry {
                until: epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_secs(60)),
            },
        );
        handle_request(
            &mut state,
            SearchRequest::ConnectResult {
                cid: 1,
                success: true,
                server_addr: server,
            },
            Instant::now(),
        );
        assert!(state.pending.is_empty());
        assert!(!state.penalty.contains_key(&server));
    }

    #[test]
    fn connect_failure_inserts_penalty() {
        let mut state = SearchEngineState::new();
        let server: SocketAddr = "127.0.0.1:5064".parse().unwrap();
        schedule_initial(&mut state, 1, "PV:1");
        handle_request(
            &mut state,
            SearchRequest::ConnectResult {
                cid: 1,
                success: false,
                server_addr: server,
            },
            Instant::now(),
        );
        // Pending entry stays — channel still searching for another server.
        assert!(state.pending.contains_key(&1));
        assert!(state.penalty.contains_key(&server));
    }

    #[test]
    fn n_search_buckets_is_30() {
        // Sanity: pvxs uses 30, our bucket vector must match.
        let state = SearchEngineState::new();
        assert_eq!(state.ring.buckets().len(), N_SEARCH_BUCKETS);
        assert_eq!(N_SEARCH_BUCKETS, 30);
    }

    /// Ten thousand new channels while the round-trip estimate holds every
    /// early rung at the tick all enter the ring at once. No tick searches
    /// more of them for the first time than the cap, and each is searched
    /// within the window; the next tick's bucket alone would take them all,
    /// a burst of 239 datagrams per destination.
    #[epics_macros_rs::epics_test]
    async fn searches_entering_the_ring_together_are_spread_over_the_window() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.rtte.update(MAX_ROUND_TRIP_ESTIMATE_SECS);
        assert!(rung_period(0, &state.rtte, state.tick) >= state.tick);
        for cid in 0..N {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        assert!(state.rungs.iter().all(EarlyRung::is_idle));

        let mut ring = TestRing::new();
        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        let mut unsearched: std::collections::HashSet<u32> = (0..N).collect();
        let mut now = t0;
        for tick in 1..=RING_SPILL_WINDOW {
            now = deadline_after(now, state.tick);
            let first = ring
                .tick(&mut state, now)
                .await
                .into_iter()
                .filter(|cid| unsearched.remove(cid))
                .count();
            assert!(
                first <= cap,
                "tick {tick} searched {first} first, past {cap}"
            );
        }
        assert!(
            unsearched.is_empty(),
            "{} not searched within the window",
            unsearched.len()
        );
    }

    /// Ten thousand searches entering the ring together then escalate in
    /// step, and cohorts admitted a tick apart re-arm into the same buckets:
    /// with no re-arm spilled past a full bucket, the busiest tick of the
    /// first four periods would search more than four times the cap. None
    /// searches more than the cap.
    #[epics_macros_rs::epics_test]
    async fn the_busiest_tick_after_a_large_batch_stays_at_the_cap() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.rtte.update(MAX_ROUND_TRIP_ESTIMATE_SECS);
        for cid in 0..N {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        assert!(state.rungs.iter().all(EarlyRung::is_idle));

        let mut ring = TestRing::new();
        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        let mut now = t0;
        let mut busiest = (0, 0);
        for tick in 1..=4 * N_SEARCH_BUCKETS {
            now = deadline_after(now, state.tick);
            let searched = ring.tick(&mut state, now).await.len();
            busiest = busiest.max((searched, tick));
        }
        assert!(
            busiest.0 <= cap,
            "tick {} searched {}, past {cap}",
            busiest.1,
            busiest.0
        );
    }

    /// A refused channel sits in no list, whatever re-schedules it, until
    /// the governor's tick puts it on the first early rung as a new search.
    #[test]
    fn a_refused_channel_waits_for_the_governor() {
        let mut state = SearchEngineState::new();
        for reason in [
            SearchReason::Refused,
            SearchReason::Reconnect,
            SearchReason::Initial,
        ] {
            handle_request(
                &mut state,
                SearchRequest::Schedule {
                    cid: 3,
                    pv_name: "PV:3".into(),
                    reason,
                },
                Instant::now(),
            );
            assert_eq!(state.pending[&3].slot, Slot::Governed, "{reason:?}");
            assert!(
                state.ring.buckets().iter().all(BTreeSet::is_empty),
                "{reason:?}"
            );
            assert!(state.rungs.iter().all(EarlyRung::is_idle), "{reason:?}");
        }
        release_governed(&mut state, Instant::now());
        let slot = state.pending[&3].slot;
        assert!(matches!(slot, Slot::EarlyReq { rung: 0, .. }), "{slot:?}");
        assert_eq!(state.rungs[0].req.values().collect::<Vec<_>>(), [&3]);
        release_governed(&mut state, Instant::now());
        assert_eq!(state.pending[&3].slot, slot);
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    /// pvxs `tickSearch` line 1193-1196 escalates the retry bucket
    /// by `nSearch+1` after each transmit. Pattern: 1, 2, 3, ...,
    /// capping at `N_SEARCH_BUCKETS` (where the cap means "full
    /// ring", which lands back on the same bucket → 30 s
    /// steady-state retry cadence).
    #[test]
    fn cascade_next_implements_pvxs_nsearch_escalation() {
        let no_imbalance = |_| 0usize;
        let current = 7;

        assert_eq!(
            cascade_smoothed_next(current, 1, no_imbalance),
            (current + 1) % N_SEARCH_BUCKETS,
        );
        assert_eq!(
            cascade_smoothed_next(current, 2, no_imbalance),
            (current + 2) % N_SEARCH_BUCKETS,
        );
        assert_eq!(
            cascade_smoothed_next(current, 10, no_imbalance),
            (current + 10) % N_SEARCH_BUCKETS,
        );
        assert_eq!(
            cascade_smoothed_next(current, N_SEARCH_BUCKETS as u32, no_imbalance),
            current,
            "attempt at cap wraps to current (full-ring steady state)",
        );
        assert_eq!(
            cascade_smoothed_next(current, 1_000_000, no_imbalance),
            current,
            "attempt > cap stays clamped",
        );
    }

    /// pvxs `client.cpp:1199-1206` smoothing: when the chosen
    /// `next` bucket is overloaded versus `next+1` by 100+ entries,
    /// defer to `next+1`. Crosses two ticks instead of one.
    #[test]
    fn cascade_smoothing_defers_when_next_is_overloaded() {
        let current = 5;
        let attempt = 1; // → next=6, nextnext=7

        let overloaded = |idx: usize| if idx == 6 { 200 } else { 0 };
        assert_eq!(
            cascade_smoothed_next(current, attempt, overloaded),
            7,
            "delta > 100 must defer"
        );

        let below = |idx: usize| if idx == 6 { 90 } else { 0 };
        assert_eq!(
            cascade_smoothed_next(current, attempt, below),
            6,
            "delta < 100 stays in next"
        );

        let balanced = |idx: usize| if idx == 6 || idx == 7 { 200 } else { 0 };
        assert_eq!(cascade_smoothed_next(current, attempt, balanced), 6);

        let reverse = |idx: usize| if idx == 7 { 200 } else { 0 };
        assert_eq!(
            cascade_smoothed_next(current, attempt, reverse),
            6,
            "smoothing only defers forward, never backward"
        );
    }

    /// Smoothing boundary cases — pvxs's threshold is strictly
    /// `delta > 100`. Catches the easy-to-introduce off-by-one
    /// (`>= 100`).
    #[test]
    fn cascade_smoothing_boundary_at_delta_100() {
        let current = 5;
        let attempt = 1;
        let exactly_100 = |idx: usize| if idx == 6 { 100 } else { 0 };
        assert_eq!(
            cascade_smoothed_next(current, attempt, exactly_100),
            6,
            "delta == 100 must NOT trigger"
        );
        let just_over_100 = |idx: usize| if idx == 6 { 101 } else { 0 };
        assert_eq!(
            cascade_smoothed_next(current, attempt, just_over_100),
            7,
            "delta == 101 must trigger"
        );
    }

    /// Issue #372 mass-channel scenario, single-tick view: simulate
    /// the rearm half of one `process_bucket` call against a
    /// 5000-channel reconnect storm and verify the inline-push
    /// `cascade_smoothed_next` placement at least bisects the load
    /// instead of piling every channel into a single bucket.
    ///
    /// pvxs's smoothing rule (`client.cpp:1199-1206`) defers ONLY by
    /// one bucket (`next` → `nextnext`) when the chosen bucket
    /// exceeds `nextnext + 100`, so within one tick a flat-attempt
    /// reconnect storm can land in at most two buckets. The
    /// follow-on test
    /// `mass_5000_multi_tick_distribution_covers_full_ring`
    /// pins the ring-wide spread that emerges across multiple ticks.
    #[test]
    fn mass_5000_reconnect_spreads_at_least_two_buckets() {
        const N_CHANNELS: usize = 5000;
        let current = 0;
        let attempt = 1; // Reconnect → first retry uses attempt=1

        let mut buckets = vec![0usize; N_SEARCH_BUCKETS];
        for _sid in 0..N_CHANNELS {
            let bucket_sizes = |idx: usize| buckets[idx];
            let next = cascade_smoothed_next(current, attempt, bucket_sizes);
            buckets[next] += 1;
        }

        let total: usize = buckets.iter().sum();
        assert_eq!(
            total, N_CHANNELS,
            "every channel must be placed exactly once"
        );

        let nonempty = buckets.iter().filter(|&&n| n > 0).count();
        assert!(
            nonempty >= 2,
            "smoothing must split the load across ≥2 buckets; got {} non-empty: {buckets:?}",
            nonempty
        );

        // No single bucket may carry more than 60% of the total —
        // a regressed smoothing threshold would let bucket 1 take
        // all 5000 entries.
        let max_load = *buckets.iter().max().unwrap();
        let cap = (N_CHANNELS * 60) / 100;
        assert!(
            max_load <= cap,
            "no single bucket may carry > {cap} entries (60% of {N_CHANNELS}); \
             got max {max_load} in {buckets:?}"
        );
    }

    /// Issue #372 multi-tick scenario: simulate `process_bucket`
    /// running for `2 * N_SEARCH_BUCKETS` ticks against an initial
    /// bulk reconnect of 5000 channels, advancing `current_bucket`
    /// each tick and rearming sids via the inline-push smoothing.
    /// Verify that across the full ring rotation the load distributes
    /// across the majority of buckets and no bucket dominates more
    /// than a fraction of the total — proving the per-tick send rate
    /// stays bounded under sustained mass-channel load.
    #[test]
    fn mass_5000_multi_tick_distribution_covers_full_ring() {
        const N_CHANNELS: usize = 5000;
        const TICKS: usize = 2 * N_SEARCH_BUCKETS;

        // Initial state: all sids placed in bucket 0 with attempt=0
        // (mirrors a fresh Reconnect storm at process_bucket entry).
        let mut buckets: Vec<Vec<u32>> = (0..N_SEARCH_BUCKETS).map(|_| Vec::new()).collect();
        buckets[0] = (0..N_CHANNELS as u32).collect();
        let mut attempts = vec![0u32; N_CHANNELS];

        // Track maximum bucket load observed at the moment of
        // processing — that is the per-tick send rate ceiling.
        let mut max_per_tick = 0usize;
        let mut buckets_visited = [false; N_SEARCH_BUCKETS];

        let mut current = 0;
        for _ in 0..TICKS {
            buckets_visited[current] = true;
            let processing = std::mem::take(&mut buckets[current]);
            max_per_tick = max_per_tick.max(processing.len());

            // Rearm each sid via inline-push smoothing.
            for sid in processing {
                attempts[sid as usize] = attempts[sid as usize].saturating_add(1);
                let attempt = attempts[sid as usize];
                let bucket_sizes = |idx: usize| buckets[idx].len();
                let next = cascade_smoothed_next(current, attempt, bucket_sizes);
                buckets[next].push(sid);
            }

            current = (current + 1) % N_SEARCH_BUCKETS;
        }

        // Across one full ring + extra slack, every bucket should
        // have been visited as `current` rotates.
        let visited_count = buckets_visited.iter().filter(|&&v| v).count();
        assert_eq!(
            visited_count, N_SEARCH_BUCKETS,
            "current_bucket must rotate through every slot in {TICKS} ticks; got {visited_count}"
        );

        // The first tick processes the entire 5000-bulk; subsequent
        // ticks see the smoothed redistribution. Cap is the initial
        // bulk size — anything over that means the smoothing
        // accumulated load *back* into a single bucket faster than
        // the ring could drain it (regression).
        assert!(
            max_per_tick <= N_CHANNELS,
            "per-tick processing load must not exceed initial burst {N_CHANNELS}; got {max_per_tick}"
        );

        // Conservation: every sid still accounted for somewhere.
        let still_pending: usize = buckets.iter().map(|b| b.len()).sum();
        assert_eq!(
            still_pending, N_CHANNELS,
            "sids must not be lost across {TICKS} ticks; got {still_pending} pending of {N_CHANNELS}"
        );
    }

    /// End-to-end Reconnect test. Boots `run_engine` with a sniffer
    /// socket as the only addr_list destination, submits a
    /// `Schedule { Reconnect }`, and asserts that a SEARCH packet for
    /// the right cid lands on the sniffer at the first early rung's
    /// expiry (32 ms), not at a ring tick.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn reconnect_search_is_sent_by_the_first_early_rung() {
        use std::net::Ipv4Addr;

        // Sniffer on loopback ephemeral. Used as the engine's
        // ONLY addr_list destination.
        // The sniffer stands in for a CA server, so it reads the datagrams the
        // engine sent rather than going through the engine's own transport:
        // `AsyncUdpV4` directly, which is why these two tests stay
        // `tokio_backend`.
        use epics_base_rs::net::AsyncUdpV4;
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer local_addr");

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let transport = SearchTransport::bind_udp(vec![crate::client::AddrEntry::new(
            sniffer_addr,
            None,
            sniffer_addr.port(),
        )])
        .expect("bind the engine's UDP socket");
        let engine_handle = tokio::spawn(run_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            transport,
            NameServers {
                entries: Vec::new(),
                conn_tmo: crate::client::transport::TEST_CONN_TMO,
            },
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            MIN_NORMAL_TICK,
        ));

        // Schedule a Reconnect for cid=42. Engine places it on the
        // first early rung, whose next expiry sends it.
        let cid = 42u32;
        let pv = "TEST:CA:RECONNECT:PV";
        let started = std::time::Instant::now();
        req_tx
            .send(SearchRequest::Schedule {
                cid,
                pv_name: pv.into(),
                reason: SearchReason::Reconnect,
            })
            .expect("schedule send");

        let mut buf = vec![0u8; 4096];
        let recv_result = tokio::time::timeout(Duration::from_secs(5), async {
            loop {
                let (n, _from) = sniffer.recv_from(&mut buf).await?;
                if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    return Ok::<usize, std::io::Error>(n);
                }
            }
        })
        .await;

        let elapsed = started.elapsed();
        engine_handle.abort();

        let n = recv_result
            .expect("Reconnect SEARCH must arrive within 5 s")
            .expect("recv_from must not error");
        assert!(
            n > 0,
            "received an empty datagram — Reconnect SEARCH path is broken"
        );
        // The first rung expires 32 ms after the engine starts; a
        // ring tick would be 2 s at the pinned 60 s period.
        assert!(
            elapsed < Duration::from_secs(1),
            "Reconnect should be sent by the first early rung (32 ms); \
             took {elapsed:?}"
        );
    }

    /// End-to-end retry schedule of a search nothing answers, at the
    /// live scheduler level — unit tests cover the early rungs and
    /// `cascade_smoothed_next` in isolation, but only this test catches
    /// a drift between them and the live expiry and tick loops.
    ///
    /// With the engine at C's 60 s lower bound for
    /// `EPICS_CA_MAX_SEARCH_PERIOD` the ring's tick is 60/30 = 2 s, so
    /// the six early rungs of 32 ms to 1.024 s each send the search
    /// once, the first retry 96 ms after the first search; the search
    /// then hands over to the ring, whose pvxs `nSearch+1` escalation
    /// resends it ~2 s and then ~4 s apart.
    ///
    /// Slack: ±1 s per ring gap to absorb scheduler / mio jitter on
    /// loaded CI. Total runtime ~11 s.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_lost_first_search_is_retried_within_a_second_then_by_the_ring() {
        use std::net::Ipv4Addr;

        // The sniffer stands in for a CA server, so it reads the datagrams the
        // engine sent rather than going through the engine's own transport:
        // `AsyncUdpV4` directly, which is why these two tests stay
        // `tokio_backend`.
        use epics_base_rs::net::AsyncUdpV4;
        let sniffer = AsyncUdpV4::bind_single(
            Ipv4Addr::LOCALHOST,
            0,
            epics_base_rs::net::PortUse::Exclusive,
            false,
        )
        .expect("bind sniffer");
        let sniffer_addr = sniffer
            .local_addrs()
            .first()
            .copied()
            .expect("sniffer addr");

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let transport = SearchTransport::bind_udp(vec![crate::client::AddrEntry::new(
            sniffer_addr,
            None,
            sniffer_addr.port(),
        )])
        .expect("bind the engine's UDP socket");
        let engine_handle = tokio::spawn(run_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            transport,
            NameServers {
                entries: Vec::new(),
                conn_tmo: crate::client::transport::TEST_CONN_TMO,
            },
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            MIN_NORMAL_TICK,
        ));

        let cid = 77u32;
        let pv = "ESCALATION:CA";
        let started = std::time::Instant::now();
        req_tx
            .send(SearchRequest::Schedule {
                cid,
                pv_name: pv.into(),
                reason: SearchReason::Initial,
            })
            .expect("schedule");

        let early = early_rung_count(MIN_NORMAL_TICK.get());
        assert_eq!(early, 6);
        let mut buf = vec![0u8; 4096];
        let mut packet_times = Vec::new();
        for i in 0..early + 3 {
            let t = tokio::time::timeout(Duration::from_secs(12), async {
                loop {
                    let (n, _) = sniffer.recv_from(&mut buf).await.expect("recv");
                    if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                        return started.elapsed();
                    }
                }
            })
            .await
            .unwrap_or_else(|_| panic!("SEARCH #{} did not arrive within 12 s", i + 1));
            packet_times.push(t);
        }

        engine_handle.abort();

        assert!(
            packet_times[1] < Duration::from_secs(1),
            "the first search and its first retry should both go within \
             a second of Schedule; sent at {packet_times:?}"
        );
        let handed_over = packet_times[early].saturating_sub(packet_times[early - 1]);
        assert!(
            handed_over >= Duration::from_millis(1024)
                && handed_over <= Duration::from_millis(1024 + 2000 + 1000),
            "the ring should send the search the top early rung left \
             unanswered at its next tick; it came {handed_over:?} after the \
             top rung's; sent at {packet_times:?}"
        );
        let gap_12 = packet_times[early + 1].saturating_sub(packet_times[early]);
        let gap_23 = packet_times[early + 2].saturating_sub(packet_times[early + 1]);
        assert!(
            (1500..=3000).contains(&(gap_12.as_millis() as u64)),
            "gap #1→#2 should be ~2 s (nSearch=1, one 2 s cycle); \
             got {gap_12:?}. Production retry escalation may have regressed."
        );
        assert!(
            (3000..=5400).contains(&(gap_23.as_millis() as u64)),
            "gap #2→#3 should be ~4 s (nSearch=2, two 2 s cycles); \
             got {gap_23:?}. Production retry escalation may have regressed."
        );
    }

    /// The client must resolve a PV with `EPICS_CA_ADDR_LIST` empty and
    /// `EPICS_CA_AUTO_ADDR_LIST=NO`, reaching the server **only** through
    /// `EPICS_CA_NAME_SERVERS`, having bound **no UDP socket at all**. That is
    /// C's documented TCP-only name resolution mode
    /// (`modules/ca/src/client/CAref.html:515-520`, §4.1) and we had no test
    /// for it.
    ///
    /// The "no UDP socket" half is asserted twice, deliberately:
    ///
    /// * **structurally** — [`SearchTransport::NameServersOnly`] is a variant
    ///   with no fields, so there is no socket for the engine to hold and no
    ///   `select!` arm that could read one. That is the property the sum type
    ///   exists to provide; an `Option<AsyncUdpV4>` would leave "bound" and
    ///   "armed" free to disagree (§4.3).
    /// * **at runtime** — [`SearchTransport::bound_udp_addrs`] reads back every
    ///   address the transport actually bound, and it must be empty. A future
    ///   change that gives `NameServersOnly` a socket fails here even if it
    ///   still type-checks.
    ///
    /// The runtime half is guarded against being a tautology: the same
    /// environment is first pushed through the real
    /// `parse_addr_list_with_hostnames` and then through
    /// `SearchTransport::bind_udp`, which **does** bind — so an empty list
    /// below is a property of the variant, not of the test's configuration.
    ///
    /// The resolution half is what proves the degradation is not merely inert:
    /// a SEARCH still goes out (over TCP) and the reply still resolves the cid.
    ///
    /// Gated off under `exec_backend`: the resolution half dials the TCP name
    /// server through `run_nameserver_connection`, which is spawned on the
    /// exec backend's callback band (`runtime::task::spawn`) — a band worker
    /// with no tokio I/O reactor, so `TcpStream::connect` panics there. Making
    /// that path drive real sockets under the exec backend is Stage C2 (the
    /// blocking byte source) / C3 (the spawn seam), not this stage. The
    /// structural half of the claim — that `NameServersOnly` can hold no UDP
    /// socket — is a property of the type and is additionally covered by
    /// `name_servers_only_drops_address_list_mutations`, which runs in both
    /// configurations. epics-base#488 for `EPICS_CA_NAME_SERVERS`: the dial
    /// must use the entry's *current* DNS resolution, not the one cached at
    /// startup. The entry's cached sock points at TEST-NET-1 (unroutable), the
    /// hostname still names this host — only a redial that re-resolves can
    /// reach the listener. Pre-fix, the circuit redialled the cached
    /// `SocketAddr` forever and this accept times out.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn a_nameserver_dial_uses_the_fresh_dns_resolution() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("listener bind");
        let port = listener.local_addr().expect("listener addr").port();
        let stale = crate::client::AddrEntry::new(
            SocketAddr::from(([192, 0, 2, 1], port)),
            Some("localhost".into()),
            port,
        );
        let (_out_tx, out_rx) = mpsc::channel::<Vec<u8>>(8);
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let circuit = tokio::spawn(run_nameserver_connection(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            stale,
            out_rx,
            resp_tx,
            crate::client::transport::TEST_CONN_TMO,
        ));
        let accepted =
            tokio::time::timeout(std::time::Duration::from_secs(10), listener.accept()).await;
        circuit.abort();
        assert!(
            accepted.is_ok(),
            "the name-server circuit dialled the stale startup resolution \
             instead of re-resolving the hostname"
        );
    }

    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn stage_c1_name_servers_only_resolves_without_binding_udp() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        // C's documented UDP-free configuration.
        if own_process::rerun_with_env(&[
            ("EPICS_CA_ADDR_LIST", ""),
            ("EPICS_CA_AUTO_ADDR_LIST", "NO"),
        ]) {
            return;
        }

        let addr_list =
            super::super::parse_addr_list_with_hostnames().expect("parse EPICS_CA_ADDR_LIST");
        assert!(
            addr_list.is_empty(),
            "precondition: an empty EPICS_CA_ADDR_LIST with AUTO_ADDR_LIST=NO \
             must yield no UDP SEARCH destination; got {addr_list:?}"
        );

        // Control, and the reason the assertion below is not a tautology: the
        // UDP transport built from this very configuration DOES bind sockets.
        let udp = SearchTransport::bind_udp(addr_list).expect("bind_udp must succeed on the host");
        assert!(
            !udp.bound_udp_addrs().is_empty(),
            "control: the UDP transport must bind at least one per-NIC SEARCH \
             socket, otherwise the NameServersOnly assertion proves nothing"
        );
        drop(udp);

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");

        assert!(
            SearchTransport::name_servers_only(&[ns_entry(ns_addr)])
                .expect("non-empty name-server list")
                .bound_udp_addrs()
                .is_empty(),
            "NameServersOnly must bind no UDP socket"
        );

        // The server the mock name server will name in its SEARCH reply. A
        // literal address (not the reply's source) so the assertion can tell
        // "resolved through the name server" from "defaulted to the peer".
        let server_addr: SocketAddr = "10.0.0.9:5064".parse().unwrap();
        let cid = 4242u32;
        let pv = "TEST:CA:NSONLY:PV";

        let ns_handle = tokio::spawn(async move {
            let (mut stream, _peer) = ns_listener.accept().await.expect("mock NS: accept");
            let mut buf = vec![0u8; 8192];
            let mut seen: Vec<u8> = Vec::new();
            loop {
                let n = match stream.read(&mut buf).await {
                    Ok(0) | Err(_) => return,
                    Ok(n) => n,
                };
                seen.extend_from_slice(&buf[..n]);
                // The client sends VERSION + CLIENT_NAME + HOST_NAME first,
                // then the SEARCH frames; answer as soon as the PV name shows
                // up anywhere in the stream.
                if seen.windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    let _ = stream.write_all(&search_reply(cid, server_addr)).await;
                    let _ = stream.flush().await;
                    return;
                }
            }
        });

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            vec![ns_entry(ns_addr)],
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            crate::client::transport::TEST_CONN_TMO,
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let engine_handle = tokio::spawn(engine);

        req_tx
            .send(SearchRequest::Schedule {
                cid,
                pv_name: pv.into(),
                reason: SearchReason::Initial,
            })
            .expect("schedule send");

        let resolved = tokio::time::timeout(Duration::from_secs(10), resp_rx.recv()).await;

        engine_handle.abort();
        ns_handle.abort();

        match resolved.expect("resolution must complete within 10 s with no UDP socket bound") {
            Some(SearchResponse::Found {
                cid: found_cid,
                server_addr: found_addr,
                ..
            }) => {
                assert_eq!(found_cid, cid, "the reply must resolve the scheduled cid");
                assert_eq!(
                    found_addr, server_addr,
                    "the resolved server must be the one the TCP name server named"
                );
            }
            Some(SearchResponse::MultiplyDefined { .. }) => {
                panic!("a single name-server reply must resolve as Found")
            }
            None => panic!("search-response channel closed before a reply arrived"),
        }
    }

    /// An `EPICS_CA_NAME_SERVERS` peer that accepts, keeps reading and never
    /// answers is retired on the bound every CA TCP connection is held to —
    /// `CircuitWatchdog::retire_bound(conn_tmo)`, i.e. `echo_idle_secs` of
    /// quiet plus `ECHO_TIMEOUT_SECS` for the `CA_PROTO_ECHO` probe to come
    /// back.
    ///
    /// One CA message read off a name-server circuit, body included.
    #[cfg(tokio_backend)]
    async fn read_ca_message(stream: &mut tokio::net::TcpStream) -> CaHeader {
        use tokio::io::AsyncReadExt;
        let mut head = [0u8; CaHeader::SIZE];
        stream.read_exact(&mut head).await.expect("a CA header");
        let hdr = CaHeader::from_bytes(&head).expect("a CA header");
        let mut body = vec![0u8; hdr.postsize as usize];
        stream.read_exact(&mut body).await.expect("its body");
        hdr
    }

    /// libca queues a search on a name server only over a connected circuit
    /// (`tcpiiu.cpp:2163-2187`): one queued while the circuit is down is
    /// dropped, and the next circuit carries only the searches queued on it.
    /// A replayed backlog would be answered at once and timed from rounds up
    /// to a tick old, lifting the round-trip estimate past the early rungs.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_search_queued_while_the_name_server_is_down_is_not_replayed() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;
        const STALE: u32 = 7;
        const FRESH: u32 = 8;
        let budget = fact_budget::FACT_BUDGET;
        let listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock name-server listener bind");
        let addr = listener.local_addr().expect("mock name-server addr");
        let (out_tx, out_rx) = mpsc::channel::<Vec<u8>>(8);
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let circuit = tokio::spawn(run_nameserver_connection(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            ns_entry(addr),
            out_rx,
            resp_tx,
            Duration::from_secs(1),
        ));

        let (mut first, _) = tokio::time::timeout(budget, listener.accept())
            .await
            .expect("the first dial")
            .expect("accept");
        for _ in 0..3 {
            read_ca_message(&mut first).await;
        }
        first.shutdown().await.expect("close our half");
        // On our EOF the client retires the circuit and closes its socket,
        // which ends this read.
        let mut rest = Vec::new();
        let _ = tokio::time::timeout(budget, first.read_to_end(&mut rest))
            .await
            .expect("the client closes the circuit");
        out_tx
            .send(build_search_payload(STALE, b"STALE"))
            .await
            .expect("queue a search while the circuit is down");

        let (mut second, _) = tokio::time::timeout(budget, listener.accept())
            .await
            .expect("the redial")
            .expect("accept");
        for _ in 0..3 {
            read_ca_message(&mut second).await;
        }
        out_tx
            .send(build_search_payload(FRESH, b"FRESH"))
            .await
            .expect("queue a search on the new circuit");
        let next = loop {
            let hdr = tokio::time::timeout(budget, read_ca_message(&mut second))
                .await
                .expect("a search on the new circuit");
            if hdr.cmmd != CA_PROTO_ECHO {
                break hdr;
            }
        };
        circuit.abort();
        assert_eq!(
            (next.cmmd, next.cid),
            (CA_PROTO_SEARCH, FRESH),
            "the new circuit replayed a search queued while it was down"
        );
    }

    /// Before this rule existed the reader
    /// wrote `CA_PROTO_ECHO` on a hardcoded 60 s tick and never looked for the
    /// reply, so nothing could ever end the circuit short of TCP itself giving
    /// up — which a *silent but reachable* peer never makes happen.
    ///
    /// Retirement is observed from the peer's side, as a SECOND accept: the
    /// per-name-server task redials after the same `CONN_TMO` a failed connect
    /// waits. Against the pre-fix reader the first accept is the only one there
    /// will ever be, so this test times out instead of passing.
    ///
    /// Real time on a shrunk `conn_tmo`, not a paused clock. Tokio
    /// auto-advances a paused clock whenever the runtime idles, and it idles
    /// while the OS still owes the test an `accept` — the park polls I/O once
    /// with a zero timeout and, finding nothing ready, jumps straight to the
    /// next timer (`tokio::runtime::time::Driver::park_thread_timeout`; only
    /// in-flight `spawn_blocking` work inhibits it, never pending I/O). A few
    /// such park cycles cover the whole bound in microseconds of wall clock,
    /// so a virtual deadline around a real accept measures the machine's
    /// socket latency and not the property under test.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_silent_name_server_is_retired_on_the_circuit_bound() {
        use tokio::io::AsyncReadExt;
        use tokio::net::TcpListener;

        // 1 s floors `echo_idle_secs`, so the bound is the 5 s echo probe
        // plus one second and the redial one second more: ~7 s of real
        // waiting for a property whose failure mode is "no second accept
        // ever", which needs no tight margin.
        let conn_tmo = Duration::from_secs(1);

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");

        let (accept_tx, mut accept_rx) = mpsc::unbounded_channel::<()>();
        let _ns_handle = tokio::spawn(async move {
            loop {
                let Ok((mut stream, _peer)) = ns_listener.accept().await else {
                    return;
                };
                if accept_tx.send(()).is_err() {
                    return;
                }
                // Read everything and answer nothing — the peer shape measured
                // on target. Draining matters: a peer whose receive buffer
                // filled would stall the client's writes instead, which is a
                // different failure and not the one under test.
                tokio::spawn(async move {
                    let mut buf = vec![0u8; 8192];
                    while let Ok(n) = stream.read(&mut buf).await {
                        if n == 0 {
                            return;
                        }
                    }
                });
            }
        });

        let (_req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            vec![ns_entry(ns_addr)],
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            conn_tmo,
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let _engine_handle = tokio::spawn(engine);

        // The circuit is dialled by `run_engine` itself, so the first accept
        // needs no search request.
        tokio::time::timeout(Duration::from_secs(30), accept_rx.recv())
            .await
            .expect("the engine must dial the name server")
            .expect("accept channel closed");

        // From here the peer says nothing at all. Retirement (the watchdog's
        // verdict) plus one CONN_TMO of redial cadence is the whole budget;
        // the slack covers the dial itself.
        let budget = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo)
            + conn_tmo
            + Duration::from_secs(10);
        let started = tokio::time::Instant::now();
        tokio::time::timeout(budget, accept_rx.recv())
            .await
            .unwrap_or_else(|_| {
                panic!(
                    "a silent name server must be retired within \
                     echo_idle_secs + ECHO_TIMEOUT_SECS and redialled; no \
                     second accept in {budget:?}"
                )
            })
            .expect("accept channel closed");
        let elapsed = started.elapsed();
        assert!(
            elapsed <= budget,
            "redial took {elapsed:?}, past the {budget:?} the bound allows"
        );
    }

    /// Retiring the circuit releases the socket *then*, not one reconnect
    /// interval later.
    ///
    /// The watchdog ends the reader, but a CA circuit's descriptor lives until
    /// **both** halves are gone. While the reconnect backoff sat in the same
    /// scope as the halves, the send half stayed alive across
    /// `EPICS_CA_CONN_TMO`: on a hosted build (`into_split`, which has no
    /// shutdown-on-reader-drop) the connection stayed ESTABLISHED for 30 s
    /// after the peer had been declared unresponsive, and on the blocking
    /// backend the descriptor stayed allocated for the same 30 s after
    /// `ReaderPumpGuard` had already shut the socket down — which is what a
    /// descriptor census on target sees. `serve_nameserver_circuit` owns the
    /// halves and the backoff is in its caller, so returning releases them.
    ///
    /// Measured from the peer, which is where the difference is observable: the
    /// FIN must arrive on the bound, not on the bound plus the redial cadence.
    ///
    /// Real time on a shrunk `conn_tmo`, for the reason
    /// `a_silent_name_server_is_retired_on_the_circuit_bound` gives — and here the peer's `accept` and its EOF are both real events,
    /// so a virtual clock would have measured neither.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn retiring_a_name_service_circuit_closes_it_before_the_backoff() {
        use tokio::io::AsyncReadExt;
        use tokio::net::TcpListener;

        // The margin this test lives on IS the backoff, so the timeout cannot
        // shrink to the 1 s floor its sibling uses: 3 s puts the fixed bound
        // at 8 s and the pre-fix hold at 11 s, three seconds apart, and the
        // slack below is spent inside that gap.
        let conn_tmo = Duration::from_secs(3);

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");

        // Accept once and report how long that first connection stayed open.
        let (eof_tx, mut eof_rx) = mpsc::unbounded_channel::<Duration>();
        let _ns_handle = tokio::spawn(async move {
            let Ok((mut stream, _peer)) = ns_listener.accept().await else {
                return;
            };
            let accepted_at = tokio::time::Instant::now();
            let mut buf = vec![0u8; 8192];
            // Drain and answer nothing until the client closes on us.
            while let Ok(n) = stream.read(&mut buf).await {
                if n == 0 {
                    break;
                }
            }
            let _ = eof_tx.send(accepted_at.elapsed());
        });

        let (_req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            vec![ns_entry(ns_addr)],
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            conn_tmo,
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let _engine_handle = tokio::spawn(engine);

        let bound = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo);
        let backoff = conn_tmo;
        // Generous enough to absorb the dial and the probe round trip, and
        // still far below the `bound + backoff` the pre-fix scope produced.
        let allowed = bound + Duration::from_millis(1_500);
        let held = tokio::time::timeout(bound + backoff + Duration::from_secs(30), eof_rx.recv())
            .await
            .expect("the retired circuit must close; the peer saw no FIN at all")
            .expect("eof channel closed");
        assert!(
            held <= allowed,
            "the socket outlived its retirement by the reconnect backoff: held \
             {held:?}, bound {bound:?}, backoff {backoff:?}"
        );
    }

    /// How far the name-server tests that preload 32 MiB of searches let the
    /// pump run ahead of their peer's reads, so the pump blocks when the peer
    /// stops reading whatever the kernel buffers; see
    /// `transport::PeerWindow`.
    const PEER_WINDOW: usize = 64 << 10;

    /// A send stall on the name-service circuit puts its receive watchdog on
    /// the echo window and requests a probe then, as C's
    /// `tcpRecvWatchdog::sendTimeoutNotify` does (`tcpRecvWatchdog.cpp:
    /// 200-214`), rather than leaving it on the idle deadline the last byte
    /// received set.
    ///
    /// The peer reads nothing, so the pump stalls about one `CONN_TMO` after
    /// accept; it sends one header at 0.9 `CONN_TMO`, so the idle deadline
    /// falls at that header plus `CONN_TMO`, and starts draining at 1.3
    /// `CONN_TMO`. The probe must arrive before that idle deadline, which is
    /// the earliest a watchdog that ignores the stall can request it.
    ///
    /// The peer is a `std` socket on its own thread, so the test runs on both
    /// backends and its clock is the wall clock either way.
    #[epics_macros_rs::epics_test]
    async fn a_send_stall_requests_the_name_server_probe() {
        use std::io::{Read, Write};

        let conn_tmo = Duration::from_secs(3);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let window = crate::client::transport::PeerWindow::new(PEER_WINDOW);

        // The peer's verdict: when the ECHO arrived, and the idle deadline the
        // header it sent set.
        let (verdict_tx, mut verdict_rx) = mpsc::unbounded_channel::<(Instant, Instant)>();
        let peer_window = window.clone();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            let accepted = Instant::now();
            // not-a-wait: the header's place in the scenario, 0.9 CONN_TMO after accept.
            std::thread::sleep(conn_tmo * 9 / 10);
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            stream
                .write_all(&version.to_bytes())
                .expect("write a header");
            let idle_deadline = epics_libcom_rs::runtime::time::deadline_from_now(conn_tmo);
            // not-a-wait: the peer starts draining at 1.3 CONN_TMO, the scenario's stall.
            std::thread::sleep(
                epics_libcom_rs::runtime::time::deadline_after(accepted, conn_tmo * 13 / 10)
                    .saturating_duration_since(Instant::now()),
            );

            let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
            let give_up =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let mut seen: Vec<u8> = Vec::new();
            let mut buf = vec![0u8; 1 << 16];
            loop {
                let left = give_up.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    return;
                }
                stream.set_read_timeout(Some(left)).expect("read timeout");
                let n = match stream.read(&mut buf) {
                    Ok(0) => panic!("the circuit closed before probing"),
                    Ok(n) => n,
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) =>
                    {
                        continue;
                    }
                    Err(e) => panic!("read: {e}"),
                };
                peer_window.read(n);
                let chunk = &buf[..n];
                if chunk.iter().all(|&b| b == 0xFF) {
                    seen.clear();
                    continue;
                }
                seen.extend_from_slice(chunk);
                if seen.windows(echo.len()).any(|w| w == echo) {
                    let _ = verdict_tx.send((Instant::now(), idle_deadline));
                    return;
                }
                let keep = seen.len().saturating_sub(echo.len() - 1);
                seen.drain(..keep);
            }
        });

        // 0xFF never occurs in an ECHO header.
        let (outgoing_tx, mut outgoing_rx) = mpsc::channel::<Vec<u8>>(64);
        for _ in 0..32 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let circuit_reactor = reactor.clone();
        let _circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            let (reader, writer, watchdog) =
                crate::client::transport::split_circuit(stream, conn_tmo);
            serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                (reader, window.gate(writer), watchdog),
                &mut outgoing_rx,
                &resp_tx,
                conn_tmo,
            )
            .await
        });

        let verdict =
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, verdict_rx.recv())
                .await;
        let Ok(Some((probed, idle_deadline))) = verdict else {
            if let Err(panic) = peer.join() {
                std::panic::resume_unwind(panic);
            }
            panic!("the circuit never probed");
        };
        assert!(
            probed < idle_deadline,
            "the probe arrived {:?} after the idle deadline; a send stall at \
             about {conn_tmo:?} after accept should have requested it",
            probed - idle_deadline
        );
        drop(outgoing_tx);
    }

    /// A name server that stops reading is retired while the pump is parked
    /// in a send that can never finish. That send's watchdog reports once and
    /// then waits, so it is the reader's exit that must end the pump.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_stops_reading_is_retired_mid_send() {
        use epics_base_rs::runtime::task::{Reactor, timeout};

        let conn_tmo = Duration::from_secs(1);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let window = crate::client::transport::PeerWindow::new(PEER_WINDOW);

        let (outgoing_tx, mut outgoing_rx) = mpsc::channel::<Vec<u8>>(64);
        for _ in 0..32 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let circuit_reactor = reactor.clone();
        let circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            let (reader, writer, watchdog) =
                crate::client::transport::split_circuit(stream, conn_tmo);
            serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                (reader, window.gate(writer), watchdog),
                &mut outgoing_rx,
                &resp_tx,
                conn_tmo,
            )
            .await
        });
        // Accepted and never read; the stream stays open in the join handle
        // until the join below.
        let peer = std::thread::spawn(move || ns_listener.accept().expect("accept"));

        let budget = conn_tmo
            + crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo)
            + Duration::from_secs(2);
        let end = timeout(budget, circuit)
            .await
            .expect("the pump outlived its reader's verdict")
            .expect("the circuit task panicked");
        assert!(matches!(end, NameserverCircuitEnd::Retired));
        drop(peer.join().expect("the mock name server panicked"));
        drop(outgoing_tx);
    }

    /// A name server that keeps taking a long backlog of searches but answers
    /// nothing keeps its circuit while the backlog moves, since the probe is
    /// queued behind it, and is retired one echo window after it stops: C's
    /// `sendBacklogProgressNotify` holds for a name-service `tcpiiu` too.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_taking_a_search_backlog_is_kept_until_it_drains() {
        use epics_base_rs::runtime::task::{Instant, Reactor, deadline_after, timeout};
        use std::io::Read;

        let conn_tmo = Duration::from_secs(1);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let window = crate::client::transport::PeerWindow::new(PEER_WINDOW);
        let peer_window = window.clone();

        const BACKLOG: usize = 32 << 20;
        let (outgoing_tx, mut outgoing_rx) = mpsc::channel::<Vec<u8>>(64);
        for _ in 0..BACKLOG >> 20 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let circuit_reactor = reactor.clone();
        let circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            let (reader, writer, watchdog) =
                crate::client::transport::split_circuit(stream, conn_tmo);
            let end = serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                (reader, window.gate(writer), watchdog),
                &mut outgoing_rx,
                &resp_tx,
                conn_tmo,
            )
            .await;
            (end, Instant::now())
        });
        // At most 3.2 MiB/s, so the backlog takes ten seconds or more. The
        // retired circuit closes the socket, which ends the peer; closed
        // before the whole backlog is in, it drops `drained_tx` unsent.
        let (drained_tx, drained_rx) = tokio::sync::oneshot::channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            let mut buf = vec![0u8; 64 << 10];
            let mut taken = 0;
            let mut drained_tx = Some(drained_tx);
            loop {
                match stream.read(&mut buf) {
                    Ok(0) | Err(_) => return,
                    Ok(n) => {
                        peer_window.read(n);
                        taken += n;
                    }
                }
                if taken >= BACKLOG
                    && let Some(tx) = drained_tx.take()
                {
                    let _ = tx.send(Instant::now());
                }
                if drained_tx.is_some() {
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        });

        let bound = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo);
        let drained_at = timeout(fact_budget::FACT_BUDGET, drained_rx)
            .await
            .expect("the name server takes the whole backlog")
            .expect("the circuit was retired while its name server was still taking the backlog");
        let (end, retired_at) = timeout(fact_budget::FACT_BUDGET, circuit)
            .await
            .expect("the circuit outlived its unanswered probe")
            .expect("the circuit task panicked");
        assert!(matches!(end, NameserverCircuitEnd::Retired));
        assert!(
            retired_at <= deadline_after(drained_at, bound + Duration::from_secs(1)),
            "retired {:?} after the backlog drained, bound {bound:?}",
            retired_at - drained_at
        );
        peer.join().expect("the mock name server panicked");
        drop(outgoing_tx);
    }

    /// Only the ECHO reply answers a name server's probe, as on the data
    /// circuit (C `cac.cpp:73-87`, `:841-847`). The peer answers every probe
    /// for longer than the retire bound, then leaves one unanswered and sends
    /// VERSION headers every 300 ms: the circuit is retired one echo window
    /// after that probe, inside the retire bound.
    #[epics_macros_rs::epics_test]
    async fn only_the_echo_reply_answers_a_name_servers_probe() {
        use epics_base_rs::runtime::task::{Instant, Reactor, deadline_after, timeout};
        use std::io::{Read, Write};

        let conn_tmo = Duration::from_secs(1);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let (outgoing_tx, mut outgoing_rx) = mpsc::channel::<Vec<u8>>(1);
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let start = Instant::now();
        let bound = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo);
        let answer_until = deadline_after(start, bound + Duration::from_secs(2));
        let circuit_reactor = reactor.clone();
        let circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            let end = serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                crate::client::transport::split_circuit(stream, conn_tmo),
                &mut outgoing_rx,
                &resp_tx,
                conn_tmo,
            )
            .await;
            (end, Instant::now())
        });
        // The retired circuit closes the socket, which ends the peer; closed
        // while it still answers, it drops `unanswered_tx` unsent.
        let (unanswered_tx, unanswered_rx) = tokio::sync::oneshot::channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            stream
                // not-a-wait: the tick of the 300 ms VERSION chatter; the loop ends when the circuit closes.
                .set_read_timeout(Some(Duration::from_millis(50)))
                .unwrap();
            let echo = CaHeader::new(CA_PROTO_ECHO).to_bytes();
            let version = CaHeader::new(CA_PROTO_VERSION).to_bytes();
            let mut buf = vec![0u8; 4096];
            let mut pending: Vec<u8> = Vec::new();
            let mut unanswered_tx = Some(unanswered_tx);
            let mut next_chatter = None;
            loop {
                match stream.read(&mut buf) {
                    Ok(0) => return,
                    Ok(n) => pending.extend_from_slice(&buf[..n]),
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) => {}
                    Err(_) => return,
                }
                // The client sends only standard 16-byte headers.
                while pending.len() >= 16 {
                    let cmmd = u16::from_be_bytes([pending[0], pending[1]]);
                    let len = 16 + usize::from(u16::from_be_bytes([pending[2], pending[3]]));
                    if pending.len() < len {
                        break;
                    }
                    pending.drain(..len);
                    if cmmd != CA_PROTO_ECHO {
                        continue;
                    }
                    if Instant::now() < answer_until {
                        if stream.write_all(&echo).is_err() {
                            return;
                        }
                    } else if let Some(tx) = unanswered_tx.take() {
                        let now = Instant::now();
                        let _ = tx.send(now);
                        next_chatter = Some(now);
                    }
                }
                if let Some(at) = next_chatter
                    && Instant::now() >= at
                {
                    if stream.write_all(&version).is_err() {
                        return;
                    }
                    next_chatter = Some(deadline_after(at, Duration::from_millis(300)));
                }
            }
        });

        let unanswered_at = timeout(fact_budget::FACT_BUDGET, unanswered_rx)
            .await
            .expect("the circuit probes after the answering phase")
            .expect("the circuit was retired while its name server answered every probe");
        let (end, retired_at) = timeout(fact_budget::FACT_BUDGET, circuit)
            .await
            .expect("a header other than the ECHO reply answered the probe")
            .expect("the circuit task panicked");
        assert!(matches!(end, NameserverCircuitEnd::Retired));
        assert!(
            retired_at <= deadline_after(unanswered_at, bound + Duration::from_secs(1)),
            "retired {:?} after the unanswered probe, bound {bound:?}: a header \
             other than the ECHO reply answered it",
            retired_at - unanswered_at
        );
        peer.join().expect("the mock name server panicked");
        drop(outgoing_tx);
    }

    /// The name-service circuit reassembles a reply the kernel tore across
    /// read syscalls — the property its reader's framing exists for, and the
    /// one the fold onto `transport::next_frame` had to preserve.
    ///
    /// `stage_c1_name_servers_only_resolves_without_binding_udp` above proves
    /// the circuit resolves, but it lets the mock name server write the reply
    /// in one `write_all`, so it passes against a reader with **no framing at
    /// all**: one read delivers the whole 24-byte message and the dispatcher
    /// parses it. That is why the inline framing loop's rules had no
    /// regression cover, and why fixing them twice (once per copy) was
    /// possible.
    ///
    /// Here the mock writes byte by byte with a yield between each, so the
    /// reader is guaranteed to observe every prefix length: 0..15 (short of a
    /// header), 16..23 (header present, body still in flight), and finally the
    /// whole message. A reader that forwarded on any of those prefixes hands
    /// the dispatcher a truncated frame and the cid never resolves; a reader
    /// that mis-measured the message length desyncs and never resolves the
    /// *second* message, which is why two are sent.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn nameserver_reply_torn_across_reads_still_resolves() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        let ns_listener = TcpListener::bind("127.0.0.1:0")
            .await
            .expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");

        // Two cids, two distinct servers: the second only resolves if the
        // reader measured the first message's length exactly right.
        let first: (u32, SocketAddr) = (7001, "10.0.0.11:5064".parse().unwrap());
        let second: (u32, SocketAddr) = (7002, "10.0.0.12:5064".parse().unwrap());
        let pvs = ["TEST:CA:TORN:ONE", "TEST:CA:TORN:TWO"];

        let ns_handle = tokio::spawn(async move {
            let (mut stream, _peer) = ns_listener.accept().await.expect("mock NS: accept");
            let mut buf = vec![0u8; 8192];
            let mut seen: Vec<u8> = Vec::new();
            loop {
                let n = match stream.read(&mut buf).await {
                    Ok(0) | Err(_) => return,
                    Ok(n) => n,
                };
                seen.extend_from_slice(&buf[..n]);
                // Answer once both PV names have been searched for, so the
                // two replies leave together and share the torn stream.
                if !pvs
                    .iter()
                    .all(|pv| seen.windows(pv.len()).any(|w| w == pv.as_bytes()))
                {
                    continue;
                }
                let mut wire = search_reply(first.0, first.1);
                wire.extend_from_slice(&search_reply(second.0, second.1));
                for byte in wire {
                    if stream.write_all(&[byte]).await.is_err() {
                        return;
                    }
                    // Force the write out on its own so the client's reader
                    // wakes on a one-byte read rather than a coalesced one.
                    let _ = stream.flush().await;
                    tokio::task::yield_now().await;
                }
                // Hold the connection open; closing here would let a reader
                // that only reassembles on EOF pass.
                std::future::pending::<()>().await;
            }
        });

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            vec![ns_entry(ns_addr)],
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            crate::client::transport::TEST_CONN_TMO,
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let engine_handle = tokio::spawn(engine);

        for ((cid, _), pv) in [first, second].iter().zip(pvs) {
            req_tx
                .send(SearchRequest::Schedule {
                    cid: *cid,
                    pv_name: pv.into(),
                    reason: SearchReason::Initial,
                })
                .expect("schedule send");
        }

        let mut found: Vec<(u32, SocketAddr)> = Vec::new();
        let outcome = tokio::time::timeout(fact_budget::FACT_BUDGET, async {
            while found.len() < 2 {
                match resp_rx.recv().await {
                    Some(SearchResponse::Found {
                        cid, server_addr, ..
                    }) => {
                        if !found.iter().any(|(c, _)| *c == cid) {
                            found.push((cid, server_addr));
                        }
                    }
                    Some(SearchResponse::MultiplyDefined { pv_name, .. }) => {
                        panic!("{pv_name} resolved as MultiplyDefined; one reply each was sent")
                    }
                    None => panic!("search-response channel closed before both replies arrived"),
                }
            }
        })
        .await;

        engine_handle.abort();
        ns_handle.abort();

        outcome.unwrap_or_else(|_| {
            panic!(
                "both cids must resolve from a byte-at-a-time reply stream; \
                 resolved {found:?}"
            )
        });
        found.sort_by_key(|(cid, _)| *cid);
        assert_eq!(
            found,
            vec![first, second],
            "each cid must resolve to the server its own message named"
        );
    }

    /// A name-service reply seeds its find with the name-service circuit's
    /// own minor (`tcpiiu::searchRespNotify`, `tcpiiu.cpp:2203-2220`), not the
    /// reply's payload: 11 before the name server's VERSION (`cac.cpp:
    /// 269-276`), its declared minor after (`tcpiiu.cpp:2196-2199`). The two
    /// replies and the VERSION between them arrive in one read.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_reply_carries_its_circuit_s_minor() {
        use std::io::{Read, Write};

        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let before: (u32, SocketAddr) = (7101, "10.0.0.21:5064".parse().unwrap());
        let after: (u32, SocketAddr) = (7102, "10.0.0.22:5064".parse().unwrap());
        let pvs = ["TEST:CA:NSMINOR:BEFORE", "TEST:CA:NSMINOR:AFTER"];
        const NS_MINOR: u16 = 13;

        // A `std` peer, so the test runs on both backends. It holds the
        // circuit open after answering, until the client closes it.
        let _ns = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("mock NS: accept");
            let give_up =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let mut buf = vec![0u8; 8192];
            let mut seen: Vec<u8> = Vec::new();
            let mut answered = false;
            loop {
                let left = give_up.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    return;
                }
                stream.set_read_timeout(Some(left)).expect("read timeout");
                let n = match stream.read(&mut buf) {
                    Ok(0) => return,
                    Ok(n) => n,
                    Err(e)
                        if matches!(
                            e.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) =>
                    {
                        continue;
                    }
                    Err(_) => return,
                };
                if answered {
                    continue;
                }
                seen.extend_from_slice(&buf[..n]);
                if !pvs
                    .iter()
                    .all(|pv| seen.windows(pv.len()).any(|w| w == pv.as_bytes()))
                {
                    continue;
                }
                let mut version = CaHeader::new(CA_PROTO_VERSION);
                version.count = NS_MINOR;
                let mut wire = search_reply(before.0, before.1);
                wire.extend_from_slice(&version.to_bytes());
                wire.extend_from_slice(&search_reply(after.0, after.1));
                if stream.write_all(&wire).is_err() {
                    return;
                }
                answered = true;
            }
        });

        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            reactor.clone(),
            vec![ns_entry(ns_addr)],
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            crate::client::transport::TEST_CONN_TMO,
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let engine_handle = reactor.spawn(engine);
        for ((cid, _), pv) in [before, after].iter().zip(pvs) {
            req_tx
                .send(SearchRequest::Schedule {
                    cid: *cid,
                    pv_name: pv.into(),
                    reason: SearchReason::Initial,
                })
                .expect("schedule send");
        }

        let mut found: Vec<(u32, u16)> = Vec::new();
        let outcome = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while found.len() < 2 {
                match resp_rx.recv().await {
                    Some(SearchResponse::Found { cid, set_up, .. }) => {
                        if !found.iter().any(|(c, _)| *c == cid) {
                            found.push((cid, set_up.minor));
                        }
                    }
                    Some(SearchResponse::MultiplyDefined { pv_name, .. }) => {
                        panic!("{pv_name} resolved as MultiplyDefined; one reply each was sent")
                    }
                    None => panic!("search-response channel closed before both replies arrived"),
                }
            }
        })
        .await;
        engine_handle.abort();
        outcome.unwrap_or_else(|_| panic!("both cids must resolve; resolved {found:?}"));
        found.sort_by_key(|(cid, _)| *cid);
        assert_eq!(
            found,
            vec![(before.0, 11), (after.0, NS_MINOR)],
            "each find carries the minor its circuit held when the reply came"
        );
    }

    /// Build a single-message CA_PROTO_SEARCH reply datagram naming
    /// `server` as the host of client-cid `cid`. Mirrors the wire
    /// shape parsed by `handle_search_response`: `data_type` carries
    /// the server port, `cid` carries the server IPv4 (big-endian),
    /// `available` carries the client cid, and an 8-byte payload holds
    /// the minor version.
    fn search_reply(cid: u32, server: SocketAddr) -> Vec<u8> {
        let ip = match server.ip() {
            std::net::IpAddr::V4(v4) => v4,
            std::net::IpAddr::V6(_) => unreachable!("test uses IPv4 only"),
        };
        let mut hdr = CaHeader::new(CA_PROTO_SEARCH);
        hdr.data_type = server.port();
        hdr.cid = u32::from_be_bytes(ip.octets());
        hdr.available = cid;
        hdr.set_payload_size(8, 1, crate::protocol::CA_MINOR_VERSION)
            .expect("modern peer accepts the extended header");
        let mut buf = hdr.to_bytes().to_vec();
        buf.extend_from_slice(&(CA_MINOR_VERSION).to_be_bytes());
        buf.extend_from_slice(&[0u8; 6]); // pad to 8-byte payload
        buf
    }

    /// Regression: after a channel connected to server A is torn
    /// down (ServerDisconnect / TcpClosed) and re-searched, a SEARCH
    /// reply from a legitimately-different server B must resolve as a
    /// normal `Found`, NOT a false `MultiplyDefined` (`ECA_DBLCHNL`).
    ///
    /// The coordinator enqueues `Schedule{Reconnect}` on disconnect;
    /// the search-engine task and the coordinator are decoupled, and
    /// `tokio::select!` can pick a ready UDP/TCP reply arm before the
    /// queued request arm. The fix drains `request_rx` (via
    /// `drain_pending_requests`) at the top of every reply arm so the
    /// `Schedule{Reconnect}` — which invalidates `resolved` through
    /// `remove_channel` — is always applied before the reply is
    /// parsed, matching libca's single-thread ordering
    /// (`cac.cpp:589-659`).
    ///
    /// Pre-fix (reply parsed before the drain), the stale `resolved`
    /// entry for server A is still present, so the server-B reply
    /// trips the `prev_addr != server_addr` branch and emits
    /// `MultiplyDefined`.
    #[test]
    fn mr_r3_reconnect_to_new_server_no_false_multiply_defined() {
        let server_a: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let server_b: SocketAddr = "10.0.0.2:5064".parse().unwrap();
        let src_b: SocketAddr = "10.0.0.2:5064".parse().unwrap();
        let cid = 1u32;
        let pv = "MR:R3:PV";

        let mut state = SearchEngineState::new();
        // The replies under test arrive on a name-server circuit
        // (`handle_tcp_response`), so the drain runs against the transport
        // that path actually uses — and binds no socket for a pure
        // state-ordering test.
        let mut transport =
            SearchTransport::name_servers_only(&[ns_entry(server_a)]).expect("non-empty NS list");
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
        let (req_tx, mut req_rx) = mpsc::unbounded_channel::<SearchRequest>();

        // 1. Channel finds server A and connects.
        schedule_initial(&mut state, cid, pv);
        handle_tcp_response(
            &mut state,
            &search_reply(cid, server_a),
            server_a,
            CA_MINOR_VERSION,
            &resp_tx,
        );
        match resp_rx.try_recv() {
            Ok(SearchResponse::Found { server_addr, .. }) => {
                assert_eq!(server_addr, server_a);
            }
            Ok(SearchResponse::MultiplyDefined { .. }) => {
                panic!("first reply must resolve as Found, not MultiplyDefined")
            }
            Err(e) => panic!("expected Found from server A, got recv error {e:?}"),
        }
        handle_request(
            &mut state,
            SearchRequest::ConnectResult {
                cid,
                success: true,
                server_addr: server_a,
            },
            Instant::now(),
        );
        assert!(
            state.resolved.contains_key(&cid),
            "resolved entry kept past ConnectResult{{success}}"
        );

        // 2. Server A disconnects — coordinator enqueues a reconnect
        //    Schedule. It sits on `req_rx` until the engine drains it.
        req_tx
            .send(SearchRequest::Schedule {
                cid,
                pv_name: pv.into(),
                reason: SearchReason::Reconnect,
            })
            .expect("reconnect schedule send");

        // 3. A SEARCH reply from the NEW server B is ready at the same
        //    time. The fix drains queued requests before parsing it.
        drain_pending_requests(&mut state, &mut transport, &mut req_rx);
        assert!(
            !state.resolved.contains_key(&cid),
            "Schedule{{Reconnect}} must invalidate the stale resolved \
             entry before the server-B reply is parsed"
        );
        handle_tcp_response(
            &mut state,
            &search_reply(cid, server_b),
            src_b,
            CA_MINOR_VERSION,
            &resp_tx,
        );

        // 4. The server-B reply must resolve as Found, never as a
        //    false MultiplyDefined.
        match resp_rx.try_recv() {
            Ok(SearchResponse::Found { server_addr, .. }) => {
                assert_eq!(
                    server_addr, server_b,
                    "reconnect must resolve to the new server B"
                );
            }
            Ok(SearchResponse::MultiplyDefined {
                prev_addr,
                new_addr,
                ..
            }) => panic!(
                "false ECA_DBLCHNL after legitimate server migration: \
                 prev={prev_addr} new={new_addr} — the reconnect Schedule \
                 was not drained before the reply was parsed"
            ),
            Err(e) => panic!("expected Found from server B, got recv error {e:?}"),
        }
        assert!(
            resp_rx.try_recv().is_err(),
            "no further responses expected after the single Found"
        );
    }

    /// Every reply of a second server for a resolved channel is the same
    /// warning: one IOC reached on two interfaces answers one search once
    /// per path, and libca warns once. A third server is a new warning.
    #[test]
    fn each_other_server_is_reported_once_per_channel() {
        let server_a: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let server_b: SocketAddr = "10.0.0.2:5064".parse().unwrap();
        let server_c: SocketAddr = "10.0.0.3:5064".parse().unwrap();
        let cid = 1u32;
        let mut state = SearchEngineState::new();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
        schedule_initial(&mut state, cid, "DBL:PV");
        for server in [server_a, server_b, server_b, server_c, server_c, server_b] {
            handle_tcp_response(
                &mut state,
                &search_reply(cid, server),
                server,
                CA_MINOR_VERSION,
                &resp_tx,
            );
        }
        let mut reported = Vec::new();
        while let Ok(response) = resp_rx.try_recv() {
            match response {
                SearchResponse::Found { server_addr, .. } => assert_eq!(server_addr, server_a),
                SearchResponse::MultiplyDefined {
                    prev_addr,
                    new_addr,
                    ..
                } => {
                    assert_eq!(prev_addr, server_a);
                    reported.push(new_addr);
                }
            }
        }
        assert_eq!(reported, vec![server_b, server_c]);
    }

    /// Replies for a resolved channel, each from a fresh server, keep only
    /// libca's 16 on record; every server past them is reported on each of
    /// its replies, so one a flood got in ahead of is never hidden.
    #[test]
    fn a_channel_records_at_most_sixteen_other_servers() {
        let server_a: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let other = |i: u16| SocketAddr::from(([10, 1, (i >> 8) as u8, i as u8], 5064));
        let cid = 1u32;
        let mut state = SearchEngineState::new();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
        schedule_initial(&mut state, cid, "DBL:PV");
        let replies = std::iter::once(server_a)
            .chain((0..1000).map(other))
            .chain([other(0), other(999)]);
        for server in replies {
            handle_tcp_response(
                &mut state,
                &search_reply(cid, server),
                server,
                CA_MINOR_VERSION,
                &resp_tx,
            );
        }
        assert_eq!(
            state.resolved[&cid].reported.len(),
            MULTIPLY_DEFINED_REPORTED_CAP
        );
        let mut reported = Vec::new();
        while let Ok(response) = resp_rx.try_recv() {
            if let SearchResponse::MultiplyDefined { new_addr, .. } = response {
                reported.push(new_addr);
            }
        }
        let expected: Vec<_> = (0..1000).map(other).chain([other(999)]).collect();
        assert_eq!(reported, expected);
    }

    /// R2-26 regression: a UDP SEARCH reply that arrives WITHOUT a
    /// leading `CA_PROTO_VERSION` in its datagram must still resolve the
    /// channel. C `udpiiu.cpp::searchRespAction` transfers the channel
    /// to its virtual circuit on every reply, and `cac.cpp:649-650` /
    /// `searchTimer.cpp:323` uninstall it from the search list
    /// unconditionally — the per-datagram sequence marker gates only
    /// libca's RTT/timer tuning, never resolution. Pre-fix Rust gated
    /// resolution on a same-datagram VERSION (`last_valid_seq.is_none()`
    /// → drop), silently dropping legacy / third-party replies and never
    /// connecting the channel.
    #[test]
    fn r2_26_unsequenced_udp_search_reply_resolves() {
        let server: SocketAddr = "10.0.0.7:5064".parse().unwrap();
        let cid = 7u32;

        let mut state = SearchEngineState::new();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();

        schedule_initial(&mut state, cid, "R2:26:PV");
        // `search_reply` builds a SEARCH-only datagram — no VERSION
        // header precedes it, exactly the case the pre-fix gate dropped.
        handle_udp_response(&mut state, &search_reply(cid, server), server, &resp_tx);

        match resp_rx.try_recv() {
            Ok(SearchResponse::Found {
                cid: found_cid,
                server_addr,
                ..
            }) => {
                assert_eq!(found_cid, cid);
                assert_eq!(server_addr, server);
            }
            Ok(_) => {
                panic!("unsequenced UDP SEARCH reply must resolve as Found, got another variant")
            }
            Err(e) => {
                panic!("unsequenced UDP SEARCH reply must resolve as Found, got recv error {e:?}")
            }
        }
        // The cid is now resolved (removed from pending); the
        // pending-membership check — not any seq marker — is the
        // resolve-once guard.
        assert!(
            !state.pending.contains_key(&cid),
            "resolved cid must leave the pending set"
        );
    }

    /// R2-26 companion: the modern common case — a UDP datagram that
    /// DOES carry a leading `CA_PROTO_VERSION` before the SEARCH reply —
    /// must still resolve after the VERSION arm became a no-op. Guards
    /// against the VERSION message being mis-parsed or its payload
    /// mis-skipped now that it no longer records a sequence number.
    #[test]
    fn r2_26_version_prefixed_udp_search_reply_still_resolves() {
        let server: SocketAddr = "10.0.0.8:5064".parse().unwrap();
        let cid = 8u32;

        let mut state = SearchEngineState::new();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();

        schedule_initial(&mut state, cid, "R2:26:PV2");
        // Prepend a per-datagram VERSION header (data_type=1 marks
        // sequenceNoIsValid, cid carries the echoed seq), as a modern
        // rsrv reply datagram does, then the SEARCH reply.
        let mut dgram = {
            let mut v = CaHeader::new(CA_PROTO_VERSION);
            v.data_type = 1;
            v.cid = 42;
            v.count = CA_MINOR_VERSION;
            v.to_bytes().to_vec()
        };
        dgram.extend_from_slice(&search_reply(cid, server));
        handle_udp_response(&mut state, &dgram, server, &resp_tx);

        match resp_rx.try_recv() {
            Ok(SearchResponse::Found {
                cid: found_cid,
                server_addr,
                ..
            }) => {
                assert_eq!(found_cid, cid);
                assert_eq!(server_addr, server);
            }
            Ok(_) => {
                panic!(
                    "VERSION-prefixed UDP SEARCH reply must resolve as Found, got another variant"
                )
            }
            Err(e) => panic!(
                "VERSION-prefixed UDP SEARCH reply must resolve as Found, got recv error {e:?}"
            ),
        }
    }
}
