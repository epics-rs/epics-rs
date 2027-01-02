// The remaining #[tokio::test]s here are mod-gated to `tokio_backend`: they
// drive the UDP SEARCH transport, which only exists there. The one per-test
// #[cfg(tokio_backend)] site
// (stage_c1_name_servers_only_resolves_without_binding_udp) cannot run on the
// exec backend until Stage C2/C3.

use std::collections::{BTreeMap, HashMap, VecDeque};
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
// `SearchTransport::NameServersOnly` is C's documented UDP-free mode
// (design §4.2, §4.5).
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
use super::link_sets::Ask;
use super::search_dests::SearchDests;
use super::types::{
    ReplySetUp, ReportsUnderWay, SearchAttempts, SearchReason, SearchRequest, SearchResponse,
};
use epics_libcom_rs::cfmt::CFloat;
use std::sync::atomic::{AtomicU32, Ordering};

/// Search replies off a name-service circuit, the address it was dialled at,
/// and the circuit as it was when they arrived. Feeds `handle_tcp_response`.
type ParsedDatagram = (Vec<u8>, SocketAddr, NameCircuit, Unhandled);

/// What the replies of a name-service circuit are read by.
#[derive(Clone, Copy)]
struct NameCircuit {
    /// The minor its server declared (C `tcpiiu::minorProtocolVersion`).
    minor: u16,
    /// When it came up: no search went out on it before.
    up: Instant,
}

/// Send `buf` toward `addr`, expanding to a per-interface fanout when the
/// destination is the limited broadcast `255.255.255.255` or an IPv4
/// multicast group (`224.0.0.0/4`). Per-subnet broadcasts and
/// unicast destinations route via the interface [`SearchUdpSocket`] chooses.
async fn send_with_fanout(
    socket: &SearchUdpSocket,
    buf: &[u8],
    addr: SocketAddr,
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
                    %addr, prev_error = ?prev,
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
    /// tick. Boosted ones get what the cap leaves, in [`Self::end_boosts`].
    pub(super) struct SearchRing {
        buckets: Vec<Bucket>,
        len: usize,
    }

    /// Sets, so a beacon anomaly that takes every channel out of the ring
    /// does not scan a bucket per channel.
    #[derive(Default)]
    struct Bucket {
        waiting: BTreeSet<u32>,
        /// On the recall rung too, until they are sent there or here. They
        /// take no place at the cap: a dead name's would push a name lost
        /// meanwhile up to half the ring back.
        boosted: BTreeSet<u32>,
    }

    impl SearchRing {
        pub(super) fn new() -> Self {
            Self {
                buckets: (0..N_SEARCH_BUCKETS).map(|_| Bucket::default()).collect(),
                len: 0,
            }
        }

        /// What a bucket holds, so that with one search more the window's
        /// buckets cannot all be full.
        fn cap(&self) -> usize {
            (self.len + 1)
                .div_ceil(RING_SPILL_WINDOW)
                .max(RING_BUCKET_FLOOR)
        }

        /// `cid`, in no bucket, goes in the first bucket from `due` below the
        /// cap, which is returned.
        pub(super) fn insert(&mut self, cid: u32, due: usize) -> usize {
            let cap = self.cap();
            let b = (0..RING_SPILL_WINDOW)
                .map(|k| (due + k) % N_SEARCH_BUCKETS)
                .find(|&b| self.buckets[b].waiting.len() < cap)
                .expect("the window's buckets hold at most the ring, below window * cap");
            if self.buckets[b].waiting.insert(cid) {
                self.len += 1;
            }
            b
        }

        pub(super) fn remove(&mut self, cid: u32, bucket: usize) {
            let b = &mut self.buckets[bucket];
            if b.waiting.remove(&cid) || b.boosted.remove(&cid) {
                self.len -= 1;
            }
        }

        /// `bucket`'s searches, taken out.
        pub(super) fn take(&mut self, bucket: usize) -> BTreeSet<u32> {
            let Bucket {
                waiting: mut taken,
                mut boosted,
            } = std::mem::take(&mut self.buckets[bucket]);
            taken.append(&mut boosted);
            self.len -= taken.len();
            taken
        }

        /// Boost `bucket`'s searches but those `kept`: the ones that were not
        /// are returned.
        pub(super) fn boost(
            &mut self,
            bucket: usize,
            mut kept: impl FnMut(u32) -> bool,
        ) -> Vec<u32> {
            let b = &mut self.buckets[bucket];
            let mut boosted = Vec::new();
            b.waiting.retain(|&c| {
                let kept = kept(c);
                if !kept {
                    boosted.push(c);
                }
                kept
            });
            b.boosted.extend(&boosted);
            boosted
        }

        /// End the boost of as many of `bucket`'s searches as the cap has room
        /// for, and put the others off to the next bucket, boosted still: a
        /// bucket boosted and filled anew before its tick holds more than a
        /// tick may send. Both are returned.
        pub(super) fn end_boosts(&mut self, bucket: usize) -> (Vec<u32>, Vec<u32>) {
            let cap = self.cap();
            let b = &mut self.buckets[bucket];
            let mut ended: Vec<u32> = std::mem::take(&mut b.boosted).into_iter().collect();
            let put_off = ended.split_off(ended.len().min(cap.saturating_sub(b.waiting.len())));
            b.waiting.extend(&ended);
            let next = &mut self.buckets[(bucket + 1) % N_SEARCH_BUCKETS];
            next.boosted.extend(&put_off);
            (ended, put_off)
        }

        /// End the boost of `cid`, in `bucket`, which a search that came in
        /// meanwhile may have filled: the bucket it is in now is returned.
        pub(super) fn end_boost(&mut self, cid: u32, bucket: usize) -> usize {
            self.remove(cid, bucket);
            self.insert(cid, bucket)
        }

        /// Every bucket's searches, boosted or not.
        #[cfg(test)]
        pub(super) fn buckets(&self) -> Vec<BTreeSet<u32>> {
            self.buckets
                .iter()
                .map(|b| b.waiting.union(&b.boosted).copied().collect())
                .collect()
        }
    }
}
use ring::SearchRing;

/// The bucket a search just sent from `current_bucket` is due in, pvxs
/// `tickSearch` (`client.cpp:1193-1196`): `attempt` buckets on, at most the
/// whole ring, so each re-send waits a tick longer than the last, up to the
/// max search period. `attempt` is 1 for the first re-send. A full bucket is
/// left to [`SearchRing::insert`] to spill; pvxs's deferral past a bucket
/// 100 fuller than the next (`client.cpp:1199-1206`) is not kept.
fn escalated_due(current_bucket: usize, attempt: u32) -> usize {
    (current_bucket + (attempt as usize).min(N_SEARCH_BUCKETS)) % N_SEARCH_BUCKETS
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
/// climbs the early rungs ([`EarlyRung`]), which double up to 4.096 s and
/// repeat it ([`EARLY_PERIODS`]), with libca's round-trip estimate and
/// frames-per-try congestion control, so a lost initial SEARCH is re-sent
/// within the first second and a burst of new channels is paced as libca
/// paces it. A search unanswered on the last early rung at the next tick
/// goes to the max-period-derived 30-bucket ring, which re-sends every
/// search it holds within the period, in place of libca's upper timers:
/// with nothing answering those send one datagram an expiry and leave a
/// backlog unsearched for hours, past the bound CAref.html gives
/// `EPICS_CA_MAX_SEARCH_PERIOD`. A search due in a ring
/// bucket that holds a fifteenth of the ring, or 100, entering the ring or
/// re-armed in it, spills to the next ([`SearchRing::insert`]). The
/// disconnect governor releases a channel onto the first early rung, as C
/// installs it in the first timer. A beacon anomaly moves the ring's
/// searches to the recall rung, as `udpiiu::beaconAnomalyNotify` moves the
/// channels of the timers above its own (`udpiiu.cpp:1201-1209`), and leaves
/// the early rungs, and so new channels, alone. An answer to a search that had
/// reached the ring sends the ring's others there once, as libca's timers above
/// that one boost what they hold (`searchTimer.cpp:138-146`)
/// ([`SearchEngineState::boost_ring`]).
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

/// The rungs a sought name is asked on before it counts as unanswered,
/// 224 ms at the shortest round trip.
const SOUGHT_RUNGS: usize = 3;

/// C `sequenceNoIsValid` (`caProto.h:128`): a datagram's VERSION header
/// carries a sequence number the server echoes.
const SEQUENCE_NO_IS_VALID: u16 = 1;

/// The search schedule before the ring: each early rung's period, in
/// round-trip estimates. libca's timers (`searchTimer.cpp:391-395`) up to
/// 4.096 s at the 32 ms floor, which then repeats: a name is searched every
/// 4.1 s from 4 s to 16.4 s after it was lost, where libca's own next timers
/// or the ring's tick would leave it alone for up to 18 s.
const EARLY_PERIODS: [u32; 11] = [1, 2, 4, 8, 16, 32, 64, 128, 128, 128, 128];

/// The recall rung's period in round trips, 1 s at the 32 ms floor. libca's
/// is 256, but its boost comes again from every timer whose round had an
/// answer, and this one once for all names of the ring.
const RECALL_PERIOD: u32 = 32;

/// The early rungs below the ring's `tick` at the round-trip floor, which the
/// ring's first tick would not beat.
fn early_rung_count(tick: Duration) -> usize {
    EARLY_PERIODS
        .iter()
        .take_while(|&&n| f64::from(n) * MIN_ROUND_TRIP_ESTIMATE_SECS < tick.as_secs_f64())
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

/// A position in an early rung's request list, first to last. An `Awaited` or
/// a `Sought` channel is owed one search that is not paced, for one lost with
/// it or opened in the same pass has just been answered; a channel some link
/// set waits for goes before any other. An `Again` one had its owed search in
/// vain, and the link set waits on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Place {
    Awaited(i64),
    Sought(i64),
    Again(i64),
    Paced(i64),
}

/// Where a pending search waits for its next SEARCH.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slot {
    /// In early rung `rung`'s request list (C `cs_searchReqPending<n>`): sent
    /// at one of the rung's next expiries. A boosted search is on the recall
    /// rung and in its `bucket` both.
    EarlyReq {
        rung: usize,
        place: Place,
        bucket: Option<usize>,
    },
    /// In early rung `rung`'s [`Round`] under `key`, sent at its last expiry
    /// (C `cs_searchRespPending<n>`).
    EarlyResp {
        rung: usize,
        key: i64,
        bucket: Option<usize>,
    },
    /// In `buckets[i]`: sent when the bucket tick reaches it.
    Bucket(usize),
    /// Held by the disconnect governor (C `cs_disconnGov`): in no bucket, so
    /// neither a bucket tick nor an early rung sends it, until the
    /// governor's next tick releases it as a new search
    /// ([`release_governed`]).
    Governed,
}

impl Slot {
    /// On a later rung or in the ring.
    fn is_past_the_first_rung(self) -> bool {
        match self {
            Self::EarlyReq { rung, .. } | Self::EarlyResp { rung, .. } => rung > 0,
            Self::Bucket(_) => true,
            Self::Governed => false,
        }
    }

    /// The ring's bucket that holds it.
    fn bucket(self) -> Option<usize> {
        match self {
            Self::EarlyReq { bucket, .. } | Self::EarlyResp { bucket, .. } => bucket,
            Self::Bucket(b) => Some(b),
            Self::Governed => None,
        }
    }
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
    /// controls retry-bucket escalation in [`escalated_due`]
    /// — each retry pushes the search forward by `min(attempt,
    /// nBuckets)` buckets, giving the 1 s, 2 s, 3 s, ..., 30 s
    /// pattern.
    attempt: u32,
    #[allow(dead_code)]
    last_attempt: Option<Instant>,
    /// [`SearchEngineState::seek`] asked for it, and it has yet to go to
    /// `unanswered`.
    sought: bool,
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
            sought: false,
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

/// The datagrams from one send round's first on that went out with it, C
/// `dgSeqNoAtTimerExpireBegin` / `End`, and when, C `timeAtLastSend`.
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
    fn round_trip(&self, of: Answers, now: Instant) -> Option<f64> {
        let sent = match of {
            Answers::Datagram(seq) => (self.seq_begin..=self.seq_end)
                .contains(&seq)
                .then_some(self.at),
            Answers::Unnumbered => Some(self.at),
            Answers::Circuit { up } => Some(self.at.max(up)),
        };
        sent.map(|sent| now.saturating_duration_since(sent).as_secs_f64())
    }

    /// Whether a reply naming no datagram can answer this round: the search
    /// was `last` sent by it.
    fn sent(&self, last: Option<Instant>, of: Answers) -> bool {
        match of {
            Answers::Datagram(_) => true,
            Answers::Unnumbered => last == Some(self.at),
            Answers::Circuit { up } => last.is_some_and(|last| last.max(up) == self.at.max(up)),
        }
    }
}

/// Which send a SEARCH reply answers.
#[derive(Clone, Copy)]
enum Answers {
    /// The datagram whose sequence number it echoes.
    Datagram(u32),
    /// One of a server that echoes none.
    Unnumbered,
    /// One over a name server's circuit. A search held while the circuit was
    /// dialled went out when it came up, not when its round did.
    Circuit { up: Instant },
}

/// A rung's period: [`EARLY_PERIODS`] round trips, at most the last early
/// rung's at the round-trip floor, or one round trip where that is longer, for
/// a shorter period ends every round before its answers. None is longer than
/// the ring's `tick`, where C's uncapped period can hold a search for minutes.
/// The recall rung, the one after the last early rung, has
/// [`RECALL_PERIOD`].
fn rung_period(index: usize, rtte: &RoundTripEstimate, tick: Duration) -> Duration {
    let last = early_rung_count(tick) - 1;
    let round_trips = f64::from(if index > last {
        RECALL_PERIOD
    } else {
        EARLY_PERIODS[index]
    });
    let slowest = (f64::from(EARLY_PERIODS[last]) * MIN_ROUND_TRIP_ESTIMATE_SECS)
        .max(rtte.get())
        .min(tick.as_secs_f64());
    crate::estdlib::duration_from_secs((round_trips * rtte.get()).min(slowest))
}

mod line {
    use std::collections::{BTreeMap, btree_map::Entry};
    use std::time::{Duration, Instant};

    use epics_base_rs::runtime::time::deadline_after;

    use super::Place;

    /// An early rung's request list, C `chanListReqPending`. Each paced cid
    /// keeps its cohort: the joins less than a tick after the cohort's first.
    /// The line is in join order, so a cohort's running count is how many
    /// paced ones stand ahead of its last member. An owed cid has no cohort.
    pub(super) struct RequestLine {
        cids: BTreeMap<Place, (u32, Option<Instant>)>,
        cohorts: BTreeMap<Instant, usize>,
    }

    impl RequestLine {
        pub(super) fn new() -> Self {
            Self {
                cids: BTreeMap::new(),
                cohorts: BTreeMap::new(),
            }
        }

        pub(super) fn is_empty(&self) -> bool {
            self.cids.is_empty()
        }

        #[cfg(test)]
        pub(super) fn cids(&self) -> impl Iterator<Item = u32> + '_ {
            self.cids.values().map(|&(cid, _)| cid)
        }

        pub(super) fn push_back(&mut self, key: i64, cid: u32, now: Instant, tick: Duration) {
            let cohort = match self.cohorts.last_key_value() {
                Some((&began, _)) if now < deadline_after(began, tick) => began,
                _ => now,
            };
            self.join(Place::Paced(key), cid, Some(cohort));
        }

        /// `cid` joins at the head, ahead of a first cohort that counts it.
        pub(super) fn push_ahead(&mut self, key: i64, cid: u32, now: Instant) {
            let cohort = self.cohorts.first_key_value().map_or(now, |(&c, _)| c);
            self.join(Place::Paced(key), cid, Some(cohort));
        }

        /// `cid` joins at `place`, in no cohort: owed a search, not paced.
        pub(super) fn push_owed(&mut self, place: Place, cid: u32) {
            self.join(place, cid, None);
        }

        fn join(&mut self, place: Place, cid: u32, cohort: Option<Instant>) {
            self.cids.insert(place, (cid, cohort));
            if let Some(cohort) = cohort {
                *self.cohorts.entry(cohort).or_default() += 1;
            }
        }

        /// Whether it holds a search that is not paced.
        pub(super) fn owes(&self) -> bool {
            let mut owed = self.cids.range(..Place::Paced(i64::MIN));
            owed.next().is_some()
        }

        /// The channels at [`Place::Again`].
        pub(super) fn again(&self) -> impl Iterator<Item = (Place, u32)> {
            let again = Place::Again(i64::MIN)..Place::Paced(i64::MIN);
            self.cids.range(again).map(|(&at, &(cid, _))| (at, cid))
        }

        /// The first in line, past those at [`Place::Again`] unless `again`.
        pub(super) fn front(&self, again: bool) -> Option<(Place, u32)> {
            let mut line = self.cids.range(..);
            if !again && let Some((&Place::Again(_), _)) = line.clone().next() {
                line = self.cids.range(Place::Paced(i64::MIN)..);
            }
            line.next().map(|(&at, &(cid, _))| (at, cid))
        }

        pub(super) fn remove(&mut self, place: Place) {
            if let Some((_, cohort)) = self.cids.remove(&place) {
                self.leave(cohort);
            }
        }

        fn leave(&mut self, cohort: Option<Instant>) {
            if let Some(cohort) = cohort
                && let Entry::Occupied(mut n) = self.cohorts.entry(cohort)
            {
                *n.get_mut() -= 1;
                if *n.get() == 0 {
                    n.remove();
                }
            }
        }

        /// The fewest paced searches an expiry arming `period` must send for
        /// every cohort to go within `window` of joining, each later expiry
        /// sending its own period's share of what is then left, at whatever
        /// period it arms.
        pub(super) fn floor(&self, now: Instant, period: Duration, window: Duration) -> usize {
            let mut ahead = 0usize;
            self.cohorts
                .iter()
                .map(|(&began, &n)| {
                    ahead += n;
                    let left = deadline_after(began, window).saturating_duration_since(now);
                    if left <= period {
                        ahead
                    } else {
                        (ahead as u128 * period.as_nanos()).div_ceil(left.as_nanos()) as usize
                    }
                })
                .max()
                .unwrap_or(0)
        }
    }
}

use line::RequestLine;

mod round {
    use std::collections::BTreeMap;
    use std::time::Instant;

    /// The searches a rung's last expiry sent, C `chanListRespPending`, each
    /// under its key in the list that says whether it waits for a reply: a
    /// count beside them could outlast the last one and block the rungs above
    /// for good. All leave by [`Self::remove`]. A paced one taken out before a
    /// reply to it counted is as if never sent here: the rest alone rate the
    /// round and end it.
    #[derive(Default)]
    pub(super) struct Round {
        owed: BTreeMap<i64, u32>,
        paced: BTreeMap<i64, u32>,
        /// These stay, the newest last: this client may drop the reply, else
        /// it takes the search out next.
        replied: Vec<(i64, u32)>,
        /// A reply to a paced one counted, C `searchResponses`.
        paced_answered: bool,
        /// A paced one was found by the reply to an earlier search: one that
        /// slow counts as none, as in C (`searchTimer.cpp:335-361`).
        paced_late: bool,
        /// The next round goes no earlier: the reply to a search it may repeat
        /// may be on the way.
        held_until: Option<Instant>,
        unrated: bool,
        /// The bytes its datagram has left, if it is one and went out at
        /// once, before the rung's period had let others join it.
        room: usize,
    }

    #[derive(PartialEq)]
    enum Was {
        Owed,
        Paced,
        Replied,
    }

    impl Round {
        fn remove(&mut self, key: i64) -> Option<(Was, u32)> {
            if let Some(cid) = self.owed.remove(&key) {
                return Some((Was::Owed, cid));
            }
            if let Some(cid) = self.paced.remove(&key) {
                return Some((Was::Paced, cid));
            }
            let place = self.replied.iter().rposition(|&(at, _)| at == key)?;
            Some((Was::Replied, self.replied.swap_remove(place).1))
        }

        pub(super) fn is_empty(&self) -> bool {
            self.owed.is_empty() && self.paced.is_empty() && self.replied.is_empty()
        }

        pub(super) fn is_answered(&self) -> bool {
            self.owed.is_empty() && self.paced_in_full()
        }

        fn paced_in_full(&self) -> bool {
            self.paced.is_empty() && !self.paced_late
        }

        /// Whether it waits for the reply to a search that was not paced.
        pub(super) fn owes(&self) -> bool {
            !self.owed.is_empty()
        }

        pub(super) fn held_until(&self) -> Option<Instant> {
            self.held_until
        }

        pub(super) fn hold_next(&mut self, until: Instant) {
            self.held_until = self.held_until.max(Some(until));
        }

        pub(super) fn send(&mut self, key: i64, cid: u32, paced: bool) {
            let list = if paced {
                &mut self.paced
            } else {
                &mut self.owed
            };
            list.insert(key, cid);
        }

        /// The first reply to the search at `key` counts, and says so.
        pub(super) fn reply(&mut self, key: i64) -> bool {
            let Some((was, cid)) = self.remove(key) else {
                return false;
            };
            self.paced_answered |= was == Was::Paced;
            self.replied.push((key, cid));
            was != Was::Replied
        }

        /// One unanswered may be asked again next: its reply can come until
        /// `answered_by`.
        pub(super) fn take_out(&mut self, key: i64, answered_by: Instant) {
            if matches!(self.remove(key), Some((Was::Owed | Was::Paced, _))) {
                self.hold_next(answered_by);
            }
        }

        /// Found by the reply to an earlier search.
        pub(super) fn take_late(&mut self, key: i64) {
            self.paced_late |= matches!(self.remove(key), Some((Was::Paced, _)));
        }

        pub(super) fn leave_room(&mut self, room: usize) {
            self.room = room;
        }

        pub(super) fn room(&self) -> usize {
            self.room
        }

        pub(super) fn leave_unrated(&mut self) {
            self.unrated = true;
            self.room = 0;
        }

        /// Whether every paced search was answered, if the round had one and
        /// is rated.
        pub(super) fn in_full(&self) -> Option<bool> {
            let paced = self.paced_answered || !self.paced_in_full();
            (paced && !self.unrated).then(|| self.paced_in_full())
        }

        pub(super) fn into_cids(mut self) -> impl DoubleEndedIterator<Item = u32> {
            self.paced.append(&mut self.owed);
            self.paced.extend(self.replied);
            self.paced.into_values()
        }
    }
}

use round::Round;

/// One of libca's search timers (`searchTimer.cpp`) below the ring's tick.
/// Its lists map a list position to a cid; the cid's [`PendingSearch::slot`]
/// names the list.
struct EarlyRung {
    req: RequestLine,
    round: Round,
    /// A period after the last round, or earlier per
    /// [`Self::restart_if_answered`].
    next_expiry: Instant,
    /// The last expiry's round.
    last: SendRound,
    frames_per_try: f64,
    frames_per_try_congest_thresh: f64,
    /// What the last round leaves unanswered goes to the recall rung and not
    /// to the ring: a beacon anomaly came after it was sent.
    recall: bool,
    /// Its next round goes at once: see [`Self::restart_if_answered`].
    at_once: bool,
}

impl EarlyRung {
    fn new(index: usize, rtte: &RoundTripEstimate, tick: Duration, now: Instant) -> Self {
        Self {
            req: RequestLine::new(),
            round: Round::default(),
            next_expiry: deadline_after(now, rung_period(index, rtte, tick)),
            last: SendRound::new(now),
            frames_per_try: INITIAL_TRIES_PER_FRAME,
            frames_per_try_congest_thresh: f64::MAX,
            recall: false,
            at_once: false,
        }
    }

    fn is_idle(&self) -> bool {
        self.req.is_empty() && self.round.is_empty()
    }

    /// Whether a search of it that is not paced is not over yet.
    fn owes(&self) -> bool {
        self.req.owes() || self.round.owes()
    }

    /// Expire now if channels wait and the last round is answered. C
    /// restarts its timer only when the completing reply lands while
    /// channels wait (`searchTimer.cpp:349-356`) and otherwise holds a later
    /// channel to the timer's phase, a period for each channel of a caller
    /// creating them one at a time; a round with a search lost still spaces the
    /// next by a period. [`Round::hold_next`] spaces it by a round trip, so a
    /// caller creating and clearing names nobody has sends no datagram for
    /// each.
    fn restart_if_answered(&mut self, now: Instant) {
        if self.req.is_empty() || !self.round.is_answered() {
            return;
        }
        let at = self.round.held_until().map_or(now, |until| until.max(now));
        self.next_expiry = self.next_expiry.min(at);
        self.at_once = true;
    }

    fn hold_next(&mut self, until: Instant) {
        self.round.hold_next(until);
        self.next_expiry = self.next_expiry.max(until);
    }

    /// Expire once the last round has had `round_trip` to be answered in.
    fn restart_after(&mut self, round_trip: Duration, now: Instant) {
        let answered_by = deadline_after(self.last.at, round_trip);
        self.next_expiry = self.next_expiry.min(answered_by.max(now));
    }

    /// Expire now. The round under way is not rated: the replies it lacks may
    /// be on the way.
    fn cut_short(&mut self, now: Instant) {
        self.round.leave_unrated();
        self.next_expiry = now;
    }

    /// End the round, rated by C `searchTimer::expire`'s congestion control
    /// (`searchTimer.cpp:209-238`): one answered in full doubles the frames per
    /// try up to the threshold and creeps past it; any loss halves the
    /// threshold and restarts from one frame.
    fn end_round(&mut self) -> Round {
        let round = std::mem::take(&mut self.round);
        if let Some(in_full) = round.in_full() {
            self.rate(in_full);
        }
        round
    }

    fn rate(&mut self, in_full: bool) {
        if in_full {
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
/// header, which [`SearchEngineState::number`] gives its sequence number.
struct Datagram {
    buf: Vec<u8>,
}

fn version_header(seq: u32) -> [u8; CaHeader::SIZE] {
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    version.data_type = SEQUENCE_NO_IS_VALID;
    version.cid = seq;
    version.to_bytes()
}

impl Datagram {
    fn new() -> Self {
        let mut buf = Vec::with_capacity(MAX_UDP_SEND);
        buf.extend_from_slice(&version_header(0));
        Self { buf }
    }

    fn is_empty(&self) -> bool {
        self.buf.len() <= CaHeader::SIZE
    }

    /// The bound of C `udpiiu::pushDatagramMsg`, except that an empty datagram
    /// takes any search, so one too long for `MAX_UDP_SEND` goes alone instead
    /// of stalling its rung.
    fn takes(&self, payload: &[u8]) -> bool {
        self.is_empty() || self.buf.len() + payload.len() <= MAX_UDP_SEND
    }
}

/// C `udpiiu::datagramFlush` (`udpiiu.cpp:1120-1141`): a datagram holding a
/// search is sent.
fn flush(frame: &mut Datagram, frames: &mut Vec<Datagram>) {
    if !frame.is_empty() {
        frames.push(std::mem::replace(frame, Datagram::new()));
    }
}

/// What sends a round. The later one holds the channels that have searched
/// longer.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Sender {
    Rung(usize),
    Ring,
}

/// One more search for `cid` goes out, whatever the number of destinations,
/// as libca's `ca_search_attempts` counts. Not [`PendingSearch::attempt`],
/// which starts over.
fn count_attempt(attempts: &SearchAttempts, cid: u32) {
    attempts
        .entry(cid)
        .or_insert_with(|| AtomicU32::new(0))
        .fetch_add(1, Ordering::Relaxed);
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
    /// By cid, the order the channels were made: whatever takes several from
    /// here at once lists them in it.
    pending: BTreeMap<u32, PendingSearch>,
    /// The sought channels gone unanswered, for the coordinator.
    unanswered: Vec<u32>,
    /// The early rungs, C `udpiiu::ppSearchTmr` below the ring's tick, and
    /// the recall rung last. That one holds what a beacon anomaly takes from
    /// the ring and what an answer boosts, thousands of dead names perhaps,
    /// which a search still on its early rungs must not queue behind.
    rungs: Vec<EarlyRung>,
    rtte: RoundTripEstimate,
    /// The ring's tick: a search whose next early rung would be as slow
    /// hands over to the ring.
    tick: Duration,
    next_tick: Instant,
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
    /// The last answer that boosts the ring. A search of the ring sent before
    /// it is sent once more.
    ring_answered: Option<Instant>,
    /// The last [`Self::boost_unasked_since`], and when it is owed another for
    /// what it left.
    ring_boosted: Option<Instant>,
    boost_due: Option<Instant>,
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
    /// just until first CREATE_CHAN ack: a slower second IOC replies
    /// after the connect handshake. Only `Cancel` clears it. Bounded at
    /// `MULTIPLY_DEFINED_RESOLVED_CAP` to cap memory.
    resolved: HashMap<u32, Resolved>,
    /// Kept apart from `resolved`, which a reconnect clears while a report
    /// may still wait for its callback.
    reports_under_way: ReportsUnderWay,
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
    /// as libca reports them all. A reply that comes while the channel has a
    /// report under way is only logged, and leaves its server unrecorded.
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
        let rungs = (0..=early_rung_count(tick))
            .map(|i| EarlyRung::new(i, &rtte, tick, now))
            .collect();
        Self {
            pending: BTreeMap::new(),
            unanswered: Vec::new(),
            rungs,
            rtte,
            tick,
            next_tick: deadline_after(now, tick),
            tail_key: 1,
            head_key: 0,
            ring: SearchRing::new(),
            current_bucket: 0,
            ring_last: SendRound::new(now),
            ring_answered: None,
            ring_boosted: None,
            boost_due: None,
            attempts,
            penalty: HashMap::new(),
            breakers: CircuitBreakerRegistry::new(),
            dgram_seq: 0,
            ignored_servers: super::epics_rs_client_ignore().into_iter().collect(),
            resolved: HashMap::new(),
            reports_under_way: ReportsUnderWay::default(),
            server_port: epics_base_rs::runtime::net::ca_server_port(),
        }
    }

    /// Take `cid` out of `pending` and out of the list that holds it.
    fn take_pending(&mut self, cid: u32, now: Instant) -> Option<PendingSearch> {
        let p = self.pending.remove(&cid)?;
        self.delist(cid, p.slot, now);
        Some(p)
    }

    /// Take `cid` out of the lists `slot` names.
    fn delist(&mut self, cid: u32, slot: Slot, now: Instant) {
        self.leave_rung(slot, now);
        if let Some(b) = slot.bucket() {
            self.ring.remove(cid, b);
        }
    }

    /// Out of the rung `slot` names, which may have waited for `slot`'s answer
    /// alone.
    fn leave_rung(&mut self, slot: Slot, now: Instant) {
        match slot {
            Slot::EarlyReq { rung, place, .. } => self.rungs[rung].req.remove(place),
            Slot::EarlyResp { rung, key, .. } => {
                let round_trip = rung_period(0, &self.rtte, self.tick);
                let r = &mut self.rungs[rung];
                r.round.take_out(key, deadline_after(r.last.at, round_trip));
                r.restart_if_answered(now);
            }
            Slot::Bucket(_) | Slot::Governed => {}
        }
    }

    /// C `searchTimer::installChannel`: `cid` joins the tail of early rung
    /// `rung`'s request list.
    fn install_early(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        let slot = self.line_up(rung, cid, now);
        self.rungs[rung].restart_if_answered(now);
        slot
    }

    fn line_up(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        let key = self.tail_key;
        self.tail_key += 1;
        self.rungs[rung].req.push_back(key, cid, now, self.tick);
        Slot::EarlyReq {
            rung,
            place: Place::Paced(key),
            bucket: None,
        }
    }

    /// [`Self::line_up`], at the list's head.
    fn line_up_ahead(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        self.head_key -= 1;
        let key = self.head_key;
        self.rungs[rung].req.push_ahead(key, cid, now);
        Slot::EarlyReq {
            rung,
            place: Place::Paced(key),
            bucket: None,
        }
    }

    /// [`Self::line_up`], owed a search at `place`.
    fn line_up_owed(&mut self, rung: usize, place: fn(i64) -> Place, cid: u32) -> Slot {
        let place = place(self.tail_key);
        self.tail_key += 1;
        self.rungs[rung].req.push_owed(place, cid);
        Slot::EarlyReq {
            rung,
            place,
            bucket: None,
        }
    }

    /// `cid` joins early rung `rung` and waits for its expiry, where the
    /// names lined up with it fill the datagrams. An idle rung starts its
    /// period over; C's timer runs on and can expire amid them.
    fn wait_on(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        self.start_if_idle(rung, now);
        self.line_up(rung, cid, now)
    }

    fn start_if_idle(&mut self, rung: usize, now: Instant) {
        let period = rung_period(rung, &self.rtte, self.tick);
        let r = &mut self.rungs[rung];
        if r.is_idle() {
            r.next_expiry = r.next_expiry.max(deadline_after(now, period));
        }
    }

    fn recall_rung(&self) -> usize {
        self.rungs.len() - 1
    }

    /// Put `cid`, in no list, on early rung `rung`, or in the ring when that
    /// rung is past the last.
    fn enlist_from(&mut self, rung: usize, cid: u32, now: Instant) -> Slot {
        if rung < self.recall_rung() {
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

    /// [`Self::relisted`], its ring escalation going on.
    fn in_slot(&mut self, cid: u32, slot: Slot) {
        if let Some(p) = self.pending.get_mut(&cid) {
            p.slot = slot;
        }
    }

    /// C `udpiiu::beaconAnomalyNotify` (`udpiiu.cpp:1201-1209`): the
    /// searches the ring holds move to the tail of the recall rung, in the
    /// order their channels were made, which the IOC that is back then opens
    /// them in, their escalation starting over, as C moves the channels of
    /// every timer above `beaconAnomalyTimerIndex` (8.192 s at the round-trip
    /// floor). Searches on the early rungs keep
    /// their places, as C's lower timers keep theirs, and governed ones stay
    /// governed. So does a round under way, for a booting server's beacons come
    /// 20 ms apart at first; what it leaves unanswered goes to the recall
    /// rung where it would enter the ring. A boosted search is on the recall
    /// rung already.
    #[cfg(ca_beacon_monitor)]
    fn beacon_anomaly(&mut self, now: Instant) {
        for rung in self.rungs_before_the_ring() {
            self.rungs[rung].recall = true;
        }
        let recall = self.recall_rung();
        let mut taken: Vec<u32> = (0..N_SEARCH_BUCKETS)
            .flat_map(|bucket| self.ring.take(bucket))
            .collect();
        taken.sort_unstable();
        for cid in taken {
            let slot = match self.pending[&cid].slot {
                Slot::EarlyReq { rung, place, .. } => Slot::EarlyReq {
                    rung,
                    place,
                    bucket: None,
                },
                Slot::EarlyResp { rung, key, .. } => Slot::EarlyResp {
                    rung,
                    key,
                    bucket: None,
                },
                Slot::Bucket(_) | Slot::Governed => self.install_early(recall, cid, now),
            };
            self.relisted(cid, slot);
        }
    }

    /// C `searchTimer::expire`'s boost (`searchTimer.cpp:138-146`): a search
    /// that had reached the ring was answered, so its server is there and may
    /// hold others of the ring. They join the tail of the recall rung in the
    /// order the ring would send them, once more than their turns: each keeps
    /// its bucket and its escalation, for among thousands of dead names every
    /// answer would otherwise start all of them over, and a name lost just
    /// then would queue behind them. One sent within a round trip is left, its
    /// reply may be on the way, and so is what the next answers of the same
    /// server would add within one of this boost: [`Self::expire_due`] boosts
    /// the ring again for them.
    fn boost_ring(&mut self, now: Instant) {
        self.ring_answered = Some(now);
        self.boost_unasked_since(now);
    }

    /// Boost the ring's searches last sent before [`Self::ring_answered`].
    fn boost_unasked_since(&mut self, now: Instant) {
        let period = rung_period(0, &self.rtte, self.tick);
        let within = |at: Instant| now.saturating_duration_since(at) < period;
        if let Some(last) = self.ring_boosted.filter(|&at| within(at)) {
            self.boost_due = Some(deadline_after(last, period));
            return;
        }
        self.ring_boosted = Some(now);
        self.boost_due = None;
        for k in 0..N_SEARCH_BUCKETS {
            let b = (self.current_bucket + k) % N_SEARCH_BUCKETS;
            let pending = &self.pending;
            let boosted = self.ring.boost(b, |cid| {
                let sent = pending[&cid].last_attempt;
                if sent >= self.ring_answered {
                    return true;
                }
                let under_way = sent.is_some_and(within);
                if under_way {
                    self.boost_due = Some(deadline_after(now, period));
                }
                under_way
            });
            for cid in boosted {
                self.line_up_boosted(cid, b, now);
            }
        }
        let recall = self.recall_rung();
        self.rungs[recall].restart_if_answered(now);
    }

    /// `cid`, boosted in the ring's `bucket`, joins the recall rung's line.
    fn line_up_boosted(&mut self, cid: u32, bucket: usize, now: Instant) {
        let Slot::EarlyReq { rung, place, .. } = self.line_up(self.recall_rung(), cid, now) else {
            unreachable!("line_up returns a place in a request list");
        };
        let bucket = Some(bucket);
        self.in_slot(
            cid,
            Slot::EarlyReq {
                rung,
                place,
                bucket,
            },
        );
    }

    /// The boosted searches of `bucket` leave the recall rung, sent there or
    /// not: `bucket`'s tick, now due, sends them. Those past what it may send
    /// stay on the rung, due in the next bucket.
    fn end_boosts(&mut self, bucket: usize, now: Instant) {
        let (ended, put_off) = self.ring.end_boosts(bucket);
        for cid in ended {
            self.leave_rung(self.pending[&cid].slot, now);
            self.in_slot(cid, Slot::Bucket(bucket));
        }
        for cid in put_off {
            if let Some(Slot::EarlyReq { bucket: b, .. } | Slot::EarlyResp { bucket: b, .. }) =
                self.pending.get_mut(&cid).map(|p| &mut p.slot)
            {
                *b = Some((bucket + 1) % N_SEARCH_BUCKETS);
            }
        }
    }

    /// The rungs whose unanswered searches enter the ring: the last early one
    /// and the recall rung.
    fn rungs_before_the_ring(&self) -> std::ops::Range<usize> {
        self.recall_rung() - 1..self.rungs.len()
    }

    /// A name server that was away is back and has seen none of the waiting
    /// searches: they go to the tail of the first rung, which paces them, in
    /// the order the channels were made. The awaited ones are not paced, as
    /// [`Self::seek`] has it. Those on it keep their places, and governed ones
    /// stay governed.
    fn search_anew(&mut self, now: Instant) {
        let waiting: Vec<(u32, Slot, bool)> = self
            .pending
            .iter()
            .filter(|(_, p)| p.slot.is_past_the_first_rung())
            .map(|(&cid, p)| (cid, p.slot, p.sought))
            .collect();
        for (cid, slot, sought) in waiting {
            self.delist(cid, slot, now);
            if sought {
                let slot = self.line_up_owed(0, Place::Awaited, cid);
                self.rungs[0].restart_if_answered(now);
                self.relisted(cid, slot);
            } else {
                self.climb_to(0, cid, now);
            }
        }
    }

    /// A server answered one of the group these channels are of, a lost circuit
    /// or a pass of links: they go to the head of the first rung's line, ahead
    /// of names nobody may have, and out at once, for [`Self::fill`] does not
    /// pace them. One just sent goes to the head of the second rung's instead,
    /// for its next expiry. The awaited ones go first, those asked for first
    /// ahead, and stay unpaced on the first [`SOUGHT_RUNGS`], for a link set
    /// waits for their answer. The silent ones then go to `unanswered`, and the
    /// governed ones, which are not searched for now, at once.
    fn seek(&mut self, Ask { awaited, rest }: Ask, now: Instant) {
        let period = rung_period(0, &self.rtte, self.tick);
        for cid in &awaited {
            if let Some(p) = self.pending.get_mut(cid) {
                p.sought = p.slot != Slot::Governed;
                if !p.sought {
                    self.unanswered.push(*cid);
                }
            }
        }
        let mut owed = false;
        let at =
            |cids: Vec<u32>, place: fn(i64) -> Place| cids.into_iter().map(move |c| (c, place));
        for (cid, place) in at(awaited, Place::Awaited).chain(at(rest, Place::Sought)) {
            let Some(p) = self.pending.get(&cid) else {
                continue;
            };
            let slot = p.slot;
            let lined_up = match slot {
                Slot::EarlyReq {
                    rung: 0, place: at, ..
                } if at < place(self.tail_key) => continue,
                Slot::EarlyReq { rung: 0, .. } => true,
                _ if slot.is_past_the_first_rung() => false,
                _ => continue,
            };
            // Until then the reply to its last search may be on the way.
            let answered_by = p
                .last_attempt
                .map(|at| deadline_after(at, period))
                .filter(|&at| at > now && !lined_up);
            self.delist(cid, slot, now);
            let rung = usize::from(answered_by.is_some());
            owed |= rung == 0;
            self.start_if_idle(rung, now);
            if let Some(at) = answered_by {
                self.rungs[rung].hold_next(at);
            }
            let slot = self.line_up_owed(rung, place, cid);
            self.relisted(cid, slot);
        }
        if owed {
            self.rungs[0].cut_short(now);
        }
    }

    /// When the earliest rung holding a channel expires, or a boost is due.
    fn next_due(&self) -> Option<Instant> {
        self.rungs
            .iter()
            .filter(|r| !r.is_idle())
            .map(|r| r.next_expiry)
            .chain(self.boost_due)
            .min()
    }

    /// When [`Self::run_due`] next has something to do.
    fn next_run(&self) -> Instant {
        self.next_due()
            .map_or(self.next_tick, |due| due.min(self.next_tick))
    }

    /// All that is due at `now`: the ring's tick, the boost and the rungs'
    /// expiries. Returns the datagrams to send. What goes out together is run
    /// together, for only then can it be put in one order.
    fn run_due(&mut self, now: Instant) -> Vec<Vec<u8>> {
        if self.next_tick > now {
            return self.expire_due(now);
        }
        self.next_tick = deadline_after(self.next_tick, self.tick);
        self.run_tick(now)
    }

    /// The boost due, and every due rung's expiry. Returns the datagrams to
    /// send.
    fn expire_due(&mut self, now: Instant) -> Vec<Vec<u8>> {
        self.boost_if_due(now);
        let rounds = self.expire_due_rungs(now);
        self.number(rounds)
    }

    /// The ring's tick, and [`Self::expire_due`]. The boost comes first: what
    /// it takes from the bucket now due, [`Self::end_boosts`] gives back.
    fn run_tick(&mut self, now: Instant) -> Vec<Vec<u8>> {
        self.penalty.retain(|_, entry| entry.until > now);
        self.boost_if_due(now);
        self.end_boosts(self.current_bucket, now);
        let mut rounds = self.expire_into_the_ring(now);
        rounds.extend(self.expire_due_rungs(now));
        rounds.push((Sender::Ring, self.send_bucket(now)));
        self.number(rounds)
    }

    fn boost_if_due(&mut self, now: Instant) {
        if self.boost_due.is_some_and(|due| due <= now) {
            self.boost_unasked_since(now);
        }
    }

    /// Every due rung's expiry, earliest first as C's timer queue runs them.
    fn expire_due_rungs(&mut self, now: Instant) -> Vec<(Sender, Vec<Datagram>)> {
        let mut rounds = Vec::new();
        while let Some(rung) = (0..self.rungs.len())
            .filter(|&i| !self.rungs[i].is_idle() && self.rungs[i].next_expiry <= now)
            .min_by_key(|&i| self.rungs[i].next_expiry)
        {
            rounds.push((Sender::Rung(rung), self.fill(rung, now)));
        }
        rounds
    }

    /// The datagrams of `rounds`, all sent now, in the order they go out: the
    /// ring's first and the higher rungs' next, for their channels have
    /// searched longer, and an IOC that is back has them opened in the order it
    /// is asked for them. They are numbered in that order, for a server that
    /// answers several at once echoes the last one's number. Any up to the
    /// last of them times the round trip of every round.
    fn number(&mut self, mut rounds: Vec<(Sender, Vec<Datagram>)>) -> Vec<Vec<u8>> {
        rounds.sort_by_key(|&(sender, _)| std::cmp::Reverse(sender));
        let mut sent = Vec::new();
        let mut senders = Vec::new();
        for (sender, frames) in rounds {
            senders.push((sender, self.dgram_seq.wrapping_add(1)));
            for mut frame in frames {
                self.dgram_seq = self.dgram_seq.wrapping_add(1);
                frame.buf[..CaHeader::SIZE].copy_from_slice(&version_header(self.dgram_seq));
                sent.push(frame.buf);
            }
        }
        for (sender, seq_begin) in senders {
            let last = match sender {
                Sender::Rung(rung) => &mut self.rungs[rung].last,
                Sender::Ring => &mut self.ring_last,
            };
            last.seq_begin = seq_begin;
            last.seq_end = self.dgram_seq;
        }
        sent
    }

    /// C `udpiiu::noSearchRespNotify`: the searches of `rung`'s last round that
    /// nothing answered climb a rung, or enter the ring from the last one, or
    /// after a beacon anomaly go to the recall rung. A boosted one is in the
    /// ring still, and boosted still if the ring was answered since.
    fn climb_unanswered(&mut self, rung: usize, now: Instant) {
        let recall = std::mem::take(&mut self.rungs[rung].recall);
        let round = self.rungs[rung].end_round();
        if recall && rung < self.recall_rung() {
            return self.recall_ahead(round, now);
        }
        let mut again = false;
        let waits = !recall && self.has_room_for_the_next(rung, &round);
        let mut waiting = Vec::new();
        for cid in round.into_cids() {
            if let Some(p) = self.pending.get(&cid)
                && let Some(b) = p.slot.bucket()
            {
                if p.last_attempt < self.ring_answered {
                    self.line_up_boosted(cid, b, now);
                } else {
                    let b = self.ring.end_boost(cid, b);
                    self.in_slot(cid, Slot::Bucket(b));
                }
                continue;
            }
            let sought = self.pending.get(&cid).is_some_and(|p| p.sought);
            if waits && !sought {
                waiting.push(cid);
                continue;
            }
            let slot = if recall {
                self.line_up(rung, cid, now)
            } else if sought && rung + 1 < SOUGHT_RUNGS {
                again = true;
                self.line_up_owed(rung + 1, Place::Again, cid)
            } else {
                self.enlist_from(rung + 1, cid, now)
            };
            self.relisted(cid, slot);
            if sought && rung + 1 >= SOUGHT_RUNGS {
                self.count_unanswered(cid);
            }
        }
        for cid in waiting.into_iter().rev() {
            let slot = self.line_up_ahead(rung, cid, now);
            self.relisted(cid, slot);
        }
        if again && !self.rungs[..=rung].iter().any(EarlyRung::owes) {
            self.rungs[rung + 1].restart_if_answered(now);
        }
    }

    /// Whether `round`, sent at once, has room for the first in line: its
    /// unanswered ones then wait for those behind and go on with them. A
    /// period ahead on every rung they would get another bucket of the ring.
    fn has_room_for_the_next(&self, rung: usize, round: &Round) -> bool {
        let next = self.rungs[rung].req.front(false);
        next.and_then(|(_, cid)| self.pending.get(&cid))
            .is_some_and(|p| p.search_payload.len() <= round.room())
    }

    fn count_unanswered(&mut self, cid: u32) {
        if let Some(p) = self.pending.get_mut(&cid) {
            p.sought = false;
            self.unanswered.push(cid);
        }
    }

    /// Whether those at [`Place::Again`] on `rung` go now: once no lower rung
    /// has a search that is not paced, and if one round takes them all. More
    /// are paced and count as unanswered, so a client asking for many names
    /// nobody has sends the servers no more than their first searches at once.
    fn may_ask_again(&mut self, rung: usize, now: Instant) -> bool {
        if self.rungs[..rung].iter().any(EarlyRung::owes) {
            return false;
        }
        let again: Vec<_> = self.rungs[rung].req.again().collect();
        let sizes = again.iter().filter_map(|(_, cid)| self.pending.get(cid));
        let bytes: usize = sizes.map(|p| p.search_payload.len()).sum();
        if bytes > MAX_TRIES_PER_FRAME as usize * (MAX_UDP_SEND - CaHeader::SIZE) {
            for (place, cid) in again {
                self.rungs[rung].req.remove(place);
                let slot = self.line_up(rung, cid, now);
                self.relisted(cid, slot);
                self.count_unanswered(cid);
            }
        }
        true
    }

    /// What the last early rung's `round` leaves goes to the head of the recall
    /// rung, ahead of the ring's dead names, and is sent as soon as its round
    /// has had a round trip. On their own rung they would hold up a name
    /// climbing to it.
    fn recall_ahead(&mut self, round: Round, now: Instant) {
        if round.is_empty() {
            return;
        }
        let rung = self.recall_rung();
        for cid in round.into_cids().rev() {
            let slot = self.line_up_ahead(rung, cid, now);
            self.relisted(cid, slot);
        }
        let period = rung_period(0, &self.rtte, self.tick);
        self.rungs[rung].restart_after(period, now);
    }

    /// The ring's tick expires a rung before the ring early when its round went
    /// out a round trip or longer ago: a search of it waits for the tick alone,
    /// not for the rung's expiry and then a tick.
    fn expire_into_the_ring(&mut self, now: Instant) -> Vec<(Sender, Vec<Datagram>)> {
        let mut rounds = Vec::new();
        for rung in self.rungs_before_the_ring() {
            let r = &self.rungs[rung];
            let sent = now.saturating_duration_since(r.last.at);
            if !r.round.is_empty() && sent >= rung_period(0, &self.rtte, self.tick) {
                rounds.push((Sender::Rung(rung), self.fill(rung, now)));
            }
        }
        rounds
    }

    /// The tick's bucket: each search in it is sent and re-armed into a later
    /// bucket by pvxs's `nSearch+1` escalation (`tickSearch`, line 1193-1196):
    ///
    /// ```text
    /// next = (idx + min(attempt, nBuckets)) % nBuckets
    /// ```
    ///
    /// so its first retry comes a tick later, the second two after that, and
    /// so on up to a full ring. pvxs's 10-bucket holdoff is for
    /// `Channel::Connecting` drops only, never for this cadence.
    ///
    /// The re-arm goes through [`SearchRing::insert`], as a search entering
    /// the ring does: one due in a bucket that holds a fifteenth of the ring,
    /// or 100, spills to the next.
    fn send_bucket(&mut self, now: Instant) -> Vec<Datagram> {
        let current = self.current_bucket;
        let mut frames = Vec::new();
        let mut frame = Datagram::new();
        for cid in self.ring.take(current) {
            let Some(p) = self.pending.get_mut(&cid) else {
                continue;
            };
            if !frame.takes(&p.search_payload) {
                flush(&mut frame, &mut frames);
            }
            frame.buf.extend_from_slice(&p.search_payload);
            p.last_attempt = Some(now);
            p.attempt = p.attempt.saturating_add(1);
            p.slot = Slot::Bucket(self.ring.insert(cid, escalated_due(current, p.attempt)));
            count_attempt(&self.attempts, cid);
        }
        flush(&mut frame, &mut frames);
        self.current_bucket = (current + 1) % N_SEARCH_BUCKETS;
        self.ring_last.at = now;
        frames
    }

    /// C `searchTimer::expire` (`searchTimer.cpp:132-292`): the unanswered
    /// channels climb a rung, or hand over to the ring from the last one; the
    /// round is rated; and the waiting channels are packed into datagrams, the
    /// rest staying in line. This alone sizes a round. Paced channels open at
    /// most `frames_per_try` datagrams, or as many as [`RequestLine::floor`]
    /// needs to send every search within the ring's window of joining the rung;
    /// owed ones open theirs beside them, up to [`MAX_TRIES_PER_FRAME`] in all;
    /// rungs due together send a round each.
    /// Returns the datagrams to send, yet to be numbered.
    fn fill(&mut self, rung: usize, now: Instant) -> Vec<Datagram> {
        let period = rung_period(rung, &self.rtte, self.tick);
        let window = self.tick * RING_SPILL_WINDOW as u32;
        self.climb_unanswered(rung, now);
        self.rungs[rung].next_expiry = deadline_after(now, period);
        let again = self.may_ask_again(rung, now);

        let Self {
            pending,
            rungs,
            tail_key,
            attempts,
            ..
        } = self;
        let r = &mut rungs[rung];
        let floor = r.req.floor(now, period, window);
        let mut frames = Vec::new();
        let mut frame = Datagram::new();
        let (mut paced_frames, mut paced_searches) = (0u32, 0usize);
        while let Some((place, cid)) = r.req.front(again) {
            let Some(p) = pending.get_mut(&cid) else {
                r.req.remove(place);
                continue;
            };
            let bucket = p.slot.bucket();
            let paced = matches!(place, Place::Paced(_));
            if !frame.takes(&p.search_payload) {
                flush(&mut frame, &mut frames);
            }
            if frame.is_empty() {
                let within = (frames.len() as f64) < MAX_TRIES_PER_FRAME
                    && (!paced || f64::from(paced_frames) < r.frames_per_try);
                if !within && !(paced && paced_searches < floor) {
                    break;
                }
                paced_frames += u32::from(paced);
            }
            r.req.remove(place);
            frame.buf.extend_from_slice(&p.search_payload);
            paced_searches += usize::from(paced);
            let key = *tail_key;
            *tail_key += 1;
            r.round.send(key, cid, paced);
            p.slot = Slot::EarlyResp { rung, key, bucket };
            p.last_attempt = Some(now);
            count_attempt(attempts, cid);
        }
        flush(&mut frame, &mut frames);
        if std::mem::take(&mut r.at_once)
            && let [frame] = &frames[..]
        {
            r.round
                .leave_room(MAX_UDP_SEND.saturating_sub(frame.buf.len()));
        }
        r.last.at = now;
        frames
    }

    /// C `uninstallChanDueToSuccessfulSearchResponse` (`udpiiu.cpp:1211-1226`,
    /// `searchTimer.cpp:323-361`): a reply resolving its search. One to a ring
    /// search echoing the ring's last datagrams, or echoing none if they were
    /// the last to ask for it, times the round trip, boosted since or not; one
    /// to a search on a rung counts as
    /// [`Self::count_reply`] says. A governed search, in no timer, times
    /// nothing. One to a search in the ring, or a step before it, boosts the
    /// ring.
    fn take_found(&mut self, cid: u32, of: Answers, now: Instant) -> Option<PendingSearch> {
        let p = self.pending.get(&cid)?;
        let slot = p.slot;
        if matches!(
            slot,
            Slot::Bucket(_)
                | Slot::EarlyReq {
                    bucket: Some(_),
                    ..
                }
        ) {
            if self.ring_last.sent(p.last_attempt, of)
                && let Some(measured) = self.ring_last.round_trip(of, now)
            {
                self.rtte.update(measured);
            }
        } else if !self.count_reply(cid, of, now)
            && let Slot::EarlyResp { rung, key, .. } = slot
        {
            self.rungs[rung].round.take_late(key);
        }
        let found = self.take_pending(cid, now);
        let boosts = match slot {
            Slot::EarlyReq { rung, .. } | Slot::EarlyResp { rung, .. } => {
                self.rungs_before_the_ring().contains(&rung)
            }
            Slot::Bucket(_) => true,
            Slot::Governed => false,
        };
        if boosts {
            self.boost_ring(now);
        }
        found
    }

    /// A reply to `cid`'s search on a rung, found or dropped. One echoing a
    /// datagram of the round that sent the search, or echoing none, times the
    /// round trip and counts toward the round (`searchTimer.cpp:335-361`),
    /// one echoing a later datagram only counts, and the one completing a
    /// fully answered round sends the rung's waiting channels at once. A
    /// dropped reply, from a server in the penalty box, behind an open breaker
    /// or on `EPICS_RS_CLIENT_IGNORE`, counts too: it came back, and C, which
    /// drops none, counts every one.
    /// Only a search sent in the round counts, and once, so a round never
    /// counts more replies than searches.
    fn count_reply(&mut self, cid: u32, of: Answers, now: Instant) -> bool {
        let Some(Slot::EarlyResp { rung, key, .. }) = self.pending.get(&cid).map(|p| p.slot) else {
            return false;
        };
        let r = &mut self.rungs[rung];
        // A server answering several datagrams at once echoes the last one's
        // number (C `cas_send_dg_msg`), which another rung may have sent since.
        let round = SendRound {
            seq_end: self.dgram_seq,
            ..r.last
        };
        if round.round_trip(of, now).is_none() || !r.round.reply(key) {
            return false;
        }
        if let Some(measured) = r.last.round_trip(of, now) {
            self.rtte.update(measured);
        }
        self.rungs[rung].restart_if_answered(now);
        true
    }

    /// Remove a channel entirely (Cancel, channel drop).
    fn remove_channel(&mut self, cid: u32, now: Instant) {
        self.take_pending(cid, now);
        self.attempts.remove(&cid);
        // drop the multiply-defined tracker only on Cancel /
        // channel destruction. A new CREATE_CHAN for the same cid
        // (which only happens via reuse after cancel) is a fresh
        // lifecycle. NOT cleared on `Connected`
        // alone — that path calls `mark_connected`, so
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
        // coordinator's `Connected` path can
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
/// field can outlive the socket it describes: `dests` holds UDP SEARCH
/// destinations (CA never opens a TCP circuit to an `EPICS_CA_ADDR_LIST`
/// entry — only `EPICS_CA_NAME_SERVERS` entries get one), `send_errors`
/// keys the libca `_lastError` suppression by those same destinations, and
/// `prev_drops_per_iface` keys the `SO_RXQ_OVFL` transition log by the
/// address of the socket that received the datagram. None of the three
/// survives the socket's absence.
pub(super) struct UdpTransport {
    socket: SearchUdpSocket,
    dests: SearchDests,
    /// Per-destination last UDP send-error kind. Mirrors libca cae597d
    /// (`udpiiu::SearchDestUDP::_lastError`): a persistent sendto()
    /// failure (e.g. firewall, unreachable broadcast) repeats at search
    /// rate (~30 ms) and would otherwise spam logs. We log on first
    /// occurrence, on errno change, and on recovery; suppress repeats.
    send_errors: HashMap<SocketAddr, std::io::ErrorKind>,
    /// `SO_RXQ_OVFL` counters, logged on transitions only, keyed by the
    /// receiving socket's `iface_ip`: `0.0.0.0` for the wildcard socket.
    prev_drops_per_iface: HashMap<Ipv4Addr, u32>,
}

/// How the search engine reaches servers.
///
/// These are two transports, not "a socket, optionally". Every UDP-only
/// piece of state lives inside the variant that owns the sockets, and every
/// UDP operation is a method on this type — so "a UDP socket is bound" and
/// "the arm that reads it is armed" are the same match rather than two facts
/// that can disagree. It mirrors the PVA client's `SearchTransport`.
///
/// The configuration that needs the second variant is C's documented
/// TCP-only name resolution mode (`modules/ca/src/client/CAref.html:515-520`):
/// `EPICS_CA_NAME_SERVERS` set, `EPICS_CA_ADDR_LIST` empty and
/// `EPICS_CA_AUTO_ADDR_LIST=NO`, on every backend.
pub(super) enum SearchTransport {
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
    /// The client's start binds it, so a failure is `CaClient::new`'s, as C's
    /// is `ca_context_create`'s (`udpiiu.cpp:174-182`, `:253-261`).
    pub(super) fn bind_udp(dests: SearchDests) -> std::io::Result<Self> {
        let socket = SearchUdpSocket::bind_ephemeral(true, "CAC-UDP", CAC_UDP_PRIORITY)?;
        // Larger receive buffer absorbs multi-PV SEARCH response bursts.
        let _ = socket.set_recv_buffer_size(256 * 1024);
        // Apply `EPICS_CA_MCAST_TTL` (epics-base 3.16, f2a1834d). Affects
        // outgoing packets only when the destination falls in 224.0.0.0/4;
        // setting it unconditionally is safe and lets sites that
        // multicast SEARCH across routed segments raise the TTL via env.
        let _ = socket.set_multicast_ttl_v4(epics_base_rs::runtime::net::ca_mcast_ttl());
        // pvxs `client.cpp` parity (commit a064677e3625): opt every
        // SEARCH socket into SO_RXQ_OVFL so a sustained reply backlog
        // (slow main-loop, undersized SO_RCVBUF, mass-disconnect storm)
        // surfaces as a debug log instead of silent reply loss. No-op on
        // non-Linux. Failure is logged at trace and ignored — the
        // counter is diagnostic-only.
        if let Err(e) = socket.enable_so_rxq_ovfl() {
            tracing::trace!(
                target: "epics_ca_rs::client::search",
                error = %e,
                "SO_RXQ_OVFL enable on the SEARCH socket failed (non-fatal)"
            );
        }
        Ok(Self::Udp(Box::new(UdpTransport {
            socket,
            dests,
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
            Self::Udp(u) => u.dests.add(addr),
            Self::NameServersOnly => {
                let _ = addr;
                log_dropped_udp_mutation("AddAddress");
            }
        }
    }

    #[cfg(all(feature = "client", tokio_backend))]
    fn scanned(&mut self, backend: usize, addrs: Vec<SocketAddr>) {
        match self {
            Self::Udp(u) => u.dests.scanned(backend, addrs),
            Self::NameServersOnly => log_dropped_udp_mutation("Scanned"),
        }
    }

    #[cfg(all(feature = "client", tokio_backend))]
    fn discovery(&mut self, backend: usize, event: &crate::discovery::DiscoveryEvent) {
        match self {
            Self::Udp(u) => u.dests.discovery(backend, event),
            Self::NameServersOnly => log_dropped_udp_mutation("Discovery"),
        }
    }

    /// Replace the whole UDP SEARCH destination list — libca
    /// `configureChannelAccessAddressList` (`iocinf.cpp:166`).
    fn set_address_list(&mut self, list: Vec<SocketAddr>) {
        match self {
            Self::Udp(u) => u.dests.set(list),
            Self::NameServersOnly => {
                let _ = list;
                log_dropped_udp_mutation("SetAddressList");
            }
        }
    }

    /// `select!` arm: the next SEARCH reply datagram, with the address and
    /// the kernel drop counter of the socket that received it.
    ///
    /// Parks forever without a UDP transport — the degradation shape the
    /// PVA client's optional beacon socket already used, and the reason the
    /// arm needs no `if` of its own.
    ///
    /// An `EPICS_CA_ADDR_LIST` host name whose lookup ends meanwhile gets its
    /// address here, where the engine waits.
    async fn recv(&mut self, buf: &mut [u8]) -> std::io::Result<SearchDatagram> {
        match self {
            Self::Udp(u) => {
                let UdpTransport { socket, dests, .. } = &mut **u;
                loop {
                    tokio::select! {
                        datagram = socket.recv(buf) => return datagram,
                        () = dests.looked_up() => {}
                    }
                }
            }
            Self::NameServersOnly => {
                let _ = buf;
                std::future::pending().await
            }
        }
    }

    /// Record a receiving socket's `SO_RXQ_OVFL` counter and log the
    /// transitions — pvxs `udp_collector.cpp:55-67` logs at debug on
    /// `prev != current && current != 0`.
    ///
    /// `iface_ip` is `None` on a backend that reports no drop counter.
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
                        "CA client SEARCH socket buffer overflow"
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
    async fn fanout(&mut self, frame: &[u8]) {
        match self {
            Self::Udp(u) => {
                // Split-borrow so the per-destination error-suppression map can
                // be updated while the socket is borrowed for the send.
                let UdpTransport {
                    socket,
                    dests,
                    send_errors,
                    ..
                } = &mut **u;
                for dest in dests.current() {
                    send_with_fanout(socket, frame, *dest, send_errors).await;
                }
            }
            Self::NameServersOnly => {
                let _ = frame;
            }
        }
    }

    /// Look every host name in `EPICS_CA_ADDR_LIST` up again; [`Self::recv`]
    /// takes the answers. No-op without a UDP transport — the names are of
    /// UDP destinations.
    fn look_up_hosts(&mut self) {
        match self {
            Self::Udp(u) => u.dests.look_up_hosts(),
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

    /// The current UDP SEARCH destinations. Empty for
    /// [`Self::NameServersOnly`], which has none by construction.
    #[cfg(test)]
    fn dests(&mut self) -> &[SocketAddr] {
        match self {
            Self::NameServersOnly => &[],
            Self::Udp(u) => u.dests.current(),
        }
    }
}

// ---------------------------------------------------------------------------
// Main entry point
// ---------------------------------------------------------------------------

/// The ordinary client engine: SEARCH over `transport`, the socket
/// [`SearchTransport::bind_udp`] bound, and additionally over any
/// `EPICS_CA_NAME_SERVERS` TCP circuits.
///
/// Available on every backend: [`name_servers_only_search_engine`] resolves
/// a PV only if its server is named in `EPICS_CA_NAME_SERVERS`, never one
/// reachable by broadcast alone (design §4.5).
pub(crate) async fn run_search_engine(
    reactor: epics_base_rs::runtime::task::Reactor,
    transport: SearchTransport,
    name_servers: NameServers,
    request_rx: mpsc::UnboundedReceiver<SearchRequest>,
    response_tx: mpsc::UnboundedSender<SearchResponse>,
    attempts: SearchAttempts,
) {
    let normal_tick = normal_tick_for(resolve_max_search_period_secs());
    run_engine(
        reactor,
        transport,
        name_servers,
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
    name_servers: NameServers,
    request_rx: mpsc::UnboundedReceiver<SearchRequest>,
    response_tx: mpsc::UnboundedSender<SearchResponse>,
    attempts: SearchAttempts,
) -> epics_base_rs::error::CaResult<impl std::future::Future<Output = ()> + Send + 'static> {
    let normal_tick = normal_tick_for(resolve_max_search_period_secs());
    let transport = SearchTransport::name_servers_only(&name_servers.entries)?;
    Ok(run_engine(
        reactor,
        transport,
        name_servers,
        request_rx,
        response_tx,
        attempts,
        normal_tick,
    ))
}

/// The `EPICS_CA_NAME_SERVERS` circuits an engine opens.
pub(crate) struct NameServers {
    entries: Vec<super::AddrEntry>,
    client: NameClient,
}

/// The client a name server's circuit is of: the identity it announces and
/// the `EPICS_CA_CONN_TMO` it runs on, as C's read `cac::pUserName` and
/// `cac::connTMO`.
#[derive(Clone)]
struct NameClient {
    identity: NameServerIdentity,
    conn_tmo: Duration,
}

impl NameServers {
    pub(crate) fn new(
        entries: Vec<super::AddrEntry>,
        identity: super::types::ClientIdentitySlot,
        conn_tmo: Duration,
    ) -> Self {
        let account = identity.read().user.clone();
        Self {
            entries,
            client: NameClient {
                identity: NameServerIdentity {
                    current: identity,
                    account,
                },
                conn_tmo,
            },
        }
    }
}

/// Who a client says it is to a name server.
#[derive(Clone)]
struct NameServerIdentity {
    current: super::types::ClientIdentitySlot,
    /// The user name the client started with.
    account: Vec<u8>,
}

impl NameServerIdentity {
    /// The client's current identity. A capability token is not for a
    /// name-service circuit, which is never under TLS: the account stands in
    /// for it.
    fn announced(&self) -> super::types::ClientIdentity {
        let mut identity = self.current.read().clone();
        if identity.user.starts_with(b"cap:") {
            identity.user.clone_from(&self.account);
        }
        identity
    }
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
    // Each task keeps a circuit to its name server while channels search and
    // forwards outgoing search bytes to its TCP socket. Incoming responses are
    // queued via tcp_response_tx for the main loop's handle_tcp_response.
    let (tcp_response_tx, mut tcp_response_rx) = mpsc::unbounded_channel::<ParsedDatagram>();
    // Launchpad bug #739789: while a name server's TCP socket is
    // unresponsive, an unbounded queue piles up the per-tick search
    // frames (each ~MAX_UDP_SEND bytes) until memory runs out. A
    // bounded mpsc drops them to a stuck peer instead. Cap is
    // per-nameserver, not global. Override via
    // EPICS_CA_NAMESERVER_QUEUE_DEPTH; default 256 is large enough to
    // ride out a few-second TCP stall without observable search loss
    // and small enough to bound RSS at a few MB worst-case.
    let ns_queue_cap = epics_base_rs::runtime::env::get_lossy("EPICS_CA_NAMESERVER_QUEUE_DEPTH")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(256)
        .max(8);
    let mut nameserver_send_txs: Vec<mpsc::Sender<Vec<u8>>> = Vec::new();
    let (searching, searching_rx) = tokio::sync::watch::channel(false);
    let came_back = std::sync::Arc::new(tokio::sync::Notify::new());
    let NameServers { entries, client } = name_servers;
    for entry in entries {
        let (tx, rx) = mpsc::channel::<Vec<u8>>(ns_queue_cap);
        nameserver_send_txs.push(tx);
        let resp_tx = tcp_response_tx.clone();
        let engine = EngineLink {
            searching: searching_rx.clone(),
            came_back: came_back.clone(),
        };
        reactor.spawn(run_nameserver_connection(
            reactor.clone(),
            entry,
            client.clone(),
            rx,
            resp_tx,
            engine,
        ));
    }

    let mut state = SearchEngineState::with_attempts(attempts, normal_tick.get(), Instant::now());
    let mut recv_buf = [0u8; 65536];

    // Follows the host names in `EPICS_CA_ADDR_LIST` whose IOC moves. The
    // default of `EPICS_CA_DNS_REFRESH_SECS`, 60 s, balances responsiveness
    // against DNS load.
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
        searching.send_if_modified(|was| {
            let is = !state.pending.is_empty();
            std::mem::replace(was, is) != is
        });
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
                transport.note_drops(meta.iface_ip, meta.drops);
                handle_udp_response(&mut state, &recv_buf[..meta.n], meta.src, &response_tx);
            }

            tcp_dgram = tcp_response_rx.recv() => {
                let Some((bytes, src, circuit, _unhandled)) = tcp_dgram else { continue };
                // same ordering guarantee as the UDP arm — drain
                // queued `SearchRequest`s (notably `Schedule{Reconnect}`)
                // so a stale `resolved` entry cannot survive into the
                // multiply-defined check for this nameserver reply.
                drain_pending_requests(&mut state, &mut transport, &mut request_rx);
                // TCP nameserver path uses the libca-equivalent
                // SEARCH-reply contract (no per-reply VERSION header).
                handle_tcp_response(&mut state, &bytes, src, circuit, &response_tx);
            }

            () = came_back.notified() => state.search_anew(Instant::now()),

            _ = sleep_until_due(Some(state.next_run())) => {
                for frame in state.run_due(Instant::now()) {
                    transport.fanout(&frame).await;
                    for ns_tx in &nameserver_send_txs {
                        ns_try_send(ns_tx, frame.clone());
                    }
                }
            }

            _ = governor.tick() => release_governed(&mut state, Instant::now()),

            _ = dns_refresh.tick() => {
                transport.look_up_hosts();
            }
        }
        for cid in state.unanswered.drain(..) {
            let _ = response_tx.send(SearchResponse::Unanswered { cid });
        }
    }
}

/// Until `due`, or forever without one.
pub(super) async fn sleep_until_due(due: Option<Instant>) {
    match due {
        Some(due) => {
            epics_base_rs::runtime::task::sleep(due.saturating_duration_since(Instant::now()))
                .await;
        }
        None => std::future::pending().await,
    }
}

/// What a name server's task and the engine tell each other besides searches
/// and replies.
struct EngineLink {
    /// Whether any channel is searching. Closed once the engine is gone.
    searching: tokio::sync::watch::Receiver<bool>,
    /// Told when a name server that was away answers again, for
    /// [`SearchEngineState::search_anew`].
    came_back: std::sync::Arc<tokio::sync::Notify>,
}

const FIRST_REDIAL_PAUSE: Duration = Duration::from_secs(1);

/// One name server's replies on their way to the engine. Its circuit is not
/// read while the engine has any left to handle, so TCP holds a server back
/// that answers faster, as C's receive thread does by handling what it read
/// before it reads on.
#[derive(Clone)]
struct NameReplies {
    engine: mpsc::UnboundedSender<ParsedDatagram>,
    unhandled: tokio::sync::watch::Sender<()>,
}

/// Held with a batch of replies until the engine has handled it.
type Unhandled = tokio::sync::watch::Receiver<()>;

impl NameReplies {
    fn new(engine: mpsc::UnboundedSender<ParsedDatagram>) -> Self {
        Self {
            engine,
            unhandled: tokio::sync::watch::Sender::new(()),
        }
    }

    /// Give the engine a batch of whole messages. `false` once it is gone.
    fn hand_on(&self, batch: &[u8], addr: SocketAddr, circuit: NameCircuit) -> bool {
        batch.is_empty()
            || self
                .engine
                .send((batch.to_vec(), addr, circuit, self.unhandled.subscribe()))
                .is_ok()
    }

    /// Whether the engine has replies left to handle, C
    /// `tcpiiu::receiveThreadIsBusy`.
    fn waiting(&self) -> bool {
        !self.unhandled.is_closed()
    }

    async fn handled(&self) {
        self.unhandled.closed().await;
    }
}

/// Whether a server sends `cmmd` only as an answer: not VERSION, which it
/// sends to every circuit unasked, nor what a peer that speaks no CA sends.
fn answers(cmmd: u16) -> bool {
    matches!(
        cmmd,
        CA_PROTO_SEARCH | CA_PROTO_NOT_FOUND | CA_PROTO_ECHO | CA_PROTO_READ_SYNC
    )
}

/// The pause before the next dial; `last` is the one before it, if the name
/// server has not answered since.
fn redial_pause(last: Option<Duration>, conn_tmo: Duration) -> Duration {
    last.map_or(FIRST_REDIAL_PAUSE, |last| last.saturating_mul(2))
        .min(conn_tmo)
}

/// Long-lived task: keep a TCP circuit to one name server while channels
/// search, forward outgoing search bytes from `outgoing_rx`, and feed parsed
/// response frames into `response_tx`.
///
/// This is libca's name-service circuit (`tcpiiu::isNameService()`). The first
/// dial is at the start (`cac::cac`, `cac.cpp:262-282`), and a connect has no
/// deadline but the OS's.
///
/// Four deliberate differences from C.
/// - C dials again at the next search once a circuit ended
///   (`SearchDestTCP::searchRequest`, `tcpiiu.cpp:2163-2187`), up to
///   `EPICS_CA_MAX_SEARCH_PERIOD` later, and `EPICS_CA_CONN_TMO` after a dial
///   that failed (`tcpRecvThread::connect`, `tcpiiu.cpp:606-661`). Here only
///   the pause decides, whatever ended the circuit or the dial: it starts at
///   [`FIRST_REDIAL_PAUSE`] and doubles up to `EPICS_CA_CONN_TMO` until the
///   name server answers ([`answers`]), so an IOC that restarts is found soon
///   and one that accepts and drops is left alone.
/// - With no channel searching it does not dial, where C retries for ever.
/// - The searches made since a circuit the name server answered on wait for the
///   next. When it had been away instead, its first answer, which an echo asks
///   for, has the engine search again for every waiting channel
///   ([`EngineLink::came_back`]); C sends a channel's search at its next
///   round. The replies to the held ones time the round trip from when the
///   circuit came up ([`Answers::Circuit`]).
/// - Every dial looks the entry's host name up again
///   ([`dial_addr`](super::AddrEntry::dial_addr)), where C keeps the address it
///   resolved at startup and loses a name server that moves behind its name
///   (epics-base#488).
async fn run_nameserver_connection(
    reactor: epics_base_rs::runtime::task::Reactor,
    mut entry: super::AddrEntry,
    client: NameClient,
    outgoing_rx: mpsc::Receiver<Vec<u8>>,
    response_tx: mpsc::UnboundedSender<ParsedDatagram>,
    mut engine: EngineLink,
) {
    let conn_tmo = client.conn_tmo;
    let mut queue = NameQueue::new(outgoing_rx);
    let replies = NameReplies::new(response_tx);
    // The last pause taken since the name server answered.
    let mut paused: Option<Duration> = None;
    // Whether the last dial went unanswered. The searches made in the pause are
    // dropped then: the engine makes them again at the first answer.
    let mut away = false;
    loop {
        let Some(addr) = queue.holding(entry.dial_addr()).await else {
            return;
        };
        // The client's one dial (`transport::dial_ca`), which is also what
        // decides the transport: on a target with no reactor this circuit
        // comes up on the same two pump threads an upstream circuit does. The
        // receive-queue probe it returns belongs to libca's flow control,
        // which is a property of a *data* circuit — a name-service circuit
        // carries only SEARCH and its reply, so it is dropped here rather than
        // threaded through the inline reader below.
        let dial = super::transport::dial_ca(addr, conn_tmo);
        let Some(dialled) = queue.holding(dial).await else {
            return;
        };
        let end = match dialled {
            // The watchdog arrives with the halves — see
            // `transport::CircuitWatchdog`. This circuit is retired on the same
            // `echo_idle_secs(conn_tmo) + ECHO_TIMEOUT_SECS` bound a data
            // circuit is, because it is the same rule object, not a second copy
            // of the rule.
            Ok((stream, _bytes_pending_in_os)) => {
                serve_nameserver_circuit(
                    &reactor,
                    addr,
                    super::transport::split_circuit(stream, conn_tmo),
                    &client,
                    &mut queue,
                    &replies,
                    away.then(|| engine.came_back.clone()),
                )
                .await
            }
            // `dial_ca` already logged the OS error.
            Err(_) => NameserverCircuitEnd::Unanswered,
        };
        away = match end {
            NameserverCircuitEnd::Shutdown => return,
            NameserverCircuitEnd::Answered => {
                paused = None;
                false
            }
            NameserverCircuitEnd::Unanswered => true,
        };
        let pause = redial_pause(paused, conn_tmo);
        paused = Some(pause);
        tracing::debug!(
            target: "epics_ca_rs::client::search",
            nameserver = %addr,
            answered = !away,
            pause_secs = pause.as_secs_f64(),
            "EPICS_CA_NAME_SERVERS circuit over; dialled again after the pause"
        );
        let pausing = epics_base_rs::runtime::task::sleep(pause);
        if queue.holding(pausing).await.is_none() {
            return;
        }
        if away || !*engine.searching.borrow() {
            queue.drop_waiting();
        }
        let wanted = engine.searching.wait_for(|searching| *searching);
        if !matches!(queue.holding(wanted).await, Some(Ok(_))) {
            return;
        }
    }
}

/// The searches the engine has for one name server.
struct NameQueue {
    outgoing_rx: mpsc::Receiver<Vec<u8>>,
    /// Those a dial is owed, sent before any other on its circuit.
    held: VecDeque<Vec<u8>>,
}

impl NameQueue {
    fn new(outgoing_rx: mpsc::Receiver<Vec<u8>>) -> Self {
        Self {
            outgoing_rx,
            held: VecDeque::new(),
        }
    }

    /// The next one to send. `None` once the engine is gone.
    async fn next(&mut self) -> Option<Vec<u8>> {
        match self.held.pop_front() {
            Some(frame) => Some(frame),
            None => self.outgoing_rx.recv().await,
        }
    }

    fn drop_waiting(&mut self) {
        self.held.clear();
        while self.outgoing_rx.try_recv().is_ok() {}
    }

    /// `wait`, holding the searches made meanwhile, up to the queue's own
    /// depth. `None` once the engine is gone.
    async fn holding<T>(&mut self, wait: impl std::future::Future<Output = T>) -> Option<T> {
        let mut wait = std::pin::pin!(wait);
        loop {
            tokio::select! {
                out = &mut wait => return Some(out),
                search = self.outgoing_rx.recv() => {
                    let search = search?;
                    if self.held.len() < self.outgoing_rx.max_capacity() {
                        self.held.push_back(search);
                    }
                }
            }
        }
    }
}

/// How long a circuit that can send no more is still read, for the replies
/// that are in it: as long as a probe's answer gets. C waits 30 s
/// (`tcpiiu.cpp:205-215`).
const LAST_REPLIES: Duration = Duration::from_secs(5);

/// Why a name-service circuit ended, and therefore how long to pause.
enum NameserverCircuitEnd {
    /// The outgoing channel closed: the client is shutting down and no sender
    /// can ever appear again.
    Shutdown,
    /// The name server had answered ([`answers`]), if only with part of a
    /// message, when the circuit went — the watchdog retired it, a half failed,
    /// or the peer sent a frame this client will not parse.
    Answered,
    /// As `Answered`, but it had not answered.
    Unanswered,
}

/// Serve one dialled name-service circuit until it ends.
///
/// **This function is the circuit's lifetime.** Both halves and the
/// [`CircuitWatchdog`](super::transport::CircuitWatchdog) are locals of it, so
/// returning releases the descriptor — there is no reachable state in which the
/// watchdog has retired the circuit and the socket is still open. That is why
/// the wait for the next dial lives in the caller: written here it would hold
/// the send half through the pause, which on a hosted build (`into_split`,
/// no shutdown-on-reader-drop) keeps the connection ESTABLISHED after the peer
/// was declared unresponsive, and on the blocking backend keeps the descriptor
/// allocated after `ReaderPumpGuard` has already shut the socket down.
///
/// `came_back`, given when the name server had been away, is told of its first
/// answer.
///
/// The data circuit gets the same guarantee from a different owner:
/// `transport::close::store`'s pumps' `CircuitDeathGuard` reports the first half
/// to exit, and the transport manager drops the whole `ServerConnection`, which
/// aborts the other half.
async fn serve_nameserver_circuit<R, W>(
    reactor: &epics_base_rs::runtime::task::Reactor,
    addr: SocketAddr,
    (mut reader, mut writer, mut watchdog): (R, W, super::transport::CircuitWatchdog),
    client: &NameClient,
    queue: &mut NameQueue,
    replies: &NameReplies,
    mut came_back: Option<std::sync::Arc<tokio::sync::Notify>>,
) -> NameserverCircuitEnd
where
    R: tokio::io::AsyncRead + Unpin + Send + 'static,
    W: tokio::io::AsyncWrite + Unpin,
{
    let up = Instant::now();
    let conn_tmo = client.conn_tmo;
    // Send initial VERSION + HOST_NAME + CLIENT_NAME so the nameserver
    // accepts our search frames (mirrors transport.rs handshake).
    // libca handshake order (`tcpiiu.cpp:755-762`):
    // VERSION → CLIENT_NAME → HOST_NAME. Mirror exactly.
    let mut handshake = Vec::new();
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    handshake.extend_from_slice(&version.to_bytes());
    // Never `ClientIdentity::from_os` here: a slow name service would hold
    // every circuit this thread runs.
    let identity = client.identity.announced();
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
        return NameserverCircuitEnd::Unanswered;
    }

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
    let answered = std::sync::Arc::new(std::sync::OnceLock::new());
    let first_answer = answered.clone();
    let to_engine = replies.clone();
    let mut read_task = reactor.spawn(async move {
        let _reader_alive = reader_alive;
        // Since when the engine has replies left to handle: none is read then.
        let mut held_since = Some(epics_base_rs::runtime::task::Instant::now());
        // The end of the watchdog's period, and for how long in that period
        // the circuit was not read. That time does not count: the answer may
        // be behind the replies not read yet. C restarts a period that ends
        // while its receive thread is busy (`tcpRecvWatchdog.cpp:54-57`).
        let mut not_read = (watchdog.expiry(), Duration::ZERO);
        let mut accumulated = BytesMut::new();
        // What the message at the head of `accumulated` still lacks, as on
        // the data circuit.
        let mut awaiting = 0usize;
        // The client's one receive-side body limit
        // (`transport::RecvBodyPolicy`), shared with the upstream
        // circuit's `read_loop`. C applies `processIncoming`'s
        // over-`EPICS_CA_MAX_ARRAY_BYTES` ignore-and-drain to a
        // name-service `tcpiiu` exactly as to a data one. Without it,
        // with `EPICS_CA_AUTO_ARRAY_BYTES=NO` one 24-byte extended
        // header from a misbehaving name server would grow
        // `accumulated` toward the announced 4 GiB while the data
        // circuit refused the same frame.
        let mut body_policy = super::transport::RecvBodyPolicy::new();
        // libca `tcpiiu::minorProtocolVersion` of a name-service circuit:
        // 11 until its VERSION, as `cac::cac` creates it (`cac.cpp:269-276`).
        // C's redial (`tcpiiu.cpp:2168-2172`) starts at 0 and sends no search
        // until VERSION; every dial here sends them at once, as the first does.
        let mut circuit = NameCircuit { minor: 11, up };
        loop {
            watchdog.note_iteration();
            // No room even to read: the circuit ends, as the data circuit's
            // does (`tcpiiu.cpp:580-586`), and the name server is redialled.
            if !body_policy.make_room(addr, &mut accumulated, &mut awaiting) {
                break;
            }
            tokio::select! {
                // In this order: a deadline is acted on only when there was
                // nothing to read, since the probe's answer may be in it.
                biased;
                () = to_engine.handled(), if held_since.is_some() => {
                    if not_read.0 != watchdog.expiry() {
                        not_read = (watchdog.expiry(), Duration::ZERO);
                    }
                    if let Some(since) = held_since.take() {
                        not_read.1 = not_read.1.saturating_add(since.elapsed());
                    }
                    continue;
                }
                Some(notice) = stall_rx.recv() => {
                    let frame = super::transport::ProbeFrame::for_minor(circuit.minor);
                    notice.heed(&mut watchdog, frame, &echo_tx);
                    continue;
                }
                // Rebuilt each iteration like the data circuit's, and safe
                // for the same reason: nothing lives in the read future
                // between polls, and rustls hands back buffered plaintext
                // even when the socket poll is `Pending`. See the matching
                // note in `transport.rs::read_loop` for the two sources.
                read_result = reader.read_buf(&mut accumulated), if held_since.is_none() => {
                    if let Ok(0) | Err(_) = read_result {
                        break;
                    }
                }
                () = async {
                    watchdog.due().await;
                    if let (Some(end), not_read) = not_read
                        && watchdog.expiry() == Some(end)
                    {
                        epics_base_rs::runtime::task::sleep_until(
                            epics_base_rs::runtime::task::deadline_after(end, not_read),
                        )
                        .await;
                    }
                }, if watchdog.is_armed() && held_since.is_none() => {
                    let frame = super::transport::ProbeFrame::for_minor(circuit.minor);
                    // What the pump did since the look at its notices above
                    // still counts: C takes both under one mutex.
                    let due = watchdog.expiry();
                    while let Ok(notice) = stall_rx.try_recv() {
                        notice.heed(&mut watchdog, frame, &echo_tx);
                    }
                    if watchdog.expiry() != due {
                        continue;
                    }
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
                            // branch.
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
            }
            held_since = Some(epics_base_rs::runtime::task::Instant::now());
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
            // have are definitively malformed": a bad prefix left at the
            // head of `accumulated` would be re-parsed after every read,
            // wedging the circuit. C client
            // `tcpiiu.cpp::processIncoming:1197-1202` returns `false` on
            // a misaligned payload — the surrounding tcpiiu shuts the
            // connection. We mirror by exiting the outer read loop,
            // which drops the read_task and lets the reconnect path
            // rebuild.
            let mut bad_frame = None;
            let mut probe = None;
            loop {
                let head = &accumulated[consumed..];
                if let Some(&cmmd) = head.first_chunk()
                    && answers(u16::from_be_bytes(cmmd))
                {
                    let _ = first_answer.set(());
                    if let Some(came_back) = came_back.take() {
                        came_back.notify_one();
                    }
                }
                match super::transport::next_frame(head) {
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
                            if !to_engine.hand_on(&accumulated[..consumed], addr, circuit) {
                                return;
                            }
                            accumulated.advance(consumed);
                            consumed = 0;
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
                            let frame = super::transport::ProbeFrame::for_minor(circuit.minor);
                            if matches!(
                                watchdog.probe_answered(frame),
                                super::transport::ProbeAnswer::Late
                            ) {
                                probe = Some(frame);
                            }
                        }
                        // `versionRespNotify` (`tcpiiu.cpp:2196-2199`): the
                        // replies before this VERSION go out under the old
                        // minor, so each batch carries one minor.
                        if hdr.cmmd == CA_PROTO_VERSION {
                            if !to_engine.hand_on(&accumulated[..consumed], addr, circuit) {
                                return;
                            }
                            accumulated.advance(consumed);
                            consumed = 0;
                            circuit.minor = declared_minor(&hdr);
                            // A server that drops every circuit greets too:
                            // ask it for an answer. Without one a circuit that
                            // ends unsearched would count as `Unanswered`.
                            if first_answer.get().is_none() {
                                let frame = super::transport::ProbeFrame::for_minor(circuit.minor);
                                probe = Some(frame);
                            }
                        }
                        consumed += msg_size;
                    }
                }
            }
            if !to_engine.hand_on(&accumulated[..consumed], addr, circuit) {
                return;
            }
            accumulated.advance(consumed);
            if let Some(frame) = probe {
                let _ = echo_tx.send(frame);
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
        replies,
        stall_warned: false,
    };
    'pump: loop {
        tokio::select! {
            msg = queue.next() => {
                let Some(bytes) = msg else {
                    shutdown = true;
                    break 'pump;
                };
                if !pump_send(&mut writer, &bytes, conn_tmo, &mut watch, &mut reader_gone).await {
                    break 'pump;
                }
            }
            probe = echo_rx.recv() => {
                // The reader's watchdog asked for a probe.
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
    drop((writer, echo_rx));
    // What this circuit did not take is not replayed. The searches made from
    // here on are the next one's.
    queue.drop_waiting();
    let read_out = if shutdown {
        None
    } else {
        let last_replies = async {
            tokio::select! {
                _ = &mut read_task => true,
                () = replies.engine.closed() => false,
                () = epics_base_rs::runtime::task::sleep(LAST_REPLIES) => false,
            }
        };
        queue.holding(last_replies).await
    };
    if read_out != Some(true) {
        read_task.abort();
        let _ = read_task.await;
    }
    match read_out {
        None => NameserverCircuitEnd::Shutdown,
        Some(_) if answered.get().is_some() => NameserverCircuitEnd::Answered,
        Some(_) => NameserverCircuitEnd::Unanswered,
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

impl PumpNotice {
    /// C `recvDog.sendTimeoutNotify` and `sendBacklogProgressNotify`
    /// (`tcpRecvWatchdog.cpp:174-214`), as on the data circuit, but without the
    /// transition's cancel: this circuit is retired on the watchdog's verdict
    /// rather than held unresponsive, so a cancelled watchdog would hold a dead
    /// name server forever.
    fn heed(
        self,
        watchdog: &mut super::transport::CircuitWatchdog,
        frame: super::transport::ProbeFrame,
        echo_tx: &mpsc::UnboundedSender<super::transport::ProbeFrame>,
    ) {
        match self {
            Self::Stalled => {
                if watchdog.send_timeout(frame) {
                    let _ = echo_tx.send(frame);
                }
            }
            Self::BacklogMoved => watchdog.send_backlog_progress(),
        }
    }
}

/// The name-service pump's answers to `send_on_circuit`. A name server has
/// no `connectedList` to move, so C falls through the marking block in
/// `unresponsiveCircuitNotify` (`tcpiiu.cpp:922-940`) and there is nothing to
/// mark here: the stall goes to the reader's watchdog and one warning to the
/// log.
struct PumpWatch<'a> {
    addr: SocketAddr,
    notices: &'a mpsc::UnboundedSender<PumpNotice>,
    replies: &'a NameReplies,
    stall_warned: bool,
}

impl super::transport::SendWatch for PumpWatch<'_> {
    fn stalled(&mut self) -> super::transport::OnStall {
        // C `tcpSendWatchdog::expire` (`tcpSendWatchdog.cpp:46-50`): it is
        // our reader that holds the name server back.
        if self.replies.waiting() {
            return super::transport::OnStall::Resume;
        }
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
/// inline (they need mutable access to the transport's destinations, which
/// `handle_request` doesn't have) and delegates everything else.
fn handle_request_or_addr(
    state: &mut SearchEngineState,
    transport: &mut SearchTransport,
    req: SearchRequest,
) {
    match req {
        SearchRequest::AddAddress(addr) => transport.add_address(addr),
        #[cfg(all(feature = "client", tokio_backend))]
        SearchRequest::Scanned { backend, addrs } => transport.scanned(backend, addrs),
        #[cfg(all(feature = "client", tokio_backend))]
        SearchRequest::Discovery { backend, event } => transport.discovery(backend, &event),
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
            state.remove_channel(cid, now);

            // A new or reconnecting channel starts on the first early rung,
            // as C's `installNewChannel` puts it on the first timer; it
            // reaches the ring only if the early rungs go unanswered.
            let slot = match reason {
                _ if governed => Slot::Governed,
                SearchReason::Initial | SearchReason::Reconnect => state.enlist_from(0, cid, now),
                SearchReason::Link => state.wait_on(0, cid, now),
                SearchReason::Refused | SearchReason::Undialable => Slot::Governed,
            };
            state
                .pending
                .insert(cid, PendingSearch::new(cid, pv_name, slot));
        }

        SearchRequest::Cancel { cid } => state.remove_channel(cid, now),
        SearchRequest::Seek(ask) => state.seek(ask, now),

        #[cfg(ca_beacon_monitor)]
        SearchRequest::BeaconAnomaly => state.beacon_anomaly(now),

        SearchRequest::Connected { cid, server_addr } => {
            // take this cid out of the *search* state
            // (pending, its rung or bucket, attempts) but KEEP the
            // multiply-defined `resolved` entry so a late SEARCH
            // reply from a second IOC announcing the same PV
            // still triggers ECA_DBLCHNL. libca
            // `cac.cpp:621-641` runs the duplicate-detect for
            // the connected-channel lifetime, not just until
            // first CREATE_CHAN ack.
            state.take_pending(cid, now);
            state.attempts.remove(&cid);
            state.mark_connected(cid);
            state.penalty.remove(&server_addr);
            state.breakers.record_success(server_addr);
        }

        SearchRequest::DialFailed { server_addr } => {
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
        // Address-list variants are intercepted by
        // `handle_request_or_addr` before they reach this match.
        // Defensive no-op so adding new variants doesn't crash if
        // future code paths plumb them straight to handle_request.
        SearchRequest::AddAddress(_) | SearchRequest::SetAddressList(_) => {}
        #[cfg(all(feature = "client", tokio_backend))]
        SearchRequest::Scanned { .. } | SearchRequest::Discovery { .. } => {}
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

/// A reply over a name server's circuit carries no minor of its own
/// (`rsrv/camessage.c::search_reply_tcp`), and says where the server is by
/// [`ReplyLayout::NameServer`].
fn handle_tcp_response(
    state: &mut SearchEngineState,
    data: &[u8],
    src: SocketAddr,
    circuit: NameCircuit,
    response_tx: &mpsc::UnboundedSender<SearchResponse>,
) {
    handle_search_response(state, data, src, ReplyMinor::Circuit(circuit), response_tx);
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
    Circuit(NameCircuit),
}

impl ReplyMinor {
    /// The reply's minor and the layout its fields follow.
    fn read(self, hdr: &CaHeader, body: &[u8]) -> (u16, ReplyLayout) {
        match self {
            Self::Payload => {
                let minor = match body.get(..2) {
                    Some(b) if hdr.postsize >= 4 => u16::from_be_bytes([b[0], b[1]]),
                    _ => CA_UKN_MINOR_VERSION,
                };
                (minor, ReplyLayout::for_minor(minor))
            }
            Self::Circuit(circuit) => (circuit.minor, ReplyLayout::NameServer),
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
    /// A name server's reply, the same at every minor: without a server
    /// address it means the name server itself, at the address and port of its
    /// circuit, whatever `m_dataType` says. libca does so for ~0 alone
    /// (`tcpiiu.cpp:2201-2220`) and would dial 0.0.0.0 for a 0.
    NameServer,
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
            Self::NameServer | Self::V48 | Self::V45 | Self::Pre45 => (u16::MAX, 0),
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
            Self::NameServer | Self::V48 if hdr.cid != 0 && hdr.cid != u32::MAX => SocketAddr::new(
                std::net::IpAddr::V4(Ipv4Addr::from(hdr.cid.to_be_bytes())),
                hdr.data_type,
            ),
            Self::NameServer => src,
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
    let mut answers = match reply_minor {
        // C `udpiiu::postMsg` forgets the last datagram's sequence number.
        ReplyMinor::Payload => Answers::Unnumbered,
        ReplyMinor::Circuit(NameCircuit { up, .. }) => Answers::Circuit { up },
    };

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
                    answers = Answers::Datagram(hdr.cid);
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
                        state.count_reply(cid, answers, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                }
                if let std::net::IpAddr::V4(v4) = src.ip() {
                    if state.ignored_servers.contains(&v4) {
                        state.count_reply(cid, answers, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                }

                // multiply-defined-PV detection runs
                // BEFORE the penalty / breaker gates. libca
                // `cac.cpp:589-659` runs this check on
                // every SEARCH reply for a known cid with no per-
                // server filtering and no seq-number gating between:
                // behind those gates, a flaky/penalized duplicate
                // server's reply would be discarded unreported, exactly
                // when the diagnostic matters most. Emit
                // does not consume any reply state, so it is safe to
                // fire even on stale/penalized datagrams. Note:
                // resolved entries live past `Connected`
                // for the channel's connected lifetime.
                if let Some(resolved) = state.resolved.get_mut(&cid) {
                    if resolved.server != server_addr && !resolved.reported.contains(&server_addr) {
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
                        if let Some(under_way) = state.reports_under_way.start(cid) {
                            if resolved.reported.len() < MULTIPLY_DEFINED_REPORTED_CAP {
                                resolved.reported.push(server_addr);
                            }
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
                                under_way,
                            });
                        }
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
                    state.count_reply(cid, answers, recv_time);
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
                        state.count_reply(cid, answers, recv_time);
                        offset += CaHeader::SIZE + align8(hdr.postsize as usize);
                        continue;
                    }
                    let pv_name = p.pv_name.clone();
                    state.take_found(cid, answers, recv_time);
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

/// Drop-on-full helper for nameserver TCP send queues. Mirrors libca
/// behavior under TCP stall: bounded queue, drop excess, log + bump
/// the metric so operators can see queue pressure. Lp #739789.
fn ns_try_send(ns_tx: &mpsc::Sender<Vec<u8>>, frame: Vec<u8>) {
    use epics_base_rs::runtime::sync::mpsc::error::TrySendError;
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
    // bad TCP response.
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

    fn name_servers(entries: Vec<crate::client::AddrEntry>, conn_tmo: Duration) -> NameServers {
        let identity = crate::client::types::ClientIdentity::from_os();
        let identity = std::sync::Arc::new(parking_lot::RwLock::new(identity));
        NameServers::new(entries, identity, conn_tmo)
    }

    fn name_client(conn_tmo: Duration) -> NameClient {
        name_servers(vec![], conn_tmo).client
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
    /// `normal_tick` is the consumer: `tick = period / N_SEARCH_BUCKETS`.
    #[test]
    fn ex_r2_max_search_period_matches_c_default_and_lower_bound() {
        if own_process::rerun_with_env(&[("EPICS_CA_MAX_SEARCH_PERIOD", None)]) {
            return;
        }

        // Unset → documented C default of 300 s. tick = 300/30 = 10 s.
        assert_eq!(
            resolve_max_search_period_secs(),
            300.0,
            "unset env must default to C's 300 s"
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
    /// In epics-rs the nameserver-send channel is bounded via
    /// `EPICS_CA_NAMESERVER_QUEUE_DEPTH` (default 256), and
    /// `ns_try_send` drops the frame instead of blocking or queuing.
    /// This test exercises the helper directly: with a 2-slot channel
    /// and no consumer, the third send must drop.
    #[epics_macros_rs::epics_test]
    async fn nameserver_queue_drops_when_full_no_leak() {
        let (tx, mut rx) = mpsc::channel(2);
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
        let (tx, rx) = mpsc::channel(2);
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
                state.take_found(cid, Answers::Datagram(seq), now);
            }
        }
    }

    impl SearchEngineState {
        /// The expiry of `rung` alone.
        fn expire(&mut self, rung: usize, now: Instant) -> Vec<Vec<u8>> {
            let frames = self.fill(rung, now);
            self.number(vec![(Sender::Rung(rung), frames)])
        }
    }

    /// The ring's tick at `now`: each datagram's sequence number and cids.
    fn tick_frames(state: &mut SearchEngineState, now: Instant) -> Vec<(u32, Vec<u32>)> {
        state.run_tick(now).iter().map(|f| searches(f)).collect()
    }

    /// The ring's tick at `now`: the cids it searched.
    fn tick_cids(state: &mut SearchEngineState, now: Instant) -> Vec<u32> {
        cids(tick_frames(state, now))
    }

    fn cids(frames: Vec<(u32, Vec<u32>)>) -> Vec<u32> {
        frames.into_iter().flat_map(|(_, cids)| cids).collect()
    }

    const LAST_RUNG: usize = EARLY_PERIODS.len() - 1;
    const RECALL_RUNG: usize = LAST_RUNG + 1;

    /// The engine on a clock of its own, nothing answering.
    struct Run {
        clock: Instant,
    }

    impl Run {
        fn new(state: &mut SearchEngineState, t0: Instant) -> Self {
            state.next_tick = deadline_after(t0, state.tick);
            Self { clock: t0 }
        }

        /// When [`Self::step`] runs next.
        fn next_at(&self, state: &SearchEngineState) -> Instant {
            self.clock.max(state.next_run())
        }

        /// Runs what is due next: the cids it searched.
        fn step(&mut self, state: &mut SearchEngineState) -> Vec<u32> {
            cids(self.step_frames(state))
        }

        /// [`Self::step`], each datagram's sequence number and cids.
        fn step_frames(&mut self, state: &mut SearchEngineState) -> Vec<(u32, Vec<u32>)> {
            self.clock = self.next_at(state);
            state
                .run_due(self.clock)
                .iter()
                .map(|f| searches(f))
                .collect()
        }
    }

    /// A name as long as a facility's PVs: 25 searches fill a datagram.
    #[cfg(ca_beacon_monitor)]
    fn facility_pv(cid: u32) -> String {
        format!("BL01:DEV{cid:05}:VALUE_RBV")
    }

    /// The early rungs and the ring on one clock, beside a server that
    /// answers every search but those for `dead` sent from `up` on, `rtt`
    /// later, echoing its datagram, and whose beacons raise an anomaly each
    /// of `beacons` milliseconds after `up`. Returns when each search was
    /// answered, after `up`.
    #[cfg(ca_beacon_monitor)]
    fn answered_after(
        state: &mut SearchEngineState,
        t0: Instant,
        up: Instant,
        beacons: &[u64],
        rtt: Duration,
        dead: &std::collections::HashSet<u32>,
    ) -> Vec<Duration> {
        let mut run = Run::new(state, t0);
        let mut replies: std::collections::VecDeque<(Instant, u32, Vec<u32>)> =
            std::collections::VecDeque::new();
        let mut anomalies = beacons
            .iter()
            .map(|&ms| deadline_after(up, Duration::from_millis(ms)))
            .peekable();
        let mut found = Vec::new();
        let end = deadline_after(up, state.tick * N_SEARCH_BUCKETS as u32);
        while state.pending.len() > dead.len() && run.clock < end {
            let next = run.next_at(state);
            let reply = replies.front().map_or(next, |&(at, ..)| at.min(next));
            if let Some(at) = anomalies.next_if(|&at| at <= reply) {
                run.clock = run.clock.max(at);
                state.beacon_anomaly(at);
                continue;
            }
            if let Some(&(at, ..)) = replies.front()
                && at <= next
            {
                run.clock = run.clock.max(at);
                while let Some((_, seq, cids)) = replies.pop_front_if(|(t, ..)| *t == at) {
                    for cid in cids.into_iter().filter(|cid| !dead.contains(cid)) {
                        if state.take_found(cid, Answers::Datagram(seq), at).is_some() {
                            found.push(at - up);
                        }
                    }
                }
                continue;
            }
            for (seq, cids) in run.step_frames(state) {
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

    /// The engine may wake between two channels made together and ask the first
    /// alone: the others join it at the next expiry, and from there on they
    /// share every datagram and the ring's bucket.
    #[test]
    fn channels_made_together_go_on_together() {
        for reason in [SearchReason::Initial, SearchReason::Reconnect] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            schedule(&mut state, 0, reason, t0);
            assert_eq!(searches(&state.expire_due(t0)[0]).1, [0]);
            schedule(&mut state, 1, reason, t0);
            schedule(&mut state, 2, reason, t0);
            while let Some(due) = state.next_due() {
                for frame in state.expire_due(due) {
                    assert_eq!(searches(&frame).1, [0, 1, 2]);
                }
            }
            let together = state.pending[&0].slot;
            assert!(matches!(together, Slot::Bucket(_)));
            assert!(state.pending.values().all(|p| p.slot == together));
        }
    }

    /// A search sent at once waits for those behind it only if its datagram
    /// has room for them: else it would hold them up a period on every rung.
    #[test]
    fn a_full_datagram_waits_for_nobody_behind_it() {
        let long = "P".repeat(40);
        for (ahead, next, then) in [
            (41, "PV:200", &[42][..]),
            (41, &long, &[41, 1]),
            (42, "PV:200", &[42, 1]),
        ] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            for cid in 100..100 + ahead {
                schedule(&mut state, cid, SearchReason::Initial, t0);
            }
            assert_eq!(sizes(&state.expire_due(t0)), [ahead as usize]);
            let request = SearchRequest::Schedule {
                cid: 200,
                pv_name: next.into(),
                reason: SearchReason::Initial,
            };
            handle_request(&mut state, request, t0);
            let due = state.next_due().unwrap();
            assert_eq!(sizes(&state.expire_due(due)), then, "{ahead} and {next}");
        }
    }

    /// Forty channels made together, the first asked alone; nothing answers
    /// until their IOC comes up, at any time up to five minutes later, and sends
    /// its `beacon`. From then on they are asked in the order they were made.
    fn assert_asked_in_order_by_a_late_ioc(
        beacon: Option<(Duration, fn(&mut SearchEngineState, Instant))>,
    ) {
        const N: u32 = 40;
        let ms = Duration::from_millis;
        let ups = (250..3_000).step_by(250);
        let ups = ups.chain((3_000..60_000).step_by(3_100));
        let ups = ups.chain((60_000..300_000).step_by(31_000));
        for (tick, phase, up) in [MIN_NORMAL_TICK.get(), ms(10_000)]
            .into_iter()
            .flat_map(|tick| [0, 1_100, 4_900].map(|phase| (tick, ms(phase))))
            .flat_map(|(tick, phase)| ups.clone().map(move |up| (tick, phase, ms(up))))
        {
            let t0 = Instant::now();
            let attempts = std::sync::Arc::new(dashmap::DashMap::new());
            let mut state = SearchEngineState::with_attempts(attempts, tick, t0);
            let mut run = Run::new(&mut state, t0);
            let made = deadline_after(t0, phase);
            while run.next_at(&state) < made {
                run.step(&mut state);
            }
            run.clock = made;
            schedule(&mut state, 0, SearchReason::Initial, made);
            assert_eq!(run.step(&mut state), [0]);
            for cid in 1..N {
                schedule(&mut state, cid, SearchReason::Initial, made);
            }
            let up = deadline_after(made, up);
            let mut beacon = beacon.map(|(later, heard)| (deadline_after(up, later), heard));
            let mut asked = Vec::new();
            while asked.len() < N as usize {
                if let Some((at, heard)) = beacon.take_if(|(at, _)| *at <= run.next_at(&state)) {
                    heard(&mut state, at);
                    run.clock = at;
                    continue;
                }
                for cid in run.step(&mut state) {
                    if run.clock >= up && !asked.contains(&cid) {
                        asked.push(cid);
                    }
                }
            }
            assert!(
                asked.is_sorted(),
                "tick {tick:?}, made at {phase:?}, server up {:?} later: {asked:?}",
                up - made
            );
        }
    }

    #[test]
    fn a_late_ioc_is_asked_for_its_channels_in_the_order_they_were_made() {
        assert_asked_in_order_by_a_late_ioc(None);
    }

    #[cfg(ca_beacon_monitor)]
    #[test]
    fn the_beacon_of_a_late_ioc_keeps_the_order_its_channels_were_made_in() {
        for later in [0, 500].map(Duration::from_millis) {
            assert_asked_in_order_by_a_late_ioc(Some((later, SearchEngineState::beacon_anomaly)));
        }
    }

    /// What is due in one pass leaves oldest first: the ring's bucket, the
    /// recall rung, the early rungs from the last down. A C server that answers
    /// it all at once echoes the last number, which counts for every one.
    #[test]
    fn a_tick_asks_the_ring_first_and_then_the_higher_rungs() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        ring_search(&mut state, 1, 0, 3);
        for (rung, cid) in [(0, 4), (LAST_RUNG, 3), (RECALL_RUNG, 2)] {
            wait_on_rung(&mut state, rung, cid..cid + 1, t0);
            state.rungs[rung].next_expiry = t0;
        }
        state.next_tick = t0;
        let sent: Vec<_> = state.run_due(t0).iter().map(|f| searches(f)).collect();
        let first = sent[0].0;
        let expect: Vec<_> = (1..=4).map(|cid| (first + cid - 1, vec![cid])).collect();
        assert_eq!(sent, expect);
        for last in [state.ring_last.seq_end]
            .into_iter()
            .chain([0, LAST_RUNG, RECALL_RUNG].map(|rung| state.rungs[rung].last.seq_end))
        {
            assert_eq!(last, first + 3);
        }
    }

    /// A boost due with the tick leaves the tick's bucket to the tick.
    #[test]
    fn a_boost_due_with_the_tick_asks_each_search_once() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        ring_search(&mut state, 1, 0, 3);
        ring_search(&mut state, 2, 5, 3);
        state.ring_answered = Some(t0);
        state.boost_due = Some(t0);
        state.next_tick = t0;
        let sent = cids(state.run_due(t0).iter().map(|f| searches(f)).collect());
        assert_eq!(sent, [1, 2]);
        assert_eq!(state.pending[&1].slot, Slot::Bucket(4));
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

    /// Links opened one by one wait a period of the first rung from the first
    /// of them on, so that each datagram holds as many as fit, and an answered
    /// one is followed by the next at once.
    #[test]
    fn links_opened_one_by_one_fill_their_datagrams() {
        let after = |t: Instant, us: u64| deadline_after(t, Duration::from_micros(us));
        let mut state = engine(Instant::now());
        let period = rung_period(0, &state.rtte, state.tick);
        for idle in [Duration::ZERO, period / 2, period * 10] {
            let opened = deadline_after(state.rungs[0].last.at, idle);
            for cid in 0..100 {
                let now = after(opened, 100 * u64::from(cid));
                schedule(&mut state, cid, SearchReason::Link, now);
                assert_eq!(state.next_due(), Some(deadline_after(opened, period)));
            }
            let mut now = deadline_after(opened, period);
            let mut datagrams = Vec::new();
            while !state.pending.is_empty() {
                let frames = state.expire_due(now);
                datagrams.extend(frames.iter().map(|frame| searches(frame).1));
                now = after(now, 500);
                answer(&mut state, &frames, now);
            }
            let sizes: Vec<usize> = datagrams.iter().map(Vec::len).collect();
            assert_eq!(sizes, [42, 42, 16]);
            assert_eq!(datagrams.concat(), (0..100).collect::<Vec<_>>());
        }
    }

    /// A link holds up no search a caller waits for, and no round due.
    #[test]
    fn a_link_moves_no_expiry_another_search_has_set() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let later = |ms| deadline_after(t0, Duration::from_millis(ms));
        schedule(&mut state, 1, SearchReason::Link, t0);
        schedule(&mut state, 2, SearchReason::Initial, later(1));
        assert_eq!(state.next_due(), Some(later(1)));
        assert_eq!(searches(&state.expire_due(later(1))[0]).1, [1, 2]);

        let due = state.next_due();
        schedule(&mut state, 3, SearchReason::Link, later(2));
        assert_eq!(state.next_due(), due);
    }

    fn seek(state: &mut SearchEngineState, awaited: &[u32], rest: &[u32], now: Instant) {
        let (awaited, rest) = (awaited.into(), rest.into());
        handle_request(state, SearchRequest::Seek(Ask { awaited, rest }), now);
    }

    /// An engine whose ring holds `cids`, and a moment by which no search of
    /// theirs is under way.
    fn ring_of(cids: std::ops::Range<u32>) -> (SearchEngineState, Instant) {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in cids {
            schedule(&mut state, cid, SearchReason::Reconnect, t0);
        }
        let mut later = t0;
        while let Some(due) = state.next_due() {
            state.expire_due(due);
            later = deadline_after(due, state.tick);
        }
        (state, later)
    }

    fn sizes(frames: &[Vec<u8>]) -> Vec<usize> {
        frames.iter().map(|frame| searches(frame).1.len()).collect()
    }

    /// The names of a server that is back leave the ring and go out in one
    /// round, the awaited ones ahead; those beside them keep their places.
    #[test]
    fn sought_names_go_out_at_once() {
        let (mut state, later) = ring_of(0..200);
        let ring = |state: &SearchEngineState| -> Vec<Slot> {
            (100..200).map(|cid| state.pending[&cid].slot).collect()
        };
        let before = ring(&state);
        assert!(before.iter().all(|slot| matches!(slot, Slot::Bucket(_))));
        let cids: Vec<u32> = (0..100).collect();
        seek(&mut state, &cids[90..], &cids[..90], later);
        assert_eq!(state.next_due(), Some(later));
        let frames = state.expire_due(later);
        assert_eq!(sizes(&frames), [42, 42, 16]);
        let sent: Vec<u32> = frames.iter().flat_map(|frame| searches(frame).1).collect();
        assert_eq!(sent, [&cids[90..], &cids[..90]].concat());
        answer(&mut state, &frames, later);
        assert_eq!(state.next_due(), None);
        assert!(ring(&state) == before);
    }

    /// One round trip finds as many names as `MAX_TRIES_PER_FRAME` datagrams
    /// The datagrams of the first rung's rounds from `now` on, until its line
    /// is empty, nothing answering.
    fn rounds(state: &mut SearchEngineState, mut now: Instant) -> Vec<usize> {
        let mut sent = Vec::new();
        while !state.rungs[0].req.is_empty() {
            now = now.max(state.rungs[0].next_expiry);
            sent.push(state.expire(0, now).len());
        }
        sent
    }

    /// Sought names go out `MAX_TRIES_PER_FRAME` datagrams a round, those of
    /// several lost circuits together, answered or not.
    #[test]
    fn sought_names_go_out_at_the_most_frames_per_try_until_all_are_sent() {
        for (circuits, n, datagrams) in [
            (1, 1, &[1][..]),
            (1, 42, &[1]),
            (1, 43, &[2]),
            (1, 2_688, &[64]),
            (1, 2_689, &[64, 1]),
            (1, 6_000, &[64, 64, 15]),
            (2, 1_000, &[48]),
            (8, 750, &[64, 64, 15]),
        ] {
            let (mut state, later) = ring_of(0..circuits * n);
            for c in 0..circuits {
                let names: Vec<u32> = (c * n..(c + 1) * n).collect();
                seek(&mut state, &names, &[], later);
            }
            assert_eq!(rounds(&mut state, later), datagrams, "{circuits} x {n}");
        }
    }

    /// The line of names nobody has gives each round of sought names one paced
    /// datagram and gets no more: neither for a sought name taken off the line
    /// before it is sent, nor for one sent and not answered.
    #[test]
    fn a_round_of_sought_names_carries_the_paced_datagrams_of_the_rating() {
        let line_with = |sought: u32, cancelled: u32| {
            let (mut state, later) = ring_of(0..1_000);
            for cid in 1_000..2_000 {
                schedule(&mut state, cid, SearchReason::Initial, later);
            }
            assert_eq!(sizes(&state.expire_due(later)), [42]);
            let later = deadline_after(later, Duration::from_millis(1));
            seek(&mut state, &(0..sought).collect::<Vec<_>>(), &[], later);
            for cid in sought - cancelled..sought {
                handle_request(&mut state, SearchRequest::Cancel { cid }, later);
            }
            (state, later)
        };
        for (sought, cancelled, first) in [(84, 0, 3), (840, 0, 21), (840, 798, 2), (840, 840, 1)] {
            let (mut state, later) = line_with(sought, cancelled);
            let rounds = rounds(&mut state, later);
            assert_eq!(rounds[0], first, "{sought} sought, {cancelled} cancelled");
            assert!(rounds[1..].iter().all(|&n| n == 1), "{rounds:?}");
        }
    }

    /// The rating the first rung's round under way would get for a name nobody
    /// has holds up no sought name still in line.
    #[test]
    fn an_absent_name_does_not_slow_the_sought_ones_left_in_line() {
        let (mut state, later) = ring_of(0..6_000);
        seek(&mut state, &(0..6_000).collect::<Vec<_>>(), &[], later);
        let mut now = later;
        let mut sent = Vec::new();
        while !state.rungs[0].req.is_empty() {
            now = now.max(state.rungs[0].next_expiry);
            let frames = state.expire(0, now);
            sent.push(frames.len());
            for (seq, cids) in frames.iter().map(|frame| searches(frame)) {
                for cid in cids.into_iter().filter(|cid| cid % 100 != 0) {
                    state.take_found(cid, Answers::Datagram(seq), now);
                }
            }
        }
        assert_eq!(sent, [64, 64, 15]);
    }

    /// A new channel waits for the first try of the sought names only, however
    /// few of them answer.
    #[test]
    fn a_new_channel_goes_out_with_the_last_of_the_sought_names() {
        let (mut state, later) = ring_of(0..6_000);
        seek(&mut state, &[], &(0..6_000).collect::<Vec<_>>(), later);
        schedule(&mut state, 6_000, SearchReason::Initial, later);
        let mut now = later;
        for sent in [2_688, 2_688, 625] {
            now = now.max(state.rungs[0].next_expiry);
            assert_eq!(sizes(&state.expire(0, now)).iter().sum::<usize>(), sent);
        }
        assert_eq!(state.pending[&6_000].last_attempt, Some(now));
    }

    /// The rung keeps the pace its own channels' answers gave it when some
    /// sought names have no server any more.
    #[test]
    fn an_absent_sought_name_does_not_slow_the_channels_opened_after_it() {
        let burst = |absent: usize| {
            let (mut state, later) = ring_of(0..100);
            let open = |state: &mut SearchEngineState, cids: std::ops::Range<u32>, mut now| {
                for cid in cids {
                    schedule(state, cid, SearchReason::Initial, now);
                }
                let mut sent = Vec::new();
                while !state.rungs[0].req.is_empty() {
                    now = state.rungs[0].next_expiry.max(now);
                    let frames = state.expire(0, now);
                    answer(state, &frames, now);
                    sent.push(frames.len());
                }
                (sent, now)
            };
            let (_, now) = open(&mut state, 1_000..3_000, later);
            seek(&mut state, &(0..100).collect::<Vec<_>>(), &[], now);
            for (seq, cids) in state.expire(0, now).iter().map(|frame| searches(frame)) {
                for cid in cids.into_iter().filter(|&cid| cid as usize >= absent) {
                    state.take_found(cid, Answers::Datagram(seq), now);
                }
            }
            open(&mut state, 3_000..6_000, now).0
        };
        let undisturbed = burst(0);
        assert!(undisturbed[0] > 1, "{undisturbed:?}");
        assert_eq!(burst(1), undisturbed);
        assert_eq!(burst(100), undisturbed);
    }

    /// A sought name not answered has no second search ahead of others: it
    /// climbs, and the next rung paces it.
    #[test]
    fn a_sought_name_goes_unpaced_once() {
        let (mut state, later) = ring_of(0..840);
        for cid in 1_000..2_000 {
            schedule(&mut state, cid, SearchReason::Initial, later);
        }
        seek(&mut state, &[], &(0..840).collect::<Vec<_>>(), later);
        let first = state.expire(0, later);
        assert_eq!(first.len(), 21);
        let now = state.rungs[0].next_expiry;
        let next = state.expire(0, now);
        assert_eq!(next.len(), 1);
        assert_eq!(searches(&next[0]).1[0], 1_042);
        let climbed: Vec<u32> = state.rungs[1].req.cids().collect();
        assert_eq!(climbed[..840], (0..840).collect::<Vec<_>>());
        assert_eq!(state.expire(1, now).len(), 1);
    }

    /// A name some link set waits for is ahead of others until it counts as
    /// unanswered, and paced from then on.
    #[test]
    fn an_awaited_name_goes_unpaced_until_unanswered() {
        let (mut state, later) = ring_of(0..840);
        wait_on_rung(&mut state, 1, 1_000..2_000, later);
        wait_on_rung(&mut state, 2, 2_000..3_000, later);
        seek(&mut state, &(0..840).collect::<Vec<_>>(), &[], later);
        let mut sent = Vec::new();
        while state.unanswered.is_empty() {
            let now = state.next_due().expect("they stay on a rung");
            let frames = state.expire_due(now);
            let cids = frames.iter().flat_map(|frame| searches(frame).1);
            match cids.filter(|&cid| cid < 840).count() {
                0 => {}
                n => sent.push((n, now.duration_since(later).as_millis())),
            }
        }
        assert_eq!(sent, [(840, 0), (840, 32), (840, 96), (42, 224)]);
        assert_eq!(state.unanswered.len(), 840);
    }

    /// Awaited names are asked for again unpaced after the first searches of
    /// all, if one round of 64 datagrams takes them. One more is too many.
    #[test]
    fn awaited_names_are_asked_for_again_if_one_round_takes_them() {
        let asked = |silent: u32| {
            let (mut state, later) = ring_of(0..3 * 2688);
            seek(&mut state, &(0..3 * 2688).collect::<Vec<_>>(), &[], later);
            let mut sent = Vec::new();
            while state.unanswered.len() < silent as usize {
                let now = state.next_due().expect("they stay on a rung");
                let frames = state.expire_due(now);
                sent.push((now.duration_since(later).as_millis(), frames.len()));
                for cid in frames.iter().flat_map(|frame| searches(frame).1) {
                    if cid >= silent {
                        state.take_pending(cid, now);
                    }
                }
            }
            sent
        };
        let first = [(0, 64), (32, 64), (64, 64)];
        assert_eq!(
            asked(2688),
            [&first[..], &[(96, 64), (160, 64), (288, 1)]].concat()
        );
        assert_eq!(asked(2689), [&first[..], &[(96, 1)]].concat());
    }

    /// A name server's return leaves an awaited name its unpaced searches, so
    /// its link set soon knows of it, however many names wait beside it.
    #[test]
    fn an_awaited_name_searched_anew_is_not_paced() {
        for (beside, expiries) in [0, 10_000]
            .into_iter()
            .flat_map(|n| (0..4).map(move |e| (n, e)))
        {
            let (mut state, later) = ring_of(0..beside + 40);
            let awaited: Vec<u32> = (beside..beside + 40).collect();
            seek(&mut state, &awaited, &[], later);
            let mut now = later;
            for _ in 0..expiries {
                now = state.next_due().expect("they stay on a rung");
                state.expire_due(now);
            }
            assert!(state.unanswered.is_empty(), "after {expiries}");
            state.search_anew(now);
            let anew = now;
            while state.unanswered.len() < 40 {
                now = state.next_due().expect("they stay on a rung");
                state.expire_due(now);
            }
            let took = now.duration_since(anew).as_millis();
            assert!(
                took <= 224,
                "{took} ms after {expiries}, {beside} beside them"
            );
        }
    }

    /// 1 waits on rung `rung + 1` until the unpaced search for 0, sent last on
    /// `rung` as datagram `seq`, is over. However that ends, 1 is searched on.
    #[track_caller]
    fn assert_1_is_searched_on_after(end: impl Fn(&mut SearchEngineState, u32, Instant)) {
        for (rung, apart) in [(0, 10), (1, 40)] {
            let (mut state, later) = ring_of(0..2);
            seek(&mut state, &[1], &[], later);
            let sought = deadline_after(later, Duration::from_millis(apart));
            while state.next_due().is_some_and(|due| due < sought) {
                let due = state.next_due().unwrap();
                state.expire_due(due);
            }
            seek(&mut state, &[0], &[], sought);
            let on_rung = |s: &SearchEngineState| match s.pending[&0].slot {
                Slot::EarlyResp { rung, .. } => Some(rung),
                _ => None,
            };
            let sent = step_until(&mut state, 0, |s, _| on_rung(s) == Some(rung));
            assert!(matches!(
                state.pending[&1].slot,
                Slot::EarlyReq { rung: r, place: Place::Again(_), .. } if r == rung + 1
            ));

            let ended = deadline_after(sent, Duration::from_millis(5));
            let seq = state.dgram_seq;
            end(&mut state, seq, ended);
            while !state.unanswered.contains(&1) {
                let now = state.next_due().expect("1 stays on a rung");
                assert!(now - ended < Duration::from_millis(500), "rung {rung}");
                state.expire_due(now);
            }
        }
    }

    #[test]
    fn a_name_is_searched_on_after_the_one_ahead_is_found() {
        assert_1_is_searched_on_after(|state, seq, now| {
            state.take_found(0, Answers::Datagram(seq), now);
        });
    }

    #[test]
    fn a_name_is_searched_on_after_the_one_ahead_is_found_late() {
        assert_1_is_searched_on_after(|state, seq, now| {
            state.take_found(0, Answers::Datagram(seq.wrapping_sub(1)), now);
        });
    }

    #[test]
    fn a_name_is_searched_on_after_a_reply_not_taken_for_the_one_ahead() {
        assert_1_is_searched_on_after(|state, seq, now| {
            state.count_reply(0, Answers::Datagram(seq), now);
        });
        assert_1_is_searched_on_after(|state, seq, now| {
            state.count_reply(0, Answers::Datagram(seq), now);
            state.take_found(0, Answers::Datagram(seq.wrapping_sub(1)), now);
        });
    }

    #[test]
    fn a_name_is_searched_on_after_the_one_ahead_goes() {
        assert_1_is_searched_on_after(|state, _, now| {
            handle_request(state, SearchRequest::Cancel { cid: 0 }, now);
        });
        assert_1_is_searched_on_after(|state, _, now| {
            let server_addr = "127.0.0.1:5064".parse().unwrap();
            let connected = SearchRequest::Connected {
                cid: 0,
                server_addr,
            };
            handle_request(state, connected, now);
        });
    }

    #[test]
    fn a_name_is_searched_on_after_the_one_ahead_starts_over() {
        for reason in [
            SearchReason::Reconnect,
            SearchReason::Refused,
            SearchReason::Undialable,
        ] {
            assert_1_is_searched_on_after(|state, _, now| schedule(state, 0, reason, now));
        }
    }

    #[test]
    fn a_name_is_searched_on_after_the_one_ahead_is_sought_again() {
        for awaited in [true, false] {
            assert_1_is_searched_on_after(|state, _, now| {
                let (first, rest): (&[_], &[_]) = if awaited { (&[0], &[]) } else { (&[], &[0]) };
                seek(state, first, rest, now);
            });
        }
    }

    #[test]
    fn a_name_is_searched_on_after_a_name_server_is_back() {
        assert_1_is_searched_on_after(|state, _, now| state.search_anew(now));
    }

    /// A reply this client drops finds nothing, so the name stays sought.
    #[test]
    fn a_name_whose_only_reply_was_dropped_is_searched_again() {
        for awaited in [false, true] {
            for copies in 1..=2 {
                let (mut state, later) = ring_of(0..1);
                if awaited {
                    seek(&mut state, &[0], &[], later);
                } else {
                    schedule(&mut state, 0, SearchReason::Reconnect, later);
                }
                let sent = step_until(&mut state, 0, |_, sent| sent);
                let seq = state.dgram_seq;
                let replied_at = deadline_after(sent, Duration::from_millis(1));
                for copy in 0..copies {
                    let counts = state.count_reply(0, Answers::Datagram(seq), replied_at);
                    assert_eq!(counts, copy == 0, "awaited: {awaited}");
                }
                step_until(&mut state, 0, |_, sent| sent);
            }
        }
    }

    /// A name too long to share a datagram with its like still goes out with
    /// the others.
    #[test]
    fn sought_names_of_any_length_go_out_in_one_round() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..60 {
            let request = SearchRequest::Schedule {
                cid,
                pv_name: format!("{cid:0>530}").into(),
                reason: SearchReason::Link,
            };
            handle_request(&mut state, request, t0);
        }
        seek(&mut state, &(0..60).collect::<Vec<_>>(), &[], t0);
        assert_eq!(sizes(&state.expire_due(t0)), [1; 60]);
    }

    /// Names nobody has, whose unanswered rounds hold the first rung to one
    /// datagram, neither slow a burst nor are searched more often for it.
    #[test]
    fn absent_names_beside_a_burst_neither_slow_it_nor_are_sent_more() {
        let searched = |sought: std::ops::Range<u32>| {
            let (mut state, later) = ring_of(0..1_000);
            for cid in 1_000..1_050 {
                schedule(&mut state, cid, SearchReason::Initial, later);
            }
            let mut times = 0;
            let mut count = |frames: &[Vec<u8>]| {
                let absent = |frame: &Vec<u8>| searches(frame).1.contains(&1_000);
                times += frames.iter().filter(|frame| absent(frame)).count();
            };
            count(&state.expire_due(later));
            let later = deadline_after(later, Duration::from_millis(1));
            seek(&mut state, &sought.clone().collect::<Vec<_>>(), &[], later);
            let frames = state.expire_due(later);
            count(&frames);
            let mut found = 0;
            for (seq, cids) in frames.iter().map(|frame| searches(frame)) {
                for cid in cids.into_iter().filter(|cid| sought.contains(cid)) {
                    state.take_found(cid, Answers::Datagram(seq), later);
                    found += 1;
                }
            }
            assert_eq!(found, sought.len());
            while let Some(due) = state.next_due() {
                count(&state.expire_due(due));
            }
            times
        };
        let undisturbed = searched(0..0);
        assert_eq!(searched(0..1), undisturbed);
        assert_eq!(searched(0..1_000), undisturbed);
    }

    /// Sought names go ahead of a line of names nobody has, those of them in
    /// it already too, in the order they are given, the awaited ones first.
    #[test]
    fn sought_names_go_ahead_of_the_first_rungs_line() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..200 {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        assert_eq!(searches(&state.expire_due(t0)[0]).1[0], 0);
        schedule(&mut state, 200, SearchReason::Link, t0);
        schedule(&mut state, 201, SearchReason::Link, t0);
        // 1 is sent, 150 is not.
        seek(&mut state, &[200, 1, 150, 201], &[199, 2, 120], t0);
        let due = state.next_due().unwrap();
        let sent = searches(&state.expire(0, due)[0]).1;
        assert_eq!(sent[..6], [200, 150, 201, 199, 120, 42]);
    }

    /// The link set whose server answered first gives up first: its names left
    /// in line go ahead of those another set waits for, and any awaited name
    /// ahead of the rest.
    #[test]
    fn names_sought_later_wait_behind_the_awaited_ones_left_in_line() {
        let (mut state, later) = ring_of(0..6_000);
        let cids = |cids: std::ops::Range<u32>| cids.collect::<Vec<_>>();
        seek(&mut state, &cids(0..4_000), &cids(4_500..4_600), later);
        let sent = |frames: Vec<Vec<u8>>| -> Vec<u32> {
            frames.iter().flat_map(|frame| searches(frame).1).collect()
        };
        assert_eq!(sent(state.expire(0, later)), cids(0..2_688));
        seek(&mut state, &cids(4_000..4_010), &cids(5_000..6_000), later);
        assert_eq!(
            sent(state.expire(0, later)),
            [cids(2_688..4_010), cids(4_500..4_600), cids(5_000..6_000)].concat()
        );
    }

    /// A name whose first search is under way keeps its place, and a governed
    /// one stays governed, so nobody waits for its answer.
    #[test]
    fn a_name_just_sent_or_governed_is_left_there() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        assert_eq!(state.expire_due(t0).len(), 1);
        schedule(&mut state, 2, SearchReason::Undialable, t0);
        let slots = |state: &SearchEngineState| [1, 2].map(|cid| state.pending[&cid].slot);
        let before = slots(&state);
        seek(&mut state, &[1, 2], &[], t0);
        assert_eq!(state.unanswered, [2]);
        seek(&mut state, &[], &[1, 2], t0);
        assert_eq!(slots(&state), before);
    }

    /// A name whose search may still be answered is not sent a second time.
    #[test]
    fn a_sought_name_under_way_is_not_sent_again() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        assert_eq!(searches(&state.expire_due(t0)[0]).1, [1]);
        let period = rung_period(0, &state.rtte, state.tick);
        let within = deadline_after(t0, period - Duration::from_millis(1));
        seek(&mut state, &[1], &[], within);
        assert!(state.expire_due(within).is_empty());

        // Sent from the second rung, it waits a round trip more.
        let again = deadline_after(t0, period);
        assert_eq!(searches(&state.expire_due(again)[0]).1, [1]);
        let within = deadline_after(again, period / 2);
        seek(&mut state, &[1], &[], within);
        assert!(state.expire_due(within).is_empty());
        let next = state.next_due().expect("it stays on a rung");
        assert_eq!(next, deadline_after(within, 2 * period));
        seek(&mut state, &[1], &[], deadline_after(again, period));
        assert_eq!(state.next_due(), Some(deadline_after(again, period)));
    }

    /// Its next search goes ahead of names nobody may have, too.
    #[test]
    fn a_sought_name_under_way_goes_unpaced_from_the_second_rung() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        wait_on_rung(&mut state, 1, 1..2, t0);
        state.expire(1, t0);
        wait_on_rung(&mut state, 1, 100..1_100, t0);
        seek(&mut state, &[1], &[], t0);
        let frames = state.expire(1, state.rungs[1].next_expiry);
        assert_eq!(searches(&frames[0]).1[0], 1);
        assert_eq!(frames.len(), 2);
    }

    /// The second rung waits for the reply under way, though a name climbs to it
    /// from the first rung, or its own period ends before.
    #[test]
    fn a_sought_name_under_way_holds_the_second_rung() {
        let t0 = Instant::now();
        let ms = Duration::from_millis;
        let mut state = engine(t0);
        let period = rung_period(0, &state.rtte, state.tick);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        state.expire(0, t0);
        wait_on_rung(&mut state, 2, 2..3, t0);
        state.expire(2, t0);
        wait_on_rung(&mut state, 3, 3..4, t0);
        let answered = deadline_after(t0, ms(1));
        seek(&mut state, &[2, 3], &[], answered);
        let frames = state.expire_due(answered);
        assert_eq!(frames.len(), 1);
        assert_eq!(searches(&frames[0]).1, [3]);
        let answered_by = deadline_after(t0, period);
        assert_eq!(state.next_due(), Some(answered_by));
        assert_eq!(searches(&state.expire_due(answered_by)[0]).1, [2, 1]);

        let mut state = engine(t0);
        wait_on_rung(&mut state, 1, 1..2, t0);
        state.expire(1, t0);
        let sent = state.rungs[1].next_expiry - ms(4);
        wait_on_rung(&mut state, 2, 2..3, t0);
        state.expire(2, sent);
        seek(&mut state, &[2], &[], deadline_after(sent, ms(1)));
        assert_eq!(state.rungs[1].next_expiry, deadline_after(sent, period));
    }

    /// Unanswered is said once, after the third search, and of a sought name
    /// only; the name is searched on.
    #[test]
    fn a_sought_name_is_unanswered_after_three_searches() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Link, t0);
        schedule(&mut state, 2, SearchReason::Link, t0);
        seek(&mut state, &[1], &[2], t0);
        let mut sent = 0;
        let mut said = Vec::new();
        for _ in 0..12 {
            let now = state.next_due().expect("both names stay on a rung");
            sent += state
                .expire_due(now)
                .iter()
                .filter(|frame| searches(frame).1.contains(&1))
                .count();
            said.extend(state.unanswered.drain(..).map(|cid| (cid, sent, now)));
            if sent > 5 {
                break;
            }
        }
        assert!(sent > 5, "searched {sent} times");
        let [(1, _, at)] = said[..] else {
            panic!("{said:?}");
        };
        let rungs: Duration = (0..SOUGHT_RUNGS)
            .map(|rung| rung_period(rung, &state.rtte, state.tick))
            .sum();
        assert_eq!(at, deadline_after(t0, rungs));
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

    /// A search the last rung leaves unanswered before a tick joins the ring in
    /// the bucket the next tick sends, its pvxs escalation starting over.
    #[test]
    fn an_unanswered_early_search_hands_over_to_the_ring() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.current_bucket = 7;
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let handed_over = step_until(&mut state, 1, |state, _| {
            matches!(state.pending[&1].slot, Slot::Bucket(_))
        });
        assert_eq!(state.pending[&1].slot, Slot::Bucket(7));
        assert_eq!(state.ring.buckets()[7], BTreeSet::from([1]));
        assert_eq!(state.pending[&1].attempt, 0);
        assert!(state.rungs.iter().all(EarlyRung::is_idle));
        assert_eq!(state.next_due(), None);
        assert!(
            handed_over - t0 > rung_period(LAST_RUNG, &state.rtte, state.tick),
            "handed over at {:?}",
            handed_over - t0
        );
    }

    /// When a name scheduled at `lost`, `phase` before a tick, is searched, up
    /// to `until` after it.
    fn searched_after(
        reason: SearchReason,
        round_trip: f64,
        phase: Duration,
        until: Duration,
    ) -> (Vec<Duration>, Duration) {
        let t0 = Instant::now();
        let mut state = engine(t0);
        state.rtte.mean = round_trip;
        let mut run = Run::new(&mut state, t0);
        let lost = state.next_tick - phase;
        run.clock = lost;
        schedule(&mut state, 1, reason, lost);
        let mut sent = Vec::new();
        loop {
            let searched = !run.step(&mut state).is_empty();
            let at = run.clock - lost;
            if at > until {
                return (sent, state.tick);
            }
            if searched {
                sent.push(at);
            }
        }
    }

    /// Nothing answers a name, lost or never found: it is searched at least
    /// every 4.1 s, or every round trip if that is longer, until 16.4 s have
    /// passed, and then
    /// by the ring's next tick, or the one after when that comes within a round
    /// trip of the last search.
    #[test]
    fn a_lost_name_waits_on_one_clock_at_a_time() {
        let round_trips = [MIN_ROUND_TRIP_ESTIMATE_SECS, 0.1, 1.0, 5.0, 30.0];
        for (reason, round_trip) in [SearchReason::Reconnect, SearchReason::Initial]
            .into_iter()
            .flat_map(|reason| round_trips.map(|round_trip| (reason, round_trip)))
        {
            for phase in (1..=10_000).step_by(333).chain([6_353, 6_383]) {
                let phase = Duration::from_millis(phase);
                let until = Duration::from_secs(60);
                let (sent, tick) = searched_after(reason, round_trip, phase, until);
                let round_trip_or_tick = Duration::from_secs_f64(round_trip).min(tick);
                let slowest = round_trip_or_tick.max(Duration::from_millis(4_096));
                let within_a_tick = tick + round_trip_or_tick;
                let quick = sent.iter().filter(|at| at.as_millis() <= 16_352).count();
                for (k, gap) in sent.windows(2).map(|w| w[1] - w[0]).enumerate() {
                    let within = if k + 1 < quick {
                        slowest
                    } else {
                        within_a_tick
                    };
                    if k < quick {
                        assert!(
                            gap <= within,
                            "round trip {round_trip} s, tick {phase:?} after the loss: \
                             {gap:?} without a search; sent at {sent:?}"
                        );
                    }
                }
                assert!(sent.len() > quick, "sent at {sent:?}");
            }
        }
    }

    /// Ten thousand names an IOC answered are lost at once: the first second,
    /// at the frames per try the answers had earned, sends the most datagrams,
    /// and a longer round trip sends no more.
    #[test]
    fn ten_thousand_lost_names_send_the_most_in_their_first_second() {
        const N: u32 = 10_000;
        let mut most = None;
        for rtt in [1, 100, 1_000, 30_000].map(Duration::from_millis) {
            let t0 = Instant::now();
            let mut state = engine(t0);
            for cid in 0..N {
                schedule(&mut state, cid, SearchReason::Initial, t0);
            }
            let mut connected = t0;
            while let Some(due) = state.next_due() {
                let frames = state.expire_due(due);
                connected = deadline_after(due, rtt);
                answer(&mut state, &frames, connected);
            }
            assert!(state.pending.is_empty());

            let mut run = Run::new(&mut state, connected);
            for cid in 0..N {
                schedule(&mut state, cid, SearchReason::Reconnect, connected);
            }
            let mut sent = Vec::new();
            while run.clock - connected < Duration::from_secs(90) {
                let datagrams = run.step_frames(&mut state).len();
                sent.push((run.clock - connected, datagrams));
            }
            let second_from = |from: Duration| {
                sent.iter()
                    .filter(|&&(at, _)| at >= from && at < from + Duration::from_secs(1))
                    .map(|&(_, n)| n)
                    .sum::<usize>()
            };
            let most = *most.get_or_insert_with(|| second_from(Duration::ZERO));
            for &(from, _) in &sent {
                let n = second_from(from);
                assert!(
                    n <= most,
                    "round trip {rtt:?}: {n} datagrams from {from:?}, {most} at first"
                );
            }
        }
    }

    /// The tick takes over what the last rung sent a round trip or longer ago;
    /// a round sent after that keeps its rung, its reply still on the way.
    #[test]
    fn the_tick_leaves_a_search_under_way_on_the_last_rung() {
        for (ago, taken) in [(31, false), (32, true)] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            schedule(&mut state, 1, SearchReason::Reconnect, t0);
            let sent = step_until(&mut state, 1, |state, _| {
                matches!(
                    state.pending[&1].slot,
                    Slot::EarlyResp {
                        rung: LAST_RUNG,
                        ..
                    }
                )
            });
            let tick = deadline_after(sent, Duration::from_millis(ago));
            let searched = tick_cids(&mut state, tick);
            assert_eq!(searched, if taken { vec![1] } else { vec![] }, "{ago} ms");
        }
    }

    /// A beacon anomaly at any moment after the loss of a name brings it a
    /// search within the last rung's period.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_brings_a_lost_name_a_search_within_the_last_rungs_period() {
        for phase in [0u64, 3_300, 6_600] {
            for up in (0..70_000).step_by(250).chain([16_353, 16_383]) {
                let t0 = Instant::now();
                let mut state = engine(t0);
                let mut run = Run::new(&mut state, t0);
                let lost = deadline_after(t0, Duration::from_millis(phase));
                run.clock = lost;
                schedule(&mut state, 1, SearchReason::Reconnect, lost);
                let up = deadline_after(lost, Duration::from_millis(up));
                while run.next_at(&state) < up {
                    run.step(&mut state);
                }
                state.beacon_anomaly(up);
                run.clock = up;
                while run.step(&mut state).is_empty() {}
                assert!(
                    run.clock - up <= rung_period(LAST_RUNG, &state.rtte, state.tick),
                    "server back {:?} after the loss, searched {:?} later",
                    up - lost,
                    run.clock - up
                );
            }
        }
    }

    /// Five hundred names, a round as large as answered ones have earned the
    /// last rung, are under way when their IOC's beacon and then the ring's
    /// tick come. More than a bucket of the ring takes, they are answered soon
    /// after the tick, none a tick later.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn the_tick_after_a_beacon_anomaly_sends_all_of_the_last_rungs_round() {
        const N: u32 = 500;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            state.pending.insert(cid, pending_search(cid));
            state.climb_to(LAST_RUNG, cid, t0);
        }
        let r = &mut state.rungs[LAST_RUNG];
        r.frames_per_try = MAX_TRIES_PER_FRAME;
        r.next_expiry = deadline_after(t0, Duration::from_secs(7));
        let up = deadline_after(t0, Duration::from_secs(8));
        let rtt = Duration::from_millis(1);
        let answered = answered_after(&mut state, t0, up, &[0], rtt, &Default::default());
        assert_eq!(answered.len(), N as usize);
        let tick = deadline_after(t0, state.tick) - up;
        let last = answered.iter().max().copied();
        assert!(
            last < Some(tick + Duration::from_secs(1)),
            "the last answered {last:?} after the IOC returned, the tick {tick:?} after"
        );
    }

    /// A channel waiting on the first 4.1 s rung, admitted at the round-trip
    /// floor, is searched within 4.1 s after one slow reply lifts the
    /// estimate, not after 2^7 times the new estimate. It waits behind a
    /// search that rung sent a moment earlier and nothing answered.
    #[test]
    fn a_rise_in_the_round_trip_makes_no_early_rung_slower_than_the_last() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let slow = EARLY_PERIODS.iter().position(|&n| n == 128).unwrap();
        wait_on_rung(&mut state, slow, 3..4, t0);
        assert_eq!(searches(&state.expire(slow, t0)[0]).1, [3]);
        let climbed = deadline_after(t0, Duration::from_millis(1));
        wait_on_rung(&mut state, slow, 1..2, climbed);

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
            Answers::Datagram(seq),
            deadline_after(sent_at, Duration::from_secs(2)),
        );
        assert!(state.rtte.get() > 2.0, "{} s", state.rtte.get());

        let due = step_until(&mut state, 1, |_, sent| sent);
        let next = state.next_due().expect("the rung awaits its reply");
        assert!(
            next - due <= Duration::from_millis(4_096),
            "the rung next acts {:?} after it sent",
            next - due
        );
    }

    /// A search for `cid` in no list yet.
    fn pending_search(cid: u32) -> PendingSearch {
        PendingSearch::new(cid, format!("PV:{cid}").into(), Slot::Governed)
    }

    /// Five thousand searches join the last rung and all but two hundred
    /// are cancelled before it expires: the floor is the two hundred's, so
    /// the rung sends them at its frames per try, one datagram.
    #[test]
    fn a_rungs_floor_follows_the_searches_left_in_line() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..5_000 {
            state.pending.insert(cid, pending_search(cid));
            state.climb_to(LAST_RUNG, cid, t0);
        }
        for cid in 200..5_000 {
            handle_request(&mut state, SearchRequest::Cancel { cid }, t0);
        }
        let due = state.next_due().expect("200 searches wait");
        let frames = state.expire_due(due);
        let sent: usize = frames.iter().map(|f| searches(f).1.len()).sum();
        assert_eq!(
            frames.len(),
            1,
            "{sent} of 200 sent in {} datagrams",
            frames.len()
        );
    }

    /// Five thousand searches join the first rung at the round-trip floor,
    /// nothing answering, and the estimate then rises until the rung's
    /// period is the last one's: the rung still sends every one within the
    /// ring's window of joining.
    #[test]
    fn a_rising_round_trip_keeps_a_rungs_line_within_the_window() {
        const N: u32 = 5_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            state.pending.insert(cid, pending_search(cid));
            state.climb_to(0, cid, t0);
        }
        let window = state.tick * RING_SPILL_WINDOW as u32;
        let mut first: HashMap<u32, Duration> = HashMap::new();
        while let Some(due) = state.next_due()
            && first.len() < N as usize
            && due - t0 <= window
        {
            for (_, cids) in state.expire_due(due).iter().map(|f| searches(f)) {
                for cid in cids {
                    first.entry(cid).or_insert(due - t0);
                }
            }
            state.rtte.mean = 5.0;
        }
        assert_eq!(
            rung_period(0, &state.rtte, state.tick),
            Duration::from_secs(5)
        );
        let last = first.values().max().copied();
        assert!(
            first.len() == N as usize && last <= Some(window),
            "{} of {N} sent within {window:?}, the last at {last:?}",
            first.len()
        );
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
        state.climb_to(LAST_RUNG, 0, t0);
        let lost_round = state.next_due().expect("the last rung holds it");
        assert_eq!(state.expire_due(lost_round).len(), 1);
        for cid in 1..=N {
            state.pending.insert(cid, pending_search(cid));
            state.climb_to(LAST_RUNG, cid, lost_round);
        }

        let first = state.next_due().expect("the last rung holds the backlog");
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
    /// on the last rung for half an hour: none waits longer than the max
    /// search period between searches.
    #[test]
    fn a_backlog_on_the_early_rungs_is_searched_within_the_max_search_period() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            schedule(&mut state, cid, SearchReason::Initial, t0);
        }
        let max_search_period = state.tick * N_SEARCH_BUCKETS as u32;
        let end = deadline_after(t0, state.tick * 80);
        let mut run = Run::new(&mut state, t0);
        let mut last: HashMap<u32, Instant> = (0..N).map(|cid| (cid, t0)).collect();
        let mut worst = Duration::ZERO;
        while run.clock < end {
            for cid in run.step(&mut state) {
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
    #[test]
    fn a_burst_of_new_channels_is_first_searched_at_the_first_rungs_pace() {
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
        let mut run = Run::new(&mut state, t0);
        let mut first: HashMap<u32, Duration> = HashMap::new();
        while first.len() < N as usize && run.clock < end {
            for cid in run.step(&mut state) {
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
                state.take_found(cid, Answers::Datagram(seq), now);
            }
        }

        let next = state.next_due().unwrap();
        assert_eq!(
            next,
            deadline_after(now, rung_period(0, &state.rtte, state.tick))
        );
        let frames = state.expire_due(next);
        assert_eq!(frames.len(), 2);
        assert_eq!(searches(&frames[0]).1, [lost]);
        assert!(!searches(&frames[1]).1.contains(&lost));
        assert_eq!(state.rungs[0].frames_per_try_congest_thresh, 4.0);
        assert!(matches!(
            state.pending[&lost].slot,
            Slot::EarlyResp { rung: 1, .. }
        ));
    }

    /// 1 and 2 are sent in one round of `rung`, 1 is answered a round trip
    /// later, and a hundred names wait behind them.
    fn a_round_that_lacks_2(rung: usize) -> (SearchEngineState, Instant) {
        let t0 = Instant::now();
        let mut state = engine(t0);
        wait_on_rung(&mut state, rung, 1..3, t0);
        let seq = searches(&state.expire(rung, t0)[0]).0;
        wait_on_rung(&mut state, rung, 100..200, t0);
        let now = deadline_after(t0, rung_period(0, &state.rtte, state.tick));
        state.take_found(1, Answers::Datagram(seq), now);
        assert!(state.rungs[rung].next_expiry > now);
        (state, now)
    }

    fn wait_on_rung(
        state: &mut SearchEngineState,
        rung: usize,
        cids: std::ops::Range<u32>,
        now: Instant,
    ) {
        for cid in cids {
            state.pending.insert(cid, pending_search(cid));
            let slot = state.line_up(rung, cid, now);
            state.relisted(cid, slot);
        }
    }

    /// 2 left the round as if never sent in it, so it was answered in full: the
    /// next goes out at once, with twice the datagrams.
    #[track_caller]
    fn assert_answered_in_full(state: &mut SearchEngineState, rung: usize, now: Instant) {
        assert_eq!(state.rungs[rung].next_expiry, now);
        assert_eq!(sizes(&state.expire(rung, now)), [42, 42]);
    }

    #[test]
    fn a_sought_name_leaves_its_round() {
        for rung in [1, 3, LAST_RUNG, RECALL_RUNG] {
            let (mut state, now) = a_round_that_lacks_2(rung);
            seek(&mut state, &[], &[2], now);
            assert_answered_in_full(&mut state, rung, now);
        }
    }

    /// Replies slower than the rung's period bring the pace down.
    #[test]
    fn a_name_found_by_a_reply_to_an_earlier_round_counts_as_lost() {
        let (mut state, now) = a_round_that_lacks_2(3);
        state.rungs[3].frames_per_try = 8.0;
        let expiry = state.rungs[3].next_expiry;
        let earlier = state.rungs[3].last.seq_begin.wrapping_sub(1);
        state.take_found(2, Answers::Datagram(earlier), now);
        assert_eq!(state.rungs[3].next_expiry, expiry);
        assert_eq!(sizes(&state.expire(3, expiry)), [42]);
        assert_eq!(state.rungs[3].frames_per_try_congest_thresh, 4.0);
    }

    #[test]
    fn a_cancelled_name_leaves_its_round() {
        let (mut state, now) = a_round_that_lacks_2(3);
        handle_request(&mut state, SearchRequest::Cancel { cid: 2 }, now);
        assert_answered_in_full(&mut state, 3, now);
    }

    #[test]
    fn a_name_scheduled_anew_leaves_its_round() {
        for reason in [SearchReason::Reconnect, SearchReason::Refused] {
            let (mut state, now) = a_round_that_lacks_2(3);
            schedule(&mut state, 2, reason, now);
            assert_answered_in_full(&mut state, 3, now);
        }
    }

    #[test]
    fn a_connected_name_leaves_its_round() {
        let (mut state, now) = a_round_that_lacks_2(3);
        let server_addr = "127.0.0.1:5064".parse().unwrap();
        let connected = SearchRequest::Connected {
            cid: 2,
            server_addr,
        };
        handle_request(&mut state, connected, now);
        assert_answered_in_full(&mut state, 3, now);
    }

    /// A name server's return takes the line along with the round.
    #[test]
    fn a_name_searched_anew_leaves_its_round() {
        let (mut state, now) = a_round_that_lacks_2(3);
        state.search_anew(now);
        wait_on_rung(&mut state, 3, 100..200, now);
        assert_answered_in_full(&mut state, 3, now);
    }

    #[test]
    fn a_boosted_name_its_bucket_sends_leaves_its_round() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in [1, 2] {
            ring_search(&mut state, cid, cid as usize, 0);
        }
        state.boost_ring(t0);
        let seq = searches(&state.expire(RECALL_RUNG, t0)[0]).0;
        wait_on_rung(&mut state, RECALL_RUNG, 100..200, t0);
        let now = deadline_after(t0, rung_period(0, &state.rtte, state.tick));
        state.take_found(1, Answers::Datagram(seq), now);
        state.end_boosts(2, now);
        assert_eq!(state.pending[&2].slot, Slot::Bucket(2));
        assert_answered_in_full(&mut state, RECALL_RUNG, now);
    }

    /// The round after one a search left unanswered goes out a round trip after
    /// it: names sought a millisecond after they were sent do not go again at
    /// once, and names nobody has, each cleared as soon as searched, do not get
    /// a datagram each.
    #[test]
    fn a_round_a_search_left_unanswered_holds_the_next_for_a_round_trip() {
        let (mut state, _) = a_round_that_lacks_2(3);
        let sent = deadline_after(state.rungs[3].last.at, Duration::from_secs(1));
        assert_eq!(sizes(&state.expire(3, sent)), [42]);
        let now = deadline_after(sent, Duration::from_millis(1));
        seek(&mut state, &[], &(100..142).collect::<Vec<_>>(), now);
        let round_trip = rung_period(0, &state.rtte, state.tick);
        assert_eq!(state.rungs[3].next_expiry, deadline_after(sent, round_trip));
        assert_eq!(
            sizes(&state.expire(3, deadline_after(sent, round_trip))),
            [42]
        );

        let t0 = Instant::now();
        let mut state = engine(t0);
        wait_on_rung(&mut state, 1, 1..4, t0);
        let seq = searches(&state.expire(1, t0)[0]).0;
        let now = deadline_after(t0, Duration::from_millis(1));
        state.take_found(1, Answers::Datagram(seq), now);
        seek(&mut state, &[], &[2, 3], now);
        assert!(state.expire_due(now).is_empty());
        let round_trip = rung_period(0, &state.rtte, state.tick);
        let frames = state.expire_due(deadline_after(t0, round_trip));
        assert_eq!(searches(&frames[0]).1, [2, 3]);

        let t0 = Instant::now();
        let mut state = engine(t0);
        let mut datagrams = 0;
        for ms in 0..320 {
            let now = deadline_after(t0, Duration::from_millis(ms));
            schedule(&mut state, 1, SearchReason::Initial, now);
            if state.next_due().is_some_and(|due| due <= now) {
                datagrams += state.expire_due(now).len();
            }
            handle_request(&mut state, SearchRequest::Cancel { cid: 1 }, now);
        }
        assert_eq!(datagrams, 10);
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
        assert_eq!(sizes(&state.expire_due(t1)), [42, 42]);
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

        state.take_found(1, Answers::Datagram(seq.wrapping_sub(1)), replied_at);
        assert_eq!(state.rtte.get(), MIN_ROUND_TRIP_ESTIMATE_SECS);

        state.take_found(2, Answers::Datagram(seq), replied_at);
        let error = 0.1 - MIN_ROUND_TRIP_ESTIMATE_SECS;
        let expected = MIN_ROUND_TRIP_ESTIMATE_SECS + error / 8.0 + 4.0 * (error / 4.0);
        assert!(
            (state.rtte.get() - expected).abs() < 1e-9,
            "{} s, not {expected} s",
            state.rtte.get()
        );
        assert!(rung_period(0, &state.rtte, state.tick) > Duration::from_millis(100));
    }

    /// A server with several datagrams to answer sends one reply numbered after
    /// the last (C `cas_send_dg_msg`), here another rung's: each search in it
    /// counts toward its own round, and the line behind goes out at once.
    #[test]
    fn a_reply_numbered_after_a_later_rungs_datagram_counts_toward_its_round() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let sent_at = step_until(&mut state, 1, |state, _| {
            matches!(state.pending[&1].slot, Slot::EarlyResp { rung: 7, .. })
        });
        state.pending.insert(2, pending_search(2));
        state.climb_to(7, 2, sent_at);
        schedule(&mut state, 3, SearchReason::Initial, sent_at);
        let (seq, cids) = searches(&state.expire_due(sent_at)[0]);
        assert_eq!(cids, [3]);

        let replied_at = deadline_after(sent_at, Duration::from_millis(1));
        for cid in [1, 3] {
            state.take_found(cid, Answers::Datagram(seq), replied_at);
        }
        assert_eq!(state.next_due(), Some(replied_at));
        assert_eq!(searches(&state.expire_due(replied_at)[0]).1, [2]);
    }

    /// The same where the two rungs are due together, whichever goes out first.
    #[test]
    fn a_reply_to_the_datagrams_of_two_rungs_counts_toward_both_rounds() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for (rung, cid) in [(1, 1), (2, 2)] {
            wait_on_rung(&mut state, rung, cid..cid + 1, t0);
            state.rungs[rung].next_expiry = t0;
        }
        let frames = state.expire_due(t0);
        let last = searches(&frames[1]).0;
        assert_eq!(searches(&frames[0]).0, last - 1);
        for (rung, cid) in [(1, 1), (2, 2)] {
            state.take_found(cid, Answers::Datagram(last), t0);
            assert_eq!(state.rungs[rung].round.in_full(), Some(true), "{cid}");
        }
    }

    /// C times a reply only from the datagrams of its own round
    /// (`searchTimer.cpp:335-346`): one numbered after them was held for a
    /// later datagram, so it counts toward the round and times nothing.
    #[test]
    fn a_reply_numbered_after_its_round_counts_and_times_nothing() {
        for (past_the_end, counts, times) in [(-1, false, false), (0, true, true), (1, true, false)]
        {
            let t0 = Instant::now();
            let mut state = engine(t0);
            schedule(&mut state, 1, SearchReason::Initial, t0);
            let sent_at = step_until(&mut state, 1, |state, _| {
                matches!(state.pending[&1].slot, Slot::EarlyResp { rung: 7, .. })
            });
            let end = state.rungs[7].last.seq_end;
            schedule(&mut state, 2, SearchReason::Initial, sent_at);
            assert_eq!(searches(&state.expire_due(sent_at)[0]), (end + 1, vec![2]));

            let replied_at = deadline_after(sent_at, Duration::from_millis(500));
            let echoed = end.checked_add_signed(past_the_end).unwrap();
            state.take_found(1, Answers::Datagram(echoed), replied_at);
            state.expire(7, replied_at);
            let frames_per_try = if counts { 2.0 } else { 1.0 };
            assert_eq!(
                state.rungs[7].frames_per_try, frames_per_try,
                "{past_the_end}"
            );
            let timed = state.rtte.get() > MIN_ROUND_TRIP_ESTIMATE_SECS;
            assert_eq!(timed, times, "{past_the_end}");
        }
    }

    /// A reply to a search of the ring times the round trip too
    /// (`searchTimer.cpp:323-361`): fast ones bring down an estimate that slow
    /// replies have raised.
    #[test]
    fn ring_replies_bring_the_round_trip_estimate_down() {
        let mut now = Instant::now();
        let mut state = engine(now);
        state.rtte.update(MAX_ROUND_TRIP_ESTIMATE_SECS);
        let raised = state.rtte.get();
        for cid in 0..10 {
            let due = state.current_bucket;
            ring_search(&mut state, cid, due, 0);
            now = deadline_after(now, state.tick);
            for (seq, cids) in tick_frames(&mut state, now) {
                let reply = deadline_after(now, Duration::from_millis(1));
                for cid in cids {
                    state.take_found(cid, Answers::Datagram(seq), reply);
                }
            }
        }
        assert!(state.pending.is_empty());
        assert!(
            state.rtte.get() < raised / 2.0,
            "{} s after ten fast replies, {raised} s before",
            state.rtte.get()
        );
    }

    /// A ring search with this payload and escalation, due in `bucket`.
    fn ring_search(state: &mut SearchEngineState, cid: u32, bucket: usize, attempt: u32) {
        let bucket = state.ring.insert(cid, bucket);
        let mut p = PendingSearch::new(cid, format!("PV:{cid}").into(), Slot::Bucket(bucket));
        p.attempt = attempt;
        state.pending.insert(cid, p);
    }

    /// C `beaconAnomalyNotify` moves the channels of every timer above
    /// `beaconAnomalyTimerIndex`: a beacon anomaly moves the searches the
    /// ring holds, sent or not, to the recall rung in the order they were made,
    /// their escalation starting over. It leaves one on an early
    /// rung and a governed one where they are.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_moves_the_ring_searches_to_the_recall_rung_as_made() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 1, SearchReason::Initial, t0);
        let now = step_until(&mut state, 1, |state, _| {
            matches!(state.pending[&1].slot, Slot::EarlyResp { rung: 3, .. })
        });
        let on_rung = state.pending[&1].slot;
        schedule(&mut state, 3, SearchReason::Refused, now);
        state.current_bucket = 3;
        for (cid, bucket, attempt) in [(5, 2, 2), (4, 6, 0), (2, 5, 4), (6, 3, 1)] {
            ring_search(&mut state, cid, bucket, attempt);
        }

        handle_request(&mut state, SearchRequest::BeaconAnomaly, now);

        assert_eq!(state.pending[&1].slot, on_rung);
        assert!(!state.rungs[3].round.is_answered());
        assert_eq!(state.pending[&3].slot, Slot::Governed);
        let rung: Vec<u32> = state.rungs[RECALL_RUNG].req.cids().collect();
        assert_eq!(rung, [2, 4, 5, 6]);
        for cid in rung {
            assert!(
                matches!(
                    state.pending[&cid].slot,
                    Slot::EarlyReq {
                        rung: RECALL_RUNG,
                        ..
                    }
                ),
                "{cid}: {:?}",
                state.pending[&cid].slot
            );
            assert_eq!(state.pending[&cid].attempt, 0, "{cid}");
        }
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    fn boosted_line(state: &SearchEngineState) -> Vec<u32> {
        state.rungs[RECALL_RUNG].req.cids().collect()
    }

    /// `cid`'s bucket in the ring and its escalation.
    fn turn(state: &SearchEngineState, cid: u32) -> (Option<usize>, u32) {
        let p = &state.pending[&cid];
        (p.slot.bucket(), p.attempt)
    }

    /// C `searchTimer::expire` boosts what its later timers hold when one of
    /// them had an answer: the ring's searches are sent once more, in the
    /// ring's order, for an answer to one of the ring or of the two steps
    /// before it, and for none earlier.
    #[test]
    fn an_answer_from_the_ring_or_a_step_before_it_boosts_the_ring() {
        for (rung, boosts) in [
            (Some(LAST_RUNG - 1), false),
            (Some(LAST_RUNG), true),
            (Some(RECALL_RUNG), true),
            (None, true),
        ] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            state.current_bucket = 3;
            for (cid, bucket, attempt) in [(5, 2, 2), (4, 6, 0), (2, 5, 4), (6, 3, 1)] {
                ring_search(&mut state, cid, bucket, attempt);
            }
            match rung {
                Some(rung) => {
                    state.pending.insert(1, pending_search(1));
                    let slot = state.line_up(rung, 1, t0);
                    state.relisted(1, slot);
                    let due = state.next_due().unwrap();
                    assert_eq!(state.expire_due(due).len(), 1);
                }
                None => ring_search(&mut state, 1, 9, 7),
            }
            let now = deadline_after(t0, Duration::from_secs(20));
            state.take_found(1, Answers::Unnumbered, now);

            let line = if boosts { vec![6, 2, 4, 5] } else { vec![] };
            assert_eq!(boosted_line(&state), line, "answered on {rung:?}");
            for (cid, bucket, attempt) in [(5, 2, 2), (4, 6, 0), (2, 5, 4), (6, 3, 1)] {
                assert_eq!(turn(&state, cid), (Some(bucket), attempt), "{cid}");
            }
            state.take_found(6, Answers::Unnumbered, now);
            assert_eq!(boosted_line(&state), [2, 4, 5], "each is there once");
        }
    }

    /// A search the ring sent within a round trip is not boosted, its reply
    /// may be on the way, and the answers coming within one of a boost start
    /// no other.
    #[test]
    fn a_ring_search_under_way_is_not_boosted() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        let period = rung_period(0, &state.rtte, state.tick);
        // Of no round of the ring's, so the period stays.
        let untimed = Answers::Datagram(9);
        for (cid, bucket) in [(1, 9), (2, 10), (3, 11), (4, 12)] {
            ring_search(&mut state, cid, bucket, 7);
        }
        for cid in 1..=3 {
            state.pending.get_mut(&cid).unwrap().last_attempt = Some(t0);
        }
        let within = deadline_after(t0, period - Duration::from_millis(1));
        state.take_found(1, untimed, within);
        assert_eq!(boosted_line(&state), [4]);
        assert_eq!(state.pending[&2].slot, Slot::Bucket(10));

        state.take_found(2, untimed, deadline_after(t0, period));
        assert_eq!(boosted_line(&state), [4]);
        ring_search(&mut state, 5, 13, 7);
        let later = deadline_after(within, period);
        state.take_found(5, untimed, later);
        assert_eq!(boosted_line(&state), [4, 3]);
    }

    /// The reply to a ring datagram times it though the search was boosted
    /// meanwhile, as long as it is not sent anew.
    #[test]
    fn a_reply_to_the_ring_times_a_boosted_search_not_sent_anew() {
        for boosted in [false, true] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            ring_search(&mut state, 1, 9, 7);
            state.ring_last = SendRound {
                seq_begin: 5,
                seq_end: 5,
                at: t0,
            };
            if boosted {
                state.boost_ring(t0);
                assert!(matches!(state.pending[&1].slot, Slot::EarlyReq { .. }));
            }
            let mut timed = engine(t0).rtte;
            timed.update(0.2);
            assert_ne!(state.rtte.mean, timed.mean);
            let now = deadline_after(t0, Duration::from_millis(200));
            state.take_found(1, Answers::Datagram(5), now);
            assert_eq!(state.rtte.mean, timed.mean, "boosted: {boosted}");
        }
    }

    /// A reply naming no datagram times the ring's last round only if that sent
    /// the search last, or the circuit held both: the recall rung may have sent
    /// a boosted one since.
    #[test]
    fn a_reply_naming_no_datagram_times_the_round_that_sent_the_search_last() {
        let t0 = Instant::now();
        let at = |ms| deadline_after(t0, Duration::from_millis(ms));
        let circuit = |ms| Answers::Circuit { up: at(ms) };
        for (sent, of, timed_from) in [
            (Some(at(1000)), Answers::Unnumbered, Some(1000)),
            (Some(at(1100)), Answers::Unnumbered, None),
            (Some(at(0)), Answers::Unnumbered, None),
            (Some(at(1000)), circuit(500), Some(1000)),
            (Some(at(1100)), circuit(1000), None),
            (Some(at(1100)), circuit(1100), Some(1100)),
            (Some(at(0)), circuit(1100), Some(1100)),
        ] {
            let mut state = engine(t0);
            ring_search(&mut state, 1, 9, 7);
            state.pending.get_mut(&1).unwrap().last_attempt = sent;
            state.ring_last = SendRound::new(at(1000));
            let mut timed = engine(t0).rtte;
            if let Some(from) = timed_from {
                timed.update((at(1200) - at(from)).as_secs_f64());
            }
            state.take_found(1, of, at(1200));
            assert_eq!(state.rtte.mean, timed.mean, "{sent:?} {timed_from:?}");
        }
    }

    /// The boost due after an answer's: it takes the searches the first left,
    /// or that went out before the next answer, none that went out since.
    #[test]
    fn a_search_left_by_a_boost_is_boosted_a_round_trip_later_if_not_sent_since() {
        for (last_answer, sent, boosted) in [
            (0, -1, true),
            (0, 0, false),
            (0, 1, false),
            (5, 4, true),
            (5, 5, false),
        ] {
            let start = Instant::now();
            let mut state = engine(start);
            let period = rung_period(0, &state.rtte, state.tick);
            let t0 = deadline_after(start, period);
            let at = |ms: i64| match u64::try_from(ms) {
                Ok(ms) => deadline_after(t0, Duration::from_millis(ms)),
                Err(_) => t0 - Duration::from_millis(ms.unsigned_abs()),
            };
            ring_search(&mut state, 1, 9, 7);
            ring_search(&mut state, 2, 10, 7);
            state.pending.get_mut(&2).unwrap().last_attempt = Some(at(sent.min(0)));
            state.boost_ring(t0);
            assert_eq!(boosted_line(&state), [1]);
            state.pending.get_mut(&2).unwrap().last_attempt = Some(at(sent));
            if last_answer > 0 {
                state.boost_ring(at(last_answer));
                assert_eq!(state.boost_due, Some(deadline_after(t0, period)));
            }
            state.remove_channel(1, t0);
            assert_eq!(state.next_due(), state.boost_due);
            for _ in 0..2 {
                if let Some(due) = state.boost_due {
                    state.expire_due(due);
                }
            }
            assert_eq!(state.boost_due, None, "no boost owes another for ever");
            assert_eq!(
                !matches!(state.pending[&2].slot, Slot::Bucket(_)),
                boosted,
                "answer at {last_answer} ms, sent at {sent} ms"
            );
        }
    }

    /// A boosted search the recall rung sent in vain goes on in the ring as if
    /// not boosted, but one sent before the ring's last answer is sent again.
    #[test]
    fn a_boosted_search_sent_before_the_last_answer_is_sent_again() {
        for answered_since in [false, true] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            ring_search(&mut state, 1, 9, 7);
            state.boost_ring(t0);
            let recall = state.recall_rung();
            assert_eq!(state.expire(recall, t0).len(), 1);
            let later = deadline_after(t0, Duration::from_millis(1));
            if answered_since {
                state.boost_ring(later);
            }
            let sent = state.expire(recall, deadline_after(t0, state.tick)).len();
            assert_eq!(sent, usize::from(answered_since));
            let sent = state
                .expire(recall, deadline_after(t0, 2 * state.tick))
                .len();
            assert_eq!(sent, 0, "one answer sends it once");
            assert_eq!(state.pending[&1].slot, Slot::Bucket(9));
        }
    }

    /// A tick sends no more than the cap: of a bucket boosted and filled anew
    /// the boosted ones past it stay on the rung, due in the next bucket.
    #[test]
    fn a_tick_sends_the_cap_of_a_bucket_boosted_and_filled_anew() {
        let floor = RING_BUCKET_FLOOR as u32;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..floor {
            ring_search(&mut state, cid, 0, 3);
        }
        state.boost_ring(t0);
        for cid in floor..2 * floor - 10 {
            ring_search(&mut state, cid, 0, 3);
        }
        state.rungs[RECALL_RUNG].next_expiry = deadline_after(t0, state.tick);
        let sent = tick_cids(&mut state, t0);
        let expect: Vec<u32> = (0..10).chain(floor..2 * floor - 10).collect();
        assert_eq!(BTreeSet::from_iter(sent), BTreeSet::from_iter(expect));
        assert_eq!(boosted_line(&state), (10..floor).collect::<Vec<_>>());
        assert!((10..floor).all(|cid| turn(&state, cid) == (Some(1), 3)));
        let sent = tick_cids(&mut state, t0);
        assert_eq!(BTreeSet::from_iter(sent), (10..floor).collect());
        assert!(state.rungs[RECALL_RUNG].is_idle());
    }

    /// A boosted search nothing answers is back in its bucket with its
    /// escalation, as if there had been no boost.
    #[test]
    fn a_boosted_search_nothing_answers_keeps_its_turn_in_the_ring() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        ring_search(&mut state, 1, 9, 7);
        ring_search(&mut state, 2, 20, 12);
        state.take_found(1, Answers::Unnumbered, t0);
        assert_eq!(boosted_line(&state), [2]);

        let sent_at = step_until(&mut state, 2, |_, sent| sent);
        assert_eq!(turn(&state, 2), (Some(20), 12));
        let back_at = step_until(&mut state, 2, |state, _| {
            state.pending[&2].slot == Slot::Bucket(20)
        });
        assert_eq!(back_at - sent_at, Duration::from_millis(32 * 32));
        assert_eq!(turn(&state, 2), (Some(20), 12));
        assert_eq!(state.next_due(), None);

        state.current_bucket = 20;
        assert_eq!(tick_cids(&mut state, back_at), [2]);
        assert_eq!(turn(&state, 2), (Some((20 + 13) % N_SEARCH_BUCKETS), 13));
    }

    /// The tick of a boosted search's bucket sends it, in the recall rung's
    /// line or sent there: it is then on the rung no more.
    #[test]
    fn the_tick_of_a_boosted_searchs_bucket_ends_its_boost() {
        for sent_on_the_rung in [false, true] {
            let t0 = Instant::now();
            let mut state = engine(t0);
            ring_search(&mut state, 1, 9, 7);
            ring_search(&mut state, 2, 0, 3);
            state.take_found(1, Answers::Unnumbered, t0);
            if sent_on_the_rung {
                step_until(&mut state, 2, |_, sent| sent);
            }
            assert!(matches!(
                state.pending[&2].slot,
                Slot::EarlyReq { .. } | Slot::EarlyResp { .. }
            ));

            assert_eq!(tick_cids(&mut state, t0), [2]);
            assert_eq!(state.pending[&2].slot, Slot::Bucket(4));
            assert_eq!(turn(&state, 2), (Some(4), 4));
            assert!(state.rungs[RECALL_RUNG].is_idle());
        }
    }

    /// A beacon anomaly starts a boosted search over, as it does one in the
    /// ring: it is out of the ring, in its place in the line.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_starts_a_boosted_search_over() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for (cid, bucket) in [(1, 9), (2, 0), (3, 1)] {
            ring_search(&mut state, cid, bucket, 5);
        }
        state.take_found(1, Answers::Unnumbered, t0);
        handle_request(&mut state, SearchRequest::BeaconAnomaly, t0);
        assert_eq!(boosted_line(&state), [2, 3]);
        assert_eq!([2, 3].map(|cid| turn(&state, cid)), [(None, 0); 2]);
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    /// Found, dropped or asked for anew during its boost, a search leaves the
    /// recall rung and its bucket both.
    #[test]
    fn a_search_that_ends_during_its_boost_is_in_no_list() {
        for sent_on_the_rung in [false, true] {
            for end in [
                |state: &mut SearchEngineState, now| {
                    state.take_found(2, Answers::Unnumbered, now);
                },
                |state: &mut SearchEngineState, now| {
                    handle_request(state, SearchRequest::Cancel { cid: 2 }, now);
                },
                |state: &mut SearchEngineState, now| {
                    schedule(state, 2, SearchReason::Reconnect, now);
                },
            ] {
                let t0 = Instant::now();
                let mut state = engine(t0);
                ring_search(&mut state, 1, 9, 7);
                ring_search(&mut state, 2, 20, 12);
                state.take_found(1, Answers::Unnumbered, t0);
                let mut now = t0;
                if sent_on_the_rung {
                    now = step_until(&mut state, 2, |_, sent| sent);
                }
                end(&mut state, now);
                assert!(state.rungs[RECALL_RUNG].is_idle());
                assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
                if let Some(p) = state.pending.get(&2) {
                    assert!(matches!(p.slot, Slot::EarlyReq { rung: 0, .. }));
                    assert_eq!(turn(&state, 2), (None, 0));
                }
            }
        }
    }

    /// Two servers' names have been away for long. One is back with nine in
    /// ten of its names: on the ring's first answer it is asked for them all,
    /// at worst a period for each datagram, where the ring takes five minutes.
    /// The names it does not hold, and the other server's, keep the turns they
    /// would have had.
    #[test]
    fn a_server_back_is_asked_for_all_its_names_soon_after_the_first_answer() {
        const NAMES: u32 = 300;
        let back = |cid: u32| cid < NAMES && !cid.is_multiple_of(10);
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..2 * NAMES {
            let bucket = cid as usize % N_SEARCH_BUCKETS;
            ring_search(&mut state, cid, bucket, N_SEARCH_BUCKETS as u32 - 1);
        }
        let mut run = Run::new(&mut state, t0);
        let mut answered = Vec::new();
        while run.clock < deadline_after(t0, 4 * state.tick) {
            let frames = run.step_frames(&mut state);
            for (seq, cids) in frames {
                let rtt = Duration::from_millis(1);
                for cid in cids.into_iter().filter(|&cid| back(cid)) {
                    answered.push(run.clock);
                    let now = deadline_after(run.clock, rtt);
                    state.take_found(cid, Answers::Datagram(seq), now);
                }
            }
        }
        assert_eq!(answered.len(), (0..NAMES).filter(|&cid| back(cid)).count());
        let took = *answered.last().unwrap() - answered[0];
        let datagrams = (2 * NAMES).div_ceil(42);
        let period = rung_period(RECALL_RUNG, &state.rtte, state.tick);
        assert!(
            took <= datagrams * period,
            "{took:?} after the first answer"
        );
        for cid in (0..2 * NAMES).filter(|&cid| !back(cid)) {
            let bucket = cid as usize % N_SEARCH_BUCKETS;
            let ticks = (state.next_tick - t0).as_millis() / state.tick.as_millis() - 1;
            let sent = (bucket as u128) < ticks;
            let attempt = N_SEARCH_BUCKETS as u32 - 1 + u32::from(sent);
            assert_eq!(turn(&state, cid), (Some(bucket), attempt), "{cid}");
        }
    }

    /// When a booting IOC sends the beacons that raise an anomaly, in
    /// milliseconds after its first: they come 20 ms apart at first and twice
    /// as far each time, against an average of 15 s before the boot.
    #[cfg(ca_beacon_monitor)]
    const BOOT_BEACONS: [u64; 8] = [0, 20, 60, 140, 300, 620, 1_260, 2_540];

    /// The beacons after an IOC's first come amid the rounds that one starts:
    /// they take no reply from a round under way, so every search is answered
    /// as soon as with the first beacon alone.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn the_later_beacons_of_a_boot_hold_up_no_search() {
        for rtt in [5, 15, 60].map(Duration::from_millis) {
            let mut answered = Vec::new();
            for beacons in [&BOOT_BEACONS[..1], &BOOT_BEACONS] {
                let t0 = Instant::now();
                let mut state = engine(t0);
                for cid in 0..REBOOTED_PVS {
                    ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 10);
                }
                let up = deadline_after(t0, Duration::from_secs(5));
                answered.push(answered_after(
                    &mut state,
                    t0,
                    up,
                    beacons,
                    rtt,
                    &Default::default(),
                ));
            }
            let [first, boot] = &answered[..] else {
                unreachable!()
            };
            assert_eq!(first.len(), REBOOTED_PVS as usize);
            assert_eq!(boot.iter().max(), first.iter().max(), "{rtt:?}");
        }
    }

    /// The PVs of the IOC [`rebooted`] restarts.
    #[cfg(ca_beacon_monitor)]
    const REBOOTED_PVS: u32 = 5_000;

    /// An IOC with [`REBOOTED_PVS`] PVs is down for ten minutes, long enough
    /// for the ring to hold every search, and its beacons raise anomalies;
    /// it answers every search but those for `dead`. Returns when
    /// each search was answered after it returned, and the engine.
    #[cfg(ca_beacon_monitor)]
    async fn rebooted(dead: &std::collections::HashSet<u32>) -> (Vec<Duration>, SearchEngineState) {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..REBOOTED_PVS {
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
        let rtt = Duration::from_millis(1);
        let answered = answered_after(&mut state, t0, up, &BOOT_BEACONS, rtt, dead);
        assert_eq!(answered.len(), (REBOOTED_PVS as usize) - dead.len());
        (answered, state)
    }

    /// The recall rung takes the ring's searches after an IOC reboot and,
    /// its rounds answered, doubles its datagrams each round trip, so all
    /// are answered soon after its next expiry, those of the round it had out
    /// before the IOC returned with them.
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn every_search_is_answered_within_a_period_of_an_ioc_reboot() {
        let (answered, state) = rebooted(&Default::default()).await;
        let bound = rung_period(LAST_RUNG, &state.rtte, state.tick) + Duration::from_secs(1);
        let last = answered.iter().max().copied();
        assert!(
            last < Some(bound),
            "the last answered {last:?} after the IOC returned, past {bound:?}"
        );
    }

    /// An IOC with five hundred PVs returns, its beacons raising anomalies, at
    /// any moment between two ring ticks, after an absence that left its
    /// searches on the last rung or in the ring: every one is answered within
    /// the last rung's period and a second, over a slow link too.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn an_ioc_reboot_is_answered_within_a_period_at_any_phase_of_the_tick() {
        const N: u32 = 500;
        for rtt in [1, 50, 200].map(Duration::from_millis) {
            for away in [8_500, 13_000, 60_000].map(Duration::from_millis) {
                for phase in (0..10_000).step_by(700) {
                    let t0 = Instant::now();
                    let mut state = engine(t0);
                    let lost = deadline_after(t0, Duration::from_millis(phase));
                    for cid in 0..N {
                        schedule(&mut state, cid, SearchReason::Reconnect, lost);
                    }
                    let up = deadline_after(lost, away);
                    let answered =
                        answered_after(&mut state, t0, up, &BOOT_BEACONS, rtt, &Default::default());
                    assert_eq!(answered.len(), N as usize);
                    let last = answered.iter().max().copied();
                    assert!(
                        last < Some(Duration::from_millis(4_096 + 1_000)),
                        "back after {away:?}, round trip {rtt:?}, lost {phase} ms after a \
                         tick: the last answered {last:?} later"
                    );
                }
            }
        }
    }

    /// Five thousand searches nothing answers fill the ring when an IOC returns
    /// whose names are still on the early rungs: its beacons recall the ring's,
    /// and its own do not wait behind them.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn an_ioc_soon_back_is_not_answered_behind_the_rings_dead_names() {
        const LOST: u32 = 20;
        let dead = (LOST..LOST + 5_000).collect();
        for away in [3_000, 9_000, 13_000, 15_000, 17_000, 19_000].map(Duration::from_millis) {
            let t0 = Instant::now();
            let mut state = engine(t0);
            for &cid in &dead {
                ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 10);
            }
            for cid in 0..LOST {
                schedule(&mut state, cid, SearchReason::Reconnect, t0);
            }
            let up = deadline_after(t0, away);
            let rtt = Duration::from_millis(1);
            let answered = answered_after(&mut state, t0, up, &BOOT_BEACONS, rtt, &dead);
            assert_eq!(answered.len(), LOST as usize);
            let last = answered.iter().max().copied();
            assert!(
                last < Some(Duration::from_millis(4_096 + 1_000)),
                "back after {away:?}: the last answered {last:?} later"
            );
        }
    }

    /// Two IOCs go down 4.2 s apart and the second is back within 12.3 s, its
    /// name about to climb to the last early rung. The first one's name, which
    /// the beacons keep searched, does not hold it up there.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_name_climbing_after_a_beacon_anomaly_waits_behind_no_repeated_search() {
        const DEAD: u32 = 1;
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, DEAD, SearchReason::Reconnect, t0);
        let lost = deadline_after(t0, Duration::from_millis(4_200));
        let mut run = Run::new(&mut state, t0);
        while run.next_at(&state) < lost {
            run.step(&mut state);
        }
        schedule(&mut state, 2, SearchReason::Reconnect, lost);
        let up = deadline_after(t0, Duration::from_millis(16_500));
        let rtt = Duration::from_millis(1);
        let dead = std::collections::HashSet::from([DEAD]);
        let answered = answered_after(&mut state, t0, up, &BOOT_BEACONS, rtt, &dead);
        let within = rung_period(LAST_RUNG, &state.rtte, state.tick) + rtt;
        assert!(
            matches!(answered[..], [after] if after <= within),
            "answered {answered:?} after the IOC returned"
        );
    }

    /// Over a round trip longer than the last early rung's period at the
    /// floor, a round lasts until its answers are back, so it is counted and
    /// the next carries twice the datagrams.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_round_is_not_over_before_its_answers_can_be_back() {
        const N: u32 = 2_000;
        for (tick, rtt) in [(2, 1_200), (10, 5_000)] {
            let t0 = Instant::now();
            let tick = Duration::from_secs(tick);
            let mut state = SearchEngineState::with_attempts(Default::default(), tick, t0);
            let rtt = Duration::from_millis(rtt);
            state.rtte.mean = rtt.as_secs_f64();
            for cid in 0..N {
                schedule(&mut state, cid, SearchReason::Initial, t0);
            }
            let answered = answered_after(&mut state, t0, t0, &[], rtt, &Default::default());
            assert_eq!(answered.len(), N as usize);
            let last = answered.iter().max().copied();
            assert!(
                last < Some(10 * rtt),
                "round trip {rtt:?}: the last {last:?}"
            );
        }
    }

    /// One search nothing answers after an IOC reboot costs the recall rung
    /// the one period libca's timer waits for a round with a reply missing
    /// (`searchTimer.cpp:349-356`): the rest of the rung's line stays there
    /// and is answered after it.
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn one_unanswered_search_holds_up_an_ioc_reboot_by_one_period() {
        let (answered, state) =
            rebooted(&std::collections::HashSet::from([REBOOTED_PVS / 2])).await;
        let period = rung_period(LAST_RUNG, &state.rtte, state.tick);
        let bound = 2 * period + Duration::from_secs(1);
        let last = answered.iter().max().copied();
        assert!(
            last < Some(bound),
            "the last answered {last:?} after the IOC returned, past {bound:?}"
        );
    }

    /// A dead IOC's thousand PVs spread through the recall rung's line after
    /// another IOC's reboot, so nearly every round loses a reply: the rung,
    /// one round a period, still sends its whole line within the ring's
    /// window, and each live search is answered by then.
    #[cfg(ca_beacon_monitor)]
    #[epics_macros_rs::epics_test]
    async fn unanswered_searches_through_the_line_hold_up_a_reboot_at_most_the_window() {
        let dead = (REBOOTED_PVS / 2..REBOOTED_PVS / 2 + 1_000).collect();
        let (answered, state) = rebooted(&dead).await;
        let bound = state.tick * (RING_SPILL_WINDOW as u32 + 1);
        let last = answered.iter().max().copied();
        assert!(
            last < Some(bound),
            "the last answered {last:?} after the IOC returned, past {bound:?}"
        );
    }

    /// An IOC crash-looping under procServ raises a beacon anomaly every
    /// 30 s over five thousand ring searches nothing answers. The recall
    /// rung sends each search it takes within the ring's window, so none
    /// waits past the max search period.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn recurring_beacon_anomalies_leave_no_ring_search_unsent() {
        const N: u32 = 5_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            ring_search(&mut state, cid, cid as usize % N_SEARCH_BUCKETS, 10);
        }
        let max_search_period = state.tick * N_SEARCH_BUCKETS as u32;
        let end = deadline_after(t0, max_search_period * 3);
        let mut run = Run::new(&mut state, t0);
        let mut anomaly = deadline_after(t0, Duration::from_secs(5));
        let mut last: HashMap<u32, Instant> = (0..N).map(|cid| (cid, t0)).collect();
        let mut worst = Duration::ZERO;
        while run.clock < end {
            if anomaly <= run.next_at(&state) {
                state.beacon_anomaly(anomaly);
                anomaly = deadline_after(anomaly, Duration::from_secs(30));
                continue;
            }
            for cid in run.step(&mut state) {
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

    /// At the 60 s max search period the early rungs end at 1.024 s, below the
    /// 2 s tick: a beacon anomaly's ring searches go out at that period, each
    /// within the ring's window.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn a_beacon_anomaly_at_the_shortest_max_search_period_paces_the_ring_searches() {
        const N: u32 = 3_000;
        let t0 = Instant::now();
        let mut state = SearchEngineState::with_attempts(
            std::sync::Arc::new(dashmap::DashMap::new()),
            MIN_NORMAL_TICK.get(),
            t0,
        );
        for cid in 0..N {
            ring_search(&mut state, cid, 20, 20);
        }
        state.beacon_anomaly(t0);

        let mut run = Run::new(&mut state, t0);
        let window = state.tick * RING_SPILL_WINDOW as u32;
        let mut unsent: std::collections::HashSet<u32> = (0..N).collect();
        while run.next_at(&state) - t0 <= window {
            let sent = run.step(&mut state);
            assert!(sent.len() <= N as usize / 10, "{} at once", sent.len());
            for cid in sent {
                unsent.remove(&cid);
            }
        }
        assert!(unsent.is_empty(), "{} not sent in {window:?}", unsent.len());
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
                    sought: false,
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
    /// answering, the resends stay paced: no second sees more datagrams than
    /// each early rung's expiries in it, one apiece, and every search spread
    /// over the ring's window less two ticks, one a cohort's joins may span
    /// and one before its first expiry: the most a rung's floor sends in an
    /// expiry.
    #[cfg(ca_beacon_monitor)]
    #[test]
    fn repeated_beacon_anomalies_stay_paced() {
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
                let waiting = state.rungs[RECALL_RUNG].req.cids().count();
                state.beacon_anomaly(at);
                moved += state.rungs[RECALL_RUNG].req.cids().count() - waiting;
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
        let longest = build_search_payload(14_999, b"PV:14999").len();
        let per_datagram = (MAX_UDP_SEND - CaHeader::SIZE) / longest;
        let floor = 15_000usize
            .div_ceil(RING_SPILL_WINDOW - 2)
            .div_ceil(per_datagram);
        let bound: usize = floor
            + (0..state.rungs.len())
                .map(|i| {
                    (Duration::from_secs(1).as_secs_f64()
                        / rung_period(i, &state.rtte, state.tick).as_secs_f64())
                    .ceil() as usize
                })
                .sum::<usize>();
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

    /// Each address-list request reaches the destinations.
    ///
    /// Async because the destination list lives inside `UdpTransport`,
    /// whose construction binds the SEARCH socket — the point of the sum type
    /// is that there is no way to hold UDP destinations without the socket
    /// that would transmit to them. Runs on both backends, which is what makes
    /// it the mutation-path coverage for the exec backend's pumped socket too.
    #[epics_macros_rs::epics_test]
    async fn an_address_list_request_reaches_the_destinations() {
        let mut state = SearchEngineState::new();
        let mut transport =
            SearchTransport::bind_udp(SearchDests::empty()).expect("bind UDP transport");
        let a: SocketAddr = "10.0.0.7:5064".parse().unwrap();
        let b: SocketAddr = "10.0.0.8:5064".parse().unwrap();

        handle_request_or_addr(&mut state, &mut transport, SearchRequest::AddAddress(a));
        assert_eq!(transport.dests(), [a]);
        #[cfg(all(feature = "client", tokio_backend))]
        {
            use crate::discovery::DiscoveryEvent;
            let scan = SearchRequest::Scanned {
                backend: 0,
                addrs: vec![b],
            };
            handle_request_or_addr(&mut state, &mut transport, scan);
            assert_eq!(transport.dests(), [a, b]);
            let event = DiscoveryEvent::Removed {
                instance: "ioc".into(),
                addr: b,
            };
            let removed = SearchRequest::Discovery { backend: 0, event };
            handle_request_or_addr(&mut state, &mut transport, removed);
            assert_eq!(transport.dests(), [a]);
        }

        let set = SearchRequest::SetAddressList(vec![b]);
        handle_request_or_addr(&mut state, &mut transport, set);
        assert_eq!(transport.dests(), [b]);
    }

    /// The same requests on a [`SearchTransport::NameServersOnly`]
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
        #[cfg(all(feature = "client", tokio_backend))]
        {
            let scan = SearchRequest::Scanned {
                backend: 0,
                addrs: vec![a],
            };
            handle_request_or_addr(&mut state, &mut transport, scan);
        }
        assert!(
            transport.dests().is_empty(),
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
            SearchRequest::Connected {
                cid: 1,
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
            SearchRequest::DialFailed {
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

    /// Ten thousand channels enter the ring at once. No tick searches
    /// more of them for the first time than the cap, and each is searched
    /// within the window; the next tick's bucket alone would take them all,
    /// a burst of 239 datagrams per destination.
    #[test]
    fn searches_entering_the_ring_together_are_spread_over_the_window() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            ring_search(&mut state, cid, 0, 0);
        }

        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        let mut unsearched: std::collections::HashSet<u32> = (0..N).collect();
        let mut now = t0;
        for tick in 1..=RING_SPILL_WINDOW {
            now = deadline_after(now, state.tick);
            let first = tick_cids(&mut state, now)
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
    #[test]
    fn the_busiest_tick_after_a_large_batch_stays_at_the_cap() {
        const N: u32 = 10_000;
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in 0..N {
            ring_search(&mut state, cid, 0, 0);
        }

        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        let mut now = t0;
        let mut busiest = (0, 0);
        for tick in 1..=4 * N_SEARCH_BUCKETS {
            now = deadline_after(now, state.tick);
            let searched = tick_cids(&mut state, now).len();
            busiest = busiest.max((searched, tick));
        }
        assert!(
            busiest.0 <= cap,
            "tick {} searched {}, past {cap}",
            busiest.1,
            busiest.0
        );
        let held: usize = state.ring.buckets().iter().map(BTreeSet::len).sum();
        assert_eq!(held, N as usize, "searches lost from the ring");
    }

    /// The channels a governor's tick releases search in the order they were
    /// made, whichever was governed first.
    #[test]
    fn governed_channels_search_again_in_the_order_they_were_made() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        for cid in (1..=60).rev() {
            schedule(&mut state, cid, SearchReason::Undialable, t0);
        }
        release_governed(&mut state, t0);
        let mut sent = Vec::new();
        while sent.len() < 60 {
            let due = state.next_due().expect("released channels search");
            for cid in state.expire_due(due).iter().flat_map(|f| searches(f).1) {
                if !sent.contains(&cid) {
                    sent.push(cid);
                }
            }
        }
        assert!(sent.into_iter().eq(1..=60));
    }

    /// A refused or undialable channel sits in no list, whatever
    /// re-schedules it, until the governor's tick puts it on the first early
    /// rung as a new search.
    #[test]
    fn a_refused_channel_waits_for_the_governor() {
        for first in [SearchReason::Refused, SearchReason::Undialable] {
            governed_until_the_tick(first);
        }
    }

    fn governed_until_the_tick(first: SearchReason) {
        let mut state = SearchEngineState::new();
        for reason in [first, SearchReason::Reconnect, SearchReason::Initial] {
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
        assert_eq!(state.rungs[0].req.cids().collect::<Vec<_>>(), [3]);
        release_governed(&mut state, Instant::now());
        assert_eq!(state.pending[&3].slot, slot);
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    /// pvxs `tickSearch` (`client.cpp:1193-1196`): each re-send is due one
    /// bucket later than the last, up to the whole ring, where it lands back
    /// on the bucket it was sent from.
    #[test]
    fn a_re_send_is_due_one_bucket_later_each_attempt() {
        let current = 7;
        assert_eq!(escalated_due(current, 1), (current + 1) % N_SEARCH_BUCKETS);
        assert_eq!(escalated_due(current, 2), (current + 2) % N_SEARCH_BUCKETS);
        assert_eq!(
            escalated_due(current, 10),
            (current + 10) % N_SEARCH_BUCKETS
        );
        assert_eq!(escalated_due(current, N_SEARCH_BUCKETS as u32), current);
        assert_eq!(escalated_due(current, 1_000_000), current);
    }

    /// A ring holding `n` searches in each `(bucket, n)`, each placed in the
    /// bucket it was due in.
    fn ring_holding(buckets: &[(usize, u32)]) -> SearchRing {
        let mut ring = SearchRing::new();
        let mut cid = 0;
        for &(bucket, n) in buckets {
            for _ in 0..n {
                assert_eq!(ring.insert(cid, bucket), bucket);
                cid += 1;
            }
        }
        ring
    }

    /// A search due in a full bucket spills forward past every full one,
    /// never back to an earlier bucket, and one due in a bucket with room
    /// stays there whatever the buckets after it hold.
    #[test]
    fn a_search_due_in_a_full_bucket_spills_forward_past_every_full_one() {
        let floor = RING_BUCKET_FLOOR as u32;
        let mut ring = ring_holding(&[(6, floor), (7, floor)]);
        assert_eq!(ring.insert(1_000, 6), 8);

        let mut ring = ring_holding(&[(7, floor)]);
        assert_eq!(ring.insert(1_000, 6), 6);
    }

    /// A bucket below the cap takes a search due in it; one at the cap
    /// spills it.
    #[test]
    fn a_bucket_spills_at_the_cap() {
        let mut ring = ring_holding(&[(6, RING_BUCKET_FLOOR as u32 - 1)]);
        assert_eq!(ring.insert(1_000, 6), 6);
        assert_eq!(ring.insert(1_001, 6), 7);
    }

    /// Boosted searches take no place at the cap, so one that enters the ring
    /// meanwhile is not pushed back; one whose boost ends when its bucket is
    /// full spills like any other.
    #[test]
    fn a_boosted_search_takes_no_place_in_its_bucket() {
        let floor = RING_BUCKET_FLOOR as u32;
        let mut ring = ring_holding(&[(6, floor)]);
        assert_eq!(ring.boost(6, |_| false).len(), RING_BUCKET_FLOOR);
        assert!(ring.boost(6, |_| false).is_empty());
        for cid in 1_000..1_000 + floor {
            assert_eq!(ring.insert(cid, 6), 6);
        }
        let boosted = *ring.buckets()[6].first().unwrap();
        assert_eq!(ring.end_boost(boosted, 6), 7);
        assert_eq!(ring.buckets()[6].len(), 2 * RING_BUCKET_FLOOR - 1);
        assert_eq!(ring.buckets()[7], BTreeSet::from([boosted]));
    }

    /// Five thousand re-sends due in one bucket, a reconnect storm's first
    /// re-arm, spread over the window with no bucket past the cap.
    #[test]
    fn a_mass_due_in_one_bucket_spreads_at_the_cap() {
        const N: u32 = 5_000;
        let mut ring = SearchRing::new();
        for cid in 0..N {
            let b = ring.insert(cid, 1);
            assert!((1..1 + RING_SPILL_WINDOW).contains(&b), "{cid} in {b}");
        }
        let cap = (N as usize).div_ceil(RING_SPILL_WINDOW);
        let held: Vec<usize> = ring.buckets().iter().map(BTreeSet::len).collect();
        assert_eq!(held.iter().sum::<usize>(), N as usize);
        assert!(held.iter().all(|&n| n <= cap), "{held:?} past {cap}");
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
        let transport = SearchTransport::bind_udp(SearchDests::of(&[sniffer_addr]))
            .expect("bind the engine's UDP socket");
        let engine_handle = tokio::spawn(run_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            transport,
            name_servers(vec![], crate::client::transport::TEST_CONN_TMO),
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

    /// A DNS server that answers nothing stops no SEARCH: the one below is
    /// sent while the lookup of the other destination's name hangs.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn searches_go_on_while_a_host_name_is_looked_up() {
        static DNS: crate::client::HeldResolver = crate::client::HeldResolver::new();
        if own_process::rerun_with_env(&[
            ("EPICS_CA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_CA_DNS_REFRESH_SECS", "1"),
        ]) {
            return;
        }
        let ioc = tokio::net::UdpSocket::bind("127.0.0.1:0")
            .await
            .expect("bind the searched IOC");
        let ioc_addr = ioc.local_addr().expect("its address");
        let mut dests = SearchDests::of(&[ioc_addr]);
        dests.push_host(crate::client::AddrEntry::host(
            "silent",
            Ipv4Addr::LOCALHOST,
            ioc_addr.port(),
            |_| DNS.resolve(),
        ));
        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let transport = SearchTransport::bind_udp(dests).expect("bind the engine's UDP socket");
        let engine = tokio::spawn(run_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            transport,
            name_servers(vec![], crate::client::transport::TEST_CONN_TMO),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
            MIN_NORMAL_TICK,
        ));
        DNS.wait_begun();

        let pv = "TEST:CA:DNS:PV";
        req_tx
            .send(SearchRequest::Schedule {
                cid: 7,
                pv_name: pv.into(),
                reason: SearchReason::Initial,
            })
            .expect("the engine runs");
        let mut buf = [0u8; 4096];
        let searched = async {
            loop {
                let n = ioc.recv(&mut buf).await.expect("receive a SEARCH");
                if buf[..n].windows(pv.len()).any(|w| w == pv.as_bytes()) {
                    return;
                }
            }
        };
        // Half the time the lookup hangs for.
        let searched = tokio::time::timeout(fact_budget::FACT_BUDGET / 2, searched).await;
        DNS.answer(Ipv4Addr::LOCALHOST);
        engine.abort();
        searched.expect("a SEARCH while the lookup hangs");
    }

    /// End-to-end retry schedule of a search nothing answers, at the
    /// live scheduler level — unit tests cover the early rungs and
    /// [`escalated_due`] in isolation, but only this test catches
    /// a drift between them and the live expiry and tick loops.
    ///
    /// With the engine at C's 60 s lower bound for
    /// `EPICS_CA_MAX_SEARCH_PERIOD` the ring's tick is 60/30 = 2 s, so
    /// the six early rungs of 32 ms to 1.024 s each send the search
    /// once, the first retry 96 ms after the first search; the search
    /// then hands over to the ring, whose pvxs `nSearch+1` escalation
    /// resends it ~2 s and then ~4 s apart. The hand-over waits for the
    /// tick alone, which comes at any moment after the last rung's search.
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
        let transport = SearchTransport::bind_udp(SearchDests::of(&[sniffer_addr]))
            .expect("bind the engine's UDP socket");
        let engine_handle = tokio::spawn(run_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            transport,
            name_servers(vec![], crate::client::transport::TEST_CONN_TMO),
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
            handed_over <= Duration::from_millis(2000 + 1000),
            "the ring should send the search the last early rung left \
             unanswered at its next tick; it came {handed_over:?} after the \
             last rung's; sent at {packet_times:?}"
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
    /// `SearchDests::from_env` and then through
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
    /// reach the listener.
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
        let circuit = NsTask::spawn(stale, crate::client::transport::TEST_CONN_TMO);
        let accepted =
            tokio::time::timeout(std::time::Duration::from_secs(10), listener.accept()).await;
        circuit.task.abort();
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

        let mut dests = SearchDests::from_env();
        assert!(
            dests.current().is_empty(),
            "precondition: an empty EPICS_CA_ADDR_LIST with AUTO_ADDR_LIST=NO \
             must yield no UDP SEARCH destination; got {dests:?}"
        );

        // Control, and the reason the assertion below is not a tautology: the
        // UDP transport built from this very configuration DOES bind sockets.
        let udp = SearchTransport::bind_udp(dests).expect("bind_udp must succeed on the host");
        assert!(
            !udp.bound_udp_addrs().is_empty(),
            "control: the UDP transport must bind a SEARCH \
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
                }
            }
        });

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            name_servers(
                vec![ns_entry(ns_addr)],
                crate::client::transport::TEST_CONN_TMO,
            ),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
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
            Some(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
            None => panic!("search-response channel closed before a reply arrived"),
        }
    }

    /// A circuit of a current name server, up before anything was searched.
    fn circuit_up_now() -> NameCircuit {
        NameCircuit {
            minor: CA_MINOR_VERSION,
            up: Instant::now(),
        }
    }

    /// What a mock name server does with a circuit once it accepted it.
    #[derive(Clone, Copy)]
    enum NsDoes {
        /// Sends VERSION, as rsrv does, and answers no search.
        Greets,
        GreetsAndDrops,
        /// Drops 8 bytes into its VERSION.
        DropsGreeting,
        /// Is a web server.
        SpeaksHttp,
        /// Greets, and has none of the channels.
        Answers,
        /// Drops 8 bytes into a reply.
        AnswersAndDrops,
        /// Answers unasked and reads nothing.
        AnswersUnread,
        /// Drops once it has answered the echo.
        AnswersEchoAndDrops,
        Drops,
    }

    /// What a mock name server saw, in order.
    enum NsSaw {
        Dialled(NsDial),
        Searched(u32),
        /// The client closed the circuit.
        Closed,
    }

    struct NsDial {
        circuit: std::net::TcpStream,
        /// Before anything was done with it.
        at: Instant,
    }

    /// A name server on its own thread, so that it serves either backend. It
    /// has one circuit at a time.
    struct MockNs {
        addr: SocketAddr,
        saw: mpsc::UnboundedReceiver<NsSaw>,
    }

    impl MockNs {
        /// `does(n)` is for the `n`th circuit. A dropped one is half-closed, so
        /// that `Closed` follows the client's own end of it.
        fn start(does: fn(usize) -> NsDoes) -> Self {
            use std::io::{Read, Write};
            let listener =
                std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server bind");
            let addr = listener.local_addr().expect("mock name-server addr");
            let (tx, saw) = mpsc::unbounded_channel();
            std::thread::spawn(move || {
                for (n, stream) in listener.incoming().enumerate() {
                    let mut stream = stream.expect("accept");
                    let dial = NsDial {
                        circuit: stream.try_clone().expect("a second handle"),
                        at: Instant::now(),
                    };
                    if tx.send(NsSaw::Dialled(dial)).is_err() {
                        return;
                    }
                    let does = does(n);
                    let mut version = CaHeader::new(CA_PROTO_VERSION);
                    version.count = CA_MINOR_VERSION;
                    let version = version.to_bytes();
                    let reply = CaHeader::new(CA_PROTO_SEARCH).to_bytes();
                    let greeting = match does {
                        NsDoes::Drops => vec![],
                        NsDoes::DropsGreeting => version[..8].to_vec(),
                        NsDoes::SpeaksHttp => b"HTTP/1.1 400 Bad Request\r\n\r\n".to_vec(),
                        NsDoes::AnswersAndDrops => [&version[..], &reply[..8]].concat(),
                        NsDoes::AnswersUnread => {
                            let reply = CaHeader::new(CA_PROTO_NOT_FOUND).to_bytes();
                            [&version[..], &reply[..]].concat()
                        }
                        NsDoes::Greets
                        | NsDoes::GreetsAndDrops
                        | NsDoes::Answers
                        | NsDoes::AnswersEchoAndDrops => version.to_vec(),
                    };
                    let _ = stream.write_all(&greeting);
                    if matches!(does, NsDoes::AnswersUnread) {
                        continue;
                    }
                    if !matches!(
                        does,
                        NsDoes::Greets | NsDoes::Answers | NsDoes::AnswersEchoAndDrops
                    ) {
                        let _ = stream.shutdown(std::net::Shutdown::Write);
                    }
                    let mut head = [0u8; CaHeader::SIZE];
                    while stream.read_exact(&mut head).is_ok() {
                        let hdr = CaHeader::from_bytes(&head).expect("a CA header");
                        let mut body = vec![0u8; hdr.postsize as usize];
                        if stream.read_exact(&mut body).is_err() {
                            break;
                        }
                        if hdr.cmmd == CA_PROTO_SEARCH {
                            if matches!(does, NsDoes::Answers) {
                                let mut reply = CaHeader::new(CA_PROTO_NOT_FOUND);
                                reply.cid = hdr.cid;
                                let _ = stream.write_all(&reply.to_bytes());
                            }
                            let _ = tx.send(NsSaw::Searched(hdr.cid));
                        }
                        if hdr.cmmd == CA_PROTO_ECHO {
                            let _ = stream.write_all(&head);
                            if matches!(does, NsDoes::AnswersEchoAndDrops) {
                                let _ = stream.shutdown(std::net::Shutdown::Write);
                            }
                        }
                    }
                    let _ = tx.send(NsSaw::Closed);
                }
            });
            Self { addr, saw }
        }

        async fn next(&mut self) -> NsSaw {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, self.saw.recv())
                .await
                .expect("nothing happened at the name server")
                .expect("the name server's thread ended")
        }

        async fn dialled(&mut self) -> NsDial {
            match self.next().await {
                NsSaw::Dialled(dial) => dial,
                NsSaw::Searched(cid) => panic!("expected a dial, saw a search for {cid}"),
                NsSaw::Closed => panic!("expected a dial, saw the circuit close"),
            }
        }

        async fn closed(&mut self) {
            assert!(matches!(self.next().await, NsSaw::Closed));
        }

        async fn searched(&mut self) -> u32 {
            match self.next().await {
                NsSaw::Searched(cid) => cid,
                NsSaw::Dialled(_) => panic!("expected a search, saw a dial"),
                NsSaw::Closed => panic!("expected a search, saw the circuit close"),
            }
        }

        /// Whether nothing at all happens at the name server for `window`.
        async fn idle_for(&mut self, window: Duration) -> bool {
            epics_base_rs::runtime::task::timeout(window, self.saw.recv())
                .await
                .is_err()
        }
    }

    /// An engine that is through with each batch of replies at once.
    fn idle_engine(
        reactor: &epics_base_rs::runtime::task::Reactor,
    ) -> mpsc::UnboundedSender<ParsedDatagram> {
        let (tx, mut replies) = mpsc::unbounded_channel();
        reactor.spawn(async move { while replies.recv().await.is_some() {} });
        tx
    }

    /// `run_nameserver_connection` for `entry`, with the engine's ends of what
    /// joins them. A channel is searching unless the test says otherwise.
    struct NsTask {
        searches: mpsc::Sender<Vec<u8>>,
        searching: tokio::sync::watch::Sender<bool>,
        came_back: std::sync::Arc<tokio::sync::Notify>,
        task: epics_base_rs::runtime::task::TaskHandle<()>,
    }

    impl NsTask {
        fn spawn(entry: crate::client::AddrEntry, conn_tmo: Duration) -> Self {
            let reactor = epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor");
            let (searches, out_rx) = mpsc::channel(8);
            let (searching, searching_rx) = tokio::sync::watch::channel(true);
            let came_back = std::sync::Arc::new(tokio::sync::Notify::new());
            let task = reactor.spawn(run_nameserver_connection(
                reactor.clone(),
                entry,
                name_client(conn_tmo),
                out_rx,
                idle_engine(&reactor),
                EngineLink {
                    searching: searching_rx,
                    came_back: came_back.clone(),
                },
            ));
            Self {
                searches,
                searching,
                came_back,
                task,
            }
        }

        fn search(&self, cid: u32) {
            ns_try_send(&self.searches, build_search_payload(cid, b"PV"));
        }

        /// Searches for the next `cid` every 50 ms until `ns` is dialled.
        async fn search_until_dialled(&self, ns: &mut MockNs, cid: &mut u32) -> NsDial {
            loop {
                *cid += 1;
                self.search(*cid);
                // not-a-wait: the period of the searches.
                let period = Duration::from_millis(50);
                if let Ok(Some(NsSaw::Dialled(dial))) =
                    epics_base_rs::runtime::task::timeout(period, ns.saw.recv()).await
                {
                    return dial;
                }
            }
        }

        /// Whether the task said, or says within `window`, that its name server
        /// came back.
        async fn came_back(&self, window: Duration) -> bool {
            epics_base_rs::runtime::task::timeout(window, self.came_back.notified())
                .await
                .is_ok()
        }

        /// The engine goes; the task must end.
        async fn shut_down(self) {
            drop(self.searches);
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, self.task)
                .await
                .expect("the task outlived its engine")
                .expect("the task panicked");
        }
    }

    /// No dial in these tests may owe itself to this one running out.
    const NS_CONN_TMO_NEVER: Duration = Duration::from_secs(3600);

    /// For what must not come.
    const NS_IDLE: Duration = Duration::from_millis(500);

    /// An `EPICS_CA_CONN_TMO` that keeps every pause this short.
    const NS_SHORT_PAUSE: Duration = Duration::from_millis(100);

    /// An address every host refuses to connect to at once, without a packet.
    const NS_UNDIALABLE: Ipv4Addr = Ipv4Addr::new(224, 0, 0, 1);

    fn is_first_pause(ended: Instant, dial: &NsDial) {
        let paused = dial.at - ended;
        assert!(
            (FIRST_REDIAL_PAUSE..FIRST_REDIAL_PAUSE * 4).contains(&paused),
            "{paused:?}"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_name_server_whose_circuit_ended_is_dialled_after_the_pause_searched_or_not() {
        let mut ns = MockNs::start(|_| NsDoes::Answers);
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let mut dial = ns.dialled().await;
        for mut cid in [1, 101] {
            task.search(cid);
            assert_eq!(ns.searched().await, cid);
            let ended = Instant::now();
            dial.circuit
                .shutdown(std::net::Shutdown::Write)
                .expect("shutdown");
            ns.closed().await;
            dial = if cid == 1 {
                ns.dialled().await
            } else {
                let next = task.search_until_dialled(&mut ns, &mut cid).await;
                task.search(cid + 1);
                let sent = ns.searched().await;
                assert!(sent < (101 + cid) / 2, "the pause's searches are lost");
                next
            };
            is_first_pause(ended, &dial);
        }
        assert!(!task.came_back(NS_IDLE).await, "it had not been away");
        task.shut_down().await;
    }

    #[epics_macros_rs::epics_test]
    async fn the_searches_an_ended_circuit_did_not_take_are_not_sent_on_the_next() {
        use epics_base_rs::runtime::task::timeout;
        let mut ns = MockNs::start(|n| match n {
            0 => NsDoes::AnswersUnread,
            _ => NsDoes::Answers,
        });
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let stalled = ns.dialled().await.circuit;
        let old = build_search_payload(1, b"PV").repeat(1 << 17);
        while timeout(NS_IDLE, task.searches.send(old.clone()))
            .await
            .is_ok()
        {}
        stalled
            .shutdown(std::net::Shutdown::Both)
            .expect("shutdown");
        ns.dialled().await;
        task.search(2);
        assert_eq!(ns.searched().await, 2);
        task.shut_down().await;
    }

    /// Nothing dials, and what was searched then does not go out later.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_whose_circuit_ended_is_not_dialled_while_nothing_searches() {
        let mut ns = MockNs::start(|_| NsDoes::Answers);
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let first = ns.dialled().await;
        task.search(1);
        assert_eq!(ns.searched().await, 1);
        task.searching.send_replace(false);
        let ended = Instant::now();
        first
            .circuit
            .shutdown(std::net::Shutdown::Both)
            .expect("shutdown");
        ns.closed().await;
        for _ in 0..5 {
            // One made after the pause is the next circuit's.
            if ended.elapsed() < FIRST_REDIAL_PAUSE / 2 {
                task.search(2);
            }
            assert!(ns.idle_for(NS_IDLE / 10).await);
        }
        let idle = ns.idle_for(FIRST_REDIAL_PAUSE + NS_IDLE).await;
        assert!(idle, "a dial with nothing to search");
        task.searching.send_replace(true);
        task.search(3);
        ns.dialled().await;
        assert_eq!(ns.searched().await, 3);
        task.shut_down().await;
    }

    /// However much is searched. One that comes back each time is not away, so
    /// the engine is not told to search again.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_dies_inside_every_reply_is_dialled_once_per_first_pause() {
        let mut ns = MockNs::start(|_| NsDoes::AnswersAndDrops);
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let mut last = ns.dialled().await.at;
        for _ in 0..3 {
            let dial = task.search_until_dialled(&mut ns, &mut 0).await;
            is_first_pause(last, &dial);
            last = dial.at;
        }
        assert!(!task.came_back(NS_IDLE).await, "it had not been away");
        task.shut_down().await;
    }

    /// Behind a proxy that drops idle circuits, say.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_whose_circuit_ended_unsearched_had_not_been_away() {
        let mut ns = MockNs::start(|_| NsDoes::AnswersEchoAndDrops);
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let mut last = ns.dialled().await.at;
        for _ in 0..3 {
            ns.closed().await;
            let dial = ns.dialled().await;
            is_first_pause(last, &dial);
            last = dial.at;
        }
        assert!(!task.came_back(Duration::ZERO).await);
        task.shut_down().await;
    }

    /// `does` is no answer: the pause goes on growing whatever is searched, and
    /// the engine is not told to search again. An answer ends that; the searches
    /// of the pause before it are the engine's to make again.
    async fn is_dialled_after_a_growing_pause(does: fn(usize) -> NsDoes) {
        let mut ns = MockNs::start(does);
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        let first = ns.dialled().await.at;
        let mut cid = 0;
        let second = task.search_until_dialled(&mut ns, &mut cid).await.at;
        assert!(second - first >= FIRST_REDIAL_PAUSE);
        assert!(!task.came_back(NS_IDLE).await, "told without an answer");

        let pausing_from = cid;
        let third = task.search_until_dialled(&mut ns, &mut cid).await;
        assert!(third.at - second >= FIRST_REDIAL_PAUSE * 2);
        assert!(task.came_back(fact_budget::FACT_BUDGET).await);
        task.search(cid + 1);
        let sent = ns.searched().await;
        assert!(sent > (pausing_from + cid) / 2, "sent one of the pause's");
        while sent <= cid && !matches!(ns.next().await, NsSaw::Searched(n) if n > cid) {}

        let ended = Instant::now();
        third
            .circuit
            .shutdown(std::net::Shutdown::Both)
            .expect("shutdown");
        ns.closed().await;
        is_first_pause(ended, &ns.dialled().await);
        task.shut_down().await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_drops_every_circuit_is_dialled_after_a_growing_pause() {
        is_dialled_after_a_growing_pause(|n| match n {
            0 | 1 => NsDoes::Drops,
            _ => NsDoes::Answers,
        })
        .await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_greets_and_drops_is_dialled_after_a_growing_pause() {
        is_dialled_after_a_growing_pause(|n| match n {
            0 | 1 => NsDoes::GreetsAndDrops,
            _ => NsDoes::Answers,
        })
        .await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_drops_inside_its_greeting_is_dialled_after_a_growing_pause() {
        is_dialled_after_a_growing_pause(|n| match n {
            0 | 1 => NsDoes::DropsGreeting,
            _ => NsDoes::Answers,
        })
        .await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_web_server_named_as_a_name_server_is_dialled_after_a_growing_pause() {
        is_dialled_after_a_growing_pause(|n| match n {
            0 | 1 => NsDoes::SpeaksHttp,
            _ => NsDoes::Answers,
        })
        .await;
    }

    #[test]
    fn the_redial_pause_doubles_up_to_conn_tmo() {
        let mut last = None;
        let pauses: Vec<u64> = (0..8)
            .map(|_| {
                let pause = redial_pause(last, Duration::from_secs(30));
                last = Some(pause);
                pause.as_secs()
            })
            .collect();
        assert_eq!(pauses, [1, 2, 4, 8, 16, 30, 30, 30]);
        let short = Duration::from_millis(100);
        assert_eq!(redial_pause(None, short), short);
    }

    /// The first address refuses; the name server is where its name points at
    /// the second lookup (epics-base#488).
    #[epics_macros_rs::epics_test]
    async fn a_name_server_that_refused_is_dialled_again_only_while_a_channel_searches() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static LOOKUPS: AtomicUsize = AtomicUsize::new(0);
        let mut ns = MockNs::start(|_| NsDoes::Greets);
        let entry = crate::client::AddrEntry::host("ns", NS_UNDIALABLE, ns.addr.port(), |_| {
            Ok(match LOOKUPS.fetch_add(1, Ordering::SeqCst) {
                0 => NS_UNDIALABLE,
                _ => Ipv4Addr::LOCALHOST,
            })
        });
        let task = NsTask::spawn(entry, NS_SHORT_PAUSE);
        task.searching.send_replace(false);
        assert!(ns.idle_for(NS_IDLE).await, "a dial with nothing to search");
        assert_eq!(LOOKUPS.load(Ordering::SeqCst), 1);
        task.searching.send_replace(true);
        ns.dialled().await;
        assert!(task.came_back(fact_budget::FACT_BUDGET).await);
        task.shut_down().await;
    }

    /// An engine whose only searches go to `entries`.
    fn spawn_ns_engine(
        entries: Vec<crate::client::AddrEntry>,
    ) -> (
        mpsc::UnboundedSender<SearchRequest>,
        mpsc::UnboundedReceiver<SearchResponse>,
    ) {
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            reactor.clone(),
            name_servers(entries, NS_SHORT_PAUSE),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
        )
        .expect("a name-server list");
        reactor.spawn(engine);
        (req_tx, resp_rx)
    }

    fn schedule_request(cid: u32) -> SearchRequest {
        SearchRequest::Schedule {
            cid,
            pv_name: "PV".into(),
            reason: SearchReason::Initial,
        }
    }

    /// The channel's eighth search is four seconds after its first and its
    /// ninth four after that, unless the name server's return brings it on.
    #[epics_macros_rs::epics_test]
    async fn a_waiting_channel_is_searched_at_once_when_a_name_server_is_back() {
        use std::sync::atomic::{AtomicBool, Ordering};
        static UP: AtomicBool = AtomicBool::new(false);
        let mut live = MockNs::start(|_| NsDoes::Greets);
        let mut away = MockNs::start(|_| NsDoes::Greets);
        let away_entry =
            crate::client::AddrEntry::host("ns", NS_UNDIALABLE, away.addr.port(), |_| {
                Ok(match UP.load(Ordering::SeqCst) {
                    true => Ipv4Addr::LOCALHOST,
                    false => NS_UNDIALABLE,
                })
            });
        let (requests, _responses) = spawn_ns_engine(vec![ns_entry(live.addr), away_entry]);
        requests.send(schedule_request(7)).expect("the engine");
        live.dialled().await;
        for _ in 0..8 {
            assert_eq!(live.searched().await, 7);
        }
        UP.store(true, Ordering::SeqCst);
        let back = away.dialled().await.at;
        assert_eq!(away.searched().await, 7);
        let waited = back.elapsed();
        assert!(
            waited < Duration::from_secs(2),
            "the channel waited {waited:?}, for its own next search"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn a_refusing_name_server_is_dialled_only_while_a_channel_is_pending() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static DIALS: AtomicUsize = AtomicUsize::new(0);
        async fn dials_past(n: usize) {
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while DIALS.load(Ordering::SeqCst) <= n {
                    epics_base_rs::runtime::task::yield_now().await;
                }
            })
            .await
            .expect("no further dial");
        }
        async fn dials_in_a_while() -> usize {
            let before = DIALS.load(Ordering::SeqCst);
            // not-a-wait: the window in which no dial may come.
            epics_base_rs::runtime::task::sleep(NS_IDLE).await;
            DIALS.load(Ordering::SeqCst) - before
        }
        let entry = crate::client::AddrEntry::host("ns", NS_UNDIALABLE, 5064, |_| {
            DIALS.fetch_add(1, Ordering::SeqCst);
            Ok(NS_UNDIALABLE)
        });
        let (requests, _responses) = spawn_ns_engine(vec![entry]);
        dials_past(0).await;
        assert_eq!(dials_in_a_while().await, 0, "nothing was searched");
        requests.send(schedule_request(7)).expect("the engine");
        dials_past(3).await;
        requests
            .send(SearchRequest::Cancel { cid: 7 })
            .expect("the engine");
        // The one under way when the engine took the request.
        assert!(dials_in_a_while().await <= 1);
        assert_eq!(dials_in_a_while().await, 0, "the channel was given up");
    }

    /// Every channel an early rung past the first or the ring holds; one on the
    /// first rung keeps its place there, and a governed one stays governed.
    #[test]
    fn a_name_servers_return_moves_the_waiting_searches_to_the_first_rung() {
        let t0 = Instant::now();
        let mut state = engine(t0);
        schedule(&mut state, 9, SearchReason::Initial, t0);
        let now = step_until(&mut state, 9, |state, _| {
            matches!(state.pending[&9].slot, Slot::EarlyResp { rung: 3, .. })
        });
        schedule(&mut state, 8, SearchReason::Initial, now);
        schedule(&mut state, 3, SearchReason::Refused, now);
        ring_search(&mut state, 5, 2, 2);
        let on_rung = state.pending[&8].slot;

        state.search_anew(now);

        let rung: Vec<u32> = state.rungs[0].req.cids().collect();
        assert_eq!(rung, [8, 5, 9]);
        assert_eq!(state.pending[&8].slot, on_rung);
        assert_eq!(state.pending[&5].attempt, 0);
        assert_eq!(state.pending[&3].slot, Slot::Governed);
        assert!(state.rungs[3].is_idle());
        assert!(state.ring.buckets().iter().all(BTreeSet::is_empty));
    }

    /// The searches queued during a dial go out on it, up to the queue's
    /// depth; the engine is never held up.
    #[epics_macros_rs::epics_test]
    async fn the_searches_of_a_dial_are_held_for_its_circuit() {
        static DNS: crate::client::HeldResolver = crate::client::HeldResolver::new();
        let mut ns = MockNs::start(|_| NsDoes::Greets);
        let entry =
            crate::client::AddrEntry::host("ns", NS_UNDIALABLE, ns.addr.port(), |_| DNS.resolve());
        let task = NsTask::spawn(entry, NS_CONN_TMO_NEVER);
        let depth = task.searches.max_capacity() as u32;
        for cid in 0..=depth {
            let search = build_search_payload(cid, b"PV");
            epics_base_rs::runtime::task::timeout(
                fact_budget::FACT_BUDGET,
                task.searches.send(search),
            )
            .await
            .expect("the dial held the queue up")
            .expect("the task ended");
        }
        while task.searches.capacity() < depth as usize {
            epics_base_rs::runtime::task::yield_now().await;
        }
        DNS.answer(Ipv4Addr::LOCALHOST);
        ns.dialled().await;
        for cid in 0..depth {
            assert_eq!(ns.searched().await, cid);
        }
        assert!(
            ns.idle_for(NS_IDLE).await,
            "more was held than the queue's depth"
        );
        task.shut_down().await;
    }

    #[epics_macros_rs::epics_test]
    async fn the_name_server_task_ends_with_the_engine_in_every_wait() {
        // Looking the name up.
        static DNS: crate::client::HeldResolver = crate::client::HeldResolver::new();
        let entry = crate::client::AddrEntry::host("ns", NS_UNDIALABLE, 5064, |_| DNS.resolve());
        NsTask::spawn(entry, NS_CONN_TMO_NEVER).shut_down().await;
        DNS.answer(NS_UNDIALABLE);

        // In the pause after a dial that failed.
        let task = NsTask::spawn(ns_entry((NS_UNDIALABLE, 5064).into()), NS_CONN_TMO_NEVER);
        task.search(1);
        while task.searches.capacity() < task.searches.max_capacity() {
            epics_base_rs::runtime::task::yield_now().await;
        }
        task.shut_down().await;

        // After it, with nothing to search.
        static LOOKUPS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let entry = crate::client::AddrEntry::host("ns", NS_UNDIALABLE, 5064, |_| {
            LOOKUPS.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            Ok(NS_UNDIALABLE)
        });
        let task = NsTask::spawn(entry, NS_SHORT_PAUSE);
        while LOOKUPS.load(std::sync::atomic::Ordering::SeqCst) < 2 {
            epics_base_rs::runtime::task::yield_now().await;
        }
        task.searching.send_replace(false);
        // not-a-wait: long past the pause; the task ends whichever wait it is in.
        epics_base_rs::runtime::task::sleep(NS_SHORT_PAUSE * 3).await;
        task.shut_down().await;

        // On a circuit, and in the pause after one.
        let mut ns = MockNs::start(|n| match n {
            1 => NsDoes::AnswersAndDrops,
            _ => NsDoes::Greets,
        });
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        ns.dialled().await;
        task.shut_down().await;
        ns.closed().await;
        let task = NsTask::spawn(ns_entry(ns.addr), NS_CONN_TMO_NEVER);
        ns.dialled().await;
        ns.closed().await;
        task.shut_down().await;
    }

    /// A search held during a dial went out when the circuit came up, so its
    /// reply times the round trip from there: from its round, a slow dial
    /// would lift the estimate past the early rungs.
    #[test]
    fn a_circuits_reply_is_timed_from_the_later_of_its_round_and_the_circuit() {
        let ms = Duration::from_millis;
        let at = Instant::now();
        let round = SendRound {
            seq_begin: 5,
            seq_end: 5,
            at,
        };
        let now = deadline_after(at, ms(900));
        let timed = |of| round.round_trip(of, now);
        let up = |after| Answers::Circuit {
            up: deadline_after(at, after),
        };
        assert_eq!(timed(up(ms(890))), Some(0.010));
        assert_eq!(timed(up(ms(0))), Some(0.9));
        let earlier = Answers::Circuit { up: at };
        let later_round = SendRound {
            at: deadline_after(at, ms(880)),
            ..round
        };
        assert_eq!(later_round.round_trip(earlier, now), Some(0.020));
        assert_eq!(timed(Answers::Unnumbered), Some(0.9));
        assert_eq!(timed(Answers::Datagram(5)), Some(0.9));
        assert_eq!(timed(Answers::Datagram(4)), None);
        assert_eq!(timed(Answers::Datagram(6)), None);
    }

    /// An `EPICS_CA_NAME_SERVERS` peer that accepts, keeps reading and never
    /// answers is retired on the bound every CA TCP connection is held to —
    /// `CircuitWatchdog::retire_bound(conn_tmo)`, i.e. `echo_idle_secs` of
    /// quiet plus `ECHO_TIMEOUT_SECS` for the `CA_PROTO_ECHO` probe to come
    /// back.
    ///
    /// A name server that accepts and goes silent is retired on the circuit
    /// bound: TCP itself never gives up on a *silent but reachable* peer.
    ///
    /// Retirement is observed from the peer's side, as a SECOND accept: the
    /// client redials for a channel nobody answers. Against a reader that
    /// never retires the circuit the first accept is the only one there will
    /// ever be, so this test times out.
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
        // plus one second and the pause before the redial: ~7 s of
        // real waiting for a property whose failure mode is "no second accept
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

        let (req_tx, req_rx) = mpsc::unbounded_channel();
        let (resp_tx, _resp_rx) = mpsc::unbounded_channel();
        let engine = name_servers_only_search_engine(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor"),
            name_servers(vec![ns_entry(ns_addr)], conn_tmo),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let _engine_handle = tokio::spawn(engine);

        // The circuit is dialled by `run_engine` itself, so the first accept
        // needs no search request.
        tokio::time::timeout(Duration::from_secs(30), accept_rx.recv())
            .await
            .expect("the engine must dial the name server")
            .expect("accept channel closed");

        req_tx
            .send(SearchRequest::Schedule {
                cid: 1,
                pv_name: "NOBODY:HAS:IT".into(),
                reason: SearchReason::Initial,
            })
            .expect("schedule send");

        // From here the peer says nothing at all. Retirement (the watchdog's
        // verdict) plus the pause before the redial is the whole budget.
        let budget = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo)
            + Duration::from_secs(12);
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

    /// Retiring the circuit releases the socket *then*, not at the next dial.
    ///
    /// The watchdog ends the reader, but a CA circuit's descriptor lives until
    /// **both** halves are gone. With the wait for the next dial in the same
    /// scope as the halves, the send half would stay alive until the next
    /// search: on a hosted build (`into_split`, which has no
    /// shutdown-on-reader-drop) the connection would stay ESTABLISHED after
    /// the peer had been declared unresponsive, and on the blocking backend
    /// the descriptor would stay allocated after `ReaderPumpGuard` had already
    /// shut the socket down — which is what a descriptor census on target
    /// sees. `serve_nameserver_circuit` owns the halves and the wait is in its
    /// caller, so returning releases them.
    ///
    /// Measured from the peer, which is where the difference is observable: the
    /// FIN must arrive on the bound, though nothing is searched and so no dial
    /// ever follows.
    ///
    /// Real time on a shrunk `conn_tmo`, for the reason
    /// `a_silent_name_server_is_retired_on_the_circuit_bound` gives — and here the peer's `accept` and its EOF are both real events,
    /// so a virtual clock would have measured neither.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn retiring_a_name_service_circuit_closes_it_before_the_next_dial() {
        use tokio::io::AsyncReadExt;
        use tokio::net::TcpListener;

        let conn_tmo = Duration::from_secs(1);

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
            name_servers(vec![ns_entry(ns_addr)], conn_tmo),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
        )
        .expect("name-servers-only engine must build with a non-empty NS list");
        let _engine_handle = tokio::spawn(engine);

        let bound = crate::client::transport::CircuitWatchdog::retire_bound(conn_tmo);
        // Generous enough to absorb the dial and the probe round trip.
        let allowed = bound + Duration::from_millis(1_500);
        let held = tokio::time::timeout(bound + Duration::from_secs(30), eof_rx.recv())
            .await
            .expect("the retired circuit must close; the peer saw no FIN at all")
            .expect("eof channel closed");
        assert!(
            held <= allowed,
            "the socket outlived its retirement: held {held:?}, bound {bound:?}"
        );
    }

    /// How far the name-server tests whose peer stops reading let the pump
    /// run ahead of its reads, so the pump blocks when the peer stops whatever
    /// the kernel buffers; see `transport::PeerWindow`.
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
        let (outgoing_tx, outgoing_rx) = mpsc::channel(64);
        for _ in 0..32 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let replies = NameReplies::new(idle_engine(&reactor));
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
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &replies,
                None,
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

        let (outgoing_tx, outgoing_rx) = mpsc::channel(64);
        for _ in 0..32 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let replies = NameReplies::new(idle_engine(&reactor));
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
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &replies,
                None,
            )
            .await
        });
        // Accepted and never read; the stream stays open in the join handle
        // until the join below.
        let peer = std::thread::spawn(move || ns_listener.accept().expect("accept"));

        let end = timeout(fact_budget::FACT_BUDGET, circuit)
            .await
            .expect("the pump outlived its reader's verdict")
            .expect("the circuit task panicked");
        assert!(matches!(end, NameserverCircuitEnd::Unanswered));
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
        const BACKLOG: usize = 32 << 20;
        const PACE: Duration = Duration::from_secs(10);
        // Ahead of the peer by far more than one read, so the peer behind
        // its pace finds bytes at once instead of waiting on the pump.
        let window = crate::client::transport::PeerWindow::new(1 << 20);
        let peer_window = window.clone();

        let (outgoing_tx, outgoing_rx) = mpsc::channel(64);
        for _ in 0..BACKLOG >> 20 {
            outgoing_tx
                .try_send(vec![0xFF; 1 << 20])
                .expect("preload fits the channel");
        }
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let replies = NameReplies::new(idle_engine(&reactor));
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
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &replies,
                None,
            )
            .await;
            (end, Instant::now())
        });
        // The backlog over `PACE` or more: the peer sleeps only while ahead
        // of that schedule, so a late wake or a short read is made up rather
        // than added to it. The retired circuit closes the socket, which
        // ends the peer; closed before the whole backlog is in, it drops
        // `drained_tx` unsent.
        let (drained_tx, drained_rx) = tokio::sync::oneshot::channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            let started = Instant::now();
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
                    let due = deadline_after(started, PACE.mul_f64(taken as f64 / BACKLOG as f64));
                    std::thread::sleep(due.saturating_duration_since(Instant::now()));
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
        assert!(matches!(end, NameserverCircuitEnd::Unanswered));
        assert!(
            retired_at <= deadline_after(drained_at, bound + Duration::from_secs(1)),
            "retired {:?} after the backlog drained, bound {bound:?}",
            retired_at - drained_at
        );
        peer.join().expect("the mock name server panicked");
        drop(outgoing_tx);
    }

    /// `serve_nameserver_circuit` to `ns_addr`, with the engine's end of its
    /// replies.
    fn spawn_circuit(
        ns_addr: SocketAddr,
        conn_tmo: Duration,
    ) -> (
        mpsc::Sender<Vec<u8>>,
        mpsc::UnboundedReceiver<ParsedDatagram>,
        epics_base_rs::runtime::task::TaskHandle<NameserverCircuitEnd>,
    ) {
        let (outgoing_tx, outgoing_rx) = mpsc::channel(1);
        let (engine, replies) = mpsc::unbounded_channel();
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let circuit_reactor = reactor.clone();
        let circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                crate::client::transport::split_circuit(stream, conn_tmo),
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &NameReplies::new(engine),
                None,
            )
            .await
        });
        (outgoing_tx, replies, circuit)
    }

    /// One of `numbered_replies` with its payload.
    const REPLY: usize = 1024;

    /// Replies to the searches of channels `0..n`, in that order.
    fn numbered_replies(n: u32) -> Vec<u8> {
        (0..n)
            .flat_map(|cid| {
                let mut reply = CaHeader::new(CA_PROTO_SEARCH);
                reply.cid = 0xffff_ffff;
                reply.available = cid;
                reply.postsize = (REPLY - CaHeader::SIZE) as u16;
                let mut bytes = reply.to_bytes().to_vec();
                bytes.resize(REPLY, 0);
                bytes
            })
            .collect()
    }

    /// More than the sockets of both sides hold between them.
    const FLOOD: u32 = (32 << 20) / REPLY as u32;

    /// Writes `flood` until the client stops reading, says so, then writes the
    /// rest as the client takes it. `false` once the circuit is closed.
    fn write_flood(
        stream: &mut std::net::TcpStream,
        flood: &[u8],
        held: &mpsc::UnboundedSender<usize>,
    ) -> bool {
        use std::io::Write;
        // Not a write timeout: one that passes on Windows leaves unsaid how
        // much was sent.
        stream.set_nonblocking(true).unwrap();
        let mut sent = 0;
        let mut refused = 0;
        while sent < flood.len() {
            // Windows takes one write whole, however long it is.
            let end = flood.len().min(sent + (64 << 10));
            match stream.write(&flood[sent..end]) {
                Ok(n) => {
                    sent += n;
                    refused = 0;
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    refused += 1;
                    if refused == 100 {
                        let _ = held.send(sent);
                    }
                    // not-a-wait: how often a full socket is tried.
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => return false,
            }
        }
        stream.set_nonblocking(false).unwrap();
        let _ = held.send(sent);
        true
    }

    /// An engine that takes nothing holds its name server back, and once it
    /// takes the replies again it gets every one, in order.
    #[epics_macros_rs::epics_test]
    async fn a_name_server_is_not_read_while_its_replies_wait_and_none_is_lost() {
        use epics_base_rs::runtime::task::timeout;

        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let flood = numbered_replies(FLOOD);
        let (_searches, mut replies, _circuit) = spawn_circuit(ns_addr, Duration::from_secs(30));
        let (held_tx, mut held) = mpsc::unbounded_channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            assert!(write_flood(&mut stream, &flood, &held_tx), "circuit closed");
            stream
        });

        let sent = timeout(fact_budget::FACT_BUDGET, held.recv())
            .await
            .expect("the name server neither finished nor was held back")
            .expect("the mock name server panicked");
        assert!(
            sent < FLOOD as usize * REPLY,
            "the circuit was read to the end while the engine took nothing"
        );

        let mut next = 0;
        while next < FLOOD {
            let (batch, from, _circuit, _unhandled) =
                timeout(fact_budget::FACT_BUDGET, replies.recv())
                    .await
                    .expect("the circuit handed on no more replies")
                    .expect("the circuit ended");
            assert_eq!(from, ns_addr);
            for head in batch.chunks(REPLY) {
                let hdr = CaHeader::from_bytes(head).expect("whole messages");
                assert_eq!(hdr.available, next, "a reply lost or out of order");
                next += 1;
            }
        }
        drop(peer.join().expect("the mock name server panicked"));
    }

    /// A circuit that is not being read outlives neither its engine nor the
    /// queue of searches.
    #[epics_macros_rs::epics_test]
    async fn a_circuit_whose_replies_wait_ends_with_its_engine() {
        use epics_base_rs::runtime::task::timeout;

        for engine_gone in [true, false] {
            let ns_listener =
                std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
            let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
            let (searches, replies, circuit) = spawn_circuit(ns_addr, Duration::from_secs(30));
            let (held_tx, mut held) = mpsc::unbounded_channel();
            let peer = std::thread::spawn(move || {
                let (mut stream, _peer) = ns_listener.accept().expect("accept");
                write_flood(&mut stream, &numbered_replies(FLOOD), &held_tx)
            });
            timeout(fact_budget::FACT_BUDGET, held.recv())
                .await
                .expect("the name server was not held back")
                .expect("the mock name server panicked");

            let (kept_searches, kept_replies) = if engine_gone {
                drop(replies);
                (Some(searches), None)
            } else {
                drop(searches);
                (None, Some(replies))
            };
            let end = timeout(fact_budget::FACT_BUDGET, circuit)
                .await
                .expect("the circuit outlived its engine")
                .expect("the circuit task panicked");
            assert_eq!(engine_gone, !matches!(end, NameserverCircuitEnd::Shutdown));
            assert!(!peer.join().expect("the mock name server panicked"));
            drop((kept_searches, kept_replies));
        }
    }

    /// The client's next ECHO, whole. `None` once the circuit is closed.
    fn next_probe(stream: &mut std::net::TcpStream) -> Option<[u8; CaHeader::SIZE]> {
        use std::io::Read;
        let mut head = [0u8; CaHeader::SIZE];
        loop {
            stream.read_exact(&mut head).ok()?;
            let hdr = CaHeader::from_bytes(&head).expect("a CA header");
            let mut body = vec![0u8; hdr.postsize as usize];
            stream.read_exact(&mut body).ok()?;
            if hdr.cmmd == CA_PROTO_ECHO {
                return Some(head);
            }
        }
    }

    /// Takes the replies until `peer`, which returns the circuit it was probed
    /// on a second time, has ended.
    async fn assert_probed_again(
        mut replies: mpsc::UnboundedReceiver<ParsedDatagram>,
        peer: std::thread::JoinHandle<Option<std::net::TcpStream>>,
    ) {
        let drain = async { while replies.recv().await.is_some() {} };
        let peer = epics_base_rs::runtime::task::spawn_blocking(move || peer.join());
        let probed_again = tokio::select! {
            () = drain => None,
            peer = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, peer) => peer
                .expect("no second probe")
                .expect("joined")
                .expect("the mock name server panicked"),
        };
        assert!(
            probed_again.is_some(),
            "the circuit was retired though its name server had answered"
        );
    }

    /// C `CA_ECHO_TIMEOUT`.
    const ECHO_WINDOW: Duration = Duration::from_secs(5);

    /// A probe whose window ends while the circuit is not read retires no
    /// circuit: its answer may be in what is unread (C
    /// `tcpRecvWatchdog.cpp:54-57`), or behind it, so the window starts again
    /// when the circuit is read again.
    #[epics_macros_rs::epics_test]
    async fn an_answer_behind_replies_that_wait_is_not_a_missed_probe() {
        use epics_base_rs::runtime::task::{deadline_after, sleep_until, timeout};
        use std::io::Write;

        // Made first: the probe's window is running once it is needed.
        let flood = numbered_replies(FLOOD);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let (_searches, replies, _circuit) = spawn_circuit(ns_addr, Duration::from_secs(1));
        let (held_tx, mut held) = mpsc::unbounded_channel();
        let (probed_tx, mut probed) = mpsc::unbounded_channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            let probe = next_probe(&mut stream)?;
            let _ = probed_tx.send(epics_base_rs::runtime::task::Instant::now());
            if !write_flood(&mut stream, &flood, &held_tx) {
                return None;
            }
            // not-a-wait: the answer is still on its way when the engine has taken the replies.
            std::thread::sleep(Duration::from_millis(500));
            stream.write_all(&probe).ok()?;
            next_probe(&mut stream).map(|_| stream)
        });

        timeout(fact_budget::FACT_BUDGET, held.recv())
            .await
            .expect("the circuit was not probed, or its name server not held back")
            .expect("the mock name server panicked");
        // not-a-wait: past the probe's window, to just before a second one
        // that began at its end would end too.
        sleep_until(deadline_after(
            probed.recv().await.expect("the probe"),
            2 * ECHO_WINDOW - Duration::from_millis(250),
        ))
        .await;
        assert_probed_again(replies, peer).await;
    }

    /// As above for a circuit read again just before the window ends.
    #[epics_macros_rs::epics_test]
    async fn an_answer_soon_after_replies_that_waited_is_not_a_missed_probe() {
        use epics_base_rs::runtime::task::{deadline_after, sleep_until, timeout};
        use std::io::Write;

        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let (_searches, mut replies, _circuit) = spawn_circuit(ns_addr, Duration::from_secs(1));
        let (probed_tx, mut probed) = mpsc::unbounded_channel();
        let (read_again, is_read_again) = std::sync::mpsc::channel::<()>();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            let probe = next_probe(&mut stream)?;
            let _ = probed_tx.send(epics_base_rs::runtime::task::Instant::now());
            stream.write_all(&numbered_replies(1)).ok()?;
            is_read_again.recv().ok()?;
            // not-a-wait: past the end of the window the wait left.
            std::thread::sleep(Duration::from_millis(500));
            stream.write_all(&probe).ok()?;
            next_probe(&mut stream).map(|_| stream)
        });

        let waits = timeout(fact_budget::FACT_BUDGET, replies.recv())
            .await
            .expect("the circuit was not probed")
            .expect("the circuit ended");
        // not-a-wait: to just before the end of the probe's window.
        sleep_until(deadline_after(
            probed.recv().await.expect("the probe"),
            ECHO_WINDOW - Duration::from_millis(250),
        ))
        .await;
        drop(waits);
        read_again.send(()).expect("the mock name server panicked");
        assert_probed_again(replies, peer).await;
    }

    /// The two halves of a circuit whose name server takes the one search sent
    /// while the reader looks for bytes at the end of the probe's window.
    struct TakesAtTheEnd {
        window: epics_base_rs::runtime::task::Instant,
        blocked: std::sync::mpsc::Receiver<std::task::Waker>,
        takes: std::sync::Arc<std::sync::atomic::AtomicBool>,
        told: std::sync::mpsc::Receiver<()>,
        read_again: mpsc::UnboundedSender<()>,
    }
    struct TakenAtTheEnd {
        greeted: bool,
        blocked: std::sync::mpsc::Sender<std::task::Waker>,
        takes: std::sync::Arc<std::sync::atomic::AtomicBool>,
        told: std::sync::mpsc::Sender<()>,
    }
    impl tokio::io::AsyncRead for TakesAtTheEnd {
        fn poll_read(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            _buf: &mut tokio::io::ReadBuf<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            if self.takes.load(Ordering::SeqCst) {
                let _ = self.read_again.send(());
            } else if epics_base_rs::runtime::task::Instant::now() >= self.window {
                let budget = fact_budget::FACT_BUDGET;
                let pump = self.blocked.recv_timeout(budget).expect("a held send");
                self.takes.store(true, Ordering::SeqCst);
                pump.wake();
                self.told.recv_timeout(budget).expect("the pump's next");
            }
            std::task::Poll::Pending
        }
    }
    impl tokio::io::AsyncWrite for TakenAtTheEnd {
        fn poll_write(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
            bytes: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            if self.greeted && !self.takes.load(Ordering::SeqCst) {
                let _ = self.blocked.send(cx.waker().clone());
                return std::task::Poll::Pending;
            }
            self.greeted = true;
            std::task::Poll::Ready(Ok(bytes.len()))
        }
        /// After the search was taken, and the reader's watchdog told of it.
        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            if self.takes.load(Ordering::SeqCst) {
                let _ = self.told.send(());
            }
            std::task::Poll::Ready(Ok(()))
        }
        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    /// A name server that took a held search by the time the probe's window is
    /// judged is not retired, however late the reader comes to know: C restarts
    /// the window under the mutex the expiry takes
    /// (`tcpRecvWatchdog.cpp:174-188`).
    #[epics_macros_rs::epics_test]
    async fn a_backlog_that_moved_before_the_verdict_restarts_the_probes_window() {
        // The circuit probes after a second; no send is given up.
        let watchdog = crate::client::transport::CircuitWatchdog::new(Duration::from_secs(1));
        let conn_tmo = Duration::from_secs(300);
        let probed = watchdog.expiry().expect("an armed watchdog");
        let (blocked_tx, blocked) = std::sync::mpsc::channel();
        let (told_tx, told) = std::sync::mpsc::channel();
        let (read_again_tx, mut read_again) = mpsc::unbounded_channel();
        let takes = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let reader = TakesAtTheEnd {
            window: epics_base_rs::runtime::task::deadline_after(probed, ECHO_WINDOW),
            blocked,
            takes: takes.clone(),
            told,
            read_again: read_again_tx,
        };
        let writer = TakenAtTheEnd {
            greeted: false,
            blocked: blocked_tx,
            takes,
            told: told_tx,
        };
        let (searches, outgoing_rx) = mpsc::channel(1);
        ns_try_send(&searches, build_search_payload(1, b"PV"));
        let (engine, _replies) = mpsc::unbounded_channel();
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let bridge = epics_base_rs::runtime::task::BlockingBridge::capture();
        let (ended_tx, mut ended) = tokio::sync::oneshot::channel();
        // The pump runs here, so that it can go on while the reader is held.
        let pump = std::thread::spawn(move || {
            let end = bridge.block_on(serve_nameserver_circuit(
                &reactor,
                SocketAddr::from(([127, 0, 0, 1], 1)),
                (reader, writer, watchdog),
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &NameReplies::new(engine),
                None,
            ));
            let _ = ended_tx.send(end);
        });
        let kept = tokio::select! {
            _ = &mut ended => false,
            Some(()) = read_again.recv() => true,
        };
        drop(searches);
        if kept {
            let _ = ended.await.expect("the circuit panicked");
        }
        pump.join().expect("the circuit panicked");
        assert!(kept, "a circuit that was draining is retired");
    }

    /// Fails every write once `broken`, and says so.
    struct Breakable<W> {
        writer: W,
        broken: std::sync::Arc<std::sync::atomic::AtomicBool>,
        failed: mpsc::UnboundedSender<()>,
    }
    impl<W: tokio::io::AsyncWrite + Unpin> tokio::io::AsyncWrite for Breakable<W> {
        fn poll_write(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
            bytes: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            if self.broken.load(Ordering::SeqCst) {
                let _ = self.failed.send(());
                return std::task::Poll::Ready(Err(std::io::ErrorKind::BrokenPipe.into()));
            }
            std::pin::Pin::new(&mut self.writer).poll_write(cx, bytes)
        }
        fn poll_flush(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::pin::Pin::new(&mut self.writer).poll_flush(cx)
        }
        fn poll_shutdown(
            mut self: std::pin::Pin<&mut Self>,
            cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::pin::Pin::new(&mut self.writer).poll_shutdown(cx)
        }
    }

    /// A circuit that can send no more, and whose name server closes nothing
    /// and goes on talking, ends [`LAST_REPLIES`] later, or with the client,
    /// for which no reply is needed. The searches made meanwhile are left for
    /// the next one.
    #[epics_macros_rs::epics_test]
    async fn a_circuit_that_can_send_no_more_is_not_read_for_ever() {
        use epics_base_rs::runtime::task::{sleep, timeout};
        use tokio::io::AsyncWriteExt;

        for (engine_gone, shut_down) in [(false, false), (true, false), (false, true)] {
            let conn_tmo = Duration::from_secs(300);
            let ns_addr = SocketAddr::from(([127, 0, 0, 1], 1));
            let (ours, mut peer) = tokio::io::duplex(4096);
            let (reader, writer) = tokio::io::split(ours);
            let broken = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
            let (failed_tx, mut failed) = mpsc::unbounded_channel();
            let writer = Breakable {
                writer,
                broken: broken.clone(),
                failed: failed_tx,
            };
            let (searches, outgoing_rx) = mpsc::channel(64);
            let (engine, mut batches) = mpsc::unbounded_channel();
            let reactor = epics_base_rs::runtime::task::Reactor::current()
                .expect("the test driver enters an executor");
            let circuit_reactor = reactor.clone();
            let mut circuit = reactor.spawn(async move {
                let mut queue = NameQueue::new(outgoing_rx);
                let end = serve_nameserver_circuit(
                    &circuit_reactor,
                    ns_addr,
                    (
                        reader,
                        writer,
                        crate::client::transport::CircuitWatchdog::new(conn_tmo),
                    ),
                    &name_client(conn_tmo),
                    &mut queue,
                    &NameReplies::new(engine),
                    None,
                )
                .await;
                (end, queue.held.len() + queue.outgoing_rx.len())
            });
            peer.write_all(&numbered_replies(1)).await.expect("a reply");
            drop(batches.recv().await.expect("the circuit ended"));

            broken.store(true, Ordering::SeqCst);
            ns_try_send(&searches, build_search_payload(1, b"PV"));
            failed.recv().await.expect("the circuit ended");
            let failed_at = Instant::now();
            let mut batches = (!engine_gone).then_some(batches);
            let mut searches = (!shut_down).then_some(searches);
            let mut searched = 0;
            let (ended, waiting) = timeout(2 * LAST_REPLIES, async {
                loop {
                    tokio::select! {
                        end = &mut circuit => return end.expect("the circuit task panicked"),
                        // not-a-wait: how often the name server talks.
                        () = sleep(Duration::from_millis(300)) => {
                            if let Some(batches) = &mut batches {
                                let _ = peer.write_all(&numbered_replies(1)).await;
                                while batches.try_recv().is_ok() {}
                            }
                            if let Some(searches) = &mut searches {
                                ns_try_send(searches, build_search_payload(2, b"PV"));
                                searched += 1;
                            }
                        }
                    }
                }
            })
            .await
            .expect("the circuit is still read");
            assert_eq!(shut_down, matches!(ended, NameserverCircuitEnd::Shutdown));
            assert!(!matches!(ended, NameserverCircuitEnd::Unanswered));
            let read_for = failed_at.elapsed();
            let at_once = read_for < LAST_REPLIES / 2;
            assert_eq!(engine_gone || shut_down, at_once, "{read_for:?}");
            assert!(
                waiting >= searched / 2,
                "{waiting} of {searched} searches left"
            );
        }
    }

    /// The replies a name server had sent when its circuit could send no more
    /// all reach the engine, read by then or not.
    #[epics_macros_rs::epics_test]
    async fn replies_sent_before_a_send_fails_are_all_handed_on() {
        use epics_base_rs::runtime::task::timeout;
        use std::io::{Read, Write};
        use std::sync::Arc;
        use std::sync::atomic::AtomicBool;

        // More than one read takes, less than the sockets hold.
        const SENT: u32 = 48;
        let conn_tmo = Duration::from_secs(30);
        let ns_listener =
            std::net::TcpListener::bind("127.0.0.1:0").expect("mock name-server listener bind");
        let ns_addr = ns_listener.local_addr().expect("mock name-server addr");
        let (sent_tx, sent_rx) = tokio::sync::oneshot::channel();
        let peer = std::thread::spawn(move || {
            let (mut stream, _peer) = ns_listener.accept().expect("accept");
            stream.write_all(&numbered_replies(SENT)).expect("replies");
            let _ = sent_tx.send(());
            // Open until the client has closed.
            let mut rest = [0u8; 1024];
            while matches!(stream.read(&mut rest), Ok(1..)) {}
        });

        let broken = Arc::new(AtomicBool::new(false));
        let (failed_tx, mut failed) = mpsc::unbounded_channel();
        let (searches, outgoing_rx) = mpsc::channel(1);
        let (engine, mut replies) = mpsc::unbounded_channel();
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let circuit_reactor = reactor.clone();
        let circuit_broken = broken.clone();
        let circuit = reactor.spawn(async move {
            let (stream, _probe) = crate::client::transport::dial_ca(ns_addr, conn_tmo)
                .await
                .expect("dial the mock name server");
            let (reader, writer, watchdog) =
                crate::client::transport::split_circuit(stream, conn_tmo);
            let writer = Breakable {
                writer,
                broken: circuit_broken,
                failed: failed_tx,
            };
            serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                (reader, writer, watchdog),
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &NameReplies::new(engine),
                None,
            )
            .await
        });

        let first = timeout(fact_budget::FACT_BUDGET, replies.recv())
            .await
            .expect("no reply read")
            .expect("the circuit ended");
        timeout(fact_budget::FACT_BUDGET, sent_rx)
            .await
            .expect("the replies fit the sockets")
            .expect("the mock name server panicked");
        broken.store(true, Ordering::SeqCst);
        ns_try_send(&searches, build_search_payload(SENT, b"PV"));
        timeout(fact_budget::FACT_BUDGET, failed.recv())
            .await
            .expect("the search was not sent")
            .expect("the circuit ended");

        let mut taken = first.0.len();
        drop(first);
        while let Some((batch, ..)) = timeout(fact_budget::FACT_BUDGET, replies.recv())
            .await
            .expect("the circuit neither handed on a reply nor ended")
        {
            taken += batch.len();
        }
        assert_eq!(taken, SENT as usize * REPLY, "replies lost");
        assert!(matches!(
            circuit.await.expect("the circuit task panicked"),
            NameserverCircuitEnd::Answered
        ));
        peer.join().expect("the mock name server panicked");
    }

    /// A message that is there to be read is read before a deadline that has
    /// passed is acted on.
    #[cfg(tokio_backend)]
    #[tokio::test(start_paused = true)]
    async fn a_message_there_to_be_read_comes_before_a_passed_deadline() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let conn_tmo = Duration::from_secs(1);
        let ns_addr = SocketAddr::from(([127, 0, 0, 1], 1));
        let (ours, mut peer) = tokio::io::duplex(4096);
        let (reader, writer) = tokio::io::split(ours);
        let (searches, outgoing_rx) = mpsc::channel(1);
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the test driver enters an executor");
        let replies = NameReplies::new(idle_engine(&reactor));
        let circuit_reactor = reactor.clone();
        let circuit = reactor.spawn(async move {
            serve_nameserver_circuit(
                &circuit_reactor,
                ns_addr,
                (
                    reader,
                    writer,
                    crate::client::transport::CircuitWatchdog::new(conn_tmo),
                ),
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &replies,
                None,
            )
            .await
        });
        let reply = CaHeader::new(CA_PROTO_NOT_FOUND).to_bytes();
        // An order left to chance passes each round half the time.
        for _ in 0..16 {
            // The circuit runs next once both hold: `advance` moves the clock
            // before it yields.
            peer.write_all(&reply).await.unwrap();
            tokio::time::advance(conn_tmo + Duration::from_millis(200)).await;
        }
        drop(searches);
        assert!(matches!(
            circuit.await.expect("the circuit task panicked"),
            NameserverCircuitEnd::Shutdown
        ));
        let mut wrote = Vec::new();
        peer.read_to_end(&mut wrote).await.unwrap();
        while !wrote.is_empty() {
            let hdr = CaHeader::from_bytes(&wrote).expect("whole messages");
            assert_ne!(hdr.cmmd, CA_PROTO_ECHO, "probed a name server that talks");
            wrote.drain(..CaHeader::SIZE + hdr.postsize as usize);
        }
    }

    /// A send that stalls while our own reader holds the name server back
    /// starts no probe (C `tcpSendWatchdog.cpp:46-50`).
    #[test]
    fn a_stall_while_replies_wait_is_not_the_name_servers() {
        let addr = SocketAddr::from(([127, 0, 0, 1], 1));
        let (engine_tx, mut engine) = mpsc::unbounded_channel();
        let replies = NameReplies::new(engine_tx);
        let (notices_tx, mut notices) = mpsc::unbounded_channel();
        let mut watch = PumpWatch {
            addr,
            notices: &notices_tx,
            replies: &replies,
            stall_warned: false,
        };
        assert!(replies.hand_on(&numbered_replies(1), addr, circuit_up_now()));
        assert!(matches!(
            crate::client::transport::SendWatch::stalled(&mut watch),
            crate::client::transport::OnStall::Resume
        ));
        assert!(notices.try_recv().is_err());

        drop(engine.try_recv().expect("the batch"));
        assert!(matches!(
            crate::client::transport::SendWatch::stalled(&mut watch),
            crate::client::transport::OnStall::Wait
        ));
        assert!(matches!(notices.try_recv(), Ok(PumpNotice::Stalled)));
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
        let (outgoing_tx, outgoing_rx) = mpsc::channel(1);
        let reactor = Reactor::current().expect("the test driver enters an executor");
        let replies = NameReplies::new(idle_engine(&reactor));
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
                &name_client(conn_tmo),
                &mut NameQueue::new(outgoing_rx),
                &replies,
                None,
            )
            .await;
            (end, Instant::now())
        });
        // The retired circuit closes the socket, which ends the peer; closed
        // while it still answers, it drops `unanswered_tx` unsent.
        let (unanswered_tx, unanswered_rx) = tokio::sync::oneshot::channel();
        let peer = std::thread::spawn(move || {
            let (stream, _peer) = ns_listener.accept().expect("accept");
            // not-a-wait: the tick of the 300 ms VERSION chatter; the loop ends when the circuit closes.
            let mut stream = fact_budget::with_read_timeout(&stream, Duration::from_millis(50));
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
        assert!(matches!(end, NameserverCircuitEnd::Answered));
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
    /// parses it.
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
            name_servers(
                vec![ns_entry(ns_addr)],
                crate::client::transport::TEST_CONN_TMO,
            ),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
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
                    Some(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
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
            name_servers(
                vec![ns_entry(ns_addr)],
                crate::client::transport::TEST_CONN_TMO,
            ),
            req_rx,
            resp_tx,
            std::sync::Arc::new(dashmap::DashMap::new()),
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
                    Some(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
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

    /// After a channel connected to server A is torn
    /// down (ServerDisconnect / TcpClosed) and re-searched, a SEARCH
    /// reply from a legitimately-different server B must resolve as a
    /// normal `Found`, NOT a false `MultiplyDefined` (`ECA_DBLCHNL`).
    ///
    /// The coordinator enqueues `Schedule{Reconnect}` on disconnect;
    /// the search-engine task and the coordinator are decoupled, and
    /// `tokio::select!` can pick a ready UDP/TCP reply arm before the
    /// queued request arm. The engine drains `request_rx` (via
    /// `drain_pending_requests`) at the top of every reply arm so the
    /// `Schedule{Reconnect}` — which invalidates `resolved` through
    /// `remove_channel` — is always applied before the reply is
    /// parsed, matching libca's single-thread ordering
    /// (`cac.cpp:589-659`).
    ///
    /// Parsed before the drain, the server-B reply would find server
    /// A's stale `resolved` entry, trip the `prev_addr != server_addr`
    /// branch and emit `MultiplyDefined`.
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
            circuit_up_now(),
            &resp_tx,
        );
        match resp_rx.try_recv() {
            Ok(SearchResponse::Found { server_addr, .. }) => {
                assert_eq!(server_addr, server_a);
            }
            Ok(SearchResponse::MultiplyDefined { .. }) => {
                panic!("first reply must resolve as Found, not MultiplyDefined")
            }
            Ok(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
            Err(e) => panic!("expected Found from server A, got recv error {e:?}"),
        }
        handle_request(
            &mut state,
            SearchRequest::Connected {
                cid,
                server_addr: server_a,
            },
            Instant::now(),
        );
        assert!(
            state.resolved.contains_key(&cid),
            "resolved entry kept past Connected"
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
        //    time. The engine drains queued requests before parsing it.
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
            circuit_up_now(),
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
            Ok(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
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
        let mut reported = Vec::new();
        for server in [server_a, server_b, server_b, server_c, server_c, server_b] {
            handle_tcp_response(
                &mut state,
                &search_reply(cid, server),
                server,
                circuit_up_now(),
                &resp_tx,
            );
            match resp_rx.try_recv() {
                Ok(SearchResponse::Found { server_addr, .. }) => assert_eq!(server_addr, server_a),
                Ok(SearchResponse::MultiplyDefined {
                    prev_addr,
                    new_addr,
                    ..
                }) => {
                    assert_eq!(prev_addr, server_a);
                    reported.push(new_addr);
                }
                Ok(SearchResponse::Unanswered { .. }) => panic!("no name was sought"),
                Err(_) => {}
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
        let mut reported = Vec::new();
        for server in replies {
            handle_tcp_response(
                &mut state,
                &search_reply(cid, server),
                server,
                circuit_up_now(),
                &resp_tx,
            );
            if let Ok(SearchResponse::MultiplyDefined { new_addr, .. }) = resp_rx.try_recv() {
                reported.push(new_addr);
            }
        }
        assert_eq!(
            state.resolved[&cid].reported.len(),
            MULTIPLY_DEFINED_REPORTED_CAP
        );
        let expected: Vec<_> = (0..1000).map(other).chain([other(999)]).collect();
        assert_eq!(reported, expected);
    }

    /// Counts the warnings of the thread that runs under it.
    #[derive(Clone, Default)]
    struct Warnings(std::sync::Arc<std::sync::atomic::AtomicUsize>);

    impl tracing::Subscriber for Warnings {
        fn enabled(&self, meta: &tracing::Metadata<'_>) -> bool {
            *meta.level() == tracing::Level::WARN
        }
        fn event(&self, _: &tracing::Event<'_>) {
            self.0.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
            tracing::span::Id::from_u64(1)
        }
        fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
        fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    /// A channel's replies queue one report until its callback has run,
    /// whatever servers they name and whether the channel reconnects
    /// meanwhile; the others are logged, and reported when they answer again.
    #[test]
    fn a_channel_has_one_report_under_way() {
        let warnings = Warnings::default();
        // Two, because with one alone tracing turns a callsite off for good that
        // the thread of another test reaches first.
        let log = [(); 2].map(|()| tracing::Dispatch::new(warnings.clone()));
        let server_a: SocketAddr = "10.0.0.1:5064".parse().unwrap();
        let other = |i: u16| SocketAddr::from(([10, 1, (i >> 8) as u8, i as u8], 5064));
        let mut state = SearchEngineState::new();
        let mut reports_of = |found: Option<u32>, replies: &[(u32, SocketAddr)]| {
            let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
            if let Some(cid) = found {
                schedule_initial(&mut state, cid, "DBL:PV");
            }
            tracing::dispatcher::with_default(&log[0], || {
                for &(cid, server) in found.map(|cid| (cid, server_a)).iter().chain(replies) {
                    handle_tcp_response(
                        &mut state,
                        &search_reply(cid, server),
                        server,
                        circuit_up_now(),
                        &resp_tx,
                    );
                }
            });
            let (mut servers, mut under_way) = (Vec::new(), Vec::new());
            while let Ok(response) = resp_rx.try_recv() {
                if let SearchResponse::MultiplyDefined {
                    new_addr,
                    under_way: report,
                    ..
                } = response
                {
                    servers.push(new_addr);
                    under_way.push(report);
                }
            }
            (servers, under_way)
        };

        let flood: Vec<_> = (0..1000).map(|i| (1, other(i))).collect();
        let (servers, first) = reports_of(Some(1), &flood);
        assert_eq!(servers, [other(0)]);
        assert_eq!(warnings.0.load(std::sync::atomic::Ordering::Relaxed), 1000);
        let (servers, _of_two) = reports_of(Some(2), &[(2, other(0))]);
        assert_eq!(servers, [other(0)], "of another channel");
        let (servers, _) = reports_of(Some(1), &[(1, other(0))]);
        assert_eq!(servers, [], "reconnected, the callback still to run");
        drop(first);
        let (servers, _second) = reports_of(None, &[(1, other(0)), (1, other(5))]);
        assert_eq!(servers, [other(0)]);
    }

    /// A burst of replies from two servers costs no channel its report, with
    /// none of the callbacks run yet. Past [`MULTIPLY_DEFINED_RESOLVED_CAP`]
    /// it is as many as the channels still on record when the second server
    /// answers.
    #[test]
    fn a_burst_from_two_servers_is_reported_for_every_channel() {
        type Answer =
            fn(&mut SearchEngineState, &[u8], SocketAddr, &mpsc::UnboundedSender<SearchResponse>);
        let over_tcp: Answer = |state, reply, server, responses| {
            handle_tcp_response(state, reply, server, circuit_up_now(), responses);
        };
        let over_udp: Answer = |state, reply, server, responses| {
            handle_udp_response(state, reply, server, responses);
        };
        let servers = ["10.0.0.1:5064", "10.0.0.2:5064"].map(|s| s.parse::<SocketAddr>().unwrap());
        for (answer, channels, by_turns) in [over_tcp, over_udp]
            .into_iter()
            .flat_map(|answer| [(answer, 1000), (answer, 10_000)])
            .flat_map(|(answer, channels)| [(answer, channels, true), (answer, channels, false)])
        {
            let mut state = SearchEngineState::new();
            let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
            for cid in 0..channels {
                schedule_initial(&mut state, cid, &format!("DBL:PV{cid}"));
            }
            let replies: Vec<_> = if by_turns {
                (0..channels)
                    .flat_map(|cid| servers.map(|server| (cid, server)))
                    .collect()
            } else {
                servers
                    .iter()
                    .flat_map(|&server| (0..channels).map(move |cid| (cid, server)))
                    .collect()
            };
            for (cid, server) in replies {
                answer(&mut state, &search_reply(cid, server), server, &resp_tx);
            }
            let mut waiting = Vec::new();
            while let Ok(response) = resp_rx.try_recv() {
                if let SearchResponse::MultiplyDefined { .. } = response {
                    waiting.push(response);
                }
            }
            let expected = if by_turns {
                channels as usize
            } else {
                MULTIPLY_DEFINED_RESOLVED_CAP.min(channels as usize)
            };
            assert_eq!(
                waiting.len(),
                expected,
                "{channels} channels, by turns: {by_turns}"
            );
        }
    }

    /// A UDP SEARCH reply that arrives WITHOUT a
    /// leading `CA_PROTO_VERSION` in its datagram must still resolve the
    /// channel. C `udpiiu.cpp::searchRespAction` transfers the channel
    /// to its virtual circuit on every reply, and `cac.cpp:649-650` /
    /// `searchTimer.cpp:323` uninstall it from the search list
    /// unconditionally — the per-datagram sequence marker gates only
    /// libca's RTT/timer tuning, never resolution.
    #[test]
    fn r2_26_unsequenced_udp_search_reply_resolves() {
        let server: SocketAddr = "10.0.0.7:5064".parse().unwrap();
        let cid = 7u32;

        let mut state = SearchEngineState::new();
        let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();

        schedule_initial(&mut state, cid, "R2:26:PV");
        // `search_reply` builds a SEARCH-only datagram — no VERSION
        // header precedes it.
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

    /// The modern common case — a UDP datagram that DOES carry a
    /// leading `CA_PROTO_VERSION` before the SEARCH reply — resolves
    /// too: the VERSION message is parsed and its payload skipped.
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

    /// Where each reply layout sends the client, for a reply that names a
    /// server and for one that names none (0 or ~0): a datagram's sender at
    /// the reply's port, or EPICS_CA_SERVER_PORT below CA 4.5, but a name
    /// server's own circuit address with its port at every minor.
    #[test]
    fn a_reply_without_an_address_means_its_sender_or_its_circuit() {
        const NAMED: u32 = u32::from_be_bytes([10, 0, 0, 9]);
        let src: SocketAddr = "10.0.0.1:5104".parse().unwrap();
        let found = |circuit: Option<u16>, minor: u16, address: u32, port: u16| {
            let mut state = SearchEngineState::new();
            state.server_port = 6064;
            let (resp_tx, mut resp_rx) = mpsc::unbounded_channel::<SearchResponse>();
            schedule_initial(&mut state, 1, "LAYOUT:PV");
            let mut hdr = CaHeader::new(CA_PROTO_SEARCH);
            hdr.data_type = port;
            hdr.cid = address;
            hdr.available = 1;
            let Some(circuit) = circuit else {
                hdr.postsize = 8;
                let mut reply = hdr.to_bytes().to_vec();
                reply.extend_from_slice(&minor.to_be_bytes());
                reply.extend_from_slice(&[0; 6]);
                handle_udp_response(&mut state, &reply, src, &resp_tx);
                return resp_rx.try_recv();
            };
            let circuit = NameCircuit {
                minor: circuit,
                ..circuit_up_now()
            };
            handle_tcp_response(&mut state, &hdr.to_bytes(), src, circuit, &resp_tx);
            resp_rx.try_recv()
        };
        let server = |circuit, minor, address, port| match found(circuit, minor, address, port) {
            Ok(SearchResponse::Found { server_addr, .. }) => server_addr.to_string(),
            _ => panic!("{circuit:?} {minor} {address:#x} {port}: not found"),
        };
        for minor in [0, 1, 2, 4, 5, 7, 8, CA_MINOR_VERSION] {
            for address in [0, u32::MAX, NAMED] {
                for port in [0, 5064] {
                    let sender = match minor {
                        8.. if address == NAMED => format!("10.0.0.9:{port}"),
                        5.. => format!("10.0.0.1:{port}"),
                        _ => "10.0.0.1:6064".to_string(),
                    };
                    assert_eq!(
                        server(None, minor, address, port),
                        sender,
                        "datagram, CA 4.{minor}, {address:#x}, port {port}"
                    );
                    let circuit = match address {
                        NAMED => format!("10.0.0.9:{port}"),
                        _ => src.to_string(),
                    };
                    assert_eq!(
                        server(Some(minor), minor, address, port),
                        circuit,
                        "circuit, CA 4.{minor}, {address:#x}, port {port}"
                    );
                }
            }
        }
    }
}
