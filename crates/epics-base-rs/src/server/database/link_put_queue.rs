//! External-link OUT-write queue — the Rust counterpart of `dbCa`'s
//! `workList` (`modules/database/src/ioc/db/dbCa.c`).
//!
//! # The C model this mirrors
//!
//! C never performs a Channel Access network write inside `dbScanLock`.
//! `dbCaPutLink` (`dbCa.c:598-602`) forwards to `dbCaPutLinkCallback`
//! (`dbCa.c:515-596`), which — under the per-link `pca->lock`, *not* the
//! record lock —
//!
//! 1. refuses the put outright when the link is not connected or has no
//!    write access, returning `-1` with nothing staged (`dbCa.c:529-532`);
//! 2. converts the value into the link's single pending-value buffer
//!    `pca->pputNative` / `pca->pputString` (`dbCa.c:533-584`);
//! 3. records the delivery flavour — `CA_PUT` for a plain put,
//!    `CA_PUT_CALLBACK` plus the completion callback for
//!    `dbCaPutLinkCallback` (`dbCa.c:585-592`);
//! 4. calls `addAction(pca, CA_WRITE_NATIVE)` (`dbCa.c:130-159`), which ORs
//!    the action bit, appends the link to `workList` **once**
//!    (`callAdd = (pca->link_action == 0)`, `dbCa.c:135`, `:153-155`) and
//!    signals `workListEvent`;
//! 5. **returns**.
//!
//! The network write happens later on the `dbCaTask` thread
//! (`dbCa.c:1093-1260`): it pops one link, clears `link_action` *before*
//! doing the work (`dbCa.c:1130`) so a put arriving mid-flight re-queues the
//! link, and issues `ca_array_put` (plain) or `ca_array_put_callback`
//! (completion flavour) at `dbCa.c:1161-1183`.
//!
//! Three consequences this module reproduces verbatim:
//!
//! * **Latest-wins per link, not a per-put queue.** `pputNative` is one
//!   buffer. A second put staged before the task services the link
//!   overwrites the first and only bumps a counter
//!   (`if (pca->newOutNative) pca->nNoWrite++;`, `dbCa.c:582-583`; the
//!   string twin at `:548-549`). There is therefore no "queue full" state
//!   in C to match — the bound is one pending value per link, times the
//!   number of links, and that is the bound here too, but for a forward to a
//!   `PROC`, which has two, and for a `pva` link, which has three
//!   ([`LinkPutQueue::stage_put`]).
//! * **The link is enqueued at most once.** `addAction`'s `callAdd` gate
//!   (`dbCa.c:135`) appends the `caLink` to `workList` only when it carries
//!   no pending action; a put on an already-queued link just ORs the bit.
//!   Here a forward is enqueued again behind a later value.
//! * **The returned status is the *staging* status, never the network
//!   status.** `dbCaPutLinkCallback` returns the conversion status (or the
//!   `-1` refusal); the outcome of the wire write is reported only through
//!   `errlogPrintf` on the task (`dbCa.c:1175-1179`) or, for the completion
//!   flavour, through `putComplete` (`dbCa.c:994-1012`). C's
//!   `dbPutLink` → `setLinkAlarm` gate (`dbLink.c:432-446`) therefore alarms
//!   on *refusal to stage*, not on a failed transmission.
//!
//! # What this module owns
//!
//! One [`LinkPutQueue`] per [`super::PvDatabase`]. A record-processing
//! thread stages a write and returns; a single owner task drains the queue
//! and performs the actual `LinkSet::put_value` away from the record's
//! advisory write gate.
//!
//! **Invariant.** *Every staged completion is resolved exactly once* —
//! by the owner (with the lset's result), by a superseding put, by the
//! link's removal ([`LinkPutQueue::remove_link`]), or by the queue's
//! teardown. A put the lset could not issue
//! ([`LinkPutDone::NotIssued`]) is dropped, never re-sent, and the owner
//! resolves its completion then. [`PutCompletion`] enforces it by
//! construction: its
//! `Drop` resolves an unresolved completion, so no path — early return,
//! `?`, panic, or the whole database dropping — can drop a pending put
//! silently.

use std::collections::{BTreeMap, HashMap, VecDeque};
use std::num::NonZeroU64;
use std::sync::Arc;
use std::sync::Weak;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};

use super::DbNameParts;
use super::filters::parse_channel_name;
use super::link_set::{
    DynLinkSet, HeldValue, LinkPutDone, LinkPutOp, LinkRef, QueuedValue, StagedValue,
};
use crate::server::record::{ForwardSlot, PVAJSON_IDENTITY_SEP};
use crate::types::RecordName;

/// The channel an external link addresses: the scheme of the one lset it
/// belongs to, the name that lset is addressed with, and the link itself.
/// The unit of an OPEN, because C stages one `CA_CONNECT` per `caLink`
/// (`dbCa.c:397-401`); equal by the link's serial.
#[derive(Clone, Debug)]
pub(crate) struct Channel {
    pub(crate) scheme: &'static str,
    pub(crate) name: crate::types::RecordName,
    link: crate::server::record::OpenLatch,
}

impl Channel {
    pub(crate) fn new(
        scheme: &'static str,
        name: &[u8],
        link: &crate::server::record::OpenLatch,
    ) -> Self {
        Self {
            scheme,
            name: name.into(),
            link: link.clone(),
        }
    }

    /// The link as its lset is asked about it.
    pub(crate) fn link_ref(&self) -> LinkRef<'_> {
        LinkRef::new(&self.name, &self.link)
    }

    /// C `dbCaRemoveLink`'s `CA_CLEAR_CHANNEL`: the task drops whatever the
    /// link still had to write (`dbCa.c:1135-1138`).
    fn removed(&self) -> bool {
        self.link.is_removed()
    }

    /// A `ca` put to the field `PROC` is a forward: a forward link's
    /// (`dbCa.c:614-619`), or another link's that asks for the same. A name
    /// that only has `PROC` in it, which makes a forward link put
    /// ([`ca_forward_flag`](crate::server::record::ca_forward_flag)), may be
    /// a server's own for a value.
    fn is_ca_forward(&self) -> bool {
        // The last byte of `PROC` or of a modifier, which few names have.
        self.scheme == "ca" && matches!(self.name.last(), Some(b'C' | b'$' | b']' | b'}')) && {
            let name = DbNameParts::of(&self.name);
            name.field == "PROC"
                && (name.tail.is_empty() || parse_channel_name(&self.name).field == "PROC")
        }
    }
}

impl PartialEq for Channel {
    fn eq(&self, other: &Self) -> bool {
        self.link.serial() == other.link.serial()
    }
}

impl Eq for Channel {}

impl std::hash::Hash for Channel {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.link.serial().hash(state);
    }
}

/// The link field a put leaves through. The `caLink` the put goes through
/// is its [`Channel`]'s latch: that of the link making the put, a calc
/// link's `out` child's own, which the link's removal latches.
/// `rec` is `None` only for a cell built outside a database.
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) struct LinkId {
    pub(crate) rec: Option<super::RecordIdx>,
    pub(crate) field: &'static str,
}

/// Identity of one external link: the link plus the channel it names. The
/// unit of latest-wins coalescing, exactly as `caLink` is in C — each link
/// gets its own (`dbCa.c:380-392`), so two links naming one PV have two
/// `pputNative` buffers and neither put supersedes the other (`:582`).
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) struct LinkKey {
    pub(crate) link: LinkId,
    pub(crate) channel: Channel,
}

impl std::hash::Hash for LinkKey {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.channel.hash(state);
    }
}

/// The completion half of a staged put — the `pca->putCallback` slot
/// (`dbCaPvt.h:83`, set at `dbCa.c:585-588`, consumed by `putComplete` at
/// `:994-1011`).
///
/// Unlike C, which simply overwrites `putCallback` when a second
/// `dbCaPutLinkCallback` lands before the first completes — dropping the
/// earlier callback with no notification (`dbCa.c:585-592`) — a
/// `PutCompletion` cannot be lost: `Drop` resolves it. That is strictly
/// stronger than C and is what makes "no pending put loses its
/// classification silently" hold by construction rather than by review.
enum PutCompletion {
    /// A `dbCaPutLinkCallback` callback: the oneshot its writer awaits.
    Notify(Option<tokio::sync::oneshot::Sender<Result<(), String>>>),
    /// C `dbCaCallbackProcess` → `dbLinkAsyncComplete` (`dbCa.c:304-309`,
    /// `dbLink.c`): the `devXxxSoftCallback` record's completing pass, which
    /// takes no status, run on the band its put's waiter named.
    Record(Option<(super::DeviceDone, crate::runtime::task::CallbackPriority)>),
}

impl PutCompletion {
    /// Resolve with the outcome the owner (or a superseding put) determined.
    /// `inline` is [`LinkPutDone::Inline`].
    fn resolve(mut self, inline: bool, result: Result<(), String>) {
        self.finish(inline, result);
    }

    fn finish(&mut self, inline: bool, result: Result<(), String>) {
        match self {
            Self::Notify(tx) => {
                if let Some(tx) = tx.take() {
                    let _ = tx.send(result);
                }
            }
            Self::Record(done) => {
                if let Some((done, band)) = done.take() {
                    // An inline `callDone` runs the completing pass on
                    // `dbCaTask` itself, at priorityMedium (`dbCa.c:327`).
                    let band = if inline {
                        crate::runtime::task::CallbackPriority::Medium
                    } else {
                        band
                    };
                    done.complete_put(band);
                }
            }
        }
    }
}

impl Drop for PutCompletion {
    fn drop(&mut self) {
        self.finish(
            false,
            Err("external link put dropped before completion (link queue torn down)".to_string()),
        );
    }
}

/// Who a staged put reports its completion to.
#[derive(Clone, Copy)]
pub(crate) enum PutWaiter<'a> {
    /// C `dbCaPutLink`: nobody.
    None,
    /// `dbCaPutLinkCallback`: the receiver [`LinkPutQueue::stage_put`]
    /// returns.
    Notify,
    /// C `dbPutLinkAsync` from a `devXxxSoftCallback` (`dbCaPutAsync`,
    /// `dbCa.c:508-513`): the record's own completion, on the given band.
    Record(
        &'a super::DeviceDone,
        crate::runtime::task::CallbackPriority,
    ),
}

/// One link's pending value — `pca->pputNative` plus the `putType` /
/// `putCallback` pair that names its flavour (`dbCaPvt.h:81-84`).
struct StagedPut {
    value: QueuedValue,
    op: LinkPutOp,
    /// `Some` only for [`LinkPutOp::Async`] — C's `CA_PUT_CALLBACK`.
    completion: Option<PutCompletion>,
    /// Staged since the link's put reached its turn, so owed a put of its own
    /// if that one fails: its `addAction` put the link on `workList` again.
    renewed: bool,
    /// Its place in [`QueueInner::ready`], [`Self::HELD_BACK`] with none.
    place: u64,
    /// Whose it is, and what a `pva` value stays behind: its chain's puts as it
    /// was staged, with those of the value whose place it took.
    behind: ChainPuts,
    /// The one it was admitted on ([`LinkSet::admit_put`](super::LinkSet::admit_put)).
    connection: Option<NonZeroU64>,
    /// The one before it on its link, at a place of its own. A `ca` forward is
    /// given its own when the older leaves; a `pva` value's may have one too.
    older: Option<Box<StagedPut>>,
}

impl StagedPut {
    /// Its turn came while its link was held, or it replaced a forward that
    /// had an older one: it is given a place, behind every other, when the
    /// hold ends or the older leaves.
    const HELD_BACK: u64 = u64::MAX;

    fn at(&mut self, place: u64) -> Option<&mut Self> {
        let mut put = self;
        while put.place != place {
            put = put.older.as_deref_mut()?;
        }
        Some(put)
    }

    /// Take out the one at `place` of those before it.
    fn take_older(&mut self, place: u64) -> Option<Self> {
        let mut older = &mut self.older;
        while older.as_ref()?.place != place {
            older = &mut older.as_mut()?.older;
        }
        let mut put = *older.take()?;
        *older = put.older.take();
        Some(put)
    }

    /// Drop a value whose link was removed before it was sent.
    fn removed(self) {
        if let Some(c) = self.completion {
            c.removed();
        }
        if let Some(older) = self.older {
            older.removed();
        }
    }
}

/// What the owner's write of one value came to.
struct Written {
    done: LinkPutDone,
    result: Result<(), String>,
}

impl PutCompletion {
    fn removed(self) {
        self.resolve(
            false,
            Err("external link put dropped: the link was removed before it was sent".to_string()),
        );
    }
}

/// A put whose turn came, not finished.
struct InFlight {
    key: LinkKey,
    /// `None` until its value is taken off the link ([`HeldValue::take`]).
    op: Option<LinkPutOp>,
    /// C's `pca->putCallback`, which `putComplete` takes when the server
    /// answers and `caLinkDec` takes when the link is removed first
    /// (`dbCa.c:994-1010`, `:182-195`).
    completion: Option<PutCompletion>,
    /// Whether it holds its link ([`QueueInner::held`]).
    holds: bool,
}

/// The puts a run of a processing chain has staged and those it runs behind,
/// for the `pva` puts it stages after them: those go out behind them, as from
/// the record's own thread behind `dbCaTask`, which had the `ca` ones first.
#[derive(Clone, Debug, Default)]
pub(crate) struct ChainPuts {
    /// The last `ca` one's place, or a later one's that a `pva` put of the run
    /// stays behind for its target. 0 with none.
    last_ca: u64,
    /// The run itself, once it has put something: open while this is there. Of
    /// a put that took another's place, theirs too.
    own: Option<Arc<Run>>,
    /// The runs it stays behind, its own among them; `None` with that alone.
    runs: Option<Arc<Runs>>,
    /// What tells `runs` from others as long as they are kept, 0 for none.
    key: usize,
}

impl ChainPuts {
    fn new(last_ca: u64, own: Option<Arc<Run>>, runs: Option<Arc<Runs>>) -> Self {
        let mut puts = Self {
            last_ca,
            own,
            runs,
            key: 0,
        };
        puts.set_key();
        puts
    }

    /// `own` or `runs` is another.
    fn set_key(&mut self) {
        self.key = self.all().map_or(0, Runs::key);
    }

    #[inline(always)]
    pub(super) fn any(&self) -> bool {
        self.key != 0
    }

    fn all(&self) -> Option<&Arc<Runs>> {
        (self.runs.as_ref()).or_else(|| self.own.as_ref().map(|own| &own.runs))
    }

    /// The run goes behind the puts of `others` too.
    #[inline]
    pub(crate) fn join(&mut self, others: &Self) {
        self.last_ca = self.last_ca.max(others.last_ca);
        if let Some(runs) = others.all() {
            self.stay_behind_runs(runs);
        }
    }

    fn stay_behind_runs(&mut self, others: &Arc<Runs>) {
        let mut runs = self.all().cloned();
        Runs::join(&mut runs, others);
        self.runs = runs.filter(|runs| {
            let own = self.own.as_ref();
            !own.is_some_and(|own| Arc::ptr_eq(&own.runs, runs))
        });
        self.set_key();
    }

    /// Of the same run behind the same ones.
    fn is_of_run(&self, other: &Self) -> bool {
        let own = [self, other].map(|puts| puts.own.as_ref().map(Arc::as_ptr));
        self.key == other.key && own[0] == own[1]
    }

    /// One put is that of both.
    fn merge(&mut self, other: &Self) {
        if !self.is_of_run(other) {
            if let Some(runs) = other.all() {
                self.stay_behind_runs(runs);
            }
            self.own = Run::of_both(self.own.take(), other.own.as_ref());
            self.set_key();
        }
    }

    /// The put is given the place of `other`, and is that too.
    fn take_over(&mut self, other: &Self) {
        self.last_ca = self.last_ca.max(other.last_ca);
        self.merge(other);
    }

    /// The run goes on with those `left` for it: with no puts of its own yet it
    /// is the one that left them.
    pub(super) fn go_on_with(&mut self, left: Self) {
        if self.any() {
            self.join(&left);
        } else {
            *self = left;
        }
    }

    /// What the run puts next leaves behind the `ca` put at `place`, or is
    /// that.
    fn stay_behind(&mut self, place: u64) {
        if place != StagedPut::HELD_BACK {
            self.last_ca = self.last_ca.max(place);
        }
    }

    /// Whether `put` is of a run this stays behind.
    #[inline]
    fn follows(&self, put: &Self) -> bool {
        match (&self.own, &put.own) {
            (_, None) => false,
            (Some(own), Some(of)) if Arc::ptr_eq(own, of) => true,
            (_, Some(of)) => self.follows_other(of),
        }
    }

    #[cold]
    fn follows_other(&self, of: &Arc<Run>) -> bool {
        let runs = self.all();
        runs.is_some_and(|runs| of.runs.0.iter().any(|run| runs.has(run)))
    }
}

/// A run about to put something, and what it is from then on if it has put
/// nothing yet.
pub(crate) struct Putting<'a> {
    run: &'a mut ChainPuts,
    own: Option<&'a OwnRun>,
}

impl<'a> Putting<'a> {
    #[inline(always)]
    pub(crate) fn new(run: &'a mut ChainPuts, own: Option<&'a OwnRun>) -> Self {
        Self { run, own }
    }

    /// The run puts something.
    #[inline(always)]
    fn begin(&mut self) {
        if self.run.own.is_none() {
            self.begin_own();
        }
    }

    fn begin_own(&mut self) {
        let Some(own) = self.own.map(OwnRun::get) else {
            return;
        };
        self.run.own = Some(own.clone());
        match self.run.runs {
            None => self.run.key = Runs::key(&own.runs),
            Some(_) => self.run.stay_behind_runs(&own.runs),
        }
    }
}

/// The runs whose first put is one of the record that keeps this, one at a
/// time or not: a record's next stays behind its last.
#[derive(Debug, Default)]
pub(crate) struct OwnRun(std::sync::OnceLock<Arc<Run>>);

impl OwnRun {
    #[inline(always)]
    fn get(&self) -> &Arc<Run> {
        self.0.get_or_init(|| {
            Arc::new_cyclic(|run: &Weak<Run>| Run {
                _of: Vec::new(),
                runs: Arc::new(Runs(vec![run.clone()])),
                kept_by_record: AtomicBool::new(true),
            })
        })
    }
}

impl Drop for OwnRun {
    fn drop(&mut self) {
        if let Some(run) = self.0.get() {
            run.kept_by_record.store(false, Ordering::Relaxed);
        }
    }
}

/// A [`Run`] in a list. Its type is left out: with it, that the future of a
/// gateway is `Send` takes more steps than the recursion limit of a crate allows.
type ListedRun = dyn Listed;

trait Listed: std::fmt::Debug + Send + Sync {
    fn is_kept_by_record(&self) -> bool;
}

/// Told from others by its address, and open while more than the record keeps
/// it: a chain that goes on with it, or a put of it that is not over.
#[derive(Debug)]
struct Run {
    /// For a put of several runs, those: it keeps them open.
    _of: Vec<Arc<ListedRun>>,
    /// This one, or those of `_of`.
    runs: Arc<Runs>,
    kept_by_record: AtomicBool,
}

impl Listed for Run {
    fn is_kept_by_record(&self) -> bool {
        self.kept_by_record.load(Ordering::Relaxed)
    }
}

impl Run {
    fn of_both(ours: Option<Arc<Self>>, theirs: Option<&Arc<Self>>) -> Option<Arc<Self>> {
        let (Some(ours), Some(theirs)) = (&ours, theirs) else {
            return ours.or_else(|| theirs.cloned());
        };
        let Some(runs) = Runs::joined(&ours.runs, &theirs.runs) else {
            return Some(ours.clone());
        };
        if let Some(one) = [ours, theirs]
            .into_iter()
            .find(|run| Arc::ptr_eq(&run.runs, &runs))
        {
            return Some(one.clone());
        }
        let of = runs.0.iter().filter_map(Weak::upgrade).collect();
        Some(Arc::new(Self {
            _of: of,
            runs,
            kept_by_record: AtomicBool::new(false),
        }))
    }

    fn is_open(run: &Weak<ListedRun>) -> bool {
        run.strong_count() > 1 || run.upgrade().is_some_and(|run| !run.is_kept_by_record())
    }
}

/// The runs whose puts something stays behind, by rising address. It keeps none
/// open, and one that is over holds nothing up.
#[derive(Debug)]
struct Runs(Vec<Weak<ListedRun>>);

impl Runs {
    fn key(runs: &Arc<Self>) -> usize {
        Arc::as_ptr(runs).addr()
    }

    fn has(&self, run: &Weak<ListedRun>) -> bool {
        let run = run.as_ptr().addr();
        (self.0.binary_search_by_key(&run, |run| run.as_ptr().addr())).is_ok()
    }

    /// The open runs of both. Nothing else makes one set of two.
    #[inline]
    fn join(ours: &mut Option<Arc<Self>>, theirs: &Arc<Self>) {
        match ours {
            None => *ours = Some(theirs.clone()),
            Some(runs) if Arc::ptr_eq(runs, theirs) => {}
            Some(runs) => {
                let joined = Self::joined(runs, theirs);
                *ours = joined;
            }
        }
    }

    #[cold]
    fn joined(ours: &Arc<Self>, theirs: &Arc<Self>) -> Option<Arc<Self>> {
        let open = |runs: &Self| -> Vec<_> {
            (runs.0.iter())
                .filter(|run| Run::is_open(run))
                .cloned()
                .collect()
        };
        let [ours_open, mut all] = [ours, theirs].map(|runs| open(runs));
        let whole = [ours_open.len() == ours.0.len(), all.len() == theirs.0.len()];
        let counts = [ours_open.len(), all.len()];
        all.extend(ours_open);
        all.sort_unstable_by_key(|run| run.as_ptr().addr());
        all.dedup_by_key(|run| run.as_ptr().addr());
        if all.is_empty() {
            None
        } else if whole[1] && all.len() == counts[1] {
            Some(theirs.clone())
        } else if whole[0] && all.len() == counts[0] {
            Some(ours.clone())
        } else {
            Some(Arc::new(Self(all)))
        }
    }

    /// Those that are over go.
    fn keep_open(runs: &mut Option<Arc<Self>>) {
        if let Some(all) = runs {
            if !all.0.iter().all(Run::is_open) {
                let open = Self::joined(all, all);
                *runs = open;
            }
        }
    }
}

/// What a record keeps of [`ChainPuts`], for as long as the runs are open. What
/// is added joins what is there.
#[derive(Debug, Default)]
pub(crate) struct KeptPuts {
    last_ca: AtomicU64,
    /// `ChainPuts::key` of `runs`.
    key: AtomicUsize,
    runs: parking_lot::Mutex<Option<Arc<Runs>>>,
}

impl KeptPuts {
    #[inline(always)]
    fn any(&self) -> bool {
        self.key.load(Ordering::Relaxed) != 0
    }

    #[inline(always)]
    fn is_of(&self, puts: &ChainPuts) -> bool {
        self.key.load(Ordering::Relaxed) == puts.key
    }

    #[inline(never)]
    pub(super) fn add(&self, puts: &ChainPuts) {
        let runs = &mut *self.runs.lock();
        if puts.last_ca > self.last_ca.load(Ordering::Relaxed) {
            self.last_ca.store(puts.last_ca, Ordering::Relaxed);
        }
        // Not before the lock: a reader may be taking the same out as over.
        if !self.is_of(puts) {
            if let Some(theirs) = puts.all() {
                Runs::join(runs, theirs);
                self.set_key(runs);
            }
        }
    }

    pub(crate) fn puts(&self) -> ChainPuts {
        if !self.any() {
            return ChainPuts::default();
        }
        let runs = &mut *self.runs.lock();
        Runs::keep_open(runs);
        self.set_key(runs);
        ChainPuts::new(self.last_ca.load(Ordering::Relaxed), None, runs.clone())
    }

    fn set_key(&self, runs: &Option<Arc<Runs>>) {
        let key = runs.as_ref().map_or(0, Runs::key);
        self.key.store(key, Ordering::Relaxed);
    }

    fn clear(&self) {
        if self.any() {
            *self.runs.lock() = None;
            self.key.store(0, Ordering::Relaxed);
        }
        self.last_ca.store(0, Ordering::Relaxed);
    }

    fn take(&self) -> ChainPuts {
        let puts = self.puts();
        self.clear();
        puts
    }
}

/// The [`ChainPuts`] a record keeps for what it does next, touched only by the
/// holder of its set.
#[derive(Debug, Default)]
pub(crate) struct LeftPuts {
    /// Whether `cycle` is left, one of the constants.
    left: AtomicU8,
    /// For what goes on with the cycle that left them, as a completion or a
    /// put's callback does.
    cycle: KeptPuts,
    /// The run of all that left `cycle` with the record active: open until it
    /// goes on.
    run: parking_lot::Mutex<Option<Arc<Run>>>,
    /// For the next hold of its device or the next pass, too.
    next: KeptPuts,
}

impl LeftPuts {
    const NONE: u8 = 0;
    const LEFT: u8 = 1;
    /// With a `run`.
    const GOES_ON: u8 = 2;

    #[inline(always)]
    pub(super) fn any(&self) -> bool {
        self.left.load(Ordering::Relaxed) != Self::NONE || self.next.any()
    }

    #[inline(always)]
    pub(super) fn any_next(&self) -> bool {
        self.next.any()
    }

    /// For what goes on with the cycle, the run itself with the record `active`.
    #[inline(always)]
    pub(super) fn leave(&self, puts: &ChainPuts, active: bool) {
        if active || self.left.load(Ordering::Relaxed) != Self::NONE || !self.cycle.is_of(puts) {
            return self.join_cycle(puts, active);
        }
        (self.cycle.last_ca).store(puts.last_ca, Ordering::Relaxed);
        self.left.store(Self::LEFT, Ordering::Relaxed);
    }

    #[inline(never)]
    fn join_cycle(&self, puts: &ChainPuts, active: bool) {
        let run = &mut *self.run.lock();
        let left = run.take();
        if active {
            *run = Run::of_both(left, puts.own.as_ref());
        }
        if self.left.load(Ordering::Relaxed) == Self::NONE {
            if !self.cycle.is_of(puts) {
                self.cycle.clear();
            }
            (self.cycle.last_ca).store(puts.last_ca, Ordering::Relaxed);
        }
        self.cycle.add(puts);
        let left = match run {
            Some(_) => Self::GOES_ON,
            None => Self::LEFT,
        };
        self.left.store(left, Ordering::Relaxed);
    }

    pub(super) fn leave_next(&self, puts: &ChainPuts) {
        self.next.add(puts);
    }

    /// A new cycle begins, and goes on with none left for another but the
    /// forward link that a callback `owes` for it.
    #[inline(always)]
    pub(super) fn begin_cycle(&self, owes: impl FnOnce() -> bool) {
        match self.left.load(Ordering::Relaxed) {
            Self::NONE => return,
            Self::LEFT if owes() => return,
            Self::LEFT => {}
            _ => *self.run.lock() = None,
        }
        self.left.store(Self::NONE, Ordering::Relaxed);
    }

    pub(super) fn take(&self) -> ChainPuts {
        let mut puts = ChainPuts::default();
        if self.left.load(Ordering::Relaxed) != Self::NONE {
            puts = ChainPuts::new(0, self.run.lock().take(), None);
            puts.join(&self.cycle.puts());
            self.left.store(Self::NONE, Ordering::Relaxed);
        }
        puts.join(&self.next.take());
        puts
    }

    /// Those not left for what goes on with a cycle alone.
    pub(super) fn take_next(&self) -> ChainPuts {
        self.next.take()
    }
}

/// Whether a `scanOnce` of a record waits, or a run asked of it while it was
/// active, and the puts its process stays behind: those of all that asked.
#[derive(Debug, Default)]
pub(crate) struct OnceRequest(parking_lot::Mutex<Option<ChainPuts>>);

impl OnceRequest {
    /// `true` for the request that queues the process, `false` for one merged
    /// into it.
    pub(crate) fn ask(&self, puts: ChainPuts) -> bool {
        let mut asked = self.0.lock();
        let first = asked.is_none();
        asked.get_or_insert_default().join(&puts);
        first
    }

    /// The process begins, and serves every request made before.
    pub(crate) fn take(&self) -> ChainPuts {
        let mut puts = self.0.lock().take().unwrap_or_default();
        Runs::keep_open(&mut puts.runs);
        puts.set_key();
        puts
    }
}

/// What the puts of the links to one channel go to, one for every link that
/// names it.
#[derive(Clone, Default)]
pub(crate) struct PutTarget(Arc<TargetCell>);

#[derive(Default)]
struct TargetCell {
    /// The `ca` place the last `pva` put to it stays behind. Used under
    /// [`LinkPutQueue::inner`].
    last: AtomicU64,
    /// Changed under [`LinkPutQueue::inner`] and [`LinkPutQueue::lines`].
    leads_to: parking_lot::Mutex<LeadsTo>,
}

#[derive(Default)]
struct LeadsTo {
    at: TargetAt,
    /// The target of what serves the channel, under its own name if that is
    /// another: it keeps the order of the puts to all of its channels.
    of: Option<PutTarget>,
}

impl LeadsTo {
    /// What keeps the order of the puts to `own`, which leads here.
    fn keeper<'a>(&'a self, own: &'a PutTarget) -> &'a TargetCell {
        &self.of.as_ref().unwrap_or(own).0
    }
}

impl std::fmt::Debug for PutTarget {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PutTarget").finish_non_exhaustive()
    }
}

/// Where a channel leads.
#[derive(Clone, Default)]
pub(super) enum TargetAt {
    /// Out of this process.
    #[default]
    Away,
    Record(Arc<super::record_lock::LockRecord>),
    /// To a PV or group, which no lock set shows the readers or members of.
    Pv,
}

/// What serves the channel of a link in this database.
pub(super) struct Serves {
    /// The own name of the record, PV or group.
    pub name: RecordName,
    pub at: TargetAt,
}

impl PutTarget {
    /// The next `pva` put to the target is one of `chain`. It and
    /// the later ones of the chain stay behind the `ca` puts the target's last
    /// one does: puts to a target leave in the order they were staged in,
    /// whichever chain has `ca` puts to wait for.
    fn behind(&self, chain: &mut ChainPuts) {
        let leads_to = self.0.leads_to.lock();
        let last = &leads_to.keeper(self).last;
        chain.stay_behind(last.load(Ordering::Relaxed));
        last.store(chain.last_ca, Ordering::Relaxed);
    }

    /// Whether one keeps the order of the puts to both.
    fn is_ordered_with(&self, other: &Self) -> bool {
        let keeper = |target: &Self| std::ptr::from_ref(target.0.leads_to.lock().keeper(target));
        keeper(self) == keeper(other)
    }

    /// The channel leads elsewhere. The puts to it stay behind what they did.
    fn lead_to(&self, elsewhere: LeadsTo) {
        let mut leads_to = self.0.leads_to.lock();
        let last = leads_to.keeper(self).last.load(Ordering::Relaxed);
        *leads_to = elsewhere;
        (leads_to.keeper(self).last).fetch_max(last, Ordering::Relaxed);
    }

    /// Whether the one, as it processes, may read the other: through DB links
    /// only within its lock set, and of two that are both away nobody here
    /// knows.
    fn may_see(&self, other: &Self) -> bool {
        if self.is(other) {
            return true;
        }
        match (&self.0.leads_to.lock().at, &other.0.leads_to.lock().at) {
            (TargetAt::Record(one), TargetAt::Record(other)) => one.shares_set_with(other),
            (one, other) => matches!(one, TargetAt::Away) == matches!(other, TargetAt::Away),
        }
    }

    fn is(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// Whether both are in this database, or neither.
    fn beside(&self, other: &Self) -> bool {
        let away = |target: &Self| matches!(target.0.leads_to.lock().at, TargetAt::Away);
        away(self) == away(other)
    }
}

/// The orders puts are issued in: `dbCaTask`'s for `ca` links, and of its own
/// for pvxs's, whose `pvaPutValueX` no dbCa target holds up. A put takes its
/// place as the owner takes it off the ready deque and is issued at the front
/// of its line, so puts leave as they were staged on whatever threads they
/// run.
#[derive(Default)]
struct IssueLines {
    ca: IssueLine,
    pva: IssueLine,
    /// The `pva` puts that are in no line yet: a `ca` put they stay behind,
    /// whose target theirs may see, is not issued, or an earlier put is here
    /// that theirs is to leave after. Each is asked again once the one it was
    /// found behind passes, in whatever way.
    parked: IssueLine,
    /// By that put, those of `parked` found behind it.
    held_up: BTreeMap<u64, Vec<u64>>,
    /// Those of `parked` that no put taken so far holds up, but a `ca` one
    /// still to be taken may.
    later: Vec<u64>,
    /// The last number taken off the ready deque.
    taken: u64,
    further: Vec<Further>,
}

/// The `pva` puts from the place `from` on that stay behind the `ca` place
/// `than`, or a later one, stay behind `to` too.
struct Further {
    from: u64,
    than: u64,
    to: u64,
}

/// By [`Place::number`].
#[derive(Default)]
struct IssueLine(VecDeque<Place>);

/// A put that is taken and not issued.
struct Place {
    number: u64,
    behind: ChainPuts,
    target: PutTarget,
    /// The put it is parked behind, 0 with none.
    held_up_by: u64,
    waker: Option<std::task::Waker>,
}

impl IssueLine {
    fn front(&self) -> Option<u64> {
        self.0.front().map(|put| put.number)
    }

    #[inline]
    fn at(&self, number: u64) -> Result<usize, usize> {
        if self.front() == Some(number) {
            return Ok(0);
        }
        self.find(number)
    }

    #[cold]
    fn find(&self, number: u64) -> Result<usize, usize> {
        self.0.binary_search_by_key(&number, |put| put.number)
    }

    #[inline]
    fn insert(&mut self, put: Place) {
        if self.0.back().is_none_or(|last| last.number < put.number) {
            self.0.push_back(put);
        } else {
            self.insert_ahead(put);
        }
    }

    #[cold]
    fn insert_ahead(&mut self, put: Place) {
        if let Err(at) = self.find(put.number) {
            self.0.insert(at, put);
        }
    }

    #[inline]
    fn remove(&mut self, number: u64) -> Option<Place> {
        match self.at(number).ok()? {
            0 => self.0.pop_front(),
            at => self.0.remove(at),
        }
    }

    /// The waker of the task at the front, if it waits.
    fn wake_front(&mut self) -> Option<std::task::Waker> {
        self.0.front_mut()?.waker.take()
    }
}

/// The tasks to wake once the lines are unlocked.
type Wakes = [Option<std::task::Waker>; 2];

#[inline]
fn wake([own, next]: Wakes) {
    if let Some(waker) = own {
        waker.wake();
    }
    if let Some(waker) = next {
        waker.wake();
    }
}

/// What a `pva` put is parked behind.
enum HeldUpBy {
    /// The number of a `ca` put or a parked one.
    Put(u64),
    /// [`IssueLines::later`].
    Later,
}

impl IssueLines {
    /// The `ca` put `number` is issued or given up.
    fn ca_passes(&mut self, number: u64) -> Wakes {
        self.ca.remove(number);
        let pva = if self.held_up.is_empty() {
            None
        } else {
            let held_up = self.held_up.remove(&number);
            held_up.and_then(|numbers| self.ask_again(numbers))
        };
        [self.ca.wake_front(), pva]
    }

    /// The first `ca` place whose put is not issued, taken or still to be.
    fn first_ca(&self) -> u64 {
        self.ca.front().unwrap_or(self.taken + 1)
    }

    /// The last `ca` place that the `pva` put `number` stays behind, which
    /// stayed behind `last_ca` as it took its place.
    #[inline]
    fn last_ca_of(&self, number: u64, last_ca: u64) -> u64 {
        let further = (self.further.iter())
            .filter(|further| further.from <= number && further.than <= last_ca)
            .map(|further| further.to);
        further.fold(last_ca, u64::max)
    }

    /// What the `pva` put waits for: the last `ca` one of those it stays
    /// behind that its target may see, else the last parked one to its target,
    /// or of its run with a target [`PutTarget::beside`] its own.
    #[inline]
    fn held_up_by(&self, put: &Place) -> Option<HeldUpBy> {
        let last = self.last_ca_of(put.number, put.behind.last_ca);
        if last < self.first_ca() && (!put.behind.any() || self.parked.0.is_empty()) {
            return None;
        }
        self.held_up_by_one_to(last, put)
    }

    #[cold]
    fn held_up_by_one_to(&self, last: u64, put: &Place) -> Option<HeldUpBy> {
        let ahead = self.ca.0.partition_point(|put| put.number <= last);
        let ca = (self.ca.0.range(..ahead)).rfind(|ca| ca.target.may_see(&put.target));
        let parked = || {
            let ahead = (self.parked.0).partition_point(|parked| parked.number < put.number);
            (self.parked.0.range(..ahead)).rfind(|parked| {
                parked.target.is_ordered_with(&put.target)
                    || (put.behind.follows(&parked.behind) && parked.target.beside(&put.target))
            })
        };
        (ca.or_else(parked).map(|by| HeldUpBy::Put(by.number)))
            .or((last > self.taken).then_some(HeldUpBy::Later))
    }

    /// The `pva` put takes its place in the line, or is parked. True if it is
    /// in the line.
    #[inline]
    fn settle(&mut self, put: Place) -> bool {
        match self.held_up_by(&put) {
            None => {
                self.pva.insert(put);
                true
            }
            Some(by) => {
                self.park(put, by);
                false
            }
        }
    }

    #[cold]
    fn park(&mut self, mut put: Place, by: HeldUpBy) {
        put.held_up_by = match by {
            HeldUpBy::Put(by) => {
                self.held_up.entry(by).or_default().push(put.number);
                by
            }
            HeldUpBy::Later => {
                self.later.push(put.number);
                0
            }
        };
        self.parked.insert(put);
    }

    /// What holds up the parked puts `numbers` may do so no more, and with
    /// each that takes its place in the line, those parked behind it.
    #[cold]
    fn ask_again(&mut self, numbers: Vec<u64>) -> Option<std::task::Waker> {
        let front = self.pva.front();
        let mut numbers = VecDeque::from(numbers);
        while let Some(number) = numbers.pop_front() {
            let Some(put) = self.parked.remove(number) else {
                continue;
            };
            if self.settle(put) {
                numbers.extend(self.held_up.remove(&number).into_iter().flatten());
            }
        }
        if self.pva.front() == front {
            None
        } else {
            self.pva.wake_front()
        }
    }

    /// Which targets may see which has changed.
    fn ask_all_again(&mut self) -> Option<std::task::Waker> {
        if self.parked.0.is_empty() {
            return None;
        }
        self.held_up.clear();
        self.later.clear();
        self.ask_again(self.parked.0.iter().map(|put| put.number).collect())
    }

    /// A value that stays behind the `ca` put at `to` takes the place `from` of
    /// one that stays behind `than`. So does what is staged after that one,
    /// but for the put at the front, whose turn it is. The link has a value
    /// ahead of `from`, so the earliest `pva` put is put back no more, however
    /// fast `ca` puts come.
    #[cold]
    fn stay_further_behind(&mut self, from: u64, than: u64, to: u64) {
        let first_ca = self.first_ca();
        self.further.retain(|other| {
            other.to >= first_ca && (other.from < from || other.than < than || other.to > to)
        });
        if to < first_ca {
            return;
        }
        self.further.push(Further { from, than, to });
        let moved = (self.pva.0.partition_point(|put| put.number < from)).max(1);
        if moved < self.pva.0.len() {
            for put in self.pva.0.split_off(moved) {
                self.settle(put);
            }
        }
    }

    /// The `pva` put `number` is issued or given up, by its task or not.
    fn pva_passes(&mut self, number: u64) -> Wakes {
        match self.pva.remove(number) {
            Some(put) => [put.waker, self.pva.wake_front()],
            None => self.parked_passes(number),
        }
    }

    #[cold]
    fn parked_passes(&mut self, number: u64) -> Wakes {
        let Some(put) = self.parked.remove(number) else {
            return Wakes::default();
        };
        if let std::collections::btree_map::Entry::Occupied(mut beside) =
            self.held_up.entry(put.held_up_by)
        {
            beside.get_mut().retain(|other| *other != number);
            if beside.get().is_empty() {
                beside.remove();
            }
        }
        let behind = self.held_up.remove(&number);
        [
            put.waker,
            behind.and_then(|numbers| self.ask_again(numbers)),
        ]
    }

    /// Whether what `run` stages now leaves behind the earlier ones at `place`
    /// too, that of a `pva` put: none has a later one, and none is parked while
    /// that put is not.
    fn in_turn_at(&self, place: u64, run: &ChainPuts) -> bool {
        let of_run = |put: &Place| run.follows(&put.behind);
        let is_later = |put: &&Place| put.number > place;
        let later = |line: &IssueLine| line.0.iter().rev().take_while(is_later).any(of_run);
        !later(&self.pva)
            && !later(&self.parked)
            && (self.pva.at(place).is_err() || !self.parked.0.iter().any(of_run))
    }

    fn behind_mut(&mut self, place: u64) -> Option<&mut ChainPuts> {
        [&mut self.pva, &mut self.parked, &mut self.ca]
            .into_iter()
            .find_map(|line| {
                let at = line.at(place).ok()?;
                Some(&mut line.0[at].behind)
            })
    }
}

/// The hold a record changes its lock set under, and a name the target it
/// leads to: between two asks of [`IssueLines`], and every parked put is asked
/// again after it.
pub(super) struct TargetsMove<'a>(Option<parking_lot::MutexGuard<'a, IssueLines>>);

impl Drop for TargetsMove<'_> {
    fn drop(&mut self) {
        let woken = self.0.take().and_then(|mut lines| lines.ask_all_again());
        wake([woken, None]);
    }
}

#[derive(Clone, Copy)]
enum Line {
    Ca,
    Pva,
    /// The turn passed.
    Over,
}

/// A put's place in its line, given up when dropped. Never waited for on a
/// thread that holds a lock set: the put at the front takes its target's.
struct PutTurn {
    lines: Arc<parking_lot::Mutex<IssueLines>>,
    line: Line,
    number: u64,
}

impl PutTurn {
    /// The place behind every other of its line, for a put later than theirs;
    /// a `pva` one's once what holds it up is issued. With it whom to wake.
    fn last(
        lines: &Arc<parking_lot::Mutex<IssueLines>>,
        line: Line,
        number: u64,
        behind: ChainPuts,
        target: PutTarget,
    ) -> (Self, Option<std::task::Waker>) {
        let put = Place {
            number,
            behind,
            target,
            held_up_by: 0,
            waker: None,
        };
        let woken = {
            let lines = &mut *lines.lock();
            lines.taken = number;
            match line {
                Line::Over => {}
                Line::Ca => lines.ca.insert(put),
                Line::Pva => {
                    lines.settle(put);
                }
            }
            if lines.later.is_empty() {
                None
            } else {
                let later = std::mem::take(&mut lines.later);
                lines.ask_again(later)
            }
        };
        let turn = Self {
            lines: lines.clone(),
            line,
            number,
        };
        (turn, woken)
    }

    /// Every put this one stays behind is issued.
    async fn reached(&self) {
        std::future::poll_fn(|cx| {
            let lines = &mut *self.lines.lock();
            let line = match self.line {
                Line::Ca => &mut lines.ca,
                Line::Pva => &mut lines.pva,
                Line::Over => return std::task::Poll::Ready(()),
            };
            let put = match line.at(self.number) {
                Ok(0) => return std::task::Poll::Ready(()),
                Ok(at) => &mut line.0[at],
                Err(_) => match lines.parked.at(self.number) {
                    Ok(at) => &mut lines.parked.0[at],
                    Err(_) => return std::task::Poll::Ready(()),
                },
            };
            put.waker = Some(cx.waker().clone());
            std::task::Poll::Pending
        })
        .await
    }

    /// The put is issued: the next may be.
    fn pass(&mut self) {
        let wakes = match std::mem::replace(&mut self.line, Line::Over) {
            Line::Ca => self.lines.lock().ca_passes(self.number),
            Line::Pva => self.lines.lock().pva_passes(self.number),
            Line::Over => return,
        };
        wake(wakes);
    }
}

impl Drop for PutTurn {
    fn drop(&mut self) {
        self.pass();
    }
}

/// A put off the line. It finishes on every way out: one dropped short of
/// [`Self::finish`], by a panic in its target's processing or with its task,
/// finishes as failed, and then its turn passes.
struct TakenPut {
    queue: Arc<LinkPutQueue>,
    key: LinkKey,
    turn: PutTurn,
    stage: PutStage,
}

enum PutStage {
    /// Its value is on the link, which is off the line.
    Waiting,
    /// In [`QueueInner::in_flight`].
    InFlight,
    Over,
}

impl TakenPut {
    /// [`LinkPutQueue::start`].
    fn start(&mut self) -> Option<LinkPutOp> {
        let op = self.queue.start(&self.key, &self.turn);
        self.stage = match op {
            Some(_) => PutStage::InFlight,
            None => PutStage::Over,
        };
        op
    }

    /// [`LinkPutQueue::finish`].
    fn finish(mut self, written: Written) {
        self.stage = PutStage::Over;
        self.queue.finish(&self.turn, written);
    }
}

impl Drop for TakenPut {
    fn drop(&mut self) {
        if matches!(self.stage, PutStage::Waiting) {
            self.start();
        }
        if matches!(self.stage, PutStage::InFlight) {
            self.queue.finish(
                &self.turn,
                Written {
                    done: LinkPutDone::Callback,
                    result: Err("external link put dropped before it finished".to_string()),
                },
            );
        }
    }
}

/// A forward off the line. However it drops, it is over, and then its turn
/// passes.
struct TakenForward {
    queue: Arc<LinkPutQueue>,
    slot: ForwardSlot,
    turn: PutTurn,
}

impl TakenForward {
    async fn issue(self) {
        self.turn.reached().await;
        if self.queue.start_forward(&self.slot, &self.turn) {
            self.slot.forward();
        }
    }
}

impl Drop for TakenForward {
    fn drop(&mut self) {
        self.queue.finish_forward(&self.slot, &self.turn);
    }
}

enum Taken {
    Put(TakenPut),
    Forward(TakenForward),
}

/// A link off [`QueueInner::ready_opens`], its open over as this drops: it
/// returned, or a panic or its task's end cut it short.
struct TakenOpen {
    queue: Arc<LinkPutQueue>,
    key: Channel,
}

impl Drop for TakenOpen {
    fn drop(&mut self) {
        self.queue.finish_open(&self.key);
    }
}

/// A `caLink`'s counters outlive its staged values: one per link field and
/// channel.
type Site = (Option<super::RecordIdx>, &'static str, Channel);

fn site(key: &LinkKey) -> Site {
    (key.link.rec, key.link.field, key.channel.clone())
}

/// Per-link OPEN state — C's `CA_CONNECT` action, staged once per link by
/// `dbCaAddLink` (`dbCa.c:397-401`) and serviced on the `dbCaTask`
/// (`ca_create_channel` + `ca_add_array_event`).
///
/// `Done` is terminal on purpose: C stages exactly one `CA_CONNECT` per link
/// and libca owns every reconnection attempt from then on. Re-staging on each
/// cache miss would turn a down remote into one connect attempt per record
/// scan.
#[derive(PartialEq, Eq, Debug)]
enum OpenState {
    Queued,
    InFlight,
    Done,
}

/// What has a place in [`QueueInner::ready`].
enum Ready {
    /// The value its link has when its turn comes.
    Put(LinkKey),
    /// A `pva` link's `scanForward`; a `ca` one's is a value, 1
    /// (`dbCa.c:614-619`).
    Forward(ForwardSlot),
}

impl Ready {
    fn is_ca(&self) -> bool {
        matches!(self, Self::Put(key) if key.channel.scheme == "ca")
    }
}

/// The places of a `pva` link's forwards, as its values have
/// ([`StagedPut::older`]), 0 for none. Used under [`LinkPutQueue::inner`].
#[derive(Default)]
pub(crate) struct LinkForwards {
    target: PutTarget,
    last: AtomicU64,
    /// The `ca` place the last stays behind.
    last_ca: AtomicU64,
    older: [AtomicU64; 2],
}

impl LinkForwards {
    pub(crate) fn to(target: PutTarget) -> Self {
        Self {
            target,
            ..Self::default()
        }
    }

    /// The forward at `place` is one staged later no more. False for a place
    /// given up.
    fn leaves(&self, place: u64) -> bool {
        let at = (self.older.iter())
            .chain([&self.last])
            .find(|at| at.load(Ordering::Relaxed) == place);
        at.inspect(|at| at.store(0, Ordering::Relaxed)).is_some()
    }
}

/// An open with what rides on it: iocInit's wait and its pass.
type ReadyOpen = (Channel, Option<super::CaLinkInit>, Option<super::OpenPass>);

#[derive(Default)]
struct QueueInner {
    /// Each link's last value not issued yet, with those before it. For
    /// each its key is in `ready`, a put task waits for its turn with it, its
    /// put is `in_flight` and has not taken it, or it is
    /// [`StagedPut::HELD_BACK`]: exactly one of these.
    links: HashMap<LinkKey, StagedPut>,
    /// Each with its number, which rises.
    ready: VecDeque<(u64, ChainPuts, Ready)>,
    /// How many places `ready` gave: the last one's number.
    places: u64,
    /// The last place `ready` gave a `pva` value.
    last_pva_put: u64,
    /// The last place `ready` gave a `ca` value that is no forward.
    last_ca_put: u64,
    /// Forwards that have a place and are not over.
    forwarding: usize,
    /// Puts whose turn came and that are not finished, by
    /// [`PutTurn::number`].
    in_flight: HashMap<u64, InFlight>,
    /// By the channel its puts name.
    targets: HashMap<RecordName, PutTarget>,
    /// Links whose plain put the lset makes wait: a target that does not take
    /// puts gets one at a time, then the latest.
    held: std::collections::HashSet<LinkKey>,
    /// Each `ca` link whose last put the owner dropped unsent: C consumes
    /// the action bits before `dbCaTask` skips a link that is down
    /// (`dbCa.c:1130`, `:1160`) or logs a failed `ca_array_put` (`:1181`),
    /// and no connect re-arms them —
    /// `dbCaPutLinkCallback` never sets `pvlOptOutNative` (`dbCa.c:556`), so
    /// `connectionCallback` writes nothing (`:871-876`). `newOutNative`
    /// stays set, so the link's next put counts in `nNoWrite`
    /// (`dbCa.c:582-583`). Never pending for the `dbCaSync` barrier.
    unsent: std::collections::HashSet<Site>,
    opens: HashMap<Channel, OpenState>,
    ready_opens: VecDeque<ReadyOpen>,
    /// Per-link count of staged values a later put on the same link
    /// overwrote — C's `pca->nNoWrite` (`dbCa.c:548`, `:582`), which lives on
    /// the `caLink` and is therefore per link, not per IOC. Keyed rather than
    /// summed because `dbcar` prints it beside each link's name
    /// (`dbCaTest.c:111-116`) and a whole-queue total cannot be attributed
    /// back to one of them.
    ///
    /// One entry per link field and channel: C's counter lives as long as
    /// the `caLink`, so it outlives the link going idle and starts over at a
    /// relink (`dbCa.c:380`).
    coalesced: HashMap<Site, u64>,
    /// Number of writes the owner has completed. Diagnostic.
    completed: u64,
    /// Number of link opens the owner has completed. Diagnostic.
    opened: u64,
}

impl QueueInner {
    fn is_idle(&self) -> bool {
        self.links.is_empty()
            && self.in_flight.is_empty()
            && self.forwarding == 0
            && !self
                .opens
                .values()
                .any(|s| matches!(s, OpenState::Queued | OpenState::InFlight))
    }

    /// Behind everything that has a place.
    fn place_put(&mut self, key: LinkKey, behind: ChainPuts) -> u64 {
        self.places += 1;
        if key.channel.scheme != "ca" {
            self.last_pva_put = self.places;
        } else if !key.channel.is_ca_forward() {
            self.last_ca_put = self.places;
        }
        let put = (self.places, behind, Ready::Put(key));
        self.ready.push_back(put);
        self.places
    }

    fn ready_at(&self, place: u64) -> Option<usize> {
        (self
            .ready
            .binary_search_by_key(&place, |(place, ..)| *place))
        .ok()
    }

    /// [`IssueLines::in_turn_at`] of what has a place.
    fn in_turn_at(&self, lines: &IssueLines, place: u64, run: &ChainPuts) -> bool {
        !(self.ready.iter().rev())
            .take_while(|(other, ..)| *other > place)
            .any(|(_, behind, next)| !next.is_ca() && run.follows(behind))
            && lines.in_turn_at(place, run)
    }

    /// What stays behind `by` goes out at `place`, that of a put staged before
    /// it through a line's own.
    #[cold]
    fn join(&mut self, lines: &mut IssueLines, place: u64, by: &ChainPuts, ca: bool) {
        let behind = match self.ready_at(place) {
            Some(at) => &mut self.ready[at].1,
            None => match lines.behind_mut(place) {
                Some(behind) => behind,
                None => return,
            },
        };
        behind.merge(by);
        let than = behind.last_ca;
        if !ca && than != by.last_ca {
            lines.stay_further_behind(place, than, by.last_ca);
        }
    }

    /// What was to go out at `from` does so at the earlier place `to`: whom to
    /// wake, the task at `from` too.
    #[cold]
    fn move_ahead(&mut self, lines: &parking_lot::Mutex<IssueLines>, from: u64, to: u64) -> Wakes {
        let lines = &mut *lines.lock();
        let ready = self.ready_at(from).and_then(|at| self.ready.remove(at));
        let behind = match &ready {
            Some((_, behind, _)) => Some(behind.clone()),
            None => lines.behind_mut(from).cloned(),
        };
        if let Some(mut behind) = behind {
            behind.last_ca = lines.last_ca_of(from, behind.last_ca);
            self.join(lines, to, &behind, false);
        }
        match ready {
            Some((.., next)) => {
                if matches!(next, Ready::Forward(_)) {
                    self.forwarding -= 1;
                }
                Wakes::default()
            }
            None => lines.pva_passes(from),
        }
    }

    /// The value of the put at `place` leaves its link, and whether that
    /// leaves one held back.
    fn take_at<K: Clone + Eq + std::hash::Hash>(
        links: &mut HashMap<K, StagedPut>,
        key: &K,
        place: u64,
    ) -> Option<(StagedPut, bool)> {
        let mut newest = links.remove(key)?;
        if newest.place == place {
            return Some((newest, false));
        }
        let older = newest.take_older(place);
        let held_back = newest.place == StagedPut::HELD_BACK;
        links.insert(key.clone(), newest);
        older.map(|older| (older, held_back))
    }

    /// The put at `place` comes to its link while that is held: the newest
    /// waits for the hold to end, one before it is given up.
    fn hold_back(&mut self, key: &LinkKey, place: u64) {
        let Some(newest) = self.links.get_mut(key) else {
            return;
        };
        if newest.place == place {
            newest.place = StagedPut::HELD_BACK;
        } else if let Some(older) = newest.take_older(place) {
            LinkPutQueue::supersede(self, key, older.completion);
        }
    }

    /// Give the link's newest value a place if it has none and waits for no
    /// older one. True if it did.
    fn place_held_back(&mut self, key: &LinkKey) -> bool {
        let waits = |s: &&StagedPut| s.place == StagedPut::HELD_BACK && s.older.is_none();
        let Some(behind) = (self.links.get(key).filter(waits)).map(|s| s.behind.clone()) else {
            return false;
        };
        let place = self.place_put(key.clone(), behind);
        if let Some(staged) = self.links.get_mut(key) {
            staged.place = place;
        }
        true
    }

    /// The target of the puts to `channel`.
    fn target_of<'a>(&mut self, channel: &'a Channel) -> &'a PutTarget {
        (channel.link).put_target(|| self.put_target(&channel.name, &|_| None))
    }

    /// [`LinkPutQueue::put_target`].
    fn put_target(&mut self, name: &[u8], serves: &dyn Fn(&[u8]) -> Option<Serves>) -> PutTarget {
        let channel = before(PVAJSON_IDENTITY_SEP, name);
        if let Some(target) = self.targets.get(channel) {
            return target.clone();
        }
        let leads_to = self.leads_to(channel, serves);
        self.new_target(channel.into(), leads_to)
    }

    /// Where `channel` leads. One that nothing `serves` is that of a field
    /// elsewhere.
    fn leads_to(&mut self, channel: &[u8], serves: &dyn Fn(&[u8]) -> Option<Serves>) -> LeadsTo {
        let Serves { name, at } = serves(channel).unwrap_or_else(|| Serves {
            name: before('.', channel).into(),
            at: TargetAt::Away,
        });
        let of = (name.as_bytes() != channel).then(|| self.put_target(name.as_bytes(), serves));
        LeadsTo { at, of }
    }

    fn new_target(&mut self, name: RecordName, leads_to: LeadsTo) -> PutTarget {
        if self.targets.len() == self.targets.capacity() {
            self.targets
                .retain(|_, target| Arc::strong_count(&target.0) > 1);
        }
        let target = PutTarget(Arc::new(TargetCell {
            leads_to: parking_lot::Mutex::new(leads_to),
            ..TargetCell::default()
        }));
        self.targets.insert(name, target.clone());
        target
    }
}

fn before(end: char, name: &[u8]) -> &[u8] {
    let mut parts = name.split(|&byte| char::from(byte) == end);
    parts.next().unwrap_or_default()
}

/// The workers' wake-up. A signal reaches every one that listens and is not
/// kept: one told to exit may still run beside the next, and neither may take
/// the other's. So a worker listens before it looks for work and its exit.
#[derive(Clone, Default)]
struct WorkSignal(Arc<tokio::sync::Notify>);

impl WorkSignal {
    fn signal(&self) {
        self.0.notify_waiters();
    }

    fn listen(&self) -> tokio::sync::futures::Notified<'_> {
        self.0.notified()
    }
}

/// A running `dbCaLink` worker.
struct Owner {
    /// C `dbCaCtl == ctlExit` (`dbCa.c:315`): the worker drains what is
    /// ready and returns. Its own, so that one which stopped itself still
    /// ends when a rebuild starts the next before it has returned.
    exit: Arc<std::sync::atomic::AtomicBool>,
    thread: std::thread::JoinHandle<()>,
}

/// The queue itself. Lives in `PvDatabaseInner`; one owner task drains it.
pub(crate) struct LinkPutQueue {
    inner: parking_lot::Mutex<QueueInner>,
    /// Locked under `inner`.
    lines: Arc<parking_lot::Mutex<IssueLines>>,
    /// Wakes the owner when a link becomes `Queued`. The owner holds its own
    /// handle, so it can park on the signal without holding the queue itself
    /// alive — the queue must be free to drop when the database does.
    work: WorkSignal,
    /// Wakes [`LinkPutQueue::sync`] waiters when the queue goes idle — the
    /// `dbCaSync` barrier (`dbCa.c:1126-1129`, `CA_SYNC`).
    idle: tokio::sync::Notify,
    /// The `dbCaLink` worker, from [`Self::start_owner`] to
    /// [`Self::shutdown`]. With none, a staged put is queued and not
    /// serviced, as on C's `workList`, until a `dbCaLinkInit`.
    owner: parking_lot::Mutex<Option<Owner>>,
    owners: crate::runtime::task::WorkerLine,
    cp_ready: Arc<CpReady>,
    /// The reactor the network half of this queue needs, captured where one is
    /// known to exist — construction time, which for an IOC is inside
    /// `IocApplication::run` and for a test is inside its `#[tokio::test]`.
    ///
    /// The queue is the one place on the record-processing chain that cannot
    /// live on the background executor: `LinkSet::connect_link` for a CA
    /// target builds a `CaClient`, whose transport manager and search engine
    /// own `tokio::net` sockets. Staging, by contrast, happens on whatever
    /// thread processed the record — often a blocking connection thread with
    /// no runtime — so the capability has to be carried here rather than read
    /// off the staging thread. `None` means no runtime existed at all when the
    /// database was built, and then an external link cannot work under any
    /// arrangement — so it is refused rather than dispatched somewhere that
    /// would only move the panic; see [`LinkPutQueue::network`]. A purely
    /// local `LinkSet` is unaffected: it never reaches this queue.
    reactor: Option<crate::runtime::task::BlockingBridge>,
}

impl Default for LinkPutQueue {
    fn default() -> Self {
        let work = WorkSignal::default();
        Self {
            inner: parking_lot::Mutex::new(QueueInner::default()),
            lines: Arc::default(),
            cp_ready: Arc::new(CpReady {
                slots: parking_lot::Mutex::new(VecDeque::new()),
                work: work.clone(),
            }),
            work,
            idle: tokio::sync::Notify::new(),
            owner: parking_lot::Mutex::new(None),
            owners: crate::runtime::task::WorkerLine::new(),
            reactor: crate::runtime::task::BlockingBridge::try_capture(),
        }
    }
}

impl Drop for LinkPutQueue {
    fn drop(&mut self) {
        // Teardown resolves every staged completion. `PutCompletion::drop`
        // does the resolving, so clearing the map is enough — and stays
        // correct if a future state variant carries a completion somewhere
        // this function would forget to visit.
        let inner = self.inner.get_mut();
        inner.links.clear();
        inner.in_flight.clear();
        inner.unsent.clear();
        // Wake the owner so it observes the dead `Weak` and exits instead of
        // parking on a signal nobody will ever send again.
        self.work.signal();
    }
}

impl LinkPutQueue {
    /// The reactor every network future dispatched by this queue runs on —
    /// the single owner of "this future may touch a socket", so no other site
    /// in the queue has to know which executor it is on.
    ///
    /// `None` is the no-runtime-anywhere state described on
    /// [`Self::reactor`], and it is a *refusal*, never a fallback: there is no
    /// second executor that could do the work. The process-global background
    /// executor cannot — `runtime::task::spawn_background` documents that it
    /// deliberately has no `tokio::net` reactor — so sending a CA open or
    /// put there only moves the panic onto a callback-pool worker. Callers
    /// refuse instead; [`super::PvDatabase::external_put_gate`] turns that
    /// into the record's LINK alarm before anything is staged.
    pub(crate) fn network(&self) -> Option<&crate::runtime::task::BlockingBridge> {
        self.reactor.as_ref()
    }

    /// Wake the owner for a local link action (`addAction`'s
    /// `epicsEventSignal(workListEvent)`, `dbCa.c:157-158`).
    pub(super) fn wake(&self) {
        self.work.signal();
    }

    /// Stage `value` on `key`, coalescing latest-wins onto any pending value
    /// (C `dbCa.c:582-583`). Returns the completion receiver for a
    /// [`PutWaiter::Notify`] put — the caller awaits it, which is the
    /// `dbCaPutLinkCallback` route; [`PutWaiter::None`] gets `None` and the
    /// caller returns immediately, which is `dbCaPutLink`. A
    /// [`PutWaiter::Record`] put completes its record and returns `None`.
    ///
    /// What its link still has staged on another `connection` than this put's
    /// has failed.
    ///
    /// A `pva` value stays behind the puts of `chain`; where the one staged
    /// before it does not, both are put. A third takes the place of the second,
    /// and what was staged behind that one, to find it there, stays behind this
    /// one. Where that would be ahead of one of the chain's own, it gets a
    /// place behind them, and with a fourth that does the third takes the
    /// second's.
    pub(crate) fn stage_put(
        &self,
        key: LinkKey,
        value: impl Into<QueuedValue>,
        waiter: PutWaiter<'_>,
        connection: Option<NonZeroU64>,
        chain: &mut Putting<'_>,
    ) -> Option<tokio::sync::oneshot::Receiver<Result<(), String>>> {
        let (op, completion, rx) = match waiter {
            PutWaiter::None => (LinkPutOp::Plain, None, None),
            PutWaiter::Notify => {
                let (tx, rx) = tokio::sync::oneshot::channel();
                (
                    LinkPutOp::Async,
                    Some(PutCompletion::Notify(Some(tx))),
                    Some(rx),
                )
            }
            PutWaiter::Record(done, band) => (
                LinkPutOp::Async,
                Some(PutCompletion::Record(Some((done.clone(), band)))),
                None,
            ),
        };
        let ca = key.channel.scheme == "ca";
        let mut staged = StagedPut {
            value: value.into(),
            op,
            completion,
            renewed: true,
            place: 0,
            behind: ChainPuts::default(),
            connection,
            older: None,
        };
        let mut moved = Wakes::default();
        let wake_work = {
            let mut inner = self.inner.lock();
            if !ca {
                (inner.target_of(&key.channel)).behind(chain.run);
            }
            let mut prev = inner.links.remove(&key);
            let queued = prev.is_some();
            if !queued {
                // Only a staged link, one in flight, an unsent idle one, or
                // this one can insert a slot.
                let could_insert =
                    inner.links.len() + inner.in_flight.len() + inner.unsent.len() + 1;
                if inner.coalesced.capacity() - inner.coalesced.len() < could_insert
                    && !inner.coalesced.contains_key(&site(&key))
                {
                    inner.coalesced.reserve(could_insert);
                }
            }
            // Empty unless a put was dropped, so the hot path skips this lookup.
            if !inner.unsent.is_empty() && inner.unsent.remove(&site(&key)) {
                Self::supersede(&mut inner, &key, None);
            }
            if (prev.as_ref()).is_some_and(|prev| prev.connection != connection) {
                let mut lost = prev.take();
                while let Some(put) = lost {
                    Self::supersede(&mut inner, &key, put.completion);
                    lost = put.older.map(|older| *older);
                }
            }
            // C's `callAdd` is false for a link already on the list
            // (`dbCa.c:135`), and its forward then leaves ahead of a value
            // staged before it. Here that one gets a place behind the value
            // too, as in [`Self::stage_forward`], a third once the first has
            // left.
            let takes_place = match &prev {
                Some(p) if ca => p.place > inner.last_ca_put || !key.channel.is_ca_forward(),
                Some(p) => {
                    p.place == StagedPut::HELD_BACK
                        || ((p.behind.last_ca == chain.run.last_ca || p.older.is_some())
                            && (!chain.run.any()
                                || inner.in_turn_at(&self.lines.lock(), p.place, chain.run)))
                }
                None => false,
            };
            chain.begin();
            staged.behind = chain.run.clone();
            let placed = match prev {
                Some(prev) if takes_place => {
                    staged.place = prev.place;
                    let as_before = staged.behind.is_of_run(&prev.behind)
                        && (ca || staged.behind.last_ca == prev.behind.last_ca);
                    if !as_before {
                        if prev.place != StagedPut::HELD_BACK {
                            inner.join(&mut self.lines.lock(), prev.place, &staged.behind, ca);
                        }
                        staged.behind.take_over(&prev.behind);
                    }
                    staged.older = prev.older;
                    Self::supersede(&mut inner, &key, prev.completion);
                    false
                }
                Some(prev) if ca && prev.older.is_some() => {
                    staged.place = StagedPut::HELD_BACK;
                    staged.behind.take_over(&prev.behind);
                    staged.older = prev.older;
                    Self::supersede(&mut inner, &key, prev.completion);
                    false
                }
                mut prev => {
                    let second = prev
                        .as_mut()
                        .and_then(|prev| prev.older.take_if(|second| second.older.is_some()));
                    if let Some((third, second)) = prev.as_mut().zip(second) {
                        moved = inner.move_ahead(&self.lines, third.place, second.place);
                        third.place = second.place;
                        third.older = second.older;
                        Self::supersede(&mut inner, &key, second.completion);
                    }
                    staged.older = prev.map(Box::new);
                    staged.place = inner.place_put(key.clone(), staged.behind.clone());
                    true
                }
            };
            if ca {
                chain.run.stay_behind(staged.place);
            }
            inner.links.insert(key, staged);
            placed
        };
        wake(moved);
        if wake_work {
            self.work.signal();
        }
        rx
    }

    /// Resolve a displaced value's completion — the only place a staged put
    /// is superseded, so the `nNoWrite` accounting has one owner.
    fn supersede(inner: &mut QueueInner, key: &LinkKey, prev: Option<PutCompletion>) {
        *inner.coalesced.entry(site(key)).or_insert(0) += 1;
        if let Some(c) = prev {
            c.resolve(
                false,
                Err("external link put superseded by a newer put on the same link".to_string()),
            );
        }
    }

    /// The target of the puts of a link named `name`; `serves` tells what
    /// serves a channel in this database.
    pub(super) fn put_target(
        &self,
        name: &[u8],
        serves: impl Fn(&[u8]) -> Option<Serves>,
    ) -> PutTarget {
        self.inner.lock().put_target(name, &serves)
    }

    /// A name leads elsewhere, `serves` says where: so may the links' targets.
    pub(super) fn targets_moved(&self, serves: impl Fn(&[u8]) -> Option<Serves>) {
        let inner = &mut *self.inner.lock();
        if inner.targets.is_empty() {
            return;
        }
        let targets: Vec<_> = (inner.targets.iter())
            .map(|(name, target)| (name.clone(), target.clone()))
            .collect();
        let moved: Vec<_> = (targets.iter())
            .map(|(name, _)| inner.leads_to(name.as_bytes(), &serves))
            .collect();
        let _between_asks = self.targets_move();
        for ((_, target), leads_to) in targets.iter().zip(moved) {
            target.lead_to(leads_to);
        }
    }

    /// [`TargetsMove`]. The lines are locked under any other lock.
    pub(super) fn targets_move(&self) -> TargetsMove<'_> {
        TargetsMove(Some(self.lines.lock()))
    }

    /// Stage a `pva` link's forward behind every `pva` value staged before it
    /// and the puts of `chain`: at the place of the link's last, if none of
    /// these values has a later one, on the terms of [`Self::stage_put`].
    /// pvxs's `put(true)` cancels the forward before it
    /// (`pvxs/ioc/pvalink_channel.cpp:266-280`), whose place would be ahead
    /// of the value this one is to process.
    pub(crate) fn stage_forward(&self, slot: &ForwardSlot, chain: &mut Putting<'_>) {
        let Some(link) = slot.forwards() else { return };
        let mut moved = Wakes::default();
        {
            let inner = &mut *self.inner.lock();
            link.target.behind(chain.run);
            let last = link.last.load(Ordering::Relaxed);
            let [first, second] = &link.older;
            let older = [first, second].map(|at| at.load(Ordering::Relaxed));
            let same = link.last_ca.load(Ordering::Relaxed) == chain.run.last_ca;
            if last > inner.last_pva_put && (same || older != [0, 0]) {
                let lines = &mut *self.lines.lock();
                if !chain.run.any() || inner.in_turn_at(lines, last, chain.run) {
                    chain.begin();
                    inner.join(lines, last, chain.run, false);
                    return;
                }
            }
            chain.begin();
            match older {
                [0, _] => first.store(last, Ordering::Relaxed),
                [_, 0] => second.store(last, Ordering::Relaxed),
                [first, second] => {
                    moved = inner.move_ahead(&self.lines, last, first.max(second));
                }
            }
            inner.places += 1;
            link.last.store(inner.places, Ordering::Relaxed);
            link.last_ca.store(chain.run.last_ca, Ordering::Relaxed);
            inner.forwarding += 1;
            let forward = Ready::Forward(slot.clone());
            (inner.ready).push_back((inner.places, chain.run.clone(), forward));
        }
        wake(moved);
        self.work.signal();
    }

    /// The forward's turn came: one staged from here on is another. False for
    /// a place given up, which forwards nothing.
    fn start_forward(&self, slot: &ForwardSlot, turn: &PutTurn) -> bool {
        let _inner = self.inner.lock();
        (slot.forwards()).is_some_and(|link| link.leaves(turn.number))
    }

    fn finish_forward(&self, slot: &ForwardSlot, turn: &PutTurn) {
        let idle = {
            let inner = &mut *self.inner.lock();
            if let Some(link) = slot.forwards() {
                link.leaves(turn.number);
            }
            inner.forwarding -= 1;
            inner.is_idle()
        };
        if idle {
            self.idle.notify_waiters();
        }
    }

    /// Owner-only: what is next, and its place in the line. A value stays
    /// where a later put on the link finds it, as `pputNative` does until
    /// `dbCaTask` pops the link (`dbCa.c:1115-1132`).
    fn take_ready(&self) -> Option<(Ready, PutTurn)> {
        let (next, (turn, woken)) = {
            let mut inner = self.inner.lock();
            let (place, behind, next) = inner.ready.pop_front()?;
            let (line, target) = match &next {
                Ready::Put(key) if key.channel.scheme == "ca" => {
                    (Line::Ca, inner.target_of(&key.channel).clone())
                }
                Ready::Put(key) => (Line::Pva, inner.target_of(&key.channel).clone()),
                Ready::Forward(slot) => {
                    let target = slot.forwards().map(|link| link.target.clone());
                    (Line::Pva, target.unwrap_or_default())
                }
            };
            (
                next,
                PutTurn::last(&self.lines, line, place, behind, target),
            )
        };
        wake([woken, None]);
        Some((next, turn))
    }

    /// The link's put reached `turn`: what it is, its value still on the link.
    /// `None` for a removed link, whose value is dropped
    /// (`dbCa.c:1135-1138`), for one that is held, whose last value waits,
    /// and for a place given up.
    fn start(&self, key: &LinkKey, turn: &PutTurn) -> Option<LinkPutOp> {
        let mut guard = self.inner.lock();
        let inner = &mut *guard;
        if key.channel.removed() {
            let staged = inner.links.remove(key)?;
            let idle = inner.is_idle();
            drop(guard);
            staged.removed();
            if idle {
                self.idle.notify_waiters();
            }
            return None;
        }
        if inner.held.contains(key) {
            inner.hold_back(key, turn.number);
            return None;
        }
        let staged = inner.links.get_mut(key)?.at(turn.number)?;
        staged.renewed = false;
        inner.in_flight.insert(
            turn.number,
            InFlight {
                key: key.clone(),
                op: None,
                completion: None,
                holds: false,
            },
        );
        Some(staged.op)
    }

    /// The put at `turn` finished as `written` says: its completion is
    /// resolved unless [`Self::remove_link`] took it, and the value it held
    /// back takes its place in the line. A value it never took fails with it,
    /// as `dbCaTask` drops the `pputNative` of a failed `ca_array_put`, or is
    /// put again if it was staged meanwhile.
    fn finish(&self, turn: &PutTurn, written: Written) {
        let mut guard = self.inner.lock();
        let inner = &mut *guard;
        inner.completed += 1;
        let Some(InFlight {
            key,
            op,
            mut completion,
            holds,
        }) = inner.in_flight.remove(&turn.number)
        else {
            return;
        };
        let mut held_back = holds && inner.held.remove(&key);
        let removed = key.channel.removed();
        let mut dropped = None;
        let op = match op {
            None if removed => {
                dropped = inner.links.remove(&key);
                None
            }
            None => match QueueInner::take_at(&mut inner.links, &key, turn.number) {
                Some((mut staged, _)) if staged.renewed && !inner.links.contains_key(&key) => {
                    staged.place = StagedPut::HELD_BACK;
                    inner.links.insert(key.clone(), staged);
                    held_back = true;
                    None
                }
                taken => taken.map(|(staged, behind)| {
                    completion = staged.completion;
                    held_back = behind;
                    if let Some(older) = staged.older {
                        inner.links.insert(key.clone(), *older);
                    }
                    staged.op
                }),
            },
            op => op,
        };
        // `newOutNative` is dbCa's; pvxs keeps no put a disconnect cancelled.
        let unsent = key.channel.scheme == "ca"
            && match op {
                Some(LinkPutOp::Async) => written.done == LinkPutDone::NotIssued,
                Some(LinkPutOp::Plain) => written.result.is_err(),
                None => false,
            };
        if unsent && !removed {
            if inner.links.contains_key(&key) {
                Self::supersede(inner, &key, None);
            } else {
                inner.unsent.insert(site(&key));
            }
        }
        let wake_work = held_back && inner.place_held_back(&key);
        let wake_idle = inner.is_idle();
        drop(guard);
        if let Some(staged) = dropped {
            staged.removed();
        }
        // A put callback dropped at `dbCa.c:1160` is left unanswered in C
        // until `caLinkDec` completes it on a relink (`dbCa.c:182-195`), so a
        // transient disconnect hangs the record PACT. That is a C defect, not
        // copied: the callback completes now, as `caLinkDec` completes it.
        if let Some(c) = completion {
            c.resolve(written.done == LinkPutDone::Inline, written.result);
        }
        if wake_work {
            self.work.signal();
        }
        if wake_idle {
            self.idle.notify_waiters();
        }
    }

    /// C `dbCaRemoveLink` (`dbCa.c:403-417`) of every link of `rec`'s
    /// `field` that is removed: its `CA_CLEAR_CHANNEL` reaches `caLinkDec`,
    /// which calls the `putCallback` still waiting on the server
    /// (`dbCa.c:182-195`), and the value staged behind it is never sent
    /// (`dbCa.c:1135-1138`). The write in flight runs on, and its answer
    /// completes nothing: `putComplete` finds `plink` cleared (`dbCa.c:1003`).
    pub(crate) fn remove_link(&self, rec: Option<super::RecordIdx>, field: &str) {
        let mut sent = Vec::new();
        let mut behind = Vec::new();
        {
            let inner = &mut *self.inner.lock();
            let removed = |key: &LinkKey| {
                key.link.rec == rec
                    && key.link.field.eq_ignore_ascii_case(field)
                    && key.channel.removed()
            };
            // A value whose turn has not come is dropped at its turn.
            for put in inner.in_flight.values_mut().filter(|p| removed(&p.key)) {
                sent.extend(put.completion.take());
                if put.op.is_none() {
                    behind.extend(inner.links.remove(&put.key));
                }
            }
            for key in inner.held.iter().filter(|key| removed(key)) {
                if (inner.links.get(key)).is_some_and(|s| s.place == StagedPut::HELD_BACK) {
                    behind.extend(inner.links.remove(key));
                }
            }
        }
        // `caLinkDec` runs on `dbCaTask`, so the record completes as an
        // inline callback would.
        for c in sent {
            c.resolve(
                true,
                Err(
                    "external link put dropped: the link was removed before it completed"
                        .to_string(),
                ),
            );
        }
        for staged in behind {
            staged.removed();
        }
    }

    /// Stage the OPEN of `key` — C `dbCaAddLink` (`dbCa.c:397-401`)
    /// delegates to `dbCaAddLinkCallback` (`:373-395`), whose one
    /// `addAction(pca, CA_CONNECT)` is `dbCa.c:393`. The checkout
    /// `R7.0.10-146-g8f5015b66` routes this through
    /// `dbCaAddLinkCallbackOpt` instead, which arrived with the iocInit
    /// connection-wait (`717d69e1f`, post-`R7.0.10` and in no tag) and does
    /// not exist at the pin. See `PvDatabase::external_link_targets`.
    /// Idempotent and
    /// terminal: a link that has ever been staged is never staged again, so a
    /// record scanning at 10 Hz against a down remote produces one connect
    /// attempt, not ten per second. Reconnection is the lset's job, as it is
    /// libca's in C.
    ///
    /// Returns true when this call is the one that staged it. `init` runs
    /// only then, before the owner can see the open, and what it returns
    /// rides with the open to the lsets.
    pub(crate) fn stage_open(
        &self,
        key: Channel,
        pass: Option<super::OpenPass>,
        init: impl FnOnce() -> Option<super::CaLinkInit>,
    ) -> bool {
        let staged = {
            let mut inner = self.inner.lock();
            if inner.opens.contains_key(&key) {
                false
            } else {
                inner.opens.insert(key.clone(), OpenState::Queued);
                inner.ready_opens.push_back((key, init(), pass));
                true
            }
        };
        if staged {
            self.work.signal();
        }
        staged
    }

    /// Owner-only: take the next link to open, `Queued` → `InFlight`.
    fn take_ready_open(&self) -> Option<ReadyOpen> {
        let mut inner = self.inner.lock();
        loop {
            let (key, init, pass) = inner.ready_opens.pop_front()?;
            match inner.opens.get_mut(&key) {
                Some(state @ OpenState::Queued) => {
                    *state = OpenState::InFlight;
                    return Some((key, init, pass));
                }
                // Only `Queued` is ever in the deque.
                _ => continue,
            }
        }
    }

    /// The open for `key` is over. `InFlight` → `Done`, or forgotten for a
    /// link removed meanwhile.
    fn finish_open(&self, key: &Channel) {
        let wake_idle = {
            let mut inner = self.inner.lock();
            inner.opened += 1;
            if key.link.is_removed() {
                inner.opens.remove(key);
            } else if let Some(state) = inner.opens.get_mut(key) {
                *state = OpenState::Done;
            }
            inner.is_idle()
        };
        if wake_idle {
            self.idle.notify_waiters();
        }
    }

    /// True when nothing is staged and nothing is in flight.
    pub(crate) fn is_idle(&self) -> bool {
        self.inner.lock().is_idle()
    }

    /// True while a put is in its turn.
    #[cfg(test)]
    pub(crate) fn is_in_flight(&self) -> bool {
        !self.inner.lock().in_flight.is_empty()
    }

    /// Number of link opens the owner has completed. Diagnostic.
    pub(crate) fn opened_count(&self) -> u64 {
        self.inner.lock().opened
    }

    /// Number of staged values a later put on the same link overwrote,
    /// summed over every link — C's `pca->nNoWrite` (`dbCa.c:548`, `:582`)
    /// aggregated the way `dbcar`'s trailing `(%lu disconnects, %lu writes
    /// prohibited)` total does (`dbCaTest.c:153-154`).
    pub(crate) fn coalesced_count(&self) -> u64 {
        self.inner
            .lock()
            .coalesced
            .iter()
            .filter(|((_, _, c), _)| !c.removed())
            .map(|(_, n)| n)
            .sum()
    }

    /// The same count for one link — the per-`caLink` `pca->nNoWrite`
    /// `dbcar` prints beside the link's name.
    pub(crate) fn coalesced_for(
        &self,
        rec: Option<super::RecordIdx>,
        field: &str,
        scheme: &str,
        name: &[u8],
    ) -> u64 {
        self.inner
            .lock()
            .coalesced
            .iter()
            .filter(|((r, f, c), _)| {
                *r == rec && *f == field && c.scheme == scheme && *c.name == *name && !c.removed()
            })
            .map(|(_, n)| *n)
            .sum()
    }

    /// C `dbCaRemoveLink`'s `CA_CLEAR_CHANNEL` (`dbCa.c:403-417`), which
    /// `dbCaTask` services ahead of every other action on the link
    /// (`dbCa.c:1135`): an open still queued is dropped, and what the queue
    /// keeps per link is forgotten. An open in flight is forgotten when it
    /// returns ([`Self::finish_open`]).
    pub(crate) fn retire(&self, link: super::LinkSerial) {
        let mut inner = self.inner.lock();
        inner
            .opens
            .retain(|c, state| c.link.serial() != link || *state == OpenState::InFlight);
        inner.ready_opens.retain(|(c, ..)| c.link.serial() != link);
        inner
            .coalesced
            .retain(|(_, _, c), _| c.link.serial() != link);
        inner.unsent.retain(|(_, _, c)| c.link.serial() != link);
    }

    /// Number of writes the owner has completed.
    pub(crate) fn completed_count(&self) -> u64 {
        self.inner.lock().completed
    }

    /// Block until the queue is idle — the `dbCaSync` barrier
    /// (`dbCa.c:1126-1129`: a `CA_SYNC` action the task answers only once it
    /// has drained everything ahead of it). Tests use it to make an enqueued
    /// put observable; `iocPause`-class callers use it to quiesce.
    pub(crate) async fn sync(&self) {
        loop {
            let notified = self.idle.notified();
            if self.is_idle() {
                return;
            }
            notified.await;
        }
    }

    /// Start the single owner task on its own `dbCaLink` thread at
    /// `epicsThreadPriorityMedium`, as C `dbCaLinkInitImpl` does
    /// (`dbCa.c:326-342`); a rebuild after [`Self::shutdown`] gets a fresh
    /// worker, as C's does. `db` is weak so the task cannot keep the database
    /// alive; it exits when the database is dropped. The network work it
    /// dispatches goes to [`Self::reactor`] — see that field.
    ///
    /// The call that starts it gets a latch that opens once the loop has
    /// registered with the watchdog — C `dbCaLinkInit` waits for exactly
    /// that (`dbCa.c:342-344`). `None` when the worker already runs.
    pub(crate) fn start_owner(
        self: &Arc<Self>,
        db: Weak<super::PvDatabaseInner>,
    ) -> Option<crate::runtime::sync::StartWait> {
        let mut owner = self.owner.lock();
        if owner.is_some() {
            return None;
        }
        let queue = Arc::downgrade(self);
        let work = self.work.clone();
        let exit = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let told = exit.clone();
        let (started, wait) = crate::runtime::sync::start_latch();
        let thread = crate::runtime::task::MandatoryThread::new(
            "dbCaLink",
            crate::runtime::task::ThreadPriority::Medium,
            crate::runtime::task::StackSizeClass::Big,
        )
        .spawn(self.owners.worker(move || {
            if let Err(e) =
                crate::runtime::task::block_on_sync(owner_loop(queue, work, told, db, started))
            {
                unreachable!("a fresh dbCaLink thread can always block: {e:?}");
            }
        }));
        *owner = Some(Owner { exit, thread });
        Some(wait)
    }

    /// Poll `worker` on the `dbCaLink` thread from now on: C `dbCaTask`
    /// runs every link's `CA_DBPROCESS` (`dbCa.c:1249-1256`). It waits for
    /// the owner to start, as a staged put does. Dropping the handle drops
    /// the worker.
    pub(crate) fn spawn_cp_worker(
        self: &Arc<Self>,
        worker: impl std::future::Future<Output = ()> + Send + 'static,
    ) -> CpWorker {
        let slot = Arc::new(CpSlot {
            worker: parking_lot::Mutex::new(CpState::Parked(Box::pin(worker))),
            queued: std::sync::atomic::AtomicBool::new(false),
            ready: Arc::downgrade(&self.cp_ready),
        });
        std::task::Wake::wake_by_ref(&slot);
        CpWorker(slot)
    }

    fn take_ready_cp(&self) -> Option<Arc<CpSlot>> {
        self.cp_ready.slots.lock().pop_front()
    }

    /// Owner-only: the links to open now, as [`Self::ready_puts`].
    fn ready_opens(
        self: &Arc<Self>,
    ) -> impl Iterator<
        Item = (
            TakenOpen,
            Option<super::CaLinkInit>,
            Option<super::OpenPass>,
        ),
    > + '_ {
        let ready = self.inner.lock().ready_opens.len();
        std::iter::from_fn(|| self.take_ready_open())
            .take(ready)
            .map(|(key, init, pass)| {
                let queue = self.clone();
                (TakenOpen { queue, key }, init, pass)
            })
    }

    /// Owner-only: the puts and forwards to issue now. One that becomes ready
    /// while these are served waits for the owner's next pass, as C's
    /// `addAction` appends it behind what is on `workList`: nothing queued
    /// waits for a list that refills.
    fn ready_puts(self: &Arc<Self>) -> impl Iterator<Item = Taken> + '_ {
        let ready = self.inner.lock().ready.len();
        std::iter::from_fn(|| self.take_ready())
            .take(ready)
            .map(|(next, turn)| {
                let queue = self.clone();
                match next {
                    Ready::Put(key) => Taken::Put(TakenPut {
                        queue,
                        key,
                        turn,
                        stage: PutStage::Waiting,
                    }),
                    Ready::Forward(slot) => Taken::Forward(TakenForward { queue, slot, turn }),
                }
            })
    }

    /// Owner-only: the CP workers to poll now, as [`Self::ready_puts`].
    fn ready_cps(&self) -> impl Iterator<Item = Arc<CpSlot>> + '_ {
        let ready = self.cp_ready.slots.lock().len();
        std::iter::from_fn(|| self.take_ready_cp()).take(ready)
    }

    /// C `dbCaShutdown` (`dbCa.c:311-320`): tell the owner to exit once it
    /// has drained what is ready, and join it. Nothing to stop when no owner
    /// runs.
    pub(crate) fn shutdown(&self) {
        let owner = self.owner.lock().take();
        if let Some(owner) = owner {
            self.end(owner);
        }
    }

    /// The next worker may be running already.
    fn end(&self, Owner { exit, thread }: Owner) {
        exit.store(true, std::sync::atomic::Ordering::Release);
        self.work.signal();
        let _ = self.owners.join(thread);
    }
}

impl HeldValue for LinkPutQueue {
    /// Off its link as the put is issued: one staged from here on is another.
    /// `None` for a link removed or held since its turn came, and for a value
    /// a later one replaced.
    fn take(&self, turn: u64, waits: bool) -> Option<(QueuedValue, LinkPutOp, Option<NonZeroU64>)> {
        let mut guard = self.inner.lock();
        let inner = &mut *guard;
        let put = inner.in_flight.get_mut(&turn)?;
        if put.key.channel.removed() {
            return None;
        }
        if waits && inner.held.contains(&put.key) {
            let key = put.key.clone();
            inner.hold_back(&key, turn);
            return None;
        }
        let (staged, held_back) = QueueInner::take_at(&mut inner.links, &put.key, turn)?;
        let StagedPut {
            value,
            op,
            completion,
            connection,
            older,
            ..
        } = staged;
        put.op = Some(op);
        put.completion = completion;
        put.holds = waits && op == LinkPutOp::Plain;
        if put.holds {
            inner.held.insert(put.key.clone());
        }
        if let Some(older) = older {
            let key = put.key.clone();
            Self::supersede(inner, &key, older.completion);
        } else if held_back {
            let key = put.key.clone();
            inner.place_held_back(&key);
            drop(guard);
            self.work.signal();
        }
        Some((value, op, connection))
    }
}

/// The single consumer — `dbCaTask`'s loop (`dbCa.c:1105-1260`).
///
/// Per dequeued link it resolves the lset and spawns the write, to be issued
/// in its [`PutTurn`]. C issues on the task itself, because `ca_array_put`
/// only queues into libca's send buffer; ours spawns because
/// `LinkSet::put_value` for pva is a full PUT round trip, which must not
/// stall the writes staged behind it, and a local put processes its target,
/// which holds up the puts behind it (`dbChannel_put` returns from the
/// target's `dbProcess`) and not this loop.
async fn owner_loop(
    queue: Weak<LinkPutQueue>,
    work: WorkSignal,
    exit: Arc<std::sync::atomic::AtomicBool>,
    db: Weak<super::PvDatabaseInner>,
    started: crate::runtime::sync::StartSignal,
) {
    // C `dbCaTask` registers with the watchdog before its loop
    // (`dbCa.c:1096`) and removes when told to exit (`:1262`). Unbounded: the
    // loop parks on `work` whenever no link has anything staged, which is an
    // IOC with quiet output links rather than a fault.
    let _watched = crate::runtime::taskwd::taskwd_insert(
        "dbCaLink",
        crate::runtime::taskwd::CheckIn::Unbounded,
        None,
    );
    drop(started);
    let ca_run = db.upgrade().map(|inner| inner.ca_run.clone());
    let mut open_lines = HashMap::<&'static str, OpenLine>::new();
    loop {
        // Register on the wake signal BEFORE draining, so a put staged
        // during the drain cannot be missed.
        let notified = work.listen();
        tokio::pin!(notified);
        notified.as_mut().enable();
        // C `dbCaTask` leaves once its `workList` is empty and `dbCaCtl` is
        // `ctlExit` (`dbCa.c:1122`): what was queued by then is in this pass.
        let exiting = exit.load(std::sync::atomic::Ordering::Acquire);
        let (serviced, ran) = {
            let Some(q) = queue.upgrade() else { return };
            match q.network() {
                Some(reactor) => {
                    // Opens first: a pending open is what a blocked cached read
                    // is waiting on, and C services `CA_CONNECT` on the same
                    // task ahead of that link's other actions
                    // (`dbCa.c:1133-1160`).
                    for (open, init, pass) in q.ready_opens() {
                        let key = &open.key;
                        let Some(inner) = db.upgrade() else { return };
                        let lset = resolve_lset(&inner, key.scheme);
                        let ca_links = inner.ca_links.clone();
                        drop(inner);
                        // A channel this database serves opens here, as
                        // `dbCaTask`'s own `CA_CONNECT`: local links connect,
                        // and are monitored, in the order they were added.
                        let init = if key.scheme == "ca" && !key.link.is_removed() {
                            match ca_links.connect_served(key.link_ref(), init).await {
                                Ok(()) => continue,
                                Err(init) => init,
                            }
                        } else {
                            init
                        };
                        // `dbCaTask` services no `CA_CONNECT` before `dbCaRun`
                        // (`dbCa.c:1106-1108`), and by then `dbInitServers` has
                        // bound this IOC's own server: an earlier first search
                        // could be lost.
                        let gate = ca_run.clone().filter(|_| key.scheme == "ca");
                        let turn = open_lines.entry(key.scheme).or_default().turn(gate);
                        let net = on_link_reactor(reactor, lset.as_deref(), key.link_ref());
                        net.spawn(async move {
                            turn.run(async {
                                match lset {
                                    Some(lset) if !open.key.link.is_removed() => {
                                        lset.connect_link(open.key.link_ref(), init).await
                                    }
                                    _ => drop(init),
                                }
                            })
                            .await;
                            drop(pass);
                            drop(open);
                        });
                    }
                    for taken in q.ready_puts() {
                        let mut put = match taken {
                            Taken::Put(put) => put,
                            Taken::Forward(forward) => {
                                reactor.reactor().spawn(forward.issue());
                                continue;
                            }
                        };
                        let key = &put.key;
                        let Some(inner) = db.upgrade() else { return };
                        let lset = resolve_lset(&inner, key.channel.scheme);
                        let holder = key
                            .link
                            .rec
                            .and_then(|rec| inner.record_table.get(rec))
                            .map(|cell| cell.name().clone());
                        drop(inner);
                        let net = on_link_reactor(reactor, lset.as_deref(), key.channel.link_ref());
                        net.spawn(async move {
                            put.turn.reached().await;
                            let op = put.start();
                            let queue = &put.queue;
                            let held = || StagedValue::held(queue.clone(), put.turn.number);
                            let value = match op {
                                None => return,
                                Some(LinkPutOp::Plain) => held(),
                                // Each put callback goes out: its writer
                                // waits for its own completion.
                                Some(LinkPutOp::Async) => match queue.take(put.turn.number, true) {
                                    Some((value, op, on)) => StagedValue::queued(value, op, on),
                                    None => held(),
                                },
                            };
                            let written = {
                                let holder = holder.as_ref().map(|name| name.as_bytes());
                                let write = run_put(lset.as_ref(), &put.key, holder, value);
                                tokio::pin!(write);
                                // An lset issues on the first poll.
                                let issued = std::future::poll_fn(|cx| {
                                    std::task::Poll::Ready(write.as_mut().poll(cx))
                                });
                                match issued.await {
                                    std::task::Poll::Ready(written) => written,
                                    std::task::Poll::Pending => {
                                        put.turn.pass();
                                        write.await
                                    }
                                }
                            };
                            put.finish(written);
                        });
                    }
                }
                // No reactor anywhere. Refuse what is here rather than
                // dispatch it — see [`LinkPutQueue::network`]. Reachable only
                // through a direct `stage_put`/`stage_open`, because
                // `external_put_gate` refuses this database's external puts
                // before they are staged; draining here so a caller that
                // bypassed the gate still gets its completion resolved rather
                // than left pending until teardown.
                None => {
                    q.ready_opens().for_each(drop);
                    for taken in q.ready_puts() {
                        if let Taken::Put(mut put) = taken
                            && put.start().is_some()
                        {
                            let refused = refuse_for_want_of_a_reactor(&put.key);
                            put.finish(refused);
                        }
                    }
                }
            }
            // `dbCaTask` services no link action before `dbCaRun`
            // (`dbCa.c:1106-1108`).
            let ran = ca_run.as_ref().is_some_and(|gate| gate.has_run());
            if ran && let Some(inner) = db.upgrade() {
                let ca_links = inner.ca_links.clone();
                drop(inner);
                ca_links.service_actions();
            }
            // `dbCaTask` is paused until `dbCaRun`, and a first event's
            // `CA_DBPROCESS` is queued behind every link's monitor queued by
            // then (`dbCa.c:1106-1108`, `:1209-1236`): the queue waits whole,
            // in wake order.
            let serviced = ca_run.as_ref().is_none_or(|gate| gate.serviced());
            if serviced {
                for slot in q.ready_cps() {
                    slot.poll();
                }
            }
            if exiting {
                return;
            }
            // The strong reference must not survive the await below, or the
            // queue could never drop and its teardown would never run.
            (serviced, ran)
        };
        // The poll's reads, not fresh ones: a gate serviced or run since the
        // poll skipped the CP slots or the link actions ends its wait at
        // once, where a fresh read would park on `work`, which their queued
        // wakes never signal again.
        match ca_run.as_ref().filter(|_| !serviced || !ran) {
            Some(gate) => {
                let monitors = gate.monitors_serviced();
                let reached = gate.reached();
                tokio::pin!(monitors, reached);
                std::future::poll_fn(|cx| {
                    if notified.as_mut().poll(cx).is_ready()
                        || (!serviced && monitors.as_mut().poll(cx).is_ready())
                        || (!ran && reached.as_mut().poll(cx).is_ready())
                    {
                        std::task::Poll::Ready(())
                    } else {
                        std::task::Poll::Pending
                    }
                })
                .await
            }
            None => notified.await,
        }
    }
}

/// The order one scheme's opens start in. `dbCaTask` makes each
/// `ca_create_channel` itself, in `workList` order (`dbCa.c:1140-1158`); here
/// an open is a task of its own, and has its first poll once the one staged
/// before it has had its own. One that then waits holds up none.
#[derive(Default)]
struct OpenLine {
    last: Option<tokio::sync::oneshot::Receiver<()>>,
}

impl OpenLine {
    /// The next open's turn, not reached before `gate` has run.
    fn turn(&mut self, gate: Option<Arc<super::processing::CaRunGate>>) -> OpenTurn {
        let (started, next) = tokio::sync::oneshot::channel();
        OpenTurn {
            before: self.last.replace(next),
            gate,
            started,
        }
    }
}

/// One open's place in its [`OpenLine`], passed on however it is dropped.
struct OpenTurn {
    before: Option<tokio::sync::oneshot::Receiver<()>>,
    gate: Option<Arc<super::processing::CaRunGate>>,
    started: tokio::sync::oneshot::Sender<()>,
}

impl OpenTurn {
    async fn run(self, open: impl std::future::Future<Output = ()>) {
        if let Some(before) = self.before {
            let _ = before.await;
        }
        if let Some(gate) = self.gate {
            gate.reached().await;
        }
        let mut open = std::pin::pin!(open);
        let first = std::future::poll_fn(|cx| std::task::Poll::Ready(open.as_mut().poll(cx))).await;
        drop(self.started);
        if first.is_pending() {
            open.await;
        }
    }
}

type CpFuture = std::pin::Pin<Box<dyn std::future::Future<Output = ()> + Send>>;

/// Woken CP workers in wake order: `workList`'s links with a
/// `CA_DBPROCESS` (`dbCa.c:130-159`), and the owner's wake signal.
struct CpReady {
    slots: parking_lot::Mutex<VecDeque<Arc<CpSlot>>>,
    work: WorkSignal,
}

/// Where a link's CP worker is.
enum CpState {
    Parked(CpFuture),
    /// With the owner polling it. `again` when a wake during the poll was
    /// taken by the owner started since, which could not poll it.
    Polling {
        again: bool,
    },
    /// Finished, or its [`CpWorker`] was dropped.
    Ended,
}

/// One link's CP worker. Only the owner polls it, so it never runs on the
/// thread that woke it.
struct CpSlot {
    worker: parking_lot::Mutex<CpState>,
    /// In `cp_ready`: `addAction`'s `link_action != 0` (`dbCa.c:135`).
    queued: std::sync::atomic::AtomicBool,
    /// Not the queue: its link map holds database channels, and a slot's
    /// `Send` proof through them overflows the recursion limit downstream.
    ready: Weak<CpReady>,
}

impl CpSlot {
    fn poll(self: &Arc<Self>) {
        // Cleared first, so a wake during the poll queues it again.
        self.queued
            .store(false, std::sync::atomic::Ordering::SeqCst);
        let mut worker = {
            let mut state = self.worker.lock();
            match std::mem::replace(&mut *state, CpState::Polling { again: false }) {
                CpState::Parked(worker) => worker,
                CpState::Polling { .. } => {
                    *state = CpState::Polling { again: true };
                    return;
                }
                CpState::Ended => {
                    *state = CpState::Ended;
                    return;
                }
            }
        };
        let waker = std::task::Waker::from(self.clone());
        let done = worker
            .as_mut()
            .poll(&mut std::task::Context::from_waker(&waker))
            .is_ready();
        // Decided under the lock `CpWorker::drop` takes, so a drop during
        // the poll cannot miss the worker.
        let mut state = self.worker.lock();
        let CpState::Polling { again } = *state else {
            return;
        };
        if done {
            *state = CpState::Ended;
            return;
        }
        *state = CpState::Parked(worker);
        drop(state);
        if again {
            std::task::Wake::wake_by_ref(self);
        }
    }
}

impl std::task::Wake for CpSlot {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        if self.queued.swap(true, std::sync::atomic::Ordering::SeqCst) {
            return;
        }
        if let Some(ready) = self.ready.upgrade() {
            ready.slots.lock().push_back(self.clone());
            ready.work.signal();
        }
    }
}

/// A link's CP worker on the `dbCaLink` thread
/// (`LinkPutQueue::spawn_cp_worker`); dropping it drops the worker.
pub struct CpWorker(Arc<CpSlot>);

impl Drop for CpWorker {
    fn drop(&mut self) {
        let worker = std::mem::replace(&mut *self.0.worker.lock(), CpState::Ended);
        drop(worker);
    }
}

/// Offer `f` the one lset `scheme` names, if registered. Single owner of the
/// scheme → lset mapping, shared with `PvDatabase::read_external` so a
/// link's cached read and its staged open address the same lset. Allocates
/// nothing: a cycle asks it.
pub(super) fn find_lset<T>(
    inner: &super::PvDatabaseInner,
    scheme: &str,
    f: impl FnOnce(&DynLinkSet) -> Option<T>,
) -> Option<T> {
    inner.link_sets.load().get_ref(scheme).and_then(f)
}

/// Where a link action on `link` of `lset` runs: the lset's own reactor,
/// else the database's.
fn on_link_reactor(
    bridge: &crate::runtime::task::BlockingBridge,
    lset: Option<&dyn super::LinkSet>,
    link: LinkRef<'_>,
) -> crate::runtime::task::Reactor {
    lset.and_then(|lset| lset.network_reactor(link))
        .unwrap_or_else(|| bridge.reactor())
}

/// [`find_lset`]'s lset, held past the registry snapshot for an await.
pub(super) fn resolve_lset(inner: &super::PvDatabaseInner, scheme: &str) -> Option<DynLinkSet> {
    find_lset(inner, scheme, |lset| Some(lset.clone()))
}

/// Resolve a staged write that no owner can perform, because the database
/// captured no reactor ([`LinkPutQueue::network`]).
///
/// The failure is reported the way C reports a put it could not deliver — on
/// the task, through `errlogPrintf` (`db/dbCa.c:1175-1179`
/// (`dbCaTask`); epics-base R7.0.10) — and the completion is resolved so the
/// writer unblocks with an error instead of waiting for a wire write
/// that will never be attempted.
fn refuse_for_want_of_a_reactor(key: &LinkKey) -> Written {
    let msg = format!(
        "external link put to '{}' refused: this database was built with no \
         tokio runtime, so no link set can reach the network",
        key.channel.name
    );
    crate::runtime::log::errlog_vprintf(format_args!("dbCa: {msg}\n"));
    Written {
        done: LinkPutDone::Callback,
        result: Err(msg),
    }
}

/// Perform one dequeued write. The network suspension lives here — on the
/// owner's spawned task, never on a record-processing thread.
/// The lset reports its own failure, as dbCa and pvxs each do.
async fn run_put(
    lset: Option<&DynLinkSet>,
    key: &LinkKey,
    holder: Option<&[u8]>,
    value: StagedValue,
) -> Written {
    let link = key.channel.link_ref();
    let (done, result) = match lset {
        Some(lset) => lset.put_staged(link, holder, value).await,
        None => (
            LinkPutDone::Callback,
            Err(format!(
                "no link set accepted the write to external link '{}'",
                key.channel.name
            )),
        ),
    };
    Written { done, result }
}

#[cfg(test)]
mod tests {
    use super::super::record_lock::LockRecord;
    use super::*;
    use crate::server::database::LinkShape;
    use crate::server::database::Unsent;
    use crate::server::database::link_set::LinkSerial;
    use crate::types::EpicsValue;

    use std::future::Future;
    use std::task::{Context, Poll, Waker};

    fn coalesced(q: &LinkPutQueue, k: &LinkKey) -> u64 {
        q.coalesced_for(k.link.rec, k.link.field, k.channel.scheme, &k.channel.name)
    }

    #[derive(PartialEq, Eq, Hash)]
    enum Putter {
        Record(u32),
        Link(LinkSerial),
        Forward(usize),
    }

    fn own_run_of(putter: Putter) -> &'static OwnRun {
        thread_local! {
            static RUNS: std::cell::RefCell<HashMap<Putter, &'static OwnRun>> =
                Default::default();
        }
        RUNS.with_borrow_mut(|runs| {
            *runs
                .entry(putter)
                .or_insert_with(|| Box::leak(Box::default()))
        })
    }

    /// Records by number, and what a chain of theirs leaves.
    #[derive(Default)]
    struct Records([OwnRun; 10]);

    impl Records {
        /// The puts of `record`'s run, the last `ca` one at `last_ca`.
        fn run_of(&self, record: usize, last_ca: u64) -> ChainPuts {
            ChainPuts::new(last_ca, Some(self.0[record].get().clone()), None)
        }

        /// A run asked for by one with `puts`.
        fn asked_by(&self, puts: &ChainPuts) -> ChainPuts {
            let request = OnceRequest::default();
            request.ask(puts.clone());
            request.take()
        }

        fn puts(&self, record: usize, run: &mut ChainPuts) {
            Putting::new(run, Some(&self.0[record])).begin();
        }

        /// The last `ca` put `puts` stays behind and the records whose runs.
        fn behind(&self, puts: &ChainPuts) -> (u64, Vec<usize>) {
            let has = |record: &usize| {
                puts.all()
                    .is_some_and(|runs| runs.has(&self.0[*record].get().runs.0[0]))
            };
            (puts.last_ca, (0..self.0.len()).filter(has).collect())
        }
    }

    impl LinkPutQueue {
        /// [`Self::stage_put`] by the record of `key`, or its link for one.
        fn stage_in(
            &self,
            key: LinkKey,
            value: impl Into<QueuedValue>,
            waiter: PutWaiter<'_>,
            connection: Option<NonZeroU64>,
            run: &mut ChainPuts,
        ) -> Option<tokio::sync::oneshot::Receiver<Result<(), String>>> {
            let own = match key.link.rec {
                Some(rec) => own_run_of(Putter::Record(rec.raw())),
                None => own_run_of(Putter::Link(key.channel.link.serial())),
            };
            let run = &mut Putting::new(run, Some(own));
            self.stage_put(key, value, waiter, connection, run)
        }

        /// [`Self::stage_forward`] by a record that `slot` is the link of.
        fn forward_in(&self, slot: &ForwardSlot, run: &mut ChainPuts) {
            let link = std::ptr::from_ref(slot.forwards().unwrap()).addr();
            let own = own_run_of(Putter::Forward(link));
            self.stage_forward(slot, &mut Putting::new(run, Some(own)));
        }

        /// [`Self::stage_put`] on a link without connections.
        fn stage(
            &self,
            key: LinkKey,
            value: impl Into<QueuedValue>,
            waiter: PutWaiter<'_>,
        ) -> Option<tokio::sync::oneshot::Receiver<Result<(), String>>> {
            self.stage_in(key, value, waiter, None, &mut ChainPuts::default())
        }
    }

    #[test]
    fn a_scan_once_of_several_requests_stays_behind_the_puts_of_each() {
        let once = OnceRequest::default();
        let records = Records::default();
        let [third, fifth] = [(1, 3), (2, 5)].map(|(run, last_ca)| records.run_of(run, last_ca));
        let none = ChainPuts::default();
        assert!(once.ask(fifth.clone()));
        assert!(!once.ask(third.clone()) && !once.ask(none.clone()));
        assert_eq!(records.behind(&once.take()), (5, vec![1, 2]));
        assert!(once.ask(none));
        assert_eq!(records.behind(&once.take()), (0, vec![]));
    }

    thread_local! {
        static LATCHES: std::cell::RefCell<HashMap<String, crate::server::record::OpenLatch>> =
            Default::default();
    }

    /// One more queue for the test, with links of its own.
    fn next_queue() -> LinkPutQueue {
        LATCHES.with(|l| l.borrow_mut().clear());
        LinkPutQueue::default()
    }

    /// One link identity per name per test thread, so a key keeps one
    /// channel across calls.
    fn latch(name: &str) -> crate::server::record::OpenLatch {
        LATCHES.with(|l| l.borrow_mut().entry(name.into()).or_default().clone())
    }

    fn key_on(name: &str, link: &crate::server::record::OpenLatch) -> LinkKey {
        LinkKey {
            link: LinkId {
                rec: None,
                field: "OUT",
            },
            channel: Channel::new("ca", name.as_bytes(), link),
        }
    }

    fn key(name: &str) -> LinkKey {
        key_on(name, &latch(name))
    }

    /// The latch of the link `instance` stores on `field`.
    fn stored_latch(
        instance: &crate::server::record::RecordInstance,
        field: &str,
    ) -> crate::server::record::OpenLatch {
        match &**instance.stored_link_shared(field).unwrap() {
            crate::server::record::ParsedLink::Db(db) => db.external().open.clone(),
            link => link.external().unwrap().open.clone(),
        }
    }

    /// A write the lset answered, `unsent` or sent.
    fn written(unsent: bool) -> Written {
        if unsent {
            Written {
                done: LinkPutDone::NotIssued,
                result: Err("not issued".into()),
            }
        } else {
            Written {
                done: LinkPutDone::Callback,
                result: Ok(()),
            }
        }
    }

    fn take_put(q: &LinkPutQueue) -> Option<(LinkKey, PutTurn)> {
        match q.take_ready()? {
            (Ready::Put(key), turn) => Some((key, turn)),
            (Ready::Forward(_), _) => panic!("a forward"),
        }
    }

    /// The next put at its turn: its link, the turn and the value.
    fn issue(q: &LinkPutQueue) -> Option<(LinkKey, PutTurn, EpicsValue)> {
        let (key, turn) = take_put(q)?;
        q.start(&key, &turn)?;
        let (value, ..) = q.take(turn.number, true)?;
        Some((key, turn, value.for_target(None)?))
    }

    /// The same of the next one that sends.
    fn issue_next(q: &LinkPutQueue) -> Option<(LinkKey, PutTurn, EpicsValue)> {
        loop {
            let (key, turn) = take_put(q)?;
            if q.start(&key, &turn).is_some() {
                let (value, ..) = q.take(turn.number, true)?;
                return Some((key, turn, value.for_target(None)?));
            }
        }
    }

    /// Read a completion out of its receiver with no runtime at all.
    ///
    /// The resolutions these tests assert — supersession and teardown — are
    /// performed *synchronously*, inside `stage_put` and inside `Drop`, so
    /// the receiver is `Ready` on its first poll and no reactor is involved.
    /// Polling by hand rather than `.await`ing says exactly that: `Pending`
    /// means the completion was left unresolved, which is the invariant
    /// under test, and it fails here instead of hanging. It also keeps both
    /// tests running on the exec backend and adds no site to this file's
    /// RTEMS-EXEC-MODEL-ALLOW census.
    fn resolved(rx: tokio::sync::oneshot::Receiver<Result<(), String>>) -> Result<(), String> {
        let mut rx = std::pin::pin!(rx);
        match rx.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
            Poll::Ready(out) => out.expect("completion resolved, not dropped"),
            Poll::Pending => panic!("completion was left unresolved"),
        }
    }

    /// Boundary: two plain puts staged on ONE link before the owner picks it
    /// up. C keeps a single `pputNative` buffer, so the second overwrites the
    /// first and only bumps `nNoWrite` (`dbCa.c:582-583`) — latest-wins, and
    /// the link is enqueued once (`callAdd = (pca->link_action == 0)`,
    /// `dbCa.c:135`). This is C's answer to "what happens when the queue is
    /// full": there is no queue to fill.
    #[test]
    fn second_put_on_same_link_coalesces_latest_wins() {
        let q = LinkPutQueue::default();
        assert!(
            q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None)
                .is_none()
        );
        assert!(
            q.stage(key("A"), EpicsValue::Long(2), PutWaiter::None)
                .is_none()
        );

        assert_eq!(q.coalesced_count(), 1, "one put must be coalesced away");
        let (k, _, value) = issue(&q).expect("one ready link");
        assert_eq!(k, key("A"));
        assert_eq!(value, EpicsValue::Long(2), "latest value wins");
        assert!(
            q.take_ready().is_none(),
            "the link is enqueued exactly once"
        );
    }

    /// Boundary: the count is attributed to the LINK that lost the value,
    /// not to the queue. C keeps `nNoWrite` on the `caLink` (`dbCa.c:548`,
    /// `:582`) and `dbcar` prints it beside that link's name, so a second
    /// link's supersessions must not show up against the first.
    #[test]
    fn the_coalesce_count_is_attributed_per_link() {
        let q = LinkPutQueue::default();
        for v in [1, 2, 3] {
            q.stage(key("A"), EpicsValue::Long(v), PutWaiter::None);
        }
        q.stage(key("B"), EpicsValue::Long(9), PutWaiter::None);

        assert_eq!(coalesced(&q, &key("A")), 2);
        assert_eq!(coalesced(&q, &key("B")), 0);
        // Never staged at all — C's `pca == NULL`, zero rather than absent.
        assert_eq!(coalesced(&q, &key("C")), 0);
        assert_eq!(q.coalesced_count(), 2, "the total is still the sum");
    }

    fn table(q: &LinkPutQueue) -> (usize, usize) {
        let inner = q.inner.lock();
        (inner.coalesced.len(), inner.coalesced.capacity())
    }

    fn put(q: &LinkPutQueue, name: &str, v: i32) {
        q.stage(key(name), EpicsValue::Long(v), PutWaiter::None);
    }

    /// Give `name` its count slot and leave it idle.
    fn slot_idle(q: &LinkPutQueue, name: &str) {
        put(q, name, 1);
        put(q, name, 2);
        let (_, k, _) = issue(q).expect("ready");
        q.finish(&k, written(false));
    }

    /// Boundary: a link's first overwrite inserts its count slot, which
    /// allocates in a table with no room, so the stage before it makes room
    /// for every link staged at once.
    #[test]
    fn the_first_overwrite_finds_room_for_its_count() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        let (_, room) = table(&q);
        assert!(room > 0, "a stage leaves room");
        put(&q, "A", 2);
        assert_eq!(table(&q), (1, room), "the overwrite grew nothing");

        // C and D both staged when each has its first overwrite.
        put(&q, "B", 1);
        put(&q, "B", 2);
        put(&q, "C", 1);
        put(&q, "D", 1);
        let (_, room) = table(&q);
        put(&q, "C", 2);
        put(&q, "D", 2);
        assert_eq!(table(&q), (4, room), "two first overwrites grew nothing");
    }

    /// The same for two first overwrites behind writes in flight.
    #[test]
    fn a_first_overwrite_behind_a_write_in_flight_finds_room() {
        let q = LinkPutQueue::default();
        slot_idle(&q, "A");
        slot_idle(&q, "B");
        put(&q, "C", 1);
        put(&q, "D", 1);
        let _c = issue(&q).expect("C in flight");
        let _d = issue(&q).expect("D in flight");
        put(&q, "C", 2);
        put(&q, "D", 2);
        let (len, room) = table(&q);
        put(&q, "C", 3);
        put(&q, "D", 3);
        assert_eq!(
            table(&q),
            (len + 2, room),
            "two first overwrites grew nothing"
        );
    }

    /// The same for two unsent writes that a restaged put supersedes.
    #[test]
    fn an_unsent_write_behind_a_restaged_put_finds_room() {
        let q = LinkPutQueue::default();
        slot_idle(&q, "A");
        slot_idle(&q, "B");
        put(&q, "C", 1);
        put(&q, "D", 1);
        let (_, c, _) = issue(&q).expect("C in flight");
        let (_, d, _) = issue(&q).expect("D in flight");
        put(&q, "C", 2);
        put(&q, "D", 2);
        let (len, room) = table(&q);
        q.finish(&c, written(true));
        q.finish(&d, written(true));
        assert_eq!(
            table(&q),
            (len + 2, room),
            "two unsent supersedes grew nothing"
        );
    }

    /// Boundary: a link whose write went unsent while it had no other put
    /// inserts its slot on its next put, so other links leave it room.
    #[test]
    fn an_unsent_idle_links_next_put_finds_room() {
        let q = LinkPutQueue::default();
        put(&q, "C", 1);
        let (_, capacity) = table(&q);
        let (_, c, _) = issue(&q).expect("C in flight");
        q.finish(&c, written(true));
        // As many links as `capacity` take the room and go idle, then the
        // snapshot is taken before C's next stage.
        for name in ["A", "B", "D", "E", "F", "G", "H"]
            .into_iter()
            .take(capacity)
        {
            slot_idle(&q, name);
        }
        let (len, room) = table(&q);
        put(&q, "C", 2);
        assert_eq!(coalesced(&q, &key("C")), 1, "the unsent write is counted");
        assert_eq!(table(&q), (len + 1, room), "C's insert grew nothing");
    }

    /// Boundary: a link that holds its slot inserts none, so its stage grows
    /// nothing, even with the table full.
    #[test]
    fn a_slotted_links_stage_leaves_a_full_table_alone() {
        let q = LinkPutQueue::default();
        let mut slotted = Vec::new();
        for name in ["A", "B", "C", "D", "E", "F", "G", "H"] {
            slot_idle(&q, name);
            slotted.push(name);
            let (len, room) = table(&q);
            if len == room {
                break;
            }
        }
        let full = table(&q);
        assert_eq!(full.0, full.1, "the table is full");
        for name in &slotted {
            put(&q, name, 3);
        }
        assert_eq!(table(&q), full, "the stages grew nothing");
    }

    /// Boundary: two link fields naming ONE channel. C gives each `DBLINK` its
    /// own `caLink` and so its own `pputNative` (`dbCa.c:380-392`): neither
    /// put supersedes the other, and both are written.
    #[test]
    fn two_links_to_one_channel_do_not_coalesce() {
        let q = LinkPutQueue::default();
        let other = LinkKey {
            link: LinkId {
                field: "OUTB",
                ..key("A").link
            },
            ..key("A")
        };
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        q.stage(other.clone(), EpicsValue::Long(2), PutWaiter::None);

        assert_eq!(q.coalesced_count(), 0);
        let (k1, _, v1) = issue(&q).expect("first link ready");
        let (k2, _, v2) = issue(&q).expect("second link ready");
        assert_eq!((k1, v1), (key("A"), EpicsValue::Long(1)));
        assert_eq!((k2, v2), (other, EpicsValue::Long(2)));
    }

    /// Boundary: the per-link count SURVIVES the link going idle. C's counter
    /// lives on the `caLink`, which outlives any one staged value, so a link
    /// that drained and was written to again must not report a fresh zero.
    #[test]
    fn the_coalesce_count_outlives_the_links_pending_state() {
        let q = LinkPutQueue::default();
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        q.stage(key("A"), EpicsValue::Long(2), PutWaiter::None);
        assert_eq!(coalesced(&q, &key("A")), 1);
        let (_, k, _) = issue(&q).expect("ready");
        q.finish(&k, written(false));
        assert!(q.is_idle(), "nothing pending on any link");
        assert_eq!(coalesced(&q, &key("A")), 1);
    }

    /// Boundary: distinct links do NOT coalesce — one ready entry each, in
    /// staging order (`workList` is a FIFO: `ellAdd` / `ellGet`).
    #[test]
    fn distinct_links_keep_their_own_pending_value() {
        let q = LinkPutQueue::default();
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        q.stage(key("B"), EpicsValue::Long(2), PutWaiter::None);
        assert_eq!(q.coalesced_count(), 0);
        assert_eq!(issue(&q).expect("A first").0, key("A"));
        assert_eq!(issue(&q).expect("B second").0, key("B"));
        assert!(q.take_ready().is_none());
    }

    /// Boundary: a put staged behind an issued one of the same link, whose
    /// answer is still open, takes its own place, ahead of a later link's:
    /// `dbCaTask` clears `link_action` before the wire write (`dbCa.c:1130`),
    /// so `addAction` appends the link again.
    #[test]
    fn a_put_behind_an_issued_one_keeps_its_place() {
        let q = LinkPutQueue::default();
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::Notify);
        let (_, first, _) = issue(&q).expect("ready");
        put(&q, "A", 2);
        put(&q, "B", 3);

        let (k, second, value) = issue(&q).expect("A's place");
        assert_eq!((k, value), (key("A"), EpicsValue::Long(2)));
        assert_eq!(issue(&q).expect("B's place").0, key("B"));
        assert_eq!(q.coalesced_count(), 0, "both of A's were issued");
        q.finish(&second, written(false));
        assert!(!q.is_idle(), "A's first is not answered");
        q.finish(&first, written(false));
    }

    /// Boundary: a value staged while its link's put waits for its turn
    /// overwrites that put's, at its place (`dbCa.c:582-583`).
    #[test]
    fn a_put_waiting_for_its_turn_takes_the_latest_value() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        put(&q, "B", 2);
        let (a, turn) = take_put(&q).expect("ready");
        put(&q, "A", 3);

        q.start(&a, &turn).expect("A's turn");
        let (value, ..) = q.take(turn.number, true).expect("A's value");
        assert_eq!(value.for_target(None), Some(EpicsValue::Long(3)));
        assert_eq!(coalesced(&q, &a), 1);
        assert_eq!(issue(&q).expect("ready").0, key("B"));
        assert!(q.take_ready().is_none(), "A was enqueued once");
    }

    /// The next put at its turn, its value not taken yet.
    fn start(q: &LinkPutQueue) -> (LinkKey, PutTurn) {
        let (key, turn) = take_put(q).expect("ready");
        q.start(&key, &turn).expect("its turn");
        (key, turn)
    }

    fn value_of(q: &LinkPutQueue, turn: &PutTurn) -> EpicsValue {
        q.take(turn.number, true)
            .and_then(|(value, ..)| value.for_target(None))
            .expect("a value")
    }

    /// Boundary: a value staged after its link's put came to its turn and
    /// before it is issued goes out in that put's place; one staged after it
    /// is another put.
    #[test]
    fn a_put_not_issued_yet_sends_the_latest_value_in_its_place() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        let (_, first) = start(&q);
        put(&q, "B", 2);
        put(&q, "A", 3);
        assert_eq!(coalesced(&q, &key("A")), 1);
        let (b, behind) = start(&q);
        assert_eq!(b, key("B"));
        assert!(q.take_ready().is_none(), "A keeps its place");

        assert_eq!(value_of(&q, &first), EpicsValue::Long(3));
        put(&q, "A", 4);
        assert_eq!(coalesced(&q, &key("A")), 1, "3 is sent");
        assert!(issue(&q).is_none(), "A is held");
        q.finish(&first, written(false));
        assert_eq!(value_of(&q, &behind), EpicsValue::Long(2));
        q.finish(&behind, written(false));
        let (_, last, value) = issue(&q).expect("A's next");
        assert_eq!(value, EpicsValue::Long(4));
        q.finish(&last, written(false));
        assert!(q.is_idle());
    }

    /// Boundary: a put that fails before it is issued loses its value, but not
    /// one staged since its turn, whose own `addAction` is still owed.
    #[test]
    fn a_put_failed_before_it_is_issued_keeps_only_a_later_value() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        put(&q, "A", 2);
        let (_, first) = start(&q);
        q.finish(&first, written(true));
        assert!(q.take_ready().is_none(), "nothing was put since");
        assert!(q.is_idle());

        put(&q, "A", 3);
        assert_eq!(coalesced(&q, &key("A")), 2, "2 went unsent");
        let (_, second) = start(&q);
        put(&q, "A", 4);
        q.finish(&second, written(true));
        assert!(!q.is_idle());
        let (_, third, value) = issue(&q).expect("put again");
        assert_eq!(value, EpicsValue::Long(4));
        q.finish(&third, written(false));
        assert!(q.is_idle());
        assert_eq!(coalesced(&q, &key("A")), 3);
    }

    /// Boundary: two puts of a link start before either takes its value, as
    /// while the link opens. The first holds the link; the second waits.
    #[test]
    fn a_link_held_since_its_put_started_keeps_that_one_too() {
        for renewed in [false, true] {
            let q = LinkPutQueue::default();
            put(&q, "T.PROC", 1);
            let (_, first) = start(&q);
            put(&q, "T.A", 2);
            put(&q, "T.PROC", 3);
            let (_, value, _) = issue(&q).expect("the value");
            q.finish(&value, written(false));
            let (_, second) = start(&q);
            assert_eq!(value_of(&q, &first), EpicsValue::Long(1));
            assert!(q.take(second.number, true).is_none(), "held");
            q.finish(&second, written(true));
            if renewed {
                put(&q, "T.PROC", 4);
            }
            assert!(issue_next(&q).is_none(), "held");
            q.finish(&first, written(false));
            let (k, last, value) = issue_next(&q).expect("the second");
            let sent = EpicsValue::Long(if renewed { 4 } else { 3 });
            assert_eq!((k, value), (key("T.PROC"), sent));
            q.finish(&last, written(false));
            assert!(q.take_ready().is_none(), "{renewed}");
            assert!(q.is_idle(), "{renewed}");
        }
    }

    /// Boundary: of two puts of a link that have started the later takes its
    /// value first. The earlier would put an older value after it.
    #[test]
    fn a_put_taken_before_its_links_earlier_one_supersedes_that_one() {
        let q = LinkPutQueue::default();
        let earlier = q
            .stage(key("T.PROC"), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("a completion");
        let (_, first) = start(&q);
        put(&q, "T.A", 2);
        put(&q, "T.PROC", 3);
        let (_, value, _) = issue(&q).expect("the value");
        q.finish(&value, written(false));
        let (_, second) = start(&q);
        assert_eq!(value_of(&q, &second), EpicsValue::Long(3));
        let failed = resolved(earlier).unwrap_err();
        assert!(failed.contains("superseded"), "{failed}");
        assert_eq!(coalesced(&q, &key("T.PROC")), 1);
        assert!(q.take(first.number, true).is_none(), "given up");
        q.finish(&first, written(true));
        q.finish(&second, written(false));
        assert!(q.take_ready().is_none());
        assert!(q.is_idle());
    }

    /// Only the field `PROC` is asked for processing alone: a server with
    /// names of its own may keep a value at any other that has it in.
    #[test]
    fn a_put_is_a_forward_to_the_field_proc_alone() {
        for (name, forward) in [
            ("T.PROC", true),
            ("T.PROC$", true),
            ("T.PROC{}", true),
            ("T.PROC[1]", true),
            (r#"T.PROC$[0:2]{"dbnd":{"d":1.5}}"#, true),
            ("TANK.PROCESS_SP", false),
            ("X.PROC_TEMP", false),
            ("T.PROCX", false),
            ("T.PROC.A", false),
            ("A.B.PROC", false),
            ("T.proc", false),
            ("T.A", false),
            ("T.DESC", false),
            (r#"T.A{"dbnd":{"d":1.5},"PROC":1}"#, false),
            ("PROC", false),
            ("T:PROC", false),
            ("T:PROC.A", false),
        ] {
            let q = LinkPutQueue::default();
            for pass in [1, 2] {
                put(&q, name, pass);
                put(&q, "GO", pass);
            }
            let left = std::iter::from_fn(|| {
                let (key, turn, value) = issue_next(&q)?;
                q.finish(&turn, written(false));
                Some((key.channel.name.to_string(), value))
            });
            let left: Vec<_> = left.collect();
            let sent: &[(&str, i32)] = if forward {
                &[(name, 1), ("GO", 2), (name, 2)]
            } else {
                &[(name, 2), ("GO", 2)]
            };
            let sent: Vec<_> = (sent.iter())
                .map(|&(name, value)| (name.to_string(), EpicsValue::Long(value)))
                .collect();
            assert_eq!(left, sent);
        }
    }

    /// Boundary: a put that ends without its value leaves it to its link's
    /// later place.
    #[test]
    fn a_put_that_ends_without_its_value_leaves_it_to_the_later_place() {
        for renewed in [false, true] {
            let q = LinkPutQueue::default();
            put(&q, "T.PROC", 1);
            let (_, first) = start(&q);
            if renewed {
                put(&q, "T.PROC", 4);
            }
            put(&q, "T.A", 2);
            put(&q, "T.PROC", 3);
            q.finish(&first, written(true));
            for (name, sent) in [("T.A", 2), ("T.PROC", 3)] {
                let (k, turn, value) = issue(&q).expect(name);
                assert_eq!((k, value), (key(name), EpicsValue::Long(sent)));
                q.finish(&turn, written(false));
            }
            assert!(q.take_ready().is_none(), "{renewed}");
            assert!(q.is_idle(), "{renewed}");
        }
    }

    /// Boundary: of two puts of a link that wait for their circuit the later
    /// fails first. The earlier is still sent, and before one staged since.
    #[test]
    fn a_put_that_fails_before_its_links_earlier_one_leaves_that_one() {
        for renewed in [false, true] {
            let q = LinkPutQueue::default();
            let forward = |v| {
                q.stage(key("T.PROC"), EpicsValue::Long(v), PutWaiter::Notify)
                    .expect("a completion")
            };
            let earlier = forward(1);
            let (_, first) = start(&q);
            put(&q, "T.A", 2);
            let later = forward(3);
            let (_, value, _) = issue(&q).expect("the value");
            q.finish(&value, written(false));
            let (_, second) = start(&q);
            let since = renewed.then(|| forward(4));
            q.finish(&second, written(true));
            assert!(q.take_ready().is_none(), "behind the earlier");
            assert_eq!(value_of(&q, &first), EpicsValue::Long(1));
            q.finish(&first, written(false));
            resolved(earlier).unwrap();
            let failed = resolved(later).unwrap_err();
            assert_eq!(failed.contains("superseded"), renewed, "{failed}");
            if let Some(since) = since {
                let (_, turn, value) = issue(&q).expect("the one staged since");
                assert_eq!(value, EpicsValue::Long(4));
                q.finish(&turn, written(false));
                resolved(since).unwrap();
            }
            assert!(q.take_ready().is_none(), "{renewed}");
            assert!(q.is_idle(), "{renewed}");
        }
    }

    /// Boundary: a held link's turns, one or two, send nothing, and its last
    /// value goes out behind all, staged before the hold ends or after.
    #[test]
    fn a_held_link_sends_its_last_value_behind_every_other() {
        for (twice, early) in [(false, false), (false, true), (true, false), (true, true)] {
            let q = LinkPutQueue::default();
            put(&q, "T.PROC", 1);
            let (_, first, _) = issue(&q).expect("the first");
            let given_up = q
                .stage(key("T.PROC"), EpicsValue::Long(2), PutWaiter::Notify)
                .expect("a completion");
            if twice {
                put(&q, "T.A", 3);
                put(&q, "T.PROC", 4);
                let (k, turn, _) = issue_next(&q).expect("the value between");
                assert_eq!(k, key("T.A"));
                q.finish(&turn, written(false));
            }
            assert!(issue(&q).is_none(), "held");
            put(&q, "T.A", 5);
            if early {
                put(&q, "T.PROC", 6);
            }
            q.finish(&first, written(false));
            if !early {
                put(&q, "T.PROC", 6);
            }
            for (name, sent) in [("T.A", 5), ("T.PROC", 6)] {
                let (k, turn, value) = issue_next(&q).expect(name);
                assert_eq!((k, value), (key(name), EpicsValue::Long(sent)));
                q.finish(&turn, written(false));
            }
            assert!(q.take_ready().is_none(), "{twice}, {early}");
            assert!(q.is_idle(), "{twice}, {early}");
            assert!(resolved(given_up).unwrap_err().contains("superseded"));
            assert_eq!(coalesced(&q, &key("T.PROC")), if twice { 2 } else { 1 });
        }
    }

    /// Boundary: a link removed while it is held, with a value whose turn came
    /// meanwhile or is still to come.
    #[test]
    fn a_relink_drops_the_value_of_a_held_link() {
        for turn_came in [true, false] {
            let q = LinkPutQueue::default();
            let link = crate::server::record::OpenLatch::default();
            q.stage(key_on("A", &link), EpicsValue::Long(1), PutWaiter::None);
            let (_, first, _) = issue(&q).expect("the first");
            let mut done = q
                .stage(key_on("A", &link), EpicsValue::Long(2), PutWaiter::Notify)
                .expect("a completion");
            if turn_came {
                assert!(issue(&q).is_none(), "held");
            }
            link.remove();
            q.remove_link(None, "OUT");
            if !turn_came {
                assert!(done.try_recv().is_err(), "ahead of its turn");
                assert!(issue(&q).is_none(), "removed");
            }
            assert!(resolved(done).unwrap_err().contains("removed"));
            q.finish(&first, written(false));
            assert!(q.take_ready().is_none());
            assert!(q.is_idle());
        }
    }

    /// Boundary: a put callback staged on a link whose plain put is not issued
    /// yet goes out as that put, and its writer waits for its own completion.
    #[test]
    fn a_put_not_issued_yet_becomes_the_put_callback_staged_behind_it() {
        for (unsent, answer) in [(false, Ok(())), (true, Err("not issued".to_string()))] {
            let q = LinkPutQueue::default();
            put(&q, "A", 1);
            let (_, turn) = start(&q);
            let done = q
                .stage(key("A"), EpicsValue::Long(2), PutWaiter::Notify)
                .expect("a completion");
            let (value, op, _) = q.take(turn.number, true).expect("a value");
            assert_eq!(value.for_target(None), Some(EpicsValue::Long(2)));
            assert_eq!(op, LinkPutOp::Async);
            put(&q, "A", 3);
            let (_, next, _) = issue(&q).expect("a put callback holds nothing");
            q.finish(&turn, written(unsent));
            assert_eq!(resolved(done), answer);
            q.finish(&next, written(false));
            assert!(q.is_idle());
        }
    }

    /// Boundary: a put whose task ends short of its finish, cancelled or by a
    /// panic, before its turn, before its value is taken or after: the value
    /// fails once, the next put's turn comes, and the link puts again, a value
    /// staged meanwhile included.
    #[test]
    fn a_put_dropped_short_of_its_finish_fails_and_frees_its_link() {
        #[derive(Clone, Copy, PartialEq)]
        enum At {
            Waiting,
            Started,
            Taken,
        }
        for at in [At::Waiting, At::Started, At::Taken] {
            for (callback, behind) in [(false, false), (false, true), (true, false), (true, true)] {
                let q = Arc::new(LinkPutQueue::default());
                let waiter = match callback {
                    true => PutWaiter::Notify,
                    false => PutWaiter::None,
                };
                let done = q.stage(key("A"), EpicsValue::Long(1), waiter);
                put(&q, "B", 1);
                let [mut a, mut b] = {
                    let mut ready = q.ready_puts();
                    std::array::from_fn(|_| match ready.next().expect("ready") {
                        Taken::Put(put) => put,
                        Taken::Forward(_) => panic!("a forward"),
                    })
                };
                if at != At::Waiting {
                    a.start().expect("A's turn");
                }
                if at == At::Taken {
                    q.take(a.turn.number, true).expect("a value");
                }
                // One staged before the turn is the put's own value.
                let behind = behind && at != At::Waiting;
                if behind {
                    put(&q, "A", 2);
                }
                assert!(!reached(&b.turn));
                drop(a);
                if let Some(done) = done {
                    let answer = resolved(done).unwrap_err();
                    let superseded = behind && at == At::Started;
                    assert!(answer.contains(if superseded { "superseded" } else { "dropped" }));
                }
                assert!(reached(&b.turn));
                b.start().expect("B's turn");
                b.finish(written(false));
                if !behind {
                    assert!(q.is_idle());
                    put(&q, "A", 2);
                }
                let (_, a, value) = issue(&q).expect("A puts again");
                assert_eq!(value, EpicsValue::Long(2));
                q.finish(&a, written(false));
                assert!(q.is_idle());
            }
        }
    }

    /// Boundary: a link removed while its put is not issued yet: the value is
    /// never sent, whether the removal is told to the queue before the put
    /// would be issued or after.
    #[test]
    fn a_relink_drops_the_value_of_a_put_not_issued_yet() {
        for told in [true, false] {
            let q = LinkPutQueue::default();
            let link = crate::server::record::OpenLatch::default();
            q.stage(key_on("A", &link), EpicsValue::Long(1), PutWaiter::None);
            let (_, turn) = start(&q);
            let done = q
                .stage(key_on("A", &link), EpicsValue::Long(2), PutWaiter::Notify)
                .expect("a completion");
            link.remove();
            if told {
                q.remove_link(None, "OUT");
            }
            assert!(q.take(turn.number, true).is_none());
            q.finish(&turn, written(true));
            assert!(resolved(done).unwrap_err().contains("removed"));
            assert!(q.take_ready().is_none());
            assert!(q.is_idle());
        }
    }

    /// Boundary: a plain put the lset makes wait holds its own link, which
    /// keeps the latest value staged meanwhile, and no other.
    #[test]
    fn a_held_link_keeps_the_latest_value_until_its_put_is_taken() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        let (_, first, _) = issue(&q).expect("ready");
        for (v, displaced) in [(2, 0), (3, 1)] {
            put(&q, "A", v);
            assert_eq!(coalesced(&q, &key("A")), displaced);
            assert!(issue(&q).is_none(), "A is held");
        }
        put(&q, "B", 4);
        let (k, b, _) = issue(&q).expect("B is not");
        assert_eq!(k, key("B"));
        q.finish(&b, written(false));
        assert!(!q.is_idle());

        q.finish(&first, written(false));
        let (k, second, value) = issue(&q).expect("A's latest");
        assert_eq!((k, value), (key("A"), EpicsValue::Long(3)));
        assert_eq!(coalesced(&q, &key("A")), 1);
        q.finish(&second, written(false));
        assert!(q.is_idle());
    }

    /// Boundary: a value staged as its link's put is taken goes out with that
    /// put or as the next, and none after a newer one.
    #[test]
    fn a_value_staged_as_its_links_put_is_taken_is_sent() {
        const LAST: i32 = 20_000;
        let q = LinkPutQueue::default();
        let mut sent = Vec::new();
        std::thread::scope(|s| {
            let puts = s.spawn(|| (1..=LAST).for_each(|v| put(&q, "A", v)));
            loop {
                let all = puts.is_finished();
                match issue(&q) {
                    Some((_, turn, EpicsValue::Long(value))) => {
                        q.finish(&turn, written(false));
                        sent.push(value);
                    }
                    None if all => break,
                    _ => std::thread::yield_now(),
                }
            }
        });
        assert_eq!(sent.last(), Some(&LAST));
        assert!(sent.is_sorted_by(|one, next| one < next));
        assert_eq!(coalesced(&q, &key("A")), LAST as u64 - sent.len() as u64);
        assert!(q.is_idle());
    }

    fn reached(turn: &PutTurn) -> bool {
        std::pin::pin!(turn.reached())
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_ready()
    }

    /// Boundary: a turn comes when every earlier put is issued or given up,
    /// in whatever order their tasks run.
    #[test]
    fn a_turn_comes_behind_every_earlier_one() {
        let q = LinkPutQueue::default();
        for name in ["A", "B", "C", "D"] {
            put(&q, name, 1);
        }
        let [mut a, mut b, c, d] = std::array::from_fn(|_| q.take_ready().expect("ready").1);
        assert!(!reached(&d) && !reached(&c) && !reached(&b));
        drop(c);
        assert!(!reached(&d), "C given up leaves A and B ahead");
        assert!(reached(&a));
        a.pass();
        assert!(reached(&b) && !reached(&d));
        b.pass();
        assert!(reached(&d));
        a.pass();
        put(&q, "E", 1);
        let (_, late) = take_put(&q).expect("ready");
        assert!(!reached(&late), "a turn passes once");
        drop(d);
        assert!(reached(&late));
    }

    /// Boundary: puts through pvxs's links go in their own order, whatever
    /// `dbCaTask` waits for.
    #[test]
    fn a_pva_puts_turn_comes_beside_a_ca_puts() {
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        for name in ["P", "Q"] {
            q.stage(pva_key(name), EpicsValue::Long(1), PutWaiter::None);
        }
        put(&q, "B", 1);
        let [mut a, mut p, next_p, b] = std::array::from_fn(|_| q.take_ready().expect("ready").1);
        assert!(reached(&p) && !reached(&next_p) && !reached(&b));
        p.pass();
        assert!(reached(&next_p) && !reached(&b));
        a.pass();
        assert!(reached(&b));
    }

    type Log = Arc<std::sync::Mutex<Vec<String>>>;

    /// Logs its link's name, behind a `>`, at each forward.
    struct Forwards(&'static str, Log);

    impl super::super::LinkForward for Forwards {
        fn admission(&self) -> super::super::PutAdmission {
            super::super::PutAdmission::Connected
        }

        fn forward(&self) {
            self.1.lock().unwrap().push(format!(">{}", self.0));
        }
    }

    fn forward_slot(q: &LinkPutQueue, name: &'static str, log: &Log) -> ForwardSlot {
        let slot = ForwardSlot::default();
        slot.bind(q.put_target(name.as_bytes(), |_| None), || {
            Box::new(Forwards(name, log.clone()))
        });
        slot
    }

    fn pva_key(name: &str) -> LinkKey {
        LinkKey {
            channel: Channel::new("pva", name.as_bytes(), &latch(name)),
            ..key(name)
        }
    }

    /// `n` steps no two runs share, from `seed`.
    fn random(seed: u64) -> impl FnMut(usize) -> usize {
        let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
        move |below| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 33) as usize % below
        }
    }

    fn no_place_is_left(q: &LinkPutQueue) -> bool {
        let lines = q.lines.lock();
        lines.ca.0.is_empty()
            && lines.pva.0.is_empty()
            && lines.parked.0.is_empty()
            && lines.held_up.is_empty()
            && lines.later.is_empty()
    }

    type End = fn(&LinkPutQueue, &LinkKey, PutTurn);

    /// How a put with a place may leave it.
    const ENDS: [(&str, End); 5] = [
        ("issued", |q, key, mut turn| {
            q.start(key, &turn).expect("its turn");
            q.take(turn.number, true).expect("its value");
            q.finish(&turn, written(false));
            turn.pass();
        }),
        ("refused", |q, key, turn| {
            q.start(key, &turn).expect("its turn");
            q.take(turn.number, true).expect("its value");
            q.finish(&turn, written(true));
        }),
        ("never started", |_, _, turn| drop(turn)),
        ("lost with its connection", |q, key, turn| {
            let (value, chain) = (EpicsValue::Long(2), &mut ChainPuts::default());
            q.stage_in(
                key.clone(),
                value,
                PutWaiter::None,
                NonZeroU64::new(3),
                chain,
            );
            assert!(q.start(key, &turn).is_none());
        }),
        ("removed", |q, key, turn| {
            key.channel.link.remove();
            assert!(q.start(key, &turn).is_none());
        }),
    ];

    /// The targets of the links the tests of a chain's order name: `H` and
    /// `A` are records of one lock set, `V`, `W` and `X` are away, `B`, `C`
    /// and `D` are records with a set each.
    fn targets_on_two_sides(q: &LinkPutQueue) -> [PutTarget; 8] {
        let one = LockRecord::alone();
        ["H", "A", "V", "W", "X", "B", "C", "D"].map(|name| {
            let at = match name {
                "H" | "A" => TargetAt::Record(one.clone()),
                "V" | "W" | "X" => TargetAt::Away,
                _ => TargetAt::Record(LockRecord::alone()),
            };
            q.put_target(name.as_bytes(), |name| serves(name, at.clone()))
        })
    }

    fn serves(channel: &[u8], at: TargetAt) -> Option<Serves> {
        let name = before('.', channel).into();
        Some(Serves { name, at })
    }

    /// Puts of a chain, taken as they are staged: `ca` ones, and `pva` values
    /// or forwards.
    struct Stages<'a>(&'a LinkPutQueue, Log);

    impl Stages<'_> {
        fn ca(&self, name: &str, run: &mut ChainPuts) -> Option<PutTurn> {
            (self.0).stage_in(key(name), EpicsValue::Long(1), PutWaiter::None, None, run);
            self.0.take_ready().map(|(_, turn)| turn)
        }

        fn pva(&self, name: &'static str, forward: bool, run: &mut ChainPuts) -> PutTurn {
            if forward {
                self.0.forward_in(&forward_slot(self.0, name, &self.1), run);
            } else {
                let value = EpicsValue::Long(1);
                (self.0).stage_in(pva_key(name), value, PutWaiter::None, None, run);
            }
            self.0.take_ready().expect("a place of its own").1
        }
    }

    /// Boundary: a `pva` put behind one that waits for a `ca` put its own
    /// target does not see, by where the two lead and by whose the later is.
    #[test]
    fn a_pva_put_stays_behind_the_parked_ones_of_its_chain_on_its_side() {
        /// The chain of the later put, by what it was behind `ca` and behind
        /// the first `pva` one.
        type Whose = fn(&Stages, ChainPuts, ChainPuts) -> ChainPuts;
        const OWN: Whose = |_, _, run| run;
        const BRANCH_FROM_BEFORE_IT: Whose = |_, run, _| {
            let mut asked = ChainPuts::default();
            asked.join(&run);
            asked
        };
        const RUN_OF_TWO_THAT_ASKED: Whose = |stages, _, run| {
            let mut asked = OTHER(stages, ChainPuts::default(), run.clone());
            asked.join(&run);
            asked
        };
        const OWN_BEHIND_A_CA_PUT: Whose = |stages, _, mut run| {
            drop(stages.ca("C", &mut run).expect("ready"));
            run
        };
        const NEXT_PASS: Whose = |stages, _, _| {
            let mut run = ChainPuts::default();
            assert!(stages.ca("H", &mut run).is_none(), "one value a link");
            run
        };
        const OTHER: Whose = |stages, _, _| {
            let mut run = ChainPuts::default();
            drop(stages.ca("C", &mut run).expect("ready"));
            run
        };
        const BEHIND_NO_CA_PUT: Whose = |_, _, _| ChainPuts::default();
        for ([ca, first, second], whose, waits) in [
            (["H", "A", "B"], OWN, true),
            (["H", "A", "W"], OWN, false),
            (["V", "W", "B"], OWN, false),
            (["V", "W", "X"], OWN, true),
            (["H", "A", "B"], BRANCH_FROM_BEFORE_IT, true),
            (["H", "A", "B"], OWN_BEHIND_A_CA_PUT, true),
            (["H", "A", "B"], NEXT_PASS, true),
            (["H", "A", "B"], RUN_OF_TWO_THAT_ASKED, true),
            (["H", "A", "B"], OTHER, false),
            (["H", "A", "A"], OTHER, true),
            (["H", "A", "B"], BEHIND_NO_CA_PUT, false),
            (["H", "A", "A"], BEHIND_NO_CA_PUT, true),
        ] {
            for forwards in [[false; 2], [false, true], [true, false], [true; 2]] {
                if first == second && forwards[0] == forwards[1] && !forwards[0] {
                    continue;
                }
                let q = next_queue();
                let _targets = targets_on_two_sides(&q);
                let stages = Stages(&q, Log::default());
                let run = &mut ChainPuts::default();
                let mut ca = stages.ca(ca, run).expect("ready");
                let behind_ca = run.clone();
                let mut one = stages.pva(first, forwards[0], run);
                let mut later = whose(&stages, behind_ca, run.clone());
                let mut other = stages.pva(second, forwards[1], &mut later);
                let what = format!("{first} {second} {waits} {forwards:?}");
                assert!(!reached(&one), "{what}");
                assert_eq!(reached(&other), !waits, "{what}");
                if !waits {
                    other.pass();
                }
                ca.pass();
                assert!(reached(&one), "{what}");
                assert_eq!(reached(&other), !waits, "{what}");
                one.pass();
                assert!(reached(&other), "{what}");
                other.pass();
                assert!(no_place_is_left(&q), "{what}");
            }
        }
    }

    /// Boundary: two records that ask for each other's runs, each with a `ca`
    /// put that is slow: whichever ends first, in whatever way, all leaves.
    #[test]
    fn the_puts_of_records_that_ask_for_each_other_all_leave() {
        for (end, ends) in ENDS {
            for first_to_end in 0..2 {
                let q = next_queue();
                let _targets = targets_on_two_sides(&q);
                let records = Records::default();
                let put = |record: usize, key: LinkKey, v, run: &mut ChainPuts| {
                    let run = &mut Putting::new(run, Some(&records.0[record]));
                    let value = EpicsValue::Long(v);
                    q.stage_put(key, value, PutWaiter::None, None, run);
                };
                let mut runs: [ChainPuts; 2] = Default::default();
                let cas = ["H", "V"].map(key);
                for (record, ca) in cas.iter().enumerate() {
                    put(record, ca.clone(), 1, &mut runs[record]);
                }
                let mut cas = cas.map(|key| Some((key, q.take_ready().expect("ready").1)));
                let links = [["A", "W"], ["B", "X"]];
                for v in 1..=4 {
                    for (record, run) in runs.iter_mut().enumerate() {
                        for name in links[record] {
                            put(record, pva_key(name), v, run);
                        }
                    }
                    let [one, two] = runs.each_ref().map(|puts| records.asked_by(puts));
                    runs = [two, one];
                }
                let behind = runs.each_ref().map(|puts| records.behind(puts).1);
                assert_eq!(behind, [[0, 1], [0, 1]]);
                drop(runs);
                let mut turns: Vec<_> =
                    std::iter::from_fn(|| q.take_ready().map(|(_, turn)| turn)).collect();
                assert_eq!(turns.len(), 12);
                let parked = q.lines.lock().parked.0.len();
                assert_eq!(parked, 10, "{end}: `W` is away and `B` is not");
                for ca in [first_to_end, 1 - first_to_end] {
                    let (key, turn) = cas[ca].take().unwrap();
                    ends(&q, &key, turn);
                    if end == "lost with its connection" {
                        drop(q.take_ready());
                    }
                }
                while !turns.is_empty() {
                    let left = turns.len();
                    turns.retain_mut(|turn| {
                        let leaves = reached(turn);
                        if leaves {
                            turn.pass();
                        }
                        !leaves
                    });
                    assert!(turns.len() < left, "{end}: {left} wait for each other");
                }
                assert!(no_place_is_left(&q), "{end}");
                let left = [0, 1].map(|record| {
                    q.inner.lock().links.clear();
                    Run::is_open(&records.0[record].get().runs.0[0])
                });
                assert_eq!(left, [false; 2], "{end}");
            }
        }
    }

    /// Boundary: a chain with no `ca` put, whose first `pva` one stays behind
    /// a stranger's for its target.
    #[test]
    fn a_chain_that_waits_for_its_target_alone_leaves_in_its_order() {
        let q = next_queue();
        let _targets = targets_on_two_sides(&q);
        let stages = Stages(&q, Log::default());
        let stranger = &mut ChainPuts::default();
        let mut ca = stages.ca("H", stranger).expect("ready");
        let mut strangers = stages.pva("A", false, stranger);
        let run = &mut ChainPuts::default();
        let mut first = stages.pva("A", true, run);
        let second = stages.pva("B", false, run);
        assert!(!reached(&second));
        ca.pass();
        strangers.pass();
        first.pass();
        assert!(reached(&second));
    }

    /// Boundary: what stays behind a parked `pva` put of its chain leaves once
    /// that one is over, in whatever way, parked still or at its turn; several
    /// leave as they were staged.
    #[test]
    fn what_a_parked_pva_put_holds_up_leaves_with_its_end() {
        for (end, ends) in ENDS {
            for parked in [false, true] {
                let q = next_queue();
                let _targets = targets_on_two_sides(&q);
                let stages = Stages(&q, Log::default());
                let run = &mut ChainPuts::default();
                let mut ca = stages.ca("H", run).expect("ready");
                let first = stages.pva("A", false, run);
                let [mut second, third] = [("B", true), ("D", false)]
                    .map(|(name, forward)| stages.pva(name, forward, run));
                if !parked {
                    ca.pass();
                }
                assert!(!reached(&second) && !reached(&third), "{end}");
                if parked {
                    drop(first);
                } else {
                    ends(&q, &pva_key("A"), first);
                }
                assert!(reached(&second) && !reached(&third), "{end}");
                second.pass();
                assert!(reached(&third), "{end}");
                drop((ca, third));
                assert!(no_place_is_left(&q), "{end}");
            }
        }
    }

    /// Boundary: the parked put's target leaves the side of the one behind it.
    #[test]
    fn a_target_that_moves_lets_go_of_the_other_side() {
        let q = next_queue();
        let _targets = targets_on_two_sides(&q);
        let stages = Stages(&q, Log::default());
        let run = &mut ChainPuts::default();
        let _ca = stages.ca("H", run).expect("ready");
        let _first = stages.pva("A", false, run);
        let second = stages.pva("B", false, run);
        let is_away = |away: &'static [u8]| {
            q.targets_moved(|name| {
                let here = !away.contains(&name[0]);
                here.then(|| serves(name, TargetAt::Pv)).flatten()
            })
        };
        assert!(!reached(&second));
        is_away(b"HA");
        assert!(reached(&second));
    }

    /// Boundary: a link to a channel elsewhere comes before one to the PV here
    /// that has the first part of its name.
    #[test]
    fn a_pv_here_is_not_elsewhere_for_a_longer_name_that_is() {
        let q = next_queue();
        let [away, here, other] = [&b"PV.1"[..], b"PV", b"OTHER"].map(|name| {
            q.put_target(name, |name| match name {
                b"PV.1" => None,
                name => serves(name, TargetAt::Pv),
            })
        });
        assert!(here.may_see(&other));
        assert!(!away.may_see(&other));
    }

    /// Boundary: a name comes to lead to what another one names, with no put to
    /// it and with one that waits for its chain's alone.
    #[test]
    fn puts_to_one_record_by_two_names_leave_in_their_order() {
        for waits in [false, true] {
            let q = next_queue();
            let [of_h, of_a, of_t] = std::array::from_fn(|_| LockRecord::alone());
            let own = |name: &[u8]| {
                let of = match name {
                    b"A" => &of_a,
                    b"T" => &of_t,
                    _ => &of_h,
                };
                serves(name, TargetAt::Record(of.clone()))
            };
            let _targets = [b"H", b"B", b"A", b"T"].map(|name| q.put_target(name, own));
            let names_t = || q.targets_moved(|name| own(if name == b"A" { b"T" } else { name }));
            if !waits {
                names_t();
            }
            let stages = Stages(&q, Log::default());
            let run = &mut ChainPuts::default();
            let ca = stages.ca("H", run).expect("ready");
            let mut before = stages.pva("B", false, run);
            let mut first = stages.pva("A", false, run);
            if waits {
                names_t();
            }
            let second = stages.pva("T", false, &mut ChainPuts::default());
            assert!(!reached(&second), "{waits}");
            drop(ca);
            before.pass();
            assert!(!reached(&second), "{waits}");
            assert!(reached(&first), "{waits}");
            first.pass();
            assert!(reached(&second), "{waits}");
        }
    }

    /// Boundary: every pass of a chain, and of others through the same links,
    /// comes while the chain's `ca` put hangs.
    #[test]
    fn passes_behind_a_ca_put_that_hangs_leave_nothing_more() {
        let q = next_queue();
        let _targets = targets_on_two_sides(&q);
        let slot = forward_slot(&q, "D", &Log::default());
        let mut taken = Vec::new();
        let mut kept = Vec::new();
        for pass in 1..=200 {
            for head in ["H", "C", "V"] {
                let run = &mut ChainPuts::default();
                for key in [key(head), pva_key("A"), pva_key("B")] {
                    q.stage_in(key, EpicsValue::Long(pass), PutWaiter::None, None, run);
                }
                q.forward_in(&slot, run);
            }
            while let Some((next, turn)) = q.take_ready() {
                match next {
                    Ready::Put(key) if matches!(&*key.channel.name, b"C" | b"V") => drop(turn),
                    next => taken.push((next, turn)),
                }
            }
            let lines = q.lines.lock();
            let runs = |put: &Place| put.behind.runs.as_slice().len();
            let held_up = lines.held_up.values().map(Vec::len);
            kept.push([
                lines.parked.0.len(),
                lines.parked.0.iter().map(runs).sum(),
                held_up.sum(),
                lines.further.len(),
            ]);
        }
        assert_eq!(kept[10], kept[199]);
    }

    /// Boundary: one set in the other, either way, equal, apart, and none; all
    /// runs open, and one of each over.
    #[test]
    fn runs_join_to_those_of_both_that_are_open() {
        let sets: [&[usize]; 7] = [&[], &[2], &[7], &[2, 7], &[7, 2, 9], &[1, 4], &[4, 9]];
        for ours in sets {
            for theirs in sets {
                for over in [None, Some(2), Some(4), Some(7)] {
                    let records = Records::default();
                    let mut chains = [1, 2, 4, 7, 9].map(|record| Some(records.run_of(record, 0)));
                    let [ours, theirs] = [ours, theirs].map(|set| {
                        let mut all = ChainPuts::default();
                        for run in chains.iter().flatten() {
                            if set.iter().any(|record| records.behind(run).1 == [*record]) {
                                all.join(run);
                            }
                        }
                        all
                    });
                    let mut both = [&ours, &theirs].map(|puts| records.behind(puts).1).concat();
                    both.sort_unstable();
                    both.dedup();
                    let of_one = ours.key == theirs.key || !ours.any() || !theirs.any();
                    if let Some(over) = over {
                        chains.iter_mut().for_each(|chain| {
                            chain.take_if(|run| records.behind(run).1 == [over]);
                        });
                        both.retain(|record| of_one || *record != over);
                    }
                    let mut joined = ours.clone();
                    joined.join(&theirs);
                    let what = format!("{ours:?} {theirs:?} {over:?}");
                    assert_eq!(records.behind(&joined).1, both, "{what}");
                    for run in chains.iter().flatten() {
                        let one = records.behind(run).1[0];
                        assert_eq!(joined.follows(run), both.contains(&one), "{what}");
                    }
                }
            }
        }
    }

    /// Boundary: the first left, the same again, an earlier one, another run's
    /// before and after, and none.
    #[test]
    fn a_record_keeps_the_puts_of_every_run_left_with_it() {
        let none = (0, vec![]);
        for order in [[0, 1, 2], [2, 1, 0], [1, 2, 0]] {
            for active in [false, true] {
                let records = Records::default();
                let left = [(3, 5), (3, 0), (8, 2)].map(|(run, last)| records.run_of(run, last));
                let behind = |puts: ChainPuts| records.behind(&puts);
                let kept = KeptPuts::default();
                let once = OnceRequest::default();
                let of_cycle = LeftPuts::default();
                let of_next = LeftPuts::default();
                for (nth, at) in order.into_iter().enumerate() {
                    let puts = &left[at];
                    kept.add(puts);
                    assert_eq!(once.ask(puts.clone()), nth == 0);
                    of_cycle.leave(puts, active);
                    of_next.leave_next(puts);
                }
                let all = (5, vec![3, 8]);
                kept.add(&ChainPuts::default());
                let taken = [kept.puts(), kept.take(), kept.puts()].map(behind);
                assert_eq!(taken, [all.clone(), all.clone(), none.clone()]);
                let taken = [once.take(), once.take()].map(behind);
                assert_eq!(taken, [all.clone(), none.clone()]);
                assert!(of_cycle.any() && of_next.any());
                assert_eq!(behind(of_cycle.take_next()), none);
                of_next.begin_cycle(|| false);
                let taken = [of_cycle.take(), of_next.take()].map(behind);
                assert_eq!(taken, [all.clone(), all.clone()]);
                assert!(!of_cycle.any() && !of_next.any());
                of_cycle.leave(&left[0], active);
                of_cycle.begin_cycle(|| false);
                assert_eq!(behind(of_cycle.take()), none);
                of_cycle.leave(&left[0], active);
                of_cycle.leave_next(&left[2]);
                assert_eq!(behind(of_cycle.take()), all);
            }
        }
    }

    /// Boundary: the record of an open run is deleted, and the run ends.
    #[test]
    fn a_run_is_open_without_its_record() {
        let record = OwnRun::default();
        let run = ChainPuts::new(0, Some(record.get().clone()), None);
        let kept = KeptPuts::default();
        kept.add(&run);
        drop(record);
        assert!(kept.puts().follows(&run));
        drop(run);
        assert!(!kept.puts().any());
    }

    /// A record's next run is its last one again, which a reader may be taking
    /// out as over.
    #[test]
    fn a_run_is_kept_that_opens_again_as_it_is_read() {
        const ROUNDS: usize = 20_000;
        let record = OwnRun::default();
        let kept = KeptPuts::default();
        let [begun, read] = [0, 0].map(AtomicUsize::new);
        let reaches = |count: &AtomicUsize, round| {
            while count.load(Ordering::Acquire) < round {
                std::thread::yield_now();
            }
        };
        std::thread::scope(|threads| {
            threads.spawn(|| {
                for round in 1..=ROUNDS {
                    reaches(&begun, round);
                    kept.puts();
                    read.store(round, Ordering::Release);
                }
            });
            let lost = (1..=ROUNDS).filter(|round| {
                begun.store(*round, Ordering::Release);
                (0..round % 64).for_each(|_| std::hint::spin_loop());
                let run = ChainPuts::new(0, Some(record.get().clone()), None);
                kept.add(&run);
                reaches(&read, *round);
                !kept.puts().any()
            });
            assert_eq!(lost.count(), 0);
        });
    }

    /// Boundary: a run's first put and one of another record after it, of a run
    /// on its own and of one that another asked for.
    #[test]
    fn a_run_goes_by_the_record_that_puts_first() {
        let records = Records::default();
        let asker = records.run_of(9, 4);
        for (first, second) in [(1, 2), (2, 1)] {
            for asked_by in [None, Some(&asker)] {
                let mut run =
                    asked_by.map_or_else(ChainPuts::default, |puts| records.asked_by(puts));
                for record in [first, second] {
                    records.puts(record, &mut run);
                    let all = [first, 9];
                    let all = &all[..if asked_by.is_some() { 2 } else { 1 }];
                    assert_eq!(records.behind(&run).1, all);
                    assert!(run.follows(&records.run_of(first, 0)));
                    assert!(!run.follows(&records.run_of(second, 0)));
                }
            }
        }
    }

    /// Boundary: the puts of a cycle left by a run that has put, by one that has
    /// only stayed behind another, and by one of each, with the record active
    /// and without; the next cycle is a run of its own.
    #[test]
    fn a_cycle_goes_on_as_the_runs_that_left_it_active() {
        let records = Records::default();
        let [put, asker, third] = [1, 2, 3].map(|record| records.run_of(record, 0));
        let only_behind = records.asked_by(&asker);
        for (leave, goes_on_as) in [
            (&[(&put, true)][..], &[1][..]),
            (&[(&put, true), (&put, true)], &[1]),
            (&[(&put, true), (&third, true)], &[1, 3]),
            (&[(&only_behind, true)], &[2, 5]),
            (&[(&put, true), (&only_behind, true)], &[1, 2]),
            (&[(&only_behind, true), (&put, true)], &[1, 2]),
            (&[(&only_behind, false), (&put, true)], &[1, 2]),
            (&[(&put, true), (&only_behind, false)], &[1, 2, 5]),
            (&[(&put, false)], &[1, 5]),
            (&[(&put, false), (&only_behind, false)], &[1, 2, 5]),
        ] {
            let left = LeftPuts::default();
            for (puts, active) in leave {
                left.leave(puts, *active);
            }
            let mut run = ChainPuts::default();
            run.go_on_with(left.take());
            records.puts(5, &mut run);
            assert_eq!(records.behind(&run).1, goes_on_as);
            for (puts, _) in leave.iter().filter(|(puts, _)| puts.own.is_some()) {
                assert_eq!(puts.follows(&run), !goes_on_as.contains(&5));
            }
            left.leave_next(&put);
            let mut next = ChainPuts::default();
            next.go_on_with(left.take());
            records.puts(5, &mut next);
            assert_eq!(records.behind(&next).1, [1, 5]);
        }
        let mut other = records.asked_by(&third);
        other.go_on_with(put.clone());
        records.puts(5, &mut other);
        assert_eq!(records.behind(&other).1, [1, 3, 5]);
    }

    /// Boundary: what a chain puts through a `pva` link waits for the `ca`
    /// puts the chain staged before it, however those end, and for no other
    /// chain's.
    #[test]
    fn a_pva_put_waits_for_the_ca_puts_of_its_chain() {
        for (end, ends) in ENDS {
            for forward in [false, true] {
                let q = next_queue();
                let slot = forward_slot(&q, "F", &Log::default());
                let link = crate::server::record::OpenLatch::default();
                let (mut mine, mut other) = Default::default();
                let pva = |name: &str, chain: &mut ChainPuts| {
                    if forward && name == "P" {
                        return q.forward_in(&slot, chain);
                    }
                    q.stage_in(
                        pva_key(name),
                        EpicsValue::Long(1),
                        PutWaiter::None,
                        None,
                        chain,
                    );
                };
                let ca = |key, chain: &mut ChainPuts| {
                    q.stage_in(key, EpicsValue::Long(1), PutWaiter::None, None, chain);
                };
                pva("Q", &mut mine);
                ca(key_on("A", &link), &mut mine);
                pva("P", &mut mine);
                pva("R", &mut other);
                ca(key("B"), &mut other);
                pva("S", &mut other);
                let [mut first, a, mut p, mut r, b, s] =
                    std::array::from_fn(|_| q.take_ready().expect("ready").1);
                assert!(reached(&first), "{end}: before the ca put");
                first.pass();
                assert!(reached(&r), "{end}: another chain's");
                r.pass();
                assert!(!reached(&p) && !reached(&s), "{end}");
                ends(&q, &key_on("A", &link), a);
                assert!(reached(&p) && !reached(&s), "{end}");
                p.pass();
                assert!(!reached(&s), "{end}");
                drop(b);
                assert!(reached(&s), "{end}");
                drop(s);
                assert!(no_place_is_left(&q), "{end}");
            }
        }
    }

    /// Boundary: two puts of one `pva` link leave in their order when only
    /// the first has a `ca` put to wait for, and when only the second has,
    /// which then replaces the first at no place ahead of that `ca` put.
    #[test]
    fn the_puts_of_a_pva_link_keep_their_order_behind_a_ca_put() {
        for first_waits in [true, false] {
            let q = next_queue();
            let (mut run, mut none) = Default::default();
            let pva = |v, chain: &mut ChainPuts| {
                q.stage_in(
                    pva_key("P"),
                    EpicsValue::Long(v),
                    PutWaiter::None,
                    None,
                    chain,
                );
            };
            q.stage_in(
                key("A"),
                EpicsValue::Long(1),
                PutWaiter::None,
                None,
                &mut run,
            );
            pva(1, if first_waits { &mut run } else { &mut none });
            pva(2, if first_waits { &mut none } else { &mut run });
            let (_, a) = take_put(&q).expect("ready");
            let mut sent = Vec::new();
            let mut send = |turn: PutTurn| {
                assert!(reached(&turn));
                q.start(&pva_key("P"), &turn).expect("its turn");
                let (value, ..) = q.take(turn.number, true).expect("its value");
                sent.push(value.for_target(None).unwrap());
                q.finish(&turn, written(false));
            };
            let (_, p) = take_put(&q).expect("ready");
            if first_waits {
                assert!(!reached(&p));
            } else {
                send(p);
                let (_, second) = take_put(&q).expect("ready");
                assert!(!reached(&second));
                drop(a);
                send(second);
                assert_eq!(sent, [1, 2].map(EpicsValue::Long));
                assert!(q.take_ready().is_none());
                continue;
            }
            drop(a);
            send(p);
            assert_eq!(sent, [EpicsValue::Long(2)]);
            assert!(q.take_ready().is_none());
        }
    }

    /// Boundary: a `pva` link whose first value is not issued has two more
    /// places, and as many for its forwards, however many runs there are.
    #[test]
    fn a_pva_link_has_three_places_in_a_line_that_stands() {
        let q = LinkPutQueue::default();
        let log = Log::default();
        let slot = forward_slot(&q, "F", &log);
        let stage = |key, v, run: &mut ChainPuts| {
            q.stage_in(key, EpicsValue::Long(v), PutWaiter::None, None, run);
        };
        stage(pva_key("Q"), 1, &mut ChainPuts::default());
        let (first, stands) = take_put(&q).expect("ready");
        let mut taken = Vec::new();
        for round in 1..=101 {
            let run = &mut ChainPuts::default();
            stage(key("A"), round, run);
            stage(pva_key("P"), round, run);
            q.forward_in(&slot, run);
            // Every second round leaves its puts on the list.
            for (next, turn) in std::iter::from_fn(|| q.take_ready()).take(6 * (round % 2) as usize)
            {
                match next {
                    Ready::Put(key) if key.channel.scheme == "ca" => {
                        q.start(&key, &turn).expect("its turn");
                        q.take(turn.number, true).expect("its value");
                        q.finish(&turn, written(false));
                    }
                    next => taken.push((next, turn)),
                }
            }
        }
        let places = {
            let lines = q.lines.lock();
            lines.pva.0.len() + lines.parked.0.len()
        };
        assert_eq!(places, 1 + 6);
        q.start(&first, &stands).expect("its turn");
        q.take(stands.number, true).expect("its value");
        q.finish(&stands, written(false));
        drop(stands);
        for (next, turn) in taken {
            assert!(reached(&turn));
            match next {
                Ready::Put(key) => {
                    if q.start(&key, &turn).is_none() {
                        continue;
                    }
                    let (value, ..) = q.take(turn.number, true).expect("its value");
                    let Some(EpicsValue::Long(v)) = value.for_target(None) else {
                        panic!("not the value staged");
                    };
                    log.lock().unwrap().push(v.to_string());
                    q.finish(&turn, written(false));
                }
                Ready::Forward(slot) => {
                    if q.start_forward(&slot, &turn) {
                        slot.forward();
                    }
                    q.finish_forward(&slot, &turn);
                }
            }
        }
        assert_eq!(*log.lock().unwrap(), ["1", ">F", "100", ">F", "101", ">F"]);
        assert!(q.is_idle() && no_place_is_left(&q));
    }

    /// Boundary: a third value of a `pva` link, with other records' forwards
    /// ahead of the second and behind it, wherever these are by then.
    #[test]
    fn a_third_value_leaves_ahead_of_a_forward_behind_the_second() {
        for (taken, passed, order) in [
            (false, 0, [">U", "A", "1", "B", "C", "3", ">T"]),
            (true, 0, [">U", "A", "1", "B", "C", "3", ">T"]),
            (true, 1, ["A", "1", ">U", "B", "C", "3", ">T"]),
            (true, 2, ["A", "B", "1", ">U", "C", "3", ">T"]),
        ] {
            let q = next_queue();
            let log = Log::default();
            let say = |what: String| log.lock().unwrap().push(what);
            let slots = ["T", "U"].map(|name| forward_slot(&q, name, &log));
            let value = pva_key("T.A");
            let run = |ca, v| {
                let run = &mut ChainPuts::default();
                for key in [key(ca), value.clone()] {
                    q.stage_in(key, EpicsValue::Long(v), PutWaiter::None, None, run);
                }
            };
            run("A", 1);
            run("B", 2);
            for slot in &slots {
                q.forward_in(slot, &mut ChainPuts::default());
            }
            let (mut ca, mut pva) = (VecDeque::new(), Vec::new());
            let take = |ca: &mut VecDeque<_>, pva: &mut Vec<_>| {
                while let Some((next, turn)) = q.take_ready() {
                    match next {
                        Ready::Put(key) if key.channel.scheme == "ca" => ca.push_back((key, turn)),
                        next => pva.push((next, turn)),
                    }
                }
            };
            if taken {
                take(&mut ca, &mut pva);
            }
            let pass = |ca: &mut VecDeque<(LinkKey, PutTurn)>| {
                let (key, turn) = ca.pop_front().expect("a ca put");
                assert!(reached(&turn));
                q.start(&key, &turn).expect("its turn");
                q.take(turn.number, true).expect("its value");
                q.finish(&turn, written(false));
                say(String::from_utf8_lossy(key.channel.name.as_ref()).into_owned());
            };
            for _ in 0..passed {
                pass(&mut ca);
            }
            run("C", 3);
            take(&mut ca, &mut pva);
            loop {
                while let Some(at) = pva.iter().position(|(_, turn)| reached(turn)) {
                    let (next, turn) = pva.remove(at);
                    match next {
                        Ready::Put(key) => {
                            q.start(&key, &turn).expect("its turn");
                            let (value, ..) = q.take(turn.number, true).expect("its value");
                            let Some(EpicsValue::Long(v)) = value.for_target(None) else {
                                panic!("not the value staged");
                            };
                            say(v.to_string());
                            q.finish(&turn, written(false));
                        }
                        Ready::Forward(slot) => {
                            assert!(q.start_forward(&slot, &turn));
                            slot.forward();
                            q.finish_forward(&slot, &turn);
                        }
                    }
                }
                if ca.is_empty() {
                    break;
                }
                pass(&mut ca);
            }
            assert_eq!(*log.lock().unwrap(), order, "{taken} {passed}");
            assert!(pva.is_empty() && q.is_idle() && no_place_is_left(&q));
        }
    }

    /// Boundary: a third value makes the second's place wait for a `ca` put
    /// that is on the list still.
    #[test]
    fn a_put_waits_for_a_ca_put_not_taken_yet() {
        let q = next_queue();
        let run = |ca, v| {
            let run = &mut ChainPuts::default();
            for key in [key(ca), pva_key("T.A")] {
                q.stage_in(key, EpicsValue::Long(v), PutWaiter::None, None, run);
            }
        };
        run("A", 1);
        run("B", 2);
        let [mut a, mut first, mut b, third] =
            std::array::from_fn(|_| q.take_ready().expect("ready").1);
        a.pass();
        run("C", 3);
        b.pass();
        first.pass();
        assert!(!reached(&third));
        let (_, c) = q.take_ready().expect("ready");
        assert!(!reached(&third));
        drop(c);
        assert!(reached(&third));
        drop(third);
        assert!(no_place_is_left(&q));
    }

    /// Boundary: a `pva` put behind one `ca` put its target may see and one it
    /// may not, by where the three names lead, as staged and as one of them
    /// leads elsewhere while the put waits.
    #[test]
    fn a_pva_put_waits_for_what_its_target_may_see() {
        for (names, a_holds, b_holds) in [
            (&b""[..], true, true),
            (b"A", false, true),
            (b"B", true, false),
            (b"P", false, false),
            (b"AP", true, false),
            (b"BP", false, true),
            (b"AB", false, false),
            (b"ABP", true, true),
        ] {
            for (before, held) in [
                (names, a_holds || b_holds),
                (b"", true),
                (b"P", false),
                (b"ABP", true),
            ] {
                let q = next_queue();
                for name in [b"A", b"B", b"P"] {
                    q.put_target(name, |_| None);
                }
                let here = |names: &[u8]| {
                    q.targets_moved(|name| {
                        let here = names.contains(&name[0]);
                        here.then(|| serves(name, TargetAt::Pv)).flatten()
                    })
                };
                let run = &mut ChainPuts::default();
                for key in [key("A"), key("B"), pva_key("P")] {
                    q.stage_in(key, EpicsValue::Long(1), PutWaiter::None, None, run);
                }
                here(before);
                let [mut a, b, p] = std::array::from_fn(|_| q.take_ready().expect("ready").1);
                here(names);
                let held_by = |holds| held && holds;
                assert_eq!(
                    !reached(&p),
                    held_by(a_holds || b_holds),
                    "{before:?} {names:?}"
                );
                a.pass();
                assert_eq!(!reached(&p), held_by(b_holds), "{before:?} {names:?}");
                drop(b);
                assert!(reached(&p), "{before:?} {names:?}");
                drop(p);
                assert!(no_place_is_left(&q));
            }
        }
    }

    /// Boundary: a chain runs again before the first of its two `ca` puts is
    /// issued, always: what its `pva` links put goes out in every second round.
    #[test]
    fn a_chain_that_overruns_its_ca_puts_holds_no_pva_put_back_for_good() {
        let q = next_queue();
        let slot = forward_slot(&q, "T", &Log::default());
        let (mut ca, mut pva) = (VecDeque::new(), Vec::new());
        let mut left = [0; 3];
        for round in 1..=100 {
            for _ in 0..3 {
                let run = &mut ChainPuts::default();
                for key in [key("A"), key("B"), pva_key("T.A"), pva_key("U")] {
                    let value = EpicsValue::Long(round);
                    q.stage_in(key, value, PutWaiter::None, None, run);
                }
                q.forward_in(&slot, run);
                while let Some((next, turn)) = q.take_ready() {
                    match next {
                        Ready::Put(key) if key.channel.scheme == "ca" => ca.push_back((key, turn)),
                        next => pva.push((next, turn)),
                    }
                }
                let (key, turn) = ca.pop_front().expect("a ca put");
                assert!(reached(&turn));
                q.start(&key, &turn).expect("its turn");
                q.take(turn.number, true).expect("its value");
                q.finish(&turn, written(false));
                drop(turn);
                while let Some(at) = pva.iter().position(|(_, turn)| reached(turn)) {
                    let (next, turn) = pva.remove(at);
                    match next {
                        Ready::Put(key) => {
                            q.start(&key, &turn).expect("its turn");
                            q.take(turn.number, true).expect("its value");
                            q.finish(&turn, written(false));
                            left[usize::from(key.channel.name.as_ref() == b"U")] += 1;
                        }
                        Ready::Forward(slot) => {
                            left[2] += i32::from(q.start_forward(&slot, &turn));
                            q.finish_forward(&slot, &turn);
                        }
                    }
                }
            }
        }
        assert!(left.iter().all(|&left| left >= 50), "{left:?}");
    }

    /// Boundary: a third value with another chain's put ahead of its link's
    /// first, which stays behind as late a `ca` put as the second and waits
    /// for it, or no more.
    #[test]
    fn a_third_value_holds_up_no_put_ahead_of_its_first() {
        for waits in [false, true] {
            let q = next_queue();
            let stage = |key, v, run: &mut ChainPuts| {
                q.stage_in(key, EpicsValue::Long(v), PutWaiter::None, None, run);
            };
            let run = &mut ChainPuts::default();
            stage(key("A"), 1, run);
            stage(pva_key("X"), 1, run);
            stage(pva_key("T.A"), 1, &mut ChainPuts::default());
            stage(pva_key("T.A"), 2, run);
            let [mut a, mut other, mut first, third] =
                std::array::from_fn(|_| q.take_ready().expect("ready").1);
            if !waits {
                a.pass();
            }
            stage(key("B"), 1, run);
            stage(pva_key("T.A"), 3, run);
            a.pass();
            assert!(reached(&other), "{waits}");
            other.pass();
            assert!(reached(&first));
            first.pass();
            assert!(!reached(&third));
            drop(q.take_ready().expect("ready"));
            assert!(reached(&third));
            drop(third);
            assert!(no_place_is_left(&q));
        }
    }

    /// Boundary: a third value comes as the turn of a put has, which stays
    /// behind as late a `ca` put as the second and is ahead of the link's
    /// first: its target may see none of those that one waits for.
    #[test]
    fn a_third_value_takes_no_turn_away() {
        let q = next_queue();
        for name in [b"A", b"B", b"C", b"T", b"U"] {
            q.put_target(name, |name| match name {
                b"C" | b"U" => serves(name, TargetAt::Pv),
                _ => None,
            });
        }
        let run = |keys: &[LinkKey]| {
            let run = &mut ChainPuts::default();
            for key in keys {
                q.stage_in(key.clone(), EpicsValue::Long(1), PutWaiter::None, None, run);
            }
        };
        let value = pva_key("T.A");
        run(&[key("A"), value.clone()]);
        run(&[key("B"), value.clone(), pva_key("U")]);
        let [_a, _first, _b, _second, its] =
            std::array::from_fn(|_| q.take_ready().expect("ready").1);
        assert!(reached(&its));
        run(&[key("C"), value]);
        assert!(reached(&its));
    }

    /// Boundary: the turn of a `pva` link's second value comes while the link
    /// is held, and a third comes behind a `ca` put.
    #[test]
    fn a_held_links_value_leaves_behind_the_ca_puts_of_its_own_run() {
        let q = next_queue();
        q.stage(pva_key("T.A"), EpicsValue::Long(1), PutWaiter::None);
        let (_, first, _) = issue(&q).expect("the first");
        q.stage(pva_key("T.A"), EpicsValue::Long(2), PutWaiter::None);
        assert!(issue(&q).is_none(), "held");
        let run = &mut ChainPuts::default();
        for key in [key("A"), pva_key("T.A")] {
            q.stage_in(key, EpicsValue::Long(3), PutWaiter::None, None, run);
        }
        let (_, mut a) = q.take_ready().expect("ready");
        q.finish(&first, written(false));
        drop(first);
        let (_, last) = q.take_ready().expect("ready");
        assert!(!reached(&last));
        a.pass();
        assert!(reached(&last));
    }

    /// Boundary: the value a held `pva` link keeps is of one run, the one that
    /// replaces it of another.
    #[test]
    fn a_held_links_value_is_also_a_put_of_the_run_whose_value_it_replaced() {
        let q = next_queue();
        let records = Records::default();
        let [run, other] = &mut [0, 1].map(|record| records.run_of(record, 0));
        let put = |key, run: &mut ChainPuts| {
            q.stage_in(key, EpicsValue::Long(2), PutWaiter::None, None, run);
        };
        q.stage(pva_key("T.A"), EpicsValue::Long(1), PutWaiter::None);
        let (_, first, _) = issue(&q).expect("the first");
        put(pva_key("T.A"), run);
        assert!(issue(&q).is_none(), "held");
        put(key("A"), other);
        put(pva_key("T.A"), other);
        let (_, mut a) = q.take_ready().expect("ready");
        q.finish(&first, written(false));
        drop(first);
        let (_, mut last) = q.take_ready().expect("ready");
        put(pva_key("U.B"), run);
        let (_, next) = q.take_ready().expect("ready");
        assert!(!reached(&last) && !reached(&next));
        a.pass();
        assert!(reached(&last) && !reached(&next));
        last.pass();
        assert!(reached(&next));
    }

    /// Boundary: a value replaces one of another run that stays behind the same
    /// runs, both among them.
    #[test]
    fn a_links_value_is_a_put_of_both_runs_that_stay_behind_the_same() {
        let q = next_queue();
        let records = Records::default();
        let put = |key, run: &mut ChainPuts| {
            q.stage_in(key, EpicsValue::Long(1), PutWaiter::None, None, run);
        };
        let [mut first, second] = [1, 2].map(|record| records.run_of(record, 0));
        put(key("A"), &mut first);
        let asked = OnceRequest::default();
        for run in [&first, &second] {
            asked.ask(run.clone());
        }
        let asked = asked.take();
        for record in [1, 2] {
            let mut run = asked.clone();
            records.puts(record, &mut run);
            assert_eq!(run.key, asked.key);
            put(pva_key("T.A"), &mut run);
        }
        put(pva_key("U.B"), &mut second.clone());
        let (_, mut a) = q.take_ready().expect("ready");
        let (_, last) = q.take_ready().expect("ready");
        let (_, next) = q.take_ready().expect("ready");
        assert!(!reached(&last) && !reached(&next));
        a.pass();
        assert!(reached(&last) && !reached(&next));
        drop(last);
        assert!(reached(&next));
    }

    /// Three records' runs over two `ca` and two `pva` links each, by random
    /// steps, against what each put has to find sent. The records' `pva` links
    /// share their targets, and a run may be asked for by another.
    #[test]
    fn a_pva_put_finds_the_ca_puts_of_its_run_sent() {
        const RECORDS: usize = 3;
        const LINKS: usize = 2;
        const CA_LINKS: usize = RECORDS * LINKS;
        const FORWARDS: usize = 2 * CA_LINKS;
        /// What `ca` and `pva` links were given or sent, by link, and the
        /// place of each record's forward.
        type Counts = [i32; FORWARDS + RECORDS];
        struct Due {
            turn: PutTurn,
            link: Option<usize>,
            slot: usize,
        }
        for seed in 0..4000 {
            let mut random = random(seed);
            let q = next_queue();
            let log = Log::default();
            let slots = ["0.F", "1.F", "2.F"].map(|name| forward_slot(&q, name, &log));
            let keys: [_; 2 * CA_LINKS] = std::array::from_fn(|i| {
                let name = i.to_string();
                if i < CA_LINKS {
                    key(&name)
                } else {
                    pva_key(&format!("{}.{i}", i % RECORDS))
                }
            });
            for key in &keys {
                q.inner.lock().target_of(&key.channel);
            }
            let mut last_to = [0; RECORDS];
            let (mut given, mut sent): (Counts, Counts) = Default::default();
            let mut runs: [ChainPuts; RECORDS] = Default::default();
            // By record, what its run gave its links; by put, what it is to
            // find sent.
            let mut run_gave: [Counts; RECORDS] = Default::default();
            let mut owed: HashMap<(usize, i32), Counts> = HashMap::new();
            let mut forwards_owed: Vec<(u64, Counts)> = Vec::new();
            let mut taken: Vec<Due> = Vec::new();
            let mut steps = 0;
            // What a put may not see any more, or for a time, it need not find.
            let forget = |owed: &mut Counts, record: usize| {
                let inner = &mut *q.inner.lock();
                let target = inner.target_of(&keys[CA_LINKS + record].channel);
                for (link, owed) in owed.iter_mut().enumerate() {
                    let to = if link < FORWARDS {
                        link
                    } else {
                        link - CA_LINKS
                    };
                    let to = inner.target_of(&keys[to].channel);
                    let finds = if link < CA_LINKS {
                        to.may_see(target)
                    } else {
                        to.beside(target)
                    };
                    if !finds {
                        *owed = 0;
                    }
                }
            };
            let owes = |gave: &Counts, record: usize| {
                let mut counts = *gave;
                forget(&mut counts, record);
                counts
            };
            let places = |link: usize| {
                let inner = q.inner.lock();
                let first = inner.links.get(&keys[link]);
                std::iter::successors(first, |put| put.older.as_deref())
                    .map(|put| put.place)
                    .collect::<Vec<_>>()
            };
            loop {
                steps += 1;
                let step = if steps < 60 {
                    random(10)
                } else {
                    6 + random(3)
                };
                let record = random(RECORDS);
                let link = record * LINKS + random(LINKS);
                match step {
                    0 => {
                        runs[record] = ChainPuts::default();
                        run_gave[record] = Counts::default();
                    }
                    9 => {
                        let asks = random(RECORDS);
                        let asked_by = runs[asks].clone();
                        runs[record].join(&asked_by);
                        for link in 0..run_gave[asks].len() {
                            let gave = run_gave[asks][link];
                            run_gave[record][link] = run_gave[record][link].max(gave);
                        }
                    }
                    1..=4 => {
                        let link = if step < 3 { link } else { CA_LINKS + link };
                        given[link] += 1;
                        let before = places(link);
                        let value = EpicsValue::Long(given[link]);
                        q.stage_in(
                            keys[link].clone(),
                            value,
                            PutWaiter::None,
                            None,
                            &mut runs[record],
                        );
                        let gave = &mut run_gave[record];
                        if link >= CA_LINKS {
                            // The third has the second's place now.
                            if before.len() == 3 && places(link)[0] != before[0] {
                                let third = owed.get_mut(&(link, given[link] - 1));
                                third.unwrap()[CA_LINKS..].fill(0);
                            }
                            let mut owes = owes(gave, link % RECORDS);
                            owes[link] = 0;
                            owed.insert((link, given[link]), owes);
                        }
                        gave[link] = given[link];
                    }
                    5 => {
                        let last = |q: &LinkPutQueue| {
                            let _inner = q.inner.lock();
                            let link = slots[record].forwards().unwrap();
                            let [first, second] = &link.older;
                            [&link.last, first, second].map(|at| at.load(Ordering::Relaxed))
                        };
                        let before = last(&q);
                        q.forward_in(&slots[record], &mut runs[record]);
                        let place = last(&q)[0];
                        // What a third given up for this owed, this owes.
                        let [third, first, second] = before;
                        for (owing, _) in &mut forwards_owed {
                            if *owing == third && first != 0 && second != 0 {
                                *owing = place;
                            }
                        }
                        let link = FORWARDS + record;
                        if first != 0 && second != 0 {
                            let to_third = |owed: &&mut Counts| owed[link] == third as i32;
                            let of_values = owed.values_mut();
                            let of_forwards = forwards_owed.iter_mut().map(|(_, owed)| owed);
                            let of_runs = run_gave.iter_mut();
                            of_values
                                .chain(of_forwards)
                                .chain(of_runs)
                                .filter(to_third)
                                .for_each(|owed| owed[link] = first.max(second) as i32);
                        }
                        let gave = &mut run_gave[record];
                        let mut owes = owes(gave, record);
                        owes[link] = 0;
                        forwards_owed.push((place, owes));
                        gave[link] = place as i32;
                        given[link] = place as i32;
                    }
                    6 => {
                        if let Some((next, turn)) = q.take_ready() {
                            taken.push(match next {
                                Ready::Put(key) => Due {
                                    turn,
                                    link: keys.iter().position(|k| *k == key),
                                    slot: 0,
                                },
                                Ready::Forward(slot) => Due {
                                    turn,
                                    link: None,
                                    slot: slots.iter().position(|s| s.id() == slot.id()).unwrap(),
                                },
                            });
                        } else if steps > 60 && taken.is_empty() {
                            break;
                        }
                    }
                    7 => {
                        let away: [bool; CA_LINKS] = std::array::from_fn(|_| random(2) == 0);
                        let records: [_; CA_LINKS] = std::array::from_fn(|_| LockRecord::alone());
                        q.targets_moved(|name| {
                            let at = usize::from(name[0] - b'0');
                            let here = match at % 2 {
                                0 => TargetAt::Pv,
                                _ => TargetAt::Record(records[at].clone()),
                            };
                            (!away[at]).then(|| serves(name, here)).flatten()
                        });
                        for ((link, _), owed) in &mut owed {
                            forget(owed, link % RECORDS);
                        }
                        for (place, owed) in &mut forwards_owed {
                            let of = |slot: &ForwardSlot| {
                                let link = slot.forwards().unwrap();
                                let [first, second] = &link.older;
                                [&link.last, first, second]
                                    .iter()
                                    .any(|at| at.load(Ordering::Relaxed) == *place)
                            };
                            forget(owed, slots.iter().position(of).unwrap());
                        }
                    }
                    _ => {
                        {
                            let lines = q.lines.lock();
                            let held_up = |put: &Place| lines.held_up_by(put).is_some();
                            assert!(lines.parked.0.iter().all(held_up), "{seed}: for nothing");
                        }
                        let mut due: Vec<_> = (0..taken.len())
                            .filter(|&i| {
                                let turn = &taken[i].turn;
                                let lines = turn.lines.lock();
                                let line = match turn.line {
                                    Line::Pva => &lines.pva,
                                    _ => &lines.ca,
                                };
                                lines.parked.at(turn.number).is_err()
                                    && !matches!(line.at(turn.number), Ok(1..))
                            })
                            .collect();
                        if due.is_empty() {
                            assert!(
                                taken.is_empty() || !q.inner.lock().ready.is_empty(),
                                "{seed}: nothing may leave"
                            );
                            continue;
                        }
                        let Due { turn, link, slot } =
                            taken.remove(due.swap_remove(random(due.len())));
                        let finds = |owed: &Counts, sent: &Counts| {
                            assert!(
                                (0..owed.len()).all(|link| sent[link] >= owed[link]),
                                "{seed}: {} finds {sent:?}, not {owed:?}",
                                turn.number
                            );
                        };
                        let mut leaves = |target: usize| {
                            assert!(last_to[target] < turn.number, "{seed}: out of order");
                            last_to[target] = turn.number;
                        };
                        if let Some(link) = link {
                            if q.start(&keys[link], &turn).is_none() {
                                assert!(link >= CA_LINKS, "{seed}: its turn");
                                continue;
                            }
                            if link >= CA_LINKS {
                                leaves(link % RECORDS);
                            }
                            let (value, ..) = q.take(turn.number, true).expect("its value");
                            let Some(EpicsValue::Long(value)) = value.for_target(None) else {
                                panic!("not the value staged");
                            };
                            assert!(value > sent[link], "{seed}");
                            if link >= CA_LINKS {
                                finds(&owed[&(link, value)], &sent);
                            }
                            sent[link] = value;
                            q.finish(&turn, written(false));
                        } else {
                            if q.start_forward(&slots[slot], &turn) {
                                leaves(slot);
                                forwards_owed.retain(|(place, owed)| {
                                    if *place == turn.number {
                                        finds(owed, &sent);
                                    }
                                    *place != turn.number
                                });
                                sent[FORWARDS + slot] = turn.number as i32;
                            }
                            q.finish_forward(&slots[slot], &turn);
                        }
                    }
                }
            }
            assert_eq!(sent, given, "{seed}");
            assert!(forwards_owed.is_empty(), "{seed}");
            assert!(q.is_idle() && no_place_is_left(&q), "{seed}");
        }
    }

    /// A thousand rounds past `ca` puts that are never sent leave nothing.
    #[test]
    fn pva_puts_behind_dead_ca_puts_leave_nothing() {
        let q = LinkPutQueue::default();
        let log = Log::default();
        let slot = forward_slot(&q, "F", &log);
        for round in 1..=1000 {
            let mut run = ChainPuts::default();
            q.stage_in(
                key("A"),
                EpicsValue::Long(round),
                PutWaiter::None,
                None,
                &mut run,
            );
            let value = EpicsValue::Long(round);
            q.stage_in(pva_key("P"), value, PutWaiter::None, None, &mut run);
            q.forward_in(&slot, &mut run);
            let [a, p, f] = std::array::from_fn(|_| q.take_ready().expect("ready").1);
            assert!(!reached(&p) && !reached(&f));
            q.start(&key("A"), &a).expect("its turn");
            q.finish(&a, written(true));
            drop(a);
            assert!(reached(&p) && !reached(&f));
            q.start(&pva_key("P"), &p).expect("its turn");
            q.take(p.number, true).expect("its value");
            q.finish(&p, written(false));
            drop(p);
            assert!(reached(&f));
            q.start_forward(&slot, &f);
            q.finish_forward(&slot, &f);
        }
        assert!(q.is_idle() && no_place_is_left(&q));
        let inner = q.inner.lock();
        assert!(inner.links.is_empty() && inner.in_flight.is_empty());
    }

    /// Boundary: a forward leaves behind every `pva` value staged before it,
    /// a newer one too, and is one with its link's last only if none has a
    /// place behind that. `.` is what is next leaving, `ca 1` a `ca` value,
    /// `P 1` a `pva` link's and `>F` a link's forward.
    #[test]
    fn a_forward_leaves_behind_every_value_before_it() {
        for (staged, left) in [
            ("P 1, >F", "P 1, >F"),
            ("P 1, >F, P 2", "P 2, >F"),
            ("P 1, >F, P 2, >F", "P 2, >F"),
            ("P 1, >F, ., P 2, >F", "P 1, >F, P 2, >F"),
            ("P 1, ., >F, P 2, >F, P 3, >F", "P 1, >F, P 3, >F"),
            ("P 1, >F, Q 1, >F", "P 1, >F, Q 1, >F"),
            (">F, >F", ">F"),
            (">F, ., >F", ">F, >F"),
            (">F, ca 1, >F", ">F, ca 1"),
            (">F, >G, >F, >G", ">F, >G"),
            ("P 1, >F, Q 1, >F, R 1, >F", "P 1, >F, Q 1, >F, R 1, >F"),
            (
                "P 1, >F, Q 1, >F, R 1, >F, S 1, >F",
                "P 1, >F, Q 1, >F, R 1, S 1, >F",
            ),
        ] {
            let q = LinkPutQueue::default();
            let log = Log::default();
            let slots = ["F", "G"].map(|name| forward_slot(&q, name, &log));
            let leave = || {
                let Some((next, turn)) = q.take_ready() else {
                    return false;
                };
                match next {
                    Ready::Put(key) => {
                        q.start(&key, &turn).expect("its turn");
                        let (value, ..) = q.take(turn.number, true).expect("its value");
                        let Some(EpicsValue::Long(v)) = value.for_target(None) else {
                            panic!("not the value staged");
                        };
                        let left = format!("{} {v}", key.channel.name);
                        log.lock().unwrap().push(left);
                        q.finish(&turn, written(false));
                    }
                    Ready::Forward(slot) => {
                        assert!(q.start_forward(&slot, &turn), "its turn");
                        slot.forward();
                        q.finish_forward(&slot, &turn);
                    }
                }
                true
            };
            for step in staged.split(", ") {
                match step.split_once(' ') {
                    Some(("ca", _)) => put(&q, "ca", 1),
                    Some((link, v)) => {
                        let v = EpicsValue::Long(v.parse().unwrap());
                        q.stage(pva_key(link), v, PutWaiter::None);
                    }
                    None if step == "." => assert!(leave()),
                    None => {
                        let slot = &slots[usize::from(step == ">G")];
                        q.forward_in(slot, &mut ChainPuts::default());
                    }
                }
            }
            while leave() {}
            assert_eq!(log.lock().unwrap().join(", "), left, "{staged}");
            assert!(q.is_idle(), "{staged}");
        }
    }

    /// [`a_forward_leaves_behind_every_value_before_it`] for `ca` links, whose
    /// forward is a put to a `PROC`.
    #[test]
    fn a_put_to_a_proc_leaves_behind_every_ca_value_before_it() {
        for (staged, left) in [
            ("T.A 1, T.PROC 1", "T.A 1, T.PROC 1"),
            ("T.A 1, T.PROC 1, T.A 2, T.PROC 1", "T.A 2, T.PROC 1"),
            (
                "T.A 1, T.PROC 1, ., T.A 2, T.PROC 1",
                "T.A 1, T.PROC 1, T.A 2, T.PROC 1",
            ),
            (
                "T.A 1, U.A 1, T.PROC 1, ., T.A 2, U.A 2, T.PROC 2",
                "T.A 1, U.A 2, T.PROC 1, T.A 2, T.PROC 2",
            ),
            (
                "T.A 1, U.A 1, T.PROC 1, ., T.A 2, T.PROC 2, ., U.A 3, T.PROC 3",
                "T.A 1, U.A 1, T.PROC 1, T.A 2, U.A 3, T.PROC 3",
            ),
            (
                "T.A 1, T.PROC 1, ., T.A 2, T.PROC 1, T.A 3, T.PROC 1",
                "T.A 1, T.PROC 1, T.A 3, T.PROC 1",
            ),
            ("T.PROC 1, T.A 1, T.A 2", "T.PROC 1, T.A 2"),
            ("T.PROC 1, U.PROC 1, T.PROC 1", "T.PROC 1, U.PROC 1"),
            ("T.PROC 1, ., T.PROC 1", "T.PROC 1, T.PROC 1"),
            ("T.PROC 1, P 1, T.PROC 1", "T.PROC 1, P 1"),
        ] {
            let q = LinkPutQueue::default();
            let mut log = Vec::new();
            let mut leave = || {
                let (key, turn, value) = issue_next(&q)?;
                let EpicsValue::Long(v) = value else {
                    panic!("not the value staged");
                };
                log.push(format!("{} {v}", key.channel.name));
                q.finish(&turn, written(false));
                Some(())
            };
            for step in staged.split(", ") {
                match step.split_once(' ') {
                    None => leave().expect("a put"),
                    Some((link, v)) => {
                        let key = if link == "P" {
                            pva_key(link)
                        } else {
                            key(link)
                        };
                        let v = EpicsValue::Long(v.parse().unwrap());
                        q.stage(key, v, PutWaiter::None);
                    }
                }
            }
            while leave().is_some() {}
            assert_eq!(log.join(", "), left, "{staged}");
            assert!(q.is_idle(), "{staged}");
        }
    }

    /// The put callbacks of a forward asked for twice each complete with their
    /// own put, and a link removed before the first sends neither.
    #[test]
    fn a_put_callback_to_a_proc_completes_with_its_own_put() {
        for removed in [false, true] {
            let q = LinkPutQueue::default();
            let proc = key("T.PROC");
            let stage = |key: &LinkKey, waiter| {
                q.stage(key.clone(), EpicsValue::Long(1), waiter);
            };
            let leave = || {
                let (key, turn, _) = issue_next(&q).expect("a put");
                q.finish(&turn, written(false));
                key.channel.name.to_string()
            };
            stage(&key("T.A"), PutWaiter::None);
            let mut first = q
                .stage(proc.clone(), EpicsValue::Long(1), PutWaiter::Notify)
                .unwrap();
            leave();
            stage(&key("T.A"), PutWaiter::None);
            let mut last = q
                .stage(proc.clone(), EpicsValue::Long(1), PutWaiter::Notify)
                .unwrap();
            assert!(first.try_recv().is_err(), "before its put");
            if removed {
                proc.channel.link.remove();
                q.remove_link(None, "OUT");
                assert_eq!(leave(), "T.A");
                assert!(issue_next(&q).is_none());
                assert!(resolved(first).unwrap_err().contains("removed"));
                assert!(resolved(last).unwrap_err().contains("removed"));
            } else {
                assert_eq!(leave(), "T.PROC");
                resolved(first).unwrap();
                assert_eq!(leave(), "T.A");
                assert!(last.try_recv().is_err(), "before the value");
                assert_eq!(leave(), "T.PROC");
                resolved(last).unwrap();
            }
            assert!(q.is_idle());
        }
    }

    /// A link has two places at most: with a third put the one between gives
    /// its place up, and its put callback is told at once.
    #[test]
    fn a_third_put_through_a_link_replaces_the_second() {
        let q = LinkPutQueue::default();
        let stage = |name, v| {
            q.stage(key(name), EpicsValue::Long(v), PutWaiter::Notify)
                .unwrap()
        };
        let mut first = stage("T.PROC", 1);
        put(&q, "T.A", 1);
        let mut second = stage("T.PROC", 2);
        put(&q, "U.A", 1);
        assert!(second.try_recv().is_err(), "it has its place");
        let mut third = stage("T.PROC", 3);
        assert!(resolved(second).unwrap_err().contains("superseded"));
        assert_eq!(coalesced(&q, &key("T.PROC")), 1);
        let leave = || {
            let (key, turn, value) = issue_next(&q).expect("a put");
            q.finish(&turn, written(false));
            (key.channel.name.to_string(), value)
        };
        let sent = |name: &str, v| (name.to_string(), EpicsValue::Long(v));
        assert!(first.try_recv().is_err(), "before its put");
        let mut woken = std::pin::pin!(q.work.listen());
        woken.as_mut().enable();
        assert_eq!(leave(), sent("T.PROC", 1));
        let cx = &mut Context::from_waker(Waker::noop());
        assert!(woken.poll(cx).is_ready(), "the third has its place");
        resolved(first).unwrap();
        assert_eq!(leave(), sent("T.A", 1));
        assert_eq!(leave(), sent("U.A", 1));
        assert!(third.try_recv().is_err(), "before its put");
        assert_eq!(leave(), sent("T.PROC", 3));
        resolved(third).unwrap();
        assert!(q.is_idle());
    }

    /// Seven steps, in each order: puts of two values and of the forward to
    /// their record, and turns; or of one value, with a circuit that is full
    /// when the forward's turn comes and sends one at a step.
    #[test]
    fn a_forward_is_sent_behind_its_values_and_once_a_round() {
        const FORWARD: usize = 2;
        let links = ["T.A", "T.B", "T.PROC"].map(key);
        for order in 0..2 * 4_u32.pow(7) {
            let full = order & 1 == 1;
            let steps: Vec<_> = (0..7)
                .map(|i| (order >> (2 * i + 1)) as usize & 3)
                .collect();
            let q = LinkPutQueue::default();
            let (mut given, mut sent) = ([0_usize; 3], [0; 3]);
            // By forward: its answer, the values staged before it, and
            // whether it was sent.
            let mut forwards = Vec::new();
            let mut since_forward = [0; 3];
            let mut circuit = VecDeque::new();
            let mut send =
                |link: usize, turn: &PutTurn, given: &[usize; 3], forwards: &mut Vec<_>| {
                    let taken = q.take(turn.number, false);
                    q.finish(turn, written(false));
                    let Some((value, ..)) = taken else { return };
                    let Some(EpicsValue::Long(value)) = value.for_target(None) else {
                        panic!("not the value staged");
                    };
                    let value = value as usize;
                    assert!(value > sent[link], "{full} {steps:?}: {link} sends {value}");
                    if link == FORWARD {
                        let (_, owed, went): &mut (_, [usize; 3], bool) = &mut forwards[value - 1];
                        assert!(
                            sent[0] >= owed[0] && sent[1] >= owed[1],
                            "{full} {steps:?}: {value} finds {sent:?}"
                        );
                        *went = true;
                        since_forward = [0; 3];
                    } else if given[FORWARD] > sent[FORWARD] {
                        since_forward[link] += 1;
                        assert!(
                            full || since_forward[link] < 2,
                            "{steps:?}: a forward waits for two rounds"
                        );
                    }
                    sent[link] = value;
                };
            let next_turn = |circuit: &mut VecDeque<PutTurn>| loop {
                let (key, turn) = take_put(&q)?;
                if q.start(&key, &turn).is_none() {
                    continue;
                }
                let link = links.iter().position(|l| *l == key).unwrap();
                if !full || link != FORWARD {
                    return Some((link, turn));
                }
                circuit.push_back(turn);
                assert!(circuit.len() <= 3, "{steps:?}");
            };
            for &step in &steps {
                match step {
                    3 => {
                        if let Some((link, turn)) = next_turn(&mut circuit) {
                            send(link, &turn, &given, &mut forwards);
                        }
                    }
                    1 if full => {
                        if let Some(turn) = circuit.pop_front() {
                            send(FORWARD, &turn, &given, &mut forwards);
                        }
                    }
                    link => {
                        let owed = given;
                        given[link] += 1;
                        let value = EpicsValue::Long(given[link] as i32);
                        let waiter = match link {
                            FORWARD => PutWaiter::Notify,
                            _ => PutWaiter::None,
                        };
                        if let Some(done) = q.stage(links[link].clone(), value, waiter) {
                            forwards.push((done, owed, false));
                        }
                    }
                }
            }
            loop {
                if let Some((link, turn)) = next_turn(&mut circuit) {
                    send(link, &turn, &given, &mut forwards);
                } else if let Some(turn) = circuit.pop_front() {
                    send(FORWARD, &turn, &given, &mut forwards);
                } else {
                    break;
                }
            }
            assert!(q.is_idle(), "{full} {steps:?}");
            assert_eq!(sent, given, "{full} {steps:?}");
            for (done, _, went) in forwards {
                match resolved(done) {
                    Ok(()) => assert!(went, "{full} {steps:?}"),
                    Err(e) => assert!(!went && e.contains("superseded"), "{full} {steps:?}: {e}"),
                }
            }
        }
    }

    /// A circuit that sends nothing keeps two puts of a forward, however
    /// often its value goes out before it, and sends them in the end.
    #[test]
    fn forwards_that_wait_for_a_circuit_do_not_add_up() {
        const PASSES: i32 = 1000;
        let q = LinkPutQueue::default();
        let mut waiting = VecDeque::new();
        let mut turns = || {
            while let Some((key, turn)) = take_put(&q) {
                if q.start(&key, &turn).is_none() {
                    continue;
                }
                if key.channel.is_ca_forward() {
                    waiting.push_back(turn);
                } else {
                    q.take(turn.number, false).expect("a value");
                    q.finish(&turn, written(false));
                }
            }
            std::mem::take(&mut waiting)
        };
        let mut circuit = VecDeque::new();
        for pass in 1..=PASSES {
            put(&q, "T.A", pass);
            put(&q, "T.PROC", pass);
            circuit.append(&mut turns());
        }
        assert_eq!(circuit.len(), 2);
        let mut sent = Vec::new();
        while let Some(turn) = circuit.pop_front() {
            if let Some((value, ..)) = q.take(turn.number, false) {
                sent.push(value.for_target(None).unwrap());
            }
            q.finish(&turn, written(false));
            circuit.append(&mut turns());
        }
        assert_eq!(sent, [1, PASSES].map(EpicsValue::Long));
        assert!(q.is_idle());
    }

    /// Three forwards, each behind a value, the third while the first waits
    /// for its turn, for its circuit, or for a target that does not take puts.
    #[test]
    fn a_forward_behind_a_waiting_one_is_sent_or_ends_with_its_link() {
        #[derive(Clone, Copy, Debug, PartialEq)]
        enum First {
            InLine,
            Started,
            Held,
        }
        #[derive(Clone, Copy, Debug, PartialEq)]
        enum End {
            Sent,
            Refused,
            Removed { told: bool },
        }
        for first in [First::InLine, First::Started, First::Held] {
            for end in [
                End::Sent,
                End::Refused,
                End::Removed { told: false },
                End::Removed { told: true },
            ] {
                let q = LinkPutQueue::default();
                let link = crate::server::record::OpenLatch::default();
                let proc = key_on("T.PROC", &link);
                let waiter = || match first {
                    First::Held => PutWaiter::None,
                    _ => PutWaiter::Notify,
                };
                let forward = |v| q.stage(proc.clone(), EpicsValue::Long(v), waiter());
                let mut answers = vec![forward(1)];
                let started = (first != First::InLine).then(|| start(&q).1);
                if first == First::Held {
                    q.take(started.as_ref().unwrap().number, true).unwrap();
                }
                for (v, value) in [(2, "T.A"), (3, "T.B")] {
                    put(&q, value, v);
                    answers.push(forward(v));
                    if first != First::InLine {
                        let (_, value, _) = issue_next(&q).expect("the value");
                        q.finish(&value, written(false));
                    }
                }
                if let End::Removed { told } = end {
                    link.remove();
                    if told {
                        q.remove_link(None, "OUT");
                    }
                }
                let mut sent = Vec::new();
                let mut leave = |key: &LinkKey, turn: &PutTurn, refused: bool| {
                    if !refused && let Some((value, ..)) = q.take(turn.number, true) {
                        let value = value.for_target(None).unwrap();
                        sent.push((key.channel.name.to_string(), value));
                    }
                    q.finish(turn, written(refused));
                };
                let mut refused = end == End::Refused;
                if let Some(turn) = &started {
                    let refused = std::mem::take(&mut refused);
                    match first {
                        First::Held => q.finish(turn, written(refused)),
                        _ => leave(&proc, turn, refused),
                    }
                }
                while let Some((key, turn)) = take_put(&q) {
                    if q.start(&key, &turn).is_some() {
                        let refused = key == proc && std::mem::take(&mut refused);
                        leave(&key, &turn, refused);
                    }
                }
                sent.retain(|(name, _)| name == "T.PROC");
                let sent: Vec<_> = sent.into_iter().map(|(_, value)| value).collect();
                let due: &[i32] = match (end, first) {
                    (End::Removed { .. }, _) => &[],
                    (End::Sent, First::InLine | First::Started) => &[1, 3],
                    _ => &[3],
                };
                let due: Vec<_> = due.iter().map(|v| EpicsValue::Long(*v)).collect();
                assert_eq!(sent, due, "{first:?} {end:?}");
                assert!(q.is_idle(), "{first:?} {end:?}");
                assert!(q.take_ready().is_none(), "{first:?} {end:?}");
                for (v, answer) in (1..).zip(answers.into_iter().flatten()) {
                    let answer = resolved(answer);
                    assert_eq!(
                        answer.is_ok(),
                        due.contains(&EpicsValue::Long(v)),
                        "{first:?} {end:?}: {v} {answer:?}"
                    );
                }
            }
        }
    }

    /// A circuit lost with values and forwards in the line: what was put
    /// before it fails whole, and what is put after it leaves whole and in
    /// its order, whichever of the older puts had come to its turn.
    #[test]
    fn a_put_leaves_on_the_connection_it_was_staged_on_alone() {
        const LOST: Option<NonZeroU64> = NonZeroU64::new(1);
        const NEW: Option<NonZeroU64> = NonZeroU64::new(3);
        for (started, refused, renewed, after) in
            [(0, false), (1, false), (2, false), (1, true), (2, true)]
                .into_iter()
                .flat_map(|(started, refused)| {
                    [false, true].map(|renewed| (started, refused, renewed))
                })
                .flat_map(|(s, f, r)| [0, 1, 2].map(|after| (s, f, r, after)))
        {
            let case =
                format!("{started} started, refused {refused}, renewed {renewed}, {after} after");
            let q = Arc::new(LinkPutQueue::default());
            let links = ["T.VAL", "T.PROC"].map(key);
            let put = |v: i32, connection| {
                let chain = &mut ChainPuts::default();
                links.each_ref().map(|link| {
                    let value = EpicsValue::Long(v);
                    let waiter = PutWaiter::Notify;
                    let answer = q.stage_in(link.clone(), value, waiter, connection, chain);
                    answer.expect("a completion")
                })
            };
            let mut lost: Vec<_> = put(1, LOST).into();
            let mut turns: VecDeque<_> = (0..started).map(|_| start(&q)).collect();
            if renewed {
                lost.extend(put(2, LOST));
                lost.extend(put(3, LOST));
            }
            // A started one is refused by the lost circuit, or comes to the
            // new one; either before or after the puts there.
            let mut sent = Vec::new();
            let mut leave = |(key, turn): (LinkKey, PutTurn), refused: bool| {
                if refused {
                    let result = Err("Virtual circuit disconnect".to_string());
                    let done = LinkPutDone::NotIssued;
                    return q.finish(&turn, Written { done, result });
                }
                let held = StagedValue::held(q.clone(), turn.number);
                match held.take(LinkShape::default(), NEW) {
                    Ok((value, _)) => {
                        sent.push((key.channel.name.to_string(), value));
                        q.finish(&turn, written(false));
                    }
                    Err(Unsent::Answer(done, result)) => q.finish(&turn, Written { done, result }),
                    Err(Unsent::ConnectionLost) => {
                        let result = Err("its connection is lost".to_string());
                        let done = LinkPutDone::NotIssued;
                        q.finish(&turn, Written { done, result });
                    }
                }
            };
            if after == 2
                && let Some(first) = turns.pop_front()
            {
                leave(first, refused);
            }
            let mut kept = Vec::new();
            for v in 0..after {
                kept = put(50 + v, NEW).into();
            }
            for turn in turns {
                leave(turn, refused);
            }
            while let Some((key, turn)) = take_put(&q) {
                if q.start(&key, &turn).is_some() {
                    leave((key, turn), false);
                }
            }
            let last = EpicsValue::Long(49 + after);
            let due: Vec<_> = (kept.iter().zip(&links))
                .map(|(_, link)| (link.channel.name.to_string(), last.clone()))
                .collect();
            assert_eq!(sent, due, "{case}");
            assert!(q.is_idle(), "{case}");
            assert!(q.take_ready().is_none(), "{case}");
            assert!(lost.into_iter().all(|put| resolved(put).is_err()), "{case}");
            assert!(kept.into_iter().all(|put| resolved(put).is_ok()), "{case}");
        }
    }

    /// Boundary: a forward whose task runs before that of the value ahead of
    /// it waits for that one's issue, and one that ends without its turn
    /// leaves its place.
    #[test]
    fn a_forwards_task_waits_for_the_value_before_it() {
        let q = Arc::new(LinkPutQueue::default());
        let log = Log::default();
        for (link, forward) in [("P", "F"), ("Q", "G"), ("R", "H")] {
            q.stage(pva_key(link), EpicsValue::Long(1), PutWaiter::None);
            let slot = forward_slot(&q, forward, &log);
            q.forward_in(&slot, &mut ChainPuts::default());
        }
        let mut taken = q.ready_puts();
        let mut next = || match (taken.next(), taken.next()) {
            (Some(Taken::Put(value)), Some(Taken::Forward(forward))) => (value, forward),
            _ => panic!("no value and its forward"),
        };
        let [(p, p_forward), (q_value, q_forward), (r, r_forward)] =
            std::array::from_fn(|_| next());
        let cx = &mut Context::from_waker(Waker::noop());
        let mut first = Box::pin(p_forward.issue());
        assert!(first.as_mut().poll(cx).is_pending());
        assert!(log.lock().unwrap().is_empty());
        drop(p);
        assert!(first.as_mut().poll(cx).is_ready());
        assert_eq!(*log.lock().unwrap(), [">F"]);

        drop(q_value);
        assert!(!reached(&r.turn));
        drop(q_forward);
        assert!(reached(&r.turn));
        drop(r);
        assert!(!q.is_idle());
        drop(r_forward);
        assert!(q.is_idle());
        assert_eq!(log.lock().unwrap().len(), 1);
    }

    /// Boundary: a task whose turn has not come is woken by the put before
    /// it, once that is issued.
    #[test]
    fn an_issued_put_wakes_the_next() {
        struct Woken(std::sync::atomic::AtomicBool);
        impl std::task::Wake for Woken {
            fn wake(self: Arc<Self>) {
                self.0.store(true, std::sync::atomic::Ordering::Release);
            }
        }
        let q = LinkPutQueue::default();
        put(&q, "A", 1);
        put(&q, "B", 1);
        let (_, mut a) = take_put(&q).expect("ready");
        let (_, b) = take_put(&q).expect("ready");
        let woken = Arc::new(Woken(false.into()));
        let waker = Waker::from(woken.clone());
        let mut wait = std::pin::pin!(b.reached());
        assert!(
            wait.as_mut()
                .poll(&mut Context::from_waker(&waker))
                .is_pending()
        );
        assert!(!woken.0.load(std::sync::atomic::Ordering::Acquire));
        a.pass();
        assert!(woken.0.load(std::sync::atomic::Ordering::Acquire));
    }

    /// Boundary: the completion flavour is resolved — never dropped — when a
    /// newer put supersedes it. C overwrites `pca->putCallback`
    /// (`dbCa.c:585-592`) and the earlier callback never fires; we resolve it
    /// with an error instead, so no pending put loses its classification.
    #[test]
    fn superseded_completion_is_resolved_not_dropped() {
        let q = LinkPutQueue::default();
        let rx = q
            .stage(key("A"), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("Async put yields a completion");
        q.stage(key("A"), EpicsValue::Long(2), PutWaiter::Notify);

        assert!(
            resolved(rx).unwrap_err().contains("superseded"),
            "a superseded completion must say so"
        );
    }

    /// Boundary: the put that could not be sent already has a newer one
    /// staged behind it, which counts it in `nNoWrite` at once.
    #[test]
    fn an_unsent_put_is_counted_by_the_put_staged_behind_it() {
        let q = LinkPutQueue::default();
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        let (_, k, _) = issue(&q).expect("ready");
        q.stage(key("A"), EpicsValue::Long(2), PutWaiter::None);
        q.finish(&k, written(true));

        assert_eq!(coalesced(&q, &key("A")), 1);
        let (_, k, value) = issue(&q).expect("the newer put is queued");
        assert_eq!(value, EpicsValue::Long(2));
        q.finish(&k, written(false));
        q.stage(key("A"), EpicsValue::Long(3), PutWaiter::None);
        assert_eq!(coalesced(&q, &key("A")), 1, "counted once");
    }

    /// Boundary: a plain put the lset could not send is dropped — nothing is
    /// queued again, and it holds up no `dbCaSync` — but it leaves
    /// `newOutNative` set, so the link's next put counts in `nNoWrite`
    /// (`dbCa.c:582-583`, `:1160`, `:1181`).
    #[test]
    fn an_unsent_plain_put_is_dropped_and_counted_by_the_next_put() {
        let q = LinkPutQueue::default();
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        let (_, k, _) = issue(&q).expect("ready");
        q.finish(&k, written(true));
        assert!(q.is_idle(), "a dropped put is not pending for dbCaSync");
        assert!(
            q.take_ready().is_none(),
            "a dropped put is not queued again"
        );

        q.stage(key("A"), EpicsValue::Long(2), PutWaiter::None);
        assert_eq!(coalesced(&q, &key("A")), 1);
        let (_, k, value) = issue(&q).expect("the newer put is queued");
        assert_eq!(value, EpicsValue::Long(2));

        q.finish(&k, written(false));
        q.stage(key("A"), EpicsValue::Long(3), PutWaiter::None);
        assert_eq!(coalesced(&q, &key("A")), 1, "a sent put is not counted");
    }

    /// Boundary: iocInit's `dbInitLink` makes a loaded DB link no local name
    /// serves the CA link of its own latch (`dbLink.c:118-128`), a new parse
    /// of the same link: a put staged through it before the link pass is
    /// still the link's, neither removed nor replaced.
    #[epics_macros_rs::epics_test]
    async fn a_put_staged_before_the_link_pass_is_its_ca_link_s() {
        let before = Arc::new(std::sync::Mutex::new(None));
        let seen = before.clone();
        // A link set's installer runs between the load and the link pass.
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                let rec = db.get_record("O").unwrap();
                *seen.lock().unwrap() = Some(stored_latch(&rec.read(), "OUT"));
                Vec::new()
            })
            .db_string(r#"record(ao, "O") {field(OUT, "FAR")}"#, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let before = before.lock().unwrap().take().unwrap();
        let rec = db.get_record("O").unwrap();
        let inst = rec.read();
        assert!(matches!(
            **inst.stored_link_shared("OUT").unwrap(),
            crate::server::record::ParsedLink::Ca(_)
        ));
        assert!(!before.is_removed());
        assert_eq!(before.serial(), stored_latch(&inst, "OUT").serial());
    }

    /// Boundary: a link `openLink` leaves with no lset is removed
    /// (`plink->lset = NULL`), and a put staged through it before the link
    /// pass with it.
    #[epics_macros_rs::epics_test]
    async fn a_put_staged_through_a_link_left_with_no_lset_is_removed() {
        struct NoLset;
        #[async_trait::async_trait]
        impl super::super::LinkSet for NoLset {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }
            fn open_link(
                &self,
                _: super::super::LinkHolder<'_>,
                _: LinkRef<'_>,
            ) -> super::super::LinkOpen {
                super::super::LinkOpen::NoLset
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
        }
        let before = Arc::new(std::sync::Mutex::new(None));
        let seen = before.clone();
        crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", Arc::new(NoLset)).await;
                let rec = db.get_record("O").unwrap();
                *seen.lock().unwrap() = Some(stored_latch(&rec.read(), "OUT"));
                Vec::new()
            })
            .db_string(
                r#"record(ao, "O") {field(OUT, {pva:"FAR"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        assert!(before.lock().unwrap().take().unwrap().is_removed());
    }

    /// Boundary: an lset that panics as it opens a link, and as it puts
    /// through one, ends that open and that put, and the link's next put goes.
    #[epics_macros_rs::epics_test]
    async fn an_lset_s_panic_ends_its_open_and_its_put() {
        #[derive(Default)]
        struct Panics(std::sync::Mutex<Vec<EpicsValue>>);
        #[async_trait::async_trait]
        impl super::super::LinkSet for Panics {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                true
            }
            async fn connect_link(&self, _: LinkRef<'_>, _: Option<super::super::CaLinkInit>) {
                panic!("the open's panic this test asks for");
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            async fn put_value(
                &self,
                _: LinkRef<'_>,
                value: EpicsValue,
                _: LinkPutOp,
            ) -> Result<(), String> {
                let puts = {
                    let mut seen = self.0.lock().unwrap();
                    seen.push(value);
                    seen.len()
                };
                assert_ne!(puts, 1, "the put's panic this test asks for");
                Ok(())
            }
        }
        let lset = Arc::new(Panics::default());
        let opens = lset.clone();
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", opens).await;
                Vec::new()
            })
            .db_string(
                r#"record(ao, "O") {field(OUT, {pva:"X"})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        assert_eq!(db.setup_external_link_opens().await, 1);
        db.sync_external_link_puts().await;
        assert_eq!(db.inner.link_puts.opened_count(), 1);
        for v in [1.0, 2.0] {
            db.put_pv_no_process("O.VAL", EpicsValue::Double(v))
                .await
                .unwrap();
            db.process_record("O").await.unwrap();
            db.sync_external_link_puts().await;
        }
        assert_eq!(
            *lset.0.lock().unwrap(),
            [EpicsValue::Double(1.0), EpicsValue::Double(2.0)]
        );
    }

    /// Boundary: what records send through `pva` links leaves in the order
    /// they ask for it, a put callback's record forwards once that is
    /// answered, and another's forward does not wait for the answer.
    #[epics_macros_rs::epics_test]
    async fn records_values_and_forwards_leave_in_their_order() {
        struct Target {
            log: Log,
            answer: tokio::sync::Semaphore,
        }
        #[async_trait::async_trait]
        impl super::super::LinkSet for Target {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                true
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            async fn put_value(
                &self,
                _: LinkRef<'_>,
                value: EpicsValue,
                op: LinkPutOp,
            ) -> Result<(), String> {
                let EpicsValue::Double(v) = value else {
                    panic!("{value:?} from an ao");
                };
                self.log.lock().unwrap().push(v.to_string());
                if op == LinkPutOp::Async {
                    self.answer.acquire().await.unwrap().forget();
                }
                Ok(())
            }
            fn forward_handle(&self, _: LinkRef<'_>) -> Box<dyn super::super::LinkForward> {
                Box::new(Forwards("T", self.log.clone()))
            }
        }
        const DB: &str = r#"
record(ao, "ONE") { field(OUT, {pva:"T"}) field(FLNK, {pva:"T"}) }
record(ao, "TWO") { field(OUT, {pva:"T"}) field(FLNK, "TWO:F") }
record(ao, "TWO:F") { field(FLNK, {pva:"T"}) }
record(ao, "ASYNC") { field(DTYP, "Async Soft Channel") field(OUT, {pva:"T"})
                      field(FLNK, {pva:"T"}) }
"#;
        let target = Arc::new(Target {
            log: Log::default(),
            answer: tokio::sync::Semaphore::new(0),
        });
        let lset = target.clone();
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", lset).await;
                Vec::new()
            })
            .db_string(DB, &HashMap::new())
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        db.ioc_init().await;
        let pass = async |rec: &str, v: i32| {
            db.put_pv_no_process(&format!("{rec}.VAL"), EpicsValue::Double(v.into()))
                .await
                .unwrap();
            db.process_record(rec).await.unwrap();
        };
        let logged = async |want: &[&str]| {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while target.log.lock().unwrap().len() < want.len() {
                assert!(std::time::Instant::now() < deadline, "never: {want:?}");
                crate::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
            }
            assert_eq!(*std::mem::take(&mut *target.log.lock().unwrap()), *want);
        };
        for n in 1..=50 {
            for rec in ["ONE", "TWO"] {
                pass(rec, n).await;
                logged(&[&n.to_string(), ">T"]).await;
            }
        }
        pass("ASYNC", 60).await;
        logged(&["60"]).await;
        pass("ONE", 61).await;
        logged(&["61", ">T"]).await;
        target.answer.add_permits(1);
        logged(&[">T"]).await;
        db.sync_external_link_puts().await;
        assert!(target.log.lock().unwrap().is_empty());
    }

    /// What a CP link processes runs on the `dbCaLink` thread, and may exit
    /// the IOC, this shutdown with it.
    #[epics_macros_rs::epics_test]
    async fn a_cp_link_s_processing_shuts_the_queue_down() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        let queue = Arc::downgrade(&db.inner.link_puts);
        db.process_cp_links_on_connect().await;
        let (tx, rx) = tokio::sync::oneshot::channel();
        let _worker = db.inner.link_puts.spawn_cp_worker(async move {
            queue.upgrade().expect("the database holds it").shutdown();
            let _ = tx.send(());
        });
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
            .await
            .expect("the shutdown is still waiting")
            .expect("the shutdown returned to what was processing");
    }

    /// A database with a CP worker that wakes itself again in every poll
    /// until the sender is dropped.
    async fn busy_cp_worker() -> (
        Arc<super::super::PvDatabase>,
        CpWorker,
        std::sync::mpsc::Sender<()>,
    ) {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        db.process_cp_links_on_connect().await;
        let (busy, idle) = std::sync::mpsc::channel::<()>();
        let (tx, rx) = tokio::sync::oneshot::channel();
        let mut tx = Some(tx);
        let worker = db
            .inner
            .link_puts
            .spawn_cp_worker(std::future::poll_fn(move |cx| {
                if idle.try_recv() == Err(std::sync::mpsc::TryRecvError::Disconnected) {
                    return std::task::Poll::Ready(());
                }
                if let Some(tx) = tx.take() {
                    let _ = tx.send(());
                }
                cx.waker().wake_by_ref();
                std::task::Poll::Pending
            }));
        rx.await.expect("the owner polls it");
        (db, worker, busy)
    }

    /// Boundary: a CP link whose updates never stop. A put staged beside it
    /// goes out.
    #[epics_macros_rs::epics_test]
    async fn a_put_beside_endless_cp_updates_is_issued() {
        let (db, _worker, _busy) = busy_cp_worker().await;
        let put = db
            .inner
            .link_puts
            .stage(key("OTHER"), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("Notify hands back a receiver");
        let _ = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, put)
            .await
            .expect("the put is still staged");
    }

    /// Boundary: the same, and the queue is shut down.
    #[epics_macros_rs::epics_test]
    async fn endless_cp_updates_do_not_hold_a_shutdown() {
        let (db, _worker, _busy) = busy_cp_worker().await;
        let (tx, rx) = tokio::sync::oneshot::channel();
        let inner = db.inner.clone();
        std::thread::spawn(move || {
            inner.link_puts.shutdown();
            let _ = tx.send(());
        });
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
            .await
            .expect("the shutdown is still waiting")
            .expect("the shutdown returned");
    }

    /// Boundary: a put staged by what a CP link processes, then a shutdown in
    /// that same pass. The put was queued first, so it is served.
    #[epics_macros_rs::epics_test]
    async fn a_put_staged_before_a_shutdown_is_served() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        db.process_cp_links_on_connect().await;
        let queue = Arc::downgrade(&db.inner.link_puts);
        let (tx, rx) = tokio::sync::oneshot::channel();
        let _worker = db.inner.link_puts.spawn_cp_worker(async move {
            let queue = queue.upgrade().expect("the database holds it");
            let put = queue.stage(key("OTHER"), EpicsValue::Long(1), PutWaiter::Notify);
            queue.shutdown();
            let _ = tx.send(put.expect("Notify hands back a receiver"));
        });
        let put = rx.await.expect("the owner polls it");
        let _ = crate::runtime::task::timeout(fact_budget::FACT_BUDGET, put)
            .await
            .expect("the put is still staged");
    }

    /// Boundary: the same with a rebuild before the processing returns. The
    /// stopped worker ends, and what it was polling, woken meanwhile, is
    /// polled again by the one that is left.
    #[epics_macros_rs::epics_test]
    async fn a_cp_link_s_processing_rebuilds_the_queue() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        fn workers() -> usize {
            let n = std::cell::Cell::new(0);
            crate::runtime::taskwd::taskwd_show(1, &|line| {
                n.set(n.get() + usize::from(line.starts_with("dbCaLink")));
            });
            n.get()
        }
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        let inner = Arc::downgrade(&db.inner);
        db.process_cp_links_on_connect().await;
        let (tx, rx) = tokio::sync::oneshot::channel();
        let (mut tx, mut second) = (Some(tx), None);
        let _worker = db
            .inner
            .link_puts
            .spawn_cp_worker(std::future::poll_fn(move |cx| {
                if second.is_some() {
                    let _ = tx.take().expect("polled once more").send(());
                    return std::task::Poll::Ready(());
                }
                let queue = &inner.upgrade().expect("the test holds it").link_puts;
                queue.shutdown();
                let _ = queue.start_owner(inner.clone()).expect("none runs");
                cx.waker().wake_by_ref();
                // Behind that wake in the ready list, so it is out by then.
                let (ran, taken) = std::sync::mpsc::channel();
                second = Some(queue.spawn_cp_worker(async move {
                    let _ = ran.send(());
                }));
                taken
                    .recv_timeout(fact_budget::FACT_BUDGET)
                    .expect("the new worker runs");
                std::task::Poll::Pending
            }));
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
            .await
            .expect("the wake was lost")
            .expect("polled once more");
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while workers() != 1 {
            assert!(
                std::time::Instant::now() < deadline,
                "{} workers left",
                workers()
            );
            std::thread::yield_now();
        }
    }

    /// Boundary: the same with the new worker held by what it polls until the
    /// processing returns, which shuts the queue down once more before.
    #[epics_macros_rs::epics_test]
    async fn a_cp_link_s_processing_shuts_down_the_queue_it_rebuilt() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        let inner = Arc::downgrade(&db.inner);
        db.process_cp_links_on_connect().await;
        let (tx, rx) = tokio::sync::oneshot::channel();
        let _worker = db.inner.link_puts.spawn_cp_worker(async move {
            let queue = &inner.upgrade().expect("the test holds it").link_puts;
            let (_until_it_returns, returned) = std::sync::mpsc::channel::<()>();
            let (begun, runs) = std::sync::mpsc::channel();
            queue.shutdown();
            let _ = queue.start_owner(inner.clone()).expect("none runs");
            let _held = queue.spawn_cp_worker(async move {
                let _ = begun.send(());
                let _ = returned.recv();
            });
            runs.recv().expect("the new worker runs");
            queue.shutdown();
            let _ = tx.send(());
        });
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
            .await
            .expect("the second shutdown is still waiting")
            .expect("it returned to what was processing");
    }

    /// Boundary: a worker started once a shutdown took the one before out and
    /// before that one was told. The rounds of wakes leave either of them the
    /// first in line.
    #[epics_macros_rs::epics_test]
    async fn a_worker_started_during_a_shutdown_does_not_take_its_wake() {
        let db = crate::server::ioc_builder::IocBuilder::new()
            .build()
            .await
            .unwrap()
            .0;
        db.process_cp_links_on_connect().await;
        let (tx, ended) = tokio::sync::oneshot::channel();
        std::thread::spawn(move || {
            let queue = &db.inner.link_puts;
            for round in 0..200 {
                let stopped = queue.owner.lock().take().expect("one runs");
                queue
                    .start_owner(Arc::downgrade(&db.inner))
                    .expect("none in the way")
                    .wait();
                for _ in 0..round % 4 {
                    let (ran, taken) = std::sync::mpsc::channel();
                    let _worker = queue.spawn_cp_worker(async move {
                        let _ = ran.send(());
                    });
                    taken.recv().expect("a worker takes it");
                }
                queue.end(stopped);
            }
            let _ = tx.send(());
        });
        crate::runtime::task::timeout(fact_budget::FACT_BUDGET, ended)
            .await
            .expect("a stopped worker was never woken")
            .expect("every round ended");
    }

    /// Boundary: a relink makes a new `caLink` (`dbCa.c:380`), so a put
    /// left unsent on the old one is not counted by the new link's first put.
    #[test]
    fn a_relink_starts_the_unsent_mark_over() {
        let q = LinkPutQueue::default();
        let old = crate::server::record::OpenLatch::default();
        q.stage(key_on("A", &old), EpicsValue::Long(1), PutWaiter::None);
        let (_, k, _) = issue(&q).expect("ready");
        q.finish(&k, written(true));
        old.remove();

        let new = crate::server::record::OpenLatch::default();
        q.stage(key_on("A", &new), EpicsValue::Long(2), PutWaiter::None);
        assert_eq!(coalesced(&q, &key_on("A", &new)), 0);
    }

    /// Boundary: a relink while the old link's put callback waits on the
    /// server. `caLinkDec` calls it then (`dbCa.c:182-195`), the value
    /// staged behind it is never sent, and the server's late answer
    /// completes nothing (`dbCa.c:1003`). Decided by the old link's latch,
    /// which the relink removed; the new link's put is untouched.
    #[test]
    fn a_relink_completes_the_put_callback_in_flight() {
        let q = LinkPutQueue::default();
        let old = crate::server::record::OpenLatch::default();
        let sent = q
            .stage(key_on("A", &old), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("Async put yields a completion");
        let (_, k, _) = issue(&q).expect("ready");
        let behind = q
            .stage(key_on("A", &old), EpicsValue::Long(2), PutWaiter::Notify)
            .expect("Async put yields a completion");
        let new = crate::server::record::OpenLatch::default();
        let next = q
            .stage(key_on("A", &new), EpicsValue::Long(3), PutWaiter::Notify)
            .expect("Async put yields a completion");

        old.remove();
        q.remove_link(None, "OUT");
        assert!(resolved(sent).unwrap_err().contains("before it completed"));
        assert!(issue(&q).is_none(), "the value behind it is dropped");
        assert!(resolved(behind).unwrap_err().contains("removed"));

        q.finish(&k, written(false));
        let (_, k, value) = issue(&q).expect("the new link's put is sent");
        assert_eq!(value, EpicsValue::Long(3));
        assert!(issue(&q).is_none(), "nothing of the old link is sent");
        q.finish(&k, written(false));
        assert_eq!(resolved(next), Ok(()));
        assert!(q.is_idle());
    }

    /// Boundary: tearing the queue down resolves every pending completion.
    /// The `Drop` on `PutCompletion` is what makes this hold on *every* exit
    /// path, not just this one.
    #[test]
    fn teardown_resolves_pending_completions() {
        let q = LinkPutQueue::default();
        let rx = q
            .stage(key("A"), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("Async put yields a completion");
        drop(q);
        assert!(
            resolved(rx).is_err(),
            "a torn-down pending put must not report success"
        );
    }

    /// Boundary: a plain put yields no completion channel at all — it is
    /// fire-and-forget by type, so there is no receiver a caller could
    /// accidentally await. C's `dbCaPutLink` passes a null callback
    /// (`dbCa.c:601`).
    #[test]
    fn plain_put_has_no_completion() {
        let q = LinkPutQueue::default();
        assert!(
            q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None)
                .is_none()
        );
    }

    /// Boundary: idle accounting. The queue is idle before anything is
    /// staged, busy while a write is in flight, idle again after `finish`.
    #[test]
    fn idle_tracks_staged_and_in_flight() {
        let q = LinkPutQueue::default();
        assert!(q.is_idle());
        q.stage(key("A"), EpicsValue::Long(1), PutWaiter::None);
        assert!(!q.is_idle(), "staged but not run");
        let (_, k, _) = issue(&q).expect("ready");
        assert!(!q.is_idle(), "in flight");
        q.finish(&k, written(false));
        assert!(q.is_idle());
        assert_eq!(q.completed_count(), 1);
    }

    /// Boundary: a value staged on a link that is then relinked to the SAME
    /// name, while the owner has not taken it. C's relink is
    /// `dbCaRemoveLink` + `dbCaAddLink`: the old `caLink` gets
    /// `CA_CLEAR_CHANNEL`, which the task services first and alone
    /// (`dbCa.c:1135-1138`), so the pending value is never written, and the
    /// new `caLink` starts with no pending value and `nNoWrite` 0.
    #[test]
    fn a_relink_drops_the_value_staged_through_the_old_link() {
        let q = LinkPutQueue::default();
        let old = crate::server::record::OpenLatch::default();
        let rx = q
            .stage(key_on("A", &old), EpicsValue::Long(1), PutWaiter::Notify)
            .expect("Async put yields a completion");
        q.stage(key_on("A", &old), EpicsValue::Long(2), PutWaiter::None);
        assert_eq!(coalesced(&q, &key_on("A", &old)), 1);
        let new = crate::server::record::OpenLatch::default();
        old.remove();

        assert!(issue(&q).is_none(), "the old link's value is dropped");
        assert!(q.is_idle());
        assert!(resolved(rx).unwrap_err().contains("superseded"));
        assert_eq!(coalesced(&q, &key_on("A", &new)), 0, "a new caLink");
        assert_eq!(q.coalesced_count(), 0);

        q.stage(key_on("A", &new), EpicsValue::Long(3), PutWaiter::None);
        let (_, _, value) = issue(&q).expect("the new link's value is sent");
        assert_eq!(value, EpicsValue::Long(3));
    }

    /// Boundary: the same relink while the old link has a write IN FLIGHT and
    /// a newer value staged behind it. The in-flight write is C's
    /// `ca_array_put` already issued; the value behind it is dropped.
    #[test]
    fn a_relink_drops_the_value_restaged_behind_a_write_in_flight() {
        let q = LinkPutQueue::default();
        let old = crate::server::record::OpenLatch::default();
        q.stage(key_on("A", &old), EpicsValue::Long(1), PutWaiter::None);
        let (_, k, first) = issue(&q).expect("ready");
        assert_eq!(first, EpicsValue::Long(1));
        let rx = q
            .stage(key_on("A", &old), EpicsValue::Long(2), PutWaiter::Notify)
            .expect("Async put yields a completion");
        old.remove();

        q.finish(&k, written(false));
        assert!(issue(&q).is_none(), "the restaged value is dropped");
        assert!(q.is_idle());
        assert!(resolved(rx).unwrap_err().contains("removed"));
    }
    /// Boundary: a record that an event and a CP link ask for again and again,
    /// for two chains, one behind a CA put that is never sent: it stays behind
    /// that chain alone, and behind none once the put is sent, or lost with its
    /// circuit.
    async fn a_record_asked_for_again_and_again_keeps_open_runs_alone(lost: bool) {
        #[derive(Default)]
        struct Far {
            /// Of `X`, whose put is not sent.
            connection: AtomicU64,
            sends: std::sync::Mutex<Option<tokio::sync::watch::Receiver<bool>>>,
        }
        impl Far {
            fn connection(&self) -> Option<NonZeroU64> {
                NonZeroU64::new(1 + self.connection.load(Ordering::Relaxed))
            }
        }
        #[async_trait::async_trait]
        impl super::super::LinkSet for Far {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                true
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            fn admit_put(
                &self,
                _: LinkRef<'_>,
            ) -> (super::super::PutAdmission, Option<NonZeroU64>) {
                (super::super::PutAdmission::Connected, self.connection())
            }
            async fn put_staged(
                &self,
                link: LinkRef<'_>,
                _: Option<&[u8]>,
                value: StagedValue,
            ) -> (LinkPutDone, Result<(), String>) {
                if link.name == b"X" {
                    let mut sends = self.sends.lock().unwrap().clone().unwrap();
                    let _ = sends.wait_for(|sends| *sends).await;
                }
                match value.take(LinkShape::default(), self.connection()) {
                    Ok(_) => (LinkPutDone::Callback, Ok(())),
                    Err(Unsent::ConnectionLost) => (LinkPutDone::NotIssued, Err("lost".into())),
                    Err(Unsent::Answer(done, answer)) => (done, answer),
                }
            }
        }
        const NAMES: [&str; 9] = [
            "FIRST", "PUTS_1", "WRITES_1", "SECOND", "PUTS_2", "WRITES_2", "EV", "R", "PUTS",
        ];
        const DB: &str = r#"
record(ao, "FIRST") { field(OUT, "X CA") field(FLNK, "PUTS_1") }
record(ao, "PUTS_1") { field(OUT, {pva:"Y"}) field(FLNK, "WRITES_1") }
record(calcout, "WRITES_1") { field(CALC, "1") field(OUT, "S.B NPP") field(FLNK, "EV") }
record(ao, "SECOND") { field(OUT, {pva:"Z"}) field(FLNK, "PUTS_2") }
record(ao, "PUTS_2") { field(OUT, {pva:"Z2"}) field(FLNK, "WRITES_2") }
record(calcout, "WRITES_2") { field(CALC, "2") field(OUT, "S.B NPP") field(FLNK, "EV") }
record(event, "EV") { field(VAL, "asks") }
record(calc, "S") { }
record(calc, "R") {
    field(SCAN, "Event") field(EVNT, "asks") field(INPA, "S.B CP")
    field(CALC, "VAL+1") field(FLNK, "PUTS")
}
record(ao, "PUTS") { field(OUT, {pva:"W"}) }"#;
        async fn until(what: &str, mut holds: impl FnMut() -> bool) {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !holds() {
                assert!(std::time::Instant::now() < deadline, "never: {what}");
                crate::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
            }
        }
        let lset = Arc::new(Far::default());
        let (sends, sent) = tokio::sync::watch::channel(false);
        *lset.sends.lock().unwrap() = Some(sent);
        let far = lset.clone();
        let ioc = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("ca", far.clone()).await;
                db.register_link_set("pva", far).await;
                Vec::new()
            })
            .db_string(DB, &HashMap::new())
            .unwrap()
            .build_ioc()
            .await
            .unwrap();
        let db = ioc.database().clone();
        assert!(ioc.run().await);
        let cells = NAMES.map(|name| db.get_record(name).unwrap());
        // The set as it stands, and the open runs of it.
        let kept = |kept: &KeptPuts| {
            let all = kept.runs.lock().as_ref().map_or(0, |runs| runs.0.len());
            let puts = kept.puts();
            let has = |i: &usize| {
                let run = &cells[*i].own_run.get().runs.0[0];
                puts.all().is_some_and(|runs| runs.has(run))
            };
            let open: Vec<_> = (0..NAMES.len()).filter(has).map(|i| NAMES[i]).collect();
            assert_eq!(open.len(), puts.all().map_or(0, |runs| runs.0.len()));
            (all, open)
        };
        let count = || db.get_pv("R").unwrap().to_f64().unwrap();
        for _ in 0..200 {
            for chain in ["FIRST", "SECOND"] {
                let before = count();
                db.process_record(chain).await.unwrap();
                until("R runs", || count() > before).await;
            }
            for cell in &cells {
                let left = &cell.chain_puts;
                for puts in [&cell.came_with, &left.cycle, &left.next] {
                    let (all, _) = kept(puts);
                    assert!(all <= 4, "{all} runs");
                }
            }
        }
        until("FIRST's is left", || {
            kept(&cells[7].came_with).1 == ["FIRST"]
        })
        .await;
        if lost {
            lset.connection.store(1, Ordering::Relaxed);
        }
        sends.send(true).unwrap();
        for (cell, name) in cells.iter().zip(NAMES) {
            let left = &cell.chain_puts;
            until(&format!("{name} is behind none"), || {
                [&cell.came_with, &left.cycle, &left.next]
                    .iter()
                    .all(|puts| kept(puts).1.is_empty())
                    && left.run.lock().is_none()
            })
            .await;
        }
    }

    #[epics_macros_rs::epics_test]
    async fn a_record_keeps_open_runs_alone_until_the_put_is_sent() {
        a_record_asked_for_again_and_again_keeps_open_runs_alone(false).await;
    }

    #[epics_macros_rs::epics_test]
    async fn a_record_keeps_open_runs_alone_until_the_circuit_ends() {
        a_record_asked_for_again_and_again_keeps_open_runs_alone(true).await;
    }

    /// Boundary: a put a calc link's `out` child makes goes through the
    /// child's own link, so a relink to another calc link drops the value
    /// staged behind the child's write in flight (`dbCa.c:1135-1138`).
    #[epics_macros_rs::epics_test]
    async fn a_relink_drops_the_value_a_calc_link_s_child_staged() {
        struct Held {
            sent: std::sync::Mutex<Vec<EpicsValue>>,
            entered: tokio::sync::Notify,
            gate: tokio::sync::Semaphore,
        }
        #[async_trait::async_trait]
        impl super::super::LinkSet for Held {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                true
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
            async fn put_value(
                &self,
                _: LinkRef<'_>,
                value: EpicsValue,
                _: LinkPutOp,
            ) -> Result<(), String> {
                self.sent.lock().unwrap().push(value);
                self.entered.notify_one();
                self.gate.acquire().await.unwrap().forget();
                Ok(())
            }
        }
        let lset = Arc::new(Held {
            sent: Default::default(),
            entered: Default::default(),
            gate: tokio::sync::Semaphore::new(0),
        });
        let held = lset.clone();
        let calc = r#"{calc:{expr:"VAL", out:{pva:"X"}}}"#;
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", held).await;
                Vec::new()
            })
            .db_string(
                &format!(r#"record(ao, "O") {{field(OUT, {calc})}}"#),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        for v in [1.0, 2.0] {
            db.put_pv_no_process("O.VAL", EpicsValue::Double(v))
                .await
                .unwrap();
            db.process_record("O").await.unwrap();
            if v == 1.0 {
                lset.entered.notified().await;
            }
        }
        db.put_pv_no_process("O.OUT", EpicsValue::String(calc.into()))
            .await
            .unwrap();
        lset.gate.add_permits(8);
        db.sync_external_link_puts().await;
        assert_eq!(*lset.sent.lock().unwrap(), [EpicsValue::Double(1.0)]);
    }

    /// Boundary: a calc link's child its lset leaves with no lset is removed
    /// as a field's link is, so the queue forgets the open staged for it.
    #[epics_macros_rs::epics_test]
    async fn a_calc_link_s_child_left_with_no_lset_retires_its_open() {
        struct NoLset;
        #[async_trait::async_trait]
        impl super::super::LinkSet for NoLset {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }
            fn open_link(
                &self,
                _: super::super::LinkHolder<'_>,
                _: LinkRef<'_>,
            ) -> super::super::LinkOpen {
                super::super::LinkOpen::NoLset
            }
            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }
        }
        let child = Arc::new(std::sync::Mutex::new(None));
        let seen = child.clone();
        let db = crate::server::ioc_builder::IocBuilder::new()
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", Arc::new(NoLset)).await;
                let rec = db.get_record("O").unwrap();
                let latch = {
                    let inst = rec.read();
                    let crate::server::record::ParsedLink::Calc(calc) =
                        &**inst.stored_link_shared("OUT").unwrap()
                    else {
                        unreachable!()
                    };
                    let external = calc.out.as_ref().unwrap().external().unwrap();
                    assert!(db.stage_external_link_open(external));
                    external.open.clone()
                };
                db.inner.link_puts.sync().await;
                *seen.lock().unwrap() = Some(latch);
                Vec::new()
            })
            .db_string(
                r#"record(ao, "O") {field(OUT, {calc:{expr:"VAL", out:{pva:"X"}}})}"#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let child = child.lock().unwrap().take().unwrap();
        assert!(child.is_removed());
        let inner = db.inner.link_puts.inner.lock();
        assert!(
            !inner
                .opens
                .keys()
                .any(|c| c.link.serial() == child.serial())
        );
    }
}
