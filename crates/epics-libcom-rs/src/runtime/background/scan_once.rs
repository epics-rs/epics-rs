//! `scanOnce` queue + worker — RTEMS-safe port of the `onceQ`/`scanOnce`/
//! `onceTask` machinery in `modules/database/src/ioc/db/dbScan.c`.
//!
//! # C parity
//!
//! C keeps a single bounded ring `onceQ` of `onceQueueSize == 1000` entries
//! (`dbScan.c:64-66`) drained by one dedicated `scanOnce` worker thread
//! (`dbScan.c:68`, `onceTaskId`). `scanOnce(prec)` / `scanOnceCallback`
//! (`dbScan.c:660-694`) pushes an entry and **returns immediately**
//! (`return !pushOK`, `dbScan.c:693`); the caller never blocks on record
//! processing. `onceTask` (`dbScan.c:696-726`) waits on `onceSem`, drains the
//! ring, and for each entry does `dbScanLock` / `dbProcess` / `dbScanUnlock`
//! (`dbScan.c:715-717`) plus an optional completion callback
//! (`dbScan.c:718-719`).
//!
//! The Rust port keeps that exact shape — and C's split of primitives with
//! it: the ring is guarded by an [`UnlistedPriorityInheritanceMutex`] because C guards
//! it with a PI primitive (`epicsRingBytesLockedCreate`,
//! `epicsRingBytes.c:58-65`, over `epicsSpin`, which is a
//! `PTHREAD_PRIO_INHERIT` mutex on Linux, `osdSpin.c:126`, and is not on
//! `epicsMutexShowAll`'s list), and the worker
//! sleeps on a separate [`Event`] because C signals a separate `onceSem`. A
//! `Mutex` + `Condvar` would fuse the two and leave every requester — a scan
//! thread, a device callback — blocking on a non-PI lock held by this
//! facility's own worker. A boxed closure carries the "lock + process this
//! record" tail the seam supplies later. No tokio-runtime dependency, so it
//! runs on RTEMS.
//!
//! ## Overflow hysteresis (`dbScan.c:672`, `:683-690`)
//!
//! A `static int newOverflow` latch makes C print the
//! `"scanOnce: Ring buffer overflow"` warning **once per overflow episode**:
//! the first full push logs and clears `newOverflow`; further full pushes only
//! bump `onceQOverruns` silently; the next *successful* push re-arms the latch.
//! We reproduce that latch exactly.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread::JoinHandle;

use super::facility::{run_facility_loop, run_isolated};
use crate::runtime::sync::{Event, UnlistedPriorityInheritanceMutex};
use crate::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority, WorkerLine};

/// A queued "process this record" tail. C stores `{prec, cb, usr}`
/// (`dbScan.c:664-668`); the Rust port boxes a closure that already captures
/// the record handle and completion callback.
pub type OnceCallback = Box<dyn FnOnce() + Send + 'static>;

/// Default ring capacity — C `onceQueueSize` (`dbScan.c:64`).
pub const DEFAULT_ONCE_QUEUE_SIZE: usize = 1000;

/// The `scanOnce` ring was full — C returns non-zero (`!pushOK`,
/// `dbScan.c:693`) and drops the request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScanOnceOverflow;

/// Requests in C's one FIFO order, and whether each holds a place on the
/// ring.
type Requests = VecDeque<(OnceCallback, bool)>;

/// What a drain thread waits on and ends by.
struct Worker {
    /// C `onceSem` (`dbScan.c:68`), the worker's wake-up event. One per
    /// worker, as C's `scanInit` creates one per `onceTask`: an [`Event`]
    /// binds its first waiter for good, so a restarted worker needs its own.
    wake: Event,
    /// What was queued when this one was stopped, which it runs before it
    /// ends.
    last: UnlistedPriorityInheritanceMutex<Requests>,
}

/// Who drains [`OnceState::queue`].
enum Drain {
    /// Nobody yet: the next request starts a worker.
    Idle,
    /// The only state with anything queued.
    Running(Arc<Worker>, JoinHandle<()>),
    /// Nobody, and requests are dropped: the queue is gone, or its worker was
    /// lost and no stop has been since.
    Shut,
}

struct OnceState {
    /// The ring's size, 0 until [`Self::fix_size`].
    capacity: usize,
    queue: Requests,
    /// The requests queued on the ring, the ones `capacity` bounds.
    on_ring: usize,
    /// C `epicsRingBytesHighWaterMark(onceQ)` — the deepest the ring has
    /// been since the last reset. `scanOnceQueueShow` reports it and
    /// `scanOnceQueueStatus(reset=1)` clears it (`dbScan.c:734-751`), so
    /// it has to be latched on the push rather than derived later.
    high_water: usize,
    /// C `onceQOverruns` — lifetime overflow count (`dbScan.c:67`).
    overflows: u64,
    /// C `static int newOverflow` latch (`dbScan.c:672`): `true` means the
    /// next overflow should log.
    new_overflow: bool,
    drain: Drain,
}

struct Inner {
    workers: WorkerLine,
    /// C `onceQ`, an `epicsRingBytesLocked` (`dbScan.c:778`) whose lock is an
    /// `epicsSpin`, so it is not on `epicsMutexShowAll`'s list.
    state: UnlistedPriorityInheritanceMutex<OnceState>,
}

impl Inner {
    /// The worker that drains the queue, started if there is none yet; `None`
    /// when requests are dropped.
    ///
    /// C creates `onceTask` in `scanInit` (`dbScan.c:771-780`), which
    /// `iocInit` calls AFTER `initPeriodic` has sized `nPeriodic` from the
    /// loaded `menuScan` — the thread's priority is
    /// `epicsThreadPriorityScanLow + nPeriodic` and cannot be chosen before
    /// the menu is known. The port's `BackgroundExecutor` is built long before
    /// any `.dbd` is loaded, so the thread is started at the first `scanOnce`
    /// request instead: still before any work can be lost, and by then the
    /// record system has frozen the menu and pushed the count down with
    /// [`set_periodic_scan_band_count`].
    ///
    /// Under the lock the request is queued with, so that a stop finds either
    /// both or neither.
    fn worker(self: &Arc<Self>, st: &mut OnceState) -> Option<Arc<Worker>> {
        match &st.drain {
            Drain::Running(worker, _) => return Some(Arc::clone(worker)),
            Drain::Shut => return None,
            Drain::Idle => {}
        }
        st.fix_size();
        let worker = Arc::new(Worker {
            wake: Event::new(),
            last: UnlistedPriorityInheritanceMutex::new(VecDeque::new()),
        });
        let (inner, me) = (Arc::clone(self), Arc::clone(&worker));
        // Losing this thread stops every FLNK/scanOnce tail in the IOC while
        // records still accept writes — the same silent half-IOC whether the
        // loss happens later (`run_facility_loop`) or at creation
        // (`MandatoryThread`).
        let thread = MandatoryThread::new(
            // dbScan.c:779 — thread name "scanOnce".
            "scanOnce",
            // dbScan.c:772 — priority `epicsThreadPriorityScanLow +
            // nPeriodic`, so scanOnce preempts every periodic scan thread:
            // 60 + 7 = 67 with base's own menu. Measured on the C IOC on
            // RTEMS 6: scanOnce OSIPRI 67.
            scan_once_priority(),
            // dbScan.c:773 — `opts.stackSize = epicsThreadStackBig`.
            StackSizeClass::Big,
        )
        .spawn(self.workers.worker(move || {
            // C `onceTask` registers before it signals `startStopEvent`
            // and removes on the way out (`dbScan.c:698`, `:724`).
            // Unbounded: the loop's normal state is parked on `onceSem`
            // with nothing queued, which is not a fault and has no
            // deadline to miss.
            let _watched = crate::runtime::taskwd::taskwd_insert(
                "scanOnce",
                crate::runtime::taskwd::CheckIn::Unbounded,
                None,
            );
            run_facility_loop(
                FACILITY,
                || once_loop(&inner, &me),
                || {
                    let mut st = inner.state.lock();
                    let lost = st.is_drained_by(&me).then(|| st.set_drain(Drain::Shut));
                    drop(st);
                    drop(lost);
                },
            );
        }));
        st.drain = Drain::Running(Arc::clone(&worker), thread);
        Some(worker)
    }

    /// End the worker there is, and wait for it unless one is asking.
    fn end_worker(&self, to: Drain) {
        let stopped = self.state.lock().set_drain(to);
        if let Some((worker, thread)) = stopped {
            worker.wake.wake();
            let _ = self.workers.join(thread);
        }
    }

    /// Port of `scanOnceCallback` (`dbScan.c:670-694`); `name` is the
    /// record's, for the overflow line C prints from `precord->name`.
    fn scan_once(self: &Arc<Self>, name: &str, cb: OnceCallback) -> Result<(), ScanOnceOverflow> {
        let mut st = self.state.lock();
        let Some(worker) = self.worker(&mut st) else {
            // Not an overflow, so not reported as one.
            drop(st);
            trace_dropped();
            return Ok(());
        };
        let mut report = false;
        let result = if st.on_ring >= st.capacity {
            // dbScan.c:682-687 — ring full: log once per episode, then count.
            report = st.new_overflow;
            st.new_overflow = false; // dbScan.c:686
            st.overflows += 1; // dbScan.c:687
            Err(ScanOnceOverflow)
        } else {
            st.new_overflow = true; // dbScan.c:689 — re-arm on a good push.
            st.push(cb, true);
            Ok(())
        };
        drop(st);
        if report {
            crate::runtime::log::errlog_vprintf(format_args!(
                "{name} : {} scanOnce: Ring buffer overflow\n",
                crate::runtime::log::erl_warning()
            ));
        }
        // dbScan.c:691 — `epicsEventSignal(onceSem)` is issued unconditionally,
        // outside the push success/failure branch.
        worker.wake.signal();
        result
    }

    /// [`Self::scan_once`] for a caller that queues a record at most once
    /// until its tail starts, so these requests are bounded by the record
    /// count and never refused. C counts them against `onceQueueSize`.
    fn scan_once_record(self: &Arc<Self>, cb: OnceCallback) {
        let mut st = self.state.lock();
        let Some(worker) = self.worker(&mut st) else {
            drop(st);
            trace_dropped();
            return;
        };
        st.push(cb, false);
        drop(st);
        worker.wake.signal();
    }

    /// Port of `scanOnceQueueStatus` (`dbScan.c:734-751`).
    ///
    /// A reset leaves the mark at the entries still queued, not at zero:
    /// `dbScan.c:752` calls `epicsRingBytesResetHighWaterMark`, which is
    /// `highWaterMark = used` (`epicsRingBytes.c:242-251`). The mark is the
    /// deepest the ring has been *since the reset*, and the ring is already
    /// that deep when the reset happens.
    fn stats(&self, reset: bool) -> ScanOnceQueueStats {
        let mut st = self.state.lock();
        let out = ScanOnceQueueStats {
            size: st.capacity,
            num_used: st.on_ring,
            max_used: st.high_water,
            num_overflow: st.overflows,
        };
        if reset {
            st.high_water = st.on_ring;
        }
        out
    }
}

impl OnceState {
    /// Take the configured size, unless the ring has one: C `initOnce` reads
    /// `onceQueueSize` where it creates the ring (`dbScan.c:774`).
    fn fix_size(&mut self) {
        if self.capacity == 0 {
            self.capacity = CONFIGURED_ONCE_QUEUE_SIZE.load(Ordering::Relaxed);
        }
    }

    fn push(&mut self, cb: OnceCallback, on_ring: bool) {
        self.queue.push_back((cb, on_ring));
        if on_ring {
            self.on_ring += 1;
            self.high_water = self.high_water.max(self.on_ring);
        }
    }

    fn pop(&mut self) -> Option<OnceCallback> {
        let (cb, on_ring) = self.queue.pop_front()?;
        self.on_ring -= usize::from(on_ring);
        Some(cb)
    }

    /// The one way out of [`Drain::Running`]: what is queued goes with the
    /// worker, which runs it before it ends unless it was lost. What comes
    /// after is not its own.
    fn set_drain(&mut self, to: Drain) -> Option<(Arc<Worker>, JoinHandle<()>)> {
        let Drain::Running(worker, thread) = std::mem::replace(&mut self.drain, to) else {
            return None;
        };
        self.on_ring = 0;
        *worker.last.lock() = std::mem::take(&mut self.queue);
        Some((worker, thread))
    }

    fn is_drained_by(&self, worker: &Arc<Worker>) -> bool {
        matches!(&self.drain, Drain::Running(w, _) if Arc::ptr_eq(w, worker))
    }
}

fn trace_dropped() {
    tracing::trace!(
        target: "epics_base_rs::runtime::scan_once",
        "scanOnce dropped: its queue is gone or its worker was lost"
    );
}

/// What this facility is called when it has to report something about itself.
const FACILITY: &str = "scanOnce worker";

/// How many periodic scan rates the record system has when nobody has said
/// otherwise — the seven of base's own `menuScan.dbd`.
///
/// The real count is C's `nPeriodic`, and it is site data: `initPeriodic`
/// sizes it from the loaded `menuScan` (`dbScan.c:866`), so an IOC that ships
/// its own menu has as many rates as it declared. This crate is *below* the
/// record system and cannot read the menu itself, so the owner of the menu
/// pushes the count down with [`set_periodic_scan_band_count`] when it freezes
/// the table. Until then this is the answer, which is the right one for every
/// IOC that does not override the menu.
pub const DEFAULT_PERIODIC_SCAN_BAND_COUNT: usize = 7;

static PERIODIC_SCAN_BAND_COUNT: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(DEFAULT_PERIODIC_SCAN_BAND_COUNT);

/// Tell the scanOnce facility how many periodic scan rates the loaded
/// `menuScan` has, so its worker lands one band above the fastest of them.
///
/// The single caller is the owner of the menu — `epics-base-rs`'s
/// `server::record::menu_scan`, at the moment it freezes the table, which is
/// C's `initPeriodic` moment. It has to be called before the worker thread
/// starts, and it is: the worker is not spawned until the first `scanOnce`
/// request, and C likewise creates its `onceTask` in `scanInit`, after
/// `initPeriodic` and before any record can call `scanOnce`.
pub fn set_periodic_scan_band_count(n: usize) {
    PERIODIC_SCAN_BAND_COUNT.store(n, std::sync::atomic::Ordering::Relaxed);
}

/// The scanOnce worker's EPICS band — `epicsThreadPriorityScanLow +
/// nPeriodic` (`dbScan.c:772`). With base's own menu that is 60 + 7 = 67:
/// scanOnce preempts every periodic scan thread, as in C.
fn scan_once_priority() -> ThreadPriority {
    let n = PERIODIC_SCAN_BAND_COUNT.load(std::sync::atomic::Ordering::Relaxed);
    ThreadPriority::Custom(
        ThreadPriority::ScanLow
            .value()
            .saturating_add(u32::try_from(n).unwrap_or(u32::MAX)),
    )
}

/// Port of `onceTask` (`dbScan.c:696-726`): wait on the wake event, drain the
/// ring, run each queued tail.
fn once_loop(inner: &Inner, me: &Arc<Worker>) {
    let parked = me.wake.waiter();
    loop {
        let next = {
            let mut st = inner.state.lock();
            if !st.is_drained_by(me) {
                break;
            }
            st.pop()
        };
        match next {
            // dbScan.c:715-719 — the queued tail owns lock/dbProcess/unlock/cb.
            Some(cb) => {
                run_isolated(FACILITY, cb);
            }
            None => parked.wait_until(|| {
                let st = inner.state.lock();
                !st.queue.is_empty() || !st.is_drained_by(me)
            }),
        }
    }
    // Stopped with entries left drains them first, as in C.
    let last = std::mem::take(&mut *me.last.lock());
    for (cb, _) in last {
        run_isolated(FACILITY, cb);
    }
}

/// Cheap, clonable submission side of a [`ScanOnceQueue`] — the seam route the
/// FLNK/scanOnce chain hands records into.
#[derive(Clone)]
pub struct ScanOnceHandle {
    inner: Arc<Inner>,
}

impl ScanOnceHandle {
    /// Enqueue `cb` for one-shot processing of record `name` and return
    /// immediately. `Err` on a full ring (the request is dropped, as in C).
    /// Port of `scanOnce` (`dbScan.c:660`).
    pub fn scan_once(&self, name: &str, cb: OnceCallback) -> Result<(), ScanOnceOverflow> {
        self.inner.scan_once(name, cb)
    }

    /// Lifetime overflow count — C `onceQOverruns` (`dbScan.c:67`).
    pub fn overflow_count(&self) -> u64 {
        self.inner.state.lock().overflows
    }

    /// C `scanOnceQueueStatus` (`dbScan.c:734-751`).
    pub fn stats(&self, reset: bool) -> ScanOnceQueueStats {
        self.inner.stats(reset)
    }
}

/// The `scanOnce` ring as `scanOnceQueueShow` prints it — C
/// `scanOnceQueueStats` (`dbScan.h`). A record's own request
/// ([`ScanOnceQueue::scan_once_record`]) is not on the ring and not counted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScanOnceQueueStats {
    /// Ring capacity — C `stats.size`; 0 until it is fixed, see
    /// [`ScanOnceQueue::new`].
    pub size: usize,
    /// Entries queued right now — C `stats.numUsed`.
    pub num_used: usize,
    /// Deepest the ring has been since the last reset — C `stats.maxUsed`.
    pub max_used: usize,
    /// Lifetime overflow count — C `stats.numOverflow` (`onceQOverruns`).
    pub num_overflow: u64,
}

/// The capacity [`ScanOnceQueue::fix_size`] takes — C's `onceQueueSize`
/// file-static (`dbScan.c:64`), which `scanOnceSetQueueSize` writes and
/// `initOnce` reads when it creates the ring (`dbScan.c:774`).
static CONFIGURED_ONCE_QUEUE_SIZE: AtomicUsize = AtomicUsize::new(DEFAULT_ONCE_QUEUE_SIZE);

/// C `scanOnceSetQueueSize` (`dbScan.c:728-732`), which is the bare
/// assignment `onceQueueSize = size` — it validates nothing and reports
/// nothing. Clamped to at least 1 here so the ring is always usable.
pub fn set_queue_size(size: usize) {
    CONFIGURED_ONCE_QUEUE_SIZE.store(size.max(1), Ordering::Relaxed);
}

/// The `scanOnce` facility: one bounded ring drained by one worker thread.
///
/// Dropping it stops and joins the worker.
pub struct ScanOnceQueue {
    inner: Arc<Inner>,
}

impl ScanOnceQueue {
    /// Build with C's `onceQueueSize` (`dbScan.c:64`), read when
    /// `iocInit` arms the callback bands or the first worker starts.
    pub fn new() -> Self {
        Self::build(0)
    }

    /// Build with an explicit ring capacity (clamped to at least 1).
    pub fn with_capacity(capacity: usize) -> Self {
        Self::build(capacity.max(1))
    }

    fn build(capacity: usize) -> Self {
        let inner = Arc::new(Inner {
            workers: WorkerLine::new(),
            state: UnlistedPriorityInheritanceMutex::new(OnceState {
                capacity,
                queue: VecDeque::new(),
                on_ring: 0,
                high_water: 0,
                overflows: 0,
                new_overflow: true,
                drain: Drain::Idle,
            }),
        });
        ScanOnceQueue { inner }
    }

    /// Fix the ring's size at what `scanOnceSetQueueSize` left. The first
    /// worker's start does it too, where no `iocInit` came before.
    pub(crate) fn fix_size(&self) {
        self.inner.state.lock().fix_size();
    }

    /// Create the drain thread now — C `initOnce` (`dbScan.c:768-780`), which
    /// `scanInit` calls once the `menuScan` count is known and before it
    /// spawns the periodic threads (`dbScan.c:201-205`).
    ///
    /// The worker otherwise appears at the first `scanOnce`, which is late
    /// enough that an IOC that has never run a one-shot has no `scanOnce`
    /// thread where C always does — visible in `taskwdShow`, and it defers
    /// C's fail-at-init contract for a thread that cannot be created. Calling
    /// this at the port's own `scanInit` is what removes the difference; it
    /// stays idempotent, so the lazy path is still the safety net for a
    /// `scanOnce` that arrives before any IOC init.
    pub fn start(&self) {
        self.inner.worker(&mut self.inner.state.lock());
    }

    /// A cheap, clonable submission handle (see [`ScanOnceHandle`]).
    pub fn handle(&self) -> ScanOnceHandle {
        ScanOnceHandle {
            inner: Arc::clone(&self.inner),
        }
    }

    /// Enqueue `cb` for one-shot processing — convenience wrapper over
    /// [`ScanOnceHandle::scan_once`].
    pub fn scan_once(&self, name: &str, cb: OnceCallback) -> Result<(), ScanOnceOverflow> {
        self.inner.scan_once(name, cb)
    }

    /// Enqueue a record's one-shot process, in order with
    /// [`Self::scan_once`] but never refused. The caller queues each record
    /// at most once until its `cb` starts; that is the bound the ring's
    /// capacity gives the other requests.
    pub fn scan_once_record(&self, cb: OnceCallback) {
        self.inner.scan_once_record(cb)
    }

    /// Lifetime overflow count — C `onceQOverruns` (`dbScan.c:67`).
    pub fn overflow_count(&self) -> u64 {
        self.inner.state.lock().overflows
    }

    /// C `scanOnceQueueStatus` (`dbScan.c:734-751`): sample the ring and,
    /// when `reset` is set, clear the high-water mark.
    pub fn stats(&self, reset: bool) -> ScanOnceQueueStats {
        self.inner.stats(reset)
    }

    /// C `scanStop`'s last step (`dbScan.c:178-180`): the worker drains what
    /// is queued, exits and is joined. The next request starts a new one, as
    /// C's next `scanInit` creates a new `onceTask`. From a tail on the
    /// worker itself it is not joined: it exits after that tail and what is
    /// queued behind it. A worker stopped before is not waited for, as C's
    /// second `scanStop` waits for nothing.
    ///
    /// The queue is every database's in the process, so a request made while
    /// this waits is taken, and may run before what the old worker has left.
    /// A database that refuses its own must do so before this is called.
    pub fn stop(&self) {
        self.inner.end_worker(Drain::Idle);
    }
}

impl Default for ScanOnceQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for ScanOnceQueue {
    fn drop(&mut self) {
        self.inner.end_worker(Drain::Shut);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::mpsc;
    use std::time::Duration;

    const T: Duration = Duration::from_secs(5);

    /// Wait until a stop has taken the worker out.
    fn wait_until_stopped(q: &ScanOnceQueue) {
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while matches!(q.inner.state.lock().drain, Drain::Running(..)) {
            assert!(std::time::Instant::now() < deadline, "never stopped");
            std::thread::yield_now();
        }
    }

    /// `dbScan.c:772` — scanOnce runs at `ScanLow + nPeriodic`, above every
    /// periodic scan thread. Measured on the C IOC on RTEMS 6 as OSIPRI 67
    /// with base's own seven-rate menu, which is what an IOC that overrides
    /// nothing has.
    #[test]
    fn scan_once_band_is_scanlow_plus_n_periodic() {
        assert_eq!(
            scan_once_priority().value(),
            ThreadPriority::ScanLow.value() + DEFAULT_PERIODIC_SCAN_BAND_COUNT as u32
        );
        assert_eq!(scan_once_priority().value(), 67);
    }

    /// A site menu with a different number of rates moves the band with it —
    /// C computes `nPeriodic` from the loaded menu, so an IOC with ten rates
    /// runs scanOnce at 70, still one band above its fastest scan thread.
    #[test]
    fn a_site_menu_moves_the_band_with_its_rate_count() {
        set_periodic_scan_band_count(10);
        assert_eq!(scan_once_priority().value(), 70);
        set_periodic_scan_band_count(DEFAULT_PERIODIC_SCAN_BAND_COUNT);
        assert_eq!(scan_once_priority().value(), 67);
    }

    /// C lists no lock of scanOnce's: `onceQ`'s is an `epicsSpin` and
    /// `onceSem` is an event. Holds after the worker has started too.
    #[test]
    fn scan_once_puts_nothing_on_the_mutex_list() {
        let q = ScanOnceQueue::new();
        let (tx, rx) = mpsc::channel();
        q.scan_once("REC", Box::new(move || tx.send(()).unwrap()))
            .unwrap();
        rx.recv_timeout(T).unwrap();
        let listed: Vec<_> = crate::runtime::sync::mutex_report(false)
            .shown
            .into_iter()
            .filter(|e| e.file().ends_with("scan_once.rs"))
            .collect();
        assert!(listed.is_empty(), "{listed:?}");
    }

    /// Boundary: a queued tail that panics. `dbProcess` runs inside it, so
    /// before this one bad record stopped every FLNK and every `scanOnce` in
    /// the IOC, with nothing said.
    #[test]
    fn a_panicking_tail_does_not_stop_the_worker() {
        let q = ScanOnceQueue::new();
        q.scan_once("REC", Box::new(|| panic!("a scanOnce tail panicked")))
            .expect("enqueue the panicking tail");

        let (tx, rx) = mpsc::channel();
        q.scan_once("REC", Box::new(move || tx.send(7u32).unwrap()))
            .expect("enqueue the next tail");
        assert_eq!(
            rx.recv_timeout(T).unwrap(),
            7,
            "the tail after a panicking one never ran: the worker died with it"
        );
    }

    #[test]
    fn enqueue_returns_immediately_and_worker_drains() {
        let q = ScanOnceQueue::new();
        let (tx, rx) = mpsc::channel();
        // Non-blocking by construction: this returns before the worker runs.
        q.scan_once("REC", Box::new(move || tx.send(7u32).unwrap()))
            .unwrap();
        assert_eq!(rx.recv_timeout(T).unwrap(), 7);
    }

    /// `initOnce` reads the size where it creates the ring (`dbScan.c:774`),
    /// not where the queue is built; a later worker does not read it again.
    #[test]
    fn the_first_worker_fixes_the_size() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let q = ScanOnceQueue::new();
        set_queue_size(7);
        assert_eq!(q.stats(false).size, 0);
        q.start();
        assert_eq!(q.stats(false).size, 7);
        set_queue_size(9);
        q.stop();
        q.start();
        assert_eq!(q.stats(false).size, 7);
    }

    #[test]
    fn overflow_latches_and_counts() {
        // Boundary: capacity-1 ring, worker pinned busy → second live entry
        // fills the ring, third overflows (dbScan.c:682).
        let q = ScanOnceQueue::with_capacity(1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();

        // Worker picks this up and blocks inside it; ring is empty again.
        q.scan_once(
            "REC",
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();

        let capture = crate::runtime::log::ErrlogCapture::start();

        // Fill the single ring slot (worker is busy).
        q.scan_once("REC", Box::new(|| {})).unwrap();
        // Ring full → overflow, request dropped.
        assert_eq!(q.scan_once("OVF1", Box::new(|| {})), Err(ScanOnceOverflow));
        assert_eq!(q.scan_once("OVF2", Box::new(|| {})), Err(ScanOnceOverflow));
        assert_eq!(q.overflow_count(), 2);

        // dbScan.c:688: the first overflow of the episode only, by name.
        let heard: Vec<String> = capture
            .finish()
            .into_iter()
            .filter(|m| m.contains("scanOnce"))
            .collect();
        assert_eq!(heard, ["OVF1 : WARNING scanOnce: Ring buffer overflow\n"]);

        gate_tx.send(()).unwrap(); // release the worker so it can drain.
    }

    /// C `scanStop` (`dbScan.c:178-180`): the tails queued before the stop
    /// have run when it returns, and the next request starts a new worker,
    /// as the next `scanInit` creates a new `onceTask`.
    #[test]
    fn stop_runs_the_queued_tails_joins_and_the_next_request_restarts() {
        let q = ScanOnceQueue::new();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        q.scan_once("REC", Box::new(move || gate_rx.recv().unwrap()))
            .unwrap();
        let ran = Arc::new(AtomicBool::new(false));
        let r = Arc::clone(&ran);
        q.scan_once("REC", Box::new(move || r.store(true, Ordering::SeqCst)))
            .unwrap();
        std::thread::scope(|s| {
            let gate = gate_tx;
            let stop = s.spawn(|| {
                q.stop();
                ran.load(Ordering::SeqCst)
            });
            wait_until_stopped(&q);
            gate.send(()).unwrap();
            assert!(
                stop.join().unwrap(),
                "stop returned before the queue drained"
            );
        });

        let (tx, rx) = mpsc::channel();
        q.scan_once("REC", Box::new(move || tx.send(7u32).unwrap()))
            .unwrap();
        assert_eq!(rx.recv_timeout(T).unwrap(), 7);
    }

    /// Boundary: a tail on the worker ends the IOC. The stop cannot join its
    /// caller, so it returns and the worker exits after the tail.
    #[test]
    fn stop_from_a_tail_on_the_worker_returns() {
        let q = Arc::new(ScanOnceQueue::new());
        let (tx, rx) = mpsc::channel();
        let me = Arc::clone(&q);
        q.scan_once(
            "REC",
            Box::new(move || {
                me.stop();
                tx.send(()).unwrap();
            }),
        )
        .unwrap();
        rx.recv_timeout(T).expect("stop on the worker returned");
    }

    /// Boundary: the first request and a stop at the same moment. Whichever
    /// is first, the request runs: the stop waits for it or stops nothing.
    #[test]
    fn a_first_request_beside_a_stop_runs() {
        for i in 0..2000 {
            let q = ScanOnceQueue::new();
            let (tx, rx) = mpsc::channel();
            let both = std::sync::Barrier::new(2);
            std::thread::scope(|s| {
                s.spawn(|| {
                    both.wait();
                    q.stop();
                });
                both.wait();
                q.scan_once_record(Box::new(move || tx.send(()).unwrap()));
            });
            assert_eq!(
                rx.recv_timeout(fact_budget::FACT_BUDGET),
                Ok(()),
                "round {i}"
            );
        }
    }

    /// Boundary: a request while a stop still waits for its worker, as from
    /// an IOC built meanwhile. A new worker runs it, and a second stop ends
    /// that one without waiting for the first.
    #[test]
    fn a_request_beside_a_waiting_stop_runs() {
        const BUDGET: Duration = fact_budget::FACT_BUDGET;
        let q = ScanOnceQueue::new();
        let (go, wait) = mpsc::channel::<()>();
        q.scan_once_record(Box::new(move || {
            let _ = wait.recv();
        }));
        std::thread::scope(|s| {
            // Released however this ends.
            let _held = go;
            s.spawn(|| q.stop());
            wait_until_stopped(&q);
            let (tx, rx) = mpsc::channel();
            let ran = tx.clone();
            q.scan_once_record(Box::new(move || ran.send("ran").unwrap()));
            assert_eq!(rx.recv_timeout(BUDGET), Ok("ran"));
            let q = &q;
            s.spawn(move || {
                q.stop();
                let _ = tx.send("stopped");
            });
            assert_eq!(rx.recv_timeout(BUDGET), Ok("stopped"));
        });
    }

    /// Boundary: the worker itself is lost. What was queued goes with it, and
    /// requests are dropped until a stop, after which a new worker runs them.
    #[test]
    fn a_lost_worker_takes_its_queue_along() {
        struct PanicsAgain;
        impl Drop for PanicsAgain {
            fn drop(&mut self) {
                panic!("the panic's own payload panicked");
            }
        }
        let q = ScanOnceQueue::new();
        let (go, wait) = mpsc::channel::<()>();
        q.scan_once(
            "REC",
            Box::new(move || {
                let _ = wait.recv();
                std::panic::panic_any(PanicsAgain);
            }),
        )
        .unwrap();
        let (tx, rx) = mpsc::channel::<()>();
        q.scan_once("REC", Box::new(move || tx.send(()).unwrap()))
            .unwrap();
        go.send(()).unwrap();
        assert_eq!(
            rx.recv_timeout(fact_budget::FACT_BUDGET),
            Err(mpsc::RecvTimeoutError::Disconnected)
        );
        assert_eq!(q.stats(false).num_used, 0);
        let (tx, rx) = mpsc::channel::<()>();
        q.scan_once_record(Box::new(move || tx.send(()).unwrap()));
        assert_eq!(rx.try_recv(), Err(mpsc::TryRecvError::Disconnected));

        q.stop();
        let (tx, rx) = mpsc::channel();
        q.scan_once_record(Box::new(move || tx.send(()).unwrap()));
        assert_eq!(rx.recv_timeout(fact_budget::FACT_BUDGET), Ok(()));
    }

    /// Boundary: a request while the tail that stopped the queue still runs,
    /// as from a rebuild it waits for. A fresh worker runs it, and the
    /// stopped one runs what was queued behind the tail and ends.
    #[test]
    fn a_tail_that_stopped_the_queue_waits_for_a_later_request() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        fn workers() -> usize {
            let n = std::cell::Cell::new(0);
            crate::runtime::taskwd::taskwd_show(1, &|line| {
                n.set(n.get() + usize::from(line.starts_with("scanOnce")));
            });
            n.get()
        }
        const BUDGET: Duration = fact_budget::FACT_BUDGET;
        let q = Arc::new(ScanOnceQueue::new());
        let (tx, rx) = mpsc::channel();
        let (go, wait) = mpsc::channel::<()>();
        let (me, from_tail) = (Arc::clone(&q), tx.clone());
        q.scan_once(
            "REC",
            Box::new(move || {
                let _ = wait.recv();
                me.stop();
                let (ran, later) = mpsc::channel();
                me.scan_once("REC", Box::new(move || ran.send(()).unwrap()))
                    .unwrap();
                let ran = later.recv_timeout(BUDGET).is_ok();
                from_tail.send(("the later request", ran)).unwrap();
            }),
        )
        .unwrap();
        q.scan_once(
            "REC",
            Box::new(move || tx.send(("behind the tail", true)).unwrap()),
        )
        .unwrap();
        go.send(()).unwrap();
        assert_eq!(rx.recv(), Ok(("the later request", true)));
        assert_eq!(rx.recv_timeout(BUDGET), Ok(("behind the tail", true)));
        let deadline = crate::runtime::time::deadline_from_now(BUDGET);
        while workers() != 1 {
            assert!(
                std::time::Instant::now() < deadline,
                "{} workers left",
                workers()
            );
            std::thread::yield_now();
        }
    }

    /// Boundary: that later request holds the new worker until the tail
    /// returns, and the tail stops the queue once more before it does.
    #[test]
    fn a_tail_stops_the_worker_started_after_it_stopped_its_own() {
        let q = Arc::new(ScanOnceQueue::new());
        let (tx, rx) = mpsc::channel();
        let me = Arc::clone(&q);
        q.scan_once(
            "REC",
            Box::new(move || {
                let (_until_it_returns, returned) = mpsc::channel::<()>();
                let (begun, runs) = mpsc::channel();
                me.stop();
                me.scan_once(
                    "REC",
                    Box::new(move || {
                        begun.send(()).unwrap();
                        let _ = returned.recv();
                    }),
                )
                .unwrap();
                runs.recv().unwrap();
                me.stop();
                tx.send(()).unwrap();
            }),
        )
        .unwrap();
        rx.recv_timeout(T).expect("the second stop returned");
    }

    /// As above for the last handle: the drop returns to its tail, and what
    /// is queued behind that still runs, as at a drop from elsewhere.
    #[test]
    fn a_tail_drops_its_own_queue() {
        let q = Arc::new(ScanOnceQueue::new());
        let (tx, rx) = mpsc::channel();
        let (go, wait) = mpsc::channel::<()>();
        let (me, dropped) = (Arc::clone(&q), tx.clone());
        q.scan_once(
            "REC",
            Box::new(move || {
                let _ = wait.recv();
                drop(me);
                dropped.send("dropped").unwrap();
            }),
        )
        .unwrap();
        q.scan_once("REC", Box::new(move || tx.send("behind it").unwrap()))
            .unwrap();
        drop(q);
        go.send(()).unwrap();
        assert_eq!(rx.recv_timeout(T), Ok("dropped"));
        assert_eq!(rx.recv_timeout(T), Ok("behind it"));
    }

    #[test]
    fn scan_once_after_shutdown_is_silent_noop() {
        // Boundary: a ScanOnceHandle that outlives the queue must get Ok(())
        // and the tail must never run — not a spurious overflow error.
        let q = ScanOnceQueue::new();
        let h = q.handle();
        drop(q); // closes it, joins the worker.

        let ran = Arc::new(AtomicBool::new(false));
        let r = Arc::clone(&ran);
        let res = h.scan_once("REC", Box::new(move || r.store(true, Ordering::SeqCst)));
        assert_eq!(res, Ok(())); // silent no-op, not Err(ScanOnceOverflow).
        assert!(
            !ran.load(Ordering::SeqCst),
            "scanOnce tail ran after shutdown; it must be dropped, not processed"
        );
        assert_eq!(h.overflow_count(), 0); // a shutdown drop is not an overflow.
    }

    /// The two boundaries of a high-water reset on a live ring: the entries
    /// still queued stay counted, and the mark comes back to that count rather
    /// than to zero — `dbScan.c:752` resets through
    /// `epicsRingBytesResetHighWaterMark`, which is `highWaterMark = used`
    /// (`epicsRingBytes.c:242-251`). A drained ring is the special case where
    /// the two readings agree, so it cannot tell the behaviours apart.
    ///
    /// The first `scanOnce` starts the worker, so it is held inside a callback
    /// to keep the ring still; a SCHED_FIFO worker otherwise drains it first.
    #[test]
    fn a_high_water_reset_comes_back_to_the_entries_still_queued() {
        let q = ScanOnceQueue::with_capacity(8);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        q.scan_once(
            "REC",
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();
        for _ in 0..5 {
            q.scan_once("REC", Box::new(|| {})).unwrap();
        }
        let st = q.stats(true);
        assert_eq!(
            (st.num_used, st.max_used),
            (5, 5),
            "the row reports the mark the reset is about to drop"
        );
        let st = q.stats(false);
        assert_eq!(st.num_used, 5, "the reset dropped the entries' count");
        assert_eq!(
            st.max_used, 5,
            "the reset put the mark below the entries already queued"
        );
        gate_tx.send(()).unwrap();
    }

    /// Record requests past the ring's capacity are all taken, leave the
    /// ring's one place free, are not shown as ring entries, and run in
    /// order with the ring's.
    #[test]
    fn record_requests_take_no_place_on_the_ring_and_keep_its_order() {
        let q = ScanOnceQueue::with_capacity(1);
        let (started_tx, started_rx) = mpsc::channel();
        let (gate_tx, gate_rx) = mpsc::channel::<()>();
        q.scan_once(
            "REC",
            Box::new(move || {
                started_tx.send(()).unwrap();
                gate_rx.recv().unwrap();
            }),
        )
        .unwrap();
        started_rx.recv_timeout(T).unwrap();
        let (ran_tx, ran) = mpsc::channel();
        for i in 0..3 {
            let ran_tx = ran_tx.clone();
            q.scan_once_record(Box::new(move || ran_tx.send(i).unwrap()));
        }
        q.scan_once("REC", Box::new(move || ran_tx.send(3).unwrap()))
            .expect("the record requests took the ring's place");
        let st = q.stats(false);
        assert_eq!((st.num_used, st.max_used), (1, 1));
        gate_tx.send(()).unwrap();
        let order: Vec<i32> = (0..4).map(|_| ran.recv_timeout(T).unwrap()).collect();
        assert_eq!(order, [0, 1, 2, 3]);
    }
}
