//! Where a gateway matches names against its pvlist.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::WORKER_BAND;

use crate::pvlist::{PolicyHost, PvList, PvListMatch};

// Not at `HELPER_BAND`: a long pvlist's match holds its thread for long.
#[cfg(all(feature = "ca-gateway", tokio_backend))]
static CA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("caGwPvlist", WORKER_BAND, 1);

#[cfg(feature = "pva-gateway")]
static PVA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("pvaGwPvlist", WORKER_BAND, 1);

#[cfg(feature = "pva-gateway")]
static PVA_SEARCHES: std::sync::LazyLock<parking_lot::Mutex<Backlog>> =
    std::sync::LazyLock::new(Default::default);

/// How many bytes of searches may wait on a lane ([`Undecided::bytes`]):
/// past it, a search of a name the pvlist has not decided is answered "not
/// found" and leaves nothing behind, as p4p's search thread, matching as it
/// reads, takes no more datagrams while it matches.
#[cfg(feature = "pva-gateway")]
pub(crate) const SEARCH_BACKLOG_BYTES: usize = 4 << 20;

/// A gateway's pvlist matches, one at a time on a thread of their own, so a
/// long pvlist never holds the threads that read search datagrams, and each
/// pattern's regex cache stays on the one thread that uses it. A name the
/// pvlist has decided already is answered at once, without the thread: the
/// search responder answers on the spot only what is ready.
#[derive(Clone, Copy)]
pub(crate) struct MatchLane(&'static OffloadPool);

impl MatchLane {
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) fn ca_gateway() -> Self {
        Self(&CA_GATEWAY)
    }

    #[cfg(feature = "pva-gateway")]
    pub(crate) fn pva_gateway() -> Self {
        Self(&PVA_GATEWAY)
    }

    /// [`Self::match_name`]'s answer when `pvlist` has decided `name`
    /// already, which needs no thread; `None` when only a match decides.
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) fn decided(
        pvlist: &PvList,
        name: &[u8],
        peer: Option<SocketAddr>,
    ) -> Option<Option<PvListMatch>> {
        pvlist.decided(name, peer.map(PolicyHost::from_peer).as_ref())
    }

    /// `pvlist`'s match of `name` for `peer`, host-less when `peer` is
    /// `None`.
    pub(crate) async fn match_name(
        &self,
        pvlist: Arc<PvList>,
        name: impl AsRef<[u8]>,
        peer: Option<SocketAddr>,
    ) -> Option<PvListMatch> {
        let host = peer.map(PolicyHost::from_peer);
        if let Some(decided) = pvlist.decided(name.as_ref(), host.as_ref()) {
            return decided;
        }
        let name = name.as_ref().to_vec();
        let matched = self.0.run(move || match host {
            Some(host) => pvlist.match_name_for_host(&name, &host),
            None => pvlist.match_name(&name),
        });
        match matched {
            Ok(m) => m.await,
            Err(e) => {
                tracing::error!(error = %e, "pvlist match thread did not start");
                None
            }
        }
    }

    /// What `next` makes of [`Self::match_name`]'s answer on the lane's thread,
    /// which it must not hold up: so what it does for each name is done in the
    /// order the names were asked for. `None` if the thread did not start.
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) async fn match_then<T: Send + 'static>(
        &self,
        pvlist: Arc<PvList>,
        name: &[u8],
        peer: Option<SocketAddr>,
        next: impl FnOnce(Option<PvListMatch>) -> Option<T> + Send + 'static,
    ) -> Option<T> {
        let name = name.to_vec();
        let host = peer.map(PolicyHost::from_peer);
        let matched = self.0.run(move || {
            next(match host {
                Some(host) => pvlist.match_name_for_host(&name, &host),
                None => pvlist.match_name(&name),
            })
        });
        match matched {
            Ok(next) => next.await,
            Err(e) => {
                tracing::error!(error = %e, "pvlist match thread did not start");
                None
            }
        }
    }

    /// Keep the lane's thread until the returned [`Held`] drops, so a match
    /// asked for meanwhile waits behind it.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn hold(&self) -> Held {
        let (held, holding) = self.queue_hold();
        holding.recv().expect("the hold runs");
        held
    }

    /// A hold at the lane's tail, and what tells that it has the thread.
    #[cfg(all(test, tokio_backend))]
    fn queue_hold(&self) -> (Held, std::sync::mpsc::Receiver<()>) {
        let (release, held) = std::sync::mpsc::channel::<()>();
        let (started, holding) = std::sync::mpsc::channel::<()>();
        self.0
            .spawn(move || {
                let _ = started.send(());
                let _ = held.recv();
            })
            .expect("the lane's thread starts");
        let held = Held {
            _release: release,
            lane: self.0,
        };
        (held, holding)
    }
}

/// What a search leaves on a [`SearchLane`], done there one at a time: the
/// pvlist's match of a name for a host, and what follows from it.
#[cfg(feature = "pva-gateway")]
pub(crate) trait LaneSearch: Send + Sync + 'static {
    fn search(&self, name: &[u8], host: &PolicyHost);
}

/// A name a search left its searcher to match for a host on the lane. A
/// searcher nothing else holds any more is skipped.
#[cfg(feature = "pva-gateway")]
struct Undecided {
    searcher: std::sync::Weak<dyn LaneSearch>,
    name: Box<[u8]>,
    host: PolicyHost,
    /// Changes once it is searched.
    searched: tokio::sync::watch::Sender<()>,
}

#[cfg(feature = "pva-gateway")]
impl Undecided {
    fn searcher(&self) -> *const () {
        self.searcher.as_ptr() as *const ()
    }

    /// What it holds while it waits, shared by the backlog's queue and set.
    fn bytes(&self) -> usize {
        std::mem::size_of::<(usize, usize, Self)>()
            + 2 * std::mem::size_of::<Arc<Self>>()
            + self.name.len()
            + self.host.as_str().len()
    }
}

#[cfg(feature = "pva-gateway")]
impl PartialEq for Undecided {
    fn eq(&self, other: &Self) -> bool {
        self.searcher() == other.searcher() && self.name == other.name && self.host == other.host
    }
}

#[cfg(feature = "pva-gateway")]
impl Eq for Undecided {}

#[cfg(feature = "pva-gateway")]
impl std::hash::Hash for Undecided {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.searcher().hash(state);
        self.name.hash(state);
        self.host.hash(state);
    }
}

/// The searches left on a lane, waiting their turn.
#[cfg(feature = "pva-gateway")]
#[derive(Default)]
struct Backlog {
    waiting: std::collections::VecDeque<Arc<Undecided>>,
    /// What `waiting` holds, each once.
    queued: std::collections::HashSet<Arc<Undecided>>,
    /// What `waiting` holds, in [`Undecided::bytes`].
    bytes: usize,
    /// A turn is queued or running on the lane: set by the search that
    /// finds none, cleared only by the turn that finds `waiting` empty.
    on_lane: bool,
}

#[cfg(feature = "pva-gateway")]
impl Backlog {
    /// Leave `undecided` waiting, if it does not already; `None` when
    /// [`SEARCH_BACKLOG_BYTES`] leave no room for it.
    fn push(&mut self, undecided: Undecided) -> Option<tokio::sync::watch::Receiver<()>> {
        if let Some(waiting) = self.queued.get(&undecided) {
            return Some(waiting.searched.subscribe());
        }
        let bytes = undecided.bytes();
        if self.bytes + bytes > SEARCH_BACKLOG_BYTES {
            return None;
        }
        let searched = undecided.searched.subscribe();
        let undecided = Arc::new(undecided);
        self.queued.insert(Arc::clone(&undecided));
        self.waiting.push_back(undecided);
        self.bytes += bytes;
        Some(searched)
    }

    fn pop(&mut self) -> Option<Arc<Undecided>> {
        let next = self.waiting.pop_front()?;
        self.queued.remove(&*next);
        self.bytes -= next.bytes();
        Some(next)
    }

    fn clear(&mut self) {
        self.waiting.clear();
        self.queued.clear();
        self.bytes = 0;
    }
}

/// A [`MatchLane`] whose searches' matches wait in a backlog of their own and
/// go to the lane one at a time, each at the lane's tail: an admission
/// waits behind at most one of them, however many a flood of searches left.
#[cfg(feature = "pva-gateway")]
#[derive(Clone, Copy)]
pub(crate) struct SearchLane {
    lane: MatchLane,
    backlog: &'static parking_lot::Mutex<Backlog>,
}

#[cfg(feature = "pva-gateway")]
impl SearchLane {
    pub(crate) fn pva_gateway() -> Self {
        Self {
            lane: MatchLane::pva_gateway(),
            backlog: &PVA_SEARCHES,
        }
    }

    /// [`MatchLane::match_name`], for an admission.
    pub(crate) async fn match_name(
        &self,
        pvlist: Arc<PvList>,
        name: impl AsRef<[u8]>,
        peer: Option<SocketAddr>,
    ) -> Option<PvListMatch> {
        self.lane.match_name(pvlist, name, peer).await
    }

    /// Leave `searcher` to search `name` for `host` on the lane, after the
    /// searches waiting already, unless the same search waits; the future
    /// tells when it has run, or `false` when it never will. `None`, with
    /// nothing left, past [`SEARCH_BACKLOG_BYTES`].
    pub(crate) fn search<S: LaneSearch>(
        self,
        searcher: &Arc<S>,
        name: &[u8],
        host: PolicyHost,
    ) -> Option<impl Future<Output = bool> + Send + 'static> {
        let searcher: std::sync::Weak<dyn LaneSearch> = Arc::downgrade(searcher) as _;
        let undecided = Undecided {
            searcher,
            name: name.into(),
            host,
            searched: Default::default(),
        };
        let mut backlog = self.backlog.lock();
        let mut searched = backlog.push(undecided)?;
        if !std::mem::replace(&mut backlog.on_lane, true) {
            drop(backlog);
            self.queue_turn();
        }
        Some(async move { searched.changed().await.is_ok() })
    }

    /// Queue a turn at the lane's tail that runs the next waiting search.
    fn queue_turn(self) {
        if let Err(e) = self.lane.0.spawn(move || Turn(self).run()) {
            tracing::error!(error = %e, "pvlist match thread did not start");
            let mut backlog = self.backlog.lock();
            backlog.on_lane = false;
            backlog.clear();
        }
    }

    /// The searches waiting their turn.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn waiting(&self) -> usize {
        self.backlog.lock().waiting.len()
    }

    /// The bytes the searches waiting hold.
    #[cfg(all(test, tokio_backend))]
    fn waiting_bytes(&self) -> usize {
        self.backlog.lock().bytes
    }
}

/// A [`SearchLane`]'s turn on the lane. However it ends, it queues the next
/// turn or, finding no search waiting, leaves the lane.
#[cfg(feature = "pva-gateway")]
struct Turn(SearchLane);

#[cfg(feature = "pva-gateway")]
impl Turn {
    fn run(self) {
        let next = self.0.backlog.lock().pop();
        if let Some(next) = next
            && let Some(searcher) = next.searcher.upgrade()
        {
            searcher.search(&next.name, &next.host);
            next.searched.send_replace(());
        }
    }
}

#[cfg(feature = "pva-gateway")]
impl Drop for Turn {
    fn drop(&mut self) {
        let mut backlog = self.0.backlog.lock();
        if backlog.waiting.is_empty() {
            backlog.on_lane = false;
        } else {
            drop(backlog);
            self.0.queue_turn();
        }
    }
}

/// A test's hold on a [`MatchLane`]'s thread, released when dropped.
#[cfg(all(test, tokio_backend))]
pub(crate) struct Held {
    _release: std::sync::mpsc::Sender<()>,
    lane: &'static OffloadPool,
}

#[cfg(all(test, tokio_backend))]
impl Held {
    /// The matches waiting behind the hold.
    pub(crate) fn waiting(&self) -> usize {
        self.lane.queue_depth().0
    }

    /// Let the matches waiting now run and no later one: the hold returned
    /// was queued behind them before this one ended.
    pub(crate) fn pass_waiting(self) -> Held {
        let (next, holding) = MatchLane(self.lane).queue_hold();
        drop(self);
        holding.recv().expect("the next hold runs");
        next
    }
}

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;
    use crate::pvlist::{PvListSyntax, parse_pvlist};
    use epics_base_rs::runtime::task::{ioc_runtime_builder, thread_by_name};

    /// `lane`'s thread, `thread`, runs at or above the band of the workers
    /// that wait on it.
    fn assert_at_the_workers_band(lane: MatchLane, thread: &str) {
        let rt = ioc_runtime_builder()
            .worker_threads(1)
            .thread_name("gwLaneBand")
            .build()
            .unwrap();
        rt.block_on(rt.spawn(async {})).unwrap();
        let workers = thread_by_name("gwLaneBand")
            .expect("the worker is listed")
            .epics_priority();
        let list = Arc::new(parse_pvlist(".* ALLOW\n", PvListSyntax::P4P).unwrap());
        rt.block_on(lane.match_name(list, "LANE:BAND", None));
        let band = thread_by_name(thread)
            .expect("the lane's thread is listed")
            .epics_priority();
        assert!(
            band >= workers,
            "{thread} at {band}, its workers at {workers}"
        );
    }

    #[cfg(feature = "ca-gateway")]
    #[test]
    fn the_ca_lane_runs_at_the_workers_band() {
        assert_at_the_workers_band(MatchLane::ca_gateway(), "caGwPvlist 0");
    }

    #[cfg(feature = "pva-gateway")]
    #[test]
    fn the_pva_lane_runs_at_the_workers_band() {
        assert_at_the_workers_band(MatchLane::pva_gateway(), "pvaGwPvlist 0");
    }

    #[cfg(feature = "pva-gateway")]
    mod searches {
        use super::*;
        use std::sync::mpsc;

        /// A searcher telling `ran` each name it searched.
        struct Recorder(mpsc::Sender<String>);

        impl LaneSearch for Recorder {
            fn search(&self, name: &[u8], _: &PolicyHost) {
                let _ = self.0.send(String::from_utf8_lossy(name).into_owned());
            }
        }

        fn recorder() -> (Arc<Recorder>, mpsc::Receiver<String>) {
            let (tx, ran) = mpsc::channel();
            (Arc::new(Recorder(tx)), ran)
        }

        fn host(n: u8) -> PolicyHost {
            PolicyHost::from_peer(SocketAddr::from(([10, 0, 0, n], 5076)))
        }

        fn next(ran: &mpsc::Receiver<String>) -> String {
            ran.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the lane ran the next search")
        }

        /// Three searches waiting and an admission queued after them: the
        /// admission's match runs after the first search only.
        #[test]
        fn an_admission_waits_behind_one_search() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let (searcher, ran) = recorder();
            let held = lane.lane.hold();
            for i in 0..3 {
                lane.search(&searcher, format!("WAIT:{i}").as_bytes(), host(1));
            }
            assert_eq!(held.waiting(), 1, "one turn on the lane");
            let tx = searcher.0.clone();
            let _admitted = lane
                .lane
                .0
                .run(move || tx.send("admission".into()).unwrap())
                .unwrap();
            assert_eq!(held.waiting(), 2);
            drop(held);
            let order: Vec<String> = (0..4).map(|_| next(&ran)).collect();
            assert_eq!(order, ["WAIT:0", "admission", "WAIT:1", "WAIT:2"]);
        }

        /// A search waiting already is left once, and each who left it learns
        /// that it ran; a host or a searcher of its own is not the same search.
        #[test]
        fn a_search_waiting_already_is_not_left_again() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let ((first, ran), (second, _)) = (recorder(), recorder());
            let held = lane.lane.hold();
            let ran_for = [(); 2].map(|()| lane.search(&first, b"TWICE", host(1)));
            assert_eq!(lane.waiting(), 1);
            lane.search(&first, b"TWICE", host(2));
            lane.search(&second, b"TWICE", host(1));
            assert_eq!(lane.waiting(), 3);
            drop(held);
            assert_eq!([next(&ran), next(&ran)], ["TWICE", "TWICE"]);
            let rt = ioc_runtime_builder().worker_threads(1).build().unwrap();
            for ran in ran_for {
                assert!(rt.block_on(ran.expect("it was waiting")));
            }
        }

        /// Searches `searcher` leaves on `lane` for `name(i)`, from `i = 0`,
        /// until one leaves nothing; how many did.
        fn flood(
            lane: SearchLane,
            searcher: &Arc<Recorder>,
            name: impl Fn(usize) -> String,
        ) -> usize {
            let mut left = 0;
            loop {
                lane.search(searcher, name(left).as_bytes(), host(1));
                if lane.waiting() == left {
                    return left;
                }
                left += 1;
            }
        }

        /// A flood of searches leaves at most [`SEARCH_BACKLOG_BYTES`]
        /// waiting: the name past it is never searched, and searched again
        /// once the backlog drained, it is.
        #[test]
        fn a_search_past_the_backlog_leaves_nothing() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let (searcher, ran) = recorder();
            let held = lane.lane.hold();
            let left = flood(lane, &searcher, |i| format!("FLOOD:{i}"));
            assert!(lane.waiting_bytes() <= SEARCH_BACKLOG_BYTES);
            drop(held);
            for i in 0..left {
                assert_eq!(next(&ran), format!("FLOOD:{i}"));
            }
            lane.search(&searcher, format!("FLOOD:{left}").as_bytes(), host(1));
            assert_eq!(
                next(&ran),
                format!("FLOOD:{left}"),
                "the name past the backlog"
            );
        }

        /// The backlog is bounded by what its searches hold, not by their
        /// count: a flood of long names leaves as many as fit the bytes,
        /// each name held once.
        #[test]
        fn a_flood_of_long_names_fills_the_backlog_by_bytes() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            const LONG: usize = 4096;
            let lane = SearchLane::pva_gateway();
            let (searcher, _ran) = recorder();
            let held = lane.lane.hold();
            let left = flood(lane, &searcher, |i| format!("{i:0>LONG$}"));
            assert!(
                left * LONG <= SEARCH_BACKLOG_BYTES,
                "{left} names of {LONG} bytes"
            );
            assert!(
                left * 2 * LONG >= SEARCH_BACKLOG_BYTES,
                "{left} names of {LONG} bytes"
            );
            let backlog = lane.backlog.lock();
            assert!(backlog.waiting.iter().all(|w| Arc::strong_count(w) == 2));
            drop(backlog);
            drop(held);
        }

        /// A search waiting keeps no searcher alive: one dropped while its
        /// search waits is gone then, and its search is skipped.
        #[test]
        fn a_waiting_search_keeps_no_searcher_alive() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let ((gone, gone_ran), (standing, ran)) = (recorder(), recorder());
            let held = lane.lane.hold();
            lane.search(&gone, b"GONE", host(1));
            lane.search(&standing, b"STANDING", host(1));
            let dropped = Arc::downgrade(&gone);
            drop(gone);
            assert!(dropped.upgrade().is_none());
            drop(held);
            assert_eq!(next(&ran), "STANDING");
            assert!(
                gone_ran.try_recv().is_err(),
                "the dropped searcher's search ran"
            );
        }
    }
}
