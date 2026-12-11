//! Where a gateway matches names against its pvlist.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::ThreadPriority;

use crate::pvlist::{PolicyHost, PvList, PvListMatch};

/// The band of the runtime workers a gateway serves from
/// (`ioc_runtime_builder`), which wait on this thread to admit a name: on a
/// FIFO policy a thread below them runs only while every worker idles.
const BAND: ThreadPriority = ThreadPriority::CaServerLow;

#[cfg(all(feature = "ca-gateway", tokio_backend))]
static CA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("caGwPvlist", BAND, 1);

#[cfg(feature = "pva-gateway")]
static PVA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("pvaGwPvlist", BAND, 1);

#[cfg(feature = "pva-gateway")]
static PVA_SEARCHES: parking_lot::Mutex<Backlog> = parking_lot::const_mutex(Backlog {
    waiting: std::collections::VecDeque::new(),
    on_lane: false,
});

/// How many matches a lane's searches may leave waiting: past it, a search
/// of a name the pvlist has not decided is answered "not found" and leaves
/// no match behind, as p4p's search thread, matching as it reads, takes no
/// more datagrams while it matches.
#[cfg(feature = "pva-gateway")]
pub(crate) const SEARCH_BACKLOG: usize = 16_384;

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

    /// Keep the lane's thread until the returned [`Held`] drops, so a match
    /// asked for meanwhile waits behind it.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn hold(&self) -> Held {
        let (release, held) = std::sync::mpsc::channel::<()>();
        let (started, holding) = std::sync::mpsc::channel::<()>();
        self.0
            .spawn(move || {
                let _ = started.send(());
                let _ = held.recv();
            })
            .expect("the lane's thread starts");
        holding.recv().expect("the hold runs");
        Held {
            _release: release,
            lane: self.0,
        }
    }
}

/// A search's match, run with nobody awaiting it.
#[cfg(feature = "pva-gateway")]
type Search = Box<dyn FnOnce() + Send>;

/// The matches a lane's searches left, waiting their turn.
#[cfg(feature = "pva-gateway")]
struct Backlog {
    waiting: std::collections::VecDeque<Search>,
    /// A turn is queued or running on the lane: set by the search that
    /// finds none, cleared only by the turn that finds `waiting` empty.
    on_lane: bool,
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

    /// Run `search` on the lane after the searches waiting already, with
    /// nobody awaiting it; `false`, and `search` dropped unrun, when
    /// [`SEARCH_BACKLOG`] are waiting.
    pub(crate) fn search(self, search: impl FnOnce() + Send + 'static) -> bool {
        let mut backlog = self.backlog.lock();
        if backlog.waiting.len() >= SEARCH_BACKLOG {
            return false;
        }
        backlog.waiting.push_back(Box::new(search));
        if !std::mem::replace(&mut backlog.on_lane, true) {
            drop(backlog);
            self.queue_turn();
        }
        true
    }

    /// Queue a turn at the lane's tail that runs the next waiting search.
    fn queue_turn(self) {
        if let Err(e) = self.lane.0.spawn(move || Turn(self).run()) {
            tracing::error!(error = %e, "pvlist match thread did not start");
            let dropped = {
                let mut backlog = self.backlog.lock();
                backlog.on_lane = false;
                std::mem::take(&mut backlog.waiting)
            };
            drop(dropped);
        }
    }

    /// The searches waiting their turn.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn waiting(&self) -> usize {
        self.backlog.lock().waiting.len()
    }
}

/// A [`SearchLane`]'s turn on the lane. However it ends, it queues the next
/// turn or, finding no search waiting, leaves the lane.
#[cfg(feature = "pva-gateway")]
struct Turn(SearchLane);

#[cfg(feature = "pva-gateway")]
impl Turn {
    fn run(self) {
        let search = self.0.backlog.lock().waiting.pop_front();
        if let Some(search) = search {
            search();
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

        fn next(ran: &mpsc::Receiver<String>) -> String {
            ran.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the lane ran the next job")
        }

        /// A search sending `label` to `ran`.
        fn labelled(ran: &mpsc::Sender<String>, label: String) -> impl FnOnce() + Send + 'static {
            let ran = ran.clone();
            move || ran.send(label).unwrap()
        }

        /// Three searches waiting and an admission queued after them: the
        /// admission's match runs after the first search only.
        #[test]
        fn an_admission_waits_behind_one_search() {
            let lane = SearchLane::pva_gateway();
            let (tx, ran) = mpsc::channel();
            let held = lane.lane.hold();
            for i in 0..3 {
                assert!(lane.search(labelled(&tx, format!("search {i}"))));
            }
            assert_eq!(held.waiting(), 1, "one turn on the lane");
            let admission = labelled(&tx, "admission".into());
            let _admitted = lane.lane.0.run(admission).unwrap();
            assert_eq!(held.waiting(), 2);
            drop(held);
            let order: Vec<String> = (0..4).map(|_| next(&ran)).collect();
            assert_eq!(order, ["search 0", "admission", "search 1", "search 2"]);
        }

        /// A full backlog refuses the next search, which never runs, and a
        /// search after the backlog drained is taken again.
        #[test]
        fn a_search_past_the_backlog_is_refused() {
            let lane = SearchLane::pva_gateway();
            let (tx, ran) = mpsc::channel();
            let held = lane.lane.hold();
            for i in 0..SEARCH_BACKLOG {
                assert!(lane.search(labelled(&tx, format!("search {i}"))));
            }
            assert!(!lane.search(labelled(&tx, "refused".into())));
            assert_eq!(lane.waiting(), SEARCH_BACKLOG);
            drop(held);
            for i in 0..SEARCH_BACKLOG {
                assert_eq!(next(&ran), format!("search {i}"));
            }
            assert!(lane.search(labelled(&tx, "after".into())));
            assert_eq!(next(&ran), "after");
        }

        /// A search that panics ends its turn, and the next one runs.
        #[test]
        fn a_panicking_search_leaves_the_next_its_turn() {
            let lane = SearchLane::pva_gateway();
            let (tx, ran) = mpsc::channel();
            let held = lane.lane.hold();
            assert!(lane.search(|| panic!("a search's match panicked")));
            assert!(lane.search(labelled(&tx, "next".into())));
            drop(held);
            assert_eq!(next(&ran), "next");
        }
    }
}
