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
static PVA_SEARCHES: std::sync::LazyLock<parking_lot::Mutex<Backlog>> =
    std::sync::LazyLock::new(Default::default);

/// How many matches the searches may leave waiting on a lane: past it, a
/// search of a name the pvlist has not decided is answered "not found" and
/// leaves no match behind, as p4p's search thread, matching as it reads,
/// takes no more datagrams while it matches.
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

/// A name a search left a pvlist to decide for a host: two lists' match of
/// one name is two, and a list nothing else holds any more is not matched.
#[cfg(feature = "pva-gateway")]
#[derive(Clone)]
struct Undecided {
    list: std::sync::Weak<PvList>,
    name: Box<[u8]>,
    host: PolicyHost,
}

#[cfg(feature = "pva-gateway")]
impl PartialEq for Undecided {
    fn eq(&self, other: &Self) -> bool {
        std::sync::Weak::ptr_eq(&self.list, &other.list)
            && self.name == other.name
            && self.host == other.host
    }
}

#[cfg(feature = "pva-gateway")]
impl Eq for Undecided {}

#[cfg(feature = "pva-gateway")]
impl std::hash::Hash for Undecided {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.list.as_ptr().hash(state);
        self.name.hash(state);
        self.host.hash(state);
    }
}

/// The matches a lane's searches left, waiting their turn.
#[cfg(feature = "pva-gateway")]
#[derive(Default)]
struct Backlog {
    waiting: std::collections::VecDeque<Undecided>,
    /// What `waiting` holds, each once.
    queued: std::collections::HashSet<Undecided>,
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

    /// Leave `pvlist`'s match of `name` for `host` to the lane, after the
    /// matches waiting already, for `pvlist` to keep among its decided names.
    /// Nothing is left while the same match waits, or [`SEARCH_BACKLOG`] do.
    pub(crate) fn search(self, pvlist: &Arc<PvList>, name: &[u8], host: PolicyHost) {
        let undecided = Undecided {
            list: Arc::downgrade(pvlist),
            name: name.into(),
            host,
        };
        let mut backlog = self.backlog.lock();
        if backlog.waiting.len() >= SEARCH_BACKLOG || !backlog.queued.insert(undecided.clone()) {
            return;
        }
        backlog.waiting.push_back(undecided);
        if !std::mem::replace(&mut backlog.on_lane, true) {
            drop(backlog);
            self.queue_turn();
        }
    }

    /// Queue a turn at the lane's tail that runs the next waiting match.
    fn queue_turn(self) {
        if let Err(e) = self.lane.0.spawn(move || Turn(self).run()) {
            tracing::error!(error = %e, "pvlist match thread did not start");
            let mut backlog = self.backlog.lock();
            backlog.on_lane = false;
            backlog.queued.clear();
            backlog.waiting.clear();
        }
    }

    /// The matches waiting their turn.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn waiting(&self) -> usize {
        self.backlog.lock().waiting.len()
    }
}

/// A [`SearchLane`]'s turn on the lane. However it ends, it queues the next
/// turn or, finding no match waiting, leaves the lane.
#[cfg(feature = "pva-gateway")]
struct Turn(SearchLane);

#[cfg(feature = "pva-gateway")]
impl Turn {
    fn run(self) {
        let next = {
            let mut backlog = self.0.backlog.lock();
            let next = backlog.waiting.pop_front();
            if let Some(next) = &next {
                backlog.queued.remove(next);
            }
            next
        };
        if let Some(Undecided { list, name, host }) = next
            && let Some(list) = list.upgrade()
        {
            list.match_name_for_host(&name, &host);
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

        fn list() -> Arc<PvList> {
            Arc::new(parse_pvlist(".* ALLOW\n", PvListSyntax::P4P).unwrap())
        }

        fn host(n: u8) -> PolicyHost {
            PolicyHost::from_peer(SocketAddr::from(([10, 0, 0, n], 5076)))
        }

        /// Until `done`, which the lane's thread makes so.
        fn until(what: &str, done: impl Fn() -> bool) {
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while !done() {
                assert!(std::time::Instant::now() < deadline, "{what}");
                std::thread::yield_now();
            }
        }

        /// Three matches waiting and an admission queued after them: the
        /// admission's match runs after the first search's only.
        #[test]
        fn an_admission_waits_behind_one_search() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let list = list();
            let held = lane.lane.hold();
            for i in 0..3 {
                lane.search(&list, format!("WAIT:{i}").as_bytes(), host(1));
            }
            assert_eq!(held.waiting(), 1, "one turn on the lane");
            let admitted = {
                let list = Arc::clone(&list);
                lane.lane
                    .0
                    .run(move || {
                        (0..3)
                            .map(|i| list.decided(format!("WAIT:{i}").as_bytes(), None).is_some())
                            .collect::<Vec<_>>()
                    })
                    .unwrap()
            };
            assert_eq!(held.waiting(), 2);
            drop(held);
            let rt = tokio::runtime::Builder::new_current_thread()
                .build()
                .unwrap();
            assert_eq!(rt.block_on(admitted), [true, false, false]);
            until("the searches' matches ran", || {
                list.decided(b"WAIT:2", None).is_some()
            });
        }

        /// A match waiting already is left once, a host or a list of its own
        /// is not the same match.
        #[test]
        fn a_match_waiting_already_is_not_left_again() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let (first, second) = (list(), list());
            let held = lane.lane.hold();
            lane.search(&first, b"TWICE", host(1));
            lane.search(&first, b"TWICE", host(1));
            assert_eq!(lane.waiting(), 1);
            lane.search(&first, b"TWICE", host(2));
            lane.search(&second, b"TWICE", host(1));
            assert_eq!(lane.waiting(), 3);
            drop(held);
            until("the matches ran", || {
                second.decided(b"TWICE", None).is_some()
            });
        }

        /// A flood of searches leaves [`SEARCH_BACKLOG`] matches and no more:
        /// the name past it is never matched, and searched again once the
        /// backlog drained, it is.
        #[test]
        fn a_search_past_the_backlog_leaves_nothing() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let list = list();
            let held = lane.lane.hold();
            for i in 0..SEARCH_BACKLOG {
                lane.search(&list, format!("FLOOD:{i}").as_bytes(), host(1));
            }
            lane.search(&list, b"PAST", host(1));
            assert_eq!(lane.waiting(), SEARCH_BACKLOG);
            drop(held);
            let last = format!("FLOOD:{}", SEARCH_BACKLOG - 1);
            until("the backlog drained", || {
                list.decided(last.as_bytes(), None).is_some()
            });
            assert!(
                list.decided(b"PAST", None).is_none(),
                "the name past the backlog was matched"
            );
            lane.search(&list, b"PAST", host(1));
            until("the name searched again was matched", || {
                list.decided(b"PAST", None).is_some()
            });
        }

        /// A match waiting keeps no list alive: a list replaced while its
        /// match waits is dropped then, and its match is skipped.
        #[test]
        fn a_waiting_match_keeps_no_list_alive() {
            if own_process::rerun_with_env::<&str>(&[]) {
                return;
            }
            let lane = SearchLane::pva_gateway();
            let (replaced, standing) = (list(), list());
            let held = lane.lane.hold();
            lane.search(&replaced, b"GONE", host(1));
            lane.search(&standing, b"GONE", host(1));
            let dropped = Arc::downgrade(&replaced);
            drop(replaced);
            assert!(dropped.upgrade().is_none());
            drop(held);
            until("the standing list's match ran", || {
                standing.decided(b"GONE", None).is_some()
            });
        }
    }
}
