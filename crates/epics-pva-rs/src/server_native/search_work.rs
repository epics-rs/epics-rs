//! What a SEARCH leaves for a source to finish after it has answered.
//!
//! pvxs asks a source once per SEARCH and takes its answer on the spot
//! (`onSearch`, `server.cpp:654-748`). A source whose answer needs async work
//! starts it, as p4p's gateway opens an upstream channel a later search finds
//! connected (`GWSource::test`, `pvxs_gw.cpp:849-881`), and says with
//! [`SearchContext::ask_again`] when to be asked again for the same SEARCH.
//! That work runs on the reactor the server serves on, which the SEARCH hands
//! the source in its [`SearchContext`]; [`SearchWork`] bounds work that has no
//! time bound of its own.

use std::collections::HashSet;
use std::future::Future;
use std::hash::Hash;
use std::net::SocketAddr;
use std::sync::{Arc, Mutex, PoisonError};
use std::task::{Context, Poll, Waker};
use std::time::Duration;

use epics_base_rs::runtime::task::Reactor;
use futures_util::FutureExt;
use futures_util::future::BoxFuture;

use super::source::contained_future;

/// One SEARCH as a source is asked it: who asks, and the reactor the server
/// serves on, where what the SEARCH leaves runs.
#[derive(Clone, Copy)]
pub struct SearchContext<'a> {
    requester: SocketAddr,
    reactor: &'a Reactor,
    pub(super) again: Option<&'a AskAgain>,
}

/// What the sources asked for one name gave [`SearchContext::ask_again`].
pub(crate) type AskAgain = Mutex<Vec<BoxFuture<'static, bool>>>;

impl<'a> SearchContext<'a> {
    /// `requester` is the SEARCH's resolved reply destination for UDP and the
    /// established peer for a TCP circuit, as pvxs fills `Search::source`
    /// (`server.cpp:674-704`, `serverchan.cpp:197-222`).
    pub fn new(requester: SocketAddr, reactor: &'a Reactor) -> Self {
        Self {
            requester,
            reactor,
            again: None,
        }
    }

    /// Have the server ask [`claims`](super::ChannelSource::claims) for this
    /// SEARCH's name once more when `when` gives `true`, and answer the SEARCH
    /// if the name is claimed then; at `false` no answer is to come. Without
    /// it a name not claimed is left to the requester's next SEARCH, and so is
    /// one [`SEARCH_WORK_TIME_LIMIT`] after its SEARCH, or past the
    /// [`SEARCH_WORK_LIMIT`] names a server waits for at once, a quarter of
    /// them at most for one requester, fewer beside others.
    pub fn ask_again<F: Future<Output = bool> + Send + 'static>(&self, when: F) {
        if let Some(again) = self.again {
            let mut again = again.lock().unwrap_or_else(PoisonError::into_inner);
            again.push(contained_future::<F, _>("ask_again", b"", when).boxed());
        }
    }

    pub fn requester(&self) -> SocketAddr {
        self.requester
    }

    /// Run `work` on the reactor the server serves on.
    pub(crate) fn spawn(&self, work: impl Future<Output = ()> + Send + 'static) {
        self.reactor.spawn(work);
    }
}

/// How many jobs a [`SearchWork`] is built to run at once by default.
pub const SEARCH_WORK_LIMIT: usize = 16_384;

/// How long a [`SearchWork`] job may run before it is dropped and its key and
/// slot are free for the next SEARCH.
pub const SEARCH_WORK_TIME_LIMIT: Duration = Duration::from_secs(30);

/// The jobs a source's SEARCH answers leave behind, keyed by what each does:
/// at most one per key and `limit` at once, each ended at
/// [`SEARCH_WORK_TIME_LIMIT`].
pub struct SearchWork<K> {
    shared: Arc<Shared<K>>,
}

struct Shared<K> {
    running: parking_lot::Mutex<HashSet<K>>,
    limit: usize,
}

impl<K: Hash + Eq + Clone + Send + Sync + 'static> SearchWork<K> {
    pub fn new(limit: usize) -> Self {
        Self {
            shared: Arc::new(Shared {
                running: parking_lot::Mutex::default(),
                limit,
            }),
        }
    }

    /// Start `key`'s job, `work`, on `search`'s reactor, unless one runs for
    /// `key` or `limit` run: false then, and the SEARCH answers what it
    /// knows.
    pub fn start(
        &self,
        search: &SearchContext<'_>,
        key: K,
        work: impl Future<Output = ()> + Send + 'static,
    ) -> bool {
        self.reserve(key).map(|job| job.run(search, work)).is_some()
    }

    /// Hold `key` as running ahead of its job, on the terms of
    /// [`Self::start`], so that no other SEARCH starts one for it while this
    /// one learns whether it needs one; dropped unrun, the job frees `key`.
    pub(crate) fn reserve(&self, key: K) -> Option<Job<K>> {
        Job::start(&self.shared, key)
    }

    pub fn running(&self) -> usize {
        self.shared.running.lock().len()
    }
}

/// A started job, listed under its key until it is dropped.
pub(crate) struct Job<K: Hash + Eq> {
    shared: Arc<Shared<K>>,
    key: K,
}

impl<K: Hash + Eq + Clone + Send + Sync + 'static> Job<K> {
    fn start(shared: &Arc<Shared<K>>, key: K) -> Option<Self> {
        let mut running = shared.running.lock();
        (running.len() < shared.limit && running.insert(key.clone())).then(|| Self {
            shared: Arc::clone(shared),
            key,
        })
    }

    /// Run `work` as this job on `search`'s reactor, until it ends or
    /// [`SEARCH_WORK_TIME_LIMIT`] passes.
    pub(crate) fn run(
        self,
        search: &SearchContext<'_>,
        work: impl Future<Output = ()> + Send + 'static,
    ) {
        search.spawn(async move {
            let _job = self;
            let _ = epics_base_rs::runtime::task::timeout(SEARCH_WORK_TIME_LIMIT, work).await;
        });
    }
}

impl<K: Hash + Eq> Drop for Job<K> {
    fn drop(&mut self) {
        self.shared.running.lock().remove(&self.key);
    }
}

/// Poll `answer` once, outside tokio's coop budget: a spent budget would make
/// an answer that is ready read as one still to come.
#[cfg(tokio_backend)]
pub(crate) fn poll_now<F: Future + Unpin>(answer: &mut F) -> Poll<F::Output> {
    std::pin::pin!(tokio::task::unconstrained(answer)).poll(&mut Context::from_waker(Waker::noop()))
}

#[cfg(exec_backend)]
pub(crate) fn poll_now<F: Future + Unpin>(answer: &mut F) -> Poll<F::Output> {
    std::pin::Pin::new(answer).poll(&mut Context::from_waker(Waker::noop()))
}

#[cfg(all(test, tokio_backend))]
mod model {
    //! The rules of [`SearchWork`] against a model of them, under generated
    //! starts, finishes and the passing of time.

    use super::*;
    use proptest::prelude::*;
    use std::collections::BTreeMap;
    use tokio::sync::oneshot;

    const LIMIT: usize = 3;
    const NAMES: u8 = 4;

    #[derive(Debug, Clone)]
    enum Op {
        Start(u8),
        Finish(usize),
        Elapse(u64),
    }

    fn op() -> impl Strategy<Value = Op> {
        prop_oneof![
            4 => (0..NAMES).prop_map(Op::Start),
            2 => any::<usize>().prop_map(Op::Finish),
            1 => (0..40u64).prop_map(Op::Elapse),
        ]
    }

    /// What the rules say runs: each job by its key, with when it started.
    #[derive(Default)]
    struct Model {
        now: u64,
        jobs: BTreeMap<u8, u64>,
    }

    impl Model {
        fn start(&mut self, name: u8) -> bool {
            if self.jobs.len() >= LIMIT || self.jobs.contains_key(&name) {
                return false;
            }
            self.jobs.insert(name, self.now);
            true
        }

        fn finish(&mut self, pick: usize) -> Option<u8> {
            let name = *self.jobs.keys().nth(pick % self.jobs.len().max(1))?;
            self.jobs.remove(&name);
            Some(name)
        }

        fn elapse(&mut self, secs: u64) {
            self.now += secs;
            let (now, limit) = (self.now, SEARCH_WORK_TIME_LIMIT.as_secs());
            self.jobs.retain(|_, started| now - *started < limit);
        }
    }

    /// Run every task the last step woke until none is left to run.
    async fn settle() {
        for _ in 0..64 {
            tokio::task::yield_now().await;
        }
    }

    fn check(ops: Vec<Op>) -> Result<(), TestCaseError> {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_time()
            .start_paused(true)
            .build()
            .expect("a test runtime");
        rt.block_on(async {
            let reactor = crate::test_reactor();
            let search = SearchContext::new(SocketAddr::from(([127, 0, 0, 1], 5076)), &reactor);
            let work = SearchWork::new(LIMIT);
            let mut finish = BTreeMap::<u8, oneshot::Sender<()>>::new();
            let mut model = Model::default();
            for op in ops {
                match op {
                    Op::Start(name) => {
                        let (finished, finishes) = oneshot::channel();
                        let job = async move {
                            let _ = finishes.await;
                        };
                        let started = work.start(&search, name, job);
                        prop_assert_eq!(started, model.start(name), "start {}", name);
                        if started {
                            finish.insert(name, finished);
                        }
                    }
                    Op::Finish(pick) => {
                        if let Some(name) = model.finish(pick) {
                            let _ = finish.remove(&name).expect("a running job").send(());
                        }
                    }
                    Op::Elapse(secs) => {
                        model.elapse(secs);
                        tokio::time::advance(Duration::from_secs(secs)).await;
                        finish.retain(|name, _| model.jobs.contains_key(name));
                    }
                }
                settle().await;
                prop_assert_eq!(work.running(), model.jobs.len());
            }
            Ok(())
        })
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(256))]

        /// One job per key and `LIMIT` at once, each ended when its work
        /// ends or at the time limit, whichever comes first.
        #[test]
        fn search_work_follows_its_rules(ops in proptest::collection::vec(op(), 1..60)) {
            check(ops)?;
        }
    }
}
