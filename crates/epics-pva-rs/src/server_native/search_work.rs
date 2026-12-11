//! What a SEARCH leaves for a source to finish after it has answered.
//!
//! pvxs asks a source once per SEARCH and takes its answer on the spot
//! (`onSearch`, `server.cpp:654-748`). A source whose answer needs async work
//! starts it and answers a later SEARCH from what it found, as p4p's gateway
//! opens an upstream channel a later search finds connected
//! (`GWSource::test`, `pvxs_gw.cpp:849-881`). [`SearchWork`] runs that work,
//! on the reactor the server serves on, which the SEARCH hands the source in
//! its [`SearchContext`].

use std::collections::HashSet;
use std::future::Future;
use std::hash::Hash;
use std::net::SocketAddr;
use std::sync::Arc;
use std::task::{Context, Poll, Waker};
use std::time::Duration;

use epics_base_rs::runtime::task::Reactor;

/// One SEARCH as a source is asked it: who asks, and the reactor the server
/// serves on, which only a [`SearchWork`] can spawn on.
#[derive(Clone, Copy)]
pub struct SearchContext<'a> {
    requester: SocketAddr,
    reactor: &'a Reactor,
}

impl<'a> SearchContext<'a> {
    /// `requester` is the SEARCH's resolved reply destination for UDP and the
    /// established peer for a TCP circuit, as pvxs fills `Search::source`
    /// (`server.cpp:674-704`, `serverchan.cpp:197-222`).
    pub fn new(requester: SocketAddr, reactor: &'a Reactor) -> Self {
        Self { requester, reactor }
    }

    pub fn requester(&self) -> SocketAddr {
        self.requester
    }
}

/// How many jobs a [`SearchWork`] is built to run at once by default.
pub const SEARCH_WORK_LIMIT: usize = 16_384;

/// How long a [`SearchWork`] job may run before it is dropped and its key and
/// slot are free for the next SEARCH.
pub const SEARCH_WORK_TIME_LIMIT: Duration = Duration::from_secs(30);

/// The jobs a source's SEARCH answers leave behind, keyed by what each
/// decides: at most one per key and `limit` at once, each ended at
/// [`SEARCH_WORK_TIME_LIMIT`], their commits one at a time and only while
/// their key is current.
pub struct SearchWork<K> {
    shared: Arc<Shared<K>>,
}

impl<K> Clone for SearchWork<K> {
    fn clone(&self) -> Self {
        Self {
            shared: Arc::clone(&self.shared),
        }
    }
}

struct Shared<K> {
    running: parking_lot::Mutex<HashSet<K>>,
    limit: usize,
    time_limit: Duration,
    current: Box<dyn Fn(&K) -> bool + Send + Sync>,
    commits: tokio::sync::Mutex<()>,
}

impl<K: Hash + Eq + Clone + Send + Sync + 'static> SearchWork<K> {
    /// `current` tells whether what a key was decided on still stands, as a
    /// pvlist that has not been replaced.
    pub fn new(limit: usize, current: impl Fn(&K) -> bool + Send + Sync + 'static) -> Self {
        Self {
            shared: Arc::new(Shared {
                running: parking_lot::Mutex::default(),
                limit,
                time_limit: SEARCH_WORK_TIME_LIMIT,
                current: Box::new(current),
                commits: tokio::sync::Mutex::const_new(()),
            }),
        }
    }

    /// Start `key`'s job on `search`'s reactor, unless one runs for `key` or
    /// `limit` run: false then, and the SEARCH answers what it knows.
    ///
    /// The job awaits `decide`; what it decides, `commit` prepares, one job
    /// at a time, and the closure the preparation returns is called only if
    /// `key` is still current then, so a commit made under a lock the
    /// preparation took sees the key current under that lock.
    pub fn start<T, D, C, P, A>(
        &self,
        search: &SearchContext<'_>,
        key: K,
        decide: D,
        commit: C,
    ) -> bool
    where
        T: Send + 'static,
        D: Future<Output = Option<T>> + Send + 'static,
        C: FnOnce(T) -> P + Send + 'static,
        P: Future<Output = A> + Send + 'static,
        A: FnOnce() + Send + 'static,
    {
        let Some(job) = Job::start(&self.shared, key) else {
            return false;
        };
        search.reactor.spawn(job.run(decide, commit));
        true
    }

    /// Whether what `key` was decided on still stands, as its commit asks:
    /// a job's decision can skip work no commit would apply.
    pub fn stands(&self, key: &K) -> bool {
        (self.shared.current)(key)
    }

    /// How many jobs run now.
    pub fn running(&self) -> usize {
        self.shared.running.lock().len()
    }
}

/// A started job, listed under its key until it is dropped.
struct Job<K: Hash + Eq> {
    shared: Arc<Shared<K>>,
    key: K,
}

impl<K: Hash + Eq + Clone> Job<K> {
    fn start(shared: &Arc<Shared<K>>, key: K) -> Option<Self> {
        let mut running = shared.running.lock();
        (running.len() < shared.limit && running.insert(key.clone())).then(|| Self {
            shared: Arc::clone(shared),
            key,
        })
    }

    async fn run<T, D, C, P, A>(self, decide: D, commit: C)
    where
        D: Future<Output = Option<T>>,
        C: FnOnce(T) -> P,
        P: Future<Output = A>,
        A: FnOnce(),
    {
        let shared = &self.shared;
        let job = async {
            let Some(decided) = decide.await else {
                return;
            };
            let _turn = shared.commits.lock().await;
            let apply = commit(decided).await;
            if (shared.current)(&self.key) {
                apply();
            }
        };
        let _ = epics_base_rs::runtime::task::timeout(shared.time_limit, job).await;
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
    //! starts, decisions, commit releases, reloads and the passing of time.

    use super::*;
    use proptest::prelude::*;
    use std::collections::{BTreeMap, VecDeque};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use tokio::sync::oneshot;

    const LIMIT: usize = 3;
    const NAMES: u8 = 3;

    /// A name and the version of its list it was decided on.
    type Key = (u8, u32);

    #[derive(Debug, Clone)]
    enum Op {
        Start(u8),
        Decide { pick: usize, commits: bool },
        Release,
        Reload(u8),
        Elapse(u64),
    }

    fn op() -> impl Strategy<Value = Op> {
        prop_oneof![
            4 => (0..NAMES).prop_map(Op::Start),
            3 => (any::<usize>(), any::<bool>())
                .prop_map(|(pick, commits)| Op::Decide { pick, commits }),
            3 => Just(Op::Release),
            1 => (0..NAMES).prop_map(Op::Reload),
            1 => (0..40u64).prop_map(Op::Elapse),
        ]
    }

    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Phase {
        Deciding,
        Committing,
    }

    /// What the rules say the work holds.
    struct Model {
        now: u64,
        versions: [u32; NAMES as usize],
        jobs: BTreeMap<Key, (u64, Phase)>,
        turns: VecDeque<Key>,
        applied: Vec<Key>,
    }

    impl Model {
        fn start(&mut self, name: u8) -> Option<Key> {
            let key = (name, self.versions[name as usize]);
            if self.jobs.len() >= LIMIT || self.jobs.contains_key(&key) {
                return None;
            }
            self.jobs.insert(key, (self.now, Phase::Deciding));
            Some(key)
        }

        fn deciding(&self) -> Vec<Key> {
            let deciding = self.jobs.iter().filter(|(_, (_, p))| *p == Phase::Deciding);
            deciding.map(|(k, _)| *k).collect()
        }

        fn decide(&mut self, key: Key, commits: bool) {
            if commits {
                self.jobs
                    .insert(key, (self.jobs[&key].0, Phase::Committing));
                self.turns.push_back(key);
            } else {
                self.jobs.remove(&key);
            }
        }

        fn release(&mut self) -> Option<Key> {
            let key = self.turns.pop_front()?;
            if key.1 == self.versions[key.0 as usize] {
                self.applied.push(key);
            }
            self.jobs.remove(&key);
            Some(key)
        }

        fn elapse(&mut self, secs: u64) {
            self.now += secs;
            let limit = SEARCH_WORK_TIME_LIMIT.as_secs();
            let now = self.now;
            self.jobs.retain(|_, (started, _)| now - *started < limit);
            let jobs = &self.jobs;
            self.turns.retain(|k| jobs.contains_key(k));
        }
    }

    /// The work under test, and what its jobs did.
    struct Rig {
        work: SearchWork<Key>,
        versions: Arc<parking_lot::Mutex<[u32; NAMES as usize]>>,
        decide: BTreeMap<Key, oneshot::Sender<bool>>,
        release: Arc<parking_lot::Mutex<BTreeMap<Key, oneshot::Sender<()>>>>,
        preparing: Arc<AtomicUsize>,
        most_preparing: Arc<AtomicUsize>,
        applied: Arc<parking_lot::Mutex<Vec<Key>>>,
    }

    impl Rig {
        fn new() -> Self {
            let versions = Arc::new(parking_lot::Mutex::new([0; NAMES as usize]));
            let current = {
                let versions = Arc::clone(&versions);
                move |k: &Key| versions.lock()[k.0 as usize] == k.1
            };
            Self {
                work: SearchWork::new(LIMIT, current),
                versions,
                decide: BTreeMap::new(),
                release: Arc::default(),
                preparing: Arc::default(),
                most_preparing: Arc::default(),
                applied: Arc::default(),
            }
        }

        fn start(&mut self, reactor: &Reactor, name: u8) -> bool {
            let key = (name, self.versions.lock()[name as usize]);
            let (decided, decision) = oneshot::channel::<bool>();
            let (release, released) = oneshot::channel();
            let (preparing, most) = (self.preparing.clone(), self.most_preparing.clone());
            let applied = self.applied.clone();
            let releases = self.release.clone();
            let commit = move |key: Key| async move {
                releases.lock().insert(key, release);
                let _preparing = Preparing::enter(preparing, &most);
                let _ = released.await;
                move || applied.lock().push(key)
            };
            let decide = async move { decision.await.unwrap_or(false).then_some(key) };
            let search = SearchContext::new(SocketAddr::from(([127, 0, 0, 1], 5076)), reactor);
            let started = self.work.start(&search, key, decide, commit);
            if started {
                self.decide.insert(key, decided);
            }
            started
        }
    }

    /// One commit being prepared, counted until it is dropped.
    struct Preparing(Arc<AtomicUsize>);

    impl Preparing {
        fn enter(preparing: Arc<AtomicUsize>, most: &AtomicUsize) -> Self {
            let now = preparing.fetch_add(1, Ordering::SeqCst) + 1;
            most.fetch_max(now, Ordering::SeqCst);
            Self(preparing)
        }
    }

    impl Drop for Preparing {
        fn drop(&mut self) {
            self.0.fetch_sub(1, Ordering::SeqCst);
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
            let mut rig = Rig::new();
            let mut model = Model {
                now: 0,
                versions: [0; NAMES as usize],
                jobs: BTreeMap::new(),
                turns: VecDeque::new(),
                applied: Vec::new(),
            };
            for op in ops {
                match op {
                    Op::Start(name) => {
                        let expected = model.start(name).is_some();
                        prop_assert_eq!(rig.start(&reactor, name), expected, "start {}", name);
                    }
                    Op::Decide { pick, commits } => {
                        let deciding = model.deciding();
                        if let Some(&key) = deciding.get(pick % deciding.len().max(1)) {
                            model.decide(key, commits);
                            let _ = rig
                                .decide
                                .remove(&key)
                                .expect("a deciding job")
                                .send(commits);
                        }
                    }
                    Op::Release => {
                        if let Some(key) = model.release() {
                            let release = rig.release.lock().remove(&key);
                            let _ = release.expect("the job holding the turn").send(());
                        }
                    }
                    Op::Reload(name) => {
                        model.versions[name as usize] += 1;
                        rig.versions.lock()[name as usize] += 1;
                    }
                    Op::Elapse(secs) => {
                        model.elapse(secs);
                        tokio::time::advance(Duration::from_secs(secs)).await;
                        let jobs = &model.jobs;
                        rig.decide.retain(|k, _| jobs.contains_key(k));
                    }
                }
                settle().await;
                prop_assert_eq!(rig.work.running(), model.jobs.len());
                prop_assert_eq!(&*rig.applied.lock(), &model.applied);
                prop_assert!(rig.most_preparing.load(Ordering::SeqCst) <= 1);
            }
            Ok(())
        })
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(256))]

        /// One job per key, `LIMIT` at once, each ended at the time limit,
        /// commits one at a time and none for a key no longer current.
        #[test]
        fn search_work_follows_its_rules(ops in proptest::collection::vec(op(), 1..60)) {
            check(ops)?;
        }
    }
}
