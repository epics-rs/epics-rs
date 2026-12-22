//! Bounds on what a client's request may have the gateway wait for: a name
//! server or a slow mount. Such work gets no thread of the runtime's blocking
//! pool, which the put log and its puts need.

use tokio::sync::{Semaphore, SemaphorePermit};

#[cfg(tokio_backend)]
pub(crate) use names::Lookups;

/// So many callers, so many of them with their work running. The next caller
/// is refused at once.
pub(crate) struct Lane {
    what: &'static str,
    callers: Semaphore,
    running: Semaphore,
}

pub(crate) struct Caller {
    lane: &'static Lane,
    _place: SemaphorePermit<'static>,
}

impl Lane {
    pub(crate) const fn new(what: &'static str, callers: usize, running: usize) -> Self {
        Self {
            what,
            callers: Semaphore::const_new(callers),
            running: Semaphore::const_new(running),
        }
    }

    pub(crate) fn enter(&'static self) -> Result<Caller, String> {
        match self.callers.try_acquire() {
            Ok(place) => Ok(Caller {
                lane: self,
                _place: place,
            }),
            Err(_) => Err(format!("too many {} in progress", self.what)),
        }
    }

    #[cfg(test)]
    pub(crate) fn free_turns(&self) -> usize {
        self.running.available_permits()
    }
}

impl Caller {
    /// The turn goes with the work, not with this caller: work goes on when
    /// its caller leaves.
    pub(crate) async fn turn(&self) -> SemaphorePermit<'static> {
        let turn = self.lane.running.acquire().await;
        turn.expect("a lane is never closed")
    }
}

#[cfg(any(tokio_backend, test))]
mod names {
    use std::collections::BTreeMap;
    use std::net::SocketAddr;
    use std::panic::AssertUnwindSafe;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Weak};

    use epics_base_rs::runtime::background::facility::contain;
    use epics_base_rs::runtime::offload::{MAX_OFFLOAD_WORKERS, OffloadPool};
    use epics_base_rs::runtime::task::ThreadPriority;
    use parking_lot::Mutex;
    use tokio::sync::watch;

    use super::Lane;

    type Answer = Result<SocketAddr, String>;

    const CALLERS: usize = 64;

    /// Host names looked up for clients, each once at a time.
    pub(crate) struct Lookups {
        lookup: fn(&str) -> Answer,
        /// A lookup has its turn before it goes to the pool, which so never
        /// queues one.
        pool: OffloadPool,
        lane: Lane,
        /// Each held by its callers and its lookup alone.
        asked: Mutex<BTreeMap<String, Weak<Ask>>>,
    }

    struct Ask {
        of: &'static Lookups,
        name: String,
        /// Set by the one caller that sends the lookup off.
        sent: AtomicBool,
        answer: watch::Sender<Option<Answer>>,
    }

    impl Lookups {
        pub(crate) const fn new(lookup: fn(&str) -> Answer) -> Self {
            Self {
                lookup,
                pool: OffloadPool::new("pvaGwNames", ThreadPriority::Low),
                lane: Lane::new("name lookups", CALLERS, MAX_OFFLOAD_WORKERS),
                asked: Mutex::new(BTreeMap::new()),
            }
        }

        pub(crate) async fn address_of(&'static self, name: &str) -> Answer {
            let caller = self.lane.enter()?;
            let ask = self.ask(name);
            let turn = tokio::select! {
                biased;
                answer = ask.answered() => return answer,
                turn = caller.turn() => turn,
            };
            if ask.sent.swap(true, Ordering::Relaxed) {
                drop(turn);
            } else {
                let sent = Arc::clone(&ask);
                let lookup = move || {
                    let answer = contain(AssertUnwindSafe(|| (self.lookup)(&sent.name)))
                        .unwrap_or_else(|_| Err(format!("name lookup of '{}' failed", sent.name)));
                    drop(turn);
                    sent.answer(answer);
                };
                if let Err(e) = self.pool.spawn(lookup) {
                    ask.answer(Err(format!("no thread to look up '{name}' on: {e}")));
                }
            }
            ask.answered().await
        }

        fn ask(&'static self, name: &str) -> Arc<Ask> {
            let mut asked = self.asked.lock();
            if let Some(ask) = asked.get(name).and_then(Weak::upgrade) {
                return ask;
            }
            let ask = Arc::new(Ask {
                of: self,
                name: name.to_owned(),
                sent: AtomicBool::new(false),
                answer: watch::Sender::new(None),
            });
            asked.insert(name.to_owned(), Arc::downgrade(&ask));
            ask
        }
    }

    impl Ask {
        async fn answered(&self) -> Answer {
            let mut answer = self.answer.subscribe();
            let answered = answer.wait_for(Option::is_some).await;
            let answered = answered.expect("`self` holds the sender");
            answered.clone().expect("waited for")
        }

        /// Whoever asks from here on has the name looked up again.
        fn answer(&self, answer: Answer) {
            self.leave();
            self.answer.send_replace(Some(answer));
        }

        fn leave(&self) {
            let mut asked = self.of.asked.lock();
            if asked
                .get(&self.name)
                .is_some_and(|ask| std::ptr::eq(ask.as_ptr(), self))
            {
                asked.remove(&self.name);
            }
        }
    }

    impl Drop for Ask {
        fn drop(&mut self) {
            self.leave();
        }
    }

    #[cfg(test)]
    mod tests {
        use std::future::Future;
        use std::pin::Pin;
        use std::sync::atomic::AtomicUsize;

        use futures_util::FutureExt;
        use futures_util::future::join_all;
        use parking_lot::Condvar;

        use super::*;

        /// A name server that answers once it is up.
        struct Dns {
            up: Mutex<bool>,
            came_up: Condvar,
            running: AtomicUsize,
            most: AtomicUsize,
            lookups: AtomicUsize,
        }

        impl Dns {
            const fn new() -> Self {
                Self {
                    up: Mutex::new(false),
                    came_up: Condvar::new(),
                    running: AtomicUsize::new(0),
                    most: AtomicUsize::new(0),
                    lookups: AtomicUsize::new(0),
                }
            }

            fn lookup(&self, name: &str) -> Answer {
                self.lookups.fetch_add(1, Ordering::SeqCst);
                let running = self.running.fetch_add(1, Ordering::SeqCst) + 1;
                self.most.fetch_max(running, Ordering::SeqCst);
                self.came_up.wait_while(&mut self.up.lock(), |up| !*up);
                self.running.fetch_sub(1, Ordering::SeqCst);
                address(name)
            }

            fn comes_up(&self) {
                *self.up.lock() = true;
                self.came_up.notify_all();
            }
        }

        /// `h<n>` has the port `n`; any other name is unknown.
        fn address(name: &str) -> Answer {
            let port = name.strip_prefix('h').and_then(|n| n.parse().ok());
            port.map(|port| ([127, 0, 0, 1], port).into())
                .ok_or_else(|| format!("no {name}"))
        }

        type Asking = Pin<Box<dyn Future<Output = Answer> + Send>>;

        /// A caller as far as it gets without waiting.
        fn ask(of: &'static Lookups, name: String) -> Asking {
            let mut asking: Asking = Box::pin(async move { of.address_of(&name).await });
            assert!((&mut asking).now_or_never().is_none());
            asking
        }

        fn nothing_is_left(of: &'static Lookups) {
            assert_eq!(of.asked.lock().len(), 0);
            assert_eq!(of.lane.callers.available_permits(), CALLERS);
            assert_eq!(of.lane.free_turns(), MAX_OFFLOAD_WORKERS);
            assert_eq!(of.pool.queue_depth().0, 0);
        }

        /// The last caller there is room for waits and is answered; the next
        /// is refused at once, also for a name being looked up, and is served
        /// again once one has left. At most [`MAX_OFFLOAD_WORKERS`] lookups
        /// run.
        #[epics_base_rs::epics_test]
        async fn a_crowd_is_bounded_and_the_caller_over_it_refused_at_once() {
            static DNS: Dns = Dns::new();
            static OF: Lookups = Lookups::new(|name| DNS.lookup(name));
            let mut asking: Vec<_> = (0..CALLERS).map(|n| ask(&OF, format!("h{n}"))).collect();
            for name in ["h0", "other"] {
                let refused = OF.address_of(name).now_or_never().expect("at once");
                assert_eq!(refused, Err("too many name lookups in progress".to_owned()));
            }
            drop(asking.pop());
            asking.push(ask(&OF, "other".to_owned()));
            assert!(OF.pool.worker_count() <= MAX_OFFLOAD_WORKERS);
            DNS.comes_up();
            let answers = join_all(asking).await;
            let names = (0..CALLERS - 1).map(|n| format!("h{n}"));
            for (name, answer) in names.chain(["other".to_owned()]).zip(answers) {
                assert_eq!(answer, address(&name));
            }
            assert!(DNS.most.load(Ordering::SeqCst) <= MAX_OFFLOAD_WORKERS);
            assert_eq!(DNS.lookups.load(Ordering::SeqCst), CALLERS);
            nothing_is_left(&OF);
        }

        /// A name many ask for is looked up once at a time, also when the
        /// caller that sent the lookup off leaves; who asks after the answer
        /// has it looked up again.
        #[epics_base_rs::epics_test]
        async fn one_name_is_looked_up_once_at_a_time() {
            static DNS: Dns = Dns::new();
            static OF: Lookups = Lookups::new(|name| DNS.lookup(name));
            let first = ask(&OF, "h7".to_owned());
            let others: Vec<_> = (0..20).map(|_| ask(&OF, "h7".to_owned())).collect();
            drop(first);
            let late = ask(&OF, "h7".to_owned());
            assert_eq!(OF.lane.free_turns(), MAX_OFFLOAD_WORKERS - 1);
            DNS.comes_up();
            for answer in join_all(others).await {
                assert_eq!(answer, address("h7"));
            }
            assert_eq!(late.await, address("h7"));
            assert_eq!(DNS.lookups.load(Ordering::SeqCst), 1);
            assert_eq!(OF.address_of("h7").await, address("h7"));
            assert_eq!(DNS.lookups.load(Ordering::SeqCst), 2);
            nothing_is_left(&OF);
        }

        /// Callers that leave free their places at once and no lookup is made
        /// for them, but a lookup already running keeps its turn.
        #[epics_base_rs::epics_test]
        async fn callers_that_leave_free_their_places_and_no_running_turn() {
            static DNS: Dns = Dns::new();
            static OF: Lookups = Lookups::new(|name| DNS.lookup(name));
            for n in 0..MAX_OFFLOAD_WORKERS {
                drop(ask(&OF, format!("h{n}")));
            }
            for n in 0..3 * CALLERS {
                drop(ask(&OF, format!("gone{n}")));
            }
            assert_eq!(OF.lane.free_turns(), 0);
            assert_eq!(OF.asked.lock().len(), MAX_OFFLOAD_WORKERS);
            let last = ask(&OF, "h9".to_owned());
            DNS.comes_up();
            assert_eq!(last.await, address("h9"));
            assert_eq!(DNS.lookups.load(Ordering::SeqCst), MAX_OFFLOAD_WORKERS + 1);
        }

        /// A lookup that panics is an error, and gives its turn back.
        #[epics_base_rs::epics_test]
        async fn a_lookup_that_panics_is_an_error() {
            static OF: Lookups = Lookups::new(|_| panic!("the lookup fails"));
            for _ in 0..2 * MAX_OFFLOAD_WORKERS {
                let failed = Err("name lookup of 'h1' failed".to_owned());
                assert_eq!(OF.address_of("h1").await, failed);
            }
            nothing_is_left(&OF);
        }
    }
}
