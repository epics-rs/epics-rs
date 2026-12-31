//! Bounds on what a client's request may have the gateway wait for: a name
//! server or a slow mount. Such work gets no thread of the runtime's blocking
//! pool, which the put log and its puts need.

use std::collections::{BTreeMap, HashMap};
use std::net::Ipv4Addr;
use std::sync::mpsc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::HELPER_BAND;
use epics_base_rs::runtime::time::deadline_from_now;
use parking_lot::Mutex;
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

    #[cfg(test)]
    pub(crate) fn free_places(&self) -> usize {
        self.callers.available_permits()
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

/// The host names in the HAGs of ACF files, looked up side by side, each once
/// at a time: loads that ask for one a dead name server holds take no thread
/// more.
pub(crate) struct HagNames {
    look_up: fn(&str) -> Vec<Ipv4Addr>,
    pool: OffloadPool,
    /// The names being looked up, each with the loads that ask for it.
    asked: Mutex<BTreeMap<String, Vec<mpsc::Sender<Answered>>>>,
}

#[derive(Clone)]
struct Answered {
    name: String,
    /// When its lookup began.
    asked: Instant,
    addresses: Vec<Ipv4Addr>,
}

pub(crate) static HAG_NAMES: HagNames = HagNames::new(addresses_of);

/// The IPv4 addresses of `name`, asked for alone. A question for IPv6 ones too
/// has no answer while a name server drops it, and where the host has none
/// goes on through resolv.conf's `search` list to a host of another domain.
#[cfg(all(unix, not(target_os = "rtems")))]
fn addresses_of(name: &str) -> Vec<Ipv4Addr> {
    let mut found = Vec::new();
    let Ok(node) = std::ffi::CString::new(name) else {
        return found;
    };
    // SAFETY: an all-zero `addrinfo` is a valid hint.
    let mut hint: libc::addrinfo = unsafe { std::mem::zeroed() };
    hint.ai_family = libc::AF_INET;
    hint.ai_socktype = libc::SOCK_STREAM;
    let mut result: *mut libc::addrinfo = std::ptr::null_mut();
    // SAFETY: `node` is NUL-terminated, `hint` and `result` outlive the call.
    if unsafe { libc::getaddrinfo(node.as_ptr(), std::ptr::null(), &hint, &mut result) } != 0 {
        return found;
    }
    let mut next = result;
    // SAFETY: `next` walks the list `getaddrinfo` returned, freed below.
    while let Some(entry) = unsafe { next.as_ref() } {
        next = entry.ai_next;
        if entry.ai_family != libc::AF_INET || entry.ai_addr.is_null() {
            continue;
        }
        // SAFETY: an `AF_INET` entry's `ai_addr` is a `sockaddr_in`.
        let sin = unsafe { &*(entry.ai_addr as *const libc::sockaddr_in) };
        let address = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
        if !found.contains(&address) {
            found.push(address);
        }
    }
    // SAFETY: `result` came from a successful `getaddrinfo` and is freed once.
    unsafe { libc::freeaddrinfo(result) };
    found
}

/// `std` has no lookup of one family.
#[cfg(not(all(unix, not(target_os = "rtems"))))]
fn addresses_of(name: &str) -> Vec<Ipv4Addr> {
    use std::net::{SocketAddr, ToSocketAddrs};
    let mut found = Vec::new();
    for address in (name, 0).to_socket_addrs().into_iter().flatten() {
        if let SocketAddr::V4(address) = address
            && !found.contains(address.ip())
        {
            found.push(*address.ip());
        }
    }
    found
}

impl HagNames {
    pub(crate) const fn new(look_up: fn(&str) -> Vec<Ipv4Addr>) -> Self {
        Self {
            look_up,
            pool: OffloadPool::with_max_workers("pvaGwHags", HELPER_BAND, 64),
            asked: Mutex::new(BTreeMap::new()),
        }
    }

    /// The addresses of `names`: blocks until each is looked up, for `wait` at
    /// most. Addresses count from a lookup an earlier load began too; that
    /// there are none does not, for the name server may have come back since.
    pub(crate) fn look_up(
        &'static self,
        names: Vec<String>,
        wait: Duration,
    ) -> HashMap<String, Vec<Ipv4Addr>> {
        let began = Instant::now();
        let until = deadline_from_now(wait);
        let (load, answers) = mpsc::channel();
        let mut open = names.len();
        for name in names {
            self.ask(name, &load);
        }
        let mut found = HashMap::new();
        while open > 0 {
            let left = until.saturating_duration_since(Instant::now());
            let Ok(answered) = answers.recv_timeout(left) else {
                break;
            };
            if answered.addresses.is_empty() && answered.asked < began {
                self.ask(answered.name, &load);
            } else {
                open -= 1;
                found.insert(answered.name, answered.addresses);
            }
        }
        found
    }

    fn ask(&'static self, name: String, load: &mpsc::Sender<Answered>) {
        let mut asked = self.asked.lock();
        if let Some(loads) = asked.get_mut(&name) {
            loads.push(load.clone());
            return;
        }
        asked.insert(name.clone(), vec![load.clone()]);
        drop(asked);
        let looked_up = name.clone();
        let look_up = move || {
            let asked = Instant::now();
            let addresses = (self.look_up)(&looked_up);
            self.answer(looked_up, asked, addresses);
        };
        if let Err(e) = self.pool.spawn(look_up) {
            tracing::warn!("pva-gateway: no thread to look up host '{name}' on: {e}");
            self.answer(name, Instant::now(), Vec::new());
        }
    }

    fn answer(&self, name: String, asked: Instant, addresses: Vec<Ipv4Addr>) {
        let loads = self.asked.lock().remove(&name);
        let answered = Answered {
            name,
            asked,
            addresses,
        };
        for load in loads.into_iter().flatten() {
            let _ = load.send(answered.clone());
        }
    }
}

#[cfg(test)]
mod hag_tests {
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    use fact_budget::FACT_BUDGET;
    use parking_lot::Condvar;

    use super::*;

    /// A name server that knows `h<n>` and answers for the others once it is
    /// up.
    struct Dns {
        up: Mutex<bool>,
        came_up: Condvar,
        lookups: AtomicUsize,
    }

    const SLOW: Ipv4Addr = Ipv4Addr::new(10, 9, 9, 9);

    impl Dns {
        const fn new() -> Self {
            Self {
                up: Mutex::new(false),
                came_up: Condvar::new(),
                lookups: AtomicUsize::new(0),
            }
        }

        fn look_up(&self, name: &str) -> Vec<Ipv4Addr> {
            if let Some(n) = name.strip_prefix('h').and_then(|n| n.parse().ok()) {
                return vec![[10, 0, 0, n].into(), [10, 0, 1, n].into()];
            }
            self.lookups.fetch_add(1, Ordering::SeqCst);
            self.came_up.wait_while(&mut self.up.lock(), |up| !*up);
            vec![SLOW]
        }

        fn comes_up(&self) {
            *self.up.lock() = true;
            self.came_up.notify_all();
        }
    }

    fn come_true(what: impl Fn() -> bool) {
        let until = deadline_from_now(FACT_BUDGET);
        while !what() {
            assert!(Instant::now() < until);
            std::thread::yield_now();
        }
    }

    /// Names a name server says nothing of hold up neither the others in the
    /// file nor its load for longer than the wait. The next load asks for none
    /// of them twice, and has their addresses if the name server is back.
    #[test]
    fn dead_names_cost_a_load_its_wait_and_no_thread_more() {
        static DNS: Dns = Dns::new();
        static OF: HagNames = HagNames::new(|n| DNS.look_up(n));
        let dead: Vec<_> = (0..40).map(|n| format!("dead{n}")).collect();
        let with_known = |known: &str| dead.iter().cloned().chain([known.into()]).collect();

        let found = OF.look_up(with_known("h1"), Duration::from_secs(1));
        let h1 = vec![[10, 0, 0, 1].into(), [10, 0, 1, 1].into()];
        assert_eq!(found, HashMap::from([("h1".to_string(), h1)]));
        let found = OF.look_up(with_known("h2"), Duration::from_secs(1));
        assert_eq!(found.keys().collect::<Vec<_>>(), ["h2"]);
        come_true(|| DNS.lookups.load(Ordering::SeqCst) == 40);

        let again = dead.clone();
        let load = std::thread::spawn(|| OF.look_up(again, FACT_BUDGET));
        come_true(|| OF.asked.lock().values().all(|loads| loads.len() == 3));
        DNS.comes_up();
        assert_eq!(load.join().unwrap().len(), 40);
        assert_eq!(DNS.lookups.load(Ordering::SeqCst), 40);
    }

    /// Loads that name one host at the same time all get its addresses, from
    /// one lookup.
    #[test]
    fn loads_share_the_lookup_of_a_name() {
        static DNS: Dns = Dns::new();
        static OF: HagNames = HagNames::new(|n| DNS.look_up(n));
        let load = || std::thread::spawn(|| OF.look_up(vec!["slow".into()], FACT_BUDGET));
        let loads = [load(), load(), load()];
        come_true(|| OF.asked.lock().get("slow").is_some_and(|l| l.len() == 3));
        DNS.comes_up();
        for load in loads {
            assert_eq!(load.join().unwrap()["slow"], [SLOW]);
        }
        assert_eq!(DNS.lookups.load(Ordering::SeqCst), 1);
    }

    /// A load that finds a name being looked up since before it began takes the
    /// addresses that come of it, but asks again where none do: the name
    /// server may have come back. Its own lookup's word is final.
    #[test]
    fn an_earlier_loads_lookup_does_not_tell_a_load_there_is_no_address() {
        static DNS: Dns = Dns::new();
        static KNOWS: AtomicBool = AtomicBool::new(false);
        static OF: HagNames = HagNames::new(|n| {
            let knows = KNOWS.load(Ordering::SeqCst);
            let found = DNS.look_up(n);
            if knows { found } else { Vec::new() }
        });
        let lookups = || DNS.lookups.load(Ordering::SeqCst);
        let slow = || vec!["slow".to_string()];
        assert!(OF.look_up(slow(), Duration::ZERO).is_empty());
        come_true(|| lookups() == 1);
        KNOWS.store(true, Ordering::SeqCst);
        let load = std::thread::spawn(move || OF.look_up(slow(), FACT_BUDGET));
        come_true(|| OF.asked.lock().get("slow").is_some_and(|l| l.len() == 2));
        DNS.comes_up();
        assert_eq!(load.join().unwrap()["slow"], [SLOW]);
        assert_eq!(lookups(), 2);

        KNOWS.store(false, Ordering::SeqCst);
        assert!(OF.look_up(slow(), FACT_BUDGET)["slow"].is_empty());
        assert_eq!(lookups(), 3);
    }

    /// A client that has the gateway load its ACF waits for the hosts in it.
    #[cfg(all(tokio_backend, target_os = "linux"))]
    #[test]
    fn a_lookup_runs_above_the_workers() {
        use epics_base_rs::runtime::task::{current_thread_id, ioc_runtime_builder, thread_by_id};
        fn band() -> u32 {
            let row = thread_by_id(current_thread_id());
            row.expect("the thread is listed").epics_priority()
        }
        static OF: HagNames = HagNames::new(|_| vec![band().into()]);
        let rt = ioc_runtime_builder().worker_threads(1).build().unwrap();
        let workers = rt.block_on(rt.spawn(async { band() })).unwrap();
        let lookup = u32::from(OF.look_up(vec!["h".into()], FACT_BUDGET)["h"][0]);
        assert!(lookup > workers, "at {lookup}, the workers at {workers}");
    }

    /// The resolver itself: a host has its IPv4 addresses, each once, also
    /// where /etc/hosts names it on two lines, and what is no host has none.
    #[test]
    fn a_host_has_each_of_its_ipv4_addresses_once() {
        assert_eq!(addresses_of("localhost"), [Ipv4Addr::LOCALHOST]);
        for no_host in ["::1", "a\0b"] {
            assert!(addresses_of(no_host).is_empty(), "{no_host}");
        }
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
    use epics_base_rs::runtime::task::HELPER_BAND;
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
                pool: OffloadPool::new("pvaGwNames", HELPER_BAND),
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

        /// A client that asks for the status waits for its host name.
        #[cfg(all(tokio_backend, target_os = "linux"))]
        #[test]
        fn a_lookup_runs_above_the_workers() {
            use epics_base_rs::runtime::task::{
                current_thread_id, ioc_runtime_builder, thread_by_id,
            };
            fn band() -> u32 {
                let row = thread_by_id(current_thread_id());
                row.expect("the thread is listed").epics_priority()
            }
            static OF: Lookups = Lookups::new(|_| Err(band().to_string()));
            let rt = ioc_runtime_builder().worker_threads(1).build().unwrap();
            let asked = rt.spawn(async { (band(), OF.address_of("h1").await) });
            let (workers, lookup) = rt.block_on(asked).unwrap();
            let lookup: u32 = lookup.unwrap_err().parse().unwrap();
            assert!(lookup > workers, "at {lookup}, the workers at {workers}");
        }
    }
}
