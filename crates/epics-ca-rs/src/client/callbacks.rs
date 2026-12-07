//! The thread a client runs its users' code on.
//!
//! libca calls a context's subscription callbacks, get callbacks and
//! exception handler under the context's callback lock, on its own
//! auxiliary threads (`tcpiiu.cpp:502`, `cac.cpp:867`, `cac.cpp:1082-1119`,
//! `tcpRecvWatchdog.cpp:75`), so one that blocks holds that context and no
//! other. Here each of them is a job on the client's [`CallbackLane`]: one
//! thread of its own, never a runtime worker nor a thread a circuit or the
//! coordinator runs on, taking the jobs one at a time in the order queued.

use std::cell::Cell;
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

use epics_base_rs::runtime::background::{DedicatedExecutor, facility};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Reactor, ThreadPriority};

use super::types::Delivery;

/// libca runs the callbacks on `CAC-TCP-recv`, one band below the thread
/// that created the context (`tcpiiu.cpp:677`).
const CALLBACK_PRIORITY: ThreadPriority =
    ThreadPriority::Custom(ThreadPriority::Medium.value() - 1);

type Job = Box<dyn FnOnce() + Send>;

thread_local! {
    static IN_CALLBACK: Cell<bool> = const { Cell::new(false) };
}

/// Whether the calling thread is running a client's user code: libca's
/// `caClientCallbackThreadId` (`tcpiiu.cpp:459`, `:1719`).
pub(crate) fn in_callback() -> bool {
    IN_CALLBACK.get()
}

/// Run `job` as user code, wherever it runs.
fn call(job: impl FnOnce()) {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            IN_CALLBACK.set(self.0);
        }
    }
    let _restore = Restore(IN_CALLBACK.replace(true));
    job();
}

enum Msg {
    Run(Job),
    /// The executor the lane runs on, so the lane drops it on its own
    /// thread when it ends, where dropping it joins nothing.
    Hold(DedicatedExecutor),
    End,
}

/// A client's queue of user code. Jobs run one at a time in the order
/// queued; once the lane has ended and run every job queued before, a job
/// runs where it is queued.
#[derive(Clone)]
pub(crate) struct CallbackLane {
    tx: mpsc::UnboundedSender<Msg>,
    shared: Arc<Shared>,
}

#[derive(Default)]
struct Shared {
    /// Jobs queued and not yet returned.
    queued: AtomicUsize,
    /// Jobs ever queued: the number of the newest.
    sent: AtomicU64,
    /// The release job queued last, by number, with the deliveries it
    /// holds until it runs.
    releasing: parking_lot::Mutex<Option<(u64, Arc<Releases>)>>,
    /// The jobs the closed channel refuses.
    tail: parking_lot::Mutex<Tail>,
}

/// The deliveries a release job drops, at most one per circuit; `None` once
/// the job has taken them.
type Releases = parking_lot::Mutex<Option<Vec<Delivery>>>;

#[derive(Default)]
struct Tail {
    jobs: VecDeque<Job>,
    /// A thread is running `jobs`: the lane's own from `Msg::End` until it
    /// has run every job queued, then the first caller to find none running.
    running: bool,
}

/// The owner of a client's lane: dropping it ends the lane once the jobs
/// queued before have run.
pub(crate) struct CallbackThread(CallbackLane);

impl CallbackThread {
    /// Start the lane's thread, with `reactor`'s runtime entered while its
    /// jobs run, so user code can spawn and time as it could on the reactor.
    pub(crate) fn start(reactor: &Reactor) -> std::io::Result<Self> {
        let exec = DedicatedExecutor::new("CAC-cb", CALLBACK_PRIORITY, 1)?;
        let (tx, rx) = mpsc::unbounded_channel();
        let shared = Arc::<Shared>::default();
        drop(reactor.spawn_on(&exec, drain(rx, shared.clone())));
        let _ = tx.send(Msg::Hold(exec));
        Ok(Self(CallbackLane { tx, shared }))
    }

    pub(crate) fn lane(&self) -> &CallbackLane {
        &self.0
    }

    /// [`CallbackLane::inline`]'s owner.
    #[cfg(test)]
    pub(crate) fn inline() -> Self {
        Self(CallbackLane::inline())
    }
}

impl Drop for CallbackThread {
    fn drop(&mut self) {
        let _ = self.0.tx.send(Msg::End);
    }
}

async fn drain(mut rx: mpsc::UnboundedReceiver<Msg>, shared: Arc<Shared>) {
    let mut _exec = None;
    while let Some(msg) = rx.recv().await {
        match msg {
            Msg::Run(job) => shared.run(job),
            Msg::Hold(exec) => _exec = Some(exec),
            Msg::End => break,
        }
    }
    // Every job the channel refuses from here joins the tail, which this
    // thread runs after the jobs already queued.
    shared.tail.lock().running = true;
    rx.close();
    // Not `try_recv`: it finds the channel empty while a send the channel
    // took is still claiming its slot.
    while let Some(msg) = rx.recv().await {
        if let Msg::Run(job) = msg {
            shared.run(job);
        }
    }
    shared.run_tail();
}

impl Shared {
    /// The one place a job runs. Its captures drop inside it, so a panic
    /// from its body or their destructors ends here, and the lane's counts
    /// and the thread draining it go on.
    fn run(&self, job: Job) {
        let _ = facility::contain(std::panic::AssertUnwindSafe(|| call(job)));
        self.queued.fetch_sub(1, Ordering::SeqCst);
    }

    /// Run the tail until it is empty, for the thread that set `running`.
    fn run_tail(&self) {
        loop {
            let mut tail = self.tail.lock();
            let Some(job) = tail.jobs.pop_front() else {
                tail.running = false;
                return;
            };
            drop(tail);
            self.run(job);
        }
    }
}

impl CallbackLane {
    /// Run `job` after every job queued before it.
    pub(crate) fn run(&self, job: impl FnOnce() + Send + 'static) {
        self.queue(Box::new(job));
    }

    /// [`Self::run`], returning the job's number.
    fn queue(&self, job: Job) -> u64 {
        self.shared.queued.fetch_add(1, Ordering::SeqCst);
        let number = self.shared.sent.fetch_add(1, Ordering::SeqCst) + 1;
        if let Err(mpsc::error::SendError(Msg::Run(job))) = self.tx.send(Msg::Run(job)) {
            let mut tail = self.shared.tail.lock();
            tail.jobs.push_back(job);
            if !std::mem::replace(&mut tail.running, true) {
                drop(tail);
                self.shared.run_tail();
            }
        }
        number
    }

    /// Resolved once every job queued before has returned. Test-only: no
    /// client path waits for user code.
    #[cfg(test)]
    pub(crate) async fn drained(&self) {
        let (done, returned) = epics_base_rs::runtime::sync::oneshot::channel();
        self.run(move || {
            let _ = done.send(());
        });
        let _ = returned.await;
    }

    /// Drop `delivery` once every job queued before it has returned, so the
    /// replies it fences settle after the callbacks of the updates before
    /// them. With none queued that is now. A release job no other job has
    /// been queued behind takes it in, so releases add at most one job for
    /// each job they wait on.
    pub(crate) fn release(&self, delivery: Delivery) {
        if self.shared.queued.load(Ordering::SeqCst) == 0 {
            return;
        }
        let mut releasing = self.shared.releasing.lock();
        if let Some((number, releases)) = releasing.as_ref()
            && *number == self.shared.sent.load(Ordering::SeqCst)
            && let Some(held) = releases.lock().as_mut()
        {
            let mut delivery = delivery;
            for same_circuit in held.iter_mut() {
                match same_circuit.merge(delivery) {
                    None => return,
                    Some(other) => delivery = other,
                }
            }
            held.push(delivery);
            return;
        }
        let releases = Arc::new(parking_lot::Mutex::new(Some(vec![delivery])));
        let taken = releases.clone();
        let number = self.queue(Box::new(move || drop(taken.lock().take())));
        *releasing = Some((number, releases));
    }

    /// A lane with no thread: each job runs where it is queued.
    #[cfg(test)]
    pub(crate) fn inline() -> Self {
        let (tx, _) = mpsc::unbounded_channel();
        Self {
            tx,
            shared: Arc::default(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::runtime::sync::oneshot;
    use std::sync::Mutex;
    use std::sync::mpsc as std_mpsc;

    use epics_base_rs::runtime::task::timeout;
    use fact_budget::FACT_BUDGET;

    /// A job whose captures panic as they drop is the job's own failure: the
    /// lane goes on running the jobs after it on its thread, and a job
    /// awaited behind it returns.
    #[epics_macros_rs::epics_test]
    async fn a_job_that_panics_leaves_the_lane_running() {
        struct PanicsOnDrop;
        impl Drop for PanicsOnDrop {
            fn drop(&mut self) {
                panic!("a user destructor's bug");
            }
        }
        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();

        let captured = PanicsOnDrop;
        lane.run(move || {
            let _kept = &captured;
        });
        let (ran_on, ran) = oneshot::channel();
        lane.run(move || {
            let _ = ran_on.send(in_callback() && std::thread::current().name() == Some("CAC-cb"));
        });
        let on_lane = timeout(FACT_BUDGET, ran)
            .await
            .expect("ran")
            .expect("not dropped");
        assert!(on_lane, "the job ran off the lane's thread");
        timeout(FACT_BUDGET, lane.drained())
            .await
            .expect("a job awaited behind the panics never returned");
    }

    /// Releases behind a busy job are held together: they queue one job, not
    /// one each, and none settles before the busy job returns.
    #[epics_macros_rs::epics_test]
    async fn releases_behind_a_busy_job_are_held_together() {
        use crate::client::types::{Answer, DeliveryFence};

        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let (entered_tx, entered) = oneshot::channel();
        let (open, gate) = std_mpsc::channel::<()>();
        lane.run(move || {
            let _ = entered_tx.send(());
            let _ = gate.recv_timeout(FACT_BUDGET);
        });
        timeout(FACT_BUDGET, entered).await.unwrap().unwrap();

        let fence = DeliveryFence::new();
        for _ in 0..1000 {
            lane.release(fence.forward());
        }
        assert_eq!(
            lane.shared.queued.load(Ordering::SeqCst),
            2,
            "the busy job and one release"
        );
        let mut settled = std::pin::pin!(Answer::new(Ok(()), fence.point()).settle());
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        assert!(
            std::future::Future::poll(settled.as_mut(), &mut cx).is_pending(),
            "settled before the job ahead of the releases returned"
        );
        open.send(()).unwrap();
        timeout(FACT_BUDGET, settled)
            .await
            .expect("settled once the job returned")
            .unwrap();
    }

    /// Every job queued while the lane ends runs: a send the channel took
    /// before it closed is received even when it lands after the drain
    /// found the channel empty.
    #[epics_macros_rs::epics_test]
    #[ignore = "stress: 512 spinning threads for about 40 s; run with --run-ignored only"]
    async fn every_job_queued_while_the_lane_ends_runs() {
        use std::sync::atomic::AtomicBool;
        use std::time::{Duration, Instant};

        const ROUNDS: usize = 3000;
        // Many more than the cores, slower together than the lane, so the
        // lane keeps up and many senders sit preempted at any instant.
        const SENDERS: usize = 512;
        const PACE: Duration = Duration::from_micros(100);

        struct Ticket {
            ran: bool,
            dropped: Arc<AtomicUsize>,
            lost: Arc<AtomicUsize>,
        }
        impl Drop for Ticket {
            fn drop(&mut self) {
                if !self.ran {
                    self.lost.fetch_add(1, Ordering::SeqCst);
                }
                self.dropped.fetch_add(1, Ordering::SeqCst);
            }
        }

        let reactor = Reactor::current().expect("reactor");
        let made = Arc::new(AtomicUsize::new(0));
        let dropped = Arc::new(AtomicUsize::new(0));
        let lost = Arc::new(AtomicUsize::new(0));
        let done = Arc::new(AtomicBool::new(false));
        let mut thread = CallbackThread::start(&reactor).expect("lane");
        let current = Arc::new(parking_lot::RwLock::new(thread.lane().clone()));
        let senders: Vec<_> = (0..SENDERS)
            .map(|_| {
                let (current, done, made) = (current.clone(), done.clone(), made.clone());
                let (dropped, lost) = (dropped.clone(), lost.clone());
                std::thread::spawn(move || {
                    while !done.load(Ordering::Relaxed) {
                        let paced = Instant::now();
                        while paced.elapsed() < PACE {
                            std::hint::spin_loop();
                        }
                        let lane = current.read().clone();
                        made.fetch_add(1, Ordering::SeqCst);
                        let ticket = Ticket {
                            ran: false,
                            dropped: dropped.clone(),
                            lost: lost.clone(),
                        };
                        lane.run(move || {
                            let mut ticket = ticket;
                            ticket.ran = true;
                        });
                    }
                })
            })
            .collect();
        for _ in 0..ROUNDS {
            // not-a-wait: pacing, so the senders queue jobs before the end.
            epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
            let ending = current.read().clone();
            let next = CallbackThread::start(&reactor).expect("lane");
            *current.write() = next.lane().clone();
            drop(std::mem::replace(&mut thread, next));
            timeout(FACT_BUDGET, async {
                while !ending.tx.is_closed() {
                    epics_base_rs::runtime::task::sleep(Duration::from_micros(100)).await;
                }
            })
            .await
            .expect("the lane ended");
        }
        done.store(true, Ordering::Relaxed);
        drop(thread);
        drop(current);
        for sender in senders {
            sender.join().expect("sender");
        }
        timeout(FACT_BUDGET, async {
            while dropped.load(Ordering::SeqCst) < made.load(Ordering::SeqCst) {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .expect("every ticket ran or was dropped");
        assert_eq!(
            lost.load(Ordering::SeqCst),
            0,
            "jobs dropped unrun of {}",
            made.load(Ordering::SeqCst)
        );
    }

    /// A job the ended lane refuses while it still runs a job queued before
    /// the end runs after that job returns, not on its caller at once.
    #[epics_macros_rs::epics_test]
    async fn a_job_refused_in_teardown_runs_after_those_queued_before() {
        let reactor = Reactor::current().expect("reactor");
        let thread = CallbackThread::start(&reactor).expect("lane");
        let lane = thread.lane().clone();
        let log = Arc::new(Mutex::new(Vec::new()));

        let (open_a, a_gate) = std_mpsc::channel::<()>();
        lane.run(move || {
            let _ = a_gate.recv_timeout(FACT_BUDGET);
        });
        drop(thread);
        let (b_started, b_running) = oneshot::channel();
        let (open_b, b_gate) = std_mpsc::channel::<()>();
        lane.run({
            let log = log.clone();
            move || {
                let _ = b_started.send(());
                let _ = b_gate.recv_timeout(FACT_BUDGET);
                log.lock().unwrap().push("B");
            }
        });
        open_a.send(()).unwrap();
        // B runs in the pass after the end, so the channel is closed now.
        timeout(FACT_BUDGET, b_running).await.unwrap().unwrap();

        let (c_done, c_ran) = oneshot::channel();
        lane.run({
            let log = log.clone();
            move || {
                log.lock().unwrap().push("C");
                let _ = c_done.send(());
            }
        });
        open_b.send(()).unwrap();
        timeout(FACT_BUDGET, c_ran).await.unwrap().unwrap();
        assert_eq!(*log.lock().unwrap(), ["B", "C"]);
    }
}
