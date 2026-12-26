//! A receiver of a higher priority than its sender, both on one CPU, preempts
//! the sender anywhere in a send. Whatever it finds half done there it must
//! leave and wait, since the sender goes on only then: tokio's receiver polls
//! again at once while its waker is being taken, for ever.
//!
//! Needs SCHED_FIFO and a second CPU, and fails without; `profile.ci` excludes
//! it by name.

#![cfg(all(target_os = "linux", target_env = "gnu"))]

use std::future::{Future, poll_fn};
use std::pin::pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::task::{Context, Poll, Wake};
use std::thread::Thread;
use std::time::{Duration, Instant};

use epics_libcom_rs::runtime::sync::{AtomicWaker, mpsc};
use epics_libcom_rs::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority, join_all};
use fact_budget::FACT_BUDGET;

const MESSAGES: u64 = 200_000;

struct Unpark(Thread);

impl Wake for Unpark {
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }
}

/// Polls again whenever the thread is unparked, by whomever.
fn wait<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    let waker = Arc::new(Unpark(std::thread::current())).into();
    loop {
        if let Poll::Ready(out) = future.as_mut().poll(&mut Context::from_waker(&waker)) {
            return out;
        }
        std::thread::park();
    }
}

fn only_on(cpu: usize) {
    // SAFETY: sets the mask of this thread from a local set.
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        libc::CPU_SET(cpu, &mut set);
        assert_eq!(libc::sched_setaffinity(0, size_of_val(&set), &set), 0);
    }
}

/// The last CPU this process may use, with another one left for the rest.
fn a_cpu() -> usize {
    // SAFETY: fills a local set.
    let set = unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        let got = libc::sched_getaffinity(0, size_of_val(&set), &mut set);
        assert_eq!(got, 0);
        set
    };
    // SAFETY: reads a local set within its size.
    let cpus = (0..libc::CPU_SETSIZE as usize).filter(|&cpu| unsafe { libc::CPU_ISSET(cpu, &set) });
    let cpus: Vec<_> = cpus.collect();
    assert!(cpus.len() > 1, "this pin needs two CPUs");
    cpus[cpus.len() - 1]
}

fn on_one_cpu(
    name: &str,
    cpu: usize,
    priority: ThreadPriority,
    run: impl FnOnce() + Send + 'static,
) -> std::thread::JoinHandle<()> {
    MandatoryThread::new(name, priority, StackSizeClass::Small).spawn(move || {
        only_on(cpu);
        // SAFETY: plain getter for this thread.
        let policy = unsafe { libc::sched_getscheduler(0) };
        assert_eq!(policy, libc::SCHED_FIFO, "this pin needs SCHED_FIFO");
        run();
    })
}

/// Runs both threads to their end, with the receiver polled at any time.
fn every_message_arrives(
    receives: impl FnOnce() -> u64 + Send + 'static,
    sends: impl FnOnce() + Send + 'static,
) {
    let cpu = a_cpu();
    let (done, received) = std::sync::mpsc::channel();
    let receiver = on_one_cpu("receiver", cpu, ThreadPriority::ScanHigh, move || {
        done.send(receives()).unwrap();
    });
    let sender = on_one_cpu("sender", cpu, ThreadPriority::CaServerLow, sends);

    let over = AtomicBool::new(false);
    std::thread::scope(|scope| {
        scope.spawn(|| {
            for pause in (3..40).cycle() {
                if over.load(Ordering::Relaxed) {
                    return;
                }
                let begun = Instant::now();
                while begun.elapsed() < Duration::from_micros(pause) {
                    std::hint::spin_loop();
                }
                receiver.thread().unpark();
            }
        });
        let received = received.recv_timeout(FACT_BUDGET);
        if received.is_err() {
            // The receiver would keep its CPU for ever.
            epics_libcom_rs::stderr_println!("the receiver never gave its sender the CPU");
            std::process::exit(1);
        }
        over.store(true, Ordering::Relaxed);
        assert_eq!(received, Ok(MESSAGES));
    });
    receiver.join().unwrap();
    sender.join().unwrap();
}

fn passes_in_a_child(test: fn()) {
    if own_process::is_child() {
        return test();
    }
    let out = own_process::Child::of_this_test().output();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
}

#[test]
fn of_an_unbounded_channel() {
    passes_in_a_child(|| {
        let (tx, mut rx) = mpsc::unbounded_channel();
        every_message_arrives(
            move || std::iter::from_fn(|| wait(rx.recv())).count() as u64,
            move || (0..MESSAGES).for_each(|n| tx.send(n).unwrap()),
        );
    });
}

/// The receiver pauses between messages, so that the sender waits for room.
#[test]
fn of_a_bounded_channel() {
    passes_in_a_child(|| {
        let (tx, mut rx) = mpsc::channel(2);
        every_message_arrives(
            move || {
                let next = || {
                    let message: Option<u64> = wait(rx.recv());
                    std::thread::park_timeout(Duration::from_nanos(message? * 7919 % 9000));
                    message
                };
                std::iter::from_fn(next).count() as u64
            },
            move || (0..MESSAGES).for_each(|n| wait(tx.send(n)).unwrap()),
        );
    });
}

#[test]
fn of_a_waker() {
    passes_in_a_child(|| {
        let sent = Arc::new((AtomicU64::new(0), AtomicWaker::new()));
        let seen = Arc::clone(&sent);
        every_message_arrives(
            move || {
                let (sent, waker) = &*seen;
                let mut received = 0;
                while received < MESSAGES {
                    received = wait(poll_fn(|cx| {
                        waker.register(cx.waker());
                        match sent.load(Ordering::Relaxed) {
                            now if now > received => Poll::Ready(now),
                            _ => Poll::Pending,
                        }
                    }));
                }
                received
            },
            move || {
                for _ in 0..MESSAGES {
                    sent.0.fetch_add(1, Ordering::Relaxed);
                    sent.1.wake();
                }
            },
        );
    });
}

#[test]
fn of_many_awaited_at_once() {
    const FUTURES: u64 = 100;
    passes_in_a_child(|| {
        let sent: Arc<[_]> = (0..FUTURES)
            .map(|_| (AtomicU64::new(0), AtomicWaker::new()))
            .collect();
        let seen = Arc::clone(&sent);
        every_message_arrives(
            move || {
                let all = seen.iter().map(|(sent, waker)| {
                    poll_fn(|cx| {
                        waker.register(cx.waker());
                        match sent.load(Ordering::Relaxed) {
                            all if all == MESSAGES / FUTURES => Poll::Ready(all),
                            _ => Poll::Pending,
                        }
                    })
                });
                wait(join_all(all)).iter().sum()
            },
            move || {
                for (sent, waker) in sent.iter().cycle().take(MESSAGES as usize) {
                    sent.fetch_add(1, Ordering::Relaxed);
                    waker.wake();
                }
            },
        );
    });
}
