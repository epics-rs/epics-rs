//! C `epicsMessageQueue` as both loggers use it: the default
//! `osdMessageQueue.cpp`, which Linux builds.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

/// A queue of at most `capacity` messages that hands a message straight to
/// a receiver already waiting, without taking a slot
/// (`osdMessageQueue.cpp:228-238`).
pub struct MessageQueue<T> {
    capacity: usize,
    state: Mutex<State<T>>,
}

struct State<T> {
    ring: VecDeque<T>,
    /// `receiveQueue`: each waits on an empty ring, oldest first.
    receivers: VecDeque<Arc<Waiter<T>>>,
    /// `sendQueue`; its length is `numberOfSendersWaiting`.
    senders: VecDeque<Arc<Waiter<()>>>,
}

/// A thread's `threadNode`: `sent` is `eventSent`, with what was handed over.
struct Waiter<M> {
    sent: Mutex<Option<M>>,
    woken: Condvar,
}

#[derive(Clone, Copy)]
enum Wait {
    No,
    Forever,
    Until(Instant),
}

impl Wait {
    fn of(timeout: Duration) -> Self {
        Instant::now()
            .checked_add(timeout)
            .map_or(Wait::Forever, Wait::Until)
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl<M> Waiter<M> {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            sent: Mutex::new(None),
            woken: Condvar::new(),
        })
    }

    fn hand(&self, m: M) {
        *lock(&self.sent) = Some(m);
        self.woken.notify_one();
    }

    /// Waits on the queue's lock until handed something or `wait` passes.
    fn wait<'a, T>(
        &self,
        mut st: MutexGuard<'a, State<T>>,
        wait: Wait,
    ) -> (MutexGuard<'a, State<T>>, Option<M>) {
        loop {
            if let Some(m) = lock(&self.sent).take() {
                return (st, Some(m));
            }
            st = match wait {
                Wait::No => return (st, None),
                Wait::Forever => self.woken.wait(st).unwrap_or_else(PoisonError::into_inner),
                Wait::Until(deadline) => {
                    let Some(left) = deadline.checked_duration_since(Instant::now()) else {
                        return (st, None);
                    };
                    self.woken
                        .wait_timeout(st, left)
                        .unwrap_or_else(PoisonError::into_inner)
                        .0
                }
            };
        }
    }
}

impl<T> State<T> {
    fn wake_oldest_sender(&mut self) {
        if let Some(sender) = self.senders.pop_front() {
            sender.hand(());
        }
    }
}

impl<T> MessageQueue<T> {
    /// `epicsMessageQueueCreate`: `None` for no capacity, or room the process
    /// cannot reserve, where C's calloc of every slot fails.
    pub fn new(capacity: usize) -> Option<Self> {
        if capacity == 0 {
            return None;
        }
        let mut ring = VecDeque::new();
        ring.try_reserve_exact(capacity).ok()?;
        Some(Self {
            capacity,
            state: Mutex::new(State {
                ring,
                receivers: VecDeque::new(),
                senders: VecDeque::new(),
            }),
        })
    }

    /// `epicsMessageQueueSend`: waits while another sender waits or the queue
    /// is full with no receiver waiting. The message comes back when the
    /// queue is still full once a receiver wakes it.
    pub fn send(&self, message: T) -> Result<(), T> {
        self.send_within(message, Wait::Forever)
    }

    /// `epicsMessageQueueTrySend`: the message comes back where
    /// [`Self::send`] would wait.
    pub fn try_send(&self, message: T) -> Result<(), T> {
        self.send_within(message, Wait::No)
    }

    /// `epicsMessageQueueReceive`.
    pub fn receive(&self) -> T {
        loop {
            if let Some(message) = self.receive_within(Wait::Forever) {
                return message;
            }
        }
    }

    /// `epicsMessageQueueReceiveWithTimeout`: `None` when `timeout` passed
    /// with no message.
    pub fn receive_timeout(&self, timeout: Duration) -> Option<T> {
        self.receive_within(Wait::of(timeout))
    }

    /// `mySend` (`osdMessageQueue.cpp:168-250`).
    fn send_within(&self, message: T, wait: Wait) -> Result<(), T> {
        let mut st = lock(&self.state);
        let blocked = |st: &State<T>| st.ring.len() == self.capacity && st.receivers.is_empty();
        if !st.senders.is_empty() || blocked(&st) {
            if let Wait::No = wait {
                return Err(message);
            }
            let me = Waiter::new();
            st.senders.push_back(Arc::clone(&me));
            let (back, sent) = me.wait(st, wait);
            st = back;
            if sent.is_none() {
                st.senders.retain(|w| !Arc::ptr_eq(w, &me));
            }
            if blocked(&st) {
                return Err(message);
            }
        }
        match st.receivers.pop_front() {
            Some(receiver) => receiver.hand(message),
            None => st.ring.push_back(message),
        }
        Ok(())
    }

    /// `myReceive` (`osdMessageQueue.cpp:272-363`).
    fn receive_within(&self, wait: Wait) -> Option<T> {
        let mut st = lock(&self.state);
        if let Some(message) = st.ring.pop_front() {
            st.wake_oldest_sender();
            return Some(message);
        }
        if let Wait::No = wait {
            return None;
        }
        let me = Waiter::new();
        st.receivers.push_back(Arc::clone(&me));
        st.wake_oldest_sender();
        let (mut st, sent) = me.wait(st, wait);
        if sent.is_none() {
            st.receivers.retain(|w| !Arc::ptr_eq(w, &me));
        }
        sent
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    fn until(q: &MessageQueue<u32>, ready: impl Fn(&State<u32>) -> bool) {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !ready(&lock(&q.state)) {
            assert!(Instant::now() < deadline, "the queue never got there");
            thread::yield_now();
        }
    }

    #[test]
    fn a_size_1_queue_with_a_waiting_receiver_takes_two() {
        let q = Arc::new(MessageQueue::new(1).unwrap());
        let receiver = thread::spawn({
            let q = Arc::clone(&q);
            move || q.receive()
        });
        until(&q, |st| st.receivers.len() == 1);
        assert_eq!(q.try_send(1), Ok(()));
        assert_eq!(q.try_send(2), Ok(()));
        assert_eq!(q.try_send(3), Err(3));
        assert_eq!(receiver.join().unwrap(), 1);
        assert_eq!(q.receive_timeout(Duration::ZERO), Some(2));
    }

    #[test]
    fn a_size_n_queue_with_no_waiting_receiver_refuses_the_next() {
        let q = MessageQueue::new(4).unwrap();
        for i in 0..4 {
            assert_eq!(q.try_send(i), Ok(()));
        }
        assert_eq!(q.try_send(4), Err(4));
        let got: Vec<_> = (0..4).map(|_| q.receive()).collect();
        assert_eq!(got, [0, 1, 2, 3]);
        assert_eq!(q.receive_timeout(Duration::ZERO), None);
    }

    #[test]
    fn a_sender_waiting_on_a_full_queue_goes_in_when_a_receive_makes_room() {
        let q = Arc::new(MessageQueue::new(1).unwrap());
        q.try_send(1).unwrap();
        let sender = thread::spawn({
            let q = Arc::clone(&q);
            move || q.send(2)
        });
        until(&q, |st| st.senders.len() == 1);
        assert_eq!(q.try_send(3), Err(3));
        assert_eq!(q.receive(), 1);
        assert_eq!(sender.join().unwrap(), Ok(()));
        assert_eq!(q.receive(), 2);
    }

    #[test]
    fn no_capacity_makes_no_queue() {
        assert!(MessageQueue::<u32>::new(0).is_none());
    }
}
