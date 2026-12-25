//! Channels for messages that hold somebody's answer: a reply
//! sender, a completion, a hold on a put callback.
//!
//! Such a message is answered at the latest when it is dropped, so none may be
//! left lying once its receiver has ended. tokio's own channel leaves one: a
//! send that it had counted, but not stored yet when its receiver was dropped,
//! returns `Ok`, and what it stores then goes only with the last sender.
//!
//! Here a send is done or not begun: the messages, the receiver's waker and
//! the end stand behind one lock. So neither an end nor a receive ever waits
//! for a sender that was stopped half way; on one CPU a receiver of higher
//! priority that polls for it keeps it stopped. The lock hands priority on,
//! and nothing under it allocates, frees, wakes or drops a message.

use std::collections::VecDeque;
use std::future::poll_fn;
use std::panic::RefUnwindSafe;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::task::{Context, Poll, Waker, ready};

use tokio::sync::mpsc::error::{SendError, TryRecvError, TrySendError};
use tokio::sync::{Mutex, Semaphore, SemaphorePermit, TryAcquireError};
use tokio::task::coop::poll_proceed;

use super::sync::{PriorityInheritanceMutexGuard, UnlistedPriorityInheritanceMutex};
use super::task::park_on_interruptible;

/// The buffer a channel starts with, in messages.
const STARTS_WITH: usize = 32;
/// A larger buffer, left by a burst, is given back once it is empty.
const KEEPS: usize = 256;

struct Shared<T> {
    queue: UnlistedPriorityInheritanceMutex<Queue<T>>,
    /// Whether the queue has a message or is closed, for a look without its
    /// lock; written only under it.
    news: AtomicBool,
    senders: AtomicUsize,
}

struct Queue<T> {
    messages: VecDeque<T>,
    /// Set only while there is no news; what makes the news takes it.
    waiting: Option<Waker>,
    /// No message comes any more.
    closed: bool,
}

/// No code that can panic runs while the queue is locked.
impl<T> RefUnwindSafe for Shared<T> {}

impl<T> Shared<T> {
    fn send(&self, message: T) -> Result<(), SendError<T>> {
        let mut spare = VecDeque::new();
        let waiting = loop {
            let mut queue = self.queue.lock();
            if queue.closed {
                drop(queue);
                return Err(SendError(message));
            }
            if spare.capacity() > queue.messages.capacity() {
                spare.append(&mut queue.messages);
                std::mem::swap(&mut spare, &mut queue.messages);
            }
            if queue.messages.len() < queue.messages.capacity() {
                queue.messages.push_back(message);
                self.news.store(true, Ordering::Relaxed);
                break queue.waiting.take();
            }
            let larger = (2 * queue.messages.capacity()).max(STARTS_WITH);
            drop(queue);
            spare = VecDeque::with_capacity(larger);
        };
        if let Some(receiver) = waiting {
            receiver.wake();
        }
        Ok(())
    }

    fn has_news(&self) -> bool {
        self.news.load(Ordering::Relaxed)
    }

    /// The next message or the end; for a queue with news.
    fn take(&self, mut queue: PriorityInheritanceMutexGuard<'_, Queue<T>>) -> Option<T> {
        let message = queue.messages.pop_front();
        if queue.messages.is_empty() {
            self.news.store(queue.closed, Ordering::Relaxed);
            if queue.messages.capacity() > KEEPS {
                let burst = std::mem::take(&mut queue.messages);
                drop(queue);
                drop(burst);
            }
        }
        message
    }

    /// Lets no message come any more. The waiting receiver is returned to be
    /// woken or dropped.
    fn close(&self) -> Option<Waker> {
        let mut queue = self.queue.lock();
        queue.closed = true;
        self.news.store(true, Ordering::Relaxed);
        queue.waiting.take()
    }
}

/// The sending half; [`channel`] makes it.
pub struct UnboundedSender<T> {
    shared: Arc<Shared<T>>,
}

impl<T> UnboundedSender<T> {
    /// The message comes back once the receiver has ended.
    pub fn send(&self, message: T) -> Result<(), SendError<T>> {
        self.shared.send(message)
    }

    pub fn is_closed(&self) -> bool {
        self.shared.queue.lock().closed
    }

    /// A handle that does not keep the channel open.
    pub fn downgrade(&self) -> WeakUnboundedSender<T> {
        WeakUnboundedSender {
            shared: Arc::clone(&self.shared),
        }
    }
}

impl<T> Clone for UnboundedSender<T> {
    fn clone(&self) -> Self {
        self.shared.senders.fetch_add(1, Ordering::Relaxed);
        Self {
            shared: Arc::clone(&self.shared),
        }
    }
}

impl<T> Drop for UnboundedSender<T> {
    fn drop(&mut self) {
        if self.shared.senders.fetch_sub(1, Ordering::AcqRel) == 1
            && let Some(receiver) = self.shared.close()
        {
            receiver.wake();
        }
    }
}

impl<T> std::fmt::Debug for UnboundedSender<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("UnboundedSender").finish_non_exhaustive()
    }
}

/// [`UnboundedSender::downgrade`]'s handle.
pub struct WeakUnboundedSender<T> {
    shared: Arc<Shared<T>>,
}

impl<T> WeakUnboundedSender<T> {
    /// A sender, unless the last one is gone.
    pub fn upgrade(&self) -> Option<UnboundedSender<T>> {
        let one_more = |senders| (senders > 0).then_some(senders + 1);
        let senders = &self.shared.senders;
        senders
            .try_update(Ordering::Relaxed, Ordering::Relaxed, one_more)
            .ok()?;
        Some(UnboundedSender {
            shared: Arc::clone(&self.shared),
        })
    }

    /// How many senders are left.
    pub fn strong_count(&self) -> usize {
        self.shared.senders.load(Ordering::Relaxed)
    }
}

impl<T> Clone for WeakUnboundedSender<T> {
    fn clone(&self) -> Self {
        Self {
            shared: Arc::clone(&self.shared),
        }
    }
}

impl<T> std::fmt::Debug for WeakUnboundedSender<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("WeakUnboundedSender")
            .finish_non_exhaustive()
    }
}

/// The receiving half; [`channel`] makes it.
pub struct Receiver<T> {
    shared: Arc<Shared<T>>,
    /// The address of the waker in [`Queue::waiting`]. While there is no news
    /// that waker stays there, so no other can have its address.
    waits: Option<(usize, usize)>,
}

/// An unbounded channel whose receiver leaves no accepted message lying.
pub fn channel<T>() -> (UnboundedSender<T>, Receiver<T>) {
    let shared = Arc::new(Shared {
        queue: UnlistedPriorityInheritanceMutex::new(Queue {
            messages: VecDeque::with_capacity(STARTS_WITH),
            waiting: None,
            closed: false,
        }),
        news: AtomicBool::new(false),
        senders: AtomicUsize::new(1),
    });
    let receiver = Receiver {
        shared: Arc::clone(&shared),
        waits: None,
    };
    (UnboundedSender { shared }, receiver)
}

impl<T> Receiver<T> {
    pub async fn recv(&mut self) -> Option<T> {
        poll_fn(|cx| self.poll_recv(cx)).await
    }

    pub fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        let turn = ready!(poll_proceed(cx));
        if !self.shared.has_news() && self.wait(cx.waker()) {
            return Poll::Pending;
        }
        turn.made_progress();
        self.waits = None;
        Poll::Ready(self.shared.take(self.shared.queue.lock()))
    }

    /// Whether there is still no news, so that the news wakes `waker`.
    fn wait(&mut self, waker: &Waker) -> bool {
        let vtable = std::ptr::from_ref(waker.vtable());
        let address = Some((waker.data().addr(), vtable.addr()));
        if self.waits == address {
            return true;
        }
        let waker = Some(waker.clone());
        let mut queue = self.shared.queue.lock();
        let waits = !self.shared.has_news();
        let unused = if waits {
            std::mem::replace(&mut queue.waiting, waker)
        } else {
            waker
        };
        drop(queue);
        drop(unused);
        self.waits = address.filter(|_| waits);
        waits
    }

    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        if !self.shared.has_news() {
            return Err(TryRecvError::Empty);
        }
        self.waits = None;
        let message = self.shared.take(self.shared.queue.lock());
        message.ok_or(TryRecvError::Disconnected)
    }

    /// # Panics
    ///
    /// Inside an async runtime.
    pub fn blocking_recv(&mut self) -> Option<T> {
        // Panics where tokio's own blocking calls do.
        drop(Mutex::const_new(()).blocking_lock());
        park_on_interruptible(self.recv(), || false).flatten()
    }

    pub fn is_empty(&self) -> bool {
        !self.shared.has_news() || self.len() == 0
    }

    pub fn len(&self) -> usize {
        self.shared.queue.lock().messages.len()
    }

    /// Refuses every later send; what was accepted before is still received,
    /// then `None`.
    pub fn close(&mut self) {
        drop(self.shared.close());
    }
}

impl<T> std::fmt::Debug for Receiver<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Receiver").finish_non_exhaustive()
    }
}

impl<T> Drop for Receiver<T> {
    fn drop(&mut self) {
        self.close();
        let left = std::mem::take(&mut self.shared.queue.lock().messages);
        drop(left);
    }
}

/// [`channel`] with room for `room` messages not taken yet. A sender that waits
/// for room, or holds a [`Permit`], has not begun its send.
pub fn bounded<T>(room: usize) -> (Sender<T>, BoundedReceiver<T>) {
    let (tx, rx) = channel();
    let room = Arc::new(Room {
        free: Semaphore::new(room),
        size: room,
    });
    let receiver = BoundedReceiver {
        room: Arc::clone(&room),
        rx,
    };
    (Sender { tx, room }, receiver)
}

/// What a [`bounded`] channel has room for. A message uses up its permit; the
/// receiver makes it again as it takes the message.
struct Room {
    free: Semaphore,
    size: usize,
}

/// Only a caller's waker can panic in here, and it leaves the semaphore whole.
impl RefUnwindSafe for Room {}

/// The sending half of a [`bounded`] channel.
pub struct Sender<T> {
    tx: UnboundedSender<T>,
    room: Arc<Room>,
}

impl<T> Clone for Sender<T> {
    fn clone(&self) -> Self {
        Self {
            tx: self.tx.clone(),
            room: Arc::clone(&self.room),
        }
    }
}

impl<T> Sender<T> {
    /// Waits for room; the message comes back once the receiver has ended.
    pub async fn send(&self, message: T) -> Result<(), SendError<T>> {
        match self.reserve().await {
            Ok(permit) => permit.send(message),
            Err(_) => Err(SendError(message)),
        }
    }

    /// Waits for room for one message.
    pub async fn reserve(&self) -> Result<Permit<'_, T>, SendError<()>> {
        match self.room.free.acquire().await {
            Ok(room) => Ok(Permit { tx: &self.tx, room }),
            Err(_) => Err(SendError(())),
        }
    }

    pub fn try_reserve(&self) -> Result<Permit<'_, T>, TrySendError<()>> {
        match self.room.free.try_acquire() {
            Ok(room) => Ok(Permit { tx: &self.tx, room }),
            Err(TryAcquireError::NoPermits) => Err(TrySendError::Full(())),
            Err(TryAcquireError::Closed) => Err(TrySendError::Closed(())),
        }
    }

    pub fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }

    /// The room left.
    pub fn capacity(&self) -> usize {
        self.room.free.available_permits()
    }

    pub fn max_capacity(&self) -> usize {
        self.room.size
    }
}

/// Room for one message in a [`bounded`] channel, given back if it is dropped.
/// It holds up no end of the receiver, which refuses the message then.
pub struct Permit<'a, T> {
    tx: &'a UnboundedSender<T>,
    room: SemaphorePermit<'a>,
}

impl<T> Permit<'_, T> {
    pub fn send(self, message: T) -> Result<(), SendError<T>> {
        self.room.forget();
        self.tx.send(message)
    }
}

/// The receiving half of a [`bounded`] channel.
pub struct BoundedReceiver<T> {
    room: Arc<Room>,
    rx: Receiver<T>,
}

impl<T> BoundedReceiver<T> {
    pub async fn recv(&mut self) -> Option<T> {
        let message = self.rx.recv().await;
        self.taken(message)
    }

    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        let message = self.rx.try_recv()?;
        self.room.free.add_permits(1);
        Ok(message)
    }

    /// # Panics
    ///
    /// Inside an async runtime.
    pub fn blocking_recv(&mut self) -> Option<T> {
        let message = self.rx.blocking_recv();
        self.taken(message)
    }

    fn taken(&self, message: Option<T>) -> Option<T> {
        if message.is_some() {
            self.room.free.add_permits(1);
        }
        message
    }

    /// Refuses every later send, one that waits for room or holds a
    /// [`Permit`] too; what was accepted before is still received, then
    /// `None`.
    pub fn close(&mut self) {
        self.room.free.close();
        self.rx.close();
    }

    pub fn is_empty(&self) -> bool {
        self.rx.is_empty()
    }

    pub fn len(&self) -> usize {
        self.rx.len()
    }

    /// The room left.
    pub fn capacity(&self) -> usize {
        self.room.free.available_permits()
    }

    pub fn max_capacity(&self) -> usize {
        self.room.size
    }
}

impl<T> Drop for BoundedReceiver<T> {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex as StdMutex;
    use std::task::Wake;

    use super::*;

    #[derive(Default)]
    struct Woken(AtomicUsize);

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl Woken {
        /// Lets `rx` wait with this waker; [`Self::times`] counts from here.
        fn waits<T: std::fmt::Debug + PartialEq>(self: &Arc<Self>, rx: &mut Receiver<T>) {
            self.0.store(0, Ordering::Relaxed);
            let waker = Waker::from(Arc::clone(self));
            let polled = rx.poll_recv(&mut Context::from_waker(&waker));
            assert_eq!(polled, Poll::Pending);
        }

        fn times(&self) -> usize {
            self.0.load(Ordering::Relaxed)
        }
    }

    #[test]
    fn messages_come_in_the_order_sent_past_a_growth() {
        let (tx, mut rx) = channel();
        // The buffer grows while its first message is not at its start.
        (0..10).for_each(|n| tx.send(n).unwrap());
        assert_eq!(rx.try_recv(), Ok(0));
        (10..STARTS_WITH * 9).for_each(|n| tx.send(n).unwrap());
        assert_eq!(rx.len(), STARTS_WITH * 9 - 1);
        for n in 1..STARTS_WITH * 9 {
            assert_eq!(rx.try_recv(), Ok(n));
        }
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
        let kept = rx.shared.queue.lock().messages.capacity();
        assert!(kept <= KEEPS, "the burst left room for {kept}");
        tx.send(7).unwrap();
        assert_eq!(rx.try_recv(), Ok(7));
    }

    #[test]
    fn a_send_wakes_the_waiting_receiver_once() {
        let (tx, mut rx) = channel();
        let woken = Arc::new(Woken::default());
        woken.waits(&mut rx);
        woken.waits(&mut rx);
        tx.send(1).unwrap();
        tx.send(2).unwrap();
        assert_eq!(woken.times(), 1);
        assert_eq!(Arc::strong_count(&woken), 1, "no waker is kept");
        assert_eq!((rx.try_recv(), rx.try_recv()), (Ok(1), Ok(2)));
        let next = Arc::new(Woken::default());
        woken.waits(&mut rx);
        next.waits(&mut rx);
        tx.send(3).unwrap();
        assert_eq!((woken.times(), next.times()), (0, 1), "the last to wait");
    }

    #[test]
    fn only_the_last_senders_end_wakes_the_receiver() {
        let (tx, mut rx) = channel();
        let woken = Arc::new(Woken::default());
        let (second, weak) = (tx.clone(), tx.downgrade());
        woken.waits(&mut rx);
        drop(tx);
        assert_eq!((woken.times(), weak.strong_count()), (0, 1));
        let third = weak.upgrade().expect("a sender is left");
        third.send(1).unwrap();
        assert_eq!(rx.try_recv(), Ok(1));
        woken.waits(&mut rx);
        drop((second, third));
        assert_eq!((woken.times(), weak.strong_count()), (1, 0));
        assert!(weak.upgrade().is_none());
        assert_eq!(rx.try_recv(), Err(TryRecvError::Disconnected));
        assert_eq!(rx.blocking_recv(), None);
    }

    #[test]
    fn an_ended_receiver_gives_the_message_back() {
        let (tx, rx) = channel();
        tx.send(1).unwrap();
        assert!(!tx.is_closed());
        drop(rx);
        assert!(tx.is_closed());
        assert_eq!(tx.send(2), Err(SendError(2)));
    }

    /// Sends itself on, looks at its channel and drops a sender of it, which
    /// the thread that holds the lock could not do.
    struct Uses(StdMutex<Option<UnboundedSender<Uses>>>);

    impl Uses {
        fn of(tx: &UnboundedSender<Uses>) -> Self {
            Self(StdMutex::new(Some(tx.clone())))
        }

        fn run(&self) {
            if let Some(tx) = self.0.lock().unwrap().take() {
                let _ = tx.is_closed();
                let _ = tx.send(Uses(StdMutex::new(None)));
            }
        }
    }

    impl Drop for Uses {
        fn drop(&mut self) {
            self.run();
        }
    }

    impl Wake for Uses {
        fn wake(self: Arc<Self>) {
            self.run();
        }
    }

    #[test]
    fn nothing_that_uses_the_channel_runs_under_its_lock() {
        let (tx, mut rx) = channel();
        let uses = || Waker::from(Arc::new(Uses::of(&tx)));
        // Woken by a send.
        let waker = uses();
        assert!(rx.poll_recv(&mut Context::from_waker(&waker)).is_pending());
        drop(waker);
        tx.send(Uses(StdMutex::new(None))).unwrap();
        assert_eq!(rx.len(), 2);
        while rx.try_recv().is_ok() {}
        // Dropped for another waker, then by the receiver's end.
        for _ in 0..2 {
            let waker = uses();
            let polled = rx.poll_recv(&mut Context::from_waker(&waker));
            drop((waker, polled));
            while rx.try_recv().is_ok() {}
        }
        tx.send(Uses::of(&tx)).unwrap();
        drop(rx);
        assert_eq!(tx.downgrade().strong_count(), 1);
        assert_eq!(tx.shared.queue.lock().messages.len(), 0);
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the exec-backend
    // suite; the turn it counts is a tokio task's.
    #[test]
    fn a_receive_leaves_its_task_a_turn() {
        let (tx, mut rx) = channel();
        (0..1000).for_each(|n| tx.send(n).unwrap());
        let runtime = tokio::runtime::Builder::new_current_thread().build();
        let taken = runtime.unwrap().block_on(async {
            let mut taken = 0;
            poll_fn(|cx| {
                while rx.poll_recv(cx).is_ready() {
                    taken += 1;
                }
                Poll::Ready(())
            })
            .await;
            taken
        });
        assert!((1..1000).contains(&taken), "{taken} in one poll");
    }

    fn poll<F: Future>(future: std::pin::Pin<&mut F>) -> Poll<F::Output> {
        future.poll(&mut Context::from_waker(std::task::Waker::noop()))
    }

    #[test]
    fn a_sender_waits_until_a_message_is_taken() {
        let (tx, mut rx) = bounded(1);
        assert_eq!(poll(std::pin::pin!(tx.send(1))), Poll::Ready(Ok(())));
        let mut second = std::pin::pin!(tx.send(2));
        assert_eq!(poll(second.as_mut()), Poll::Pending);
        assert_eq!(poll(std::pin::pin!(rx.recv())), Poll::Ready(Some(1)));
        assert_eq!(poll(second.as_mut()), Poll::Ready(Ok(())));
        assert_eq!(poll(std::pin::pin!(rx.recv())), Poll::Ready(Some(2)));
    }

    /// The end waits for neither: nothing polls them meanwhile.
    #[test]
    fn a_sender_without_room_or_not_polled_with_it_gets_its_message_back() {
        let (tx, mut rx) = bounded(1);
        assert_eq!(poll(std::pin::pin!(tx.send(1))), Poll::Ready(Ok(())));
        let mut given_room = std::pin::pin!(tx.send(2));
        let mut without = std::pin::pin!(tx.send(3));
        assert_eq!(poll(given_room.as_mut()), Poll::Pending);
        assert_eq!(poll(without.as_mut()), Poll::Pending);
        assert_eq!(poll(std::pin::pin!(rx.recv())), Poll::Ready(Some(1)));
        drop(rx);
        assert_eq!(poll(given_room), Poll::Ready(Err(SendError(2))));
        assert_eq!(poll(without), Poll::Ready(Err(SendError(3))));
    }

    #[test]
    fn a_permit_takes_room_until_it_is_dropped() {
        let (tx, rx) = bounded::<i32>(1);
        let permit = tx.try_reserve().unwrap();
        assert_eq!((tx.capacity(), rx.capacity(), tx.max_capacity()), (0, 0, 1));
        assert_eq!(tx.try_reserve().err(), Some(TrySendError::Full(())));
        drop(permit);
        assert_eq!((tx.capacity(), rx.max_capacity()), (1, 1));
    }

    #[test]
    fn every_way_to_take_a_message_makes_room() {
        let (tx, mut rx) = bounded(1);
        let send = |message| tx.try_reserve().unwrap().send(message).unwrap();
        send(1);
        assert_eq!((rx.len(), rx.is_empty()), (1, false));
        assert_eq!(rx.try_recv(), Ok(1));
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
        send(2);
        assert_eq!(rx.blocking_recv(), Some(2));
        send(3);
        assert_eq!(poll(std::pin::pin!(rx.recv())), Poll::Ready(Some(3)));
        assert_eq!(rx.capacity(), 1);
    }

    /// The end waits for no holder of a permit.
    #[test]
    fn a_closed_channel_gives_what_it_accepted_and_refuses_a_permits_message() {
        let (tx, mut rx) = bounded(3);
        let (accepted, late, dropped) = (tx.try_reserve(), tx.try_reserve(), tx.try_reserve());
        accepted.unwrap().send(1).unwrap();
        rx.close();
        assert!(tx.is_closed());
        assert_eq!(tx.try_reserve().err(), Some(TrySendError::Closed(())));
        assert_eq!(late.unwrap().send(2), Err(SendError(2)));
        assert_eq!(rx.blocking_recv(), Some(1));
        assert_eq!(rx.blocking_recv(), None);
        drop(rx);
        assert_eq!(dropped.unwrap().send(3), Err(SendError(3)));
    }

    /// As with tokio's channel, whose place these ends take.
    #[test]
    fn a_panic_may_unwind_past_the_ends_of_a_bounded_channel() {
        use std::panic::{AssertUnwindSafe, UnwindSafe, catch_unwind};

        struct Panics;

        impl Wake for Panics {
            fn wake(self: Arc<Self>) {
                panic!("the waker's");
            }
        }

        fn unwinds<E: UnwindSafe + RefUnwindSafe>(_: &E) {}

        let (tx, mut rx) = bounded(1);
        unwinds(&tx);
        unwinds(&rx);
        let waker = Waker::from(Arc::new(Panics));
        let cx = &mut Context::from_waker(&waker);
        assert_eq!(std::pin::pin!(rx.recv()).poll(cx), Poll::Pending);
        let permit = AssertUnwindSafe(tx.try_reserve().unwrap());
        assert!(catch_unwind(|| { permit }.0.send(1)).is_err());
        assert_eq!((rx.len(), rx.capacity()), (1, 0));

        let mut second = std::pin::pin!(tx.send(2));
        assert_eq!(second.as_mut().poll(cx), Poll::Pending);
        assert!(catch_unwind(AssertUnwindSafe(|| rx.try_recv())).is_err());
        assert_eq!(poll(second), Poll::Ready(Ok(())));
        assert_eq!(rx.try_recv(), Ok(2));
        assert_eq!(rx.capacity(), 1);
    }
}
