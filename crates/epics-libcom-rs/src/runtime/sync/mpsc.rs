//! `tokio::sync::mpsc`'s channels under their names, for threads of different
//! priority and for messages that hold somebody's answer: a reply sender, a
//! completion, a hold on a put callback.
//!
//! A send of tokio's channel has several steps, and a sender can be stopped
//! between two of them. A receive meanwhile wakes itself until the sender goes
//! on, which it never does on a CPU that the receiver's higher priority keeps
//! busy. And if the receiver ends meanwhile, that send returns `Ok` while its
//! message, which nobody will take, is dropped only with the last sender.
//!
//! Here a send is done or not begun (see `list::List`), so neither a receive
//! nor an end waits for a sender. For the same reason a [`Permit`] does not
//! hold up the receiver's end: its send gives the message back then.
//!
//! A channel keeps storage for 16 messages at most; that of a longer queue is
//! freed message by message.

mod list;
mod onlookers;
mod room;

use std::future::poll_fn;
use std::mem::ManuallyDrop;
use std::panic::RefUnwindSafe;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::task::{Context, Poll, ready};

use tokio::task::coop::poll_proceed;

use super::UnlistedPriorityInheritanceMutex;
use crate::runtime::task::{RuntimeHandle, park_on_interruptible};
use error::{SendError, TryRecvError, TrySendError};
use list::{List, OWN, Taker};
use onlookers::Line;
use room::Room;

pub use tokio::sync::mpsc::error;

/// What the ends of a channel share beside its messages.
struct Ends {
    senders: AtomicUsize,
    /// Who waits in `closed()`.
    onlookers: UnlistedPriorityInheritanceMutex<Line>,
    /// A bounded channel has it.
    room: Option<Box<Room>>,
}

/// Only a waker's own code can panic, and it runs outside the lock.
impl RefUnwindSafe for Ends {}

/// The sending half of an [`unbounded_channel`].
pub struct UnboundedSender<T> {
    list: Arc<List<T, Ends>>,
}

/// A channel without a bound.
pub fn unbounded_channel<T>() -> (UnboundedSender<T>, UnboundedReceiver<T>) {
    with_room(None)
}

fn with_room<T>(room: Option<Room>) -> (UnboundedSender<T>, UnboundedReceiver<T>) {
    // The taker keeps one more for its next wait.
    let own = room.as_ref().map_or(OWN, |room| OWN.min(room.size() + 1));
    let ends = Ends {
        senders: AtomicUsize::new(1),
        onlookers: UnlistedPriorityInheritanceMutex::new(Line::default()),
        room: room.map(Box::new),
    };
    let (list, taker) = list::list(ends, own);
    (UnboundedSender { list }, UnboundedReceiver { taker })
}

impl<T> UnboundedSender<T> {
    /// The message comes back once the receiver has ended.
    pub fn send(&self, message: T) -> Result<(), SendError<T>> {
        if let Some(receiver) = self.list.push(message).map_err(SendError)? {
            receiver.wake();
        }
        Ok(())
    }

    /// Whether the receiver has ended.
    pub fn is_closed(&self) -> bool {
        self.list.is_closed()
    }

    /// Waits for the receiver's end.
    pub async fn closed(&self) {
        Closed {
            sender: self,
            place: None,
        }
        .await
    }

    /// A handle that does not keep the channel open.
    pub fn downgrade(&self) -> WeakUnboundedSender<T> {
        WeakUnboundedSender {
            list: Arc::clone(&self.list),
        }
    }
}

struct Closed<'a, T> {
    sender: &'a UnboundedSender<T>,
    place: Option<u64>,
}

impl<T> Future for Closed<'_, T> {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<()> {
        let sender = self.sender;
        let onlookers = &sender.list.beside.onlookers;
        let waits = match self.place {
            None => {
                self.place = Line::join(onlookers, cx.waker(), || sender.is_closed());
                self.place.is_some()
            }
            Some(place) => Line::look(onlookers, place, cx.waker()),
        };
        match waits {
            true => Poll::Pending,
            false => Poll::Ready(()),
        }
    }
}

impl<T> Drop for Closed<'_, T> {
    fn drop(&mut self) {
        if let Some(place) = self.place {
            let onlookers = &self.sender.list.beside.onlookers;
            let left = onlookers.lock().leave(place);
            drop(left);
        }
    }
}

impl<T> Clone for UnboundedSender<T> {
    fn clone(&self) -> Self {
        self.list.beside.senders.fetch_add(1, Ordering::Relaxed);
        Self {
            list: Arc::clone(&self.list),
        }
    }
}

impl<T> Drop for UnboundedSender<T> {
    fn drop(&mut self) {
        if self.list.beside.senders.fetch_sub(1, Ordering::AcqRel) == 1
            && let Some(receiver) = self.list.close()
        {
            receiver.wake();
        }
    }
}

/// [`UnboundedSender::downgrade`]'s handle.
pub struct WeakUnboundedSender<T> {
    list: Arc<List<T, Ends>>,
}

impl<T> WeakUnboundedSender<T> {
    /// A sender, unless the last one is gone.
    pub fn upgrade(&self) -> Option<UnboundedSender<T>> {
        let one_more = |senders| (senders > 0).then_some(senders + 1);
        let senders = &self.list.beside.senders;
        senders
            .try_update(Ordering::Relaxed, Ordering::Acquire, one_more)
            .ok()?;
        Some(UnboundedSender {
            list: Arc::clone(&self.list),
        })
    }

    /// How many senders are left.
    pub fn strong_count(&self) -> usize {
        self.list.beside.senders.load(Ordering::Acquire)
    }
}

impl<T> Clone for WeakUnboundedSender<T> {
    fn clone(&self) -> Self {
        Self {
            list: Arc::clone(&self.list),
        }
    }
}

/// The receiving half of an [`unbounded_channel`].
pub struct UnboundedReceiver<T> {
    taker: Taker<T, Ends>,
}

impl<T> UnboundedReceiver<T> {
    /// The next message; `None` when none comes any more.
    pub async fn recv(&mut self) -> Option<T> {
        poll_fn(|cx| self.poll_recv(cx)).await
    }

    /// [`Self::recv`]'s poll.
    pub fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        let turn = ready!(poll_proceed(cx));
        let next = loop {
            match self.taker.next() {
                Ok(message) => break Some(message),
                Err(TryRecvError::Disconnected) => break None,
                Err(TryRecvError::Empty) if self.taker.wait(cx.waker()) => return Poll::Pending,
                Err(TryRecvError::Empty) => {}
            }
        };
        turn.made_progress();
        Poll::Ready(next)
    }

    /// The next message, if one is there.
    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        self.taker.next()
    }

    /// [`Self::recv`], which stops the thread meanwhile.
    ///
    /// # Panics
    ///
    /// Inside an async runtime.
    #[track_caller]
    pub fn blocking_recv(&mut self) -> Option<T> {
        may_block();
        match self.try_recv() {
            Err(TryRecvError::Empty) => block_on(self.recv()),
            next => next.ok(),
        }
    }

    /// Whether no message is there.
    pub fn is_empty(&self) -> bool {
        self.taker.is_empty()
    }

    /// How many messages [`Self::try_recv`] would give now.
    ///
    /// Each message is counted once, so this takes as long as messages came
    /// since the last call.
    pub fn len(&self) -> usize {
        self.taker.len()
    }

    /// Whether every later send is refused: after [`Self::close`] or the last
    /// sender's end.
    pub fn is_closed(&self) -> bool {
        self.taker.list().is_closed()
    }

    /// How many senders are left.
    pub fn sender_strong_count(&self) -> usize {
        self.taker.list().beside.senders.load(Ordering::Acquire)
    }

    /// Refuses every later send. What was accepted before is still received,
    /// then `None`.
    pub fn close(&mut self) {
        let list = self.taker.list();
        let _own = list.close();
        if let Some(room) = &list.beside.room {
            room.close();
        }
        let onlookers = list.beside.onlookers.lock().all();
        onlookers.into_iter().for_each(|(_, waker)| waker.wake());
    }
}

impl<T> Drop for UnboundedReceiver<T> {
    fn drop(&mut self) {
        self.close();
        if let Some(room) = &self.taker.list().beside.room {
            (0..self.len()).for_each(|_| room.give());
        }
    }
}

/// Panics where tokio's own blocking calls do. Who drives a runtime has its
/// handle, so a thread without one need not ask the lock, which costs more than
/// a send.
#[track_caller]
fn may_block() {
    if RuntimeHandle::try_current().is_ok() {
        std::mem::forget(super::Mutex::const_new(()).blocking_lock());
    }
}

fn block_on<F: Future>(future: F) -> F::Output {
    park_on_interruptible(future, || false).expect("nothing ends the wait")
}

/// The sending half of a [`channel`].
pub struct Sender<T> {
    tx: UnboundedSender<T>,
}

/// A channel with room for `room` messages that are not taken yet.
///
/// # Panics
///
/// If `room` is 0.
#[track_caller]
pub fn channel<T>(room: usize) -> (Sender<T>, Receiver<T>) {
    assert!(
        room > 0,
        "a bounded channel has room for one message at least"
    );
    assert!(room <= Room::MAX, "no channel has room for {room} messages");
    let (tx, rx) = with_room(Some(Room::new(room)));
    (Sender { tx }, Receiver { rx })
}

fn bounded<T>(list: &List<T, Ends>) -> &Room {
    list.beside.room.as_deref().expect("made with room")
}

impl<T> Sender<T> {
    fn room(&self) -> &Room {
        bounded(&self.tx.list)
    }

    /// Waits for room. The message comes back once the receiver has ended.
    pub async fn send(&self, message: T) -> Result<(), SendError<T>> {
        match self.reserve().await {
            Ok(permit) => permit.send(message),
            Err(_) => Err(SendError(message)),
        }
    }

    /// Sends if there is room.
    pub fn try_send(&self, message: T) -> Result<(), TrySendError<T>> {
        match self.try_reserve() {
            Ok(permit) => permit.send(message).map_err(TrySendError::from),
            Err(TrySendError::Full(())) => Err(TrySendError::Full(message)),
            Err(TrySendError::Closed(())) => Err(TrySendError::Closed(message)),
        }
    }

    /// [`Self::send`], which stops the thread meanwhile.
    ///
    /// # Panics
    ///
    /// Inside an async runtime.
    #[track_caller]
    pub fn blocking_send(&self, message: T) -> Result<(), SendError<T>> {
        may_block();
        let room = match self.try_reserve() {
            Err(TrySendError::Full(())) => block_on(self.reserve()).ok(),
            room => room.ok(),
        };
        match room {
            Some(permit) => permit.send(message),
            None => Err(SendError(message)),
        }
    }

    /// Waits for room for one message.
    pub async fn reserve(&self) -> Result<Permit<'_, T>, SendError<()>> {
        self.room().take().await?;
        Ok(Permit { sender: self })
    }

    /// Room for one message, if there is some.
    pub fn try_reserve(&self) -> Result<Permit<'_, T>, TrySendError<()>> {
        self.room().try_take()?;
        Ok(Permit { sender: self })
    }

    /// Whether the receiver has ended.
    pub fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }

    /// Waits for the receiver's end.
    pub async fn closed(&self) {
        self.tx.closed().await
    }

    /// The room left.
    pub fn capacity(&self) -> usize {
        self.room().left()
    }

    /// The room of the empty channel.
    pub fn max_capacity(&self) -> usize {
        self.room().size()
    }

    /// A handle that does not keep the channel open.
    pub fn downgrade(&self) -> WeakSender<T> {
        WeakSender {
            tx: self.tx.downgrade(),
        }
    }
}

impl<T> Clone for Sender<T> {
    fn clone(&self) -> Self {
        Self {
            tx: self.tx.clone(),
        }
    }
}

/// [`Sender::downgrade`]'s handle.
pub struct WeakSender<T> {
    tx: WeakUnboundedSender<T>,
}

impl<T> WeakSender<T> {
    /// A sender, unless the last one is gone.
    pub fn upgrade(&self) -> Option<Sender<T>> {
        self.tx.upgrade().map(|tx| Sender { tx })
    }

    /// How many senders are left.
    pub fn strong_count(&self) -> usize {
        self.tx.strong_count()
    }
}

impl<T> Clone for WeakSender<T> {
    fn clone(&self) -> Self {
        Self {
            tx: self.tx.clone(),
        }
    }
}

/// Room for one message, given back if it is dropped.
pub struct Permit<'a, T> {
    sender: &'a Sender<T>,
}

impl<T> Permit<'_, T> {
    /// The message comes back once the receiver has ended.
    pub fn send(self, message: T) -> Result<(), SendError<T>> {
        let sender = ManuallyDrop::new(self).sender;
        // The receiver gives the room of what it took or left in the queue.
        sender
            .tx
            .send(message)
            .inspect_err(|_| sender.room().count_refused())
    }
}

impl<T> Drop for Permit<'_, T> {
    fn drop(&mut self) {
        self.sender.room().give();
    }
}

/// The receiving half of a [`channel`].
pub struct Receiver<T> {
    rx: UnboundedReceiver<T>,
}

impl<T> Receiver<T> {
    fn room(&self) -> &Room {
        bounded(self.rx.taker.list())
    }

    /// The next message; `None` when none comes any more.
    pub async fn recv(&mut self) -> Option<T> {
        poll_fn(|cx| self.poll_recv(cx)).await
    }

    /// [`Self::recv`]'s poll.
    pub fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        let next = ready!(self.rx.poll_recv(cx));
        if next.is_some() {
            self.room().give();
        }
        Poll::Ready(next)
    }

    /// The next message, if one is there.
    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        let message = self.rx.try_recv()?;
        self.room().give();
        Ok(message)
    }

    /// [`Self::recv`], which stops the thread meanwhile.
    ///
    /// # Panics
    ///
    /// Inside an async runtime.
    #[track_caller]
    pub fn blocking_recv(&mut self) -> Option<T> {
        self.rx.blocking_recv().inspect(|_| self.room().give())
    }

    /// Whether no message is there.
    pub fn is_empty(&self) -> bool {
        self.rx.is_empty()
    }

    /// How many messages [`Self::try_recv`] would give now. A [`Permit`] is none
    /// of them.
    ///
    /// Each message is counted once, so this takes as long as messages came
    /// since the last call.
    pub fn len(&self) -> usize {
        self.rx.len()
    }

    /// Whether every later send is refused: after [`Self::close`] or the last
    /// sender's end.
    pub fn is_closed(&self) -> bool {
        self.rx.is_closed()
    }

    /// The room left.
    pub fn capacity(&self) -> usize {
        self.room().left()
    }

    /// The room of the empty channel.
    pub fn max_capacity(&self) -> usize {
        self.room().size()
    }

    /// Refuses every later send, one that waits for room or holds a [`Permit`]
    /// too. What was accepted before is still received, then `None`.
    pub fn close(&mut self) {
        self.rx.close();
    }
}

macro_rules! opaque_debug {
    ($($end:ident),*) => {$(
        impl<T> std::fmt::Debug for $end<T> {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.debug_struct(stringify!($end)).finish_non_exhaustive()
            }
        }
    )*};
}
opaque_debug!(
    UnboundedSender,
    WeakUnboundedSender,
    UnboundedReceiver,
    Sender,
    WeakSender,
    Receiver
);

impl<T> std::fmt::Debug for Permit<'_, T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Permit").finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use std::cell::{Cell, RefCell};
    use std::mem::ManuallyDrop;
    use std::panic::{AssertUnwindSafe, UnwindSafe, catch_unwind};
    use std::pin::pin;
    use std::rc::Rc;
    use std::sync::Mutex;
    use std::task::{RawWaker, RawWakerVTable, Wake, Waker};
    use std::thread;
    use std::time::Instant;

    use fact_budget::FACT_BUDGET;

    use super::*;

    #[derive(Default)]
    struct Woken(AtomicUsize);

    impl Woken {
        fn new() -> (Arc<Self>, Waker) {
            let woken = Arc::new(Self::default());
            (Arc::clone(&woken), Waker::from(woken))
        }

        fn times(&self) -> usize {
            self.0.load(Ordering::Relaxed)
        }
    }

    impl Wake for Woken {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn poll_with<F: Future>(future: Pin<&mut F>, waker: &Waker) -> Poll<F::Output> {
        future.poll(&mut Context::from_waker(waker))
    }

    fn poll<F: Future>(future: Pin<&mut F>) -> Poll<F::Output> {
        poll_with(future, Waker::noop())
    }

    #[test]
    fn messages_come_in_the_order_sent() {
        let (tx, mut rx) = unbounded_channel();
        for n in 0..100 {
            tx.send(2 * n).unwrap();
            tx.clone().send(2 * n + 1).unwrap();
            assert_eq!(rx.try_recv(), Ok(n));
        }
        assert_eq!((rx.len(), rx.is_empty()), (100, false));
        for n in 100..200 {
            assert_eq!(rx.blocking_recv(), Some(n));
        }
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
    }

    /// As a plugin does with each frame: were they all counted each time, a
    /// receiver that is behind would stay behind.
    #[test]
    fn a_receiver_may_ask_with_each_message_how_many_are_left() {
        let start = Instant::now();
        let messages = 500_000;
        let (tx, mut rx) = unbounded_channel();
        (0..messages).for_each(|n| tx.send(n).unwrap());
        for n in 0..2 * messages {
            assert_eq!(rx.try_recv(), Ok(n));
            if n < messages {
                tx.send(messages + n).unwrap();
            }
            assert_eq!(rx.len(), messages.min(2 * messages - 1 - n));
            assert!(start.elapsed() < FACT_BUDGET, "{n} of {messages} received");
        }
    }

    #[test]
    fn a_send_wakes_the_waiting_receiver_once() {
        let (tx, mut rx) = unbounded_channel();
        let ((first, a), (second, b)) = (Woken::new(), Woken::new());
        assert!(poll_with(pin!(rx.recv()), &a).is_pending());
        assert!(poll_with(pin!(rx.recv()), &b).is_pending());
        tx.send(1).unwrap();
        tx.send(2).unwrap();
        assert_eq!((first.times(), second.times()), (0, 1), "the last to wait");
        assert_eq!((rx.try_recv(), rx.try_recv()), (Ok(1), Ok(2)));
    }

    #[test]
    fn a_closed_receiver_still_counts_its_senders() {
        let (tx, mut rx) = unbounded_channel::<u8>();
        let second = tx.clone();
        rx.close();
        assert_eq!(rx.sender_strong_count(), 2);
        drop(tx);
        assert_eq!(rx.sender_strong_count(), 1);
        drop(second);
        assert_eq!(rx.sender_strong_count(), 0);
    }

    #[test]
    fn only_the_last_senders_end_wakes_the_receiver() {
        let (tx, mut rx) = unbounded_channel::<u8>();
        let (woken, waker) = Woken::new();
        let (second, weak) = (tx.clone(), tx.downgrade());
        assert!(poll_with(pin!(rx.recv()), &waker).is_pending());
        drop(tx);
        assert_eq!((woken.times(), weak.strong_count()), (0, 1));
        let third = weak.upgrade().expect("a sender is left");
        drop(second);
        assert_eq!((woken.times(), rx.is_closed()), (0, false));
        drop(third);
        assert_eq!((woken.times(), rx.is_closed()), (1, true));
        assert!(weak.upgrade().is_none());
        assert_eq!(rx.try_recv(), Err(TryRecvError::Disconnected));
        assert_eq!(rx.blocking_recv(), None);
    }

    #[test]
    fn messages_are_counted_after_the_last_sender_left() {
        let (tx, mut rx) = unbounded_channel();
        (0..3).for_each(|n| tx.send(n).unwrap());
        assert_eq!(rx.len(), 3);
        drop(tx);
        assert_eq!((rx.len(), rx.is_empty()), (3, false));
        assert_eq!((rx.try_recv(), rx.len()), (Ok(0), 2));
    }

    #[test]
    fn an_ended_receiver_gives_the_message_back() {
        let (tx, rx) = unbounded_channel();
        tx.send(1).unwrap();
        assert!(!tx.is_closed());
        drop(rx);
        assert!(tx.is_closed());
        assert_eq!(tx.send(2), Err(SendError(2)));
    }

    #[test]
    fn whoever_waits_for_the_receivers_end_is_woken_by_it() {
        let (tx, mut rx) = channel::<u8>(1);
        let ((first, a), (second, b), (left, c)) = (Woken::new(), Woken::new(), Woken::new());
        let mut closed = Box::pin(tx.closed());
        assert!(poll_with(closed.as_mut(), &a).is_pending());
        assert!(poll_with(closed.as_mut(), &b).is_pending());
        assert!(poll_with(pin!(tx.closed()), &c).is_pending());
        assert_eq!(Arc::strong_count(&left), 2, "it does not wait any more");
        rx.close();
        assert_eq!(
            (first.times(), second.times(), left.times()),
            (0, 1, 0),
            "the last waker of who still waits"
        );
        assert_eq!(poll(closed.as_mut()), Poll::Ready(()));
        assert_eq!(poll(pin!(tx.closed())), Poll::Ready(()));
    }

    /// Else a receiver that keeps the only CPU from its sender does so for good.
    #[test]
    fn no_poll_wakes_its_own_task() {
        /// What `wait` returns if `comes` is what it waits for.
        fn once<F: Future>(wait: F, comes: impl Fn()) -> F::Output {
            let (woken, waker) = Woken::new();
            let clones = Clones(&waker, &comes);
            // SAFETY: dropped before `clones`.
            let waker = unsafe { clones.waker() };
            let polled = poll_with(pin!(wait), &waker);
            assert_eq!(woken.times(), 0, "it was not in the line yet");
            match polled {
                Poll::Ready(output) => output,
                Poll::Pending => panic!("nobody wakes it any more"),
            }
        }

        let (tx, mut rx) = unbounded_channel();
        assert_eq!(once(rx.recv(), || tx.send(1).unwrap()), Some(1));
        let tx = Cell::new(Some(tx));
        assert_eq!(once(rx.recv(), || drop(tx.take())), None);

        let (tx, rx) = channel(1);
        let rx = RefCell::new(rx);
        let room = || assert_eq!(rx.borrow_mut().try_recv(), Ok(1));
        tx.try_send(1).unwrap();
        assert_eq!(once(tx.send(2), room), Ok(()));
        let end = || rx.borrow_mut().close();
        assert_eq!(once(tx.send(3), end), Err(SendError(3)));

        let (tx, rx) = channel::<u8>(1);
        let rx = Cell::new(Some(rx));
        once(tx.closed(), || drop(rx.take()));
    }

    /// Uses its channel as it is woken or dropped, which a thread that holds
    /// the channel's lock could not do.
    struct Uses(Mutex<Option<Sender<Uses>>>);

    impl Uses {
        fn of(tx: &Sender<Uses>) -> Self {
            Self(Mutex::new(Some(tx.clone())))
        }

        fn run(&self) {
            if let Some(tx) = self.0.lock().unwrap().take() {
                let _ = poll(pin!(tx.closed()));
                let _ = poll(pin!(tx.send(Uses(Mutex::new(None)))));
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
    fn a_waker_and_a_message_may_use_their_channel() {
        let (tx, mut rx) = channel(1);
        let uses = || Waker::from(Arc::new(Uses::of(&tx)));
        let message = || Uses(Mutex::new(None));
        // The receiver's: replaced, then woken by a send.
        assert!(poll_with(pin!(rx.recv()), &uses()).is_pending());
        assert!(poll_with(pin!(rx.recv()), &uses()).is_pending());
        while rx.try_recv().is_ok() {}
        assert!(poll_with(pin!(rx.recv()), &uses()).is_pending());
        tx.try_send(message()).unwrap();
        // A waiting sender's: replaced, woken by a receive, by the end of
        // another one that was served, and dropped with its future.
        let mut waits = Box::pin(tx.send(message()));
        assert!(poll_with(waits.as_mut(), &uses()).is_pending());
        assert!(poll_with(waits.as_mut(), &uses()).is_pending());
        let mut next = Box::pin(tx.send(message()));
        assert!(poll_with(next.as_mut(), &uses()).is_pending());
        let mut last = Box::pin(tx.send(message()));
        assert!(poll_with(last.as_mut(), &uses()).is_pending());
        drop(last);
        drop(rx.try_recv());
        drop(waits);
        drop(next);
        while rx.try_recv().is_ok() {}
        // The end's: of one who waits for it, of a sender, of the receiver.
        let mut closed = Box::pin(tx.closed());
        assert!(poll_with(closed.as_mut(), &uses()).is_pending());
        assert!(poll_with(closed.as_mut(), &uses()).is_pending());
        while rx.try_recv().is_ok() {}
        assert!(poll_with(pin!(rx.recv()), &uses()).is_pending());
        tx.try_send(Uses::of(&tx)).unwrap();
        let mut waits = Box::pin(tx.send(message()));
        assert!(poll_with(waits.as_mut(), &uses()).is_pending());
        drop(rx);
        drop((closed, waits));
        assert_eq!(tx.downgrade().strong_count(), 1);
    }

    /// How often a task may go on in one poll, of 1000.
    fn in_one_poll(mut step: impl FnMut(&mut Context<'_>) -> bool) -> usize {
        // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the
        // exec-backend suite; the turn it counts is a tokio task's.
        let runtime = tokio::runtime::Builder::new_current_thread().build();
        let steps = poll_fn(|cx| Poll::Ready((0..1000).take_while(|_| step(cx)).count()));
        runtime.unwrap().block_on(steps)
    }

    #[test]
    fn a_task_that_never_waits_leaves_others_a_turn() {
        let (tx, mut rx) = unbounded_channel();
        (0..1000).for_each(|n| tx.send(n).unwrap());
        let taken = in_one_poll(|cx| rx.poll_recv(cx).is_ready());
        assert!((1..1000).contains(&taken), "{taken} received");
        let (tx, mut rx) = channel(1000);
        let sent = in_one_poll(|cx| pin!(tx.send(1)).poll(cx).is_ready());
        assert!((1..1000).contains(&sent), "{sent} sent");
        (sent..1000).for_each(|n| tx.try_send(n).unwrap());
        let taken = in_one_poll(|cx| rx.poll_recv(cx).is_ready());
        assert!((1..1000).contains(&taken), "{taken} received");
    }

    #[test]
    fn a_sender_waits_until_a_message_is_taken() {
        let (tx, mut rx) = channel(1);
        assert_eq!(poll(pin!(tx.send(1))), Poll::Ready(Ok(())));
        let mut second = pin!(tx.send(2));
        assert_eq!(poll(second.as_mut()), Poll::Pending);
        assert_eq!(poll(second.as_mut()), Poll::Pending);
        assert_eq!(poll(pin!(rx.recv())), Poll::Ready(Some(1)));
        assert_eq!(poll(second.as_mut()), Poll::Ready(Ok(())));
        assert_eq!(poll(pin!(rx.recv())), Poll::Ready(Some(2)));
        assert_eq!((rx.capacity(), rx.max_capacity()), (1, 1));
    }

    #[test]
    fn senders_get_room_in_the_order_they_came() {
        let (tx, mut rx) = channel(2);
        (0..2).for_each(|n| tx.try_send(n).unwrap());
        let mut waits: Vec<_> = (2..12)
            .map(|n| (n, Woken::new(), Box::pin(tx.send(n))))
            .collect();
        for (_, (_, waker), send) in &mut waits {
            assert!(poll_with(send.as_mut(), waker).is_pending());
        }
        // Two leave, one of them the first; their places are nobody's.
        drop(waits.remove(4));
        drop(waits.remove(0));
        for taken in 0..waits.len() {
            assert!(rx.try_recv().is_ok());
            assert_eq!(tx.try_send(99), Err(TrySendError::Full(99)), "passes");
            assert!(poll(pin!(tx.reserve())).is_pending(), "it does not pass");
            for (at, (_, (woken, _), _)) in waits.iter().enumerate() {
                assert_eq!(woken.times(), usize::from(at <= taken));
            }
            let send = &mut waits[taken].2;
            assert_eq!(poll(send.as_mut()), Poll::Ready(Ok(())));
        }
        let left: Vec<_> = std::iter::from_fn(|| rx.try_recv().ok()).collect();
        assert_eq!(left, [10, 11]);
        assert_eq!(tx.capacity(), 2);
    }

    #[test]
    fn a_waiting_send_that_is_dropped_leaves_the_others_their_places() {
        const WAIT: i32 = 12;
        let (tx, mut rx) = channel(1);
        tx.try_send(0).unwrap();
        let mut sends: Vec<_> = (1..=WAIT).map(|n| Some(Box::pin(tx.send(n)))).collect();
        for send in sends.iter_mut().flatten() {
            assert!(poll(send.as_mut()).is_pending());
        }
        for at in [0, 5, 11] {
            sends[at] = None;
        }
        assert_eq!(rx.try_recv(), Ok(0));
        for (at, send) in sends.iter_mut().enumerate() {
            let Some(send) = send else { continue };
            assert_eq!(poll(send.as_mut()), Poll::Ready(Ok(())));
            assert_eq!(rx.try_recv(), Ok(at as i32 + 1));
        }
        assert_eq!(tx.capacity(), 1);
    }

    #[test]
    fn room_wakes_who_polled_the_send_last() {
        let (tx, mut rx) = channel(1);
        tx.try_send(0).unwrap();
        let ((first, a), (last, b), (other, c)) = (Woken::new(), Woken::new(), Woken::new());
        let (mut send, mut next) = (pin!(tx.send(1)), pin!(tx.send(2)));
        assert!(poll_with(send.as_mut(), &a).is_pending());
        assert!(poll_with(next.as_mut(), &c).is_pending());
        assert!(poll_with(send.as_mut(), &b).is_pending());
        assert!(poll_with(send.as_mut(), &b).is_pending());
        assert_eq!(Arc::strong_count(&first), 2, "no longer in line");
        assert_eq!(rx.try_recv(), Ok(0));
        assert_eq!((first.times(), last.times(), other.times()), (0, 1, 0));
        assert_eq!(poll_with(send, &a), Poll::Ready(Ok(())));
    }

    #[test]
    fn a_send_dropped_with_its_room_hands_it_to_the_next() {
        let (tx, mut rx) = channel(1);
        tx.try_send(0).unwrap();
        let ((_, a), (second, b)) = (Woken::new(), Woken::new());
        let (mut first, mut next) = (Box::pin(tx.send(1)), Box::pin(tx.send(2)));
        assert!(poll_with(first.as_mut(), &a).is_pending());
        assert!(poll_with(next.as_mut(), &b).is_pending());
        assert_eq!(rx.try_recv(), Ok(0));
        assert_eq!(second.times(), 0);
        drop(first);
        assert_eq!(second.times(), 1);
        drop(next);
        assert_eq!(tx.capacity(), 1, "nobody waits any more");
    }

    /// The end waits for neither: nothing polls them meanwhile.
    #[test]
    fn a_sender_without_room_or_not_polled_with_it_gets_its_message_back() {
        let (tx, mut rx) = channel(1);
        tx.try_send(1).unwrap();
        let ((served, a), (refused, b)) = (Woken::new(), Woken::new());
        let mut given_room = pin!(tx.send(2));
        let mut without = pin!(tx.send(3));
        assert!(poll_with(given_room.as_mut(), &a).is_pending());
        assert!(poll_with(without.as_mut(), &b).is_pending());
        assert_eq!(rx.try_recv(), Ok(1));
        assert_eq!((served.times(), refused.times()), (1, 0));
        drop(rx);
        assert_eq!((served.times(), refused.times()), (1, 1));
        assert_eq!(poll(given_room), Poll::Ready(Err(SendError(2))));
        assert_eq!(poll(without), Poll::Ready(Err(SendError(3))));
        assert_eq!(poll(pin!(tx.send(4))), Poll::Ready(Err(SendError(4))));
        assert_eq!(tx.try_send(5), Err(TrySendError::Closed(5)));
        assert_eq!(tx.capacity(), 1);
    }

    /// The sender may hold a lock that who waits takes where it is woken.
    #[test]
    fn a_refused_send_wakes_nobody() {
        struct Sends(Permit<'static, i32>, Arc<Woken>);
        impl Sends {
            fn now(self) {
                let before = self.1.times();
                assert_eq!(self.0.send(1), Err(SendError(1)));
                assert_eq!(self.1.times(), before);
            }
        }
        struct Between(Mutex<Option<Sends>>);
        impl Wake for Between {
            fn wake(self: Arc<Self>) {
                self.0
                    .lock()
                    .unwrap()
                    .take()
                    .into_iter()
                    .for_each(Sends::now);
            }
        }
        let (tx, rx) = channel(1);
        let tx: &'static Sender<_> = Box::leak(Box::new(tx));
        let (woken, second) = Woken::new();
        let sends = Sends(tx.try_reserve().unwrap(), woken.clone());
        let first = Waker::from(Arc::new(Between(Mutex::new(Some(sends)))));
        let mut waits = [&first, &second].map(|waker| {
            let mut waits = Box::pin(tx.reserve());
            assert!(poll_with(waits.as_mut(), waker).is_pending());
            waits
        });
        drop(rx);
        assert_eq!(woken.times(), 1);
        for waits in &mut waits {
            assert!(matches!(poll(waits.as_mut()), Poll::Ready(Err(_))));
        }
        assert_eq!(tx.capacity(), 1);
    }

    #[test]
    fn a_permit_takes_room_until_it_is_dropped() {
        let (tx, rx) = channel::<i32>(1);
        let permit = tx.try_reserve().unwrap();
        assert_eq!((tx.capacity(), rx.capacity(), tx.max_capacity()), (0, 0, 1));
        assert_eq!((rx.len(), rx.is_empty()), (0, true));
        assert_eq!(tx.try_reserve().err(), Some(TrySendError::Full(())));
        let (woken, waker) = Woken::new();
        let mut waits = pin!(tx.reserve());
        assert!(poll_with(waits.as_mut(), &waker).is_pending());
        drop(permit);
        assert_eq!((woken.times(), tx.capacity()), (1, 0));
        assert!(poll(waits).is_ready());
        assert_eq!(tx.capacity(), 1);
    }

    #[test]
    fn every_way_to_take_a_message_makes_room() {
        let (tx, mut rx) = channel(1);
        tx.blocking_send(1).unwrap();
        assert_eq!((rx.len(), rx.is_empty()), (1, false));
        assert_eq!(rx.try_recv(), Ok(1));
        assert_eq!(rx.try_recv(), Err(TryRecvError::Empty));
        tx.try_send(2).unwrap();
        assert_eq!(rx.blocking_recv(), Some(2));
        tx.downgrade().upgrade().unwrap().try_send(3).unwrap();
        assert_eq!(poll(pin!(rx.recv())), Poll::Ready(Some(3)));
        assert_eq!(rx.capacity(), 1);
    }

    /// The end waits for no holder of a permit.
    #[test]
    fn a_closed_channel_gives_what_it_accepted_and_refuses_a_permits_message() {
        let (tx, mut rx) = channel(3);
        let (accepted, late, dropped) = (tx.try_reserve(), tx.try_reserve(), tx.try_reserve());
        accepted.unwrap().send(1).unwrap();
        rx.close();
        assert!(tx.is_closed());
        assert_eq!(tx.try_reserve().err(), Some(TrySendError::Closed(())));
        assert_eq!(late.unwrap().send(2), Err(SendError(2)));
        assert_eq!(tx.capacity(), 1, "the refused one's");
        assert_eq!(rx.blocking_recv(), Some(1));
        assert_eq!(rx.blocking_recv(), None);
        drop(rx);
        assert_eq!(dropped.unwrap().send(3), Err(SendError(3)));
        assert_eq!(tx.capacity(), 3);
    }

    #[test]
    fn what_the_receiver_leaves_in_the_queue_takes_no_room() {
        for (queued, closes_first) in (0..=3).flat_map(|n| [(n, false), (n, true)]) {
            let (tx, mut rx) = channel(3);
            (0..queued).for_each(|n| tx.try_send(n).unwrap());
            if closes_first {
                rx.close();
                assert_eq!(tx.capacity(), 3 - queued, "it may still take them");
            }
            drop(rx);
            assert_eq!(tx.capacity(), 3);
        }
    }

    /// Given up before it has room, with it, and after the end; or refused.
    #[test]
    fn a_send_that_waits_at_the_receivers_end_takes_no_room() {
        let (tx, mut rx) = channel(2);
        (0..2).for_each(|n| tx.try_send(n).unwrap());
        let mut sends: Vec<_> = (2..7).map(|n| Box::pin(tx.send(n))).collect();
        for send in &mut sends {
            assert!(poll(send.as_mut()).is_pending());
        }
        drop(sends.remove(3));
        (0..2).for_each(|n| assert_eq!(rx.try_recv(), Ok(n)));
        drop(sends.remove(0));
        drop(rx);
        drop(sends.remove(0));
        assert_eq!(poll(sends[0].as_mut()), Poll::Ready(Err(SendError(4))));
        drop(sends);
        assert_eq!(tx.capacity(), 2);
    }

    #[test]
    fn senders_on_their_threads_lose_and_double_nothing() {
        const SENDERS: usize = 4;
        const EACH: usize = if cfg!(miri) { 8 } else { 5_000 };
        let (tx, mut rx) = channel(3);
        let (closed, end) = (tx.clone(), tx.downgrade());
        let mut last = [0; SENDERS];
        thread::scope(|s| {
            for sender in 0..SENDERS {
                let tx = tx.clone();
                s.spawn(move || {
                    for n in 1..=EACH {
                        // One that is not taken up again takes no room along.
                        let once = poll(pin!(tx.reserve())).map(|permit| permit.unwrap());
                        match once {
                            Poll::Ready(permit) => permit.send((sender, n)).unwrap(),
                            Poll::Pending => tx.blocking_send((sender, n)).unwrap(),
                        }
                    }
                });
            }
            for _ in 0..SENDERS * EACH {
                let (sender, n) = rx.blocking_recv().unwrap();
                assert_eq!(std::mem::replace(&mut last[sender], n), n - 1);
            }
        });
        drop(tx);
        assert_eq!((rx.capacity(), end.strong_count()), (3, 1));
        thread::scope(|s| {
            s.spawn(|| block_on(closed.closed()));
            drop(rx);
        });
    }

    /// Has `.1` done before it is cloned, which is between the look of who is
    /// about to wait and their place in the line.
    struct Clones<'a>(&'a Waker, &'a dyn Fn());

    impl Clones<'_> {
        const VTABLE: RawWakerVTable =
            RawWakerVTable::new(Self::clone, Self::wake, Self::wake, |_| ());

        /// # Safety
        ///
        /// It is a borrow of `self`; its clones are not.
        unsafe fn waker(&self) -> Waker {
            unsafe { Waker::new(std::ptr::from_ref(self).cast(), &Self::VTABLE) }
        }

        fn clone(this: *const ()) -> RawWaker {
            // SAFETY: from `waker`.
            let Self(waker, before) = unsafe { &*this.cast::<Self>() };
            before();
            let clone = ManuallyDrop::new(Waker::clone(waker));
            RawWaker::new(clone.data(), clone.vtable())
        }

        fn wake(this: *const ()) {
            // SAFETY: from `waker`.
            unsafe { &*this.cast::<Self>() }.0.wake_by_ref();
        }
    }

    /// When a blocking call's end comes.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Comes {
        Before,
        /// After the look that finds nothing, before the one of the wait.
        BetweenTheLooks,
        /// Between that one and the place in the line.
        BeforeItWaits,
        BeforeItSleeps,
        InItsSleep,
    }

    impl Comes {
        const ALL: [Self; 5] = [
            Self::Before,
            Self::BetweenTheLooks,
            Self::BeforeItWaits,
            Self::BeforeItSleeps,
            Self::InItsSleep,
        ];

        /// What the wait of a blocking call returns when `end` comes at this
        /// point of it.
        fn within<F: Future>(self, wait: F, end: impl FnOnce()) -> F::Output {
            let (mut wait, end) = (pin!(wait), Cell::new(Some(end)));
            let comes = |now| {
                if self == now
                    && let Some(end) = end.take()
                {
                    end();
                }
            };
            comes(Self::BetweenTheLooks);
            let mut wake_is_left = true;
            let ended = block_on(poll_fn(|cx| {
                // The thread's last wait leaves one to this, which would hide
                // that one is lost.
                if std::mem::take(&mut wake_is_left) {
                    cx.waker().wake_by_ref();
                    return Poll::Pending;
                }
                let clones = Clones(cx.waker(), &|| comes(Self::BeforeItWaits));
                // SAFETY: dropped before `clones`.
                let waker = unsafe { clones.waker() };
                let polled = wait.as_mut().poll(&mut Context::from_waker(&waker));
                drop(waker);
                if polled.is_pending() {
                    comes(Self::BeforeItSleeps);
                }
                polled
            }));
            assert!(end.take().is_none(), "it never came to {self:?}");
            ended
        }
    }

    /// What `blocks` returns on a thread of its own, with `end` done once it
    /// `waits`.
    fn while_it_waits<R: Send>(
        blocks: impl FnOnce() -> R + Send,
        waits: impl Fn() -> bool,
        end: impl FnOnce(),
    ) -> R {
        thread::scope(|s| {
            let blocked = s.spawn(blocks);
            while !waits() {
                assert!(!blocked.is_finished(), "it has nothing to wait for");
                thread::yield_now();
            }
            end();
            blocked.join().unwrap()
        })
    }

    fn panics_with(held: impl Send + 'static) {
        let panics = move || {
            let _held = held;
            panic!("the other end's");
        };
        assert!(thread::spawn(panics).join().is_err());
    }

    /// There is no other end: none of these calls takes a time limit.
    #[test]
    fn a_blocking_send_ends_with_room_or_with_the_receiver() {
        type End = fn(&mut Option<Receiver<u8>>);
        let ends: [(End, bool); 5] = [
            (
                |rx| assert_eq!(rx.as_mut().unwrap().try_recv(), Ok(1)),
                true,
            ),
            (
                |rx| assert_eq!(rx.as_mut().unwrap().blocking_recv(), Some(1)),
                true,
            ),
            (|rx| rx.as_mut().unwrap().close(), false),
            (|rx| *rx = None, false),
            (|rx| panics_with(rx.take()), false),
        ];
        for (at, (end, room)) in ends.into_iter().enumerate() {
            for comes in Comes::ALL {
                let (tx, rx) = channel(1);
                tx.try_send(1).unwrap();
                let mut rx = Some(rx);
                let was = match comes {
                    Comes::Before => {
                        end(&mut rx);
                        tx.blocking_send(2)
                    }
                    Comes::InItsSleep => {
                        let waits = || tx.room().waiting() == 1;
                        while_it_waits(|| tx.blocking_send(2), waits, || end(&mut rx))
                    }
                    _ => comes.within(tx.send(2), || end(&mut rx)),
                };
                let case = format!("end {at}, {comes:?}");
                assert_eq!(was, if room { Ok(()) } else { Err(SendError(2)) }, "{case}");
                assert_eq!(tx.room().waiting(), 0, "{case}");
                if room {
                    assert_eq!(rx.unwrap().try_recv(), Ok(2), "{case}");
                    assert_eq!(tx.capacity(), 1, "{case}");
                }
            }
        }
    }

    /// One of the two kinds of channel.
    struct Kind<S, R> {
        channel: fn() -> (S, R),
        send: fn(&S),
        blocking_recv: fn(&mut R) -> Option<u8>,
        poll_recv: fn(&mut R, &mut Context<'_>) -> Poll<Option<u8>>,
        is_waited_for: fn(&S) -> bool,
    }

    /// As with the sends, there is no other end.
    #[test]
    fn a_blocking_receive_ends_with_a_message_or_with_the_last_sender() {
        fn ends<S: Send + Sync + 'static, R: Send>(of: Kind<S, R>) {
            type End<S> = fn(&mut Option<S>, fn(&S));
            let ends: [(End<S>, bool); 3] = [
                (|tx, send| send(tx.as_ref().unwrap()), true),
                (|tx, _| *tx = None, false),
                (|tx, _| panics_with(tx.take()), false),
            ];
            for (at, (end, message)) in ends.into_iter().enumerate() {
                for comes in Comes::ALL {
                    let (tx, mut rx) = (of.channel)();
                    let tx = Mutex::new(Some(tx));
                    let end = || end(&mut tx.lock().unwrap(), of.send);
                    let was = match comes {
                        Comes::Before => {
                            end();
                            (of.blocking_recv)(&mut rx)
                        }
                        Comes::InItsSleep => {
                            let waits = || (of.is_waited_for)(tx.lock().unwrap().as_ref().unwrap());
                            while_it_waits(|| (of.blocking_recv)(&mut rx), waits, end)
                        }
                        _ => comes.within(poll_fn(|cx| (of.poll_recv)(&mut rx, cx)), end),
                    };
                    let case = format!("end {at}, {comes:?}");
                    assert_eq!(was, message.then_some(1), "{case}");
                    drop(tx);
                    assert_eq!((of.blocking_recv)(&mut rx), None, "{case}");
                }
            }
        }

        ends(Kind {
            channel: unbounded_channel,
            send: |tx| tx.send(1).unwrap(),
            blocking_recv: UnboundedReceiver::blocking_recv,
            poll_recv: UnboundedReceiver::poll_recv,
            is_waited_for: |tx| tx.list.is_waited_for(),
        });
        ends(Kind {
            channel: || channel(1),
            send: |tx| tx.blocking_send(1).unwrap(),
            blocking_recv: Receiver::blocking_recv,
            poll_recv: Receiver::poll_recv,
            is_waited_for: |tx| tx.tx.list.is_waited_for(),
        });
    }

    #[test]
    fn a_closed_receiver_that_blocks_takes_what_is_left() {
        let (tx, mut rx) = channel(2);
        (1..3).for_each(|n| tx.blocking_send(n).unwrap());
        rx.close();
        let left: [_; 3] = std::array::from_fn(|_| rx.blocking_recv());
        assert_eq!(left, [Some(1), Some(2), None]);
        assert_eq!(tx.blocking_send(3), Err(SendError(3)));
    }

    #[test]
    fn a_blocking_send_does_not_pass_one_that_waits() {
        let (tx, mut rx) = channel(1);
        tx.try_send(1).unwrap();
        let mut first = pin!(tx.send(2));
        assert!(poll(first.as_mut()).is_pending());
        let waits = || tx.room().waiting() == 2;
        let was = while_it_waits(
            || tx.blocking_send(3),
            waits,
            || {
                assert_eq!(rx.try_recv(), Ok(1));
                assert_eq!(rx.try_recv(), Err(TryRecvError::Empty), "it passes");
                assert_eq!(poll(first.as_mut()), Poll::Ready(Ok(())));
                assert_eq!(rx.try_recv(), Ok(2));
            },
        );
        assert_eq!((was, rx.try_recv()), (Ok(()), Ok(3)));
    }

    /// With room for one message both ends wait over and over, and a sender for
    /// its answer each time.
    #[test]
    fn blocking_calls_on_their_threads_miss_no_wake() {
        const MESSAGES: usize = if cfg!(miri) { 32 } else { 100_000 };
        for senders in [1, 8] {
            let (tx, mut rx) = channel(1);
            let (ask, mut asked) = unbounded_channel();
            let (answers, waiting): (Vec<_>, Vec<_>) = (0..senders).map(|_| channel(1)).unzip();
            thread::scope(|s| {
                for (at, mut answer) in waiting.into_iter().enumerate() {
                    let (tx, ask) = (tx.clone(), ask.clone());
                    s.spawn(move || {
                        for n in 0..MESSAGES / senders {
                            tx.blocking_send(n).unwrap();
                        }
                        drop(tx);
                        for n in 0..MESSAGES / senders {
                            ask.send((at, n)).unwrap();
                            assert_eq!(answer.blocking_recv(), Some(n));
                        }
                    });
                }
                drop((tx, ask));
                let mut sum = 0;
                while let Some(n) = rx.blocking_recv() {
                    sum += n;
                }
                let each = MESSAGES / senders;
                assert_eq!(sum, senders * (each * (each - 1) / 2));
                while let Some((at, n)) = asked.blocking_recv() {
                    answers[at].blocking_send(n).unwrap();
                }
            });
        }
    }

    /// A waker that counts how many of it there are and how often it wakes.
    #[test]
    fn who_blocks_registers_once_and_is_woken_once() {
        struct Hands(Waker, AtomicUsize);
        impl Wake for Hands {
            fn wake(self: Arc<Self>) {
                self.1.fetch_add(1, Ordering::Relaxed);
                self.0.wake_by_ref();
            }
        }
        /// Blocks on `future`, and says how often the thread was woken.
        fn counted<F: Future>(future: F, then: impl FnOnce()) -> (F::Output, usize) {
            let (mut future, mut then, mut hands) = (pin!(future), Some(then), None);
            let out = block_on(poll_fn(|cx| {
                let hands = hands.get_or_insert_with(|| {
                    Arc::new(Hands(cx.waker().clone(), AtomicUsize::new(0)))
                });
                let waker = Waker::from(Arc::clone(hands));
                let polled = future.as_mut().poll(&mut Context::from_waker(&waker));
                drop(waker);
                if polled.is_pending() {
                    assert_eq!(Arc::strong_count(hands), 2, "registered once");
                    then.take().into_iter().for_each(|then| then());
                }
                polled
            }));
            let hands = hands.unwrap();
            assert_eq!(Arc::strong_count(&hands), 1, "nothing is left behind");
            (out, hands.1.load(Ordering::Relaxed))
        }

        let (tx, mut rx) = channel(1);
        tx.try_send(1).unwrap();
        let sent = counted(tx.send(2), || assert_eq!(rx.try_recv(), Ok(1)));
        assert_eq!(sent, (Ok(()), 1));
        assert_eq!(rx.try_recv(), Ok(2));
        let came = counted(rx.recv(), || tx.try_send(3).unwrap());
        assert_eq!(came, (Some(3), 1));
        let ended = counted(rx.recv(), || drop(tx));
        assert_eq!(ended, (None, 1));
    }

    /// As tokio's calls do, and also where they need not wait; a thread that
    /// only has a runtime's handle may.
    #[test]
    fn a_blocking_call_inside_a_runtime_panics() {
        let calls: [fn(); 6] = [
            || assert_eq!(channel(1).0.blocking_send(1), Ok(())),
            || {
                let (tx, _rx) = channel(1);
                tx.try_send(1).unwrap();
                tx.blocking_send(1).unwrap();
            },
            || assert_eq!(channel::<u8>(1).1.blocking_recv(), None),
            || {
                let (tx, mut rx) = channel(1);
                tx.try_send(1).unwrap();
                rx.blocking_recv();
            },
            || assert_eq!(unbounded_channel::<u8>().1.blocking_recv(), None),
            || {
                let (tx, mut rx) = unbounded_channel();
                tx.send(1).unwrap();
                rx.blocking_recv();
            },
        ];
        // RTEMS-EXEC-MODEL-ALLOW(1): checked - runs and passes in the
        // exec-backend suite; it is tokio's runtime that is asked about.
        let runtime = tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap();
        for (at, call) in calls.into_iter().enumerate() {
            let inside = runtime.block_on(async { catch_unwind(call) });
            let Err(why) = inside else {
                panic!("call {at} went through");
            };
            let why = why.downcast::<String>().unwrap();
            assert!(
                why.contains("Cannot block the current thread"),
                "{at}: {why}"
            );
        }
        let _handle = runtime.enter();
        let (tx, mut rx) = channel(1);
        tx.blocking_send(1).unwrap();
        assert_eq!(rx.blocking_recv(), Some(1));
    }

    /// Can fail only where reads are done out of turn: on ARM, or under Miri.
    #[test]
    fn who_is_told_the_end_sees_what_was_done_before_it() {
        fn told(goes: impl Send, mut is_told: impl FnMut() -> bool) {
            let done = AtomicUsize::new(0);
            thread::scope(|s| {
                s.spawn(|| {
                    done.store(1, Ordering::Relaxed);
                    drop(goes);
                });
                while !is_told() {
                    thread::yield_now();
                }
                assert_eq!(done.load(Ordering::Relaxed), 1);
            });
        }

        for _ in 0..if cfg!(miri) { 4 } else { 100 } {
            let (tx, mut rx) = unbounded_channel::<u8>();
            told(tx, || rx.try_recv() == Err(TryRecvError::Disconnected));
            let (tx, _rx) = unbounded_channel::<u8>();
            let weak = tx.downgrade();
            told(tx, || weak.strong_count() == 0);
            let (tx, _rx) = unbounded_channel::<u8>();
            let weak = tx.downgrade();
            told(tx, || weak.upgrade().is_none());
            let (tx, rx) = unbounded_channel::<u8>();
            told(rx, || tx.is_closed());
            let (tx, rx) = unbounded_channel();
            told(rx, || tx.send(1).is_err());
            let (tx, rx) = channel(10_000);
            told(rx, || {
                matches!(tx.try_send(1), Err(TrySendError::Closed(_)))
            });
        }
    }

    /// As tokio's ends do, whose place these take.
    #[test]
    fn a_panic_may_unwind_past_the_ends() {
        struct Panics;
        impl Wake for Panics {
            fn wake(self: Arc<Self>) {
                panic!("the waker's");
            }
        }
        fn unwinds<E: UnwindSafe + RefUnwindSafe>(_: &E) {}

        let (tx, mut rx) = channel(1);
        unwinds(&tx);
        unwinds(&rx);
        let waker = Waker::from(Arc::new(Panics));
        assert!(poll_with(pin!(rx.recv()), &waker).is_pending());
        let permit = AssertUnwindSafe(tx.try_reserve().unwrap());
        assert!(catch_unwind(|| { permit }.0.send(1)).is_err());
        assert_eq!((rx.len(), rx.capacity()), (1, 0));

        let mut second = pin!(tx.send(2));
        assert!(poll_with(second.as_mut(), &waker).is_pending());
        assert!(catch_unwind(AssertUnwindSafe(|| rx.try_recv())).is_err());
        assert_eq!(poll(second), Poll::Ready(Ok(())));
        assert_eq!(rx.try_recv(), Ok(2));
        assert_eq!(rx.capacity(), 1);
    }

    /// Compiles as long as they do, and no longer than that.
    #[test]
    fn the_ends_go_to_other_threads_if_their_messages_may() {
        fn go<T: Send + Sync>() {}
        go::<(UnboundedSender<Cell<u8>>, UnboundedReceiver<Cell<u8>>)>();
        go::<(WeakUnboundedSender<Cell<u8>>, Permit<'_, Cell<u8>>)>();

        trait Stays<Reason> {
            fn stays() {}
        }
        impl<T> Stays<()> for T {}
        impl<T: Send> Stays<u8> for T {}
        impl<T: Sync> Stays<u16> for T {}
        UnboundedSender::<Rc<u8>>::stays();
        UnboundedReceiver::<Rc<u8>>::stays();
        WeakUnboundedSender::<Rc<u8>>::stays();
        Permit::<'_, Rc<u8>>::stays();
    }
}
