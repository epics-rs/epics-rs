//! Channels for messages that hold somebody's answer: a reply
//! sender, a completion, a hold on a put callback.
//!
//! Such a message is answered at the latest when it is dropped, so none may be
//! left lying once its receiver has ended. tokio's own receiver leaves one: a
//! send that it had counted, but not stored yet when it was dropped, returns
//! `Ok`, and what it stores then goes only with the last sender. This one
//! takes everything the channel accepted before it goes, however it ends.
//!
//! The end waits for such a send, and for nothing else: a few instructions of
//! the sending thread and at most one allocation, with no lock held and no
//! code of the message's run. So it may happen anywhere, on a shared worker
//! too. [`bounded`] keeps its room beside the channel for that: tokio's bounded
//! channel counts a sender that waits for room, or holds a permit, as a send
//! under way, for as long as its task is not polled.

use std::future::Future;
use std::sync::Arc;
use std::task::{Context, Poll};

use tokio::sync::mpsc::{
    self,
    error::{SendError, TryRecvError, TrySendError},
};
use tokio::sync::{Semaphore, SemaphorePermit, TryAcquireError};

use super::task::ThreadDrive;

/// The receiving half; [`channel`] makes it.
pub struct Receiver<T> {
    rx: mpsc::UnboundedReceiver<T>,
}

/// An unbounded channel whose receiver leaves no accepted message lying.
pub fn channel<T>() -> (mpsc::UnboundedSender<T>, Receiver<T>) {
    let (tx, rx) = mpsc::unbounded_channel();
    (tx, rx.into())
}

impl<T> Receiver<T> {
    pub async fn recv(&mut self) -> Option<T> {
        self.rx.recv().await
    }

    pub fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        self.rx.poll_recv(cx)
    }

    pub fn try_recv(&mut self) -> Result<T, TryRecvError> {
        self.rx.try_recv()
    }

    /// # Panics
    ///
    /// Inside an async runtime.
    pub fn blocking_recv(&mut self) -> Option<T> {
        self.rx.blocking_recv()
    }

    pub fn is_empty(&self) -> bool {
        self.rx.is_empty()
    }

    pub fn len(&self) -> usize {
        self.rx.len()
    }

    /// Refuses every later send; what was accepted before is still received,
    /// then `None`.
    pub fn close(&mut self) {
        self.rx.close();
    }

    /// Refuses every later send and takes the next message accepted before;
    /// `None` once there is none and no send is under way.
    pub fn take_last(&mut self) -> Option<T> {
        self.rx.close();
        let drive = ThreadDrive::enter();
        let mut cx = Context::from_waker(drive.waker());
        loop {
            // A spent budget would be a wait for a turn that does not end here.
            let next = std::pin::pin!(tokio::task::coop::unconstrained(self.rx.recv()));
            match next.poll(&mut cx) {
                Poll::Ready(message) => return message,
                Poll::Pending => drive.park(None),
            }
        }
    }
}

impl<T> From<mpsc::UnboundedReceiver<T>> for Receiver<T> {
    fn from(rx: mpsc::UnboundedReceiver<T>) -> Self {
        Self { rx }
    }
}

impl<T> Drop for Receiver<T> {
    fn drop(&mut self) {
        while self.take_last().is_some() {}
    }
}

/// [`channel`] with room for `room` messages not taken yet.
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

/// The sending half of a [`bounded`] channel.
pub struct Sender<T> {
    tx: mpsc::UnboundedSender<T>,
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
    tx: &'a mpsc::UnboundedSender<T>,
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
    use super::*;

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
}
