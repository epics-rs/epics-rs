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

use tokio::sync::Semaphore;
use tokio::sync::mpsc::{self, error::SendError};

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

    pub fn try_recv(&mut self) -> Result<T, mpsc::error::TryRecvError> {
        self.rx.try_recv()
    }

    pub fn is_empty(&self) -> bool {
        self.rx.is_empty()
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
    let room = Arc::new(Semaphore::new(room));
    let receiver = BoundedReceiver {
        room: Arc::clone(&room),
        rx,
    };
    (Sender { tx, room }, receiver)
}

/// The sending half of a [`bounded`] channel.
pub struct Sender<T> {
    tx: mpsc::UnboundedSender<T>,
    room: Arc<Semaphore>,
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
        match self.room.acquire().await {
            // The receiver makes it again as it takes the message.
            Ok(room) => room.forget(),
            Err(_) => return Err(SendError(message)),
        }
        self.tx.send(message)
    }

    pub fn is_closed(&self) -> bool {
        self.tx.is_closed()
    }
}

/// The receiving half of a [`bounded`] channel.
pub struct BoundedReceiver<T> {
    room: Arc<Semaphore>,
    rx: Receiver<T>,
}

impl<T> BoundedReceiver<T> {
    pub async fn recv(&mut self) -> Option<T> {
        let message = self.rx.recv().await;
        if message.is_some() {
            self.room.add_permits(1);
        }
        message
    }
}

impl<T> Drop for BoundedReceiver<T> {
    fn drop(&mut self) {
        self.room.close();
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
}
