//! An unbounded channel for messages that hold somebody's answer: a reply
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
//! too. This is why there is no bounded twin on tokio's bounded channel: that
//! one counts a sender that waits for room, or holds a permit, as a send under
//! way, for as long as its task is not polled.

use std::future::Future;
use std::task::{Context, Poll};

use tokio::sync::mpsc;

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
