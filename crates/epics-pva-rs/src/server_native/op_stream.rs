//! What a MONITOR op reads its source's stream through, so that the op's end
//! can seal it: from then on the stream gives what the source queued before,
//! and reports its end only if the source had ended it before.

use std::sync::{Arc, Weak};
use std::task::{Context, Poll};

use epics_base_rs::runtime::sync::mpsc::error::TryRecvError;
use parking_lot::Mutex;

use super::peers::MonitorStat;
use super::shared_pv::{SealQueue, SquashTail};
use super::source::{MonitorStream, RawMonitorEvent};

pub(super) enum OpStream<T> {
    /// The source's queue seals itself ([`MonitorStream::sealer`]).
    Own(MonitorStream<T>),
    /// A channel is sealed by closing its receiver, which the subscriber
    /// reads from: the two share it. Only they do, a post takes no lock.
    Shared(Arc<Mutex<Channel<T>>>),
}

pub(super) struct Channel<T> {
    stream: MonitorStream<T>,
    /// Set by the seal: whether the source had ended the stream by then.
    /// Closing the receiver makes every channel look ended.
    sealed: Option<bool>,
}

/// Does not hold the channel: the source sees it close with the subscriber.
struct ChannelSealer<T>(Weak<Mutex<Channel<T>>>);

impl<T: Send> SealQueue for ChannelSealer<T> {
    fn seal(&self) {
        let Some(channel) = self.0.upgrade() else {
            return;
        };
        let mut channel = channel.lock();
        if channel.sealed.is_none() {
            channel.sealed = Some(channel.stream.producer_done());
            channel.stream.close();
        }
    }
}

impl<T: Send + 'static> OpStream<T> {
    pub(super) fn new(stream: MonitorStream<T>) -> (Self, Arc<dyn SealQueue>) {
        if let Some(sealer) = stream.sealer() {
            return (Self::Own(stream), sealer);
        }
        let channel = Arc::new(Mutex::new(Channel {
            stream,
            sealed: None,
        }));
        let sealer = ChannelSealer(Arc::downgrade(&channel));
        (Self::Shared(channel), Arc::new(sealer))
    }
}

impl<T> OpStream<T> {
    fn with<R>(&mut self, f: impl FnOnce(&mut MonitorStream<T>) -> R) -> R {
        match self {
            Self::Own(stream) => f(stream),
            Self::Shared(channel) => f(&mut channel.lock().stream),
        }
    }

    pub(super) fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        match self {
            Self::Own(stream) => poll_once(stream.recv(), cx),
            Self::Shared(channel) => channel.lock().poll_recv(cx),
        }
    }

    pub(super) fn try_recv(&mut self) -> Result<T, TryRecvError> {
        match self {
            Self::Own(stream) => stream.try_recv(),
            Self::Shared(channel) => channel.lock().try_recv(),
        }
    }

    pub(super) fn producer_done(&mut self) -> bool {
        match self {
            Self::Own(stream) => stream.producer_done(),
            Self::Shared(channel) => {
                let channel = channel.lock();
                channel
                    .sealed
                    .unwrap_or_else(|| channel.stream.producer_done())
            }
        }
    }

    /// The subscriber leaves a sealed stream that shares its producer
    /// ([`MonitorStream::Upstream`]).
    pub(super) fn close(&mut self) {
        if let Self::Own(stream) = self {
            stream.close();
        }
    }

    pub(super) fn drain_bound(&mut self) -> Option<usize> {
        self.with(|stream| stream.drain_bound())
    }

    pub(super) fn queued(&mut self) -> usize {
        self.with(|stream| stream.queued())
    }

    pub(super) fn front_behind(&mut self) -> Option<u64> {
        self.with(|stream| stream.front_behind())
    }

    pub(super) fn poll_holds(&mut self, cx: &Context<'_>) -> bool {
        self.with(|stream| stream.poll_holds(cx))
    }

    pub(super) fn report_into(&mut self, stat: &Arc<MonitorStat>) {
        self.with(|stream| stream.report_into(stat));
    }

    pub(super) fn seat_first(&mut self, seed: T) -> Result<(), T>
    where
        T: SquashTail,
    {
        self.with(|stream| stream.seat_first(seed))
    }
}

impl OpStream<RawMonitorEvent> {
    pub(super) fn hold_first(&mut self) {
        self.with(|stream| stream.hold_first());
    }

    pub(super) fn release_first(&mut self) -> Option<RawMonitorEvent> {
        self.with(|stream| stream.release_first())
    }
}

fn poll_once<F: Future>(fut: F, cx: &mut Context<'_>) -> Poll<F::Output> {
    std::pin::pin!(fut).poll(cx)
}

impl<T> Channel<T> {
    fn try_recv(&mut self) -> Result<T, TryRecvError> {
        match (self.stream.try_recv(), self.sealed) {
            (Err(TryRecvError::Disconnected), Some(false)) => Err(TryRecvError::Empty),
            (taken, _) => taken,
        }
    }

    fn poll_recv(&mut self, cx: &mut Context<'_>) -> Poll<Option<T>> {
        if self.sealed.is_none() {
            return poll_once(self.stream.recv(), cx);
        }
        match self.try_recv() {
            Ok(update) => Poll::Ready(Some(update)),
            Err(TryRecvError::Disconnected) => Poll::Ready(None),
            Err(TryRecvError::Empty) => Poll::Pending,
        }
    }
}

#[cfg(test)]
mod tests {
    use epics_base_rs::runtime::sync::mpsc;

    use super::*;

    fn poll(stream: &mut OpStream<u32>) -> Poll<Option<u32>> {
        stream.poll_recv(&mut Context::from_waker(std::task::Waker::noop()))
    }

    /// A sealed channel gives what was queued, and ends only if its source had
    /// ended it before the seal, whoever drops the sender after.
    #[test]
    fn a_sealed_channel_gives_its_queue_and_the_sources_own_end() {
        for ended in [false, true] {
            for posts in 0..3 {
                let (tx, rx) = mpsc::channel(4);
                let (mut stream, sealer) = OpStream::new(MonitorStream::from(rx));
                (0..posts).for_each(|n| tx.try_send(n).unwrap());
                let tx = (!ended).then_some(tx);
                sealer.seal();
                assert!(tx.as_ref().is_none_or(|tx| tx.try_send(9).is_err()));
                drop(tx);
                sealer.seal();
                assert_eq!(stream.producer_done(), ended);
                for n in 0..posts {
                    assert_eq!(poll(&mut stream), Poll::Ready(Some(n)));
                }
                let end = if ended {
                    Poll::Ready(None)
                } else {
                    Poll::Pending
                };
                assert_eq!(poll(&mut stream), end, "ended {ended}, {posts} posts");
                assert_eq!(stream.producer_done(), ended);
            }
        }
    }

    /// The op's end is no holder of the stream: the source sees the channel
    /// close with the subscriber.
    #[test]
    fn a_dropped_stream_closes_its_channel() {
        let (tx, rx) = mpsc::channel::<u32>(1);
        let (stream, sealer) = OpStream::new(MonitorStream::from(rx));
        assert!(!tx.is_closed());
        drop(stream);
        assert!(tx.is_closed());
        sealer.seal();
    }
}
