//! A connection's writer that lets go what the client reads and no more: how much
//! a socket takes unread is the system's own, and no test can count on it.

use std::collections::HashMap;
use std::io::IoSlice;
use std::net::SocketAddr;
use std::pin::Pin;
use std::sync::{Arc, LazyLock};
use std::task::{Context, Poll, Waker, ready};
use std::time::Instant;

use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;
use tokio::io::AsyncWrite;

use crate::frame_tx::CircuitWrite;

#[derive(Default)]
struct Writes {
    /// The bytes that may go; `None` for all.
    left: Option<usize>,
    /// Of a writer that waits for more of them.
    waker: Option<Waker>,
}

impl Writes {
    fn set(&mut self, left: Option<usize>) {
        self.left = left;
        if let Some(waker) = self.waker.take() {
            waker.wake();
        }
    }
}

/// The writes of each connection, by the client's address.
static WRITES: LazyLock<Mutex<HashMap<SocketAddr, Arc<Mutex<Writes>>>>> =
    LazyLock::new(Default::default);

fn writes_of(client: SocketAddr) -> Arc<Mutex<Writes>> {
    WRITES.lock().entry(client).or_default().clone()
}

pub(super) struct HeldWrite {
    inner: Box<dyn CircuitWrite>,
    writes: Arc<Mutex<Writes>>,
}

impl HeldWrite {
    pub(super) fn new(peer: SocketAddr, inner: Box<dyn CircuitWrite>) -> Self {
        Self {
            inner,
            writes: writes_of(peer),
        }
    }
}

impl AsyncWrite for HeldWrite {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<std::io::Result<usize>> {
        self.poll_write_vectored(cx, &[IoSlice::new(buf)])
    }

    fn poll_write_vectored(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        bufs: &[IoSlice<'_>],
    ) -> Poll<std::io::Result<usize>> {
        let this = self.get_mut();
        let mut inner = Pin::new(&mut this.inner);
        let mut writes = this.writes.lock();
        let Some(left) = writes.left else {
            drop(writes);
            return inner.poll_write_vectored(cx, bufs);
        };
        if left == 0 {
            writes.waker = Some(cx.waker().clone());
            return Poll::Pending;
        }
        let first = bufs.iter().find(|buf| !buf.is_empty());
        let first = first.map_or(&[][..], |buf| &buf[..buf.len().min(left)]);
        let written = ready!(inner.as_mut().poll_write(cx, first))?;
        writes.left = Some(left - written);
        Poll::Ready(Ok(written))
    }

    fn is_write_vectored(&self) -> bool {
        self.inner.is_write_vectored()
    }

    fn poll_flush(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut self.get_mut().inner).poll_flush(cx)
    }

    fn poll_shutdown(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut self.get_mut().inner).poll_shutdown(cx)
    }
}

impl CircuitWrite for HeldWrite {
    fn writer_owns_stall(&self) -> bool {
        self.inner.writer_owns_stall()
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, _: &[u8]) -> std::io::Result<usize> {
        Err(std::io::ErrorKind::WouldBlock.into())
    }
}

/// The client's hold on the server's [`HeldWrite`], until it is dropped.
pub(super) struct Hold {
    client: SocketAddr,
    writes: Arc<Mutex<Writes>>,
}

impl Hold {
    /// For a client that has read all there is.
    pub(super) fn new(client: SocketAddr) -> Self {
        let writes = writes_of(client);
        writes.lock().set(Some(0));
        Self { client, writes }
    }

    /// Let go what the client is about to read.
    pub(super) fn let_go(&self, bytes: usize) {
        let mut writes = self.writes.lock();
        let left = writes.left.map(|left| left + bytes);
        writes.set(left);
    }

    /// Wait until the writer stands in a write: it takes nothing else before the
    /// client reads on.
    pub(super) fn wait_for_writer(&self) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while self.writes.lock().waker.is_none() {
            assert!(Instant::now() < deadline, "the server has nothing to write");
            std::thread::yield_now();
        }
    }
}

impl Drop for Hold {
    fn drop(&mut self) {
        self.writes.lock().set(None);
        WRITES.lock().remove(&self.client);
    }
}
