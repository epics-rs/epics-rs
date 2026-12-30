//! The send side of a PVA TCP circuit: frames gathered for one vectored
//! write. Short parts are copied into one contiguous run, so a storm of tiny
//! frames still costs few iovecs; a long part, and every shared body, goes on
//! the wire from where it already is.

use bytes::Bytes;
use epics_base_rs::runtime::blocking_io::{ChannelWriter, GuardedWriter, SendStallOwner};
use tokio::io::{AsyncWrite, AsyncWriteExt};

/// A circuit's write half, which says whether the writer task above it must
/// end the circuit once the peer stops taking bytes. It must where it writes
/// the socket itself; where a pump writes the socket, the pump was told who
/// ends it when it was spawned, and the half reports that.
pub(crate) trait CircuitWrite: AsyncWrite + Unpin + Send {
    fn writer_owns_stall(&self) -> bool;

    /// Write what the transport takes now, or `WouldBlock`: never waits,
    /// asks no one to wake a task later, and the bytes it takes need no
    /// flush. A half that cannot promise all three is always `WouldBlock`,
    /// and the writer task writes for it.
    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize>;

    /// [`Self::try_write`] over `bufs` in order, of which it may take less
    /// than the transport has room for.
    #[cfg(feature = "client")]
    fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
        let first = bufs.iter().find(|buf| !buf.is_empty());
        self.try_write(first.map_or(&[], |buf| buf))
    }
}

/// A pump half parks the waker it is polled with in its one room slot. The
/// no-op one parked here is replaced before anyone waits on that slot: a
/// `WouldBlock` hands the frame to the writer task, which polls again with
/// its own waker, and no one writes ahead of the writer task until it is done.
#[cfg(feature = "client")]
fn try_pump_write<W: AsyncWrite + Unpin>(w: &mut W, buf: &[u8]) -> std::io::Result<usize> {
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    match std::pin::Pin::new(w).poll_write(&mut cx, buf) {
        std::task::Poll::Ready(res) => res,
        std::task::Poll::Pending => Err(std::io::ErrorKind::WouldBlock.into()),
    }
}

fn pump_leaves_stall_to_writer(owner: SendStallOwner) -> bool {
    match owner {
        SendStallOwner::Caller => true,
        SendStallOwner::Pump | SendStallOwner::PumpSinceProgress => false,
    }
}

impl CircuitWrite for ChannelWriter {
    fn writer_owns_stall(&self) -> bool {
        pump_leaves_stall_to_writer(self.stall_owner())
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        try_pump_write(self, buf)
    }
}

impl CircuitWrite for GuardedWriter {
    fn writer_owns_stall(&self) -> bool {
        pump_leaves_stall_to_writer(self.stall_owner())
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        try_pump_write(self, buf)
    }
}

#[cfg(tokio_backend)]
impl CircuitWrite for tokio::net::tcp::OwnedWriteHalf {
    fn writer_owns_stall(&self) -> bool {
        true
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        tokio::net::tcp::OwnedWriteHalf::try_write(self, buf)
    }

    #[cfg(feature = "client")]
    fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
        tokio::net::tcp::OwnedWriteHalf::try_write_vectored(self, bufs)
    }
}

#[cfg(unix)]
impl CircuitWrite for epics_base_rs::runtime::readiness::WriteHalf {
    fn writer_owns_stall(&self) -> bool {
        true
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        epics_base_rs::runtime::readiness::WriteHalf::try_write(self, buf)
    }

    #[cfg(feature = "client")]
    fn try_write_vectored(&mut self, bufs: &[std::io::IoSlice<'_>]) -> std::io::Result<usize> {
        epics_base_rs::runtime::readiness::WriteHalf::try_write_vectored(self, bufs)
    }
}

/// A split stream: TLS, and the tests' in-memory pipes. TLS keeps ciphertext
/// until a flush, so the writer task writes every frame.
impl<T: AsyncWrite + Send> CircuitWrite for tokio::io::WriteHalf<T> {
    fn writer_owns_stall(&self) -> bool {
        true
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, _buf: &[u8]) -> std::io::Result<usize> {
        Err(std::io::ErrorKind::WouldBlock.into())
    }
}

/// Both ends of a TLS handshake for a server name of its own.
#[cfg(all(test, feature = "tls", tokio_backend))]
pub(crate) fn test_tls() -> (
    tokio_rustls::TlsAcceptor,
    tokio_rustls::TlsConnector,
    rustls::pki_types::ServerName<'static>,
) {
    let cert = rcgen::generate_simple_self_signed(vec!["localhost".to_string()]).unwrap();
    let der = rustls::pki_types::CertificateDer::from(cert.cert.der().to_vec());
    let key = rustls::pki_types::PrivatePkcs8KeyDer::from(cert.key_pair.serialize_der());
    let provider = std::sync::Arc::new(rustls::crypto::ring::default_provider());
    let server = rustls::ServerConfig::builder_with_provider(provider.clone())
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_no_client_auth()
        .with_single_cert(vec![der.clone()], key.into())
        .unwrap();
    let mut roots = rustls::RootCertStore::empty();
    roots.add(der).unwrap();
    let client = rustls::ClientConfig::builder_with_provider(provider)
        .with_safe_default_protocol_versions()
        .unwrap()
        .with_root_certificates(roots)
        .with_no_client_auth();
    (
        std::sync::Arc::new(server).into(),
        std::sync::Arc::new(client).into(),
        "localhost".try_into().unwrap(),
    )
}

/// A part at most this long is copied into the batch's contiguous run.
const COPY_MAX: usize = 4 * 1024;

#[derive(Default)]
pub(crate) struct WireBatch {
    bytes: Vec<u8>,
    parts: Vec<Part>,
    len: usize,
}

enum Part {
    Copied(std::ops::Range<usize>),
    Owned(Vec<u8>),
    Shared(Bytes),
}

impl WireBatch {
    /// Bytes in the batch.
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// Append a frame: `head`, then `body`. Returns `head` when the batch
    /// copied its bytes and holds no part of it.
    pub(crate) fn push(&mut self, head: Vec<u8>, body: Bytes) -> Option<Vec<u8>> {
        self.len += head.len() + body.len();
        let spent = if head.len() > COPY_MAX {
            self.parts.push(Part::Owned(head));
            None
        } else if self.bytes.is_empty() {
            self.bytes = head;
            self.copied(0);
            None
        } else {
            let start = self.bytes.len();
            self.bytes.extend_from_slice(&head);
            self.copied(start);
            Some(head)
        };
        if body.len() > COPY_MAX {
            self.parts.push(Part::Shared(body));
        } else {
            let start = self.bytes.len();
            self.bytes.extend_from_slice(&body);
            self.copied(start);
        }
        spent
    }

    /// Account `bytes[start..]`, just appended, to the run it extends.
    fn copied(&mut self, start: usize) {
        let end = self.bytes.len();
        if start == end {
            return;
        }
        match self.parts.last_mut() {
            Some(Part::Copied(run)) if run.end == start => run.end = end,
            _ => self.parts.push(Part::Copied(start..end)),
        }
    }

    /// Empty the batch and hand back its contiguous run.
    pub(crate) fn clear(&mut self) -> Vec<u8> {
        self.parts.clear();
        self.len = 0;
        std::mem::take(&mut self.bytes)
    }

    /// Write the whole batch to `w` and flush it: TLS keeps ciphertext until
    /// a flush, and no later write need come. `between` is called when `at`
    /// bytes are written.
    pub(crate) async fn write_in_two<W>(
        &self,
        w: &mut W,
        at: usize,
        between: impl FnOnce(),
    ) -> std::io::Result<()>
    where
        W: AsyncWrite + Unpin + ?Sized,
    {
        let slices = self.parts.iter().map(|part| self.part(part));
        if at == 0 {
            between();
            write_all(w, slices.map(std::io::IoSlice::new).collect()).await?;
            return w.flush().await;
        }
        let (mut first, mut rest) = (Vec::new(), Vec::new());
        let mut left = at;
        for slice in slices {
            let (a, b) = slice.split_at(left.min(slice.len()));
            left -= a.len();
            first.push(std::io::IoSlice::new(a));
            rest.push(std::io::IoSlice::new(b));
        }
        write_all(w, first).await?;
        between();
        write_all(w, rest).await?;
        w.flush().await
    }

    fn part<'a>(&'a self, part: &'a Part) -> &'a [u8] {
        match part {
            Part::Copied(range) => &self.bytes[range.clone()],
            Part::Owned(v) => v,
            Part::Shared(b) => b,
        }
    }

    /// The batch as it goes on the wire.
    #[cfg(test)]
    pub(crate) fn wire(&self) -> Vec<u8> {
        let parts: Vec<_> = self.parts.iter().map(|p| self.part(p)).collect();
        parts.concat()
    }
}

async fn write_all<W>(w: &mut W, mut slices: Vec<std::io::IoSlice<'_>>) -> std::io::Result<()>
where
    W: AsyncWrite + Unpin + ?Sized,
{
    if let [one] = &slices[..] {
        return w.write_all(one).await;
    }
    let mut slices = &mut slices[..];
    std::io::IoSlice::advance_slices(&mut slices, 0);
    while !slices.is_empty() {
        let n = w.write_vectored(slices).await?;
        if n == 0 {
            return Err(std::io::ErrorKind::WriteZero.into());
        }
        std::io::IoSlice::advance_slices(&mut slices, n);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Takes at most `cap` bytes per write, from at most two slices.
    struct Trickle {
        out: Vec<u8>,
        cap: usize,
        writes: usize,
    }

    impl AsyncWrite for Trickle {
        fn poll_write(
            mut self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &[u8],
        ) -> std::task::Poll<std::io::Result<usize>> {
            let n = buf.len().min(self.cap);
            self.out.extend_from_slice(&buf[..n]);
            self.writes += 1;
            std::task::Poll::Ready(Ok(n))
        }

        fn poll_write_vectored(
            mut self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            bufs: &[std::io::IoSlice<'_>],
        ) -> std::task::Poll<std::io::Result<usize>> {
            let mut left = self.cap;
            for b in bufs.iter().take(2) {
                let n = b.len().min(left);
                self.out.extend_from_slice(&b[..n]);
                left -= n;
            }
            self.writes += 1;
            std::task::Poll::Ready(Ok(self.cap - left))
        }

        fn is_write_vectored(&self) -> bool {
            true
        }

        fn poll_flush(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }

        fn poll_shutdown(
            self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            std::task::Poll::Ready(Ok(()))
        }
    }

    fn pattern(len: usize, seed: u8) -> Vec<u8> {
        (0..len).map(|i| (i as u8) ^ seed).collect()
    }

    /// Small, long and shared parts reach the wire in order and whole,
    /// however little each write takes.
    #[epics_macros_rs::epics_test]
    async fn every_part_reaches_the_wire_in_order() {
        let frames: Vec<(Vec<u8>, Vec<u8>)> = vec![
            (pattern(13, 1), pattern(1 << 20, 2)),
            (pattern(40, 3), vec![]),
            (pattern(COPY_MAX + 1, 4), vec![]),
            (pattern(COPY_MAX, 5), pattern(7, 6)),
            (vec![], vec![]),
            (pattern(1, 7), vec![]),
        ];
        let expect: Vec<u8> = frames
            .iter()
            .flat_map(|(h, b)| h.iter().chain(b).copied())
            .collect();
        for cap in [1, 5, 4096, 1 << 20, usize::MAX] {
            let mut batch = WireBatch::default();
            for (h, b) in &frames {
                batch.push(h.clone(), Bytes::from(b.clone()));
            }
            assert_eq!(batch.len(), expect.len());
            assert!(batch.wire() == expect);
            let mut w = Trickle {
                out: Vec::new(),
                cap,
                writes: 0,
            };
            batch.write_in_two(&mut w, 0, || {}).await.unwrap();
            assert!(w.out == expect, "cap {cap}");
            for at in [1, 8, 9, 5000, expect.len() - 1, expect.len()] {
                (w.out, w.writes) = (Vec::new(), 0);
                let mut told = false;
                let tell = || told = true;
                batch.write_in_two(&mut w, at, tell).await.unwrap();
                assert!(w.out == expect && told, "cap {cap}, at {at}");
            }
        }
    }

    /// A batch written to a TLS stream is on its transport whole once the write
    /// ends: the ciphertext the transport had no room for waits for no later
    /// frame.
    #[cfg(all(feature = "tls", tokio_backend))]
    #[epics_macros_rs::epics_test]
    async fn a_tls_stream_keeps_no_part_of_a_written_batch() {
        use tokio::io::AsyncReadExt;

        let (near, far) = tokio::io::duplex(1024);
        let (acceptor, connector, name) = test_tls();
        let (near, far) = tokio::join!(acceptor.accept(near), connector.connect(name, far));
        let (mut near, mut far) = (near.unwrap(), far.unwrap());

        for sizes in [vec![8 * 1024], vec![13, 8 * 1024]] {
            let mut batch = WireBatch::default();
            for (i, len) in sizes.iter().enumerate() {
                batch.push(pattern(*len, i as u8), Bytes::new());
            }
            let expect = batch.wire();
            let mut got = vec![0u8; expect.len()];
            let (wrote, read) = tokio::join!(
                batch.write_in_two(&mut near, 0, || {}),
                tokio::time::timeout(fact_budget::FACT_BUDGET, far.read_exact(&mut got))
            );
            wrote.unwrap();
            read.expect("the rest of the batch never came").unwrap();
            assert!(got == expect);
        }
    }

    /// A long shared body is written from its own allocation; short heads
    /// and short bodies share one run, so a storm of small frames is one
    /// slice.
    #[test]
    fn a_long_shared_body_is_not_copied() {
        let body = Bytes::from(pattern(1 << 20, 9));
        let mut batch = WireBatch::default();
        batch.push(pattern(13, 1), body.clone());
        batch.push(pattern(13, 2), Bytes::from(pattern(10, 4)));
        batch.push(pattern(13, 3), Bytes::new());
        assert_eq!(batch.parts.len(), 3);
        assert!(matches!(&batch.parts[1], Part::Shared(b) if b.as_ptr() == body.as_ptr()));
        assert!(matches!(&batch.parts[2], Part::Copied(r) if r.len() == 36));
    }
}
