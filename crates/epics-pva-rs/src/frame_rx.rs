//! The receive side of a PVA TCP circuit: one owner turning a byte stream
//! into [`Frame`]s, shared by the server connection, the client connection
//! and the name-server circuit.
//!
//! Reads land in a fixed staging buffer. A frame wholly inside it is copied
//! out; a frame that is not gets its own buffer at once, and the rest of its
//! payload is read straight into that buffer, which reaches its consumers as
//! that allocation. The buffer grows only with what arrived, so a large
//! payload costs at most one more copy of itself in reallocations.

use bytes::{BufMut, Bytes};
use epics_base_rs::runtime::turn;
use tokio::io::{AsyncRead, AsyncReadExt};

use crate::decode::{Frame, PeerRole, parse_header};
use crate::error::{PvaError, PvaResult};
use crate::peer_buf::{try_extend, try_reserve_exact_or_shed};
use crate::proto::PvaHeader;

/// Capacity of the staging buffer. It never grows: what stays in it between
/// reads is at most a partial header.
pub(crate) const STAGING: usize = 16 * 1024;

pub(crate) struct FrameRx {
    role: PeerRole,
    /// The largest payload accepted; `None` is pvxs's uncapped receive.
    cap: Option<usize>,
    /// Bytes read and not framed yet are `staging[start..]`.
    staging: Vec<u8>,
    start: usize,
    /// The frame being read into its own buffer, if any.
    partial: Option<(PvaHeader, Vec<u8>)>,
}

impl FrameRx {
    pub(crate) fn new(role: PeerRole, cap: Option<usize>) -> Self {
        Self {
            role,
            cap,
            staging: Vec::with_capacity(STAGING),
            start: 0,
            partial: None,
        }
    }

    /// The next whole frame received, or `None` when more bytes are needed.
    /// `Err` is a protocol fault: the circuit must close.
    pub(crate) fn next_frame(&mut self) -> PvaResult<Option<Frame>> {
        if !self.may_frame() {
            return Ok(None);
        }
        // Not refused, for `None` is that a read is needed: that read is.
        turn::take();
        if let Some((header, payload)) = self.partial.take() {
            return Ok(Some(Frame {
                header,
                payload: Bytes::from(payload),
            }));
        }
        let buffered = &self.staging[self.start..];
        let Some(header) = parse_header(buffered, self.role)? else {
            return Ok(None);
        };
        if header.flags.is_control() {
            // No body; payload_length carries the data word.
            self.start += PvaHeader::SIZE;
            return Ok(Some(Frame {
                header,
                payload: Bytes::new(),
            }));
        }
        let len = header.payload_length as usize;
        if let Some(cap) = self.cap {
            if len > cap {
                return Err(PvaError::Protocol(format!(
                    "inbound payload {len} exceeds max_message_size {cap}"
                )));
            }
        }
        let body = &buffered[PvaHeader::SIZE..];
        if body.len() >= len {
            let payload = Bytes::copy_from_slice(&body[..len]);
            self.start += PvaHeader::SIZE + len;
            return Ok(Some(Frame { header, payload }));
        }
        let mut payload = Vec::new();
        try_reserve_exact_or_shed(&mut payload, step(len, body.len()), WHAT)?;
        try_extend(&mut payload, body, WHAT)?;
        self.start = self.staging.len();
        self.partial = Some((header, payload));
        Ok(None)
    }

    /// One read from `reader` into where the next bytes belong: the bytes
    /// read, or `None` once the peer closed. While the bytes received may
    /// still hold a frame it reads nothing and returns `Some(0)` at once, so
    /// no read waits on the peer for a frame [`Self::next_frame`] can return
    /// now, and every read it makes has room. Cancel-safe: a read that does
    /// not complete consumes nothing.
    pub(crate) async fn read_from<R>(&mut self, reader: &mut R) -> PvaResult<Option<usize>>
    where
        R: AsyncRead + Unpin + ?Sized,
    {
        if self.may_frame() {
            return Ok(Some(0));
        }
        self.read_ahead(reader).await
    }

    /// [`Self::read_from`] for a caller that takes no frames for now and has
    /// to see the peer close: it reads past the frames in hand, and waits for
    /// good once they fill the staging buffer.
    pub(crate) async fn read_ahead<R>(&mut self, reader: &mut R) -> PvaResult<Option<usize>>
    where
        R: AsyncRead + Unpin + ?Sized,
    {
        let unfinished = self
            .partial
            .as_mut()
            .filter(|(header, payload)| payload.len() < header.payload_length as usize);
        let n = if let Some((header, payload)) = unfinished {
            let len = header.payload_length as usize;
            if payload.len() == payload.capacity() {
                let more = step(len, payload.len()) - payload.len();
                try_reserve_exact_or_shed(payload, more, WHAT)?;
            }
            let room = payload.capacity().min(len) - payload.len();
            reader.read_buf(&mut payload.limit(room)).await?
        } else {
            self.staging.drain(..self.start);
            self.start = 0;
            let room = STAGING - self.staging.len();
            if room == 0 {
                return std::future::pending().await;
            }
            reader
                .read_buf(&mut (&mut self.staging).limit(room))
                .await?
        };
        Ok((n > 0).then_some(n))
    }

    /// Whether [`Self::next_frame`] has something to act on: a whole payload,
    /// or a whole header.
    fn may_frame(&self) -> bool {
        match &self.partial {
            Some((header, payload)) => payload.len() >= header.payload_length as usize,
            None => self.staging.len() - self.start >= PvaHeader::SIZE,
        }
    }

    /// Bytes received and not yet returned as a frame.
    #[cfg(test)]
    pub(crate) fn buffered(&self) -> usize {
        self.staging.len() - self.start + self.partial.as_ref().map_or(0, |(_, p)| p.len())
    }
}

const WHAT: &str = "the connection receive buffer";

/// The capacity a `len`-byte payload's buffer may have once `have` bytes of
/// it arrived: always more than `have`, never more than `len`, and never past
/// twice what arrived, so a peer's announced length alone reserves nothing.
fn step(len: usize, have: usize) -> usize {
    len.min(have.saturating_mul(2).max(STAGING))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{ByteOrder, Command, ControlCommand};

    fn app_frame(cmd: u8, payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        PvaHeader::application(true, ByteOrder::Little, cmd, payload.len() as u32)
            .write_into(&mut out);
        out.extend_from_slice(payload);
        out
    }

    fn control_frame(cmd: u8, data: u32) -> Vec<u8> {
        let mut out = Vec::new();
        PvaHeader::control(true, ByteOrder::Little, cmd, data).write_into(&mut out);
        out
    }

    /// Hands out `wire` in pieces of the sizes `cuts` lists, cycling.
    struct Pieces {
        wire: Vec<u8>,
        at: usize,
        cuts: Vec<usize>,
        next: usize,
    }

    impl AsyncRead for Pieces {
        fn poll_read(
            mut self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &mut tokio::io::ReadBuf<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            let cut = self.cuts[self.next % self.cuts.len()];
            self.next += 1;
            let n = cut.min(buf.remaining()).min(self.wire.len() - self.at);
            let at = self.at;
            buf.put_slice(&self.wire[at..at + n]);
            self.at += n;
            std::task::Poll::Ready(Ok(()))
        }
    }

    async fn frames_of(wire: Vec<u8>, cuts: Vec<usize>) -> (Vec<Frame>, usize) {
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut reader = Pieces {
            wire,
            at: 0,
            cuts,
            next: 0,
        };
        let (mut out, mut reads) = (Vec::new(), 0);
        loop {
            while let Some(f) = rx.next_frame().unwrap() {
                out.push(f);
            }
            reads += 1;
            if rx.read_from(&mut reader).await.unwrap().is_none() {
                assert_eq!(rx.buffered(), 0, "a frame was left half-read");
                return (out, reads);
            }
        }
    }

    fn pattern(len: usize, seed: u8) -> Vec<u8> {
        (0..len)
            .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
            .collect()
    }

    /// Hands out each chunk in one read, then never completes another.
    struct ThenSilent(std::collections::VecDeque<Vec<u8>>);

    impl AsyncRead for ThenSilent {
        fn poll_read(
            mut self: std::pin::Pin<&mut Self>,
            _cx: &mut std::task::Context<'_>,
            buf: &mut tokio::io::ReadBuf<'_>,
        ) -> std::task::Poll<std::io::Result<()>> {
            match self.0.pop_front() {
                Some(chunk) => {
                    buf.put_slice(&chunk);
                    std::task::Poll::Ready(Ok(()))
                }
                None => std::task::Poll::Pending,
            }
        }
    }

    /// The read's outcome if it completes at once, `None` if it waits.
    fn read_now(rx: &mut FrameRx, reader: &mut ThenSilent) -> Option<Option<usize>> {
        use futures_util::FutureExt;
        rx.read_from(reader).now_or_never().map(Result::unwrap)
    }

    /// A read while the bytes received may still hold a frame reads nothing
    /// and completes at once: it neither waits on a silent peer with a frame
    /// in hand nor reads a staging buffer full of frames as the peer closing.
    /// One case per boundary of what may frame.
    #[test]
    fn a_read_with_a_frame_in_hand_reads_nothing() {
        let head = app_frame(Command::Echo.code(), b"a");
        let fill = pattern(STAGING - head.len() - PvaHeader::SIZE, 5);
        let wire = [head, app_frame(Command::Echo.code(), &fill)].concat();
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut reader = ThenSilent([wire].into());
        assert_eq!(read_now(&mut rx, &mut reader), Some(Some(STAGING)));
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(0)),
            "a staging buffer full of frames"
        );
        assert!(rx.next_frame().unwrap().is_some());
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(0)),
            "a frame in hand"
        );
        assert!(rx.next_frame().unwrap().is_some());
        assert_eq!(read_now(&mut rx, &mut reader), None, "nothing in hand");

        // A whole header frames, its body short; a partial one does not.
        let short = app_frame(Command::Get.code(), &[1, 2]);
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut reader = ThenSilent(
            [
                short[..PvaHeader::SIZE - 1].to_vec(),
                short[PvaHeader::SIZE - 1..PvaHeader::SIZE].to_vec(),
            ]
            .into(),
        );
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(PvaHeader::SIZE - 1))
        );
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(1)),
            "a partial header"
        );
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(0)),
            "a whole header"
        );

        // A payload read in place, whole and not yet taken.
        let big = app_frame(Command::Get.code(), &pattern(STAGING + 100, 6));
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut reader = ThenSilent([big[..STAGING].to_vec(), big[STAGING..].to_vec()].into());
        assert_eq!(read_now(&mut rx, &mut reader), Some(Some(STAGING)));
        assert!(rx.next_frame().unwrap().is_none());
        assert_eq!(read_now(&mut rx, &mut reader), Some(Some(108)));
        assert_eq!(
            read_now(&mut rx, &mut reader),
            Some(Some(0)),
            "a whole payload read in place"
        );
        assert!(rx.next_frame().unwrap().is_some());
        assert_eq!(read_now(&mut rx, &mut reader), None, "nothing in hand");
    }

    const ONE_READ: usize = STAGING / PvaHeader::SIZE;

    /// Takes small frames without end, as many as a read holds at a time.
    async fn flooded(taken: std::sync::Arc<std::sync::atomic::AtomicUsize>) {
        use std::sync::atomic::Ordering;

        struct Flood(Vec<u8>);
        impl AsyncRead for Flood {
            fn poll_read(
                self: std::pin::Pin<&mut Self>,
                cx: &mut std::task::Context<'_>,
                buf: &mut tokio::io::ReadBuf<'_>,
            ) -> std::task::Poll<std::io::Result<()>> {
                turn::poll(cx, |_| {
                    while buf.remaining() >= self.0.len() {
                        buf.put_slice(&self.0);
                    }
                    std::task::Poll::Ready(Ok(()))
                })
            }
        }

        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut reader = Flood(control_frame(ControlCommand::EchoRequest.code(), 0));
        while taken.load(Ordering::Relaxed) < 3 * ONE_READ {
            while rx.next_frame().unwrap().is_some() {
                taken.fetch_add(1, Ordering::Relaxed);
            }
            rx.read_from(&mut reader).await.unwrap().expect("open");
        }
    }

    /// One read may hold thousands of small frames: they count against the
    /// turn, so the reader gives way before its next read, and never while a
    /// frame is in hand.
    #[test]
    fn a_flood_of_small_frames_does_not_keep_the_worker() {
        use epics_base_rs::runtime::background::{CallbackPool, CallbackPriority, spawn_future};
        use epics_base_rs::runtime::task::block_on_sync;
        use std::sync::atomic::{AtomicUsize, Ordering};

        const BAND: CallbackPriority = CallbackPriority::Medium;
        let pool = CallbackPool::with_config(16, 1);
        let (queued, both_queued) = std::sync::mpsc::channel::<()>();
        pool.request(BAND, Box::new(move || both_queued.recv().expect("queued")))
            .expect("request");
        let taken = std::sync::Arc::new(AtomicUsize::new(0));
        let connection = spawn_future(&pool.handle(), BAND, flooded(taken.clone()));
        let next = spawn_future(&pool.handle(), BAND, async move {
            taken.load(Ordering::Relaxed)
        });
        queued.send(()).expect("the worker waits");
        assert_eq!(block_on_sync(next).unwrap().expect("next"), ONE_READ);
        block_on_sync(connection).unwrap().expect("connection");
    }

    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_flood_of_small_frames_does_not_keep_a_worker_of_tokio() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        let taken = std::sync::Arc::new(AtomicUsize::new(0));
        let connection = tokio::spawn(flooded(taken.clone()));
        let next = tokio::spawn(async move { taken.load(Ordering::Relaxed) });
        assert_eq!(next.await.unwrap(), ONE_READ);
        connection.await.unwrap();
    }

    /// Reading ahead sees the peer close whatever frame is in hand, waits
    /// once the staging buffer is full, and changes no frame.
    #[test]
    fn reading_ahead_sees_the_close_and_keeps_the_frames() {
        use futures_util::FutureExt;
        fn ahead(rx: &mut FrameRx, reader: &mut Pieces) -> Option<Option<usize>> {
            rx.read_ahead(reader).now_or_never().map(Result::unwrap)
        }
        let small = app_frame(Command::Echo.code(), b"a");
        let big = app_frame(Command::Get.code(), &pattern(STAGING, 7));
        let tail = app_frame(Command::Echo.code(), b"tail");
        for (wire, cuts, framed) in [
            // A frame in hand, whole or not.
            (vec![&small, &tail], vec![small.len()], 1),
            (vec![&small, &tail], vec![small.len() + 1, usize::MAX], 1),
            // A payload read in place: owed, then whole and not yet taken.
            (vec![&big, &tail], vec![100, usize::MAX], 0),
        ] {
            let count = wire.len();
            let mut reader = Pieces {
                wire: wire.into_iter().flatten().copied().collect(),
                at: 0,
                cuts,
                next: 0,
            };
            let mut rx = FrameRx::new(PeerRole::Client, None);
            assert!(ahead(&mut rx, &mut reader).unwrap().is_some());
            let mut frames = Vec::new();
            for _ in 0..framed {
                frames.push(rx.next_frame().unwrap().expect("in hand"));
            }
            if framed == 0 {
                assert!(rx.next_frame().unwrap().is_none());
            }
            while ahead(&mut rx, &mut reader).expect("room").is_some() {}
            while let Some(frame) = rx.next_frame().unwrap() {
                frames.push(frame);
            }
            assert_eq!(frames.len(), count);
            assert_eq!(frames[count - 1].payload, b"tail"[..]);
            assert_eq!(rx.buffered(), 0);
        }

        let mut reader = Pieces {
            wire: small.repeat(STAGING),
            at: 0,
            cuts: vec![usize::MAX],
            next: 0,
        };
        let mut rx = FrameRx::new(PeerRole::Client, None);
        assert_eq!(ahead(&mut rx, &mut reader), Some(Some(STAGING)));
        assert_eq!(ahead(&mut rx, &mut reader), None, "a full buffer");
        assert_eq!(reader.at, STAGING);
    }

    /// A 1 MiB MONITOR and GET reply between small frames arrive byte-exact
    /// however the stream is cut, and the small frames keep their framing.
    #[epics_macros_rs::epics_test]
    async fn large_and_small_frames_survive_every_split() {
        let big_mon = pattern(1 << 20, 1);
        let big_get = pattern((1 << 20) + 13, 2);
        let mut wire = Vec::new();
        wire.extend(control_frame(ControlCommand::SetByteOrder.code(), 0));
        wire.extend(app_frame(Command::Echo.code(), b"a"));
        wire.extend(app_frame(Command::Monitor.code(), &big_mon));
        wire.extend(app_frame(Command::Echo.code(), &[]));
        wire.extend(app_frame(Command::Get.code(), &big_get));
        wire.extend(app_frame(Command::Echo.code(), b"tail"));
        let expect: Vec<(u8, Vec<u8>)> = vec![
            (ControlCommand::SetByteOrder.code(), vec![]),
            (Command::Echo.code(), b"a".to_vec()),
            (Command::Monitor.code(), big_mon.clone()),
            (Command::Echo.code(), vec![]),
            (Command::Get.code(), big_get.clone()),
            (Command::Echo.code(), b"tail".to_vec()),
        ];
        for cuts in [
            vec![usize::MAX],
            vec![1],
            vec![3, 7, 4096, 5],
            vec![8],
            vec![9, 65_536],
            vec![STAGING - 1, 1, STAGING + 3],
        ] {
            let (frames, _) = frames_of(wire.clone(), cuts.clone()).await;
            let got: Vec<(u8, Vec<u8>)> = frames
                .iter()
                .map(|f| (f.header.command, f.payload.to_vec()))
                .collect();
            assert_eq!(got.len(), expect.len(), "cuts {cuts:?}");
            for (i, (g, e)) in got.iter().zip(&expect).enumerate() {
                assert!(g == e, "frame {i} differs under cuts {cuts:?}");
            }
        }
    }

    /// A payload read in place takes reads logarithmic in its size, not one
    /// per staging buffer.
    #[epics_macros_rs::epics_test]
    async fn a_large_payload_is_read_in_place() {
        let big = pattern(1 << 20, 3);
        let (frames, reads) =
            frames_of(app_frame(Command::Monitor.code(), &big), vec![1 << 20]).await;
        assert_eq!(frames.len(), 1);
        assert!(frames[0].payload == big[..]);
        let doublings = (big.len() / STAGING).ilog2() as usize;
        assert!(reads <= doublings + 3, "{reads} reads for one 1 MiB frame");
    }

    /// One case per boundary of the reservation rule.
    #[test]
    fn a_payload_buffer_grows_to_twice_what_arrived() {
        // Whole once half of it arrived, and not before.
        assert_eq!(step(100_000, 50_000), 100_000);
        assert_eq!(step(100_001, 50_000), 100_000);
        // However small the fraction still owed.
        assert_eq!(step(128 * 100_000, 100_000), 200_000);
        // Never past the payload, never under staging.
        assert_eq!(step(100, 0), 100);
        assert_eq!(step(u32::MAX as usize, 0), STAGING);
        assert_eq!(step(u32::MAX as usize, STAGING / 4), STAGING);
    }

    /// A peer announcing a payload far larger than it sends holds a buffer
    /// of at most twice what it sent.
    #[epics_macros_rs::epics_test]
    async fn a_body_short_of_its_length_holds_twice_what_arrived() {
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut wire = Vec::new();
        PvaHeader::application(true, ByteOrder::Little, Command::Get.code(), 4 << 20)
            .write_into(&mut wire);
        wire.extend(pattern(64 << 10, 4));
        let mut reader = std::io::Cursor::new(wire);
        while rx.read_from(&mut reader).await.unwrap().is_some() {
            assert!(rx.next_frame().unwrap().is_none());
        }
        let (_, payload) = rx.partial.as_ref().expect("frame in progress");
        assert_eq!(payload.len(), 64 << 10);
        assert!(
            payload.capacity() <= 2 * payload.len(),
            "{} bytes held for {} received",
            payload.capacity(),
            payload.len()
        );
    }

    /// An announced length reserves memory only in step with what arrives.
    #[epics_macros_rs::epics_test]
    async fn an_announced_length_alone_reserves_little() {
        let mut rx = FrameRx::new(PeerRole::Client, None);
        let mut wire = Vec::new();
        PvaHeader::application(true, ByteOrder::Little, Command::Get.code(), u32::MAX)
            .write_into(&mut wire);
        wire.push(0);
        let mut reader = std::io::Cursor::new(wire);
        assert_eq!(
            rx.read_from(&mut reader).await.unwrap(),
            Some(PvaHeader::SIZE + 1)
        );
        assert!(rx.next_frame().unwrap().is_none());
        let (_, payload) = rx.partial.as_ref().expect("frame in progress");
        assert!(payload.capacity() <= STAGING * 2, "{}", payload.capacity());
    }

    #[epics_macros_rs::epics_test]
    async fn an_over_cap_header_is_refused_before_its_body() {
        let mut rx = FrameRx::new(PeerRole::Client, Some(16));
        let mut reader = std::io::Cursor::new(app_frame(Command::Get.code(), &[0u8; 17]));
        rx.read_from(&mut reader).await.unwrap();
        let err = rx.next_frame().unwrap_err();
        assert!(
            err.to_string().contains("exceeds max_message_size"),
            "{err}"
        );
        assert!(rx.partial.is_none());
    }

    #[epics_macros_rs::epics_test]
    async fn a_frame_in_the_wrong_direction_is_refused() {
        let mut rx = FrameRx::new(PeerRole::Server, None);
        let mut reader = std::io::Cursor::new(app_frame(Command::Echo.code(), b"x"));
        rx.read_from(&mut reader).await.unwrap();
        assert!(rx.next_frame().is_err());
    }
}
