//! A connection whose transport takes every write at once, so the writer task
//! never waits for it, beside a client that sends requests meanwhile. On the exec
//! backend the writer has another thread than the read loop.
#![cfg(tokio_backend)]

use std::net::{Ipv4Addr, SocketAddr};
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll};

use epics_base_rs::runtime::sync::mpsc;
use fact_budget::FACT_BUDGET;
use tokio::io::{AsyncRead, AsyncWrite, ReadBuf};

use super::blocking::tests::isolated_config;
use super::read_race::op_reply;
use super::search::Claims;
use super::source::{ChannelInvalidator, DynSource};
use super::tcp::{ConnInit, handle_connection_io};
use crate::codec::PvaCodec;
use crate::liveness_clock::LivenessClock;
use crate::proto::{Command, PvaHeader};
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, TypedScalarArray};
use crate::server_native::accepted::TxLimit;
use crate::server_native::peers::PeerEntry;
use crate::server_native::{SharedPV, SharedSource};

/// The events of a run, and the one the GET is sent at.
const EVENTS: u32 = 400;
const ASKED_AT: u32 = 10;

/// A value of `len` elements, each of them `n`.
fn image(n: u32, len: usize) -> PvField {
    let mut s = PvStructure::new("image_t");
    let value = PvField::ScalarArrayTyped(TypedScalarArray::UInt(vec![n; len].into()));
    s.fields.push(("value".into(), value));
    PvField::Structure(s)
}

/// The client. It reads on the server's own writes, and each event it has read
/// is followed by the next post, so the writer always finds one more.
struct Ready {
    pv: SharedPV,
    len: usize,
    events: u32,
    sid: u32,
    requests: mpsc::UnboundedSender<Vec<u8>>,
    unread: Vec<u8>,
    seen: mpsc::UnboundedSender<(Command, u32)>,
}

impl Ready {
    fn read(&mut self, command: Command, body: &[u8]) {
        let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
        if command == Command::CreateChannel {
            self.sid = u32::from_le_bytes(body[4..8].try_into().expect("a sid"));
        }
        let sid = self.sid;
        let send = |frame| self.requests.send(frame).expect("the connection reads");
        match command {
            Command::CreateChannel => {
                send(codec.build_get_init(sid, 1, &req));
                send(codec.build_monitor_init(sid, 2, &req, None));
            }
            Command::Monitor if op_reply(body).1 == 0x08 => send(codec.build_monitor_start(sid, 2)),
            Command::Get if op_reply(body).1 == 0x08 => {}
            Command::Get | Command::Monitor => {
                // An event ends in its empty overrun set, one byte.
                let end = body.len() - usize::from(command == Command::Monitor);
                let n = u32::from_le_bytes(body[end - 4..end].try_into().expect("an element"));
                if command == Command::Monitor && n < self.events {
                    self.pv.try_post(image(n + 1, self.len));
                }
                if command == Command::Monitor && n == ASKED_AT {
                    send(codec.build_get(sid, 1));
                }
                let _ = self.seen.send((command, n));
            }
            _ => {}
        }
    }
}

impl AsyncWrite for Ready {
    fn poll_write(
        mut self: Pin<&mut Self>,
        _: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<std::io::Result<usize>> {
        self.unread.extend_from_slice(buf);
        while let Some(head) = self.unread.get(..PvaHeader::SIZE) {
            let head = PvaHeader::decode(&mut std::io::Cursor::new(head)).expect("a header");
            let end = match head.flags.is_control() {
                true => PvaHeader::SIZE,
                false => PvaHeader::SIZE + head.payload_length as usize,
            };
            if self.unread.len() < end {
                break;
            }
            let rest = self.unread.split_off(end);
            let frame = std::mem::replace(&mut self.unread, rest);
            if !head.flags.is_control() {
                let command = Command::from_code(head.command).expect("a command");
                self.read(command, &frame[PvaHeader::SIZE..]);
            }
        }
        Poll::Ready(Ok(buf.len()))
    }
    fn poll_flush(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Poll::Ready(Ok(()))
    }
    fn poll_shutdown(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Poll::Ready(Ok(()))
    }
}

struct Requests(mpsc::UnboundedReceiver<Vec<u8>>);

impl AsyncRead for Requests {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<std::io::Result<()>> {
        self.0.poll_recv(cx).map(|request| {
            buf.put_slice(&request.unwrap_or_default());
            Ok(())
        })
    }
}

/// How many events of `len` elements the client reads between its GET and the
/// answer. On one thread, the GET is read only where the writer lets others run.
async fn events_ahead_of_the_answer(len: usize, events: u32) -> u32 {
    let pv = SharedPV::new();
    let fields = vec![("value".into(), FieldDesc::ScalarArray(ScalarType::UInt))];
    let desc = FieldDesc::Structure {
        struct_id: "image_t".into(),
        fields: fields.into(),
    };
    pv.open(desc, image(1, len)).expect("open");
    let shared = SharedSource::new();
    shared.add("dut", pv.clone());
    let source: DynSource = Arc::new(shared);
    let (requests, asked) = mpsc::unbounded_channel();
    let (seen, mut read) = mpsc::unbounded_channel();
    let create = PvaCodec::new().build_create_channel(1, "dut");
    requests.send(create).expect("the connection reads");
    let client = Ready {
        pv,
        len,
        events,
        sid: 0,
        requests,
        unread: Vec::new(),
        seen,
    };
    let conn = tokio::spawn(handle_connection_io(
        crate::test_reactor(),
        source.clone(),
        Box::new(Requests(asked)),
        Box::new(tokio::io::split(tokio::io::join(tokio::io::empty(), client)).1),
        SocketAddr::from((Ipv4Addr::LOCALHOST, 1)),
        isolated_config(),
        ConnInit {
            peer_entry: PeerEntry::new(false),
            x509_identity: None,
            channel_invalidator: ChannelInvalidator::new(),
            tx_limit: TxLimit::without_socket(),
            writer_reactor: crate::test_reactor(),
            liveness_clock: LivenessClock::System,
            tcp_port: 5075,
            claims: Arc::new(Claims::new(source)),
        },
    ));
    let mut told = Vec::new();
    let mut answer = None;
    while answer.is_none() || told.len() < events as usize {
        let next = tokio::time::timeout(FACT_BUDGET, read.recv()).await;
        match next.expect("the run never ended").expect("the client") {
            (Command::Get, value) => answer = Some((told.len() as u32, value)),
            (_, value) => told.push(value),
        }
    }
    conn.abort();
    assert_eq!(told, (1..=events).collect::<Vec<_>>());
    let (behind, value) = answer.expect("the GET's answer");
    assert_eq!(value, behind, "the GET's value and the events ahead of it");
    behind - ASKED_AT
}

#[tokio::test]
async fn a_request_is_read_between_writes_of_2_mib() {
    let ahead = events_ahead_of_the_answer(2 << 18, 40).await;
    assert!(ahead <= 5, "answered {ahead} events after it was sent");
}

#[tokio::test]
async fn a_request_is_read_between_writes_of_100_kb() {
    let ahead = events_ahead_of_the_answer(25_000, EVENTS).await;
    assert!(ahead <= 15, "answered {ahead} events after it was sent");
}

#[tokio::test]
async fn a_request_is_read_between_writes_of_one_element() {
    let ahead = events_ahead_of_the_answer(1, EVENTS).await;
    assert!(ahead <= 68, "answered {ahead} events after it was sent");
}
