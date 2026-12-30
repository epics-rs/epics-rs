//! A pvxs client sends a PUT or RPC again on its next channel when the channel
//! closes ahead of the reply, so a source that ends a channel with
//! `ChannelControl::close_when_answered` has each run once: what runs is
//! answered before the DESTROY_CHANNEL, and what comes after the call is
//! neither run nor answered.
#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::access_security::{AccessChecked, AccessGate};
use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{Command, WriteExt};
use epics_pva_rs::pv_request::build_pv_request;
use epics_pva_rs::pvdata::encode::{encode_pv_field, encode_type_desc};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{MonitorOpen, RightsChanges, SubscriptionSeed};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorOptions, MonitorOutbox, MonitorRing,
    MonitorStream, MonitorUpdate, OpError, PvaServer,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::oneshot;

use crate::interop_helpers_raw_client::{INIT, ORDER, RawClient, message, op_message};

/// The channel whose reads wait for the test; a PUT reads the value it merges
/// into.
const READS: &str = "READS";
const GET: u32 = 1;
const PUT: u32 = 2;
const RPC: u32 = 3;
const MONITOR: u32 = 4;
/// A second PUT, idle when the channel is ended.
const IDLE: u32 = 5;
const LATE: u32 = 6;

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn value() -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
    PvField::Structure(s)
}

type Answer = Result<(), OpError>;

/// An operation the source runs, until the test sends its answer.
struct Running {
    what: &'static str,
    answer: oneshot::Sender<Answer>,
}

enum Producer {
    Ring(MonitorOutbox<MonitorUpdate>),
    Channel(mpsc::Sender<MonitorUpdate>),
}

/// Runs every PUT and RPC, and a GET of [`READS`], until the test answers it.
struct Held {
    gate: AccessGate,
    running: mpsc::UnboundedSender<Running>,
    controls: Mutex<HashMap<Vec<u8>, ChannelControl>>,
    producers: Mutex<Vec<Producer>>,
    reads: AtomicUsize,
    /// End a channel at its next operation.
    ends: AtomicBool,
    closed: mpsc::UnboundedSender<()>,
}

impl Held {
    async fn run(&self, what: &'static str) -> Answer {
        let (answer, answered) = oneshot::channel();
        self.running.send(Running { what, answer }).expect("a test");
        answered.await.expect("the test's answer")
    }

    fn control(&self, pv: &str) -> ChannelControl {
        self.controls.lock().unwrap()[pv.as_bytes()].clone()
    }

    async fn post(&self) {
        let producers = std::mem::take(&mut *self.producers.lock().unwrap());
        for producer in producers {
            match producer {
                Producer::Ring(outbox) => {
                    outbox.post(value().into(), false);
                }
                Producer::Channel(tx) => {
                    let _ = tx.send(value().into()).await;
                }
            }
        }
    }
}

impl ChannelSource for Held {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.reads.fetch_add(1, Ordering::SeqCst);
        if name == READS.as_bytes() {
            self.run("GET").await.ok()?;
        }
        Some(value())
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Answer {
        self.run("PUT").await
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn rpc(&self, _: &[u8], _: FieldDesc, _: PvField) -> Result<RpcReply, OpError> {
        let answer = self.run("RPC").await;
        answer.map(|()| RpcReply::from((desc(), value())))
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let (producer, updates) = if checked.pv_name() == "RING" {
            let (outbox, ring) = MonitorRing::bounded(4);
            (Producer::Ring(outbox), MonitorStream::Ring(ring))
        } else {
            let (tx, rx) = mpsc::channel(4);
            (Producer::Channel(tx), MonitorStream::Channel(rx))
        };
        self.producers.lock().unwrap().push(producer);
        Ok(Some(SubscriptionSeed {
            initial: Some(value().into()),
            updates,
            on_start: None,
            rights: RightsChanges::InStream { stale_check: false },
            judge: None,
        }))
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        let mut controls = self.controls.lock().unwrap();
        controls.insert(name.to_vec(), channel.clone());
    }
    fn notify_channel_operation(&self, _: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        if self.ends.load(Ordering::SeqCst) {
            channel.close_when_answered();
        }
    }
    fn notify_channel_close(&self, _: &[u8], _: &ChannelContext, _: &ChannelControl) {
        let _ = self.closed.send(());
    }
}

/// One frame of the channel, as its client reads it.
#[derive(Debug, PartialEq, Eq)]
enum Seen {
    Reply { ioid: u32, ok: bool },
    Destroyed,
}

struct Case {
    source: Arc<Held>,
    running: mpsc::UnboundedReceiver<Running>,
    closed: mpsc::UnboundedReceiver<()>,
    _server: PvaServer,
    client: RawClient,
    codec: PvaCodec,
    sid: u32,
    pv: &'static str,
}

impl Case {
    async fn open(pv: &'static str) -> Self {
        let (running_tx, running) = mpsc::unbounded_channel();
        let (closed_tx, closed) = mpsc::unbounded_channel();
        let source = Arc::new(Held {
            gate: AccessGate::open(),
            running: running_tx,
            controls: Mutex::default(),
            producers: Mutex::default(),
            reads: AtomicUsize::new(0),
            ends: AtomicBool::new(false),
            closed: closed_tx,
        });
        let server = PvaServer::isolated(source.clone()).expect("server");
        let mut client = RawClient::connect(server.tcp_addr()).await;
        let sid = client.create_channel(1, pv).await;
        Self {
            source,
            running,
            closed,
            _server: server,
            client,
            codec: PvaCodec::new(),
            sid,
            pv,
        }
    }

    fn control(&self) -> ChannelControl {
        self.source.control(self.pv)
    }

    async fn init(&mut self, cmd: Command, ioid: u32) {
        let frame = op_message(cmd, self.sid, ioid, INIT, &build_pv_request(false));
        self.client.write(&frame).await;
        assert!(self.client.next_reply(cmd).await.status.is_success());
    }

    fn exec(&self, ioid: u32) -> Vec<u8> {
        match ioid {
            GET => self.codec.build_get(self.sid, ioid),
            RPC => {
                let mut body = Vec::new();
                encode_type_desc(&desc(), ORDER, &mut body);
                encode_pv_field(&value(), &desc(), ORDER, &mut body).unwrap();
                op_message(Command::Rpc, self.sid, ioid, 0, &body)
            }
            _ => {
                let mut body = vec![0x01, 0x02];
                body.extend_from_slice(&2.0f64.to_le_bytes());
                self.codec.build_put(self.sid, ioid, &body)
            }
        }
    }

    /// Open `ioid` and have the source run it.
    async fn start(&mut self, ioid: u32) -> Running {
        let (cmd, what) = match ioid {
            GET => (Command::Get, "GET"),
            RPC => (Command::Rpc, "RPC"),
            _ => (Command::Put, "PUT"),
        };
        self.init(cmd, ioid).await;
        let exec = self.exec(ioid);
        self.client.write(&exec).await;
        let running = tokio::time::timeout(FACT_BUDGET, self.running.recv()).await;
        let running = running.expect("the source runs it").expect("a source");
        assert_eq!(running.what, what);
        running
    }

    async fn start_monitor(&mut self) {
        self.init(Command::Monitor, MONITOR).await;
        let start = self.codec.build_monitor_start(self.sid, MONITOR);
        self.client.write(&start).await;
        assert_eq!(self.client.next(Command::Monitor).await[4], 0, "an update");
    }

    /// The channel's frames up to the reply of an ECHO sent now.
    async fn seen_now(&mut self) -> Vec<Seen> {
        self.client.write(&message(Command::Echo, &[])).await;
        let mut seen = Vec::new();
        while let Some(frame) = self.next().await {
            seen.push(frame);
        }
        seen
    }

    async fn next(&mut self) -> Option<Seen> {
        let frame = self.client.poll(FACT_BUDGET).await.expect("a live circuit");
        let (cmd, p) = frame.expect("a frame");
        if cmd == Command::Echo.code() {
            return None;
        }
        if cmd == Command::DestroyChannel.code() {
            return Some(Seen::Destroyed);
        }
        let ioid = u32::from_le_bytes(p[..4].try_into().unwrap());
        let ok = p[5] == 0xFF || p[5] == 0;
        Some(Seen::Reply { ioid, ok })
    }
}

fn reply(ioid: u32, ok: bool) -> Seen {
    Seen::Reply { ioid, ok }
}

#[epics_macros_rs::epics_test]
async fn a_put_or_rpc_running_is_answered_and_then_the_channel_closes() {
    for ioid in [PUT, RPC] {
        for ok in [true, false] {
            let mut case = Case::open("CHANNEL").await;
            case.init(Command::Put, IDLE).await;
            let running = case.start(ioid).await;
            case.control().close_when_answered();
            case.control().close_when_answered();
            let mut late = case.exec(IDLE);
            late.extend(op_message(
                Command::Put,
                case.sid,
                LATE,
                INIT,
                &build_pv_request(false),
            ));
            case.client.write(&late).await;
            assert_eq!(case.seen_now().await, [], "the reply is not due yet");
            let answer = if ok {
                Ok(())
            } else {
                Err(OpError::failed("no"))
            };
            running.answer.send(answer).expect("it still runs");
            assert_eq!(case.next().await, Some(reply(ioid, ok)));
            assert_eq!(case.next().await, Some(Seen::Destroyed));
            assert_eq!(case.seen_now().await, []);
            assert!(case.running.try_recv().is_err(), "it ran once");
        }
    }
}

#[epics_macros_rs::epics_test]
async fn the_last_of_several_answers_closes_the_channel() {
    let mut case = Case::open("CHANNEL").await;
    let put = case.start(PUT).await;
    let rpc = case.start(RPC).await;
    case.control().close_when_answered();
    rpc.answer.send(Ok(())).expect("it still runs");
    assert_eq!(case.next().await, Some(reply(RPC, true)));
    assert_eq!(case.seen_now().await, []);
    put.answer.send(Ok(())).expect("it still runs");
    assert_eq!(case.next().await, Some(reply(PUT, true)));
    assert_eq!(case.next().await, Some(Seen::Destroyed));
}

#[epics_macros_rs::epics_test]
async fn a_channel_with_no_put_or_rpc_running_closes_at_once() {
    let mut idle = Case::open("CHANNEL").await;
    idle.init(Command::Put, IDLE).await;
    idle.control().close_when_answered();
    assert_eq!(idle.next().await, Some(Seen::Destroyed));

    let mut reads = Case::open(READS).await;
    let _get = reads.start(GET).await;
    reads.control().close_when_answered();
    assert_eq!(reads.next().await, Some(Seen::Destroyed));

    let mut watches = Case::open("CHANNEL").await;
    watches.start_monitor().await;
    watches.control().close_when_answered();
    assert_eq!(watches.next().await, Some(Seen::Destroyed));
}

#[epics_macros_rs::epics_test]
async fn a_monitor_ends_at_the_call_without_a_finish() {
    for pv in ["RING", "CHANNEL"] {
        let mut case = Case::open(pv).await;
        case.start_monitor().await;
        let put = case.start(PUT).await;
        case.control().close_when_answered();
        assert_eq!(case.seen_now().await, [], "{pv}");
        case.source.post().await;
        assert_eq!(case.seen_now().await, [], "{pv}: a post, then its end");
        put.answer.send(Ok(())).expect("it still runs");
        assert_eq!(case.next().await, Some(reply(PUT, true)), "{pv}");
        assert_eq!(case.next().await, Some(Seen::Destroyed), "{pv}");
    }
}

#[epics_macros_rs::epics_test]
async fn close_ends_a_channel_that_waits_for_its_answers() {
    let mut case = Case::open("CHANNEL").await;
    let _put = case.start(PUT).await;
    case.control().close_when_answered();
    assert_eq!(case.seen_now().await, []);
    case.control().close();
    assert_eq!(case.next().await, Some(Seen::Destroyed));
    case.control().close_when_answered();
    assert_eq!(case.seen_now().await, []);
}

#[epics_macros_rs::epics_test]
async fn a_client_that_gives_up_its_put_lets_the_channel_close() {
    let cancel = |sid: u32, cmd: Command| {
        let mut p = Vec::new();
        p.put_u32(sid, ORDER);
        p.put_u32(PUT, ORDER);
        message(cmd, &p)
    };
    for cmd in [Command::DestroyRequest, Command::CancelRequest] {
        let mut case = Case::open("CHANNEL").await;
        let _put = case.start(PUT).await;
        case.control().close_when_answered();
        assert_eq!(case.seen_now().await, []);
        case.client.write(&cancel(case.sid, cmd)).await;
        assert_eq!(case.next().await, Some(Seen::Destroyed), "{cmd:?}");
        assert_eq!(case.seen_now().await, [], "{cmd:?}");
    }

    let mut case = Case::open("CHANNEL").await;
    let _put = case.start(PUT).await;
    case.control().close_when_answered();
    let destroy = case.codec.build_destroy_channel(case.sid, 1);
    case.client.write(&destroy).await;
    assert_eq!(case.seen_now().await, [Seen::Destroyed]);
}

#[epics_macros_rs::epics_test]
async fn a_lost_connection_ends_a_channel_that_waits_for_its_answers() {
    let mut case = Case::open("CHANNEL").await;
    let mut put = case.start(PUT).await;
    case.control().close_when_answered();
    assert_eq!(case.seen_now().await, []);
    drop(case.client);
    tokio::time::timeout(FACT_BUDGET, async {
        put.answer.closed().await;
        case.closed.recv().await.expect("a source");
    })
    .await
    .expect("the channel ends with its connection");
}

/// A PUT the server reads after the call, which the source has not seen yet.
#[epics_macros_rs::epics_test]
async fn an_operation_the_server_reads_after_a_close_does_not_run() {
    for close in [ChannelControl::close, ChannelControl::close_when_answered] {
        let mut case = Case::open("CHANNEL").await;
        case.init(Command::Put, IDLE).await;
        close(&case.control());
        let exec = case.exec(IDLE);
        case.client.write(&exec).await;
        assert_eq!(case.seen_now().await, [Seen::Destroyed]);
        assert!(case.running.try_recv().is_err());
    }
}

#[epics_macros_rs::epics_test]
async fn an_operation_its_source_ends_the_channel_at_does_not_run() {
    const READBACK: u8 = 0x40;
    for (cmd, subcmd) in [
        (Command::Get, 0),
        (Command::Put, 0),
        (Command::Put, READBACK),
        (Command::Rpc, 0),
        (Command::Rpc, INIT),
        (Command::Put, INIT),
        (Command::Monitor, INIT),
    ] {
        let mut case = Case::open("CHANNEL").await;
        let running = case.start(PUT).await;
        let ioid = match cmd {
            Command::Get => GET,
            Command::Rpc => RPC,
            _ => IDLE,
        };
        let frame = match subcmd {
            INIT => op_message(cmd, case.sid, ioid, INIT, &build_pv_request(false)),
            _ => {
                case.init(cmd, ioid).await;
                match subcmd {
                    0 => case.exec(ioid),
                    _ => op_message(cmd, case.sid, ioid, subcmd, &[]),
                }
            }
        };
        let reads = case.source.reads.load(Ordering::SeqCst);
        case.source.ends.store(true, Ordering::SeqCst);
        case.client.write(&frame).await;
        assert_eq!(case.seen_now().await, [], "{cmd:?} {subcmd:#x}");
        running.answer.send(Ok(())).expect("it still runs");
        assert_eq!(case.next().await, Some(reply(PUT, true)));
        assert_eq!(case.next().await, Some(Seen::Destroyed));
        assert_eq!(case.seen_now().await, [], "{cmd:?} {subcmd:#x}");
        assert!(case.running.try_recv().is_err(), "{cmd:?} {subcmd:#x}");
        assert_eq!(case.source.reads.load(Ordering::SeqCst), reads);
        assert!(case.source.producers.lock().unwrap().is_empty());
    }
}
