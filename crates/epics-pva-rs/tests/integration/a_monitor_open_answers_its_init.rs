//! A MONITOR op's subscription is opened before its INIT is answered, and
//! the INIT reply carries how the open went, as pvxs's `onSubscribe`
//! answers with `connect()` or `error()`: a refusal is the INIT reply and
//! nothing follows it, an open that waits holds up no other channel and is
//! answered when it finishes, a source that opens nothing is refused with
//! pvxs's implied error (`servermon.cpp:393-395`), a DESTROY of the pending op
//! drops its open, and so does a close of its channel by the source.
#![cfg(tokio_backend)]

use std::io::{Cursor, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;
use std::sync::mpsc as std_mpsc;
use std::time::Duration;

use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::WriteExt;
use epics_pva_rs::proto::{ByteOrder, Command, PvaHeader, ReadExt, Status, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, MonitorOpen, MonitorOptions, MonitorUpdate, OpError,
    RightsChanges, SubscriptionSeed,
};
use epics_pva_rs::server_native::{ChannelControl, ChannelSource, MonitorStream, PvaServer};
use fact_budget::{FACT_BUDGET, barrier};

const ORDER: ByteOrder = ByteOrder::Little;
/// Refuses every monitor.
const REFUSED: &str = "MON:REFUSED";
/// Opens a monitor when the test opens the gate.
const GATED: &str = "MON:GATED";
/// Its open never finishes.
const STALL: &str = "MON:STALL";
/// Opens no subscription.
const NONE: &str = "MON:NONE";
/// Its source closes the channel, then opens a monitor.
const CLOSED: &str = "MON:CLOSED";
/// As [`CLOSED`], after the test opens the gate.
const CLOSED_LATE: &str = "MON:CLOSED:LATE";
/// Serves GET.
const OTHER: &str = "MON:OTHER";
const MON_IOID: u32 = 0x10;
const GET_IOID: u32 = 0x20;

#[derive(Debug, PartialEq)]
enum Event {
    Opened(&'static str),
    OpenDropped(&'static str),
}

fn refusal() -> Status {
    Status::error("monitor refused")
}

fn nt() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn value(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    PvField::Structure(s)
}

struct OnDrop(std_mpsc::Sender<Event>, &'static str);

impl Drop for OnDrop {
    fn drop(&mut self) {
        let _ = self.0.send(Event::OpenDropped(self.1));
    }
}

struct Source {
    events: std_mpsc::Sender<Event>,
    gate: Arc<tokio::sync::Notify>,
    updates: std::sync::Mutex<Vec<epics_base_rs::runtime::sync::mpsc::Sender<MonitorUpdate>>>,
    /// The last channel opened.
    channel: std::sync::Mutex<Option<ChannelControl>>,
}

const NAMES: [&str; 7] = [REFUSED, GATED, STALL, NONE, CLOSED, CLOSED_LATE, OTHER];

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<RecordName> {
        NAMES.iter().map(|n| RecordName::from(*n)).collect()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        NAMES.iter().any(|n| n.as_bytes() == name)
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(value(1.0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _ctx: ChannelContext,
        _opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let name = checked.pv_name().to_str_lossy().into_owned();
        if name == REFUSED {
            return Err(OpError::remote(refusal()));
        }
        if name == NONE {
            return Ok(None);
        }
        if name == STALL {
            let _dropped = OnDrop(self.events.clone(), STALL);
            let _ = self.events.send(Event::Opened(STALL));
            return std::future::pending().await;
        }
        if name == GATED {
            let _ = self.events.send(Event::Opened(GATED));
        }
        if name != CLOSED {
            self.gate.notified().await;
        }
        if name != GATED {
            let channel = self.channel.lock().expect("channel").take();
            channel.expect("the monitor's channel").close();
        }
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(4);
        self.updates.lock().expect("updates").push(tx);
        Ok(Some(SubscriptionSeed {
            initial: Some(value(2.0).into()),
            updates: rx.into(),
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }))
    }
    fn notify_channel_open(&self, _: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        *self.channel.lock().expect("channel") = Some(channel.clone());
    }
}

/// One whole message: its command and payload, or `None` once `within`
/// passes with nothing. `Err` is the server closing the circuit.
fn read_message(sock: &mut TcpStream, within: Duration) -> Result<Option<(u8, Vec<u8>)>, String> {
    sock.set_read_timeout(Some(within)).expect("read timeout");
    let mut hdr = [0u8; PvaHeader::SIZE];
    match sock.read_exact(&mut hdr) {
        Ok(()) => {}
        Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
            return Ok(None);
        }
        Err(e) => return Err(e.to_string()),
    }
    let header = PvaHeader::decode(&mut Cursor::new(&hdr[..])).expect("a PVA header");
    if header.flags.is_control() {
        return Ok(Some((header.command, Vec::new())));
    }
    let mut payload = vec![0u8; header.payload_length as usize];
    sock.set_read_timeout(Some(FACT_BUDGET))
        .expect("read timeout");
    sock.read_exact(&mut payload).map_err(|e| e.to_string())?;
    Ok(Some((header.command, payload)))
}

fn read_open(sock: &mut TcpStream, within: Duration) -> Option<(u8, Vec<u8>)> {
    read_message(sock, within).unwrap_or_else(|e| panic!("the server closed the circuit: {e}"))
}

fn next_of(sock: &mut TcpStream, cmd: Command) -> Vec<u8> {
    loop {
        let (got, payload) =
            read_open(sock, FACT_BUDGET).unwrap_or_else(|| panic!("no {cmd:?} from the server"));
        if got == cmd.code() {
            return payload;
        }
    }
}

fn send(sock: &mut TcpStream, cmd: Command, payload: &[u8]) {
    let mut out = Vec::new();
    PvaHeader::application(false, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(payload);
    sock.write_all(&out)
        .unwrap_or_else(|e| panic!("write {cmd:?}: {e}"));
}

fn validate(sock: &mut TcpStream) {
    next_of(sock, Command::ConnectionValidation);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    p.put_u16(0, ORDER);
    encode_string_into("anonymous", ORDER, &mut p);
    send(sock, Command::ConnectionValidation, &p);
    let validated = next_of(sock, Command::ConnectionValidated);
    let status = Status::decode(&mut Cursor::new(&validated[..]), ORDER).expect("a status");
    assert!(status.is_success(), "{status:?}");
}

fn create_channel(sock: &mut TcpStream, cid: u32, pv: &str) -> u32 {
    let mut p = Vec::new();
    p.put_u16(1, ORDER);
    p.put_u32(cid, ORDER);
    encode_string_into(pv, ORDER, &mut p);
    send(sock, Command::CreateChannel, &p);
    let reply = next_of(sock, Command::CreateChannel);
    let mut cur = Cursor::new(&reply[..]);
    assert_eq!(cur.get_u32(ORDER).expect("cid"), cid);
    cur.get_u32(ORDER).expect("sid")
}

fn monitor_init(sock: &mut TcpStream, sid: u32, ioid: u32) {
    let req = epics_pva_rs::pv_request::build_pv_request(false);
    sock.write_all(&PvaCodec::new().build_monitor_init(sid, ioid, &req, None))
        .expect("write MONITOR INIT");
}

fn monitor_start(sock: &mut TcpStream, sid: u32, ioid: u32) {
    sock.write_all(&PvaCodec::new().build_monitor_start(sid, ioid))
        .expect("write MONITOR START");
}

fn reply_of(cmd: Command, ioid: u32) -> impl Fn(&(u8, Vec<u8>)) -> bool {
    move |(got, payload)| {
        *got == cmd.code()
            && payload.len() >= 4
            && u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) == ioid
    }
}

fn next_of_reply(sock: &mut TcpStream, cmd: Command, ioid: u32) -> Vec<u8> {
    loop {
        let m = read_open(sock, FACT_BUDGET)
            .unwrap_or_else(|| panic!("no {cmd:?} reply for {ioid:#x}"));
        if reply_of(cmd, ioid)(&m) {
            return m.1;
        }
    }
}

/// The subcommand and status of an op reply.
fn reply_status(payload: &[u8]) -> (u8, Status) {
    let mut cur = Cursor::new(payload);
    cur.get_u32(ORDER).expect("ioid");
    let subcmd = cur.get_u8().expect("subcmd");
    (subcmd, Status::decode(&mut cur, ORDER).expect("a status"))
}

fn get_op(sid: u32, ioid: u32, subcmd: u8) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    if subcmd == 0x08 {
        let request = FieldDesc::Structure {
            struct_id: String::new(),
            fields: vec![].into(),
        };
        epics_pva_rs::pvdata::encode::encode_type_desc(&request, ORDER, &mut p);
    }
    p
}

/// The next `subcmd` reply for the GET op `ioid`, OK, failing on any reply
/// for the MONITOR op seen first.
fn get_reply_while_pending(sock: &mut TcpStream, ioid: u32, subcmd: u8, what: &str) {
    let seen = barrier::until(
        what,
        reply_of(Command::Monitor, MON_IOID),
        reply_of(Command::Get, ioid),
        |remaining| read_open(sock, remaining),
    );
    let reply = seen.into_iter().last().expect("the barrier's reply").1;
    let (got, status) = reply_status(&reply);
    assert_eq!(got, subcmd, "{what}");
    assert!(status.is_success(), "{what}: {status:?}");
}

/// A GET INIT and EXEC on `sid`, answered while nothing comes for the
/// MONITOR op.
fn get_while_pending(sock: &mut TcpStream, sid: u32, ioid: u32) {
    send(sock, Command::Get, &get_op(sid, ioid, 0x08));
    get_reply_while_pending(sock, ioid, 0x08, "GET INIT reply");
    send(sock, Command::Get, &get_op(sid, ioid, 0x00));
    get_reply_while_pending(sock, ioid, 0x00, "GET EXEC reply");
}

fn event(events: &std_mpsc::Receiver<Event>) -> Event {
    events
        .recv_timeout(FACT_BUDGET)
        .expect("the source saw nothing more")
}

async fn run<F>(client: F)
where
    F: FnOnce(SocketAddr, std_mpsc::Receiver<Event>, Arc<tokio::sync::Notify>) + Send + 'static,
{
    let (events, rx) = std_mpsc::channel();
    let gate = Arc::new(tokio::sync::Notify::new());
    let server = PvaServer::isolated(Arc::new(Source {
        events,
        gate: gate.clone(),
        updates: Default::default(),
        channel: Default::default(),
    }))
    .expect("isolated test server must start");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.report().tcp_port));
    tokio::task::spawn_blocking(move || client(addr, rx, gate))
        .await
        .expect("client thread");
    drop(server);
}

/// A refused open is the INIT reply, with the source's status, and creates
/// no op: no FINISH follows, the ioid is free, and the circuit serves on.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_refused_open_is_the_init_reply_and_nothing_follows() {
    run(|addr, _events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let refused = create_channel(&mut sock, 1, REFUSED);
        let other = create_channel(&mut sock, 2, OTHER);
        monitor_init(&mut sock, refused, MON_IOID);
        let (subcmd, status) = reply_status(&next_of_reply(&mut sock, Command::Monitor, MON_IOID));
        assert_eq!(subcmd, 0x08);
        assert_eq!(status, refusal());
        get_while_pending(&mut sock, other, GET_IOID);
        // A live ioid would make this INIT a duplicate, which resets the circuit.
        monitor_init(&mut sock, refused, MON_IOID);
        let (subcmd, status) = reply_status(&next_of_reply(&mut sock, Command::Monitor, MON_IOID));
        assert_eq!((subcmd, status), (0x08, refusal()));
        get_while_pending(&mut sock, other, GET_IOID + 1);
    })
    .await;
}

/// A source that opens nothing is refused with pvxs's implied error.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_open_with_no_subscription_is_refused_as_pvxs_implies() {
    run(|addr, _events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let none = create_channel(&mut sock, 1, NONE);
        monitor_init(&mut sock, none, MON_IOID);
        let (subcmd, status) = reply_status(&next_of_reply(&mut sock, Command::Monitor, MON_IOID));
        assert_eq!(subcmd, 0x08);
        assert!(!status.is_success(), "{status:?}");
        assert_eq!(status.message(), Some("Monitor Create implied error"));
    })
    .await;
}

/// An open that waits holds up no other channel; when it finishes the INIT
/// is answered OK and the op's seed follows its START.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_late_open_answers_the_init_when_it_finishes() {
    run(|addr, events, gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let gated = create_channel(&mut sock, 1, GATED);
        let other = create_channel(&mut sock, 2, OTHER);
        monitor_init(&mut sock, gated, MON_IOID);
        assert_eq!(event(&events), Event::Opened(GATED));
        get_while_pending(&mut sock, other, GET_IOID);

        gate.notify_one();
        let (subcmd, status) = reply_status(&next_of_reply(&mut sock, Command::Monitor, MON_IOID));
        assert_eq!(subcmd, 0x08);
        assert!(status.is_success(), "{status:?}");
        monitor_start(&mut sock, gated, MON_IOID);
        let update = next_of_reply(&mut sock, Command::Monitor, MON_IOID);
        assert_eq!(update[4] & 0x10, 0, "the first frame after START is data");
    })
    .await;
}

/// A DESTROY of an op whose open waits drops the open and frees its ioid.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn destroy_drops_a_pending_open() {
    run(|addr, events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let stall = create_channel(&mut sock, 1, STALL);
        let other = create_channel(&mut sock, 2, OTHER);
        monitor_init(&mut sock, stall, MON_IOID);
        assert_eq!(event(&events), Event::Opened(STALL));
        let mut p = Vec::new();
        p.put_u32(stall, ORDER);
        p.put_u32(MON_IOID, ORDER);
        send(&mut sock, Command::DestroyRequest, &p);
        assert_eq!(event(&events), Event::OpenDropped(STALL));
        get_while_pending(&mut sock, other, GET_IOID);
        monitor_init(&mut sock, stall, MON_IOID);
        assert_eq!(event(&events), Event::Opened(STALL));
        get_while_pending(&mut sock, other, GET_IOID + 1);
    })
    .await;
}

/// An open that finishes on a channel its source has closed is dropped: the
/// client reads the close, and no reply to its INIT.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_open_on_a_closed_channel_is_not_answered() {
    run(|addr, _events, gate| {
        gate.notify_one();
        for name in [CLOSED, CLOSED_LATE] {
            let mut sock = TcpStream::connect(addr).expect("connect");
            validate(&mut sock);
            let sid = create_channel(&mut sock, 1, name);
            monitor_init(&mut sock, sid, MON_IOID);
            loop {
                let (cmd, _) = read_open(&mut sock, FACT_BUDGET).expect("the channel's close");
                assert_ne!(cmd, Command::Monitor.code(), "{name}: the INIT is answered");
                if cmd == Command::DestroyChannel.code() {
                    break;
                }
            }
        }
    })
    .await;
}
