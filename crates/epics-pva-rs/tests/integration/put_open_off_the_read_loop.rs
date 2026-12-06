//! A source's `open_put` runs off the connection's read loop. While it
//! waits, its PUT op stays pending with no INIT reply, every other channel
//! on the connection is served, and the INIT is answered once the open
//! finishes. A DESTROY of the pending op drops the open; an EXEC on it
//! resets the circuit, as pvxs does for an exec "before we complete
//! creation" (`serverget.cpp:430-436`).
#![cfg(tokio_backend)]

use std::io::{Cursor, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;
use std::sync::mpsc as std_mpsc;
use std::time::Duration;

use epics_base_rs::server::access_security::{AccessGate, AsgAslResolver, new_acf_cell, parse_acf};
use epics_base_rs::types::RecordName;
use epics_pva_rs::proto::{
    BitSet, ByteOrder, Command, PvaHeader, ReadExt, Status, WriteExt, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{AccessChecked, ChannelContext, OpError, SourceRead};
use epics_pva_rs::server_native::{ChannelSource, MonitorStream, PutSink, PvaServer};
use fact_budget::{FACT_BUDGET, barrier};

const ORDER: ByteOrder = ByteOrder::Little;
/// Its `open_put` never finishes.
const STALL: &str = "OPEN:STALL";
/// Its `open_put` finishes when the test opens the gate.
const GATED: &str = "OPEN:GATED";
/// Opens no sink; serves GET.
const OTHER: &str = "OPEN:OTHER";
/// Its access check panics once it has waited.
const PANIC: &str = "OPEN:PANIC";
/// Its access check panics on its first poll.
const PANIC_NOW: &str = "OPEN:PANIC_NOW";
/// Its sink's type has a field, `extra`, that the channel's type lacks.
const WIDE: &str = "OPEN:WIDE";
const PUT_IOID: u32 = 0x10;
const GET_IOID: u32 = 0x20;

#[derive(Debug, PartialEq)]
enum Event {
    Opened(&'static str),
    OpenDropped(&'static str),
    Put(Vec<usize>),
}

fn nt() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

struct OnDrop(std_mpsc::Sender<Event>, &'static str);

impl Drop for OnDrop {
    fn drop(&mut self) {
        let _ = self.0.send(Event::OpenDropped(self.1));
    }
}

/// `nt()` with an `Int` field `extra` after `value`.
fn wide() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("extra".into(), FieldDesc::Scalar(ScalarType::Int)),
        ]
        .into(),
    }
}

struct Sink(std_mpsc::Sender<Event>, FieldDesc);

impl PutSink for Sink {
    fn desc(&self) -> Arc<FieldDesc> {
        Arc::new(self.1.clone())
    }

    fn get<'a>(
        &'a mut self,
        _checked: AccessChecked,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<SourceRead, OpError>> + Send + 'a>>
    {
        Box::pin(async { Err(OpError::failed("no readback")) })
    }

    fn put<'a>(
        &'a mut self,
        _checked: AccessChecked,
        changed: BitSet,
        _delta: &'a PvField,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        let _ = self.0.send(Event::Put(changed.iter().collect()));
        Box::pin(async { Ok(()) })
    }
}

struct Source {
    events: std_mpsc::Sender<Event>,
    gate: Arc<tokio::sync::Notify>,
    access: AccessGate,
}

/// Grants everything, except that resolving [`PANIC`] panics after a yield
/// and resolving [`PANIC_NOW`] panics at once.
fn access() -> AccessGate {
    let acf = parse_acf("ASG(DEFAULT) {\n    RULE(1, WRITE)\n}\n").expect("acf");
    let resolver: AsgAslResolver = Arc::new(|name: RecordName| {
        Box::pin(async move {
            if name.as_bytes() == PANIC_NOW.as_bytes() {
                panic!("the access gate failed at once");
            }
            if name.as_bytes() == PANIC.as_bytes() {
                tokio::task::yield_now().await;
                panic!("the access gate failed");
            }
            ("DEFAULT".to_string(), 0u8)
        })
    });
    AccessGate::required(new_acf_cell(Some(acf)), resolver)
}

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![
            STALL.into(),
            GATED.into(),
            OTHER.into(),
            PANIC.into(),
            PANIC_NOW.into(),
            WIDE.into(),
        ]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        [STALL, GATED, OTHER, PANIC, PANIC_NOW, WIDE]
            .iter()
            .any(|n| n.as_bytes() == name)
    }
    fn access(&self) -> &AccessGate {
        &self.access
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(nt())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        Some(PvField::Structure(s))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn open_put(
        &self,
        checked: AccessChecked,
        _desc: Arc<FieldDesc>,
        _ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        let name = checked.pv_name().to_str_lossy().into_owned();
        if name == STALL {
            let _dropped = OnDrop(self.events.clone(), STALL);
            let _ = self.events.send(Event::Opened(STALL));
            return std::future::pending().await;
        }
        if name == GATED {
            let _ = self.events.send(Event::Opened(GATED));
            self.gate.notified().await;
            return Ok(Some(Box::new(Sink(self.events.clone(), nt()))));
        }
        if name == WIDE {
            return Ok(Some(Box::new(Sink(self.events.clone(), wide()))));
        }
        Ok(None)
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

fn message(cmd: Command, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(false, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(payload);
    out
}

fn send(sock: &mut TcpStream, cmd: Command, payload: &[u8]) {
    sock.write_all(&message(cmd, payload))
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

/// An op INIT with an empty pvRequest; the reply is left to the caller.
fn init(sock: &mut TcpStream, cmd: Command, sid: u32, ioid: u32) {
    let request = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![].into(),
    };
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(0x08);
    epics_pva_rs::pvdata::encode::encode_type_desc(&request, ORDER, &mut p);
    send(sock, cmd, &p);
}

fn exec(cmd: Command, sid: u32, ioid: u32) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(0x00);
    if cmd == Command::Put {
        let mut changed = BitSet::new();
        changed.set(1);
        changed.write_into(ORDER, &mut p);
        p.put_f64(2.0, ORDER);
    }
    p
}

fn reply_of(cmd: Command, ioid: u32) -> impl Fn(&(u8, Vec<u8>)) -> bool {
    move |(got, payload)| {
        *got == cmd.code()
            && payload.len() >= 4
            && u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) == ioid
    }
}

fn assert_ok_reply(payload: &[u8], subcmd: u8, what: &str) {
    let mut cur = Cursor::new(payload);
    cur.get_u32(ORDER).expect("ioid");
    assert_eq!(cur.get_u8().expect("subcmd"), subcmd, "{what}");
    let status = Status::decode(&mut cur, ORDER).expect("a status");
    assert!(status.is_success(), "{what}: {status:?}");
}

/// The next reply for `(cmd, ioid)`, failing on any reply for the pending
/// PUT op seen first.
fn reply_while_pending(sock: &mut TcpStream, cmd: Command, ioid: u32, what: &str) -> Vec<u8> {
    let seen = barrier::until(
        what,
        reply_of(Command::Put, PUT_IOID),
        reply_of(cmd, ioid),
        |remaining| read_open(sock, remaining),
    );
    seen.into_iter().last().expect("the barrier's reply").1
}

/// A GET INIT and EXEC on `sid`, answered while the PUT op is pending.
fn get_while_pending(sock: &mut TcpStream, sid: u32, ioid: u32) {
    init(sock, Command::Get, sid, ioid);
    let reply = reply_while_pending(sock, Command::Get, ioid, "GET INIT reply");
    assert_ok_reply(&reply, 0x08, "GET INIT");
    send(sock, Command::Get, &exec(Command::Get, sid, ioid));
    let reply = reply_while_pending(sock, Command::Get, ioid, "GET EXEC reply");
    assert_ok_reply(&reply, 0x00, "GET EXEC");
}

fn destroy(sid: u32, ioid: u32) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p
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
        access: access(),
    }))
    .expect("isolated test server must start");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.report().tcp_port));
    tokio::task::spawn_blocking(move || client(addr, rx, gate))
        .await
        .expect("client thread");
    drop(server);
}

/// An open that never finishes holds up no other channel of the connection,
/// and a DESTROY of its op drops the open, sends nothing for the op, and
/// frees its ioid.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_pending_open_holds_up_no_other_channel_and_destroy_drops_it() {
    run(|addr, events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let stall = create_channel(&mut sock, 1, STALL);
        let other = create_channel(&mut sock, 2, OTHER);
        init(&mut sock, Command::Put, stall, PUT_IOID);
        assert_eq!(event(&events), Event::Opened(STALL));

        get_while_pending(&mut sock, other, GET_IOID);

        send(
            &mut sock,
            Command::DestroyRequest,
            &destroy(stall, PUT_IOID),
        );
        assert_eq!(event(&events), Event::OpenDropped(STALL));
        send(
            &mut sock,
            Command::Get,
            &exec(Command::Get, other, GET_IOID),
        );
        let reply = reply_while_pending(&mut sock, Command::Get, GET_IOID, "GET after DESTROY");
        assert_ok_reply(&reply, 0x00, "GET after DESTROY");
        // A live ioid would make this INIT a duplicate, which resets the circuit.
        init(&mut sock, Command::Put, stall, PUT_IOID);
        assert_eq!(event(&events), Event::Opened(STALL));
        get_while_pending(&mut sock, other, GET_IOID + 1);
    })
    .await;
}

/// An open that finishes later answers the INIT then, and the op's PUTs
/// reach the sink it opened.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_late_open_answers_the_init_when_it_finishes() {
    run(|addr, events, gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let gated = create_channel(&mut sock, 1, GATED);
        let other = create_channel(&mut sock, 2, OTHER);
        init(&mut sock, Command::Put, gated, PUT_IOID);
        assert_eq!(event(&events), Event::Opened(GATED));
        get_while_pending(&mut sock, other, GET_IOID);

        gate.notify_one();
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        assert_ok_reply(&reply, 0x08, "PUT INIT");
        send(
            &mut sock,
            Command::Put,
            &exec(Command::Put, gated, PUT_IOID),
        );
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        assert_ok_reply(&reply, 0x00, "PUT EXEC");
        assert_eq!(event(&events), Event::Put(vec![1]));
    })
    .await;
}

/// A panic in the op's access check after its open left the read loop
/// refuses the INIT, and the circuit keeps serving.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_panicking_access_check_refuses_the_pending_init() {
    run(|addr, _events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let panics = create_channel(&mut sock, 1, PANIC);
        let other = create_channel(&mut sock, 2, OTHER);
        init(&mut sock, Command::Put, panics, PUT_IOID);
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        let mut cur = Cursor::new(&reply[..]);
        cur.get_u32(ORDER).expect("ioid");
        assert_eq!(cur.get_u8().expect("subcmd"), 0x08);
        let status = Status::decode(&mut cur, ORDER).expect("a status");
        assert!(!status.is_success(), "{status:?}");
        get_while_pending(&mut sock, other, GET_IOID);
    })
    .await;
}

/// An access check that panics on the read loop's first poll ends only the
/// op it ran for: a PUT INIT is refused and a GET EXEC goes unanswered, and
/// the circuit keeps serving, as when the panic comes after a wait.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_access_check_panicking_at_once_ends_only_its_op() {
    run(|addr, _events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let panics = create_channel(&mut sock, 1, PANIC_NOW);
        let other = create_channel(&mut sock, 2, OTHER);
        init(&mut sock, Command::Put, panics, PUT_IOID);
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        let mut cur = Cursor::new(&reply[..]);
        cur.get_u32(ORDER).expect("ioid");
        assert_eq!(cur.get_u8().expect("subcmd"), 0x08);
        let status = Status::decode(&mut cur, ORDER).expect("a status");
        assert!(!status.is_success(), "{status:?}");
        get_while_pending(&mut sock, other, GET_IOID);

        init(&mut sock, Command::Get, panics, GET_IOID + 1);
        let reply = next_of_reply(&mut sock, Command::Get, GET_IOID + 1);
        assert_ok_reply(&reply, 0x08, "GET INIT");
        send(
            &mut sock,
            Command::Get,
            &exec(Command::Get, panics, GET_IOID + 1),
        );
        get_while_pending(&mut sock, other, GET_IOID + 2);
    })
    .await;
}

/// A PUT is masked against its sink's type, not the channel's, as pvxs
/// masks against the prototype the source connects (`serverget.cpp:198-200`):
/// a pvRequest naming only a field the sink has is accepted, and a PUT of
/// that field reaches the sink.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_selects_a_field_only_its_sink_has() {
    run(|addr, events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let wide = create_channel(&mut sock, 1, WIDE);
        let mut p = Vec::new();
        p.put_u32(wide, ORDER);
        p.put_u32(PUT_IOID, ORDER);
        p.put_u8(0x08);
        p.extend(epics_pva_rs::pv_request::build_pv_request_fields(
            &["extra"],
            false,
        ));
        send(&mut sock, Command::Put, &p);
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        assert_ok_reply(&reply, 0x08, "PUT INIT of field(extra)");

        let mut p = Vec::new();
        p.put_u32(wide, ORDER);
        p.put_u32(PUT_IOID, ORDER);
        p.put_u8(0x00);
        let mut changed = BitSet::new();
        changed.set(2);
        changed.write_into(ORDER, &mut p);
        p.put_i32(7, ORDER);
        send(&mut sock, Command::Put, &p);
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        assert_ok_reply(&reply, 0x00, "PUT EXEC of extra");
        assert_eq!(event(&events), Event::Put(vec![2]));
    })
    .await;
}

/// A PUT on a source that opens no sink is masked against the channel's
/// type: `field(extra)` selects nothing of it and refuses the INIT.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_without_a_sink_is_masked_against_the_channel() {
    run(|addr, _events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let other = create_channel(&mut sock, 1, OTHER);
        let mut p = Vec::new();
        p.put_u32(other, ORDER);
        p.put_u32(PUT_IOID, ORDER);
        p.put_u8(0x08);
        p.extend(epics_pva_rs::pv_request::build_pv_request_fields(
            &["extra"],
            false,
        ));
        send(&mut sock, Command::Put, &p);
        let reply = next_of_reply(&mut sock, Command::Put, PUT_IOID);
        let mut cur = Cursor::new(&reply[..]);
        cur.get_u32(ORDER).expect("ioid");
        assert_eq!(cur.get_u8().expect("subcmd"), 0x08);
        let status = Status::decode(&mut cur, ORDER).expect("a status");
        assert_eq!(
            status.message(),
            Some("pvRequest must select at least one field")
        );
        get_while_pending(&mut sock, other, GET_IOID);
    })
    .await;
}

/// An EXEC on an op whose INIT is not answered resets the circuit.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_exec_on_a_pending_op_resets_the_circuit() {
    run(|addr, events, _gate| {
        let mut sock = TcpStream::connect(addr).expect("connect");
        validate(&mut sock);
        let stall = create_channel(&mut sock, 1, STALL);
        init(&mut sock, Command::Put, stall, PUT_IOID);
        assert_eq!(event(&events), Event::Opened(STALL));
        send(
            &mut sock,
            Command::Put,
            &exec(Command::Put, stall, PUT_IOID),
        );
        loop {
            match read_message(&mut sock, FACT_BUDGET) {
                Err(_) => break,
                Ok(Some(_)) => continue,
                Ok(None) => panic!("the circuit stayed open after an EXEC on a pending op"),
            }
        }
        assert_eq!(event(&events), Event::OpenDropped(STALL));
    })
    .await;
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
