//! A PUT whose record has processed is answered at once, even while a later
//! PUT read in the same batch on the same circuit is still processing.
//!
//! The circuit's read loop runs a put's record processing inline, and the
//! reply goes out through the circuit's writer task. A slow record must not
//! keep the writer from the reply the read loop queued before it. pvxs runs
//! `onPut` on its one loop thread, so this pins the port's executor contract
//! rather than a pvxs behaviour: the CA twin is
//! `a_ready_put_callback_reply_is_not_held_behind_a_slow_put` in epics-ca-rs.
//!
//! Ports are always ephemeral (`:0`).
#![cfg(tokio_backend)]

use std::io::{Cursor, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_pva_rs::proto::{
    BitSet, ByteOrder, Command, PvaHeader, ReadExt, Status, WriteExt, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc as PvFieldDesc, PvField, PvStructure};
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
use fact_budget::{FACT_BUDGET, barrier};

const ORDER: ByteOrder = ByteOrder::Little;
const READY_PV: &str = "PUT:READY";
const SLOW_PV: &str = "PUT:SLOW";
const READY_IOID: u32 = 0x1111;
const SLOW_IOID: u32 = 0x2222;
const PUT_INIT: u8 = 0x08;

/// Holds the slow record's processing until the test has seen the ready reply.
#[derive(Clone, Default)]
struct Gate(Arc<(Mutex<bool>, Condvar)>);

impl Gate {
    fn open(&self) {
        *self.0.0.lock().unwrap() = true;
        self.0.1.notify_all();
    }

    fn wait(&self) {
        let (open, cv) = &*self.0;
        let mut open = open.lock().unwrap();
        while !*open {
            open = cv.wait(open).unwrap();
        }
    }
}

/// A failed assertion must not leave the server parked in the slow record.
struct OpensOnDrop(Gate);

impl Drop for OpensOnDrop {
    fn drop(&mut self) {
        self.0.open();
    }
}

static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

/// Processes synchronously; with a gate, processing blocks until it opens.
struct PutRecord {
    val: f64,
    gate: Option<Gate>,
}

impl Record for PutRecord {
    fn record_type(&self) -> &'static str {
        "ready_or_slow_put"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if let Some(gate) = &self.gate {
            gate.wait();
        }
        Ok(ProcessOutcome::complete())
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        match name {
            "VAL" => Some(EpicsValue::Double(self.val)),
            _ => None,
        }
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("VAL", EpicsValue::Double(v)) => {
                self.val = v;
                Ok(())
            }
            ("VAL", _) => Err(CaError::TypeMismatch("VAL".into())),
            _ => Err(CaError::FieldNotFound(name.to_string())),
        }
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }

    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
}

/// One whole message: its command and payload, or `None` once `within`
/// passes with nothing. A control message has no payload.
fn read_message(sock: &mut TcpStream, within: Duration) -> Option<(u8, Vec<u8>)> {
    sock.set_read_timeout(Some(within)).expect("read timeout");
    let mut hdr = [0u8; PvaHeader::SIZE];
    match sock.read_exact(&mut hdr) {
        Ok(()) => {}
        Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => return None,
        Err(e) => panic!("the server closed the circuit: {e}"),
    }
    let header = PvaHeader::decode(&mut Cursor::new(&hdr[..])).expect("a PVA header");
    assert_eq!(
        header.flags.byte_order(),
        ORDER,
        "the server answers in {ORDER:?}"
    );
    if header.flags.is_control() {
        return Some((header.command, Vec::new()));
    }
    let mut payload = vec![0u8; header.payload_length as usize];
    sock.set_read_timeout(Some(FACT_BUDGET))
        .expect("read timeout");
    sock.read_exact(&mut payload).expect("message payload");
    Some((header.command, payload))
}

/// The payload of the next `cmd` application message, skipping others.
fn next_of(sock: &mut TcpStream, cmd: Command) -> Vec<u8> {
    loop {
        let (got, payload) =
            read_message(sock, FACT_BUDGET).unwrap_or_else(|| panic!("no {cmd:?} from the server"));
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

fn assert_ok(cur: &mut Cursor<&[u8]>, what: &str) {
    let status = Status::decode(cur, ORDER).expect("a status");
    assert!(status.is_success(), "{what} failed: {status:?}");
}

/// Validate the circuit anonymously.
fn validate(sock: &mut TcpStream) {
    next_of(sock, Command::ConnectionValidation);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    p.put_u16(0, ORDER);
    encode_string_into("anonymous", ORDER, &mut p);
    sock.write_all(&message(Command::ConnectionValidation, &p))
        .expect("write the validation");
    let validated = next_of(sock, Command::ConnectionValidated);
    assert_ok(&mut Cursor::new(&validated[..]), "CONNECTION_VALIDATED");
}

/// The server's sid for `pv`.
fn create_channel(sock: &mut TcpStream, cid: u32, pv: &str) -> u32 {
    let mut p = Vec::new();
    p.put_u16(1, ORDER);
    p.put_u32(cid, ORDER);
    encode_string_into(pv, ORDER, &mut p);
    sock.write_all(&message(Command::CreateChannel, &p))
        .expect("write CREATE_CHANNEL");
    let reply = next_of(sock, Command::CreateChannel);
    let mut cur = Cursor::new(&reply[..]);
    assert_eq!(cur.get_u32(ORDER).expect("cid"), cid);
    let sid = cur.get_u32(ORDER).expect("sid");
    assert_ok(&mut cur, "CREATE_CHANNEL");
    sid
}

/// PUT INIT with an empty pvRequest.
fn put_init(sock: &mut TcpStream, sid: u32, ioid: u32) {
    let request = PvFieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![].into(),
    };
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(PUT_INIT);
    epics_pva_rs::pvdata::encode::encode_type_desc(&request, ORDER, &mut p);
    epics_pva_rs::pvdata::encode::encode_pv_field(
        &PvField::Structure(PvStructure::new("")),
        &request,
        ORDER,
        &mut p,
    )
    .unwrap();
    sock.write_all(&message(Command::Put, &p))
        .expect("write PUT INIT");
    let reply = next_of(sock, Command::Put);
    let mut cur = Cursor::new(&reply[..]);
    assert_eq!(cur.get_u32(ORDER).expect("ioid"), ioid);
    assert_eq!(cur.get_u8().expect("subcmd"), PUT_INIT);
    assert_ok(&mut cur, "PUT INIT");
}

/// PUT EXEC of `value` into the NTScalar's `value`, its first field (bit 1).
fn put_exec(sid: u32, ioid: u32, value: f64) -> Vec<u8> {
    let mut changed = BitSet::new();
    changed.set(1);
    let mut p = Vec::new();
    p.put_u32(sid, ORDER);
    p.put_u32(ioid, ORDER);
    p.put_u8(0x00);
    changed.write_into(ORDER, &mut p);
    p.put_f64(value, ORDER);
    message(Command::Put, &p)
}

fn put_reply_of(ioid: u32) -> impl Fn(&(u8, Vec<u8>)) -> bool {
    move |(cmd, payload)| {
        *cmd == Command::Put.code()
            && payload.len() >= 4
            && u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) == ioid
    }
}

/// Both PUT EXECs go out in one write, so the server reads them in one batch;
/// the slow one's record stays in processing until the ready one's reply has
/// reached the client.
fn assert_ready_reply_not_held(addr: SocketAddr, gate: &Gate) {
    let _release = OpensOnDrop(gate.clone());
    let mut sock = TcpStream::connect(addr).expect("connect");
    validate(&mut sock);
    let ready = create_channel(&mut sock, 1, READY_PV);
    let slow = create_channel(&mut sock, 2, SLOW_PV);
    put_init(&mut sock, ready, READY_IOID);
    put_init(&mut sock, slow, SLOW_IOID);

    let mut puts = put_exec(ready, READY_IOID, 1.0);
    puts.extend_from_slice(&put_exec(slow, SLOW_IOID, 2.0));
    sock.write_all(&puts).expect("write both PUT EXECs");

    barrier::until(
        "the ready PUT's reply while the slow PUT still processes",
        put_reply_of(SLOW_IOID),
        put_reply_of(READY_IOID),
        |remaining| read_message(&mut sock, remaining),
    );

    gate.open();
    barrier::until(
        "the slow PUT's reply once its processing ends",
        |_| false,
        put_reply_of(SLOW_IOID),
        |remaining| read_message(&mut sock, remaining),
    );
}

#[test]
fn the_server_answers_a_ready_put_behind_a_slow_one() {
    let gate = Gate::default();
    let (ready_tx, ready_rx) = std::sync::mpsc::channel::<u16>();
    let (stop_tx, stop_rx) = std::sync::mpsc::channel::<()>();
    let served = gate.clone();
    let server_thread = thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("build runtime");
        rt.block_on(async move {
            let db = Arc::new(PvDatabase::new());
            for (pv, gate) in [(READY_PV, None), (SLOW_PV, Some(served))] {
                db.add_record(pv, Box::new(PutRecord { val: 0.0, gate }))
                    .await
                    .expect("add_record");
            }
            let source = Arc::new(PvDatabaseSource::new(db));
            let server = PvaServer::start(source, PvaServerConfig::isolated())
                .expect("start the PVA server");
            ready_tx
                .send(server.report().tcp_port)
                .expect("report tcp port");
            let _ = tokio::task::spawn_blocking(move || {
                let _ = stop_rx.recv();
            })
            .await;
            drop(server);
        });
    });

    let port = ready_rx.recv().expect("the server reports its port");
    assert_ready_reply_not_held(SocketAddr::from(([127, 0, 0, 1], port)), &gate);

    let _ = stop_tx.send(());
    let _ = server_thread.join();
}
