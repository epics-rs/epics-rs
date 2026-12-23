//! A client gives up its waited put: C `dbNotifyCancel` (`dbNotify.c:385-440`),
//! which pvxs calls from the op's destructor (`ioc/securityclient.cpp:48-53`).
//! One still queued writes nothing, one already processing gives the record to
//! the next in line. pvxs leaves the put alone on a bare CANCEL_REQUEST; ours
//! gives it up there too.
//!
//! A busy record at 1 stays in process until something writes 0, as a moving
//! motor does until it stops.
#![cfg(feature = "qsrv")]
#![cfg(tokio_backend)]

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::{BridgeProvider, QsrvMount, QsrvPvStore};
use epics_pva_rs::client_native::decode::{Frame, try_parse_frame};
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{
    BitSet, ByteOrder, Command, PvaHeader, ReadExt, Status, WriteExt, encode_string_into,
};
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::encode::decode_type_desc;
use epics_pva_rs::server_native::{CompositeSource, PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const ORDER: ByteOrder = ByteOrder::Little;
const CODEC: PvaCodec = PvaCodec { big_endian: false };
const PV: &str = "GIVEUP:BUSY";
const CID: u32 = 7;
const WAITED: u32 = 1;
const PLAIN: u32 = 2;

type Leave = fn(Raw, &PvaServer);
const WAYS: [(&str, Leave); 4] = [
    ("DESTROY_REQUEST", destroy_request),
    ("CANCEL_REQUEST", cancel_request),
    ("DESTROY_CHANNEL", destroy_channel),
    ("connection lost", lose_connection),
];

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_queued_put_given_up_is_never_written() {
    for (way, leave) in WAYS {
        let (db, server) = serve_busy().await;
        let mut owner = Raw::open(server.tcp_addr());
        owner.put_waited(1);
        let mut leaver = Raw::open(server.tcp_addr());
        leaver.put_waited(1);
        let mut next = Raw::open(server.tcp_addr());
        next.put_waited(0);

        leave(leaver, &server);
        owner.put(PLAIN, false, 0);
        owner.expect_replies(&[PLAIN, WAITED], way);
        next.expect_replies(&[WAITED], way);
        assert_eq!(val(&db), EpicsValue::Enum(0), "{way}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_processing_put_given_up_frees_the_record() {
    for (way, leave) in WAYS {
        let (db, server) = serve_busy().await;
        let mut leaver = Raw::open(server.tcp_addr());
        leaver.put_waited(1);
        let mut next = Raw::open(server.tcp_addr());
        next.put_waited(0);
        assert_eq!(val(&db), EpicsValue::Enum(1), "{way}");

        leave(leaver, &server);
        next.expect_replies(&[WAITED], way);
        assert_eq!(val(&db), EpicsValue::Enum(0), "{way}");
    }
}

/// The server reads on after a DESTROY_REQUEST or a CANCEL_REQUEST only once
/// the op's task is gone, so the echo's answer shows the put given up.
fn destroy_request(mut raw: Raw, _: &PvaServer) {
    raw.send(&CODEC.build_destroy_request(raw.sid, WAITED));
    raw.echo();
}

fn cancel_request(mut raw: Raw, _: &PvaServer) {
    let mut body = Vec::new();
    body.put_u32(raw.sid, ORDER);
    body.put_u32(WAITED, ORDER);
    raw.send_command(Command::CancelRequest, &body);
    raw.echo();
}

fn destroy_channel(mut raw: Raw, _: &PvaServer) {
    raw.send(&CODEC.build_destroy_channel(raw.sid, CID));
    raw.expect(Command::DestroyChannel);
}

fn lose_connection(raw: Raw, server: &PvaServer) {
    let gone = raw.sock.local_addr().expect("local address");
    drop(raw);
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while server.report().peers.iter().any(|(peer, _)| *peer == gone) {
        assert!(Instant::now() < deadline, "the server keeps the lost peer");
        std::thread::sleep(Duration::from_millis(1));
    }
}

async fn serve_busy() -> (Arc<PvDatabase>, PvaServer) {
    let (db, _) = IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(r#"record(busy, "GIVEUP:BUSY") {}"#, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    let store = QsrvPvStore::new(
        epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
        Arc::new(BridgeProvider::new(db.clone())),
    );
    let composite = CompositeSource::new();
    QsrvMount {
        store: Arc::new(store),
    }
    .install_channel_sources(&db, &composite)
    .expect("qsrv sources mount");
    let server =
        PvaServer::start(composite, PvaServerConfig::isolated()).expect("qsrv server starts");
    (db, server)
}

fn val(db: &PvDatabase) -> EpicsValue {
    db.get_pv(PV).expect("read")
}

struct Raw {
    sock: TcpStream,
    buf: Vec<u8>,
    sid: u32,
}

impl Raw {
    fn open(addr: SocketAddr) -> Self {
        let sock = TcpStream::connect(addr).expect("connect");
        sock.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        sock.set_nodelay(true).unwrap();
        let mut raw = Self {
            sock,
            buf: Vec::new(),
            sid: 0,
        };
        raw.expect(Command::ConnectionValidation);
        let mut body = Vec::new();
        body.put_u32(0x10000, ORDER);
        body.put_u16(32_767, ORDER);
        body.put_u16(0, ORDER);
        encode_string_into("anonymous", ORDER, &mut body);
        body.put_u8(0xFF);
        raw.send_command(Command::ConnectionValidation, &body);
        raw.expect(Command::ConnectionValidated);

        body.clear();
        body.put_u16(1, ORDER);
        body.put_u32(CID, ORDER);
        encode_string_into(PV, ORDER, &mut body);
        raw.send_command(Command::CreateChannel, &body);
        let reply = raw.expect(Command::CreateChannel);
        let mut cur = reply.cursor();
        assert_eq!(cur.get_u32(ORDER).unwrap(), CID);
        raw.sid = cur.get_u32(ORDER).unwrap();
        raw
    }

    /// The server takes a put to the record before it reads on, so the echo's
    /// answer shows it running or queued.
    fn put_waited(&mut self, value: i32) {
        self.put(WAITED, true, value);
        self.echo();
    }

    fn put(&mut self, ioid: u32, block: bool, value: i32) {
        let request = PvRequestBuilder::new().record("block", block).build();
        self.send(&CODEC.build_put_init(self.sid, ioid, &request.encode(false)));
        let init = self.expect(Command::Put);
        let mut cur = init.cursor();
        assert_eq!(cur.get_u32(ORDER).unwrap(), ioid);
        assert_eq!(cur.get_u8().unwrap() & 0x08, 0x08, "an INIT reply");
        assert!(Status::decode(&mut cur, ORDER).unwrap().is_success());
        let desc = decode_type_desc(&mut cur, ORDER).expect("the INIT reply's type");

        let mut marks = BitSet::new();
        marks.set(desc.bit_for_path("value.index").expect("an enum"));
        let mut data = Vec::new();
        marks.write_into(ORDER, &mut data);
        data.put_i32(value, ORDER);
        self.send(&CODEC.build_put(self.sid, ioid, &data));
    }

    fn expect_replies(&mut self, ioids: &[u32], way: &str) {
        let mut answered: Vec<u32> = ioids
            .iter()
            .map(|_| {
                let reply = self.expect(Command::Put);
                let mut cur = reply.cursor();
                let ioid = cur.get_u32(ORDER).unwrap();
                cur.get_u8().unwrap();
                let status = Status::decode(&mut cur, ORDER).unwrap();
                assert!(status.is_success(), "{way}: put {ioid}: {status:?}");
                ioid
            })
            .collect();
        answered.sort_unstable();
        let mut ioids = ioids.to_vec();
        ioids.sort_unstable();
        assert_eq!(answered, ioids, "{way}");
    }

    fn echo(&mut self) {
        self.send_command(Command::Echo, b"");
        self.expect(Command::Echo);
    }

    fn send_command(&mut self, command: Command, body: &[u8]) {
        let mut frame = Vec::new();
        PvaHeader::application(false, ORDER, command.code(), body.len() as u32)
            .write_into(&mut frame);
        frame.extend_from_slice(body);
        self.send(&frame);
    }

    fn send(&mut self, bytes: &[u8]) {
        self.sock.write_all(bytes).expect("send");
    }

    fn expect(&mut self, command: Command) -> Frame {
        loop {
            if let Some((frame, used)) = try_parse_frame(&self.buf).expect("a frame") {
                self.buf.drain(..used);
                if frame.header.flags.is_control() {
                    continue;
                }
                assert_eq!(frame.header.command, command.code(), "wanted {command:?}");
                return frame;
            }
            let mut chunk = [0; 1024];
            let n = self
                .sock
                .read(&mut chunk)
                .unwrap_or_else(|e| panic!("no {command:?}: {e}"));
            assert_ne!(n, 0, "closed before {command:?}");
            self.buf.extend_from_slice(&chunk[..n]);
        }
    }
}
