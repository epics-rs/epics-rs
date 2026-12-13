//! A `DBR_CHAR` write to an lso, lsi or printf VAL opened without `$`.
//!
//! `cvt_dbaddr` makes that VAL a one-element `DBF_STRING` (lsoRecord.c:183-186,
//! lsiRecord.c:141-144, printfRecord.c:417-420), and rsrv clamps the write's
//! count to it (camessage.c:757-759, :1683-1685). `dbPut` then takes its
//! `SPC_DBADDR` arm with one element (dbAccess.c:1350-1362), where
//! `putCharString` stores the first char as its decimal (dbConvert.c:1271-1278):
//! "Tango" lands as "84". lso and lsi `special` then make LEN `strlen + 1`
//! (lsoRecord.c:238); printf has no `special`, so its LEN is not read here.
//! The records do not process on the put, so VAL is what the put stored.

#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_CREATE_CHAN, CA_PROTO_READ_NOTIFY, CA_PROTO_VERSION,
    CA_PROTO_WRITE_NOTIFY, CaHeader, ECA_NORMAL,
};
use epics_ca_rs::server::CaServer;
use epics_ca_rs::server::blocking::BlockingCaServer;

const DB: &str = r#"
record(lso,"LS:O") { field(SIZV,"41") field(SCAN,"Event") field(EVNT,"99") }
record(lsi,"LS:I") { field(SIZV,"41") field(SCAN,"Event") field(EVNT,"99") }
record(printf,"LS:P") { field(SIZV,"41") field(SCAN,"Event") field(EVNT,"99") }
"#;

const DBR_STRING: u16 = 0;
const DBR_CHAR: u16 = 4;
const DBR_LONG: u16 = 5;
const READ_TIMEOUT: Duration = Duration::from_millis(2000);

struct Raw {
    sock: TcpStream,
}

impl Raw {
    fn connect(addr: SocketAddr) -> Self {
        let sock = TcpStream::connect(addr).expect("connect");
        sock.set_read_timeout(Some(READ_TIMEOUT)).expect("timeout");
        let mut raw = Self { sock };
        let mut h = CaHeader::new(CA_PROTO_VERSION);
        h.count = CA_MINOR_VERSION;
        raw.send(&h.to_bytes());
        raw
    }

    fn send(&mut self, frame: &[u8]) {
        self.sock.write_all(frame).expect("send");
    }

    fn next_frame(&mut self) -> Vec<u8> {
        let mut hdr = [0u8; CaHeader::SIZE];
        self.sock.read_exact(&mut hdr).expect("header");
        let mut frame = hdr.to_vec();
        let body = u16::from_be_bytes([hdr[2], hdr[3]]) as usize;
        let mut rest = vec![0u8; body];
        self.sock.read_exact(&mut rest).expect("body");
        frame.extend_from_slice(&rest);
        frame
    }

    fn read_until(&mut self, cmmd: u16) -> Vec<u8> {
        loop {
            let frame = self.next_frame();
            if u16::from_be_bytes([frame[0], frame[1]]) == cmmd {
                return frame;
            }
        }
    }

    fn open(&mut self, cid: u32, pv: &str) -> u32 {
        let name = epics_ca_rs::protocol::pad_string(pv);
        let mut h = CaHeader::new(CA_PROTO_CREATE_CHAN);
        h.postsize = name.len() as u16;
        h.cid = cid;
        h.available = CA_MINOR_VERSION as u32;
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&name);
        self.send(&f);
        let created = self.read_until(CA_PROTO_CREATE_CHAN);
        u32::from_be_bytes([created[12], created[13], created[14], created[15]])
    }

    fn put_chars(&mut self, sid: u32, chars: &[u8]) -> u32 {
        let mut payload = chars.to_vec();
        payload.resize(chars.len().next_multiple_of(8), 0);
        let mut h = CaHeader::new(CA_PROTO_WRITE_NOTIFY);
        h.data_type = DBR_CHAR;
        h.cid = sid;
        h.available = 0x77;
        h.set_payload_size(payload.len(), chars.len() as u32, CA_MINOR_VERSION)
            .expect("modern peer");
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(&payload);
        self.send(&f);
        let f = self.read_until(CA_PROTO_WRITE_NOTIFY);
        u32::from_be_bytes([f[8], f[9], f[10], f[11]])
    }

    fn read(&mut self, sid: u32, data_type: u16) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_READ_NOTIFY);
        h.data_type = data_type;
        h.cid = sid;
        h.available = 0x99;
        h.set_payload_size(0, 1, CA_MINOR_VERSION)
            .expect("modern peer");
        self.send(&h.to_bytes());
        self.read_until(CA_PROTO_READ_NOTIFY)[CaHeader::SIZE..].to_vec()
    }
}

#[derive(Debug, PartialEq, Eq)]
struct Observed {
    status: u32,
    val: String,
    len: Option<i32>,
}

fn put_tango(addr: SocketAddr, record: &str, read_len: bool) -> Observed {
    let mut c = Raw::connect(addr);
    let sid = c.open(1, record);
    let status = c.put_chars(sid, b"Tango\0");
    let val = c.read(sid, DBR_STRING);
    let val = String::from_utf8_lossy(&val[..val.iter().position(|&b| b == 0).unwrap()]).into();
    let len = read_len.then(|| {
        let len_sid = c.open(2, &format!("{record}.LEN"));
        let b = c.read(len_sid, DBR_LONG);
        i32::from_be_bytes([b[0], b[1], b[2], b[3]])
    });
    Observed { status, val, len }
}

fn seed_db() -> Arc<PvDatabase> {
    let (db, _) = block_on_sync(
        IocBuilder::new()
            .db_string(DB, &HashMap::new())
            .expect("parse db")
            .build(),
    )
    .expect("no async runtime on this thread")
    .expect("build ioc");
    db
}

fn against_blocking(case: &dyn Fn(SocketAddr) -> Observed) -> Observed {
    let server =
        Arc::new(BlockingCaServer::bind("127.0.0.1:0", seed_db()).expect("bind ephemeral port"));
    let addr = server.local_addr().expect("local_addr");
    let srv = server.clone();
    let accept = thread::spawn(move || srv.serve());
    let got = case(addr);
    server.shutdown();
    let _ = accept.join();
    got
}

fn against_async(case: &dyn Fn(SocketAddr) -> Observed) -> Observed {
    let (port_tx, port_rx) = std::sync::mpsc::channel();
    let (stop_tx, stop_rx) = std::sync::mpsc::channel::<()>();
    let server_thread = thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .expect("build runtime");
        rt.block_on(async move {
            let server = CaServer::builder()
                .port(0)
                .tcp_port(0)
                .db_string(DB, &HashMap::new())
                .expect("parse db")
                .build()
                .await
                .expect("build CA server");
            port_tx.send(server.tcp_port()).expect("report tcp port");
            tokio::select! {
                _ = server.run() => {}
                _ = tokio::task::spawn_blocking(move || { let _ = stop_rx.recv(); }) => {}
            }
        });
    });
    let port = port_rx.recv().expect("async server reports its port");
    let got = case(format!("127.0.0.1:{port}").parse().unwrap());
    let _ = stop_tx.send(());
    let _ = server_thread.join();
    got
}

#[test]
fn a_char_put_into_a_long_string_val_stores_its_first_chars_decimal() {
    for (record, len) in [("LS:O", Some(3)), ("LS:I", Some(3)), ("LS:P", None)] {
        let case = |addr| put_tango(addr, record, len.is_some());
        let expect = Observed {
            status: ECA_NORMAL,
            val: "84".into(),
            len,
        };
        assert_eq!(against_blocking(&case), expect, "blocking {record}");
        assert_eq!(against_async(&case), expect, "async {record}");
    }
}
