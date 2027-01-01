//! An update a monitor's queue folds, a spent window holds back or a STOP
//! passes over takes no mark with it: once the last value is there, the client
//! holds the alarm a GET gives, for the record's value and for a field of it.
#![cfg(tokio_backend)]

use std::io::Cursor;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{BitSet, Command, ReadExt, Status};
use epics_pva_rs::pv_request::{build_pv_request, build_pv_request_pipeline};
use epics_pva_rs::pvdata::encode::{
    TypeCache, decode_pv_field_with_bitset_into, decode_type_desc_cached, default_value_for,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarValue};
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};

use crate::interop_helpers_raw_client::{INIT, ORDER, RawClient, message};

const X: &str = "HELD:X";
const IOID: u32 = 1;
const MAJOR: i32 = 2;

/// VAL and HIHI as they are put, in turn: first without an alarm, to spend the
/// window, then in MAJOR.
const QUIET: [(f64, f64); 6] = [
    (2.0, 52.0),
    (3.0, 53.0),
    (4.0, 54.0),
    (5.0, 55.0),
    (6.0, 56.0),
    (7.0, 57.0),
];
const MAJORS: [(f64, f64); 6] = [
    (60.0, 40.0),
    (61.0, 41.0),
    (62.0, 42.0),
    (63.0, 43.0),
    (64.0, 44.0),
    (65.0, 45.0),
];

#[derive(Debug, Clone, Copy, PartialEq)]
enum Of {
    Value,
    Hihi,
}

impl Of {
    fn pv(self) -> String {
        match self {
            Of::Value => X.into(),
            Of::Hihi => format!("{X}.HIHI"),
        }
    }

    /// The value the monitor ends with.
    fn last(self) -> f64 {
        let (val, hihi) = MAJORS[MAJORS.len() - 1];
        match self {
            Of::Value => val,
            Of::Hihi => hihi,
        }
    }
}

async fn puts(db: &PvDatabase, all: &[(f64, f64)]) {
    for &(val, hihi) in all {
        put(db, "VAL", val).await;
        put(db, "HIHI", hihi).await;
    }
}

async fn put(db: &PvDatabase, field: &str, v: f64) {
    db.put_record_field_from_ca_no_notify(X, field, EpicsValue::Double(v))
        .await
        .expect("put");
}

/// A monitoring client that keeps, like any client, only what is marked.
struct Client {
    raw: RawClient,
    codec: PvaCodec,
    sid: u32,
    desc: FieldDesc,
    types: TypeCache,
    held: PvField,
    updates: usize,
}

impl Client {
    async fn monitor(server: &PvaServer, pv: &str, window: Option<u32>) -> Self {
        let mut raw = RawClient::connect(server.tcp_addr()).await;
        let codec = PvaCodec::new();
        let sid = raw.create_channel(1, pv).await;
        let request = match window {
            Some(window) => build_pv_request_pipeline(&[], window, false),
            None => build_pv_request(false),
        };
        let init = codec.build_monitor_init(sid, IOID, &request, window);
        raw.write(&init).await;
        let reply = raw.next(Command::Monitor).await;
        let mut cur = Cursor::new(&reply[4..]);
        assert_ne!(cur.get_u8().expect("subcmd") & INIT, 0);
        let status = Status::decode(&mut cur, ORDER).expect("a status");
        assert!(status.is_success(), "{status:?}");
        let mut types = TypeCache::new();
        let desc = decode_type_desc_cached(&mut cur, ORDER, &mut types).expect("the type");
        let mut client = Self {
            raw,
            codec,
            sid,
            held: default_value_for(&desc),
            desc,
            types,
            updates: 0,
        };
        client.start().await;
        client.update().await;
        client
    }

    async fn start(&mut self) {
        let start = self.codec.build_monitor_start(self.sid, IOID);
        self.raw.write(&start).await;
    }

    /// STOP, and the server past it.
    async fn stop(&mut self) {
        let stop = self.codec.build_monitor_pause(self.sid, IOID);
        self.raw.write(&stop).await;
        self.raw.write(&message(Command::Echo, &[])).await;
        self.raw.next(Command::Echo).await;
    }

    async fn ack(&mut self, count: u32) {
        let ack = self.codec.build_monitor_ack(self.sid, IOID, count);
        self.raw.write(&ack).await;
    }

    async fn update(&mut self) {
        let p = self.raw.next(Command::Monitor).await;
        self.take(&p);
    }

    fn take(&mut self, p: &[u8]) {
        let mut cur = Cursor::new(&p[5..]);
        let marks = BitSet::decode(&mut cur, ORDER).expect("the marks");
        decode_pv_field_with_bitset_into(
            &mut self.held,
            &self.desc,
            &marks,
            0,
            &mut cur,
            ORDER,
            &mut self.types,
        )
        .expect("the marked leaves");
        self.updates += 1;
    }

    fn leaf(&self, path: [&str; 2]) -> Option<ScalarValue> {
        let PvField::Structure(top) = &self.held else {
            panic!("a structure");
        };
        match top.get_field(path[0])? {
            PvField::Scalar(v) => Some(v.clone()),
            PvField::Structure(s) => match s.get_field(path[1])? {
                PvField::Scalar(v) => Some(v.clone()),
                _ => None,
            },
            _ => None,
        }
    }

    /// Read on to `last`; the alarm held then.
    async fn severity_at(&mut self, last: f64) -> Option<ScalarValue> {
        while self.leaf(["value", ""]) != Some(ScalarValue::Double(last)) {
            self.update().await;
        }
        self.leaf(["alarm", "severity"])
    }

    async fn is_quiet(&mut self) -> bool {
        self.raw
            .poll(Duration::from_millis(200))
            .await
            .expect("a live circuit")
            .is_none()
    }
}

async fn serve() -> (Arc<PvDatabase>, PvaServer) {
    let (db, _) = IocBuilder::new()
        .db_string(
            &format!(r#"record(ai, "{X}") {{ field(HIHI, "50") field(HHSV, "MAJOR") }}"#),
            &Default::default(),
        )
        .expect("the record")
        .build()
        .await
        .expect("the database");
    put(&db, "VAL", 1.0).await;
    let source = Arc::new(PvDatabaseSource::new(db.clone()));
    let server = PvaServer::start(source, PvaServerConfig::isolated()).expect("server starts");
    (db, server)
}

/// A window of `window` spent before the alarm changes and no ACK until every
/// put is made; whether the queue folded some of them.
async fn a_spent_window(of: Of, window: u32) -> bool {
    let (db, server) = serve().await;
    let mut client = Client::monitor(&server, &of.pv(), Some(window)).await;
    puts(&db, &QUIET).await;
    for _ in 1..window {
        client.update().await;
    }
    puts(&db, &MAJORS).await;
    assert!(client.is_quiet().await, "{of:?}: sent past the window");
    client.ack(100).await;
    let severity = client.severity_at(of.last()).await;
    assert_eq!(severity, Some(ScalarValue::Int(MAJOR)), "{of:?}");
    client.updates < 1 + QUIET.len() + MAJORS.len()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_window_spent_over_the_alarm() {
    for of in [Of::Value, Of::Hihi] {
        assert!(!a_spent_window(of, 7).await, "{of:?}: folded");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_queue_full_over_the_alarm() {
    // The first of them is folded.
    for of in [Of::Value, Of::Hihi] {
        assert!(a_spent_window(of, 3).await, "{of:?}: nothing was folded");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_monitor_stopped_over_the_alarm() {
    for of in [Of::Value, Of::Hihi] {
        let (db, server) = serve().await;
        let mut client = Client::monitor(&server, &of.pv(), None).await;
        client.stop().await;
        puts(&db, &QUIET).await;
        puts(&db, &MAJORS).await;
        assert!(client.is_quiet().await, "{of:?}: sent after the STOP");
        client.start().await;
        let severity = client.severity_at(of.last()).await;
        assert_eq!(severity, Some(ScalarValue::Int(MAJOR)), "{of:?}");
    }
}
