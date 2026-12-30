//! What the monitors of one connection hold queued is bounded in bytes too,
//! whatever `queueSize` the client asked for: a client that reads slower than
//! its PVs post must not cost the server a queue of large arrays.
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::encode::encode_pv_field;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, TypedScalarArray,
};
use epics_pva_rs::server_native::source::OpError;
use epics_pva_rs::server_native::{
    ChannelSource, MonitorReport, MonitorStream, PvaServer, PvaServerConfig, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

use crate::interop_helpers_raw_client::{INIT, ORDER, RawClient, define, op_message};

const PV: &str = "BYTES:WF";
const POSTS: usize = 100;
/// 8 MiB of doubles, so the 256 MiB a connection may hold is 31 of them and
/// the overhead of one: 32 with the one a monitor sends next.
const LEN: usize = 1 << 20;
const MOST: usize = 32;

fn array_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
    }
}

fn wrap(array: &TypedScalarArray) -> PvField {
    let mut nt = PvStructure::new("epics:nt/NTScalarArray:1.0");
    nt.fields
        .push(("value".into(), PvField::ScalarArrayTyped(array.clone())));
    PvField::Structure(nt)
}

/// One allocation: only the count sees [`POSTS`] of them.
fn array() -> TypedScalarArray {
    TypedScalarArray::Double(vec![0.0; LEN].into())
}

/// `field(value)record[queueSize=100000]`.
fn request() -> Vec<u8> {
    let of = |name: &str, desc| FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![(name.into(), desc)].into(),
    };
    let held = |name: &str, value| {
        let mut s = PvStructure::new("");
        s.fields.push((name.into(), value));
        PvField::Structure(s)
    };
    let desc = of(
        "record",
        of(
            "_options",
            of("queueSize", FieldDesc::Scalar(ScalarType::UInt)),
        ),
    );
    let queue_size = PvField::Scalar(ScalarValue::UInt(100_000));
    let value = held("record", held("_options", held("queueSize", queue_size)));
    let mut out = define(7, &desc);
    encode_pv_field(&value, &desc, ORDER, &mut out).unwrap();
    out
}

/// A circuit with one channel to [`PV`] and `monitors` MONITOR ops on it that
/// it never starts, so all that is posted stays queued.
async fn client(server: &PvaServer, monitors: u32) -> RawClient {
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let sid = client.create_channel(1, PV).await;
    for ioid in 0..monitors {
        client
            .write(&op_message(Command::Monitor, sid, ioid, INIT, &request()))
            .await;
        let reply = client.next_reply(Command::Monitor).await;
        assert!(reply.status.is_success(), "{:?}", reply.status);
    }
    client
}

/// The monitors of each circuit, those of the circuit with most first.
fn monitors(server: &PvaServer) -> Vec<Vec<MonitorReport>> {
    let mut all: Vec<Vec<MonitorReport>> = server
        .report()
        .peers
        .into_iter()
        .map(|(_, peer)| {
            peer.channels_detail
                .into_iter()
                .flat_map(|c| c.monitors)
                .collect()
        })
        .collect();
    all.sort_by_key(|m| std::cmp::Reverse(m.len()));
    all
}

#[epics_macros_rs::epics_test]
async fn posts_past_the_bound_fold_in_the_queues_of_that_connection() {
    let array = array();
    let pv = SharedPV::new();
    pv.open(array_type(), wrap(&array)).expect("open");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("start");
    let _two = client(&server, 2).await;
    let _one = client(&server, 1).await;

    for _ in 0..POSTS {
        pv.try_post(wrap(&array));
    }

    let report = monitors(&server);
    let [two, one] = &report[..] else {
        panic!("two circuits, not {report:?}");
    };
    for monitor in one.iter().chain(two) {
        assert!(monitor.n_squash > 0, "{report:?}");
    }
    assert!((MOST - 1..=MOST).contains(&one[0].max_queue), "{report:?}");
    let shared = two[0].max_queue + two[1].max_queue;
    assert!((MOST..=MOST + 1).contains(&shared), "{report:?}");
    server.stop();
}

/// Streams what it is given as a source without a queue of its own does.
struct Streaming(Mutex<Vec<mpsc::Receiver<PvField>>>);

impl ChannelSource for Streaming {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(array_type())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        self.0.lock().pop().map(Into::into)
    }
}

#[epics_macros_rs::epics_test]
async fn the_servers_own_queue_is_bounded_as_a_sources_is() {
    let array = array();
    let (posts, streams): (Vec<_>, Vec<_>) = (0..2).map(|_| mpsc::channel(1)).unzip();
    let source = Arc::new(Streaming(Mutex::new(streams)));
    let server = PvaServer::start(source, PvaServerConfig::isolated()).expect("start");
    let _client = client(&server, 2).await;

    let send = async {
        for _ in 0..POSTS {
            for posts in &posts {
                posts.send(wrap(&array)).await.expect("the monitor reads");
            }
        }
        // The last one is out of a channel once there is room for another.
        for posts in &posts {
            drop(posts.reserve().await.expect("the monitor reads"));
        }
    };
    tokio::time::timeout(FACT_BUDGET, send)
        .await
        .expect("the server drains the streams");
    let counted = async {
        loop {
            let report = monitors(&server).remove(0);
            if report
                .iter()
                .all(|m| m.max_queue + m.n_squash as usize >= POSTS)
            {
                return report;
            }
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    };
    let report = tokio::time::timeout(FACT_BUDGET, counted)
        .await
        .expect("every update is counted");
    let shared = report[0].max_queue + report[1].max_queue;
    assert!((MOST..=MOST + 1).contains(&shared), "{report:?}");
    server.stop();
}
