//! Two-phase PUT (`PvaClient::pvput_begin` / `PutOp::commit`) against an
//! in-process `SharedPV`: the readback rides the put's own op, the DATA
//! phase writes the delta, an abandoned op is destroyed, and a circuit
//! lost between the phases surfaces as `Disconnected` rather than being
//! re-queued (pvxs `clientget.cpp:380-404`, non-autoExec), and
//! `PutOp::send` returns before the completion `PutSent::wait` awaits.
#![cfg(all(feature = "client", tokio_backend))]

use std::collections::HashMap;
use std::pin::pin;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::sync::Notify;
use epics_base_rs::server::record::{FieldDesc as RecordField, ProcessOutcome, Record};
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_pva_rs::client_native::ops_v2::{MonitorConnEvent, PutLeaf};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pv_request::{PvRequestBuilder, PvRequestExpr};
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

use crate::served_client::client_of;

const T: Duration = Duration::from_secs(5);

fn mailbox(initial: f64) -> (SharedPV, FieldDesc) {
    let desc = NTScalar::new(ScalarType::Double).build();
    let pv = SharedPV::build_mailbox();
    let mut value = epics_pva_rs::pvdata::encode::default_value_for(&desc);
    set_value(&mut value, initial);
    pv.open(desc.clone(), value).unwrap();
    (pv, desc)
}

fn set_value(v: &mut PvField, x: f64) {
    match v {
        PvField::Structure(s) => {
            let slot = s.fields.iter_mut().find(|(n, _)| n == "value").unwrap();
            slot.1 = PvField::Scalar(ScalarValue::Double(x));
        }
        other => panic!("not a structure: {other:?}"),
    }
}

fn value_of(v: &PvField) -> f64 {
    match v {
        PvField::Structure(s) => match s.fields.iter().find(|(n, _)| n == "value") {
            Some((_, PvField::Scalar(ScalarValue::Double(x)))) => *x,
            other => panic!("no double value: {other:?}"),
        },
        other => panic!("not a structure: {other:?}"),
    }
}

async fn next_conn_event(
    rx: &mut epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<MonitorConnEvent>,
) -> MonitorConnEvent {
    tokio::time::timeout(Duration::from_secs(10), rx.recv())
        .await
        .expect("timed out waiting for a connection event")
        .expect("the connection-event channel closed")
}

fn serve(pv: SharedPV) -> PvaServer {
    let source = SharedSource::new();
    source.add("TP:VAL", pv);
    PvaServer::isolated(Arc::new(source)).expect("isolated test server must start")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn fetch_present_reads_back_on_the_put_op_and_commit_writes_the_delta() {
    let (pv, desc) = mailbox(1.5);
    let server = serve(pv.clone());
    let client = server.client_config();

    let mut op = tokio::time::timeout(T, client.pvput_begin("TP:VAL", None, true))
        .await
        .expect("timeout")
        .expect("begin");
    assert_eq!(**op.introspection(), desc);
    let (present, marks) = op.take_present().expect("readback present");
    assert_eq!(value_of(&present), 1.5);
    assert!(marks.get(0) || marks.get(desc.bit_for_path("value").unwrap()));
    assert!(op.take_present().is_none(), "the readback is taken once");

    let mut value = present;
    set_value(&mut value, 2.5);
    let mut changed = epics_pva_rs::proto::BitSet::new();
    changed.set(desc.bit_for_path("value").unwrap());
    tokio::time::timeout(T, op.commit(&value, &changed))
        .await
        .expect("timeout")
        .expect("commit");
    assert_eq!(value_of(&pv.current().unwrap()), 2.5);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn without_fetch_present_there_is_no_readback() {
    let (pv, _) = mailbox(1.5);
    let server = serve(pv.clone());
    let client = server.client_config();

    let req = PvRequestExpr::parse("field(value)").unwrap();
    let mut op = tokio::time::timeout(T, client.pvput_begin("TP:VAL", Some(&req), false))
        .await
        .expect("timeout")
        .expect("begin");
    assert!(op.take_present().is_none());
    tokio::time::timeout(
        T,
        op.commit_fields_typed(&[(
            "value".into(),
            PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(7.0))),
        )]),
    )
    .await
    .expect("timeout")
    .expect("commit");
    assert_eq!(value_of(&pv.current().unwrap()), 7.0);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_abandoned_op_is_destroyed_and_the_channel_stays_usable() {
    let (pv, _) = mailbox(1.5);
    let server = serve(pv.clone());
    let client = server.client_config();

    for round in 0..3 {
        let op = tokio::time::timeout(T, client.pvput_begin("TP:VAL", None, true))
            .await
            .expect("timeout")
            .expect("begin");
        drop(op);
        let op = tokio::time::timeout(T, client.pvput_begin("TP:VAL", None, true))
            .await
            .expect("timeout")
            .expect("begin after drop");
        let x = 10.0 + round as f64;
        tokio::time::timeout(
            T,
            op.commit_fields_typed(&[(
                "value".into(),
                PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(x))),
            )]),
        )
        .await
        .expect("timeout")
        .expect("commit after drop");
        assert_eq!(value_of(&pv.current().unwrap()), x);
    }
}

/// The circuit is lost between the phases. `drop(server)` is not the
/// loss itself — the connection task closes the socket asynchronously —
/// so the loss is observed the way a consumer observes it, through a
/// monitor's connection-event stream on the same circuit, before the
/// DATA phase is attempted.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn commit_on_a_lost_circuit_is_disconnected_not_requeued() {
    let (pv, _) = mailbox(1.5);
    let server = serve(pv.clone());
    let client = server.client_config();
    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let _watch = client
        .pvmonitor_handle(
            "TP:VAL",
            |_desc, _value| {},
            move |ev| {
                let _ = tx.send(ev);
            },
        )
        .await
        .expect("monitor must start");
    assert!(matches!(
        next_conn_event(&mut rx).await,
        MonitorConnEvent::Connected { .. }
    ));
    assert!(matches!(
        next_conn_event(&mut rx).await,
        MonitorConnEvent::Initialized { .. }
    ));

    let op = tokio::time::timeout(T, client.pvput_begin("TP:VAL", None, true))
        .await
        .expect("timeout")
        .expect("begin");
    drop(server);
    assert_eq!(
        next_conn_event(&mut rx).await,
        MonitorConnEvent::Disconnected
    );

    let err = tokio::time::timeout(
        T,
        op.commit_fields_typed(&[(
            "value".into(),
            PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(9.0))),
        )]),
    )
    .await
    .expect("commit must fail promptly on a lost circuit")
    .expect_err("commit on a lost circuit");
    assert!(
        matches!(err, PvaError::Disconnected),
        "expected Disconnected, got {err:?}"
    );
    assert_eq!(value_of(&pv.current().unwrap()), 1.5);
}

/// A record whose processing the test ends, by `complete_async_record`.
struct Held {
    processing: Arc<Notify>,
}

impl Record for Held {
    fn record_type(&self) -> &'static str {
        "held"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.processing.notify_one();
        Ok(ProcessOutcome::async_pending())
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(0.0))
    }

    fn put_field(&mut self, name: &str, _: EpicsValue) -> CaResult<()> {
        Err(CaError::FieldNotFound(name.to_string()))
    }

    fn declared_fields(&self) -> &'static [RecordField] {
        static FIELDS: &[RecordField] = &[RecordField::new("VAL", DbFieldType::Double, false)];
        FIELDS
    }
}

/// QSRV completes a `record[block=true]` put once the record has processed,
/// here with its FLNK, which the test holds; `send` must not wait for that.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn send_returns_before_a_block_put_completes() {
    const DB: &str = r#"record(ao, "TP:SLOW") { field(FLNK, "TP:SLOW_D") }"#;
    let limit = FACT_BUDGET / 2;
    let processing = Arc::new(Notify::new());
    let held = Held {
        processing: processing.clone(),
    };
    let ioc = epics_pva_rs::server::PvaServer::builder()
        .record("TP:SLOW_D", held)
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let source = PvDatabaseSource::new(ioc.database().clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = client_of(&server);

    let req = PvRequestBuilder::new()
        .field("value")
        .record("block", true)
        .build();
    let op = tokio::time::timeout(
        limit,
        client.pvput_begin_unbounded("TP:SLOW", Some(&req), false),
    )
    .await
    .expect("timeout")
    .expect("begin");
    let sent = tokio::time::timeout(
        limit,
        op.send_fields_typed(&[(
            "value".into(),
            PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(1.0))),
        )]),
    )
    .await
    .expect("send waits for the held record")
    .expect("send");

    let mut done = pin!(sent.wait());
    tokio::time::timeout(limit, processing.notified())
        .await
        .expect("the put does not process its FLNK");
    // A completion sent by now arrives ahead of this get's reply.
    client.pvget("TP:SLOW").await.expect("get");
    let early = futures_util::poll!(done.as_mut());
    assert!(
        early.is_pending(),
        "completed with its FLNK held: {early:?}"
    );

    let released = ioc.database().complete_async_record("TP:SLOW_D").await;
    released.expect("complete the held record");
    tokio::time::timeout(limit, done)
        .await
        .expect("timeout")
        .expect("wait");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_build_sees_the_readback_on_the_put_op() {
    let (pv, _) = mailbox(1.5);
    let server = serve(pv.clone());
    let client = server.client_config();

    tokio::time::timeout(
        Duration::from_secs(5),
        client.pvput_build("TP:VAL", |v| {
            assert_eq!(value_of(v), 1.5, "builder must see the present value");
            set_value(v, 3.0);
            Ok(())
        }),
    )
    .await
    .expect("timeout")
    .expect("pvput_build");
    assert_eq!(value_of(&pv.current().unwrap()), 3.0);
}
