//! A source's `open_put` target receives every PUT on its op, each with the
//! leaves the client marked, and is dropped when the client destroys the op
//! or its channel. A source that opens none takes each PUT through
//! `put_delta_checked`, as before.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use tokio::sync::mpsc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::context::{CacheAction, PvaClient};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{AccessChecked, ChannelContext, OpError};
use epics_pva_rs::server_native::{
    ChannelSource, MonitorStream, PutSink, PvaServer, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;

const NAME: &str = "PS:SINK";

/// `value` is bit 1; `alarm` bit 2 with `severity` 3, `status` 4.
fn desc() -> FieldDesc {
    let int = || FieldDesc::Scalar(ScalarType::Int);
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![("severity".into(), int()), ("status".into(), int())].into(),
                },
            ),
        ]
        .into(),
    }
}

fn value(v: f64, severity: i32) -> PvField {
    let mut alarm = PvStructure::new("alarm_t");
    alarm.fields.push((
        "severity".into(),
        PvField::Scalar(ScalarValue::Int(severity)),
    ));
    alarm
        .fields
        .push(("status".into(), PvField::Scalar(ScalarValue::Int(0))));
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    s.fields.push(("alarm".into(), PvField::Structure(alarm)));
    PvField::Structure(s)
}

fn leaf<'a>(v: &'a PvField, path: &str) -> &'a PvField {
    path.split('.').fold(v, |v, name| match v {
        PvField::Structure(s) => s.get_field(name).unwrap_or_else(|| panic!("no {name}")),
        other => panic!("not a structure: {other:?}"),
    })
}

fn bits(b: &[usize]) -> BitSet {
    let mut bs = BitSet::new();
    b.iter().for_each(|&i| bs.set(i));
    bs
}

#[derive(Debug)]
enum Event {
    Opened(Option<PvField>),
    Put(Vec<usize>, PvField),
    SourcePut,
    Dropped,
}

struct SinkSource {
    events: mpsc::UnboundedSender<Event>,
    refuse: bool,
}

struct RecordingSink(mpsc::UnboundedSender<Event>);

impl PutSink for RecordingSink {
    fn put<'a>(
        &'a mut self,
        checked: AccessChecked,
        changed: BitSet,
        delta: &'a PvField,
        _ctx: ChannelContext,
    ) -> std::pin::Pin<Box<dyn std::future::Future<Output = Result<(), OpError>> + Send + 'a>> {
        assert!(checked.allows_write());
        let _ = self
            .0
            .send(Event::Put(changed.iter().collect(), delta.clone()));
        Box::pin(async { Ok(()) })
    }
}

impl Drop for RecordingSink {
    fn drop(&mut self) {
        let _ = self.0.send(Event::Dropped);
    }
}

impl ChannelSource for SinkSource {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![NAME.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == NAME.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(value(0.0, 0))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        let _ = self.events.send(Event::SourcePut);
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
        _checked: AccessChecked,
        desc_in: Arc<FieldDesc>,
        ctx: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        assert_eq!(*desc_in, desc());
        let _ = self.events.send(Event::Opened(ctx.pv_request));
        if self.refuse {
            return Err(OpError::failed("no PUT here"));
        }
        Ok(Some(Box::new(RecordingSink(self.events.clone()))))
    }
}

fn sink_server(refuse: bool) -> (PvaServer, PvaClient, mpsc::UnboundedReceiver<Event>) {
    let (events, rx) = mpsc::unbounded_channel();
    let server = PvaServer::isolated(Arc::new(SinkSource { events, refuse }))
        .expect("isolated test server must start");
    let client = server.client_config();
    (server, client, rx)
}

async fn next(rx: &mut mpsc::UnboundedReceiver<Event>) -> Event {
    tokio::time::timeout(FACT_BUDGET, rx.recv())
        .await
        .expect("the source saw nothing more")
        .expect("source gone")
}

/// A pvRequest carrying a value (the server keeps an all-empty one as
/// `None`): `record._options.process = "true"`.
fn request() -> PvField {
    let mut options = PvStructure::new("");
    options.fields.push((
        "process".into(),
        PvField::Scalar(ScalarValue::String("true".into())),
    ));
    let mut record = PvStructure::new("");
    record
        .fields
        .push(("_options".into(), PvField::Structure(options)));
    let mut r = PvStructure::new("");
    r.fields.push(("record".into(), PvField::Structure(record)));
    PvField::Structure(r)
}

/// One sink takes every PUT of the op, each with exactly the leaves the
/// client marked, and goes when the client destroys the op.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn one_sink_takes_every_put_of_its_op_and_goes_with_it() {
    let (_server, client, mut rx) = sink_server(false);
    let mut session = client.pvput_open(NAME, Some(&request())).await.unwrap();
    match next(&mut rx).await {
        Event::Opened(req) => assert_eq!(req, Some(request())),
        other => panic!("expected the open first, got {other:?}"),
    }
    for v in [1.0, 2.0, 3.0] {
        session.put(&value(v, 0), &bits(&[1])).await.unwrap();
        match next(&mut rx).await {
            Event::Put(changed, delta) => {
                assert_eq!(changed, vec![1]);
                assert_eq!(
                    *leaf(&delta, "value"),
                    PvField::Scalar(ScalarValue::Double(v))
                );
            }
            other => panic!("expected a put, got {other:?}"),
        }
    }
    session.put(&value(0.0, 2), &bits(&[3])).await.unwrap();
    match next(&mut rx).await {
        Event::Put(changed, delta) => {
            assert_eq!(changed, vec![3]);
            assert_eq!(
                *leaf(&delta, "alarm.severity"),
                PvField::Scalar(ScalarValue::Int(2))
            );
        }
        other => panic!("expected a put, got {other:?}"),
    }
    drop(session);
    assert!(matches!(next(&mut rx).await, Event::Dropped));
}

/// Destroying the channel drops the sink of the op still open on it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_destroyed_channel_drops_its_ops_sink() {
    let (_server, client, mut rx) = sink_server(false);
    let mut session = client.pvput_open(NAME, None).await.unwrap();
    assert!(matches!(next(&mut rx).await, Event::Opened(None)));
    session.put(&value(1.0, 0), &bits(&[1])).await.unwrap();
    assert!(matches!(next(&mut rx).await, Event::Put(..)));
    client
        .cache_clear_action(NAME, CacheAction::Disconnect)
        .await;
    assert!(matches!(next(&mut rx).await, Event::Dropped));
    drop(session);
}

/// A refused open answers the INIT with the refusal.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_open_answers_the_init() {
    let (_server, client, mut rx) = sink_server(true);
    let got = client.pvput_open(NAME, None).await;
    assert!(
        matches!(&got, Err(PvaError::RemoteError(s)) if s.message() == Some("no PUT here")),
        "{got:?}"
    );
    assert!(matches!(next(&mut rx).await, Event::Opened(None)));
}

/// A source that opens no sink takes each PUT of a held-open op through
/// `put_delta_checked`, which merges it into the stored value.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn without_a_sink_each_put_merges_as_before() {
    let pv = SharedPV::build_mailbox();
    pv.open(desc(), value(0.0, 0)).unwrap();
    let source = SharedSource::new();
    source.add(NAME, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = server.client_config();

    let mut session = client.pvput_open(NAME, None).await.unwrap();
    session.put(&value(5.0, 0), &bits(&[1])).await.unwrap();
    let got = client.pvget(NAME).await.unwrap();
    assert_eq!(
        *leaf(&got, "value"),
        PvField::Scalar(ScalarValue::Double(5.0))
    );
    session.put(&value(0.0, 2), &bits(&[3])).await.unwrap();
    let got = client.pvget(NAME).await.unwrap();
    assert_eq!(
        *leaf(&got, "value"),
        PvField::Scalar(ScalarValue::Double(5.0))
    );
    assert_eq!(
        *leaf(&got, "alarm.severity"),
        PvField::Scalar(ScalarValue::Int(2))
    );
}
