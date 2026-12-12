//! Every INIT pvRequest reaches the source, including one made only of
//! empty structures: `field(value)` selects in its descriptor and takes no
//! value bytes, and pvxs keeps the decoded `Value` (`dataencode.cpp:747-752`)
//! that `request2mask` projects (`pvrequest.cpp:13-70`).

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, MonitorOptions, MonitorStream, OpError, SourceRead,
};
use epics_pva_rs::server_native::{ChannelSource, PvaServer};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;
use tokio::sync::mpsc;

const NAME: &str = "SEL:PV";

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![("severity".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
                },
            ),
        ]
        .into(),
    }
}

fn value(v: f64, severity: i32) -> PvField {
    let mut alarm = PvStructure::new("alarm_t");
    alarm.set("severity", PvField::Scalar(ScalarValue::Int(severity)));
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(v)));
    s.set("alarm", PvField::Structure(alarm));
    PvField::Structure(s)
}

fn leaf<'a>(v: &'a PvField, path: &str) -> &'a PvField {
    path.split('.').fold(v, |at, name| match at {
        PvField::Structure(s) => s.get_field(name).expect(name),
        other => panic!("{name} under a non-structure {other:?}"),
    })
}

#[derive(Debug, PartialEq)]
enum Seen {
    Read(Option<PvField>),
    Subscribe(Option<PvField>, u16),
    Put(Option<PvField>),
}

/// Serves `value(1.0, 3)` and records the request each op hands it.
struct Recording {
    seen: mpsc::UnboundedSender<Seen>,
    updates: Mutex<Option<mpsc::Receiver<PvField>>>,
}

impl ChannelSource for Recording {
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
        Some(value(1.0, 3))
    }
    async fn read_checked(&self, _: AccessChecked, ctx: ChannelContext) -> Option<SourceRead> {
        let _ = self
            .seen
            .send(Seen::Read(ctx.pv_request.as_deref().cloned()));
        Some(SourceRead::from(value(1.0, 3)))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: BitSet,
        _: &PvField,
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        let _ = self
            .seen
            .send(Seen::Put(ctx.pv_request.as_deref().cloned()));
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_checked_opts(
        &self,
        _: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> Option<MonitorStream<PvField>> {
        let _ = self.seen.send(Seen::Subscribe(
            ctx.pv_request.as_deref().cloned(),
            opts.dbe,
        ));
        self.updates.lock().take().map(MonitorStream::Channel)
    }
}

struct Fixture {
    _server: PvaServer,
    client: epics_pva_rs::client_native::context::PvaClient,
    seen: mpsc::UnboundedReceiver<Seen>,
    post: mpsc::Sender<PvField>,
}

fn fixture() -> Fixture {
    let (seen_tx, seen) = mpsc::unbounded_channel();
    let (post, updates) = mpsc::channel(4);
    let server = PvaServer::isolated(Arc::new(Recording {
        seen: seen_tx,
        updates: Mutex::new(Some(updates)),
    }))
    .expect("isolated test server must start");
    let client = server.client_config();
    Fixture {
        _server: server,
        client,
        seen,
        post,
    }
}

async fn next(rx: &mut mpsc::UnboundedReceiver<Seen>) -> Seen {
    tokio::time::timeout(FACT_BUDGET, rx.recv())
        .await
        .expect("the source saw nothing more")
        .expect("source gone")
}

fn request(text: &str) -> PvField {
    PvRequestExpr::parse(text).unwrap().to_pv_field()
}

async fn get(f: &mut Fixture, text: &str) -> PvField {
    let read = f
        .client
        .pvget_pv_field_with_request_value_marked(NAME, &request(text))
        .await
        .expect("get");
    assert_eq!(next(&mut f.seen).await, Seen::Read(Some(request(text))));
    read.value
}

/// The value of the update after the seed, under the request `text`: the
/// source posts `value(2.0, 7)` once the seed is in.
async fn monitor_update(f: &mut Fixture, text: &str) -> PvField {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let expr = PvRequestExpr::parse(text).unwrap();
    let client = f.client.clone();
    let monitor = tokio::spawn(async move {
        client
            .pvmonitor_events(NAME, Some(&expr), MonitorEventMask::default(), move |e| {
                if let MonitorEvent::Data { value, .. } = e {
                    let _ = tx.send(value.clone());
                }
            })
            .await
    });
    let data = async |rx: &mut mpsc::UnboundedReceiver<PvField>| {
        tokio::time::timeout(FACT_BUDGET, rx.recv())
            .await
            .expect("no monitor update")
            .expect("monitor ended")
    };
    let seed = data(&mut rx).await;
    assert_eq!(
        leaf(&seed, "value"),
        &PvField::Scalar(ScalarValue::Double(1.0))
    );
    f.post.send(value(2.0, 7)).await.unwrap();
    let update = data(&mut rx).await;
    monitor.abort();
    update
}

/// `field(value)` reaches the source on a GET and a MONITOR, and the reply
/// carries `value` alone.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_selection_of_empty_structures_reaches_the_source() {
    let mut f = fixture();
    let got = get(&mut f, "field(value)").await;
    assert_eq!(
        leaf(&got, "value"),
        &PvField::Scalar(ScalarValue::Double(1.0))
    );
    assert_eq!(
        leaf(&got, "alarm.severity"),
        &PvField::Scalar(ScalarValue::Int(0))
    );

    let update = monitor_update(&mut f, "field(value)").await;
    assert_eq!(
        next(&mut f.seen).await,
        Seen::Subscribe(Some(request("field(value)")), 5)
    );
    assert_eq!(
        leaf(&update, "value"),
        &PvField::Scalar(ScalarValue::Double(2.0))
    );
    assert_eq!(
        leaf(&update, "alarm.severity"),
        &PvField::Scalar(ScalarValue::Int(0))
    );
}

/// An empty `field()` selects every field, on a GET and a MONITOR.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_empty_field_selection_selects_everything() {
    let mut f = fixture();
    let got = get(&mut f, "field()").await;
    assert_eq!(
        leaf(&got, "alarm.severity"),
        &PvField::Scalar(ScalarValue::Int(3))
    );

    let update = monitor_update(&mut f, "field()").await;
    assert_eq!(
        next(&mut f.seen).await,
        Seen::Subscribe(Some(request("field()")), 5)
    );
    assert_eq!(
        leaf(&update, "value"),
        &PvField::Scalar(ScalarValue::Double(2.0))
    );
    assert_eq!(
        leaf(&update, "alarm.severity"),
        &PvField::Scalar(ScalarValue::Int(7))
    );
}

/// A request's `record._options` still parse: `DBE=ALARM` is the monitor's
/// event class.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn record_options_still_parse() {
    let mut f = fixture();
    let text = "field(value)record[DBE=ALARM]";
    monitor_update(&mut f, text).await;
    assert_eq!(
        next(&mut f.seen).await,
        Seen::Subscribe(Some(request(text)), 4)
    );
}

/// Every PUT of one op hands the source the op's INIT pvRequest, not only
/// the first.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn every_put_of_an_op_carries_its_init_request() {
    let mut f = fixture();
    let text = "record[process=true]field(value)";
    let mut session = f
        .client
        .pvput_open(NAME, Some(&request(text)))
        .await
        .expect("put op");
    let mut changed = BitSet::new();
    changed.set(1);
    for v in [2.0, 3.0] {
        session.put(&value(v, 0), &changed).await.expect("put");
        assert_eq!(next(&mut f.seen).await, Seen::Put(Some(request(text))));
    }
}
