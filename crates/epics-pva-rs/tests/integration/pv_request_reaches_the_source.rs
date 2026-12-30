//! Every INIT pvRequest reaches the source, including one made only of
//! empty structures: `field(value)` selects in its descriptor and takes no
//! value bytes, and pvxs keeps the decoded `Value` (`dataencode.cpp:747-752`)
//! that `request2mask` projects (`pvrequest.cpp:13-70`).

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, UnionItem, VariantValue,
};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, MonitorOptions, MonitorStream, OpError, SourceRead,
};
use epics_pva_rs::server_native::{ChannelSource, PvaServer};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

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
    Rpc(Option<PvField>),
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
    async fn rpc_checked(
        &self,
        _: AccessChecked,
        desc: FieldDesc,
        arg: PvField,
        ctx: ChannelContext,
    ) -> Result<RpcReply, OpError> {
        let _ = self
            .seen
            .send(Seen::Rpc(ctx.pv_request.as_deref().cloned()));
        Ok((desc, arg).into())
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

fn scalar(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

fn text(v: &str) -> PvField {
    PvField::Scalar(ScalarValue::String(v.into()))
}

/// `field()` with one member more.
fn request_with(name: &str, member: PvField) -> PvField {
    let mut req = PvStructure::new("");
    req.set("field", PvField::Structure(PvStructure::new("")));
    req.set(name, member);
    PvField::Structure(req)
}

fn union(selector: i32, name: &str, value: PvField) -> PvField {
    PvField::Union {
        selector,
        variant_name: name.into(),
        value: Box::new(value),
    }
}

fn unions<const N: usize>(items: [Option<(i32, &str, PvField)>; N]) -> PvField {
    let item = |(selector, name, value): (i32, &str, PvField)| UnionItem {
        selector,
        variant_name: name.into(),
        value,
    };
    PvField::UnionArray(items.map(|i| i.map(item)).into())
}

/// The request the source saw from one op of each kind under `req`, or why
/// the op failed.
async fn every_op(
    f: &mut Fixture,
    req: &PvField,
) -> [(&'static str, Result<Option<PvField>, PvaError>); 4] {
    let get = match f.client.pvget_pv_field_with_request_value(NAME, req).await {
        Ok(_) => Ok(next(&mut f.seen).await),
        Err(e) => Err(e),
    };
    let put = match f.client.pvput_open(NAME, Some(req)).await {
        Ok(mut session) => {
            let mut changed = BitSet::new();
            changed.set(1);
            session.put(&value(2.0, 0), &changed).await.expect("put");
            Ok(next(&mut f.seen).await)
        }
        Err(e) => Err(e),
    };
    let (arg_desc, arg) = (FieldDesc::Scalar(ScalarType::Int), scalar(1));
    let rpc = f
        .client
        .pvrpc_with_request_value(NAME, req, &arg_desc, &arg, FACT_BUDGET);
    let rpc = match rpc.await {
        Ok(_) => Ok(next(&mut f.seen).await),
        Err(e) => Err(e),
    };
    let monitor =
        f.client
            .pvmonitor_raw_frames_handle_with_request(NAME, req.clone(), |_, _, _| {}, |_| {});
    let monitor = match monitor.await {
        Ok(_held) => Ok(next(&mut f.seen).await),
        Err(e) => Err(e),
    };
    let request_of = |seen| match seen {
        Seen::Read(r) | Seen::Put(r) | Seen::Rpc(r) | Seen::Subscribe(r, _) => r,
    };
    [
        ("get", get),
        ("put", put),
        ("rpc", rpc),
        ("monitor", monitor),
    ]
    .map(|(op, seen)| (op, seen.map(request_of)))
}

/// A union in a request names the member it holds, whichever that is, and
/// the source sees that member and its value.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_union_in_a_request_reaches_the_source_with_its_member() {
    for (sent, seen) in [
        (union(0, "a", scalar(1)), union(0, "a", scalar(1))),
        (union(1, "b", text("x")), union(0, "b", text("x"))),
        (
            unions([
                Some((2, "c", scalar(3))),
                None,
                Some((0, "a", text("x"))),
                Some((2, "c", scalar(4))),
            ]),
            unions([
                Some((1, "c", scalar(3))),
                None,
                Some((0, "a", text("x"))),
                Some((1, "c", scalar(4))),
            ]),
        ),
        (
            unions([None, None]),
            PvField::VariantArray(vec![None, None]),
        ),
    ] {
        let mut f = fixture();
        let want = Some(request_with("pick", seen));
        for (op, seen) in every_op(&mut f, &request_with("pick", sent.clone())).await {
            assert_eq!(seen.expect(op), want, "{op}");
        }
    }
}

/// A request that no one type describes is refused at every kind of op, with
/// the member and what it holds.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_request_that_contradicts_itself_is_refused() {
    let mut f = fixture();
    for (member, reason) in [
        (
            PvField::ScalarArray(vec![ScalarValue::Int(1), ScalarValue::String("x".into())]),
            "in `pick`, one place holds both int[] and string[]",
        ),
        (
            unions([Some((1, "b", scalar(1))), Some((1, "c", scalar(1)))]),
            "in `pick`, union selector 1 stands for both `b` and `c`",
        ),
        (
            unions([Some((1, "b", scalar(1))), Some((1, "b", text("x")))]),
            "in `pick`, in `b`, one place holds both int and string",
        ),
        (
            PvField::Variant(Box::new(VariantValue {
                desc: Some(FieldDesc::Scalar(ScalarType::Int)),
                value: text("x"),
            })),
            "in field 'pick'",
        ),
    ] {
        for (op, seen) in every_op(&mut f, &request_with("pick", member)).await {
            assert!(
                matches!(&seen, Err(PvaError::InvalidValue(e)) if e.contains(reason)),
                "{op}, expected {reason:?}: {seen:?}"
            );
        }
    }
    assert!(f.seen.try_recv().is_err());
}

/// The timeout of `pvrpc_with_request_value` limits connecting too: the peer
/// takes the connection and says nothing.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_rpc_timeout_of_its_own_covers_connecting() {
    let silent = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let client = epics_pva_rs::client_native::context::PvaClient::builder()
        .server_addr(silent.local_addr().unwrap())
        .timeout(FACT_BUDGET * 4)
        .build();
    let request = request("field()");
    let call = client.pvrpc_with_request_value(
        NAME,
        &request,
        &FieldDesc::Scalar(ScalarType::Int),
        &PvField::Scalar(ScalarValue::Int(1)),
        Duration::from_millis(200),
    );
    let ended = tokio::time::timeout(FACT_BUDGET, call)
        .await
        .expect("the call outlived its own timeout");
    assert!(matches!(ended, Err(PvaError::Timeout)), "{ended:?}");
}
