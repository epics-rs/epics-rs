//! A member whose own name holds a dot (a column `X:Y.VAL` of a table) is read,
//! written, requested, posted and linked to like any other, also beside a
//! structure member whose member the same text could name.
#![cfg(feature = "client")]

use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{sleep, timeout};
use epics_base_rs::server::database::LinkSerial;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask, PutLeaf};
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvalink::{LinkDirection, PvaLink, PvaLinkConfig};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, Value};
use epics_pva_rs::server_native::{SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

use crate::a_pv_s_end_ends_its_channels::{Driver, Serving};

pub(crate) const PV: &str = "DOTTED";
const INT: FieldDesc = FieldDesc::Scalar(ScalarType::Int);

fn desc<const N: usize>(members: [(&str, FieldDesc); N]) -> FieldDesc {
    let fields: Vec<_> = members.map(|(n, t)| (n.to_string(), t)).into();
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: fields.into(),
    }
}

fn val<const N: usize>(members: [(&str, PvField); N]) -> PvField {
    PvField::Structure(PvStructure {
        struct_id: String::new(),
        fields: members.map(|(n, v)| (n.to_string(), v)).into(),
    })
}

fn int(x: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(x))
}

fn bits(marks: &[usize]) -> BitSet {
    let mut set = BitSet::new();
    marks.iter().for_each(|bit| set.set(*bit));
    set
}

fn table() -> FieldDesc {
    let value = desc([("X:Y.VAL", INT), ("n", INT)]);
    desc([("value", value), ("k", INT)])
}

fn rows(xy: i32, n: i32, k: i32) -> PvField {
    let value = val([("X:Y.VAL", int(xy)), ("n", int(n))]);
    val([("value", value), ("k", int(k))])
}

pub(crate) struct Scene {
    pub(crate) pv: SharedPV,
    pub(crate) client: PvaClient,
    _server: Serving,
}

fn serve(driver: Driver, desc: &FieldDesc, start: &PvField) -> Scene {
    let pv = SharedPV::build_mailbox();
    pv.open(desc.clone(), start.clone()).expect("open");
    serve_pv(driver, pv)
}

pub(crate) fn serve_pv(driver: Driver, pv: SharedPV) -> Scene {
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = driver.serve_source(Arc::new(source));
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    Scene {
        pv,
        client,
        _server: server,
    }
}

impl Scene {
    fn holds(&self) -> PvField {
        self.pv.current().expect("open")
    }
}

/// What a monitor gives: the first value, then one per post of the member
/// at a bit.
async fn monitored<const N: usize>(scene: &Scene, posts: [(usize, PvField); N]) -> Vec<PvField> {
    let (tx, mut updates) = mpsc::unbounded_channel();
    let mask = MonitorEventMask::default();
    let monitor = scene.client.pvmonitor_events(PV, None, mask, move |event| {
        if let MonitorEvent::Data { value, .. } = event {
            let _ = tx.send(value);
        }
    });
    let ops = async {
        let mut seen = vec![updates.recv().await.expect("first")];
        for (bit, value) in posts {
            scene.pv.post_delta(&bits(&[bit]), &value).expect("post");
            seen.push(updates.recv().await.expect("update"));
        }
        seen
    };
    timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("the monitor ended: {end:?}"),
            seen = ops => seen,
        }
    })
    .await
    .expect("an update came")
}

#[epics_macros_rs::epics_test]
async fn a_put_by_name_writes_it() {
    let flat = desc([("a.b", INT), ("c", INT)]);
    let flat_val = |ab, c| val([("a.b", int(ab)), ("c", int(c))]);
    let cases = [
        ("a.b", flat, flat_val(1, 2), flat_val(7, 2)),
        ("value.X:Y.VAL", table(), rows(1, 2, 3), rows(7, 2, 3)),
    ];
    for (path, desc, start, written) in cases {
        let scene = || serve(Driver::Blocking, &desc, &start);

        let typed = scene();
        let leaf = [(path.to_string(), PutLeaf::Typed(int(7)))];
        let put = typed.client.pvput_fields_typed(PV, &leaf, None).await;
        put.unwrap_or_else(|e| panic!("typed {path}: {e}"));
        assert_eq!(typed.holds(), written, "typed {path}");

        let text = scene();
        let put = text.client.pvput_field(PV, path, "7").await;
        put.unwrap_or_else(|e| panic!("text {path}: {e}"));
        assert_eq!(text.holds(), written, "text {path}");

        let args = scene();
        let arg = [format!("{path}=7")];
        let put = args.client.pvput_args(PV, &arg, None).await;
        put.unwrap_or_else(|e| panic!("args {path}: {e}"));
        assert_eq!(args.holds(), written, "args {path}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_put_of_the_whole_value_writes_it() {
    let scene = serve(Driver::Blocking, &table(), &rows(1, 2, 3));
    let put = scene.client.pvput_pv_field(PV, &rows(7, 8, 9)).await;
    put.expect("put");
    assert_eq!(scene.holds(), rows(7, 8, 3));
}

#[epics_macros_rs::epics_test]
async fn a_request_for_it_selects_it() {
    let flat = desc([("a.b", INT), ("c", INT), ("d", INT)]);
    let three = |ab, c, d| val([("a.b", int(ab)), ("c", int(c)), ("d", int(d))]);
    let start = three(1, 2, 3);
    // A member that is not selected is given as nothing.
    let parsed = |text| PvRequestExpr::parse(text).expect(text);
    let column = PvRequestExpr {
        fields: vec!["value.X:Y.VAL".to_string()],
        ..Default::default()
    };
    let cases = [
        (parsed("field(a.b)"), &flat, &start, three(1, 0, 0)),
        (parsed("field(a.b,c)"), &flat, &start, three(1, 2, 0)),
        (column, &table(), &rows(1, 2, 3), rows(1, 0, 0)),
    ];
    for (request, desc, start, selected) in cases {
        let scene = serve(Driver::Blocking, desc, start);
        let got = scene.client.pvget_with_request(PV, &request).await;
        assert_eq!(got.expect("get"), selected, "{request:?}");
    }
}

#[epics_macros_rs::epics_test]
async fn a_post_of_it_alone_reaches_a_monitor() {
    for &driver in Driver::ALL {
        let scene = serve(driver, &table(), &rows(1, 2, 3));
        let seen = monitored(&scene, [(2, rows(7, 0, 0)), (4, rows(0, 0, 9))]);
        let all = [rows(1, 2, 3), rows(7, 2, 3), rows(7, 2, 9)];
        assert_eq!(seen.await, all, "{driver:?}");
    }
}

/// A type, the bits of its `a.b` and `a { b }`, and its value with these two.
type BothSpellings = (FieldDesc, [usize; 2], fn(i32, i32) -> PvField);

/// In both orders.
fn both_spellings() -> [BothSpellings; 2] {
    let a = || desc([("b", INT)]);
    [
        (
            desc([("a.b", INT), ("a", a()), ("c", INT)]),
            [1, 3],
            |dotted, nested| {
                let a = val([("b", int(nested))]);
                val([("a.b", int(dotted)), ("a", a), ("c", int(0))])
            },
        ),
        (
            desc([("a", a()), ("a.b", INT), ("c", INT)]),
            [3, 2],
            |dotted, nested| {
                let a = val([("b", int(nested))]);
                val([("a", a), ("a.b", int(dotted)), ("c", int(0))])
            },
        ),
    ]
}

/// Text names the member of `a`, as before; bits name either.
#[epics_macros_rs::epics_test]
async fn a_put_beside_its_other_spelling_writes_the_one_meant() {
    for (desc, [dotted, nested], value) in both_spellings() {
        let scene = serve(Driver::Blocking, &desc, &value(1, 2));
        let put = scene.client.pvput_field(PV, "a.b", "7").await;
        put.expect("text");
        assert_eq!(scene.holds(), value(1, 7));

        let steps = [
            (dotted, value(8, 0), value(8, 7)),
            (nested, value(0, 9), value(8, 9)),
        ];
        for (bit, sent, held) in steps {
            let op = scene.client.pvput_begin(PV, None, false).await;
            let put = op.expect("INIT").commit(&sent, &bits(&[bit])).await;
            put.expect("bits");
            assert_eq!(scene.holds(), held);
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_post_beside_its_other_spelling_marks_the_one_posted() {
    for &driver in Driver::ALL {
        for (desc, [dotted, nested], value) in both_spellings() {
            let scene = serve(driver, &desc, &value(1, 2));
            let seen = monitored(&scene, [(dotted, value(7, 0)), (nested, value(0, 8))]);
            let all = [value(1, 2), value(7, 2), value(7, 8)];
            assert_eq!(seen.await, all, "{driver:?}");

            for bit in [dotted, nested] {
                let pv = SharedPV::build_mailbox();
                pv.open_value(Value::create_from(desc.clone()))
                    .expect("open");
                pv.post_delta(&bits(&[bit]), &value(7, 8)).expect("post");
                let scene = serve_pv(driver, pv);
                let read = scene.client.pvget_marked(PV).await.expect("GET");
                assert_eq!(read.marked, Some(bits(&[bit])), "{driver:?}");
            }
        }
    }
}

async fn link(scene: &Scene, field: &str, direction: LinkDirection) -> Arc<PvaLink> {
    let config = PvaLinkConfig {
        field: field.into(),
        ..PvaLinkConfig::defaults_for(PV, direction)
    };
    let link = PvaLink::open(config, scene.client.clone()).await;
    let link = Arc::new(link.expect("link"));
    let connected = async {
        while !link.is_connected() {
            sleep(Duration::from_millis(5)).await;
        }
    };
    timeout(FACT_BUDGET, connected).await.expect("connected");
    link
}

#[epics_macros_rs::epics_test]
async fn an_input_link_reads_it() {
    let scene = serve(Driver::Blocking, &table(), &rows(1, 2, 3));
    let link = link(&scene, "value.X:Y.VAL", LinkDirection::Inp).await;
    assert_eq!(link.read().await.expect("read"), int(1));
}

#[epics_macros_rs::epics_test]
async fn an_output_link_writes_it() {
    let scene = serve(Driver::Blocking, &table(), &rows(1, 2, 3));
    let out = link(&scene, "value.X:Y.VAL", LinkDirection::Out).await;
    let put = out.write_with_block(LinkSerial::new(), "7", true).await;
    put.expect("scalar");
    assert_eq!(scene.holds(), rows(7, 2, 3));
}

#[epics_macros_rs::epics_test]
async fn an_output_link_writes_a_structure_that_has_it() {
    let scene = serve(Driver::Blocking, &table(), &rows(1, 2, 3));
    let out = link(&scene, "", LinkDirection::Out).await;
    let columns = val([("X:Y.VAL", int(8)), ("n", int(9))]);
    let put = out.write_pv_field_with_block(LinkSerial::new(), &columns, true);
    put.await.expect("structure");
    assert_eq!(scene.holds(), rows(8, 9, 3));
}

#[epics_macros_rs::epics_test]
async fn an_output_link_beside_its_other_spelling_writes_both() {
    for (desc, _, value) in both_spellings() {
        let scene = serve(Driver::Blocking, &desc, &value(1, 2));
        let out = link(&scene, "", LinkDirection::Out).await;
        let whole = value(7, 8);
        let put = out.write_pv_field_with_block(LinkSerial::new(), &whole, true);
        put.await.expect("structure");
        assert_eq!(scene.holds(), value(7, 8));
    }
}

/// The field a link names is one member, not a text its value's name is joined
/// to: `a.b.value` is also `b.value` of `a`.
#[epics_macros_rs::epics_test]
async fn a_link_to_a_structure_beside_its_other_spelling_keeps_to_it() {
    let (a, ab) = (desc([("b.value", INT)]), desc([("value", INT)]));
    let desc = desc([("a", a), ("a.b", ab)]);
    let value = |nested, dotted| {
        let a = val([("b.value", int(nested))]);
        val([("a", a), ("a.b", val([("value", int(dotted))]))])
    };
    let scene = serve(Driver::Blocking, &desc, &value(1, 2));
    let out = link(&scene, "a.b", LinkDirection::Out).await;
    let put = out.write_with_block(LinkSerial::new(), "7", true).await;
    put.expect("put");
    assert_eq!(scene.holds(), value(1, 7));

    let inp = link(&scene, "a.b", LinkDirection::Inp).await;
    assert_eq!(inp.read().await.expect("read"), int(7));
}

#[epics_macros_rs::epics_test]
async fn a_link_to_it_puts_and_reads_its_own_type() {
    let string = |s: &str| PvField::Scalar(ScalarValue::String(s.into()));
    let bytes = |b: &[u8]| PvField::scalar_array_ubyte(b.to_vec());
    let cases = [
        (string("before"), string("seven")),
        (bytes(b"before"), bytes(b"seven")),
        (bytes(b"before"), bytes(b"")),
    ];
    for (start, sent) in cases {
        let desc = desc([("X:Y.VAL", start.descriptor()), ("n", INT)]);
        let value = |v: &PvField| val([("X:Y.VAL", v.clone()), ("n", int(1))]);
        let scene = serve(Driver::Blocking, &desc, &value(&start));
        let out = link(&scene, "X:Y.VAL", LinkDirection::Out).await;
        let put = out.write_pv_field_with_block(LinkSerial::new(), &sent, true);
        put.await.expect("put");
        assert_eq!(scene.holds(), value(&sent));

        let inp = link(&scene, "X:Y.VAL", LinkDirection::Inp).await;
        assert_eq!(inp.read().await.expect("read"), sent);
    }
}
