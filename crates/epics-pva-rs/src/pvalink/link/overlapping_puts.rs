//! Puts of one channel, on a server whose handler awaits: the test picks the
//! order they finish in, and holds a readback while something else writes.

#![cfg(tokio_backend)]

use super::tests::{new_link, taken};
use super::*;

use crate::proto::BitSet;
use crate::pvalink::LinkDirection;
use crate::pvdata::encode::{default_value_for, fill_unmarked_from_prior};
use crate::pvdata::{FieldDesc, PvStructure, ScalarType};
use crate::server_native::source::{
    AccessChecked, ChannelContext, MonitorStream, OpError, SourceRead,
};
use crate::server_native::{ChannelSource, PvaServer};
use std::collections::BTreeSet;

struct Target {
    stored: PvField,
    /// A readback marks every leaf, as a source with no marks of its own.
    marks_all: bool,
    reads: usize,
    /// The readbacks from this one on wait once they have their value.
    held_from: usize,
    /// The readbacks from this one on fail their puts.
    refused_from: usize,
    /// What each put's DATA marked, in the order read.
    puts: Vec<BitSet>,
    /// The puts whose handler may store its DATA.
    let_go: BTreeSet<usize>,
    /// The puts whose handler returned, or was dropped by a DESTROY_REQUEST.
    over: BTreeSet<usize>,
}

struct Source {
    desc: FieldDesc,
    target: Arc<watch::Sender<Target>>,
}

struct Handler<'a>(&'a watch::Sender<Target>, usize);

impl Drop for Handler<'_> {
    fn drop(&mut self) {
        self.0.send_modify(|t| {
            t.over.insert(self.1);
        });
    }
}

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
        vec!["PUTS:PV".into()]
    }

    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }

    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(self.desc.clone())
    }

    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(self.target.borrow().stored.clone())
    }

    async fn read_checked(&self, _: AccessChecked, _: ChannelContext) -> Option<SourceRead> {
        let mut nth = 0;
        let mut read = None;
        self.target.send_modify(|t| {
            nth = t.reads;
            t.reads += 1;
            read = (nth < t.refused_from).then(|| match t.marks_all {
                true => t.stored.clone().into(),
                false => SourceRead::marked(t.stored.clone(), Vec::new()),
            });
        });
        let mut target = self.target.subscribe();
        target.wait_for(|t| nth < t.held_from).await.ok()?;
        read
    }

    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        unreachable!("a link's put is a delta")
    }

    async fn put_delta_checked(
        &self,
        _: AccessChecked,
        desc: Arc<FieldDesc>,
        changed: BitSet,
        delta: &PvField,
        _: ChannelContext,
    ) -> Result<(), OpError> {
        let mut nth = 0;
        self.target.send_modify(|t| {
            nth = t.puts.len();
            t.puts.push(changed.clone());
        });
        let _over = Handler(&self.target, nth);
        let mut target = self.target.subscribe();
        let _ = target.wait_for(|t| t.let_go.contains(&nth)).await;
        self.target.send_modify(|t| {
            t.stored = fill_unmarked_from_prior(&desc, &changed, 0, delta.clone(), &t.stored);
        });
        Ok(())
    }

    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }

    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

struct Puts {
    desc: FieldDesc,
    target: Arc<watch::Sender<Target>>,
    link: Arc<PvaLink>,
    _server: PvaServer,
}

impl Puts {
    fn to(desc: FieldDesc, stored: PvField, marks_all: bool) -> Self {
        let target = Arc::new(watch::Sender::new(Target {
            stored,
            marks_all,
            reads: 0,
            held_from: usize::MAX,
            refused_from: usize::MAX,
            puts: Vec::new(),
            let_go: BTreeSet::new(),
            over: BTreeSet::new(),
        }));
        let server = PvaServer::isolated(Arc::new(Source {
            desc: desc.clone(),
            target: target.clone(),
        }))
        .expect("test PVA server must start");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let config = PvaLinkConfig::defaults_for("PUTS:PV", LinkDirection::Out);
        Self {
            desc,
            target,
            link: Arc::new(PvaLink::for_test_with_client(config, client)),
            _server: server,
        }
    }

    /// A record's fields, the doubles 0.
    fn to_doubles(id: &str, marks_all: bool) -> Self {
        let double = || FieldDesc::Scalar(ScalarType::Double);
        let control = structure("", vec![("minStep", double())]);
        let display = vec![
            ("limitLow", double()),
            ("limitHigh", double()),
            ("description", FieldDesc::Scalar(ScalarType::String)),
            ("units", FieldDesc::Scalar(ScalarType::String)),
        ];
        let desc = structure(
            id,
            vec![
                ("value", double()),
                ("alarm", double()),
                ("timeStamp", double()),
                ("control", control),
                ("display", structure("", display)),
            ],
        );
        let stored = default_value_for(&desc);
        Self::to(desc, stored, marks_all)
    }

    async fn until(&self, what: &str, holds: impl FnMut(&Target) -> bool) {
        let mut target = self.target.subscribe();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, target.wait_for(holds))
            .await
            .unwrap_or_else(|_| panic!("never: {what}"))
            .unwrap();
    }

    async fn until_unanswered(&self, writes: usize) {
        let mut changes = self.link.channel.outbox.changes();
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            while taken(&self.link).len() != writes {
                changes.changed().await.unwrap();
            }
        })
        .await
        .unwrap_or_else(|_| panic!("{:?} unanswered, not {writes}", taken(&self.link)));
    }

    /// A write by a link of its own to `field`, or its forward to `>`.
    async fn write(&self, field: &str, value: impl Into<PvField>) {
        self.write_by(new_link(), field, value).await;
    }

    async fn write_by(&self, link: LinkRef<'_>, field: &str, value: impl Into<PvField>) {
        if field == ">" {
            (self.link.scan_forward(LinkSerial::new(), false).await).unwrap();
            return;
        }
        let config = PvaLinkConfig {
            field: field.into(),
            ..self.link.config().clone()
        };
        (self.link)
            .put_out_field(link, &config, &value.into(), false)
            .await
            .unwrap();
    }

    async fn until_read(&self, puts: usize) {
        self.until("the server reads the put", |t| t.puts.len() == puts)
            .await;
    }

    async fn finish(&self, nth: usize) {
        self.target.send_modify(|t| {
            t.let_go.insert(nth);
        });
        self.until("the put is over", |t| t.over.contains(&nth))
            .await;
    }

    /// The put has writes to send, and sends them no INIT.
    fn assert_waiting(&self, case: &str) {
        let out = self.link.channel.outbox.lock();
        let put = &out.put.as_ref().expect("a put has the write").op;
        assert!(out.going().next().is_some(), "{case}");
        assert!(out.next(put).is_none(), "{case}");
    }

    /// The newest DATA marked `paths` and nothing else.
    fn assert_marked(&self, paths: &[&str], case: &str) {
        let bits: Vec<usize> = (paths.iter())
            .map(|path| self.desc.bit_for_path(path).expect("a field of the type"))
            .collect();
        let marked: Vec<usize> = (self.target.borrow().puts.last().unwrap().iter()).collect();
        assert_eq!(marked, bits, "{paths:?} {case}");
    }

    fn stored(&self, path: &str) -> PvField {
        extract_field(&self.target.borrow().stored, path).clone()
    }

    fn doubles(&self) -> [f64; 4] {
        [
            "value",
            "control.minStep",
            "display.limitLow",
            "display.limitHigh",
        ]
        .map(|path| match self.stored(path) {
            PvField::Scalar(ScalarValue::Double(v)) => v,
            other => panic!("{path} is {other:?}"),
        })
    }
}

fn structure(id: &str, fields: Vec<(&str, FieldDesc)>) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: id.into(),
        fields: (fields.into_iter())
            .map(|(name, desc)| (name.into(), desc))
            .collect(),
    }
}

fn double(value: f64) -> PvField {
    PvField::Scalar(ScalarValue::Double(value))
}

/// What a write to `field` puts: both limits of `display`.
fn doubles(field: &str, value: f64) -> PvField {
    if field != "display" {
        return double(value);
    }
    PvField::Structure(PvStructure {
        struct_id: String::new(),
        fields: vec![
            ("limitLow".into(), double(value)),
            ("limitHigh".into(), double(value)),
        ],
    })
}

const NT_SCALAR: &str = "epics:nt/NTScalar:1.0";
const GROUP: &str = "";

/// Both writes' puts are on the server before either finishes, a replaced
/// one being over by its DESTROY_REQUEST.
async fn both_orders(id: &str, writes: [(&str, f64); 2], want: [f64; 4]) {
    for marks_all in [false, true] {
        for order in [[0, 1], [1, 0]] {
            let case = format!("{id:?} {writes:?}, marks_all={marks_all}, finishing {order:?}");
            let puts = Puts::to_doubles(id, marks_all);
            for (nth, (field, value)) in writes.into_iter().enumerate() {
                puts.write(field, doubles(field, value)).await;
                puts.until_read(nth + 1).await;
            }
            for nth in order {
                puts.finish(nth).await;
            }
            puts.until_unanswered(0).await;
            assert_eq!(puts.doubles(), want, "{case}");
            assert_eq!(puts.target.borrow().puts.len(), 2, "{case}");
        }
    }
}

/// The first write's put finishes, its reply read, while the second's
/// readback, taken before that, is on its way.
async fn first_answered_during_the_seconds_readback(
    id: &str,
    writes: [(&str, f64); 2],
    want: [f64; 4],
) {
    for marks_all in [false, true] {
        let puts = Puts::to_doubles(id, marks_all);
        puts.target.send_modify(|t| t.held_from = 1);
        let [(first, a), (second, b)] = writes;
        puts.write(first, doubles(first, a)).await;
        puts.until_read(1).await;
        puts.write(second, doubles(second, b)).await;
        puts.until("the second readback", |t| t.reads == 2).await;
        puts.finish(0).await;
        puts.until_unanswered(1).await;
        puts.target.send_modify(|t| t.held_from = usize::MAX);
        puts.until_read(2).await;
        puts.finish(1).await;
        puts.until_unanswered(0).await;
        assert_eq!(
            puts.doubles(),
            want,
            "{id:?} {writes:?}, marks_all={marks_all}"
        );
    }
}

/// The writes of `together` go out in one DATA.
async fn one_data(id: &str, together: &[(&str, f64)]) -> Puts {
    let puts = Puts::to_doubles(id, true);
    puts.target.send_modify(|t| t.held_from = 0);
    for &(field, value) in together {
        puts.write(field, doubles(field, value)).await;
    }
    puts.target.send_modify(|t| t.held_from = usize::MAX);
    puts.until_read(1).await;
    puts
}

/// Two links' writes to two fields, as to two members of a group, are
/// independent: each is sent once, and neither puts the other's back.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn writes_to_two_fields_land_in_any_order() {
    for (id, writes, want) in [
        (
            GROUP,
            [("value", 3.0), ("control.minStep", 7.0)],
            [3., 7., 0., 0.],
        ),
        (
            GROUP,
            [("display.limitLow", 3.0), ("display.limitHigh", 7.0)],
            [0., 0., 3., 7.],
        ),
        (
            NT_SCALAR,
            [("value", 3.0), ("control.minStep", 7.0)],
            [3., 7., 0., 0.],
        ),
        (
            NT_SCALAR,
            [("control.minStep", 3.0), ("display.limitLow", 7.0)],
            [0., 3., 7., 0.],
        ),
    ] {
        both_orders(id, writes, want).await;
        first_answered_during_the_seconds_readback(id, writes, want).await;
    }
}

/// A newer write to the field an unanswered one writes, to a part of it or
/// to the whole it is part of ends the older put before its own DATA, which
/// carries what the newer leaves of the older.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_newer_write_outlives_an_older_one_finishing_last() {
    for (writes, want) in [
        ([("value", 3.0), ("value", 7.0)], [7., 0., 0., 0.]),
        (
            [("display", 3.0), ("display.limitLow", 7.0)],
            [0., 0., 7., 3.],
        ),
        (
            [("display.limitLow", 3.0), ("display", 7.0)],
            [0., 0., 7., 7.],
        ),
    ] {
        both_orders(GROUP, writes, want).await;
        first_answered_during_the_seconds_readback(GROUP, writes, want).await;
    }
}

/// A forward's DATA is the present value, marked as read: it neither undoes
/// a write still on its way nor one answered since its readback.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_forward_undoes_no_write_beside_it() {
    for (writes, want) in [
        ([("value", 3.0), (">", 0.0)], [3., 0., 0., 0.]),
        ([("control.minStep", 3.0), (">", 0.0)], [0., 3., 0., 0.]),
    ] {
        both_orders(GROUP, writes, want).await;
        first_answered_during_the_seconds_readback(GROUP, writes, want).await;
    }
}

/// A write to a field of an unanswered DATA that also holds a forward or
/// another field's write waits for its reply: ending that put would send
/// those again, and the target process twice.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_waits_for_a_put_it_replaces_only_in_part() {
    for (id, together, newer, want) in [
        (GROUP, &[(">", 0.0)][..], ("value", 7.0), [7., 0., 0., 0.]),
        (
            GROUP,
            &[(">", 0.0)],
            ("control.minStep", 7.0),
            [0., 7., 0., 0.],
        ),
        (
            GROUP,
            &[("value", 3.0), (">", 0.0)],
            ("value", 7.0),
            [7., 0., 0., 0.],
        ),
        (
            GROUP,
            &[("value", 3.0), ("control.minStep", 5.0)],
            ("value", 7.0),
            [7., 5., 0., 0.],
        ),
        (
            GROUP,
            &[("display", 3.0), ("display.limitHigh", 5.0)],
            ("display.limitLow", 7.0),
            [0., 0., 7., 5.],
        ),
        // The present `value` goes with it.
        (
            NT_SCALAR,
            &[("control.minStep", 3.0)],
            ("value", 7.0),
            [7., 3., 0., 0.],
        ),
    ] {
        let case = format!("{id:?} {together:?} then {newer:?}");
        let puts = one_data(id, together).await;
        let reads = puts.target.borrow().reads;
        let (field, value) = newer;
        puts.write(field, doubles(field, value)).await;
        puts.assert_waiting(&case);
        puts.finish(0).await;
        puts.until_read(2).await;
        puts.assert_marked(&[field], &case);
        assert_eq!(puts.target.borrow().reads, reads + 1, "{case}");
        puts.finish(1).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), want, "{case}");
        assert_eq!(puts.target.borrow().puts.len(), 2, "{case}");
    }
}

/// It waits no longer once the put's writes replace that whole DATA.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_write_goes_out_once_its_put_replaces_all_of_the_older() {
    for order in [[0, 1], [1, 0]] {
        let puts = one_data(GROUP, &[("value", 3.0), ("control.minStep", 5.0)]).await;
        puts.write("value", double(7.0)).await;
        puts.assert_waiting("half of it");
        puts.write("control.minStep", double(8.0)).await;
        puts.until_read(2).await;
        for nth in order {
            puts.finish(nth).await;
        }
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [7., 8., 0., 0.], "finishing {order:?}");
    }
}

/// It holds back no write to another field, and once its own wait is over
/// goes out beside that one's DATA.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_write_holds_back_no_write_to_another_field() {
    for order in [[1, 2], [2, 1]] {
        let puts = one_data(GROUP, &[("value", 3.0), ("control.minStep", 5.0)]).await;
        puts.write("value", double(7.0)).await;
        puts.assert_waiting("alone");
        puts.write("display.limitHigh", double(9.0)).await;
        puts.until_read(2).await;
        puts.assert_marked(&["display.limitHigh"], "the other field's");
        puts.assert_waiting("beside the other field's");
        puts.finish(0).await;
        puts.until_read(3).await;
        puts.assert_marked(&["value"], "the one that waited");
        for nth in order {
            puts.finish(nth).await;
        }
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [7., 5., 0., 9.], "finishing {order:?}");
        assert_eq!(puts.target.borrow().puts.len(), 3, "finishing {order:?}");
    }
}

/// But one whose DATA sends the field back, which would put the value from
/// before the DATA it waits for over that one's.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_value_holds_back_a_write_that_sends_the_present_one() {
    let puts = Puts::to_doubles(NT_SCALAR, true);
    puts.target.send_modify(|t| t.held_from = 0);
    let link = new_link();
    puts.write_by(link, "value", double(3.0)).await;
    puts.write("control.minStep", double(5.0)).await;
    puts.target.send_modify(|t| t.held_from = usize::MAX);
    puts.until_read(1).await;
    puts.write_by(link, "value", double(7.0)).await;
    puts.assert_waiting("alone");
    puts.write("display.limitLow", double(9.0)).await;
    puts.assert_waiting("beside the one that sends it back");
    puts.finish(0).await;
    puts.until_read(2).await;
    puts.assert_marked(&["value", "display.limitLow"], "both");
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 5., 9., 0.]);
    assert_eq!(puts.target.borrow().puts.len(), 2);
}

/// Nor does it leave with a write to another field that does not convert.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_write_outlasts_one_that_does_not_convert() {
    let puts = one_data(GROUP, &[("value", 3.0), ("control.minStep", 5.0)]).await;
    puts.write("value", double(7.0)).await;
    let text = ScalarValue::String("no number".into());
    puts.write("display.limitHigh", PvField::Scalar(text)).await;
    puts.until_unanswered(3).await;
    puts.assert_waiting("alone again");
    puts.finish(0).await;
    puts.until_read(2).await;
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 5., 0., 0.]);
    assert_eq!(puts.target.borrow().puts.len(), 2);
}

/// Nor is it lost with the put it shares with a write to another field, one
/// refused before its DATA: that failure is the other's, and the reply the
/// waiting one is held for sends it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waiting_write_outlasts_a_refused_put() {
    let puts = one_data(GROUP, &[("value", 3.0), ("control.minStep", 5.0)]).await;
    puts.target.send_modify(|t| t.refused_from = 1);
    let blocked = |field: &str, value| {
        let config = PvaLinkConfig {
            field: field.into(),
            ..puts.link.config().clone()
        };
        let link = puts.link.clone();
        tokio::spawn(async move {
            (link.put_out_field(new_link(), &config, &double(value), true)).await
        })
    };
    let waiting = blocked("value", 7.0);
    puts.until_unanswered(3).await;
    let refused = blocked("display.limitLow", 9.0);
    let ends = |write| epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, write);
    (ends(refused).await.expect("the refusal ends it").unwrap()).expect_err("refused");
    assert_eq!(puts.target.borrow().puts.len(), 1);
    assert!(!waiting.is_finished());
    puts.target.send_modify(|t| t.refused_from = usize::MAX);
    puts.finish(0).await;
    puts.until_read(2).await;
    puts.finish(1).await;
    (ends(waiting).await.expect("its reply ends it").unwrap()).expect("written");
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 5., 9., 0.]);
    assert_eq!(puts.target.borrow().puts.len(), 2);
}

/// The refused write goes with the next put: its writer knows of the failure,
/// and no reply to another field's put sends it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_write_waits_for_the_next_write() {
    let puts = one_data(GROUP, &[("value", 3.0)]).await;
    puts.target.send_modify(|t| t.refused_from = 1);
    let config = PvaLinkConfig {
        field: "display.limitLow".into(),
        ..puts.link.config().clone()
    };
    let nine = double(9.0);
    let refused = (puts.link).put_out_field(new_link(), &config, &nine, true);
    (epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, refused).await)
        .expect("the refusal ends it")
        .expect_err("refused");
    puts.target.send_modify(|t| t.refused_from = usize::MAX);
    puts.finish(0).await;
    puts.until_unanswered(1).await;
    assert!(puts.link.channel.outbox.lock().put.is_none());
    puts.write("display.limitHigh", double(5.0)).await;
    puts.until_read(2).await;
    puts.assert_marked(&["display.limitLow", "display.limitHigh"], "both");
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [3., 0., 9., 5.]);
    assert_eq!(puts.target.borrow().reads, 3);
}

/// A link's DATA marks what the link writes, so another client's change to
/// a neighbour made after the readback stays.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_neighbour_changed_since_the_readback_stays() {
    for id in [GROUP, NT_SCALAR] {
        for marks_all in [false, true] {
            let puts = Puts::to_doubles(id, marks_all);
            puts.target.send_modify(|t| t.held_from = 0);
            puts.write("value", double(3.0)).await;
            puts.until("the readback", |t| t.reads == 1).await;
            let theirs = default_value_for(&puts.desc);
            let PvField::Structure(mut theirs) = theirs else {
                unreachable!("a structure's default")
            };
            let theirs_step = vec![("minStep".into(), double(9.0))];
            theirs.set(
                "control",
                PvField::Structure(PvStructure {
                    struct_id: String::new(),
                    fields: theirs_step,
                }),
            );
            puts.target.send_modify(|t| {
                t.stored = PvField::Structure(theirs);
                t.held_from = usize::MAX;
            });
            puts.until_read(1).await;
            puts.finish(0).await;
            puts.until_unanswered(0).await;
            puts.assert_marked(&["value"], &format!("{id:?} marks_all={marks_all}"));
            assert_eq!(puts.doubles(), [3., 9., 0., 0.]);
        }
    }
}

/// QSRV stores a record's `value` whatever a DATA marks beside it: a single
/// record's (`pvxs/ioc/singlesource.cpp`), and a group member's once the DATA
/// marks anything of the member (`pvxs/ioc/groupsource.cpp`). A write beside
/// it sends the present one, and of the other members nothing.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_beside_a_records_value_sends_the_present_value() {
    let double_t = || FieldDesc::Scalar(ScalarType::Double);
    let display = |texts: &[&'static str]| {
        let text = |name: &&'static str| (*name, FieldDesc::Scalar(ScalarType::String));
        let limit = ("limitLow", double_t());
        structure(
            "",
            [limit].into_iter().chain(texts.iter().map(text)).collect(),
        )
    };
    let record = |id: &str, value, texts: &[&'static str], more: Option<&'static str>| {
        let fields = [
            ("value", value),
            ("alarm", double_t()),
            ("timeStamp", double_t()),
            ("display", display(texts)),
        ];
        let more = more.map(|name| (name, double_t()));
        structure(id, fields.into_iter().chain(more).collect())
    };
    let texts = &["description", "units"][..];
    let scalar = |more| record(NT_SCALAR, double_t(), texts, more);
    let array = || {
        let value = FieldDesc::ScalarArray(ScalarType::String);
        record("epics:nt/NTScalarArray:1.0", value, texts, None)
    };
    let enumerated = || {
        let choices = FieldDesc::ScalarArray(ScalarType::String);
        let fields = vec![
            ("index", FieldDesc::Scalar(ScalarType::Int)),
            ("choices", choices),
        ];
        let value = structure("enum_t", fields);
        record("epics:nt/NTEnum:1.0", value, &["description"], None)
    };
    // A group's `+id`, on a structure of other records' fields.
    let labelled = |lacks: &str| {
        let FieldDesc::Structure { struct_id, fields } = scalar(Some("extra")) else {
            unreachable!("a record")
        };
        let has = fields.iter().filter(|(name, _)| **name != *lacks);
        let fields = has.cloned().collect();
        FieldDesc::Structure { struct_id, fields }
    };
    let group = || {
        let members = vec![
            ("scalar", scalar(None)),
            ("other", scalar(None)),
            ("array", array()),
            ("enumerated", enumerated()),
            ("plain", record("", double_t(), texts, None)),
            // Another field mapped into it.
            ("extended", scalar(Some("extra"))),
            ("no_value", labelled("value")),
            ("no_alarm", labelled("alarm")),
            ("no_time", labelled("timeStamp")),
            (
                "no_description",
                record(NT_SCALAR, double_t(), &["units"], None),
            ),
            (
                "no_units",
                record(NT_SCALAR, double_t(), &["description"], None),
            ),
        ];
        structure(GROUP, members)
    };
    for (desc, field, marked) in [
        (
            scalar(None),
            "display.limitLow",
            &["value", "display.limitLow"][..],
        ),
        (scalar(Some("control")), "control", &["value", "control"]),
        (array(), "display.limitLow", &["value", "display.limitLow"]),
        (
            enumerated(),
            "display.limitLow",
            &["value.index", "display.limitLow"],
        ),
        (array(), "nope", &["value"]),
        (
            group(),
            "scalar.display.limitLow",
            &["scalar.value", "scalar.display.limitLow"],
        ),
        (
            group(),
            "array.display.limitLow",
            &["array.value", "array.display.limitLow"],
        ),
        (
            group(),
            "enumerated.display.limitLow",
            &["enumerated.value.index", "enumerated.display.limitLow"],
        ),
        (
            group(),
            "plain.display.limitLow",
            &["plain.display.limitLow"],
        ),
        (
            group(),
            "extended.extra",
            &["extended.value", "extended.extra"],
        ),
        (group(), "no_value.extra", &["no_value.extra"]),
        (group(), "no_alarm.extra", &["no_alarm.extra"]),
        (group(), "no_time.extra", &["no_time.extra"]),
        (group(), "no_description.alarm", &["no_description.alarm"]),
        (group(), "no_units.alarm", &["no_units.alarm"]),
        // A whole group's `+id`, and a server's own field beside a record's.
        (scalar(Some("record")), "alarm", &["alarm"]),
        (scalar(Some("setpoint")), "setpoint", &["setpoint"]),
        (group(), "scalar", &["scalar.value"]),
        (group(), "nope", &[]),
    ] {
        let stored = default_value_for(&desc);
        let puts = Puts::to(desc, stored, true);
        puts.write(field, double(3.0)).await;
        puts.until_read(1).await;
        puts.assert_marked(marked, field);
        puts.finish(0).await;
        puts.until_unanswered(0).await;
    }
}

/// A write marks what it converts to and nothing of the readback it went
/// into: an enum's index, a union still on its selection, the members a
/// structure has.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_into_an_enum_union_or_structure_marks_itself_alone() {
    let sent = async |desc: FieldDesc, stored: PvField, value: &str| {
        let puts = Puts::to(desc, stored, true);
        (puts.link)
            .put_out_str(new_link(), puts.link.config(), value, false)
            .await
            .unwrap();
        puts.until_read(1).await;
        puts.finish(0).await;
        puts.until_unanswered(0).await;
        puts
    };

    let enum_t = structure(
        "enum_t",
        vec![
            ("index", FieldDesc::Scalar(ScalarType::Int)),
            ("choices", FieldDesc::ScalarArray(ScalarType::String)),
        ],
    );
    let desc = structure("epics:nt/NTEnum:1.0", vec![("value", enum_t)]);
    let choices = PvField::ScalarArray(
        ["zero", "one", "two"]
            .map(|s| ScalarValue::String(s.into()))
            .into(),
    );
    let stored = PvField::Structure(PvStructure {
        struct_id: "epics:nt/NTEnum:1.0".into(),
        fields: vec![(
            "value".into(),
            PvField::Structure(PvStructure {
                struct_id: "enum_t".into(),
                fields: vec![
                    ("index".into(), PvField::Scalar(ScalarValue::Int(0))),
                    ("choices".into(), choices.clone()),
                ],
            }),
        )],
    });
    let puts = sent(desc, stored, "2").await;
    puts.assert_marked(&["value.index"], "enum");
    assert_eq!(
        puts.stored("value.index"),
        PvField::Scalar(ScalarValue::Int(2))
    );

    let either = FieldDesc::Union {
        struct_id: String::new(),
        variants: vec![
            ("text".into(), FieldDesc::Scalar(ScalarType::String)),
            ("number".into(), FieldDesc::Scalar(ScalarType::Double)),
        ],
    };
    let double_t = || FieldDesc::Scalar(ScalarType::Double);
    let desc = structure("", vec![("value", either), ("setpoint", double_t())]);
    let number = |value| PvField::Union {
        selector: 1,
        variant_name: "number".into(),
        value: Box::new(double(value)),
    };
    let stored = |value| {
        PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: vec![
                ("value".into(), number(value)),
                ("setpoint".into(), double(5.0)),
            ],
        })
    };
    let puts = sent(desc, stored(1.0), "3").await;
    puts.assert_marked(&["value"], "union");
    assert_eq!(puts.target.borrow().stored, stored(3.0));

    let puts = Puts::to_doubles(GROUP, true);
    let part = PvField::Structure(PvStructure {
        struct_id: String::new(),
        fields: vec![("limitLow".into(), double(3.0))],
    });
    puts.write("display", part).await;
    puts.until_read(1).await;
    puts.assert_marked(&["display.limitLow"], "part of a structure");
    puts.finish(0).await;
    puts.until_unanswered(0).await;
}

/// A write that does not convert leaves the put it would have replaced to
/// its own reply.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_that_does_not_convert_replaces_nothing() {
    let puts = Puts::to_doubles(GROUP, true);
    puts.write("value", double(3.0)).await;
    puts.until_read(1).await;
    puts.write(
        "value",
        PvField::Scalar(ScalarValue::String("no number".into())),
    )
    .await;
    puts.link.put_landed().await;
    puts.until_unanswered(1).await;
    puts.finish(0).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [3., 0., 0., 0.]);
    assert_eq!(puts.target.borrow().puts.len(), 1);
}

/// A `block` write waits for its own reply, whichever put finishes first.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waited_write_and_a_write_beside_it_land_in_any_order() {
    for order in [[0, 1], [1, 0]] {
        let puts = Puts::to_doubles(GROUP, true);
        let waiter = tokio::spawn({
            let link = puts.link.clone();
            let config = PvaLinkConfig {
                field: "value".into(),
                ..link.config().clone()
            };
            async move { (link.put_out_str(new_link(), &config, "3", true)).await }
        });
        puts.until_read(1).await;
        puts.write("control.minStep", double(7.0)).await;
        puts.until_read(2).await;
        for nth in order {
            assert!(!waiter.is_finished(), "finishing {order:?}");
            puts.finish(nth).await;
            if nth == 0 {
                break;
            }
            puts.until_unanswered(1).await;
        }
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, waiter)
            .await
            .expect("the waited write ends with its reply")
            .unwrap()
            .unwrap();
        puts.finish(1).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [3., 7., 0., 0.], "finishing {order:?}");
    }
}
