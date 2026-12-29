//! Puts of one channel, on a server that stores them in the order it read
//! them, as an IOC's does: the test picks the order it answers them in, and
//! holds a readback while something else writes.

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
    /// The puts whose INIT asked `block`.
    blocks: BTreeSet<usize>,
    /// What each put's INIT asked of `process`.
    process: Vec<PvField>,
    /// The puts whose handler may store its DATA, those before it over with.
    stores: BTreeSet<usize>,
    /// Those stored at once, whatever is before them.
    jumps: BTreeSet<usize>,
    /// Those whose handler may return then.
    let_go: BTreeSet<usize>,
    /// Those whose DATA is stored.
    kept: BTreeSet<usize>,
    /// The puts whose handler stores nothing and fails.
    refuses: BTreeSet<usize>,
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
        ctx: ChannelContext,
    ) -> Result<(), OpError> {
        let request = ctx.pv_request.expect("a link's put has a request");
        let block = extract_field(&request, "record._options.block");
        let process = extract_field(&request, "record._options.process").clone();
        let mut nth = 0;
        self.target.send_modify(|t| {
            nth = t.puts.len();
            t.puts.push(changed.clone());
            t.process.push(process);
            if *block == PvField::Scalar(ScalarValue::Boolean(true)) {
                t.blocks.insert(nth);
            }
        });
        let _over = Handler(&self.target, nth);
        let mut target = self.target.subscribe();
        let stores = |t: &Target| {
            let mut before = 0..nth;
            t.refuses.contains(&nth)
                || t.jumps.contains(&nth)
                || t.stores.contains(&nth)
                    && before.all(|n| t.kept.contains(&n) || t.over.contains(&n))
        };
        let _ = target.wait_for(stores).await;
        if self.target.borrow().refuses.contains(&nth) {
            return Err(OpError::failed("refused"));
        }
        self.target.send_modify(|t| {
            t.stored = fill_unmarked_from_prior(&desc, &changed, 0, delta.clone(), &t.stored);
            t.kept.insert(nth);
        });
        let _ = target.wait_for(|t| t.let_go.contains(&nth)).await;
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
            blocks: BTreeSet::new(),
            process: Vec::new(),
            let_go: BTreeSet::new(),
            stores: BTreeSet::new(),
            jumps: BTreeSet::new(),
            kept: BTreeSet::new(),
            refuses: BTreeSet::new(),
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
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
            loop {
                let changes = self.link.channel.outbox.changes();
                if taken(&self.link).len() == writes {
                    break;
                }
                changes.await;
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

    /// A write to `field` whose writer waits for its reply.
    // `record_seam_gate` reads this file without the `cfg(test)` on its `mod`.
    #[cfg(test)]
    fn waited(
        &self,
        link: LinkRef<'static>,
        field: &str,
        value: PvField,
    ) -> tokio::task::JoinHandle<PvaLinkResult<()>> {
        let config = PvaLinkConfig {
            field: field.into(),
            ..self.link.config().clone()
        };
        let to = self.link.clone();
        tokio::spawn(async move { to.put_out_field(link, &config, &value, true).await })
    }

    async fn until_read(&self, puts: usize) {
        self.until("the server reads the put", |t| t.puts.len() == puts)
            .await;
    }

    /// The server answers the `nth` put, its DATA and those before it stored.
    async fn finish(&self, nth: usize) {
        self.target.send_modify(|t| {
            t.stores.extend(0..=nth);
            t.let_go.insert(nth);
        });
        self.until("the put is over", |t| t.over.contains(&nth))
            .await;
    }

    /// The server stores the `nth` put's DATA, `value` at `path`, those
    /// before it stored, and does not answer it.
    async fn store(&self, nth: usize, path: &str, value: f64) {
        self.target.send_modify(|t| t.stores.extend(0..=nth));
        let stored =
            |t: &Target| t.kept.contains(&nth) && *extract_field(&t.stored, path) == double(value);
        self.until("the server stores the put", stored).await;
    }

    /// The server fails the `nth` put, and stores nothing of it.
    async fn refuse(&self, nth: usize) {
        self.target.send_modify(|t| {
            t.refuses.insert(nth);
        });
        self.until("the put is over", |t| t.over.contains(&nth))
            .await;
    }

    /// Another client's put of `value` to `path`.
    fn put_theirs(&self, path: &str, value: f64) {
        self.target.send_modify(|t| {
            let field = path.split('.').fold(&mut t.stored, |at, name| {
                let PvField::Structure(s) = at else {
                    unreachable!("a structure")
                };
                s.get_field_mut(name).expect("a field of it")
            });
            *field = double(value);
        });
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

async fn ended(wait: tokio::task::JoinHandle<PvaLinkResult<()>>) -> PvaLinkResult<()> {
    (epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, wait).await)
        .expect("the wait ends")
        .unwrap()
}

/// Both writes' puts are on the server before it answers either, a replaced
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
/// to the whole it is part of goes on top of it, whichever reply comes first.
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

/// Nor a structure written into an `any`, which takes it whole.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_forward_undoes_no_structure_put_into_an_any() {
    for order in [[0, 1], [1, 0]] {
        let desc = structure("", vec![("extra", FieldDesc::Variant)]);
        let stored = default_value_for(&desc);
        let puts = Puts::to(desc, stored, true);
        puts.write("extra", doubles("display", 3.0)).await;
        puts.until_read(1).await;
        puts.write(">", double(0.0)).await;
        puts.until_read(2).await;
        for nth in order {
            puts.finish(nth).await;
        }
        puts.until_unanswered(0).await;
        assert_eq!(puts.stored("extra"), doubles("display", 3.0), "{order:?}");
    }
}

/// A write to a field of an unanswered DATA that also holds a forward or
/// another field's write goes out beside it at once: ending that put would
/// have to send those again, and the target process twice, and one may wait
/// for its reply for minutes.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_goes_out_beside_a_put_it_replaces_in_part() {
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
        for order in [[0, 1], [1, 0]] {
            let case = format!("{id:?} {together:?} then {newer:?}, finishing {order:?}");
            let puts = one_data(id, together).await;
            let (field, value) = newer;
            puts.write(field, doubles(field, value)).await;
            puts.until_read(2).await;
            puts.assert_marked(&[field], &case);
            assert!(puts.target.borrow().over.is_empty(), "{case}");
            for nth in order {
                puts.finish(nth).await;
            }
            puts.until_unanswered(0).await;
            assert_eq!(puts.doubles(), want, "{case}");
            assert_eq!(puts.target.borrow().puts.len(), 2, "{case}");
        }
    }
}

/// Writes that replace a DATA only together end it with the last of them, the
/// DATAs of the others still out: no more stay than there are fields.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_last_of_the_writes_that_replace_a_put_ends_it() {
    for order in [[1, 2], [2, 1]] {
        let puts = one_data(GROUP, &[("value", 3.0), ("control.minStep", 5.0)]).await;
        puts.write("value", double(7.0)).await;
        puts.until_read(2).await;
        assert!(puts.target.borrow().over.is_empty());
        puts.write("control.minStep", double(8.0)).await;
        puts.until_read(3).await;
        puts.assert_marked(&["control.minStep"], "its own");
        assert_eq!(puts.target.borrow().over, [0].into());
        for nth in order {
            puts.finish(nth).await;
        }
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [7., 8., 0., 0.], "finishing {order:?}");
    }
}

/// A DATA that sends the field back sends the newest of the unanswered
/// writes to it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_sends_back_the_newest_of_two_unanswered_values() {
    let puts = one_data(NT_SCALAR, &[("value", 3.0), ("control.minStep", 5.0)]).await;
    puts.write("value", double(7.0)).await;
    puts.until_read(2).await;
    puts.write("display.limitLow", double(9.0)).await;
    puts.until_read(3).await;
    puts.assert_marked(&["value", "display.limitLow"], "with the present value");
    for nth in 0..3 {
        puts.finish(nth).await;
    }
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 5., 9., 0.]);
}

/// A refusal is the write's answer: no reply to another field's put sends it,
/// and no later put takes it along.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_write_goes_with_no_later_put() {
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
    puts.until_unanswered(0).await;
    assert!(puts.link.channel.outbox.lock().put.is_none());
    puts.write("display.limitHigh", double(5.0)).await;
    puts.until_read(2).await;
    puts.assert_marked(&["display.limitHigh"], "its own");
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [3., 0., 0., 5.]);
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

/// A reconnect may give the target another type: a put marks what the type
/// its own circuit gave makes it mark, whichever the puts before went to.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_after_a_reconnect_goes_by_the_new_type() {
    let double_t = || FieldDesc::Scalar(ScalarType::Double);
    let string_t = || FieldDesc::Scalar(ScalarType::String);
    let display = || {
        let texts = [("description", string_t()), ("units", string_t())];
        structure(
            "",
            [("limitLow", double_t())]
                .into_iter()
                .chain(texts)
                .collect(),
        )
    };
    let fields = |value| {
        vec![
            ("value", value),
            ("alarm", double_t()),
            ("timeStamp", double_t()),
            ("display", display()),
        ]
    };
    let choices = FieldDesc::ScalarArray(ScalarType::String);
    let index = FieldDesc::Scalar(ScalarType::Int);
    let enum_t = structure("enum_t", vec![("index", index), ("choices", choices)]);
    let value_last = || {
        let mut fields = fields(double_t());
        fields.rotate_left(1);
        fields
    };
    // A group's own `value`, and a record with another field in it.
    let member = || {
        let mut fields = fields(double_t());
        fields.push(("limitLow", double_t()));
        structure(NT_SCALAR, fields)
    };
    // What a write to `value`, and one to `display.limitLow`, marks of each.
    let types: [(_, [&[&str]; 2]); 5] = [
        (
            structure(NT_SCALAR, fields(double_t())),
            [&["value"], &["value", "display.limitLow"]],
        ),
        (
            structure("", fields(double_t())),
            [&["value"], &["display.limitLow"]],
        ),
        (
            structure(NT_SCALAR, value_last()),
            [&["value"], &["display.limitLow", "value"]],
        ),
        (
            structure("epics:nt/NTEnum:1.0", fields(enum_t)),
            [&["value.index"], &["value.index", "display.limitLow"]],
        ),
        (
            structure(GROUP, vec![("value", double_t()), ("display", member())]),
            [&["value"], &["display.value", "display.limitLow"]],
        ),
    ];
    let to = |desc: &FieldDesc| Puts::to(desc.clone(), default_value_for(desc), true);
    let writes = async |puts: &Puts, marked: [&[&str]; 2], case: &str| {
        for (nth, field) in ["value", "display.limitLow"].into_iter().enumerate() {
            puts.write(field, double(3.0)).await;
            puts.until_read(nth + 1).await;
            puts.assert_marked(marked[nth], &format!("{field} {case}"));
            puts.finish(nth).await;
            puts.until_unanswered(0).await;
        }
    };
    for (i, (first, first_marked)) in types.iter().enumerate() {
        for (j, (second, second_marked)) in types.iter().enumerate() {
            let case = format!("type {i}, then {j}");
            let old = to(first);
            writes(&old, *first_marked, &case).await;
            let mut new = to(second);
            let mut link =
                PvaLink::for_test_with_client(old.link.config().clone(), new.link.client.clone());
            link.channel = old.link.channel.clone();
            old.link.disconnect_for_test();
            link.channel.up();
            new.link = Arc::new(link);
            writes(&new, *second_marked, &case).await;
        }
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

/// A `block` write waits for its own reply, whichever put finishes first, and
/// one to another field asks no `block` for it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waited_write_and_a_write_beside_it_land_in_any_order() {
    for order in [[0, 1], [1, 0]] {
        let puts = Puts::to_doubles(GROUP, true);
        let waiter = puts.waited(new_link(), "value", double(3.0));
        puts.until_read(1).await;
        puts.write("control.minStep", double(7.0)).await;
        puts.until_read(2).await;
        assert_eq!(puts.target.borrow().blocks, [0].into());
        for nth in order {
            assert!(!waiter.is_finished(), "finishing {order:?}");
            puts.finish(nth).await;
            if nth == 0 {
                break;
            }
            puts.until_unanswered(1).await;
        }
        ended(waiter).await.expect("its own reply");
        puts.finish(1).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [3., 7., 0., 0.], "finishing {order:?}");
    }
}

/// A server may hold a `block` put until a newer write comes, a `busy`
/// record's 0: another link's write over all it writes ends it and goes at
/// once in a `block` put of its own, whose reply answers both.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_to_a_waited_field_replaces_its_put() {
    for (id, waited, newer, want) in [
        (GROUP, "value", "value", [7., 0., 0., 0.]),
        (NT_SCALAR, "value", "value", [7., 0., 0., 0.]),
        (GROUP, "display.limitHigh", "display", [0., 0., 7., 7.]),
    ] {
        let case = format!("{id:?} {waited} then {newer}");
        let puts = Puts::to_doubles(id, true);
        let older = puts.waited(new_link(), waited, double(3.0));
        puts.until_read(1).await;
        puts.write(newer, doubles(newer, 7.0)).await;
        puts.until_read(2).await;
        assert!(puts.target.borrow().over.contains(&0), "{case}");
        assert_eq!(puts.target.borrow().blocks, [0, 1].into(), "{case}");
        assert_eq!(puts.doubles(), [0.; 4], "{case}");
        assert!(!older.is_finished(), "{case}");
        puts.finish(1).await;
        ended(older).await.expect("the reply to both");
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), want, "{case}");
        assert_eq!(puts.target.borrow().puts.len(), 2, "{case}");
    }
}

/// One over a part of it does so too, and takes the rest of it along.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_to_a_part_of_a_waited_put_takes_the_rest_along() {
    let puts = Puts::to_doubles(GROUP, true);
    let older = puts.waited(new_link(), "display", doubles("display", 3.0));
    puts.until_read(1).await;
    puts.write("display.limitHigh", double(7.0)).await;
    puts.until_read(2).await;
    assert!(puts.target.borrow().over.contains(&0));
    assert_eq!(puts.target.borrow().blocks, [0, 1].into());
    puts.assert_marked(&["display.limitLow", "display.limitHigh"], "both");
    assert!(!older.is_finished());
    puts.finish(1).await;
    ended(older).await.expect("the reply to both");
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [0., 0., 3., 7.]);
}

/// A server holds a waited put while the record is busy and carries out at
/// once one that waits for nothing: left out beside a newer one over a part of
/// what it wrote, or sent back, it would store its older value last.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waited_put_written_over_in_part_does_not_land_last() {
    for (id, beside, waited, newer, want) in [
        (
            GROUP,
            Some(("control.minStep", 5.0)),
            ("value", 3.0),
            ("value", 4.0),
            [4.0, 5.0],
        ),
        (
            GROUP,
            Some((">", 0.0)),
            ("value", 3.0),
            ("control.minStep", 7.0),
            [3.0, 7.0],
        ),
        (
            NT_SCALAR,
            None,
            ("control.minStep", 5.0),
            ("value", 4.0),
            [4.0, 5.0],
        ),
    ] {
        let case = format!("{id:?} {beside:?} {waited:?} then {newer:?}");
        let puts = Puts::to_doubles(id, true);
        puts.target.send_modify(|t| t.held_from = 0);
        if let Some((field, value)) = beside {
            puts.write(field, double(value)).await;
        }
        let waits = puts.waited(new_link(), waited.0, double(waited.1));
        puts.until_unanswered(1 + beside.is_some() as usize).await;
        puts.target.send_modify(|t| {
            t.held_from = usize::MAX;
            t.jumps.insert(1);
            t.let_go.insert(1);
        });
        puts.until_read(1).await;
        puts.write(newer.0, double(newer.1)).await;
        puts.until_read(2).await;
        puts.until("the newer is stored", |t| t.kept.contains(&1))
            .await;
        puts.finish(0).await;
        ended(waits).await.expect(&case);
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles()[..2], want, "{case}");
    }
}

/// DATA 0 {value 3, minStep 5 waited}, 1 {minStep 7}, 2 {value 8}, 3 {minStep
/// 9}: the reply to 2 says nothing of `minStep`, which 3's writer may never
/// store.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_waited_write_is_told_by_the_reply_to_its_own_field() {
    for stored in [true, false] {
        let puts = Puts::to_doubles(GROUP, true);
        puts.target.send_modify(|t| t.held_from = 0);
        puts.write("value", double(3.0)).await;
        let five = puts.waited(new_link(), "control.minStep", double(5.0));
        puts.until_unanswered(2).await;
        puts.target.send_modify(|t| t.held_from = usize::MAX);
        puts.until_read(1).await;
        for (nth, (field, value)) in [
            ("control.minStep", 7.0),
            ("value", 8.0),
            ("control.minStep", 9.0),
        ]
        .into_iter()
        .enumerate()
        {
            puts.write(field, double(value)).await;
            puts.until_read(nth + 2).await;
        }
        puts.finish(2).await;
        if stored {
            puts.finish(3).await;
        } else {
            puts.refuse(3).await;
        }
        let told = ended(five).await;
        puts.until_unanswered(0).await;
        let has = puts.doubles()[1];
        assert_eq!(
            (told.is_ok(), has >= 5.0),
            (stored, stored),
            "{told:?} {has}"
        );
    }
}

/// What a `block` put asked for may be done long after its writer left: a
/// newer write to its field ends it all the same.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_replaces_the_put_of_a_writer_that_left() {
    let puts = Puts::to_doubles(GROUP, true);
    let leaving = new_link();
    let older = puts.waited(leaving, "value", double(3.0));
    puts.until_read(1).await;
    puts.link.detach(leaving.serial(), &crate::test_reactor());
    ended(older).await.expect_err("its link left");
    puts.write("value", double(7.0)).await;
    puts.until_read(2).await;
    assert!(puts.target.borrow().over.contains(&0));
    assert_eq!(puts.target.borrow().blocks, [0].into());
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 0., 0., 0.]);
}

/// A write on a `defer` link ends no put: it goes with the next one, which
/// the waited write's reply starts or another link's write, and that one
/// then replaces the waited write's.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_deferred_write_leaves_a_waited_put_to_the_next() {
    for replied in [true, false] {
        let puts = Puts::to_doubles(GROUP, true);
        let older = puts.waited(new_link(), "value", double(3.0));
        puts.until_read(1).await;
        let deferred = PvaLinkConfig {
            field: "value".into(),
            defer: true,
            ..puts.link.config().clone()
        };
        (puts
            .link
            .put_out_field(new_link(), &deferred, &double(7.0), false)
            .await)
            .unwrap();
        assert_eq!(taken(&puts.link).len(), 1);
        assert!(puts.target.borrow().over.is_empty());
        if replied {
            puts.finish(0).await;
            ended(older).await.expect("its own reply");
            puts.until_read(2).await;
            assert_eq!(puts.doubles(), [3., 0., 0., 0.]);
            assert_eq!(puts.target.borrow().blocks, [0].into());
            puts.finish(1).await;
        } else {
            puts.write("control.minStep", double(5.0)).await;
            puts.until_read(2).await;
            assert!(puts.target.borrow().over.contains(&0));
            puts.assert_marked(&["value", "control.minStep"], "all three");
            puts.finish(1).await;
            ended(older).await.expect("the reply to both");
        }
        puts.until_unanswered(0).await;
        let step = if replied { 0.0 } else { 5.0 };
        assert_eq!(puts.doubles(), [7., step, 0., 0.], "replied={replied}");
    }
}

/// A forward writes no field: it ends no put, and goes beside a waited one
/// with that one's value over the one it read. One in a DATA that is replaced
/// has gone, and does not go again with it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_forward_goes_beside_a_waited_put() {
    for order in [[0, 1], [1, 0]] {
        let puts = Puts::to_doubles(GROUP, true);
        let older = puts.waited(new_link(), "value", double(3.0));
        puts.until_read(1).await;
        puts.write(">", double(0.0)).await;
        puts.until_read(2).await;
        assert!(puts.target.borrow().over.is_empty());
        assert_eq!(puts.target.borrow().blocks, [0].into());
        for nth in order {
            assert!(!older.is_finished(), "finishing {order:?}");
            puts.finish(nth).await;
            assert_eq!(puts.doubles(), [3., 0., 0., 0.], "finishing {order:?}");
            if nth == 0 {
                break;
            }
            puts.until_unanswered(1).await;
        }
        ended(older).await.expect("its own reply");
        puts.finish(1).await;
        puts.until_unanswered(0).await;
    }

    let puts = Puts::to_doubles(GROUP, true);
    puts.target.send_modify(|t| t.held_from = 0);
    puts.write(">", double(0.0)).await;
    let older = puts.waited(new_link(), "value", double(3.0));
    puts.until_unanswered(2).await;
    puts.target.send_modify(|t| t.held_from = usize::MAX);
    puts.until_read(1).await;
    puts.write("value", double(7.0)).await;
    puts.until_read(2).await;
    puts.assert_marked(&["value"], "none of the forward's");
    puts.finish(1).await;
    ended(older).await.expect("the reply to all");
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [7., 0., 0., 0.]);
}

/// Either writer's link may leave with the replacing put on the server: the
/// put stays for the other.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_replacing_put_outlasts_either_writers_link() {
    for newer_leaves in [true, false] {
        let puts = Puts::to_doubles(GROUP, true);
        let links = [new_link(), new_link()];
        let older = puts.waited(links[0], "value", double(3.0));
        puts.until_read(1).await;
        let newer = puts.waited(links[1], "value", double(7.0));
        puts.until_read(2).await;
        let (left, stays) = if newer_leaves {
            (newer, older)
        } else {
            (older, newer)
        };
        let leaving = links[usize::from(newer_leaves)].serial();
        puts.link.detach(leaving, &crate::test_reactor());
        ended(left).await.expect_err("its link left");
        assert!(!stays.is_finished());
        puts.finish(1).await;
        ended(stays).await.expect("the replacing put's reply");
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), [7., 0., 0., 0.]);
        assert_eq!(puts.target.borrow().puts.len(), 2);
    }
}

/// How the last write of a link leaves the DATA it is in.
#[derive(Clone, Copy, Debug)]
enum Leaves {
    Detached,
    /// The link's newer value does not convert.
    Unconverted,
}

/// A DATA keeps the value of a write that left it, which the server may have
/// stored: the next, beside it, puts none older over it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_leaves_the_value_of_a_write_that_left() {
    for (waits, leaves, newer, want) in [
        (
            false,
            Leaves::Detached,
            "display.limitHigh",
            [0., 0., 9., 7.],
        ),
        (
            true,
            Leaves::Detached,
            "display.limitHigh",
            [0., 0., 9., 7.],
        ),
        (false, Leaves::Detached, ">", [0., 0., 9., 5.]),
        (true, Leaves::Detached, ">", [0., 0., 9., 5.]),
        (
            false,
            Leaves::Unconverted,
            "display.limitHigh",
            [0., 0., 9., 7.],
        ),
        (
            true,
            Leaves::Unconverted,
            "display.limitHigh",
            [0., 0., 9., 7.],
        ),
        (false, Leaves::Unconverted, ">", [0., 0., 9., 5.]),
    ] {
        let case = format!("waits={waits} {leaves:?} {newer}");
        let puts = Puts::to_doubles(GROUP, true);
        puts.target.send_modify(|t| t.held_from = 0);
        puts.write("display", doubles("display", 5.0)).await;
        let link = new_link();
        let nine = double(9.0);
        if waits {
            drop(puts.waited(link, "display.limitLow", nine));
        } else {
            puts.write_by(link, "display.limitLow", nine).await;
        }
        puts.until_unanswered(2).await;
        puts.target.send_modify(|t| t.held_from = usize::MAX);
        puts.until_read(1).await;
        match leaves {
            Leaves::Detached => puts.link.detach(link.serial(), &crate::test_reactor()),
            Leaves::Unconverted => {
                puts.target.send_modify(|t| t.held_from = t.reads);
                let text = ScalarValue::String("no number".into());
                puts.write_by(link, "display.limitLow", PvField::Scalar(text))
                    .await;
            }
        }
        puts.write(newer, double(7.0)).await;
        puts.target.send_modify(|t| t.held_from = usize::MAX);
        puts.until_read(2).await;
        puts.finish(0).await;
        puts.finish(1).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles(), want, "{case}");
    }
}

/// Nor does a DATA send back a value read before one a write that left had
/// the server store.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_sends_back_no_value_older_than_one_a_detached_link_wrote() {
    let puts = Puts::to_doubles(NT_SCALAR, true);
    let link = new_link();
    puts.write_by(link, "value", double(5.0)).await;
    puts.until_read(1).await;
    puts.target.send_modify(|t| t.held_from = 1);
    puts.write("display.limitLow", double(1.0)).await;
    puts.until("the second readback", |t| t.reads == 2).await;
    puts.store(0, "value", 5.0).await;
    puts.link.detach(link.serial(), &crate::test_reactor());
    puts.target.send_modify(|t| t.held_from = usize::MAX);
    puts.until_read(2).await;
    puts.finish(1).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [5., 0., 1., 0.]);
}

/// A write that does not convert leaves nothing of what its link asks to the
/// DATA that goes out without it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_asks_nothing_for_a_write_that_does_not_convert() {
    for (good, bad, waits) in [
        (ProcMode::Npp, ProcMode::Pp, false),
        (ProcMode::Default, ProcMode::Npp, false),
        (ProcMode::Default, ProcMode::Default, true),
    ] {
        let mut asked = Vec::new();
        for with_bad in [false, true] {
            let puts = Puts::to_doubles(GROUP, true);
            puts.target.send_modify(|t| t.held_from = 0);
            let by = |field: &str, proc| PvaLinkConfig {
                field: field.into(),
                proc,
                ..puts.link.config().clone()
            };
            let good = by("value", good);
            (puts.link)
                .put_out_field(new_link(), &good, &double(5.0), false)
                .await
                .unwrap();
            let wait = with_bad.then(|| {
                let (link, bad) = (puts.link.clone(), by("control.minStep", bad));
                let text = PvField::Scalar(ScalarValue::String("no number".into()));
                tokio::spawn(
                    async move { link.put_out_field(new_link(), &bad, &text, waits).await },
                )
            });
            puts.until_unanswered(1 + usize::from(with_bad)).await;
            puts.target.send_modify(|t| t.held_from = usize::MAX);
            puts.until_read(1).await;
            puts.finish(0).await;
            puts.until_unanswered(0).await;
            assert_eq!(puts.doubles(), [5., 0., 0., 0.]);
            if let Some(wait) = wait {
                assert_eq!(ended(wait).await.is_err(), waits);
            }
            let t = puts.target.borrow();
            asked.push((t.process[0].clone(), t.blocks.contains(&0)));
        }
        assert_eq!(asked[0], asked[1], "{good:?} beside {bad:?} waits={waits}");
    }
}

/// `value` is written, `second` sends it back, and the first of `replied` is
/// stored and answered while the other is stored and is not; another client's
/// put comes, then the first of `newer`, and so on with that one as the other.
/// The PV ends on that client's last put.
async fn after_a_reply(id: &str, second: &str, replied: [usize; 2], newer: &[&str]) {
    let puts = Puts::to_doubles(id, true);
    puts.write("value", double(5.0)).await;
    puts.until_read(1).await;
    puts.write(second, double(1.0)).await;
    puts.until_read(2).await;
    let [answered, mut unanswered] = replied;
    puts.store(answered, "value", 5.0).await;
    puts.finish(answered).await;
    puts.until_unanswered(1).await;
    let mut theirs = 5.0;
    for (nth, field) in (2..).zip(newer) {
        puts.store(unanswered, "value", theirs).await;
        theirs = 5.0 + nth as f64;
        puts.put_theirs("value", theirs);
        puts.write(field, double(2.0)).await;
        puts.until_read(nth + 1).await;
        assert!(!puts.target.borrow().over.contains(&unanswered));
        puts.finish(unanswered).await;
        puts.until_unanswered(1).await;
        unanswered = nth;
    }
    puts.finish(unanswered).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles()[0], theirs);
}

/// A value a reply said is stored is in every readback since: a forward
/// beside a DATA that still sends it back sends what it read.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_forward_sends_back_no_value_a_reply_said_is_stored() {
    after_a_reply(NT_SCALAR, "control.minStep", [0, 1], &[">"]).await;
}

/// Nor does a write beside a record's value, nor later ones take it from
/// each other.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn no_chain_of_writes_sends_back_a_value_a_reply_said_is_stored() {
    let newer = ["display.limitLow", "control.minStep"].repeat(3);
    after_a_reply(NT_SCALAR, "control.minStep", [0, 1], &newer).await;
}

/// Whichever DATA the reply is to: the one that wrote it may be the one still
/// unanswered.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_value_sent_back_and_stored_is_not_sent_back_from_its_own_data() {
    after_a_reply(GROUP, ">", [1, 0], &[">"]).await;
    after_a_reply(NT_SCALAR, "control.minStep", [1, 0], &["display.limitLow"]).await;
}

/// The reply to a newer value of a part of what an unanswered DATA writes says
/// that part is stored too: a forward sends back what it read of it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_reply_to_a_newer_value_leaves_none_older_to_send_back() {
    let puts = Puts::to_doubles(GROUP, true);
    puts.write("display", doubles("display", 3.0)).await;
    puts.until_read(1).await;
    puts.write("display.limitLow", double(7.0)).await;
    puts.until_read(2).await;
    puts.finish(1).await;
    puts.until_unanswered(1).await;
    puts.put_theirs("display.limitLow", 9.0);
    puts.write(">", double(0.0)).await;
    puts.until_read(3).await;
    puts.finish(0).await;
    puts.finish(2).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles(), [0., 0., 9., 3.]);
}

/// A refused DATA stored nothing, but one that sends its value back may: the
/// value goes back until that one's reply, and no longer.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_value_goes_back_until_the_data_that_sent_it_is_answered() {
    let puts = Puts::to_doubles(NT_SCALAR, true);
    let fields = ["value", "control.minStep", "display.limitLow"];
    for (nth, field) in fields.into_iter().enumerate() {
        puts.write(field, double(5.0)).await;
        puts.until_read(nth + 1).await;
    }
    puts.refuse(0).await;
    puts.until_unanswered(2).await;
    puts.finish(1).await;
    puts.until_unanswered(1).await;
    puts.store(2, "value", 5.0).await;
    puts.put_theirs("value", 7.0);
    puts.write(">", double(0.0)).await;
    puts.until_read(4).await;
    puts.finish(2).await;
    puts.finish(3).await;
    puts.until_unanswered(0).await;
    assert_eq!(puts.doubles()[0], 7.0);
}

/// Whichever of two DATAs with a value is refused, the other may still have
/// it stored, and one built then does not put an older one over it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refusal_takes_no_value_from_an_unanswered_data() {
    for refused in [0, 1] {
        let puts = Puts::to_doubles(GROUP, true);
        puts.write("value", double(5.0)).await;
        puts.until_read(1).await;
        puts.write(">", double(0.0)).await;
        puts.until_read(2).await;
        puts.refuse(refused).await;
        puts.until_unanswered(1).await;
        puts.write(">", double(0.0)).await;
        puts.until_read(3).await;
        puts.finish(1 - refused).await;
        puts.finish(2).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles()[0], 5.0, "refused={refused}");
    }
}

/// A reply between a readback and its DATA leaves nothing to send over the
/// readback, which may be older than the value it told of: the put reads
/// again.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_readback_from_before_the_reply_does_not_go_back() {
    for theirs in [None, Some(7.0)] {
        let puts = Puts::to_doubles(GROUP, true);
        puts.write("value", double(5.0)).await;
        puts.until_read(1).await;
        puts.write(">", double(0.0)).await;
        puts.until_read(2).await;
        puts.target.send_modify(|t| t.held_from = 2);
        puts.write(">", double(0.0)).await;
        puts.until("the third readback", |t| t.reads == 3).await;
        puts.finish(0).await;
        puts.until_unanswered(2).await;
        puts.store(1, "value", 5.0).await;
        if let Some(theirs) = theirs {
            puts.put_theirs("value", theirs);
        }
        puts.target.send_modify(|t| t.held_from = usize::MAX);
        puts.until_read(3).await;
        puts.finish(1).await;
        puts.finish(2).await;
        puts.until_unanswered(0).await;
        assert_eq!(puts.doubles()[0], theirs.unwrap_or(5.0));
        assert_eq!(puts.target.borrow().reads, 4, "{theirs:?}");
    }
}

/// So does the value of a record in a target, beside the DATA of the whole
/// record that wrote it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_sends_a_stored_value_as_the_readback_has_it() {
    let record = Puts::to_doubles(NT_SCALAR, true).desc;
    let desc = structure(
        GROUP,
        vec![("sub", structure("", vec![("record", record)]))],
    );
    let part = |fields: Vec<(&str, PvField)>| {
        PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: fields.into_iter().map(|(n, v)| (n.into(), v)).collect(),
        })
    };
    for (newer, want) in [
        ("display.limitLow", [7., 1., 9., 5.]),
        ("value", [9., 1., 5., 5.]),
    ] {
        let puts = Puts::to(desc.clone(), default_value_for(&desc), true);
        let written = part(vec![
            ("value", double(5.0)),
            ("display", doubles("display", 5.0)),
        ]);
        puts.write("sub", part(vec![("record", written)])).await;
        puts.until_read(1).await;
        puts.write("sub.record.control.minStep", double(1.0)).await;
        puts.until_read(2).await;
        puts.store(0, "sub.record.value", 5.0).await;
        puts.finish(1).await;
        puts.until_unanswered(1).await;
        puts.put_theirs("sub.record.value", 7.0);
        puts.write(&format!("sub.record.{newer}"), double(9.0))
            .await;
        puts.until_read(3).await;
        assert!(!puts.target.borrow().over.contains(&0), "{newer}");
        puts.finish(0).await;
        puts.finish(2).await;
        puts.until_unanswered(0).await;
        let fields = [
            "value",
            "control.minStep",
            "display.limitLow",
            "display.limitHigh",
        ];
        for (field, want) in fields.into_iter().zip(want) {
            let stored = puts.stored(&format!("sub.record.{field}"));
            assert_eq!(stored, double(want), "{field} after {newer}");
        }
    }
}

/// A record may still process a DATA that a reply to another said is stored:
/// a write to another field does not end it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_write_to_another_field_leaves_a_stored_put_none_waits_for() {
    let puts = Puts::to_doubles(GROUP, true);
    let leaving = new_link();
    puts.write_by(leaving, "value", double(5.0)).await;
    puts.until_read(1).await;
    puts.write(">", double(0.0)).await;
    puts.until_read(2).await;
    puts.store(0, "value", 5.0).await;
    puts.finish(1).await;
    puts.until_unanswered(1).await;
    puts.link.detach(leaving.serial(), &crate::test_reactor());
    puts.until_unanswered(0).await;
    puts.write("control.minStep", double(1.0)).await;
    puts.until_read(3).await;
    puts.assert_marked(&["control.minStep"], "alone");
    puts.finish(2).await;
    puts.until_unanswered(0).await;
    assert!(!puts.target.borrow().over.contains(&0));
    puts.finish(0).await;
    assert_eq!(puts.doubles(), [5., 1., 0., 0.]);
}
