//! A monitor's server-side channel filters (`record._options._filter`).
//!
//! The filters are the database's, which judge a field log: value, time,
//! alarm and event mask. [`MonitorFilter`] makes that log for an update and
//! sends the update itself along with it, so what a filter passes reaches the
//! client as the source posted it, whatever the type of its value, and what
//! `sync` held back goes out with its own time and alarm. Only a filter that
//! replaces the value (`arr`, `ts`'s value modes) converts it.
//!
//! The filters choose among the values, times and alarms posted; metadata is
//! outside that choice, as a `DBE_PROPERTY` event is. So each frame has the
//! newest metadata, whichever update it sends.

use std::sync::Arc;

use epics_base_rs::server::database::filters::{FilterChain, FilteredMonitorEvent};
use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::EpicsValue;
use epics_base_rs::types::WallTime;

use super::source::{MonitorUpdate, PostValue};
use crate::leaf_convert::{epics_value_to_pv_leaf, pv_leaf_to_epics_value};
use crate::proto::BitSet;
use crate::pvdata::encode::marked_wire_changed_bitset;
use crate::pvdata::{FieldDesc, PvField, ScalarValue};

/// What the chain made of one update.
pub(super) enum Filtered {
    /// The value to send and the fields it marks.
    Send(PostValue, Arc<BitSet>),
    Dropped,
    /// A filter replaced the value by one the monitor's type cannot hold.
    Misfit,
}

/// The fields that describe the value.
const METADATA: [&str; 5] = [
    "display",
    "control",
    "valueAlarm",
    "descriptor",
    "value.choices",
];

/// The class of an event that marks a field with none of its own.
const VALUE: EventMask = EventMask::from_bits(EventMask::VALUE.bits() | EventMask::LOG.bits());

/// The chain of one MONITOR op, and what its filters need of the updates
/// before.
pub(super) struct MonitorFilter {
    /// The filters that keep the value: `dbnd`, `dec`, `sync`, `utag` and
    /// `ts`'s generate mode.
    pre: FilterChain,
    /// The filters that replace it: `arr` and `ts`'s value modes.
    post: FilterChain,
    intro: Arc<FieldDesc>,
    /// The marks of `value`, of `timeStamp` and of [`METADATA`] under the
    /// op's request.
    value_marks: BitSet,
    time_marks: BitSet,
    metadata_marks: BitSet,
    /// Per bit, the class of an event that marks it.
    classes: Vec<EventMask>,
    /// The last alarm a source marked, so that an update marking the same one
    /// again is no alarm event.
    alarm: Option<PvField>,
    /// The number of the last update given, counting from 1.
    given: u64,
    /// The number of the update last sent, not counting property events.
    sent: u64,
    /// Per bit, the number of the last update that marked it. The client is
    /// owed those later than `sent`: a dropped update's, and those of an
    /// update newer than the one `sync` let out.
    marked_by: Vec<u64>,
    /// The metadata marked since the last frame.
    metadata_owed: BitSet,
}

/// An update on its way through the chain.
#[derive(Clone)]
struct Posted {
    number: u64,
    value: PostValue,
}

impl MonitorFilter {
    /// `None` for an empty chain: such a monitor has no filter to run.
    pub(super) fn new(
        chain: &FilterChain,
        intro: &Arc<FieldDesc>,
        request: &BitSet,
    ) -> Option<Self> {
        if chain.is_empty() {
            return None;
        }
        let (pre, post) = chain.split();
        let marks = |paths: &[&str]| {
            let paths: Vec<String> = paths.iter().map(|p| p.to_string()).collect();
            marked_wire_changed_bitset(intro, &paths, request)
        };
        let mut classes = vec![VALUE; intro.total_bits()];
        // The root bit marks nothing.
        classes[0] = EventMask::NONE;
        let mut class = |path, mask| {
            if let Some((start, end)) = intro.bit_span_for_path(path) {
                classes[start..end].fill(mask);
            }
        };
        for path in METADATA {
            class(path, EventMask::PROPERTY);
        }
        class("alarm", EventMask::ALARM);
        class("timeStamp", EventMask::NONE);
        Some(Self {
            pre,
            post,
            intro: intro.clone(),
            value_marks: marks(&["value"]),
            time_marks: marks(&["timeStamp"]),
            metadata_marks: marks(&METADATA),
            classes,
            alarm: None,
            given: 0,
            sent: 0,
            marked_by: vec![0; intro.total_bits()],
            metadata_owed: BitSet::new(),
        })
    }

    /// Run the chain on `update`, whose frame would mark `changed`.
    pub(super) fn run(&mut self, update: MonitorUpdate, changed: Arc<BitSet>) -> Filtered {
        let mask = self.event_mask(&update);
        let log = log_of(&update.value, mask);
        self.given += 1;
        for bit in changed.iter() {
            if self.metadata_marks.get(bit) {
                self.metadata_owed.set(bit);
            } else {
                self.marked_by[bit] = self.given;
            }
        }
        let given = Arc::new(Posted {
            number: self.given,
            value: update.value,
        });
        let event = FilteredMonitorEvent::carrying(log, given.clone());
        let Some(passed) = self.pre.apply(event) else {
            return Filtered::Dropped;
        };
        let Some(posted) = passed.carried.and_then(|c| c.downcast::<Posted>().ok()) else {
            return Filtered::Misfit;
        };
        let number = posted.number;
        let newer = (number != self.given).then_some(given);
        let mut value = Arc::unwrap_or_clone(posted).value;
        if let Some(newer) = newer {
            let mut held = value.into_owned();
            for path in METADATA {
                if let (Some(old), Some(new)) =
                    (field_mut(&mut held, path), field(&newer.value, path))
                {
                    old.clone_from(new);
                }
            }
            value = held.into();
        }
        let mut marks = BitSet::new();
        let mut log = passed.event;
        if member(&value, "timeStamp").is_some() && log.time() != time_of(&value) {
            let mut stamped = value.into_owned();
            set_time(&mut stamped, log.time());
            value = stamped.into();
            marks.union_with(&self.time_marks);
        }
        if let Some(input) = self.post_input(&value) {
            let Some(input) = input else {
                return Filtered::Misfit;
            };
            log.set_value(input);
            let Some(replaced) = self.post.apply(FilteredMonitorEvent::new(log)) else {
                return Filtered::Dropped;
            };
            let replaced = replaced.event.value();
            let Some(v) = replaced
                .as_value()
                .and_then(|v| with_value_leaf(value.into_owned(), epics_value_to_pv_leaf(v)))
                .filter(|v| value_leaf_fits(v, &self.intro))
            else {
                return Filtered::Misfit;
            };
            value = v.into();
            if self.post.log_type().is_some() {
                marks.union_with(&self.value_marks);
            }
        }
        if mask == EventMask::PROPERTY {
            marks.union_with(&changed);
        } else {
            for (bit, by) in self.marked_by.iter().enumerate() {
                if *by > self.sent {
                    marks.set(bit);
                }
            }
            self.sent = number;
        }
        marks.union_with(&std::mem::take(&mut self.metadata_owed));
        Filtered::Send(value, Arc::new(marks))
    }

    /// What the filters that replace the value run on: `None` where `value`
    /// has nothing for them to replace, `Some(None)` where they cannot carry
    /// what it has.
    fn post_input(&self, value: &PvField) -> Option<Option<EpicsValue>> {
        if self.post.is_empty() {
            return None;
        }
        if self.post.log_type().is_some() {
            // `ts` writes the time over the value without reading it.
            return Some(Some(EpicsValue::Long(0)));
        }
        let leaf = value_leaf(value)?;
        let elements = match leaf {
            PvField::ScalarArray(items) => items.len(),
            PvField::ScalarArrayTyped(items) => items.len(),
            _ => 0,
        };
        (elements > 0).then(|| pv_leaf_to_epics_value(leaf))
    }

    /// The `DBE_*` class of the event `update` stands for, which its source
    /// said by the fields it marked. An alarm marked along with the value is
    /// an alarm event only when it differs from the last one, and metadata
    /// marked along with either is part of that event.
    fn event_mask(&mut self, update: &MonitorUpdate) -> EventMask {
        let marked = match &update.marked {
            None => VALUE | EventMask::ALARM,
            Some(marks) => (marks.bits_in(&self.intro).iter())
                .filter_map(|bit| self.classes.get(bit))
                .fold(EventMask::NONE, |all, one| all | *one),
        };
        let mut alarm_changed = false;
        if marked.intersects(EventMask::ALARM)
            && let Some(alarm) = member(&update.value, "alarm")
            && self.alarm.as_ref() != Some(alarm)
        {
            self.alarm = Some(alarm.clone());
            alarm_changed = true;
        }
        if marked.intersects(VALUE) {
            match alarm_changed {
                true => VALUE | EventMask::ALARM,
                false => VALUE,
            }
        } else if marked.intersects(EventMask::ALARM) {
            EventMask::ALARM
        } else if marked.intersects(EventMask::PROPERTY) {
            EventMask::PROPERTY
        } else {
            VALUE
        }
    }
}

/// The field log of an update. A value that is not one number or string
/// travels as a log that holds none, as the database posts an array.
fn log_of(value: &PvField, mask: EventMask) -> MonitorEvent {
    let number = match value_leaf(value) {
        Some(PvField::Scalar(ScalarValue::Boolean(b))) => Some(EpicsValue::UChar(u8::from(*b))),
        Some(leaf @ PvField::Scalar(_)) => pv_leaf_to_epics_value(leaf),
        // An NTEnum's value is its index.
        Some(PvField::Structure(e)) => e.get_field("index").and_then(pv_leaf_to_epics_value),
        _ => None,
    };
    let alarm = member(value, "alarm");
    let severity = alarm.map_or(0, |a| int(a, "severity"));
    let mut snap = Snapshot::new(
        number.unwrap_or_else(|| EpicsValue::DoubleArray(Vec::new().into())),
        // `alarm.status` is `alarm_t`'s own set of codes, not the database's.
        0,
        severity.try_into().unwrap_or(0),
        time_of(value),
    );
    if let Some(PvField::Scalar(ScalarValue::String(m))) = alarm.and_then(|a| member(a, "message"))
    {
        snap.alarm.amsg = m.to_string();
    }
    snap.user_tag = member(value, "timeStamp").map_or(0, |t| int(t, "userTag")) as i32;
    MonitorEvent::post_log(&snap, 0, mask)
}

fn member<'a>(value: &'a PvField, name: &str) -> Option<&'a PvField> {
    match value {
        PvField::Structure(s) => s.get_field(name),
        _ => None,
    }
}

fn field<'a>(value: &'a PvField, path: &str) -> Option<&'a PvField> {
    path.split('.').try_fold(value, member)
}

fn field_mut<'a>(value: &'a mut PvField, path: &str) -> Option<&'a mut PvField> {
    path.split('.').try_fold(value, |of, name| match of {
        PvField::Structure(s) => s.get_field_mut(name),
        _ => None,
    })
}

fn int(of: &PvField, name: &str) -> i64 {
    match member(of, name) {
        Some(PvField::Scalar(ScalarValue::Int(v))) => i64::from(*v),
        Some(PvField::Scalar(ScalarValue::Long(v))) => *v,
        _ => 0,
    }
}

fn time_of(value: &PvField) -> WallTime {
    let Some(t) = member(value, "timeStamp") else {
        return WallTime::UNIX_EPOCH;
    };
    WallTime::from_unix(
        int(t, "secondsPastEpoch").try_into().unwrap_or(0),
        int(t, "nanoseconds").try_into().unwrap_or(0),
    )
}

fn set_time(value: &mut PvField, time: WallTime) {
    let PvField::Structure(s) = value else {
        return;
    };
    let Some(PvField::Structure(t)) = s.get_field_mut("timeStamp") else {
        return;
    };
    let mut put = |name, v| {
        if let Some(slot) = t.get_field_mut(name) {
            *slot = PvField::Scalar(v);
        }
    };
    put(
        "secondsPastEpoch",
        ScalarValue::Long(time.unix_secs() as i64),
    );
    put("nanoseconds", ScalarValue::Int(time.subsec_nanos() as i32));
}

/// The field a filter's value stands for: `value`'s own member of that name,
/// or a bare scalar or array itself.
fn value_leaf(value: &PvField) -> Option<&PvField> {
    match value {
        PvField::Scalar(_) | PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_) => Some(value),
        _ => member(value, "value"),
    }
}

/// `value` with `leaf` in place of its [`value_leaf`].
fn with_value_leaf(mut value: PvField, leaf: PvField) -> Option<PvField> {
    match &mut value {
        PvField::Scalar(_) | PvField::ScalarArray(_) | PvField::ScalarArrayTyped(_) => value = leaf,
        PvField::Structure(s) => *s.get_field_mut("value")? = leaf,
        _ => return None,
    }
    Some(value)
}

/// Whether `value`'s [`value_leaf`] is of the very type `desc` gives it. The
/// encoder would convert or refuse another one.
fn value_leaf_fits(value: &PvField, desc: &FieldDesc) -> bool {
    let leaf_desc = match desc {
        FieldDesc::Structure { fields, .. } => {
            fields.iter().find_map(|(k, d)| (k == "value").then_some(d))
        }
        _ => Some(desc),
    };
    match (value_leaf(value), leaf_desc) {
        (Some(PvField::Scalar(v)), Some(FieldDesc::Scalar(t))) => v.scalar_type() == *t,
        (Some(PvField::ScalarArray(items)), Some(FieldDesc::ScalarArray(t))) => {
            items.iter().all(|v| v.scalar_type() == *t)
        }
        (Some(PvField::ScalarArrayTyped(items)), Some(FieldDesc::ScalarArray(t))) => {
            items.scalar_type() == *t
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::super::source::Marks;
    use super::*;
    use crate::pvdata::{PvStructure, ScalarType, TypedScalarArray};
    use epics_base_rs::server::database::filters::parse_filter_chain;

    fn structure(id: &str, fields: Vec<(&str, PvField)>) -> PvField {
        let mut s = PvStructure::new(id);
        s.fields = fields.into_iter().map(|(k, v)| (k.into(), v)).collect();
        PvField::Structure(s)
    }

    /// `{value, alarm, timeStamp, display}` holding `value`, posted at `secs`
    /// with `severity`.
    fn nt(value: PvField, severity: i32, secs: i64) -> PvField {
        structure(
            "epics:nt/NTScalar:1.0",
            vec![
                ("value", value),
                (
                    "alarm",
                    structure(
                        "alarm_t",
                        vec![
                            ("severity", PvField::Scalar(ScalarValue::Int(severity))),
                            ("status", PvField::Scalar(ScalarValue::Int(0))),
                            ("message", PvField::Scalar(ScalarValue::String("".into()))),
                        ],
                    ),
                ),
                (
                    "timeStamp",
                    structure(
                        "time_t",
                        vec![
                            ("secondsPastEpoch", PvField::Scalar(ScalarValue::Long(secs))),
                            ("nanoseconds", PvField::Scalar(ScalarValue::Int(5))),
                            ("userTag", PvField::Scalar(ScalarValue::Int(0))),
                        ],
                    ),
                ),
                (
                    "display",
                    structure(
                        "",
                        vec![("units", PvField::Scalar(ScalarValue::String("V".into())))],
                    ),
                ),
            ],
        )
    }

    fn double(v: f64) -> PvField {
        PvField::Scalar(ScalarValue::Double(v))
    }

    struct Bench {
        filter: MonitorFilter,
        intro: Arc<FieldDesc>,
        all: BitSet,
    }

    impl Bench {
        /// The monitor of a client that asked for every field of a source
        /// whose values look like `like` under `chain`.
        fn new(chain: &str, like: &PvField, value: FieldDesc) -> Self {
            let mut desc = like.descriptor();
            if let FieldDesc::Structure { fields, .. } = &mut desc {
                let mut with: Vec<_> = fields.to_vec();
                with[0].1 = value;
                *fields = with.into();
            }
            let intro = Arc::new(desc);
            let mut all = BitSet::new();
            (0..intro.total_bits()).for_each(|b| all.set(b));
            Self {
                filter: MonitorFilter::new(&parse_filter_chain(chain), &intro, &all).unwrap(),
                intro,
                all,
            }
        }

        fn double(chain: &str) -> Self {
            Self::new(
                chain,
                &nt(double(0.0), 0, 0),
                FieldDesc::Scalar(ScalarType::Double),
            )
        }

        fn bits(&self, marked: &[&str]) -> BitSet {
            let marked: Vec<String> = marked.iter().map(|m| m.to_string()).collect();
            marked_wire_changed_bitset(&self.intro, &marked, &self.all)
        }

        /// Post `value` with `marked`: what the client is sent, or `None`.
        fn post(&mut self, value: PvField, marked: &[&str]) -> Option<(PvField, BitSet)> {
            let changed = Arc::new(self.bits(marked));
            let update = MonitorUpdate {
                value: value.into(),
                marked: Some(Marks::Owned(marked.iter().map(|m| m.to_string()).collect())),
                type_changed: false,
                rights_changed: false,
                overrun: Vec::new(),
            };
            match self.filter.run(update, changed) {
                Filtered::Send(v, changed) => Some((v.into_owned(), (*changed).clone())),
                Filtered::Dropped => None,
                Filtered::Misfit => panic!("the monitor was ended"),
            }
        }

        /// Post `value` as a record's new value: the value it is sent.
        fn value(&mut self, value: PvField) -> Option<PvField> {
            let sent = self.post(value, &["value", "alarm", "timeStamp"])?;
            member(&sent.0, "value").cloned()
        }
    }

    #[test]
    fn an_empty_chain_makes_no_filter() {
        let intro = Arc::new(FieldDesc::Scalar(ScalarType::Double));
        assert!(MonitorFilter::new(&FilterChain::new(), &intro, &BitSet::new()).is_none());
    }

    /// By the member a mark is of, whichever way it is given: a member that
    /// only begins as `display` does is a value.
    #[test]
    fn an_event_is_of_the_class_of_the_members_marked() {
        const ALARM: EventMask = EventMask::ALARM;
        let int = PvField::Scalar(ScalarValue::Int(1));
        let choices = structure(
            "enum_t",
            vec![("index", int.clone()), ("choices", int.clone())],
        );
        let mut value = nt(choices, 1, 1);
        if let PvField::Structure(s) = &mut value {
            let units = structure("", vec![("units", int.clone())]);
            s.fields
                .extend([("display".into(), units), ("display.x".into(), int)]);
        }
        let desc = Arc::new(value.descriptor());
        let chain = parse_filter_chain(r#"{"dec":{"n":2}}"#);
        for (paths, class) in [
            (&["value.index"][..], VALUE),
            (&["value.choices"], EventMask::PROPERTY),
            (&["value"], VALUE),
            (&["alarm.severity"], ALARM),
            (&["alarm"], ALARM),
            (&["value.index", "alarm"], VALUE | ALARM),
            (&["display.units"], EventMask::PROPERTY),
            (&["display", "alarm.severity"], ALARM),
            (&["display.x"], VALUE),
            (&["timeStamp"], VALUE),
            (&["alarm", "timeStamp"], ALARM),
        ] {
            let paths: Vec<String> = paths.iter().map(|p| p.to_string()).collect();
            let bits = Arc::new(crate::pvdata::encode::marked_changed_bitset(&desc, &paths));
            let desc = desc.clone();
            for marks in [Marks::Owned(paths), Marks::Bits { desc, bits }] {
                let mut update = MonitorUpdate::from(value.clone());
                update.marked = Some(marks.clone());
                let mut filter =
                    MonitorFilter::new(&chain, &value.descriptor().into(), &BitSet::new());
                assert_eq!(
                    filter.as_mut().unwrap().event_mask(&update),
                    class,
                    "{marks:?}"
                );
            }
        }
    }

    #[test]
    fn a_passed_update_marks_what_the_dropped_ones_before_it_marked() {
        let mut m = Bench::double(r#"{"dec":{"n":3}}"#);
        assert!(m.post(nt(double(1.0), 0, 1), &["value"]).is_some());
        assert!(
            m.post(nt(double(1.0), 0, 2), &["value", "alarm.message"])
                .is_none()
        );
        assert!(
            m.post(nt(double(1.0), 0, 2), &["value", "timeStamp"])
                .is_none()
        );
        let (_, marks) = m.post(nt(double(2.0), 0, 2), &["value"]).unwrap();
        assert_eq!(marks, m.bits(&["value", "alarm.message", "timeStamp"]));
        // Paid once: the next frame marks its own again.
        assert!(m.post(nt(double(3.0), 0, 2), &["value"]).is_none());
        assert!(m.post(nt(double(3.0), 0, 2), &["value"]).is_none());
        let (_, marks) = m.post(nt(double(4.0), 0, 2), &["value"]).unwrap();
        assert_eq!(marks, m.bits(&["value"]));
    }

    #[test]
    fn a_value_sync_held_goes_out_with_its_own_time_and_alarm() {
        use epics_base_rs::server::database::filters::sync::db_state_registry as states;
        for (mode, state) in [("before", "mf_before"), ("last", "mf_last")] {
            let on_at_first = mode == "last";
            states().set(state, on_at_first);
            let mut m = Bench::double(&format!(r#"{{"sync":{{"m":"{mode}","s":"{state}"}}}}"#));
            m.post(nt(double(0.0), 0, 100), &["value"]);
            let held = nt(double(1.0), 2, 101);
            m.post(held.clone(), &["value", "alarm", "timeStamp"]);
            states().set(state, !on_at_first);
            let (sent, marks) = m.post(nt(double(2.0), 0, 102), &["value"]).unwrap();
            assert_eq!(sent, held, "{mode}");
            assert_eq!(marks, m.bits(&["value", "alarm", "timeStamp"]), "{mode}");
        }
    }

    /// `nt` with `units` in its display.
    fn in_units(mut value: PvField, units: &str) -> PvField {
        *field_mut(&mut value, "display.units").unwrap() =
            PvField::Scalar(ScalarValue::String(units.into()));
        value
    }

    #[test]
    fn a_value_sync_held_goes_out_with_the_newest_metadata() {
        use epics_base_rs::server::database::filters::sync::db_state_registry as states;
        for posted_alone in [true, false] {
            states().set("mf_units", false);
            let mut m = Bench::double(r#"{"sync":{"m":"before","s":"mf_units"}}"#);
            let all = ["value", "alarm", "timeStamp", "display"];
            m.post(nt(double(1.0), 2, 101), &all);
            if posted_alone {
                let (sent, marks) = m
                    .post(in_units(nt(double(1.0), 2, 101), "mA"), &["display"])
                    .unwrap();
                assert_eq!(sent, in_units(nt(double(1.0), 2, 101), "mA"));
                assert_eq!(marks, m.bits(&["display"]));
            }
            states().set("mf_units", true);
            let trigger = in_units(nt(double(2.0), 0, 102), "mA");
            let (sent, marks) = m.post(trigger, &all).unwrap();
            assert_eq!(sent, in_units(nt(double(1.0), 2, 101), "mA"));
            assert_eq!(marks, m.bits(&all));
        }
    }

    /// The frame of a held update cannot tell what an update after it, that
    /// another filter dropped, had marked.
    #[test]
    fn a_held_update_leaves_a_later_ones_marks_owed() {
        use epics_base_rs::server::database::filters::sync::db_state_registry as states;
        states().set("mf_owed", false);
        let mut m = Bench::double(r#"{"dec":{"n":2},"sync":{"m":"before","s":"mf_owed"}}"#);
        let value = &["value"][..];
        assert!(m.post(nt(double(1.0), 0, 0), value).is_none());
        assert!(m.post(nt(double(2.0), 2, 0), &["value", "alarm"]).is_none());
        states().set("mf_owed", true);
        let (sent, _) = m.post(nt(double(3.0), 2, 0), value).unwrap();
        assert_eq!(sent, nt(double(1.0), 0, 0));
        assert!(m.post(nt(double(4.0), 2, 0), value).is_none());
        states().set("mf_owed", false);
        assert!(m.post(nt(double(5.0), 2, 0), value).is_none());
        assert!(m.post(nt(double(6.0), 2, 0), value).is_none());
        states().set("mf_owed", true);
        let (sent, marks) = m.post(nt(double(7.0), 2, 0), value).unwrap();
        assert_eq!(sent, nt(double(5.0), 2, 0));
        assert_eq!(marks, m.bits(&["value", "alarm"]));
    }

    #[test]
    fn a_property_update_does_not_carry_a_dropped_value() {
        use epics_base_rs::server::database::filters::sync::db_state_registry as states;
        let tagged = |v: f64, tag: i32| {
            let mut value = nt(double(v), 0, 1);
            *field_mut(&mut value, "timeStamp.userTag").unwrap() =
                PvField::Scalar(ScalarValue::Int(tag));
            value
        };
        // Each passes 1.0, whose tag and state are set, and 20.0, and drops
        // 2.0 between them.
        for chain in [
            r#"{"dbnd":{"d":10}}"#,
            r#"{"dec":{"n":2}}"#,
            r#"{"sync":{"m":"while","s":"mf_prop"}}"#,
            r#"{"utag":{"M":1,"V":1}}"#,
        ] {
            let mut m = Bench::double(chain);
            states().set("mf_prop", true);
            assert!(m.post(tagged(1.0, 1), &["value"]).is_some(), "{chain}");
            states().set("mf_prop", false);
            assert!(m.post(tagged(2.0, 0), &["value"]).is_none(), "{chain}");
            let (_, marks) = m.post(tagged(2.0, 0), &["display"]).unwrap();
            assert_eq!(marks, m.bits(&["display"]), "{chain}");
            states().set("mf_prop", true);
            let (sent, marks) = m.post(tagged(20.0, 1), &["alarm", "value"]).unwrap();
            assert_eq!(member(&sent, "value"), Some(&double(20.0)), "{chain}");
            assert_eq!(marks, m.bits(&["value", "alarm"]), "{chain}");
        }
    }

    #[test]
    fn a_filter_that_keeps_the_value_serves_every_type() {
        let choices = PvField::ScalarArray(vec![ScalarValue::String("off".into())]);
        let en = structure(
            "enum_t",
            vec![
                ("index", PvField::Scalar(ScalarValue::Int(0))),
                ("choices", choices),
            ],
        );
        let values = [
            en,
            PvField::Scalar(ScalarValue::Boolean(true)),
            PvField::ScalarArray(vec![]),
            PvField::ScalarArray(vec![ScalarValue::Boolean(true)]),
            PvField::ScalarArrayTyped(TypedScalarArray::UInt(vec![].into())),
            PvField::Scalar(ScalarValue::UInt(0xdead_beef)),
        ];
        for value in values {
            for chain in [
                r#"{"dec":{"n":2}}"#,
                r#"{"dbnd":{"d":0.5}}"#,
                r#"{"ts":{}}"#,
            ] {
                let mut m = Bench::new(chain, &nt(value.clone(), 0, 1), value.descriptor());
                assert_eq!(
                    m.value(nt(value.clone(), 0, 1)),
                    Some(value.clone()),
                    "{chain}"
                );
            }
        }
    }

    #[test]
    fn a_property_update_passes_the_filters_that_judge_values() {
        let mut m = Bench::double(r#"{"dec":{"n":2}}"#);
        assert!(m.post(nt(double(1.0), 0, 1), &["value"]).is_some());
        assert!(m.post(nt(double(1.0), 0, 1), &["display.units"]).is_some());
        // Neither did it take a turn of the count, nor does one that marks a
        // value as well pass as a property.
        assert!(
            m.post(nt(double(2.0), 0, 2), &["value", "display.units"])
                .is_none()
        );
        assert!(m.post(nt(double(3.0), 0, 2), &["value"]).is_some());
    }

    #[test]
    fn an_alarm_change_passes_a_deadband_and_a_repeated_alarm_does_not() {
        let mut m = Bench::double(r#"{"dbnd":{"d":10}}"#);
        assert!(m.value(nt(double(1.0), 0, 1)).is_some());
        assert!(m.value(nt(double(2.0), 0, 2)).is_none());
        assert!(m.value(nt(double(3.0), 2, 3)).is_some());
        assert!(m.value(nt(double(4.0), 2, 4)).is_none());
    }

    #[test]
    fn ts_generate_stamps_the_update_and_marks_the_stamp() {
        let mut m = Bench::double(r#"{"ts":{}}"#);
        let (sent, marks) = m.post(nt(double(42.5), 0, 1), &["value"]).unwrap();
        assert!(time_of(&sent).unix_secs() > 1_000_000_000);
        assert_eq!(member(&sent, "value"), Some(&double(42.5)));
        assert_eq!(marks, {
            let mut want = m.bits(&["value"]);
            want.union_with(&m.filter.time_marks);
            want
        });
    }

    #[test]
    fn arr_slices_an_array_and_leaves_what_has_no_elements() {
        let ints = |v: &[u32]| PvField::ScalarArrayTyped(TypedScalarArray::UInt(v.to_vec().into()));
        let mut m = Bench::new(
            r#"{"arr":{"s":1}}"#,
            &nt(ints(&[]), 0, 1),
            FieldDesc::ScalarArray(ScalarType::UInt),
        );
        assert_eq!(m.value(nt(ints(&[1, 2]), 0, 1)), Some(ints(&[2])));
        let boxed = PvField::ScalarArray(vec![ScalarValue::UInt(1), ScalarValue::UInt(2)]);
        assert_eq!(m.value(nt(boxed, 0, 1)), Some(ints(&[2])));
        assert_eq!(m.value(nt(ints(&[]), 0, 1)), Some(ints(&[])));
        let empty = PvField::ScalarArray(vec![]);
        assert_eq!(m.value(nt(empty.clone(), 0, 1)), Some(empty));

        let mut m = Bench::double(r#"{"arr":{"s":1}}"#);
        assert_eq!(m.value(nt(double(1.0), 0, 1)), Some(double(1.0)));
    }

    #[test]
    fn arr_keeps_a_char_array_signed() {
        let bytes = |v: &[i8]| PvField::ScalarArrayTyped(TypedScalarArray::Byte(v.to_vec().into()));
        let mut m = Bench::new(
            r#"{"arr":{"s":1}}"#,
            &nt(bytes(&[]), 0, 1),
            FieldDesc::ScalarArray(ScalarType::Byte),
        );
        assert_eq!(
            m.value(nt(bytes(&[10, -56, 30]), 0, 1)),
            Some(bytes(&[-56, 30]))
        );
    }

    /// `ts`'s value modes send a time for the value, which only a channel of
    /// that very type can carry.
    #[test]
    fn a_value_the_monitor_cannot_carry_ends_it() {
        let run = |value: PvField, ty| {
            let mut m = Bench::new(r#"{"ts":{"num":"sec"}}"#, &nt(value.clone(), 0, 7), ty);
            let changed = Arc::new(BitSet::new());
            m.filter.run(MonitorUpdate::from(nt(value, 0, 7)), changed)
        };
        assert!(matches!(
            run(double(1.0), FieldDesc::Scalar(ScalarType::Double)),
            Filtered::Misfit
        ));
    }
}
