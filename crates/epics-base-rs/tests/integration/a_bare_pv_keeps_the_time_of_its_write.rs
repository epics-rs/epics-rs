//! A bare PV's time is the one of its last write, or of its creation before
//! the first: every read gives that one, and so did the write's own event.

use std::collections::BTreeMap;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::{ProcessVariable, PvSubscription};
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue, WallTime};

const PV: &str = "BARE";

/// A time no read after this can have made.
fn passed() -> WallTime {
    let now = WallTime::now();
    while WallTime::now() <= now {
        std::hint::spin_loop();
    }
    now
}

fn monitor(pv: &Arc<ProcessVariable>, mask: EventMask) -> EventReader {
    let added = pv.add_subscriber(1, DbFieldType::Double, mask.bits());
    added.expect("a monitor")
}

fn db_and_pv() -> (PvDatabase, Arc<ProcessVariable>) {
    let db = PvDatabase::new();
    block_on_sync(db.add_pv(PV, EpicsValue::Double(0.0)))
        .expect("no runtime here")
        .expect("the PV");
    let pv = db.find_pv(PV).expect("added");
    (db, pv)
}

/// `pv` as a GET, a monitor source and a monitor opened now read it.
fn views(pv: &Arc<ProcessVariable>) -> [Snapshot; 3] {
    let mut late = PvSubscription::open(pv.clone()).expect("a monitor");
    let first = late.try_recv_snapshot().expect("its first event");
    [pv.snapshot(), pv.posted(), first]
}

#[test]
fn every_read_after_a_write_gives_the_time_of_its_event() {
    type Write = fn(&PvDatabase, &ProcessVariable, EpicsValue);
    let writes: [(&str, Write); 6] = [
        ("set", |_, pv, v| pv.set(v).expect("set")),
        ("set_with_origin", |_, pv, v| {
            pv.set_with_origin(v, 7).expect("set_with_origin")
        }),
        ("put", |_, pv, v| pv.put(v).expect("put")),
        ("put_pv", |db, _, v| {
            let put = block_on_sync(db.put_pv(PV, v));
            put.expect("no runtime here").expect("put_pv");
        }),
        ("put_pv_and_post", |db, _, v| {
            let put = block_on_sync(db.put_pv_and_post(PV, v));
            put.expect("no runtime here").expect("put_pv_and_post");
        }),
        ("put_pv_and_post_with_origin", |db, _, v| {
            let put = block_on_sync(db.put_pv_and_post_with_origin(PV, v, 7));
            put.expect("no runtime here").expect("with an origin");
        }),
    ];
    let (db, pv) = db_and_pv();
    let mut events = monitor(&pv, EventMask::VALUE);
    for (number, (name, write)) in (1..).zip(writes) {
        let before = passed();
        write(&db, &pv, EpicsValue::Double(number.into()));
        let after = passed();
        let time = events.try_recv().expect("the write's event").time();
        assert!(before < time && time <= after, "{name}: {time:?}");
        for read in views(&pv) {
            assert_eq!(read.value, EpicsValue::Double(number.into()), "{name}");
            assert_eq!(read.timestamp, time, "{name}");
        }
    }
}

#[test]
fn a_pv_never_written_gives_the_time_of_its_creation() {
    let before = passed();
    let pv = Arc::new(ProcessVariable::new(PV, EpicsValue::Double(0.0)));
    let after = passed();
    let time = pv.snapshot().timestamp;
    assert!(before < time && time <= after, "{time:?}");
    passed();
    for read in views(&pv) {
        assert_eq!(read.timestamp, time);
        assert_eq!((read.alarm.severity, read.user_tag), (0, 0));
    }
}

/// A time its maker gave stays, the epoch too, which a source sends that has
/// none.
#[test]
fn a_time_given_with_the_value_stays() {
    for time in [WallTime::UNIX_EPOCH, passed()] {
        let given = Snapshot::new(EpicsValue::Double(1.0), 4, 2, time);
        let pv = Arc::new(ProcessVariable::from_snapshot(PV, given.clone()));
        let written = Arc::new(ProcessVariable::new(PV, EpicsValue::Double(0.0)));
        written.set_snapshot(given.clone()).expect("the write");
        for pv in [pv, written] {
            for read in views(&pv) {
                assert_eq!(read.timestamp, time);
                assert_eq!(read.alarm, given.alarm);
            }
        }
    }
}

/// `TSEL` naming a bare PV, and a device-time input that reads one.
#[epics_macros_rs::epics_test]
async fn a_record_takes_the_time_of_the_bare_pv_s_write() {
    let text = r#"
        record(ai, "TSEL") { field(TSEL, "BARE.TIME") }
        record(ai, "INP") { field(INP, "BARE") field(TSE, "-2") }
    "#;
    let builder = IocBuilder::new().pv(PV, EpicsValue::Double(0.0));
    let builder = builder.db_string(text, &HashMap::new()).expect("records");
    let (db, _) = builder.build().await.expect("the IOC");
    let pv = db.find_pv(PV).expect("added");
    let mut written = pv.snapshot().timestamp;
    for value in [1.0, 2.0] {
        passed();
        for record in ["TSEL", "INP"] {
            db.process_record_with_links(record, &mut ProcStack::new())
                .await
                .expect("the record processes");
            let time = db.get_record(record).expect("loaded").read().common.time;
            assert_eq!(time, written, "{record} before {value}");
        }
        pv.set(EpicsValue::Double(value)).expect("set");
        written = pv.snapshot().timestamp;
    }
}

/// `set` stores no alarm: one it takes away is a change the alarm monitors
/// are told of, and one that was not there is none.
#[test]
fn a_set_that_clears_an_alarm_tells_the_alarm_monitors() {
    let pv = Arc::new(ProcessVariable::new(PV, EpicsValue::Double(0.0)));
    let mut alarms = monitor(&pv, EventMask::ALARM);
    pv.set(EpicsValue::Double(1.0)).expect("set");
    assert!(alarms.try_recv().is_err(), "no alarm changed");
    let major = Snapshot::new(EpicsValue::Double(2.0), 3, 2, WallTime::now());
    pv.set_snapshot(major).expect("the alarm");
    assert_eq!(alarms.try_recv().expect("the alarm").sevr(), 2);
    pv.set(EpicsValue::Double(3.0)).expect("set");
    let cleared = alarms.try_recv().expect("the alarm's end");
    assert_eq!(cleared.sevr(), 0);
    assert_eq!(cleared.time(), pv.snapshot().timestamp);
    pv.set(EpicsValue::Double(4.0)).expect("set");
    assert!(alarms.try_recv().is_err(), "no alarm changed");
}

/// The alarm a PV's open monitors are told of is the one a GET and a monitor
/// opened after it read, at its time.
#[test]
fn an_alarm_posted_alone_is_read_after_it() {
    let (db, pv) = db_and_pv();
    let mut alarms = monitor(&pv, EventMask::ALARM);
    let mut values = monitor(&pv, EventMask::VALUE);
    let mut acked = Snapshot::new(EpicsValue::Double(1.0), 3, 1, passed());
    (acked.alarm.ackt, acked.alarm.acks) = (Some(1), Some(2));
    acked.alarm.amsg = "old".into();
    pv.set_snapshot(acked).expect("the alarm before");
    for reader in [&mut alarms, &mut values] {
        assert_eq!(reader.try_recv().expect("the write's event").sevr(), 1);
    }
    passed();
    db.post_alarm(PV, 3, 9).expect("a bare PV");
    let event = alarms.try_recv().expect("the alarm's event");
    assert!(values.try_recv().is_err(), "no value changed");
    assert_eq!((event.sevr(), event.stat()), (3, 9));
    for read in views(&pv) {
        assert_eq!(read.value, EpicsValue::Double(1.0));
        assert_eq!((read.alarm.severity, read.alarm.status), (3, 9));
        assert_eq!((read.alarm.ackt, read.alarm.acks), (Some(1), Some(2)));
        assert_eq!((read.alarm.amsg.as_str(), read.user_tag), ("", 0));
        assert_eq!(read.timestamp, event.time());
    }
    pv.set(EpicsValue::Double(2.0)).expect("set");
    assert_eq!(alarms.try_recv().expect("the alarm's end").sevr(), 0);
}

/// An alarm is no value of the source: what waits for one still does.
#[test]
fn an_alarm_makes_no_pv_current() {
    let outdated = ProcessVariable::new(PV, EpicsValue::Double(1.0));
    outdated.outdate();
    let pending = ProcessVariable::new(PV, EpicsValue::Double(1.0)).pending();
    for pv in [outdated, pending] {
        pv.post_alarm(3, 9);
        assert!(!pv.is_current());
        assert!(pv.read_snapshot_local().is_none());
    }
}

/// Reads beside 1,000 writes: no value has two times, and the times follow
/// the order of the writes.
#[test]
fn no_value_has_two_times_beside_a_writer() {
    let pv = Arc::new(ProcessVariable::new(PV, EpicsValue::Double(0.0)));
    let mut events = monitor(&pv, EventMask::VALUE);
    let done = AtomicBool::new(false);
    let mut times = BTreeMap::new();
    let mut seen = |value: &EpicsValue, time: WallTime| {
        let &EpicsValue::Double(number) = value else {
            panic!("{value:?}");
        };
        let first = *times.entry(number as u32).or_insert(time);
        assert_eq!(first, time, "{number}");
    };
    std::thread::scope(|scope| {
        scope.spawn(|| {
            for number in 1..=1000 {
                pv.set(EpicsValue::Double(number.into())).expect("set");
            }
            done.store(true, Ordering::Release);
        });
        loop {
            let last = done.load(Ordering::Acquire);
            while let Ok(event) = events.try_recv() {
                seen(event.value().as_value().expect("by value"), event.time());
            }
            let read = pv.snapshot();
            seen(&read.value, read.timestamp);
            if last {
                break;
            }
        }
    });
    assert!(times.contains_key(&1000));
    assert!(times.values().is_sorted(), "{times:?}");
}

/// Two writers at once: a later write never has an earlier time.
#[test]
fn the_times_of_two_writers_follow_their_writes() {
    let pv = ProcessVariable::new(PV, EpicsValue::Double(0.0));
    std::thread::scope(|scope| {
        let writers = [1.0, 2.0].map(|value| {
            let pv = &pv;
            scope.spawn(move || {
                for _ in 0..5000 {
                    pv.set(EpicsValue::Double(value)).expect("set");
                }
            })
        });
        let mut last = pv.snapshot().timestamp;
        while !writers.iter().all(|writer| writer.is_finished()) {
            let time = pv.snapshot().timestamp;
            assert!(time >= last, "{last:?} then {time:?}");
            last = time;
        }
    });
}
