//! A PUT to a mailbox PV (a PV the database holds with no record behind it).

use super::*;
use crate::pvdata::encode::default_value_for;
use crate::server_native::ChannelContext;
use epics_base_rs::runtime::task::block_on_sync;

const PV: &str = "MB:PV";

async fn mailbox(initial: EpicsValue) -> PvDatabaseSource {
    let db = Arc::new(PvDatabase::new());
    db.add_pv(PV, initial).await.unwrap();
    PvDatabaseSource::new(db)
}

fn at<'a>(v: &'a mut PvField, path: &str) -> &'a mut PvField {
    path.split('.').fold(v, |v, name| match v {
        PvField::Structure(s) => s.get_field_mut(name).expect(path),
        _ => panic!("{path}"),
    })
}

fn leaf(v: &PvField, path: &str) -> PvField {
    at(&mut v.clone(), path).clone()
}

fn ctx() -> ChannelContext {
    ChannelContext {
        peer: ([127, 0, 0, 1], 0).into(),
        creds: Arc::new(crate::server_native::config::ClientCredentials {
            account: "anyone".into(),
            method: "anonymous".into(),
            host: "h".into(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: None,
        log: Default::default(),
    }
}

/// PUT with exactly `fields` marked, as a client's EXEC arrives.
async fn put(source: &PvDatabaseSource, fields: &[(&str, PvField)]) -> Result<(), String> {
    let desc = Arc::new(source.get_introspection(PV.as_bytes()).await.unwrap());
    let mut delta = default_value_for(&desc);
    let mut changed = crate::proto::BitSet::new();
    for (path, value) in fields {
        *at(&mut delta, path) = value.clone();
        changed.set(desc.bit_for_path(path).expect(path));
    }
    let checked = source
        .access()
        .check(PV, "h", "anyone", "anonymous", "")
        .await;
    source
        .put_delta_checked(checked, desc, changed, &delta, ctx())
        .await
        .map_err(|e| e.message)
}

async fn get(source: &PvDatabaseSource) -> PvField {
    source.get_value(PV.as_bytes()).await.unwrap()
}

fn int(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

fn double(v: f64) -> PvField {
    PvField::Scalar(ScalarValue::Double(v))
}

/// Two clients writing different fields at once: neither erases the other's.
#[epics_macros_rs::epics_test]
async fn concurrent_puts_of_different_fields_both_stand() {
    let source = &mailbox(EpicsValue::Double(0.0)).await;
    let start = &std::sync::Barrier::new(2);
    for i in 1..=300 {
        std::thread::scope(|s| {
            for field in [("value", double(i.into())), ("alarm.severity", int(i))] {
                s.spawn(move || {
                    start.wait();
                    block_on_sync(put(source, &[field])).unwrap().unwrap();
                });
            }
        });
        let now = get(source).await;
        assert_eq!(leaf(&now, "value"), double(i.into()), "round {i}");
        assert_eq!(leaf(&now, "alarm.severity"), int(i), "round {i}");
    }
}

/// The type a client opened the PV with outlives a PUT, for a GET and for a
/// monitor that was open before it.
#[epics_macros_rs::epics_test]
async fn a_put_keeps_the_type_the_pv_is_served_with() {
    use ScalarValue as S;
    use TypedScalarArray as T;
    let scalar = PvField::Scalar;
    let array = PvField::ScalarArrayTyped;
    for (held, path, sent) in [
        (EpicsValue::Double(0.0), "value", scalar(S::Double(1.5))),
        (EpicsValue::Float(0.0), "value", scalar(S::Float(1.5))),
        (EpicsValue::Int64(0), "value", scalar(S::Long(-5))),
        (EpicsValue::UInt64(0), "value", scalar(S::ULong(u64::MAX))),
        (EpicsValue::Long(0), "value", scalar(S::Int(-5))),
        (EpicsValue::ULong(0), "value", scalar(S::UInt(u32::MAX))),
        (EpicsValue::Short(0), "value", scalar(S::Short(-5))),
        (EpicsValue::UShort(0), "value", scalar(S::UShort(u16::MAX))),
        (EpicsValue::Char(0), "value", scalar(S::Byte(-5))),
        (EpicsValue::UChar(0), "value", scalar(S::UByte(200))),
        (EpicsValue::Enum(0), "value.index", int(2)),
        (
            EpicsValue::String("".into()),
            "value",
            scalar(S::String("5".into())),
        ),
        (
            EpicsValue::UShortArray(vec![1].into()),
            "value",
            array(T::UShort(vec![7, u16::MAX].into())),
        ),
        (
            EpicsValue::ULongArray(vec![1].into()),
            "value",
            array(T::UInt(vec![7, u32::MAX].into())),
        ),
        (
            EpicsValue::UCharArray(vec![1].into()),
            "value",
            array(T::UByte(vec![7, 200].into())),
        ),
        (
            EpicsValue::EnumArray(vec![1].into()),
            "value",
            array(T::Int(vec![7, 2].into())),
        ),
        (
            EpicsValue::ShortArray(vec![1].into()),
            "value",
            array(T::Short(vec![].into())),
        ),
    ] {
        let case = format!("{held:?}");
        let source = mailbox(held).await;
        let desc = source.get_introspection(PV.as_bytes()).await;
        let mut monitor = source.subscribe(PV.as_bytes()).await.unwrap();

        // Twice: a first PUT that changed the type refuses the second.
        for _ in 0..2 {
            put(&source, &[(path, sent.clone())]).await.expect(&case);
        }

        assert_eq!(
            source.get_introspection(PV.as_bytes()).await,
            desc,
            "{case}"
        );
        assert_eq!(leaf(&get(&source).await, path), sent, "{case}");
        let mut update = monitor.recv().await.unwrap();
        while leaf(&update, path) != sent {
            update = monitor.recv().await.unwrap();
        }
    }
}

/// A value the held type cannot take leaves the PV as it was.
#[epics_macros_rs::epics_test]
async fn a_put_of_another_shape_is_refused() {
    let doubles = PvField::ScalarArrayTyped(TypedScalarArray::Double(vec![2.0].into()));
    let text = PvField::Scalar(ScalarValue::String("abc".into()));
    for (held, sent) in [
        (EpicsValue::Double(1.0), doubles),
        (EpicsValue::DoubleArray(vec![1.0].into()), double(2.0)),
        (EpicsValue::Double(1.0), text),
    ] {
        let source = mailbox(held.clone()).await;
        let refused = source.put_value(PV.as_bytes(), sent.clone()).await;
        assert!(refused.is_err(), "{sent:?} into {held:?}");
        assert_eq!(
            leaf(&get(&source).await, "value"),
            crate::leaf_convert::epics_value_to_pv_leaf(&held)
        );
    }
}

/// A number the PV's 16 bits cannot hold is refused by name and assigns
/// nothing, whatever type it comes in.
#[epics_macros_rs::epics_test]
async fn a_number_outside_the_held_width_is_refused() {
    use ScalarValue as S;
    let states = || EpicsValue::EnumArray(vec![1, 1].into());
    let array = |v| PvField::ScalarArrayTyped(TypedScalarArray::Double(vec![0.0, v].into()));
    let scalar = PvField::Scalar;
    for (held, sent, named) in [
        (EpicsValue::Enum(1), scalar(S::Double(f64::NAN)), "nan"),
        (EpicsValue::Enum(1), scalar(S::Double(-0.5)), "-0.5"),
        (EpicsValue::Enum(1), scalar(S::Long(-1)), "-1"),
        (
            EpicsValue::Enum(1),
            scalar(S::ULong(1 << 63)),
            "9223372036854775808",
        ),
        (states(), array(65536.0), "65536"),
        (
            states(),
            PvField::ScalarArray(vec![S::Int(0), S::Int(-1)]),
            "-1",
        ),
    ] {
        let source = mailbox(held.clone()).await;
        let refused = source.put_value(PV.as_bytes(), sent.clone()).await;
        let reason = refused.expect_err(named).message;
        assert!(reason.contains(named), "{reason}");
        assert_eq!(source.db.get_pv(PV).unwrap(), held, "{named}");
    }
    for severity in [-1, 65536] {
        let source = mailbox(EpicsValue::Double(1.0)).await;
        let sent = [("value", double(2.0)), ("alarm.severity", int(severity))];
        let reason = put(&source, &sent).await.unwrap_err();
        assert!(reason.contains(&severity.to_string()), "{reason}");
        let now = get(&source).await;
        assert_eq!(leaf(&now, "value"), double(1.0));
        assert_eq!(leaf(&now, "alarm.severity"), int(0));
    }
}

/// Each alarm field reads back as it was PUT, and a later PUT that leaves
/// them unmarked keeps them.
#[epics_macros_rs::epics_test]
async fn an_alarm_put_reads_back_as_put() {
    // The classes a DB alarm condition has, and UNDEFINED.
    for status in [0, 1, 2, 3, 4, 6] {
        let source = mailbox(EpicsValue::Double(0.0)).await;
        let message = PvField::Scalar(ScalarValue::String("hello".into()));
        let alarm = [
            ("alarm.severity", int(2)),
            ("alarm.status", int(status)),
            ("alarm.message", message),
        ];
        put(&source, &alarm).await.unwrap();
        for value in [1.0, 2.0] {
            let now = get(&source).await;
            for (path, sent) in &alarm {
                assert_eq!(leaf(&now, path), *sent, "{path} at status {status}");
            }
            put(&source, &[("value", double(value))]).await.unwrap();
        }
    }
}

/// The class a PUT repeats leaves the condition a CA client reads alone.
#[epics_macros_rs::epics_test]
async fn a_put_of_the_held_status_class_keeps_the_condition() {
    let source = mailbox(EpicsValue::Double(0.0)).await;
    let held = Snapshot::new(
        EpicsValue::Double(1.0),
        alarm_status::HIHI_ALARM,
        2,
        WallTime::now(),
    );
    source.db.put_pv_and_post_snapshot(PV, held).await.unwrap();
    for (class, condition) in [(1, alarm_status::HIHI_ALARM), (0, alarm_status::NO_ALARM)] {
        put(&source, &[("alarm.status", int(class))]).await.unwrap();
        let snap = snapshot_for(&source.db, PV.as_bytes()).await.unwrap();
        assert_eq!(snap.alarm.status, condition);
    }
}

/// A PUT that sends no time is stamped on arrival; one that sends any part
/// of `timeStamp` changes that part alone.
#[epics_macros_rs::epics_test]
async fn a_put_without_a_time_is_stamped_now() {
    let source = mailbox(EpicsValue::Double(0.0)).await;
    let long = |v| PvField::Scalar(ScalarValue::Long(v));
    let old = [
        ("timeStamp.secondsPastEpoch", long(1_600_000_000)),
        ("timeStamp.nanoseconds", int(123_456_789)),
        ("timeStamp.userTag", int(7)),
    ];
    put(&source, &old).await.unwrap();
    put(&source, &[("timeStamp.userTag", int(8))])
        .await
        .unwrap();
    let now = get(&source).await;
    assert_eq!(leaf(&now, old[0].0), old[0].1);
    assert_eq!(leaf(&now, old[1].0), old[1].1);
    assert_eq!(leaf(&now, old[2].0), int(8));

    for sent in [vec![("value", double(1.0))], vec![]] {
        put(&source, &old).await.unwrap();
        let before = WallTime::now().unix_secs() as i64;
        put(&source, &sent).await.unwrap();
        let now = get(&source).await;
        let PvField::Scalar(ScalarValue::Long(secs)) = leaf(&now, old[0].0) else {
            panic!("secondsPastEpoch")
        };
        assert!(secs >= before, "{sent:?} stamped {secs}, sent at {before}");
        assert_eq!(leaf(&now, old[2].0), int(7), "userTag is the sender's");
    }
}

/// pvxs `connectSub` posts the current value once (`sharedpv.cpp:69-92`), so
/// a PUT is the monitor's second update.
#[epics_macros_rs::epics_test]
async fn a_monitor_delivers_the_value_it_opened_on_once() {
    let source = mailbox(EpicsValue::Double(1.0)).await;
    let checked = source.access().check(PV, "localhost", "op", "ca", "").await;
    let seed = source
        .subscribe_seeded(checked, ctx(), Default::default())
        .await
        .unwrap()
        .unwrap();
    put(&source, &[("value", double(5.0))]).await.unwrap();

    let mut updates = seed.updates;
    let mut seen = vec![leaf(&seed.initial.unwrap().value, "value")];
    while let Ok(update) = updates.try_recv() {
        seen.push(leaf(&update.value, "value"));
    }
    assert_eq!(seen, [double(1.0), double(5.0)]);
}
