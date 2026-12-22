//! What a monitor's server-side filter lets through reaches the client as it
//! was posted: with the marks of the updates the filter dropped before it,
//! with its own time and alarm, and whatever the type of its value.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;

use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::nt::{NTEnum, NTScalar};
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use parking_lot::Mutex;

const PV: &str = "FILTERED:X";

fn leaf<'a>(v: &'a mut PvField, path: &str) -> &'a mut PvField {
    path.split('.').fold(v, |at, name| match at {
        PvField::Structure(s) => s.get_field_mut(name).expect("a member"),
        other => panic!("{name} of {other:?}"),
    })
}

fn long(v: &PvField, path: &str) -> i64 {
    match leaf(&mut v.clone(), path) {
        PvField::Scalar(ScalarValue::Int(x)) => i64::from(*x),
        PvField::Scalar(ScalarValue::Long(x)) => *x,
        other => panic!("{path}: {other:?}"),
    }
}

/// An `NTScalar` of `value`, stamped with it and in the alarm it calls for.
fn reading(desc: &FieldDesc, value: i32) -> PvField {
    let mut v = default_value_for(desc);
    *leaf(&mut v, "value") = PvField::Scalar(ScalarValue::Int(value));
    *leaf(&mut v, "alarm.severity") = PvField::Scalar(ScalarValue::Int(value % 3));
    *leaf(&mut v, "timeStamp.secondsPastEpoch") =
        PvField::Scalar(ScalarValue::Long(100 + i64::from(value)));
    v
}

/// Monitor a PV of `initial` under `filter`, and call `step` with it and the
/// updates seen so far until it returns `true`.
async fn monitored(
    filter: &str,
    desc: &FieldDesc,
    initial: PvField,
    mut step: impl FnMut(&SharedPV, &[PvField]) -> bool,
) {
    let pv = SharedPV::build_mailbox();
    pv.open(desc.clone(), initial).expect("open");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated server");
    let client = server.client_config();
    let request = PvRequestBuilder::new().record("_filter", filter).build();
    let seen: Arc<Mutex<Vec<PvField>>> = Arc::default();
    let sink = seen.clone();
    let monitor = client.pvmonitor_events(
        PV,
        Some(&request),
        MonitorEventMask::default(),
        move |event| {
            if let MonitorEvent::Data { value, .. } = event {
                sink.lock().push(value);
            }
        },
    );
    let steps = async {
        loop {
            let so_far = seen.lock().clone();
            if step(&pv, &so_far) {
                return;
            }
            tokio::task::yield_now().await;
        }
    };
    tokio::time::timeout(fact_budget::FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("monitor ended: {end:?}"),
            () = steps => {}
        }
    })
    .await
    .expect("the updates the filter passes");
}

fn post(pv: &SharedPV, desc: &FieldDesc, marked: &[&str], value: &PvField) {
    let mut marks = BitSet::new();
    for path in marked {
        marks.set(desc.bit_for_path(path).expect("a field"));
    }
    pv.post_delta(&marks, value).expect("post");
}

#[tokio::test]
async fn the_marks_of_a_dropped_update_join_the_next_one() {
    let desc = NTScalar::new(ScalarType::Int).build();
    let mut posted = false;
    let d = desc.clone();
    monitored(
        r#"{"dec":{"n":2}}"#,
        &desc,
        reading(&desc, 0),
        move |pv, seen| {
            if !seen.is_empty() && !posted {
                posted = true;
                // The first of the two is dropped.
                post(
                    pv,
                    &d,
                    &["value", "timeStamp.secondsPastEpoch"],
                    &reading(&d, 1),
                );
                post(pv, &d, &["value"], &reading(&d, 2));
            }
            let [_, second, ..] = seen else {
                return false;
            };
            assert_eq!(long(second, "value"), 2);
            assert_eq!(long(second, "timeStamp.secondsPastEpoch"), 101);
            true
        },
    )
    .await;
}

#[tokio::test]
async fn an_update_sync_held_keeps_its_own_time_and_alarm() {
    use epics_base_rs::server::database::filters::sync::db_state_registry;
    let desc = NTScalar::new(ScalarType::Int).build();
    let d = desc.clone();
    let mut n = 0;
    // `last` passes, each time the state falls, the update before it did. It
    // falls again and again: the filter may not be there yet at the first.
    db_state_registry().set("FILTERED:SYNC", true);
    monitored(
        r#"{"sync":{"m":"last","s":"FILTERED:SYNC"}}"#,
        &desc,
        reading(&desc, 0),
        move |pv, seen| {
            if let [held, ..] = seen {
                let value = long(held, "value");
                assert_eq!(long(held, "timeStamp.secondsPastEpoch"), 100 + value);
                assert_eq!(long(held, "alarm.severity"), value % 3);
                return true;
            }
            n += 1;
            pv.try_post(reading(&d, n));
            db_state_registry().set("FILTERED:SYNC", n / 100 % 2 == 0);
            false
        },
    )
    .await;
}

#[tokio::test]
async fn an_enum_is_served_under_a_filter() {
    let desc = NTEnum::new().build();
    let d = desc.clone();
    let mut n = 0;
    monitored(
        r#"{"dec":{"n":2}}"#,
        &desc,
        default_value_for(&desc),
        move |pv, seen| {
            if seen.len() == 2 {
                assert_eq!(long(&seen[1], "value.index"), 2);
                return true;
            }
            if seen.len() == 1 && n < 2 {
                n += 1;
                let mut v = default_value_for(&d);
                *leaf(&mut v, "value.index") = PvField::Scalar(ScalarValue::Int(n));
                post(pv, &d, &["value.index"], &v);
            }
            false
        },
    )
    .await;
}
