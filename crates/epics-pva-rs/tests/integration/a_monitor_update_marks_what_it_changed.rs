//! Every monitor update marks exactly the leaves the server sent, the first
//! included, and a later one's value keeps every leaf it did not change.

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
#[tokio::test]
async fn a_monitor_update_marks_what_it_changed() {
    use std::collections::HashSet;
    use std::sync::Arc;

    use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
    use epics_pva_rs::nt::NTScalar;
    use epics_pva_rs::proto::BitSet;
    use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue, Value};
    use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
    use parking_lot::Mutex;

    const PV: &str = "MARKS:X";
    let leaf = |v: &PvField, path: &str| -> Option<ScalarValue> {
        let mut at = v;
        for name in path.split('.') {
            let PvField::Structure(s) = at else {
                return None;
            };
            at = s.get_field(name)?;
        }
        match at {
            PvField::Scalar(x) => Some(x.clone()),
            _ => None,
        }
    };

    let desc = NTScalar::new(ScalarType::Double).build();
    let mut initial = Value::create_from(desc.clone());
    initial.set("value", 1.0).unwrap();
    initial.set("alarm.message", "start").unwrap();
    let pv = SharedPV::build_mailbox();
    pv.open_value(initial).expect("open");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated server");
    let client = server.client_config();

    type Seen = Vec<(PvField, Option<HashSet<String>>)>;
    let seen: Arc<Mutex<Seen>> = Arc::default();
    let sink = seen.clone();
    let monitor = client.pvmonitor_events(PV, None, MonitorEventMask::default(), move |event| {
        if let MonitorEvent::Data { value, marked, .. } = event {
            sink.lock().push((value, marked));
        }
    });
    tokio::pin!(monitor);
    let updates = |n: usize| {
        let seen = seen.clone();
        async move {
            while seen.lock().len() < n {
                tokio::task::yield_now().await;
            }
        }
    };
    tokio::time::timeout(fact_budget::FACT_BUDGET, async {
        tokio::select! {
            end = &mut monitor => panic!("monitor ended: {end:?}"),
            _ = updates(1) => {}
        }
    })
    .await
    .expect("first update");

    let mut marks = BitSet::new();
    marks.set(desc.bit_for_path("value").expect("value bit"));
    let mut delta = epics_pva_rs::pvdata::encode::default_value_for(&desc);
    let PvField::Structure(d) = &mut delta else {
        panic!("NTScalar is a structure");
    };
    d.set("value", PvField::Scalar(ScalarValue::Double(2.0)));
    pv.post_delta(&marks, &delta).expect("post");
    tokio::time::timeout(fact_budget::FACT_BUDGET, async {
        tokio::select! {
            end = &mut monitor => panic!("monitor ended: {end:?}"),
            _ = updates(2) => {}
        }
    })
    .await
    .expect("second update");

    let seen = seen.lock();
    let (first, first_marks) = &seen[0];
    assert_eq!(
        *first_marks,
        Some(HashSet::from([
            "value".to_string(),
            "alarm.message".to_string()
        ])),
        "the first update marks the leaves the server sent"
    );
    assert_eq!(leaf(first, "value"), Some(ScalarValue::Double(1.0)));
    let (second, second_marks) = &seen[1];
    assert_eq!(
        *second_marks,
        Some(HashSet::from(["value".to_string()])),
        "an update marks the leaves it changed"
    );
    assert_eq!(leaf(second, "value"), Some(ScalarValue::Double(2.0)));
    assert_eq!(
        leaf(second, "alarm.message"),
        Some(ScalarValue::String("start".into())),
        "an unchanged leaf keeps the earlier update's value"
    );
}
