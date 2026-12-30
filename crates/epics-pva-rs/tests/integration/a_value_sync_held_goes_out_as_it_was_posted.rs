//! What a `sync` filter lets go when its state changes is the update before
//! the change, whole: the value, time and alarm of one post, whatever the type
//! of its value and on every server driver.
#![cfg(feature = "client")]

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.

use std::sync::Arc;

use epics_base_rs::server::database::filters::sync::db_state_registry;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue, TypedScalarArray};
use epics_pva_rs::server_native::{SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

use crate::a_pv_s_end_ends_its_channels::Driver;

const PV: &str = "SYNC:HELD";

#[derive(Clone, Copy, Debug)]
enum Kind {
    Number,
    Text,
    Array,
}

fn leaf<'a>(v: &'a mut PvField, path: &str) -> &'a mut PvField {
    path.split('.').fold(v, |at, name| match at {
        PvField::Structure(s) => s.get_field_mut(name).expect("a member"),
        other => panic!("{name} of {other:?}"),
    })
}

impl Kind {
    fn desc(self) -> FieldDesc {
        match self {
            Self::Number => NTScalar::new(ScalarType::Int),
            Self::Text => NTScalar::new(ScalarType::String),
            Self::Array => NTScalar::array(ScalarType::Int),
        }
        .with_display()
        .build()
    }

    /// The `n`th post, stamped with `n` and in the alarm it calls for.
    fn reading(self, n: i32) -> PvField {
        let mut v = default_value_for(&self.desc());
        *leaf(&mut v, "value") = match self {
            Self::Number => PvField::Scalar(ScalarValue::Int(n)),
            Self::Text => PvField::Scalar(ScalarValue::String(format!("text {n}").into())),
            Self::Array => PvField::ScalarArrayTyped(TypedScalarArray::Int(vec![n, n].into())),
        };
        *leaf(&mut v, "alarm.severity") = PvField::Scalar(ScalarValue::Int(n % 3));
        *leaf(&mut v, "timeStamp.secondsPastEpoch") =
            PvField::Scalar(ScalarValue::Long(100 + i64::from(n)));
        v
    }
}

fn post(pv: &SharedPV, kind: Kind, marked: &[&str], value: &PvField) {
    let mut marks = BitSet::new();
    for path in marked {
        marks.set(kind.desc().bit_for_path(path).expect("a field"));
    }
    pv.post_delta(&marks, value).expect("post");
}

/// Post the `n`th reading.
fn post_reading(pv: &SharedPV, kind: Kind, n: i32) {
    let marked = ["value", "alarm.severity", "timeStamp.secondsPastEpoch"];
    post(pv, kind, &marked, &kind.reading(n));
}

/// Post `text` as the description, which no filter holds back.
fn describe(pv: &SharedPV, kind: Kind, text: &str) {
    let mut v = default_value_for(&kind.desc());
    *leaf(&mut v, "display.description") = PvField::Scalar(ScalarValue::String(text.into()));
    post(pv, kind, &["display.description"], &v);
}

/// What the client is sent when the state changes between the third post and
/// the fourth.
async fn let_go(driver: Driver, kind: Kind, mode: &str) -> PvField {
    let state = format!("SYNC:HELD:{driver:?}:{kind:?}:{mode}");
    let on_at_first = mode == "last";
    db_state_registry().set(&state, on_at_first);
    let pv = SharedPV::build_mailbox();
    pv.open(kind.desc(), kind.reading(0)).expect("open");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = driver.serve_source(Arc::new(source));
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    let filter = format!(r#"{{"sync":{{"m":"{mode}","s":"{state}"}}}}"#);
    let request = PvRequestBuilder::new()
        .record("_filter", filter.as_str())
        .build();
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
    // The filter has judged every post before a description the client has. A
    // full queue joins a description to the reading before it, and the filter
    // then holds both: it is posted until one comes alone.
    let described = |text: &str| {
        let text = PvField::Scalar(ScalarValue::String(text.into()));
        seen.lock()
            .iter_mut()
            .any(|v| *leaf(v, "display.description") == text)
    };
    let steps = async {
        while !described("attached") {
            describe(&pv, kind, "attached");
            tokio::task::yield_now().await;
        }
        for n in 1..=3 {
            post_reading(&pv, kind, n);
        }
        while !described("posted") {
            describe(&pv, kind, "posted");
            tokio::task::yield_now().await;
        }
        let before = seen.lock().len();
        db_state_registry().set(&state, !on_at_first);
        post_reading(&pv, kind, 4);
        loop {
            // An update for a description alone has no time.
            let untimed = PvField::Scalar(ScalarValue::Long(0));
            let mut sent = seen.lock().split_off(before);
            sent.retain_mut(|v| *leaf(v, "timeStamp.secondsPastEpoch") != untimed);
            if let Some(let_go) = sent.into_iter().next() {
                return let_go;
            }
            tokio::task::yield_now().await;
        }
    };
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("monitor ended: {end:?}"),
            let_go = steps => let_go,
        }
    })
    .await
    .expect("the update the filter lets go")
}

#[tokio::test]
async fn the_update_before_the_change_goes_out_whole() {
    let mut wrong = Vec::new();
    for &driver in Driver::ALL {
        for kind in [Kind::Number, Kind::Text, Kind::Array] {
            for mode in ["before", "last"] {
                let mut sent = let_go(driver, kind, mode).await;
                let mut third = kind.reading(3);
                for path in ["value", "alarm.severity", "timeStamp.secondsPastEpoch"] {
                    let (sent, posted) = (leaf(&mut sent, path), leaf(&mut third, path));
                    if sent != posted {
                        wrong.push(format!("{driver:?} {kind:?} {mode} {path}: {sent:?}"));
                    }
                }
            }
        }
    }
    assert_eq!(wrong, Vec::<String>::new());
}
