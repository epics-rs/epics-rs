//! A record's monitor under a request's `sync` filter is let the update before
//! the state changed: value, time and alarm of one post, for a text and an
//! array as for a number.
#![cfg(feature = "qsrv")]

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.

use std::net::Ipv4Addr;
use std::sync::Arc;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::filters::sync::db_state_registry;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::{AlarmSeverity, Record};
use epics_base_rs::server::records::longin::LonginRecord;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::server::records::waveform::WaveformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue, WallTime};
use epics_bridge_rs::qsrv::build_qsrv_mount;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::{PvField, ScalarValue};
use epics_pva_rs::server_native::blocking::BlockingPvaServer;
use epics_pva_rs::server_native::composite::CompositeSource;
use epics_pva_rs::server_native::config::PvaServerConfig;
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

const PV: &str = "QSYNC:HELD";

#[derive(Clone, Copy, Debug)]
enum Kind {
    Number,
    Text,
    Array,
}

impl Kind {
    fn record(self) -> Box<dyn Record> {
        match self {
            Self::Number => Box::new(LonginRecord::new(0)),
            Self::Text => Box::new(StringinRecord::new("")),
            Self::Array => Box::new(WaveformRecord::new(4, DbFieldType::Long)),
        }
    }

    fn value(self, n: i32) -> EpicsValue {
        match self {
            Self::Number => EpicsValue::Long(n),
            Self::Text => EpicsValue::String(format!("text {n}").into()),
            Self::Array => EpicsValue::LongArray(vec![n, n].into()),
        }
    }
}

/// The `n`th post, stamped with `n` and in the alarm it calls for.
fn post_reading(db: &PvDatabase, kind: Kind, n: i32) {
    let cell = db.get_record(PV).expect("the record");
    let mut rec = cell.write();
    rec.record.set_val(kind.value(n)).expect("a value");
    rec.common.time = WallTime::from_unix(100 + n.unsigned_abs() as u64, 0);
    rec.common.sevr = [
        AlarmSeverity::NoAlarm,
        AlarmSeverity::Minor,
        AlarmSeverity::Major,
    ][n as usize % 3];
    rec.notify_field("VAL", EventMask::VALUE | EventMask::ALARM);
}

/// Post `text` as the description, which no filter holds back.
fn describe(db: &PvDatabase, text: &str) {
    let cell = db.get_record(PV).expect("the record");
    let mut rec = cell.write();
    rec.common.text.desc = text.into();
    rec.notify_field("VAL", EventMask::PROPERTY);
}

fn leaf<'a>(v: &'a PvField, path: &str) -> &'a PvField {
    path.split('.').fold(v, |at, name| match at {
        PvField::Structure(s) => s.get_field(name).expect("a member"),
        other => panic!("{name} of {other:?}"),
    })
}

/// The number of the post `v`'s value is of, and what the client has of it
/// besides: its time and severity.
fn told(v: &PvField) -> [String; 3] {
    let value = match leaf(v, "value") {
        PvField::ScalarArrayTyped(a) => a.to_scalar_values()[0].to_string(),
        PvField::Scalar(value) => value.to_string(),
        other => panic!("{other:?}"),
    };
    let scalar = |path| match leaf(v, path) {
        PvField::Scalar(value) => value.to_string(),
        other => panic!("{path}: {other:?}"),
    };
    [
        value.trim_start_matches("text ").to_string(),
        scalar("timeStamp.secondsPastEpoch"),
        scalar("alarm.severity"),
    ]
}

/// What the client is sent when the state changes between the third post and
/// the fourth.
async fn let_go(kind: Kind, mode: &str) -> [String; 3] {
    let state = format!("{PV}:{kind:?}:{mode}");
    let on_at_first = mode == "last";
    db_state_registry().set(&state, on_at_first);
    let db = Arc::new(PvDatabase::new());
    db.add_record(PV, kind.record()).await.expect("record");
    post_reading(&db, kind, 0);
    let composite = CompositeSource::new();
    build_qsrv_mount(&db, &[])
        .await
        .install_channel_sources(&db, &composite)
        .expect("qsrv sources mount");
    let server = Arc::new(
        BlockingPvaServer::bind(
            (Ipv4Addr::LOCALHOST, 0),
            composite,
            PvaServerConfig::isolated(),
        )
        .expect("server"),
    );
    let serving = server.clone();
    let reactor = Reactor::current().expect("inside the test runtime");
    let thread = std::thread::spawn(move || serving.serve(&reactor, || true));
    let client = PvaClient::builder()
        .server_addr(server.local_addr().expect("addr"))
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
    // An event reads the description where it is delivered, so one posted
    // before the readings may bring the last text: the filter has the first
    // reading then, not surely the third.
    let described = |text: &str| {
        let text = PvField::Scalar(ScalarValue::String(text.into()));
        seen.lock()
            .iter()
            .any(|v| *leaf(v, "display.description") == text)
    };
    let steps = async {
        while !described("attached") {
            describe(&db, "attached");
            tokio::task::yield_now().await;
        }
        for n in 1..=3 {
            post_reading(&db, kind, n);
        }
        while !described("posted") {
            describe(&db, "posted");
            tokio::task::yield_now().await;
        }
        let before = seen.lock().len();
        db_state_registry().set(&state, !on_at_first);
        post_reading(&db, kind, 4);
        loop {
            // An update for a description alone has no time.
            let untimed = PvField::Scalar(ScalarValue::Long(0));
            let mut sent = seen.lock().split_off(before);
            sent.retain(|v| *leaf(v, "timeStamp.secondsPastEpoch") != untimed);
            if let Some(let_go) = sent.first() {
                return told(let_go);
            }
            tokio::task::yield_now().await;
        }
    };
    let let_go = tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("monitor ended: {end:?}"),
            let_go = steps => let_go,
        }
    })
    .await
    .expect("the update the filter lets go");
    server.shutdown();
    let _ = thread.join();
    let_go
}

#[tokio::test]
async fn the_update_before_the_change_goes_out_whole() {
    let before = [0, 1, 2, 3].map(|n: i32| [n, 100 + n, n % 3].map(|n| n.to_string()));
    let mut wrong = Vec::new();
    for kind in [Kind::Number, Kind::Text, Kind::Array] {
        for mode in ["before", "last"] {
            let sent = let_go(kind, mode).await;
            if !before.contains(&sent) {
                wrong.push(format!("{kind:?} {mode}: {sent:?}"));
            }
        }
    }
    assert_eq!(wrong, Vec::<String>::new());
}
