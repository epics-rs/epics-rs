//! A `DBF_STRING` monitor queues BY REFERENCE in every stock C build, so an
//! undrained subscription holds one entry, not one per post.
//!
//! `db_add_event` decides it once per subscription:
//!
//! ```c
//! if (dbChannelElements(chan) == 1 &&
//!     dbChannelSpecial(chan) != SPC_DBADDR &&
//!     dbChannelFieldSize(chan) <= sizeof(union native_value)) {
//!     pevent->useValque = TRUE;
//! }
//! ```
//! (`dbEvent.c:493-500`). `union native_value` (`db_field_log.h:41-56`) lists
//! its `char dbf_string[MAX_STRING_SIZE]` member behind
//! `#ifdef DB_EVENT_LOG_STRINGS` — a macro epics-base names only in that
//! header's own comment and `#ifdef` and defines nowhere — so the union is its
//! `epicsFloat64` member, 8 bytes. A `DBF_STRING` field is 40. `40 <= 8` is
//! FALSE, `useValque` is FALSE, and `db_queue_event_log`'s early-drop
//! (`dbEvent.c:794-800`) then keeps ONE entry for that monitor however many
//! posts arrive.
//!
//! The port had `NATIVE_VALUE_BYTES = 40` and compared it against the CONTENT
//! length of the string rather than the declared width of the field, so every
//! string shorter than 41 bytes queued by value: three posts to an undrained
//! monitor became three camonitor lines where C prints one.
//!
//! The boundaries are the two sides of that predicate — a string field and a
//! numeric field of the same record, subscribed the same way, posted the same
//! number of times — plus the one thing the port must get right that C gets
//! for free: C's surviving by-reference log reads the record's LIVE field at
//! delivery, so the single entry the port keeps must carry the NEWEST value,
//! never the oldest.

use epics_base_rs::server::database::PvDatabase;
use std::sync::Arc;

use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::record::RecordCell;
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::stringin::StringinRecord;
use epics_base_rs::server::records::waveform::WaveformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// The three values every test posts, in order. The last is what a C client
/// would see on the single delivery.
const STRINGS: [&str; 3] = ["first", "second", "third"];

async fn process(db: &PvDatabase, rec: &str) {
    let mut visited = epics_base_rs::server::database::ProcStack::new();
    db.process_record_with_links(rec, &mut visited)
        .await
        .unwrap();
}

/// A monitor and the field its client reads a by-reference log from.
struct Mon {
    rx: EventReader,
    rec: Arc<RecordCell>,
    field: String,
}

impl Mon {
    fn try_recv(&mut self) -> Option<(EpicsValue, MonitorEvent)> {
        let ev = self.rx.try_recv().ok()?;
        let value = ev.delivered_value(&self.rec.read(), &self.field).unwrap();
        Some((value, ev))
    }
}

fn subscribe(db: &PvDatabase, rec: &str, field: &str, sid: u32, ty: DbFieldType) -> Mon {
    let inst = db.get_record(rec).unwrap();
    let rx = inst
        .write()
        .add_subscriber(field, sid, ty, EventMask::VALUE.bits())
        .expect("the subscription must be accepted");
    Mon {
        rx,
        rec: inst,
        field: field.to_string(),
    }
}

/// Everything queued for this reader, drained and read as a client reads
/// it. The reader is never touched between the posts, which is the
/// undrained C monitor these tests model.
fn drain(rx: &mut Mon) -> Vec<EpicsValue> {
    let mut out = Vec::new();
    while let Some((value, _)) = rx.try_recv() {
        out.push(value);
    }
    out
}

/// The defect, at the level an operator sees it: three string posts, one
/// delivery — and the delivery carries the LAST value, which is what C's
/// surviving reference reads out of the record at delivery time.
#[epics_macros_rs::epics_test]
async fn three_posts_to_a_string_monitor_deliver_one_latest_event() {
    let db = PvDatabase::new();
    db.add_record("SI", Box::new(StringinRecord::new("")))
        .await
        .unwrap();
    let mut rx = subscribe(&db, "SI", "VAL", 1, DbFieldType::String);

    for s in STRINGS {
        db.put_pv("SI", EpicsValue::String((*s).into()))
            .await
            .unwrap();
        process(&db, "SI").await;
    }

    assert_eq!(
        drain(&mut rx),
        vec![EpicsValue::String(STRINGS[2].into())],
        "a DBF_STRING field is 40 bytes wide and the union is 8, so C's \
         useValque is FALSE and the monitor holds ONE entry — carrying the \
         newest value, because C's reference reads the live field at delivery"
    );
    assert!(
        rx.rx.queue().latest_only(rx.rx.id()),
        "the subscription must be latched by-reference, not merely coalesced \
         by chance"
    );
    assert_eq!(
        rx.rx.queue().ncollapse(rx.rx.id()),
        2,
        "two of the three posts were absorbed by the early-drop"
    );
}

/// Content length must not decide it. C compares `dbChannelFieldSize`, the
/// DECLARED width of the field, so a one-character string is refused exactly
/// as a forty-character one is — the port's old test asserted the opposite.
#[epics_macros_rs::epics_test]
async fn a_one_character_string_is_still_by_reference() {
    let db = PvDatabase::new();
    db.add_record("SI:SHORT", Box::new(StringinRecord::new("")))
        .await
        .unwrap();
    let mut rx = subscribe(&db, "SI:SHORT", "VAL", 1, DbFieldType::String);

    for s in ["a", "b", "c"] {
        db.put_pv("SI:SHORT", EpicsValue::String(s.into()))
            .await
            .unwrap();
        process(&db, "SI:SHORT").await;
    }

    assert_eq!(
        drain(&mut rx),
        vec![EpicsValue::String("c".into())],
        "40 <= 8 is false whatever the string holds"
    );
}

/// The other side of the same predicate, and the control that keeps the two
/// tests above from passing on a queue that collapses everything: a numeric
/// scalar field is 8 bytes or fewer, so `useValque` is TRUE and every post is
/// delivered separately.
#[epics_macros_rs::epics_test]
async fn a_numeric_scalar_monitor_still_queues_every_post() {
    let db = PvDatabase::new();
    db.add_record("AI", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();
    let mut rx = subscribe(&db, "AI", "VAL", 1, DbFieldType::Double);

    for v in [1.0, 2.0, 3.0] {
        db.put_pv("AI", EpicsValue::Double(v)).await.unwrap();
        process(&db, "AI").await;
    }

    assert_eq!(
        drain(&mut rx),
        vec![
            EpicsValue::Double(1.0),
            EpicsValue::Double(2.0),
            EpicsValue::Double(3.0),
        ],
        "a DBF_DOUBLE field fits union native_value, so C queues each post"
    );
    assert!(
        !rx.rx.queue().latest_only(rx.rx.id()),
        "and the subscription is never latched into keep-only-the-latest"
    );
}

/// The kind is the field's declaration, fixed at attach: a waveform VAL is
/// `SPC_DBADDR` whatever NELM says or what is posted, so its monitor is by
/// reference from the first post.
#[epics_macros_rs::epics_test]
async fn a_waveform_monitor_is_by_reference_from_attach() {
    let db = PvDatabase::new();
    db.add_record("WF", Box::new(WaveformRecord::new(1, DbFieldType::Double)))
        .await
        .unwrap();
    let rx = subscribe(&db, "WF", "VAL", 1, DbFieldType::Double);
    assert!(rx.rx.queue().latest_only(rx.rx.id()));
}

/// A by-reference monitor holds one entry however many posts it absorbed,
/// and an in-process consumer reads the field at delivery: the newest value.
#[epics_macros_rs::epics_test]
async fn a_db_subscription_reads_a_queued_reference_live() {
    let db = PvDatabase::new();
    db.add_record("SI:LIVE", Box::new(StringinRecord::new("")))
        .await
        .unwrap();
    let mut sub = DbSubscription::subscribe(&db, "SI:LIVE").await.unwrap();
    for s in STRINGS {
        db.put_pv("SI:LIVE", EpicsValue::String((*s).into()))
            .await
            .unwrap();
        process(&db, "SI:LIVE").await;
    }
    let got = sub.try_recv_snapshot().expect("one entry queued").unwrap();
    assert_eq!(got.value, EpicsValue::String(STRINGS[2].into()));
    assert!(sub.try_recv_snapshot().is_err(), "and only one");
}

/// The one entry a slow reader finds has the alarm, the message and the time
/// of the record's last post beside its last value: a MAJOR that is over is
/// not shown, one that has come is.
#[epics_macros_rs::epics_test]
async fn a_waiting_reference_has_the_alarm_of_its_value() {
    const DB: &str = r#"
        record(ai, "SRC") { field(HIHI, "8") field(HHSV, "MAJOR") }
        record(stringin, "TEXT") { field(INP, "SRC NPP MSS") }
        record(waveform, "WAVE") { field(INP, "SRC NPP MSS") field(FTVL, "DOUBLE") field(NELM, "4") }
    "#;
    let builder = epics_base_rs::server::ioc_builder::IocBuilder::new();
    let builder = builder.db_string(DB, &Default::default()).unwrap();
    let (db, _) = builder.build().await.unwrap();
    for rec in ["TEXT", "WAVE"] {
        let mut sub = DbSubscription::subscribe(&db, rec).await.unwrap();
        for posts in [[9.0, 2.0], [3.0, 10.0], [11.0, 12.0]] {
            for value in posts {
                db.put_pv("SRC", EpicsValue::Double(value)).await.unwrap();
                process(&db, "SRC").await;
                process(&db, rec).await;
            }
            let got = sub.try_recv_snapshot().expect("one entry queued").unwrap();
            assert!(sub.try_recv_snapshot().is_err(), "and only one");
            let of_now = db.get_record(rec).unwrap();
            let of_now = of_now.read().snapshot_for_field("VAL").unwrap();
            assert_eq!(got.value, of_now.value, "{rec} {posts:?}");
            assert_eq!(got.alarm.severity, if posts[1] > 8.0 { 2 } else { 0 });
            assert_eq!(got.alarm.severity, of_now.alarm.severity, "{rec} {posts:?}");
            assert_eq!(got.alarm.status, of_now.alarm.status, "{rec} {posts:?}");
            assert_eq!(got.timestamp, of_now.timestamp, "{rec} {posts:?}");
        }
    }
}
