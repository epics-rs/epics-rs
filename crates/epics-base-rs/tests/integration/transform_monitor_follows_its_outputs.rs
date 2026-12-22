//! transform copies A..P to LA..LP, and chooses what to post, in `monitor()`,
//! after the output links — synApps `transformRecord.c:786-807`:
//!
//! ```c
//! if ((*pnew != *pprev) || (ptransform->rpvt->firstCalcPosted == 0)) {
//!     db_post_events(ptran, pnew, monitor_mask);
//!     *pprev = *pnew;
//! }
//! ```
//!
//! An output that comes back into the record clipped is then the value A was
//! "last time", so the next cycle computes CLCA again. Copied before the
//! outputs, the unclipped result reads as an old value and the clipped one as
//! a new one, which the next cycle keeps. The expected numbers were read from
//! a C IOC running the same records.

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use std::collections::HashMap;
use std::sync::Arc;

type Db = Arc<epics_base_rs::server::database::PvDatabase>;

async fn ioc(db: &str) -> Db {
    let db = IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    db.ioc_init().await;
    db
}

async fn put(db: &Db, record: &str, value: f64) {
    db.put_pv_and_post(record, EpicsValue::Double(value))
        .await
        .unwrap();
    db.process_record(record).await.unwrap();
}

fn vals<const N: usize>(db: &Db, pvs: [&str; N]) -> [f64; N] {
    pvs.map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

/// optics `2slit.db`'s loop: the blades follow size and center, each blade is
/// written back into the record that computed it, and stops at 10.
const SLIT: &str = r#"
record(ao, "SIZE") { field(OUT, "T.C PP") }
record(ao, "CENTER") { field(OUT, "T.D PP") }
record(ao, "XP") { field(DRVH, "10") field(DRVL, "-10") field(OUT, "T.A PP") }
record(ao, "XN") { field(DRVH, "10") field(DRVL, "-10") field(OUT, "T.B PP") }
record(transform, "T") {
    field(CLCA, "d+c/2")
    field(CLCB, "d-c/2")
    field(CLCC, "a-b")
    field(CLCD, "(a+b)/2")
    field(OUTA, "XP PP")
    field(OUTB, "XN PP")
}
"#;

#[epics_macros_rs::epics_test]
async fn a_put_after_a_clipped_cycle_moves_both_blades() {
    let db = ioc(SLIT).await;
    let slit = |db: &Db| vals(db, ["XP", "XN", "T.C", "T.D"]);
    put(&db, "SIZE", 2.0).await;
    assert_eq!(slit(&db), [1.0, -1.0, 2.0, 0.0]);
    put(&db, "CENTER", 5.0).await;
    assert_eq!(slit(&db), [6.0, 4.0, 2.0, 5.0]);
    put(&db, "SIZE", 12.0).await;
    assert_eq!(slit(&db), [10.0, -1.0, 12.0, 5.0], "XP stops at 10");
    assert_eq!(vals(&db, ["T.A", "T.LA"]), [10.0, 10.0]);
    put(&db, "SIZE", 2.0).await;
    assert_eq!(slit(&db), [6.0, 4.0, 2.0, 5.0]);
}

/// The clipped value is posted by the cycle that changed it and by no cycle
/// after it: each cycle's own put into A posts once, and `monitor()` posts
/// when A differs from what it last saw.
#[epics_macros_rs::epics_test]
async fn a_clipped_value_is_posted_as_new_once() {
    let db = ioc(SLIT).await;
    put(&db, "SIZE", 2.0).await;
    let rec = db.get_record("T").unwrap();
    let mut rx = rec
        .write()
        .add_subscriber("A", 1, DbFieldType::Double, EventMask::VALUE.bits())
        .expect("subscription accepted");
    let mut posts = || {
        let mut seen = Vec::new();
        while let Ok(e) = rx.try_recv() {
            let value = e.delivered_value(&rec.read(), "A").unwrap();
            seen.push(value.to_f64().unwrap());
        }
        seen
    };
    put(&db, "CENTER", 20.0).await;
    assert_eq!(posts(), [10.0, 10.0]);
    db.process_record("T").await.unwrap();
    assert_eq!(posts(), [10.0]);
}

/// An IVLA "Do Nothing" cycle returns before `monitor()` (`:545-558`), so
/// LA..LP stay as the last finished cycle left them and the value FF wrote
/// into A is still new to the cycle after.
#[epics_macros_rs::epics_test]
async fn an_abandoned_cycle_leaves_the_last_values() {
    let db = ioc(r#"
record(ai, "BAD") { field(HIHI, "1") field(HHSV, "INVALID") }
record(transform, "T") {
    field(IVLA, "Do Nothing")
    field(INPE, "BAD NPP MS")
    field(CLCA, "C+1")
    field(FLNK, "FF")
}
record(calcout, "FF") {
    field(INPA, "T.A")
    field(CALC, "A*10")
    field(OUT, "T.A NPP")
}
"#)
    .await;
    let a = |db: &Db| vals(db, ["T.A", "T.LA"]);
    put(&db, "BAD", 0.0).await;
    db.put_pv("T.C", EpicsValue::Double(1.0)).await.unwrap();
    db.process_record("T").await.unwrap();
    assert_eq!(a(&db), [20.0, 2.0]);
    put(&db, "BAD", 5.0).await;
    db.process_record("T").await.unwrap();
    assert_eq!(a(&db), [20.0, 2.0], "abandoned");
    put(&db, "BAD", 0.0).await;
    db.process_record("T").await.unwrap();
    assert_eq!(a(&db), [200.0, 20.0]);
}
