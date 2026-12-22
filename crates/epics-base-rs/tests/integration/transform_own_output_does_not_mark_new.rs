//! transform marks a value field "new" only when the put did not come from
//! its own processing — synApps `transformRecord.c:698-705`:
//!
//! ```c
//! /* Mark value field as "new", unless we caused the field to be written */
//! if (ptran->pact == 0) {
//!     ...
//!     ptran->map |= (1<<i); /* note new value (don't do calc) */
//! ```
//!
//! optics `2slit.db` relies on it: `t1`'s OUTA reaches `t1.A` again through
//! `xp`, while `t1` is still active. Marked, A skipped its CLCA on every later
//! cycle, so a `size` put re-wrote the old blade position.

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::EpicsValue;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

const DB: &str = r#"
record(ao, "SIZE") { field(OUT, "T.C PP") }
record(transform, "T") {
    field(CLCA, "d+c/2")
    field(OUTA, "XP PP")
}
record(ao, "XP") { field(OUT, "T.A PP") }
"#;

/// `R` puts B into itself, with no record between.
const SELF_LINK: &str = r#"
record(transform, "R") {
    field(CLCA, "C+1")
    field(CLCB, "A*2")
    field(CLCD, "B")
    field(OUTB, "R.B NPP")
    field(OUTD, "RD PP")
}
record(ao, "RD") {}
"#;

type Db = Arc<epics_base_rs::server::database::PvDatabase>;

fn val(db: &Db, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn ioc(db: &str) -> Db {
    IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

#[epics_macros_rs::epics_test]
async fn a_value_written_back_by_its_own_output_is_recomputed_next_cycle() {
    let db = ioc(DB).await;

    db.put_pv_and_post("SIZE", EpicsValue::Double(2.0))
        .await
        .unwrap();
    db.process_record("SIZE").await.unwrap();
    assert_eq!((val(&db, "T.A"), val(&db, "XP")), (1.0, 1.0));

    db.put_pv_and_post("SIZE", EpicsValue::Double(4.0))
        .await
        .unwrap();
    db.process_record("SIZE").await.unwrap();
    assert_eq!((val(&db, "T.A"), val(&db, "XP")), (2.0, 2.0));
}

#[epics_macros_rs::epics_test]
async fn a_value_put_into_the_record_by_its_own_link_is_recomputed_next_cycle() {
    let db = ioc(SELF_LINK).await;
    let mut seen = Vec::new();
    for c in [1.0, 2.0, 3.0] {
        db.put_pv("R.C", EpicsValue::Double(c)).await.unwrap();
        db.process_record("R").await.unwrap();
        seen.push(val(&db, "RD"));
    }
    assert_eq!(seen, [4.0, 6.0, 8.0], "2 * (C + 1)");
}

/// The other side of the rule: a put from another thread that arrives while
/// `T` processes waits for the cycle's end and marks B, so the next cycle
/// keeps the value put instead of computing CLCB over it.
#[epics_macros_rs::epics_test]
async fn an_outside_put_during_processing_still_marks_its_field() {
    static DB_CELL: std::sync::OnceLock<Db> = std::sync::OnceLock::new();
    static PUT: std::sync::OnceLock<std::thread::JoinHandle<()>> = std::sync::OnceLock::new();
    let db = IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .register_subroutine("outside_put", |_| {
            PUT.get_or_init(|| {
                let (about_to_put, started) = std::sync::mpsc::channel();
                let put = std::thread::spawn(move || {
                    let db = DB_CELL.get().unwrap();
                    epics_base_rs::runtime::task::test_block_on(async move {
                        about_to_put.send(()).unwrap();
                        db.put_pv("T.B", EpicsValue::Double(70.0)).await.unwrap();
                    });
                });
                started.recv().unwrap();
                put
            });
            Ok(0)
        })
        .db_string(
            r#"
record(transform, "T") {
    field(CLCB, "A+1")
    field(CLCD, "B")
    field(OUTA, "S.A PP")
}
record(sub, "S") { field(SNAM, "outside_put") }
"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    db.ioc_init().await;
    assert!(DB_CELL.set(db.clone()).is_ok());

    db.process_record("T").await.unwrap();
    let put = PUT.get().expect("T's OUTA ran S");
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !put.is_finished() {
        assert!(Instant::now() < deadline, "the put never went in");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
    }
    db.process_record("T").await.unwrap();
    assert_eq!((val(&db, "T.B"), val(&db, "T.D")), (70.0, 70.0));
    db.process_record("T").await.unwrap();
    assert_eq!(val(&db, "T.B"), 1.0, "one put, one cycle");
}
