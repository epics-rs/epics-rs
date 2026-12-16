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

const DB: &str = r#"
record(ao, "SIZE") { field(OUT, "T.C PP") }
record(transform, "T") {
    field(CLCA, "d+c/2")
    field(OUTA, "XP PP")
}
record(ao, "XP") { field(OUT, "T.A PP") }
"#;

type Db = Arc<epics_base_rs::server::database::PvDatabase>;

fn val(db: &Db, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

#[epics_macros_rs::epics_test]
async fn a_value_written_back_by_its_own_output_is_recomputed_next_cycle() {
    let db = IocBuilder::new()
        .register_record_type("transform", || Box::new(TransformRecord::new()))
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;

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
