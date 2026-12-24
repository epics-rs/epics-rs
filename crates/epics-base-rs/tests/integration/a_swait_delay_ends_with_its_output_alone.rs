//! `swaitRecord.c:394-397`: the pass that ends an ODLY delay is `execOutput`
//! and a `return`, ahead of the SIMM switch, `recGblGetTimeStamp` and
//! `monitor()`. What the first pass read, stamped and raised stands.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{EpicsValue, WallTime};

const MINOR: f64 = 1.0;
const INVALID: f64 = 3.0;

async fn ioc(fields: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .db_string(
            &format!(
                r#"record(calc, "SRC") {{ field(CALC, "VAL+1") }}
                   record(calc, "F") {{ field(CALC, "VAL+1") }}
                   record(swait, "W") {{ field(ODLY, "1e6") field(FLNK, "F") {fields} }}"#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();
    db
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn state(db: &PvDatabase) -> (EpicsValue, f64, WallTime) {
    (
        db.get_pv("W.STAT").unwrap(),
        num(db, "W.SEVR"),
        db.get_record("W").unwrap().read().common.time,
    )
}

/// One cycle; what its first pass left stands after its second.
async fn cycle(db: &PvDatabase) -> f64 {
    db.process_record_with_links("W", &mut ProcStack::new())
        .await
        .unwrap();
    assert_eq!(num(db, "W.PACT"), 1.0, "waits");
    let started = state(db);
    let forwarded = num(db, "F");
    db.process_record_continuation("W", &mut ProcStack::new())
        .await
        .unwrap();
    assert_eq!(num(db, "W.PACT"), 0.0, "done");
    assert_eq!(num(db, "F"), forwarded + 1.0, "forwards at its end");
    assert_eq!(state(db), started);
    assert_eq!(num(db, "W.NSEV"), 0.0, "owes no alarm");
    num(db, "W.SEVR")
}

#[epics_macros_rs::epics_test]
async fn a_simulated_cycle_reads_siol_once() {
    let db =
        ioc(r#"field(SIMM, "YES") field(SIMS, "MINOR") field(SIOL, "SRC PP") field(CALC, "9")"#)
            .await;
    for read in [1.0, 2.0] {
        assert_eq!(cycle(&db).await, MINOR);
        assert_eq!((num(&db, "SRC"), num(&db, "W")), (read, read));
    }
}

async fn calc(db: &PvDatabase, text: &str) {
    db.put_record_field_from_ca("W", "CALC", EpicsValue::String(text.into()))
        .await
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn the_alarm_of_the_first_pass_stands_until_the_next_cycle() {
    let db = ioc("").await;
    calc(&db, "(").await;
    for _ in 0..2 {
        assert_eq!(cycle(&db).await, INVALID);
    }
    calc(&db, "5").await;
    assert_eq!(cycle(&db).await, 0.0);
    assert_eq!(num(&db, "W"), 5.0);
}

#[epics_macros_rs::epics_test]
async fn a_failed_input_read_is_raised_once() {
    let db = ioc(r#"field(INAN, "nosuch.VAL") field(CALC, "A")"#).await;
    for _ in 0..2 {
        assert_eq!(cycle(&db).await, INVALID);
    }
}
