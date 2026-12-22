//! `epidRecord.c:204-214` runs `do_pid`, whose last act is the OUTL put
//! (`devEpidSoft.c:221`), and only then stamps, checks the alarm limits and
//! monitors.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;

/// `PID` with VAL 100 over a HIHI of 50 at INVALID and feedback already on, so
/// that the cycle does not read OUTL first. For OUTL, `T` takes a value and `L`
/// lifts HIHI over VAL.
async fn process_once(fields: &str) -> Arc<PvDatabase> {
    std_rs::register_std_dbd();
    let db = format!(
        r#"
record(calc, "T") {{ field(CALC, "A") }}
record(calcout, "L") {{ field(CALC, "200") field(OUT, "PID.HIHI") }}
record(epid, "PID") {{
    field(DTYP, "Soft Channel") field(STPL, "100") field(KP, "1") field(MDT, "0")
    field(DRVH, "1000") field(DRVL, "-1000") field(INP, "T.B") field(FBON, "1")
    field(FBOP, "1")
    field(HIHI, "50") field(HHSV, "INVALID")
    {fields}
}}
"#
    );
    let (db, _) = IocBuilder::new()
        .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.process_record_with_links("PID", &mut ProcStack::new())
        .await
        .unwrap();
    db
}

fn stat(db: &PvDatabase) -> u16 {
    db.get_record("PID").unwrap().read().common.stat
}

/// The failed put raises LINK/INVALID first; HIHI at the same severity does
/// not displace it.
#[epics_base_rs::epics_test]
async fn a_failed_outl_put_outranks_the_limit_of_its_severity() {
    let db = process_once(r#"field(OUTL, "T.NAME")"#).await;
    assert_eq!(stat(&db), alarm_status::LINK_ALARM);
}

#[epics_base_rs::epics_test]
async fn a_landed_outl_put_leaves_the_limit_alarm() {
    let db = process_once(r#"field(OUTL, "T.A")"#).await;
    assert_eq!(stat(&db), alarm_status::HIHI_ALARM);
}

/// OUTL's chain moves HIHI: the limit checked is the one it left.
#[epics_base_rs::epics_test]
async fn the_limits_are_those_the_outl_chain_left() {
    let db = process_once(r#"field(OUTL, "L.A PP")"#).await;
    assert_eq!(stat(&db), alarm_status::NO_ALARM);
}

/// TIME taken through TSEL is the one OUTL's target got from this cycle.
#[epics_base_rs::epics_test]
async fn the_cycle_is_stamped_after_outl() {
    let db = process_once(r#"field(OUTL, "T.A PP") field(TSEL, "T.TIME")"#).await;
    let time = |name: &str| db.get_record(name).unwrap().read().common.time;
    assert_eq!(time("PID"), time("T"));
}
