//! C `dbProcess` jumps to `all_done` when a disabled record already holds
//! DISABLE_ALARM (`dbAccess.c:579-580`), before the NSTA/NSEV clear at
//! `:584-585`: the LINK/INVALID a failed SDIS read raised in that cycle
//! stays pending, and the next enabled cycle's `recGblResetAlarms` takes it.
//! softIoc on the same records: NSTA LINK, NSEV INVALID after the failed
//! read, then SEVR INVALID / STAT LINK once SDIS reads 0.

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::types::EpicsValue;

async fn build() -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(
            r#"record(stringin, "S") { field(VAL, "1") }
               record(ai, "D") { field(SDIS, "S") field(DISV, "1") field(DISS, "MINOR") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

async fn process(db: &PvDatabase, rec: &str) {
    let _ = db
        .process_record_with_links(rec, &mut ProcStack::new())
        .await;
}

fn set_s(db: &PvDatabase, val: &str) {
    db.get_record("S")
        .unwrap()
        .write()
        .record
        .put_field("VAL", EpicsValue::String(val.into()))
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn failed_sdis_read_while_disabled_keeps_its_link_alarm_pending() {
    let db = build().await;
    process(&db, "D").await;
    {
        let r = db.get_record("D").unwrap();
        let c = &r.read().common;
        assert_eq!(
            (c.stat, c.sevr),
            (alarm_status::DISABLE_ALARM, AlarmSeverity::Minor)
        );
    }
    set_s(&db, "abc");
    process(&db, "D").await;
    let r = db.get_record("D").unwrap();
    let c = &r.read().common;
    assert_eq!(c.disa, 1, "a failed read leaves DISA");
    assert_eq!(
        (c.stat, c.sevr),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Minor)
    );
    assert_eq!(
        (c.nsta, c.nsev),
        (alarm_status::LINK_ALARM, AlarmSeverity::Invalid),
        "C leaves the failed SDIS read's NSTA/NSEV (dbAccess.c:579-580)"
    );
}

#[epics_macros_rs::epics_test]
async fn the_re_enabled_cycle_takes_the_pending_link_alarm() {
    let db = build().await;
    process(&db, "D").await;
    set_s(&db, "abc");
    process(&db, "D").await;
    set_s(&db, "0");
    process(&db, "D").await;
    let r = db.get_record("D").unwrap();
    let c = &r.read().common;
    assert_eq!(
        (c.stat, c.sevr),
        (alarm_status::LINK_ALARM, AlarmSeverity::Invalid),
        "softIoc: SEVR INVALID / STAT LINK on the re-enabled cycle"
    );
}
