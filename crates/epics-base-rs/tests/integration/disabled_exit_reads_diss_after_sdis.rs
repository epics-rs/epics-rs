//! C `dbProcess` reads DISS for the disable alarm (`dbAccess.c:582`) after
//! the SDIS `dbGetLink` (`:566`), all under the one `dbScanLock`. A PP SDIS
//! link processes its source inside that read, so a DISS the source's OUT
//! writes is the DISS raised. softIoc on the same records: SEVR MAJOR.

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;
use epics_base_rs::server::record::AlarmSeverity;

#[epics_macros_rs::epics_test]
async fn the_disable_alarm_raises_the_diss_the_sdis_read_wrote() {
    let db: std::sync::Arc<PvDatabase> = IocBuilder::new()
        .db_string(
            r#"record(calcout, "W") { field(CALC, "2") field(OUT, "E.DISS") field(OOPT, "Every Time") }
               record(ai, "E") { field(SDIS, "W PP") field(DISV, "2") field(DISS, "MINOR") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let _ = db
        .process_record_with_links("E", &mut ProcStack::new())
        .await;
    let r = db.get_record("E").unwrap();
    let c = &r.read().common;
    assert_eq!(c.diss, 2, "W's OUT wrote E.DISS during the SDIS read");
    assert_eq!(
        (c.stat, c.sevr),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Major),
        "C raises the DISS read after dbGetLink (dbAccess.c:582)"
    );
}

/// C compares DISA with DISV (`dbAccess.c:569`) after the same read, so a
/// DISV the source writes decides the exit. softIoc: STAT DISABLE.
#[epics_macros_rs::epics_test]
async fn the_disabled_exit_compares_the_disv_the_sdis_read_wrote() {
    let db: std::sync::Arc<PvDatabase> = IocBuilder::new()
        .db_string(
            r#"record(calcout, "W") { field(CALC, "2") field(OUT, "E.DISV") field(OOPT, "Every Time") }
               record(ai, "E") { field(SDIS, "W PP") field(DISV, "5") field(DISS, "MINOR") }"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let _ = db
        .process_record_with_links("E", &mut ProcStack::new())
        .await;
    let r = db.get_record("E").unwrap();
    let c = &r.read().common;
    assert_eq!(
        (c.disa, c.disv),
        (2, 2),
        "W's OUT wrote E.DISV during the SDIS read"
    );
    assert_eq!(
        (c.stat, c.sevr),
        (alarm_status::DISABLE_ALARM, AlarmSeverity::Minor),
        "C compares the DISV read after dbGetLink (dbAccess.c:569)"
    );
}
