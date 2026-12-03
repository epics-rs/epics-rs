//! C raises "BPT Error" only inside `convert()` (`aiRecord.c:434-436`), which
//! a Soft Channel read never reaches (`read_ai` returns 2), so once the record
//! runs Soft Channel the alarm is gone on its next process.

use std::collections::HashMap;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status::SOFT_ALARM;
use epics_base_rs::types::EpicsValue;

fn stat_sevr(db: &PvDatabase, name: &str) -> (u16, u16) {
    let rec = db.get_record(name).unwrap();
    let inst = rec.read();
    (inst.common.stat, inst.common.sevr as u16)
}

async fn ioc(inp: &str) -> std::sync::Arc<PvDatabase> {
    let db = format!(
        r#"record(longin, "R:SRC") {{ field(VAL, "500") }}
           record(ai, "R:BPT") {{ field(DTYP, "Raw Soft Channel") field(INP, "{inp}")
               field(LINR, "typeKdegC") }}"#
    );
    let (db, _) = IocBuilder::new()
        .db_string(&db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db
}

/// A constant INP takes `ProcessOwner::process_in` under Soft Channel and a
/// DB-link INP takes `process()` with its convert skipped.
#[epics_macros_rs::epics_test]
async fn a_bpt_error_does_not_outlive_the_convert_that_raised_it() {
    for inp in ["500", "R:SRC"] {
        let db = ioc(inp).await;
        db.process_record("R:BPT").await.unwrap();
        assert_eq!(
            stat_sevr(&db, "R:BPT"),
            (SOFT_ALARM, 2),
            "{inp}: an unloaded table raises SOFT/MAJOR"
        );
        db.process_record("R:BPT").await.unwrap();
        assert_eq!(
            stat_sevr(&db, "R:BPT"),
            (SOFT_ALARM, 2),
            "{inp}: every converting cycle raises it again"
        );

        // The INP put is what swaps the dset to the new DTYP's
        // (`dbPutFieldLink`, dbAccess.c:1127-1199).
        db.put_record_field_from_ca_no_notify(
            "R:BPT",
            "DTYP",
            EpicsValue::String("Soft Channel".into()),
        )
        .await
        .unwrap();
        db.put_record_field_from_ca_no_notify("R:BPT", "INP", EpicsValue::String(inp.into()))
            .await
            .unwrap();
        db.process_record("R:BPT").await.unwrap();
        db.process_record("R:BPT").await.unwrap();
        assert_eq!(
            stat_sevr(&db, "R:BPT"),
            (0, 0),
            "{inp}: Soft Channel never converts, so C carries no BPT Error"
        );
        assert_eq!(db.get_pv("R:BPT").unwrap(), EpicsValue::Double(500.0));
    }
}
