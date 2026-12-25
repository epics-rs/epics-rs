//! The first pass of `do_pid` has no pass before it: in C its CT is the EPICS
//! epoch (`devEpidSoft.c:121-125`), so MDT never holds it back and D is 0.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

use crate::common::serve;

const DSETS: &[&str] = &["Soft Channel", "Async Soft Channel"];

async fn epid(dtyp: &str, mdt: &str) -> (Arc<PvDatabase>, ScanOwner) {
    std_rs::register_std_dbd();
    let records = format!(
        r#"
record(ao, "CV") {{ field(VAL, "1") }}
record(ao, "T") {{ field(VAL, "7") }}
record(epid, "PID") {{
    field(DTYP, "{dtyp}") field(STPL, "5") field(INP, "CV") field(OUTL, "T PP")
    field(KP, "2") field(KI, "1") field(KD, "3") field(MDT, "{mdt}")
    field(DRVH, "1e9") field(DRVL, "-1e9") field(FBON, "1")
}}
"#
    );
    serve(
        IocBuilder::new()
            .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
            .db_string(&records, &HashMap::new())
            .unwrap(),
    )
    .await
}

/// Puts `cval` and processes: what OUTL's target holds, then DT and D.
async fn pass(db: &Arc<PvDatabase>, cval: f64) -> [f64; 3] {
    db.put_pv("CV", EpicsValue::Double(cval)).await.unwrap();
    db.put_record_field_from_ca("PID", "PROC", EpicsValue::Short(1))
        .await
        .unwrap();
    ["T", "PID.DT", "PID.D"].map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

#[epics_base_rs::epics_test]
async fn mdt_holds_back_the_second_pass_and_not_the_first() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, "1000").await;
        assert_eq!(pass(&db, 1.0).await, [15.0, 0.0, 0.0], "{dtyp}");
        assert_eq!(pass(&db, 2.0).await, [15.0, 0.0, 0.0], "{dtyp}");
    }
}

#[epics_base_rs::epics_test]
async fn the_derivative_starts_with_the_second_pass() {
    for dtyp in DSETS {
        let (db, _scan) = epid(dtyp, "0").await;
        assert_eq!(pass(&db, 1.0).await, [15.0, 0.0, 0.0], "{dtyp}");
        let [_, dt, d] = pass(&db, 2.0).await;
        assert!(dt > 0.0, "{dtyp}");
        assert!((d * dt + 6.0).abs() < 1e-9, "{dtyp}: D {d}, DT {dt}");
    }
}
