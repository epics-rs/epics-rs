//! C `dbPutField` refuses a record attribute (`special == SPC_ATTRIBUTE`,
//! which `dbNameToAddr` gives `RTYP` and its `$` view alike) with
//! `S_db_noMod` before any other gate (`dbAccess.c:1254-1255`): ahead of
//! DISP, and ahead of the `DBR_PUT_ACKT` dispatch `dbPut` makes.

use std::collections::HashMap;

use epics_base_rs::error::CaError;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::AlarmAck;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(ao, "D") { field(DISP, "1") }
record(ao, "A") { }
"#;

#[epics_macros_rs::epics_test]
async fn an_attribute_put_is_no_mod_ahead_of_disp_and_the_ack_dispatch() {
    let (db, _) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    for field in ["RTYP", "RTYP$"] {
        let put = db
            .put_record_field_from_ca("D", field, EpicsValue::String("x".into()))
            .await;
        assert!(
            matches!(put, Err(CaError::ReadOnlyField(_))),
            "D.{field}: {put:?}"
        );
    }

    let ackt = db.get_pv("A.ACKT").unwrap();
    let put = db
        .put_alarm_ack_from_ca("A", "RTYP", AlarmAck::Transient, 0)
        .await;
    assert!(
        matches!(put, Err(CaError::ReadOnlyField(_))),
        "A.RTYP ackt: {put:?}"
    );
    assert_eq!(db.get_pv("A.ACKT").unwrap(), ackt);
}
