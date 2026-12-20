//! A static set (`dbPutString`) of SIML after iocInit stores the text and its
//! link in the field's own store, as the `.db` load does, so the next read
//! pass (`mcaRecord.c:1097-1132`) takes SIMM from the new link.

// RTEMS-EXEC-MODEL-ALLOW(1): no CA server is built; the reactor is
// `#[tokio::test]`'s own, which the exec backend does not remove.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(waveform, "WF") { field(NELM, "4") field(FTVL, "LONG") }
record(bo, "SM") { field(VAL, "0") }
record(bo, "SM2") { field(VAL, "1") }
record(mca, "MA") {
    field(DTYP, "Soft Channel")
    field(INP, "WF")
    field(NMAX, "4")
    field(SIML, "SM")
}
"#;

#[tokio::test]
async fn a_static_siml_set_after_init_is_stored_and_read() {
    let (name, factory) = mca_rs::mca_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .register_device_support("mca", &mca_rs::DEV_MCA_SOFT, || Box::new(mca_rs::SoftMca))
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let get = |pv: &str| db.get_pv(pv).unwrap();

    db.put_pv_static("MA.SIML", "SM2").await.unwrap();
    assert_eq!(get("MA.SIML"), EpicsValue::String("SM2 NPP NMS".into()));
    db.put_record_field_from_ca_no_notify("MA", "READ", EpicsValue::Short(1))
        .await
        .unwrap();
    assert_eq!(get("MA.SIMM").to_f64(), Some(1.0), "a read pass reads SM2");
}
