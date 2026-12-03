//! B106: a put to a transform `A..P` field whose input link is not CONSTANT
//! is refused by `special` returning 1 (`transformRecord.c:651-660`), not
//! `S_db_noMod`, so pvxs's `doDbPut` throws `errSymLookup(1)`
//! (`iocsource.cpp:451-463`) — strerror(1), "Operation not permitted".
#![cfg(all(feature = "qsrv-core", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::transform::TransformRecord;
use epics_base_rs::types::DbFieldType;
use epics_bridge_rs::error::BridgeError;
use epics_bridge_rs::qsrv::channel::BridgeChannel;
use epics_bridge_rs::qsrv::{NtType, ProcessMode, PutOptions};
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};

const DB: &str = r#"
record(ai, "B106:ai") {}
record(transform, "B106:tr") { field(INPA, "B106:ai") }
"#;

#[tokio::test]
async fn a_linked_transform_input_put_answers_status_one() {
    let (db, _) = IocBuilder::new()
        .with_database(Arc::new(PvDatabase::new()))
        .register_record_type("transform", || Box::new(TransformRecord::default()))
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let a = BridgeChannel::from_cached(
        db.clone(),
        "B106:tr.A".into(),
        "B106:tr".into(),
        "A".into(),
        NtType::Scalar,
        DbFieldType::Double,
    );
    let mut put = PvStructure::new("epics:nt/NTScalar:1.0");
    put.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
    let r = a
        .put_with_options(
            &put,
            PutOptions {
                process: ProcessMode::Passive,
                block: false,
            },
        )
        .await;
    assert!(
        matches!(&r, Err(BridgeError::PutRejected(m)) if m == "Operation not permitted"),
        "{r:?}"
    );
}
