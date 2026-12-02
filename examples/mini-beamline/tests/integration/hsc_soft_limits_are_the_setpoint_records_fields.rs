//! The HSC soft limits are the setpoint records' HOPR/LOPR, as xiahsc.st
//! monitors them (xiahsc.st:125-154): `hsc.template` carries xiahsc.db's
//! values, a move is tested against the limits of each setpoint it changes
//! (:899-905), and a put to a limit field bounds the next move.

#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use asyn_rs::port::DrvUserRequest;
use asyn_rs::port_handle::PortHandle;
use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::{BlockingBridge, sleep};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::BuildMode;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use optics_rs::drivers::hsc::HscHolder;

const PORT: &str = "HSC_LIMITS";
const P: &str = "LIM:hsc1:";

async fn param(port: &PortHandle, name: &str) -> f64 {
    let reason = port
        .drv_user_create(&DrvUserRequest::new(name, 0))
        .await
        .unwrap();
    port.read_float64(reason, 0).await.unwrap()
}

async fn eventually<F: Future<Output = bool>>(mut fact: impl FnMut() -> F) -> bool {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !fact().await {
        if std::time::Instant::now() >= deadline {
            return false;
        }
        sleep(Duration::from_millis(1)).await;
    }
    true
}

fn get(db: &PvDatabase, name: &str) -> EpicsValue {
    db.get_pv(format!("{P}{name}")).unwrap()
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: f64) -> CaResult<()> {
    db.put_record_field_from_ca_no_notify(format!("{P}{record}"), field, EpicsValue::Double(value))
        .await
}

/// Put `value` to `record.field` and wait for the driver to hold it as the
/// limit param `param`.
async fn set_limit(
    db: &PvDatabase,
    port: &PortHandle,
    record: &str,
    field: &str,
    param_name: &str,
    value: f64,
) {
    put(db, record, field, value).await.unwrap();
    assert!(
        eventually(|| async { param(port, param_name).await == value }).await,
        "{param_name} never followed {record}.{field} = {value}"
    );
}

async fn error_is(db: &PvDatabase, code: f64, message: &str) -> bool {
    eventually(|| async {
        get(db, "error").to_f64() == Some(code)
            && get(db, "errMsg") == EpicsValue::String(message.into())
    })
    .await
}

#[epics_base_rs::epics_test]
async fn a_put_to_a_setpoint_records_limit_bounds_the_next_move() {
    let db = Arc::new(PvDatabase::new());
    let holder = HscHolder::new();
    holder
        .create_sim(PORT, 10, &db, &BlockingBridge::capture())
        .unwrap();
    let macros = HashMap::from([
        ("P".to_owned(), "LIM:".to_owned()),
        ("HSC".to_owned(), "hsc1:".to_owned()),
        ("PORT".to_owned(), PORT.to_owned()),
    ]);
    let template = concat!(env!("CARGO_MANIFEST_DIR"), "/db/hsc.template");
    let ioc = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_file(template, &macros)
        .unwrap()
        .build_mode(BuildMode::Isolated)
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    let port = holder.get_port(PORT).unwrap();

    // Bound by the build, before any record can move the slit.
    for (record, param_name, lo, hi) in [
        ("width", "H_GAP", 0.0, 20.0),
        ("height", "V_GAP", 0.0, 20.0),
        ("h0", "H_CENTER", -5.5, 5.5),
        ("v0", "V_CENTER", -5.5, 5.5),
        ("t", "TOP", -1.0, 10.0),
        ("b", "BOTTOM", -1.0, 10.0),
        ("l", "LEFT", -1.0, 10.0),
        ("r", "RIGHT", -1.0, 10.0),
    ] {
        for record in [record.to_owned(), format!("{record}RB")] {
            let limits = (
                get(&db, &format!("{record}.LOPR")).to_f64(),
                get(&db, &format!("{record}.HOPR")).to_f64(),
            );
            assert_eq!(limits, (Some(lo), Some(hi)), "{record}");
        }
        let bound = (
            param(&port, &format!("{param_name}_LOPR")).await,
            param(&port, &format!("{param_name}_HOPR")).await,
        );
        assert_eq!(bound, (lo, hi), "{param_name}");
    }
    assert!(ioc.run().await, "iocRun");
    holder.start_all_polling();

    set_limit(&db, &port, "width", "HOPR", "H_GAP_HOPR", 3.0).await;
    assert!(put(&db, "width", "VAL", 4.0).await.is_err());
    assert!(error_is(&db, 15.0, "H soft limits exceeded").await);
    assert!(eventually(|| async { get(&db, "width").to_f64() == Some(0.0) }).await);

    put(&db, "width", "VAL", 2.0).await.unwrap();
    assert!(error_is(&db, 0.0, "no error").await);

    // h0 0.75 is within h0's and width's limits but takes l to 0.25.
    set_limit(&db, &port, "l", "LOPR", "LEFT_LOPR", 0.5).await;
    assert!(put(&db, "h0", "VAL", 0.75).await.is_err());
    assert!(error_is(&db, 15.0, "H soft limits exceeded").await);

    set_limit(&db, &port, "l", "LOPR", "LEFT_LOPR", -1.0).await;
    put(&db, "h0", "VAL", 0.75).await.unwrap();
    assert!(error_is(&db, 0.0, "no error").await);
}
