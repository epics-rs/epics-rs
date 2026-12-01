//! An asynInt32 `ao` readback whose raw value falls off its breakpoint table
//! ends that cycle at WRITE/INVALID with VAL held: the alarm is
//! devAsynInt32's own, raised by `processAo` (devAsynInt32.c:983-991). It
//! used to be lost, as the record raised it in its alarm check, which runs
//! ahead of the readback.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use asyn_rs::param::ParamType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::alarm_status;

struct Drv(PortDriverBase);

impl PortDriver for Drv {
    fn base(&self) -> &PortDriverBase {
        &self.0
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0
    }
}

const RECORDS: &str = r#"
record(ao, "AO") { field(DTYP, "asynInt32") field(OUT, "@asyn(RBKBPT,0,1)I32") field(LINR, "typeKdegC") field(VAL, "100") info(asyn:READBACK, "1") }
"#;

/// (STAT, SEVR, VAL) once RVAL shows `raw` and STAT is `stat`, or the last
/// snapshot when the budget runs out.
async fn after_readback(db: &PvDatabase, raw: i32, stat: u16) -> (u16, u16, f64) {
    let get = |f: &str| db.get_pv(format!("AO.{f}")).unwrap().to_f64().unwrap();
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let got = (get("STAT") as u16, get("SEVR") as u16, get("VAL"));
        if (get("RVAL") as i32 == raw && got.0 == stat) || Instant::now() >= deadline {
            return got;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

#[epics_base_rs::epics_test]
async fn a_readback_past_the_table_raises_write_invalid() {
    let db = Arc::new(PvDatabase::new());
    let mut base = PortDriverBase::new(
        "RBKBPT",
        1,
        PortFlags::default(),
        InterfaceMask::INT32 | InterfaceMask::DRV_USER,
        InterfaceMask::INT32,
    );
    let reason = base.create_param("I32", ParamType::Int32).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Drv(base), RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        "RBKBPT",
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_file(
            concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../epics-base-rs/dbd/bptTypeKdegC.dbd"
            ),
            &HashMap::new(),
        )
        .unwrap()
        .db_string(RECORDS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();

    let post = |raw: i32| {
        runtime.port_handle().with_driver::<Drv, _>(move |d| {
            d.0.set_int32_param(reason, 0, raw).unwrap();
            d.0.call_param_callbacks(0).unwrap();
        })
    };

    // Past the table's last raw point (4098.87).
    post(999_999).await.unwrap();
    assert_eq!(
        after_readback(&db, 999_999, alarm_status::WRITE_ALARM).await,
        (alarm_status::WRITE_ALARM, 3, 100.0)
    );

    // Inside it: 74 + (500 - 299.2687) * 89 / 361.484044.
    post(500).await.unwrap();
    let (stat, sevr, val) = after_readback(&db, 500, alarm_status::NO_ALARM).await;
    assert_eq!((stat, sevr), (alarm_status::NO_ALARM, 0));
    assert!((val - 123.4215).abs() < 1e-3, "VAL {val}");
}
