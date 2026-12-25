//! `process()` runs `checkLinks` and then `GetMotorLimits` over the links it
//! found usable (`tableRecord.c:439-442`), so the first cycle after a limit
//! link connects compares with the motor's limits, and the first after it is
//! lost reads nothing and keeps them. oracleTableIoc with its motors on
//! another IOC answers the same values.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::server::database::{LinkDbfType, LinkRef, LinkSet, LinkShape, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;
use optics_rs::records::table::TableRecord;

const DB: &str = r#"
record(ao, "M0Y") { }
record(ao, "M1Y") { }
record(ao, "M2Y") { }
record(table, "T") {
    field(GEOM, "SRI")
    field(LX, "100")
    field(LZ, "100")
    field(SX, "50")
    field(SZ, "50")
    field(M0YL, "M0Y")
    field(R0YI, "M0Y")
    field(M1YL, "M1Y")
    field(R1YI, "M1Y")
    field(H1YL, "R:M1Y.HLM CA")
    field(L1YL, "R:M1Y.LLM CA")
    field(M2YL, "M2Y")
    field(R2YI, "M2Y")
}
"#;

/// The motors' IOC: up as its flag says, `M1Y`'s limits ±2.
struct Remote(Arc<AtomicBool>);

#[epics_base_rs::async_trait]
impl LinkSet for Remote {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.0.load(Ordering::SeqCst)
    }
    fn link_shape(&self, link: LinkRef<'_>) -> Option<LinkShape> {
        self.is_connected(link).then_some(LinkShape {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
        })
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        let limit = if link.name.ends_with(b"HLM") {
            2.0
        } else {
            -2.0
        };
        self.is_connected(link).then_some(EpicsValue::Double(limit))
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
}

async fn put_y(db: &PvDatabase, y: f64) {
    db.put_record_field_from_ca("T", "Y", EpicsValue::Double(y))
        .await
        .unwrap();
}

fn read<const N: usize>(db: &PvDatabase, pvs: [&str; N]) -> [f64; N] {
    pvs.map(|pv| db.get_pv(pv).unwrap().to_f64().unwrap())
}

/// In a process of its own: `build_ioc` is the process's one `iocBuild`.
#[epics_base_rs::epics_test]
async fn the_first_cycle_after_a_change_already_follows_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let up = Arc::new(AtomicBool::new(false));
    let remote = Arc::new(Remote(up.clone()));
    let ioc = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .register_record_type("ao", || Box::new(AoRecord::default()))
        .register_link_type("ca", move |db| async move {
            db.register_link_set("ca", remote).await;
            Vec::new()
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);

    put_y(&db, 1.0).await;
    assert_eq!(read(&db, ["T.H1Y", "T.L1Y", "M1Y"]), [0.0, 0.0, 1.0]);

    up.store(true, Ordering::SeqCst);
    put_y(&db, 3.0).await;
    assert_eq!(read(&db, ["T.H1Y", "T.L1Y"]), [2.0, -2.0]);
    assert_eq!(read(&db, ["T.LVIO", "T.Y", "M1Y"]), [1.0, 1.0, 1.0]);

    up.store(false, Ordering::SeqCst);
    put_y(&db, 1.5).await;
    assert_eq!(read(&db, ["T.H1Y", "T.L1Y", "T.SEVR"]), [2.0, -2.0, 0.0]);
    assert_eq!(read(&db, ["T.LVIO", "T.Y", "M1Y"]), [0.0, 1.5, 1.5]);
}
