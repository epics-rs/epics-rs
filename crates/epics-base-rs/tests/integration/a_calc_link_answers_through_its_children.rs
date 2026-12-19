//! lnkCalc's lset is volatile (`lnkCalc.c:772-773`): `lnkCalc_open` opens
//! each child as a link of the calc link's field (`lnkCalc.c:449-466`), and
//! `lnkCalc_isConn` is down while a volatile child is (`:495-519`), so base
//! calcout's `INAV` reads `Ext PV OK` or `Ext PV NC` by the children
//! (`calcoutRecord.c:166-179`, `:744-760`).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{
    LinkHolder, LinkOpen, LinkRef, LinkSet, ProcStack, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// `menu(calcoutINAV)`.
const EXT_NC: f64 = 0.0;
const EXT_OK: f64 = 1.0;

/// A pva lset that records each open and answers a connection the test
/// sets.
#[derive(Default)]
struct Pva {
    connected: AtomicBool,
    opened: Mutex<Vec<(String, String, String)>>,
}

#[async_trait::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.connected.load(Ordering::Relaxed)
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn open_link(&self, holder: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        self.opened.lock().unwrap().push((
            String::from_utf8_lossy(holder.record).into_owned(),
            holder.field.to_string(),
            String::from_utf8_lossy(link.name).into_owned(),
        ));
        LinkOpen::Lset
    }
}

const DB: &str = r#"
record(calcout,"CO"){field(CALC,"A") field(INPA,{calc:{expr:"A",args:[{pva:"X"}]}})}
record(calcout,"CK"){field(CALC,"A") field(INPA,{calc:{expr:"A",args:[1]}})}
"#;

async fn build() -> (Arc<PvDatabase>, Arc<Pva>) {
    let pva = Arc::new(Pva::default());
    let lset = pva.clone();
    let ioc = IocBuilder::new()
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    (db, pva)
}

fn inav(db: &PvDatabase, rec: &str) -> f64 {
    db.get_pv(format!("{rec}.INAV")).unwrap().to_f64().unwrap()
}

#[epics_macros_rs::epics_test]
async fn a_calc_links_pva_child_is_opened_for_its_field() {
    let (_db, pva) = build().await;
    assert_eq!(
        *pva.opened.lock().unwrap(),
        [("CO".to_string(), "INPA".to_string(), "X".to_string())]
    );
}

#[epics_macros_rs::epics_test]
async fn a_calc_link_of_constants_is_connected_at_init() {
    let (db, _pva) = build().await;
    assert_eq!(inav(&db, "CK"), EXT_OK);
}

#[epics_macros_rs::epics_test]
async fn a_calc_links_status_follows_its_volatile_child() {
    let (db, pva) = build().await;
    assert_eq!(inav(&db, "CO"), EXT_NC);
    pva.connected.store(true, Ordering::Relaxed);
    db.process_record_with_links("CO", &mut ProcStack::new())
        .await
        .or_else(epics_base_rs::error::CaError::unless_process_status)
        .unwrap();
    assert_eq!(inav(&db, "CO"), EXT_OK);
}
