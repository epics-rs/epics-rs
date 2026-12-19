//! A relink's `dbRemoveLink` (`dbAccess.c:1167`) hands the lset every link
//! the old one held: a DB link's CA view once its target left and a put
//! opened it, and a calc link's children (`lnkCalc_remove`,
//! `lnkCalc.c:468-482`). A local DB link's CA view is handed over too, and
//! its lset holds nothing for it.

use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{
    LinkHolder, LinkPutOp, LinkRef, LinkSerial, LinkSet, ProcStack, PvDatabase,
};
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;

/// Records the latch of every put it carries and of every link removed.
#[derive(Default)]
struct Carried {
    puts: Mutex<Vec<LinkSerial>>,
    removed: Mutex<Vec<LinkSerial>>,
}

#[async_trait::async_trait]
impl LinkSet for Carried {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        _: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        self.puts.lock().unwrap().push(link.serial());
        Ok(())
    }
    fn remove_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) {
        self.removed.lock().unwrap().push(link.serial());
    }
}

async fn setup() -> (PvDatabase, Arc<Carried>) {
    let db = PvDatabase::new();
    db.ca_link_init();
    let lset = Arc::new(Carried::default());
    db.register_link_set("ca", lset.clone()).await;
    db.process_cp_links_on_connect().await;
    (db, lset)
}

async fn put_out(db: &PvDatabase, rec: &str, out: &str) {
    db.put_pv_no_process(format!("{rec}.OUT"), EpicsValue::String(out.into()))
        .await
        .unwrap();
}

async fn process(db: &PvDatabase, rec: &str) {
    db.get_record(rec).unwrap().write().common.udf = 0;
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .or_else(epics_base_rs::error::CaError::unless_process_status)
        .unwrap();
    db.sync_external_link_puts().await;
}

/// Process `rec` once and return the latch its put went through.
async fn put_through(db: &PvDatabase, lset: &Carried, rec: &str) -> LinkSerial {
    process(db, rec).await;
    let puts = lset.puts.lock().unwrap();
    assert_eq!(puts.len(), 1, "one put reached the lset");
    puts[0]
}

#[epics_macros_rs::epics_test]
async fn a_relink_removes_a_departed_db_links_channel() {
    let (db, lset) = setup().await;
    db.add_record("GONE", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();
    db.add_record("SRC", Box::new(AoRecord::new(1.0)))
        .await
        .unwrap();
    put_out(&db, "SRC", "GONE").await;
    assert!(db.remove_record("GONE").await);
    let carried = put_through(&db, &lset, "SRC").await;

    put_out(&db, "SRC", "ELSEWHERE CA").await;
    assert_eq!(*lset.removed.lock().unwrap(), [carried]);
}

#[epics_macros_rs::epics_test]
async fn a_relink_of_a_local_db_link_hands_over_only_its_own_link() {
    let (db, lset) = setup().await;
    db.add_record("HERE", Box::new(AiRecord::new(0.0)))
        .await
        .unwrap();
    db.add_record("SRC", Box::new(AoRecord::new(1.0)))
        .await
        .unwrap();
    put_out(&db, "SRC", "HERE").await;
    process(&db, "SRC").await;

    put_out(&db, "SRC", "").await;
    assert!(lset.puts.lock().unwrap().is_empty());
    assert_eq!(lset.removed.lock().unwrap().len(), 1);
}

#[epics_macros_rs::epics_test]
async fn a_relink_removes_a_calc_links_out_child() {
    let (db, lset) = setup().await;
    db.add_record("SRC", Box::new(AoRecord::new(1.0)))
        .await
        .unwrap();
    put_out(&db, "SRC", "{calc:{out:{ca:'CALC:OUT'}}}").await;
    let carried = put_through(&db, &lset, "SRC").await;

    put_out(&db, "SRC", "").await;
    assert_eq!(*lset.removed.lock().unwrap(), [carried]);
}
