//! A calc link's child that its lset opens with no lset is C's child with
//! `plink->lset == NULL` (pvxs `pvaOpenLink`, `pvalink_lset.cpp:70-75`):
//! not volatile, so `lnkCalc_isConn` skips it (`lnkCalc.c:495-519`),
//! nothing for `dbRemoveLink` to remove (`dbLink.c:200-211`), and its read
//! and put fail with no lset (`dbLink.c:334-337`, `:438-441`).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{
    LinkHolder, LinkOpen, LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// `menu(calcoutINAV)`'s `Ext PV OK`.
const EXT_OK: f64 = 1.0;

/// A pva lset that refuses every link named `REFUSED`, connects the others
/// when the test says, and records what reaches it.
#[derive(Default)]
struct Pva {
    connected: AtomicBool,
    reads: Mutex<Vec<String>>,
    puts: Mutex<Vec<String>>,
    removed: Mutex<Vec<String>>,
}

fn name(link: &LinkRef<'_>) -> String {
    String::from_utf8_lossy(link.name).into_owned()
}

#[async_trait::async_trait]
impl LinkSet for Pva {
    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        link.name != b"REFUSED" && self.connected.load(Ordering::Relaxed)
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.reads.lock().unwrap().push(name(&link));
        None
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn open_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) -> LinkOpen {
        match link.name {
            b"REFUSED" => LinkOpen::NoLset,
            _ => LinkOpen::Lset,
        }
    }
    fn remove_link(&self, _: LinkHolder<'_>, link: LinkRef<'_>) {
        self.removed.lock().unwrap().push(name(&link));
    }
    fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
        PutAdmission::Connected
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        _: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        self.puts.lock().unwrap().push(name(&link));
        Ok(())
    }
}

const DB: &str = r#"
record(calcout,"CR"){field(CALC,"A") field(INPA,{calc:{expr:"A",args:[{pva:"REFUSED"}]}})}
record(calcout,"CS"){field(CALC,"A") field(INPA,{calc:{expr:"A+B",args:[{pva:"REFUSED"},{pva:"Y"}]}})}
record(ao,"AR"){field(OUT,{calc:{expr:"A",args:[1],out:{pva:"REFUSED"}}})}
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

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

fn alarm(db: &PvDatabase, rec: &str) -> (EpicsValue, EpicsValue, EpicsValue) {
    let field = |f: &str| db.get_pv(format!("{rec}.{f}")).unwrap();
    (field("STAT"), field("SEVR"), field("AMSG"))
}

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record(rec)
        .await
        .or_else(epics_base_rs::error::CaError::unless_process_status)
        .unwrap();
}

#[epics_macros_rs::epics_test]
async fn a_refused_child_leaves_its_calc_link_connected() {
    let (db, _pva) = build().await;
    assert_eq!(num(&db, "CR.INAV"), EXT_OK);
}

/// `checkLinks` (`calcoutRecord.c:744-760`) reads the link the record holds,
/// whose refused child is skipped once its sibling connects.
#[epics_macros_rs::epics_test]
async fn check_links_skips_a_refused_child() {
    let (db, pva) = build().await;
    pva.connected.store(true, Ordering::Relaxed);
    process(&db, "CS").await;
    assert_eq!(num(&db, "CS.INAV"), EXT_OK);
}

#[epics_macros_rs::epics_test]
async fn a_relink_removes_only_the_children_an_lset_holds() {
    let (db, pva) = build().await;
    db.put_pv_no_process("CS.INPA", EpicsValue::String("0".into()))
        .await
        .unwrap();
    assert_eq!(*pva.removed.lock().unwrap(), ["Y"]);
}

#[epics_macros_rs::epics_test]
async fn a_refused_child_reads_nothing_and_raises_nothing() {
    let (db, pva) = build().await;
    process(&db, "CR").await;
    assert!(!pva.reads.lock().unwrap().iter().any(|n| n == "REFUSED"));
    assert_eq!(num(&db, "CR.SEVR"), 0.0);
}

/// The calc link's put returns the child's `S_db_noLSET`, which the
/// record's `dbPutLink` alarms as any failed put (`lnkCalc.c:700-704`,
/// `dbLink.c:443-446`).
#[epics_macros_rs::epics_test]
async fn a_refused_out_child_takes_no_put() {
    let (db, pva) = build().await;
    process(&db, "AR").await;
    db.sync_external_link_puts().await;
    assert!(pva.puts.lock().unwrap().is_empty());
    assert_eq!(
        alarm(&db, "AR"),
        (
            EpicsValue::Short(14),
            EpicsValue::Short(3),
            EpicsValue::String("field OUT".into())
        )
    );
}
