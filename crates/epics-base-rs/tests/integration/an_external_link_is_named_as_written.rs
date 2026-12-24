//! A link to a PV that is not here asks for the name its text spells: C
//! hands `pv_link.pvname` to `dbCaAddLink` untouched (`dbLink.c:118-128`),
//! `.VAL` included, whatever the field, and the lset is addressed by that
//! name from then on. Here, `X` and `X.VAL` are one address.

use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use epics_base_rs::server::database::{CaLinkInit, LinkRef, LinkSet, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use parking_lot::Mutex;

/// Serves every name with 4, and keeps the names it was asked for.
#[derive(Default)]
struct Source {
    opened: Mutex<BTreeSet<String>>,
    read: Mutex<BTreeSet<String>>,
}

fn text(link: LinkRef<'_>) -> String {
    String::from_utf8(link.name.to_vec()).unwrap()
}

#[async_trait::async_trait]
impl LinkSet for Source {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.read.lock().insert(text(link));
        Some(EpicsValue::Double(4.0))
    }
    async fn connect_link(&self, link: LinkRef<'_>, _: Option<CaLinkInit>) {
        self.opened.lock().insert(text(link));
    }
}

async fn ioc(records: &str) -> (Arc<PvDatabase>, Arc<Source>) {
    let source = Arc::new(Source::default());
    let db = Arc::new(PvDatabase::new());
    db.register_link_set("ca", source.clone()).await;
    db.add_pv("SIMPLE", EpicsValue::Double(7.0)).await.unwrap();
    IocBuilder::new()
        .with_database(db.clone())
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    db.sync_external_link_puts().await;
    (db, source)
}

async fn value(db: &PvDatabase, rec: &str) -> EpicsValue {
    db.process_record_with_links(rec, &mut ProcStack::new())
        .await
        .unwrap();
    db.get_pv(rec).unwrap()
}

fn names(names: &[&str]) -> BTreeSet<String> {
    names.iter().map(|name| name.to_string()).collect()
}

#[epics_macros_rs::epics_test]
async fn an_external_link_opens_and_reads_the_name_written() {
    let (db, source) = ioc(r#"
record(ai, "BARE") { field(INP, "O:A") }
record(ai, "VAL") { field(INP, "O:B.VAL") }
record(ai, "MS") { field(INP, "O:C.VAL NPP MS") }
record(ai, "FIELD") { field(INP, "O:D.RBV") }
record(ai, "CA") { field(INP, "O:E.VAL CA") }
record(ao, "OUT") { field(OUT, "O:F.VAL PP") }
record(ai, "PUT") {}
"#)
    .await;
    assert_eq!(
        *source.opened.lock(),
        names(&["O:A", "O:B.VAL", "O:C.VAL", "O:D.RBV", "O:E.VAL", "O:F.VAL"])
    );
    let text = EpicsValue::String("O:G.VAL".into());
    db.put_pv_no_process("PUT.INP", text).await.unwrap();
    db.sync_external_link_puts().await;
    assert!(source.opened.lock().contains("O:G.VAL"));
    source.read.lock().clear();
    for rec in ["BARE", "VAL", "MS", "FIELD", "CA", "PUT"] {
        assert_eq!(value(&db, rec).await, EpicsValue::Double(4.0), "{rec}");
    }
    assert_eq!(
        *source.read.lock(),
        names(&["O:A", "O:B.VAL", "O:C.VAL", "O:D.RBV", "O:E.VAL", "O:G.VAL"])
    );
}

#[epics_macros_rs::epics_test]
async fn a_link_to_a_record_or_pv_here_is_local_with_and_without_val() {
    let (db, source) = ioc(r#"
record(ao, "SRC") { field(VAL, "3") }
record(ai, "R") { field(INP, "SRC") }
record(ai, "RV") { field(INP, "SRC.VAL") }
record(ai, "P") { field(INP, "SIMPLE") }
record(ai, "PV") { field(INP, "SIMPLE.VAL") }
"#)
    .await;
    for (rec, want) in [("R", 3.0), ("RV", 3.0), ("P", 7.0), ("PV", 7.0)] {
        assert_eq!(value(&db, rec).await, EpicsValue::Double(want), "{rec}");
    }
    assert!(source.opened.lock().is_empty());
}
