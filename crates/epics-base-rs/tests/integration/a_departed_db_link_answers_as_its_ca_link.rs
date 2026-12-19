//! A DB link whose target left is serviced by the CA link C's `dbInitLink`
//! makes of a target that is not here (`dbLink.c:118-130`): its lset answers
//! for it the way it answers for that CA link, and the record's links report
//! the channel its reads went through.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{LinkRef, LinkSerial, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ParsedLink;
use epics_base_rs::types::EpicsValue;

/// A network CA half whose every channel is down with pvalink's
/// `Disconn` failure, recording the latch of each cached read.
#[derive(Default)]
struct Down {
    reads: Mutex<Vec<LinkSerial>>,
}

#[async_trait::async_trait]
impl LinkSet for Down {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        false
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.reads.lock().unwrap().push(link.serial());
        None
    }
    fn get_failure_disconn(&self, _: LinkRef<'_>) -> bool {
        true
    }
}

const DB: &str = r#"
record(ai,"T"){}
record(ai,"R"){field(INP,"T")}
record(ai,"C"){field(INP,"ELSEWHERE CA")}
"#;

async fn departed() -> (Arc<PvDatabase>, Arc<Down>) {
    let db = Arc::new(PvDatabase::new());
    let lset = Arc::new(Down::default());
    db.register_link_set("ca", lset.clone()).await;
    let ioc = IocBuilder::new()
        .with_database(db.clone())
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    assert!(db.remove_record("T").await);
    (db, lset)
}

async fn process(db: &PvDatabase, rec: &str) {
    db.process_record(rec)
        .await
        .or_else(epics_base_rs::error::CaError::unless_process_status)
        .unwrap();
}

fn alarm(db: &PvDatabase, rec: &str) -> (EpicsValue, EpicsValue, EpicsValue) {
    let field = |f: &str| db.get_pv(format!("{rec}.{f}")).unwrap();
    (field("STAT"), field("SEVR"), field("AMSG"))
}

#[epics_macros_rs::epics_test]
async fn a_departed_db_link_fails_its_read_as_its_ca_link() {
    let (db, _lset) = departed().await;
    process(&db, "R").await;
    process(&db, "C").await;
    assert_eq!(alarm(&db, "R"), alarm(&db, "C"));
}

#[epics_macros_rs::epics_test]
async fn record_link_fields_reports_the_channel_a_departed_db_link_read() {
    let (db, lset) = departed().await;
    lset.reads.lock().unwrap().clear();
    process(&db, "R").await;
    let read = *lset
        .reads
        .lock()
        .unwrap()
        .first()
        .expect("R read its CA link");
    let inp = db
        .record_link_fields("R")
        .into_iter()
        .find_map(|(field, _, link)| (field == "INP").then_some(link));
    let Some(ParsedLink::Ca(ca)) = inp else {
        panic!("R.INP is reported as {inp:?}");
    };
    assert_eq!(ca.open.serial(), read);
}
