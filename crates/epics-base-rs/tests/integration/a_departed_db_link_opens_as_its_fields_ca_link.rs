//! A DB link whose target left is serviced by the CA link `dbInitLink` would
//! have made of it in its field (`dbLink.c:118-138`): an input link's
//! channel is opened with `pvlOptInpNative` (`:125-126`), so dbcar shows it
//! `[IN  ]`, and an output link's is not.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::{LinkPutOp, LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// A connected network CA half recording, per channel, whether each call
/// was handed an input link.
#[derive(Default)]
struct Inputs {
    seen: Mutex<Vec<(String, bool)>>,
}

impl Inputs {
    fn note(&self, link: &LinkRef<'_>) {
        self.seen.lock().unwrap().push((
            String::from_utf8_lossy(link.name).into_owned(),
            link.is_input(),
        ));
    }

    fn for_channel(&self, name: &str) -> Vec<bool> {
        let seen = self.seen.lock().unwrap();
        seen.iter()
            .filter(|(n, _)| n == name)
            .map(|(_, input)| *input)
            .collect()
    }
}

#[async_trait::async_trait]
impl LinkSet for Inputs {
    fn is_connected(&self, link: LinkRef<'_>) -> bool {
        self.note(&link);
        true
    }
    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.note(&link);
        Some(EpicsValue::Double(1.0))
    }
    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.note(&link);
        Some(EpicsValue::Double(1.0))
    }
    async fn put_value(
        &self,
        link: LinkRef<'_>,
        _: EpicsValue,
        _: LinkPutOp,
    ) -> Result<(), String> {
        self.note(&link);
        Ok(())
    }
}

const DB: &str = r#"
record(ai,"TI"){}
record(ai,"TO"){}
record(ai,"R"){field(INP,"TI")}
record(dfanout,"O"){field(OUTA,"TO")}
"#;

async fn departed() -> (Arc<PvDatabase>, Arc<Inputs>) {
    let db = Arc::new(PvDatabase::new());
    let lset = Arc::new(Inputs::default());
    db.register_link_set("ca", lset.clone()).await;
    let ioc = IocBuilder::new()
        .with_database(db.clone())
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    assert!(ioc.run().await);
    assert!(db.remove_record("TI").await);
    assert!(db.remove_record("TO").await);
    for rec in ["R", "O"] {
        db.process_record(rec)
            .await
            .or_else(epics_base_rs::error::CaError::unless_process_status)
            .unwrap();
    }
    db.sync_external_link_puts().await;
    (db, lset)
}

#[epics_macros_rs::epics_test]
async fn a_departed_input_db_link_is_an_input_ca_link() {
    let (_db, lset) = departed().await;
    let seen = lset.for_channel("TI");
    assert!(
        !seen.is_empty() && seen.iter().all(|&input| input),
        "{seen:?}"
    );
}

#[epics_macros_rs::epics_test]
async fn a_departed_output_db_link_is_not_an_input_ca_link() {
    let (_db, lset) = departed().await;
    let seen = lset.for_channel("TO");
    assert!(
        !seen.is_empty() && seen.iter().all(|&input| !input),
        "{seen:?}"
    );
}
