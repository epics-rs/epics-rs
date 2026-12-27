//! A put through a PVA link to a QSRV group of its IOC leaves behind the CA
//! put its processing chain made before it, which a member may read; one to
//! another IOC does not wait for that.
#![cfg(all(feature = "qsrv-core", tokio_backend))]

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::sleep;
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{LinkPutOp, LinkRef, LinkSet};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::BridgeProvider;
use fact_budget::FACT_BUDGET;

/// The names its puts went to, in their order.
#[derive(Clone, Default)]
struct Reached(Arc<Mutex<Vec<String>>>);

impl Reached {
    async fn is(&self, names: &[&str]) {
        until(async || self.0.lock().unwrap().len() >= names.len()).await;
        assert_eq!(*self.0.lock().unwrap(), names);
    }
}

async fn until(met: impl AsyncFn() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !met().await {
        assert!(Instant::now() < deadline, "never met");
        sleep(Duration::from_millis(1)).await;
    }
}

#[async_trait::async_trait]
impl LinkSet for Reached {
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
        let name = String::from_utf8_lossy(link.name).into_owned();
        self.0.lock().unwrap().push(name);
        Ok(())
    }
}

const DB: &str = r#"
record(ao, "SET") { }
record(ao, "FIRST") { field(OUT, "SET CA") }
record(ao, "GRP:PUT") { field(OUT, {pva:"GRP"}) field(FLNK, "AWAY:PUT") }
record(ao, "AWAY:PUT") { field(OUT, {pva:"AWAY"}) }"#;

/// The puts run on other threads than the one that holds the lock set.
#[test]
fn a_pva_put_to_a_group_waits_for_its_chains_ca_put() {
    let runtime = epics_base_rs::runtime::task::ioc_runtime_builder().build();
    runtime.expect("the runtime").block_on(chain());
}

async fn chain() {
    let reached = Reached::default();
    let pva = Arc::new(reached.clone());
    let (db, _) = IocBuilder::new()
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", pva).await;
            Vec::new()
        })
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.process_cp_links_on_connect().await;
    let provider = BridgeProvider::new(db.clone());
    let group = r#"{"GRP": {"set": {"+channel": "SET.VAL"}}}"#;
    provider.load_group_config(group).unwrap();

    until(async || db.process_record("FIRST").await.is_ok()).await;
    let on = EpicsValue::String("GRP:PUT".into());
    let put = db.put_record_field_from_ca_no_notify("FIRST", "FLNK", on);
    put.await.unwrap();

    let set = db.lock_record("SET");
    db.process_record("FIRST").await.unwrap();
    reached.is(&["AWAY"]).await;
    drop(set);
    reached.is(&["AWAY", "GRP"]).await;
}
