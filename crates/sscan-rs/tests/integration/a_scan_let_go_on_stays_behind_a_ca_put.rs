//! A put of 0 to `WAIT` of a waiting scan asks for its pass by C's
//! `scanOnce(psscan)` (`sscanRecord.c` `special`). A PVA put the scan's
//! forward chain makes stays behind the CA put of the chain that let it go on.

use std::collections::HashMap;
use std::sync::mpsc::channel;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{ioc_runtime_builder, sleep};
use epics_base_rs::server::database::{
    LinkDbfType, LinkForward, LinkMetadata, LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

const RECORDS: &str = r#"
record(sub, "HELD") { field(SNAM, "held") }
record(calc, "TRG") { field(CALC, "VAL+1") field(FLNK, "HOLD") }
record(ao, "HOLD") { field(VAL, "1") field(OUT, "S.WAIT NPP") }
record(calc, "DET") { field(CALC, "7") }
record(sscan, "S") {
  field(NPTS, "1") field(D01PV, "DET.VAL") field(T1PV, "TRG.PROC") field(FLNK, "PUTS")
}
record(ao, "FIRST") { field(OUT, "HELD.PROC CA") field(FLNK, "GOON") }
record(ao, "GOON") { field(OUT, "S.WAIT NPP") }
record(fanout, "PUTS") { field(LNK1, {pva:"T0"}) field(LNK2, "COUNT") }
record(calc, "COUNT") { field(CALC, "VAL+1") }
record(ao, "OTHER") { field(OUT, {pva:"T1"}) }
record(calc, "T0") { field(INPB, "HELD") }
record(calc, "T1") { field(INPB, "HELD") }
"#;

#[derive(Clone, Default)]
struct Pva(Arc<Mutex<Vec<String>>>);

impl Pva {
    fn reach(&self, target: &[u8]) {
        let target = String::from_utf8_lossy(target).into_owned();
        self.0.lock().unwrap().push(target);
    }
    fn targets(&self) -> Vec<String> {
        self.0.lock().unwrap().clone()
    }
}

#[epics_base_rs::async_trait]
impl LinkSet for Pva {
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
        self.reach(link.name);
        Ok(())
    }
    fn link_metadata(&self, _: LinkRef<'_>) -> Option<LinkMetadata> {
        Some(LinkMetadata {
            dbf_type: Some(LinkDbfType::Double),
            element_count: Some(1),
            ..Default::default()
        })
    }
    fn forward_handle(&self, link: LinkRef<'_>) -> Box<dyn LinkForward> {
        Box::new(Forward(self.clone(), link.name.to_vec()))
    }
}

struct Forward(Pva, Vec<u8>);

impl LinkForward for Forward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Connected
    }
    fn forward(&self) {
        self.0.reach(&self.1);
    }
}

fn number(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn until(what: &str, mut holds: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !holds() {
        assert!(Instant::now() < deadline, "{what}");
        sleep(Duration::from_millis(1)).await;
    }
}

#[test]
fn a_scan_a_client_lets_go_on_stays_behind_its_ca_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    ioc_runtime_builder().build().unwrap().block_on(async {
        let (go_on, told) = channel::<()>();
        let told = Mutex::new(told);
        let (begins, begun) = channel();
        let pva = Pva::default();
        let lset = Arc::new(pva.clone());
        let (name, factory) = sscan_rs::sscan_record_factory();
        let ioc = IocBuilder::new()
            .register_record_type(name, factory)
            .register_subroutine("held", move |_| {
                begins.send(()).unwrap();
                let _ = told.lock().unwrap().recv();
                Ok(0)
            })
            .register_link_type("pva", move |db| async move {
                db.register_link_set("pva", lset).await;
                Vec::new()
            })
            .db_string(RECORDS, &HashMap::new())
            .unwrap()
            .build_ioc()
            .await
            .unwrap();
        let db = Arc::clone(ioc.database());
        assert!(ioc.run().await);
        let put = async |pv: &str, field: &str, value: f64| {
            let answer = db.put_record_field_from_ca(pv, field, EpicsValue::Double(value));
            drop(answer.await.unwrap().into_handle());
        };
        until("the scan's PVs are found", || {
            number(&db, "S.D01NV") == 0.0 && number(&db, "S.T1NV") == 0.0
        })
        .await;
        put("S", "EXSC", 1.0).await;
        until("the scan waits", || number(&db, "S.WTNG") == 1.0).await;
        assert_eq!(pva.targets(), [""; 0]);
        put("FIRST", "PROC", 1.0).await;
        until("the CA put begins", || begun.try_recv().is_ok()).await;
        until("the scan is over", || number(&db, "COUNT") == 1.0).await;
        assert_eq!(number(&db, "S.CPT"), 1.0);
        put("OTHER", "PROC", 1.0).await;
        until("another chain's leaves", || {
            pva.targets().contains(&"T1".to_string())
        })
        .await;
        assert_eq!(pva.targets(), ["T1"]);
        go_on.send(()).unwrap();
        until("the one behind it leaves", || pva.targets().len() == 2).await;
    });
}
