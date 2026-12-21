//! pvxs holds a pvalink channel's monitor until `initHookAfterIocBuilt`
//! (`ioc/pvalink_lset.cpp:131`, `ioc/pvalink.cpp:66-77`), so a CP update
//! processes no record while its IOC builds, and a link added after the
//! build opens at once.

#![cfg(all(feature = "client", tokio_backend))]

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::pvalink::{PvaLinkResolver, register_pva_link};
use epics_pva_rs::server::PvaServer;
use fact_budget::FACT_BUDGET;
use tokio::sync::watch;

const SOURCE: &str = r#"
record(ai, "BUILT:SRC") { field(VAL, "7") }
record(ai, "BUILT:LATE") { field(VAL, "9") }
"#;

const DOWNSTREAM: &str = r#"
record(longin, "BUILT:H") { field(INP, {pva:{pv:"BUILT:SRC", proc:"CP"}}) }
record(longin, "BUILT:H2") {}
"#;

/// How long [`HoldsPass1`] keeps the build in its pass 1.
const HOLD: Duration = Duration::from_secs(2);

fn read(db: &PvDatabase, name: &str) -> Option<f64> {
    db.get_pv(name).ok().and_then(|v| v.to_f64())
}

/// Keeps its `init_record(1)`, which runs ahead of `BUILT:H`'s, until a
/// pvalink channel has connected or [`HOLD`] has passed, and notes whether
/// one had.
struct HoldsPass1 {
    resolver: Arc<OnceLock<PvaLinkResolver>>,
    connected: Arc<Mutex<Option<bool>>>,
}

impl HoldsPass1 {
    fn connected(&self) -> bool {
        self.resolver
            .get()
            .is_some_and(|r| r.channel_diagnostics().iter().any(|c| c.connected))
    }
}

impl Record for HoldsPass1 {
    fn record_type(&self) -> &'static str {
        "hold_pass1"
    }
    fn init_record(&mut self, pass: u8) -> CaResult<()> {
        if pass == 1 {
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(HOLD);
            while !self.connected() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(10));
            }
            *self.connected.lock().unwrap() = Some(self.connected());
        }
        Ok(())
    }
    fn process(&mut self) -> CaResult<ProcessOutcome> {
        Ok(ProcessOutcome::complete())
    }
    fn get_field(&self, _name: &str) -> Option<EpicsValue> {
        None
    }
    fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
        Ok(())
    }
    fn declared_fields(&self) -> &'static [FieldDesc] {
        &[]
    }
}

async fn until_reads(db: &PvDatabase, name: &str, want: f64) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while read(db, name) != Some(want) {
        assert!(Instant::now() < deadline, "{name} never read {want}");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cp_pva_link_processes_its_record_once_the_ioc_is_built() {
    let Some([tcp]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        let mut vars = own_process::pva_name_servers([tcp]);
        vars.push(("EPICS_PVAS_BROADCAST_PORT", "0".into()));
        vars
    }) else {
        return;
    };
    let source = PvaServer::builder()
        .port(tcp)
        .db_string(SOURCE, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let (tx, mut rx) = watch::channel(None);
    let run = tokio::spawn(async move { source.run_reporting(Some(tx)).await });
    while rx.borrow_and_update().is_none() {
        rx.changed().await.expect("the source reports its ports");
    }

    let connected = Arc::new(Mutex::new(None));
    let (builder, resolver) = register_pva_link(IocBuilder::new());
    let (db, _) = builder
        .record(
            "BUILT:HOLD",
            HoldsPass1 {
                resolver,
                connected: connected.clone(),
            },
        )
        .db_string(DOWNSTREAM, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let at_built = read(&db, "BUILT:H");
    assert_eq!(
        at_built,
        Some(0.0),
        "BUILT:H was processed while its IOC was building"
    );
    assert_eq!(
        *connected.lock().unwrap(),
        Some(false),
        "a channel connected during pass 1"
    );
    until_reads(&db, "BUILT:H", 7.0).await;

    db.put_record_field_from_ca(
        "BUILT:H2",
        "INP",
        EpicsValue::String(r#"{pva:{pv:"BUILT:LATE", proc:"CP"}}"#.into()),
    )
    .await
    .unwrap();
    until_reads(&db, "BUILT:H2", 9.0).await;

    run.abort();
    let _ = run.await;
}
