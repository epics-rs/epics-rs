//! pvxs holds a pvalink channel's monitor until `initHookAfterIocBuilt`
//! (`ioc/pvalink_lset.cpp:131`, `ioc/pvalink.cpp:66-77`), so a CP update
//! processes no record while its IOC builds, and a link added after the
//! build opens at once. A database outside a build holds none.

#![cfg(all(feature = "client", tokio_backend))]

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::db_server::{DbServer, db_register_server, server_init};
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record};
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::pvalink::{PvaLinkResolver, install_pvalink_resolver, register_pva_link};
use epics_pva_rs::pvdata::{PvField, ScalarValue};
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

/// [`SOURCE`] served in this process, a test's own; `None` in the parent.
async fn serve_source() -> Option<tokio::task::JoinHandle<()>> {
    let [tcp] = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        let mut vars = own_process::pva_name_servers([tcp]);
        vars.push(("EPICS_PVAS_BROADCAST_PORT", "0".into()));
        vars
    })?;
    let source = PvaServer::builder()
        .port(tcp)
        .db_string(SOURCE, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let (tx, mut rx) = watch::channel(None);
    let run = tokio::spawn(async move {
        let _ = source.run_reporting(Some(tx)).await;
    });
    while rx.borrow_and_update().is_none() {
        rx.changed().await.expect("the source reports its ports");
    }
    Some(run)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cp_pva_link_processes_its_record_once_the_ioc_is_built() {
    let Some(run) = serve_source().await else {
        return;
    };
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

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_database_no_build_makes_monitors_its_pva_links() {
    let Some(run) = serve_source().await else {
        return;
    };
    let resolver = install_pvalink_resolver(&Arc::new(PvDatabase::new())).await;
    let link = resolver.open("BUILT:LATE").await.unwrap();
    let nine = PvField::Scalar(ScalarValue::Double(9.0));
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while link.try_read_cached_with_field("value").as_ref() != Some(&nine) {
        assert!(Instant::now() < deadline, "the link never received 9");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    run.abort();
    let _ = run.await;
}

/// A link set installed before the build is held by it as one the build
/// installs is.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_build_holds_the_links_of_a_link_set_installed_before_it() {
    let Some(run) = serve_source().await else {
        return;
    };
    let db = Arc::new(PvDatabase::new());
    let resolver = Arc::new(OnceLock::new());
    let _ = resolver.set(install_pvalink_resolver(&db).await);
    let connected = Arc::new(Mutex::new(None));
    IocBuilder::new()
        .with_database(db.clone())
        .register_link_type("pva", |_db| async { Vec::new() })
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
    assert_eq!(
        *connected.lock().unwrap(),
        Some(false),
        "a channel connected during pass 1"
    );
    until_reads(&db, "BUILT:H", 7.0).await;

    run.abort();
    let _ = run.await;
}

/// The build `failing` makes fail after its records are loaded: their links
/// are monitored from its end.
async fn a_failed_build_ends_the_hold(failing: impl FnOnce(IocBuilder) -> IocBuilder) {
    let Some(run) = serve_source().await else {
        return;
    };
    let db = Arc::new(PvDatabase::new());
    let (builder, _resolver) = register_pva_link(IocBuilder::new().with_database(db.clone()));
    let built = failing(builder)
        .db_string(DOWNSTREAM, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await;
    assert!(built.is_err(), "the build was to fail");
    until_reads(&db, "BUILT:H", 7.0).await;

    run.abort();
    let _ = run.await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_failed_as_init_ends_the_hold() {
    a_failed_build_ends_the_hold(|b| b.as_set_filename("/no/such/directory/nope.acf")).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_failed_server_init_ends_the_hold() {
    a_failed_build_ends_the_hold(|b| {
        assert!(db_register_server(DbServer {
            name: "probe",
            report: None,
            client: None,
            init: Some(server_init(|_args: ServerInitArgs| async {
                Err::<(), _>(CaError::InvalidValue("probe: port held".into()))
            })),
        }));
        b
    })
    .await;
}
