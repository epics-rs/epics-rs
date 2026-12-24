//! A swait and a sscan of a database that is built and served without an
//! `iocRun` reach their links, to records of the same database and over CA,
//! whichever builder made it and whenever the program installs its CA client.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::db_loader::register_record_type;
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
#[cfg(tokio_backend)]
use epics_ca_rs::server::CaServer;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
#[cfg(tokio_backend)]
use epics_pva_rs::server::PvaServer;
use named_port::HeldPort;

/// What the links of `W` and `S` name, here and behind `R:` on another IOC.
const PLANT: &str = r#"
record(ao, "$(R=)IN") { field(VAL, "4") }
record(ao, "$(R=)T") { }
record(ao, "$(R=)M") { }
record(calc, "$(R=)D") { field(INPA, "$(R=)M NPP") field(CALC, "A*10") }
"#;

const LINKED: &str = r#"
record(swait, "W") { field(CALC, "A+1") field(INAN, "IN") field(OUTN, "T") }
record(sscan, "S") {
    field(MPTS, "10") field(NPTS, "3") field(P1PV, "M") field(P1SP, "1") field(P1EP, "3")
    field(D01PV, "D") field(T1PV, "D.PROC")
}
"#;

/// [`LINKED`] with links to the other IOC.
const LINKED_OVER_CA: &str = r#"
record(swait, "W2") { field(CALC, "A+1") field(INAN, "R:IN") field(OUTN, "R:T") }
record(sscan, "S2") {
    field(MPTS, "10") field(NPTS, "3") field(P1PV, "R:M") field(P1SP, "1") field(P1EP, "3")
    field(D01PV, "R:D") field(T1PV, "R:D.PROC")
}
"#;

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn wait_for(db: &PvDatabase, pv: &str, value: f64) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(db, pv) != value {
        assert!(
            Instant::now() < deadline,
            "{pv} is {}, not {value}",
            num(db, pv)
        );
        sleep(Duration::from_millis(5)).await;
    }
}

async fn put(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify(record, field, value)
        .await
        .unwrap();
}

/// `wait` puts IN+1 into T, and `scan` fills its detector's array from a
/// positioner it steps from 1 to 3, both records of `plant`.
async fn links_work(db: &PvDatabase, [wait, scan]: [&str; 2], plant: &PvDatabase, prefix: &str) {
    for status in ["INAV", "OUTV"] {
        wait_for(db, &format!("{wait}.{status}"), 0.0).await;
    }
    // A pass ahead of the input's first value has none to put.
    let target = format!("{prefix}T");
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(plant, &target) != 5.0 {
        assert!(
            Instant::now() < deadline,
            "{target} is {}",
            num(plant, &target)
        );
        put(db, wait, "PROC", EpicsValue::Double(1.0)).await;
        sleep(Duration::from_millis(5)).await;
    }

    for status in ["P1NV", "D01NV", "T1NV"] {
        wait_for(db, &format!("{scan}.{status}"), 0.0).await;
    }
    put(db, scan, "EXSC", EpicsValue::Short(1)).await;
    wait_for(db, &format!("{scan}.DATA"), 1.0).await;
    let EpicsValue::FloatArray(read) = db.get_pv(format!("{scan}.D01DA")).unwrap() else {
        panic!("D01DA is no FLOAT array");
    };
    assert_eq!(read[..3], [10.0, 20.0, 30.0]);
}

/// The other IOC, serving [`PLANT`] behind `R:` on `port`.
async fn remote(port: u16) -> (Arc<PvDatabase>, RsrvServing) {
    let macros = HashMap::from([("R".to_string(), "R:".to_string())]);
    let (db, _) = IocBuilder::new()
        .db_string(PLANT, &macros)
        .unwrap()
        .build()
        .await
        .unwrap();
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    let serving = RsrvServing::start(db.clone(), sockets, None, None).await;
    (db, serving.expect("the other IOC's CA server"))
}

async fn install_client(db: &Arc<PvDatabase>) {
    install_calink_resolver(db, Reactor::current().expect("test runtime")).await;
}

/// The `.db` text of an IOC with links of both kinds.
fn db_text() -> String {
    format!("{PLANT}{LINKED}{LINKED_OVER_CA}")
}

/// Every link of `db`, built from [`db_text`] without a CA client: those to
/// its own records, those over CA from the moment the program installs its
/// client, and those of records added since.
async fn every_link_works(db: &Arc<PvDatabase>, remote_port: u16) {
    links_work(db, ["W", "S"], db, "").await;
    // swait's `Ext PV NC` is 1, sscan's `PV NC` 6.
    for (status, unconnected) in [
        ("W2.INAV", 1.0),
        ("W2.OUTV", 1.0),
        ("S2.P1NV", 6.0),
        ("S2.D01NV", 6.0),
        ("S2.T1NV", 6.0),
    ] {
        assert_eq!(num(db, status), unconnected, "{status} without a client");
    }

    let (plant, _serving) = remote(remote_port).await;
    install_client(db).await;
    links_work(db, ["W2", "S2"], &plant, "R:").await;

    put(&plant, "R:T", "VAL", EpicsValue::Double(0.0)).await;
    let (_, sscan) = sscan_rs::sscan_record_factory();
    db.add_record("W3", Box::new(SwaitRecord::default()))
        .await
        .unwrap();
    db.add_record("S3", sscan()).await.unwrap();
    for (record, field, text) in [
        ("W3", "CALC", "A+1"),
        ("W3", "INAN", "R:IN"),
        ("W3", "OUTN", "R:T"),
        ("S3", "P1PV", "R:M"),
        ("S3", "D01PV", "R:D"),
        ("S3", "T1PV", "R:D.PROC"),
    ] {
        put(db, record, field, EpicsValue::String(text.into())).await;
    }
    for (field, value) in [("NPTS", 3.0), ("P1SP", 1.0), ("P1EP", 3.0)] {
        put(db, "S3", field, EpicsValue::Double(value)).await;
    }
    links_work(db, ["W3", "S3"], &plant, "R:").await;
}

/// The ports of the other IOC and of this one, in a process of its own that
/// knows the two record types.
fn ports() -> Option<[u16; 2]> {
    let ports =
        named_port::rerun_holding_ports([HeldPort::tcp_and_udp, HeldPort::tcp_and_udp], |ports| {
            let mut vars = own_process::ca_search([ports[0]]);
            vars.push(("EPICS_PVAS_BROADCAST_PORT", ports[1].to_string()));
            vars
        })?;
    let (sscan, factory) = sscan_rs::sscan_record_factory();
    register_record_type(sscan, factory);
    register_record_type("swait", Box::new(|| Box::new(SwaitRecord::default())));
    Some(ports)
}

#[epics_base_rs::epics_test]
async fn of_the_ioc_builder() {
    let Some([remote, _]) = ports() else { return };
    let (db, _) = IocBuilder::new()
        .db_string(&db_text(), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    every_link_works(&db, remote).await;
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn of_the_ca_server_builder() {
    let Some([remote, port]) = ports() else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .db_string(&db_text(), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let db = server.database().clone();
    tokio::spawn(async move { server.run().await });
    every_link_works(&db, remote).await;
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn of_the_pva_server_builder() {
    let Some([remote, port]) = ports() else {
        return;
    };
    let server = PvaServer::builder()
        .port(port)
        .db_string(&db_text(), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let db = server.database().clone();
    tokio::spawn(async move { server.run().await });
    every_link_works(&db, remote).await;
}

/// The client is there when the build makes the searches.
#[epics_base_rs::epics_test]
async fn over_a_client_installed_in_the_build() {
    let Some([port, _]) = ports() else { return };
    let (plant, _serving) = remote(port).await;
    let (db, _) = IocBuilder::new()
        .register_link_type("ca", |db| async move {
            install_client(&db).await;
            Vec::new()
        })
        .db_string(LINKED_OVER_CA, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    links_work(&db, ["W2", "S2"], &plant, "R:").await;
}
