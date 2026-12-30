//! `NPTS` changed while the arrays of a scan are on their way over CA: what
//! came of them is recorded, 0 beyond it.

use std::collections::HashMap;
use std::future::pending;
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{Reactor, sleep, test_block_on};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::db_loader::register_record_type;
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use named_port::HeldPort;

const PLANT: &str = r#"
record(ao, "R:M") { }
record(ao, "R:A") { }
record(waveform, "R:D") { field(NELM, "8") field(FTVL, "DOUBLE") }
record(waveform, "R:R") { field(NELM, "8") field(FTVL, "DOUBLE") }
"#;

fn number(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn reached(db: &PvDatabase, pv: &str, value: f64) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while number(db, pv) != value {
        let now = number(db, pv);
        assert!(Instant::now() < deadline, "{pv} is {now}, not {value}");
        sleep(Duration::from_millis(2)).await;
    }
}

/// The other IOC, on a thread of its own: a locked record holds up its server.
fn plant(port: u16) -> Arc<PvDatabase> {
    let (served, plant) = mpsc::channel();
    thread::spawn(move || {
        test_block_on(async {
            let (db, _) = IocBuilder::new()
                .db_string(PLANT, &HashMap::new())
                .unwrap()
                .build()
                .await
                .unwrap();
            for array in ["R:D", "R:R"] {
                let whole = [8.0, 7.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0];
                let whole = EpicsValue::DoubleArray(whole.to_vec().into());
                db.put_pv(array, whole).await.unwrap();
            }
            let ports = ServerInitArgs {
                port,
                tcp_port: None,
            };
            let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
            let serving = RsrvServing::start(db.clone(), sockets, None, None).await;
            let _serving = serving.expect("the other IOC's CA server");
            served.send(db).unwrap();
            pending::<()>().await;
        });
    });
    plant.recv().unwrap()
}

/// Records nobody can read or put until this drops.
struct Locked(Option<mpsc::Sender<()>>, Option<thread::JoinHandle<()>>);

fn lock(db: &Arc<PvDatabase>, records: &'static [&'static str]) -> Locked {
    let (held, is_held) = mpsc::channel();
    let (unlock, unlocked) = mpsc::channel::<()>();
    let db = db.clone();
    let owner = thread::spawn(move || {
        let _locked = db.lock_records(records);
        held.send(()).unwrap();
        let _ = unlocked.recv();
    });
    is_held.recv().unwrap();
    Locked(Some(unlock), Some(owner))
}

impl Drop for Locked {
    fn drop(&mut self) {
        drop(self.0.take());
        self.1.take().unwrap().join().unwrap();
    }
}

async fn put(db: &PvDatabase, field: &str, value: EpicsValue) {
    db.put_record_field_from_ca_no_notify("S", field, value)
        .await
        .unwrap();
}

fn read(db: &PvDatabase, field: &str) -> [f64; 6] {
    match db.get_pv(format!("S.{field}")).unwrap() {
        EpicsValue::FloatArray(v) => std::array::from_fn(|i| f64::from(v[i])),
        EpicsValue::DoubleArray(v) => std::array::from_fn(|i| v[i]),
        other => panic!("{other:?}"),
    }
}

async fn ioc(mode: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(
            &format!(
                r#"record(sscan, "S") {{
  field(NPTS, "3") {mode} field(P1PV, "R:M") field(P1SP, "1") field(P1EP, "3")
  field(A1PV, "R:A") field(R1PV, "R:R") field(D01PV, "R:D")
}}"#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
    for status in ["P1NV", "R1NV", "D01NV", "A1NV"] {
        reached(&db, &format!("S.{status}"), 0.0).await;
    }
    db
}

#[epics_base_rs::epics_test]
async fn what_came_is_recorded() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], |[port]| {
        own_process::ca_search([port])
    });
    let Some([port]) = held else { return };
    let (sscan, factory) = sscan_rs::sscan_record_factory();
    register_record_type(sscan, factory);
    let plant = plant(port);

    for (mode, npts, cpt, expected) in [
        (
            r#"field(P1SM, "LINEAR")"#,
            5,
            3.0,
            [8.0, 7.0, 6.0, 6.0, 6.0, 6.0],
        ),
        (
            r#"field(P1SM, "LINEAR")"#,
            2,
            3.0,
            [8.0, 7.0, 8.0, 8.0, 8.0, 8.0],
        ),
        (
            r#"field(ACQT, "1D ARRAY")"#,
            5,
            5.0,
            [8.0, 7.0, 6.0, 0.0, 0.0, 0.0],
        ),
        (
            r#"field(ACQT, "1D ARRAY")"#,
            2,
            2.0,
            [8.0, 7.0, 7.0, 7.0, 7.0, 7.0],
        ),
    ] {
        println!("{mode} {npts}");
        let db = ioc(mode).await;
        let trigger = lock(&plant, &["R:A"]);
        put(&db, "EXSC", EpicsValue::Short(1)).await;
        reached(&db, "S.DSTATE", 2.0).await;
        let arrays = lock(&plant, &["R:D", "R:R"]);
        drop(trigger);
        reached(&db, "S.DSTATE", 3.0).await;
        put(&db, "NPTS", EpicsValue::Long(npts)).await;
        assert_eq!(number(&db, "S.DSTATE"), 3.0);
        drop(arrays);
        reached(&db, "S.BUSY", 0.0).await;
        assert_eq!(number(&db, "S.CPT"), cpt);
        for field in ["D01DA", "P1RA"] {
            assert_eq!(read(&db, field), expected, "{field}");
        }
    }
}
