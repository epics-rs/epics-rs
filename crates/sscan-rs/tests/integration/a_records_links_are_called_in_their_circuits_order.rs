//! A record's dynamic links are called in the order their circuit delivered
//! what they are called with, a put's completion behind the values its
//! processing posted: libca runs both on the circuit's thread as it reads.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, sleep};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::ECA_NORMAL;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::Server;

struct Ioc {
    server: Arc<Server>,
    db: Arc<PvDatabase>,
}

impl Ioc {
    async fn new(server: Arc<Server>, records: &str) -> Self {
        let reactor = Reactor::current().expect("test runtime");
        let (sscan, make_sscan) = sscan_rs::sscan_record_factory();
        let (db, _) = IocBuilder::new()
            .register_record_type("swait", || Box::new(SwaitRecord::default()))
            .register_record_type(sscan, make_sscan)
            .register_link_type("ca", move |db| async move {
                install_calink_resolver(&db, reactor).await;
                Vec::new()
            })
            .db_string(records, &HashMap::new())
            .expect("the records")
            .build()
            .await
            .expect("an IOC");
        Self { server, db }
    }

    async fn put(&self, record: &str, field: &str) {
        let one = EpicsValue::Short(1);
        let put = self
            .db
            .put_record_field_from_ca_no_notify(record, field, one);
        put.await.expect("a put");
    }

    fn get(&self, field: &str) -> f64 {
        let value = self.db.get_pv(field).expect("a field");
        value.to_f64().expect("a number")
    }

    /// Answers the put to `P`, in one segment behind values of `name` up to
    /// `last`: many, so that a completion not behind them comes among them.
    async fn put_posts(&self, name: &str, last: f64) {
        let mut circuit = self.server.written("P").await;
        let put = circuit.written("P", ECA_NORMAL);
        let values = (0..200).rev().map(|ahead| last + f64::from(ahead));
        let values = values.map(|value| circuit.event(name, value));
        circuit.segment(values.chain([put]));
    }

    async fn until(&self, field: &str, is: impl Fn(f64) -> bool) {
        let deadline = deadline_from_now(FACT_BUDGET);
        while !is(self.get(field)) {
            assert!(Instant::now() < deadline, "{field}={}", self.get(field));
            sleep(Duration::from_millis(1)).await;
        }
    }
}

/// Runs `body` with an IOC of `records`, in a process of its own.
fn with_ioc(records: &str, body: impl AsyncFnOnce(&Ioc)) {
    let Some(server) = Server::start(None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(async { body(&Ioc::new(server, records).await).await });
}

/// The record behind a wait record's output reads what the put's processing
/// posted.
#[test]
fn a_wait_records_output_is_done_behind_the_values_it_posted() {
    const RECORDS: &str = r#"
        record(swait, "SW") {
          field(CALC, "1") field(OUTN, "P") field(OOPT, "Every Time") field(FLNK, "BEHIND")
        }
        record(swait, "BEHIND") { field(CALC, "A") field(INAN, "A") field(FLNK, "RUNS") }
        record(calc, "RUNS") { field(CALC, "VAL+1") }
    "#;
    const PV_OK: f64 = 0.0;
    with_ioc(RECORDS, async |ioc| {
        ioc.until("SW.OUTV", |v| v == PV_OK).await;
        ioc.until("BEHIND.INAV", |v| v == PV_OK).await;
        drop(ioc.server.monitored("A").await);
        ioc.put("SW", "PROC").await;
        ioc.put_posts("A", 5.0).await;
        ioc.until("RUNS", |runs| runs == 1.0).await;
        assert_eq!(ioc.get("BEHIND"), 5.0);
    });
}

/// A scan whose last positioner put is done holds the position it posted.
#[test]
fn a_scans_positioner_is_done_behind_the_position_it_posted() {
    const RECORDS: &str = r#"
        record(sscan, "S") {
          field(MPTS, "10") field(NPTS, "2") field(P1PV, "P") field(P1SP, "1") field(P1EP, "3")
          field(FLNK, "ENDS")
        }
        record(calc, "ENDS") { field(CALC, "A") field(INPA, "S.P1CV") }
    "#;
    with_ioc(RECORDS, async |ioc| {
        ioc.put("S", "EXSC").await;
        {
            let mut circuit = ioc.server.read("P").await;
            let read = circuit.read("P", 0.0);
            circuit.segment([read]);
        }
        ioc.put_posts("P", 1.0).await;
        ioc.put_posts("P", 3.0).await;
        ioc.until("ENDS", |ends| ends != 0.0).await;
        assert_eq!(ioc.get("ENDS"), 3.0);
    });
}
