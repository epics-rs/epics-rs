//! swait opens INAN..INLN with `recDynLinkAddInput` (`swaitRecord.c:358`), a
//! CA channel, so a name another IOC serves is searched for and connects:
//! INAV reads PV OK and the input carries the server's value.
//!
//! oracleSwaitIoc (calc R3-7-5), RM:X (11) and RM:Y served by a second
//! softIoc, RM:W read as `VAL INAV OUTV SEVR STAT`, then processed with
//! `caput -c`:
//!
//! ```text
//! pre   0 PV OK PV OK INVALID UDF
//! post  11 NO_ALARM NO_ALARM    RM:Y 11
//! ```

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::swait::SwaitRecord;
use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use epics_ca_rs::server::CaServer;

const PV_OK: f64 = 0.0;

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn settle(db: &PvDatabase, done: impl Fn(&PvDatabase) -> bool) {
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done(db) && tokio::time::Instant::now() < deadline {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

/// In a process of its own: `build_ioc` is the process's one `iocBuild`.
#[tokio::test(flavor = "multi_thread")]
async fn a_name_another_ioc_serves_is_an_input() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .pv("RM:X", EpicsValue::Double(11.0))
        .pv("RM:Y", EpicsValue::Double(0.0))
        .build()
        .await
        .expect("CA server");
    let _server = tokio::spawn(async move { server.run().await });
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let ioc = IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        .db_string(
            r#"record(swait, "RM:W") { field(INAN, "RM:X") field(OUTN, "RM:Y") field(CALC, "A") field(OOPT, "Every Time") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    settle(&db, |db| {
        num(db, "RM:W.INAV") == PV_OK && num(db, "RM:W.OUTV") == PV_OK
    })
    .await;
    assert_eq!(
        (
            num(&db, "RM:W.INAV"),
            num(&db, "RM:W.OUTV"),
            num(&db, "RM:W.SEVR")
        ),
        (PV_OK, PV_OK, 3.0),
        "INAV, OUTV, SEVR before RM:W processes"
    );
    // RM:X's value lands on the link's first monitor, after INAV reads PV OK.
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while num(&db, "RM:W.VAL") != 11.0 && tokio::time::Instant::now() < deadline {
        db.put_record_field_from_ca_no_notify("RM:W", "PROC", EpicsValue::String("1".into()))
            .await
            .unwrap();
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let y = db.ca_client().create_channel("RM:Y").await.expect("RM:Y");
    let mut y_val = f64::NAN;
    let deadline = epics_libcom_rs::runtime::task::deadline_from_now(fact_budget::FACT_BUDGET);
    while y_val != 11.0 && tokio::time::Instant::now() < deadline {
        if let Ok(got) = y.get(DBR_DOUBLE, 1).await {
            y_val = got.value.to_f64().unwrap();
        }
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(
        (
            num(&db, "RM:W.VAL"),
            num(&db, "RM:W.SEVR"),
            num(&db, "RM:W.STAT"),
            y_val
        ),
        (11.0, 0.0, 0.0, 11.0),
        "RM:W VAL SEVR STAT and RM:Y after RM:W processed"
    );
}

/// The start of the swait's output counts from its search, which waits for a
/// client the program installs after `iocRun`: the input's first value is put
/// nowhere, its next one is.
#[tokio::test(flavor = "multi_thread")]
async fn a_late_client_s_first_value_is_not_put() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let none = HashMap::new();
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(ao, "RL:X") { field(VAL, "11") field(PINI, "YES") }
               record(ao, "RL:Y") { field(FLNK, "RL:PUTS") }
               record(calc, "RL:PUTS") { field(INPA, "RL:PUTS") field(INPB, "RL:Y") field(CALC, "A+1") }"#,
            &none,
        )
        .unwrap()
        .build()
        .await
        .expect("CA server");
    let remote = Arc::clone(server.database());
    let _server = tokio::spawn(async move { server.run().await });
    let ioc = IocBuilder::new()
        .register_record_type("swait", || Box::new(SwaitRecord::default()))
        .db_string(
            r#"record(swait, "RL:W") { field(SCAN, "I/O Intr") field(INAN, "RL:X") field(OUTN, "RL:Y") field(CALC, "A") field(OOPT, "Every Time") }"#,
            &none,
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    // not-a-wait: the client comes later than a start's put is withheld for.
    tokio::time::sleep(Duration::from_millis(700)).await;
    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let _resolver = install_calink_resolver(&db, reactor).await;
    settle(&db, |db| num(db, "RL:W.VAL") == 11.0).await;
    assert_eq!(num(&db, "RL:W.VAL"), 11.0, "RL:W after RL:X's first value");
    remote
        .put_record_field_from_ca_no_notify("RL:X", "VAL", EpicsValue::Double(12.0))
        .await
        .unwrap();
    settle(&remote, |db| num(db, "RL:PUTS.B") == 12.0).await;
    assert_eq!(
        (num(&remote, "RL:PUTS.B"), num(&remote, "RL:PUTS")),
        (12.0, 1.0),
        "RL:Y and the puts it took"
    );
}
