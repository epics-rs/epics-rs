//! A string record's pvalink to an enum stores the choice, any other record's
//! its index: pvxs `pvaGetValue` on an `enum_t`
//! (`ioc/pvalink_lset.cpp:331-363`).

#![cfg(all(feature = "client", tokio_backend))]

use std::collections::HashMap;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::pvalink::register_pva_link;
use epics_pva_rs::server::PvaServer;
use fact_budget::FACT_BUDGET;
use tokio::sync::watch;

const SOURCE: &str = r#"
record(mbbi, "CHOICE:SRC") {
    field(ZRST, "Off") field(ONST, "On") field(TWST, "Reset") field(VAL, "2")
}
"#;

const DOWNSTREAM: &str = r#"
record(stringin, "CHOICE:S") { field(INP, {pva:{pv:"CHOICE:SRC", proc:"CP"}}) }
record(longin, "CHOICE:N") { field(INP, {pva:{pv:"CHOICE:SRC", proc:"CP"}}) }
"#;

/// `name`'s value once it is no longer `unread`.
async fn first_read(db: &PvDatabase, name: &str, unread: EpicsValue) -> EpicsValue {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        let value = db.get_pv(name).unwrap();
        if value != unread {
            return value;
        }
        assert!(Instant::now() < deadline, "{name} never read its link");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_string_record_reads_the_choice_of_a_pva_enum() {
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

    let (builder, _resolver) = register_pva_link(IocBuilder::new());
    let (db, _) = builder
        .db_string(DOWNSTREAM, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    assert_eq!(
        first_read(&db, "CHOICE:S", EpicsValue::String("".into())).await,
        EpicsValue::String("Reset".into())
    );
    assert_eq!(
        first_read(&db, "CHOICE:N", EpicsValue::Long(0)).await,
        EpicsValue::Long(2)
    );

    run.abort();
    let _ = run.await;
}
