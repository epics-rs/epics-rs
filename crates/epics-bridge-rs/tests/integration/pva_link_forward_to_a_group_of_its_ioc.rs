//! A group of the IOC's own is a link's target as a server's elsewhere is:
//! what a forward processes has the value its record put before it, one pvxs
//! op each under the channel's lock (`pvxs/ioc/pvalink_lset.cpp:661,691`).
//!
//! Tokio only: the pvalink runtime is.
#![cfg(all(feature = "qsrv-core", feature = "pvalink", tokio_backend))]

use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::pvalink::register_pva_link;
use epics_bridge_rs::qsrv::{BridgeProvider, QsrvMount, QsrvPvStore};
use epics_pva_rs::server_native::{CompositeSource, PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const DB: &str = r#"
record(ao, "T") { field(FLNK, "T:SAW") }
record(calc, "T:SAW") { field(INPA, "T") field(CALC, "A") field(FLNK, "T:N") }
record(calc, "T:N") { field(CALC, "VAL+1") }
record(ao, "U") { }
record(ao, "S") { field(OUT, {pva:{pv:"GRP", field:"a", proc:"NPP"}})
                  field(FLNK, {pva:"GRP"}) }
"#;

const GROUP: &str = r#"{"GRP": {
    "a": {"+channel": "T.VAL", "+type": "plain", "+trigger": "*", "+putorder": 0},
    "b": {"+channel": "U.VAL", "+type": "plain", "+putorder": 1}
}}"#;

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_forward_to_a_group_processes_the_value_put_before_it() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::pva_name_servers)
    else {
        return;
    };
    // Before the links' client, which tries a server not there 10 s later.
    let served = CompositeSource::new();
    let _server = PvaServer::start(
        served.clone(),
        PvaServerConfig {
            tcp_port: port,
            ..PvaServerConfig::isolated()
        },
    )
    .expect("PVA server starts");
    let (builder, resolver) = register_pva_link(IocBuilder::new());
    let (db, _) = builder
        .db_string(DB, &Default::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    let provider = Arc::new(BridgeProvider::new(db.clone()));
    provider.load_group_config(GROUP).expect("load group");
    assert_eq!(provider.process_groups().await, 1);
    QsrvMount {
        store: Arc::new(QsrvPvStore::new(
            epics_base_rs::runtime::task::Reactor::current().expect("the test enters a runtime"),
            provider,
        )),
    }
    .install_channel_sources(&db, &served)
    .expect("qsrv sources mount");
    db.ioc_init().await;

    let until = async |what: &str, there: &dyn Fn() -> bool| {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while !there() {
            assert!(Instant::now() < deadline, "{what}");
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    };
    let resolver = resolver.get().expect("installed at the build").clone();
    until("the link never connected", &|| {
        let channels = resolver.channel_diagnostics();
        !channels.is_empty() && channels.iter().all(|c| c.connected)
    })
    .await;

    let number = |pv: &str| db.get_pv(pv).unwrap().to_f64().unwrap();
    for pass in 1..=50 {
        let (processed, value) = (number("T:N"), f64::from(pass));
        db.put_pv_no_process("S.VAL", EpicsValue::Double(value))
            .await
            .unwrap();
        db.process_record("S").await.unwrap();
        until("the forward never came", &|| number("T:N") > processed).await;
        assert_eq!(number("T:SAW"), value);
    }
}
