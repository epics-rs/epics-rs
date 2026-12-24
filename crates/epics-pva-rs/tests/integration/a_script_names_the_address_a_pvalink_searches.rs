//! pvxs makes the link client's context in `linkGlobal_t::alloc`, at
//! `initHookAfterCaLinkInit` (`ioc/iochooks.cpp:338-341`), so an
//! `epicsEnvSet("EPICS_PVA_ADDR_LIST", …)` ahead of `iocInit` counts.

#![cfg(feature = "client")]

use std::net::{Ipv4Addr, SocketAddrV4};
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{self, Reactor};
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvalink::register_pva_link_app;
use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue};
use epics_pva_rs::server_native::blocking::{BlockingPvaServer, bind_udp_search};
use epics_pva_rs::server_native::{PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

#[epics_macros_rs::epics_test]
async fn epics_pva_addr_list_in_the_script() {
    if own_process::rerun_with_env(&[("EPICS_PVA_NAME_SERVERS", "")]) {
        return;
    }
    let nt = NTScalar::new(ScalarType::Int);
    let mut root = nt.create();
    let PvField::Structure(value) = &mut root else {
        unreachable!()
    };
    *value.get_field_mut("value").unwrap() = PvField::Scalar(ScalarValue::Int(42));
    let pv = SharedPV::build_readonly();
    pv.open(nt.build(), root).unwrap();
    let source = SharedSource::new();
    source.add("FAR", pv);
    let config = PvaServerConfig::isolated();
    let search = bind_udp_search(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0), &config)
        .expect("bind the search socket");
    let udp = search.local_addr().expect("search addr").port();
    let server = BlockingPvaServer::bind((Ipv4Addr::LOCALHOST, 0), Arc::new(source), config);
    let server = Arc::new(server.expect("bind the server"));
    let reactor = Reactor::current().expect("inside the test runtime");
    let (serving, answering, searching) = (server.clone(), server.clone(), reactor.clone());
    std::thread::spawn(move || serving.serve(&reactor, || true));
    std::thread::spawn(move || answering.serve_udp_search(search, &searching));

    let dir = tempfile::tempdir().unwrap();
    let db = dir.path().join("link.db");
    let link = r#"record(longin, "NEAR") { field(INP, {pva:{pv:"FAR", proc:"CP"}}) }"#;
    std::fs::write(&db, link).unwrap();
    // iocsh reads an unquoted `\` as an escape, as C `split()` does.
    let db = db.to_string_lossy().replace('\\', "/");
    register_pva_link_app(IocApplication::new().port(0))
        .startup_line(&format!(
            r#"epicsEnvSet("EPICS_PVA_ADDR_LIST", "127.0.0.1:{udp}")"#
        ))
        .startup_line(&format!(r#"dbLoadRecords("{db}")"#))
        .startup_line("iocInit")
        .run(async |config| {
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            while config.db.get_pv("NEAR").unwrap() != EpicsValue::Long(42) {
                assert!(Instant::now() < deadline, "NEAR never read FAR");
                task::sleep(Duration::from_millis(20)).await;
            }
            Ok(())
        })
        .await
        .expect("the IOC runs");
    server.shutdown();
}
