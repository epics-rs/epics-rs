//! A pvalink put whose links share one channel leaves out a link whose field
//! the target lacks, with no errlog line, and still sends the others' writes,
//! as pvxs `linkBuildPut` skips it (`ioc/pvalink_channel.cpp:145`).

#![cfg(test)]
#![cfg(feature = "client")]

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvalink_put_skips_an_absent_field() {
    use std::sync::Arc;

    use epics_base_rs::server::database::{LinkRef, LinkSerial};
    use epics_pva_rs::client_native::context::PvaClient;
    use epics_pva_rs::nt::typed::TypedNT;
    use epics_pva_rs::pvalink::{LinkDirection, PvaLink, PvaLinkConfig};
    use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
    use fact_budget::FACT_BUDGET;

    let pv = SharedPV::build_mailbox();
    pv.open(f64::descriptor(), f64::to_pv_field(&0.0)).unwrap();
    let source = SharedSource::new();
    source.add("test:p2", pv);
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated test server must start");
    let client = PvaClient::builder()
        .server_addr(server.tcp_addr())
        .timeout(FACT_BUDGET)
        .build();

    let deferred = PvaLinkConfig {
        field: "value".into(),
        defer: true,
        ..PvaLinkConfig::defaults_for("test:p2", LinkDirection::Out)
    };
    let absent = PvaLinkConfig {
        field: "nosuch".into(),
        ..PvaLinkConfig::defaults_for("test:p2", LinkDirection::Out)
    };
    let link = PvaLink::open(deferred, client.clone())
        .await
        .expect("open the link");
    tokio::time::timeout(FACT_BUDGET, async {
        while !link.is_connected() {
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    })
    .await
    .expect("the link never connected");

    let logged = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let listener = {
        let logged = logged.clone();
        epics_base_rs::runtime::log::errlog_add_listener(move |m| {
            logged.lock().unwrap().push(m.to_string());
        })
    };
    link.write(LinkSerial::new(), "5")
        .await
        .expect("the deferred write stages");
    tokio::time::timeout(
        FACT_BUDGET,
        link.put_out_str(
            LinkRef::new(b"", Box::leak(Box::default())),
            &absent,
            "1",
            true,
        ),
    )
    .await
    .expect("the put never ended")
    .expect("a sibling's absent field failed the whole put");
    epics_base_rs::runtime::log::errlog_flush();
    epics_base_rs::runtime::log::errlog_remove_listener(listener);
    assert_eq!(
        *logged.lock().unwrap(),
        Vec::<String>::new(),
        "the skipped field was reported"
    );
    let got = tokio::time::timeout(FACT_BUDGET, client.pvget_typed::<f64>("test:p2"))
        .await
        .expect("GET timed out")
        .expect("GET");
    assert_eq!(got, 5.0, "the deferred write to value went out");
    drop(server);
}
