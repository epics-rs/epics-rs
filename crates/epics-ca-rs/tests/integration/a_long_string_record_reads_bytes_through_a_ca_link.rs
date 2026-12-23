//! lsi INP at a byte source another IOC serves. Channel Access delivers a
//! waveform holding one element as it delivers a scalar, so only the
//! channel's element count tells the text `h` from the number 104.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::collections::HashMap;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::CaServer;

fn text(db: &PvDatabase, rec: &str) -> Vec<u8> {
    match db.get_pv(rec).unwrap() {
        EpicsValue::CharArray(b) => b.split(|&c| c == 0).next().unwrap().to_vec(),
        other => panic!("{rec}: {other:?}"),
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_byte_array_is_text_and_a_scalar_byte_its_digits() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(waveform, "RMT") { field(FTVL, "CHAR") field(NELM, "16") }
               record(ai, "BYTE") { field(DISP, "250") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .expect("CA server");
    let sdb = server.database().clone();
    let _server = tokio::spawn(async move { server.run().await });

    let (db, _h) = IocBuilder::new()
        .db_string(
            r#"record(lsi, "TEXT") { field(INP, "RMT CA") field(SIZV, "20") }
               record(lsi, "NUM") { field(INP, "BYTE.DISP CA") field(SIZV, "20") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let resolver = install_calink_resolver(
        &db,
        epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
    )
    .await;
    db.initialize_link_locality().await;
    db.setup_external_link_opens().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    for name in ["RMT", "BYTE.DISP"] {
        assert!(
            resolver
                .wait_for_link_connected(name, fact_budget::FACT_BUDGET)
                .await,
            "{name} connects"
        );
    }
    for sent in [&b"hij"[..], b"h", b"0123456789abcdef"] {
        sdb.put_record_field_from_ca_no_notify("RMT", "VAL", EpicsValue::CharArray(sent.into()))
            .await
            .unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            db.process_record("TEXT").await.unwrap();
            if text(&db, "TEXT") == sent {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "{:?} reads {:?}",
                String::from_utf8_lossy(sent),
                String::from_utf8_lossy(&text(&db, "TEXT"))
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    }
    db.process_record("NUM").await.unwrap();
    // 250 as a CA link's signed CHAR, the digits a stringin reads there.
    assert_eq!(text(&db, "NUM"), b"-6");
}
