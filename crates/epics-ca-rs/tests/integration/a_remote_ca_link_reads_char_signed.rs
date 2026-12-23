//! A record link to another IOC's CHAR or UCHAR reads the signed `DBF_CHAR`,
//! as `dbCaGetLink` does (`dbCa.c:478`, `:494`), where `CaClient`'s own reads
//! are unsigned (`ca_client_char_is_unsigned.rs`). Text is the same bytes.
//! Every value below is the C IOC's, on the same db.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::collections::HashMap;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::CaServer;

const BYTES: [u8; 6] = [200, 255, 128, 127, 0, 7];

const READERS: &str = r#"
record(longin, "$(P)longin") { field(INP, "$(S) CA") }
record(stringin, "$(P)stringin") { field(INP, "$(S) CA") }
record(waveform, "$(P)LONG") { field(INP, "$(S) CA") field(FTVL, "LONG") field(NELM, "10") }
record(waveform, "$(P)UCHAR") { field(INP, "$(S) CA") field(FTVL, "UCHAR") field(NELM, "10") }
record(printf, "$(P)printf") { field(FMT, "%d|%s|%ls") field(INP0, "$(S) CA") field(INP1, "$(S) CA") field(INP2, "$(S) CA") field(SIZV, "60") }
"#;

fn nums(db: &PvDatabase, pv: &str) -> Vec<f64> {
    match db.get_pv(pv).unwrap().get_convert(DbFieldType::Double) {
        Ok(EpicsValue::DoubleArray(a)) => a.to_vec(),
        Ok(EpicsValue::Double(x)) => vec![x],
        other => panic!("{pv} is {other:?}"),
    }
}

fn text(db: &PvDatabase, pv: &str) -> Vec<u8> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::CharArray(b) => b.split(|&c| c == 0).next().unwrap().to_vec(),
        EpicsValue::String(s) => s.as_bytes().to_vec(),
        other => panic!("{pv} is {other:?}"),
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_byte_from_0x80_reads_negative_whatever_its_source() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(waveform, "U") { field(FTVL, "UCHAR") field(NELM, "8") }
               record(waveform, "C") { field(FTVL, "CHAR") field(NELM, "8") }
               record(ai, "F") { field(DISP, "200") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .expect("CA server");
    let sdb = server.database().clone();
    for rec in ["U", "C"] {
        sdb.put_record_field_from_ca_no_notify(rec, "VAL", EpicsValue::CharArray(BYTES.into()))
            .await
            .unwrap();
    }
    let _server = tokio::spawn(async move { server.run().await });

    let mut builder = IocBuilder::new();
    for (p, s) in [("u:", "U"), ("c:", "C"), ("f:", "F.DISP")] {
        let macros = HashMap::from([("P".into(), p.into()), ("S".into(), s.into())]);
        builder = builder.db_string(READERS, &macros).unwrap();
    }
    let (db, _h) = builder.build().await.unwrap();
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
    for name in ["U", "C", "F.DISP"] {
        assert!(
            resolver
                .wait_for_link_connected(name, fact_budget::FACT_BUDGET)
                .await,
            "{name} connects"
        );
    }
    // The first event of each subscription follows the connect.
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        for rec in db.all_record_names() {
            let _ = db.process_record(&rec).await;
        }
        if db
            .all_record_names()
            .iter()
            .all(|rec| nums(&db, &format!("{rec}.SEVR")) == [0.0])
        {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "a link delivers nothing"
        );
        tokio::time::sleep(std::time::Duration::from_millis(10)).await;
    }

    for p in ["u:", "c:"] {
        let at = |rec: &str| format!("{p}{rec}");
        assert_eq!(nums(&db, &at("longin")), [-56.0], "{p}longin");
        assert_eq!(text(&db, &at("stringin")), b"-56", "{p}stringin");
        assert_eq!(
            nums(&db, &at("LONG")),
            [-56.0, -1.0, -128.0, 127.0, 0.0, 7.0],
            "{p}LONG"
        );
        assert_eq!(
            db.get_pv(at("UCHAR")).unwrap(),
            EpicsValue::UCharArray(BYTES.into()),
            "{p}UCHAR"
        );
        assert_eq!(
            text(&db, &at("printf")),
            b"-56|-56|\xc8\xff\x80\x7f",
            "{p}printf"
        );
    }
    assert_eq!(nums(&db, "f:longin"), [-56.0]);
    assert_eq!(text(&db, "f:stringin"), b"-56");
}
