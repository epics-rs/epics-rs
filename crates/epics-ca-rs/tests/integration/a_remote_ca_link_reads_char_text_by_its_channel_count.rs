//! scalcout INAA over a link to another IOC reads a CHAR or UCHAR channel of
//! more than one element as text (`sCalcoutRecord.c:899`, `:912`), however
//! many elements arrive: one arrives as a scalar. Every value below is the C
//! IOC's, on the same db.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::CaServer;

/// `(name, NELM, bytes, AA)`; no bytes is a waveform never written.
const CASES: [(&str, usize, &[u8], &str); 5] = [
    ("none", 16, b"", ""),
    ("one", 16, b"h", "h"),
    ("two", 16, b"hi", "hi"),
    ("high", 16, b"\xc8", "\\xc8"),
    ("n1", 1, b"h", "104"),
];

#[tokio::test(flavor = "multi_thread")]
async fn a_char_channel_of_more_than_one_element_is_text() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let (mut sources, mut readers) = (String::new(), String::new());
    for ftvl in ["CHAR", "UCHAR"] {
        for (name, nelm, ..) in CASES {
            sources += &format!(
                "record(waveform, \"{ftvl}{name}\") {{ field(FTVL, \"{ftvl}\") field(NELM, \"{nelm}\") }}\n"
            );
            readers += &format!(
                "record(scalcout, \"r{ftvl}{name}\") {{ field(INAA, \"{ftvl}{name} CA\") field(CALC, \"AA\") }}\n"
            );
        }
    }
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(&sources, &HashMap::new())
        .unwrap()
        .build()
        .await
        .expect("CA server");
    let sdb = server.database().clone();
    for ftvl in ["CHAR", "UCHAR"] {
        for (name, _, bytes, _) in CASES.into_iter().filter(|c| !c.2.is_empty()) {
            let value = EpicsValue::CharArray(bytes.into());
            sdb.put_record_field_from_ca_no_notify(&format!("{ftvl}{name}"), "VAL", value)
                .await
                .unwrap();
        }
    }
    let _server = tokio::spawn(async move { server.run().await });

    let (db, _h) = IocBuilder::new()
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .db_string(&readers, &HashMap::new())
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
    for ftvl in ["CHAR", "UCHAR"] {
        for (name, ..) in CASES {
            assert!(
                resolver
                    .wait_for_link_connected(&format!("{ftvl}{name}"), fact_budget::FACT_BUDGET)
                    .await,
                "{ftvl}{name} connects"
            );
        }
    }
    // The first event of each subscription follows the connect.
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        for rec in db.all_record_names() {
            let _ = db.process_record(&rec).await;
        }
        let quiet = |rec: &_| db.get_pv(format!("{rec}.SEVR")).unwrap().to_f64() == Some(0.0);
        if db.all_record_names().iter().all(quiet) {
            break;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "a link delivers nothing"
        );
        tokio::time::sleep(std::time::Duration::from_millis(10)).await;
    }

    for ftvl in ["CHAR", "UCHAR"] {
        for (name, _, _, want) in CASES {
            assert_eq!(
                db.get_pv(format!("r{ftvl}{name}.AA")).unwrap(),
                EpicsValue::String(want.into()),
                "{ftvl}{name}"
            );
        }
    }
}
