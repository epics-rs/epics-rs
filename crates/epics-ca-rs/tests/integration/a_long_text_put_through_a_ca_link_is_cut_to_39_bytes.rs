//! A text longer than a `DBR_STRING` put through a CA link to a `DBF_STRING`
//! channel arrives as its first 39 bytes (`cvt_st_st`, `dbFastLinkConv.c:74-88`):
//! the CA client refuses to send a longer one, which would leave the target's
//! old value in place without an alarm. An `lsi` served by another IOC gets no
//! more, its VAL being a `DBF_STRING`; a `$` target takes the whole text.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::fmt::Debug;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::CaServer;

async fn becomes<T: PartialEq + Debug>(what: &str, want: &T, read: impl Fn() -> T) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let got = read();
        if got == *want {
            return;
        }
        assert!(Instant::now() < deadline, "{what} is {got:?}, not {want:?}");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

async fn arrives(sdb: &PvDatabase, pv: &str, want: &EpicsValue) {
    becomes(pv, want, || sdb.get_pv(pv).unwrap()).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_string_target_stores_the_first_39_bytes() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .db_string(
            r#"record(stringin, "R:PLAIN") {}
               record(stringin, "R:ASYNC") {}
               record(stringin, "R:PRINTF") {}
               record(waveform, "R:ARRAY") { field(FTVL, "STRING") field(NELM, "3") }
               record(lsi, "R:LSI") { field(SIZV, "100") }
               record(lsi, "R:LONG") { field(SIZV, "100") }"#,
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
            r#"record(lso, "PLAIN") { field(SIZV, "100") field(OUT, "R:PLAIN CA") }
               record(lso, "ASYNC") { field(SIZV, "100") field(OUT, "R:ASYNC CA")
                                      field(DTYP, "Async Soft Channel") }
               record(lso, "ARRAY") { field(SIZV, "100") field(OUT, "R:ARRAY CA") }
               record(lso, "LSI") { field(SIZV, "100") field(OUT, "R:LSI CA") }
               record(lso, "LONG") { field(SIZV, "100") field(OUT, "R:LONG.VAL$ CA") }
               record(printf, "PRINTF") { field(SIZV, "100") field(OUT, "R:PRINTF CA")
                                          field(FMT, "%s%s") field(INP0, "HEAD") field(INP1, "TAIL") }
               record(stringin, "HEAD") {}
               record(stringin, "TAIL") {}"#,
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
    // The build ran with no `ca` lset: its `dbCaAddLink` pass is this one.
    db.setup_external_link_opens().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    for target in [
        "R:PLAIN",
        "R:ASYNC",
        "R:ARRAY",
        "R:LSI",
        "R:LONG.VAL$",
        "R:PRINTF",
    ] {
        assert!(
            resolver
                .wait_for_link_connected(target, fact_budget::FACT_BUDGET)
                .await,
            "{target} connects"
        );
    }

    for text in [
        "a".repeat(39),
        "b".repeat(40),
        format!("{}é", "c".repeat(38)),
    ] {
        let bytes = text.as_bytes();
        let cut = EpicsValue::String(bytes[..39].into());
        for source in ["PLAIN", "ASYNC", "ARRAY", "LSI", "LONG"] {
            db.put_pv(
                &format!("{source}.VAL$"),
                EpicsValue::CharArray(bytes.to_vec().into()),
            )
            .await
            .unwrap();
            db.process_record(source).await.unwrap();
        }
        for (field, part) in [("HEAD", &bytes[..20]), ("TAIL", &bytes[20..])] {
            db.put_pv(field, EpicsValue::String(part.into()))
                .await
                .unwrap();
        }
        db.process_record("PRINTF").await.unwrap();

        for target in ["R:PLAIN", "R:ASYNC", "R:PRINTF"] {
            arrives(&sdb, target, &cut).await;
        }
        let one = EpicsValue::StringArray(vec![bytes[..39].into()].into());
        arrives(&sdb, "R:ARRAY", &one).await;
        let chars = |s: &[u8]| EpicsValue::CharArray([s, b"\0"].concat().into());
        arrives(&sdb, "R:LSI", &chars(&bytes[..39])).await;
        arrives(&sdb, "R:LONG", &chars(bytes)).await;
        for source in ["PLAIN", "ASYNC", "ARRAY", "LSI", "LONG", "PRINTF"] {
            // ASYNC is active until the put's reply, sent after the value is stored.
            let record = db.get_record(source).unwrap();
            becomes(source, &false, || record.read().is_processing()).await;
            let sevr = db.get_pv(format!("{source}.SEVR")).unwrap();
            assert_eq!(sevr.to_f64(), Some(0.0), "{source}");
        }
    }
}
