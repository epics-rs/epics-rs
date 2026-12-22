//! What `dbPut` posts when a put to an idle table's limit or AUNIT derives
//! other fields: `special()` posts each of them with a literal DBE_VALUE, moved
//! or not (tableRecord.c:634-712), then the put field posts its own. Read with
//! `camonitor -m v` from the C table on the same record.

// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — ran and passed on the exec
// backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p optics-rs
// --test integration table_put_posts_what_it_derives::`); no CA server is built.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use optics_rs::records::table::TableRecord;

const FIELDS: [&str; 14] = [
    "UHAX", "ULAX", "UHAXR", "ULAXR", "AX0", "UHX", "ULX", "UHXR", "ULXR", "X0", "UHZ", "UHZR",
    "AUNIT", "AEGU",
];

#[tokio::test]
async fn a_put_posts_every_field_it_derives() {
    let (db, _) = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .db_string(
            r#"record(table, "T") { field(UHAX, "10") field(ULAX, "-10") field(AX0, "1") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let rec = db.get_record("T").unwrap();
    let mut subs: Vec<_> = (0u32..)
        .zip(FIELDS)
        .map(|(id, field)| {
            let rx = rec
                .write()
                .add_subscriber(field, id, DbFieldType::String, EventMask::VALUE.bits())
                .unwrap();
            (field, rx)
        })
        .collect();

    for (field, value, want) in [
        ("UHAX", "8", &["UHAX", "UHAXR"][..]),
        ("UHAX", "8", &["UHAX", "UHAXR"]),
        ("ULAXR", "-7", &["ULAX", "ULAXR"]),
        ("UHXR", "3", &["UHX", "UHXR"]),
        ("ULX", "-3", &["ULX", "ULXR"]),
        ("UHZ", "4", &["UHZ", "UHZR"]),
        (
            "AUNIT",
            "1",
            &["UHAX", "ULAX", "UHAXR", "ULAXR", "AX0", "AUNIT", "AEGU"],
        ),
        ("AUNIT", "1", &["AUNIT", "AEGU"]),
    ] {
        while subs.iter_mut().any(|(_, rx)| rx.try_recv().is_ok()) {}
        db.put_record_field_from_ca("T", field, EpicsValue::String(value.into()))
            .await
            .unwrap();
        let posted: Vec<_> = subs
            .iter_mut()
            .filter_map(|(f, rx)| rx.try_recv().is_ok().then_some(*f))
            .collect();
        assert_eq!(posted, want, "T.{field} = {value}");
    }
}
