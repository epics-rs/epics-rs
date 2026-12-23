//! `dbPut` runs `special()` after a put of no elements too
//! (dbAccess.c:1355-1399), so an array link that has nothing to send still
//! makes the table take its SYNC, INIT, SSET or limit put: C raises
//! LINK/INVALID on the table, stores nothing and derives all the same. What
//! each put leaves was read from the C table on the same records.

// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — ran and passed on the exec
// backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p optics-rs
// --test integration table_acts_on_a_put_of_no_elements::`); no CA server is
// built.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use optics_rs::records::table::TableRecord;

#[tokio::test]
async fn a_put_of_no_elements_does_what_a_put_does() {
    let empty = |name: &str, field: &str| {
        format!(
            "record(aao, \"{name}\") {{ field(NELM, \"4\") field(FTVL, \"DOUBLE\") field(OUT, \"T.{field} NPP\") }}\n"
        )
    };
    let text = format!(
        "record(table, \"T\") {{ field(UHAX, \"10\") field(ULAX, \"-10\") }}\n{}{}{}{}",
        empty("SYNC", "SYNC"),
        empty("INIT", "INIT"),
        empty("SSET", "SSET"),
        empty("LX", "LX"),
    );
    let (db, _) = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let read = |field: &str| db.get_pv(format!("T.{field}")).unwrap().text_g();

    for (put, field, before, after) in [
        ("SYNC", "SYNC", "0", "1"),
        ("INIT", "INIT", "0", "1"),
        ("SSET", "SET", "0", "1"),
        ("LX", "SYNC", "0", "1"),
    ] {
        db.put_record_field_from_ca("T", "SYNC", EpicsValue::String("0".into()))
            .await
            .unwrap();
        db.put_record_field_from_ca("T", "PROC", EpicsValue::String("1".into()))
            .await
            .unwrap();
        assert_eq!(read(field), before, "T.{field} before the put to T.{put}");
        db.put_record_field_from_ca(put, "PROC", EpicsValue::String("1".into()))
            .await
            .unwrap();
        assert_eq!(read(field), after, "T.{field} after the put to T.{put}");
    }
}
