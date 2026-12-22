//! C's `special()` returns at its top while the table is active
//! (`tableRecord.c:612-615`), so what a motor's chain puts into the table in
//! the middle of a move is stored and nothing is derived from it. A SYNC it
//! derived would turn the next command into a sync and discard it. What the
//! active puts leave was read from oracleTableIoc on the same records; a put
//! the table refuses is ours, where C derives from it too.

// RTEMS-EXEC-MODEL-ALLOW(5): checked, not waived — ran and passed on the exec
// backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p optics-rs
// --test integration table_special_does_nothing_while_active::`); no CA server
// is built.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use optics_rs::records::table::TableRecord;

/// Table `T`, with `extra` fields, whose M0X motor puts `value` into
/// `T.<field>` each time the table drives it.
async fn ioc(extra: &str, field: &str, value: &str) -> Arc<PvDatabase> {
    const AXES: [&str; 6] = ["0X", "0Y", "1Y", "2X", "2Y", "2Z"];
    let links: String = AXES
        .iter()
        .map(|a| format!(r#"field(M{a}L, "M{a} PP") field(R{a}I, "M{a}") "#))
        .collect();
    let motors: String = AXES[1..]
        .iter()
        .map(|a| format!("record(ao, \"M{a}\") {{}}\n"))
        .collect();
    let text = format!(
        r#"
record(table, "T") {{
    field(LX, "100") field(LZ, "100") field(SX, "50") field(SY, "10") field(SZ, "50")
    {extra} {links}
}}
record(ao, "M0X") {{ field(FLNK, "CHAIN") }}
record(calcout, "CHAIN") {{ field(CALC, "{value}") field(OUT, "T.{field}") }}
{motors}
"#
    );
    let (db, _) = IocBuilder::new()
        .register_record_type("table", || Box::new(TableRecord::default()))
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

async fn put(db: &PvDatabase, field: &str, value: &str) {
    db.put_record_field_from_ca("T", field, EpicsValue::String(value.into()))
        .await
        .unwrap();
}

fn vals<const N: usize>(db: &PvDatabase, pvs: [&str; N]) -> [f64; N] {
    pvs.map(|pv| {
        let value = db.get_pv(pv).unwrap().to_f64().unwrap();
        (value * 1e6).round() / 1e6
    })
}

#[tokio::test]
async fn a_geometry_put_from_a_motors_chain_does_not_eat_the_next_command() {
    let db = ioc("", "LX", "120").await;
    put(&db, "X", "1").await;
    assert_eq!(vals(&db, ["T.LX", "T.SYNC", "M0X"]), [120.0, 0.0, 1.0]);
    put(&db, "Y", "2").await;
    assert_eq!(vals(&db, ["T.Y", "M0Y", "M1Y"]), [2.0, 2.0, 2.0]);
}

#[tokio::test]
async fn a_yang_put_while_active_leaves_the_offsets_for_the_next_idle_put_to_turn() {
    let db = ioc(r#"field(X0, "2")"#, "YANG", "90").await;
    put(&db, "X", "1").await;
    assert_eq!(
        vals(&db, ["T.YANG", "T.SYNC", "T.X0", "T.Z0"]),
        [90.0, 0.0, 2.0, 0.0]
    );
    put(&db, "YANG", "0").await;
    assert_eq!(vals(&db, ["T.YANG", "T.X0", "T.Z0"]), [0.0, 0.0, -2.0]);
}

#[tokio::test]
async fn an_aunit_put_while_active_converts_nothing_until_an_idle_put() {
    let db = ioc(r#"field(UHAX, "10") field(ULAX, "-10")"#, "AUNIT", "1").await;
    let units = || db.get_pv("T.AEGU").unwrap().text_g();
    put(&db, "X", "1").await;
    assert_eq!(units(), "degrees");
    assert_eq!(
        vals(&db, ["T.AUNIT", "T.SYNC", "T.UHAX", "T.ULAXR"]),
        [1.0, 0.0, 10.0, -10.0]
    );
    put(&db, "AUNIT", "1").await;
    assert_eq!(units(), "ur");
    assert_eq!(
        vals(&db, ["T.UHAX", "T.ULAXR"]),
        [174532.925199, -174532.925199]
    );
}

#[tokio::test]
async fn a_limit_put_while_active_leaves_its_relative_limit() {
    let db = ioc(r#"field(UHAX, "10")"#, "UHAX", "5").await;
    put(&db, "X", "1").await;
    assert_eq!(vals(&db, ["T.UHAX", "T.UHAXR"]), [5.0, 10.0]);
    put(&db, "UHAX", "6").await;
    assert_eq!(vals(&db, ["T.UHAXR"]), [6.0]);
}

/// C derives from a refused put too, and its next command is lost to the SYNC
/// (`dbAccess.c:1403-1408`); here the command moves the table. A put-notify
/// would not show it: that processes the record, and the SYNC with it.
#[tokio::test]
async fn a_refused_put_does_not_eat_the_next_command() {
    for field in ["LX", "YANG", "SYNC"] {
        let db = ioc("", "VAL", "0").await;
        put(&db, "X", "1").await;
        let refused = db
            .put_record_field_from_ca_no_notify("T", field, EpicsValue::String("abc".into()))
            .await;
        assert!(refused.is_err(), "{field}");
        assert_eq!(vals(&db, ["T.SYNC", "T.X"]), [0.0, 1.0], "{field}");
        put(&db, "Y", "2").await;
        assert_eq!(vals(&db, ["T.Y", "M0Y", "M1Y"]), [2.0; 3], "{field}");
    }
}
