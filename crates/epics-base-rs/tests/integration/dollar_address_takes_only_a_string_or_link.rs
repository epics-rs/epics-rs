//! C `dbNameToAddr`'s `$` arm makes a `DBR_CHAR` address of a `DBF_STRING`
//! or link field and refuses every other type with `S_dbLib_fieldNotFound`
//! (`dbAccess.c:681-701`); a put by a `$` name stores through that address.

use epics_base_rs::error::CaError;
use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(ao, "SRC") { field(OUT, "DST.VAL$ NPP") field(VAL, "2.5") }
record(ao, "DST") { field(VAL, "1") }
record(stringout, "SO") { field(VAL, "x") field(DESC, "d") }
record(ao, "LNK") { field(OUT, "DST.A") }
record(lsi, "LI") { field(SIZV, "40") }
record(lso, "LO") { field(SIZV, "40") }
"#;

async fn ioc() -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(DB, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

#[epics_macros_rs::epics_test]
async fn a_dollar_put_to_a_double_is_field_not_found() {
    let db = ioc().await;
    let put = db.put_pv("DST.VAL$", EpicsValue::Double(2.5)).await;
    assert!(matches!(put, Err(CaError::FieldNotFound(_))), "{put:?}");
    assert_eq!(db.get_pv("DST").unwrap().to_f64(), Some(1.0));
}

/// The link resolves to no local address, so the double is never written. C 8f5015b66 cannot run this db: `dbChannelTest`
/// accepts the name (`dbChannel.c:331-343`), so `dbInitLink` makes a CA link
/// that `iocInit` waits on (`dbLink.c:128-130`, `dbCa.c:376` at
/// `ef4829829`), and the CA server never connects it.
#[epics_macros_rs::epics_test]
async fn a_dollar_link_to_a_double_writes_nothing() {
    let db = ioc().await;
    let _ = db
        .process_record_with_links("SRC", &mut ProcStack::new())
        .await;
    assert_eq!(db.get_pv("DST").unwrap().to_f64(), Some(1.0));
    // `dbCaPutLinkCallback` refuses an unconnected link and `dbPutLink`
    // raises LINK/INVALID on the source (`dbCa.c:529-532`, `dbLink.c:441-444`).
    assert_eq!(db.get_pv("SRC.SEVR").unwrap().to_f64(), Some(3.0));
    assert_eq!(db.get_pv("SRC.STAT").unwrap().to_f64(), Some(14.0));
}

#[epics_macros_rs::epics_test]
async fn a_dollar_put_to_a_string_stores_the_chars() {
    let db = ioc().await;
    db.put_pv("SO.VAL$", EpicsValue::CharArray(b"abc\0".to_vec().into()))
        .await
        .unwrap();
    assert_eq!(db.get_pv("SO").unwrap(), EpicsValue::String("abc".into()));
    db.put_pv("SO.val$", EpicsValue::CharArray(b"de\0".to_vec().into()))
        .await
        .unwrap();
    assert_eq!(db.get_pv("SO").unwrap(), EpicsValue::String("de".into()));
}

/// `dbPut`'s scalar arm: nothing stored, LINK/INVALID (`dbAccess.c:1375`).
#[epics_macros_rs::epics_test]
async fn an_empty_dollar_put_leaves_a_plain_string_and_raises_link_invalid() {
    let empty: [EpicsValue; 3] = [
        EpicsValue::CharArray(vec![].into()),
        EpicsValue::DoubleArray(vec![].into()),
        EpicsValue::StringArray(vec![].into()),
    ];
    for (field, text) in [("VAL", "x"), ("DESC", "d")] {
        for empty in &empty {
            let db = ioc().await;
            db.put_record_field_from_ca("SO", &format!("{field}$"), empty.clone())
                .await
                .unwrap();
            // `VAL` is `pp(TRUE)`: its put has processed the record.
            if field == "DESC" {
                db.process_record("SO").await.unwrap();
            }
            assert_eq!(
                db.get_pv(format!("SO.{field}")).unwrap(),
                EpicsValue::String(text.into())
            );
            assert_eq!(db.get_pv("SO.SEVR").unwrap().to_f64(), Some(3.0), "{field}");
            assert_eq!(
                db.get_pv("SO.STAT").unwrap().to_f64(),
                Some(14.0),
                "{field}"
            );
            db.process_record("SO").await.unwrap();
            assert_eq!(db.get_pv("SO.SEVR").unwrap().to_f64(), Some(0.0), "{field}");
        }
    }
}

/// `dbPutFieldLink` takes zero chars as one NUL and no other empty request
/// (`f7ad63f56`); a long string's `put_array_info` ends the text at 0.
#[epics_macros_rs::epics_test]
async fn an_empty_dollar_put_clears_a_link_and_a_long_string() {
    let db = ioc().await;
    let chars = || EpicsValue::CharArray(vec![].into());
    for refused in [
        EpicsValue::DoubleArray(vec![].into()),
        EpicsValue::StringArray(vec![].into()),
    ] {
        let put = db.put_record_field_from_ca("LNK", "OUT$", refused).await;
        assert!(put.is_err());
        let link = db.get_pv("LNK.OUT").unwrap();
        assert_eq!(link, EpicsValue::String("DST.A NPP NMS".into()));
    }
    db.put_record_field_from_ca("LNK", "OUT$", chars())
        .await
        .unwrap();
    let link = db.get_pv("LNK.OUT").unwrap();
    assert_eq!(link, EpicsValue::String("".into()));
    for rec in ["LI", "LO"] {
        db.put_record_field_from_ca(rec, "VAL$", EpicsValue::CharArray(b"ab\0".to_vec().into()))
            .await
            .unwrap();
        assert_eq!(db.get_pv(format!("{rec}.LEN")).unwrap().to_f64(), Some(3.0));
        db.put_record_field_from_ca(rec, "VAL$", chars())
            .await
            .unwrap();
        assert_eq!(db.get_pv(format!("{rec}.LEN")).unwrap().to_f64(), Some(1.0));
        assert_eq!(
            db.get_pv(rec).unwrap(),
            EpicsValue::CharArray(vec![0].into())
        );
    }
}
