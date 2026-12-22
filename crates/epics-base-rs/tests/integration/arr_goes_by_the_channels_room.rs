//! `arr` registers by the room the channel was opened with
//! (`arr.c:148`, `probe->no_elements`) and slices whatever the value holds
//! then (`arr.c:104`). The numbers are `gft`'s, `dbgf`'s and `camonitor`'s
//! on `softIoc`.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::database::filters::db_channel_create;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::EpicsValue;

/// Each range with what it leaves of no element, of `7` and of
/// `1 2 3 4 5`.
const RANGES: [(&str, [&[f64]; 3]); 8] = [
    ("[0:0]", [&[], &[7.0], &[1.0]]),
    ("[1:1]", [&[], &[], &[2.0]]),
    ("[1:3]", [&[], &[], &[2.0, 3.0, 4.0]]),
    ("[-2:-1]", [&[], &[7.0], &[4.0, 5.0]]),
    ("[-1:-1]", [&[], &[7.0], &[5.0]]),
    ("[0:2:-1]", [&[], &[7.0], &[1.0, 3.0, 5.0]]),
    ("[1:3:-1]", [&[], &[], &[2.0, 5.0]]),
    ("[3:1]", [&[], &[], &[]]),
];

fn holding(count: usize) -> EpicsValue {
    EpicsValue::DoubleArray(match count {
        0 => Vec::new().into(),
        1 => vec![7.0].into(),
        _ => vec![1.0, 2.0, 3.0, 4.0, 5.0].into(),
    })
}

fn elements(value: EpicsValue) -> Vec<f64> {
    match value {
        EpicsValue::DoubleArray(v) => v.to_vec(),
        EpicsValue::UCharArray(v) => v.iter().map(|b| f64::from(*b)).collect(),
        other => panic!("not an array: {other:?}"),
    }
}

async fn ioc(records: &str) -> Arc<PvDatabase> {
    ioc_beside(Arc::new(PvDatabase::new()), records).await
}

async fn ioc_beside(db: Arc<PvDatabase>, records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .with_database(db)
        .db_string(records, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

fn get(db: &PvDatabase, name: &str) -> EpicsValue {
    db_channel_create(db, name).unwrap().get(db).unwrap()
}

async fn put(db: &PvDatabase, pv: &str, value: EpicsValue) {
    db.put_record_field_from_ca(pv, "VAL", value).await.unwrap();
}

#[epics_macros_rs::epics_test]
async fn a_get_slices_whatever_the_waveform_holds() {
    let db = ioc(r#"
        record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "5") }
        record(waveform, "U") { field(FTVL, "UCHAR") field(NELM, "5") }
    "#)
    .await;
    for (i, count) in [0, 1, 5].into_iter().enumerate() {
        put(&db, "W", holding(count)).await;
        let bytes = elements(holding(count)).iter().map(|v| *v as u8).collect();
        put(&db, "U", EpicsValue::UCharArray(bytes)).await;
        for (range, left) in RANGES {
            for record in ["W", "U"] {
                let name = format!("{record}.VAL{range}");
                assert_eq!(elements(get(&db, &name)), left[i], "{name} of {count}");
            }
        }
    }
}

/// A monitor's first value and every later one, as the get.
#[epics_macros_rs::epics_test]
async fn a_monitor_slices_every_update_alike() {
    let db = ioc(r#"record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "5") }"#).await;
    let mask = (EventMask::VALUE | EventMask::LOG).bits();
    for (range, left) in RANGES {
        put(&db, "W", holding(1)).await;
        let name = format!("W.VAL{range}");
        let mut sub = DbSubscription::subscribe_with_mask(&db, &name, 0, mask)
            .await
            .unwrap();
        for (i, count) in [(2, 5), (1, 1), (0, 0), (1, 1)] {
            put(&db, "W", holding(count)).await;
            let update = sub.recv().await.unwrap();
            assert_eq!(elements(update), left[i], "{name} of {count}");
        }
    }
}

/// `dbDbGetValue` runs the link's chain on a log of what the target holds.
#[epics_macros_rs::epics_test]
async fn a_link_slices_whatever_its_target_holds() {
    let mut records = String::from(
        r#"record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "5") }
        "#,
    );
    for (i, (range, _)) in RANGES.iter().enumerate() {
        records += &format!(
            r#"record(waveform, "L{i}") {{
                field(FTVL, "DOUBLE") field(NELM, "5") field(INP, "W.VAL{range}")
            }}
            "#
        );
    }
    let db = ioc(&records).await;
    for (held, count) in [1, 5, 1].into_iter().enumerate() {
        put(&db, "W", holding(count)).await;
        let i = [1, 2, 1][held];
        for (n, (range, left)) in RANGES.iter().enumerate() {
            let reader = format!("L{n}");
            db.put_record_field_from_ca(&reader, "PROC", EpicsValue::Char(1))
                .await
                .unwrap();
            let read = elements(db.get_pv(format!("{reader}.VAL")).unwrap());
            assert_eq!(read, left[i], "{range} of {count}");
        }
    }
}

/// A channel of one element, a scalar's or a waveform's, is not registered
/// on (`/* array data only */`).
#[epics_macros_rs::epics_test]
async fn a_channel_of_one_element_is_left_as_it_is() {
    let db = ioc(r#"
        record(ao, "A") { field(VAL, "2.5") }
        record(waveform, "ONE") { field(FTVL, "DOUBLE") field(NELM, "1") }
    "#)
    .await;
    put(&db, "ONE", holding(1)).await;
    db.add_pv("P", EpicsValue::Double(2.5)).await.unwrap();
    for (range, _) in RANGES {
        assert_eq!(get(&db, &format!("A.VAL{range}")), EpicsValue::Double(2.5));
        assert_eq!(elements(get(&db, &format!("ONE.VAL{range}"))), [7.0]);
    }
    for json in [r#"{"arr":{"s":1}}"#, r#"{"arr":{"s":3,"e":1}}"#] {
        assert_eq!(get(&db, &format!("P.{json}")), EpicsValue::Double(2.5));
    }
}

/// A PV without a record has the room it was created with, whatever is put
/// to it later, for a get and for a link.
#[epics_macros_rs::epics_test]
async fn a_pv_of_five_is_sliced_when_it_holds_one() {
    let db = Arc::new(PvDatabase::new());
    db.add_pv("P", holding(5)).await.unwrap();
    let reader = r#"
        record(waveform, "L") {
            field(FTVL, "DOUBLE") field(NELM, "5") field(INP, "P.VAL[1:3]")
        }
    "#;
    let db = ioc_beside(db, reader).await;
    for (i, count) in [(1, 1), (2, 5), (1, 1)] {
        db.put_pv("P", holding(count)).await.unwrap();
        for (json, left) in [
            (r#"{"arr":{"s":1,"e":3}}"#, RANGES[2].1),
            (r#"{"arr":{"s":-2}}"#, RANGES[3].1),
        ] {
            let name = format!("P.{json}");
            assert_eq!(elements(get(&db, &name)), left[i], "{name} of {count}");
        }
        db.put_record_field_from_ca("L", "PROC", EpicsValue::Char(1))
            .await
            .unwrap();
        assert_eq!(elements(db.get_pv("L.VAL").unwrap()), RANGES[2].1[i]);
    }
}
