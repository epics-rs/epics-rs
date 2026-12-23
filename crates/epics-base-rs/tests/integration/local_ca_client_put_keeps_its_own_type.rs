//! An in-process CA put reaches the database under the type of the program's
//! own value, as `dbChannelIO::write` hands `dbChannel_put` the caller's
//! `dbrType`: the database reads the text or refuses it, as it does for the
//! same put from a network client.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(bo, "bo") { field(ZNAM, "Open") field(ONAM, "Closed") }
record(mbbo, "mbbo") { field(ZRST, "zero") field(ONST, "one") field(TWST, "two") }
record(ai, "ai") {}
record(longin, "longin") {}
record(stringin, "stringin") {}
record(waveform, "doublewf") { field(FTVL, "DOUBLE") field(NELM, "4") }
record(waveform, "charwf") { field(FTVL, "CHAR") field(NELM, "8") }
record(compress, "compress") { field(ALG, "Circular Buffer") field(NSAM, "4") }
record(waveform, "stringwf") { field(FTVL, "STRING") field(NELM, "4") }
"#;

fn text(s: &str) -> EpicsValue {
    EpicsValue::String(s.into())
}

fn texts(s: &[&str]) -> EpicsValue {
    EpicsValue::StringArray(s.iter().map(|s| (*s).into()).collect::<Vec<_>>().into())
}

fn doubles(v: &[f64]) -> EpicsValue {
    EpicsValue::DoubleArray(v.to_vec().into())
}

fn chars(v: &[u8]) -> EpicsValue {
    EpicsValue::CharArray(v.to_vec().into())
}

#[epics_macros_rs::epics_test]
async fn an_in_process_put_leaves_the_conversion_to_the_database() {
    use EpicsValue::{Char, Double, Enum, Long, Short};
    // The channel, the value the put finds there, the put, and what it leaves:
    // `None` where the database refuses it.
    let puts = [
        ("bo", Enum(0), text("Closed"), Some(Enum(1))),
        ("bo", Enum(1), text("junk"), None),
        ("bo", Enum(0), Double(1.0), Some(Enum(1))),
        ("bo", Enum(0), Long(1), Some(Enum(1))),
        ("mbbo", Enum(1), text("two"), Some(Enum(2))),
        ("mbbo", Enum(1), text("2"), Some(Enum(2))),
        ("mbbo", Enum(1), text("junk"), None),
        ("mbbo", Enum(1), Short(2), Some(Enum(2))),
        ("ai", Double(7.0), text("12.5"), Some(Double(12.5))),
        ("ai", Double(7.0), text("abc"), None),
        ("ai", Double(7.0), Long(3), Some(Double(3.0))),
        ("ai", Double(7.0), Char(200), Some(Double(200.0))),
        ("ai", Double(7.0), doubles(&[1.0, 2.0]), Some(Double(1.0))),
        ("longin", Long(7), text("12"), Some(Long(12))),
        ("longin", Long(7), text("abc"), None),
        ("longin", Long(7), text("1.5e3"), Some(Long(1))),
        ("longin", Long(7), Double(2.75), Some(Long(2))),
        ("stringin", text("base"), text("two"), Some(text("two"))),
        ("stringin", text("base"), Long(70000), Some(text("70000"))),
        (
            "stringin",
            text("base"),
            texts(&["a", "b"]),
            Some(text("a")),
        ),
        (
            "stringin",
            text("base"),
            EpicsValue::Int64(5),
            Some(text("5")),
        ),
        (
            "stringin.VAL$",
            text("base"),
            chars(b"long\0"),
            Some(text("long")),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            doubles(&[1.0, 2.0, 3.0, 4.0, 5.0]),
            Some(doubles(&[1.0, 2.0, 3.0, 4.0])),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            EpicsValue::LongArray(vec![3, 4].into()),
            Some(doubles(&[3.0, 4.0])),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            texts(&["1.5", "2.5"]),
            Some(doubles(&[1.5, 2.5])),
        ),
        (
            "doublewf",
            doubles(&[9.0]),
            texts(&["1", "2", "3", "4", "5"]),
            Some(doubles(&[1.0, 2.0, 3.0, 4.0])),
        ),
        ("doublewf", doubles(&[9.0]), text("abc"), None),
        (
            "compress",
            doubles(&[9.0; 4]),
            doubles(&[1.0, 2.0, 3.0, 4.0, 5.0]),
            Some(doubles(&[1.0, 2.0, 3.0, 4.0])),
        ),
        ("charwf", chars(b"base"), text("abc"), None),
        ("charwf", chars(b"base"), text("12"), Some(chars(&[12]))),
        ("charwf", chars(b"base"), chars(b"hi"), Some(chars(b"hi"))),
        (
            "stringwf",
            texts(&["base"]),
            EpicsValue::LongArray(vec![1, 2].into()),
            Some(texts(&["1", "2"])),
        ),
    ];

    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    let ctx = db.ca_client();
    let mut wrong = Vec::new();
    for (name, start, value, want) in puts {
        let ch = ctx.create_channel(name).await.expect(name);
        let record = name.trim_end_matches(".VAL$");
        for callback in [false, true] {
            db.put_pv(record, start.clone()).await.expect("start value");
            let done = match ch.put(value.clone(), callback).await {
                Ok(Some(done)) => done.await,
                Ok(None) => Ok(()),
                Err(refused) => Err(refused),
            };
            let stored = db.get_pv(record).unwrap();
            if done.is_ok() != want.is_some() || &stored != want.as_ref().unwrap_or(&start) {
                wrong.push(format!(
                    "{name} {value:?} callback={callback}: {stored:?} {done:?}, want {want:?}"
                ));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// `dbPutField` hands a link field the whole request, uncut by the one element
/// its channel counts.
#[epics_macros_rs::epics_test]
async fn an_in_process_put_sets_a_link_from_a_char_array() {
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    let link = db.ca_client().create_channel("ai.INP").await.expect("INP");
    for (callback, target) in [(false, "longin.VAL"), (true, "longin.HIGH")] {
        let chars = chars(format!("{target}\0").as_bytes());
        if let Some(done) = link.put(chars, callback).await.expect("issued") {
            done.await.expect("set");
        }
        let EpicsValue::String(inp) = db.get_pv("ai.INP").unwrap() else {
            panic!("a link reads as a string");
        };
        assert_eq!(inp.to_string().split(' ').next(), Some(target));
    }
}
