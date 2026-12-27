//! `cvt_dbaddr` makes lsi, lso and printf `VAL` one `DBF_STRING` whose element
//! count `get_array_info` gives as its `LEN`, so `dbGet` with an `nRequest`
//! gives a number parsed from the whole text, no element of a `LEN` of 0, and
//! for `DBR_ENUM` the number too but for a `LEN` of 1, which is `cvt_st_e`'s
//! (`dbAccess.c:963-1003`).
//!
//! Every expectation is what softIoc 7.0.10's `dbtgf` prints for the same puts.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::channel_io::{
    ChannelTarget, LongStringMode, get_full_snapshot,
};
use epics_base_rs::server::database::char_view::long_string_field_text;
use epics_base_rs::server::database::db_access::{DbChannel, DbMultiMonitor, DbSubscription};
use epics_base_rs::server::database::dbr_delivery::{DeliveryStage, Update, prepare_read};
use epics_base_rs::server::database::filters::{FilterChain, try_parse_filter_chain};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::server::snl::PutQueue;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const DB: &str = r#"
record(lsi, "LS") { field(SIZV, "60") }
record(lso, "LO") { field(SIZV, "60") }
record(printf, "PF") { field(SIZV, "60") field(FMT, "%ls") field(INP0, "LS.VAL$ NPP NMS") }
"#;

const NAMES: [&str; 5] = ["LS.VAL", "LO.VAL", "PF.VAL", "LS.OVAL", "LO.OVAL"];

const TYPES: [DbFieldType; 12] = [
    DbFieldType::String,
    DbFieldType::Char,
    DbFieldType::UChar,
    DbFieldType::Short,
    DbFieldType::UShort,
    DbFieldType::Long,
    DbFieldType::ULong,
    DbFieldType::Int64,
    DbFieldType::UInt64,
    DbFieldType::Float,
    DbFieldType::Double,
    DbFieldType::Enum,
];

const DIGITS: &str = "12345678901234567890123456789012345678901234567";
const YS: &str = "yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy";

/// The text put, and what each of [`TYPES`] reads: `!` is `failed.`.
const READS: &[(&str, &str)] = &[
    ("44", "44 44 44 44 44 44 44 44 44 44 44 44"),
    ("ON", "ON ! ! ! ! ! ! ! ! ! ! !"),
    ("44.5", "44.5 44 44 44 44 44 44 44 44 44.5 44.5 44"),
    ("0x1F", "0x1F 31 31 31 31 31 31 31 31 31 31 31"),
    (
        "-3",
        "-3 -3 253 -3 65533 -3 4294967293 -3 18446744073709551613 -3 -3 65533",
    ),
    ("300", "300 ! ! 300 300 300 300 300 300 300 300 300"),
    ("7_abc", "7_abc 7 7 7 7 7 7 7 7 7 7 7"),
    ("1e3", "1e3 1 1 1 1 1 1000 1 1 1000 1000 1"),
    ("7", "7 7 7 7 7 7 7 7 7 7 7 7"),
    (
        YS,
        "yyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyyy ! ! ! ! ! ! ! ! ! ! !",
    ),
    (
        DIGITS,
        "123456789012345678901234567890123456789 ! ! ! ! ! ! ! ! ! \
         12345678901234568000000000000000000000000000000 !",
    ),
    ("", "- 0 0 0 0 0 0 0 0 0 0 !"),
];

/// A read as [`READS`] writes it: `-` an empty string, `[]` no element.
fn shown(value: Option<EpicsValue>) -> String {
    let Some(value) = value else {
        return "!".into();
    };
    if value.count() == 0 {
        return "[]".into();
    }
    match value {
        EpicsValue::String(s) if s.is_empty() => "-".into(),
        EpicsValue::String(s) => s.to_string().replace(' ', "_"),
        EpicsValue::Char(v) => (v as i8).to_string(),
        EpicsValue::UChar(v) => v.to_string(),
        EpicsValue::Short(v) => v.to_string(),
        EpicsValue::UShort(v) => v.to_string(),
        EpicsValue::Long(v) => v.to_string(),
        EpicsValue::ULong(v) => v.to_string(),
        EpicsValue::Int64(v) => v.to_string(),
        EpicsValue::UInt64(v) => v.to_string(),
        EpicsValue::Float(v) => v.to_string(),
        EpicsValue::Double(v) => v.to_string(),
        EpicsValue::Enum(v) => v.to_string(),
        other => format!("{other:?}"),
    }
}

async fn ioc() -> Arc<PvDatabase> {
    built(DB).await
}

async fn built(records: &str) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

/// `text` in every one of [`NAMES`].
async fn put(db: &PvDatabase, text: &str) {
    let text = text.replace('_', " ");
    for record in ["LS", "LO"] {
        let mut chars = text.clone().into_bytes();
        chars.push(0);
        db.put_record_field_from_ca(record, "VAL$", EpicsValue::CharArray(chars.into()))
            .await
            .unwrap();
    }
    db.process_record("PF").await.unwrap();
}

/// `name` read as each of [`TYPES`] by `read`.
fn row(name: &str, mut read: impl FnMut(&str, DbFieldType) -> Option<EpicsValue>) -> String {
    TYPES.map(|dbr| shown(read(name, dbr))).join(" ")
}

/// By name, through a kept address, and both from inside the record.
#[epics_macros_rs::epics_test]
async fn db_get_converts_the_text() {
    let db = ioc().await;
    let h = db.async_handle();
    let mut addrs = NAMES.map(|name| h.db_get_addr(name));
    let mut check = |text: &str, want: &str| {
        for (name, addr) in NAMES.iter().zip(&mut addrs) {
            let by_name = row(name, |n, dbr| Some(h.db_get(n, dbr, 1, None)?.value));
            let by_addr = row(name, |_, dbr| addr.get(dbr, 1, None));
            let own = &name[..2];
            let inside = h.with_own(own, |rec, own| {
                let own = Some(own.of(&*rec));
                [
                    row(name, |n, dbr| Some(h.db_get(n, dbr, 1, own)?.value)),
                    row(name, |_, dbr| addr.get(dbr, 1, own)),
                ]
            });
            let [own_name, own_addr] = inside.unwrap();
            for (door, got) in [
                ("db_get", by_name),
                ("address", by_addr),
                ("db_get inside", own_name),
                ("address inside", own_addr),
            ] {
                assert_eq!(got, want, "{text:?} in {name}, {door}");
            }
        }
    };
    check("never put", &["[]"; 12].join(" "));
    for (text, want) in READS {
        put(&db, text).await;
        check(text, want);
    }
}

fn target(db: &PvDatabase, record: &str, field: &str) -> ChannelTarget {
    ChannelTarget::RecordField {
        record: db.get_record(record).unwrap(),
        field: field.into(),
    }
}

/// The rest of a CA client's read, once `read` is taken of the record.
fn client(target: &ChannelTarget, chain: FilterChain, dbr: DbFieldType, read: Snapshot) -> String {
    let read = prepare_read(
        target,
        chain,
        LongStringMode::NativeString,
        1,
        dbr as u16,
        1,
        read,
    );
    shown(read.ok().and_then(|s| s.value.get_convert(dbr).ok()))
}

/// A CA client's `DBR_ENUM` read, which `rsrv` passes to the same `dbGet`.
fn client_enum(db: &PvDatabase, record: &str, field: &str) -> String {
    let target = target(db, record, field);
    let read = get_full_snapshot(db, &target).unwrap();
    client(&target, FilterChain::new(), DbFieldType::Enum, read)
}

#[epics_macros_rs::epics_test]
async fn a_client_reads_an_enum_as_db_get_does() {
    let db = ioc().await;
    for (text, want) in READS {
        put(&db, text).await;
        let got = client_enum(&db, "LS", "VAL");
        assert_eq!(Some(got.as_str()), want.split(' ').next_back(), "{text:?}");
    }
}

/// `dbGet` takes the text and its `LEN` under one lock.
#[epics_macros_rs::epics_test]
async fn a_put_after_the_read_does_not_change_its_count() {
    let db = ioc().await;
    let target = target(&db, "LO", "VAL");
    let read = || get_full_snapshot(&db, &target).unwrap();
    let never = read();
    put(&db, "").await;
    let empty = read();
    put(&db, "44").await;
    let text = read();
    let shown = |read| client(&target, FilterChain::new(), DbFieldType::Enum, read);
    assert_eq!([shown(never), shown(empty)], ["[]", "!"]);
    put(&db, "").await;
    assert_eq!(shown(text), "44");
}

/// `dbGet` counts a log that holds a copy, never `LEN` (`dbAccess.c:936-956`),
/// and `ts` makes one element of any text. softIoc's `caget -d`.
#[epics_macros_rs::epics_test]
async fn a_client_reads_one_element_through_a_ts_filter() {
    let db = built(DB).await;
    for text in [None, Some(""), Some("7"), Some("44")] {
        if let Some(text) = text {
            put(&db, text).await;
        }
        for (record, json) in [
            ("LS", r#"{"ts":{}}"#),
            ("LO", r#"{"ts":{}}"#),
            ("PF", r#"{"ts":{}}"#),
            ("LO", r#"{"ts":{"str":"iso"}}"#),
        ] {
            let case = format!("{record} {json} {text:?}");
            let target = target(&db, record, "VAL");
            let chain = try_parse_filter_chain(json).unwrap().open(1);
            let read = |dbr| {
                let read = get_full_snapshot(&db, &target).unwrap();
                client(&target, chain.clone(), dbr, read)
            };
            assert_eq!(read(DbFieldType::Enum), "!", "{case}");
            if json == r#"{"ts":{}}"# {
                let want = text.filter(|t| !t.is_empty()).unwrap_or("-");
                assert_eq!(read(DbFieldType::String), want, "{case}");
            }

            let dbr = DbFieldType::Enum as u16;
            let mode = LongStringMode::NativeString;
            let stage = DeliveryStage::new(&target, chain.split().1, mode, 1, dbr);
            let (mut read, mut log) = (get_full_snapshot(&db, &target).unwrap(), None);
            let sent = Update::of_read(&mut read).prepare(&stage, 1, &mut log);
            let encoded = sent.unwrap().encode_dbr_into(&mut Vec::new(), dbr);
            assert!(encoded.is_err(), "{case}: a monitor");
        }
    }
}

/// devEnviron's `LEN` counts no NUL (`devEnviron.c:59`), so one letter is one
/// element. softIoc's `dbtgf` over the same records.
#[epics_macros_rs::epics_test]
async fn one_letter_of_the_environment_is_no_enum() {
    if own_process::rerun_with_env(&[("LS_ONE", "7"), ("LS_TWO", "44"), ("LS_NONE", "")]) {
        return;
    }
    let db = built(
        r#"
record(lsi, "E1") { field(DTYP, "getenv") field(INP, "@LS_ONE") }
record(lsi, "E2") { field(DTYP, "getenv") field(INP, "@LS_TWO") }
record(lsi, "E0") { field(DTYP, "getenv") field(INP, "@LS_NONE") }
"#,
    )
    .await;
    for record in ["E1", "E2", "E0"] {
        db.process_record(record).await.unwrap();
    }
    let h = db.async_handle();
    for (name, want) in [
        ("E1.VAL", "7 7 7 7 7 7 7 7 7 7 7 !"),
        ("E1.OVAL", "7 7 7 7 7 7 7 7 7 7 7 !"),
        ("E2.VAL", "44 44 44 44 44 44 44 44 44 44 44 44"),
        ("E0.VAL", "[] [] [] [] [] [] [] [] [] [] [] []"),
    ] {
        let mut addr = h.db_get_addr(name);
        let by_name = row(name, |n, dbr| Some(h.db_get(n, dbr, 1, None)?.value));
        let by_addr = row(name, |_, dbr| addr.get(dbr, 1, None));
        assert_eq!([by_name, by_addr], [want, want], "{name}");
        let (record, field) = name.split_once('.').unwrap();
        let of_client = client_enum(&db, record, field);
        assert_eq!(
            Some(of_client.as_str()),
            want.split(' ').next_back(),
            "{name}"
        );
    }
}

/// `get_array_info` counts OVAL by `OLEN`, where VAL's put has not processed.
#[epics_macros_rs::epics_test]
async fn the_chars_of_oval_are_counted_by_olen() {
    let db = ioc().await;
    put(&db, "7").await;
    db.put_pv("LO.VAL", EpicsValue::String("44".into()))
        .await
        .unwrap();
    let h = db.async_handle();
    let chars = |name| h.db_get(name, DbFieldType::Char, 60, None).unwrap().value;
    assert_eq!(
        chars("LO.VAL$"),
        EpicsValue::CharArray(b"44\0".to_vec().into())
    );
    assert_eq!(
        chars("LO.OVAL$"),
        EpicsValue::CharArray(b"7\0".to_vec().into())
    );
}

/// The typed readers, whose 0 is also a read that fails.
#[epics_macros_rs::epics_test]
async fn a_program_variable_takes_the_number_in_the_text() {
    let db = ioc().await;
    let queue = PutQueue::new(&db, "ss");
    for (text, want) in READS {
        put(&db, text).await;
        let want: Vec<f64> = want.split(' ').map(|v| v.parse().unwrap_or(0.0)).collect();
        let want = [want[10], want[3], want[5]];
        for name in NAMES {
            let chan = DbChannel::new(&db, name);
            let got = [
                chan.get_f64().await,
                chan.get_i16().await.into(),
                chan.get_i32().await.into(),
            ];
            assert_eq!(got, want, "{text:?} in {name}, DbChannel");
            let pv = queue.pv("v", name);
            let got = [
                pv.get_f64().await,
                pv.get_i16().await.into(),
                pv.get_i32().await.into(),
            ];
            assert_eq!(got, want, "{text:?} in {name}, SeqPv");
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_monitor_posts_the_number_in_the_text() {
    let db = ioc().await;
    put(&db, "44.5").await;
    let names = ["LS.VAL".to_string()];
    let mut flags = DbMultiMonitor::new(&db, &names).await;
    let mut vars = DbMultiMonitor::new(&db, &[]).await;
    assert_eq!(vars.add_vars(&db, &names).await, 1);
    let mut sub = DbSubscription::subscribe(&db, "LS.VAL").await.unwrap();
    assert_eq!(vars.var("LS.VAL"), 44.5);
    flags.clear("LS.VAL");
    put(&db, "0x1F").await;
    assert_eq!(vars.var("LS.VAL"), 31.0);
    assert_eq!(flags.try_changes(), [("LS.VAL".to_string(), 31.0)]);
    while sub.recv_f64().await != Some(31.0) {}
    // The `$` channel is the chars, no number.
    let mut chars = DbSubscription::subscribe(&db, "LS.VAL$").await.unwrap();
    put(&db, "7").await;
    assert_eq!(chars.recv_f64().await, None);
}

/// `dbPut`'s and `dbPutField`'s one `DBF_STRING` element, from any type.
#[epics_macros_rs::epics_test]
async fn a_put_stores_the_text_of_its_first_element() {
    let db = ioc().await;
    let h = db.async_handle();
    let doubles = |v: &[f64]| EpicsValue::DoubleArray(v.to_vec().into());
    for (value, text) in [
        (EpicsValue::String("text".into()), "text"),
        (EpicsValue::String(YS[..39].into()), &YS[..39]),
        (EpicsValue::String("".into()), ""),
        (EpicsValue::Char(65), "65"),
        (EpicsValue::CharArray(b"ABC".to_vec().into()), "65"),
        (EpicsValue::UChar(200), "200"),
        (EpicsValue::Short(-7), "-7"),
        (EpicsValue::UShort(60000), "60000"),
        (EpicsValue::Long(-70000), "-70000"),
        (EpicsValue::ULong(4000000000), "4000000000"),
        (EpicsValue::Int64(-5000000000), "-5000000000"),
        (
            EpicsValue::UInt64(18000000000000000000),
            "18000000000000000000",
        ),
        (EpicsValue::Float(1.5), "1.500000"),
        (EpicsValue::Double(0.1), "0.100000"),
        (EpicsValue::Double(1e10), "10000000000.000"),
        (EpicsValue::Enum(3), "3"),
        (doubles(&[2.5, 7.0]), "2.500000"),
    ] {
        for name in ["LS.VAL", "LO.VAL"] {
            for door in ["put_pv", "client", "post", "seq"] {
                let v = value.clone();
                db.put_pv(name, EpicsValue::String("before".into()))
                    .await
                    .unwrap();
                match door {
                    "put_pv" => db.put_pv(name, v).await.unwrap(),
                    "client" => {
                        let (record, field) = name.split_once('.').unwrap();
                        let put = db.put_record_field_from_ca(record, field, v);
                        put.await.unwrap();
                    }
                    "post" => db.put_pv_and_post(name, v).await.unwrap(),
                    _ => {
                        let queue = PutQueue::new(&db, "ss");
                        queue.pv("v", name).put_sync(v).await.unwrap();
                    }
                }
                let got = h.db_get(name, DbFieldType::String, 1, None).unwrap().value;
                let len = format!("{}.LEN", &name[..2]);
                assert_eq!(
                    (got.text_g(), db.get_pv(len).unwrap().to_f64()),
                    (text.to_string(), Some(text.len() as f64 + 1.0)),
                    "{value:?} into {name}, {door}"
                );
                assert_eq!(
                    db.get_pv(format!("{}.UDF", &name[..2])).unwrap().to_f64(),
                    Some(0.0)
                );
            }
        }
    }
    for name in ["LS.VAL", "LO.VAL"] {
        db.put_pv(name, EpicsValue::String("before".into()))
            .await
            .unwrap();
        db.put_pv(name, doubles(&[])).await.unwrap();
        let got = h.db_get(name, DbFieldType::String, 1, None).unwrap().value;
        assert_eq!(got.text_g(), "before", "{name}");
    }
}

/// Each reader's VAL as `dbGet`'s string, its alarm, by the text its input
/// link finds; the reader held 7 before.
#[epics_macros_rs::epics_test]
async fn an_input_link_reads_the_text_or_the_number_in_it() {
    let texts = [
        None,
        Some(""),
        Some("2"),
        Some("-3.7"),
        Some("300"),
        Some("hello"),
    ];
    let (links, reads): (Vec<&str>, Vec<[&str; 6]>) = [
        (
            r#"record(ai, "R0") { field(INP, "O.VAL")"#,
            ["0", "0", "2", "-4", "300", "!7"],
        ),
        (
            r#"record(longin, "R1") { field(INP, "O.VAL")"#,
            ["0", "0", "2", "-3", "300", "!7"],
        ),
        (
            r#"record(int64in, "R2") { field(INP, "O.VAL")"#,
            ["0", "0", "2", "-3", "300", "!7"],
        ),
        (
            r#"record(stringin, "R3") { field(INP, "O.VAL")"#,
            ["", "", "2", "-3.7", "300", "hello"],
        ),
        (
            r#"record(calc, "R4") { field(INPA, "O.VAL") field(CALC, "A")"#,
            ["0", "0", "2", "-4", "300", "!7"],
        ),
        (
            r#"record(lsi, "R5") { field(INP, "O.VAL")"#,
            ["", "", "2", "-3.7", "300", "hello"],
        ),
        (
            r#"record(printf, "R6") { field(INP0, "O.VAL") field(FMT, "<%s>")"#,
            ["<>", "<>", "<2>", "<-3.7>", "<300>", "<hello>"],
        ),
        (
            r#"record(printf, "R7") { field(INP0, "O.VAL") field(FMT, "<%d>")"#,
            ["<0>", "<0>", "<2>", "<-3>", "<300>", "!<LNK>"],
        ),
    ]
    .into_iter()
    .unzip();
    let source = links.join(" }\n") + " }\n";
    for (i, text) in texts.into_iter().enumerate() {
        let db = built(&format!(
            "record(lso, \"O\") {{ field(SIZV, \"41\") }}\n{source}"
        ))
        .await;
        let h = db.async_handle();
        if let Some(text) = text {
            db.put_pv("O", EpicsValue::String(text.into()))
                .await
                .unwrap();
        }
        let mut got = Vec::new();
        for n in 0..reads.len() {
            let name = format!("R{n}");
            if !matches!(n, 6 | 7) {
                db.put_pv(&name, EpicsValue::String("7".into()))
                    .await
                    .unwrap();
            }
            let _ = db.process_record(&name).await;
            let val = h.db_get(&name, DbFieldType::String, 1, None).unwrap().value;
            let sevr = db.get_pv(format!("{name}.SEVR")).unwrap().to_f64();
            let mark = if sevr == Some(3.0) { "!" } else { "" };
            got.push(format!("{mark}{}", val.text_g()));
        }
        let want: Vec<&str> = reads.iter().map(|r| r[i]).collect();
        assert_eq!(got, want, "{text:?}");
    }
}

/// `dbDbGetValue` runs the link's filters over a log of its own, which
/// `dbChannelGet` counts (`dbDbLink.c:206-219`). softIoc's records.
#[epics_macros_rs::epics_test]
async fn an_input_link_reads_one_element_through_a_ts_filter() {
    let links = [
        ("LO.VAL", "waveform", "ENUM", "0 1"),
        (r#"LO.VAL{\"ts\":{}}"#, "waveform", "ENUM", "3 0"),
        (
            r#"LO.VAL{\"ts\":{\"str\":\"iso\"}}"#,
            "waveform",
            "ENUM",
            "3 0",
        ),
        ("LN.VAL", "waveform", "DOUBLE", "0 0"),
        (r#"LN.VAL{\"ts\":{}}"#, "waveform", "DOUBLE", "0 1"),
        ("LN.VAL", "waveform", "STRING", "0 0"),
        (r#"LN.VAL{\"ts\":{}}"#, "waveform", "STRING", "0 1"),
        ("PN.VAL", "ai", "", "3 -"),
        (r#"PN.VAL{\"ts\":{}}"#, "ai", "", "0 -"),
    ];
    let mut source = String::from(
        "record(lso, \"LO\") { field(SIZV, \"60\") }\n\
         record(lso, \"LN\") { field(SIZV, \"60\") }\n\
         record(printf, \"PN\") { field(SIZV, \"60\") field(FMT, \"44\") }\n",
    );
    for (n, (link, rtyp, ftvl, _)) in links.iter().enumerate() {
        let array = match *ftvl {
            "" => String::new(),
            ftvl => format!("field(FTVL, \"{ftvl}\") field(NELM, \"5\")"),
        };
        source += &format!("record({rtyp}, \"R{n}\") {{ field(INP, \"{link}\") {array} }}\n");
    }
    let db = built(&source).await;
    db.put_pv("LO", EpicsValue::String("44".into()))
        .await
        .unwrap();
    for (n, (link, _, ftvl, want)) in links.iter().enumerate() {
        let _ = db.process_record(&format!("R{n}")).await;
        let field = |f| db.get_pv(format!("R{n}.{f}")).ok().and_then(|v| v.to_f64());
        let nord = field("NORD").map_or("-".into(), |n| n.to_string());
        let got = format!("{} {nord}", field("SEVR").unwrap());
        assert_eq!(got, *want, "{link} into {ftvl}");
    }
}

/// What `O2.VAL` and its `LEN` are after each writer's output link.
#[epics_macros_rs::epics_test]
async fn an_output_link_writes_the_values_text() {
    let long = "abcdefghijklmnopqrstuvwxyz0123456789ABCDEFGHIJ";
    for (writer, text) in [
        (
            r#"ao, "W") { field(VAL, "3.25") field(PREC, "1")"#,
            "3.250000",
        ),
        (r#"longout, "W") { field(VAL, "-12")"#, "-12"),
        (
            r#"int64out, "W") { field(VAL, "12345678901")"#,
            "12345678901",
        ),
        (r#"stringout, "W") { field(VAL, "some text")"#, "some text"),
        (r#"stringout, "W") {"#, ""),
        (r#"bo, "W") { field(VAL, "1") field(ONAM, "on")"#, "1"),
        (
            r#"mbbo, "W") { field(VAL, "2") field(TWST, "two") field(TWVL, "2")"#,
            "2",
        ),
        (r#"calcout, "W") { field(CALC, "1/3")"#, "0.333333"),
        (
            &format!(r#"lso, "W") {{ field(SIZV, "100") field(DOL, {{const:"{long}"}})"#),
            &long[..40],
        ),
        (r#"lso, "W") {"#, ""),
        (
            r#"printf, "W") { field(FMT, "n %d") field(INP0, "5")"#,
            "n 5",
        ),
        (
            r#"aao, "W") { field(FTVL, "DOUBLE") field(NELM, "3")"#,
            "before",
        ),
    ] {
        let db = built(&format!(
            "record(lso, \"O2\") {{ field(SIZV, \"41\") }}\nrecord({writer} field(OUT, \"O2.VAL\") }}\n"
        ))
        .await;
        db.put_pv("O2", EpicsValue::String("before".into()))
            .await
            .unwrap();
        db.process_record("W").await.unwrap();
        let chars = db.get_pv("O2.VAL").unwrap();
        assert_eq!(
            (
                long_string_field_text(chars).text_g(),
                db.get_pv("O2.LEN").unwrap().to_f64()
            ),
            (text.to_string(), Some(text.len() as f64 + 1.0)),
            "{writer}"
        );
    }
}
