//! A PVA integer reaches a record through a pvalink as the number the server
//! sent, whatever its width and sign. Only the record's own field narrows it,
//! as C's assignment to that field does: pvxs `pvaGetValue`
//! (`ioc/pvalink_lset.cpp:283-420`).

#![cfg(all(feature = "client", tokio_backend))]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvalink::register_pva_link;
use epics_pva_rs::pvdata::{PvField, ScalarType, ScalarValue, TypedScalarArray};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

/// Each type's least and greatest value, and between them the first one the
/// signed type of its width, or a `longin`, cannot hold.
const VALUES: [(ScalarType, &str, &[i128]); 8] = [
    (ScalarType::Byte, "CHAR", &[-128, 127]),
    (ScalarType::UByte, "UCHAR", &[0, 128, 255]),
    (ScalarType::Short, "SHORT", &[-32768, 32767]),
    (ScalarType::UShort, "USHORT", &[0, 32768, 40000, 65535]),
    (ScalarType::Int, "LONG", &[-(1 << 31), (1 << 31) - 1]),
    (ScalarType::UInt, "ULONG", &[0, 1 << 31, (1 << 32) - 1]),
    (
        ScalarType::Long,
        "INT64",
        &[-(1 << 63), -(1 << 31) - 1, 1 << 31, (1 << 63) - 1],
    ),
    (ScalarType::ULong, "UINT64", &[0, 1 << 63, (1 << 64) - 1]),
];

const UNREAD: i32 = 77;

fn scalar(st: ScalarType, v: i128) -> ScalarValue {
    match st {
        ScalarType::Byte => ScalarValue::Byte(v as i8),
        ScalarType::UByte => ScalarValue::UByte(v as u8),
        ScalarType::Short => ScalarValue::Short(v as i16),
        ScalarType::UShort => ScalarValue::UShort(v as u16),
        ScalarType::Int => ScalarValue::Int(v as i32),
        ScalarType::UInt => ScalarValue::UInt(v as u32),
        ScalarType::Long => ScalarValue::Long(v as i64),
        ScalarType::ULong => ScalarValue::ULong(v as u64),
        other => unreachable!("{other:?} is no integer"),
    }
}

/// `values` as the array a server sends, and as the waveform of the same
/// type holds it.
fn array(st: ScalarType, values: &[i128]) -> (TypedScalarArray, EpicsValue) {
    macro_rules! of {
        ($pva:ident, $t:ty, $dbf:ident, $stored:ty) => {{
            let a: Vec<$t> = values.iter().map(|v| *v as $t).collect();
            let stored: Vec<$stored> = a.iter().map(|v| *v as $stored).collect();
            (
                TypedScalarArray::$pva(a.into()),
                EpicsValue::$dbf(stored.into()),
            )
        }};
    }
    match st {
        ScalarType::Byte => of!(Byte, i8, CharArray, u8),
        ScalarType::UByte => of!(UByte, u8, UCharArray, u8),
        ScalarType::Short => of!(Short, i16, ShortArray, i16),
        ScalarType::UShort => of!(UShort, u16, UShortArray, u16),
        ScalarType::Int => of!(Int, i32, LongArray, i32),
        ScalarType::UInt => of!(UInt, u32, ULongArray, u32),
        ScalarType::Long => of!(Long, i64, Int64Array, i64),
        ScalarType::ULong => of!(ULong, u64, UInt64Array, u64),
        other => unreachable!("{other:?} is no integer"),
    }
}

/// A server of `pvs` and an IOC of `records`, whose links read them.
async fn serve(
    tcp: u16,
    pvs: Vec<(String, NTScalar, PvField)>,
    records: &str,
) -> (PvaServer, Arc<PvDatabase>) {
    let source = SharedSource::new();
    for (name, nt, value) in pvs {
        let mut root = nt.create();
        let PvField::Structure(s) = &mut root else {
            unreachable!()
        };
        *s.get_field_mut("value").unwrap() = value;
        let pv = SharedPV::build_readonly();
        pv.open(nt.build(), root).unwrap();
        source.add(name, pv);
    }
    let server = PvaServer::start(
        Arc::new(source),
        PvaServerConfig {
            tcp_port: tcp,
            ..PvaServerConfig::isolated()
        },
    )
    .expect("the source starts");
    let (builder, _resolver) = register_pva_link(IocBuilder::new());
    let (db, _) = builder
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    (server, db)
}

/// Each named record's value once its link has been read.
async fn read_all(db: &PvDatabase, want: &[(String, EpicsValue)]) -> Vec<(String, EpicsValue)> {
    let unread = |v: &EpicsValue| match v {
        EpicsValue::String(s) => *s == "unread",
        v if v.is_array() => v.count() == 0,
        v => v.to_f64() == Some(UNREAD.into()),
    };
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut got = Vec::new();
    for (name, _) in want {
        loop {
            let value = db.get_pv(name).unwrap();
            if !unread(&value) {
                got.push((name.clone(), value));
                break;
            }
            assert!(Instant::now() < deadline, "{name} never read its link");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }
    got
}

fn record(rtyp: &str, name: &str, pv: &str, fields: &str) -> String {
    format!(
        "record({rtyp}, \"{name}\") {{ field(INP, {{pva:{{pv:\"{pv}\", proc:\"CP\"}}}}) {fields} }}\n"
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_scalar_integer_keeps_its_value_in_every_record() {
    let Some([tcp]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        own_process::pva_name_servers([tcp])
    }) else {
        return;
    };
    let (mut pvs, mut records, mut want) = (Vec::new(), String::new(), Vec::new());
    for (st, _, values) in VALUES {
        for &v in values {
            let pv = format!("{st:?}:{v}");
            pvs.push((
                pv.clone(),
                NTScalar::new(st),
                PvField::Scalar(scalar(st, v)),
            ));
            for (rtyp, value) in [
                ("longin", EpicsValue::Long(v as i32)),
                ("int64in", EpicsValue::Int64(v as i64)),
                ("ai", EpicsValue::Double(v as f64)),
                ("stringin", EpicsValue::String(v.to_string().into())),
            ] {
                let name = format!("{pv}:{rtyp}");
                let unread = match value {
                    EpicsValue::String(_) => "unread".to_string(),
                    _ => UNREAD.to_string(),
                };
                records += &record(rtyp, &name, &pv, &format!("field(VAL, \"{unread}\")"));
                want.push((name, value));
            }
        }
    }
    let (server, db) = serve(tcp, pvs, &records).await;
    assert_eq!(read_all(&db, &want).await, want);
    drop(server);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_integer_array_keeps_its_values_in_every_record() {
    let Some([tcp]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        own_process::pva_name_servers([tcp])
    }) else {
        return;
    };
    let (mut pvs, mut records, mut want) = (Vec::new(), String::new(), Vec::new());
    for (st, ftvl, values) in VALUES {
        // The greatest first: a scalar record reads element 0.
        let values: Vec<i128> = values.iter().rev().copied().collect();
        let (sent, stored) = array(st, &values);
        let pv = format!("{st:?}");
        pvs.push((
            pv.clone(),
            NTScalar::array(st),
            PvField::ScalarArrayTyped(sent),
        ));
        for (ftvl, value) in [
            (ftvl, stored),
            (
                "DOUBLE",
                EpicsValue::DoubleArray(values.iter().map(|v| *v as f64).collect()),
            ),
            (
                "STRING",
                EpicsValue::StringArray(values.iter().map(|v| v.to_string().into()).collect()),
            ),
        ] {
            let name = format!("{pv}:{ftvl}");
            let fields = format!("field(FTVL, \"{ftvl}\") field(NELM, \"8\")");
            records += &record("waveform", &name, &pv, &fields);
            want.push((name, value));
        }
        for (rtyp, unread, value) in [
            ("ai", "77", EpicsValue::Double(values[0] as f64)),
            (
                "stringin",
                "unread",
                EpicsValue::String(values[0].to_string().into()),
            ),
        ] {
            let name = format!("{pv}:{rtyp}");
            records += &record(rtyp, &name, &pv, &format!("field(VAL, \"{unread}\")"));
            want.push((name, value));
        }
    }
    let (server, db) = serve(tcp, pvs, &records).await;
    assert_eq!(read_all(&db, &want).await, want);
    drop(server);
}

/// The way back: an `aao` of each type writes its values to a channel of its
/// own type and to one that converts them.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_integer_array_record_writes_its_values_to_every_channel() {
    let Some([tcp]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        own_process::pva_name_servers([tcp])
    }) else {
        return;
    };
    let source = SharedSource::new();
    let (mut pvs, mut records, mut writes, mut want) =
        (Vec::new(), String::new(), Vec::new(), Vec::new());
    for (st, ftvl, values) in VALUES {
        let (sent, stored) = array(st, values);
        let texts = values.iter().map(|v| v.to_string().into()).collect();
        for (channel, landed) in [
            (st, sent),
            (
                ScalarType::Double,
                TypedScalarArray::Double(values.iter().map(|v| *v as f64).collect()),
            ),
            (ScalarType::String, TypedScalarArray::String(texts)),
        ] {
            let name = format!("{st:?}:{channel:?}");
            let nt = NTScalar::array(channel);
            let pv = SharedPV::build_mailbox();
            pv.open(nt.build(), nt.create()).unwrap();
            source.add(name.as_str(), pv.clone());
            records += &format!(
                "record(aao, \"{name}:aao\") {{ field(OUT, {{pva:{{pv:\"{name}\", retry:true}}}}) \
                 field(FTVL, \"{ftvl}\") field(NELM, \"8\") }}\n"
            );
            writes.push((format!("{name}:aao"), stored.clone()));
            pvs.push((name.clone(), pv));
            want.push((name, landed.to_scalar_values()));
        }
    }
    let server = PvaServer::start(
        Arc::new(source),
        PvaServerConfig {
            tcp_port: tcp,
            ..PvaServerConfig::isolated()
        },
    )
    .expect("the source starts");
    let (builder, _resolver) = register_pva_link(IocBuilder::new());
    let (db, _) = builder
        .db_string(&records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    for (name, value) in writes {
        db.put_record_field_from_ca(&name, "VAL", value)
            .await
            .unwrap();
    }
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut got = Vec::new();
    for (name, pv) in pvs {
        let held = loop {
            let Some(PvField::Structure(s)) = pv.current() else {
                unreachable!()
            };
            match s.get_field("value") {
                Some(PvField::ScalarArrayTyped(t)) if !t.is_empty() => break t.to_scalar_values(),
                Some(PvField::ScalarArray(v)) if !v.is_empty() => break v.clone(),
                _ => {}
            }
            assert!(Instant::now() < deadline, "{name} was never written");
            tokio::time::sleep(Duration::from_millis(20)).await;
        };
        got.push((name, held));
    }
    assert_eq!(got, want);
    drop(server);
}

/// `dbGetLinkLS` takes a `DBF_CHAR` or `DBF_UCHAR` source as text
/// (`dbLink.c:507`), which `byte[]` and `ubyte[]` are to `pvaGetDBFtype`. A
/// scalar byte is a number. None of the arrays ends in a NUL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_long_string_record_reads_a_byte_array_as_text() {
    let Some([tcp]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |[tcp]| {
        own_process::pva_name_servers([tcp])
    }) else {
        return;
    };
    let cases: [(&str, ScalarType, &[i128], &[u8]); 4] = [
        ("byteArray", ScalarType::Byte, &[72, -5, 33], b"H\xfb!\0"),
        ("ubyteArray", ScalarType::UByte, &[72, 251, 33], b"H\xfb!\0"),
        ("oneByte", ScalarType::Byte, &[104], b"h\0"),
        ("oneUbyte", ScalarType::UByte, &[104], b"h\0"),
    ];
    let (mut pvs, mut records, mut want) = (Vec::new(), String::new(), Vec::new());
    let mut reader = |pv: &str, text: &[u8]| {
        let dol = "field(OMSL, \"closed_loop\") field(SIZV, \"40\")";
        records += &record("lsi", &format!("{pv}:lsi"), pv, "field(SIZV, \"40\")");
        records += &record("lso", &format!("{pv}:lso"), pv, dol).replace("INP", "DOL");
        for ty in ["lsi", "lso"] {
            want.push((
                format!("{pv}:{ty}"),
                EpicsValue::CharArray(text.to_vec().into()),
            ));
        }
    };
    for (pv, st, elements, text) in cases {
        let sent = PvField::ScalarArrayTyped(array(st, elements).0);
        pvs.push((pv.to_string(), NTScalar::array(st), sent));
        reader(pv, text);
    }
    for (pv, st, sent, text) in [
        (
            "byte",
            ScalarType::Byte,
            ScalarValue::Byte(-5),
            &b"-5\0"[..],
        ),
        (
            "ubyte",
            ScalarType::UByte,
            ScalarValue::UByte(250),
            b"250\0",
        ),
    ] {
        pvs.push((pv.to_string(), NTScalar::new(st), PvField::Scalar(sent)));
        reader(pv, text);
    }
    let (server, db) = serve(tcp, pvs, &records).await;
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    let mut got = Vec::new();
    for (name, _) in &want {
        while db.get_pv(format!("{name}.LEN")).unwrap() == EpicsValue::ULong(0) {
            assert!(Instant::now() < deadline, "{name} never read its link");
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        got.push((name.clone(), db.get_pv(name).unwrap()));
    }
    assert_eq!(got, want);
    drop(server);
}
