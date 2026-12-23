//! `dbCaGetLink` converts from `dbDBRoldToDBFnew[DBR_CHAR]`, the signed
//! `DBF_CHAR` (`db_convert.h:48`, `dbCa.c:478`, `:494`), and Channel Access
//! has no other code for a `DBF_UCHAR`: a byte of 0x80 or more reads negative
//! through a CA link, whichever of the two its source is. Text is the same
//! bytes. A DB link knows its source's type. Every value below is the C
//! IOC's, on the same db.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::error::CaError;
use epics_base_rs::server::database::{LinkRef, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const BYTES: [u8; 6] = [200, 255, 128, 127, 0, 7];
const TEXT: &[u8] = b"h\xe9llo 12";

/// The records that read `$(S)`, `$(P)` before each name.
const READERS: &str = r#"
record(ai, "$(P)ai") { field(INP, "$(S)") }
record(longin, "$(P)longin") { field(INP, "$(S)") }
record(stringin, "$(P)stringin") { field(INP, "$(S)") }
record(mbbo, "$(P)mbbo") { field(DOL, "$(S)") field(OMSL, "closed_loop") }
record(calc, "$(P)calc") { field(INPA, "$(S)") field(CALC, "A+3") }
record(sel, "$(P)sel") { field(NVL, "$(S)") }
record(waveform, "$(P)CHAR") { field(INP, "$(S)") field(FTVL, "CHAR") field(NELM, "10") }
record(waveform, "$(P)UCHAR") { field(INP, "$(S)") field(FTVL, "UCHAR") field(NELM, "10") }
record(aai, "$(P)USHORT") { field(INP, "$(S)") field(FTVL, "USHORT") field(NELM, "10") }
record(aai, "$(P)DOUBLE") { field(INP, "$(S)") field(FTVL, "DOUBLE") field(NELM, "10") }
record(waveform, "$(P)STRING") { field(INP, "$(S)") field(FTVL, "STRING") field(NELM, "10") }
record(waveform, "$(P)one") { field(INP, "$(S)") field(FTVL, "LONG") field(NELM, "1") }
record(subArray, "$(P)sub") { field(INP, "$(S)") field(FTVL, "LONG") field(MALM, "10") field(NELM, "4") field(INDX, "1") }
record(aao, "$(P)aao") { field(DOL, "$(S)") field(OMSL, "closed_loop") field(FTVL, "LONG") field(NELM, "10") }
record(lsi, "$(P)lsi") { field(INP, "$(S)") field(SIZV, "60") }
record(lso, "$(P)lso") { field(DOL, "$(S)") field(OMSL, "closed_loop") field(SIZV, "60") }
record(printf, "$(P)printf") { field(FMT, "%d|%s|%ls") field(INP0, "$(S)") field(INP1, "$(S)") field(INP2, "$(S)") field(SIZV, "60") }
"#;

const SOURCES: &str = r#"
record(waveform, "U") { field(FTVL, "UCHAR") field(NELM, "8") }
record(waveform, "C") { field(FTVL, "CHAR") field(NELM, "8") }
record(waveform, "T") { field(FTVL, "UCHAR") field(NELM, "40") }
record(ai, "F") { field(DISP, "200") }
"#;

fn nums(db: &PvDatabase, pv: &str) -> Vec<f64> {
    match db.get_pv(pv).unwrap().get_convert(DbFieldType::Double) {
        Ok(EpicsValue::DoubleArray(a)) => a.to_vec(),
        Ok(EpicsValue::Double(x)) => vec![x],
        other => panic!("{pv} is {other:?}"),
    }
}

fn strings(db: &PvDatabase, pv: &str) -> Vec<String> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::StringArray(a) => a.iter().map(|s| s.as_str_lossy().into_owned()).collect(),
        EpicsValue::String(s) => vec![s.as_str_lossy().into_owned()],
        other => panic!("{pv} is {other:?}"),
    }
}

/// The bytes of the C string `pv` holds.
fn text(db: &PvDatabase, pv: &str) -> Vec<u8> {
    match db.get_pv(pv).unwrap() {
        EpicsValue::CharArray(b) => b.split(|&c| c == 0).next().unwrap().to_vec(),
        other => panic!("{pv} is {other:?}"),
    }
}

/// The link of `rec.field` has the bytes `want`, of either signedness.
async fn delivered(db: &PvDatabase, rec: &str, field: &str, want: &[u8]) {
    let lset = db.link_set("ca").await.expect("the ca link set");
    let link = db
        .record_link_fields(rec)
        .into_iter()
        .find_map(|(f, _, link)| (f == field).then_some(link))
        .unwrap();
    let link = link.external().expect("a CA link");
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        let got = lset.get_cached_value(LinkRef::new(link.name, link.open));
        let same = match &got {
            Some(EpicsValue::CharArray(b) | EpicsValue::UCharArray(b)) => b[..] == *want,
            Some(EpicsValue::Char(b) | EpicsValue::UChar(b)) => [*b] == *want,
            _ => false,
        };
        if same {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "{rec}.{field} delivers {want:?}, has {got:?}"
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

/// An IOC with the readers of each `(prefix, link)`, its sources written and
/// delivered, and each reader processed.
async fn ioc(links: &[(&str, &str)]) -> Arc<PvDatabase> {
    let mut builder = IocBuilder::new()
        .db_string(SOURCES, &HashMap::new())
        .unwrap();
    for (p, s) in links {
        let macros = HashMap::from([("P".into(), (*p).into()), ("S".into(), (*s).into())]);
        builder = builder.db_string(READERS, &macros).unwrap();
    }
    let (db, _h) = builder.build().await.unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.scan_control().run();
    db.process_cp_links_on_connect().await;
    db.setup_external_link_opens().await;
    for (rec, bytes) in [("U", &BYTES[..]), ("C", &BYTES), ("T", TEXT)] {
        db.put_record_field_from_ca(rec, "VAL", EpicsValue::CharArray(bytes.into()))
            .await
            .unwrap();
    }
    for (p, s) in links {
        for rec in db.all_record_names() {
            let rec = rec.to_string();
            if !rec.starts_with(p) {
                continue;
            }
            for (field, _, link) in db.record_link_fields(&rec) {
                if link.external().is_some() {
                    let want = match s.as_bytes()[0] {
                        b'T' => TEXT,
                        b'F' => &[200],
                        _ => &BYTES,
                    };
                    delivered(&db, &rec, &field, want).await;
                }
            }
            db.process_record_with_links(&rec, &mut ProcStack::new())
                .await
                .or_else(CaError::unless_process_status)
                .unwrap();
        }
    }
    db
}

#[epics_macros_rs::epics_test]
async fn a_byte_from_0x80_reads_negative_whatever_its_source() {
    let links = [("cu:", "U CA"), ("cc:", "C CA")];
    let db = ioc(&links).await;
    for (p, _) in links {
        let at = |rec: &str| format!("{p}{rec}");
        for rec in ["ai", "longin", "calc.A", "one"] {
            assert_eq!(nums(&db, &at(rec)), [-56.0], "{p}{rec}");
        }
        assert_eq!(nums(&db, &at("calc")), [-53.0], "{p}calc");
        // Into an unsigned field, the signed byte's bits.
        for rec in ["mbbo", "sel.SELN"] {
            assert_eq!(nums(&db, &at(rec)), [65480.0], "{p}{rec}");
        }
        let signed = [-56.0, -1.0, -128.0, 127.0, 0.0, 7.0];
        for rec in ["CHAR", "DOUBLE", "aao"] {
            assert_eq!(nums(&db, &at(rec)), signed, "{p}{rec}");
        }
        assert_eq!(nums(&db, &at("sub")), signed[1..5], "{p}sub");
        assert_eq!(
            nums(&db, &at("USHORT")),
            [65480.0, 65535.0, 65408.0, 127.0, 0.0, 7.0],
            "{p}USHORT"
        );
        assert_eq!(nums(&db, &at("UCHAR")), BYTES.map(f64::from), "{p}UCHAR");
        assert_eq!(strings(&db, &at("stringin")), ["-56"], "{p}stringin");
        assert_eq!(
            strings(&db, &at("STRING")),
            ["-56", "-1", "-128", "127", "0", "7"],
            "{p}STRING"
        );
        for rec in ["lsi", "lso"] {
            assert_eq!(text(&db, &at(rec)), BYTES[..4], "{p}{rec}");
        }
        assert_eq!(
            text(&db, &at("printf")),
            b"-56|-56|\xc8\xff\x80\x7f",
            "{p}printf"
        );
    }
}

#[epics_macros_rs::epics_test]
async fn text_stays_the_same_bytes() {
    let db = ioc(&[("t:", "T CA")]).await;
    // C's `dbGetLinkLS` ends the string on its last byte (`dbLink.c:521`);
    // here the whole text arrives.
    for rec in ["t:lsi", "t:lso"] {
        assert_eq!(text(&db, rec), TEXT, "{rec}");
    }
    assert_eq!(text(&db, "t:printf"), b"104|104|h\xe9llo 12");
    assert_eq!(
        db.get_pv("t:CHAR").unwrap(),
        EpicsValue::CharArray(TEXT.into())
    );
    assert_eq!(
        db.get_pv("t:UCHAR").unwrap(),
        EpicsValue::UCharArray(TEXT.into())
    );
}

#[epics_macros_rs::epics_test]
async fn a_uchar_field_reads_negative_over_ca_and_as_itself_over_a_db_link() {
    let db = ioc(&[("f:", "F.DISP CA"), ("d:", "F.DISP"), ("du:", "U")]).await;
    for (rec, want) in [
        ("f:ai", -56.0),
        ("f:mbbo", 65480.0),
        ("d:ai", 200.0),
        ("d:mbbo", 200.0),
        ("du:ai", 200.0),
    ] {
        assert_eq!(nums(&db, rec), [want], "{rec}");
    }
    assert_eq!(strings(&db, "f:stringin"), ["-56"]);
    assert_eq!(strings(&db, "d:stringin"), ["200"]);
    assert_eq!(nums(&db, "du:DOUBLE"), BYTES.map(f64::from));
}
