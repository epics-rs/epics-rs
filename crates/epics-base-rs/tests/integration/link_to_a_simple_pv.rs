//! A link to a simple PV carries what the same link carries to a record of
//! the PV's type, and no put gives the PV another type. C has no such PV:
//! there the name is a CA link's, which answers by the channel's type too.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::server::database::{ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::PvMetadata;
use epics_base_rs::server::records::acalcout::AcalcoutRecord;
use epics_base_rs::server::records::scalcout::ScalcoutRecord;
use epics_base_rs::server::records::sseq::SseqRecord;
use epics_base_rs::server::snapshot::EnumInfo;
use epics_base_rs::types::{DbFieldType, EpicsValue};

const TEXT_39: &str = "abcdefghijklmnopqrstuvwxyz0123456789ABC";
const TEXT_40: &str = "abcdefghijklmnopqrstuvwxyz0123456789ABCD";
const TEXT_60: &str = "abcdefghijklmnopqrstuvwxyz0123456789ABCDEFGHIJKLMNOPQRSTUVWX";
const STATES: [&str; 3] = ["zero", "one", "two"];

#[derive(Clone, Copy, PartialEq, Debug)]
enum Held {
    Text,
    Double,
    Char,
    Chars,
    Enum,
    Int64,
}

impl Held {
    const ALL: [Held; 6] = [
        Held::Text,
        Held::Double,
        Held::Char,
        Held::Chars,
        Held::Enum,
        Held::Int64,
    ];

    fn initial(self) -> EpicsValue {
        match self {
            Held::Text => EpicsValue::String("old".into()),
            Held::Double => EpicsValue::Double(1.0),
            Held::Char => EpicsValue::Char(1),
            Held::Chars => EpicsValue::CharArray({
                let mut chars = b"old".to_vec();
                chars.resize(80, 0);
                chars.into()
            }),
            Held::Enum => EpicsValue::Enum(1),
            Held::Int64 => EpicsValue::Int64(1),
        }
    }

    /// The record whose `VAL` has the PV's type and count, and holds as much.
    fn record(self, name: &str) -> String {
        match self {
            Held::Text => format!(r#"record(stringout, "{name}") {{ field(VAL, "old") }}"#),
            Held::Double => {
                format!(r#"record(ao, "{name}") {{ field(PREC, "6") field(VAL, "1") }}"#)
            }
            Held::Char => {
                format!(r#"record(waveform, "{name}") {{ field(FTVL, "CHAR") field(NELM, "1") }}"#)
            }
            Held::Chars => {
                format!(r#"record(waveform, "{name}") {{ field(FTVL, "CHAR") field(NELM, "80") }}"#)
            }
            Held::Enum => format!(
                r#"record(mbbo, "{name}") {{ field(VAL, "1") field(ZRST, "zero") field(ONST, "one") field(TWST, "two") }}"#
            ),
            Held::Int64 => format!(r#"record(int64out, "{name}") {{ field(VAL, "1") }}"#),
        }
    }

    /// A text the type has a value for.
    fn short(self) -> &'static str {
        match self {
            Held::Double => "12.5",
            Held::Char => "7",
            Held::Enum => "two",
            Held::Text | Held::Chars | Held::Int64 => "104",
        }
    }

    /// `text` put as characters to a character target and as one string to
    /// any other; `None` is a refused put.
    fn of_text(self, text: &str) -> Option<EpicsValue> {
        Some(match self {
            Held::Text => EpicsValue::String(text.into()),
            Held::Double => EpicsValue::Double(text.parse().ok()?),
            Held::Char => EpicsValue::Char(text.as_bytes()[0]),
            Held::Chars => EpicsValue::CharArray(text.as_bytes().to_vec().into()),
            Held::Enum => EpicsValue::Enum(STATES.iter().position(|s| *s == text)? as u16),
            Held::Int64 => EpicsValue::Int64(text.parse().ok()?),
        })
    }

    /// What a record with a text and its number (`dov`/`s` of sseq, `val`/
    /// `sval` of scalcout) puts: the number to a numeric target and to one
    /// character, the text to any other.
    fn of_pair(self, text: &str) -> Option<EpicsValue> {
        let number = text.parse().unwrap_or(0.0);
        match self {
            Held::Double => Some(EpicsValue::Double(number)),
            Held::Char => Some(EpicsValue::Char(number as u8)),
            Held::Int64 => Some(EpicsValue::Int64(number as i64)),
            Held::Text | Held::Chars | Held::Enum => self.of_text(text),
        }
    }
}

const KINDS: [&str; 4] = ["", " PP", " NPP", " CA"];

/// The type and the value, characters up to their NUL.
fn shown(value: &EpicsValue) -> (DbFieldType, String) {
    let text = |c: &[u8]| String::from_utf8_lossy(c.split(|&b| b == 0).next().unwrap()).into();
    let text = match value {
        EpicsValue::CharArray(c) => text(c),
        EpicsValue::Char(c) => text(&[*c]),
        EpicsValue::EnumWithChoices { index, .. } | EpicsValue::Enum(index) => index.to_string(),
        other => format!("{other:?}"),
    };
    (value.db_field_type(), text)
}

/// Each `Held` as the simple PVs `pvs`, beside `records`.
async fn boot(pvs: &[(String, Held)], records: &str) -> Arc<PvDatabase> {
    let held = pvs
        .iter()
        .map(|(name, held)| (name.as_str(), held.initial()));
    let db = boot_values(held, records).await;
    for (name, _) in pvs.iter().filter(|(_, held)| *held == Held::Enum) {
        db.find_pv(name).unwrap().set_metadata(PvMetadata {
            enums: Some(EnumInfo::new(STATES.map(Into::into).to_vec())),
            ..Default::default()
        });
    }
    db
}

async fn boot_values(
    pvs: impl Iterator<Item = (&str, EpicsValue)>,
    records: &str,
) -> Arc<PvDatabase> {
    let mut ioc = IocBuilder::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
        .register_record_type("acalcout", || Box::new(AcalcoutRecord::default()));
    for (name, value) in pvs {
        ioc = ioc.pv(name, value);
    }
    let ioc = ioc
        .db_string(records, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    db
}

/// One writer record and what it leaves in its target.
struct Write {
    writer: String,
    /// The long string put to the writer, which its own put processes; `None`
    /// is a writer processed as it stands.
    text: Option<&'static str>,
    target: String,
    want: EpicsValue,
    /// The writer's `SEVR`, for a link that reports the put's status.
    severity: Option<f64>,
}

impl Write {
    async fn drive(&self, db: &PvDatabase) {
        // A refused put is the writer's `SEVR`.
        let _ = match self.text {
            Some(text) => {
                let mut chars = text.as_bytes().to_vec();
                chars.push(0);
                db.put_record_field_from_ca(
                    &self.writer,
                    "VAL$",
                    EpicsValue::CharArray(chars.into()),
                )
                .await
                .is_ok()
            }
            None => db
                .process_record_with_links(&self.writer, &mut ProcStack::new())
                .await
                .is_ok(),
        };
        done(db, &self.writer).await;
    }

    /// What is not as wanted.
    fn wrong(&self, db: &PvDatabase) -> Option<String> {
        let got = shown(&db.get_pv(&self.target).unwrap());
        let severity = db.get_pv(format!("{}.SEVR", self.writer)).unwrap();
        let severity = severity.to_f64().unwrap();
        (got != shown(&self.want) || self.severity.is_some_and(|want| severity != want)).then(
            || {
                format!(
                    "{}: {got:?}, SEVR {severity}; want {:?}, {:?}",
                    self.writer,
                    shown(&self.want),
                    self.severity
                )
            },
        )
    }
}

/// Waits for the end of `rec`'s cycle, which sseq's callback ends.
async fn done(db: &PvDatabase, rec: &str) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while db.get_pv(format!("{rec}.PACT")).unwrap().to_f64() != Some(0.0) {
        assert!(Instant::now() < deadline, "{rec} never ends its cycle");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
    }
}

/// Every write lands as wanted: a local one with its writer's cycle, one over
/// CA when its channel is up.
async fn assert_writes(db: &PvDatabase, writes: &[Write]) {
    let wrong = |over_ca: bool| -> Vec<String> {
        let writes = writes.iter().filter(|w| w.severity.is_none() == over_ca);
        writes.filter_map(|w| w.wrong(db)).collect()
    };
    for write in writes {
        write.drive(db).await;
    }
    assert_eq!(wrong(false), Vec::<String>::new());
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !wrong(true).is_empty() && Instant::now() < deadline {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        for write in writes.iter().filter(|w| w.severity.is_none()) {
            write.drive(db).await;
        }
    }
    assert_eq!(wrong(true), Vec::<String>::new());
}

/// `dbPutLinkLS`: the characters to a `CHAR` target, one string to any other,
/// from a long string of either record that writes one.
#[epics_macros_rs::epics_test]
async fn a_long_string_goes_to_a_simple_pv_by_its_type() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (mut pvs, mut records, mut writes) = (Vec::new(), String::new(), Vec::new());
    for held in Held::ALL {
        for kind in KINDS {
            for text in [held.short(), TEXT_39, TEXT_40, TEXT_60] {
                for printf in [false, true] {
                    let case = format!("{held:?}:{}:{}:{printf}", kind.trim(), text.len());
                    let (pv, rec) = (format!("P:{case}"), format!("R:{case}"));
                    pvs.push((pv.clone(), held));
                    records += &held.record(&rec);
                    for target in [pv, rec] {
                        let writer = format!("W:{target}");
                        let (rtyp, format) = match printf {
                            true => ("printf", format!(r#"field(FMT, "{text}")"#)),
                            false => ("lso", String::new()),
                        };
                        records += &format!(
                            "record({rtyp}, \"{writer}\") {{ field(SIZV, \"100\") {format} \
                             field(OUT, \"{target}{kind}\") }}\n"
                        );
                        let want = match held {
                            // A record's string is C's, 39 characters.
                            Held::Text if target.starts_with('R') => {
                                held.of_text(&text[..text.len().min(39)])
                            }
                            _ => held.of_text(text),
                        };
                        writes.push(Write {
                            writer,
                            text: (!printf).then_some(text),
                            target,
                            severity: (kind != " CA").then_some(match want {
                                Some(_) => 0.0,
                                None => 3.0,
                            }),
                            want: want.unwrap_or(held.initial()),
                        });
                    }
                }
            }
        }
    }
    let db = boot(&pvs, &records).await;
    assert_writes(&db, &writes).await;
}

/// The simple PV whose name spells a record's field takes the text by its own
/// type, with the record there and without; one addressed with a `$` it has no
/// field for refuses it.
#[epics_macros_rs::epics_test]
async fn a_long_string_goes_to_a_simple_pv_under_a_field_name() {
    let pvs = [
        ("DST.A", Held::Text),
        ("DST.B", Held::Chars),
        ("NOREC.A", Held::Int64),
        ("NOTE", Held::Text),
    ];
    let sseq_pvs = [
        ("DST.C", Held::Text),
        ("DST.D", Held::Chars),
        ("NOREC.B", Held::Double),
    ];
    let mut records = String::from("record(calc, \"DST\") {}\n");
    let mut writes = Vec::new();
    for (pv, held) in pvs {
        let writer = format!("W:{}", pv.replace('.', ":"));
        records += &format!("record(lso, \"{writer}\") {{ field(OUT, \"{pv}\") }}\n");
        writes.push(Write {
            writer,
            text: Some("104"),
            target: pv.into(),
            want: held.of_text("104").unwrap(),
            severity: Some(0.0),
        });
    }
    for (pv, held) in sseq_pvs {
        let writer = format!("W:{}", pv.replace('.', ":"));
        records += &format!(
            "record(sseq, \"{writer}\") {{ field(STR1, \"104\") field(LNK1, \"{pv}\") }}\n"
        );
        writes.push(Write {
            writer,
            text: None,
            target: pv.into(),
            want: held.of_text("104").unwrap(),
            severity: Some(0.0),
        });
    }
    records += "record(lso, \"W:DOLLAR\") { field(OUT, \"NOTE$\") }\n";
    writes.push(Write {
        writer: "W:DOLLAR".into(),
        text: Some("105"),
        target: "NOTE".into(),
        want: Held::Text.of_text("104").unwrap(),
        severity: Some(3.0),
    });
    // The `$` of a field's name that is a PV's is no view of it.
    let dollar_pvs = [("DST.E", Held::Text), ("NOREC.C", Held::Text)];
    for (pv, held) in dollar_pvs {
        let writer = format!("W:{}", pv.replace('.', ":"));
        records += &format!(
            "record(sseq, \"{writer}\") {{ field(STR1, \"abc\") field(LNK1, \"{pv}$\") }}\n"
        );
        writes.push(Write {
            writer,
            text: None,
            target: pv.into(),
            want: held.of_text("abc").unwrap(),
            severity: Some(0.0),
        });
    }
    let pvs = [&pvs[..], &sseq_pvs[..], &dollar_pvs[..]].concat();
    let pvs: Vec<_> = (pvs.iter().map(|(pv, held)| (pv.to_string(), *held))).collect();
    let db = boot(&pvs, &records).await;
    assert_writes(&db, &writes).await;
}

/// sseq and scalcout pick the text or the number, and how many characters,
/// by the type and the count their link reports of the PV.
#[epics_macros_rs::epics_test]
async fn a_text_or_its_number_goes_to_a_simple_pv_by_its_type() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (mut pvs, mut records, mut writes) = (Vec::new(), String::new(), Vec::new());
    for held in Held::ALL {
        for kind in KINDS {
            for (writer, text) in [
                ("STR", held.short()),
                ("STR", TEXT_39),
                ("DO", "2"),
                ("SCALC", held.short()),
                ("SCALC", TEXT_39),
            ] {
                let case = format!("{held:?}:{}:{writer}:{}", kind.trim(), text.len());
                let (pv, rec) = (format!("P:{case}"), format!("R:{case}"));
                pvs.push((pv.clone(), held));
                records += &held.record(&rec);
                for target in [pv, rec] {
                    let name = format!("W:{target}");
                    records += &match writer {
                        "STR" => format!(
                            r#"record(sseq, "{name}") {{ field(STR1, "{text}") field(LNK1, "{target}{kind}") }}"#
                        ),
                        "DO" => format!(
                            r#"record(sseq, "{name}") {{ field(DO1, "{text}") field(LNK1, "{target}{kind}") }}"#
                        ),
                        _ => format!(
                            r#"record(scalcout, "{name}") {{ field(AA, "{text}") field(CALC, "AA") field(OUT, "{target}{kind}") }}"#
                        ),
                    };
                    let over_ca = kind == " CA";
                    let want = match held {
                        Held::Enum if text == "2" => Some(EpicsValue::Enum(2)),
                        // sseq has no arm for a 64-bit field, which CA serves
                        // as a double.
                        Held::Int64 if writer != "SCALC" && !over_ca => Some(held.initial()),
                        _ => held.of_pair(text),
                    };
                    writes.push(Write {
                        writer: name,
                        text: None,
                        target,
                        severity: (!over_ca).then_some(if want.is_some() { 0.0 } else { 3.0 }),
                        want: want.unwrap_or(held.initial()),
                    });
                }
            }
        }
    }
    let db = boot(&pvs, &records).await;
    assert_writes(&db, &writes).await;
}

/// What a record reads of a simple PV through `reader`'s link is what it
/// reads of a record that holds the same.
#[epics_macros_rs::epics_test]
async fn a_record_reads_a_simple_pv_as_a_record_of_its_type() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    // The input link's field, the rest of the record, and what it reads into.
    let readers = [
        ("lsi", "INP", "field(SIZV, \"100\")", "VAL"),
        (
            "lso",
            "DOL",
            "field(SIZV, \"100\") field(OMSL, \"closed_loop\")",
            "VAL",
        ),
        ("sseq", "DOL1", "field(PREC, \"6\")", "STR1"),
        ("scalcout", "INAA", "field(CALC, \"AA\")", "AA"),
    ];
    let sources = [
        (Held::Text, "abc", "abc"),
        (Held::Text, TEXT_39, TEXT_39),
        (Held::Text, TEXT_60, TEXT_39),
        (Held::Double, "12.5", "12.500000"),
        (Held::Chars, "abc", "abc"),
        (Held::Chars, TEXT_39, TEXT_39),
        (Held::Chars, TEXT_40, TEXT_40),
        (Held::Chars, TEXT_60, TEXT_60),
    ];
    let (mut pvs, mut records, mut reads) = (Vec::new(), String::new(), Vec::new());
    let mut held_values = Vec::new();
    for (held, text, want) in sources {
        let source = format!("{held:?}:{}", text.len());
        let (pv, rec) = (format!("P:{source}"), format!("R:{source}"));
        pvs.push((pv.clone(), held));
        records += &held.record(&rec);
        for name in [pv, rec] {
            for kind in KINDS {
                for (rtyp, link, rest, into) in readers {
                    let reader = format!("{rtyp}:{}:{name}", kind.trim());
                    records += &format!(
                        "record({rtyp}, \"{reader}\") {{ field({link}, \"{name}{kind}\") {rest} }}\n"
                    );
                    // sseq copies up to 40 elements of a character array
                    // (sseqRecord.c:684), scalcout escapes one into 39 bytes
                    // (sCalcoutRecord.c:925).
                    let room = match rtyp {
                        "sseq" => 40,
                        "scalcout" if held == Held::Chars => 38,
                        _ => usize::MAX,
                    };
                    let want = &want[..want.len().min(room)];
                    reads.push((reader, into, want.to_string(), kind == " CA"));
                }
            }
            held_values.push((name, held.of_text(text).unwrap()));
        }
    }
    let db = boot(&pvs, &records).await;
    for (name, value) in held_values {
        db.put_pv(&name, value).await.unwrap();
    }
    let text_of = |pv: String| {
        let (_, text) = shown(&db.get_pv(pv).unwrap());
        text
    };
    let wrong = |over_ca: bool| -> Vec<String> {
        reads
            .iter()
            .filter(|read| read.3 == over_ca)
            .filter_map(|(reader, into, want, _)| {
                let got = text_of(format!("{reader}.{into}"));
                let got = got
                    .strip_prefix("String(\"")
                    .and_then(|got| got.strip_suffix("\")"))
                    .unwrap_or(&got)
                    .to_string();
                (got != *want).then(|| format!("{reader}: {got}; want {want}"))
            })
            .collect()
    };
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        for (reader, ..) in &reads {
            let _ = db
                .process_record_with_links(reader, &mut ProcStack::new())
                .await;
            done(&db, reader).await;
        }
        assert_eq!(wrong(false), Vec::<String>::new());
        if wrong(true).is_empty() || Instant::now() >= deadline {
            break;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(wrong(true), Vec::<String>::new());
}

/// The statuses and types sseq and the calcs show of their links are the
/// ones they show of a record's.
#[epics_macros_rs::epics_test]
async fn a_link_to_a_simple_pv_shows_the_type_and_status_of_one_to_a_record() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (mut pvs, mut records, mut cases) = (Vec::new(), String::new(), Vec::new());
    for held in Held::ALL {
        for kind in KINDS {
            let case = format!("{held:?}:{}", kind.trim());
            pvs.push((format!("P:{case}"), held));
            records += &held.record(&format!("R:{case}"));
            for name in [format!("P:{case}"), format!("R:{case}")] {
                records += &format!(
                    r#"record(sseq, "Q:{name}") {{ field(DOL1, "{name}{kind}") field(LNK1, "{name}{kind}") field(WAIT1, "Wait") }}
                       record(scalcout, "S:{name}") {{ field(INPA, "{name}{kind}") field(INAA, "{name}{kind}") field(OUT, "{name}{kind}") }}
                       record(acalcout, "A:{name}") {{ field(INPA, "{name}{kind}") field(INAA, "{name}{kind}") field(OUT, "{name}{kind}") }}
                       record(calcout, "C:{name}") {{ field(INPA, "{name}{kind}") field(OUT, "{name}{kind}") }}"#
                );
            }
            cases.push(case);
        }
    }
    let db = boot(&pvs, &records).await;
    let shows = |name: String| {
        let fields = [
            ("Q", "DOL1V"),
            ("Q", "DT1"),
            ("Q", "LNK1V"),
            ("Q", "LT1"),
            ("Q", "WERR1"),
            ("S", "INAV"),
            ("S", "IAAV"),
            ("S", "OUTV"),
            ("A", "INAV"),
            ("A", "IAAV"),
            ("A", "OUTV"),
            ("C", "INAV"),
            ("C", "OUTV"),
        ];
        fields.map(|(rec, field)| {
            let value = db.get_pv(format!("{rec}:{name}.{field}")).unwrap();
            (field, value.to_f64().unwrap())
        })
    };
    let differ = || -> Vec<String> {
        cases
            .iter()
            .filter(|case| {
                let of_pv = shows(format!("P:{case}"));
                of_pv != shows(format!("R:{case}")) || of_pv.contains(&("LNK1V", 0.0))
            })
            .map(|case| format!("{case}: {:?}", shows(format!("P:{case}"))))
            .collect()
    };
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !differ().is_empty() && Instant::now() < deadline {
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(differ(), Vec::<String>::new());
}

/// An array PV's element count sizes the link: acalcout puts the array and
/// compress samples it, whole or through a filter.
#[epics_macros_rs::epics_test]
async fn an_array_goes_through_a_link_to_a_simple_pv_whole() {
    let arrays = |values: [f64; 3]| EpicsValue::DoubleArray(values.to_vec().into());
    let pvs = [("SRC", arrays([1.0, 2.0, 3.0])), ("DST", arrays([0.0; 3]))];
    let records = r#"
record(acalcout, "PUT") { field(NELM, "3") field(INAA, "SRC") field(CALC, "AA+1") field(OUT, "DST") }
record(compress, "ALL") { field(NSAM, "3") field(ALG, "Circular Buffer") field(INP, "SRC") }
record(compress, "PART") {
    field(NSAM, "3") field(ALG, "Circular Buffer") field(INP, "SRC.{\"arr\":{\"s\":1}}")
}
"#;
    let db = boot_values(pvs.into_iter(), records).await;
    for record in ["PUT", "ALL", "PART"] {
        db.process_record_with_links(record, &mut ProcStack::new())
            .await
            .unwrap();
    }
    assert_eq!(db.get_pv("DST").unwrap(), arrays([2.0, 3.0, 4.0]));
    assert_eq!(db.get_pv("ALL").unwrap(), arrays([1.0, 2.0, 3.0]));
    let part = EpicsValue::DoubleArray(vec![2.0, 3.0].into());
    assert_eq!(db.get_pv("PART").unwrap(), part);
}

/// A filter that leaves none of an array PV's elements gives compress the
/// cycle it has with an array record: no sample and no buffer.
#[epics_macros_rs::epics_test]
async fn compress_takes_no_sample_of_an_empty_part_of_a_simple_pv() {
    let array = EpicsValue::DoubleArray(vec![1.0, 2.0, 3.0].into());
    let records = r#"
record(waveform, "REC") { field(FTVL, "DOUBLE") field(NELM, "3") }
record(compress, "OF:PV") { field(NSAM, "3") field(INP, "PV.{\"arr\":{\"s\":5}}") }
record(compress, "OF:REC") { field(NSAM, "3") field(INP, "REC.{\"arr\":{\"s\":5}}") }
"#;
    let db = boot_values([("PV", array.clone())].into_iter(), records).await;
    db.put_pv("REC", array).await.unwrap();
    let after_a_cycle = async |rec: &str| {
        let _ = db
            .process_record_with_links(rec, &mut ProcStack::new())
            .await;
        ["INPN", "NUSE", "SEVR", "STAT", "UDF"]
            .map(|field| (field, db.get_pv(format!("{rec}.{field}")).unwrap().to_f64()))
    };
    let of_record = after_a_cycle("OF:REC").await;
    assert_eq!(of_record[0], ("INPN", Some(0.0)));
    assert_eq!(after_a_cycle("OF:PV").await, of_record);
}
