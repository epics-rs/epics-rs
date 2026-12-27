//! StreamEpics.cc `formatValue` with a field address: the value printed is
//! the redirected field's, read with dbGet in the format's type, and a
//! `%s` of a CHAR array prints the array as one string.

use crate::redirect;

use std::time::Duration;

use epics_base_rs::types::{EpicsValue, WallTime};
use redirect::{ioc, process};

#[test]
fn field_formats_print_the_named_field() {
    if redirect::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(ao, "src") { field(VAL, "7") }
record(waveform, "w") { field(FTVL, "CHAR") field(NELM, "16") }
record(ao, "a") { field(DTYP, "stream") field(OUT, "@redirect.proto dotted R") }
record(ao, "b") { field(DTYP, "stream") field(OUT, "@redirect.proto own R") field(PREC, "3") }
record(ao, "c") { field(DTYP, "stream") field(OUT, "@redirect.proto bare R") }
record(ao, "d") { field(DTYP, "stream") field(OUT, "@redirect.proto own_egu R") field(EGU, "mm") }
record(ao, "e") { field(DTYP, "stream") field(OUT, "@redirect.proto chars R") }
"#)
        .await;
        db.put_pv("w", EpicsValue::CharArray(b"hello".to_vec().into()))
            .await
            .unwrap();
        let mut got = Vec::new();
        for r in ["a", "b", "c", "d", "e"] {
            got.push(process(&db, r).await.join("|"));
        }
        assert_eq!(got, ["7", "3", "7.0", "mm", "hello"]);
    });
}

/// An lso's VAL is one `DBF_STRING` to `dbGet`: its text for `%s`, the
/// number the text spells for the others, and no value for text without one.
#[test]
fn a_long_string_prints_its_text_or_the_number_in_it() {
    if redirect::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(lso, "ls") { field(SIZV, "60") }
record(ao, "s") { field(DTYP, "stream") field(OUT, "@redirect.proto ls_text R") }
record(ao, "d") { field(DTYP, "stream") field(OUT, "@redirect.proto ls_long R") }
record(ao, "f") { field(DTYP, "stream") field(OUT, "@redirect.proto ls_double R") }
record(ao, "e") { field(DTYP, "stream") field(OUT, "@redirect.proto ls_enum R") }
record(ao, "c") { field(DTYP, "stream") field(OUT, "@redirect.proto ls_chars R") }
"#)
        .await;
        for (text, want) in [
            ("2", ["2", "2", "2.00", "TWO", "2"]),
            ("ON", ["ON", "", "", "", "ON"]),
        ] {
            db.put_pv("ls", EpicsValue::String(text.into()))
                .await
                .unwrap();
            let mut got = Vec::new();
            for r in ["s", "d", "f", "e", "c"] {
                got.push(process(&db, r).await.join("|"));
            }
            assert_eq!(got, want, "{text}");
        }
    });
}

/// `%(PACT)` is C's `dbGet` of `prec->pact`: 0 in the `out` that
/// `Stream::process` formats before it sets PACT, 1 in the next, which
/// runs from the write's completion (StreamEpics.cc `process`).
#[test]
fn an_own_pact_format_prints_the_records_pact() {
    if redirect::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(
            r#"record(ao, "p") { field(DTYP, "stream") field(OUT, "@redirect.proto own_pact R") }"#,
        )
        .await;
        assert_eq!(process(&db, "p").await, ["0", "1"]);
    });
}

/// `%(TIME)` of the record's own calls `recGblGetTimeStamp` first, which
/// takes TSEL before TSE: the time of a `.TIME` source, any other's value
/// as TSE (-2 the time the record has), and with no TSEL its own TSE.
#[test]
fn an_own_time_format_resolves_tsel() {
    if redirect::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let own_time = r#"field(DTYP, "stream") field(INP, "@redirect.proto own_time R")"#;
        let db = ioc(&format!(
            r#"
record(ao, "src") {{ }}
record(longin, "device") {{ field(VAL, "-2") }}
record(ao, "o") {{ field(DTYP, "stream") field(OUT, "@redirect.proto own_time R") field(TSEL, "src.TIME") }}
record(ai, "a") {{ {own_time} field(TSEL, "src.TIME") }}
record(ai, "b") {{ {own_time} field(TSEL, "device") }}
record(ai, "c") {{ {own_time} field(TSE, "-2") }}
record(ai, "d") {{ {own_time} field(TSE, "-1") }}
"#
        ))
        .await;
        let at = |secs| WallTime::UNIX_EPOCH + Duration::from_secs(secs);
        for (record, secs) in [
            ("src", 1_000_000_000),
            ("b", 1_100_000_000),
            ("c", 1_200_000_000),
        ] {
            db.get_record(record).unwrap().write().common.time = at(secs);
        }
        let mut got = Vec::new();
        for record in ["a", "b", "c"] {
            got.push(process(&db, record).await.join("|"));
        }
        assert_eq!(got, ["1000000000.0", "1100000000.0", "1200000000.0"]);
        assert_eq!(process(&db, "o").await, ["1000000000.0"]);
        let now: f64 = process(&db, "d").await.join("|").parse().unwrap();
        assert!(now > 1.7e9, "{now}");
    });
}
