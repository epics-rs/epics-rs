//! StreamEpics.cc `matchValue` with a field address: the scanned value is
//! put to the redirected field, with dbPutField into another record (which
//! processes it), dbPut into the record itself or during `@init` (which
//! clears the other record's alarm instead), and a failed scan puts the
//! other record in CALC/INVALID alarm.

use crate::redirect;

use epics_base_rs::server::database::char_view::long_string_field_text;
use epics_base_rs::types::EpicsValue;
use redirect::{REPLIES, get, ioc, process};

fn f(v: EpicsValue) -> f64 {
    v.to_f64().unwrap()
}

#[test]
fn scanned_values_land_in_the_named_field() {
    if redirect::ran_in_own_process() {
        return;
    }
    REPLIES.lock().extend([
        ("Q1", "42"),
        ("Q2", "degC"),
        ("Q3", "hello"),
        ("Q4", "x"),
        ("Q5", "17"),
        ("Q6", "1000000000.5"),
    ]);
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(calc, "cnt") { field(CALC, "VAL+1") }
record(calc, "cnt2") { field(CALC, "VAL+1") }
record(ai, "t") { field(FLNK, "cnt") }
record(ai, "t2") { field(FLNK, "cnt2") }
record(ai, "t3") { field(TSE, "-2") }
record(waveform, "w2") { field(FTVL, "CHAR") field(NELM, "16") }
record(ao, "a") { field(DTYP, "stream") field(OUT, "@redirect.proto put_other R") }
record(ao, "b") { field(DTYP, "stream") field(OUT, "@redirect.proto put_own R") }
record(ao, "c") { field(DTYP, "stream") field(OUT, "@redirect.proto put_chars R") }
record(ao, "d") { field(DTYP, "stream") field(OUT, "@redirect.proto put_bad R") }
record(ao, "e") { field(DTYP, "stream") field(OUT, "@redirect.proto put_init R") }
record(ao, "g") { field(DTYP, "stream") field(OUT, "@redirect.proto put_time R") }
record(ao, "h") { field(DTYP, "stream") field(OUT, "@redirect.proto get_time R") }
"#)
        .await;

        // @init: dbPut, the other record not processed but its alarm cleared
        assert_eq!(f(get(&db, "t2")), 17.0);
        assert_eq!(f(get(&db, "cnt2")), 0.0);
        assert_eq!(f(get(&db, "t2.UDF")), 0.0);
        assert_eq!(f(get(&db, "t2.SEVR")), 0.0);
        assert_eq!(f(get(&db, "t2.STAT")), 0.0);

        // run time: dbPutField processes the other record
        process(&db, "a").await;
        assert_eq!(f(get(&db, "t")), 42.0);
        assert_eq!(f(get(&db, "cnt")), 1.0);

        // this record's own field
        process(&db, "b").await;
        assert_eq!(get(&db, "b.EGU").text_g(), "degC");

        // a string into a CHAR array
        process(&db, "c").await;
        match get(&db, "w2") {
            EpicsValue::CharArray(a) => assert_eq!(&a[..], b"hello\0"),
            other => panic!("w2 = {other:?}"),
        }

        // no value scanned: the other record in CALC/INVALID, processed
        process(&db, "d").await;
        assert_eq!(f(get(&db, "t.SEVR")), 3.0);
        assert_eq!(f(get(&db, "t.STAT")), 12.0);
        assert_eq!(f(get(&db, "cnt")), 2.0);

        // TIME written as unix seconds, read back the same
        process(&db, "g").await;
        assert_eq!(process(&db, "h").await, ["1000000000.5"]);
    });
}

/// Whatever number the device sends, TIME takes a stamp of 32-bit seconds
/// since 1990, as C's `epicsTimeStamp` does.
#[test]
fn any_reply_is_a_time() {
    if redirect::ran_in_own_process() {
        return;
    }
    const EPOCH: u64 = 631_152_000;
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(ai, "t3") { field(TSE, "-2") }
record(ao, "g") { field(DTYP, "stream") field(OUT, "@redirect.proto put_time R") }
"#)
        .await;
        for (reply, secs, nanos) in [
            ("1000000000.5", 1_000_000_000, 500_000_000),
            ("631151995", EPOCH + 4_294_967_291, 0),
            ("631151998.5", EPOCH + 4_294_967_294, 500_000_000),
            ("-1", 4_294_967_295, 0),
            ("4926119295", EPOCH + 4_294_967_295, 0),
            ("4926119297", EPOCH + 1, 0),
            ("1e300", EPOCH, 0),
            ("-1e300", EPOCH, 0),
            ("nan", EPOCH, 0),
            ("inf", EPOCH, 0),
            ("-inf", EPOCH, 0),
        ] {
            {
                let mut replies = REPLIES.lock();
                replies.clear();
                replies.push(("Q6", reply));
            }
            process(&db, "g").await;
            let time = db.get_record("t3").unwrap().read().common.time;
            assert_eq!(
                (time.unix_secs(), time.subsec_nanos()),
                (secs, nanos),
                "{reply}"
            );
            assert_eq!(f(get(&db, "g.SEVR")), 0.0, "{reply}");
        }
    });
}

/// The put side: `dbPutField` into an lso's VAL stores the scanned value's
/// text, as any `DBF_STRING` field takes it.
#[test]
fn a_scanned_value_lands_in_a_long_string_as_its_text() {
    if redirect::ran_in_own_process() {
        return;
    }
    REPLIES
        .lock()
        .extend([("L1", "hello"), ("L2", "-42"), ("L3", "2.5"), ("L4", "TWO")]);
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(r#"
record(lso, "ls") { field(SIZV, "60") }
record(ao, "s") { field(DTYP, "stream") field(OUT, "@redirect.proto put_ls_text R") }
record(ao, "d") { field(DTYP, "stream") field(OUT, "@redirect.proto put_ls_long R") }
record(ao, "f") { field(DTYP, "stream") field(OUT, "@redirect.proto put_ls_double R") }
record(ao, "e") { field(DTYP, "stream") field(OUT, "@redirect.proto put_ls_enum R") }
"#)
        .await;
        for (record, text) in [("s", "hello"), ("d", "-42"), ("f", "2.500000"), ("e", "2")] {
            process(&db, record).await;
            let stored = long_string_field_text(get(&db, "ls")).text_g();
            assert_eq!(stored, text, "{record}");
            assert_eq!(f(get(&db, "ls.LEN")), text.len() as f64 + 1.0, "{record}");
        }
    });
}
