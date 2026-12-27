//! `Separator` between the elements of an array, written and read.

use crate::redirect;

use epics_base_rs::types::EpicsValue;
use redirect::{REPLIES, get, ioc, process};

/// A byte of the separator is that byte, also where its value is one of the
/// codes for `\?`, `\_` and an escape.
#[test]
fn a_separators_bytes_are_written_and_read_as_they_are() {
    if redirect::ran_in_own_process() {
        return;
    }
    let cases = [
        ("sep_stx", "a1\x022\x023", "4\x025\x026"),
        ("sep_one", "b1\x012\x013", "4\x015\x016"),
        ("sep_esc", "c1\x1b2\x1b3", "4\x1b5\x1b6"),
        (
            "sep_mix",
            "d1,\x1bA\x022,\x1bA\x023",
            "4,\x1bA\x025,\x1bA\x026",
        ),
        ("sep_nul", "e1,\x002,\x003", "4,\x005,\x006"),
        ("sep_any", "f1,2,3", "4,x5,y6"),
        ("sep_blank", "g1, 2, 3", "4,  5,6"),
    ];
    let mut db_text =
        String::from("record(waveform, \"w\") { field(FTVL, \"LONG\") field(NELM, \"5\") }\n");
    for (protocol, written, reply) in cases {
        REPLIES.lock().push((written, reply));
        db_text += &format!(
            "record(ao, \"{protocol}\") {{ field(DTYP, \"stream\") \
             field(OUT, \"@redirect.proto {protocol} R\") }}\n"
        );
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(&db_text).await;
        for (protocol, written, _) in cases {
            db.put_pv("w", EpicsValue::LongArray(vec![1, 2, 3].into()))
                .await
                .unwrap();
            assert_eq!(process(&db, protocol).await, [written], "{protocol}");
            assert_eq!(
                get(&db, "w"),
                EpicsValue::LongArray(vec![4, 5, 6].into()),
                "{protocol}"
            );
        }
    });
}
