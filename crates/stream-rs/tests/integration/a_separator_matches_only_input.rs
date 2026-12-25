//! The end of the input ends an array, whatever its `Separator` matches.

use crate::redirect;

use epics_base_rs::types::EpicsValue;
use redirect::{REPLIES, get, ioc, process};

/// A reply that ends inside a separator has that part left over.
#[test]
fn an_array_ends_with_the_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    run(&[
        ("end_nul", "E1", "4\x005\x006", vec![4, 5, 6], 0),
        ("end_nul", "E1", "4", vec![4], 0),
        ("end_any", "E2", "4x5y6", vec![4, 5, 6], 0),
        ("end_any", "E2", "4x5y", vec![4, 5], 0),
        ("end_two", "E3", "4,\x005,\x006", vec![4, 5, 6], 0),
        ("end_two", "E3", "4,\x005,", vec![4, 5], 3),
    ]);
}

/// As a format that is stored: no value is read from behind the end either.
/// Under `ExtraInput = Ignore` a skip takes what is there, as in C.
#[test]
fn a_skipped_format_ends_with_the_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    run(&[
        ("end_skip", "E4", "4abcd", vec![4], 0),
        ("end_skip", "E4", "4abc", vec![4], 3),
        ("end_skip", "E4", "4", vec![4], 3),
        ("end_skip_last", "E8", "7abc", vec![7], 0),
        ("end_skip_last", "E8", "8ab", vec![8], 0),
        ("end_skip_last", "E8", "9a", vec![9], 0),
        ("end_skip_last", "E8", "7", vec![7], 0),
        ("end_skip_ignore", "E5", "abcd\x00\x00\x00\x01", vec![1], 0),
        ("end_skip_ignore", "E5", "abcd", vec![], 3),
        ("end_skip_ignore", "E5", "abc", vec![], 3),
        ("end_skip_literal", "E9", "4abX", vec![4], 0),
        ("end_skip_literal", "E9", "5ab", vec![5], 3),
        ("end_skip_literal", "E9", "6X", vec![6], 3),
        ("end_skip_default", "E6", "4", vec![4], 0),
    ]);
}

/// The checksum's third digit is the terminator: input, though behind the line.
#[test]
fn a_checksum_ends_with_the_original_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    run(&[
        ("end_checksum", "E7", "149\n", vec![1], 0),
        ("end_checksum", "E7", "14\n", vec![1], 3),
        ("end_checksum_strict", "E10", "149\n", vec![1], 3),
        ("end_checksum_value", "E11", "149\n", vec![], 3),
    ]);
}

/// A line made longer puts what follows before the original input's start.
#[test]
fn a_checksum_starts_with_the_original_input() {
    if redirect::ran_in_own_process() {
        return;
    }
    run(&[
        ("start_checksum", "S1", "x12", vec![], 3),
        ("start_checksum_range", "S2", "x12", vec![], 3),
        ("start_checksum_default", "S3", "x12", vec![12], 0),
        ("start_checksum_at", "S4", "00x12", vec![12], 0),
        ("start_checksum_near", "S5", "00x12", vec![], 3),
    ]);
}

/// `%<sum>` checks the reply as it came: one that a rewrite moved ahead of
/// its first byte matches nothing.
#[test]
fn a_checksum_finds_its_place_behind_a_rewrite() {
    if redirect::ran_in_own_process() {
        return;
    }
    run(&[
        ("sum_longer", "S1", "ab195", vec![12345], 0),
        ("sum_longer", "S1", "ab196", vec![12345], 3),
        ("sum_shorter", "S2", "abcdef085", vec![7], 0),
        ("sum_before", "S3", "a0975", vec![], 3),
        ("sum_before", "S3", "0005", vec![5], 0),
    ]);
}

/// Each `(record, query, reply, value, severity)` processed in turn, the
/// record named after its protocol.
fn run(cases: &[(&str, &'static str, &'static str, Vec<i32>, i32)]) {
    let mut db_text = String::new();
    let mut protocols: Vec<_> = cases.iter().map(|case| case.0).collect();
    protocols.dedup();
    for protocol in protocols {
        db_text += &format!(
            "record(waveform, \"{protocol}\") {{ field(DTYP, \"stream\") field(FTVL, \"LONG\") \
             field(NELM, \"5\") field(INP, \"@redirect.proto {protocol} R\") }}\n"
        );
    }
    epics_base_rs::runtime::task::test_block_on(async {
        let db = ioc(&db_text).await;
        for &(record, query, reply, ref value, severity) in cases {
            {
                let mut replies = REPLIES.lock();
                replies.clear();
                replies.push((query, reply));
            }
            assert_eq!(process(&db, record).await, [query]);
            assert_eq!(
                get(&db, record),
                EpicsValue::LongArray(value.clone().into()),
                "{record} {reply:?}"
            );
            assert_eq!(
                get(&db, &format!("{record}.SEVR")).to_f64(),
                Some(f64::from(severity)),
                "{record} {reply:?}"
            );
        }
    });
}
