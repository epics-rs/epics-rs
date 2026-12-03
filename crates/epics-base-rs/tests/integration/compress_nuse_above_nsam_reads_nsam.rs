//! A compress whose NUSE exceeds NSAM reads as its full NSAM ring.
//!
//! C `get_array_info` (`compressRecord.c:409-431`) hands back
//! `*no_elements = nuse`, and `dbGet` cuts the request to it
//! (`dbAccess.c:996-998`), a request no wider than the `cvt_dbaddr` NSAM, so
//! a read never exceeds NSAM. NUSE is a public field the record does not
//! write above NSAM, but a store to it can: FIFO's `off + nsam - nuse` then
//! underflowed, and LIFO served NUSE samples out of an NSAM ring.

use epics_base_rs::server::record::Record;
use epics_base_rs::server::records::compress::CompressRecord;
use epics_base_rs::types::EpicsValue;

/// A full 4-sample Circular Buffer (`alg` 4) holding 1..=4, then NUSE 9.
fn overfull(balg: i16) -> CompressRecord {
    let mut r = CompressRecord::new(4, 4);
    r.balg = balg;
    for v in 1..=4 {
        r.push_value(f64::from(v));
    }
    r.nuse = 9;
    r
}

fn val(r: &CompressRecord) -> Vec<f64> {
    match r.get_field("VAL") {
        Some(EpicsValue::DoubleArray(v)) => v.to_vec(),
        other => panic!("VAL reads as {other:?}"),
    }
}

#[test]
fn fifo_reads_the_full_ring_oldest_first() {
    assert_eq!(val(&overfull(0)), [1.0, 2.0, 3.0, 4.0]);
}

#[test]
fn lifo_reads_the_full_ring_newest_first() {
    assert_eq!(val(&overfull(1)), [4.0, 3.0, 2.0, 1.0]);
}
