//! epics-seq-rs's half of the record-processing runtime-seam census.
//!
//! The rule and its message live in `record-seam-gate`; this file supplies the
//! root. A program's actions run on its state-set threads, which have no
//! tokio runtime, and its pv callbacks on whichever thread delivers them, so
//! the whole crate is the root.
#[test]
fn a_record_support_tail_never_uses_the_ambient_seam() {
    record_seam_gate::assert_no_ambient_seam_in_tree(env!("CARGO_MANIFEST_DIR"), &["src"], &[]);
}
