//! scaler-rs's half of the record-processing runtime-seam census.
//!
//! The rule and its message live in `record-seam-gate`; this file supplies the
//! roots: the scaler record and its device support.
#[test]
fn a_record_support_tail_never_uses_the_ambient_seam() {
    record_seam_gate::assert_no_ambient_seam_in_tree(
        env!("CARGO_MANIFEST_DIR"),
        &["src/records", "src/device_support"],
        &[],
    );
}
