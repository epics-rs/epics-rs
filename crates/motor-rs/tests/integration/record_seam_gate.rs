//! motor-rs's half of the record-processing runtime-seam census.
//!
//! The rule and its message live in `record-seam-gate`; this file supplies the
//! root. The device support sits at the top of `src` (`device_support.rs`,
//! `devices.rs`, `device_state.rs`), not in a directory of its own, so the
//! whole crate is the root.
#[test]
fn a_record_support_tail_never_uses_the_ambient_seam() {
    record_seam_gate::assert_no_ambient_seam_in_tree(env!("CARGO_MANIFEST_DIR"), &["src"], &[]);
}
