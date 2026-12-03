//! epics-pva-rs's half of the record-processing runtime-seam census.
//!
//! The rule and its message live in `record-seam-gate`; this file supplies the
//! root. A pva link is opened, read and written from the processing of the
//! record that owns it, on whichever thread processes it, so `src/pvalink` is
//! record-processing code. The protocol server and client outside it run on
//! the runtime that started them and are not in scope.
#[test]
fn a_record_support_tail_never_uses_the_ambient_seam() {
    record_seam_gate::assert_no_ambient_seam_in_tree(
        env!("CARGO_MANIFEST_DIR"),
        &["src/pvalink"],
        &[],
    );
}
