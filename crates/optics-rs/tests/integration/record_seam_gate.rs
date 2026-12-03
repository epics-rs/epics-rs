//! optics-rs's half of the record-processing runtime-seam census.
//!
//! The rule and its message live in `record-seam-gate`; this file supplies the
//! root and the exemptions, which are the part that is this crate's own.
//!
//! The whole crate is the root, less the two drivers below.
const EXEMPT: &[(&str, &str)] = &[
    (
        "src/drivers/qxbpm.rs",
        "the poll loop is a long-lived task the port's config command spawns \
         on the IOC's runtime through `bridge().spawn`, and it stays there",
    ),
    (
        "src/drivers/hsc.rs",
        "the poll loop is a long-lived task the port's config command spawns \
         on the IOC's runtime through `bridge().spawn`, and it stays there",
    ),
];

#[test]
fn a_record_support_tail_never_uses_the_ambient_seam() {
    record_seam_gate::assert_no_ambient_seam_in_tree(env!("CARGO_MANIFEST_DIR"), &["src"], EXEMPT);
}
