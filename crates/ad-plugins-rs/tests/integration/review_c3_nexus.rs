//! Review of 45c82644ee: a UTF-16 template's tail after the root, against C
//! loadTemplateFile's xmlReadFile (NDFileNexus.cpp:829).
use ad_plugins_rs::file_nexus::parse_nexus_template;

#[test]
fn review_nexus_template_refuses_a_lone_low_surrogate_after_the_root() {
    let lo = b"\xff\xfe<\0N\0X\0r\0o\0o\0t\0/\0>\0\0\xdc";
    assert!(parse_nexus_template(lo).is_err());
}

// The input ends there; libxml2 fails it only in the 90 bytes it converts
// first.
#[test]
fn review_nexus_template_loads_a_high_surrogate_without_low_after_the_root() {
    let hi = b"\xff\xfe<\0N\0X\0r\0o\0o\0t\0/\0>\0\0\xd8x\0";
    assert!(parse_nexus_template(hi).is_ok());
}
