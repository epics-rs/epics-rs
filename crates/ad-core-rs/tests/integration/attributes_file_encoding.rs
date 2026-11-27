//! An attributes file is read as bytes (asynNDArrayDriver.cpp:341-342) and
//! goes to the XML reader as `xmlReadMemory` gets it (:389), which picks the
//! encoding from the BOM or the declaration.

use ad_core_rs::attributes::NDAttrValue;
use ad_core_rs::driver::ndarray_driver::{ATTR_STATUS_XML_SYNTAX_ERROR, NDArrayDriverBase};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::port::InterfaceMask;

/// Load `bytes` as the attributes file of a fresh driver, with `macros` as
/// NDAttributesMacros: the load's result, NDAttributesStatus, and the value
/// of attribute `C`.
fn load(name: &str, bytes: &[u8], macros: &str) -> (bool, i32, Option<NDAttrValue>) {
    let path = std::env::temp_dir().join(format!("{name}_{}.xml", std::process::id()));
    std::fs::write(&path, bytes).unwrap();
    let mut drv = NDArrayDriverBase::new(
        name,
        1,
        1_000_000,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .unwrap();
    let (file, macro_param) = (drv.params.attributes_file, drv.params.attributes_macros);
    drv.port_base
        .set_string_param(macro_param, 0, macros)
        .unwrap();
    drv.port_base
        .set_string_param(file, 0, path.to_str().unwrap())
        .unwrap();
    let loaded = drv.read_nd_attributes_file().is_ok();
    std::fs::remove_file(&path).ok();
    let status = drv
        .port_base
        .get_int32_param(drv.params.attributes_status, 0)
        .unwrap();
    let value = drv.attributes().get("C").map(|a| a.value.clone());
    (loaded, status, value)
}

const DOC: &str =
    r#"<Attributes><Attribute name="C" type="CONST" source="x" datatype="STRING"/></Attributes>"#;

fn utf16le(doc: &str) -> Vec<u8> {
    let mut bytes = vec![0xFF, 0xFE];
    for u in doc.encode_utf16() {
        bytes.extend(u.to_le_bytes());
    }
    bytes
}

#[test]
fn a_utf16_attributes_file_loads_as_c_xml_read_memory_does() {
    assert_eq!(
        load("AttrEncU", &utf16le(DOC), ""),
        (true, 0, Some(NDAttrValue::String("x".into())))
    );
}

#[test]
fn an_iso_8859_1_attributes_file_loads_as_c_xml_read_memory_does() {
    let mut bytes = br#"<?xml version="1.0" encoding="ISO-8859-1"?><Attributes><Attribute name="C" type="CONST" source="caf"#.to_vec();
    bytes.push(0xE9); // é in ISO-8859-1
    bytes.extend(br#"" datatype="STRING"/></Attributes>"#);
    assert_eq!(
        load("AttrEncL", &bytes, ""),
        (true, 0, Some(NDAttrValue::String("caf\u{e9}".into())))
    );
}

/// With macros, `macExpandString` reads `buffer.c_str()` (:363) and the
/// expansion replaces the buffer (:378): what follows a NUL is neither
/// expanded nor parsed.
#[test]
fn the_macro_pass_reads_the_file_up_to_its_first_nul() {
    let mut bytes =
        br#"<Attributes><Attribute name="C" type="CONST" source="$(V)" datatype="STRING"/></Attributes>"#
            .to_vec();
    bytes.extend(b"\0$(UNDEFINED)");
    assert_eq!(
        load("AttrEncN", &bytes, "V=y"),
        (true, 0, Some(NDAttrValue::String("y".into())))
    );
    // A UTF-16 file's c_str() ends inside its first character.
    assert_eq!(
        load("AttrEncM", &utf16le(DOC), "V=y"),
        (false, ATTR_STATUS_XML_SYNTAX_ERROR, None)
    );
}
