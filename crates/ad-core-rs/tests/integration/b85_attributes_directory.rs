//! An NDAttributesFile that names a directory is an XML syntax error, as in C.
//!
//! C (ADCore 926bb4c8): readNDAttributesFile opens the name with an ifstream
//! (asynNDArrayDriver.cpp:333), which succeeds on a directory, so the
//! NDAttributesFileNotFound branch (:334-339) is not taken; the read (:341)
//! yields no bytes, and xmlReadMemory of an empty buffer returns NULL
//! (ADSupport parser.c:14612-14613, :15515-15517), leaving
//! NDAttributesXMLSyntaxError (:388) and asynError (:389-393). With macros set,
//! the empty buffer fails macExpandString first (:361-384, macCore.c:200).
//! Windows refuses to open a directory, there and in C alike.
#![cfg(unix)]

use ad_core_rs::driver::ndarray_driver::{
    ATTR_STATUS_MACRO_ERROR, ATTR_STATUS_XML_SYNTAX_ERROR, NDArrayDriverBase,
};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::port::InterfaceMask;

/// Load this crate's directory as the attributes file under `macros`.
fn load_directory(macros: &str) -> (bool, i32) {
    let mut drv = NDArrayDriverBase::new(
        "AttrDir",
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
        .set_string_param(file, 0, env!("CARGO_MANIFEST_DIR"))
        .unwrap();
    let loaded = drv.read_nd_attributes_file().is_ok();
    let status = drv
        .port_base
        .get_int32_param(drv.params.attributes_status, 0)
        .unwrap();
    (loaded, status)
}

#[test]
fn a_directory_attributes_file_is_an_xml_syntax_error_as_in_c() {
    assert_eq!(load_directory(""), (false, ATTR_STATUS_XML_SYNTAX_ERROR));
}

#[test]
fn a_directory_attributes_file_with_macros_is_a_macro_error_as_in_c() {
    assert_eq!(load_directory("X=1"), (false, ATTR_STATUS_MACRO_ERROR));
}
