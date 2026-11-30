//! An attributes file that refers to a macro NDAttributesMacros does not
//! define fails the load, as C's does.
//!
//! C (ADCore 926bb4c8): readNDAttributesFile clears the list (asynNDArrayDriver.cpp:326)
//! and expands the file with macExpandString (:363), which returns minus the
//! length when any macro is undefined (epics-base macCore.c:173-174, :220);
//! `done_macros` then sets NDAttributesStatus to NDAttributesMacroError and
//! returns asynError (:379-384) before the file is parsed (:388-389).

use ad_core_rs::driver::ndarray_driver::{ATTR_STATUS_MACRO_ERROR, NDArrayDriverBase};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::port::InterfaceMask;

#[test]
fn an_undefined_attributes_macro_fails_the_load_as_c_mac_expand_string_does() {
    let mut drv = NDArrayDriverBase::new(
        "AttrMacroErr",
        1,
        1_000_000,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .unwrap();
    let (file, macros) = (drv.params.attributes_file, drv.params.attributes_macros);
    drv.port_base.set_string_param(macros, 0, "X=1").unwrap();
    drv.port_base
        .set_string_param(
            file,
            0,
            r#"<Attributes><Attribute name="A" type="CONST" source="$(X)"/><Attribute name="B" type="CONST" source="$(MISSING)"/></Attributes>"#,
        )
        .unwrap();
    let loaded = drv.read_nd_attributes_file().is_ok();
    let status = drv
        .port_base
        .get_int32_param(drv.params.attributes_status, 0)
        .unwrap();
    assert_eq!(
        (loaded, status, drv.attributes().len()),
        (false, ATTR_STATUS_MACRO_ERROR, 0)
    );
}
