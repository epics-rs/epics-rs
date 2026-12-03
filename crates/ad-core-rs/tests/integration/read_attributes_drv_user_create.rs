//! A PARAM attribute is resolved through the driver's own drvUserCreate, as
//! C's paramAttribute constructor calls `pDriver->drvUserCreate`
//! (paramAttribute.cpp:65), on the driver's own `read_nd_attributes_file` as
//! on an `NDAttributesFile` write.

use ad_core_rs::attributes::NDAttrValue;
use ad_core_rs::driver::ndarray_driver::NDArrayDriverBase;
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::error::AsynResult;
use asyn_rs::port::{DrvUserInfo, DrvUserRequest, InterfaceMask, PortDriver, PortDriverBase};

/// A driver that creates an Int32 param for any name it is asked for.
struct OnDemand(NDArrayDriverBase);

impl PortDriver for OnDemand {
    fn base(&self) -> &PortDriverBase {
        &self.0.port_base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0.port_base
    }
    fn drv_user_create(&mut self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        let b = &mut self.0.port_base;
        let r = match b.find_param(&req.drv_info) {
            Some(r) => r,
            None => b.create_param(&req.drv_info, asyn_rs::param::ParamType::Int32)?,
        };
        Ok(DrvUserInfo::from_reason(r))
    }
}

const XML: &str =
    r#"<Attributes><Attribute name="Dyn" type="PARAM" source="DYN" datatype="INT"/></Attributes>"#;

/// Loads `xml` on a port running [`OnDemand`] through the driver's own
/// `read_nd_attributes_file`, as a C driver calls readNDAttributesFile; then
/// sets DYN to 7 if it exists and returns whether the load succeeded and
/// what the next request reads for `Dyn`.
fn load_then_read_dyn(port_name: &str, xml: &str) -> (bool, Option<NDAttrValue>) {
    let mut drv = OnDemand(
        NDArrayDriverBase::new(
            port_name,
            1,
            1_000_000,
            ASYN_CANBLOCK,
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        )
        .unwrap(),
    );
    let file = drv.0.params.attributes_file;
    drv.0.port_base.set_string_param(file, 0, xml).unwrap();
    let claim = asyn_rs::registry::PortRegistry::new()
        .claim(port_name)
        .unwrap();
    let (runtime, _actor) = asyn_rs::runtime::port::create_port_runtime(
        &claim,
        drv,
        asyn_rs::runtime::RuntimeConfig::default(),
    )
    .unwrap();
    let port = runtime.port_handle();
    let loaded = port
        .with_driver_blocking(|d: &mut OnDemand| d.0.read_nd_attributes_file().is_ok())
        .unwrap();
    let value = port
        .with_driver_blocking(|d: &mut OnDemand| {
            if let Some(r) = d.0.port_base.find_param("DYN") {
                d.0.port_base.set_int32_param(r, 0, 7).unwrap();
            }
            d.0.update_attributes().get("Dyn").map(|a| a.value.clone())
        })
        .unwrap();
    (loaded, value)
}

#[test]
fn read_nd_attributes_file_resolves_through_the_driver_drv_user_create() {
    let (loaded, value) = load_then_read_dyn("ReadAttrDrvUser", XML);
    assert_eq!(value, Some(NDAttrValue::Int32(7)));
    assert!(loaded);
}

/// C constructs each paramAttribute, its drvUserCreate lookup included,
/// before reading the next attribute, and returns asynError at the first bad
/// one (asynNDArrayDriver.cpp:401-473), so a PARAM attribute before it is
/// looked up and stays loaded.
#[test]
fn a_param_attribute_before_a_bad_one_is_resolved_through_the_driver() {
    let xml = r#"<Attributes>
        <Attribute name="Dyn" type="PARAM" source="DYN" datatype="INT"/>
        <Attribute type="CONST" source="y"/>
    </Attributes>"#;
    let (loaded, value) = load_then_read_dyn("ReadAttrDrvUserBad", xml);
    assert_eq!(value, Some(NDAttrValue::Int32(7)));
    assert!(!loaded);
}
