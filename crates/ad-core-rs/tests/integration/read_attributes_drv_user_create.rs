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

#[test]
fn read_nd_attributes_file_resolves_through_the_driver_drv_user_create() {
    let mut drv = OnDemand(
        NDArrayDriverBase::new(
            "ReadAttrDrvUser",
            1,
            1_000_000,
            ASYN_CANBLOCK,
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        )
        .unwrap(),
    );
    let file = drv.0.params.attributes_file;
    drv.0.port_base.set_string_param(file, 0, XML).unwrap();
    let claim = asyn_rs::registry::PortRegistry::new()
        .claim("ReadAttrDrvUser")
        .unwrap();
    let (runtime, _actor) = asyn_rs::runtime::port::create_port_runtime(
        &claim,
        drv,
        asyn_rs::runtime::RuntimeConfig::default(),
    )
    .unwrap();
    let port = runtime.port_handle();
    // The driver reads its own attributes file, as a C driver calls
    // readNDAttributesFile; the next request sees what that load resolved.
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
    assert_eq!(value, Some(NDAttrValue::Int32(7)));
    assert!(loaded);
}
