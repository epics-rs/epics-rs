//! A source the driver's drvUserCreate refuses prints C's paramAttribute
//! ERROR line (paramAttribute.cpp:65-69) on the global trace, as C's static
//! asynUser on no port does (:26-30, :50). That trace is the process's, so
//! each test runs in a process of its own.

use std::sync::{Arc, Mutex};

use ad_core_rs::driver::ndarray_driver::NDArrayDriverBase;
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase};
use asyn_rs::services::PortServices;
use asyn_rs::trace::{TraceFile, TraceMask};
use asyn_rs::user::AsynUser;

struct Plain(NDArrayDriverBase);

impl PortDriver for Plain {
    fn base(&self) -> &PortDriverBase {
        &self.0.port_base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0.port_base
    }
}

const XML: &str = r#"<Attributes><Attribute name="Gone" type="PARAM" source="NOSUCH" datatype="INT"/></Attributes>"#;

/// The trace after `xmls` are written as NDAttributesFile in one driver call,
/// as the record's writeOctet makes each, and the port has run what they left.
fn errors_after(port_name: &str, xmls: &'static [&'static str]) -> String {
    let log = std::env::temp_dir().join(format!("{port_name}_{}.log", std::process::id()));
    let services = PortServices::global();
    let trace = services.trace();
    trace.set_trace_file(
        None,
        TraceFile::File(Arc::new(Mutex::new(std::fs::File::create(&log).unwrap()))),
    );
    trace.set_trace_mask(None, TraceMask::ERROR);

    let drv = Plain(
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
    port.with_driver_blocking(move |d: &mut Plain| {
        for xml in xmls {
            let _ = d.0.write_octet(&AsynUser::new(file), xml.as_bytes());
        }
    })
    .unwrap();
    // By this reply, any step the writes left for the port has run.
    port.with_driver_blocking(|_: &mut Plain| ()).unwrap();

    let text = std::fs::read_to_string(&log).unwrap();
    std::fs::remove_file(&log).ok();
    text
}

#[test]
fn an_unknown_param_attribute_source_prints_c_param_attribute_error() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let text = errors_after("ParamAttrError", &[XML]);
    assert!(
        text.contains("paramAttribute:paramAttribute: ERROR, cannot find parameter NOSUCH"),
        "{text:?}"
    );
}

/// C's constructors print as each file is read (paramAttribute.cpp:65-69),
/// so two loads in one call print each list's refused names once.
#[test]
fn two_loads_in_one_driver_call_print_each_list_refused_names_once() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const FIRST: &str = r#"<Attributes><Attribute name="A" type="PARAM" source="NOSUCH_A" datatype="INT"/></Attributes>"#;
    const SECOND: &str = r#"<Attributes><Attribute name="B" type="PARAM" source="NOSUCH_B" datatype="INT"/></Attributes>"#;
    let text = errors_after("ParamAttrTwice", &[FIRST, SECOND]);
    let count = |name: &str| {
        text.matches(&format!(
            "paramAttribute:paramAttribute: ERROR, cannot find parameter {name}\n"
        ))
        .count()
    };
    assert_eq!((count("NOSUCH_A"), count("NOSUCH_B")), (1, 1), "{text:?}");
}

/// C constructs each paramAttribute, its lookup included, before reading the
/// next attribute and returns asynError at the first bad one
/// (asynNDArrayDriver.cpp:401-473), so a refused source before it prints.
#[test]
fn a_refused_param_attribute_before_a_bad_one_prints() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    const XML: &str = r#"<Attributes>
        <Attribute name="Gone" type="PARAM" source="NOSUCH_EARLY" datatype="INT"/>
        <Attribute type="CONST" source="y"/>
    </Attributes>"#;
    let text = errors_after("ParamAttrBeforeBad", &[XML]);
    assert!(
        text.contains("paramAttribute:paramAttribute: ERROR, cannot find parameter NOSUCH_EARLY\n"),
        "{text:?}"
    );
}
