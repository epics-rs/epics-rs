//! `EPICS_PV` attributes reach a written NDArray.
//!
//! `EpicsPvAttributeSource` evaluates whatever a CA monitor last wrote into
//! its `LiveValueCell`, and `spawn_ca_monitor` is that writer. C++
//! `PVAttribute` monitors on a context of the IOC's own database, which
//! `dbCaLinkInit` installed as libca's default service (dbContext.cpp:59-66),
//! so no driver hands it a client: names the IOC serves resolve in-process,
//! the rest over CA.
//!
//! Needs the `ioc` feature — without it there is no CA context to build a
//! feeder from, and the file is compiled away.
#![cfg_attr(exec_backend, allow(unused_imports))]
// This file's other cases build no CA server; only the one gated below
// builds one, which the reactor-free
// `exec_backend` — selected on a host build by
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, and unconditionally on RTEMS
// — does not have. Gated per item rather than per file so the
// record-layer cases keep compiling in that configuration.
#![cfg(feature = "ioc")]

use asyn_rs::port::InterfaceMask;
use std::sync::Arc;
use std::time::{Duration, Instant};

use ad_core_rs::attributes::{NDAttrValue, NDAttributeSource};
use ad_core_rs::driver::ndarray_driver::{ATTR_STATUS_OK, NDArrayDriverBase};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use epics_base_rs::server::records::ai::AiRecord;
use epics_ca_rs::EpicsValue;
#[cfg(tokio_backend)]
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;

const PV: &str = "ADATTR:Temp";
#[cfg(tokio_backend)]
const PREC_PV: &str = "ADATTR:Prec";

fn attributes_xml() -> String {
    format!(
        "<Attributes><Attribute name=\"Temp\" type=\"EPICS_PV\" source=\"{PV}\" \
         dbrtype=\"DBR_DOUBLE\"/></Attributes>"
    )
}

fn load_attributes(drv: &mut NDArrayDriverBase, xml: &str) -> Result<(), ()> {
    drv.port_base
        .set_string_param(drv.params.attributes_file, 0, xml)
        .expect("set NDAttributesFile");
    drv.read_nd_attributes_file().map_err(|_| ())
}

fn attribute_value(drv: &NDArrayDriverBase, name: &str) -> NDAttrValue {
    drv.attributes()
        .get(name)
        .expect("the attribute is loaded")
        .epics_pv_source()
        .expect("it is an EPICS_PV attribute")
        .evaluate()
}

fn status(drv: &NDArrayDriverBase) -> i32 {
    drv.port_base
        .get_int32_param(drv.params.attributes_status, 0)
        .expect("NDAttributesStatus")
}

/// What `port` traces from now on goes to the file returned.
fn traced(port: &str) -> std::path::PathBuf {
    let log = std::env::temp_dir().join(format!("{port}-{}", std::process::id()));
    let file = std::fs::File::create(&log).unwrap();
    let file = asyn_rs::trace::TraceFile::File(Arc::new(std::sync::Mutex::new(file)));
    let services = asyn_rs::services::PortServices::global();
    services.trace().set_trace_file(Some(port), file);
    log
}

fn take_log(log: std::path::PathBuf) -> String {
    let text = std::fs::read_to_string(&log).unwrap();
    std::fs::remove_file(&log).unwrap();
    text
}

/// Outside an IOC the attribute waits for one, undefined, and the file is OK
/// as in C; the port names the attribute.
#[test]
fn an_epics_pv_attribute_outside_an_ioc_waits_and_is_named() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let mut drv = NDArrayDriverBase::new(
        "ADATTR_NOCLIENT",
        1,
        1 << 20,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .expect("driver");
    let log = traced("ADATTR_NOCLIENT");
    load_attributes(&mut drv, &attributes_xml()).expect("the file is loaded");
    assert_eq!(status(&drv), ATTR_STATUS_OK);
    assert_eq!(attribute_value(&drv, "Temp"), NDAttrValue::Undefined);
    let text = take_log(log);
    assert!(
        text.contains("EPICS_PV attribute(s) Temp are undefined until iocInit"),
        "{text}"
    );
}

/// A name another IOC serves is monitored over CA.
#[cfg(tokio_backend)]
#[tokio::test]
async fn an_epics_pv_attribute_is_fed_from_another_ioc() {
    let Some([port]) = crate::ioc_ca_context::rerun_serving_ca() else {
        return;
    };
    let mut prec3 = AiRecord::new(42.5);
    prec3.prec = 3;
    let server = CaServer::builder()
        .port(port)
        .tcp_port(0)
        .record(PV, AiRecord::new(42.5))
        .record(PREC_PV, prec3)
        .build()
        .await
        .expect("build CA server");
    tokio::spawn(async move { server.run().await });

    let _ioc = crate::ioc_ca_context::ioc("").await;

    let mut drv = NDArrayDriverBase::new(
        "ADATTR_FED",
        1,
        1 << 20,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .expect("driver");

    // C asks the IOC for DBR_STRING (PVAttribute.cpp:294), which renders the
    // ai at its PREC.
    let xml = format!(
        "<Attributes><Attribute name=\"Temp\" type=\"EPICS_PV\" source=\"{PV}\" \
         dbrtype=\"DBR_DOUBLE\"/><Attribute name=\"Text\" type=\"EPICS_PV\" \
         source=\"{PREC_PV}\" dbrtype=\"DBR_STRING\"/></Attributes>"
    );
    load_attributes(&mut drv, &xml).expect("a fed EPICS_PV attribute loads clean");
    assert_eq!(status(&drv), ATTR_STATUS_OK);

    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        match attribute_value(&drv, "Temp") {
            NDAttrValue::Float64(v) => {
                assert!((v - 42.5).abs() < 1e-9, "monitored value was {v}");
                break;
            }
            other => {
                assert!(
                    Instant::now() < deadline,
                    "the EPICS_PV attribute never left {other:?}"
                );
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        }
    }
    loop {
        match attribute_value(&drv, "Text") {
            NDAttrValue::String(text) => {
                assert_eq!(text, "42.500");
                break;
            }
            other => {
                assert!(
                    Instant::now() < deadline,
                    "the EPICS_PV attribute never left {other:?}"
                );
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
        }
    }
}

/// A name the IOC itself serves is monitored in-process, with no CA server
/// anywhere: the dispatched defect, where nothing fed the attribute at all.
// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — ran and passed on the
// exec backend (`EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p
// ad-core-rs --features ioc`); it has no CA server, and its reactor is
// `#[tokio::test]`'s own, which the backend does not remove.
#[tokio::test]
async fn an_epics_pv_attribute_is_fed_from_its_own_ioc() {
    let db = crate::ioc_ca_context::ioc(&format!(
        "record(ao, \"{PV}\") {{ field(VAL, \"7.25\") }}\n"
    ))
    .await;
    let mut drv = NDArrayDriverBase::new(
        "ADATTR_LOCAL",
        1,
        1 << 20,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .expect("driver");
    let log = traced("ADATTR_LOCAL");
    load_attributes(&mut drv, &attributes_xml()).expect("a fed EPICS_PV attribute loads clean");
    assert_eq!(status(&drv), ATTR_STATUS_OK);
    assert_eq!(take_log(log), "");

    temp_reaches(&drv, 7.25).await;
    db.put_pv_and_post(PV, EpicsValue::Double(8.5))
        .await
        .expect("put the served PV");
    temp_reaches(&drv, 8.5).await;
}

async fn temp_reaches(drv: &NDArrayDriverBase, want: f64) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        let got = attribute_value(drv, "Temp");
        if got == NDAttrValue::Float64(want) {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "the EPICS_PV attribute never reached {want}: {got:?}"
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}
