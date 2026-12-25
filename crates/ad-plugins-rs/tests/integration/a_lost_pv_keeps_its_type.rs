//! A file opened while an `EPICS_PV` attribute's PV is gone defines the
//! attribute by the type the PV connected with, as C's PVAttribute keeps it
//! (PVAttribute.cpp:217-281), so the values after the reconnect are stored as
//! they are. A PV that never connected has no type. A NeXus dataset is
//! written once, at the open, so a lost PV's is left out: its 0 would read as
//! measured.
#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

use ad_core_rs::attributes::{NDAttrValue, NDAttributeList};
use ad_core_rs::driver::ndarray_driver::NDArrayDriverBase;
use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::plugin::file_base::{NDFileOpenMode, NDFileWriter};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use ad_plugins_rs::file_hdf5::Hdf5Writer;
use ad_plugins_rs::file_netcdf::NetcdfWriter;
use ad_plugins_rs::file_nexus::NexusWriter;
use asyn_rs::port::InterfaceMask;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::EpicsValue;
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use epics_ca_rs::server::blocking_serving::BlockingCaServing;
use epics_ca_rs::server::stats::ServerStats;
use fact_budget::FACT_BUDGET;
use rust_hdf5::H5File;

/// Each PV before the outage and after it: `Retyped` is back as a LONG.
fn pvs() -> [(&'static str, EpicsValue, EpicsValue); 4] {
    let text = |s: &str| EpicsValue::String(s.into());
    [
        (
            "Double",
            EpicsValue::Double(1.5),
            EpicsValue::Double(1000.5),
        ),
        ("Long", EpicsValue::Long(7), EpicsValue::Long(70_000)),
        ("Text", text("before"), text("after")),
        ("Retyped", EpicsValue::Double(1.5), EpicsValue::Long(3)),
    ]
}

/// The driver's attributes once those of [`pvs`] are all `connected`, or none
/// is. The budget covers the client's re-search after an outage.
async fn attributes(drv: &mut NDArrayDriverBase, connected: bool) -> NDAttributeList {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        let list = drv.update_attributes();
        let done = pvs().iter().all(|(name, ..)| {
            let attr = list.get(name).expect("the attribute is loaded");
            (attr.value != NDAttrValue::Undefined) == connected
        });
        if done {
            return list;
        }
        assert!(Instant::now() < deadline, "not all {connected}: {list:?}");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

fn frame(attributes: &NDAttributeList) -> Arc<NDArray> {
    let mut array = NDArray::new(vec![NDDimension::new(4)], NDDataType::UInt8);
    array.attributes.copy_from(attributes);
    Arc::new(array)
}

// RTEMS-EXEC-MODEL-ALLOW(1): its CA server is the reactor-free RSRV, and its
// reactor is `#[tokio::test]`'s own, which the exec backend does not remove.
#[tokio::test]
async fn a_file_opened_during_the_outage_stores_the_values_after_it() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let pv = |name: &str| format!("ADLOST:{name}");
    let mut served = IocBuilder::new();
    for (name, before, _) in pvs() {
        served = served.pv(&pv(name), before);
    }
    let (far, _) = served.build_served().await.expect("build the database");
    let _server = BlockingCaServing::start(port, 0, far.clone(), Arc::new(ServerStats::default()))
        .expect("serve CA");

    let reactor = epics_base_rs::runtime::task::Reactor::current().expect("test runtime");
    let ioc = IocBuilder::new()
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        .db_string("", &HashMap::new())
        .expect("load the database")
        .build_ioc()
        .await
        .expect("iocBuild");
    let _db = Arc::clone(ioc.database());
    assert!(ioc.run().await, "iocRun");

    let mut drv = NDArrayDriverBase::new(
        "ADLOST",
        1,
        1 << 20,
        ASYN_CANBLOCK,
        InterfaceMask::NONE,
        InterfaceMask::NONE,
    )
    .expect("driver");
    let sources: String = pvs()
        .iter()
        .map(|(name, ..)| *name)
        .chain(["Never"])
        .map(|name| {
            let source = pv(name);
            format!("<Attribute name=\"{name}\" type=\"EPICS_PV\" source=\"{source}\"/>")
        })
        .collect();
    drv.port_base
        .set_string_param(
            drv.params.attributes_file,
            0,
            format!("<Attributes>{sources}</Attributes>"),
        )
        .expect("set NDAttributesFile");
    drv.read_nd_attributes_file().expect("the attributes load");

    attributes(&mut drv, true).await;
    for (name, ..) in pvs() {
        far.remove_simple_pv(&pv(name)).await.expect("it is served");
    }
    let lost = frame(&attributes(&mut drv, false).await);

    let mut nexus = NexusWriter::new();
    assert!(nexus.load_template(
        r#"<NXroot><NXentry name="entry"><NXdata name="data">
             <Double type="ND_ATTR" source="Double"/>
             <Long type="ND_ATTR" source="Long"/>
             <frames type="pArray"/>
           </NXdata></NXentry></NXroot>"#
    ));
    let dir = tempfile::tempdir().unwrap();
    let mut files: [(_, Box<dyn NDFileWriter>); 3] = [
        (dir.path().join("a.h5"), Box::new(Hdf5Writer::new())),
        (dir.path().join("a.nc"), Box::new(NetcdfWriter::new())),
        (dir.path().join("a.nxs"), Box::new(nexus)),
    ];
    for (path, writer) in &mut files {
        let mode = NDFileOpenMode::WRITE | NDFileOpenMode::MULTIPLE;
        writer.set_num_capture(2);
        writer.open_file(path, mode, &lost).expect("open");
        writer.write_file(&lost).expect("the frame of the outage");
    }

    for (name, _, after) in pvs() {
        far.add_pv(&pv(name), after).await.expect("serve it again");
    }
    let back = frame(&attributes(&mut drv, true).await);
    for (_, writer) in &mut files {
        writer.write_file(&back).expect("the frame after it");
        writer.close_file().expect("close");
    }

    let [hdf5, netcdf, nexus] = files.map(|(path, _)| path);
    hdf5_file(&hdf5);
    netcdf_file(&netcdf);
    nexus_file(&nexus);
}

/// `[NaN, after]`.
fn lost_then(values: Vec<f64>, after: f64) {
    assert!(values.len() == 2 && values[0].is_nan(), "{values:?}");
    assert_eq!(values[1], after);
}

fn hdf5_file(path: &Path) {
    let file = H5File::open(path).unwrap();
    let dataset = |name: &str| {
        file.dataset(&format!("entry/instrument/NDAttributes/{name}"))
            .unwrap()
    };
    lost_then(dataset("Double").read_raw().unwrap(), 1000.5);
    lost_then(dataset("Retyped").read_raw().unwrap(), 3.0);
    assert_eq!(dataset("Long").read_raw::<i32>().unwrap(), [0, 70_000]);
    assert_eq!(dataset("Text").read_strings().unwrap(), ["", "after"]);
    let never: Vec<f32> = dataset("Never").read_raw().unwrap();
    assert!(never.len() == 2 && never.iter().all(|v| v.is_nan()));
}

fn netcdf_file(path: &Path) {
    let file = H5File::open(path).unwrap();
    let variable = |name: &str| file.dataset(&format!("Attr_{name}")).unwrap();
    lost_then(variable("Double").read_raw().unwrap(), 1000.5);
    lost_then(variable("Retyped").read_raw().unwrap(), 3.0);
    assert_eq!(variable("Long").read_raw::<i32>().unwrap(), [0, 70_000]);
    assert_eq!(variable("Text").shape().unwrap(), [2, 256]);
    assert_eq!(variable("Never").read_raw::<i8>().unwrap(), [0, 0]);
    for (name, data_type) in [
        ("Double", "Float64"),
        ("Retyped", "Float64"),
        ("Long", "Int32"),
        ("Text", "String"),
        ("Never", "Undefined"),
    ] {
        let text = file.attr(&format!("Attr_{name}_DataType")).unwrap();
        assert_eq!(text.read_string().unwrap(), data_type, "{name}");
    }
}

fn nexus_file(path: &Path) {
    let data = H5File::open(path).unwrap().root_group();
    let data = data.group("entry").unwrap().group("data").unwrap();
    assert_eq!(data.dataset_names().unwrap(), ["frames"]);
}
