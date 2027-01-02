//! An attributes file loaded before the IOC's `dbCaLinkInit`, or by the
//! build itself, has its `EPICS_PV` attributes monitored once the IOC is
//! built: C's `PVAttribute` makes its channel at the load
//! (PVAttribute.cpp:47-51), and libca connects it whenever it can.
//!
//! Needs the `ioc` feature.
#![cfg(feature = "ioc")]

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use ad_core_rs::attributes::NDAttrValue;
use ad_core_rs::driver::ndarray_driver::{ATTR_STATUS_OK, NDArrayDriverBase};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::{RuntimeConfig, port::create_port_runtime};
use epics_base_rs::runtime::task::{Reactor, sleep};
use epics_base_rs::server::autosave::backup::BackupConfig;
use epics_base_rs::server::autosave::save_set::{SaveSetConfig, SaveStrategy};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{IocApplication, IocInitDecision, RunOutcome, ServerInitArgs};
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::{install_calink_resolver, register_calink_commands};
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;

struct Cam(NDArrayDriverBase);

impl PortDriver for Cam {
    fn base(&self) -> &PortDriverBase {
        &self.0.port_base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0.port_base
    }
}

/// The port `CAM`, as `simDetectorConfig` makes it ahead of the script's use.
fn cam() -> PortHandle {
    let none = InterfaceMask::NONE;
    let drv = NDArrayDriverBase::new("CAM", 1, 1 << 20, ASYN_CANBLOCK, none, none).unwrap();
    let claim = asyn_rs::registry::claim_port("CAM").unwrap();
    let (runtime, _actor) =
        create_port_runtime(&claim, Cam(drv), RuntimeConfig::default()).unwrap();
    let port = runtime.port_handle().clone();
    claim
        .publish(port.clone(), &asyn_rs::registry::open_owner())
        .unwrap();
    port
}

/// The value of attribute `name`, and `NDAttributesStatus`.
fn attribute(cam: &PortHandle, name: &'static str) -> (Option<NDAttrValue>, i32) {
    cam.with_driver_blocking(move |d: &mut Cam| {
        let value = d.0.update_attributes().get(name).map(|a| a.value.clone());
        let status = d.0.params.attributes_status;
        (value, d.0.port_base.get_int32_param(status, 0).unwrap())
    })
    .unwrap()
}

async fn reaches(cam: &PortHandle, name: &'static str, want: f64) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        let (value, status) = attribute(cam, name);
        if value == Some(NDAttrValue::Float64(want)) {
            assert_eq!(status, ATTR_STATUS_OK);
            return;
        }
        assert!(
            Instant::now() < deadline,
            "{name} is still {value:?}, NDAttributesStatus {status}"
        );
        sleep(Duration::from_millis(5)).await;
    }
}

/// A directory of the test's own, gone with it.
struct Dir(PathBuf);

impl Dir {
    fn new(test: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("{test}-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    /// The path of the file written, as a script can quote it.
    fn write(&self, name: &str, text: &str) -> String {
        let path = self.0.join(name);
        std::fs::write(&path, text).unwrap();
        path.to_str().unwrap().replace('\\', "/")
    }

    /// An attributes file of one `EPICS_PV` attribute, `name` of `pv`.
    fn attributes(&self, name: &str, pv: &str) -> String {
        let xml = format!(
            r#"<Attributes><Attribute name="{name}" type="EPICS_PV" source="{pv}"
               dbrtype="DBR_DOUBLE"/></Attributes>"#
        );
        self.write(&format!("{name}.xml"), &xml)
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// Boots an IOC of `db` with the port `CAM`: `script` runs ahead of iocInit,
/// `saved` is restored during it, and `body` once it is up.
async fn boot<Fut>(
    dir: &Dir,
    db: &str,
    script: &str,
    saved: &str,
    body: impl FnOnce() -> Fut + Send + 'static,
) where
    Fut: Future<Output = ()> + Send + 'static,
{
    let db = dir.write("ioc.db", db);
    let script = format!(
        "dbLoadRecords(\"{db}\")\n\
         asynOctetConnect(\"file\", \"CAM\", 0, 1, 256, \"ND_ATTRIBUTES_FILE\")\n{script}"
    );
    let set = SaveSetConfig {
        name: "auto".into(),
        save_path: Path::new(&dir.write("auto.sav", &format!("# saved\n{saved}<END>\n"))).into(),
        request_file: None,
        request_pvs: Vec::new(),
        backup: BackupConfig { enable_savb: false },
        macros: HashMap::new(),
        macro_string: None,
        search_paths: Vec::new(),
    };
    let reactor = Reactor::current().expect("test runtime");
    let app = IocApplication::new()
        .startup_script(&dir.write("st.cmd", &script))
        .autosave(set, SaveStrategy::Manual)
        .register_link_type("ca", move |db| async move {
            register_calink_commands(install_calink_resolver(&db, reactor).await)
        })
        // C's `-S`: no prompt, so a test's stdin EOF cannot end the IOC
        // under the body.
        .before_ioc_init(|| IocInitDecision::run(false));
    let outcome = asyn_rs::adapter::register_asyn_device_support(app)
        .run_outcome(move |_| async move {
            body().await;
            Ok(())
        })
        .await
        .expect("IOC run");
    assert_eq!(outcome, RunOutcome::Served);
}

/// Another IOC with `pvs`, and the names it was searched for and has not.
async fn other_ioc(port: u16, pvs: &[(&str, f64)]) -> (RsrvServing, Arc<Mutex<Vec<String>>>) {
    let other = Arc::new(PvDatabase::new());
    for (name, value) in pvs {
        let value = EpicsValue::Double(*value);
        other.add_pv(name, value).await.unwrap();
    }
    let missed = Arc::new(Mutex::new(Vec::new()));
    let names = missed.clone();
    other
        .set_search_resolver(Arc::new(move |name, _, _| {
            names.lock().unwrap().push(name.to_string());
            Box::pin(async { false })
        }))
        .await;
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    let serving = RsrvServing::start(other, sockets, None, None)
        .await
        .expect("the other IOC's CA server");
    (serving, missed)
}

/// Written by the startup script: another IOC's PV is monitored, and one of
/// the IOC's own gives the value iocInit left it, not the one before.
#[epics_base_rs::epics_test]
async fn a_file_loaded_by_the_startup_script_is_fed_after_ioc_init() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search);
    let Some([port]) = held else {
        return;
    };
    let _other = other_ioc(port, &[("OTHER:X", 4.0)]).await;
    let dir = Dir::new("attributes_by_script");
    let xml = r#"<Attributes>
        <Attribute name="Other" type="EPICS_PV" source="OTHER:X" dbrtype="DBR_DOUBLE"/>
        <Attribute name="Own" type="EPICS_PV" source="OWN:X" dbrtype="DBR_DOUBLE"/>
        </Attributes>"#;
    let file = dir.write("both.xml", xml);
    let cam = cam();
    let seen = cam.clone();
    let body = move || async move {
        reaches(&seen, "Other", 4.0).await;
        reaches(&seen, "Own", 7.0).await;
    };
    boot(
        &dir,
        r#"record(ao, "OWN:X") { field(VAL, "3") }"#,
        &format!("asynOctetWrite(\"file\", \"{file}\")\n"),
        "OWN:X 7\n",
        body,
    )
    .await;
}

/// Restored by autosave: `NDAttributesFile` is written by its PINI
/// processing, inside iocInit.
#[epics_base_rs::epics_test]
async fn a_file_autosave_restores_is_fed_after_ioc_init() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search);
    let Some([port]) = held else {
        return;
    };
    let _other = other_ioc(port, &[("OTHER:X", 4.0)]).await;
    let dir = Dir::new("attributes_by_autosave");
    let file = dir.attributes("Other", "OTHER:X");
    let codes: Vec<_> = file.bytes().map(|b| format!("\"{b}\"")).collect();
    let cam = cam();
    let seen = cam.clone();
    boot(
        &dir,
        r#"record(waveform, "CAM:NDAttributesFile") {
            field(PINI, "YES") field(DTYP, "asynOctetWrite")
            field(INP, "@asyn(CAM,0,1)ND_ATTRIBUTES_FILE")
            field(FTVL, "CHAR") field(NELM, "256") }"#,
        "",
        &format!("CAM:NDAttributesFile @array@ {{ {} }}\n", codes.join(" ")),
        move || async move { reaches(&seen, "Other", 4.0).await },
    )
    .await;
}

/// A second file takes the first one's place before the client comes: the
/// first one's PV is not even searched for.
#[epics_base_rs::epics_test]
async fn a_file_replaced_before_ioc_init_starts_no_monitor() {
    let held = named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search);
    let Some([port]) = held else {
        return;
    };
    let (_other, missed) = other_ioc(port, &[("OTHER:X", 4.0)]).await;
    let dir = Dir::new("attributes_replaced");
    let [old, new, last] = [("Old", "OLD:X"), ("New", "OTHER:X"), ("Last", "LAST:X")]
        .map(|(name, pv)| dir.attributes(name, pv));
    let cam = cam();
    let seen = cam.clone();
    let body = move || async move {
        reaches(&seen, "New", 4.0).await;
        assert_eq!(attribute(&seen, "Old").0, None);
        // The search for a name asked for later has arrived: so would the
        // first file's have.
        let file = seen.with_driver_blocking(move |d: &mut Cam| {
            let param = d.0.params.attributes_file;
            d.0.port_base.set_string_param(param, 0, last).unwrap();
            d.0.read_nd_attributes_file()
        });
        file.unwrap().unwrap();
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while !missed.lock().unwrap().iter().any(|name| name == "LAST:X") {
            assert!(Instant::now() < deadline, "LAST:X was not searched for");
            sleep(Duration::from_millis(5)).await;
        }
        let missed = missed.lock().unwrap();
        assert!(!missed.iter().any(|name| name == "OLD:X"), "{missed:?}");
    };
    let script = [old, new].map(|file| format!("asynOctetWrite(\"file\", \"{file}\")\n"));
    boot(&dir, "", &script.concat(), "", body).await;
}
