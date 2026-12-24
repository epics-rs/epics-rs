//! A startup script written for C calls `drvScalerSoftConfigure`
//! (`drvScalerSoft.c:642-665`) before it loads the scaler: the port is there
//! for the record's `init_record`, and its inputs are found after `iocInit`.

use std::sync::Arc;

use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::types::EpicsValue;
use scaler_rs::device_support::scaler_asyn::ASYN_SCALER_DEVICE;
use scaler_rs::device_support::soft_port::SoftScalerPorts;

const DB: &str = r#"
record(longout, "IN1") { }
record(longout, "IN2") { }
record(scaler, "SC") {
    field(DTYP, "Asyn Scaler")
    field(OUT,  "@asyn(P 0 0)")
    field(FREQ, "1")
    field(TP,   "5")
}
"#;

/// The second and third ports are refused, as C's are, and the script goes
/// on. `Q` takes no part: its inputs do not exist.
const SCRIPT: &str = r#"on error break
drvScalerSoftConfigure("P", 2, "IN%d")
drvScalerSoftConfigure("P", 1, "Q%d")
drvScalerSoftConfigure("R", 1, "IN%s")
drvScalerSoftConfigure("Q", 1, "Q%d")
"#;

// RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — ran and passed on the exec
// backend. No CA server; `#[tokio::test]` gives the reactor.
#[tokio::test(flavor = "multi_thread")]
async fn a_port_configured_by_the_script_counts() {
    let dir = tempfile::tempdir().unwrap();
    let db_file = dir.path().join("scaler.db");
    let script = dir.path().join("st.cmd");
    std::fs::write(&db_file, DB).unwrap();
    let load = format!(
        "dbLoadRecords(\"{}\")\niocInit\n",
        db_file.display().to_string().replace('\\', "/")
    );
    std::fs::write(&script, format!("{SCRIPT}{load}")).unwrap();

    let ports = Arc::new(SoftScalerPorts::default());
    let dsets = Arc::clone(&ports);
    let (name, factory) = scaler_rs::scaler_record_factory();
    let devices = [("scaler", std::slice::from_ref(&ASYN_SCALER_DEVICE))];
    IocApplication::new()
        .port(0)
        .register_record_type(name, factory)
        .register_dynamic_device_support(&devices, move |ctx| {
            let port = ctx.out.strip_prefix("@asyn(")?.split(' ').next()?;
            Some(Box::new(dsets.device_support(port)?))
        })
        .register_startup_command(ports.configure_command())
        .startup_script(script.to_str().unwrap())
        .run(|config| async move {
            let db = config.db;
            for (record, field, value) in [
                ("SC", "CNT", EpicsValue::Short(1)),
                ("IN2", "VAL", EpicsValue::Long(3)),
                ("SC", "PROC", EpicsValue::Char(1)),
            ] {
                db.put_record_field_from_ca_no_notify(record, field, value)
                    .await?;
            }
            assert_eq!(db.get_pv("SC.CNT")?, EpicsValue::Short(1));
            assert_eq!(db.get_pv("SC.S2")?, EpicsValue::ULong(3));
            Ok(())
        })
        .await
        .unwrap();
}
