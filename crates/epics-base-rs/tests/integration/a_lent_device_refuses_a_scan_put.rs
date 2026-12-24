//! A put to its own SCAN from inside a record's device call: entering or
//! leaving I/O Intr asks the device `get_ioint_info`, which is out for that
//! call, so the put is refused and the record stays on its list; any other
//! move is made.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::database::{AsyncDbHandle, DeviceDoneSource, HeldInstance, PvDatabase};
use epics_base_rs::server::device_support::{
    DeviceReadOutcome, DeviceSupport, DeviceUdf, IoIntrCmd, ReadStart,
};
use epics_base_rs::server::ioc_app::DeviceSupportContext;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{CommonFields, DbLinkType, DevSup, Dset, Record, ScanType};
use epics_base_rs::types::EpicsValue;

type Said = Arc<Mutex<Vec<String>>>;

/// Its read puts its link's text to the record's SCAN.
struct Mover {
    name: String,
    scan: String,
    db: Option<AsyncDbHandle>,
    said: Said,
    _pulses: Option<mpsc::Sender<()>>,
}

impl DeviceSupport for Mover {
    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }
    fn set_record_info(&mut self, name: &str, _: ScanType) {
        self.name = name.to_owned();
    }
    fn lends_held(&self) -> bool {
        true
    }
    fn get_ioint_info_add_held(&mut self, _: &HeldInstance<'_>) -> bool {
        true
    }
    fn get_ioint_info(&mut self, _: &mut dyn Record, _: &mut CommonFields, _: IoIntrCmd) -> bool {
        self.said
            .lock()
            .unwrap()
            .push(format!("{} deleted", self.name));
        true
    }
    fn io_intr_receiver(&mut self) -> Option<mpsc::Receiver<()>> {
        let (tx, rx) = mpsc::channel(1);
        self._pulses = Some(tx);
        Some(rx)
    }
    fn read_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        _: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        let own = format!("{}.SCAN", self.name);
        let own = self
            .db
            .as_ref()
            .unwrap()
            .name_to_dbaddr(&own, None)
            .unwrap();
        let put = held.db_put(&own, EpicsValue::String(self.scan.as_str().into()));
        let answer = if put.is_ok() { "moved" } else { "refused" };
        self.said
            .lock()
            .unwrap()
            .push(format!("{} {answer}", self.name));
        Ok(ReadStart::Synchronous)
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn dtyp(&self) -> &str {
        "mover"
    }
}

static ROWS: [DevSup; 1] = [DevSup {
    name: "devMover",
    choice: "mover",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 3, 4], true),
}];

const DB: &str = r#"
record(ai, "OFF") { field(DTYP, "mover") field(INP, "@Passive") field(SCAN, "I/O Intr") }
record(ai, "ON") { field(DTYP, "mover") field(INP, "@I/O Intr") }
record(ai, "TIME") { field(DTYP, "mover") field(INP, "@1 second") }
"#;

#[epics_macros_rs::epics_test]
async fn only_a_move_that_asks_the_device_is_refused() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let said = Said::default();
    let made = said.clone();
    let devices: Vec<(&str, &[DevSup])> = vec![("ai", &ROWS[..])];
    let ioc = IocBuilder::new()
        .register_dynamic_device_support(&devices, move |ctx: &DeviceSupportContext| {
            (ctx.dtyp == "mover").then(|| {
                Box::new(Mover {
                    name: String::new(),
                    scan: ctx.inp.trim_start_matches('@').to_owned(),
                    db: None,
                    said: made.clone(),
                    _pulses: None,
                }) as Box<dyn DeviceSupport>
            })
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db: Arc<PvDatabase> = ioc.database().clone();
    assert!(ioc.run().await);

    let put = async |rec: &str, field: &str, value| {
        db.put_record_field_from_ca_no_notify(rec, field, value)
            .await
            .unwrap();
    };
    for (rec, answer, scan) in [
        ("OFF", "OFF refused", ScanType::IoIntr),
        ("ON", "ON refused", ScanType::Passive),
        ("TIME", "TIME moved", ScanType::SEC1),
    ] {
        put(rec, "PROC", EpicsValue::Long(1)).await;
        assert_eq!(said.lock().unwrap().drain(..).next().unwrap(), answer);
        assert_eq!(
            db.get_pv(format!("{rec}.SCAN")).unwrap().to_f64().unwrap(),
            f64::from(scan.to_u16()),
            "{rec}"
        );
    }
    said.lock().unwrap().clear();
    put("OFF", "SCAN", EpicsValue::String("Passive".into())).await;
    assert_eq!(*said.lock().unwrap(), ["OFF deleted"]);
}
