//! A device call that panics takes its device object with it. The record is
//! not left waiting for that object: a put to its INP binds a new one, which
//! the next process reaches.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::{
    AsyncDbHandle, DeviceDoneSource, HeldInstance, InitHold, PvDatabase,
};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf, ReadStart,
    wire_device_to_record,
};
use epics_base_rs::server::ioc_app::DeviceSupportContext;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record};
use epics_base_rs::types::EpicsValue;

/// Panics in the call its link names.
struct Fails {
    call: String,
    read: Arc<Mutex<Vec<String>>>,
}

impl Fails {
    fn reach(&self, call: &str) {
        assert_ne!(self.call, call, "the device's own fault");
    }
}

impl DeviceSupport for Fails {
    fn lends_held(&self) -> bool {
        !matches!(self.call.as_str(), "@read" | "@init")
    }
    fn bind_database(&mut self, _: AsyncDbHandle) {
        self.reach("@bind");
    }
    fn init(&mut self, _: &mut dyn Record) -> CaResult<DeviceInitOutcome> {
        self.reach("@init");
        Ok(DeviceInitOutcome::ok())
    }
    fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        self.reach("@init lent");
        Ok(DeviceInitOutcome::ok())
    }
    fn get_ioint_info_add_held(&mut self, _: &HeldInstance<'_>) -> bool {
        self.reach("@scan");
        false
    }
    fn read_begin_held(
        &mut self,
        _: &HeldInstance<'_>,
        _: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        self.reach("@held");
        Ok(ReadStart::Synchronous)
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        self.reach("@read");
        self.read.lock().unwrap().push(self.call.clone());
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn dtyp(&self) -> &str {
        "fails"
    }
}

static ROWS: [DevSup; 1] = [DevSup {
    name: "devFails",
    choice: "fails",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 3, 4], true),
}];

const DB: &str = r#"
record(ai, "READ") { field(DTYP, "fails") field(INP, "@read") }
record(ai, "HELD") { field(DTYP, "fails") field(INP, "@held") }
record(ai, "ADD") { field(DTYP, "fails") field(INP, "@scan") }
"#;

fn put(db: &PvDatabase, rec: &str, field: &str, value: EpicsValue) -> CaResult<()> {
    block_on_sync(db.put_record_field_from_ca_no_notify(rec, field, value))
        .expect("a plain thread")
        .map(drop)
}

#[epics_macros_rs::epics_test]
async fn a_put_to_the_link_binds_a_new_device() {
    let read = Arc::new(Mutex::new(Vec::new()));
    let made = read.clone();
    let devices: Vec<(&str, &[DevSup])> = vec![("ai", &ROWS[..])];
    let ioc = IocBuilder::new()
        .register_dynamic_device_support(&devices, move |ctx: &DeviceSupportContext| {
            (ctx.dtyp == "fails").then(|| {
                Box::new(Fails {
                    call: ctx.inp.to_owned(),
                    read: made.clone(),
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

    type Call = Box<dyn FnOnce(&PvDatabase) + Send>;
    let mut calls: Vec<(&str, Call)> = Vec::new();
    for (rec, field, value) in [
        ("READ", "PROC", EpicsValue::Long(1)),
        ("HELD", "PROC", EpicsValue::Long(1)),
        ("ADD", "SCAN", EpicsValue::String("I/O Intr".into())),
    ] {
        calls.push((rec, Box::new(move |db| put(db, rec, field, value).unwrap())));
    }
    for (rec, call) in [("READ", "@init"), ("HELD", "@init lent"), ("ADD", "@bind")] {
        let dev = Box::new(Fails {
            call: call.to_owned(),
            read: read.clone(),
        });
        calls.push((
            rec,
            Box::new(move |db| wire_device_to_record(db, &db.get_record(rec).unwrap(), dev)),
        ));
    }
    for (rec, call) in calls {
        let of = db.clone();
        let call = std::thread::spawn(move || call(&of));
        assert!(call.join().is_err(), "{rec}'s device panics");

        let of = db.clone();
        std::thread::spawn(move || {
            put(&of, rec, "INP", EpicsValue::String("@good".into())).unwrap();
            put(&of, rec, "PROC", EpicsValue::Long(1)).unwrap();
        })
        .join()
        .unwrap();
        assert_eq!(
            read.lock().unwrap().drain(..).as_slice(),
            ["@good"],
            "{rec}"
        );
    }
}
