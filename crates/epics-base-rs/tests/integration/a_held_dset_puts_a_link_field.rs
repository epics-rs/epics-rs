//! A dset putting another record's link field from inside its own record's
//! hold, as StreamEpics.cc's `%(L.OUT)` redirect does: C `dbPutField` hands
//! it to `dbPutFieldLink` (`dbAccess.c:1261-1262`), which rewires the link,
//! moves the lock sets and processes nothing, and a CP link it writes
//! connects. `dbPut` refuses a link field (`dbAccess.c:1339-1346`).
//!
//! And one putting through a link of its own record, as motor's `devSoft.cc`
//! does with `dbPutLink(&mr->stoo, ...)`.
//!
//! And one putting a link field of its own record, which it is told of once
//! its call is over.

use crate::calink_ioc;

use std::collections::HashMap;
use std::sync::Mutex;

use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::{
    AsyncDbHandle, DeviceDoneSource, FieldPut, HeldInstance, PvDatabase,
};
use epics_base_rs::server::device_support::{
    DeviceReadOutcome, DeviceSupport, DeviceUdf, WriteStart,
};
use epics_base_rs::server::ioc_app::DeviceSupportContext;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record};
use epics_base_rs::types::EpicsValue;

/// Each put's status, as the dset saw it, and what it was told.
static PUTS: Mutex<Vec<(&str, bool)>> = Mutex::new(Vec::new());

struct Held {
    db: Option<AsyncDbHandle>,
}

impl DeviceSupport for Held {
    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }
    fn lends_held(&self) -> bool {
        true
    }
    fn link_changed(&mut self, field: &str) {
        PUTS.lock().unwrap().push(("told", field == "SDIS"));
    }
    fn write_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        _: &DeviceDoneSource<'_>,
    ) -> CaResult<WriteStart> {
        let db = self.db.as_ref().unwrap();
        let addr = |pv: &str| db.name_to_dbaddr(pv, None).unwrap();
        let text = |t: &str| EpicsValue::String(t.into());
        let puts = [
            (
                "dbPutField L.OUT",
                matches!(
                    held.db_put_field(&addr("L.OUT"), text("T2 PP")),
                    FieldPut::Done(Ok(()))
                ),
            ),
            (
                "dbPutField C.INPA",
                matches!(
                    held.db_put_field(&addr("C.INPA"), text("T2 CP")),
                    FieldPut::Done(Ok(()))
                ),
            ),
            (
                "dbPutField O.SDIS",
                matches!(
                    held.db_put_field(&addr("O.SDIS"), text("T2")),
                    FieldPut::Done(Ok(()))
                ),
            ),
            (
                "dbPut L.FLNK",
                held.db_put(&addr("L.FLNK"), text("T2")).is_ok(),
            ),
        ];
        PUTS.lock().unwrap().extend(puts);
        Ok(WriteStart::Completed)
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        unreachable!("write_begin completes")
    }
    fn dtyp(&self) -> &str {
        "held"
    }
}

static ROWS: [DevSup; 1] = [DevSup {
    name: "devHeld",
    choice: "held",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(5, &[2, 4], false),
}];

const DB: &str = r#"
record(ao, "O") { field(DTYP, "held") field(OUT, "@x") }
record(ao, "L") { field(OUT, "T1 PP") }
record(ao, "T1") {}
record(ao, "T2") {}
record(calc, "C") { field(CALC, "A") }
"#;

async fn ioc() -> std::sync::Arc<PvDatabase> {
    let devices: Vec<(&str, &[DevSup])> = vec![("ao", &ROWS[..])];
    let ioc = IocBuilder::new()
        .register_dynamic_device_support(&devices, |ctx: &DeviceSupportContext| {
            (ctx.dtyp == "held").then(|| Box::new(Held { db: None }) as Box<dyn DeviceSupport>)
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    db
}

fn get(db: &PvDatabase, pv: &str) -> String {
    match db.get_pv(pv).unwrap() {
        EpicsValue::String(s) => s.to_string(),
        v => v.to_f64().unwrap().to_string(),
    }
}

fn set_id(db: &PvDatabase, record: &str) -> u64 {
    db.lock_set_of(record).unwrap().id
}

#[epics_macros_rs::epics_test]
async fn a_held_db_put_field_rewires_a_link_and_db_put_refuses_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    assert_eq!(set_id(&db, "L"), set_id(&db, "T1"));
    let flnk = get(&db, "L.FLNK");
    db.put_record_field_from_ca_no_notify("O", "VAL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    assert_eq!(
        *PUTS.lock().unwrap(),
        [
            ("dbPutField L.OUT", true),
            ("dbPutField C.INPA", true),
            ("dbPutField O.SDIS", true),
            ("dbPut L.FLNK", false),
            ("told", true),
        ]
    );
    assert_eq!(get(&db, "L.OUT"), "T2 PP NMS");
    assert_eq!(get(&db, "L.FLNK"), flnk, "dbPut wrote nothing");
    assert_eq!(get(&db, "L"), "0", "dbPutFieldLink processes nothing");
    assert_eq!(set_id(&db, "L"), set_id(&db, "T2"), "the new target merged");
    assert_ne!(set_id(&db, "L"), set_id(&db, "T1"), "the old one split off");

    db.put_record_field_from_ca_no_notify("L", "VAL", EpicsValue::Double(3.0))
        .await
        .unwrap();
    assert_eq!(get(&db, "T2"), "3", "L writes its new target");
    assert_eq!(get(&db, "T1"), "0");

    db.put_record_field_from_ca_no_notify("T2", "VAL", EpicsValue::Double(5.0))
        .await
        .unwrap();
    calink_ioc::until("T2 drives C through the CP edge the put settled", || {
        get(&db, "C") == "5"
    })
    .await;
}

/// Each [`Through`] put's status.
static LINK_PUTS: Mutex<Vec<bool>> = Mutex::new(Vec::new());

/// Puts 4 through its record's SIOL.
struct Through;

impl DeviceSupport for Through {
    fn lends_held(&self) -> bool {
        true
    }
    fn write_begin_held(
        &mut self,
        held: &HeldInstance<'_>,
        _: &DeviceDoneSource<'_>,
    ) -> CaResult<WriteStart> {
        let put = held.put_link("SIOL", EpicsValue::Double(4.0));
        LINK_PUTS.lock().unwrap().push(put.is_ok());
        Ok(WriteStart::Completed)
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::computed(DeviceUdf::Untouched))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        unreachable!("write_begin completes")
    }
    fn dtyp(&self) -> &str {
        "through"
    }
}

static THROUGH: DevSup = DevSup {
    name: "devThrough",
    choice: "through",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(5, &[2, 4], false),
};

const DB_THROUGH: &str = r#"
record(ao, "SET") { field(DTYP, "through") field(OUT, "@x") field(SIOL, "T PP") }
record(ao, "UNSET") { field(DTYP, "through") field(OUT, "@x") }
record(ao, "REFUSED") { field(DTYP, "through") field(OUT, "@x") field(SIOL, "T.NAME") }
record(ao, "T") { field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;

#[epics_macros_rs::epics_test]
async fn a_held_dset_puts_through_a_link_of_its_own_record() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = IocBuilder::new()
        .register_device_support("ao", &THROUGH, || Box::new(Through))
        .db_string(DB_THROUGH, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);
    let mut ended = Vec::new();
    for name in ["SET", "UNSET", "REFUSED"] {
        db.put_record_field_from_ca_no_notify(name, "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        let alarm = |field: &str| get(&db, &format!("{name}.{field}"));
        let put = LINK_PUTS.lock().unwrap().pop();
        ended.push((put, alarm("STAT"), alarm("SEVR")));
    }
    let end = |ok, stat: &str, sevr: &str| (Some(ok), stat.to_string(), sevr.to_string());
    assert_eq!(
        ended,
        [
            end(true, "0", "0"),
            end(true, "0", "0"),
            end(false, "14", "3"),
        ],
        "an unset link takes the value, a refused put raises LINK INVALID"
    );
    assert_eq!(get(&db, "T"), "4");
    assert_eq!(get(&db, "N"), "1", "the PP target was processed, once");
}
