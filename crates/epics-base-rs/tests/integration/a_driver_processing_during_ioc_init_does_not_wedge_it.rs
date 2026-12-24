//! `iocInit` builds the lock sets while a driver's thread, started by its
//! `init_record`, already processes records and puts to them. C does not hold
//! such a thread back (`dbProcess`, `dbPutField`), and its `dbLockInitRecords`
//! has run by then (`iocInit.c:178-179`); here the sets are built after the
//! device inits, so the build has to stand beside it.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, mpsc};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::{AsyncDbHandle, InitHold};
use epics_base_rs::server::device_support::{
    DeviceInitOutcome, DeviceReadOutcome, DeviceSupport, DeviceUdf,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, DevSup, Dset, Record, ScanType};
use epics_base_rs::types::EpicsValue;

const PAIRS: usize = 8;

static DRIVER: DevSup = DevSup {
    name: "devAiDriver",
    choice: "Driver",
    link_type: DbLinkType::InstIo,
    dset: Dset::new(6, &[2, 3, 4], true),
};

/// Stops the threads, one per pair, and counts the rounds of each.
#[derive(Default)]
struct Drive {
    stop: AtomicBool,
    rounds: [AtomicUsize; PAIRS],
}

struct Driver {
    db: Option<AsyncDbHandle>,
    drive: Arc<Drive>,
}

impl Driver {
    /// Run `one` on the target of pair `n`, whose set would be the older of
    /// the two if each record got its own, then on the head, over and over.
    fn thread(&self, n: usize, one: impl Fn(&AsyncDbHandle, &str) + Send + 'static) {
        let (db, drive) = (self.db.clone().unwrap(), self.drive.clone());
        std::thread::spawn(move || {
            one(&db, &format!("P{n}A"));
            while !drive.stop.load(Ordering::Acquire) {
                one(&db, &format!("P{n}B"));
                drive.rounds[n].fetch_add(1, Ordering::Release);
            }
        });
    }
}

impl DeviceSupport for Driver {
    fn bind_database(&mut self, db: AsyncDbHandle) {
        self.db = Some(db);
    }
    fn lends_held(&self) -> bool {
        true
    }
    /// The threads run before the build goes on, so its record is not held.
    fn init_held(&mut self, _: &mut InitHold<'_>) -> CaResult<DeviceInitOutcome> {
        for n in (0..PAIRS).step_by(2) {
            self.thread(n, |db, head| db.process_callback(head).process_now());
            self.thread(n + 1, |db, head| {
                block_on_sync(db.put_pv(&format!("{head}.PROC"), EpicsValue::Double(1.0)))
                    .expect("a plain thread")
                    .unwrap();
            });
        }
        while self
            .drive
            .rounds
            .iter()
            .any(|r| r.load(Ordering::Acquire) == 0)
        {
            std::thread::yield_now();
        }
        Ok(DeviceInitOutcome::ok())
    }
    fn read(&mut self, _: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn set_record_info(&mut self, _: &str, _: ScanType) {}
    fn dtyp(&self) -> &str {
        "Driver"
    }
}

#[test]
fn a_driver_processing_during_ioc_init_does_not_wedge_it() {
    let mut text = String::from(r#"record(ai, "DR") { field(DTYP, "Driver") field(INP, "@a") }"#);
    for n in 0..PAIRS {
        text += &format!(
            "\nrecord(ao, \"P{n}A\") {{ }}\nrecord(ao, \"P{n}B\") {{ field(FLNK, \"P{n}A\") }}"
        );
    }
    let drive = Arc::new(Drive::default());
    let bound = drive.clone();
    let (built_tx, built) = mpsc::channel();
    std::thread::spawn(move || {
        let build = IocBuilder::new()
            .register_device_support("ai", &DRIVER, move || {
                Box::new(Driver {
                    db: None,
                    drive: bound.clone(),
                })
            })
            .db_string(&text, &HashMap::new())
            .unwrap()
            .build();
        let (db, _) = block_on_sync(build).expect("a plain thread").unwrap();
        built_tx.send(db).unwrap();
    });
    let db = built
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("iocInit wedged against the driver's threads");
    let before = drive.rounds.each_ref().map(|r| r.load(Ordering::Acquire));
    while (0..PAIRS).any(|n| drive.rounds[n].load(Ordering::Acquire) < before[n] + 2) {
        std::thread::yield_now();
    }
    drive.stop.store(true, Ordering::Release);
    assert_eq!(db.lock_set_report().active.len(), PAIRS + 1);
}
