//! Driver callbacks that come while another thread holds the record: they
//! return, and the value is in VAL for whoever takes the record next, whether
//! the record then processes or not. C's callback waits for the hold and
//! copies the value itself (devAsynOctet.c:490-509,
//! devAsynXXXArray.cpp:412-428).
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::register_port;
use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::create_port_runtime_unclaimed;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::CallbackPriority;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use fact_budget::FACT_BUDGET;

const REC: &str = "CBH:REC";

struct Port {
    base: PortDriverBase,
}

impl PortDriver for Port {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
}

/// One I/O Intr record with `asyn:FIFO` 0 on a port whose reason 0 is `ty`.
async fn ioc(port: &str, ty: ParamType, record: &str) -> (Arc<PvDatabase>, PortHandle) {
    let mut base = PortDriverBase::new(
        port,
        1,
        PortFlags::default(),
        InterfaceMask::OCTET
            | InterfaceMask::INT32_ARRAY
            | InterfaceMask::INT32
            | InterfaceMask::ENUM
            | InterfaceMask::DRV_USER,
        InterfaceMask::OCTET
            | InterfaceMask::INT32_ARRAY
            | InterfaceMask::INT32
            | InterfaceMask::ENUM,
    );
    base.create_param("P", ty).unwrap();
    ioc_on(Port { base }, &record.replace("PORT", port)).await
}

async fn ioc_on(driver: impl PortDriver, records: &str) -> (Arc<PvDatabase>, PortHandle) {
    let port = driver.base().port_name.clone();
    let (runtime, _join) = create_port_runtime_unclaimed(driver, RuntimeConfig::default())
        .expect("port runtime starts");
    let handle = runtime.port_handle().clone();
    let owner = Arc::new(PvDatabase::new());
    register_port(&port, handle.clone(), owner.scan_control().interrupt_gate())
        .expect("port name is free");
    drop(runtime);

    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(owner)
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.scan_control().run();
    (db, handle)
}

/// Occupy the record's band (PRIO LOW) until the returned sender drops.
fn hold_band() -> mpsc::Sender<()> {
    let (started_tx, started_rx) = mpsc::channel();
    let (release_tx, release_rx) = mpsc::channel::<()>();
    let _band =
        epics_base_rs::runtime::task::spawn_blocking_background(CallbackPriority::Low, move |_| {
            started_tx.send(()).unwrap();
            let _ = release_rx.recv();
        });
    started_rx
        .recv_timeout(FACT_BUDGET)
        .expect("the band picked the hold up");
    release_tx
}

fn fire(handle: &PortHandle, value: ParamValue, iface: InterfaceType) {
    handle.interrupts().notify(InterruptValue {
        reason: 0,
        addr: 0,
        value,
        iface: Some(iface),
        ..Default::default()
    });
}

/// A synchronous dbPutField of VAL, made on this thread; an I/O Intr record
/// is not processed by it.
fn put_val(db: &PvDatabase, value: EpicsValue) {
    let held = db.lock_for_put(REC, "VAL", &value);
    db.put_record_field_from_ca_already_locked(held, value)
        .expect("put accepted");
}

/// A DBE_VALUE|DBE_LOG|DBE_ALARM monitor; MPST Always makes each pass post.
fn subscribe(db: &PvDatabase) -> EventReader {
    let rec = db.get_record(REC).unwrap();
    let mut inst = rec.write();
    inst.add_subscriber("VAL", 1, DbFieldType::String, 0x07)
        .expect("VAL is subscribable")
}

fn block_until_posted(reader: &mut EventReader) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while reader.try_recv().is_err() {
        assert!(Instant::now() < deadline, "the callback's pass");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn val(db: &PvDatabase) -> Option<EpicsValue> {
    db.get_record(REC).unwrap().read().record.get_field("VAL")
}

/// Fire `values` from a driver thread and wait until its last callback has
/// returned. The caller holds the record.
fn fire_beside_a_hold(handle: &PortHandle, values: Vec<ParamValue>, iface: InterfaceType) {
    let (done, returned) = mpsc::channel();
    let handle = handle.clone();
    std::thread::spawn(move || {
        for value in values {
            fire(&handle, value, iface);
        }
        let _ = done.send(());
    });
    returned
        .recv_timeout(FACT_BUDGET)
        .expect("a driver callback does not wait for a record's lock");
}

fn longs(values: &[i32]) -> ParamValue {
    ParamValue::Int32Array(Arc::from(values))
}

const WAVEFORM: &str = r#"record(waveform, "CBH:REC") {
    field(DTYP, "asynInt32ArrayIn") field(INP, "@asyn(PORT,0)P")
    field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4")
    MORE
    info(asyn:FIFO, "SIZE")
}"#;

/// Boundary: callbacks beside a hold. The newest value is in the record for
/// whoever takes it next, here a put, and the pass keeps what was put.
#[epics_base_rs::epics_test]
async fn callbacks_beside_a_hold_leave_the_newest_value_to_the_next_holder() {
    let record = WAVEFORM
        .replace("MORE", r#"field(MPST, "Always")"#)
        .replace("SIZE", "0");
    let (db, handle) = ioc("cbhNewest", ParamType::Int32Array, &record).await;
    let band = hold_band();
    let rec = db.get_record(REC).unwrap();

    let held = db.lock_instance(&rec);
    fire_beside_a_hold(
        &handle,
        vec![longs(&[1]), longs(&[2, 2])],
        InterfaceType::Int32Array,
    );
    drop(held);
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![2, 2].into())));

    let held = db.lock_instance(&rec);
    fire_beside_a_hold(&handle, vec![longs(&[3])], InterfaceType::Int32Array);
    drop(held);
    put_val(&db, EpicsValue::LongArray(vec![9].into()));
    let mut posts = subscribe(&db);
    drop(band);
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![9].into())));
}

/// With a ring nothing is copied: each value waits for its own pass, in
/// order.
#[epics_base_rs::epics_test]
async fn a_ring_keeps_the_order_of_callbacks_beside_a_hold() {
    let record = WAVEFORM.replace("MORE", "").replace("SIZE", "3");
    let (db, handle) = ioc("cbhRing", ParamType::Int32Array, &record).await;
    let band = hold_band();
    let seen = db
        .async_handle()
        .with_held(REC, |held| {
            fire_beside_a_hold(
                &handle,
                vec![longs(&[1]), longs(&[2]), longs(&[3])],
                InterfaceType::Int32Array,
            );
            [(); 3].map(|()| {
                held.db_process(REC).expect("processes");
                held.with(|record, _| record.val())
            })
        })
        .expect("the record is there");
    let one = |v| Some(EpicsValue::LongArray(vec![v].into()));
    assert_eq!(seen, [one(1), one(2), one(3)]);
    drop(band);
}

/// C's callback copied the array whatever the record does next, so it stands
/// in VAL of a record its callback's pass does not process.
#[epics_base_rs::epics_test]
async fn a_record_that_does_not_process_holds_the_value_all_the_same() {
    for (port, more) in [
        ("cbhDisabled", r#"field(DISA, "1") field(DISV, "1")"#),
        ("cbhUndefined", r#"field(SDIS, "CBH:NONE CA")"#),
    ] {
        let record = WAVEFORM.replace("MORE", more).replace("SIZE", "0");
        let (db, handle) = ioc(port, ParamType::Int32Array, &record).await;
        let rec = db.get_record(REC).unwrap();
        let held = db.lock_instance(&rec);
        fire_beside_a_hold(&handle, vec![longs(&[5, 6])], InterfaceType::Int32Array);
        drop(held);
        assert_eq!(
            val(&db),
            Some(EpicsValue::LongArray(vec![5, 6].into())),
            "{more}"
        );
    }
}

/// A port that may block, whose array write lasts until the test ends it.
struct LongWrite {
    base: PortDriverBase,
    begun: mpsc::Sender<()>,
    end: Mutex<mpsc::Receiver<()>>,
}

impl PortDriver for LongWrite {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32_array(&mut self, _user: &AsynUser, _data: &[i32]) -> AsynResult<()> {
        self.begun.send(()).unwrap();
        let end = self.end.get_mut().unwrap();
        let _ = end.recv_timeout(FACT_BUDGET);
        Ok(())
    }
}

/// PACT held by a write still out: the readback that comes beside a hold is
/// in VAL while the write lasts, and the pass that ends it keeps it.
#[epics_base_rs::epics_test]
async fn a_readback_during_a_long_write_is_in_the_record_at_once() {
    let (begun, began) = mpsc::channel();
    let (end, ended) = mpsc::channel();
    let mut base = PortDriverBase::new(
        "cbhLong",
        1,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
        InterfaceMask::INT32_ARRAY | InterfaceMask::DRV_USER,
        InterfaceMask::INT32_ARRAY,
    );
    base.create_param("P", ParamType::Int32Array).unwrap();
    let (db, handle) = ioc_on(
        LongWrite {
            base,
            begun,
            end: Mutex::new(ended),
        },
        r#"record(aao, "CBH:REC") {
            field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(cbhLong,0)P")
            field(FTVL, "LONG") field(NELM, "4") field(MPST, "Always")
            info(asyn:READBACK, "1")
        }"#,
    )
    .await;
    put_val(&db, EpicsValue::LongArray(vec![1, 1].into()));
    began
        .recv_timeout(FACT_BUDGET)
        .expect("the write reached the driver");
    let rec = db.get_record(REC).unwrap();
    assert!(rec.read().is_processing());

    let held = db.lock_instance(&rec);
    fire_beside_a_hold(&handle, vec![longs(&[5, 6])], InterfaceType::Int32Array);
    drop(held);
    let read_back = Some(EpicsValue::LongArray(vec![5, 6].into()));
    assert_eq!(val(&db), read_back);
    assert!(rec.read().is_processing(), "the write is still out");

    let mut posts = subscribe(&db);
    end.send(()).unwrap();
    block_until_posted(&mut posts);
    assert_eq!(val(&db), read_back);
}

/// A SCAN put away from I/O Intr leaves the scan list under the record's
/// hold (`scanDelete`), beside a callback. C's `removeInterruptUser` waits
/// there for the callback, which waits for the hold
/// (asynManager.c:2616-2625); here both return, and the value is in VAL.
#[epics_base_rs::epics_test]
async fn a_scan_leave_beside_a_callback_returns_and_keeps_its_value() {
    let (db, handle) = ioc(
        "cbhLeave",
        ParamType::Octet,
        r#"record(stringin, "CBH:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let (done, finished) = mpsc::channel();
    let putter = db.clone();
    std::thread::spawn(move || {
        let scan = EpicsValue::String("Passive".into());
        let held = putter.lock_for_put(REC, "SCAN", &scan);
        fire_beside_a_hold(
            &handle,
            vec![ParamValue::Octet(Arc::from(&b"X"[..]))],
            InterfaceType::Octet,
        );
        putter
            .put_record_field_from_ca_already_locked(held, scan)
            .expect("put accepted");
        let _ = done.send(());
    });
    assert_eq!(finished.recv_timeout(FACT_BUDGET), Ok(()));
    assert_eq!(val(&db), Some(EpicsValue::String("X".into())));
}
