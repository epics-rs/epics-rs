//! `ringSize` 0: where a driver callback's value goes, and when.
//!
//! C copies a good callback's value into the record itself, inside the
//! callback (devAsynOctet.c:490-509, devAsynXXXArray.cpp:412-428), and the
//! pass it requests then takes "data already copied to the record"
//! (devAsynOctet.c:772-773). Here the callback leaves the value, and it
//! lands before the next holder of the record reads it: a get shows it, and a
//! put between the callback and that pass is still what the pass holds.
//!
//! A test that needs the pass to wait holds the record's callback band.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::mpsc;
use std::time::{Duration, Instant, SystemTime};

use asyn_rs::asyn_record::register_port;
use asyn_rs::error::{AsynResult, AsynStatus};
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::create_port_runtime_unclaimed;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::CallbackPriority;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::event_queue::EventReader;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use fact_budget::FACT_BUDGET;

const REC: &str = "RS0:REC";

struct Port {
    base: PortDriverBase,
    written: Vec<i32>,
}

impl PortDriver for Port {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn read_int32_array(&mut self, _: &AsynUser, buf: &mut [i32]) -> AsynResult<usize> {
        buf[..self.written.len()].copy_from_slice(&self.written);
        Ok(self.written.len())
    }
    fn write_int32_array(&mut self, _: &AsynUser, data: &[i32]) -> AsynResult<()> {
        self.written = data.to_vec();
        Ok(())
    }
}

/// One record with `asyn:FIFO` 0 on a port whose reason 0 is `ty`, the IOC
/// running.
async fn ioc(port: &str, ty: ParamType, record: &str) -> (Arc<PvDatabase>, PortHandle) {
    let (db, handle) = ioc_before_iocrun(port, ty, record).await;
    db.scan_control().run();
    (db, handle)
}

async fn ioc_before_iocrun(
    port: &str,
    ty: ParamType,
    record: &str,
) -> (Arc<PvDatabase>, PortHandle) {
    let mut base = PortDriverBase::new(
        port,
        1,
        PortFlags::default(),
        InterfaceMask::OCTET | InterfaceMask::INT32_ARRAY | InterfaceMask::DRV_USER,
        InterfaceMask::OCTET | InterfaceMask::INT32_ARRAY,
    );
    base.create_param("P", ty).unwrap();
    let written = Vec::new();
    let (runtime, _join) =
        create_port_runtime_unclaimed(Port { base, written }, RuntimeConfig::default())
            .expect("port runtime starts");
    let handle = runtime.port_handle().clone();
    let owner = Arc::new(PvDatabase::new());
    register_port(port, handle.clone(), owner.scan_control().interrupt_gate())
        .expect("port name is free");
    drop(runtime);

    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(owner)
        .db_string(&record.replace("PORT", port), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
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

/// A synchronous dbPutField, made on this thread.
fn put(db: &PvDatabase, field: &str, value: EpicsValue) {
    let held = db.lock_for_put(REC, field, &value);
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

fn block_until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn block_until_posted(reader: &mut EventReader) {
    block_until("the callback's pass", || reader.try_recv().is_ok());
}

fn val(db: &PvDatabase) -> Option<EpicsValue> {
    db.get_record(REC).unwrap().read().record.get_field("VAL")
}

/// devAsynOctet.c:490-509, :772-773.
#[epics_base_rs::epics_test]
async fn a_stringin_put_after_the_callback_is_what_the_pass_keeps() {
    let (db, handle) = ioc(
        "rs0Octet",
        ParamType::Octet,
        r#"record(stringin, "RS0:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr") field(MPST, "Always")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let band = hold_band();
    fire(
        &handle,
        ParamValue::Octet(Arc::from(&b"OLD"[..])),
        InterfaceType::Octet,
    );
    assert_eq!(val(&db), Some(EpicsValue::String("OLD".into())));
    put(&db, "VAL", EpicsValue::String("NEW".into()));
    let mut posts = subscribe(&db);
    drop(band);
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::String("NEW".into())));
}

/// devAsynXXXArray.cpp:412-428.
#[epics_base_rs::epics_test]
async fn a_waveform_put_after_the_callback_is_what_the_pass_keeps() {
    let (db, handle) = ioc(
        "rs0Array",
        ParamType::Int32Array,
        r#"record(waveform, "RS0:REC") {
            field(DTYP, "asynInt32ArrayIn") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let band = hold_band();
    fire(
        &handle,
        ParamValue::Int32Array(Arc::from(&[1, 2, 3][..])),
        InterfaceType::Int32Array,
    );
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![1, 2, 3].into())));
    put(&db, "VAL", EpicsValue::LongArray(vec![9, 9].into()));
    let mut posts = subscribe(&db);
    drop(band);
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![9, 9].into())));
}

/// The copy is posted by the pass the callback asks for, as C's
/// `monitor()` posts what `dbProcess` finds in VAL (stringinRecord.c,
/// MPST On Change).
#[epics_base_rs::epics_test]
async fn a_stringin_callbacks_copy_is_posted_by_its_pass() {
    let (db, handle) = ioc(
        "rs0OctetPost",
        ParamType::Octet,
        r#"record(stringin, "RS0:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let mut posts = subscribe(&db);
    fire(
        &handle,
        ParamValue::Octet(Arc::from(&b"HELLO"[..])),
        InterfaceType::Octet,
    );
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::String("HELLO".into())));
}

/// devAsynXXXArray.cpp:412-428 then waveformRecord's `monitor()`.
#[epics_base_rs::epics_test]
async fn a_waveform_callbacks_copy_is_posted_by_its_pass() {
    let (db, handle) = ioc(
        "rs0ArrayPost",
        ParamType::Int32Array,
        r#"record(waveform, "RS0:REC") {
            field(DTYP, "asynInt32ArrayIn") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let mut posts = subscribe(&db);
    fire(
        &handle,
        ParamValue::Int32Array(Arc::from(&[4, 5, 6][..])),
        InterfaceType::Int32Array,
    );
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![4, 5, 6].into())));
    assert_eq!(
        db.get_record(REC).unwrap().read().record.get_field("NORD"),
        Some(EpicsValue::ULong(3))
    );
}

/// Three callbacks before the pass: it stores the newest, with the alarm and
/// the time of the newest. A failed callback leaves the last good value under
/// its own alarm and time (devAsynXXXArray.cpp:414-421).
#[epics_base_rs::epics_test]
async fn a_pass_stores_the_newest_callback_whole() {
    let at = |n: i32| SystemTime::UNIX_EPOCH + Duration::from_secs(1_700_000_000 + n as u64);
    let major = AlarmSeverity::Major as u16;
    let fire = |handle: &PortHandle, n: i32, aux_status, alarm_severity| {
        handle.interrupts().notify(InterruptValue {
            reason: 0,
            addr: 0,
            value: ParamValue::Int32Array(Arc::from(&[n][..])),
            iface: Some(InterfaceType::Int32Array),
            timestamp: at(n),
            aux_status,
            alarm_status: alarm_severity,
            alarm_severity,
            ..Default::default()
        })
    };
    let ok = AsynStatus::Success;
    // An IOC each: a case's later passes would post into the next one's reader.
    for (port, posts, held, sevr) in [
        (
            "rs0NewestGood",
            [(1, ok, major), (2, ok, 0), (3, ok, 0)],
            3,
            AlarmSeverity::NoAlarm,
        ),
        (
            "rs0NewestAlarm",
            [(4, ok, 0), (5, ok, 0), (6, ok, major)],
            6,
            AlarmSeverity::Major,
        ),
        (
            "rs0NewestFailed",
            [(7, ok, 0), (8, ok, 0), (9, AsynStatus::Error, 0)],
            8,
            AlarmSeverity::Invalid,
        ),
    ] {
        let (db, handle) = ioc(
            port,
            ParamType::Int32Array,
            r#"record(waveform, "RS0:REC") {
                field(DTYP, "asynInt32ArrayIn") field(INP, "@asyn(PORT,0)P")
                field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4")
                field(TSE, "-2")
            }"#,
        )
        .await;
        let mut reader = subscribe(&db);
        let band = hold_band();
        for (n, aux, alarm) in posts {
            fire(&handle, n, aux, alarm);
        }
        drop(band);
        block_until_posted(&mut reader);
        let rec = db.get_record(REC).unwrap();
        let inst = rec.read();
        assert_eq!(
            inst.record.get_field("VAL"),
            Some(EpicsValue::LongArray(vec![held].into()))
        );
        assert_eq!(inst.common.sevr, sevr);
        assert_eq!(SystemTime::from(inst.common.time), at(posts[2].0));
    }
}

/// An array's callback stores `precord->time` with its copy, a failed one its
/// time alone (devAsynXXXArray.cpp:414-420): what a get finds ahead of the
/// pass is of one update.
#[epics_base_rs::epics_test]
async fn an_array_callbacks_time_comes_with_its_copy() {
    for (port, record) in [
        (
            "rs0TimeOut",
            r#"record(aao, "RS0:REC") {
                field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(PORT,0)P")
                field(FTVL, "LONG") field(NELM, "4") info(asyn:READBACK, "1")
            }"#,
        ),
        (
            "rs0TimeIn",
            r#"record(waveform, "RS0:REC") {
                field(DTYP, "asynInt32ArrayIn") field(INP, "@asyn(PORT,0)P")
                field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4")
            }"#,
        ),
    ] {
        let (db, handle) = ioc(port, ParamType::Int32Array, record).await;
        let _band = hold_band();
        for (n, aux_status, held) in [
            (1, AsynStatus::Success, 1),
            (2, AsynStatus::Success, 2),
            (3, AsynStatus::Error, 2),
        ] {
            let timestamp = SystemTime::UNIX_EPOCH + Duration::from_secs(1_700_000_000 + n as u64);
            handle.interrupts().notify(InterruptValue {
                reason: 0,
                addr: 0,
                value: ParamValue::Int32Array(Arc::from(&[n][..])),
                iface: Some(InterfaceType::Int32Array),
                timestamp,
                aux_status,
                ..Default::default()
            });
            assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![held].into())));
            let time = db.get_record(REC).unwrap().read().common.time;
            assert_eq!(SystemTime::from(time), timestamp, "{port}, callback {n}");
        }
    }
}

/// devAsynOctet.c:490-503 on an output: no write, the value in VAL.
#[epics_base_rs::epics_test]
async fn a_stringout_readback_reaches_val_with_its_pass() {
    let (db, handle) = ioc(
        "rs0OctetOut",
        ParamType::Octet,
        r#"record(stringout, "RS0:REC") {
            field(DTYP, "asynOctetWrite") field(OUT, "@asyn(PORT,0)P")
            info(asyn:READBACK, "1") info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let mut posts = subscribe(&db);
    fire(
        &handle,
        ParamValue::Octet(Arc::from(&b"BACK"[..])),
        InterfaceType::Octet,
    );
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::String("BACK".into())));
}

/// A put of an output whose readback is waiting: C's put lands over the copy
/// (devAsynXXXArray.cpp:412-428), so the put is what the driver gets and what
/// the readback's own pass keeps.
#[epics_base_rs::epics_test]
async fn an_aao_put_goes_over_the_readback_that_waits() {
    let (db, handle) = ioc(
        "rs0ArrayOut",
        ParamType::Int32Array,
        r#"record(aao, "RS0:REC") {
            field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(PORT,0)P")
            field(FTVL, "LONG") field(NELM, "4")
            info(asyn:READBACK, "1")
        }"#,
    )
    .await;
    let mut posts = subscribe(&db);
    let back = |value: &[i32]| {
        fire(
            &handle,
            ParamValue::Int32Array(Arc::from(value)),
            InterfaceType::Int32Array,
        )
    };
    back(&[7, 8]);
    block_until_posted(&mut posts);
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![7, 8].into())));

    let band = hold_band();
    back(&[5, 6]);
    put(&db, "VAL", EpicsValue::LongArray(vec![9].into()));
    while posts.try_recv().is_ok() {}
    drop(band);
    let read = || {
        let op = RequestOp::Int32ArrayRead {
            buf: Arc::<[i32]>::from([0; 4]).into(),
            max_elements: 4,
        };
        let read = handle.submit_blocking(op, AsynUser::new(0)).unwrap();
        read.int32_array.unwrap()
    };
    block_until("the put's value at the driver", || read() == [9]);
    drop(hold_band());
    assert_eq!(val(&db), Some(EpicsValue::LongArray(vec![9].into())));
    assert_eq!(read(), [9]);
}

/// C's callback has put the value in VAL by then, and its `gotValue` makes
/// the next process take that (devAsynOctet.c:772-783). The driver has no
/// value to read here.
#[epics_base_rs::epics_test]
async fn a_record_leaving_io_intr_keeps_the_value_that_waits() {
    let (db, handle) = ioc(
        "rs0Leave",
        ParamType::Octet,
        r#"record(stringin, "RS0:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let octet = |b: &[u8]| fire(&handle, ParamValue::Octet(b.into()), InterfaceType::Octet);
    let band = hold_band();
    octet(b"LAST");
    put(&db, "SCAN", EpicsValue::String("Passive".into()));
    assert_eq!(val(&db), Some(EpicsValue::String("LAST".into())));
    octet(b"GONE");
    drop(band);
    put(&db, "PROC", EpicsValue::Char(1));
    let rec = db.get_record(REC).unwrap();
    assert_eq!(val(&db), Some(EpicsValue::String("LAST".into())));
    assert_eq!(rec.read().common.sevr, AlarmSeverity::NoAlarm);
}

/// C registers no callback for it (`getIoIntInfo` alone does,
/// devAsynOctet.c:417-446): the process reads the driver.
#[epics_base_rs::epics_test]
async fn a_passive_record_reads_the_driver_and_no_callback() {
    let (db, handle) = ioc(
        "rs0Passive",
        ParamType::Octet,
        r#"record(stringin, "RS0:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    let op = RequestOp::OctetWrite {
        data: b"DRIVER".to_vec(),
    };
    handle.submit_blocking(op, AsynUser::new(0)).unwrap();
    fire(
        &handle,
        ParamValue::Octet(Arc::from(&b"FIRED"[..])),
        InterfaceType::Octet,
    );
    put(&db, "PROC", EpicsValue::Char(1));
    assert_eq!(val(&db), Some(EpicsValue::String("DRIVER".into())));
}

/// devAsynOctet.c:490-509 has no `interruptAccept` test: the value is in VAL
/// before iocRun, and no process comes for it.
#[epics_base_rs::epics_test]
async fn an_octet_callback_before_iocrun_reaches_val_without_a_pass() {
    let (db, handle) = ioc_before_iocrun(
        "rs0Early",
        ParamType::Octet,
        r#"record(stringin, "RS0:REC") {
            field(DTYP, "asynOctetRead") field(INP, "@asyn(PORT,0)P")
            field(SCAN, "I/O Intr")
            info(asyn:FIFO, "0")
        }"#,
    )
    .await;
    fire(
        &handle,
        ParamValue::Octet(Arc::from(&b"EARLY"[..])),
        InterfaceType::Octet,
    );
    assert_eq!(val(&db), Some(EpicsValue::String("EARLY".into())));
    assert!(db.get_record(REC).unwrap().read().common.udf != 0);
}
