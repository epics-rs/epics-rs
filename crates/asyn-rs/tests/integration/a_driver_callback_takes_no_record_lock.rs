//! A driver calls back with its port locked. A record that holds the lock set
//! of the record called back may be waiting for that port, so a callback that
//! took the record's lock would never return, and neither would the wait: C's
//! ringSize-0 copy and `setEnums` do so (devAsynXXXArray.cpp:412,
//! devAsynOctet.c:490, devAsynInt32.c:720).
//!
//! What C's callback stores once it gets the lock lands here as the lock set
//! is next taken, so never inside a pass or a put in progress.

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock, mpsc};
use std::time::{Duration, Instant};

use asyn_rs::asyn_record::register_port;
use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{EnumEntry, ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::create_port_runtime_unclaimed;
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use fact_budget::FACT_BUDGET;

const DATA: usize = 0;
const GO: usize = 2;

type OnGo = Box<dyn FnMut(&mut PortDriverBase) + Send>;

/// What the driver does, its port locked, in a write of GO and in a read of
/// MIN.
struct Device {
    base: PortDriverBase,
    on_go: Mutex<OnGo>,
    on_min: Mutex<Box<dyn FnMut() + Send>>,
    written: Arc<Mutex<Vec<i32>>>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, _: &mut AsynUser, _: i32) -> AsynResult<()> {
        self.on_go.get_mut().unwrap()(&mut self.base);
        Ok(())
    }
    fn read_float64(&mut self, _: &AsynUser) -> AsynResult<f64> {
        self.on_min.get_mut().unwrap()();
        Ok(1.0)
    }
    /// Clips at 100, and calls back with that.
    fn write_int32_array(&mut self, _: &AsynUser, data: &[i32]) -> AsynResult<()> {
        self.written.lock().unwrap().extend(data);
        if data[0] > 100 {
            let clipped = ParamValue::Int32Array(Arc::from(&[100][..]));
            self.base.do_callbacks_array(DATA, 0, clipped)?;
        }
        Ok(())
    }
}

/// Calls LOCK:REC back from a thread of its own, and waits for that.
fn call_back(port: &PortHandle, calls: impl IntoIterator<Item = (InterfaceType, ParamValue)>) {
    let (done, finished) = mpsc::channel();
    let port = port.clone();
    let calls: Vec<_> = calls.into_iter().collect();
    std::thread::spawn(move || {
        for (iface, value) in calls {
            port.interrupts().notify(InterruptValue {
                reason: DATA,
                addr: 0,
                value,
                iface: Some(iface),
                ..Default::default()
            });
        }
        let _ = done.send(());
    });
    finished
        .recv_timeout(FACT_BUDGET)
        .expect("the callback returns");
}

fn array(value: i32) -> (InterfaceType, ParamValue) {
    let value = ParamValue::Int32Array(Arc::from(&[value][..]));
    (InterfaceType::Int32Array, value)
}

fn table(string: &str, value: i32) -> Arc<[EnumEntry]> {
    Arc::from([EnumEntry {
        string: string.into(),
        value,
        severity: 0,
    }])
}

/// The port, once the IOC is up, for a hook the driver was built with.
type LatePort = Arc<OnceLock<PortHandle>>;

/// `first` is LOCK:REC's record type and DTYP. LOCK:POLL reads the same port,
/// its FLNK's INPA in LOCK:REC's lock set.
fn records(first: &str) -> String {
    format!(
        r#"record({first}) field(INP, "@asyn(PORT,0)DATA") field(SCAN, "I/O Intr")
            field(FLNK, "LOCK:FWD") }}
        record(calc, "LOCK:FWD") {{ field(CALC, "VAL+1") }}
        record(ai, "LOCK:POLL") {{ field(DTYP, "asynFloat64") field(INP, "@asyn(PORT,0)MIN")
            field(FLNK, "LOCK:CP") }}
        record(calc, "LOCK:CP") {{ field(CALC, "VAL+1") field(INPA, "LOCK:FWD") }}"#
    )
}

/// The records on a port with no thread of its own, which its caller locks,
/// unless `can_block`.
async fn ioc(
    port: &str,
    can_block: bool,
    ty: ParamType,
    records: &str,
    on_go: impl FnMut(&mut PortDriverBase) + Send + 'static,
    on_min: impl FnMut() + Send + 'static,
) -> (Arc<PvDatabase>, PortHandle, Arc<Mutex<Vec<i32>>>) {
    let data = InterfaceMask::OCTET | InterfaceMask::INT32_ARRAY | InterfaceMask::ENUM;
    let mut base = PortDriverBase::new(
        port,
        1,
        PortFlags {
            can_block,
            ..PortFlags::default()
        },
        data | InterfaceMask::INT32 | InterfaceMask::FLOAT64 | InterfaceMask::DRV_USER,
        data | InterfaceMask::INT32 | InterfaceMask::FLOAT64,
    );
    for (reason, (name, ty)) in [
        ("DATA", ty),
        ("MIN", ParamType::Float64),
        ("GO", ParamType::Int32),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(base.create_param(name, ty).unwrap(), reason);
    }
    let written = Arc::new(Mutex::new(Vec::new()));
    let device = Device {
        written: written.clone(),
        base,
        on_go: Mutex::new(Box::new(on_go)),
        on_min: Mutex::new(Box::new(on_min)),
    };
    let (runtime, _join) = create_port_runtime_unclaimed(device, RuntimeConfig::default())
        .expect("port runtime starts");
    let handle = runtime.port_handle().clone();
    let owner = Arc::new(PvDatabase::new());
    register_port(port, handle.clone(), owner.scan_control().interrupt_gate())
        .expect("port name is free");
    drop(runtime);
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(owner)
        .db_string(&records.replace("PORT", port), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();
    (db, handle, written)
}

fn block_until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn wait_for(what: &str, db: &PvDatabase, field: &str, want: &EpicsValue) {
    let rec = db.get_record("LOCK:REC").unwrap();
    block_until(what, || {
        rec.read().record.get_field(field).as_ref() == Some(want)
    });
}

/// A synchronous dbPutField, made on this thread.
fn put(db: &PvDatabase, record: &str, field: &str, value: EpicsValue) {
    let held = db.lock_for_put(record, field, &value);
    db.put_record_field_from_ca_already_locked(held, value)
        .expect("put accepted");
}

/// LOCK:POLL holds the lock set and waits for the port, whose holder calls
/// LOCK:REC back: both return, and `field` comes to hold `want`.
async fn both_return(
    port: &str,
    ty: ParamType,
    first: &str,
    call_back: impl Fn(&mut PortDriverBase) + Send + 'static,
    (field, want): (&str, EpicsValue),
) {
    let (port_held, port_is_held) = mpsc::channel();
    let (set_held, set_is_held) = mpsc::channel::<()>();
    let (db, handle, _) = ioc(
        port,
        false,
        ty,
        &records(first),
        move |base| {
            port_held.send(()).unwrap();
            set_is_held.recv_timeout(FACT_BUDGET).unwrap();
            call_back(base);
        },
        || {},
    )
    .await;
    let (done, finished) = mpsc::channel();
    std::thread::spawn({
        let done = done.clone();
        move || {
            handle.write_int32_blocking(GO, 0, 1).unwrap();
            let _ = done.send("callback");
        }
    });
    port_is_held.recv_timeout(FACT_BUDGET).unwrap();
    std::thread::spawn({
        let db = db.clone();
        move || {
            let one = EpicsValue::Char(1);
            let held = db.lock_for_put("LOCK:POLL", "PROC", &one);
            set_held.send(()).unwrap();
            db.put_record_field_from_ca_already_locked(held, one)
                .expect("put accepted");
            let _ = done.send("read");
        }
    });
    for _ in 0..2 {
        finished
            .recv_timeout(FACT_BUDGET)
            .expect("the callback and the read return");
    }
    wait_for("the callback's value", &db, field, &want);
}

#[epics_base_rs::epics_test]
async fn an_array_callback_returns_while_its_lock_set_waits_for_the_port() {
    both_return(
        "lockArray",
        ParamType::Int32Array,
        r#"waveform, "LOCK:REC") { field(DTYP, "asynInt32ArrayIn") field(FTVL, "LONG")
            field(NELM, "4""#,
        |base| {
            base.do_callbacks_array(DATA, 0, ParamValue::Int32Array(Arc::from(&[1, 2][..])))
                .unwrap()
        },
        ("VAL", EpicsValue::LongArray(vec![1, 2].into())),
    )
    .await;
}

#[epics_base_rs::epics_test]
async fn an_octet_callback_returns_while_its_lock_set_waits_for_the_port() {
    both_return(
        "lockOctet",
        ParamType::Octet,
        r#"stringin, "LOCK:REC") { info(asyn:FIFO, "0") field(DTYP, "asynOctetRead""#,
        |base| {
            base.set_string_param(DATA, 0, "HELLO").unwrap();
            base.call_param_callbacks(0).unwrap();
        },
        ("VAL", EpicsValue::String("HELLO".into())),
    )
    .await;
}

/// No value follows the table.
#[epics_base_rs::epics_test]
async fn an_enum_callback_returns_while_its_lock_set_waits_for_the_port() {
    both_return(
        "lockEnum",
        ParamType::Int32,
        r#"mbbi, "LOCK:REC") { field(DTYP, "asynInt32""#,
        |base| base.do_callbacks_enum(DATA, 0, table("OFF", 5)).unwrap(),
        ("ZRST", EpicsValue::String("OFF".into())),
    )
    .await;
}

/// The first pass's FLNK is in the driver, the port and the lock set held,
/// when the second callback comes: it returns, and its value gets one pass.
#[epics_base_rs::epics_test]
async fn a_callback_during_the_pass_gets_one_more() {
    let passes = Arc::new(AtomicUsize::new(0));
    let port = LatePort::default();
    let (db, handle, _) = ioc(
        "lockDuring",
        false,
        ParamType::Int32Array,
        r#"record(waveform, "LOCK:REC") { field(DTYP, "asynInt32ArrayIn") field(FTVL, "LONG")
            field(NELM, "4") field(INP, "@asyn(PORT,0)DATA") field(SCAN, "I/O Intr")
            field(FLNK, "LOCK:POLL") }
        record(ai, "LOCK:POLL") { field(DTYP, "asynFloat64") field(INP, "@asyn(PORT,0)MIN") }"#,
        |_| {},
        {
            let (passes, port) = (passes.clone(), port.clone());
            move || {
                if passes.fetch_add(1, Ordering::SeqCst) == 0 {
                    call_back(port.get().unwrap(), [array(2)]);
                }
            }
        },
    )
    .await;
    let _ = port.set(handle.clone());
    for (fired, landed, want) in [(1, 2, 2), (3, 3, 3)] {
        call_back(&handle, [array(fired)]);
        block_until("the passes", || passes.load(Ordering::SeqCst) >= want);
        wait_for(
            "the newest value",
            &db,
            "VAL",
            &EpicsValue::LongArray(vec![landed].into()),
        );
        // Under the lock set no pass is in progress.
        drop(db.lock_for_put("LOCK:POLL", "PROC", &EpicsValue::Char(1)));
        assert_eq!(passes.load(Ordering::SeqCst), want);
    }
}

/// The records of a test whose driver calls LOCK:REC back while its process
/// reads SDIS, so between the store of a put and the process it starts, and
/// between a pass's taking of the lock set and its read.
fn called_back_in_sdis(rec: &str) -> String {
    format!(
        r#"record({rec} field(SDIS, "LOCK:POLL PP") field(DISV, "5") }}
        record(ai, "LOCK:POLL") {{ field(DTYP, "asynFloat64") field(INP, "@asyn(PORT,0)MIN") }}"#
    )
}

/// C's callback gets the lock once the put and its process are done: the
/// driver gets the put's value, and VAL then the callback's.
#[epics_base_rs::epics_test]
async fn a_readback_inside_a_put_lands_after_the_puts_process() {
    let port = LatePort::default();
    let (db, handle, written) = ioc(
        "lockPut",
        false,
        ParamType::Int32Array,
        &called_back_in_sdis(
            r#"aao, "LOCK:REC") { field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(PORT,0)DATA")
            field(FTVL, "LONG") field(NELM, "4") info(asyn:READBACK, "1")"#,
        ),
        |_| {},
        {
            let (port, mut called) = (port.clone(), false);
            move || {
                if let Some(port) = port.get()
                    && !std::mem::replace(&mut called, true)
                {
                    call_back(port, [array(7)]);
                }
            }
        },
    )
    .await;
    let _ = port.set(handle);
    put(
        &db,
        "LOCK:REC",
        "VAL",
        EpicsValue::LongArray(vec![9].into()),
    );
    assert_eq!(*written.lock().unwrap(), [9]);
    wait_for(
        "the readback",
        &db,
        "VAL",
        &EpicsValue::LongArray(vec![7].into()),
    );
}

/// The driver clips the value inside a queued write, the record's PACT set:
/// VAL shows what it was clipped to, and that is not written again.
#[epics_base_rs::epics_test]
async fn a_readback_inside_a_queued_write_reaches_val() {
    let (db, _handle, written) = ioc(
        "lockQueued",
        true,
        ParamType::Int32Array,
        r#"record(aao, "LOCK:REC") { field(DTYP, "asynInt32ArrayOut")
            field(OUT, "@asyn(PORT,0)DATA") field(FTVL, "LONG") field(NELM, "4")
            info(asyn:READBACK, "1") }"#,
        |_| {},
        || {},
    )
    .await;
    put(
        &db,
        "LOCK:REC",
        "VAL",
        EpicsValue::LongArray(vec![500].into()),
    );
    wait_for(
        "the clipped value",
        &db,
        "VAL",
        &EpicsValue::LongArray(vec![100].into()),
    );
    let rec = db.get_record("LOCK:REC").unwrap();
    block_until("the write's end", || !rec.read().is_processing());
    assert_eq!(*written.lock().unwrap(), [500]);
}

/// A table and a value come while the pass for an older value holds the lock
/// set; with a ring of one the pass takes the newer value, which converts
/// through the table that came before it. The table is posted.
#[epics_base_rs::epics_test]
async fn a_value_the_pass_takes_converts_through_the_table_before_it() {
    let port = LatePort::default();
    let int32 = |v| (InterfaceType::Int32, ParamValue::Int32(v));
    let (db, handle, _) = ioc(
        "lockTable",
        false,
        ParamType::Int32,
        &called_back_in_sdis(
            r#"mbbi, "LOCK:REC") { field(DTYP, "asynInt32") field(INP, "@asyn(PORT,0)DATA")
            field(SCAN, "I/O Intr") field(ZRVL, "1") info(asyn:FIFO, "1")"#,
        ),
        |_| {},
        {
            let (port, mut called) = (port.clone(), false);
            move || {
                if let Some(port) = port.get()
                    && !std::mem::replace(&mut called, true)
                {
                    let choices = table("OFF", 5);
                    let table = ParamValue::Enum { index: 0, choices };
                    call_back(port, [(InterfaceType::Enum, table), int32(5)]);
                }
            }
        },
    )
    .await;
    let _ = port.set(handle.clone());
    let mut properties = {
        let rec = db.get_record("LOCK:REC").unwrap();
        let mut inst = rec.write();
        inst.add_subscriber("VAL", 1, DbFieldType::Enum, 0x08)
            .expect("VAL is subscribable")
    };
    call_back(&handle, [int32(3)]);
    block_until("the table's post", || properties.try_recv().is_ok());
    let rec = db.get_record("LOCK:REC").unwrap();
    let field = |name| rec.read().record.get_field(name);
    assert_eq!(field("ZRST"), Some(EpicsValue::String("OFF".into())));
    assert_eq!(field("RVAL"), Some(EpicsValue::ULong(5)));
    assert_eq!(field("VAL"), Some(EpicsValue::Enum(0)));
}
