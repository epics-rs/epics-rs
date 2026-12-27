//! An `asyn:READBACK` output on a blocking port whose driver fires callbacks
//! inside the write. C devAsyn counts a callback that arrives while the queued
//! write holds the record (`numDeferredOutputCallbacks`, devAsynInt32.c:607-613)
//! and requests one process per count from the bottom of each later
//! `processXxx` (:1013-1018), so the record ends at the driver's last value.
//! Here each callback's readback pass found PACT and dropped its ring entry: a
//! busy NDFileHDF5 `WriteFile` ended at "Write" where C ends at "Done".
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::{Arc, Mutex, mpsc};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::ParamSetValue;
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{
    BlockingBridge, CallbackPriority, sleep, spawn_blocking_background, timeout,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

/// What reached the device, as (parameter, value).
type Writes = Arc<Mutex<Vec<(usize, String)>>>;

/// Every write is a busy one: the parameter reads the written value, then
/// the idle one, each posted while the write still runs. With `silent`, a
/// write is noted there and posts nothing.
struct Busy {
    base: PortDriverBase,
    silent: Option<Writes>,
}

impl Busy {
    fn post(&mut self, addr: i32, set: impl Fn(&mut PortDriverBase)) -> AsynResult<()> {
        set(&mut self.base);
        self.base.call_param_callbacks(addr)
    }

    fn noted(&self, reason: usize, value: impl ToString) -> bool {
        let Some(writes) = &self.silent else {
            return false;
        };
        writes.lock().unwrap().push((reason, value.to_string()));
        true
    }
}

impl PortDriver for Busy {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let (r, a) = (user.reason, user.addr);
        if self.noted(r, value) {
            return Ok(());
        }
        self.post(a, |b| b.set_int32_param(r, a, value).unwrap())?;
        self.post(a, |b| b.set_int32_param(r, a, 0).unwrap())
    }
    fn write_int64(&mut self, user: &mut AsynUser, value: i64) -> AsynResult<()> {
        let (r, a) = (user.reason, user.addr);
        if self.noted(r, value) {
            return Ok(());
        }
        self.post(a, |b| b.set_int64_param(r, a, value).unwrap())?;
        self.post(a, |b| b.set_int64_param(r, a, 0).unwrap())
    }
    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        let (r, a) = (user.reason, user.addr);
        if self.noted(r, value) {
            return Ok(());
        }
        self.post(a, |b| b.set_float64_param(r, a, value).unwrap())?;
        self.post(a, |b| b.set_float64_param(r, a, 0.0).unwrap())
    }
    fn write_uint32_digital(
        &mut self,
        user: &mut AsynUser,
        value: u32,
        mask: u32,
    ) -> AsynResult<()> {
        let (r, a) = (user.reason, user.addr);
        if self.noted(r, value) {
            return Ok(());
        }
        self.post(a, |b| b.set_uint32_param(r, a, value, mask, 0).unwrap())?;
        self.post(a, |b| b.set_uint32_param(r, a, 0, mask, 0).unwrap())
    }
    fn write_octet(&mut self, user: &mut AsynUser, data: &[u8]) -> AsynResult<usize> {
        let (r, a) = (user.reason, user.addr);
        if self.noted(r, String::from_utf8_lossy(data)) {
            return Ok(data.len());
        }
        self.post(a, |b| b.set_string_param(r, a, data).unwrap())?;
        self.post(a, |b| b.set_string_param(r, a, "Done").unwrap())?;
        Ok(data.len())
    }
}

fn port(name: &str, db: &PvDatabase, silent: Option<Writes>) -> PortRuntimeHandle {
    let mut base = PortDriverBase::new(
        name,
        1,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
        InterfaceMask::INT32
            | InterfaceMask::UINT32_DIGITAL
            | InterfaceMask::FLOAT64
            | InterfaceMask::OCTET
            | InterfaceMask::ENUM
            | InterfaceMask::INT64
            | InterfaceMask::DRV_USER,
        InterfaceMask::INT32
            | InterfaceMask::UINT32_DIGITAL
            | InterfaceMask::FLOAT64
            | InterfaceMask::OCTET
            | InterfaceMask::ENUM
            | InterfaceMask::INT64,
    );
    for (param, ty) in [
        ("I32", ParamType::Int32),
        ("I64", ParamType::Int64),
        ("F64", ParamType::Float64),
        ("U32", ParamType::UInt32Digital),
        ("MSG", ParamType::Octet),
    ] {
        base.create_param(param, ty).unwrap();
    }
    let driver = Busy { base, silent };
    let (runtime, _actor) =
        create_port_runtime_unclaimed(driver, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        name,
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    runtime
}

/// One `asyn:READBACK` output per devAsyn file that defers.
fn records(port: &str) -> String {
    [
        ("bo", "BO", "asynInt32", format!("@asyn({port},0,1)I32")),
        (
            "int64out",
            "I64",
            "asynInt64",
            format!("@asyn({port},0,1)I64"),
        ),
        ("ao", "AO", "asynFloat64", format!("@asyn({port},0,1)F64")),
        (
            "bo",
            "BOD",
            "asynUInt32Digital",
            format!("@asynMask({port},0,0x1,1)U32"),
        ),
        (
            "stringout",
            "SO",
            "asynOctetWrite",
            format!("@asyn({port},0,1)MSG"),
        ),
    ]
    .iter()
    .map(|(rtyp, name, dtyp, out)| {
        format!(
            "record({rtyp}, \"{name}\") {{ field(DTYP, \"{dtyp}\") field(OUT, \"{out}\") \
             info(asyn:READBACK, \"1\") }}\n"
        )
    })
    .chain([FANOUT.into()])
    .collect()
}

/// Processes every one of [`records`].
const FANOUT: &str = r#"record(fanout, "B") { field(LNK1, "BO") field(LNK2, "I64")
    field(LNK3, "AO") field(LNK4, "BOD") field(LNK5, "SO") }
"#;

async fn settled(db: &PvDatabase, name: &str, want: &EpicsValue) -> EpicsValue {
    let mut got = db.get_pv(name).unwrap();
    for _ in 0..400 {
        let idle = !db.get_record(name).unwrap().read().is_processing();
        if idle && &got == want {
            break;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        got = db.get_pv(name).unwrap();
    }
    got
}

async fn ioc(name: &str) -> (Arc<PvDatabase>, PortRuntimeHandle) {
    ioc_with(name, None).await
}

async fn ioc_with(name: &str, silent: Option<Writes>) -> (Arc<PvDatabase>, PortRuntimeHandle) {
    let db = Arc::new(PvDatabase::new());
    let rt = port(name, &db, silent);
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(&records(name), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    // iocInit's `interruptAccept`: the driver's callbacks deliver from here.
    db.scan_control().run();
    (db, rt)
}

#[epics_base_rs::epics_test]
async fn a_readback_during_a_queued_write_ends_at_the_drivers_last_value() {
    let (db, _rt) = ioc("RBKDEFER").await;
    for (name, put, idle) in [
        ("BO", EpicsValue::Enum(1), EpicsValue::Enum(0)),
        ("I64", EpicsValue::Int64(7), EpicsValue::Int64(0)),
        ("AO", EpicsValue::Double(2.5), EpicsValue::Double(0.0)),
        ("BOD", EpicsValue::Enum(1), EpicsValue::Enum(0)),
        (
            "SO",
            EpicsValue::String("Write".into()),
            EpicsValue::String("Done".into()),
        ),
    ] {
        db.put_record_field_from_ca_no_notify(name, "VAL", put)
            .await
            .unwrap();
        assert_eq!(settled(&db, name, &idle).await, idle, "{name}");
    }
}

/// The records' callback band, held until the sender drops.
fn hold_band() -> mpsc::Sender<()> {
    let (started, starts) = mpsc::channel();
    let (release, released) = mpsc::channel::<()>();
    spawn_blocking_background(CallbackPriority::Low, move |_| {
        started.send(()).unwrap();
        let _ = released.recv();
    });
    starts.recv_timeout(FACT_BUDGET).expect("the band is free");
    release
}

/// Simulation and IVOA each end a queued write without the second `write_ao`.
#[epics_base_rs::epics_test]
async fn a_queued_write_ended_without_its_device_support_defers_no_longer() {
    let (db, rt) = ioc("RBKENDS").await;
    // A dbPut, which processes nothing.
    let put = async |field: &str, value| db.put_pv(&format!("AO.{field}"), value).await.unwrap();
    put("HHSV", EpicsValue::Enum(3)).await;
    put("IVOA", EpicsValue::Enum(1)).await;
    for (field, ends, goes_on) in [
        ("SIMM", EpicsValue::Enum(1), EpicsValue::Enum(0)),
        ("HIHI", EpicsValue::Double(1.0), EpicsValue::Double(100.0)),
    ] {
        put("HIHI", EpicsValue::Double(100.0)).await;
        // The write ends on the record's band.
        let release = hold_band();
        let write = db.put_record_field_notify("AO", "VAL", EpicsValue::Double(2.5));
        let ended = write.await.unwrap().into_handle().expect("the port blocks");
        put(field, ends).await;
        drop(release);
        timeout(FACT_BUDGET, ended).await.unwrap().unwrap();
        put(field, goes_on).await;

        rt.port_handle().interrupts().notify(InterruptValue {
            reason: 2,
            addr: 0,
            value: ParamValue::Float64(3.0),
            iface: Some(InterfaceType::Float64),
            ..Default::default()
        });
        let want = EpicsValue::Double(3.0);
        assert_eq!(settled(&db, "AO", &want).await, want, "{field}");
    }
}

/// Gives the shell `line` until it is taken: `dbp` is, once the record stopped.
async fn shell(db: &Arc<PvDatabase>, line: String) {
    let taken = || {
        let (db, bridge, line) = (db.clone(), BlockingBridge::capture(), line.clone());
        let shell = std::thread::spawn(move || IocShell::new(db, bridge).execute_line(&line));
        matches!(shell.join().unwrap(), Ok(CommandOutcome::Continue))
    };
    let run = async {
        while !taken() {
            sleep(Duration::from_millis(1)).await;
        }
    };
    timeout(FACT_BUDGET, run).await.expect(&line);
}

/// A driver value for each of [`records`], and VAL with it.
fn moves() -> [(&'static str, ParamSetValue, EpicsValue); 5] {
    let set = |reason, value| ParamSetValue::Value {
        reason,
        addr: 0,
        value,
    };
    [
        ("BO", set(0, ParamValue::Int32(1)), EpicsValue::Enum(1)),
        ("I64", set(1, ParamValue::Int64(7)), EpicsValue::Int64(7)),
        (
            "AO",
            set(2, ParamValue::Float64(3.0)),
            EpicsValue::Double(3.0),
        ),
        (
            "BOD",
            ParamSetValue::UInt32Digital {
                reason: 3,
                addr: 0,
                value: 1,
                mask: 1,
                interrupt_mask: 0,
            },
            EpicsValue::Enum(1),
        ),
        (
            "SO",
            set(4, ParamValue::Octet(b"moved".to_vec().into())),
            EpicsValue::String("moved".into()),
        ),
    ]
}

/// `moved` in the driver, its callback on the way to the record.
async fn driver_sets(rt: &PortRuntimeHandle, moved: ParamSetValue) {
    let port = rt.port_handle();
    port.set_params_blocking(0, vec![moved]).unwrap();
    port.call_param_callbacks(0).await.unwrap();
}

/// C drops it and writes the old setpoint to the device again
/// (devAsynInt32.c:632-640), which here would end the record at `Busy`'s idle
/// value.
#[epics_base_rs::epics_test]
async fn a_readback_put_off_by_a_breakpoint_reaches_its_record() {
    let (db, rt) = ioc("RBKBKPT").await;
    db.build_lock_sets();
    for (name, moved, want) in moves() {
        shell(&db, format!("dbb {name}")).await;
        driver_sets(&rt, moved).await;
        drop(hold_band());
        shell(&db, format!("dbp {name}")).await;
        shell(&db, format!("dbc {name}")).await;
        assert_eq!(settled(&db, name, &want).await, want, "{name}");
    }
}

/// Another value for each of [`records`], and the device's words for it.
fn puts() -> [(&'static str, EpicsValue, &'static str); 5] {
    [
        ("BO", EpicsValue::Enum(0), "0"),
        ("I64", EpicsValue::Int64(9), "9"),
        ("AO", EpicsValue::Double(9.0), "9"),
        ("BOD", EpicsValue::Enum(0), "0"),
        ("SO", EpicsValue::String("put".into()), "put"),
    ]
}

/// Each record keeps its put, wrote it once, and writes it again when asked.
async fn the_puts_stand(db: &Arc<PvDatabase>, writes: &Writes) {
    let once: Vec<_> = (0..5).map(|r| (r, puts()[r].2.to_string())).collect();
    let written = || {
        let mut written = writes.lock().unwrap().clone();
        written.sort();
        written
    };
    let _ = timeout(FACT_BUDGET, async {
        while written().len() < once.len() {
            sleep(Duration::from_millis(1)).await;
        }
    })
    .await;
    assert_eq!(written(), once);
    for (name, want, _) in puts() {
        assert_eq!(settled(db, name, &want).await, want, "{name}");
    }
    drop(hold_band());
    for (name, want, _) in puts() {
        let proc = db.put_record_field_notify(name, "PROC", EpicsValue::Char(1));
        if let Some(done) = proc.await.unwrap().into_handle() {
            timeout(FACT_BUDGET, done).await.unwrap().unwrap();
        }
        assert_eq!(db.get_pv(name).unwrap(), want, "{name}");
        let sevr = db.get_pv(format!("{name}.SEVR")).unwrap();
        assert_eq!(sevr, EpicsValue::Short(0), "{name}");
    }
    let twice: Vec<_> = once.iter().flat_map(|w| [w.clone(), w.clone()]).collect();
    assert_eq!(written(), twice);
}

/// The put joins the pass the breakpoint put off, and its write is later than
/// the readback the record still waits for.
#[epics_base_rs::epics_test]
async fn a_put_that_joins_a_put_off_readback_outlasts_it() {
    for (port, ends) in [("RBKJOIND", &["dbd"][..]), ("RBKJOINC", &["dbc", "dbd"])] {
        let writes = Writes::default();
        let (db, rt) = ioc_with(port, Some(writes.clone())).await;
        db.build_lock_sets();
        for (name, ..) in puts() {
            shell(&db, format!("dbb {name}")).await;
        }
        for ((name, moved, _), (_, value, _)) in moves().into_iter().zip(puts()) {
            driver_sets(&rt, moved).await;
            drop(hold_band());
            shell(&db, format!("dbp {name}")).await;
            db.put_record_field_from_ca_no_notify(name, "VAL", value)
                .await
                .unwrap();
            for line in ends {
                shell(&db, format!("{line} {name}")).await;
            }
        }
        the_puts_stand(&db, &writes).await;
    }
}

/// The breakpoint's thread starts the writes by FLNK, then comes to the
/// readbacks from before them.
#[epics_base_rs::epics_test]
async fn a_write_by_the_breakpoints_thread_outlasts_the_readback_before_it() {
    for (port, end) in [("RBKFLNKC", "dbc"), ("RBKFLNKD", "dbd")] {
        let writes = Writes::default();
        let (db, rt) = ioc_with(port, Some(writes.clone())).await;
        db.build_lock_sets();
        shell(&db, "dbb B".into()).await;
        db.put_record_field_from_ca_no_notify("B", "PROC", EpicsValue::Char(1))
            .await
            .unwrap();
        shell(&db, "dbp B".into()).await;
        for ((name, moved, _), (_, value, _)) in moves().into_iter().zip(puts()) {
            driver_sets(&rt, moved).await;
            db.put_pv(&format!("{name}.VAL"), value).await.unwrap();
        }
        drop(hold_band());
        shell(&db, format!("{end} B")).await;
        the_puts_stand(&db, &writes).await;
    }
}

/// No write starts, so the callback that waited is taken as ever.
#[epics_base_rs::epics_test]
async fn a_refused_write_overtakes_no_readback() {
    let writes = Writes::default();
    let (db, rt) = ioc_with("RBKREFUSE", Some(writes.clone())).await;
    let band = hold_band();
    for (_, moved, _) in moves() {
        driver_sets(&rt, moved).await;
    }
    rt.port_handle().set_enable(-1, false).unwrap();
    for (name, value, _) in puts() {
        let put = db.put_record_field_from_ca_no_notify(name, "VAL", value);
        let _ = put.await;
    }
    drop(band);
    for (name, _, want) in moves() {
        assert_eq!(settled(&db, name, &want).await, want, "{name}");
    }
    assert_eq!(*writes.lock().unwrap(), []);
}
