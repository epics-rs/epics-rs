//! An array output beside its driver's callbacks: a pass of its own writes
//! VAL, whatever callback waits, and the pass a callback asked for takes that
//! callback's value and writes nothing, also when it came inside the write.
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{
    BlockingBridge, CallbackPriority, sleep, spawn_blocking_background, timeout,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::iocsh::IocShell;
use epics_base_rs::server::iocsh::registry::CommandOutcome;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::types::{EpicsValue, WallTime};
use fact_budget::FACT_BUDGET;

type Writes = Arc<Mutex<Vec<(usize, Vec<i32>)>>>;

/// Takes no value above 8, and calls back what it took from inside the write;
/// of one below 0 it says nothing.
struct UpToEight {
    base: PortDriverBase,
    writes: Writes,
}

impl PortDriver for UpToEight {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32_array(&mut self, user: &AsynUser, data: &[i32]) -> AsynResult<()> {
        let written = (user.reason, data.to_vec());
        self.writes.lock().unwrap().push(written);
        if data[0] < 0 {
            return Ok(());
        }
        let took: Vec<i32> = data.iter().map(|&v| v.min(8)).collect();
        self.base.set_time_stamp(WallTime::now().into());
        self.base
            .do_callbacks_array(user.reason, user.addr, ParamValue::Int32Array(took.into()))
    }
}

/// Every way a driver callback reaches an array output, one parameter each.
fn records(port: &str) -> Vec<(String, String)> {
    let mut records = Vec::new();
    for (rtype, link) in [("aao", "OUT"), ("waveform", "INP")] {
        for fifo in ["0", "1", "4"] {
            for (by, asks) in [
                ("READBACK", r#"info(asyn:READBACK, "1")"#),
                ("IOINTR", r#"field(SCAN, "I/O Intr")"#),
            ] {
                let name = format!("{port}:{rtype}:{fifo}:{by}");
                let record = format!(
                    r#"record({rtype}, "{name}") {{ field(DTYP, "asynInt32ArrayOut")
                        field({link}, "@asyn({port},0)P{}") field(FTVL, "LONG")
                        field(TSE, "-2") field(NELM, "4") info(asyn:FIFO, "{fifo}") {asks} }}"#,
                    records.len()
                );
                records.push((name, record));
            }
        }
    }
    records
}

async fn ioc(port: &str, can_block: bool) -> (Arc<PvDatabase>, PortHandle, Writes, Vec<String>) {
    let mask = InterfaceMask::DRV_USER.or(InterfaceMask::INT32_ARRAY);
    let flags = PortFlags {
        can_block,
        ..PortFlags::default()
    };
    let (names, records): (Vec<_>, Vec<_>) = records(port).into_iter().unzip();
    let mut base = PortDriverBase::new(port, 1, flags, mask, mask);
    for n in 0..names.len() {
        base.create_param(&format!("P{n}"), ParamType::Int32Array)
            .unwrap();
    }
    let writes = Writes::default();
    let driver = UpToEight {
        base,
        writes: writes.clone(),
    };
    let (runtime, _actor) =
        create_port_runtime_unclaimed(driver, RuntimeConfig::default()).unwrap();
    let handle = runtime.port_handle().clone();
    let db = Arc::new(PvDatabase::new());
    asyn_rs::registry::register_port(port, handle.clone(), db.scan_control().interrupt_gate())
        .unwrap();
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(&records.concat(), &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();
    (db, handle, writes, names)
}

fn driver_update(port: &PortHandle, reason: usize, value: i32) {
    port.interrupts().notify(InterruptValue {
        reason,
        addr: 0,
        value: ParamValue::Int32Array([value].into()),
        iface: Some(InterfaceType::Int32Array),
        ..Default::default()
    });
}

/// Starts a pass of the record's own with `value`. A put of VAL processes a
/// Passive record alone (dbAccess.c, `dbPutField`).
async fn start(db: &PvDatabase, name: &str, value: i32) -> ProcessCompletion {
    let value = EpicsValue::LongArray(vec![value].into());
    let started = db.put_record_field_notify(name, "VAL", value).await;
    if !name.ends_with("IOINTR") {
        return started.unwrap();
    }
    let proc = EpicsValue::Char(1);
    let started = db.put_record_field_notify(name, "PROC", proc).await;
    started.unwrap()
}

/// [`start`], to the end of the pass.
async fn put(db: &PvDatabase, name: &str, value: i32) {
    ended(start(db, name, value).await).await;
}

async fn ended(pass: ProcessCompletion) {
    if let Some(done) = pass.into_handle() {
        timeout(FACT_BUDGET, done).await.unwrap().unwrap();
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

/// Every record comes to rest with `value`.
async fn all_hold(db: &PvDatabase, names: &[String], value: i32) {
    let want = vec![Some(EpicsValue::LongArray(vec![value].into())); names.len()];
    let held = || -> Vec<_> {
        let vals = names.iter().map(|name| {
            let rec = db.get_record(name).unwrap();
            let rec = rec.read();
            rec.record.val().filter(|_| !rec.is_processing())
        });
        vals.collect()
    };
    let _ = timeout(FACT_BUDGET, async {
        while held() != want {
            sleep(Duration::from_millis(1)).await;
        }
    })
    .await;
    assert_eq!(held(), want, "{names:?}");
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

#[epics_base_rs::epics_test]
async fn a_put_ahead_of_a_waiting_callback_is_written_at_once() {
    let (db, port, writes, names) = ioc("ARROWN", false).await;
    let band = hold_band();
    let mut passes = Vec::new();
    for (reason, name) in names.iter().enumerate() {
        driver_update(&port, reason, 5);
        passes.push(start(&db, name, 7).await);
    }
    let written: Vec<_> = (0..names.len()).map(|reason| (reason, vec![7])).collect();
    assert_eq!(
        *writes.lock().unwrap(),
        written,
        "each put, by its own pass"
    );

    drop(band);
    for pass in passes {
        ended(pass).await;
    }
    drop(hold_band());
    all_hold(&db, &names, 7).await;
    for reason in 0..names.len() {
        driver_update(&port, reason, 3);
    }
    all_hold(&db, &names, 3).await;
    drop(hold_band());
    assert_eq!(
        *writes.lock().unwrap(),
        written,
        "no callback's pass writes"
    );
}

async fn takes_what_came_inside_the_write(port: &str, can_block: bool) {
    let (db, _port, writes, names) = ioc(port, can_block).await;
    for name in &names {
        put(&db, name, 9).await;
    }
    all_hold(&db, &names, 8).await;
    drop(hold_band());
    let written: Vec<_> = (0..names.len()).map(|reason| (reason, vec![9])).collect();
    assert_eq!(*writes.lock().unwrap(), written);
}

#[epics_base_rs::epics_test]
async fn a_callback_inside_a_direct_write_is_taken() {
    takes_what_came_inside_the_write("ARRDIRECT", false).await;
}

#[epics_base_rs::epics_test]
async fn a_callback_inside_a_queued_write_is_taken() {
    takes_what_came_inside_the_write("ARRQUEUED", true).await;
}

/// With `asyn:FIFO` 0 the callback is in VAL before the write is over, whose
/// last pass posts it: with the callback's time, not the update's before it.
#[epics_base_rs::epics_test]
async fn the_end_of_a_queued_write_posts_the_callback_with_its_time() {
    let (db, port, _, names) = ioc("ARRTIME", true).await;
    for (reason, name) in names.iter().enumerate().filter(|(_, n)| n.contains(":0:")) {
        let mut events = DbSubscription::subscribe(&db, name).await.unwrap();
        driver_update(&port, reason, 5);
        timeout(FACT_BUDGET, events.recv_snapshot()).await.unwrap();
        let before = WallTime::now();
        put(&db, name, 9).await;
        let event = timeout(FACT_BUDGET, events.recv_snapshot()).await.unwrap();
        let event = event.unwrap().unwrap();
        assert_eq!(event.value, EpicsValue::LongArray(vec![8].into()), "{name}");
        assert!(event.timestamp >= before, "{name}: {:?}", event.timestamp);
    }
}

/// Every record follows its driver, by passes that write nothing.
async fn all_follow(db: &PvDatabase, port: &PortHandle, names: &[String], writes: &Writes) {
    let written = writes.lock().unwrap().clone();
    for reason in 0..names.len() {
        driver_update(port, reason, 5);
    }
    all_hold(db, names, 5).await;
    drop(hold_band());
    assert_eq!(*writes.lock().unwrap(), written);
}

/// The pass that ends a queued write finds SIMM set, so it ends the write
/// without a second call of the device support.
#[epics_base_rs::epics_test]
async fn a_queued_write_that_ends_in_simulation_holds_no_later_callback() {
    let (db, port, writes, names) = ioc("ARRSIMM", true).await;
    let band = hold_band();
    let mut passes = Vec::new();
    for name in &names {
        passes.push(start(&db, name, 9).await);
        let simm = format!("{name}.SIMM");
        db.put_pv(&simm, EpicsValue::Enum(1)).await.unwrap();
    }
    drop(band);
    for pass in passes {
        ended(pass).await;
    }
    drop(hold_band());
    for name in &names {
        let simm = format!("{name}.SIMM");
        db.put_pv(&simm, EpicsValue::Enum(0)).await.unwrap();
    }
    all_follow(&db, &port, &names, &writes).await;
}

/// The write is queued by the breakpoint's own thread, and ends past it.
#[epics_base_rs::epics_test]
async fn a_queued_write_let_go_from_a_breakpoint_holds_no_later_callback() {
    let (db, port, writes, names) = ioc("ARRBKPT", true).await;
    for name in &names {
        shell(&db, format!("dbb {name}")).await;
    }
    for name in &names {
        let pass = start(&db, name, 9).await;
        shell(&db, format!("dbp {name}")).await;
        shell(&db, format!("dbd {name}")).await;
        ended(pass).await;
    }
    all_hold(&db, &names, 8).await;
    all_follow(&db, &port, &names, &writes).await;
    let written: Vec<_> = (0..names.len()).map(|reason| (reason, vec![9])).collect();
    assert_eq!(*writes.lock().unwrap(), written);
}

/// The breakpoint's own thread runs each callback's pass, and the shell's the
/// ones still owed when the breakpoint goes.
#[epics_base_rs::epics_test]
async fn a_callback_put_off_by_a_breakpoint_is_taken_and_not_written() {
    for (name, last, go_on) in [("ARRDBC", 3, "dbc"), ("ARRDBD", 4, "dbd")] {
        let (db, port, writes, names) = ioc(name, false).await;
        for name in &names {
            shell(&db, format!("dbb {name}")).await;
        }
        for (reason, name) in names.iter().enumerate() {
            driver_update(&port, reason, 3);
            shell(&db, format!("dbp {name}")).await;
            if last != 3 {
                driver_update(&port, reason, last);
            }
            shell(&db, format!("{go_on} {name}")).await;
        }
        all_hold(&db, &names, last).await;
        assert_eq!(*writes.lock().unwrap(), []);
    }
}

/// The pass of a callback from before the write meets PACT and drops it. A
/// ring of one has by then given it up for the write's own, which stays.
async fn keeps_what_came_inside_the_write(port: &str, stopped: bool) {
    let (db, port, writes, names) = ioc(port, true).await;
    if stopped {
        for name in &names {
            shell(&db, format!("dbb {name}")).await;
        }
    }
    let band = hold_band();
    let mut passes = Vec::new();
    for (reason, name) in names.iter().enumerate() {
        driver_update(&port, reason, 5);
        passes.push(start(&db, name, 9).await);
        if stopped {
            shell(&db, format!("dbc {name}")).await;
        }
    }
    let begun = async {
        while writes.lock().unwrap().len() < names.len() {
            sleep(Duration::from_millis(1)).await;
        }
    };
    timeout(FACT_BUDGET, begun).await.expect("the writes");
    // Answered behind the last write, its callback sent.
    port.call_param_callbacks(0).await.unwrap();

    drop(band);
    drop(hold_band());
    if stopped {
        for name in &names {
            shell(&db, format!("dbd {name}")).await;
        }
    }
    for pass in passes {
        ended(pass).await;
    }
    all_hold(&db, &names, 8).await;
    let each: Vec<_> = (0..names.len()).map(|reason| (reason, vec![9])).collect();
    // Each breakpoint's thread starts its write by itself.
    writes.lock().unwrap().sort();
    assert_eq!(*writes.lock().unwrap(), each);
}

#[epics_base_rs::epics_test]
async fn a_callback_inside_a_write_outlasts_the_one_before_it() {
    keeps_what_came_inside_the_write("ARRPACT", false).await;
}

#[epics_base_rs::epics_test]
async fn a_callback_inside_a_write_outlasts_the_one_before_it_at_a_breakpoint() {
    keeps_what_came_inside_the_write("ARRSKIP", true).await;
}

/// A disabled record's callback goes by. The put after it is written, and the
/// next callback is taken by its own pass.
#[epics_base_rs::epics_test]
async fn a_callback_to_a_disabled_record_holds_up_no_put_and_no_callback() {
    let (db, port, writes, names) = ioc("ARRDISA", false).await;
    let disable = async |disa| {
        for name in &names {
            let disa = EpicsValue::Short(disa);
            db.put_pv(&format!("{name}.DISA"), disa).await.unwrap();
        }
    };
    disable(1).await;
    for reason in 0..names.len() {
        driver_update(&port, reason, 6);
    }
    drop(hold_band());
    disable(0).await;
    for name in &names {
        put(&db, name, 7).await;
    }
    all_hold(&db, &names, 7).await;
    let written: Vec<_> = (0..names.len()).map(|reason| (reason, vec![7])).collect();
    assert_eq!(*writes.lock().unwrap(), written);
    all_follow(&db, &port, &names, &writes).await;
}

/// The put joins the pass the breakpoint put off, and its write is later than
/// the callback the record still waits for.
#[epics_base_rs::epics_test]
async fn a_put_that_joins_a_put_off_callback_outlasts_it() {
    for (port, ends) in [("ARRJOIND", &["dbd"][..]), ("ARRJOINC", &["dbc", "dbd"])] {
        let (db, port, writes, names) = ioc(port, true).await;
        for name in &names {
            shell(&db, format!("dbb {name}")).await;
        }
        let mut passes = Vec::new();
        for (reason, name) in names.iter().enumerate() {
            driver_update(&port, reason, 5);
            shell(&db, format!("dbp {name}")).await;
            passes.push(start(&db, name, -1).await);
            for line in ends {
                shell(&db, format!("{line} {name}")).await;
            }
        }
        for pass in passes {
            ended(pass).await;
        }
        drop(hold_band());
        all_hold(&db, &names, -1).await;
        let each: Vec<_> = (0..names.len()).map(|reason| (reason, vec![-1])).collect();
        writes.lock().unwrap().sort();
        assert_eq!(*writes.lock().unwrap(), each);
    }
}

/// A callback waits in the ring, a put is written to its end on another band,
/// then the callback's pass comes. It takes the callback on a port that does
/// not block; a queued write dropped it as it started. With FIFO 0 the put's
/// value lies over the callback's in the record.
#[epics_base_rs::epics_test]
async fn a_pass_later_than_a_whole_write_takes_no_callback_the_queued_write_overtook() {
    for (port, can_block, ring_ends_at) in [("ARRLATE", false, 5), ("ARREARLY", true, -1)] {
        let (db, port, writes, names) = ioc(port, can_block).await;
        let band = hold_band();
        let mut passes = Vec::new();
        for (reason, name) in names.iter().enumerate() {
            driver_update(&port, reason, 5);
            let prio = EpicsValue::String("HIGH".into());
            db.put_pv(&format!("{name}.PRIO"), prio).await.unwrap();
            passes.push(start(&db, name, -1).await);
            let rec = db.get_record(name).unwrap();
            timeout(FACT_BUDGET, async {
                while rec.read().is_processing() {
                    sleep(Duration::from_millis(1)).await;
                }
            })
            .await
            .unwrap();
        }
        drop(band);
        for pass in passes {
            ended(pass).await;
        }
        drop(hold_band());
        let (direct, ring): (Vec<_>, Vec<_>) =
            names.iter().cloned().partition(|n| n.contains(":0:"));
        all_hold(&db, &direct, -1).await;
        all_hold(&db, &ring, ring_ends_at).await;
        let each: Vec<_> = (0..names.len()).map(|reason| (reason, vec![-1])).collect();
        writes.lock().unwrap().sort();
        assert_eq!(*writes.lock().unwrap(), each);
    }
}
