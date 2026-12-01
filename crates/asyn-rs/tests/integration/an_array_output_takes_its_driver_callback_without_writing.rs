//! An asyn array output on `SCAN "I/O Intr"` without `asyn:READBACK` takes a
//! driver callback's value and writes nothing: C's interrupt callback
//! scanOnce's the output (devAsynXXXArray.cpp:426-427, :453-454) and its
//! process queues the write only when no callback value is waiting (:288-298).
#![cfg(feature = "epics")]

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::InterfaceMask;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DbFieldType, EpicsValue};

struct Device {
    base: PortDriverBase,
    writes: Arc<AtomicUsize>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32_array(&mut self, _: &AsynUser, _: &[i32]) -> AsynResult<()> {
        self.writes.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

// C binds an aao through OUT and a waveform (`asynInt32ArrayWfOut`) through
// INP; each with the default ringSize 0 and with a ring.
const RECORDS: &str = r#"
record(aao, "ARROUT:AAO") { field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(ARROUT,0,1)ARR") field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4") }
record(aao, "ARROUT:AAO_RING") { field(DTYP, "asynInt32ArrayOut") field(OUT, "@asyn(ARROUT,0,1)ARR") field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4") info(asyn:FIFO, "4") }
record(waveform, "ARROUT:WF") { field(DTYP, "asynInt32ArrayOut") field(INP, "@asyn(ARROUT,0,1)ARR") field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4") }
record(waveform, "ARROUT:WF_RING") { field(DTYP, "asynInt32ArrayOut") field(INP, "@asyn(ARROUT,0,1)ARR") field(SCAN, "I/O Intr") field(FTVL, "LONG") field(NELM, "4") info(asyn:FIFO, "4") }
"#;

const NAMES: [&str; 4] = [
    "ARROUT:AAO",
    "ARROUT:AAO_RING",
    "ARROUT:WF",
    "ARROUT:WF_RING",
];

fn port(db: &PvDatabase, writes: Arc<AtomicUsize>) -> PortRuntimeHandle {
    let mut base = PortDriverBase::new(
        "ARROUT",
        1,
        PortFlags::default(),
        InterfaceMask::DRV_USER.or(InterfaceMask::INT32_ARRAY),
        InterfaceMask::INT32_ARRAY,
    );
    base.create_param("ARR", ParamType::Int32Array).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Device { base, writes }, RuntimeConfig::default()).unwrap();
    asyn_rs::registry::register_port(
        "ARROUT",
        runtime.port_handle().clone(),
        db.scan_control().interrupt_gate(),
    )
    .unwrap();
    runtime
}

fn val(db: &PvDatabase, name: &str) -> Option<EpicsValue> {
    db.get_record(name).unwrap().read().record.get_field("VAL")
}

#[derive(Debug)]
enum Seen {
    /// The driver took a write.
    Write,
    /// A record's callback pass posted VAL; `left` records have not yet.
    Posted { left: usize },
}

#[epics_base_rs::epics_test]
async fn an_array_output_takes_its_driver_callback_without_writing() {
    let writes = Arc::new(AtomicUsize::new(0));
    let db = Arc::new(PvDatabase::new());
    let runtime = port(&db, writes.clone());
    let (db, _) = asyn_rs::adapter::register_asyn_device_support_for_builder(IocBuilder::new())
        .with_database(db)
        .db_string(RECORDS, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.scan_control().run();

    let mut posts: Vec<_> = NAMES
        .iter()
        .map(|&name| {
            db.get_record(name)
                .unwrap()
                .write()
                .add_subscriber("VAL", 1, DbFieldType::Long, 0x07)
                .expect("VAL is subscribable")
        })
        .collect();
    runtime.port_handle().interrupts().notify(InterruptValue {
        reason: 0,
        addr: 0,
        value: ParamValue::Int32Array(vec![1, 2, 3].into()),
        iface: Some(InterfaceType::Int32Array),
        ..Default::default()
    });
    let want = Some(EpicsValue::LongArray(vec![1, 2, 3].into()));
    for name in NAMES {
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while val(&db, name) != want && Instant::now() < deadline {
            epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(val(&db, name), want, "{name} takes the callback value");
    }
    // MPST Always: each record's callback pass posts VAL after its dset
    // call, which on a port that cannot block writes inside the pass.
    fact_budget::barrier::until_async(
        "no callback value goes back to the driver",
        |s| matches!(s, Seen::Write),
        |s| matches!(s, Seen::Posted { left: 0 }),
        async |remaining| {
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(remaining);
            loop {
                let posted = posts.iter_mut().position(|r| r.try_recv().is_ok());
                if writes.load(Ordering::SeqCst) > 0 {
                    return Some(Seen::Write);
                }
                if let Some(at) = posted {
                    posts.swap_remove(at);
                    return Some(Seen::Posted { left: posts.len() });
                }
                if Instant::now() >= deadline {
                    return None;
                }
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
            }
        },
    )
    .await;
}
