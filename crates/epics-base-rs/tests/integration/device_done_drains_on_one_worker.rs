//! Completions owed while a `DeviceDone` pass runs get a pass each and take no
//! other worker of the band, however many `callbackParallelThreads` gives it:
//! C's asyn callbacks process the record one at a time on the port thread
//! (devMcaAsyn.c:357-382).

use crate::declared_rows;

use std::collections::HashMap;
use std::sync::mpsc;
use std::sync::{Arc, Mutex};

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::{CallbackPriority, spawn_blocking_background};
use epics_base_rs::server::database::{DeviceDone, DeviceDoneSource};
use epics_base_rs::server::device_support::{
    DeviceReadOutcome, DeviceSupport, DeviceUdf, ReadStart,
};
use epics_base_rs::server::ioc_app::DeviceSupportContext;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{DbLinkType, Record};
use epics_base_rs::types::EpicsValue;
use fact_budget::FACT_BUDGET;

const PASSES: usize = 8;
const WORKERS: usize = 4;

type Queued = Arc<Mutex<Option<(DeviceDone, CallbackPriority)>>>;

/// Queues on the first pass; reads on every re-entered one, tells its number
/// and holds the first of them until `end_first` is dropped.
struct Queues {
    queued: Queued,
    passes: usize,
    ran: mpsc::Sender<usize>,
    end_first: Mutex<mpsc::Receiver<()>>,
}

impl DeviceSupport for Queues {
    fn read_begin(
        &mut self,
        _record: &mut dyn Record,
        done: &DeviceDoneSource<'_>,
    ) -> CaResult<ReadStart> {
        if done.pact() {
            return Ok(ReadStart::Synchronous);
        }
        *self.queued.lock().unwrap() = Some((done.device_done(), done.priority()));
        Ok(ReadStart::Pending)
    }
    fn read(&mut self, record: &mut dyn Record) -> CaResult<DeviceReadOutcome> {
        self.passes += 1;
        record.set_val(EpicsValue::Double(self.passes as f64))?;
        self.ran.send(self.passes).unwrap();
        let _ = self.end_first.get_mut().unwrap().recv();
        Ok(DeviceReadOutcome::computed(DeviceUdf::Defined))
    }
    fn write(&mut self, _record: &mut dyn Record) -> CaResult<()> {
        Ok(())
    }
    fn dtyp(&self) -> &str {
        "Queues"
    }
}

/// Holds `count` of `band`'s workers at once, behind all that is queued there.
fn meet_on(band: CallbackPriority, count: usize) {
    let (here, met) = mpsc::channel();
    let mut leave = Vec::new();
    for _ in 0..count {
        let here = here.clone();
        let (go, stay) = mpsc::channel::<()>();
        leave.push(go);
        drop(spawn_blocking_background(band, move |_| {
            here.send(()).unwrap();
            let _ = stay.recv();
        }));
        met.recv_timeout(FACT_BUDGET)
            .expect("a pass under way takes one worker");
    }
}

#[epics_macros_rs::epics_test]
async fn passes_owed_mid_run_take_no_other_worker() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    epics_base_rs::runtime::background::callback_executor::set_parallel_threads(WORKERS, None);
    let queued: Queued = Arc::default();
    let (ran_tx, ran) = mpsc::channel();
    let (end_first, first_ends) = mpsc::channel();
    let device = Mutex::new(Some(Queues {
        queued: Arc::clone(&queued),
        passes: 0,
        ran: ran_tx,
        end_first: Mutex::new(first_ends),
    }));
    let devices = [("ai", declared_rows::rows(&["Queues"], DbLinkType::Constant))];
    let (db, _) = IocBuilder::new()
        .register_dynamic_device_support(&devices, move |ctx: &DeviceSupportContext| {
            let device = (ctx.dtyp == "Queues").then(|| device.lock().unwrap().take())??;
            Some(Box::new(device) as Box<dyn DeviceSupport>)
        })
        .db_string(
            r#"record(ai, "AI") { field(DTYP, "Queues") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();

    db.process_record("AI").await.unwrap();
    let (done, band) = queued.lock().unwrap().take().expect("a read was queued");
    done.reprocess(band);
    assert_eq!(ran.recv_timeout(FACT_BUDGET), Ok(1));
    for _ in 1..PASSES {
        done.reprocess(band);
    }
    meet_on(band, WORKERS - 1);
    drop(end_first);
    for pass in 2..=PASSES {
        assert_eq!(ran.recv_timeout(FACT_BUDGET), Ok(pass));
    }
    meet_on(band, WORKERS);
    assert_eq!(ran.try_recv(), Err(mpsc::TryRecvError::Empty));
    assert_eq!(db.get_pv("AI").unwrap(), EpicsValue::Double(PASSES as f64));
}
