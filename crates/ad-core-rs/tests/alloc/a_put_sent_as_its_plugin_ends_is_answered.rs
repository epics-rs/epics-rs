//! A put handed to a plugin whose frame panics at that moment is answered,
//! with the port and its other puts going on: the send of one is stalled
//! as it gets the memory for its message, while the data loop ends.

use std::ops::Range;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::task::{Context, Waker};
use std::thread::JoinHandle;

use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverPool, NDArrayPool};
use ad_core_rs::plugin::runtime::{
    ASYN_CANBLOCK, DEFAULT_PLUGIN_THREADS, NDPluginProcess, ProcessResult, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use alloc_count::stall::{Gate, wait_for};
use asyn_rs::interrupt::InterruptFilter;
use asyn_rs::port::{InterfaceMask, PortFlags};
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;
use epics_libcom_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;

const PUTS: usize = 40;
/// How many are sent before the stalled one.
const BEFORE: usize = 33;
/// The size of a message, between those of what the port's own work takes.
const MESSAGE: Range<usize> = 72..96;

/// Its first frame is the one a put runs again, which panics.
struct Panics {
    ran: AtomicBool,
    entered: mpsc::SyncSender<()>,
    go: Mutex<mpsc::Receiver<()>>,
}

impl NDPluginProcess for Panics {
    const ASYN_FLAGS: PortFlags = ASYN_CANBLOCK;
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
    const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;
    fn process_array(&self, _array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        if !self.ran.swap(true, Ordering::Relaxed) {
            return ProcessResult::empty();
        }
        let _ = self.entered.send(());
        let _ = self.go.lock().unwrap().recv_timeout(FACT_BUDGET);
        panic!("the frame's");
    }
    fn plugin_type(&self) -> &str {
        "Panics"
    }
}

#[test]
fn a_put_in_flight_at_the_panic_is_answered() {
    let (entered, inside) = mpsc::sync_channel(1);
    let (go, waits) = mpsc::channel();
    let claim = asyn_rs::asyn_record::claim_port("PUTENDS").unwrap();
    let (plugin, _data_loop) = create_plugin_runtime(
        &claim,
        Panics {
            ran: AtomicBool::new(false),
            entered,
            go: Mutex::new(waits),
        },
        0,
        4,
        0,
        "",
        Arc::new(WiringRegistry::new()),
        DEFAULT_PLUGIN_THREADS,
    );
    // An IOC past iocInit, whose callParamCallbacks post.
    let init = InterruptGate::opened();
    let port = plugin.port_runtime().port_handle();
    claim.publish(port.clone(), &init).unwrap();
    let of = &plugin.plugin_params;
    // The data loop's own thread runs the frame of a put, and ends with it.
    for on in [of.enable_callbacks, of.blocking_callbacks] {
        port.write_int32_blocking(on, 0, 1).unwrap();
    }
    assert!(plugin.wait_params_applied(FACT_BUDGET));
    let frame = DriverPool::standalone(0)
        .alloc(vec![NDDimension::new(4)], NDDataType::UInt16)
        .unwrap();
    test_block_on(plugin.array_sender().publish(frame));
    // The port's thread is the one that hands the puts on, and the one armed.
    let gate = Gate::leaked();
    let counter = plugin.ndarray_params.array_counter;
    let filter = InterruptFilter {
        reason: Some(counter),
        ..InterruptFilter::default()
    };
    let _arms = port
        .interrupts()
        .register_sync_callback(filter, move |_| gate.arm_this_thread_within(MESSAGE))
        .unwrap();
    let (answered, answers) = mpsc::channel();
    let (puts, process_plugin) = (port.clone(), of.process_plugin);
    std::thread::spawn(move || {
        let mut sent = Vec::new();
        for n in 0..PUTS {
            if n == BEFORE {
                // Not what the frame counted, or nothing is posted.
                test_block_on(puts.write_int32(counter, 0, 1000)).unwrap();
            }
            let mut put = Box::pin(puts.write_int32(process_plugin, 0, 1));
            let mut cx = Context::from_waker(Waker::noop());
            if put.as_mut().poll(&mut cx).is_pending() {
                sent.push(put);
            }
            // The port is past the put, which waits for its frame.
            test_block_on(puts.read_int32(counter, 0)).unwrap();
            if n == 0 {
                inside.recv_timeout(FACT_BUDGET).expect("no frame ran");
            }
        }
        for put in sent {
            let _ = test_block_on(put);
        }
        let _ = answered.send(());
    });
    gate.wait_stalled("no put allocated");

    drop(go);
    // The loop acknowledges none of these any more: one that is back was
    // refused.
    let mut asks = Vec::new();
    let refused = || {
        let plugin = plugin.clone();
        let ask = move || plugin.wait_params_applied(FACT_BUDGET);
        asks.push(std::thread::spawn(ask));
        asks.iter().any(JoinHandle::is_finished)
    };
    wait_for(refused, "the data loop never ended");
    gate.release();
    answers
        .recv_timeout(FACT_BUDGET)
        .expect("a put was never answered");
}
