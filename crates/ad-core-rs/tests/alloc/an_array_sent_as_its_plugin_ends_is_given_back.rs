//! An array published to a plugin whose data loop ends at that moment does
//! not stay in the queue while its driver lives on: a blocking publish comes
//! back, a queued array is counted off its driver. The send is stalled
//! meanwhile as it gets the memory for its message, with others in the queue,
//! which the data loop, held in a frame, has left there.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};

use ad_core_rs::ndarray::{NDArray, NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool, NDArrayPool, PublishedArray};
use ad_core_rs::plugin::channel::PublishOutcome;
use ad_core_rs::plugin::runtime::{
    ASYN_CANBLOCK, DEFAULT_PLUGIN_THREADS, NDPluginProcess, ProcessResult, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use alloc_count::stall::{Gate, wait_for};
use asyn_rs::port::{InterfaceMask, PortFlags};
use epics_libcom_rs::runtime::task::test_block_on;
use fact_budget::FACT_BUDGET;

/// How many are in the queue before it.
const BEFORE: usize = 32;
/// A message has more than this, and the place for its answer less.
const MESSAGE: usize = 80;
const QUEUE_SIZE: i32 = 100;

struct Frames {
    held: Arc<AtomicBool>,
    panics: bool,
    entered: mpsc::SyncSender<()>,
    go: Mutex<mpsc::Receiver<()>>,
}

impl NDPluginProcess for Frames {
    const ASYN_FLAGS: PortFlags = ASYN_CANBLOCK;
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
    const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;
    fn process_array(&self, _array: &Arc<NDArray>, _pool: &NDArrayPool) -> ProcessResult {
        if self.held.swap(false, Ordering::Relaxed) {
            let _ = self.entered.send(());
            let _ = self.go.lock().unwrap().recv_timeout(FACT_BUDGET);
            assert!(!self.panics, "the frame's");
        }
        ProcessResult::empty()
    }
    fn plugin_type(&self) -> &str {
        "Frames"
    }
}

#[derive(PartialEq)]
enum End {
    /// Its port is stopped and its handle dropped.
    Stopped,
    /// The frame of a ProcessPlugin put panics, on the data loop's thread.
    Panicked,
}

fn frame(pool: &DriverPool) -> DriverArray {
    pool.alloc(vec![NDDimension::new(4)], NDDataType::UInt16)
        .unwrap()
}

fn an_array_in_flight(name: &str, end: End, blocking: bool) {
    let (entered, inside) = mpsc::sync_channel(1);
    let (go, waits) = mpsc::channel();
    let held = Arc::new(AtomicBool::new(false));
    let claim = asyn_rs::asyn_record::claim_port(name).unwrap();
    let (plugin, _data_loop) = create_plugin_runtime(
        &claim,
        Frames {
            held: Arc::clone(&held),
            panics: end == End::Panicked,
            entered,
            go: Mutex::new(waits),
        },
        0,
        QUEUE_SIZE,
        0,
        "",
        Arc::new(WiringRegistry::new()),
        DEFAULT_PLUGIN_THREADS,
    );
    let port = plugin.port_runtime().port_handle().clone();
    let of = &plugin.plugin_params;
    for on in [of.enable_callbacks, of.blocking_callbacks] {
        port.write_int32_blocking(on, 0, 1).unwrap();
    }
    assert!(plugin.wait_params_applied(FACT_BUDGET));
    // The one its driver's port holds.
    let sender = plugin.array_sender().clone();
    let driver = DriverPool::standalone(0);
    test_block_on(sender.publish(frame(&driver)));
    held.store(true, Ordering::Relaxed);
    let (put, process_plugin) = (port.clone(), of.process_plugin);
    std::thread::spawn(move || test_block_on(put.write_int32(process_plugin, 0, 1)));
    inside.recv_timeout(FACT_BUDGET).expect("no frame ran");
    port.write_int32_blocking(of.blocking_callbacks, 0, 0)
        .unwrap();
    for _ in 0..BEFORE {
        let queued = test_block_on(sender.publish(frame(&driver)));
        assert_eq!(queued, PublishOutcome::Delivered);
    }
    port.write_int32_blocking(of.blocking_callbacks, 0, blocking.into())
        .unwrap();

    let gate = Gate::leaked();
    let (published, back) = mpsc::channel();
    let (publisher, last) = (sender.clone(), PublishedArray::from(frame(&driver)));
    std::thread::spawn(move || {
        let outcome = test_block_on(async {
            gate.arm_this_thread(MESSAGE);
            publisher.publish(last).await
        });
        let _ = published.send(outcome);
    });
    gate.wait_stalled("the publish allocated nothing");
    if end == End::Stopped {
        plugin.port_runtime().shutdown_and_wait();
        drop((port, plugin));
    }
    drop(go);
    let others = DriverPool::standalone(0);
    let (asked, outcomes) = mpsc::channel();
    let refused = || {
        let (sender, asked, array) = (sender.clone(), asked.clone(), frame(&others));
        std::thread::spawn(move || asked.send(test_block_on(sender.publish(array))));
        outcomes
            .try_iter()
            .any(|outcome| outcome == PublishOutcome::ChannelClosed)
    };
    wait_for(refused, "the data loop never ended");
    gate.release();

    back.recv_timeout(FACT_BUDGET)
        .expect("the publish never came back");
    assert!(
        driver.owner().queued().wait_until_zero(FACT_BUDGET),
        "the driver counts the array as queued for ever"
    );
}

#[test]
fn a_blocking_publish_at_the_stop() {
    an_array_in_flight("ENDSB", End::Stopped, true);
}

#[test]
fn a_queued_array_at_the_stop() {
    an_array_in_flight("ENDSQ", End::Stopped, false);
}

#[test]
fn a_blocking_publish_at_the_panic() {
    an_array_in_flight("ENDPB", End::Panicked, true);
}

#[test]
fn a_queued_array_at_the_panic() {
    an_array_in_flight("ENDPQ", End::Panicked, false);
}
