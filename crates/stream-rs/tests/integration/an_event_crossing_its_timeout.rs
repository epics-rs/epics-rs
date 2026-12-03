//! An event and the expiry of its timeout arriving together on an asyn
//! port: the event's finish cancels the timer holding the record the
//! expiry waits for. C's cancel waits for an expiry in progress
//! (timer.cpp:154-167), which here would wait forever; the cancel ends,
//! and the expiry, let in after, finds it.

use crate::common;

use std::sync::Arc;
use std::sync::mpsc;

use asyn_rs::interfaces::{InterfaceMask, InterfaceType};
use asyn_rs::interrupt::InterruptValue;
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::param::ParamValue;
use asyn_rs::port::{PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use common::TestHooks;
use parking_lot::Mutex;
use stream_rs::core::{Entry, StartMode, StreamCoreLock};
use stream_rs::error::capture_process_stderr;
use stream_rs::protocol;

struct Dev {
    base: PortDriverBase,
}

impl PortDriver for Dev {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
}

#[test]
fn the_event_completes_and_its_timeout_finds_the_cancel() {
    if crate::common::ran_in_own_process() {
        return;
    }
    common::setup();
    stream_rs::asyn::register();
    let budget = fact_budget::FACT_BUDGET;
    let name = "EVX";
    let base = PortDriverBase::new(
        name,
        1,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
        InterfaceMask::OCTET_TRANSPORT.or(InterfaceMask::INT32),
        InterfaceMask::OCTET | InterfaceMask::INT32,
    );
    let manager = PortManager::new();
    manager
        .register_port(
            claim_port_driver(name).unwrap(),
            Dev { base },
            &asyn_rs::registry::open_owner(),
        )
        .unwrap();
    let handle = manager.find_port_handle(name).unwrap();
    handle
        .submit_blocking(RequestOp::Connect, AsynUser::new(0))
        .unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("event-timeout-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("e.proto"), "p { event(1) 1; }\n").unwrap();
    protocol::set_path(Some(dir.to_str().unwrap()));

    // the record, which the gate takes for each entry before the core
    let record = Arc::new(Mutex::new(()));
    let (holds_tx, holds) = mpsc::channel();
    let (arrived_tx, arrived) = mpsc::channel();
    let (expired_tx, expired) = mpsc::channel();
    let (holds, arrived) = (Mutex::new(holds), Mutex::new(arrived));
    let core = StreamCoreLock::new_gated(
        "rec",
        |_| TestHooks::default(),
        Box::new(move |lock, run, entry| {
            match entry {
                // the event holds the record until the expiry waits for it
                Entry::Event(_) => {
                    let _record = record.lock();
                    holds_tx.send(()).unwrap();
                    let arrived = arrived.lock().recv_timeout(budget);
                    arrived.expect("the timer never expired");
                    lock.dispatch(run, entry)
                }
                Entry::BusTimer(_) => {
                    let holds = holds.lock().recv_timeout(budget);
                    holds.expect("no event came");
                    arrived_tx.send(()).unwrap();
                    let dispatched = {
                        let _record = record.lock();
                        lock.dispatch(run, entry)
                    };
                    expired_tx.send(()).unwrap();
                    dispatched
                }
                _ => {
                    let _record = record.lock();
                    lock.dispatch(run, entry)
                }
            }
        }),
    );
    assert!(core.attach_bus(name, 0, "").0);
    assert!(common::parse(&core, "e.proto", b"p"));
    let errors = capture_process_stderr();
    assert!(core.start_protocol(StartMode::StartNormal));
    let (evented_tx, evented) = mpsc::channel();
    let interrupts = handle.interrupts().clone();
    std::thread::spawn(move || {
        interrupts.notify(InterruptValue {
            reason: -1i32 as usize,
            addr: 0,
            value: ParamValue::Int32(1),
            uint32_changed_mask: u32::MAX,
            iface: Some(InterfaceType::Int32),
            ..Default::default()
        });
        evented_tx.send(()).unwrap();
    });
    evented
        .recv_timeout(budget)
        .expect("the event's finish waited for the expiry it holds out");
    expired
        .recv_timeout(budget)
        .expect("the expiry was never let in");
    assert!(!core.lock().running());
    let out = String::from_utf8_lossy(&errors.take()).into_owned();
    assert_eq!(out, "", "the timeout acted after its cancel");
}
