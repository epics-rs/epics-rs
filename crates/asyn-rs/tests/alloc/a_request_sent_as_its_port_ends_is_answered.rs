//! Requests sent around the end of their port are all refused, handles to the
//! port still alive: the ones queued before it, the one whose send is under
//! way, and the ones that come after it. The one in between is stalled as it
//! gets the memory for its message, while the port's thread is inside its
//! driver.

use std::ops::Range;
use std::sync::{Mutex, mpsc};
use std::task::{Context, Poll, Waker};

use alloc_count::stall::{Gate, wait_for};
use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamType;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::task::block_on_sync;
use fact_budget::FACT_BUDGET;

const WRITES: i32 = 64;

/// How many are queued before the stalled one; some are sent after the end.
const BEFORE: usize = 32;

/// The size of its message; the place for its answer is larger.
const REQUEST: Range<usize> = 256..384;

struct Device {
    base: PortDriverBase,
    entered: mpsc::Sender<()>,
    leave: Mutex<mpsc::Receiver<()>>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, _user: &mut AsynUser, _value: i32) -> AsynResult<()> {
        let _ = self.entered.send(());
        let _ = self.leave.get_mut().unwrap().recv_timeout(FACT_BUDGET);
        Ok(())
    }
}

#[test]
fn the_ones_before_in_flight_and_after() {
    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let mut base = PortDriverBase::new("ENDS", 1, flags, InterfaceMask::INT32, InterfaceMask::NONE);
    let val = base.create_param("VAL", ParamType::Int32).unwrap();
    let (entered, inside) = mpsc::channel();
    let (go, leave) = mpsc::channel();
    let device = Device {
        base,
        entered,
        leave: Mutex::new(leave),
    };
    let (runtime, _actor) =
        create_port_runtime_unclaimed(device, RuntimeConfig::default()).unwrap();
    let port = runtime.port_handle().clone();

    let first = port.clone();
    let first = std::thread::spawn(move || first.write_int32_blocking(val, 0, 0));
    inside.recv_timeout(FACT_BUDGET).expect("no write ran");

    let gate = Gate::leaked();
    let (answered, answers) = mpsc::channel();
    let sender = port.clone();
    std::thread::spawn(move || {
        let mut writes: Vec<_> = (0..WRITES)
            .map(|v| Box::pin(sender.write_int32(val, 0, v)))
            .collect();
        let mut cx = Context::from_waker(Waker::noop());
        let sent: Vec<_> = writes
            .iter_mut()
            .enumerate()
            .map(|(n, write)| {
                if n == BEFORE {
                    gate.arm_this_thread_within(REQUEST);
                }
                write.as_mut().poll(&mut cx)
            })
            .collect();
        for (sent, write) in sent.into_iter().zip(writes) {
            let _ = answered.send(match sent {
                Poll::Ready(answer) => answer,
                Poll::Pending => block_on_sync(write).unwrap(),
            });
        }
    });
    gate.wait_stalled("no write allocated");

    runtime.shutdown();
    drop(go);
    wait_for(|| port.is_closed(), "the port never ended");
    gate.release();
    for n in 0..WRITES {
        let answer = answers
            .recv_timeout(FACT_BUDGET)
            .unwrap_or_else(|_| panic!("write {n} was never answered"));
        assert!(answer.is_err(), "write {n} was done by a port that ended");
    }
    first
        .join()
        .unwrap()
        .expect("the running write is let finish");
}
