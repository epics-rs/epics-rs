//! A command sent to a driver's thread that ends at that moment is refused or
//! dropped with the thread's receiver, though the port's sender lives on: who
//! waits for its end is told. The send is stalled in the growth of the queue.

use std::sync::mpsc::{self, RecvTimeoutError};

use ad_core_rs::runtime as rt;
use alloc_count::stall::{Gate, wait_for};
use fact_budget::FACT_BUDGET;

/// What the queue holds before it grows.
const ROOM: usize = 32;
const LARGER: usize = ROOM * size_of::<Command>();

/// Its drop tells the waiter.
struct Command {
    _done: mpsc::Sender<()>,
    _weight: [u8; 64],
}

fn command() -> (Command, mpsc::Receiver<()>) {
    let (done, waiter) = mpsc::channel();
    let command = Command {
        _done: done,
        _weight: [0; 64],
    };
    (command, waiter)
}

#[test]
fn a_command_in_flight_at_the_end_of_the_thread() {
    let (port, commands) = rt::command_channel(2 * ROOM);
    let (end, ends) = mpsc::channel::<()>();
    let driver = rt::run_thread_named(
        "AllocCmdDet",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || async move {
            let _commands = commands;
            let _ = ends.recv();
        },
    );
    for _ in 0..ROOM {
        assert!(port.try_send(command().0).is_ok());
    }

    let gate = Gate::leaked();
    let (last, waiter) = command();
    let sender = port.clone();
    let sends = std::thread::spawn(move || {
        gate.arm_this_thread(LARGER);
        let _ = sender.try_send(last);
    });
    gate.wait_stalled("the command did not grow the queue");
    drop(end);
    wait_for(
        || port.try_send(command().0).is_err(),
        "the driver's receiver never ended",
    );
    gate.release();

    assert_eq!(
        waiter.recv_timeout(FACT_BUDGET),
        Err(RecvTimeoutError::Disconnected)
    );
    sends.join().unwrap();
    driver.join().unwrap();
}
