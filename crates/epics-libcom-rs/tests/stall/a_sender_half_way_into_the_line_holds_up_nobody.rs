//! A sender that finds a bounded channel full counts itself in and then joins
//! the line. One that is stopped between the two keeps its place, and holds up
//! neither the receiver nor the senders after it. The send here is stalled as
//! it gets the memory for its place in the line.

use std::future::Future;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use alloc_count::stall::Gate;
use epics_libcom_rs::runtime::sync::mpsc::{self, error::TrySendError};

fn poll_once<F: Future>(future: F) -> Poll<F::Output> {
    pin!(future).poll(&mut Context::from_waker(Waker::noop()))
}

#[test]
fn it_is_served_when_it_goes_on() {
    let (tx, mut rx) = mpsc::channel(1);
    tx.try_send(0).unwrap();
    let gate = Gate::leaked();
    let stalled = std::thread::spawn({
        let tx = tx.clone();
        move || {
            gate.arm_this_thread(1);
            poll_once(tx.send(1))
        }
    });
    gate.wait_stalled("the send allocated nothing");

    assert_eq!(rx.try_recv(), Ok(0));
    assert_eq!(
        tx.try_send(9),
        Err(TrySendError::Full(9)),
        "the place is the stalled sender's"
    );
    {
        let mut next = pin!(tx.send(2));
        let mut cx = Context::from_waker(Waker::noop());
        assert_eq!(
            next.as_mut().poll(&mut cx),
            Poll::Ready(Ok(())),
            "who is in the line comes before who is not"
        );
    }
    assert_eq!(rx.try_recv(), Ok(2));

    gate.release();
    assert_eq!(stalled.join().unwrap(), Poll::Ready(Ok(())));
    assert_eq!(rx.try_recv(), Ok(1));
}
