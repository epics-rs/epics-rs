//! `PutSession::read_past_unanswered` waits for the reply to an earlier
//! dropped call apart from the next one, so a caller can check once more in
//! between: that call goes out on its first poll or not at all.

// RTEMS-EXEC-MODEL-ALLOW(4): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use futures_util::FutureExt;

use epics_pva_rs::client_native::ops_v2::{PutError, PutSession};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{BitSet, Command, Status};
use epics_pva_rs::pvdata::PvField;
use fact_budget::FACT_BUDGET;

use crate::an_unanswered_op_is_destroyed::{ORDER, PV, Poke, Rig, Seen, marked_value, nt_value};
use crate::frames_crossing_an_ops_end::{ok_with_type, op_reply};

/// `value` of the Rig's NTScalar.
fn marked() -> BitSet {
    let mut bits = BitSet::new();
    bits.set(1);
    bits
}

async fn open(rig: &mut Rig, what: &str) -> (PutSession, u32) {
    let client = rig.client.clone();
    let open = client.pvput_open(PV, None);
    tokio::pin!(open);
    let ioid = tokio::select! {
        ioid = rig.opened(what, Command::Put) => ioid,
        op = &mut open => panic!("{what}: open answered before its INIT: {op:?}"),
    };
    rig.poke(op_reply(Command::Put, ioid, 0x08, &ok_with_type()));
    let session = tokio::time::timeout(FACT_BUDGET, open)
        .await
        .unwrap_or_else(|_| panic!("{what}: the answered INIT did not open the PUT"));
    (session.unwrap_or_else(|e| panic!("{what}: {e:?}")), ioid)
}

fn put_done(ioid: u32) -> Poke {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    op_reply(Command::Put, ioid, 0x00, &body)
}

fn readback(ioid: u32, value: f64) -> Poke {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    body.extend_from_slice(&marked_value(value));
    op_reply(Command::Put, ioid, 0x40, &body)
}

/// Sends a put or a readback on its first poll and drops the call.
async fn drop_unanswered(rig: &mut Rig, session: &mut PutSession, ioid: u32, put: bool) {
    let what = if put { "put" } else { "get" };
    let sent = if put {
        let (value, marked) = (nt_value(1.0), marked());
        session.put(&value, &marked).now_or_never().is_none()
    } else {
        session.get().now_or_never().is_none()
    };
    assert!(sent, "{what}: answered by no one");
    assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
}

async fn read_past(what: &str, session: &mut PutSession) -> Result<(), PutError> {
    tokio::time::timeout(FACT_BUDGET, session.read_past_unanswered())
        .await
        .unwrap_or_else(|_| panic!("{what}: the wait never ended"))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_after_the_wait_goes_out_on_its_first_poll() {
    let mut rig = Rig::start().await;
    let (mut session, ioid) = open(&mut rig, "open").await;
    let nothing = session.read_past_unanswered().now_or_never();
    assert!(matches!(nothing, Some(Ok(()))), "{nothing:?}");

    for earlier_put in [true, false] {
        let what = if earlier_put { "put" } else { "get" };
        drop_unanswered(&mut rig, &mut session, ioid, earlier_put).await;
        for _ in 0..2 {
            let waiting = session.read_past_unanswered().now_or_never();
            assert!(waiting.is_none(), "{what}: {waiting:?}");
        }
        rig.assert_quiet(what).await;
        rig.poke(if earlier_put {
            put_done(ioid)
        } else {
            readback(ioid, 2.0)
        });
        read_past(what, &mut session).await.expect(what);

        let value = nt_value(3.0);
        let bits = marked();
        let mut put = Box::pin(session.put(&value, &bits));
        assert!(put.as_mut().now_or_never().is_none(), "{what}");
        assert_eq!(rig.next(what).await, Seen::Exec { ioid }, "{what}");
        rig.poke(put_done(ioid));
        tokio::time::timeout(FACT_BUDGET, put)
            .await
            .expect("the put was never answered")
            .expect(what);
    }

    // What the readback read past had marked is owed to the next one.
    let mut get = Box::pin(session.get());
    assert!(get.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("last get").await, Seen::Exec { ioid });
    let mut unchanged = Vec::new();
    Status::ok().write_into(ORDER, &mut unchanged);
    unchanged.extend_from_slice(&BitSet::new().encode(ORDER));
    rig.poke(op_reply(Command::Put, ioid, 0x40, &unchanged));
    let (present, marks): (PvField, BitSet) = tokio::time::timeout(FACT_BUDGET, get)
        .await
        .expect("the get was never answered")
        .expect("last get");
    assert_eq!((present, marks), (nt_value(2.0), marked()));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_circuit_lost_during_the_wait_ends_it() {
    let mut rig = Rig::start().await;
    let (mut session, ioid) = open(&mut rig, "open").await;
    drop_unanswered(&mut rig, &mut session, ioid, true).await;
    assert!(session.read_past_unanswered().now_or_never().is_none());
    rig.lose_circuit().await;
    let lost = read_past("lost", &mut session).await;
    assert!(
        matches!(lost, Err(PutError::NotSent(PvaError::Disconnected))),
        "{lost:?}"
    );
}

/// The put sends nothing on the next circuit and does not wait for it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_circuit_lost_after_the_wait_refuses_the_put() {
    let mut rig = Rig::start().await;
    let (mut session, ioid) = open(&mut rig, "open").await;
    drop_unanswered(&mut rig, &mut session, ioid, true).await;
    rig.poke(put_done(ioid));
    read_past("answered", &mut session).await.expect("answered");
    rig.lose_circuit().await;
    let (_next, _) = open(&mut rig, "after the restart").await;

    let value = nt_value(1.0);
    let refused = session.put(&value, &marked()).now_or_never();
    assert!(
        matches!(
            refused,
            Some(Err(PutError::NotSent(PvaError::Disconnected)))
        ),
        "{refused:?}"
    );
    rig.assert_quiet("after the restart").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn the_wait_is_for_its_own_sessions_reply() {
    let mut rig = Rig::start().await;
    let (mut first, a) = open(&mut rig, "first").await;
    let (mut second, b) = open(&mut rig, "second").await;
    drop_unanswered(&mut rig, &mut first, a, true).await;
    drop_unanswered(&mut rig, &mut second, b, true).await;

    rig.poke(put_done(b));
    read_past("second", &mut second).await.expect("second");
    let waiting = first.read_past_unanswered().now_or_never();
    assert!(waiting.is_none(), "{waiting:?}");
    rig.poke(put_done(a));
    read_past("first", &mut first).await.expect("first");
}
