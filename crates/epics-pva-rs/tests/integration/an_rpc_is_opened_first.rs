//! `PvaClient::pvrpc_open` holds an RPC between its INIT and its argument,
//! so a caller can check once more before the call is made: the argument
//! goes out on `RpcOp::execute`'s first poll or not at all.

// RTEMS-EXEC-MODEL-ALLOW(8): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::time::Duration;

use futures_util::FutureExt;

use epics_pva_rs::client_native::ops_v2::{CommandError, RpcArg, RpcOp};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{Command, Status};
use epics_pva_rs::pvdata::encode::{encode_pv_field, encode_type_desc};
use epics_pva_rs::pvdata::{FieldDesc, PvField, RpcReply, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

use crate::an_unanswered_op_is_destroyed::{ORDER, PV, Poke, Rig, SID, Seen};
use crate::frames_crossing_an_ops_end::op_reply;

const INT: FieldDesc = FieldDesc::Scalar(ScalarType::Int);

fn int(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

fn ok() -> Vec<u8> {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    body
}

fn answer(ioid: u32, v: i32) -> Poke {
    let mut body = ok();
    encode_type_desc(&INT, ORDER, &mut body);
    encode_pv_field(&int(v), &INT, ORDER, &mut body).unwrap();
    op_reply(Command::Rpc, ioid, 0x00, &body)
}

/// Opens an RPC whose INIT the server answers.
async fn open(rig: &mut Rig, what: &str) -> (RpcOp, u32) {
    let client = rig.client.clone();
    let open = client.pvrpc_open(PV, None, FACT_BUDGET);
    tokio::pin!(open);
    let ioid = tokio::select! {
        ioid = rig.opened(what, Command::Rpc) => ioid,
        op = &mut open => panic!("{what}: open answered before its INIT: {op:?}"),
    };
    rig.poke(op_reply(Command::Rpc, ioid, 0x08, &ok()));
    let op = tokio::time::timeout(FACT_BUDGET, open)
        .await
        .unwrap_or_else(|_| panic!("{what}: the answered INIT did not open the RPC"));
    (op.unwrap_or_else(|e| panic!("{what}: {e:?}")), ioid)
}

async fn answered(
    what: &str,
    call: impl Future<Output = Result<RpcReply, CommandError>>,
) -> Result<RpcReply, CommandError> {
    tokio::time::timeout(FACT_BUDGET, call)
        .await
        .unwrap_or_else(|_| panic!("{what}: the call never ended"))
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_opened_rpc_is_called_on_its_first_poll() {
    let mut rig = Rig::start().await;
    let (op, ioid) = open(&mut rig, "open").await;
    rig.assert_quiet("opened").await;

    let mut call = Box::pin(op.execute(RpcArg::Null));
    assert!(call.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("first poll").await, Seen::Exec { ioid });
    rig.poke(answer(ioid, 7));
    let reply = answered("call", call).await.expect("the call's answer");
    assert_eq!(reply, RpcReply::Value(INT, int(7)));
    rig.assert_destroyed_once("answered", ioid).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_dropped_at_any_point_is_destroyed_once() {
    let mut rig = Rig::start().await;

    let (op, ioid) = open(&mut rig, "opened").await;
    drop(op);
    rig.assert_destroyed_once("opened", ioid).await;

    let (op, ioid) = open(&mut rig, "not polled").await;
    drop(op.execute(RpcArg::Null));
    rig.assert_destroyed_once("not polled", ioid).await;

    let (op, ioid) = open(&mut rig, "sent").await;
    assert!(op.execute(RpcArg::Null).now_or_never().is_none());
    assert_eq!(rig.next("sent").await, Seen::Exec { ioid });
    rig.assert_destroyed_once("sent", ioid).await;
}

/// The op ends with its circuit: executing it afterwards sends nothing on
/// the next one and does not wait for it either.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_opened_before_a_restart_is_not_sent() {
    let mut rig = Rig::start().await;
    let (stale, _) = open(&mut rig, "before the restart").await;
    rig.lose_circuit().await;
    let (op, ioid) = open(&mut rig, "after the restart").await;

    let refused = stale
        .execute(RpcArg::Null)
        .now_or_never()
        .expect("execute waits for something on a lost circuit");
    assert!(
        matches!(refused, Err(CommandError::NotSent(PvaError::Disconnected))),
        "{refused:?}"
    );
    rig.assert_quiet("before the restart").await;

    let mut call = Box::pin(op.execute(RpcArg::Null));
    assert!(call.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("after the restart").await, Seen::Exec { ioid });
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_whose_answer_is_lost_is_not_called_again() {
    let mut rig = Rig::start().await;
    let (op, ioid) = open(&mut rig, "open").await;
    let mut call = Box::pin(op.execute(RpcArg::Null));
    assert!(call.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("sent").await, Seen::Exec { ioid });
    rig.poke(Poke::CloseCircuit);
    let lost = answered("lost", call).await;
    assert!(
        matches!(lost, Err(CommandError::Sent(PvaError::Disconnected))),
        "{lost:?}"
    );
    // The next op's INIT is the first frame of the next circuit.
    open(&mut rig, "after the loss").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_argument_not_of_its_type_is_not_sent() {
    let mut rig = Rig::start().await;
    let (op, ioid) = open(&mut rig, "open").await;
    let value = PvField::Scalar(ScalarValue::String("x".into()));
    let arg = RpcArg::Typed {
        desc: &INT,
        value: &value,
    };
    let refused = answered("refused", op.execute(arg)).await;
    assert!(
        matches!(
            refused,
            Err(CommandError::NotSent(PvaError::InvalidValue(_)))
        ),
        "{refused:?}"
    );
    rig.assert_destroyed_once("refused", ioid).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_call_is_sent() {
    let mut rig = Rig::start().await;
    let (op, ioid) = open(&mut rig, "open").await;
    let mut call = Box::pin(op.execute(RpcArg::Null));
    assert!(call.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("sent").await, Seen::Exec { ioid });
    let mut body = Vec::new();
    Status::error("no such method").write_into(ORDER, &mut body);
    rig.poke(op_reply(Command::Rpc, ioid, 0x00, &body));
    let refused = answered("refused", call).await;
    assert!(
        matches!(&refused, Err(CommandError::Sent(PvaError::RemoteError(Status::Detailed { message, .. })))
            if message == "no such method"),
        "{refused:?}"
    );
    rig.assert_destroyed_once("refused", ioid).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn two_rpcs_on_one_channel_get_their_own_answers() {
    let mut rig = Rig::start().await;
    let (first, a) = open(&mut rig, "first").await;
    let (second, b) = open(&mut rig, "second").await;
    let mut second = Box::pin(second.execute(RpcArg::Null));
    assert!(second.as_mut().now_or_never().is_none());
    let mut first = Box::pin(first.execute(RpcArg::Null));
    assert!(first.as_mut().now_or_never().is_none());
    assert_eq!(rig.next("second").await, Seen::Exec { ioid: b });
    assert_eq!(rig.next("first").await, Seen::Exec { ioid: a });

    rig.poke(answer(a, 1));
    rig.poke(answer(b, 2));
    let second = answered("second", second).await.expect("second's answer");
    assert_eq!(second, RpcReply::Value(INT, int(2)));
    rig.assert_destroyed_once("second", b).await;
    let first = answered("first", first).await.expect("first's answer");
    assert_eq!(first, RpcReply::Value(INT, int(1)));
    rig.assert_destroyed_once("first", a).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_whose_init_is_never_answered_times_out() {
    let mut rig = Rig::start().await;
    let (_connected, _) = open(&mut rig, "connect").await;
    let opened = rig
        .client
        .pvrpc_open(PV, None, Duration::from_millis(500))
        .await;
    assert!(matches!(opened, Err(PvaError::Timeout)), "{opened:?}");
    let ioid = rig.opened("unanswered", Command::Rpc).await;
    assert_eq!(
        rig.next("unanswered").await,
        Seen::Destroy { sid: SID, ioid }
    );
    rig.assert_quiet("unanswered").await;
}
