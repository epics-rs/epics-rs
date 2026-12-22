//! What crosses the end of an op on the wire, for generated orders of the
//! frames before it.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;

use futures_util::FutureExt;
use parking_lot::Mutex;
use proptest::prelude::*;
use tokio::sync::oneshot;

use epics_pva_rs::client_native::ops_v2::{Pauser, SubscriptionHandle};
use epics_pva_rs::proto::{BitSet, Command, Status, WriteExt};
use epics_pva_rs::pvdata::encode::encode_type_desc;
use fact_budget::FACT_BUDGET;

use crate::an_unanswered_op_is_destroyed::{
    ORDER, PV, Poke, Rig, SID, Seen, app_frame, marked_value, pv_type,
};

fn block_on<T>(test: impl Future<Output = T>) -> T {
    tokio::runtime::Builder::new_multi_thread()
        .worker_threads(4)
        .enable_all()
        .build()
        .expect("runtime")
        .block_on(test)
}

fn op_reply(cmd: Command, ioid: u32, subcmd: u8, body: &[u8]) -> Poke {
    let mut p = Vec::new();
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    p.extend_from_slice(body);
    Poke::Send(app_frame(cmd, p))
}

fn ok_with_type() -> Vec<u8> {
    let mut body = Vec::new();
    Status::ok().write_into(ORDER, &mut body);
    encode_type_desc(&pv_type(), ORDER, &mut body);
    body
}

fn update(ioid: u32) -> Poke {
    let mut body = marked_value(1.0);
    body.extend_from_slice(&BitSet::new().encode(ORDER));
    op_reply(Command::Monitor, ioid, 0x00, &body)
}

/// What the callback of one update does to its own subscription.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Act {
    Nothing,
    Pause,
    Resume,
    Stop,
    Drop,
}

/// Runs a pipelined monitor whose update `n` meets `acts[n]`, the last of
/// which ends it.
async fn a_monitor_ends_in_its_callback(window: u32, acts: Vec<Act>) {
    let mut rig = Rig::start_with(|builder| builder.pipeline_size(window)).await;
    let updates = acts.len();
    let handle: Arc<Mutex<Option<(SubscriptionHandle, Pauser)>>> = Arc::default();
    let (alive, over) = oneshot::channel::<()>();
    let mut script = acts.into_iter();
    let own = handle.clone();
    let subscription = rig
        .client
        .pvmonitor_handle(
            PV,
            move |_, _| {
                let _ = &alive;
                let mut own = own.lock();
                let (handle, pauser) = own.as_ref().expect("no update follows the end");
                match script.next().expect("no update follows the end") {
                    Act::Nothing => {}
                    Act::Pause => pauser.pause().now_or_never().expect("pause waits"),
                    Act::Resume => pauser.resume().now_or_never().expect("resume waits"),
                    Act::Stop => handle.stop(),
                    Act::Drop => *own = None,
                }
            },
            |_| {},
        )
        .await
        .expect("subscribe");
    let pauser = subscription.pauser();
    *handle.lock() = Some((subscription, pauser));

    let ioid = rig.opened("monitor", Command::Monitor).await;
    rig.poke(op_reply(Command::Monitor, ioid, 0x08, &ok_with_type()));
    for _ in 0..updates {
        rig.poke(update(ioid));
    }
    // The callback goes with its cycle, whose every frame is queued by then.
    tokio::time::timeout(FACT_BUDGET, over)
        .await
        .expect("the stopped monitor never ended")
        .unwrap_err();
    while rig.next("monitor").await != (Seen::Destroy { sid: SID, ioid }) {}
    rig.assert_quiet("a frame follows the DESTROY_REQUEST")
        .await;
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    /// pvAccessCPP answers a MONITOR_ACK for an op it has destroyed with an
    /// error (`responseHandlers.cpp:1820-1823`).
    #[test]
    fn no_monitor_frame_follows_its_destroy_request(
        window in 2..8u32,
        mut acts in prop::collection::vec(
            prop_oneof![Just(Act::Nothing), Just(Act::Pause), Just(Act::Resume)], 0..12),
        end in prop_oneof![Just(Act::Stop), Just(Act::Drop)],
    ) {
        acts.push(end);
        block_on(a_monitor_ends_in_its_callback(window, acts));
    }
}
