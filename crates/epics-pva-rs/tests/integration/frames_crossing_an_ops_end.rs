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

/// A frame the server sends ahead of the callers' end of their ops, or
/// behind it.
#[derive(Debug, Clone, Copy)]
enum Reply {
    /// The held monitor's: an update,
    Update,
    /// or its FINISH, with one last update or alone.
    Finish { update: bool },
    /// The second monitor's INIT reply, its last when it carries FINISH.
    Init { ok: bool, last: bool },
    /// The pvinfo's one reply.
    Info { ok: bool },
    /// The GET's INIT reply, which is never its last.
    Get,
}

fn replies() -> impl Strategy<Value = Vec<Reply>> {
    let finish = any::<bool>().prop_map(|update| Reply::Finish { update });
    let init = (any::<bool>(), any::<bool>()).prop_map(|(ok, last)| Reply::Init { ok, last });
    let info = any::<bool>().prop_map(|ok| Reply::Info { ok });
    (
        finish,
        init,
        info,
        prop::collection::vec(Just(Reply::Update), 0..4),
    )
        .prop_map(|(finish, init, info, mut all)| {
            all.extend([finish, init, info, Reply::Get]);
            all
        })
        .prop_shuffle()
        .prop_map(|mut all| {
            let end = all.iter().position(|r| matches!(r, Reply::Finish { .. }));
            let mut at = 0..;
            all.retain(|r| at.next() < end || !matches!(r, Reply::Update));
            all
        })
}

/// How the held monitor's caller leaves it.
#[derive(Debug, Clone, Copy, PartialEq)]
enum End {
    Stop,
    Drop,
    /// Not at all, if the server ended it.
    Leave,
}

/// Opens four ops, sends the first `sent` of `replies` while the callback of
/// the first monitor is held, ends the ops, then sends the rest.
async fn ops_end_around_their_last_reply(replies: Vec<Reply>, sent: usize, end: End) {
    let mut rig = Rig::start_with(|builder| builder.pipeline_size(2)).await;
    let client = rig.client.clone();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let (alive, over) = oneshot::channel::<()>();
    let monitor = client
        .pvmonitor_handle(
            PV,
            move |_, _| {
                let _ = &alive;
                let _ = held.recv();
            },
            |_| {},
        )
        .await
        .expect("subscribe");
    let first = rig.opened("held monitor", Command::Monitor).await;
    rig.poke(op_reply(Command::Monitor, first, 0x08, &ok_with_type()));
    assert_eq!(rig.next("START").await, Seen::Exec { ioid: first });

    let (alive, second_over) = oneshot::channel::<()>();
    let second_monitor = client
        .pvmonitor_handle(
            PV,
            move |_, _| {
                let _ = &alive;
            },
            |_| {},
        )
        .await
        .expect("subscribe");
    let second = rig.opened("second monitor", Command::Monitor).await;
    let of = client.clone();
    let pvinfo = tokio::spawn(async move { drop(of.pvinfo(PV).await) });
    let info = rig.opened("pvinfo", Command::GetField).await;
    let pvget = tokio::spawn(async move { drop(client.pvget(PV).await) });
    let get = rig.opened("pvget", Command::Get).await;
    rig.poke(update(first));

    let status = |ok| {
        if ok {
            return ok_with_type();
        }
        let mut body = Vec::new();
        Status::error("refused").write_into(ORDER, &mut body);
        body
    };
    let frame = |reply: &Reply| match *reply {
        Reply::Update => update(first),
        Reply::Finish { update } => {
            let mut body = Vec::new();
            Status::ok().write_into(ORDER, &mut body);
            if update {
                body.extend_from_slice(&marked_value(2.0));
                body.extend_from_slice(&BitSet::new().encode(ORDER));
            }
            op_reply(Command::Monitor, first, 0x10, &body)
        }
        Reply::Init { ok, last } => {
            let subcmd = if last { 0x18 } else { 0x08 };
            op_reply(Command::Monitor, second, subcmd, &status(ok))
        }
        Reply::Info { ok } => {
            let mut p = Vec::new();
            p.put_u32(info, ORDER);
            p.extend_from_slice(&status(ok));
            Poke::Send(app_frame(Command::GetField, p))
        }
        Reply::Get => op_reply(Command::Get, get, 0x08, &status(true)),
    };
    let (before, after) = replies.split_at(sent);
    before.iter().for_each(|reply| rig.poke(frame(reply)));
    let mut seen = rig.until_quiet("before the end").await;
    let ended = |ioid| {
        before.iter().any(|reply| match reply {
            Reply::Finish { .. } => ioid == first,
            Reply::Init { last, .. } => ioid == second && *last,
            Reply::Info { .. } => ioid == info,
            Reply::Update | Reply::Get => false,
        })
    };

    let monitor = match end {
        End::Leave if ended(first) => {
            let pauser = monitor.pauser();
            pauser.pause().await;
            pauser.resume().await;
            Some(monitor)
        }
        End::Stop | End::Leave => {
            monitor.stop();
            Some(monitor)
        }
        End::Drop => {
            drop(monitor);
            None
        }
    };
    second_monitor.stop();
    for op in [pvinfo, pvget] {
        op.abort();
        let _ = op.await;
    }
    drop(release);
    for over in [over, second_over] {
        tokio::time::timeout(FACT_BUDGET, over)
            .await
            .expect("an ended monitor kept its callback")
            .unwrap_err();
    }
    drop(monitor);
    after.iter().for_each(|reply| rig.poke(frame(reply)));
    let behind = rig.until_quiet("behind the end").await;
    if ended(first) {
        assert!(
            !behind.contains(&Seen::Exec { ioid: first }),
            "a request for the finished monitor: {behind:?}"
        );
    }
    seen.extend(behind);
    for (what, ioid) in [
        ("held monitor", first),
        ("second monitor", second),
        ("pvinfo", info),
        ("pvget", get),
    ] {
        let destroyed = seen
            .iter()
            .filter(|&&frame| frame == Seen::Destroy { sid: SID, ioid })
            .count();
        assert_eq!(
            destroyed,
            usize::from(!ended(ioid)),
            "DESTROY_REQUESTs for the {what}'s op {ioid:#x}: {seen:?}"
        );
    }
    assert!(!seen.contains(&Seen::Circuit), "reconnected: {seen:?}");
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

    /// pvAccessCPP answers a DESTROY_REQUEST for an op it ended itself with
    /// an error (`responseHandlers.cpp:2416-2434`).
    #[test]
    fn an_op_is_destroyed_unless_its_last_reply_was_received(
        (replies, sent) in replies().prop_flat_map(|all| {
            let len = all.len();
            (Just(all), 0..=len)
        }),
        end in prop_oneof![Just(End::Stop), Just(End::Drop), Just(End::Leave)],
    ) {
        block_on(ops_end_around_their_last_reply(replies, sent, end));
    }
}
