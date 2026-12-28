//! When a stopped monitor names its ioid in a DESTROY_REQUEST.
//!
//! A monitor future dropped while it runs ends its op as a stop does, and a
//! refused INIT is destroyed, as pvxs destroys every op a non-final reply
//! ended (`clientmon.cpp:743-753`).
//!
//! pvxs `_cancel` destroys a subscription only from Idle or Running
//! (`clientmon.cpp:317-318`), this client one whose INIT is unanswered too
//! (`an_unanswered_op_is_destroyed`). A server's DESTROY_CHANNEL has already
//! moved the channel's ops to Connecting through `disconnected()`
//! (`clientconn.cpp:443`, `client.cpp:198-203`, `clientmon.cpp:420-421`), so a
//! stop after it sends nothing.
//!
//! Each test holds the subscription's first callback, which runs on its drain
//! task, so the stop lands before that task sees anything the reader did.
//! The scripted server records what the client sends.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - the ungated test runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::oneshot;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::SubscriptionHandle;
#[cfg(tokio_backend)]
use epics_pva_rs::client_native::ops_v2::{
    MonitorConnEvent, MonitorEvent, MonitorEventMask, MonitorTermination,
};
#[cfg(tokio_backend)]
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{
    BitSet, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
/// The SID of [`barrier`]'s channel, which no client channel waits for.
const BARRIER_SID: u32 = 0xB0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    MonitorInit { ioid: u32 },
    Barrier,
    Destroy { sid: u32, ioid: u32 },
}

fn app_frame(cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([p[at], p[at + 1], p[at + 2], p[at + 3]])
}

fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn update_body(value: f64) -> Vec<u8> {
    let mut changed = BitSet::new();
    changed.set(1);
    let mut body = changed.encode(ORDER);
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(value)));
    epics_pva_rs::pvdata::encode::encode_pv_field_with_bitset(
        &PvField::Structure(s),
        &pv_type(),
        &changed,
        0,
        ORDER,
        &mut body,
    )
    .unwrap();
    body.extend_from_slice(&BitSet::new().encode(ORDER));
    body
}

/// DESTROY_CHANNEL for [`SID`].
#[cfg(tokio_backend)]
fn destroy_channel() -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(SID, ORDER);
    p.put_u32(1, ORDER);
    app_frame(Command::DestroyChannel.code(), p)
}

/// A CREATE_CHANNEL reply for a CID no channel waits for. The client's
/// reader answers it with DESTROY_CHANNEL only after handling what came
/// before it, on the circuit's one send queue.
#[cfg(tokio_backend)]
fn barrier() -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(u32::MAX - 1, ORDER);
    p.put_u32(BARRIER_SID, ORDER);
    Status::ok().write_into(ORDER, &mut p);
    app_frame(Command::CreateChannel.code(), p)
}

/// Serves the one circuit the client opens, and writes each frame `pokes`
/// hands it. `init` is how it answers MONITOR INIT.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    mut pokes: mpsc::UnboundedReceiver<Vec<u8>>,
    seen: mpsc::UnboundedSender<Seen>,
    init: Init,
) {
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend_from_slice(&app_frame(Command::ConnectionValidation.code(), p));
    if sock.write_all(&hello).await.is_err() {
        return;
    }

    let mut created = false;
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let got = tokio::select! {
            got = sock.read(&mut chunk) => got,
            Some(out) = pokes.recv() => {
                if sock.write_all(&out).await.is_err() {
                    return;
                }
                continue;
            }
        };
        let Ok(got) = got else {
            return;
        };
        if got == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..got]);
        while buf.len() >= 8 {
            if buf[2] & 0x01 != 0 {
                buf.drain(..8);
                continue;
            }
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            let reply = if cmd == Command::ConnectionValidation.code() {
                Some(app_frame(Command::ConnectionValidated.code(), vec![0xFF]))
            } else if cmd == Command::CreateChannel.code() && !created {
                // A re-create after the destroy goes unanswered.
                created = true;
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(SID, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::Monitor.code() {
                let ioid = u32_at(&payload, 4);
                let subcmd = payload[8];
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::MonitorInit { ioid });
                    match init {
                        #[cfg(tokio_backend)]
                        Init::Refused(subcmd) => {
                            p.put_u8(subcmd);
                            Status::error("monitor refused").write_into(ORDER, &mut p);
                        }
                        Init::Typed(subcmd) => {
                            p.put_u8(subcmd);
                            Status::ok().write_into(ORDER, &mut p);
                            epics_pva_rs::pvdata::encode::encode_type_desc(
                                &pv_type(),
                                ORDER,
                                &mut p,
                            );
                        }
                    }
                    Some(app_frame(Command::Monitor.code(), p))
                } else if subcmd & 0x40 != 0 {
                    p.put_u8(0x00);
                    p.extend_from_slice(&update_body(1.5));
                    Some(app_frame(Command::Monitor.code(), p))
                } else {
                    None
                }
            } else if cmd == Command::DestroyChannel.code() && u32_at(&payload, 0) == BARRIER_SID {
                let _ = seen.send(Seen::Barrier);
                None
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
                    sid: u32_at(&payload, 0),
                    ioid: u32_at(&payload, 4),
                });
                None
            } else {
                None
            };
            if let Some(out) = reply
                && sock.write_all(&out).await.is_err()
            {
                return;
            }
        }
    }
}

struct Held {
    client: PvaClient,
    handle: SubscriptionHandle,
    ioid: u32,
    /// Dropping it lets the held callback return.
    release: std::sync::mpsc::Sender<()>,
    seen: mpsc::UnboundedReceiver<Seen>,
}

/// How the server answers MONITOR INIT, under which subcmd.
#[derive(Clone, Copy)]
enum Init {
    Typed(u8),
    #[cfg(tokio_backend)]
    Refused(u8),
}

/// A client of a scripted server that writes what `pokes` hands it.
async fn scripted(
    pokes: mpsc::UnboundedReceiver<Vec<u8>>,
    init: Init,
) -> (PvaClient, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (seen_tx, seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve_conn(sock, pokes, seen_tx, init).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, seen)
}

/// The frames the server saw up to the DESTROY_REQUEST naming `ioid`, or
/// all it saw in the budget.
#[cfg(tokio_backend)]
async fn frames_until_destroy(seen: &mut mpsc::UnboundedReceiver<Seen>, ioid: u32) -> Vec<Seen> {
    let want = Seen::Destroy { sid: SID, ioid };
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::from_std(
        epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET),
    );
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        if ev == want {
            break;
        }
    }
    frames
}

/// A subscription whose first callback is running and held, on a server
/// that writes what `pokes` hands it.
async fn held_subscription(pokes: mpsc::UnboundedReceiver<Vec<u8>>) -> Held {
    let (client, mut seen) = scripted(pokes, Init::Typed(0x08)).await;

    let (entered_tx, entered) = oneshot::channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let mut first = Some((entered_tx, held));
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_handle(
            "MON:PV",
            move |_, _| {
                if let Some((entered, held)) = first.take() {
                    let _ = entered.send(());
                    let _ = held.recv();
                }
            },
            |_| {},
        ),
    )
    .await
    .expect("monitor setup timed out")
    .expect("subscribe");
    tokio::time::timeout(FACT_BUDGET, entered)
        .await
        .expect("the first update never reached the callback")
        .expect("the callback was dropped");
    let Ok(Seen::MonitorInit { ioid }) = seen.try_recv() else {
        panic!("the server saw no MONITOR INIT first");
    };
    Held {
        client,
        handle,
        ioid,
        release,
        seen,
    }
}

/// A subscription stopped on a live channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_stopped_monitor_destroys_its_op() {
    // The sender is dropped at once: this server sends nothing unasked.
    let mut h = held_subscription(mpsc::unbounded_channel().1).await;
    h.handle.stop();
    drop(h.release);
    let want = Seen::Destroy {
        sid: SID,
        ioid: h.ioid,
    };
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::from_std(
        epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET),
    );
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, h.seen.recv()).await {
        frames.push(ev);
        if ev == want {
            break;
        }
    }
    assert!(
        frames.contains(&want),
        "the stopped monitor {:#x} sent no DESTROY_REQUEST (pvxs _cancel from \
         Running, clientmon.cpp:317-318): {frames:?}",
        h.ioid
    );
    drop(h.client);
}

/// A subscription stopped after the server destroyed its channel.
///
/// Tokio only: the exec backend runs the reader on the drain's one-thread
/// callback band, so the held callback holds the DESTROY_CHANNEL back too.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_stopped_after_its_channel_is_destroyed_sends_no_destroy() {
    let (poke, pokes) = mpsc::unbounded_channel();
    let mut h = held_subscription(pokes).await;
    poke.send([destroy_channel(), barrier()].concat())
        .expect("server running");
    let wait = async {
        loop {
            match h.seen.recv().await {
                Some(Seen::Barrier) => break,
                Some(_) => {}
                None => panic!("the scripted server stopped"),
            }
        }
    };
    tokio::time::timeout(FACT_BUDGET, wait)
        .await
        .expect("the client never answered the barrier after DESTROY_CHANNEL");
    h.handle.stop();
    drop(h.release);
    let _ = tokio::time::timeout(FACT_BUDGET, h.handle.wait_terminal())
        .await
        .expect("the stopped monitor's task never ended");
    // Every frame the stopped op sent is queued ahead of the barrier's answer.
    poke.send(barrier()).expect("server running");
    fact_budget::barrier::until_async(
        "a monitor whose channel the server destroyed sent DESTROY_REQUEST (pvxs \
         moved it to Connecting, clientmon.cpp:420-421, and _cancel sends only from \
         Idle or Running, :317-318)",
        |f| matches!(f, Seen::Destroy { .. }),
        |f| *f == Seen::Barrier,
        async |remaining| {
            tokio::time::timeout(remaining, h.seen.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
    drop(h.client);
}

/// A future-based monitor dropped after its first update.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_dropped_monitor_future_destroys_its_op() {
    let (client, mut seen) = scripted(mpsc::unbounded_channel().1, Init::Typed(0x08)).await;
    let (first_tx, first) = oneshot::channel();
    let mut first_tx = Some(first_tx);
    let mut monitor =
        Box::pin(
            client.pvmonitor_events("MON:PV", None, MonitorEventMask::default(), move |ev| {
                if matches!(ev, MonitorEvent::Data { .. })
                    && let Some(tx) = first_tx.take()
                {
                    let _ = tx.send(());
                }
            }),
        );
    tokio::select! {
        end = &mut monitor => panic!("the monitor ended before its first update: {end:?}"),
        got = tokio::time::timeout(FACT_BUDGET, first) => {
            got.expect("the first update never reached the callback")
                .expect("the callback was dropped");
        }
    }
    drop(monitor);
    let Ok(Seen::MonitorInit { ioid }) = seen.try_recv() else {
        panic!("the server saw no MONITOR INIT first");
    };
    let frames = frames_until_destroy(&mut seen, ioid).await;
    assert!(
        frames.contains(&Seen::Destroy { sid: SID, ioid }),
        "the dropped monitor {ioid:#x} sent no DESTROY_REQUEST: {frames:?}"
    );
    drop(client);
}

/// A subscription whose callback panicked, with its handle still held.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_panicked_monitor_callback_destroys_its_op_and_fails_its_handle() {
    let (client, mut seen) = scripted(mpsc::unbounded_channel().1, Init::Typed(0x08)).await;
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_handle("MON:PV", |_, _| panic!("the subscriber's callback"), |_| {}),
    )
    .await
    .expect("monitor setup timed out")
    .expect("subscribe");
    let Some(Seen::MonitorInit { ioid }) = tokio::time::timeout(FACT_BUDGET, seen.recv())
        .await
        .expect("no MONITOR INIT")
    else {
        panic!("the server saw no MONITOR INIT first");
    };
    let frames = frames_until_destroy(&mut seen, ioid).await;
    assert!(
        frames.contains(&Seen::Destroy { sid: SID, ioid }),
        "the panicked monitor {ioid:#x} sent no DESTROY_REQUEST: {frames:?}"
    );
    let end = tokio::time::timeout(FACT_BUDGET, handle.wait_terminal())
        .await
        .expect("the panicked monitor's task never ended");
    assert!(matches!(end, MonitorTermination::Failed(_)), "{end:?}");
    drop(client);
}

/// A monitor whose INIT the server refused.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_monitor_init_destroys_its_op() {
    let (client, mut seen) = scripted(mpsc::unbounded_channel().1, Init::Refused(0x08)).await;
    let end = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_events("MON:PV", None, MonitorEventMask::default(), |_| {}),
    )
    .await
    .expect("the refused monitor never ended");
    assert!(
        matches!(end, Err(PvaError::RemoteError(_))),
        "a refused INIT ends the monitor with its RemoteError: {end:?}"
    );
    let Ok(Seen::MonitorInit { ioid }) = seen.try_recv() else {
        panic!("the server saw no MONITOR INIT first");
    };
    let frames = frames_until_destroy(&mut seen, ioid).await;
    assert!(
        frames.contains(&Seen::Destroy { sid: SID, ioid }),
        "the refused monitor {ioid:#x} sent no DESTROY_REQUEST (pvxs destroys an \
         op a non-final reply ended, clientmon.cpp:743-753): {frames:?}"
    );
    drop(client);
}

/// A monitor whose INIT reply carries FINISH, which ends the op on the
/// server: refused, it ends with the RemoteError, and typed, it ends clean,
/// neither with a DESTROY_REQUEST (pvxs sends one only for a non-final reply,
/// `clientmon.cpp:743-753`).
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_ended_by_its_init_reply_is_not_destroyed() {
    for (init, refused) in [(Init::Refused(0x18), true), (Init::Typed(0x18), false)] {
        let (client, mut seen) = scripted(mpsc::unbounded_channel().1, init).await;
        let run = || client.pvmonitor_events("MON:PV", None, MonitorEventMask::default(), |_| {});
        let end = tokio::time::timeout(FACT_BUDGET, run())
            .await
            .expect("the monitor never ended at its final INIT reply");
        assert_eq!(
            matches!(end, Err(PvaError::RemoteError(_))),
            refused,
            "{end:?}"
        );
        if !refused {
            end.expect("a typed final INIT ends the monitor clean");
        }
        let Ok(Seen::MonitorInit { ioid }) = seen.try_recv() else {
            panic!("the server saw no MONITOR INIT first");
        };
        // The next monitor's INIT goes out on the circuit's one send queue,
        // after any DESTROY_REQUEST the first queued as it ended.
        let barrier = fact_budget::barrier::until_async(
            "a monitor whose INIT reply carried FINISH sent DESTROY_REQUEST",
            |f| *f == Seen::Destroy { sid: SID, ioid },
            |f| matches!(f, Seen::MonitorInit { .. }),
            async |remaining| {
                tokio::time::timeout(remaining, seen.recv())
                    .await
                    .ok()
                    .flatten()
            },
        );
        let _ = tokio::join!(tokio::time::timeout(FACT_BUDGET, run()), barrier);
        drop(client);
    }
}

/// A monitor whose INIT reply carries FINISH: its event stream reports the
/// connection and no `Finished`, as pvxs pushes `Connected` as it sends INIT
/// and queues `Finished()` only for a final reply past INIT
/// (`clientmon.cpp:371-377`, `:677-681`, `:719-724`), while a handle's
/// connection state still leaves `Connected` through `Finished`.
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_ended_by_its_init_reply_reports_no_finished_event() {
    let (client, _seen) = scripted(mpsc::unbounded_channel().1, Init::Typed(0x18)).await;
    let events = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let sink = events.clone();
    let mask = MonitorEventMask {
        mask_connected: false,
        mask_disconnected: false,
    };
    tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_events("MON:PV", None, mask, move |ev| {
            sink.lock().unwrap().push(ev)
        }),
    )
    .await
    .expect("the monitor never ended at its final INIT reply")
    .expect("a typed final INIT ends the monitor clean");
    let events = std::mem::take(&mut *events.lock().unwrap());
    assert!(
        matches!(events[..], [MonitorEvent::Connected { .. }]),
        "{events:?}"
    );
    drop(client);

    let (client, _seen) = scripted(mpsc::unbounded_channel().1, Init::Typed(0x18)).await;
    let conn = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let sink = conn.clone();
    let handle = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_handle("MON:PV", |_, _| {}, move |ev| sink.lock().unwrap().push(ev)),
    )
    .await
    .expect("the handle monitor never opened")
    .expect("the handle monitor opens");
    let end = tokio::time::timeout(FACT_BUDGET, handle.wait_terminal())
        .await
        .expect("the handle monitor never ended at its final INIT reply");
    assert!(matches!(end, MonitorTermination::Ended), "{end:?}");
    let conn = std::mem::take(&mut *conn.lock().unwrap());
    assert!(
        matches!(
            conn[..],
            [
                MonitorConnEvent::Connected { .. },
                MonitorConnEvent::Initialized { .. },
                MonitorConnEvent::Finished
            ]
        ),
        "{conn:?}"
    );
    drop(client);
}
