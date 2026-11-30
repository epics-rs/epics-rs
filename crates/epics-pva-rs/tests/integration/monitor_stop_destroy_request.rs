//! When a stopped monitor names its ioid in a DESTROY_REQUEST.
//!
//! pvxs `_cancel` destroys a subscription only from Idle or Running
//! (`clientmon.cpp:317-318`). A server's DESTROY_CHANNEL has already moved
//! the channel's ops to Connecting through `disconnected()`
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

use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::{mpsc, oneshot};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::SubscriptionHandle;
use epics_pva_rs::proto::{
    BitSet, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
/// How long the server keeps recording after the stop.
const WINDOW: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    MonitorInit { ioid: u32 },
    EchoResponse,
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
    );
    body.extend_from_slice(&BitSet::new().encode(ORDER));
    body
}

/// Serves the one circuit the client opens. `destroy_channel` makes it send
/// DESTROY_CHANNEL for [`SID`] followed by a control ECHO_REQUEST, whose
/// response the client's reader sends only after handling the destroy.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    mut destroy_channel: mpsc::UnboundedReceiver<()>,
    seen: mpsc::UnboundedSender<Seen>,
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
            Some(()) = destroy_channel.recv() => {
                let mut p = Vec::new();
                p.put_u32(SID, ORDER);
                p.put_u32(1, ORDER);
                let mut out = app_frame(Command::DestroyChannel.code(), p);
                PvaHeader::control(true, ORDER, ControlCommand::EchoRequest.code(), 0)
                    .write_into(&mut out);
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
                if buf[3] == ControlCommand::EchoResponse.code() {
                    let _ = seen.send(Seen::EchoResponse);
                }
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
                    p.put_u8(0x08);
                    Status::ok().write_into(ORDER, &mut p);
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                    Some(app_frame(Command::Monitor.code(), p))
                } else if subcmd & 0x40 != 0 {
                    p.put_u8(0x00);
                    p.extend_from_slice(&update_body(1.5));
                    Some(app_frame(Command::Monitor.code(), p))
                } else {
                    None
                }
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

/// A subscription whose first callback is running and held. Each message on
/// `destroy_rx` makes the server destroy the channel.
async fn held_subscription(destroy_rx: mpsc::UnboundedReceiver<()>) -> Held {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve_conn(sock, destroy_rx, seen_tx).await;
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();

    let (entered_tx, entered) = oneshot::channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let mut first = Some((entered_tx, held));
    let handle = tokio::time::timeout(
        Duration::from_secs(10),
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
    tokio::time::timeout(Duration::from_secs(10), entered)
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

/// Every frame the server records within [`WINDOW`].
async fn frames_within_window(seen: &mut mpsc::UnboundedReceiver<Seen>) -> Vec<Seen> {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
    }
    frames
}

/// A subscription stopped on a live channel.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_stopped_monitor_destroys_its_op() {
    // The sender is dropped at once: this server never destroys the channel.
    let mut h = held_subscription(mpsc::unbounded_channel().1).await;
    h.handle.stop();
    drop(h.release);
    let frames = frames_within_window(&mut h.seen).await;
    assert!(
        frames.contains(&Seen::Destroy {
            sid: SID,
            ioid: h.ioid
        }),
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
    let (destroy_channel, destroy_rx) = mpsc::unbounded_channel();
    let mut h = held_subscription(destroy_rx).await;
    destroy_channel.send(()).expect("server running");
    let wait = async {
        loop {
            match h.seen.recv().await {
                Some(Seen::EchoResponse) => break,
                Some(_) => {}
                None => panic!("the scripted server stopped"),
            }
        }
    };
    tokio::time::timeout(Duration::from_secs(10), wait)
        .await
        .expect("the client never answered the ECHO_REQUEST after DESTROY_CHANNEL");
    h.handle.stop();
    drop(h.release);
    let frames = frames_within_window(&mut h.seen).await;
    assert!(
        !frames.iter().any(|f| matches!(f, Seen::Destroy { .. })),
        "a monitor whose channel the server destroyed sent DESTROY_REQUEST (pvxs \
         moved it to Connecting, clientmon.cpp:420-421, and _cancel sends only from \
         Idle or Running, :317-318): {frames:?}"
    );
    drop(h.client);
}
