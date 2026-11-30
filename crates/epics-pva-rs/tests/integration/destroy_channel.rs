//! When the client names a channel in a CMD_DESTROY_CHANNEL.
//!
//! A channel closed, or dropped by its last holder, sends DESTROY_CHANNEL
//! with its server and client ids, as pvxs `~Channel` and
//! `Channel::disconnect` do (`client.cpp:115-118`, `:176-186`), and its ops
//! go with it: none sends a DESTROY_REQUEST (`client.cpp:197-203`). Closing
//! the client sends none, as pvxs cleans up the connections before it drops
//! the channels (`client.cpp:707-718`).
//!
//! Each test first connects another channel, which keeps the circuit open
//! after the channel under test is gone.

// RTEMS-EXEC-MODEL-ALLOW(4): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::{CacheAction, PvaClient};
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
/// How long the server keeps recording after the client's last call.
const WINDOW: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create { sid: u32, cid: u32 },
    Init { sid: u32, ioid: u32 },
    DestroyChannel { sid: u32, cid: u32 },
    DestroyRequest { sid: u32, ioid: u32 },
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

/// A server of `NTScalar<double>` PVs under any name, recording what the
/// client sends.
async fn spawn_server() -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, rx) = mpsc::unbounded_channel();
    let next_sid = Arc::new(AtomicU32::new(42));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, next_sid.clone(), tx.clone()));
        }
    });
    (addr, rx)
}

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    next_sid: Arc<AtomicU32>,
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

    let intro = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let Ok(n) = sock.read(&mut chunk).await else {
            return;
        };
        if n == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..n]);
        while buf.len() >= 8 {
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            let reply = if cmd == Command::ConnectionValidation.code() {
                Some(app_frame(Command::ConnectionValidated.code(), vec![0xFF]))
            } else if cmd == Command::CreateChannel.code() {
                let cid = u32_at(&payload, 2);
                let sid = next_sid.fetch_add(1, Ordering::SeqCst);
                let _ = seen.send(Seen::Create { sid, cid });
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::Init { sid, ioid });
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro, ORDER, &mut p);
                } else {
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                }
                Some(app_frame(Command::Get.code(), p))
            } else if cmd == Command::DestroyChannel.code() {
                let _ = seen.send(Seen::DestroyChannel {
                    sid: u32_at(&payload, 0),
                    cid: u32_at(&payload, 4),
                });
                None
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::DestroyRequest {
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

/// A channel the client opened and ran one GET on.
struct Opened {
    sid: u32,
    cid: u32,
    /// The ioid of the GET's op, which the client keeps for the next GET.
    ioid: u32,
}

/// Opens `name` with one GET, with every frame the server saw so far
/// consumed.
async fn open(client: &PvaClient, name: &str, seen: &mut mpsc::UnboundedReceiver<Seen>) -> Opened {
    tokio::time::timeout(Duration::from_secs(10), client.pvget(name))
        .await
        .unwrap_or_else(|_| panic!("pvget {name} timed out"))
        .unwrap_or_else(|e| panic!("pvget {name}: {e}"));
    // The server recorded the GET before answering it.
    let (mut create, mut ioid) = (None, None);
    while let Ok(ev) = seen.try_recv() {
        match ev {
            Seen::Create { sid, cid } => create = Some((sid, cid)),
            Seen::Init { ioid: i, .. } => ioid = Some(i),
            _ => {}
        }
    }
    let (sid, cid) = create.unwrap_or_else(|| panic!("{name}: no CREATE_CHANNEL"));
    Opened {
        sid,
        cid,
        ioid: ioid.unwrap_or_else(|| panic!("{name}: no GET INIT")),
    }
}

fn client(addr: std::net::SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build()
}

/// Every frame the server records within [`WINDOW`].
async fn frames(seen: &mut mpsc::UnboundedReceiver<Seen>) -> Vec<Seen> {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
    }
    frames
}

/// Asserts that the client destroyed `chan`, once, and sent no
/// DESTROY_REQUEST for its op.
async fn assert_destroyed(entry: &str, chan: &Opened, seen: &mut mpsc::UnboundedReceiver<Seen>) {
    let frames = frames(seen).await;
    let want = Seen::DestroyChannel {
        sid: chan.sid,
        cid: chan.cid,
    };
    assert_eq!(
        frames.iter().filter(|f| **f == want).count(),
        1,
        "{entry}: want one DESTROY_CHANNEL(sid={}, cid={:#x}) (pvxs Channel::disconnect, \
         client.cpp:176-186). Frames: {frames:?}",
        chan.sid,
        chan.cid
    );
    assert!(
        !frames.contains(&Seen::DestroyRequest {
            sid: chan.sid,
            ioid: chan.ioid
        }),
        "{entry}: the destroyed channel's op {:#x} sent a DESTROY_REQUEST too. Frames: {frames:?}",
        chan.ioid
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_disconnected_channel_sends_destroy_channel() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    open(&client, "B52:OTHER", &mut seen).await;
    let chan = open(&client, "B52:PV", &mut seen).await;
    client
        .cache_clear_action("B52:PV", CacheAction::Disconnect)
        .await;
    assert_destroyed("disconnected channel", &chan, &mut seen).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_channel_dropped_from_the_cache_sends_destroy_channel() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    open(&client, "B52:OTHER", &mut seen).await;
    let chan = open(&client, "B52:PV", &mut seen).await;
    client.cache_clear_action("B52:PV", CacheAction::Drop).await;
    assert_destroyed("dropped channel", &chan, &mut seen).await;
}

/// The sweep marks an unused channel and collects it on its next pass.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_channel_the_cache_sweep_collects_sends_destroy_channel() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    open(&client, "B52:OTHER", &mut seen).await;
    let chan = open(&client, "B52:PV", &mut seen).await;
    client.cache_clear("B52:PV").await;
    client.cache_clear("B52:PV").await;
    assert_destroyed("swept channel", &chan, &mut seen).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn closing_the_client_sends_no_destroy_channel() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    open(&client, "B52:OTHER", &mut seen).await;
    open(&client, "B52:PV", &mut seen).await;
    client.close();
    let frames = frames(&mut seen).await;
    assert!(
        !frames
            .iter()
            .any(|f| matches!(f, Seen::DestroyChannel { .. })),
        "closing the client sent DESTROY_CHANNEL; pvxs closes the circuits first \
         (client.cpp:707-718). Frames: {frames:?}"
    );
}
