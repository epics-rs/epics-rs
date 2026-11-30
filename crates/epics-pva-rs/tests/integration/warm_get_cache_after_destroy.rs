//! A GET op cached after the server destroyed its channel stays dead.
//!
//! The server answers a GET with its value and CMD_DESTROY_CHANNEL at once,
//! so the client can handle the destroy before the GET's task caches its
//! op for the warm path. pvxs's destroy takes the channel's ops with it
//! (`GPROp::disconnected`, `clientget.cpp:380-404`) and nothing brings an
//! op back. The next `pvget_many` must run on a new channel and send
//! nothing on the destroyed SID: no warm EXEC, and no DESTROY_REQUEST for
//! the op.
//!
//! The race is lost in well under one try in a hundred, so the test runs
//! it [`ROUNDS`] times; every GET's channel is destroyed, so each GET
//! checks the round before it and sets up the next.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "D:PV";
const ROUNDS: usize = 150;
/// Each call's own bound, inside which a GET on a live channel finishes.
const CALL: Duration = Duration::from_secs(10);

/// A frame the client sent, by the SID it names.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create { sid: u32 },
    Exec { sid: u32 },
    Destroy { sid: u32 },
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

/// Answers the first GET exec on each channel with its value followed by
/// DESTROY_CHANNEL, and any later one with its value.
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

    let mut cids = HashMap::new();
    let mut executed = HashSet::new();
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let Ok(got) = sock.read(&mut chunk).await else {
            return;
        };
        if got == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..got]);
        while buf.len() >= 8 {
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            let reply = if cmd == Command::ConnectionValidation.code() {
                app_frame(Command::ConnectionValidated.code(), vec![0xFF])
            } else if cmd == Command::CreateChannel.code() {
                let cid = u32_at(&payload, 2);
                let sid = next_sid.fetch_add(1, Ordering::SeqCst);
                cids.insert(sid, cid);
                let _ = seen.send(Seen::Create { sid });
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                    app_frame(Command::Get.code(), p)
                } else {
                    let _ = seen.send(Seen::Exec { sid });
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                    let mut out = app_frame(Command::Get.code(), p);
                    if executed.insert(sid) {
                        let mut d = Vec::new();
                        d.put_u32(sid, ORDER);
                        d.put_u32(cids.get(&sid).copied().unwrap_or(0), ORDER);
                        out.extend_from_slice(&app_frame(Command::DestroyChannel.code(), d));
                    }
                    out
                }
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
                    sid: u32_at(&payload, 0),
                });
                continue;
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

async fn client() -> (PvaClient, mpsc::UnboundedReceiver<Seen>) {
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
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();
    (client, rx)
}

async fn get(client: &PvaClient) -> Result<(), String> {
    let call = async {
        let mut got = client.pvget_many(&[PV]).await;
        got.remove(0).map(drop).map_err(|e| format!("{e:?}"))
    };
    tokio::time::timeout(CALL, call)
        .await
        .map_err(|_| format!("not done in {CALL:?}"))?
}

/// Waits until the client has handled the DESTROY_CHANNEL that followed
/// the last GET's reply: the channel leaves its connection's report.
async fn destroy_handled(client: &PvaClient) {
    let on_conn = || {
        client
            .report()
            .connections
            .iter()
            .any(|c| c.channels.iter().any(|ch| ch.name == PV))
    };
    tokio::time::timeout(CALL, async {
        while on_conn() {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await
    .expect("the client did not handle the DESTROY_CHANNEL");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_after_its_cached_op_was_destroyed_sends_nothing_on_it() {
    let (client, mut seen) = client().await;
    let mut dead: Option<u32> = None;
    for round in 0..ROUNDS {
        get(&client)
            .await
            .unwrap_or_else(|e| panic!("round {round}: {e}"));
        // The server recorded each frame before answering the GET.
        let frames: Vec<Seen> = std::iter::from_fn(|| seen.try_recv().ok()).collect();
        let created: Vec<u32> = frames
            .iter()
            .filter_map(|f| match f {
                Seen::Create { sid } => Some(*sid),
                _ => None,
            })
            .collect();
        assert_eq!(
            created.len(),
            1,
            "round {round}: the GET did not run on a new channel: {frames:?}"
        );
        if let Some(dead) = dead {
            assert!(
                !frames.iter().any(|f| matches!(
                    f,
                    Seen::Exec { sid } | Seen::Destroy { sid } if *sid == dead
                )),
                "round {round}: the client sent on SID {dead}, whose channel the \
                 server destroyed, so its cached op came back: {frames:?}"
            );
        }
        dead = Some(created[0]);
        destroy_handled(&client).await;
    }
}
