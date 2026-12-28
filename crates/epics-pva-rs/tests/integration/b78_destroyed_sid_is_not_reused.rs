//! No op of a channel the server destroyed sends on the destroyed SID.
//!
//! pvxs `Channel::disconnect` moves the channel to `Searching` and spoils its
//! SID (`client.cpp:188-189`) before it runs any op's `disconnected`
//! (`client.cpp:198-203`), which puts a GET back to pending
//! (`clientget.cpp:392-396`); so an op sees the channel as gone before it can
//! run again. Many GETs are kept waiting on one channel, then the server
//! answers the last one's EXEC with DESTROY_CHANNEL; every op runs again at
//! once, and none may run on the destroyed SID.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
/// GETs kept waiting on the channel before the server destroys it.
const OPS: usize = 300;
/// Rounds per run: one round catches the race about half the time.
const ROUNDS: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create { sid: u32 },
    Init { sid: u32, ioid: u32 },
    Exec { sid: u32, ioid: u32 },
    DestroyedChannel { sid: u32 },
}

fn intro() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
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

/// Server-wide, as the client may re-create the channel on a new circuit.
struct Counts {
    next_sid: AtomicU32,
    execs: AtomicUsize,
}

/// GET EXECs before the `OPS`-th get no reply, the `OPS`-th is answered with
/// DESTROY_CHANNEL, later ones with the value.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    counts: Arc<Counts>,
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

    let mut cids = std::collections::HashMap::new();
    let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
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
                let sid = counts.next_sid.fetch_add(1, Ordering::SeqCst);
                cids.insert(sid, cid);
                let _ = seen.send(Seen::Create { sid });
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
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                    Some(app_frame(Command::Get.code(), p))
                } else {
                    let _ = seen.send(Seen::Exec { sid, ioid });
                    let n = counts.execs.fetch_add(1, Ordering::SeqCst) + 1;
                    if n < OPS {
                        None
                    } else if n == OPS {
                        let _ = seen.send(Seen::DestroyedChannel { sid });
                        let mut d = Vec::new();
                        d.put_u32(sid, ORDER);
                        d.put_u32(cids.get(&sid).copied().unwrap_or(0), ORDER);
                        Some(app_frame(Command::DestroyChannel.code(), d))
                    } else {
                        p.put_u8(0x01); // bitset: one byte follows
                        p.put_u8(0x02); // bit 1 = `value`
                        p.extend_from_slice(&1.0f64.to_le_bytes());
                        Some(app_frame(Command::Get.code(), p))
                    }
                }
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

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn no_op_runs_again_on_the_sid_the_server_destroyed() {
    for round in 1..=ROUNDS {
        one_round(round).await;
    }
}

/// One server and client: `OPS` GETs wait, the channel is destroyed, all run
/// again.
async fn one_round(round: usize) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, mut seen) = mpsc::unbounded_channel();
    let counts = Arc::new(Counts {
        next_sid: AtomicU32::new(SID),
        execs: AtomicUsize::new(0),
    });
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, counts.clone(), tx.clone()));
        }
    });
    let client = Arc::new(
        PvaClient::builder()
            .server_addr(addr)
            .timeout(FACT_BUDGET)
            .build(),
    );

    let mut gets = tokio::task::JoinSet::new();
    for _ in 0..OPS {
        let client = client.clone();
        gets.spawn(async move { client.pvget("B78:PV").await });
    }
    let mut failed = Vec::new();
    while let Some(got) = gets.join_next().await {
        if let Err(e) = got.expect("pvget task panicked") {
            failed.push(e.to_string());
        }
    }

    let mut frames = Vec::new();
    while let Ok(ev) = seen.try_recv() {
        frames.push(ev);
    }
    let Some(at) = frames
        .iter()
        .position(|f| matches!(f, Seen::DestroyedChannel { .. }))
    else {
        panic!(
            "round {round}: the server destroyed no channel ({} failed GETs: {failed:?})",
            failed.len()
        );
    };
    let Seen::DestroyedChannel { sid } = frames[at] else {
        unreachable!()
    };
    let on_dead: Vec<_> = frames[at + 1..]
        .iter()
        .filter(|f| matches!(f, Seen::Init { sid: s, .. } | Seen::Exec { sid: s, .. } if *s == sid))
        .collect();
    assert!(
        on_dead.is_empty(),
        "round {round}: {} GET frame(s) were sent on SID {sid} after the server destroyed it; \
         pvxs spoils the SID before any op runs again (client.cpp:188-203). Frames: {on_dead:?}",
        on_dead.len()
    );
    assert!(
        failed.is_empty(),
        "round {round}: {} GET(s) failed: {failed:?}",
        failed.len()
    );
}
