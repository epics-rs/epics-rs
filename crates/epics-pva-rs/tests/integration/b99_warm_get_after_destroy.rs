//! B99: a warm GET whose channel the server destroys runs again at once.
//!
//! The warm GET's reply sender lives only in its op's
//! `IoidSlot::Reusable` entry in `by_ioid` (`arm_ioid_reusable`). A server
//! DESTROY_CHANNEL makes `end_sid` remove that entry, which drops the
//! sender, so the GET reads `Disconnected` and runs again on the channel's
//! next binding instead of waiting out its op timeout, as pvxs
//! `GPROp::disconnected` puts the op back to pending (clientget.cpp:392-396)
//! and the channel's re-search re-creates it (client.cpp:151-200).
//! `pvget` and `pvget_many` take the warm path alike.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: ByteOrder = ByteOrder::Little;
const PV: &str = "B99:PV";
// absence-window: the GET must not wait out its op timeout, FACT_BUDGET;
// a window well inside it is the claim.
const PROMPT: Duration = Duration::from_secs(2);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create,
    Destroyed { sid: u32 },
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

/// Answers every GET, except that the second EXEC overall is answered by
/// destroying its channel.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    seen: mpsc::UnboundedSender<Seen>,
    sids: Arc<AtomicU32>,
    execs: Arc<AtomicU32>,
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

    let mut cid_of_sid = HashMap::new();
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
                let (cid, sid) = (u32_at(&payload, 2), sids.fetch_add(1, Ordering::Relaxed));
                cid_of_sid.insert(sid, cid);
                let _ = seen.send(Seen::Create);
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
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                    Some(app_frame(Command::Get.code(), p))
                } else if execs.fetch_add(1, Ordering::Relaxed) == 1 {
                    let _ = seen.send(Seen::Destroyed { sid });
                    let mut d = Vec::new();
                    d.put_u32(sid, ORDER);
                    d.put_u32(cid_of_sid.get(&sid).copied().unwrap_or(0), ORDER);
                    Some(app_frame(Command::DestroyChannel.code(), d))
                } else {
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                    Some(app_frame(Command::Get.code(), p))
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

/// A client whose first `pvget` of [`PV`] has cached its GET op.
async fn cached_client() -> (PvaClient, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, mut seen) = mpsc::unbounded_channel();
    let (sids, execs) = (Arc::new(AtomicU32::new(42)), Arc::new(AtomicU32::new(0)));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, tx.clone(), sids.clone(), execs.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    tokio::time::timeout(FACT_BUDGET, client.pvget(PV))
        .await
        .expect("caching pvget timed out")
        .expect("caching pvget");
    while seen.try_recv().is_ok() {}
    (client, seen)
}

/// The server destroyed the channel, and the GET then ran on a new one.
fn assert_rerun(seen: &mut mpsc::UnboundedReceiver<Seen>) {
    let frames: Vec<Seen> = std::iter::from_fn(|| seen.try_recv().ok()).collect();
    assert!(
        frames.iter().any(|f| matches!(f, Seen::Destroyed { .. })),
        "the server destroyed no channel: {frames:?}"
    );
    assert!(
        frames.contains(&Seen::Create),
        "the GET did not run on a new channel: {frames:?}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_get_on_a_destroyed_channel_runs_again_at_once() {
    let (client, mut seen) = cached_client().await;
    let got = tokio::time::timeout(PROMPT, client.pvget(PV))
        .await
        .expect("the warm GET waited out its op after the server destroyed its channel");
    assert!(got.is_ok(), "{got:?}");
    assert_rerun(&mut seen);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_on_a_destroyed_channel_runs_again_at_once() {
    let (client, mut seen) = cached_client().await;
    let got = tokio::time::timeout(PROMPT, client.pvget_many(&[PV]))
        .await
        .expect("the warm GET waited out its op after the server destroyed its channel");
    assert!(got[0].is_ok(), "{got:?}");
    assert_rerun(&mut seen);
}
