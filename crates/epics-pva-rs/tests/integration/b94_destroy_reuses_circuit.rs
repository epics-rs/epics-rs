//! B94: a server's DESTROY_CHANNEL makes the client dial a new circuit.
//!
//! `ensure_active` answers a destroyed channel by re-searching and also
//! `pool.invalidate`s the server's address (channel.rs, `force_research`),
//! so the channel's reconnect dials a second TCP circuit to a server whose
//! first circuit is still open and serving another channel. pvxs
//! re-searches and `Connection::build` takes the live circuit from
//! `connByAddr` (clientconn.cpp:44-56); the invalidate is meant only for a
//! server whose GUID changed.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "B94:PV";
/// Another PV on the same server, which keeps the first circuit in use.
const OTHER: &str = "B94:OTHER";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Accepted,
    Destroyed { sid: u32 },
    Get { sid: u32, subcmd: u8 },
    DestroyRequest { sid: u32 },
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

/// Destroys the channel right after the first GET EXEC's value, and from
/// then on answers nothing on that SID.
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
    let _ = seen.send(Seen::Accepted);

    let (mut cid_of_sid, mut dead, mut name_of_sid) =
        (HashMap::new(), HashSet::new(), HashMap::new());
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
                let n = payload[6] as usize; // one-byte size: names < 254 bytes
                name_of_sid.insert(
                    sid,
                    String::from_utf8_lossy(&payload[7..7 + n]).into_owned(),
                );
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::DestroyRequest {
                    sid: u32_at(&payload, 0),
                });
                None
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let _ = seen.send(Seen::Get { sid, subcmd });
                if dead.contains(&sid) {
                    None
                } else {
                    let mut p = Vec::new();
                    p.put_u32(ioid, ORDER);
                    p.put_u8(subcmd);
                    Status::ok().write_into(ORDER, &mut p);
                    if subcmd & 0x08 != 0 {
                        epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                        Some(app_frame(Command::Get.code(), p))
                    } else {
                        p.put_u8(0x01); // bitset: one byte follows
                        p.put_u8(0x02); // bit 1 = `value`
                        p.extend_from_slice(&1.0f64.to_le_bytes());
                        let mut out = app_frame(Command::Get.code(), p);
                        if name_of_sid.get(&sid).map(String::as_str) == Some(PV)
                            && execs.fetch_add(1, Ordering::Relaxed) == 0
                        {
                            dead.insert(sid);
                            let _ = seen.send(Seen::Destroyed { sid });
                            let mut d = Vec::new();
                            d.put_u32(sid, ORDER);
                            d.put_u32(cid_of_sid.get(&sid).copied().unwrap_or(0), ORDER);
                            out.extend_from_slice(&app_frame(Command::DestroyChannel.code(), d));
                        }
                        Some(out)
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
async fn a_server_destroy_reconnects_on_the_open_circuit() {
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

    // OTHER keeps the first circuit in use across PV's destruction.
    let other = client.pvget(OTHER).await;
    assert!(other.is_ok(), "pvget {OTHER}: {other:?}");
    let first = client.pvget(PV).await;
    assert!(first.is_ok(), "first pvget: {first:?}");
    // The second GET starts once the client has handled the destroy: the
    // channel leaves its circuit's report.
    tokio::time::timeout(FACT_BUDGET, async {
        while client
            .report_zeroed(false)
            .connections
            .iter()
            .any(|c| c.channels.iter().any(|ch| ch.name == PV))
        {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await
    .expect("the client did not handle the DESTROY_CHANNEL");
    let second = tokio::time::timeout(FACT_BUDGET, client.pvget(PV))
        .await
        .expect("pvget hung");
    assert!(second.is_ok(), "second pvget: {second:?}");
    let again = client.pvget(OTHER).await;
    assert!(again.is_ok(), "pvget {OTHER} after: {again:?}");

    let mut frames = Vec::new();
    while let Ok(ev) = seen.try_recv() {
        frames.push(ev);
    }
    assert!(
        frames.iter().any(|f| matches!(f, Seen::Destroyed { .. })),
        "the server destroyed no channel: {frames:?}"
    );
    let accepts = frames
        .iter()
        .filter(|f| matches!(f, Seen::Accepted))
        .count();
    assert_eq!(
        accepts, 1,
        "the client dialled {accepts} circuits to one live server; frames: {frames:?}"
    );
}
