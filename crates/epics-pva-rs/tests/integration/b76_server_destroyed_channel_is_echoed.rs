//! A channel the server destroys is answered with DESTROY_CHANNEL.
//!
//! pvxs `Connection::handle_DESTROY_CHANNEL` (`clientconn.cpp:415-447`) runs
//! `Channel::disconnect` on the still-`Active` channel, which sends
//! DESTROY_CHANNEL(sid, cid) back before it re-searches
//! (`client.cpp:176-186`). A pvxs server frees the channel's `chanBySID`
//! entry only on that echo (`serverchan.cpp:371-412`); the unsolicited
//! destroy's `ServerChan::cleanup` leaves it (`serverchan.cpp:43-60`,
//! `:130-157`), so a client that never echoes leaks one server channel per
//! destroy for the circuit's life.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create {
        sid: u32,
        cid: u32,
    },
    /// The server sent DESTROY_CHANNEL(`sid`, `cid`).
    Destroyed {
        sid: u32,
        cid: u32,
    },
    /// The client sent DESTROY_CHANNEL(`sid`, `cid`).
    Echo {
        sid: u32,
        cid: u32,
    },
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

/// Serves one PV on one channel; answers the first GET EXEC with the value
/// and then DESTROY_CHANNEL, later ones with the value.
async fn serve_conn(mut sock: tokio::net::TcpStream, seen: mpsc::UnboundedSender<Seen>) {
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

    let (mut next_sid, mut cid_of_sid, mut execs) = (SID, std::collections::HashMap::new(), 0);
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
                let (cid, sid) = (u32_at(&payload, 2), next_sid);
                next_sid += 1;
                cid_of_sid.insert(sid, cid);
                let _ = seen.send(Seen::Create { sid, cid });
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::DestroyChannel.code() {
                let _ = seen.send(Seen::Echo {
                    sid: u32_at(&payload, 0),
                    cid: u32_at(&payload, 4),
                });
                None
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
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
                    execs += 1;
                    if execs == 1 {
                        let cid = cid_of_sid.get(&sid).copied().unwrap_or(0);
                        let _ = seen.send(Seen::Destroyed { sid, cid });
                        let mut d = Vec::new();
                        d.put_u32(sid, ORDER);
                        d.put_u32(cid, ORDER);
                        out.extend_from_slice(&app_frame(Command::DestroyChannel.code(), d));
                    }
                    Some(out)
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
async fn a_channel_the_server_destroys_is_answered_with_destroy_channel() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, mut seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, tx.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();

    let got = tokio::time::timeout(Duration::from_secs(10), client.pvget("B76:PV"))
        .await
        .expect("pvget timed out");
    assert!(got.is_ok(), "pvget: {got:?}");

    let mut frames = Vec::new();
    let mut destroyed = None;
    let deadline = tokio::time::Instant::now() + FACT_BUDGET;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        match ev {
            Seen::Destroyed { sid, cid } if destroyed.is_none() => destroyed = Some((sid, cid)),
            Seen::Echo { sid, cid } if destroyed == Some((sid, cid)) => break,
            _ => {}
        }
    }
    let Some((sid, cid)) = destroyed else {
        panic!("the server destroyed no channel: {frames:?}");
    };
    assert!(
        frames.contains(&Seen::Echo { sid, cid }),
        "the client did not answer the server's DESTROY_CHANNEL(sid={sid}, cid={cid}) with its \
         own (pvxs Channel::disconnect, client.cpp:176-186), so a pvxs server keeps the channel \
         in chanBySID for the circuit's life. Frames: {frames:?}"
    );
}
