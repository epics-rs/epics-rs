//! A warm GET whose op the server dropped runs again at once.
//!
//! When the server destroys the channel, or the circuit drops, pvxs runs
//! `GPROp::disconnected` for the channel's ops (`clientconn.cpp:176-205`,
//! `:417-430`), which puts a GET back on its channel's pending list
//! (`clientget.cpp:380-404`). The GET goes out again as soon as the channel is
//! Active; it does not wait out its timeout first. One test per way the op is
//! lost (DESTROY_CHANNEL, the circuit closing) and per warm-GET caller
//! (`pvget`, `pvget_many`).
//!
//! The scripted server answers everything except the warm exec (the second
//! GET exec it sees), which it answers per [`Lose`]. The client's timeout is
//! longer than each call's own bound, so a GET that waits it out fails there.

// RTEMS-EXEC-MODEL-ALLOW(4): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
/// The client's op timeout, which a GET that waits for a lost reply runs out.
const OP_TIMEOUT: Duration = Duration::from_secs(60);
/// Each call's own bound.
const CALL: Duration = Duration::from_secs(15);

/// How the server answers the warm exec.
#[derive(Clone, Copy)]
enum Lose {
    /// DESTROY_CHANNEL for the exec's channel.
    DestroyChannel,
    /// It closes the circuit.
    Circuit,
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

/// SIDs and the exec count are server-wide: a channel re-created on a new
/// circuit gets a new SID, and only the second exec overall is lost.
struct Counts {
    next_sid: AtomicU32,
    execs: AtomicUsize,
}

async fn serve_conn(mut sock: tokio::net::TcpStream, lose: Lose, counts: Arc<Counts>) {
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
                let sid = counts.next_sid.fetch_add(1, Ordering::SeqCst);
                cids.insert(sid, cid);
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let warm = subcmd & 0x08 == 0 && counts.execs.fetch_add(1, Ordering::SeqCst) == 1;
                match (warm, lose) {
                    (true, Lose::Circuit) => return,
                    (true, Lose::DestroyChannel) => {
                        let mut p = Vec::new();
                        p.put_u32(sid, ORDER);
                        p.put_u32(cids.get(&sid).copied().unwrap_or(0), ORDER);
                        app_frame(Command::DestroyChannel.code(), p)
                    }
                    (false, _) => {
                        let mut p = Vec::new();
                        p.put_u32(ioid, ORDER);
                        p.put_u8(subcmd);
                        Status::ok().write_into(ORDER, &mut p);
                        if subcmd & 0x08 != 0 {
                            epics_pva_rs::pvdata::encode::encode_type_desc(
                                &pv_type(),
                                ORDER,
                                &mut p,
                            );
                        } else {
                            p.put_u8(0x01); // bitset: one byte follows
                            p.put_u8(0x02); // bit 1 = `value`
                            p.extend_from_slice(&1.0f64.to_le_bytes());
                        }
                        app_frame(Command::Get.code(), p)
                    }
                }
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

async fn client(lose: Lose) -> PvaClient {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let counts = Arc::new(Counts {
        next_sid: AtomicU32::new(42),
        execs: AtomicUsize::new(0),
    });
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, lose, counts.clone()));
        }
    });
    PvaClient::builder()
        .server_addr(addr)
        .timeout(OP_TIMEOUT)
        .build()
}

async fn get(client: &PvaClient, many: bool) -> Result<(), String> {
    let call = async {
        if many {
            let mut got = client.pvget_many(&["L:PV"]).await;
            got.remove(0).map(drop).map_err(|e| format!("{e:?}"))
        } else {
            client
                .pvget("L:PV")
                .await
                .map(drop)
                .map_err(|e| format!("{e:?}"))
        }
    };
    tokio::time::timeout(CALL, call)
        .await
        .map_err(|_| format!("not done in {CALL:?}"))?
}

async fn warm_get_runs_again(lose: Lose, many: bool, what: &str) {
    let client = client(lose).await;
    get(&client, many)
        .await
        .unwrap_or_else(|e| panic!("{what}: the first GET: {e}"));
    let got = get(&client, many).await;
    assert!(
        got.is_ok(),
        "{what}: the warm GET waited for a reply its lost op will never get, instead \
         of running again (pvxs clientget.cpp:380-404): {got:?}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_pvget_on_a_destroyed_channel_runs_again() {
    warm_get_runs_again(Lose::DestroyChannel, false, "pvget, DESTROY_CHANNEL").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_pvget_whose_circuit_closed_runs_again() {
    warm_get_runs_again(Lose::Circuit, false, "pvget, circuit closed").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_on_a_destroyed_channel_runs_again() {
    warm_get_runs_again(Lose::DestroyChannel, true, "pvget_many, DESTROY_CHANNEL").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_whose_circuit_closed_runs_again() {
    warm_get_runs_again(Lose::Circuit, true, "pvget_many, circuit closed").await;
}
