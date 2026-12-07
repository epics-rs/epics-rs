//! A warm GET's reply goes through the same check as a cold GET's.
//!
//! The warm GET re-sends the exec of a GET op it kept. pvxs accepts only a
//! data reply for an op in `Exec` and answers any other kind with
//! `M.fault()` and `bev.reset()` (`clientget.cpp:487-503`), as it does a
//! reply whose value does not decode (`:466`, `:507-511`); the GET then runs
//! again on the next circuit (`:380-404`). A refused exec is the GET's
//! answer (`:520-530`), for `pvget` and `pvget_many` alike.
//!
//! On its first circuit the scripted server answers the first GET normally
//! and gets the second exec (the warm one) wrong; later circuits answer
//! everything.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;

/// How the first circuit answers the warm exec.
#[derive(Clone, Copy)]
enum WarmReply {
    /// An INIT reply: a kind pvxs faults for an op in `Exec`.
    WrongKind,
    /// A data reply whose bitset marks `value` but carries none.
    Undecodable,
    /// A status-only error: the server refused the reused op.
    Refused,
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

fn get_reply(ioid: u32, subcmd: u8, status: Status) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    let ok = status.is_success();
    status.write_into(ORDER, &mut p);
    if ok && subcmd & 0x08 != 0 {
        epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
    } else if ok {
        p.put_u8(0x01); // bitset: one byte follows
        p.put_u8(0x02); // bit 1 = `value`
        p.extend_from_slice(&1.0f64.to_le_bytes());
    }
    app_frame(Command::Get.code(), p)
}

/// Serves one circuit. SIDs are server-wide, so a channel re-created on a
/// new circuit gets a new one. `inits_after_warm` counts the GET INITs this
/// circuit sees after the warm exec.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    warm: Option<WarmReply>,
    next_sid: Arc<AtomicU32>,
    inits_after_warm: Arc<AtomicUsize>,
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

    let mut execs = 0;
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
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(next_sid.fetch_add(1, Ordering::SeqCst), ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                if subcmd & 0x08 != 0 {
                    if execs >= 2 {
                        inits_after_warm.fetch_add(1, Ordering::SeqCst);
                    }
                    get_reply(ioid, subcmd, Status::ok())
                } else {
                    execs += 1;
                    match (execs, warm) {
                        (2, Some(WarmReply::WrongKind)) => get_reply(ioid, 0x08, Status::ok()),
                        (2, Some(WarmReply::Undecodable)) => {
                            let mut p = Vec::new();
                            p.put_u32(ioid, ORDER);
                            p.put_u8(subcmd);
                            Status::ok().write_into(ORDER, &mut p);
                            p.put_u8(0x01); // bitset: one byte follows
                            p.put_u8(0x02); // bit 1 = `value`, never sent
                            app_frame(Command::Get.code(), p)
                        }
                        (2, Some(WarmReply::Refused)) => {
                            get_reply(ioid, subcmd, Status::error("binding gone"))
                        }
                        _ => get_reply(ioid, subcmd, Status::ok()),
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

struct Server {
    client: PvaClient,
    circuits: Arc<AtomicUsize>,
    /// GET INITs the first circuit saw after the warm exec.
    inits_after_warm: Arc<AtomicUsize>,
}

async fn server(warm: WarmReply) -> Server {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let circuits = Arc::new(AtomicUsize::new(0));
    let inits_after_warm = Arc::new(AtomicUsize::new(0));
    let (accepted, first_inits) = (circuits.clone(), inits_after_warm.clone());
    let next_sid = Arc::new(AtomicU32::new(42));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            let first = accepted.fetch_add(1, Ordering::SeqCst) == 0;
            let inits = if first {
                first_inits.clone()
            } else {
                Arc::new(AtomicUsize::new(0))
            };
            tokio::spawn(serve_conn(
                sock,
                first.then_some(warm),
                next_sid.clone(),
                inits,
            ));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    Server {
        client,
        circuits,
        inits_after_warm,
    }
}

async fn pvget_value(client: &PvaClient, many: bool) -> Result<(), String> {
    let call = async {
        if many {
            let mut got = client.pvget_many(&["W:PV"]).await;
            got.remove(0).map(drop).map_err(|e| format!("{e:?}"))
        } else {
            client
                .pvget("W:PV")
                .await
                .map(drop)
                .map_err(|e| format!("{e:?}"))
        }
    };
    tokio::time::timeout(FACT_BUDGET, call)
        .await
        .map_err(|_| "timed out".to_string())?
}

async fn a_faulting_reply_resets_the_circuit(warm: WarmReply, many: bool) {
    let what = if many { "pvget_many" } else { "pvget" };
    let s = server(warm).await;
    pvget_value(&s.client, many)
        .await
        .unwrap_or_else(|e| panic!("{what}: the first GET: {e}"));
    let got = pvget_value(&s.client, many).await;
    assert!(got.is_ok(), "{what}: the warm GET: {got:?}");
    assert_eq!(
        s.inits_after_warm.load(Ordering::SeqCst),
        0,
        "{what}: a faulting warm reply was taken for a forgotten op and the GET \
         ran cold on the same circuit; pvxs resets it (clientget.cpp:487-511)"
    );
    assert_eq!(
        s.circuits.load(Ordering::SeqCst),
        2,
        "{what}: the GET should run again over a second circuit"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_warm_reply_of_the_wrong_kind_resets_the_circuit() {
    a_faulting_reply_resets_the_circuit(WarmReply::WrongKind, false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_reply_of_the_wrong_kind_resets_the_circuit() {
    a_faulting_reply_resets_the_circuit(WarmReply::WrongKind, true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_warm_reply_that_does_not_decode_resets_the_circuit() {
    a_faulting_reply_resets_the_circuit(WarmReply::Undecodable, false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_reply_that_does_not_decode_resets_the_circuit() {
    a_faulting_reply_resets_the_circuit(WarmReply::Undecodable, true).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_the_server_refused_returns_the_refusal() {
    let s = server(WarmReply::Refused).await;
    pvget_value(&s.client, true)
        .await
        .unwrap_or_else(|e| panic!("the first GET: {e}"));
    let got = pvget_value(&s.client, true).await;
    assert!(
        got.as_ref().is_err_and(|e| e.contains("binding gone")),
        "a refused warm GET should return the server's refusal: {got:?}"
    );
    assert_eq!(
        s.inits_after_warm.load(Ordering::SeqCst),
        0,
        "a refused warm GET must not run again cold"
    );
    assert_eq!(s.circuits.load(Ordering::SeqCst), 1);
}

/// A refused warm exec is the GET's answer: running it cold would run the
/// source's GET twice, since pvxs and this crate's server never answer an
/// ioid they forgot (`serverget.cpp:421-428`).
#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_warm_get_the_server_refused_returns_the_refusal() {
    let s = server(WarmReply::Refused).await;
    pvget_value(&s.client, false)
        .await
        .unwrap_or_else(|e| panic!("the first GET: {e}"));
    let got = pvget_value(&s.client, false).await;
    assert!(
        got.as_ref().is_err_and(|e| e.contains("binding gone")),
        "a refused warm GET should return the server's refusal: {got:?}"
    );
    assert_eq!(
        s.inits_after_warm.load(Ordering::SeqCst),
        0,
        "a refused warm GET must not run again cold"
    );
    assert_eq!(s.circuits.load(Ordering::SeqCst), 1);
}
