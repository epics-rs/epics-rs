//! An op whose reply faults the circuit runs again on a new circuit.
//!
//! pvxs answers a reply it cannot accept for the op's state, or cannot
//! decode, with `M.fault()` and `bev.reset()` (`clientget.cpp:487-503`).
//! `Connection::cleanup` then disconnects every channel on the circuit
//! (`clientconn.cpp:176-205`), and `GPROp::disconnected` puts the op back on
//! its channel's pending list (`clientget.cpp:380-404`), so the caller sees
//! the value from the next circuit, not the fault. A PUT or RPC whose exec
//! was sent is not run again: the server may have executed it.
//!
//! The scripted server corrupts one reply on its first circuit and answers
//! everything on later ones.

// RTEMS-EXEC-MODEL-ALLOW(9): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::{PvaError, PvaResult};
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;

/// The one reply the first circuit gets wrong.
#[derive(Clone, Copy)]
enum Fault {
    /// The GET exec is answered with an INIT reply.
    GetExecWrongKind,
    /// The GET exec reply's bitset marks `value` but no value follows.
    GetExecUndecodable,
    /// The PUT INIT is answered with an exec's status-only reply.
    PutInitWrongKind,
    /// The PUT's present-value read is answered with an INIT reply.
    PutReadbackWrongKind,
    /// The PUT exec is answered with an INIT reply.
    PutExecWrongKind,
    /// The RPC exec is answered with an INIT reply.
    RpcExecWrongKind,
    /// The PUT exec reply ends in its status.
    PutExecCutStatus,
    /// The RPC exec reply ends in its value's type.
    RpcExecCutType,
    /// The RPC exec reply ends in its value.
    RpcExecCutValue,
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

/// `ioid | subcmd | ok status`, then the type for an INIT reply.
fn reply_head(ioid: u32, subcmd: u8) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    Status::ok().write_into(ORDER, &mut p);
    if subcmd & 0x08 != 0 {
        epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
    }
    p
}

/// Serves one circuit. SIDs are server-wide, so a channel re-created on a
/// new circuit gets a new one.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    fault: Option<Fault>,
    next_sid: Arc<AtomicU32>,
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
                let p = if subcmd & 0x08 != 0 {
                    reply_head(ioid, subcmd)
                } else {
                    match fault {
                        Some(Fault::GetExecWrongKind) => reply_head(ioid, 0x08),
                        Some(Fault::GetExecUndecodable) => {
                            let mut p = reply_head(ioid, subcmd);
                            p.put_u8(0x01); // bitset: one byte follows
                            p.put_u8(0x02); // bit 1 = `value`, never sent
                            p
                        }
                        _ => {
                            let mut p = reply_head(ioid, subcmd);
                            p.put_u8(0x01);
                            p.put_u8(0x02);
                            p.extend_from_slice(&1.0f64.to_le_bytes());
                            p
                        }
                    }
                };
                app_frame(Command::Get.code(), p)
            } else if cmd == Command::Put.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let p = match fault {
                    Some(Fault::PutInitWrongKind) if subcmd & 0x08 != 0 => reply_head(ioid, 0x00),
                    Some(Fault::PutReadbackWrongKind) if subcmd & 0x40 != 0 => {
                        reply_head(ioid, 0x08)
                    }
                    Some(Fault::PutExecWrongKind) if subcmd & 0x48 == 0 => reply_head(ioid, 0x08),
                    Some(Fault::PutExecCutStatus) if subcmd & 0x48 == 0 => {
                        let mut p = Vec::new();
                        p.put_u32(ioid, ORDER);
                        p.put_u8(subcmd);
                        p.put_u8(0x01); // a warning without its two strings
                        p
                    }
                    _ if subcmd & 0x40 != 0 => {
                        // The present value a PUT may read before its exec.
                        let mut p = reply_head(ioid, subcmd);
                        p.put_u8(0x01);
                        p.put_u8(0x02);
                        p.extend_from_slice(&0.0f64.to_le_bytes());
                        p
                    }
                    _ => reply_head(ioid, subcmd),
                };
                app_frame(Command::Put.code(), p)
            } else if cmd == Command::Rpc.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                // An RPC INIT reply carries no type (pvxs clientget.cpp:410).
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                if subcmd & 0x08 == 0 && matches!(fault, Some(Fault::RpcExecWrongKind)) {
                    p.put_u8(0x08);
                    Status::ok().write_into(ORDER, &mut p);
                } else {
                    p.put_u8(subcmd);
                    Status::ok().write_into(ORDER, &mut p);
                    if subcmd & 0x08 == 0 {
                        match fault {
                            Some(Fault::RpcExecCutType) => p.put_u8(0x80), // a structure
                            Some(Fault::RpcExecCutValue) => {
                                p.put_u8(0x43); // a double
                                p.put_u8(0x01);
                            }
                            _ => p.put_u8(0xFF), // the NULL type: an empty reply
                        }
                    }
                }
                app_frame(Command::Rpc.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

/// A client of a server whose first circuit gets `fault` wrong, and the
/// count of circuits it accepted.
async fn faulting_server(fault: Fault) -> (PvaClient, Arc<AtomicUsize>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let circuits = Arc::new(AtomicUsize::new(0));
    let accepted = circuits.clone();
    let next_sid = Arc::new(AtomicU32::new(42));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            let first = accepted.fetch_add(1, Ordering::SeqCst) == 0;
            tokio::spawn(serve_conn(sock, first.then_some(fault), next_sid.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, circuits)
}

async fn get_runs_again(fault: Fault, what: &str) {
    let (client, circuits) = faulting_server(fault).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvget("F:PV"))
        .await
        .unwrap_or_else(|_| panic!("{what}: the GET timed out"));
    assert!(
        got.is_ok(),
        "{what}: the GET failed with the fault instead of running again on a new \
         circuit (pvxs clientget.cpp:487-503 -> :392-396): {got:?}"
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "{what}: the value should come over a second circuit"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_whose_exec_reply_is_of_the_wrong_kind_runs_again() {
    get_runs_again(Fault::GetExecWrongKind, "wrong kind").await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_whose_exec_reply_does_not_decode_runs_again() {
    get_runs_again(Fault::GetExecUndecodable, "undecodable").await;
}

/// `read_first` PUTs with `pvput_build`, which reads the present value
/// before its exec; `pvput` of a scalar does not.
async fn put_runs_again(fault: Fault, what: &str, read_first: bool) {
    let (client, circuits) = faulting_server(fault).await;
    let put = async {
        if read_first {
            client.pvput_build("F:PV", |_| Ok(())).await
        } else {
            client.pvput("F:PV", "1.0").await
        }
    };
    let got = tokio::time::timeout(FACT_BUDGET, put)
        .await
        .unwrap_or_else(|_| panic!("{what}: the PUT timed out"));
    assert!(
        got.is_ok(),
        "{what}: the PUT failed with the fault instead of running again on a new \
         circuit (pvxs re-queues an autoExec PUT, clientget.cpp:380-404): {got:?}"
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "{what}: the PUT should end over a second circuit"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_whose_init_reply_is_of_the_wrong_kind_runs_again() {
    put_runs_again(Fault::PutInitWrongKind, "INIT", false).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_whose_readback_reply_is_of_the_wrong_kind_runs_again() {
    put_runs_again(Fault::PutReadbackWrongKind, "readback", true).await;
}

fn assert_sent_once<T: std::fmt::Debug>(got: PvaResult<T>, circuits: &AtomicUsize) {
    assert!(matches!(got, Err(PvaError::Disconnected)), "{got:?}");
    assert_eq!(circuits.load(Ordering::SeqCst), 1);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_whose_exec_reply_is_of_the_wrong_kind_is_sent_once() {
    let (client, circuits) = faulting_server(Fault::PutExecWrongKind).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvput("F:PV", "1.0"))
        .await
        .expect("the PUT timed out");
    assert_sent_once(got, &circuits);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_whose_exec_reply_is_of_the_wrong_kind_is_sent_once() {
    rpc_is_sent_once(Fault::RpcExecWrongKind).await;
}

async fn rpc_is_sent_once(fault: Fault) {
    let (client, circuits) = faulting_server(fault).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvrpc_null("F:PV"))
        .await
        .expect("the RPC timed out");
    assert_sent_once(got, &circuits);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_whose_exec_reply_ends_in_its_type_is_sent_once() {
    rpc_is_sent_once(Fault::RpcExecCutType).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_rpc_whose_exec_reply_ends_in_its_value_is_sent_once() {
    rpc_is_sent_once(Fault::RpcExecCutValue).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_whose_exec_reply_ends_in_its_status_is_sent_once() {
    let (client, circuits) = faulting_server(Fault::PutExecCutStatus).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvput("F:PV", "1.0"))
        .await
        .expect("the PUT timed out");
    assert_sent_once(got, &circuits);
}
