//! A reply that does not decode resets its circuit and the op runs again on a
//! new one; a NULL type pvxs accepts fails only the op.
//!
//! pvxs drops the circuit on a bad GET_FIELD reply (`clientintrospect.cpp:129-134`)
//! or a bad CREATE_CHANNEL reply (`clientconn.cpp:334-338`); `Connection::cleanup`
//! then re-queues the waiting op (`InfoOp::disconnected`,
//! `clientintrospect.cpp:100-109`), so `pvxinfo` prints the type from the next
//! circuit, not the fault. A NULL type code after a success status decodes as an
//! empty `Value` with the buffer still good (`dataencode.cpp:80-81`, `:729-745`),
//! so the circuit stays up: GET_FIELD returns it (`clientintrospect.cpp:165-166`)
//! and a GET, PUT or MONITOR INIT keeps it as the prototype
//! (`clientget.cpp:410-413`, `:441-443`; `clientmon.cpp:485`, `:507`). A
//! `FieldDesc` has no empty form, so here the op fails alone, and an op the
//! server accepted is destroyed.

// RTEMS-EXEC-MODEL-ALLOW(8): checked - all eight run and pass under
// EPICS_RS_BUILD_EXEC_BACKEND=thread (8/8), as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use epics_pva_rs::client_native::ops_v2::MonitorEventMask;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;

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

/// What a circuit gets wrong.
#[derive(Clone, Copy, PartialEq)]
enum Fault {
    None,
    /// The GET_FIELD reply's type is truncated.
    GetFieldType,
    /// The CREATE_CHANNEL reply has no status.
    CreateStatus,
    /// The GET_FIELD reply's type is NULL (`0xFF`).
    NullType,
    /// Every GET, PUT and MONITOR INIT reply's type is NULL (`0xFF`).
    InitNullType,
    /// Every GET_FIELD is answered twice, back to back.
    DuplicateGetField,
}

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    fault: Fault,
    next_sid: Arc<AtomicU32>,
    destroyed: Arc<AtomicUsize>,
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
            let (control, cmd) = (buf[2] & 0x01 != 0, buf[3]);
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);
            if control {
                continue;
            }
            if cmd == Command::DestroyRequest.code() {
                destroyed.fetch_add(1, Ordering::SeqCst);
                continue;
            }

            let reply = if cmd == Command::ConnectionValidation.code() {
                app_frame(Command::ConnectionValidated.code(), vec![0xFF])
            } else if cmd == Command::CreateChannel.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(next_sid.fetch_add(1, Ordering::SeqCst), ORDER);
                if fault != Fault::CreateStatus {
                    Status::ok().write_into(ORDER, &mut p);
                }
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::GetField.code() {
                // sid(u32) + ioid(u32) + subfield — reply ioid + status + type.
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 4), ORDER);
                Status::ok().write_into(ORDER, &mut p);
                match fault {
                    Fault::GetFieldType => p.put_u8(0x80), // id and fields never arrive
                    Fault::NullType => p.put_u8(0xFF),
                    _ => epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p),
                }
                let reply = app_frame(Command::GetField.code(), p);
                if fault == Fault::DuplicateGetField {
                    [reply.clone(), reply].concat()
                } else {
                    reply
                }
            } else if [Command::Get, Command::Put, Command::Monitor]
                .iter()
                .any(|c| c.code() == cmd)
                && payload[8] & 0x08 != 0
            {
                // sid + ioid + INIT subcmd + pvRequest — reply ioid + subcmd +
                // status + type.
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 4), ORDER);
                p.put_u8(0x08);
                Status::ok().write_into(ORDER, &mut p);
                match fault {
                    Fault::InitNullType => p.put_u8(0xFF),
                    _ => epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p),
                }
                app_frame(cmd, p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

/// A server whose first circuit has `first` and later ones `rest`; returns
/// the client, the accepted-circuit count and the DESTROY_REQUEST count.
async fn server(first: Fault, rest: Fault) -> (PvaClient, Arc<AtomicUsize>, Arc<AtomicUsize>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let circuits = Arc::new(AtomicUsize::new(0));
    let accepted = circuits.clone();
    let next_sid = Arc::new(AtomicU32::new(42));
    let destroyed = Arc::new(AtomicUsize::new(0));
    let counted = destroyed.clone();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            let fault = if accepted.fetch_add(1, Ordering::SeqCst) == 0 {
                first
            } else {
                rest
            };
            tokio::spawn(serve_conn(sock, fault, next_sid.clone(), counted.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();
    (client, circuits, destroyed)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_field_whose_reply_does_not_decode_runs_again() {
    let (client, circuits, _) = server(Fault::GetFieldType, Fault::None).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("F:PV"))
        .await
        .expect("the GET_FIELD timed out");
    assert!(
        got.is_ok(),
        "the GET_FIELD failed with the fault instead of running again on a new circuit \
         (pvxs clientintrospect.cpp:129-134 -> :100-109): {got:?}"
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "the type should come over a second circuit"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_create_channel_reply_that_does_not_decode_resets_the_circuit() {
    let (client, circuits, _) = server(Fault::CreateStatus, Fault::None).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("F:PV"))
        .await
        .expect("the GET_FIELD timed out");
    assert!(
        got.is_ok(),
        "the op ended at the bad CREATE_CHANNEL reply instead of running again on a new \
         circuit (pvxs clientconn.cpp:334-338): {got:?}"
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "the channel should be created over a second circuit"
    );
}

/// A second reply to one GET_FIELD is dropped and the circuit stays up, as
/// pvxs drops a stale GET_FIELD (`clientintrospect.cpp:141-150`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_second_reply_to_one_get_field_leaves_the_circuit_up() {
    let (client, circuits, _) = server(Fault::DuplicateGetField, Fault::None).await;
    for _ in 0..2 {
        let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("F:PV"))
            .await
            .expect("the GET_FIELD timed out");
        assert!(got.is_ok(), "{got:?}");
    }
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        1,
        "a second GET_FIELD reply reset the circuit"
    );
}

/// `op` failed alone: a NULL type left its first circuit up, and the server
/// saw `destroys` DESTROY_REQUESTs (one for an op it accepted).
async fn assert_failed_alone(
    op: &str,
    got: Result<(), PvaError>,
    client: &PvaClient,
    circuits: &AtomicUsize,
    destroyed: &AtomicUsize,
    destroys: usize,
) {
    assert!(
        matches!(got, Err(PvaError::Protocol(_))),
        "a NULL type should fail the {op} alone: {got:?}"
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        1,
        "a NULL {op} type reset the circuit, which pvxs keeps (dataencode.cpp:80-81)"
    );
    assert!(
        client
            .report_zeroed(false)
            .connections
            .iter()
            .any(|c| c.alive),
        "the circuit closed on a {op} reply pvxs accepts"
    );
    let until = tokio::time::Instant::from_std(epics_libcom_rs::runtime::time::deadline_from_now(
        FACT_BUDGET,
    ));
    while destroyed.load(Ordering::SeqCst) < destroys && tokio::time::Instant::now() < until {
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(
        destroyed.load(Ordering::SeqCst),
        destroys,
        "the {op} the server accepted was not destroyed"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_field_with_a_null_type_fails_only_the_op() {
    let (client, circuits, destroyed) = server(Fault::NullType, Fault::NullType).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("F:PV"))
        .await
        .expect("the GET_FIELD timed out");
    assert_failed_alone(
        "GET_FIELD",
        got.map(drop),
        &client,
        &circuits,
        &destroyed,
        0,
    )
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_whose_init_type_is_null_fails_only_the_op() {
    let (client, circuits, destroyed) = server(Fault::InitNullType, Fault::InitNullType).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvget("N:PV"))
        .await
        .expect("the GET timed out");
    assert_failed_alone("GET", got.map(drop), &client, &circuits, &destroyed, 1).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_whose_init_type_is_null_fails_only_the_op() {
    let (client, circuits, destroyed) = server(Fault::InitNullType, Fault::InitNullType).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvput("N:PV", "1"))
        .await
        .expect("the PUT timed out");
    assert_failed_alone("PUT", got, &client, &circuits, &destroyed, 1).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_two_phase_put_whose_init_type_is_null_fails_only_the_op() {
    let (client, circuits, destroyed) = server(Fault::InitNullType, Fault::InitNullType).await;
    let got = tokio::time::timeout(FACT_BUDGET, client.pvput_begin("N:PV", None, false))
        .await
        .expect("the PUT INIT timed out");
    assert_failed_alone(
        "two-phase PUT",
        got.map(drop),
        &client,
        &circuits,
        &destroyed,
        1,
    )
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_whose_init_type_is_null_ends_alone() {
    let (client, circuits, destroyed) = server(Fault::InitNullType, Fault::InitNullType).await;
    let got = tokio::time::timeout(
        FACT_BUDGET,
        client.pvmonitor_events("N:PV", None, MonitorEventMask::default(), |_| {}),
    )
    .await
    .expect("the MONITOR neither ended nor delivered");
    assert_failed_alone("MONITOR", got, &client, &circuits, &destroyed, 1).await;
}
