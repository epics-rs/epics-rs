//! A GET_FIELD whose circuit dies before its request is sent.
//!
//! pvxs puts an info op back on its channel's pending list when the circuit
//! drops (`clientintrospect.cpp:102-110`) and sends it again once the channel
//! is Active on a new one; the caller sees the type, not the lost circuit.
//!
//! The scripted server answers the first circuit's CREATE_CHANNEL and closes
//! that circuit in the same write, so the client learns of the close before
//! the op that waited on the channel gets to send; every later circuit
//! answers GET_FIELD with the PV's type.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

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

/// Serves one circuit; the first one ends at its CREATE_CHANNEL reply.
async fn serve_conn(mut sock: tokio::net::TcpStream, first: bool) {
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
                p.put_u32(42, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                let out = app_frame(Command::CreateChannel.code(), p);
                if first {
                    let _ = sock.write_all(&out).await;
                    return;
                }
                out
            } else if cmd == Command::GetField.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 4), ORDER);
                Status::ok().write_into(ORDER, &mut p);
                epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                app_frame(Command::GetField.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

#[tokio::test(flavor = "current_thread")]
async fn a_get_field_on_a_circuit_closed_before_its_send_is_sent_again() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let circuits = Arc::new(AtomicUsize::new(0));
    let accepted = circuits.clone();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            let first = accepted.fetch_add(1, Ordering::SeqCst) == 0;
            tokio::spawn(serve_conn(sock, first));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();
    let got = tokio::time::timeout(Duration::from_secs(10), client.pvinfo("B20:PV"))
        .await
        .expect("pvinfo outlived its op timeout");
    assert_eq!(
        got.expect(
            "the GET_FIELD failed with its first circuit instead of being sent again \
                     (pvxs re-queues it, clientintrospect.cpp:102-110)"
        ),
        pv_type()
    );
    assert_eq!(circuits.load(Ordering::SeqCst), 2, "circuits opened");
}
