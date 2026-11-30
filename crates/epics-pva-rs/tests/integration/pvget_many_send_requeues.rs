//! A `pvget_many` warm GET whose circuit dies before its batch is sent.
//!
//! pvxs puts a GET back on its channel's pending list when the circuit drops
//! (`clientget.cpp:392-396`) and sends it again once the channel is Active on
//! a new one; the caller sees the value, not the lost circuit.
//!
//! The first `pvget_many` call caches A's warm GET. In the second, A's warm
//! GET is queued for its circuit, then B's CREATE_CHANNEL makes the scripted
//! server close that circuit, so the batch goes to a dead circuit. Every later
//! circuit answers everything. B's own CREATE_CHANNEL dies with the circuit;
//! only A's GET is checked here.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - runs under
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

/// Serves one circuit; the first one ends at its second CREATE_CHANNEL.
/// SIDs are server-wide, so channels re-created on a new circuit get new ones.
async fn serve_conn(mut sock: tokio::net::TcpStream, first: bool, next_sid: Arc<AtomicU32>) {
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

    let mut creates = 0;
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
                creates += 1;
                if first && creates == 2 {
                    return;
                }
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(next_sid.fetch_add(1, Ordering::SeqCst), ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                } else {
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                }
                app_frame(Command::Get.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_whose_circuit_died_before_its_send_is_sent_again() {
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
            tokio::spawn(serve_conn(sock, first, next_sid.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();

    let cached = tokio::time::timeout(Duration::from_secs(10), client.pvget_many(&["A:PV"]))
        .await
        .expect("the first pvget_many timed out");
    assert!(cached[0].is_ok(), "the first pvget_many: {:?}", cached[0]);

    let got = tokio::time::timeout(
        Duration::from_secs(20),
        client.pvget_many(&["A:PV", "B:PV"]),
    )
    .await
    .expect("the second pvget_many timed out");
    assert!(
        got[0].is_ok(),
        "A's warm GET failed with its circuit instead of being sent again (pvxs \
         re-queues a GET, clientget.cpp:392-396): {:?}",
        got[0]
    );
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "A's value should have come over a second circuit"
    );
}
