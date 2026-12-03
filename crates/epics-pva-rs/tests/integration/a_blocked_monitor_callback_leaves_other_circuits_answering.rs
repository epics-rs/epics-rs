//! A monitor callback that does not return leaves another circuit answering.
//!
//! On the thread backend a circuit's reader, writer and heartbeat ran on the
//! callback pool's middle band, and so did the drain that calls the user's
//! monitor callback; one callback that blocked stalled every circuit. The
//! scripted servers run on the test's tokio runtime, so only the client's
//! own threads are under test.

// RTEMS-EXEC-MODEL-ALLOW(1): the file is gated to the exec backend, the one
// whose client band this asserts; it runs under EPICS_RS_BUILD_EXEC_BACKEND=thread.
#![cfg(test)]
#![cfg(exec_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "CB:PV";
const T: Duration = Duration::from_secs(5);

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

fn put_value(p: &mut Vec<u8>) {
    p.put_u8(0x01); // changed bitset: one byte follows
    p.put_u8(0x02); // bit 1 = `value`
    p.extend_from_slice(&1.0f64.to_le_bytes());
}

/// Serves one circuit: CREATE_CHANNEL, GET, and a MONITOR whose START is
/// answered with one update.
async fn serve_conn(mut sock: tokio::net::TcpStream, next_sid: Arc<AtomicU32>) {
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
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                } else {
                    put_value(&mut p);
                }
                app_frame(Command::Get.code(), p)
            } else if cmd == Command::Monitor.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                if subcmd & 0x08 != 0 {
                    p.put_u8(0x08);
                    Status::ok().write_into(ORDER, &mut p);
                    epics_pva_rs::pvdata::encode::encode_type_desc(&pv_type(), ORDER, &mut p);
                } else if subcmd & 0x44 == 0x44 {
                    p.put_u8(0x00); // DATA
                    put_value(&mut p);
                    p.put_u8(0x00); // empty overrun bitset
                } else {
                    continue;
                }
                app_frame(Command::Monitor.code(), p)
            } else {
                continue;
            };
            if sock.write_all(&reply).await.is_err() {
                return;
            }
        }
    }
}

async fn spawn_server() -> std::net::SocketAddr {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let next_sid = Arc::new(AtomicU32::new(42));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, next_sid.clone()));
        }
    });
    addr
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_blocked_monitor_callback_leaves_another_circuit_answering() {
    let monitored = PvaClient::builder()
        .server_addr(spawn_server().await)
        .timeout(T)
        .build();
    let other = PvaClient::builder()
        .server_addr(spawn_server().await)
        .timeout(T)
        .build();

    let (entered_tx, mut entered) = tokio::sync::mpsc::unbounded_channel();
    // Dropping `release`, here or by the unwind of a failed assert, lets the
    // callback return.
    let (release, held) = std::sync::mpsc::channel::<()>();
    let _monitor = monitored
        .pvmonitor_handle(
            PV,
            move |_, _| {
                let _ = entered_tx.send(());
                let _ = held.recv();
            },
            |_| {},
        )
        .await
        .expect("monitor must start");
    tokio::time::timeout(T, entered.recv())
        .await
        .expect("no monitor update reached the callback")
        .expect("the callback was dropped before its first update");

    let got = tokio::time::timeout(T, other.pvget(PV)).await;
    drop(release);
    got.expect(
        "a GET on another circuit stalled while a monitor callback was blocked: \
         the callback shares a thread with the circuits' I/O",
    )
    .expect("the GET on the other circuit failed");
}
