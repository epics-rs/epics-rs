//! A connect callback that does not return leaves another client answering.
//!
//! `ConnectBuilder::exec` ran `on_connect` and `on_disconnect` in a task on
//! the client's reactor: on tokio a runtime worker, whose block leaves the
//! runtime's I/O and time drivers unturned when no other worker is parked on
//! them; on the thread backend the callback pool's middle band, which every
//! client's circuits run on. pvxs runs them on the context's own worker
//! (`client.cpp:271-283`, `clientconn.cpp:409-410`).

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PV: &str = "CONN:PV";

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

/// Serves one circuit: CREATE_CHANNEL and GET.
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
                    p.put_u8(0x01); // changed bitset: one byte follows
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

/// One worker, so a callback that ran on it would leave none to drive the
/// sockets and timers the scripted servers and, on tokio, the clients use.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_blocked_connect_callback_leaves_another_client_answering() {
    let watched = PvaClient::builder()
        .server_addr(spawn_server().await)
        .timeout(FACT_BUDGET)
        .build();
    let other = PvaClient::builder()
        .server_addr(spawn_server().await)
        .timeout(FACT_BUDGET)
        .build();

    let (entered_tx, mut entered) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    // Dropping `release` lets the callback return.
    let (release, held) = std::sync::mpsc::channel::<()>();
    let held = std::sync::Mutex::new(held);
    let _connect = watched
        .connect(PV)
        .on_connect(move || {
            let _ = entered_tx.send(());
            let _ = held.lock().unwrap().recv();
        })
        .exec()
        .await
        .expect("connect must start");
    tokio::time::timeout(FACT_BUDGET, entered.recv())
        .await
        .expect("the channel never connected")
        .expect("the callback was dropped before the channel connected");

    // A blocked worker stops the runtime's timers too, so the GET's bound is
    // a thread of its own: past it the callback is let go, and the GET that
    // then finishes is late.
    let (answered, done) = std::sync::mpsc::channel::<()>();
    let bound = std::thread::spawn(move || {
        let late = done.recv_timeout(FACT_BUDGET).is_err();
        drop(release);
        late
    });
    let got = other.pvget(PV).await;
    let _ = answered.send(());
    assert!(
        !bound.join().expect("the bound thread"),
        "another client's GET stalled while a connect callback was blocked: the \
         callback shares a thread with that client's I/O"
    );
    got.expect("the other client's GET failed");
}
