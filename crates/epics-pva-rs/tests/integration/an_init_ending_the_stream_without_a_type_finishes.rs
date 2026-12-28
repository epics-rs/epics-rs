//! A MONITOR INIT reply that ends the stream with a success Status and a
//! NULL type finishes the subscription: pvxs hands `onInit` the empty
//! prototype (`clientmon.cpp:627-650`) and queues no error for it
//! (`:677-681`).

// RTEMS-EXEC-MODEL-ALLOW(1): checked - runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorConnEvent, MonitorTermination};
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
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

/// Serves one circuit, answering a MONITOR INIT with INIT and FINISH, a
/// success Status and the NULL type.
async fn serve_conn(mut sock: tokio::net::TcpStream) {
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
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Monitor.code() && payload[8] & 0x08 != 0 {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 4), ORDER);
                p.put_u8(0x18);
                Status::ok().write_into(ORDER, &mut p);
                p.put_u8(epics_pva_rs::pvdata::encode::TAG_NULL);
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

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_init_ending_the_stream_without_a_type_finishes() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let handle = client
        .pvmonitor_handle(
            "NULL:PV",
            |_, _| {},
            move |event| {
                let _ = tx.send(event);
            },
        )
        .await
        .expect("monitor must start");
    let end = tokio::time::timeout(FACT_BUDGET, handle.wait_terminal())
        .await
        .expect("the monitor ends");

    assert!(matches!(end, MonitorTermination::Ended), "{end:?}");
    let mut kinds = Vec::new();
    while let Ok(event) = rx.try_recv() {
        kinds.push(match event {
            MonitorConnEvent::Connected { .. } => "connected",
            MonitorConnEvent::Initialized { .. } => "initialized",
            MonitorConnEvent::Disconnected => "disconnected",
            MonitorConnEvent::Finished => "finished",
            _ => "other",
        });
    }
    assert_eq!(kinds, ["connected", "finished"]);
}
