//! A monitor whose DATA frame does not decode resubscribes on a new circuit.
//!
//! pvxs drops the circuit on an invalid MONITOR frame (`clientmon.cpp:601-605`);
//! `Connection::cleanup` then calls `SubscriptionImpl::disconnected`, which
//! queues a `Disconnect` event and puts the subscription back on its
//! channel's pending list (`clientmon.cpp:379-416`), so updates resume from
//! the next circuit.
//!
//! The first circuit answers START with a truncated DATA frame; every later
//! circuit answers it with a value.

// RTEMS-EXEC-MODEL-ALLOW(2): checked - runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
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

/// Serves one circuit; `bad` answers START with a truncated DATA frame.
async fn serve_conn(mut sock: tokio::net::TcpStream, bad: bool, next_sid: Arc<AtomicU32>) {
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
                    p.put_u8(0x01); // changed bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    if !bad {
                        p.extend_from_slice(&1.0f64.to_le_bytes());
                        p.put_u8(0x00); // empty overrun bitset
                    }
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

/// Returns the server's address and its count of accepted circuits.
async fn spawn_server() -> (std::net::SocketAddr, Arc<AtomicUsize>) {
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
    (addr, circuits)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_whose_data_frame_does_not_decode_resubscribes() {
    let (addr, circuits) = spawn_server().await;
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let monitor =
        client.pvmonitor_events("F:PV", None, MonitorEventMask::default(), move |event| {
            let MonitorEvent::Data { value: v, .. } = &event else {
                return;
            };
            let _ = tx.send(format!("{v:?}"));
        });
    tokio::select! {
        end = monitor => panic!(
            "the subscription ended at the fault instead of resubscribing on a new \
             circuit (pvxs clientmon.cpp:601-605 -> :379-416): {end:?}"
        ),
        got = rx.recv() => assert!(got.is_some(), "the update channel closed"),
        _ = tokio::time::sleep(FACT_BUDGET) => panic!("no update in {FACT_BUDGET:?}"),
    }
    assert_eq!(
        circuits.load(Ordering::SeqCst),
        2,
        "the update should come over a second circuit"
    );
}

/// The subscriber learns of the reset as pvxs reports it: a `Disconnect`
/// between the two circuits' connects, then the update.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_whose_data_frame_does_not_decode_reports_the_disconnect() {
    use epics_pva_rs::client_native::ops_v2::MonitorConnEvent;

    let (addr, _circuits) = spawn_server().await;
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build();

    let (tx, mut rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let conn_tx = tx.clone();
    let _handle = client
        .pvmonitor_handle(
            "F:PV",
            move |_, _| {
                let _ = tx.send(None);
            },
            move |ev| {
                let _ = conn_tx.send(Some(ev));
            },
        )
        .await
        .expect("monitor must start");

    let mut seen = Vec::new();
    let wait = async {
        while let Some(ev) = rx.recv().await {
            match ev {
                Some(ev) => seen.push(ev),
                None => return,
            }
        }
    };
    tokio::time::timeout(FACT_BUDGET, wait)
        .await
        .unwrap_or_else(|_| panic!("no update in {FACT_BUDGET:?}"));
    let kinds: Vec<&str> = seen
        .iter()
        .map(|ev| match ev {
            MonitorConnEvent::Connected { .. } => "connected",
            MonitorConnEvent::Initialized { .. } => "initialized",
            MonitorConnEvent::Disconnected => "disconnected",
            _ => "other",
        })
        .collect();
    assert_eq!(
        kinds,
        [
            "connected",
            "initialized",
            "disconnected",
            "connected",
            "initialized"
        ],
        "the fault should reach the subscriber as a Disconnect before the update \
         (pvxs clientmon.cpp:379-416)"
    );
}
