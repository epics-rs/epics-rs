//! A monitor's pvRequest is encoded for the byte order of the circuit each
//! INIT goes out on. pvxs serializes it per INIT with the connection's current
//! `sendBE` (`clientmon.cpp:352-358`, `clientget.cpp:364-370`), so after a
//! reconnect to a server of the other order the request follows it. A typed
//! record option (`uint queueSize`) makes the two encodings differ.
//!
//! A scripted server announces Little on its first circuit, drops it after
//! the first INIT, and announces Big on the circuit the client reconnects on.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use epics_pva_rs::client_native::ops_v2::MonitorEventMask;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pv_request::PvRequestBuilder;
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const SID: u32 = 7;

fn frame(order: ByteOrder, cmd: u8, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, order, cmd, payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn get_u32(order: ByteOrder, b: &[u8]) -> u32 {
    let b = [b[0], b[1], b[2], b[3]];
    match order {
        ByteOrder::Big => u32::from_be_bytes(b),
        ByteOrder::Little => u32::from_le_bytes(b),
    }
}

/// Serves one circuit in `order` and reports each MONITOR INIT's pvRequest
/// bytes with the order of the frame that carried them.
async fn serve(
    mut sock: tokio::net::TcpStream,
    order: ByteOrder,
    inits: Arc<AtomicUsize>,
    tx: mpsc::UnboundedSender<(ByteOrder, Vec<u8>)>,
) {
    let mut hello = Vec::new();
    PvaHeader::control(true, order, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, order);
    p.put_u16(32_767, order);
    encode_size_into(1, order, &mut p);
    encode_string_into("anonymous", order, &mut p);
    hello.extend_from_slice(&frame(order, Command::ConnectionValidation.code(), p));
    if sock.write_all(&hello).await.is_err() {
        return;
    }

    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let Ok(n) = sock.read(&mut chunk).await else {
            return;
        };
        if n == 0 {
            return;
        }
        buf.extend_from_slice(&chunk[..n]);
        while buf.len() >= PvaHeader::SIZE {
            let hdr = PvaHeader::decode(&mut std::io::Cursor::new(&buf[..])).expect("header");
            if hdr.flags.is_control() {
                buf.drain(..PvaHeader::SIZE);
                continue;
            }
            let len = hdr.payload_length as usize;
            if buf.len() < PvaHeader::SIZE + len {
                break;
            }
            let rx = hdr.flags.byte_order();
            let payload = buf[PvaHeader::SIZE..PvaHeader::SIZE + len].to_vec();
            buf.drain(..PvaHeader::SIZE + len);

            let reply = if hdr.command == Command::ConnectionValidation.code() {
                frame(order, Command::ConnectionValidated.code(), vec![0xFF])
            } else if hdr.command == Command::CreateChannel.code() {
                let cid = get_u32(rx, &payload[2..6]);
                let mut p = Vec::new();
                p.put_u32(cid, order);
                p.put_u32(SID, order);
                Status::ok().write_into(order, &mut p);
                frame(order, Command::CreateChannel.code(), p)
            } else if hdr.command == Command::Monitor.code() && payload[8] & 0x08 != 0 {
                // sid(4) + ioid(4) + subcmd(1) + pvRequest.
                let _ = tx.send((rx, payload[9..].to_vec()));
                if inits.fetch_add(1, Ordering::SeqCst) == 0 {
                    // Drop the first circuit so the monitor reconnects.
                    return;
                }
                let mut p = Vec::new();
                p.put_u32(get_u32(rx, &payload[4..8]), order);
                p.put_u8(0x08);
                Status::ok().write_into(order, &mut p);
                let intro = FieldDesc::Structure {
                    struct_id: "epics:nt/NTScalar:1.0".into(),
                    fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
                };
                epics_pva_rs::pvdata::encode::encode_type_desc(&intro, order, &mut p);
                frame(order, Command::Monitor.code(), p)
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
async fn monitor_pv_request_follows_the_reconnected_servers_byte_order() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let inits = Arc::new(AtomicUsize::new(0));
    let (tx, mut rx) = mpsc::unbounded_channel();
    {
        let inits = inits.clone();
        tokio::spawn(async move {
            while let Ok((sock, _)) = listener.accept().await {
                let order = if inits.load(Ordering::SeqCst) == 0 {
                    ByteOrder::Little
                } else {
                    ByteOrder::Big
                };
                tokio::spawn(serve(sock, order, inits.clone(), tx.clone()));
            }
        });
    }

    let request = PvRequestBuilder::new()
        .field("value")
        .record("queueSize", 8u32)
        .build();
    assert_ne!(request.encode(false), request.encode(true));

    let client = PvaClient::builder().server_addr(addr).build();
    let monitor = {
        let request = request.clone();
        tokio::spawn(async move {
            let _ = client
                .pvmonitor_events(
                    "ORDER:PV",
                    Some(&request),
                    MonitorEventMask::default(),
                    |_| {},
                )
                .await;
        })
    };

    let mut next = async || {
        tokio::time::timeout(FACT_BUDGET, rx.recv())
            .await
            .unwrap_or_else(|_| panic!("no MONITOR INIT within {FACT_BUDGET:?}"))
            .expect("server gone")
    };
    let (first_order, first) = next().await;
    let (second_order, second) = next().await;
    monitor.abort();

    assert_eq!(first_order, ByteOrder::Little);
    assert_eq!(first, request.encode(false));
    assert_eq!(second_order, ByteOrder::Big);
    assert_eq!(
        second,
        request.encode(true),
        "the reconnected INIT replayed the first circuit's pvRequest bytes"
    );
}
