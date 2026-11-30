//! Each warm GET of a `pvget_many` batch counts against its own channel's
//! tx.
//!
//! pvxs adds every GET exec's bytes to its channel's `statTx`
//! (`clientget.cpp:321`), however many ops share one write. `pvget_many`
//! sends one circuit's warm GETs in one frame, so each GET must still be
//! counted against its own channel: two channels on one server, each
//! counting exactly the exec bytes the server received on its SID.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::collections::HashMap;
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const PVS: [&str; 2] = ["B57:A", "B57:B"];
const T: Duration = Duration::from_secs(10);

/// A frame the client sent; `len` is its length on the wire, header
/// included.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Seen {
    Create { name: String, sid: u32 },
    Get { sid: u32, len: usize },
}

fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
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

async fn serve_conn(mut sock: tokio::net::TcpStream, seen: mpsc::UnboundedSender<Seen>) {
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

    let mut next_sid = 42;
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
                // count u16, cid u32, then the name: a one-byte size and
                // its bytes, as these names are short.
                let name_len = payload[6] as usize;
                let name = String::from_utf8_lossy(&payload[7..7 + name_len]).into_owned();
                let sid = next_sid;
                next_sid += 1;
                let _ = seen.send(Seen::Create { name, sid });
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                app_frame(Command::CreateChannel.code(), p)
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let _ = seen.send(Seen::Get { sid, len: 8 + len });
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

/// Every channel's tx since the last report, by name.
fn chan_tx(client: &PvaClient) -> HashMap<String, u64> {
    client
        .report_zeroed(true)
        .connections
        .iter()
        .flat_map(|c| c.channels.iter())
        .map(|c| (c.name.clone(), c.bytes_tx))
        .collect()
}

async fn pvget_many(client: &PvaClient) {
    let got = tokio::time::timeout(T, client.pvget_many(&PVS))
        .await
        .expect("pvget_many timed out");
    for (pv, r) in PVS.iter().zip(got) {
        r.unwrap_or_else(|e| panic!("{pv}: {e:?}"));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn each_warm_get_of_a_pvget_many_counts_against_its_own_channel() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, mut seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, tx.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();

    // The cold run caches each channel's GET op for the warm path.
    pvget_many(&client).await;
    chan_tx(&client);
    let sids: HashMap<u32, String> = std::iter::from_fn(|| seen.try_recv().ok())
        .filter_map(|f| match f {
            Seen::Create { name, sid } => Some((sid, name)),
            Seen::Get { .. } => None,
        })
        .collect();
    assert_eq!(sids.len(), PVS.len(), "channels created: {sids:?}");

    pvget_many(&client).await;
    let counted = chan_tx(&client);
    // The server recorded each GET before answering it.
    let mut sent: HashMap<String, u64> = HashMap::new();
    let frames: Vec<Seen> = std::iter::from_fn(|| seen.try_recv().ok()).collect();
    for f in &frames {
        if let Seen::Get { sid, len } = f {
            *sent.entry(sids[sid].clone()).or_default() += *len as u64;
        }
    }
    for pv in PVS {
        assert!(
            sent.get(pv).is_some_and(|&n| n > 0),
            "{pv}: the warm run sent no GET: {frames:?}"
        );
        assert_eq!(
            counted.get(pv),
            sent.get(pv),
            "{pv}: pvxs counts a GET exec against its channel (clientget.cpp:321); \
             the channel's tx should be the bytes the server got on its SID. \
             Frames: {frames:?}"
        );
    }
}
