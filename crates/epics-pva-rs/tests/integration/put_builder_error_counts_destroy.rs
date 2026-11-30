//! A PUT whose builder fails is ended as a finished op: its DESTROY_REQUEST
//! is counted in its channel's tx.
//!
//! pvxs runs the put builder in `sendReply`: a throw sets the op's result
//! and moves it to `Done` (`clientget.cpp:295-301`), and the same
//! `sendReply` then sends CMD_DESTROY_REQUEST, counted in the channel's
//! `statTx` (`:339`). Only `_cancel` leaves a DESTROY out of the count
//! (`:201-203`). The one-call PUT is the client's one builder run on a
//! live op; a two-phase PUT is built in the caller's hands, as pvxs's
//! `autoExec(false)` caller builds before `reExecPut`.
//!
//! The scripted server accepts every PUT step and records what the client
//! sends, with each frame's length on the wire.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
const PV: &str = "B44:PV";
/// How long the server keeps recording after the client has its result.
const WINDOW: Duration = Duration::from_secs(2);

/// An op frame the client sent; `len` is its length on the wire, header
/// included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Put { ioid: u32, len: usize },
    Destroy { ioid: u32, len: usize },
}

fn intro() -> FieldDesc {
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

async fn spawn_server() -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, rx) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, tx.clone()));
        }
    });
    (addr, rx)
}

/// Handshake, CREATE_CHANNEL, and every PUT step answered with success.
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
                Some(app_frame(Command::ConnectionValidated.code(), vec![0xFF]))
            } else if cmd == Command::CreateChannel.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(SID, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::Put.code() {
                let (ioid, subcmd) = (u32_at(&payload, 4), payload[8]);
                let _ = seen.send(Seen::Put { ioid, len: 8 + len });
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                Status::ok().write_into(ORDER, &mut p);
                if subcmd & 0x08 != 0 {
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                } else if subcmd & 0x40 != 0 {
                    p.put_u8(0x01); // bitset: one byte follows
                    p.put_u8(0x02); // bit 1 = `value`
                    p.extend_from_slice(&1.0f64.to_le_bytes());
                }
                Some(app_frame(Command::Put.code(), p))
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
                    ioid: u32_at(&payload, 4),
                    len: 8 + len,
                });
                None
            } else {
                None
            };
            if let Some(out) = reply
                && sock.write_all(&out).await.is_err()
            {
                return;
            }
        }
    }
}

fn client(addr: std::net::SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build()
}

/// The bytes the client counted against [`PV`] since its last report.
fn chan_tx(client: &PvaClient) -> u64 {
    client
        .report_zeroed(true)
        .connections
        .iter()
        .flat_map(|c| c.channels.iter())
        .find(|c| c.name == PV)
        .unwrap_or_else(|| panic!("{PV} is on no connection"))
        .bytes_tx
}

/// Everything the server recorded up to the first DESTROY, or the end of
/// [`WINDOW`].
async fn drain(seen: &mut mpsc::UnboundedReceiver<Seen>) -> Vec<Seen> {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        if matches!(ev, Seen::Destroy { .. }) {
            break;
        }
    }
    frames
}

/// The failed build ended the op with a DESTROY, and `counted` is every
/// frame sent since the last report, the DESTROY included.
fn assert_destroy_counted(site: &str, counted: u64, frames: &[Seen]) {
    let Some(&Seen::Destroy { .. }) = frames.last() else {
        panic!("{site}: the failed build sent no DESTROY_REQUEST: {frames:?}");
    };
    let sent: usize = frames
        .iter()
        .map(|f| match f {
            Seen::Put { len, .. } | Seen::Destroy { len, .. } => *len,
        })
        .sum();
    assert_eq!(
        counted, sent as u64,
        "{site}: a failed build ends the op in Done, whose DESTROY pvxs counts in \
         the channel's tx (clientget.cpp:295-301, :339). Frames: {frames:?}"
    );
}

/// `pvput_build`: the one-call PUT whose builder fails after its readback.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_one_call_put_whose_builder_fails_counts_its_destroy() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    let call = |fail: bool| {
        let client = &client;
        async move {
            tokio::time::timeout(
                Duration::from_secs(10),
                client.pvput_build(PV, move |_| {
                    if fail {
                        Err("B44: builder refused".into())
                    } else {
                        Ok(())
                    }
                }),
            )
            .await
            .expect("pvput_build timed out")
        }
    };
    call(false).await.expect("the first pvput_build");
    drain(&mut seen).await;
    chan_tx(&client);

    let got = call(true).await;
    assert!(got.is_err(), "the failing builder's PUT succeeded");
    let counted = chan_tx(&client);
    let frames = drain(&mut seen).await;
    assert_destroy_counted("pvput_build", counted, &frames);
}
