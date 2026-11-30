//! A two-phase PUT handed to its caller ends with a DESTROY_REQUEST left
//! out of its channel's tx.
//!
//! The two-phase PUT is pvxs's `autoExec(false)` op: its exec reply, a
//! refusal included, returns it to `Idle` and sends nothing
//! (`clientget.cpp:518-527`, `:573-582`), and the DESTROY comes from the
//! caller's release, `_cancel`, which is not counted (`:201-203`). Before
//! the hand-off the op ends as pvxs ends a refused INIT or `GetOPut`: in
//! `Done`, whose DESTROY is counted (`:339`).
//!
//! The scripted server answers every PUT step, refusing the one step a test
//! names, and records what the client sends with each frame's length on
//! the wire.

// RTEMS-EXEC-MODEL-ALLOW(4): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::PutLeaf;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
const PV: &str = "B45:PV";
/// How long the server keeps recording after the client has its result.
const WINDOW: Duration = Duration::from_secs(2);
const T: Duration = Duration::from_secs(10);

/// The PUT step the server refuses.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Refuse {
    Nothing,
    Readback,
    Exec,
}

/// An op frame the client sent; `len` is its length on the wire, header
/// included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Put { len: usize },
    Destroy { len: usize },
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

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    refuse: Refuse,
    seen: mpsc::UnboundedSender<Seen>,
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
                let _ = seen.send(Seen::Put { len: 8 + len });
                let step = if subcmd & 0x08 != 0 {
                    None
                } else if subcmd & 0x40 != 0 {
                    Some(Refuse::Readback)
                } else {
                    Some(Refuse::Exec)
                };
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                if step == Some(refuse) {
                    Status::error("B45: refused").write_into(ORDER, &mut p);
                } else {
                    Status::ok().write_into(ORDER, &mut p);
                    if subcmd & 0x08 != 0 {
                        epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                    } else if subcmd & 0x40 != 0 {
                        p.put_u8(0x01); // bitset: one byte follows
                        p.put_u8(0x02); // bit 1 = `value`
                        p.extend_from_slice(&1.0f64.to_le_bytes());
                    }
                }
                Some(app_frame(Command::Put.code(), p))
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy { len: 8 + len });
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

/// A client whose [`PV`] channel is up and whose counts are zeroed, and
/// the server's record of what it sends next.
async fn setup(refuse: Refuse) -> (PvaClient, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, mut seen) = mpsc::unbounded_channel();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, refuse, tx.clone()));
        }
    });
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();
    let op = tokio::time::timeout(T, client.pvput_begin(PV, None, false))
        .await
        .expect("the first begin timed out")
        .expect("the first begin");
    drop(op);
    drain(&mut seen).await;
    chan_tx(&client);
    (client, seen)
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

/// The op ended with a DESTROY, and `counted` is every frame sent since
/// the last report, the DESTROY included only when `destroy_counted`.
fn assert_counted(site: &str, counted: u64, frames: &[Seen], destroy_counted: bool) {
    let Some(&Seen::Destroy { len: destroy }) = frames.last() else {
        panic!("{site}: the op ended with no DESTROY_REQUEST: {frames:?}");
    };
    let puts: usize = frames
        .iter()
        .map(|f| match f {
            Seen::Put { len } => *len,
            Seen::Destroy { .. } => 0,
        })
        .sum();
    let want = if destroy_counted {
        puts + destroy
    } else {
        puts
    };
    assert_eq!(
        counted,
        want as u64,
        "{site}: pvxs counts the DESTROY of an op ended in Done (clientget.cpp:339) \
         and leaves out the one its caller's release sends (_cancel, :201-203); \
         this one should be {}. Frames: {frames:?}",
        if destroy_counted {
            "counted"
        } else {
            "left out"
        }
    );
}

fn value(x: f64) -> [(String, PutLeaf); 1] {
    [(
        "value".into(),
        PutLeaf::Typed(PvField::Scalar(ScalarValue::Double(x))),
    )]
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_committed_two_phase_put_leaves_its_destroy_out() {
    let (client, mut seen) = setup(Refuse::Nothing).await;
    let op = client.pvput_begin(PV, None, false).await.expect("begin");
    tokio::time::timeout(T, op.commit_fields_typed(&value(2.0)))
        .await
        .expect("commit timed out")
        .expect("commit");
    let counted = chan_tx(&client);
    assert_counted("commit", counted, &drain(&mut seen).await, false);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_two_phase_put_whose_exec_is_refused_leaves_its_destroy_out() {
    let (client, mut seen) = setup(Refuse::Exec).await;
    let op = client.pvput_begin(PV, None, false).await.expect("begin");
    let got = tokio::time::timeout(T, op.commit_fields_typed(&value(2.0)))
        .await
        .expect("commit timed out");
    assert!(got.is_err(), "the refused commit succeeded");
    let counted = chan_tx(&client);
    assert_counted("refused exec", counted, &drain(&mut seen).await, false);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_two_phase_put_whose_build_fails_leaves_its_destroy_out() {
    let (client, mut seen) = setup(Refuse::Nothing).await;
    let op = client.pvput_begin(PV, None, false).await.expect("begin");
    let bad = [("no_such_field".to_string(), PutLeaf::Str("1".into()))];
    let got = tokio::time::timeout(T, op.send_fields_typed(&bad))
        .await
        .expect("send timed out");
    assert!(got.is_err(), "a delta naming no field was sent");
    let counted = chan_tx(&client);
    assert_counted("failed build", counted, &drain(&mut seen).await, false);
}

/// Before the hand-off: a refused readback ends the begin in `Done`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_two_phase_put_whose_readback_is_refused_counts_its_destroy() {
    let (client, mut seen) = setup(Refuse::Readback).await;
    let got = tokio::time::timeout(T, client.pvput_begin(PV, None, true))
        .await
        .expect("begin timed out");
    assert!(got.is_err(), "the refused readback gave a PutOp");
    let counted = chan_tx(&client);
    assert_counted("refused readback", counted, &drain(&mut seen).await, true);
}
