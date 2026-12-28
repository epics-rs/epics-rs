//! When a GET_FIELD op names its ioid in a DESTROY_REQUEST.
//!
//! pvxs holds an info op `Waiting` from the GET_FIELD send on
//! (`clientintrospect.cpp:95-99`); `_cancel` destroys it from there
//! (`:61-62`), whether its caller dropped it or dropped it once its wait
//! timed out (`:223`), and the reply ends it with no DESTROY (`:149-150`).
//!
//! The scripted server serves one PV, answers each GET_FIELD as its test's
//! [`Reply`] rule says, and records what the client sends.

// RTEMS-EXEC-MODEL-ALLOW(3): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};
use fact_budget::FACT_BUDGET;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    GetField { ioid: u32 },
    Destroy { sid: u32, ioid: u32 },
}

/// How the server answers the GET_FIELD it sees `n`-th (1-based).
type Answer = fn(n: usize) -> Reply;

#[derive(Debug, Clone, Copy)]
enum Reply {
    /// The PV's type.
    Desc,
    /// No reply.
    Ignore,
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

async fn spawn_server(answer: Answer) -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, rx) = mpsc::unbounded_channel();
    let n = Arc::new(AtomicUsize::new(0));
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, answer, n.clone(), tx.clone()));
        }
    });
    (addr, rx)
}

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    answer: Answer,
    n: Arc<AtomicUsize>,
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
                Some(app_frame(Command::ConnectionValidated.code(), vec![0xFF]))
            } else if cmd == Command::CreateChannel.code() {
                let mut p = Vec::new();
                p.put_u32(u32_at(&payload, 2), ORDER);
                p.put_u32(SID, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::GetField.code() {
                let ioid = u32_at(&payload, 4);
                let _ = seen.send(Seen::GetField { ioid });
                match answer(n.fetch_add(1, Ordering::SeqCst) + 1) {
                    Reply::Desc => {
                        let mut p = Vec::new();
                        p.put_u32(ioid, ORDER);
                        Status::ok().write_into(ORDER, &mut p);
                        let desc = FieldDesc::Structure {
                            struct_id: "epics:nt/NTScalar:1.0".into(),
                            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))]
                                .into(),
                        };
                        epics_pva_rs::pvdata::encode::encode_type_desc(&desc, ORDER, &mut p);
                        Some(app_frame(Command::GetField.code(), p))
                    }
                    Reply::Ignore => None,
                }
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
                    sid: u32_at(&payload, 0),
                    ioid: u32_at(&payload, 4),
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
        .timeout(FACT_BUDGET)
        .build()
}

/// The next frame the server records.
async fn next_frame(seen: &mut mpsc::UnboundedReceiver<Seen>) -> Option<Seen> {
    tokio::time::timeout(FACT_BUDGET, seen.recv())
        .await
        .ok()
        .flatten()
}

/// A GET_FIELD dropped by its caller while the server holds it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cancelled_get_field_destroys_its_op() {
    let (addr, mut seen) = spawn_server(|_| Reply::Ignore).await;
    let client = client(addr);
    let ioid = {
        let op = client.pvinfo("B21:PV");
        tokio::pin!(op);
        let wait = async {
            loop {
                tokio::select! {
                    got = &mut op => panic!("the unanswered GET_FIELD returned: {got:?}"),
                    ev = seen.recv() => match ev {
                        Some(Seen::GetField { ioid }) => break ioid,
                        Some(_) => {}
                        None => panic!("the scripted server stopped"),
                    },
                }
            }
        };
        tokio::time::timeout(FACT_BUDGET, wait)
            .await
            .expect("the client sent no GET_FIELD")
    };
    let next = next_frame(&mut seen).await;
    assert_eq!(
        next,
        Some(Seen::Destroy { sid: SID, ioid }),
        "the cancelled GET_FIELD {ioid:#x} sent no DESTROY_REQUEST (pvxs _cancel from \
         Waiting, clientintrospect.cpp:61-62)"
    );
}

/// A GET_FIELD the server never answers, ended by the client's op timeout.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_timed_out_get_field_destroys_its_op() {
    let (addr, mut seen) = spawn_server(|_| Reply::Ignore).await;
    let client = PvaClient::builder()
        .server_addr(addr)
        // not-a-wait: the op timeout under test, started once the channel is up.
        .timeout(Duration::from_secs(1))
        .build();
    let up = Arc::new(tokio::sync::Notify::new());
    let on_up = up.clone();
    let _connected = client
        .connect("B24:PV")
        .on_connect(move || on_up.notify_one())
        .exec()
        .await
        .expect("connect");
    tokio::time::timeout(FACT_BUDGET, up.notified())
        .await
        .expect("the channel never connected");
    let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("B24:PV"))
        .await
        .expect("pvinfo outlived its op timeout");
    assert!(got.is_err(), "the unanswered GET_FIELD returned: {got:?}");
    let first = next_frame(&mut seen).await;
    let Some(Seen::GetField { ioid }) = first else {
        panic!("the server saw no GET_FIELD: {first:?}");
    };
    let next = next_frame(&mut seen).await;
    assert_eq!(
        next,
        Some(Seen::Destroy { sid: SID, ioid }),
        "the timed-out GET_FIELD {ioid:#x} sent no DESTROY_REQUEST (pvxs _cancel from \
         Waiting, clientintrospect.cpp:61-62, :223)"
    );
}

/// A GET_FIELD the server answered: the reply ended the op.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_answered_get_field_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(|_| Reply::Desc).await;
    let client = client(addr);
    for _ in 0..2 {
        let got = tokio::time::timeout(FACT_BUDGET, client.pvinfo("B21:PV"))
            .await
            .expect("pvinfo timed out");
        assert!(got.is_ok(), "pvinfo: {got:?}");
    }
    let first = next_frame(&mut seen).await;
    assert!(
        matches!(first, Some(Seen::GetField { .. })),
        "the server saw no GET_FIELD: {first:?}"
    );
    // The circuit is FIFO, so a DESTROY the first op's end queued reaches
    // the server ahead of the second op's GET_FIELD.
    fact_budget::barrier::until_async(
        "an answered GET_FIELD sent DESTROY_REQUEST (pvxs ends it on the reply, \
         clientintrospect.cpp:149-150)",
        |f| matches!(f, Seen::Destroy { .. }),
        |f| matches!(f, Seen::GetField { .. }),
        async |remaining| {
            tokio::time::timeout(remaining, seen.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
}
