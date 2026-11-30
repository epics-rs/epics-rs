//! A PUT whose INIT reply carries an error Status must send DESTROY_REQUEST
//! for its ioid.
//!
//! pvxs treats a failed INIT as the end of the op and destroys it:
//!
//! ```text
//! if(!sts.isSuccess()) {
//!     gpr->result = Result(std::make_exception_ptr(RemoteError(sts.msg)));
//!     if(gpr->state==GPROp::Exec && !gpr->autoExec) { … Idle … return; }
//!     else { gpr->state = GPROp::Done; // treat as unrecoverable, destroy OP }
//! ```
//! (`clientget.cpp:520-529`), then `gpr->sendReply()` (`:592`), which for
//! `Done` builds a `sid + ioid` body (`:331-333`) and sends it as
//! `CMD_DESTROY_REQUEST` (`:339`) before forgetting the ioid (`:345-349`).
//! The `Exec && !autoExec` exception does not apply: the op is still
//! `Creating` when the INIT reply lands.
//!
//! One test per client PUT entry point, each reaching a different INIT
//! step. The scripted server refuses every PUT INIT and records the frames
//! the client sends afterwards.
//!
//! Lives in `tests/integration/` as `put_init_error_sends_destroy.rs`, with
//! `mod put_init_error_sends_destroy;` in `main.rs`.

// RTEMS-EXEC-MODEL-ALLOW(8): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread; they fail there, as on tokio, until the
// client sends the DESTROY.
#![cfg(test)]
#![cfg(feature = "client")]

use std::future::Future;
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::{PvaError, PvaResult};
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
const REFUSAL: &str = "B33: PUT INIT refused";
/// How long the server waits for a DESTROY after the client has the error.
const DESTROY_WINDOW: Duration = Duration::from_secs(2);

/// What the client sent after the handshake, in arrival order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    PutInit { sid: u32, ioid: u32 },
    PutOther { sid: u32, ioid: u32, subcmd: u8 },
    Destroy { sid: u32, ioid: u32 },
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

async fn spawn_refusing_server() -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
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

/// Handshake, CREATE_CHANNEL, and an error Status on every PUT INIT.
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
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::PutInit { sid, ioid });
                    let mut p = Vec::new();
                    p.put_u32(ioid, ORDER);
                    p.put_u8(0x08);
                    Status::error(REFUSAL).write_into(ORDER, &mut p);
                    Some(app_frame(Command::Put.code(), p))
                } else {
                    let _ = seen.send(Seen::PutOther { sid, ioid, subcmd });
                    None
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

fn nt_double(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    PvField::Structure(s)
}

fn field_value() -> PvRequestExpr {
    PvRequestExpr::parse("field(value)").expect("pvRequest")
}

/// Runs `put` against the refusing server and checks the two halves of
/// `clientget.cpp:520-529`: the caller gets the `RemoteError`, and the
/// refused ioid is destroyed on the wire.
async fn init_error_sends_destroy<F, Fut, T>(entry: &str, put: F)
where
    F: FnOnce(PvaClient) -> Fut,
    Fut: Future<Output = PvaResult<T>>,
    T: std::fmt::Debug,
{
    let (addr, mut seen) = spawn_refusing_server().await;
    // Kept alive past the op, so no connection teardown stands in for the
    // DESTROY this test waits for.
    let client = PvaClient::builder()
        .server_addr(addr)
        .timeout(Duration::from_secs(5))
        .build();

    let got = tokio::time::timeout(Duration::from_secs(10), put(client.clone()))
        .await
        .unwrap_or_else(|_| panic!("{entry}: the PUT timed out"));
    match got {
        Err(PvaError::RemoteError(s)) => {
            assert_eq!(s.message(), Some(REFUSAL), "{entry}: wrong refusal");
        }
        other => panic!("{entry}: expected RemoteError({REFUSAL:?}), got {other:?}"),
    }

    let init = match seen.recv().await {
        Some(Seen::PutInit { sid, ioid }) => (sid, ioid),
        other => panic!("{entry}: expected the PUT INIT first, got {other:?}"),
    };

    let mut after = Vec::new();
    let deadline = tokio::time::Instant::now() + DESTROY_WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        after.push(ev);
        if ev
            == (Seen::Destroy {
                sid: init.0,
                ioid: init.1,
            })
        {
            break;
        }
    }
    assert!(
        after.contains(&Seen::Destroy {
            sid: init.0,
            ioid: init.1
        }),
        "{entry}: no DESTROY_REQUEST(sid={}, ioid={:#x}) within {DESTROY_WINDOW:?} of \
         the INIT error; pvxs sends one (clientget.cpp:529 -> :592 -> :339). \
         Frames seen after the INIT: {after:?}",
        init.0,
        init.1,
    );
    assert!(
        !after.iter().any(|e| matches!(e, Seen::PutOther { .. })),
        "{entry}: the client went on with a refused PUT: {after:?}"
    );
    drop(client);
}

/// `op_put_inner_build`: also the step under `pvput_to`, `pvput_tokens`,
/// `pvput_args`, `pvput_build` and the `*_with_request` string puts.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_init_error_sends_destroy() {
    init_error_sends_destroy("pvput", |c| async move { c.pvput("B33:PV", "1.0").await }).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_field_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_field", |c| async move {
        c.pvput_field("B33:PV", "value", "1.0").await
    })
    .await;
}

/// `op_put_fields_inner`: also under `pvput_fields_typed`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_fields_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_fields", |c| async move {
        c.pvput_fields("B33:PV", &[("value".into(), "1.0".into())], None)
            .await
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_field_with_request_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_field_with_request", |c| async move {
        c.pvput_field_with_request("B33:PV", "value", &field_value(), "1.0")
            .await
    })
    .await;
}

/// `op_put_value`: also under `pvput_typed`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_pv_field_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_pv_field", |c| async move {
        c.pvput_pv_field("B33:PV", &nt_double(1.0)).await
    })
    .await;
}

/// `op_put_value_raw`: also under `pvput_pv_field_with_request_value`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_pv_field_with_request_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_pv_field_with_request", |c| async move {
        c.pvput_pv_field_with_request("B33:PV", &field_value(), &nt_double(1.0))
            .await
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_pv_field_field_with_request_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_pv_field_field_with_request", |c| async move {
        c.pvput_pv_field_field_with_request(
            "B33:PV",
            "value",
            &field_value(),
            &PvField::Scalar(ScalarValue::Double(1.0)),
        )
        .await
    })
    .await;
}

/// `op_put_begin`: also under `pvput_begin_unbounded`.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_begin_init_error_sends_destroy() {
    init_error_sends_destroy("pvput_begin", |c| async move {
        c.pvput_begin("B33:PV", None, false).await
    })
    .await;
}
