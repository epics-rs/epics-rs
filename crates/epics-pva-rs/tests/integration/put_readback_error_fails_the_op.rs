//! A PUT whose readback (`GetOPut`) reply carries an error Status must fail
//! with that error, not go on to build and send the PUT.
//!
//! pvxs handles every non-success reply before looking at the op state:
//!
//! ```text
//! if(!sts.isSuccess()) {
//!     gpr->result = Result(std::make_exception_ptr(RemoteError(sts.msg)));
//!     if(gpr->state==GPROp::Exec && !gpr->autoExec) { … Idle … return; }
//!     else { gpr->state = GPROp::Done; // treat as unrecoverable, destroy OP }
//! ```
//! (`clientget.cpp:520-529`). The `GetOPut` arm that moves on to `BuildPut`
//! (`:557-563`) is reached only on success, so a refused readback never runs
//! the builder or sends the PUT EXEC (`:291-296`, `:320-323`); `sendReply()`
//! (`:592`) sends `CMD_DESTROY_REQUEST` instead (`:331-339`).
//!
//! One test per client step that issues a `GetOPut`. The scripted server
//! accepts the INIT, refuses the readback, and records what the client sends.
//!
//! Lives in `tests/integration/` as `put_readback_error_fails_the_op.rs`,
//! with `mod put_readback_error_fails_the_op;` in `main.rs`.

// RTEMS-EXEC-MODEL-ALLOW(2): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread; they fail there, as on tokio, until a
// refused readback fails the op.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 42;
const REFUSAL: &str = "B34: PUT readback refused";
/// How long the server keeps recording after the client has its result.
const WINDOW: Duration = Duration::from_secs(2);

/// What the client sent after the handshake, in arrival order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    PutInit { ioid: u32 },
    PutGetOPut { ioid: u32 },
    PutExec { ioid: u32 },
    Destroy { sid: u32, ioid: u32 },
}

/// `NTScalar<double>` with a single `value` leaf.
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

fn put_reply(ioid: u32, subcmd: u8, status: Status) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(ioid, ORDER);
    p.put_u8(subcmd);
    status.write_into(ORDER, &mut p);
    p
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

/// Handshake, CREATE_CHANNEL, PUT INIT ok, `GetOPut` refused, EXEC ok.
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
                let p = if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::PutInit { ioid });
                    let mut p = put_reply(ioid, 0x08, Status::ok());
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                    p
                } else if subcmd & 0x40 != 0 {
                    let _ = seen.send(Seen::PutGetOPut { ioid });
                    put_reply(ioid, 0x40, Status::error(REFUSAL))
                } else {
                    let _ = seen.send(Seen::PutExec { ioid });
                    put_reply(ioid, subcmd, Status::ok())
                };
                Some(app_frame(Command::Put.code(), p))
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
        .timeout(Duration::from_secs(5))
        .build()
}

/// Everything the server recorded, up to its DESTROY for the PUT's ioid or
/// the end of [`WINDOW`], and that ioid.
async fn drain(seen: &mut mpsc::UnboundedReceiver<Seen>) -> (u32, Vec<Seen>) {
    let mut frames = Vec::new();
    let mut ioid = None;
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        match ev {
            Seen::PutInit { ioid: i } => ioid = Some(i),
            Seen::Destroy { ioid: i, .. } if Some(i) == ioid => break,
            _ => {}
        }
    }
    let ioid = ioid.unwrap_or_else(|| panic!("the server saw no PUT INIT: {frames:?}"));
    (ioid, frames)
}

/// Asserts the wire side of `clientget.cpp:529`: the refused readback was
/// the last op frame, and the op was destroyed.
fn assert_destroyed_without_exec(entry: &str, ioid: u32, frames: &[Seen]) {
    assert!(
        !frames.contains(&Seen::PutExec { ioid }),
        "{entry}: the client sent the PUT EXEC after a refused readback; pvxs \
         reaches BuildPut only on success (clientget.cpp:557-563). Frames: {frames:?}"
    );
    assert!(
        frames.contains(&Seen::Destroy { sid: SID, ioid }),
        "{entry}: no DESTROY_REQUEST(ioid={ioid:#x}) within {WINDOW:?} of the refused \
         readback (clientget.cpp:529 -> :592 -> :339). Frames: {frames:?}"
    );
}

/// `op_put_inner_build`: a one-call PUT with a readback (pvxs `autoExec`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_build_readback_error_fails_the_put() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);
    let built = Arc::new(AtomicBool::new(false));
    let built_in = built.clone();

    let got = tokio::time::timeout(
        Duration::from_secs(10),
        client.pvput_build("B34:PV", move |v| {
            built_in.store(true, Ordering::SeqCst);
            if let PvField::Structure(s) = v
                && let Some(f) = s.get_field_mut("value")
            {
                *f = PvField::Scalar(ScalarValue::Double(2.0));
            }
            Ok(())
        }),
    )
    .await
    .expect("pvput_build: the PUT timed out");
    let (ioid, frames) = drain(&mut seen).await;

    match &got {
        Err(PvaError::RemoteError(s)) => {
            assert_eq!(s.message(), Some(REFUSAL), "pvput_build: wrong error");
        }
        other => panic!(
            "pvput_build: expected RemoteError({REFUSAL:?}) from the refused readback, \
             got {other:?} (builder ran: {}). Frames: {frames:?}",
            built.load(Ordering::SeqCst)
        ),
    }
    assert!(
        !built.load(Ordering::SeqCst),
        "pvput_build: the builder ran on a refused readback"
    );
    assert_destroyed_without_exec("pvput_build", ioid, &frames);
}

/// `op_put_begin`: the two-phase PUT asked to fetch the present value.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn pvput_begin_readback_error_fails_the_begin() {
    let (addr, mut seen) = spawn_server().await;
    let client = client(addr);

    let got = tokio::time::timeout(
        Duration::from_secs(10),
        client.pvput_begin("B34:PV", None, true),
    )
    .await
    .expect("pvput_begin: the begin timed out");

    match got {
        Err(PvaError::RemoteError(s)) => {
            assert_eq!(s.message(), Some(REFUSAL), "pvput_begin: wrong error");
        }
        Ok(mut op) => panic!(
            "pvput_begin: expected RemoteError({REFUSAL:?}) from the refused readback, \
             got a live PutOp (present: {:?}) the caller can commit",
            op.take_present()
        ),
        Err(e) => panic!("pvput_begin: expected RemoteError({REFUSAL:?}), got {e:?}"),
    }
    let (ioid, frames) = drain(&mut seen).await;
    assert_destroyed_without_exec("pvput_begin", ioid, &frames);
}
