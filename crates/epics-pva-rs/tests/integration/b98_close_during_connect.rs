//! B98: `Channel::close` during an in-flight connect is undone.
//!
//! `ensure_active` looks for `Closed` only before it connects; once
//! `do_create_channel` returns it runs `set_state(Active { .. })` without
//! looking again (channel.rs). A `close()` that lands while CREATE_CHANNEL
//! is in flight is overwritten: the channel is `Active`, `ensure_active`
//! hands back the SID, and the server keeps a channel nobody owns. pvxs
//! `Channel::disconnect` on a `Creating` channel erases it from
//! `creatingByCID` and sends DESTROY_CHANNEL (client.cpp:166-185), and a
//! CREATE_CHANNEL reply for a CID no channel holds is answered with
//! DESTROY_CHANNEL (clientconn.cpp:341-362), so the channel never becomes
//! Active.

#![cfg(tokio_backend)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::{mpsc, oneshot};

use epics_base_rs::runtime::task::Reactor;
use epics_pva_rs::client_native::channel::{Channel, ChannelState, ConnectionPool};
use epics_pva_rs::proto::{
    ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};

const ORDER: ByteOrder = ByteOrder::Little;
/// The SID the server gives the channel.
const SID: u32 = 7;

#[derive(Debug)]
enum Seen {
    Create,
    Destroy { sid: u32 },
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

fn state_name(s: &ChannelState) -> &'static str {
    match s {
        ChannelState::Idle => "Idle",
        ChannelState::Searching => "Searching",
        ChannelState::Connecting => "Connecting",
        ChannelState::Active { .. } => "Active",
        ChannelState::Closed => "Closed",
    }
}

/// Holds the CREATE_CHANNEL reply until `release` fires, then grants it.
async fn serve(
    mut sock: tokio::net::TcpStream,
    seen: mpsc::UnboundedSender<Seen>,
    release: oneshot::Receiver<()>,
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

    let mut release = Some(release);
    let (mut buf, mut chunk) = (Vec::new(), [0u8; 4096]);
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
                let cid = u32_at(&payload, 2);
                let _ = seen.send(Seen::Create);
                if let Some(release) = release.take() {
                    let _ = release.await;
                }
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(SID, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::DestroyChannel.code() {
                let _ = seen.send(Seen::Destroy {
                    sid: u32_at(&payload, 0),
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

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_close_during_create_channel_keeps_the_channel_closed() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (seen_tx, mut seen) = mpsc::unbounded_channel();
    let (release_tx, release_rx) = oneshot::channel();
    tokio::spawn(async move {
        if let Ok((sock, _)) = listener.accept().await {
            serve(sock, seen_tx, release_rx).await;
        }
    });

    let reactor = Reactor::current().expect("this test body runs inside an executor");
    let pool = ConnectionPool::new();
    let ch = Arc::new(Channel::new_direct(
        reactor.clone(),
        "B98:PV".into(),
        "u".into(),
        "h".into(),
        Duration::from_secs(5),
        Duration::from_secs(40),
        pool.clone(),
        addr,
    ));
    let connect = tokio::spawn({
        let ch = ch.clone();
        async move { ch.ensure_active().await.map(|(_, sid)| sid) }
    });

    let first = tokio::time::timeout(Duration::from_secs(5), seen.recv())
        .await
        .expect("the client sent no CREATE_CHANNEL");
    assert!(matches!(first, Some(Seen::Create)), "{first:?}");
    // A second holder keeps the circuit open, as in destroy_channel.rs. Were
    // the connect its only holder, the circuit would close with the
    // DESTROY_CHANNEL still queued, and the server's channel would end with
    // the connection instead.
    let _circuit = pool
        .get_or_connect(
            &reactor,
            addr,
            b"u",
            b"h",
            Duration::from_secs(5),
            Duration::from_secs(40),
        )
        .await
        .expect("the channel's circuit");
    ch.close();
    let _ = release_tx.send(());

    let got = tokio::time::timeout(Duration::from_secs(10), connect)
        .await
        .expect("ensure_active hung")
        .expect("ensure_active task");
    let state = ch.current_state();
    assert!(
        got.is_err() && matches!(state, ChannelState::Closed),
        "a close during CREATE_CHANNEL was undone: ensure_active {got:?}, state {}",
        state_name(&state)
    );

    let destroyed = tokio::time::timeout(Duration::from_secs(5), async {
        loop {
            match seen.recv().await {
                Some(Seen::Destroy { sid }) => return Some(sid),
                Some(Seen::Create) => {}
                None => return None,
            }
        }
    })
    .await;
    assert_eq!(
        destroyed.ok().flatten(),
        Some(SID),
        "the server's channel for the closed one was not destroyed"
    );
}
