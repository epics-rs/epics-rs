//! When a GET op names its ioid in a DESTROY_REQUEST.
//!
//! An op whose channel the server destroyed is sent none: pvxs runs
//! `GPROp::disconnected` for every op of a destroyed channel
//! (`client.cpp:149`, `clientget.cpp:380-404`), the op goes back to
//! `Connecting` and sends nothing, and a later `_cancel` sends DESTROY only
//! from `Idle`, `GetOPut` or `Exec` (`clientget.cpp:201-203`). One test per
//! client site that ends a GET: the cold op, the warm GET, and
//! `pvget_many`'s warm GET.
//!
//! A warm GET the server refuses leaves its op to a cancel: pvxs answers a
//! refused re-exec by going back to `Idle` (`clientget.cpp:520-526`), and
//! `_cancel` sends an `Idle` op's DESTROY outside its channel's tx count
//! (`clientget.cpp:201-203`), where only `sendReply` counts (`:339`).
//!
//! A cached op nobody will reuse is destroyed: a warm GET whose caller stops
//! waiting is an op cancelled in `Exec`, which `_cancel` destroys
//! (`clientget.cpp:201-203`), and a channel dropped from the cache takes its
//! cached op with it. One test per way the cached op is abandoned.
//!
//! The scripted server serves one PV, answers each GET EXEC as its test's
//! [`Exec`] rule says, and records what the client sends.

// RTEMS-EXEC-MODEL-ALLOW(7): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::time::Duration;

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::mpsc;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::proto::{
    Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into, encode_string_into,
};
use epics_pva_rs::pvdata::{FieldDesc, ScalarType};

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
/// The first channel's SID; each CREATE_CHANNEL after it gets the next one.
const SID: u32 = 42;
/// How long the server keeps recording after the client has its result.
const WINDOW: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Create {
        sid: u32,
    },
    /// `len` is the frame's length on the wire, header included.
    Init {
        sid: u32,
        ioid: u32,
        len: usize,
    },
    Exec {
        sid: u32,
        ioid: u32,
        len: usize,
    },
    /// The server answered the EXEC of `ioid` with DESTROY_CHANNEL(`sid`).
    DestroyedChannel {
        sid: u32,
        ioid: u32,
    },
    Destroy {
        sid: u32,
        ioid: u32,
    },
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

/// How the server answers the GET EXEC it sees `n`-th (1-based, server-wide).
type Answer = fn(n: usize) -> Exec;

#[derive(Debug, Clone, Copy)]
enum Exec {
    /// The PV's value.
    Data,
    /// DESTROY_CHANNEL for the EXEC's channel instead of a reply.
    DestroyChannel,
    /// An error status.
    Refuse,
    /// No reply.
    Ignore,
}

/// Server-wide, as a client re-creates a destroyed channel on a new circuit.
struct Counts {
    next_sid: AtomicU32,
    execs: AtomicUsize,
}

async fn spawn_server(answer: Answer) -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, rx) = mpsc::unbounded_channel();
    let counts = Arc::new(Counts {
        next_sid: AtomicU32::new(SID),
        execs: AtomicUsize::new(0),
    });
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, answer, counts.clone(), tx.clone()));
        }
    });
    (addr, rx)
}

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    answer: Answer,
    counts: Arc<Counts>,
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

    let mut cids = std::collections::HashMap::new();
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
                let cid = u32_at(&payload, 2);
                let sid = counts.next_sid.fetch_add(1, Ordering::SeqCst);
                cids.insert(sid, cid);
                let _ = seen.send(Seen::Create { sid });
                let mut p = Vec::new();
                p.put_u32(cid, ORDER);
                p.put_u32(sid, ORDER);
                Status::ok().write_into(ORDER, &mut p);
                Some(app_frame(Command::CreateChannel.code(), p))
            } else if cmd == Command::Get.code() {
                let (sid, ioid, subcmd) = (u32_at(&payload, 0), u32_at(&payload, 4), payload[8]);
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::Init {
                        sid,
                        ioid,
                        len: 8 + len,
                    });
                    p.put_u8(0x08);
                    Status::ok().write_into(ORDER, &mut p);
                    epics_pva_rs::pvdata::encode::encode_type_desc(&intro(), ORDER, &mut p);
                    Some(app_frame(Command::Get.code(), p))
                } else {
                    let _ = seen.send(Seen::Exec {
                        sid,
                        ioid,
                        len: 8 + len,
                    });
                    match answer(counts.execs.fetch_add(1, Ordering::SeqCst) + 1) {
                        Exec::Data => {
                            p.put_u8(subcmd);
                            Status::ok().write_into(ORDER, &mut p);
                            p.put_u8(0x01); // bitset: one byte follows
                            p.put_u8(0x02); // bit 1 = `value`
                            p.extend_from_slice(&1.0f64.to_le_bytes());
                            Some(app_frame(Command::Get.code(), p))
                        }
                        Exec::Refuse => {
                            p.put_u8(subcmd);
                            Status::error("refused").write_into(ORDER, &mut p);
                            Some(app_frame(Command::Get.code(), p))
                        }
                        Exec::Ignore => None,
                        Exec::DestroyChannel => {
                            let _ = seen.send(Seen::DestroyedChannel { sid, ioid });
                            let mut p = Vec::new();
                            p.put_u32(sid, ORDER);
                            p.put_u32(cids.get(&sid).copied().unwrap_or(0), ORDER);
                            Some(app_frame(Command::DestroyChannel.code(), p))
                        }
                    }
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
        .timeout(Duration::from_secs(5))
        .build()
}

/// Asserts that, within [`WINDOW`] of the client's last call, the client
/// sent no DESTROY_REQUEST for the op whose channel the server destroyed.
async fn assert_no_destroy_after(entry: &str, seen: &mut mpsc::UnboundedReceiver<Seen>) {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
    }
    let Some(&Seen::DestroyedChannel { sid, ioid }) = frames
        .iter()
        .find(|f| matches!(f, Seen::DestroyedChannel { .. }))
    else {
        panic!("{entry}: the server destroyed no channel: {frames:?}");
    };
    assert!(
        !frames.contains(&Seen::Destroy { sid, ioid }),
        "{entry}: the client sent DESTROY_REQUEST(sid={sid}, ioid={ioid:#x}) for an op the \
         server had destroyed with its channel (pvxs GPROp::disconnected, \
         clientget.cpp:380-404). Frames: {frames:?}"
    );
}

/// The second GET EXEC is answered with DESTROY_CHANNEL.
fn destroy_second(n: usize) -> Exec {
    match n {
        2 => Exec::DestroyChannel,
        _ => Exec::Data,
    }
}

/// The cold GET: INIT answered, EXEC answered with DESTROY_CHANNEL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cold_get_on_a_destroyed_channel_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(|n| match n {
        1 => Exec::DestroyChannel,
        _ => Exec::Data,
    })
    .await;
    let client = client(addr);
    let got = tokio::time::timeout(Duration::from_secs(10), client.pvget("B23:PV"))
        .await
        .expect("cold pvget timed out");
    assert_no_destroy_after("cold pvget", &mut seen).await;
    assert!(got.is_ok(), "cold pvget: {got:?}");
}

/// The warm GET: the first GET caches its op, the second reuses it and is
/// answered with DESTROY_CHANNEL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_get_on_a_destroyed_channel_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    for n in 1..=2 {
        let got = tokio::time::timeout(Duration::from_secs(10), client.pvget("B23:PV"))
            .await
            .unwrap_or_else(|_| panic!("pvget #{n} timed out"));
        assert!(got.is_ok(), "pvget #{n}: {got:?}");
    }
    assert_no_destroy_after("warm pvget", &mut seen).await;
}

/// `pvget_many`'s warm GET: the first call caches the op, the second sends
/// the warm GET and is answered with DESTROY_CHANNEL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_on_a_destroyed_channel_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    for n in 1..=2 {
        let got = tokio::time::timeout(Duration::from_secs(10), client.pvget_many(&["B23:PV"]))
            .await
            .unwrap_or_else(|_| panic!("pvget_many #{n} timed out"));
        assert_eq!(got.len(), 1);
        if n == 1 {
            assert!(got[0].is_ok(), "pvget_many #1: {:?}", got[0]);
        }
    }
    assert_no_destroy_after("pvget_many", &mut seen).await;
}

/// The bytes the client counted against channel `name` since its last report.
fn chan_tx(client: &PvaClient, name: &str) -> u64 {
    client
        .report_zeroed(true)
        .connections
        .iter()
        .flat_map(|c| c.channels.iter())
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("{name} is on no connection"))
        .bytes_tx
}

/// A warm GET the server refuses: the client abandons the cached op and
/// re-runs the GET cold. The abandoned op's DESTROY is sent but not counted.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_refused_warm_get_leaves_its_destroy_out_of_the_channel_tx() {
    let (addr, mut seen) = spawn_server(|n| match n {
        2 => Exec::Refuse,
        _ => Exec::Data,
    })
    .await;
    let client = client(addr);
    let pvget = |n| {
        let client = &client;
        async move {
            tokio::time::timeout(Duration::from_secs(10), client.pvget("B25:PV"))
                .await
                .unwrap_or_else(|_| panic!("pvget #{n} timed out"))
                .unwrap_or_else(|e| panic!("pvget #{n}: {e}"))
        }
    };
    pvget(1).await;
    chan_tx(&client, "B25:PV");
    // The server recorded the first GET before answering it.
    while seen.try_recv().is_ok() {}

    pvget(2).await;
    let counted = chan_tx(&client, "B25:PV");
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
    }
    let Some(&Seen::Exec { ioid: warm, .. }) = frames.first() else {
        panic!("the second pvget sent no warm GET first: {frames:?}");
    };
    assert!(
        frames
            .iter()
            .any(|f| matches!(f, Seen::Destroy { ioid, .. } if *ioid == warm)),
        "the refused warm GET's op was not destroyed: {frames:?}"
    );
    let sent: usize = frames
        .iter()
        .map(|f| match f {
            Seen::Init { len, .. } | Seen::Exec { len, .. } => *len,
            _ => 0,
        })
        .sum();
    assert_eq!(
        counted, sent as u64,
        "the channel's tx must count the warm GET and the cold INIT and EXEC, and not \
         the abandoned op's DESTROY (pvxs _cancel, clientget.cpp:201-203). Frames: {frames:?}"
    );
}

/// Caches the op of `name`'s default GET and returns its ioid, with every
/// frame the server saw so far consumed.
async fn cache_op(client: &PvaClient, name: &str, seen: &mut mpsc::UnboundedReceiver<Seen>) -> u32 {
    tokio::time::timeout(Duration::from_secs(10), client.pvget(name))
        .await
        .expect("caching pvget timed out")
        .expect("caching pvget");
    // The server recorded the GET before answering it.
    let mut ioid = None;
    while let Ok(ev) = seen.try_recv() {
        if let Seen::Init { ioid: i, .. } = ev {
            ioid = Some(i);
        }
    }
    ioid.expect("the caching pvget sent no INIT")
}

/// Asserts that, within [`WINDOW`], the client sent DESTROY_REQUEST for
/// the cached op `ioid`.
async fn assert_destroyed(entry: &str, ioid: u32, seen: &mut mpsc::UnboundedReceiver<Seen>) {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::now() + WINDOW;
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        if matches!(ev, Seen::Destroy { ioid: i, .. } if i == ioid) {
            return;
        }
    }
    panic!(
        "{entry}: the client abandoned the cached op {ioid:#x} without a DESTROY_REQUEST: {frames:?}"
    );
}

/// The second GET EXEC goes unanswered.
fn ignore_second(n: usize) -> Exec {
    match n {
        2 => Exec::Ignore,
        _ => Exec::Data,
    }
}

/// How long a caller waits for an unanswered warm GET, well inside the
/// client's op timeout.
const GIVE_UP: Duration = Duration::from_millis(300);

/// A warm GET whose caller gives up before the server answers.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cancelled_warm_get_destroys_its_op() {
    let (addr, mut seen) = spawn_server(ignore_second).await;
    let client = client(addr);
    let warm = cache_op(&client, "B22:PV", &mut seen).await;
    let got = tokio::time::timeout(GIVE_UP, client.pvget("B22:PV")).await;
    assert!(got.is_err(), "the unanswered warm GET returned: {got:?}");
    assert_destroyed("cancelled warm pvget", warm, &mut seen).await;
}

/// `pvget_many`'s warm GET whose caller gives up before the server answers.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_cancelled_pvget_many_warm_get_destroys_its_op() {
    let (addr, mut seen) = spawn_server(ignore_second).await;
    let client = client(addr);
    let warm = cache_op(&client, "B22:PV", &mut seen).await;
    let got = tokio::time::timeout(GIVE_UP, client.pvget_many(&["B22:PV"])).await;
    assert!(got.is_err(), "the unanswered warm GET returned: {got:?}");
    assert_destroyed("cancelled pvget_many", warm, &mut seen).await;
}

/// A channel dropped from the cache with its op cached, while another
/// channel keeps the circuit open. pvxs has no cached op, and its dropped
/// channel sends DESTROY_CHANNEL (`client.cpp:185`), which this client never
/// sends; the cached op's DESTROY_REQUEST is what frees the server's op.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_channel_dropped_from_the_cache_destroys_its_cached_op() {
    let (addr, mut seen) = spawn_server(|_| Exec::Data).await;
    let client = client(addr);
    cache_op(&client, "B22:OTHER", &mut seen).await;
    let warm = cache_op(&client, "B22:PV", &mut seen).await;
    client
        .cache_clear_action(
            "B22:PV",
            epics_pva_rs::client_native::context::CacheAction::Drop,
        )
        .await;
    assert_destroyed("dropped channel", warm, &mut seen).await;
}
