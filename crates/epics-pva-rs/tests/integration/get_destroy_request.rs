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
//! (`clientget.cpp:201-203`). A channel dropped from the cache ends its
//! cached op with a DESTROY_CHANNEL instead (`destroy_channel.rs`).
//!
//! A warm GET whose op its channel's or circuit's end took runs again at
//! once on a new channel, as pvxs `GPROp::disconnected` puts the op back to
//! pending (`clientget.cpp:392-396`) and the channel re-creates it.
//!
//! The scripted server serves one PV, answers each GET EXEC as its test's
//! [`Exec`] rule says, and records what the client sends.

// RTEMS-EXEC-MODEL-ALLOW(10): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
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
/// The first channel's SID; each CREATE_CHANNEL after it gets the next one.
const SID: u32 = 42;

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
    /// The circuit ended; bit `sid - SID` of `sids` is set for each channel
    /// it created.
    Closed {
        sids: u64,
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
    /// The PV's value, then DESTROY_CHANNEL for the EXEC's channel.
    DataThenDestroyChannel,
    /// The connection closed instead of a reply.
    CloseCircuit,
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
    'serve: while let Ok(n) = sock.read(&mut chunk).await {
        if n == 0 {
            break;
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
                    let data = |mut p: Vec<u8>| {
                        p.put_u8(subcmd);
                        Status::ok().write_into(ORDER, &mut p);
                        p.put_u8(0x01); // bitset: one byte follows
                        p.put_u8(0x02); // bit 1 = `value`
                        p.extend_from_slice(&1.0f64.to_le_bytes());
                        app_frame(Command::Get.code(), p)
                    };
                    let destroy_channel = || {
                        let _ = seen.send(Seen::DestroyedChannel { sid, ioid });
                        let mut p = Vec::new();
                        p.put_u32(sid, ORDER);
                        p.put_u32(cids.get(&sid).copied().unwrap_or(0), ORDER);
                        app_frame(Command::DestroyChannel.code(), p)
                    };
                    match answer(counts.execs.fetch_add(1, Ordering::SeqCst) + 1) {
                        Exec::Data => Some(data(p)),
                        Exec::Refuse => {
                            p.put_u8(subcmd);
                            Status::error("refused").write_into(ORDER, &mut p);
                            Some(app_frame(Command::Get.code(), p))
                        }
                        Exec::Ignore => None,
                        Exec::DestroyChannel => Some(destroy_channel()),
                        Exec::DataThenDestroyChannel => {
                            let mut out = data(p);
                            out.extend_from_slice(&destroy_channel());
                            Some(out)
                        }
                        Exec::CloseCircuit => break 'serve,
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
                break 'serve;
            }
        }
    }
    let sids = cids.keys().fold(0, |m, sid| m | 1u64 << (sid - SID));
    let _ = seen.send(Seen::Closed { sids });
}

fn client(addr: std::net::SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

/// Asserts that the client sent no DESTROY_REQUEST for the op whose channel
/// the server destroyed, up to the end of the circuit that carried it, and
/// closes `client`.
async fn assert_no_destroy_after(
    entry: &str,
    client: &PvaClient,
    seen: &mut mpsc::UnboundedReceiver<Seen>,
) {
    let mut frames = Vec::new();
    let (sid, ioid) = loop {
        match tokio::time::timeout(FACT_BUDGET, seen.recv()).await {
            Ok(Some(Seen::DestroyedChannel { sid, ioid })) => break (sid, ioid),
            Ok(Some(f)) => frames.push(f),
            _ => panic!("{entry}: the server destroyed no channel: {frames:?}"),
        }
    };
    let what = format!(
        "{entry}: the client sent DESTROY_REQUEST(sid={sid}, ioid={ioid:#x}) for an op the \
         server had destroyed with its channel (pvxs GPROp::disconnected, \
         clientget.cpp:380-404)"
    );
    // The op's DESTROY could travel only on the circuit that carried its
    // channel, whose frames the server records in order up to its Closed.
    // Closing drops frames still queued, so a GET first flushes the circuit
    // it runs on.
    tokio::time::timeout(FACT_BUDGET, client.pvget("B23:PV"))
        .await
        .unwrap_or_else(|_| panic!("{entry}: the barrier pvget timed out"))
        .unwrap_or_else(|e| panic!("{entry}: the barrier pvget: {e}"));
    client.close();
    let carried = 1u64 << (sid - SID);
    fact_budget::barrier::until_async(
        &what,
        |f| *f == Seen::Destroy { sid, ioid },
        |f| matches!(f, Seen::Closed { sids } if sids & carried != 0),
        async |remaining| {
            tokio::time::timeout(remaining, seen.recv())
                .await
                .ok()
                .flatten()
        },
    )
    .await;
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
    let got = tokio::time::timeout(FACT_BUDGET, client.pvget("B23:PV"))
        .await
        .expect("cold pvget timed out");
    assert_no_destroy_after("cold pvget", &client, &mut seen).await;
    assert!(got.is_ok(), "cold pvget: {got:?}");
}

/// The warm GET: the first GET caches its op, the second reuses it and is
/// answered with DESTROY_CHANNEL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_get_on_a_destroyed_channel_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    for n in 1..=2 {
        let got = tokio::time::timeout(FACT_BUDGET, client.pvget("B23:PV"))
            .await
            .unwrap_or_else(|_| panic!("pvget #{n} timed out"));
        assert!(got.is_ok(), "pvget #{n}: {got:?}");
    }
    assert_no_destroy_after("warm pvget", &client, &mut seen).await;
}

/// `pvget_many`'s warm GET: the first call caches the op, the second sends
/// the warm GET and is answered with DESTROY_CHANNEL.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_on_a_destroyed_channel_sends_no_destroy() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    for n in 1..=2 {
        let got = tokio::time::timeout(FACT_BUDGET, client.pvget_many(&["B23:PV"]))
            .await
            .unwrap_or_else(|_| panic!("pvget_many #{n} timed out"));
        assert_eq!(got.len(), 1);
        if n == 1 {
            assert!(got[0].is_ok(), "pvget_many #1: {:?}", got[0]);
        }
    }
    assert_no_destroy_after("pvget_many", &client, &mut seen).await;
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

/// A warm GET the server refuses: the client returns the refusal, as pvxs
/// hands a refused re-exec its RemoteError (`clientget.cpp:520-526`), and
/// drops the cached op, whose DESTROY is sent but not counted.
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
            tokio::time::timeout(FACT_BUDGET, client.pvget("B25:PV"))
                .await
                .unwrap_or_else(|_| panic!("pvget #{n} timed out"))
        }
    };
    pvget(1).await.expect("pvget #1");
    chan_tx(&client, "B25:PV");
    // The server recorded the first GET before answering it.
    while seen.try_recv().is_ok() {}

    let refused = pvget(2).await;
    assert!(
        refused
            .as_ref()
            .is_err_and(|e| e.to_string().contains("refused")),
        "pvget #2 must return the warm GET's refusal: {refused:?}"
    );
    let counted = chan_tx(&client, "B25:PV");
    let first = tokio::time::timeout(FACT_BUDGET, seen.recv())
        .await
        .ok()
        .flatten();
    let Some(first @ Seen::Exec { ioid: warm, .. }) = first else {
        panic!("the second pvget sent no warm GET first: {first:?}");
    };
    let mut frames = vec![first];
    let deadline = tokio::time::Instant::from_std(
        epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET),
    );
    while let Ok(Some(ev)) = tokio::time::timeout_at(deadline, seen.recv()).await {
        frames.push(ev);
        if matches!(ev, Seen::Destroy { ioid, .. } if ioid == warm) {
            break;
        }
    }
    assert!(
        matches!(frames.last(), Some(Seen::Destroy { ioid, .. }) if *ioid == warm),
        "the refused warm GET's op was not destroyed: {frames:?}"
    );
    // The server recorded every GET of the second pvget before answering it.
    frames.extend(std::iter::from_fn(|| seen.try_recv().ok()));
    let sent: usize = frames
        .iter()
        .map(|f| match f {
            Seen::Init { len, .. } | Seen::Exec { len, .. } => *len,
            _ => 0,
        })
        .sum();
    assert_eq!(
        counted, sent as u64,
        "the channel's tx must count the warm GET, and not the dropped op's DESTROY \
         (pvxs _cancel, clientget.cpp:201-203). Frames: {frames:?}"
    );
}

/// Caches the op of `name`'s default GET and returns its ioid, with every
/// frame the server saw so far consumed.
async fn cache_op(client: &PvaClient, name: &str, seen: &mut mpsc::UnboundedReceiver<Seen>) -> u32 {
    tokio::time::timeout(FACT_BUDGET, client.pvget(name))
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

/// Asserts that, within [`FACT_BUDGET`], the client sent DESTROY_REQUEST for
/// the cached op `ioid`.
async fn assert_destroyed(entry: &str, ioid: u32, seen: &mut mpsc::UnboundedReceiver<Seen>) {
    let mut frames = Vec::new();
    let deadline = tokio::time::Instant::from_std(
        epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET),
    );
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

// absence-window: a warm GET whose op was taken by its channel's or
// circuit's end used to wait out its op timeout, FACT_BUDGET; a window
// well inside it is the claim.
const PROMPT: Duration = Duration::from_secs(2);

/// The CREATE_CHANNELs among the frames the server has recorded so far.
fn creates(seen: &mut mpsc::UnboundedReceiver<Seen>) -> usize {
    std::iter::from_fn(|| seen.try_recv().ok())
        .filter(|f| matches!(f, Seen::Create { .. }))
        .count()
}

/// The second GET EXEC is answered by closing the connection.
fn close_second(n: usize) -> Exec {
    match n {
        2 => Exec::CloseCircuit,
        _ => Exec::Data,
    }
}

/// A warm GET whose channel the server destroys mid-flight.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_get_on_a_destroyed_channel_runs_again_at_once() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    cache_op(&client, "B51:PV", &mut seen).await;
    let got = tokio::time::timeout(PROMPT, client.pvget("B51:PV"))
        .await
        .expect("the warm GET waited out its op after the server destroyed its channel");
    assert!(got.is_ok(), "{got:?}");
    assert_eq!(
        creates(&mut seen),
        1,
        "the GET did not run on a new channel"
    );
}

/// A warm GET whose connection closes mid-flight. Its forced server is
/// dialed again once the reconnect holdoff pvxs starts at the loss ends
/// (`client.cpp:219-224`, `clientconn.cpp:25-31`).
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_warm_get_on_a_closed_circuit_runs_again_after_the_holdoff() {
    const RECONNECT_HOLDOFF: Duration = Duration::from_secs(2);
    let (addr, mut seen) = spawn_server(close_second).await;
    let client = client(addr);
    cache_op(&client, "B51:PV", &mut seen).await;
    let got = tokio::time::timeout(RECONNECT_HOLDOFF + PROMPT, client.pvget("B51:PV"))
        .await
        .expect("the warm GET waited out its op after its connection closed");
    assert!(got.is_ok(), "{got:?}");
    assert_eq!(
        creates(&mut seen),
        1,
        "the GET did not run on a new channel"
    );
}

/// `pvget_many`'s warm GET whose channel the server destroys mid-flight.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_on_a_destroyed_channel_runs_again_at_once() {
    let (addr, mut seen) = spawn_server(destroy_second).await;
    let client = client(addr);
    cache_op(&client, "B51:PV", &mut seen).await;
    let got = tokio::time::timeout(PROMPT, client.pvget_many(&["B51:PV"]))
        .await
        .expect("the warm GET waited out its op after the server destroyed its channel");
    assert!(got[0].is_ok(), "{got:?}");
    assert_eq!(
        creates(&mut seen),
        1,
        "the GET did not run on a new channel"
    );
}

/// `pvget_many`'s warm GET on a cached op whose channel the server
/// destroyed after the op's last reply.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_pvget_many_warm_get_after_its_channel_was_destroyed_runs_again_at_once() {
    let (addr, mut seen) = spawn_server(|n| match n {
        2 => Exec::DataThenDestroyChannel,
        _ => Exec::Data,
    })
    .await;
    let client = client(addr);
    cache_op(&client, "B51:PV", &mut seen).await;
    tokio::time::timeout(FACT_BUDGET, client.pvget("B51:PV"))
        .await
        .expect("pvget #2 timed out")
        .expect("pvget #2");
    // The channel leaves its connection's report once the client has
    // handled the DESTROY_CHANNEL.
    let on_conn = |client: &PvaClient| {
        client
            .report()
            .connections
            .iter()
            .any(|c| c.channels.iter().any(|ch| ch.name == "B51:PV"))
    };
    tokio::time::timeout(FACT_BUDGET, async {
        while on_conn(&client) {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await
    .expect("the client did not handle the DESTROY_CHANNEL");
    while seen.try_recv().is_ok() {}

    let got = tokio::time::timeout(PROMPT, client.pvget_many(&["B51:PV"]))
        .await
        .expect("the warm GET waited out its op on a channel the server destroyed");
    assert!(got[0].is_ok(), "{got:?}");
    assert_eq!(
        creates(&mut seen),
        1,
        "the GET did not run on a new channel"
    );
}
