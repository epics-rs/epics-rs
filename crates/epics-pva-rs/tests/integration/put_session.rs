//! A `PutSession` is one PUT op held open across puts (pvxs `reExecPut`): one
//! INIT carrying the caller's pvRequest value as it is, one DATA frame per
//! put on the same ioid carrying exactly the marked leaves, and one
//! DESTROY_REQUEST when the session is dropped.
//!
//! The scripted server records every frame the client sends after the
//! handshake.

#![cfg(test)]
#![cfg(all(feature = "client", tokio_backend))]

use std::io::Cursor;

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::Semaphore;

use epics_pva_rs::client_native::context::{CacheAction, PvaClient};
use epics_pva_rs::client_native::ops_v2::{PutError, encode_pv_request_value};
use epics_pva_rs::error::PvaError;
use epics_pva_rs::proto::{
    BitSet, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pvdata::encode::{encode_pv_field_with_bitset, encode_type_desc};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

use crate::served_client::client_of;

const ORDER: epics_pva_rs::proto::ByteOrder = epics_pva_rs::proto::ByteOrder::Little;
const SID: u32 = 7;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Seen {
    PutInit {
        ioid: u32,
        pv_request: Vec<u8>,
    },
    PutExec {
        ioid: u32,
        changed: Vec<usize>,
        value: Vec<u8>,
    },
    PutGet {
        ioid: u32,
    },
    Destroy {
        ioid: u32,
    },
}

/// `value` is bit 1; `alarm` bit 2 with `severity` 3, `status` 4.
fn desc() -> FieldDesc {
    let int = || FieldDesc::Scalar(ScalarType::Int);
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![
            ("value".into(), FieldDesc::Scalar(ScalarType::Double)),
            (
                "alarm".into(),
                FieldDesc::Structure {
                    struct_id: "alarm_t".into(),
                    fields: vec![("severity".into(), int()), ("status".into(), int())].into(),
                },
            ),
        ]
        .into(),
    }
}

fn value(v: f64, severity: i32) -> PvField {
    let mut alarm = PvStructure::new("alarm_t");
    alarm.fields.push((
        "severity".into(),
        PvField::Scalar(ScalarValue::Int(severity)),
    ));
    alarm
        .fields
        .push(("status".into(), PvField::Scalar(ScalarValue::Int(0))));
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    s.fields.push(("alarm".into(), PvField::Structure(alarm)));
    PvField::Structure(s)
}

fn bits(b: &[usize]) -> BitSet {
    let mut bs = BitSet::new();
    b.iter().for_each(|&i| bs.set(i));
    bs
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

/// How the scripted server answers a PUT's DATA frames.
#[derive(Debug, Clone, Copy)]
enum Exec {
    Answer,
    /// Close the connection instead of answering the first.
    Close,
    /// Refuse the first with an error Status, answer the rest.
    RefuseFirst,
}

const REFUSAL: &str = "first put refused";

async fn spawn_server(exec: Exec) -> (std::net::SocketAddr, mpsc::UnboundedReceiver<Seen>) {
    let (addr, seen, replies) = spawn_held_server(exec).await;
    replies.add_permits(Semaphore::MAX_PERMITS);
    (addr, seen)
}

/// The server holds each reply to a PUT or readback request until `replies`
/// gives it a permit, so a test can drop the call that sent the request
/// before the reply can reach it.
async fn spawn_held_server(
    exec: Exec,
) -> (
    std::net::SocketAddr,
    mpsc::UnboundedReceiver<Seen>,
    std::sync::Arc<Semaphore>,
) {
    let replies = std::sync::Arc::new(Semaphore::new(0));
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
        .await
        .expect("bind scripted server");
    let addr = listener.local_addr().expect("scripted server addr");
    let (tx, rx) = mpsc::unbounded_channel();
    let gate = replies.clone();
    tokio::spawn(async move {
        while let Ok((sock, _)) = listener.accept().await {
            tokio::spawn(serve_conn(sock, tx.clone(), exec, gate.clone()));
        }
    });
    (addr, rx, replies)
}

async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    seen: mpsc::UnboundedSender<Seen>,
    exec: Exec,
    replies: std::sync::Arc<Semaphore>,
) {
    let mut execs = 0;
    let mut readbacks = 0;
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
                let mut p = Vec::new();
                p.put_u32(ioid, ORDER);
                p.put_u8(subcmd);
                if subcmd & 0x08 == 0 && execs == 0 && matches!(exec, Exec::RefuseFirst) {
                    Status::error(REFUSAL).write_into(ORDER, &mut p);
                } else {
                    Status::ok().write_into(ORDER, &mut p);
                }
                if subcmd & 0x08 != 0 {
                    let _ = seen.send(Seen::PutInit {
                        ioid,
                        pv_request: payload[9..].to_vec(),
                    });
                    encode_type_desc(&desc(), ORDER, &mut p);
                } else if subcmd & 0x40 != 0 {
                    let _ = seen.send(Seen::PutGet { ioid });
                    readbacks += 1;
                    let (marked, delta) = match readbacks {
                        1 => (bits(&[1]), value(4.5, 0)),
                        2 => (bits(&[3]), value(0.0, 2)),
                        _ => (bits(&[]), value(0.0, 0)),
                    };
                    marked.write_into(ORDER, &mut p);
                    encode_pv_field_with_bitset(&delta, &desc(), &marked, 0, ORDER, &mut p)
                        .unwrap();
                } else {
                    let mut cur = Cursor::new(&payload[9..]);
                    let changed = BitSet::decode(&mut cur, ORDER).expect("changed bitset");
                    let at = 9 + cur.position() as usize;
                    let _ = seen.send(Seen::PutExec {
                        ioid,
                        changed: changed.iter().collect(),
                        value: payload[at..].to_vec(),
                    });
                    execs += 1;
                    if matches!(exec, Exec::Close) {
                        return;
                    }
                }
                if subcmd & 0x08 == 0 {
                    replies.acquire().await.expect("never closed").forget();
                }
                Some(app_frame(Command::Put.code(), p))
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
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

async fn next(seen: &mut mpsc::UnboundedReceiver<Seen>) -> Seen {
    tokio::time::timeout(FACT_BUDGET, seen.recv())
        .await
        .expect("the client sent nothing more")
        .expect("server gone")
}

fn client(addr: std::net::SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

/// N puts send one INIT carrying the pvRequest value byte for byte, N DATA
/// frames on its ioid, and one DESTROY when the session is dropped.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn n_puts_on_one_session_ride_one_op() {
    let (addr, mut seen) = spawn_server(Exec::Answer).await;
    let client = client(addr);
    let mut request = PvStructure::new("");
    request
        .fields
        .push(("field".into(), PvField::Structure(PvStructure::new(""))));
    let request = PvField::Structure(request);

    let mut session = client.pvput_open("PS:PV", Some(&request)).await.unwrap();
    assert_eq!(**session.introspection(), desc());
    for v in [1.0, 2.0, 3.0] {
        session.put(&value(v, 0), &bits(&[1])).await.unwrap();
    }
    drop(session);

    let Seen::PutInit { ioid, pv_request } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    assert_eq!(
        pv_request,
        encode_pv_request_value(&request, ORDER).unwrap()
    );
    for v in [1.0f64, 2.0, 3.0] {
        assert_eq!(
            next(&mut seen).await,
            Seen::PutExec {
                ioid,
                changed: vec![1],
                value: v.to_le_bytes().to_vec(),
            }
        );
    }
    assert_eq!(next(&mut seen).await, Seen::Destroy { ioid });
    drop(client);
}

/// A readback rides the session's op and leaves it open; one whose call was
/// dropped is read past by the next put.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_readback_rides_the_sessions_op() {
    let (addr, mut seen, replies) = spawn_held_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let Seen::PutInit { ioid, .. } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    replies.add_permits(1);
    let (present, marked) = session.get().await.unwrap();
    assert_eq!(next(&mut seen).await, Seen::PutGet { ioid });
    let PvField::Structure(s) = &present else {
        panic!("not a structure: {present:?}");
    };
    assert_eq!(
        s.get_field("value"),
        Some(&PvField::Scalar(ScalarValue::Double(4.5)))
    );
    assert_eq!(marked.iter().collect::<Vec<_>>(), vec![1]);
    {
        let get = session.get();
        tokio::pin!(get);
        let sent = tokio::select! {
            r = get.as_mut() => panic!("the readback took a reply still held: {r:?}"),
            sent = next(&mut seen) => sent,
        };
        assert_eq!(sent, Seen::PutGet { ioid });
    }
    replies.add_permits(2);
    session.put(&value(1.0, 0), &bits(&[1])).await.unwrap();
    assert_eq!(
        next(&mut seen).await,
        Seen::PutExec {
            ioid,
            changed: vec![1],
            value: 1.0f64.to_le_bytes().to_vec(),
        }
    );
    drop(session);
    assert_eq!(next(&mut seen).await, Seen::Destroy { ioid });
    drop(client);
}

/// A readback answered with only the changes since the last one returns the
/// complete value. The changes a dropped call's reply carried are marked in
/// the next, once.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_readback_fills_what_its_reply_left_out() {
    let (addr, mut seen, replies) = spawn_held_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    replies.add_permits(1);
    let got = session.get().await.unwrap();
    assert_eq!(got, (value(4.5, 0), bits(&[1])));
    assert!(matches!(next(&mut seen).await, Seen::PutInit { .. }));
    assert!(matches!(next(&mut seen).await, Seen::PutGet { .. }));
    {
        let get = session.get();
        tokio::pin!(get);
        tokio::select! {
            r = get.as_mut() => panic!("the readback took a reply still held: {r:?}"),
            sent = next(&mut seen) => assert!(matches!(sent, Seen::PutGet { .. })),
        }
    }
    replies.add_permits(3);
    let got = session.get().await.unwrap();
    assert_eq!(got, (value(4.5, 2), bits(&[3])));
    let got = session.get().await.unwrap();
    assert_eq!(got, (value(4.5, 2), bits(&[])));
}

/// A put that marks only `alarm.severity` sends that bit and that leaf.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_non_value_leaf_goes_out_alone() {
    let (addr, mut seen) = spawn_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    session.put(&value(9.0, 2), &bits(&[3])).await.unwrap();

    let Seen::PutInit { ioid, .. } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    assert_eq!(
        next(&mut seen).await,
        Seen::PutExec {
            ioid,
            changed: vec![3],
            value: 2i32.to_le_bytes().to_vec(),
        }
    );
    drop(session);
    drop(client);
}

/// A value that does not convert into the op's type goes nowhere, where it
/// went out as 0.0, as pvxs `copyIn` throws `NoConvert` for it
/// (`data.cpp:442-463`); the session stays open for the next put.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_value_that_does_not_convert_is_not_sent() {
    let (addr, mut seen) = spawn_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let PvField::Structure(mut text) = value(0.0, 0) else {
        unreachable!()
    };
    text.fields[0].1 = PvField::Scalar(ScalarValue::String("abc".into()));
    let got = session.put(&PvField::Structure(text), &bits(&[1])).await;
    assert!(
        matches!(got, Err(PutError::FixValue(PvaError::InvalidValue(_)))),
        "{got:?}"
    );
    session.put(&value(2.0, 0), &bits(&[1])).await.unwrap();

    let Seen::PutInit { ioid, .. } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    assert_eq!(
        next(&mut seen).await,
        Seen::PutExec {
            ioid,
            changed: vec![1],
            value: 2.0f64.to_le_bytes().to_vec(),
        }
    );
    drop(session);
    drop(client);
}

/// A circuit lost before a put's completion answers `Disconnected`, as a
/// put that went out: it may have been applied.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_lost_circuit_answers_disconnected() {
    let (addr, _seen) = spawn_server(Exec::Close).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let got = tokio::time::timeout(FACT_BUDGET, session.put(&value(1.0, 0), &bits(&[1])))
        .await
        .expect("the put hung on a closed circuit");
    assert!(
        matches!(got, Err(PutError::Sent(PvaError::Disconnected))),
        "{got:?}"
    );
    drop(client);
}

/// A refused put went out.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_refused_put_was_sent() {
    let (addr, _seen) = spawn_server(Exec::RefuseFirst).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let got = session.put(&value(1.0, 0), &bits(&[1])).await;
    assert!(
        matches!(&got, Err(PutError::Sent(PvaError::RemoteError(s))) if s.message() == Some(REFUSAL)),
        "{got:?}"
    );
    drop(client);
}

/// A put on a session whose channel ended sends nothing and says so, so
/// the caller can carry it on a reopened session without writing twice.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_after_its_channel_ended_is_not_sent() {
    let (addr, mut seen) = spawn_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let Seen::PutInit { .. } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    client
        .cache_clear_action("PS:PV", CacheAction::Disconnect)
        .await;
    let got = session.put(&value(1.0, 0), &bits(&[1])).await;
    assert!(
        matches!(got, Err(PutError::NotSent(PvaError::Disconnected))),
        "{got:?}"
    );
    drop(session);

    let mut again = client.pvput_open("PS:PV", None).await.unwrap();
    again.put(&value(2.0, 0), &bits(&[1])).await.unwrap();
    let ioid = loop {
        match next(&mut seen).await {
            Seen::Destroy { .. } => continue,
            Seen::PutInit { ioid, .. } => break ioid,
            other => panic!("the unsent put reached the server: {other:?}"),
        }
    };
    assert_eq!(
        next(&mut seen).await,
        Seen::PutExec {
            ioid,
            changed: vec![1],
            value: 2.0f64.to_le_bytes().to_vec(),
        }
    );
    drop(again);
    drop(client);
}

/// An open session and an uncommitted two-phase put hold their channel, as
/// a pvxs op holds `chan` (`clientimpl.h:50`): two cache sweeps, which
/// collect a channel nothing holds, leave both usable.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_held_put_keeps_its_channel_through_cache_sweeps() {
    let (addr, _seen) = spawn_server(Exec::Answer).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let begun = client.pvput_begin("PS:PV", None, false).await.unwrap();
    for _ in 0..2 {
        client.cache_clear("PS:PV").await;
    }
    session.put(&value(1.0, 0), &bits(&[1])).await.unwrap();
    begun.commit(&value(2.0, 0), &bits(&[1])).await.unwrap();
    drop(session);
    drop(client);
}

/// A put whose future was dropped after its DATA went out leaves its
/// completion — here a refusal — to the next put, which reads past it to
/// its own.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_dropped_put_does_not_answer_the_next() {
    let (addr, mut seen, replies) = spawn_held_server(Exec::RefuseFirst).await;
    let client = client(addr);
    let mut session = client.pvput_open("PS:PV", None).await.unwrap();
    let Seen::PutInit { ioid, .. } = next(&mut seen).await else {
        panic!("expected the PUT INIT first");
    };
    let exec = |v: f64| Seen::PutExec {
        ioid,
        changed: vec![1],
        value: v.to_le_bytes().to_vec(),
    };
    let (first, mark) = (value(1.0, 0), bits(&[1]));
    {
        let put = session.put(&first, &mark);
        tokio::pin!(put);
        let sent = tokio::select! {
            r = put.as_mut() => panic!("the put took a reply still held: {r:?}"),
            sent = next(&mut seen) => sent,
        };
        assert_eq!(sent, exec(1.0));
    }
    replies.add_permits(2);
    session.put(&value(2.0, 0), &bits(&[1])).await.unwrap();
    assert_eq!(next(&mut seen).await, exec(2.0));
    drop(session);
    assert_eq!(next(&mut seen).await, Seen::Destroy { ioid });
    drop(client);
}

async fn futures_poll_once<F: std::future::Future + Unpin>(f: F) -> Option<F::Output> {
    let mut f = f;
    std::future::poll_fn(|cx| {
        std::task::Poll::Ready(match std::pin::Pin::new(&mut f).poll(cx) {
            std::task::Poll::Ready(v) => Some(v),
            std::task::Poll::Pending => None,
        })
    })
    .await
}

/// A put dropped after its reply arrived, while the reply still waited for
/// the monitor callback ahead of it, leaves the next put nothing to wait for.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_put_dropped_while_its_reply_settles_does_not_stall_the_next() {
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};

    use epics_pva_rs::nt::NTScalar;
    use epics_pva_rs::pvdata::encode::default_value_for;
    use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};

    const PV: &str = "PS:SETTLE";
    const LATER: &str = "PS:SETTLE:LATER";
    let desc = NTScalar::new(ScalarType::Double).build();
    let source = SharedSource::new();
    for name in [PV, LATER] {
        let pv = SharedPV::build_mailbox();
        pv.open(desc.clone(), default_value_for(&desc))
            .expect("open");
        source.add(name, pv);
    }
    let server = PvaServer::isolated(Arc::new(source)).expect("isolated server");
    let client = client_of(&server);
    let with_value = |x: f64| {
        let mut v = default_value_for(&desc);
        if let PvField::Structure(s) = &mut v {
            s.set("value", PvField::Scalar(ScalarValue::Double(x)));
        }
        v
    };

    // The callback for the put's update blocks until `release` sends.
    let (release, released) = std::sync::mpsc::channel::<()>();
    let entered = Arc::new(AtomicUsize::new(0));
    let e = entered.clone();
    let _monitor = client
        .pvmonitor_handle(
            PV,
            move |_, _| {
                if e.fetch_add(1, Ordering::SeqCst) == 1 {
                    // A tokio monitor callback runs on a runtime worker, where a plain wait can leave the I/O driver unturned.
                    let _ = tokio::task::block_in_place(|| released.recv());
                }
            },
            |_| {},
        )
        .await
        .expect("subscribe");
    let until_entered = |n: usize| {
        let entered = entered.clone();
        async move {
            tokio::time::timeout(FACT_BUDGET, async {
                while entered.load(Ordering::SeqCst) < n {
                    tokio::time::sleep(std::time::Duration::from_millis(5)).await;
                }
            })
            .await
            .expect("monitor callback not entered");
        }
    };
    until_entered(1).await;

    let mut session = client.pvput_open(PV, None).await.unwrap();
    {
        let first = with_value(1.5);
        let mark = bits(&[1]);
        let put = session.put(&first, &mark);
        tokio::pin!(put);
        tokio::select! {
            r = put.as_mut() => panic!("the put resolved past a held callback: {r:?}"),
            () = until_entered(2) => {}
        }
        // The server answers a channel created now after the put it already
        // ran, and no callback holds that answer back: once the channel
        // connects, the put's reply waits on its op, and one poll takes it.
        // The connect is read off the report: an `on_connect` would run on
        // this client's callback thread, behind the held callback.
        let _later = client.connect(LATER).exec().await.expect("connect");
        let connected = async {
            while client.report_zeroed(false).channels_active < 2 {
                tokio::time::sleep(std::time::Duration::from_millis(5)).await;
            }
        };
        tokio::select! {
            r = put.as_mut() => panic!("the put resolved past a held callback: {r:?}"),
            r = tokio::time::timeout(FACT_BUDGET, connected) => {
                r.expect("the later channel never connected");
            }
        }
        assert!(
            futures_poll_once(put.as_mut()).await.is_none(),
            "the put resolved past a held callback"
        );
    }
    release.send(()).unwrap();
    tokio::time::timeout(FACT_BUDGET, session.put(&with_value(2.5), &bits(&[1])))
        .await
        .expect("the next put waited for a reply already taken")
        .expect("put");
    drop(session);
    drop(client);
}

/// Serves a PV that is written and never read, and hands on what each PUT
/// gave it.
struct WriteOnly(FieldDesc, mpsc::UnboundedSender<PvField>);

impl epics_pva_rs::server_native::ChannelSource for WriteOnly {
    fn list_pvs(&self) -> Vec<epics_base_rs::types::RecordName> {
        vec!["PS:WRITEONLY".into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == b"PS:WRITEONLY"
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(self.0.clone())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(
        &self,
        _: &[u8],
        value: PvField,
    ) -> Result<(), epics_pva_rs::server_native::source::OpError> {
        let _ = self.1.send(value);
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(
        &self,
        _: &[u8],
    ) -> Option<epics_pva_rs::server_native::MonitorStream<PvField>> {
        None
    }
}

/// A source with no value to read is given the fields a put sent and no
/// others: neither a default nor what the put before it on the same op sent.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_to_a_source_without_a_value_carries_nothing_of_the_put_before() {
    let (tx, mut puts) = mpsc::unbounded_channel();
    let server = epics_pva_rs::server_native::PvaServer::isolated(std::sync::Arc::new(WriteOnly(
        desc(),
        tx,
    )))
    .expect("isolated server");
    let client = client_of(&server);
    let mut session = client.pvput_open("PS:WRITEONLY", None).await.unwrap();

    let given = |fields: Vec<(String, PvField)>| {
        Some(PvField::Structure(PvStructure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields,
        }))
    };
    let double = PvField::Scalar(ScalarValue::Double(7.0));
    let mut severity = PvStructure::new("alarm_t");
    severity.set("severity", PvField::Scalar(ScalarValue::Int(3)));
    let severity = PvField::Structure(severity);

    session.put(&value(7.0, 3), &bits(&[1])).await.unwrap();
    assert_eq!(puts.recv().await, given(vec![("value".into(), double)]));
    session.put(&value(9.0, 3), &bits(&[3])).await.unwrap();
    assert_eq!(puts.recv().await, given(vec![("alarm".into(), severity)]));
    session.put(&value(9.0, 4), &bits(&[])).await.unwrap();
    assert_eq!(puts.recv().await, given(vec![]));
    session.put(&value(9.0, 4), &bits(&[0])).await.unwrap();
    assert_eq!(puts.recv().await, Some(value(9.0, 4)));
}

/// Two members of one name are told apart by their order, also when only the
/// second was sent.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_of_the_second_of_two_equal_names_is_not_the_first_s() {
    let int = |x| PvField::Scalar(ScalarValue::Int(x));
    let twice = |a, b| {
        PvField::Structure(PvStructure {
            struct_id: String::new(),
            fields: vec![("x".into(), a), ("x".into(), b)],
        })
    };
    let member = || ("x".into(), FieldDesc::Scalar(ScalarType::Int));
    let desc = FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![member(), member()].into(),
    };
    let (tx, mut puts) = mpsc::unbounded_channel();
    let server =
        epics_pva_rs::server_native::PvaServer::isolated(std::sync::Arc::new(WriteOnly(desc, tx)))
            .expect("isolated server");
    let client = client_of(&server);
    let mut session = client.pvput_open("PS:WRITEONLY", None).await.unwrap();

    session
        .put(&twice(int(1), int(2)), &bits(&[2]))
        .await
        .unwrap();
    assert_eq!(puts.recv().await, Some(twice(PvField::Null, int(2))));
}
