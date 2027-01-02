//! An op whose INIT the server has not answered is ended by one
//! DESTROY_REQUEST, whatever its kind and however its caller leaves it.
//!
//! pvxs's client sends none before the answer (`clientget.cpp:201-203`,
//! `clientmon.cpp:317-318`), and the server keeps the op until the channel
//! closes. Its server takes one at any stage (`serverconn.cpp:297-321`).
//!
//! The scripted server answers no op by itself: it records what the client
//! sends and writes what the test hands it.

// RTEMS-EXEC-MODEL-ALLOW(5): checked - these run under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::future::Future;
use std::pin::Pin;

use epics_base_rs::runtime::sync::mpsc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

use epics_pva_rs::client_native::context::{PvaClient, PvaClientBuilder};
use epics_pva_rs::client_native::ops_v2::{
    MonitorConnEvent, MonitorEventMask, MonitorTermination, SubscriptionHandle,
};
use epics_pva_rs::proto::{
    BitSet, ByteOrder, Command, ControlCommand, PvaHeader, Status, WriteExt, encode_size_into,
    encode_string_into,
};
use epics_pva_rs::pvdata::encode::{encode_pv_field_with_bitset, encode_type_desc};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use fact_budget::FACT_BUDGET;

pub(crate) const ORDER: ByteOrder = ByteOrder::Little;
/// The SID of [`PV`]'s channel, on every circuit.
pub(crate) const SID: u32 = 42;
/// Every other channel's.
const OTHER_SID: u32 = 43;
/// The SID of [`barrier`]'s channel, which no client channel waits for.
const BARRIER_SID: u32 = 0xB0;
pub(crate) const PV: &str = "UNANSWERED:PV";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Seen {
    Circuit,
    Init { cmd: u8, ioid: u32 },
    Exec { ioid: u32 },
    Destroy { sid: u32, ioid: u32 },
    Barrier,
}

pub(crate) enum Poke {
    Send(Vec<u8>),
    /// Reads nothing more, or reads on.
    Read(bool),
    CloseCircuit,
}

pub(crate) fn app_frame(cmd: Command, payload: Vec<u8>) -> Vec<u8> {
    let mut out = Vec::new();
    PvaHeader::application(true, ORDER, cmd.code(), payload.len() as u32).write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

fn u32_at(p: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(p[at..at + 4].try_into().unwrap())
}

fn create_channel(cid: u32, sid: u32) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(cid, ORDER);
    p.put_u32(sid, ORDER);
    Status::ok().write_into(ORDER, &mut p);
    app_frame(Command::CreateChannel, p)
}

/// A CREATE_CHANNEL reply for a CID no channel waits for, which the client
/// answers with DESTROY_CHANNEL behind every frame it queued before.
fn barrier() -> Poke {
    Poke::Send(create_channel(u32::MAX - 1, BARRIER_SID))
}

/// Serves one circuit until the client or a [`Poke::CloseCircuit`] ends it.
async fn serve_conn(
    mut sock: tokio::net::TcpStream,
    pokes: &mut mpsc::UnboundedReceiver<Poke>,
    seen: &mpsc::UnboundedSender<Seen>,
) -> std::io::Result<()> {
    let _ = seen.send(Seen::Circuit);
    let mut hello = Vec::new();
    PvaHeader::control(true, ORDER, ControlCommand::SetByteOrder.code(), 0).write_into(&mut hello);
    let mut p = Vec::new();
    p.put_u32(0x10000, ORDER);
    p.put_u16(32_767, ORDER);
    encode_size_into(1, ORDER, &mut p);
    encode_string_into("anonymous", ORDER, &mut p);
    hello.extend_from_slice(&app_frame(Command::ConnectionValidation, p));
    sock.write_all(&hello).await?;

    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    let mut reads = true;
    loop {
        let got = tokio::select! {
            got = sock.read(&mut chunk), if reads => got?,
            Some(poke) = pokes.recv() => match poke {
                Poke::Send(out) => {
                    sock.write_all(&out).await?;
                    continue;
                }
                Poke::Read(on) => {
                    reads = on;
                    continue;
                }
                Poke::CloseCircuit => return Ok(()),
            },
        };
        if got == 0 {
            return Ok(());
        }
        buf.extend_from_slice(&chunk[..got]);
        while buf.len() >= 8 {
            if buf[2] & 0x01 != 0 {
                buf.drain(..8);
                continue;
            }
            let len = u32_at(&buf, 4) as usize;
            if buf.len() < 8 + len {
                break;
            }
            let cmd = buf[3];
            let payload = buf[8..8 + len].to_vec();
            buf.drain(..8 + len);

            if cmd == Command::ConnectionValidation.code() {
                sock.write_all(&app_frame(Command::ConnectionValidated, vec![0xFF]))
                    .await?;
            } else if cmd == Command::CreateChannel.code() {
                let sid = if payload.ends_with(PV.as_bytes()) {
                    SID
                } else {
                    OTHER_SID
                };
                sock.write_all(&create_channel(u32_at(&payload, 2), sid))
                    .await?;
            } else if cmd == Command::DestroyChannel.code() && u32_at(&payload, 0) == BARRIER_SID {
                let _ = seen.send(Seen::Barrier);
            } else if cmd == Command::DestroyRequest.code() {
                let _ = seen.send(Seen::Destroy {
                    sid: u32_at(&payload, 0),
                    ioid: u32_at(&payload, 4),
                });
            } else if [Command::Get, Command::Put, Command::Rpc, Command::Monitor]
                .iter()
                .any(|c| c.code() == cmd)
            {
                let ioid = u32_at(&payload, 4);
                let _ = seen.send(if payload[8] & 0x08 != 0 {
                    Seen::Init { cmd, ioid }
                } else {
                    Seen::Exec { ioid }
                });
            } else if cmd == Command::GetField.code() {
                let ioid = u32_at(&payload, 4);
                let _ = seen.send(Seen::Init { cmd, ioid });
            }
        }
    }
}

pub(crate) struct Rig {
    pub(crate) client: PvaClient,
    pub(crate) addr: std::net::SocketAddr,
    seen: mpsc::UnboundedReceiver<Seen>,
    pokes: mpsc::UnboundedSender<Poke>,
}

impl Rig {
    pub(crate) async fn start() -> Self {
        Self::start_with(|builder| builder).await
    }

    pub(crate) async fn start_with(
        configure: impl FnOnce(PvaClientBuilder) -> PvaClientBuilder,
    ) -> Self {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0")
            .await
            .expect("bind scripted server");
        let addr = listener.local_addr().expect("scripted server addr");
        let (seen_tx, seen) = mpsc::unbounded_channel();
        let (pokes, mut poked) = mpsc::unbounded_channel();
        tokio::spawn(async move {
            while let Ok((sock, _)) = listener.accept().await {
                let _ = serve_conn(sock, &mut poked, &seen_tx).await;
            }
        });
        let client = configure(PvaClient::builder().server_addr(addr).timeout(FACT_BUDGET)).build();
        Self {
            client,
            addr,
            seen,
            pokes,
        }
    }

    pub(crate) fn poke(&self, poke: Poke) {
        assert!(self.pokes.send(poke).is_ok(), "the server stopped");
    }

    /// Ends the circuit of the connected [`PV`] and waits until the client
    /// has seen it end.
    pub(crate) async fn lose_circuit(&self) {
        let (lost, mut on_lost) = mpsc::unbounded_channel();
        let _watch = self
            .client
            .connect(PV)
            .on_disconnect(move || {
                let _ = lost.send(());
            })
            .exec()
            .await
            .expect("watch the channel");
        self.poke(Poke::CloseCircuit);
        tokio::time::timeout(FACT_BUDGET, on_lost.recv())
            .await
            .expect("the client never saw its circuit end");
    }

    pub(crate) async fn next(&mut self, what: &str) -> Seen {
        tokio::time::timeout(FACT_BUDGET, self.seen.recv())
            .await
            .unwrap_or_else(|_| panic!("{what}: the server saw nothing more"))
            .expect("the server stopped")
    }

    /// The ioid of the next op, whose request is the next frame.
    pub(crate) async fn opened(&mut self, what: &str, cmd: Command) -> u32 {
        loop {
            match self.next(what).await {
                Seen::Circuit => {}
                Seen::Init { cmd: c, ioid } if c == cmd.code() => return ioid,
                other => panic!("{what}: expected an INIT of {cmd:?}: {other:?}"),
            }
        }
    }

    /// Asserts that the client's next frame is the one DESTROY_REQUEST for
    /// `ioid`.
    pub(crate) async fn assert_destroyed_once(&mut self, what: &str, ioid: u32) {
        assert_eq!(
            self.next(what).await,
            Seen::Destroy { sid: SID, ioid },
            "{what}: the unanswered op {ioid:#x} is not ended by its DESTROY_REQUEST"
        );
        self.assert_quiet(what).await;
    }

    /// Asserts that the client has queued no frame the server has not
    /// recorded.
    pub(crate) async fn assert_quiet(&mut self, what: &str) {
        self.poke(barrier());
        assert_eq!(self.next(what).await, Seen::Barrier, "{what}");
    }

    /// What the client sent before it had routed every frame poked so far.
    pub(crate) async fn until_quiet(&mut self, what: &str) -> Vec<Seen> {
        self.poke(barrier());
        let mut seen = Vec::new();
        loop {
            match self.next(what).await {
                Seen::Barrier => return seen,
                frame => seen.push(frame),
            }
        }
    }
}

type Op<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

pub(crate) fn nt_value(value: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(value)));
    PvField::Structure(s)
}

pub(crate) fn pv_type() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

/// Every client op that opens an ioid and is a future of its caller.
fn op_futures(client: &PvaClient) -> Vec<(&'static str, Command, Op<'_>)> {
    vec![
        (
            "pvget",
            Command::Get,
            Box::pin(async { drop(client.pvget(PV).await) }) as Op<'_>,
        ),
        (
            "pvget_many",
            Command::Get,
            Box::pin(async { drop(client.pvget_many(&[PV]).await) }),
        ),
        (
            "pvput",
            Command::Put,
            Box::pin(async { drop(client.pvput(PV, "1").await) }),
        ),
        (
            "pvput_begin",
            Command::Put,
            Box::pin(async { drop(client.pvput_begin(PV, None, false).await) }),
        ),
        (
            "pvput_open",
            Command::Put,
            Box::pin(async { drop(client.pvput_open(PV, None).await) }),
        ),
        (
            "pvrpc_null",
            Command::Rpc,
            Box::pin(async { drop(client.pvrpc_null(PV).await) }),
        ),
        (
            "pvmonitor_events",
            Command::Monitor,
            Box::pin(async {
                drop(
                    client
                        .pvmonitor_events(PV, None, MonitorEventMask::default(), |_| {})
                        .await,
                )
            }),
        ),
        (
            "pvinfo",
            Command::GetField,
            Box::pin(async { drop(client.pvinfo(PV).await) }),
        ),
    ]
}

/// Runs `op` until the server has its INIT, and returns its ioid.
async fn until_opened(rig: &mut Rig, what: &str, cmd: Command, op: &mut Op<'_>) -> u32 {
    tokio::select! {
        ioid = rig.opened(what, cmd) => ioid,
        () = op => panic!("{what}: the unanswered op ended"),
    }
}

async fn monitor_handle(
    client: &PvaClient,
    on_conn: impl FnMut(MonitorConnEvent) + Send + 'static,
) -> SubscriptionHandle {
    client
        .pvmonitor_handle(PV, |_, _| {}, on_conn)
        .await
        .expect("subscribe")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_dropped_op_is_destroyed() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    for (what, cmd, mut op) in op_futures(&client) {
        let ioid = until_opened(&mut rig, what, cmd, &mut op).await;
        drop(op);
        rig.assert_destroyed_once(what, ioid).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_stopped_or_dropped_monitor_handle_is_destroyed() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    for what in ["stop", "stop_sync", "drop"] {
        let handle = monitor_handle(&client, |_| {}).await;
        let ioid = rig.opened(what, Command::Monitor).await;
        match what {
            "stop" => handle.stop(),
            "stop_sync" => handle.stop_sync().await,
            _ => drop(handle),
        }
        rig.assert_destroyed_once(what, ioid).await;
    }
}

/// A monitor stopped after its channel connected and before its INIT went
/// out has told the server nothing, and takes nothing back.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_monitor_stopped_before_its_init_sends_nothing() {
    let mut rig = Rig::start().await;
    let (connected, on_connected) = std::sync::mpsc::channel();
    let (release, held) = std::sync::mpsc::channel::<()>();
    let handle = monitor_handle(&rig.client, move |ev| {
        if matches!(ev, MonitorConnEvent::Connected { .. }) {
            let _ = connected.send(());
            let _ = held.recv();
        }
    })
    .await;
    tokio::task::spawn_blocking(move || on_connected.recv_timeout(FACT_BUDGET))
        .await
        .unwrap()
        .expect("the monitor never connected");
    handle.stop();
    drop(release);
    let ended = tokio::time::timeout(FACT_BUDGET, handle.wait_terminal())
        .await
        .expect("the stopped monitor never ended");
    assert!(matches!(ended, MonitorTermination::Ended), "{ended:?}");
    assert_eq!(rig.next("connect").await, Seen::Circuit);
    rig.assert_quiet("stopped before its INIT").await;
}

/// The reply to an op already destroyed is dropped: the circuit stays, the
/// type it defined is known to the next op, and that op has another ioid.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_late_reply_to_a_destroyed_op_is_dropped() {
    let mut rig = Rig::start().await;
    let client = rig.client.clone();
    let mut late = Vec::new();
    let mut type_id = 0u16;
    for (what, cmd, mut op) in op_futures(&client) {
        let ioid = until_opened(&mut rig, what, cmd, &mut op).await;
        drop(op);
        rig.assert_destroyed_once(what, ioid).await;

        type_id += 1;
        let mut define = vec![0xFD];
        define.put_u16(type_id, ORDER);
        encode_type_desc(&pv_type(), ORDER, &mut define);
        let mut again = vec![0xFE];
        again.put_u16(type_id, ORDER);

        let mut p = Vec::new();
        p.put_u32(ioid, ORDER);
        if cmd != Command::GetField {
            p.put_u8(0x08);
        }
        Status::ok().write_into(ORDER, &mut p);
        // An RPC's INIT reply carries no type.
        let next_type = if cmd == Command::Rpc {
            &define
        } else {
            p.extend_from_slice(&define);
            &again
        };
        rig.poke(Poke::Send(app_frame(cmd, p)));
        if cmd == Command::Monitor {
            let mut p = Vec::new();
            p.put_u32(ioid, ORDER);
            p.put_u8(0x00);
            p.extend_from_slice(&marked_value(1.0));
            p.extend_from_slice(&BitSet::new().encode(ORDER));
            rig.poke(Poke::Send(app_frame(cmd, p)));
        }

        let mut get = Box::pin(client.pvget_fields(PV, &["value"]));
        let next = tokio::select! {
            next = rig.opened(what, Command::Get) => next,
            got = &mut get => panic!("{what}: the unanswered GET ended: {got:?}"),
        };
        late.push(ioid);
        assert!(!late.contains(&next), "{what}: {next:#x} is used again");
        let mut p = Vec::new();
        p.put_u32(next, ORDER);
        p.put_u8(0x08);
        Status::ok().write_into(ORDER, &mut p);
        p.extend_from_slice(next_type);
        rig.poke(Poke::Send(app_frame(Command::Get, p)));
        tokio::select! {
            exec = rig.next(what) => assert_eq!(exec, Seen::Exec { ioid: next }, "{what}"),
            got = &mut get => panic!("{what}: the next GET lost its type: {got:?}"),
        }
        let mut p = Vec::new();
        p.put_u32(next, ORDER);
        p.put_u8(0x00);
        Status::error("not kept").write_into(ORDER, &mut p);
        rig.poke(Poke::Send(app_frame(Command::Get, p)));
        let got = tokio::time::timeout(FACT_BUDGET, get)
            .await
            .expect("the next GET timed out");
        assert!(got.is_err(), "{what}: {got:?}");
        rig.assert_destroyed_once(what, next).await;
        late.push(next);
    }
}

pub(crate) fn marked_value(value: f64) -> Vec<u8> {
    let mut changed = BitSet::new();
    changed.set(1);
    let mut body = changed.encode(ORDER);
    encode_pv_field_with_bitset(&nt_value(value), &pv_type(), &changed, 0, ORDER, &mut body)
        .unwrap();
    body
}

/// An op whose channel or circuit ended before the answer is gone from the
/// server with it, so only the one it runs again as is destroyed.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_op_that_lost_its_channel_is_not_destroyed() {
    let mut destroy_channel = Vec::new();
    destroy_channel.put_u32(SID, ORDER);
    destroy_channel.put_u32(1, ORDER);
    let destroy_channel = app_frame(Command::DestroyChannel, destroy_channel);
    for circuit_too in [false, true] {
        let mut rig = Rig::start().await;
        let client = rig.client.clone();
        let mut ops = op_futures(&client);
        if circuit_too {
            // One kind: each waits out the reconnect holdoff.
            ops.retain(|(what, ..)| *what == "pvmonitor_events");
        }
        for (what, cmd, mut op) in ops {
            until_opened(&mut rig, what, cmd, &mut op).await;
            rig.poke(if circuit_too {
                Poke::CloseCircuit
            } else {
                Poke::Send(destroy_channel.clone())
            });
            let again = until_opened(&mut rig, what, cmd, &mut op).await;
            drop(op);
            rig.assert_destroyed_once(what, again).await;
        }
    }
}
