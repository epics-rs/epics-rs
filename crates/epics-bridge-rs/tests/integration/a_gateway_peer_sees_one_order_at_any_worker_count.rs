//! What a downstream peer reads from the gateway, when its upstream or its
//! policy acts in the middle of one of its operations, is the same sequence
//! at 1 and at 4 runtime workers.
//!
//! Each case opens one op through the gateway on a fresh upstream PV, has
//! the scripted upstream (or the gateway's ACF) act from a runtime task, and
//! records the raw frames the gateway writes to the peer up to an ECHO the
//! peer sends once the case's last frame arrived. A peer's DESTROY_REQUEST
//! is answered (its ECHO back) before the upstream acts. Every run of a case, at
//! either worker count, must record the case's one sequence.

#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::collections::{BTreeMap, HashMap};
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::access_security::parse_acf;
use epics_base_rs::types::RecordName;
use epics_bridge_rs::pva_gateway::{GatewayChannelSource, PvaGateway};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{ByteOrder, Command, PvaHeader, WriteExt, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorStream, OpError, PvaServer,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::{mpsc, oneshot};

const RUNS: usize = 10;

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn value(v: f64) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(v))));
    PvField::Structure(s)
}

/// What the upstream holds for one PV.
#[derive(Default)]
struct Held {
    /// The channels the gateway opened: the one it holds for its peers, then
    /// the one of a put's own client.
    channels: Vec<ChannelControl>,
    monitor: Option<mpsc::Sender<PvField>>,
    put: Option<oneshot::Sender<()>>,
    get: Option<oneshot::Sender<()>>,
    hold_get: bool,
}

/// The upstream: every PV under `GWO:`, each with its own [`Held`].
#[derive(Clone, Default)]
struct Upstream(Arc<Mutex<HashMap<Vec<u8>, Held>>>);

impl Upstream {
    fn with<R>(&self, pv: &str, f: impl FnOnce(&mut Held) -> R) -> R {
        let mut map = self.0.lock().unwrap_or_else(|e| e.into_inner());
        f(map.entry(pv.as_bytes().to_vec()).or_default())
    }
}

impl ChannelSource for Upstream {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        name.starts_with(b"GWO:")
    }

    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }

    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        let pv = String::from_utf8_lossy(name).into_owned();
        let gate = self.with(&pv, |held| {
            held.hold_get.then(|| {
                let (tx, rx) = oneshot::channel();
                held.get = Some(tx);
                rx
            })
        });
        if let Some(gate) = gate {
            gate.await.ok()?;
        }
        Some(value(1.0))
    }

    async fn put_value(&self, name: &[u8], _: PvField) -> Result<(), OpError> {
        let pv = String::from_utf8_lossy(name).into_owned();
        let (tx, rx) = oneshot::channel();
        self.with(&pv, |held| held.put = Some(tx));
        rx.await.map_err(|_| OpError::failed("put abandoned"))
    }

    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }

    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        let pv = String::from_utf8_lossy(name).into_owned();
        let (tx, rx) = mpsc::channel(16);
        tx.try_send(value(1.0)).expect("seed");
        self.with(&pv, |held| held.monitor = Some(tx));
        Some(rx.into())
    }

    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        let pv = String::from_utf8_lossy(name).into_owned();
        self.with(&pv, |held| held.channels.push(channel.clone()));
    }
}

/// One frame the peer read on its channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Seen {
    Update,
    Finish,
    PutDone,
    PutFailed,
    GetDone,
    GetFailed,
    Destroyed,
    Echo,
}

/// A raw PVA peer of the gateway on one channel.
struct Wire {
    sock: TcpStream,
    codec: PvaCodec,
    buf: Vec<u8>,
    sid: u32,
}

impl Wire {
    fn connect(addr: SocketAddr, pv: &str) -> Self {
        let sock = TcpStream::connect(addr).expect("connect");
        // not-a-wait: the poll interval of `next`, which its deadline bounds.
        sock.set_read_timeout(Some(Duration::from_millis(20)))
            .expect("read timeout");
        let mut wire = Self {
            sock,
            codec: PvaCodec::new(),
            buf: Vec::new(),
            sid: 0,
        };
        wire.expect(Command::ConnectionValidation.code());
        let mut p = Vec::new();
        p.put_u32(0x10000, ByteOrder::Little);
        p.put_u16(32_767, ByteOrder::Little);
        p.put_u16(0, ByteOrder::Little);
        encode_string_into("anonymous", ByteOrder::Little, &mut p);
        p.put_u8(0xFF);
        wire.send_app(Command::ConnectionValidation.code(), p);
        wire.expect(Command::ConnectionValidated.code());
        let create = wire.codec.build_create_channel(1, pv);
        wire.send(&create);
        let reply = wire.expect(Command::CreateChannel.code());
        wire.sid = u32::from_le_bytes(reply[4..8].try_into().expect("sid"));
        wire
    }

    fn send(&mut self, frame: &[u8]) {
        self.sock.write_all(frame).expect("write");
    }

    fn send_app(&mut self, cmd: u8, payload: Vec<u8>) {
        let mut out = Vec::new();
        PvaHeader::application(false, ByteOrder::Little, cmd, payload.len() as u32)
            .write_into(&mut out);
        out.extend_from_slice(&payload);
        self.send(&out);
    }

    fn next(&mut self, deadline: Instant) -> Option<(u8, Vec<u8>)> {
        loop {
            if self.buf.len() >= 8 {
                let len = u32::from_le_bytes(self.buf[4..8].try_into().expect("len")) as usize;
                if self.buf.len() >= 8 + len {
                    let (flags, cmd) = (self.buf[2], self.buf[3]);
                    let payload = self.buf[8..8 + len].to_vec();
                    self.buf.drain(..8 + len);
                    if flags & 0x01 != 0 {
                        continue;
                    }
                    return Some((cmd, payload));
                }
            }
            if Instant::now() >= deadline {
                return None;
            }
            let mut chunk = [0u8; 4096];
            match self.sock.read(&mut chunk) {
                Ok(0) => return None,
                Ok(n) => self.buf.extend_from_slice(&chunk[..n]),
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) => {}
                Err(_) => return None,
            }
        }
    }

    fn expect(&mut self, cmd: u8) -> Vec<u8> {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            let (got, payload) = self.next(deadline).expect("frame before the deadline");
            if got == cmd {
                return payload;
            }
        }
    }

    fn open_monitor(&mut self) {
        let req = epics_pva_rs::pv_request::build_pv_request(false);
        let init = self.codec.build_monitor_init(self.sid, 1, &req, None);
        self.send(&init);
        self.expect(Command::Monitor.code());
        let start = self.codec.build_monitor_start(self.sid, 1);
        self.send(&start);
        self.expect(Command::Monitor.code());
    }

    fn start_put(&mut self) {
        let req = epics_pva_rs::pv_request::build_pv_request(false);
        let init = self.codec.build_put_init(self.sid, 2, &req);
        self.send(&init);
        self.expect(Command::Put.code());
        let mut body = vec![0x01, 0x02];
        body.extend_from_slice(&2.0f64.to_le_bytes());
        let put = self.codec.build_put(self.sid, 2, &body);
        self.send(&put);
    }

    fn start_get(&mut self) {
        let req = epics_pva_rs::pv_request::build_pv_request(false);
        let init = self.codec.build_get_init(self.sid, 3, &req);
        self.send(&init);
        self.expect(Command::Get.code());
        let get = self.codec.build_get(self.sid, 3);
        self.send(&get);
    }

    /// `frame`, then an ECHO whose reply marks what the gateway wrote after
    /// it.
    fn send_then_echo(&mut self, mut frame: Vec<u8>) {
        PvaHeader::application(false, ByteOrder::Little, Command::Echo.code(), 0)
            .write_into(&mut frame);
        self.send(&frame);
    }

    /// The next event on the channel. An update counts only with the value
    /// the upstream posts during the case: the PV's first value may reach
    /// the peer twice, from the gateway's cache and from the upstream.
    fn seen(&mut self, deadline: Instant) -> Option<Seen> {
        loop {
            let (cmd, p) = self.next(deadline)?;
            let ok = p.get(5) == Some(&0xFF);
            return Some(match Command::from_code(cmd) {
                Some(Command::Monitor) if p[4] & 0x10 != 0 => Seen::Finish,
                Some(Command::Monitor) if posted_value(&p) == Some(POSTED) => Seen::Update,
                Some(Command::Put) if ok => Seen::PutDone,
                Some(Command::Put) => Seen::PutFailed,
                Some(Command::Get) if ok => Seen::GetDone,
                Some(Command::Get) => Seen::GetFailed,
                Some(Command::Echo) => Seen::Echo,
                Some(Command::DestroyChannel) => Seen::Destroyed,
                _ => continue,
            });
        }
    }

    /// The events on the channel through the first `last`.
    fn read_through(&mut self, last: Seen, seen: &mut Vec<Seen>) {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            let ev = self.seen(deadline).expect("the case's last frame");
            seen.push(ev);
            if ev == last {
                return;
            }
        }
    }

    /// What the gateway wrote on the channel before it read an ECHO sent now.
    fn barrier(&mut self, seen: &mut Vec<Seen>) {
        self.send_then_echo(Vec::new());
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            match self.seen(deadline).expect("the ECHO reply") {
                Seen::Echo => return,
                ev => seen.push(ev),
            }
        }
    }
}

const POSTED: f64 = 2.0;

/// The `value` of a MONITOR update of the whole NTScalar: its last eight
/// bytes ahead of the empty overrun bitset.
fn posted_value(payload: &[u8]) -> Option<f64> {
    let tail = payload.len().checked_sub(9)?;
    let bytes = payload.get(tail..tail + 8)?;
    Some(f64::from_le_bytes(bytes.try_into().ok()?))
}

fn wait_for(upstream: &Upstream, pv: &str, ready: impl Fn(&Held) -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !upstream.with(pv, |h| ready(h)) {
        assert!(Instant::now() < deadline, "the upstream never got there");
        std::thread::sleep(Duration::from_millis(1));
    }
}

const READ_REVOKED: &str =
    "UAG(ops) { alice }\nASG(DEFAULT) {\n    RULE(0, READ) { UAG(ops) }\n}\n";

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Case {
    HeldChannelLostDuringPut,
    PutChannelLost,
    RightsChangeDuringMonitor,
    UpstreamFinishDuringReconnect,
    DestroyDuringGet,
    UpdateThenRevoke,
}

impl Case {
    const ALL: [Case; 6] = [
        Case::HeldChannelLostDuringPut,
        Case::PutChannelLost,
        Case::RightsChangeDuringMonitor,
        Case::UpstreamFinishDuringReconnect,
        Case::DestroyDuringGet,
        Case::UpdateThenRevoke,
    ];

    fn expected(self) -> &'static [Seen] {
        match self {
            Case::HeldChannelLostDuringPut => &[Seen::Destroyed],
            Case::PutChannelLost => &[Seen::PutFailed],
            Case::RightsChangeDuringMonitor => &[Seen::Finish],
            Case::UpstreamFinishDuringReconnect => &[Seen::Finish, Seen::Destroyed],
            Case::DestroyDuringGet => &[Seen::Echo],
            Case::UpdateThenRevoke => &[Seen::Update, Seen::Finish],
        }
    }

    /// The frame the upstream's act ends the case with, if any.
    fn last(self) -> Option<Seen> {
        match self {
            Case::HeldChannelLostDuringPut | Case::UpstreamFinishDuringReconnect => {
                Some(Seen::Destroyed)
            }
            Case::PutChannelLost => Some(Seen::PutFailed),
            Case::RightsChangeDuringMonitor | Case::UpdateThenRevoke => Some(Seen::Finish),
            Case::DestroyDuringGet => None,
        }
    }

    fn run(
        self,
        rt: &tokio::runtime::Runtime,
        gw: SocketAddr,
        upstream: &Upstream,
        source: &GatewayChannelSource,
        pv: &str,
    ) -> Vec<Seen> {
        if self == Case::UpdateThenRevoke {
            return run_revoke(rt, gw, upstream, source, pv);
        }
        let mut seen = Vec::new();
        if self == Case::DestroyDuringGet {
            upstream.with(pv, |h| h.hold_get = true);
        }
        let mut wire = Wire::connect(gw, pv);
        match self {
            Case::HeldChannelLostDuringPut | Case::PutChannelLost => {
                wire.start_put();
                wait_for(upstream, pv, |h| h.put.is_some());
            }
            Case::DestroyDuringGet => {
                wire.start_get();
                wait_for(upstream, pv, |h| h.get.is_some());
                let destroy = wire.codec.build_destroy_request(wire.sid, 3);
                wire.send_then_echo(destroy);
                wire.read_through(Seen::Echo, &mut seen);
            }
            Case::RightsChangeDuringMonitor
            | Case::UpstreamFinishDuringReconnect
            | Case::UpdateThenRevoke => {
                wire.open_monitor();
                wait_for(upstream, pv, |h| h.monitor.is_some());
            }
        }
        let (up, src, name) = (upstream.clone(), source.clone(), pv.to_owned());
        rt.block_on(rt.spawn(async move {
            match self {
                Case::HeldChannelLostDuringPut | Case::PutChannelLost => {
                    let channels = up.with(&name, |h| h.channels.clone());
                    let [held, put] = &channels[..] else {
                        panic!("{} upstream channels", channels.len());
                    };
                    let lost = if self == Case::PutChannelLost {
                        put
                    } else {
                        held
                    };
                    lost.close();
                }
                Case::RightsChangeDuringMonitor => {
                    src.set_acf(Some(parse_acf(READ_REVOKED).expect("acf")))
                        .await;
                    let monitor = up.with(&name, |h| h.monitor.clone());
                    let _ = monitor.expect("monitor").send(value(POSTED)).await;
                }
                Case::UpstreamFinishDuringReconnect => {
                    let held = up.with(&name, |h| {
                        drop(h.monitor.take());
                        h.channels.first().cloned()
                    });
                    held.expect("upstream channel").close();
                }
                Case::DestroyDuringGet => {
                    let get = up.with(&name, |h| h.get.take());
                    let _ = get.expect("get").send(());
                }
                Case::UpdateThenRevoke => {}
            }
        }))
        .expect("the upstream's act");
        if let Some(last) = self.last() {
            wire.read_through(last, &mut seen);
        }
        wire.barrier(&mut seen);
        if self == Case::RightsChangeDuringMonitor {
            rt.block_on(source.set_acf(None));
        }
        seen
    }
}

/// [`Case::UpdateThenRevoke`]: the upstream posts while the peer has its
/// monitor stopped, the gateway's policy then withdraws the peer's read right,
/// the upstream posts again, and the peer starts the monitor. A second peer on
/// the PV shows the first post reached the gateway before the policy changed,
/// so the first peer is owed it, and then the end of its monitor.
fn run_revoke(
    rt: &tokio::runtime::Runtime,
    gw: SocketAddr,
    upstream: &Upstream,
    source: &GatewayChannelSource,
    pv: &str,
) -> Vec<Seen> {
    let mut seen = Vec::new();
    let mut wire = Wire::connect(gw, pv);
    wire.open_monitor();
    wait_for(upstream, pv, |h| h.monitor.is_some());
    let stop = wire.codec.build_monitor_pause(wire.sid, 1);
    wire.send_then_echo(stop);
    wire.read_through(Seen::Echo, &mut Vec::new());
    let mut probe = Wire::connect(gw, pv);
    probe.open_monitor();
    let post = |v: f64| {
        let monitor = upstream.with(pv, |h| h.monitor.clone());
        let monitor = monitor.expect("monitor");
        rt.block_on(async move { monitor.send(value(v)).await })
            .expect("post");
    };
    post(POSTED);
    probe.read_through(Seen::Update, &mut Vec::new());
    rt.block_on(source.set_acf(Some(parse_acf(READ_REVOKED).expect("acf"))));
    post(POSTED + 1.0);
    let start = wire.codec.build_monitor_start(wire.sid, 1);
    wire.send(&start);
    wire.read_through(Seen::Finish, &mut seen);
    wire.barrier(&mut seen);
    rt.block_on(source.set_acf(None));
    seen
}

#[test]
fn a_gateway_peer_sees_one_order_at_any_worker_count() {
    let mut sequences: BTreeMap<Case, BTreeMap<Vec<Seen>, Vec<usize>>> = BTreeMap::new();
    for workers in [1, 4] {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(workers)
            .enable_all()
            .build()
            .expect("runtime");
        let upstream = Upstream::default();
        let (us, gw) = rt.block_on(async {
            let us = PvaServer::isolated(Arc::new(upstream.clone())).expect("upstream");
            let client = Arc::new(
                PvaClient::builder()
                    .server_addr(us.tcp_addr())
                    .timeout(FACT_BUDGET)
                    .build(),
            );
            let reactor =
                epics_base_rs::runtime::task::Reactor::current().expect("inside the runtime");
            let gw = PvaGateway::isolated(&reactor, client).expect("gateway");
            (us, gw)
        });
        let gw_addr = SocketAddr::from(([127, 0, 0, 1], gw.report().tcp_port));
        let source = gw.source();
        for case in Case::ALL {
            for run in 0..RUNS {
                let pv = format!("GWO:{case:?}:{workers}:{run}");
                let seen = case.run(&rt, gw_addr, &upstream, &source, &pv);
                sequences
                    .entry(case)
                    .or_default()
                    .entry(seen)
                    .or_default()
                    .push(workers);
            }
        }
        drop(gw);
        drop(us);
    }
    let wrong: Vec<_> = sequences
        .iter()
        .filter(|(case, seqs)| seqs.len() > 1 || !seqs.contains_key(case.expected()))
        .collect();
    assert!(
        wrong.is_empty(),
        "cases whose peer saw another sequence than the case's (sequence -> \
         worker count of each run): {wrong:#?}\nall: {sequences:#?}"
    );
}
