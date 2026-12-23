//! What a source did to a channel before closing it reaches the client before
//! the close, at any worker count.
//!
//! pvxs runs a source's `post`, `finish`, op `reply` and
//! `ServerChannelControl::close` as callbacks dispatched onto the one acceptor
//! loop in the order the source calls them (`servermon.cpp:84`,
//! `serverget.cpp:290`, `serverchan.cpp:137`), so `post` then `close` writes
//! the update and then DESTROY_CHANNEL, and `SharedPV::close`
//! (`sharedpv.cpp:394-415`: subscribers dropped, then each channel closed)
//! writes MONITOR FINISH and then DESTROY_CHANNEL.
//!
//! An op the client pauses or cancels still sends the `reply` or `post` the
//! source made before the client's CANCEL_REQUEST or STOP reached the loop,
//! and the frames the loop writes after it come later
//! (`serverconn.cpp:262-295`; a `doReply` dispatched while Executing still
//! sends after a STOP, `servermon.cpp:79-86,147-183`). Once the client's
//! DESTROY_REQUEST or MONITOR destroy is applied nothing more goes out for
//! the op (`serverconn.cpp:297-320`, `servermon.cpp:115`): its update is
//! there only if it was written first, which pvxs does not order either, as
//! a post wakes its loop through a timer and the DESTROY through a read.
//!
//! A read right the source withdraws ends a monitor after what the source
//! posted before withdrawing it: the source marks the change in its stream
//! (`RightsChanges::InStream`), where the server re-checks.
//!
//! Each case drives a scripted source from one thread with no wait between
//! its two actions, and reads the wire with a raw client, so the sequence
//! recorded is exactly what the server wrote up to an ECHO the client sends
//! once the case's last frame arrived. Every run at 1 and at 4 workers must
//! record the same sequence.

#![cfg(tokio_backend)]

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::time::deadline_from_now;

use epics_base_rs::server::access_security::{
    AccessChecked, AccessGate, AcfCell, AsgAslResolver, new_acf_cell, parse_acf,
};
use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{ByteOrder, Command, PvaHeader, WriteExt, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{MonitorOpen, RightsChanges, SubscriptionSeed};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelInvalidator, ChannelSource, MonitorOptions,
    MonitorStream, MonitorUpdate, OpError, PvaServer,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::{mpsc, oneshot};

const PV: &str = "ORDER:PV";
const RUNS: usize = 25;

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

/// The source's half of one case: what it holds to act on the channel.
#[derive(Default)]
struct Held {
    control: Option<ChannelControl>,
    invalidator: Option<ChannelInvalidator>,
    monitor: Option<mpsc::Sender<MonitorUpdate>>,
    put: Option<oneshot::Sender<()>>,
    get: Option<oneshot::Sender<()>>,
    hold_get: bool,
}

#[derive(Clone)]
struct Script {
    held: Arc<Mutex<Held>>,
    acf: AcfCell,
    gate: AccessGate,
}

const READ_ALLOWED: &str = "ASG(DEFAULT) {\n    RULE(1, WRITE)\n}\n";
const READ_REVOKED: &str =
    "UAG(ops) { alice }\nASG(DEFAULT) {\n    RULE(0, READ) { UAG(ops) }\n}\n";

impl Script {
    fn new() -> Self {
        let acf = new_acf_cell(None);
        let resolver: AsgAslResolver =
            Arc::new(|_| Box::pin(async { ("DEFAULT".to_string(), 0u8) }));
        let script = Self {
            held: Arc::default(),
            gate: AccessGate::required(acf.clone(), resolver),
            acf,
        };
        script.policy(&script.held(), READ_ALLOWED);
        script
    }

    fn held(&self) -> std::sync::MutexGuard<'_, Held> {
        self.held.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Install `acf` as a reload would, and mark the change in the monitor's
    /// stream after what was posted to it.
    fn policy(&self, held: &Held, acf: &str) {
        self.acf.store(Some(Arc::new(parse_acf(acf).expect("acf"))));
        self.gate.bump_acl_version();
        if let Some(monitor) = &held.monitor {
            monitor
                .try_send(MonitorUpdate::rights_change())
                .expect("rights change");
        }
    }
}

impl ChannelSource for Script {
    fn access(&self) -> &AccessGate {
        &self.gate
    }

    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }

    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }

    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }

    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let gate = {
            let mut held = self.held();
            held.hold_get.then(|| {
                let (tx, rx) = oneshot::channel();
                held.get = Some(tx);
                rx
            })
        };
        if let Some(gate) = gate {
            gate.await.ok()?;
        }
        Some(value(1.0))
    }

    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        let (tx, rx) = oneshot::channel();
        self.held().put = Some(tx);
        rx.await.map_err(|_| OpError::failed("put abandoned"))
    }

    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }

    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }

    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let (tx, rx) = mpsc::channel(16);
        let mut held = self.held();
        held.monitor = Some(tx);
        Ok(Some(SubscriptionSeed {
            initial: Some(value(1.0).into()),
            updates: rx.into(),
            on_start: None,
            rights: RightsChanges::InStream {
                stale_check: !checked.is_current(&self.gate),
            },
            judge: None,
        }))
    }

    fn notify_channel_open(&self, _: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        self.held().control = Some(channel.clone());
    }

    fn set_channel_invalidator(&self, invalidator: ChannelInvalidator) {
        self.held().invalidator = Some(invalidator);
    }
}

/// One client-visible event on the case's channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Seen {
    Update,
    Finish,
    PutDone,
    GetDone,
    Destroyed,
    Echo,
}

/// A raw PVA client on one channel: what it reads is what the server wrote.
struct Wire {
    sock: TcpStream,
    codec: PvaCodec,
    buf: Vec<u8>,
    sid: u32,
}

impl Wire {
    fn connect(addr: SocketAddr) -> Self {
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
        let create = wire.codec.build_create_channel(1, PV);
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

    /// The next application frame, `(command, payload)`, if one arrives by
    /// `deadline`.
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

    /// `frame`, then an ECHO whose reply marks what the server wrote after it.
    fn send_then_echo(&mut self, mut frame: Vec<u8>) {
        PvaHeader::application(false, ByteOrder::Little, Command::Echo.code(), 0)
            .write_into(&mut frame);
        self.send(&frame);
    }

    fn send_echo(&mut self) {
        self.send_then_echo(Vec::new());
    }

    fn cancel(&self, ioid: u32) -> Vec<u8> {
        let mut p = Vec::new();
        p.put_u32(self.sid, ByteOrder::Little);
        p.put_u32(ioid, ByteOrder::Little);
        let mut out = Vec::new();
        PvaHeader::application(
            false,
            ByteOrder::Little,
            Command::CancelRequest.code(),
            p.len() as u32,
        )
        .write_into(&mut out);
        out.extend_from_slice(&p);
        out
    }

    /// The next event on the channel.
    fn seen(&mut self, deadline: Instant) -> Option<Seen> {
        loop {
            let (cmd, p) = self.next(deadline)?;
            return Some(match Command::from_code(cmd) {
                Some(Command::Monitor) if p[4] & 0x10 != 0 => Seen::Finish,
                Some(Command::Monitor) => Seen::Update,
                Some(Command::Put) => Seen::PutDone,
                Some(Command::Get) => Seen::GetDone,
                Some(Command::DestroyChannel) => Seen::Destroyed,
                Some(Command::Echo) => Seen::Echo,
                _ => continue,
            });
        }
    }

    /// The events on the channel through the first that `last` matches, and
    /// whatever the server wrote after it before it read an ECHO sent then.
    fn record(&mut self, last: impl Fn(Seen) -> bool) -> Vec<Seen> {
        let deadline = deadline_from_now(FACT_BUDGET);
        let mut seen = Vec::new();
        loop {
            let ev = self.seen(deadline).expect("the case's last frame");
            seen.push(ev);
            if last(ev) {
                break;
            }
        }
        self.send_echo();
        loop {
            match self.seen(deadline).expect("the ECHO reply") {
                Seen::Echo => return seen,
                ev => seen.push(ev),
            }
        }
    }
}

/// Wait for the source to hold what `ready` looks for.
fn wait_for(script: &Script, ready: impl Fn(&Held) -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !ready(&script.held()) {
        assert!(Instant::now() < deadline, "the source never got there");
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[derive(Clone, Copy, Debug)]
enum Case {
    UpdateThenClose,
    UpdatesThenClose,
    FinishThenClose,
    UpdateThenInvalidate,
    UpdatesThenInvalidate,
    FinishThenInvalidate,
    PutThenClose,
    GetThenClose,
    UpdateThenDestroy,
    UpdateThenDestroyBit,
    PutThenCancel,
    GetThenDestroy,
    UpdateThenStop,
    UpdateThenCancel,
    UpdateThenRevoke,
}

/// How long a source's task keeps its worker after acting, while the client
/// ends the op.
const HOLD: Duration = Duration::from_millis(50);

impl Case {
    const ALL: [Case; 15] = [
        Case::UpdateThenClose,
        Case::UpdatesThenClose,
        Case::FinishThenClose,
        Case::UpdateThenInvalidate,
        Case::UpdatesThenInvalidate,
        Case::FinishThenInvalidate,
        Case::PutThenClose,
        Case::GetThenClose,
        Case::UpdateThenDestroy,
        Case::UpdateThenDestroyBit,
        Case::PutThenCancel,
        Case::GetThenDestroy,
        Case::UpdateThenStop,
        Case::UpdateThenCancel,
        Case::UpdateThenRevoke,
    ];

    /// Each sequence the case may record.
    fn expected(self) -> &'static [&'static [Seen]] {
        match self {
            Case::UpdateThenClose | Case::UpdateThenInvalidate => {
                &[&[Seen::Update, Seen::Destroyed]]
            }
            Case::UpdatesThenClose | Case::UpdatesThenInvalidate => {
                &[&[Seen::Update, Seen::Update, Seen::Update, Seen::Destroyed]]
            }
            Case::FinishThenClose | Case::FinishThenInvalidate => {
                &[&[Seen::Finish, Seen::Destroyed]]
            }
            Case::PutThenClose => &[&[Seen::PutDone, Seen::Destroyed]],
            Case::GetThenClose => &[&[Seen::GetDone, Seen::Destroyed]],
            Case::UpdateThenDestroy | Case::UpdateThenDestroyBit => {
                &[&[Seen::Update, Seen::Echo], &[Seen::Echo]]
            }
            Case::UpdateThenStop | Case::UpdateThenCancel => &[&[Seen::Update, Seen::Echo]],
            Case::UpdateThenRevoke => &[&[Seen::Update, Seen::Finish]],
            Case::PutThenCancel => &[&[Seen::PutDone, Seen::Echo]],
            Case::GetThenDestroy => &[&[Seen::GetDone, Seen::Echo]],
        }
    }

    /// The client's end of the op, for a case the client ends.
    fn client_end(self, wire: &Wire) -> Option<Vec<u8>> {
        match self {
            Case::UpdateThenDestroy => Some(wire.codec.build_destroy_request(wire.sid, 1)),
            Case::UpdateThenDestroyBit => Some(wire.codec.build_monitor_destroy(wire.sid, 1)),
            Case::PutThenCancel => Some(wire.cancel(2)),
            Case::GetThenDestroy => Some(wire.codec.build_destroy_request(wire.sid, 3)),
            Case::UpdateThenStop => Some(wire.codec.build_monitor_pause(wire.sid, 1)),
            Case::UpdateThenCancel => Some(wire.cancel(1)),
            _ => None,
        }
    }

    /// Open the case's op, have the source act on it, and read what the
    /// client saw.
    fn run(self, rt: &tokio::runtime::Runtime, addr: SocketAddr, script: &Script) -> Vec<Seen> {
        {
            let mut held = script.held();
            let invalidator = held.invalidator.take();
            *held = Held {
                invalidator,
                ..Held::default()
            };
            script.policy(&held, READ_ALLOWED);
        }
        let mut wire = Wire::connect(addr);
        wait_for(script, |h| h.control.is_some());
        match self {
            Case::PutThenClose | Case::PutThenCancel => {
                wire.start_put();
                wait_for(script, |h| h.put.is_some());
            }
            Case::GetThenClose | Case::GetThenDestroy => {
                script.held().hold_get = true;
                wire.start_get();
                wait_for(script, |h| h.get.is_some());
            }
            _ => {
                wire.open_monitor();
                wait_for(script, |h| h.monitor.is_some());
            }
        }
        let (case, script_on_rt) = (self, script.clone());
        match self.client_end(&wire) {
            None => {
                rt.block_on(rt.spawn(async move { case.act(&script_on_rt) }))
                    .expect("the source's actions");
            }
            Some(end) => {
                let (acted, has_acted) = std::sync::mpsc::channel();
                let source = rt.spawn(async move {
                    case.act(&script_on_rt);
                    let _ = acted.send(());
                    // not-a-wait: the source's task keeps its worker busy
                    // while the client ends the op.
                    std::thread::sleep(HOLD);
                });
                has_acted.recv().expect("the source acted");
                wire.send_then_echo(end);
                rt.block_on(source).expect("the source's task");
            }
        }
        let last = *self.expected()[0].last().expect("a last frame");
        wire.record(|ev| ev == last)
    }

    /// The source's actions, back to back on a runtime worker as a source's
    /// own task would take them.
    fn act(self, script: &Script) {
        let mut held = script.held();
        match self {
            Case::UpdateThenClose
            | Case::UpdateThenInvalidate
            | Case::UpdateThenDestroy
            | Case::UpdateThenDestroyBit
            | Case::UpdateThenStop
            | Case::UpdateThenCancel => {
                let monitor = held.monitor.as_ref().expect("monitor");
                monitor.try_send(value(2.0).into()).expect("post");
            }
            Case::UpdatesThenClose | Case::UpdatesThenInvalidate => {
                let monitor = held.monitor.as_ref().expect("monitor");
                for update in [2.0, 3.0, 4.0] {
                    monitor.try_send(value(update).into()).expect("post");
                }
            }
            Case::UpdateThenRevoke => {
                let monitor = held.monitor.as_ref().expect("monitor");
                monitor.try_send(value(2.0).into()).expect("post");
                script.policy(&held, READ_REVOKED);
                let monitor = held.monitor.as_ref().expect("monitor");
                // The revocation may have ended the op by now.
                let _ = monitor.try_send(value(3.0).into());
            }
            Case::FinishThenClose | Case::FinishThenInvalidate => drop(held.monitor.take()),
            Case::PutThenClose | Case::PutThenCancel => {
                let _ = held.put.take().expect("put").send(());
            }
            Case::GetThenClose | Case::GetThenDestroy => {
                let _ = held.get.take().expect("get").send(());
            }
        }
        match self {
            Case::UpdateThenInvalidate
            | Case::UpdatesThenInvalidate
            | Case::FinishThenInvalidate => held
                .invalidator
                .as_ref()
                .expect("invalidator")
                .publish(Arc::from(vec![RecordName::from(PV)])),
            Case::UpdateThenClose
            | Case::UpdatesThenClose
            | Case::FinishThenClose
            | Case::PutThenClose
            | Case::GetThenClose => held.control.as_ref().expect("control").close(),
            Case::UpdateThenDestroy
            | Case::UpdateThenDestroyBit
            | Case::PutThenCancel
            | Case::GetThenDestroy
            | Case::UpdateThenStop
            | Case::UpdateThenCancel
            | Case::UpdateThenRevoke => {}
        }
    }
}

#[test]
fn a_channel_close_follows_what_its_source_did_first() {
    let mut wrong = Vec::new();
    for workers in [1, 4] {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(workers)
            .enable_all()
            .build()
            .expect("runtime");
        let script = Script::new();
        let server = rt.block_on(async { PvaServer::isolated(Arc::new(script.clone())) });
        let server = server.expect("server");
        let addr = server.tcp_addr();
        for case in Case::ALL {
            for _ in 0..RUNS {
                let seen = case.run(&rt, addr, &script);
                if !case.expected().contains(&seen.as_slice()) {
                    wrong.push((workers, case, seen));
                }
            }
        }
        drop(server);
    }
    assert!(
        wrong.is_empty(),
        "{} of {} runs saw another sequence than their source's order \
         (workers, case, seen): {wrong:?}",
        wrong.len(),
        2 * Case::ALL.len() * RUNS
    );
}
