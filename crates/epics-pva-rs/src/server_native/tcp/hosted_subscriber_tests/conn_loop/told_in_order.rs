//! What a program hears of one client's monitor, whatever the client and the
//! program do while one of its callbacks works: what one worker of 0.38.2
//! told it, one callback after the other.

use std::collections::{HashMap, HashSet, VecDeque};
use std::net::SocketAddr;
use std::sync::Mutex;
use std::sync::mpsc;

use super::held_handlers::{desc, on_every_driver};
use super::slow_roles::blocking;
#[cfg(tokio_backend)]
use super::slow_roles::{reactor_on, tokio_on};
use super::*;
use crate::pv_request::PvRequestExpr;
use crate::server_native::source::{
    AccessChecked, ChannelContext, MonitorOpen, MonitorOptions, MonitorUpdate, WatermarkEvent,
    WatermarkKind,
};
use crate::server_native::{SharedPV, SharedSource};

type Driver = super::slow_roles::Driver<Voting>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Call {
    First,
    Start,
    Low,
    High,
    Stop,
    Last,
}
use Call::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Step {
    Open,
    Init,
    Run,
    Ack,
    Pause,
    EndMonitor,
    EndChannel,
    Leave,
    /// The program's own.
    Post,
    Close,
    /// An update is on the wire.
    Heard,
    /// The slow callback has begun, and ends.
    Works,
    Ends,
}
use Step::*;

/// How a client opens its monitor, and the program's watermarks.
#[derive(Clone, Copy, Debug)]
struct Flow {
    /// `None`: not pipelined.
    window: Option<u32>,
    ack: u32,
    ack_any: u32,
    levels: (usize, usize),
}

const FLOWS: [Flow; 6] = [
    flow(Some(1), 1, 1, (0, 0)),
    flow(None, 1, 1, (0, 0)),
    // Begins at the low mark.
    flow(Some(0), 1, 1, (0, 0)),
    flow(Some(2), 1, 4, (1, 1)),
    // Begins below the low mark.
    flow(Some(1), 4, 4, (2, 3)),
    // A low mark above the high one.
    flow(Some(1), 1, 4, (3, 0)),
];

const fn flow(window: Option<u32>, ack: u32, ack_any: u32, levels: (usize, usize)) -> Flow {
    Flow {
        window,
        ack,
        ack_any,
        levels,
    }
}

#[derive(Clone, Debug)]
struct Script {
    flow: Flow,
    slow: Option<Call>,
    steps: Vec<Step>,
}

/// The client, the server and the program as far as the order of the
/// callbacks goes. [`Self::next`] is every step one of them may take.
#[derive(Clone, PartialEq, Eq, Hash)]
struct World {
    step: usize,
    /// The client knows its channel.
    sid: bool,
    frames: VecDeque<Step>,
    wire: u32,
    queued: u32,
    window: Option<u32>,
    below: bool,
    channel: bool,
    monitor: bool,
    started: bool,
    /// The reply that was due when the monitor was stopped still goes out.
    due: bool,
    closing: bool,
    lost: bool,
    works: bool,
    slow: Option<Call>,
    /// A low mark passed while the monitor was stopped.
    owed: bool,
    to_tell: VecDeque<Call>,
    told: Vec<Call>,
}

impl World {
    fn new(script: &Script) -> Self {
        Self {
            step: 0,
            sid: false,
            frames: VecDeque::new(),
            wire: 0,
            queued: 0,
            window: script.flow.window,
            below: false,
            channel: false,
            monitor: false,
            started: false,
            due: false,
            closing: false,
            lost: false,
            works: false,
            slow: script.slow,
            owed: false,
            to_tell: VecDeque::new(),
            told: Vec::new(),
        }
    }

    fn next(&self, script: &Script) -> Vec<Self> {
        let after = |change: &dyn Fn(&mut Self)| {
            let mut world = self.clone();
            change(&mut world);
            world
        };
        let mut next = Vec::new();
        if let Some(step) = script.steps.get(self.step)
            && self.may(*step)
        {
            next.push(after(&|w| w.does(*step)));
        }
        if self.monitor && self.queued > 0 && self.window != Some(0) && (self.started || self.due) {
            next.push(after(&|w| w.sends(script.flow.levels.0)));
        }
        if self.works {
            return next;
        }
        if !self.to_tell.is_empty() {
            next.push(after(&|w| {
                let call = w.to_tell.pop_front().unwrap();
                w.works = w.slow.take_if(|slow| *slow == call).is_some();
                w.told.push(call);
            }));
            return next;
        }
        if !self.frames.is_empty() {
            next.push(after(&|w| {
                let frame = w.frames.pop_front().unwrap();
                w.takes(frame, &script.flow);
            }));
        }
        if self.channel && (self.closing || self.lost) {
            next.push(after(&|w| w.ends_channel()));
        }
        next
    }

    fn may(&self, step: Step) -> bool {
        let answered = self.channel && self.to_tell.is_empty() && !self.works;
        match step {
            Post | Close => true,
            Works | Ends => self.works,
            Heard => !self.lost && self.wire > 0,
            Open | Leave => !self.lost,
            _ => !self.lost && (self.sid || answered),
        }
    }

    fn does(&mut self, step: Step) {
        self.step += 1;
        match step {
            Heard => self.wire -= 1,
            Works => {}
            Ends => self.works = false,
            Post if self.monitor && !self.closing => self.queued += 1,
            Post => {}
            Close => self.closing = true,
            Leave => self.lost = true,
            frame => {
                self.sid |= frame != Open;
                self.frames.push_back(frame);
            }
        }
    }

    fn sends(&mut self, low: usize) {
        self.queued -= 1;
        self.due = false;
        self.wire += 1;
        let Some(window) = &mut self.window else {
            return;
        };
        *window -= 1;
        if !self.below && *window as usize <= low {
            self.below = true;
            match self.started {
                true => self.to_tell.push_back(Low),
                false => self.owed = true,
            }
        }
    }

    fn takes(&mut self, frame: Step, flow: &Flow) {
        let (_, high) = flow.levels;
        match frame {
            Open => {
                self.channel = true;
                self.to_tell.push_back(First);
            }
            Init if self.channel => {
                self.monitor = true;
                self.queued = 1;
            }
            Run if self.monitor && !self.started => {
                self.started = true;
                self.to_tell.push_back(Start);
                self.tells_owed();
            }
            Ack if self.monitor => {
                let Some(window) = &mut self.window else {
                    return;
                };
                *window += flow.ack;
                if self.below && *window as usize > high {
                    self.below = false;
                    self.tells_owed();
                    self.to_tell.push_back(High);
                }
            }
            Pause if self.started => {
                self.started = false;
                self.due = self.queued > 0 && self.window != Some(0);
                self.to_tell.push_back(Stop);
            }
            EndMonitor => self.ends_monitor(),
            EndChannel if self.channel => self.ends_channel(),
            _ => {}
        }
    }

    fn tells_owed(&mut self) {
        if std::mem::take(&mut self.owed) {
            self.to_tell.push_back(Low);
        }
    }

    fn ends_monitor(&mut self) {
        self.monitor = false;
        self.owed = false;
        if std::mem::take(&mut self.started) {
            self.to_tell.push_back(Stop);
        }
    }

    fn ends_channel(&mut self) {
        self.ends_monitor();
        self.channel = false;
        self.frames.clear();
        self.to_tell.push_back(Last);
    }
}

/// What the program may hear; `None` if the client may wait for good.
fn outcomes(script: &Script) -> Option<HashSet<Vec<Call>>> {
    let mut told = HashSet::new();
    let mut seen = HashSet::from([World::new(script)]);
    let mut open = Vec::from_iter(seen.iter().cloned());
    while let Some(world) = open.pop() {
        let next = world.next(script);
        if next.is_empty() {
            if world.step < script.steps.len() {
                return None;
            }
            told.insert(world.told);
            continue;
        }
        open.extend(next.into_iter().filter(|world| seen.insert(world.clone())));
    }
    Some(told)
}

/// Each callback in turn is the slow one; up to `len` things happen meanwhile.
fn scripts(len: usize) -> Vec<(Script, HashSet<Vec<Call>>)> {
    const MEANWHILE: [Step; 9] = [
        Ack, Post, Heard, Pause, Run, EndMonitor, EndChannel, Leave, Close,
    ];
    let mut meanwhile = vec![vec![]];
    let mut from = 0;
    for _ in 0..len {
        let to = meanwhile.len();
        for before in from..to {
            for step in MEANWHILE {
                meanwhile.push([&meanwhile[before][..], &[step]].concat());
            }
        }
        from = to;
    }
    let mut scripts = Vec::new();
    for flow in FLOWS {
        let runs: &[Step] = match flow.window {
            Some(0) => &[Open, Init, Run, Ack],
            _ => &[Open, Init, Run],
        };
        let after = |steps: &[Step]| [runs, steps].concat();
        for (slow, before) in [
            (None, after(&[Heard])),
            (Some(First), vec![Open]),
            (Some(Start), vec![Open, Init, Run]),
            (Some(Low), after(&[Heard])),
            (Some(High), after(&[Heard, Ack])),
            (Some(Stop), after(&[Heard, Pause])),
            (Some(Last), after(&[Heard, EndChannel])),
        ] {
            for meanwhile in &meanwhile {
                let mut steps = before.clone();
                steps.extend(slow.map(|_| Works));
                steps.extend(meanwhile);
                steps.extend(slow.map(|_| Ends));
                if !steps
                    .iter()
                    .any(|s| matches!(s, EndChannel | Leave | Close))
                {
                    steps.push(EndChannel);
                }
                let script = Script { flow, slow, steps };
                if let Some(told) = outcomes(&script) {
                    scripts.push((script, told));
                }
            }
        }
    }
    scripts
}

/// The program: says what it is told, and works on its slow callback until
/// the test ends it.
#[derive(Clone)]
struct Program {
    says: mpsc::Sender<(Call, &'static str)>,
    slow: Arc<Mutex<Option<(Call, mpsc::Receiver<()>)>>>,
}

impl Program {
    fn on(
        slow: Option<Call>,
    ) -> (
        SharedPV,
        mpsc::Receiver<(Call, &'static str)>,
        mpsc::Sender<()>,
    ) {
        let (says, heard) = mpsc::channel();
        let (end, ends) = mpsc::channel();
        let slow = Arc::new(Mutex::new(slow.map(|call| (call, ends))));
        let program = Self { says, slow };
        let pv = SharedPV::new();
        pv.open(desc(), nt_scalar(0.0)).expect("open pv");
        let hears = |call| {
            let program = program.clone();
            move |_: &SharedPV| program.hears(call)
        };
        pv.on_first_connect(hears(First));
        pv.on_last_disconnect(hears(Last));
        pv.set_on_low_mark(Arc::new(hears(Low)));
        pv.set_on_high_mark(Arc::new(hears(High)));
        let (start, stop) = (hears(Start), hears(Stop));
        pv.set_on_start(Arc::new(
            move |pv, on| if on { start(pv) } else { stop(pv) },
        ));
        (pv, heard, end)
    }

    fn hears(&self, call: Call) {
        let _ = self.says.send((call, "began"));
        let slow = self.slow.lock().unwrap().take_if(|(slow, _)| *slow == call);
        if let Some((_, end)) = slow {
            let _ = end.recv_timeout(fact_budget::FACT_BUDGET);
        }
        let _ = self.says.send((call, "ended"));
    }
}

/// Counts the votes of its PVs' monitors, as one that shares an upstream
/// monitor among them does.
#[derive(Default)]
struct Voting {
    pvs: SharedSource,
    /// By monitor: its client, and the last it told.
    votes: Mutex<HashMap<u64, (SocketAddr, u64, WatermarkKind)>>,
    wrong: Arc<Mutex<Vec<String>>>,
}

impl ChannelSource for Voting {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.pvs.list_pvs()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.pvs.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.pvs.get_introspection(name).await
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pvs.get_value(name).await
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        self.pvs.put_value(name, value).await
    }
    async fn is_writable(&self, name: &[u8]) -> bool {
        self.pvs.is_writable(name).await
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.pvs.subscribe(name).await
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
        opts: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        self.pvs.subscribe_seeded(checked, ctx, opts).await
    }
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        self.pvs.monitor_watermarks(name).await
    }
    fn notify_watermark(&self, name: &[u8], ctx: &ChannelContext, ev: WatermarkEvent) {
        let now = (ctx.peer, ev.seq, ev.kind);
        let before = self.votes.lock().unwrap().insert(ev.op_id, now);
        let (_, seq, last) = before.unwrap_or((ctx.peer, 1, WatermarkKind::Resume));
        let right = match ev.kind {
            WatermarkKind::Pause => last == WatermarkKind::Resume && ev.seq > seq,
            WatermarkKind::Resume => last == WatermarkKind::Pause && ev.seq > seq,
            WatermarkKind::Withdraw => last != WatermarkKind::Withdraw,
        };
        if !right {
            self.wrong
                .lock()
                .unwrap()
                .push(format!("{ev:?} after {last:?} {seq}"));
        }
        self.pvs.notify_watermark(name, ctx, ev);
    }
    fn notify_monitor_start(&self, name: &[u8], ctx: &ChannelContext, start: bool) {
        self.pvs.notify_monitor_start(name, ctx, start);
    }
    fn notify_channel_open(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        self.pvs.notify_channel_open(name, ctx, channel);
    }
    fn notify_channel_close(&self, name: &[u8], ctx: &ChannelContext, channel: &ChannelControl) {
        let votes = self.votes.lock().unwrap().clone();
        let left = |(peer, _, kind): &(_, _, _)| *peer == ctx.peer && *kind == WatermarkKind::Pause;
        if votes.values().any(left) {
            self.wrong.lock().unwrap().push(format!("left {votes:?}"));
        }
        self.pvs.notify_channel_close(name, ctx, channel);
    }
}

struct Client {
    stream: TcpStream,
    flow: Flow,
    sid: Option<u32>,
}

impl Client {
    fn new(stream: TcpStream, flow: Flow) -> Self {
        let sid = None;
        Self { stream, flow, sid }
    }

    fn sid(&mut self) -> u32 {
        *self.sid.get_or_insert_with(|| {
            let (hdr, body) = next(&mut self.stream, Command::CreateChannel);
            u32_at(&hdr, &body, 4)
        })
    }

    fn does(&mut self, step: Step) {
        let codec = PvaCodec::new();
        let frame = match step {
            Open => codec.build_create_channel(1, "dut"),
            Heard => {
                next(&mut self.stream, Command::Monitor);
                return;
            }
            Init => {
                let Flow { ack_any, .. } = self.flow;
                let pipeline = self.flow.window.is_some();
                let req =
                    format!("record[pipeline={pipeline},queueSize=4,ackAny={ack_any}]field(value)");
                let req = PvRequestExpr::parse(&req).unwrap().encode(false);
                codec.build_monitor_init(self.sid(), 1, &req, self.flow.window)
            }
            Run => codec.build_monitor_start(self.sid(), 1),
            Ack => codec.build_monitor_ack(self.sid(), 1, self.flow.ack),
            Pause => codec.build_monitor_pause(self.sid(), 1),
            EndMonitor => codec.build_destroy_request(self.sid(), 1),
            EndChannel => codec.build_destroy_channel(self.sid(), 1),
            Leave | Post | Close | Works | Ends => unreachable!("not a frame"),
        };
        self.stream.write_all(&frame).unwrap();
        if step == Init {
            next(&mut self.stream, Command::Monitor);
        }
    }
}

fn play(driver: &Driver, script: &Script) -> Result<Vec<Call>, String> {
    let source = Arc::new(Voting::default());
    let wrong = source.wrong.clone();
    let (pv, heard, end) = Program::on(script.slow);
    pv.set_low_watermark(script.flow.levels.0);
    pv.set_high_watermark(script.flow.levels.1);
    source.pvs.add("dut", pv.clone());
    let (server, stream) = (driver.serve)(source.clone(), isolated_config());
    let mut client = Some(Client::new(stream, script.flow));
    let mut told = Vec::new();
    let mut posted = 0.0;
    let hear = || {
        let heard = heard.recv_timeout(fact_budget::FACT_BUDGET);
        heard.unwrap_or_else(|_| panic!("the program waits: {script:?}"))
    };
    for step in &script.steps {
        match step {
            Leave => client = None,
            Post => {
                posted += 1.0;
                pv.try_post(nt_scalar(posted));
            }
            Close => pv.close(),
            Works => {
                let slow = (script.slow.unwrap(), "began");
                while told.last() != Some(&slow) {
                    told.push(hear());
                }
            }
            Ends => end.send(()).map_err(|_| "held back a callback's end")?,
            frame => client.as_mut().unwrap().does(*frame),
        }
    }
    while told.last() != Some(&(Last, "ended")) {
        told.push(hear());
    }
    drop((server, pv, client, source));
    loop {
        match heard.recv_timeout(fact_budget::FACT_BUDGET) {
            Ok(late) => told.push(late),
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
            Err(_) => return Err("the server still holds the PV".into()),
        }
    }
    let wrong = wrong.lock().unwrap();
    if !wrong.is_empty() {
        return Err(format!("{wrong:?} beside {told:?}"));
    }
    told.chunks(2)
        .map(|pair| match pair {
            [(one, "began"), (same, "ended")] if one == same => Ok(*one),
            _ => Err(format!("two callbacks at once: {told:?}")),
        })
        .collect()
}

fn every_order(driver: Driver) {
    let scripts = scripts(2);
    assert!(scripts.len() > 2000, "{}", scripts.len());
    for (script, may) in scripts {
        let told = play(&driver, &script);
        assert!(
            told.as_ref().is_ok_and(|told| may.contains(told)),
            "{script:?}\n told {told:?}\n of {may:?}"
        );
    }
}

/// However often a monitor passes its marks, the program hears of each
/// crossing once, and last of the one it ended on.
fn marks_that_flap(driver: Driver) {
    const TIMES: usize = 1000;
    let run = |slow, steps: &[&[Step]]| {
        let flow = FLOWS[0];
        let steps = [&[&[Open, Init, Run][..]], steps, &[&[EndChannel]]];
        let steps = steps.concat().concat();
        let mut told = play(&driver, &Script { flow, slow, steps }).unwrap();
        assert_eq!(told[..2], [First, Start]);
        assert_eq!(told.split_off(told.len() - 2), [Stop, Last]);
        let marks = told.split_off(2);
        assert!(marks.chunks(2).all(|pair| pair == [Low, High]), "{marks:?}");
        marks.len() / 2
    };
    let again = [Post, Heard, Ack].repeat(TIMES);
    assert_eq!(run(None, &[&[Heard, Ack], &again]), TIMES + 1);

    // Sent while the program works on the first low mark, read after it.
    let acks = [Ack].repeat(TIMES);
    let posts = [Post, Heard].repeat(TIMES);
    let marks = run(
        Some(Low),
        &[&[Heard, Works], &acks, &[Ends], &posts, &[Ack]],
    );
    assert!((2..=TIMES + 1).contains(&marks), "{marks}");
}

/// While one client's low mark is worked on, the program hears another
/// client's monitor from its start to its end.
fn beside_a_slow_low_mark(driver: Driver) {
    let source = Arc::new(Voting::default());
    let (pv, heard, end) = Program::on(Some(Low));
    source.pvs.add("dut", pv);
    let wrong = source.wrong.clone();
    let (_server, stream) = (driver.serve)(source, isolated_config());
    let other = connect(stream.peer_addr().unwrap());
    let hears = |calls: &[(Call, &str)]| {
        for call in calls {
            assert_eq!(heard.recv_timeout(fact_budget::FACT_BUDGET), Ok(*call));
        }
    };
    let whole = |call| [(call, "began"), (call, "ended")];
    let begins = |stream, until: &[(Call, &str)]| {
        let mut client = Client::new(stream, FLOWS[0]);
        for step in [Open, Init, Run, Heard] {
            client.does(step);
        }
        hears(until);
        client
    };
    let slow = [&whole(First)[..], &whole(Start), &[(Low, "began")]].concat();
    let _slow = begins(stream, &slow);
    let mut client = begins(other, &[whole(Start), whole(Low)].concat());
    for (step, call) in [(Ack, High), (EndChannel, Stop)] {
        client.does(step);
        hears(&whole(call));
    }
    end.send(()).unwrap();
    hears(&[(Low, "ended")]);
    assert_eq!(wrong.lock().unwrap()[..], [""; 0]);
}

on_every_driver! {
    each_callback_slow: every_order;
    a_thousand_crossings: marks_that_flap;
    another_client: beside_a_slow_low_mark;
}
