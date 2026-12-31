//! Seeded event sequences over a channel's real write transitions
//! ([`Connection`], [`Outbox`]) and its puts' real [`send_put`], each step
//! checked against a reference model of every link's write state, every
//! `block` waiter's outcome and the channel's put. The puts run over a fake
//! wire and server ([`World`]): each is polled only when woken and may be left
//! behind by any number of steps, and each message, reply and loss is a step
//! of its own. A put that has writes to send on a live binding must be sending
//! its INIT, and the replaced ops still live are bounded. The server finishes
//! its PUTs in any order, but those to one field in the order it got them, and
//! may drop one on its DESTROY_REQUEST, it may make another value of each it
//! is sent, and another
//! client writes its fields too: no field of its store may ever be older than
//! a write to it that its reply reported done, nor go back from the other
//! client's value to one a reply had said was stored ([`Driver::store`]). Its
//! record may be held, by a `block` PUT it has written or from elsewhere: it
//! stores no `block` PUT to it then, and every write must have left the
//! channel all the same.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::convert::Infallible;
use std::fmt::Write as _;
use std::future::poll_fn;
use std::iter::Peekable;
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::task::{Context, Poll, Wake, Waker};

use super::*;
use crate::client_native::ops_v2::CircuitFault;
use crate::pvdata::ScalarType;

pub(super) struct Rng(pub(super) u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub(super) fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    pub(super) fn one_in(&mut self, n: u64) -> bool {
        self.next().is_multiple_of(n)
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Outcome {
    Ok,
    Refused(String),
    /// Its put was answered, with what no one can read.
    Unreadable(String),
    /// Its put did not go out, and its circuit was not lost.
    Unsent,
    /// Its own value, this one, did not convert.
    Unconverted(String),
    /// It is given up: a newer one went out to its fields, and no reply tells
    /// that the server had that.
    Disconnected,
    /// Nobody waits for it any more: it is kept, or lost with its circuit or
    /// its link.
    Dropped,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Queued,
    /// The DATA whose reply answers it.
    Sent(Sent),
}

impl State {
    fn sent_in(self, at: u64) -> bool {
        matches!(self, State::Sent(sent) if sent.at == at)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sent {
    binding: usize,
    at: u64,
}

#[derive(Clone, Debug)]
struct MWrite {
    order: u64,
    field: &'static str,
    /// `None` a forward's.
    value: Option<String>,
    proc: ProcMode,
    retry: bool,
    waiters: Vec<usize>,
    /// The run it was started in.
    run: Option<u64>,
}

impl State {
    fn is_out(self, datas: &BTreeMap<u64, MData>) -> bool {
        matches!(self, State::Sent(sent) if datas.contains_key(&sent.at))
    }
}

impl MWrite {
    fn goes_again(&self) -> bool {
        self.retry && self.value.is_some()
    }
}

#[derive(Default)]
struct MLink {
    staged: Option<MWrite>,
    taken: Option<(MWrite, State)>,
    /// What the second put is to send.
    next: Option<MWrite>,
}

impl MLink {
    fn is_empty(&self) -> bool {
        self.staged.is_none() && self.taken.is_none() && self.next.is_none()
    }

    /// The second put takes what is staged.
    fn queue(&mut self, made: &mut Made) {
        let Some(mut w) = self.staged.take() else {
            return;
        };
        if let Some(older) = self.next.take() {
            made.supersede(&mut w, older, false);
        }
        self.next = Some(w);
    }

    /// The channel's put takes `w`.
    fn take(&mut self, mut w: MWrite, made: &mut Made, datas: &BTreeMap<u64, MData>) {
        if let Some((older, state)) = self.taken.take() {
            made.supersede(&mut w, older, state.is_out(datas));
        }
        self.taken = Some((w, State::Queued));
    }
}

/// Of each write, by its order, its link and the order of the oldest one it
/// goes for: none of those is known to be with the server.
#[derive(Default)]
struct Made(Vec<(usize, u64)>);

impl Made {
    fn link(&self, order: u64) -> usize {
        self.0[order as usize - 1].0
    }

    fn since(&self, order: u64) -> u64 {
        self.0[order as usize - 1].1
    }

    fn goes_since(&mut self, order: u64, older: u64) {
        let since = self.since(older);
        let own = &mut self.0[order as usize - 1].1;
        *own = since.min(*own);
    }

    fn supersede(&mut self, newer: &mut MWrite, older: MWrite, is_out: bool) {
        if !is_out {
            self.goes_since(newer.order, older.order);
        }
        newer.waiters.extend(older.waiters);
    }
}

type Shown = (u64, String, Option<String>);

/// What a link's writes look like, model or real: (order, field, value)
/// staged, the same with its state taken, and that for the second put.
type View = (
    Option<Shown>,
    Option<(u64, String, Option<String>, State)>,
    Option<Shown>,
);

/// The rules: a link writes one field, or forwards, all its life; its newest
/// write is staged, queued, for the second put or sent, a newer one taking over
/// its link's older one's waiters, and its order unless that was out. Writes
/// made with none to another channel between are a run and go together. A start
/// has the channel's put take the staged runs, the oldest first, if the write
/// that starts it finds the channel away, or if there is no second put and no
/// link writes again before its last write went out: up to one that would have
/// it process what it only stores, or only store what it is to process, with
/// another channel's write between. The second put takes the rest, the
/// oldest first: as many runs as it can with none processed that it only stores
/// a write of before that run. The others stay staged until a DATA is out or a
/// put ends. The second's DATA goes out behind the first's or, when that has no
/// place ahead of it, takes the first's writes, and another put has the
/// second's; one that asked another kind than those need, or no reply they
/// wait for, waits for the first's, and in the end the two are one put. A
/// build sends every queued
/// write, and every retry one whose DATA is known lost with its binding, once
/// no DATA is out with a newer write over what that has left: all but the
/// leaves a newer write went out to, written or sent back, in a DATA that was
/// not refused. Those go back as the readback has them, and its writer is told
/// of the loss unless the newest write to each goes out too or a reply told of
/// it. One left no leaf still goes for its processing, or, asking NPP, ends:
/// done if a reply told of the newest write to each, else lost. A DATA carries
/// the values it wrote, and those on their way it sent back, until its reply,
/// another ending it or the end of its op, whichever of its writes leaves; one
/// a reply to another says was stored, if read on the live binding both are on,
/// goes back as a readback has it. No leaf a DATA writes is sent by an older
/// one out on a live binding that asked `block`: it ends that, writes the
/// values of it that it has none newer for and none newer went out over, and
/// asks as much processed for those. It ends the others out there that it
/// replaces altogether, itself or with those behind them that stay: every leaf
/// they wrote written over, and as much processed. It takes over the waits of
/// the writers of all it ends. A write whose own value does not convert leaves
/// the build with its error, and what is left sends, ends and asks as if that
/// had never been there: one none is left for sends nothing, ends nothing and
/// ends its put. It asks `block` if a writer waits for a write in it, or for
/// one in a DATA that the fields it names would end, and sends per leaf the
/// newest value of its writes that are no empty array, and of what the readback
/// marked nothing else but every leaf for a forward, and the `value` of an
/// NTScalar target and of an NTScalarArray member it writes in, each under the
/// values still on their way to it; if its INIT asked other processing, or not
/// for a `block` there is a wait for, or for one only of a write that left the
/// build, or any goes back as the readback has it that is not what each reply
/// since that was asked for told of, back to the newest the server took, it
/// asks again. A reply answers its own DATA's writes; a non-retry write is
/// taken connected, or from the channel's server found to the first value, but
/// none once the monitor has ended; a disconnect drops it, as do the server
/// lost before that value and the monitor's end, a detach its link's; a DATA's
/// lost binding drops its own and leaves its retry values a put, whatever the
/// monitor saw. An answer before its DATA, readable or not, ends the writes it
/// was for when it asked, so a retry value lost since goes again. One that ends
/// so with no answer ends the waits of all there are to send, and leaves none
/// but the retry ones, which wait for a connect or another write's put. A put
/// left owing nothing hands the staged writes to the next put. A put goes in
/// the order of the newest write it has processed, or in that of the oldest
/// write any it only stores goes for, whichever is later: one a newer one took
/// the place of before it was sent, or one in a DATA lost, or in one such a
/// DATA ended. One that comes to go later than it began for is another op's.
#[derive(Default)]
struct Model {
    links: BTreeMap<usize, MLink>,
    waiters: Vec<Option<Outcome>>,
    /// The channel's put, and the one behind it.
    put: Option<MPut>,
    second: Option<MPut>,
    /// The order of the first write made since any other channel's.
    run: u64,
    made: Made,
    ops: usize,
    up: bool,
    /// The channel has a server.
    found: bool,
    /// The monitor ended, and no value came since.
    ended: bool,
    alive: Vec<bool>,
    written: u64,
    /// How many writes there were at the last that started a put.
    started: u64,
    built: u64,
    /// The puts that asked again for a readback older than those.
    older: usize,
    /// The last put ended with no answer, and what it left waits.
    unsent: bool,
    /// The last put's task was dropped: no put starts for what is kept back
    /// until something else happens to the channel.
    aborted: bool,
    /// The target is an NTScalar.
    nt: bool,
    /// The unanswered DATAs.
    datas: BTreeMap<u64, MData>,
    /// The newest write to each leaf in a DATA no longer out and not refused,
    /// with its value while no reply says it is stored.
    went: BTreeMap<&'static str, (u64, Option<String>)>,
    /// The newest write to each leaf that converted and whose writer a reply
    /// told done.
    done: BTreeMap<&'static str, u64>,
}

struct MPut {
    op: usize,
    /// The order it goes in.
    order: u64,
    /// The writes to each leaf, with their values, in the DATAs answered since
    /// it asked for its readback, and whether refused.
    answered: BTreeMap<&'static str, Vec<(u64, String, bool)>>,
    /// The links whose writes it last asked for.
    asked_for: Vec<u64>,
    /// No newer write joins it: it asked again for an older readback, or began
    /// behind such a one.
    is_closed: bool,
    /// How many writes there were when it asked what it waits for an answer to.
    asked: Option<u64>,
    /// One that starts a put came since.
    newer_waits: bool,
    /// The client's timeout passed for that answer.
    is_overdue: bool,
}

#[derive(Clone)]
struct MData {
    op: usize,
    binding: usize,
    /// What it sends.
    leaves: Leaves,
    /// The values it writes, but for those newer ones of it cover, newest
    /// first.
    carries: Vec<MValue>,
    /// Those of others it sends back.
    returns: BTreeMap<&'static str, (u64, String)>,
    /// What it has the server process, as `proc` asks.
    processes: Leaves,
    proc: ProcMode,
    block: bool,
}

#[derive(Clone)]
struct MValue {
    order: u64,
    value: String,
    leaves: Leaves,
    /// Those a reply to another DATA says it is stored in.
    stored: Leaves,
}

impl MData {
    /// The leaves it writes.
    fn writes(&self) -> Leaves {
        self.carries
            .iter()
            .flat_map(|c| &c.leaves)
            .copied()
            .collect()
    }

    /// What no reply to another DATA says is stored of what it sends of
    /// writes, older ones too.
    fn unsure(&self) -> impl Iterator<Item = (&'static str, (u64, String))> {
        let carried = self.carries.iter().flat_map(|c| {
            let unsure = (&c.leaves - &c.stored).into_iter();
            unsure.map(|leaf| (leaf, (c.order, c.value.clone())))
        });
        carried.chain(self.returns.clone())
    }
}

/// The most links at a time.
const LINKS: usize = 4;

/// The target's leaves.
const LEAVES: [&str; 6] = [
    "value",
    "control",
    "alarm.severity",
    "alarm.status",
    "display.value",
    "display.display.description",
];

type Leaves = BTreeSet<&'static str>;

/// The value of each leaf, a write's its order: 0 no write's.
type Values = BTreeMap<&'static str, String>;

/// The leaves a write to `field` writes.
fn path(field: &str) -> &str {
    match field {
        "" => "value",
        "display" => "display.value",
        field => field,
    }
}

fn leaves(field: &str) -> Leaves {
    let path = path(field);
    let under = |leaf: &str| {
        leaf.strip_prefix(path)
            .is_some_and(|r| r.is_empty() || r.starts_with('.'))
    };
    LEAVES.into_iter().filter(|leaf| under(leaf)).collect()
}

/// The leaves `w` writes, a forward and an empty array none.
fn writes(w: &MWrite) -> Leaves {
    let value = w.value.iter().filter(|v| *v != EMPTY);
    value.flat_map(|_| leaves(w.field)).collect()
}

/// A write the next build is for, and the leaves a newer one went out to.
struct MGoing {
    link: usize,
    w: MWrite,
    over: Leaves,
}

impl MGoing {
    fn writes(&self) -> Leaves {
        &writes(&self.w) - &self.over
    }

    /// Newer ones went out to all of it. A text at a structure has no leaf
    /// that could be: it stays to fail.
    fn is_over(&self) -> bool {
        let one = LEAVES.contains(&path(self.w.field));
        let fails = self.w.value.as_ref().is_some_and(|v| v.starts_with(BAD));
        !self.over.is_empty() && self.writes().is_empty() && (one || !fails)
    }
}

#[derive(Debug)]
enum MBuild {
    /// Its put is no longer the channel's, or has no write to send.
    Ended,
    /// Its INIT asked something else, or its readback may be older than what
    /// was answered since.
    Asked,
    Sent {
        at: u64,
        sent: Values,
        superseded: Vec<u64>,
    },
    /// No write converted, or their DATA did not encode.
    Unconverted,
    /// Its binding was lost before its DATA went out.
    Lost,
}

/// PP if a write asks to process, else NPP if one asks not to.
fn asks(procs: impl IntoIterator<Item = ProcMode>) -> ProcMode {
    let procs: Vec<_> = procs.into_iter().collect();
    [ProcMode::Pp, ProcMode::Npp]
        .into_iter()
        .find(|proc| procs.contains(proc))
        .unwrap_or(ProcMode::Default)
}

/// The one that has as much processed as each of the two.
fn as_much(a: ProcMode, b: ProcMode) -> ProcMode {
    [ProcMode::Pp, ProcMode::Default]
        .into_iter()
        .find(|proc| [a, b].contains(proc))
        .unwrap_or(ProcMode::Npp)
}

/// What a DATA is to be.
struct MNext {
    /// The waited ones out whose values go along.
    over: Vec<u64>,
    proc: ProcMode,
    forward: bool,
    /// The leaves it may write.
    writes: Leaves,
    /// Those newer writes went out to of its writes that ask for processing.
    over_too: Leaves,
}

/// Starts a value no field takes.
const BAD: &str = "bad";
/// Starts a value a field takes that its DATA does not encode.
const UNSENDABLE: &str = "unsendable";
/// An empty array, which assigns a scalar field nothing.
const EMPTY: &str = "empty";

/// The fields that are structures: one takes a [`structure`], no array or text.
const STRUCTURES: [&str; 2] = ["alarm", "display.display"];

impl Model {
    fn end(waiters: &mut [Option<Outcome>], w: &mut MWrite, outcome: &Outcome) {
        for id in w.waiters.drain(..) {
            assert!(waiters[id].is_none(), "waiter {id} ends twice");
            waiters[id] = Some(outcome.clone());
        }
    }

    /// The leaves newer writes than `w` went out to, if it goes.
    fn goes(&self, w: &MWrite, state: State) -> Option<Leaves> {
        let State::Sent(sent) = state else {
            return Some(Leaves::new());
        };
        if self.datas.contains_key(&sent.at) {
            return None;
        }
        assert!(w.goes_again(), "{w:?} outlives its DATA");
        let is_over = |leaf: &&str| self.went.get(leaf).is_some_and(|(o, _)| *o > w.order);
        let (over, left): (Leaves, Leaves) = writes(w).into_iter().partition(is_over);
        let newer_out = self.datas.values().any(|data| {
            let returns = data.returns.iter().map(|(leaf, (order, _))| (leaf, *order));
            let carries = (data.carries.iter()).flat_map(|c| c.leaves.iter().map(|l| (l, c.order)));
            { carries }
                .chain(returns)
                .any(|(leaf, order)| order > w.order && left.contains(leaf))
        });
        (!newer_out).then_some(over)
    }

    fn going(&self) -> Vec<MGoing> {
        let mut going: Vec<MGoing> = (self.links.iter())
            .filter_map(|(&link, l)| {
                let (w, state) = l.taken.as_ref()?;
                let over = self.goes(w, *state)?;
                Some(MGoing {
                    link,
                    w: w.clone(),
                    over,
                })
            })
            .collect();
        going.sort_by_key(|g| g.w.order);
        going
    }

    /// DATA `at` is out no more: stored, refused, or neither known.
    fn retire(&mut self, at: u64, outcome: &Outcome) -> Option<MData> {
        let data = self.datas.remove(&at)?;
        if !matches!(outcome, Outcome::Ok | Outcome::Refused(_)) {
            for c in &data.carries {
                let l = self.links.get(&self.made.link(c.order));
                let newest = l.and_then(|l| l.taken.as_ref().map(|(w, _)| w).or(l.next.as_ref()));
                if let Some(w) = newest {
                    self.made.goes_since(w.order, c.order);
                }
            }
        }
        if !matches!(outcome, Outcome::Refused(_)) {
            let returns = (data.returns.iter()).map(|(leaf, sent)| (*leaf, sent.clone()));
            let carries = (data.carries.iter())
                .flat_map(|c| c.leaves.iter().map(|l| (*l, (c.order, c.value.clone()))));
            for (leaf, (order, value)) in carries.chain(returns) {
                let unsure = (*outcome != Outcome::Ok).then_some(value);
                let (newest, was) = (self.went.entry(leaf)).or_insert((order, unsure.clone()));
                if order > *newest || order == *newest && unsure.is_none() {
                    (*newest, *was) = (order, unsure);
                }
            }
        }
        Some(data)
    }

    /// The lost writes with nothing left to send or to have processed leave.
    fn finish_over(&mut self) {
        for g in self.going() {
            if g.w.proc == ProcMode::Npp && g.is_over() {
                let stored = g.over.iter().all(|leaf| self.went[leaf].1.is_none());
                let why = if stored {
                    Outcome::Ok
                } else {
                    Outcome::Disconnected
                };
                self.drop_taken(g.link, &why);
            }
        }
    }

    fn owes(&self) -> bool {
        self.links.values().any(|l| l.taken.is_some())
    }

    fn tidy(&mut self) {
        self.links.retain(|_, l| !l.is_empty());
    }

    fn holder(&self) -> Option<usize> {
        self.put.as_ref().map(|put| put.op)
    }

    fn slot(&mut self, second: bool) -> &mut Option<MPut> {
        match second {
            true => &mut self.second,
            false => &mut self.put,
        }
    }

    /// Whether `op` is the second put, if it is one of the channel's.
    fn is_second(&self, op: usize) -> Option<bool> {
        let is = |put: &Option<MPut>| put.as_ref().is_some_and(|put| put.op == op);
        (is(&self.put) || is(&self.second)).then(|| is(&self.second))
    }

    /// What the channel's put, or its `second`, has to send.
    fn going_of(&self, second: bool) -> Vec<MGoing> {
        if !second {
            return self.going();
        }
        let next = self.links.iter().filter_map(|(&link, l)| {
            Some(MGoing {
                link,
                w: l.next.clone()?,
                over: Leaves::new(),
            })
        });
        let mut going: Vec<_> = next.collect();
        going.sort_by_key(|g| g.w.order);
        going
    }

    fn start(&mut self, away: bool) -> Vec<usize> {
        self.queue_staged(away);
        self.go_on()
    }

    fn go_on(&mut self) -> Vec<usize> {
        let puts = [false, true].into_iter();
        puts.filter_map(|second| match self.slot(second) {
            Some(_) => self.goes_on(second),
            None => self.begin(second),
        })
        .collect()
    }

    /// `op` waits for an answer it asked for with `asked` writes made, or for
    /// none.
    fn waits_for(&mut self, op: usize, asked: Option<u64>) {
        if let Some(second) = self.is_second(op) {
            let put = self.slot(second).as_mut().unwrap();
            (put.asked, put.newer_waits, put.is_overdue) = (asked, false, false);
        }
    }

    /// The channel's newest put asks anew if `op` is that, its answer overdue
    /// and a newer write there.
    fn overdue(&mut self, op: usize) -> Option<usize> {
        let second = self.second.is_some();
        let put = self.slot(second).as_ref()?;
        let is_due = put.op == op && put.newer_waits && put.is_overdue;
        is_due.then(|| self.begin(second))?
    }

    fn queue_staged(&mut self, away: bool) {
        let writes_again =
            |l: &MLink| l.staged.is_some() && matches!(l.taken, Some((_, State::Queued)));
        let is_closed = self.put.as_ref().is_some_and(|put| put.is_closed);
        let joins =
            away || self.second.is_none() && !is_closed && !self.links.values().any(writes_again);
        self.falls_due();
        if joins {
            let Self { links, made, .. } = self;
            links.values_mut().for_each(|l| l.queue(made));
            self.regroup();
            (self.links.values_mut()).for_each(|l| l.staged = l.next.take());
        }
        self.fill_second();
    }

    fn falls_due(&mut self) {
        for w in self.links.values_mut().filter_map(|l| l.staged.as_mut()) {
            w.run.get_or_insert(self.run);
        }
    }

    /// The channel's put takes of what is behind it the runs it can.
    fn regroup(&mut self) {
        let Self {
            links, made, datas, ..
        } = self;
        for l in links.values_mut() {
            if let Some(next) = &mut l.next
                && let Some((older, state)) = l.taken.take_if(|(w, _)| w.proc != ProcMode::Npp)
            {
                made.supersede(next, older, state.is_out(datas));
            }
        }
        while let Some(run) = self.going_of(true).first().map(|g| g.w.run) {
            let behind = self.going_of(true);
            let of_run = asks((behind.iter().filter(|g| g.w.run == run)).map(|g| g.w.proc));
            let front = self.going();
            let proc = asks(front.iter().map(|g| g.w.proc));
            let stores = front.iter().any(|g| g.w.proc == ProcMode::Npp);
            let joins = (self.order(false)).is_none_or(|place| Some(place) >= run)
                || of_run == proc && !stores
                || asks([proc, of_run]) == ProcMode::Npp;
            if !joins {
                break;
            }
            let Self {
                links, made, datas, ..
            } = self;
            for l in links.values_mut() {
                if let Some(next) = l.next.take_if(|w| w.run == run) {
                    l.take(next, made, datas);
                }
            }
        }
    }

    /// The second put takes the most staged runs it can.
    fn fill_second(&mut self) {
        let Self { links, made, .. } = self;
        let staged = links.values().filter_map(|l| l.staged.as_ref());
        let runs: BTreeSet<_> = staged.map(|w| w.run).collect();
        let fits = |&&last: &&Option<u64>| {
            let newest = |l: &MLink| {
                let staged = l.staged.as_ref().filter(|w| w.run <= last);
                staged.or(l.next.as_ref()).map(|w| (w.proc, w.run))
            };
            let group: Vec<_> = links.values().filter_map(newest).collect();
            let is_npp = |proc: &ProcMode| *proc == ProcMode::Npp;
            let stored = || group.iter().filter(|(proc, _)| is_npp(proc));
            let mut others = group.iter().filter(|(proc, _)| !is_npp(proc));
            others.all(|(_, run)| stored().all(|(_, stored)| run <= stored))
        };
        let Some(&last) = runs.iter().rev().find(fits) else {
            return;
        };
        for l in links.values_mut() {
            if l.staged.as_ref().is_some_and(|w| w.run <= last) {
                l.queue(made);
            }
        }
    }

    /// The order a put goes in.
    fn order(&self, second: bool) -> Option<u64> {
        let going = self.going_of(second);
        let stores = asks(going.iter().map(|g| g.w.proc)) == ProcMode::Npp;
        let (stored, processed): (Vec<_>, Vec<_>) =
            (going.iter()).partition(|g| stores || g.w.proc == ProcMode::Npp);
        let stored = stored.iter().map(|g| self.made.since(g.w.order)).min();
        stored.max(processed.iter().map(|g| g.w.order).max())
    }

    fn begin(&mut self, second: bool) -> Option<usize> {
        let order = self.order(second)?;
        let op = self.ops;
        self.ops += 1;
        (self.unsent, self.aborted) = (false, false);
        let is_closed = second && self.put.as_ref().is_some_and(|put| put.is_closed);
        *self.slot(second) = Some(MPut {
            op,
            order,
            answered: BTreeMap::new(),
            asked_for: Vec::new(),
            is_closed,
            asked: None,
            newer_waits: false,
            is_overdue: false,
        });
        Some(op)
    }

    /// A put that comes to go later than it began for is another op's, and so
    /// is what is left once its DATA is out.
    fn goes_on(&mut self, second: bool) -> Option<usize> {
        let order = self.order(second)?;
        let &MPut { op, order: at, .. } = self.slot(second).as_ref()?;
        let is_out = |data: &MData| data.op == op && self.alive[data.binding];
        if order > at || self.datas.values().any(is_out) {
            return self.begin(second);
        }
        self.slot(second).as_mut()?.order = order;
        None
    }

    /// There is a second put while a link has a write for it and the channel's
    /// has one to send.
    fn arrange(&mut self) {
        if self.links.values().all(|l| l.next.is_none()) {
            self.second = None;
        }
        if self.second.is_none() || self.put.is_some() && !self.going().is_empty() {
            return;
        }
        let Self {
            links, made, datas, ..
        } = self;
        for l in links.values_mut() {
            if let Some(next) = l.next.take() {
                l.take(next, made, datas);
            }
        }
        self.put = self.second.take();
        self.unsent = false;
        if let (Some(order), Some(put)) = (self.order(false), &mut self.put) {
            put.order = order.min(put.order);
        }
    }

    /// `w` in, its order and its waiter this model's to give; `splits` if
    /// another channel wrote since the last.
    fn write(
        &mut self,
        link: usize,
        mut w: MWrite,
        block: bool,
        defer: bool,
        splits: bool,
    ) -> Result<(Vec<usize>, Option<usize>), Outcome> {
        self.arrange();
        if !w.retry && !self.takes_writes() {
            return Err(Outcome::Disconnected);
        }
        self.written += 1;
        if splits {
            self.run = self.written;
        }
        self.made.0.push((link, self.written));
        let waiter = (block && !defer).then(|| {
            self.waiters.push(None);
            self.waiters.len() - 1
        });
        w.order = self.written;
        w.waiters.extend(waiter);
        let l = self.links.entry(link).or_default();
        let older = l.staged.take();
        let is_due = older.as_ref().is_some_and(|older| older.run.is_some());
        if let Some(older) = older {
            self.made.supersede(&mut w, older, false);
        }
        l.staged = Some(w);
        if is_due {
            self.falls_due();
        }
        let ops = match defer {
            true => Vec::new(),
            false => self.start(!self.up),
        };
        if !defer {
            self.started = self.written;
            for put in self.put.iter_mut().chain(&mut self.second) {
                put.newer_waits = put.asked.is_some();
            }
        }
        Ok((ops, waiter))
    }

    /// The writes DATA `at` is to answer.
    fn sent_in(&self, at: u64) -> Vec<(usize, MWrite)> {
        (self.links.iter())
            .filter_map(|(&link, l)| match &l.taken {
                Some((w, state)) if state.sent_in(at) => Some((link, w.clone())),
                _ => None,
            })
            .collect()
    }

    /// Whether an op is to wait for DATA `at`'s reply once its put is over.
    fn owed(&self, at: u64) -> bool {
        self.datas.contains_key(&at)
    }

    /// The values a DATA of the leaves `has` sends back.
    fn back(&self, has: &Leaves) -> Leaves {
        let mut back = Leaves::new();
        if self.nt {
            back.insert("value");
        }
        if has.contains("display.display.description") {
            back.insert("display.value");
        }
        back
    }

    /// What `next` that writes `writes` has processed: a forward's the root
    /// too, which no writes to the leaves cover.
    fn processes(&self, next: &MNext, writes: &Leaves) -> Leaves {
        let touched = writes | &next.over_too;
        match next.proc {
            ProcMode::Npp => Leaves::new(),
            _ if next.forward => LEAVES.into_iter().chain([""]).collect(),
            _ => &touched | &self.back(&touched),
        }
    }

    /// The DATAs out on a live binding.
    fn in_the_way(&self) -> Vec<(u64, &MData)> {
        (self.datas.iter())
            .filter(|(_, data)| self.alive[data.binding])
            .map(|(at, data)| (*at, data))
            .collect()
    }

    fn next(&self, going: &[MGoing]) -> MNext {
        let own: Leaves = going.iter().flat_map(MGoing::writes).collect();
        let processing = going.iter().filter(|g| g.w.proc != ProcMode::Npp);
        let mut next = MNext {
            over: Vec::new(),
            proc: asks(going.iter().map(|g| g.w.proc)),
            forward: going.iter().any(|g| g.w.value.is_none()),
            writes: own.clone(),
            over_too: processing.flat_map(|g| g.over.clone()).collect(),
        };
        while let Some((at, data)) = (self.in_the_way().into_iter()).find(|(at, data)| {
            data.block && !next.over.contains(at) && !data.leaves.is_disjoint(&next.writes)
        }) {
            if !data.writes().is_subset(&own) {
                next.proc = as_much(next.proc, data.proc);
            }
            next.writes.extend(data.writes());
            next.over.push(at);
        }
        next
    }

    /// The DATAs `next` that writes `writes` ends but for those of `over`.
    fn ended(&self, next: &MNext, writes: &Leaves) -> Vec<u64> {
        let new = (next.proc, self.processes(next, writes));
        let mut stay: Vec<&MData> = Vec::new();
        let mut ended = Vec::new();
        let others = |(at, _): &(u64, &MData)| !next.over.contains(at);
        for (at, data) in self.in_the_way().into_iter().rev().filter(others) {
            let mut written = writes.clone();
            written.extend(stay.iter().flat_map(|d| d.writes()));
            let mut again = Leaves::new();
            for (proc, of) in
                std::iter::once((new.0, &new.1)).chain(stay.iter().map(|d| (d.proc, &d.processes)))
            {
                if proc == ProcMode::Pp || data.proc != ProcMode::Pp {
                    again.extend(of);
                }
            }
            if data.writes().is_subset(&written) && data.processes.is_subset(&again) {
                ended.push(at);
            } else {
                stay.push(data);
            }
        }
        ended
    }

    /// What `op`'s INIT asks, `block` if a writer waits for its reply.
    fn request(&self, op: usize) -> Option<Asked> {
        let going = self.going_of(self.is_second(op)?);
        if going.is_empty() {
            return None;
        }
        let waits = |w: &MWrite| !w.waiters.is_empty();
        let next = self.next(&going);
        let ended = self.ended(&next, &next.writes);
        let mut left = (next.over.iter().chain(&ended)).flat_map(|at| self.sent_in(*at));
        Some(Asked {
            proc: next.proc,
            block: going.iter().any(|g| waits(&g.w)) || left.any(|(_, w)| waits(&w)),
        })
    }

    /// `op` sends its INIT.
    fn ask(&mut self, op: usize) -> Option<Asked> {
        self.arrange();
        let asked = self.request(op)?;
        let second = self.is_second(op)?;
        let going = self.going_of(second).into_iter();
        self.slot(second).as_mut()?.asked_for = going.map(|g| g.w.order).collect();
        Some(asked)
    }

    /// Whether an op that `asked` this may carry the channel's put's writes.
    fn passes(&self, asked: Asked) -> bool {
        let needs = self.holder().and_then(|op| self.request(op));
        needs.is_none_or(|needs| needs.proc == asked.proc && (asked.block || !needs.block))
    }

    /// `op`'s build over the readback `present`, which marked its leaves or
    /// not.
    fn build(
        &mut self,
        op: usize,
        asked: Asked,
        binding: usize,
        present: &Values,
        marked: bool,
        lost: bool,
    ) -> (MBuild, Vec<usize>) {
        self.arrange();
        let mut ops = Vec::new();
        if self.is_second(op) == Some(true) {
            if !self.alive[binding] {
                return (MBuild::Lost, ops);
            }
            if self.passes(asked) {
                self.put = self.second.take();
                ops.extend(self.begin(true));
            } else {
                self.put = None;
                self.arrange();
            }
        }
        let built = self.build_put(op, asked, binding, present, marked, lost);
        ops.extend(self.left());
        (built, ops)
    }

    fn build_put(
        &mut self,
        op: usize,
        asked: Asked,
        binding: usize,
        present: &Values,
        marked: bool,
        lost: bool,
    ) -> MBuild {
        let Some(first) = self.request(op) else {
            return MBuild::Ended;
        };
        let (asks, going, mut carries) = loop {
            let Some(asks) = self.request(op) else {
                self.put = None;
                return MBuild::Unconverted;
            };
            let going = self.going();
            let mut carries: Vec<MValue> = Vec::new();
            let mut failed: Vec<(usize, MWrite)> = Vec::new();
            for g in &going {
                let (link, w, of) = (&g.link, &g.w, g.writes());
                let Some(value) = w
                    .value
                    .as_ref()
                    .filter(|v| *v != EMPTY && w.field != "nope")
                else {
                    continue;
                };
                if g.is_over() {
                    continue;
                }
                if value.starts_with(BAD) {
                    failed.push((*link, w.clone()));
                    continue;
                }
                failed.retain(|(_, f)| f.field != w.field);
                carries.push(MValue {
                    order: w.order,
                    value: value.clone(),
                    leaves: of,
                    stored: Leaves::new(),
                });
            }
            if failed.is_empty() {
                break (asks, going, carries);
            }
            for (link, w) in &failed {
                self.drop_taken(*link, &Outcome::Unconverted(w.value.clone().unwrap()));
            }
            if let Some(order) = self.order(false) {
                let put = self.put.as_mut().unwrap();
                if order > put.order {
                    return MBuild::Ended;
                }
                put.order = order;
            }
        };
        let block = asks.block && !asked.block || asked.block && first.block && !asks.block;
        let asks_other = asks.proc != asked.proc || block;
        let next = self.next(&going);
        carries.extend(next.over.iter().flat_map(|at| {
            self.datas[at].carries.iter().map(|c| MValue {
                stored: Leaves::new(),
                ..c.clone()
            })
        }));
        carries.sort_by_key(|c| c.order);
        carries.reverse();
        let mut written = Values::new();
        carries.retain_mut(|c| {
            (c.leaves).retain(|leaf| !written.contains_key(leaf));
            for leaf in &c.leaves {
                written.insert(leaf, c.value.clone());
            }
            !c.leaves.is_empty()
        });
        let mut on_the_way: BTreeMap<&str, (u64, String)> = BTreeMap::new();
        for (_, data) in self.in_the_way() {
            for (leaf, mut newer) in data.unsure() {
                if let Some((order, unsure)) = self.went.get(leaf)
                    && *order > newer.0
                {
                    let value = unsure.as_ref().unwrap_or(&newer.1);
                    newer = (*order, value.clone());
                }
                let has = on_the_way.entry(leaf).or_insert_with(|| newer.clone());
                if has.0 < newer.0 {
                    *has = newer;
                }
            }
        }
        let mut has: Leaves = written.keys().copied().collect();
        let mut over = self.ended(&next, &has);
        over.extend(&next.over);
        over.sort_unstable();
        let processes = self.processes(&next, &has);
        let touched = &has | &next.over_too;
        let mut back = match next.forward {
            true => LEAVES.into(),
            false => &touched | &self.back(&touched),
        };
        back.retain(|leaf| !has.contains(leaf) && (marked || on_the_way.contains_key(leaf)));
        let read = back.iter().filter(|leaf| !on_the_way.contains_key(*leaf));
        let answered = &self.put.as_ref().unwrap().answered;
        let older = |leaf: &str| {
            let mut told: Vec<_> = (answered.get(leaf).into_iter().flatten()).collect();
            told.sort_by_key(|(order, ..)| std::cmp::Reverse(*order));
            let accepted = told.iter().position(|(.., refused)| !refused);
            told.truncate(accepted.map_or(told.len(), |i| i + 1));
            (told.iter()).any(|(_, value, _)| content(value) != content(&present[leaf]))
        };
        let is_older = read.copied().any(older);
        if is_older {
            self.older += 1;
            self.put.as_mut().unwrap().is_closed = true;
        }
        if is_older || asks_other {
            return MBuild::Asked;
        }
        has.extend(&back);
        let sent: Values = (has.iter())
            .map(|leaf| {
                let newer = || on_the_way.get(leaf).map(|(_, value)| value);
                let value = written.get(leaf).or_else(newer);
                (*leaf, value.unwrap_or(&present[leaf]).clone())
            })
            .collect();
        on_the_way.retain(|leaf, _| back.contains(leaf));
        if let Some(value) = sent.values().find(|v| v.starts_with(UNSENDABLE)) {
            for g in &going {
                self.drop_taken(g.link, &Outcome::Unconverted(value.clone()));
            }
            self.put = None;
            return MBuild::Unconverted;
        }
        if lost {
            return MBuild::Lost;
        }
        self.built += 1;
        let at = self.built;
        // No reply tells of these but one to a newer write's DATA.
        for g in &going {
            let told = |leaf: &&str| written.contains_key(leaf) || self.went[leaf].1.is_none();
            if !g.over.iter().all(told) {
                let taken = self.links.get_mut(&g.link).unwrap().taken.as_mut();
                Self::end(
                    &mut self.waiters,
                    &mut taken.unwrap().0,
                    &Outcome::Disconnected,
                );
            }
        }
        let left = (over.iter().flat_map(|at| self.sent_in(*at))).map(|(link, _)| link);
        let links: Vec<usize> = left.chain(going.iter().map(|g| g.link)).collect();
        let data = MData {
            op: self.put.as_ref().unwrap().op,
            binding,
            leaves: has,
            carries,
            returns: on_the_way,
            processes,
            proc: asked.proc,
            block: asked.block,
        };
        self.datas.insert(at, data);
        for link in &links {
            if let Some((_, state)) = self.links.get_mut(link).and_then(|l| l.taken.as_mut()) {
                *state = State::Sent(Sent { binding, at });
            }
        }
        for at in &over {
            self.retire(*at, &Outcome::Disconnected);
        }
        self.finish_over();
        MBuild::Sent {
            at,
            sent,
            superseded: over,
        }
    }

    /// `op` asks for its readback.
    fn reads(&mut self, op: usize) {
        self.arrange();
        if let Some(second) = self.is_second(op) {
            self.slot(second).as_mut().unwrap().answered.clear();
        }
        self.waits_for(op, Some(self.written));
    }

    /// The channel's put fails before its DATA: the waits of the writes of
    /// `links` end, and those `over` picks leave.
    fn fail(&mut self, links: Vec<usize>, why: &Outcome, over: impl Fn(&MWrite) -> bool) {
        for link in links {
            let taken = self.links.get_mut(&link).and_then(|l| l.taken.as_mut());
            let Some((w, _)) = taken else { continue };
            let leaves = over(w);
            let told = if leaves { why } else { &Outcome::Dropped };
            Self::end(&mut self.waiters, w, told);
            if leaves {
                self.links.get_mut(&link).unwrap().taken = None;
            }
        }
        self.tidy();
    }

    /// The second put fails so: what stays is the channel's put's.
    fn fail_second(&mut self, why: &Outcome, over: impl Fn(&MWrite) -> bool) {
        let Self {
            links,
            made,
            datas,
            waiters,
            ..
        } = self;
        for l in links.values_mut() {
            let Some(mut w) = l.next.take() else { continue };
            if over(&w) {
                Self::end(waiters, &mut w, why);
            } else {
                Self::end(waiters, &mut w, &Outcome::Dropped);
                l.take(w, made, datas);
            }
        }
        self.tidy();
        self.second = None;
    }

    /// `op`'s put ends with no answer.
    fn unsent(&mut self, op: usize, why: &Outcome) {
        match self.is_second(op) {
            Some(false) => {
                let links = self.going().into_iter().map(|g| g.link).collect();
                self.fail(links, why, |w| !w.retry);
                self.unsent = true;
            }
            Some(true) => self.fail_second(why, |w| !w.retry),
            None => {}
        }
    }

    /// `op`'s put is refused, with the writes it was asked for.
    fn refused(&mut self, op: usize, why: &Outcome) {
        let Some(second) = self.is_second(op) else {
            return;
        };
        let asked_for = std::mem::take(&mut self.slot(second).as_mut().unwrap().asked_for);
        if !second {
            let going = self.going().into_iter();
            let refused = going.filter(|g| asked_for.contains(&g.w.order));
            return self.fail(refused.map(|g| g.link).collect(), why, |_| true);
        }
        let Self { links, made, .. } = self;
        let mut is_due = false;
        for l in links.values_mut() {
            let Some(next) = l.next.take_if(|w| !asked_for.contains(&w.order)) else {
                continue;
            };
            match &mut l.staged {
                Some(w) => made.supersede(w, next, false),
                None => l.staged = Some(next),
            }
            is_due = true;
        }
        if is_due {
            self.falls_due();
        }
        self.fail_second(why, |_| true);
    }

    fn drop_taken(&mut self, link: usize, why: &Outcome) {
        if let Some((mut w, _)) = self.links.get_mut(&link).and_then(|l| l.taken.take()) {
            Self::end(&mut self.waiters, &mut w, why);
        }
        self.tidy();
    }

    /// The client reads the reply to DATA `at`: whatever is built from now on
    /// knows it, whenever its op is told.
    fn take_in(&mut self, at: u64, outcome: &Outcome) {
        let data = self.retire(at, outcome);
        if let Some(done) = &data
            && *outcome == Outcome::Ok
            && self.alive[done.binding]
        {
            self.stored_in(done);
        }
        for put in self.put.iter_mut().chain(&mut self.second) {
            for (leaf, (order, value)) in data.iter().flat_map(MData::unsure) {
                let told = put.answered.entry(leaf).or_default();
                told.push((order, value, *outcome != Outcome::Ok));
            }
        }
        for (link, w) in self.sent_in(at) {
            let landed = (w.value.as_ref()).is_some_and(|v| v != EMPTY && !v.starts_with(BAD));
            if *outcome == Outcome::Ok && landed && !w.waiters.is_empty() {
                for leaf in leaves(w.field) {
                    let done = self.done.entry(leaf).or_default();
                    *done = w.order.max(*done);
                }
            }
            self.drop_taken(link, outcome);
        }
        self.finish_over();
    }

    /// `op`'s put ends: with the reply to its DATA, or before one was out.
    fn land(&mut self, op: usize, outcome: Outcome, sent: bool) -> Vec<usize> {
        self.arrange();
        let holds = self.holder() == Some(op);
        if outcome == Outcome::Unsent {
            self.unsent(op, &outcome);
        } else if !sent {
            self.refused(op, &outcome);
        }
        let restarts =
            outcome != Outcome::Unsent && (outcome == Outcome::Ok || !self.going().is_empty());
        if !holds {
            return self.resend();
        }
        self.put = None;
        self.arrange();
        if restarts && self.put.is_none() {
            return self.start(false);
        }
        self.left()
    }

    /// The server has what `done` put there.
    fn stored_in(&mut self, done: &MData) {
        let mut has: BTreeMap<_, _> = (done.returns.iter())
            .map(|(leaf, (order, _))| (*leaf, *order))
            .collect();
        for c in done.carries.iter().rev() {
            has.extend(c.leaves.iter().map(|leaf| (*leaf, c.order)));
        }
        let newer = |leaf: &str, order| has.get(leaf).is_none_or(|has| *has < order);
        for data in self
            .datas
            .values_mut()
            .filter(|data| data.binding == done.binding)
        {
            for c in &mut data.carries {
                let stored = c.leaves.iter().filter(|leaf| !newer(leaf, c.order));
                c.stored.extend(stored);
            }
            data.returns.retain(|leaf, (order, _)| newer(leaf, *order));
        }
    }

    fn down(&mut self) -> Vec<usize> {
        self.arrange();
        if !self.up {
            return Vec::new();
        }
        self.up = false;
        self.lose()
    }

    fn takes_writes(&self) -> bool {
        self.up || self.found && !self.ended
    }

    fn lose_early(&mut self) -> Vec<usize> {
        self.arrange();
        if self.takes_writes() {
            return Vec::new();
        }
        self.lose()
    }

    fn end_monitor(&mut self) -> Vec<usize> {
        self.arrange();
        (self.up, self.ended) = (false, true);
        self.lose()
    }

    fn lose(&mut self) -> Vec<usize> {
        for l in self.links.values_mut() {
            let taken = l.taken.take_if(|(w, _)| !w.retry).map(|(w, _)| w);
            let staged = l.staged.take_if(|w| !w.retry);
            let next = l.next.take_if(|w| !w.retry);
            for mut w in [staged, taken, next].into_iter().flatten() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Dropped);
            }
        }
        self.tidy();
        self.regroup();
        self.left()
    }

    /// The put writes left owing nothing ends, what is kept back goes if it
    /// can, and a put that comes to go later is another op's.
    fn left(&mut self) -> Vec<usize> {
        self.arrange();
        if self.put.is_some() && !self.owes() {
            self.put = None;
            return self.start(false);
        }
        if self.second.is_none() && self.kept_back().is_some() {
            return self.start(false);
        }
        let puts = [false, true].into_iter();
        puts.filter_map(|second| self.goes_on(second)).collect()
    }

    fn connect(&mut self) -> Vec<usize> {
        self.arrange();
        if self.up {
            return Vec::new();
        }
        (self.up, self.ended) = (true, false);
        self.resend()
    }

    /// DATA `at`'s op ended with no reply.
    fn lost(&mut self, at: u64) -> Vec<usize> {
        self.arrange();
        for l in self.links.values_mut() {
            let over = |(w, state): &mut (MWrite, State)| !w.goes_again() && state.sent_in(at);
            if let Some((mut w, _)) = l.taken.take_if(over) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Dropped);
            }
        }
        self.tidy();
        self.retire(at, &Outcome::Disconnected);
        self.finish_over();
        self.resend()
    }

    /// A put for the writes to send, asked for by a connect and by an op
    /// whose DATA's binding is lost: the channel's, if it has one.
    fn resend(&mut self) -> Vec<usize> {
        self.arrange();
        if self.put.is_none() && !self.going().is_empty() {
            return self.start(false);
        }
        self.left()
    }

    fn kept_back(&self) -> Option<&MWrite> {
        let mut staged = self.links.values().filter_map(|l| l.staged.as_ref());
        staged.find(|w| w.run.is_some())
    }

    /// The sender of the channel's put dropped before its result.
    fn drop_holder(&mut self, op: usize) {
        self.arrange();
        let holds = self.holder() == Some(op);
        self.unsent(op, &Outcome::Disconnected);
        if holds {
            self.put = None;
        }
        self.arrange();
        self.aborted = self.put.is_none();
    }

    fn detach(&mut self, link: usize) -> Vec<usize> {
        self.arrange();
        if let Some(l) = self.links.remove(&link) {
            let taken = l.taken.map(|(w, _)| w);
            for mut w in [l.staged, taken, l.next].into_iter().flatten() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Dropped);
            }
        }
        self.left()
    }

    fn view(&self) -> BTreeMap<usize, View> {
        let show = |w: &MWrite| (w.order, w.field.to_string(), w.value.clone());
        self.links
            .iter()
            .map(|(&link, l)| {
                let staged = l.staged.as_ref().map(show);
                let taken = l.taken.as_ref().map(|(w, s)| {
                    let (o, f, v) = show(w);
                    (o, f, v, *s)
                });
                (link, (staged, taken, l.next.as_ref().map(show)))
            })
            .collect()
    }
}

/// What a readback marks: every leaf, the structure they are all in, or
/// nothing.
#[derive(Clone, Copy, PartialEq)]
enum Marked {
    Leaves,
    Whole,
    Nothing,
}

/// An op on `life`'s binding to a target of [`LEAVES`], whose fields take
/// any string but a [`BAD`] one.
pub(super) struct FakeOp {
    intro: Arc<FieldDesc>,
    life: OpLife,
    present: Values,
    marks: BitSet,
    /// Its binding is lost by the time it sends.
    lost: bool,
    /// Its DATA, and the ops it was to end first.
    sent: Option<(Values, Vec<u64>)>,
}

impl FakeOp {
    pub(super) fn on(life: OpLife) -> Self {
        Self::of(target(true), life)
    }

    pub(super) fn of(intro: Arc<FieldDesc>, life: OpLife) -> Self {
        let present = LEAVES.map(|leaf| (leaf, "0".to_string())).into();
        Self::reading(life, intro, present, Marked::Leaves)
    }

    pub(super) fn sent(&self, leaf: &str) -> Option<&str> {
        self.sent.as_ref()?.0.get(leaf).map(String::as_str)
    }

    fn reading(life: OpLife, intro: Arc<FieldDesc>, present: Values, marked: Marked) -> Self {
        let mut marks = BitSet::new();
        match marked {
            Marked::Leaves => (LEAVES.iter().filter_map(|leaf| intro.bit_for_path(leaf)))
                .for_each(|bit| marks.set(bit)),
            Marked::Whole => marks.set(0),
            Marked::Nothing => {}
        }
        Self {
            intro,
            life,
            present,
            marks,
            lost: false,
            sent: None,
        }
    }

    fn leaves(&self, (bit, desc): (usize, &FieldDesc)) -> Leaves {
        let at = |leaf: &&str| self.intro.bit_for_path(leaf).expect("a leaf");
        let of = |leaf: &&str| (bit..bit + desc.total_bits()).contains(&at(leaf));
        LEAVES.into_iter().filter(of).collect()
    }

    fn holds(&self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        let mut made = FakeOp {
            intro: self.intro.clone(),
            life: self.life.clone(),
            present: self.present.clone(),
            marks: BitSet::new(),
            lost: false,
            sent: None,
        };
        let same = |(leaf, value): (&&str, &String)| content(value) == content(&self.present[leaf]);
        (&mut made).assign(target, leaf).is_ok() && made.present.iter().all(same)
    }
}

/// `value` for each [`leaves`] of the structure `field`.
fn structure(field: &str, value: &str) -> PvField {
    let mut out = PvStructure::new("");
    for leaf in leaves(field) {
        let name = &leaf[field.len() + 1..];
        let member = PvField::Scalar(ScalarValue::String(value.into()));
        out.fields.push((name.into(), member));
    }
    PvField::Structure(out)
}

/// A target of [`LEAVES`] and others.
fn target(nt: bool) -> Arc<FieldDesc> {
    let field = |name: &str| (name.into(), FieldDesc::Scalar(ScalarType::Double));
    let alarm = FieldDesc::Structure {
        struct_id: "alarm_t".into(),
        fields: vec![field("severity"), field("status")].into(),
    };
    let display = FieldDesc::Structure {
        struct_id: "display_t".into(),
        fields: vec![field("description"), field("units")].into(),
    };
    // A record of its own, and the root's `display`.
    let member = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalarArray:1.0".into(),
        fields: vec![
            ("display".into(), display),
            field("value"),
            field("alarm"),
            field("timeStamp"),
            field("description"),
            field("units"),
        ]
        .into(),
    };
    let id = if nt {
        "epics:nt/NTScalar:1.0"
    } else {
        "structure"
    };
    Arc::new(FieldDesc::Structure {
        struct_id: id.into(),
        fields: vec![
            field("value"),
            ("alarm".into(), alarm),
            field("timeStamp"),
            field("control"),
            ("display".into(), member),
        ]
        .into(),
    })
}

/// The reply to a DATA that no server reads.
pub(super) struct NoReply;

impl DataReply for NoReply {
    fn poll(&mut self, _: Option<&mut Context<'_>>) -> Poll<Option<PutAnswered>> {
        Poll::Pending
    }
}

impl PutWire for &mut FakeOp {
    type Sent = ();
    type Claim = ();

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    fn life(&self) -> OpLife {
        self.life.clone()
    }

    fn present_marks(&self) -> BitSet {
        self.marks.clone()
    }

    fn assign(&mut self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> PvaResult<BitSet> {
        let mut assigned = BitSet::new();
        match leaf {
            PutLeaf::Str(s) if s.starts_with(BAD) => {
                return Err(PvaError::InvalidValue(s.clone()));
            }
            PutLeaf::Str(s) => {
                for leaf in self.leaves(target) {
                    self.present.insert(leaf, s.clone());
                    assigned.set(self.intro.bit_for_path(leaf).expect("a leaf"));
                }
            }
            PutLeaf::Typed(PvField::ScalarArray(items)) if items.is_empty() => {}
            PutLeaf::Typed(PvField::Scalar(ScalarValue::String(s))) => {
                return self.assign(target, &PutLeaf::Str(s.to_string()));
            }
            PutLeaf::Typed(PvField::Structure(s)) => {
                for ((_, member), target) in s.fields.iter().zip(targets(s, target)) {
                    let member = PutLeaf::Typed(member.clone());
                    assigned.union_with(&self.assign(target.expect("a member"), &member)?);
                }
            }
            _ => unreachable!("the model writes no other"),
        }
        Ok(assigned)
    }

    fn holds(&self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        FakeOp::holds(self, target, leaf)
    }

    fn send(self, changed: &BitSet, superseded: &[OpLife]) -> PvaResult<(Box<dyn DataReply>, ())> {
        let sent: Values = (LEAVES.into_iter())
            .filter(|leaf| {
                let bit = self.intro.bit_for_path(leaf);
                bit.is_some_and(|bit| changed.get(0) || changed.get(bit))
            })
            .map(|leaf| (leaf, self.present[leaf].clone()))
            .collect();
        if let Some(value) = sent.values().find(|v| v.starts_with(UNSENDABLE)) {
            return Err(PvaError::InvalidValue(value.clone()));
        }
        if self.lost {
            return Err(PvaError::Disconnected);
        }
        let mut ended: Vec<u64> = superseded.iter().map(|op| op.ioid().into()).collect();
        ended.sort_unstable();
        self.sent = Some((sent, ended));
        Ok((Box::new(NoReply), ()))
    }

    fn again(self, _: &OwedPut) {}

    fn is_behind(&mut self, _: &OwedPut, _: bool, _: &Arc<Notify>) -> Option<task::Instant> {
        None
    }

    fn goes_first(&mut self, _: Option<&OwedPut>) {}
}

/// A binding of the channel, on a circuit of its own or one that stays up
/// when it ends: its ops, and the server's of it, see no difference.
struct Binding {
    alive: Arc<AtomicBool>,
    life: OpLife,
    /// Its sends fail, though no one has said that it ended.
    shut: bool,
    to_server: VecDeque<Msg>,
    to_client: VecDeque<(u32, Reply)>,
}

#[derive(Clone, Copy, Debug)]
enum Msg {
    Init(u32),
    Get(u32),
    Data(u64),
    Destroy(u32),
}

#[derive(Clone, Debug)]
enum Reply {
    /// The INIT's, `None`, or the readback.
    Read(Result<Option<Values>, Outcome>),
    Done(Outcome),
}

/// The client's side of an op.
struct ClientOp {
    binding: usize,
    /// Its DATA.
    at: Option<u64>,
    got: Option<Reply>,
    /// Cancelled, or its binding ended: no reply comes any more.
    over: bool,
    waker: Option<Waker>,
}

/// A DATA sent.
#[derive(Clone)]
struct OnWire {
    op: u32,
    binding: usize,
    block: bool,
    values: Values,
}

/// What a record that takes no `block` DATA waits for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Held {
    /// This one, stored and not answered: a move, a `busy` record's 1.
    By(u64),
    /// Another client's put.
    Elsewhere,
}

/// What an op did in its task's poll.
enum Event {
    Began(Asked),
    /// Its INIT goes out.
    Asks(u32),
    /// It asks for its readback.
    Reads,
    /// Its INIT or readback failed with its binding.
    Lost,
    Refused(Outcome),
    Read {
        asked: Asked,
        binding: usize,
        present: Values,
    },
    /// The second put's, and whether it waits for the channel's.
    Behind(bool),
    Sent {
        at: u64,
        values: Values,
        superseded: Vec<u64>,
    },
    /// The op of this DATA is done with: answered, replaced, or its binding
    /// ended.
    Over(u64),
    Spawned(Sending),
}

/// What the server has still to answer of an op.
enum Reading {
    Init,
    Get,
    /// The readback, the target read before it is answered.
    Taken(Values),
}

/// The wire under a channel's puts, and the server at its other end.
struct World {
    intro: Arc<FieldDesc>,
    marked: Marked,
    bindings: Vec<Binding>,
    /// Those of the INITs waiting for a binding.
    waiting: Vec<Waker>,
    /// The channel's put has a place ahead of the second's, and who waits for
    /// that or for one it may not pass.
    ahead: bool,
    gone: Vec<Arc<Notify>>,
    ops: BTreeMap<u32, ClientOp>,
    ioid: u32,
    /// Every DATA sent, in wire order: DATA 1 the first.
    datas: Vec<OnWire>,
    events: Vec<Event>,
    /// The ops whose INIT is read, or whose readback is asked for.
    reading: Vec<(u32, Reading)>,
    /// The DATAs the server is at.
    flying: BTreeSet<u64>,
    /// The target is one record, not a group's.
    single: bool,
    held: Option<Held>,
    /// Makes another value of each it is sent.
    alters: bool,
    store: Values,
}

/// What the server's reply says.
fn answer_of(outcome: Outcome) -> Result<(), PutAnswer> {
    match outcome {
        Outcome::Ok => Ok(()),
        Outcome::Refused(message) => {
            let status = crate::proto::Status::error(message);
            Err(PutAnswer::Refused(PvaError::RemoteError(status)))
        }
        Outcome::Unreadable(why) => Err(PutAnswer::Unreadable(CircuitFault(why))),
        _ => unreachable!("{outcome:?} is no reply"),
    }
}

impl World {
    /// What an op on `binding` ends with before its DATA.
    fn failed(&mut self, binding: usize, why: &Outcome) -> PutEnd {
        if *why == Outcome::Unsent {
            return PvaError::ConnectionRefused.into();
        }
        let answer = answer_of(why.clone()).expect_err("a failure");
        if matches!(answer, PutAnswer::Unreadable(_)) {
            self.fault(binding);
        }
        answer.into()
    }

    fn fault(&mut self, binding: usize) {
        self.bindings[binding].shut = self.live() == Some(binding);
    }

    /// Whether a DATA on `binding` cannot go out.
    fn is_shut(&self, binding: usize) -> bool {
        let on = &self.bindings[binding];
        on.shut || !on.alive.load(Ordering::SeqCst)
    }

    /// Whether the second put waits for the channel's while that holds it.
    fn waits(&self, passes: bool) -> bool {
        self.ahead || !passes
    }

    fn wake_waiting(&mut self) {
        for waits in self.gone.drain(..) {
            waits.notify_waiters();
        }
    }

    fn live(&self) -> Option<usize> {
        (self.bindings.iter()).position(|b| b.alive.load(Ordering::SeqCst))
    }

    fn data(&self, at: u64) -> &OnWire {
        &self.datas[at as usize - 1]
    }

    /// Whether `data` waits for the one record it is to.
    fn to_the_record(&self, data: &OnWire) -> bool {
        self.single || data.values.keys().eq(["value"].iter())
    }

    /// The DATAs the server may finish now: of those to one leaf the first,
    /// and none that waits for its record, to which a group's do not.
    fn servable(&self) -> Vec<u64> {
        let waits = |at| {
            let data = self.data(at);
            self.held.is_some() && data.block && self.to_the_record(data)
        };
        let ready: Vec<u64> = (self.flying.iter().copied())
            .filter(|&at| !waits(at))
            .collect();
        let to_one = |at, by| {
            let (at, by) = (self.data(at), self.data(by));
            at.values.keys().any(|leaf| by.values.contains_key(leaf))
        };
        let first = |&at: &u64| {
            (ready.iter()).all(|&by| by >= at || self.held == Some(Held::By(by)) || !to_one(at, by))
        };
        ready.iter().copied().filter(first).collect()
    }

    fn answer(&mut self, op: u32, reply: Reply) {
        if let Some(live) = self.live() {
            self.bindings[live].to_client.push_back((op, reply));
        }
    }

    fn cancel(&mut self, op: u32) {
        if let Some(op) = self.ops.get_mut(&op) {
            op.over = true;
            if let Some(waker) = op.waker.take() {
                waker.wake();
            }
        }
    }

    /// DESTROY_REQUEST, unless the op's binding is gone.
    fn destroy(&mut self, op: u32) {
        let binding = &mut self.bindings[self.ops[&op].binding];
        if !binding.shut {
            binding.to_server.push_back(Msg::Destroy(op));
        }
    }

    /// `op`'s reply to its waiting task.
    fn take(&mut self, op: u32, cx: &mut Context<'_>) -> Poll<Option<Reply>> {
        let op = self.ops.get_mut(&op).expect("a held op");
        match op.got.take() {
            Some(reply) => Poll::Ready(Some(reply)),
            None if op.over => Poll::Ready(None),
            None => {
                op.waker = Some(cx.waker().clone());
                Poll::Pending
            }
        }
    }
}

type Shared = Arc<Mutex<World>>;

/// An op its client holds: dropping it destroys it.
struct Hold {
    world: Shared,
    op: u32,
}

impl Drop for Hold {
    fn drop(&mut self) {
        let mut world = self.world.lock();
        if !world.ops[&self.op].over {
            world.destroy(self.op);
        }
        world.ops.remove(&self.op);
    }
}

impl Hold {
    async fn reply(&self) -> Option<Reply> {
        poll_fn(|cx| self.world.lock().take(self.op, cx)).await
    }
}

#[derive(Clone)]
struct Client(Shared);

/// An op whose target is read.
struct ReadOp {
    hold: Hold,
    block: bool,
    target: FakeOp,
}

struct SentOp(Hold);

/// The reply to an op's DATA.
struct SentReply {
    world: Shared,
    op: u32,
}

impl DataReply for SentReply {
    fn poll(&mut self, cx: Option<&mut Context<'_>>) -> Poll<Option<PutAnswered>> {
        let mut world = self.world.lock();
        let Some(op) = world.ops.get_mut(&self.op) else {
            return Poll::Ready(None);
        };
        match op.got.take() {
            Some(Reply::Done(outcome)) => {
                Poll::Ready(Some((answer_of(outcome), FencePoint::default())))
            }
            Some(Reply::Read(_)) => unreachable!("a DATA is out"),
            None if op.over => Poll::Ready(None),
            None => {
                if let Some(cx) = cx {
                    op.waker = Some(cx.waker().clone());
                }
                Poll::Pending
            }
        }
    }
}

impl PutClient for Client {
    type Op = ReadOp;
    type Claim = ();

    async fn begin(
        &self,
        _pv: &str,
        asked: Asked,
        owed: &OwedPut,
        _claimed: Option<()>,
        reads: impl FnOnce() + Send,
    ) -> Result<ReadOp, PutEnd> {
        self.0.lock().events.push(Event::Began(asked));
        let binding = poll_fn(|cx| {
            let mut world = self.0.lock();
            let Some(live) = world.live() else {
                world.waiting.push(cx.waker().clone());
                return Poll::Pending;
            };
            Poll::Ready(live)
        })
        .await;
        let hold = {
            let mut world = self.0.lock();
            if world.bindings[binding].shut {
                world.events.push(Event::Lost);
                return Err(PvaError::Disconnected.into());
            }
            world.ioid += 1;
            let op = world.ioid;
            let client = ClientOp {
                binding,
                at: None,
                got: None,
                over: false,
                waker: None,
            };
            world.ops.insert(op, client);
            (world.bindings[binding].to_server).push_back(Msg::Init(op));
            world.events.push(Event::Asks(op));
            owed.asks(Some(in_a_day()));
            Hold {
                world: self.0.clone(),
                op,
            }
        };
        let mut read = hold.reply().await;
        if let Some(Reply::Read(Ok(None))) = read {
            owed.asks(Some(in_a_day()));
            reads();
            {
                let mut world = self.0.lock();
                world.events.push(Event::Reads);
                (world.bindings[binding].to_server).push_back(Msg::Get(hold.op));
            }
            read = hold.reply().await;
        }
        owed.asks(None);
        let mut world = self.0.lock();
        let present = match read {
            Some(Reply::Read(Ok(present))) => present.expect("a readback"),
            Some(Reply::Read(Err(why))) => {
                let e = world.failed(binding, &why);
                world.events.push(Event::Refused(why));
                drop(world);
                return Err(e);
            }
            None => {
                world.events.push(Event::Lost);
                drop(world);
                return Err(PvaError::Disconnected.into());
            }
            Some(Reply::Done(_)) => unreachable!("no DATA is out"),
        };
        let life = world.bindings[binding].life.op_for_test(hold.op);
        world.events.push(Event::Read {
            asked,
            binding,
            present: present.clone(),
        });
        let target = FakeOp::reading(life, world.intro.clone(), present, world.marked);
        drop(world);
        Ok(ReadOp {
            hold,
            block: asked.block,
            target,
        })
    }

    fn spawn_next(&self, _pv: &str, next: Sending) {
        self.0.lock().events.push(Event::Spawned(next));
    }

    /// Over when the driver says that what an op asked was asked a timeout ago.
    fn timeout(&self) -> Duration {
        Duration::ZERO
    }
}

impl PutWire for ReadOp {
    type Sent = SentOp;
    type Claim = ();

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.target.intro
    }

    fn life(&self) -> OpLife {
        self.target.life.clone()
    }

    fn present_marks(&self) -> BitSet {
        self.target.marks.clone()
    }

    fn assign(&mut self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> PvaResult<BitSet> {
        (&mut self.target).assign(target, leaf)
    }

    fn holds(&self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        self.target.holds(target, leaf)
    }

    /// The older ops end before the DATA fails to go out, or goes.
    fn send(
        mut self,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<(Box<dyn DataReply>, SentOp)> {
        self.target.lost = {
            let world = self.hold.world.lock();
            world.is_shut(world.ops[&self.hold.op].binding)
        };
        let sent = (&mut self.target).send(changed, superseded).map(|_| ());
        if matches!(sent, Err(PvaError::InvalidValue(_))) {
            return Err(sent.unwrap_err());
        }
        let mut world = self.hold.world.lock();
        let mut replaced = Vec::new();
        for op in superseded.iter().map(OpLife::ioid) {
            replaced.extend(
                (1..)
                    .zip(&world.datas)
                    .find_map(|(at, d)| (d.op == op).then_some(at)),
            );
            if world.ops.get(&op).is_some_and(|op| !op.over) {
                world.destroy(op);
                world.cancel(op);
            }
        }
        sent?;
        replaced.sort_unstable();
        let (values, _) = self.target.sent.take().expect("a DATA");
        let binding = world.ops[&self.hold.op].binding;
        world.datas.push(OnWire {
            op: self.hold.op,
            binding,
            block: self.block,
            values: values.clone(),
        });
        let at = world.datas.len() as u64;
        world.ops.get_mut(&self.hold.op).unwrap().at = Some(at);
        world.events.push(Event::Sent {
            at,
            values,
            superseded: replaced,
        });
        (world.bindings[binding].to_server).push_back(Msg::Data(at));
        drop(world);
        let reply = SentReply {
            world: self.hold.world.clone(),
            op: self.hold.op,
        };
        Ok((Box::new(reply), SentOp(self.hold)))
    }

    fn again(self, _: &OwedPut) {}

    fn is_behind(
        &mut self,
        first: &OwedPut,
        passes: bool,
        gone: &Arc<Notify>,
    ) -> Option<task::Instant> {
        let mut world = self.hold.world.lock();
        let waits = world.waits(passes) && first.holds(Duration::ZERO).is_some();
        world.events.push(Event::Behind(waits));
        waits.then(|| {
            world.gone.push(gone.clone());
            in_a_day()
        })
    }

    fn goes_first(&mut self, _: Option<&OwedPut>) {}
}

impl PutWait for SentOp {
    async fn waits(&mut self) -> Infallible {
        std::future::pending().await
    }

    fn fault(&self, _: &CircuitFault) {
        let mut world = self.0.world.lock();
        let binding = world.ops[&self.0.op].binding;
        world.fault(binding);
    }
}

impl Drop for SentOp {
    fn drop(&mut self) {
        let mut world = self.0.world.lock();
        let at = world.ops[&self.0.op].at.expect("its DATA");
        world.events.push(Event::Over(at));
    }
}

fn outcome_of(r: &PvaResult<()>) -> Outcome {
    match r {
        Ok(()) => Outcome::Ok,
        Err(PvaError::RemoteError(s)) => Outcome::Refused(s.message().unwrap_or("").to_string()),
        Err(PvaError::Protocol(s)) => {
            Outcome::Unreadable(s.strip_prefix("unreadable reply: ").expect(s).to_string())
        }
        Err(PvaError::ConnectionRefused) => Outcome::Unsent,
        Err(PvaError::Disconnected) => Outcome::Disconnected,
        Err(PvaError::InvalidValue(s)) => Outcome::Unconverted(s.clone()),
        Err(e) => panic!("no model outcome for {e:?}"),
    }
}

/// Past every run's end.
fn in_a_day() -> task::Instant {
    // not-a-wait: a deadline past every run's end, no run reaches it
    task::deadline_from_now(Duration::from_secs(24 * 3600))
}

struct Woken(AtomicBool);

impl Wake for Woken {
    fn wake(self: Arc<Self>) {
        self.0.store(true, Ordering::SeqCst);
    }
}

/// How far a put's task is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// It asks nothing of the server.
    Idle,
    Initing,
    /// It has its readback, and the channel's put goes first.
    Waits,
    Sent(u64),
}

type Events = Peekable<std::vec::IntoIter<Event>>;

/// The puts started next.
fn started(events: &mut Events) -> Vec<Sending> {
    let next = || match events.next_if(|e| matches!(e, Event::Spawned(_)))? {
        Event::Spawned(sending) => Some(sending),
        _ => unreachable!(),
    };
    std::iter::from_fn(next).collect()
}

/// A put's [`send_put`], polled by hand.
struct Task {
    op: usize,
    run: Pin<Box<dyn Future<Output = ()>>>,
    woken: Arc<Woken>,
    phase: Phase,
    /// The INIT of what it asked, once it is out.
    init: Option<u32>,
    /// What it asked, on which binding, and its readback.
    read: Option<(Asked, usize, Values)>,
}

struct Link {
    serial: LinkSerial,
    /// The field it writes, `None` a forward link.
    field: Option<&'static str>,
    /// It writes any.
    mixes: bool,
    here: bool,
}

#[derive(Clone, Copy)]
enum Step {
    Write,
    Run,
    Read,
    Readback,
    Serve,
    Deliver,
    Settle,
    Bind,
    Connect,
    Release,
    Hold,
    Detach,
    Lose,
    Shut,
    MonitorDown,
    MonitorEnd,
    Server,
    LostEarly,
    DropHolder,
    Theirs,
    Race,
    Pass,
    Elsewhere,
    Overdue,
}

/// How often each step comes: what goes wrong does so in some runs only, or
/// few DATAs are ever sent.
fn weights(rng: &mut Rng) -> [(Step, usize); 24] {
    let mut up_to = |most: usize| rng.below(most + 1);
    [
        (Step::Write, 4 + 4 * up_to(3)),
        (Step::Run, 40),
        (Step::Read, 25),
        (Step::Readback, 15),
        (Step::Serve, 5 + 5 * up_to(2)),
        (Step::Deliver, 25),
        (Step::Settle, 4),
        (Step::Bind, 8),
        (Step::Connect, 8),
        (Step::Release, 3),
        (Step::Hold, up_to(2)),
        (Step::Detach, up_to(2)),
        (Step::Lose, up_to(3).saturating_sub(1)),
        (Step::Shut, up_to(2).saturating_sub(1)),
        (Step::MonitorDown, up_to(2).saturating_sub(1)),
        (Step::MonitorEnd, up_to(2).saturating_sub(1)),
        (Step::Server, 2 * up_to(2)),
        (Step::LostEarly, 2),
        (Step::DropHolder, up_to(4).saturating_sub(3)),
        (Step::Theirs, 3 * up_to(2)),
        (Step::Race, up_to(2)),
        (Step::Pass, 6),
        (Step::Elsewhere, 6 * up_to(2)),
        (Step::Overdue, 3 * up_to(2)),
    ]
}

/// Values by their order: a write's own, or from [`THEIRS`] up another
/// client's.
struct Past {
    /// When each was first there.
    first: BTreeMap<u64, usize>,
    /// The newest write's.
    newest: u64,
}

impl Default for Past {
    fn default() -> Self {
        Self {
            first: [(0, 0)].into(),
            newest: 0,
        }
    }
}

impl Past {
    fn store(&mut self, value: u64) {
        let now = self.first.len();
        self.first.entry(value).or_insert(now);
    }
}

const THEIRS: u64 = 1 << 32;

/// Ends what a target made of a value.
const ALTERED: char = '~';

fn order(value: &str) -> u64 {
    let order = value.trim_end_matches(ALTERED).split('/').next();
    order.and_then(|o| o.parse().ok()).expect("a value's order")
}

/// Write `order`'s value where the writes have so many `contents`.
fn value_of(order: u64, contents: Option<u64>) -> String {
    match contents {
        Some(contents) => format!("{order}/{}", order % contents),
        None => order.to_string(),
    }
}

/// What the client can tell a value from another by: that of a write that
/// repeats an earlier one's follows its order.
fn content(value: &str) -> &str {
    value.split_once('/').map_or(value, |(_, content)| content)
}

struct Driver {
    channel: Arc<Connection>,
    world: Shared,
    model: Model,
    weights: [(Step, usize); 24],
    /// The options of every link's writes, or each write its own.
    proc: Option<ProcMode>,
    /// How many writes in five wait.
    waits: usize,
    /// How many contents the writes have.
    contents: Option<u64>,
    ops: Vec<Arc<ChannelPut>>,
    /// The real order of each write, in the model's.
    orders: Vec<u64>,
    tasks: Vec<Task>,
    links: Vec<Link>,
    waited: Vec<(Option<oneshot::Receiver<Told>>, Option<Outcome>)>,
    /// What each leaf of the store has been.
    past: BTreeMap<&'static str, Past>,
    /// Another client's puts.
    theirs: u64,
    /// The reply to each DATA the client has read one to.
    answers: BTreeMap<u64, Outcome>,
    /// The values such a reply said its binding's server has.
    told: BTreeSet<(usize, &'static str, u64)>,
    /// Every DATA sent.
    sent: BTreeMap<u64, MData>,
    /// Of each write only stored that waited for an answer as another channel
    /// wrote, the newest INIT out then: that channel's went behind it. And all
    /// its put held: once one leaves, the put may ask anew. Forgotten when the
    /// connection is lost, as what it owes is sent again.
    written_first: BTreeMap<u64, (u32, Vec<u64>)>,
    trace: Vec<String>,
}

fn a_field(rng: &mut Rng) -> Option<&'static str> {
    match rng.below(15) {
        0 | 1 => None,
        2 => Some("nope"),
        3 | 4 => Some("alarm"),
        5 | 6 => Some("alarm.severity"),
        7 | 8 => Some("control"),
        9 => Some("display"),
        10 | 11 => Some("display.display"),
        _ => Some(""),
    }
}

impl Driver {
    fn new(rng: &mut Rng) -> Self {
        let nt = rng.one_in(2);
        let marked = [
            Marked::Leaves,
            Marked::Leaves,
            Marked::Whole,
            Marked::Nothing,
        ][rng.below(4)];
        let world = World {
            intro: target(nt),
            marked,
            bindings: Vec::new(),
            waiting: Vec::new(),
            ahead: rng.one_in(2),
            gone: Vec::new(),
            ops: BTreeMap::new(),
            ioid: 0,
            datas: Vec::new(),
            events: Vec::new(),
            reading: Vec::new(),
            flying: BTreeSet::new(),
            single: rng.one_in(4),
            held: None,
            alters: rng.one_in(3),
            store: LEAVES.map(|leaf| (leaf, "0".to_string())).into(),
        };
        Self {
            channel: Arc::new(Connection::default()),
            world: Arc::new(Mutex::new(world)),
            model: Model {
                nt,
                ..Model::default()
            },
            weights: weights(rng),
            proc: [None, Some(ProcMode::Pp), Some(ProcMode::Default)][rng.below(3)],
            waits: [0, 2, 5][rng.below(3)],
            contents: [None, Some(2), Some(2), Some(3)][rng.below(4)],
            ops: Vec::new(),
            orders: Vec::new(),
            tasks: Vec::new(),
            links: Vec::new(),
            waited: Vec::new(),
            past: BTreeMap::new(),
            theirs: 0,
            answers: BTreeMap::new(),
            told: BTreeSet::new(),
            sent: BTreeMap::new(),
            written_first: BTreeMap::new(),
            trace: Vec::new(),
        }
    }

    fn fail(&self, why: &str) -> ! {
        let mut trace = String::new();
        for (i, e) in self.trace.iter().enumerate() {
            let _ = writeln!(trace, "  {i}: {e}");
        }
        panic!("{why}\n{trace}");
    }

    fn check(&self, ok: bool, why: impl FnOnce() -> String) {
        if !ok {
            self.fail(&why());
        }
    }

    fn op_id(&self, op: &Arc<ChannelPut>) -> usize {
        (self.ops.iter())
            .position(|o| Arc::ptr_eq(o, op))
            .expect("a known op")
    }

    /// The ops of the channel's put and of the one behind it.
    fn puts(&self) -> [Option<usize>; 2] {
        let out = self.channel.outbox.lock();
        [&out.put, &out.second].map(|put| put.as_ref().map(|slot| self.op_id(&slot.op)))
    }

    fn spawned(&mut self, real: impl IntoIterator<Item = Sending>, model: Vec<usize>, what: &str) {
        let real: Vec<_> = real.into_iter().collect();
        let first = self.ops.len();
        self.check(
            (first..first + real.len()).eq(model.iter().copied()),
            || format!("{what}: real puts started {}, model {model:?}", real.len()),
        );
        for sending in real {
            let op = self.ops.len();
            self.trace.push(format!("  op {op} starts"));
            self.ops.push(sending.op.clone());
            let client = Client(self.world.clone());
            self.tasks.push(Task {
                op,
                run: Box::pin(async move { send_put(&client, "PV", sending, None).await }),
                woken: Arc::new(Woken(AtomicBool::new(true))),
                phase: Phase::Idle,
                init: None,
                read: None,
            });
        }
    }

    fn woken(&self) -> Vec<usize> {
        (0..self.tasks.len())
            .filter(|&i| self.tasks[i].woken.0.load(Ordering::SeqCst))
            .collect()
    }

    /// Run a woken task until it waits again, and the model through what its
    /// op did.
    fn poll(&mut self, i: usize) {
        let task = &mut self.tasks[i];
        let op = task.op;
        task.woken.0.store(false, Ordering::SeqCst);
        let waker = Waker::from(task.woken.clone());
        let ended = (task.run.as_mut())
            .poll(&mut Context::from_waker(&waker))
            .is_ready();
        self.trace.push(format!("op {op} runs"));
        let events = std::mem::take(&mut self.world.lock().events);
        let mut events = events.into_iter().peekable();
        self.model.arrange();
        if let Some(anew) = self.model.overdue(op) {
            self.trace.push("  asks anew".into());
            self.written_first.clear();
            self.spawned(started(&mut events), vec![anew], "overdue");
        }
        let mut phase = self.tasks[i].phase;
        if phase == Phase::Waits {
            phase = self.builds(i, &mut events);
        }
        while let Some(event) = events.next() {
            if matches!(event, Event::Lost | Event::Refused(_) | Event::Read { .. }) {
                self.model.waits_for(op, None);
            }
            match event {
                Event::Began(asked) => {
                    self.trace.push(format!("  asks {asked:?}"));
                    let model = self.model.ask(op);
                    self.check(Some(asked) == model, || {
                        format!("op {op}: real request {asked:?}, model {model:?}")
                    });
                    phase = Phase::Initing;
                    self.tasks[i].init = None;
                }
                Event::Asks(init) => {
                    self.tasks[i].init = Some(init);
                    self.model.waits_for(op, Some(self.model.written));
                }
                Event::Reads => {
                    self.trace.push("  asks for its readback".into());
                    self.model.reads(op);
                }
                Event::Lost => {
                    self.trace.push("  its INIT is lost".into());
                    self.written_first.clear();
                    phase = Phase::Idle;
                }
                Event::Refused(why) => {
                    self.trace.push(format!("  {why:?}"));
                    self.written_first.clear();
                    let model = self.model.land(op, why, false);
                    self.spawned(started(&mut events), model, "INIT refused");
                    phase = Phase::Idle;
                }
                Event::Read {
                    asked,
                    binding,
                    present,
                } => {
                    self.tasks[i].read = Some((asked, binding, present));
                    phase = self.builds(i, &mut events);
                }
                Event::Over(at) => {
                    let answer = self.answers.get(&at).cloned();
                    self.trace.push(format!("  DATA {at}: {answer:?}"));
                    let model = match answer {
                        Some(outcome) => self.model.land(op, outcome, true),
                        None if self.model.owed(at) => {
                            self.written_first.clear();
                            self.model.lost(at)
                        }
                        // What it sent went again with the DATA that ended it.
                        None => Vec::new(),
                    };
                    self.spawned(started(&mut events), model, "reply");
                    phase = Phase::Idle;
                }
                Event::Sent { at, values, .. } => {
                    self.fail(&format!("op {op}: real DATA {at} {values:?}, model none"))
                }
                Event::Spawned(sending) => self.spawned([sending], Vec::new(), "no event"),
                Event::Behind(_) => self.fail(&format!("op {op}: no build")),
            }
        }
        self.tasks[i].phase = phase;
        if ended {
            self.trace.push(format!("  op {op} ends"));
            self.check(self.model.is_second(op).is_none(), || {
                format!("op {op}'s task ended while it held the slot")
            });
            self.tasks.remove(i);
        }
    }

    /// Whether the second put waits for the channel's, however often it began
    /// anew since that one asked.
    fn waits(&self, passes: bool) -> bool {
        let first = self.model.put.as_ref();
        self.world.lock().waits(passes) && first.is_none_or(|first| !first.is_overdue)
    }

    /// The task's op builds its DATA of its readback, or waits to.
    fn builds(&mut self, i: usize, events: &mut Events) -> Phase {
        let op = self.tasks[i].op;
        let (asked, binding, present) = self.tasks[i].read.take().expect("a readback");
        let Some(second) = self.model.is_second(op) else {
            return Phase::Idle;
        };
        if second && self.model.alive[binding] {
            let waits = self.waits(self.model.passes(asked));
            match events.next() {
                Some(Event::Behind(false)) if !waits => {
                    self.trace.push("  goes first".into());
                    self.written_first.clear();
                }
                Some(Event::Behind(true)) if waits => {
                    self.trace.push("  waits".into());
                    self.tasks[i].read = Some((asked, binding, present));
                    return Phase::Waits;
                }
                _ => self.fail(&format!("op {op}: waits {waits}")),
            }
        }
        let (marked, shut) = {
            let world = self.world.lock();
            (world.marked != Marked::Nothing, world.is_shut(binding))
        };
        let (built, ops) = (self.model).build(op, asked, binding, &present, marked, shut);
        self.trace.push(format!("  builds {built:?}"));
        let MBuild::Sent {
            at,
            sent,
            superseded,
        } = built
        else {
            // It may ask anew: for more than it asked before, or of a target
            // that has a newer value.
            self.written_first.clear();
            self.spawned(started(events), ops, "nothing built");
            return Phase::Idle;
        };
        match events.next() {
            Some(Event::Sent {
                at: real_at,
                values,
                superseded: ended,
            }) if (real_at, &values, &ended) == (at, &sent, &superseded) => {}
            Some(Event::Sent {
                at,
                values,
                superseded,
            }) => self.fail(&format!(
                "op {op}: real DATA {at} {values:?} over {superseded:?}"
            )),
            _ => self.fail(&format!("op {op}: no real DATA")),
        }
        for (leaf, value) in &sent {
            let value = order(value);
            let read = value == order(&present[leaf]);
            self.check(read || !self.told.contains(&(binding, leaf, value)), || {
                format!("DATA {at} sends {value} to {leaf} again, known stored")
            });
        }
        self.check_ends(at, &superseded);
        self.check_first(at);
        self.spawned(started(events), ops, "DATA sent");
        Phase::Sent(at)
    }

    /// A server may drop a DATA `at` ends before it processes it: each leaf
    /// that wrote is written by `at` or one sent since and still out, and so
    /// is it processed, but for one that waited.
    fn check_ends(&mut self, at: u64, over: &[u64]) {
        for by in over {
            let ended = &self.sent[by];
            let since = |proc: ProcMode| {
                (self.model.in_the_way().into_iter())
                    .filter(move |(at, d)| at > by && (proc != ProcMode::Pp || d.proc == proc))
                    .map(|(_, data)| data)
            };
            let written: Leaves = since(ProcMode::Default).flat_map(|d| d.writes()).collect();
            self.check(ended.writes().is_subset(&written), || {
                format!("DATA {at} ends {by}, a leaf of which none has written since")
            });
            let processed: Leaves = (since(ended.proc).flat_map(|d| &d.processes))
                .copied()
                .collect();
            // Of one that waited, no newer value stands for what is written
            // over: but what went along is to be processed.
            let along = (self.model.datas[&at].carries.iter())
                .filter(|new| ended.carries.iter().any(|c| c.order == new.order));
            let along: Leaves = along.flat_map(|c| &c.leaves).copied().collect();
            let of = match ended.block {
                true => &ended.processes & &along,
                false => ended.processes.clone(),
            };
            self.check(of.is_subset(&processed), || {
                format!("DATA {at} ends {by}, a leaf of which none has processed since")
            });
        }
        self.sent.insert(at, self.model.datas[&at].clone());
    }

    /// Another channel's write went behind the INITs out: no write that waited
    /// with one of them is stored behind it.
    fn check_first(&mut self, at: u64) {
        let init = self.world.lock().data(at).op;
        let carries = &self.model.datas[&at].carries;
        for order in carries.iter().map(|c| c.order) {
            let Some((last, held)) = self.written_first.remove(&order) else {
                continue;
            };
            let left = (held.iter()).any(|held| carries.iter().all(|c| c.order != *held));
            self.check(init <= last || left, || {
                format!("write {order} goes by INIT {init}, behind another channel's {last}")
            });
        }
    }

    fn real_view(&self) -> BTreeMap<usize, View> {
        let out = self.channel.outbox.lock();
        let world = self.world.lock();
        let show = |w: &Write| {
            let value = match &w.put.value {
                QueuedPut::Str(s) => Some(s.clone()),
                QueuedPut::Forward => None,
                QueuedPut::Field(PvField::Structure(s)) => match &s.fields[0].1 {
                    PvField::Scalar(ScalarValue::String(s)) => Some(s.to_string()),
                    member => unreachable!("wrote {member:?}"),
                },
                QueuedPut::Field(_) => Some(EMPTY.into()),
                QueuedPut::Forms(_) => unreachable!("the model stages chosen values"),
            };
            let order = self.orders.binary_search(&w.order).expect("a write made") + 1;
            (order as u64, w.field.clone(), value)
        };
        let sent = |data: &Data| Sent {
            binding: (world.bindings.iter())
                .position(|b| b.life.same_binding(&data.on))
                .expect("a known binding"),
            at: data.at,
        };
        (out.writes.iter())
            .map(|(serial, lw)| {
                let link = (self.links.iter().position(|l| l.serial == *serial)).expect("a link");
                let taken = lw.taken.as_ref().map(|(w, taken)| {
                    let (o, f, v) = show(w);
                    let state = match taken {
                        Taken::Queued => State::Queued,
                        Taken::Sent(data) => State::Sent(sent(data)),
                    };
                    (o, f, v, state)
                });
                let next = lw.next.as_ref().map(show);
                (link, (lw.staged.as_ref().map(show), taken, next))
            })
            .collect()
    }

    /// What holds whatever the tasks have still to see.
    fn compare(&mut self) {
        self.model.arrange();
        let real = self.real_view();
        let model = self.model.view();
        self.check(real == model, || {
            format!("writes differ\n  real:  {real:?}\n  model: {model:?}")
        });
        let mut staged: Vec<_> = {
            let out = self.channel.outbox.lock();
            out.staged().map(|w| (w.order, w.run)).collect()
        };
        staged.sort_unstable();
        self.check(
            (staged.iter()).is_sorted_by_key(|(_, run)| run.unwrap_or(u64::MAX)),
            || format!("{staged:?}: an older write goes behind a newer one"),
        );
        let out: Vec<u64> = {
            let out = self.channel.outbox.lock();
            out.unanswered.iter().map(|u| u.data.at).collect()
        };
        self.check(out.iter().eq(self.model.datas.keys()), || {
            let model: Vec<_> = self.model.datas.keys().collect();
            format!("unanswered: real {out:?}, model {model:?}")
        });
        let puts = self.puts();
        let model = [&self.model.put, &self.model.second];
        let ops = model.map(|put| put.as_ref().map(|put| put.op));
        self.check(puts == ops, || {
            format!("puts: real {puts:?}, model {ops:?}")
        });
        // An op whose reply is read, and whose task has still to run, ends it.
        let lands =
            (self.tasks.iter()).any(|t| matches!(t.phase, Phase::Sent(at) if !self.model.owed(at)));
        self.check(puts[0].is_none() || self.model.owes() || lands, || {
            format!("op {puts:?} holds the slot owing nothing")
        });
        for put in model.into_iter().flatten() {
            let stands = self.ops[put.op].owed.order();
            let stands = self.orders.binary_search(&stands).map(|at| at as u64 + 1);
            self.check(stands == Ok(put.order), || {
                format!("op {} goes at {stands:?}, model {}", put.op, put.order)
            });
        }
        self.check_done();
        self.check_waited();
        for id in 0..self.waited.len() {
            if self.waited[id].1.is_none()
                && let Some(rx) = self.waited[id].0.as_mut()
            {
                match rx.try_recv() {
                    Ok((r, _)) => self.waited[id].1 = Some(outcome_of(&r)),
                    Err(oneshot::error::TryRecvError::Closed) => {
                        self.waited[id].1 = Some(Outcome::Dropped)
                    }
                    Err(oneshot::error::TryRecvError::Empty) => {}
                }
            }
            let (real, model) = (&self.waited[id].1, &self.model.waiters[id]);
            self.check(real == model, || {
                format!("waiter {id}: real {real:?}, model {model:?}")
            });
        }
    }

    /// Every woken task has run.
    fn settle(&mut self, rng: &mut Rng) {
        loop {
            // No op but an ended one is left on a binding that is shut.
            if self.world.lock().bindings.iter().any(|b| b.shut) {
                self.lose(rng);
            }
            let woken = self.woken();
            if woken.is_empty() {
                break;
            }
            self.poll(woken[rng.below(woken.len())]);
            self.compare();
        }
        self.check_quiet();
    }

    /// What holds with no task left to run.
    fn check_quiet(&self) {
        let phase = |op| {
            let task = self.tasks.iter().find(|t| t.op == op);
            task.map(|t| t.phase)
        };
        if let Some(holder) = self.model.holder() {
            let asks = self.model.request(holder);
            self.check(
                asks.is_none() || phase(holder) == Some(Phase::Initing),
                || format!("op {holder} has a DATA to send and sends no INIT"),
            );
            if let Some(second) = &self.model.second {
                let waits = (self.tasks.iter()).any(|t| {
                    let passes = (t.read.as_ref()).is_none_or(|(a, ..)| self.model.passes(*a));
                    let waits = t.phase == Phase::Waits && self.waits(passes);
                    t.op == second.op && waits
                });
                self.check(waits || phase(second.op) == Some(Phase::Initing), || {
                    format!("op {} goes by no INIT, and waits for none", second.op)
                });
            }
        } else {
            let goes = self.model.going();
            let stranded = (goes.iter()).find(|g| !(g.w.retry && self.model.unsent));
            self.check(stranded.is_none(), || {
                format!("no put will send {:?}", stranded.map(|g| &g.w))
            });
            let kept = self.model.kept_back();
            self.check(kept.is_none() || self.model.aborted, || {
                format!("{kept:?} is kept back behind no put")
            });
        }
        // An older put's overdue request is given up on the newer's answer.
        let newest = self.model.second.as_ref().or(self.model.put.as_ref());
        if let Some(put) = newest.filter(|put| put.is_overdue) {
            let mut left = [false, true].map(|second| self.model.going_of(second));
            let going = left.iter_mut().flatten().map(|g| &g.w);
            let started = Some(self.model.started);
            let mut waiting = going.chain(self.model.kept_back());
            let later = waiting.find(|w| Some(w.order) > put.asked && Some(w.order) <= started);
            self.check(later.is_none(), || {
                format!("{later:?} waits for what op {} asked before it", put.op)
            });
        }
        let mut replaced = 0;
        for task in &self.tasks {
            let holds = self.model.is_second(task.op).is_some();
            let Phase::Sent(at) = task.phase else {
                self.check(holds, || format!("op {} idles, replaced", task.op));
                continue;
            };
            replaced += usize::from(!holds);
            self.check(holds || self.model.owed(at), || {
                format!("op {} waits for a reply no one is owed", task.op)
            });
        }
        for (at, _) in self.model.in_the_way() {
            let waits = self.tasks.iter().any(|t| t.phase == Phase::Sent(at));
            self.check(waits, || {
                format!("DATA {at} has no op left to read its reply")
            });
        }
        // To each leaf the newest value, the newest PP and the newest
        // processing at all.
        let most = 3 * LEAVES.len();
        self.check(replaced <= most, || {
            format!("{replaced} replaced ops live, not {most}")
        });
    }

    /// A server holds a `block` DATA back and no other: what one sends must be
    /// in no newer DATA's writes, or its older value is stored last.
    fn check_waited(&self) {
        let out = self.model.in_the_way();
        for (i, (at, waited)) in out.iter().enumerate().filter(|(_, (_, d))| d.block) {
            for (by, newer) in &out[i + 1..] {
                self.check(waited.leaves.is_disjoint(&newer.writes()), || {
                    format!("DATA {by} writes what {at} sends, which waits")
                });
            }
        }
    }

    /// What a write told done wrote is in the store, or something newer is.
    fn check_done(&self) {
        let world = self.world.lock();
        for (leaf, &done) in &self.model.done {
            let has = order(&world.store[leaf]);
            let content = content(&world.store[leaf]).trim_end_matches(ALTERED);
            if has < done && content != self::content(&value_of(done, self.contents)) {
                drop(world);
                self.fail(&format!(
                    "{leaf} is write {has}'s, though write {done} was done"
                ));
            }
        }
    }

    fn write(&mut self, rng: &mut Rng) {
        let link = self.link(rng);
        let to = match &self.links[link] {
            l if l.mixes => a_field(rng),
            l => l.field,
        };
        self.write_to(link, to, rng);
    }

    fn link(&mut self, rng: &mut Rng) -> usize {
        let here: Vec<usize> = (0..self.links.len())
            .filter(|&l| self.links[l].here)
            .collect();
        if here.is_empty() || here.len() < LINKS && rng.one_in(6) {
            self.links.push(Link {
                serial: LinkSerial::new(),
                field: a_field(rng),
                mixes: rng.one_in(4),
                here: true,
            });
            self.links.len() - 1
        } else {
            here[rng.below(here.len())]
        }
    }

    fn write_to(&mut self, link: usize, to: Option<&'static str>, rng: &mut Rng) {
        let single = self.world.lock().single;
        let to = to.map(|field| if single && field != "nope" { "" } else { field });
        let retry = rng.one_in(2);
        let order = self.model.written + 1;
        let (field, value, proc) = match to {
            None => ("", None, ProcMode::Pp),
            Some(field) => {
                let value = match rng.below(10) {
                    0 if !STRUCTURES.contains(&field) => EMPTY.into(),
                    1 => format!("{BAD}{order}"),
                    2 => format!("{UNSENDABLE}{order}"),
                    _ => value_of(order, self.contents),
                };
                let proc = [ProcMode::Default, ProcMode::Npp, ProcMode::Pp][rng.below(3)];
                (field, Some(value), self.proc.unwrap_or(proc))
            }
        };
        let (block, defer) = (rng.below(5) < self.waits, rng.one_in(4));
        let w = MWrite {
            order: 0,
            field,
            value,
            proc,
            retry,
            waiters: Vec::new(),
            run: None,
        };
        self.put(link, w, block, defer);
    }

    fn put(&mut self, link: usize, w: MWrite, block: bool, defer: bool) {
        self.trace.push(format!(
            "write {} link {link} {:?}={:?} retry {} block {block} defer {defer} {:?}",
            self.model.written + 1,
            w.field,
            w.value,
            w.retry,
            w.proc
        ));
        let staged = StagedPut {
            value: match &w.value {
                None => QueuedPut::Forward,
                Some(v) if v == EMPTY => QueuedPut::Field(PvField::ScalarArray(Vec::new())),
                Some(v) if STRUCTURES.contains(&w.field) && !v.starts_with(BAD) => {
                    QueuedPut::Field(structure(w.field, v))
                }
                Some(v) => QueuedPut::Str(v.clone()),
            },
            proc: w.proc,
            block,
            retry: w.retry,
        };
        let writer = Writer::Own(self.links[link].serial);
        let found = self.model.found;
        let real = (self.channel).write(writer, w.field, staged, defer, || found);
        let (made, splits) = {
            let out = self.channel.outbox.lock();
            let writes = out.writes.get(&self.links[link].serial);
            let made = writes.filter(|_| real.is_ok()).and_then(|writes| {
                let taken = writes.taken.as_ref().map(|(w, _)| w);
                Some(
                    (writes.staged.as_ref())
                        .or(writes.next.as_ref())
                        .or(taken)?
                        .order,
                )
            });
            (made, made == Some(out.run))
        };
        let model = self.model.write(link, w, block, defer, splits);
        match (real, model) {
            (Err(Refused::Disconnected), Err(Outcome::Disconnected)) => {}
            (Ok(written), Ok((op, waiter))) => {
                self.check(written.waited.is_some() == waiter.is_some(), || {
                    "a waiter differs".into()
                });
                self.orders.push(made.expect("the write is in"));
                if waiter.is_some() {
                    self.waited.push((written.waited, None));
                }
                self.spawned(written.sending.into_iter().flatten(), op, "write");
            }
            (real, model) => self.fail(&format!(
                "write: real {}, model {}",
                if real.is_ok() { "staged" } else { "refused" },
                if model.is_ok() { "staged" } else { "refused" }
            )),
        }
    }

    /// The server reads one more message of the binding.
    fn read(&mut self, rng: &mut Rng) -> bool {
        let live = self.world.lock().live();
        live.is_some_and(|binding| self.read_on(binding, rng))
    }

    /// It finishes a DATA it reads the DESTROY_REQUEST of, or not: one it
    /// holds back is never stored, and one it is at holds the record no
    /// longer.
    fn read_on(&mut self, binding: usize, rng: &mut Rng) -> bool {
        let mut world = self.world.lock();
        let Some(msg) = world.bindings[binding].to_server.pop_front() else {
            return false;
        };
        self.trace.push(format!("server reads {msg:?}"));
        let op = match msg {
            Msg::Init(op) => {
                world.reading.push((op, Reading::Init));
                return true;
            }
            Msg::Get(op) => {
                let reading = match rng.one_in(2) {
                    true => Reading::Taken(world.store.clone()),
                    false => Reading::Get,
                };
                world.reading.push((op, reading));
                return true;
            }
            Msg::Data(at) => {
                world.flying.insert(at);
                return true;
            }
            Msg::Destroy(op) => op,
        };
        world.reading.retain(|(r, _)| *r != op);
        let at = (world.flying.iter().copied()).find(|&at| world.data(at).op == op);
        if let Some(at) = at {
            world.held.take_if(|held| *held == Held::By(at));
            let finishes = world.servable().contains(&at) && rng.one_in(2);
            world.flying.remove(&at);
            drop(world);
            if finishes {
                self.store(at);
            }
        }
        true
    }

    /// The server finishes DATA `at`. No leaf goes back to an older value, but
    /// from another client's.
    fn store(&mut self, at: u64) {
        self.trace.push(format!("  DATA {at} stored"));
        let world = self.world.lock();
        let data = world.data(at).clone();
        let made_of = |value: &str| match world.alters {
            true => format!("{}{ALTERED}", value.trim_end_matches(ALTERED)),
            false => value.into(),
        };
        let contents = self.contents;
        let mut back = None;
        let mut stored = Values::new();
        for (leaf, value) in &data.values {
            let (new, old) = (order(value), order(&world.store[leaf]));
            let past = self.past.entry(leaf).or_default();
            let newest = past.newest;
            let made = made_of(value);
            let other = content(&made) != content(&world.store[leaf]);
            // One read before the newest that is none other counts as that.
            let as_newest = made_of(&value_of(newest, contents));
            let repeats = content(&as_newest) == content(&made);
            if other || new > old {
                let counts = repeats && new < newest;
                stored.insert(leaf, if counts { as_newest } else { made });
            }
            let first = |value| past.first.get(value).copied().unwrap_or(usize::MAX);
            let back_to = new < newest && !repeats || first(&new) < first(&old) && old < THEIRS;
            if back_to && other {
                back = Some(format!("{leaf} goes back from {old} to {new}"));
            }
            past.store(new);
            if (newest..THEIRS).contains(&new) {
                past.newest = new;
            }
        }
        drop(world);
        if let Some(why) = back {
            self.fail(&why);
        }
        self.world.lock().store.extend(stored);
    }

    /// Another client's put.
    fn put_theirs(&mut self, leaf: &'static str) {
        let value = THEIRS + self.theirs;
        self.theirs += 1;
        self.trace.push(format!("another client's {leaf}={value}"));
        self.past.entry(leaf).or_default().store(value);
        self.world.lock().store.insert(leaf, value.to_string());
    }

    /// The server answers an op's INIT or reads the target for it, or refuses.
    fn readback(&mut self, rng: &mut Rng) -> bool {
        let reads = self.world.lock().reading.len();
        if reads > 0 {
            let failed = [
                Outcome::Refused("INIT refused".into()),
                Outcome::Unreadable("INIT garbled".into()),
                Outcome::Unsent,
            ];
            let why = rng.one_in(6).then(|| failed[rng.below(3)].clone());
            self.answer_read(rng.below(reads), why);
        }
        reads > 0
    }

    fn answer_read(&mut self, i: usize, failed: Option<Outcome>) {
        let mut world = self.world.lock();
        let (op, reads) = world.reading.swap_remove(i);
        let read = match (failed, reads) {
            (Some(why), _) => Err(why),
            (None, Reading::Init) => Ok(None),
            (None, Reading::Get) => Ok(Some(world.store.clone())),
            (None, Reading::Taken(values)) => Ok(Some(values)),
        };
        self.trace.push(format!("server answers {op}: {read:?}"));
        world.answer(op, Reply::Read(read));
    }

    /// The server finishes a DATA, whichever, or a `block` one all but its
    /// processing.
    fn serve(&mut self, rng: &mut Rng) -> bool {
        let ready = self.world.lock().servable();
        if ready.is_empty() {
            return false;
        }
        let at = ready[rng.below(ready.len())];
        let holds = {
            let world = self.world.lock();
            let data = world.data(at);
            data.block && world.held.is_none() && world.to_the_record(data)
        };
        if holds && rng.one_in(2) {
            self.store(at);
            self.world.lock().held = Some(Held::By(at));
        } else {
            self.serve_data(at, rng);
        }
        true
    }

    fn serve_data(&mut self, at: u64, rng: &mut Rng) {
        let outcome = if rng.one_in(5) {
            Outcome::Refused("DATA refused".into())
        } else {
            self.store(at);
            match rng.one_in(8) {
                true => Outcome::Unreadable("DATA garbled".into()),
                false => Outcome::Ok,
            }
        };
        self.answer(at, outcome);
    }

    fn answer(&mut self, at: u64, outcome: Outcome) {
        self.trace
            .push(format!("server answers DATA {at}: {outcome:?}"));
        let mut world = self.world.lock();
        world.flying.remove(&at);
        let op = world.data(at).op;
        world.answer(op, Reply::Done(outcome));
    }

    fn hold(&mut self) -> bool {
        let mut world = self.world.lock();
        if world.held.is_some() {
            return false;
        }
        self.trace.push("held from elsewhere".into());
        world.held = Some(Held::Elsewhere);
        true
    }

    fn release(&mut self) -> bool {
        let held = self.world.lock().held.take();
        if let Some(held) = held {
            self.trace.push(format!("{held:?} lets go"));
        }
        if let Some(Held::By(at)) = held {
            self.answer(at, Outcome::Ok);
        }
        held.is_some()
    }

    /// The client reads one more reply, which counts from now on. One to an op
    /// it cancelled goes nowhere.
    fn deliver(&mut self) -> bool {
        let mut world = self.world.lock();
        let reply = (world.live()).and_then(|b| world.bindings[b].to_client.pop_front());
        let Some((op, reply)) = reply else {
            return false;
        };
        self.trace.push(format!("client reads {op}'s reply"));
        let Some(op) = world.ops.get_mut(&op).filter(|op| !op.over) else {
            return true;
        };
        op.got = Some(reply.clone());
        if let Some(waker) = op.waker.take() {
            waker.wake();
        }
        if let Reply::Done(outcome) = reply {
            let at = op.at.expect("its DATA");
            if outcome == Outcome::Ok {
                let data = world.data(at);
                let has =
                    |(leaf, value): (&&'static str, &String)| (data.binding, *leaf, order(value));
                self.told.extend(data.values.iter().map(has));
            }
            self.model.take_in(at, &outcome);
            self.answers.insert(at, outcome);
        }
        true
    }

    /// The client reads some replies, and what is done next is the first to
    /// look at them.
    fn deliver_some(&mut self, rng: &mut Rng) -> bool {
        let read = (0..1 + rng.below(3)).take_while(|_| self.deliver()).count();
        if read > 0 {
            match rng.below(8) {
                0..4 => {}
                4 => {
                    self.lose(rng);
                }
                _ => {
                    self.run_one(rng);
                }
            }
        }
        read > 0
    }

    /// The circuit no longer sends, and no one has noticed.
    fn shut(&mut self) -> bool {
        let mut world = self.world.lock();
        let live = world.live().filter(|&b| !world.bindings[b].shut);
        if let Some(binding) = live {
            world.bindings[binding].shut = true;
            self.trace.push(format!("binding {binding} sends no more"));
        }
        live.is_some()
    }

    /// The binding ends, its circuit or not. What the server had of it is
    /// stored, or gone by the next.
    fn lose(&mut self, rng: &mut Rng) -> bool {
        let live = self.world.lock().live();
        let Some(binding) = live else {
            return false;
        };
        self.trace.push(format!("binding {binding} ends"));
        self.written_first.clear();
        self.model.alive[binding] = false;
        let unread = {
            let mut world = self.world.lock();
            let lost = &mut world.bindings[binding];
            lost.alive.store(false, Ordering::SeqCst);
            lost.shut = false;
            lost.to_client.clear();
            let unread = lost.to_server.len();
            world.wake_waiting();
            let ops: Vec<u32> = world.ops.keys().copied().collect();
            for op in ops {
                world.cancel(op);
            }
            unread
        };
        for _ in 0..rng.below(unread + 1) {
            self.read_on(binding, rng);
        }
        let servable = self.world.lock().servable();
        for at in servable {
            if rng.one_in(2) {
                self.store(at);
            }
        }
        let mut world = self.world.lock();
        world.bindings[binding].to_server.clear();
        world.held.take_if(|held| matches!(held, Held::By(_)));
        world.flying.clear();
        world.reading.clear();
        true
    }

    /// The channel is bound again, whoever has seen that it was not.
    fn bind(&mut self) -> bool {
        let mut world = self.world.lock();
        if world.live().is_some() {
            return false;
        }
        let alive = Arc::new(AtomicBool::new(true));
        let life = OpLife::for_test(alive.clone());
        self.trace.push(format!("binding {}", world.bindings.len()));
        world.bindings.push(Binding {
            alive,
            life,
            shut: false,
            to_server: VecDeque::new(),
            to_client: VecDeque::new(),
        });
        self.model.alive.push(true);
        world.waiting.drain(..).for_each(Waker::wake);
        true
    }

    fn monitor_down(&mut self) -> bool {
        if !self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor down".into());
        self.written_first.clear();
        let real = self.channel.down("PV").expect("the channel was up");
        let model = self.model.down();
        self.spawned(real.into_iter().flatten(), model, "monitor down");
        true
    }

    fn monitor_end(&mut self) {
        self.trace.push("monitor end".into());
        self.written_first.clear();
        let real = self.channel.ended("PV");
        let model = self.model.end_monitor();
        self.spawned(real.into_iter().flatten(), model, "monitor end");
    }

    /// The task that watches the channel's server looks at it.
    fn lost_early(&mut self) {
        self.trace.push("server looked at".into());
        self.written_first.clear();
        let found = self.model.found;
        let real = self.channel.lose_early("PV", || found);
        let model = self.model.lose_early();
        self.spawned(real.into_iter().flatten(), model, "server looked at");
    }

    /// The monitor's first value since, of this binding or of the last.
    fn connect(&mut self) -> bool {
        if self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor up".into());
        let real = self.channel.connect();
        let model = self.model.connect();
        self.spawned(real.into_iter().flatten(), model, "connect");
        true
    }

    /// The task of a put drops before it sends its DATA, as an abort would.
    fn drop_holder(&mut self) -> bool {
        let is = |t: &Task| !matches!(t.phase, Phase::Sent(_));
        let Some(i) =
            (self.tasks.iter()).position(|t| self.model.is_second(t.op).is_some() && is(t))
        else {
            return false;
        };
        let op = self.tasks[i].op;
        self.trace
            .push(format!("op {}: task dropped", self.tasks[i].op));
        self.written_first.clear();
        drop(self.tasks.remove(i));
        self.model.drop_holder(op);
        true
    }

    fn detach(&mut self, rng: &mut Rng) -> bool {
        let here: Vec<usize> = (0..self.links.len())
            .filter(|&l| self.links[l].here)
            .collect();
        if here.is_empty() {
            return false;
        }
        self.leave(here[rng.below(here.len())]);
        true
    }

    fn leave(&mut self, link: usize) {
        self.links[link].here = false;
        self.trace.push(format!("detach link {link}"));
        self.written_first.clear();
        let real = self.channel.detach(self.links[link].serial);
        let model = self.model.detach(link);
        self.spawned(real.into_iter().flatten(), model, "detach");
    }

    /// The client's timeout passes for what one of the channel's puts asked.
    fn overdue(&mut self, second: bool) -> bool {
        let put = self.model.slot(second).as_mut();
        let Some(put) = put.filter(|put| put.asked.is_some() && !put.is_overdue) else {
            return false;
        };
        put.is_overdue = true;
        self.trace.push(format!("op {} is overdue", put.op));
        let op = &self.ops[put.op];
        let asked = op.owed.asked().map(PutState::NewerWaits);
        let now = task::Instant::now();
        op.owed.asks(Some(now));
        op.state.send_if_modified(|state| {
            let waits = Some(*state) == asked;
            if waits {
                *state = PutState::NewerWaits(now);
            }
            waits
        });
        self.world.lock().wake_waiting();
        true
    }

    /// Another channel writes.
    fn elsewhere(&mut self) {
        self.trace.push("another channel writes".into());
        WRITES.fetch_add(1, Ordering::Relaxed);
        let last = self.world.lock().ioid;
        for task in self.tasks.iter().filter(|_| self.model.up) {
            let waits = matches!(task.phase, Phase::Initing | Phase::Waits);
            let Some(second) = self.model.is_second(task.op).filter(|_| waits) else {
                continue;
            };
            let going = self.model.going_of(second);
            let held: Vec<_> = going.iter().map(|g| g.w.order).collect();
            let stored = |g: &&MGoing| g.w.proc == ProcMode::Npp && !g.is_over();
            for g in going.iter().filter(stored).filter(|_| task.init.is_some()) {
                let first = (last, held.clone());
                self.written_first.entry(g.w.order).or_insert(first);
            }
        }
    }

    /// Whether the channel's put has a place ahead of the second's.
    fn is_ahead(&mut self, ahead: bool) {
        self.trace.push(format!("ahead {ahead}"));
        let mut world = self.world.lock();
        world.ahead = ahead;
        if !ahead {
            world.wake_waiting();
        }
    }

    fn run_one(&mut self, rng: &mut Rng) -> bool {
        let woken = self.woken();
        if !woken.is_empty() {
            self.poll(woken[rng.below(woken.len())]);
        }
        !woken.is_empty()
    }

    fn step(&mut self, rng: &mut Rng) {
        let all: usize = self.weights.iter().map(|(_, weight)| weight).sum();
        loop {
            let mut at = rng.below(all);
            let next = self.weights.iter().find(|(_, weight)| {
                let here = at < *weight;
                at = at.wrapping_sub(*weight);
                here
            });
            let done = match next.expect("a step").0 {
                Step::Write => {
                    self.write(rng);
                    true
                }
                Step::Run => self.run_one(rng),
                Step::Read => self.read(rng),
                Step::Readback => self.readback(rng),
                Step::Serve => self.serve(rng),
                Step::Deliver => self.deliver_some(rng),
                Step::Settle => {
                    self.settle(rng);
                    true
                }
                Step::Bind => self.bind(),
                Step::Connect => self.connect(),
                Step::Release => self.release(),
                Step::Hold => self.hold(),
                Step::Detach => self.detach(rng),
                Step::Lose => self.lose(rng),
                Step::Shut => self.shut(),
                Step::MonitorDown => self.monitor_down(),
                Step::MonitorEnd => {
                    self.monitor_end();
                    true
                }
                Step::Server => {
                    self.model.found = !self.model.found;
                    self.trace.push(format!("found {}", self.model.found));
                    true
                }
                Step::LostEarly => {
                    self.lost_early();
                    true
                }
                Step::DropHolder => self.drop_holder(),
                Step::Theirs => {
                    self.put_theirs(LEAVES[rng.below(LEAVES.len())]);
                    true
                }
                Step::Race => {
                    self.race(rng);
                    true
                }
                Step::Pass => {
                    let ahead = self.world.lock().ahead;
                    self.is_ahead(!ahead);
                    true
                }
                Step::Elsewhere => {
                    self.elsewhere();
                    true
                }
                Step::Overdue => self.overdue(rng.one_in(2)),
            };
            if done {
                break;
            }
        }
        self.compare();
    }

    /// The puts go on, no DATA answered, until none can or a readback `is_out`.
    fn sends(&mut self, rng: &mut Rng, is_out: fn(&World) -> bool) {
        loop {
            self.settle(rng);
            let out = is_out(&self.world.lock());
            if out || !(self.read(rng) || self.readback(rng) || self.deliver()) {
                break;
            }
            self.compare();
        }
    }

    /// DATAs out to two fields, each write a link's of its own, so that a later
    /// one writes over a part of an earlier one.
    fn pile(&mut self, rng: &mut Rng) {
        while let Some(link) = self.links.iter().position(|l| l.here)
            && self.links.iter().filter(|l| l.here).count() > LINKS
        {
            self.leave(link);
        }
        let fields = [
            ["", "control"],
            ["control", "alarm"],
            ["alarm.severity", ""],
            ["alarm", "alarm.severity"],
        ][rng.below(4)];
        for _ in 0..4 + rng.below(3) {
            self.links.push(Link {
                serial: LinkSerial::new(),
                field: Some(fields[rng.below(2)]),
                mixes: false,
                here: true,
            });
            let link = self.links.len() - 1;
            self.write_to(link, self.links[link].field, rng);
            self.sends(rng, |_| false);
        }
    }

    fn race_to_one(&mut self, rng: &mut Rng) {
        let field = match self.world.lock().single {
            true => "",
            false => ["", "alarm.severity", "control"][rng.below(3)],
        };
        for proc in &[ProcMode::Pp, ProcMode::Default, ProcMode::Npp][rng.below(3)..] {
            let w = MWrite {
                order: 0,
                field,
                value: Some(value_of(self.model.written + 1, self.contents)),
                proc: *proc,
                retry: rng.one_in(2),
                waiters: Vec::new(),
                run: None,
            };
            let link = self.link(rng);
            self.put(link, w, false, false);
            self.sends(rng, |_| false);
        }
    }

    /// The server answers some of the DATAs out while a put's readback is: of
    /// those to one field as many as can be out, or of some to any.
    fn race(&mut self, rng: &mut Rng) {
        if rng.one_in(2) {
            self.pile(rng);
        } else {
            self.race_to_one(rng);
        }
        if rng.one_in(2) {
            let link = self.link(rng);
            self.write_to(link, None, rng);
        } else {
            self.write(rng);
        }
        self.sends(rng, |world| {
            let mut asked = world.reading.iter();
            asked.any(|(_, reading)| !matches!(reading, Reading::Init))
        });
        for _ in 0..rng.below(4) {
            self.serve(rng);
        }
        while self.deliver() {
            self.settle(rng);
        }
        self.sends(rng, |_| false);
    }

    /// Every put runs to its end, with no further write. A held record is let
    /// go last: until then no write may wait for it on this side, nor one the
    /// server holds back be to a field of an older one holding it.
    fn drain(&mut self, rng: &mut Rng) {
        self.trace.push("drain".into());
        loop {
            self.settle(rng);
            let moved = self.connect()
                || self.bind()
                || self.read(rng)
                || self.readback(rng)
                || self.serve(rng)
                || self.deliver();
            self.compare();
            if !moved {
                self.check_held();
                let is_left = self.model.aborted && self.model.kept_back().is_some();
                if !self.release() && !(is_left && self.monitor_down()) {
                    break;
                }
            }
        }
        self.check(self.tasks.is_empty() && self.puts() == [None; 2], || {
            "a put does not end".into()
        });
        self.check(self.model.waiters.iter().all(Option::is_some), || {
            "a writer waits for ever".into()
        });
    }

    fn check_held(&self) {
        let held = self.world.lock().held;
        let waits = (self.model.links.values()).find_map(|l| match &l.taken {
            Some(_) if self.model.unsent => None,
            Some((w, State::Queued)) => Some(w),
            Some((w, State::Sent(sent))) if !self.model.alive[sent.binding] => Some(w),
            _ => None,
        });
        self.check(waits.is_none(), || {
            format!("{waits:?} waits for a record {held:?} holds")
        });
        let Some(Held::By(by)) = held else {
            return;
        };
        let behind: Vec<u64> = (self.world.lock().flying.iter().copied())
            .filter(|&at| at > by)
            .collect();
        for at in behind {
            let to: Leaves = (self.model.datas[&at].carries.iter())
                .flat_map(|c| c.leaves.iter().copied())
                .collect();
            self.check(to.is_disjoint(&self.model.datas[&by].leaves), || {
                format!("DATA {at} is held back by DATA {by}, to a leaf of its own")
            });
        }
    }
}

/// How many puts asked again for a readback older than what was answered.
fn run(seed: u64, steps: usize) -> usize {
    let mut rng = Rng(seed);
    let mut driver = Driver::new(&mut rng);
    driver.trace.push(format!("seed {seed}"));
    driver.bind();
    driver.connect();
    for _ in 0..steps {
        driver.step(&mut rng);
    }
    driver.drain(&mut rng);
    driver.model.older
}

fn a_write(field: &'static str, value: Option<String>, proc: ProcMode, retry: bool) -> MWrite {
    MWrite {
        order: 0,
        field,
        value,
        proc,
        retry,
        waiters: Vec::new(),
        run: None,
    }
}

/// A script's steps: a plain structure, a bound channel, a monitor up.
impl Driver {
    fn scripted() -> Self {
        let mut driver = Self::new(&mut Rng(0));
        driver.model.nt = false;
        {
            let mut world = driver.world.lock();
            world.intro = target(false);
            world.marked = Marked::Leaves;
            world.alters = false;
        }
        driver.contents = None;
        driver.bind();
        driver.connect();
        driver
    }

    /// A new link's `retry` write to `field`.
    fn writes(&mut self, field: &'static str, block: bool, defer: bool) -> usize {
        let value = value_of(self.model.written + 1, self.contents);
        self.writes_value(field, Some(value), block, defer)
    }

    fn writes_value(
        &mut self,
        field: &'static str,
        value: Option<String>,
        block: bool,
        defer: bool,
    ) -> usize {
        let w = a_write(field, value, ProcMode::Default, true);
        self.writes_so(w, block, defer)
    }

    fn writes_so(&mut self, w: MWrite, block: bool, defer: bool) -> usize {
        self.links.push(Link {
            serial: LinkSerial::new(),
            field: Some(w.field),
            mixes: false,
            here: true,
        });
        self.put(self.links.len() - 1, w, block, defer);
        self.links.len() - 1
    }

    fn holder_task(&self) -> usize {
        let holds = |t: &Task| Some(t.op) == self.model.holder();
        self.tasks.iter().position(holds).expect("a holder")
    }

    /// The holder has its readback, and has still to build its DATA of it.
    fn holder_reads(&mut self) {
        for _ in ["INIT", "readback"] {
            self.poll(self.holder_task());
            while self.read(&mut Rng(0)) {}
            self.answer_read(0, None);
            self.deliver();
        }
    }

    /// The holder sends its DATA, and the server reads it.
    fn goes_out(&mut self) -> u64 {
        self.holder_reads();
        self.holder_sends()
    }

    /// As [`Self::goes_out`], for one that has its readback.
    fn holder_sends(&mut self) -> u64 {
        self.poll(self.holder_task());
        while self.read(&mut Rng(0)) {}
        self.world.lock().datas.len() as u64
    }

    /// The op of DATA `at` reads how it ended.
    fn tells(&mut self, at: u64) {
        let sent = |t: &Task| t.phase == Phase::Sent(at);
        self.poll(self.tasks.iter().position(sent).expect("its op"));
        self.compare();
    }

    fn told(&mut self, at: u64, outcome: Outcome) {
        self.answer(at, outcome);
        self.deliver();
        self.tells(at);
    }

    /// The circuit is lost, every op tells, and another is there.
    fn loses(&mut self) {
        self.lose(&mut Rng(0));
        self.bind();
        while self.run_one(&mut Rng(0)) {}
        self.compare();
    }

    fn goes_again(&self) -> bool {
        self.channel.outbox.lock().going().next().is_some()
    }
}

/// A second put whose circuit ends while it waits for the first asks again,
/// whatever it was to send.
#[test]
fn a_second_put_whose_circuit_ends_asks_again() {
    for value in ["2", "bad2"] {
        let mut driver = Driver::scripted();
        driver.is_ahead(true);
        let link = driver.writes("value", false, false);
        let again = a_write("value", Some(value.into()), ProcMode::Default, true);
        driver.put(link, again, false, false);
        let second = driver.model.second.as_ref().expect("a second put").op;
        let task = driver.tasks.iter().position(|t| t.op == second).unwrap();
        for _ in ["INIT", "readback"] {
            driver.poll(task);
            while driver.read(&mut Rng(0)) {}
            driver.answer_read(0, None);
            driver.deliver();
        }
        driver.poll(task);
        assert!(driver.tasks[task].phase == Phase::Waits);
        driver.loses();
        driver.drain(&mut Rng(0));
    }
}

/// A write only stored goes ahead of one another channel makes after it,
/// whatever joins it since.
#[test]
fn a_write_that_joins_leaves_a_stored_one_its_place() {
    let mut driver = Driver::scripted();
    let stores = |field| a_write(field, Some("1".into()), ProcMode::Npp, true);
    driver.writes_so(stores("value"), false, false);
    driver.poll(driver.holder_task());
    driver.elsewhere();
    driver.writes_so(stores("control"), false, false);
    while driver.sent.is_empty() {
        while driver.run_one(&mut Rng(0)) {}
        while driver.read(&mut Rng(0)) {}
        while !driver.world.lock().reading.is_empty() {
            driver.answer_read(0, None);
        }
        while driver.deliver() {}
    }
    driver.drain(&mut Rng(0));
}

/// The server never answers the channel's put. The second, which does not ask
/// for what that one's writes need, waits for it until its request is overdue,
/// and so does no op a newer write has the second begin anew.
#[test]
fn no_newer_write_waits_anew_for_a_put_the_server_does_not_answer() {
    let mut driver = Driver::scripted();
    let stores = |value: &str| a_write("value", Some(value.into()), ProcMode::Npp, true);
    let link = driver.writes_so(stores("1"), false, false);
    driver.poll(driver.holder_task());
    while driver.read(&mut Rng(0)) {}
    let lost = driver.world.lock().reading.remove(0);
    driver.put(link, stores("2"), false, false);
    let answers = |driver: &mut Driver| {
        for _ in ["INIT", "readback"] {
            while driver.run_one(&mut Rng(0)) {}
            while driver.read(&mut Rng(0)) {}
            while !driver.world.lock().reading.is_empty() {
                driver.answer_read(0, None);
            }
            while driver.deliver() {}
        }
        while driver.run_one(&mut Rng(0)) {}
    };
    let processed = |value: &str| a_write("control", Some(value.into()), ProcMode::Pp, true);
    let link = driver.writes_so(processed("3"), false, false);
    answers(&mut driver);
    assert_eq!(driver.world.lock().datas.len(), 0, "the second waits");
    driver.put(link, processed("4"), false, false);
    assert!(driver.overdue(false));
    answers(&mut driver);
    while driver.read(&mut Rng(0)) {}
    assert_eq!(driver.world.lock().datas.len(), 1, "one put of both");
    driver.world.lock().reading.push(lost);
    driver.drain(&mut Rng(0));
}

/// Links that write in turn, one each tick, each `rounds` times: the most ticks
/// between two DATAs, and from the last write to the last DATA.
fn longest_waits(links: usize, rounds: usize, trip: usize, ahead: bool) -> (usize, usize) {
    let (mut driver, mut rng) = (Driver::scripted(), Rng(0));
    driver.is_ahead(ahead);
    // The messages sent by the end of each tick, and those of them read.
    let (mut sent, mut read) = (Vec::new(), 0);
    let (mut datas, mut last, mut longest) = (0, 0, 0);
    let last_write = links * rounds - 1;
    for tick in 0.. {
        while tick >= trip && read < sent[tick - trip] {
            driver.read(&mut rng);
            read += 1;
            while !driver.world.lock().reading.is_empty() {
                driver.answer_read(0, None);
            }
            let flying = driver.world.lock().flying.clone();
            for at in flying {
                driver.store(at);
                driver.answer(at, Outcome::Ok);
            }
        }
        while driver.deliver() {}
        while driver.run_one(&mut rng) {}
        if tick < links {
            driver.writes("value", false, false);
        } else if tick <= last_write {
            let value = Some((tick + 1).to_string());
            let again = a_write("value", value, ProcMode::Default, true);
            driver.put(tick % links, again, false, false);
        } else if driver.puts() == [None; 2] {
            break;
        }
        while driver.run_one(&mut rng) {}
        driver.compare();
        let world = driver.world.lock();
        let binding = world.live().expect("the circuit is up");
        sent.push(read + world.bindings[binding].to_server.len());
        if world.datas.len() > datas {
            datas = world.datas.len();
            longest = longest.max(tick - last);
            last = tick;
        }
    }
    (longest, last - last_write)
}

/// However many ticks a round trip takes: a DATA goes out in each period of a
/// link and two round trips, and the last write's in two of its own.
#[test]
fn links_that_write_in_turn_have_a_data_out_in_a_period_and_two_round_trips() {
    for (trip, rounds) in (1..=25).flat_map(|trip| [(trip, 1), (trip, 6)]) {
        for ahead in [false, true] {
            let (longest, last) = longest_waits(10, rounds, trip, ahead);
            let case = format!("trip {trip}, {rounds} rounds: {longest}, last {last}");
            assert!(longest <= 10 + 2 * trip && last <= 2 * trip, "{case}");
        }
    }
}

/// The put replacing a DATA cancels its op and then cannot send its own. It
/// waits for no reply to the one it cancelled.
#[test]
fn a_put_whose_send_fails_after_it_cancelled_a_data_goes_out_again() {
    let mut driver = Driver::scripted();
    driver.writes("alarm.severity", false, true);
    driver.writes("control", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    driver.writes("alarm", false, true);
    let gone = driver.writes("control", false, false);
    driver.holder_reads();
    driver.shut();
    driver.poll(driver.holder_task());
    assert!(driver.world.lock().datas.len() == 1, "the second was sent");
    driver.leave(gone);
    // Once: a put on a shut binding tries again without end.
    for woken in driver.woken() {
        driver.poll(woken);
        driver.compare();
    }
    let mut rng = Rng(0);
    driver.settle(&mut rng);
    driver.drain(&mut rng);
}

/// A DATA that two later ones write over between them ends with the second,
/// which answers its writer; one that waits, with the first.
#[test]
fn a_data_two_writes_come_to_replace_ends_once() {
    for block in [true, false] {
        let mut driver = Driver::scripted();
        for field in ["alarm", "alarm.severity", "alarm.status"] {
            driver.writes(field, block, false);
            driver.holder_reads();
            driver.poll(driver.holder_task());
            driver.compare();
        }
        let out: Vec<u64> = driver.model.datas.keys().copied().collect();
        let (left, writers): (&[u64], _) = if block { (&[3], 3) } else { (&[2, 3], 2) };
        assert_eq!(out, left, "DATAs out, each waited for: {block}");
        assert_eq!(driver.model.sent_in(3).len(), writers);
        driver.drain(&mut Rng(0));
    }
}

/// DATA 1 {value, control waited}, 2 {control}, 3 {value}: the reply to the
/// third says nothing of the second's `control`, nor of the first's.
#[test]
fn a_waited_write_is_told_done_by_the_reply_to_its_own_value() {
    let mut driver = Driver::scripted();
    driver.writes("value", false, true);
    for (field, block) in [("control", true), ("control", false), ("value", false)] {
        driver.writes(field, block, false);
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.compare();
    }
    let mut rng = Rng(0);
    while driver.read(&mut rng) {}
    driver.store(3);
    driver.answer(3, Outcome::Ok);
    driver.deliver();
    driver.settle(&mut rng);
    driver.drain(&mut rng);
}

/// DATA 1 waits at a busy record, 2 writes what it wrote, or sent back, and is
/// carried out at once. Only what 1 wrote goes along, whether or not its link
/// is there.
#[test]
fn a_waited_data_written_over_in_part_does_not_land_last() {
    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Case {
        Beside,
        Forward,
        SentBack,
        Left,
    }
    for case in [Case::Beside, Case::Forward, Case::SentBack, Case::Left] {
        let mut driver = Driver::scripted();
        if case == Case::SentBack {
            driver.model.nt = true;
            driver.world.lock().intro = target(true);
        }
        let (field, newer) = match case {
            Case::Beside | Case::Left => ("value", "value"),
            Case::Forward => ("value", "control"),
            Case::SentBack => ("control", "value"),
        };
        let beside = match case {
            Case::Beside | Case::Left => Some(driver.writes("control", false, true)),
            Case::Forward => Some(driver.writes_value("", None, false, true)),
            Case::SentBack => None,
        };
        driver.writes(field, true, false);
        let of_1 = driver.model.written.to_string();
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.compare();
        while driver.read(&mut Rng(0)) {}
        driver.hold();
        if case == Case::Left {
            driver.leave(beside.expect("a link"));
        }
        driver.writes(newer, false, false);
        driver.holder_reads();
        driver.poll(driver.holder_task());
        driver.compare();
        let along = match case {
            Case::Beside | Case::Left => ("control", "1".to_owned()),
            Case::Forward | Case::SentBack => (field, of_1),
        };
        {
            let world = driver.world.lock();
            let sent = &world.data(2).values;
            assert_eq!(sent.get(along.0), Some(&along.1), "{case:?}: {sent:?}");
        }
        driver.drain(&mut Rng(0));
        assert_eq!(driver.world.lock().store[along.0], along.1, "{case:?}");
    }
}

/// A reply read after its binding ended says its write is done: it does not go
/// again over another client's value.
#[test]
fn a_reply_read_after_its_binding_ended_ends_its_write() {
    let mut driver = Driver::scripted();
    driver.model.nt = true;
    driver.world.lock().intro = target(true);
    driver.writes("value", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    while driver.read(&mut Rng(0)) {}
    driver.store(1);
    driver.answer(1, Outcome::Ok);
    driver.deliver();
    let late = driver.tasks[driver.holder_task()].op;
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.put_theirs("value");
    driver.writes("control", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    let late = driver.tasks.iter().position(|t| t.op == late);
    driver.poll(late.expect("its reply unread"));
    driver.writes("alarm", false, false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    let theirs = value_of(THEIRS, driver.contents);
    let sent = |at| driver.world.lock().data(at).values["value"].clone();
    assert_eq!([sent(2), sent(3)], [&*theirs; 2]);
    driver.compare();
    driver.drain(&mut Rng(0));
    assert_eq!(driver.world.lock().store["value"], theirs);
}

/// A lost `retry` write goes again but for what a newer write of the channel
/// had in a DATA that went out and was not refused, however often it is lost:
/// with nothing left, for the processing it asked, if any.
#[test]
fn a_lost_write_goes_again_only_where_no_newer_one_went_out() {
    use ProcMode::{Npp, Pp};
    const ALL: &[&str] = &["alarm.severity", "alarm.status"];
    const STATUS: &[&str] = &["alarm.status"];
    let ok = || Some(Outcome::Ok);
    let refused = || Some(Outcome::Refused("no".into()));
    // The newer write, whether both are in one DATA, its answer before the
    // loss, and what goes again.
    let cases = [
        ("alarm", Npp, true, None, &[][..]),
        ("alarm", Pp, false, None, &[]),
        ("alarm", Npp, false, None, &[]),
        ("alarm", Npp, false, ok(), &[]),
        ("alarm", Npp, false, refused(), ALL),
        ("alarm.severity", Npp, true, None, STATUS),
        ("alarm.severity", Pp, false, None, STATUS),
        ("alarm.severity", Npp, false, ok(), STATUS),
        ("alarm.severity", Npp, false, refused(), ALL),
    ];
    for older in [Pp, Npp] {
        for (field, proc, together, answer, again) in &cases {
            let case = format!("{older:?}, {field} {proc:?} {together} {answer:?}");
            let mut driver = Driver::scripted();
            let one = a_write("alarm", Some("1".into()), older, true);
            driver.writes_so(one, false, *together);
            if !together {
                driver.goes_out();
            }
            let two = a_write(field, Some("2".into()), *proc, false);
            driver.writes_so(two, false, false);
            let newer = driver.goes_out();
            if let Some(answer) = answer {
                driver.told(newer, answer.clone());
            }
            for _ in 0..2 {
                driver.loses();
                ALL.iter().for_each(|leaf| driver.put_theirs(leaf));
                // An answered DATA had taken the NPP write's whole.
                let done = older == Npp && field == &"alarm" && answer.is_some();
                let goes = !done && (older == Pp || !again.is_empty());
                assert_eq!(driver.goes_again(), goes, "{case}");
                if goes {
                    let at = driver.goes_out();
                    assert_eq!(driver.model.datas[&at].proc, older, "{case}");
                    let values = driver.world.lock().data(at).values.clone();
                    let ones: Vec<_> = (ALL.iter().copied())
                        .filter(|leaf| values.get(leaf).is_some_and(|v| v == "1"))
                        .collect();
                    driver.check(ones == *again, || format!("{case}: {values:?}"));
                }
            }
        }
    }
}

/// A lost write that a newer one left nothing still has its processing done
/// and its writer told, by whichever DATA goes out: with the newer one's
/// value, with one its link wrote since, or with neither.
#[test]
fn a_lost_write_is_processed_and_told_behind_a_newer_one() {
    enum Newer {
        GoesAgain,
        Rewritten,
        Left,
        NoRetry,
    }
    for (case, value) in [
        (Newer::GoesAgain, Some("2")),
        (Newer::Rewritten, Some("3")),
        (Newer::Left, None),
        (Newer::NoRetry, None),
    ] {
        for one in ["1", "bad1"] {
            let value_to = |v: &str, proc, retry| a_write("value", Some(v.into()), proc, retry);
            let mut driver = Driver::scripted();
            // One that does not convert goes out as the newer takes its field.
            let together = one != "1";
            driver.writes_so(value_to(one, ProcMode::Pp, true), true, together);
            if !together {
                driver.goes_out();
            }
            let retry = !matches!(case, Newer::NoRetry);
            let newer = driver.writes_so(value_to("2", ProcMode::Npp, retry), false, false);
            driver.goes_out();
            driver.loses();
            match case {
                Newer::Rewritten => {
                    driver.holder_reads();
                    driver.put(newer, value_to("3", ProcMode::Npp, false), false, false)
                }
                Newer::Left => driver.leave(newer),
                Newer::GoesAgain | Newer::NoRetry => {}
            }
            let at = match case {
                Newer::Rewritten => driver.holder_sends(),
                _ => driver.goes_out(),
            };
            let data = &driver.model.datas[&at];
            assert_eq!(data.proc, ProcMode::Pp, "{one}");
            let sent = driver.world.lock().data(at).values.clone();
            let read = driver.world.lock().store["value"].clone();
            assert_eq!(sent["value"], value.unwrap_or(&read), "{one}");
            driver.told(at, Outcome::Ok);
            if together {
                // Nobody waits for a deferred write.
                continue;
            }
            let told = match value {
                Some(_) => Outcome::Ok,
                None => Outcome::Disconnected,
            };
            assert_eq!(driver.waited[0].1, Some(told), "{one}");
        }
    }
}

/// The refusal of a newer write, read before the loss, is known when the older
/// one is told lost, though the newer one's op is not told yet: the lost one
/// goes again whole.
#[test]
fn a_lost_write_goes_again_where_a_newer_one_was_refused() {
    let mut driver = Driver::scripted();
    let value = |v: &str, proc| a_write("value", Some(v.into()), proc, true);
    driver.writes_so(value("1", ProcMode::Pp), false, false);
    driver.goes_out();
    driver.writes_so(value("2", ProcMode::Npp), false, false);
    driver.goes_out();
    driver.answer(2, Outcome::Refused("no".into()));
    driver.deliver();
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.tells(1);
    assert!(driver.goes_again());
    driver.tells(2);
    let again = driver.goes_out();
    assert_eq!(driver.world.lock().data(again).values["value"], "1");
}

/// What goes back over an older write still out is the newest that went out,
/// though its DATA was ended for one the server refused.
#[test]
fn an_unanswered_write_does_not_go_back_over_a_newer_one() {
    let mut driver = Driver::scripted();
    let npp = |v: &str| a_write("value", Some(v.into()), ProcMode::Npp, true);
    driver.writes_so(npp("1"), false, true);
    driver.writes_so(a_write("", None, ProcMode::Pp, false), false, false);
    driver.goes_out();
    driver.writes_so(npp("2"), false, false);
    driver.goes_out();
    driver.writes_so(npp("3"), false, false);
    let refused = driver.goes_out();
    driver.told(refused, Outcome::Refused("no".into()));
    driver.writes_so(a_write("", None, ProcMode::Pp, false), false, false);
    let back = driver.goes_out();
    assert_eq!(driver.world.lock().data(back).values["value"], "2");
}

/// Such a reply that cannot be read tells nothing of what the target has.
#[test]
fn a_lost_write_is_not_told_done_by_a_reply_no_one_can_read() {
    let mut driver = Driver::scripted();
    let npp = |v: &str, retry| a_write("value", Some(v.into()), ProcMode::Npp, retry);
    driver.writes_so(npp("1", true), true, false);
    driver.goes_out();
    driver.writes_so(npp("2", false), false, false);
    let newer = driver.goes_out();
    driver.writes_so(a_write("", None, ProcMode::Pp, false), false, false);
    let back = driver.goes_out();
    driver.answer(back, Outcome::Unreadable("DATA garbled".into()));
    driver.deliver();
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.tells(back);
    driver.tells(newer);
    assert_eq!(driver.waited[0].1, Some(Outcome::Disconnected));
}

/// A newer write whose own DATA was refused, but which a later one took back
/// to the target, is over a lost older one all the same.
#[test]
fn a_lost_write_does_not_go_over_a_newer_one_sent_back() {
    let mut driver = Driver::scripted();
    let npp = |field, v: &str, retry| a_write(field, Some(v.into()), ProcMode::Npp, retry);
    driver.writes_so(npp("alarm", "1", true), false, false);
    let older = driver.goes_out();
    driver.writes_so(npp("alarm.severity", "2", false), false, false);
    let newer = driver.goes_out();
    driver.writes_so(a_write("", None, ProcMode::Pp, false), false, false);
    let back = driver.goes_out();
    assert_eq!(driver.world.lock().data(back).values["alarm.severity"], "2");
    driver.told(newer, Outcome::Refused("no".into()));
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.tells(older);
    assert!(!driver.goes_again());
    driver.tells(back);
    let again = driver.goes_out();
    let world = driver.world.lock();
    let sent: Vec<_> = world.data(again).values.iter().collect();
    assert_eq!(sent, [(&"alarm.status", &"1".to_string())]);
}

/// The reply that says the server had the last of what a lost write wrote ends
/// it: nothing goes out for it.
#[test]
fn a_lost_write_ends_with_the_reply_to_the_last_newer_one() {
    let mut driver = Driver::scripted();
    let npp = |field, v: &str, retry| a_write(field, Some(v.into()), ProcMode::Npp, retry);
    driver.writes_so(npp("alarm", "1", true), false, false);
    let older = driver.goes_out();
    driver.writes_so(npp("alarm.severity", "2", false), false, false);
    let newer = driver.goes_out();
    driver.told(newer, Outcome::Ok);
    driver.writes_so(npp("alarm.status", "3", false), false, false);
    let last = driver.goes_out();
    driver.answer(last, Outcome::Ok);
    driver.deliver();
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.tells(older);
    assert!(!driver.goes_again());
    driver.tells(last);
    assert!(!driver.goes_again());
    assert!(driver.channel.outbox.lock().put.is_none());
}

/// A reply to a DATA that sent a newer value back says the server had it,
/// though the newer one's own reply was lost.
#[test]
fn a_lost_write_is_told_done_by_a_newer_one_sent_back() {
    let mut driver = Driver::scripted();
    let npp = |v: &str, retry| a_write("value", Some(v.into()), ProcMode::Npp, retry);
    driver.writes_so(npp("1", true), true, false);
    driver.goes_out();
    driver.writes_so(npp("2", false), false, false);
    let newer = driver.goes_out();
    driver.writes_so(a_write("", None, ProcMode::Pp, false), false, false);
    let back = driver.goes_out();
    assert_eq!(driver.world.lock().data(back).values["value"], "2");
    driver.answer(back, Outcome::Ok);
    driver.deliver();
    driver.lose(&mut Rng(0));
    driver.bind();
    driver.tells(back);
    driver.tells(newer);
    assert_eq!(driver.waited[0].1, Some(Outcome::Ok));
}

/// A reply from before the loss says nothing of what the next binding's server
/// has of a write that goes again to it.
#[test]
fn a_reply_from_before_the_loss_tells_nothing_of_the_next_server() {
    let mut driver = Driver::scripted();
    let forward = || a_write("", None, ProcMode::Pp, false);
    driver.writes_so(
        a_write("value", Some("1".into()), ProcMode::Pp, true),
        false,
        false,
    );
    let lost = driver.goes_out();
    driver.writes_so(forward(), false, false);
    let back = driver.goes_out();
    let other = a_write("control", Some("2".into()), ProcMode::Npp, false);
    driver.writes_so(other, false, false);
    let holder = driver.goes_out();
    driver.answer(back, Outcome::Ok);
    driver.deliver();
    driver.lose(&mut Rng(0));
    driver.put_theirs("value");
    driver.bind();
    driver.tells(lost);
    driver.tells(holder);
    let again = driver.goes_out();
    assert_eq!(driver.world.lock().data(again).values["value"], "1");
    driver.tells(back);
    driver.writes_so(forward(), false, false);
    let next = driver.goes_out();
    assert_eq!(driver.world.lock().data(next).values["value"], "1");
}

/// A waited DATA written over in part takes the rest of a lost write along
/// without what a newer one had of it before the loss.
#[test]
fn a_lost_write_taken_along_does_not_go_over_a_newer_one() {
    let mut driver = Driver::scripted();
    let write = |field, v: &str, retry| a_write(field, Some(v.into()), ProcMode::Npp, retry);
    driver.writes_so(write("alarm", "1", true), true, false);
    driver.goes_out();
    driver.writes_so(write("alarm.severity", "2", false), false, false);
    driver.goes_out();
    driver.loses();
    driver.put_theirs("alarm.severity");
    driver.holder_reads();
    driver.writes_so(write("value", "3", false), false, false);
    driver.holder_sends();
    driver.writes_so(write("value", "4", false), false, false);
    let last = driver.goes_out();
    let values = driver.world.lock().data(last).values.clone();
    assert_eq!(values["value"], "4");
    assert_eq!(values["alarm.status"], "1");
    assert_ne!(values.get("alarm.severity").map(String::as_str), Some("1"));
}

/// A write another covered in one refused DATA is nothing the server may have
/// stored: a readback without it is no older one. The DATA has both as its
/// own, or as a forward sends them back.
#[test]
fn a_write_covered_in_a_refused_data_has_no_put_asked_again() {
    fn send(driver: &mut Driver, fields: &[&'static str]) -> u64 {
        for &field in fields {
            let value = value_of(driver.model.written + 1, driver.contents);
            driver.writes_value(field, (!field.is_empty()).then_some(value), false, false);
        }
        driver.holder_reads();
        driver.poll(driver.holder_task());
        while driver.read(&mut Rng(0)) {}
        driver.world.lock().datas.len() as u64
    }
    fn tell(driver: &mut Driver, at: u64, outcome: Outcome) {
        driver.answer(at, outcome);
        driver.deliver();
        let told = |t: &Task| t.phase == Phase::Sent(at);
        driver.poll(driver.tasks.iter().position(told).expect("its op"));
        driver.compare();
    }
    const BOTH: [&str; 2] = ["alarm", "alarm.severity"];
    let refused = || Outcome::Refused("no".into());
    for sent_back in [false, true] {
        let mut driver = Driver::scripted();
        driver.contents = Some(2);
        for field in BOTH {
            let at = send(&mut driver, &[field]);
            driver.store(at);
            tell(&mut driver, at, Outcome::Ok);
        }
        let last = if sent_back {
            let covered = BOTH.map(|field| send(&mut driver, &[field]));
            let last = send(&mut driver, &[""]);
            for at in covered {
                tell(&mut driver, at, refused());
            }
            last
        } else {
            send(&mut driver, &BOTH)
        };
        driver.writes_value("", None, false, false);
        driver.holder_reads();
        tell(&mut driver, last, refused());
        driver.poll(driver.holder_task());
        assert_eq!(driver.world.lock().datas.len() as u64, last + 1);
        driver.drain(&mut Rng(0));
    }
}

/// What a DATA sent back of a structure is what goes back again of it.
#[test]
fn a_structure_goes_back_in_the_members_that_went() {
    let (life, intro) = (OpLife::for_test(Arc::default()), target(true));
    let present = LEAVES.map(|leaf| (leaf, "0".into())).into();
    let mut op = FakeOp::reading(life, intro.clone(), present, Marked::Leaves);
    let mut bits = BitSet::new();
    bits.set(intro.bit_for_path("alarm.status").unwrap());
    let wrote = Wrote {
        field: "alarm".into(),
        put: StagedPut {
            value: QueuedPut::Field(structure("alarm", "1")),
            proc: ProcMode::Default,
            block: false,
            retry: false,
        },
        order: 1,
        link: LinkSerial::new(),
        since: AtomicU64::new(1),
    };
    let wrote = Arc::new(wrote);
    Carried::new(wrote, bits).lay(&intro, &mut &mut op);
    assert_eq!(op.present["alarm.status"], "1");
    assert_eq!(op.present["alarm.severity"], "0");
}

/// `PVALINK_MODEL_SEEDS` and `PVALINK_MODEL_STEPS` widen the run.
#[test]
fn outbox_follows_its_model_over_generated_events() {
    let var = |name: &str, default: u64| {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(default)
    };
    let (seeds, steps) = (
        var("PVALINK_MODEL_SEEDS", 1000),
        var("PVALINK_MODEL_STEPS", 300),
    );
    let first = var("PVALINK_MODEL_FIRST_SEED", 0);
    let older: usize = (first..first + seeds)
        .map(|seed| run(seed, steps as usize))
        .sum();
    assert!(older as u64 >= seeds / 50, "{older} puts asked again");
}
