//! Seeded event sequences over a channel's real write transitions
//! ([`Connection`], [`Outbox`]), each step checked against a reference model
//! of every link's write state, every `block` waiter's outcome and the
//! channel's put. The driver plays [`send_put`]'s task loop over a fake op
//! and circuit; a put that has writes to send on a live circuit must be
//! sending its INIT, and the replaced ops still live are no more than the
//! links with a sent write.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use super::*;
use crate::pvdata::ScalarType;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn one_in(&mut self, n: u64) -> bool {
        self.next().is_multiple_of(n)
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Outcome {
    Ok,
    Refused(String),
    /// Its own value, this one, did not convert.
    Unconverted(String),
    Disconnected,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Queued,
    /// With the DATA it went out in before.
    Refused(Option<Sent>),
    Sent(Sent),
}

impl State {
    /// The DATA whose reply answers it.
    fn sent(self) -> Option<Sent> {
        match self {
            State::Queued => None,
            State::Refused(sent) => sent,
            State::Sent(sent) => Some(sent),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Sent {
    circuit: usize,
    at: u64,
}

#[derive(Clone, Debug)]
struct MWrite {
    order: u64,
    field: &'static str,
    value: Option<&'static str>,
    proc: ProcMode,
    retry: bool,
    waiters: Vec<usize>,
}

#[derive(Default)]
struct MLink {
    staged: Option<MWrite>,
    taken: Option<(MWrite, State)>,
}

/// What a link's writes look like, model or real: (order, field, value)
/// staged, and (order, field, value, state) taken.
type View = (
    Option<(u64, String, Option<String>)>,
    Option<(u64, String, Option<String>, State)>,
);

/// The rules: a link writes one field, or forwards, all its life; its
/// newest write is staged, queued or sent; a put takes every staged write, a
/// newer one taking over its link's older one's waiters; a build is for the
/// queued writes and a retry write sent on an ended binding, one going or
/// waiting together with each to a leaf its own DATA sends, a forward's
/// every one, and with those to a leaf of the same DATA out. In their way is
/// each DATA out on a live binding, if one of them goes to a leaf that DATA
/// has: they take over one that asked `block` or each of whose writes shares
/// a leaf with one of them, its writes and their writers' waits with it, and
/// wait for another's reply. Once a DATA is out, those left waiting have a
/// put of their own. It asks `block` if a writer waits for a write in it, and
/// sends
/// per leaf the newest value that converts and is not an empty array, and
/// of what the readback marked nothing else but every leaf for a forward,
/// and the `value` of an NTScalar target and of an NTScalarArray member it
/// writes in, each under the values still on their way to it; if any goes
/// and a reply came since its INIT, it asks again. A write whose own
/// value does not convert leaves with its error, and a build none is left
/// for sends nothing, takes nothing over and ends its put; a reply answers
/// its own DATA's writes; a disconnect drops a non-retry write, a detach its
/// link's; a DATA's lost binding leaves its retry writes a put, whatever the
/// monitor saw; a put refused before its DATA ends the waits of the writes
/// it would send, those of a DATA it was to take over staying in that one:
/// the others go with the next put and ask for none, but a retry one after a
/// lost binding, which the reply of the DATA it was in still answers, and
/// those it held go once what they wait for left; a put
/// left owing nothing, not by its own result, hands the staged
/// writes to the next put.
#[derive(Default)]
struct Model {
    links: BTreeMap<usize, MLink>,
    waiters: Vec<Option<Outcome>>,
    holder: Option<usize>,
    ops: usize,
    up: bool,
    alive: Vec<bool>,
    written: u64,
    built: u64,
    /// The last DATA built on each circuit.
    last: BTreeMap<usize, u64>,
}

/// The value of each field a DATA assigns.
type Assigned = BTreeMap<String, String>;

#[derive(Debug)]
enum MBuild {
    /// Its put is no longer the channel's, or has no write to send.
    Ended,
    /// Its INIT asked something else.
    Asked,
    Sent {
        at: u64,
        assigned: Assigned,
    },
    /// No write converted, or their DATA did not encode.
    Unconverted,
    /// Its circuit was lost before its DATA went out.
    Lost,
}

const VALUES: [&str; 5] = ["1", "2", "3", "4", "5"];
/// Values no field takes.
const BAD: [&str; 3] = ["bad1", "bad2", "bad3"];
/// A value a field takes that its DATA does not encode.
const UNSENDABLE: &str = "unsendable";
/// An empty array, which assigns a scalar field nothing.
const EMPTY: &str = "empty";

impl Model {
    fn end(waiters: &mut [Option<Outcome>], w: &mut MWrite, outcome: &Outcome) {
        for id in w.waiters.drain(..) {
            assert!(waiters[id].is_none(), "waiter {id} ends twice");
            waiters[id] = Some(outcome.clone());
        }
    }

    fn goes(&self, w: &MWrite, state: State) -> bool {
        match state {
            State::Queued | State::Refused(_) => true,
            State::Sent(sent) => {
                let to_come = self.alive[sent.binding] && self.datas.contains_key(&sent.at);
                w.retry && !to_come
            }
        }
    }

    fn going(&self) -> Vec<(usize, MWrite)> {
        let mut going: Vec<(usize, MWrite)> = self
            .links
            .iter()
            .filter_map(|(&link, l)| {
                let (w, state) = l.taken.as_ref()?;
                self.goes(w, *state).then(|| (link, w.clone()))
            })
            .collect();
        going.sort_by_key(|(_, w)| w.order);
        going
    }

    /// Whether a write to send asks for a put, `again` after a lost circuit.
    fn asks(&self, again: bool) -> bool {
        (self.going().iter()).any(|(link, w)| {
            again && w.retry || !matches!(self.links[link].taken, Some((_, State::Refused(_))))
        })
    }

    fn owes(&self) -> bool {
        self.links.values().any(|l| l.taken.is_some())
    }

    fn tidy(&mut self) {
        self.links
            .retain(|_, l| l.staged.is_some() || l.taken.is_some());
    }

    fn start(&mut self) -> Option<usize> {
        let staged = self.links.values().any(|l| l.staged.is_some());
        if !staged && self.going().is_empty() {
            return None;
        }
        let op = self.ops;
        self.ops += 1;
        self.holder = Some(op);
        for l in self.links.values_mut() {
            if let Some(mut w) = l.staged.take() {
                if let Some((old, _)) = l.taken.take() {
                    w.waiters.extend(old.waiters);
                }
                l.taken = Some((w, State::Queued));
            } else if let Some((_, state @ State::Refused(_))) = &mut l.taken {
                *state = state.sent().map_or(State::Queued, State::Sent);
            }
        }
        Some(op)
    }

    /// `w` in, its order and its waiter this model's to give.
    fn write(
        &mut self,
        link: usize,
        mut w: MWrite,
        block: bool,
        defer: bool,
    ) -> Result<(Option<usize>, Option<usize>), Outcome> {
        if !w.retry && !self.up {
            return Err(Outcome::Disconnected);
        }
        self.written += 1;
        let waiter = (block && !defer).then(|| {
            self.waiters.push(None);
            self.waiters.len() - 1
        });
        w.order = self.written;
        w.waiters.extend(waiter);
        let l = self.links.entry(link).or_default();
        if let Some(mut old) = l.staged.replace(w) {
            Self::end(&mut self.waiters, &mut old, &Outcome::Disconnected);
        }
        let op = if defer { None } else { self.start() };
        Ok((op, waiter))
    }

    /// The writes DATA `at` is to answer.
    fn sent_in(&self, at: u64) -> Vec<(usize, MWrite)> {
        (self.links.iter())
            .filter_map(|(&link, l)| match &l.taken {
                Some((w, state)) if state.sent().is_some_and(|sent| sent.at == at) => {
                    Some((link, w.clone()))
                }
                _ => None,
            })
            .collect()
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

    /// The leaves a DATA of `w` sends.
    fn sends(&self, w: &MWrite) -> Leaves {
        if w.value.is_none() {
            return LEAVES.into();
        }
        let has = writes(w);
        &has | &self.back(&has)
    }

    /// The DATAs out on a live circuit, and the leaves they write.
    fn in_the_way(&self) -> Vec<(u64, &Leaves)> {
        (self.datas.iter())
            .filter(|(_, data)| self.alive[data.circuit])
            .map(|(at, data)| (*at, &data.leaves))
            .collect()
    }

    /// What the next build sends, `None` with no write to send now.
    fn next(&self) -> Option<MNext> {
        let mut left = self.going();
        let mut next = MNext {
            over: (self.in_the_way().into_iter())
                .filter(|(at, _)| self.sent_in(*at).is_empty())
                .map(|(at, _)| at)
                .collect(),
            ..MNext::default()
        };
        while let Some(first) = left.pop() {
            let (mut write, mut send) = (writes(&first.1), self.sends(&first.1));
            let mut together = vec![first];
            loop {
                let before = (send.len(), together.len());
                for (at, has) in self.in_the_way() {
                    let mut has = has.clone();
                    has.extend(self.sent_in(at).iter().flat_map(|(_, w)| writes(w)));
                    if !self.sent_in(at).is_empty() && !has.is_disjoint(&write) {
                        send.extend(has);
                    }
                }
                let (with, apart): (Vec<_>, Vec<_>) = (left.into_iter()).partition(|(_, w)| {
                    !writes(w).is_disjoint(&send) || !self.sends(w).is_disjoint(&write)
                });
                for (_, w) in &with {
                    write.extend(writes(w));
                    send.extend(self.sends(w));
                }
                together.extend(with);
                left = apart;
                if before == (send.len(), together.len()) {
                    break;
                }
            }
            if let Some((writes, over)) = self.takes_over(&together, &next.over) {
                (next.going).extend(together.iter().map(|(link, _)| *link));
                next.writes.extend(writes);
                next.over.extend(over);
            }
        }
        next.writes.sort_by_key(|(_, w)| w.order);
        next.over.sort_unstable();
        (!next.going.is_empty()).then_some(next)
    }

    /// What goes with `together` of the DATAs but `gone`, and those: `None`
    /// if one is in the way.
    fn takes_over(
        &self,
        together: &[(usize, MWrite)],
        gone: &[u64],
    ) -> Option<(Vec<(usize, MWrite)>, Vec<u64>)> {
        let (mut writes, mut over) = (together.to_vec(), Vec::new());
        loop {
            let mut more: Vec<u64> = (self.in_the_way().into_iter())
                .filter(|(at, has)| {
                    !gone.contains(at)
                        && !over.contains(at)
                        && (writes.iter())
                            .filter(|(_, w)| w.value.is_some())
                            .any(|(_, w)| !leaves(w.field).is_disjoint(has))
                })
                .map(|(at, _)| at)
                .collect();
            if more.is_empty() {
                return Some((writes, over));
            }
            let writes_over = |new: &MWrite, old: &MWrite| {
                new.value.is_some()
                    && old.value.is_some()
                    && !leaves(new.field).is_disjoint(&leaves(old.field))
            };
            more.retain(|at| {
                self.datas[at].block
                    || (self.sent_in(*at).iter())
                        .all(|(_, old)| writes.iter().any(|(_, new)| writes_over(new, old)))
            });
            if more.is_empty() {
                return None;
            }
            for at in more {
                writes.extend(self.sent_in(at));
                over.push(at);
            }
        }
    }

    /// What `op`'s INIT asks: PP if a write it would send asks to process,
    /// NPP if one asks not to and none to, and `block` while a writer waits.
    fn request(&self, op: usize) -> Option<(ProcMode, bool)> {
        let going = self.going();
        if self.holder != Some(op) || going.is_empty() {
            return None;
        }
        let asks = |p: ProcMode| going.iter().any(|(_, w)| w.proc == p);
        let proc = match (asks(ProcMode::Pp), asks(ProcMode::Npp)) {
            (true, _) => ProcMode::Pp,
            (_, true) => ProcMode::Npp,
            _ => ProcMode::Default,
        };
        let waits = |w: &MWrite| !w.waiters.is_empty();
        let block = self.links.values().any(|l| {
            l.staged.as_ref().is_some_and(waits) || l.taken.as_ref().is_some_and(|(w, _)| waits(w))
        });
        Some((proc, block))
    }

    fn build(&mut self, op: usize, asked: (ProcMode, bool), circuit: usize, lost: bool) -> MBuild {
        match self.request(op) {
            None => return MBuild::Ended,
            Some(request) if request != asked => return MBuild::Asked,
            Some(_) => {}
        }
        laid.sort_by_key(|(_, w)| w.order);
        let (mut over_present, mut has) = (Values::new(), Leaves::new());
        let mut failed: Vec<(usize, MWrite)> = Vec::new();
        for (link, w) in &laid {
            let Some(value) = w
                .value
                .as_ref()
                .filter(|v| *v != EMPTY && w.field != "nope")
            else {
                continue;
            };
            if value.starts_with(BAD) {
                if own(*link) {
                    failed.push((*link, w.clone()));
                }
                continue;
            }
            if BAD.contains(&value) {
                let (mut w, _) = self.links.get_mut(link).unwrap().taken.take().unwrap();
                let why = Outcome::Unconverted(value.into());
                Self::end(&mut self.waiters, &mut w, &why);
            } else {
                assigned.insert(field.into(), value.into());
            }
        }
        self.tidy();
        let going = self.going();
        if going.is_empty() {
            self.holder = None;
            return MBuild::Unconverted;
        }
        if assigned.values().any(|v| v == UNSENDABLE) {
            let why = Outcome::Unconverted(UNSENDABLE.into());
            for (link, _) in &going {
                let (mut w, _) = self.links.get_mut(link).unwrap().taken.take().unwrap();
                Self::end(&mut self.waiters, &mut w, &why);
            }
            self.tidy();
            self.holder = None;
            return MBuild::Unconverted;
        }
        if lost {
            return MBuild::Lost;
        }
        self.built += 1;
        let at = self.built;
        self.datas.retain(|at, _| !over.contains(at));
        let data = MData {
            circuit,
            leaves: has,
            block: asked.block,
        };
        self.datas.insert(at, data);
        for (link, _) in &writes {
            if let Some((_, state)) = self.links.get_mut(link).and_then(|l| l.taken.as_mut()) {
                *state = State::Sent(Sent { circuit, at });
            }
        }
        let held = !self.going().is_empty();
        MBuild::Sent {
            at,
            sent,
            superseded: over,
            next: held.then(|| self.new_put()),
        }
    }

    fn sent_none(&mut self) -> MBuild {
        if !self.going().is_empty() {
            return MBuild::Asked;
        }
        self.holder = None;
        MBuild::Unconverted
    }

    fn new_put(&mut self) -> usize {
        let op = self.ops;
        self.ops += 1;
        self.holder = Some(op);
        op
    }

    /// The put ends before the DATA of `links`' writes.
    fn refuse(&mut self, links: Vec<usize>, why: &Outcome) {
        let going: Vec<usize> = self.going().into_iter().map(|(link, _)| link).collect();
        for link in links {
            let (w, state) = self.links.get_mut(&link).unwrap().taken.as_mut().unwrap();
            if going.contains(&link) {
                *state = State::Refused(state.sent());
            }
            Self::end(&mut self.waiters, w, why);
        }
        MBuild::Sent { at, assigned }
    }

    fn land(&mut self, op: usize, outcome: Outcome, data: Option<u64>) -> Option<usize> {
        if let Some(at) = data {
            self.replies += 1;
            let data = self.datas.remove(&at).expect("an unanswered DATA");
            // Read after its circuit was lost and a later DATA went out, which
            // may have sent an older `retry` write of this one again.
            let late = !self.alive[data.circuit] && self.built > at;
            for (link, w) in self.sent_in(at) {
                let landed = (w.value.as_ref()).is_some_and(|v| v != EMPTY && !v.starts_with(BAD));
                if outcome == Outcome::Ok && landed && !late {
                    for leaf in leaves(w.field) {
                        let done = self.done.entry(leaf).or_default();
                        *done = w.order.max(*done);
                    }
                }
            }
            self.tidy();
        }
        if self.holder != Some(op) {
            return self.left();
        }
        if data.is_none() {
            let going: Vec<usize> = self.going().into_iter().map(|(l, _)| l).collect();
            for link in going {
                let (w, _) = self.links.get_mut(&link).unwrap().taken.as_mut().unwrap();
                Self::end(&mut self.waiters, w, &outcome);
            }
        }
        self.holder = None;
        if outcome == Outcome::Ok || data.is_some() && !self.going().is_empty() {
            self.start()
        } else {
            None
        }
    }

    /// Whether the reply to DATA `at` on `circuit` can still answer a
    /// write: one in it a writer waits on, or, while it is the circuit's
    /// last DATA, any sent there that none waits on.
    fn owed(&self, circuit: usize, at: u64) -> bool {
        let last = self.last.get(&circuit) == Some(&at);
        self.links.values().any(|l| {
            matches!(&l.taken, Some((w, State::Sent { circuit: c, at: a }))
                if *c == circuit && if w.waiters.is_empty() { last } else { *a == at })
        })
    }

    fn down(&mut self) -> Option<usize> {
        if !self.up {
            return None;
        }
        self.up = false;
        for l in self.links.values_mut() {
            if let Some(mut w) = l.staged.take_if(|w| !w.retry) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
            if let Some((mut w, _)) = l.taken.take_if(|(w, _)| !w.retry) {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
        }
        self.tidy();
        self.left()
    }

    /// The put writes left owing nothing ends; the staged writes go to the
    /// next.
    fn left(&mut self) -> Option<usize> {
        if self.holder.is_none() || self.owes() {
            return None;
        }
        self.holder = None;
        self.start()
    }

    fn connect(&mut self) -> Option<usize> {
        if self.up {
            return None;
        }
        self.up = true;
        self.resend()
    }

    /// A put for the writes to send, asked for by a connect and by an op
    /// whose DATA's binding is lost: the channel's, if it has one.
    /// DATA `at`'s op ended with no reply.
    fn lost(&mut self, at: u64) -> Option<usize> {
        self.datas.remove(&at);
        self.resend()
    }

    fn resend(&mut self) -> Option<usize> {
        if self.holder.is_some() || self.going().is_empty() {
            return None;
        }
        self.start()
    }

    /// The holder's sender dropped before its result.
    fn drop_holder(&mut self) {
        let going: Vec<usize> = self.going().into_iter().map(|(l, _)| l).collect();
        for link in going {
            let (w, _) = self.links.get_mut(&link).unwrap().taken.as_mut().unwrap();
            Self::end(&mut self.waiters, w, &Outcome::Disconnected);
        }
        self.holder = None;
    }

    fn detach(&mut self, link: usize) -> Option<usize> {
        if let Some(mut l) = self.links.remove(&link) {
            if let Some(mut w) = l.staged.take() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
            if let Some((mut w, _)) = l.taken.take() {
                Self::end(&mut self.waiters, &mut w, &Outcome::Disconnected);
            }
        }
        self.left()
    }

    fn view(&self) -> BTreeMap<usize, View> {
        let show = |w: &MWrite| (w.order, w.field.to_string(), w.value.map(str::to_string));
        self.links
            .iter()
            .map(|(&link, l)| {
                let staged = l.staged.as_ref().map(show);
                let taken = l.taken.as_ref().map(|(w, s)| {
                    let (o, f, v) = show(w);
                    (o, f, v, *s)
                });
                (link, (staged, taken))
            })
            .collect()
    }
}

/// An op on `life`'s binding to a target of a scalar `value` and a
/// structure `alarm`, whose fields take any string but [`BAD`]; one into
/// `alarm` replaces what `alarm.severity` was assigned before.
pub(super) struct FakeOp {
    intro: Arc<FieldDesc>,
    life: OpLife,
    assigned: Assigned,
    /// Its circuit is lost by the time it sends.
    lost: bool,
}

impl FakeOp {
    pub(super) fn on(life: OpLife) -> Self {
        let field = |name: &str| (name.into(), FieldDesc::Scalar(ScalarType::Double));
        let alarm = FieldDesc::Structure {
            struct_id: "alarm_t".into(),
            fields: vec![field("severity")].into(),
        };
        let intro = Arc::new(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![field("value"), ("alarm".into(), alarm)].into(),
        });
        Self {
            intro,
            life,
            assigned: Assigned::new(),
            lost: false,
        }
    }
}

impl PutWire for &mut FakeOp {
    type Sent = ();

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    fn life(&self) -> OpLife {
        self.life.clone()
    }

    fn assign(&mut self, path: &str, leaf: &PutLeaf) -> PvaResult<bool> {
        match leaf {
            PutLeaf::Str(s) if BAD.contains(&s.as_str()) => Err(PvaError::InvalidValue(s.clone())),
            PutLeaf::Str(s) => {
                let members = format!("{path}.");
                self.assigned.retain(|p, _| !p.starts_with(&members));
                self.assigned.insert(path.into(), s.clone());
                Ok(true)
            }
            PutLeaf::Typed(PvField::ScalarArray(items)) if items.is_empty() => Ok(false),
            _ => unreachable!("the model writes strings and empty arrays"),
        }
    }

    fn send(self) -> PvaResult<()> {
        if self.assigned.values().any(|v| v == UNSENDABLE) {
            return Err(PvaError::InvalidValue(UNSENDABLE.into()));
        }
        if self.lost {
            return Err(PvaError::Disconnected);
        }
        Ok(())
    }
}

enum Phase {
    Fresh,
    Parked(watch::Receiver<PutState>),
    Initing {
        asked: (ProcMode, bool),
        circuit: Option<usize>,
        state: watch::Receiver<PutState>,
    },
    Sent {
        data: Data,
        circuit: usize,
        /// Its reply came before its circuit was lost.
        queued: bool,
    },
}

struct Task {
    op: usize,
    sending: Sending,
    phase: Phase,
}

struct Circuit {
    alive: Arc<AtomicBool>,
    life: OpLife,
}

struct Driver {
    channel: Arc<Connection>,
    model: Model,
    ops: Vec<Arc<ChannelPut>>,
    tasks: Vec<Task>,
    circuits: Vec<Circuit>,
    serials: Vec<LinkSerial>,
    live_links: Vec<usize>,
    waited: Vec<(Option<oneshot::Receiver<PvaResult<()>>>, Option<Outcome>)>,
    trace: Vec<String>,
}

fn outcome_of(r: &PvaResult<()>) -> Outcome {
    match r {
        Ok(()) => Outcome::Ok,
        Err(PvaError::RemoteError(s)) => Outcome::Refused(s.message().unwrap_or("").to_string()),
        Err(PvaError::Disconnected) => Outcome::Disconnected,
        Err(PvaError::InvalidValue(s)) => Outcome::Unconverted(s.clone()),
        Err(e) => panic!("no model outcome for {e:?}"),
    }
}

fn refused(message: &str) -> PvaError {
    PvaError::RemoteError(crate::proto::Status::error(message))
}

impl Driver {
    fn new() -> Self {
        Self {
            channel: Arc::new(Connection::default()),
            model: Model::default(),
            ops: Vec::new(),
            tasks: Vec::new(),
            circuits: Vec::new(),
            serials: Vec::new(),
            live_links: Vec::new(),
            waited: Vec::new(),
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

    fn live_circuit(&self) -> Option<usize> {
        self.circuits
            .iter()
            .position(|c| c.alive.load(Ordering::SeqCst))
    }

    fn op_id(&self, op: &Arc<ChannelPut>) -> usize {
        self.ops
            .iter()
            .position(|o| Arc::ptr_eq(o, op))
            .expect("a known op")
    }

    fn spawned(&mut self, real: Option<Sending>, model: Option<usize>, what: &str) {
        self.check(real.is_some() == model.is_some(), || {
            format!(
                "{what}: real put started {}, model {model:?}",
                real.is_some()
            )
        });
        if let Some(sending) = real {
            let op = self.ops.len();
            self.check(Some(op) == model, || format!("{what}: op ids drifted"));
            self.ops.push(sending.op.clone());
            self.tasks.push(Task {
                op,
                sending,
                phase: Phase::Fresh,
            });
        }
    }

    fn holder(&self) -> Option<usize> {
        let out = self.channel.outbox.lock();
        out.put.as_ref().map(|slot| self.op_id(&slot.op))
    }

    fn ended(op: &ChannelPut) -> bool {
        matches!(*op.state.borrow(), PutState::Ended)
    }

    /// One step of a task's [`send_put`]: `None` when it returns, else
    /// whether it moved.
    fn poll(&mut self, i: usize) -> Option<bool> {
        let op_id = self.tasks[i].op;
        let op = self.tasks[i].sending.op.clone();
        let ended = Self::ended(&op);
        let live = self.live_circuit();
        let state = match &mut self.tasks[i].phase {
            Phase::Fresh => {
                if ended {
                    return None;
                }
                let mut state = op.state.subscribe();
                state.borrow_and_update();
                state
            }
            Phase::Parked(state) => {
                if ended {
                    return None;
                }
                if !state.has_changed().unwrap_or(false) {
                    return Some(false);
                }
                Event::Read {
                    asked,
                    binding,
                    present,
                    shut,
                } => {
                    let marked = self.world.lock().marked != Marked::Nothing;
                    let built = (self.model).build(op, asked, binding, &present, marked, shut);
                    self.trace.push(format!("  builds {built:?}"));
                    phase = Phase::Idle;
                    let MBuild::Sent {
                        at,
                        sent,
                        superseded,
                        next: held,
                    } = built
                    else {
                        continue;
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
                    self.spawned(next(&mut events), held, "held");
                    phase = Phase::Sent(at);
                }
                if circuit.is_none() && live.is_some() {
                    *circuit = live;
                    return Some(true);
                }
                return Some(false);
            }
            Phase::Sent { data, circuit, .. } => {
                let (data, circuit) = (data.clone(), *circuit);
                let ends = {
                    let out = self.channel.outbox.lock();
                    !out.holds(&op) && !out.owed(&data)
                };
                let model = self.model.holder != Some(op_id) && !self.model.owed(circuit, data.at);
                self.check(ends == model, || {
                    format!(
                        "op {op_id}'s DATA {}: real ends {ends}, model {model}",
                        data.at
                    )
                });
                return if ends { None } else { Some(false) };
            }
        };
        let asked = self.channel.outbox.lock().request(&op);
        let model = self.model.request(op_id);
        self.check(asked == model, || {
            format!("op {op_id}: real request {asked:?}, model {model:?}")
        });
        self.tasks[i].phase = match asked {
            Some(asked) => Phase::Initing {
                asked,
                circuit: live,
                state,
            },
            None => Phase::Parked(state),
        };
        Some(true)
    }

    fn settle(&mut self) {
        loop {
            let mut moved = false;
            let mut i = 0;
            while i < self.tasks.len() {
                match self.poll(i) {
                    Some(true) => {
                        moved = true;
                        i += 1;
                    }
                    Some(false) => i += 1,
                    None => {
                        let task = self.tasks.remove(i);
                        self.check(self.holder() != Some(task.op), || {
                            format!("op {}'s task ended while it held the slot", task.op)
                        });
                        drop(task);
                        moved = true;
                    }
                }
            }
            if !moved {
                break;
            }
        }
    }

    fn real_view(&self) -> BTreeMap<usize, View> {
        let out = self.channel.outbox.lock();
        let show = |w: &Write| {
            let value = match &w.put.value {
                QueuedPut::Str(s) => Some(s.clone()),
                QueuedPut::Forward => None,
                QueuedPut::Field(_) => Some(EMPTY.into()),
            };
            (w.order, w.field.clone(), value)
        };
        out.writes
            .iter()
            .map(|(serial, lw)| {
                let link = self
                    .serials
                    .iter()
                    .position(|s| s == serial)
                    .expect("a known link");
                let staged = lw.staged.as_ref().map(show);
                let taken = lw.taken.as_ref().map(|(w, taken)| {
                    let (o, f, v) = show(w);
                    let sent = |data: &Data| Sent {
                        circuit: self
                            .circuits
                            .iter()
                            .position(|c| c.life.same_binding(&data.on))
                            .expect("a known circuit"),
                        at: data.at,
                    };
                    let state = match taken {
                        Taken::Queued => State::Queued,
                        Taken::Refused(data) => State::Refused(data.as_ref().map(sent)),
                        Taken::Sent(data) => State::Sent(sent(data)),
                    };
                    (o, f, v, state)
                });
                (link, (staged, taken))
            })
            .collect()
    }

    /// Whether a reply answers `w`, sent in DATA `at` on `circuit`: any to
    /// come, or if `came` one that came before its circuit was lost.
    fn answerable(&self, w: &MWrite, circuit: usize, at: u64, came: bool) -> bool {
        let waited = !w.waiters.is_empty();
        self.tasks.iter().any(|t| {
            matches!(&t.phase, Phase::Sent { data, circuit: c, queued }
                if (*queued || !came)
                    && *c == circuit
                    && (data.at == at || !waited && data.at > at))
        })
    }

    /// The writes only another DATA can end.
    fn to_send(&self) -> Vec<MWrite> {
        let mut going = self.model.going();
        going.retain(|(link, _)| {
            let sent = (self.model.links[link].taken.as_ref()).and_then(|(_, state)| state.sent());
            !sent.is_some_and(|sent| self.answerable(sent.at, true))
        });
        going.into_iter().map(|(_, w)| w).collect()
    }

    fn compare(&mut self) {
        let real = self.real_view();
        let model = self.model.view();
        self.check(real == model, || {
            format!("writes differ\n  real:  {real:?}\n  model: {model:?}")
        });
        let holder = self.holder();
        self.check(holder == self.model.holder, || {
            format!("holder: real {holder:?}, model {:?}", self.model.holder)
        });
        self.check(holder.is_none() || self.model.owes(), || {
            format!("op {holder:?} holds the slot owing nothing")
        });
        let refused =
            (real.values()).any(|(_, taken)| matches!(taken, Some((.., State::Refused(_)))));
        self.check(holder.is_none() || !refused, || {
            format!("op {holder:?} leaves a refused write behind")
        });
        for id in 0..self.waited.len() {
            if self.waited[id].1.is_none()
                && let Some(rx) = self.waited[id].0.as_mut()
            {
                match rx.try_recv() {
                    Ok(r) => self.waited[id].1 = Some(outcome_of(&r)),
                    Err(oneshot::error::TryRecvError::Closed) => {
                        self.waited[id].1 = Some(Outcome::Disconnected)
                    }
                    Err(oneshot::error::TryRecvError::Empty) => {}
                }
            }
            let (real, model) = (&self.waited[id].1, &self.model.waiters[id]);
            self.check(real == model, || {
                format!("waiter {id}: real {real:?}, model {model:?}")
            });
        }
        for l in self.model.links.values() {
            let Some((w, State::Sent(sent))) = &l.taken else {
                continue;
            };
            if !self.model.alive[sent.circuit] {
                continue;
            }
            self.check(self.answerable(sent.at, false), || {
                format!(
                    "write {} sent in DATA {} has no reply left to answer it",
                    w.order, sent.at
                )
            });
        }
        let sent = self
            .model
            .links
            .values()
            .filter(|l| matches!(l.taken, Some((_, state)) if state.sent().is_some()))
            .count();
        let replaced = self.tasks.iter().filter(|t| Some(t.op) != holder).count();
        self.check(replaced <= sent, || {
            format!("{replaced} replaced ops live for {sent} links with a sent write")
        });
        if let Some(holder) = self.model.holder
            && self.live_circuit().is_some()
            && !self.to_send().is_empty()
        {
            let moving = self.tasks.iter().any(|t| {
                t.op == holder
                    && matches!(
                        t.phase,
                        Phase::Initing { .. } | Phase::Sent { queued: true, .. }
                    )
            });
            self.check(moving, || {
                format!("op {holder} holds writes to send on a live circuit and sends no INIT")
            });
        }
        if self.live_circuit().is_some() && holder.is_none() {
            let goes = self.model.next().map(|n| n.going).unwrap_or_default();
            let stranded = (self.to_send().into_iter()).find(|w| {
                goes.iter().any(|link| {
                    (self.model.links[link].taken.as_ref()).is_some_and(|(t, state)| {
                        t.order == w.order && !matches!(state, State::Refused(_))
                    })
                })
            });
            self.check(stranded.is_none(), || {
                format!("a writer waits on {stranded:?}, which no put will send")
            });
        }
    }

    fn write(&mut self, rng: &mut Rng) {
        let link = if self.live_links.is_empty() || self.live_links.len() < 4 && rng.one_in(6) {
            self.serials.push(LinkSerial::new());
            self.live_links.push(self.serials.len() - 1);
            self.serials.len() - 1
        } else {
            self.live_links[rng.below(self.live_links.len())]
        };
        let forward = rng.one_in(10);
        let retry = rng.one_in(2);
        let (field, value, proc, block, defer) = if forward {
            ("", None, ProcMode::Pp, false, false)
        } else {
            let field = match rng.below(10) {
                0 => "nope",
                1 | 2 => "alarm",
                3 | 4 => "alarm.severity",
                _ => "",
            };
            let value = match rng.below(10) {
                0 => EMPTY,
                1 | 2 => BAD[rng.below(BAD.len())],
                3 => UNSENDABLE,
                _ => VALUES[rng.below(VALUES.len())],
            };
            let proc = [ProcMode::Default, ProcMode::Npp, ProcMode::Pp][rng.below(3)];
            (field, Some(value), proc, rng.below(5) < 2, rng.one_in(4))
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
                Some(v) => QueuedPut::Str(v.clone()),
            },
            proc: w.proc,
            block,
            retry: w.retry,
        };
        let writer = Writer::Own(self.links[link].serial);
        let real = self.channel.write(writer, w.field, staged, defer);
        let model = self.model.write(link, w, block, defer);
        match (real, model) {
            (Err(Refused::Disconnected), Err(Outcome::Disconnected)) => {}
            (Ok(written), Ok((op, waiter))) => {
                self.check(written.waited.is_some() == waiter.is_some(), || {
                    "a waiter differs".into()
                });
                if waiter.is_some() {
                    self.waited.push((written.waited, None));
                }
                self.spawned(written.sending, op, "write");
            }
            (real, model) => self.fail(&format!(
                "write: real {}, model {}",
                if real.is_ok() { "staged" } else { "refused" },
                if model.is_ok() { "staged" } else { "refused" }
            )),
        }
    }

    fn init_reply(&mut self, rng: &mut Rng) -> bool {
        let ready: Vec<usize> = (0..self.tasks.len())
            .filter(|&i| {
                matches!(self.tasks[i].phase, Phase::Initing { circuit: Some(c), .. }
                    if self.circuits[c].alive.load(Ordering::SeqCst))
            })
            .collect();
        if ready.is_empty() {
            return false;
        }
        let i = ready[rng.below(ready.len())];
        let op_id = self.tasks[i].op;
        let op = self.ops[op_id].clone();
        let Phase::Initing {
            asked,
            circuit: Some(circuit),
            state,
        } = std::mem::replace(&mut self.tasks[i].phase, Phase::Fresh)
        else {
            unreachable!()
        };
        if rng.one_in(8) {
            self.trace.push(format!("op {op_id}: INIT refused"));
            let task = self.tasks.remove(i);
            let next = self
                .channel
                .land(&op, Landing::Unsent(refused("INIT refused")), "PV");
            let model = self
                .model
                .land(op_id, Outcome::Refused("INIT refused".into()), None);
            drop(task);
            self.spawned(next, model, "INIT refused");
            return true;
        }
        self.trace
            .push(format!("op {op_id}: INIT on circuit {circuit}"));
        let mut fake = FakeOp::on(self.circuits[circuit].life.clone());
        fake.lost = rng.one_in(8);
        let built = self
            .channel
            .outbox
            .lock()
            .build(&op, asked, &mut fake, "PV");
        let model = self.model.build(op_id, asked, circuit, fake.lost);
        self.trace.push(format!("  {model:?}"));
        match (built, model) {
            (Build::Asked, MBuild::Asked)
            | (Build::Unsent(PvaError::Disconnected), MBuild::Lost) => {
                self.tasks[i].phase = Phase::Fresh
            }
            (Build::Ended, MBuild::Ended | MBuild::Unconverted) => {
                self.tasks[i].phase = Phase::Parked(state)
            }
            (Build::Sent((), data), MBuild::Sent { at, assigned }) => {
                self.check(data.at == at && fake.assigned == assigned, || {
                    format!("op {op_id}: real DATA {} {:?}", data.at, fake.assigned)
                });
                self.tasks[i].phase = Phase::Sent {
                    data,
                    circuit,
                    queued: false,
                };
            }
            (built, _) => self.fail(&format!(
                "op {op_id}: real build {}",
                match built {
                    Build::Asked => "asks again".into(),
                    Build::Ended => "ended its put".into(),
                    Build::Sent((), data) => format!("sent DATA {}", data.at),
                    Build::Unsent(e) => format!("sent nothing: {e}"),
                }
            )),
        }
        true
    }

    /// The server finishes DATA `at`.
    fn store(&mut self, at: u64) {
        let mut world = self.world.lock();
        let values = world.data(at).values.clone();
        self.trace.push(format!("  DATA {at} stored"));
        world.store.extend(values);
    }

    /// The server reads the target for an op's INIT, or refuses it.
    fn readback(&mut self, rng: &mut Rng) -> bool {
        let reads = self.world.lock().reading.len();
        if reads > 0 {
            self.answer_init(rng.below(reads), rng.one_in(8));
        }
        reads > 0
    }

    fn answer_init(&mut self, i: usize, refused: bool) {
        let mut world = self.world.lock();
        let op = world.reading.swap_remove(i);
        let read = if refused {
            Err(Outcome::Refused("INIT refused".into()))
        } else {
            Ok(world.store.clone())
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
        let i = ready[rng.below(ready.len())];
        let task = self.tasks.remove(i);
        let op_id = task.op;
        let op = self.ops[op_id].clone();
        let Phase::Sent { data, circuit, .. } = &task.phase else {
            unreachable!()
        };
        let (circuit, at) = (*circuit, data.at);
        let ok = !rng.one_in(5);
        self.trace.push(format!(
            "op {op_id}: reply to DATA {at} {}",
            if ok { "ok" } else { "refused" }
        ));
        let (result, outcome) = if ok {
            (Ok(()), Outcome::Ok)
        } else {
            (
                Err(refused("DATA refused")),
                Outcome::Refused("DATA refused".into()),
            )
        };
        let landing = Landing::Answered(data.clone(), result);
        let next = self.channel.land(&op, landing, "PV");
        let model = self.model.land(op_id, outcome, Some((circuit, at)));
        drop(task);
        self.spawned(next, model, "reply");
        true
    }

    /// Every op on the circuit starts over but one whose reply came first,
    /// one with a DATA out asking for the writes the loss leaves to send.
    fn lose_circuit(&mut self, rng: &mut Rng) -> bool {
        let Some(c) = self.live_circuit() else {
            return false;
        };
        self.trace.push(format!("circuit {c} lost"));
        self.circuits[c].alive.store(false, Ordering::SeqCst);
        self.model.alive[c] = false;
        let mut lost_datas = 0;
        for task in &mut self.tasks {
            let on_it = match &mut task.phase {
                Phase::Initing { circuit, .. } => *circuit == Some(c),
                Phase::Sent {
                    circuit, queued, ..
                } if *circuit == c => {
                    *queued = rng.one_in(3);
                    lost_datas += usize::from(!*queued);
                    !*queued
                }
                _ => false,
            };
            if on_it {
                task.phase = Phase::Fresh;
            }
        }
        for _ in 0..lost_datas {
            let real = self.channel.resend();
            let model = self.model.resend();
            self.spawned(real, model, "circuit lost");
        }
        true
    }

    fn monitor_down(&mut self) -> bool {
        if !self.channel.is_up() {
            return false;
        }
        self.trace.push("monitor down".into());
        let real = self.channel.down().expect("the channel was up");
        let model = self.model.down();
        self.spawned(real, model, "monitor down");
        true
    }

    fn new_circuit(&mut self) {
        let alive = Arc::new(AtomicBool::new(true));
        let life = OpLife::for_test(alive.clone());
        self.circuits.push(Circuit { alive, life });
        self.model.alive.push(true);
    }

    /// The channel has a circuit again and its monitor has not said so.
    fn circuit_back(&mut self) -> bool {
        if self.live_circuit().is_some() {
            return false;
        }
        self.new_circuit();
        self.trace
            .push(format!("circuit {:?} without a value", self.live_circuit()));
        true
    }

    fn reconnect(&mut self) -> bool {
        if self.channel.is_up() {
            return false;
        }
        if self.live_circuit().is_none() {
            self.new_circuit();
        }
        self.trace
            .push(format!("connect on circuit {:?}", self.live_circuit()));
        let real = self.channel.connect();
        let model = self.model.connect();
        self.spawned(real, model, "connect");
        true
    }

    /// The holder's task drops before it sends its DATA, as an abort would.
    fn drop_holder(&mut self) -> bool {
        let holder = self.model.holder;
        let Some(i) = (self.tasks.iter())
            .position(|t| Some(t.op) == holder && !matches!(t.phase, Phase::Sent(_)))
        else {
            return false;
        };
        self.trace.push(format!("op {holder}: task dropped"));
        drop(self.tasks.remove(i));
        self.model.drop_holder();
        true
    }

    fn detach(&mut self, rng: &mut Rng) -> bool {
        if self.live_links.is_empty() {
            return false;
        }
        self.leave(here[rng.below(here.len())]);
        true
    }

    fn leave(&mut self, link: usize) {
        self.links[link].here = false;
        self.trace.push(format!("detach link {link}"));
        let real = self.channel.detach(self.serials[link]);
        let model = self.model.detach(link);
        self.spawned(real, model, "detach");
    }

    fn step(&mut self, rng: &mut Rng) {
        loop {
            let done = match rng.below(100) {
                0..30 => {
                    self.write(rng);
                    true
                }
                30..52 => self.init_reply(rng),
                52..76 => self.reply(rng),
                76..82 => self.lose_circuit(rng),
                82..89 => self.monitor_down(),
                89..94 => self.reconnect(),
                94..96 => self.circuit_back(),
                96..98 => self.drop_holder(),
                _ => self.detach(rng),
            };
            if done {
                break;
            }
        }
        self.settle();
        self.compare();
    }

    /// Every put runs to its end, with no further write. A held record is let
    /// go last: until then no write may wait for it on this side, nor one the
    /// server holds back be to a field of an older one holding it.
    fn drain(&mut self, rng: &mut Rng) {
        self.trace.push("drain".into());
        loop {
            // A monitor hears of a lost circuit in the end.
            let unheard = self.model.links.values().any(|l| {
                matches!(&l.taken, Some((w, State::Sent(sent)))
                    if !w.retry && !self.model.alive[sent.circuit])
            });
            let moved = unheard && self.monitor_down()
                || self.reconnect()
                || self.circuit_back()
                || self.readback(rng)
                || self.init_reply(rng)
                || self.serve(rng)
                || self.reply(rng);
            self.settle(rng);
            self.compare();
            if !moved {
                self.check_held();
                if !self.release() {
                    break;
                }
            }
        }
        self.check(self.tasks.is_empty() && self.holder().is_none(), || {
            "a put does not end".into()
        });
        self.check(self.model.waiters.iter().all(Option::is_some), || {
            "a writer waits for ever".into()
        });
    }

    fn check_held(&self) {
        let waits = (self.model.links.values()).find_map(|l| match &l.taken {
            Some((w, State::Queued)) => Some(w),
            Some((w, State::Sent(sent))) if !self.model.alive[sent.circuit] => Some(w),
            _ => None,
        });
        self.check(waits.is_none(), || {
            format!("{waits:?} waits for a record {:?} holds", self.held)
        });
        let Some(Held::By(by)) = self.held else {
            return;
        };
        for &at in self.flying.keys().filter(|at| **at > by) {
            let to: Leaves = (self.model.sent_in(at).iter())
                .flat_map(|(_, w)| writes(w))
                .collect();
            self.check(to.is_disjoint(&self.model.datas[&by].leaves), || {
                format!("DATA {at} is held back by DATA {by}, to a leaf of its own")
            });
        }
    }
}

fn run(seed: u64, steps: usize) {
    let mut rng = Rng(seed);
    let mut driver = Driver::new();
    driver.trace.push(format!("seed {seed}"));
    driver.reconnect();
    driver.settle();
    for _ in 0..steps {
        driver.step(&mut rng);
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
        }
        driver.bind();
        driver.connect();
        driver
    }

    /// A new link's `retry` write to `field`.
    fn writes(&mut self, field: &'static str, defer: bool) -> usize {
        self.links.push(Link {
            serial: LinkSerial::new(),
            field: Some(field),
            mixes: false,
            here: true,
        });
        let w = MWrite {
            order: 0,
            field,
            value: Some((self.model.written + 1).to_string()),
            proc: ProcMode::Default,
            retry: true,
            waiters: Vec::new(),
        };
        self.put(self.links.len() - 1, w, false, defer);
        self.links.len() - 1
    }

    fn holder_task(&self) -> usize {
        let holds = |t: &Task| Some(t.op) == self.model.holder;
        self.tasks.iter().position(holds).expect("a holder")
    }

    /// The holder has its readback, and has still to build its DATA of it.
    fn holder_reads(&mut self) {
        self.poll(self.holder_task());
        while self.read(&mut Rng(0)) {}
        self.answer_init(0, false);
        self.deliver();
    }
}

/// The put replacing a DATA cancels its op and then cannot send its own. It
/// waits for no reply to the one it cancelled.
#[test]
fn a_put_whose_send_fails_after_it_cancelled_a_data_goes_out_again() {
    let mut driver = Driver::scripted();
    driver.writes("alarm.severity", true);
    driver.writes("control", false);
    driver.holder_reads();
    driver.poll(driver.holder_task());
    driver.writes("alarm", true);
    let gone = driver.writes("control", false);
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
        var("PVALINK_MODEL_SEEDS", 3000),
        var("PVALINK_MODEL_STEPS", 80),
    );
    let first = var("PVALINK_MODEL_FIRST_SEED", 0);
    for seed in first..first + seeds {
        run(seed, steps as usize);
    }
}
