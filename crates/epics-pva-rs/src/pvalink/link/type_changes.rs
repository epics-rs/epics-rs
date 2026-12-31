//! Puts whose INITs give one binding's target another type each time, whose
//! DATAs are answered late or never, and which a server drops as soon as it is
//! told to: what goes out is the newest written, and no processing is lost
//! with a DATA ended, whatever types a value was known by in between.

use std::collections::{BTreeMap, BTreeSet};

use super::outbox_model::{NoReply, Rng};
use super::*;
use crate::pvdata::{PvStructure, ScalarType, ScalarValue};

/// By `value`, `c` or `b`.
type Values = BTreeMap<&'static str, u64>;

/// The links' fields, and what each writes: `value` has three names, one of
/// them only where it is a state.
const FIELDS: [(&str, &str); 5] = [
    ("", "value"),
    ("value", "value"),
    ("value.index", "value"),
    ("c", "c"),
    ("b", "b"),
];

fn structure(id: &str, fields: Vec<(&str, FieldDesc)>) -> FieldDesc {
    let fields: Vec<_> = (fields.into_iter())
        .map(|(name, desc)| (name.into(), desc))
        .collect();
    FieldDesc::Structure {
        struct_id: id.into(),
        fields: fields.into(),
    }
}

fn any_type(rng: &mut Rng) -> Arc<FieldDesc> {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let mut fields = Vec::new();
    for name in ["value", "c", "b"] {
        let desc = match rng.below(8) {
            0 | 1 if !fields.is_empty() || name != "b" => continue,
            2 => structure("", vec![("x", double()), ("y", double())]),
            3 => {
                let choices = FieldDesc::ScalarArray(ScalarType::String);
                structure("enum_t", vec![("index", double()), ("choices", choices)])
            }
            4 if name != "value" => structure("", vec![("value", double()), ("x", double())]),
            _ => double(),
        };
        fields.insert(rng.below(fields.len() + 1), (name, desc));
    }
    Arc::new(structure("", fields))
}

/// The bits of the fields links write in a target of type `intro`.
fn written_bits(intro: &FieldDesc) -> Vec<(usize, &'static str)> {
    let bit = |name: &str, member: &str| intro.bit_for_path(&format!("{name}{member}"));
    let of = |name| {
        let within = bit(name, ".index").or_else(|| bit(name, ".value"));
        let whole = || bit(name, "").filter(|_| bit(name, ".x").is_none());
        Some((within.or_else(whole)?, name))
    };
    ["value", "c", "b"].into_iter().filter_map(of).collect()
}

/// Whether a target of type `intro` takes `value` into `name`: a state is no
/// number of some.
fn converts(intro: &FieldDesc, name: &str, value: u64) -> bool {
    !value.is_multiple_of(4) || intro.bit_for_path(&format!("{name}.index")).is_none()
}

struct Op {
    intro: Arc<FieldDesc>,
    life: OpLife,
    values: Values,
    /// Of `c`, written as a structure or one alone.
    members: BitSet,
    /// The channel's put has a place ahead of it.
    behind: bool,
}

impl Op {
    fn at(&self, bit: usize) -> Option<&'static str> {
        let mut written = written_bits(&self.intro).into_iter();
        written.find(|(at, _)| *at == bit).map(|(_, name)| name)
    }
}

fn number(leaf: &PutLeaf) -> u64 {
    match leaf {
        PutLeaf::Str(s) => s.parse().unwrap(),
        _ => unreachable!("the links write strings"),
    }
}

impl PutWire for &mut Op {
    /// The DATA, and the ops ended first.
    type Sent = (Values, Vec<OpLife>);
    type Claim = ();

    fn intro(&self) -> &Arc<FieldDesc> {
        &self.intro
    }

    fn life(&self) -> OpLife {
        self.life.clone()
    }

    fn present_marks(&self) -> BitSet {
        let mut marks = BitSet::new();
        (written_bits(&self.intro).iter())
            .filter(|(_, name)| self.values.contains_key(name))
            .for_each(|(bit, _)| marks.set(*bit));
        marks
    }

    fn assign(&mut self, target: (usize, &FieldDesc), leaf: &PutLeaf) -> PvaResult<BitSet> {
        let mut assigned = BitSet::new();
        if let PutLeaf::Typed(PvField::Structure(s)) = leaf {
            for ((_, member), target) in s.fields.iter().zip(targets(s, target)) {
                let target = target.ok_or(PvaError::InvalidValue("no member".into()))?;
                if !matches!(member, PvField::Structure(s) if s.fields.is_empty()) {
                    assigned.set(target.0);
                }
            }
            self.members.union_with(&assigned);
            return Ok(assigned);
        }
        let (bit, _) = target;
        assigned.set(bit);
        if self.intro.bit_for_path("c.x") == Some(bit) {
            self.members.set(bit);
            return Ok(assigned);
        }
        let Some(name) = self.at(bit) else {
            return Err(PvaError::InvalidValue(format!("bit {bit}")));
        };
        if !converts(&self.intro, name, number(leaf)) {
            return Err(PvaError::InvalidValue("no state".into()));
        }
        self.values.insert(name, number(leaf));
        Ok(assigned)
    }

    fn holds(&self, (bit, _): (usize, &FieldDesc), leaf: &PutLeaf) -> bool {
        let name = self.at(bit);
        name.is_some_and(|name| self.values.get(name) == Some(&number(leaf)))
    }

    fn send(
        self,
        changed: &BitSet,
        superseded: &[OpLife],
    ) -> PvaResult<(Box<dyn DataReply>, Self::Sent)> {
        let mut data = Values::new();
        for bit in changed.iter().filter(|&bit| !self.members.get(bit)) {
            let field = written_bits(&self.intro).into_iter().find(|f| f.0 == bit);
            let (_, name) = field.expect("no other field is written or in the readback");
            data.insert(name, self.values[name]);
        }
        Ok((Box::new(NoReply), (data, superseded.to_vec())))
    }

    fn again(self, _: &OwedPut) {}

    fn is_behind(&mut self, _: &OwedPut, _: bool, _: &Arc<Notify>) -> Option<task::Instant> {
        (self.behind).then(|| task::Instant::now())
    }

    fn goes_first(&mut self, _: Option<&OwedPut>) {}
}

/// A DATA without its answer.
struct Out {
    data: Data,
    values: Values,
    asked: Asked,
    /// The fields links wrote with it, or with one it took them over from.
    wrote: Vec<&'static str>,
    /// It processes all, as a link asked.
    forward: bool,
}

impl Out {
    /// Whether a server may store it once its record is done with what it is
    /// at, over a newer one that did not wait.
    fn waits(&self) -> bool {
        self.asked.block
    }

    /// What it is to process, a forward more than the fields.
    fn of(&self) -> Vec<&'static str> {
        match self.forward {
            true => vec!["", "value", "c", "b"],
            false => self.wrote.clone(),
        }
    }

    /// Whether one of `others` processes all it was to.
    fn is_replaced(&self, others: &[&Out]) -> bool {
        let by = |other: &Out, field| {
            let as_much = match self.asked.proc {
                ProcMode::Pp => other.asked.proc == ProcMode::Pp,
                _ => other.asked.proc != ProcMode::Npp,
            };
            as_much && other.of().contains(field)
        };
        let of = self.of();
        self.asked.proc == ProcMode::Npp
            || of.iter().all(|field| others.iter().any(|o| by(o, field)))
    }
}

#[derive(Default)]
struct Server {
    store: Values,
    /// What it has not begun, and what it has not answered.
    asked: Vec<Out>,
    owed: Vec<Out>,
}

impl Server {
    /// The puts started once it has answered.
    fn step(&mut self, channel: &Arc<Connection>, rng: &mut Rng) -> Vec<Driven> {
        if !self.asked.is_empty() && rng.one_in(3) {
            let ready = self.asked.iter().position(|out| !out.waits());
            let mut out = self.asked.remove(ready.unwrap_or(0));
            self.store.append(&mut out.values);
            self.owed.push(out);
        }
        if !self.owed.is_empty() && rng.one_in(2) {
            let out = self.owed.swap_remove(rng.below(self.owed.len()));
            let mut outbox = channel.outbox.lock();
            outbox.answered(out.data.at, (Ok(()), FencePoint::default()));
            let started = channel.left(&mut outbox);
            return started.into_iter().flatten().map(Driven::from).collect();
        }
        Vec::new()
    }

    /// `out` comes, and before it the end of the ops `ended`. It has what one
    /// of them that waited wrote, but for the fields returned: those that it
    /// `has` not.
    fn takes(
        &mut self,
        mut out: Out,
        ended: &[OpLife],
        has: impl Fn(&str) -> bool,
    ) -> Vec<&'static str> {
        let ends = |o: &mut Out| ended.iter().any(|op| op.ioid() == o.data.on.ioid());
        let mut gone: Vec<_> = self.asked.extract_if(.., ends).collect();
        gone.extend(self.owed.extract_if(.., ends));
        let over = gone.iter().filter(|g| g.waits()).flat_map(|g| &g.wrote);
        let (along, lost): (Vec<_>, Vec<_>) = over.copied().partition(|name| has(name));
        out.wrote.extend(along);
        self.asked.push(out);
        for g in gone.iter().filter(|g| !g.asked.block) {
            let newer = |o: &&Out| o.data.at > g.data.at;
            let stay: Vec<_> = (self.asked.iter().chain(&self.owed))
                .filter(newer)
                .collect();
            assert!(g.is_replaced(&stay), "{:?} is not processed", g.of());
        }
        lost
    }
}

/// One of the channel's puts, and its INIT that no DATA has followed.
struct Driven {
    sending: Sending,
    init: Option<(Asked, Op)>,
}

impl From<Sending> for Driven {
    fn from(sending: Sending) -> Self {
        Self {
            sending,
            init: None,
        }
    }
}

fn run(seed: u64) {
    println!("seed {seed}");
    let mut rng = Rng(seed);
    let channel = Arc::new(Connection::default());
    channel.up();
    let life = OpLife::for_test(Arc::new(std::sync::atomic::AtomicBool::new(true)));
    let links = [(); FIELDS.len() + 1].map(|()| LinkSerial::new());
    // Of the channel's put or its second: each link, and what it writes.
    let writes = |out: &Outbox, second| -> BTreeMap<usize, u64> {
        let number = |w: &Write| match &w.put.value {
            QueuedPut::Str(s) => s.parse().unwrap(),
            _ => 0,
        };
        let link = |w: &Write| links.iter().position(|link| *link == w.wrote.link);
        out.of(second)
            .map(|g| (link(g.write).unwrap(), number(g.write)))
            .collect()
    };
    let (mut server, mut ioid, mut order) = (Server::default(), 0, 0);
    // The links whose newest no DATA has, and the newest that one had, with
    // its link.
    let mut pending = BTreeSet::new();
    let mut newest = BTreeMap::<&str, (u64, usize)>::new();
    let (mut puts, mut waits) = (Vec::<Driven>::new(), Vec::new());
    for round in 0..40 {
        for _ in 0..1 + rng.below(3) {
            let n = rng.below(links.len());
            order += 1;
            pending.insert(n);
            let any = [ProcMode::Pp, ProcMode::Npp, ProcMode::Default][rng.below(3)];
            let (field, value, proc) = match FIELDS.get(n) {
                Some((field, _)) => (*field, QueuedPut::Str(order.to_string()), any),
                None => ("", QueuedPut::Forward, ProcMode::Pp),
            };
            let staged = StagedPut {
                value,
                proc,
                block: rng.one_in(4),
                retry: false,
            };
            let written = channel.write(Writer::Own(links[n]), field, staged, false, || false);
            let written = written.ok().expect("the channel is up");
            waits.extend(written.waited);
            puts.extend(written.sending.into_iter().flatten().map(Driven::from));
        }
        let mut steps = match rng.below(4) {
            _ if round == 39 => usize::MAX,
            0 => rng.below(8),
            _ => usize::MAX,
        };
        while steps > 0 {
            steps -= 1;
            let asks = |put: &Driven| {
                let out = channel.outbox.lock();
                out.next(&put.sending.op).map(|next| next.asks)
            };
            let runs = |put: &Driven| put.init.is_some() || asks(put).is_some();
            let run: Vec<_> = (0..puts.len()).filter(|&at| runs(&puts[at])).collect();
            if run.is_empty() {
                if round == 39 && !(server.asked.is_empty() && server.owed.is_empty()) {
                    puts.extend(server.step(&channel, &mut rng));
                    continue;
                }
                break;
            }
            let at = run[rng.below(run.len())];
            let asks = asks(&puts[at]);
            let Driven { sending, init } = &mut puts[at];
            let Some((asked, op)) = init else {
                let asks = asks.expect("it runs");
                channel.reads(&sending.op);
                ioid += 1;
                let op = Op {
                    intro: any_type(&mut rng),
                    life: life.op_for_test(ioid),
                    values: server.store.clone(),
                    members: BitSet::new(),
                    behind: false,
                };
                *init = Some((asks, op));
                continue;
            };
            let mut started = Vec::new();
            for _ in 0..rng.below(4) {
                started.extend(server.step(&channel, &mut rng));
            }
            let (asked, intro) = (*asked, op.intro.clone());
            let has: Vec<_> = written_bits(&intro).into_iter().map(|f| f.1).collect();
            let there = |n: usize| match FIELDS.get(n) {
                Some((field, _)) => intro.bit_for_path(field).is_some(),
                None => true,
            };
            op.behind = rng.one_in(2);
            let (held, mut going, next) = {
                let out = channel.outbox.lock();
                let is_second = out.is_second(&sending.op);
                let first = out.put.as_ref().and_then(|put| out.next(&put.op));
                let (mut going, mut next) = (writes(&out, false), writes(&out, true));
                if is_second && first.is_some_and(|first| !first.asks.met_by(asked)) {
                    // The two are one put.
                    going.append(&mut next);
                }
                (out.holds(&sending.op) || is_second, going, next)
            };
            let built = match channel.build(&sending.op, asked, &mut *op, "") {
                Ok((built, next)) => {
                    puts.extend(next.into_iter().flatten().map(Driven::from));
                    built
                }
                Err(_) => {
                    puts.extend(started);
                    continue;
                }
            };
            puts.extend(started);
            let Driven { init, .. } = &mut puts[at];
            if !held {
                assert!(matches!(built, Build::Ended), "a stale put");
                puts.swap_remove(at);
                continue;
            }
            // One without a value for its field ends here, though the put asks
            // again, but for one that a newer writes over; one to a field that
            // is not there stays for the next INIT.
            let mut over = Values::new();
            for (n, order) in going.iter().filter(|(n, _)| there(**n)) {
                if let Some((_, name)) = FIELDS.get(*n)
                    && has.contains(name)
                    && converts(&intro, name, *order)
                {
                    let over = over.entry(*name).or_default();
                    *over = (*over).max(*order);
                }
            }
            going.retain(|n, order| {
                let goes = match FIELDS.get(*n) {
                    Some((_, name)) if there(*n) => over.get(name).is_some_and(|o| o >= order),
                    _ => true,
                };
                if !goes && !next.contains_key(n) {
                    pending.remove(n);
                }
                goes
            });
            match built {
                Build::Asked(_) | Build::Ended => *init = None,
                Build::Unsent(e) => panic!("{e}"),
                Build::Sent((values, ended), data) => {
                    puts.swap_remove(at);
                    let (mut wrote, mut forward) = (Vec::new(), false);
                    for (n, order) in &going {
                        match FIELDS.get(*n) {
                            Some((_, name)) if there(*n) => {
                                let newest = newest.entry(*name).or_default();
                                *newest = (*newest).max((*order, *n));
                                wrote.push(*name);
                            }
                            Some(_) => {}
                            None => forward = true,
                        }
                    }
                    pending.retain(|n| next.contains_key(n) || !going.contains_key(n));
                    // A target of another type holds what was read, and one of
                    // this may yet store the newest.
                    let takes = |name: &str| {
                        newest.get(name).is_some_and(|(value, n)| {
                            has.contains(&name) && there(*n) && converts(&intro, name, *value)
                        })
                    };
                    for (name, value) in values.iter().filter(|(name, _)| takes(name)) {
                        assert_eq!(newest[name].0, *value, "{name}");
                    }
                    let mut lost: Vec<_> = values.keys().copied().collect();
                    lost.retain(|name| !takes(name));
                    let out = Out {
                        data,
                        values,
                        asked,
                        wrote,
                        forward,
                    };
                    lost.extend(server.takes(out, &ended, takes));
                    lost.iter().for_each(|name| _ = newest.remove(name));
                }
            }
        }
    }
    assert!(pending.is_empty(), "{pending:?} never went out");
    server.asked.sort_by_key(Out::waits);
    (server.asked.iter()).for_each(|out| server.store.extend(&out.values));
    let stored = |(name, (value, _)): (&_, &_)| server.store.get(name) == Some(value);
    assert!(newest.iter().all(stored), "{newest:?}: {:?}", server.store);
}

#[test]
fn the_newest_goes_out_whatever_types_the_target_had() {
    (0..500).for_each(run);
}

/// Puts of one channel, each with the type its INIT gives.
struct Script {
    channel: Arc<Connection>,
    life: OpLife,
}

type Waited = Option<oneshot::Receiver<Told>>;

impl Script {
    fn new() -> Self {
        let channel = Arc::new(Connection::default());
        channel.up();
        let life = OpLife::for_test(Arc::new(std::sync::atomic::AtomicBool::new(true)));
        Self { channel, life }
    }

    /// A new link writes `value`, and with no `defer` the DATA goes out to a
    /// target of type `intro`.
    fn write(
        &self,
        (field, value): (&str, u64),
        (proc, retry): (ProcMode, bool),
        block: bool,
        defer: bool,
    ) -> (Option<Sending>, Waited) {
        let staged = StagedPut {
            value: QueuedPut::Str(value.to_string()),
            proc,
            block,
            retry,
        };
        self.stage(field, staged, defer)
    }

    fn stage(&self, field: &str, staged: StagedPut, defer: bool) -> (Option<Sending>, Waited) {
        let link = Writer::Own(LinkSerial::new());
        let written = self.channel.write(link, field, staged, defer, || false);
        let written = written.ok().expect("the channel is up");
        (written.sending.one_put(), written.waited)
    }

    fn op(&self, ioid: u32, intro: &Arc<FieldDesc>) -> Op {
        Op {
            intro: intro.clone(),
            life: self.life.op_for_test(ioid),
            values: Values::new(),
            members: BitSet::new(),
            behind: false,
        }
    }

    fn sends(&self, put: &Sending, ioid: u32, intro: &Arc<FieldDesc>) -> (Values, Data) {
        self.channel.reads(&put.op);
        let mut op = self.op(ioid, intro);
        let mut out = self.channel.outbox.lock();
        let asked = out.next(&put.op).expect("a write to send").asks;
        match out.build(&put.op, asked, &mut op, "") {
            Build::Sent((values, _), data) => (values, data),
            _ => panic!("nothing went out"),
        }
    }
}

/// What newer writes had of a lost one is told by the type it is lost under,
/// not by that of their DATAs.
#[test]
fn a_lost_write_knows_what_is_newer_whatever_type_came_after() {
    let of = |names: [&str; 3]| {
        let fields = names.map(|name| (name, FieldDesc::Scalar(ScalarType::Double)));
        Arc::new(structure("", fields.to_vec()))
    };
    let (first, second) = (of(["value", "b", "c"]), of(["value", "c", "b"]));
    for (newer, again) in [("c", false), ("b", true)] {
        let script = Script::new();
        let sends = |ioid: u32, field: &str, proc, retry, intro: &Arc<FieldDesc>| {
            let (put, _) = script.write((field, ioid.into()), (proc, retry), false, false);
            let put = put.expect("a put");
            let (_, data) = script.sends(&put, ioid, intro);
            (put, data)
        };
        let (_older_op, older) = sends(1, "c", ProcMode::Pp, true, &first);
        let (_newer_op, data) = sends(2, newer, ProcMode::Npp, false, &first);
        script
            .channel
            .outbox
            .lock()
            .answered(data.at, (Ok(()), FencePoint::default()));
        let _other = sends(3, "value", ProcMode::Npp, false, &second);
        script.channel.lost(&older, "");
        let out = script.channel.outbox.lock();
        let going = out.going().next().expect("its processing goes again");
        let left = !going.names(&second).is_empty();
        assert_eq!(left, again, "behind a write to {newer}");
    }
}

/// A waited value that a newer DATA is to take along, and that the target's
/// new type does not take, ends its writer's wait with the reason.
#[test]
fn a_value_taken_along_that_no_longer_converts_is_told() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let state = structure("enum_t", vec![("index", double())]);
    let first = structure("", vec![("value", double()), ("b", double())]);
    let second = structure("", vec![("value", state), ("b", double())]);
    let script = Script::new();
    let npp = (ProcMode::Npp, false);
    script.write(("b", 1), npp, false, true);
    let (put, waited) = script.write(("value", 4), npp, true, false);
    let mut waited = waited.expect("a waiting writer");
    let _op = script.sends(put.as_ref().expect("a put"), 1, &Arc::new(first));
    let (newer, _) = script.write(("b", 3), npp, false, false);
    assert!(waited.try_recv().is_err(), "still out");
    let (values, _) = script.sends(newer.as_ref().expect("a put"), 2, &Arc::new(second));
    assert_eq!(values, Values::from([("b", 3)]));
    let (told, _) = waited.try_recv().expect("told once the DATA is out");
    assert!(matches!(told, Err(PvaError::InvalidValue(_))), "{told:?}");
}

/// A lost write is not told done by newer ones to a part of it when the target
/// comes back without the rest.
#[test]
fn a_lost_write_whose_rest_the_target_lost_is_told_so() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let of = |c| Arc::new(structure("", vec![("c", structure("", c))]));
    let first = of(vec![("x", double()), ("y", double())]);
    let second = of(vec![("x", double())]);
    let live = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let mut script = Script::new();
    script.life = OpLife::for_test(live.clone());
    let mut both = PvStructure::new("");
    for name in ["x", "y"] {
        let value = PvField::Scalar(ScalarValue::Double(1.0));
        both.fields.push((name.into(), value));
    }
    let staged = StagedPut {
        value: QueuedPut::Field(PvField::Structure(both)),
        proc: ProcMode::Npp,
        block: true,
        retry: true,
    };
    let (put, waited) = script.stage("c", staged, false);
    let mut waited = waited.expect("a waiting writer");
    let (_, lost) = script.sends(&put.expect("a put"), 1, &first);
    live.store(false, Ordering::SeqCst);
    script.life = Script::new().life;
    let (newer, _) = script.write(("c.x", 2), (ProcMode::Npp, false), false, false);
    let (_, data) = script.sends(&newer.expect("a put"), 2, &first);
    script
        .channel
        .outbox
        .lock()
        .answered(data.at, (Ok(()), FencePoint::default()));
    let again = script
        .channel
        .lost(&lost, "")
        .one_put()
        .expect("the rest goes again");
    let mut op = script.op(3, &second);
    let mut out = script.channel.outbox.lock();
    let asked = out.next(&again.op).expect("a write to send").asks;
    let built = out.build(&again.op, asked, &mut op, "");
    assert!(matches!(built, Build::Ended));
    let (told, _) = waited.try_recv().expect("told");
    assert!(matches!(told, Err(PvaError::InvalidValue(_))), "{told:?}");
}

/// Nothing goes out for a lost write that a newer one had all of when the
/// target has its field again.
#[test]
fn a_lost_write_written_over_ends_when_the_target_has_its_field_again() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let has = Arc::new(structure("", vec![("value", double()), ("c", double())]));
    let lacks = Arc::new(structure("", vec![("value", double())]));
    let live = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let mut script = Script::new();
    let next = std::mem::replace(&mut script.life, OpLife::for_test(live.clone()));
    let (put, waited) = script.write(("c", 1), (ProcMode::Npp, true), true, false);
    let (_, lost) = script.sends(&put.expect("a put"), 1, &has);
    live.store(false, Ordering::SeqCst);
    script.life = next;
    let (newer, _) = script.write(("c", 2), (ProcMode::Npp, false), false, false);
    let (_, data) = script.sends(&newer.expect("a put"), 2, &has);
    script
        .channel
        .outbox
        .lock()
        .answered(data.at, (Ok(()), FencePoint::default()));
    let (other, _) = script.write(("value", 3), (ProcMode::Npp, false), false, false);
    let (_, data) = script.sends(&other.expect("a put"), 3, &lacks);
    script
        .channel
        .outbox
        .lock()
        .answered(data.at, (Ok(()), FencePoint::default()));
    let again = script
        .channel
        .lost(&lost, "")
        .one_put()
        .expect("it may go again");
    let mut op = script.op(4, &has);
    let mut out = script.channel.outbox.lock();
    let asked = out.next(&again.op).expect("a write to send").asks;
    let built = out.build(&again.op, asked, &mut op, "");
    assert!(matches!(built, Build::Ended));
    let (told, _) = waited.expect("a waiting writer").try_recv().expect("told");
    assert!(told.is_ok(), "{told:?}");
}

/// One INIT, answered at once with its op.
#[derive(Clone)]
struct OneInit {
    op: Arc<Mutex<Option<&'static mut Op>>>,
    next: Arc<Mutex<Option<Sending>>>,
}

impl PutWait for (Values, Vec<OpLife>) {
    async fn waits(&mut self) -> Infallible {
        std::future::pending().await
    }

    fn fault(&self, _: &CircuitFault) {}
}

impl PutClient for OneInit {
    type Op = &'static mut Op;
    type Claim = ();

    async fn begin(
        &self,
        _pv: &str,
        _asked: Asked,
        _owed: &OwedPut,
        _claimed: Option<()>,
        reads: impl FnOnce() + Send,
    ) -> Result<&'static mut Op, PutEnd> {
        reads();
        Ok(self.op.lock().take().expect("one INIT"))
    }

    fn spawn_next(&self, _pv: &str, next: Sending) {
        *self.next.lock() = Some(next);
    }

    fn timeout(&self) -> Duration {
        Duration::from_secs(5)
    }
}

/// A write staged behind a put goes out when the put's INIT shows that it has
/// nothing left to send.
#[test]
fn a_write_staged_behind_a_put_that_its_init_ends_goes_out() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let has = Arc::new(structure("", vec![("value", double()), ("c", double())]));
    let lacks = Arc::new(structure("", vec![("value", double())]));
    let live = Arc::new(std::sync::atomic::AtomicBool::new(true));
    let mut script = Script::new();
    let next = std::mem::replace(&mut script.life, OpLife::for_test(live.clone()));
    let (put, _) = script.write(("c", 1), (ProcMode::Npp, true), false, false);
    let (_, lost) = script.sends(&put.expect("a put"), 1, &has);
    live.store(false, Ordering::SeqCst);
    script.life = next;
    let (newer, _) = script.write(("c", 2), (ProcMode::Npp, false), false, false);
    let (_, data) = script.sends(&newer.expect("a put"), 2, &has);
    script
        .channel
        .outbox
        .lock()
        .answered(data.at, (Ok(()), FencePoint::default()));
    let (other, _) = script.write(("value", 3), (ProcMode::Npp, false), false, false);
    let (_, data) = script.sends(&other.expect("a put"), 3, &lacks);
    script
        .channel
        .outbox
        .lock()
        .answered(data.at, (Ok(()), FencePoint::default()));
    let again = script
        .channel
        .lost(&lost, "")
        .one_put()
        .expect("it may go again");
    let (none, _) = script.write(("value", 4), (ProcMode::Npp, false), false, true);
    assert!(none.is_none(), "it waits behind the put");
    let client = OneInit {
        op: Arc::new(Mutex::new(Some(Box::leak(Box::new(script.op(4, &has)))))),
        next: Arc::default(),
    };
    let mut put = std::pin::pin!(send_put(&client, "", again, None));
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    assert!(put.as_mut().poll(&mut cx).is_pending());
    assert!(put.as_mut().poll(&mut cx).is_ready(), "the put is over");
    let next = client.next.lock().take().expect("the next put");
    let (values, _) = script.sends(&next, 5, &has);
    assert_eq!(values, Values::from([("value", 4)]));
}

fn holding(fields: Vec<(&str, PvField)>) -> PvField {
    let mut s = PvStructure::new("");
    s.fields = (fields.into_iter())
        .map(|(name, member)| (name.into(), member))
        .collect();
    PvField::Structure(s)
}

/// Whether `value`, written to `field` of a target of type `intro`, is over
/// with each more of its bits written newer, which are all it names.
fn staged(value: PvField) -> StagedPut {
    StagedPut {
        value: QueuedPut::Field(value),
        proc: ProcMode::Npp,
        block: false,
        retry: true,
    }
}

fn is_over_with(value: PvField, field: &'static str, intro: &FieldDesc, bits: &[usize]) {
    let script = Script::new();
    let (_put, _) = script.stage(field, staged(value), false);
    let out = script.channel.outbox.lock();
    let write = out.going().next().expect("the write").write;
    assert_eq!(write.names(intro).iter().collect::<Vec<_>>(), bits);
    let mut over = BitSet::new();
    for bit in bits {
        assert!(!write.is_over(&over, intro), "{bit}");
        over.set(*bit);
    }
    assert!(write.is_over(&over, intro));
}

/// Newer writes to every member, however deep, leave none of a structure.
#[test]
fn a_structure_is_over_with_its_last_member() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let one = || PvField::Scalar(ScalarValue::Double(1.0));
    let inner = structure("", vec![("x", double())]);
    let within = structure("", vec![("a", inner), ("y", double())]);
    let intro = structure("", vec![("c", within)]);
    let bits = ["c.a.x", "c.y"].map(|path| intro.bit_for_path(path).expect("a member"));
    let written = holding(vec![("a", holding(vec![("x", one())])), ("y", one())]);
    is_over_with(written, "c", &intro, &bits);
}

/// Two members the text `a.b` could name are two, in what is written and in
/// what stays of it.
#[test]
fn both_spellings_of_a_name_are_two_members() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let one = || PvField::Scalar(ScalarValue::Double(1.0));
    let intro = structure(
        "",
        vec![
            ("a.b", double()),
            ("a", structure("", vec![("b", double())])),
        ],
    );
    let written = holding(vec![("a.b", one()), ("a", holding(vec![("b", one())]))]);
    is_over_with(written, "", &intro, &[1, 3]);
    let members: HashMap<_, _> = Member::all(&intro).into_iter().zip(0..).collect();
    assert_eq!(members.len(), intro.total_bits());
}

#[test]
fn a_repeated_name_goes_by_its_place_and_is_no_field_to_put_to() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let one = || PvField::Scalar(ScalarValue::Double(1.0));
    let intro = structure("", vec![("a", double()), ("b", double()), ("a", double())]);
    let written = holding(vec![("a", one()), ("a", one())]);
    is_over_with(written, "", &intro, &[1, 3]);
    let refused = |field| Place::of(&intro, field).unwrap().refused;
    assert!(refused("b").is_none());
    assert!(refused("a").unwrap().to_string().contains("ambiguous"));
}

/// What newer writes took of a structure leaves the rest of it in its place.
#[test]
fn a_member_written_over_shifts_no_other_of_its_name() {
    let double = || FieldDesc::Scalar(ScalarType::Double);
    let one = || PvField::Scalar(ScalarValue::Double(1.0));
    let names = ["a", "b", "a", "a"];
    let intro = Arc::new(structure("", names.map(|name| (name, double())).to_vec()));
    let script = Script::new();
    let written = holding(names.map(|name| (name, one())).to_vec());
    let (_put, _) = script.stage("", staged(written), false);
    let out = script.channel.outbox.lock();
    let write = out.going().next().expect("the write").write;
    let at = write.place(&intro).expect("the whole");
    for taken in 0..1 << names.len() {
        let mut over = BitSet::new();
        let (gone, left): (Vec<_>, Vec<_>) = (1..=4).partition(|bit| taken >> (bit - 1) & 1 == 1);
        gone.into_iter().for_each(|bit| over.set(bit));
        let mut op = script.op(1, &intro);
        let assigned = write.assign(&at, &over, &mut &mut op).unwrap().unwrap();
        assert_eq!(assigned.iter().collect::<Vec<_>>(), left);
    }
}
