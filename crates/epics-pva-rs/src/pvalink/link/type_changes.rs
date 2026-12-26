//! Puts whose INITs give one binding's target another type each time, whose
//! DATAs are answered late or never, and which a server drops as soon as it is
//! told to: what goes out is the newest written, and no processing is lost
//! with a DATA ended, whatever types a value was known by in between.

use std::collections::BTreeMap;

use super::outbox_model::Rng;
use super::*;
use crate::pvdata::ScalarType;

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
}

impl Op {
    fn at(&self, path: &str) -> Option<(usize, &'static str)> {
        let bit = self.intro.bit_for_path(path)?;
        (written_bits(&self.intro).into_iter()).find(|(at, _)| *at == bit)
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

    fn assign(&mut self, path: &str, leaf: &PutLeaf) -> PvaResult<BitSet> {
        let Some((bit, name)) = self.at(path) else {
            return Err(PvaError::InvalidValue(path.into()));
        };
        if !converts(&self.intro, name, number(leaf)) {
            return Err(PvaError::InvalidValue("no state".into()));
        }
        self.values.insert(name, number(leaf));
        let mut assigned = BitSet::new();
        assigned.set(bit);
        Ok(assigned)
    }

    fn holds(&self, path: &str, leaf: &PutLeaf) -> bool {
        let at = self.at(path);
        at.is_some_and(|(_, name)| self.values.get(name) == Some(&number(leaf)))
    }

    fn send(self, changed: &BitSet, superseded: &[OpLife]) -> PvaResult<Self::Sent> {
        let mut data = Values::new();
        for bit in changed.iter() {
            let field = written_bits(&self.intro).into_iter().find(|f| f.0 == bit);
            let (_, name) = field.expect("no other field is written or in the readback");
            data.insert(name, self.values[name]);
        }
        Ok((data, superseded.to_vec()))
    }

    fn again(self) {}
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
    fn step(&mut self, channel: &Connection, rng: &mut Rng) {
        if !self.asked.is_empty() && rng.one_in(3) {
            let ready = self.asked.iter().position(|out| !out.waits());
            let mut out = self.asked.remove(ready.unwrap_or(0));
            self.store.append(&mut out.values);
            self.owed.push(out);
        }
        if !self.owed.is_empty() && rng.one_in(2) {
            let out = self.owed.swap_remove(rng.below(self.owed.len()));
            channel.outbox.lock().answered(&out.data, &Ok(()));
        }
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

fn run(seed: u64) {
    println!("seed {seed}");
    let mut rng = Rng(seed);
    let channel = Arc::new(Connection::default());
    channel.up();
    let life = OpLife::for_test(Arc::new(std::sync::atomic::AtomicBool::new(true)));
    let links = [(); FIELDS.len() + 1].map(|()| LinkSerial::new());
    let (mut server, mut ioid, mut order) = (Server::default(), 0, 0);
    // What each link wrote that no DATA has, and the newest that one had, with
    // its link.
    let mut pending = BTreeMap::new();
    let mut newest = BTreeMap::<&str, (u64, usize)>::new();
    let (mut stale, mut waits) = (Vec::new(), Vec::new());
    for _ in 0..40 {
        let mut put = None;
        for _ in 0..1 + rng.below(3) {
            let n = rng.below(links.len());
            order += 1;
            pending.insert(n, order);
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
            if let Some(sending) = written.sending {
                stale.extend(put.replace(sending));
            }
        }
        let put: Sending = put.expect("each write starts a put");
        if rng.one_in(4) {
            stale.push(put);
            continue;
        }
        loop {
            if !stale.is_empty() && rng.one_in(2) {
                let older: Sending = stale.swap_remove(rng.below(stale.len()));
                let asked = Asked {
                    proc: ProcMode::Pp,
                    block: false,
                };
                let mut op = Op {
                    intro: any_type(&mut rng),
                    life: life.op_for_test(0),
                    values: Values::new(),
                };
                let built = channel.outbox.lock().build(&older.op, asked, &mut op, "");
                assert!(matches!(built, Build::Ended), "a stale put");
            }
            channel.reads(&put.op);
            ioid += 1;
            let mut op = Op {
                intro: any_type(&mut rng),
                life: life.op_for_test(ioid),
                values: server.store.clone(),
            };
            (0..rng.below(4)).for_each(|_| server.step(&channel, &mut rng));
            let has: Vec<_> = written_bits(&op.intro).into_iter().map(|f| f.1).collect();
            // One without a value for its field ends here, though the put asks
            // again, but for one that a newer writes over; one to a field that
            // is not there stays for the next INIT.
            let intro = op.intro.clone();
            let there = |n: usize| match FIELDS.get(n) {
                Some((field, _)) => intro.bit_for_path(field).is_some(),
                None => true,
            };
            let mut over = Values::new();
            for (n, order) in pending.iter().filter(|(n, _)| there(**n)) {
                if let Some((_, name)) = FIELDS.get(*n)
                    && has.contains(name)
                    && converts(&intro, name, *order)
                {
                    let over = over.entry(*name).or_default();
                    *over = (*over).max(*order);
                }
            }
            pending.retain(|n, order| match FIELDS.get(*n) {
                Some((_, name)) if there(*n) => over.get(name).is_some_and(|over| over >= order),
                _ => true,
            });
            let mut out = channel.outbox.lock();
            let Some(asked) = out.next(&put.op).map(|next| next.asks) else {
                break;
            };
            match out.build(&put.op, asked, &mut op, "") {
                Build::Asked(_) => continue,
                Build::Ended => {}
                Build::Unsent(e) => panic!("{e}"),
                Build::Sent((values, ended), data) => {
                    let (mut wrote, mut forward) = (Vec::new(), false);
                    for (n, order) in &pending {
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
            pending.clear();
            break;
        }
    }
    server.asked.sort_by_key(Out::waits);
    (server.asked.iter()).for_each(|out| server.store.extend(&out.values));
    let stored = |(name, (value, _)): (&_, &_)| server.store.get(name) == Some(value);
    assert!(newest.iter().all(stored), "{newest:?}: {:?}", server.store);
}

#[test]
fn the_newest_goes_out_whatever_types_the_target_had() {
    (0..500).for_each(run);
}
