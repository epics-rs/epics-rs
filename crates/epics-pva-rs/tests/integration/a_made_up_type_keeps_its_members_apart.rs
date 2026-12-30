//! Random posts and puts on types whose members are named `a`, `b`, `a.b` and
//! `a.b.a` in every mix, against a model that knows a member by its position
//! alone: each monitor gets the members written that it asked for, and only
//! those.
#![cfg(feature = "client")]

use std::collections::BTreeSet;
use std::io::Cursor;
use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::timeout;
use epics_pva_rs::client_native::ops_v2::{PutLeaf, SubscriptionHandle};
use epics_pva_rs::proto::{BitSet, ByteOrder};
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, Value};
use epics_pva_rs::server_native::SharedPV;
use fact_budget::FACT_BUDGET;

use crate::a_dotted_member_name_is_one_member::{PV, Scene, serve_pv};
use crate::a_pv_s_end_ends_its_channels::Driver;

struct Rng(u64);

impl Rng {
    fn draw(&mut self, below: usize) -> usize {
        self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        (self.0 >> 33) as usize % below
    }
}

fn structure(fields: Vec<(String, FieldDesc)>) -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: fields.into(),
    }
}

fn made_up(rng: &mut Rng, depth: usize) -> FieldDesc {
    let mut names = vec!["a", "b", "a.b", "a.b.a"];
    let members = (0..2 + rng.draw(3)).map(|_| {
        let name = names.swap_remove(rng.draw(names.len()));
        let desc = match depth > 1 && rng.draw(2) == 0 {
            true => made_up(rng, depth - 1),
            false => FieldDesc::Scalar(ScalarType::Int),
        };
        (name.to_string(), desc)
    });
    structure(members.collect())
}

/// The same members in another order at every level.
fn turned(rng: &mut Rng, desc: &FieldDesc) -> FieldDesc {
    let FieldDesc::Structure { fields, .. } = desc else {
        return desc.clone();
    };
    let mut left = fields.to_vec();
    let mut out = Vec::new();
    while !left.is_empty() {
        let (name, desc) = left.swap_remove(rng.draw(left.len()));
        out.push((name, turned(rng, &desc)));
    }
    structure(out)
}

/// The value of a type whose member at each bit is the int at that place.
fn value(desc: &FieldDesc, ints: &[i32]) -> PvField {
    let FieldDesc::Structure { fields, .. } = desc else {
        return PvField::Scalar(ScalarValue::Int(ints[0]));
    };
    let mut bit = 1;
    let members = fields.iter().map(|(name, desc)| {
        let member = value(desc, &ints[bit..]);
        bit += desc.total_bits();
        (name.clone(), member)
    });
    PvField::Structure(PvStructure {
        struct_id: String::new(),
        fields: members.collect(),
    })
}

fn set(bits: impl IntoIterator<Item = usize>) -> BitSet {
    let mut set = BitSet::new();
    bits.into_iter().for_each(|bit| set.set(bit));
    set
}

/// A type, and by bit each member's names from the root and its own type.
struct Type {
    desc: FieldDesc,
    members: Vec<(Vec<String>, FieldDesc)>,
}

impl Type {
    fn new(desc: FieldDesc) -> Self {
        fn walk(desc: &FieldDesc, names: Vec<String>, members: &mut Vec<(Vec<String>, FieldDesc)>) {
            members.push((names.clone(), desc.clone()));
            if let FieldDesc::Structure { fields, .. } = desc {
                for (name, desc) in fields.iter() {
                    walk(
                        desc,
                        [&names[..], std::slice::from_ref(name)].concat(),
                        members,
                    );
                }
            }
        }
        let mut members = Vec::new();
        walk(&desc, Vec::new(), &mut members);
        Self { desc, members }
    }

    fn is_int(&self, bit: usize) -> bool {
        matches!(self.members[bit].1, FieldDesc::Scalar(_))
    }

    /// The ints at the bits and below them.
    fn ints_of(&self, bits: impl IntoIterator<Item = usize>) -> BTreeSet<usize> {
        let below = |bit: usize| bit..bit + self.members[bit].1.total_bits();
        let all = bits.into_iter().flat_map(below);
        all.filter(|&bit| self.is_int(bit)).collect()
    }

    /// The int at each bit, 0 for a structure: by name, as a PV keeps the
    /// members in the order of its last value.
    fn ints_in(&self, value: &PvField) -> Vec<i32> {
        let int = |(names, _): &(Vec<String>, FieldDesc)| {
            let member = names.iter().fold(value, |at, name| match at {
                PvField::Structure(s) => &s.fields.iter().find(|(own, _)| own == name).unwrap().1,
                other => panic!("{other:?}"),
            });
            match member {
                PvField::Scalar(ScalarValue::Int(x)) => *x,
                _ => 0,
            }
        };
        self.members.iter().map(int).collect()
    }

    fn text(&self, bit: usize) -> String {
        self.members[bit].0.join(".")
    }

    /// The member a text means: the reading whose first name has the fewest
    /// parts, then its second, and so on.
    fn meant(&self, text: &str) -> Option<usize> {
        let parts = |bit: &usize| -> Vec<usize> {
            let names = self.members[*bit].0.iter();
            names.map(|name| name.split('.').count()).collect()
        };
        let readings = (1..self.members.len()).filter(|&bit| self.text(bit) == text);
        readings.min_by_key(parts)
    }

    /// The ints a request for one field selects. As with pvxs, an int that a
    /// front part of the text names is one of them.
    fn selected(&self, request: &Option<String>) -> BTreeSet<usize> {
        let Some(text) = request else {
            return self.ints_of([0]);
        };
        let fronts = text.match_indices('.').map(|(dot, _)| &text[..dot]);
        let fronts = fronts.filter_map(|front| self.meant(front));
        let whole = self.meant(text).expect("a member's own text");
        self.ints_of(fronts.filter(|&bit| self.is_int(bit)).chain([whole]))
    }
}

struct Monitor {
    request: Option<String>,
    frames: mpsc::UnboundedReceiver<(Arc<FieldDesc>, bytes::Bytes, ByteOrder)>,
    /// What the frames gave, by bit.
    held: Vec<i32>,
    _handle: SubscriptionHandle,
}

impl Monitor {
    async fn start(scene: &Scene, request: Option<String>) -> Self {
        let expr = PvRequestExpr {
            fields: request.iter().cloned().collect(),
            ..Default::default()
        };
        let (tx, frames) = mpsc::unbounded_channel();
        let on_frame = move |desc: &Arc<FieldDesc>, body, order| {
            let _ = tx.send((desc.clone(), body, order));
        };
        let (client, expr) = (&scene.client, expr.to_pv_field());
        let handle = client.pvmonitor_raw_frames_handle_with_request(PV, expr, on_frame, |_| {});
        Self {
            request,
            frames,
            held: Vec::new(),
            _handle: handle.await.expect("monitor"),
        }
    }

    /// Reads until it holds what the model does and was told of every int in
    /// `written`, and of no other. No frame is left then: writes that meet
    /// give no int twice alike.
    async fn catch_up(&mut self, model: &Model, written: &BTreeSet<usize>) {
        let of = &model.of;
        let want = written & &of.selected(&self.request);
        let mut shown = vec![0; of.members.len()];
        for bit in of.selected(&self.request) {
            shown[bit] = model.ints[bit];
        }
        let mut marked = BTreeSet::new();
        while self.held != shown || !marked.is_superset(&want) {
            let frame = timeout(FACT_BUDGET, self.frames.recv()).await;
            let (desc, body, order) = frame.expect("a frame").expect("the monitor lives");
            assert_eq!(*desc, of.desc);
            let mut body = Cursor::new(&body[..]);
            let changed = BitSet::decode(&mut body, order).expect("changed");
            let mut at = body.position() as usize;
            for bit in of.ints_of(changed.iter()) {
                let int = body.get_ref()[at..at + 4].try_into().unwrap();
                self.held[bit] = match order {
                    ByteOrder::Little => i32::from_le_bytes(int),
                    ByteOrder::Big => i32::from_be_bytes(int),
                };
                marked.insert(bit);
                at += 4;
            }
        }
        assert_eq!(marked, want, "{:?}", self.request);
    }
}

struct Model {
    of: Type,
    ints: Vec<i32>,
    /// The ints assigned since the opening.
    assigned: BTreeSet<usize>,
    last: i32,
}

impl Model {
    /// Opens the PV whole, or with one int of what each request selects.
    fn open(rng: &mut Rng, scene: &Scene, desc: FieldDesc, requests: &[Option<String>]) -> Self {
        let mut model = Self {
            ints: vec![0; desc.total_bits()],
            of: Type::new(desc),
            assigned: BTreeSet::new(),
            last: 0,
        };
        let start = model.fresh();
        let whole = rng.draw(2) == 0;
        let one_of = |request| {
            let ints = Vec::from_iter(model.of.selected(request));
            ints[rng.draw(ints.len())]
        };
        let bits = match whole {
            true => vec![0],
            false => requests.iter().map(one_of).collect(),
        };
        model.assign(&bits, &start);
        let (desc, value) = (model.of.desc.clone(), value(&model.of.desc, &model.ints));
        let opened = match whole {
            true => scene.pv.open(desc, value),
            false => (scene.pv).open_value(Value::from_parts(desc, value, set(bits))),
        };
        opened.expect("open");
        model
    }

    /// Ints never used before.
    fn fresh(&mut self) -> Vec<i32> {
        let first = self.last + 1;
        self.last += self.ints.len() as i32;
        (first..=self.last).collect()
    }

    fn assign(&mut self, bits: &[usize], from: &[i32]) -> BTreeSet<usize> {
        let written = self.of.ints_of(bits.iter().copied());
        for &bit in &written {
            self.ints[bit] = from[bit];
        }
        self.assigned.extend(&written);
        written
    }

    /// One random write in one of its ways: the ints it sends. One not
    /// `alone` is a post, which waits for nobody.
    async fn write(&mut self, rng: &mut Rng, scene: &Scene, alone: bool) -> BTreeSet<usize> {
        let (pv, client) = (&scene.pv, &scene.client);
        let new = self.fresh();
        let of = &self.of;
        let mut bits: Vec<_> = (0..1 + rng.draw(3))
            .map(|_| 1 + rng.draw(new.len() - 1))
            .collect();
        let whole = value(&of.desc, &new);
        let way = rng.draw(if alone { 8 } else { 4 });
        if way > 4 {
            bits.truncate(1);
            bits[0] = of.meant(&of.text(bits[0])).unwrap();
        }
        let text = of.text(bits[0]);
        let typed = [(
            text.clone(),
            PutLeaf::Typed(value(&of.members[bits[0]].1, &new[bits[0]..])),
        )];
        match way {
            0 => {
                let marks = set(bits.clone());
                pv.post_delta(&marks, &whole).expect("post");
            }
            1 => {
                let value = Value::from_parts(of.desc.clone(), whole, set(bits.clone()));
                pv.post_value(&value).expect("post");
            }
            2 => {
                bits = vec![0];
                pv.try_post_checked(whole).expect("post");
            }
            3 => {
                let to = Type::new(turned(rng, &of.desc));
                let place = |names: &Vec<String>, of: &Type| {
                    let mut all = of.members.iter();
                    all.position(|(other, _)| other == names).unwrap()
                };
                let marks = set(bits.iter().map(|&bit| place(&of.members[bit].0, &to)));
                let new = to.members.iter().map(|(names, _)| new[place(names, of)]);
                let whole = value(&to.desc, &new.collect::<Vec<_>>());
                pv.put_delta(&to.desc, &marks, whole).expect("put");
            }
            4 => {
                let put = client.pvput_begin(PV, None, false).await.expect("begin");
                let put = put.commit(&whole, &set(bits.clone())).await;
                put.expect("put");
            }
            5 if of.is_int(bits[0]) => {
                let int = new[bits[0]].to_string();
                let put = client.pvput_field(PV, &text, &int).await;
                put.expect("put");
            }
            7 => {
                let put = client.pvput_begin(PV, None, true).await.expect("begin");
                let put = put.commit_fields_onto_present(&typed).await;
                put.expect("put");
            }
            _ => {
                let put = client.pvput_fields_typed(PV, &typed, None);
                put.await.expect("put");
            }
        }
        let mut written = self.assign(&bits, &new);
        if way == 7 {
            written.extend(&self.assigned);
        }
        let held = self.of.ints_in(&pv.current().expect("open"));
        assert_eq!(held, self.ints, "way {way}");
        written
    }
}

/// One PV's life: opened, written to, closed, opened with its members in
/// another order, and written to again.
async fn life(seed: u64, driver: Driver) {
    let rng = &mut Rng(seed);
    let scene = serve_pv(driver, SharedPV::build_mailbox());
    let mut desc = made_up(rng, 3);
    let of = Type::new(desc.clone());
    println!("seed {seed} {driver:?}");
    let requests = [0; 2].map(|_| Some(of.text(1 + rng.draw(of.members.len() - 1))));
    let requests = [&requests[..], &[None]].concat();

    let mut monitors: Vec<Monitor> = Vec::new();
    for _ in 0..2 {
        let mut model = Model::open(rng, &scene, desc.clone(), &requests);
        if monitors.is_empty() {
            for request in &requests {
                monitors.push(Monitor::start(&scene, request.clone()).await);
            }
        }
        let mut written = model.assigned.clone();
        for monitor in &mut monitors {
            monitor.held = vec![0; model.ints.len()];
        }
        for _ in 0..15 {
            for monitor in &mut monitors {
                monitor.catch_up(&model, &written).await;
            }
            // Several writes at once meet in a monitor's queue.
            written.clear();
            let writes = [1, 1, 1, 12][rng.draw(4)];
            for _ in 0..writes {
                written.extend(model.write(rng, &scene, writes == 1).await);
            }
        }
        for monitor in &mut monitors {
            monitor.catch_up(&model, &written).await;
        }
        let got = scene.client.pvget_marked(PV).await.expect("get");
        let marked = got.marked.map_or(vec![0], |bits| bits.iter().collect());
        assert_eq!(model.of.ints_of(marked), model.assigned);
        assert_eq!(model.of.ints_in(&got.value), model.ints);
        desc = turned(rng, &desc);
        scene.pv.close();
    }
}

#[epics_macros_rs::epics_test]
async fn a_life_of_writes_marks_what_was_written() {
    for seed in 1..=8 {
        for driver in Driver::ALL {
            life(seed, *driver).await;
        }
    }
}
