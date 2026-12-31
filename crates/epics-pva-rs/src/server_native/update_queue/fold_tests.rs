//! What a full [`UpdateQueue`] does with the posts of a group whose members
//! are posted one by one.

use std::collections::{BTreeMap, BTreeSet};

use super::super::generated_orders::Dice;
use super::*;
use crate::nt::NTScalar;
use crate::proto::BitSet;
use crate::pvdata::{FieldDesc, ScalarType};
use crate::server_native::source::{Marks, MonitorUpdate};

/// The step at which each member's value was posted.
type Says = BTreeMap<usize, i32>;

/// In every leaf a post does not mark: a source may be ahead there of the
/// posts still to come.
const AHEAD: i32 = -1;

fn name(member: usize) -> String {
    format!("m{member}")
}

fn structure(fields: Vec<(String, PvField)>) -> PvField {
    let mut s = PvStructure::new("");
    s.fields.extend(fields);
    PvField::Structure(s)
}

fn leaf(n: i32, len: usize) -> PvField {
    PvField::ScalarArrayTyped(TypedScalarArray::Int(vec![n; len].into()))
}

fn update(value: PvField, marked: Option<Marks>) -> MonitorUpdate {
    MonitorUpdate {
        marked,
        ..MonitorUpdate::from(value)
    }
}

fn paths(paths: &[&str]) -> Option<Marks> {
    Some(paths.iter().map(|p| p.to_string()).collect())
}

/// The elements of each member's array, and the type for posts that mark by
/// bit.
struct Group {
    len: Vec<usize>,
    desc: Option<Arc<FieldDesc>>,
}

impl Group {
    fn new(len: Vec<usize>, by_bit: bool) -> Self {
        let field = |m| (name(m), FieldDesc::ScalarArray(ScalarType::Int));
        let fields: Vec<_> = (0..len.len()).map(field).collect();
        let desc = by_bit.then(|| {
            Arc::new(FieldDesc::Structure {
                struct_id: String::new(),
                fields: fields.into(),
            })
        });
        Self { len, desc }
    }

    fn of_scalars(width: usize) -> Self {
        Self::new(vec![1; width], false)
    }

    fn post(&self, members: &[usize], n: i32) -> MonitorUpdate {
        let marked = match &self.desc {
            None => members.iter().map(|&m| name(m)).collect(),
            Some(desc) => {
                let mut bits = BitSet::new();
                members.iter().for_each(|m| bits.set(m + 1));
                Marks::Bits {
                    desc: desc.clone(),
                    bits: bits.into(),
                }
            }
        };
        let value = |(m, &len): (usize, &usize)| match members.contains(&m) {
            true => (name(m), leaf(n, len)),
            false => (name(m), leaf(AHEAD, 1)),
        };
        update(
            structure(self.len.iter().enumerate().map(value).collect()),
            Some(marked),
        )
    }

    fn says(&self, update: &MonitorUpdate) -> Says {
        let marked = update.marked.clone().expect("marked").into_vec();
        let PvField::Structure(value) = &*update.value else {
            panic!("{:?}", update.value);
        };
        (0..self.len.len())
            .filter(|&m| marked.contains(&name(m)))
            .map(|m| match value.get_field(&name(m)) {
                Some(PvField::ScalarArrayTyped(TypedScalarArray::Int(v))) => (m, v[0]),
                other => panic!("{other:?}"),
            })
            .collect()
    }
}

/// An update that shares a leaf with every other: pvxs's rule, a full queue
/// folds every post into its tail.
struct ByTail(MonitorUpdate);

impl From<MonitorUpdate> for ByTail {
    fn from(update: MonitorUpdate) -> Self {
        Self(update)
    }
}

impl From<ByTail> for MonitorUpdate {
    fn from(update: ByTail) -> Self {
        update.0
    }
}

impl SquashTail for ByTail {
    fn squash(&mut self, newer: Self) {
        self.0.squash(newer.0);
    }
    fn is_terminal(&self) -> bool {
        self.0.is_terminal()
    }
    fn is_rights_change(&self) -> bool {
        self.0.is_rights_change()
    }
    fn queued_bytes(&self) -> usize {
        self.0.queued_bytes()
    }
}

#[derive(Debug)]
enum Step {
    Post(Vec<usize>),
    Take,
    Rights,
    /// A reply waits from here on, or all have gone.
    Reply {
        waits: bool,
    },
    End,
}

/// Where a case is short of bytes for the large arrays among its members.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Short {
    Nowhere,
    OnTheConnection,
    BehindAReply,
}

struct Case {
    group: Group,
    limit: usize,
    room: usize,
    /// What other monitors of the connection hold.
    others: usize,
    steps: Vec<Step>,
}

/// What a client is sent.
struct Sent {
    updates: Vec<(Says, BTreeSet<String>)>,
    /// How many were queued after each step.
    lens: Vec<usize>,
}

impl Case {
    fn of_posts(width: usize, limit: usize, posts: &[&[usize]]) -> Self {
        Self {
            group: Group::of_scalars(width),
            limit,
            room: usize::MAX,
            others: 0,
            steps: posts.iter().map(|post| Step::Post(post.to_vec())).collect(),
        }
    }

    fn generated(seed: u64, only_posts: bool, short: Short) -> Self {
        let large = short != Short::Nowhere;
        let mut dice = Dice(seed);
        let mut below = |n: usize| dice.below(n as u64) as usize;
        let width = 1 + below(8);
        let len = (0..width).map(|_| if large && below(3) == 0 { 4000 } else { 1 });
        let len: Vec<_> = len.collect();
        let (takes, replies, rights) = (below(2) == 0, below(2) == 0, below(3) == 0);
        let mut steps: Vec<_> = (0..4 + below(30))
            .map(|_| {
                let (first, more) = (below(width), below(width));
                let more = if below(4) == 0 { more } else { 0 };
                match below(20) {
                    0..5 if takes && !only_posts => Step::Take,
                    5..7 if replies && !only_posts => Step::Reply {
                        waits: below(2) == 0,
                    },
                    7 if rights && !only_posts => Step::Rights,
                    _ => Step::Post((first..=first + more).map(|m| m % width).collect()),
                }
            })
            .collect();
        if !only_posts && below(4) == 0 {
            steps.push(Step::End);
        }
        let limit = 1 + below(5);
        let (room, others) = match short {
            Short::Nowhere => (usize::MAX, 0),
            Short::OnTheConnection => (below(80_000), 0),
            Short::BehindAReply => (usize::MAX, HELD_BYTES - below(80_000)),
        };
        Self {
            limit,
            room,
            others,
            group: Group::new(len, below(2) == 0),
            steps,
        }
    }

    /// MUST NOT, whatever folds: send a value on the other side of a rights
    /// change, or ahead of the reply it was posted behind; or count other
    /// bytes than those behind the front.
    fn run<T>(&self) -> Sent
    where
        T: SquashTail + From<MonitorUpdate> + Into<MonitorUpdate>,
    {
        let budget = Arc::new(QueueBudget::new(self.room));
        budget.take(self.others);
        let mut queue = UpdateQueue::<T>::new(Some(Arc::clone(&budget)));
        let (mut reply, mut rights, mut rights_sent) = (0, 0, 0);
        let mut posted = BTreeMap::new();
        let (mut updates, mut lens) = (Vec::new(), Vec::new());
        let mut send = |update: T, posted: &BTreeMap<i32, (u64, u32)>| {
            let update: MonitorUpdate = update.into();
            if update.rights_changed {
                rights_sent += 1;
            } else if !update.type_changed {
                let says = self.group.says(&update);
                for n in says.values() {
                    let (behind, after) = posted[n];
                    assert!(budget.replies.is_due(behind), "{n} ahead of its reply");
                    assert_eq!(after, rights_sent, "{n} across a rights change");
                }
                updates.push((says, update.overrun.into_iter().collect()));
            }
        };
        for (step, n) in self.steps.iter().zip(0..) {
            match step {
                Step::Post(members) => {
                    posted.insert(n, (reply, rights));
                    let found = queue.len();
                    let post = self.group.post(members, n).into();
                    if queue.post(self.limit, post, false) == Posted::Squashed {
                        assert_eq!(queue.len(), found);
                    }
                }
                Step::Take => queue.pop_due().into_iter().for_each(|u| send(u, &posted)),
                Step::Rights => {
                    let rights_change = MonitorUpdate::rights_change().into();
                    let kept = queue.post(self.limit, rights_change, false);
                    rights += u32::from(kept != Posted::Dropped);
                }
                Step::Reply { waits } => {
                    reply += u64::from(*waits);
                    budget.replies.set(reply, waits.then_some(reply));
                }
                Step::End => {
                    queue.post(self.limit, MonitorUpdate::type_change().into(), false);
                }
            }
            lens.push(queue.len());
            let held = queue.slots.iter().skip(1).map(|s| s.update.queued_bytes());
            assert_eq!(budget.used(), self.others + held.sum::<usize>());
        }
        budget.replies.set(reply, None);
        std::iter::from_fn(|| queue.pop_due()).for_each(|u| send(u, &posted));
        assert!(queue.is_empty());
        assert_eq!(budget.used(), self.others);
        Sent { updates, lens }
    }

    fn posts(&self) -> impl DoubleEndedIterator<Item = (i32, &Vec<usize>)> {
        let steps = self.steps.iter().enumerate();
        steps.filter_map(|(n, step)| match step {
            Step::Post(members) => Some((n as i32, members)),
            _ => None,
        })
    }

    fn values(&self) -> BTreeSet<(usize, i32)> {
        self.posts()
            .flat_map(|(n, members)| members.iter().map(move |&m| (m, n)))
            .collect()
    }

    /// The values posted that no update brings.
    fn lost(&self) -> Vec<(usize, i32)> {
        let sent = self.run::<MonitorUpdate>().values();
        self.values().difference(&sent).copied().collect()
    }

    /// The fewest updates that bring every value posted, in its order.
    fn fewest(&self) -> usize {
        let (mut updates, mut members) = (1, BTreeSet::<&usize>::new());
        for (_, post) in self.posts() {
            if post.iter().any(|m| members.contains(m)) {
                updates += 1;
                members.clear();
            }
            members.extend(post);
        }
        updates
    }
}

impl Sent {
    fn values(&self) -> BTreeSet<(usize, i32)> {
        let updates = self.updates.iter();
        updates
            .flat_map(|(says, _)| says.iter().map(|(&m, &n)| (m, n)))
            .collect()
    }

    fn says(&self) -> Vec<Vec<(usize, i32)>> {
        let updates = self.updates.iter();
        updates
            .map(|(says, _)| says.iter().map(|(&m, &n)| (m, n)).collect())
            .collect()
    }

    /// MUST: a value marked is one posted; a member's values keep their order
    /// and its last one arrives; `overrun` names exactly the members of which a
    /// value is missing.
    fn check(&self, case: &Case, seed: u64) {
        let mut last = Says::new();
        for (says, overrun) in &self.updates {
            let mut missing = BTreeSet::new();
            for (&m, &n) in says {
                let before = last.insert(m, n).unwrap_or(AHEAD);
                assert!(before < n, "seed {seed}: m{m} back from {before} to {n}");
                let mut between = case.posts().filter(|&(at, _)| before < at && at < n);
                if between.any(|(_, post)| post.contains(&m)) {
                    missing.insert(name(m));
                }
            }
            assert_eq!(*overrun, missing, "seed {seed}");
        }
        assert!(self.values().is_subset(&case.values()), "seed {seed}");
        let newest: Says = case.values().into_iter().collect();
        assert_eq!(last, newest, "seed {seed}: the last values");
    }
}

/// MUST NOT: lose a value that pvxs's rule sends.
#[test]
fn a_full_queue_loses_no_value_that_a_fold_into_the_tail_keeps() {
    let (mut lost, mut by_tail) = (0, 0);
    for seed in 0..4_000 {
        let case = Case::generated(seed, false, Short::Nowhere);
        let (sent, reference) = (case.run::<MonitorUpdate>(), case.run::<ByTail>());
        sent.check(&case, seed);
        assert_eq!(sent.lens, reference.lens, "seed {seed}");
        let (posted, sent, kept) = (case.values(), sent.values(), reference.values());
        let gone: Vec<_> = kept.difference(&sent).collect();
        assert!(gone.is_empty(), "seed {seed}: lost {gone:?}");
        lost += posted.difference(&sent).count();
        by_tail += posted.difference(&kept).count();
    }
    assert!(lost < by_tail);
}

/// At the bound on bytes the queue holds other updates than by pvxs's rule, so
/// it may lose another value: fewer in all.
#[test]
fn a_queue_full_by_its_bytes_loses_fewer_values_than_a_fold_into_the_tail() {
    for short in [Short::OnTheConnection, Short::BehindAReply] {
        let (mut lost, mut by_tail) = (0, 0);
        for seed in 0..4_000 {
            let case = Case::generated(seed, false, short);
            let sent = case.run::<MonitorUpdate>();
            sent.check(&case, seed);
            let (posted, sent) = (case.values(), sent.values());
            let kept = case.run::<ByTail>().values();
            lost += posted.difference(&sent).count();
            by_tail += posted.difference(&kept).count();
        }
        assert!(lost < by_tail, "{short:?}: {lost} of {by_tail}");
    }
}

/// Each member of a group of NTScalars twice in a tick, two updates apart: the
/// bytes that may be held behind a waiting reply bound no join while none waits.
#[test]
fn a_join_has_the_room_of_the_connection() {
    let nt = NTScalar::new(ScalarType::Double)
        .with_display()
        .with_control()
        .with_value_alarm()
        .create();
    for (members, others) in [(36, 0), (16, 300 << 10)] {
        let budget = Arc::new(QueueBudget::default());
        budget.take(others);
        let mut queue = UpdateQueue::new(Some(Arc::clone(&budget)));
        let group = structure((0..members).map(|m| (name(m), nt.clone())).collect());
        for m in (0..members).chain(0..members) {
            queue.post(4, update(group.clone(), paths(&[&name(m)])), false);
        }
        let told: usize = std::iter::from_fn(|| queue.pop_front())
            .map(|update| BTreeSet::from_iter(update.marked.unwrap().into_vec()).len())
            .sum();
        assert_eq!(told, 2 * members, "{others} bytes held by others");
    }
}

/// They bound a join for a post that stands behind one.
#[test]
fn a_join_for_a_post_behind_a_waiting_reply_has_the_room_held_there() {
    let group = Group::of_scalars(2);
    for (waits, sent) in [
        (None, [vec![(0, 0), (1, 1)], vec![(0, 2)]]),
        (Some(1), [vec![(0, 0)], vec![(0, 2), (1, 1)]]),
    ] {
        let budget = Arc::new(QueueBudget::default());
        budget.take(HELD_BYTES);
        let mut queue = UpdateQueue::new(Some(Arc::clone(&budget)));
        queue.post(2, group.post(&[0], 0), false);
        queue.post(2, group.post(&[1], 1), false);
        budget.replies.set(1, waits);
        queue.post(2, group.post(&[0], 2), false);
        let told = std::iter::from_fn(|| queue.pop_front()).map(|update| group.says(&update));
        assert!(told.eq(sent.map(Says::from_iter)), "waits: {waits:?}");
    }
}

/// With no reader, a value is lost only where `queueSize` updates cannot bring
/// them all in the order posted.
#[test]
fn a_burst_loses_a_value_only_where_no_joining_of_neighbours_keeps_it() {
    for seed in 0..4_000 {
        let case = Case::generated(seed, true, Short::Nowhere);
        if case.fewest() <= case.limit {
            let lost = case.lost();
            assert!(lost.is_empty(), "seed {seed}: lost {lost:?}");
        }
    }
}

/// Sixteen members, one of which posts twice before the client reads.
#[test]
fn a_member_that_posts_twice_in_a_burst_keeps_both_values() {
    let each: Vec<_> = (0..16).map(|m| [m]).collect();
    for twice in 0..16 {
        let mut posts: Vec<&[usize]> = each.iter().map(|m| &m[..]).collect();
        posts.insert(twice, &each[twice]);
        assert_eq!(
            Case::of_posts(16, 4, &posts).lost(),
            [],
            "m{twice} in a row"
        );
        posts.remove(twice);
        posts.push(&each[twice]);
        assert_eq!(Case::of_posts(16, 4, &posts).lost(), [], "m{twice} last");
    }
}

/// The last post is folded into the tail only when no two updates before it
/// can be joined, though it shares no member with the tail either.
#[test]
fn the_oldest_pair_joins_before_a_post_folds_into_the_tail() {
    let case = Case::of_posts(3, 2, &[&[0], &[1], &[2], &[0], &[2]]);
    let sent = case.run::<MonitorUpdate>();
    assert_eq!(
        sent.says(),
        [vec![(0, 0), (1, 1), (2, 2)], vec![(0, 3), (2, 4)]]
    );
    assert!(sent.updates.iter().all(|(_, overrun)| overrun.is_empty()));
}

/// The two in front share no member, the two behind them do.
#[test]
fn the_pair_that_joins_need_not_stand_at_the_tail() {
    let case = Case::of_posts(2, 3, &[&[0], &[1], &[1], &[1]]);
    assert_eq!(case.lost(), []);
}

/// Every two neighbours share a member.
#[test]
fn without_a_pair_to_join_the_tail_takes_the_post() {
    let case = Case::of_posts(2, 2, &[&[0], &[0, 1], &[0]]);
    let sent = case.run::<MonitorUpdate>();
    assert_eq!(sent.says(), case.run::<ByTail>().says());
    assert_eq!(sent.says(), [vec![(0, 0)], vec![(0, 2), (1, 1)]]);
}

/// Updates that waited for a reply and come due stand over the limit: a join
/// alone makes no room there, and the post would write over what it moved.
#[test]
fn a_pair_joins_only_with_room_for_the_post() {
    let mut case = Case::of_posts(2, 1, &[]);
    case.steps = vec![
        Step::Reply { waits: true },
        Step::Post(vec![0, 1]),
        Step::Post(vec![1]),
        Step::Post(vec![0]),
        Step::Reply { waits: false },
        Step::Post(vec![1]),
    ];
    let sent = case.run::<MonitorUpdate>();
    assert_eq!(
        sent.says(),
        [vec![(0, 1), (1, 1)], vec![(0, 3), (1, 2)], vec![(1, 5)]]
    );
}

/// The place where the search for a pair goes on moves with the queue.
#[test]
fn a_pair_joins_after_a_take_and_a_removal() {
    let group = Group::of_scalars(3);
    for remove in [false, true] {
        let mut queue = UpdateQueue::new(None);
        for (n, m) in [0, 0, 0, 1].into_iter().enumerate() {
            queue.post(3, group.post(&[m], n as i32), false);
        }
        assert_eq!(group.says(&queue.pop_front().unwrap()), [(0, 0)].into());
        if remove {
            queue.retain(|update| group.says(update)[&0] != 1);
            queue.post(3, group.post(&[2], 4), false);
        }
        queue.post(3, group.post(&[1], 5), false);
        queue.post(3, group.post(&[1], 6), false);
        let sent: Vec<_> = std::iter::from_fn(|| queue.pop_front())
            .map(|update| group.says(&update))
            .collect();
        let first = if remove {
            Says::from([(0, 2), (1, 3), (2, 4)])
        } else {
            Says::from([(0, 1)])
        };
        assert_eq!(sent[0], first);
        assert_eq!(sent.last(), Some(&Says::from([(1, 6)])));
        assert_eq!(sent.len(), 3);
    }
}

/// A mark covers what lies under it, by name and by bit, and no marks at all
/// are every leaf.
#[test]
fn what_marks_a_structure_shares_a_leaf_with_what_marks_a_member_of_it() {
    let of = |struct_fields: Vec<(&str, FieldDesc)>| FieldDesc::Structure {
        struct_id: String::new(),
        fields: struct_fields
            .into_iter()
            .map(|(n, d)| (n.into(), d))
            .collect::<Vec<_>>()
            .into(),
    };
    let int = || FieldDesc::ScalarArray(ScalarType::Int);
    let desc = Arc::new(of(vec![("a", of(vec![("b", int())])), ("ab", int())]));
    let bit = |bit| {
        let mut bits = BitSet::new();
        bits.set(bit);
        Some(Marks::Bits {
            desc: desc.clone(),
            bits: bits.into(),
        })
    };
    let value = |n: i32| {
        structure(vec![
            ("a".into(), structure(vec![("b".into(), leaf(n, 1))])),
            ("ab".into(), leaf(n, 1)),
        ])
    };
    let joins = |older: &Option<Marks>, newer: &Option<Marks>| {
        let mut queue = UpdateQueue::new(None);
        for (marked, n) in [(older, 1), (newer, 2), (&None, 3)] {
            queue.post(2, update(value(n), marked.clone()), false);
        }
        let first = queue.pop_front().unwrap();
        *first.value != value(1)
    };
    let wide = [None, bit(0), bit(1), paths(&["a"])];
    let narrow = [bit(2), paths(&["a.b"])];
    for a in wide.iter().chain(&narrow) {
        for b in wide.iter().chain(&narrow) {
            assert!(!joins(a, b), "{a:?} {b:?}");
        }
    }
    for a in wide[2..].iter().chain(&narrow) {
        for other in [bit(3), paths(&["ab"])] {
            assert!(joins(a, &other), "{a:?} {other:?}");
            assert!(joins(&other, a), "{other:?} {a:?}");
        }
    }
}

/// A post that is dropped at a full queue joins nothing for it, and nothing
/// joins across a rights change.
#[test]
fn a_maybe_post_and_a_rights_change_join_nothing() {
    let group = Group::of_scalars(4);
    let mut queue = UpdateQueue::new(None);
    queue.post(2, group.post(&[0], 0), false);
    queue.post(2, group.post(&[1], 1), false);
    assert_eq!(queue.post(2, group.post(&[2], 2), true), Posted::Dropped);
    assert_eq!(queue.len(), 2);
    assert_eq!(
        queue.post(2, group.post(&[2], 3), false),
        Posted::Squashed,
        "two updates go out as one"
    );
    assert_eq!(queue.len(), 2);

    let mut queue = UpdateQueue::new(None);
    queue.post(3, group.post(&[0], 0), false);
    queue.post(3, MonitorUpdate::rights_change(), false);
    queue.post(3, group.post(&[1], 1), false);
    queue.post(3, group.post(&[2], 2), false);
    assert_eq!(group.says(&queue.pop_front().unwrap()), [(0, 0)].into());
    assert!(queue.pop_front().unwrap().rights_changed);
    let last = queue.pop_front().unwrap();
    assert_eq!(group.says(&last), [(1, 1), (2, 2)].into());
}

/// An update may go once its own reply has: one that waits for the next reply
/// does not hold it.
#[test]
fn updates_behind_two_replies_that_wait_do_not_join() {
    let group = Group::of_scalars(3);
    let budget = Arc::new(QueueBudget::new(0));
    let mut queue = UpdateQueue::new(Some(Arc::clone(&budget)));
    budget.replies.set(1, Some(1));
    queue.post(4, group.post(&[0], 1), false);
    budget.replies.set(2, Some(1));
    queue.post(4, group.post(&[1], 2), false);
    queue.post(4, group.post(&[2], 3), false);
    budget.replies.set(2, Some(2));
    let front = queue.pop_due().expect("its reply has gone");
    assert_eq!(group.says(&front), [(0, 1)].into());
    assert!(queue.pop_due().is_none());
    budget.replies.set(2, None);
    let next = queue.pop_due().unwrap();
    assert_eq!(group.says(&next), [(1, 2), (2, 3)].into());
}

/// A post that waits for a reply does not hold back what may go: joined with
/// what waits, the front would wait too.
#[test]
fn a_pair_does_not_join_for_a_post_behind_an_update_that_waits() {
    let group = Group::of_scalars(3);
    let budget = Arc::new(QueueBudget::default());
    let mut queue = UpdateQueue::new(Some(Arc::clone(&budget)));
    budget.replies.set(1, Some(1));
    queue.post(1, group.post(&[0], 0), false);
    queue.post(1, group.post(&[1], 1), false);
    budget.replies.set(2, Some(2));
    queue.post(1, group.post(&[2], 2), false);
    queue.post(1, group.post(&[2], 3), false);
    let front = queue.pop_due().expect("its reply has gone");
    assert_eq!(group.says(&front), [(0, 0), (1, 1)].into());
    assert!(queue.pop_due().is_none());
    budget.replies.set(2, None);
    let next = queue.pop_due().unwrap();
    assert_eq!(group.says(&next), [(2, 3)].into());
}

/// A client that reads other PVs meanwhile on the same connection.
#[test]
fn updates_behind_replies_that_have_gone_join() {
    let group = Group::of_scalars(2);
    let budget = Arc::new(QueueBudget::default());
    let mut queue = UpdateQueue::new(Some(Arc::clone(&budget)));
    for (n, m) in [0, 1, 1].into_iter().enumerate() {
        budget.replies.set(1 + n as u64, None);
        queue.post(2, group.post(&[m], n as i32), false);
    }
    let front = queue.pop_due().unwrap();
    assert_eq!(group.says(&front), [(0, 0), (1, 1)].into());
}
