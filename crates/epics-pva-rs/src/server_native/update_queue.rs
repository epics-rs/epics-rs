//! A monitor's queue of updates, bounded by their number and, once a
//! connection serves it, by the bytes they hold.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

use super::shared_pv::SquashTail;
use crate::pvdata::{PvField, PvStructure, ScalarValue, TypedScalarArray, UnionItem, VariantValue};

/// The most bytes the monitors of one connection hold queued, whatever
/// `queueSize` its client asked for. It counts what waits behind the update
/// each monitor sends next; that one is never refused, so an update larger
/// than the bound is still delivered. At the bound a queue does what it does
/// at `queueSize`: updates go out as one. Only what no queue may fold goes
/// past it: a rights change with the value behind it, the end of the stream,
/// the one update behind another that waits for a reply, and what a fold adds
/// to an update.
pub(crate) const MONITOR_QUEUE_BYTES: usize = if cfg!(epics_embedded_target) {
    4 << 20
} else {
    256 << 20
};

/// The most updates a monitor holds behind a reply that waits, unless its
/// `queueSize` lets it hold more. They cannot be sent before the reply is, so
/// they are no backlog of the client's.
const HELD_UPDATES: usize = 64;

/// The bytes a connection's monitor queues may hold for one of them to make
/// room past its `queueSize` for what stands behind a waiting reply. The next
/// reply may wait for all of them.
const HELD_BYTES: usize = 256 << 10;

/// The bytes one connection's monitor queues hold ([`MONITOR_QUEUE_BYTES`]).
pub(crate) struct QueueBudget {
    used: AtomicUsize,
    limit: usize,
    pub(crate) replies: ReplyMarks,
}

/// Where a connection's numbered replies stand, for the updates beside them:
/// an update's place is behind the reply that was the latest at its post.
///
/// What the server tells itself about a frame, it tells before the client can
/// have the frame: a client that has a reply may post at once, and the reply must
/// not count as waiting then.
pub(crate) struct ReplyMarks {
    latest: AtomicU64,
    first_waiting: AtomicU64,
}

impl Default for ReplyMarks {
    fn default() -> Self {
        Self {
            latest: AtomicU64::new(0),
            first_waiting: AtomicU64::new(u64::MAX),
        }
    }
}

impl ReplyMarks {
    pub(crate) fn latest(&self) -> u64 {
        self.latest.load(Ordering::Acquire)
    }

    /// Whether every reply an update posted behind `reply` has to follow is with
    /// the writer.
    pub(crate) fn is_due(&self, reply: u64) -> bool {
        reply < self.first_waiting.load(Ordering::Acquire)
    }

    /// The first waiting reply is stored ahead of the latest one, so an update
    /// posted behind a reply is never due before it. Whether the first that
    /// waited before has gone. For one caller at a time.
    pub(crate) fn set(&self, latest: u64, first_waiting: Option<u64>) -> bool {
        let first = first_waiting.unwrap_or(u64::MAX);
        let before = self.first_waiting.load(Ordering::Relaxed);
        self.first_waiting.store(first, Ordering::Release);
        self.latest.store(latest, Ordering::Release);
        before < first
    }
}

impl Default for QueueBudget {
    fn default() -> Self {
        Self::new(MONITOR_QUEUE_BYTES)
    }
}

impl QueueBudget {
    pub(crate) fn new(limit: usize) -> Self {
        Self {
            used: AtomicUsize::new(0),
            limit,
            replies: ReplyMarks::default(),
        }
    }

    /// Take `bytes` unless more than `most` were in use then.
    fn try_take(&self, bytes: usize, most: usize) -> bool {
        self.used
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |used| {
                used.checked_add(bytes).filter(|&now| now <= most)
            })
            .is_ok()
    }

    fn take(&self, bytes: usize) {
        self.used.fetch_add(bytes, Ordering::Relaxed);
    }

    fn give_back(&self, bytes: usize) {
        self.used.fetch_sub(bytes, Ordering::Relaxed);
    }

    #[cfg(test)]
    pub(crate) fn used(&self) -> usize {
        self.used.load(Ordering::Relaxed)
    }
}

/// What [`UpdateQueue::post`] did with a value.
#[derive(Debug, PartialEq)]
pub(crate) enum Posted {
    /// Appended; the queue now holds this many.
    Queued(usize),
    /// It found no slot: two updates before it were joined, or it was folded
    /// into the tail.
    Squashed,
    /// Dropped: full, and the post was a `maybe`.
    Dropped,
}

impl Posted {
    /// Count this post in the op's report (pvxs `maxQueue`/`nSquash`).
    pub(crate) fn count_into(&self, stat: &super::peers::MonitorStat) {
        match *self {
            Self::Queued(len) => stat.queued(len),
            Self::Squashed => stat.squashed(),
            Self::Dropped => {}
        }
    }
}

struct Slot<T> {
    update: T,
    /// What this update holds of the budget: 0 at the front, which its
    /// monitor sends next, and in a queue without a budget.
    charge: usize,
    /// The reply this update stands behind ([`ReplyMarks`]).
    behind: u64,
}

/// The queue of every monitor: a source's ring, and the server's own for a
/// stream that has none. It alone moves its [`QueueBudget`]: a slot takes its
/// bytes as it is queued and gives them back as it leaves or becomes the
/// front.
pub(crate) struct UpdateQueue<T> {
    slots: VecDeque<Slot<T>>,
    /// No update before this place can go out with the next one. A post into a
    /// full queue does not search all of it, which a client may ask for in any
    /// length.
    apart: usize,
    /// All of an update counts to the reader, marked or not
    /// ([`super::shared_pv::MonitorRing::whole`]).
    whole: bool,
    budget: Option<Arc<QueueBudget>>,
}

impl<T: SquashTail> Slot<T> {
    /// Whether nothing before this update may go out with what comes after it.
    fn ends_run(&self) -> bool {
        self.update.is_rights_change() || self.update.is_terminal()
    }
}

impl<T> UpdateQueue<T> {
    /// An empty queue. It allocates as it fills: a client names any `u32` as
    /// its `queueSize`.
    pub(crate) fn new(budget: Option<Arc<QueueBudget>>) -> Self {
        Self {
            slots: VecDeque::new(),
            apart: 0,
            whole: false,
            budget,
        }
    }

    /// Count what this queue, now empty, will hold against `budget`.
    pub(crate) fn charge_to(&mut self, budget: Arc<QueueBudget>) {
        debug_assert!(self.is_empty());
        self.budget = Some(budget);
    }

    pub(crate) fn keep_whole(&mut self) {
        self.whole = true;
    }

    pub(crate) fn len(&self) -> usize {
        self.slots.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    pub(crate) fn pop_front(&mut self) -> Option<T> {
        let slot = self.slots.pop_front()?;
        self.apart = self.apart.saturating_sub(1);
        self.free_front();
        Some(slot.update)
    }

    /// [`Self::pop_front`], unless a reply it was posted behind still waits.
    pub(crate) fn pop_due(&mut self) -> Option<T> {
        let behind = self.slots.front()?.behind;
        match &self.budget {
            Some(budget) if !budget.replies.is_due(behind) => None,
            _ => self.pop_front(),
        }
    }

    /// Whether a post finds no slot at `limit`: that many updates may go out,
    /// or it stands behind a reply with as many as may wait there.
    fn is_full(&self, limit: usize) -> bool {
        if self.slots.len() < limit {
            return false;
        }
        let Some(budget) = &self.budget else {
            return true;
        };
        let due = self
            .slots
            .partition_point(|s| budget.replies.is_due(s.behind));
        due >= limit || self.slots.len() - due >= HELD_UPDATES.max(limit)
    }

    /// Whether a reply that the front was posted behind still waits.
    fn front_waits(&self) -> bool {
        self.front_behind()
            .is_some_and(|behind| !self.is_due(behind))
    }

    /// Whether what stands behind reply `behind` may go.
    pub(crate) fn is_due(&self, behind: u64) -> bool {
        let budget = self.budget.as_ref();
        budget.is_none_or(|budget| budget.replies.is_due(behind))
    }

    /// The reply that what is posted now stands behind.
    pub(crate) fn last_reply(&self) -> u64 {
        self.budget.as_ref().map_or(0, |b| b.replies.latest())
    }

    /// The reply the front stands behind.
    pub(crate) fn front_behind(&self) -> Option<u64> {
        self.slots.front().map(|slot| slot.behind)
    }

    pub(crate) fn retain(&mut self, mut keep: impl FnMut(&T) -> bool)
    where
        T: SquashTail,
    {
        let mut freed = 0;
        self.slots.retain(|slot| {
            let kept = keep(&slot.update);
            if !kept {
                freed += slot.charge;
            }
            kept
        });
        self.apart = self
            .slots
            .iter()
            .rposition(Slot::ends_run)
            .map_or(0, |at| at + 1);
        self.give_back(freed);
        self.free_front();
    }

    /// Empty the queue, each update with the reply it stands behind.
    pub(crate) fn take(&mut self) -> impl Iterator<Item = (T, u64)> + use<T> {
        let slots = std::mem::take(&mut self.slots);
        self.apart = 0;
        self.give_back(slots.iter().map(|slot| slot.charge).sum());
        slots.into_iter().map(|slot| (slot.update, slot.behind))
    }

    #[cfg(test)]
    pub(crate) fn capacity(&self) -> usize {
        self.slots.capacity()
    }

    fn free_front(&mut self) {
        if let Some(front) = self.slots.front_mut() {
            let charge = std::mem::take(&mut front.charge);
            self.give_back(charge);
        }
    }

    fn give_back(&self, bytes: usize) {
        if bytes > 0
            && let Some(budget) = &self.budget
        {
            budget.give_back(bytes);
        }
    }
}

impl<T: SquashTail> UpdateQueue<T> {
    /// pvxs `doPost`'s queue step (`servermon.cpp:273-287`). The queue is
    /// full at `limit` updates ([`Self::is_full`]), or at one if the budget has
    /// no room for this one. A terminal is always appended; anything else is
    /// appended while there is room and, once full, dropped for a `maybe` post
    /// or folded into the tail ([`SquashTail`], `queue.back().assign(val)`).
    ///
    /// Unlike pvxs, which so loses a value when one member of a group posts
    /// twice, a full queue whose tail may go first joins the two updates
    /// nearest the front that can go out as one ([`SquashTail::shares_leaf`]):
    /// in the order posted, no other choice brings more values in as many
    /// updates.
    ///
    /// A rights change is appended unless one is still queued: the server
    /// re-checks under the policy in force when it takes the first, so a
    /// second adds nothing. Nothing folds into a rights change, which would
    /// move a value across it; a value behind one is appended to a full
    /// queue, so a rights change holds at most itself and one value past it.
    pub(crate) fn post(&mut self, limit: usize, value: T, maybe: bool) -> Posted {
        self.post_behind(limit, value, maybe, self.last_reply())
    }

    /// [`Self::post`] of what was posted when `behind` was the last reply, no
    /// earlier than what is queued.
    pub(crate) fn post_behind(
        &mut self,
        limit: usize,
        value: T,
        maybe: bool,
        behind: u64,
    ) -> Posted {
        if value.is_rights_change() && self.slots.iter().any(|s| s.update.is_rights_change()) {
            return Posted::Dropped;
        }
        let ends_run = value.is_rights_change() || value.is_terminal();
        let never_folds = ends_run
            || self
                .slots
                .back()
                .is_some_and(|tail| tail.update.is_rights_change())
            // Folding into it would put it behind the next reply as well.
            || self.slots.len() == 1 && self.front_waits();
        if let Some(charge) = self.room_for(limit, &value, never_folds) {
            self.push(value, charge, behind);
            if ends_run {
                self.apart = self.slots.len();
            }
            return Posted::Queued(self.slots.len());
        }
        if maybe {
            return Posted::Dropped;
        }
        // The queue may stand over its limit: only a pair with the room for
        // this post is joined, or it would write over what the join put there.
        match self.oldest_pair() {
            Some(at) if let Some(charge) = self.bytes_for(&value, !self.is_due(behind)) => {
                let newer = self.slots.remove(at + 1).expect("a pair");
                self.fold(at, newer.update, newer.behind);
                self.give_back(newer.charge);
                self.push(value, charge, behind);
            }
            _ => self.fold(self.slots.len() - 1, value, behind),
        }
        Posted::Squashed
    }

    fn push(&mut self, update: T, charge: usize, behind: u64) {
        self.slots.push_back(Slot {
            update,
            charge,
            behind,
        });
    }

    /// The first of the two updates nearest the front that can go out as one.
    ///
    /// Only where the tail may go: a fold into it, which the join stands for,
    /// then takes one from what may go too, so [`Self::is_full`] says the same
    /// after either.
    fn oldest_pair(&mut self) -> Option<usize> {
        let tail = self.slots.back()?;
        if self.whole || tail.ends_run() || !self.is_due(tail.behind) {
            return None;
        }
        while let Some(newer) = self.slots.get(self.apart + 1) {
            if !self.slots[self.apart].update.shares_leaf(&newer.update) {
                return Some(self.apart);
            }
            self.apart += 1;
        }
        None
    }

    /// Squash `newer`, posted behind reply `behind`, into the update at `at`.
    fn fold(&mut self, at: usize, newer: T, behind: u64) {
        let slot = &mut self.slots[at];
        slot.update.squash(newer);
        slot.behind = behind;
        self.recharge(at);
    }

    /// Let `change` replace the value of the update posted last, unless all of
    /// it counts; it says whether it did.
    pub(crate) fn change_last(&mut self, change: impl FnOnce(&mut T) -> bool) {
        if !self.whole
            && let Some(last) = self.slots.back_mut()
            && change(&mut last.update)
        {
            self.recharge(self.slots.len() - 1);
        }
    }

    /// The update at `at` holds other bytes than it was charged for.
    fn recharge(&mut self, at: usize) {
        if at > 0
            && let Some(budget) = &self.budget
        {
            let slot = &mut self.slots[at];
            let now = slot.update.queued_bytes();
            budget.take(now);
            budget.give_back(std::mem::replace(&mut slot.charge, now));
        }
    }

    /// The charge taken for `value` if it gets a slot, `None` if the queue is
    /// full.
    fn room_for(&self, limit: usize, value: &T, never_folds: bool) -> Option<usize> {
        if self.slots.is_empty() {
            return Some(0);
        }
        if !never_folds && self.is_full(limit) {
            return None;
        }
        if never_folds {
            let Some(budget) = &self.budget else {
                return Some(0);
            };
            let bytes = value.queued_bytes();
            budget.take(bytes);
            return Some(bytes);
        }
        // Not full at `limit`: it is held behind a reply.
        self.bytes_for(value, self.slots.len() >= limit)
    }

    /// The charge taken for `value` behind the front, `None` if the budget has
    /// no room for it, or for what is `held` behind a waiting reply.
    fn bytes_for(&self, value: &T, held: bool) -> Option<usize> {
        let Some(budget) = &self.budget else {
            return Some(0);
        };
        let bytes = value.queued_bytes();
        let most = if held { HELD_BYTES } else { budget.limit };
        budget.try_take(bytes, most).then_some(bytes)
    }
}

impl<T> Drop for UpdateQueue<T> {
    fn drop(&mut self) {
        self.give_back(self.slots.iter().map(|slot| slot.charge).sum());
    }
}

/// The bytes `value` holds: its own and what it owns on the heap. An array
/// other values share counts in full in each.
pub(crate) fn held_bytes(value: &PvField) -> usize {
    size_of::<PvField>() + heap_bytes(value)
}

fn heap_bytes(value: &PvField) -> usize {
    match value {
        PvField::Null => 0,
        PvField::Scalar(scalar) => scalar_heap(scalar),
        // Every element is of one type, so only strings have a heap to walk.
        PvField::ScalarArray(items) => {
            let strings = match items.first() {
                Some(ScalarValue::String(_)) => items.iter().map(scalar_heap).sum(),
                _ => 0,
            };
            size_of_val(items.as_slice()) + strings
        }
        PvField::ScalarArrayTyped(array) => typed_array_bytes(array),
        PvField::Structure(s) => structure_heap(s),
        PvField::StructureArray(items) => array_bytes(items, structure_heap),
        PvField::Union {
            variant_name,
            value,
            ..
        } => variant_name.len() + held_bytes(value),
        PvField::UnionArray(items) => array_bytes(items, |item: &UnionItem| {
            item.variant_name.len() + heap_bytes(&item.value)
        }),
        PvField::Variant(v) => size_of::<VariantValue>() + heap_bytes(&v.value),
        PvField::VariantArray(items) => {
            array_bytes(items, |item: &VariantValue| heap_bytes(&item.value))
        }
    }
}

fn array_bytes<E>(items: &[Option<E>], heap: impl Fn(&E) -> usize) -> usize {
    size_of_val(items) + items.iter().flatten().map(heap).sum::<usize>()
}

fn structure_heap(s: &PvStructure) -> usize {
    let members: usize = s
        .fields
        .iter()
        .map(|(name, value)| name.len() + heap_bytes(value))
        .sum();
    s.struct_id.len() + size_of_val(s.fields.as_slice()) + members
}

fn scalar_heap(scalar: &ScalarValue) -> usize {
    match scalar {
        ScalarValue::String(s) => s.as_bytes().len(),
        _ => 0,
    }
}

fn typed_array_bytes(array: &TypedScalarArray) -> usize {
    match array {
        TypedScalarArray::String(items) => {
            size_of_val(items.as_slice())
                + items
                    .as_slice()
                    .iter()
                    .map(|s| s.as_bytes().len())
                    .sum::<usize>()
        }
        _ => array.len() * array.scalar_type().element_size(),
    }
}

#[cfg(test)]
mod fold_tests;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server_native::source::MonitorUpdate;

    #[derive(Debug, PartialEq, Clone, Copy)]
    enum Kind {
        Value,
        Rights,
        End,
    }

    struct Update {
        n: u32,
        bytes: usize,
        kind: Kind,
    }

    impl SquashTail for Update {
        fn squash(&mut self, newer: Self) {
            *self = newer;
        }
        fn is_terminal(&self) -> bool {
            self.kind == Kind::End
        }
        fn is_rights_change(&self) -> bool {
            self.kind == Kind::Rights
        }
        fn queued_bytes(&self) -> usize {
            self.bytes
        }
    }

    fn value(n: u32, bytes: usize) -> Update {
        Update {
            n,
            bytes,
            kind: Kind::Value,
        }
    }

    fn queue(budget: &Arc<QueueBudget>) -> UpdateQueue<Update> {
        UpdateQueue::new(Some(Arc::clone(budget)))
    }

    fn drain(queue: &mut UpdateQueue<Update>) -> Vec<u32> {
        std::iter::from_fn(|| queue.pop_front())
            .map(|u| u.n)
            .collect()
    }

    #[test]
    fn a_queue_is_full_once_its_budget_has_no_room_for_the_update() {
        let budget = Arc::new(QueueBudget::new(100));
        let mut q = queue(&budget);
        assert_eq!(q.post(1000, value(0, 5000), false), Posted::Queued(1));
        assert_eq!(q.post(1000, value(1, 60), false), Posted::Queued(2));
        assert_eq!(q.post(1000, value(2, 40), false), Posted::Queued(3));
        assert_eq!(budget.used(), 100);
        assert_eq!(q.post(1000, value(3, 1), true), Posted::Dropped);
        assert_eq!(q.post(1000, value(4, 1), false), Posted::Squashed);
        assert_eq!(budget.used(), 61);
        assert_eq!(q.post(1000, value(5, 39), false), Posted::Queued(4));
        assert_eq!(q.post(1000, value(6, 500), false), Posted::Squashed);
        assert_eq!(drain(&mut q), [0, 1, 4, 6]);
        assert_eq!(budget.used(), 0);
    }

    /// Entries at the bound, by their number and by their bytes, and that the
    /// last value is kept.
    #[test]
    fn held_behind_a_waiting_reply_is_bounded_and_keeps_the_last() {
        for (bytes, most) in [(1 << 10, 64), (8 << 10, 30), (1 << 20, 1)] {
            let budget = Arc::new(QueueBudget::new(256 << 20));
            let mut q = queue(&budget);
            for n in 0..3 {
                q.post(4, value(n, bytes), false);
            }
            budget.replies.set(1, Some(1));
            for n in 3..500 {
                q.post(4, value(n, bytes), false);
            }
            assert_eq!(q.len(), 3 + most);
            let mut sent = Vec::new();
            while let Some(u) = q.pop_due() {
                sent.push(u.n);
            }
            assert_eq!(sent, [0, 1, 2]);
            budget.replies.set(1, None);
            // The reply is out, and the client still reads nothing.
            for n in 500..600 {
                q.post(4, value(n, bytes), false);
            }
            assert_eq!(q.len(), most.max(4));
            assert_eq!(drain(&mut q).last(), Some(&599));
            assert_eq!(budget.used(), 0);
        }
    }

    /// 500 monitors hold no more between them than the room, whatever each asks
    /// for in `queueSize` is on top, and each still sends its last value.
    #[test]
    fn many_monitors_behind_a_waiting_reply_share_one_bound() {
        const EACH: usize = 256;
        let budget = Arc::new(QueueBudget::new(256 << 20));
        let mut queues: Vec<_> = (0..500).map(|_| queue(&budget)).collect();
        budget.replies.set(1, Some(1));
        for (limit, most) in [(1, HELD_BYTES), (9, 500 * 8 * EACH)] {
            for n in 0..200 {
                for q in &mut queues {
                    q.post(limit, value(n, EACH), false);
                }
            }
            assert_eq!(budget.used(), most, "queueSize {limit}");
        }
        budget.replies.set(1, None);
        for q in &mut queues {
            assert_eq!(drain(q).last(), Some(&199));
        }
        assert_eq!(budget.used(), 0);
    }

    /// Another monitor has the room: a waiting reply then leaves a queue what it
    /// has when no reply waits and its client reads nothing.
    #[test]
    fn past_the_room_a_monitor_holds_what_its_queue_size_does() {
        for bytes in [8 << 10, 1 << 20] {
            for limit in [2, 4, 9] {
                let left = |reply| {
                    let budget = Arc::new(QueueBudget::default());
                    let (mut other, mut q) = (queue(&budget), queue(&budget));
                    budget.replies.set(1, reply);
                    for n in 0..100 {
                        other.post(limit, value(n, HELD_BYTES / 2), false);
                    }
                    for n in 0..100 {
                        q.post(limit, value(n, bytes), false);
                    }
                    budget.replies.set(1, None);
                    drain(&mut q)
                };
                let (held, alone) = (left(Some(1)), left(None));
                assert_eq!(alone.len(), limit);
                assert_eq!(held, alone, "{bytes} bytes, queueSize {limit}");
            }
        }
    }

    /// The monitor may not send, so every reply passes it.
    #[test]
    fn held_behind_one_reply_after_another_is_bounded() {
        let budget = Arc::new(QueueBudget::default());
        let mut q = queue(&budget);
        for reply in 1..9 {
            budget.replies.set(reply, Some(reply));
            for n in 0..100 {
                q.post(4, value(n, 1 << 10), false);
            }
            budget.replies.set(reply, None);
        }
        assert_eq!(q.len(), HELD_UPDATES);
    }

    /// `queueSize=1`, a reply waits at every post, and the budget has no room.
    #[test]
    fn an_update_goes_out_though_replies_keep_waiting() {
        let budget = Arc::new(QueueBudget::new(1 << 20));
        let mut q = queue(&budget);
        budget.replies.set(1, Some(1));
        q.post(1, value(1, 8 << 20), false);
        for n in 2..9 {
            budget.replies.set(n, Some(n - 1));
            q.post(1, value(n as u32, 8 << 20), false);
            assert!(q.pop_due().is_none());
            budget.replies.set(n, Some(n));
            assert_eq!(q.pop_due().map(|u| u.n), Some(n as u32 - 1));
        }
    }

    #[test]
    fn an_update_larger_than_the_budget_is_delivered_alone() {
        let budget = Arc::new(QueueBudget::new(100));
        let mut q = queue(&budget);
        for n in 0..3 {
            q.post(4, value(n, 101), false);
        }
        assert_eq!(drain(&mut q), [2]);
        q.post(4, value(3, 101), true);
        assert_eq!(drain(&mut q), [3]);
    }

    #[test]
    fn monitors_of_one_connection_fill_one_budget() {
        let budget = Arc::new(QueueBudget::new(100));
        let (mut a, mut b) = (queue(&budget), queue(&budget));
        for n in 0..2 {
            a.post(9, value(n, 100), false);
        }
        assert_eq!(b.post(9, value(0, 100), false), Posted::Queued(1));
        assert_eq!(b.post(9, value(1, 100), false), Posted::Squashed);
        a.pop_front();
        assert_eq!(b.post(9, value(2, 100), false), Posted::Queued(2));
        assert_eq!(drain(&mut a), [1]);
        assert_eq!(drain(&mut b), [1, 2]);
    }

    #[test]
    fn every_way_out_of_a_queue_gives_its_bytes_back() {
        let budget = Arc::new(QueueBudget::new(1000));
        let full = || {
            let mut q = queue(&budget);
            for n in 0..5 {
                q.post(9, value(n, 10), false);
            }
            assert_eq!(budget.used(), 40);
            q
        };
        drop(full());
        assert_eq!(budget.used(), 0);
        let mut q = full();
        assert_eq!(
            q.take().map(|(u, _)| u.n).collect::<Vec<_>>(),
            [0, 1, 2, 3, 4]
        );
        assert_eq!(budget.used(), 0);
        let mut q = full();
        q.retain(|u| u.n % 3 != 0);
        assert_eq!(budget.used(), 20, "1 is the front now, 2 and 4 wait");
        assert_eq!(drain(&mut q), [1, 2, 4]);
        assert_eq!(budget.used(), 0);
    }

    #[test]
    fn what_no_queue_folds_is_queued_past_the_budget() {
        let budget = Arc::new(QueueBudget::new(100));
        let mut q = queue(&budget);
        q.post(9, value(0, 100), false);
        q.post(9, value(1, 100), false);
        let kind = |n, kind| Update { n, bytes: 10, kind };
        assert_eq!(q.post(9, kind(2, Kind::Rights), false), Posted::Queued(3));
        assert_eq!(q.post(9, kind(3, Kind::Rights), false), Posted::Dropped);
        assert_eq!(q.post(9, value(4, 50), false), Posted::Queued(4));
        assert_eq!(q.post(9, value(5, 50), false), Posted::Squashed);
        assert_eq!(q.post(9, kind(6, Kind::End), false), Posted::Queued(5));
        assert_eq!(drain(&mut q), [0, 1, 2, 5, 6]);
        assert_eq!(budget.used(), 0);
    }

    /// `queueSize=100000` of scalars with all their metadata.
    #[test]
    fn a_long_queue_of_scalars_does_not_reach_the_bound() {
        let budget = Arc::<QueueBudget>::default();
        let mut q = UpdateQueue::new(Some(Arc::clone(&budget)));
        let nt = crate::nt::NTScalar::new(crate::pvdata::ScalarType::Double)
            .with_display()
            .with_control()
            .with_value_alarm()
            .create();
        for n in 1..=100_000 {
            let update = MonitorUpdate::from(nt.clone());
            assert_eq!(q.post(100_000, update, false), Posted::Queued(n));
        }
    }

    #[test]
    fn an_update_counts_its_strings_and_arrays_wherever_they_sit() {
        const BIG: usize = 1 << 20;
        let text = || ScalarValue::String("x".repeat(BIG).into());
        let holding = |value| {
            let mut s = PvStructure::new("");
            s.fields.push(("a".into(), PvField::Null));
            s.fields.push(("b".into(), value));
            s
        };
        let any = |value| VariantValue { desc: None, value };
        let union = |value| UnionItem {
            selector: 0,
            variant_name: "v".into(),
            value,
        };
        let values = [
            PvField::Scalar(text()),
            PvField::ScalarArray(vec![ScalarValue::String("".into()), text()]),
            PvField::ScalarArray(vec![
                ScalarValue::Double(0.0);
                BIG / size_of::<ScalarValue>()
            ]),
            PvField::ScalarArrayTyped(TypedScalarArray::Double(vec![0.0; BIG / 8].into())),
            PvField::ScalarArrayTyped(TypedScalarArray::UByte(vec![0; BIG].into())),
            PvField::ScalarArrayTyped(TypedScalarArray::String(
                vec!["x".repeat(BIG).into()].into(),
            )),
            PvField::Structure(holding(PvField::Scalar(text()))),
            PvField::StructureArray(vec![None, Some(holding(PvField::Scalar(text())))]),
            PvField::Union {
                selector: 0,
                variant_name: "v".into(),
                value: Box::new(PvField::Scalar(text())),
            },
            PvField::UnionArray(vec![None, Some(union(PvField::Scalar(text())))]),
            PvField::Variant(Box::new(any(PvField::Scalar(text())))),
            PvField::VariantArray(vec![None, Some(any(PvField::Scalar(text())))]),
        ];
        for value in values {
            let update = MonitorUpdate::from(value);
            let bytes = update.queued_bytes();
            assert!(
                (BIG..BIG + 4096).contains(&bytes),
                "{bytes} bytes for {:?}",
                std::mem::discriminant(&*update.value)
            );
        }
    }
}
