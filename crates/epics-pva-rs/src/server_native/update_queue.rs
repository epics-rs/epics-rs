//! A monitor's queue of updates, bounded by their number and, once a
//! connection serves it, by the bytes they hold.

use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use super::shared_pv::SquashTail;
use crate::pvdata::{PvField, PvStructure, ScalarValue, TypedScalarArray, UnionItem, VariantValue};

/// The most bytes the monitors of one connection hold queued, whatever
/// `queueSize` its client asked for. It counts what waits behind the update
/// each monitor sends next; that one is never refused, so an update larger
/// than the bound is still delivered. At the bound a queue does what it does
/// at `queueSize`: a post folds into its tail. Only what no queue may fold
/// goes past it: a rights change with the value behind it, the end of the
/// stream, and what a fold adds to a tail.
pub(crate) const MONITOR_QUEUE_BYTES: usize = if cfg!(epics_embedded_target) {
    4 << 20
} else {
    256 << 20
};

/// The bytes one connection's monitor queues hold ([`MONITOR_QUEUE_BYTES`]).
pub(crate) struct QueueBudget {
    used: AtomicUsize,
    limit: usize,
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
        }
    }

    fn try_take(&self, bytes: usize) -> bool {
        self.used
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |used| {
                used.checked_add(bytes).filter(|&now| now <= self.limit)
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
    /// Folded into the tail.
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
}

/// The queue of every monitor: a source's ring, and the server's own for a
/// stream that has none. It alone moves its [`QueueBudget`]: a slot takes its
/// bytes as it is queued and gives them back as it leaves or becomes the
/// front.
pub(crate) struct UpdateQueue<T> {
    slots: VecDeque<Slot<T>>,
    budget: Option<Arc<QueueBudget>>,
}

impl<T> UpdateQueue<T> {
    /// An empty queue. It allocates as it fills: a client names any `u32` as
    /// its `queueSize`.
    pub(crate) fn new(budget: Option<Arc<QueueBudget>>) -> Self {
        Self {
            slots: VecDeque::new(),
            budget,
        }
    }

    pub(crate) fn len(&self) -> usize {
        self.slots.len()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    pub(crate) fn pop_front(&mut self) -> Option<T> {
        let slot = self.slots.pop_front()?;
        self.free_front();
        Some(slot.update)
    }

    pub(crate) fn retain(&mut self, mut keep: impl FnMut(&T) -> bool) {
        let mut freed = 0;
        self.slots.retain(|slot| {
            let kept = keep(&slot.update);
            if !kept {
                freed += slot.charge;
            }
            kept
        });
        self.give_back(freed);
        self.free_front();
    }

    /// Empty the queue.
    pub(crate) fn take(&mut self) -> impl Iterator<Item = T> + use<T> {
        let slots = std::mem::take(&mut self.slots);
        self.give_back(slots.iter().map(|slot| slot.charge).sum());
        slots.into_iter().map(|slot| slot.update)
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
    /// full at `limit` updates, or at one if the budget has no room for this
    /// one. A terminal is always appended; anything else is appended while
    /// there is room and, once full, folded into the tail ([`SquashTail`],
    /// `queue.back().assign(val)`) or, for a `maybe` post, dropped.
    ///
    /// A rights change is appended unless one is still queued: the server
    /// re-checks under the policy in force when it takes the first, so a
    /// second adds nothing. Nothing folds into a rights change, which would
    /// move a value across it; a value behind one is appended to a full
    /// queue, so a rights change holds at most itself and one value past it.
    pub(crate) fn post(&mut self, limit: usize, value: T, maybe: bool) -> Posted {
        if value.is_rights_change() && self.slots.iter().any(|s| s.update.is_rights_change()) {
            return Posted::Dropped;
        }
        let never_folds = value.is_rights_change()
            || value.is_terminal()
            || self
                .slots
                .back()
                .is_some_and(|tail| tail.update.is_rights_change());
        if let Some(charge) = self.room_for(limit, &value, never_folds) {
            self.slots.push_back(Slot {
                update: value,
                charge,
            });
            return Posted::Queued(self.slots.len());
        }
        if maybe {
            return Posted::Dropped;
        }
        let behind_front = self.slots.len() > 1;
        let tail = self
            .slots
            .back_mut()
            .expect("only a queue that holds an update is full");
        tail.update.squash(value);
        if behind_front && let Some(budget) = &self.budget {
            let folded = tail.update.queued_bytes();
            budget.take(folded);
            budget.give_back(std::mem::replace(&mut tail.charge, folded));
        }
        Posted::Squashed
    }

    /// The charge taken for `value` if it gets a slot, `None` if the queue is
    /// full.
    fn room_for(&self, limit: usize, value: &T, never_folds: bool) -> Option<usize> {
        if self.slots.is_empty() {
            return Some(0);
        }
        if !never_folds && self.slots.len() >= limit {
            return None;
        }
        let Some(budget) = &self.budget else {
            return Some(0);
        };
        let bytes = value.queued_bytes();
        if never_folds {
            budget.take(bytes);
            return Some(bytes);
        }
        budget.try_take(bytes).then_some(bytes)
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
        assert_eq!(q.take().map(|u| u.n).collect::<Vec<_>>(), [0, 1, 2, 3, 4]);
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
