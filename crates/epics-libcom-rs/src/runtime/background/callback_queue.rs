//! The callback bands' queue: a lock-free submission path plus the
//! park/unpark registry the bands wake their workers through.
//!
//! # Why there is no lock here
//!
//! A callback band is crossed by every priority in the IOC: `scanIoRequest`
//! from a device-support thread, the delayed timer, monitor tails, and the
//! band's own workers at `epicsThreadPriorityScanHigh + 1`. A mutex on the
//! submission path makes the band a priority-inversion site — a low-priority
//! requester holding the lock blocks a high-priority one for as long as the
//! holder is off CPU, which on a non-RT kernel is unbounded and on an RT
//! kernel is bounded only once the lock carries `PTHREAD_PRIO_INHERIT`. C
//! closes this with inheritance (`epicsSpin` is a PI `pthread_mutex` on Linux
//! whenever POSIX thread priority scheduling is available, `osdSpin.c:126`),
//! which bounds the inversion by boosting whoever holds the lock.
//!
//! This queue removes the holder from that path instead. A requester takes a
//! slot and links it into a LIFO inbox — two CAS, owning nothing in between —
//! so a requester descheduled anywhere in it delays nobody and there is no
//! priority to inherit.
//!
//! # Inbox and ready, not one FIFO
//!
//! Two stacks, following the shape epics-base PR #996 arrived at by
//! measurement:
//!
//! - `inbox` — where requesters push, newest first.
//! - `ready` — where workers pop, one CAS per entry.
//!
//! A request costs the slot CAS, the publish CAS, and a `fetch_add` on the
//! band's `used` statistic — the profile #996 measured, with the difference
//! that the slot CAS is also the capacity check. The bound lives in the slot
//! supply (see [`Pool`]), so no requester CASes a counter to find out whether
//! there was room, and no counter can disagree with the queue about it.
//!
//! A worker pops `ready`. Finding it empty, it takes the *whole* inbox in one
//! CAS, reverses that chain into submission order, keeps the oldest entry for
//! itself and publishes the rest as `ready` with one more CAS.
//!
//! # Order
//!
//! A band with one worker — `callbackThreadsDefault` (`callback.c:66`) — is
//! strictly FIFO: it is the only thread that refills `ready`, so every batch
//! it publishes lands on an empty root, and a batch is in submission order.
//!
//! Above one worker, two workers can each be holding a batch, and the second
//! to publish prepends onto the first's remainder: its entries run ahead of
//! entries submitted before them. Only cross-batch order is affected, and only
//! at a worker count where dequeue order decides nothing anyway, since the
//! workers then run their callbacks concurrently.
//!
//! An earlier version closed that window by having a worker claim the `ready`
//! root before touching the inbox, which made the band strictly FIFO at any
//! worker count. It was withdrawn: a claimed root is a window in which one
//! thread's preemption stops every other thread that needs the role, for the
//! full length of the preemption. Measured in C against a 300 µs hog, a
//! requester's p99 goes 67 µs to 271 µs and its over-100 µs count 42 to 1637;
//! against a 5 ms hog, 117 requests in a run stall the whole 4 ms cap, where
//! the version without the role stalls none. It also cost 13% of the
//! throughput at one worker — the configuration the claim was buying nothing
//! in, since one worker can never contend for the role.
//!
//! Two properties this buys over a single Michael–Scott FIFO, which was
//! implemented first and withdrawn:
//!
//! - **One CAS to publish, not two.** MS needs a `next` link CAS plus a
//!   `tail` swing on top of taking the node, and the requester path is the
//!   band's only hot path, so every request pays for both.
//! - **The requester's line is not the worker's line.** MS keeps `head` and
//!   `tail` on the same node whenever the queue is short — the IOC's normal
//!   state — so a requester and a worker contend on one cache line however
//!   carefully the two roots are separated. Here they contend only while a
//!   batch is being handed over.
//!
//! It also needs strictly less machinery: a stack pop owns the node it
//! unlinked, so the payload can live in the node. MS has to read the payload
//! of the node it is *about to* unlink, before the CAS that gives it
//! ownership, which forces the payload into a second arena with a lifetime of
//! its own.
//!
//! What a queue shape does not answer is when to wake a sleeping worker; that
//! is [`Parking`], and it is the same either way.
//!
//! # Index arena, not raw pointers
//!
//! Nodes live in a chunked arena and are addressed by `u32` index. An index
//! read out of a recycled node is a *stale index*, never a dangling pointer:
//! the chunk it names is still mapped (chunks are freed only when the band is
//! dropped), so resolving it is defined, and the CAS that would have acted on
//! it fails because every location carries a tag bumped on every store. That
//! is the construction PR #996 uses for its free list and ready stack
//! (`CB_NEXT_HEAD`, `callback.c:143-153`), applied to the inbox as well.
//!
//! # What is lock-free and what is not
//!
//! Both sides are lock-free: there is no state a thread can be preempted in
//! that blocks another thread. A worker refilling `ready` holds nothing — it
//! owns the batch it took out of the inbox, and a worker preempted mid-refill
//! leaves the other workers free to take the inbox themselves and to pop
//! whatever is already in `ready`. That is the property the withdrawn
//! root-claiming version gave up, and the reason it was withdrawn.
//!
//! An entry becomes some worker's property only when that worker pops it, so a
//! callback that blocks strands nothing: everything behind it is still in
//! `ready`, reachable by every other worker of the band
//! (`a_blocked_callback_does_not_strand_its_neighbours`). Nor does it strand a
//! slot: the nodes its worker has run go to the first requester that finds the
//! ring supply empty ([`BandQueue::reclaim`]).

use std::cell::UnsafeCell;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU64, AtomicUsize, Ordering};
use std::time::Instant;

use crate::runtime::sync::{Event, EventWaiter, Signalled, Waiter};

/// The empty-stack index. No arena can hold this many elements — [`MAX_CHUNKS`]
/// stops 64 short of it — so it cannot collide with a real node.
const IDX_NONE: u32 = u32::MAX;

/// Pack an arena index and its location's ABA tag into one word, so a CAS
/// moves both at once. 32 bits of index and 32 of tag on every target, where
/// #996 gives the index the bits its queue size needs and the tag the rest,
/// at least `CB_TAG_MIN_BITS` (`callback.c:143-153`).
#[inline]
fn pack(idx: u32, tag: u32) -> u64 {
    ((tag as u64) << 32) | idx as u64
}

#[inline]
fn idx_of(v: u64) -> u32 {
    v as u32
}

#[inline]
fn tag_of(v: u64) -> u32 {
    (v >> 32) as u32
}

/// The value to store into a location currently holding `prev`, pointing it at
/// `idx`. Every store to a tagged location goes through this, which is what
/// makes a stale read of that location impossible to confuse with a current
/// one.
#[inline]
fn bump(prev: u64, idx: u32) -> u64 {
    pack(idx, tag_of(prev).wrapping_add(1))
}

/// Elements of the first chunk. Chunk `c` holds `CHUNK0 << c`, so the arena
/// reaches a given size in a logarithmic number of allocations and the index
/// of an element resolves with a `leading_zeros`.
const CHUNK0: usize = 64;

/// `CHUNK0 * (2^26 - 1)` is just over `u32::MAX`, so the index space is the
/// binding limit, not the table.
const MAX_CHUNKS: usize = 26;

/// Chunk holding global index `g`, and the offset within it.
#[inline]
fn locate(g: u32) -> (usize, usize) {
    let t = g as usize / CHUNK0 + 1;
    let c = (usize::BITS - 1 - t.leading_zeros()) as usize;
    (c, g as usize - CHUNK0 * ((1usize << c) - 1))
}

/// Elements in chunk `c`.
#[inline]
fn chunk_len(c: usize) -> usize {
    CHUNK0 << c
}

/// Global index of chunk `c`'s first element — equivalently, the number of
/// elements in all the chunks before it.
#[inline]
fn chunk_base(c: usize) -> usize {
    CHUNK0 * ((1usize << c) - 1)
}

/// One queued entry, and the tagged link that threads it onto whichever stack
/// holds it — `inbox`, `ready`, or the free list. Reuse therefore bumps the
/// same tag a stale popper would compare against.
struct Node<T> {
    link: AtomicU64,
    /// Written by the pusher before the node is linked, taken by the one
    /// worker whose pop CAS unlinked it. Nobody else can reach it in between.
    value: UnsafeCell<Option<T>>,
}

impl<T> Default for Node<T> {
    fn default() -> Self {
        Node {
            link: AtomicU64::new(0),
            value: UnsafeCell::new(None),
        }
    }
}

/// A never-shrinking arena with two tagged Treiber free lists.
///
/// A chunk is published by one CAS of its pointer from null (see
/// [`Pool::publish`]). A published chunk pointer is never cleared and never
/// freed before [`Drop`], which is what makes resolving a stale index defined
/// rather than a use-after-free.
///
/// One range of indices ([`Pool::ring`]) is the ring's slots, every other index
/// a node that serves run-queue entries. **That split is what
/// bounds the band.** A ring entry exists only if a ring node was free, so
/// "the ring is full" is one fact in one place — not a counter a requester has
/// to CAS and then reconcile with an arena that could also run out.
struct Pool<T> {
    chunks: [AtomicPtr<Node<T>>; MAX_CHUNKS],
    /// Tagged head of the ring's slot supply. Empty means the band is full.
    free_ring: AtomicU64,
    /// Ring slots currently out — C `epicsRingPointerGetUsed`.
    ///
    /// **Why it lives here and nowhere else.** It is raised by the
    /// [`Pool::alloc_ring`] that took the slot and lowered by the
    /// [`Pool::dealloc`] that gave it back, which are the real forward and
    /// reverse of one ring entry. Counted from outside instead — a requester
    /// incrementing after its push, a worker decrementing after its pop — the
    /// decrement can land before its own increment, because the entry is
    /// visible to a worker from the moment it is linked: the band then reads
    /// one below zero, which is `usize::MAX`.
    ring_used: AtomicUsize,
    /// A refusal was reported and no ring slot has come back since — #996's
    /// `queueOverflow` (`callback.c:196`). It gates the report and nothing
    /// else: a push is always attempted, so a latch raised after the slot it
    /// waited for came back silences one episode's report and refuses nothing.
    full_reported: AtomicBool,
    /// Tagged head of the run-queue nodes given back. With `fresh` it is the
    /// run-queue supply, grown on demand: a run-queue entry is never refused
    /// for capacity.
    free_task: AtomicU64,
    /// First index never handed out, claimed from once `free_task` is empty.
    fresh: AtomicUsize,
    /// The ring's slots: the first one's index and, in the tag's half, their
    /// number. One word, so no reader pairs one half with the other's past.
    ring: AtomicU64,
}

impl<T> Pool<T> {
    /// An arena whose ring supply is exactly `ring_slots` nodes; with none it
    /// serves run-queue entries alone until [`Self::open_ring`].
    fn new(ring_slots: usize) -> Self {
        let pool = Pool {
            chunks: std::array::from_fn(|_| AtomicPtr::new(std::ptr::null_mut())),
            free_ring: AtomicU64::new(pack(IDX_NONE, 0)),
            ring_used: AtomicUsize::new(0),
            full_reported: AtomicBool::new(false),
            free_task: AtomicU64::new(pack(IDX_NONE, 0)),
            fresh: AtomicUsize::new(0),
            ring: AtomicU64::new(0),
        };
        pool.open_ring(ring_slots);
        pool
    }

    /// Give an arena without a ring one of exactly `slots` nodes, allocated up
    /// front the way C allocates its whole ring in `callbackInit` — so neither
    /// the request path nor a worker allocates once the band is running.
    ///
    /// Chunks are allocated whole, so the nodes past the ring in the last
    /// chunk become run-queue supply instead of being wasted. One
    /// node costs more than C's one ring pointer, which is what a band of a
    /// configured `callbackQueueSize` costs over C.
    ///
    /// Run-queue nodes may be out already. A ring slot is only reached through
    /// the link made here, so whoever holds one sees `ring`.
    fn open_ring(&self, slots: usize) {
        let base = self.fresh.fetch_add(slots, Ordering::Relaxed);
        self.ring
            .store(pack(base as u32, slots as u32), Ordering::Relaxed);
        let (mut from, end) = (base, base + slots);
        while from < end {
            let (c, at) = locate(from as u32);
            self.publish(c);
            let to = (from - at + chunk_len(c)).min(end);
            self.link(&self.free_ring, from, to);
            from = to;
        }
    }

    /// Whether node `i` is one of the ring's slots.
    #[inline]
    fn on_ring(&self, i: u32) -> bool {
        let ring = self.ring.load(Ordering::Relaxed);
        i.wrapping_sub(idx_of(ring)) < tag_of(ring)
    }

    /// Make chunk `c` resolvable. Whoever finds it unpublished allocates it
    /// and offers it with one CAS; a loser frees its own copy, so no thread
    /// ever waits on another's allocation.
    fn publish(&self, c: usize) {
        let slot = &self.chunks[c];
        if !slot.load(Ordering::Acquire).is_null() {
            return;
        }
        let len = chunk_len(c);
        let elements: Box<[Node<T>]> = (0..len).map(|_| Node::default()).collect();
        let ptr = Box::into_raw(elements).cast::<Node<T>>();
        if slot
            .compare_exchange(
                std::ptr::null_mut(),
                ptr,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_err()
        {
            // SAFETY: `ptr` is the box made above, and nobody else has seen it.
            drop(unsafe { Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)) });
        }
    }

    /// Hand `[from, to)` to `list` as a single pre-linked chain — one CAS for
    /// the whole range, however long it is.
    fn link(&self, list: &AtomicU64, from: usize, to: usize) {
        if from >= to {
            return;
        }
        for g in from..to - 1 {
            let node = unsafe { self.get(g as u32) };
            node.link.store(pack((g + 1) as u32, 1), Ordering::Relaxed);
        }
        // The tail link closes over the current head on each attempt.
        let last = unsafe { self.get((to - 1) as u32) };
        loop {
            let head = list.load(Ordering::Acquire);
            let prev = last.link.load(Ordering::Relaxed);
            last.link.store(bump(prev, idx_of(head)), Ordering::Release);
            if list
                .compare_exchange_weak(
                    head,
                    bump(head, from as u32),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                return;
            }
        }
    }

    /// # Safety
    ///
    /// `g` must be an index this arena has published — every index reachable
    /// from a link or from [`Pool::alloc_ring`] / [`Pool::alloc_task`] is.
    #[inline]
    unsafe fn get(&self, g: u32) -> &Node<T> {
        let (c, off) = locate(g);
        let base = self.chunks[c].load(Ordering::Acquire);
        debug_assert!(!base.is_null(), "index {g} names an unpublished chunk");
        unsafe { &*base.add(off) }
    }

    /// Take one of the ring's slots, with the ring's depth including it. One
    /// CAS plus one `fetch_add`, and `None` is the band being full — the
    /// supply is the bound, so nothing else has to be consulted.
    ///
    /// The depth is returned rather than read back later because this is the
    /// only moment it is this entry's: a load after the push can already have
    /// been lowered by the worker that ran it.
    fn alloc_ring(&self) -> Option<(u32, usize)> {
        let i = self.pop(&self.free_ring)?;
        let depth = self.ring_used.fetch_add(1, Ordering::AcqRel) + 1;
        Some((i, depth))
    }

    /// Ring slots out right now — C `epicsRingPointerGetUsed`.
    fn ring_used(&self) -> usize {
        self.ring_used.load(Ordering::Acquire)
    }

    /// Latch a refusal: true for the first since a ring slot last came back,
    /// the one the band reports.
    fn latch_full(&self) -> bool {
        !self.full_reported.load(Ordering::Relaxed)
            && self
                .full_reported
                .compare_exchange(false, true, Ordering::Relaxed, Ordering::Relaxed)
                .is_ok()
    }

    /// A ring slot is back in the supply, so the next refusal is a new
    /// episode — #996's `nodesRan` clearing `queueOverflow`
    /// (`callback.c:387-396`).
    fn rearm_full(&self) {
        if self.full_reported.load(Ordering::Relaxed) {
            self.full_reported.store(false, Ordering::Relaxed);
        }
    }

    /// Take one run-queue node: a given-back one, else the next never-used
    /// index, its chunk published first if nobody has. `None` only when the
    /// index space itself is exhausted.
    ///
    /// The chunk a requester grows is the one holding the index it claimed,
    /// so requesters meeting an empty supply together all grow the same
    /// chunk, and a later one is only reached once every index before it is
    /// out. Requesters that each grew their own next chunk instead took
    /// chunks doubling per requester: seventeen at once took chunks 6 through
    /// 22, 268 M nodes for 2 k entries.
    fn alloc_task(&self) -> Option<u32> {
        if let Some(i) = self.pop(&self.free_task) {
            return Some(i);
        }
        let g = self
            .fresh
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |g| {
                (g < chunk_base(MAX_CHUNKS)).then_some(g + 1)
            })
            .ok()?;
        self.publish(locate(g as u32).0);
        Some(g as u32)
    }

    fn pop(&self, list: &AtomicU64) -> Option<u32> {
        loop {
            let head = list.load(Ordering::Acquire);
            let i = idx_of(head);
            if i == IDX_NONE {
                return None;
            }
            // Possibly stale — only the CAS below decides, and the tag makes a
            // stale head impossible to confuse with the current one.
            let next = unsafe { self.get(i) }.link.load(Ordering::Acquire);
            if list
                .compare_exchange_weak(
                    head,
                    bump(head, idx_of(next)),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                return Some(i);
            }
        }
    }

    /// Return `i` to the supply it came from — its index says which. The
    /// caller must own it: off both stacks and with its value taken.
    /// Give a whole chain of ring nodes back in one CAS — the reverse of
    /// `RETURN_EVERY` [`Pool::alloc_ring`] calls paid once. `head` through
    /// `tail` must already be linked head-to-tail and owned by this thread,
    /// and `n` must be their number.
    ///
    /// The count comes down with the slots and not before: it is lowered here,
    /// so for as long as a worker holds a chain the band reports those entries
    /// in use, and a requester gets their slots only by taking the chain
    /// ([`BandQueue::reclaim`]). Lowering the count where the callback returns
    /// instead would report slots free that the supply does not hold.
    ///
    /// Answers with the count before it came down.
    fn dealloc_chain(&self, head: u32, tail: u32, n: usize) -> usize {
        let before = self.ring_used.fetch_sub(n, Ordering::AcqRel);
        let tail_node = unsafe { self.get(tail) };
        loop {
            let old = self.free_ring.load(Ordering::Acquire);
            let prev = tail_node.link.load(Ordering::Relaxed);
            tail_node
                .link
                .store(bump(prev, idx_of(old)), Ordering::Release);
            if self
                .free_ring
                .compare_exchange_weak(old, bump(old, head), Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                self.rearm_full();
                return before;
            }
        }
    }

    fn dealloc(&self, i: u32) {
        let ring = self.on_ring(i);
        let list = if ring {
            self.ring_used.fetch_sub(1, Ordering::AcqRel);
            &self.free_ring
        } else {
            &self.free_task
        };
        let node = unsafe { self.get(i) };
        loop {
            let head = list.load(Ordering::Acquire);
            let prev = node.link.load(Ordering::Relaxed);
            node.link.store(bump(prev, idx_of(head)), Ordering::Release);
            if list
                .compare_exchange_weak(head, bump(head, i), Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                if ring {
                    self.rearm_full();
                }
                return;
            }
        }
    }
}

impl<T> Drop for Pool<T> {
    fn drop(&mut self) {
        // Sole owner here, so the chunks can be reclaimed; dropping a chunk
        // drops whatever values were still queued in its nodes.
        for (c, chunk) in self.chunks.iter_mut().enumerate() {
            let ptr = *chunk.get_mut();
            if ptr.is_null() {
                continue;
            }
            unsafe {
                drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(
                    ptr,
                    chunk_len(c),
                )));
            }
        }
    }
}

/// One stack root on its own cache line. The requester's root and the
/// worker's root sharing a line is what made the first measured version of
/// this twice as slow at one worker as the band it replaced.
#[repr(align(128))]
struct Root(AtomicU64);

impl Default for Root {
    fn default() -> Self {
        Root(AtomicU64::new(pack(IDX_NONE, 0)))
    }
}

/// One `T` for each worker of a band. The first worker runs before the band's
/// width is decided, so the others' are added in place, once, and no `T` moves.
pub(super) struct Crew<T> {
    first: T,
    rest: OnceLock<Box<[T]>>,
}

impl<T: Default> Crew<T> {
    pub(super) fn new(workers: usize) -> Self {
        let crew = Crew {
            first: T::default(),
            rest: OnceLock::new(),
        };
        crew.widen(workers);
        crew
    }

    /// Make a crew of one hold `workers`, before any but the first runs.
    pub(super) fn widen(&self, workers: usize) {
        if workers > 1 {
            self.rest
                .get_or_init(|| (1..workers).map(|_| T::default()).collect());
        }
    }
}

impl<T> Crew<T> {
    #[inline]
    fn rest(&self) -> &[T] {
        self.rest.get().map_or(&[], |rest| rest)
    }

    #[inline]
    pub(super) fn len(&self) -> usize {
        1 + self.rest().len()
    }

    #[inline]
    pub(super) fn iter(&self) -> impl Iterator<Item = &T> {
        std::iter::once(&self.first).chain(self.rest())
    }
}

impl<T> std::ops::Index<usize> for Crew<T> {
    type Output = T;

    #[inline]
    fn index(&self, worker: usize) -> &T {
        match worker.checked_sub(1) {
            None => &self.first,
            Some(j) => &self.rest()[j],
        }
    }
}

/// One band's queue: a LIFO inbox requesters push to, and a `ready` stack
/// workers pop from, in submission order. See the module docs.
pub(super) struct BandQueue<T> {
    inbox: Root,
    ready: Root,
    /// Microseconds past `epoch` (odd, so never 0) at which a requester first
    /// found the inbox's batch waiting on a lone running worker, or 0. The
    /// worker that takes the inbox clears it — see [`BandQueue::inbox_stalled`].
    stalled_since: Root,
    /// Per worker, the tagged head of the nodes it has run and not yet given
    /// back — see [`Returns`].
    held: Crew<Root>,
    epoch: Instant,
    nodes: Pool<T>,
}

/// How long a batch may wait for a lone running worker to take it, and how
/// long a woken worker may go without running, before a requester wakes
/// another — #996's `CB_STALE_US` (`callback.c:69-71`).
const STALE_US: u64 = 20;

/// A ring push the band had no slot for, even after taking back the nodes a
/// worker holds.
#[derive(Debug)]
pub(super) struct Refused<T> {
    /// The value, handed back.
    pub(super) value: T,
    /// Whether this is the first refusal since a ring slot last came back —
    /// the one the band counts and reports, as #996 does
    /// (`callback.c:855-863`).
    pub(super) first: bool,
}

/// What a push's linking CAS found in the inbox ([`BandQueue::publish`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Push {
    /// The inbox was empty: this entry began a batch.
    Began,
    /// The inbox held a batch no worker had taken yet.
    Joined,
}

// SAFETY: every field is reached through atomics, and the one piece of
// interior mutability — `Node::value` — is written by the pusher before the
// node is linked and read by the single worker whose pop CAS unlinked it.
// `T: Send` because a value crosses threads between the two.
unsafe impl<T: Send> Send for BandQueue<T> {}
unsafe impl<T: Send> Sync for BandQueue<T> {}

impl<T> BandQueue<T> {
    /// A queue whose ring holds exactly `capacity` entries, taken by `workers`
    /// workers.
    pub(super) fn new(capacity: usize, workers: usize) -> Self {
        BandQueue {
            inbox: Root::default(),
            ready: Root::default(),
            stalled_since: Root(AtomicU64::new(0)),
            held: Crew::new(workers),
            epoch: Instant::now(),
            nodes: Pool::new(capacity),
        }
    }

    /// What [`Self::new`] gives, for a queue made with no ring and one worker.
    pub(super) fn open(&self, capacity: usize, workers: usize) {
        self.held.widen(workers);
        self.nodes.open_ring(capacity);
    }

    /// The ring's size, 0 while there is none.
    pub(super) fn capacity(&self) -> usize {
        tag_of(self.nodes.ring.load(Ordering::Relaxed)) as usize
    }

    /// Submit `v` into one of the band's `capacity` ring slots, answering with
    /// the ring's depth including this entry. Two CAS — one takes the slot,
    /// one publishes it — and the requester owns nothing in between. `Err`
    /// hands the value back when no slot is free, which is the band being
    /// full.
    ///
    /// The depth comes back from the push because it is only this entry's
    /// before the entry is published: the band's high-water mark is latched
    /// from it, and a load afterwards would read a depth a worker has already
    /// lowered.
    ///
    /// `recruit` is told whether this push began the batch or joined one —
    /// see [`BandQueue::publish`].
    pub(super) fn push_ring(&self, v: T, recruit: impl FnOnce(Push)) -> Result<usize, Refused<T>> {
        match self.nodes.alloc_ring().or_else(|| self.reclaim()) {
            Some((i, depth)) => {
                self.publish(i, v, recruit);
                Ok(depth)
            }
            None => Err(Refused {
                value: v,
                first: self.nodes.latch_full(),
            }),
        }
    }

    /// Ring entries in use right now — C `epicsRingPointerGetUsed`. Entries a
    /// worker has run but not yet given back are still out, so this reads
    /// above the number queued by up to [`return_batch`] per worker; a
    /// requester takes those back before it is refused, so the band is full
    /// only with all its entries waiting.
    pub(super) fn ring_used(&self) -> usize {
        self.nodes.ring_used()
    }

    /// The ring supply is empty: take the whole chain a worker has run and not
    /// yet given back, keep its newest node for this request and give the rest
    /// back — #996's `nodeReclaim` (`callback.c:398-420`). Answers as
    /// [`Pool::alloc_ring`] does, the depth including the node kept.
    ///
    /// The compare-exchange that takes a chain is the only claim it needs:
    /// only its worker adds to a chain, and that worker's next add or flush
    /// fails on the word this leaves, so it gives back none of what was taken.
    fn reclaim(&self) -> Option<(u32, usize)> {
        for held in self.held.iter() {
            let word = held.0.load(Ordering::Acquire);
            let kept = idx_of(word);
            if kept == IDX_NONE
                || held
                    .0
                    .compare_exchange(
                        word,
                        bump(word, IDX_NONE),
                        Ordering::AcqRel,
                        Ordering::Relaxed,
                    )
                    .is_err()
            {
                continue;
            }
            let link = |i: u32| idx_of(unsafe { self.nodes.get(i) }.link.load(Ordering::Relaxed));
            let first = link(kept);
            if first == IDX_NONE {
                return Some((kept, self.nodes.ring_used()));
            }
            let (mut last, mut n) = (first, 1);
            loop {
                let next = link(last);
                if next == IDX_NONE {
                    break;
                }
                (last, n) = (next, n + 1);
            }
            return Some((kept, self.nodes.dealloc_chain(first, last, n) - n));
        }
        None
    }

    /// Submit `v` without taking a ring slot — the run-queue entries that
    /// share the band's FIFO but not its bound. `Err(v)` only when the arena's
    /// index space is exhausted, which is 4 G entries on one band.
    pub(super) fn push_task(&self, v: T, recruit: impl FnOnce(Push)) -> Result<(), T> {
        match self.nodes.alloc_task() {
            Some(i) => {
                self.publish(i, v, recruit);
                Ok(())
            }
            None => Err(v),
        }
    }

    /// Put `v` in node `i`, link it into the inbox, and tell `recruit` whether
    /// this entry began the batch the inbox is accumulating or joined it.
    ///
    /// Only the CAS that links the node can answer that: an empty inbox read
    /// before the push is a different claim, and a batch taken between that
    /// read and this CAS turns it into the wrong one. An inbox that is *not*
    /// empty at this CAS is a batch no worker has taken yet, because a refill
    /// takes the whole chain in one CAS. What the requester does with the
    /// answer is [`Parking::recruit`].
    ///
    /// The CAS is sequentially consistent, not merely release: `recruit` goes
    /// on to test whether a worker is parked, and a store followed by a load
    /// of another location is exactly the pair that release ordering does not
    /// constrain. On armv7 — RTEMS — the load may then complete while the push
    /// sits in the store buffer, and the pusher decides not to wake the worker
    /// that is deciding not to see the entry. Lock `cmpxchg` already carries
    /// this on x86.
    fn publish(&self, i: u32, v: T, recruit: impl FnOnce(Push)) {
        let node = unsafe { self.nodes.get(i) };
        // Ours until the CAS below links it.
        unsafe { *node.value.get() = Some(v) };
        loop {
            let head = self.inbox.0.load(Ordering::Acquire);
            let prev = node.link.load(Ordering::Relaxed);
            node.link.store(bump(prev, idx_of(head)), Ordering::Release);
            if self
                .inbox
                .0
                .compare_exchange_weak(head, bump(head, i), Ordering::SeqCst, Ordering::Acquire)
                .is_ok()
            {
                recruit(if idx_of(head) == IDX_NONE {
                    Push::Began
                } else {
                    Push::Joined
                });
                return;
            }
        }
    }

    /// Take the value out of a node this thread has just unlinked, leaving the
    /// node itself for the caller to return (see [`Returns`]).
    ///
    /// # Safety
    ///
    /// `i` must be a node whose unlink CAS this thread won, so no other thread
    /// can reach it.
    #[inline]
    unsafe fn take(&self, i: u32) -> Option<T> {
        unsafe { (*self.nodes.get(i).value.get()).take() }
    }

    /// Open worker `slot`'s chain of nodes to give back — one handle per
    /// worker, since only its worker adds to a chain. The band's width decides
    /// how many nodes the chain holds (see [`return_batch`]).
    pub(super) fn returns(&self, slot: usize) -> Returns<'_, T> {
        let held = &self.held[slot].0;
        Returns {
            queue: self,
            held,
            word: held.load(Ordering::Relaxed),
            tail: IDX_NONE,
            n: 0,
            batch: return_batch(self.held.len()),
        }
    }

    /// Take the oldest submitted entry, or `None` when both stacks are empty,
    /// and hand its node to `returns`.
    ///
    /// Whether work was left behind comes out of the pop's own CAS, which is
    /// what spares a worker a fresh read of either root per callback — C's
    /// `*more` out-parameter (`callback.c:437-508`).
    ///
    /// With `BATCHED` the node is chained instead of going straight back —
    /// #996's `callback.c:641-659`, where a worker returns `CB_FREE_EVERY` of
    /// them in one CAS, so both the free-list CAS and the ring count are
    /// paid once per chain rather than once per entry. That is worth a third
    /// of four workers' drain and a sixth of eight workers'; it costs a lone
    /// worker 5.6%, which is why the band decides ([`return_batch`]) and
    /// decides it as a constant.
    pub(super) fn pop_into<const BATCHED: bool>(
        &self,
        returns: &mut Returns<'_, T>,
        at: &mut ReadyCursor,
    ) -> Option<Popped<T>> {
        let mut head = at.0;
        if idx_of(head) == IDX_NONE {
            head = self.ready.0.load(Ordering::Acquire);
        }
        loop {
            match idx_of(head) {
                IDX_NONE => {
                    at.0 = head;
                    // Nothing published and nothing submitted. A batch another
                    // worker is mid-refill with reads as submitted, since it
                    // comes out of the inbox in one CAS.
                    if idx_of(self.inbox.0.load(Ordering::Acquire)) == IDX_NONE {
                        return None;
                    }
                    if let Some(popped) = self.refill::<BATCHED>(returns, at) {
                        return Some(popped);
                    }
                    head = self.ready.0.load(Ordering::Acquire);
                }
                i => {
                    // Possibly stale; the tag decides.
                    let next = unsafe { self.nodes.get(i) }.link.load(Ordering::Acquire);
                    let taken = bump(head, idx_of(next));
                    match self.ready.0.compare_exchange_weak(
                        head,
                        taken,
                        Ordering::AcqRel,
                        Ordering::Acquire,
                    ) {
                        Ok(_) => {
                            at.0 = taken;
                            let v = unsafe { self.take(i) };
                            returns.stage::<BATCHED>(i);
                            return v.map(|value| Popped {
                                value,
                                more: idx_of(next) != IDX_NONE,
                            });
                        }
                        // The root as it is now, to go round with.
                        Err(now) => head = now,
                    }
                }
            }
        }
    }

    /// Take the inbox, turn it into submission order, publish all but the
    /// oldest entry onto `ready`, and return that oldest entry.
    ///
    /// `None` means another worker took the inbox first — the caller retries
    /// its pop rather than reporting the band empty.
    fn refill<const BATCHED: bool>(
        &self,
        returns: &mut Returns<'_, T>,
        at: &mut ReadyCursor,
    ) -> Option<Popped<T>> {
        // Take the whole inbox in one CAS. Pushers and other workers can
        // contend; exactly one of them comes away with the chain.
        let newest = loop {
            let batch = self.inbox.0.load(Ordering::Acquire);
            if self
                .inbox
                .0
                .compare_exchange_weak(
                    batch,
                    bump(batch, IDX_NONE),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                break idx_of(batch);
            }
        };
        if newest == IDX_NONE {
            // Another worker took the chain this one had seen.
            return None;
        }
        // The batch is moving: a requester's stall clock on it stops here.
        if self.stalled_since.0.load(Ordering::Relaxed) != 0 {
            self.stalled_since.0.store(0, Ordering::Relaxed);
        }
        // Reverse in place: the inbox is newest-first, submission order is the
        // other way round. Every node in the chain is this thread's.
        let mut oldest = IDX_NONE;
        let mut cursor = newest;
        while cursor != IDX_NONE {
            let node = unsafe { self.nodes.get(cursor) };
            let link = node.link.load(Ordering::Relaxed);
            let next = idx_of(link);
            node.link.store(bump(link, oldest), Ordering::Relaxed);
            oldest = cursor;
            cursor = next;
        }
        let rest = idx_of(
            unsafe { self.nodes.get(oldest) }
                .link
                .load(Ordering::Relaxed),
        );
        if rest != IDX_NONE {
            // `newest` is the chain's last node after the reversal.
            self.publish_ready(rest, newest, at);
        }
        let v = unsafe { self.take(oldest) };
        returns.stage::<BATCHED>(oldest);
        v.map(|value| Popped {
            value,
            more: rest != IDX_NONE,
        })
    }

    /// Link a batch's tail onto `ready` and swing the root to its first entry.
    ///
    /// Sequentially consistent for the same reason as [`BandQueue::publish`]: the
    /// publisher's own next step is to check whether a worker is parked next to
    /// the batch it just published.
    fn publish_ready(&self, first: u32, tail: u32, at: &mut ReadyCursor) {
        // The chain is this thread's until the CAS below links it, so its tail
        // can be re-pointed on every attempt.
        let tail_node = unsafe { self.nodes.get(tail) };
        let mut head = at.0;
        loop {
            let prev = tail_node.link.load(Ordering::Relaxed);
            tail_node
                .link
                .store(bump(prev, idx_of(head)), Ordering::Release);
            let linked = bump(head, first);
            match self.ready.0.compare_exchange_weak(
                head,
                linked,
                Ordering::SeqCst,
                Ordering::Acquire,
            ) {
                Ok(_) => {
                    at.0 = linked;
                    return;
                }
                // The root as it is now, to re-point the tail onto.
                Err(now) => head = now,
            }
        }
    }

    /// Whether the queue looks empty. Sequentially consistent, because the
    /// worker's sleep decision pairs this against a pusher's wake decision
    /// (see [`Parking`]). It may read non-empty for an entry another worker is
    /// already taking, which costs one extra poll and never a lost entry.
    ///
    /// It also reads *empty* for a batch a worker holds mid-refill: the inbox
    /// is already drained and `ready` not yet published. What keeps a worker
    /// that parks inside that window from sleeping on a queue with work in it
    /// is the refilling worker's own [`Popped::more`], which is true exactly
    /// when its refill published something — so the publish is followed by a
    /// wake, and a batch of one publishes nothing and leaves the band as empty
    /// as this said it was.
    pub(super) fn is_empty(&self) -> bool {
        idx_of(self.ready.0.load(Ordering::SeqCst)) == IDX_NONE
            && idx_of(self.inbox.0.load(Ordering::SeqCst)) == IDX_NONE
    }

    /// Asked by a push that joined a batch while one worker of the band is
    /// running: whether no worker has taken the inbox for [`STALE_US`] since a
    /// requester first asked, in which case this call — and no other in the
    /// next interval — answers yes.
    ///
    /// The first asker starts the clock, so the interval is measured from the
    /// first request that saw the batch waiting, as #996's `staleSince`
    /// measured it until #996 moved to ageing each claim. Every write is a
    /// hint: a refill racing a requester can erase a clock just started or
    /// leave an old one for the next batch, which delays a rescue by one
    /// request or spends one wake.
    pub(super) fn inbox_stalled(&self) -> bool {
        self.inbox_stalled_at(self.epoch.elapsed().as_micros() as u64 | 1)
    }

    /// [`BandQueue::inbox_stalled`] asked at `now`, microseconds past `epoch`;
    /// `now` is never 0, which is the stopped clock.
    fn inbox_stalled_at(&self, now: u64) -> bool {
        let since = self.stalled_since.0.load(Ordering::Relaxed);
        if since == 0 {
            let _ =
                self.stalled_since
                    .0
                    .compare_exchange(0, now, Ordering::Relaxed, Ordering::Relaxed);
            return false;
        }
        now.saturating_sub(since) >= STALE_US
            && self
                .stalled_since
                .0
                .compare_exchange(since, now, Ordering::Relaxed, Ordering::Relaxed)
                .is_ok()
    }
}

/// The `ready` root as one worker last left it — C's `*ph`
/// (`callback.c:422-465`).
///
/// A pop's CAS needs a value to compare against, and the value this worker's
/// own last CAS wrote is that value for as long as nobody else has touched the
/// root. So the read is not skipped on a guess: the CAS itself is the test,
/// and a failed one hands back the current root to go round with. What is
/// saved is the load before it, once per callback, on the one word every
/// worker of the band writes.
///
/// It is a hint about one word and nothing else — never an index to resolve,
/// never a count. An empty cursor means "read the root", not "the band is
/// empty", which is why [`BandQueue::pop_into`] re-reads before it reports
/// `None`.
///
/// A worker holds the word across the callback its pop handed over, so the
/// window in which the root could come back round to that exact value — the
/// 32-bit tag wrapping, 2^32 root writes — is a callback long rather than two
/// instructions long. That is the bound the band already stands on: a worker
/// preempted between its load and its CAS holds a word for however long the
/// scheduler keeps it off the CPU, and C holds `*ph` across its callback for
/// exactly the same reason (`callback.c:617-652`).
pub(super) struct ReadyCursor(u64);

impl ReadyCursor {
    /// A cursor that has seen nothing, so the first pop reads the root.
    pub(super) fn new() -> Self {
        ReadyCursor(bump(0, IDX_NONE))
    }
}

/// One entry a worker took, and whether the pop that took it left another
/// behind — C's `nextNode` and its `*more` (`callback.c:492-508`).
///
/// A worker recruits another on `more` and nothing else. It is the pop's own
/// CAS speaking, so it can be behind the queue by the time it is read: a batch
/// that arrived since is its requesters' to recruit for (see [`Parking`]), and
/// an entry this worker drained in the meantime needs no second worker.
pub(super) struct Popped<T> {
    pub(super) value: T,
    pub(super) more: bool,
}

/// Nodes a consumer has run and not yet given back, chained and returned
/// `RETURN_EVERY` at a time — #996's `cbWorker.done` (`callback.c:164-167`,
/// `:641-668`).
///
/// **Every node this stages is returned to the pool before the handle goes
/// away**, by this handle or by a requester that took the chain, and the
/// handle is the only way to stage one, so no exit path — early return, a
/// panicking callback, a worker shutting down — can strand a slot.
///
/// The chain lives in its worker's `held` word, where a requester that finds
/// the ring supply empty takes all of it ([`BandQueue::reclaim`]). Only this
/// handle adds to the chain, so a compare-exchange of its own that fails is
/// the chain taken, and the handle starts a new one. A held slot is therefore
/// free to the first request that would otherwise be refused: a worker blocked
/// inside a callback keeps no slot out of a band that has room, and the band
/// refuses only with all its entries waiting.
///
/// What holding still costs is the count: until a chain goes back its slots
/// are counted in use, so `callbackQueueStatus` reads above the entries
/// waiting by up to a chain per worker. A worker flushes before it sleeps, so
/// a band that has caught up holds none, and [`return_batch`] is 1 for a
/// one-worker band — the `callbackParallelThreads` default — so there the
/// count is exactly the entries waiting. #996 counts the same way (`nQueued`,
/// `callback.c:180`, handed back as `numUsed` at `:267`) but chains 16 on
/// every band.
pub(super) struct Returns<'a, T> {
    queue: &'a BandQueue<T>,
    /// This worker's chain as a requester reaches it: the newest staged node
    /// and its tag.
    held: &'a AtomicU64,
    /// `held` as this handle last left it.
    word: u64,
    /// Oldest staged node — the end the free list is linked onto.
    tail: u32,
    n: usize,
    /// Nodes to chain before giving them back — [`return_batch`].
    batch: usize,
}

/// Most nodes a worker may chain before giving them back — C's
/// `CB_FREE_EVERY`.
const RETURN_EVERY: usize = 16;

/// How many nodes a worker of a band of `workers` chains before returning
/// them, because batching only pays where workers contend.
///
/// A chain trades one free-list CAS and one count update per entry for one per
/// chain, and that trade is a loss when nobody is competing for either: on this
/// box, measured against the same binary's unchained arm, a single worker's
/// drain is 5.6% *slower* at a chain of 16 (62.5 → 65.9 ns per entry) while
/// four workers are 32.6% faster (580.2 → 391.0) and eight 17.8% (567.5 →
/// 466.4). A band with one worker — the `callbackParallelThreads` default —
/// therefore returns every node as it dequeues it, which is also what keeps
/// its ring count exactly the entries queued. #996 chains 16 whatever the
/// band's width.
///
/// The ring's size does not bound it: a chain cannot keep a slot from a
/// requester, which takes the chain back when the supply runs dry.
fn return_batch(workers: usize) -> usize {
    if workers < 2 { 1 } else { RETURN_EVERY }
}

impl<T> Returns<'_, T> {
    /// Whether this band's workers chain at all — [`return_batch`] of 1 means
    /// a node goes back as it is dequeued, which is both what a band with one
    /// worker measures fastest and what keeps its ring count exactly the
    /// entries queued.
    pub(super) fn is_batched(&self) -> bool {
        self.batch > 1
    }

    /// Whether the band was widened after [`BandQueue::returns`] gave this
    /// handle, so that a new one would chain and this one does not.
    pub(super) fn is_outgrown(&self) -> bool {
        self.batch != return_batch(self.queue.held.len())
    }

    /// Chain node `i`, which this thread has just unlinked and emptied.
    #[inline]
    fn stage<const BATCHED: bool>(&mut self, i: u32) {
        if !BATCHED || !self.queue.nodes.on_ring(i) {
            // A band that does not chain gives the node straight back, with
            // the test folded out of its loop entirely.
            //
            // Run-queue nodes likewise are not ring slots: nothing waits on
            // them, and the supply they come from grows, so there is nothing
            // to batch.
            self.queue.nodes.dealloc(i);
            return;
        }
        let node = unsafe { self.queue.nodes.get(i) };
        let prev = node.link.load(Ordering::Relaxed);
        node.link
            .store(bump(prev, idx_of(self.word)), Ordering::Relaxed);
        let added = bump(self.word, i);
        match self
            .held
            .compare_exchange(self.word, added, Ordering::Release, Ordering::Relaxed)
        {
            Ok(_) => {
                if self.n == 0 {
                    self.tail = i;
                }
                self.word = added;
                self.n += 1;
            }
            // A requester took the chain: this node starts the next one, and
            // nobody but this handle writes a word left empty.
            Err(taken) => {
                debug_assert_eq!(
                    idx_of(taken),
                    IDX_NONE,
                    "another handle adds to this worker's chain"
                );
                let linked = node.link.load(Ordering::Relaxed);
                node.link.store(bump(linked, IDX_NONE), Ordering::Relaxed);
                self.word = bump(taken, i);
                self.held.store(self.word, Ordering::Release);
                self.tail = i;
                self.n = 1;
            }
        }
        if self.n == self.batch {
            self.flush();
        }
    }

    /// Give back whatever is staged, unless a requester took it. Called at the
    /// batch size, before a worker sleeps, and on drop.
    #[inline]
    pub(super) fn flush(&mut self) {
        if self.n == 0 {
            return;
        }
        let emptied = bump(self.word, IDX_NONE);
        match self
            .held
            .compare_exchange(self.word, emptied, Ordering::Relaxed, Ordering::Relaxed)
        {
            Ok(_) => {
                self.queue
                    .nodes
                    .dealloc_chain(idx_of(self.word), self.tail, self.n);
                self.word = emptied;
            }
            // Given back by the requester that took it.
            Err(taken) => self.word = taken,
        }
        self.tail = IDX_NONE;
        self.n = 0;
    }
}

impl<T> Drop for Returns<'_, T> {
    fn drop(&mut self) {
        self.flush();
    }
}

/// The band's wake-up path: one [`Event`] per worker, and no lock.
///
/// C signals a counting event per push and re-triggers it per pop that leaves
/// work behind (`callback.c:375`, `:224`); #996 replaces that with a wake
/// token per worker. This is the same shape — a pusher wakes at most one
/// worker, and only one that is actually parked.
///
/// What this adds over one bare `Event` is the `sleepers` count: with several
/// workers the signaller would otherwise have to walk every slot to learn
/// that none of them is parked, and a band running flat out is exactly the
/// case where none is.
///
/// ## Who wakes a worker
///
/// The push that begins a batch wakes a sleeper, if any worker is asleep;
/// whether a push began one is a property of its own linking CAS
/// ([`Push`], [`BandQueue::publish`]). A requester must not infer an observer
/// from a worker being awake: a worker inside a callback that blocks never
/// reads the queue again. The wake therefore has to come out of a worker's
/// sleep ([`Parking::wake_one`], which is why a claim another signaller holds
/// does not end its scan), and the `sleepers` load that gates it is paired
/// with the SeqCst push: either the parked worker's poll sees the entry or the
/// requester's load sees it parked. That pair is why [`BandQueue::publish`]
/// and [`BandQueue::is_empty`] are both SeqCst.
///
/// A claim that lands while its worker is leaving the park wakes nobody, and
/// that worker may be about to take an older entry and block in it. It owes
/// the band that wake ([`ParkSlot::park_until`]): after its next pop it wakes
/// another worker if an entry is left, besides the wake [`Popped::more`] asks
/// for, which is spent on `ready` alone.
///
/// A push that joins a batch cannot leave it to the wake its first push made:
/// the worker that wake chose can be held off its CPU before it reaches the
/// inbox, preempted where it cannot migrate, and every request behind it then
/// waits out the preemption while the band's other workers sleep. Nor can it
/// count on a worker inside a callback, which reads the inbox only once the
/// callback returns. So a joining push counts the workers that will take the
/// batch, out of their park and not inside a callback ([`Parking::recruit`]):
///
/// - none: the push wakes a spare, unless two were woken less than
///   [`STALE_US`] ago and have not run yet. A worker woken longer ago that
///   still has not run is held off its CPU, and stops counting — #996 ages
///   each claim the same way (`claimedAt` in `anyReady`,
///   `callback.c:575-609`);
/// - one: trusted while the inbox keeps being taken, and distrusted once a
///   batch has waited [`STALE_US`] for it. #996 trusts a lone running worker
///   outright; the clock stays here because a worker preempted outside a
///   callback is held off its CPU as surely as a woken one, and the inbox
///   being taken is what a joining entry waits for;
/// - two or more: trusted, which keeps the clock off a busy band's pushes.
///
/// Spreading a batch once it is taken belongs to the workers — each pop that
/// leaves work behind wakes another ([`Parking::wake_one`] in the band's
/// loop), so that cascade is paid for on the band's threads. A scan thread
/// pushing into a band whose workers are all running issues no syscall.
///
/// Given its own cache-line block, for the same reason [`Root`] has one:
/// `sleepers` is written by a worker on every park and unpark, while the band's
/// ring counter is written by every requester, and the two in one line cost a
/// band throughput at every worker count.
///
/// The slots themselves are *not* blocked off, where C aligns each `cbWorker`
/// to 128 bytes (`callback.c:155-170`). What C separates there is its `busy`
/// flag, written twice per callback; the only traffic on a slot here is one
/// store per park and one per wake, and four slots in one line is what lets
/// [`Parking::wake_one`]'s scan fetch them together.
#[repr(align(128))]
pub(super) struct Parking {
    /// Workers inside [`ParkSlot::park_until`] — the pusher's test for whether
    /// a scan is worth anything at all.
    sleepers: AtomicUsize,
    /// One event per worker, indexed by the worker's ordinal — the same `j` the
    /// band names its thread after. A worker therefore cannot end up sharing a
    /// slot with another, which would turn one worker's "I am awake" into the
    /// other's lost wake-up.
    slots: Crew<Event>,
    /// Per worker, what a requester reads of it besides its slot.
    marks: Crew<Mark>,
    /// What [`Mark::claimed_at`] is measured from.
    epoch: Instant,
}

/// One worker's marks, in a 128-byte block of its own as C aligns `cbWorker`
/// for its `busy` flag: its worker writes `in_callback` twice per callback. A
/// band of one never reads them, so it never writes them.
#[derive(Default)]
#[repr(align(128))]
struct Mark {
    /// Inside a callback ([`Parking::in_callback`]).
    in_callback: AtomicBool,
    /// Microseconds past [`Parking::epoch`], odd so never 0, at which a waker
    /// last claimed this worker's slot — #996's `claimedAt`
    /// (`callback.c:161-163`). Written before
    /// the claim, so a requester that finds the slot woken reads this claim's
    /// time or a later one.
    claimed_at: AtomicU64,
}

/// Whether a claim made at `at` is a wake-up still on its way at `now`, which
/// is read only for a claim. 0 is no claim; a claim stamped after `now` was
/// read is as fresh as one made at it.
fn fresh(at: u64, now: impl FnOnce() -> u64) -> bool {
    at != 0 && now().saturating_sub(at) < STALE_US
}

impl Parking {
    pub(super) fn new(workers: usize) -> Self {
        Parking {
            sleepers: AtomicUsize::new(0),
            slots: Crew::new(workers),
            marks: Crew::new(workers),
            epoch: Instant::now(),
        }
    }

    /// [`Crew::widen`] for the slots. The marks go first: a slot is looked up
    /// in them.
    pub(super) fn widen(&self, workers: usize) {
        self.marks.widen(workers);
        self.slots.widen(workers);
    }

    /// Mark worker `slot` inside a callback or out of it.
    pub(super) fn in_callback(&self, slot: usize, inside: bool) {
        if self.marks.len() > 1 {
            self.marks[slot]
                .in_callback
                .store(inside, Ordering::Relaxed);
        }
    }

    /// Microseconds past `epoch`, odd so never 0.
    fn now(&self) -> u64 {
        self.epoch.elapsed().as_micros() as u64 | 1
    }

    /// The band's width — how many workers share this queue.
    #[cfg(test)]
    pub(super) fn workers(&self) -> usize {
        self.slots.len()
    }

    /// How many workers are inside [`ParkSlot::park_until`] right now. Half of
    /// the band's idle test — C reads `nAwake` and the `sleepers` bitmask for
    /// the same answer (`testCallbackIdle`, `callback.c:1038-1060`).
    #[cfg(test)]
    pub(super) fn sleepers(&self) -> usize {
        self.sleepers.load(Ordering::SeqCst)
    }

    /// Every worker is parked and no wake is on its way to any of them, so
    /// the next wake goes to slot 0.
    #[cfg(test)]
    pub(super) fn every_slot_asleep(&self) -> bool {
        self.slots.iter().all(|s| s.announced_for_test())
    }

    /// Worker `slot` is parked and no wake is on its way to it.
    #[cfg(test)]
    pub(super) fn slot_asleep(&self, slot: usize) -> bool {
        self.slots[slot].announced_for_test()
    }

    /// The signals the band's workers have been sent.
    #[cfg(test)]
    pub(super) fn wakes_for_test(&self) -> u64 {
        self.slots.iter().map(|s| s.wakes_for_test()).sum()
    }

    /// Claim worker `slot`'s park slot for as long as the worker runs. Holding
    /// the token is what publishes the worker's thread handle, so a signaller
    /// that finds a slot parked finds a handle in it without the worker having
    /// had to remember to announce itself first.
    pub(super) fn waiter(&self, slot: usize) -> ParkSlot<'_> {
        ParkSlot {
            sleepers: &self.sleepers,
            waiter: self.slots[slot].waiter(),
        }
    }

    /// Take one parked worker out of its sleep, if any is parked. A push with
    /// every worker of the band running pays one load and no syscall.
    ///
    /// Only a slot this call claims itself ends the scan. A slot another
    /// signaller has already claimed is a worker that is *going* to wake, but
    /// one whose next read of the queue may be ordered before this entry was
    /// published — the earlier signaller's entry is what it is bound to find.
    /// Counting it would spend this entry's one recruitment on a worker that
    /// owes nothing to this entry and leave a genuinely parked worker asleep
    /// beside it, which strands the entry: a worker that then blocks inside its
    /// callback never looks again.
    ///
    /// Each slot is read before it is claimed, so the slots of running workers
    /// stay shared instead of being taken exclusive one compare-exchange at a
    /// time. That is what keeps the scan flat: at four workers it costs 5.8 ns
    /// with nobody claimable and 9.4 ns to reach a sleeper in the last slot,
    /// against 29.3 and 28.8 ns when every slot is compare-exchanged, and the
    /// gap grows with the band's width. rt43 instead goes straight to a
    /// sleeper named by a `sleepers` bitmask, with a full scan behind it for
    /// the bits a stopped waker left naming nobody (`callback.c:535-573`); the
    /// hint cannot stand on its own, and carrying it measured worse than
    /// reading the slots — 25.1 ns to reach that same sleeper, because taking
    /// the bit is a second locked operation, and 29.1 ns on the no-claim scan
    /// it cannot shorten at all.
    pub(super) fn wake_one(&self) {
        if self.sleepers.load(Ordering::SeqCst) == 0 {
            return;
        }
        self.claim_one(|| self.now());
    }

    /// A requester's wake decision once its push has landed — see *Who wakes
    /// a worker* above. `inbox_stalled` is asked only of a push that joined a
    /// batch while exactly one worker will take it and another is parked, so
    /// a band with one worker never reads the clock.
    ///
    /// The in-callback mark is read Relaxed: it only decides whether a
    /// joining push adds a wake. A stale `true` spends one; a stale `false`
    /// trusts a worker that has just entered its callback. Neither touches
    /// the wake the batch's first push made.
    pub(super) fn recruit(&self, push: Push, inbox_stalled: impl FnOnce() -> bool) {
        self.recruit_at(push, inbox_stalled, || self.now());
    }

    /// [`Parking::recruit`] with the clock it reads, when it reads one.
    fn recruit_at(&self, push: Push, inbox_stalled: impl FnOnce() -> bool, now: impl Fn() -> u64) {
        if self.sleepers.load(Ordering::SeqCst) == 0 {
            return;
        }
        if push == Push::Joined {
            let (observers, claims, asleep) = self.observers();
            match observers {
                0 => {
                    // A claim lost to a race is a worker another signaller
                    // woke or one that woke by itself: the batch has its
                    // second worker either way.
                    if let Some(j) = asleep
                        && !fresh(claims[1], &now)
                    {
                        self.claim(j, &now);
                    }
                    return;
                }
                1 if inbox_stalled() => {}
                _ => return,
            }
        }
        self.claim_one(now);
    }

    /// The workers that will take a joined batch — out of their park and not
    /// inside a callback — counted up to two; the two latest claims on
    /// workers woken and not yet run, latest first and 0 for none; and the
    /// first worker asleep. Two woken workers are trusted exactly when the
    /// older of the two latest claims is [`fresh`].
    ///
    /// The scan only reads, because every push of a burst lands here until a
    /// worker runs: claiming through [`Parking::wake_one`]'s scan would
    /// re-unpark the woken workers on each of those pushes.
    fn observers(&self) -> (usize, [u64; 2], Option<usize>) {
        let (mut observers, mut claims, mut asleep) = (0, [0u64; 2], None);
        for (j, (slot, mark)) in self.slots.iter().zip(self.marks.iter()).enumerate() {
            match slot.peek() {
                Waiter::Running if !mark.in_callback.load(Ordering::Relaxed) => {
                    observers += 1;
                    if observers == 2 {
                        break;
                    }
                }
                Waiter::Running => {}
                Waiter::Woken => {
                    let at = mark.claimed_at.load(Ordering::Relaxed);
                    if at > claims[0] {
                        claims = [at, claims[0]];
                    } else if at > claims[1] {
                        claims[1] = at;
                    }
                }
                Waiter::Asleep => {
                    asleep.get_or_insert(j);
                }
            }
        }
        (observers, claims, asleep)
    }

    /// Claim one parked worker — the scan [`Parking::wake_one`] describes. A
    /// slot another signaller holds is signalled too and passed over.
    fn claim_one(&self, now: impl Fn() -> u64) {
        for (j, slot) in self.slots.iter().enumerate() {
            let signalled = match slot.peek() {
                Waiter::Running => continue,
                Waiter::Asleep => self.claim(j, &now),
                Waiter::Woken => slot.signal(),
            };
            if signalled == Signalled::Claimed {
                return;
            }
        }
    }

    /// Claim worker `j`'s slot, its claim time stamped first. Every claim
    /// [`Parking`] makes comes through here, which is what lets a requester
    /// age every woken worker it finds.
    fn claim(&self, j: usize, now: impl Fn() -> u64) -> Signalled {
        if self.marks.len() > 1 {
            self.marks[j].claimed_at.store(now(), Ordering::Relaxed);
        }
        self.slots[j].signal()
    }

    /// Wake every parked worker — the shutdown path, where each has to re-test
    /// its own exit condition.
    ///
    /// Upward, as every claim goes: `wake` wipes a claim on a worker leaving
    /// its park, and the claimed request is still found only because the
    /// workers above are woken after that.
    pub(super) fn wake_all(&self) {
        for slot in self.slots.iter() {
            slot.wake();
        }
    }
}

/// One worker's claim on its park slot — see [`Parking::waiter`].
pub(super) struct ParkSlot<'a> {
    sleepers: &'a AtomicUsize,
    waiter: EventWaiter<'a>,
}

impl ParkSlot<'_> {
    /// Park until `ready` holds, counted in `sleepers` for the whole sleep so
    /// a pusher's one-load fast path is only taken when nobody is there.
    ///
    /// `true` when a claim landed as the park ended, which leaves the caller
    /// owing the band a wake — see *Who wakes a worker* on [`Parking`].
    #[must_use]
    pub(super) fn park_until(&self, ready: impl FnMut() -> bool) -> bool {
        self.sleepers.fetch_add(1, Ordering::SeqCst);
        let claimed = self.waiter.wait_until_claimed(ready);
        self.sleepers.fetch_sub(1, Ordering::SeqCst);
        claimed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pop one entry and give its slot straight back — what a worker does over
    /// `RETURN_EVERY` entries, done one at a time so a test can speak about
    /// the ring after every pop.
    fn pop1<T>(q: &BandQueue<T>) -> Option<T> {
        q.pop_into::<true>(&mut q.returns(0), &mut ReadyCursor::new())
            .map(|p| p.value)
    }
    use std::sync::Arc;
    use std::sync::atomic::AtomicBool;

    /// The two states the emptiness test has to separate, and the transition
    /// back — `pop` on an empty queue must not consume the dummy that makes
    /// the next push valid.
    #[test]
    fn empty_and_non_empty_are_the_two_boundaries_of_is_empty() {
        let q = BandQueue::<u32>::new(4, 1);
        assert!(q.is_empty());
        assert_eq!(pop1(&q), None);
        assert!(q.is_empty());
        q.push_ring(7, |_| {}).unwrap();
        assert!(!q.is_empty());
        assert_eq!(pop1(&q), Some(7));
        assert!(q.is_empty());
        q.push_ring(8, |_| {}).unwrap();
        assert_eq!(pop1(&q), Some(8));
    }

    /// Requesters that find the run-queue supply empty together grow it once:
    /// the next chunk alone holds every one of them.
    #[test]
    fn requesters_meeting_an_empty_task_supply_grow_one_chunk() {
        const THREADS: usize = 8;
        for _ in 0..if cfg!(miri) { 1 } else { 50 } {
            let pool = Arc::new(Pool::<u32>::new(CHUNK0));
            while pool.pop(&pool.free_task).is_some() {}
            let published = || {
                pool.chunks
                    .iter()
                    .filter(|c| !c.load(Ordering::Relaxed).is_null())
                    .count()
            };
            let before = published();
            let start = Arc::new(std::sync::Barrier::new(THREADS));
            let threads: Vec<_> = (0..THREADS)
                .map(|_| {
                    let (pool, start) = (Arc::clone(&pool), Arc::clone(&start));
                    std::thread::spawn(move || {
                        start.wait();
                        pool.alloc_task().unwrap()
                    })
                })
                .collect();
            for t in threads {
                t.join().unwrap();
            }
            assert_eq!(published(), before + 1);
        }
    }

    /// `CHUNK0` is the first chunk boundary and every later one doubles, so a
    /// ring of this many slots spans several of them. The index arithmetic is
    /// what is on trial: a mislocated element shows up as a value that comes
    /// back in the wrong order or not at all.
    #[test]
    fn a_ring_spanning_several_chunks_keeps_its_order() {
        // Miri interprets every one of these, so it gets the smallest span
        // that still crosses several boundaries.
        let n = if cfg!(miri) { CHUNK0 * 3 } else { CHUNK0 * 40 };
        let q = BandQueue::<usize>::new(n, 1);
        for i in 0..n {
            q.push_ring(i, |_| {}).unwrap();
        }
        for i in 0..n {
            assert_eq!(pop1(&q), Some(i), "entry {i} came back out of order");
        }
        assert!(q.is_empty());
    }

    /// A ring opened behind run-queue entries holds exactly its slots, at
    /// either side of a chunk boundary, and no node changes supply later.
    #[test]
    fn a_ring_opened_late_holds_exactly_its_slots() {
        let c = CHUNK0;
        for capacity in [1, c - 1, c, c + 1, c * 3] {
            for early in [0, 1, c - 1, c] {
                let q = BandQueue::<usize>::new(0, 1);
                assert!(q.push_ring(0, |_| {}).is_err(), "a ring before it is open");
                (0..early).for_each(|i| q.push_task(i, |_| {}).unwrap());
                q.open(capacity, 1);
                assert_eq!(q.capacity(), capacity);
                let mut from = 0;
                for round in 0..3 {
                    let end = early + capacity;
                    for i in early..end {
                        let taken = q.push_ring(i, |_| {}).is_ok();
                        assert!(taken, "{i}: {capacity} behind {early}, round {round}");
                    }
                    assert!(
                        q.push_ring(end, |_| {}).is_err(),
                        "{capacity} behind {early}"
                    );
                    (from..end).for_each(|i| assert_eq!(pop1(&q), Some(i)));
                    assert!(q.is_empty());
                    from = early;
                }
            }
        }
    }

    /// An arena sized well below the traffic recycles every node many
    /// times over, which is the only way the `(index, tag)` packing is
    /// exercised: a tag that failed to move would show up here as a lost or
    /// duplicated entry.
    #[test]
    fn nodes_survive_being_recycled() {
        let q = BandQueue::<usize>::new(2, 1);
        let rounds = if cfg!(miri) { 40usize } else { 2000 };
        for round in 0..rounds {
            q.push_ring(round, |_| {}).unwrap();
            q.push_ring(round + 1_000_000, |_| {}).unwrap();
            assert_eq!(pop1(&q), Some(round));
            assert_eq!(pop1(&q), Some(round + 1_000_000));
        }
        assert!(q.is_empty());
    }

    /// Four producers against four consumers: every entry is delivered
    /// exactly once. Order is not asserted here — above one
    /// worker a batch can be published onto the previous batch's remainder,
    /// which is the band's documented order at that worker count.
    #[test]
    fn every_entry_is_delivered_exactly_once_under_many_consumers() {
        const PRODUCERS: usize = 4;
        let per: usize = if cfg!(miri) { 60 } else { 5_000 };
        const CONSUMERS: usize = 4;
        let q = Arc::new(BandQueue::<(usize, usize)>::new(PRODUCERS * per, CONSUMERS));
        let taken = Arc::new(std::sync::Mutex::new(vec![Vec::new(); PRODUCERS]));
        let done = Arc::new(AtomicBool::new(false));
        let finished = Arc::new(AtomicUsize::new(0));

        std::thread::scope(|s| {
            for p in 0..PRODUCERS {
                let q = Arc::clone(&q);
                let finished = Arc::clone(&finished);
                s.spawn(move || {
                    for i in 0..per {
                        q.push_ring((p, i), |_| {}).unwrap();
                    }
                    finished.fetch_add(1, Ordering::SeqCst);
                });
            }
            for c in 0..CONSUMERS {
                let q = Arc::clone(&q);
                let taken = Arc::clone(&taken);
                let done = Arc::clone(&done);
                s.spawn(move || {
                    let mut mine = vec![Vec::new(); PRODUCERS];
                    let mut returns = q.returns(c);
                    let mut at = ReadyCursor::new();
                    loop {
                        match q.pop_into::<true>(&mut returns, &mut at).map(|p| p.value) {
                            Some((p, i)) => mine[p].push(i),
                            None => {
                                if done.load(Ordering::SeqCst) {
                                    break;
                                }
                                std::thread::yield_now();
                            }
                        }
                    }
                    let mut all = taken.lock().unwrap();
                    for p in 0..PRODUCERS {
                        all[p].extend_from_slice(&mine[p]);
                    }
                });
            }
            // Consumers may leave only once no producer can push again and
            // the queue has drained — an empty queue on its own means
            // nothing while a producer is still running.
            s.spawn({
                let q = Arc::clone(&q);
                let done = Arc::clone(&done);
                let finished = Arc::clone(&finished);
                move || {
                    while finished.load(Ordering::SeqCst) < PRODUCERS || !q.is_empty() {
                        std::thread::yield_now();
                    }
                    done.store(true, Ordering::SeqCst);
                }
            });
        });

        let all = taken.lock().unwrap();
        for p in 0..PRODUCERS {
            let mut got = all[p].clone();
            got.sort_unstable();
            assert_eq!(got.len(), per, "producer {p} lost or duplicated entries");
            assert!(
                got.iter().copied().eq(0..per),
                "producer {p} entries are not the set it pushed"
            );
        }
    }

    /// A queue dropped with entries still in it owns those values — the band
    /// relies on that to finalize the task entries left over at shutdown.
    #[test]
    fn dropping_the_queue_drops_the_entries_still_in_it() {
        let live = Arc::new(());
        {
            let q = BandQueue::<Arc<()>>::new(5, 1);
            for _ in 0..5 {
                q.push_ring(Arc::clone(&live), |_| {}).unwrap();
            }
            assert_eq!(Arc::strong_count(&live), 6);
            assert!(pop1(&q).is_some());
            assert_eq!(Arc::strong_count(&live), 5);
        }
        assert_eq!(
            Arc::strong_count(&live),
            1,
            "entries still queued were leaked rather than dropped"
        );
    }

    /// The two sides of the sleep decision, at the boundary that matters: a
    /// condition already true must not park at all, and a condition made true
    /// after the worker has decided to sleep must still reach it — including
    /// when the waker gets there before the announcement, which is the window
    /// a plain flag would lose.
    #[test]
    fn park_until_returns_on_a_condition_already_true_and_on_a_later_one() {
        let parking = Arc::new(Parking::new(1));
        let gate = Arc::new(AtomicBool::new(true));
        let go = Arc::new(AtomicBool::new(false));
        let announced = Arc::new(AtomicBool::new(false));
        let woke = Arc::new(AtomicBool::new(false));

        std::thread::scope(|s| {
            let (p, gate, go2, announced2, woke2) = (
                Arc::clone(&parking),
                Arc::clone(&gate),
                Arc::clone(&go),
                Arc::clone(&announced),
                Arc::clone(&woke),
            );
            s.spawn(move || {
                let parked = p.waiter(0);
                // Already true: returns without ever parking.
                let _ = parked.park_until(|| gate.load(Ordering::SeqCst));
                announced2.store(true, Ordering::SeqCst);
                // False until the main thread flips it.
                let _ = parked.park_until(|| go2.load(Ordering::SeqCst));
                woke2.store(true, Ordering::SeqCst);
            });
            while !announced.load(Ordering::SeqCst) {
                std::thread::yield_now();
            }
            go.store(true, Ordering::SeqCst);
            parking.wake_one();
        });

        assert!(
            woke.load(Ordering::SeqCst),
            "the worker never left its park"
        );
    }

    /// The chain size's one boundary: a single worker returns each node as it
    /// dequeues it, and a wider band's workers chain C's `CB_FREE_EVERY`.
    #[test]
    fn a_worker_chains_nothing_alone() {
        assert_eq!(return_batch(1), 1, "nothing to amortize alone");
        assert_eq!(return_batch(0), 1, "a band with no worker, likewise");
        assert_eq!(return_batch(2), RETURN_EVERY);
    }

    /// The nodes a worker has run and still holds are free to a requester that
    /// finds the ring supply empty, so the band refuses only with all
    /// `capacity` entries waiting, however many slots a worker blocked inside
    /// a callback holds. The worker's own flush then finds its chain taken and
    /// gives none of it back a second time.
    #[test]
    fn a_requester_takes_back_the_nodes_a_worker_holds() {
        const CAP: usize = 64;
        let q = BandQueue::<usize>::new(CAP, 2);
        let mut worker = q.returns(0);
        let mut at = ReadyCursor::new();
        for v in 0..CAP {
            q.push_ring(v, |_| {}).unwrap();
        }
        for v in 0..3 {
            let p = q.pop_into::<true>(&mut worker, &mut at).unwrap();
            assert_eq!(p.value, v);
        }
        assert_eq!(q.ring_used(), CAP, "the worker holds the three it ran");

        assert_eq!(
            q.push_ring(CAP, |_| {}).map_err(|r| r.value),
            Ok(CAP - 2),
            "refused with three slots held by a worker"
        );
        assert_eq!(q.push_ring(CAP + 1, |_| {}).ok(), Some(CAP - 1));
        assert_eq!(q.push_ring(CAP + 2, |_| {}).ok(), Some(CAP));
        assert_eq!(
            q.push_ring(CAP + 3, |_| {}).map_err(|r| r.value),
            Err(CAP + 3),
            "the band took a request with all its entries waiting"
        );

        worker.flush();
        assert_eq!(q.ring_used(), CAP, "the taken chain went back twice");
        let mut left = 0;
        while q.pop_into::<true>(&mut worker, &mut at).is_some() {
            left += 1;
        }
        worker.flush();
        assert_eq!(left, CAP);
        assert_eq!(q.ring_used(), 0, "every slot is back");
    }

    /// A wake must come out of a worker's sleep, not out of a claim another
    /// signaller already holds: the claimed worker's next read of the queue
    /// can be ordered before this entry was published, so crediting it leaves
    /// this entry with no observer and a parked worker beside it.
    #[test]
    fn a_wake_passes_over_a_slot_another_signaller_has_already_claimed() {
        let parking = Parking::new(2);
        // Both workers parked — the count a requester reads.
        parking.slots[0].announce_for_test();
        parking.slots[1].announce_for_test();
        parking.sleepers.store(2, Ordering::SeqCst);

        // One signaller claims the first slot and is stopped before its
        // `unpark`.
        assert_eq!(parking.slots[0].signal(), Signalled::Claimed);

        parking.wake_one();
        assert_eq!(
            parking.slots[1].signal(),
            Signalled::Pending,
            "the wake stopped at a claim it did not make and left the second \
             worker asleep"
        );
    }

    /// Only the linking CAS can say whether a push began its batch: the
    /// second of two pushes joins a batch no worker has taken yet, and a push
    /// that lands after a worker's take-all begins one of its own. Run-queue
    /// entries share the inbox, so they share the answer.
    #[test]
    fn the_linking_cas_says_whether_a_push_began_its_batch() {
        let q = BandQueue::<u32>::new(4, 1);
        let mut seen = Vec::new();

        q.push_ring(1, |p| seen.push(p)).unwrap();
        q.push_ring(2, |p| seen.push(p)).unwrap();
        assert_eq!(seen, [Push::Began, Push::Joined], "into a fresh band");

        assert_eq!(pop1(&q), Some(1), "one pop takes the whole inbox");
        seen.clear();
        q.push_ring(3, |p| seen.push(p)).unwrap();
        q.push_task(4, |p| seen.push(p)).unwrap();
        assert_eq!(
            seen,
            [Push::Began, Push::Joined],
            "a worker holds the last batch, so the next push begins one"
        );
    }

    /// A band of `of` workers with the last `parked` of them parked, as the
    /// requester reads it.
    fn band(of: usize, parked: usize) -> Parking {
        let parking = Parking::new(of);
        for slot in parking.slots.iter().skip(of - parked) {
            slot.announce_for_test();
        }
        parking.sleepers.store(parked, Ordering::SeqCst);
        parking
    }

    /// Parked workers no wake has reached.
    fn asleep(parking: &Parking) -> usize {
        parking
            .slots
            .iter()
            .filter(|s| s.announced_for_test())
            .count()
    }

    /// The requester's rule over every boundary of who will take a batch: a
    /// push that begins one wakes a sleeper whoever runs; one that joins a
    /// batch wakes a spare when no worker out of its park is outside a
    /// callback, asks the clock when one is, and trusts two. The clock is
    /// asked of the one-observer case alone.
    #[test]
    fn a_joining_push_wakes_a_spare_unless_it_sees_workers_running() {
        let asked = std::cell::Cell::new(0);
        let stalled = |answer| {
            asked.set(asked.get() + 1);
            answer
        };

        let p = band(3, 1);
        p.recruit(Push::Began, || stalled(false));
        assert_eq!(asleep(&p), 0, "a batch's first push wakes a sleeper");

        band(3, 0).recruit(Push::Joined, || stalled(true));
        assert_eq!(asked.get(), 0, "nobody parked, nothing to decide");

        // A clock that stands still: every claim below is fresh.
        let t = || 1000;
        let p = band(3, 3);
        p.recruit_at(Push::Began, || stalled(false), t);
        p.recruit_at(Push::Joined, || stalled(false), t);
        assert_eq!(
            asleep(&p),
            1,
            "the wakee has not run, so a spare is woken beside it"
        );
        p.recruit_at(Push::Joined, || stalled(false), t);
        assert_eq!(asleep(&p), 1, "two woken are trusted");
        assert_eq!(asked.get(), 0, "and no clock was read for either");

        let p = band(3, 2);
        p.recruit(Push::Joined, || stalled(false));
        assert_eq!(asleep(&p), 2, "one running and the inbox moving");
        p.recruit(Push::Joined, || stalled(true));
        assert_eq!(asleep(&p), 1, "one running and the inbox stalled");
        assert_eq!(asked.get(), 2);

        let p = band(3, 1);
        p.recruit(Push::Joined, || stalled(true));
        assert_eq!(asleep(&p), 1, "two running are trusted");
        assert_eq!(asked.get(), 2, "without a clock read");

        let p = band(4, 2);
        p.in_callback(0, true);
        p.in_callback(1, true);
        p.recruit_at(Push::Began, || stalled(false), t);
        p.recruit_at(Push::Joined, || stalled(false), t);
        assert_eq!(
            asleep(&p),
            0,
            "two inside callbacks will not take the batch, so a spare is woken"
        );
        assert_eq!(asked.get(), 2, "and no clock was read for it");

        let p = band(3, 1);
        p.in_callback(0, true);
        p.recruit(Push::Joined, || stalled(true));
        assert_eq!(
            asleep(&p),
            0,
            "one inside a callback leaves one to take it, on the clock"
        );
        assert_eq!(asked.get(), 3);

        let p = band(3, 1);
        p.in_callback(0, true);
        p.in_callback(0, false);
        p.recruit(Push::Joined, || stalled(true));
        assert_eq!(
            asleep(&p),
            1,
            "a worker out of its callback is trusted again"
        );
        assert_eq!(asked.get(), 3);
    }

    /// A woken worker counts toward the two a joining push trusts only for
    /// `STALE_US` after its claim; past that it is held off its CPU, and a
    /// spare is woken beside it. One case per boundary: a microsecond short of
    /// the interval, at it, and one fresh claim beside stale ones.
    #[test]
    fn a_wake_up_stops_counting_once_it_is_the_stale_interval_old() {
        let t0 = 1001;
        let p = band(4, 4);
        p.recruit_at(Push::Began, || false, || t0);
        p.recruit_at(Push::Joined, || false, || t0);
        assert_eq!(asleep(&p), 2, "a lone wake-up gets a second beside it");

        p.recruit_at(Push::Joined, || false, || t0 + STALE_US - 1);
        assert_eq!(asleep(&p), 2, "two wake-ups under the interval are trusted");

        p.recruit_at(Push::Joined, || false, || t0 + STALE_US);
        assert_eq!(
            asleep(&p),
            1,
            "two wake-ups the interval old are held off their CPUs"
        );

        p.recruit_at(Push::Joined, || false, || t0 + STALE_US);
        assert_eq!(
            asleep(&p),
            0,
            "one fresh wake-up beside stale ones gets a second"
        );
    }

    /// The stall clock's boundaries: the first request to ask starts it, one
    /// asking a microsecond short of the interval is answered no and one at
    /// it yes, the yes restarts the interval, and the take that moves the
    /// batch stops it.
    #[test]
    fn a_batch_is_stalled_once_it_waits_the_interval_after_the_first_ask() {
        let q = BandQueue::<u32>::new(4, 1);
        q.push_ring(1, |_| {}).unwrap();
        q.push_ring(2, |_| {}).unwrap();

        let t0 = 1000;
        assert!(
            !q.inbox_stalled_at(t0),
            "the first ask only starts the clock"
        );
        assert!(!q.inbox_stalled_at(t0 + STALE_US - 1));
        assert!(
            q.inbox_stalled_at(t0 + STALE_US),
            "the batch waited the interval"
        );
        let t1 = t0 + STALE_US;
        assert!(
            !q.inbox_stalled_at(t1 + STALE_US - 1),
            "the yes restarts the interval"
        );
        assert!(q.inbox_stalled_at(t1 + STALE_US));

        assert_eq!(pop1(&q), Some(1));
        assert!(
            !q.inbox_stalled_at(t1 + 10 * STALE_US),
            "the take stopped the clock, so this ask starts it again"
        );
    }

    /// `wake_one` with nobody parked is a load and nothing else — the
    /// property the band's per-push wake-up depends on for its cost.
    #[test]
    fn waking_a_band_with_no_sleeper_is_a_no_op() {
        let parking = Parking::new(2);
        parking.wake_one();
        parking.wake_all();
        let _parked = parking.waiter(0);
        parking.wake_one();
    }

    /// Submission order at one worker, the band's default. Pushes land while
    /// earlier entries are still in `ready`, so the queue refills several
    /// times and the batch boundaries fall at varying depths — the boundary a
    /// stack would reorder entries at if a refill published onto a `ready`
    /// that was not empty.
    #[test]
    fn entries_leave_in_submission_order_across_batches() {
        let q = BandQueue::<usize>::new(2_000, 1);
        let mut pushed = 0usize;
        let mut popped = 0usize;
        for round in 0..200usize {
            for _ in 0..=(round % 5) {
                q.push_ring(pushed, |_| {}).unwrap();
                pushed += 1;
            }
            for _ in 0..=(round % 3) {
                if popped == pushed {
                    break;
                }
                assert_eq!(pop1(&q), Some(popped), "entry {popped} left out of turn");
                popped += 1;
            }
        }
        while popped < pushed {
            assert_eq!(pop1(&q), Some(popped));
            popped += 1;
        }
        assert!(q.is_empty());
    }

    /// The invariant the band's bound rests on: a ring entry exists only if a
    /// ring slot was free, and the supply is exactly `capacity` slots. The
    /// run-queue supply is a different list, so a full ring does not refuse a
    /// run-queue entry — and a slot returns to the ring the moment its entry
    /// is consumed, not when the band next looks at a counter.
    #[test]
    fn the_ring_supply_is_the_bound_and_a_task_entry_sits_outside_it() {
        let q = BandQueue::<usize>::new(3, 1);
        for v in 0..3 {
            q.push_ring(v, |_| {}).unwrap();
        }
        assert_eq!(
            q.push_ring(99, |_| {}).map_err(|r| r.value),
            Err(99),
            "a fourth entry fit a ring of three"
        );
        q.push_task(7, |_| {}).unwrap();
        assert_eq!(pop1(&q), Some(0));
        q.push_ring(100, |_| {}).unwrap();
        assert_eq!(pop1(&q), Some(1));
        assert_eq!(pop1(&q), Some(2));
        assert_eq!(pop1(&q), Some(7));
        assert_eq!(pop1(&q), Some(100));
        assert!(q.is_empty());
    }

    /// The other side of the refill boundary: a batch published onto a `ready`
    /// that still holds the previous batch's remainder. Reachable only above
    /// one worker, so it is driven here by calling `refill` directly. Nothing
    /// may be lost or duplicated, and the order is the documented one — the
    /// newer batch ahead of the older batch's tail.
    #[test]
    fn a_batch_published_onto_a_non_empty_ready_keeps_every_entry() {
        let q = BandQueue::<usize>::new(8, 1);
        for v in 0..3 {
            q.push_ring(v, |_| {}).unwrap();
        }
        // Refills, hands back the oldest and leaves 1 and 2 in `ready`.
        assert_eq!(pop1(&q), Some(0));
        for v in 3..6 {
            q.push_ring(v, |_| {}).unwrap();
        }
        assert_eq!(
            q.refill::<true>(&mut q.returns(0), &mut ReadyCursor::new())
                .map(|p| p.value),
            Some(3),
            "the second batch's oldest entry"
        );
        assert_eq!(pop1(&q), Some(4));
        assert_eq!(pop1(&q), Some(5));
        assert_eq!(pop1(&q), Some(1));
        assert_eq!(pop1(&q), Some(2));
        assert!(q.is_empty());
        assert_eq!(pop1(&q), None);
    }

    /// **Invariant:** a cursor is a comparison value for the next CAS, never a
    /// statement about the band.
    ///
    /// The second half is the boundary that matters: a cursor that has seen
    /// the root empty must read it again, because reporting the band empty
    /// here is how a worker would park beside queued work. Every other test
    /// in this module pops with a fresh cursor, so nothing else carries one
    /// across pops at all.
    #[test]
    fn a_carried_cursor_pops_a_batch_and_still_re_reads_an_empty_root() {
        let q = BandQueue::<usize>::new(8, 1);
        let mut returns = q.returns(0);
        let mut at = ReadyCursor::new();
        for v in 0..3 {
            q.push_ring(v, |_| {}).unwrap();
        }
        for expect in 0..3 {
            let p = q.pop_into::<true>(&mut returns, &mut at).unwrap();
            assert_eq!(p.value, expect, "submission order off one cursor");
        }
        assert!(q.pop_into::<true>(&mut returns, &mut at).is_none());

        q.push_ring(10, |_| {}).unwrap();
        let p = q.pop_into::<true>(&mut returns, &mut at).unwrap();
        assert_eq!(p.value, 10, "an empty cursor is not an empty band");
    }

    /// A cursor another worker has made stale costs its owner one failed CAS
    /// and nothing else — no entry lost, none run twice, order kept.
    #[test]
    fn a_cursor_another_worker_made_stale_takes_the_real_head() {
        let q = BandQueue::<usize>::new(8, 2);
        let mut mine = q.returns(0);
        let mut at = ReadyCursor::new();
        for v in 0..3 {
            q.push_ring(v, |_| {}).unwrap();
        }
        // Leaves 1 and 2 on `ready`, and this cursor holding that root.
        assert_eq!(q.pop_into::<true>(&mut mine, &mut at).unwrap().value, 0);

        // Another worker takes the next batch and publishes its remainder,
        // which bumps the root's tag past the one this cursor holds.
        for v in 10..12 {
            q.push_ring(v, |_| {}).unwrap();
        }
        let mut theirs = q.returns(1);
        let mut theirs_at = ReadyCursor::new();
        assert_eq!(
            q.refill::<true>(&mut theirs, &mut theirs_at).unwrap().value,
            10
        );

        for expect in [11, 1, 2] {
            assert_eq!(
                q.pop_into::<true>(&mut mine, &mut at).unwrap().value,
                expect
            );
        }
        assert!(q.pop_into::<true>(&mut mine, &mut at).is_none());
    }

    /// **Invariant:** `Popped::more` is true exactly when the pop's own CAS
    /// left an entry on `ready`.
    ///
    /// One case per boundary rather than one per story, and the fourth is the
    /// one that matters: a pop that empties `ready` while the inbox holds a
    /// batch reports no more work, which a fresh read of both roots would call
    /// non-empty. That is deliberate — the batch in the inbox has a worker
    /// owed to it by its own first push — and it is the whole difference
    /// between this and the two root loads it replaced.
    #[test]
    fn more_is_the_entry_the_pop_left_on_ready_and_nothing_else() {
        let q = BandQueue::<usize>::new(8, 1);

        // A one-entry batch: the refill publishes nothing.
        q.push_ring(10, |_| {}).unwrap();
        let p = q
            .pop_into::<true>(&mut q.returns(0), &mut ReadyCursor::new())
            .unwrap();
        assert_eq!((p.value, p.more), (10, false));

        // A three-entry batch: the refill publishes two.
        for v in 20..23 {
            q.push_ring(v, |_| {}).unwrap();
        }
        let p = q
            .pop_into::<true>(&mut q.returns(0), &mut ReadyCursor::new())
            .unwrap();
        assert_eq!((p.value, p.more), (20, true), "two left on ready");
        let p = q
            .pop_into::<true>(&mut q.returns(0), &mut ReadyCursor::new())
            .unwrap();
        assert_eq!((p.value, p.more), (21, true), "one left on ready");

        // The last of the batch, with a fresh batch sitting in the inbox.
        q.push_ring(30, |_| {}).unwrap();
        let p = q
            .pop_into::<true>(&mut q.returns(0), &mut ReadyCursor::new())
            .unwrap();
        assert_eq!(
            (p.value, p.more),
            (22, false),
            "the inbox batch is its own first push's to answer for"
        );
        assert!(!q.is_empty(), "and it really is still queued");
        assert_eq!(pop1(&q), Some(30));
        assert_eq!(pop1(&q), None);
    }

    /// No field of the enclosing band can be placed in `Parking`'s extent,
    /// which is what the 128-byte alignment buys — where `sleepers` sits
    /// inside that extent does not matter, since the whole block is the park
    /// state's, and the band's ring counter cannot land there wherever it is
    /// declared. Asserted rather than commented, because an attribute is easy
    /// to drop and nothing else makes alignment visible.
    #[test]
    fn the_park_counter_keeps_a_cache_line_to_itself() {
        assert!(
            std::mem::align_of::<Parking>() >= 128,
            "Parking lost its cache-line alignment"
        );
        assert_eq!(
            std::mem::size_of::<Parking>() % 128,
            0,
            "Parking no longer occupies whole cache-line blocks"
        );
    }
}
