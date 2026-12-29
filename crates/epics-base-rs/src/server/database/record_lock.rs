//! Database-level record locking — the Rust counterpart of the
//! C-EPICS `dbScanLock` / `dbScanLockMany` machinery and pvxs's
//! `ioc::DBManyLock` / `ioc::DBManyLocker`.
//!
//! C EPICS / pvxs background
//! -------------------------
//! Every `dbPutField` / `dbProcess` in C EPICS takes the mutex of the
//! target record's *lock set* via `dbScanLock(precord)`: `dbLock.c:187`
//! reads `precord->lset`, and `:192`/`:196` resolve it to that record's
//! current `lockSet` and lock the single `ls->lock` that `makeSet` gave
//! the set (`:86`). There is no `dbCommon::lock` member, and
//! `precord->mlok` is a different mutex — `dbEvent.c:123-124`'s
//! `LOCKREC`/`UNLOCKREC` over the record's event list, created at
//! `iocInit.c:516` (the review's `R7.0.10` pin; this machine's checkout
//! carries one extra line at `:188`, so the same statement reads `:517`
//! against the working tree). A multi-record transaction — a QSRV *atomic group*
//! operation, or a pvalink *atomic* scan-on-update set — must apply,
//! read or scan several records as one indivisible unit, so pvxs
//! builds a `DBManyLock` over every member record and holds a
//! `DBManyLocker` across the whole member loop:
//!
//! * `epics-base/modules/database/src/ioc/db/dbLock.c:349` —
//!   `dbLockerAlloc` builds a locker over a fixed record set.
//! * `epics-base/modules/database/src/ioc/db/dbLock.c:384` —
//!   `dbScanLockMany` sorts the lock sets and acquires every one,
//!   skipping duplicates.
//! * `pvxs/ioc/groupconfigprocessor.cpp:1165` `initialiseDbLocker` /
//!   `pvxs/ioc/groupsource.cpp:492,621` — atomic group GET/PUT.
//! * `pvxs/ioc/pvalink_channel.cpp:409,423` — `DBManyLock` /
//!   `DBManyLocker` over the atomic pvalink scan-target records.
//!
//! `DBManyLock` locks the member records in a deadlock-free canonical
//! order (`dbLock.c` sorts the lock set), and because those are the
//! *same* mutexes a plain `dbPutField` takes, a direct CA/PVA write
//! to a backing member record cannot interleave with the transaction.
//!
//! Rust port
//! ---------
//! `epics-base-rs` stores each record in a `RecordCell`, and the ONLY lock
//! over its data is the record's lock set: `RecordCell::read` / `write` take
//! the set (recursively, as `dbScanLock` does) and hand out a `RefCell`-style
//! borrow that panics on same-thread aliasing. There is no second lock on the
//! data — the `parking_lot::RwLock<RecordInstance>` an earlier port kept
//! under the set cost a second acquisition on every field access and could
//! wedge a thread that re-entered it while the set already serialised the
//! access.
//!
//! This module is C's **lock sets**: one mutex per connected component of
//! the DB-link graph, with the record-to-set map C keeps in
//! `dbCommon::lset`. That cell is [`LockRecord`], and a record is born with
//! one pointing at the **bootstrap set** ([`bootstrap_set`], id 0, never on
//! the active or free list) — C's null `lset` made lockable — until the
//! registry adopts the cell at registration ([`Registry::adopt`]). Which set
//! that is depends on the database's [`Partition`].
//!
//! **Rule C — every partition a thread can see is closed under DB links.** A
//! thread processing a record takes its links' targets under the set it
//! holds, so two linked records behind different sets are an AB-BA with a
//! chain running the other way, or with a mover that takes the two in id
//! order. One set for the whole database is closed, and so are the connected
//! components; [`PvDatabase::build_lock_sets`] replaces the one by the others
//! in a single step. A database that owes no `iocInit` has no such step ahead
//! and may be served for good as it is, so there no record waits for another:
//! each has a set of its own, and the rule does not hold.
//!
//! * A plain CA/PVA write (`put_record_field_from_ca`, `put_pv`,
//!   `process_record`) takes the target record's set for the duration of the
//!   write via [`PvDatabase::lock_record`] — `dbScanLock`.
//! * A multi-record transaction — the QSRV atomic group PUT/GET and the
//!   pvalink atomic scan-on-update epoch — takes every set its members are
//!   behind, up front and in set-id order, via [`PvDatabase::lock_records`] —
//!   `dbScanLockMany`, including its skip of the duplicates that appear when
//!   several members share one set.
//!
//! Because every path resolves through the same registry, a direct
//! backing-record write blocks until the transaction owning that record
//! finishes, a QSRV atomic group PUT and a pvalink atomic scan can never
//! interleave on a shared record, and — this is what the per-record gate could
//! not do — two records a link joins are serialised against each other exactly
//! as C serialises them.
//!
//! **Rule R — a cell moves only under its set.** A [`LockRecord`] is
//! re-pointed at another set only by a thread holding the set it currently
//! points at (see [`Registry::place`]), which is what makes `set(); acquire;
//! re-check set()` in [`LockRecord::acquire`] a stable hold: once the set is
//! held, the record cannot leave it. Movers take the sets first — in id
//! order through [`hold_sorted`] — and the registry mutex under them, and
//! re-verify [`Registry::revision`] before moving anything.
//!
//! A link-field put takes both ends up front — the record and the local
//! target its new text names — as C's `dbPutFieldLink` does through
//! `dbScanLockMany`, and the relink runs inside that window
//! ([`RelinkScope::LinkEdit`]).
//!
//! **Rule M — a name resolves to a record only behind the set the record is
//! processed under.** A record or an alias that appears, or a record that
//! goes, after `iocInit` changes what links anywhere in the database reach,
//! so it is published, removed and its sets re-derived under every set, taken
//! with nothing held on entry ([`MembershipHold`]). A thread that follows a
//! link under a set it holds then never meets a record behind another one,
//! which it would have to take out of id order.
//!
//! ### How a set is built, and what still is not
//!
//! One `lockSet` carries a single `epicsMutexId lock` and an `ELLLIST
//! lockRecordList` of the records behind it (`dbLockPvt.h:29-44`, the list at
//! `:31`, the mutex at `:32`), and `dbCommon.LSET` is a `lockRecord *` pointing
//! into that set (`:48`, `:53-70`). Membership is not static: creating a DB
//! link merges the two records' sets (`dbDbLink.c:110` and `:124`, both
//! `dbLockSetMerge`) and removing one splits them again (`:141`
//! `dbLockSetSplit`), so a record and everything its links reach sit behind
//! ONE mutex.
//!
//! [`PvDatabase::build_lock_sets`] reproduces both halves of C's construction
//! in the order C performs them — `dbLockInitRecords` gives every record its
//! own set, then one merge per DB link (`iocInit.c:178-179`) — which is why
//! `dbLockShowLocked` reports `0` and `0` before `iocInit` and why the sets a
//! merge empties show up on the free list rather than vanishing. The steps
//! between are not published (Rule C).
//!
//! ### The runtime relink, and who owns it
//!
//! **Invariant.** The partition the registry holds MUST equal the connected
//! components of the DB-link graph over the records the database currently
//! has. No path may leave a link field written and the partition unchanged.
//!
//! **Owner.** [`PvDatabase::relink_lock_sets`], with
//! [`PvDatabase::join_lock_sets`] for a lock partner gained, is the only
//! mutator of the partition after [`PvDatabase::build_lock_sets`], and it is
//! private: nothing outside this module can call it. The only way for a link
//! write to reach it is to hold a [`LockSetEdit`], whose destructor calls
//! it — so a link-field write that does not relink is not something a
//! caller can forget to do, it is something they cannot express. Every exit
//! path of the write body (`?`, an early `return`, a panic unwind) drops
//! the token and relinks.
//!
//! **A link put is C's pair.** `dbPutFieldLink` splits the record's set from
//! the field's old target and then merges it with the new one
//! (`dbAccess.c:1170`, `:1208`; `dbDbLink.c:124`, `:141`), and that pair
//! decides more than the grouping: the split side's breadth-first order
//! (`dbLock.c:717-790`), which set `makeSet` hands it, and where the set a
//! merge empties lands on the free list are all in `dblsr`'s output. So a
//! [`RelinkScope::LinkEdit`] replays it ([`Registry::relink_field`]). The old
//! target is read from the field before the write, and the split walks the
//! live link text without the written field — the graph between C's two
//! calls.
//!
//! A change C has no verb for — a record added, removed or re-aliased after
//! `iocInit`, or a lock partner its device drops — re-derives the affected
//! component from the live link text and re-partitions it
//! ([`Registry::repartition`]). Its set ids follow C's rules: the component
//! holding the seed keeps its id, a component that splits off takes a set
//! from the free list as `makeSet` does, and the sets it empties go back on
//! the free list.
//!
//! `field_io.rs`'s `NotifyClaim` is unchanged by this: it closes dbNotify's
//! test-then-install window inside the critical section that tested the slot,
//! which is a stronger guarantee than the lock-set region it was standing in
//! for, not a substitute that lock sets now make unnecessary.
//!
//! What the gate *is* — a blocking priority-inheritance mutex
//! ----------------------------------------------------------
//! The gate is a [`crate::runtime::sync::PriorityInheritanceMutex`], the
//! same primitive L8a (`simple_pvs`) and L8b (one `scan_index` bucket)
//! already use, and [`PvDatabase::lock_record`] /
//! [`PvDatabase::lock_records`] are plain synchronous `fn`s returning RAII
//! guards. This is the parity shape rather than a Rust-side invention: the
//! `ls->lock` C's `dbScanLock` takes is a plain `epicsMutex` (`dbLock.c:86`),
//! and on
//! the RTEMS arm
//! base compiles the POSIX implementation
//! (`configure/toolchain.c:31-35` selects `OS_API = posix` for
//! `__RTEMS_MAJOR__ >= 5`; `os/RTEMS-posix/osdMutex.c:8` is one `#include
//! "../posix/osdMutex.c"`), whose `globalAttrInit`
//! (`os/posix/osdMutex.c:71-88`) builds every `epicsMutex` with
//! `PTHREAD_PRIO_INHERIT` — probing it once and silently degrading to
//! `PTHREAD_PRIO_NONE` if the target refuses. `PriorityInheritanceMutex` is
//! that same construction on that same API, including the probe.
//!
//! ### The band-ordered wait queue is gone, and why that is not a loss
//!
//! Until §5 step 4 this gate was an async lock, and between steps 2 and 5 it
//! was a hand-rolled `PriorityGate` whose waiters were parked in a
//! `BTreeMap` keyed by the waiter's declared EPICS band, highest band first,
//! FIFO among equals. That queue existed for exactly one reason: while the
//! gate was async, both ends of a contention pair were *tasks* parked on a
//! userspace queue the kernel could not see, so nothing but our own code
//! could order them. It was the async bridge, not the target design.
//!
//! With a blocking PI mutex the waiters are real threads blocked in
//! `pthread_mutex_lock`, so the *OS* orders the queue — by thread priority,
//! which on the RTEMS backend is the EPICS band the thread declared through
//! `enter_ioc_thread` — and additionally boosts a preempted low-band holder
//! to the highest waiting band. The band-ordered wake order is therefore
//! replaced by the kernel's PI wait order, which is strictly stronger: it is
//! what closes handoff §8.0 **gap 4** (priority inheritance), which no
//! userspace queue could close at all. `PriorityGate`, its `BTreeMap` wait
//! queue, `GateAcquire` and the `DECLARED_BAND` thread-local that fed it are
//! deleted with this flip.
//!
//! ### Where the ordering actually holds — [`crate::runtime::sync::is_pi_mutex_active`]
//!
//! Priority inheritance is a property of the *build and the target*, and the
//! function above is the single place that answers whether this process got
//! it:
//!
//! * **Linux and RTEMS** — PI, and the answer is a *probe* result rather than
//!   a `cfg!`, matching C's own degrade path (`os/posix/osdMutex.c:77-85`,
//!   reported by `epicsMutexShowAll` at `:199-205`).
//! * **every other target** — `parking_lot::Mutex`, which has **no** priority
//!   inheritance and no priority ordering; real-time scheduling is not
//!   applied there either.
//!
//! Two further conditions have to hold before the ordering is real, and
//! neither is this module's to enforce — the probe must have returned
//! `PTHREAD_PRIO_INHERIT`, and the contending threads must actually carry
//! distinct scheduling priorities, which requires `RtPolicy::AllowRealtime`
//! in [`crate::runtime::task`]. With the RT switch off, every thread is one
//! priority and PI has nothing to inherit.
//!
//! Acquisition order — MUST
//! ------------------------
//! Written down because every lock in the chain is now *blocking* and a
//! cycle would wedge a thread rather than a task. The order below is the
//! one the code actually takes, not an aspiration — it was derived by reading
//! every nesting site, and the bypass audit is in the commit that added it.
//!
//! > **A thread MUST acquire these in this order and MUST NOT acquire any of
//! > them while holding one that appears later:**
//! >
//! > 0. **L33** — `epics-bridge-rs`' `GroupPvDef::atomic_write_lock`, the
//! >    QSRV per-group atomic-PUT gate (`UnlistedPriorityInheritanceMutex`). Outside
//! >    this crate, and only the atomic group PUT takes it — see the L33
//! >    section below.
//! >    And `epics-ca-rs`' `Outbox` send lock, a CA circuit's: under it an
//! >    update's read check takes L1. Neither is taken under the other.
//! > 1. **L1** — the per-record advisory gate ([`PvDatabase::lock_record`] /
//! >    [`PvDatabase::lock_records`]), *this* module
//! >    (`PriorityInheritanceMutex`).
//! > 2. **L46** — `PvDatabaseInner::registration_mutex`
//! >    (`UnlistedPriorityInheritanceMutex`).
//! > 3. the lock of each `OpeningWatch`, held by a server while it looks up
//! >    what a channel is opened on, and by the end of a PV or record while
//! >    its name moves on.
//! > 4. the leaves, none of which is ever held while another lock is taken:
//! >    **L8a** `simple_pvs`, **L8b** one `scan_index` bucket (both
//! >    `PriorityInheritanceMutex`) and **L7** `ProcessVariable::subscribers`
//! >    (`SubscriberList`), the `Reader` of an `epics-ca-rs` `Outbox`
//! >    (woken when an answer drops, with its event queue closed under L1), plus
//! >    the `records` map and `aliases` (each a `RecursiveReadLock`, whose
//! >    readers never queue behind a waiting writer, so a reader under L1
//! >    cannot be wedged by a writer that is itself waiting for L1; and
//! >    whose readers never take L1 fresh under the guard, so a writer
//! >    under L1 — `remove_record` — cannot be wedged by a reader).
//! >    A record's data has no lock of its own: it is behind L1.
//! >
//! > Every rung is a blocking lock. There is no async lock left anywhere on
//! > the put/process path, which is what makes the order a MUST rather than a
//! > preference: a cycle wedges a thread.
//!
//! [`RecordLockRegistry`]'s own mutex (a `std::sync::Mutex`) is *not* a rung of
//! that order: it is a leaf taken UNDER the sets — a mover holds its region
//! first and consults or edits the registry inside — and no lock set is ever
//! acquired while it is held. A guard's release path deliberately does not
//! touch it — everything a release needs lives in the set's own cell. The
//! alias table is written under it in one place, [`MembershipHold::alias`]; no
//! alias-table guard is held while it is taken.
//!
//! **Owner/Gate:** [`PvDatabase::update_scan_index`]
//! and [`PvDatabase::hold_membership`] (which `add_loaded_record`,
//! `remove_record` and `add_alias` change the database through) are the
//! **only** production functions that take L46 from inside an L1-held
//! window. Both do it the same way: the record or
//! name is looked up, its set taken, the gate taken, and the entry
//! re-verified by `Arc::ptr_eq` under the gate, retrying if it changed. Every
//! other L46 holder (`add_pv`, `add_pv_with_hooks_full`, `remove_simple_pv`,
//! `remove_this_simple_pv`, `add_loaded_record` while it builds a record not
//! yet published, `add_breaktables`) is a registration
//! entry point reached from `.db` load, iocsh or the gateway, never from
//! inside a put/process cycle, and reads no record data under the gate
//! (`add_breaktables` drops it before installing its tables) — verified with
//! `rg` over those symbols in `field_io.rs`, `processing.rs`, `links.rs`,
//! `qsrv/group.rs` and `pvalink/integration.rs`, where every hit is inside a
//! `#[cfg(test)]` module. `LockSet::acquire` asserts the rule in debug
//! builds: a fresh L1 acquisition on a thread holding L46 panics naming both
//! ends. A further function that nests L46 under L1 follows the same shape, or
//! the order above stops being checkable by reading one function.
//!
//! The table orders the rungs against each other; it does not say what
//! happens when one rung is taken twice. For L46 that matters, because
//! `update_scan_index` takes L46 itself: **no caller may hold L46 when
//! reaching it.** `PriorityInheritanceMutex` is not reentrant, so a caller
//! that does parks on itself, and the symptom is a hung registration rather
//! than an error. Every L46 acquisition therefore goes through
//! [`PvDatabase::lock_registration`], which knows whether this thread already
//! holds the gate and panics naming both ends instead of parking. The rule is
//! C's too: `iterateRecords` (`iocInit.c:562-586`) walks an already-built
//! database in a separate pass, holding no registration lock.
//!
//! **L1 does NOT have that rule: it recurses, as C's does.** That is forced by
//! lock sets rather than chosen. Once a set spans every record a DB link
//! reaches, processing a record and then following its `FLNK` takes ONE mutex
//! under two different record names, so a non-reentrant L1 would wedge the
//! ordinary process path. C is under the same constraint and answers it the
//! same way: `epicsMutex` must be recursive — the header states the contract
//! in prose, not code, at `epicsMutex.h:16` "An epicsMutex may be claimed
//! recursively" and `:38` "MUST implement recursive locking" — and
//! `dbLock.c:224-234` counts the nesting under `LOCKSET_DEBUG`.
//!
//! `PriorityInheritanceMutex` is not reentrant, so the recursion is built here,
//! on top of it: each set records the thread inside it and how deep, the first
//! acquisition takes the mutex and the rest only raise the count, and the mutex
//! is released when the count returns to zero. The owner field is written only
//! by the owning thread, so a non-owner can never match it. What this replaced
//! — a thread-local held-name set that PANICKED on re-entry — was the right
//! guard while a gate was one record, and is exactly wrong once a gate is a
//! component: it would have fired on the first `FLNK`.
//!
//! `dbScanLockMany`'s own refusal (`cantProceed("dbScanLockMany(%p) already
//! locked.  Recursive locking not allowed")`, `dbLock.c:392-395`) is about
//! re-using ONE `dbLocker` object, not about a thread holding two. Every
//! [`PvDatabase::lock_records`] call builds its own, so there is nothing here
//! to refuse.
//!
//! ### The rule's teeth are structural, and now they cover L1 too
//!
//! Every guard in the list above is `!Send`. A `!Send` value held across an
//! `.await` makes the enclosing future `!Send`, which the compiler rejects at
//! every `tokio::spawn` / `runtime::task::spawn` site in this workspace — so
//! "no suspension point inside a gate window" is a build error rather than a
//! review convention. That is the structural guarantee holders H1–H9 were
//! staged to make reachable: each holder
//! was first rewritten so its gate-held region contained zero `.await`s, and
//! only then did the gate become a type that refuses to be held across one.
//!
//! `!Send`ness is deliberate on both arms of [`crate::runtime::sync::PriorityInheritanceMutex`],
//! and on the PI arm it is also a correctness requirement, not only a
//! lint: POSIX requires a mutex to be unlocked by the thread that locked it,
//! so a guard that could migrate between threads would call
//! `pthread_mutex_unlock` from a non-owner.
//!
//! The compiler only *reports* it at a spawn site, though, so the standing
//! check is a direct one — for every binding of a gate guard, read forward to
//! the end of its drop scope and find no `.await`:
//!
//! ```text
//! rg -n 'let (mut )?\w+ = .*\.(lock_record|lock_records|acquire_put_gate)\(' crates/
//! ```
//!
//! ### L33 — the QSRV atomic-PUT group lock, relative to L1
//!
//! `epics-bridge-rs`' `GroupPvDef::atomic_write_lock` (`qsrv/group_config.rs`)
//! is a group-vs-group serialization aid: it lives in a different crate and
//! has no nesting relationship with L46/L8a/L8b, but it *is* held across L1
//! and so occupies rung 0 of the order above. It is acquired in
//! `GroupChannel::put`'s atomic branch **before** [`PvDatabase::lock_records`]
//! — first so a conversion failure in the up-front value-conversion phase
//! aborts the whole atomic PUT before any member-record gate is even
//! requested, second so two atomic PUTs to the *same* group serialize before
//! either reaches L1 at all.
//!
//! It is a `PriorityInheritanceMutex`. It was a `tokio::sync::Mutex` for
//! exactly as long as L1 was async: its window contains `lock_records`, which
//! used to be a genuine suspension point, and a `!Send` guard across that
//! await would not compile at the connection-task spawn site. That window is
//! now the conversion phase, a synchronous `lock_records`, and a synchronous
//! member loop — zero `.await`s — so the reason to keep it async is gone.

// No RTEMS-EXEC-MODEL-ALLOW marker: this file's tests are all plain `#[test]`s
// now that the gate is a blocking lock (a contender has to be a real thread),
// so none of them needs a reactor and there is nothing to account for.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};
use std::sync::atomic::{
    AtomicBool, AtomicPtr, AtomicU8, AtomicU32, AtomicU64, AtomicUsize, Ordering,
};
use std::sync::{Arc, Weak};

use crate::server::record::RecordCell;
use crate::server::record::record_instance::{HeldMut, RecordRef};

use crate::runtime::sync::{
    CMutex, HandOverMutex, MutexInfo, PriorityInheritanceMutex, PriorityInheritanceMutexGuard,
    UnlistedPriorityInheritanceMutex, mutex_report,
};

use super::PvDatabase;
use super::link_put_queue::{LinkPutQueue, TargetsMove};
use crate::types::RecordName;

/// C's `lockSet` (`dbLockPvt.h:29-44`): the one mutex every member record
/// locks through, plus the bookkeeping the guards need without the registry.
///
/// The membership list is NOT here — a merge rewrites it, and it lives in
/// [`Registry`] behind the registry mutex. What a guard needs at release time
/// is here instead, so releasing never takes the registry lock: doing that
/// while holding the set would close a cycle against [`Registry::real_set_of`],
/// which takes the registry lock and then the set.
///
/// `repr(C)` in the order the compiler had chosen, with [`Self::trace`] last:
/// the scan walk prefetches only the fields before it, which a cycle reads.
#[repr(C)]
pub(super) struct LockSet {
    /// C's `lockSet::lock` (`dbLockPvt.h:32`) — the mutex `dbScanLock` takes.
    lock: HandOverMutex<PriorityInheritanceMutex<()>>,
    /// C's `lockSet::id` (`:33`). Assigned once by
    /// [`Registry::make_set`] and kept for the cell's whole life, free-list
    /// round trips included, exactly as C's is.
    id: u64,
    /// The address the process mutex list lists `lock` under, so
    /// [`mutex_rows_by_addr`] can hand back the row `epicsMutexShow` prints
    /// for this set and no other.
    mutex_addr: usize,
    /// The thread currently inside `lock`, or 0. Written only by that thread.
    owner: AtomicU64,
    /// How deep that thread's recursion is. C's `epicsMutex` is recursive by
    /// contract (`epicsMutex.h:16`, `:38`) and `dbLock.c:224-234` counts the
    /// same nesting under `LOCKSET_DEBUG`.
    depth: AtomicUsize,
    /// References ABOVE the one-per-member baseline. `dbScanLockMany` adds one
    /// per set for its locked list (`dbLock.c:404`) and `dbScanLock` does not
    /// — it drops its transient reference the moment it holds the mutex
    /// (`:220-222`) — which is why an idle set reports exactly as many refs as
    /// it has members, as the oracle capture in `iocsh`'s `dblsr` shows.
    many_holds: AtomicU32,
    /// [`Self::owed`] is not empty. Read by every fresh hold, so it shares
    /// `many_holds`' word: the fields before [`Self::trace`] stay one line.
    has_owed: AtomicBool,
    /// [`OWED_CALLBACKS`]: [`Self::callbacks`] is not empty; [`OWED_READS`]:
    /// [`Self::reads`] is not; [`KEPT_BY_PARK`]. One byte, so every outermost
    /// release reads them with the one load, in `has_owed`'s padding.
    release_owed: AtomicU8,
    /// The mutex guard of the current outermost hold, kept here rather than
    /// in that hold's [`SetGuard`] so that a frame which does not own the
    /// guard can still give the set up and take it back —
    /// [`PvDatabase::unheld`], C's `dbScanUnlock` from inside `dbBkpt`
    /// (`dbBkpt.c:795`). Touched only by the thread named in `owner`, under
    /// the mutex itself.
    held: std::cell::UnsafeCell<Option<PriorityInheritanceMutexGuard<'static, ()>>>,
    /// C's `lockSet::trace` (`dbLockPvt.h`): the record whose TPRO
    /// `dbProcess` is running under this set, as [`InFrame::trace_enter`]'s
    /// token, or 0. Written only under `lock`.
    trace: AtomicUsize,
    /// Records whose `cvt_dbaddr` a lock-free resolve found busy, or whose
    /// device a driver's callback left a value with ([`owe_fresh_hold`]): the
    /// next fresh hold of this set sees to both ([`Self::admit_owed`]) before
    /// the holder reads any of them. A leaf lock, taken with or without the
    /// set. Weak, as a set outlives its database.
    owed: std::sync::Mutex<VecDeque<Weak<RecordCell>>>,
    /// Driver callbacks that reached a member record on the holding thread
    /// while it had the record borrowed or lent to a dset call
    /// ([`owe_callback`]), in arrival order: the record's frame runs its own
    /// when the dset call returns ([`InFrame::run_owed_callbacks`]), and the
    /// outermost release runs whatever is left before the mutex goes.
    callbacks: std::sync::Mutex<std::collections::VecDeque<(Arc<RecordCell>, OwedCallback)>>,
    /// Reads of member records that found the set held ([`owe_read`]),
    /// served by the outermost release, or by the holder from where it waits
    /// for a read of its own ([`ReadWait`]).
    reads: std::sync::Mutex<Vec<Arc<dyn OwedRead>>>,
}

/// [`LockSet::release_owed`]'s bits.
const OWED_CALLBACKS: u8 = 1;
const OWED_READS: u8 = 2;
/// The set is one of its holder's [`Kept::sets`].
const KEPT_BY_PARK: u8 = 4;

/// A driver callback [`owe_callback`] deferred: run once its record is free.
pub(crate) type OwedCallback = Box<dyn FnOnce() + Send>;

/// A read of a member record that found its set held — C's lock-free
/// `dbGet` (`dbAccess.c:909`) — run by a thread that holds the set.
pub(crate) trait OwedRead: Send + Sync {
    /// The record read.
    fn cell(&self) -> &RecordCell;
    /// Read now. `own` is the serving thread's own record, borrowed by its
    /// processing, when it serves from a [`ReadWait`].
    fn serve(&self, own: Option<(&RecordCell, crate::server::record::OwnRecord<'_>)>);
    /// Whether the read has its answer.
    fn answered(&self) -> bool;
    /// Answer the read with nothing, unless it has its answer already.
    fn claim(&self) -> bool;
}

// SAFETY: `held` is the one non-`Sync` field, and it is read or written only
// by the thread that holds `lock` (`acquire`'s fresh arm, `SetGuard::drop`'s
// outermost arm, and the park's `unheld`, each of which checks or establishes
// `owner == thread_key()` first). The guard never leaves that thread: the
// same thread that stashes it takes it out, so the `!Send` guard's
// unlock-by-owner rule holds.
unsafe impl Sync for LockSet {}

// The scan walk prefetches the fields before `trace` as one line.
#[cfg(target_pointer_width = "64")]
const _: () = assert!(std::mem::offset_of!(LockSet, trace) == 64);

/// The `'static` handle to a lock set. Sets are leaked: a guard hands out a
/// `'static` borrow of the mutex, and a set outlives every record it holds —
/// C keeps its emptied sets on `lockSetsFree` for the same reason and frees
/// them only in `dbLockCleanupRecords` (`dbLock.c:563-576`).
pub(super) type Set = &'static LockSet;

/// C's `lockRecord` (`dbLockPvt.h:52-60`) — the cell `dbCommon::lset` points
/// at, and the ONLY way a record reaches its lock set.
///
/// C's `dbScanLock` is `precord->lset` → `lr->plockSet` → `lock`: two pointer
/// derefs, no name anywhere. The port had the same association spelled as a
/// name-keyed map, so taking a record's gate cost an alias lookup plus two
/// hashes of the record name under the registry mutex — 0.85 us of a 11.5 us
/// calc cycle, measured. A record that owns its cell pays neither.
///
/// `plock_set` is the association C guards with the `lockRecord`'s spinlock
/// (`dbLockPvt.h:53-57`): written only by [`Registry`], which holds the
/// registry mutex, and read with no lock at all, exactly as C reads it under
/// either lock. A stale read is not a hazard — it is what the re-check loop in
/// [`Self::acquire_fresh`] exists to catch.
pub(crate) struct LockRecord {
    plock_set: AtomicPtr<LockSet>,
    hints: CycleHints,
}

/// What a record's next cycle reads past its cell and lock set, for the scan
/// walk to prefetch records ahead without their hold (rs2001 tail). The body
/// is named once at registration ([`RecordCell::indexed`]), the rest by the
/// record's own frame under its hold ([`InFrame::publish_hints`]).
#[derive(Default)]
pub(crate) struct CycleHints {
    pub(crate) body: crate::server::record::Hint,
    /// The OUT link's parse, then its `DbLink`.
    pub(crate) out: [crate::server::record::Hint; 2],
    /// For each of the first two monitors: its event queue, then its slot.
    pub(crate) posts: [[crate::server::record::Hint; 2]; 2],
}

impl LockRecord {
    /// C `*dbLockSetAddrTrace(precord)`, read by a thread that holds the set.
    #[inline]
    pub(crate) fn tracing(&self) -> bool {
        self.set().trace.load(Ordering::Relaxed) != 0
    }

    fn new(set: Set) -> Arc<Self> {
        Arc::new(Self {
            plock_set: AtomicPtr::new(Self::as_ptr(set)),
            hints: CycleHints::default(),
        })
    }

    /// Of a record with a lock set of its own.
    #[cfg(test)]
    pub(super) fn alone() -> Arc<Self> {
        Self::new(new_set(0))
    }

    /// Hint the lock set this record names and what its next cycle reads.
    #[inline(always)]
    pub(crate) fn prefetch_targets(&self) {
        let set = self.plock_set.load(Ordering::Relaxed);
        crate::server::record::prefetch_span(
            set.cast_const().cast(),
            std::mem::offset_of!(LockSet, trace),
            align_of::<LockSet>(),
        );
        let h = &self.hints;
        h.body.prefetch();
        h.out[0].prefetch();
        h.out[1].prefetch();
        h.posts[0][0].prefetch();
        h.posts[0][1].prefetch();
        h.posts[1][0].prefetch();
        h.posts[1][1].prefetch();
    }

    pub(crate) fn hints(&self) -> &CycleHints {
        &self.hints
    }

    /// The cell a record is born with, at the one shared [`bootstrap_set`]
    /// so that its data is guarded before a registry adopts it.
    pub(crate) fn bootstrap() -> Arc<Self> {
        Self::new(bootstrap_set())
    }

    /// C `dbScanLock`'s body (`dbLock.c:184-213`) — take the set the cell
    /// names, then check the cell still names it.
    ///
    /// The re-check is not optional: a merge running concurrently moves the
    /// record behind another mutex, and the one just taken would guard
    /// nothing. C compares `lockSet` pointers under the record's spinlock;
    /// the cell's store is `Release` and the load `Acquire`, which is the same
    /// publication. The mover holds the set it moves records OUT of (see
    /// [`Registry::place`]), so a thread that took the old set and lost the
    /// re-check was never inside the record's data — it merely waited.
    #[inline]
    pub(crate) fn acquire(&self) -> SetGuard {
        let set = self.set();
        let me = thread_key();
        if set.owner.load(Ordering::Acquire) == me {
            // This thread holds the set, so by Rule R the record cannot leave
            // it: no re-check, and nothing but the depth counter to touch.
            // This is every `rec.read()` / `rec.write()` inside a process
            // cycle, which is why it is inlined and the rest is not.
            return set.reenter();
        }
        self.acquire_fresh(me)
    }

    /// [`Self::acquire`] without waiting: `None` while another thread holds
    /// the set, or when a merge moved the record off the set just taken.
    pub(crate) fn try_acquire(&self) -> Option<SetGuard> {
        let set = self.set();
        let me = thread_key();
        if set.owner.load(Ordering::Acquire) == me {
            return Some(set.reenter());
        }
        let guard = set.try_lock_fresh(me)?;
        if !std::ptr::eq(self.set(), set) {
            return None;
        }
        set.admit_owed();
        Some(guard)
    }

    /// The set was not held. The common case is a free mutex and a record
    /// that has not moved: one `try_lock`, the publication, one re-check of
    /// the cell, and none of the loop's saved registers.
    #[inline(never)]
    fn acquire_fresh(&self, me: u64) -> SetGuard {
        let set = self.set();
        if let Some(guard) = set.try_lock_fresh(me) {
            if std::ptr::eq(self.set(), set) {
                // After the re-check, where only the set is live, so the
                // test costs no saved register.
                set.admit_owed();
                return guard;
            }
        }
        self.acquire_contended(me)
    }

    /// Take whatever set the record is behind by the time the mutex is ours
    /// — a merge can move the record while this thread waits, and the set it
    /// then holds would be the wrong one. A hold [`Self::acquire_fresh`]
    /// took and lost the re-check on is given back by dropping it first.
    #[cold]
    #[inline(never)]
    fn acquire_contended(&self, me: u64) -> SetGuard {
        loop {
            let set = self.set();
            let guard = set.acquire_as(me);
            if std::ptr::eq(self.set(), set) {
                return guard;
            }
            drop(guard);
        }
    }

    /// Whether this thread holds the set the record is in. Stable while it
    /// does: a record cannot leave a held set.
    pub(crate) fn held_by_this_thread(&self) -> bool {
        self.set().owner.load(Ordering::Acquire) == thread_key()
    }

    fn as_ptr(set: Set) -> *mut LockSet {
        set as *const LockSet as *mut LockSet
    }

    /// C `lr->plockSet`.
    fn set(&self) -> Set {
        let p = self.plock_set.load(Ordering::Acquire);
        // SAFETY: every pointer stored here came from [`Registry::make_set`],
        // which leaks its `LockSet`, so the referent is live for `'static`;
        // a merge only ever moves the set onto `Registry::free`, which keeps
        // the allocation. The cell is constructed with a set and `store` is
        // the only other writer, so it is never null.
        unsafe { &*p }
    }

    fn store(&self, set: Set, _: &TargetsMove<'_>) {
        self.plock_set.store(Self::as_ptr(set), Ordering::Release);
    }

    /// Whether the two are in one set. Stable for one that holds off
    /// [`TargetsMove`].
    pub(super) fn shares_set_with(&self, other: &Self) -> bool {
        std::ptr::eq(self.set(), other.set())
    }
}

/// Owe `job`, a driver callback for `cell`, to the set this thread holds it
/// under: C's recursive `dbScanLock` would run it inside the dset call, which
/// here has the record borrowed or its device out.
pub(crate) fn owe_callback(cell: &Arc<RecordCell>, job: OwedCallback) {
    let set = cell.lock_record().set();
    debug_assert_eq!(set.owner.load(Ordering::Acquire), thread_key());
    let mut callbacks = set.callbacks.lock().unwrap_or_else(|e| e.into_inner());
    callbacks.push_back((Arc::clone(cell), job));
    set.release_owed.fetch_or(OWED_CALLBACKS, Ordering::Relaxed);
}

/// Run what `cell`, whose set this thread holds, was owed inside the dset call
/// that has returned ([`owe_callback`]), in arrival order. The record's borrow
/// must be down and its device back.
#[inline(always)]
pub(crate) fn run_callbacks_owed_to(cell: &RecordCell) {
    let set = cell.lock_record().set();
    if set.release_owed.load(Ordering::Relaxed) & OWED_CALLBACKS != 0 {
        for job in set.take_callbacks(Some(cell)) {
            job();
        }
    }
}

/// Owe `read` to the set its record is in, held by another thread: its
/// outermost release serves it, and a holder waiting in a [`ReadWait`] is
/// handed the set to serve it from there. A record a merge moves meanwhile
/// is left to the reader's own retry.
pub(crate) fn owe_read(read: Arc<dyn OwedRead>) {
    let set = read.cell().lock_record().set();
    set.reads
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .push(read);
    set.release_owed.fetch_or(OWED_READS, Ordering::Release);
    let owner = set.owner.load(Ordering::Acquire);
    let waits = WAITS.lock();
    if let Some(wait) = waits.reading.iter().find(|w| w.key == owner) {
        wait.owed
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(set);
        wait.thread.unpark();
    }
}

/// A thread in a [`ReadWait`], and the sets it holds that were owed reads
/// since it last served them.
struct Waiter {
    key: u64,
    thread: std::thread::Thread,
    read: Arc<dyn OwedRead>,
    owed: std::sync::Mutex<Vec<Set>>,
}

/// A thread waiting in [`LockSet::lock_taking`] for the set `taking`, null
/// once it has it. It lives on that thread's stack, linked into
/// [`Waits::taking`] for the wait only, so a wait allocates nothing.
struct Taker {
    key: u64,
    taking: AtomicPtr<LockSet>,
    /// The next linked taker, under [`WAITS`].
    next: AtomicPtr<Taker>,
}

/// A [`Taker`] linked into [`Waits::taking`] while this lives.
struct Linked<'a>(&'a Taker);

impl<'a> Linked<'a> {
    fn new(taker: &'a Taker) -> Self {
        let waits = WAITS.lock();
        taker
            .next
            .store(waits.taking.load(Ordering::Relaxed), Ordering::Relaxed);
        waits
            .taking
            .store(std::ptr::from_ref(taker).cast_mut(), Ordering::Relaxed);
        Self(taker)
    }
}

impl Drop for Linked<'_> {
    fn drop(&mut self) {
        let waits = WAITS.lock();
        let me = std::ptr::from_ref(self.0).cast_mut();
        let mut link = &waits.taking;
        while link.load(Ordering::Relaxed) != me {
            // SAFETY: as in `Waits::takers`; this taker is linked, so the
            // walk meets it before the end.
            link = unsafe { &(*link.load(Ordering::Relaxed)).next };
        }
        link.store(self.0.next.load(Ordering::Relaxed), Ordering::Relaxed);
    }
}

/// The threads that wait while they may hold sets.
struct Waits {
    reading: Vec<Arc<Waiter>>,
    /// The first linked [`Taker`].
    taking: AtomicPtr<Taker>,
}

impl Waits {
    fn takers(&self) -> impl Iterator<Item = &Taker> {
        let mut next = self.taking.load(Ordering::Relaxed);
        std::iter::from_fn(move || {
            // SAFETY: a taker unlinks under `WAITS` before its frame ends, and
            // `self` is reached only through that lock.
            let taker = unsafe { next.as_ref() }?;
            next = taker.next.load(Ordering::Relaxed);
            Some(taker)
        })
    }
}

/// Priority-inheriting, since a contended [`LockSet::lock_fresh`] takes it;
/// built by [`new_set`], so no wait builds it.
static WAITS: std::sync::LazyLock<UnlistedPriorityInheritanceMutex<Waits>> =
    std::sync::LazyLock::new(|| {
        UnlistedPriorityInheritanceMutex::new(Waits {
            reading: Vec::new(),
            taking: AtomicPtr::new(std::ptr::null_mut()),
        })
    });

/// One link of the chain [`ReadWait::stuck`] follows.
enum Hop<'a> {
    /// A holder waiting for this set.
    Takes(&'a Taker, Set),
    /// A holder waiting for this read.
    Reads(&'a Waiter),
}

/// This thread waiting for `read`, which it owed: a read owed to any set it
/// holds is served from here ([`Self::serve`]), its own record's or not, and
/// whether owed before the wait began or after. Two holders reading each
/// other's records would otherwise wait for good. Taken before `read` is
/// owed; given up when dropped.
pub(crate) struct ReadWait(Arc<Waiter>);

impl ReadWait {
    pub(crate) fn new(read: Arc<dyn OwedRead>) -> Self {
        let key = thread_key();
        let mut waits = WAITS.lock();
        // Every owed read's reader waits in a `ReadWait`, so the reads owed
        // to this thread's sets before now are among theirs.
        let owed = waits
            .reading
            .iter()
            .map(|w| w.read.cell().lock_record().set())
            .filter(|set| set.owner.load(Ordering::Acquire) == key)
            .collect();
        let wait = Arc::new(Waiter {
            key,
            thread: std::thread::current(),
            read,
            owed: std::sync::Mutex::new(owed),
        });
        waits.reading.push(Arc::clone(&wait));
        Self(wait)
    }

    /// Serve the reads owed to the sets this thread holds. `own` is the
    /// record the thread is inside, read through the view it lends.
    pub(crate) fn serve(&self, own: Option<(&RecordCell, crate::server::record::OwnRecord<'_>)>) {
        let sets = std::mem::take(&mut *self.0.owed.lock().unwrap_or_else(|e| e.into_inner()));
        for set in sets {
            // Released since it was owed: its next holder's release serves it.
            if set.owner.load(Ordering::Acquire) != self.0.key {
                continue;
            }
            for read in set.take_reads() {
                read.serve(own);
            }
        }
    }

    /// Whether the holder of the record read waits in
    /// [`LockSet::lock_fresh`] for a set this thread holds, directly or
    /// through holders that wait in turn: it can neither serve the read nor
    /// let go, and the read is claimed, unanswered, for the caller to fail.
    /// A holder waiting on a read of its own serves this one, so a chain
    /// ends free at one, or at a read this thread serves.
    pub(crate) fn stuck(&self) -> bool {
        let me = self.0.key;
        let waits = WAITS.lock();
        let owner = |set: Set| set.owner.load(Ordering::Acquire);
        let read_owner = |w: &Waiter| owner(w.read.cell().lock_record().set());
        let mut chain = Vec::new();
        let mut holder = read_owner(&self.0);
        for _ in 0..waits.takers().count() {
            let Some(taker) = waits.takers().find(|t| t.key == holder) else {
                return false;
            };
            let set = taker.taking.load(Ordering::Acquire);
            if set.is_null() {
                return false;
            }
            // SAFETY: `lock_fresh` publishes its `&'static self`.
            let set: Set = unsafe { &*set };
            chain.push(Hop::Takes(taker, set));
            holder = owner(set);
            if holder == me {
                break;
            }
            if let Some(reader) = waits.reading.iter().find(|w| w.key == holder) {
                holder = read_owner(reader);
                if reader.read.answered() || holder == me {
                    return false;
                }
                chain.push(Hop::Reads(reader));
            }
        }
        if holder != me {
            return false;
        }
        // Read again from the last hop back: the last taker waits for a set
        // this thread keeps, so it stays put, and so then does each holder
        // it waits behind.
        let mut next = me;
        for hop in chain.iter().rev() {
            next = match *hop {
                Hop::Takes(taker, set) => {
                    if !std::ptr::eq(taker.taking.load(Ordering::Acquire), set)
                        || owner(set) != next
                    {
                        return false;
                    }
                    taker.key
                }
                Hop::Reads(reader) => {
                    if read_owner(reader) != next || reader.read.answered() {
                        return false;
                    }
                    reader.key
                }
            };
        }
        read_owner(&self.0) == next && self.0.read.claim()
    }
}

impl Drop for ReadWait {
    fn drop(&mut self) {
        WAITS.lock().reading.retain(|w| !Arc::ptr_eq(w, &self.0));
    }
}

/// Owe `cell` to the next fresh hold of the set it is in: its pending
/// `cvt_dbaddr`, from a lock-free `dbNameToAddr` that found the record busy,
/// and its device's `land_callback`. The re-check closes a merge that moved
/// the record between the read of its set and the push: the entry is pushed
/// again behind the new set, and the stale one is skipped by the drain.
pub(crate) fn owe_fresh_hold(cell: &Arc<RecordCell>) {
    loop {
        let set = cell.lock_record().set();
        {
            let mut owed = set.owed.lock().unwrap_or_else(|e| e.into_inner());
            if !owed.iter().any(|c| std::ptr::eq(c.as_ptr(), &**cell)) {
                owed.push_back(Arc::downgrade(cell));
            }
            set.has_owed.store(true, Ordering::Release);
        }
        if std::ptr::eq(cell.lock_record().set(), set) {
            return;
        }
    }
}

/// Test-only: run a closure each time this thread takes a record's set
/// fresh, i.e. after every point the set was free for another thread to
/// take. A window between two holds that no sleep can hit deterministically
/// is reached here by acting as that other thread would.
#[cfg(feature = "test-hooks")]
pub mod fresh_hold_hook {
    use super::{LockSet, RecordCell};
    use std::cell::RefCell;
    use std::sync::Arc;

    type Hook = (Arc<RecordCell>, Box<dyn FnMut()>);

    thread_local! {
        static HOOK: RefCell<Option<Hook>> = const { RefCell::new(None) };
    }

    /// Disarms the hook when dropped.
    pub struct Armed(());

    impl Drop for Armed {
        fn drop(&mut self) {
            HOOK.with(|h| h.borrow_mut().take());
        }
    }

    /// Run `f` on this thread at every fresh hold of `record`'s set, with
    /// the set held and no member borrowed.
    pub fn arm(record: Arc<RecordCell>, f: impl FnMut() + 'static) -> Armed {
        HOOK.with(|h| *h.borrow_mut() = Some((record, Box::new(f))));
        Armed(())
    }

    pub(super) fn fire(set: &'static LockSet) {
        // Taken out for the call, so a fresh hold inside `f` does not re-enter.
        let Some((record, mut f)) = HOOK.with(|h| h.borrow_mut().take()) else {
            return;
        };
        if std::ptr::eq(record.lock_record().set(), set) {
            f();
        }
        HOOK.with(|h| {
            let mut h = h.borrow_mut();
            if h.is_none() {
                *h = Some((record, f));
            }
        });
    }
}

/// C's `next_id` starts at 1 and `makeSet` uses the POST-increment
/// (`dbLock.c:70`, `:87`), so C's first lock set is number 2. Matching it
/// costs nothing and makes an A/B against a C IOC read straight across.
const FIRST_SET_ID: u64 = 2;

/// The id of every [`Partition::Whole`] set, which no report shows.
const UNBUILT_SET_ID: u64 = 1;

/// Mint one set. Every `LockSet` in the process comes from here.
fn new_set(id: u64) -> Set {
    std::sync::LazyLock::force(&WAITS);
    let lock = PriorityInheritanceMutex::new((), CMutex::LockSet);
    // The mutex names its own row, so no two sets can be confused for each
    // other and nothing has to be serialised against the process mutex list.
    let mutex_addr = lock.registered_addr();
    Box::leak(Box::new(LockSet {
        id,
        lock: HandOverMutex::new(lock),
        mutex_addr,
        owner: AtomicU64::new(0),
        depth: AtomicUsize::new(0),
        many_holds: AtomicU32::new(0),
        has_owed: AtomicBool::new(false),
        release_owed: AtomicU8::new(0),
        held: std::cell::UnsafeCell::new(None),
        trace: AtomicUsize::new(0),
        owed: std::sync::Mutex::new(VecDeque::new()),
        callbacks: std::sync::Mutex::new(std::collections::VecDeque::new()),
        reads: std::sync::Mutex::new(Vec::new()),
    }))
}

/// The set every record locks through until a registry adopts it — C's null
/// `lset` made lockable, so that a record's data is guarded by a lock set
/// from its first access rather than only from its registration on.
///
/// One per process, never in any registry's `active` or `free` list, and
/// its id `0` is never a set id (`FIRST_SET_ID` is 2). It comes from
/// [`new_set`] like every other set, so it holds a row in the process mutex
/// list of its own — see [`mutex_rows_by_addr`].
fn bootstrap_set() -> Set {
    static BOOTSTRAP: std::sync::OnceLock<Set> = std::sync::OnceLock::new();
    BOOTSTRAP.get_or_init(|| new_set(0))
}

/// A process-unique non-zero key for the current thread.
///
/// `ThreadId` has no stable integer form on stable Rust, and the value only
/// has to be comparable and never reused while a thread lives.
///
/// The slot is `const`-initialised and holds a `Cell` rather than being
/// initialised from `NEXT` directly, because that is what makes the read a
/// plain TLS offset: a `thread_local!` with a runtime initialiser carries a
/// lazy-init flag and a destructor registration, and goes through
/// `LocalKey::try_with` on every access. `LockSet::acquire` asks for this key
/// on every `dbScanLock`, so that check was the single largest cost in taking
/// a record's lock set. Zero is the "not yet minted" value and never a key,
/// which is why `NEXT` starts at 1.
fn thread_key() -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    thread_local! {
        static KEY: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    }
    KEY.with(|k| match k.get() {
        0 => {
            let minted = NEXT.fetch_add(1, Ordering::Relaxed);
            k.set(minted);
            minted
        }
        key => key,
    })
}

thread_local! {
    /// How many lock sets this thread holds — counted where the mutex is
    /// taken and released, so no body run under a set can miss it.
    static SETS_HELD: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[cfg(debug_assertions)]
thread_local! {
    /// How many [`InitPass`] scopes this thread is inside.
    static INIT_PASS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Whether this thread is under a record's hold as C `dbScanLock` holds it, in
/// a debug build; `None` in a release build, which does not count `InitPass`es.
/// For a caller that must never wait on another thread under the hold. An
/// `InitPass` is not such a hold: the set it takes only guards the data.
#[inline]
pub fn scan_lock_held() -> Option<bool> {
    #[cfg(debug_assertions)]
    return Some(holds_a_lock_set() && INIT_PASS.with(std::cell::Cell::get) == 0);
    #[cfg(not(debug_assertions))]
    None
}

/// Whether this thread holds the mutex of any lock set, an `InitPass`'s too:
/// a thread that waits for that set waits for this one.
#[inline]
pub(crate) fn holds_a_lock_set() -> bool {
    SETS_HELD.get() > 0
}

/// `iocInit`'s `init_record` walks, which C runs with no `dbScanLock`
/// (`iocInit.c:508-527`, `:545-570`): device support may wait on its port
/// there (devAsyn's SyncIO readback).
pub(crate) struct InitPass(());

impl InitPass {
    pub(crate) fn enter() -> Self {
        #[cfg(debug_assertions)]
        INIT_PASS.with(|n| n.set(n.get() + 1));
        Self(())
    }
}

impl Drop for InitPass {
    fn drop(&mut self) {
        #[cfg(debug_assertions)]
        INIT_PASS.with(|n| n.set(n.get() - 1));
    }
}

#[cfg(debug_assertions)]
thread_local! {
    /// How many [`sync_driver_wait`] calls this thread is inside.
    static SYNC_DRIVER_WAIT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Run `f`, a driver call C makes inline under `dbScanLock` that may wait on
/// a can-block port: asynRecord's `drvUserCreate` (asynRecord.c:1249) and
/// devScalerAsyn's reset/preset/arm, which a synchronous port (drvScaler974)
/// serves through SyncIO. A caller list is a workaround until the asyn
/// driver-model change.
pub fn sync_driver_wait<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(debug_assertions)]
    struct Scope;
    #[cfg(debug_assertions)]
    impl Drop for Scope {
        fn drop(&mut self) {
            SYNC_DRIVER_WAIT.with(|n| n.set(n.get() - 1));
        }
    }
    #[cfg(debug_assertions)]
    SYNC_DRIVER_WAIT.with(|n| n.set(n.get() + 1));
    #[cfg(debug_assertions)]
    let _scope = Scope;
    f()
}

/// Whether this thread is inside [`sync_driver_wait`]; `false` in a release
/// build, which does not count.
#[inline]
pub fn in_sync_driver_wait() -> bool {
    #[cfg(debug_assertions)]
    return SYNC_DRIVER_WAIT.with(std::cell::Cell::get) > 0;
    #[cfg(not(debug_assertions))]
    false
}

impl LockSet {
    /// C `dbScanLock` (`dbLock.c:180-234`) minus the reference dance: take the
    /// set's mutex, or count one more level if this thread is already inside
    /// it.
    ///
    /// Recursion is not a convenience. Once a lock set spans every record a
    /// DB link reaches, processing a record and then its `FLNK` target takes
    /// the SAME mutex twice on one thread, which is precisely why C's
    /// `epicsMutex` is required to be recursive.
    ///
    /// The re-entry is the hot path: every `rec.read()` / `rec.write()` on
    /// the process path lands here with the set already held, so it is one
    /// TLS load, one compare and a plain counter — no read-modify-write.
    /// `depth` is written only by the owning thread, which is what makes a
    /// load-then-store correct.
    fn acquire(&'static self) -> SetGuard {
        self.acquire_as(thread_key())
    }

    /// [`Self::acquire`] for a caller that has already asked for the key.
    fn acquire_as(&'static self, me: u64) -> SetGuard {
        if self.owner.load(Ordering::Acquire) == me {
            return self.reenter();
        }
        self.lock_fresh(me);
        let guard = SetGuard::of(self);
        self.admit_owed();
        guard
    }

    /// One more level on a thread that already holds the set. The caller
    /// has checked `owner`.
    #[inline]
    fn reenter(&'static self) -> SetGuard {
        self.depth
            .store(self.depth.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
        SetGuard::of(self)
    }

    /// [`Self::lock_fresh`] if the mutex is free, without waiting for it.
    #[inline(always)]
    fn try_lock_fresh(&'static self, me: u64) -> Option<SetGuard> {
        Self::debug_check_fresh();
        let guard = self.lock.try_lock()?;
        // SAFETY: as in `lock_fresh`. `held` is `None` while the mutex is free.
        unsafe { self.held.get().write(Some(guard)) };
        self.owner.store(me, Ordering::Release);
        self.depth.store(1, Ordering::Relaxed);
        SETS_HELD.set(SETS_HELD.get() + 1);
        Some(SetGuard::of(self))
    }

    /// The lock-order rules a fresh acquisition is held to — compiled out of
    /// a release build, shared by every way of taking the mutex.
    #[inline(always)]
    fn debug_check_fresh() {
        // A fresh acquisition is rung L1 of the order in the module doc. L46
        // sits below it, so a thread that holds the registration gate and
        // reaches here is closing the cycle `update_scan_index` opens from
        // the other side. Fail here, on the thread that made the mistake,
        // rather than wedge two threads later.
        debug_assert!(
            !super::registration_gate_held(),
            "a lock set (L1) was taken while this thread holds the registration \
             gate (L46); record data is behind L1 and must be read before the \
             gate is taken, or through a set this thread already holds"
        );
        // The records map and the alias table are leaves too, and
        // `remove_record` writes them while holding the removed
        // record's set: a fresh set taken under a read guard on either is
        // the reader that writer can be waiting on. Clone the cell out, drop
        // the guard, then lock (`RecursiveReadLock`, `mod.rs`).
        debug_assert!(
            !super::map_read_held(),
            "a lock set (L1) was taken while this thread holds a read guard on \
             the records map or the alias table; clone the record handle out \
             under the guard and drop it before locking the record"
        );
    }

    /// Take the mutex on a thread that does not hold it and publish the hold.
    fn lock_fresh(&'static self, me: u64) {
        Self::debug_check_fresh();
        let guard = match self.lock.try_lock() {
            Some(guard) => guard,
            None => self.lock_taking(me),
        };
        // SAFETY: this thread holds `lock`, so it is the only one allowed at
        // `held` (see the `Sync` impl).
        // `held` is `None` whenever the mutex is free (`unlock_outermost` takes it
        // before releasing), so there is no old guard to drop.
        unsafe { self.held.get().write(Some(guard)) };
        self.owner.store(me, Ordering::Release);
        self.depth.store(1, Ordering::Relaxed);
        SETS_HELD.set(SETS_HELD.get() + 1);
    }

    /// Wait for the mutex linked as a [`Taker`] of this set, for
    /// [`ReadWait::stuck`].
    #[cold]
    #[inline(never)]
    fn lock_taking(&'static self, me: u64) -> PriorityInheritanceMutexGuard<'static, ()> {
        let taker = Taker {
            key: me,
            taking: AtomicPtr::new(std::ptr::from_ref(self).cast_mut()),
            next: AtomicPtr::new(std::ptr::null_mut()),
        };
        let _linked = Linked::new(&taker);
        let guard = self.lock.lock();
        taker.taking.store(std::ptr::null_mut(), Ordering::Release);
        guard
    }

    /// See to what [`owe_fresh_hold`] left on this set. Called wherever a hold
    /// is taken fresh — by the callers of [`Self::lock_fresh`] and
    /// [`Self::try_lock_fresh`] — where no borrow of any member can be live,
    /// and once a guard gives the hold up if a landing panics.
    #[inline(always)]
    fn admit_owed(&'static self) {
        #[cfg(feature = "test-hooks")]
        fresh_hold_hook::fire(self);
        if self.has_owed.load(Ordering::Acquire) {
            self.drain_owed();
        }
    }

    /// One cell at a time, so that a landing that panics leaves the others
    /// owed; as many as there are now, so that a driver cannot keep a holder
    /// here.
    #[cold]
    #[inline(never)]
    fn drain_owed(&'static self) {
        let mut turns = usize::MAX;
        loop {
            let cell = {
                let mut owed = self.owed.lock().unwrap_or_else(|e| e.into_inner());
                turns = turns.min(owed.len());
                if turns == 0 {
                    self.has_owed.store(!owed.is_empty(), Ordering::Relaxed);
                    return;
                }
                turns -= 1;
                owed.pop_front()
            };
            // An entry a merge moved elsewhere was forwarded by
            // `Registry::place` or re-owed by `owe_fresh_hold`'s re-check.
            if let Some(cell) = cell.and_then(|cell| cell.upgrade())
                && std::ptr::eq(cell.lock_record().set(), self)
            {
                // SAFETY: this thread took the set fresh, so no borrow of any
                // member record is live.
                unsafe { cell.apply_cvt_pending() };
                cell.land_callback();
            }
        }
    }

    /// Move `lr`'s owed cells to `to` — [`Registry::place`] moving the record.
    ///
    /// Always under `owed`, never on a `has_owed` test: [`owe_fresh_hold`]
    /// stores the flag and then loads the record's set, this stores the set
    /// and then would load the flag, and both loads may see the old value. The
    /// mutex orders the two: either this sees the entry, or
    /// `owe_fresh_hold`'s re-check sees the new set and owes it there. Merges
    /// are cold.
    fn forward_owed(&self, lr: &LockRecord, to: Set) {
        let mut owed = self.owed.lock().unwrap_or_else(|e| e.into_inner());
        let mut moved = Vec::new();
        owed.retain(|cell| {
            let mine = cell
                .upgrade()
                .is_some_and(|cell| std::ptr::eq(&**cell.lock_record(), lr));
            if mine {
                moved.push(cell.clone());
            }
            !mine
        });
        drop(owed);
        if !moved.is_empty() {
            let mut dest = to.owed.lock().unwrap_or_else(|e| e.into_inner());
            dest.extend(moved);
            to.has_owed.store(true, Ordering::Release);
        }
    }

    /// The owed callbacks of `of`, or all of them, in arrival order.
    fn take_callbacks(&self, of: Option<&RecordCell>) -> Vec<OwedCallback> {
        let mut callbacks = self.callbacks.lock().unwrap_or_else(|e| e.into_inner());
        let taken = match of {
            None => callbacks.drain(..).map(|(_, job)| job).collect(),
            Some(cell) => {
                let mut taken = Vec::new();
                let mut kept = std::collections::VecDeque::new();
                for (owner, job) in callbacks.drain(..) {
                    if std::ptr::eq(&*owner, cell) {
                        taken.push(job);
                    } else {
                        kept.push_back((owner, job));
                    }
                }
                *callbacks = kept;
                taken
            }
        };
        if callbacks.is_empty() {
            self.release_owed
                .fetch_and(!OWED_CALLBACKS, Ordering::Relaxed);
        }
        taken
    }

    /// The owed reads, in arrival order.
    fn take_reads(&self) -> Vec<Arc<dyn OwedRead>> {
        // A read owed after this look is the reader's own retry's.
        if self.release_owed.load(Ordering::Acquire) & OWED_READS == 0 {
            return Vec::new();
        }
        let mut reads = self.reads.lock().unwrap_or_else(|e| e.into_inner());
        self.release_owed.fetch_and(!OWED_READS, Ordering::Relaxed);
        std::mem::take(&mut *reads)
    }

    /// The outermost release: what the set was owed runs first, still under
    /// the hold, those callbacks owe in turn included; an unwind leaves it to
    /// the next holder's release.
    #[inline(always)]
    fn release_outermost(&'static self) {
        if self.release_owed.load(Ordering::Relaxed) != 0 {
            self.run_owed_then_unlock();
        } else {
            self.unlock_outermost();
        }
    }

    /// Out of line, so that a release whose set was owed nothing makes no
    /// call it did not make before. A callback that unwinds still gives the
    /// set up: the release it ran in does not run again.
    #[cold]
    #[inline(never)]
    fn run_owed_then_unlock(&'static self) {
        struct Unlock(&'static LockSet);
        impl Drop for Unlock {
            fn drop(&mut self) {
                if self.0.kept_by_park() {
                    Kept::drop_guard();
                } else {
                    self.0.unlock_outermost();
                }
            }
        }
        let _unlock = Unlock(self);
        // A callback may park, which keeps the set.
        while match self.kept_by_park() {
            true => Kept::run_owed(),
            false => self.run_owed(),
        } {}
    }

    /// Run what the set is owed now. Whether it was owed anything.
    fn run_owed(&self) -> bool {
        if std::thread::panicking() {
            return false;
        }
        let jobs = self.take_callbacks(None);
        let reads = self.take_reads();
        let owed = !jobs.is_empty() || !reads.is_empty();
        for job in jobs {
            job();
        }
        for read in reads {
            read.serve(None);
        }
        owed
    }

    #[inline(always)]
    fn kept_by_park(&self) -> bool {
        self.release_owed.load(Ordering::Relaxed) & KEPT_BY_PARK != 0
    }

    /// Release the mutex this thread holds and clear the hold. Only the
    /// owner, at depth 1, may call this.
    fn unlock_outermost(&'static self) {
        // Clear ownership BEFORE the mutex is released, or the next owner
        // could publish itself and be overwritten by this store.
        self.depth.store(0, Ordering::Relaxed);
        self.owner.store(0, Ordering::Release);
        SETS_HELD.set(SETS_HELD.get() - 1);
        // SAFETY: as in `lock_fresh` — the mutex is still held here.
        let guard = unsafe { (*self.held.get()).take() };
        drop(guard);
    }

    /// C's `epicsMutexTryLock` probe in `dbLockShowLocked` (`dbLock.c:963-965`).
    fn is_locked(&self) -> bool {
        self.lock.try_lock().is_none()
    }
}

/// The sets this thread took back from a park ([`PvDatabase::unheld`]).
///
/// A relink during the park moves records away from the set a guard on the
/// stack names, so a guard of any of these holds them all, and the last one
/// gives them up. Until then each keeps one level of `depth`.
#[derive(Default)]
struct Kept {
    sets: Vec<Set>,
    /// The guards whose level is the one their set keeps.
    guards: usize,
}

thread_local! {
    static KEPT: std::cell::RefCell<Kept> =
        const { std::cell::RefCell::new(Kept { sets: Vec::new(), guards: 0 }) };
}

impl Kept {
    /// [`LockSet::run_owed`] of the kept sets, when their last guard drops:
    /// under another, a frame may be inside its record.
    fn run_owed() -> bool {
        let sets = KEPT.with_borrow(|kept| {
            let last = kept.guards == 1 && kept.nested().next().is_none();
            last.then(|| kept.sets.clone())
        });
        sets.is_some_and(|sets| sets.iter().any(|set| set.run_owed()))
    }

    /// A guard drops on a kept set's last level of `depth`, which stays unless
    /// it was the last guard.
    fn drop_guard() {
        KEPT.with_borrow_mut(|kept| {
            kept.guards -= 1;
            if kept.guards == 0 {
                let nested: Vec<Set> = kept.nested().collect();
                kept.guards = nested.len();
                for set in nested {
                    set.depth.fetch_sub(1, Ordering::Relaxed);
                }
            }
            if kept.guards == 0 {
                std::mem::take(kept).give_up();
            }
        });
    }

    /// The sets a guard holds by a level of its own.
    fn nested(&self) -> impl Iterator<Item = Set> {
        let sets = self.sets.iter().copied();
        sets.filter(|set| set.depth.load(Ordering::Relaxed) > 1)
    }

    fn give_up(self) {
        for set in self.sets {
            set.release_owed.fetch_and(!KEPT_BY_PARK, Ordering::Relaxed);
            set.unlock_outermost();
        }
    }
}

/// Takes back what [`PvDatabase::unheld`] gave up, when dropped.
struct Retake {
    held: Vec<Set>,
    /// The records `held` guarded.
    records: Vec<Arc<LockRecord>>,
    guards: usize,
}

impl Drop for Retake {
    fn drop(&mut self) {
        let sets = loop {
            let mut sets = self.held.clone();
            sets.extend(self.records.iter().map(|record| record.set()));
            let taken = hold_sorted(&sets);
            if self
                .records
                .iter()
                .all(|record| record.held_by_this_thread())
            {
                break taken
                    .into_iter()
                    .map(|guard| std::mem::ManuallyDrop::new(guard).set)
                    .collect::<Vec<Set>>();
            }
        };
        for set in &sets {
            set.release_owed.fetch_or(KEPT_BY_PARK, Ordering::Relaxed);
        }
        KEPT.set(Kept {
            sets,
            guards: self.guards,
        });
    }
}

impl PvDatabase {
    /// Run `f` with the lock set of `record` given up, and with it those
    /// [`Kept`] from an earlier park — C's `dbScanUnlock(precord);
    /// epicsThreadSuspendSelf(); dbScanLock(precord);` (`dbBkpt.c:794-796`).
    ///
    /// **Invariant:** afterwards this thread holds the set of every record the
    /// ones given up had, wherever a relink moved it meanwhile. The frames up
    /// the stack go on with those records; C takes back `precord`'s set alone.
    ///
    /// The sets are given up from a frame that does not own their outermost
    /// [`SetGuard`] (a `FLNK` target's hook parks under the entry record's
    /// gate), which is why the mutex guard lives in [`LockSet::held`] and not
    /// in that `SetGuard`.
    ///
    /// # Panics
    ///
    /// If this thread does not hold one of the sets exactly once — a nested
    /// hold means a record borrow is live, and nothing may borrow record data
    /// across a park.
    pub(crate) fn unheld<R>(&self, record: &Arc<LockRecord>, f: impl FnOnce() -> R) -> R {
        let held = loop {
            let own = record.set();
            let mut held = KEPT.with_borrow(|kept| kept.sets.clone());
            if !own.kept_by_park() {
                held.push(own);
            }
            for set in &held {
                assert_eq!(
                    set.owner.load(Ordering::Acquire),
                    thread_key(),
                    "a lock set was given up by a thread that does not hold it"
                );
                assert_eq!(
                    set.depth.load(Ordering::Relaxed),
                    1,
                    "a lock set was given up with a nested hold live"
                );
                assert_eq!(
                    set.many_holds.load(Ordering::Relaxed),
                    0,
                    "a lock set was given up from inside a many-lock transaction"
                );
            }
            // Under all the holds. A callback may itself park, after which
            // other sets are kept.
            if !held.iter().any(|set| set.run_owed()) {
                break held;
            }
        };
        let mut records = self.inner.record_locks.lock().members_of(&held);
        records.push(Arc::clone(record));
        let kept = KEPT.take();
        let _retake = Retake {
            guards: kept.guards + held.len() - kept.sets.len(),
            held,
            records,
        };
        Kept {
            sets: _retake.held.clone(),
            guards: 0,
        }
        .give_up();
        f()
    }
}

/// One acquisition of one lock set — C's `dbScanLock`/`dbScanUnlock` pair.
///
/// `!Send` on both backends, because the inner guard is: an `Option` is `Send`
/// only when its payload is, so the recursive re-entry that carries `None` is
/// `!Send` too.
pub(crate) struct SetGuard {
    set: Set,
    /// A raw-pointer marker: the set is `Sync`, which would make this guard
    /// `Send`, and a hold must be released by the thread that took it.
    _not_send: std::marker::PhantomData<*const ()>,
}

impl SetGuard {
    #[inline(always)]
    fn of(set: Set) -> Self {
        Self {
            set,
            _not_send: std::marker::PhantomData,
        }
    }

    /// C `*dbLockSetAddrTrace(precord)`.
    #[inline]
    pub(crate) fn tracing(&self) -> bool {
        self.set.trace.load(Ordering::Relaxed) != 0
    }

    /// Whether this guard holds `record` — C `dbLockGetLockId` equality, or
    /// both sets are [`Kept`]. Rule R makes the answer stable for the guard's
    /// lifetime: a record cannot leave a set while a thread holds it.
    #[inline]
    pub(crate) fn holds(&self, record: &LockRecord) -> bool {
        std::ptr::eq(record.set(), self.set)
            || self.set.kept_by_park()
                && record.set().kept_by_park()
                && record.held_by_this_thread()
    }
}

impl Drop for SetGuard {
    #[inline]
    fn drop(&mut self) {
        // `depth` counts this thread's live holds, so the one that takes it
        // to zero is the one that gives the mutex up — whichever order the
        // guards are dropped in. No record of the set is borrowed or lent by
        // then.
        let depth = self.set.depth.load(Ordering::Relaxed) - 1;
        if depth != 0 {
            self.set.depth.store(depth, Ordering::Relaxed);
        } else {
            self.set.release_outermost();
        }
    }
}

/// Hold every set in `sets`, each once, in id order — the acquisition
/// discipline of `dbScanLockMany` (`dbLock.c:384-440`), used by every path
/// that takes more than one set so that two such paths cannot deadlock.
fn hold_sorted(sets: &[Set]) -> Vec<SetGuard> {
    let mut sets: Vec<Set> = sets.to_vec();
    sets.sort_unstable_by_key(|set| set.id);
    sets.dedup_by_key(|set| set.id);
    sets.into_iter().map(|set| set.acquire()).collect()
}

/// C's `lockSetsActive` / `lockSetsFree` / `next_id` (`dbLock.c:42-70`) plus
/// the record-to-set mapping C keeps in `dbCommon::lset`.
struct Registry {
    partition: Partition,
    /// C `lockSetsActive`, keyed by set id. The list ORDER `dblsr` and
    /// `dbLockShowLocked` walk is [`SetState::listed`], not the id: a set
    /// handed back off the free list keeps its low id but goes on the end.
    active: BTreeMap<u64, SetState>,
    /// C `lockSetsFree` (`:44`): sets a merge emptied. Their id and mutex
    /// survive and are handed back by the next [`Registry::make_set`], which
    /// is why C's free count is not simply "sets that ever existed minus live
    /// ones". `ellGet` takes the head, so this is a queue.
    free: VecDeque<Set>,
    /// C's `dbCommon::lset` by canonical record name — the port's answer for
    /// the callers that have only a name: [`PvDatabase::lock_records`] accepts
    /// names that were never records, and the reports below print by name.
    ///
    /// The [`LockRecord`] here is the SAME cell the record instance holds, so
    /// there is one association and not two: everything that moves a record
    /// between sets moves it by storing into this cell.
    of_record: HashMap<RecordName, Arc<LockRecord>>,
    next_id: u64,
    /// The last [`SetState::listed`] handed out.
    listed: u64,
    /// When each DB link `(record, FIELD)` was added, ascending: the order
    /// its target's `bklnk` holds it in, since `dbDbInitLink` and
    /// `dbDbAddLink` append (`dbDbLink.c:106`, `:121`). It only orders
    /// [`Registry::split_part`]'s walk; which records a set holds is read
    /// from the link text.
    link_added: HashMap<(RecordName, String), u64>,
    links_added: u64,
    /// Bumped by every change to the partition — a set minted, a cell moved,
    /// an entry dropped. A mover snapshots it, takes the sets it means to
    /// move records out of, and re-reads it under the registry lock: equal
    /// means the sets it holds are the sets those records are still behind.
    revision: u64,
    link_puts: Arc<LinkPutQueue>,
}

/// How a database's records are spread over sets. Before
/// [`Partition::Built`] the sets are on neither list and no set to a report,
/// as C's records have none before `iocInit`, and a link written merges
/// nothing: C reaches `dbLockSetMerge` only from links opened after
/// `dbLockInitRecords` (`dbDbInitLink`/`dbDbAddLink`).
#[derive(Clone, Copy)]
enum Partition {
    /// No `iocInit` is owed ([`super::DbInitPhase::Unloaded`]): each record is
    /// behind its own.
    PerRecord,
    /// `iocInit` is owed: all are behind this one.
    Whole(Set),
    /// [`PvDatabase::build_lock_sets`] has run.
    Built,
}

/// One entry of [`Registry::active`]: the shared cell plus C's
/// `lockSet::lockRecordList` (`dbLockPvt.h:31`).
struct SetState {
    set: Set,
    /// In list order, which `dblsr` prints: a merge appends the moved set's
    /// list to the survivor's (`dbLock.c:619-623`).
    members: Vec<RecordName>,
    /// Where `makeSet`'s `ellAdd` put the set on `lockSetsActive`
    /// (`dbLock.c:95`): ascending in the order sets went active.
    listed: u64,
}

impl Default for Registry {
    fn default() -> Self {
        Self {
            partition: Partition::PerRecord,
            active: BTreeMap::new(),
            free: VecDeque::new(),
            of_record: HashMap::new(),
            next_id: FIRST_SET_ID - 1,
            listed: 0,
            link_added: HashMap::new(),
            links_added: 0,
            revision: 0,
            link_puts: Arc::default(),
        }
    }
}

impl Registry {
    fn built(&self) -> bool {
        matches!(self.partition, Partition::Built)
    }

    /// C `makeSet` (`dbLock.c:72-101`): reuse a freed set, keeping its id and
    /// its mutex, or mint one, and put it on the end of the active list with
    /// `members`.
    fn make_set(&mut self, members: Vec<RecordName>) -> Set {
        let set = match self.free.pop_front() {
            Some(set) => {
                debug_assert_eq!(
                    set.many_holds.load(Ordering::Relaxed),
                    0,
                    "C asserts refcount==0 for a set on the free list (dbLock.c:571)"
                );
                set
            }
            None => {
                self.next_id += 1;
                self.revision += 1;
                new_set(self.next_id)
            }
        };
        self.listed += 1;
        self.active.insert(
            set.id,
            SetState {
                set,
                members,
                listed: self.listed,
            },
        );
        set
    }

    fn members_of(&self, sets: &[Set]) -> Vec<Arc<LockRecord>> {
        if !self.built() {
            let cells = self.of_record.values();
            return cells
                .filter(|lr| sets.iter().any(|set| std::ptr::eq(*set, lr.set())))
                .cloned()
                .collect();
        }
        sets.iter()
            .filter_map(|set| self.active.get(&set.id))
            .flat_map(|state| &state.members)
            .filter_map(|name| self.of_record.get(name).cloned())
            .collect()
    }

    /// The lock set of `name` as C has one: none before `iocInit`, C's null
    /// `lset` and what `dblsr` reports as no set at all (`dbLock.c:900-901`).
    fn real_set_of(&self, name: &[u8]) -> Option<Set> {
        let lr = self.of_record.get(name).filter(|_| self.built())?;
        Some(lr.set())
    }

    /// [`Self::real_set_of`] for a relink after `iocInit`, where a name the
    /// link graph reaches either has a real set or is no longer registered
    /// at all — it was removed between the graph read and this call, and
    /// its cell went with it.
    fn set_of_registered(&self, name: &[u8]) -> Option<Set> {
        let set = self.real_set_of(name);
        debug_assert!(
            set.is_some() || !self.of_record.contains_key(name),
            "registered record {} has no set after iocInit",
            String::from_utf8_lossy(name)
        );
        set
    }

    /// The set a name that has none goes behind — C `createLockRecord`
    /// (`dbLock.c:505-527`) after `iocInit`.
    fn set_for(&mut self, name: &[u8]) -> Set {
        match self.partition {
            Partition::PerRecord => {
                self.next_id += 1;
                new_set(self.next_id)
            }
            Partition::Whole(set) => set,
            Partition::Built => self.make_set(vec![RecordName::from(name)]),
        }
    }

    /// The cell a NAME reaches, given a set if it has none: the callers of
    /// [`PvDatabase::lock_records`] may name a record that never existed
    /// (`dbLockerAlloc` accepts the pointers it is given).
    fn lock_record_of(&mut self, name: &[u8]) -> Arc<LockRecord> {
        if let Some(lr) = self.of_record.get(name) {
            return lr.clone();
        }
        let lr = LockRecord::new(self.set_for(name));
        self.of_record.insert(RecordName::from(name), lr.clone());
        lr
    }

    /// Register the cell a record was born with as the one its name reaches
    /// — C's `dbCommon::lset`, which `createLockRecord` allocates INTO the
    /// record so that the record and the registry can never hold two answers
    /// to "which set". Called before the record is published, so nothing can
    /// hold it yet and the cell may be re-pointed without a hold.
    ///
    /// The record's cell takes over the set the name is behind, which
    /// [`PvDatabase::hold_membership`] or an earlier many-lock gave it, so
    /// whoever holds it goes on excluding the record.
    fn adopt(&mut self, name: &[u8], lr: &Arc<LockRecord>) {
        let existing = self.lock_record_of(name);
        if Arc::ptr_eq(&existing, lr) {
            return;
        }
        lr.store(existing.set(), &self.link_puts.targets_move());
        self.of_record.insert(RecordName::from(name), lr.clone());
        self.revision += 1;
    }

    /// Move every member of `component` behind `set` — the ONE way a record
    /// changes lock set, so the cell a record holds and the `of_record` entry
    /// a name reaches can never disagree.
    ///
    /// **MUST be called holding the set each moved record is currently
    /// behind.** The set is the record's data lock: a thread inside the
    /// record's data holds that set, and moving the record out from under it
    /// would let a holder of the destination in beside it. Holding the source
    /// is what makes the store safe; the destination needs no hold, because
    /// nothing is inside a record the mover has just excluded everyone from.
    /// [`Self::merge`] and [`Self::repartition`] are reached only
    /// through a [`PvDatabase`] method that took those sets first, in id
    /// order, and re-read [`Self::revision`] under the registry lock to prove
    /// they are still the records' sets, or on the registry
    /// [`PvDatabase::build_lock_sets`] has not published yet;
    /// [`PvDatabase::gather_lock_sets`] holds the one record's it moves.
    fn place(&mut self, names: impl IntoIterator<Item = RecordName>, set: Set) {
        self.revision += 1;
        let moving = self.link_puts.targets_move();
        for name in names {
            match self.of_record.get(&name) {
                Some(lr) => {
                    let old = lr.set();
                    lr.store(set, &moving);
                    if !std::ptr::eq(old, set) {
                        old.forward_owed(lr, set);
                    }
                }
                None => {
                    self.of_record.insert(name, LockRecord::new(set));
                }
            }
        }
    }

    /// C `dbLockSetMerge` (`dbLock.c:580-666`): every record behind
    /// `second`'s mutex moves behind `first`'s, and the emptied set goes on
    /// the free list with its id and mutex intact.
    ///
    /// The direction matters and is C's: the SOURCE record's set survives
    /// (`dbDbLink.c:110` passes `plink->precord` first), so which id ends up
    /// holding a component depends on link order exactly as in C.
    ///
    /// Both names have real sets, and the caller holds `second`'s, which is
    /// the one records move out of.
    fn merge(&mut self, first: &[u8], second: &[u8]) {
        let (Some(a), Some(b)) = (self.real_set_of(first), self.real_set_of(second)) else {
            return;
        };
        let (a, b) = (a.id, b.id);
        if a == b {
            return;
        }
        let moved = self
            .active
            .remove(&b)
            .expect("every id in of_record names an active set");
        let survivor = self.active[&a].set;
        self.place(moved.members.iter().cloned(), survivor);
        let target = self
            .active
            .get_mut(&a)
            .expect("every id in of_record names an active set");
        target.members.extend(moved.members);
        self.free.push_back(moved.set);
    }

    /// **The partition transition itself** — [`PvDatabase::relink_lock_sets`]
    /// and [`MembershipHold::settle`] are its only callers.
    ///
    /// `seed` is the record whose link text or name just moved. The affected region is
    /// the closure of `seed` under two relations at once: "is linked to" and
    /// "is currently in the same set as". Closing over both is what makes one
    /// rule cover creation, removal and retarget — a merge widens the region
    /// through the first relation, a split narrows it through the second, and
    /// neither needs to know which one happened.
    ///
    /// `held` is every set the caller holds, and every set a record of the
    /// region is behind MUST be among them — see [`Self::place`]. The seed's
    /// own set is real: both callers minted it before taking the region.
    fn repartition(&mut self, seed: &[u8], adjacency: &Adjacency, held: &[Set]) {
        let Some(seed_set) = self.of_record.get(seed).map(|lr| lr.set()) else {
            return;
        };
        let seed_id = seed_set.id;

        let mut affected: BTreeSet<RecordName> = BTreeSet::new();
        let mut work: Vec<RecordName> = vec![RecordName::from(seed)];
        while let Some(name) = work.pop() {
            if !affected.insert(name.clone()) {
                continue;
            }
            if let Some(links) = adjacency.get(&name) {
                work.extend(links.neighbours().cloned());
            }
            if let Some(id) = self.real_set_of(&name).map(|set| set.id) {
                work.extend(self.active[&id].members.iter().cloned());
            }
        }

        // Every set the region covers. Each is emptied below and either
        // re-used for one of the new components or returned to the free list.
        let touched: BTreeSet<u64> = affected
            .iter()
            .filter_map(|name| self.real_set_of(name).map(|set| set.id))
            .collect();
        debug_assert!(
            affected.iter().all(|name| {
                self.of_record
                    .get(name)
                    .is_none_or(|lr| held.iter().any(|set| std::ptr::eq(*set, lr.set())))
            }),
            "repartition reached a record behind a set the caller does not hold"
        );

        // A record the database no longer has leaves the partition with it —
        // `dbDeleteRecord` frees the `lockRecord` — so it is dropped here
        // rather than being carried into a component of one.
        //
        // An instance still alive behind someone's `Arc` keeps its cell, which
        // goes on pointing at the set it had. C's does too, until
        // `dbLockCleanupRecords`. The set may later be re-minted off the free
        // list for another component, so such a gate can end up sharing a
        // mutex with live records — it over-locks a record nothing processes,
        // and can never under-lock one, because every LIVE record was placed
        // into its component's set above.
        for name in &affected {
            if !adjacency.contains_key(name) {
                self.of_record.remove(name);
                self.link_added.retain(|(from, _), _| from != name);
            }
        }

        // The components of the region, the seed's first when the seed is
        // still a record. Each is closed inside `affected` by construction:
        // `affected` was built by following the same adjacency.
        let seed_present = adjacency.contains_key(seed);
        let mut components: Vec<BTreeSet<RecordName>> = Vec::new();
        let mut placed: BTreeSet<RecordName> = BTreeSet::new();
        let starts = seed_present
            .then(|| RecordName::from(seed))
            .into_iter()
            .chain(affected.iter().cloned());
        for start in starts {
            if placed.contains(&start) || !adjacency.contains_key(&start) {
                continue;
            }
            let mut component: BTreeSet<RecordName> = BTreeSet::new();
            let mut walk = vec![start];
            while let Some(name) = walk.pop() {
                if !component.insert(name.clone()) {
                    continue;
                }
                if let Some(links) = adjacency.get(&name) {
                    walk.extend(links.neighbours().cloned());
                }
            }
            placed.extend(component.iter().cloned());
            components.push(component);
        }

        // Which id each component keeps. C fixes two of these: the component
        // holding the edited record keeps the set that record was already in
        // (`dbLockSetMerge` keeps `pfirst`'s), and a component that was a
        // whole set already and is untouched keeps its own. A seed that has
        // been deleted reserves nothing — its set is freed with the rest.
        let mut keeps: BTreeSet<u64> = BTreeSet::new();
        if seed_present {
            keeps.insert(seed_id);
        }
        let mut assigned: Vec<Option<u64>> = Vec::with_capacity(components.len());
        for component in &components {
            if seed_present && component.contains(seed) {
                assigned.push(Some(seed_id));
                continue;
            }
            let mut ids = component
                .iter()
                .map(|name| self.real_set_of(name).map(|set| set.id));
            let first = ids.next().flatten();
            let uniform =
                first.filter(|id| !keeps.contains(id) && ids.all(|other| other == Some(*id)));
            if let Some(id) = uniform {
                keeps.insert(id);
            }
            assigned.push(uniform);
        }

        // Each component's list, read before any set is rewritten: the kept
        // set's list first, then the other touched sets' in id order — the
        // order `dbLockSetMerge`'s append leaves when one link joins two sets.
        // Every member is on one of those lists, since relinks run only after
        // `built` and a registered record then has a set.
        let ordered: Vec<Vec<RecordName>> = components
            .iter()
            .zip(&assigned)
            .map(|(component, id)| {
                let members: Vec<RecordName> = id
                    .iter()
                    .chain(touched.iter().filter(|other| Some(**other) != *id))
                    .flat_map(|id| &self.active[id].members)
                    .filter(|name| component.contains(*name))
                    .cloned()
                    .collect();
                debug_assert_eq!(members.len(), component.len());
                members
            })
            .collect();

        // Mint before freeing, as C does: `dbLockSetSplit` calls `makeSet`
        // while the set it is splitting is still live, so the new set comes
        // off whatever was already on the free list rather than off the id
        // this very edit is about to release.
        let fresh: Vec<Set> = assigned
            .iter()
            .filter(|id| id.is_none())
            .map(|_| self.make_set(Vec::new()))
            .collect();
        let mut fresh = fresh.into_iter();

        for (members, id) in ordered.into_iter().zip(assigned) {
            let set = match id {
                Some(id) => self.active[&id].set,
                None => fresh
                    .next()
                    .expect("one fresh set per unassigned component"),
            };
            self.place(members.iter().cloned(), set);
            self.active
                .get_mut(&set.id)
                .expect("a kept id and a fresh set are both active")
                .members = members;
        }

        for id in touched.difference(&keeps) {
            let dropped = self
                .active
                .remove(id)
                .expect("every touched id named an active set");
            self.free.push_back(dropped.set);
        }
        self.revision += 1;
    }

    /// Note that `record`'s DB link in `field` was added now — the end of its
    /// target's `bklnk`.
    fn link_added(&mut self, record: &[u8], field: &str) {
        self.links_added += 1;
        self.link_added.insert(
            (RecordName::from(record), field.to_ascii_uppercase()),
            self.links_added,
        );
    }

    /// `record`'s link in `field` left its target's `bklnk`.
    fn link_removed(&mut self, record: &[u8], field: &str) {
        self.link_added
            .remove(&(RecordName::from(record), field.to_ascii_uppercase()));
    }

    /// The records `links` reaches in `dbLockSetSplit`'s order: the record's
    /// own links in `link_ind` order, then its `bklnk` in the order the
    /// links were added (`dbLock.c:733-783`). A lock partner, which C does
    /// not have, and a link on a record registered after `iocInit` carry no
    /// add order and come after the ones that do.
    fn walk_order<'a>(&self, links: &'a DbLinks) -> impl Iterator<Item = &'a RecordName> {
        let mut back: Vec<&(RecordName, Option<String>)> = links.back.iter().collect();
        back.sort_by_key(|(from, field)| {
            field
                .as_ref()
                .and_then(|field| self.link_added.get(&(from.clone(), field.clone())))
                .copied()
                .unwrap_or(u64::MAX)
        });
        links
            .out
            .iter()
            .chain(back.into_iter().map(|(from, _)| from))
    }

    /// The records C `dbLockSetSplit(first, second)` moves to a new set, in
    /// the order it lists them: breadth-first from `second`
    /// (`dbLock.c:717-790`). `None` when the walk reaches `first` — its
    /// `goto nosplit` — or when the two are not in one set, which C refuses
    /// with `cantProceed`.
    fn split_part(
        &self,
        first: &[u8],
        second: &[u8],
        adjacency: &Adjacency,
    ) -> Option<Vec<RecordName>> {
        let same_set = self
            .real_set_of(first)
            .zip(self.real_set_of(second))
            .is_some_and(|(a, b)| std::ptr::eq(a, b));
        debug_assert!(
            same_set || self.real_set_of(second).is_none(),
            "dbLockSetSplit consistency violation: {} and {} are in different sets",
            String::from_utf8_lossy(first),
            String::from_utf8_lossy(second)
        );
        if first == second || !same_set {
            return None;
        }
        let mut part = vec![RecordName::from(second)];
        let mut seen: HashSet<RecordName> = part.iter().cloned().collect();
        let mut next = 0;
        while let Some(name) = part.get(next).cloned() {
            next += 1;
            let Some(links) = adjacency.get(&name) else {
                continue;
            };
            for other in self.walk_order(links) {
                if other.as_ref() == first {
                    return None;
                }
                if seen.insert(other.clone()) {
                    part.push(other.clone());
                }
            }
        }
        Some(part)
    }

    /// C `dbPutFieldLink`'s relink of `record.field` (`dbAccess.c:1170`,
    /// `:1208`): `dbDbRemoveLink` splits `record`'s set from the old target,
    /// then `dbDbAddLink` merges it with the new one. `adjacency` is the
    /// graph between the two calls — without the field's link.
    ///
    /// When the new target is on the side the split took away, the merge
    /// moves that side straight back, so its records are left in place and
    /// only the two steps' list and free-list effects are applied: the split
    /// set is not held, and [`Self::place`] may move a record only out of a
    /// held set.
    fn relink_field(
        &mut self,
        record: &[u8],
        field: &str,
        old: Option<&[u8]>,
        new: Option<&[u8]>,
        adjacency: &Adjacency,
    ) {
        self.link_removed(record, field);
        let part = old.and_then(|old| self.split_part(record, old, adjacency));
        if new.is_some() {
            self.link_added(record, field);
        }
        let Some(part) = part else {
            if let Some(new) = new {
                self.merge(record, new);
            }
            return;
        };
        let kept = self
            .real_set_of(record)
            .expect("split_part found record and old target in one set")
            .id;
        debug_assert!(
            part.iter()
                .all(|name| self.real_set_of(name).is_some_and(|set| set.id == kept)),
            "the split walk left the set it splits"
        );
        let split = self.make_set(Vec::new());
        let left: HashSet<&RecordName> = part.iter().collect();
        self.active
            .get_mut(&kept)
            .expect("every id in of_record names an active set")
            .members
            .retain(|name| !left.contains(name));
        if new.is_some_and(|new| left.iter().any(|name| name.as_ref() == new)) {
            self.active
                .get_mut(&kept)
                .expect("every id in of_record names an active set")
                .members
                .extend(part);
            let freed = self
                .active
                .remove(&split.id)
                .expect("make_set put the split set on the active list");
            self.free.push_back(freed.set);
            self.revision += 1;
            return;
        }
        self.place(part.iter().cloned(), split);
        self.active
            .get_mut(&split.id)
            .expect("make_set put the split set on the active list")
            .members = part;
        if let Some(new) = new {
            self.merge(record, new);
        }
    }

    /// Every set a registered record can be behind after `iocInit`.
    fn every_set(&self) -> Vec<Set> {
        self.active.values().map(|state| state.set).collect()
    }

    fn info(&self, id: u64, rows: &HashMap<usize, MutexInfo>) -> LockSetInfo {
        let state = &self.active[&id];
        LockSetInfo {
            id,
            members: state.members.clone(),
            refs: state.members.len() + state.set.many_holds.load(Ordering::Relaxed) as usize,
            locked: state.set.is_locked(),
            mutex: rows.get(&state.set.mutex_addr).cloned(),
        }
    }
}

/// Every row of the process mutex list, keyed by the address it reports —
/// which is [`LockSet::mutex_addr`] for a lock set's own mutex.
fn mutex_rows_by_addr() -> HashMap<usize, MutexInfo> {
    mutex_report(false)
        .shown
        .into_iter()
        .map(|info| (info.addr(), info))
        .collect()
}

/// One active lock set, as `dblsr` and `dbLockShowLocked` report it.
pub struct LockSetInfo {
    /// C's `lockSet::id`.
    pub id: u64,
    /// C's `lockRecordList`, in the order `dblsr` walks it.
    pub members: Vec<RecordName>,
    /// C's `lockSet::refcount`: one per member record, plus one for each
    /// [`PvDatabase::lock_records`] epoch currently holding this set.
    pub refs: usize,
    /// Whether the set's mutex cannot be taken right now — C's
    /// `epicsMutexTryLock` filter in `dbLockShowLocked`.
    pub locked: bool,
    /// The `epicsMutexShow` row for this set's mutex.
    pub mutex: Option<MutexInfo>,
}

/// What one `dblsr` / `dbLockShowLocked` call sees.
pub struct LockSetReport {
    /// C's `lockSetsActive`, in list order.
    pub active: Vec<LockSetInfo>,
    /// `ellCount(&lockSetsFree)`.
    pub free: usize,
}

/// The lock sets of one database — C's `lockSetsActive` and `lockSetsFree`.
///
/// Every record is behind exactly one set, and a DB link puts both of its
/// records behind the same one. Sets are created by
/// [`PvDatabase::build_lock_sets`] at IOC init, and after it for a name that
/// reaches [`PvDatabase::lock_record`] without one.
///
/// Nothing is ever destroyed: a merged-away set moves to the free list, and
/// its mutex must outlive it because a `'static` guard may still be unwinding
/// through it. That bounds memory by the record count, which is what C's own
/// free list does.
#[derive(Default)]
pub(crate) struct RecordLockRegistry {
    inner: std::sync::Mutex<Registry>,
    /// [`PvDatabase::set_lock_partners`], by canonical record name. A leaf
    /// lock: nothing is taken under it.
    partners: std::sync::Mutex<HashMap<RecordName, Vec<RecordName>>>,
}

impl RecordLockRegistry {
    /// For the database whose external puts are `link_puts`.
    pub(super) fn beside(link_puts: Arc<LinkPutQueue>) -> Self {
        Self {
            inner: std::sync::Mutex::new(Registry {
                link_puts,
                ..Registry::default()
            }),
            ..Self::default()
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Registry> {
        self.inner
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The partition's [`Registry::revision`], once `iocInit` has built it.
    fn built_revision(&self) -> Option<u64> {
        let registry = self.lock();
        registry.built().then_some(registry.revision)
    }

    fn partners_of(&self, record: &[u8]) -> Vec<RecordName> {
        self.partners
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .get(record)
            .cloned()
            .unwrap_or_default()
    }

    fn every_partner(&self) -> HashMap<RecordName, Vec<RecordName>> {
        self.partners
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone()
    }
}

impl PvDatabase {
    /// Build the lock sets — C `dbLockInitRecords` followed by the
    /// `dbLockSetMerge` every DB link performs as it is opened
    /// (`iocInit.c:178-179`, `dbDbLink.c:110`).
    ///
    /// Called where `iocInit` calls C's, ahead of the first `init_record`,
    /// which is why `dbLockShowLocked` on a loaded-but-not-initialised IOC
    /// reports `0` and `0` exactly as C's does: before this runs no record
    /// has a set (`lock_sets_built`).
    ///
    /// C merges incrementally because it cannot afford to recompute; the
    /// result is the same either way, because `dbLockSetSplit` is itself a
    /// reachability recomputation (`dbLock.c:710-717`). Doing it as C does —
    /// one set per record, then one merge per link — is what reproduces the
    /// free-list count, which a components-first construction would report as
    /// zero.
    ///
    /// C can merge set by set because nothing processes before `iocRun`. Here
    /// a driver's callback may, so the sets are built aside and published in
    /// one step (Rule C). `Partition::Whole`'s is the only set waited for;
    /// it keeps out everyone inside a record and every `MembershipHold`. The
    /// caller holds no set: its record would leave the one it holds.
    pub fn build_lock_sets(&self) {
        let Some(unbuilt) = self.gather_lock_sets() else {
            return;
        };
        let _out_of = unbuilt.acquire();
        if self.inner.record_locks.lock().built() {
            return;
        }
        let mut next = Registry {
            partition: Partition::Built,
            link_puts: self.inner.link_puts.clone(),
            ..Registry::default()
        };
        // C's `forEachRecord` order, which is both the order sets are minted
        // in (their ids) and the order links merge in (their member lists).
        let records = self.iterate_records();
        for (name, _) in &records {
            next.lock_record_of(name);
        }
        let mut edges: Vec<(&RecordName, RecordName)> = Vec::new();
        for (name, _) in &records {
            for (field, target) in self.db_links(name) {
                if let Some(field) = field {
                    next.link_added(name, &field);
                }
                edges.push((name, target));
            }
        }
        for (from, to) in edges {
            next.merge(from, &to);
        }
        // Held until every cell is stored: a thread in a set with a cell not
        // yet moved would go on to wait for `unbuilt` under it.
        let _into = hold_sorted(&next.every_set());
        #[cfg(test)]
        tests::graph_read(self);
        let mut registry = self.inner.record_locks.lock();
        // Read again under the lock that publishes: a partner declared since
        // the edges were read found no sets to join.
        for (record, partners) in self.inner.record_locks.every_partner() {
            for partner in partners {
                next.merge(&record, &partner);
            }
        }
        let moving = self.inner.link_puts.targets_move();
        for (name, lr) in registry.of_record.drain() {
            // A name that is no record keeps no cell; its locker re-checks.
            if let Some(cell) = next.of_record.get_mut(&name) {
                let set = cell.set();
                lr.store(set, &moving);
                unbuilt.forward_owed(&lr, set);
                *cell = lr;
            }
        }
        drop(moving);
        *registry = next;
    }

    /// C's `precord->lset != NULL`, which `dbLockInitRecords` makes true of
    /// every record at once.
    pub(crate) fn lock_sets_built(&self) -> bool {
        self.inner.record_locks.lock().built()
    }

    /// Owe an `iocInit`: put every record there is, and every one to come,
    /// behind the one set, which is returned; `None` once the sets are built.
    /// Each record's own is waited for with no other held, so a record that
    /// is processing holds this up and nothing else.
    pub(super) fn gather_lock_sets(&self) -> Option<Set> {
        #[cfg(debug_assertions)]
        assert!(
            SETS_HELD.with(std::cell::Cell::get) == 0,
            "the lock sets were built under a hold"
        );
        loop {
            let (whole, apart) = {
                let mut registry = self.inner.record_locks.lock();
                let whole = match registry.partition {
                    Partition::PerRecord => new_set(UNBUILT_SET_ID),
                    Partition::Whole(set) => set,
                    Partition::Built => return None,
                };
                registry.partition = Partition::Whole(whole);
                let apart: Vec<(RecordName, Arc<LockRecord>)> = registry
                    .of_record
                    .iter()
                    .filter(|(_, lr)| !std::ptr::eq(lr.set(), whole))
                    .map(|(name, lr)| (name.clone(), lr.clone()))
                    .collect();
                (whole, apart)
            };
            if apart.is_empty() {
                return Some(whole);
            }
            for (name, lr) in apart {
                let _own = lr.acquire();
                let mut registry = self.inner.record_locks.lock();
                if registry.built() {
                    return None;
                }
                registry.place([name], whole);
            }
        }
    }

    /// The cell `name` locks through.
    fn lock_record_of(&self, name: &[u8]) -> Arc<LockRecord> {
        self.inner.record_locks.lock().lock_record_of(name)
    }

    /// The records `record`'s DB links reach, canonicalised, and the
    /// partners its device declared ([`Self::set_lock_partners`]).
    ///
    /// Only a link that resolved to a LOCAL record merges: C reaches
    /// `dbLockSetMerge` from `dbDbInitLink`, and a target this IOC does not
    /// have falls through to `dbCaAddLink` instead (`dbLink.c:118-128`), which
    /// merges nothing. `record_link_fields` has already applied that same
    /// locality rule, so a CA link to a local record is a `Ca` link here
    /// and does not widen the set.
    fn db_link_targets(&self, record: &[u8]) -> Vec<RecordName> {
        self.db_links(record)
            .into_iter()
            .map(|(_, target)| target)
            .collect()
    }

    /// The record `record.field`'s DB link reaches, as
    /// [`Self::db_link_targets`] reports it.
    fn db_link_of(&self, record: &[u8], field: &str) -> Option<RecordName> {
        self.db_links(record)
            .into_iter()
            .find(|(name, _)| {
                name.as_deref()
                    .is_some_and(|name| name.eq_ignore_ascii_case(field))
            })
            .map(|(_, target)| target)
    }

    /// [`Self::db_link_targets`] with the field each DB link is in, in
    /// `link_ind` order; a lock partner has no field.
    fn db_links(&self, record: &[u8]) -> Vec<(Option<String>, RecordName)> {
        use crate::server::record::ParsedLink;
        self.record_link_fields(record)
            .into_iter()
            .filter_map(|(field, _, parsed)| match parsed {
                ParsedLink::Db(link) => {
                    // `DbLink::target` is where the record name stops and the
                    // channel filter begins — C reaches `dbLockSetMerge` with
                    // `dbChannelRecord(chan)` (`dbDbLink.c:94-109`), the record
                    // the whole `pvname` resolved to, so `SRC.[2]` merges into
                    // SRC's set exactly as `SRC` does. Matching on the raw text
                    // instead left every filtered reader in a set of its own,
                    // and a slice read outside the source's set can tear
                    // against the source's own processing.
                    let name = self
                        .resolve_alias(&link.target().record)
                        .unwrap_or_else(|| link.target().record.clone());
                    self.get_record_no_resolve(&name)
                        .map(|_| (Some(field), name))
                }
                _ => None,
            })
            .chain(
                self.inner
                    .record_locks
                    .partners_of(record)
                    .into_iter()
                    .filter(|name| self.get_record_no_resolve(name).is_some())
                    .map(|name| (None, name)),
            )
            .collect()
    }

    /// Put `record` behind one lock set with each of `partners`, as a DB
    /// link to it would, in place of the partners declared before.
    ///
    /// C has no such call. A StreamDevice protocol's `%(rec.FIELD)` formats
    /// put to and process other records from the bus callback, which in C
    /// holds no record; a device here holds its own record there, and a
    /// second set taken under it is an ABBA with a record redirecting back.
    ///
    /// Before [`Self::build_lock_sets`] this only records the edges, which
    /// the build merges. After it a partner gained merges its set with the
    /// record's, and for one dropped since the last call the seed's component
    /// is re-derived from the link graph, which splits it off unless
    /// something else still joins it. Either takes the sets in id order, so
    /// the caller holds none: the device declares its partners between the
    /// holds of an [`InitHold`](super::InitHold).
    pub(crate) fn set_lock_partners(
        &self,
        record: impl AsRef<[u8]>,
        partners: impl IntoIterator<Item = RecordName>,
    ) {
        let record = record.as_ref();
        let canonical = self
            .resolve_alias(record)
            .unwrap_or_else(|| RecordName::from(record));
        let partners: Vec<RecordName> = partners
            .into_iter()
            .map(|name| self.resolve_alias(&name).unwrap_or(name))
            .filter(|name| *name != canonical)
            .collect();
        let before = self
            .inner
            .record_locks
            .partners
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .insert(canonical.clone(), partners.clone())
            .unwrap_or_default();
        if !self.lock_sets_built() {
            return;
        }
        #[cfg(debug_assertions)]
        assert!(
            SETS_HELD.with(std::cell::Cell::get) == 0,
            "lock partners declared under a hold"
        );
        if before.iter().any(|name| !partners.contains(name)) {
            self.relink_lock_sets(&canonical, &RelinkScope::PartnerDropped);
            return;
        }
        // One declared before too: another thread's declaration of it may
        // still be waiting for the sets.
        for partner in &partners {
            self.join_lock_sets(&canonical, partner);
        }
    }

    /// C's `lockSetsActive` and `lockSetsFree` as `dblsr("*", n)` and
    /// `dbLockShowLocked(n)` read them.
    pub fn lock_set_report(&self) -> LockSetReport {
        let rows = mutex_rows_by_addr();
        let registry = self.inner.record_locks.lock();
        let mut listed: Vec<(u64, u64)> = registry
            .active
            .values()
            .map(|state| (state.listed, state.set.id))
            .collect();
        listed.sort_unstable();
        LockSetReport {
            active: listed
                .into_iter()
                .map(|(_, id)| registry.info(id, &rows))
                .collect(),
            free: registry.free.len(),
        }
    }

    /// The lock set one record is behind, or `None` when it has none —
    /// `dblsr`'s `if (!plockRecord) return 0;` before `iocInit`
    /// (`dbLock.c:900-901`).
    ///
    /// Does not create a set: asking about a record must not change the
    /// report.
    pub fn lock_set_of(&self, record: impl AsRef<[u8]>) -> Option<LockSetInfo> {
        let record = record.as_ref();
        let canonical = self
            .resolve_alias(record)
            .unwrap_or_else(|| RecordName::from(record));
        let rows = mutex_rows_by_addr();
        let registry = self.inner.record_locks.lock();
        let id = registry.real_set_of(&canonical)?.id;
        Some(registry.info(id, &rows))
    }

    /// The obligation to re-derive `record`'s lock set, taken out BEFORE a DB
    /// link field on it is written.
    ///
    /// `None` — no obligation — when the field is not a DBF link field, or
    /// when no lock sets exist yet: before `iocInit` C has no `lockRecord` to
    /// merge, so a `.db` load rewrites link text with nothing to maintain and
    /// [`PvDatabase::build_lock_sets`] does the whole job afterwards.
    ///
    /// Declare it ABOVE the record guard in the put body. Rust drops in
    /// reverse declaration order, so the record lock is down by the time the
    /// relink runs, which is the order the owner needs: it reads the link
    /// text of every record in the affected component.
    pub(crate) fn link_field_write<'a>(
        &'a self,
        record: &[u8],
        field: &str,
    ) -> Option<LockSetEdit<'a>> {
        let canonical = self
            .resolve_alias(record)
            .unwrap_or_else(|| RecordName::from(record));
        if !self.is_dbf_link_field(&canonical, field) {
            return None;
        }
        if !self.inner.record_locks.lock().built() {
            return None;
        }
        let old_target = self.db_link_of(&canonical, field);
        Some(LockSetEdit {
            db: self,
            record: canonical,
            scope: RelinkScope::LinkEdit {
                field: field.to_string(),
                old_target,
            },
        })
    }

    /// [`Self::link_field_write`]'s obligation for the links `fields`, which
    /// one post of `record`'s own stores: one relink for them all, since a
    /// field's old target may leave the set with another field's.
    pub(crate) fn link_fields_post<'a>(
        &'a self,
        record: &RecordName,
        fields: Vec<&'static str>,
    ) -> Option<LockSetEdit<'a>> {
        self.inner.record_locks.lock().built().then(|| LockSetEdit {
            db: self,
            record: record.clone(),
            scope: RelinkScope::Post(fields),
        })
    }

    /// Take what a change of the database's MEMBERSHIP needs before it is
    /// made: a record added or removed, or an alias that makes a link resolve
    /// to a record it did not resolve to before.
    ///
    /// After `iocInit` that is every set, in id order, with L46 under them: a
    /// link in any set may name `name`, and a thread that followed it to a
    /// record not yet in its set would take a second set out of id order.
    /// Before `iocInit` that is the one set there is, or where none is owed
    /// the set `name` is behind.
    ///
    /// The caller holds no set after `iocInit`.
    pub(super) fn hold_membership(
        &self,
        name: &[u8],
        change: Membership,
        site: &'static str,
    ) -> MembershipHold<'_> {
        loop {
            let (built, revision, cell, region) = {
                let mut registry = self.inner.record_locks.lock();
                let cell = if change == Membership::Joins {
                    Some(registry.lock_record_of(name))
                } else {
                    registry.of_record.get(name).cloned()
                };
                let mut region = match registry.partition {
                    Partition::PerRecord => Vec::new(),
                    Partition::Whole(set) => vec![set],
                    Partition::Built => registry.every_set(),
                };
                region.extend(cell.iter().map(|cell| cell.set()));
                (registry.built(), registry.revision, cell, region)
            };
            #[cfg(debug_assertions)]
            assert!(
                !built || SETS_HELD.with(std::cell::Cell::get) == 0,
                "`{site}` changed the database's records under a hold"
            );
            let held = hold_sorted(&region);
            let gate = self.lock_registration(site);
            let hold = MembershipHold {
                db: self,
                name: RecordName::from(name),
                cell,
                built,
                region,
                held,
                gate: Some(gate),
                seed: None,
                left: None,
                rebind: false,
            };
            let current = {
                let registry = self.inner.record_locks.lock();
                registry.built() == built
                    && (!built || registry.revision == revision)
                    && hold.holds_name(&registry)
            };
            if current {
                return hold;
            }
        }
    }

    /// **The single owner of the lock-set partition after `iocInit`.**
    ///
    /// A link put replays C's split and merge ([`Registry::relink_field`]);
    /// any other change re-derives the connected component `record` now sits
    /// in and re-partitions every set that component touches
    /// ([`Registry::repartition`]). See the module doc.
    ///
    /// Private, and reached by dropping a [`LockSetEdit`] or a lock partner;
    /// one gained is [`Self::join_lock_sets`]'s. A change of membership
    /// re-partitions from its [`MembershipHold`], which already holds every
    /// set.
    ///
    /// The sets are the records' data locks, so the region is taken before
    /// it is read and held while it is re-partitioned — C's `dbPutFieldLink`
    /// holds both `dbLockSetMerge` operands through `dbScanLockMany`
    /// (`dbAccess.c:1115-1123`, `dbLock.c:587-607`). The region is the
    /// seed's set and the sets of the records its links now reach. A link
    /// put or a post already holds them ([`Self::lock_with_link_targets`]
    /// takes them as `dbPutFieldLink` does), so its acquisition here is a
    /// re-entry; a partner declaration ([`Self::set_lock_partners`]) holds
    /// none, and takes them here in id order. The partition invariant puts
    /// every OTHER link of the region inside it; a target found outside is an
    /// invariant already broken, and the loop widens the region to it rather
    /// than move a record it does not hold.
    ///
    /// Sets are taken first and the registry lock under them, never the
    /// reverse; [`Registry::revision`] proves, under that lock, that the sets
    /// held are still the ones the region's records are behind.
    fn relink_lock_sets(&self, record: &[u8], scope: &RelinkScope) {
        let mut region: Vec<Set> = Vec::new();
        loop {
            let revision = {
                let registry = self.inner.record_locks.lock();
                // On every pass: with no set held, as a partner declaration
                // has, the seed moves until it is taken.
                if let Some(set) = registry.real_set_of(record)
                    && !region.iter().any(|held| std::ptr::eq(*held, set))
                {
                    region.push(set);
                }
                registry.revision
            };
            // The targets are read under the seed's set when a put holds it,
            // and the region's links are read again below under the region
            // either way; their sets come from the registry, not from a lock.
            let targets = self.db_link_targets(record);
            {
                let registry = self.inner.record_locks.lock();
                for target in &targets {
                    let Some(set) = registry.set_of_registered(target) else {
                        continue;
                    };
                    if !region.iter().any(|held| std::ptr::eq(*held, set)) {
                        region.push(set);
                    }
                }
            }
            let held = hold_sorted(&region);
            let members: Vec<RecordName> = {
                let registry = self.inner.record_locks.lock();
                region
                    .iter()
                    .filter_map(|set| registry.active.get(&set.id))
                    .flat_map(|state| state.members.iter().cloned())
                    .collect()
            };
            let without = match scope {
                RelinkScope::LinkEdit { field, .. } => Some((record, field.as_str())),
                _ => None,
            };
            let adjacency = self.db_link_adjacency_of(&members, without);
            let new_target = match scope {
                RelinkScope::LinkEdit { field, .. } => self.db_link_of(record, field),
                _ => None,
            };
            let posted: Vec<(&str, bool)> = match scope {
                RelinkScope::Post(fields) => fields
                    .iter()
                    .map(|field| (*field, self.db_link_of(record, field).is_some()))
                    .collect(),
                _ => Vec::new(),
            };
            #[cfg(test)]
            tests::graph_read(self);
            let mut registry = self.inner.record_locks.lock();
            if registry.revision != revision {
                drop(registry);
                drop(held);
                continue;
            }
            let outside: Vec<Set> = adjacency
                .values()
                .flat_map(DbLinks::neighbours)
                .filter_map(|name| registry.set_of_registered(name))
                .filter(|set| !region.iter().any(|held| std::ptr::eq(*held, *set)))
                .collect();
            if !outside.is_empty() {
                region.extend(outside);
                region.sort_unstable_by_key(|set| set.id);
                region.dedup_by_key(|set| set.id);
                drop(registry);
                drop(held);
                continue;
            }
            match scope {
                RelinkScope::LinkEdit { field, old_target } => registry.relink_field(
                    record,
                    field,
                    old_target.as_deref(),
                    new_target.as_deref(),
                    &adjacency,
                ),
                RelinkScope::PartnerDropped => registry.repartition(record, &adjacency, &region),
                RelinkScope::Post(_) => {
                    for (field, is_link) in posted {
                        registry.link_removed(record, field);
                        if is_link {
                            registry.link_added(record, field);
                        }
                    }
                    registry.repartition(record, &adjacency, &region)
                }
            }
            return;
        }
    }

    /// [`Self::relink_lock_sets`] for a lock partner gained. No set can split,
    /// so like C's `dbLockSetMerge` it reads no link, and the smaller set
    /// moves: every stream record comes here at its init, and all may end in
    /// one set.
    fn join_lock_sets(&self, record: &[u8], partner: &[u8]) {
        loop {
            // A record that comes later finds the declaration when its
            // [`MembershipHold`] settles.
            if self.get_record_no_resolve(partner).is_none() {
                return;
            }
            let sets = |registry: &Registry| {
                Some([
                    registry.real_set_of(record)?,
                    registry.set_of_registered(partner)?,
                ])
            };
            let Some(pair) = sets(&self.inner.record_locks.lock()) else {
                return;
            };
            // One shared set too: a link put may be splitting it, on a graph
            // it read before this declaration.
            let _held = hold_sorted(&pair);
            let mut registry = self.inner.record_locks.lock();
            let still = sets(&registry)
                .is_some_and(|now| now.iter().zip(&pair).all(|(a, b)| std::ptr::eq(*a, *b)));
            if !still {
                continue;
            }
            if std::ptr::eq(pair[0], pair[1]) {
                return;
            }
            let size = |set: Set| registry.active[&set.id].members.len();
            if size(pair[0]) < size(pair[1]) {
                registry.merge(partner, record);
            } else {
                registry.merge(record, partner);
            }
            return;
        }
    }

    /// The DB-link graph in both directions.
    ///
    /// Both because C's merge is undirected: `dbLockSetMerge(locker,
    /// plink->precord, target)` puts both endpoints behind one mutex
    /// regardless of which way the link points, and `dbLockSetSplit` walks
    /// `bklnk` as well as the record's own links (`dbLock.c:733-783`) for the
    /// same reason. A record that is only ever pointed AT is as much a member
    /// as the one pointing.
    fn db_link_adjacency(&self) -> Adjacency {
        let names: Vec<RecordName> = self.inner.records.read().keys().cloned().collect();
        self.db_link_adjacency_of(&names, None)
    }

    /// [`Self::db_link_adjacency`] over `names` only — the members of the
    /// sets a [`RelinkScope::LinkEdit`] relink holds — and without the
    /// `(record, field)` link `without` names. A target outside `names` still
    /// appears as a neighbour, which is how the relink notices a set it does
    /// not hold.
    fn db_link_adjacency_of(
        &self,
        names: &[RecordName],
        without: Option<(&[u8], &str)>,
    ) -> Adjacency {
        #[cfg(test)]
        tests::LINKS_READ_OF.with(|read| read.set(read.get() + names.len()));
        let mut adjacency: Adjacency = names
            .iter()
            .map(|name| (name.clone(), DbLinks::default()))
            .collect();
        for name in names {
            for (field, target) in self.db_links(name) {
                if without.is_some_and(|(record, skip)| {
                    name.as_ref() == record
                        && field
                            .as_deref()
                            .is_some_and(|field| field.eq_ignore_ascii_case(skip))
                }) {
                    continue;
                }
                adjacency
                    .entry(name.clone())
                    .or_default()
                    .out
                    .push(target.clone());
                adjacency
                    .entry(target)
                    .or_default()
                    .back
                    .push((name.clone(), field));
            }
        }
        adjacency
    }
}

/// One record's DB links and lock partners: its own, in `link_ind` order,
/// and those naming it — its `bklnk`, which [`Registry::walk_order`] puts in
/// the order they were added. A partner's entry has no field.
#[derive(Default)]
struct DbLinks {
    out: Vec<RecordName>,
    back: Vec<(RecordName, Option<String>)>,
}

impl DbLinks {
    fn neighbours(&self) -> impl Iterator<Item = &RecordName> {
        self.out
            .iter()
            .chain(self.back.iter().map(|(from, _)| from))
    }
}

type Adjacency = HashMap<RecordName, DbLinks>;

/// A DB link field write that has landed in the record but not yet in the
/// lock-set graph.
///
/// The token exists so that the illegal state — link text changed, partition
/// stale — cannot be constructed rather than merely being checked for. It is
/// minted by [`PvDatabase::link_field_write`], holds the only reference
/// through which [`PvDatabase::relink_lock_sets`] is reachable, and performs
/// the relink from its destructor, so no exit path of a put body can skip it.
#[must_use = "the lock-set graph is only re-derived when this is dropped;               binding it to `_` drops it immediately and relinks too early"]
pub(crate) struct LockSetEdit<'a> {
    db: &'a PvDatabase,
    record: RecordName,
    scope: RelinkScope,
}

impl Drop for LockSetEdit<'_> {
    fn drop(&mut self) {
        self.db.relink_lock_sets(&self.record, &self.scope);
    }
}

/// What becomes of the name [`PvDatabase::hold_membership`] holds.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Membership {
    /// It becomes a record.
    Joins,
    /// The record it names goes.
    Leaves,
    /// It becomes an alias.
    Aliases,
    /// The record it names has had its init: forward links may reach it.
    Opens,
}

/// [`PvDatabase::hold_membership`]'s hold, and the only way a record or an
/// alias becomes visible or a record goes: the partition is re-derived when
/// it is dropped, before any other thread can take the sets it holds, so a
/// name always resolves to a record behind the set it is processed under.
///
/// A by-name lock holding the set the name reached never sees the name
/// re-pointed under it either: that set is among the ones held.
#[must_use = "the sets are released and re-derived as soon as the hold is dropped"]
pub(super) struct MembershipHold<'a> {
    db: &'a PvDatabase,
    name: RecordName,
    cell: Option<Arc<LockRecord>>,
    built: bool,
    region: Vec<Set>,
    held: Vec<SetGuard>,
    gate: Option<super::RegistrationGate<'a>>,
    seed: Option<RecordName>,
    left: Option<Arc<RecordCell>>,
    /// Which record a forward link reaches has changed.
    rebind: bool,
}

impl MembershipHold<'_> {
    /// Whether the name still has the cell it had, behind a set held here.
    fn holds_name(&self, registry: &Registry) -> bool {
        match (registry.of_record.get(&self.name), &self.cell) {
            (None, None) => true,
            (Some(now), Some(held)) => {
                Arc::ptr_eq(now, held)
                    && self.region.iter().any(|set| std::ptr::eq(*set, held.set()))
            }
            _ => false,
        }
    }

    /// Publish `rec` as the record the name reaches, behind a set held here;
    /// refused as [`Self::alias`] refuses. C `createLockRecord` allocates the
    /// `lockRecord` INTO the record: the registry's answer for the name is
    /// the record's own cell, adopted before anyone reaches it.
    pub(super) fn join(&mut self, rec: &Arc<RecordCell>) -> bool {
        {
            let mut registry = self.db.inner.record_locks.lock();
            if !self.holds_name(&registry) {
                return false;
            }
            registry.adopt(&self.name, rec.lock_record());
        }
        self.seed = Some(self.name.clone());
        self.db
            .inner
            .records
            .write()
            .insert(self.name.clone(), rec.clone());
        true
    }

    /// Insert `node` as the name's alias node, unless the name was given a
    /// cell other than the one held. The registry is locked over the
    /// insertion, so a cell minted for the name is minted either before it,
    /// and refused here, or after, and its locker then sees the alias.
    pub(super) fn alias(&mut self, node: impl FnOnce() -> super::AliasNode) -> bool {
        let registry = self.db.inner.record_locks.lock();
        let unchanged = self.holds_name(&registry);
        if unchanged {
            let node = node();
            self.seed = Some(node.target.clone());
            self.rebind = true;
            self.db
                .inner
                .aliases
                .write()
                .insert(self.name.clone(), node);
        }
        unchanged
    }

    /// Take the record the name reaches out of the records map.
    pub(super) fn leave(&mut self) -> Option<Arc<RecordCell>> {
        let rec = self.db.inner.records.write().remove(&self.name)?;
        self.seed = Some(self.name.clone());
        self.left = Some(rec.clone());
        self.rebind = true;
        Some(rec)
    }

    /// Take out `alias`, an alias node of the record the name reaches.
    pub(super) fn unalias(&mut self, alias: &[u8]) -> bool {
        let mut aliases = self.db.inner.aliases.write();
        if aliases
            .get(alias)
            .is_none_or(|node| node.target != self.name)
        {
            return false;
        }
        aliases.remove(alias);
        self.seed = Some(self.name.clone());
        self.rebind = true;
        true
    }

    /// Let forward links reach `rec`, the record the name was given to.
    pub(super) fn open(&mut self, rec: &RecordCell) {
        rec.set_takes_forwards(true);
        self.rebind = true;
    }

    /// Let go of all but the set `rec`, the record that joined, is now behind.
    pub(super) fn keep(mut self, rec: &RecordCell) -> SetGuard {
        self.settle();
        rec.lock_record().acquire()
    }

    fn settle(&mut self) {
        self.gate = None;
        // Before the sets move: a record split off the removed one's set
        // must not reach its cell, which stays behind that set. A handle made
        // later would need the map to still answer the name.
        let left = self.left.take();
        let moved = self.seed.is_some();
        if self.rebind && (self.built || left.is_some()) {
            // The sweep takes sets one at a time, so out of id order unless
            // all of them are held.
            if !self.built {
                self.held.clear();
            }
            let records: Vec<Arc<RecordCell>> =
                self.db.inner.records.read().values().cloned().collect();
            for rec in &records {
                let mut inst = rec.write();
                if let Some(removed) = &left {
                    inst.release_link_targets_to(removed);
                }
                self.db.bind_forwards(&inst);
            }
        }
        if self.built
            && let Some(seed) = self.seed.take()
        {
            let adjacency = self.db.db_link_adjacency();
            self.db
                .inner
                .record_locks
                .lock()
                .repartition(&seed, &adjacency, &self.region);
        }
        if moved {
            self.db.link_targets_moved();
        }
    }
}

impl Drop for MembershipHold<'_> {
    fn drop(&mut self) {
        self.settle();
    }
}

/// Which sets a relink must hold, and which transition it makes — see
/// [`PvDatabase::relink_lock_sets`].
#[derive(Clone, PartialEq, Eq, Debug)]
enum RelinkScope {
    /// `field`, a link field of the seed, was written; the put holds the
    /// seed's set and the new target's. `old_target` is the record the
    /// field's DB link reached before the write — `dbDbRemoveLink`'s.
    LinkEdit {
        field: String,
        old_target: Option<RecordName>,
    },
    /// The seed's device declared its lock partners without one it had, with
    /// no set held.
    PartnerDropped,
    /// The seed's own post stored these link fields at once, holding what a
    /// put of each would hold. No put of C stores more than one.
    Post(Vec<&'static str>),
}

/// RAII guard for one record's lock set.
///
/// Held for the duration of a plain CA/PVA write — the `dbScanLock` +
/// `dbScanUnlock` pair around one `dbPutField`. `!Send`, so the compiler
/// refuses to let it live across an `.await` in any spawned future; see the
/// module doc.
#[must_use = "the lock set is released as soon as the guard is dropped"]
pub struct RecordWriteGuard {
    _guard: SetGuard,
}

impl RecordWriteGuard {
    /// The set this gate holds, for the frame that writes under it.
    #[inline(always)]
    pub(crate) fn set(&self) -> &SetGuard {
        &self._guard
    }
}

/// The set a process frame runs under: the one it took at its entry, or the
/// one its caller's frame already holds.
///
/// The second case counts nothing — no level on `depth`, no release — so the
/// set still reads as held exactly once to `unheld` (a breakpoint parks only
/// a thread that holds its set once). It is the caller's hold, borrowed for a
/// call that returns before the caller's guard drops.
pub(crate) enum FrameGate {
    Taken(RecordWriteGuard),
    Held(std::mem::ManuallyDrop<SetGuard>),
}

impl FrameGate {
    /// The gate of a recursive FLNK/OUT/CP frame or a transaction owner's:
    /// the set this thread holds already. A thread that does not hold it —
    /// which no caller is meant to be — takes it, as `write()` always did.
    #[inline(always)]
    pub(crate) fn of_held(lr: &LockRecord) -> Self {
        let set = lr.set();
        if set.owner.load(Ordering::Acquire) == thread_key() {
            return Self::Held(std::mem::ManuallyDrop::new(SetGuard::of(set)));
        }
        Self::Taken(RecordWriteGuard {
            _guard: lr.acquire(),
        })
    }

    /// [`Self::of_held`] for a thread that may hold no set: a device's
    /// callback thread, or its own record's hold that reaches another record.
    /// An unheld set is taken as [`PvDatabase::lock_instance`] takes it.
    pub(crate) fn of_instance(db: &PvDatabase, rec: &Arc<RecordCell>) -> Self {
        let set = rec.lock_record().set();
        if set.owner.load(Ordering::Acquire) == thread_key() {
            return Self::Held(std::mem::ManuallyDrop::new(SetGuard::of(set)));
        }
        Self::Taken(db.lock_instance(rec))
    }

    /// The set the frame writes under.
    #[inline(always)]
    pub(crate) fn set(&self) -> &SetGuard {
        match self {
            Self::Taken(gate) => gate.set(),
            Self::Held(set) => set,
        }
    }
}

/// A process frame's own record, reached through the set the frame holds.
///
/// **Invariant:** inside a process frame the record is read and written only
/// through this handle, whose `read`/`write` borrow under the frame's
/// [`SetGuard`] and never take the set, the thread key or the depth again.
/// `RecordCell::read`/`write` are for code that holds no frame; a frame
/// function takes a `InFrame` and has no `Arc<RecordCell>` to call them on.
/// The cell leaves only through [`Self::unframed`], which names the exit.
///
/// **Owner/gate:** [`FrameGate::frame`] — the one constructor, so a
/// `InFrame` exists only beside the gate that proves the set is held.
#[derive(Clone, Copy)]
pub(crate) struct InFrame<'a> {
    cell: &'a Arc<RecordCell>,
    set: &'a SetGuard,
}

impl<'a> InFrame<'a> {
    /// Shared access under the frame's set.
    #[inline(always)]
    pub(crate) fn read(&self) -> RecordRef<'a> {
        self.cell.read_held(self.set)
    }

    /// Exclusive access under the frame's set.
    #[inline(always)]
    pub(crate) fn write(&self) -> HeldMut<'a> {
        self.cell.write_in(self.set)
    }

    /// Name what this record's next cycle reads, for the scan walk.
    #[inline(always)]
    pub(crate) fn publish_hints(&self) {
        self.read().publish_hints(self.cell.lock_record().hints());
    }

    /// The set the frame holds, which a link target merged into it is read
    /// under without taking it again.
    #[inline(always)]
    /// C `dbProcess`'s trace prologue (`dbAccess.c:519-526`): a TPRO record
    /// turns its set's trace on, unless it is on already, until its
    /// [`Self::trace_exit`]. Whether this pass prints.
    pub(crate) fn trace_enter(&self, tpro: bool) -> bool {
        let trace = &self.set.set.trace;
        if tpro && trace.load(Ordering::Relaxed) == 0 {
            trace.store(Arc::as_ptr(self.cell) as usize, Ordering::Relaxed);
        }
        trace.load(Ordering::Relaxed) != 0
    }

    /// C `dbProcess`'s `if (set_trace) *ptrace = 0;` (`dbAccess.c:620-621`).
    /// The trace is on in the set the pass entered, as C's `ptrace` names it.
    /// A resumed frame has the one a relink at a stop moved its record to; the
    /// other is [`Kept`].
    pub(crate) fn trace_exit(&self) {
        let own = self.set.set;
        let mine = |set: &Set| set.trace.load(Ordering::Relaxed) == Arc::as_ptr(self.cell) as usize;
        let on = if own.kept_by_park() {
            KEPT.with_borrow(|kept| kept.sets.iter().copied().find(mine))
        } else {
            Some(own).filter(mine)
        };
        if let Some(set) = on {
            set.trace.store(0, Ordering::Relaxed);
        }
    }

    pub(crate) fn set(&self) -> &'a SetGuard {
        self.set
    }

    /// The record's process plan — fixed at construction, so no lock.
    #[inline(always)]
    pub(crate) fn process_plan(&self) -> &'a crate::server::record::record_instance::ProcessPlan {
        self.cell.process_plan()
    }

    /// The record type's declaration — fixed at construction, so no lock.
    #[inline(always)]
    pub(crate) fn rdes(&self) -> &'a crate::server::record::record_instance::RecordDesc {
        self.cell.rdes()
    }

    /// The cell, for work that leaves the frame — a spawn, a name for
    /// another set. Reading or writing through it is a bypass of the gate.
    #[inline(always)]
    pub(crate) fn unframed(&self) -> &'a Arc<RecordCell> {
        self.cell
    }

    /// Whether [`Self::run_owed_callbacks`] may have any to run: a member of
    /// the frame's set is owed one, or its records may be in another.
    #[inline(always)]
    pub(crate) fn callbacks_owed(&self) -> bool {
        self.set.set.release_owed.load(Ordering::Relaxed) & (OWED_CALLBACKS | KEPT_BY_PARK) != 0
    }

    /// The driver callbacks this record was owed inside its dset call
    /// ([`owe_callback`]), run in arrival order now the call has returned.
    /// The record's borrow must be down and its device back.
    #[cold]
    #[inline(never)]
    pub(crate) fn run_owed_callbacks(&self) {
        run_callbacks_owed_to(self.cell);
    }
}

impl FrameGate {
    /// The handle a frame function takes for `rec`, which this gate holds.
    #[inline(always)]
    pub(crate) fn frame<'a>(&'a self, rec: &'a Arc<RecordCell>) -> InFrame<'a> {
        debug_assert!(self.set().holds(rec.lock_record()));
        InFrame {
            cell: rec,
            set: self.set(),
        }
    }
}

/// RAII guard for the lock sets of a declared record set — the `DBManyLocker`
/// equivalent.
///
/// Acquired by [`PvDatabase::lock_records`] over every member record of a
/// multi-record transaction (QSRV atomic group PUT/GET, pvalink atomic
/// scan-on-update epoch) and held across the whole member loop. While alive,
/// every plain write to any record of any of those sets blocks.
#[must_use = "the locked epoch ends as soon as the guard is dropped"]
pub struct ManyRecordWriteGuard {
    guards: Vec<SetGuard>,
}

impl ManyRecordWriteGuard {
    /// Count `guards` as the locked list C's `dbScanLockMany` adds a reference
    /// for (`dbLock.c:404`); [`Drop`] gives the references back before the
    /// sets are released.
    fn new(guards: Vec<SetGuard>) -> Self {
        for guard in &guards {
            guard.set.many_holds.fetch_add(1, Ordering::Relaxed);
        }
        Self { guards }
    }
}

impl Drop for ManyRecordWriteGuard {
    fn drop(&mut self) {
        for guard in &self.guards {
            guard.set.many_holds.fetch_sub(1, Ordering::Relaxed);
        }
    }
}

impl PvDatabase {
    /// Acquire the lock set of a single record — the `dbScanLock(precord)`
    /// analogue.
    ///
    /// `record` is alias-resolved here and nowhere else: this is the single
    /// owner of "which lock set does this name name", so an alias and its
    /// target always reach the same set and no caller has to resolve first to
    /// make that true. Resolution borrows — a name that is not an alias, which
    /// is every name in a database that declares none, reaches the lookup
    /// without a copy of itself being made. The hold is kept only if `record`
    /// still resolves under it as it did when its set was picked:
    /// [`Self::add_alias`] re-points a name while holding the set it reached.
    ///
    /// **Blocks the calling thread** when another thread holds the set. A
    /// thread that already holds it recurses, as C's recursive `epicsMutex`
    /// does — which is not optional once a set spans a whole link component,
    /// because processing a record and then its link target takes one mutex
    /// twice.
    pub fn lock_record(&self, record: impl AsRef<[u8]>) -> RecordWriteGuard {
        let record = record.as_ref();
        loop {
            let resolved = self.resolve_alias(record);
            let lr = self.lock_record_of(resolved.as_deref().unwrap_or(record));
            let guard = lr.acquire();
            if self.holds_as_resolved(&[record], &[(resolved, lr.set())]) {
                return RecordWriteGuard { _guard: guard };
            }
        }
    }

    /// C `dbScanLock(precord)` itself — the gate taken by a caller that
    /// already holds the record, which in C is the only form there is.
    ///
    /// Prefer it to [`Self::lock_record`] wherever the record is in hand. It
    /// reads the record's own cell and takes the set's mutex, and does
    /// nothing else; reaching the same set by name costs an alias lookup plus
    /// a hash of the record name under the registry mutex, twice. On the
    /// process path — which always has the record, having just read it out of
    /// the records map — that was 0.85 us of a 11.5 us calc cycle, measured
    /// on 2000 records at 10 Hz.
    pub fn lock_instance(&self, rec: &Arc<RecordCell>) -> RecordWriteGuard {
        RecordWriteGuard {
            _guard: rec.lock_record().acquire(),
        }
    }

    /// Acquire the lock sets covering a set of records — the `DBManyLock` /
    /// `DBManyLocker` equivalent, C's `dbScanLockMany` (`dbLock.c:384-440`).
    ///
    /// Every name is alias-resolved, mapped to its lock set, then the sets are
    /// sorted by id and de-duplicated before any is taken. Sorting gives two
    /// overlapping transactions the same acquisition order so they cannot
    /// deadlock; de-duplication is C's own — several member records commonly
    /// share one set, and `dbScanLockMany` skips the repeats (`:399-402`).
    ///
    /// The returned [`ManyRecordWriteGuard`] must be held for the whole
    /// transaction. Each set it holds reports one extra ref while it lives,
    /// which is the `+1` C's locked list adds.
    ///
    /// Names that do not resolve to a record still get a set, matching
    /// `dbLockerAlloc`, which accepts the record pointers it is given without
    /// a liveness re-check.
    pub fn lock_records<I, S>(&self, records: I) -> ManyRecordWriteGuard
    where
        I: IntoIterator<Item = S>,
        S: AsRef<[u8]>,
    {
        let records: Vec<RecordName> = records
            .into_iter()
            .map(|record| RecordName::from(record.as_ref()))
            .collect();
        loop {
            let resolved = self.resolve_sets(&records);
            let guards: Vec<SetGuard> = in_lock_order(&resolved)
                .iter()
                .map(|set| set.acquire())
                .collect();
            // `dbLockUpdateRefs(locker, 0)` (`dbLock.c:432-436`): if a merge
            // moved any member, or `add_alias` re-pointed one, while the sets
            // were being taken, release everything and start again. Each
            // member against the set taken for it, as C compares each ref: a
            // member that moved into another taken set left its own emptied,
            // on the free list, and no reference may be counted on that
            // (`dbLock.c:571`).
            if self.holds_as_resolved(&records, &resolved) {
                return ManyRecordWriteGuard::new(guards);
            }
            drop(guards);
        }
    }

    /// C `dbPutFieldLink`'s `dbScanLockMany` (`dbAccess.c:1115-1123`): the
    /// sets of `record` and of the local record each of `links` reaches.
    ///
    /// Taken again when what a link reaches changed before `record`'s set was
    /// held. Once it is, a [`MembershipHold`] waits for it, so no target can
    /// appear that the relink would have to take under it.
    pub(super) fn lock_with_link_targets<'l>(
        &self,
        record: &RecordName,
        links: impl Iterator<Item = &'l crate::server::record::ParsedLink> + Clone,
    ) -> ManyRecordWriteGuard {
        let targets = || -> Vec<RecordName> {
            links
                .clone()
                .filter_map(|link| self.local_link_target(link))
                .collect()
        };
        loop {
            let reached = targets();
            let held = self.lock_records(reached.iter().chain(std::iter::once(record)));
            if targets() == reached {
                return held;
            }
        }
    }

    /// Each of `records`' alias target, if any, and the set it is behind.
    fn resolve_sets(&self, records: &[RecordName]) -> Vec<(Option<RecordName>, Set)> {
        let cells: Vec<(Option<RecordName>, Arc<LockRecord>)> = records
            .iter()
            .map(|record| {
                let target = self.resolve_alias(record);
                let cell = self.lock_record_of(target.as_ref().unwrap_or(record));
                (target, cell)
            })
            .collect();
        #[cfg(test)]
        if let Some(step) = tests::AFTER_RESOLVE.take() {
            step(self);
        }
        cells
            .into_iter()
            .map(|(target, cell)| (target, cell.set()))
            .collect()
    }

    /// Whether each of `records` still resolves as `resolved` resolved it and
    /// is behind the set `resolved` names for it. Sets are never freed, so
    /// one of another database's can never pass for one of this one's.
    fn holds_as_resolved(
        &self,
        records: &[impl AsRef<[u8]>],
        resolved: &[(Option<RecordName>, Set)],
    ) -> bool {
        let unmoved = {
            let aliases = self.inner.aliases.read();
            records.iter().zip(resolved).all(|(record, (target, _))| {
                aliases.get(record.as_ref()).map(|node| &node.target) == target.as_ref()
            })
        };
        unmoved && {
            let registry = self.inner.record_locks.lock();
            records.iter().zip(resolved).all(|(record, (target, set))| {
                let name = target.as_deref().unwrap_or(record.as_ref());
                registry
                    .of_record
                    .get(name)
                    .is_some_and(|lr| std::ptr::eq(lr.set(), *set))
            })
        }
    }
}

/// `resolved`'s sets in id order, each once — `dbScanLockMany`'s order
/// (`dbLock.c:399-402`).
fn in_lock_order(resolved: &[(Option<RecordName>, Set)]) -> Vec<Set> {
    let mut sets: Vec<Set> = resolved.iter().map(|(_, set)| *set).collect();
    sets.sort_unstable_by_key(|set| set.id);
    sets.dedup_by_key(|set| set.id);
    sets
}

/// C `DBManyLock` (`dbLockerAlloc`, `dbLock.c:353-382`): a fixed list of
/// records whose lock sets [`PvDatabase::lock_many`] takes. The sets are
/// worked out on the first lock and kept, as C keeps the locker's refs
/// across `dbScanLockMany` calls, until a lock finds a record behind a set
/// it did not plan.
pub struct ManyLock {
    records: Vec<RecordName>,
    plan: std::sync::Mutex<Option<Arc<ManyLockPlan>>>,
}

struct ManyLockPlan {
    /// The [`RecordLockRegistry`] planned in, by address.
    registry: usize,
    revision: u64,
    /// Each record's alias target, if any, and the set it was behind.
    records: Vec<(Option<RecordName>, Set)>,
    /// `records`' sets in id order, each once.
    sets: Vec<Set>,
}

impl ManyLock {
    pub fn new<I, S>(records: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: AsRef<[u8]>,
    {
        Self {
            records: records
                .into_iter()
                .map(|record| RecordName::from(record.as_ref()))
                .collect(),
            plan: std::sync::Mutex::new(None),
        }
    }

    pub fn records(&self) -> &[RecordName] {
        &self.records
    }
}

impl std::fmt::Debug for ManyLock {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ManyLock")
            .field("records", &self.records)
            .finish_non_exhaustive()
    }
}

impl PvDatabase {
    /// [`Self::lock_records`] over `lock`'s records, through the sets its
    /// plan names. The plan is reused while this database's partition is at
    /// the `Registry::revision` it was made under, but a hold is kept only
    /// once each record is found behind the set planned for it, as
    /// `dbScanLockMany` re-checks each ref (`dbLock.c:432-436`); otherwise it
    /// is given back and the plan made again. Before `iocInit` it is
    /// `lock_records`.
    pub fn lock_many(&self, lock: &ManyLock) -> ManyRecordWriteGuard {
        loop {
            let Some(plan) = self.many_lock_plan(lock) else {
                return self.lock_records(&lock.records);
            };
            let guards: Vec<SetGuard> = plan.sets.iter().map(|set| set.acquire()).collect();
            if self.holds_as_resolved(&lock.records, &plan.records) {
                return ManyRecordWriteGuard::new(guards);
            }
            drop(guards);
            let mut kept = lock
                .plan
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if kept.as_ref().is_some_and(|kept| Arc::ptr_eq(kept, &plan)) {
                *kept = None;
            }
        }
    }

    fn many_lock_plan(&self, lock: &ManyLock) -> Option<Arc<ManyLockPlan>> {
        let registry = std::ptr::from_ref(&self.inner.record_locks).addr();
        let revision = self.inner.record_locks.built_revision()?;
        if let Some(plan) = lock
            .plan
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .as_ref()
            .filter(|plan| plan.registry == registry && plan.revision == revision)
        {
            return Some(plan.clone());
        }
        let records = self.resolve_sets(&lock.records);
        let sets = in_lock_order(&records);
        let plan = Arc::new(ManyLockPlan {
            registry,
            revision,
            records,
            sets,
        });
        *lock
            .plan
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(plan.clone());
        Some(plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::CaResult;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::Duration;

    // These are plain `#[test]`s, not `#[tokio::test]`s, and that is forced
    // rather than stylistic: the gate blocks the calling *thread*, so a
    // contending waiter has to be a real thread. Parking one on a
    // `current_thread` runtime's only worker would wedge the runtime instead
    // of demonstrating exclusion. Being reactor-free they also run on the exec
    // backend and add no site to this file's RTEMS-EXEC-MODEL-ALLOW census.

    /// Long enough that a non-blocking (broken) gate would have let the
    /// contender through, short enough not to dominate the suite.
    const SETTLE: Duration = Duration::from_millis(50);

    impl RecordLockRegistry {
        /// Which set `record` is behind right now, without creating one.
        fn set_id_of(&self, record: &[u8]) -> Option<u64> {
            self.lock().real_set_of(record).map(|set| set.id)
        }
    }

    thread_local! {
        /// Runs once in [`PvDatabase::resolve_sets`], between resolving the
        /// names and reading their sets.
        pub(super) static AFTER_RESOLVE: std::cell::Cell<Option<fn(&PvDatabase)>> =
            const { std::cell::Cell::new(None) };
        /// Runs once in this thread's next relink or build, between reading
        /// the link graph and locking the registry to apply it.
        static GRAPH_READ: std::cell::Cell<Option<Box<dyn FnOnce(&PvDatabase)>>> =
            const { std::cell::Cell::new(None) };
        /// The records whose links this thread has read for a relink.
        pub(super) static LINKS_READ_OF: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
    }

    pub(super) fn graph_read(db: &PvDatabase) {
        if let Some(step) = GRAPH_READ.take() {
            step(db);
        }
    }

    /// Declare `partner` as `record`'s on another thread once `apply`, a
    /// relink or a build, has read the graph. `apply` goes on when that
    /// thread has declared it or waits for the set `partner` was behind.
    fn declared_while_applying(
        db: &PvDatabase,
        record: &'static str,
        partner: &'static str,
        apply: impl FnOnce(),
    ) {
        let set = db.lock_record_of(partner.as_bytes()).set();
        let (tx, declaring) = std::sync::mpsc::channel();
        GRAPH_READ.set(Some(Box::new(move |db| {
            let db = db.clone();
            let thread = std::thread::spawn(move || {
                db.set_lock_partners(record, [RecordName::from(partner)]);
            });
            while !thread.is_finished() && !waited_for(set) {
                std::thread::yield_now();
            }
            tx.send(thread).unwrap();
        })));
        apply();
        declaring.recv().unwrap().join().unwrap();
    }

    /// A link put's merge of `second`'s set into `first`'s.
    fn merge(db: &PvDatabase, first: &[u8], second: &[u8]) {
        let sets = [first, second].map(|name| db.lock_record_of(name).set());
        let _held = hold_sorted(&sets);
        db.inner.record_locks.lock().merge(first, second);
    }

    /// A database that owes an `iocInit`.
    fn loading() -> PvDatabase {
        let db = PvDatabase::new();
        db.begin_load().unwrap();
        db
    }

    fn unbuilt(db: &PvDatabase) -> Set {
        match db.inner.record_locks.lock().partition {
            Partition::Whole(set) => set,
            _ => panic!("no iocInit is owed"),
        }
    }

    /// A single-record gate excludes a concurrent same-record locker.
    #[test]
    fn lock_record_excludes_same_record() {
        let db = PvDatabase::new();
        let order = Arc::new(AtomicUsize::new(0));

        let g = db.lock_record("ai:1");

        let db2 = db.clone();
        let order2 = order.clone();
        let h = std::thread::spawn(move || {
            let _g2 = db2.lock_record("ai:1");
            // This must observe the first holder having released (1).
            order2.fetch_add(10, Ordering::SeqCst);
        });

        // Give the spawned thread time to block on the gate.
        std::thread::sleep(SETTLE);
        // First holder still owns the gate: counter untouched.
        assert_eq!(order.load(Ordering::SeqCst), 0);
        order.fetch_add(1, Ordering::SeqCst);
        drop(g);

        h.join().unwrap();
        assert_eq!(order.load(Ordering::SeqCst), 11);
    }

    /// `lock_records` blocks a plain single-record write to a member.
    #[test]
    fn lock_records_excludes_single_member_write() {
        let db = PvDatabase::new();
        let many = db.lock_records(["g:a", "g:b", "g:c"]);

        let db2 = db.clone();
        let acquired = Arc::new(AtomicUsize::new(0));
        let acquired2 = acquired.clone();
        let h = std::thread::spawn(move || {
            // Plain write to a member must block until `many` drops.
            let _g = db2.lock_record("g:b");
            acquired2.store(1, Ordering::SeqCst);
        });

        std::thread::sleep(SETTLE);
        assert_eq!(
            acquired.load(Ordering::SeqCst),
            0,
            "single-member write must block while ManyRecordWriteGuard is held"
        );

        drop(many);
        h.join().unwrap();
        assert_eq!(acquired.load(Ordering::SeqCst), 1);
    }

    /// Two overlapping `lock_records` sets acquire in canonical order
    /// and therefore cannot deadlock even with reversed input order.
    ///
    /// With blocking gates a violated order wedges both threads outright,
    /// which is why this runs the two sets on real threads and joins them
    /// under a bounded wait rather than trusting a scheduler yield.
    #[test]
    fn lock_records_overlapping_sets_no_deadlock() {
        let db = PvDatabase::new();
        let done = Arc::new(AtomicUsize::new(0));

        let handles: Vec<_> = [["x", "y", "z"], ["z", "y", "x"]]
            .into_iter()
            .map(|set| {
                let db = db.clone();
                let done = done.clone();
                std::thread::spawn(move || {
                    for _ in 0..500 {
                        // Reversed input order on one side — sort makes the
                        // real acquisition order identical, so no deadlock.
                        let _g = db.lock_records(set);
                        std::thread::yield_now();
                    }
                    done.fetch_add(1, Ordering::SeqCst);
                })
            })
            .collect();

        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while done.load(Ordering::SeqCst) < 2 {
            assert!(
                std::time::Instant::now() < deadline,
                "overlapping lock_records sets must not deadlock"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
        for h in handles {
            h.join().unwrap();
        }
    }

    /// An epoch over a record set excludes a second epoch that shares
    /// any record until the first guard drops — and overlapping sets
    /// listed in opposite orders never deadlock (sorted acquisition).
    #[test]
    fn overlapping_epochs_are_mutually_exclusive_and_deadlock_free() {
        let db = PvDatabase::new();
        let a = vec!["RECA".to_string(), "RECB".to_string()];
        // Opposite order on purpose — sorted acquisition must still
        // make this safe.
        let b = vec!["RECB".to_string(), "RECC".to_string()];

        let guard_a = db.lock_records(&a);

        // A second epoch sharing RECB must not be acquirable while
        // `guard_a` is alive.
        let db2 = db.clone();
        let entered = Arc::new(AtomicUsize::new(0));
        let entered2 = entered.clone();
        let handle = std::thread::spawn(move || {
            let _guard_b = db2.lock_records(&b);
            entered2.store(1, Ordering::SeqCst);
        });

        std::thread::sleep(SETTLE);
        assert_eq!(
            entered.load(Ordering::SeqCst),
            0,
            "epoch B must block on shared RECB"
        );

        drop(guard_a);
        handle.join().expect("epoch B thread");
        assert_eq!(entered.load(Ordering::SeqCst), 1);
    }

    /// Two non-overlapping epochs run concurrently — no false
    /// serialisation. Taking the second on *this* thread while the first is
    /// still held is the assertion: a gate keyed too coarsely would
    /// self-deadlock here rather than merely being slow.
    #[test]
    fn disjoint_epochs_do_not_block_each_other() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let _g1 = db.lock_records(&["X1".to_string()]);
        // Disjoint set: must acquire immediately without blocking.
        let _g2 = db.lock_records(&["X2".to_string()]);
    }

    /// One name reaches one set, and two unlinked records reach two — C's
    /// state straight after `dbLockInitRecords`, before any link merges.
    #[test]
    fn a_name_reaches_one_set_and_two_unlinked_records_reach_two() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        assert!(
            std::ptr::eq(
                db.lock_record_of(b"REC:A").set(),
                db.lock_record_of(b"REC:A").set()
            ),
            "the same canonical name must map to the same lock set"
        );
        assert!(
            !std::ptr::eq(
                db.lock_record_of(b"REC:A").set(),
                db.lock_record_of(b"REC:B").set()
            ),
            "records no link joins must not share a lock set"
        );
    }

    /// Boundary: a [`ManyLock`] planned before a merge moved one of its
    /// records into another set holds that set after it.
    #[test]
    fn a_many_lock_planned_before_a_merge_holds_the_merged_set() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        db.lock_record_of(b"ML:C");
        let lock = ManyLock::new(["ML:A", "ML:B"]);
        drop(db.lock_many(&lock));
        merge(&db, b"ML:C", b"ML:A");
        let merged = db.lock_record_of(b"ML:C").set();

        let held = db.lock_many(&lock);
        assert!(
            merged.is_locked() && merged.owner.load(Ordering::Relaxed) == thread_key(),
            "ML:A is behind ML:C's set since the merge"
        );
        drop(held);
        assert!(!merged.is_locked());
    }

    /// Boundary: a name re-pointed after the planner resolved it, and the
    /// partition revision moved before the plan was kept, is planned again
    /// rather than locked through the set it used to reach.
    #[test]
    fn a_name_re_pointed_while_a_many_lock_is_planned_is_planned_again() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let old = db.lock_record_of(b"RP:OLD").set();
        let new = db.lock_record_of(b"RP:NEW").set();
        db.inner.aliases.write().insert(
            RecordName::from("RP:AL"),
            super::super::AliasNode {
                target: RecordName::from("RP:OLD"),
                order: 0,
            },
        );
        AFTER_RESOLVE.set(Some(|db| {
            db.inner
                .aliases
                .write()
                .get_mut(b"RP:AL".as_slice())
                .unwrap()
                .target = RecordName::from("RP:NEW");
            db.inner.record_locks.lock().revision += 1;
        }));

        let held = db.lock_many(&ManyLock::new(["RP:AL"]));
        assert!(
            new.is_locked() && new.owner.load(Ordering::Relaxed) == thread_key(),
            "RP:AL reaches RP:NEW's set since the re-point"
        );
        assert!(!old.is_locked());
        drop(held);
        assert!(!new.is_locked());
    }

    /// Boundary: a [`ManyLock`] planned before `add_alias` and locked while
    /// it waits for its sets holds the name's own set, since the name is no
    /// alias yet, and the alias target's once it is.
    #[test]
    fn a_many_lock_across_an_add_alias_holds_the_set_the_name_reaches() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        for name in ["AW:STALL", "AW:Y"] {
            ready(db.add_record(name, Box::new(AiRecord::new(0.0)))).expect("add_record");
        }
        db.build_lock_sets();
        let stall = db.lock_record_of(b"AW:STALL").set();
        let target = db.lock_record_of(b"AW:Y").set();
        let stray = db.lock_record_of(b"AW:AL").set();
        let lock = ManyLock::new(["AW:AL"]);
        drop(db.lock_many(&lock));
        assert!(stall.id < target.id && stall.id < stray.id);

        let stalled = db.lock_record("AW:STALL");
        std::thread::scope(|s| {
            let adding = s.spawn(|| ready(db.add_alias("AW:AL", "AW:Y")));
            while !waited_for(stall) {
                assert!(!adding.is_finished(), "add_alias left a set out");
                std::thread::yield_now();
            }
            assert_eq!(db.resolve_alias("AW:AL"), None);
            let held = db.lock_many(&lock);
            assert_eq!(stray.owner.load(Ordering::Relaxed), thread_key());
            assert!(!target.is_locked());
            drop(held);
            drop(stalled);
            adding.join().unwrap().expect("add_alias");
        });

        let held = db.lock_many(&lock);
        assert_eq!(target.owner.load(Ordering::Relaxed), thread_key());
        assert!(!stray.is_locked());
        drop(held);
    }

    /// `name` with `link` as its `FLNK`.
    fn add_linking(db: &PvDatabase, name: &str, link: &str) {
        use crate::server::records::ao::AoRecord;
        let load = super::super::RecordLoad::from_common_fields(vec![(
            "FLNK".to_string(),
            crate::types::EpicsValue::String(link.into()),
        )]);
        ready(db.add_loaded_record(name, Box::new(AoRecord::default()), load))
            .expect("add_loaded_record");
    }

    fn add_ao(db: &PvDatabase, name: &str) -> CaResult<()> {
        use crate::server::records::ao::AoRecord;
        ready(db.add_record(name, Box::new(AoRecord::default())))
    }

    /// Boundary: a name some link already spells becomes a record or an alias
    /// only with the link's set held, and is behind that set when it does.
    #[test]
    fn a_name_a_link_spells_appears_under_the_link_s_set() {
        let changes: [(&str, bool, fn(&PvDatabase) -> CaResult<()>); 3] = [
            ("add_record", false, |db| add_ao(db, "NA:B")),
            ("add_record again", true, |db| add_ao(db, "NA:B")),
            ("add_alias", false, |db| ready(db.add_alias("NA:B", "NA:C"))),
        ];
        let name = "NA:B";
        for (change, removed, make) in changes {
            let db = PvDatabase::new();
            add_linking(&db, "NA:A", name);
            add_ao(&db, "NA:C").unwrap();
            if removed {
                add_ao(&db, name).unwrap();
            }
            db.build_lock_sets();
            assert_eq!(ready(db.remove_record(name)), removed);

            let linking = db.lock_record_of(b"NA:A").set();
            let held = db.lock_record("NA:A");
            std::thread::scope(|s| {
                let changing = s.spawn(|| make(&db));
                while !waited_for(linking) {
                    assert!(!changing.is_finished(), "{change} left NA:A's set out");
                    std::thread::yield_now();
                }
                assert!(
                    !db.has_name_no_resolve(name.as_bytes()),
                    "{change}: {name} is reachable under a hold of NA:A"
                );
                drop(held);
                changing.join().unwrap().expect(change);
            });

            let target = db.resolve_alias(name).unwrap_or_else(|| name.into());
            assert_eq!(
                db.inner.record_locks.set_id_of(&target),
                db.inner.record_locks.set_id_of(b"NA:A"),
                "{change}"
            );
        }
    }

    /// Boundary: a record whose creation waits for its sets has its name
    /// already, and it alone.
    #[test]
    fn a_name_is_taken_while_its_record_is_created() {
        let db = PvDatabase::new();
        add_ao(&db, "NT:A").unwrap();
        db.build_lock_sets();
        let set = db.lock_record_of(b"NT:A").set();
        let held = db.lock_record("NT:A");
        std::thread::scope(|s| {
            let adding = s.spawn(|| add_ao(&db, "NT:B"));
            while !waited_for(set) {
                assert!(!adding.is_finished());
                std::thread::yield_now();
            }
            let simple = ready(db.add_pv("NT:B", crate::types::EpicsValue::Long(0)));
            for second in [simple, add_ao(&db, "NT:B")] {
                let refusal = second.expect_err("NT:B is being created").to_string();
                assert!(
                    refusal.contains("already registered as a record"),
                    "{refusal}"
                );
            }
            ready(db.add_pv("NT:C", crate::types::EpicsValue::Long(0))).expect("NT:C is free");
            drop(held);
            adding.join().unwrap().expect("add_record");
        });
        assert!(ready(db.remove_record("NT:B")));
        ready(db.add_pv("NT:B", crate::types::EpicsValue::Long(0))).expect("NT:B is free again");
    }

    /// Boundary: a record whose add began before `iocInit` built the
    /// partition, and that is published after, joins the partition.
    #[test]
    fn an_add_that_build_lock_sets_overtakes_joins_the_partition() {
        let db = loading();
        add_linking(&db, "BO:A", "BO:B");
        let held = unbuilt(&db).acquire();
        std::thread::scope(|s| {
            let building = s.spawn(|| db.build_lock_sets());
            while waiting(unbuilt(&db)) < 1 {
                assert!(!building.is_finished());
                std::thread::yield_now();
            }
            let adding = s.spawn(|| add_ao(&db, "BO:B"));
            while waiting(unbuilt(&db)) < 2 {
                assert!(!adding.is_finished());
                std::thread::yield_now();
            }
            drop(held);
            building.join().unwrap();
            adding.join().unwrap().expect("add_record");
        });
        let set = db.inner.record_locks.set_id_of(b"BO:B");
        assert!(set.is_some());
        assert_eq!(set, db.inner.record_locks.set_id_of(b"BO:A"));
    }

    /// Boundary: a link's target that is added after the link was resolved
    /// and before its record's set is held is behind the hold as well.
    #[test]
    fn a_link_target_added_while_it_is_locked_is_locked() {
        let db = PvDatabase::new();
        add_ao(&db, "LT:A").unwrap();
        db.build_lock_sets();
        AFTER_RESOLVE.set(Some(|db| {
            std::thread::scope(|s| s.spawn(|| add_ao(db, "LT:B")).join().unwrap())
                .expect("add_record");
        }));
        let link = crate::server::record::parse_output_link_v2("LT:B");
        let held = db.lock_with_link_targets(&"LT:A".into(), std::iter::once(&link));
        for name in ["LT:A", "LT:B"] {
            let set = db.lock_record_of(name.as_bytes()).set();
            assert_eq!(set.owner.load(Ordering::Relaxed), thread_key(), "{name}");
        }
        drop(held);
    }

    /// Records are removed and re-added while other threads process the
    /// records that link to them, and the links move: no cycle wedges, and
    /// none reaches a record before its `init_record(1)`.
    #[test]
    fn re_adding_a_record_under_processing_neither_wedges_nor_shows_it_uninitialised() {
        use crate::server::record::{FieldDesc, ProcessOutcome, Record};
        use crate::types::EpicsValue;
        use std::sync::atomic::AtomicBool;

        const PAIRS: usize = 6;
        const RE_ADDS: usize = 200;
        static EARLY: AtomicBool = AtomicBool::new(false);
        static DONE: AtomicBool = AtomicBool::new(false);
        #[derive(Default)]
        struct Target {
            up: bool,
        }
        impl Record for Target {
            fn record_type(&self) -> &'static str {
                "re_add_target"
            }
            fn init_record(&mut self, pass: u8) -> CaResult<()> {
                self.up |= pass == 1;
                Ok(())
            }
            fn process(&mut self) -> CaResult<ProcessOutcome> {
                if !self.up {
                    EARLY.store(true, Ordering::Relaxed);
                }
                Ok(ProcessOutcome::complete())
            }
            fn get_field(&self, _name: &str) -> Option<EpicsValue> {
                None
            }
            fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
                Ok(())
            }
            fn declared_fields(&self) -> &'static [FieldDesc] {
                &[]
            }
        }
        let add = |db: &PvDatabase, name: &str| {
            ready(db.add_record(name, Box::new(Target::default()))).expect("add_record")
        };

        let db = Arc::new(PvDatabase::new());
        for i in 0..PAIRS {
            add_linking(&db, &format!("RA:A{i}"), &format!("RA:B{i}"));
            add(&db, &format!("RA:B{i}"));
        }
        db.build_lock_sets();
        ready(db.initialize_link_locality());
        for i in 0..PAIRS {
            let db = Arc::clone(&db);
            std::thread::spawn(move || {
                let name = format!("RA:A{i}");
                while !DONE.load(Ordering::Relaxed) {
                    let mut visited = super::super::ProcStack::new();
                    let _ = db.process_record_with_links_sync(name.as_bytes(), &mut visited);
                    std::thread::yield_now();
                }
            });
        }
        // Unscoped, so that a wedge fails the test instead of its join.
        let (re_added, re_adds) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut random = 88_172_645_463_325_252_u64;
            for _ in 0..RE_ADDS {
                random ^= random << 13;
                random ^= random >> 7;
                random ^= random << 17;
                let name = format!("RA:B{}", random % PAIRS as u64);
                assert!(ready(db.remove_record(&*name)));
                add(&db, &name);
                // Moving a link leaves sets in every id order.
                if random & 64 != 0 {
                    let from = format!("RA:A{}", (random >> 8) % PAIRS as u64);
                    let link = EpicsValue::String(name.as_str().into());
                    ready(db.put_record_field_from_ca_no_notify(&*from, "FLNK", link))
                        .expect("a link put");
                }
                re_added.send(()).unwrap();
            }
        });
        let wedged_at = (0..RE_ADDS).find_map(|n| {
            let ended = re_adds.recv_timeout(fact_budget::FACT_BUDGET);
            ended.err().map(|why| (n, why))
        });
        DONE.store(true, Ordering::Relaxed);
        assert_eq!(
            wedged_at, None,
            "re-adding a record wedged against the processing threads"
        );
        assert!(!EARLY.load(Ordering::Relaxed), "processed before pass 1");
    }

    /// How many threads are waiting to take `set`.
    fn waiting(set: Set) -> usize {
        WAITS
            .lock()
            .takers()
            .filter(|taker| std::ptr::eq(taker.taking.load(Ordering::Acquire), set))
            .count()
    }

    fn waited_for(set: Set) -> bool {
        waiting(set) > 0
    }

    /// Boundary: `add_alias` re-points a name only under the set the name
    /// reaches, so a group transaction holding that set finishes on it.
    #[test]
    fn add_alias_waits_for_a_transaction_holding_the_name_s_set() {
        use crate::server::records::ai::AiRecord;

        let db = PvDatabase::new();
        ready(db.add_record("AH:Y", Box::new(AiRecord::new(0.0)))).expect("add_record");
        db.build_lock_sets();
        let lock = ManyLock::new(["AH:AL"]);
        let held = db.lock_many(&lock);
        let stray = db.lock_record_of(b"AH:AL").set();
        let target = db.lock_record_of(b"AH:Y").set();
        assert_eq!(stray.owner.load(Ordering::Relaxed), thread_key());

        std::thread::scope(|s| {
            let adding = s.spawn(|| ready(db.add_alias("AH:AL", "AH:Y")));
            while !waited_for(stray) {
                assert!(!adding.is_finished(), "add_alias returned under the hold");
                std::thread::yield_now();
            }
            assert_eq!(
                db.resolve_alias("AH:AL"),
                None,
                "AH:AL was re-pointed under a transaction holding its set"
            );
            drop(held);
            adding.join().unwrap().expect("add_alias");
        });

        let held = db.lock_many(&lock);
        assert_eq!(target.owner.load(Ordering::Relaxed), thread_key());
        assert!(!stray.is_locked());
        drop(held);
    }

    /// Boundary: a name given a cell after it was held with none is not made
    /// an alias through that hold, since the cell's locker may be inside it.
    #[test]
    fn a_name_given_a_cell_after_its_hold_is_not_aliased_through_it() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let node = || super::super::AliasNode {
            target: RecordName::from("NC:Y"),
            order: 0,
        };
        let hold = || db.hold_membership(b"NC:AL", Membership::Aliases, "a_test");
        let mut unminted = hold();
        std::thread::scope(|s| {
            s.spawn(|| drop(db.lock_record("NC:AL"))).join().unwrap();
        });
        assert!(!unminted.alias(node));
        assert_eq!(db.resolve_alias("NC:AL"), None);
        drop(unminted);

        assert!(hold().alias(node));
        assert_eq!(db.resolve_alias("NC:AL"), Some(RecordName::from("NC:Y")));
    }

    /// Boundary: a by-name locker waiting on a name's set, which its holder
    /// re-points to an alias, holds the alias target's set once it gets in.
    #[test]
    fn a_locker_waiting_on_a_re_pointed_name_holds_its_new_target_s_set() {
        fn holds_target(db: &PvDatabase) -> bool {
            db.lock_record_of(b"AQ:Y")
                .set()
                .owner
                .load(Ordering::Relaxed)
                == thread_key()
        }
        let lockers: [(&str, fn(&PvDatabase) -> bool); 3] = [
            ("lock_record", |db| {
                let _held = db.lock_record("AQ:AL");
                holds_target(db)
            }),
            ("lock_records", |db| {
                let _held = db.lock_records(["AQ:AL"]);
                holds_target(db)
            }),
            ("lock_many", |db| {
                let _held = db.lock_many(&ManyLock::new(["AQ:AL"]));
                holds_target(db)
            }),
        ];
        for (locker, locks) in lockers {
            let db = PvDatabase::new();
            db.build_lock_sets();
            let stray = db.lock_record_of(b"AQ:AL").set();
            let holding = db.lock_record("AQ:AL");
            std::thread::scope(|s| {
                let waiting = s.spawn(|| locks(&db));
                while !waited_for(stray) {
                    assert!(!waiting.is_finished(), "{locker} took a held set");
                    std::thread::yield_now();
                }
                db.inner.aliases.write().insert(
                    RecordName::from("AQ:AL"),
                    super::super::AliasNode {
                        target: RecordName::from("AQ:Y"),
                        order: 0,
                    },
                );
                drop(holding);
                assert!(
                    waiting.join().unwrap(),
                    "{locker} holds AQ:AL's own set, not AQ:Y's"
                );
            });
        }
    }

    /// One [`ManyLock`] shared by two databases at the same revision holds
    /// each database's own set for its record.
    #[test]
    fn a_many_lock_shared_by_two_databases_holds_each_one_s_set() {
        let first = PvDatabase::new();
        let second = PvDatabase::new();
        let lock = ManyLock::new(["TD:A"]);
        let mut ours = Vec::new();
        for db in [&first, &second] {
            db.build_lock_sets();
            ours.push(db.lock_record_of(b"TD:A").set());
        }
        assert_eq!(
            first.inner.record_locks.built_revision(),
            second.inner.record_locks.built_revision()
        );

        for (db, own, other) in [
            (&first, ours[0], ours[1]),
            (&second, ours[1], ours[0]),
            (&first, ours[0], ours[1]),
        ] {
            let held = db.lock_many(&lock);
            assert_eq!(own.owner.load(Ordering::Relaxed), thread_key());
            assert!(!other.is_locked());
            drop(held);
        }
    }

    /// A second epoch overlapping the first on one thread recurses rather
    /// than wedging. C's refusal (`cantProceed("dbScanLockMany(%p) already
    /// locked...")`, `dbLock.c:392-395`) is about re-using ONE `dbLocker`,
    /// which has no analogue here — every call builds its own — while the
    /// overlap itself is what C's recursive `epicsMutex` absorbs.
    #[test]
    fn a_second_overlapping_epoch_on_one_thread_recurses() {
        let db = PvDatabase::new();
        let _epoch = db.lock_records(&["RE:A".to_string(), "RE:B".to_string()]);
        let _overlapping = db.lock_records(&["RE:B".to_string(), "RE:C".to_string()]);
    }

    /// `dbScanLock` recurses because `epicsMutex` must (`epicsMutex.h:16`,
    /// `:38`), and once a lock set spans a link component the port has no
    /// choice either: processing a record and then its link target is this
    /// sequence with two different names behind one mutex.
    #[test]
    fn re_taking_one_record_s_set_recurses_like_db_scan_lock() {
        let db = PvDatabase::new();
        let _held = db.lock_record("RE:SELF");
        let _again = db.lock_record("RE:SELF");
    }

    /// The recursion is per THREAD: a second thread still blocks, and the
    /// depth the first one built up does not let it through early.
    #[test]
    fn recursion_does_not_let_a_second_thread_in() {
        let db = PvDatabase::new();
        let outer = db.lock_record("RE:DEPTH");
        let inner = db.lock_record("RE:DEPTH");

        let db2 = db.clone();
        let entered = Arc::new(AtomicUsize::new(0));
        let entered2 = entered.clone();
        let h = std::thread::spawn(move || {
            let _g = db2.lock_record("RE:DEPTH");
            entered2.store(1, Ordering::SeqCst);
        });

        std::thread::sleep(SETTLE);
        assert_eq!(entered.load(Ordering::SeqCst), 0, "outer level still held");
        drop(inner);
        std::thread::sleep(SETTLE);
        assert_eq!(
            entered.load(Ordering::SeqCst),
            0,
            "one release of two must not hand the set over"
        );
        drop(outer);
        h.join().unwrap();
        assert_eq!(entered.load(Ordering::SeqCst), 1);
    }

    /// A set finds its `epicsMutexShow` row by its own mutex's address, so
    /// every set gets a row of its own and a mutex created anywhere else —
    /// including in this file — is never mistaken for a set's.
    #[test]
    fn every_set_reports_the_row_of_its_own_mutex() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        for name in ["MS:1", "MS:2", "MS:3"] {
            drop(db.lock_record(name));
        }
        let decoy: PriorityInheritanceMutex<()> =
            PriorityInheritanceMutex::new((), CMutex::LockSet);

        let mut claimed = std::collections::HashSet::new();
        for set in db.lock_set_report().active {
            let row = set
                .mutex
                .unwrap_or_else(|| panic!("set {} has no row", set.id));
            assert_eq!(row.file(), file!(), "a set's mutex is created here");
            assert_ne!(
                row.addr(),
                decoy.registered_addr(),
                "set {} claimed a mutex that is not a lock set's",
                set.id
            );
            assert!(claimed.insert(row.addr()), "two sets claim one row");
        }
        drop(decoy);
    }

    /// `RecordCell::read_in` rides the set its caller holds when the target
    /// is in that set — C's `dbScanLock` on a member of the held set is a
    /// recursion, which the port skips outright — and takes the target's own
    /// set when it is not.
    #[test]
    fn read_in_rides_the_held_set_and_takes_another() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let [reader, linked, apart] = ["RI:A", "RI:B", "RI:C"].map(|name| joined_cell(&db, name));
        merge(&db, b"RI:A", b"RI:B");

        let gate = db.lock_instance(&reader);
        let mut held = reader.write_in(gate.set());
        let (_, set) = held.split();
        assert!(
            linked.read_in(set).rides_held_set(),
            "a record of the held set must be read without a second hold"
        );
        assert!(
            !apart.read_in(set).rides_held_set(),
            "a record of another set must take that set"
        );
    }

    /// The set is released with the guard, so the ordinary sequential
    /// pattern — lock, write, drop, lock again — is untouched.
    #[test]
    fn the_set_is_released_when_the_guard_drops() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        drop(db.lock_record("RE:SEQ"));
        drop(db.lock_record("RE:SEQ"));
        drop(db.lock_records(&["RE:SEQ".to_string()]));
        // And a disjoint pair may be held together on one thread.
        let _a = db.lock_record("RE:ONE");
        let _b = db.lock_record("RE:TWO");
    }

    /// A record cell as `add_loaded_record` hands it to the registry:
    /// adopted, not yet in the records map, no lock taken through it.
    fn unadopted_cell(name: &str) -> Arc<crate::server::record::RecordCell> {
        use crate::server::record::{RecordCell, RecordInstance};
        use crate::server::records::calc::CalcRecord;
        RecordCell::new(
            RecordInstance::new(name, CalcRecord::default()),
            0,
            false,
            None,
        )
    }

    fn joined_cell(db: &PvDatabase, name: &str) -> Arc<crate::server::record::RecordCell> {
        let cell = unadopted_cell(name);
        let mut hold = db.hold_membership(name.as_bytes(), Membership::Joins, "a_test");
        assert!(hold.join(&cell));
        assert_eq!(
            cell.lock_record().set().owner.load(Ordering::Relaxed),
            thread_key()
        );
        drop(hold);
        cell
    }

    fn adopted_cell(db: &PvDatabase, name: &str) -> Arc<crate::server::record::RecordCell> {
        let cell = unadopted_cell(name);
        db.inner
            .record_locks
            .lock()
            .adopt(name.as_bytes(), cell.lock_record());
        cell
    }

    /// Boundary: a `cvt_dbaddr` owed to a set by a resolve that found the
    /// record busy follows the record when a merge moves it. The emptied set
    /// goes to the free list, where nothing holds it until `Registry::make_set`
    /// hands it out again, and then its drain skips a record no longer in it:
    /// an entry left there is never run.
    #[test]
    fn an_owed_cvt_dbaddr_follows_its_record_through_a_merge() {
        use crate::server::record::{RecordCell, RecordInstance};
        use crate::server::records::acalcout::AcalcoutRecord;
        use crate::types::EpicsValue;
        let db = PvDatabase::new();
        db.build_lock_sets();
        let cell = RecordCell::new(
            RecordInstance::new("OW:CALC", AcalcoutRecord::new()),
            0,
            false,
            None,
        );
        {
            let mut hold = db.hold_membership(b"OW:CALC", Membership::Joins, "a_test");
            assert!(hold.join(&cell));
        }
        db.lock_record_of(b"OW:B");
        let amem = |cell: &RecordCell| cell.read().record.get_field("AMEM");

        let busy = cell.write();
        assert_eq!(cell.resolve_addr("AA"), Some(1));
        merge(&db, b"OW:B", b"OW:CALC");
        drop(busy);
        assert_eq!(
            db.inner.record_locks.set_id_of(b"OW:CALC"),
            db.inner.record_locks.set_id_of(b"OW:B"),
            "the record moved to the surviving set"
        );
        assert_eq!(amem(&cell), Some(EpicsValue::Long(8)));
    }

    /// Per-operation PVA creates on a busy set owe its record one
    /// `cvt_dbaddr`, not one each (`RecordCell::cvt_resolved`).
    #[epics_macros_rs::epics_test]
    async fn repeated_creates_on_a_busy_set_owe_once() {
        use crate::server::database::filters::db_channel_create;
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::records::acalcout::AcalcoutRecord;
        use crate::types::EpicsValue;
        let db = IocBuilder::new()
            .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
            .db_string(
                r#"record(acalcout, "M") {}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let cell = db.get_record("M").unwrap();
        let busy = cell.write();
        for _ in 0..50 {
            db_channel_create(&db, b"M.AA").unwrap();
        }
        let owed = cell.lock_record().set().owed.lock().unwrap().len();
        drop(busy);
        assert_eq!(owed, 1);
        assert_eq!(db.get_pv("M.AMEM").unwrap(), EpicsValue::Long(8));
    }

    /// C `cvt_dbaddr` recomputes `no_elements` per create when `SIZE=NUSE`
    /// (`aCalcoutRecord.c:627-631`), so a create after a `NUSE` put sees it.
    #[epics_macros_rs::epics_test]
    async fn size_nuse_count_follows_a_runtime_nuse() {
        use crate::server::database::filters::db_channel_create;
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::records::acalcout::AcalcoutRecord;
        use crate::types::EpicsValue;
        let db = IocBuilder::new()
            .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
            .db_string(
                r#"record(acalcout, "M") { field(NELM, "10") field(NUSE, "4") field(SIZE, "NUSE") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let cell = db.get_record("M").unwrap();
        assert_eq!(cell.no_elements("AA"), Some(4));
        db.put_pv("M.NUSE", EpicsValue::Long(7)).await.unwrap();
        db_channel_create(&db, b"M.AA").unwrap();
        assert_eq!(cell.no_elements("AA"), Some(7));
    }

    /// Boundary: a create that finds the record busy, which cannot run
    /// `cvt_dbaddr`'s count, still counts the window the last `dbPut` of
    /// `SIZE` or `NUSE` left — on a field already resolved and on a fresh one.
    #[epics_macros_rs::epics_test]
    async fn a_busy_create_counts_the_last_put_window() {
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::records::acalcout::AcalcoutRecord;
        use crate::types::EpicsValue;
        let db = IocBuilder::new()
            .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
            .db_string(
                r#"record(acalcout, "M") { field(NELM, "10") field(NUSE, "4") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let cell = db.get_record("M").unwrap();
        assert_eq!(cell.resolve_addr("AA"), Some(10));
        db.put_pv("M.SIZE", EpicsValue::String("NUSE".into()))
            .await
            .unwrap();
        let busy = cell.write();
        assert_eq!(cell.resolve_addr("AA"), Some(4));
        assert_eq!(cell.resolve_addr("BB"), Some(4));
        drop(busy);
        db.put_pv("M.NUSE", EpicsValue::Long(6)).await.unwrap();
        let busy = cell.write();
        assert_eq!(cell.resolve_addr("AA"), Some(6));
        drop(busy);
    }

    /// Boundary: a type off the `.dbd` tables that names no
    /// `Record::dbaddr_capacity_inputs` has a busy create count what a put to
    /// any field left, here a plain one; one that names its input settles
    /// after a put there, as a declared type does.
    #[epics_macros_rs::epics_test]
    async fn an_off_table_type_recounts_after_a_counted_put() {
        use crate::error::{CaError, CaResult};
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::record::{FieldDesc, Record};
        use crate::types::{DbFieldType, EpicsValue};
        static FIELDS: [FieldDesc; 2] = [
            FieldDesc::new("BUF", DbFieldType::Double, false),
            FieldDesc::new("N", DbFieldType::Long, false),
        ];
        /// `BUF` counts `N`; the type is `.1` and names `.2` its inputs.
        struct Window(i32, &'static str, Option<&'static [&'static str]>);
        impl Record for Window {
            fn record_type(&self) -> &'static str {
                self.1
            }
            fn get_field(&self, name: &str) -> Option<EpicsValue> {
                match name {
                    "BUF" => Some(EpicsValue::DoubleArray(vec![0.0].into())),
                    "N" => Some(EpicsValue::Long(self.0)),
                    _ => None,
                }
            }
            fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
                let ("N", EpicsValue::Long(n)) = (name, value) else {
                    return Err(CaError::FieldNotFound(name.into()));
                };
                self.0 = n;
                Ok(())
            }
            fn dbaddr_capacity_inputs(&self) -> Option<&'static [&'static str]> {
                self.2
            }
            fn declared_fields(&self) -> &'static [FieldDesc] {
                &FIELDS
            }
            fn declared_dbaddr_fields(&self) -> Option<&'static [&'static str]> {
                Some(&["BUF"])
            }
            fn dbaddr_capacity(&self, field: &str) -> Option<u32> {
                (field == "BUF").then_some(self.0 as u32)
            }
        }
        let db = IocBuilder::new()
            .register_record_type("window", || Box::new(Window(2, "window", None)))
            .register_record_type("windown", || Box::new(Window(2, "windown", Some(&["N"]))))
            .db_string(
                r#"record(window, "W") {} record(windown, "V") {}"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        for name in ["W", "V"] {
            let cell = db.get_record(name).unwrap();
            assert_eq!(cell.resolve_addr("BUF"), Some(2), "{name}");
            db.put_pv_no_process(&format!("{name}.N"), EpicsValue::Long(5))
                .await
                .unwrap();
            let busy = cell.write();
            assert_eq!(cell.resolve_addr("BUF"), Some(5), "{name}");
            drop(busy);
        }
    }

    /// Boundary: a named input the lean store could write — a plain
    /// `DBF_DOUBLE` slot of a declared field — takes the general arm, which
    /// re-reads the counts; the unnamed sibling keeps the lean arm. A static
    /// restore stores the input raw through its slot, and recounts too.
    #[epics_macros_rs::epics_test]
    async fn a_slotted_capacity_input_takes_the_general_put() {
        use crate::error::{CaError, CaResult};
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::record::dbd_generated::slots::waveform;
        use crate::server::record::record_instance::{PutAddr, PutFn};
        use crate::server::record::{DeclaredStore, FieldSlot, Record, SlotMut, SlotRef};
        use crate::types::EpicsValue;
        /// A waveform whose VAL counts SDLY, with SDLY and HASH slotted:
        /// both are plain fields of the base `.dbd`.
        struct Sized {
            sdly: f64,
            hash: u32,
        }
        impl Record for Sized {
            fn record_type(&self) -> &'static str {
                "waveform"
            }
            fn get_field(&self, name: &str) -> Option<EpicsValue> {
                match name {
                    "VAL" => Some(EpicsValue::DoubleArray(vec![0.0].into())),
                    "SDLY" => Some(EpicsValue::Double(self.sdly)),
                    "HASH" => Some(EpicsValue::ULong(self.hash)),
                    _ => None,
                }
            }
            fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
                match (name, value) {
                    ("SDLY", EpicsValue::Double(v)) => self.sdly = v,
                    ("HASH", EpicsValue::ULong(v)) => self.hash = v,
                    _ => return Err(CaError::FieldNotFound(name.into())),
                }
                Ok(())
            }
            fn dbaddr_capacity(&self, field: &str) -> Option<u32> {
                (field == "VAL").then_some(self.sdly as u32)
            }
            fn dbaddr_capacity_inputs(&self) -> Option<&'static [&'static str]> {
                Some(&["SDLY"])
            }
            fn slot_ref(&self, slot: FieldSlot) -> Option<SlotRef<'_>> {
                match slot {
                    waveform::SDLY => Some(SlotRef::F64(&self.sdly)),
                    waveform::HASH => Some(SlotRef::U32(&self.hash)),
                    _ => None,
                }
            }
            fn slot_mut(&mut self, slot: FieldSlot) -> Option<SlotMut<'_>> {
                match slot {
                    waveform::SDLY => Some(SlotMut::F64(&mut self.sdly)),
                    waveform::HASH => Some(SlotMut::U32(&mut self.hash)),
                    _ => None,
                }
            }
            fn declared_store(&self, slot: FieldSlot) -> Option<DeclaredStore> {
                self.slot_ref(slot).map(|_| DeclaredStore::Member)
            }
        }
        let db = IocBuilder::new()
            .register_record_type("waveform", || Box::new(Sized { sdly: 0.0, hash: 0 }))
            .db_string(
                r#"record(waveform, "S") { field(SDLY, "2") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let cell = db.get_record("S").unwrap();
        assert!(matches!(
            PutAddr::resolve_in(&cell, "HASH").put(),
            PutFn::U32(_)
        ));
        assert_eq!(PutAddr::resolve_in(&cell, "SDLY").put(), PutFn::General);
        assert_eq!(cell.resolve_addr("VAL"), Some(2));
        db.put_pv_no_process("S.HASH", EpicsValue::ULong(9))
            .await
            .unwrap();
        db.put_pv_no_process("S.SDLY", EpicsValue::Double(5.0))
            .await
            .unwrap();
        let busy = cell.write();
        assert_eq!(cell.resolve_addr("VAL"), Some(5));
        drop(busy);
        db.put_pv_static("S.SDLY", "7").await.unwrap();
        let busy = cell.write();
        assert_eq!(cell.resolve_addr("VAL"), Some(7));
        drop(busy);
    }

    /// Boundary: a store no `special()` follows — a device post, a static
    /// restore — re-reads the counts as a `dbPut` does, for each input.
    #[epics_macros_rs::epics_test]
    async fn a_post_or_restore_of_a_capacity_input_recounts() {
        use crate::server::ioc_builder::IocBuilder;
        use crate::server::records::acalcout::AcalcoutRecord;
        use crate::types::EpicsValue;
        let db = IocBuilder::new()
            .register_record_type("acalcout", || Box::new(AcalcoutRecord::new()))
            .db_string(
                r#"record(acalcout, "M") { field(NELM, "10") field(NUSE, "4") }"#,
                &std::collections::HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        let cell = db.get_record("M").unwrap();
        let counted = || {
            let _busy = cell.write();
            cell.resolve_addr("AA")
        };
        assert_eq!(counted(), Some(10));
        db.put_pv_menu_index("M.SIZE", 1).await.unwrap();
        assert_eq!(counted(), Some(4), "SIZE restore");
        db.post_fields("M", vec![("NUSE".into(), EpicsValue::Long(6))])
            .unwrap();
        assert_eq!(counted(), Some(6), "NUSE post");
        db.put_pv_static("M.NUSE", "7").await.unwrap();
        assert_eq!(counted(), Some(7), "NUSE restore");
        db.put_pv_array_static("M.NUSE", EpicsValue::Long(3))
            .unwrap();
        assert_eq!(counted(), Some(3), "NUSE array restore");
    }

    /// Boundary: while `iocInit` is owed every record of a database, a name
    /// that is none, and a record that has been locked, are behind its one
    /// set, which is no other database's and to a report no set.
    #[test]
    fn before_the_build_a_database_has_one_set_of_its_own() {
        let [db, other] = [(); 2].map(|_| loading());
        let set = unbuilt(&db);
        for name in ["AD:A", "AD:B"] {
            add_ao(&db, name).unwrap();
            let cell = db.get_record(name).unwrap();
            drop(db.lock_instance(&cell));
            drop(db.lock_record(name));
            assert!(std::ptr::eq(cell.lock_record().set(), set));
            assert_eq!(db.inner.record_locks.set_id_of(name.as_bytes()), None);
        }
        drop(db.lock_record("AD:NONE"));
        assert!(std::ptr::eq(db.lock_record_of(b"AD:NONE").set(), set));
        assert!(!std::ptr::eq(unbuilt(&other), set));
        assert_eq!(db.lock_set_report().active.len(), 0);

        db.build_lock_sets();
        for name in ["AD:A", "AD:B"] {
            let cell = db.get_record(name).unwrap();
            assert_eq!(
                db.inner.record_locks.set_id_of(name.as_bytes()),
                Some(cell.lock_record().set().id)
            );
        }
        assert!(!set.is_locked());
    }

    /// Boundary: a thread that holds one end of a DB link when `iocInit`
    /// builds the sets reaches the other end, and then a target it did not
    /// hold while the build waits for it; both ends are behind one set after.
    #[test]
    fn a_thread_processing_a_link_pair_does_not_wedge_the_build() {
        let db = loading();
        add_ao(&db, "PB:A").unwrap();
        add_linking(&db, "PB:B", "PB:A");
        // The target first, so that it is first in the order of set ids.
        drop(db.lock_record("PB:A"));
        let (held_tx, held) = std::sync::mpsc::channel();
        let (done_tx, done) = std::sync::mpsc::channel();
        let processing = {
            let db = db.clone();
            let done_tx = done_tx.clone();
            std::thread::spawn(move || {
                let target = db.get_record("PB:A").unwrap();
                let mut from = db.lock_record("PB:B");
                held_tx.send(()).unwrap();
                loop {
                    while !waited_for(from.set().set) {
                        std::thread::yield_now();
                    }
                    // By the build, unless this thread's hold is on it too.
                    if target.lock_record().set().is_locked() {
                        break;
                    }
                    drop(from);
                    from = db.lock_record("PB:B");
                }
                drop(db.lock_record("PB:A"));
                drop(from);
                done_tx.send(()).unwrap();
            })
        };
        held.recv().unwrap();
        let building = {
            let db = db.clone();
            std::thread::spawn(move || {
                db.build_lock_sets();
                done_tx.send(()).unwrap();
            })
        };
        for _ in 0..2 {
            done.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the build wedged against a thread inside a record");
        }
        processing.join().unwrap();
        building.join().unwrap();
        assert_eq!(
            db.inner.record_locks.set_id_of(b"PB:A"),
            db.inner.record_locks.set_id_of(b"PB:B")
        );
    }

    /// Boundary: where no `iocInit` is owed, a record that blocks holds up no
    /// other: they are locked, written, added, and taken out of the names.
    #[test]
    fn a_blocked_record_holds_up_no_other_where_no_ioc_init_is_owed() {
        use crate::types::EpicsValue;

        let db = PvDatabase::new();
        for name in ["PR:N", "PR:M", "PR:K"] {
            add_ao(&db, name).unwrap();
        }
        let blocked = db.lock_record("PR:N");
        let (done_tx, done) = std::sync::mpsc::channel();
        let others = {
            let db = db.clone();
            std::thread::spawn(move || {
                drop(db.lock_records(["PR:M", "PR:K", "PR:NONE"]));
                ready(db.put_record_field_from_ca("PR:M", "VAL", EpicsValue::Double(3.0))).unwrap();
                add_ao(&db, "PR:NEW").unwrap();
                done_tx.send(()).unwrap();
                ready(db.remove_record("PR:M"))
            })
        };
        done.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("a record waited for one it has nothing to do with");
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while db.get_record("PR:M").is_some() {
            assert!(std::time::Instant::now() < deadline, "PR:M is still there");
            std::thread::yield_now();
        }
        drop(blocked);
        assert!(others.join().unwrap());
        assert_eq!(db.lock_set_report().active.len(), 0);
    }

    /// Boundary: a load, or `iocInit` itself, that finds records with sets of
    /// their own waits for one inside of which a thread is, while that thread
    /// goes on to a link's target.
    #[test]
    fn records_with_their_own_sets_are_gathered_one_at_a_time() {
        let gathers: [fn(&PvDatabase); 2] =
            [|db| db.begin_load().unwrap(), |db| db.build_lock_sets()];
        for gather in gathers {
            let db = PvDatabase::new();
            add_ao(&db, "GA:A").unwrap();
            add_linking(&db, "GA:B", "GA:A");
            let from = db.lock_record("GA:B");
            let own = from.set().set;
            std::thread::scope(|s| {
                let gathering = s.spawn(|| gather(&db));
                while !waited_for(own) {
                    assert!(!gathering.is_finished());
                    std::thread::yield_now();
                }
                drop(db.lock_record("GA:A"));
                s.spawn(|| add_ao(&db, "GA:C").unwrap()).join().unwrap();
                drop(from);
                gathering.join().unwrap();
            });
            assert!(!own.is_locked());
            let set = |name: &str| db.lock_record_of(name.as_bytes()).set().id;
            assert_eq!(set("GA:A"), set("GA:B"));
            db.build_lock_sets();
            assert_eq!(set("GA:A"), set("GA:B"));
            assert_ne!(set("GA:A"), set("GA:C"));
            assert_eq!(db.lock_set_report().active.len(), 2);
        }
    }

    /// Boundary: a thread that waited for a record while the sets were built
    /// is in the set the record is behind now, and in no other.
    #[test]
    fn a_locker_the_build_overtakes_holds_the_record_s_new_set() {
        let db = loading();
        add_ao(&db, "WB:A").unwrap();
        let old = unbuilt(&db);
        let lockers: [fn(&PvDatabase); 3] = [
            |db| {
                let held = db.lock_record("WB:A");
                assert!(held.set().holds(&db.lock_record_of(b"WB:A")));
            },
            |db| {
                let cell = db.get_record("WB:A").unwrap();
                let held = db.lock_instance(&cell);
                assert!(held.set().holds(cell.lock_record()));
            },
            |db| drop(db.lock_records(["WB:A", "WB:NONE"])),
        ];
        std::thread::scope(|s| {
            let held = old.acquire();
            let building = s.spawn(|| db.build_lock_sets());
            while waiting(old) < 1 {
                std::thread::yield_now();
            }
            let waiters = lockers.map(|locks| {
                let db = &db;
                s.spawn(move || locks(db))
            });
            while waiting(old) < 1 + waiters.len() {
                std::thread::yield_now();
            }
            drop(held);
            building.join().unwrap();
            for waiter in waiters {
                waiter.join().unwrap();
            }
        });
        assert!(!old.is_locked());
        assert_eq!(old.many_holds.load(Ordering::Relaxed), 0);
    }

    /// Boundary: a declaration after the build that gains a partner, repeats
    /// the list, names no record yet and drops one, against the partition a
    /// build finds for the same declarations.
    #[test]
    fn partners_declared_after_the_build_are_those_a_build_would_join() {
        let db = loading();
        add_linking(&db, "DP:HEAD", "DP:TAIL");
        for name in ["DP:TAIL", "DP:S", "DP:U"] {
            add_ao(&db, name).unwrap();
        }
        db.build_lock_sets();
        let locks = &db.inner.record_locks;
        let id = |name: &str| locks.set_id_of(name.as_bytes());
        let declare = |names: &[&str]| {
            db.set_lock_partners("DP:S", names.iter().map(|name| RecordName::from(*name)))
        };
        let head = id("DP:HEAD");
        let links_read = LINKS_READ_OF.get();

        declare(&["DP:TAIL"]);
        assert_eq!(id("DP:S"), head, "the smaller set moves");
        assert_eq!(id("DP:HEAD"), head);
        assert_ne!(id("DP:U"), head);

        let revision = locks.built_revision();
        declare(&["DP:TAIL"]);
        declare(&["DP:TAIL", "DP:HEAD"]);
        declare(&["DP:TAIL", "DP:HEAD", "DP:LATE"]);
        assert_eq!(locks.built_revision(), revision, "nothing moved");
        assert_eq!(LINKS_READ_OF.get(), links_read, "no set can split");
        assert_eq!(id("DP:LATE"), None);
        add_ao(&db, "DP:LATE").unwrap();
        assert_eq!(id("DP:LATE"), id("DP:S"));

        declare(&["DP:U"]);
        assert_eq!(id("DP:U"), id("DP:S"));
        assert_eq!(id("DP:TAIL"), id("DP:HEAD"));
        assert_ne!(id("DP:HEAD"), id("DP:S"));
        assert_ne!(id("DP:LATE"), id("DP:S"));
    }

    /// Boundary: a partner's set that moves while a declaration waits for it.
    #[test]
    fn a_partner_whose_set_moves_during_the_wait_is_joined_where_it_went() {
        let db = loading();
        for name in ["MP:A", "MP:B", "MP:C1", "MP:C2"] {
            add_ao(&db, name).unwrap();
        }
        db.build_lock_sets();
        db.set_lock_partners("MP:C1", [RecordName::from("MP:C2")]);
        let set = |name: &str| db.lock_record_of(name.as_bytes()).set();
        let old = set("MP:B");
        std::thread::scope(|s| {
            let held = [set("MP:C1"), old].map(|set| set.acquire());
            let declaring = s.spawn(|| db.set_lock_partners("MP:A", [RecordName::from("MP:B")]));
            while waiting(old) < 1 {
                std::thread::yield_now();
            }
            db.inner.record_locks.lock().merge(b"MP:C1", b"MP:B");
            drop(held);
            declaring.join().unwrap();
        });
        assert!(std::ptr::eq(set("MP:A"), set("MP:C1")));
        assert!(std::ptr::eq(set("MP:B"), set("MP:C1")));
        assert!(!old.is_locked());
    }

    /// Boundary: a link put that splits two records' set has read the graph
    /// when one declares the other its partner.
    #[test]
    fn a_partner_declared_while_a_link_put_splits_its_set_is_joined() {
        use crate::types::EpicsValue;

        let db = loading();
        add_ao(&db, "SP:P").unwrap();
        add_linking(&db, "SP:S", "SP:P");
        db.build_lock_sets();
        let id = |name: &str| db.inner.record_locks.set_id_of(name.as_bytes());
        assert_eq!(id("SP:S"), id("SP:P"));
        declared_while_applying(&db, "SP:S", "SP:P", || {
            let none = EpicsValue::String("".into());
            ready(db.put_record_field_from_ca("SP:S", "FLNK", none)).unwrap();
        });
        assert_eq!(id("SP:S"), id("SP:P"));
    }

    /// Boundary: the build has read the graph when a partner is declared.
    #[test]
    fn a_partner_declared_during_the_build_is_joined() {
        let db = loading();
        for name in ["BD:S", "BD:P"] {
            add_ao(&db, name).unwrap();
        }
        declared_while_applying(&db, "BD:S", "BD:P", || db.build_lock_sets());
        let id = |name: &str| db.inner.record_locks.set_id_of(name.as_bytes());
        assert!(id("BD:S").is_some());
        assert_eq!(id("BD:S"), id("BD:P"));
        assert_eq!(db.lock_set_report().active.len(), 1);
    }

    /// Boundary: a second declaration of a partner the first still waits for.
    #[test]
    fn a_partner_declared_twice_is_joined_when_the_second_returns() {
        let db = loading();
        for name in ["TD:S", "TD:P"] {
            add_ao(&db, name).unwrap();
        }
        db.build_lock_sets();
        let set = |name: &str| db.lock_record_of(name.as_bytes()).set();
        let sets = [set("TD:S"), set("TD:P")];
        let waiting = || sets.iter().map(|set| waiting(set)).sum::<usize>();
        std::thread::scope(|s| {
            let held = sets[1].acquire();
            let declare = || db.set_lock_partners("TD:S", [RecordName::from("TD:P")]);
            let first = s.spawn(declare);
            while waiting() < 1 {
                std::thread::yield_now();
            }
            let second = s.spawn(declare);
            while waiting() < 2 && !second.is_finished() {
                std::thread::yield_now();
            }
            assert!(!second.is_finished(), "answered before the sets are one");
            drop(held);
            for declaring in [first, second] {
                declaring.join().unwrap();
            }
        });
        assert!(std::ptr::eq(set("TD:S"), set("TD:P")));
    }

    /// Boundary: a link put and a value put that come while the build is at
    /// work wait for it, and then work on the partition it published.
    #[test]
    fn puts_during_the_build_wait_and_find_the_final_partition() {
        use crate::types::EpicsValue;

        let db = loading();
        for name in ["BP:B", "BP:C", "BP:D"] {
            add_ao(&db, name).unwrap();
        }
        add_linking(&db, "BP:A", "BP:B");
        let old = unbuilt(&db);
        std::thread::scope(|s| {
            // The build reads the partners inside its hold.
            let at_work = db.inner.record_locks.partners.lock().unwrap();
            let building = s.spawn(|| db.build_lock_sets());
            while !old.is_locked() {
                std::thread::yield_now();
            }
            let puts = [
                ("BP:A", "FLNK", EpicsValue::String("BP:C".into())),
                ("BP:D", "VAL", EpicsValue::Double(3.0)),
            ]
            .map(|(record, field, value)| {
                let db = &db;
                s.spawn(move || {
                    ready(db.put_record_field_from_ca(record, field, value)).unwrap();
                })
            });
            while waiting(old) < puts.len() {
                std::thread::yield_now();
            }
            assert!(!building.is_finished());
            drop(at_work);
            building.join().unwrap();
            for put in puts {
                put.join().unwrap();
            }
        });
        let id = |name: &str| db.inner.record_locks.set_id_of(name.as_bytes());
        assert!(id("BP:A").is_some());
        assert_eq!(id("BP:A"), id("BP:C"));
        assert_ne!(id("BP:A"), id("BP:B"));
        assert_eq!(db.get_pv("BP:D.VAL").unwrap(), EpicsValue::Double(3.0));
        assert!(!old.is_locked());
    }

    /// The run-time half: links put across two chains from both ends, and cut
    /// again, wedge neither each other nor the threads processing the chains.
    #[test]
    fn links_put_across_two_processing_chains_wedge_nothing() {
        use crate::types::EpicsValue;

        const ROUNDS: usize = 200;
        let db = PvDatabase::new();
        for chain in ["RC0", "RC1"] {
            add_ao(&db, &format!("{chain}:TAIL")).unwrap();
            add_linking(&db, &format!("{chain}:HEAD"), &format!("{chain}:TAIL"));
        }
        db.build_lock_sets();
        let (done_tx, done) = std::sync::mpsc::channel();
        for (own, other) in [("RC0", "RC1"), ("RC1", "RC0")] {
            let (tail, head) = (format!("{own}:TAIL"), format!("{own}:HEAD"));
            let across = format!("{other}:HEAD");
            let put_across = {
                let (db, done_tx) = (db.clone(), done_tx.clone());
                move || {
                    for _ in 0..ROUNDS {
                        for link in [across.as_str(), ""] {
                            let link = EpicsValue::String(link.into());
                            ready(db.put_record_field_from_ca(&tail, "FLNK", link)).unwrap();
                        }
                    }
                    done_tx.send(()).unwrap();
                }
            };
            let process = {
                let (db, done_tx) = (db.clone(), done_tx.clone());
                move || {
                    for _ in 0..ROUNDS {
                        let one = EpicsValue::Double(1.0);
                        ready(db.put_record_field_from_ca(&head, "PROC", one)).unwrap();
                    }
                    done_tx.send(()).unwrap();
                }
            };
            std::thread::spawn(put_across);
            std::thread::spawn(process);
        }
        for _ in 0..4 {
            done.recv_timeout(fact_budget::FACT_BUDGET)
                .expect("a link put wedged against a processing chain");
        }
        let id = |name: &str| db.inner.record_locks.set_id_of(name.as_bytes());
        assert_eq!(id("RC0:HEAD"), id("RC0:TAIL"));
        assert_eq!(id("RC1:HEAD"), id("RC1:TAIL"));
        assert_ne!(id("RC0:HEAD"), id("RC1:HEAD"));
    }

    /// Boundary: a record held in one database holds up neither the build of
    /// another in the same process nor a record of it, before and after.
    #[test]
    fn a_held_record_holds_up_no_other_database() {
        let [held_db, db] = [(); 2].map(|_| loading());
        for db in [&held_db, &db] {
            add_ao(db, "TD:B").unwrap();
            add_linking(db, "TD:A", "TD:B");
        }
        let _held = held_db.lock_record("TD:A");
        let (done_tx, done) = std::sync::mpsc::channel();
        let other = {
            let db = db.clone();
            std::thread::spawn(move || {
                drop(db.lock_record("TD:A"));
                db.build_lock_sets();
                drop(db.lock_record("TD:A"));
                done_tx.send(()).unwrap();
            })
        };
        done.recv_timeout(fact_budget::FACT_BUDGET)
            .expect("one database waited for a record of the other");
        other.join().unwrap();
        let id = |db: &PvDatabase, name: &str| db.inner.record_locks.set_id_of(name.as_bytes());
        assert_eq!(id(&held_db, "TD:A"), None);
        assert_eq!(id(&db, "TD:A"), id(&db, "TD:B"));
    }

    /// Boundary `built == true`: a record that joins after `iocInit` has a
    /// real set, held, when it is published.
    #[test]
    fn a_record_that_joins_after_build_has_a_set_of_its_own() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let cell = joined_cell(&db, "AD:POST");
        assert_eq!(
            db.inner.record_locks.set_id_of(b"AD:POST"),
            Some(cell.lock_record().set().id)
        );
    }

    /// Boundary: a fresh set taken under a records-map read guard is the
    /// reader `remove_record` can be waiting on while it holds that
    /// set. Debug builds fail on the offending thread.
    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "read guard on the records map")]
    fn a_fresh_set_under_the_map_read_guard_is_refused() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let _map = db.inner.records.read();
        let _g = db.lock_record("MR:FRESH");
    }

    /// Boundary: the same under the alias table's guard.
    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "read guard on the records map")]
    fn a_fresh_set_under_the_alias_read_guard_is_refused() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let _map = db.inner.aliases.read();
        let _g = db.lock_record("MR:ALIAS");
    }

    /// Boundary: a set this thread already holds is re-entered, not taken,
    /// so reading the map inside a held set and reaching the same record
    /// again — every `get_record` on the process path — is untouched. And
    /// once the guard is dropped, a fresh set is ordinary again.
    #[test]
    fn re_entry_under_the_map_read_guard_and_a_fresh_set_after_it_are_fine() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let _held = db.lock_record("MR:HELD");
        {
            let _map = db.inner.records.read();
            drop(db.lock_record("MR:HELD"));
        }
        drop(db.lock_record("MR:OTHER"));
    }

    /// The sets a [`MembershipHold`] takes after the build never include
    /// [`Partition::Whole`]'s, which no record is behind.
    #[test]
    fn every_set_after_build_excludes_the_unbuilt_set() {
        let db = loading();
        let unbuilt = unbuilt(&db);
        add_ao(&db, "AD:ES1").unwrap();
        db.build_lock_sets();
        joined_cell(&db, "AD:ES2");
        let registry = db.inner.record_locks.lock();
        let sets = registry.every_set();
        assert_eq!(sets.len(), 2);
        assert!(sets.iter().all(|set| !std::ptr::eq(*set, unbuilt)));
    }

    /// Boundary: the hold that gives the mutex up is the one that takes the
    /// depth to zero, not the one taken first. Dropping the outer guard
    /// first must leave the set held for the inner one.
    #[test]
    fn the_last_guard_dropped_releases_whichever_order_they_go() {
        let db = PvDatabase::new();
        let outer = db.lock_record("RE:ORDER");
        let inner = db.lock_record("RE:ORDER");

        let db2 = db.clone();
        let entered = Arc::new(AtomicUsize::new(0));
        let entered2 = entered.clone();
        let h = std::thread::spawn(move || {
            let _g = db2.lock_record("RE:ORDER");
            entered2.store(1, Ordering::SeqCst);
        });

        drop(outer);
        std::thread::sleep(SETTLE);
        assert_eq!(
            entered.load(Ordering::SeqCst),
            0,
            "the inner guard still holds the set"
        );
        drop(inner);
        h.join().unwrap();
        assert_eq!(entered.load(Ordering::SeqCst), 1);
    }

    /// Boundary: a many-lock epoch's reference on each set is given back
    /// when the epoch ends, and a single hold on the same set never counted.
    #[test]
    fn a_many_epoch_counts_its_reference_and_returns_it() {
        let db = PvDatabase::new();
        let lr = db.lock_record_of(b"RE:MANY");
        let set = lr.set();
        let _plain = db.lock_record("RE:MANY");
        assert_eq!(set.many_holds.load(Ordering::Relaxed), 0);
        let epoch = db.lock_records(&["RE:MANY".to_string()]);
        assert_eq!(set.many_holds.load(Ordering::Relaxed), 1);
        drop(epoch);
        assert_eq!(set.many_holds.load(Ordering::Relaxed), 0);
    }

    /// Boundary: a thread blocked on a record's set while a merge runs under
    /// it wakes holding the old set; the re-check sends it to the set the
    /// record is behind now, and the guard it returns holds that one.
    #[test]
    fn a_merge_while_a_thread_waits_sends_it_to_the_new_set() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let a = db.lock_record_of(b"MG:A");
        db.lock_record_of(b"MG:B");
        let held = db.lock_record("MG:A");

        let db2 = db.clone();
        let a2 = a.clone();
        let h = std::thread::spawn(move || {
            let g = a2.acquire();
            (
                g.holds(&a2),
                a2.set().id,
                db2.inner.record_locks.set_id_of(b"MG:A"),
            )
        });
        std::thread::sleep(SETTLE);
        merge(&db, b"MG:A", b"MG:B");
        drop(held);
        let (holds, id, registry_id) = h.join().unwrap();
        assert!(holds, "the guard holds the set the record is behind");
        assert_eq!(Some(id), registry_id);
        assert_eq!(
            db.inner.record_locks.set_id_of(b"MG:A"),
            db.inner.record_locks.set_id_of(b"MG:B"),
            "the merge joined the two"
        );
        assert!(!a.set().is_locked(), "every hold has been given back");
    }

    /// Boundary: an epoch waiting on a set that a merge empties wakes still
    /// behind a set of each member, but holding the emptied one too; it
    /// retakes, so the emptied set goes back to the free list unheld and
    /// with no reference counted on it.
    #[test]
    fn a_many_epoch_waiting_on_a_set_a_merge_empties_lets_it_go() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let a = db.lock_record_of(b"ME:A").set();
        db.lock_record_of(b"ME:B");
        let held = db.lock_record("ME:A");

        let (taken_tx, taken_rx) = std::sync::mpsc::channel();
        let (done_tx, done_rx) = std::sync::mpsc::channel::<()>();
        let db2 = db.clone();
        let h = std::thread::spawn(move || {
            let epoch = db2.lock_records(["ME:A", "ME:B"]);
            taken_tx.send(()).unwrap();
            done_rx.recv().unwrap();
            drop(epoch);
        });
        std::thread::sleep(SETTLE);
        merge(&db, b"ME:B", b"ME:A");
        drop(held);
        taken_rx.recv().unwrap();

        assert_eq!(a.many_holds.load(Ordering::Relaxed), 0);
        let fresh = db.lock_record_of(b"ME:C").set();
        assert!(std::ptr::eq(fresh, a), "the emptied set is re-used");
        assert!(!fresh.is_locked(), "the epoch let the emptied set go");
        done_tx.send(()).unwrap();
        h.join().unwrap();
    }

    /// Boundary: a write under the frame's own set guard touches the borrow
    /// flag and nothing of the lock — the depth counter reads the same
    /// before, during and after, where `write()` would have counted a level.
    #[test]
    fn a_hold_inside_a_frame_leaves_the_depth_alone() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "FR:ONE");
        let gate = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        {
            let mut held = cell.write_in(gate.set());
            held.common.putf = true;
            assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        }
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        // The flag came back: the plain route can take the record again, and
        // it is the one that counts a level.
        {
            let _again = cell.write();
            assert_eq!(set.depth.load(Ordering::Relaxed), 2);
        }
        drop(gate);
        assert!(!set.is_locked());
    }

    /// Boundary: the frame's guard is the proof, and a guard of another set
    /// is not one.
    #[cfg(debug_assertions)]
    #[test]
    #[should_panic(expected = "another lock set")]
    fn a_hold_under_the_guard_of_another_set_is_refused() {
        let db = PvDatabase::new();
        db.build_lock_sets();
        let one = joined_cell(&db, "FR:A");
        let other = joined_cell(&db, "FR:B");
        let gate = db.lock_instance(&other);
        let _held = one.write_in(gate.set());
    }

    /// Boundary: the handle a frame function takes reads and writes under the
    /// frame's set and counts no level, however often it is asked.
    #[test]
    fn the_frame_handle_counts_no_level() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "FR:HANDLE");
        let gate = FrameGate::Taken(db.lock_instance(&cell));
        let frame = gate.frame(&cell);
        let set = cell.lock_record().set();
        for _ in 0..3 {
            frame.write().common.putf = true;
            let _a = frame.read();
            let _b = frame.read();
            assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        }
        drop(gate);
        assert!(!set.is_locked());
    }

    /// Boundary: a recursive frame borrows its caller's hold — no level, no
    /// release — and a thread that holds nothing takes the set instead.
    #[test]
    fn a_recursive_frame_gate_borrows_the_hold_and_an_unheld_one_takes_it() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "FR:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        {
            let inner = FrameGate::of_held(cell.lock_record());
            assert!(matches!(inner, FrameGate::Held(_)));
            assert_eq!(set.depth.load(Ordering::Relaxed), 1);
            inner.frame(&cell).write().common.putf = true;
        }
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        assert!(set.is_locked());
        drop(outer);
        assert!(!set.is_locked());
        {
            let taken = FrameGate::of_held(cell.lock_record());
            assert!(matches!(taken, FrameGate::Taken(_)));
            assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        }
        assert!(!set.is_locked());
    }

    /// [`scan_lock_held`] counts where the set's mutex is taken and released —
    /// the free take, the contended take, the retake after `unheld` — so every
    /// body under a hold reads it, a re-entry adds nothing, and an
    /// [`InitPass`] (C `init_record`, no `dbScanLock`) reads no hold.
    #[cfg(debug_assertions)]
    #[test]
    fn scan_lock_held_follows_the_set_mutex() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "SH:REC");
        assert_eq!(scan_lock_held(), Some(false));
        let outer = db.lock_instance(&cell);
        assert_eq!(scan_lock_held(), Some(true), "free take");
        drop(db.lock_instance(&cell));
        assert_eq!(scan_lock_held(), Some(true), "a re-entry's release");
        cell.unheld(&db, || assert_eq!(scan_lock_held(), Some(false), "unheld"));
        assert_eq!(scan_lock_held(), Some(true), "retake");
        {
            let _init = InitPass::enter();
            assert_eq!(scan_lock_held(), Some(false), "init pass");
        }
        let (taken_tx, taken) = std::sync::mpsc::channel();
        let db2 = db.clone();
        let cell2 = cell.clone();
        let h = std::thread::spawn(move || {
            let _g = db2.lock_instance(&cell2);
            taken_tx.send(scan_lock_held()).unwrap();
        });
        std::thread::sleep(SETTLE);
        drop(outer);
        assert_eq!(scan_lock_held(), Some(false));
        assert_eq!(taken.recv().unwrap(), Some(true), "contended take");
        h.join().unwrap();
    }

    /// [`holds_a_lock_set`] is this thread's own count of sets in every
    /// build, and a panic under the guards takes it back.
    #[test]
    fn holds_a_lock_set_until_the_last_guard_goes() {
        let db = PvDatabase::new();
        let [a, b] = ["HS:A", "HS:B"].map(|name| adopted_cell(&db, name));
        let one = db.lock_instance(&a);
        let two = db.lock_instance(&b);
        std::thread::scope(|s| {
            let other = s.spawn(holds_a_lock_set);
            assert!(!other.join().unwrap(), "another thread's");
        });
        drop(one);
        assert!(holds_a_lock_set(), "the second set");
        b.unheld(&db, || assert!(!holds_a_lock_set(), "unheld"));
        assert!(holds_a_lock_set(), "retaken");
        drop(two);
        assert!(!holds_a_lock_set());

        let held = db.lock_records(["HS:A", "HS:B"]);
        assert!(holds_a_lock_set(), "many");
        drop(held);
        assert!(!holds_a_lock_set());

        let under = || {
            let _one = db.lock_instance(&a);
            let _again = db.lock_instance(&a);
            assert!(holds_a_lock_set());
            std::panic::resume_unwind(Box::new(()));
        };
        assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(under)).is_err());
        assert!(!holds_a_lock_set(), "after a panic");
        {
            let _init = InitPass::enter();
            let _held = db.lock_instance(&a);
            assert!(holds_a_lock_set(), "an init pass's");
        }
        assert!(!holds_a_lock_set());
    }

    /// Boundary: `f` unwinds out of the park. The set is retaken, so the
    /// frame's outer guard releases a hold the thread owns and the next
    /// holder finds the set consistent.
    #[test]
    fn a_panic_inside_unheld_s_park_leaves_the_set_consistent_for_the_next_holder() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "UH:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            cell.unheld(&db, || {
                assert!(!set.is_locked());
                panic!("park unwound");
            })
        }));
        assert!(r.is_err());
        assert!(set.is_locked());
        assert_eq!(set.owner.load(Ordering::Relaxed), thread_key());
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        drop(outer);
        assert!(!set.is_locked());
        let again = db.lock_instance(&cell);
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        drop(again);
        assert!(!set.is_locked());
    }

    /// `<p>:A` with its `FLNK` to `<p>:B` in one set, and `<p>:C` in another.
    fn linked_pair(p: &str) -> (PvDatabase, [Arc<crate::server::record::RecordCell>; 3]) {
        let db = PvDatabase::new();
        let names = ["A", "B", "C"].map(|n| format!("{p}:{n}"));
        add_linking(&db, &names[0], &names[1]);
        add_ao(&db, &names[1]).unwrap();
        add_ao(&db, &names[2]).unwrap();
        db.build_lock_sets();
        let cells = names.map(|name| db.get_record(&name).expect("record"));
        (db, cells)
    }

    fn cut_flnk(db: &PvDatabase, name: &str) {
        let none = crate::types::EpicsValue::String("".into());
        ready(db.put_record_field_from_ca(name, "FLNK", none)).expect("cut FLNK");
    }

    /// Boundary: a record split off during the park moves once more while the
    /// thread waits for the set it was split into. The set taken back is the
    /// one it is in, and every guard then holds every record, whichever guard
    /// drops last.
    #[test]
    fn a_record_moved_while_the_park_takes_its_set_back_is_held() {
        let (db, [a, b, c]) = linked_pair("KP");
        let sets = || [&a, &b, &c].map(|cell| cell.lock_record().set());
        let outer = db.lock_instance(&a);
        let mut moving = None;
        b.unheld(&db, || {
            cut_flnk(&db, "KP:A");
            let (db, b) = (db.clone(), b.clone());
            let split = b.lock_record().set();
            let (held_tx, held) = std::sync::mpsc::channel();
            moving = Some(std::thread::spawn(move || {
                let _held = db.lock_instance(&b);
                held_tx.send(()).unwrap();
                while !waited_for(split) {
                    std::thread::yield_now();
                }
                merge(&db, b"KP:C", b"KP:B");
            }));
            held.recv().unwrap();
        });
        moving.unwrap().join().unwrap();

        let [sa, sb, sc] = sets();
        assert!(!std::ptr::eq(sa, sb) && std::ptr::eq(sb, sc));
        assert_eq!([sa, sb].map(LockSet::is_locked), [true; 2]);
        let inner = db.lock_instance(&b);
        for guard in [outer.set(), inner.set()] {
            assert_eq!(
                [&a, &b].map(|cell| guard.holds(cell.lock_record())),
                [true; 2]
            );
        }
        drop(outer);
        assert!(inner.set().holds(a.lock_record()) && sa.is_locked());
        drop(inner);
        assert_eq!([sa, sb].map(LockSet::is_locked), [false; 2]);
        assert_eq!(
            [sa, sb].map(|set| set.depth.load(Ordering::Relaxed)),
            [0; 2]
        );
        assert!(!sa.kept_by_park() && !sb.kept_by_park());
    }

    /// Boundary: a callback owed to a record a relink at the park took out of
    /// the set its frame's gate names.
    #[test]
    fn a_record_split_off_at_the_park_keeps_its_callbacks() {
        let (db, [a, b, _]) = linked_pair("KT");
        let outer = db.lock_instance(&a);
        let gate = FrameGate::of_held(b.lock_record());
        let frame = gate.frame(&b);
        b.unheld(&db, || cut_flnk(&db, "KT:A"));

        let ran = Arc::new(AtomicUsize::new(0));
        let ran2 = ran.clone();
        owe_callback(
            &b,
            Box::new(move || {
                ran2.fetch_add(1, Ordering::Relaxed);
            }),
        );
        assert!(frame.callbacks_owed());
        frame.run_owed_callbacks();
        assert_eq!(ran.load(Ordering::Relaxed), 1);

        drop(outer);
        assert!(!b.lock_record().set().is_locked());
    }

    /// Boundary: a relink at the park splits the entry's set while a trace is
    /// on there — turned on before the park by the entry, or after it by the
    /// record split off. It stays on for the frames that entered under it, and
    /// is on in neither set once the pass that turned it on has ended, in its
    /// own frame or in a resumed one.
    #[test]
    fn a_trace_stays_in_the_set_its_pass_entered() {
        for (n, (entry_traces, resumed)) in
            [(true, false), (true, true), (false, false), (false, true)]
                .into_iter()
                .enumerate()
        {
            let case = format!("entry traces {entry_traces}, resumed {resumed}");
            let (db, [a, b, _]) = linked_pair(&format!("KE{n}"));
            let outer = db.lock_instance(&a);
            let gates = [&a, &b].map(|rec| FrameGate::of_held(rec.lock_record()));
            assert_eq!(gates[0].frame(&a).trace_enter(entry_traces), entry_traces);
            let entered = a.lock_record().set();
            b.unheld(&db, || cut_flnk(&db, &format!("KE{n}:A")));
            assert!(!std::ptr::eq(a.lock_record().set(), b.lock_record().set()));

            assert!(gates[1].frame(&b).trace_enter(!entry_traces), "{case}");
            assert!(gates[1].set().tracing(), "{case}");
            let on = [&a, &b].map(|rec| rec.lock_record().tracing());
            let stayed = [&a, &b].map(|rec| std::ptr::eq(rec.lock_record().set(), entered));
            assert_eq!(on, stayed, "{case}");

            let rec = if entry_traces { &a } else { &b };
            let gate = if resumed {
                FrameGate::of_held(rec.lock_record())
            } else {
                gates
                    .into_iter()
                    .nth(usize::from(!entry_traces))
                    .expect("gate")
            };
            gate.frame(rec).trace_exit();
            let on = [&a, &b].map(|rec| rec.lock_record().tracing());
            assert_eq!(on, [false; 2], "{case}");
            drop(outer);
        }
    }

    /// Boundary: a callback the park runs before it gives the sets up parks
    /// itself, and a record is split off there. The outer park gives up both
    /// sets, and holds both again after.
    #[test]
    fn a_park_after_a_callback_that_parked_gives_up_what_that_one_kept() {
        let (db, [a, b, _]) = linked_pair("KN");
        let locked = {
            let (a, b) = (a.clone(), b.clone());
            move || [&a, &b].map(|cell| cell.lock_record().set().is_locked())
        };
        let outer = db.lock_instance(&a);
        let (db2, b2) = (db.clone(), b.clone());
        owe_callback(
            &a,
            Box::new(move || b2.unheld(&db2, || cut_flnk(&db2, "KN:A"))),
        );
        a.unheld(&db, || {
            assert!(!std::ptr::eq(a.lock_record().set(), b.lock_record().set()));
            assert_eq!(locked(), [false; 2]);
        });
        assert_eq!(locked(), [true; 2]);
        drop(outer);
        assert_eq!(locked(), [false; 2]);
    }

    /// Boundary: a callback owed to a kept set parks as the last guard drops.
    /// It runs under all of them, and its park gives them all up.
    #[test]
    fn a_callback_that_parks_at_the_last_release_gives_every_kept_set_up() {
        let (db, [a, b, _]) = linked_pair("KL");
        let locked = {
            let (a, b) = (a.clone(), b.clone());
            move || [&a, &b].map(|cell| cell.lock_record().set().is_locked())
        };
        let outer = db.lock_instance(&a);
        b.unheld(&db, || cut_flnk(&db, "KL:A"));
        let inner = db.lock_instance(&b);
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (l, db2, a2, seen) = (log.clone(), db.clone(), a.clone(), locked.clone());
        owe_callback(
            &a,
            Box::new(move || {
                l.lock().unwrap().push(seen());
                a2.unheld(&db2, || l.lock().unwrap().push(seen()));
                l.lock().unwrap().push(seen());
            }),
        );
        drop(outer);
        assert!(log.lock().unwrap().is_empty());
        drop(inner);
        assert_eq!(*log.lock().unwrap(), [[true; 2], [false; 2], [true; 2]]);
        assert_eq!(locked(), [false; 2]);
        KEPT.with_borrow(|kept| assert!(kept.sets.is_empty() && kept.guards == 0));
    }

    /// Boundary: a chain split in three at a park, then a park under guards of
    /// two of the sets. All stay held after it until the second guard drops.
    #[test]
    fn a_park_under_two_guards_of_kept_sets_leaves_the_sets_to_both() {
        let db = PvDatabase::new();
        add_linking(&db, "KG:A", "KG:B");
        add_linking(&db, "KG:B", "KG:C");
        add_ao(&db, "KG:C").unwrap();
        db.build_lock_sets();
        let cells = ["KG:A", "KG:B", "KG:C"].map(|name| db.get_record(name).expect("record"));
        let [a, b, c] = &cells;
        let locked = || {
            cells
                .each_ref()
                .map(|cell| cell.lock_record().set().is_locked())
        };
        let outer = db.lock_instance(a);
        b.unheld(&db, || {
            cut_flnk(&db, "KG:A");
            cut_flnk(&db, "KG:B");
        });
        let (first, second) = (db.lock_instance(b), db.lock_instance(c));
        drop(outer);
        b.unheld(&db, || assert_eq!(locked(), [false; 3]));
        drop(first);
        assert_eq!(locked(), [true; 3]);
        drop(second);
        assert_eq!(locked(), [false; 3]);
    }

    /// The park gives the mutex up as the outermost release does, so what
    /// the set was owed runs first, still under the hold.
    #[test]
    fn a_callback_owed_to_the_set_runs_before_the_park_gives_it_up() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "UO:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        let log = Arc::new(std::sync::Mutex::new(Vec::new()));
        let l = log.clone();
        owe_callback(
            &cell,
            Box::new(move || l.lock().unwrap().push(set.is_locked())),
        );
        let l = log.clone();
        cell.unheld(&db, || l.lock().unwrap().push(set.is_locked()));
        assert_eq!(*log.lock().unwrap(), [true, false]);
        drop(outer);
        assert!(!set.is_locked());
    }

    /// Boundary: an owed callback unwinds out of the last guard's release.
    /// That drop does not run again, so the release gives the set up itself.
    #[test]
    fn a_panic_inside_an_owed_callback_still_gives_the_set_up() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "OP:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        owe_callback(&cell, Box::new(|| panic!("owed callback unwound")));
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| drop(outer)));
        assert!(r.is_err());
        assert!(!set.is_locked());
        assert_eq!(set.owner.load(Ordering::Relaxed), 0);
        assert_eq!(set.depth.load(Ordering::Relaxed), 0);
    }

    /// Boundary: a landing unwinds out of a fresh hold. The set is given up,
    /// and what the other records of the set are owed waits for the next hold.
    #[test]
    fn a_panic_inside_a_landing_leaves_the_other_records_owed() {
        use crate::error::CaResult;
        use crate::server::device_support::{DevicePost, DeviceSupport};
        use crate::server::record::{CommonFields, Record};
        struct Lands(Arc<AtomicUsize>, bool);
        impl DeviceSupport for Lands {
            fn write(&mut self, _: &mut dyn Record) -> CaResult<()> {
                Ok(())
            }
            fn dtyp(&self) -> &str {
                "Lands"
            }
            fn land_callback(
                &mut self,
                _: &mut dyn Record,
                _: &mut CommonFields,
            ) -> Option<DevicePost> {
                assert!(!self.1, "landing unwound");
                self.0.fetch_add(1, Ordering::Relaxed);
                None
            }
        }
        let db = PvDatabase::new();
        let (bad, good) = (adopted_cell(&db, "OL:BAD"), adopted_cell(&db, "OL:GOOD"));
        db.build_lock_sets();
        merge(&db, b"OL:BAD", b"OL:GOOD");
        let landed = Arc::new(AtomicUsize::new(0));
        for (cell, panics) in [(&bad, true), (&good, false)] {
            cell.write().device = crate::server::device_support::DeviceSlot::Here(Box::new(Lands(
                landed.clone(),
                panics,
            )));
        }
        owe_fresh_hold(&bad);
        owe_fresh_hold(&good);
        let hold = || drop(db.lock_instance(&good));
        assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(hold)).is_err());
        assert!(!good.lock_record().set().is_locked());
        assert_eq!(landed.load(Ordering::Relaxed), 0);
        hold();
        assert_eq!(landed.load(Ordering::Relaxed), 1);
    }

    /// Boundary: the same unwind out of the park's release. The set is
    /// retaken for the frame's outer guard, which gives it up on the unwind.
    #[test]
    fn a_panic_inside_a_callback_owed_at_the_park_leaves_the_set_to_the_outer_guard() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "OQ:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        owe_callback(&cell, Box::new(|| panic!("owed callback unwound")));
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _outer = outer;
            cell.unheld(&db, || ());
        }));
        assert!(r.is_err());
        assert!(!set.is_locked());
        assert_eq!(set.owner.load(Ordering::Relaxed), 0);
        assert_eq!(set.depth.load(Ordering::Relaxed), 0);
    }

    /// Boundary: a borrow that adds no depth is still refused at the park.
    #[test]
    fn a_park_with_a_live_borrow_of_the_record_panics_at_the_park() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "UB:REC");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let gate = FrameGate::of_held(cell.lock_record());
            let frame = gate.frame(&cell);
            let _b = frame.read();
            cell.unheld(&db, || ());
        }));
        assert!(r.is_err());
        assert!(set.is_locked());
        assert_eq!(set.depth.load(Ordering::Relaxed), 1);
        drop(outer);
        assert!(!set.is_locked());
    }

    /// Boundary: an exclusive borrow through `write_in` is refused at the
    /// park as a shared one is.
    #[test]
    fn a_park_with_a_live_write_in_borrow_of_the_record_panics_at_the_park() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "UB:WIN");
        let outer = db.lock_instance(&cell);
        let set = cell.lock_record().set();
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let gate = FrameGate::of_held(cell.lock_record());
            let frame = gate.frame(&cell);
            let _b = frame.write();
            cell.unheld(&db, || ());
        }));
        assert!(r.is_err());
        assert!(set.is_locked());
        drop(outer);
        assert!(!set.is_locked());
    }

    /// Boundary: a borrow of ANOTHER record, held by an outer frame, is
    /// refused at the park of this one (debug builds count borrows per thread;
    /// release builds keep the per-record check only).
    #[cfg(debug_assertions)]
    #[test]
    fn a_park_with_a_live_borrow_of_another_record_panics_at_the_park() {
        let db = PvDatabase::new();
        let outer_cell = adopted_cell(&db, "UB:OUTER");
        let parked = adopted_cell(&db, "UB:PARKED");
        let outer = db.lock_instance(&outer_cell);
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let gate = FrameGate::of_held(outer_cell.lock_record());
            let frame = gate.frame(&outer_cell);
            let _b = frame.read();
            let _inner = db.lock_instance(&parked);
            parked.unheld(&db, || ());
        }));
        let msg = r.expect_err("the park must be refused");
        let msg = msg
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| msg.downcast_ref::<&str>().map(|s| s.to_string()))
            .unwrap_or_default();
        assert!(msg.contains("borrow of a record in its set"), "{msg}");
        drop(outer);
    }

    /// Boundary: a panic inside a frame body, with a nested frame on the
    /// same set and the record borrowed for writing, unwinds every hold. C
    /// has no unwinding to compare against; the port must not leave the
    /// set, its owner or the record's borrow flag behind for the next thread.
    #[test]
    fn a_panic_inside_a_frame_gives_the_set_and_the_record_back() {
        let db = PvDatabase::new();
        let cell = adopted_cell(&db, "FR:PANIC");
        let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let gate = FrameGate::Taken(db.lock_instance(&cell));
            db.with_frame(&cell, |inner| {
                let mut held = inner.write();
                held.common.putf = true;
                let _outer = gate.frame(&cell);
                panic!("frame body panicked");
            })
        }));
        assert!(caught.is_err());

        let set = cell.lock_record().set();
        assert!(!set.is_locked(), "the mutex was released on unwind");
        assert_eq!(set.depth.load(Ordering::Relaxed), 0);
        assert_eq!(set.owner.load(Ordering::Acquire), 0);

        // Another thread takes the set fresh and finds the borrow flag clear:
        // `write` asserts it is, and a non-reentrant hold would block here.
        let other = cell.clone();
        std::thread::spawn(move || {
            other.write().common.putf = false;
        })
        .join()
        .expect("the next thread takes the set and the record");
    }

    /// One poll of a future that never suspends — `add_record` on a database
    /// with no runtime work to wait for — so these tests stay reactor-free.
    fn ready<F: std::future::Future>(fut: F) -> F::Output {
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        match std::pin::pin!(fut).poll(&mut cx) {
            std::task::Poll::Ready(out) => out,
            std::task::Poll::Pending => panic!("the future suspended"),
        }
    }

    /// Boundary: a link-field write from inside a frame — an OUT link aimed
    /// at its target's `FLNK` (`links.rs` `write_db_link_value` →
    /// `put_pv_already_locked`). The put is refused, as C `dbPut` refuses a
    /// link field, but the `link_field_write` guard still relinks while the
    /// frame holds its set; the frame's record must stay in the held set
    /// (Rule R). The frame's write borrow is released first: the relink
    /// reads the frame record's link text.
    #[test]
    fn an_in_frame_link_field_write_keeps_the_frame_record_in_its_set() {
        use crate::server::records::ai::AiRecord;
        use crate::types::EpicsValue;

        let db = PvDatabase::new();
        for name in ["LF:SRC", "LF:DST", "LF:NEXT"] {
            ready(db.add_record(name, Box::new(AiRecord::new(0.0)))).expect("add_record");
        }
        {
            let src = db.get_record("LF:SRC").expect("record");
            let mut inst = src.write();
            assert!(inst.load_link("INP", "LF:DST"));
        }
        db.build_lock_sets();
        let locks = &db.inner.record_locks;
        let before = locks.set_id_of(b"LF:SRC").expect("a set");
        assert_eq!(locks.set_id_of(b"LF:DST"), Some(before));
        assert_ne!(locks.set_id_of(b"LF:NEXT"), Some(before));

        let src = db.get_record("LF:SRC").expect("record");
        let gate = FrameGate::Taken(db.lock_instance(&src));
        let frame = gate.frame(&src);
        frame.write().common.putf = true;

        let crate::server::record::ParsedLink::Db(link) =
            crate::server::record::parse_output_link_v2("LF:DST.FLNK")
        else {
            panic!("a local DB link");
        };
        let mut visited = crate::server::database::ProcStack::new();
        let failed = db.write_db_link_value(
            &link,
            EpicsValue::String("LF:NEXT".into()),
            super::super::links::OutLinkSrc {
                putf: false,
                notify: super::super::links::OutNotify::None,
                field: "OUT",
            },
            &mut visited,
        );
        assert!(failed, "dbPut refuses a link field");
        assert_eq!(
            db.get_record("LF:DST")
                .expect("record")
                .read()
                .common
                .text
                .flnk(),
            ""
        );

        assert_eq!(
            locks.set_id_of(b"LF:SRC"),
            Some(before),
            "the frame's record stayed"
        );
        assert_eq!(locks.set_id_of(b"LF:DST"), Some(before));
        assert_ne!(locks.set_id_of(b"LF:NEXT"), Some(before));
        assert!(gate.set().holds(src.lock_record()));
        // The frame handle still borrows under the held set after the relink.
        frame.write().common.putf = false;
        drop(gate);
        assert!(!src.lock_record().set().is_locked());
    }

    /// Boundary: `ProcessAction::ArmWatchdog` run inside the frame
    /// `execute_process_actions` takes for a `special()` drain (histogram
    /// SDEL). C `wdogInit` runs under the caller's `dbScanLock` and takes
    /// nothing more, so the arm must read the record under the frame's
    /// single hold, not re-acquire its set.
    #[test]
    fn an_in_frame_watchdog_arm_reads_under_the_frame_s_single_hold() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use crate::error::CaResult;
        use crate::server::record::{FieldDesc, ProcessAction, ProcessOutcome, Record, RecordCell};
        use crate::types::EpicsValue;
        use std::sync::{Mutex, OnceLock, Weak};

        /// Arms a watchdog and records its set's depth each time the test
        /// thread asks for the interval.
        struct WatchdogProbe {
            cell: Arc<OnceLock<Weak<RecordCell>>>,
            depths: Arc<Mutex<Vec<usize>>>,
            thread: std::thread::ThreadId,
        }

        impl Record for WatchdogProbe {
            fn record_type(&self) -> &'static str {
                "watchdog_depth_probe"
            }
            fn process(&mut self) -> CaResult<ProcessOutcome> {
                Ok(ProcessOutcome::complete())
            }
            fn get_field(&self, name: &str) -> Option<EpicsValue> {
                match name {
                    "VAL" => Some(EpicsValue::Double(0.0)),
                    _ => None,
                }
            }
            fn put_field(&mut self, _name: &str, _value: EpicsValue) -> CaResult<()> {
                Ok(())
            }
            fn declared_fields(&self) -> &'static [FieldDesc] {
                &[]
            }
            fn watchdog_interval(&self) -> Option<Duration> {
                // `add_record` asks before the cell is known and the armed
                // tick asks from a callback thread; only the arm itself, on
                // the test thread, is measured.
                let cell = self.cell.get().and_then(Weak::upgrade);
                if let Some(cell) = cell.filter(|_| std::thread::current().id() == self.thread) {
                    let depth = cell.lock_record().set().depth.load(Ordering::Relaxed);
                    self.depths.lock().expect("probe mutex").push(depth);
                }
                Some(Duration::from_secs(3600))
            }
        }

        let cell = Arc::new(OnceLock::new());
        let depths = Arc::new(Mutex::new(Vec::new()));
        let db = PvDatabase::new();
        ready(db.add_record(
            "WD:ARM",
            Box::new(WatchdogProbe {
                cell: Arc::clone(&cell),
                depths: Arc::clone(&depths),
                thread: std::thread::current().id(),
            }),
        ))
        .expect("add_record");
        db.build_lock_sets();
        let rec = db.get_record("WD:ARM").expect("record");
        cell.set(Arc::downgrade(&rec)).expect("cell set once");
        let before = crate::runtime::task::background_timer_scheduled_total();

        let mut visited = crate::server::database::ProcStack::new();
        db.execute_process_actions(b"WD:ARM", &rec, [ProcessAction::ArmWatchdog], &mut visited);

        assert_eq!(
            crate::runtime::task::background_timer_scheduled_total(),
            before + 1,
            "the arm started the watchdog once"
        );
        assert_eq!(
            *depths.lock().expect("probe mutex"),
            [1],
            "the arm read the record once, under the frame's single hold"
        );
        // Both armed ticks (`add_record`'s and this one) take the set from a
        // callback thread, so whether it is locked says nothing about the
        // frame. This thread's own take is fresh only if the frame let go.
        let set = rec.lock_record().set();
        let hold = rec.lock_record().acquire();
        assert_eq!(set.owner.load(Ordering::Acquire), thread_key());
        assert_eq!(
            set.depth.load(Ordering::Relaxed),
            1,
            "the frame released the set"
        );
        drop(hold);
    }

    #[cfg(tokio_backend)]
    #[test]
    fn the_tasks_behind_a_get_of_a_held_record_go_on() {
        use crate::server::records::ai::AiRecord;
        let one = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .build()
            .unwrap();
        let db = PvDatabase::new();
        for (name, value) in [("HO:HELD", 1.0), ("HO:FREE", 2.0)] {
            ready(db.add_record(name, Box::new(AiRecord::new(value)))).expect("add_record");
        }
        db.build_lock_sets();
        let get = |name: &'static str| {
            let db = db.clone();
            move || db.get_pv(name).unwrap().to_f64()
        };
        let (free, held) = (get("HO:FREE"), get("HO:HELD"));

        let holding = db.lock_record("HO:HELD");
        let (answers, answered) = std::sync::mpsc::channel();
        let waiting = one.spawn(async move {
            tokio::spawn(async move { answers.send(free()).unwrap() });
            held()
        });
        assert_eq!(
            answered.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(Some(2.0)),
            "the task behind the waiting get ran while the record was held"
        );
        assert!(!waiting.is_finished());
        drop(holding);
        assert_eq!(one.block_on(waiting).unwrap(), Some(1.0));
    }
}
