// Re-export tokio sync primitives through the runtime facade.
pub use atomic_waker::AtomicWaker;
pub use std::sync::Arc;
pub use tokio::sync::{Mutex, Notify, RwLock, broadcast, oneshot};

mod atomic_waker;
pub mod mpsc;

/// Priority-inheritance mutex (epics-base 7-E `5a8b6e41` "epicsMutex
/// priority inheritance"). On Linux and RTEMS this wraps a `pthread_mutex_t`
/// configured with `PTHREAD_PRIO_INHERIT`, so a low-priority holder inherits
/// the priority of the highest-priority waiter.
///
/// Not behind a Cargo feature, because C's is not: `posix/osdMutex.c:71-88`
/// asks for `PTHREAD_PRIO_INHERIT` on every mutex, and real-time scheduling
/// is on by default here as it is in C
/// ([`crate::runtime::task::DEFAULT_POLICY`]). Without PI a SCHED_FIFO waiter
/// on a lock held by a SCHED_OTHER thread waits for as long as any other load
/// keeps the holder off the CPU. PI needs no privilege; where the kernel
/// refuses it the mutex degrades as C's does, see `pi_mutex::protocol`.
///
/// The parity target is a POSIX PI mutex on RTEMS too, not a classic-API
/// semaphore: base-on-RTEMS-6 compiles the POSIX arm
/// (`configure/toolchain.c:31-35` selects `OS_API = posix` for
/// `__RTEMS_MAJOR__ >= 5`, and `os/RTEMS-posix/osdMutex.c:8` is a single
/// `#include "../posix/osdMutex.c"`).
///
/// Note: tokio's async `Mutex` is unaffected — async tasks don't have
/// OS-level priorities to invert. `PriorityInheritanceMutex` is for
/// the blocking-Sync code paths (record locks, device-support callbacks,
/// some tracing sinks) where we hold a mutex while running with
/// SCHED_FIFO / SCHED_RR.
#[cfg(any(target_os = "linux", target_os = "rtems"))]
type MutexBackend<T> = pi_mutex::PiMutex<T>;

/// Every other target: `parking_lot::Mutex`. Real-time scheduling is not
/// applied there ([`crate::runtime::task::apply_to_current_thread`] reports
/// `Unsupported`), so every thread has one priority and PI would have
/// nothing to inherit.
#[cfg(not(any(target_os = "linux", target_os = "rtems")))]
type MutexBackend<T> = parking_lot::Mutex<T>;

/// C `epicsMutexId` — the mutex every EPICS lock in this port is built from,
/// and the only one `epicsMutexShowAll` can see.
///
/// A newtype over `MutexBackend` rather than a bare alias to it, for the
/// same reason C wraps a `pthread_mutex_t` in an `epicsMutexParm`: the mutex
/// has to be *findable*. C `calloc`s a node carrying the creation site,
/// `ellAdd`s it to a process-global `mutexList` under `epicsMutexGlobalLock`
/// (`epicsMutex.cpp:72-93`), and `ellDelete`s it in `epicsMutexDestroy`
/// (`:105-113`); `epicsMutexShowAll` then walks that list, and — this is what
/// forces the shape — *try-locks each entry* to answer `onlyLocked`
/// (`:129-146`).
///
/// Try-locking from the list means the list must hold an address that stays
/// valid while it is listed. There are two ways to have one, so there are two
/// types, and which one an owner uses is decided by whether it can pin:
///
/// - **This one, the movable one**, puts the backend behind an `Arc` and lists
///   it at construction — C's `calloc`ed node. The value moves freely (struct
///   fields returned by value, `LazyLock`, `Box::leak`), at the price of one
///   pointer load per lock. Use it unless the lock is on the record cycle.
/// - [`PinnedPriorityInheritanceMutex`] holds the backend inline and is listed
///   only through `Pin<&Self>`. Use it where that pointer load is measured and
///   the owner already lives in a `Pin<Arc<_>>` or a `'static`; an owner that
///   never calls `register` is simply not listed.
///
/// The creation site is [`std::panic::Location::caller`], which is C's
/// `__FILE__`/`__LINE__` reached without a macro: `epicsMutexCreate` is
/// `epicsMutexOsiCreate(__FILE__, __LINE__)` and `#[track_caller]` records the
/// same two facts at the same place.
pub type PriorityInheritanceMutex<T> = epics_mutex::MovableEpicsMutex<T>;

/// The inline, pinned `epicsMutexId` — see [`PriorityInheritanceMutex`] for
/// which of the two to use. Its lock and guard are the bare backend's.
pub type PinnedPriorityInheritanceMutex<T> = epics_mutex::PinnedEpicsMutex<T>;

/// One table, so the variants, [`CMutex::ALL`] and the C sites cannot drift.
macro_rules! c_mutexes {
    ($($(#[$doc:meta])* $variant:ident => $name:literal, $file:literal, [$($line:literal),+];)+) => {
        /// The C `epicsMutexCreate` a [`PriorityInheritanceMutex`] stands
        /// for. `new` takes one, so a listed lock without a C counterpart
        /// does not compile; a lock C does not list is an
        /// [`UnlistedPriorityInheritanceMutex`].
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum CMutex {
            $($(#[$doc])* $variant,)+
        }

        impl CMutex {
            pub const ALL: &'static [CMutex] = &[$(CMutex::$variant,)+];

            /// The C variable the mutex is stored in, `Class::member` for a
            /// class member.
            pub fn c_name(self) -> &'static str {
                match self {
                    $(CMutex::$variant => $name,)+
                }
            }

            /// The C file, relative to the EPICS base tree.
            pub fn c_file(self) -> &'static str {
                match self {
                    $(CMutex::$variant => $file,)+
                }
            }

            /// The lines in [`c_file`](Self::c_file) that create it.
            pub fn c_lines(self) -> &'static [u32] {
                match self {
                    $(CMutex::$variant => &[$($line),+],)+
                }
            }
        }
    };
}

c_mutexes! {
    LockSet => "ls->lock", "modules/database/src/ioc/db/dbLock.c", [86];
    /// An event, I/O Intr and periodic list's lock.
    ScanList => "scan_list", "modules/database/src/ioc/db/dbScan.c", [527, 604, 908];
    ScanEvent => "event_lock", "modules/database/src/ioc/db/dbScan.c", [469];
    PvdBucket => "pbucket->lock", "modules/database/src/ioc/dbStatic/dbPvdLib.c", [119];
    /// An `epicsMutex` class member.
    TimerQueue => "timerQueue::mutex", "modules/libcom/src/timer/timerPrivate.h", [115];
    ErrlogMsgQueue => "msgQueueLock", "modules/libcom/src/error/errlog.c", [588];
    GeneralTimeList => "timeListLock", "modules/libcom/src/osi/epicsGeneralTime.c", [91];
    TaskwdTasks => "tLock", "modules/libcom/src/taskwd/taskwd.c", [149];
    TaskwdMonitors => "mLock", "modules/libcom/src/taskwd/taskwd.c", [150];
    EvUserLock => "evUser->lock", "modules/database/src/ioc/db/dbEvent.c", [317];
    /// The first queue's, then each added queue's.
    EvQueWriteLock => "writelock", "modules/database/src/ioc/db/dbEvent.c", [310, 414];
}

/// The guard `PriorityInheritanceMutex::lock` hands out, nameable so a
/// caller can *store* one — the per-record write gate
/// (`server::database::record_lock`) holds a `'static` guard in a struct
/// field rather than a local.
///
/// `!Send` on every arm, and on the PI arms that is a correctness
/// requirement rather than a lint: POSIX requires a mutex to be unlocked by
/// the thread that locked it, so a guard that could migrate between threads
/// would eventually call `pthread_mutex_unlock` from a non-owner. It is also
/// what makes "no `.await` inside a lock window" a build error at every
/// spawn site instead of a review convention.
#[cfg(any(target_os = "linux", target_os = "rtems"))]
pub type PriorityInheritanceMutexGuard<'a, T> = pi_mutex::PiMutexGuard<'a, T>;

/// See [`PriorityInheritanceMutexGuard`] — `parking_lot`'s guard is already
/// `!Send` for the same reason.
#[cfg(not(any(target_os = "linux", target_os = "rtems")))]
pub type PriorityInheritanceMutexGuard<'a, T> = parking_lot::MutexGuard<'a, T>;

/// A priority-inheritance lock that is **not** on `epicsMutexShowAll`'s list,
/// for a lock C does not build with `epicsMutexCreate`: an `epicsEvent`'s
/// mutex (`posix/osdEvent.c:54`), an `epicsSpin` (`epicsRingBytesLocked`), or
/// a lock C has no counterpart for at all. Listing one would print an entry no
/// C IOC prints; [`PriorityInheritanceMutex`] is for the locks C lists.
///
/// Same backend, same guard and same PI arms as the listed type, so moving a
/// lock between the two changes what the list shows and nothing else.
pub struct UnlistedPriorityInheritanceMutex<T>(MutexBackend<T>);

impl<T> UnlistedPriorityInheritanceMutex<T> {
    pub fn new(value: T) -> Self {
        Self(MutexBackend::new(value))
    }

    #[inline]
    pub fn lock(&self) -> PriorityInheritanceMutexGuard<'_, T> {
        self.0.lock()
    }

    #[inline]
    pub fn try_lock(&self) -> Option<PriorityInheritanceMutexGuard<'_, T>> {
        self.0.try_lock()
    }

    #[cfg(tokio_backend)]
    fn try_lock_for(
        &self,
        wait: std::time::Duration,
    ) -> Option<PriorityInheritanceMutexGuard<'_, T>> {
        self.0.try_lock_for(wait)
    }
}

/// `parking_lot::Mutex` has `Debug`; see `PiMutex`'s `Debug` for why every
/// arm must.
impl<T: std::fmt::Debug> std::fmt::Debug for UnlistedPriorityInheritanceMutex<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.fmt(f)
    }
}

/// A mutex whose holder may wait for a record or a reply. A long wait for it
/// hands the tokio worker over, so that the tasks queued there go on.
///
/// It is for the record lock set, `GroupPvDef::atomic_write_lock`, the
/// sequencer's program lock (`Program::dynamic`), and every lock that is held
/// across a wait for one of these and waited for on a worker: the callback lock
/// of a program's PVs, the CA server's send lock, and its monitor gates and
/// deferred writes, which are held across a wait for the send lock.
///
/// Such a lock is never taken from a waker: tokio calls wakers from a worker's
/// driver too, where handing over panics and loses the worker. And a holder
/// never waits for a `spawn_blocking`: those who wait for the lock can take up
/// every thread of the blocking pool.
pub struct HandOverMutex<M>(M);

impl<M: HandOverLock> HandOverMutex<M> {
    pub const fn new(mutex: M) -> Self {
        Self(mutex)
    }

    #[inline]
    pub fn lock(&self) -> M::Guard<'_> {
        match self.try_lock() {
            Some(guard) => guard,
            None => self.wait(),
        }
    }

    #[inline]
    pub fn try_lock(&self) -> Option<M::Guard<'_>> {
        self.0.try_lock()
    }

    #[cold]
    #[inline(never)]
    fn wait(&self) -> M::Guard<'_> {
        #[cfg(tokio_backend)]
        return super::task::run_blocking_lock(|wait| self.0.try_lock_for(wait), || self.0.lock());
        #[cfg(not(tokio_backend))]
        self.0.lock()
    }
}

impl<M: std::fmt::Debug> std::fmt::Debug for HandOverMutex<M> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.fmt(f)
    }
}

mod sealed {
    pub trait Sealed {}
}

/// What a [`HandOverMutex`] can wrap. Sealed: these locks and no others.
pub trait HandOverLock: sealed::Sealed {
    type Guard<'a>
    where
        Self: 'a;

    fn lock(&self) -> Self::Guard<'_>;
    fn try_lock(&self) -> Option<Self::Guard<'_>>;
    /// [`Self::lock`], or `None` once `wait` is over.
    #[cfg(tokio_backend)]
    fn try_lock_for(&self, wait: std::time::Duration) -> Option<Self::Guard<'_>>;
}

macro_rules! hand_over_locks {
    ($($mutex:ty => $guard:ty;)+) => {$(
        impl<T> sealed::Sealed for $mutex {}

        impl<T> HandOverLock for $mutex {
            type Guard<'a>
                = $guard
            where
                Self: 'a;

            #[inline]
            fn lock(&self) -> Self::Guard<'_> {
                <$mutex>::lock(self)
            }

            #[inline]
            fn try_lock(&self) -> Option<Self::Guard<'_>> {
                <$mutex>::try_lock(self)
            }

            #[cfg(tokio_backend)]
            fn try_lock_for(&self, wait: std::time::Duration) -> Option<Self::Guard<'_>> {
                <$mutex>::try_lock_for(self, wait)
            }
        }
    )+};
}

hand_over_locks! {
    epics_mutex::MovableEpicsMutex<T> => PriorityInheritanceMutexGuard<'a, T>;
    UnlistedPriorityInheritanceMutex<T> => PriorityInheritanceMutexGuard<'a, T>;
    parking_lot::Mutex<T> => parking_lot::MutexGuard<'a, T>;
    parking_lot::ReentrantMutex<T> => parking_lot::ReentrantMutexGuard<'a, T>;
}

/// Diagnostic — `true` when the PI variant is active in this process.
///
/// Not a `cfg!`: PI is a probe, exactly as it is in C
/// (`posix/osdMutex.c:77-85`), so the answer is what the probe obtained
/// rather than what the build selected. See `pi_mutex::protocol` below.
pub fn is_pi_mutex_active() -> bool {
    #[cfg(any(target_os = "linux", target_os = "rtems"))]
    {
        pi_mutex::inherits()
    }
    #[cfg(not(any(target_os = "linux", target_os = "rtems")))]
    {
        false
    }
}

/// The RTEMS priority-protocol surface, declared here rather than taken from
/// `libc`.
///
/// `libc` (the pinned fork, `Cargo.toml`'s `[patch.crates-io]`) declares
/// `pthread_mutexattr_setprotocol` only for cygwin/qurt/teeos/aix and the
/// musl/glibc/uclibc modules, and defines `PTHREAD_PRIO_NONE`/`_INHERIT`/
/// `_PROTECT` only for aix/vxworks/l4re/qurt/apple/hurd/linux — there is no
/// newlib/rtems arm for either. Both exist on the target: the prototype in
/// newlib's `pthread.h:189-206`, the constants in `sys/_pthreadtypes.h:81-83`,
/// and `sys/features.h:394-395` turns `_POSIX_THREAD_PRIO_INHERIT` on
/// unconditionally for `__rtems__`. So the symbols are there at link time and
/// only the Rust binding is missing — the identical situation
/// [`crate::runtime::task`]'s `rtems_sched` block (`task.rs:987-1056`) already
/// solved for `pthread_setschedparam`.
///
/// Deliberately **not** redeclared here: `pthread_mutex_t`,
/// `pthread_mutexattr_t`, and the `pthread_mutex_*` / `pthread_mutexattr_init`
/// / `_destroy` functions. `libc` carries all of them for RTEMS at the
/// target's own widths (`__SIZEOF_PTHREAD_MUTEX_T = 64`,
/// `__SIZEOF_PTHREAD_MUTEXATTR_T = 24`, `src/unix/newlib/mod.rs:283`, `:329`,
/// `:392-393`). Restating a struct layout locally is how the `timespec` and
/// `sockaddr` defects happened; this block declares a function and two
/// integers and no layout at all.
#[cfg(target_os = "rtems")]
mod rtems_pi {
    use std::ffi::c_int;

    /// `sys/_pthreadtypes.h:81-83` on the arm-rtems6 toolchain.
    pub const PTHREAD_PRIO_NONE: c_int = 0;
    /// `sys/_pthreadtypes.h:81-83` on the arm-rtems6 toolchain.
    pub const PTHREAD_PRIO_INHERIT: c_int = 1;

    unsafe extern "C" {
        /// `pthread.h:189-206`; implemented in
        /// `cpukit/posix/src/mutexattrsetprotocol.c`. Absent from `libc`'s
        /// `newlib/rtems` module.
        pub fn pthread_mutexattr_setprotocol(
            attr: *mut libc::pthread_mutexattr_t,
            protocol: c_int,
        ) -> c_int;
    }
}

/// `pthread_mutex_t` with the target's priority protocol — one implementation
/// for both PI targets.
///
/// Linux and RTEMS differ in exactly one thing — where the protocol constant
/// comes from (`protocol` below) — so they share the mutex, the guard and the
/// `unsafe` rather than carrying two copies that must be fixed twice.
#[cfg(any(target_os = "linux", target_os = "rtems"))]
mod pi_mutex {
    use std::cell::UnsafeCell;
    use std::ffi::c_int;
    use std::ops::{Deref, DerefMut};

    use crate::runtime::cant_proceed::cant_proceed;

    #[cfg(target_os = "rtems")]
    use super::rtems_pi::{PTHREAD_PRIO_INHERIT, PTHREAD_PRIO_NONE, pthread_mutexattr_setprotocol};
    #[cfg(not(target_os = "rtems"))]
    use libc::{PTHREAD_PRIO_INHERIT, PTHREAD_PRIO_NONE, pthread_mutexattr_setprotocol};

    /// Whether the probe obtained priority inheritance.
    pub fn inherits() -> bool {
        protocol() == PTHREAD_PRIO_INHERIT
    }

    /// The protocol this process actually obtained, probed once.
    ///
    /// C does not assert PI on POSIX — it *probes* it. `globalAttrInit`
    /// (`posix/osdMutex.c:71-88`) sets `PTHREAD_PRIO_INHERIT` on the global
    /// attributes, builds one temporary mutex with them, and on failure
    /// silently downgrades both attributes to `PTHREAD_PRIO_NONE`
    /// (`:81-85`). `epicsMutexShowAll` then reports which it got
    /// (`:199-205`).
    ///
    /// We match that probe rather than treating a PI-unavailable result as
    /// fatal: PI is on in every Linux build, and a Linux kernel or sandbox
    /// without PI futexes runs a C IOC with plain mutexes, so it must run this
    /// one too; the RTEMS IOC has no iocsh, so a lock constructor that kills
    /// the boot thread leaves nobody to ask what happened. Degrading to a
    /// plain mutex loses priority inheritance and says so through
    /// [`is_pi_mutex_active`](super::is_pi_mutex_active); dying loses the IOC.
    /// The ENOMEM class is the other half of that split and is still fatal —
    /// see `new` below.
    ///
    /// Probed once per process, so the answer is one fact and not a per-mutex
    /// race — the `OnceLock` is this file's analogue of C's `pthread_once`.
    pub fn protocol() -> c_int {
        static PROTOCOL: std::sync::OnceLock<c_int> = std::sync::OnceLock::new();
        *PROTOCOL.get_or_init(|| {
            // SAFETY: `attr` and `probe` are stack locals of libc's own
            // widths, handed only to the pthread calls that own them, and each
            // is destroyed on every path that initialised it.
            unsafe {
                let mut attr: libc::pthread_mutexattr_t = std::mem::zeroed();
                if libc::pthread_mutexattr_init(&mut attr) != 0 {
                    return PTHREAD_PRIO_NONE;
                }
                let mut obtained = PTHREAD_PRIO_NONE;
                // C probes only when `setprotocol` itself succeeded
                // (`osdMutex.c:76`), and treats a failed temporary
                // `pthread_mutex_init` as "PI does not work here" (`:81`).
                if pthread_mutexattr_setprotocol(&mut attr, PTHREAD_PRIO_INHERIT) == 0 {
                    let mut probe: libc::pthread_mutex_t = std::mem::zeroed();
                    if libc::pthread_mutex_init(&mut probe, &attr) == 0 {
                        libc::pthread_mutex_destroy(&mut probe);
                        obtained = PTHREAD_PRIO_INHERIT;
                    }
                }
                libc::pthread_mutexattr_destroy(&mut attr);
                obtained
            }
        })
    }

    /// The `pthread_mutex_t` lives behind a `Box`, and that is a correctness
    /// requirement on RTEMS rather than a layout preference.
    ///
    /// RTEMS 6 binds a POSIX mutex to **its own address**: `pthread_mutex_init`
    /// stores `flags = ((uintptr_t) mutex ^ POSIX_MUTEX_MAGIC) | protocol`, and
    /// every later operation recomputes that from the address it is handed —
    /// `POSIX_MUTEX_VALIDATE_OBJECT` (`rtems/posix/muteximpl.h:445-459` (`rtems_6`),
    /// magic at `:64`) returns **`EINVAL`** when they disagree. So a
    /// `pthread_mutex_t` that is *relocated* after being initialised is dead:
    /// not slow, not unordered — every `lock` fails.
    ///
    /// Held inline, that is exactly what happened. `new` initialised the mutex
    /// in a stack local and then moved the struct out by value (and callers
    /// move it again — `record_lock`'s gates are `Box::leak(Box::new(…))`), so
    /// on target the first `lock()` returned 22 and the fatal exit below took
    /// the IOC down at boot. Measured; invisible on Linux because glibc's
    /// mutex carries no address in its state and survives the move.
    ///
    /// Boxing makes the invariant hold **by construction**: the mutex is
    /// allocated first and initialised at the address it will keep for its
    /// whole life, and moving a `PiMutex` moves a pointer. There is no move to
    /// forbid, so there is no runtime check, no `Pin` in the public API and
    /// nothing for a future call site to get wrong. It is also what `std` does
    /// for the same reason on every platform whose `pthread_mutex_t` cannot be
    /// relocated.
    ///
    /// **Not** fixed by zeroing and letting RTEMS auto-initialise: the
    /// auto-initialisation arm of that macro exists for
    /// `PTHREAD_MUTEX_INITIALIZER`, and it produces a *default* mutex — no
    /// protocol, i.e. no priority inheritance. That path would report success
    /// while silently giving up the property this type exists for.
    pub struct PiMutex<T> {
        inner: Box<UnsafeCell<libc::pthread_mutex_t>>,
        data: UnsafeCell<T>,
    }

    unsafe impl<T: Send> Send for PiMutex<T> {}
    unsafe impl<T: Send> Sync for PiMutex<T> {}

    impl<T> PiMutex<T> {
        pub fn new(value: T) -> Self {
            // Allocated before it is initialised, so `pthread_mutex_init` sees
            // the address the mutex keeps for life — see the type's doc.
            let mutex: Box<UnsafeCell<libc::pthread_mutex_t>> =
                Box::new(UnsafeCell::new(unsafe { std::mem::zeroed() }));
            unsafe {
                let mut attr: libc::pthread_mutexattr_t = std::mem::zeroed();
                let r = libc::pthread_mutexattr_init(&mut attr);
                if r != 0 {
                    cant_proceed(&format!("pthread_mutexattr_init failed: {r}"));
                }
                // `protocol()` is the probed value, so this call and
                // the `pthread_mutex_init` below are being made with exactly
                // the arguments the probe already proved acceptable. What
                // remains fatal here is the ENOMEM class, which is C's
                // `cantProceed` path (`osdMutex.c:98`), not the
                // PI-unavailable path C degrades on.
                let protocol = protocol();
                let r = pthread_mutexattr_setprotocol(&mut attr, protocol);
                if r != 0 {
                    cant_proceed(&format!(
                        "pthread_mutexattr_setprotocol({protocol}) failed: {r}"
                    ));
                }
                let r = libc::pthread_mutex_init(mutex.get(), &attr);
                if r != 0 {
                    cant_proceed(&format!("pthread_mutex_init failed: {r}"));
                }
                libc::pthread_mutexattr_destroy(&mut attr);
            }
            Self {
                inner: mutex,
                data: UnsafeCell::new(value),
            }
        }

        /// The address `pthread_mutex_init` was called with — the one RTEMS
        /// validates every later operation against, and the one
        /// `epicsMutexOsdShow` prints as `uaddr`.
        pub fn raw_addr(&self) -> usize {
            self.inner.get() as usize
        }

        /// `pthread_mutex_trylock`, the call C's `onlyLocked` filter makes on
        /// every list entry (`epicsMutex.cpp:137-142`).
        pub fn try_lock(&self) -> Option<PiMutexGuard<'_, T>> {
            // SAFETY: `trylock` never blocks, and the guard returned here
            // unlocks from this same thread, so POSIX's unlock-by-owner rule
            // holds.
            if unsafe { libc::pthread_mutex_trylock(self.inner.get()) } != 0 {
                return None;
            }
            Some(PiMutexGuard {
                mutex: self,
                _not_send: std::marker::PhantomData,
            })
        }

        /// [`Self::lock`], or `None` once `wait` is over. A real-time clock
        /// set back in between makes the wait longer by as much: POSIX has no
        /// other clock for this lock.
        #[cfg(tokio_backend)]
        pub fn try_lock_for(&self, wait: std::time::Duration) -> Option<PiMutexGuard<'_, T>> {
            let until = std::time::SystemTime::now() + wait;
            let until = until.duration_since(std::time::UNIX_EPOCH).ok()?;
            let until = libc::timespec {
                tv_sec: until.as_secs() as libc::time_t,
                tv_nsec: until.subsec_nanos() as _,
            };
            // SAFETY: as `try_lock`; the call blocks no longer than `until`.
            match unsafe { libc::pthread_mutex_timedlock(self.inner.get(), &until) } {
                0 => Some(PiMutexGuard {
                    mutex: self,
                    _not_send: std::marker::PhantomData,
                }),
                _ => None,
            }
        }

        pub fn lock(&self) -> PiMutexGuard<'_, T> {
            unsafe {
                let r = libc::pthread_mutex_lock(self.inner.get());
                if r != 0 {
                    // C `epicsMutexMustLock` (`epicsMutex.h:216-221`), which
                    // `3206c817c` left as the `cantProceed` call it always was.
                    cant_proceed(&format!("epics_mutex_must_lock() failed: {r}"));
                }
            }
            PiMutexGuard {
                mutex: self,
                _not_send: std::marker::PhantomData,
            }
        }
    }

    impl<T> Drop for PiMutex<T> {
        fn drop(&mut self) {
            unsafe {
                libc::pthread_mutex_destroy(self.inner.get());
            }
        }
    }

    /// The `parking_lot::Mutex` arm has `Debug`, so this arm must too.
    ///
    /// [`PriorityInheritanceMutex`](super::PriorityInheritanceMutex) is one
    /// type alias with three `cfg` arms, and any trait the fallback arm has
    /// that a PI arm lacks is a build break that only ever appears on the
    /// target: a `#[derive(Debug)]` on a struct holding one compiles on a
    /// developer's box and fails for `armv7-rtems-eabihf`. That is how this
    /// impl was found — `qsrv::group_config::GroupPvDef` (`#[derive(Debug,
    /// Clone)]`, holding the L33 atomic-write lock) is the first such struct,
    /// and it broke nothing until the crate entered the RTEMS gate. The
    /// guard's `!Send` note above already states the rule for auto traits;
    /// this is the same rule for the named ones.
    ///
    /// `try_lock` rather than `lock`, matching `parking_lot`: a `Debug` impl
    /// that blocks deadlocks the moment anything formats a structure while the
    /// lock is held — including a panic message on the locking thread.
    impl<T: std::fmt::Debug> std::fmt::Debug for PiMutex<T> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            // SAFETY: `trylock` never blocks. On success this thread owns the
            // mutex for the read below and unlocks before returning, so the
            // POSIX "unlock by the locking thread" rule holds.
            let acquired = unsafe { libc::pthread_mutex_trylock(self.inner.get()) } == 0;
            if !acquired {
                return f
                    .debug_struct("PiMutex")
                    .field("data", &"<locked>")
                    .finish();
            }
            let out = f
                .debug_struct("PiMutex")
                .field("data", unsafe { &*self.data.get() })
                .finish();
            unsafe {
                libc::pthread_mutex_unlock(self.inner.get());
            }
            out
        }
    }

    pub struct PiMutexGuard<'a, T> {
        mutex: &'a PiMutex<T>,
        /// Makes the guard `!Send`, which `&PiMutex<T>` alone does not.
        ///
        /// Not a lint: POSIX requires `pthread_mutex_unlock` to be called by
        /// the thread that locked the mutex (and an RTEMS PI mutex enforces
        /// ownership), so a guard that could be moved to another thread and
        /// dropped there would unlock from a non-owner. `parking_lot`'s
        /// guard — the fallback arm's — is `!Send` for the same
        /// reason, so this also keeps the two arms' auto traits identical
        /// and the "no `.await` under a lock" build error target-independent.
        _not_send: std::marker::PhantomData<*const ()>,
    }

    impl<T> Deref for PiMutexGuard<'_, T> {
        type Target = T;
        fn deref(&self) -> &T {
            unsafe { &*self.mutex.data.get() }
        }
    }

    impl<T> DerefMut for PiMutexGuard<'_, T> {
        fn deref_mut(&mut self) -> &mut T {
            unsafe { &mut *self.mutex.data.get() }
        }
    }

    impl<T> Drop for PiMutexGuard<'_, T> {
        fn drop(&mut self) {
            unsafe {
                libc::pthread_mutex_unlock(self.mutex.inner.get());
            }
        }
    }
}

/// C `epicsMutex.cpp`'s `mutexList` and the node on it.
///
/// The whole module exists so `epicsMutexShowAll` can answer the question it
/// is run to answer — *which lock is held right now* — rather than only how
/// many exist. That answer needs a try-lock on a backend that is still there.
///
/// **Invariant:** a listed backend's address is valid for as long as its entry
/// is listed, and its owner's `Drop` removes the entry under the list lock
/// before the backend's memory goes. The two mutex types differ only in what
/// keeps the address valid: [`MovableEpicsMutex`](epics_mutex::MovableEpicsMutex) holds the backend behind an
/// `Arc`, so the owner can move freely; [`PinnedEpicsMutex`](epics_mutex::PinnedEpicsMutex) holds it inline
/// and lists it only through `Pin<&Self>`, whose drop guarantee is that the
/// memory is neither moved nor reused before `Drop` runs.
mod epics_mutex {
    use std::marker::PhantomPinned;
    use std::panic::Location;
    use std::pin::Pin;
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::{Arc, Mutex};

    use super::MutexBackend;

    /// C's `onlyLocked` try-lock, type-erased. C needs no equivalent because
    /// its node's payload is opaque bytes; here the backend is generic and the
    /// list must be one list.
    trait LockProbe: Send + Sync {
        fn is_locked(&self) -> bool;
    }

    impl<T: Send> LockProbe for MutexBackend<T> {
        fn is_locked(&self) -> bool {
            match self.try_lock() {
                Some(guard) => {
                    drop(guard);
                    false
                }
                None => true,
            }
        }
    }

    /// One entry of C's `mutexList` (`epicsMutex.cpp:39`). `addr` and
    /// `osd_addr` are the numbers C prints and are never turned back into a
    /// pointer; `backend` is dereferenced only under the list lock.
    struct Entry {
        id: u64,
        c_mutex: super::CMutex,
        file: &'static str,
        line: u32,
        addr: usize,
        osd_addr: usize,
        backend: *const dyn LockProbe,
    }

    // SAFETY: `backend` is only dereferenced under `MUTEXES`' lock, and the
    // module invariant keeps it valid for as long as the entry is listed.
    unsafe impl Send for Entry {}

    /// Creation order, as C's `ellAdd` appends.
    static MUTEXES: Mutex<Vec<Entry>> = Mutex::new(Vec::new());
    static NEXT_ID: AtomicU64 = AtomicU64::new(1);

    /// A poisoned list is still a readable list — the same reasoning as the
    /// thread registry's: a panic while formatting one row must not make the
    /// IOC's lock report permanently unavailable.
    fn lock() -> std::sync::MutexGuard<'static, Vec<Entry>> {
        MUTEXES.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// C `ellAdd` in `epicsMutexOsiCreate`. The caller guarantees `backend`
    /// stays valid until it calls [`deregister`] with the returned id.
    fn register<T: Send + 'static>(
        list: &mut Vec<Entry>,
        backend: &MutexBackend<T>,
        site: &'static Location<'static>,
        c_mutex: super::CMutex,
    ) -> u64 {
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        list.push(Entry {
            id,
            c_mutex,
            file: site.file(),
            line: site.line(),
            addr: backend as *const MutexBackend<T> as usize,
            osd_addr: osd_addr(backend),
            backend: backend as &dyn LockProbe as *const dyn LockProbe,
        });
        id
    }

    /// C `ellDelete` in `epicsMutexDestroy` (`epicsMutex.cpp:105-113`).
    fn deregister(id: u64) {
        lock().retain(|entry| entry.id != id);
    }

    /// C `epicsMutexId` (`epicsMutex.cpp:72-93`) for an owner that moves:
    /// listed at construction, at the address of an `Arc`-held backend.
    ///
    /// `Arc` rather than `Box` because a `Box` asserts unique access to its
    /// pointee every time it moves, which the list's pointer would violate.
    /// The price is a pointer load on every lock; an owner that can pin the
    /// mutex uses [`PinnedEpicsMutex`] instead.
    pub struct MovableEpicsMutex<T> {
        inner: Arc<MutexBackend<T>>,
        id: u64,
    }

    impl<T: Send + 'static> MovableEpicsMutex<T> {
        /// C `epicsMutexCreate()` — `epicsMutexOsiCreate(__FILE__, __LINE__)`.
        #[track_caller]
        pub fn new(value: T, c_mutex: super::CMutex) -> Self {
            let inner = Arc::new(MutexBackend::new(value));
            let id = register(&mut lock(), &inner, Location::caller(), c_mutex);
            Self { inner, id }
        }
    }

    impl<T> MovableEpicsMutex<T> {
        /// The address this mutex is listed under — C's `epicsMutexId`, the
        /// same number [`MutexInfo::addr`] reports.
        pub fn registered_addr(&self) -> usize {
            Arc::as_ptr(&self.inner) as usize
        }

        pub fn lock(&self) -> super::PriorityInheritanceMutexGuard<'_, T> {
            self.inner.lock()
        }

        /// C `epicsMutexTryLock`.
        pub fn try_lock(&self) -> Option<super::PriorityInheritanceMutexGuard<'_, T>> {
            self.inner.try_lock()
        }

        /// [`Self::lock`], or `None` once `wait` is over.
        #[cfg(tokio_backend)]
        pub(super) fn try_lock_for(
            &self,
            wait: std::time::Duration,
        ) -> Option<super::PriorityInheritanceMutexGuard<'_, T>> {
            self.inner.try_lock_for(wait)
        }

        /// The address `pthread_mutex_init` was called with — the one RTEMS
        /// validates every later operation against, and the one C's
        /// `epicsMutexOsdShow` prints as `uaddr`.
        #[cfg(any(target_os = "linux", target_os = "rtems"))]
        pub fn raw_addr(&self) -> usize {
            self.inner.raw_addr()
        }
    }

    /// Off the list before `inner` is dropped, which is what keeps a walk
    /// holding the list lock looking at live mutexes.
    impl<T> Drop for MovableEpicsMutex<T> {
        fn drop(&mut self) {
            deregister(self.id);
        }
    }

    /// `parking_lot::Mutex` has `Debug`, so this must too — a `#[derive(Debug)]`
    /// on a struct holding one would otherwise break on whichever arm lacked it.
    impl<T: std::fmt::Debug> std::fmt::Debug for MovableEpicsMutex<T> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            self.inner.fmt(f)
        }
    }

    /// C `epicsMutexId` for an owner that is pinned: the backend is inline, so
    /// a lock costs what the bare backend costs, and the mutex is listed only
    /// once [`register`](Self::register) sees it pinned.
    ///
    /// `PhantomPinned` is load-bearing twice: it is what makes `Pin` promise
    /// the address, and it is what tells the compiler a `&mut` to this value
    /// does not exclude the list's pointer (the same exemption every
    /// intrusive list relies on).
    pub struct PinnedEpicsMutex<T> {
        backend: MutexBackend<T>,
        site: &'static Location<'static>,
        /// 0 until listed.
        id: AtomicU64,
        _pinned: PhantomPinned,
    }

    impl<T: Send + 'static> PinnedEpicsMutex<T> {
        /// C `epicsMutexCreate()`; not listed until [`register`](Self::register).
        #[track_caller]
        pub fn new(value: T) -> Self {
            Self {
                backend: MutexBackend::new(value),
                site: Location::caller(),
                id: AtomicU64::new(0),
                _pinned: PhantomPinned,
            }
        }

        /// C `ellAdd`. Idempotent, because a second entry would outlive the
        /// one `Drop` removes.
        pub fn register(self: Pin<&Self>, c_mutex: super::CMutex) {
            let mut list = lock();
            if self.id.load(Ordering::Relaxed) == 0 {
                let id = register(&mut list, &self.backend, self.site, c_mutex);
                self.id.store(id, Ordering::Relaxed);
            }
        }
    }

    impl<T> PinnedEpicsMutex<T> {
        #[inline]
        pub fn lock(&self) -> super::PriorityInheritanceMutexGuard<'_, T> {
            self.backend.lock()
        }

        /// C `epicsMutexTryLock`.
        #[inline]
        pub fn try_lock(&self) -> Option<super::PriorityInheritanceMutexGuard<'_, T>> {
            self.backend.try_lock()
        }

        /// The address this mutex is listed under once registered.
        pub fn registered_addr(&self) -> usize {
            &self.backend as *const MutexBackend<T> as usize
        }
    }

    /// Runs before the pinned memory is reused, which `Pin` guarantees.
    impl<T> Drop for PinnedEpicsMutex<T> {
        fn drop(&mut self) {
            let id = *self.id.get_mut();
            if id != 0 {
                deregister(id);
            }
        }
    }

    impl<T: std::fmt::Debug> std::fmt::Debug for PinnedEpicsMutex<T> {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            self.backend.fmt(f)
        }
    }

    #[cfg(any(target_os = "linux", target_os = "rtems"))]
    fn osd_addr<T>(inner: &MutexBackend<T>) -> usize {
        inner.raw_addr()
    }

    /// The fallback backend has no OS object under it, so the address that
    /// stands in for C's `uaddr` is the lock's own — see [`super::MUTEX_OSD_LABEL`],
    /// which says which of the two this build printed.
    #[cfg(not(any(target_os = "linux", target_os = "rtems")))]
    fn osd_addr<T>(inner: &MutexBackend<T>) -> usize {
        inner as *const MutexBackend<T> as usize
    }

    /// One row of C's `epicsMutexShow` (`epicsMutex.cpp:118-127`).
    #[derive(Clone, Debug)]
    pub struct MutexInfo {
        c_mutex: super::CMutex,
        addr: usize,
        osd_addr: usize,
        file: &'static str,
        line: u32,
    }

    impl MutexInfo {
        /// The C lock this entry stands for.
        pub fn c_mutex(&self) -> super::CMutex {
            self.c_mutex
        }

        /// C prints the node address as the mutex's identity; this is that
        /// address, and it is stable for the mutex's whole life.
        pub fn addr(&self) -> usize {
            self.addr
        }

        /// Where the mutex was created — C's `pFileName` and `lineno`.
        pub fn file(&self) -> &'static str {
            self.file
        }

        pub fn line(&self) -> u32 {
            self.line
        }

        /// C `epicsMutexShow` plus, above `level` 0, `epicsMutexOsdShow`
        /// (`os/posix/osdMutex.c:188-195`).
        pub fn show_lines(&self, level: u32) -> Vec<String> {
            let mut lines = vec![format!(
                "epicsMutexId {:#x} source {} line {}",
                self.addr, self.file, self.line
            )];
            if level > 0 {
                lines.push(format!(
                    "    {} uaddr={:#x}",
                    super::MUTEX_OSD_LABEL,
                    self.osd_addr
                ));
            }
            lines
        }
    }

    /// What C prints from one `epicsMutexShowAll` call: the whole list's
    /// length, then the rows that passed `onlyLocked`.
    ///
    /// Both come out of one lock acquisition. C reads `ellCount` outside the
    /// list lock and walks inside it (`epicsMutex.cpp:133-136`), so its count
    /// and its rows can disagree by a mutex created in between; there is no
    /// reason to reproduce that.
    pub struct MutexReport {
        pub total: usize,
        pub shown: Vec<MutexInfo>,
    }

    /// C `epicsMutexShowAll`'s list walk (`epicsMutex.cpp:129-146`).
    ///
    /// `only_locked` is C's try-lock filter. C's mutexes are recursive, so its
    /// filter reads "held by another thread"; this port's are not reentrant
    /// (see `server::database::record_lock`), so the filter reads "cannot be
    /// acquired right now". The two agree for every caller that matters — the
    /// iocsh thread holds none of these locks while running the command — and
    /// the second is the honest phrasing of a non-recursive lock's try-lock.
    pub fn report(only_locked: bool) -> MutexReport {
        let entries = lock();
        let mut shown = Vec::new();
        for entry in entries.iter() {
            // SAFETY: listed, and the list lock is held — the module invariant.
            if only_locked && !unsafe { &*entry.backend }.is_locked() {
                continue;
            }
            shown.push(MutexInfo {
                c_mutex: entry.c_mutex,
                addr: entry.addr,
                osd_addr: entry.osd_addr,
                file: entry.file,
                line: entry.line,
            });
        }
        MutexReport {
            total: entries.len(),
            shown,
        }
    }
}

pub use epics_mutex::{MutexInfo, MutexReport};

/// What this build's mutex actually is, for the `uaddr` line C prints from
/// `epicsMutexOsdShow`. Naming it `pthread_mutex_t*` on the fallback arm would
/// claim an OS object that arm does not create.
#[cfg(any(target_os = "linux", target_os = "rtems"))]
pub const MUTEX_OSD_LABEL: &str = "pthread_mutex_t*";

/// See [`MUTEX_OSD_LABEL`].
#[cfg(not(any(target_os = "linux", target_os = "rtems")))]
pub const MUTEX_OSD_LABEL: &str = "parking_lot::Mutex*";

/// Every EPICS mutex in the process, filtered as C's `onlyLocked` filters —
/// `epicsMutexShowAll`'s list walk.
pub fn mutex_report(only_locked: bool) -> MutexReport {
    epics_mutex::report(only_locked)
}

/// C `epicsMutexOsdShowAll` (`os/posix/osdMutex.c:197-210`), the line
/// `epicsMutexShowAll` prints between the count and the rows.
///
/// C has a third answer, `PI not supported`, for a build where
/// `_POSIX_THREAD_PRIO_INHERIT` is undefined. There is no such build here: the
/// fallback arm is a deliberate choice not to use a pthread mutex at all, so
/// the honest report is that PI is not enabled, which is what
/// [`is_pi_mutex_active`] already answers.
pub fn osd_show_all_line() -> &'static str {
    if is_pi_mutex_active() {
        "PI is enabled"
    } else {
        "PI is not enabled"
    }
}

/// C's WIN32 `epicsEvent` and its timed wait (`os/WIN32/osdEvent.c:95-144`):
/// an auto-reset event, waited on beside a per-thread high-resolution
/// waitable timer armed for the deadline (`osdThread.c:547-551`). std's
/// timed waits take whole milliseconds, which Windows ends on the next
/// scheduler tick — up to 15.6 ms past the deadline.
#[cfg(windows)]
mod win_event {
    use std::time::Instant;

    use windows_sys::Win32::Foundation::{CloseHandle, HANDLE, WAIT_OBJECT_0, WAIT_TIMEOUT};
    use windows_sys::Win32::System::Threading::{
        CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, CreateEventW, CreateWaitableTimerExW,
        CreateWaitableTimerW, INFINITE, SetEvent, SetWaitableTimer, TIMER_ALL_ACCESS,
        WaitForMultipleObjects, WaitForSingleObject,
    };

    use crate::runtime::cant_proceed::cant_proceed;

    /// A kernel handle this process owns and closes.
    struct Owned(HANDLE);

    // SAFETY: an event or timer handle names a process-wide kernel object,
    // which any thread may wait on, signal or close.
    unsafe impl Send for Owned {}
    unsafe impl Sync for Owned {}

    impl Owned {
        fn new(handle: HANDLE, what: &str) -> Self {
            if handle.is_null() {
                cant_proceed(&format!(
                    "{what} failed: {}",
                    std::io::Error::last_os_error()
                ));
            }
            Owned(handle)
        }
    }

    impl Drop for Owned {
        fn drop(&mut self) {
            // SAFETY: the handle is ours and open; nothing uses it after this.
            unsafe { CloseHandle(self.0) };
        }
    }

    /// `osdThreadGetTimer`'s timer: high resolution where Windows has it, the
    /// tick-bound kind before that, as C falls back.
    fn thread_timer() -> Owned {
        // SAFETY: null attributes and name; documented flag and access.
        let timer = unsafe {
            CreateWaitableTimerExW(
                std::ptr::null(),
                std::ptr::null(),
                CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                TIMER_ALL_ACCESS,
            )
        };
        let timer = if timer.is_null() {
            // SAFETY: null attributes and name, auto-reset.
            unsafe { CreateWaitableTimerW(std::ptr::null(), 0, std::ptr::null()) }
        } else {
            timer
        };
        Owned::new(timer, "CreateWaitableTimer")
    }

    thread_local! {
        static TIMER: Owned = thread_timer();
    }

    /// C's WIN32 `epicsEventId`: auto-reset, so a signal with no waiter is
    /// kept for the next wait, and two signals before a wait are one.
    pub(crate) struct WinEvent(Owned);

    impl WinEvent {
        pub(crate) fn new() -> Self {
            // SAFETY: null attributes and name; auto-reset, initially empty.
            let event = unsafe { CreateEventW(std::ptr::null(), 0, 0, std::ptr::null()) };
            WinEvent(Owned::new(event, "CreateEvent"))
        }

        pub(crate) fn signal(&self) {
            // SAFETY: the handle is an open event.
            if unsafe { SetEvent(self.0.0) } == 0 {
                cant_proceed(&format!(
                    "SetEvent failed: {}",
                    std::io::Error::last_os_error()
                ));
            }
        }

        pub(crate) fn wait(&self) {
            // SAFETY: the handle is an open event.
            let waited = unsafe { WaitForSingleObject(self.0.0, INFINITE) };
            if waited != WAIT_OBJECT_0 {
                cant_proceed(&format!(
                    "WaitForSingleObject failed: {waited:#x}, {}",
                    std::io::Error::last_os_error()
                ));
            }
        }

        /// `true` when signalled, consuming the signal; `false` once
        /// `deadline` has passed. A deadline already past polls.
        pub(crate) fn wait_until(&self, deadline: Instant) -> bool {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                // SAFETY: the handle is an open event.
                return answer(unsafe { WaitForSingleObject(self.0.0, 0) });
            }
            // Relative, in 100 ns units rounded up, as C's `nIvals`.
            let due = -i64::try_from(left.as_nanos().div_ceil(100)).unwrap_or(i64::MAX);
            let wait = |timer: &Owned| {
                // SAFETY: an open timer, no completion routine; `due` outlives
                // the call.
                if unsafe { SetWaitableTimer(timer.0, &due, 0, None, std::ptr::null(), 0) } == 0 {
                    cant_proceed(&format!(
                        "SetWaitableTimer failed: {}",
                        std::io::Error::last_os_error()
                    ));
                }
                let handles = [self.0.0, timer.0];
                // SAFETY: both handles are open and the count is the array's.
                answer(unsafe { WaitForMultipleObjects(2, handles.as_ptr(), 0, INFINITE) })
            };
            // Only a wait from another thread-local's destructor finds the
            // timer gone.
            TIMER
                .try_with(|timer| wait(timer))
                .unwrap_or_else(|_| wait(&thread_timer()))
        }
    }

    /// C's outcomes: the event, then the timer or a poll's timeout, then a
    /// failed wait.
    fn answer(waited: u32) -> bool {
        match waited {
            WAIT_OBJECT_0 => true,
            w if w == WAIT_OBJECT_0 + 1 || w == WAIT_TIMEOUT => false,
            _ => cant_proceed(&format!(
                "WaitForMultipleObjects failed: {waited:#x}, {}",
                std::io::Error::last_os_error()
            )),
        }
    }
}

/// One thread's sleep and the wake that ends it, as a binary token: a wake
/// with nobody asleep is kept for the next sleep, and a sleep may also end
/// with no wake at all. Only the thread that made it may sleep on it.
///
/// std's thread parker, except on Windows, where std's timed park ends on
/// the scheduler tick; there it is C's own event wait (`win_event`).
#[cfg(not(windows))]
pub(crate) struct Sleeper(std::thread::Thread);

#[cfg(not(windows))]
impl Sleeper {
    pub(crate) fn new() -> Self {
        Sleeper(std::thread::current())
    }

    pub(crate) fn wake(&self) {
        self.0.unpark();
    }

    pub(crate) fn sleep(&self) {
        std::thread::park();
    }

    pub(crate) fn sleep_until(&self, deadline: std::time::Instant) {
        std::thread::park_timeout(deadline.saturating_duration_since(std::time::Instant::now()));
    }
}

/// See the non-Windows `Sleeper`.
#[cfg(windows)]
pub(crate) struct Sleeper(win_event::WinEvent);

#[cfg(windows)]
impl Sleeper {
    pub(crate) fn new() -> Self {
        Sleeper(win_event::WinEvent::new())
    }

    pub(crate) fn wake(&self) {
        self.0.signal();
    }

    pub(crate) fn sleep(&self) {
        self.0.wait();
    }

    pub(crate) fn sleep_until(&self, deadline: std::time::Instant) {
        let _ = self.0.wait_until(deadline);
    }
}

/// A one-shot "this thread has started" latch, C's `startStopEvent`
/// handshake (`callback.c:216`, `:333`; `dbCa.c:355-357`): the spawner
/// [`wait`](StartWait::wait)s until the started thread drops its
/// [`StartSignal`], which a panic in its startup does too.
///
/// An [`EpicsEvent`] rather than [`Event`] or a channel, because those can
/// sleep in `thread::park`, which swallows any unpark meant for the
/// spawner's own future — a spawner inside a `park_on` poll would lose
/// that wake and park for good.
pub fn start_latch() -> (StartSignal, StartWait) {
    let event = std::sync::Arc::new(EpicsEvent::new());
    (StartSignal(event.clone()), StartWait(event))
}

/// The started thread's half of [`start_latch`]; dropping it releases the
/// spawner.
pub struct StartSignal(std::sync::Arc<EpicsEvent>);

impl Drop for StartSignal {
    fn drop(&mut self) {
        self.0.signal();
    }
}

/// The spawner's half of [`start_latch`].
pub struct StartWait(std::sync::Arc<EpicsEvent>);

impl StartWait {
    /// Block until the [`StartSignal`] is dropped.
    pub fn wait(self) {
        self.0.wait();
    }
}

/// C `epicsEventId` as `osdEvent.c` builds it: a binary latch over a mutex
/// and a condition variable. [`signal`](Self::signal) with no waiter is kept
/// for the next wait, and two signals before a wait are one — unlike
/// [`Event`], which is a condition wait and keeps nothing. Any number of
/// threads may wait; each signal releases one.
///
/// The lock is held only to flip the latch. It is std's, not the
/// priority-inheriting mutex C's is (`osdEvent.c:54`). On Windows it is C's
/// WIN32 event instead, whose timed wait is not bound to the scheduler tick.
pub struct EpicsEvent {
    #[cfg(not(windows))]
    full: std::sync::Mutex<bool>,
    #[cfg(not(windows))]
    cv: std::sync::Condvar,
    /// Made on first use, so [`new`](Self::new) stays `const`.
    #[cfg(windows)]
    event: std::sync::OnceLock<win_event::WinEvent>,
}

/// A C `epicsEventWaitWithTimeout` timeout as posix `convertDoubleToWakeTime`
/// clamps it (`osdTime.cpp:97-100`): a negative one is 0 and anything past ten
/// years is ten years. NaN slips past both of C's tests into an undefined
/// `time_t` cast; it is 0 here.
pub fn event_wait_timeout(secs: f64) -> std::time::Duration {
    const TEN_YEARS: f64 = 60.0 * 60.0 * 24.0 * 3652.5;
    if secs > 0.0 {
        crate::runtime::time::duration_from_secs(secs.min(TEN_YEARS))
    } else {
        std::time::Duration::ZERO
    }
}

impl EpicsEvent {
    /// `epicsEventWaitWithTimeout`: true when signalled, consuming the
    /// signal; false at the timeout, with a signal that lands with it left
    /// for the next wait, as C (`osdEvent.c:134-138`). `secs` at or below 0, or NaN, polls; above
    /// ten years it is ten years, as C caps it.
    pub fn wait_timeout(&self, secs: f64) -> bool {
        let Some(deadline) = std::time::Instant::now().checked_add(event_wait_timeout(secs)) else {
            self.wait();
            return true;
        };
        self.wait_until(deadline)
    }

    /// `epicsEventTryWait`: [`wait_timeout`](Self::wait_timeout) with 0.
    pub fn try_wait(&self) -> bool {
        self.wait_timeout(0.0)
    }
}

#[cfg(not(windows))]
impl EpicsEvent {
    /// `epicsEventCreate(epicsEventEmpty)`.
    pub const fn new() -> Self {
        EpicsEvent {
            full: std::sync::Mutex::new(false),
            cv: std::sync::Condvar::new(),
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, bool> {
        self.full
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// `epicsEventSignal`.
    pub fn signal(&self) {
        *self.lock() = true;
        self.cv.notify_one();
    }

    /// `epicsEventMustWait`: until signalled, consuming the signal.
    pub fn wait(&self) {
        let mut full = self.lock();
        while !*full {
            full = self
                .cv
                .wait(full)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
        *full = false;
    }

    fn wait_until(&self, deadline: std::time::Instant) -> bool {
        let mut full = self.lock();
        while !*full {
            let now = std::time::Instant::now();
            if now >= deadline {
                return false;
            }
            let (guard, wait) = self
                .cv
                .wait_timeout(full, deadline - now)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            full = guard;
            // C's ETIMEDOUT branch: a wait that reached the deadline is a
            // timeout even when the event filled with it. A timed-out report
            // the clock does not yet agree with is not a timeout, so that
            // wait goes on.
            if wait.timed_out() && std::time::Instant::now() >= deadline {
                return false;
            }
        }
        *full = false;
        true
    }
}

#[cfg(windows)]
impl EpicsEvent {
    /// `epicsEventCreate(epicsEventEmpty)`.
    pub const fn new() -> Self {
        EpicsEvent {
            event: std::sync::OnceLock::new(),
        }
    }

    fn event(&self) -> &win_event::WinEvent {
        self.event.get_or_init(win_event::WinEvent::new)
    }

    /// `epicsEventSignal`.
    pub fn signal(&self) {
        self.event().signal();
    }

    /// `epicsEventMustWait`: until signalled, consuming the signal.
    pub fn wait(&self) {
        self.event().wait();
    }

    fn wait_until(&self, deadline: std::time::Instant) -> bool {
        self.event().wait_until(deadline)
    }
}

impl Default for EpicsEvent {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for EpicsEvent {
    #[cfg(not(windows))]
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EpicsEvent")
            .field("full", &*self.lock())
            .finish()
    }

    /// A WIN32 event's state can only be read by consuming it.
    #[cfg(windows)]
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EpicsEvent").finish_non_exhaustive()
    }
}

/// C `epicsEventId` with one waiting thread — the wake-up half of a facility
/// whose state is guarded by a [`PriorityInheritanceMutex`].
///
/// Every background facility C has is built from two primitives, not one: a
/// mutex over the state, and a **separate** event the worker sleeps on —
/// `msgQueueLock` beside `waitForWork` (`errlog.c:93-95`), the `onceQ` ring's
/// spinlock beside `onceSem` (`dbScan.c:65-68`), the timer queue's mutex
/// beside its event (`timerPrivate.h:115,161`). A Rust port reaches for
/// `Mutex` + `Condvar` instead, which fuses them, and the fusion is what
/// costs the priority-inheritance property: a `Condvar` can only wait on the
/// `std::sync::Mutex` it is paired with, so every requester of the facility —
/// a scan thread at ScanHigh, a device callback at High — ends up blocking on
/// a non-PI lock that the facility's own Low-priority worker holds, for as
/// long as anything in between cares to run.
///
/// Keeping the two apart is what lets the state lock be the PI one. The wake
/// then needs no lock at all: this is one latch plus the waiter's
/// `Sleeper`, so a signaller touches that and nothing any other requester
/// shares. C's `epicsEvent` is itself a PI mutex and a condvar
/// (`osdEvent.c:29-31`, `:54` through `globalAttrDefault`,
/// `osdMutex.c:71-73`); this has no mutex of its own to invert.
///
/// # It is a condition wait, not a token
///
/// [`signal`](Self::signal) releases a waiter that has announced itself and
/// does nothing at all otherwise — unlike C's `epicsEventSignal`, which
/// latches `isFull` for a wait that has not happened yet (`osdEvent.c:87-90`).
/// What makes that safe is that the waiter never sleeps on the event alone:
/// it sleeps on a *condition over the shared state*, re-polled on every
/// announcement. So a caller MUST publish its work before signalling, and the
/// waiter's `ready` MUST read that work. A signal whose work is not yet
/// visible is not a lost wake-up — it is a wake-up the waiter's own poll will
/// make for itself.
///
/// The announce/poll pair is sequentially consistent on both sides, which is
/// what closes the window a plain flag would leave: a signaller publishes its
/// work and then tests the latch, a waiter stores the latch and then polls for
/// work, so at least one of the two sees the other. What it does not close on
/// its own is a signaller stopped after taking the announcement and before the
/// `unpark` it owes; [`signal`](Self::signal) is three-state for that.
pub struct Event {
    /// `SLEEPING` only between the waiter announcing that it is about to park
    /// and the wake that releases it, so a signaller's compare-exchange is
    /// itself the test for whether anyone is there to wake.
    state: std::sync::atomic::AtomicU32,
    /// The waiter's sleep, published by [`Event::waiter`] before the state
    /// can ever read `SLEEPING` — a signaller that finds the event sleeping
    /// finds a sleeper in it.
    sleeper: std::sync::OnceLock<Sleeper>,
    /// Every [`signal`](Self::signal) and [`wake`](Self::wake) call: a test
    /// that denies a wake counts it where it is made, not by waiting for the
    /// waiter not to stir.
    #[cfg(test)]
    wakes: std::sync::atomic::AtomicU64,
    /// Test-only: the poll since the last announcement said no.
    #[cfg(test)]
    polled: std::sync::atomic::AtomicBool,
}

/// Nobody is parked: either the waiter is running, or it has not claimed the
/// event yet. The two are told apart by [`Event::sleeper`], which is the only
/// thing a wake needs from either.
const EVENT_AWAKE: u32 = 0;
/// The waiter has announced that its next step is to park.
const EVENT_SLEEPING: u32 = 1;
/// A signaller has taken the announcement and is on its way to the waiter's
/// `unpark` — see [`Event::signal`]. Only a signaller writes this, and only
/// the waiter clears it, so a signaller stopped in that window cannot clobber
/// a later announcement with a stale store.
const EVENT_CLAIMED: u32 = 2;

/// What one [`Event::signal`] did — see that method.
///
/// `Claimed` and `Pending` both leave the waiter bound to wake; they differ in
/// whether *this* caller is the one that took it out of its sleep, which is
/// the only question a caller waking one waiter out of several can act on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Signalled {
    /// This call moved a parked waiter out of its sleep.
    Claimed,
    /// Another signaller holds the claim and is on its way to the waiter's
    /// `unpark`; this call unparked it too, and took nothing of its own.
    Pending,
    /// The waiter was not parked. It polls its condition before it parks
    /// again, so the work this signal is for is already its to find.
    Running,
}

/// An [`Event`]'s waiter as [`Event::peek`] finds it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Waiter {
    /// Not parked.
    Running,
    /// Parked, and no signaller has claimed it.
    Asleep,
    /// Claimed by a signaller, and not yet run since.
    Woken,
}

impl Event {
    pub const fn new() -> Self {
        Event {
            state: std::sync::atomic::AtomicU32::new(EVENT_AWAKE),
            sleeper: std::sync::OnceLock::new(),
            #[cfg(test)]
            wakes: std::sync::atomic::AtomicU64::new(0),
            #[cfg(test)]
            polled: std::sync::atomic::AtomicBool::new(false),
        }
    }

    /// Claim the waiting side of this event.
    ///
    /// The returned token is the only thing that can wait, which is how
    /// "the sleeper is published before the first park" holds by
    /// construction instead of by a call-order rule the next caller has to
    /// know about.
    ///
    /// One event has one waiter: a second token for the same event would park
    /// a second thread behind one latch, and a signal meant for either would
    /// release only one. A facility that needs N waiters owns N events — that
    /// is what the callback band's `Parking` is.
    pub fn waiter(&self) -> EventWaiter<'_> {
        EventWaiter {
            event: self,
            sleeper: self.sleeper.get_or_init(Sleeper::new),
        }
    }

    /// Put this event in the state a parked waiter leaves behind, with no
    /// thread actually parked on it — the only way a test can hold the window
    /// between a signaller's claim and the waiter's next poll still, since a
    /// real waiter leaves it the moment it is unparked.
    #[cfg(test)]
    pub(crate) fn announce_for_test(&self) {
        self.state
            .store(EVENT_SLEEPING, std::sync::atomic::Ordering::SeqCst);
    }

    #[cfg(test)]
    pub(crate) fn wakes_for_test(&self) -> u64 {
        self.wakes.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// The waiter has announced a park and nothing has woken it since: it
    /// sleeps, or is about to on its next poll's answer.
    #[cfg(test)]
    pub(crate) fn announced_for_test(&self) -> bool {
        self.state.load(std::sync::atomic::Ordering::SeqCst) == EVENT_SLEEPING
    }

    /// [`Self::announced_for_test`] with that poll behind the waiter: what is
    /// published from here on, it finds only once it is signalled.
    #[cfg(test)]
    pub(crate) fn parked_for_test(&self) -> bool {
        self.announced_for_test() && self.polled.load(std::sync::atomic::Ordering::SeqCst)
    }

    /// What a [`signal`](Self::signal) would find right now, claiming
    /// nothing. SeqCst for the reason [`signal_if_parked`](Self::signal_if_parked)
    /// gives.
    pub(crate) fn peek(&self) -> Waiter {
        match self.state.load(std::sync::atomic::Ordering::SeqCst) {
            EVENT_SLEEPING => Waiter::Asleep,
            EVENT_CLAIMED => Waiter::Woken,
            _ => Waiter::Running,
        }
    }

    /// Release the waiter if it is parked, and cost one atomic if it is not.
    /// The answer says *who* took the announcement, which is what lets a pool
    /// of events (the callback band's `Parking`) stop at the waiter it took
    /// off the pool and keep looking past one another signaller already holds:
    /// [`Signalled::Claimed`] is a waiter this call moved out of its sleep,
    /// [`Signalled::Pending`] one that is already somebody else's to release,
    /// and [`Signalled::Running`] one that was not asleep at all.
    ///
    /// The work being signalled must already be published — see *It is a
    /// condition wait, not a token* above.
    ///
    /// Taking the announcement and reaching the waiter's `unpark` are two
    /// steps, so a signaller can be stopped between them — and on an IOC it is
    /// a low-priority requester that gets stopped, by the very load that filled
    /// the queue. A second signaller must therefore not read "already taken" as
    /// "nobody to wake" and decline: it unparks the waiter itself, which is why
    /// the claim is its own state rather than an immediate return to the awake
    /// one. That leaves the waiter dependent on no particular thread resuming.
    /// A redundant `unpark` costs the waiter one extra poll of its condition
    /// and nothing else.
    /// [`signal`](Self::signal) for a caller scanning a pool of events for one
    /// to claim: it reads the state first and compare-exchanges only a slot
    /// that is actually parked, so passing over a running waiter leaves that
    /// waiter's line shared instead of taking it exclusive. The answers are
    /// the same, and so is the race the scan is built on — a slot that parks
    /// between the load and the next slot's read is a slot the push's own
    /// SeqCst pairing has already handed its entry to.
    ///
    /// The read is SeqCst, and that is load-bearing rather than cautious: the
    /// announcement it is testing is a SeqCst store, and an announcement is
    /// only worth testing against the publication that preceded this call.
    /// With an `Acquire` load the two sit in no common order, so the scan may
    /// read `AWAKE` from a waiter that has already announced itself and whose
    /// own poll ran before the work was published — and then nobody wakes it.
    /// The compare-exchange this replaces could not read that stale value, so
    /// the ordering is what the cheaper read has to pay back.
    ///
    /// The single-waiter callers keep [`signal`](Self::signal): there the
    /// waiter is usually parked, and the extra load would buy nothing.
    pub fn signal_if_parked(&self) -> Signalled {
        use std::sync::atomic::Ordering;
        if self.state.load(Ordering::SeqCst) == EVENT_AWAKE {
            return Signalled::Running;
        }
        self.signal()
    }

    pub fn signal(&self) -> Signalled {
        use std::sync::atomic::Ordering;
        #[cfg(test)]
        self.wakes.fetch_add(1, Ordering::SeqCst);
        let answer = match self.state.compare_exchange(
            EVENT_SLEEPING,
            EVENT_CLAIMED,
            Ordering::AcqRel,
            Ordering::Acquire,
        ) {
            // Ours to release.
            Ok(_) => Signalled::Claimed,
            // Claimed, by a signaller that may not have reached its `unpark`.
            Err(EVENT_CLAIMED) => Signalled::Pending,
            // Running: it polls its condition before it parks again, and the
            // work this signal is for is already published.
            Err(_) => return Signalled::Running,
        };
        if let Some(s) = self.sleeper.get() {
            s.wake();
        }
        answer
    }

    /// Release the waiter whether or not it has announced itself — the
    /// shutdown path, where the condition the waiter re-tests is its own exit
    /// and a signal dropped inside the announce window would hang a join.
    pub fn wake(&self) {
        use std::sync::atomic::Ordering;
        #[cfg(test)]
        self.wakes.fetch_add(1, Ordering::SeqCst);
        self.state.store(EVENT_AWAKE, Ordering::SeqCst);
        if let Some(s) = self.sleeper.get() {
            s.wake();
        }
    }
}

impl Default for Event {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for Event {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Event")
            .field(
                "sleeping",
                &(self.state.load(std::sync::atomic::Ordering::Relaxed) != EVENT_AWAKE),
            )
            .field("claimed", &self.sleeper.get().is_some())
            .finish()
    }
}

/// The waiting side of one [`Event`] — see [`Event::waiter`].
pub struct EventWaiter<'a> {
    event: &'a Event,
    sleeper: &'a Sleeper,
}

impl EventWaiter<'_> {
    /// Park until `ready` holds.
    ///
    /// The announcement is re-made before every poll, so a signaller that
    /// misses it is a signaller whose work the poll that follows sees.
    pub fn wait_until(&self, ready: impl FnMut() -> bool) {
        self.wait_until_claimed(ready);
    }

    /// [`wait_until`](Self::wait_until), answering whether a signal claimed
    /// this waiter after its last announcement. That claim woke nobody: the
    /// poll was already letting the waiter go.
    pub(crate) fn wait_until_claimed(&self, mut ready: impl FnMut() -> bool) -> bool {
        use std::sync::atomic::Ordering;
        loop {
            #[cfg(test)]
            self.event.polled.store(false, Ordering::SeqCst);
            self.event.state.store(EVENT_SLEEPING, Ordering::SeqCst);
            if ready() {
                break;
            }
            #[cfg(test)]
            self.event.polled.store(true, Ordering::SeqCst);
            self.sleeper.sleep();
        }
        self.event.state.swap(EVENT_AWAKE, Ordering::SeqCst) == EVENT_CLAIMED
    }

    /// [`wait_until`](Self::wait_until) with a deadline. `true` when `ready`
    /// held, `false` when the deadline arrived first — C
    /// `epicsEventWaitWithTimeout`'s two answers (`osdEvent.c:119-144`).
    pub fn wait_until_deadline(
        &self,
        deadline: std::time::Instant,
        mut ready: impl FnMut() -> bool,
    ) -> bool {
        use std::sync::atomic::Ordering;
        let answered = loop {
            #[cfg(test)]
            self.event.polled.store(false, Ordering::SeqCst);
            self.event.state.store(EVENT_SLEEPING, Ordering::SeqCst);
            if ready() {
                break true;
            }
            #[cfg(test)]
            self.event.polled.store(true, Ordering::SeqCst);
            // A sleep may end early for any reason, which is why the
            // deadline is re-tested against the clock rather than counted down.
            if std::time::Instant::now() >= deadline {
                break false;
            }
            self.sleeper.sleep_until(deadline);
        };
        self.event.state.store(EVENT_AWAKE, Ordering::SeqCst);
        answered
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// **Invariant:** a `pthread_*` call inside `pi_mutex` that fails must
    /// leave through `cant_proceed`, never through a panic.
    ///
    /// The four sites here used to be four independent `assert_eq!`s, and the
    /// reason that is not merely untidy is that a panic's outcome is decided
    /// somewhere else: by the panic strategy, by whether the frame is already
    /// unwinding, and by whether a caller happens to sit inside a
    /// `catch_unwind`. `EPICS_ABORT_ON_ASSERT` cannot reach any of those.
    ///
    /// Read as source rather than exercised because the alternative is a test
    /// that makes `pthread_mutex_init` return ENOMEM and then survives what
    /// follows. The module is `#[cfg]`-gated to the PI targets, so the guard
    /// runs against the text on every host.
    #[test]
    fn a_failed_pthread_call_in_pi_mutex_cannot_panic() {
        let src = source_guard::production(include_str!("sync.rs"), source_guard::Comments::Strip);
        let body = pi_mutex_body(src);
        for forbidden in ["assert", "panic!", ".unwrap(", ".expect("] {
            let hits: Vec<&str> = body
                .lines()
                .filter(|l| l.contains(forbidden))
                .map(|l| l.trim())
                .collect();
            assert!(
                hits.is_empty(),
                "`pi_mutex` must reach `cant_proceed`, not `{forbidden}`: {hits:?}"
            );
        }
        assert!(
            body.matches("cant_proceed(").count() >= 4,
            "the four fallible `pthread_*` calls must each name the owner"
        );
    }

    /// The `mod pi_mutex { .. }` body of this file, brace-matched.
    fn pi_mutex_body(src: &str) -> &str {
        let start = src.find("\nmod pi_mutex {").expect("pi_mutex module");
        let open = src[start..].find('{').expect("module brace") + start;
        let mut depth = 0usize;
        for (i, c) in src[open..].char_indices() {
            match c {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        return &src[open..open + i];
                    }
                }
                _ => {}
            }
        }
        panic!("unbalanced braces in pi_mutex");
    }

    /// The wait for a held [`HandOverMutex`] stops the task that waits, not
    /// those queued behind it on the same worker.
    #[cfg(tokio_backend)]
    #[test]
    fn the_tasks_behind_a_wait_for_a_hand_over_mutex_go_on() {
        fn check<M: HandOverLock + Send + Sync + 'static>(which: &str, mutex: M) {
            let one = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(1)
                .build()
                .unwrap();
            let mutex = Arc::new(HandOverMutex::new(mutex));
            let held = mutex.lock();
            let (behind, ran) = std::sync::mpsc::channel();
            let waiting = one.spawn({
                let mutex = mutex.clone();
                async move {
                    tokio::spawn(async move { behind.send(()).unwrap() });
                    drop(mutex.lock());
                }
            });
            assert_eq!(
                ran.recv_timeout(fact_budget::FACT_BUDGET),
                Ok(()),
                "the task behind the wait for a held {which} mutex"
            );
            assert!(!waiting.is_finished(), "{which}: excluded");
            drop(held);
            one.block_on(waiting).unwrap();
        }
        check("unlisted", UnlistedPriorityInheritanceMutex::new(()));
        check("listed", PriorityInheritanceMutex::new((), CMutex::LockSet));
        check("parking_lot", parking_lot::Mutex::new(()));
        check("reentrant", parking_lot::ReentrantMutex::new(()));
    }

    #[cfg(tokio_backend)]
    #[test]
    fn try_lock_for_gives_up_on_a_held_mutex_only() {
        let m = PriorityInheritanceMutex::new(5, CMutex::LockSet);
        let brief = std::time::Duration::from_millis(1);
        let held = m.try_lock_for(brief).expect("free");
        std::thread::scope(|s| {
            s.spawn(|| assert!(m.try_lock_for(brief).is_none()));
        });
        drop(held);
        assert_eq!(*m.try_lock_for(brief).expect("free again"), 5);
    }

    /// The creation site C records as `__FILE__`/`__LINE__`, and the two
    /// moments the entry exists between: C `ellAdd` in `epicsMutexOsiCreate`
    /// and `ellDelete` in `epicsMutexDestroy`.
    #[test]
    fn an_entry_lasts_exactly_as_long_as_its_mutex() {
        let expected_line = line!() + 1;
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(5, CMutex::LockSet);
        let addr = find_entry(&m).expect("registered at construction").addr();

        let entry = find_entry(&m).unwrap();
        assert_eq!(entry.file(), file!(), "C's `pFileName` is the caller's");
        assert_eq!(entry.line(), expected_line, "C's `lineno` is the caller's");

        drop(m);
        assert!(
            !mutex_report(false).shown.iter().any(|e| e.addr() == addr),
            "the entry must come off the list before the mutex is freed"
        );
    }

    /// Locate `m`'s own row, which is the only way to test a process-global
    /// list that other code also registers into.
    fn find_entry<T>(m: &PriorityInheritanceMutex<T>) -> Option<MutexInfo> {
        let want = m.registered_addr();
        mutex_report(false)
            .shown
            .into_iter()
            .find(|e| e.addr() == want)
    }

    /// The row is found by the mutex's own registered address, so a mutex
    /// another thread creates and holds cannot be mistaken for this one. The
    /// helper this replaced identified a row by elimination against the
    /// process-global list and failed exactly here.
    #[test]
    fn an_entry_is_identified_while_other_threads_register_and_hold() {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering};

        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(0, CMutex::LockSet);
        let addr = m.registered_addr();
        let stop = Arc::new(AtomicBool::new(false));
        let noise = {
            let stop = Arc::clone(&stop);
            std::thread::spawn(move || {
                while !stop.load(Ordering::SeqCst) {
                    let other: PriorityInheritanceMutex<i32> =
                        PriorityInheritanceMutex::new(0, CMutex::LockSet);
                    let _held = other.lock();
                }
            })
        };

        for _ in 0..200 {
            let held = m.lock();
            assert_eq!(find_entry(&m).unwrap().addr(), addr);
            assert!(
                mutex_report(true).shown.iter().any(|e| e.addr() == addr),
                "this mutex is held, so onlyLocked must list it"
            );
            drop(held);
        }

        stop.store(true, Ordering::SeqCst);
        noise.join().unwrap();
    }

    /// C's `onlyLocked` boundary, both sides of it: the filter try-locks every
    /// entry and keeps the ones it could not take.
    #[test]
    fn only_locked_keeps_exactly_the_held_mutexes() {
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(0, CMutex::LockSet);
        let addr = m.registered_addr();
        // A second, never-held mutex, so "the filter excludes something" is a
        // property of this test and not of whatever else the process created.
        let other: PriorityInheritanceMutex<i32> =
            PriorityInheritanceMutex::new(0, CMutex::LockSet);
        let other_addr = other.registered_addr();

        let free = mutex_report(true);
        assert!(
            !free.shown.iter().any(|e| e.addr() == addr),
            "an unheld mutex must not be listed under onlyLocked"
        );

        let guard = m.lock();
        let held = mutex_report(true);
        assert!(
            held.shown.iter().any(|e| e.addr() == addr),
            "a held mutex must be listed under onlyLocked"
        );
        // One report, so no mutex created or dropped elsewhere in the process
        // can make the two halves disagree: unfiltered, `total` must equal the
        // rows themselves, which is what makes it C's `ellCount(&mutexList)`
        // and not the filtered count.
        let all = mutex_report(false);
        assert_eq!(all.total, all.shown.len());
        assert!(
            !held.shown.iter().any(|e| e.addr() == other_addr),
            "the filter must exclude the mutex nobody holds"
        );
        assert!(
            held.shown.len() < held.total,
            "filtering must not change the count: {} of {}",
            held.shown.len(),
            held.total
        );
        drop(guard);

        assert!(!mutex_report(true).shown.iter().any(|e| e.addr() == addr));
    }

    /// The address in the list is the shared backend's, so it survives moving
    /// the mutex — the property that makes the `onlyLocked` probe sound. A
    /// registry of addresses of the values themselves would dangle here.
    #[test]
    fn the_registered_address_survives_moving_the_mutex() {
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(1, CMutex::LockSet);
        let addr = m.registered_addr();
        let moved = Box::new(m);
        assert_eq!(moved.registered_addr(), addr);
        assert!(mutex_report(false).shown.iter().any(|e| e.addr() == addr));
        drop(moved);
        assert!(!mutex_report(false).shown.iter().any(|e| e.addr() == addr));
    }

    fn rows_at(addr: usize) -> usize {
        mutex_report(false)
            .shown
            .iter()
            .filter(|e| e.addr() == addr)
            .count()
    }

    /// A pinned mutex is listed from `register` until its drop, and a walk
    /// after the drop finds no entry pointing at the freed memory.
    #[test]
    fn a_pinned_entry_lasts_from_register_until_drop() {
        let expected_line = line!() + 1;
        let m = Box::pin(PinnedPriorityInheritanceMutex::new(5));
        let addr = m.registered_addr();
        assert_eq!(rows_at(addr), 0, "listed before it was pinned");

        m.as_ref().register(CMutex::LockSet);
        let entry = mutex_report(false)
            .shown
            .into_iter()
            .find(|e| e.addr() == addr)
            .expect("listed once registered");
        assert_eq!((entry.file(), entry.line()), (file!(), expected_line));
        let held = m.lock();
        assert!(mutex_report(true).shown.iter().any(|e| e.addr() == addr));
        drop(held);

        drop(m);
        assert_eq!(rows_at(addr), 0, "a dropped mutex left a stale entry");
        mutex_report(true);
    }

    /// A second entry would be the one `Drop` does not remove.
    #[test]
    fn registering_a_pinned_mutex_twice_lists_it_once() {
        let m = Box::pin(PinnedPriorityInheritanceMutex::new(0));
        let addr = m.registered_addr();
        m.as_ref().register(CMutex::LockSet);
        m.as_ref().register(CMutex::LockSet);
        assert_eq!(rows_at(addr), 1);
        drop(m);
        assert_eq!(rows_at(addr), 0);
    }

    /// C `epicsMutexShow` prints one line; `epicsMutexOsdShow` adds the second
    /// only above level 0.
    #[test]
    fn show_lines_adds_the_osd_line_only_above_level_zero() {
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(0, CMutex::LockSet);
        let entry = find_entry(&m).unwrap();

        let plain = entry.show_lines(0);
        assert_eq!(plain.len(), 1);
        assert_eq!(
            plain[0],
            format!(
                "epicsMutexId {:#x} source {} line {}",
                entry.addr(),
                entry.file(),
                entry.line()
            )
        );

        let detailed = entry.show_lines(1);
        assert_eq!(detailed.len(), 2);
        assert_eq!(detailed[0], plain[0]);
        assert!(
            detailed[1].starts_with(&format!("    {MUTEX_OSD_LABEL} uaddr=0x")),
            "{}",
            detailed[1]
        );
    }

    /// The PI line and the PI fact are one fact, as C's are: both come from
    /// what the process actually obtained.
    #[test]
    fn the_osd_show_all_line_is_the_pi_report() {
        assert_eq!(
            osd_show_all_line(),
            if is_pi_mutex_active() {
                "PI is enabled"
            } else {
                "PI is not enabled"
            }
        );
    }

    /// PI mutex API surface — works on both feature gates. Build path:
    /// confirms the type is constructible and the lock guard derefs.
    #[test]
    fn pi_mutex_lock_unlock() {
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(42, CMutex::LockSet);
        {
            let g = m.lock();
            assert_eq!(*g, 42);
        }
        // re-lock after drop
        let g = m.lock();
        assert_eq!(*g, 42);
    }

    /// The report must follow what each target actually obtained.
    ///
    /// On a Linux host the probe must obtain PI in the default build: a
    /// SCHED_FIFO thread waiting on a record lock held by a SCHED_OTHER one
    /// otherwise waits for as long as other load keeps the holder off the CPU.
    #[test]
    fn is_pi_mutex_active_matches_the_target() {
        #[cfg(target_os = "linux")]
        assert!(
            is_pi_mutex_active(),
            "a default Linux build must get PTHREAD_PRIO_INHERIT, as C does"
        );

        // On RTEMS the answer is the probe's, not the cfg's — C degrades to
        // PTHREAD_PRIO_NONE when the target refuses PI
        // (`posix/osdMutex.c:77-85`) and so do we. What this pins is that the
        // report and the protocol actually obtained are one fact.
        #[cfg(target_os = "rtems")]
        assert_eq!(
            is_pi_mutex_active(),
            pi_mutex::protocol() == rtems_pi::PTHREAD_PRIO_INHERIT,
            "the RTEMS report must be the probe result, not the cfg"
        );

        #[cfg(not(any(target_os = "linux", target_os = "rtems")))]
        assert!(
            !is_pi_mutex_active(),
            "the parking_lot fallback arm has no priority inheritance"
        );
    }

    /// The `pthread_mutex_t` must not travel with the `PiMutex` that owns it.
    ///
    /// RTEMS binds a POSIX mutex to its own address and returns `EINVAL` from
    /// every operation on a relocated one (`PiMutex`'s doc). Measured on
    /// target: with the mutex stored inline the IOC panicked on its first
    /// `lock()` at boot. No host can reproduce *that* — glibc's mutex
    /// survives the move — so
    /// what this pins is the property that makes it impossible: the address
    /// handed to `pthread_mutex_init` is stable across a move of the owner.
    /// Storing the mutex inline again fails here rather than on the next boot.
    #[cfg(any(target_os = "linux", target_os = "rtems"))]
    #[test]
    fn the_pthread_object_does_not_move_with_the_mutex() {
        let m: PriorityInheritanceMutex<i32> = PriorityInheritanceMutex::new(7, CMutex::LockSet);
        let before = m.raw_addr();
        let moved = Box::new(m);
        assert_eq!(
            moved.raw_addr(),
            before,
            "the pthread_mutex_t moved with its owner; RTEMS answers EINVAL to \
             every lock on a relocated mutex"
        );
        assert_eq!(*moved.lock(), 7);
    }

    /// Whichever arm is compiled must be a mutex: the pthread PI arm on a
    /// Linux host, the `parking_lot` fallback on macOS and Windows.
    #[test]
    fn pi_mutex_serialises_concurrent_writers() {
        const THREADS: u64 = 8;
        const PER_THREAD: u64 = 10_000;

        let m: Arc<PriorityInheritanceMutex<u64>> =
            Arc::new(PriorityInheritanceMutex::new(0, CMutex::LockSet));
        let workers: Vec<_> = (0..THREADS)
            .map(|_| {
                let m = Arc::clone(&m);
                std::thread::spawn(move || {
                    for _ in 0..PER_THREAD {
                        *m.lock() += 1;
                    }
                })
            })
            .collect();
        for w in workers {
            w.join().expect("worker panicked");
        }
        assert_eq!(*m.lock(), THREADS * PER_THREAD);
    }

    /// The first boundary of [`EventWaiter::wait_until`]: a condition that
    /// already holds must not reach `park` at all, because the signal that
    /// would have released it may already have been spent.
    #[test]
    fn an_event_does_not_park_on_a_condition_that_already_holds() {
        let event = Event::new();
        let waiter = event.waiter();
        let mut polls = 0usize;
        waiter.wait_until(|| {
            polls += 1;
            true
        });
        assert_eq!(polls, 1, "a condition already true was polled twice");
    }

    /// The other boundary: a waiter that *has* announced itself is released by
    /// a signal, and a signal with nobody announced is the one-atomic no-op
    /// the band's per-push wake-up depends on for its cost.
    #[test]
    fn a_signal_releases_an_announced_waiter_and_costs_nothing_otherwise() {
        let event = std::sync::Arc::new(Event::new());
        assert_eq!(
            event.signal(),
            Signalled::Running,
            "an event with no waiter at all reported a wake"
        );

        let go = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let parked = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (e, g, p) = (
            std::sync::Arc::clone(&event),
            std::sync::Arc::clone(&go),
            std::sync::Arc::clone(&parked),
        );
        let worker = std::thread::spawn(move || {
            let waiter = e.waiter();
            waiter.wait_until(|| {
                p.store(true, std::sync::atomic::Ordering::SeqCst);
                g.load(std::sync::atomic::Ordering::SeqCst)
            });
        });
        while !parked.load(std::sync::atomic::Ordering::SeqCst) {
            std::thread::yield_now();
        }
        go.store(true, std::sync::atomic::Ordering::SeqCst);
        // The waiter may be anywhere between its announcement and `park`, so
        // the wake has to be retried — which is the contract: a signal is not
        // a latch, it releases a waiter that is there to be released.
        while event.signal() != Signalled::Claimed {
            if worker.is_finished() {
                break;
            }
            std::thread::yield_now();
        }
        worker.join().expect("waiter panicked");
    }

    /// [`EventWaiter::wait_until_deadline`]'s two answers, at the boundary
    /// between them: a condition that holds answers `true` without waiting,
    /// and a condition that never holds answers `false` no earlier than the
    /// deadline.
    #[test]
    fn a_deadline_wait_answers_which_of_the_two_happened() {
        let event = Event::new();
        let waiter = event.waiter();
        let far = crate::runtime::time::deadline_from_now(std::time::Duration::from_secs(30));
        assert!(
            waiter.wait_until_deadline(far, || true),
            "a condition that holds was reported as a timeout"
        );

        let wait = std::time::Duration::from_millis(30);
        let started = std::time::Instant::now();
        assert!(
            !waiter
                .wait_until_deadline(crate::runtime::time::deadline_after(started, wait), || {
                    false
                }),
            "a condition that never holds was reported as met"
        );
        assert!(
            started.elapsed() >= wait,
            "the deadline wait returned early: {:?}",
            started.elapsed()
        );
    }

    /// The three states a signal can find, and what each owes: nobody
    /// announced is a no-op, an announcement is taken and released, and an
    /// announcement some other signaller has already taken is released again —
    /// that signaller may be stopped before the `unpark` it owes, and a waiter
    /// must not be left waiting for one particular thread to run again.
    #[test]
    fn a_signal_releases_a_waiter_whose_claim_is_still_in_flight() {
        use std::sync::atomic::Ordering;

        let event = Event::new();
        let waiter = event.waiter();
        assert_eq!(
            event.signal(),
            Signalled::Running,
            "nobody has announced itself"
        );

        event.state.store(EVENT_SLEEPING, Ordering::SeqCst);
        assert_eq!(
            event.signal(),
            Signalled::Claimed,
            "an announced waiter has to be released"
        );
        assert_eq!(
            event.state.load(Ordering::SeqCst),
            EVENT_CLAIMED,
            "the claim has to outlive the signaller that took it"
        );
        assert_eq!(
            event.signal(),
            Signalled::Pending,
            "a claim nobody may have acted on yet is released, by a signaller \
             that takes no credit for a sleep it did not end"
        );

        // Both signals woke the waiter's sleeper, so the sleep below returns
        // on a token instead of blocking: one extra poll of the condition is
        // the whole cost of the redundant wake.
        let mut polls = 0usize;
        waiter.wait_until(|| {
            polls += 1;
            polls > 1
        });
        assert_eq!(polls, 2, "the park blocked instead of taking its token");
        // Leave no token behind for whatever runs next on this thread.
        std::thread::park_timeout(std::time::Duration::ZERO);
    }

    /// [`Event::signal_if_parked`] must answer exactly what
    /// [`Event::signal`] answers on each of the three states, since a scan
    /// that reads one of them differently either claims a worker twice or
    /// walks past the only one it could have woken.
    #[test]
    fn reading_before_the_claim_answers_the_same_on_all_three_states() {
        let awake = Event::new();
        assert_eq!(awake.signal_if_parked(), Signalled::Running);
        assert_eq!(awake.signal(), Signalled::Running);

        let sleeping = Event::new();
        sleeping.announce_for_test();
        assert_eq!(sleeping.signal_if_parked(), Signalled::Claimed);

        // Claimed by that call; a second signaller gets `Pending` either way.
        assert_eq!(sleeping.signal_if_parked(), Signalled::Pending);
        assert_eq!(sleeping.signal(), Signalled::Pending);
    }

    /// Shutdown: [`Event::wake`] has to release a waiter whichever side of its
    /// announcement it is on, so a facility's join cannot hang on a wake that
    /// landed in the window [`Event::signal`] deliberately ignores.
    #[test]
    fn a_forced_wake_releases_a_waiter_that_has_not_announced_itself() {
        let event = Event::new();
        let waiter = event.waiter();
        // Nobody is announced — `signal` is a no-op here by design, `wake`
        // still leaves a token, so the park below returns.
        assert_eq!(event.signal(), Signalled::Running);
        event.wake();
        let mut polls = 0usize;
        waiter.wait_until(|| {
            polls += 1;
            polls > 1
        });
        assert_eq!(polls, 2, "the forced wake did not release the park");
    }

    /// A claim made under the poll that ends the wait woke nobody; one that
    /// ended a sleep did, and [`Event::wake`] claims nothing.
    #[test]
    fn a_wait_answers_for_a_claim_after_its_last_announcement_only() {
        let event = Event::new();
        let waiter = event.waiter();
        assert!(!waiter.wait_until_claimed(|| true));
        assert!(waiter.wait_until_claimed(|| event.signal() == Signalled::Claimed));
        let mut polls = 0usize;
        assert!(!waiter.wait_until_claimed(|| {
            polls += 1;
            polls > 1 || event.signal() != Signalled::Claimed
        }));
        assert!(!waiter.wait_until_claimed(|| {
            event.wake();
            true
        }));
        // Leave no token behind for whatever runs next on this thread.
        std::thread::park_timeout(std::time::Duration::ZERO);
    }

    /// A waiter is parked from its poll's no to the next signal, and not
    /// inside a poll: at every announcement, in both waits.
    #[test]
    fn a_waiter_in_its_poll_is_not_parked_yet() {
        let far = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        for bounded in [false, true] {
            let event = std::sync::Arc::new(Event::new());
            let waited = event.clone();
            let (seen, in_polls) = std::sync::mpsc::channel();
            let waiting = std::thread::spawn(move || {
                let waiter = waited.waiter();
                let mut polls = 0usize;
                let poll = || {
                    seen.send(waited.parked_for_test()).unwrap();
                    polls += 1;
                    polls == 3
                };
                if bounded {
                    waiter.wait_until_deadline(far, poll);
                } else {
                    waiter.wait_until(poll);
                }
            });
            for _ in 0..2 {
                while !event.parked_for_test() {
                    assert!(std::time::Instant::now() < far, "the waiter never parked");
                    std::thread::yield_now();
                }
                assert_eq!(event.signal(), Signalled::Claimed);
            }
            waiting.join().unwrap();
            assert_eq!(in_polls.iter().collect::<Vec<_>>(), [false; 3]);
        }
    }

    /// A starter that panics before its prologue ends drops the signal while
    /// unwinding, so the spawner is released rather than waiting forever.
    #[test]
    fn a_starter_that_panics_holding_the_signal_releases_the_wait() {
        let (started, wait) = start_latch();
        let child = std::thread::spawn(move || {
            let _started = started;
            panic!("prologue failed");
        });
        let (done, released) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            wait.wait();
            let _ = done.send(());
        });
        assert!(
            released
                .recv_timeout(std::time::Duration::from_secs(5))
                .is_ok(),
            "a panicking starter left its spawner waiting"
        );
        assert!(child.join().is_err());
    }

    /// The red side of the test below: a channel's wait sleeps in
    /// `thread::park` and takes a pending unpark with it. A channel that ends
    /// before the wait sleeps leaves the token, and is waited on again.
    #[test]
    fn a_channel_wait_consumes_the_waiters_unpark_token() {
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        loop {
            let (tx, rx) = std::sync::mpsc::sync_channel::<()>(1);
            std::thread::current().unpark();
            let child = std::thread::spawn(move || {
                std::thread::sleep(std::time::Duration::from_millis(50));
                drop(tx);
            });
            let _ = rx.recv();
            child.join().unwrap();
            let t0 = std::time::Instant::now();
            std::thread::park_timeout(std::time::Duration::from_millis(300));
            // not-a-wait: how long the park lasted is what is under test
            if t0.elapsed() >= std::time::Duration::from_millis(250) {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the channel wait left the unpark token"
            );
        }
    }

    /// A spawner waiting on its child's start keeps the unpark meant for the
    /// future it is polling: with a channel's park-based wait, `scan-owner`
    /// lost its stop wake and `ScanOwner::drop` joined it forever.
    #[test]
    fn a_start_wait_leaves_the_waiters_unpark_token() {
        let (started, wait) = start_latch();
        std::thread::current().unpark();
        let child = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(50));
            drop(started);
        });
        wait.wait();
        child.join().unwrap();
        let t0 = std::time::Instant::now();
        std::thread::park_timeout(std::time::Duration::from_secs(5));
        assert!(
            t0.elapsed() < std::time::Duration::from_secs(1),
            "the start wait consumed the thread's unpark"
        );
    }

    #[test]
    fn epics_event_keeps_a_signal_made_before_the_wait() {
        let ev = EpicsEvent::new();
        ev.signal();
        assert!(
            ev.wait_timeout(0.0),
            "epicsEventSignal with no waiter is kept"
        );
    }

    #[test]
    fn epics_event_two_signals_before_a_wait_are_one() {
        let ev = EpicsEvent::new();
        ev.signal();
        ev.signal();
        ev.wait();
        assert!(
            !ev.try_wait(),
            "the event is binary: the second signal is not banked"
        );
    }

    #[test]
    fn epics_event_zero_negative_or_nan_timeout_polls() {
        let ev = EpicsEvent::new();
        for secs in [0.0, -1.0, f64::NAN] {
            let t0 = std::time::Instant::now();
            assert!(!ev.wait_timeout(secs));
            assert!(
                t0.elapsed() < std::time::Duration::from_secs(1),
                "{secs} did not poll"
            );
            ev.signal();
            assert!(ev.wait_timeout(secs), "{secs} missed a kept signal");
        }
        assert!(!ev.try_wait());
        ev.signal();
        assert!(ev.try_wait());
        assert!(!ev.try_wait(), "try_wait consumes the signal");
    }

    #[test]
    fn epics_event_unsignalled_wait_times_out_after_its_timeout() {
        let ev = EpicsEvent::new();
        let t0 = std::time::Instant::now();
        assert!(!ev.wait_timeout(0.05));
        assert!(t0.elapsed() >= std::time::Duration::from_millis(50));
    }

    #[test]
    fn epics_event_timeout_past_ten_years_waits_for_the_signal() {
        let ev = std::sync::Arc::new(EpicsEvent::new());
        let signaller = {
            let ev = ev.clone();
            std::thread::spawn(move || {
                std::thread::sleep(std::time::Duration::from_millis(20));
                ev.signal();
            })
        };
        assert!(ev.wait_timeout(f64::INFINITY));
        signaller.join().unwrap();
    }

    #[test]
    fn event_wait_timeout_clamps_as_convert_double_to_wake_time() {
        use std::time::Duration;
        let ten_years = Duration::from_secs(60 * 60 * 24 * 36525 / 10);
        for (secs, want) in [
            (0.5, Duration::from_millis(500)),
            (0.0, Duration::ZERO),
            (-1.0, Duration::ZERO),
            (f64::NEG_INFINITY, Duration::ZERO),
            (f64::NAN, Duration::ZERO),
            (f64::INFINITY, ten_years),
            (1e300, ten_years),
        ] {
            assert_eq!(super::event_wait_timeout(secs), want, "{secs}");
        }
    }

    #[test]
    fn epics_event_signal_from_another_thread_ends_a_wait() {
        let ev = std::sync::Arc::new(EpicsEvent::new());
        let waiter = {
            let ev = ev.clone();
            std::thread::spawn(move || ev.wait())
        };
        std::thread::sleep(std::time::Duration::from_millis(20));
        ev.signal();
        waiter.join().unwrap();
        assert!(!ev.try_wait(), "the waiter consumed the signal");
    }

    /// A thread in `wait_timeout(timeout)` on a new event, returned once it
    /// is seen parked on the condition variable's futex, with the span its
    /// wait began in: its deadline is that span plus `timeout`.
    #[cfg(target_os = "linux")]
    fn parked_waiter(
        timeout: std::time::Duration,
    ) -> (
        std::sync::Arc<EpicsEvent>,
        std::thread::JoinHandle<bool>,
        std::ops::Range<std::time::Instant>,
    ) {
        let ev = std::sync::Arc::new(EpicsEvent::new());
        let (tid_tx, tid_rx) = std::sync::mpsc::channel();
        let spawned = std::time::Instant::now();
        let waiter = {
            let ev = ev.clone();
            std::thread::spawn(move || {
                // SAFETY: `gettid` takes no arguments and cannot fail.
                tid_tx
                    .send(unsafe { libc::syscall(libc::SYS_gettid) })
                    .unwrap();
                ev.wait_timeout(timeout.as_secs_f64())
            })
        };
        let tid = tid_rx.recv().unwrap();
        let cv = std::ptr::addr_of!(ev.cv) as usize;
        let cv = cv..cv + std::mem::size_of::<std::sync::Condvar>();
        let parked = || {
            let line = std::fs::read_to_string(format!("/proc/self/task/{tid}/syscall"))
                .expect("read the waiter's syscall");
            line.split_whitespace()
                .nth(1)
                .and_then(|a| usize::from_str_radix(a.trim_start_matches("0x"), 16).ok())
                .is_some_and(|a| cv.contains(&a))
        };
        let t0 = std::time::Instant::now();
        while !parked() {
            assert!(
                t0.elapsed() < std::time::Duration::from_secs(10),
                "the waiter never parked"
            );
            std::thread::yield_now();
        }
        (ev, waiter, spawned..std::time::Instant::now())
    }

    /// The lock is taken and held past the parked waiter's deadline, so its
    /// wait times out with the event full, whatever the scheduling.
    #[cfg(target_os = "linux")]
    #[test]
    fn epics_event_signal_landing_with_the_timeout_is_left_for_the_next_wait() {
        const TIMEOUT: std::time::Duration = std::time::Duration::from_secs(1);
        let (ev, waiter, began) = parked_waiter(TIMEOUT);
        let mut full = ev.lock();
        assert!(
            !waiter.is_finished(),
            "inconclusive: the waiter timed out before the lock"
        );
        let past_deadline = crate::runtime::time::deadline_after(
            crate::runtime::time::deadline_after(began.end, TIMEOUT),
            std::time::Duration::from_millis(100),
        );
        std::thread::sleep(past_deadline.saturating_duration_since(std::time::Instant::now()));
        *full = true;
        drop(full);
        ev.cv.notify_one();
        assert!(!waiter.join().unwrap(), "C: epicsEventWaitTimeout");
        assert!(ev.try_wait(), "C: the signal is left for the next wait");
    }

    /// Notified before its deadline but given the lock back only after it:
    /// `pthread_cond_timedwait` returns 0 there, not ETIMEDOUT, so C takes
    /// the signal.
    #[cfg(target_os = "linux")]
    #[test]
    fn epics_event_signal_before_the_deadline_is_taken_however_late_the_lock() {
        const TIMEOUT: std::time::Duration = std::time::Duration::from_millis(200);
        let (ev, waiter, began) = parked_waiter(TIMEOUT);
        let mut full = ev.lock();
        *full = true;
        ev.cv.notify_one();
        assert!(
            began.start.elapsed() < TIMEOUT,
            "inconclusive: notified after the deadline"
        );
        let past_deadline = crate::runtime::time::deadline_after(
            crate::runtime::time::deadline_after(began.end, TIMEOUT),
            std::time::Duration::from_millis(20),
        );
        std::thread::sleep(past_deadline.saturating_duration_since(std::time::Instant::now()));
        drop(full);
        assert!(waiter.join().unwrap(), "C: epicsEventOK");
        assert!(!ev.try_wait(), "C: the signal was consumed");
    }
}
