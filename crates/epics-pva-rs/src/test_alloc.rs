//! The unit-test binary's one global allocator, which counts per thread so
//! concurrently running tests cannot move each other's count. A binary
//! takes one `#[global_allocator]`, so every allocation-counting test here
//! reads this one, and `alloc_count::stall` works through it. [`large`] counts
//! the whole process, for a test whose blocks are too large to come from
//! another.

use std::alloc::{GlobalAlloc, Layout};
use std::cell::Cell;
use std::sync::atomic::{AtomicIsize, Ordering::Relaxed};

thread_local! {
    static ALLOCS: Cell<u64> = const { Cell::new(0) };
    static LIVE: Cell<isize> = const { Cell::new(0) };
    static PEAK: Cell<isize> = const { Cell::new(0) };
}

static PROCESS_LIVE: AtomicIsize = AtomicIsize::new(0);
static PROCESS_PEAK: AtomicIsize = AtomicIsize::new(0);

fn resize(from: usize, to: usize) {
    let by = to as isize - from as isize;
    let live = LIVE.get() + by;
    LIVE.set(live);
    PEAK.set(PEAK.get().max(live));
    PROCESS_PEAK.fetch_max(PROCESS_LIVE.fetch_add(by, Relaxed) + by, Relaxed);
}

struct Counting;

// SAFETY: forwards every call to `alloc_count` unchanged; the counters are
// const-initialised thread-local `Cell`s, which never allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.with(|n| n.set(n.get() + 1));
        large::take(layout.size());
        resize(0, layout.size());
        unsafe { alloc_count::Counting.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        large::give(layout.size());
        resize(layout.size(), 0);
        unsafe { alloc_count::Counting.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        ALLOCS.with(|n| n.set(n.get() + 1));
        large::give(layout.size());
        large::take(new_size);
        resize(layout.size(), new_size);
        unsafe { alloc_count::Counting.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOC: Counting = Counting;

/// Allocation calls this thread has made so far.
pub(crate) fn this_thread() -> u64 {
    ALLOCS.with(Cell::get)
}

/// The process's blocks of at least [`large::SIZE`].
pub(crate) mod large {
    use std::sync::atomic::{AtomicUsize, Ordering::SeqCst};

    pub(crate) const SIZE: usize = 1 << 20;

    static LIVE: AtomicUsize = AtomicUsize::new(0);
    static MOST: AtomicUsize = AtomicUsize::new(0);
    static TAKEN: AtomicUsize = AtomicUsize::new(0);

    pub(super) fn take(size: usize) {
        if size >= SIZE {
            MOST.fetch_max(LIVE.fetch_add(size, SeqCst) + size, SeqCst);
            TAKEN.fetch_add(1, SeqCst);
        }
    }

    pub(super) fn give(size: usize) {
        if size >= SIZE {
            LIVE.fetch_sub(size, SeqCst);
        }
    }

    /// Wait until none is live.
    pub(crate) fn wait_for_none() {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while LIVE.load(SeqCst) != 0 {
            assert!(
                std::time::Instant::now() < deadline,
                "{} bytes never freed",
                LIVE.load(SeqCst)
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// A point in time to count from.
    pub(crate) struct Since {
        live: usize,
        taken: usize,
    }

    /// Only one at a time counts: a later one restarts [`Since::most`].
    pub(crate) fn since_now() -> Since {
        let live = LIVE.load(SeqCst);
        MOST.store(live, SeqCst);
        Since {
            live,
            taken: TAKEN.load(SeqCst),
        }
    }

    impl Since {
        /// The most bytes held at once above what was held then.
        pub(crate) fn most(&self) -> usize {
            MOST.load(SeqCst) - self.live
        }

        /// The blocks taken since then.
        pub(crate) fn taken(&self) -> usize {
            TAKEN.load(SeqCst) - self.taken
        }
    }
}

/// What `f` returns, and the most bytes this thread held at once during it
/// beyond what it held before.
pub(crate) fn peak_bytes<T>(f: impl FnOnce() -> T) -> (T, usize) {
    let before = LIVE.get();
    PEAK.set(before);
    let out = f();
    (out, (PEAK.get() - before) as usize)
}

/// The most bytes all threads together held at once since [`Self::start`],
/// beyond what they held then: for a test whose work runs on the client's
/// threads. Only `cargo nextest`, one process to a test, keeps other tests
/// out of it.
#[cfg(feature = "client")]
pub(crate) struct ProcessPeak(isize);

#[cfg(feature = "client")]
impl ProcessPeak {
    pub(crate) fn start() -> Self {
        let before = PROCESS_LIVE.load(Relaxed);
        PROCESS_PEAK.store(before, Relaxed);
        Self(before)
    }

    pub(crate) fn bytes(&self) -> usize {
        (PROCESS_PEAK.load(Relaxed) - self.0) as usize
    }
}
