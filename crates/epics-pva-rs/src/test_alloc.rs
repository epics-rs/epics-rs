//! The unit-test binary's one global allocator, which counts per thread so
//! concurrently running tests cannot move each other's count. A binary
//! takes one `#[global_allocator]`, so every allocation-counting test here
//! reads this one. [`large`] counts the whole process, for a test whose
//! blocks are too large to come from another.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    static ALLOCS: Cell<u64> = const { Cell::new(0) };
}

struct Counting;

// SAFETY: forwards every call to `System` unchanged; the counter is a
// const-initialised thread-local `Cell`, which never allocates.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.with(|n| n.set(n.get() + 1));
        large::take(layout.size());
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        large::give(layout.size());
        unsafe { System.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        ALLOCS.with(|n| n.set(n.get() + 1));
        large::give(layout.size());
        large::take(new_size);
        unsafe { System.realloc(ptr, layout, new_size) }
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

    pub(super) fn take(size: usize) {
        if size >= SIZE {
            MOST.fetch_max(LIVE.fetch_add(size, SeqCst) + size, SeqCst);
        }
    }

    pub(super) fn give(size: usize) {
        if size >= SIZE {
            LIVE.fetch_sub(size, SeqCst);
        }
    }

    /// A point in time to count from.
    pub(crate) struct Since(usize);

    /// Only one at a time counts: a later one restarts [`Since::most`].
    pub(crate) fn since_now() -> Since {
        let live = LIVE.load(SeqCst);
        MOST.store(live, SeqCst);
        Since(live)
    }

    impl Since {
        /// The most bytes held at once above what was held then.
        pub(crate) fn most(&self) -> usize {
            MOST.load(SeqCst) - self.0
        }
    }
}
