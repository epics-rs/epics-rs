//! C `callbackRequestDelayed(&precPvt->dlyCallback, secs)` on a pending
//! timer restarts it (`timer.cpp:65-126`), so re-requesting the delay N times
//! leaves one pending expiry, not N: the heap does not grow with the requests.

use std::alloc::{GlobalAlloc, Layout};
use std::cell::Cell;
use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;

use super::{Timer, with_sscan};

thread_local! {
    /// Live bytes allocated by this thread, net of its frees.
    static LIVE: Cell<isize> = const { Cell::new(0) };
}

struct Counting;

// SAFETY: forwards every call to `alloc_count` unchanged, whose `stall` works
// through this; the counter is a const-initialised thread-local `Cell`, which
// never allocates.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        LIVE.with(|n| n.set(n.get() + layout.size() as isize));
        unsafe { alloc_count::Counting.alloc(layout) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE.with(|n| n.set(n.get() - layout.size() as isize));
        unsafe { alloc_count::Counting.dealloc(ptr, layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        LIVE.with(|n| n.set(n.get() + new_size as isize - layout.size() as isize));
        unsafe { alloc_count::Counting.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOC: Counting = Counting;

const REQUESTS: usize = 1000;

#[epics_base_rs::epics_test]
async fn delay_rerequests_keep_one_pending_expiry() {
    let (name, factory) = crate::sscan_record_factory();
    let (db, _) = IocBuilder::new()
        .register_record_type(name, factory)
        .db_string("record(sscan, \"S\") {}\n", &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    let h = db.async_handle();
    let mut grown = None;
    with_sscan(&h, "S", |s, _| {
        s.request_delay(Timer::Resume, 1e5);
        let before = LIVE.with(Cell::get);
        for _ in 0..REQUESTS {
            s.request_delay(Timer::Resume, 1e5);
        }
        grown = Some(LIVE.with(Cell::get) - before);
        s.cancel_delay();
    });
    let grown = grown.expect("S is an sscan record");
    assert!(
        grown < REQUESTS as isize,
        "{REQUESTS} re-requests grew the heap by {grown} bytes"
    );
}
