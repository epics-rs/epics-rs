//! A request nobody waits on — `set_params_and_notify` and a
//! `CallbacksGate` section, a plugin's per-frame post — allocates nothing on
//! the posting thread: no reply channel and no cancel token, since nothing
//! answers it and nothing can cancel it or time it out.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use alloc_count::{Counts, thread};
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::CallbacksGate;
use asyn_rs::request::{ParamSetValue, SectionScope};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;

struct Device {
    base: PortDriverBase,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
}

/// A CANBLOCK port with one Int32 parameter, a count of its posts, and a
/// lock each post then takes, which stalls the actor while the test holds it.
fn port(
    name: &str,
) -> (
    asyn_rs::runtime::PortRuntimeHandle,
    usize,
    Arc<AtomicUsize>,
    Arc<Mutex<()>>,
) {
    let mut base = PortDriverBase::new(
        name,
        1,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
        InterfaceMask::INT32,
        InterfaceMask::NONE,
    );
    base.own_interrupts(InterruptGate::opened());
    let reason = base.create_param("VAL", ParamType::Int32).unwrap();
    let (runtime, _actor) =
        create_port_runtime_unclaimed(Device { base }, RuntimeConfig::default()).unwrap();
    let posts = Arc::new(AtomicUsize::new(0));
    let seen = posts.clone();
    let stall = Arc::new(Mutex::new(()));
    let stalled = stall.clone();
    let sub = runtime
        .port_handle()
        .interrupts()
        .register_sync_callback(
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                addr: Some(0),
                ..Default::default()
            },
            move |_| {
                seen.fetch_add(1, Ordering::SeqCst);
                drop(stalled.lock());
            },
        )
        .unwrap();
    std::mem::forget(sub);
    (runtime, reason, posts, stall)
}

fn set(reason: usize, v: i32) -> Vec<ParamSetValue> {
    vec![ParamSetValue::new(reason, 0, ParamValue::Int32(v))]
}

const N: i32 = 256;

#[test]
fn set_params_and_notify_allocates_nothing_on_the_posting_thread() {
    let (runtime, reason, posts, _) = port("enqNotify");
    let handle = runtime.port_handle();
    let mut allocs = 0;
    for i in 1..=2 * N {
        let updates = set(reason, i);
        let (r, Counts { allocs: a, .. }) =
            thread::counted(|| handle.set_params_and_notify_blocking(0, updates));
        r.unwrap();
        // The read queues behind the post, so the actor has run it.
        assert_eq!(handle.read_int32_blocking(reason, 0).unwrap(), i);
        if i > N {
            allocs += a;
        }
    }
    assert_eq!(posts.load(Ordering::SeqCst), 2 * N as usize);
    assert_eq!(allocs, 0, "{N} posts after {N} warm-up ones");
    runtime.shutdown();
}

/// The actor reaches each section's sets before it ends, so every end is
/// the held one that sends the callbacks on: both requests are counted, and
/// the sets, built in the `updates` the actor handed back, and what the
/// caller keeps for the section.
#[test]
fn a_held_callbacks_gate_section_allocates_nothing_on_the_posting_thread() {
    let (runtime, reason, posts, _) = port("enqGate");
    let handle = runtime.port_handle();
    let mut gate = handle.callbacks_gate_keeping::<i32>();
    let mut allocs = 0;
    for i in 1..=2 * N {
        let g = &mut gate;
        let (after, Counts { allocs: opened, .. }) = thread::counted(move || {
            let mut updates = g.updates();
            updates.push(ParamSetValue::new(reason, 0, ParamValue::Int32(i)));
            g.open(0, None, updates, SectionScope::default()).unwrap()
        });
        let read = {
            let _in = after.scope().enter();
            handle.read_int32_blocking(reason, 0).unwrap()
        };
        assert_eq!(read, i);
        assert_eq!(posts.load(Ordering::SeqCst), i as usize - 1, "held");
        let (r, Counts { allocs: ended, .. }) = thread::counted(|| after.end_keeping(i));
        r.unwrap();
        // Any queued request runs after the held callbacks.
        handle.read_int32_blocking(reason, 0).unwrap();
        assert_eq!(posts.load(Ordering::SeqCst), i as usize, "fired at the end");
        if i > N {
            allocs += opened + ended;
        }
    }
    assert_eq!(allocs, 0, "{N} sections after {N} warm-up ones");
    runtime.shutdown();
}

/// The actor stalled behind a post while its caller queues `DEEP` sections:
/// once one backlog that deep has come back, later ones take every section's
/// `updates` from the ones handed back. The second backlog may still grow the
/// request queue by a block, which it then reuses too.
#[test]
fn a_backlog_of_sections_allocates_nothing_once_one_came_back() {
    const DEEP: usize = 16;
    const ROUNDS: usize = 4;
    let (runtime, reason, posts, stall) = port("enqBacklog");
    let handle = runtime.port_handle();
    let mut gate = handle.callbacks_gate();
    let mut allocs = Vec::new();
    for _ in 0..ROUNDS {
        let stalled = stall.lock().unwrap();
        let before = posts.load(Ordering::SeqCst);
        handle
            .set_params_and_notify_blocking(0, set(reason, 0))
            .unwrap();
        while posts.load(Ordering::SeqCst) == before {
            std::thread::yield_now();
        }
        let g = &mut gate;
        let ((), Counts { allocs: a, .. }) = thread::counted(move || {
            for i in 1..=DEEP as i32 {
                let mut updates = g.updates();
                updates.push(ParamSetValue::new(reason, 0, ParamValue::Int32(i)));
                g.open(0, None, updates, SectionScope::default())
                    .unwrap()
                    .end()
                    .unwrap();
            }
        });
        drop(stalled);
        // The read queues behind every section.
        assert_eq!(handle.read_int32_blocking(reason, 0).unwrap(), DEEP as i32);
        assert_eq!(posts.load(Ordering::SeqCst), before + 1 + DEEP);
        allocs.push(a);
    }
    assert!(
        allocs[0] >= DEEP as u64,
        "every section grew updates: {allocs:?}"
    );
    assert!(
        allocs[2..].iter().all(|&a| a == 0),
        "backlogs of {DEEP} sections: {allocs:?}"
    );
    runtime.shutdown();
}

/// One section of `sets` sets of `v`, ended at once.
fn post(gate: &mut CallbacksGate, reason: usize, sets: usize, v: i32) {
    let mut updates = gate.updates();
    for _ in 0..sets {
        updates.push(ParamSetValue::new(reason, 0, ParamValue::Int32(v)));
    }
    gate.open(0, None, updates, SectionScope::default())
        .unwrap()
        .end()
        .unwrap();
}

/// A caller that posts twice a frame — its frame's sets, then one more after
/// its delivery, as a plugin posts ExecutionTime — and waits for the first
/// post's callbacks before the next frame has up to three sections the actor
/// has not run: the trailing post and the next frame's two. Warm-up runs each
/// section before the next, so the peak first comes with an actor stalled
/// later; the spares kept for it, each grown to a frame's sets while it
/// cycled, cover it.
#[test]
fn a_two_post_frames_peak_reached_after_warm_up_allocates_nothing() {
    const FRAME_SETS: usize = 8;
    const PEAK: usize = 3;
    let (runtime, reason, posts, stall) = port("enqTwoPosts");
    let handle = runtime.port_handle();
    let mut gate = handle.callbacks_gate();
    gate.keep_spares(PEAK);
    let post = |g: &mut CallbacksGate, sets: usize, v: i32| post(g, reason, sets, v);
    for i in 1..=N {
        post(&mut gate, FRAME_SETS, i);
        handle.read_int32_blocking(reason, 0).unwrap();
        post(&mut gate, 1, i);
        handle.read_int32_blocking(reason, 0).unwrap();
    }

    let stalled = stall.lock().unwrap();
    let before = posts.load(Ordering::SeqCst);
    let g = &mut gate;
    let ((), Counts { allocs, .. }) = thread::counted(move || {
        post(g, FRAME_SETS, -1);
        // The actor has stored the frame's sets and stalls in its callbacks.
        while posts.load(Ordering::SeqCst) == before {
            std::thread::yield_now();
        }
        post(g, 1, -2);
        post(g, FRAME_SETS, -3);
        post(g, 1, -4);
    });
    drop(stalled);
    assert_eq!(handle.read_int32_blocking(reason, 0).unwrap(), -4);
    assert_eq!(allocs, 0, "the peak of {PEAK} after {N} warm-up frames");
    runtime.shutdown();
}

/// Four spares taken in turn by frames of a long and a short post: two only
/// ever carry the short one, until an odd post — a QueueFree post between
/// frames — moves the long one onto one of them. Grown when taken, it fits.
#[test]
fn a_spare_that_carried_only_short_posts_fits_a_long_one() {
    const FRAME_SETS: usize = 8;
    let (runtime, reason, _, _) = port("enqShortSpare");
    let handle = runtime.port_handle();
    let mut gate = handle.callbacks_gate();
    gate.keep_spares(4);
    for i in 1..=N {
        for sets in [FRAME_SETS, 1] {
            post(&mut gate, reason, sets, i);
            handle.read_int32_blocking(reason, 0).unwrap();
        }
    }
    let ((), Counts { allocs: odd, .. }) = thread::counted(|| post(&mut gate, reason, 1, -1));
    handle.read_int32_blocking(reason, 0).unwrap();
    let ((), Counts { allocs: long, .. }) =
        thread::counted(|| post(&mut gate, reason, FRAME_SETS, -2));
    assert_eq!(handle.read_int32_blocking(reason, 0).unwrap(), -2);
    assert_eq!(odd + long, 0);
    runtime.shutdown();
}

/// A section ended before the actor reaches its sets has its callbacks fired
/// by the actor, and its `updates` are back on the gate by then: a caller
/// those callbacks release builds its next section in them.
#[test]
fn an_ended_sections_updates_are_back_before_its_callbacks_fire() {
    const MARK: i32 = 7;
    let (runtime, reason, posts, stall) = port("enqBackFirst");
    let handle = runtime.port_handle();
    let fired = Arc::new(std::sync::Barrier::new(2));
    let at_mark = fired.clone();
    let sub = handle
        .interrupts()
        .register_sync_callback(
            asyn_rs::interrupt::InterruptFilter {
                reason: Some(reason),
                addr: Some(0),
                ..Default::default()
            },
            move |v| {
                if matches!(v.value, ParamValue::Int32(MARK)) {
                    at_mark.wait();
                    at_mark.wait();
                }
            },
        )
        .unwrap();
    let mut gate = handle.callbacks_gate();
    let stalled = stall.lock().unwrap();
    handle
        .set_params_and_notify_blocking(0, set(reason, 0))
        .unwrap();
    while posts.load(Ordering::SeqCst) == 0 {
        std::thread::yield_now();
    }
    let mut updates = gate.updates();
    updates.push(ParamSetValue::new(reason, 0, ParamValue::Int32(MARK)));
    gate.open(0, None, updates, SectionScope::default())
        .unwrap()
        .end()
        .unwrap();
    drop(stalled);
    fired.wait();
    let spare = gate.updates();
    fired.wait();
    assert!(spare.capacity() > 0, "the section's updates came back late");
    drop(sub);
    runtime.shutdown();
}
