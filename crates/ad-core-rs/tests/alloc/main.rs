//! The `tests/*.rs` of `ad-core-rs` that count allocations, built as one
//! binary around the counting allocator they share: test `t` of the former
//! binary `X` is `X::t` here, and `binary(alloc) & test(/^X::/)` selects what
//! `X` ran.

#[global_allocator]
static GLOBAL: alloc_count::Counting = alloc_count::Counting;

use alloc_count::named::Name;

mod a_command_sent_as_its_driver_ends_is_dropped;
mod a_put_sent_as_its_plugin_ends_is_answered;
mod an_array_sent_as_its_plugin_ends_is_given_back;
mod driver_thread_burst_allocates_nothing;
mod file_plugin_path_allocates_nothing;
mod plugin_path_allocates_nothing;

/// The threads a plugin on `port` runs a frame on: its port's, its pool's
/// `{port}_Plugin_N` and its data loop's `plugin-data-{port}`. No port of
/// this binary begins with another's name.
///
/// `{port}_updateQueuedArrayCount` goes by the port's name too, and no warm-up
/// frame waits for it: its start allocates, so it is waited for here.
fn threads_of(port: &str) -> [Name; 2] {
    let updater = format!("{port}_updateQueuedArrayCount");
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    // A thread lists itself last in its start.
    while epics_libcom_rs::runtime::task::thread_by_name(&updater).is_none() {
        assert!(
            std::time::Instant::now() < deadline,
            "{updater} never started"
        );
        std::thread::yield_now();
    }
    let leak = |name: String| -> &'static str { Box::leak(name.into_boxed_str()) };
    [
        Name::Prefix(leak(port.to_owned())),
        Name::Prefix(leak(format!("plugin-data-{port}"))),
    ]
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
