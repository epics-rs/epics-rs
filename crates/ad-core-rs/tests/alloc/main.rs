//! The `tests/*.rs` of `ad-core-rs` that count allocations, built as one
//! binary around the counting allocator they share: test `t` of the former
//! binary `X` is `X::t` here, and `binary(alloc) & test(/^X::/)` selects what
//! `X` ran.

#[global_allocator]
static GLOBAL: alloc_count::Counting = alloc_count::Counting;

mod driver_thread_burst_allocates_nothing;
mod file_plugin_path_allocates_nothing;
mod plugin_path_allocates_nothing;

/// Waits until the queued-count updater of `port` is listed, the last step of
/// a thread's start. The updater carries the port's name, so a count by name
/// that opens earlier takes in that start.
fn count_updater_started(port: &str) {
    let name = format!("{port}_updateQueuedArrayCount");
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while epics_libcom_rs::runtime::task::thread_by_name(&name).is_none() {
        assert!(std::time::Instant::now() < deadline, "{name} never started");
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
