//! The `tests/*.rs` of `caputlog-rs` that count allocations, built as one
//! binary around the counting allocator they share.

#[global_allocator]
static GLOBAL: alloc_count::Counting = alloc_count::Counting;

mod a_large_array_put_converts_only_what_it_logs;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
