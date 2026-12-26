//! The `tests/*.rs` of `epics-libcom-rs` that stall a thread inside an
//! allocation, built as one binary around the allocator that does it: a
//! replaced global allocator would sit under every test of `integration`, and
//! `alloc`'s modules count.

#[global_allocator]
static GLOBAL: alloc_count::Counting = alloc_count::Counting;

mod a_sender_half_way_into_the_line_holds_up_nobody;
mod a_stalled_queue_growth_holds_up_nobody;
mod an_accepted_message_is_answered;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
