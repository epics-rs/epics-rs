//! The `tests/*.rs` of `epics-libcom-rs`, built as one binary: test `t` of the
//! former binary `X` is `X::t` here, and `binary(integration) & test(/^X::/)`
//! selects what `X` ran. A test that reads process state another test changes
//! runs itself again in a process of its own.

mod a_diagnostic_with_nowhere_to_go_is_dropped;
mod a_panic_tokio_catches_is_contained;
mod a_print_waits_for_no_thread;
mod a_receiver_above_its_sender;
mod a_thread_that_may_block_writes_its_own_log_line;
mod b107_parked_task_is_kept;
mod b113_catch_inside_a_boundary;
mod b70_caught_panic_is_not_a_lost_thread;
mod console_lines_survive_a_concurrent_stdout;
mod errlog_console_strips_ansi_unless_a_terminal;
mod errlog_escapes_come_from_the_console_predicate;
mod errlog_exit_drains_the_queue;
mod errlog_listener_panic_does_not_hang_exit;
mod errlog_listeners_follow_the_live_list;
mod errlog_no_console_reaches_only_listeners;
mod no_end_waits_for_a_console;
mod rt_priority_default;
mod rtems_exec_model_gate;
mod stdlib_strtol_base;
mod stdlib_strtol_overflow;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
