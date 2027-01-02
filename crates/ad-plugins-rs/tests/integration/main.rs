//! The `tests/*.rs` of `ad-plugins-rs` that need no process of their own, built
//! as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod a_long_close_at_the_exit_is_finished;
mod a_lost_pv_keeps_its_type;
mod a_pool_panic_is_announced_on_its_caller;
mod a_put_beside_a_frame;
mod a_size_with_no_memory_is_refused;
mod an_exit_in_the_middle_loses_no_frame;
mod an_ndpvxs_pv_is_listed_under_builtin;
mod array_posts_at_the_edge;
mod circular_buff_configure_max_buffers;
mod circular_buff_control_gate;
mod color_convert_mode_default;
mod configure_duplicate_port;
mod integration;
mod ioc_asyn_commands;
mod ioc_env_paths;
mod plugin_configure_blocking_callbacks;
mod plugin_configure_max_threads;
mod plugin_configure_queue_size;
mod plugin_configure_source;
mod plugin_configure_stack_size;
mod plugin_configure_unknown_array_port;
mod plugin_interrupt_sources;
mod pool_throughput;
mod reference_plugin_asyn_flags;
mod reference_plugin_configure_arg_count;
mod review_c3_nexus;
mod review_c3_r3_layout;
mod std_arrays_configure_queue_size;
mod time_series_array_callbacks;
mod time_series_pool_buffer;
mod zstd_choices_come_by_macro;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
