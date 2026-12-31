//! The `tests/*.rs` of `asyn-rs` that need no process of their own, built as
//! one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod a_creator_comes_between_two_driver_calls;
#[cfg(feature = "epics")]
mod a_driver_callback_takes_no_record_lock;
mod a_failed_array_write_raises_read_alarm;
mod a_plain_put_sees_a_failed_asyn_write_only_on_a_sync_port;
mod a_port_may_end_the_process_itself;
mod a_put_beside_its_port;
mod a_readback_past_the_table_raises_write_invalid;
mod a_readback_shows_its_own_update_time;
#[cfg(feature = "epics")]
mod a_record_refused_io_intr_keeps_its_driver_callback;
mod a_refused_octet_or_array_queue_keeps_the_last_alarm;
mod a_refused_output_queue_raises_its_status_alarm;
#[cfg(feature = "epics")]
mod a_special_applies_past_a_full_band;
#[cfg(feature = "epics")]
mod a_special_follows_a_prio_put;
mod a_stuck_port_does_not_hold_the_exit;
mod an_array_output_reads_nothing_at_init;
mod an_array_output_takes_its_driver_callback_without_writing;
mod an_array_output_writes_in_its_own_passes_only;
mod an_octet_write_waveform_reads_back_without_writing;
mod an_output_on_io_intr_without_readback_is_not_processed;
mod an_unbounded_connect_retry_keeps_the_port;
#[cfg(feature = "epics")]
mod asyn_errs_posts_ahead_of_the_alarm;
mod asyn_linconv_follows_egu_puts;
#[cfg(feature = "epics")]
mod asyn_monitor_posts_its_read_fields;
#[cfg(feature = "epics")]
mod asyn_portless_errs_posts_once;
#[cfg(feature = "epics")]
mod asyn_record_hears_every_interrupt;
mod asyn_record_keeps_device_bytes;
mod asyn_record_refused_io_intr_is_passive;
#[cfg(feature = "epics")]
mod asyn_special_posts_in_c_order;
#[cfg(feature = "epics")]
mod asyn_specials_under_the_hold;
mod b83_sync_callback_drop;
mod blocking_read_completes_on_the_callback_band;
#[cfg(feature = "epics")]
mod blocking_write_completes_on_the_callback_band;
mod boot_flush_fires_no_array;
mod boot_flush_is_its_owner_gates_job;
mod boot_sweep_runs_behind_the_queue;
mod callbacks_beside_a_hold;
mod cp_first_event_waits_for_the_ports_sweep;
mod declared_variant_float_unsigned;
mod devasyn_scan_move_reregisters;
#[cfg(feature = "epics")]
mod device_support_brings_the_shell_commands;
#[cfg(feature = "epics")]
mod enum_property_post_mask;
#[cfg(feature = "epics")]
mod enum_table_lands_before_the_next_value;
mod errlog_trace_console_keeps_device_bytes;
mod errlog_trace_is_one_message_per_c_print;
#[cfg(feature = "epics")]
mod errs_put_is_refused_by_the_gate;
#[cfg(feature = "epics")]
mod half_built_port_stays_registered;
mod initial_readback_tag_is_octet_output_only;
mod int32_store_rule;
mod interpose_is_manager_level;
#[cfg(feature = "epics")]
mod interrupt_gate_follows_the_database;
mod io_intr_needs_an_interrupt_source;
mod io_intr_reads_when_its_ring_is_empty;
mod ioc_exit_stops_every_port_actor;
#[cfg(feature = "epics")]
mod iocsh_port_is_traceable;
mod ip_port_trace_lines;
#[cfg(feature = "epics")]
mod ip_server_port_accepts;
mod ip_server_port_trace_lines;
mod ip_snc_server;
#[cfg(feature = "epics")]
mod non_blocking_write_reaches_the_driver_once;
mod octet_read_fans_out_interrupts;
#[cfg(feature = "epics")]
mod octet_short_write_raises_write_minor;
#[cfg(feature = "epics")]
mod octet_write_defines_the_record;
#[cfg(feature = "epics")]
mod octet_write_read_reads_its_command_record;
#[cfg(feature = "epics")]
mod octet_write_read_takes_no_lock_on_its_command_record;
mod octet_write_rule;
mod port_connects_at_registration;
mod port_driver_tests;
#[cfg(feature = "epics")]
mod port_runtime_lifetime;
mod port_thread_stack;
mod prints_follow_the_redirect;
#[cfg(feature = "epics")]
mod process_gate_tests;
mod readback_defines_the_record_before_the_pass;
mod readback_during_a_queued_write_is_deferred;
mod readback_error_raises_write_alarm;
mod record_seam_gate;
mod reuse_port_before_bind;
#[cfg(feature = "epics")]
mod ring_size_0_lands_with_the_records_holder;
mod serial_port_trace_lines;
mod single_device_addr_connect_is_the_port;
mod single_device_port_ignores_the_address;
#[cfg(feature = "epics")]
mod spc_nomod_fields_refuse_every_runtime_write;
#[cfg(feature = "epics")]
mod special_puts_queue_behind_a_blocked_read;
mod submit_blocking_contexts;
mod sync_io_connect_reruns_drv_user_create;
#[cfg(feature = "epics")]
mod time_series_busy_post_mask;
#[cfg(feature = "epics")]
mod trace_prints_reach_the_trace_file;
mod two_trip_read_on_both_port_kinds;
mod udp_server_fanout_refusal_is_logged;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
