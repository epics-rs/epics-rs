//! The `tests/*.rs` of `epics-stream-rs` that need no process of their own,
//! built as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran. Helpers several
//! modules share are declared once below.

mod common;
#[path = "dbior/boot.rs"]
mod dbior_boot;
#[path = "dbior/harness.rs"]
mod dbior_harness;
mod record_seam_gate;
mod redirect;

mod a_bus_lock_has_one_owner;
mod a_driver_callback_waits_for_no_record;
mod a_later_init_clears_the_alarm;
mod a_link_put_lands_before_the_record_completes;
mod a_loss_after_the_end_of_a_run;
mod a_loss_ends_the_run_it_finds;
mod a_loss_of_input_waits_its_turn;
mod a_lost_connection_ends_an_input;
mod a_piece_of_many_lines;
mod a_poll_ends_no_line;
mod a_port_waits_for_no_record;
mod a_reconnect_owes_an_init;
mod a_record_behind_its_device;
mod a_refused_request_ends_the_run;
mod a_reload_ends_the_one_that_waits;
mod a_run_ends_once;
mod a_separator_matches_only_input;
mod a_wait_on_a_udp_server_port;
mod an_event_crossing_its_timeout;
mod an_init_waits_for_the_next_poll;
mod an_input_without_end;
mod an_owed_cycle_comes_first;
mod array_buffer_after_a_short_put;
mod array_separator;
mod asyn;
mod bo;
mod calcout_posts;
mod checksum_converter;
mod cstr_strtol_base;
mod dbior;
mod dbior_app;
mod dbior_bytes;
mod debug_interface;
mod dev_int64out;
mod dev_longout;
mod dev_mbbo;
mod dev_mbbo_direct;
mod device_posts;
mod drv_init;
mod dset;
mod dummy;
mod enum_converter;
mod epics;
mod exec;
mod exec_reload_per_band;
mod field_redirect_addr;
mod field_redirect_debug_shows_the_field_buffer;
mod field_redirect_dollar;
mod field_redirect_format;
mod field_redirect_held;
mod field_redirect_link;
mod field_redirect_lockset;
mod field_redirect_match;
mod gate;
mod init_order;
mod init_posts_before_ioc_run_returns;
mod lock_partners_join_with_no_set_held;
mod lso_posts;
mod mantissa_exponent_converter;
mod oracle;
mod pcre_internal;
mod process_callback_after_scan_stop;
mod protocol;
mod put_failed_line;
mod raw_converter;
mod raw_float_converter;
mod refused_input_is_a_gap;
mod regexp_converter;
mod reload_drops_the_bus_after_the_record;
mod reload_from_a_record;
mod reload_keeps_the_record;
mod reload_stale_reply;
mod runtime;
mod silence_parts_messages;
mod std_converters;
mod stream_init_after;
mod stream_init_in_dev_sup_passes;
mod stringout_posts;
mod the_end_of_init_brings_io_intr_back;
mod the_port_is_looked_at_beside_the_record;
mod timestamp_converter;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
