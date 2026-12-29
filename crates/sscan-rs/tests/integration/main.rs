//! The `tests/*.rs` of `sscan-rs` that need no process of their own, built as
//! one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod a_records_links_are_called_in_their_circuits_order;
mod a_running_scan_waits_for_a_lost_link;
#[cfg(tokio_backend)]
mod a_scan_let_go_on_stays_behind_a_ca_put;
mod align_parms;
mod an_array_over_ca_outlives_a_change_of_npts;
mod dyn_links_of_a_served_database;
mod rec_dyn_link;
mod record_seam_gate;
mod save_data_init_prints_follow_the_redirect;
mod save_data_outlives_its_console;
mod save_data_vars;
mod scan_progress;
mod scanparm;
mod scanparm_debug;
mod sscan_array_wait;
mod sscan_connect_wait;
mod sscan_link_event_past_a_full_band;
mod sscan_local_array_inputs;
mod sscan_pause_before_puts;
mod sscan_record;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
