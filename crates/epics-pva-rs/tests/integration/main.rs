//! The `tests/*.rs` of `epics-pva-rs` that need no process of their own, built
//! as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran. Helpers several
//! modules share are declared once below.

#[path = "interop_helpers/pv_builders.rs"]
mod interop_helpers_pv_builders;
#[cfg(tokio_backend)]
#[path = "interop_helpers/raw_client.rs"]
mod interop_helpers_raw_client;

mod a_blocked_connect_callback_leaves_another_client_answering;
mod a_blocked_monitor_callback_leaves_other_circuits_answering;
mod a_channel_belongs_to_the_owner_create_found;
mod a_channel_close_follows_what_its_source_did_first;
mod a_channel_closed_when_answered_answers_what_ran;
mod a_channel_speaks_the_type_it_attached_to;
mod a_client_close_disconnects_its_monitors;
mod a_client_starts_no_thread_per_circuit_or_socket;
mod a_close_delivers_what_a_monitor_queued;
mod a_closed_channel_answers_no_request;
mod a_closed_client_finishes_its_callbacks;
mod a_connect_watcher_alone_follows_its_server_restart;
mod a_cp_pva_link_processes_its_record_once_the_ioc_is_built;
mod a_failed_monitor_ack_keeps_the_queued_updates;
mod a_filtered_monitor_sends_whole_updates;
mod a_flooded_monitor_keeps_delivering_beside_a_get;
mod a_held_medium_callback_leaves_a_pva_client_answering;
mod a_monitor_names_the_circuit_it_connects_on;
mod a_monitor_open_answers_its_init;
mod a_monitor_stopped_while_connecting_ends;
mod a_monitor_update_marks_what_it_changed;
mod a_monitor_waiting_to_reconnect_ends_at_close;
mod a_panicking_access_check_refuses_its_op;
mod a_panicking_source_leaves_its_neighbours_served;
mod a_polling_loop_backs_off_like_a_monitor;
mod a_put_into_an_any_sends_the_value_s_own_type;
mod a_put_refuses_an_index_no_enum_holds;
mod a_put_resolves_after_its_monitor_callback;
mod a_put_resolves_beside_its_own_monitor_future;
mod a_put_writes_only_what_was_sent;
mod a_pv_s_end_ends_its_channels;
mod a_pvalink_put_skips_an_absent_field;
mod a_ready_put_reply_is_not_held_behind_a_slow_put;
mod a_refused_direct_channel_is_asked_again;
mod a_search_never_takes_another_groups_ttl;
mod a_running_server_ends_when_asked;
mod a_source_added_to_a_running_server_closes_its_channels;
mod a_stopped_server_frees_its_ports;
mod a_text_put_into_a_structured_value_is_refused;
mod a_type_read_ends_with_its_last_waiter;
mod a_typed_any_request_keeps_its_pipeline;
mod a_typed_value_put_leaves_absent_members_alone;
mod a_unicast_search_is_answered_while_a_client_holds_the_port;
mod a_union_array_root_pv_keeps_its_variants_on_the_wire;
mod a_value_off_its_type_ends_only_its_op;
mod a_waiting_source_holds_only_its_own_channel;
mod an_any_is_sent_as_its_declared_type;
mod an_earlier_puts_reply_is_awaited_first;
mod an_identity_client_searches_where_its_parent_does;
mod an_init_ending_the_stream_without_a_type_finishes;
mod an_init_is_decoded_when_it_arrives;
mod an_init_that_crossed_a_close_is_dropped;
mod an_op_timeout_bounds_every_phase;
mod an_rpc_is_opened_first;
mod an_unanswered_op_is_destroyed;
mod an_untyped_any_goes_out_typed;
mod autosave_runs_as_long_as_the_shell;
mod b108_value_assign_mismatch;
mod b110_string_copy_in_lossy;
mod b116_copy_in_compound;
mod b76_server_destroyed_channel_is_echoed;
mod b77_cache_disconnect_re_searches;
mod b78_destroyed_sid_is_not_reused;
mod b80_get_field_fault;
mod b81_monitor_fault;
mod b94_destroy_reuses_circuit;
mod b98_close_during_connect;
mod b99_warm_get_after_destroy;
mod blocking_resolver_pause;
mod channel_counts_its_traffic;
mod cli_missing_pv_name_exit;
mod cli_timeout_text;
mod cli_tls_keychain;
mod cli_unknown_iface;
mod client_threads_take_pvxs_bands;
mod create_channel_backpressure;
mod destroy_channel;
mod frames_crossing_an_ops_end;
mod get_destroy_request;
mod get_exec_after_init_reply;
mod get_field_destroy_request;
mod get_field_send_requeues;
mod heartbeat_echo;
mod interop_pvxs;
mod json5_round_trip;
mod local_cp_link_on_pva_server_builder;
mod monitor_conn_events;
mod monitor_decode_fault_resets_circuit;
mod monitor_finish_body;
mod monitor_stats_reset_sticks;
mod monitor_stop_destroy_request;
mod multi_pv_streaming;
mod put_bench;
mod put_builder_error_counts_destroy;
mod put_init_error_sends_destroy;
mod put_open_off_the_read_loop;
mod put_readback_error_fails_the_op;
mod put_session;
mod put_sink;
mod put_two_phase;
mod pv_request_follows_reconnect_order;
mod pv_request_reaches_the_source;
mod pva_server_builder_resolves_a_pva_link;
mod pvget_many_counts_each_warm_get;
mod pvget_many_send_requeues;
mod pvxs_registrar_binds_before_the_script;
mod pvxsi_prints_the_host_report;
mod qsrv2_decision;
mod record_seam_gate;
mod reply_fault_requeues_the_op;
mod report_info;
mod rpc_empty_reply;
mod rpc_pvrequest;
mod rtems_exec_model_gate;
mod run_pva_ioc_env_ports;
mod server_info;
mod server_lifecycle;
mod service_framework;
mod set_byte_order_monitor_relatch;
mod set_byte_order_renegotiate;
mod stability;
mod subscription_callbacks_run_in_wire_order;
mod subscription_paused_before_its_start_sends_no_stop;
mod testudpfwd;
mod the_monitors_of_a_connection_share_a_byte_bound;
mod tls;
mod two_phase_put_release_is_uncounted;
mod typed_nt;
mod ui25_same_process_discovery;
mod unbounded_op_timeout;
mod warm_get_cache_after_destroy;
mod warm_get_is_keyed_by_its_request;
mod warm_get_lost_route_runs_again;
mod warm_get_partial_replies;
mod warm_get_reply_fault_resets_circuit;
mod wire_golden_complex_types;
mod wire_golden_decode_roundtrip;
mod wire_golden_pvxs;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
