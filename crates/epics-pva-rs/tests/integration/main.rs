//! The `tests/*.rs` of `epics-pva-rs` that need no process of their own, built
//! as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran. Helpers several
//! modules share are declared once below.

#[path = "interop_helpers/pv_builders.rs"]
mod interop_helpers_pv_builders;

mod a_put_resolves_after_its_monitor_callback;
mod a_put_resolves_beside_its_own_monitor_future;
mod a_text_put_into_a_structured_value_is_refused;
mod a_typed_value_put_leaves_absent_members_alone;
mod a_union_array_root_pv_keeps_its_variants_on_the_wire;
mod b108_value_assign_mismatch;
mod b110_string_copy_in_lossy;
mod blocking_resolver_pause;
mod cli_missing_pv_name_exit;
mod cli_timeout_text;
mod cli_unknown_iface;
mod create_channel_backpressure;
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
mod multi_pv_streaming;
mod put_bench;
mod put_init_error_sends_destroy;
mod put_readback_error_fails_the_op;
mod put_two_phase;
mod pv_request_follows_reconnect_order;
mod pva_server_builder_resolves_a_pva_link;
mod pvxs_registrar_binds_before_the_script;
mod qsrv2_decision;
mod record_seam_gate;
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
mod testudpfwd;
mod tls;
mod typed_nt;
mod ui25_same_process_discovery;
mod unbounded_op_timeout;
mod wire_golden_complex_types;
mod wire_golden_decode_roundtrip;
mod wire_golden_pvxs;
