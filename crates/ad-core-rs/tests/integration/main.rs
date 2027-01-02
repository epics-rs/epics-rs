//! The `tests/*.rs` of `ad-core-rs` that need no process of their own, built as
//! one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod acquire_busy_ends_with_both;
mod attributes_file_encoding;
mod attributes_macro_error;
mod b85_attributes_directory;
mod capture_flush_frees_the_buffer;
mod capture_put_beside_a_frame;
mod codec_compressor_states_front_every_codec;
mod common_plugins_c_plugin_set;
mod common_plugins_config_menu;
mod common_plugins_reads_only_c_macros;
mod common_plugins_request_paths;
mod epics_pv_attribute_disconnect;
mod epics_pv_attribute_disconnect_order;
mod epics_pv_attribute_late_client;
mod epics_pv_attribute_monitor_mask;
mod epics_pv_attribute_native_types;
mod epics_pv_attribute_trace;
mod epics_pv_attribute_wire_type;
mod epics_pv_attributes_ahead_of_ioc_init;
mod epics_pv_attributes_are_fed;
mod file_puts_beside_ports;
mod ioc_ca_context;
mod nd_codec_settings_saves_c_set;
mod nd_stats_settings_saves_reset_sseqs;
mod ndarray_tests;
mod param_attribute_error_print;
mod read_attributes_drv_user_create;
mod reference_area_detector_menus;
mod reference_nd_array_base_template;
mod review_c3;
mod review_c3_r2;
mod xml_attr_value_runs;
mod xml_dtd_defaults;
mod xml_front;
mod xml_text;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
