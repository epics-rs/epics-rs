//! The `tests/*.rs` of `sim-detector` that need no process of their own, built
//! as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod acquire_readback;
mod an_open_file_is_closed_at_the_exit;
mod attributes_file_over_ca;
mod integration;
mod zstd_names_reach_every_writer;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
