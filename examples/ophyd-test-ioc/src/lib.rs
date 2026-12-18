#![allow(
    clippy::collapsible_if,
    clippy::manual_range_contains,
    clippy::too_many_arguments
)]

pub mod physics;
pub mod sim_detector;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
