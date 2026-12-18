#![allow(
    clippy::collapsible_if,
    clippy::manual_range_contains,
    clippy::new_without_default,
    clippy::too_many_arguments
)]

pub mod beam_current;
pub mod moving_dot;
pub mod physics;
pub mod point_detector;
pub mod random_waveform;
#[cfg(feature = "ioc")]
pub mod sequencer;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
