//! The integration tests of `mini-beamline`, built as one binary.

mod dcm_boots_where_kohzu_ctl_takes_a_move;
mod hsc_soft_limits_are_the_setpoint_records_fields;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
