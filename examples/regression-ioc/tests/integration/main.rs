//! The `tests/*.rs` of `regression-ioc` that need no process of their own,
//! built as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod families;
mod motor;
mod smoke;

/// Reruns the calling test in a child of its own whose CA client searches
/// the UDP port the parent holds, and boots the regression IOC there with
/// its CA server on that port. `None` in the parent once the child passed.
#[cfg(tokio_backend)]
async fn booted() -> Option<regression_ioc::RegressionIoc> {
    let [port] =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)?;
    Some(
        regression_ioc::RegressionIoc::boot(port)
            .await
            .expect("boot regression IOC"),
    )
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
