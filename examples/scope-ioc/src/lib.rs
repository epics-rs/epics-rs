#![allow(clippy::collapsible_if)]

pub mod driver;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
