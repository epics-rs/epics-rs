//! stream_rs::pcre against the vendored C library, which [`c`] wraps.

mod c;
mod compile;
mod exec;
mod fullinfo;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
