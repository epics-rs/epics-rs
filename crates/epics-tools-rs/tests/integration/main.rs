//! The `tests/*.rs` of `epics-tools-rs` that need no process of their own,
//! built as one binary: test `t` of the former binary `X` is `X::t` here, and
//! `binary(integration) & test(/^X::/)` selects what `X` ran.

mod procserv_bin;
mod procserv_e2e;

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
    #[cfg(target_os = "linux")]
    unsafe {
        own_process::end_what_this_process_starts()
    }
}
