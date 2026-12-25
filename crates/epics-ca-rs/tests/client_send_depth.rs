//! What `epics-pva-rs/tests/client_send_depth.rs` checks, for a `CaClient`.

#![cfg(feature = "client")]
#![recursion_limit = "85"]
#![deny(future_incompatible)]

fn assert_send<T: Send>() {}

#[test]
fn a_client_leaves_its_holder_room_in_the_recursion_limit() {
    assert_send::<epics_ca_rs::client::CaClient>();
}

#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
