//! A spawned future that holds a client asks rustc to prove `PvaClient: Send`,
//! and the proof counts against the recursion limit of the crate that spawns
//! it, 128 unless set. rustc 1.102 warns past the limit, a later one refuses.
//! A program of its own, as the limit is a crate's.

#![cfg(feature = "client")]
#![recursion_limit = "96"]
#![deny(future_incompatible)]

fn assert_send<T: Send>() {}

#[test]
fn a_client_leaves_its_holder_room_in_the_recursion_limit() {
    assert_send::<epics_pva_rs::client::PvaClient>();
}

#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
