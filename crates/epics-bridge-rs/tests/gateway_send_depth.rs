//! What `epics-pva-rs/tests/client_send_depth.rs` checks, for a program that
//! spawns `GatewayServer::run` inside a future of its own, at the limit a
//! crate has unless it sets one.

#![cfg(all(feature = "ca-gateway", tokio_backend))]
#![deny(future_incompatible)]

use epics_bridge_rs::ca_gateway::server::GatewayServer;

fn assert_send<T: Send>(_: fn(GatewayServer) -> T) {}

async fn run_beside(gateway: GatewayServer) {
    tokio::select! {
        ended = gateway.run() => drop(ended),
        () = std::future::pending() => {}
    }
}

#[test]
fn a_gateway_run_leaves_its_wrapper_room_in_the_recursion_limit() {
    assert_send(run_beside);
}

#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
