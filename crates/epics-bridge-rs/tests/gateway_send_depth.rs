//! What `epics-pva-rs/tests/client_send_depth.rs` checks, for a program that
//! spawns `GatewayServer::run` inside a future of its own, or that stacks its
//! own layers on a PVA gateway's source, at the limit a crate has unless it
//! sets one.

#![cfg(all(any(feature = "ca-gateway", feature = "pva-gateway"), tokio_backend))]
#![deny(future_incompatible)]

#[cfg(feature = "ca-gateway")]
mod ca {
    use epics_bridge_rs::ca_gateway::server::GatewayServer;

    fn assert_send<T: Send>(_: fn(GatewayServer) -> T) {}

    async fn run_beside(gateway: GatewayServer) {
        tokio::select! {
            ended = gateway.run() => drop(ended),
            () = std::future::pending() => {}
        }
    }

    async fn run_held(gateway: GatewayServer) {
        let mut run = Box::pin(gateway.run_to_end());
        tokio::select! {
            ended = &mut run => return drop(ended),
            () = std::future::pending() => {}
        }
        drop(run.await);
    }

    #[test]
    fn a_gateway_run_leaves_its_wrapper_room_in_the_recursion_limit() {
        assert_send(run_beside);
        assert_send(run_held);
    }
}

#[cfg(feature = "pva-gateway")]
mod pva {
    use std::sync::Arc;
    use std::time::Duration;

    use epics_base_rs::runtime::task::Reactor;
    use epics_bridge_rs::pva_gateway::PvaGateway;
    use epics_bridge_rs::pva_gateway::middleware::{
        AclConfig, AclLayer, AuditLayer, ClosureAudit, GetHoldoffLayer, Layer, ReadOnlyLayer,
    };
    use epics_pva_rs::error::PvaResult;
    use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};

    fn serve_layered(gateway: &PvaGateway, reactor: Reactor) -> PvaResult<PvaServer> {
        let source = gateway.source();
        let holdoff = GetHoldoffLayer::for_source(Duration::ZERO, reactor, &source);
        let source = AclLayer::new(AclConfig::default()).layer(source);
        let source = holdoff.layer(ReadOnlyLayer.layer(source));
        let source = AuditLayer::new(ClosureAudit(|_| ())).layer(source);
        PvaServer::start(Arc::new(source), PvaServerConfig::default())
    }

    #[test]
    fn four_layers_on_a_gateway_leave_room_in_the_recursion_limit() {
        let _: fn(&PvaGateway, Reactor) -> PvaResult<PvaServer> = serve_layered;
    }
}

#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
