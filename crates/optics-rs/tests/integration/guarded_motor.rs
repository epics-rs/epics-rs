//! Motors on a CA server that lets the IOC under test read them, not write
//! them, so a drive put is refused at once.

#[cfg(tokio_backend)]
use epics_base_rs::server::access_security::parse_acf;
#[cfg(tokio_backend)]
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
#[cfg(tokio_backend)]
use std::{collections::HashMap, sync::Arc};

#[cfg(tokio_backend)]
pub struct GuardedMotors {
    pub db: Arc<PvDatabase>,
    serving: tokio::task::JoinHandle<()>,
}

#[cfg(tokio_backend)]
impl Drop for GuardedMotors {
    fn drop(&mut self) {
        self.serving.abort();
    }
}

/// The search port in the re-run the calling test does its work in; `None`
/// where the test has nothing more to do.
#[cfg(tokio_backend)]
pub fn rerun() -> Option<u16> {
    named_port::rerun_holding_ports([named_port::HeldPort::udp], |[port]| {
        own_process::ca_search([port])
    })
    .map(|[port]| port)
}

#[cfg(tokio_backend)]
pub async fn serve(port: u16, records: &str) -> GuardedMotors {
    let server = epics_ca_rs::server::CaServer::builder()
        .port(port)
        .tcp_port(0)
        .register_record_type("motor", || Box::new(motor_rs::MotorRecord::new()))
        .db_string(records, &HashMap::new())
        .unwrap()
        .acf(parse_acf("ASG(DEFAULT) { RULE(1, READ) }").unwrap())
        .build()
        .await
        .unwrap();
    GuardedMotors {
        db: server.database().clone(),
        serving: tokio::spawn(async move {
            let _ = server.run().await;
        }),
    }
}

/// An IOC that finds the served motors over CA.
pub fn client() -> IocBuilder {
    let reactor = epics_base_rs::runtime::task::Reactor::current().unwrap();
    IocBuilder::new().register_link_type("ca", move |db| {
        epics_ca_rs::calink::calink_link_set_install(db, reactor)
    })
}
