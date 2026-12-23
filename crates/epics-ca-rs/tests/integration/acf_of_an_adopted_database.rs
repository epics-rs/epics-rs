//! The policy a `CaServer` over an already built database enforces: the one
//! its builder was given, or else the database's own.

#![cfg(tokio_backend)]

use std::sync::Arc;

use epics_base_rs::server::access_security::{AccessLevel, AccessSecurityConfig, parse_acf};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::CA_PROTO_ACCESS_RIGHTS;
use epics_ca_rs::server::{CaServer, CaServerBuilder};

const READ: u32 = 1;
const READ_WRITE: u32 = 3;

fn policy(rule: &str) -> AccessSecurityConfig {
    parse_acf(format!("ASG(DEFAULT) {{ RULE(1, {rule}) }}")).unwrap()
}

/// A database with the PV `X`, `own` its policy.
async fn database(own: Option<&str>) -> Arc<PvDatabase> {
    let db = Arc::new(PvDatabase::new());
    db.add_pv("X", EpicsValue::Long(0)).await.unwrap();
    db.acf().store(own.map(|rule| Arc::new(policy(rule))));
    db
}

/// The access rights a client of `server` is told for `X`.
async fn rights(server: CaServer) -> u32 {
    let addr = ([127, 0, 0, 1], server.tcp_port()).into();
    let mut running = tokio::task::JoinSet::new();
    running.spawn(async move { server.run().await });
    tokio::task::spawn_blocking(move || {
        let mut circuit = raw_ca::connect_and_handshake(addr);
        circuit.send(&raw_ca::create_chan_frame(1, "X"));
        let frame = circuit.expect(CA_PROTO_ACCESS_RIGHTS, "ACCESS_RIGHTS");
        u32::from_be_bytes(frame[12..16].try_into().unwrap())
    })
    .await
    .unwrap()
}

fn serving(db: &Arc<PvDatabase>) -> CaServerBuilder {
    CaServerBuilder::serving(db.clone(), None, None)
        .port(0)
        .tcp_port(0)
}

#[epics_macros_rs::epics_test]
async fn the_policy_given_to_the_builder_replaces_the_databases() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let file = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(file.path(), "ASG(DEFAULT) { RULE(1, READ) }").unwrap();
    for own in [None, Some("WRITE")] {
        let given = serving(&database(own).await).acf(policy("READ"));
        assert_eq!(rights(given.build().await.unwrap()).await, READ);
        let given = serving(&database(own).await)
            .acf_file(file.path().to_str().unwrap())
            .unwrap();
        assert_eq!(rights(given.build().await.unwrap()).await, READ);
    }
}

#[epics_macros_rs::epics_test]
async fn a_builder_given_no_policy_enforces_the_databases() {
    if own_process::rerun_on_loopback() {
        return;
    }
    for (own, want) in [(None, READ_WRITE), (Some("READ"), READ)] {
        let server = serving(&database(own).await).build().await.unwrap();
        assert_eq!(rights(server).await, want);
    }
}

/// The policy cell is shared with the database's other servers.
#[epics_macros_rs::epics_test]
async fn a_server_that_does_not_start_leaves_the_databases_policy() {
    if own_process::rerun_with_env(&[("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1")]) {
        return;
    }
    let held = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let db = database(Some("READ")).await;
    let refused = serving(&db)
        .port(held.local_addr().unwrap().port())
        .acf(policy("WRITE"))
        .build()
        .await;
    assert!(refused.is_err(), "the server started on a held UDP port");
    let in_force = db.acf().load_full().unwrap();
    assert_eq!(
        in_force.check_access("DEFAULT", "host", "user"),
        AccessLevel::Read
    );
}
