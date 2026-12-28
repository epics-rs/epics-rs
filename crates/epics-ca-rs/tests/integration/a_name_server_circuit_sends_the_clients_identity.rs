//! Every circuit of a client announces the identity the client looked up at
//! its start, as libca's `tcpiiu` sends `cac::pUserName` (`cac.cpp:176`,
//! `tcpiiu.cpp:755-762`): a name-service circuit too, and each redial of it.
//! Looked up again at a redial, a user name the name service is slow to give
//! holds the thread the circuits of the client run on. A capability token is
//! the exception: it never leaves on a circuit without TLS.

#![cfg(feature = "client-core")]

use std::io::Read;
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream};
use std::thread;

use epics_base_rs::runtime::env;
use epics_base_rs::runtime::task::timeout;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_CLIENT_NAME, CA_PROTO_HOST_NAME, CA_PROTO_VERSION, CaHeader};
use fact_budget::FACT_BUDGET;

fn message(circuit: &mut TcpStream) -> Option<(u16, Vec<u8>)> {
    let mut header = [0u8; CaHeader::SIZE];
    circuit.read_exact(&mut header).ok()?;
    let word = |at: usize| u16::from_be_bytes([header[at], header[at + 1]]);
    let mut body = vec![0u8; word(2).into()];
    circuit.read_exact(&mut body).ok()?;
    Some((word(0), body))
}

/// The user and host a circuit's handshake announces.
fn announced(circuit: &mut TcpStream) -> [Vec<u8>; 2] {
    let mut next = |command| {
        let (got, mut body) = message(circuit).expect("the handshake");
        assert_eq!(got, command);
        body.truncate(body.iter().position(|b| *b == 0).unwrap_or(body.len()));
        body
    };
    next(CA_PROTO_VERSION);
    [next(CA_PROTO_CLIENT_NAME), next(CA_PROTO_HOST_NAME)]
}

#[epics_macros_rs::epics_test]
async fn a_name_server_circuit_sends_the_clients_identity() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |ports| {
        let mut vars = own_process::ca_name_servers(ports);
        vars.push(("EPICS_CA_CONN_TMO", "1".into()));
        vars
    }) else {
        return;
    };
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).expect("bind the name server");
    let (seen_tx, mut seen) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
    let (renamed, wait) = std::sync::mpsc::channel::<()>();
    let server = thread::spawn(move || {
        loop {
            let (mut circuit, _) = listener.accept().expect("a dial");
            let _ = seen_tx.send(announced(&mut circuit));
            if wait.recv().is_err() {
                return;
            }
            circuit.shutdown(Shutdown::Write).expect("end the circuit");
            while let Some((command, _)) = message(&mut circuit) {
                assert!(
                    ![CA_PROTO_CLIENT_NAME, CA_PROTO_HOST_NAME].contains(&command),
                    "the open circuit was renamed"
                );
            }
        }
    });
    let mut next = async || {
        timeout(FACT_BUDGET, seen.recv())
            .await
            .expect("no circuit came up")
            .expect("the name server failed")
    };

    let client = CaClient::new().await.expect("client");
    // A name server is dialled again only while a channel searches.
    let _searching = client.create_channel("NO:SUCH:PV");
    let account = env::user_name().unwrap_or_default();
    assert_eq!(next().await, [account.clone(), env::ca_local_host_name()]);
    client.set_host_name("console");
    for (user, announced) in [
        ("operator", b"operator".to_vec()),
        ("cap:payload.signature", account),
        ("capstan", b"capstan".to_vec()),
    ] {
        client.set_user_name(user);
        renamed.send(()).expect("the name server");
        assert_eq!(next().await, [announced, b"console".to_vec()], "{user}");
    }
    drop(renamed);
    server.join().expect("the name server");
    client.shutdown().await;
}
