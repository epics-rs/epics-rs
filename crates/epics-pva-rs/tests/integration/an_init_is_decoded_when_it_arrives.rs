//! An INIT on a PV that is not open yet waits for its type, and the types its
//! pvRequest defines are known to the circuit from its arrival: a client that
//! defines one there refers to it in its next INIT, on any channel.
#![cfg(tokio_backend)]

use std::sync::Arc;

use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

use crate::interop_helpers_raw_client::{INIT, RawClient, define, op_message, refer, request_for};

const LATER: &str = "INIT:LATER";
const OPEN: &str = "INIT:OPEN";

fn nt() -> (FieldDesc, PvField) {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut value = PvStructure::new("epics:nt/NTScalar:1.0");
    value
        .fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
    (desc, PvField::Structure(value))
}

/// A server with [`LATER`] not open and [`OPEN`] open, and a client with a
/// channel to each.
async fn serve() -> (PvaServer, SharedPV, RawClient, u32, u32) {
    let later = SharedPV::build_mailbox();
    let open = SharedPV::build_mailbox();
    let (desc, value) = nt();
    open.open(desc, value).expect("open");
    let source = SharedSource::new();
    source.add(LATER, later.clone());
    source.add(OPEN, open);
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("start");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let later_sid = client.create_channel(1, LATER).await;
    let open_sid = client.create_channel(2, OPEN).await;
    (server, later, client, later_sid, open_sid)
}

async fn a_type_defined_while_waiting_is_known(cmd: Command) {
    let (_server, later, mut client, later_sid, open_sid) = serve().await;
    let request = define(7, &request_for("value"));
    client
        .write(&op_message(cmd, later_sid, 10, INIT, &request))
        .await;
    client
        .write(&op_message(cmd, open_sid, 11, INIT, &refer(7)))
        .await;

    let reply = client.next_reply(cmd).await;
    assert_eq!(reply.ioid, 11, "the open PV answers, the other waits");
    assert!(reply.status.is_success(), "{:?}", reply.status);

    let (desc, value) = nt();
    later.open(desc, value).expect("open");
    let reply = client.next_reply(cmd).await;
    assert_eq!((reply.ioid, reply.subcmd), (10, INIT));
    assert!(reply.status.is_success(), "{:?}", reply.status);
}

#[epics_macros_rs::epics_test]
async fn a_type_a_waiting_get_defined_is_known() {
    a_type_defined_while_waiting_is_known(Command::Get).await;
}

#[epics_macros_rs::epics_test]
async fn a_type_a_waiting_put_defined_is_known() {
    a_type_defined_while_waiting_is_known(Command::Put).await;
}

#[epics_macros_rs::epics_test]
async fn a_type_a_waiting_monitor_defined_is_known() {
    a_type_defined_while_waiting_is_known(Command::Monitor).await;
}

/// The op is gone before its PV opens; the type it defined is not.
#[epics_macros_rs::epics_test]
async fn a_type_a_destroyed_op_defined_is_known() {
    let (_server, _later, mut client, later_sid, open_sid) = serve().await;
    let request = define(7, &request_for("value"));
    client
        .write(&op_message(Command::Get, later_sid, 10, INIT, &request))
        .await;
    let mut destroy = Vec::new();
    destroy.extend_from_slice(&later_sid.to_le_bytes());
    destroy.extend_from_slice(&10u32.to_le_bytes());
    client
        .write(&crate::interop_helpers_raw_client::message(
            Command::DestroyRequest,
            &destroy,
        ))
        .await;
    client
        .write(&op_message(Command::Get, open_sid, 11, INIT, &refer(7)))
        .await;
    let reply = client.next_reply(Command::Get).await;
    assert_eq!(reply.ioid, 11);
    assert!(reply.status.is_success(), "{:?}", reply.status);
}

/// An RPC argument for an op the server no longer has is dropped, not the
/// type that came with it.
#[epics_macros_rs::epics_test]
async fn a_type_an_unowned_rpc_defined_is_known() {
    let (_server, _later, mut client, _later_sid, open_sid) = serve().await;
    let argument = define(7, &request_for("value"));
    client
        .write(&op_message(Command::Rpc, open_sid, 99, 0, &argument))
        .await;
    client
        .write(&op_message(Command::Get, open_sid, 11, INIT, &refer(7)))
        .await;
    let reply = client.next_reply(Command::Get).await;
    assert_eq!(reply.ioid, 11);
    assert!(reply.status.is_success(), "{:?}", reply.status);
}

/// A request the server cannot decode ends the circuit when it arrives, open
/// PV or not: nothing sent after it is answered.
#[epics_macros_rs::epics_test]
async fn an_undecodable_request_of_a_waiting_init_ends_the_circuit() {
    let (_server, _later, mut client, later_sid, open_sid) = serve().await;
    let mut both = op_message(Command::Get, later_sid, 10, INIT, &refer(7));
    let fine = define(8, &request_for("value"));
    both.extend(op_message(Command::Get, open_sid, 11, INIT, &fine));
    client.write(&both).await;
    loop {
        match client.poll(fact_budget::FACT_BUDGET).await {
            Err(_) => break,
            Ok(Some((cmd, _))) => assert_ne!(cmd, Command::Get.code(), "the circuit went on"),
            Ok(None) => panic!("the circuit neither ended nor went on"),
        }
    }
}
