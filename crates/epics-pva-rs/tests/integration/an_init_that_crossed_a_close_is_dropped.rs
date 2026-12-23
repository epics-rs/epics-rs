//! An INIT a client sent before it read the DESTROY_CHANNEL of its channel
//! costs it that channel only, not the others on its circuit. pvxs finds the
//! channel it closed in `chanBySID` until the client destroys it
//! (`serverchan.cpp:138-160,395`), and resets the circuit for a SID it never
//! gave (`serverget.cpp:378-384`).
#![cfg(tokio_backend)]

use std::sync::Arc;

use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

use crate::interop_helpers_raw_client::{INIT, RawClient, define, op_message, refer, request_for};

fn mailbox() -> SharedPV {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut value = PvStructure::new("epics:nt/NTScalar:1.0");
    value.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
    let pv = SharedPV::build_mailbox();
    pv.open(desc, PvField::Structure(value)).expect("open");
    pv
}

#[epics_macros_rs::epics_test]
async fn an_init_on_a_channel_the_server_closed_costs_no_other() {
    let source = Arc::new(SharedSource::new());
    source.add("STAYS", mailbox());
    let server = PvaServer::isolated(source.clone()).expect("server");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let stays = client.create_channel(1, "STAYS").await;
    let cases = [Command::Get, Command::Put, Command::Monitor, Command::Rpc];
    for (id, cmd) in (2..).zip(cases) {
        source.add("GOES", mailbox());
        let goes = client.create_channel(id, "GOES").await;
        source.remove("GOES");
        client.next(Command::DestroyChannel).await;
        let request = define(id as u16, &request_for("value"));
        client
            .write(&op_message(cmd, goes, id, INIT, &request))
            .await;
        // The type the dropped INIT defined is the circuit's all the same.
        client
            .write(&op_message(
                Command::Get,
                stays,
                100 + id,
                INIT,
                &refer(id as u16),
            ))
            .await;
        let (got, body) = client
            .poll(FACT_BUDGET)
            .await
            .unwrap_or_else(|e| panic!("{cmd:?} on a closed channel ended the circuit: {e}"))
            .expect("a reply");
        assert_eq!(got, Command::Get.code(), "after {cmd:?}");
        assert_eq!(body[..4], (100 + id).to_le_bytes(), "after {cmd:?}");
        assert_eq!(body[5], 0xFF, "after {cmd:?}");
    }
}

#[epics_macros_rs::epics_test]
async fn an_init_on_a_sid_never_given_ends_the_circuit() {
    let source = Arc::new(SharedSource::new());
    source.add("STAYS", mailbox());
    let server = PvaServer::isolated(source).expect("server");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let stays = client.create_channel(1, "STAYS").await;
    let request = define(7, &request_for("value"));
    client
        .write(&op_message(Command::Get, stays + 1, 9, INIT, &request))
        .await;
    client
        .poll(FACT_BUDGET)
        .await
        .expect_err("a SID the server never gave");
}
