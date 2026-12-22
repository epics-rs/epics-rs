//! The access gate looks a name's security group up by a function of the
//! source's own. One that panics fails the operation that asked, with an
//! error the client sees, and the connection goes on.
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::server::access_security::{AsgAslResolver, new_acf_cell, parse_acf};
use epics_base_rs::types::RecordName;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{AccessGate, OpError};
use epics_pva_rs::server_native::{ChannelSource, MonitorStream, PvaServer, PvaServerConfig};

use crate::interop_helpers_raw_client::{INIT, RawClient, define, op_message, refer, request_for};

const PV: &str = "GATED";
const GET: u8 = 0x40;

struct Gated {
    gate: AccessGate,
    panics: Arc<AtomicBool>,
}

impl Gated {
    fn new() -> Self {
        let acf = parse_acf("ASG(DEFAULT) { RULE(1, WRITE) }").expect("an ACF");
        let panics = Arc::new(AtomicBool::new(false));
        let armed = panics.clone();
        let group: AsgAslResolver = Arc::new(move |_| {
            assert!(!armed.load(Ordering::SeqCst), "no group for this name");
            Box::pin(async { ("DEFAULT".to_string(), 0u8) })
        });
        Self {
            gate: AccessGate::required(new_acf_cell(Some(acf)), group),
            panics,
        }
    }

    /// Changes the policy too, so that no check is answered from the last.
    fn panic_on_check(&self, panics: bool) {
        self.panics.store(panics, Ordering::SeqCst);
        self.gate.bump_acl_version();
    }
}

impl ChannelSource for Gated {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let mut nt = PvStructure::new("epics:nt/NTScalar:1.0");
        nt.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
        Some(PvField::Structure(nt))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

#[epics_macros_rs::epics_test]
async fn an_op_whose_access_check_panics_is_answered_with_an_error() {
    let source = Arc::new(Gated::new());
    let server = PvaServer::start(source.clone(), PvaServerConfig::isolated()).expect("start");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let sid = client.create_channel(1, PV).await;

    // The value's bit and the value, for the PUT; no argument, for the RPC.
    let put = [&[1u8, 0b10][..], &2.0f64.to_le_bytes()].concat();
    let ops = [
        (Command::Get, 10, GET, Vec::new(), "GET"),
        (Command::Put, 11, 0, put, "PUT"),
        (Command::Put, 12, GET, Vec::new(), "PUT readback"),
        (Command::Rpc, 13, 0, vec![0xFF], "RPC"),
    ];
    let mut request = define(7, &request_for("value"));
    for (cmd, ioid, ..) in &ops {
        client
            .write(&op_message(*cmd, sid, *ioid, INIT, &request))
            .await;
        let reply = client.next_reply(*cmd).await;
        assert!(reply.status.is_success(), "{:?}", reply.status);
        request = refer(7);
    }

    source.panic_on_check(true);
    let refused = |status: &epics_pva_rs::proto::Status| {
        assert!(
            !status.is_success() && format!("{status:?}").contains("source handler panicked"),
            "{status:?}"
        )
    };
    for (cmd, ioid, subcmd, body, what) in &ops {
        println!("{what}");
        client
            .write(&op_message(*cmd, sid, *ioid, *subcmd, body))
            .await;
        let reply = client.next_reply(*cmd).await;
        assert_eq!(reply.ioid, *ioid);
        refused(&reply.status);
    }
    for (cmd, ioid) in [(Command::Put, 20), (Command::Monitor, 21)] {
        client
            .write(&op_message(cmd, sid, ioid, INIT, &request))
            .await;
        refused(&client.next_reply(cmd).await.status);
    }

    source.panic_on_check(false);
    client
        .write(&op_message(Command::Get, sid, 10, GET, &[]))
        .await;
    let reply = client.next_reply(Command::Get).await;
    assert_eq!(reply.ioid, 10);
    assert!(reply.status.is_success(), "{:?}", reply.status);
}
