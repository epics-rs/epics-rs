//! What a request must ask its source first, the channel's type or a
//! monitor's own checks, is asked off the connection's read loop: the
//! channel's requests wait for it in order, and every other channel on the
//! connection is served meanwhile.
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use epics_base_rs::types::RecordName;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::encode::encode_type_desc;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarValue};
use epics_pva_rs::server_native::source::{AccessChecked, ChannelContext, ChannelControl, OpError};
use epics_pva_rs::server_native::{
    ChannelSource, MonitorStream, PvaServer, PvaServerConfig, SharedPV, SharedSource,
};
use tokio::sync::Semaphore;

use crate::interop_helpers_raw_client::{
    INIT, ORDER, RawClient, define, message, op_message, request_for,
};

/// Has its type at once.
const READY: &str = "WAIT:READY";
/// Has its type when the test opens the gate, and none before a client
/// attaches.
const TYPE: &str = "WAIT:TYPE";
/// Has no type, which it says when the test opens the gate.
const NO_TYPE: &str = "WAIT:NO_TYPE";
/// Answers for a monitor's watermarks when the test opens the gate.
const WATERMARKS: &str = "WAIT:WATERMARKS";
/// Checks a monitor's pvRequest when the test opens the gate.
const CHECK: &str = "WAIT:CHECK";
/// [`CHECK`], and refuses it.
const REFUSE: &str = "WAIT:REFUSE";

fn nt(value: ScalarValue) -> (FieldDesc, PvField) {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(value.scalar_type()))].into(),
    };
    let mut nt = PvStructure::new("epics:nt/NTScalar:1.0");
    nt.fields.push(("value".into(), PvField::Scalar(value)));
    (desc, PvField::Structure(nt))
}

struct Waiting {
    gate: Semaphore,
    attached: AtomicBool,
    described: AtomicUsize,
}

impl Waiting {
    async fn pass(&self) {
        let _open = self.gate.acquire().await.expect("the gate");
    }
}

struct Source(Arc<Waiting>);

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<RecordName> {
        [READY, TYPE, NO_TYPE, WATERMARKS, CHECK, REFUSE]
            .map(Into::into)
            .into()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.list_pvs().iter().any(|n| n.as_bytes() == name)
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        let desc = nt(ScalarValue::Double(1.0)).0;
        let waits = name == TYPE.as_bytes() || name == NO_TYPE.as_bytes();
        if !waits {
            return Some(desc);
        }
        if !self.0.attached.load(Ordering::SeqCst) {
            return None;
        }
        self.0.described.fetch_add(1, Ordering::SeqCst);
        self.0.pass().await;
        (name == TYPE.as_bytes()).then_some(desc)
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, _: &ChannelControl) {
        if name == TYPE.as_bytes() || name == NO_TYPE.as_bytes() {
            self.0.attached.store(true, Ordering::SeqCst);
        }
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt(ScalarValue::Double(1.0)).1)
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn monitor_watermarks(&self, name: &[u8]) -> Option<(usize, usize)> {
        if name == WATERMARKS.as_bytes() {
            self.0.pass().await;
        }
        None
    }
    async fn check_monitor_request(
        &self,
        checked: &AccessChecked,
        _: &ChannelContext,
    ) -> Result<(), OpError> {
        let name = checked.pv_name();
        if name == CHECK.as_bytes() || name == REFUSE.as_bytes() {
            self.0.pass().await;
        }
        if name == REFUSE.as_bytes() {
            return Err(OpError::failed("not this one"));
        }
        Ok(())
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        let (tx, rx) = epics_base_rs::runtime::sync::mpsc::channel(1);
        tx.send(nt(ScalarValue::Double(1.0)).1).await.expect("room");
        // The stream stays open for the test's life.
        std::mem::forget(tx);
        Some(rx.into())
    }
}

/// A client with a channel to [`READY`] and one to `pv`, and the gate `pv`
/// waits at.
async fn serve(pv: &str) -> (PvaServer, Arc<Waiting>, RawClient, u32, u32) {
    let waiting = Arc::new(Waiting {
        gate: Semaphore::new(0),
        attached: AtomicBool::new(false),
        described: AtomicUsize::new(0),
    });
    let server = PvaServer::start(
        Arc::new(Source(waiting.clone())),
        PvaServerConfig::isolated(),
    )
    .expect("start");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let ready = client.create_channel(1, READY).await;
    let waits = client.create_channel(2, pv).await;
    (server, waiting, client, ready, waits)
}

fn init(cmd: Command, sid: u32, ioid: u32) -> Vec<u8> {
    op_message(cmd, sid, ioid, INIT, &define(7, &request_for("value")))
}

/// `sid` and `ioid`, the start of a GET_FIELD and all of a DESTROY_REQUEST
/// or a CANCEL_REQUEST.
fn ids(sid: u32, ioid: u32) -> Vec<u8> {
    [sid.to_le_bytes(), ioid.to_le_bytes()].concat()
}

fn get_field(sid: u32, ioid: u32) -> Vec<u8> {
    let mut body = ids(sid, ioid);
    body.push(0);
    message(Command::GetField, &body)
}

/// A GET on [`READY`] under `ioid`, answered: everything sent before it has
/// reached the server, and none of it was answered.
async fn served(client: &mut RawClient, ready: u32, ioid: u32) {
    client.write(&init(Command::Get, ready, ioid)).await;
    let (cmd, reply) = next_op(client).await;
    assert_eq!((cmd, reply), (Command::Get.code(), ioid));
}

/// The command and `ioid` of the next op reply.
async fn next_op(client: &mut RawClient) -> (u8, u32) {
    let (cmd, payload) = client
        .poll(fact_budget::FACT_BUDGET)
        .await
        .expect("the circuit is up")
        .expect("a reply from the server");
    let ioid = payload[..4].try_into().expect("an ioid");
    (cmd, u32::from_le_bytes(ioid))
}

/// GET, PUT, MONITOR and GET_FIELD wait for one describe of their channel,
/// and are answered in the order they were sent.
#[epics_macros_rs::epics_test]
async fn a_channels_requests_wait_for_its_type_in_order() {
    let (_server, waiting, mut client, ready, sid) = serve(TYPE).await;
    client.write(&init(Command::Put, sid, 10)).await;
    client.write(&get_field(sid, 11)).await;
    client.write(&init(Command::Monitor, sid, 12)).await;
    client.write(&init(Command::Get, sid, 13)).await;
    served(&mut client, ready, 20).await;

    waiting.gate.add_permits(1);
    for want in [
        (Command::Put, 10),
        (Command::GetField, 11),
        (Command::Monitor, 12),
        (Command::Get, 13),
    ] {
        assert_eq!(next_op(&mut client).await, (want.0.code(), want.1));
    }
    assert_eq!(waiting.described.load(Ordering::SeqCst), 1);

    // The type is the channel's now.
    client.write(&init(Command::Get, sid, 14)).await;
    assert_eq!(client.next_reply(Command::Get).await.ioid, 14);
    assert_eq!(waiting.described.load(Ordering::SeqCst), 1);
}

#[epics_macros_rs::epics_test]
async fn a_channel_without_a_type_refuses_what_waited() {
    let (_server, waiting, mut client, ready, sid) = serve(NO_TYPE).await;
    client.write(&init(Command::Get, sid, 10)).await;
    client.write(&init(Command::Monitor, sid, 11)).await;
    served(&mut client, ready, 20).await;

    waiting.gate.add_permits(1);
    let reply = client.next_reply(Command::Get).await;
    assert_eq!((reply.ioid, reply.status.is_success()), (10, false));
    let reply = client.next_reply(Command::Monitor).await;
    assert_eq!((reply.ioid, reply.status.is_success()), (11, false));
}

/// Ending the request that started the describe leaves the ones behind it
/// waiting, and frees its `ioid`.
#[epics_macros_rs::epics_test]
async fn a_request_ended_while_waiting_ends_alone() {
    let (_server, waiting, mut client, ready, sid) = serve(TYPE).await;
    client.write(&init(Command::Get, sid, 10)).await;
    client.write(&get_field(sid, 11)).await;
    client.write(&init(Command::Get, sid, 12)).await;
    client
        .write(&message(Command::DestroyRequest, &ids(sid, 10)))
        .await;
    client
        .write(&message(Command::CancelRequest, &ids(sid, 11)))
        .await;
    served(&mut client, ready, 20).await;
    client.write(&init(Command::Get, sid, 10)).await;
    served(&mut client, ready, 21).await;

    waiting.gate.add_permits(1);
    assert_eq!(client.next_reply(Command::Get).await.ioid, 12);
    assert_eq!(client.next_reply(Command::Get).await.ioid, 10);
    assert_eq!(waiting.described.load(Ordering::SeqCst), 1);
    client.write(&get_field(sid, 11)).await;
    assert_eq!(
        next_op(&mut client).await,
        (Command::GetField.code(), 11),
        "the cancelled one was never answered"
    );
}

async fn a_monitor_waits_alone(pv: &str) -> bool {
    let (_server, waiting, mut client, ready, sid) = serve(pv).await;
    client.write(&init(Command::Monitor, sid, 10)).await;
    served(&mut client, ready, 20).await;
    client.write(&init(Command::Get, sid, 11)).await;
    assert_eq!(client.next_reply(Command::Get).await.ioid, 11);

    waiting.gate.add_permits(1);
    let reply = client.next_reply(Command::Monitor).await;
    assert_eq!((reply.ioid, reply.subcmd), (10, INIT));
    reply.status.is_success()
}

#[epics_macros_rs::epics_test]
async fn a_monitor_waits_alone_for_its_watermarks() {
    assert!(a_monitor_waits_alone(WATERMARKS).await);
}

#[epics_macros_rs::epics_test]
async fn a_monitor_waits_alone_for_its_check() {
    assert!(a_monitor_waits_alone(CHECK).await);
}

#[epics_macros_rs::epics_test]
async fn a_monitor_waits_alone_for_its_refusal() {
    assert!(!a_monitor_waits_alone(REFUSE).await);
}

/// Serves `pv`, and opens it again with another type once a client's
/// CREATE_CHANNEL has found it and before the channel exists.
struct Reopening {
    pvs: SharedSource,
    pv: SharedPV,
}

impl ChannelSource for Reopening {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.pvs.list_pvs()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.pvs.has_pv(name).await
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        self.pvs.get_introspection(name).await
    }
    async fn channel_report_info(&self, _: &[u8], _: ChannelContext) -> Option<String> {
        self.pv.close();
        let (desc, value) = nt(ScalarValue::Int(2));
        self.pv.open(desc, value).expect("open again");
        None
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pvs.get_value(name).await
    }
    async fn put_value(&self, name: &[u8], value: PvField) -> Result<(), OpError> {
        self.pvs.put_value(name, value).await
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        self.pvs.subscribe(name).await
    }
}

#[epics_macros_rs::epics_test]
async fn a_pv_reopened_while_its_channel_is_created_serves_its_new_type() {
    let pv = SharedPV::build_mailbox();
    let (desc, value) = nt(ScalarValue::Double(1.0));
    pv.open(desc, value).expect("open");
    let pvs = SharedSource::new();
    pvs.add(READY, pv.clone());
    let source = Arc::new(Reopening { pvs, pv });
    let server = PvaServer::start(source, PvaServerConfig::isolated()).expect("start");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let sid = client.create_channel(1, READY).await;

    client.write(&get_field(sid, 10)).await;
    let reply = client.next(Command::GetField).await;
    let mut new_type = Vec::new();
    encode_type_desc(&nt(ScalarValue::Int(2)).0, ORDER, &mut new_type);
    assert!(reply.ends_with(&new_type), "{reply:02x?}");
}
