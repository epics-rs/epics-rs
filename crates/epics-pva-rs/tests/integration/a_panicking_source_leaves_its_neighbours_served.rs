//! A source that panics when it is asked something gives no answer: it claims
//! no name, opens no channel and describes none. The sources beside it, the
//! connection and the server's own threads go on.
#![cfg(tokio_backend)]

use std::net::Ipv4Addr;
use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::decode::{decode_search_response, try_parse_frame};
use epics_pva_rs::proto::{Command, ReadExt, Status, WriteExt, encode_string_into};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{ChannelContext, OpError};
use epics_pva_rs::server_native::{
    ChannelSource, CompositeSource, DynSource, MonitorStream, PvaServer, PvaServerConfig,
    SearchContext, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;
use tokio::net::UdpSocket;

use crate::interop_helpers_raw_client::{
    INIT, ORDER, RawClient, define, message, op_message, request_for,
};

const HEALTHY: &str = "PANIC:HEALTHY";
const BROKEN: &str = "PANIC:BROKEN";

fn nt() -> (FieldDesc, PvField) {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let mut nt = PvStructure::new("epics:nt/NTScalar:1.0");
    nt.fields
        .push(("value".into(), PvField::Scalar(ScalarValue::Double(1.0))));
    (desc, PvField::Structure(nt))
}

/// Has [`BROKEN`], and panics in what it is asked about its names if
/// `lookup`, about a channel's type or label if not.
struct Broken {
    lookup: bool,
}

impl Broken {
    fn lookup(&self) {
        assert!(!self.lookup, "the source's own fault");
    }
}

impl ChannelSource for Broken {
    fn list_pvs(&self) -> Vec<RecordName> {
        self.lookup();
        vec![BROKEN.into()]
    }
    fn beacon_change(&self) -> u64 {
        self.lookup();
        0
    }
    fn claims(&self, name: &[u8], _: &SearchContext<'_>) -> bool {
        self.lookup();
        name == BROKEN.as_bytes()
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        self.lookup();
        name == BROKEN.as_bytes()
    }
    // Not an `async fn`: its panic is in the call, before there is a future.
    fn has_pv_checked(
        &self,
        name: &[u8],
        _: ChannelContext,
    ) -> impl std::future::Future<Output = bool> + Send {
        self.lookup();
        std::future::ready(name == BROKEN.as_bytes())
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        panic!("no type for this name")
    }
    async fn channel_report_info(&self, _: &[u8], _: ChannelContext) -> Option<String> {
        panic!("no label for this name")
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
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

/// `broken`, asked before the source that has [`HEALTHY`].
fn beside(broken: Broken) -> Arc<CompositeSource> {
    let pv = SharedPV::new();
    let (desc, value) = nt();
    pv.open(desc, value).expect("open");
    let healthy = SharedSource::new();
    healthy.add(HEALTHY, pv);
    let both = CompositeSource::new();
    both.add_source("broken", Arc::new(broken), -1).unwrap();
    both.add_source("healthy", Arc::new(healthy), 0).unwrap();
    both
}

/// A SEARCH for [`BROKEN`] as channel 1 and [`HEALTHY`] as channel 2.
fn search(seq: u32, reply_port: u16) -> Vec<u8> {
    let mut p = Vec::new();
    p.put_u32(seq, ORDER);
    p.extend_from_slice(&[0; 4 + 16]);
    p.put_u16(reply_port, ORDER);
    p.put_u8(1);
    encode_string_into("tcp", ORDER, &mut p);
    p.put_u16(2, ORDER);
    for (cid, name) in [(1, BROKEN), (2, HEALTHY)] {
        p.put_u32(cid, ORDER);
        encode_string_into(name, ORDER, &mut p);
    }
    message(Command::Search, &p)
}

/// The search a reply is to and the channels it found.
fn found(frame: &[u8]) -> (u32, Vec<u32>) {
    let (frame, _) = try_parse_frame(frame).unwrap().unwrap();
    let reply = decode_search_response(&frame).unwrap();
    assert!(reply.found);
    (reply.seq, reply.cids)
}

/// CREATE_CHANNEL `pv`, refused.
async fn refused(client: &mut RawClient, cid: u32, pv: &str) {
    let mut p = Vec::new();
    p.put_u16(1, ORDER);
    p.put_u32(cid, ORDER);
    encode_string_into(pv, ORDER, &mut p);
    client.write(&message(Command::CreateChannel, &p)).await;
    let reply = client.next(Command::CreateChannel).await;
    let mut cur = std::io::Cursor::new(&reply[..]);
    assert_eq!(cur.get_u32(ORDER).unwrap(), cid);
    cur.get_u32(ORDER).unwrap();
    let status = Status::decode(&mut cur, ORDER).unwrap();
    assert!(!status.is_success(), "{status:?}");
}

/// GET INIT on `sid`; whether it succeeded.
async fn opens(client: &mut RawClient, sid: u32, ioid: u32) -> bool {
    let request = define(7, &request_for("value"));
    client
        .write(&op_message(Command::Get, sid, ioid, INIT, &request))
        .await;
    let reply = client.next_reply(Command::Get).await;
    assert_eq!(reply.ioid, ioid);
    reply.status.is_success()
}

#[epics_macros_rs::epics_test]
async fn a_source_that_panics_on_every_name_hides_no_other() {
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).await.unwrap();
    let here = udp.local_addr().unwrap();
    let sources = beside(Broken { lookup: true });
    let server = PvaServer::start(
        sources.clone(),
        PvaServerConfig {
            beacon_destinations: vec![here.into()],
            ..PvaServerConfig::isolated()
        },
    )
    .expect("start");

    let responder = (Ipv4Addr::LOCALHOST, server.report().udp_port);
    let mut buf = [0; 2048];
    let (mut beacon, mut answered) = (false, Vec::new());
    for seq in [1, 2] {
        let frame = search(seq, here.port());
        udp.send_to(&frame, responder).await.unwrap();
    }
    while !beacon || answered.len() < 2 {
        let got = tokio::time::timeout(FACT_BUDGET, udp.recv(&mut buf)).await;
        let frame = &buf[..got.expect("a datagram").unwrap()];
        if frame[3] == Command::Beacon.code() {
            beacon = true;
        } else {
            answered.push(found(frame));
        }
    }
    answered.sort();
    assert_eq!(answered, [(1, vec![2]), (2, vec![2])]);

    let mut client = RawClient::connect(server.tcp_addr()).await;
    client.write(&search(3, 0)).await;
    let reply = client.next(Command::SearchResponse).await;
    let reply = found(&message(Command::SearchResponse, &reply));
    assert_eq!(reply, (3, vec![2]));

    refused(&mut client, 1, BROKEN).await;
    let sid = client.create_channel(2, HEALTHY).await;
    assert!(opens(&mut client, sid, 10).await);

    let sources: DynSource = sources;
    assert_eq!(sources.list_pvs(), [RecordName::from(HEALTHY)]);
    let shown: Vec<_> = sources
        .registry_entries()
        .expect("a registry")
        .into_iter()
        .map(|entry| entry.source.show().names)
        .collect();
    assert_eq!(shown, [vec![], vec![RecordName::from(HEALTHY)]]);
}

#[epics_macros_rs::epics_test]
async fn a_channel_whose_source_panics_describing_it_has_no_type() {
    let sources = beside(Broken { lookup: false });
    let server = PvaServer::start(sources, PvaServerConfig::isolated()).expect("start");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let healthy = client.create_channel(1, HEALTHY).await;
    let broken = client.create_channel(2, BROKEN).await;

    assert!(!opens(&mut client, broken, 10).await);
    let mut body = Vec::new();
    body.put_u32(broken, ORDER);
    body.put_u32(11, ORDER);
    encode_string_into("", ORDER, &mut body);
    client.write(&message(Command::GetField, &body)).await;
    let reply = client.next(Command::GetField).await;
    let mut cur = std::io::Cursor::new(&reply[..]);
    assert_eq!(cur.get_u32(ORDER).unwrap(), 11);
    let status = Status::decode(&mut cur, ORDER).unwrap();
    assert!(!status.is_success(), "{status:?}");

    assert!(opens(&mut client, healthy, 12).await);
}
