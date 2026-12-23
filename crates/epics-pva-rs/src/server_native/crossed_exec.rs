//! An EXEC a client sent before it read that its channel is closed, or after
//! it destroyed the op: the types its value defines are still the circuit's,
//! over every driver.

use std::future::Future;
use std::net::SocketAddr;
use std::pin::Pin;
use std::sync::Arc;

use epics_base_rs::types::RecordName;
use parking_lot::Mutex;

use super::read_race::{Client, driven_by, op_reply};
use crate::codec::PvaCodec;
use crate::proto::{BitSet, ByteOrder, Command, PvaHeader, WriteExt};
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, VariantValue};
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessChecked, AccessGate, ChannelContext, ChannelControl, ChannelSource, DynSource,
    MonitorStream, OpError, PutSink, SourceRead,
};
use crate::server_native::{SharedPV, SharedSource};

const LE: ByteOrder = ByteOrder::Little;
/// The first position under the root of a structure's `BitSet`.
const FIRST_MEMBER: &[u8] = &[1, 0b10];

fn mailbox() -> SharedPV {
    let desc = FieldDesc::Structure {
        struct_id: "any_t".into(),
        fields: vec![("value".into(), FieldDesc::Variant)].into(),
    };
    let mut value = PvStructure::new("any_t");
    let empty = VariantValue {
        desc: None,
        value: PvField::Null,
    };
    value.set("value", PvField::Variant(Box::new(empty)));
    let pv = SharedPV::build_mailbox();
    pv.open(desc, PvField::Structure(value)).expect("open");
    pv
}

pub(super) fn op(cmd: Command, sid: u32, ioid: u32, subcmd: u8, body: &[&[u8]]) -> Vec<u8> {
    let mut payload = Vec::new();
    payload.put_u32(sid, LE);
    payload.put_u32(ioid, LE);
    payload.put_u8(subcmd);
    payload.extend(body.concat());
    let mut frame = Vec::new();
    PvaHeader::application(false, LE, cmd.code(), payload.len() as u32).write_into(&mut frame);
    frame.extend(payload);
    frame
}

/// Each EXEC defines a type, the pvRequest of a GET, for the next INIT to
/// refer to.
fn an_exec_without_an_op_defines_its_types<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    let source = Arc::new(SharedSource::new());
    source.add("dut", mailbox());
    source.add("stays", mailbox());
    let (_server, addr) = serve(source.clone());
    let mut client = Client::connect(addr);
    let stays = client.create(2, "stays");
    let request = build_pv_request_value_only(false);
    let codec = PvaCodec::new();

    let mut type_id = 0u16;
    let mut defined_by = |client: &mut Client, cmd: Command, sid: u32, ioid: u32| {
        type_id += 1;
        let id = type_id.to_le_bytes();
        let marks = if cmd == Command::Put {
            FIRST_MEMBER
        } else {
            &[]
        };
        client.send(&op(cmd, sid, ioid, 0, &[marks, &[0xFD], &id, &request]));
        client.send(&op(Command::Get, stays, 99, 0x08, &[&[0xFE], &id]));
        assert_eq!(
            op_reply(&client.reply(Command::Get)),
            (99, 0x08, true),
            "after a {cmd:?} of op {ioid}"
        );
        client.send(&codec.build_destroy_request(stays, 99));
    };

    for (ioid, cmd) in [(10, Command::Put), (11, Command::Rpc)] {
        client.send(&op(cmd, stays, ioid, 0x08, &[&request]));
        assert_eq!(op_reply(&client.reply(cmd)), (ioid, 0x08, true));
        client.send(&codec.build_destroy_request(stays, ioid));
        defined_by(&mut client, cmd, stays, ioid);

        client.send(&op(cmd, client.sid, ioid, 0x08, &[&request]));
        assert_eq!(op_reply(&client.reply(cmd)), (ioid, 0x08, true));
    }
    source.remove("dut");
    client.reply(Command::DestroyChannel);
    let dut = client.sid;
    defined_by(&mut client, Command::Put, dut, 10);
    defined_by(&mut client, Command::Rpc, dut, 11);
}

#[test]
fn the_blocking_driver_reads_an_exec_without_an_op() {
    an_exec_without_an_op_defines_its_types(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_reads_an_exec_without_an_op() {
    an_exec_without_an_op_defines_its_types(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_reads_an_exec_without_an_op() {
    an_exec_without_an_op_defines_its_types(super::read_race::driven_by_tokio);
}

fn structure(fields: Vec<(&str, FieldDesc)>) -> FieldDesc {
    let fields: Vec<_> = fields.into_iter().map(|(n, d)| (n.into(), d)).collect();
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: fields.into(),
    }
}

/// Takes a PUT in another type than its channel's.
struct Retyping {
    gate: AccessGate,
    dut: Mutex<Option<ChannelControl>>,
}

struct AnySink;

type Pending<'a, T> = Pin<Box<dyn Future<Output = Result<T, OpError>> + Send + 'a>>;

impl PutSink for AnySink {
    fn desc(&self) -> Arc<FieldDesc> {
        Arc::new(structure(vec![("value", FieldDesc::Variant)]))
    }
    fn get<'a>(&'a mut self, _: AccessChecked, _: ChannelContext) -> Pending<'a, SourceRead> {
        Box::pin(async { Err(OpError::failed("no readback")) })
    }
    fn put<'a>(
        &'a mut self,
        _: AccessChecked,
        _: BitSet,
        _: &'a PvField,
        _: ChannelContext,
    ) -> Pending<'a, ()> {
        Box::pin(async { Ok(()) })
    }
}

impl ChannelSource for Retyping {
    fn access(&self) -> &AccessGate {
        &self.gate
    }
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(structure(vec![
            ("value", FieldDesc::Scalar(ScalarType::String)),
            ("extra", FieldDesc::Variant),
        ]))
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("puts go to the sink"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn open_put(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        Ok(Some(Box::new(AnySink)))
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        if name == b"dut" {
            *self.dut.lock() = Some(channel.clone());
        }
    }
}

/// Read in the channel's type, the value here is a string cut short, which
/// ends the connection.
#[test]
fn a_put_that_crossed_a_close_is_read_in_the_type_it_was_opened_with() {
    let source = Arc::new(Retyping {
        gate: AccessGate::open(),
        dut: Mutex::default(),
    });
    let (_server, addr) = driven_by(DriverKind::Blocking)(source.clone());
    let mut client = Client::connect(addr);
    let stays = client.create(2, "stays");
    let request = build_pv_request_value_only(false);
    let (dut, ioid, id) = (client.sid, 10, 1u16.to_le_bytes());

    client.send(&op(Command::Put, dut, ioid, 0x08, &[&request]));
    assert_eq!(op_reply(&client.reply(Command::Put)), (ioid, 0x08, true));
    let channel = source.dut.lock().take();
    channel.expect("dut opened").close();
    client.reply(Command::DestroyChannel);

    let value = [FIRST_MEMBER, &[0xFD], &id, &request];
    client.send(&op(Command::Put, dut, ioid, 0, &value));
    client.send(&op(Command::Get, stays, 99, 0x08, &[&[0xFE], &id]));
    assert_eq!(
        op_reply(&client.reply(Command::Get)),
        (99, 0x08, true),
        "the GET names a type the PUT defined"
    );
}
