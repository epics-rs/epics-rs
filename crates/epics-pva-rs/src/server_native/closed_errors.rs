//! What a channel that its source closes while it handles an operation tells
//! the client, over every driver: a result, but an error only of a PUT or RPC
//! that the close waits for.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::server::access_security::AccessChecked;
use epics_base_rs::types::RecordName;
use parking_lot::Mutex;

use super::crossed_exec::op as op_frame;
use super::read_race::{Client, driven_by, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, RpcReply, ScalarType};
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessGate, ChannelContext, ChannelControl, ChannelSource, DynSource, MonitorStream, OpError,
};

/// Closes the channel `<op>.<outcome>` from its handler of `<op>`, which then
/// has that outcome.
struct ClosesFirst {
    close: fn(&ChannelControl),
    gate: AccessGate,
    channels: Mutex<HashMap<Vec<u8>, ChannelControl>>,
    updates: Mutex<HashMap<Vec<u8>, mpsc::Sender<PvField>>>,
}

impl ClosesFirst {
    /// Whether `name`'s handler has a result to give.
    fn close(&self, name: &[u8]) -> bool {
        (self.close)(&self.channels.lock()[name]);
        let name = std::str::from_utf8(name).unwrap();
        assert!(!name.ends_with(".panic"), "{name}: a source that panics");
        name.ends_with(".ok")
    }
}

impl ChannelSource for ClosesFirst {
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
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        (name.starts_with(b"MONITOR") || self.close(name)).then(|| nt_scalar(1.0))
    }
    async fn put_value(&self, name: &[u8], _: PvField) -> Result<(), OpError> {
        if self.close(name) {
            return Ok(());
        }
        Err(OpError::failed("no such PV"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn rpc(&self, name: &[u8], desc: FieldDesc, value: PvField) -> Result<RpcReply, OpError> {
        if self.close(name) {
            return Ok(RpcReply::Value(desc, value));
        }
        Err(OpError::failed("no such PV"))
    }
    async fn subscribe(&self, name: &[u8]) -> Option<MonitorStream<PvField>> {
        let (updates, rx) = mpsc::channel(4);
        self.updates.lock().insert(name.to_vec(), updates);
        Some(rx.into())
    }
    async fn revalidate_read(&self, name: &[u8], _: ChannelContext) -> Option<AccessChecked> {
        self.close(name);
        None
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        self.channels.lock().insert(name.to_vec(), channel.clone());
    }
}

const OPS: [(&str, Command); 5] = [
    ("GET", Command::Get),
    ("PUT", Command::Put),
    ("READBACK", Command::Put),
    ("RPC", Command::Rpc),
    ("MONITOR", Command::Monitor),
];

fn a_channel_closed_in_a_handler_tells<S>(
    serve: impl Fn(DynSource) -> (S, SocketAddr),
    close: fn(&ChannelControl),
    failed: &[&str],
) {
    let source = Arc::new(ClosesFirst {
        close,
        gate: AccessGate::open(),
        channels: Mutex::default(),
        updates: Mutex::default(),
    });
    let (_server, addr) = serve(source.clone());
    let codec = PvaCodec::new();
    let request = build_pv_request_value_only(false);
    let mut client = Client::connect(addr);
    let mut ioid = 0;
    for (op, cmd) in OPS {
        for outcome in ["ok", "error", "panic"] {
            if (op, outcome) == ("MONITOR", "ok") {
                continue;
            }
            ioid += 1;
            let pv = format!("{op}.{outcome}");
            let sid = client.create(ioid, &pv);
            client.send(&match cmd {
                Command::Get => codec.build_get_init(sid, ioid, &request),
                Command::Put => codec.build_put_init(sid, ioid, &request),
                Command::Rpc => op_frame(cmd, sid, ioid, 0x08, &[&request]),
                _ => codec.build_monitor_init(sid, ioid, &request, None),
            });
            assert_eq!(op_reply(&client.reply(cmd)), (ioid, 0x08, true), "{pv}");
            match op {
                "GET" => client.send(&codec.build_get(sid, ioid)),
                "READBACK" => client.send(&codec.build_put_get(sid, ioid)),
                "PUT" => {
                    client.send(&codec.build_put(sid, ioid, &[1, 0b10, 0, 0, 0, 0, 0, 0, 0, 0]))
                }
                "RPC" => client.send(&op_frame(cmd, sid, ioid, 0, &[&request])),
                _ => {
                    client.send(&codec.build_monitor_start(sid, ioid));
                    assert_eq!(client.reply(cmd)[4], 0x00, "{pv}: the first value");
                    source.gate.bump_acl_version();
                    source.updates.lock()[pv.as_bytes()]
                        .try_send(nt_scalar(2.0))
                        .expect("post");
                }
            }
            let mut told = client.next();
            if outcome == "ok" || failed.contains(&op) {
                assert_eq!(told.0, cmd.code(), "{pv}: the answer first");
                assert_eq!(op_reply(&told.1).2, outcome == "ok", "{pv}");
                told = client.next();
            }
            let mut closed = sid.to_le_bytes().to_vec();
            closed.extend(ioid.to_le_bytes());
            assert_eq!(told, (Command::DestroyChannel.code(), closed), "{pv}");
        }
    }
}

fn a_driver_tells_no_error_that_is_asked_again<S>(serve: impl Fn(DynSource) -> (S, SocketAddr)) {
    a_channel_closed_in_a_handler_tells(&serve, ChannelControl::close, &[]);
    let answered = ChannelControl::close_when_answered;
    a_channel_closed_in_a_handler_tells(&serve, answered, &["PUT", "RPC"]);
}

#[test]
fn the_blocking_driver_tells_no_error_that_is_asked_again() {
    a_driver_tells_no_error_that_is_asked_again(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_tells_no_error_that_is_asked_again() {
    a_driver_tells_no_error_that_is_asked_again(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_tells_no_error_that_is_asked_again() {
    a_driver_tells_no_error_that_is_asked_again(super::read_race::driven_by_tokio);
}
