//! A client that sends its requests at once reads their replies in the order
//! of the requests, over every driver.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::types::RecordName;

use super::crossed_exec::op;
use super::read_race::{Client, driven_by, nt_scalar, op_reply};
use crate::codec::PvaCodec;
use crate::proto::Command;
use crate::pv_request::build_pv_request_value_only;
use crate::pvdata::{FieldDesc, PvField, ScalarType};
use crate::server_native::driver::DriverKind;
use crate::server_native::source::{
    AccessChecked, ChannelContext, ChannelSource, DynSource, MonitorStream, OpError, PutSink,
};

/// Opens a PUT and reads its value under a tokio lock nobody else holds.
#[derive(Default)]
struct Locked(tokio::sync::Mutex<f64>);

impl ChannelSource for Locked {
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
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(nt_scalar(*self.0.lock().await))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn open_put(
        &self,
        _: AccessChecked,
        _: Arc<FieldDesc>,
        _: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        drop(self.0.lock().await);
        Ok(None)
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

fn a_burst_is_answered_in_its_order<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
    const OPS: u32 = 1000;
    let (_server, addr) = serve(Arc::new(Locked::default()));
    let mut client = Client::connect(addr);
    let sid = client.create(2, "dut");
    let (codec, req) = (PvaCodec::new(), build_pv_request_value_only(false));
    let init = |ioid: u32| {
        if ioid.is_multiple_of(2) {
            codec.build_get_init(sid, ioid, &req)
        } else {
            codec.build_put_init(sid, ioid, &req)
        }
    };
    let read = |ioid: u32| {
        if ioid.is_multiple_of(2) {
            codec.build_get(sid, ioid)
        } else {
            op(Command::Put, sid, ioid, 0x40, &[])
        }
    };
    let mut ioids_answering = |frames: Vec<u8>| -> Vec<u32> {
        client.send(&frames);
        (1..=OPS).map(|_| op_reply(&client.next().1).0).collect()
    };
    let expected: Vec<u32> = (1..=OPS).collect();
    assert_eq!(
        ioids_answering((1..=OPS).flat_map(init).collect()),
        expected
    );
    for round in 1..=20 {
        let burst = (1..=OPS).flat_map(read).collect();
        assert_eq!(ioids_answering(burst), expected, "round {round}");
    }
}

#[test]
fn the_blocking_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(driven_by(DriverKind::Blocking));
}

#[cfg(unix)]
#[test]
fn the_reactor_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(driven_by(DriverKind::Reactor));
}

#[cfg(tokio_backend)]
#[test]
fn the_tokio_driver_answers_a_burst_in_its_order() {
    a_burst_is_answered_in_its_order(super::read_race::driven_by_tokio);
}
