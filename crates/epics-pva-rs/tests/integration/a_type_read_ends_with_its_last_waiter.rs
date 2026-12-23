//! A source is asked for a channel's type only while a request waits for it: a
//! client that gives up while its channel stays open leaves no read behind.
#![cfg(tokio_backend)]

use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{Command, WriteExt};
use epics_pva_rs::pv_request::build_pv_request;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelSource, MonitorStream, OpError, PvaServer,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::watch;

use crate::interop_helpers_raw_client::{ORDER, RawClient, message};

struct TypedOnOpen {
    open: watch::Receiver<bool>,
    reads: watch::Sender<usize>,
}

struct Reading<'a>(&'a watch::Sender<usize>);

impl Drop for Reading<'_> {
    fn drop(&mut self) {
        self.0.send_modify(|n| *n -= 1);
    }
}

impl ChannelSource for TypedOnOpen {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        None
    }
    async fn await_introspection(&self, _: &[u8], _: ChannelContext) -> Option<FieldDesc> {
        self.reads.send_modify(|n| *n += 1);
        let _reading = Reading(&self.reads);
        let mut open = self.open.clone();
        open.wait_for(|open| *open).await.ok()?;
        Some(FieldDesc::Scalar(ScalarType::Double))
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

async fn reach(reads: &mut watch::Receiver<usize>, want: usize, when: &str) {
    if tokio::time::timeout(FACT_BUDGET, reads.wait_for(|n| *n == want))
        .await
        .is_err()
    {
        panic!("{when}: {} reads, not {want}", *reads.borrow());
    }
}

fn get_field(sid: u32, ioid: u32) -> Vec<u8> {
    let codec = PvaCodec { big_endian: false };
    codec.build_get_field(sid, ioid, "")
}

fn get_init(sid: u32, ioid: u32) -> Vec<u8> {
    let codec = PvaCodec { big_endian: false };
    codec.build_get_init(sid, ioid, &build_pv_request(false))
}

fn end(cmd: Command, sid: u32, ioid: u32) -> Vec<u8> {
    let mut body = Vec::new();
    body.put_u32(sid, ORDER);
    body.put_u32(ioid, ORDER);
    message(cmd, &body)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_type_read_ends_when_its_last_waiter_gives_up() {
    for (what, request, reply, ends) in [
        (
            "GET_FIELD cancelled",
            get_field as fn(u32, u32) -> Vec<u8>,
            Command::GetField,
            Command::CancelRequest,
        ),
        (
            "GET_FIELD destroyed",
            get_field,
            Command::GetField,
            Command::DestroyRequest,
        ),
        (
            "INIT destroyed",
            get_init,
            Command::Get,
            Command::DestroyRequest,
        ),
    ] {
        let (open, is_open) = watch::channel(false);
        let (count, mut reads) = watch::channel(0);
        let server = PvaServer::isolated(Arc::new(TypedOnOpen {
            open: is_open,
            reads: count,
        }))
        .unwrap();
        let mut c = RawClient::connect(server.tcp_addr()).await;
        let sid = c.create_channel(1, "PV").await;

        c.write(&request(sid, 1)).await;
        c.write(&request(sid, 2)).await;
        reach(&mut reads, 1, what).await;
        c.write(&end(ends, sid, 1)).await;
        c.write(&end(ends, sid, 2)).await;
        reach(&mut reads, 0, what).await;

        c.write(&request(sid, 3)).await;
        c.write(&request(sid, 4)).await;
        reach(&mut reads, 1, what).await;
        c.write(&end(ends, sid, 3)).await;
        c.write(&message(Command::Echo, b"read")).await;
        c.next(Command::Echo).await;
        open.send_replace(true);
        let answer = c.next(reply).await;
        assert_eq!(answer[..4], 4u32.to_le_bytes(), "{what}: whose answer");
    }
}
