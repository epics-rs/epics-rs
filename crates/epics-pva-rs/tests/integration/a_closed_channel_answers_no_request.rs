//! A channel its source closes while it is asked about an INIT or a GET_FIELD
//! gets a DESTROY_CHANNEL and no answer. pvxs's client asks again on the next
//! channel after a disconnect (`clientget.cpp`, `clientmon.cpp` and
//! `clientintrospect.cpp:102-109`), and takes an error for good.
#![cfg(tokio_backend)]

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::server::access_security::AccessChecked;
use epics_base_rs::types::RecordName;
use epics_pva_rs::codec::PvaCodec;
use epics_pva_rs::proto::{Command, WriteExt};
use epics_pva_rs::pv_request::{build_pv_request, build_pv_request_fields};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelControl, ChannelSource, MonitorStream, OpError, PutSink, PvaServer,
};
use fact_budget::FACT_BUDGET;

use crate::interop_helpers_raw_client::{ORDER, RawClient, message};

/// Closed as its type is read, which it gives.
const TYPED: &str = "TYPED";
/// Closed as its type is read, which it has no more.
const UNTYPED: &str = "UNTYPED";
/// Closed as a PUT opens on it.
const OPENS: &str = "OPENS";
/// Closed as a PUT opens on it, which it refuses.
const REFUSES: &str = "REFUSES";

fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

#[derive(Default)]
struct ClosesWhenAsked(Mutex<HashMap<Vec<u8>, ChannelControl>>);

impl ClosesWhenAsked {
    fn close(&self, name: &[u8]) {
        self.0.lock().unwrap()[name].close();
    }
}

impl ChannelSource for ClosesWhenAsked {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        if [TYPED, UNTYPED].iter().any(|pv| pv.as_bytes() == name) {
            self.close(name);
        }
        (name != UNTYPED.as_bytes()).then(desc)
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.set("value", PvField::Scalar(ScalarValue::Double(1.0)));
        Some(PvField::Structure(s))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn open_put(
        &self,
        checked: AccessChecked,
        _: Arc<FieldDesc>,
        _: ChannelContext,
    ) -> Result<Option<Box<dyn PutSink>>, OpError> {
        self.close(checked.pv_name().as_bytes());
        if checked.pv_name() == REFUSES {
            return Err(OpError::failed("no such name"));
        }
        Ok(None)
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        let mut channels = self.0.lock().unwrap();
        channels.insert(name.to_vec(), channel.clone());
    }
}

#[epics_macros_rs::epics_test]
async fn a_channel_closed_under_a_request_is_destroyed_and_nothing_else() {
    let server = PvaServer::isolated(Arc::new(ClosesWhenAsked::default())).expect("server");
    let mut client = RawClient::connect(server.tcp_addr()).await;
    let codec = PvaCodec { big_endian: false };
    let whole = build_pv_request(false);
    let nothing = build_pv_request_fields(&["absent"], false);
    let get_field = |sid: u32, ioid: u32| {
        let mut p = Vec::new();
        p.put_u32(sid, ORDER);
        p.put_u32(ioid, ORDER);
        p.push(0);
        message(Command::GetField, &p)
    };
    type Ask<'a> = &'a dyn Fn(u32, u32) -> Vec<u8>;
    let cases: [(&str, &str, Ask); 9] = [
        (TYPED, "GET", &|s, i| codec.build_get_init(s, i, &whole)),
        (TYPED, "GET of no field", &|s, i| {
            codec.build_get_init(s, i, &nothing)
        }),
        (UNTYPED, "GET", &|s, i| codec.build_get_init(s, i, &whole)),
        (OPENS, "PUT", &|s, i| codec.build_put_init(s, i, &whole)),
        (REFUSES, "PUT", &|s, i| codec.build_put_init(s, i, &whole)),
        (TYPED, "MONITOR of no field", &|s, i| {
            codec.build_monitor_init(s, i, &nothing, None)
        }),
        (UNTYPED, "MONITOR", &|s, i| {
            codec.build_monitor_init(s, i, &whole, None)
        }),
        (TYPED, "GET_FIELD", &get_field),
        (UNTYPED, "GET_FIELD", &get_field),
    ];
    for (id, (pv, what, ask)) in (1..).zip(cases) {
        let sid = client.create_channel(id, pv).await;
        client.write(&ask(sid, id)).await;
        let (cmd, _) = client
            .poll(FACT_BUDGET)
            .await
            .expect("an open circuit")
            .expect("a message");
        assert_eq!(cmd, Command::DestroyChannel.code(), "{what} on {pv}");
    }
}
