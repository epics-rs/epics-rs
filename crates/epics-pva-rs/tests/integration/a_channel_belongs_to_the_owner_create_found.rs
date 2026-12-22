//! CREATE_CHANNEL looks the owner of a name up once: a channel that opens is
//! that owner's, which closes it, and a name nobody has at that moment is
//! refused.
#![cfg(tokio_backend)]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use epics_base_rs::types::RecordName;
use epics_pva_rs::proto::Command;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{ChannelContext, OpError};
use epics_pva_rs::server_native::{
    ChannelSource, CompositeSource, MonitorStream, PvaServer, SharedPV, SharedSource,
};

use crate::interop_helpers_raw_client::RawClient;

const PV: &str = "COMES:AND:GOES";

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

/// Has no name. Asked ahead of `pvs`, it takes [`PV`] off them at its
/// `at`th lookup.
struct Takes {
    pvs: Arc<SharedSource>,
    at: usize,
    lookups: AtomicUsize,
}

impl ChannelSource for Takes {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        false
    }
    async fn has_pv_checked(&self, _: &[u8], _: ChannelContext) -> bool {
        if self.lookups.fetch_add(1, Ordering::SeqCst) + 1 == self.at {
            self.pvs.remove(PV);
        }
        false
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        None
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::from("no such name"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

/// A server of [`PV`] that loses it at the `at`th lookup of a name.
fn served(at: usize) -> (Arc<SharedSource>, PvaServer) {
    let pvs = Arc::new(SharedSource::new());
    pvs.add(PV, mailbox());
    let takes = Takes {
        pvs: pvs.clone(),
        at,
        lookups: AtomicUsize::new(0),
    };
    let both = CompositeSource::new();
    both.add_source("takes", Arc::new(takes), -1).unwrap();
    both.add_source("pvs", pvs.clone(), 0).unwrap();
    (pvs, PvaServer::isolated(both).expect("server"))
}

#[epics_macros_rs::epics_test]
async fn a_name_gone_after_the_lookup_leaves_no_channel_without_a_pv() {
    let (pvs, server) = served(2);
    let mut client = RawClient::connect(server.tcp_addr()).await;
    client.create_channel(1, PV).await;
    pvs.remove(PV);
    pvs.add(PV, mailbox());
    pvs.remove(PV);
    client.next(Command::DestroyChannel).await;
}

#[epics_macros_rs::epics_test]
async fn a_name_gone_at_the_lookup_is_refused() {
    let (pvs, server) = served(1);
    let mut client = RawClient::connect(server.tcp_addr()).await;
    client.refused_channel(1, PV).await;
    pvs.add(PV, mailbox());
    client.create_channel(2, PV).await;
}
