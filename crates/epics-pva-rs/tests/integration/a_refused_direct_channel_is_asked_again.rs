//! A client given its server's address asks again for a channel the server
//! refused, soon enough that a PV gone for a moment costs no GET its timeout.

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::source::{ChannelSource, MonitorStream, OpError};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const PV: &str = "REFUSED:ONCE";

/// One PV, served while `present`; every lookup it denies is told to `denied`.
struct Source {
    present: Arc<AtomicBool>,
    denied: mpsc::UnboundedSender<()>,
}

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        let present = self.present.load(Ordering::SeqCst);
        if !present {
            let _ = self.denied.send(());
        }
        present
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
        s.fields
            .push(("value".into(), PvField::Scalar(ScalarValue::Double(4.5))));
        Some(PvField::Structure(s))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_get_after_the_pv_is_back_meets_its_default_timeout() {
    let present = Arc::new(AtomicBool::new(false));
    let (denied, mut denials) = mpsc::unbounded_channel();
    let source = Source {
        present: present.clone(),
        denied,
    };
    let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).expect("start");
    let addr = std::net::SocketAddr::from(([127, 0, 0, 1], server.report().tcp_port));
    let client = PvaClient::builder().server_addr(addr).build();

    tokio::select! {
        got = client.pvget(PV) => panic!("a GET of an absent PV ended: {got:?}"),
        told = tokio::time::timeout(FACT_BUDGET, denials.recv()) => {
            told.expect("the server was not asked for the channel").expect("the source is held");
        }
    }
    present.store(true, Ordering::SeqCst);

    let got = client.pvget(PV).await;
    assert!(got.is_ok(), "{got:?}");
}
