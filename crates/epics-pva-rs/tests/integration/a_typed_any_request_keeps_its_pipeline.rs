//! A monitor whose request comes as an `any` declaring its type pipelines as
//! the bare request does: the server sends nothing past the window until the
//! client acknowledges it.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, ScalarType, ScalarValue, VariantValue,
};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const POSTS: usize = 20;

fn value(v: usize) -> PvField {
    let mut s = PvStructure::new("epics:nt/NTScalar:1.0");
    s.set("value", PvField::Scalar(ScalarValue::Double(v as f64)));
    PvField::Structure(s)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_typed_any_request_keeps_its_pipeline() {
    let desc = FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    };
    let bare = PvRequestExpr::parse("record[pipeline=true,queueSize=4]field(value)")
        .expect("the request parses")
        .to_pv_field();
    let typed = PvField::Variant(Box::new(VariantValue {
        desc: Some(bare.descriptor()),
        value: bare.clone(),
    }));
    for (form, request) in [("bare", bare), ("typed", typed)] {
        let pv = SharedPV::build_readonly();
        pv.open(desc.clone(), value(0)).expect("open");
        let source = SharedSource::new();
        source.add("PIPE", pv.clone());
        let server = PvaServer::isolated(Arc::new(source)).expect("isolated server");
        let client = PvaClient::builder()
            .server_addr(server.tcp_addr())
            .timeout(FACT_BUDGET)
            .build();
        let (delivered, mut updates) = mpsc::unbounded_channel();
        let _monitor = client
            .pvmonitor_raw_frames_handle_with_request(
                "PIPE",
                request,
                move |_, _, _| {
                    let _ = delivered.send(());
                },
                |_| {},
            )
            .await
            .expect("subscribe");
        for sent in 0..=POSTS {
            if sent > 0 {
                pv.try_post_checked(value(sent)).expect("post");
            }
            tokio::time::timeout(FACT_BUDGET, updates.recv())
                .await
                .unwrap_or_else(|_| panic!("{form}: update {sent} never came"))
                .expect("the subscription is alive");
        }
    }
}
