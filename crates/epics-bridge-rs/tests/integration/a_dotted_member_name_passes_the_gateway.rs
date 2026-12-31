//! What a post writes in a member whose own name holds a dot reaches a client
//! of the gateway, also beside a structure whose member the same text could
//! name.
#![cfg(all(feature = "pva-gateway", tokio_backend))]

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::{Reactor, timeout};
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pv_request::PvRequestExpr;
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "DOTTED";
const INT: FieldDesc = FieldDesc::Scalar(ScalarType::Int);

fn desc<const N: usize>(members: [(&str, FieldDesc); N]) -> FieldDesc {
    let fields: Vec<_> = members.map(|(n, t)| (n.to_string(), t)).into();
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: fields.into(),
    }
}

fn val<const N: usize>(members: [(&str, PvField); N]) -> PvField {
    PvField::Structure(PvStructure {
        struct_id: String::new(),
        fields: members.map(|(n, v)| (n.to_string(), v)).into(),
    })
}

fn int(x: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(x))
}

fn client(addr: SocketAddr) -> PvaClient {
    PvaClient::builder()
        .server_addr(addr)
        .timeout(FACT_BUDGET)
        .build()
}

/// What `request` gives a client of the gateway: the first value, then one per
/// post of the member at a bit.
async fn through_the_gateway<const N: usize>(
    (desc, start): (FieldDesc, PvField),
    request: Option<&str>,
    posts: [(usize, PvField); N],
) -> Vec<PvField> {
    let pv = SharedPV::build_mailbox();
    pv.open(desc, start).expect("open");
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("server");
    let cfg = PvaGatewayConfig {
        upstream_client: Some(Arc::new(client(server.tcp_addr()))),
        server_config: PvaServerConfig::isolated(),
        ..PvaGatewayConfig::default()
    };
    let gateway = PvaGateway::start(&Reactor::current().expect("a runtime"), cfg).expect("gateway");
    let near = client(SocketAddr::from((
        [127, 0, 0, 1],
        gateway.report().tcp_port,
    )));

    let request = request.map(|r| PvRequestExpr::parse(r).expect("request"));
    let (tx, mut updates) = mpsc::unbounded_channel();
    let mask = MonitorEventMask::default();
    let monitor = near.pvmonitor_events(PV, request.as_ref(), mask, move |event| {
        if let MonitorEvent::Data { value, .. } = event {
            let _ = tx.send(value);
        }
    });
    let ops = async {
        let mut seen = vec![updates.recv().await.expect("first")];
        for (bit, value) in posts {
            let mut marks = BitSet::new();
            marks.set(bit);
            pv.post_delta(&marks, &value).expect("post");
            seen.push(updates.recv().await.expect("update"));
        }
        seen
    };
    timeout(FACT_BUDGET, async {
        tokio::select! {
            end = monitor => panic!("the monitor ended: {end:?}"),
            seen = ops => seen,
        }
    })
    .await
    .expect("an update came")
}

fn table() -> (FieldDesc, PvField) {
    let value = desc([("X:Y.VAL", INT), ("n", INT)]);
    (desc([("value", value), ("k", INT)]), rows(1, 2, 3))
}

fn rows(xy: i32, n: i32, k: i32) -> PvField {
    let value = val([("X:Y.VAL", int(xy)), ("n", int(n))]);
    val([("value", value), ("k", int(k))])
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_post_of_it_reaches_a_client() {
    for request in [None, Some("field(value)")] {
        // A member the request leaves out is given as nothing.
        let k = request.map_or(3, |_| 0);
        let seen = through_the_gateway(table(), request, [(2, rows(7, 8, 9))]).await;
        assert_eq!(seen, [rows(1, 2, k), rows(7, 2, k)], "{request:?}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_post_beside_its_other_spelling_gives_the_one_posted() {
    let a = desc([("b", INT)]);
    let both = desc([("s", desc([("a.b", INT), ("a", a)])), ("c", INT)]);
    let value = |dotted, nested| {
        let a = val([("b", int(nested))]);
        let s = val([("a.b", int(dotted)), ("a", a)]);
        val([("s", s), ("c", int(0))])
    };
    for request in [None, Some("field(s)")] {
        let posts = [(2, value(7, 0)), (4, value(0, 8))];
        let start = (both.clone(), value(1, 2));
        let seen = through_the_gateway(start, request, posts).await;
        let want = [value(1, 2), value(7, 2), value(7, 8)];
        assert_eq!(seen, want, "{request:?}");
    }
}
