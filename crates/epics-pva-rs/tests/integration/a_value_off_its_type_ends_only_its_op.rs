//! A value that does not convert to the type it is declared with is never
//! sent: a source's ends the op that would have carried it, with the same
//! text whichever op that is, and a client's own ends its call before the
//! server sees anything. Other channels of the connection go on.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::nt::NTScalar;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, VariantValue,
};
use epics_pva_rs::server_native::source::{
    AccessChecked, MonitorOpen, RightsChanges, SubscriptionSeed,
};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelSource, MonitorOptions, MonitorStream, MonitorUpdate, OpError,
    PvaServer, RawMonitorEvent,
};
use fact_budget::FACT_BUDGET;
use tokio::sync::watch;

const REFUSED: &str = "Unable to assign double with string in field 'value'";

fn desc() -> FieldDesc {
    NTScalar::new(ScalarType::Double).build()
}

fn holding(value: ScalarValue) -> PvField {
    let mut nt = default_value_for(&desc());
    let PvField::Structure(s) = &mut nt else {
        panic!("NTScalar is a structure");
    };
    s.set("value", PvField::Scalar(value));
    nt
}

fn abc() -> PvField {
    holding(ScalarValue::String("abc".into()))
}

fn number(v: f64) -> PvField {
    holding(ScalarValue::Double(v))
}

/// PVs of type double: `good` counts, every other one holds "abc", which
/// `update` only takes after a first value of 1.0.
struct Off {
    good: watch::Sender<f64>,
    reached: AtomicUsize,
}

impl Off {
    fn value(&self, name: &[u8]) -> PvField {
        match name {
            b"good" => number(*self.good.borrow()),
            b"update" => number(1.0),
            _ => abc(),
        }
    }

    fn seed<T>(&self, name: &[u8], updates: MonitorStream<T>) -> SubscriptionSeed<T> {
        SubscriptionSeed {
            initial: Some(self.value(name).into()),
            updates,
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }
    }
}

impl ChannelSource for Off {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.reached.fetch_add(1, Ordering::SeqCst);
        Some(self.value(name))
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn rpc(&self, name: &[u8], _: FieldDesc, _: PvField) -> Result<RpcReply, OpError> {
        self.reached.fetch_add(1, Ordering::SeqCst);
        Ok((desc(), self.value(name)).into())
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let name = checked.pv_name().as_bytes();
        let (tx, rx) = mpsc::channel(4);
        if name == b"good" {
            let mut good = self.good.subscribe();
            tokio::spawn(async move {
                while good.changed().await.is_ok() {
                    let v = number(*good.borrow_and_update());
                    if tx.send(v.into()).await.is_err() {
                        break;
                    }
                }
            });
        } else {
            tx.try_send(abc().into()).expect("post");
            tokio::spawn(async move { tx.closed().await });
        }
        Ok(Some(self.seed(name, rx.into())))
    }
    async fn subscribe_raw_seeded(
        &self,
        checked: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<RawMonitorEvent> {
        if checked.pv_name().as_bytes() != b"raw" {
            return Ok(None);
        }
        let (tx, rx) = mpsc::channel(1);
        tokio::spawn(async move { tx.closed().await });
        Ok(Some(self.seed(b"raw", rx.into())))
    }
}

/// What a monitor of `pv` hands its caller, and how it ends.
async fn monitored(client: &PvaClient, pv: &str) -> (Vec<ScalarValue>, String) {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let end = client
        .pvmonitor_events(pv, None, MonitorEventMask::default(), move |event| {
            if let MonitorEvent::Data {
                value: PvField::Structure(s),
                ..
            } = event
                && let Some(PvField::Scalar(v)) = s.get_field("value")
            {
                let _ = tx.send(v.clone());
            }
        })
        .await;
    let mut seen = Vec::new();
    while let Ok(v) = rx.try_recv() {
        seen.push(v);
    }
    (
        seen,
        end.expect_err("the monitor ends with an error").to_string(),
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_source_value_that_does_not_convert_ends_only_its_op() {
    let source = Arc::new(Off {
        good: watch::channel(0.0).0,
        reached: AtomicUsize::new(0),
    });
    let server = PvaServer::isolated(source.clone()).expect("isolated server");
    let client = server.client_config();
    let (tx, mut good) = mpsc::unbounded_channel();
    let neighbour = client.pvmonitor_events(
        "good",
        None,
        MonitorEventMask {
            mask_connected: false,
            mask_disconnected: false,
        },
        move |event| {
            let _ = tx.send(match event {
                MonitorEvent::Connected { .. } => "connected",
                MonitorEvent::Data { .. } => "data",
                _ => "gone",
            });
        },
    );
    let ops = async {
        assert_eq!(good.recv().await, Some("connected"));
        assert_eq!(good.recv().await, Some("data"));

        let get = client.pvget("off").await.expect_err("GET").to_string();
        assert!(get.contains(REFUSED), "{get}");

        let mut put = client.pvput_open("off", None).await.expect("PUT INIT");
        let readback = put.get().await.expect_err("readback").to_string();
        assert!(readback.contains(REFUSED), "{readback}");

        let null = PvField::Structure(PvStructure::new(""));
        let rpc = client.pvrpc("off", &null.descriptor(), &null).await;
        let rpc = rpc.expect_err("RPC").to_string();
        assert!(rpc.contains(REFUSED), "{rpc}");

        for (pv, before) in [
            ("off", &[][..]),
            ("raw", &[]),
            ("update", &[ScalarValue::Double(1.0)]),
        ] {
            let (seen, end) = monitored(&client, pv).await;
            assert_eq!(seen, before, "{pv}");
            assert!(end.contains(REFUSED), "{pv}: {end}");
        }

        source.good.send_replace(1.0);
        assert_eq!(good.recv().await, Some("data"), "the connection stayed");
    };
    tokio::time::timeout(FACT_BUDGET, async {
        tokio::select! {
            end = neighbour => panic!("the other channel's monitor ended: {end:?}"),
            () = ops => {}
        }
    })
    .await
    .expect("every op is answered");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_client_value_that_does_not_convert_is_not_sent() {
    let source = Arc::new(Off {
        good: watch::channel(0.0).0,
        reached: AtomicUsize::new(0),
    });
    let server = PvaServer::isolated(source.clone()).expect("isolated server");
    let client = server.client_config();
    let mut request = PvStructure::new("");
    request.set(
        "option",
        PvField::Variant(Box::new(VariantValue {
            desc: Some(FieldDesc::Scalar(ScalarType::Double)),
            value: PvField::Scalar(ScalarValue::String("abc".into())),
        })),
    );
    let request = PvField::Structure(request);
    let calls = async {
        let rpc = client.pvrpc("good", &desc(), &abc()).await;
        let rpc = rpc.expect_err("RPC argument").to_string();
        assert!(rpc.contains(REFUSED), "{rpc}");
        let get = client.pvget_pv_field_with_request_value("good", &request);
        let get = get.await.expect_err("GET pvRequest").to_string();
        assert!(get.contains("in field 'option'"), "{get}");
        let put = client.pvput_open("good", Some(&request)).await;
        let put = put.expect_err("PUT pvRequest").to_string();
        assert!(put.contains("in field 'option'"), "{put}");
        assert_eq!(source.reached.load(Ordering::SeqCst), 0);
        client.pvget("good").await.expect("the connection stayed");
    };
    tokio::time::timeout(FACT_BUDGET, calls)
        .await
        .expect("every call returns");
}
