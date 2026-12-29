//! What an `any` with a type holds is sent as a plain member of that type
//! is: converted where it is of another type and converts, refused where it
//! does not, whichever operation carries it and wherever the `any` is.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::{MonitorEvent, MonitorEventMask};
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, VariantValue,
};
use epics_pva_rs::server_native::source::{
    AccessChecked, MonitorOpen, RightsChanges, SourceRead, SubscriptionSeed,
};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelSource, MonitorOptions, MonitorStream, MonitorUpdate, OpError,
    PvaServer, RawMonitorEvent, SharedPV, SharedSource,
};
use fact_budget::FACT_BUDGET;
use parking_lot::Mutex;

const DOUBLE: FieldDesc = FieldDesc::Scalar(ScalarType::Double);

fn structure(struct_id: &str, fields: Vec<(&str, FieldDesc)>) -> FieldDesc {
    let fields = fields.into_iter().map(|(n, d)| (n.to_string(), d));
    FieldDesc::Structure {
        struct_id: struct_id.into(),
        fields: fields.collect::<Vec<_>>().into(),
    }
}

fn holding(struct_id: &str, fields: Vec<(&str, PvField)>) -> PvField {
    let mut s = PvStructure::new(struct_id);
    for (name, value) in fields {
        s.set(name, value);
    }
    PvField::Structure(s)
}

fn in_any() -> Vec<(String, FieldDesc)> {
    vec![("any".into(), FieldDesc::Variant)]
}

/// An `any`, an `any[]`, and an `any` in a structure, a union and an `any`.
fn desc() -> FieldDesc {
    let value = vec![
        ("one", FieldDesc::Variant),
        ("many", FieldDesc::VariantArray),
        ("nested", structure("", vec![("any", FieldDesc::Variant)])),
        (
            "union",
            FieldDesc::Union {
                struct_id: String::new(),
                variants: in_any(),
            },
        ),
        ("in_any", FieldDesc::Variant),
    ];
    structure("", vec![("value", structure("", value))])
}

fn everywhere(any: VariantValue) -> PvField {
    let one = PvField::Variant(Box::new(any.clone()));
    let in_any = VariantValue {
        desc: Some(FieldDesc::Variant),
        value: one.clone(),
    };
    let value = vec![
        ("one", one.clone()),
        ("many", PvField::VariantArray(vec![Some(any), None])),
        ("nested", holding("", vec![("any", one.clone())])),
        (
            "union",
            PvField::Union {
                selector: 0,
                variant_name: "any".into(),
                value: Box::new(one),
            },
        ),
        ("in_any", PvField::Variant(Box::new(in_any))),
    ];
    holding("", vec![("value", holding("", value))])
}

fn any(desc: FieldDesc, value: PvField) -> PvField {
    everywhere(VariantValue {
        desc: Some(desc),
        value,
    })
}

fn int(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

/// What is given, and what the peer is to receive.
fn cases() -> Vec<(PvField, PvField)> {
    let doubles = || FieldDesc::ScalarArray(ScalarType::Double);
    let string = || FieldDesc::Scalar(ScalarType::String);
    let point = || structure("point_t", vec![("x", DOUBLE), ("y", DOUBLE)]);
    let ints = PvField::ScalarArray(vec![ScalarValue::Int(1), ScalarValue::Int(2)]);
    let double = |v| PvField::Scalar(ScalarValue::Double(v));
    vec![
        (any(DOUBLE, int(5)), any(DOUBLE, double(5.0))),
        (
            any(string(), int(5)),
            any(string(), PvField::Scalar(ScalarValue::String("5".into()))),
        ),
        (
            any(doubles(), ints),
            any(doubles(), PvField::scalar_array_double(vec![1.0, 2.0])),
        ),
        (
            any(point(), holding("other_t", vec![("y", int(3))])),
            any(
                point(),
                holding("point_t", vec![("x", double(0.0)), ("y", double(3.0))]),
            ),
        ),
    ]
}

fn unconvertible() -> PvField {
    any(DOUBLE, PvField::Scalar(ScalarValue::String("abc".into())))
}

/// Every PV holds `held`; `got` is what a client sent last.
struct Source {
    held: PvField,
    got: Mutex<Option<PvField>>,
}

impl Source {
    fn seed<T>(&self, updates: MonitorStream<T>) -> SubscriptionSeed<T> {
        SubscriptionSeed {
            initial: Some(self.held.clone().into()),
            updates,
            on_start: None,
            rights: RightsChanges::Polled,
            judge: None,
        }
    }
}

impl ChannelSource for Source {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(desc())
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        Some(self.held.clone())
    }
    async fn read_checked(&self, _: AccessChecked, ctx: ChannelContext) -> Option<SourceRead> {
        *self.got.lock() = ctx.pv_request.as_deref().cloned();
        Some(self.held.clone().into())
    }
    async fn put_value(&self, _: &[u8], value: PvField) -> Result<(), OpError> {
        *self.got.lock() = Some(value);
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn rpc(&self, _: &[u8], _: FieldDesc, value: PvField) -> Result<RpcReply, OpError> {
        *self.got.lock() = Some(value);
        Ok((desc(), self.held.clone()).into())
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        _: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        let (tx, rx) = mpsc::channel(1);
        tx.try_send(self.held.clone().into()).expect("post");
        tokio::spawn(async move { tx.closed().await });
        Ok(Some(self.seed(rx.into())))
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
        Ok(Some(self.seed(rx.into())))
    }
}

fn serve(held: PvField) -> (PvaServer, Arc<Source>, PvaClient) {
    let got = Mutex::new(None);
    let source = Arc::new(Source { held, got });
    let server = PvaServer::isolated(source.clone()).expect("isolated server");
    let client = server.client_config();
    (server, source, client)
}

/// The first `n` values a monitor of `pv` hands its caller, or its end.
async fn monitored(client: &PvaClient, pv: &str, n: usize) -> Result<Vec<PvField>, String> {
    let (tx, mut rx) = mpsc::unbounded_channel();
    let monitor = client.pvmonitor_events(pv, None, MonitorEventMask::default(), move |event| {
        if let MonitorEvent::Data { value, .. } = event {
            let _ = tx.send(value.clone());
        }
    });
    let values = async {
        let mut seen = Vec::new();
        while seen.len() < n {
            match rx.recv().await {
                Some(value) => seen.push(value),
                // The monitor is ending: its result says why.
                None => std::future::pending().await,
            }
        }
        seen
    };
    tokio::select! {
        end = monitor => Err(format!("{:?}", end.map_err(|e| e.to_string()))),
        seen = values => Ok(seen),
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_server_value_is_converted_in_every_reply() {
    let ops = async {
        for (held, want) in cases() {
            let (_server, _source, client) = serve(held);
            assert_eq!(client.pvget("PV").await.expect("GET"), want);

            let mut put = client.pvput_open("PV", None).await.expect("PUT INIT");
            assert_eq!(put.get().await.expect("readback").0, want);

            let null = holding("", vec![]);
            let reply = client.pvrpc("PV", &null.descriptor(), &null).await;
            assert_eq!(reply.expect("RPC"), (desc(), want.clone()).into());

            let seen = monitored(&client, "PV", 2).await.expect("monitor");
            assert_eq!(seen, [want.clone(), want.clone()]);
            let seen = monitored(&client, "raw", 1).await.expect("raw monitor");
            assert_eq!(seen, [want]);
        }
    };
    tokio::time::timeout(FACT_BUDGET, ops)
        .await
        .expect("every op is answered");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_client_value_is_converted_in_every_request() {
    let ops = async {
        let (_server, source, client) = serve(default_value_for(&desc()));
        let got = || source.got.lock().take();
        for (given, want) in cases() {
            client.pvrpc("PV", &desc(), &given).await.expect("RPC");
            assert_eq!(got(), Some(want.clone()), "RPC argument");

            client.pvput_pv_field("PV", &given).await.expect("PUT");
            assert_eq!(got(), Some(want.clone()), "PUT");

            let get = client.pvget_pv_field_with_request_value("PV", &given);
            get.await.expect("GET");
            assert_eq!(got(), Some(want), "pvRequest");
        }
    };
    tokio::time::timeout(FACT_BUDGET, ops)
        .await
        .expect("every op is answered");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_shared_pv_takes_and_serves_it() {
    let ops = async {
        for (held, want) in cases() {
            let pv = SharedPV::build_readonly();
            pv.open(desc(), held.clone()).expect("open");
            let source = SharedSource::new();
            source.add("PV", pv.clone());
            let server = PvaServer::isolated(Arc::new(source)).expect("isolated server");
            let client = server.client_config();
            assert_eq!(client.pvget("PV").await.expect("opened"), want);
            pv.try_post_checked(default_value_for(&desc()))
                .expect("post");
            pv.try_post_checked(held).expect("post");
            assert_eq!(client.pvget("PV").await.expect("posted"), want);
        }
    };
    tokio::time::timeout(FACT_BUDGET, ops)
        .await
        .expect("every op is answered");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_value_that_does_not_convert_is_refused() {
    const REFUSED: &str = "Unable to assign double with string in field 'value.one'";
    let ops = async {
        let (_server, _source, client) = serve(unconvertible());
        let get = client.pvget("PV").await.expect_err("GET").to_string();
        assert!(get.contains(REFUSED), "{get}");
        let end = monitored(&client, "PV", 1).await.expect_err("monitor");
        assert!(end.contains(REFUSED), "{end}");

        let (_server, source, client) = serve(default_value_for(&desc()));
        let given = unconvertible();
        for refused in [
            client.pvrpc("PV", &desc(), &given).await.map(|_| ()),
            client.pvput_pv_field("PV", &given).await,
        ] {
            let e = refused.expect_err("the value does not convert").to_string();
            assert!(e.contains("value"), "{e}");
            assert_eq!(*source.got.lock(), None);
        }

        let pv = SharedPV::build_readonly();
        pv.open(desc(), given.clone())
            .expect_err("a value no client could be sent");
        pv.open(desc(), default_value_for(&desc())).expect("open");
        pv.try_post_checked(given)
            .expect_err("a value no client could be sent");
    };
    tokio::time::timeout(FACT_BUDGET, ops)
        .await
        .expect("every op is answered");
}
