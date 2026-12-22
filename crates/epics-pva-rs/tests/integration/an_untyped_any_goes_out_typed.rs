//! An `any` given a value and no type goes out with the value's own type,
//! by whichever path a client sends it: an RPC's argument, an element of an
//! `any[]`, a pvRequest, a put. One whose value tells no type is refused.
#![cfg(all(feature = "client", tokio_backend))]

use std::sync::Arc;

use epics_base_rs::types::RecordName;
use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{
    FieldDesc, PvField, PvStructure, RpcReply, ScalarType, ScalarValue, VariantValue,
};
use epics_pva_rs::server_native::source::{AccessChecked, SourceRead};
use epics_pva_rs::server_native::{
    ChannelContext, ChannelSource, MonitorStream, OpError, PvaServer,
};
use parking_lot::Mutex;

/// An `any` and an `any[]` under `value`, which a client's put sends whole.
fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: String::new(),
        fields: vec![(
            "value".into(),
            FieldDesc::Structure {
                struct_id: String::new(),
                fields: vec![
                    ("one".into(), FieldDesc::Variant),
                    ("many".into(), FieldDesc::VariantArray),
                ]
                .into(),
            },
        )]
        .into(),
    }
}

/// `value` in both members, the second as an array's first element.
fn holding(value: VariantValue) -> PvField {
    let mut both = PvStructure::new("");
    both.set("one", PvField::Variant(Box::new(value.clone())));
    both.set("many", PvField::VariantArray(vec![Some(value), None]));
    let mut s = PvStructure::new("");
    s.set("value", PvField::Structure(both));
    PvField::Structure(s)
}

fn untyped(value: PvField) -> VariantValue {
    VariantValue { desc: None, value }
}

fn point() -> PvField {
    let mut s = PvStructure::new("point_t");
    s.set("x", PvField::Scalar(ScalarValue::Double(1.5)));
    s.set("note", PvField::Variant(Box::new(VariantValue::null())));
    s.set(
        "tag",
        PvField::Variant(Box::new(untyped(PvField::Scalar(ScalarValue::Int(7))))),
    );
    PvField::Structure(s)
}

/// What a client gives without a type, and what the server is to hold.
fn cases() -> Vec<(VariantValue, VariantValue)> {
    let mut sent_point = PvStructure::new("point_t");
    sent_point.set("x", PvField::Scalar(ScalarValue::Double(1.5)));
    sent_point.set("note", PvField::Variant(Box::new(VariantValue::null())));
    sent_point.set(
        "tag",
        PvField::Variant(Box::new(VariantValue::scalar(ScalarValue::Int(7)))),
    );
    let point_t = FieldDesc::Structure {
        struct_id: "point_t".into(),
        fields: vec![
            ("x".into(), FieldDesc::Scalar(ScalarType::Double)),
            ("note".into(), FieldDesc::Variant),
            ("tag".into(), FieldDesc::Variant),
        ]
        .into(),
    };
    vec![
        (
            untyped(PvField::Scalar(ScalarValue::Int(72))),
            VariantValue::scalar(ScalarValue::Int(72)),
        ),
        (
            untyped(PvField::scalar_array_double(vec![1.0, 2.0])),
            VariantValue {
                desc: Some(FieldDesc::ScalarArray(ScalarType::Double)),
                value: PvField::scalar_array_double(vec![1.0, 2.0]),
            },
        ),
        (
            untyped(PvField::ScalarArray(vec![
                ScalarValue::Int(1),
                ScalarValue::Double(2.5),
            ])),
            VariantValue {
                desc: Some(FieldDesc::ScalarArray(ScalarType::Double)),
                value: PvField::scalar_array_double(vec![1.0, 2.5]),
            },
        ),
        (
            untyped(point()),
            VariantValue {
                desc: Some(point_t),
                value: PvField::Structure(sent_point),
            },
        ),
    ]
}

/// One PV that keeps what it is sent last.
#[derive(Default)]
struct Kept(Mutex<Option<PvField>>);

impl Kept {
    fn take(&self) -> Option<PvField> {
        self.0.lock().take()
    }
}

impl ChannelSource for Kept {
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
        Some(default_value_for(&desc()))
    }
    async fn read_checked(
        &self,
        checked: AccessChecked,
        ctx: ChannelContext,
    ) -> Option<SourceRead> {
        *self.0.lock() = ctx.pv_request.as_deref().cloned();
        self.get_value(checked.pv_name().as_bytes())
            .await
            .map(SourceRead::from)
    }
    async fn put_value(&self, _: &[u8], value: PvField) -> Result<(), OpError> {
        *self.0.lock() = Some(value);
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn rpc(&self, _: &[u8], ty: FieldDesc, value: PvField) -> Result<RpcReply, OpError> {
        *self.0.lock() = Some(value.clone());
        Ok((ty, value).into())
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
}

fn serve() -> (PvaServer, Arc<Kept>, PvaClient) {
    let kept = Arc::new(Kept::default());
    let server = PvaServer::isolated(kept.clone()).expect("isolated test server must start");
    let client = server.client_config();
    (server, kept, client)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn an_rpc_argument_keeps_its_values() {
    let (_server, kept, client) = serve();
    for (given, sent) in cases() {
        let arg = holding(given.clone());
        client.pvrpc("PV", &desc(), &arg).await.expect("rpc");
        assert_eq!(kept.take(), Some(holding(sent.clone())));

        let bare = PvField::Variant(Box::new(given));
        client
            .pvrpc("PV", &FieldDesc::Variant, &bare)
            .await
            .expect("rpc");
        assert_eq!(kept.take(), Some(PvField::Variant(Box::new(sent))));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_put_keeps_its_values() {
    let (_server, kept, client) = serve();
    for (given, sent) in cases() {
        client
            .pvput_pv_field("PV", &holding(given))
            .await
            .expect("put");
        assert_eq!(kept.take(), Some(holding(sent)));
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_pv_request_keeps_its_values() {
    let (_server, kept, client) = serve();
    for (given, sent) in cases() {
        client
            .pvget_pv_field_with_request_value("PV", &holding(given))
            .await
            .expect("get");
        assert_eq!(kept.take(), Some(holding(sent)));
    }
}

/// An empty array of no type says nothing of what it is an array of, and no
/// type holds both a number and a string.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_value_that_tells_no_type_is_refused_before_it_is_sent() {
    let (_server, kept, client) = serve();
    client.pvget("PV").await.expect("get");
    kept.take();
    let mixed = vec![ScalarValue::Int(1), ScalarValue::String("a".into())];
    for (items, why) in [(Vec::new(), "without elements"), (mixed, "int and string")] {
        let none = holding(untyped(PvField::ScalarArray(items)));
        let request = client.pvget_pv_field_with_request_value("PV", &none);
        for (refused, why) in [
            (client.pvrpc("PV", &desc(), &none).await.map(|_| ()), why),
            (request.await.map(|_| ()), why),
            (client.pvput_pv_field("PV", &none).await, "any"),
        ] {
            let e = refused.expect_err("the value has no type").to_string();
            assert!(e.contains("any") && e.contains(why), "{e}");
            assert_eq!(kept.take(), None);
        }
    }
}
