//! A PUT to a mailbox PV (a PV the database holds with no record behind it).

use super::*;
use crate::pvdata::encode::default_value_for;
use crate::server_native::ChannelContext;
use epics_base_rs::runtime::task::block_on_sync;

const PV: &str = "MB:PV";

async fn mailbox(initial: EpicsValue) -> PvDatabaseSource {
    let db = Arc::new(PvDatabase::new());
    db.add_pv(PV, initial).await.unwrap();
    PvDatabaseSource::new(db)
}

fn at<'a>(v: &'a mut PvField, path: &str) -> &'a mut PvField {
    path.split('.').fold(v, |v, name| match v {
        PvField::Structure(s) => s.get_field_mut(name).expect(path),
        _ => panic!("{path}"),
    })
}

fn leaf(v: &PvField, path: &str) -> PvField {
    at(&mut v.clone(), path).clone()
}

/// PUT with exactly `fields` marked, as a client's EXEC arrives.
async fn put(source: &PvDatabaseSource, fields: &[(&str, PvField)]) -> Result<(), String> {
    let ctx = ChannelContext {
        peer: ([127, 0, 0, 1], 0).into(),
        creds: Arc::new(crate::server_native::config::ClientCredentials {
            account: "anyone".into(),
            method: "anonymous".into(),
            host: "h".into(),
            authority: String::new(),
            roles: Vec::new(),
        }),
        pv_request: None,
        log: Default::default(),
    };
    let desc = Arc::new(source.get_introspection(PV.as_bytes()).await.unwrap());
    let mut delta = default_value_for(&desc);
    let mut changed = crate::proto::BitSet::new();
    for (path, value) in fields {
        *at(&mut delta, path) = value.clone();
        changed.set(desc.bit_for_path(path).expect(path));
    }
    let checked = source
        .access()
        .check(PV, "h", "anyone", "anonymous", "")
        .await;
    source
        .put_delta_checked(checked, desc, changed, &delta, ctx)
        .await
        .map_err(|e| e.message)
}

async fn get(source: &PvDatabaseSource) -> PvField {
    source.get_value(PV.as_bytes()).await.unwrap()
}

fn int(v: i32) -> PvField {
    PvField::Scalar(ScalarValue::Int(v))
}

fn double(v: f64) -> PvField {
    PvField::Scalar(ScalarValue::Double(v))
}

/// Two clients writing different fields at once: neither erases the other's.
#[epics_macros_rs::epics_test]
async fn concurrent_puts_of_different_fields_both_stand() {
    let source = &mailbox(EpicsValue::Double(0.0)).await;
    let start = &std::sync::Barrier::new(2);
    for i in 1..=300 {
        std::thread::scope(|s| {
            for field in [("value", double(i.into())), ("alarm.severity", int(i))] {
                s.spawn(move || {
                    start.wait();
                    block_on_sync(put(source, &[field])).unwrap().unwrap();
                });
            }
        });
        let now = get(source).await;
        assert_eq!(leaf(&now, "value"), double(i.into()), "round {i}");
        assert_eq!(leaf(&now, "alarm.severity"), int(i), "round {i}");
    }
}
