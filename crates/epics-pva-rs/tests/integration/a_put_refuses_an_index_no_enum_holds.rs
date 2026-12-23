//! An enum index is a 16-bit state number. A put of any other number is
//! refused with the reason, and leaves the field and its record alone.
#![cfg(feature = "client")]

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::proto::BitSet;
use epics_pva_rs::pvdata::encode::default_value_for;
use epics_pva_rs::pvdata::{PvField, ScalarValue, TypedScalarArray};
use fact_budget::FACT_BUDGET;

use crate::a_put_writes_only_what_was_sent::has_processed;
use crate::a_pv_s_end_ends_its_channels::Driver;

fn put_field(value: &mut PvField, path: &str, sent: PvField) {
    let field = path.split('.').fold(value, |at, name| match at {
        PvField::Structure(s) => s.get_field_mut(name).expect(path),
        _ => panic!("{path}"),
    });
    *field = sent;
}

#[epics_macros_rs::epics_test]
async fn an_index_no_enum_holds_is_refused_with_the_reason() {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"
            record(mbbo, "MB") { field(VAL, "1") field(ZRST, "A") field(ONST, "B") }
            record(ao, "AO") { field(OMSL, "closed_loop") }
            record(waveform, "WE") { field(FTVL, "ENUM") field(NELM, "4") }
            "#,
            &Default::default(),
        )
        .expect("records")
        .build()
        .await
        .expect("IOC");
    let states = EpicsValue::EnumArray(vec![1, 1].into());
    db.put_pv("WE", states.clone()).await.expect("value");
    db.add_pv("PV", EpicsValue::Enum(1)).await.expect("PV");
    db.add_pv("PA", states).await.expect("PV");

    let server = Driver::Blocking.serve(&db);
    let client = PvaClient::builder()
        .server_addr(server.addr)
        .timeout(FACT_BUDGET)
        .build();
    for (channel, record, path, held) in [
        ("MB", Some("MB"), "value.index", &[0, 65535][..]),
        ("AO.OMSL", Some("AO"), "value.index", &[0, 1]),
        ("WE", Some("WE"), "value", &[0, 65535]),
        ("PV", None, "value.index", &[0, 65535]),
        ("PA", None, "value", &[0, 65535]),
    ] {
        let now = || db.get_pv(channel).expect("value");
        let mut session = client.pvput_open(channel, None).await.expect(channel);
        let desc = session.introspection().clone();
        let mut value = default_value_for(&desc);
        let mut marks = BitSet::new();
        marks.set(desc.bit_for_path(path).expect(path));
        let index = |i: i32| match path {
            "value" => PvField::ScalarArrayTyped(TypedScalarArray::Int(vec![0, i].into())),
            _ => PvField::Scalar(ScalarValue::Int(i)),
        };

        let before = now();
        for sent in [-1, 65536, i32::MIN, i32::MAX] {
            let case = format!("{channel} {sent}");
            put_field(&mut value, path, index(sent));
            let refused = session.put(&value, &marks).await.expect_err(&case);
            let reason = refused.to_string();
            assert!(reason.contains(&sent.to_string()), "{case}: {reason}");
            assert_eq!(now(), before, "{case}");
            assert!(!record.is_some_and(|r| has_processed(&db, r)), "{case}");
        }
        for &sent in held {
            put_field(&mut value, path, index(sent));
            session.put(&value, &marks).await.expect(channel);
            let stored = match now() {
                EpicsValue::EnumArray(states) => states[1].into(),
                state => state.to_f64().expect(channel),
            };
            assert_eq!(stored, f64::from(sent), "{channel} {sent}");
        }
    }
}
