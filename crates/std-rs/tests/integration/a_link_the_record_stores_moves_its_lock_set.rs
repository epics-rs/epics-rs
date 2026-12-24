//! throttle keeps OUT and epid INP in the record, not in dbCommon. C's
//! `dbPutFieldLink` relinks them as any link (`dbAccess.c:1115-1208`): the
//! record leaves the old target's lock set and joins the new one's. The sets
//! are `oracleStdIoc`'s `dblsr` after each put.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

#[epics_base_rs::epics_test]
async fn a_put_leaves_the_old_targets_set_and_joins_the_new_ones() {
    for (rtype, field) in [("throttle", "OUT"), ("epid", "INP")] {
        let (db, _) = IocBuilder::new()
            .register_record_type("throttle", || Box::new(std_rs::ThrottleRecord::default()))
            .register_record_type("epid", || Box::new(std_rs::EpidRecord::default()))
            .db_string(
                &format!(
                    "record({rtype}, \"R\") {{ field({field}, \"X.A NPP\") }}\n\
                     record(calc, \"X\") {{ field(CALC, \"1\") }}\n\
                     record(calc, \"Y\") {{ field(CALC, \"1\") }}\n"
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let members = |record: &str| {
            let mut members: Vec<String> = db
                .lock_set_of(record)
                .unwrap()
                .members
                .iter()
                .map(|m| m.to_string())
                .collect();
            members.sort();
            members
        };
        assert_eq!(members("R"), ["R", "X"], "{rtype} as loaded");
        for (link, with_r) in [
            ("Y.A NPP", ["R", "Y"].as_slice()),
            ("", &["R"]),
            ("X.A NPP", &["R", "X"]),
            ("Y.A CA", &["R"]),
            ("NOSUCH.A", &["R"]),
        ] {
            db.put_record_field_from_ca_no_notify("R", field, EpicsValue::String(link.into()))
                .await
                .unwrap();
            assert_eq!(members("R"), with_r, "{rtype} {link:?}");
            for other in ["X", "Y"] {
                let alone = !with_r.contains(&other);
                assert_eq!(
                    members(other) == [other],
                    alone,
                    "{rtype} {link:?}: {other}"
                );
            }
        }
    }
}
