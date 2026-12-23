//! A group put that writes a link member is refused in every process mode,
//! atomic or not, and the link keeps its text.
//!
//! pvxs's prep pass means to refuse it: `throw "Links not supported for put"`
//! (`ioc/groupsource.cpp:603-605`). It tests `dbChannelFinalFieldType`, which
//! `ioc/channel.cpp:69-74` has already made `DBR_CHAR` for every link field,
//! so the throw never fires and pvxs goes on to `doDbPut`
//! (`iocsource.cpp:454-455`) and rewires the link. That wrong accessor is a
//! pvxs defect this port does not copy. A group can carry `FLNK`: the type
//! builder refuses only `DBF_INLINK..=DBF_OUTLINK` (`iocsource.cpp:634-635`),
//! and only for a scalar or a plain member; an `any` can sit on `INP` too.
//! Written in an atomic put, the default, it ends pvxs's server thread
//! (`assert(plock->ownerlocker==NULL)`, `dbLock.c:413`).
#![cfg(feature = "qsrv-core")]

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_bridge_rs::qsrv::{
    BridgeProvider, Channel, ProcessMode, PutOptions, group::GroupChannel,
};
use epics_pva_rs::pvdata::{PvField, PvStructure, ScalarValue, VariantValue};

// RTEMS-EXEC-MODEL-ALLOW(2): checked - these run and pass in the
// exec-backend suite.
#[tokio::test]
async fn a_flnk_member_put_is_refused_in_every_process_mode() {
    for atomic in [true, false] {
        for process in [
            ProcessMode::Inhibit,
            ProcessMode::Passive,
            ProcessMode::Force,
        ] {
            let what = format!("atomic={atomic} {process:?}");
            let (db, _) = IocBuilder::new()
                .db_string(
                    r#"
                    record(ai, "FL:SRC") { field(FLNK, "FL:A") }
                    record(calc, "FL:A") { field(CALC, "VAL+1") }
                    record(calc, "FL:B") { field(CALC, "VAL+1") }
                    "#,
                    &HashMap::new(),
                )
                .unwrap()
                .build()
                .await
                .unwrap();
            let provider = BridgeProvider::new(db.clone());
            provider
                .load_group_config(&format!(
                    r#"{{ "FG": {{
                        "+atomic": {atomic},
                        "lnk": {{ "+channel": "FL:SRC.FLNK", "+type": "plain", "+putorder": 0 }}
                    }} }}"#
                ))
                .expect("load");
            assert_eq!(provider.process_groups().await, 1, "FG is created");
            let flnk = db.get_pv("FL:SRC.FLNK").unwrap();

            let def = provider.groups().get("FG").cloned().expect("FG");
            let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
            put.fields.push((
                "lnk".into(),
                PvField::Scalar(ScalarValue::String("FL:B".into())),
            ));
            let opts = PutOptions {
                process,
                block: false,
            };
            let err = GroupChannel::new(db.clone(), def)
                .put_with_options(&put, opts, None, &Default::default())
                .await
                .expect_err(&what);
            assert!(
                err.to_string().contains("Links not supported for put"),
                "{what}: {err}"
            );
            assert_eq!(db.get_pv("FL:SRC.FLNK").unwrap(), flnk, "{what}");
            assert_eq!(
                db.get_pv("FL:B").unwrap(),
                EpicsValue::Double(0.0),
                "{what}: nothing processed"
            );
        }
    }
}

/// One group reaching a record through an alias and through its own name:
/// the alias's link member is refused and keeps its text, and the record's
/// own member lands, atomic or not.
#[tokio::test]
async fn an_alias_link_member_beside_its_record_s_value() {
    for atomic in [true, false] {
        let what = format!("atomic={atomic}");
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"
                record(ai, "AL:REC") { alias("AL:ALIAS") field(FLNK, "AL:A") }
                record(calc, "AL:A") { field(CALC, "VAL+1") }
                record(calc, "AL:B") { field(CALC, "VAL+1") }
                "#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let provider = BridgeProvider::new(db.clone());
        provider
            .load_group_config(&format!(
                r#"{{ "AG": {{
                    "+atomic": {atomic},
                    "lnk": {{ "+channel": "AL:ALIAS.FLNK", "+type": "plain", "+putorder": 0 }},
                    "val": {{ "+channel": "AL:REC.VAL", "+type": "plain", "+putorder": 1 }}
                }} }}"#
            ))
            .expect("load");
        assert_eq!(provider.process_groups().await, 1, "AG is created");
        let def = provider.groups().get("AG").cloned().expect("AG");
        let group = GroupChannel::new(db.clone(), def);
        let opts = || PutOptions {
            process: ProcessMode::Inhibit,
            block: false,
        };
        let flnk = db.get_pv("AL:REC.FLNK").unwrap();

        let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
        put.fields
            .push(("val".into(), PvField::Scalar(ScalarValue::Double(3.0))));
        group
            .put_with_options(&put, opts(), None, &Default::default())
            .await
            .expect(&what);
        assert_eq!(
            db.get_pv("AL:ALIAS.VAL").unwrap(),
            EpicsValue::Double(3.0),
            "{what}"
        );

        put.fields.push((
            "lnk".into(),
            PvField::Scalar(ScalarValue::String("AL:B".into())),
        ));
        let err = group
            .put_with_options(&put, opts(), None, &Default::default())
            .await
            .expect_err(&what);
        assert!(
            err.to_string().contains("Links not supported for put"),
            "{what}: {err}"
        );
        assert_eq!(db.get_pv("AL:REC.FLNK").unwrap(), flnk, "{what}");
    }
}

/// A group with an `any`, a `meta` and a `proc` member on `INP`: the text is
/// read, the other members are written as if the link were not there, and a
/// put that also marks the link writes and processes nothing.
#[epics_base_rs::epics_test]
async fn an_input_link_member_is_read_and_not_written() {
    for atomic in [true, false] {
        let what = format!("atomic={atomic}");
        let (db, _) = IocBuilder::new()
            .db_string(
                r#"
                record(ai, "IL:SRC") {}
                record(ai, "IL:REC") { field(INP, "IL:SRC NPP NMS") }
                record(calc, "IL:N") { field(CALC, "VAL+1") field(INPA, "IL:SRC NPP NMS") }
                record(ao, "IL:V") {}
                "#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        db.ioc_init().await;
        let provider = BridgeProvider::new(db.clone());
        provider
            .load_group_config(&format!(
                r#"{{ "IG": {{
                    "+atomic": {atomic},
                    "v": {{ "+channel": "IL:V.VAL", "+type": "plain", "+putorder": 0 }},
                    "lnk": {{ "+channel": "IL:REC.INP", "+type": "any", "+putorder": 1 }},
                    "meta": {{ "+channel": "IL:REC.INP", "+type": "meta" }},
                    "proc": {{ "+channel": "IL:N.INPA", "+type": "proc" }}
                }} }}"#
            ))
            .expect("load");
        assert_eq!(provider.process_groups().await, 1, "IG is created");
        let def = provider.groups().get("IG").cloned().expect("IG");
        let group = GroupChannel::new(db.clone(), def);
        let any = |text: &str| {
            let value = PvField::Scalar(ScalarValue::String(text.into()));
            let desc = value.wire_descriptor();
            PvField::Variant(Box::new(VariantValue { desc, value }))
        };

        let served = group.get(&PvStructure::new("")).await.expect(&what);
        assert_eq!(
            served.get_field("lnk"),
            Some(&any("IL:SRC NPP NMS")),
            "{what}"
        );

        let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
        put.fields
            .push(("v".into(), PvField::Scalar(ScalarValue::Double(3.0))));
        group.put(&put).await.expect(&what);
        let state = || ["IL:V", "IL:N", "IL:REC.INP"].map(|pv| db.get_pv(pv).unwrap());
        let written = state();
        assert_eq!(written[0], EpicsValue::Double(3.0), "{what}");
        assert_eq!(
            written[1],
            EpicsValue::Double(1.0),
            "{what}: processed once"
        );

        let mut put = PvStructure::new("epics:nt/NTGroup:1.0");
        put.fields
            .push(("v".into(), PvField::Scalar(ScalarValue::Double(4.0))));
        put.fields.push(("lnk".into(), any("IL:V")));
        let err = group.put(&put).await.expect_err(&what);
        assert!(
            err.to_string().contains("Links not supported for put"),
            "{what}: {err}"
        );
        assert_eq!(state(), written, "{what}");
    }
}
