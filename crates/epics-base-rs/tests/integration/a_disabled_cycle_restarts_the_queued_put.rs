//! `dbProcess`'s disabled exit runs `dbNotifyCompletion` (`dbAccess.c:576`,
//! `:621-622`), whose `restartCheck` (`dbNotify.c:466-468`) gives the record to
//! the put-callback queued behind the one it answers.

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;

/// A busy left at VAL 1 keeps its put-callback (`busyRecord.c:271`), so the
/// next two queue behind it until the record is processed disabled. `sdis`
/// picks the arm: a DISA put by hand, or one read through a link.
async fn queued_puts_land(sdis: &str) {
    let (db, _) = IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(
            &format!(
                r#"record(longin, "D") {{ }}
                   record(busy, "B") {{ field(SDIS, "{sdis}") }}"#
            ),
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    let mut done = Vec::new();
    for v in [1, 0, 1] {
        done.push(
            db.put_record_field_from_ca("B", "VAL", EpicsValue::Enum(v))
                .await
                .unwrap()
                .into_handle()
                .expect("the record is owned from the first put on"),
        );
    }
    assert_eq!(db.get_pv("B.VAL").unwrap(), EpicsValue::Enum(1));

    let disa = if sdis.is_empty() { "B.DISA" } else { "D.VAL" };
    db.put_pv(disa, EpicsValue::Long(1)).await.unwrap();
    db.process_record("B").await.unwrap();
    for (i, handle) in done.into_iter().enumerate() {
        let answer = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, handle).await;
        assert!(matches!(answer, Ok(Ok(_))), "put {i} is answered");
    }
    assert_eq!(db.get_pv("B.VAL").unwrap(), EpicsValue::Enum(1));
    assert_eq!(db.get_pv("B.PUTF").unwrap().to_f64(), Some(0.0));
}

#[epics_macros_rs::epics_test]
async fn with_disa_put_by_hand() {
    queued_puts_land("").await;
}

#[epics_macros_rs::epics_test]
async fn with_disa_read_through_sdis() {
    queued_puts_land("D").await;
}
