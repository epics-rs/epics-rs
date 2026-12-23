//! `seqRecord.c` keeps a pointer to each selected `linkGrp`, not a copy:
//! `processNextLink` reads its DLYn (:210) and `processCallback` its DOLn,
//! DOn and LNKn (:256-268), under the record's lock. What a client puts there
//! during a delay counts, and a link it repointed names no record any more.

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

async fn build(db: &str) -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .db_string(db, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

fn val(db: &PvDatabase, record: &str) -> f64 {
    let value = db.get_record(record).unwrap().read().resolve_field("VAL");
    value.unwrap().to_f64().unwrap()
}

fn is_active(db: &PvDatabase) -> bool {
    db.get_record("S").unwrap().read().is_processing()
}

async fn process(db: &PvDatabase) {
    db.put_record_field_from_ca_no_notify("S", "PROC", EpicsValue::Long(1))
        .await
        .unwrap();
}

async fn finished(db: &PvDatabase, why: &str) {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while is_active(db) {
        assert!(std::time::Instant::now() < deadline, "{why}");
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
    }
}

#[epics_macros_rs::epics_test]
async fn a_group_takes_the_value_and_the_delay_an_earlier_one_put() {
    let db = build(
        r#"
record(seq, "S") {
    field(DOL0,"7") field(LNK0,"S.DO2 NPP")
    field(DOL1,"0") field(LNK1,"S.DLY2 NPP")
    field(DO2,"1") field(DLY2,"1000") field(LNK2,"T.VAL NPP")
}
record(ao, "T") {}
"#,
    )
    .await;
    process(&db).await;
    finished(&db, "group 2 waits the 1000 s DLY2 no longer holds").await;
    assert_eq!(val(&db, "T"), 7.0);
}

/// The step must not write to the record LNK0 named when S started, nor wait
/// for its lock: that record is in no lock set with S any more.
#[epics_macros_rs::epics_test]
async fn a_link_repointed_during_the_delay_is_the_one_written() {
    let db = build(
        r#"
record(seq, "S") { field(DOL0,"7") field(LNK0,"OLD.VAL NPP") }
record(ao, "OLD") { field(VAL,"1") }
record(ao, "NEW") {}
"#,
    )
    .await;
    // A put slower than the delay says nothing: again, with a longer one.
    for delay in [1.0, 4.0, 16.0] {
        for (field, value) in [
            ("LNK0", EpicsValue::String("OLD.VAL NPP".into())),
            ("DLY0", EpicsValue::Double(delay)),
        ] {
            db.put_record_field_from_ca_no_notify("S", field, value)
                .await
                .unwrap();
        }
        process(&db).await;
        db.put_record_field_from_ca_no_notify("S", "LNK0", EpicsValue::String("NEW.VAL".into()))
            .await
            .unwrap();
        let (holding, is_held) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let holder = {
            let db = db.clone();
            std::thread::spawn(move || {
                let _hold = db.lock_record("OLD");
                holding.send(()).unwrap();
                let _ = released.recv();
            })
        };
        is_held.recv().unwrap();
        let in_time = is_active(&db);
        finished(&db, "S waits for OLD").await;
        drop(release);
        holder.join().unwrap();
        if in_time {
            assert_eq!((val(&db, "NEW"), val(&db, "OLD")), (7.0, 1.0));
            return;
        }
    }
    panic!("no put reached S within its delay");
}
