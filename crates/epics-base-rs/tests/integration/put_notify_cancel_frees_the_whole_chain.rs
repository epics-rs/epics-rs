//! C `dbNotifyCancel` (`dbNotify.c:385-430`) frees EVERY record a dead
//! put-notify owns, not just the one it was issued against:
//!
//! ```c
//! case notifyRestartInProgress:
//! case notifyProcessInProgress:
//!     { /*Take all records out of wait list */
//!         while ((ppnrWait = ellFirst(&pnotifyPvt->waitList))) {
//!             ellSafeDelete(&pnotifyPvt->waitList, &ppnrWait->waitNode);
//!             restartCheck(ppnrWait);          /* :430 */
//!         }
//!     }
//!     if (precord->ppn == ppn) restartCheck(precord->ppnr);   /* :434 */
//! ```
//!
//! The chain target is the case that matters, because the record whose cycle
//! never ends is exactly the one that keeps a dead set: a `busy` at VAL=1
//! withholds `recGblFwdLink` by contract (`busyRecord.c:271`), so its
//! membership outlives the client that started the chain and nothing else
//! would ever free it.

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ProcessCompletion;
use epics_base_rs::server::records::busy::BusyRecord;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(bo, "A") { field(FLNK,"B") }
record(busy, "B") { field(ZNAM,"Done") field(ONAM,"Busy") }
"#;

async fn build() -> std::sync::Arc<PvDatabase> {
    IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(DB, &std::collections::HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0
}

async fn answered(put: ProcessCompletion) {
    let put = put.into_handle().expect("the client is still waiting");
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, put)
        .await
        .expect("a put still waited for is answered")
        .expect("the cancel replays the queued put, it does not drop it");
}

/// A put-notify on A reaches B through the forward link; B joins the wait-set
/// (C `dbNotifyAdd`) and then declines its own tail because it is a `busy` at
/// VAL=1, so it keeps the membership. The client gives up.
///
/// The next put addressed to B must land. It did not while the release could
/// only reach the ENTRY record: B's slot held a set nobody could answer, so
/// the put queued on B's restart list behind a completion that could never
/// arrive and wrote nothing.
#[epics_macros_rs::epics_test]
async fn a_dead_notify_frees_its_chain_target() {
    let db = build().await;
    let b = db.get_record("B").unwrap();

    // Park B at VAL=1 with a plain caput, so it has no notify slot of its own.
    db.put_record_field_from_ca_no_notify("B", "VAL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    assert_eq!(b.read().record.get_field("VAL"), Some(EpicsValue::Enum(1)));

    let held = db
        .put_record_field_from_ca("A", "VAL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    assert!(
        !held.is_sync(),
        "B withholds recGblFwdLink at VAL=1, so the chain has not settled"
    );
    assert!(
        b.read().has_notify(),
        "B joined A's wait-set through the forward link"
    );
    drop(held); // the client gives up and exits

    db.put_record_field_from_ca("B", "VAL", EpicsValue::Double(0.0))
        .await
        .unwrap();
    assert_eq!(
        b.read().record.get_field("VAL"),
        Some(EpicsValue::Enum(0)),
        "the write to the chain target must land"
    );
}

/// The case only a teardown call closes: a SECOND client is already queued on
/// the record's restart list when the first dies. Nothing then arrives to test
/// ownership, so a release that runs only at the next arrival never runs at
/// all and the queued client waits forever.
///
/// Dropping the handle is all a CA connection with a busy put-callback does
/// when it goes away (C `rsrvFreePutNotify`, `camessage.c:1630-1638`); C's
/// `restartCheck` then hands the record to the queued client.
#[epics_macros_rs::epics_test]
async fn a_cancel_hands_the_record_to_the_queued_client() {
    let db = build().await;
    let b = db.get_record("B").unwrap();

    // Client 1 leaves B at VAL=1, so its callback is withheld and it owns B.
    let first = db
        .put_record_field_from_ca("B", "VAL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    assert!(!first.is_sync(), "VAL=1 withholds the callback");
    assert!(b.read().has_notify());

    // Client 2 arrives while client 1 still owns the record: C
    // `processNotifyCommon` tests ownership above `putCallback`
    // (`dbNotify.c:213-219`), so this writes nothing and queues.
    let second = db
        .put_record_field_from_ca("B", "VAL", EpicsValue::Double(0.0))
        .await
        .unwrap();
    assert!(!second.is_sync(), "queued behind client 1");
    assert_eq!(
        b.read().record.get_field("VAL"),
        Some(EpicsValue::Enum(1)),
        "a queued put-notify writes nothing until it is replayed"
    );

    drop(first); // the CA connection goes away with its put-callback busy
    answered(second).await;
    assert_eq!(
        b.read().record.get_field("VAL"),
        Some(EpicsValue::Enum(0)),
        "restartCheck hands the record to the queued client"
    );
}

/// The queued client may wait on a chain target while the entry record has
/// long completed: C takes the notify out of every record of its own wait list
/// (`dbNotify.c:428-430`), wherever the entry record is by then.
#[epics_macros_rs::epics_test]
async fn a_cancel_hands_on_a_chain_target_whose_entry_has_moved_on() {
    for entry_retaken in [false, true] {
        let db = build().await;
        let b = db.get_record("B").unwrap();
        db.put_record_field_from_ca_no_notify("B", "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        let first = db
            .put_record_field_from_ca("A", "VAL", EpicsValue::Double(1.0))
            .await
            .unwrap();
        assert!(!first.is_sync(), "B withholds the callback at VAL=1");
        assert!(
            !db.get_record("A").unwrap().read().has_notify(),
            "A has completed"
        );
        let second = db
            .put_record_field_from_ca("B", "VAL", EpicsValue::Double(0.0))
            .await
            .unwrap();
        assert!(!second.is_sync(), "queued behind the first client's chain");
        let third = if entry_retaken {
            Some(
                db.put_record_field_from_ca("A", "VAL", EpicsValue::Double(0.0))
                    .await
                    .unwrap(),
            )
        } else {
            None
        };

        drop(first);
        answered(second).await;
        assert_eq!(b.read().record.get_field("VAL"), Some(EpicsValue::Enum(0)));
        if let Some(third) = third
            && !third.is_sync()
        {
            answered(third).await;
        }
    }
}

/// The records of one dead set may sit in separate lock sets, their link
/// cleared since. Whoever holds one of them must not wait for another: two
/// put-callbacks arriving at both ends would hold each other for good.
#[epics_macros_rs::epics_test]
async fn a_cancelled_set_over_two_lock_sets_is_given_up_without_both_locks() {
    let db = IocBuilder::new()
        .db_string(
            r#"
record(seq, "S") {
    field(DOL1,"1") field(LNK1,"C.PROC PP")
    field(DLY2,"1000") field(DOL2,"1") field(LNK2,"X.VAL NPP")
}
record(calcout, "C") { field(CALC,"A") field(ODLY,"1000") }
record(ao, "X") {}
"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let first = db
        .put_record_field_from_ca("S", "PROC", EpicsValue::Long(1))
        .await
        .unwrap();
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !["S", "C"]
        .iter()
        .all(|name| db.get_record(name).unwrap().read().has_notify())
    {
        assert!(std::time::Instant::now() < deadline, "S and C both wait");
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
    }
    db.put_record_field_from_ca_no_notify("S", "LNK1", EpicsValue::String("".into()))
        .await
        .unwrap();

    for (held, put_to, first) in [("C", "S", Some(first)), ("S", "C", None)] {
        let (holding, is_held) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let holder = {
            let db = db.clone();
            std::thread::spawn(move || {
                let _hold = db.lock_record(held);
                holding.send(()).unwrap();
                let _ = released.recv();
            })
        };
        is_held.recv().unwrap();
        let putter = {
            let db = db.clone();
            std::thread::spawn(move || {
                drop(first);
                epics_base_rs::runtime::task::test_block_on(async {
                    db.put_record_field_from_ca(put_to, "DESC", EpicsValue::String("x".into()))
                        .await
                        .unwrap()
                        .is_sync()
                })
            })
        };
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !putter.is_finished() {
            assert!(
                std::time::Instant::now() < deadline,
                "the put to {put_to} waits for {held}"
            );
            epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
        }
        drop(release);
        holder.join().unwrap();
        assert!(!putter.join().unwrap(), "{put_to} is still active");
    }
}

/// A record removed at run time ends the set it is on, as a client that
/// leaves does: a put queued behind another record of that set is next, also
/// where a link's put started the set and no client is there to cancel it.
#[epics_macros_rs::epics_test]
async fn removing_a_record_hands_on_the_others_of_its_set() {
    let db = IocBuilder::new()
        .register_record_type("busy", || Box::new(BusyRecord::default()))
        .db_string(
            r#"
record(ao, "SRC") { field(OUT,"F.PROC PP") }
record(fanout, "F") { field(LNK1,"C") field(LNK2,"B") }
record(calcout, "C") { field(CALC,"A") field(ODLY,"1000") }
record(busy, "B") { field(ZNAM,"Done") field(ONAM,"Busy") }
"#,
            &std::collections::HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let b = db.get_record("B").unwrap();
    db.put_record_field_from_ca_no_notify("B", "VAL", EpicsValue::Double(1.0))
        .await
        .unwrap();
    let link_put = db
        .put_link_notify("SRC", "OUT", EpicsValue::Double(1.0))
        .await
        .expect("SRC has an output link");
    assert!(b.read().has_notify(), "B withholds the callback at VAL=1");
    let queued = db
        .put_record_field_from_ca("B", "VAL", EpicsValue::Double(0.0))
        .await
        .unwrap();
    assert!(!queued.is_sync(), "queued behind the link's put");

    assert!(db.remove_record("C").await);
    assert!(link_put.await.is_err(), "C never completes");
    answered(queued).await;
    assert_eq!(b.read().record.get_field("VAL"), Some(EpicsValue::Enum(0)));
}
