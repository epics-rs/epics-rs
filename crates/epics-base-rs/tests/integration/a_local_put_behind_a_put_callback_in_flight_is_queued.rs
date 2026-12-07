//! A put on a `create_channel` channel that cannot start while the channel's
//! put callback is in flight waits its turn and is then issued, as C's caller
//! blocks in `dbPutNotifyBlocker` (`dbPutNotifyBlocker.cpp:135-161`). On a
//! thread that cannot block (the current-thread runtime `epics_test` builds on
//! the tokio backend) it is queued and its completion returned.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

const DB: &str = r#"
record(calcout, "CO") { field(CALC, "A") field(ODLY, "0.4") }
"#;

#[epics_macros_rs::epics_test]
async fn a_put_behind_a_put_callback_in_flight_is_issued_in_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    let chan = db.ca_client().create_channel("CO.A").await.expect("CO.A");

    let first = chan
        .put(EpicsValue::Double(1.0), true)
        .await
        .expect("the first put callback")
        .expect("a put callback's completion");
    // Driven as every caller drives it: the channel's blocker is released
    // when it settles.
    let first = Reactor::current().expect("a reactor").spawn(first);
    let second = chan
        .put(EpicsValue::Double(2.0), true)
        .await
        .expect("a put callback behind one in flight")
        .expect("a put callback's completion");
    let third = chan
        .put(EpicsValue::Double(3.0), false)
        .await
        .expect("a plain put behind a waiting put callback");

    first.await.unwrap().expect("the first completion");
    second.await.expect("the second completion");
    if let Some(third) = third {
        third.await.expect("the plain put's completion");
    }
    assert_eq!(
        db.get_pv("CO.A").unwrap(),
        EpicsValue::Double(3.0),
        "the puts land in the order they were made"
    );
}

/// One whose completion is dropped, as `motorUtil` and saveData drop a plain
/// put's, is still issued.
#[epics_macros_rs::epics_test]
async fn a_queued_put_whose_completion_is_dropped_still_lands() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    let chan = db.ca_client().create_channel("CO.A").await.expect("CO.A");

    let first = chan
        .put(EpicsValue::Double(1.0), true)
        .await
        .expect("the first put callback")
        .expect("a put callback's completion");
    let first = Reactor::current().expect("a reactor").spawn(first);
    drop(
        chan.put(EpicsValue::Double(2.0), true)
            .await
            .expect("a put callback behind one in flight"),
    );
    drop(
        chan.put(EpicsValue::Double(3.0), false)
            .await
            .expect("a plain put behind it"),
    );

    first.await.unwrap().expect("the first completion");
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while db.get_pv("CO.A").unwrap() != EpicsValue::Double(3.0) {
        assert!(
            std::time::Instant::now() < deadline,
            "CO.A never reached 3.0: {:?}",
            db.get_pv("CO.A")
        );
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}
