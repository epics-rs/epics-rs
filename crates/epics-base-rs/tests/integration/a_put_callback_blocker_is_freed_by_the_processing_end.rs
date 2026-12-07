//! A `create_channel` put callback behind one in flight, from a runtime
//! thread, a plain thread and a facility thread. C's caller blocks in
//! `dbPutNotifyBlocker::initiatePutNotify` (`dbPutNotifyBlocker.cpp:135-161`)
//! until that put's processing ends, and the callback thread's
//! `putNotifyCompletion` releases it (`:105-133`) whatever the first put's
//! caller does with its callback.

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{CallbackPriority, Reactor, block_on_sync, spawn_background};
use epics_base_rs::server::database::{ClientChannel, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};

const DB: &str = r#"
record(calcout, "CO") { field(CALC, "A") field(ODLY, "0.4") }
"#;

async fn open() -> (Arc<PvDatabase>, Arc<dyn ClientChannel>) {
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    let chan = db.ca_client().create_channel("CO.A").await.expect("CO.A");
    (db, chan)
}

/// Wait for a std thread without blocking the runtime it needs.
async fn join<T>(t: std::thread::JoinHandle<T>) -> T {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !t.is_finished() {
        assert!(Instant::now() < deadline, "thread never finished");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
    t.join().unwrap()
}

/// The first put callback's completion held unpolled: the second (queued on
/// a runtime thread, blocking in the call on the exec backend's test thread)
/// is issued once the first's processing (ODLY 0.4 s) ends and completes
/// after its own.
#[epics_macros_rs::epics_test]
async fn a_second_put_callback_behind_a_held_completion_completes() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, chan) = open().await;
    let first = chan.put(EpicsValue::Double(1.0), true).await;
    let t0 = Instant::now();
    let second = chan
        .put(EpicsValue::Double(2.0), true)
        .await
        .expect("second")
        .expect("completion");
    let done = second.await;
    let waited = t0.elapsed();
    drop(first);
    assert_eq!(done, Ok(()), "after {waited:?}");
    assert!(
        (Duration::from_millis(600)..Duration::from_secs(5)).contains(&waited),
        "completed after {waited:?}; the two processings take 0.8 s"
    );
    assert_eq!(db.get_pv("CO.A").unwrap(), EpicsValue::Double(2.0));
}

/// A plain thread that issues two put callbacks, holding the first's
/// completion as a C caller holds its callback (`ca_array_put_callback`
/// returns; the callback runs later). C's second call waits out the first's
/// processing and is issued.
#[epics_macros_rs::epics_test]
async fn a_plain_thread_second_put_callback_is_issued_once_the_first_processing_ends() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (_db, chan) = open().await;
    let c = Arc::clone(&chan);
    let plain = std::thread::spawn(move || {
        let first =
            block_on_sync(c.put(EpicsValue::Double(1.0), true)).expect("plain thread blocks");
        let t0 = Instant::now();
        let second =
            block_on_sync(c.put(EpicsValue::Double(2.0), true)).expect("plain thread blocks");
        let waited = t0.elapsed();
        drop(first);
        (waited, second.map(|s| s.is_some()))
    });
    let (waited, second) = join(plain).await;
    assert_eq!(
        second,
        Ok(true),
        "the second put callback was not issued (after {waited:?})"
    );
    assert!(
        waited < Duration::from_secs(5),
        "issued only after {waited:?}; the first's processing ended at 0.4 s"
    );
}

/// The first put callback's completion dropped at once: its processing
/// still holds the blocker, so a plain thread's put callback waits for it.
#[epics_macros_rs::epics_test]
async fn a_dropped_completion_holds_the_blocker_until_its_processing_ends() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, chan) = open().await;
    drop(
        chan.put(EpicsValue::Double(1.0), true)
            .await
            .expect("first"),
    );
    let c = Arc::clone(&chan);
    let plain = std::thread::spawn(move || {
        let t0 = Instant::now();
        let put = block_on_sync(c.put(EpicsValue::Double(2.0), true)).expect("plain thread blocks");
        let waited = t0.elapsed();
        let done = put.map(|d| d.map(|d| block_on_sync(d).expect("plain thread blocks")));
        (waited, done)
    });
    let (waited, done) = join(plain).await;
    assert!(
        waited >= Duration::from_millis(200),
        "issued before the first's processing ended: {waited:?}"
    );
    assert_eq!(done, Ok(Some(Ok(()))));
    assert_eq!(db.get_pv("CO.A").unwrap(), EpicsValue::Double(2.0));
}

/// A plain thread's put callback behind one in flight (driven by its
/// caller) waits for it, is issued, and lands after it; a get from the same
/// thread answers.
#[epics_macros_rs::epics_test]
async fn a_plain_thread_put_callback_behind_a_driven_one_waits_and_lands() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, chan) = open().await;
    let first = chan
        .put(EpicsValue::Double(1.0), true)
        .await
        .expect("first")
        .expect("completion");
    let first = Reactor::current().expect("reactor").spawn(first);
    let c = Arc::clone(&chan);
    let plain = std::thread::spawn(move || {
        let t0 = Instant::now();
        let put = block_on_sync(c.put(EpicsValue::Double(2.0), true)).expect("plain thread blocks");
        let waited = t0.elapsed();
        let done = put.map(|d| d.map(|d| block_on_sync(d).expect("plain thread blocks")));
        let got = block_on_sync(c.get(DBR_DOUBLE, 1)).expect("plain thread blocks");
        (waited, done, got)
    });
    first.await.unwrap().expect("first completion");
    let (waited, done, got) = join(plain).await;
    assert!(
        waited >= Duration::from_millis(200),
        "issued before the first's processing ended: {waited:?}"
    );
    assert_eq!(done, Ok(Some(Ok(()))));
    assert_eq!(got.expect("get").value.to_f64(), Some(2.0));
    assert_eq!(db.get_pv("CO.A").unwrap(), EpicsValue::Double(2.0));
}

/// A facility thread (not plain, no runtime) queues its puts behind the put
/// callback in flight, and they land in its order.
#[epics_macros_rs::epics_test]
async fn a_facility_thread_put_behind_a_driven_put_callback_lands_in_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, chan) = open().await;
    let first = chan
        .put(EpicsValue::Double(1.0), true)
        .await
        .expect("first")
        .expect("completion");
    let first = Reactor::current().expect("reactor").spawn(first);
    let c = Arc::clone(&chan);
    let bg = spawn_background(CallbackPriority::Medium, async move {
        let second = c.put(EpicsValue::Double(2.0), true).await;
        let third = c.put(EpicsValue::Double(3.0), false).await;
        let second = match second {
            Ok(Some(done)) => done.await,
            other => Err(format!("second: {:?}", other.map(|o| o.is_some()))),
        };
        let third = match third {
            Ok(Some(done)) => done.await,
            Ok(None) => Ok(()),
            Err(e) => Err(e),
        };
        (second, third)
    });
    first.await.unwrap().expect("first completion");
    let (second, third) = epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, bg)
        .await
        .expect("facility future never ended")
        .expect("facility join");
    assert_eq!(second, Ok(()));
    assert_eq!(third, Ok(()));
    assert_eq!(db.get_pv("CO.A").unwrap(), EpicsValue::Double(3.0));
}
