//! A task waiting on an in-process channel's next connection change, which
//! never comes (`dbChannelIO` never disconnects), keeps what it holds. The
//! exec backend drops a task no waker reaches, and with it the subscription
//! the task held, which then delivers nothing.

use std::collections::HashMap;
use std::sync::{Arc, mpsc};
use std::time::{Duration, Instant};

use epics_base_rs::server::database::{Connection, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};
use fact_budget::FACT_BUDGET;

async fn ioc() -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .db_string(
            "record(ao, \"B\") { field(VAL, \"1.5\") }\n",
            &HashMap::new(),
        )
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

/// The next value the subscription delivered.
async fn next_value(values: &mpsc::Receiver<f64>) -> Option<f64> {
    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    loop {
        match values.try_recv() {
            Ok(v) => return Some(v),
            Err(mpsc::TryRecvError::Disconnected) => return None,
            Err(mpsc::TryRecvError::Empty) if Instant::now() < deadline => {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await
            }
            Err(mpsc::TryRecvError::Empty) => panic!("no value in {FACT_BUDGET:?}"),
        }
    }
}

#[epics_macros_rs::epics_test]
async fn a_task_waiting_on_an_in_process_channel_keeps_its_subscription() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let ctx = db.ca_client();
    let (tx, values) = mpsc::channel();
    let in_task = ctx.clone();
    let _task = ctx
        .spawn(async move {
            let chan = in_task.create_channel("B").await.expect("B is served");
            assert_eq!(chan.next_connection().await, Some(Connection::Connected));
            let mask = (EventMask::VALUE | EventMask::ALARM).bits();
            let callback = Box::new(move |event: epics_base_rs::error::CaResult<_>| {
                let s: epics_base_rs::server::snapshot::Snapshot =
                    event.expect("an in-process channel has no error event");
                let _ = tx.send(s.value.to_f64().unwrap());
            });
            let _subscription = chan
                .subscribe(DBR_DOUBLE, 1, mask, callback)
                .await
                .expect("subscribe B");
            chan.next_connection().await
        })
        .expect("the database captured a reactor");

    assert_eq!(next_value(&values).await, Some(1.5), "the first event");
    db.put_record_field_from_ca_no_notify("B", "VAL", EpicsValue::Double(2.5))
        .await
        .unwrap();
    assert_eq!(next_value(&values).await, Some(2.5), "a later event");
}
