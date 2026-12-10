// RTEMS-EXEC-MODEL-ALLOW(1): a multi-thread-flavored tokio test — the held transaction has to hand its only worker's queue to another thread.
//! A transaction held through `put_many_locked` may block, as record support
//! may, without holding up the tasks queued on the worker it runs on.

use std::sync::Arc;

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::records::ao::AoRecord;

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_task_queued_before_a_held_transaction_runs_while_it_holds() {
    let db = Arc::new(PvDatabase::new());
    db.add_record("HT", Box::new(AoRecord::new(0.0)))
        .await
        .unwrap();
    tokio::spawn(async move {
        let (tx, rx) = std::sync::mpsc::channel();
        let queued = tokio::spawn(async move { tx.send(()).unwrap() });
        db.put_many_locked(&["HT"], 0, |_| rx.recv_timeout(fact_budget::FACT_BUDGET))
            .expect("the queued task never ran while the transaction held its gate");
        queued.await.unwrap();
    })
    .await
    .unwrap();
}
