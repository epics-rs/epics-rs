//! Delivering a context's events with a record's lock held neither waits for
//! `CAC-event`'s turn, whose holder reads a `DBR_CTRL` event's record under
//! that record's lock, nor takes the turn, whose next record another lock's
//! holder may have: the events land once the lock is free.

use std::collections::HashMap;
use std::sync::{Arc, Barrier, Mutex, mpsc};
use std::thread;

use epics_base_rs::server::database::{CaClientContext, InProcessSubscription, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DBR_CTRL_DOUBLE, DBR_DOUBLE, EpicsValue};

const DB: &str = r#"
record(ao, "B") {}
record(ao, "C") {}
record(ao, "D") {}
"#;

async fn ioc() -> Arc<PvDatabase> {
    let ioc = IocBuilder::new()
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

/// Each value of a record after its first.
type Landed = mpsc::Receiver<f64>;

fn monitor(ctx: &CaClientContext, record: &str, dbr: u16) -> (InProcessSubscription, Landed) {
    let (landed_tx, landed) = mpsc::channel();
    let sub = ctx
        .create_in_process(record)
        .expect(record)
        .subscribe(dbr, 1, EventMask::VALUE.bits(), move |s| {
            let _ = landed_tx.send(s.unwrap().value.to_f64().unwrap());
        })
        .unwrap();
    assert_eq!(next(&landed, "the first event"), 0.0);
    (sub, landed)
}

fn next(landed: &Landed, what: &str) -> f64 {
    landed.recv_timeout(fact_budget::FACT_BUDGET).expect(what)
}

fn put(ctx: &CaClientContext, record: &str, value: f64) {
    let chan = ctx.create_in_process(record).expect(record);
    chan.put(EpicsValue::Double(value)).unwrap();
}

/// `CAC-event` of `ctx` in a callback of record `C`, so with the turn, until
/// the returned sender sends.
fn hold_cac_event(ctx: &CaClientContext) -> (InProcessSubscription, mpsc::Sender<()>) {
    let (entered_tx, entered) = mpsc::channel();
    let (release, released) = mpsc::channel::<()>();
    let released = Mutex::new(released);
    let sub = ctx
        .create_in_process("C")
        .unwrap()
        .subscribe(DBR_DOUBLE, 1, EventMask::VALUE.bits(), move |_| {
            entered_tx.send(()).unwrap();
            let _ = released.lock().unwrap().recv();
        })
        .unwrap();
    entered
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("CAC-event in the callback");
    (sub, release)
}

/// Ends the process of a test whose threads wait on each other: nothing may
/// join them.
fn stuck(what: &str) -> ! {
    epics_base_rs::stderr_println!("{what} did not return");
    std::process::abort()
}

/// On a thread holding `B`'s lock, for `both` `D`'s too: `under`, then a
/// delivery as `CAC-event` goes on in its turn, which must return, and one
/// more without the lock, after which every event has landed.
fn deliver_under_the_lock(
    db: &Arc<PvDatabase>,
    ctx: &CaClientContext,
    both: bool,
    under: impl FnOnce() + Send + 'static,
) {
    let (_c, release) = hold_cac_event(ctx);
    let (returned_tx, returned) = mpsc::channel();
    let (db, ctx) = (db.clone(), ctx.clone());
    let holder = thread::spawn(move || {
        let one = (!both).then(|| db.lock_instance(&db.get_record("B").unwrap()));
        let both = both.then(|| db.lock_records(["B", "D"]));
        under();
        release.send(()).unwrap();
        ctx.events().deliver().unwrap();
        returned_tx.send(()).unwrap();
        drop((one, both));
        ctx.events().deliver().unwrap();
    });
    if returned.recv_timeout(fact_budget::FACT_BUDGET).is_err() {
        stuck("the delivery under the lock");
    }
    holder.join().unwrap();
}

fn values(landed: &Landed) -> Vec<f64> {
    landed.try_iter().collect()
}

/// `CAC-event` waits for the held lock to read `B`'s events under it: they
/// land after it, once and in order.
#[epics_macros_rs::epics_test]
async fn a_delivery_returns_while_an_event_waits_for_the_lock() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let ctx = db.ca_client();
    let (_b, landed) = monitor(&ctx, "B", DBR_CTRL_DOUBLE);
    for (both, first) in [(false, 1), (true, 11)] {
        let putter = ctx.clone();
        deliver_under_the_lock(&db, &ctx, both, move || {
            for v in first..first + 3 {
                put(&putter, "B", f64::from(v));
            }
        });
        assert_eq!(
            values(&landed),
            [first, first + 1, first + 2].map(f64::from)
        );
    }
}

/// `CAC-event` waits for a put of the context to `D` to end, and the put for
/// the held lock.
#[epics_macros_rs::epics_test]
async fn a_delivery_returns_while_a_put_waits_for_the_lock() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let ctx = db.ca_client();
    let (_d, landed) = monitor(&ctx, "D", DBR_DOUBLE);
    let (chan, putters_db) = (ctx.create_in_process("D").unwrap(), db.clone());
    deliver_under_the_lock(&db, &ctx, false, move || {
        let (issued_tx, issued) = mpsc::channel();
        thread::spawn(move || {
            let put = chan.put_callback(EpicsValue::Double(1.0), |_done| {
                issued_tx.send(()).unwrap();
                let b = putters_db.get_record("B").unwrap();
                drop(putters_db.lock_instance(&b));
            });
            put.unwrap();
        });
        issued.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    });
    assert_eq!(values(&landed), [1.0]);
}

/// Dropped by `CAC-event` after its turn: holds that thread, the turn free.
struct HoldsOutsideTheTurn {
    entered: mpsc::Sender<()>,
    released: Mutex<mpsc::Receiver<()>>,
}

impl Drop for HoldsOutsideTheTurn {
    fn drop(&mut self) {
        self.entered.send(()).unwrap();
        let _ = self.released.get_mut().unwrap().recv();
    }
}

/// A free turn is not taken either: another record's event would be read
/// under this lock.
#[epics_macros_rs::epics_test]
async fn a_lock_holder_leaves_a_free_turn_to_cac_event() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let ctx = db.ca_client();
    let (_d, landed) = monitor(&ctx, "D", DBR_DOUBLE);
    let (entered_tx, entered) = mpsc::channel();
    let (release, released) = mpsc::channel();
    let last = HoldsOutsideTheTurn {
        entered: entered_tx,
        released: Mutex::new(released),
    };
    let slot = Arc::new(Mutex::new(None::<InProcessSubscription>));
    let own = slot.clone();
    let c = ctx.create_in_process("C").unwrap();
    let sub = c.subscribe(DBR_DOUBLE, 1, EventMask::VALUE.bits(), move |s| {
        let _outlives_the_subscription = &last;
        if s.unwrap().value.to_f64() == Some(1.0) {
            drop(own.lock().unwrap().take());
        }
    });
    *slot.lock().unwrap() = Some(sub.unwrap());
    put(&ctx, "C", 1.0);
    entered.recv_timeout(fact_budget::FACT_BUDGET).unwrap();

    let held = db.lock_instance(&db.get_record("B").unwrap());
    put(&ctx, "D", 1.0);
    ctx.events().deliver().unwrap();
    assert!(values(&landed).is_empty(), "delivered by the lock's holder");
    release.send(()).unwrap();
    // `D`'s lock is free, so its event lands with `B`'s still held.
    assert_eq!(next(&landed, "D's event"), 1.0);
    drop(held);
}

/// Two holders, each delivering with an event of the other's record queued.
#[epics_macros_rs::epics_test]
async fn two_lock_holders_deliver_past_each_other() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = ioc().await;
    let ctx = db.ca_client();
    let monitors = ["B", "C"].map(|record| monitor(&ctx, record, DBR_CTRL_DOUBLE));
    let step = Arc::new(Barrier::new(2));
    let (returned_tx, returned) = mpsc::channel();
    for record in ["B", "C"] {
        let (db, ctx) = (db.clone(), ctx.clone());
        let (step, returned) = (step.clone(), returned_tx.clone());
        thread::spawn(move || {
            let held = db.lock_instance(&db.get_record(record).unwrap());
            put(&ctx, record, 1.0);
            step.wait();
            ctx.events().deliver().unwrap();
            returned.send(()).unwrap();
            // Neither lock is given back before both have returned.
            step.wait();
            drop(held);
        });
    }
    for _ in 0..2 {
        if returned.recv_timeout(fact_budget::FACT_BUDGET).is_err() {
            stuck("a delivery under one of two locks");
        }
    }
    for (_sub, landed) in &monitors {
        assert_eq!(next(landed, "the event after the lock"), 1.0);
        ctx.events().deliver().unwrap();
        assert!(values(landed).is_empty(), "landed twice");
    }
}
