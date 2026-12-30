//! An in-process put holds back what it posts on its own record until it
//! returns, as C's `dbChannelIO::write` is ordinarily back in its caller
//! before `CAC-event` runs. A put stuck in its record's processing holds up
//! no other record's monitor of the context; C's `CAC-event` waits on the
//! record's whole lockset only because it reads under `dbScanLock`
//! (`db_access.c:158`).

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::time::Duration;

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::{
    CaClientContext, InProcessChannel, InProcessSubscription, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::{DBR_DOUBLE, EpicsValue};

const DB: &str = r#"
record(ao, "A") { field(FLNK, "S") }
record(sub, "S") { field(SNAM, "hold") }
record(ao, "B") {}
"#;

/// How long a callback the put should hold back is given to run anyway.
const SETTLE: Duration = Duration::from_millis(300);

/// `S`'s subroutine: each call reports it is in and waits to be released.
#[derive(Default)]
struct Gate {
    state: Mutex<(bool, bool)>,
    changed: Condvar,
}

impl Gate {
    fn hold(&self) {
        let mut state = self.state.lock().unwrap();
        state.0 = true;
        self.changed.notify_all();
        let _ = self
            .changed
            .wait_timeout_while(state, fact_budget::FACT_BUDGET, |s| !s.1)
            .unwrap();
    }

    fn until_held(&self) {
        let state = self.state.lock().unwrap();
        let (state, _) = self
            .changed
            .wait_timeout_while(state, fact_budget::FACT_BUDGET, |s| !s.0)
            .unwrap();
        assert!(state.0, "S's subroutine never ran");
    }

    fn release(&self) {
        self.state.lock().unwrap().1 = true;
        self.changed.notify_all();
    }
}

/// Releases the gate on every exit, so a failed assertion stops no put.
struct Release<'a>(&'a Gate);

impl Drop for Release<'_> {
    fn drop(&mut self) {
        self.0.release();
    }
}

async fn ioc(gate: &Arc<Gate>) -> Arc<PvDatabase> {
    let gate = gate.clone();
    let ioc = IocBuilder::new()
        .register_subroutine("hold", move |_| {
            gate.hold();
            Ok(0)
        })
        .db_string(DB, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

fn open(ctx: &CaClientContext, name: &str) -> InProcessChannel {
    ctx.create_in_process(name).expect(name)
}

/// A subscription whose values past its first reach `value`.
fn monitor(
    chan: &InProcessChannel,
    value: impl Fn(f64) + Send + Sync + 'static,
) -> InProcessSubscription {
    let mask = (EventMask::VALUE | EventMask::ALARM).bits();
    let (first, got_first) = mpsc::channel();
    let first = Mutex::new(Some(first));
    let sub = chan
        .subscribe(DBR_DOUBLE, 1, mask, move |s| {
            let v = s.unwrap().value.to_f64().unwrap();
            match first.lock().unwrap().take() {
                Some(first) => first.send(()).unwrap(),
                None => value(v),
            }
        })
        .unwrap();
    got_first.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    sub
}

/// While a put on `S` is held inside `S`'s processing, a value posted on
/// `B` reaches the context's monitor of `B`.
#[epics_macros_rs::epics_test]
async fn a_monitor_lands_while_a_put_on_another_record_is_held() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let gate = Arc::new(Gate::default());
    let db = ioc(&gate).await;
    let ctx = db.ca_client();
    std::thread::scope(|s| {
        let release = Release(&gate);
        let (values, b_values) = mpsc::channel();
        let _b = monitor(&open(&ctx, "B"), move |v| values.send(v).unwrap());
        let proc = open(&ctx, "S.PROC");
        let putter = s.spawn(move || proc.put(EpicsValue::Short(1)));
        gate.until_held();
        s.spawn(|| {
            let post = db.put_record_field_from_ca_no_notify("B", "VAL", EpicsValue::Double(5.0));
            block_on_sync(post).expect("a plain thread blocks").unwrap();
        });
        assert_eq!(
            b_values.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(5.0),
            "B's monitor while the put on S is held"
        );
        drop(release);
        putter.join().unwrap().unwrap();
    });
}

/// A put's own post on its record, through another channel of the record,
/// does not reach the context's monitor while the put is held in its
/// forward link after posting; it does once the put is released.
#[epics_macros_rs::epics_test]
async fn a_puts_own_record_monitor_waits_for_the_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let gate = Arc::new(Gate::default());
    let db = ioc(&gate).await;
    let ctx = db.ca_client();
    std::thread::scope(|s| {
        let release = Release(&gate);
        let (values, a_values) = mpsc::channel();
        let _a = monitor(&open(&ctx, "A"), move |v| values.send(v).unwrap());
        let put = open(&ctx, "A");
        let putter = s.spawn(move || put.put(EpicsValue::Double(1.0)));
        gate.until_held();
        assert!(
            a_values.recv_timeout(SETTLE).is_err(),
            "A's monitor while its put is held"
        );
        drop(release);
        putter.join().unwrap().unwrap();
        assert_eq!(a_values.recv_timeout(fact_budget::FACT_BUDGET), Ok(1.0));
    });
}

/// The same for a put through a channel `create_channel` opened, as
/// sscan's `saveData` and motor's `motorUtil` put.
#[epics_macros_rs::epics_test]
async fn a_create_channel_puts_own_record_monitor_waits_for_the_put() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let gate = Arc::new(Gate::default());
    let db = ioc(&gate).await;
    let ctx = db.ca_client();
    let put = ctx.create_channel("A").await.expect("A");
    std::thread::scope(|s| {
        let release = Release(&gate);
        let (values, a_values) = mpsc::channel();
        let _a = monitor(&open(&ctx, "A"), move |v| values.send(v).unwrap());
        let putter = s.spawn(move || block_on_sync(put.put(EpicsValue::Double(1.0), false)));
        gate.until_held();
        // absence-window: `CAC-event` waits on the held put with the entry
        // taken, so no later event of the context can mark the wait.
        assert!(
            a_values.recv_timeout(SETTLE).is_err(),
            "A's monitor while its put is held"
        );
        drop(release);
        let put = putter
            .join()
            .unwrap()
            .expect("a plain thread blocks")
            .expect("issued");
        assert!(put.is_none(), "a plain put has no completion");
        assert_eq!(a_values.recv_timeout(fact_budget::FACT_BUDGET), Ok(1.0));
    });
}

/// A put callback whose `issued` delivers the context's events, its own
/// record's value queued, returns, and that value lands after it.
#[epics_macros_rs::epics_test]
async fn delivering_inside_a_put_callbacks_issued_returns() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let gate = Arc::new(Gate::default());
    let db = ioc(&gate).await;
    let ctx = db.ca_client();
    let (values, b_values) = mpsc::channel();
    let b = monitor(&open(&ctx, "B"), move |v| values.send(v).unwrap());
    let put = open(&ctx, "B");
    let events = ctx.events().clone();
    let (returned, put_returned) = mpsc::channel();
    std::thread::spawn(move || {
        let put = put.put_callback(EpicsValue::Double(1.0), |done| {
            events.deliver().unwrap();
            done
        });
        let _ = returned.send(put.is_ok());
    });
    let returned = put_returned.recv_timeout(fact_budget::FACT_BUDGET);
    if returned.is_err() {
        // The putter and `CAC-event` wait on each other; nothing may join them.
        std::mem::forget((b, ctx, db));
    }
    assert_eq!(returned, Ok(true), "put_callback whose issued delivers");
    assert_eq!(
        b_values.recv_timeout(fact_budget::FACT_BUDGET),
        Ok(1.0),
        "B's monitor after the put"
    );
}

/// A database of the `ao` records `R0` to `R{count - 1}`.
async fn numbered(count: usize) -> Arc<PvDatabase> {
    let text: String = (0..count)
        .map(|n| format!("record(ao, \"R{n}\") {{}}\n"))
        .collect();
    let ioc = IocBuilder::new()
        .db_string(&text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = Arc::clone(ioc.database());
    assert!(ioc.run().await);
    db
}

/// Posts `v` on `R{n}`, from a plain thread.
fn post(db: &PvDatabase, n: usize, v: f64) {
    let name = format!("R{n}");
    let put = db.put_record_field_from_ca_no_notify(&name, "VAL", EpicsValue::Double(v));
    block_on_sync(put).expect("a plain thread blocks").unwrap();
}

/// A context's monitors beyond the quota of one event queue sit in others,
/// and the callback that is on hold lets the events of all of them wait.
#[epics_macros_rs::epics_test]
async fn events_of_many_monitors_come_in_post_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = numbered(71).await;
    for count in [35, 36, 45, 70, 71] {
        let ctx = db.ca_client();
        let gate = Arc::new(Gate::default());
        let (told, order) = mpsc::channel();
        let _subs: Vec<_> = (0..count)
            .map(|n| {
                let (told, gate) = (told.clone(), gate.clone());
                monitor(&open(&ctx, &format!("R{n}")), move |_| {
                    if n == 0 {
                        gate.hold();
                    }
                    told.send(n).unwrap();
                })
            })
            .collect();
        let release = Release(&gate);
        std::thread::scope(|s| {
            s.spawn(|| {
                post(&db, 0, count as f64);
                gate.until_held();
                for n in [count - 1, 2, count / 2, 1] {
                    post(&db, n, count as f64);
                }
            });
        });
        drop(release);
        let got: Vec<usize> = (0..5)
            .map(|_| order.recv_timeout(fact_budget::FACT_BUDGET).unwrap())
            .collect();
        assert_eq!(got, [0, count - 1, 2, count / 2, 1], "{count} monitors");
    }
}

/// A tweak and then the `Put` that uses it, with nothing that holds the event
/// thread: the first post of each round wakes it.
#[epics_macros_rs::epics_test]
async fn two_posts_reach_an_idle_context_in_their_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let db = numbered(45).await;
    let ctx = db.ca_client();
    let (told, order) = mpsc::channel();
    let _subs: Vec<_> = (0..45)
        .map(|n| {
            let told = told.clone();
            monitor(&open(&ctx, &format!("R{n}")), move |v| {
                told.send((n, v)).unwrap();
            })
        })
        .collect();
    let db = &db;
    std::thread::scope(|s| {
        s.spawn(move || {
            for v in (1..=500).map(f64::from) {
                post(db, 44, v);
                post(db, 2, v);
                let got = [(); 2].map(|()| order.recv_timeout(fact_budget::FACT_BUDGET));
                assert_eq!(got, [Ok((44, v)), Ok((2, v))]);
            }
        });
    });
}
