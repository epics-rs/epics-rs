//! Dropping a record's CA client subscription, in-process or network, is
//! `ca_clear_subscription`: it waits for the subscription's running
//! callback unless it drops inside that callback, and no callback runs
//! after it. C's `db_cancel_event` waits through `db_sync_event` off the
//! event task (`dbEvent.c:613-634`), and a network clear takes the
//! context's recursive `cbMutex` the receive thread calls under. Inside a
//! callback, of any context and on any thread, a drop waits for none, so
//! callbacks that drop each other's subscriptions all return; a callback
//! whose delivery had begun may run on after that drop, and none passes it
//! later.
#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(1): measured - all thirteen tests pass under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, where the tokio runtime that hosts
// them here is not built.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::{background_init, block_on_sync};
use epics_base_rs::server::database::{
    CaClientContext, ClientChannel, ClientSubscription, InProcessSubscription, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{FieldDesc, FieldMetadataOverride, Record};
use epics_base_rs::types::{DBR_CTRL_DOUBLE, DBR_DOUBLE, DbFieldType, EpicsValue};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::blocking::BlockingCaServer;

const UPSTREAM_DB: &str = "record(ao, \"DROPWAIT:AO\") { field(VAL, \"0\") }\n";
const DOWN_DB: &str = r#"
record(ao, "B") {}
record(ao, "C") {}
record(ao, "D") {}
record(ao, "E") {}
"#;
/// `DBE_VALUE | DBE_ALARM`.
const MASK: u16 = 1 | 4;
/// How long a drop that does not wait is given to return.
const SETTLE: Duration = Duration::from_millis(300);

/// A wait one thread enters and another releases.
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
            .wait_timeout_while(state, fact_budget::FACT_BUDGET * 2, |s| !s.1)
            .unwrap();
    }

    fn until_held(&self) {
        let state = self.state.lock().unwrap();
        let (state, _) = self
            .changed
            .wait_timeout_while(state, fact_budget::FACT_BUDGET, |s| !s.0)
            .unwrap();
        assert!(state.0, "the gate was never entered");
    }

    fn release(&self) {
        self.state.lock().unwrap().1 = true;
        self.changed.notify_all();
    }
}

/// Releases the gate on every exit, so a failed assertion strands no thread.
struct Release<'a>(&'a Gate);

impl Drop for Release<'_> {
    fn drop(&mut self) {
        self.0.release();
    }
}

static HELD_READ_FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

/// A record whose limits, which `CAC-event` reads for a control type after
/// taking an entry, hold at `gate` while its value is 1.
struct HeldRead {
    val: f64,
    gate: Arc<Gate>,
}

impl Record for HeldRead {
    fn record_type(&self) -> &'static str {
        "held_read"
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(self.val))
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("VAL", EpicsValue::Double(v)) => {
                self.val = v;
                Ok(())
            }
            _ => Err(CaError::FieldNotFound(name.to_string())),
        }
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        HELD_READ_FIELDS
    }

    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }

    fn field_metadata_override(&self, _field: &str) -> Option<FieldMetadataOverride> {
        if self.val == 1.0 {
            self.gate.hold();
        }
        None
    }
}

/// An upstream IOC serving `DROPWAIT:AO` over CA, and a downstream one whose
/// CA client reaches it, with `H`'s limits holding at `gate`.
struct Iocs {
    upstream: Arc<PvDatabase>,
    downstream: Arc<PvDatabase>,
    server: Arc<BlockingCaServer>,
    accept: Option<thread::JoinHandle<()>>,
}

impl Iocs {
    fn start(port: u16, gate: &Arc<Gate>) -> Self {
        background_init();
        let (upstream, _) = block_on_sync(
            IocBuilder::new()
                .db_string(UPSTREAM_DB, &HashMap::new())
                .unwrap()
                .build(),
        )
        .expect("a plain test thread may block")
        .expect("iocInit");
        let server = Arc::new(
            BlockingCaServer::bind(("127.0.0.1", port), upstream.clone())
                .expect("bind the held loopback port"),
        );
        let srv = server.clone();
        let accept = thread::spawn(move || srv.serve().expect("the accept loop starts"));
        let (downstream, _) = block_on_sync(
            IocBuilder::new()
                .record(
                    "H",
                    HeldRead {
                        val: 0.0,
                        gate: gate.clone(),
                    },
                )
                .db_string(DOWN_DB, &HashMap::new())
                .unwrap()
                .build(),
        )
        .expect("a plain test thread may block")
        .expect("iocInit");
        block_on_sync(install_calink_resolver(
            &downstream,
            epics_base_rs::runtime::task::Reactor::current().expect("reactor"),
        ))
        .expect("a plain test thread may block");
        Self {
            upstream,
            downstream,
            server,
            accept: Some(accept),
        }
    }

    /// `value` put to upstream `DROPWAIT:AO` by another client.
    fn post_upstream(&self, value: f64) {
        let post = self.upstream.put_record_field_from_ca_no_notify(
            "DROPWAIT:AO",
            "VAL",
            EpicsValue::Double(value),
        );
        block_on_sync(post)
            .expect("a plain test thread may block")
            .unwrap();
    }

    /// `value` put to downstream `record` by another client.
    fn post_downstream(&self, record: &str, value: f64) {
        post(&self.downstream, record, value);
    }
}

impl Drop for Iocs {
    fn drop(&mut self) {
        self.server.shutdown();
        if let Some(accept) = self.accept.take() {
            let _ = accept.join();
        }
    }
}

/// `value` put to `record` of `db` by another client.
fn post(db: &PvDatabase, record: &str, value: f64) {
    let post = db.put_record_field_from_ca_no_notify(record, "VAL", EpicsValue::Double(value));
    block_on_sync(post)
        .expect("a plain test thread may block")
        .unwrap();
}

/// `body` on a thread that may block, beside the reactor the CA client runs
/// on.
#[cfg(tokio_backend)]
fn on_a_blocking_thread(body: impl FnOnce() + Send + 'static) {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("build runtime");
    if let Err(e) = rt.block_on(rt.spawn_blocking(body)) {
        epics_base_rs::runtime::background::facility::resume(e.into_panic());
    }
}

/// `body` on the calling thread, which the exec reactor does not run on.
#[cfg(exec_backend)]
fn on_a_blocking_thread(body: impl FnOnce() + Send + 'static) {
    body();
}

fn connect(ctx: &CaClientContext, name: &str) -> Arc<dyn ClientChannel> {
    block_on_sync(async {
        let ch = ctx.create_network(name).await.expect("channel");
        assert!(ch.connected().await.is_some(), "{name} never connected");
        ch
    })
    .expect("a plain test thread may block")
}

/// A network subscription of `ch` whose callback hands each value to
/// `value`.
fn monitor(
    ch: &dyn ClientChannel,
    value: impl Fn(f64) + Send + Sync + 'static,
) -> ClientSubscription {
    block_on_sync(ch.subscribe(
        DBR_DOUBLE,
        1,
        MASK,
        Box::new(move |event: epics_base_rs::error::CaResult<_>| {
            if let Ok(s) = event {
                value(s.value.to_f64().unwrap())
            }
        }),
    ))
    .expect("a plain test thread may block")
    .expect("subscribe")
}

/// An in-process subscription of `record` whose callback hands each value
/// to `value`.
fn monitor_in_process(
    ctx: &CaClientContext,
    record: &str,
    dbr_type: u16,
    value: impl Fn(f64) + Send + Sync + 'static,
) -> InProcessSubscription {
    ctx.create_in_process(record)
        .expect(record)
        .subscribe(dbr_type, 1, MASK, move |s| {
            value(s.unwrap().value.to_f64().unwrap())
        })
        .expect("subscribe")
}

/// A callback that holds at its gate on `at`, and then marks its end.
#[derive(Default)]
struct Held {
    gate: Gate,
    ended: AtomicBool,
}

impl Held {
    fn on(&self, v: f64, at: f64) {
        if v == at {
            self.gate.hold();
            self.ended.store(true, Ordering::SeqCst);
        }
    }

    /// `sub` dropped on another thread while the callback holds: whether
    /// the callback had ended when the drop returned.
    fn ended_when_dropped(&self, sub: impl Send) -> bool {
        thread::scope(|s| {
            let release = Release(&self.gate);
            self.gate.until_held();
            let (began, dropping) = mpsc::channel();
            let dropper = s.spawn(move || {
                let _ = began.send(());
                drop(sub);
                self.ended.load(Ordering::SeqCst)
            });
            dropping
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("the drop never began");
            // absence-window: a drop that does not wait returns inside it,
            // with the callback held; one that waits gives no sign.
            thread::sleep(SETTLE);
            drop(release);
            dropper.join().unwrap()
        })
    }
}

/// A subscription another's callback owns. Its drop reports the thread the
/// subscription's drop returned on, and whether `held` had ended by then.
struct OwnedSubscription<S> {
    sub: Option<S>,
    held: Arc<Held>,
    began: mpsc::Sender<()>,
    returned: mpsc::Sender<(String, bool)>,
}

impl<S> Drop for OwnedSubscription<S> {
    fn drop(&mut self) {
        let _ = self.began.send(());
        drop(self.sub.take());
        let on = thread::current().name().unwrap_or_default().to_string();
        let _ = self
            .returned
            .send((on, self.held.ended.load(Ordering::SeqCst)));
    }
}

/// A flag one thread sets and another waits on.
#[derive(Default)]
struct Flag {
    set: Mutex<bool>,
    changed: Condvar,
}

impl Flag {
    fn set(&self) {
        *self.set.lock().unwrap() = true;
        self.changed.notify_all();
    }

    /// Whether it is set, within the budget.
    fn wait(&self) -> bool {
        let set = self.set.lock().unwrap();
        *self
            .changed
            .wait_timeout_while(set, fact_budget::FACT_BUDGET, |s| !*s)
            .unwrap()
            .0
    }
}

/// What the callbacks of `H` and `C` saw, in the order they ran.
#[derive(Debug, PartialEq)]
enum Seen {
    H(f64),
    C(f64),
}

/// `I1`, an in-process subscription of `B`, and `N1`, a network one of
/// `DROPWAIT:AO`, whose callbacks on 5.0 and 7.0 each wait for the other
/// to be in, then drop the other's subscription and report it.
struct Crossing {
    i1_in: Arc<Flag>,
    dropped: mpsc::Receiver<String>,
}

impl Crossing {
    fn new(ctx: &CaClientContext, net: &dyn ClientChannel) -> Self {
        let i1: Arc<Mutex<Option<InProcessSubscription>>> = Arc::default();
        let n1: Arc<Mutex<Option<ClientSubscription>>> = Arc::default();
        let (i1_in, n1_in) = (Arc::new(Flag::default()), Arc::new(Flag::default()));
        let (dropped_tx, dropped) = mpsc::channel();
        let (first_tx, first) = mpsc::channel();
        let (slot, me, other, d, f) = (
            n1.clone(),
            i1_in.clone(),
            n1_in.clone(),
            dropped_tx.clone(),
            first_tx.clone(),
        );
        let i = monitor_in_process(ctx, "B", DBR_DOUBLE, move |v| {
            if v != 5.0 {
                let _ = f.send(());
                return;
            }
            me.set();
            other.wait();
            let n = slot.lock().unwrap().take();
            drop(n);
            let on = thread::current().name().unwrap_or_default().to_string();
            let _ = d.send(format!("I1's drop of N1 on {on}"));
        });
        let (slot, me, other, d, f) = (i1.clone(), n1_in, i1_in.clone(), dropped_tx, first_tx);
        let n = monitor(net, move |v| {
            if v != 7.0 {
                let _ = f.send(());
                return;
            }
            me.set();
            other.wait();
            let i = slot.lock().unwrap().take();
            drop(i);
            let _ = d.send("N1's drop of I1".to_string());
        });
        for _ in 0..2 {
            first
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("a first value");
        }
        *i1.lock().unwrap() = Some(i);
        *n1.lock().unwrap() = Some(n);
        Self { i1_in, dropped }
    }

    /// The drops that returned, each within the budget.
    fn drops_returned(&self) -> Vec<String> {
        (0..2)
            .map_while(|_| self.dropped.recv_timeout(fact_budget::FACT_BUDGET).ok())
            .collect()
    }
}

/// In-process subscriptions of `B` on one context and `D` on another, whose
/// callbacks on 5.0 each wait for the other's to be in, then drop the
/// other's subscription and report the thread they ran on.
struct ContextsCrossing {
    dropped: mpsc::Receiver<String>,
}

impl ContextsCrossing {
    fn new(ctxs: &[CaClientContext; 2]) -> Self {
        let slots: [Arc<Mutex<Option<InProcessSubscription>>>; 2] = Default::default();
        let ins = [Arc::new(Flag::default()), Arc::new(Flag::default())];
        let (dropped_tx, dropped) = mpsc::channel();
        let (first_tx, first) = mpsc::channel();
        let subscribe = |me: usize, record: &str| {
            let (own, other) = (ins[me].clone(), ins[1 - me].clone());
            let (slot, d, f) = (slots[1 - me].clone(), dropped_tx.clone(), first_tx.clone());
            monitor_in_process(&ctxs[me], record, DBR_DOUBLE, move |v| {
                if v != 5.0 {
                    let _ = f.send(());
                    return;
                }
                own.set();
                other.wait();
                drop(slot.lock().unwrap().take());
                let on = thread::current().name().unwrap_or_default().to_string();
                let _ = d.send(on);
            })
        };
        let subs = [subscribe(0, "B"), subscribe(1, "D")];
        for _ in 0..2 {
            first
                .recv_timeout(fact_budget::FACT_BUDGET)
                .expect("a first value");
        }
        for (slot, sub) in slots.iter().zip(subs) {
            *slot.lock().unwrap() = Some(sub);
        }
        Self { dropped }
    }

    /// The threads whose drops returned, each within the budget, sorted.
    fn drops_returned(&self) -> Vec<String> {
        let mut on: Vec<String> = (0..2)
            .map_while(|_| self.dropped.recv_timeout(fact_budget::FACT_BUDGET).ok())
            .collect();
        on.sort();
        on
    }
}

/// A thread named `name` that posts `trigger` and delivers `ctx`'s events
/// itself until its delivery runs `trigger`'s callback, which then posts 5.0
/// to `target`: the same delivery takes that next, so `target`'s callback
/// runs on this thread in place of `CAC-event`.
struct Caller {
    _trigger: InProcessSubscription,
    thread: thread::JoinHandle<()>,
}

impl Caller {
    fn start(
        db: &Arc<PvDatabase>,
        ctx: &CaClientContext,
        trigger: &'static str,
        target: &'static str,
        name: &'static str,
    ) -> Self {
        let posted = Arc::new(AtomicBool::new(false));
        let (d, p) = (db.clone(), posted.clone());
        let _trigger = monitor_in_process(ctx, trigger, DBR_DOUBLE, move |_| {
            if thread::current().name() == Some(name) && !p.swap(true, Ordering::SeqCst) {
                post(&d, target, 5.0);
            }
        });
        let (events, db) = (ctx.events().clone(), db.clone());
        let thread = thread::Builder::new()
            .name(name.into())
            .spawn(move || {
                let end =
                    epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
                let mut v = 0.0;
                while !posted.load(Ordering::SeqCst) && Instant::now() < end {
                    v += 1.0;
                    post(&db, trigger, v);
                    events.deliver().unwrap();
                }
            })
            .expect("spawn the caller");
        Self { _trigger, thread }
    }

    fn join(self) {
        self.thread.join().unwrap();
    }
}

/// The thread that delivers the context's events in place of `CAC-event`.
const CALLER: &str = "caller";

/// A drop of an in-process subscription on another thread returns only once
/// its running callback has.
#[test]
fn an_in_process_drop_waits_for_its_running_callback() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let held = Arc::new(Held::default());
        let (tx, values) = mpsc::channel();
        let h = held.clone();
        let sub = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            let _ = tx.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        iocs.post_downstream("B", 5.0);
        assert!(
            held.ended_when_dropped(sub),
            "the drop returned while its callback ran"
        );
    });
}

/// A drop of a network subscription on another thread returns only once its
/// running callback has.
#[test]
fn a_network_drop_waits_for_its_running_callback() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let held = Arc::new(Held::default());
        let (tx, values) = mpsc::channel();
        let h = held.clone();
        let sub = monitor(&*net, move |v| {
            let _ = tx.send(v);
            h.on(v, 7.0);
        });
        assert_eq!(values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        iocs.post_upstream(7.0);
        assert!(
            held.ended_when_dropped(sub),
            "the drop returned while its callback ran"
        );
    });
}

/// An in-process subscription dropped inside its own callback: the drop
/// returns there.
#[test]
fn an_in_process_subscription_dropped_inside_its_callback_returns() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let slot = Arc::new(Mutex::new(None));
        let (tx, values) = mpsc::channel();
        let own = slot.clone();
        let sub = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            if v == 5.0 {
                drop(own.lock().unwrap().take());
            }
            let _ = tx.send(v);
        });
        *slot.lock().unwrap() = Some(sub);
        assert_eq!(values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        iocs.post_downstream("B", 5.0);
        assert_eq!(
            values.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(5.0),
            "the drop inside the callback returned"
        );
    });
}

/// A network subscription dropped inside its own callback: the drop returns
/// there.
#[test]
fn a_network_subscription_dropped_inside_its_callback_returns() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let slot = Arc::new(Mutex::new(None));
        let (tx, values) = mpsc::channel();
        let own = slot.clone();
        let sub = monitor(&*net, move |v| {
            if v == 7.0 {
                drop(own.lock().unwrap().take());
            }
            let _ = tx.send(v);
        });
        *slot.lock().unwrap() = Some(sub);
        assert_eq!(values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        iocs.post_upstream(7.0);
        assert_eq!(
            values.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(7.0),
            "the drop inside the callback returned"
        );
    });
}

/// An in-process subscription dropped while `CAC-event` reads its record for
/// a value already taken: that value reaches no callback.
#[test]
fn no_in_process_callback_runs_after_its_drop() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let gate = Arc::new(Gate::default());
        let iocs = Iocs::start(port, &gate);
        let ctx = iocs.downstream.ca_client();
        // One channel: `CAC-event` calls the two callbacks in post order.
        let (tx, seen) = mpsc::channel();
        let h = tx.clone();
        // A control type, so the read takes the record's limits.
        let sub = monitor_in_process(&ctx, "H", DBR_CTRL_DOUBLE, move |v| {
            let _ = h.send(Seen::H(v));
        });
        assert_eq!(
            seen.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(Seen::H(0.0))
        );
        let _c = monitor_in_process(&ctx, "C", DBR_DOUBLE, move |v| {
            let _ = tx.send(Seen::C(v));
        });
        assert_eq!(
            seen.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(Seen::C(0.0))
        );
        let db = iocs.downstream.clone();
        thread::scope(|s| {
            let release = Release(&gate);
            let poster = s.spawn(move || post(&db, "H", 1.0));
            gate.until_held();
            drop(sub);
            drop(release);
            poster.join().unwrap();
        });
        iocs.post_downstream("C", 1.0);
        fact_budget::barrier::until(
            "a callback after its subscription dropped",
            |s: &Seen| matches!(s, Seen::H(_)),
            |s| *s == Seen::C(1.0),
            |left| seen.recv_timeout(left).ok(),
        );
    });
}

/// An in-process callback drops a network subscription while that
/// subscription's callback drops the in-process one: both drops return.
#[test]
fn callbacks_dropping_each_others_subscription_return() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let crossing = Crossing::new(&ctx, &*net);
        iocs.post_downstream("B", 5.0);
        iocs.post_upstream(7.0);
        let returned = crossing.drops_returned();
        if returned.len() < 2 {
            // `CAC-event` and `CAC-callback` wait on each other; nothing may
            // join them.
            std::mem::forget((net, ctx, iocs));
        }
        assert_eq!(returned.len(), 2, "drops that returned: {returned:?}");
    });
}

/// In-process callbacks of two contexts, each on its context's `CAC-event`,
/// drop each other's subscription: both drops return. C's
/// `db_cancel_event` waits off its own event task (`dbEvent.c:613-616`),
/// so there the two wait on each other for good.
#[test]
fn in_process_callbacks_of_two_contexts_dropping_each_others_subscription_return() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctxs = [iocs.downstream.ca_client(), iocs.downstream.ca_client()];
        let crossing = ContextsCrossing::new(&ctxs);
        iocs.post_downstream("B", 5.0);
        iocs.post_downstream("D", 5.0);
        let returned = crossing.drops_returned();
        if returned.len() < 2 {
            // The two `CAC-event` threads wait on each other; nothing may
            // join them.
            std::mem::forget((ctxs, iocs));
        }
        assert_eq!(returned, ["CAC-event", "CAC-event"], "drops that returned");
    });
}

/// The same with each context's callback run by its own caller's delivery
/// in place of `CAC-event`: two plain threads, each inside a callback, drop
/// each other's subscription, and both drops return.
#[test]
fn callers_delivering_two_contexts_dropping_each_others_subscription_return() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctxs = [iocs.downstream.ca_client(), iocs.downstream.ca_client()];
        let crossing = ContextsCrossing::new(&ctxs);
        let callers = [
            Caller::start(&iocs.downstream, &ctxs[0], "C", "B", "caller 0"),
            Caller::start(&iocs.downstream, &ctxs[1], "E", "D", "caller 1"),
        ];
        let returned = crossing.drops_returned();
        if returned.len() < 2 {
            // The two callers wait on each other; nothing may join them.
            std::mem::forget((callers, ctxs, iocs));
            panic!("drops that returned: {returned:?}");
        }
        assert_eq!(returned, ["caller 0", "caller 1"], "drops that returned");
        for caller in callers {
            caller.join();
        }
    });
}

/// `CAC-event`, outside every callback, drops a subscription whose callback
/// runs on another context's `CAC-event`: the drop returns only once that
/// callback has. The subscription is owned by a route `CAC-event` lets go of
/// when it drains the entry its own subscription had queued when dropped.
#[test]
fn a_drop_on_cac_event_outside_every_callback_waits_for_a_running_callback() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let (ctx, other) = (iocs.downstream.ca_client(), iocs.downstream.ca_client());
        let (y_held, z_held) = (Arc::new(Held::default()), Arc::new(Held::default()));
        let (tx, first) = mpsc::channel();
        let (h, f) = (y_held.clone(), tx.clone());
        let y = monitor_in_process(&other, "C", DBR_DOUBLE, move |v| {
            let _ = f.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let (began_tx, began) = mpsc::channel();
        let (returned_tx, returned) = mpsc::channel();
        let owned = OwnedSubscription {
            sub: Some(y),
            held: y_held.clone(),
            began: began_tx,
            returned: returned_tx,
        };
        let f = tx.clone();
        // X's callback owns Y, which drops with X's route.
        let x = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            let _owns = &owned;
            let _ = f.send(v);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let h = z_held.clone();
        let _z = monitor_in_process(&ctx, "D", DBR_DOUBLE, move |v| {
            let _ = tx.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let (release_y, release_z) = (Release(&y_held.gate), Release(&z_held.gate));
        // `CAC-event` holds in Z's callback while X's entry queues behind it.
        iocs.post_downstream("D", 5.0);
        z_held.gate.until_held();
        iocs.post_downstream("B", 1.0);
        iocs.post_downstream("C", 5.0);
        y_held.gate.until_held();
        drop(x);
        drop(release_z);
        began
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("X's route never let go of Y");
        // absence-window: a drop that does not wait returns inside it, with
        // Y's callback held; one that waits gives no sign.
        thread::sleep(SETTLE);
        drop(release_y);
        assert_eq!(
            returned.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(("CAC-event".to_string(), true)),
            "where Y's drop returned, and whether Y's callback had ended"
        );
    });
}

/// The same with `I1` run by a caller's delivery in place of `CAC-event`.
#[test]
fn a_callers_delivery_and_a_network_callback_dropping_each_others_subscription_return() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let crossing = Crossing::new(&ctx, &*net);
        let caller = Caller::start(&iocs.downstream, &ctx, "C", "B", CALLER);
        assert!(crossing.i1_in.wait(), "I1 never ran");
        iocs.post_upstream(7.0);
        let returned = crossing.drops_returned();
        if returned.len() < 2 {
            // The caller and `CAC-callback` wait on each other; nothing may
            // join them.
            std::mem::forget((net, ctx, iocs));
        }
        assert_eq!(returned.len(), 2, "drops that returned: {returned:?}");
        assert!(
            returned.contains(&format!("I1's drop of N1 on {CALLER}")),
            "I1 ran on the caller's delivery: {returned:?}"
        );
        caller.join();
    });
}

/// A network callback drops an in-process subscription whose callback is
/// running: another network subscription's value lands while that
/// in-process callback runs on.
#[test]
fn a_network_value_lands_while_a_network_callback_drops_a_running_in_process_one() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let held = Arc::new(Held::default());
        let (tx, b_values) = mpsc::channel();
        let h = held.clone();
        let i1 = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            let _ = tx.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(b_values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let slot = Arc::new(Mutex::new(Some(i1)));
        let dropping = Arc::new(Flag::default());
        let d = dropping.clone();
        let _n1 = monitor(&*net, move |v| {
            if v == 7.0 {
                d.set();
                let i = slot.lock().unwrap().take();
                drop(i);
            }
        });
        let (tx, n2_values) = mpsc::channel();
        let _n2 = monitor(&*net, move |v| {
            let _ = tx.send(v);
        });
        assert_eq!(n2_values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let release = Release(&held.gate);
        iocs.post_downstream("B", 5.0);
        held.gate.until_held();
        iocs.post_upstream(7.0);
        assert!(dropping.wait(), "N1 never saw 7.0");
        iocs.post_upstream(8.0);
        let landed = loop {
            match n2_values.recv_timeout(fact_budget::FACT_BUDGET) {
                Ok(8.0) => break true,
                Ok(_) => {}
                Err(_) => break false,
            }
        };
        drop(release);
        assert!(landed, "N2's 8.0 while N1's drop of the running I1");
    });
}

/// A network callback drops an in-process subscription while `CAC-event`
/// reads its record for a value already taken: that value reaches no
/// callback.
#[test]
fn no_in_process_callback_runs_after_a_network_callback_drops_it() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let gate = Arc::new(Gate::default());
        let iocs = Iocs::start(port, &gate);
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let (tx, seen) = mpsc::channel();
        let h = tx.clone();
        // A control type, so the read takes the record's limits.
        let sub = monitor_in_process(&ctx, "H", DBR_CTRL_DOUBLE, move |v| {
            let _ = h.send(Seen::H(v));
        });
        assert_eq!(
            seen.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(Seen::H(0.0))
        );
        let _c = monitor_in_process(&ctx, "C", DBR_DOUBLE, move |v| {
            let _ = tx.send(Seen::C(v));
        });
        assert_eq!(
            seen.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(Seen::C(0.0))
        );
        let slot = Arc::new(Mutex::new(Some(sub)));
        let dropped = Arc::new(Flag::default());
        let d = dropped.clone();
        let _n1 = monitor(&*net, move |v| {
            if v == 7.0 {
                let sub = slot.lock().unwrap().take();
                drop(sub);
                d.set();
            }
        });
        let db = iocs.downstream.clone();
        thread::scope(|s| {
            let release = Release(&gate);
            let poster = s.spawn(move || post(&db, "H", 1.0));
            gate.until_held();
            iocs.post_upstream(7.0);
            assert!(dropped.wait(), "N1's drop of H's subscription returned");
            drop(release);
            poster.join().unwrap();
        });
        iocs.post_downstream("C", 1.0);
        fact_budget::barrier::until(
            "a callback after a network callback dropped its subscription",
            |s: &Seen| matches!(s, Seen::H(_)),
            |s| *s == Seen::C(1.0),
            |left| seen.recv_timeout(left).ok(),
        );
    });
}

/// An in-process callback, on `CAC-event`, drops a network subscription
/// whose callback is running: the drop returns while that callback runs on.
#[test]
fn an_in_process_callbacks_drop_returns_while_a_network_callback_runs() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let ctx = iocs.downstream.ca_client();
        let net = connect(&ctx, "DROPWAIT:AO");
        let held = Arc::new(Held::default());
        let (tx, n1_values) = mpsc::channel();
        let h = held.clone();
        let n1 = monitor(&*net, move |v| {
            let _ = tx.send(v);
            h.on(v, 7.0);
        });
        assert_eq!(n1_values.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let slot = Arc::new(Mutex::new(Some(n1)));
        let (ended_tx, ended) = mpsc::channel();
        let h = held.clone();
        let _i1 = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            if v == 5.0 {
                let n = slot.lock().unwrap().take();
                drop(n);
                let _ = ended_tx.send(h.ended.load(Ordering::SeqCst));
            }
        });
        let release = Release(&held.gate);
        iocs.post_upstream(7.0);
        held.gate.until_held();
        iocs.post_downstream("B", 5.0);
        let returned = ended.recv_timeout(fact_budget::FACT_BUDGET);
        drop(release);
        assert_eq!(
            returned,
            Ok(false),
            "I1's drop of N1 returned with N1's callback held"
        );
    });
}

/// Where `CAC-event` holds the last owner of X's route when it lets go.
enum LastOwner {
    /// The entry it delivered to X's callback, which dropped X.
    Entry,
    /// X's queue slot, freed when it drains the entry X's subscription had
    /// queued when dropped.
    Slot,
}

/// `CAC-event`, outside every callback, lets go of X's route, whose
/// closure owns N, another context's network subscription, while N's
/// callback runs: N's drop waits for that callback, and meanwhile a
/// caller's delivery of X's context, outside every callback, gets through.
fn a_delivery_gets_through_while_cac_event_drops_a_running_subscription(
    port: u16,
    last: LastOwner,
) {
    on_a_blocking_thread(move || {
        let iocs = Iocs::start(port, &Arc::new(Gate::default()));
        let (ctx, other) = (iocs.downstream.ca_client(), iocs.downstream.ca_client());
        let net = connect(&other, "DROPWAIT:AO");
        let (n_held, z_held) = (Arc::new(Held::default()), Arc::new(Held::default()));
        let (tx, first) = mpsc::channel();
        let (h, f) = (n_held.clone(), tx.clone());
        let n = monitor(&*net, move |v| {
            let _ = f.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let (began_tx, began) = mpsc::channel();
        let (returned_tx, returned) = mpsc::channel();
        let owned = OwnedSubscription {
            // `Mutex`: a network subscription is not `Sync`.
            sub: Some(Mutex::new(n)),
            held: n_held.clone(),
            began: began_tx,
            returned: returned_tx,
        };
        let me = Arc::new(Mutex::new(None::<InProcessSubscription>));
        let (m, f) = (me.clone(), tx.clone());
        // X's callback owns N, which drops with X's route; on 1.0 it drops
        // X's subscription, if it holds it.
        let x = monitor_in_process(&ctx, "B", DBR_DOUBLE, move |v| {
            let _owns = &owned;
            if v == 1.0 {
                let mine = m.lock().unwrap().take();
                drop(mine);
            }
            let _ = f.send(v);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let h = z_held.clone();
        let _z = monitor_in_process(&ctx, "D", DBR_DOUBLE, move |v| {
            let _ = tx.send(v);
            h.on(v, 5.0);
        });
        assert_eq!(first.recv_timeout(fact_budget::FACT_BUDGET), Ok(0.0));
        let (w_tx, w) = mpsc::channel();
        let _w = monitor_in_process(&ctx, "E", DBR_DOUBLE, move |v| {
            let on = thread::current().name().unwrap_or_default().to_string();
            let _ = w_tx.send((on, v));
        });
        let w_first = w.recv_timeout(fact_budget::FACT_BUDGET).map(|(_, v)| v);
        assert_eq!(w_first, Ok(0.0));
        let release_n = Release(&n_held.gate);
        iocs.post_upstream(5.0);
        n_held.gate.until_held();
        match last {
            LastOwner::Entry => {
                *me.lock().unwrap() = Some(x);
                iocs.post_downstream("B", 1.0);
            }
            LastOwner::Slot => {
                let release_z = Release(&z_held.gate);
                // `CAC-event` holds in Z's callback while X's entry queues
                // behind it.
                iocs.post_downstream("D", 5.0);
                z_held.gate.until_held();
                iocs.post_downstream("B", 1.0);
                drop(x);
                drop(release_z);
            }
        }
        began
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("X's route never let go of N");
        iocs.post_downstream("E", 3.0);
        let events = ctx.events().clone();
        let caller = thread::Builder::new()
            .name(CALLER.into())
            .spawn(move || events.deliver())
            .expect("spawn the caller");
        let delivered = w.recv_timeout(fact_budget::FACT_BUDGET);
        let dropping = returned.try_recv().is_err();
        drop(release_n);
        assert_eq!(
            delivered,
            Ok((CALLER.to_string(), 3.0)),
            "where W's value was delivered while N's drop waited"
        );
        assert!(dropping, "N's drop returned while N's callback was held");
        assert_eq!(caller.join().unwrap(), Ok(()));
        assert_eq!(
            returned.recv_timeout(fact_budget::FACT_BUDGET),
            Ok(("CAC-event".to_string(), true)),
            "where N's drop returned, and whether N's callback had ended"
        );
    });
}

/// The entry `CAC-event` delivered is the last owner of X's route.
#[test]
fn a_delivery_gets_through_while_cac_event_drops_the_last_entry_of_a_route() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    a_delivery_gets_through_while_cac_event_drops_a_running_subscription(port, LastOwner::Entry);
}

/// The queue slot `CAC-event` freed is the last owner of X's route.
#[test]
fn a_delivery_gets_through_while_cac_event_frees_the_last_slot_of_a_route() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::ca_name_servers)
    else {
        return;
    };
    a_delivery_gets_through_while_cac_event_drops_a_running_subscription(port, LastOwner::Slot);
}
