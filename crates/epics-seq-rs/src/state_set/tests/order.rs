//! Which of an in-process pv's values a variable holds: the answers of its
//! gets and its events come on different threads, in any order.

use std::sync::mpsc::{Receiver, channel};

use epics_base_rs::server::database::InProcessChannel;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::DBR_TIME_DOUBLE;
use fact_budget::FACT_BUDGET;

use super::*;

/// A record's values as a pv takes them, for a test to report late.
struct Source {
    chan: InProcessChannel,
    events: Receiver<Snapshot>,
    name: &'static str,
    _alive: Box<dyn std::any::Any>,
}

impl Source {
    fn of(name: &'static str) -> Source {
        let context = served_db().ca_client();
        let chan = context.create_in_process(name).unwrap();
        let (tx, events) = channel();
        let sub = chan
            .subscribe(DBR_TIME_DOUBLE, 1, EventMask::VALUE.bits(), move |event| {
                let _ = tx.send(event.unwrap());
            })
            .unwrap();
        let source = Source {
            chan,
            events,
            name,
            _alive: Box::new((sub, context)),
        };
        source.event();
        source
    }

    fn read(&self) -> Snapshot {
        self.chan.get(DBR_TIME_DOUBLE, 1).unwrap()
    }

    fn event(&self) -> Snapshot {
        self.events.recv_timeout(FACT_BUDGET).unwrap()
    }

    fn post(&self, v: f64) -> Snapshot {
        put_from_another_thread(self.name, v);
        self.event()
    }
}

/// `value` comes as an event of `ch`'s pv.
fn event_comes(p: &Arc<Program<Vars>>, ch: ChId, value: &Snapshot) {
    let binding = p.dynamic.lock().dbch(ch).unwrap().binding;
    p.seq_mon_handler(ch, binding, report(PvEventType::Monitor, value));
}

/// `value` comes as the answer of the get `req`, which ends.
fn answer_comes(p: &Arc<Program<Vars>>, req: &Arc<PvReq>, value: &Snapshot) {
    p.seq_req_handler(req, report(PvEventType::Get, value));
    assert!(!p.dynamic.lock().is_pending(req));
}

fn report(evt: PvEventType, value: &Snapshot) -> PvEvent<'_> {
    PvEvent {
        value: Some(value),
        ..answer(evt)
    }
}

fn get(p: &Arc<Program<Vars>>, ss: usize, ch: ChId) -> Arc<PvReq> {
    pend(p, PvEventType::Get, ss, ch)
}

/// Whether `w` of `p` holds `value` and its stamp.
fn holds(p: &Arc<Program<Vars>>, value: &Snapshot) -> bool {
    p.var().w.get()[0] == value.value.to_f64().unwrap()
        && ss(p, 0).pv_time_stamp(W) == value.timestamp
}

/// The program assigns `w` itself.
fn assigns(p: &Arc<Program<Vars>>, v: f64) {
    p.var().w.set([v; 4]);
}

#[test]
fn an_answer_read_before_the_event_that_came_stores_the_events_value() {
    let source = Source::of("order:a");
    let p = reentrant(1);
    assign(&p, W, "order:a", true);
    for assigned in [false, true] {
        let req = get(&p, 0, W);
        let read = source.read();
        let posted = source.post(source.read().value.to_f64().unwrap() + 1.0);
        event_comes(&p, W, &posted);
        if assigned {
            assigns(&p, -1.0);
        }
        answer_comes(&p, &req, &read);
        assert!(holds(&p, &posted), "assigned: {assigned}");
    }
    let req = get(&p, 0, W);
    let next = source.read();
    answer_comes(&p, &req, &next);
    assert!(holds(&p, &next));
}

#[test]
fn an_event_posted_before_the_answers_read_stores_the_answers_value() {
    let source = Source::of("order:b");
    let p = reentrant(1);
    assign(&p, W, "order:b", true);
    for assigned in [false, true] {
        let value = source.read().value.to_f64().unwrap();
        let req = get(&p, 0, W);
        let events = [source.post(value + 1.0), source.post(value + 2.0)];
        let read = source.read();
        answer_comes(&p, &req, &read);
        for event in &events {
            if assigned {
                assigns(&p, -1.0);
            }
            event_comes(&p, W, event);
            assert!(holds(&p, &read), "assigned: {assigned}");
        }
        let next = source.post(value + 3.0);
        event_comes(&p, W, &next);
        assert!(holds(&p, &next));
    }
}

/// Two state sets' gets, the first to read the last to answer; then an event
/// posted between the two reads.
#[test]
fn an_answer_read_before_another_answer_stores_the_others_value() {
    let source = Source::of("order:c");
    let p = reentrant(2);
    assign(&p, W, "order:c", true);
    let reqs = [get(&p, 0, W), get(&p, 1, W)];
    let first = source.read();
    let between = source.post(2.5);
    source.post(3.5);
    let second = source.read();
    answer_comes(&p, &reqs[1], &second);
    answer_comes(&p, &reqs[0], &first);
    assert!(holds(&p, &second));
    event_comes(&p, W, &between);
    assert!(holds(&p, &second));
}

/// An event whose value is read at its delivery can have a later place than
/// the one queued behind it, which is the newer all the same.
#[test]
fn an_event_is_newer_than_the_events_before_it() {
    let source = Source::of("order:d");
    let p = reentrant(1);
    assign(&p, W, "order:d", true);
    let req = get(&p, 0, W);
    answer_comes(&p, &req, &source.read());
    let behind = source.post(2.5);
    let read_late = source.post(3.5);
    event_comes(&p, W, &read_late);
    event_comes(&p, W, &behind);
    assert!(holds(&p, &behind));
}

/// The places of two records say nothing about each other.
#[test]
fn a_pv_assigned_anew_is_not_ordered_with_the_one_before_it() {
    let (old, new) = (Source::of("order:i"), Source::of("order:j"));
    let p = reentrant(1);
    assign(&p, W, "order:i", true);
    old.post(2.5);
    let (req, late) = (get(&p, 0, W), old.read());
    answer_comes(&p, &req, &late);
    p.dynamic.lock().unassign_dbch(W);
    assign(&p, W, "order:j", true);
    let (req, first) = (get(&p, 0, W), new.read());
    assert!(late.place() > first.place());
    answer_comes(&p, &req, &first);
    assert!(holds(&p, &first));
}

/// A post still waiting for `CAC-event` when a get reads a newer value,
/// one MDEL kept from being posted.
#[test]
fn e2e_an_event_posted_before_a_get_read_does_not_undo_it() {
    for (n, (model, comp, name, mdel)) in [
        (
            VarModel::Reentrant,
            CompType::Sync,
            "order:e",
            "order:e.MDEL",
        ),
        (
            VarModel::Reentrant,
            CompType::Async,
            "order:f",
            "order:f.MDEL",
        ),
        (VarModel::Safe, CompType::Sync, "order:g", "order:g.MDEL"),
        (VarModel::Safe, CompType::Async, "order:h", "order:h.MDEL"),
    ]
    .into_iter()
    .enumerate()
    {
        let p = program_on(table(model, 0, 1), served_db());
        let s = ss(&p, 0);
        assert_eq!(s.pv_assign(N, name), PvStat::Ok);
        until("first monitor", || {
            p.dynamic.lock().got_monitor_count() == 1
        });
        let (_held, release) = hold_cac_event(&p.pv_sys, "order:held", || {
            put_from_another_thread("order:held", 5.0 + n as f64)
        });
        put_from_another_thread(name, 4.0);
        put_from_another_thread(mdel, 100.0);
        put_from_another_thread(name, 8.0);
        assert_eq!(s.pv_get(N, comp), PvStat::Ok);
        assert!(s.pv_get_complete(N));
        s.ef_test_and_clear(EfId(1));
        assert_eq!(s.var().n.get(), 8, "{name}: the get's");
        release.send(()).unwrap();
        until("the event", || s.ef_test_and_clear(EfId(1)));
        assert_eq!(p.var().n.get(), 8, "{name}: after the event");
        assert_eq!(s.var().n.get(), 8, "{name}: as the state set sees it");
        put_from_another_thread(name, 200.0);
        until("the next post", || s.ef_test_and_clear(EfId(1)));
        assert_eq!(s.var().n.get(), 200, "{name}: the next post");
    }
}

/// The variable holds the post's value from the answer on, before `pvGetQ`
/// and after it.
#[test]
fn an_answer_read_before_a_queued_event_stores_the_events_value() {
    let source = Source::of("order:k");
    let p = reentrant(1);
    assign(&p, Q, "order:k", true);
    let s = ss(&p, 0);
    for (value, taken) in [(4.0, false), (5.0, true)] {
        let req = get(&p, 0, Q);
        let read = source.read();
        event_comes(&p, Q, &source.post(value));
        assert!(!taken || s.pv_get_q(Q));
        answer_comes(&p, &req, &read);
        assert_eq!(f64::from(s.var().q.get()), value);
        s.pv_flush_q(Q);
    }
}

/// `pvGetQ` stores what was queued, older than the variable's value or not.
#[test]
fn an_event_read_before_an_answer_is_queued_with_its_own_value() {
    let source = Source::of("order:l");
    let p = reentrant(1);
    assign(&p, Q, "order:l", true);
    let s = ss(&p, 0);
    let late = source.post(4.0);
    source.post(8.0);
    let req = get(&p, 0, Q);
    answer_comes(&p, &req, &source.read());
    event_comes(&p, Q, &late);
    assert_eq!(s.var().q.get(), 8);
    assert!(s.pv_get_q(Q));
    assert_eq!(s.var().q.get(), 4);
}

/// A get waits for its record under no lock of the program: beside it an
/// event of another channel and another state set's get go on.
#[test]
fn e2e_a_get_waiting_for_its_record_holds_up_no_other_channel() {
    let p = program_on(table(VarModel::Reentrant, 0, 2), served_db());
    let (s0, s1) = (ss(&p, 0), ss(&p, 1));
    assert_eq!(s0.pv_assign(W, "order:o"), PvStat::Ok);
    assert_eq!(s0.pv_assign(N, "order:p"), PvStat::Ok);
    until("first monitor", || s1.ef_test_and_clear(EfId(1)));
    std::thread::scope(|scope| {
        let record = served_db().lock_record("order:o");
        let get = scope.spawn(|| s0.pv_get(W, CompType::Sync));
        until("the get", || pending(&p, PvEventType::Get, 0, W).is_some());
        put_from_another_thread("order:p", 4.0);
        until("the event", || s1.ef_test_and_clear(EfId(1)));
        assert_eq!(s1.pv_get(N, CompType::Sync), PvStat::Ok);
        assert_eq!(s1.var().n.get(), 4);
        assert!(!get.is_finished());
        drop(record);
        assert_eq!(get.join().unwrap(), PvStat::Ok);
    });
}

/// Gets of two state sets beside puts of growing values: the variable never
/// goes back, and ends at the last one.
#[test]
fn e2e_gets_beside_puts_never_take_the_variable_back() {
    const PUTS: u32 = 4000;
    for (comp, name) in [(CompType::Sync, "order:m"), (CompType::Async, "order:n")] {
        let p = program_on(table(VarModel::Reentrant, 0, 2), served_db());
        assert_eq!(ss(&p, 0).pv_assign(N, name), PvStat::Ok);
        until("first monitor", || {
            p.dynamic.lock().got_monitor_count() == 1
        });
        let done = AtomicBool::new(false);
        let back = std::thread::scope(|scope| {
            let getters = [0, 1].map(|index| {
                let (s, done) = (ss(&p, index), &done);
                scope.spawn(move || {
                    let (mut last, mut back) = (0, Vec::new());
                    while !done.load(Ordering::Acquire) {
                        assert_eq!(s.pv_get(N, comp), PvStat::Ok);
                        assert!(s.pv_get_complete(N));
                        let now = s.var().n.get();
                        if now < last {
                            back.push((last, now));
                        }
                        last = now;
                    }
                    back
                })
            });
            let sys = PvSystem::create(served_db());
            let pv = PvVar::create(&sys, name, |_| {}).unwrap();
            for v in 2..=PUTS {
                let value = EpicsValue::Double(f64::from(v));
                assert_eq!(pv.put_no_block(PvType::Double, 1, value), PvStat::Ok);
            }
            done.store(true, Ordering::Release);
            getters.map(|getter| getter.join().unwrap())
        });
        assert_eq!(back, [vec![], vec![]], "{comp:?}");
        until("the last put's value", || p.var().n.get() == PUTS as i32);
    }
}
