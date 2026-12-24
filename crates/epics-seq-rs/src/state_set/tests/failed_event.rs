//! A monitor's event without a value, as C has it: it counts as the first
//! event (`seq_ca.c:180-198`), the variable and its status stay, and its flag
//! and its state sets hear of it (`proc_db_events`, `seq_ca.c:236-335`). What
//! C says nothing of is one errlog line at the start of each failure.

use std::sync::mpsc::channel;

use fact_budget::FACT_BUDGET;

use super::*;
use crate::types::PvType;

const LINE: &str = "sevr=minor monitor event for variable";

fn put_text(name: &str, text: &str) {
    let pv = PvVar::create(&PvSystem::create(served_db()), name, |_| {}).unwrap();
    let put = pv.put_no_block(PvType::String, 1, EpicsValue::String(text.into()));
    assert_eq!(put, PvStat::Ok);
}

fn flag(p: &Program<Vars>, ef: u32) -> bool {
    bit_test(&p.dynamic.lock().ev_flags, ef)
}

/// `prog` started as `+c` does: its `seq_connect` waits for every first
/// event.
pub(super) fn started(prog: &Arc<Program<Vars>>) -> PvStat {
    let (tx, rx) = channel();
    let starting = prog.clone();
    std::thread::spawn(move || tx.send(starting.seq_connect(true)));
    rx.recv_timeout(FACT_BUDGET).expect("never started")
}

/// `ch` of a program in the model `vars` on a string that holds "abc", which
/// is no number; its first event is in.
fn on_text(vars: VarModel<Vars>, ch: ChId, name: &str) -> Arc<Program<Vars>> {
    let p = program_on(table(vars, 0, 1), served_db());
    p.dynamic.lock().init_dbch(ch, name.into(), true);
    assert_eq!(started(&p), PvStat::Ok);
    assert_eq!(p.dynamic.lock().got_monitor_count(), 1);
    set_mask(&p, 0, &[p.chans[ch.index()].def.event_num]);
    while woken(&p, 0) {}
    p
}

/// What the state set reads of `N`.
fn seen(s: &StateSet<Vars>) -> (i32, (PvStat, PvSevr, Option<String>), WallTime) {
    (s.var().n.get(), meta_of(s, N), s.pv_time_stamp(N))
}

#[test]
fn an_event_that_does_not_convert_leaves_the_variable_and_wakes() {
    let Some(errlog) = OwnErrlog::rerun() else {
        return;
    };
    for (vars, name) in [
        (VarModel::Reentrant, "rv:text"),
        (VarModel::Safe, "rv:text2"),
    ] {
        let failed = format!("{LINE} 'n' (pv '{name}'): Channel read request failed\n");
        let mut started = None;
        let lines = errlog.logged(LINE, || started = Some(on_text(vars, N, name)));
        assert_eq!(lines, std::slice::from_ref(&failed), "the first event");
        let p = started.unwrap();
        let s = ss(&p, 0);
        // Takes the event a post of `text` makes.
        let posted = |text: &str| {
            put_text(name, text);
            until(text, || flag(&p, 1));
            assert!(woken(&p, 0), "{text} wakes");
            assert!(s.ef_test_and_clear(EfId(1)));
            seen(&s)
        };
        assert!(s.ef_test_and_clear(EfId(1)), "the first event's flag");
        assert_eq!(s.var().n.get(), 0);

        let lines = errlog.logged(LINE, || assert_eq!(posted("x").0, 0));
        assert_eq!(lines, [""; 0], "still failing");
        let good = posted("5");
        assert_eq!((good.0, &good.1), (5, &OK));
        let lines = errlog.logged(LINE, || {
            assert_eq!(posted("y"), good);
            assert_eq!(posted("z"), good);
        });
        assert_eq!(lines, [failed], "failing again");
        assert_eq!(posted("6").0, 6);
    }
}

/// A `syncQ` variable queues nothing for it, and is told as for an element.
#[test]
fn an_event_that_does_not_convert_queues_nothing_and_sets_the_flag() {
    let p = on_text(VarModel::Reentrant, Q, "rv:text");
    let s = ss(&p, 0);
    let posted = |text: &str| {
        put_text("rv:text", text);
        until(text, || woken(&p, 0));
        assert!(s.ef_test(EfId(2)), "{text}");
    };
    assert!(s.ef_test(EfId(2)), "the first event's flag");
    assert!(!s.pv_get_q(Q));
    assert!(!s.ef_test(EfId(2)));
    for text in ["x", "5", "y"] {
        posted(text);
    }
    assert!(s.pv_get_q(Q));
    assert_eq!(s.var().q.get(), 5);
    assert!(!s.pv_get_q(Q));
}
