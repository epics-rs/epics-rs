//! A `SYNC` get of a channel that has had no circuit since its assignment
//! waits for one within its own timeout. C's goes unsent and times out
//! (`seq_pvGetTmo` asks for no connection), so no program written for C sees
//! it fail at once.

use std::sync::mpsc::{Receiver, channel};
use std::thread::spawn;

use fact_budget::FACT_BUDGET;
use raw_ca::scripted::Stall;

use super::circuit::{Circuit, with_circuit};
use super::*;

/// Longer than any test: what ends such a call is not its timeout.
const LONG: f64 = 3600.0;

type Told = (PvStat, (PvStat, PvSevr, Option<String>), f64);

fn told(status: PvStat, s: &StateSet<Vars>) -> Told {
    (status, meta_of(s, W), s.var().w.get()[0])
}

/// `W`, not monitored, on a pv whose IOC takes no request until the [`Stall`]
/// drops.
fn unconnected(circuit: &Circuit) -> Stall<'_> {
    let s = ss(&circuit.prog, 0);
    let stall = circuit.server.stall('q');
    assert_eq!(s.pv_stop_monitor(W), PvStat::Ok);
    assert_eq!(s.pv_assign(W, "q"), PvStat::Ok);
    stall
}

/// State set `index`'s `SYNC` get of `W`, under way: a plain `pvGet` is one
/// without option `+a`.
fn get(prog: &Arc<Program<Vars>>, index: usize) -> Receiver<Told> {
    let (tx, rx) = channel();
    let s = ss(prog, index);
    let comp = [CompType::Sync, CompType::Default][index];
    spawn(move || tx.send(told(s.pv_get_tmo(W, comp, LONG), &s)));
    until("the get is pending", || {
        pending(prog, PvEventType::Get, index, W).is_some()
    });
    rx
}

#[test]
fn a_connect_sends_the_gets_that_wait_for_it_once() {
    with_circuit(async |circuit| {
        let (prog, server) = (&circuit.prog, &circuit.server);
        let stall = unconnected(circuit);
        let waiting = [0, 1].map(|index| get(prog, index));
        drop(stall);
        for _ in 0..2 {
            let mut served = server.read("q").await;
            let answer = served.read("q", 5.0);
            served.segment([answer]);
        }
        for told in waiting {
            assert_eq!(told.recv_timeout(FACT_BUDGET), Ok((PvStat::Ok, OK, 5.0)));
        }
        // A get sent twice would take this one's answer.
        let next = get(prog, 0);
        let mut served = server.read("q").await;
        let answer = served.read("q", 6.0);
        served.segment([answer]);
        drop(served);
        assert_eq!(next.recv_timeout(FACT_BUDGET), Ok((PvStat::Ok, OK, 6.0)));
    });
}

#[test]
fn a_get_out_of_time_before_the_connect_is_never_sent() {
    with_circuit(async |circuit| {
        let (prog, server) = (&circuit.prog, &circuit.server);
        let s = ss(prog, 0);
        let stall = unconnected(circuit);
        let timeout = err(PvStat::Timeout, Some("get completion failure"));
        for tmo in [0.05, f64::MIN_POSITIVE] {
            let status = s.pv_get_tmo(W, CompType::Sync, tmo);
            assert_eq!(told(status, &s), (PvStat::Timeout, timeout.clone(), 0.0));
            assert!(pending(prog, PvEventType::Get, 0, W).is_none());
        }
        drop(stall);
        until("connected", || s.pv_connected(W));
        let next = get(prog, 0);
        let mut served = server.read("q").await;
        let answer = served.read("q", 6.0);
        served.segment([answer]);
        drop(served);
        assert_eq!(next.recv_timeout(FACT_BUDGET), Ok((PvStat::Ok, OK, 6.0)));
    });
}

/// The wait and the answer share the one timeout.
#[test]
fn what_the_wait_took_is_gone_from_the_timeout() {
    let p = reentrant(1);
    assign(&p, W, "xxx:m", false);
    let req = pend(&p, PvEventType::Get, 0, W);
    let binding = p.dynamic.lock().dbch(W).unwrap().binding;
    let start = std::time::Instant::now();
    let left = std::thread::scope(|scope| {
        scope.spawn(|| p.seq_conn_handler(W, binding, Some(1)));
        ss(&p, 0).wait_circuit(&req, LONG)
    });
    let left = left.expect("connected");
    assert!(left < LONG);
    assert!(left >= LONG - start.elapsed().as_secs_f64());
}

#[test]
fn an_assignment_ends_the_wait_for_the_pv_before() {
    with_circuit(async |circuit| {
        let prog = &circuit.prog;
        let _stall = unconnected(circuit);
        for name in ["r", ""] {
            assert_eq!(ss(prog, 0).pv_assign(W, "q"), PvStat::Ok);
            let waiting = get(prog, 0);
            assert_eq!(ss(prog, 1).pv_assign(W, name), PvStat::Ok);
            let (status, ..) = waiting.recv_timeout(FACT_BUDGET).expect("waits on");
            assert_eq!(status, PvStat::Disconn, "assigned to {name:?}");
        }
    });
}

/// An exit may come from a record's routine, so it waits for no lock of the
/// program's. An exit block's get has nothing to wait for either.
#[test]
fn an_exit_ends_the_wait() {
    with_circuit(async |circuit| {
        let prog = &circuit.prog;
        let _stall = unconnected(circuit);
        let s = ss(prog, 0);
        let waiting = get(prog, 0);
        {
            let _held = prog.dynamic.lock();
            prog.exit();
        }
        let timeout = err(PvStat::Timeout, Some("get completion failure"));
        let ended = (PvStat::Timeout, timeout, 0.0);
        assert_eq!(waiting.recv_timeout(FACT_BUDGET).as_ref(), Ok(&ended));
        let (tx, rx) = channel();
        spawn(move || tx.send(told(s.pv_get_tmo(W, CompType::Sync, LONG), &s)));
        assert_eq!(rx.recv_timeout(FACT_BUDGET), Ok(ended));
    });
}

/// A channel connected without the right to read refuses the get that waited
/// for it as it does the next one.
#[test]
fn a_get_denied_by_the_first_circuit_is_refused() {
    with_circuit(async |circuit| {
        let prog = &circuit.prog;
        circuit.server.leave("q", 2);
        let stall = unconnected(circuit);
        let waiting = get(prog, 0);
        drop(stall);
        let refused = err(PvStat::Error, Some("Read access denied"));
        let refused = (PvStat::Error, refused, 0.0);
        assert_eq!(waiting.recv_timeout(FACT_BUDGET).as_ref(), Ok(&refused));
        let s = ss(prog, 0);
        assert_eq!(told(s.pv_get(W, CompType::Sync), &s), refused);
    });
}

/// A circuit that was there and is lost is not waited for, neither by the get
/// it was asked for nor by the next one.
#[test]
fn a_get_does_not_wait_for_a_circuit_after_the_first() {
    with_circuit(async |circuit| {
        let (prog, server) = (&circuit.prog, &circuit.server);
        let s = ss(prog, 0);
        let stall = unconnected(circuit);
        let waiting = get(prog, 0);
        drop(stall);
        drop(server.read("q").await);
        let _stall = server.stall('q');
        server.read("q").await.close();
        let lost = err(PvStat::Disconn, Some("disconnected"));
        let lost = (PvStat::Disconn, lost, 0.0);
        assert_eq!(waiting.recv_timeout(FACT_BUDGET).as_ref(), Ok(&lost));
        // The get may end before the program hears of the disconnect.
        until("the disconnect", || !s.pv_connected(W));
        let (tx, rx) = channel();
        spawn(move || tx.send(told(s.pv_get_tmo(W, CompType::Sync, LONG), &s)));
        assert_eq!(rx.recv_timeout(FACT_BUDGET), Ok(lost));
    });
}

/// C refuses a put to a channel without a circuit at once, and an `ASYNC` get
/// would be pending until the program cancels it.
#[test]
fn every_other_request_of_a_channel_never_connected_is_refused_at_once() {
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        let _stall = unconnected(circuit);
        let lost = err(PvStat::Disconn, Some("disconnected"));
        let refused = |status| assert_eq!(told(status, &s), (PvStat::Disconn, lost.clone(), 0.0));
        for comp in [CompType::Default, CompType::Async, CompType::Sync] {
            refused(s.pv_put_tmo(W, comp, LONG));
        }
        refused(s.pv_get_tmo(W, CompType::Async, LONG));
    });
}
