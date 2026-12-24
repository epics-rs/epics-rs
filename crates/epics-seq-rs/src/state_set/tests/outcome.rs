//! How a get or put ended, as the program is told: by the call that waits for
//! it or says it is complete, whatever its channel did since. C asks there
//! whether the channel is connected by then (`check_connected`, `seq_if.c`),
//! so a refused request, and one lost with a circuit that is back, are done
//! with `pvStatOK`.

use std::thread::spawn;

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_ca_rs::protocol::{ECA_GETFAIL, ECA_NORMAL, ECA_PUTFAIL};

use super::circuit::with_circuit;
use super::*;
use crate::task::BufSrc;

const REQUESTS: [PvEventType; 2] = [PvEventType::Get, PvEventType::Put];

type Told = (PvStat, PvSevr, Option<String>);

fn models(state_sets: usize) -> [Arc<Program<Vars>>; 2] {
    [reentrant(state_sets), safe(state_sets)].map(|p| {
        assign(&p, N, "xxx:n", true);
        p
    })
}

fn cases(state_sets: usize) -> impl Iterator<Item = (Arc<Program<Vars>>, PvEventType)> {
    REQUESTS
        .into_iter()
        .flat_map(move |ev| models(state_sets).map(|p| (p, ev)))
}

/// An event with `status`, which the state sets take as at their next `when`.
fn event(p: &Program<Vars>, ch: ChId, status: PvStat) -> Told {
    let of = meta(status, PvSevr::Major, "event", 1);
    p.ss_write_buffer(ch, BufSrc::Pv(&EpicsValue::Long(1)), Some(of), true);
    if p.table.vars.safe() {
        for ss in 0..p.ss.len() {
            p.ss_read_buffer(ss, ch, true);
        }
    }
    (status, PvSevr::Major, Some("event".into()))
}

/// A request of `ch` that ended with `status`; the program has not asked.
fn ended(p: &Arc<Program<Vars>>, ev: PvEventType, ch: ChId, status: PvStat) {
    let req = pend(p, ev, 0, ch);
    complete(p, ev, &req, status);
}

fn asked(s: &StateSet<Vars>, ev: PvEventType, ch: ChId, length: u32) -> bool {
    match ev {
        PvEventType::Get => s.pv_array_get_complete(ch, length, false, None),
        _ => s.pv_put_complete(ch, length, false, None),
    }
}

fn failure(status: PvStat) -> Told {
    match status {
        PvStat::Disconn => err(status, Some("disconnected")),
        _ => (status, PvSevr::Minor, Some("refused".into())),
    }
}

#[test]
fn a_failure_is_told_by_every_complete_call_and_not_past_an_event() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        for status in [PvStat::Error, PvStat::Disconn] {
            let last = event(&p, N, PvStat::Hihi);
            ended(&p, ev, N, status);
            assert_eq!(meta_of(&s, N), last, "nobody asked");
            for _ in 0..2 {
                assert!(asked(&s, ev, N, 1));
                assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
            }
            for of in [PvStat::Lolo, PvStat::Ok] {
                let next = event(&p, N, of);
                assert_eq!(meta_of(&s, N), next, "nobody asked since");
                assert!(asked(&s, ev, N, 1));
                assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
            }
            ended(&p, ev, N, PvStat::Ok);
            let next = event(&p, N, PvStat::Lolo);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), next, "{ev:?}, the next one answered");
        }
    }
}

/// `when (pvPutComplete(a) && pvPutComplete(b))`, with an event of the one
/// that failed while the other is pending.
#[test]
fn a_condition_on_two_requests_keeps_the_failure_of_either() {
    let cases = REQUESTS.into_iter().flat_map(|ev| {
        [[N, M], [M, N]].map(|order| [true, false].map(|fails_first| (ev, order, fails_first)))
    });
    for p in models(1) {
        assign(&p, M, "xxx:m0", true);
        let s = ss(&p, 0);
        for (ev, order, fails_first) in cases.clone().flatten() {
            let both = || order.iter().all(|&ch| asked(&s, ev, ch, 1));
            for status in [PvStat::Error, PvStat::Disconn] {
                let case = format!("{ev:?}, {order:?}, N first: {fails_first}, {status:?}");
                let [n, m] = [N, M].map(|ch| pend(&p, ev, 0, ch));
                assert!(!both(), "{case}");
                if fails_first {
                    complete(&p, ev, &n, status);
                } else {
                    complete(&p, ev, &m, PvStat::Ok);
                }
                for _ in 0..2 {
                    assert!(!both(), "{case}");
                    event(&p, N, PvStat::Ok);
                }
                if fails_first {
                    complete(&p, ev, &m, PvStat::Ok);
                } else {
                    complete(&p, ev, &n, status);
                }
                assert!(both(), "{case}");
                assert_eq!(meta_of(&s, N), failure(status), "{case}");
                assert_eq!(meta_of(&s, M), OK, "{case}");
            }
        }
    }
}

/// The channel is back, with an event, before the program asks for the
/// request it could not make.
#[test]
fn a_request_that_could_not_be_made_has_failed_for_every_complete_call() {
    let _log = ErrlogCapture::start();
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        let request = |comp| match ev {
            PvEventType::Get => s.pv_get(N, comp),
            _ => s.pv_put(N, comp),
        };
        for comp in [CompType::Async, CompType::Sync] {
            // The channel of these tests has no pv, so every call is refused.
            for (connected, told) in [
                (true, err(PvStat::Error, None)),
                (false, failure(PvStat::Disconn)),
            ] {
                ended(&p, ev, N, PvStat::Ok);
                connect(&p, N, connected);
                assert_ne!(request(comp), PvStat::Ok);
                connect(&p, N, true);
                for _ in 0..2 {
                    let next = event(&p, N, PvStat::Ok);
                    assert_eq!(meta_of(&s, N), next);
                    assert!(asked(&s, ev, N, 1));
                    assert_eq!(meta_of(&s, N), told, "{ev:?} {comp:?}");
                }
            }
        }
    }
}

#[test]
fn a_refused_plain_put_leaves_the_end_of_the_last_put() {
    let _log = ErrlogCapture::start();
    for p in models(1) {
        let s = ss(&p, 0);
        for connected in [true, false] {
            for status in [PvStat::Ok, PvStat::Error] {
                ended(&p, PvEventType::Put, N, status);
                connect(&p, N, connected);
                assert_ne!(s.pv_put(N, CompType::Default), PvStat::Ok);
                connect(&p, N, true);
                let last = event(&p, N, PvStat::Hihi);
                assert!(asked(&s, PvEventType::Put, N, 1));
                let told = match status {
                    PvStat::Ok => last,
                    _ => failure(status),
                };
                assert_eq!(meta_of(&s, N), told, "connected: {connected}");
            }
        }
    }
}

/// The channel is back, with an event, before the program asks.
#[test]
fn a_request_lost_with_its_circuit_is_lost_after_the_reconnect() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        ended(&p, ev, N, PvStat::Disconn);
        connect(&p, N, false);
        connect(&p, N, true);
        event(&p, N, PvStat::Ok);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), failure(PvStat::Disconn), "{ev:?}");
    }
}

/// Two state sets on one pv, as each has its own requests: C writes a failure
/// into the status they share without `+s`.
#[test]
fn a_failure_is_told_to_the_state_set_whose_request_it_was() {
    for (p, ev) in cases(2) {
        let [fails, other] = [ss(&p, 0), ss(&p, 1)];
        let last = event(&p, N, PvStat::Hihi);
        ended(&p, ev, N, PvStat::Error);
        assert!(asked(&fails, ev, N, 1));
        for next in REQUESTS {
            assert!(asked(&other, next, N, 1));
            assert_eq!(meta_of(&other, N), last, "{ev:?}, no request of its own");
            let req = pend(&p, next, 1, N);
            complete(&p, next, &req, PvStat::Ok);
            assert_eq!(other.wait_complete(next, N, 5.0), PvStat::Ok);
            assert_eq!(meta_of(&other, N), last, "{ev:?}, {next:?} answered");
            assert_eq!(meta_of(&fails, N), failure(PvStat::Error), "{ev:?}");
        }
        let req = pend(&p, ev, 1, N);
        complete(&p, ev, &req, PvStat::Disconn);
        assert!(asked(&other, ev, N, 1));
        assert_eq!(meta_of(&other, N), failure(PvStat::Disconn), "{ev:?}");
        assert_eq!(meta_of(&fails, N), failure(PvStat::Error), "{ev:?}");
    }
}

/// On a channel whose value does not change no event ever ends a failure: the
/// next request does, though the program does not ask how it ended. Of the
/// other kind, it leaves a complete call its answer.
#[test]
fn the_next_request_ends_the_failure_told() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        let last = event(&p, N, PvStat::Hihi);
        for next in REQUESTS {
            for status in [PvStat::Error, PvStat::Disconn] {
                ended(&p, ev, N, status);
                assert!(asked(&s, ev, N, 1));
                assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
                ended(&p, next, N, PvStat::Ok);
                assert_eq!(meta_of(&s, N), last, "{ev:?}, then {next:?}");
                assert!(asked(&s, ev, N, 1));
                let told = if next == ev {
                    last.clone()
                } else {
                    failure(status)
                };
                assert_eq!(meta_of(&s, N), told, "{ev:?} asked after {next:?}");
            }
        }
    }
}

/// So does a put without completion, for the puts of its own state set. One
/// still pending ends as it ends.
#[test]
fn a_plain_put_ends_the_failure_of_the_last_put() {
    for (var, name) in [(VarModel::Reentrant, "rv:v"), (VarModel::Safe, "rv:w")] {
        let p = program_on(table(var, 0, 2), served_db());
        let [puts, other] = [ss(&p, 0), ss(&p, 1)];
        assert_eq!(puts.pv_assign(W, name), PvStat::Ok);
        until("the connection", || puts.pv_connected(W));
        let fail = |ev, index| {
            let req = pend(&p, ev, index, W);
            complete(&p, ev, &req, PvStat::Error);
            assert!(asked(&ss(&p, index), ev, W, 1));
        };
        for index in [0, 1] {
            fail(PvEventType::Put, index);
        }
        fail(PvEventType::Get, 0);
        assert_eq!(puts.pv_put(W, CompType::Default), PvStat::Ok);
        assert_eq!(meta_of(&puts, W), OK, "{name}");
        assert!(asked(&puts, PvEventType::Put, W, 1));
        assert_eq!(meta_of(&puts, W), OK, "{name}, asked");
        assert!(asked(&other, PvEventType::Put, W, 1));
        assert_eq!(meta_of(&other, W), failure(PvStat::Error), "{name}");
        for _ in 0..2 {
            assert!(asked(&puts, PvEventType::Get, W, 1));
            assert_eq!(meta_of(&puts, W), failure(PvStat::Error), "{name}, the get");
            assert!(asked(&puts, PvEventType::Put, W, 1));
            assert_eq!(meta_of(&puts, W), OK, "{name}, put after the get");
        }
        let get = pend(&p, PvEventType::Get, 0, W);
        assert_eq!(puts.pv_put(W, CompType::Default), PvStat::Ok);
        complete(&p, PvEventType::Get, &get, PvStat::Error);
        assert!(asked(&puts, PvEventType::Get, W, 1));
        assert!(asked(&puts, PvEventType::Put, W, 1));
        let told = meta_of(&puts, W);
        assert_eq!(told, failure(PvStat::Error), "{name}, put before its end");

        let pending = pend(&p, PvEventType::Put, 0, W);
        assert_eq!(puts.pv_put(W, CompType::Default), PvStat::Ok);
        assert!(!asked(&puts, PvEventType::Put, W, 1), "{name}, pending");
        complete(&p, PvEventType::Put, &pending, PvStat::Error);
        assert!(asked(&puts, PvEventType::Put, W, 1));
        assert_eq!(meta_of(&puts, W), failure(PvStat::Error), "{name}, pending");
    }
}

fn other_kind(ev: PvEventType) -> PvEventType {
    match ev {
        PvEventType::Get => PvEventType::Put,
        _ => PvEventType::Get,
    }
}

/// The request that failed was made, and one refused at the call, while the
/// answered one was under way.
#[test]
fn an_answer_leaves_the_failure_told_after_its_request() {
    let _log = ErrlogCapture::start();
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        let answered = other_kind(ev);
        let req = pend(&p, answered, 0, N);
        ended(&p, ev, N, PvStat::Error);
        assert!(asked(&s, ev, N, 1));
        complete(&p, answered, &req, PvStat::Ok);
        for _ in 0..2 {
            assert!(asked(&s, answered, N, 1));
            assert_eq!(meta_of(&s, N), failure(PvStat::Error), "{ev:?}");
        }
        let req = pend(&p, answered, 0, N);
        assert_eq!(s.pv_put(N, CompType::Default), PvStat::Error);
        let refused = err(PvStat::Error, None);
        assert_eq!(meta_of(&s, N), refused, "{ev:?}");
        complete(&p, answered, &req, PvStat::Ok);
        assert!(asked(&s, answered, N, 1));
        assert_eq!(meta_of(&s, N), refused, "{ev:?}, a plain put");
    }
}

/// A state that looks at a failed request tells its failure each time, on a
/// channel without an event since: the answered one another state looks at,
/// made after the failure, is not to read as failed for that.
#[test]
fn an_answer_ends_the_failure_told_of_a_request_over_before() {
    for (p, ev) in cases(2) {
        let s = ss(&p, 0);
        let last = event(&p, N, PvStat::Hihi);
        let next = other_kind(ev);
        for status in [PvStat::Error, PvStat::Disconn] {
            ended(&p, ev, N, status);
            assert!(asked(&s, ev, N, 1));
            assert!(asked(&s, next, N, 1));
            assert_eq!(meta_of(&s, N), failure(status), "{ev:?}, no {next:?} since");
            for _ in 0..2 {
                let req = pend(&p, next, 0, N);
                assert!(asked(&s, ev, N, 1));
                assert!(!asked(&s, next, N, 1));
                assert_eq!(meta_of(&s, N), failure(status), "{ev:?}, {next:?} pending");
                complete(&p, next, &req, PvStat::Ok);
                for _ in 0..2 {
                    assert!(asked(&s, ev, N, 1));
                    assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
                    assert!(asked(&s, next, N, 1));
                    assert_eq!(meta_of(&s, N), last, "{next:?} after {ev:?}");
                }
            }
            match next {
                PvEventType::Get => s.pv_get_cancel(N),
                _ => s.pv_put_cancel(N),
            };
        }
    }
}

/// As in C, but for the state set that asks alone.
#[test]
fn a_complete_call_with_no_request_behind_it_tells_a_lost_circuit() {
    for (p, ev) in cases(2) {
        let [s, other] = [ss(&p, 0), ss(&p, 1)];
        let none: [(&str, &dyn Fn()); 3] = [
            ("never asked", &|| {}),
            ("cancelled", &|| {
                pend(&p, ev, 0, N);
                match ev {
                    PvEventType::Get => s.pv_get_cancel(N),
                    _ => s.pv_put_cancel(N),
                };
            }),
            ("a plain put since", &|| {
                ended(&p, PvEventType::Put, N, PvStat::Error);
                s.req_slot(PvEventType::Put, N).lock().supersede();
            }),
        ];
        for (case, since) in none {
            since();
            connect(&p, N, false);
            let last = event(&p, N, PvStat::Hihi);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), failure(PvStat::Disconn), "{ev:?}, {case}");
            assert_eq!(meta_of(&other, N), last, "{ev:?}, {case}, state set 1");
            connect(&p, N, true);
            let back = event(&p, N, PvStat::Ok);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), back, "{ev:?}, {case}, back");
        }
    }
}

/// Under `+s` the copy of an event older than the failure leaves it.
#[test]
fn a_copy_of_the_shared_meta_keeps_a_newer_failure() {
    let p = safe(1);
    assign(&p, N, "xxx:n", true);
    let s = ss(&p, 0);
    let of = meta(PvStat::Hihi, PvSevr::Major, "event", 1);
    p.ss_write_buffer(N, BufSrc::Pv(&EpicsValue::Long(5)), Some(of), true);
    ended(&p, PvEventType::Put, N, PvStat::Error);
    assert!(asked(&s, PvEventType::Put, N, 1));
    p.ss_read_buffer(0, N, true);
    assert_eq!(s.var().n.get(), 5);
    assert_eq!(meta_of(&s, N), failure(PvStat::Error));
    ended(&p, PvEventType::Put, N, PvStat::Ok);
    assert_eq!(meta_of(&s, N).0, PvStat::Hihi);
}

/// A request out of time is over, and its late answer is nobody's.
#[test]
fn a_timeout_is_told_until_the_next_request() {
    let _log = ErrlogCapture::start();
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        let late = pend(&p, ev, 0, N);
        assert_eq!(s.wait_complete(ev, N, 0.0), PvStat::Timeout);
        complete(&p, ev, &late, PvStat::Ok);
        assert_eq!(meta_of(&s, N).0, PvStat::Timeout, "{ev:?}");
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N).0, PvStat::Timeout, "{ev:?}");
        pend(&p, ev, 0, N);
        let done = complete_after(&p, ev, N, 0);
        assert_eq!(s.wait_complete(ev, N, 5.0), PvStat::Ok);
        done.join().unwrap();
        assert_eq!(meta_of(&s, N), OK, "{ev:?}");
    }
}

#[test]
fn a_wait_returns_the_failure_of_its_request() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        for status in [PvStat::Error, PvStat::Disconn] {
            ended(&p, ev, N, status);
            assert_eq!(s.wait_complete(ev, N, 5.0), status);
            assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
            event(&p, N, PvStat::Ok);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), failure(status), "{ev:?}, asked again");
        }
    }
}

/// The program that waits for all of an array asks for the statuses then,
/// though the first element had an event in between.
#[test]
fn an_arrays_failures_are_told_by_every_call_until_the_next_request() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        assign(&p, M, "xxx:m0", true);
        assign(&p, M.offset(1), "xxx:m1", true);
        ended(&p, ev, M, PvStat::Error);
        let second = pend(&p, ev, 0, M.offset(1));
        let asked_after_an_event = |done| {
            event(&p, M, PvStat::Ok);
            assert_eq!(asked(&s, ev, M, 2), done);
            assert_eq!(meta_of(&s, M), failure(PvStat::Error), "{ev:?}, {done}");
        };
        asked_after_an_event(false);
        asked_after_an_event(false);
        complete(&p, ev, &second, PvStat::Ok);
        asked_after_an_event(true);
        asked_after_an_event(true);
        assert_eq!(meta_of(&s, M.offset(1)), OK, "{ev:?}");
        ended(&p, ev, M, PvStat::Ok);
        let next = event(&p, M, PvStat::Ok);
        assert!(asked(&s, ev, M, 2));
        assert_eq!(meta_of(&s, M), next, "{ev:?}, the next one answered");
    }
}

/// Under `+s`, where a complete get is copied in. With none behind it the
/// call copies as in C, from a connected channel only.
#[test]
fn a_complete_call_copies_an_answered_get_and_no_value_it_did_not_bring() {
    let p = safe(1);
    assign(&p, N, "xxx:n", true);
    let s = ss(&p, 0);
    p.var().n.set(1);
    let copies = || {
        s.var().n.set(7);
        assert!(s.pv_get_complete(N));
        s.var().n.get() == 1
    };
    assert!(copies(), "no get, connected");
    connect(&p, N, false);
    assert!(!copies(), "no get, disconnected");
    connect(&p, N, true);
    ended(&p, PvEventType::Get, N, PvStat::Ok);
    connect(&p, N, false);
    assert!(copies(), "an answered get, the circuit lost since");
    assert!(copies(), "and asked again");
    ended(&p, PvEventType::Get, N, PvStat::Ok);
    assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
    assert!(!copies(), "an answered get of the pv before");
    ended(&p, PvEventType::Get, N, PvStat::Disconn);
    assert!(!copies(), "a lost get");
    assert!(!copies(), "and asked again");
}

/// What was told before the cancel stays, as in C, for an event to end.
#[test]
fn a_cancelled_or_reassigned_requests_failure_is_not_told() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        let cancel = || match ev {
            PvEventType::Get => s.pv_get_cancel(N),
            _ => s.pv_put_cancel(N),
        };
        ended(&p, ev, N, PvStat::Error);
        cancel();
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), OK, "{ev:?} cancelled");
        ended(&p, ev, N, PvStat::Error);
        assert!(asked(&s, ev, N, 1));
        cancel();
        assert_eq!(
            meta_of(&s, N),
            failure(PvStat::Error),
            "{ev:?}, told before"
        );
        let last = event(&p, N, PvStat::Hihi);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), last, "{ev:?}, told before");
        ended(&p, ev, N, PvStat::Error);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        assert!(asked(&s, ev, N, 1));
        let not_yet = failure(PvStat::Disconn);
        assert_eq!(meta_of(&s, N), not_yet, "{ev:?} of the pv before");
    }
}

/// The last event's alarm stays, as C keeps it from one pv to the next.
#[test]
fn a_pv_assigned_in_the_place_of_another_has_none_of_its_failures() {
    for p in [reentrant(2), safe(2)] {
        assign(&p, N, "xxx:n", true);
        let state_sets = [ss(&p, 0), ss(&p, 1)];
        for s in &state_sets {
            s.set_error(N, PvStat::Error, message("refused"));
            assert_eq!(s.pv_status(N), PvStat::Error);
        }
        assert_eq!(state_sets[0].pv_assign(N, "xxx:other"), PvStat::Ok);
        for s in &state_sets {
            assert_eq!(meta_of(s, N), OK);
        }
    }
}

/// The state set that waits has not run since its request failed.
#[test]
fn a_wait_returns_the_failure_of_a_pv_replaced_since() {
    for p in [reentrant(2), safe(2)] {
        assign(&p, N, "xxx:n", true);
        let [waits, assigns] = [ss(&p, 0), ss(&p, 1)];
        for ev in REQUESTS {
            ended(&p, ev, N, PvStat::Disconn);
            for name in ["xxx:other", "xxx:another"] {
                assert_eq!(assigns.pv_assign(N, name), PvStat::Ok);
            }
            assert_eq!(waits.wait_complete(ev, N, 5.0), PvStat::Disconn, "{ev:?}");
            assert_eq!(meta_of(&waits, N), OK, "{ev:?} of the pv before");
        }
    }
}

/// No answer comes to a request behind a `pvAssign`, as in C, unless the
/// `pvAssign` came inside the call and the request went out on the next pv.
#[test]
fn a_request_pending_at_a_pv_assign_ends_without_a_word_on_the_next_pv() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        for status in [PvStat::Timeout, PvStat::Disconn, PvStat::Error] {
            let req = pend(&p, ev, 0, N);
            for name in ["xxx:other", "xxx:another"] {
                assert_eq!(s.pv_assign(N, name), PvStat::Ok);
                assert!(!asked(&s, ev, N, 1), "{ev:?}");
            }
            match status {
                PvStat::Disconn => {
                    let lost = Some(PvFailure::disconnected());
                    s.req_slot(ev, N).lock().end(lost);
                }
                PvStat::Error => complete(&p, ev, &req, status),
                _ => {}
            }
            assert_eq!(s.wait_complete(ev, N, 0.0), status, "{ev:?}");
            assert_eq!(meta_of(&s, N), OK, "{ev:?} {status:?} of the pv before");
            connect(&p, N, true);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), OK, "{ev:?} {status:?}, asked");
        }
    }
}

/// Another state set unassigned the channel inside the call.
#[test]
fn a_request_refused_without_a_pv_is_not_told_of_the_next_one() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        assert_eq!(s.pv_assign(N, ""), PvStat::Ok);
        let refused = s.check_connected(Some(s.req_slot(ev, N)), N);
        assert_eq!(refused, PvStat::Disconn);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        connect(&p, N, true);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), OK, "{ev:?}");
    }
}

#[test]
fn an_unassigned_pvs_failure_is_over_for_the_next_one() {
    for p in models(1) {
        let s = ss(&p, 0);
        ended(&p, PvEventType::Put, N, PvStat::Error);
        assert!(asked(&s, PvEventType::Put, N, 1));
        assert_eq!(s.pv_assign(N, ""), PvStat::Ok);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        assert!(asked(&s, PvEventType::Put, N, 1));
        assert_eq!(meta_of(&s, N), failure(PvStat::Disconn));
    }
}

/// Under `+s` the state set's copy still has the status of the pv before.
#[test]
fn a_pv_assigned_after_none_tells_its_failures() {
    for (p, ev) in cases(1) {
        let s = ss(&p, 0);
        event(&p, N, PvStat::Hihi);
        assert_eq!(s.pv_assign(N, ""), PvStat::Ok);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        ended(&p, ev, N, PvStat::Error);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), failure(PvStat::Error), "{ev:?}");
    }
}

/// Without `+s` the element's status is that of every state set, as in C.
#[test]
fn a_queued_element_ends_a_failure() {
    for p in models(2) {
        let state_sets = [ss(&p, 0), ss(&p, 1)];
        assign(&p, Q, "xxx:q", true);
        for (index, s) in state_sets.iter().enumerate() {
            let req = pend(&p, PvEventType::Put, index, Q);
            complete(&p, PvEventType::Put, &req, PvStat::Error);
            assert!(asked(s, PvEventType::Put, Q, 1));
        }
        queued(&p, &[7]);
        let [takes, other] = &state_sets;
        assert_eq!(meta_of(takes, Q), failure(PvStat::Error));
        assert!(takes.pv_get_q(Q));
        assert_eq!(takes.pv_status(Q), PvStat::Hihi);
        let status = match p.table.vars.safe() {
            true => PvStat::Error,
            false => PvStat::Hihi,
        };
        assert_eq!(other.pv_status(Q), status);
    }
}

/// From the server's answer to `pvStatus`, on a monitored pv that posts no
/// event for a refusal nor for a put of the value it has.
#[test]
fn a_circuits_refusal_or_loss_ends_with_the_next_put() {
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        let request = |ev, comp| {
            let prog = circuit.prog.clone();
            spawn(move || {
                let s = ss(&prog, 0);
                let status = match ev {
                    PvEventType::Get => s.pv_get(W, comp),
                    _ => s.pv_put(W, comp),
                };
                (status, meta_of(&s, W))
            })
        };
        let refused = |text: &str| (PvStat::Error, PvSevr::Minor, Some(text.into()));
        let lost = err(PvStat::Disconn, Some("disconnected"));
        {
            let served = circuit.server.monitored("P").await;
            served.segment([served.event("P", 2.0)]);
        }
        circuit.called().await;
        for (ev, loses, told) in [
            (
                PvEventType::Put,
                false,
                refused("Channel write request failed"),
            ),
            (
                PvEventType::Get,
                false,
                refused("Channel read request failed"),
            ),
            (PvEventType::Put, true, lost.clone()),
            (PvEventType::Get, true, lost),
        ] {
            let failed = request(ev, CompType::Sync);
            {
                // Held over the join: no reconnect brings an event yet.
                let mut served = match ev {
                    PvEventType::Get => circuit.server.read("P").await,
                    _ => circuit.server.written("P").await,
                };
                let answer = match ev {
                    _ if loses => served.disconnect("P"),
                    PvEventType::Get => served.refused("P", ECA_GETFAIL),
                    _ => served.written("P", ECA_PUTFAIL),
                };
                served.segment([answer]);
                assert_eq!(failed.join().unwrap(), (told.0, told.clone()), "{ev:?}");
                if loses {
                    until("the loss", || !s.pv_connected(W));
                }
            }
            if loses {
                until("the reconnect", || s.pv_connected(W));
            } else {
                circuit.called().await;
                let plain = request(PvEventType::Put, CompType::Default);
                assert_eq!(
                    plain.join().unwrap(),
                    (PvStat::Ok, OK),
                    "{ev:?}, a plain put"
                );
            }
            let taken = request(PvEventType::Put, CompType::Sync);
            {
                let mut served = circuit.server.written("P").await;
                let answer = served.written("P", ECA_NORMAL);
                served.segment([answer]);
            }
            assert_eq!(taken.join().unwrap(), (PvStat::Ok, OK), "behind {told:?}");
        }
    });
}
