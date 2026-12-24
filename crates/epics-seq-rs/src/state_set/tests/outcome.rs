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

fn models() -> [Arc<Program<Vars>>; 2] {
    [reentrant(1), safe(1)].map(|p| {
        assign(&p, N, "xxx:n", true);
        p
    })
}

/// An event with `status`, which the state set takes as at its next `when`.
fn event(p: &Program<Vars>, ch: ChId, status: PvStat) -> Told {
    let of = meta(status, PvSevr::Major, "event", 1);
    p.ss_write_buffer(ch, BufSrc::Pv(&EpicsValue::Long(1)), Some(of), true);
    if p.table.vars.safe() {
        p.ss_read_buffer(0, ch, true);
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
fn a_failure_is_told_from_the_complete_call_to_the_next_event() {
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        for status in [PvStat::Error, PvStat::Disconn] {
            let last = event(p, N, PvStat::Hihi);
            ended(p, ev, N, status);
            assert_eq!(meta_of(&s, N), last, "nobody asked");
            for _ in 0..2 {
                assert!(asked(&s, ev, N, 1));
                assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
            }
            let next = event(p, N, PvStat::Lolo);
            assert_eq!(meta_of(&s, N), next);
            assert!(asked(&s, ev, N, 1));
            assert_eq!(meta_of(&s, N), next, "it is told once");
        }
    }
}

/// The channel is back, with an event, before the program asks.
#[test]
fn a_request_lost_with_its_circuit_is_lost_after_the_reconnect() {
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        ended(p, ev, N, PvStat::Disconn);
        connect(p, N, false);
        connect(p, N, true);
        event(p, N, PvStat::Ok);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), failure(PvStat::Disconn), "{ev:?}");
    }
}

/// On a channel whose value does not change no event ever ends a failure: the
/// answer to the next request does, though the program does not ask for it.
#[test]
fn an_answer_ends_the_failure_told_before_its_request() {
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        let last = event(p, N, PvStat::Hihi);
        for next in REQUESTS {
            for status in [PvStat::Error, PvStat::Disconn] {
                ended(p, ev, N, status);
                assert!(asked(&s, ev, N, 1));
                ended(p, next, N, PvStat::Error);
                assert_eq!(meta_of(&s, N), failure(status), "refused again");
                ended(p, next, N, PvStat::Ok);
                assert_eq!(meta_of(&s, N), last, "{ev:?}, then {next:?}");
            }
        }
    }
}

#[test]
fn an_answer_leaves_the_failure_told_after_its_request() {
    for p in models() {
        let s = ss(&p, 0);
        ended(&p, PvEventType::Get, N, PvStat::Disconn);
        assert!(s.pv_get_complete(N));
        let put = pend(&p, PvEventType::Put, 0, N);
        ended(&p, PvEventType::Get, N, PvStat::Error);
        assert!(s.pv_get_complete(N));
        complete(&p, PvEventType::Put, &put, PvStat::Ok);
        assert!(asked(&s, PvEventType::Put, N, 1));
        assert_eq!(meta_of(&s, N), failure(PvStat::Error));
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

/// A put out of time is over; its late answer is nobody's, the next one's
/// ends the failure.
#[test]
fn a_timeout_is_told_until_the_next_requests_answer() {
    let _log = ErrlogCapture::start();
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        let late = pend(p, ev, 0, N);
        assert_eq!(s.wait_complete(ev, N, 0.0), PvStat::Timeout);
        complete(p, ev, &late, PvStat::Ok);
        assert_eq!(meta_of(&s, N).0, PvStat::Timeout, "{ev:?}");
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N).0, PvStat::Timeout, "{ev:?}");
        pend(p, ev, 0, N);
        let done = complete_after(p, ev, N, 0);
        assert_eq!(s.wait_complete(ev, N, 5.0), PvStat::Ok);
        done.join().unwrap();
        assert_eq!(meta_of(&s, N), OK, "{ev:?}");
    }
}

#[test]
fn a_wait_returns_the_failure_of_its_request() {
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        for status in [PvStat::Error, PvStat::Disconn] {
            ended(p, ev, N, status);
            assert_eq!(s.wait_complete(ev, N, 5.0), status);
            assert_eq!(meta_of(&s, N), failure(status), "{ev:?}");
        }
    }
}

/// The program that waits for all of an array asks for the statuses then,
/// though the first element had an event in between.
#[test]
fn an_arrays_failures_are_told_when_all_of_it_is_complete() {
    for ev in REQUESTS {
        let p = reentrant(1);
        let s = ss(&p, 0);
        assign(&p, M, "xxx:m0", true);
        assign(&p, M.offset(1), "xxx:m1", true);
        ended(&p, ev, M, PvStat::Error);
        let second = pend(&p, ev, 0, M.offset(1));
        assert!(!asked(&s, ev, M, 2));
        assert_eq!(
            meta_of(&s, M),
            failure(PvStat::Error),
            "{ev:?}, its flag set"
        );
        let between = event(&p, M, PvStat::Ok);
        assert!(!asked(&s, ev, M, 2));
        assert_eq!(meta_of(&s, M), between, "{ev:?}, told already");
        complete(&p, ev, &second, PvStat::Ok);
        assert!(asked(&s, ev, M, 2));
        assert_eq!(meta_of(&s, M), failure(PvStat::Error), "{ev:?}");
        assert_eq!(meta_of(&s, M.offset(1)), OK, "{ev:?}");
        let next = event(&p, M, PvStat::Ok);
        assert!(asked(&s, ev, M, 2));
        assert_eq!(meta_of(&s, M), next, "{ev:?}");
    }
}

/// The call that is done tells the same failure again, here after another
/// request was made.
#[test]
fn an_answer_ends_a_failure_told_twice() {
    for ev in REQUESTS {
        let p = reentrant(1);
        let s = ss(&p, 0);
        assign(&p, M, "xxx:m0", true);
        assign(&p, M.offset(1), "xxx:m1", true);
        ended(&p, ev, M, PvStat::Error);
        let second = pend(&p, ev, 0, M.offset(1));
        assert!(!asked(&s, ev, M, 2));
        let other = REQUESTS[usize::from(ev == PvEventType::Get)];
        let next = pend(&p, other, 0, M);
        complete(&p, ev, &second, PvStat::Ok);
        assert!(asked(&s, ev, M, 2));
        assert_eq!(meta_of(&s, M), failure(PvStat::Error), "{ev:?}");
        complete(&p, other, &next, PvStat::Ok);
        assert_eq!(meta_of(&s, M), OK, "{ev:?}");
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
    ended(&p, PvEventType::Get, N, PvStat::Ok);
    connect(&p, N, false);
    assert!(copies(), "an answered get, the circuit lost since");
    assert!(!copies(), "no get, disconnected");
    ended(&p, PvEventType::Get, N, PvStat::Ok);
    assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
    assert!(!copies(), "an answered get of the pv before");
    ended(&p, PvEventType::Get, N, PvStat::Disconn);
    assert!(!copies(), "a lost get");
    assert!(!copies(), "and asked again");
}

#[test]
fn a_cancelled_or_reassigned_requests_failure_is_not_told() {
    for (p, ev) in models().iter().flat_map(|p| REQUESTS.map(|ev| (p, ev))) {
        let s = ss(p, 0);
        ended(p, ev, N, PvStat::Error);
        match ev {
            PvEventType::Get => s.pv_get_cancel(N),
            _ => s.pv_put_cancel(N),
        }
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), OK, "{ev:?} cancelled");
        ended(p, ev, N, PvStat::Error);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        assert!(asked(&s, ev, N, 1));
        assert_eq!(meta_of(&s, N), OK, "{ev:?} of the pv before");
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

#[test]
fn an_unassigned_pvs_failure_is_over_for_the_next_one() {
    for p in models() {
        let s = ss(&p, 0);
        ended(&p, PvEventType::Put, N, PvStat::Error);
        assert!(asked(&s, PvEventType::Put, N, 1));
        assert_eq!(s.pv_assign(N, ""), PvStat::Ok);
        assert_eq!(s.pv_assign(N, "xxx:other"), PvStat::Ok);
        assert!(s.pv_get_complete(N));
        assert_eq!(meta_of(&s, N), OK);
    }
}

#[test]
fn a_queued_element_ends_a_failure() {
    for p in [reentrant(1), safe(1)] {
        let s = ss(&p, 0);
        assign(&p, Q, "xxx:q", true);
        ended(&p, PvEventType::Put, Q, PvStat::Error);
        assert!(asked(&s, PvEventType::Put, Q, 1));
        queued(&p, &[7]);
        assert_eq!(meta_of(&s, Q), failure(PvStat::Error));
        assert!(s.pv_get_q(Q));
        assert_eq!(s.pv_status(Q), PvStat::Hihi);
    }
}

/// From the server's answer to `pvStatus`, on a monitored pv that posts no
/// event for a refusal nor for a put of the value it has.
#[test]
fn a_circuits_refusal_or_loss_ends_with_the_next_answer() {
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
                let still = (PvStat::Ok, told.clone());
                assert_eq!(plain.join().unwrap(), still, "it has no answer");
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
