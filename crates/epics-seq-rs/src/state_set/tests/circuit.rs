//! A variable's gets and puts beside its monitor, each answered where its
//! circuit delivered the answer (`pvCaGetHandler`, `pvCaMonitorHandler`: both
//! on the circuit's thread as it reads).

use std::thread::spawn;

use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{ECA_NORMAL, ECA_PUTFAIL};
use raw_ca::scripted::{Hold, Server};

use super::*;

/// A program whose `w` is assigned to `P` and monitored, on a server the test
/// writes the segments of.
struct Circuit {
    server: Arc<Server>,
    hold: Hold,
    prog: Arc<Program<Vars>>,
}

impl Circuit {
    async fn new(server: Arc<Server>) -> Self {
        let db = PvDatabase::new();
        install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
        db.scan_control().run();
        let prog = program_on(table(VarModel::Reentrant, 0, 1), &db);
        let hold = Hold::new(server.clone(), prog.pv_sys.context(), "H").await;
        monitored_on(&prog, W, "P");
        Self { server, hold, prog }
    }

    fn w(&self) -> f64 {
        ss(&self.prog, 0).var().w.get()[0]
    }

    /// Waits until the program was called with all its circuit was sent.
    async fn called(&self) {
        self.hold.during(async || ()).await;
    }
}

/// Runs `body` with the program, in a process of its own.
fn with_circuit(body: impl AsyncFnOnce(&Circuit)) {
    let Some(server) = Server::start(None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(async { body(&Circuit::new(server).await).await });
}

/// The variable ends with the value the circuit delivered last, whether a get
/// or an event brought it.
fn a_gets_value_keeps_its_place(comp: CompType) {
    with_circuit(async |circuit| {
        for (before, get, behind, last) in [(2.0, 3.0, None, 3.0), (4.0, 5.0, Some(6.0), 6.0)] {
            let prog = circuit.prog.clone();
            let asked = spawn(move || ss(&prog, 0).pv_get(W, comp));
            let deliver = async || {
                let mut served = circuit.server.read("P").await;
                let get = served.read("P", get);
                let before = served.event("P", before);
                let behind = behind.map(|value| served.event("P", value));
                served.segment([before, get].into_iter().chain(behind));
            };
            circuit.hold.during(deliver).await;
            circuit.called().await;
            assert_eq!(asked.join().unwrap(), PvStat::Ok);
            assert!(ss(&circuit.prog, 0).pv_get_complete(W));
            assert_eq!(circuit.w(), last);
        }
    });
}

#[test]
fn a_sync_gets_value_keeps_its_place_among_the_events() {
    a_gets_value_keeps_its_place(CompType::Sync);
}

#[test]
fn an_async_gets_value_keeps_its_place_among_the_events() {
    a_gets_value_keeps_its_place(CompType::Async);
}

#[test]
fn a_plain_gets_value_keeps_its_place_among_the_events() {
    a_gets_value_keeps_its_place(CompType::Default);
}

/// A put is complete behind the values its processing posted.
#[test]
fn a_put_completes_behind_the_events_before_it() {
    with_circuit(async |circuit| {
        for (event, status) in [(2.0, ECA_NORMAL), (3.0, ECA_PUTFAIL)] {
            let prog = circuit.prog.clone();
            let done = spawn(move || {
                let s = ss(&prog, 0);
                let done = s.pv_put(W, CompType::Sync);
                (done, s.var().w.get()[0])
            });
            let deliver = async || {
                let mut served = circuit.server.written("P").await;
                let put = served.written("P", status);
                served.segment([served.event("P", event), put]);
            };
            circuit.hold.during(deliver).await;
            assert_eq!(done.join().unwrap(), (PvStat::Ok, event));
        }
    });
}

/// A get given up, by its timeout or by `pvGetCancel`, stores nothing when
/// its answer comes, and the next get has its own.
#[test]
fn a_given_up_gets_late_answer_is_not_stored() {
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        for (give_up, last) in [("timeout", 2.0), ("cancel", 4.0)] {
            if give_up == "timeout" {
                assert_eq!(s.pv_get_tmo(W, CompType::Sync, 0.01), PvStat::Timeout);
            } else {
                assert_eq!(s.pv_get(W, CompType::Async), PvStat::Ok);
                s.pv_get_cancel(W);
            }
            {
                let mut served = circuit.server.read("P").await;
                let late = served.read("P", 9.0);
                served.segment([served.event("P", last), late]);
            }
            circuit.called().await;
            assert_eq!(circuit.w(), last, "after a {give_up}");

            assert_eq!(s.pv_get(W, CompType::Async), PvStat::Ok);
            {
                let mut served = circuit.server.read("P").await;
                let get = served.read("P", last + 1.0);
                served.segment([get]);
            }
            circuit.called().await;
            assert!(s.pv_get_complete(W));
            assert_eq!(circuit.w(), last + 1.0);
        }
    });
}

/// A disconnect ends a get and a put it left unanswered; an answer delivered
/// ahead of it still counts.
#[test]
fn a_disconnect_ends_the_gets_and_puts_behind_what_was_delivered() {
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        assert_eq!(s.pv_get(W, CompType::Async), PvStat::Ok);
        assert_eq!(s.pv_put(W, CompType::Async), PvStat::Ok);
        let deliver = async || {
            let mut served = circuit.server.read("P").await;
            let get = served.read("P", 3.0);
            served.segment([served.event("P", 2.0), get, served.disconnect("P")]);
        };
        circuit.hold.during(deliver).await;
        circuit.called().await;
        assert_eq!(circuit.w(), 3.0);
        assert!(s.pv_get_complete(W));
        assert!(s.pv_put_complete(W, 1, false, None));
    });
}
