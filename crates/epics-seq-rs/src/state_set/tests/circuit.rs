//! A variable's gets and puts beside its monitor, each answered where its
//! circuit delivered the answer (`pvCaGetHandler`, `pvCaMonitorHandler`: both
//! on the circuit's thread as it reads).

use std::ops::Range;
use std::sync::atomic::AtomicUsize;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::thread::spawn;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::log::ErrlogCapture;
use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder};
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::protocol::{ECA_NORDACCESS, ECA_NORMAL, ECA_PUTFAIL};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::{self, Hold, Server};

use super::*;
use crate::pv::PvEvent;
use crate::pvt::ProgInstance;
use crate::types::{PvSevr, PvType};

/// A program whose `w` is assigned to `P` and monitored, on a server the test
/// writes the segments of.
pub(super) struct Circuit {
    pub(super) server: Arc<Server>,
    hold: Hold,
    pub(super) prog: Arc<Program<Vars>>,
}

impl Circuit {
    async fn new(server: Arc<Server>) -> Self {
        let db = PvDatabase::new();
        install_calink_resolver(&db, Reactor::current().expect("test runtime")).await;
        db.scan_control().run();
        let prog = program_on(table(VarModel::Reentrant, 0, 2), &db);
        let hold = Hold::new(server.clone(), prog.pv_sys.context(), "H").await;
        monitored_on(&prog, W, "P");
        Self { server, hold, prog }
    }

    fn w(&self) -> f64 {
        ss(&self.prog, 0).var().w.get()[0]
    }

    /// Waits until the program was called with all its circuit was sent.
    pub(super) async fn called(&self) {
        self.hold.during(async || ()).await;
    }
}

/// Runs `body` with the program, in a process of its own: `None` in the
/// parent.
pub(super) fn with_circuit<R>(body: impl AsyncFnOnce(&Circuit) -> R) -> Option<R> {
    with_circuit_env(&[], body)
}

fn with_circuit_env<R>(
    env: &[(&'static str, &str)],
    body: impl AsyncFnOnce(&Circuit) -> R,
) -> Option<R> {
    let server = Server::start_with(env, None)?;
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    Some(runtime.block_on(async { body(&Circuit::new(server).await).await }))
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
        for (event, status, ended) in [
            (2.0, ECA_NORMAL, PvStat::Ok),
            (3.0, ECA_PUTFAIL, PvStat::Error),
        ] {
            let prog = circuit.prog.clone();
            let done = spawn(move || {
                let s = ss(&prog, 0);
                s.pv_put(W, CompType::Sync);
                (s.pv_status(W), s.var().w.get()[0])
            });
            let deliver = async || {
                let mut served = circuit.server.written("P").await;
                let put = served.written("P", status);
                served.segment([served.event("P", event), put]);
            };
            circuit.hold.during(deliver).await;
            assert_eq!(done.join().unwrap(), (ended, event));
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
        assert_eq!(meta_of(&s, W), OK);
        assert!(s.pv_put_complete(W, 1, false, None));
        assert_eq!(meta_of(&s, W), err(PvStat::Disconn, Some("disconnected")));
    });
}

/// Puts made one after another, until one fails or `ends`.
#[derive(Default)]
struct Puts {
    made: AtomicUsize,
    ends: AtomicBool,
}

impl Puts {
    /// More than any circuit takes: some 100 MB.
    const MOST: usize = 4_000_000;

    /// Fewer than follow one whose circuit drained: some 4096 of 24 bytes,
    /// from C's 16 buffers of 16 KiB queued to its 22. All 22, some 15,000
    /// puts, are free where what was queued is thrown away.
    const DRAINED: Range<usize> = 4000..15_000;

    fn make(&self, put: impl Fn() -> PvStat) -> PvStat {
        fix_socket_buffers();
        loop {
            let status = put();
            let made = 1 + self.made.fetch_add(1, Ordering::SeqCst);
            if status != PvStat::Ok || self.ends.load(Ordering::SeqCst) {
                return status;
            }
            assert!(made < Self::MOST, "no put waited for its circuit");
        }
    }

    fn start(put: impl Fn() -> PvStat + Send + 'static) -> (Arc<Self>, Receiver<PvStat>) {
        let puts = Arc::new(Self::default());
        let (tx, rx) = channel();
        let making = puts.clone();
        spawn(move || tx.send(making.make(put)));
        (puts, rx)
    }

    /// Until one waits for its circuit: how many were made before it.
    fn waiting(&self) -> usize {
        let deadline = deadline_from_now(FACT_BUDGET);
        let (mut before, mut steady) = (0, 0);
        while steady < 10 {
            assert!(Instant::now() < deadline, "no put waits for its circuit");
            // absence-window: a caller that waits gives no sign.
            std::thread::sleep(Duration::from_millis(50));
            let made = self.made.load(Ordering::SeqCst);
            steady = if made > 0 && made == before && !another_thread_can_run() {
                steady + 1
            } else {
                0
            };
            before = made;
        }
        before
    }

    /// The one that waited with `before` made ahead of it does still, or went
    /// on with the room its circuit made and another waits: a kernel that
    /// [`fix_socket_buffers`] leaves alone may enlarge its buffers at any
    /// time, for a peer that reads nothing too. A wait that anything else ends
    /// lets one put go.
    fn still_waiting(&self, before: usize, done: &Receiver<PvStat>) {
        let more = self.waiting() - before;
        let drained = more == 0 || Self::DRAINED.contains(&more);
        assert!(drained, "{more} waited no longer");
        assert_eq!(done.try_recv(), Err(TryRecvError::Empty), "it ended before");
    }

    /// Has the puts wait from `before` on to this `end`, and no longer: how
    /// the last one ended.
    fn last(&self, before: usize, done: &Receiver<PvStat>, end: impl FnOnce()) -> PvStat {
        self.still_waiting(before, done);
        end();
        self.ends.store(true, Ordering::SeqCst);
        done.recv_timeout(FACT_BUDGET).expect("the put still waits")
    }
}

/// Gives this process's sockets buffers of a fixed size, which Linux doubles:
/// too small for the 6 times 16 KiB that let a waiting put go. The ones it
/// sizes itself it may enlarge as it probes a peer that reads nothing: 1 MB
/// more went out after a second's standstill.
fn fix_socket_buffers() {
    #[cfg(target_os = "linux")]
    for entry in std::fs::read_dir("/proc/self/fd").expect("list our descriptors") {
        let name = entry.expect("a descriptor").file_name();
        let fd = name.to_str().unwrap().parse().unwrap();
        let fixed: libc::c_int = 32 * 1024;
        let len = size_of_val(&fixed) as libc::socklen_t;
        for buffer in [libc::SO_RCVBUF, libc::SO_SNDBUF] {
            let value = (&raw const fixed).cast();
            // SAFETY: it reads `fixed` alone; a descriptor that is no socket,
            // or closed by now, refuses it.
            unsafe { libc::setsockopt(fd, libc::SOL_SOCKET, buffer, value, len) };
        }
    }
}

/// Whether a thread of this process, beside the one that asks, is to run: on a
/// loaded machine it may wait long for a CPU. Known on Linux alone.
fn another_thread_can_run() -> bool {
    let Ok(threads) = std::fs::read_dir("/proc/self/task") else {
        return false;
    };
    let can_run = |task: std::fs::DirEntry| {
        std::fs::read_to_string(task.path().join("stat"))
            .is_ok_and(|stat| stat.rsplit(") ").next().unwrap().starts_with('R'))
    };
    threads.flatten().map(can_run).filter(|&r| r).count() > 1
}

/// The var of `name`, connected, of program `pv_sys`; its later connections
/// come on the receiver.
fn connected(pv_sys: &PvSystem, name: &str) -> (Arc<PvVar>, Receiver<bool>) {
    let (tx, rx) = channel();
    let told = move |connect: Option<u32>| tx.send(connect.is_some()).unwrap();
    let var = PvVar::create(pv_sys, name, told).expect("a channel");
    assert_eq!(rx.recv_timeout(FACT_BUDGET), Ok(true));
    (Arc::new(var), rx)
}

fn put_to(var: &PvVar) -> PvStat {
    var.put_no_block(PvType::Double, 1, EpicsValue::Double(1.0))
}

/// A server that takes nothing holds up the callers of its own circuit, each
/// at libca's bound, and nobody else's get.
#[test]
fn a_full_circuit_holds_up_its_own_callers_only() {
    with_circuit(async |circuit| {
        let (p, _p) = connected(&circuit.prog.pv_sys, "P");
        let (q, _q) = connected(&circuit.prog.pv_sys, "q");
        let stall = circuit.server.stall('P');
        let (puts, done) = Puts::start(move || put_to(&p));
        let before = puts.waiting();
        let (tx, got) = channel();
        let get = q.get_callback(PvType::TimeDouble, 1, move |_| tx.send(()).unwrap());
        assert_eq!(get, PvStat::Ok);
        {
            let mut other = circuit.server.read("q").await;
            let answer = other.read("q", 5.0);
            other.segment([answer]);
        }
        assert_eq!(got.recv_timeout(FACT_BUDGET), Ok(()));
        assert_eq!(puts.last(before, &done, || drop(stall)), PvStat::Ok);
    });
}

/// While an action's put waits, its state set alone does: the program's other
/// one, the circuit's own callbacks and iocsh go on. `seqStop` returns and
/// ends no wait, so the action's puts still go out.
#[test]
fn a_waiting_put_holds_up_its_state_set_only() {
    with_circuit(async |circuit| {
        let prog = &circuit.prog;
        assert_eq!(ss(prog, 0).pv_assign(M, "q"), PvStat::Ok);
        until("connect", || ss(prog, 0).pv_connected(M));
        let stall = circuit.server.stall('P');
        let waits = prog.clone();
        let (puts, done) = Puts::start(move || ss(&waits, 0).pv_put(W, CompType::Default));
        let before = puts.waiting();

        let meanwhile = prog.clone();
        let (tx, returned) = channel();
        spawn(move || {
            let shown = crate::qry::capture(b"", || {
                meanwhile.clone().show();
                meanwhile.chan_show(0, None);
            });
            let put = ss(&meanwhile, 1).pv_put(M, CompType::Async);
            ss(&meanwhile, 1).ef_set(EfId(1));
            meanwhile.stop();
            tx.send((shown.contains("Variable name"), put)).unwrap();
        });
        let returned = returned.recv_timeout(FACT_BUDGET);
        assert_eq!(returned, Ok((true, PvStat::Ok)));
        {
            let mut other = circuit.server.written("q").await;
            let answer = other.written("q", ECA_NORMAL);
            other.segment([answer]);
        }
        until("the other put", || {
            ss(prog, 1).pv_put_complete(M, 1, false, None)
        });
        {
            let served = circuit.server.monitored("P").await;
            served.segment([served.event("P", 7.0)]);
        }
        until("the event", || circuit.w() == 7.0);

        assert_eq!(puts.last(before, &done, || drop(stall)), PvStat::Ok);
        assert_eq!(ss(prog, 0).pv_put(W, CompType::Async), PvStat::Ok);
        drop(circuit.server.written("P").await);
    });
}

/// A server that takes nothing costs an action one `EPICS_CA_CONN_TMO`, not
/// one for each of its puts, and those to another circuit go out. The put
/// that was given up is reported.
#[test]
fn a_given_up_circuit_refuses_the_puts_after_it_at_once() {
    const CONN_TMO: Duration = Duration::from_secs(1);
    const PUTS: u32 = 20;
    const WIDE: u16 = 2000;
    with_circuit_env(&[("EPICS_CA_CONN_TMO", "1")], async |circuit| {
        let s = ss(&circuit.prog, 0);
        assert_eq!(s.pv_assign(M, "q"), PvStat::Ok);
        until("connect", || s.pv_connected(M));
        circuit.server.array("A", WIDE);
        let (filler, _connections) = connected(&circuit.prog.pv_sys, "A");
        let _stall = circuit.server.stall('P');
        // A few hundred of these fill the circuit. Of the program's own it
        // takes thousands, and one given up between two of them leaves no put
        // to report: the next finds its channel gone.
        let (full, filled) = channel();
        let fill = move || {
            let wide = EpicsValue::DoubleArray(vec![1.0; WIDE.into()].into());
            let put = || filler.put_no_block(PvType::Double, WIDE.into(), wide.clone());
            while put() == PvStat::Ok {}
            full.send(()).unwrap();
        };
        let action = circuit.prog.clone();
        let (tx, done) = channel();
        spawn(move || {
            let s = ss(&action, 0);
            let errlog = ErrlogCapture::start();
            spawn(fill);
            let given_up = Puts::default().make(|| s.pv_put(W, CompType::Default));
            let lines = errlog.finish();
            let refused = Instant::now();
            let after: Vec<_> = (0..PUTS).map(|_| s.pv_put(W, CompType::Default)).collect();
            let refused = refused.elapsed();
            let other = s.pv_put(M, CompType::Async);
            tx.send((given_up, lines, after, refused, other)).unwrap();
        });
        let (given_up, lines, after, refused, other) = done.recv_timeout(FACT_BUDGET).unwrap();
        filled.recv_timeout(FACT_BUDGET).unwrap();
        assert_eq!(given_up, PvStat::Disconn);
        let line = "pvPut(var w, pv P): pvVarPutNoBlock() failure: Virtual circuit disconnect";
        let told = lines.iter().filter(|l| l.contains(line)).count();
        assert_eq!(told, 1, "{lines:?}");
        assert_eq!(after, [PvStat::Disconn; PUTS as usize]);
        assert!(refused < CONN_TMO * PUTS / 2, "{refused:?}");
        assert_eq!(other, PvStat::Ok);
        drop(circuit.server.written("q").await);
    });
}

/// The server's own denial, on a circuit that lives, is refused as in C: a put
/// with a warning, a request with a callback with an error.
#[test]
fn a_request_without_the_right_is_refused_as_denied() {
    with_circuit(async |circuit| {
        let (p, _connections) = connected(&circuit.prog.pv_sys, "P");
        {
            let served = circuit.server.monitored("P").await;
            served.segment([served.rights("P", 0)]);
        }
        circuit.called().await;
        assert_eq!(put_to(&p), PvStat::Ok);
        assert_eq!(p.message().as_deref(), Some("Write access denied"));
        assert_eq!(p.get_callback(PvType::Double, 1, |_| {}), PvStat::Error);
        assert_eq!(p.message().as_deref(), Some("Read access denied"));
        // More elements than the channel has: the right is refused first.
        let two = EpicsValue::DoubleArray(vec![1.0, 2.0].into());
        assert_eq!(p.put_no_block(PvType::Double, 2, two), PvStat::Ok);
        assert_eq!(p.message().as_deref(), Some("Write access denied"));
    });
}

/// A server that denies READ answers each monitor with the denial alone: the
/// program starts on it, the value comes with the right, and a right lost
/// again leaves the value. Each time the right is missing one errlog line says
/// so; a disconnect is no such event.
#[test]
fn a_monitor_denied_read_starts_the_program_and_gets_the_value_with_the_right() {
    with_circuit(async |circuit| {
        circuit.server.leave("D", 2);
        let table = table(VarModel::Reentrant, 0, 1);
        let prog = program_over(table, circuit.prog.pv_sys.clone(), &circuit.prog.db);
        let s = ss(&prog, 0);
        s.pv_sync(W, EfId(1));
        prog.chans[W.index()]
            .monitored
            .store(true, Ordering::Relaxed);
        prog.dynamic.lock().init_dbch(W, "D".into(), true);
        // The value and its status, and the denials logged, after `sent`.
        let after = async |sent: &dyn Fn(&scripted::Circuit) -> Vec<Vec<u8>>| {
            let errlog = ErrlogCapture::start();
            {
                let served = circuit.server.monitored("D").await;
                served.segment(sent(&served));
            }
            circuit.called().await;
            let mut lines = errlog.finish();
            lines.retain(|line| line.contains("(pv 'D'): Read access denied\n"));
            let flagged = s.ef_test_and_clear(EfId(1));
            (s.var().w.get()[0], meta_of(&s, W), flagged, lines.len())
        };

        let errlog = ErrlogCapture::start();
        assert_eq!(failed_event::started(&prog), PvStat::Ok);
        let denial = "monitor event for variable 'w' (pv 'D'): Read access denied\n";
        let lines = errlog.finish();
        let told = lines.iter().filter(|line| line.ends_with(denial)).count();
        assert_eq!(told, 1, "{lines:?}");
        assert!(s.ef_test_and_clear(EfId(1)), "the first event's flag");
        assert_eq!((s.var().w.get()[0], meta_of(&s, W)), (0.0, OK));

        let denied = |served: &scripted::Circuit| {
            vec![
                served.rights("D", 2),
                served.refused_event("D", ECA_NORDACCESS),
            ]
        };
        let granted =
            |served: &scripted::Circuit| vec![served.rights("D", 3), served.event("D", 5.0)];
        assert_eq!(after(&denied).await, (0.0, OK, true, 0), "still denied");
        assert_eq!(after(&granted).await, (5.0, OK, true, 0));
        assert_eq!(after(&denied).await, (5.0, OK, true, 1), "denied again");
        assert_eq!(after(&denied).await, (5.0, OK, true, 0), "and still");
        assert_eq!(after(&granted).await, (5.0, OK, true, 0));
        let errlog = ErrlogCapture::start();
        let lines = {
            // Held until the end: the channel does not come back meanwhile.
            let served = circuit.server.monitored("D").await;
            served.segment([served.disconnect("D")]);
            until("the loss", || !s.pv_connected(W));
            errlog.finish()
        };
        assert!(
            !lines.iter().any(|line| line.contains("(pv 'D')")),
            "{lines:?}"
        );
        assert_eq!(s.var().w.get()[0], 5.0);
    });
}

/// IOC exit waits for no program: its hooks run and its runtime ends while a
/// put waits, and the wait with the runtime's circuits.
#[test]
fn an_ioc_exit_waits_for_no_put() {
    let Some(done) = with_circuit(async |circuit| {
        std::mem::forget(circuit.server.clone());
        std::mem::forget(circuit.server.stall('P'));
        let waits = circuit.prog.clone();
        let (puts, done) = Puts::start(move || ss(&waits, 0).pv_put(W, CompType::Default));
        let before = puts.waiting();
        let (tx, hooks) = channel();
        spawn(move || {
            epics_libcom_rs::runtime::exit::call_at_exits();
            tx.send(()).unwrap();
        });
        assert_eq!(hooks.recv_timeout(FACT_BUDGET), Ok(()));
        puts.still_waiting(before, &done);
        done
    }) else {
        return;
    };
    // The exec backend's client is on no runtime: it ends with the process.
    if cfg!(tokio_backend) {
        assert_eq!(done.recv_timeout(FACT_BUDGET), Ok(PvStat::Disconn));
    }
}

/// A put's wait ends with its circuit, and the put after the reconnect goes
/// to the new one.
#[test]
fn a_wait_ends_with_its_circuit_and_the_next_put_goes_to_the_new_one() {
    with_circuit(async |circuit| {
        let (p, connections) = connected(&circuit.prog.pv_sys, "P");
        let stall = circuit.server.stall('P');
        let putting = p.clone();
        let (puts, done) = Puts::start(move || put_to(&putting));
        let before = puts.waiting();
        {
            let mut served = circuit.server.monitored("P").await;
            puts.still_waiting(before, &done);
            // The stalled server reads nothing behind its `close`. Puts may go
            // on all the same before the loss is told: see `still_waiting`.
            served.close();
            assert_eq!(done.recv_timeout(FACT_BUDGET), Ok(PvStat::Disconn));
        }
        drop(stall);
        for connect in [false, true] {
            assert_eq!(connections.recv_timeout(FACT_BUDGET), Ok(connect));
        }
        let (tx, answered) = channel();
        let put = p.put_callback(PvType::Double, 1, EpicsValue::Double(1.0), move |event| {
            tx.send(event.status).unwrap()
        });
        assert_eq!(put, PvStat::Ok);
        {
            let mut served = circuit.server.written("P").await;
            let answer = served.written("P", ECA_NORMAL);
            served.segment([answer]);
        }
        assert_eq!(answered.recv_timeout(FACT_BUDGET), Ok(PvStat::Ok));
    });
}

/// A request made in a callback waits for no circuit, as on libca's callback
/// thread: every other circuit's callbacks are behind it.
#[test]
fn a_callbacks_put_waits_for_no_circuit() {
    with_circuit(async |circuit| {
        let (p, _p) = connected(&circuit.prog.pv_sys, "P");
        let (q, _q) = connected(&circuit.prog.pv_sys, "q");
        let (tx, put) = channel();
        let to = p.clone();
        let on = q.monitor_on(PvType::TimeDouble, 1, move |_| {
            tx.send(put_to(&to)).unwrap()
        });
        assert_eq!(on, PvStat::Ok);
        assert_eq!(put.recv_timeout(FACT_BUDGET), Ok(PvStat::Ok), "with room");
        let stall = circuit.server.stall('P');
        let (puts, done) = Puts::start(move || put_to(&p));
        let before = puts.waiting();
        for value in [1.0, 2.0] {
            let other = circuit.server.monitored("q").await;
            other.segment([other.event("q", value)]);
        }
        for _ in 0..2 {
            assert_eq!(put.recv_timeout(FACT_BUDGET), Ok(PvStat::Ok));
        }
        assert_eq!(puts.last(before, &done, || drop(stall)), PvStat::Ok);
    });
}

/// The exit block runs after a stop, and its puts wait for their circuit as
/// C's do.
#[test]
fn an_exit_blocks_put_waits_for_its_circuit() {
    static PUTS: Puts = Puts {
        made: AtomicUsize::new(0),
        ends: AtomicBool::new(false),
    };
    static P: OnceLock<Arc<PvVar>> = OnceLock::new();
    fn entry(ss: &StateSet<Vars>) {
        ss.prog.exit()
    }
    fn exit(_: &StateSet<Vars>) {
        PUTS.make(|| put_to(P.get().unwrap()));
    }
    let leaving = Box::leak(Box::new(SeqProgram {
        entry_func: Some(entry),
        exit_func: Some(exit),
        vars: VarModel::Reentrant,
        ..*table(VarModel::Reentrant, 0, 1)
    }));
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        s.database().mark_pini_done();
        let prog = program_on(leaving, s.database());
        let (p, _p) = connected(&prog.pv_sys, "P");
        P.set(p).ok().unwrap();
        let stall = circuit.server.stall('P');
        let (tx, done) = channel();
        spawn(move || {
            prog.sequencer("t");
            tx.send(PvStat::Ok)
        });
        let before = PUTS.waiting();
        assert_eq!(PUTS.last(before, &done, || drop(stall)), PvStat::Ok);
    });
}

/// A put on the circuit made after a loss is answered by that one, the loss
/// told only after it was made.
#[test]
fn a_put_on_the_next_circuit_is_not_lost_with_the_one_before() {
    with_circuit(async |circuit| {
        let (q, connections) = connected(&circuit.prog.pv_sys, "q");
        assert_eq!(q.monitor_on(PvType::TimeDouble, 1, |_| {}), PvStat::Ok);
        let (tx, answered) = channel();
        let put = async || {
            circuit.server.monitored("q").await.close();
            drop(circuit.server.reconnected("q").await);
            let one = EpicsValue::Double(1.0);
            let answer = move |event: PvEvent<'_>| tx.send(event.severity).unwrap();
            q.put_callback(PvType::Double, 1, one, answer)
        };
        assert_eq!(circuit.hold.during(put).await, PvStat::Ok);
        for connect in [false, true] {
            assert_eq!(connections.recv_timeout(FACT_BUDGET), Ok(connect));
        }
        {
            let mut served = circuit.server.written("q").await;
            let answer = served.written("q", ECA_NORMAL);
            served.segment([answer]);
        }
        assert_eq!(answered.recv_timeout(FACT_BUDGET), Ok(PvSevr::None));
    });
}

/// A state set's get and put on the next circuit outlast the loss of the one
/// before, as `seq_conn_handler` tells of it late.
#[test]
fn a_loss_ends_no_request_of_the_next_circuit() {
    with_circuit(async |circuit| {
        let s = ss(&circuit.prog, 0);
        assert_eq!(s.pv_assign(W, "q"), PvStat::Ok);
        drop(circuit.server.monitored("q").await);
        let ask = async || {
            circuit.server.monitored("q").await.close();
            drop(circuit.server.reconnected("q").await);
            let [get, put] = [s.pv_get(W, CompType::Async), s.pv_put(W, CompType::Async)];
            assert_eq!([get, put], [PvStat::Ok; 2]);
        };
        circuit.hold.during(ask).await;
        circuit.called().await;
        assert!(s.pv_connected(W), "back, as the loss before it was told");
        assert!(!s.pv_get_complete(W));
        assert!(!s.pv_put_complete(W, 1, false, None));
        {
            let mut served = circuit.server.written("q").await;
            let answers = [served.read("q", 3.0), served.written("q", ECA_NORMAL)];
            served.segment(answers);
        }
        until("the answers", || s.pv_put_complete(W, 1, false, None));
        assert_eq!(meta_of(&s, W), OK);
        assert!(s.pv_get_complete(W));
        assert_eq!((meta_of(&s, W), circuit.w()), (OK, 3.0));
    });
}
