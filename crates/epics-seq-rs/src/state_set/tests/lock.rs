//! A program's lock against the threads its pvs' requests wait for: a task of
//! the CA client's reactor may want the lock. C has no such task, and its
//! `seq_connect` holds no lock (`seq_ca.c:34`).

use std::mem::ManuallyDrop;
use std::sync::mpsc::channel;

use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder, yield_now};
use epics_ca_rs::calink::install_calink_resolver;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::Server;

use super::failed_event::started;
use super::*;

/// A program of one state set beside a task that takes its lock on the only
/// worker of the reactor the CA client runs on. `None` in the test's parent
/// process.
fn wanted_by_the_reactor() -> Option<Arc<Program<Vars>>> {
    Server::start(None)?;
    let runtime = ioc_runtime_builder().worker_threads(1).build();
    // A worker that waits for the lock for good would hold up its drop.
    let runtime = ManuallyDrop::new(runtime.expect("the IOC's runtime"));
    Some(runtime.block_on(async {
        let db = PvDatabase::new();
        let reactor = Reactor::current().expect("test runtime");
        install_calink_resolver(&db, reactor.clone()).await;
        db.scan_control().run();
        let p = program_on(table(VarModel::Reentrant, 0, 1), &db);
        let locks = p.clone();
        drop(reactor.spawn(async move {
            loop {
                drop(locks.dynamic.lock());
                yield_now().await;
            }
        }));
        p
    }))
}

/// `pvAssign` of `W` to each of `names`, connected in between.
fn assign(p: Arc<Program<Vars>>, names: [&'static str; 2]) {
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let s = ss(&p, 0);
        for name in names {
            let assigned = s.pv_assign(W, name);
            until(name, || s.pv_connected(W));
            tx.send(assigned).unwrap();
        }
    });
    for name in names {
        assert_eq!(rx.recv_timeout(FACT_BUDGET), Ok(PvStat::Ok), "{name}");
    }
}

/// The start with a monitored channel, which starts the client too.
#[test]
fn a_start_waits_for_the_reactor_with_no_lock_held() {
    let Some(p) = wanted_by_the_reactor() else {
        return;
    };
    p.chans[W.index()].monitored.store(true, Ordering::Relaxed);
    p.dynamic.lock().init_dbch(W, "P".into(), true);
    assert_eq!(started(&p), PvStat::Ok);
    assign(p, ["Q", "P"]);
}

/// The first `pvAssign` starts the client.
#[test]
fn an_assign_waits_for_the_reactor_with_no_lock_held() {
    let Some(p) = wanted_by_the_reactor() else {
        return;
    };
    assert_eq!(started(&p), PvStat::Ok);
    assign(p, ["P", "Q"]);
}
