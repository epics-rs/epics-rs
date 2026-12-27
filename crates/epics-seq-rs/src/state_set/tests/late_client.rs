//! A program on a database whose CA client is installed later: C has one at
//! every create, as `pvSystemCreate` makes it.

use std::sync::mpsc::channel;

use epics_base_rs::runtime::task::{Reactor, ioc_runtime_builder};
use epics_ca_rs::calink::install_calink_resolver;
use fact_budget::FACT_BUDGET;
use raw_ca::scripted::Server;

use super::*;
use crate::types::PvType;

/// Runs `body` with a database that has no CA client and what installs one,
/// in a process of its own.
fn without_client(body: impl AsyncFnOnce(&Server, &PvDatabase)) {
    let Some(server) = Server::start(None) else {
        return;
    };
    let runtime = ioc_runtime_builder().build().expect("the IOC's runtime");
    runtime.block_on(async {
        let db = PvDatabase::new();
        db.scan_control().run();
        body(&server, &db).await;
    });
}

async fn install_client(db: &PvDatabase) {
    install_calink_resolver(db, Reactor::current().expect("test runtime")).await;
}

/// Its pvs connect with the client, one's monitor from before it included.
#[test]
fn a_program_started_before_the_client_connects_with_it() {
    without_client(async |server, db| {
        let prog = program_on(table(VarModel::Reentrant, 0, 1), db);
        let s = ss(&prog, 0);
        assert_eq!(s.pv_assign(W, "P"), PvStat::Ok);
        assert_eq!(s.pv_monitor(W), PvStat::Ok);
        assert_eq!(s.pv_assign(M, "q"), PvStat::Ok);
        assert_eq!((s.pv_assign_count(), s.pv_connect_count()), (2, 0));
        install_client(db).await;
        until("connect", || s.pv_connect_count() == 2);
        {
            let circuit = server.monitored("P").await;
            circuit.segment([circuit.event("P", 7.0)]);
        }
        until("the event", || s.var().w.get()[0] == 7.0);
        assert_eq!(prog.dynamic.lock().got_monitor_count(), 1);
    });
}

/// Of the monitors turned on before the client only the last one left on
/// starts, and a pv destroyed before it hears of no connection.
#[test]
fn what_ended_before_the_client_does_not_start_with_it() {
    without_client(async |server, db| {
        let sys = PvSystem::create(db);
        let (tx, told) = channel();
        let create = |name: &'static str| {
            let tx = tx.clone();
            PvVar::create(&sys, name, move |_| tx.send(name).unwrap()).expect("a channel")
        };
        let gone = create("Q");
        let var = create("P");
        for (tag, off) in [("first", true), ("second", false)] {
            let tx = tx.clone();
            let on = var.monitor_on(PvType::TimeDouble, 1, move |_| tx.send(tag).unwrap());
            assert_eq!(on, PvStat::Ok);
            if off {
                assert_eq!(var.monitor_off(), PvStat::Ok);
            }
        }
        assert_eq!(gone.destroy(), PvStat::Ok);
        install_client(db).await;
        let circuit = server.monitored("P").await;
        circuit.segment([circuit.event("P", 7.0)]);
        assert_eq!(told.recv_timeout(FACT_BUDGET), Ok("P"));
        assert_eq!(told.recv_timeout(FACT_BUDGET), Ok("second"));
    });
}
