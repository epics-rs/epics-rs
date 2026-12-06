//! A record callback that holds the IOC's Medium band leaves its CA links
//! running: a monitored input link takes the remote value, and an output
//! link's put reaches the remote record.
//!
//! C dbCa queues its link work to `dbCaLink` and waits for libca on the
//! context's own threads (`dbCa.c:327`, `cac.cpp:140-141`), so a callback stuck
//! in the Medium queue holds none of it. Exec backend only: on tokio nothing
//! of a link runs on the callback bands.

#![cfg(exec_backend)]
#![cfg(feature = "client-core")]

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{
    CallbackPriority, background_init, block_on_sync, spawn_background,
};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::install_calink_resolver;
use epics_ca_rs::server::blocking::BlockingCaServer;

const UPSTREAM_DB: &str = concat!(
    "record(ao, \"UP:IN\") { field(VAL, \"42.5\") }\n",
    "record(ao, \"UP:OUT\") { field(VAL, \"0\") }\n",
);

const DOWNSTREAM_DB: &str = concat!(
    "record(ai, \"DOWN:AI\") { field(INP, \"UP:IN CP\") }\n",
    "record(ao, \"DOWN:AO\") { field(OUT, \"UP:OUT CA\") }\n",
);

const T: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_millis(10);

#[derive(Default)]
struct Gate {
    open: Mutex<bool>,
    opened: Condvar,
}

impl Gate {
    fn wait(&self) {
        let mut open = self.open.lock().unwrap();
        while !*open {
            open = self.opened.wait(open).unwrap();
        }
    }

    fn open(&self) {
        *self.open.lock().unwrap() = true;
        self.opened.notify_all();
    }
}

fn build_db(db: &str) -> Arc<PvDatabase> {
    let (db, _autosave) = block_on_sync(
        IocBuilder::new()
            .db_string(db, &HashMap::new())
            .expect("load db string")
            .build(),
    )
    .expect("no async runtime entered on this test thread")
    .expect("iocInit");
    db
}

fn value(db: &PvDatabase, pv: &str) -> Option<f64> {
    db.get_pv(pv).ok().and_then(|v| v.to_f64())
}

fn put(db: &PvDatabase, record: &str, v: f64) {
    block_on_sync(db.put_record_field_from_ca(record, "VAL", EpicsValue::Double(v)))
        .expect("no async runtime entered on this test thread")
        .expect("put");
}

/// Poll until `pv` reads `want` or `deadline` passes.
fn reaches(db: &PvDatabase, pv: &str, want: f64, deadline: Instant) -> bool {
    while value(db, pv) != Some(want) {
        if Instant::now() >= deadline {
            return false;
        }
        thread::sleep(POLL);
    }
    true
}

#[test]
fn a_held_medium_callback_leaves_ca_links_running() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    background_init();
    let upstream = build_db(UPSTREAM_DB);
    let server = Arc::new(
        BlockingCaServer::bind("127.0.0.1:0", upstream.clone()).expect("bind the upstream server"),
    );
    let port = server.tcp_port();
    let srv = server.clone();
    let accept = thread::spawn(move || srv.serve());
    // SAFETY: the process reads its environment only through `std::env`.
    unsafe {
        own_process::set_in_own_process("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}"));
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", "");
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
    }

    let downstream = build_db(DOWNSTREAM_DB);
    let resolver = block_on_sync(install_calink_resolver(
        &downstream,
        epics_base_rs::runtime::task::Reactor::current().expect("test runtime"),
    ))
    .expect("no async runtime entered on this test thread");
    block_on_sync(async {
        downstream.initialize_link_locality().await;
        downstream.setup_cp_links().await;
        downstream.setup_external_link_opens().await;
        downstream.process_cp_links_on_connect().await;
    })
    .expect("no async runtime entered on this test thread");
    let ready = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    assert!(
        reaches(&downstream, "DOWN:AI", 42.5, ready),
        "the input link never resolved"
    );
    assert!(
        block_on_sync(resolver.wait_for_link_connected("UP:OUT", fact_budget::FACT_BUDGET))
            .expect("no async runtime entered on this test thread"),
        "the output link never connected"
    );

    let gate = Arc::new(Gate::default());
    let held = gate.clone();
    let (entered_tx, entered) = std::sync::mpsc::channel::<()>();
    let _callback = spawn_background(CallbackPriority::Medium, async move {
        let _ = entered_tx.send(());
        held.wait();
    });
    entered
        .recv_timeout(T)
        .expect("the Medium callback never ran");
    // Past the bound the callback is let go, and what then lands is late.
    let (answered, done) = std::sync::mpsc::channel::<()>();
    let bound = thread::spawn(move || {
        let late = done.recv_timeout(T).is_err();
        gate.open();
        late
    });

    put(&upstream, "UP:IN", 7.25);
    put(&downstream, "DOWN:AO", 3.5);
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(2 * T);
    let monitored = reaches(&downstream, "DOWN:AI", 7.25, deadline);
    let written = reaches(&upstream, "UP:OUT", 3.5, deadline);
    let _ = answered.send(());
    let late = bound.join().expect("the bound thread");

    server.shutdown();
    let _ = accept.join();

    assert!(
        !late,
        "a CA link stalled while a Medium-band callback was held: \
         its work shares that band"
    );
    assert!(monitored, "the input link never took the remote value");
    assert!(
        written,
        "the output link's put never reached the remote record"
    );
}
