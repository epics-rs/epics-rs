//! A record callback that holds the IOC's Medium band leaves a CA client's
//! gets answered.
//!
//! libca runs a context on its own threads (`cac.cpp:140-141`,
//! `udpiiu.cpp:128-132`, `tcpiiu.cpp:676-682`), so a callback stuck in
//! `callbackRequest`'s Medium queue holds no CA client. On the exec backend a
//! client that runs its tasks on that band instead has none of them polled
//! until the callback returns.

#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(1): measured - it runs under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, where only the test body is on tokio.

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use epics_base_rs::runtime::task::{CallbackPriority, spawn_background};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::server::blocking::BlockingCaServer;

const T: Duration = Duration::from_secs(5);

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

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_held_medium_callback_leaves_a_ca_client_answering() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let (db, _autosave) = IocBuilder::new()
        .db_string("record(ao, \"MEDHOLD:A\") {}\n", &HashMap::new())
        .expect("load db string")
        .build()
        .await
        .expect("iocInit");
    let server = Arc::new(BlockingCaServer::bind("127.0.0.1:0", db).expect("bind server"));
    let port = server.tcp_port();
    let srv = server.clone();
    let accept = std::thread::spawn(move || srv.serve());
    // SAFETY: the process reads its environment only through `std::env`.
    unsafe {
        own_process::set_in_own_process("EPICS_CA_NAME_SERVERS", format!("127.0.0.1:{port}"));
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", "");
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
    }

    let client = CaClient::new().await.expect("client");
    let ch = client.create_channel("MEDHOLD:A");
    ch.wait_connected(T).await.expect("connect");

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

    // The bound is a thread of its own, so it holds whatever the client's
    // tasks run on: past it the callback is let go, and the get is late.
    let (answered, done) = std::sync::mpsc::channel::<()>();
    let bound = std::thread::spawn(move || {
        let late = done.recv_timeout(T).is_err();
        gate.open();
        late
    });
    let got = ch.get_with_timeout(T).await;
    let _ = answered.send(());
    let late = bound.join().expect("the bound thread");

    drop(ch);
    client.shutdown().await;
    server.shutdown();
    let _ = accept.join();

    assert!(
        !late,
        "a CA client's get stalled while a Medium-band callback was held: \
         the client's tasks share that band"
    );
    got.expect("the get failed");
}
