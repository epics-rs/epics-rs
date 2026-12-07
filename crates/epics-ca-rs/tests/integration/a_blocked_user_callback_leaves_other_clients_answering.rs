//! A client's subscription callback, exception handler or ordered-get
//! callback that does not return leaves another client's gets answered and
//! its callbacks running.
//!
//! libca calls all three on the context's own threads under its callback
//! lock (`tcpiiu.cpp:502`, `cac.cpp:867`, `cac.cpp:1082-1119`), so one that
//! blocks holds only its own context. Run where the client's I/O runs
//! instead, a tokio worker or the exec backend's shared callback band, it
//! holds every client's I/O there; on tokio it also leaves the runtime's I/O
//! and time drivers unturned unless another worker happens to be parked on
//! them, and with one worker none is.

#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(3): measured - they run under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread`, where only the test body is on tokio.

use std::collections::HashMap;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::server::blocking::BlockingCaServer;

const DB: &str = "record(ao, \"CBHOLD:A\") {}\nrecord(ao, \"CBHOLD:B\") {}\n";
const DBE_VALUE: u16 = 1;
const DBR_DOUBLE: u16 = 6;
const T: Duration = Duration::from_secs(5);

/// A wait the user code enters and the bound opens.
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

enum Hold {
    Subscription,
    ExceptionHandler,
    OrderedGet,
}

async fn another_client_answers_while(hold: Hold) {
    let (db, _autosave) = IocBuilder::new()
        .db_string(DB, &HashMap::new())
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

    let held_client = CaClient::new().await.expect("client");
    let other = CaClient::new().await.expect("client");
    let held_ch = held_client.create_channel("CBHOLD:A");
    let other_ch = other.create_channel("CBHOLD:B");
    for ch in [&held_ch, &other_ch] {
        ch.wait_connected(T).await.expect("connect");
    }

    let (entered_tx, mut entered) = tokio::sync::mpsc::unbounded_channel();
    let gate = Arc::new(Gate::default());
    let held = gate.clone();
    let block = move || {
        let _ = entered_tx.send(());
        held.wait();
    };
    let held_monitor = match hold {
        Hold::Subscription => Some(
            held_ch
                .subscribe_callback(DBE_VALUE, move |_| block())
                .await
                .expect("subscribe"),
        ),
        Hold::ExceptionHandler => {
            held_client.set_exception_handler(move |_| block());
            // A string the server cannot convert: its ERROR is the exception.
            held_ch
                .put_string_nowait("not a number")
                .await
                .expect("put");
            None
        }
        Hold::OrderedGet => {
            held_ch
                .get_ordered(DBR_DOUBLE, 1u32, move |_| block())
                .await;
            None
        }
    };
    tokio::time::timeout(T, entered.recv())
        .await
        .expect("the user code was never called")
        .expect("the user code was dropped before it was called");

    // A blocked worker stops the runtime's timers too, so the bound is a
    // thread of its own: past it the user code is let go, and what then
    // finishes is late.
    let (answered, done) = std::sync::mpsc::channel::<()>();
    let bound = std::thread::spawn(move || {
        let late = done.recv_timeout(T).is_err();
        gate.open();
        late
    });
    let got = other_ch.get_with_timeout(T).await;
    let (update_tx, mut update) = tokio::sync::mpsc::unbounded_channel();
    let other_monitor = other_ch
        .subscribe_callback(DBE_VALUE, move |_| {
            let _ = update_tx.send(());
        })
        .await;
    let updated = update.recv().await;
    let _ = answered.send(());
    let late = bound.join().expect("the bound thread");

    drop(other_monitor);
    drop(held_monitor);
    drop((held_ch, other_ch));
    held_client.shutdown().await;
    other.shutdown().await;
    server.shutdown();
    let _ = accept.join();

    assert!(
        !late,
        "another client's get or callback stalled while one client's user code \
         was blocked: that code shares a thread with the other client's I/O or callbacks"
    );
    got.expect("the other client's get failed");
    updated.expect("the other client's callback was dropped before its first update");
}

/// One worker, so user code run on it would leave none to drive the other
/// client's sockets and timers.
#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_blocked_subscription_callback_leaves_another_client_answering() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    another_client_answers_while(Hold::Subscription).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_blocked_exception_handler_leaves_another_client_answering() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    another_client_answers_while(Hold::ExceptionHandler).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn a_blocked_ordered_get_callback_leaves_another_client_answering() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    another_client_answers_while(Hold::OrderedGet).await;
}
