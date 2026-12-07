//! A client's callback thread outlives its close until every monitor and
//! connect on it has run what the close gave it, as pvxs runs a close's
//! disconnects on its worker before that worker stops (`client.cpp:713-733`,
//! `client.cpp:1390-1393`).

#![cfg(all(feature = "client", tokio_backend))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use epics_pva_rs::client_native::ops_v2::{MonitorConnEvent, MonitorEvent, MonitorEventMask};
use epics_pva_rs::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
use epics_pva_rs::server_native::{PvaServer, SharedPV, SharedSource};
use fact_budget::FACT_BUDGET;

const PV: &str = "CLOSED:CB";

fn value(v: f64) -> PvField {
    PvField::Structure(PvStructure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(v)))],
    })
}

fn serve() -> (PvaServer, SharedPV) {
    let pv = SharedPV::build_mailbox();
    pv.open(
        FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        },
        value(1.0),
    )
    .unwrap();
    let source = SharedSource::new();
    source.add(PV, pv.clone());
    let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
    (server, pv)
}

type Log = Arc<Mutex<Vec<String>>>;

fn conn_log(log: &Log) -> impl FnMut(MonitorConnEvent) + Send + 'static {
    let log = log.clone();
    move |e| log.lock().unwrap().push(format!("{e:?}"))
}

async fn until(what: &str, done: impl Fn() -> bool) {
    tokio::time::timeout(FACT_BUDGET, async {
        while !done() {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{what}"));
}

fn disconnected(log: &Log) -> bool {
    log.lock().unwrap().iter().any(|e| e == "Disconnected")
}

/// `close()` from a monitor callback: the other monitors' drains wait on the
/// thread that callback holds, and still deliver their Disconnect after it.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_close_from_a_callback_disconnects_the_other_monitors() {
    let (server, pv) = serve();
    let client = server.client_config();

    let events: Log = Default::default();
    let session = tokio::spawn({
        let client = client.clone();
        let log = events.clone();
        async move {
            client
                .pvmonitor_events(
                    PV,
                    None,
                    MonitorEventMask {
                        mask_connected: false,
                        mask_disconnected: false,
                    },
                    move |e| {
                        if !matches!(e, MonitorEvent::Data { .. }) {
                            log.lock().unwrap().push(format!("{e:?}"));
                        }
                    },
                )
                .await
        }
    });
    let other: Log = Default::default();
    let _other = client
        .pvmonitor_handle(PV, |_, _| {}, conn_log(&other))
        .await
        .unwrap();
    let closer: Log = Default::default();
    let armed = Arc::new(AtomicBool::new(false));
    let _closer = client
        .pvmonitor_handle(
            PV,
            {
                let (armed, client) = (armed.clone(), client.clone());
                move |_, _| {
                    if armed.swap(false, Ordering::SeqCst) {
                        client.close();
                    }
                }
            },
            conn_log(&closer),
        )
        .await
        .unwrap();
    until("a monitor never connected", || {
        [&events, &other, &closer]
            .iter()
            .all(|log| !log.lock().unwrap().is_empty())
    })
    .await;

    armed.store(true, Ordering::SeqCst);
    pv.try_post(value(2.0));
    until("the closing callback never ran", || {
        !armed.load(Ordering::SeqCst)
    })
    .await;
    until("the other handle monitor missed its Disconnect", || {
        disconnected(&other)
    })
    .await;
    tokio::time::timeout(FACT_BUDGET, session)
        .await
        .expect("the events monitor outlived the close")
        .expect("the events monitor panicked")
        .expect("a closed channel ends the events monitor Ok");
    assert!(
        disconnected(&events),
        "events: {:?}",
        events.lock().unwrap()
    );
}

/// A client dropped while one monitor's callback holds the thread: the other
/// monitor's drain, queued behind it, still delivers its Disconnect.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_dropped_client_disconnects_a_monitor_queued_behind_a_callback() {
    let (server, pv) = serve();
    let client = server.client_config();

    let other: Log = Default::default();
    let _other = client
        .pvmonitor_handle(PV, |_, _| {}, conn_log(&other))
        .await
        .unwrap();
    let holder: Log = Default::default();
    let armed = Arc::new(AtomicBool::new(false));
    let (held_tx, held) = std::sync::mpsc::channel::<()>();
    let (release, release_rx) = std::sync::mpsc::channel::<()>();
    let release_rx = Mutex::new(release_rx);
    let _holder = client
        .pvmonitor_handle(
            PV,
            {
                let armed = armed.clone();
                move |_, _| {
                    if armed.swap(false, Ordering::SeqCst) {
                        held_tx.send(()).unwrap();
                        let _ = release_rx.lock().unwrap().recv();
                    }
                }
            },
            conn_log(&holder),
        )
        .await
        .unwrap();
    until("a monitor never connected", || {
        [&other, &holder]
            .iter()
            .all(|log| !log.lock().unwrap().is_empty())
    })
    .await;

    armed.store(true, Ordering::SeqCst);
    pv.try_post(value(2.0));
    tokio::task::spawn_blocking(move || held.recv_timeout(FACT_BUDGET))
        .await
        .unwrap()
        .expect("the holding callback never ran");
    drop(client);
    release.send(()).unwrap();
    until("the queued monitor missed its Disconnect", || {
        disconnected(&other)
    })
    .await;
    until("the holding monitor missed its Disconnect", || {
        disconnected(&holder)
    })
    .await;
}

/// `ConnectHandle::wait` after its client was dropped still waits out an
/// `on_disconnect` that is running.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_connect_wait_after_its_client_dropped_waits_for_on_disconnect() {
    let (server, _pv) = serve();
    let client = server.client_config();

    let up = Arc::new(AtomicBool::new(false));
    let (down_tx, down) = std::sync::mpsc::channel::<()>();
    let (release, release_rx) = std::sync::mpsc::channel::<()>();
    let finished = Arc::new(AtomicBool::new(false));
    let handle = client
        .connect(PV)
        .on_connect({
            let up = up.clone();
            move || up.store(true, Ordering::SeqCst)
        })
        .on_disconnect({
            let (up, finished) = (up.clone(), finished.clone());
            let release_rx = Mutex::new(release_rx);
            // The first edge of a channel not yet active is a disconnect too.
            move || {
                if up.load(Ordering::SeqCst) {
                    down_tx.send(()).unwrap();
                    let _ = release_rx.lock().unwrap().recv();
                    finished.store(true, Ordering::SeqCst);
                }
            }
        })
        .exec()
        .await
        .unwrap();
    until("the connect never connected", || up.load(Ordering::SeqCst)).await;

    drop(client);
    tokio::task::spawn_blocking(move || down.recv_timeout(FACT_BUDGET))
        .await
        .unwrap()
        .expect("the close never ran on_disconnect");
    let wait = tokio::spawn(handle.wait());
    // absence-window: wait() returning while on_disconnect still runs.
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert!(
        !wait.is_finished(),
        "wait() returned while on_disconnect was still running"
    );
    release.send(()).unwrap();
    tokio::time::timeout(FACT_BUDGET, wait)
        .await
        .expect("wait() outlived on_disconnect")
        .unwrap();
    assert!(finished.load(Ordering::SeqCst));
}
