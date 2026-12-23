//! A put handler that stops the server it runs in, waits for the stop and
//! drops the last handle goes on after the drop.

use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::sync::{Arc, Mutex, mpsc};

use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::forward_at_once;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::CA_PROTO_WRITE;
use epics_ca_rs::server::blocking_serving::BlockingCaServing;
use epics_ca_rs::server::stats::ServerStats;
use fact_budget::FACT_BUDGET;
use raw_ca::{connect_and_handshake, create_channel, write_frame};

const PV: &str = "STOPS:ITS:SERVER";

/// Runs the calling test in a process of its own that beacons to the socket
/// returned; `None` in the parent, which returns.
fn rerun_on_loopback() -> Option<UdpSocket> {
    if own_process::rerun_with_env(&[
        ("EPICS_CAS_AUTO_BEACON_ADDR_LIST", "NO"),
        ("EPICS_CAS_INTF_ADDR_LIST", "127.0.0.1"),
    ]) {
        return None;
    }
    let sink = UdpSocket::bind("127.0.0.1:0").unwrap();
    // SAFETY: before the memoized `addr_list::from_env` first reads it, and
    // before the server starts a thread.
    unsafe {
        own_process::set_in_own_process(
            "EPICS_CAS_BEACON_ADDR_LIST",
            sink.local_addr().unwrap().to_string(),
        )
    };
    Some(sink)
}

/// Put to [`PV`] of the server on `tcp_port`, with `stop_wait_drop` as its
/// handler.
fn put_runs(db: &PvDatabase, tcp_port: u16, stop_wait_drop: impl FnOnce() + Send + 'static) {
    let addr = SocketAddr::from(([127, 0, 0, 1], tcp_port));
    let (tx, rx) = mpsc::channel();
    let handler = Mutex::new(Some(move || {
        stop_wait_drop();
        let _ = tx.send(());
    }));
    let pv = db.find_pv(PV).expect("the served PV");
    pv.set_write_hook(Arc::new(move |_, _| {
        handler.lock().unwrap().take().expect("one put")();
        Box::pin(std::future::ready(Ok(forward_at_once(|_| Ok(())))))
    }));
    let mut client = connect_and_handshake(addr);
    let sid = create_channel(&mut client, 1, PV);
    client.send(&write_frame(CA_PROTO_WRITE, sid, 0, 1.0));
    rx.recv_timeout(FACT_BUDGET)
        .expect("the drop returned to the handler");
}

#[test]
fn of_the_blocking_server() {
    let Some(_beacons) = rerun_on_loopback() else {
        return;
    };
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(db.add_pv(PV, EpicsValue::Double(0.0)))
        .expect("no async runtime on this test thread")
        .expect("add_pv");
    let serving = BlockingCaServing::start(0, 0, db.clone(), Arc::new(ServerStats::default()))
        .expect("bind an ephemeral server");
    let tcp_port = serving.tcp_port();
    put_runs(&db, tcp_port, move || {
        serving.shutdown();
        serving.join().expect("every serving thread ends");
    });
    assert!(
        TcpStream::connect(("127.0.0.1", tcp_port)).is_err(),
        "the port is still served"
    );
}

#[cfg(tokio_backend)]
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn of_the_async_server() {
    let Some(_beacons) = rerun_on_loopback() else {
        return;
    };
    let server = epics_ca_rs::server::CaServer::builder()
        .port(0)
        .pv(PV, EpicsValue::Double(0.0))
        .build()
        .await
        .expect("build CA server");
    let (db, tcp_port) = (server.database().clone(), server.tcp_port());
    let server = Arc::new(server);
    let running = server.clone();
    let run = tokio::spawn(async move { running.run().await });
    let stop_wait_drop = move || {
        tokio::task::block_in_place(|| {
            run.abort();
            while !run.is_finished() {
                std::thread::yield_now();
            }
            drop(Arc::into_inner(server).expect("the last handle"));
        })
    };
    tokio::task::spawn_blocking(move || put_runs(&db, tcp_port, stop_wait_drop))
        .await
        .unwrap();
}
