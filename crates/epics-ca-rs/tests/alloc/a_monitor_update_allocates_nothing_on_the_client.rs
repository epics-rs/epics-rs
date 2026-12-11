//! A monitor update allocates nothing on the client thread that reads it,
//! queues it on its subscription and takes it from there: a taken entry's
//! box holds the next arrival. The client runs on one current-thread
//! runtime, so its circuit's reader, its coordinator and the consumer are
//! the one thread counted, over 200 updates after a warm-up. The server
//! posts each value on its own runtime once the client took the one before.
//! The client's repeater port is one nobody beacons to: a beacon from a
//! server new to the client allocates, and other IOCs on the host beacon.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use alloc_count::thread;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::client::{CaClient, CaClientConfig, MonitorHandle};
use epics_ca_rs::server::CaServerBuilder;
use fact_budget::FACT_BUDGET;

const PV: &str = "ALLOC:AO";
const WARM: u64 = 20;
const COUNTED: u64 = 200;

async fn serve() -> (Arc<PvDatabase>, u16) {
    let (db, _) = IocBuilder::new()
        .db_string(
            r#"record(ao, "ALLOC:AO") { field(VAL, "0") }"#,
            &Default::default(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    let server = CaServerBuilder::serving(db.clone(), None, None)
        .port(0)
        .build()
        .await
        .expect("CA server");
    let port = server.udp_port();
    tokio::spawn(async move { server.run().await });
    (db, port)
}

/// Take updates until the one carrying `value`.
async fn take_until(monitor: &mut MonitorHandle, value: u64) {
    loop {
        let update = monitor
            .recv()
            .await
            .expect("the subscription is open")
            .expect("a value");
        if update.value.to_f64() == Some(value as f64) {
            return;
        }
    }
}

#[test]
fn a_monitor_update_allocates_nothing_on_the_client() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let server = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    let (db, port) = server.block_on(serve());
    let repeater = std::net::UdpSocket::bind("0.0.0.0:0").expect("a stand-in repeater");
    // SAFETY: the process reads its environment only through `std::env`.
    unsafe {
        own_process::set_in_own_process("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"));
        own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
        own_process::set_in_own_process("EPICS_CA_SERVER_PORT", port.to_string());
        own_process::set_in_own_process(
            "EPICS_CA_REPEATER_PORT",
            repeater.local_addr().unwrap().port().to_string(),
        );
    }

    let taken = Arc::new(AtomicU64::new(u64::MAX));
    let poster = {
        let taken = taken.clone();
        let handle = server.handle().clone();
        std::thread::spawn(move || {
            for value in 1..=WARM + COUNTED {
                while taken.load(Ordering::Acquire) != value - 1 {
                    std::thread::yield_now();
                }
                handle
                    .block_on(db.put_pv_and_post(PV, EpicsValue::Double(value as f64)))
                    .expect("put");
            }
        })
    };

    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let client = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        tx.send(client.block_on(take_counted(&taken))).unwrap();
    });
    let allocs = rx.recv_timeout(FACT_BUDGET).expect("the client wedged");
    poster.join().expect("the poster");
    assert_eq!(allocs, 0, "allocations over {COUNTED} updates");
}

/// Take [`WARM`] updates, then [`COUNTED`] more in a window on this thread,
/// each after the one before was taken; what the window counted.
async fn take_counted(taken: &AtomicU64) -> u64 {
    let client = CaClient::new_with_config(CaClientConfig::default())
        .await
        .expect("CA client");
    let channel = client.create_channel(PV);
    channel.wait_connected(FACT_BUDGET).await.expect("connect");
    let mut monitor = channel.subscribe().await.expect("subscribe");
    take_until(&mut monitor, 0).await;
    taken.store(0, Ordering::Release);
    for value in 1..=WARM {
        take_until(&mut monitor, value).await;
        taken.store(value, Ordering::Release);
    }
    let window = thread::open();
    for value in WARM + 1..=WARM + COUNTED {
        take_until(&mut monitor, value).await;
        taken.store(value, Ordering::Release);
    }
    window.close().allocs
}
