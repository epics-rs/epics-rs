//! A monitor update allocates nothing on the client thread that reads it,
//! queues it on its subscription and takes it from there: a taken entry's
//! box holds the next arrival. The client runs on one current-thread
//! runtime, so its circuit's reader, its coordinator and the consumer are
//! the one thread counted, after a warm-up, in seven windows of 200 updates.
//! One of them must count nothing, not all: the client also allocates by the
//! clock, the host's interface list once, 1 s after its start if no repeater
//! has answered, and its search engine's timers every 10 s. The server
//! posts each value on its own runtime once the client took the one before.
//! The client's repeater port is one nobody beacons to: a beacon from a
//! server new to the client allocates, and other IOCs on the host beacon.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread::Thread;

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
/// One more than the client's clocks can reach within [`FACT_BUDGET`]: the
/// interface list at 1 s, the search engine's timers at 10, 20, 30, 40, 50 s.
const WINDOWS: usize = 7;

async fn serve(port: u16) -> Arc<PvDatabase> {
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
        .port(port)
        .tcp_port(0)
        .build()
        .await
        .expect("CA server");
    tokio::spawn(async move { server.run().await });
    db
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
    let Some([port, _]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::closed_udp],
        |[port, repeater]| {
            let mut vars = own_process::ca_search([port]);
            vars.push(("EPICS_CA_REPEATER_PORT", repeater.to_string()));
            vars
        },
    ) else {
        return;
    };
    let server = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    let db = server.block_on(serve(port));

    let taken = Arc::new(AtomicU64::new(u64::MAX));
    let poster = {
        let taken = taken.clone();
        let handle = server.handle().clone();
        std::thread::spawn(move || {
            for value in 1..=WARM + WINDOWS as u64 * COUNTED {
                while taken.load(Ordering::Acquire) != value - 1 {
                    std::thread::park();
                }
                handle
                    .block_on(db.put_pv_and_post(PV, EpicsValue::Double(value as f64)))
                    .expect("put");
            }
        })
    };

    let (tx, rx) = std::sync::mpsc::channel();
    let waiting = poster.thread().clone();
    std::thread::spawn(move || {
        let client = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .unwrap();
        tx.send(client.block_on(take_counted(&taken, &waiting)))
            .unwrap();
    });
    let allocs = rx.recv_timeout(FACT_BUDGET).expect("the client wedged");
    poster.join().expect("the poster");
    assert!(
        allocs.contains(&0),
        "allocations over {COUNTED} updates, per window: {allocs:?}"
    );
}

/// Take [`WARM`] updates, then [`COUNTED`] more in each window on this
/// thread, each after the one before was taken; what each window counted.
async fn take_counted(taken: &AtomicU64, poster: &Thread) -> [u64; WINDOWS] {
    let client = CaClient::new_with_config(CaClientConfig::default())
        .await
        .expect("CA client");
    let channel = client.create_channel(PV);
    channel.wait_connected(FACT_BUDGET).await.expect("connect");
    let mut monitor = channel.subscribe().await.expect("subscribe");
    take_until(&mut monitor, 0).await;
    taken.store(0, Ordering::Release);
    poster.unpark();
    for value in 1..=WARM {
        take_until(&mut monitor, value).await;
        taken.store(value, Ordering::Release);
        poster.unpark();
    }
    let mut value = WARM;
    let mut allocs = [0; WINDOWS];
    for allocs in &mut allocs {
        let window = thread::open();
        for _ in 0..COUNTED {
            value += 1;
            take_until(&mut monitor, value).await;
            taken.store(value, Ordering::Release);
            poster.unpark();
        }
        *allocs = window.close().allocs;
    }
    allocs
}
