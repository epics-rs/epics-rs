//! iocRun returns once each `@init` rerun has posted
//! (`StreamEpics.cc:430-451`, `:1026-1029`): a put made right after it
//! posts after the `@init` value.

use crate::common;

use std::collections::HashMap;
use std::sync::Weak;
use std::sync::atomic::{AtomicI32, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_app::{ioc_pause, ioc_run};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::types::EpicsValue;
use stream_rs::bus::{self, Client, ReadInput, StreamBusInterface, StreamIoStatus};

/// What the bus answers every `in`.
static ANSWER: AtomicI32 = AtomicI32::new(0);

/// Answers each request from a thread of its own, as an asynchronous asyn
/// port does.
struct TestBus {
    client: Weak<dyn Client>,
}

impl TestBus {
    fn answer(&self, f: impl FnOnce(&dyn Client) + Send + 'static) -> bool {
        let client = self.client.clone();
        std::thread::spawn(move || {
            if let Some(client) = client.upgrade() {
                f(&*client);
            }
        });
        true
    }
}

impl StreamBusInterface for TestBus {
    fn lock_request(&self, _: u64) -> bool {
        self.answer(|c| c.lock_callback(StreamIoStatus::StreamIoSuccess))
    }
    fn unlock(&self) -> bool {
        true
    }
    fn write_request(&self, _: &[u8], _: u64) -> bool {
        self.answer(|c| c.write_callback(StreamIoStatus::StreamIoSuccess))
    }
    fn read_request(&self, _: u64, _: u64, _: isize, _: bool) -> bool {
        self.answer(|c| {
            let input = ANSWER.load(Ordering::SeqCst).to_string();
            c.read_callback(
                StreamIoStatus::StreamIoEnd,
                ReadInput::Bytes(input.as_bytes()),
            );
        })
    }
}

fn test_bus(
    client: Weak<dyn Client>,
    busname: &str,
    _: i32,
    _: &str,
) -> Option<Box<dyn StreamBusInterface>> {
    (busname == "IP").then(|| Box::new(TestBus { client }) as _)
}

fn value(e: &MonitorEvent) -> i64 {
    e.value().as_value().and_then(|v| v.to_f64()).unwrap() as i64
}

/// The next event of `sub`, waiting up to `within`.
async fn next(sub: &mut DbSubscription, within: Duration) -> Option<i64> {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(within);
    loop {
        if let Ok(e) = sub.try_recv_event() {
            return Some(value(&e));
        }
        if Instant::now() >= deadline {
            return None;
        }
        epics_base_rs::runtime::task::sleep(Duration::from_millis(1)).await;
    }
}

async fn run() {
    // ahead of common's Mock, which takes every bus name
    bus::register_stream_bus_interface("InitPosts", test_bus);
    common::setup();
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("ip.proto"),
        "lo { out \"W%d\"; @init { out \"I\"; in \"%d\"; } }\n",
    )
    .unwrap();
    // SAFETY: set before any of the test's threads reads it.
    unsafe { own_process::set_in_own_process("STREAM_PROTOCOL_PATH", dir.path()) };

    ANSWER.store(1, Ordering::SeqCst);
    let db_text =
        "record(longout, \"lo\") { field(DTYP, \"stream\") field(OUT, \"@ip.proto lo IP\") }\n";
    let ioc = stream_rs::dev::register(IocBuilder::new())
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);

    let mask = EventMask::VALUE.bits();
    let mut sub = DbSubscription::subscribe_with_mask(&db, "lo", 0, mask)
        .await
        .unwrap();
    while sub.try_recv_event().is_ok() {}
    for round in 1..=20 {
        let init = 100 + round;
        ANSWER.store(init as i32, Ordering::SeqCst);
        assert_eq!(ioc_pause(), 0);
        assert_eq!(ioc_run(), 0);
        let posted = sub.try_recv_event().ok().map(|e| value(&e));
        db.put_record_field_from_ca_no_notify("lo", "VAL", EpicsValue::Long(round as i32))
            .await
            .unwrap();
        let put = next(&mut sub, fact_budget::FACT_BUDGET).await;
        assert_eq!((posted, put), (Some(init), Some(round)), "round {round}");
    }
    // a later put's post comes after any the last round had still to make
    let last = 1000;
    db.put_record_field_from_ca_no_notify("lo", "VAL", EpicsValue::Long(last as i32))
        .await
        .unwrap();
    fact_budget::barrier::until_async(
        "a post more",
        |v: &i64| *v != last,
        |v: &i64| *v == last,
        async |within| next(&mut sub, within).await,
    )
    .await;
}

#[test]
fn a_put_after_ioc_run_posts_after_the_init_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(run());
}
