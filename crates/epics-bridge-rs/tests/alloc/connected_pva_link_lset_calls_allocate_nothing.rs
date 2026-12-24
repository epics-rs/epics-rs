//! The per-link calls a record cycle makes on the pva lset allocate nothing
//! on the record thread for a connected link, on every config route: the
//! config is shared, never cloned, and the channel lookup borrows its key.
//! Counted per thread with the alloc binary's allocator on an IOC thread,
//! while a real
//! PVA server serves the links.
//!
//! Tokio only: the PVA server is.
#![cfg(all(feature = "pvalink", tokio_backend))]

use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

use alloc_count::thread;
use epics_base_rs::runtime::task::{MandatoryThread, StackSizeClass, ThreadPriority};
use epics_base_rs::server::database::{LinkRef, LinkSet, LinkWant, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::{JlinkValue, OpenLatch, pvajson_identity_key};
use epics_bridge_rs::pvalink::install_pvalink_resolver;
use epics_pva_rs::server::PvDatabaseSource;
use epics_pva_rs::server_native::{PvaServer, PvaServerConfig};
use fact_budget::FACT_BUDGET;

const CALLS: usize = 100;

/// Allocations `CALLS` runs of `calls` make on this thread, after one run
/// that decides every config it touches.
fn allocs(mut calls: impl FnMut()) -> u64 {
    calls();
    let ((), counts) = thread::counted(|| {
        for _ in 0..CALLS {
            calls();
        }
    });
    counts.allocs
}

/// Every per-link call a cycle makes on a connected link, by name.
const CONNECTED_CALLS: &[(&str, fn(&dyn LinkSet, LinkRef<'_>))] = &[
    ("is_connected", |l, n| assert!(l.is_connected(n))),
    ("get_cached_value", |l, n| {
        assert!(l.get_cached_value(n).is_some())
    }),
    ("read_link", |l, n| {
        let want = LinkWant {
            string: true,
            time: true,
            read_time: true,
        };
        assert!(l.read_link(n, want).value.is_some())
    }),
    ("put_admission", |l, n| {
        let _ = l.put_admission(n);
    }),
    ("alarm_status", |l, n| {
        let _ = l.alarm_status(n);
    }),
    ("alarm_severity", |l, n| {
        let _ = l.alarm_severity(n);
    }),
    ("alarm_message", |l, n| {
        let _ = l.alarm_message(n);
    }),
    ("remote_alarm", |l, n| {
        let _ = l.remote_alarm(n);
    }),
    ("time_stamp", |l, n| {
        let _ = l.time_stamp(n);
    }),
    ("read_time_stamp", |l, n| {
        let _ = l.read_time_stamp(n);
    }),
    ("link_metadata", |l, n| {
        assert!(l.link_metadata(n).is_some())
    }),
    ("link_shape", |l, n| assert!(l.link_shape(n).is_some())),
];

#[test]
fn connected_pva_link_lset_calls_allocate_nothing() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::tcp], own_process::pva_name_servers)
    else {
        return;
    };
    // The target IOC runs on its own runtime, off the counted thread.
    let server_rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .unwrap();
    let _server = server_rt.block_on(async move {
        let (remote, _) = IocBuilder::new()
            .db_string(
                r#"
                record(ai, "T:A") { field(VAL, "1.5") }
                record(calc, "T:H") { field(CALC, "5") }
                "#,
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap();
        let server = PvaServer::start(
            Arc::new(PvDatabaseSource::new(remote)),
            PvaServerConfig {
                tcp_port: port,
                ..PvaServerConfig::isolated()
            },
        )
        .expect("target PVA server starts");
        assert_eq!(
            server.tcp_addr().port(),
            port,
            "the server lost the held number"
        );
        server
    });

    let worker = MandatoryThread::new("scan-1", ThreadPriority::ScanLow, StackSizeClass::Big)
        .spawn(|| {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .unwrap();
            rt.block_on(async {
                let db = Arc::new(PvDatabase::new());
                let resolver = install_pvalink_resolver(&db).await;
                // A database no build has built.
                resolver.ioc_built();

                // One name per config route: the defaults, a convenience URI
                // (one naming a `field`, so a clone of it would allocate) and a
                // structured key.
                let json = pvajson_identity_key("T:A", &[("Q".to_string(), JlinkValue::Int(7))]);
                // `T:H` is never processed, so it serves its UDF alarm and
                // message: the latch and the MS gate run on every read.
                for name in [
                    "T:A",
                    "T:A?sevr=MS&field=value",
                    "T:A?time=true",
                    json.as_str(),
                    "T:H?sevr=MS",
                ] {
                    let open = OpenLatch::default();
                    let link = LinkRef::new(name.as_bytes(), &open);
                    let _ = resolver.open(name).await;
                    let deadline = epics_base_rs::runtime::time::deadline_from_now(FACT_BUDGET);
                    while !(resolver.is_connected(link)
                        && resolver.get_cached_value(link).is_some())
                    {
                        assert!(Instant::now() < deadline, "{name} never connected");
                        tokio::time::sleep(Duration::from_millis(20)).await;
                    }
                    let counts: Vec<(&str, u64)> = CONNECTED_CALLS
                        .iter()
                        .map(|(call, f)| (*call, allocs(|| f(&resolver, link))))
                        // The trait hands a remote message back as an owned
                        // `String`; that copy is the caller's.
                        .filter(|(call, _)| {
                            !(name.contains("T:H")
                                && matches!(*call, "alarm_message" | "remote_alarm"))
                        })
                        .collect();
                    assert!(counts.iter().all(|(_, n)| *n == 0), "{name}: {counts:?}");
                }
            });
        });
    if let Err(panic) = worker.join() {
        epics_base_rs::runtime::background::facility::resume(panic);
    }
}
