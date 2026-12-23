//! C `dbCaTask` makes the one CA context of an IOC's links on a thread of the
//! IOC (`dbCa.c:1162`). Ours is made by the first link or channel that needs
//! it, on the runtime the resolver was given: whoever comes first may be on a
//! thread without a runtime, or on one that ends.

#![cfg(feature = "client-core")]
#![cfg(tokio_backend)]

use std::future::Future;
use std::sync::Arc;
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{Reactor, block_on_sync, timeout};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::access_security::{AccessLevel, parse_acf, serve_acf};
use epics_base_rs::server::database::{LinkRef, LinkSet, PvDatabase};
use epics_base_rs::server::record::OpenLatch;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::{CaLinkResolver, install_calink_resolver};
use epics_ca_rs::server::CaServer;
use fact_budget::FACT_BUDGET;
use futures_util::FutureExt;
use tokio::runtime::{Builder, Runtime};

fn runtime(workers: usize) -> Runtime {
    Builder::new_multi_thread()
        .worker_threads(workers)
        .enable_all()
        .build()
        .unwrap()
}

/// An IOC whose links run on `ioc`, and the server of the PVs they name.
struct Ioc {
    resolver: CaLinkResolver,
    db: PvDatabase,
    ioc: Runtime,
    far: Runtime,
}

/// `None` in the parent of the process the test runs in.
fn ioc() -> Option<Ioc> {
    let [port] =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)?;
    let far = runtime(2);
    let server = far
        .block_on(
            CaServer::builder()
                .port(port)
                .tcp_port(0)
                .pv("FAR:ONE", EpicsValue::Double(1.5))
                .pv("FAR:TWO", EpicsValue::Double(2.5))
                .build(),
        )
        .expect("CA server");
    far.spawn(async move { server.run().await });
    let ioc = runtime(1);
    let (db, resolver) = ioc.block_on(async {
        let db = PvDatabase::new();
        let reactor = Reactor::current().expect("the IOC's runtime");
        let resolver = install_calink_resolver(&db, reactor).await;
        (db, resolver)
    });
    Some(Ioc {
        resolver,
        db,
        ioc,
        far,
    })
}

/// `fut` on this thread, which runs no runtime.
fn without_a_runtime<F: Future>(fut: F) -> F::Output {
    assert!(tokio::runtime::Handle::try_current().is_err());
    block_on_sync(fut).expect("a plain thread may wait")
}

impl Ioc {
    /// The value a link to `pv` reads; its first read starts the monitor.
    fn value_of(&self, pv: &str, link: &OpenLatch) -> EpicsValue {
        let deadline = deadline_from_now(FACT_BUDGET);
        loop {
            let link = LinkRef::new(pv.as_bytes(), link);
            if let Some(value) = self.resolver.get_cached_value(link) {
                return value;
            }
            assert!(Instant::now() < deadline, "the link to {pv} read nothing");
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

#[test]
fn the_first_link_opens_from_a_thread_without_a_runtime() {
    let Some(ioc) = ioc() else { return };
    let one = OpenLatch::default();
    without_a_runtime(
        ioc.resolver
            .connect_link(LinkRef::new(b"FAR:ONE", &one), None),
    );
    assert_eq!(ioc.value_of("FAR:ONE", &one), EpicsValue::Double(1.5));
}

/// As autosave's `asVerify` opens the PVs of its file, on the save thread.
#[test]
fn the_first_channel_opens_from_a_thread_without_a_runtime() {
    let Some(ioc) = ioc() else { return };
    let got = without_a_runtime(async {
        let far = ioc.db.ca_client().create_channel("FAR:ONE").await?;
        timeout(FACT_BUDGET, far.connected()).await.ok()??;
        timeout(FACT_BUDGET, far.get(epics_base_rs::types::DBR_DOUBLE, 1))
            .await
            .ok()
    });
    let got = got.expect("the channel connected").expect("its value");
    assert_eq!(got.value, EpicsValue::Double(1.5));
}

#[test]
fn a_link_outlives_the_runtime_it_was_first_opened_from() {
    let Some(ioc) = ioc() else { return };
    let (one, two) = (OpenLatch::default(), OpenLatch::default());
    let short = Builder::new_current_thread().enable_all().build().unwrap();
    short.block_on(
        ioc.resolver
            .connect_link(LinkRef::new(b"FAR:ONE", &one), None),
    );
    drop(short);
    assert_eq!(ioc.value_of("FAR:ONE", &one), EpicsValue::Double(1.5));
    without_a_runtime(
        ioc.resolver
            .connect_link(LinkRef::new(b"FAR:TWO", &two), None),
    );
    assert_eq!(ioc.value_of("FAR:TWO", &two), EpicsValue::Double(2.5));
}

#[test]
fn a_first_open_given_up_leaves_the_client_to_the_next() {
    let Some(ioc) = ioc() else { return };
    let one = OpenLatch::default();
    let link = LinkRef::new(b"FAR:ONE", &one);
    // The IOC's one worker is held, so the client is still to be made when
    // the first open is dropped.
    let (go, held) = std::sync::mpsc::channel::<()>();
    let holding = ioc.ioc.spawn(async move { held.recv() });
    assert!(
        ioc.resolver
            .connect_link(link, None)
            .now_or_never()
            .is_none(),
        "the open is still waiting for its client"
    );
    assert_eq!(ioc.resolver.link_count(), 0);
    go.send(()).unwrap();
    ioc.ioc.block_on(holding).unwrap().unwrap();

    without_a_runtime(ioc.resolver.connect_link(link, None));
    assert_eq!(ioc.value_of("FAR:ONE", &one), EpicsValue::Double(1.5));
}

#[test]
fn an_open_after_the_iocs_runtime_has_ended_opens_nothing() {
    let Some(ioc) = ioc() else { return };
    drop(ioc.ioc);
    let one = OpenLatch::default();
    without_a_runtime(
        ioc.resolver
            .connect_link(LinkRef::new(b"FAR:ONE", &one), None),
    );
    assert_eq!(ioc.resolver.link_count(), 0);
}

/// The access security watcher opens its inputs on cbMedium, no runtime of
/// its own, and the input goes with the server.
#[test]
fn an_access_security_input_reads_another_ioc() {
    let Some(ioc) = ioc() else { return };
    let db = Arc::new(ioc.db.clone());
    let acf = r#"ASG(DEFAULT) { INPA("FAR:ONE") RULE(1,READ) { CALC("A=1.5") } }"#;
    let cell = serve_acf(&db, Some(parse_acf(acf).unwrap()));
    let settles = |bad: u32, what: &str| {
        let deadline = deadline_from_now(FACT_BUDGET);
        while cell.load_full().unwrap().asg[b"DEFAULT".as_slice()].inp_bad() != bad {
            assert!(Instant::now() < deadline, "{what}");
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    let level = || {
        let policy = cell.load_full().unwrap();
        policy.check_access("DEFAULT", "127.0.0.1", "user")
    };
    settles(0, "the input read nothing");
    assert_eq!(level(), AccessLevel::Read);
    ioc.far.shutdown_background();
    settles(1, "the input outlived its server");
    assert_eq!(level(), AccessLevel::NoAccess);
}
