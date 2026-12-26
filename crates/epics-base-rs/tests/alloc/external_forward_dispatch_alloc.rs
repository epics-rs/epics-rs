//! An external forward link — an FLNK or a fanout `LNKn` — is dispatched from
//! what its parse holds, as C `dbScanFwdLink` hands `plink` to
//! `lset->scanForward` (`dbLink.c:473-479`): the cycle allocates nothing for
//! it. Counted with the alloc binary's allocator on the calling thread,
//! against the same record with the link left empty.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use alloc_count::thread;
use epics_base_rs::server::database::{
    LinkForward, LinkRef, LinkSet, ProcStack, PutAdmission, PvDatabase,
};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;

/// A connected `pva` lset whose forward handle counts and allocates nothing.
struct Forwards(Arc<AtomicUsize>);

#[async_trait::async_trait]
impl LinkSet for Forwards {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    fn forward_handle(&self, _: LinkRef<'_>) -> Box<dyn LinkForward> {
        Box::new(Forward(self.0.clone()))
    }
}

struct Forward(Arc<AtomicUsize>);

impl LinkForward for Forward {
    fn admission(&self) -> PutAdmission {
        PutAdmission::Connected
    }

    fn forward(&self) {
        self.0.fetch_add(1, Ordering::Relaxed);
    }
}

async fn ioc(db: &str) -> (Arc<PvDatabase>, Arc<AtomicUsize>) {
    let forwards = Arc::new(AtomicUsize::new(0));
    let lset = Arc::new(Forwards(forwards.clone()));
    let db = IocBuilder::new()
        .register_link_type("pva", move |db| async move {
            db.register_link_set("pva", lset).await;
            Vec::new()
        })
        .db_string(db, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    db.ioc_init().await;
    (db, forwards)
}

/// Allocations one process of `rec` makes on this thread, after a warm-up.
async fn allocs(db: &PvDatabase, rec: &str) -> u64 {
    let mut visited = ProcStack::new();
    db.process_record_with_links(rec, &mut visited)
        .await
        .unwrap();
    db.sync_external_link_puts().await;
    let mut visited = ProcStack::new();
    let window = thread::open();
    db.process_record_with_links(rec, &mut visited)
        .await
        .unwrap();
    let allocs = window.close().allocs;
    db.sync_external_link_puts().await;
    assert!(
        epics_base_rs::runtime::task::in_test_ioc_thread(),
        "counted off an IOC thread"
    );
    allocs
}

const DB: &str = r#"
record(calc, "BARE") { field(CALC, "VAL+1") }
record(calc, "PVA") { field(CALC, "VAL+1") field(FLNK, {pva:"T:A"}) }
record(calc, "JSON") { field(CALC, "VAL+1") field(FLNK, {pva:{pv:"T:B", Q:4}}) }
record(fanout, "FNONE") {}
record(fanout, "FPVA") { field(LNK1, {pva:"T:C"}) }
record(fanout, "FJSON") { field(LNK1, {pva:{pv:"T:D", Q:4}}) }
"#;

#[test]
fn an_external_flnk_cycle_allocates_nothing_for_its_forward() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(
            an_external_flnk_cycle_allocates_nothing_for_its_forward_body(),
        )
    });
}

async fn an_external_flnk_cycle_allocates_nothing_for_its_forward_body() {
    let (db, forwards) = ioc(DB).await;
    let bare = allocs(&db, "BARE").await;
    for rec in ["PVA", "JSON"] {
        let before = forwards.load(Ordering::Relaxed);
        assert_eq!(allocs(&db, rec).await, bare, "{rec}");
        assert_eq!(
            forwards.load(Ordering::Relaxed) - before,
            2,
            "{rec} forwarded"
        );
    }
}

#[test]
fn a_pva_lnkn_dispatch_allocates_nothing() {
    epics_base_rs::runtime::task::test_ioc_thread(|| {
        epics_base_rs::runtime::task::test_block_on(a_pva_lnkn_dispatch_allocates_nothing_body())
    });
}

async fn a_pva_lnkn_dispatch_allocates_nothing_body() {
    let (db, forwards) = ioc(DB).await;
    // An empty fanout: a baseline that dispatches nothing, so whatever the
    // forwarding branch allocates shows.
    let bare = allocs(&db, "FNONE").await;
    for rec in ["FPVA", "FJSON"] {
        let before = forwards.load(Ordering::Relaxed);
        assert_eq!(allocs(&db, rec).await, bare, "{rec}");
        assert_eq!(
            forwards.load(Ordering::Relaxed) - before,
            2,
            "{rec} forwarded"
        );
    }
}
