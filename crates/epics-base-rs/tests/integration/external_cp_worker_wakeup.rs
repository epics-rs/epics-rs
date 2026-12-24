//! C `addAction` / `dbCaTask` (`dbCa.c:130-159`, `:1120-1130`): a
//! request made after the worker took the previous one and before it waits
//! again is still served, because the event keeps the signal for the next
//! wait. The holder's link read parks the worker inside that window while
//! another thread makes the next request.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::server::database::{
    ExternalCpProcess, LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase,
};
use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::types::EpicsValue;

/// An lset serving the requester's latest value `cur`. A read of a value
/// above `open` records it in `entered` and parks until `open` reaches it.
struct CounterLset {
    cur: AtomicU64,
    entered: AtomicU64,
    open: AtomicU64,
}

impl CounterLset {
    fn new(open: u64) -> Arc<Self> {
        Arc::new(Self {
            cur: AtomicU64::new(0),
            entered: AtomicU64::new(0),
            open: AtomicU64::new(open),
        })
    }

    fn value(&self) -> Option<EpicsValue> {
        let v = self.cur.load(Ordering::Acquire);
        self.entered.fetch_max(v, Ordering::AcqRel);
        until(
            || self.open.load(Ordering::Acquire) >= v,
            "the read is opened",
        );
        Some(EpicsValue::Double(v as f64))
    }
}

/// Spin until `done`, failing after the fact budget.
fn until(done: impl Fn() -> bool, what: &str) {
    let end = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < end, "timed out waiting until {what}");
        std::thread::yield_now();
    }
}

#[async_trait::async_trait]
impl LinkSet for CounterLset {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }

    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        self.value()
    }

    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        self.value()
    }

    async fn connect_link(
        &self,
        _: LinkRef<'_>,
        _: Option<epics_base_rs::server::database::CaLinkInit>,
    ) {
    }
}

async fn holder_db(lset: Arc<CounterLset>) -> PvDatabase {
    let db = PvDatabase::new();
    db.register_link_set("ca", lset).await;
    db.add_record("HOLDER", Box::new(AiRecord::new(-1.0)))
        .await
        .unwrap();
    db.put_pv_static("HOLDER.INP", "UP:PV CP").await.unwrap();
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    // C `dbCaRun`: the CP workers run from here.
    db.process_cp_links_on_connect().await;
    db
}

/// The process of `holder`'s INP link, the one its worker processes for.
fn process_of(db: &PvDatabase, holder: &str) -> ExternalCpProcess {
    let (_, _, inp) = db.record_link_fields(holder).remove(0);
    let inp = inp.external().unwrap();
    ExternalCpProcess::new(LinkRef::new(inp.name, inp.open))
}

/// `HOLDER`'s database with a worker for `UP:PV` on a thread of its own;
/// the worker never returns, the test process ends it.
fn holder_with_worker(lset: &Arc<CounterLset>) -> (PvDatabase, Arc<ExternalCpProcess>) {
    let db = epics_base_rs::runtime::task::block_on_sync(holder_db(lset.clone()))
        .expect("a plain test thread");
    let process = Arc::new(process_of(&db, "HOLDER"));
    {
        let (process, db) = (process.clone(), db.clone());
        std::thread::spawn(move || {
            let worker = process.run_worker(|| Some(db.clone()));
            epics_base_rs::runtime::task::block_on_sync(worker).expect("a plain worker thread");
        });
    }
    (db, process)
}

fn holder_reads(db: &PvDatabase, v: u64) -> bool {
    db.get_pv("HOLDER").ok() == Some(EpicsValue::Double(v as f64))
}

/// The request lands before the worker has ever waited.
#[test]
fn a_request_before_the_worker_first_waits_is_processed() {
    let lset = CounterLset::new(u64::MAX);
    let (db, process) = holder_with_worker(&lset);
    lset.cur.store(1, Ordering::Release);
    process.request();
    until(|| holder_reads(&db, 1), "request 1 is processed");
}

/// Request `n + 1` is made while the worker, having taken request `n`, is
/// parked in its read: after the take and before the next wait.
#[test]
fn every_request_made_between_the_take_and_the_wait_is_processed() {
    const REQUESTS: u64 = 2000;
    let lset = CounterLset::new(0);
    let (db, process) = holder_with_worker(&lset);
    // Let the worker reach its first wait; a request before it is the case
    // above.
    std::thread::sleep(Duration::from_millis(200));
    lset.cur.store(1, Ordering::Release);
    process.request();
    for n in 1..=REQUESTS {
        until(
            || lset.entered.load(Ordering::Acquire) >= n,
            &format!("request {n} is processed"),
        );
        if n < REQUESTS {
            lset.cur.store(n + 1, Ordering::Release);
            process.request();
        }
        lset.open.store(n, Ordering::Release);
    }
    until(|| holder_reads(&db, REQUESTS), "the last request lands");
}

/// An lset whose source is faster than what its link processes: each read of
/// the link is followed by the next event before the read returns, until a
/// put goes out.
struct FastSource {
    cur: AtomicU64,
    process: std::sync::OnceLock<Arc<ExternalCpProcess>>,
    put: std::sync::Mutex<Option<tokio::sync::oneshot::Sender<()>>>,
}

#[async_trait::async_trait]
impl LinkSet for FastSource {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }

    fn get_cached_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        let read = self.cur.load(Ordering::Acquire);
        if self.put.lock().unwrap().is_some()
            && let Some(process) = self.process.get()
        {
            self.cur.store(read + 1, Ordering::Release);
            process.request();
        }
        Some(EpicsValue::Double(read as f64))
    }

    fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
        PutAdmission::Connected
    }

    async fn put_value(&self, _: LinkRef<'_>, _: EpicsValue, _: LinkPutOp) -> Result<(), String> {
        if let Some(put) = self.put.lock().unwrap().take() {
            let _ = put.send(());
        }
        Ok(())
    }

    async fn connect_link(
        &self,
        _: LinkRef<'_>,
        _: Option<epics_base_rs::server::database::CaLinkInit>,
    ) {
    }
}

/// Boundary: every pass finds the next request already made. The owner still
/// issues the put beside it, and the source's last value is processed.
#[epics_macros_rs::epics_test]
async fn a_source_faster_than_its_holder_holds_no_put_and_loses_no_last_value() {
    let (tx, rx) = tokio::sync::oneshot::channel();
    let lset = Arc::new(FastSource {
        cur: AtomicU64::new(0),
        process: std::sync::OnceLock::new(),
        put: std::sync::Mutex::new(Some(tx)),
    });
    let db = PvDatabase::new();
    db.register_link_set("ca", lset.clone()).await;
    for name in ["HOLDER", "BESIDE"] {
        db.add_record(name, Box::new(AiRecord::new(-1.0)))
            .await
            .unwrap();
    }
    db.put_pv_static("HOLDER.INP", "UP:PV CP").await.unwrap();
    db.put_pv_static("BESIDE.FLNK", "UP:PV.PROC CA")
        .await
        .unwrap();
    assert!(db.ca_link_init());
    db.initialize_link_locality().await;
    db.setup_cp_links().await;
    db.process_cp_links_on_connect().await;
    let process = Arc::new(process_of(&db, "HOLDER"));
    assert!(lset.process.set(process.clone()).is_ok());
    let _worker = {
        let (process, db) = (process.clone(), db.clone());
        db.clone()
            .spawn_cp_worker(async move { process.run_worker(|| Some(db.clone())).await })
    };
    process.request();
    until(|| lset.cur.load(Ordering::Acquire) > 1, "the source runs");
    db.process_record("BESIDE").await.unwrap();
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, rx)
        .await
        .expect("the put is still staged")
        .expect("the lset is alive");
    until(
        || holder_reads(&db, lset.cur.load(Ordering::Acquire)),
        "the source's last value is processed",
    );
}

/// An lset that lists its reads. The third one makes the requests `during`.
struct ListedReads {
    reads: std::sync::Mutex<Vec<Vec<u8>>>,
    during: std::sync::OnceLock<[Arc<ExternalCpProcess>; 2]>,
}

#[async_trait::async_trait]
impl LinkSet for ListedReads {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        true
    }

    async fn get_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        self.get_cached_value(link)
    }

    fn get_cached_value(&self, link: LinkRef<'_>) -> Option<EpicsValue> {
        let read = {
            let mut reads = self.reads.lock().unwrap();
            reads.push(link.name.to_vec());
            reads.len()
        };
        if read == 3 {
            self.during.get().unwrap().iter().for_each(|p| p.request());
        }
        Some(EpicsValue::Double(read as f64))
    }

    async fn connect_link(
        &self,
        _: LinkRef<'_>,
        _: Option<epics_base_rs::server::database::CaLinkInit>,
    ) {
    }
}

/// Requests of two links made during a pass of one of them are served in the
/// order they were made, as `workList` is.
#[epics_macros_rs::epics_test]
async fn requests_made_during_a_pass_are_served_in_their_order() {
    const LINKS: [&[u8]; 2] = [b"UP:A", b"UP:B"];
    for order in [[0, 1], [1, 0]] {
        let lset = Arc::new(ListedReads {
            reads: std::sync::Mutex::new(Vec::new()),
            during: std::sync::OnceLock::new(),
        });
        let db = PvDatabase::new();
        db.register_link_set("ca", lset.clone()).await;
        for name in ["HA", "HB"] {
            db.add_record(name, Box::new(AiRecord::new(-1.0)))
                .await
                .unwrap();
        }
        db.put_pv_static("HA.INP", "UP:A CP").await.unwrap();
        db.put_pv_static("HB.INP", "UP:B CP").await.unwrap();
        assert!(db.ca_link_init());
        db.initialize_link_locality().await;
        db.setup_cp_links().await;
        db.process_cp_links_on_connect().await;
        let links = ["HA", "HB"].map(|holder| Arc::new(process_of(&db, holder)));
        assert!(lset.during.set(order.map(|i| links[i].clone())).is_ok());
        let _workers = links.clone().map(|process| {
            let db = db.clone();
            db.clone()
                .spawn_cp_worker(async move { process.run_worker(|| Some(db.clone())).await })
        });
        lset.reads.lock().unwrap().clear();
        let read = |n| until(|| lset.reads.lock().unwrap().len() >= n, "the link is read");
        for (n, i) in [0, 1, 0].into_iter().enumerate() {
            links[i].request();
            read(n + 1);
        }
        read(5);
        assert_eq!(
            lset.reads.lock().unwrap()[3..],
            order.map(|i| LINKS[i].to_vec())
        );
    }
}
