//! femto with some of its records in another IOC, on either backend.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::mpsc;
use std::time::Duration;

use epics_base_rs::runtime::task::{self, Instant, Reactor, deadline_from_now, sleep};
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::ServerInitArgs;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::calink::calink_link_set_install;
use epics_ca_rs::server::{RsrvServing, rsrv_init};
use epics_seq_rs::{SeqThreadId, seq, seq_current_state};
use fact_budget::FACT_BUDGET;
use named_port::HeldPort;
use std_rs::snl::femto::femto;

const INDEX: &str = "T:gainidx";
const BITS: [&str; 4] = ["T:b0", "T:b1", "T:b2", "T:bx"];

/// The port of the other IOC in the re-run the calling test works in.
fn rerun() -> Option<u16> {
    named_port::rerun_holding_ports([HeldPort::tcp_and_udp], own_process::ca_search)
        .map(|[port]| port)
}

/// The record of the index at `idx`.
fn index(idx: u16) -> String {
    format!("record(mbbo, \"{INDEX}\") {{ field(VAL, \"{idx}\") }}\n")
}

/// The records of the four bits at the pattern of `idx`.
fn bits(idx: i32) -> String {
    let bit = |(n, name)| {
        format!(
            "record(longout, \"{name}\") {{ field(VAL, \"{}\") }}\n",
            idx >> n & 1
        )
    };
    BITS.iter().enumerate().map(bit).collect()
}

async fn load(records: &str) -> Arc<PvDatabase> {
    let reactor = Reactor::current().unwrap();
    let (db, _) = IocBuilder::new()
        .register_link_type("ca", move |db| calink_link_set_install(db, reactor))
        .db_string(records, &HashMap::new())
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db.mark_pini_done();
    db
}

async fn serve(port: u16, db: &Arc<PvDatabase>) -> RsrvServing {
    let ports = ServerInitArgs {
        port,
        tcp_port: None,
    };
    let sockets = rsrv_init(ports).await.expect("the other IOC's ports");
    RsrvServing::start(db.clone(), sockets, None, None)
        .await
        .expect("the other IOC's CA server")
}

/// femto's own IOC: `records` and those that are always there.
async fn start(records: &str) -> (Arc<PvDatabase>, SeqThreadId) {
    let own = "record(ao, \"T:gain\") {}\nrecord(mbbo, \"T:debug\") {}\n";
    let here = load(&format!("{own}{records}")).await;
    let macros = "P=T:,H=,F=,G1=T:b0,G2=T:b1,G3=T:b2,NO=T:bx";
    let task = seq(&femto, macros, 0, &here).expect("femto starts");
    (here, task)
}

fn number(db: &PvDatabase, name: &str) -> f64 {
    db.get_pv(name).unwrap().to_f64().unwrap()
}

/// An operator's put of the index.
async fn ask(db: &PvDatabase, idx: u16) {
    db.put_record_field_from_ca_no_notify(INDEX, "VAL", EpicsValue::Enum(idx))
        .await
        .unwrap();
}

/// The index the bits stand at.
fn bits_of(db: &PvDatabase) -> i32 {
    let bit = |(n, name): (usize, &&str)| (number(db, name) as i32) << n;
    BITS.iter().enumerate().map(bit).sum()
}

async fn eventually(what: &str, mut probe: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !probe() {
        assert!(Instant::now() < deadline, "not in time: {what}");
        sleep(Duration::from_millis(10)).await;
    }
}

/// A record locked until this is released, so that a get or a put of it
/// waits.
struct Held(mpsc::Sender<()>, std::thread::JoinHandle<()>);

impl Held {
    fn of(db: &Arc<PvDatabase>, record: &'static str) -> Held {
        let db = db.clone();
        let (lock, is_locked) = mpsc::channel();
        let (release, released) = mpsc::channel();
        let holder = std::thread::spawn(move || {
            let _held = db.lock_record(record);
            lock.send(()).unwrap();
            released.recv().unwrap();
        });
        is_locked.recv().unwrap();
        Held(release, holder)
    }

    fn release(self) {
        self.0.send(()).unwrap();
        self.1.join().unwrap();
    }
}

/// Runs `body` where a record that is held blocks only the thread that waits
/// for it.
fn on_threads(body: impl Future<Output = ()>) {
    #[cfg(tokio_backend)]
    {
        let runtime = task::ioc_runtime_builder()
            .worker_threads(8)
            .build()
            .unwrap();
        // The worker that waits for a held record may be the one that ran the
        // timers. A spawn from outside wakes another, which runs them on.
        let handle = runtime.handle().clone();
        let (ended, has_ended) = mpsc::channel::<()>();
        std::thread::spawn(move || {
            let tick = Duration::from_millis(50);
            while has_ended.recv_timeout(tick) == Err(mpsc::RecvTimeoutError::Timeout) {
                handle.spawn(async {});
            }
        });
        let _ended = ended;
        runtime.block_on(body);
    }
    #[cfg(not(tokio_backend))]
    task::test_block_on(body);
}

/// C reads the record once for a request it has heard of, and drops the
/// request when that read is not answered within its 10 s.
#[test]
fn a_request_whose_record_answers_late_is_served() {
    let Some(port) = rerun() else {
        return;
    };
    on_threads(async {
        let there = load(&index(8)).await;
        let _serving = serve(port, &there).await;
        let (here, task) = start(&bits(8)).await;
        eventually("femto at index 8", || {
            number(&here, "T:gain") == 1e3 && seq_current_state(task) == Some("idle")
        })
        .await;
        // not-a-wait: past the first event of the index, which asks for what stands
        sleep(Duration::from_secs(1)).await;

        let serving = Held::of(&here, "T:gain");
        ask(&there, 3).await;
        eventually("the bits at 3", || bits_of(&here) == 3).await;
        ask(&there, 5).await;
        // not-a-wait: the event is on its way while femto waits for its put of gain
        sleep(Duration::from_secs(1)).await;
        let index = Held::of(&there, INDEX);
        serving.release();
        // not-a-wait: longer than a get of the program waits
        sleep(Duration::from_secs(12)).await;
        index.release();
        eventually("the bits at 5", || bits_of(&here) == 5).await;
        eventually("gain at 5", || number(&here, "T:gain") == 1e10).await;
        assert_eq!(number(&there, INDEX), 5.0);
    });
}
