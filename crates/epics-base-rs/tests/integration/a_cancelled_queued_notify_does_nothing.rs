//! C `dbNotifyCancel` on a request still on a restart list takes it off
//! (`dbNotify.c:400-410`): it never writes nor processes, the requests around
//! it keep their order, and a list it leaves empty holds the record for
//! nobody. A request whose restart has begun is past that, and its record is
//! given up instead (`:411-434`).

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, Mutex};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::server::database::{ClientPutStarted, ProcStack, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::*;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// The VALs `ASY`'s cycles saw.
type Seen = Arc<Mutex<Vec<i32>>>;

/// The value whose write tells the first and waits for the second.
type Hold = Mutex<Option<(i32, SyncSender<()>, Receiver<()>)>>;

/// Goes async on each pass that sees a VAL in `parks`, once per entry.
struct ParkingRecord {
    val: i32,
    parks: Vec<i32>,
    seen: Seen,
    hold: Hold,
}

static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Long, false)];

impl Record for ParkingRecord {
    fn record_type(&self) -> &'static str {
        "parking"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        self.seen.lock().unwrap().push(self.val);
        let Some(at) = self.parks.iter().position(|&v| v == self.val) else {
            return Ok(ProcessOutcome::complete());
        };
        self.parks.remove(at);
        Ok(ProcessOutcome {
            result: RecordProcessResult::AsyncPending,
            actions: Vec::new(),
            device_did_compute: false,
            status: Ok(()),
        })
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Long(self.val))
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("VAL", EpicsValue::Long(v)) => {
                if let Some((_, writing, release)) =
                    self.hold.get_mut().unwrap().take_if(|h| h.0 == v)
                {
                    writing.send(()).unwrap();
                    release.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
                }
                self.val = v;
                Ok(())
            }
            ("VAL", _) => Err(CaError::TypeMismatch("VAL".into())),
            _ => Err(CaError::FieldNotFound(name.to_string())),
        }
    }

    fn declared_fields(&self) -> &'static [FieldDesc] {
        FIELDS
    }

    fn process_passive_fields(&self) -> &'static [&'static str] {
        &["VAL"]
    }
}

/// `ASY` at VAL 5, PACT, as a device round-trip leaves it.
async fn parked(parks: &[i32], hold: Hold) -> Fixture {
    let db = IocBuilder::new()
        .db_string(
            r#"record(ai, "AI") { field(DTYP, "Async Soft Channel") }"#,
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap()
        .0;
    let seen = Seen::default();
    db.add_record(
        "ASY",
        Box::new(ParkingRecord {
            val: 5,
            parks: parks.to_vec(),
            seen: seen.clone(),
            hold,
        }),
    )
    .await
    .unwrap();
    db.put_record_field_from_ca_no_notify("AI", "INP", EpicsValue::String("ASY".into()))
        .await
        .unwrap();
    db.process_record_with_links("ASY", &mut ProcStack::new())
        .await
        .unwrap();
    assert!(db.get_record("ASY").unwrap().read().is_processing());
    Fixture { db, seen }
}

struct Fixture {
    db: Arc<PvDatabase>,
    seen: Seen,
}

impl Fixture {
    async fn put(&self, v: i32) -> ProcessCompletion {
        self.db
            .put_record_field_from_ca("ASY", "VAL", EpicsValue::Long(v))
            .await
            .expect("the put is accepted")
    }

    /// A put-notify that finds the record free: it queues behind nobody.
    async fn assert_free(&self, what: &str) {
        assert!(
            matches!(self.put(99).await, ProcessCompletion::Sync),
            "{what}: the record is free"
        );
        assert_eq!(self.seen.lock().unwrap().last(), Some(&99), "{what}");
    }

    fn seen(&self) -> Vec<i32> {
        self.seen.lock().unwrap().clone()
    }
}

/// Whoever waits for a queued request.
enum Waiter<'a> {
    Completion(epics_base_rs::runtime::sync::oneshot::Receiver<()>),
    Client(ClientPutStarted<'a>),
    /// `AI`, mid-read of its `INP` target.
    Reader,
}

#[derive(Clone, Copy, Debug)]
enum Request {
    /// `putProcessRequest`
    Put(i32),
    /// `processGetRequest` of `dbtpn`
    Process,
    /// `processRequest` with nothing to write
    Wait,
    /// `processGetRequest` of an `Async Soft Channel` input
    ProcessGet,
}

async fn queue(db: &PvDatabase, request: Request) -> Waiter<'_> {
    let completion = match request {
        Request::Put(v) => db
            .put_record_field_from_ca("ASY", "VAL", EpicsValue::Long(v))
            .await
            .unwrap(),
        Request::Process => db.process_record_with_notify("ASY").await.unwrap(),
        Request::Wait => {
            return Waiter::Client(db.start_notify_unwritten_from_client(b"ASY", "VAL").await);
        }
        Request::ProcessGet => {
            db.process_record_with_links("AI", &mut ProcStack::new())
                .await
                .unwrap();
            assert!(db.get_record("AI").unwrap().read().is_processing());
            return Waiter::Reader;
        }
    };
    Waiter::Completion(completion.into_handle().expect("queued on the PACT record"))
}

fn cancel(db: &PvDatabase, waiter: Waiter<'_>, tell: bool) {
    match waiter {
        Waiter::Completion(rx) => drop(rx),
        Waiter::Client(started) => drop(started),
        Waiter::Reader => db.cancel_async_reentry("AI"),
    }
    if tell {
        db.cancel_unanswerable_notify("ASY");
    }
}

async fn answered(db: &PvDatabase, waiter: Waiter<'_>, what: &str) {
    let answer = async {
        match waiter {
            Waiter::Completion(rx) => rx.await.expect("answered ok"),
            Waiter::Client(started) => started.settled().await.expect("answered ok"),
            Waiter::Reader => {
                let ai = db.get_record("AI").unwrap();
                while ai.read().is_processing() {
                    epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
                }
            }
        }
    };
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, answer)
        .await
        .unwrap_or_else(|_| panic!("{what}: a request still waited for is never answered"));
}

/// Every subset of one queue of every kind of request, cancelled by the
/// receiver alone (`tell` false) and with the cancel a server's teardown makes.
#[epics_macros_rs::epics_test]
async fn the_requests_left_run_in_order_and_the_cancelled_ones_never() {
    const QUEUE: [Request; 5] = [
        Request::Put(11),
        Request::Process,
        Request::Wait,
        Request::ProcessGet,
        Request::Put(12),
    ];
    for (cancelled, tell) in (0..1u32 << QUEUE.len()).flat_map(|c| [(c, false), (c, true)]) {
        let what = format!("cancelled {cancelled:05b}, tell {tell}");
        let f = parked(&[5], Hold::default()).await;
        let mut waiters = Vec::new();
        for request in QUEUE {
            waiters.push(queue(&f.db, request).await);
        }
        assert_eq!(f.seen(), [5], "{what}: a queued request does nothing yet");

        let mut left = Vec::new();
        let mut expected = vec![5];
        let mut val = 5;
        for (i, (request, waiter)) in QUEUE.into_iter().zip(waiters).enumerate() {
            if cancelled & (1 << i) != 0 {
                cancel(&f.db, waiter, tell);
                continue;
            }
            left.push(waiter);
            match request {
                Request::Put(v) => {
                    val = v;
                    expected.push(val);
                }
                Request::Process | Request::ProcessGet => expected.push(val),
                Request::Wait => {}
            }
        }

        f.db.complete_async_record("ASY").await.unwrap();
        for waiter in left {
            answered(&f.db, waiter, &what).await;
        }
        assert_eq!(f.seen(), expected, "{what}");
        f.assert_free(&what).await;
        expected.push(99);
        assert_eq!(f.seen(), expected, "{what}: nothing ran late");
    }
}

/// The cycles a cancel must not take with it: the RPRO a plain put raised
/// while the record was busy, and a later plain process.
#[epics_macros_rs::epics_test]
async fn plain_processing_outlives_the_cancelled_put() {
    let f = parked(&[5], Hold::default()).await;
    let queued = f.put(7).await;
    f.db.put_record_field_from_ca_no_notify("ASY", "VAL", EpicsValue::Long(9))
        .await
        .unwrap();
    drop(queued);
    f.db.cancel_unanswerable_notify("ASY");

    f.db.complete_async_record("ASY").await.unwrap();
    let until = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while f.seen() != [5, 9] {
        assert!(
            std::time::Instant::now() < until,
            "RPRO is owed: {:?}",
            f.seen()
        );
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(1)).await;
    }
    f.db.process_record_with_links("ASY", &mut ProcStack::new())
        .await
        .unwrap();
    assert_eq!(f.seen(), [5, 9, 9]);
    f.assert_free("after the plain cycles").await;
}

/// The other side of the pop: the client leaves while its put is being
/// replayed. The put is processing by then, so it lands, and the record its
/// unfinished cycle holds is given up to the next.
#[epics_macros_rs::epics_test]
async fn a_cancel_during_the_restart_gives_the_record_up() {
    let (writing, is_writing) = sync_channel(1);
    let (release, released) = sync_channel(1);
    let f = parked(&[5, 7], Mutex::new(Some((7, writing, released)))).await;
    let first = f.put(7).await;
    let second = f.put(8).await.into_handle().expect("queued behind it");

    f.db.complete_async_record("ASY").await.unwrap();
    is_writing.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
    drop(first);
    let db = f.db.clone();
    let cancel = std::thread::spawn(move || db.cancel_unanswerable_notify("ASY"));
    release.send(()).unwrap();
    cancel.join().unwrap();
    assert_eq!(f.seen(), [5, 7], "it had begun, so it is written");

    f.db.complete_async_record("ASY").await.unwrap();
    epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, second)
        .await
        .expect("the next put takes the record")
        .expect("and is answered ok");
    assert_eq!(f.seen(), [5, 7, 8]);
}
