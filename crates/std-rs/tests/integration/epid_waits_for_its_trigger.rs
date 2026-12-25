//! `devEpidSoftCallback.c:116-151`: a TRIG `dbCaPutLinkCallback` takes holds
//! the record until the triggered chain is done, INP is read after that; one
//! it refuses fails the pass, and nothing comes back.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use epics_base_rs::runtime::task;
use epics_base_rs::server::database::{LinkPutOp, LinkRef, LinkSet, PutAdmission, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::PutCallback;
use epics_base_rs::server::scan::ScanOwner;
use epics_base_rs::types::EpicsValue;

/// Takes a put at once and answers it on a permit, with an error when `down`.
struct Remote {
    puts: Arc<Mutex<Vec<(f64, LinkPutOp)>>>,
    admission: PutAdmission,
    answer: Arc<tokio::sync::Semaphore>,
    down: bool,
}

#[epics_base_rs::async_trait]
impl LinkSet for Remote {
    fn is_connected(&self, _: LinkRef<'_>) -> bool {
        self.admission == PutAdmission::Connected
    }
    fn put_admission(&self, _: LinkRef<'_>) -> PutAdmission {
        self.admission
    }
    async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
        None
    }
    async fn put_value(
        &self,
        _: LinkRef<'_>,
        value: EpicsValue,
        op: LinkPutOp,
    ) -> Result<(), String> {
        self.puts
            .lock()
            .unwrap()
            .push((value.to_f64().unwrap(), op));
        self.answer.acquire().await.unwrap().forget();
        if self.down {
            return Err("disconnected".into());
        }
        Ok(())
    }
}

struct Rig {
    db: Arc<PvDatabase>,
    puts: Arc<Mutex<Vec<(f64, LinkPutOp)>>>,
    answer: Arc<tokio::sync::Semaphore>,
    _scan: ScanOwner,
}

/// The epid `E` triggers `trig` with TVAL and reads `CV`; `F` counts the
/// cycles it finishes.
async fn rig(trig: &str, admission: PutAdmission, down: bool) -> Rig {
    let trig = trig.replace('"', "\\\"");
    let db = format!(
        r#"record(ai, "CV") {{ field(VAL, "1") }}
           record(calc, "T") {{ field(CALC, "VAL+1") }}
           record(calc, "F") {{ field(CALC, "VAL+1") }}
           record(epid, "E") {{ field(DTYP, "Async Soft Channel") field(INP, "CV")
             field(TRIG, "{trig}") field(TVAL, "5") field(UDF, "0") field(FLNK, "F") }}"#
    );
    let puts = Arc::new(Mutex::new(Vec::new()));
    let answer = Arc::new(tokio::sync::Semaphore::new(0));
    let lset = Arc::new(Remote {
        puts: puts.clone(),
        admission,
        answer: answer.clone(),
        down,
    });
    let pva = lset.clone();
    let (name, factory) = std_rs::epid_record_factory();
    let (db, _scan) = crate::common::serve(
        IocBuilder::new()
            .register_record_type(name, factory)
            .register_link_type("ca", |db| async move {
                db.register_link_set("ca", lset).await;
                Vec::new()
            })
            .register_link_type("pva", |db| async move {
                db.register_link_set("pva", pva).await;
                Vec::new()
            })
            .db_string(&db, &HashMap::new())
            .unwrap(),
    )
    .await;
    Rig {
        db,
        puts,
        answer,
        _scan,
    }
}

impl Rig {
    /// `caput -c E.PROC`.
    async fn process(&self) -> Option<PutCallback> {
        self.db
            .put_record_field_from_ca("E", "PROC", EpicsValue::Char(1))
            .await
            .unwrap()
            .into_handle()
    }
    /// The same, for a pass that ends in the call. Its answer may come after:
    /// it is the low callback thread's (`dbNotify.c:470`).
    async fn process_through(&self, trig: &str) {
        let answer = self.process().await;
        assert!(!self.busy(), "{trig}: waited on");
        if let Some(answer) = answer {
            given(answer).await;
        }
    }
    fn busy(&self) -> bool {
        self.db.get_record("E").unwrap().read().is_processing()
    }
    fn number(&self, pv: &str) -> f64 {
        self.db.get_pv(pv).unwrap().to_f64().unwrap()
    }
    fn puts(&self) -> Vec<(f64, LinkPutOp)> {
        self.puts.lock().unwrap().clone()
    }
    async fn put_out(&self) {
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while self.puts().is_empty() {
            assert!(std::time::Instant::now() < deadline, "TRIG never put");
            task::yield_now().await;
        }
    }
    /// The answer of a put callback, once the trigger's is given.
    async fn answered(&self, answered: PutCallback) {
        self.answer.add_permits(8);
        given(answered).await;
    }
}

async fn given(answer: PutCallback) {
    task::timeout(fact_budget::FACT_BUDGET, answer)
        .await
        .expect("answered")
        .unwrap();
}

/// A bare name of no local record is a `CA_LINK` after `dbInitLink`
/// (`dbLink.c:76-110`).
#[epics_base_rs::epics_test]
async fn a_trig_naming_no_local_record_is_waited_on() {
    for trig in ["R:X", "R:X CA", r#"{pva:"R:X"}"#] {
        let r = rig(trig, PutAdmission::Connected, false).await;
        let mut answered = r.process().await.expect("E waits");
        r.put_out().await;
        // Another process during the wait, and what the trigger does to INP.
        r.db.process_record("E").await.unwrap();
        r.db.put_pv("CV", EpicsValue::Double(7.0)).await.unwrap();
        r.db.put_record_field_from_ca("T", "PROC", EpicsValue::Char(1))
            .await
            .unwrap();
        assert!(r.busy(), "{trig}: PACT until the trigger is done");
        assert_eq!((r.number("E.CVAL"), r.number("F")), (0.0, 0.0), "{trig}");
        assert!(answered.try_recv().is_err(), "{trig}: answered early");

        r.answered(answered).await;
        assert!(!r.busy(), "{trig}");
        assert_eq!((r.number("E.CVAL"), r.number("F")), (7.0, 1.0), "{trig}");
        assert_eq!(r.number("E.SEVR"), 0.0, "{trig}");
        assert_eq!(r.puts(), [(5.0, LinkPutOp::Async)], "{trig}: put once");
    }
}

/// libca calls a put callback of a circuit that drops, and the pass it runs
/// looks at no status (`devEpidSoftCallback.c:148`).
#[epics_base_rs::epics_test]
async fn a_trigger_lost_on_the_way_ends_the_wait() {
    for trig in ["R:X CA", r#"{pva:"R:X"}"#] {
        let r = rig(trig, PutAdmission::Connected, true).await;
        let answered = r.process().await.expect("E waits");
        r.put_out().await;
        assert!(r.busy(), "{trig}");
        r.answered(answered).await;
        assert!(!r.busy(), "{trig}");
        assert_eq!(
            (r.number("E.CVAL"), r.number("E.SEVR"), r.number("F")),
            (1.0, 0.0, 1.0),
            "{trig}"
        );
    }
}

/// `dbCaPutLinkCallback` returns -1 on a link that is down or read-only
/// (`dbCa.c:529-532`) and calls nothing back: `devEpidSoftCallback.c:138-142`
/// raise LINK/INVALID and return.
#[epics_base_rs::epics_test]
async fn a_refused_trigger_fails_the_pass_and_none_follows() {
    for trig in ["R:X", "R:X CA", r#"{pva:"R:X"}"#] {
        let r = rig(trig, PutAdmission::Refused, false).await;
        for cycle in [1.0, 2.0] {
            r.process_through(trig).await;
            r.db.sync_external_link_puts().await;
            for _ in 0..100 {
                task::yield_now().await;
            }
            assert!(!r.busy(), "{trig}");
            assert_eq!(
                (r.number("E.STAT"), r.number("E.SEVR"), r.number("E.CVAL")),
                (14.0, 3.0, 0.0),
                "{trig}: LINK/INVALID, INP not read"
            );
            assert_eq!(r.number("F"), cycle, "{trig}: one pass a cycle");
        }
        assert_eq!(r.puts(), [], "{trig}");
    }
}

/// Every other link is `dbPutLink`'s, done when it returns
/// (`devEpidSoftCallback.c:117-125`).
#[epics_base_rs::epics_test]
async fn a_local_trigger_is_done_in_its_pass() {
    for (trig, runs) in [("T.PROC", 1.0), (r#"{state:"red"}"#, 0.0), ("", 0.0)] {
        let r = rig(trig, PutAdmission::Connected, false).await;
        r.process_through(trig).await;
        assert_eq!(
            (r.number("E.CVAL"), r.number("F"), r.number("T")),
            (1.0, 1.0, runs),
            "{trig}"
        );
        assert_eq!(r.puts(), [], "{trig}");
    }
}

/// `dbNotifyCompletion` at the end of each waited cycle starts the next.
#[epics_base_rs::epics_test]
async fn put_callbacks_queued_behind_a_trigger_are_all_answered() {
    let r = rig("R:X CA", PutAdmission::Connected, false).await;
    let mut queued = Vec::new();
    for _ in 0..4 {
        queued.push(r.process().await.expect("E waits"));
    }
    for answered in queued {
        r.answered(answered).await;
    }
    assert_eq!((r.puts().len(), r.number("F")), (4, 4.0));
}
