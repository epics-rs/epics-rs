//! C's asynchronous subroutine sets `prec->pact` and returns: `process()`
//! leaves with no stamp, alarm, post, output or forward link
//! (`subRecord.c:150`, `aSubRecord.c:219`), and the callback that ends the
//! wait calls the routine again with `pact` set, in the pass that completes.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{CallbackPriority, sleep};
use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::{ProcStack, ProcessCallback, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::ContextSubroutineFn;
use epics_base_rs::types::EpicsValue;

/// What each call of the routine got from `pend`.
type Calls = Arc<Mutex<Vec<Option<ProcessCallback>>>>;

/// Pends on its first call; the call that ends the cycle sets `field` to 7
/// and returns `status`.
fn routine(calls: &Calls, field: &'static str, status: i64) -> ContextSubroutineFn {
    let calls = calls.clone();
    Box::new(move |rec, ctx| {
        let done = ctx.pend();
        let waits = done.is_some();
        calls.lock().unwrap().push(done);
        if waits {
            return Ok(0);
        }
        rec.put_field(field, EpicsValue::Double(7.0))?;
        Ok(status)
    })
}

async fn ioc(records: &str, calls: &Calls, field: &'static str, status: i64) -> Arc<PvDatabase> {
    let (db, _) = IocBuilder::new()
        .register_context_subroutine("later", routine(calls, field, status))
        .db_string(
            &format!(
                r#"record(ao, "T") {{}} record(calc, "F") {{ field(INPA, "F") field(CALC, "A+1") }}
{records}"#
            ),
            &HashMap::new(),
        )
        .unwrap()
        .build()
        .await
        .unwrap();
    db.ioc_init().await;
    db
}

fn num(db: &PvDatabase, pv: &str) -> f64 {
    db.get_pv(pv).unwrap().to_f64().unwrap()
}

async fn process(db: &PvDatabase, name: &str) {
    db.process_record_with_links(name, &mut ProcStack::new())
        .await
        .unwrap();
}

async fn until_done(db: &PvDatabase, name: &str) {
    let deadline = deadline_from_now(fact_budget::FACT_BUDGET);
    while num(db, &format!("{name}.PACT")) != 0.0 {
        assert!(Instant::now() < deadline, "{name} stays active");
        sleep(Duration::from_millis(2)).await;
    }
}

async fn waits_then_completes(record: &str, calls: &Calls, field: &'static str) {
    let db = ioc(record, calls, field, 0).await;
    let stamp = || db.get_record("S").unwrap().read().common.time;
    let at_init = stamp();

    process(&db, "S").await;
    assert_eq!(num(&db, "S.PACT"), 1.0);
    assert_eq!(stamp(), at_init, "no stamp before the end");
    assert_eq!((num(&db, "T"), num(&db, "F")), (0.0, 0.0));

    process(&db, "S").await;
    assert_eq!(calls.lock().unwrap().len(), 1, "an active record's process");

    let done = calls.lock().unwrap()[0].clone().unwrap();
    done.request(CallbackPriority::Low);
    until_done(&db, "S").await;
    assert_eq!(num(&db, &format!("S.{field}")), 7.0);
    assert_ne!(stamp(), at_init);
    assert_eq!(num(&db, "F"), 1.0, "the forward link runs once");
    let calls = calls.lock().unwrap();
    assert_eq!(calls.len(), 2);
    assert!(calls[1].is_none(), "the call that ends the cycle");
}

#[epics_macros_rs::epics_test]
async fn a_sub_completes_at_its_callback() {
    let calls = Calls::default();
    let record = r#"record(sub, "S") { field(SNAM, "later") field(FLNK, "F") }"#;
    waits_then_completes(record, &calls, "VAL").await;
}

#[epics_macros_rs::epics_test]
async fn an_asub_writes_its_outputs_at_its_callback() {
    let calls = Calls::default();
    let record =
        r#"record(aSub, "S") { field(SNAM, "later") field(OUTA, "T PP") field(FLNK, "F") }"#;
    waits_then_completes(record, &calls, "VALA").await;
}

/// The status is the one of the call that ends the cycle.
#[epics_macros_rs::epics_test]
async fn the_last_calls_status_raises_the_alarm() {
    let calls = Calls::default();
    let record = r#"record(sub, "S") { field(SNAM, "later") field(BRSV, "MAJOR") }"#;
    let db = ioc(record, &calls, "VAL", -1).await;
    process(&db, "S").await;
    assert_eq!(num(&db, "S.PACT"), 1.0);
    let done = calls.lock().unwrap()[0].clone().unwrap();
    done.request(CallbackPriority::Low);
    until_done(&db, "S").await;
    assert_eq!(num(&db, "S.SEVR"), 2.0);
}

/// `init_record` calls INAM's routine: no cycle is there to wait.
#[epics_macros_rs::epics_test]
async fn an_init_routine_cannot_wait() {
    let calls = Calls::default();
    let record = r#"record(sub, "S") { field(INAM, "later") }"#;
    ioc(record, &calls, "VAL", 0).await;
    let calls = calls.lock().unwrap();
    assert!(matches!(calls[..], [None]), "{} calls", calls.len());
}
