//! A put waits for record locks, so it may block its thread. It completes on
//! whichever thread of a runtime awaits it: a worker, the thread in `block_on`
//! (what `#[tokio::main]` runs `main` on), that thread inside a `LocalSet`, and
//! the only thread of a current-thread runtime.

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::record::Record;
use epics_base_rs::types::EpicsValue;
use tokio::runtime::{Builder, Runtime};
use tokio::task::{LocalSet, spawn_local};

/// A subroutine that waits for async work, as a driver's may.
fn waits(rec: &mut dyn Record) -> CaResult<i64> {
    let waited = block_on_sync(async { tokio::task::yield_now().await }).is_ok();
    rec.put_field("VAL", EpicsValue::Double(f64::from(waited)))?;
    Ok(0)
}

fn db(rt: &Runtime) -> Arc<PvDatabase> {
    let build = IocBuilder::new()
        .register_subroutine("waits", waits)
        .db_string(
            "record(ao, \"X\") {}\n\
             record(sub, \"W\") { field(SNAM, \"waits\") }\n",
            &HashMap::new(),
        )
        .unwrap()
        .build();
    rt.block_on(build).unwrap().0
}

/// Put `value` with `dbPut` to one field and `dbPutField` to another.
async fn put(db: Arc<PvDatabase>, value: f64) {
    let value = EpicsValue::Double(value);
    db.put_pv("X.HOPR", value.clone()).await.unwrap();
    db.put_record_field_from_ca("X", "VAL", value)
        .await
        .unwrap();
}

fn read(db: &PvDatabase) -> [Option<f64>; 2] {
    ["X.HOPR", "X.VAL"].map(|field| db.get_pv(field).unwrap().to_f64())
}

#[test]
fn a_put_completes_on_each() {
    let multi = Runtime::new().unwrap();
    let db = db(&multi);
    let put = |value| put(db.clone(), value);

    multi.block_on(put(1.0));
    assert_eq!(read(&db), [Some(1.0); 2], "in block_on");
    multi.block_on(async { tokio::spawn(put(2.0)).await.unwrap() });
    assert_eq!(read(&db), [Some(2.0); 2], "on a worker");
    LocalSet::new().block_on(&multi, put(3.0));
    assert_eq!(read(&db), [Some(3.0); 2], "in LocalSet::run_until");
    LocalSet::new().block_on(&multi, async { spawn_local(put(4.0)).await.unwrap() });
    assert_eq!(read(&db), [Some(4.0); 2], "in a local task");
    let one = Builder::new_current_thread().build().unwrap();
    one.block_on(put(5.0));
    assert_eq!(read(&db), [Some(5.0); 2], "on the only thread");
}

/// What a put processes may itself wait for async work, except where nothing
/// else could run it.
#[test]
fn a_put_processes_a_record_that_waits() {
    let multi = Runtime::new().unwrap();
    let db = db(&multi);
    let process = || {
        let db = db.clone();
        async move {
            db.put_record_field_from_ca("W", "PROC", EpicsValue::UChar(1))
                .await
                .unwrap();
            db.get_pv("W").unwrap().to_f64()
        }
    };

    assert_eq!(multi.block_on(process()), Some(1.0), "in block_on");
    assert_eq!(
        multi.block_on(async { tokio::spawn(process()).await.unwrap() }),
        Some(1.0),
        "on a worker"
    );
    let one = Builder::new_current_thread().build().unwrap();
    assert_eq!(one.block_on(process()), Some(0.0), "on the only thread");
}
