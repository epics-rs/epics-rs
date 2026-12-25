//! `dbContext::callStateNotify` (`dbContext.cpp:144-192`): an event whose
//! `dbChannel_get` fails reaches its subscription as `ECA_GETFAIL`, and the
//! next that converts as a value. One the channel's filters drop is not even
//! queued (`db_post_events`, `dbEvent.c:898-902`).

use std::collections::HashMap;
use std::sync::Arc;

use epics_base_rs::error::{CaError, CaResult, eca::ECA_GETFAIL};
use epics_base_rs::runtime::sync::mpsc;
use epics_base_rs::runtime::task::timeout;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, EpicsValue};

const DB: &str = r#"
record(stringin, "S") { field(VAL, "abc") }
record(ao, "A") {}
"#;

type Events = mpsc::UnboundedReceiver<Result<f64, u32>>;

/// `name` monitored as a DOUBLE scalar over each kind of in-process channel.
async fn monitored(db: &PvDatabase, name: &str) -> ([Events; 2], impl Sized) {
    let sent = || {
        let (tx, rx) = mpsc::unbounded_channel();
        let callback = move |event: CaResult<Snapshot>| {
            let _ = tx.send(match event {
                Ok(snapshot) => Ok(snapshot.value.to_f64().unwrap()),
                Err(CaError::ServerError(status)) => Err(status),
                Err(e) => panic!("{e}"),
            });
        };
        (callback, rx)
    };
    let mask = (EventMask::VALUE | EventMask::ALARM).bits();
    let context = db.ca_client();
    let ch = context.create_channel(name).await.unwrap();
    let (callback, client) = sent();
    let client_sub = ch.subscribe(DBR_TIME_DOUBLE, 1, mask, Box::new(callback));
    let client_sub = client_sub.await.unwrap();
    let ch = context.create_in_process(name).unwrap();
    let (callback, in_process) = sent();
    let sub = ch.subscribe(DBR_TIME_DOUBLE, 1, mask, callback).unwrap();
    ([client, in_process], (client_sub, sub, context))
}

async fn next(events: &mut Events) -> Result<f64, u32> {
    let event = timeout(fact_budget::FACT_BUDGET, events.recv()).await;
    event.expect("no event").unwrap()
}

async fn put(db: &PvDatabase, name: &str, value: EpicsValue) {
    let put = db.put_record_field_from_ca_no_notify(name, "VAL", value);
    put.await.unwrap();
}

async fn ioc() -> Arc<PvDatabase> {
    let ioc = IocBuilder::new().db_string(DB, &HashMap::new()).unwrap();
    ioc.build().await.unwrap().0
}

#[epics_macros_rs::epics_test]
async fn an_event_that_does_not_convert_is_a_failed_get() {
    let db = ioc().await;
    let (mut events, _subs) = monitored(&db, "S").await;
    for (n, events) in events.iter_mut().enumerate() {
        assert_eq!(next(events).await, Err(ECA_GETFAIL), "the first of {n}");
    }
    // A string is read at delivery, so a put waits until both had the last.
    for (text, event) in [("5.5", Ok(5.5)), ("x", Err(ECA_GETFAIL)), ("6", Ok(6.0))] {
        put(&db, "S", EpicsValue::String(text.into())).await;
        for (n, events) in events.iter_mut().enumerate() {
            assert_eq!(next(events).await, event, "{text} to {n}");
        }
    }
}

#[epics_macros_rs::epics_test]
async fn an_event_the_filters_drop_is_none() {
    let db = ioc().await;
    let (events, _subs) = monitored(&db, r#"A.{"dbnd":{"abs":2}}"#).await;
    for value in [5.0, 6.0, 9.0] {
        put(&db, "A", EpicsValue::Double(value)).await;
    }
    for mut events in events {
        for value in [0.0, 5.0, 9.0] {
            assert_eq!(next(&mut events).await, Ok(value));
        }
    }
}
