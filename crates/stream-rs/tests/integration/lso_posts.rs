//! devlsoStream.c's `readData` posts against C StreamDevice's: the run of
//! `oracle/lso/run-posts.sh`, here on a bus that answers as its
//! `dev.py` does, with the monitors its camonitors take, compared with
//! `posts.log`.

use crate::common;

use std::collections::HashMap;
use std::sync::Weak;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use parking_lot::Mutex;

use epics_base_rs::server::database::db_access::DbSubscription;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::pv::MonitorEvent;
use epics_base_rs::server::recgbl::{EventMask, alarm_condition_string};
use epics_base_rs::server::record::AlarmSeverity;
use epics_base_rs::types::EpicsValue;
use stream_rs::bus::{self, Client, ReadInput, StreamBusInterface, StreamIoStatus};

/// dev.py's replies to the `@init` query, counted per record.
const REPLIES: [&str; 4] = ["v0", "v1", "v1", "v22"];

/// The bus's answers whose callback has not returned yet.
static ANSWERING: AtomicUsize = AtomicUsize::new(0);

/// dev.py on an asyn IP port: every answer comes from another thread, the
/// reply to "Q<x>" is the next of [`REPLIES`] (one bus per record, so
/// counted per x) and any other request gets none, which asyn reports once
/// ReplyTimeout is over.
struct Dev {
    client: Weak<dyn Client>,
    last: Mutex<Vec<u8>>,
    queries: Mutex<usize>,
}

impl Dev {
    fn answer(&self, f: impl FnOnce(&dyn Client) + Send + 'static) -> bool {
        let client = self.client.clone();
        ANSWERING.fetch_add(1, Ordering::SeqCst);
        std::thread::spawn(move || {
            if let Some(client) = client.upgrade() {
                f(&*client);
            }
            ANSWERING.fetch_sub(1, Ordering::SeqCst);
        });
        true
    }
}

/// Every answer the bus gave has returned, and with it the posts its
/// callback made.
async fn answered() {
    let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
    while ANSWERING.load(Ordering::SeqCst) != 0 {
        assert!(Instant::now() < deadline, "a bus answer never returned");
        epics_base_rs::runtime::task::sleep(Duration::from_millis(5)).await;
    }
}

impl StreamBusInterface for Dev {
    fn lock_request(&self, _: u64) -> bool {
        self.answer(|c| c.lock_callback(StreamIoStatus::StreamIoSuccess))
    }
    fn unlock(&self) -> bool {
        true
    }
    fn write_request(&self, output: &[u8], _: u64) -> bool {
        *self.last.lock() = output.to_vec();
        self.answer(|c| c.write_callback(StreamIoStatus::StreamIoSuccess))
    }
    fn read_request(&self, _: u64, _: u64, _: isize, _: bool) -> bool {
        if !self.last.lock().starts_with(b"Q") {
            return self.answer(|c| {
                c.read_callback(StreamIoStatus::StreamIoNoReply, ReadInput::Bytes(b""));
            });
        }
        // one reply per query
        self.last.lock().clear();
        let mut n = self.queries.lock();
        let reply = format!("{}\r\n", REPLIES[(*n).min(REPLIES.len() - 1)]);
        *n += 1;
        self.answer(move |c| {
            c.read_callback(
                StreamIoStatus::StreamIoEnd,
                ReadInput::Bytes(reply.as_bytes()),
            );
        })
    }
}

fn dev(
    client: Weak<dyn Client>,
    busname: &str,
    _: i32,
    _: &str,
) -> Option<Box<dyn StreamBusInterface>> {
    (busname == "P").then(|| {
        Box::new(Dev {
            client,
            last: Mutex::new(Vec::new()),
            queries: Mutex::new(0),
        }) as _
    })
}

fn oracle_dir() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/oracle/lso")
}

/// A camonitor line's `value stat sevr`: the alarm columns empty for none.
/// `elements` shows VAL's LEN elements as camonitor shows `VAL$` without
/// `-S`: the count, then each.
fn shown(elements: bool, e: &MonitorEvent) -> String {
    let value = match e.value().as_value() {
        Some(EpicsValue::CharArray(v)) if elements => std::iter::once(v.len())
            .chain(v.iter().map(|&b| b as usize))
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(" "),
        Some(EpicsValue::CharArray(v)) => {
            let v = &v[..v.iter().position(|&b| b == 0).unwrap_or(v.len())];
            String::from_utf8_lossy(v).into_owned()
        }
        Some(v) => v.to_f64().unwrap().to_string(),
        None => panic!("an event with no value"),
    };
    match e.sevr() {
        0 => format!("{value}  "),
        s => format!(
            "{value} {} {}",
            alarm_condition_string(e.stat()),
            ["NO_ALARM", "MINOR", "MAJOR", "INVALID"][s as usize]
        ),
    }
}

async fn run() -> Vec<String> {
    bus::register_stream_bus_interface("Dev", dev);
    common::setup();
    // SAFETY: under nextest, the repo's runner, each test runs in its own
    // process, and this is set before any of its threads reads it.
    unsafe { std::env::set_var("STREAM_PROTOCOL_PATH", oracle_dir()) };

    let db_text = r#"
record(lso, "a") { field(DTYP, "stream") field(OUT, "@posts.proto p(a) P") }
record(lso, "b") { field(DTYP, "stream") field(OUT, "@posts.proto p(b) P") field(MPST, "Always") field(APST, "Always") }
record(lso, "c") { field(DTYP, "stream") field(OUT, "@posts.proto p(c) P") field(MPST, "Always") }
record(lso, "d") { field(DTYP, "stream") field(OUT, "@posts.proto q(d) P") }
record(lso, "e") { field(DTYP, "stream") field(OUT, "@posts.proto f(e) P") field(DOL, {const:'hello'}) }
"#;
    let ioc = stream_rs::dev::register(IocBuilder::new())
        .db_string(db_text, &HashMap::new())
        .unwrap()
        .build_ioc()
        .await
        .unwrap();
    let db = ioc.database().clone();
    assert!(ioc.run().await);

    let watched = [
        (
            "v",
            EventMask::VALUE,
            &[
                "a", "b", "c", "d", "a.SEVR", "b.SEVR", "c.SEVR", "a.STAT", "b.STAT", "c.STAT",
                "a.LEN", "b.LEN", "c.LEN", "d.LEN",
            ][..],
        ),
        ("l", EventMask::LOG, &["a", "b", "c", "d"][..]),
        ("a", EventMask::ALARM, &["a", "b", "c", "d"][..]),
        ("c", EventMask::VALUE | EventMask::ALARM, &["e"][..]),
    ];
    let mut subs = Vec::new();
    for (m, mask, pvs) in watched {
        for pv in pvs {
            let mut sub = DbSubscription::subscribe_with_mask(&db, pv, 0, mask.bits())
                .await
                .unwrap();
            // the connect event
            while sub.try_recv_event().is_ok() {}
            subs.push((m, *pv, sub));
        }
    }

    // A string event's value is read as it is taken (`dbfl_type_ref`), so
    // each step's events are taken before the next step changes VAL.
    let mut got = Vec::new();
    let mut take = |subs: &mut Vec<(&str, &str, DbSubscription)>| {
        for (m, pv, sub) in subs {
            while let Ok(e) = sub.try_recv_event() {
                got.push(format!("{m} {pv} {}", shown(*m == "c", &e)));
            }
        }
    };
    for r in ["a", "b", "c", "d", "e"] {
        db.put_record_field_from_ca_no_notify(r, "PROC", EpicsValue::Long(1))
            .await
            .unwrap();
    }
    // each fails INVALID: no reply, or one its format rejects
    for r in ["a", "b", "c", "d", "e"] {
        common::cycle_ended(&db, r, |r| r.common.sevr == AlarmSeverity::Invalid).await;
    }
    take(&mut subs);
    for _ in 0..3 {
        assert_eq!(epics_base_rs::server::ioc_app::ioc_pause(), 0);
        // The @init runs' posts come before the bus's answers return; C
        // makes them before iocRun returns, here they can follow it.
        assert_eq!(epics_base_rs::server::ioc_app::ioc_run(), 0);
        answered().await;
        take(&mut subs);
    }

    got.sort_by(|x, y| {
        let key = |s: &String| s.splitn(3, ' ').take(2).collect::<Vec<_>>().join(" ");
        key(x).cmp(&key(y))
    });
    got
}

#[test]
fn readdata_posts_as_c_does() {
    let got = epics_base_rs::runtime::task::test_block_on(run());
    let want: Vec<String> = std::fs::read_to_string(oracle_dir().join("posts.log"))
        .unwrap()
        .lines()
        .map(str::to_string)
        .collect();
    assert_eq!(got, want);
}
