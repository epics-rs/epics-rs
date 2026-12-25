//! `Snapshot::place`: the reads and posts of a record or PV are numbered in
//! the order they are made, so that an in-process client can tell which of
//! two values is the newer when they reach it on different threads.

use std::collections::HashMap;
use std::num::NonZeroU64;
use std::sync::mpsc::{self, Receiver};
use std::sync::{Arc, Mutex};

use epics_base_rs::server::database::filters::sync::db_state_registry;
use epics_base_rs::server::database::{InProcessChannel, PvDatabase};
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::recgbl::EventMask;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DBR_TIME_DOUBLE, DBR_TIME_STRING, EpicsValue};
use fact_budget::FACT_BUDGET;

const DB: &str = r#"
record(ao, "A") { field(PREC, "1") }
record(waveform, "W") { field(FTVL, "DOUBLE") field(NELM, "3") }
"#;

struct Client {
    channel: InProcessChannel,
    /// An event's value is read by now, and its callback waits for `hold`.
    delivered: Receiver<()>,
    events: Receiver<Snapshot>,
    hold: Arc<Mutex<()>>,
    _alive: Box<dyn std::any::Any>,
}

/// A number read here, and where it stands.
type Numbered = (f64, NonZeroU64);

impl Client {
    fn of(db: &PvDatabase, name: &str, dbr_type: u16) -> Client {
        let context = db.ca_client();
        let channel = context.create_in_process(name).unwrap();
        let (delivers, delivered) = mpsc::channel();
        let (tx, events) = mpsc::channel();
        let hold = Arc::new(Mutex::new(()));
        let held = hold.clone();
        let sub = channel
            .subscribe(dbr_type, 1, EventMask::VALUE.bits(), move |event| {
                let _ = delivers.send(());
                let _held = held.lock().unwrap();
                let _ = tx.send(event.unwrap());
            })
            .unwrap();
        Client {
            channel,
            delivered,
            events,
            hold,
            _alive: Box::new((sub, context)),
        }
    }

    fn read(&self) -> Numbered {
        numbered(self.channel.get(DBR_TIME_DOUBLE, 1).unwrap())
    }

    fn event(&self) -> Numbered {
        self.delivered.recv_timeout(FACT_BUDGET).expect("no event");
        numbered(self.events.recv_timeout(FACT_BUDGET).unwrap())
    }

    fn put(&self, value: f64) {
        let channel = &self.channel;
        let put = || channel.put(EpicsValue::Double(value));
        std::thread::scope(|s| s.spawn(put).join().unwrap()).unwrap();
    }

    /// The event of a put of `value` that is still queued, its value not
    /// read, when the client reads, and that read.
    fn event_behind_a_read(&self, value: f64) -> [Numbered; 2] {
        let held = self.hold.lock().unwrap();
        self.put(value - 0.5);
        self.delivered.recv_timeout(FACT_BUDGET).expect("no event");
        self.put(value);
        let read = self.read();
        drop(held);
        self.events.recv_timeout(FACT_BUDGET).unwrap();
        [self.event(), read]
    }
}

fn numbered(value: Snapshot) -> Numbered {
    let place = value.place().expect("a value read here");
    let number = match &value.value {
        EpicsValue::String(text) => text.to_string().parse().unwrap(),
        value => value.to_f64().unwrap(),
    };
    (number, place)
}

async fn ioc() -> Arc<PvDatabase> {
    let ioc = IocBuilder::new().db_string(DB, &HashMap::new()).unwrap();
    let db = ioc.build().await.unwrap().0;
    db.add_pv("P", EpicsValue::Double(0.0)).await.unwrap();
    db
}

/// An event has the number of its post, not of its delivery, one whose text
/// needs the record's PREC read at delivery included.
#[epics_macros_rs::epics_test]
async fn an_event_has_the_number_of_its_post() {
    let db = ioc().await;
    for (name, dbr_type) in [
        ("A", DBR_TIME_DOUBLE),
        ("A", DBR_TIME_STRING),
        (r#"A.{"arr":{}}"#, DBR_TIME_DOUBLE),
        ("P", DBR_TIME_DOUBLE),
    ] {
        let client = Client::of(&db, name, dbr_type);
        let mut last = client.event().1;
        for value in [1.0, 2.0, 3.0] {
            let [event, read] = client.event_behind_a_read(value);
            assert_eq!((event.0, read.0), (value, value), "{name}");
            assert!(last < event.1, "{name}: the event of {value}");
            assert!(event.1 < read.1, "{name}: the read of {value}");
            last = read.1;
        }
    }
}

/// An array's event holds no value until it is delivered, and has the
/// number of the read made then.
#[epics_macros_rs::epics_test]
async fn an_event_read_at_delivery_has_the_number_of_that_read() {
    let db = ioc().await;
    let client = Client::of(&db, "W", DBR_TIME_DOUBLE);
    client.event();
    for value in [1.0, 2.0, 3.0] {
        let [event, read] = client.event_behind_a_read(value);
        assert_eq!(read.0, value);
        assert!(read.1 < event.1);
        assert!(event.1 < client.read().1);
    }
}

/// A snapshot read from another PV is numbered as a post of this one.
#[epics_macros_rs::epics_test]
async fn a_posted_snapshot_loses_the_number_it_was_read_with() {
    let db = ioc().await;
    db.add_pv("Q", EpicsValue::Double(1.0)).await.unwrap();
    let source = db.find_pv("Q").unwrap();
    let mut read = source.snapshot();
    for _ in 0..100 {
        read = source.snapshot();
    }
    let client = Client::of(&db, "P", DBR_TIME_DOUBLE);
    client.event();
    let posted = db.find_pv("P").unwrap();
    posted.set_snapshot(read).unwrap();
    let event = client.event();
    assert_eq!(event.0, 1.0);
    assert!(event.1 < client.read().1);
}

/// `sync`'s `last` posts at the end of the state the event it kept, which
/// is then the channel's newest.
#[epics_macros_rs::epics_test]
async fn an_event_a_filter_kept_counts_when_it_is_posted() {
    let db = ioc().await;
    let state = "local_ca_client_values_are_numbered";
    db_state_registry().set(state, true);
    let name = format!(r#"A.{{"sync":{{"m":"last","s":"{state}"}}}}"#);
    let client = Client::of(&db, &name, DBR_TIME_DOUBLE);
    client.put(1.0);
    let read = client.read();
    db_state_registry().set(state, false);
    client.put(2.0);
    let event = client.event();
    assert_eq!(event.0, 1.0);
    assert!(read.1 < event.1);
}
