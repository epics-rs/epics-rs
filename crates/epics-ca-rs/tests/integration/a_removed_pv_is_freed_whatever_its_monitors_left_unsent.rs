//! **No monitor keeps a PV or record its owner removed, also when it ended
//! with an update still unsent**, by the client or the server first. No later
//! monitor is waited for: on a gateway there may be none.

use std::net::SocketAddr;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Weak};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::pv::ProcessVariable;
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_PROTO_CLEAR_CHANNEL, CA_PROTO_ECHO, CA_PROTO_EVENT_ADD, CA_PROTO_EVENTS_OFF, CaHeader,
};
use epics_ca_rs::server::stats::ServerStats;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;
use raw_ca::{
    Circuit, clear_channel_frame, connect_and_handshake, create_channel, event_add_frame,
    event_cancel_frame,
};

/// A running server's database, address and counters.
struct Served<'a> {
    db: &'a Arc<PvDatabase>,
    addr: SocketAddr,
    stats: &'a ServerStats,
}

#[derive(Clone, Copy, Debug)]
enum What {
    /// A simple PV of this many doubles.
    Pv(usize),
    Record,
}

#[derive(Clone, Copy, Debug)]
enum Ends {
    /// The client hangs up, then the PV is removed.
    HangUp,
    /// The PV is removed, then the client hangs up.
    Removal,
    /// EVENT_CANCEL from a client that stays.
    Cancel,
    /// CLEAR_CHANNEL from a client that stays.
    Clear,
}

/// The test's own view of the PV or record, which keeps nothing alive.
enum Held {
    Pv(Weak<ProcessVariable>),
    Record(Weak<epics_base_rs::server::record::RecordCell>),
}

impl Held {
    fn is_let_go(&self) -> bool {
        match self {
            Held::Pv(pv) => pv.strong_count() == 0,
            // The record table keeps every cell for the IOC's life.
            Held::Record(record) => record.strong_count() == 1,
        }
    }
}

const NAME: &str = "FREED";

fn blocking<T>(work: impl Future<Output = T>) -> T {
    block_on_sync(work).expect("no async runtime on this thread")
}

fn until(what: &str, mut done: impl FnMut() -> bool) {
    let deadline = deadline_from_now(FACT_BUDGET);
    while !done() {
        assert!(Instant::now() < deadline, "{what}");
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn value(what: What, v: f64) -> EpicsValue {
    match what {
        What::Pv(n) if n > 1 => EpicsValue::DoubleArray(vec![v; n].into()),
        _ => EpicsValue::Double(v),
    }
}

impl Served<'_> {
    fn add(&self, what: What) -> Held {
        match what {
            What::Pv(_) => {
                self.db
                    .add_simple_pv(ProcessVariable::new(NAME, value(what, 0.0)))
                    .expect("a new PV");
                Held::Pv(Arc::downgrade(&self.db.find_pv(NAME).expect("the PV")))
            }
            What::Record => {
                blocking(self.db.add_record(NAME, Box::new(AoRecord::new(0.0))))
                    .expect("a new record");
                Held::Record(Arc::downgrade(
                    &self.db.get_record(NAME).expect("the record"),
                ))
            }
        }
    }

    fn post(&self, what: What, v: f64) {
        match what {
            What::Pv(_) => self
                .db
                .find_pv(NAME)
                .expect("the PV")
                .set(value(what, v))
                .expect("a value of the PV's type"),
            What::Record => blocking(self.db.put_pv_and_post(NAME, value(what, v))).expect("put"),
        }
    }

    fn remove(&self, what: What) {
        assert!(match what {
            What::Pv(_) => blocking(self.db.remove_simple_pv(NAME)).is_some(),
            What::Record => blocking(self.db.remove_record(NAME)),
        });
    }

    /// End the monitor `client` has on channel `sid`, and the PV, as `ends`
    /// says, and wait until nothing holds it.
    fn end(&self, what: What, ends: Ends, mut client: Circuit, sid: u32, held: &Held) {
        let gone = || until("the client never left", || self.stats.peers().is_empty());
        let stays = match ends {
            Ends::HangUp => {
                drop(client);
                gone();
                self.remove(what);
                None
            }
            Ends::Removal => {
                self.remove(what);
                drop(client);
                gone();
                None
            }
            Ends::Cancel => {
                client.send(&event_cancel_frame(sid, SUB));
                client.expect_cancel_ack(SUB);
                self.remove(what);
                Some(client)
            }
            Ends::Clear => {
                client.send(&clear_channel_frame(sid, 1));
                client.expect(CA_PROTO_CLEAR_CHANNEL, "the clear's reply");
                self.remove(what);
                Some(client)
            }
        };
        until(&format!("{what:?} is held after {ends:?}"), || {
            held.is_let_go()
        });
        drop(stays);
    }
}

const SUB: u32 = 5;

fn monitor(client: &mut Circuit, what: What) -> u32 {
    let sid = create_channel(client, 1, NAME);
    let mut add = event_add_frame(sid, SUB);
    if let What::Pv(n) = what {
        add[6..8].copy_from_slice(&u16::try_from(n).unwrap().to_be_bytes());
    }
    client.send(&add);
    sid
}

/// The client has the server hold its updates back, as libca does when it
/// falls behind.
fn after_events_off(s: &Served) {
    for what in [What::Pv(1), What::Pv(8000), What::Record] {
        for ends in [Ends::HangUp, Ends::Removal, Ends::Cancel, Ends::Clear] {
            let held = s.add(what);
            let mut client = connect_and_handshake(s.addr);
            let sid = monitor(&mut client, what);
            client.expect(CA_PROTO_EVENT_ADD, "the first update");
            client.send(&CaHeader::new(CA_PROTO_EVENTS_OFF).to_bytes());
            client.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
            client.expect(CA_PROTO_ECHO, "ECHO behind EVENTS_OFF");
            s.post(what, 1.0);
            s.end(what, ends, client, sid, &held);
        }
    }
}

/// The client has stopped reading, so its updates wait for its window.
fn from_a_stalled_client(s: &Served) {
    /// Posts with no byte sent between them after which the client is full.
    const SETTLED: u32 = 50;
    let what = What::Pv(8000);
    for ends in [Ends::HangUp, Ends::Removal] {
        let held = s.add(what);
        let mut client = connect_and_handshake(s.addr);
        let sid = monitor(&mut client, what);
        let (mut sent, mut same, mut v) = (0, 0, 0.0);
        while same < SETTLED {
            v += 1.0;
            s.post(what, v);
            std::thread::sleep(Duration::from_millis(1));
            let now = s.stats.bytes_out.load(Ordering::Relaxed);
            same = if now == sent { same + 1 } else { 0 };
            sent = now;
        }
        s.end(what, ends, client, sid, &held);
    }
}

fn with_the_blocking_server(test: fn(&Served)) {
    let db = Arc::new(PvDatabase::new());
    let (server, addr, accept) = raw_ca::start_server(db.clone());
    let stats = &server.stats();
    let db = &db;
    test(&Served { db, addr, stats });
    server.shutdown();
    accept.join().unwrap();
}

// RTEMS-EXEC-MODEL-ALLOW(1): this function is not built there.
#[cfg(tokio_backend)]
fn with_the_async_server(test: fn(&Served)) {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
        .expect("a runtime");
    let db = Arc::new(PvDatabase::new());
    let server = rt
        .block_on(epics_ca_rs::server::CaServer::from_parts(
            db.clone(),
            0,
            Some(0),
            None,
            None,
        ))
        .expect("a CA server");
    let addr = SocketAddr::from(([127, 0, 0, 1], server.tcp_port()));
    let stats = &server.stats();
    rt.spawn(async move { server.run().await });
    let db = &db;
    test(&Served { db, addr, stats });
}

#[test]
fn the_blocking_server_after_events_off() {
    with_the_blocking_server(after_events_off);
}

#[test]
fn the_blocking_server_from_a_stalled_client() {
    with_the_blocking_server(from_a_stalled_client);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_after_events_off() {
    with_the_async_server(after_events_off);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_server_from_a_stalled_client() {
    with_the_async_server(from_a_stalled_client);
}
