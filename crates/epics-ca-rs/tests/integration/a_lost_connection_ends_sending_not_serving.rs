//! What a circuit has read when its client goes is still performed.
//!
//! rsrv's `cas_send_bs_msg` (`caserverio.c:46-145`) returns nothing: a failed
//! send sets `disconnect`, which `camsgtask` looks at between two receives
//! only, and `event_task` goes on completing put callbacks. Against a softIoc,
//! three put callbacks and a close in one go leave the third value.

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::task::block_on_sync;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::record::{FieldDesc, ProcessOutcome, Record, RecordProcessResult};
use epics_base_rs::server::records::ao::AoRecord;
use epics_base_rs::server::records::waveform::WaveformRecord;
use epics_base_rs::types::{DbFieldType, EpicsValue};
use epics_ca_rs::protocol::{
    CA_PROTO_EVENT_ADD, CA_PROTO_READ_NOTIFY, CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY,
};
#[cfg(tokio_backend)]
use epics_ca_rs::server::{CaServer, CaServerBuilder};
use fact_budget::FACT_BUDGET;
use raw_ca::*;

/// Monitored by the client that goes, so that a send to it fails.
const TICK: &str = "LOST:TICK";
/// Put to by a client without and one with a monitor, and by one whose puts
/// still wait when the server stops.
const QUIET: &str = "LOST:QUIET";
const WATCHED: &str = "LOST:WATCHED";
const HELD: &str = "LOST:HELD";
/// Its value is more than a send's worth.
const LARGE: &str = "LOST:LARGE";
const LARGE_COUNT: u16 = 4096;
/// The server's idle limit, at its floor.
const INACTIVITY: (&str, &str) = ("EPICS_CAS_INACTIVITY_TMO", "30");

/// Puts that take more than one read of the blocking loop, so that some wait in
/// its socket when the client is lost. Windows drops those at the reset.
const PAST_ONE_READ: usize = if cfg!(windows) { 0 } else { 512 };

static FIELDS: &[FieldDesc] = &[FieldDesc::new("VAL", DbFieldType::Double, false)];

/// Its first process ends on `complete_async_record`, so the first put
/// callback holds the ones behind it.
struct AsyncOnce {
    val: f64,
    pending: bool,
}

impl AsyncOnce {
    fn new() -> Self {
        Self {
            val: 0.0,
            pending: true,
        }
    }
}

impl Record for AsyncOnce {
    fn record_type(&self) -> &'static str {
        "asynconce_lost"
    }

    fn process(&mut self) -> CaResult<ProcessOutcome> {
        if std::mem::take(&mut self.pending) {
            Ok(ProcessOutcome {
                result: RecordProcessResult::AsyncPending,
                actions: Vec::new(),
                device_did_compute: false,
                status: Ok(()),
            })
        } else {
            Ok(ProcessOutcome::complete())
        }
    }

    fn get_field(&self, name: &str) -> Option<EpicsValue> {
        (name == "VAL").then_some(EpicsValue::Double(self.val))
    }

    fn put_field(&mut self, name: &str, value: EpicsValue) -> CaResult<()> {
        match (name, value) {
            ("VAL", EpicsValue::Double(v)) => {
                self.val = v;
                Ok(())
            }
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

fn large() -> WaveformRecord {
    WaveformRecord::new(i32::from(LARGE_COUNT), DbFieldType::Double)
}

/// Runs `scenario` against the async server; the stop does not wait for puts
/// that are still held.
// RTEMS-EXEC-MODEL-ALLOW(1): this function is not built there.
#[cfg(tokio_backend)]
fn with_the_async_loop(scenario: impl FnOnce(SocketAddr, &PvDatabase)) {
    with_the_async_loop_of(|builder| builder, scenario);
}

// RTEMS-EXEC-MODEL-ALLOW(1): this function is not built there.
#[cfg(tokio_backend)]
fn with_the_async_loop_of(
    built: impl FnOnce(CaServerBuilder) -> CaServerBuilder + Send + 'static,
    scenario: impl FnOnce(SocketAddr, &PvDatabase),
) {
    let (ready_tx, ready_rx) = mpsc::channel::<(u16, Arc<PvDatabase>)>();
    let (stop_tx, stop_rx) = mpsc::channel::<()>();
    let (done, ended) = mpsc::channel();
    thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("build runtime");
        rt.block_on(async move {
            let server = built(CaServer::builder())
                .port(0)
                .tcp_port(0)
                .record(TICK, AoRecord::new(0.0))
                .record(QUIET, AsyncOnce::new())
                .record(WATCHED, AsyncOnce::new())
                .record(HELD, AsyncOnce::new())
                .record(LARGE, large())
                .build()
                .await
                .expect("build CA server");
            ready_tx
                .send((server.tcp_port(), server.database().clone()))
                .expect("report tcp port");
            tokio::select! {
                _ = server.run() => {}
                _ = tokio::task::spawn_blocking(move || { let _ = stop_rx.recv(); }) => {}
            }
        });
        drop(rt);
        let _ = done.send(());
    });

    let (port, db) = ready_rx.recv().expect("server reports its port");
    scenario(([127, 0, 0, 1], port).into(), &db);

    let _ = stop_tx.send(());
    ended
        .recv_timeout(FACT_BUDGET)
        .expect("the stop waited for the held puts");
}

/// As [`with_the_async_loop`], against the blocking server.
fn with_the_blocking_loop(scenario: impl FnOnce(SocketAddr, &PvDatabase)) {
    let db = Arc::new(PvDatabase::new());
    let add = |name, record| {
        block_on_sync(db.add_record(name, record))
            .expect("no async runtime on this thread")
            .expect("add_record")
    };
    add(TICK, Box::new(AoRecord::new(0.0)) as Box<dyn Record>);
    for held in [QUIET, WATCHED, HELD] {
        add(held, Box::new(AsyncOnce::new()));
    }
    add(LARGE, Box::new(large()));
    let (server, addr, accept) = start_server(db.clone());
    scenario(addr, &db);

    let (done, ended) = mpsc::channel();
    thread::spawn(move || {
        server.shutdown();
        let _ = accept.join();
        let _ = done.send(());
    });
    ended
        .recv_timeout(FACT_BUDGET)
        .expect("the stop waited for the held puts");
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_serves_what_a_gone_client_sent() {
    with_the_async_loop(|addr, db| assert_a_gone_clients_requests_are_served(addr, db, 0));
}

#[test]
fn the_blocking_loop_serves_what_a_gone_client_sent() {
    with_the_blocking_loop(|addr, db| {
        assert_a_gone_clients_requests_are_served(addr, db, PAST_ONE_READ);
    });
}

// Windows drops at the reset what was not read.
#[cfg(all(unix, tokio_backend))]
#[test]
fn the_async_loop_reads_on_behind_a_send_that_fails() {
    with_the_async_loop(|addr, db| {
        assert_puts_behind_a_failed_send_are_served(|| connect_and_handshake(addr), db);
    });
}

#[cfg(unix)]
#[test]
fn the_blocking_loop_reads_on_behind_a_send_that_fails() {
    with_the_blocking_loop(|addr, db| {
        assert_puts_behind_a_failed_send_are_served(|| connect_and_handshake(addr), db);
    });
}

#[cfg(all(unix, tokio_backend, feature = "experimental-rust-tls"))]
#[test]
fn the_async_loop_reads_on_behind_a_send_that_fails_in_tls() {
    use epics_ca_rs::tls::TlsConfig;

    let cert = rcgen::generate_simple_self_signed(vec!["127.0.0.1".into()]).expect("rcgen");
    let key = rustls_pki_types::PrivatePkcs8KeyDer::from(cert.key_pair.serialize_der());
    let der = cert.cert.der().clone();
    let server = TlsConfig::server_from_pem(vec![der.clone()], key.into()).expect("server config");
    let mut roots = epics_ca_rs::tls::Roots::empty();
    roots.add(der).expect("add root");
    let TlsConfig::Client(client) = TlsConfig::client_from_roots(roots) else {
        unreachable!("a client's roots");
    };
    with_the_async_loop_of(
        |builder| builder.with_tls(server),
        |addr, db| {
            assert_puts_behind_a_failed_send_are_served(|| in_tls::Tls::connect(addr, &client), db);
        },
    );
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_gives_a_floods_place_back() {
    with_the_async_loop(assert_a_flood_gives_its_place_back);
}

#[test]
fn the_blocking_loop_gives_a_floods_place_back() {
    with_the_blocking_loop(assert_a_flood_gives_its_place_back);
}

#[cfg(tokio_backend)]
#[test]
fn the_async_loop_keeps_a_client_whose_put_is_held_past_the_cap() {
    if own_process::rerun_with_env(&[INACTIVITY]) {
        return;
    }
    with_the_async_loop(assert_a_held_put_is_not_idling);
}

#[test]
fn the_blocking_loop_keeps_a_client_whose_put_is_held_past_the_cap() {
    if own_process::rerun_with_env(&[INACTIVITY]) {
        return;
    }
    with_the_blocking_loop(assert_a_held_put_is_not_idling);
}

/// Ends before a put that is sent after this call can have waited out its
/// limit for the one before it.
fn before_a_put_gives_up() -> Instant {
    // not-a-wait: C's `blockSem` limit (`camessage.c:1712`).
    let limit = Duration::from_secs(60);
    epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET.min(limit))
}

/// The clock is read after the fact, so that nothing done at `end` counts.
fn comes_true(end: Instant, holds: impl Fn() -> bool) -> bool {
    loop {
        let holds = holds();
        if holds || Instant::now() >= end {
            return holds && Instant::now() < end;
        }
        thread::sleep(Duration::from_millis(5));
    }
}

fn is(db: &PvDatabase, pv: &str, value: f64) -> bool {
    db.get_pv(pv).unwrap() == EpicsValue::Double(value)
}

fn watchers(db: &PvDatabase) -> usize {
    let tick = db.get_record(TICK).expect("record");
    tick.read().subscriber_count("VAL")
}

/// Three put callbacks, `more` plain puts, the last one and half of another.
/// Once the first is performed the client goes.
fn send_and_go(mut c: Circuit, db: &PvDatabase, sid: u32, pv: &str, more: usize) -> Instant {
    let end = before_a_put_gives_up();
    let mut batch: Vec<u8> = (1..=3)
        .flat_map(|n| write_frame(CA_PROTO_WRITE_NOTIFY, sid, n, f64::from(n)))
        .collect();
    batch.extend(write_frame(CA_PROTO_WRITE, sid, 0, 3.0).repeat(more));
    batch.extend(write_frame(CA_PROTO_WRITE, sid, 0, 4.0));
    let half = write_frame(CA_PROTO_WRITE, sid, 0, 5.0);
    batch.extend(&half[..half.len() / 2]);
    c.send(&batch);
    assert!(comes_true(end, || is(db, pv, 1.0)), "{pv}: the first put");
    end
}

fn assert_a_gone_clients_requests_are_served(addr: SocketAddr, db: &PvDatabase, more: usize) {
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, QUIET);
    let end = send_and_go(c, db, sid, QUIET, more);
    block_on_sync(db.complete_async_record(QUIET))
        .expect("no async runtime on this thread")
        .expect("the first put was pending");
    assert!(comes_true(end, || is(db, QUIET, 4.0)), "without a monitor");

    for (pv, completes) in [(WATCHED, true), (HELD, false)] {
        let mut c = connect_and_handshake(addr);
        let tick = create_channel(&mut c, 1, TICK);
        c.send(&event_add_frame(tick, 1));
        c.expect(CA_PROTO_EVENT_ADD, "the monitor's first value");
        let sid = create_channel(&mut c, 2, pv);
        let end = send_and_go(c, db, sid, pv, more);

        // Updates nobody takes, and a client beside the one that went.
        let mut other = connect_and_handshake(addr);
        let sid = create_channel(&mut other, 1, TICK);
        for n in 1..=8 {
            other.send(&write_frame(CA_PROTO_WRITE_NOTIFY, sid, n, f64::from(n)));
            other.expect(CA_PROTO_WRITE_NOTIFY, "another client's put");
            other.send(&read_notify_frame(sid, n));
            other.expect(CA_PROTO_READ_NOTIFY, "another client's get");
        }
        if completes {
            block_on_sync(db.complete_async_record(pv))
                .expect("no async runtime on this thread")
                .expect("the first put was pending");
            assert!(comes_true(end, || is(db, pv, 4.0)), "with a monitor");
            assert!(comes_true(end, || watchers(db) == 0), "the circuit's end");
            assert!(is(db, pv, 4.0), "half a request is thrown away");
        }
    }
}

/// How a client goes.
#[cfg(unix)]
#[derive(Clone, Copy, Debug)]
enum Goes {
    Reset,
    /// Closes with answers left unread.
    Unread,
    /// Closes with every answer taken; the ones to come find it gone.
    Closed,
}

/// A client's end of a circuit, plain or in TLS.
#[cfg(unix)]
trait Client {
    fn send(&mut self, frames: &[u8]);
    fn channel(&mut self, cid: u32, pv: &str) -> u32;
    fn first_update(&mut self);
    fn socket(&self) -> &TcpStream;
}

#[cfg(unix)]
impl Client for Circuit {
    fn send(&mut self, frames: &[u8]) {
        Circuit::send(self, frames);
    }

    fn channel(&mut self, cid: u32, pv: &str) -> u32 {
        create_channel(self, cid, pv)
    }

    fn first_update(&mut self) {
        self.expect(CA_PROTO_EVENT_ADD, "the monitor's first value");
    }

    fn socket(&self) -> &TcpStream {
        self.stream()
    }
}

#[cfg(all(unix, tokio_backend, feature = "experimental-rust-tls"))]
mod in_tls {
    use super::*;
    use epics_ca_rs::protocol::{
        CA_MINOR_VERSION, CA_PROTO_CREATE_CHAN, CA_PROTO_VERSION, CaHeader,
    };
    use tokio_rustls::rustls::{ClientConfig, ClientConnection, StreamOwned};

    pub(super) struct Tls(StreamOwned<ClientConnection, TcpStream>);

    impl Tls {
        pub(super) fn connect(addr: SocketAddr, config: &Arc<ClientConfig>) -> Self {
            let sock = TcpStream::connect(addr).expect("connect");
            sock.set_read_timeout(Some(FACT_BUDGET)).expect("timeout");
            // What Nagle held back would go with the reset.
            sock.set_nodelay(true).expect("nodelay");
            let name = addr.ip().into();
            let session = ClientConnection::new(config.clone(), name).expect("session");
            let mut c = Self(StreamOwned::new(session, sock));
            let mut version = CaHeader::new(CA_PROTO_VERSION);
            version.count = CA_MINOR_VERSION;
            c.send(&version.to_bytes());
            c
        }

        fn expect(&mut self, cmmd: u16) -> CaHeader {
            loop {
                let mut head = [0; CaHeader::SIZE];
                self.0.read_exact(&mut head).expect("a header");
                let (hdr, _) = CaHeader::from_bytes_extended(&head).expect("header parses");
                let mut payload = vec![0; hdr.actual_postsize()];
                self.0.read_exact(&mut payload).expect("its payload");
                if hdr.cmmd == cmmd {
                    return hdr;
                }
            }
        }
    }

    impl Client for Tls {
        fn send(&mut self, frames: &[u8]) {
            self.0.write_all(frames).expect("write");
            self.0.flush().expect("flush");
        }

        fn channel(&mut self, cid: u32, pv: &str) -> u32 {
            self.send(&create_chan_frame(cid, pv));
            self.expect(CA_PROTO_CREATE_CHAN).available
        }

        fn first_update(&mut self) {
            self.expect(CA_PROTO_EVENT_ADD);
        }

        fn socket(&self) -> &TcpStream {
            &self.0.sock
        }
    }
}

/// The last request of a read is a get, whose answer finds the client gone, and
/// requests behind it are still in the socket. A held record keeps the loop off
/// the socket until all of it has come.
#[cfg(unix)]
fn assert_puts_behind_a_failed_send_are_served<C: Client>(
    connect: impl Fn() -> C,
    db: &PvDatabase,
) {
    let mut last = 0.0;
    for goes in [Goes::Reset, Goes::Unread, Goes::Closed] {
        for count in [1, LARGE_COUNT] {
            last += 1.0;
            let mut c = connect();
            let tick = c.channel(1, TICK);
            c.send(&event_add_frame(tick, 1));
            c.first_update();
            let large = c.channel(2, LARGE);
            let quiet = c.channel(3, QUIET);
            let put = |value| write_frame(CA_PROTO_WRITE, quiet, 0, value);
            let get = |count: u16| {
                let mut frame = read_notify_frame(large, 1);
                frame[6..8].copy_from_slice(&count.to_be_bytes());
                frame
            };
            if let Goes::Unread = goes {
                c.send(&write_frame(CA_PROTO_WRITE, tick, 0, last));
                c.socket().peek(&mut [0]).expect("an update");
            }

            let held = db.get_record(LARGE).expect("record");
            let held = held.write();
            c.send(&[put(-last), write_frame(CA_PROTO_WRITE, large, 0, 0.0)].concat());
            let end = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            assert!(comes_true(end, || is(db, QUIET, -last)), "the first read");

            let one_read = [get(1), put(0.0).repeat(340), get(count)].concat();
            assert_eq!(one_read.len(), 8192);
            let behind = [put(0.0), get(1)].concat().repeat(PAST_ONE_READ);
            c.send(&[one_read, behind, put(last)].concat());
            if let Goes::Reset = goes {
                epics_libcom_rs::runtime::socket::set_linger(c.socket(), Some(Duration::ZERO))
                    .expect("set linger");
            }
            drop(c);
            drop(held);
            let served = comes_true(end, || is(db, QUIET, last));
            assert!(served, "{goes:?}, {count} asked for");
            assert!(comes_true(end, || watchers(db) == 0), "the circuit's end");
        }
    }
}

/// A client that asks without taking an answer, until a write of it blocks.
fn assert_a_flood_gives_its_place_back(addr: SocketAddr, db: &PvDatabase) {
    let before = watchers(db);
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, TICK);
    c.send(&event_add_frame(sid, 1));
    c.expect(CA_PROTO_EVENT_ADD, "the monitor's first value");
    let flood: Vec<u8> = (0..4096).flat_map(|n| read_notify_frame(sid, n)).collect();
    // not-a-wait: how long the write blocks before the client leaves.
    let blocked = Some(Duration::from_millis(200));
    c.stream()
        .set_write_timeout(blocked)
        .expect("set write timeout");
    while c.stream().write_all(&flood).is_ok() {}
    drop(c);
    let end = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    assert!(
        comes_true(end, || watchers(db) <= before),
        "the flood's circuit"
    );
}

/// The circuit that opens last is closed for idling, so the limit has passed
/// for the one whose second put callback waits.
fn assert_a_held_put_is_not_idling(addr: SocketAddr, db: &PvDatabase) {
    let mut c = connect_and_handshake(addr);
    let sid = create_channel(&mut c, 1, QUIET);
    let puts = [1, 2].map(|n| write_frame(CA_PROTO_WRITE_NOTIFY, sid, n, f64::from(n)));
    c.send(&puts.concat());
    let end = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
    assert!(comes_true(end, || is(db, QUIET, 1.0)), "the first put");

    let mut silent = TcpStream::connect(addr).expect("connect the silent circuit");
    silent
        .set_read_timeout(Some(FACT_BUDGET))
        .expect("read timeout");
    silent
        .read_to_end(&mut Vec::new())
        .expect("the silent circuit is closed for idling");
    block_on_sync(db.complete_async_record(QUIET))
        .expect("no async runtime on this thread")
        .expect("the first put was pending");
    c.expect(CA_PROTO_WRITE_NOTIFY, "the first put's answer");
    c.expect(CA_PROTO_WRITE_NOTIFY, "the second put's answer");
    assert!(is(db, QUIET, 2.0), "the held put");
}
