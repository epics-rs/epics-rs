//! A client that takes nothing from the server, or takes it slowly, is still
//! read, and only a client that has gone silent is taken for gone.

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::time::Duration;

use std::io::{Read, Write};

use epics_base_rs::types::RecordName;
use fact_budget::FACT_BUDGET;

use super::blocking::tests::isolated_config;
use super::crossed_exec::op;
use super::held_write::Hold;
use super::read_race::{Client, nt_scalar, op_reply};
use super::source::{
    ChannelContext, ChannelControl, ChannelSource, DynSource, MonitorStream, OpError,
};
use super::{PvaServerConfig, SharedPV, SharedSource};
use crate::codec::PvaCodec;
use crate::liveness_clock::{LivenessClock, ManualClock};
use crate::proto::{ByteOrder, Command, PvaHeader};
use crate::pv_request::{build_pv_request_fields, build_pv_request_value_only};
use crate::pvdata::{FieldDesc, PvField, PvStructure, RpcReply, ScalarType, TypedScalarArray};
use crate::test_alloc::large;

/// The sockets of one connection take less than two of these: Windows takes the
/// first whole.
const LARGE: usize = 8 << 20;
const CHUNKS: usize = 200;

const GET: u32 = 7;
const PUT: u32 = 8;
/// More GETs of the image, on ops from `ASKED` on.
const ASKED: u32 = 20;
const MORE: u32 = 6;

fn image() -> (FieldDesc, PvField) {
    let desc = FieldDesc::Structure {
        struct_id: "image_t".into(),
        fields: vec![("value".into(), FieldDesc::ScalarArray(ScalarType::Double))].into(),
    };
    let mut value = PvStructure::new("image_t");
    let pixels = TypedScalarArray::Double(vec![0.0; LARGE / 8].into());
    value.set("value", PvField::ScalarArrayTyped(pixels));
    (desc, PvField::Structure(value))
}

fn echo(payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::new();
    PvaHeader::application(
        false,
        ByteOrder::Little,
        Command::Echo.code(),
        payload.len() as u32,
    )
    .write_into(&mut frame);
    frame.extend_from_slice(payload);
    frame
}

fn cancel(sid: u32, ioid: u32) -> Vec<u8> {
    let mut frame = Vec::new();
    PvaHeader::application(false, ByteOrder::Little, Command::CancelRequest.code(), 8)
        .write_into(&mut frame);
    frame.extend([sid.to_le_bytes(), ioid.to_le_bytes()].concat());
    frame
}

/// A server of the image `dut` and of the scalars `knob` and `end`.
struct Served<S> {
    _server: S,
    addr: SocketAddr,
    knob: SharedPV,
    end: SharedPV,
    puts: Receiver<()>,
    gone: Receiver<()>,
}

impl<S> Served<S> {
    fn start(
        serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
        limit: impl FnOnce(&mut PvaServerConfig),
    ) -> Self {
        let mut config = PvaServerConfig {
            idle_timeout: FACT_BUDGET,
            send_timeout: FACT_BUDGET,
            ..isolated_config()
        };
        limit(&mut config);
        let [dut, knob, end] = [(); 3].map(|()| SharedPV::new());
        let (desc, value) = image();
        dut.open(desc, value).expect("open");
        for pv in [&knob, &end] {
            let value = nt_scalar(0.0);
            pv.open(value.descriptor(), value).expect("open");
        }
        let (put, puts) = channel();
        knob.on_put(move |_, _| put.send(()).map_err(|e| e.to_string()));
        let (left, gone) = channel();
        dut.on_last_disconnect(move |_| {
            let _ = left.send(());
        });
        let source = SharedSource::new();
        for (name, pv) in [("dut", &dut), ("knob", &knob), ("end", &end)] {
            source.add(name, pv.clone());
        }
        let (server, addr) = serve(Arc::new(source), config, Some(4096));
        Served {
            _server: server,
            addr,
            knob,
            end,
            puts,
            gone,
        }
    }

    /// A client whose next read is of the large reply the server is sending.
    fn reader(&self) -> Reader {
        self.reader_with(|_, _| ())
    }

    /// [`Self::reader`] that had `open` its ops before it asked for that reply,
    /// with the sid of `knob`.
    fn reader_with(&self, open: impl FnOnce(&mut Client, u32)) -> Reader {
        let mut client = Client::connect_small(self.addr);
        let codec = PvaCodec::new();
        let (dut, knob) = (client.sid, client.create(2, "knob"));
        client.create(3, "end");
        client.send(&codec.build_put_init(knob, PUT, &build_pv_request_value_only(false)));
        assert_eq!(op_reply(&client.reply(Command::Put)), (PUT, 0x08, true));
        let request = build_pv_request_fields(&["value"], false);
        client.send(&codec.build_get_init(dut, GET, &request));
        assert_eq!(op_reply(&client.reply(Command::Get)), (GET, 0x08, true));
        open(&mut client, knob);
        client.send(&codec.build_get(dut, GET));
        let mut head = [0; PvaHeader::SIZE];
        client.stream.read_exact(&mut head).expect("the header");
        let head = PvaHeader::decode(&mut std::io::Cursor::new(&head[..])).expect("header");
        assert_eq!(head.command, Command::Get.code());
        Reader {
            client,
            knob,
            left: head.payload_length as usize,
        }
    }
}

fn open_gets(client: &mut Client, sid: u32, ops: std::ops::Range<u32>) {
    let request = build_pv_request_value_only(false);
    for ioid in ops {
        client.send(&PvaCodec::new().build_get_init(sid, ioid, &request));
        assert_eq!(op_reply(&client.reply(Command::Get)), (ioid, 0x08, true));
    }
}

struct Reader {
    client: Client,
    knob: u32,
    /// Bytes of the large reply not read yet.
    left: usize,
}

impl Reader {
    /// Send an ECHO every `period` for as long as the returned end is held.
    fn keep_alive(&self, period: Duration) -> std::sync::mpsc::Sender<()> {
        self.speak(period, || ())
    }

    /// [`Self::keep_alive`] with the server's idle limit on `clock`, which
    /// goes on by `period` behind each ECHO, not while this client is starved.
    fn keep_alive_on(
        &self,
        clock: Arc<ManualClock>,
        period: Duration,
    ) -> std::sync::mpsc::Sender<()> {
        self.speak(period, move || clock.advance(period))
    }

    fn speak(
        &self,
        period: Duration,
        spoken: impl Fn() + Send + 'static,
    ) -> std::sync::mpsc::Sender<()> {
        let mut stream = self.client.stream.try_clone().expect("clone");
        let (held, over) = channel();
        std::thread::spawn(move || {
            while over.recv_timeout(period) == Err(RecvTimeoutError::Timeout) {
                if stream.write_all(&echo(b"alive")).is_err() {
                    break;
                }
                spoken();
            }
        });
        held
    }

    /// GETs of the image on `ops` ([`open_gets`]).
    fn ask(&mut self, ops: std::ops::Range<u32>) {
        for ioid in ops {
            let get = PvaCodec::new().build_get(self.client.sid, ioid);
            self.client.send(&get);
        }
    }

    fn put(&mut self) {
        let value = [1, 0b10, 0, 0, 0, 0, 0, 0, 0, 0];
        let put = PvaCodec::new().build_put(self.knob, PUT, &value);
        self.client.send(&put);
    }

    fn read(&mut self, bytes: usize) {
        let mut chunk = vec![0; bytes.min(self.left)];
        self.client
            .stream
            .read_exact(&mut chunk)
            .unwrap_or_else(|e| panic!("{} bytes before the reply's end: {e}", self.left));
        self.left -= chunk.len();
    }

    /// Read the rest of the reply and what is `owed`, and then the answer to
    /// one more ECHO, which only a connection that stands gives. Returns what
    /// else came.
    fn finish(mut self, owed: &[Command]) -> Vec<u8> {
        self.read(LARGE * 2);
        let mut owed: Vec<u8> = owed.iter().map(|c| c.code()).collect();
        let mut more = Vec::new();
        while !owed.is_empty() {
            let (command, _) = self.client.next();
            match owed.iter().position(|&c| c == command) {
                Some(at) => drop(owed.swap_remove(at)),
                None => more.push(command),
            }
        }
        let last = echo(b"last");
        self.client.send(&last);
        loop {
            let (command, body) = self.client.next();
            if command == Command::Echo.code() {
                if body == b"last" {
                    return more;
                }
                // While this answer waited, `last` got none.
                self.client.send(&last);
            }
            more.push(command);
        }
    }
}

const ALIVE: Duration = Duration::from_millis(250);

/// Serve with an idle limit that the login of a starved client cannot reach.
fn start_idle<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
    limit: Duration,
) -> (Served<S>, Arc<ManualClock>) {
    let clock = Arc::new(ManualClock::default());
    let served = Served::start(serve, |config| {
        config.idle_timeout = limit;
        config.liveness_clock = LivenessClock::Manual(clock.clone());
    });
    (served, clock)
}

fn a_slow_reader_keeps_its_line<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let (served, clock) = start_idle(serve, Duration::from_secs(4));
    let mut reader = served.reader();
    let alive = reader.keep_alive_on(clock, ALIVE);
    for _ in 0..CHUNKS {
        // not-a-wait: the pace of the client, 10 s for the whole reply.
        std::thread::sleep(Duration::from_millis(50));
        reader.read(LARGE / CHUNKS);
    }
    drop(alive);
    reader.finish(&[Command::Echo]);
}

/// Longer than the server's own ECHO period, 15 s.
const STANDSTILL: Duration = Duration::from_secs(16);

fn a_put_runs_while_nothing_is_read<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for more in [0, MORE] {
        let served = Served::start(&serve, |_| ());
        let asked = ASKED..ASKED + more;
        let mut reader =
            served.reader_with(|client, _| open_gets(client, client.sid, asked.clone()));
        reader.ask(asked);
        // not-a-wait: the client's own standstill.
        std::thread::sleep(STANDSTILL);
        reader.put();
        assert_eq!(served.puts.recv_timeout(FACT_BUDGET), Ok(()));
        let mut owed = vec![Command::Get; more as usize];
        owed.push(Command::Put);
        assert!(reader.finish(&owed).is_empty());
        assert_eq!(served.puts.try_iter().count(), 0, "the PUT ran once");
    }
}

fn a_silent_client_is_dropped<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const IDLE: Duration = Duration::from_secs(1);
    let (served, clock) = start_idle(serve, IDLE);
    let _client = Client::connect_small(served.addr);
    clock.wait_at_rest();
    assert_eq!(clock.armed(), [IDLE]);
    clock.advance(IDLE);
    assert_eq!(served.gone.recv_timeout(FACT_BUDGET), Ok(()));
}

fn a_client_that_never_reads_is_dropped<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    for more in [0, MORE] {
        let limit = |config: &mut PvaServerConfig| config.send_timeout = Duration::from_secs(1);
        let served = Served::start(&serve, limit);
        let asked = ASKED..ASKED + more;
        let mut reader =
            served.reader_with(|client, _| open_gets(client, client.sid, asked.clone()));
        reader.ask(asked);
        let _alive = reader.keep_alive(ALIVE);
        assert_eq!(served.gone.recv_timeout(FACT_BUDGET), Ok(()));
    }
}

fn a_flood_of_echoes_holds_one_answer<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const FLOOD: usize = 64;
    // The system may take the large reply whole, as Windows does. The second
    // client has read it, so that ECHO answers leave there on every system.
    for reply_left in [false, true] {
        large::wait_for_none();
        let served = Served::start(&serve, |_| ());
        let mut reader = served.reader();
        let frame = echo(&vec![0; large::SIZE]);
        if reply_left {
            reader.read(LARGE * 2);
            // The server has freed the reply once another one is here.
            reader.client.send(&echo(b"next"));
            reader.client.reply(Command::Echo);
        }
        let since = large::since_now();
        for _ in 0..FLOOD {
            reader.client.send(&frame);
        }
        reader.put();
        assert_eq!(served.puts.recv_timeout(FACT_BUDGET), Ok(()));
        // The answer that waits, the ECHO being read, and room to grow it into.
        let held = since.most();
        assert!(held <= 4 * large::SIZE, "{held} bytes held");
        let more = reader.finish(&[Command::Echo, Command::Put]);
        assert!(more.iter().all(|&c| c == Command::Echo.code()), "{more:?}");
        assert!(more.len() + 1 < FLOOD, "{} answers", more.len() + 1);
    }
}

fn a_channel_ends_while_nothing_is_read<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let served = Served::start(serve, |_| ());
    let mut reader = served.reader();
    served.end.close();
    reader.put();
    assert_eq!(served.puts.recv_timeout(FACT_BUDGET), Ok(()));
    let owed = [Command::DestroyChannel, Command::Put];
    assert!(reader.finish(&owed).is_empty());
}

/// While a source holds the thread that reads, nobody reads.
fn a_client_outlives_a_source_that_blocks<S>(
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const IDLE: Duration = Duration::from_secs(2);
    let (served, clock) = start_idle(serve, IDLE);
    let mut reader = served.reader();
    served.knob.on_put(|_, _| {
        // not-a-wait: how long the source blocks.
        std::thread::sleep(IDLE * 3);
        Ok(())
    });
    let _alive = reader.keep_alive_on(clock, ALIVE);
    reader.read(LARGE * 2);
    reader.put();
    assert_eq!(
        op_reply(&reader.client.reply(Command::Put)),
        (PUT, 0x00, true)
    );
    reader.finish(&[]);
}

/// `dut`, an image that is made anew for each GET. Tells of each and of the PUTs.
struct Anew {
    ran: parking_lot::Mutex<Sender<Command>>,
    /// How long a GET waits for its value.
    after: Duration,
}

impl ChannelSource for Anew {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(image().0)
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        if !self.after.is_zero() {
            // not-a-wait: the value's own time.
            epics_base_rs::runtime::task::sleep(self.after).await;
        }
        let _ = self.ran.lock().send(Command::Get);
        Some(image().1)
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        let _ = self.ran.lock().send(Command::Put);
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn rpc(&self, _: &[u8], _: FieldDesc, _: PvField) -> Result<RpcReply, OpError> {
        let (desc, value) = image();
        Ok(RpcReply::Value(desc, value))
    }
}

/// The values held while the client reads nothing: of the answer being written,
/// of one that waits for its place behind it, of the one that fills the line, and
/// of the PUT, which reads what it changes.
const AHEAD: usize = 4;

/// Once the PUT behind them has run, each GET had its turn: its answer is one of
/// the `AHEAD` or with the system, or it waits. One of those that wait is
/// cancelled, one is cancelled and asked again, and one is destroyed.
fn a_get_takes_its_value_when_there_is_room<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const GET_OPS: std::ops::Range<u32> = 10..26;
    const CANCELLED: u32 = 19;
    const AGAIN: u32 = 20;
    const DESTROYED: u32 = 21;
    for after in [Duration::ZERO, Duration::from_millis(20)] {
        let (ran, runs) = channel();
        let ran = parking_lot::Mutex::new(ran);
        let source = Arc::new(Anew { ran, after });
        let (_server, addr) = serve(source, isolated_config(), Some(4096));
        let mut client = Client::connect_small(addr);
        let (codec, dut) = (PvaCodec::new(), client.sid);
        let request = build_pv_request_value_only(false);
        client.send(&codec.build_put_init(dut, PUT, &request));
        assert!(op_reply(&client.reply(Command::Put)).2);
        open_gets(&mut client, dut, GET_OPS);
        large::wait_for_none();
        let since = large::since_now();
        for ioid in GET_OPS {
            client.send(&codec.build_get(dut, ioid));
        }
        for ioid in [CANCELLED, AGAIN] {
            client.send(&cancel(dut, ioid));
        }
        client.send(&codec.build_get(dut, AGAIN));
        client.send(&codec.build_destroy_request(dut, DESTROYED));
        client.send(&codec.build_put(dut, PUT, &[1, 0b10, 0]));
        let before_put = std::iter::from_fn(|| {
            let ran = runs.recv_timeout(FACT_BUDGET).expect("the PUT");
            (ran != Command::Put).then_some(())
        });
        let before_put = before_put.count();
        // A slow source has all its reads begun.
        let at_once = after.is_zero();
        let held = since.most();
        assert!(!at_once || held <= AHEAD * LARGE, "{held} bytes held");

        let mut answered = Vec::new();
        client.send(&echo(b"asked"));
        let left = GET_OPS.len() - 2;
        let (mut put, mut echoed) = (false, false);
        while answered.len() < left || !put || !echoed {
            let (command, body) = client.next();
            if command == Command::Echo.code() {
                echoed |= body == b"asked";
                continue;
            }
            let (ioid, subcommand, success) = op_reply(&body);
            assert_eq!((subcommand, success), (0, true));
            if command == Command::Put.code() {
                put = true;
                continue;
            }
            assert!(body.len() > LARGE, "{ioid} cut to {}", body.len());
            answered.push(ioid);
        }
        client.send(&echo(b"last"));
        while client.next() != (Command::Echo.code(), b"last".to_vec()) {}
        let gone = [CANCELLED, AGAIN, DESTROYED];
        let mut expected: Vec<u32> = GET_OPS.filter(|ioid| !gone.contains(ioid)).collect();
        expected.push(AGAIN);
        if at_once {
            assert_eq!(before_put + runs.try_iter().count(), left + 1);
        } else {
            answered.sort_unstable();
            expected.sort_unstable();
        }
        assert_eq!(answered, expected);
    }
}

/// Every GET that waits is cancelled or destroyed, the one that is next with
/// them. Those cancelled are answered when asked again.
fn a_get_that_is_next_can_be_given_up<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const GET_OPS: std::ops::Range<u32> = 10..26;
    let (ran, runs) = channel();
    let ran = parking_lot::Mutex::new(ran);
    let after = Duration::ZERO;
    let source = Arc::new(Anew { ran, after });
    let (_server, addr) = serve(source, isolated_config(), Some(4096));
    let mut client = Client::connect_small(addr);
    let (codec, dut) = (PvaCodec::new(), client.sid);
    let request = build_pv_request_value_only(false);
    client.send(&codec.build_put_init(dut, PUT, &request));
    assert!(op_reply(&client.reply(Command::Put)).2);
    open_gets(&mut client, dut, GET_OPS);
    for ioid in GET_OPS {
        client.send(&codec.build_get(dut, ioid));
    }
    client.send(&codec.build_put(dut, PUT, &[1, 0b10, 0]));
    while runs.recv_timeout(FACT_BUDGET).expect("the PUT") != Command::Put {}
    let (mut again, destroyed): (Vec<u32>, Vec<u32>) = GET_OPS.partition(|ioid| ioid % 2 == 0);
    for ioid in destroyed {
        client.send(&codec.build_destroy_request(dut, ioid));
    }
    for &ioid in &again {
        client.send(&cancel(dut, ioid));
        client.send(&codec.build_get(dut, ioid));
    }
    while !again.is_empty() {
        let (command, body) = client.next();
        let (ioid, _, success) = op_reply(&body);
        assert!(success);
        again.retain(|asked| command != Command::Get.code() || *asked != ioid);
    }
}

/// The value is as new as its place, so the updates posted while it waited come
/// before it.
fn a_get_that_waited_comes_behind_the_updates_of_then<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const MONITOR: u32 = 90;
    const KNOB: u32 = 91;
    let served = Served::start(&serve, |_| ());
    let codec = PvaCodec::new();
    let asked = ASKED..ASKED + MORE;
    let mut reader = served.reader_with(|client, knob| {
        let request = build_pv_request_value_only(false);
        client.send(&codec.build_monitor_init(knob, MONITOR, &request, None));
        assert!(op_reply(&client.reply(Command::Monitor)).2);
        client.send(&codec.build_monitor_start(knob, MONITOR));
        client.reply(Command::Monitor);
        open_gets(client, knob, KNOB..KNOB + 1);
        open_gets(client, client.sid, asked.clone());
    });
    reader.ask(asked);
    reader.client.send(&codec.build_get(reader.knob, KNOB));
    reader.put();
    assert_eq!(served.puts.recv_timeout(FACT_BUDGET), Ok(()));
    for post in [1.0, 2.0] {
        served.knob.try_post(nt_scalar(post));
    }
    reader.read(LARGE * 2);
    let mut updates = Vec::new();
    let value = |body: &[u8]| f64::from_le_bytes(*body.last_chunk().expect("a value"));
    loop {
        let (command, body) = reader.client.next();
        match op_reply(&body) {
            (KNOB, 0, true) if command == Command::Get.code() => {
                assert_eq!((value(&body), updates.last()), (2.0, Some(&2.0)));
                break;
            }
            // The overrun flags are its last byte.
            (MONITOR, 0, _) => updates.push(value(&body[..body.len() - 1])),
            _ => {}
        }
    }
}

/// Four RPCs, each asked again on its answer, keep the line full. A GET waits for
/// what was there before it, not for what comes.
fn a_get_has_its_turn_beside_answers_that_keep_coming<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const BUSY: std::ops::Range<u32> = 10..14;
    let ran = parking_lot::Mutex::new(channel().0);
    let after = Duration::ZERO;
    let source = Arc::new(Anew { ran, after });
    let (_server, addr) = serve(source, isolated_config(), Some(4096));
    let mut client = Client::connect_small(addr);
    let dut = client.sid;
    let request = build_pv_request_value_only(false);
    let rpc = |ioid, subcommand| op(Command::Rpc, dut, ioid, subcommand, &[&request]);
    for ioid in BUSY {
        client.send(&rpc(ioid, 0x08));
        assert!(op_reply(&client.reply(Command::Rpc)).2);
    }
    open_gets(&mut client, dut, GET..GET + 1);
    BUSY.for_each(|ioid| client.send(&rpc(ioid, 0)));
    let full = BUSY.len();
    for answers in 0.. {
        assert!(answers < 5 * full, "{answers} answers, none to the GET");
        if answers == full {
            client.send(&PvaCodec::new().build_get(dut, GET));
        }
        let (ioid, _, success) = op_reply(&client.next().1);
        assert!(success);
        if ioid == GET {
            break;
        }
        client.send(&rpc(ioid, 0));
    }
}

/// Images on `dut` at once and on `late` once `gate` has a permit, and `knob`, a
/// number.
struct Gated {
    told: parking_lot::Mutex<Sender<Told>>,
    gate: ::tokio::sync::Semaphore,
    late: parking_lot::Mutex<Option<ChannelControl>>,
    updates: parking_lot::Mutex<Option<::tokio::sync::mpsc::Receiver<PvField>>>,
}

#[derive(PartialEq)]
enum Told {
    Late,
    KnobPut,
    /// The server has ended `late`.
    Closed,
}

/// What `late` answers to [`Late::ask`]; its PUT reads what it changes.
const LATE_ANSWERS: usize = 5;

impl Gated {
    async fn pass(&self, name: &[u8], told: Told) {
        if name == b"late" {
            drop(self.gate.acquire().await);
            let _ = self.told.lock().send(Told::Late);
        } else if told == Told::KnobPut {
            let _ = self.told.lock().send(told);
        }
    }

    fn open(&self) {
        self.gate.add_permits(1);
    }

    fn value(name: &[u8]) -> (FieldDesc, PvField) {
        if name == b"knob" {
            let value = nt_scalar(0.0);
            (value.descriptor(), value)
        } else {
            image()
        }
    }
}

impl ChannelSource for Gated {
    fn list_pvs(&self) -> Vec<RecordName> {
        Vec::new()
    }
    async fn has_pv(&self, _: &[u8]) -> bool {
        true
    }
    async fn get_introspection(&self, name: &[u8]) -> Option<FieldDesc> {
        Some(Self::value(name).0)
    }
    async fn get_value(&self, name: &[u8]) -> Option<PvField> {
        self.pass(name, Told::Late).await;
        Some(Self::value(name).1)
    }
    async fn put_value(&self, name: &[u8], _: PvField) -> Result<(), OpError> {
        self.pass(name, Told::KnobPut).await;
        Ok(())
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        true
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        self.updates.lock().take().map(Into::into)
    }
    async fn rpc(&self, name: &[u8], _: FieldDesc, _: PvField) -> Result<RpcReply, OpError> {
        self.pass(name, Told::Late).await;
        let (desc, value) = image();
        Ok(RpcReply::Value(desc, value))
    }
    fn notify_channel_open(&self, name: &[u8], _: &ChannelContext, channel: &ChannelControl) {
        if name == b"late" {
            *self.late.lock() = Some(channel.clone());
        }
    }
    fn notify_channel_close(&self, name: &[u8], _: &ChannelContext, _: &ChannelControl) {
        if name == b"late" {
            let _ = self.told.lock().send(Told::Closed);
        }
    }
}

/// A client of [`Gated`] that reads nothing unless told to.
struct Late<S> {
    _server: S,
    source: Arc<Gated>,
    told: Receiver<Told>,
    client: Client,
    held: Option<Hold>,
    late: u32,
    knob: u32,
}

const LATE_CID: u32 = 2;
const READBACK: u32 = 10;
const LATE_PUT: u32 = 11;
const RPC: u32 = 12;
const KNOB_PUTS: [u32; 3] = [13, 14, 15];

impl<S> Late<S> {
    /// With its ops open.
    fn start(
        serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
        updates: Option<::tokio::sync::mpsc::Receiver<PvField>>,
    ) -> Self {
        let (tell, told) = channel();
        let source = Arc::new(Gated {
            told: parking_lot::Mutex::new(tell),
            gate: ::tokio::sync::Semaphore::new(0),
            late: Default::default(),
            updates: parking_lot::Mutex::new(updates),
        });
        let (server, addr) = serve(source.clone(), isolated_config(), Some(4096));
        let mut client = Client::connect_small(addr);
        let (late, knob) = (client.create(LATE_CID, "late"), client.create(3, "knob"));
        let request = build_pv_request_value_only(false);
        for (sid, ioid) in [
            (late, READBACK),
            (late, LATE_PUT),
            (knob, KNOB_PUTS[0]),
            (knob, KNOB_PUTS[1]),
            (knob, KNOB_PUTS[2]),
        ] {
            client.send(&PvaCodec::new().build_put_init(sid, ioid, &request));
            assert!(op_reply(&client.reply(Command::Put)).2);
        }
        client.send(&op(Command::Rpc, late, RPC, 0x08, &[&request]));
        assert!(op_reply(&client.reply(Command::Rpc)).2);
        open_gets(&mut client, late, GET..GET + 1);
        let dut = client.sid;
        open_gets(&mut client, dut, ASKED..ASKED + MORE);
        Late {
            _server: server,
            source,
            told,
            client,
            held: None,
            late,
            knob,
        }
    }

    /// From here to [`Self::read`] nothing leaves the server: its writer stands in
    /// the answer to a PUT. An image takes the whole of the send budget, so none
    /// gets there beside that answer.
    fn stop_reading(&mut self) {
        let addr = self.client.stream.local_addr().expect("local addr");
        let held = Hold::new(addr);
        self.put(KNOB_PUTS[0]);
        self.wait_for(Told::KnobPut, 1);
        held.wait_for_writer();
        self.held = Some(held);
    }

    /// One op of each kind on `late`.
    fn ask(&mut self) {
        let (codec, late) = (PvaCodec::new(), self.late);
        let request = build_pv_request_value_only(false);
        self.client.send(&codec.build_get(late, GET));
        self.client.send(&codec.build_put_get(late, READBACK));
        self.client
            .send(&codec.build_put(late, LATE_PUT, &[1, 0b10, 0]));
        self.client
            .send(&op(Command::Rpc, late, RPC, 0, &[&request]));
    }

    /// GETs of the other image, more than the line has room for. The server answers
    /// one that has room before it reads on, so the line is full once the PUT behind
    /// them has run.
    fn fill_line(&mut self) {
        for ioid in ASKED..ASKED + MORE {
            let get = PvaCodec::new().build_get(self.client.sid, ioid);
            self.client.send(&get);
        }
        self.put(KNOB_PUTS[1]);
        self.wait_for(Told::KnobPut, 1);
    }

    fn put(&mut self, ioid: u32) {
        let value = [1, 0b10, 0, 0, 0, 0, 0, 0, 0, 0];
        let put = PvaCodec::new().build_put(self.knob, ioid, &value);
        self.client.send(&put);
    }

    fn wait_for(&self, what: Told, times: usize) {
        for _ in 0..times {
            while self.told.recv_timeout(FACT_BUDGET).expect("it runs") != what {}
        }
    }

    /// All that comes until the images, the last of the PUTs and, if `closed`,
    /// the end of `late` are there, and until an ECHO asked for then.
    fn read(&mut self, closed: bool) -> Vec<(u8, u32)> {
        self.held = None;
        let mut came = Vec::new();
        let mut asked = false;
        loop {
            let (command, body) = self.client.next();
            if command == Command::Echo.code() {
                return came;
            }
            let (ioid, _, success) = op_reply(&body);
            let of_op = [Command::Get, Command::Put, Command::Rpc].map(|c| c.code());
            assert!(success || !of_op.contains(&command));
            came.push((command, ioid));
            let answered = came.contains(&(Command::Put.code(), KNOB_PUTS[2]))
                && gets(&came).len() == MORE as usize;
            if answered && (!closed || self.closed_at(&came).is_some()) && !asked {
                self.client.send(&echo(b"last"));
                asked = true;
            }
        }
    }

    /// DESTROY_CHANNEL tells the sid where an answer tells its op.
    fn closed_at(&self, came: &[(u8, u32)]) -> Option<usize> {
        let closed = (Command::DestroyChannel.code(), self.late);
        came.iter().position(|&frame| frame == closed)
    }

    /// A GET of `late` on the op [`GET`], opened anew if it is no more.
    fn get_again(&mut self, open: bool) {
        if open {
            open_gets(&mut self.client, self.late, GET..GET + 1);
        }
        let get = PvaCodec::new().build_get(self.late, GET);
        self.client.send(&get);
        let answer = self.client.reply(Command::Get);
        assert_eq!(op_reply(&answer), (GET, 0, true));
        assert!(answer.len() > LARGE);
    }
}

fn gets(came: &[(u8, u32)]) -> Vec<u32> {
    let of_get = |&&(command, ioid): &&(u8, u32)| {
        command == Command::Get.code() && (ASKED..ASKED + MORE).contains(&ioid)
    };
    came.iter().filter(of_get).map(|frame| frame.1).collect()
}

/// Whether the source has answered by then or after, and whatever ends the op.
fn an_op_its_client_ends_holds_up_nothing<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum By {
        Cancel,
        DestroyRequest,
        DestroyChannel,
    }
    for late in [true, false] {
        for by in [By::Cancel, By::DestroyRequest, By::DestroyChannel] {
            let mut served = Late::start(&serve, None);
            served.stop_reading();
            served.ask();
            if !late {
                served.source.open();
                served.wait_for(Told::Late, LATE_ANSWERS);
            }
            served.fill_line();
            if late {
                served.source.open();
                served.wait_for(Told::Late, LATE_ANSWERS);
            }
            let (codec, sid) = (PvaCodec::new(), served.late);
            let whole = by == By::DestroyChannel;
            if whole {
                let end = codec.build_destroy_channel(sid, LATE_CID);
                served.client.send(&end);
            } else {
                for ioid in [GET, READBACK, LATE_PUT, RPC] {
                    served.client.send(&match by {
                        By::Cancel => cancel(sid, ioid),
                        _ => codec.build_destroy_request(sid, ioid),
                    });
                }
            }
            served.put(KNOB_PUTS[2]);
            // DESTROY_CHANNEL has a reply of its own, which waits for room.
            served.wait_for(if whole { Told::Closed } else { Told::KnobPut }, 1);
            let came = served.read(whole);
            assert_eq!(gets(&came), Vec::from_iter(ASKED..ASKED + MORE), "{by:?}");
            for (command, ioid) in [
                (Command::Get, GET),
                (Command::Put, READBACK),
                (Command::Put, LATE_PUT),
                (Command::Rpc, RPC),
            ] {
                let answers = came.iter().filter(|&&f| f == (command.code(), ioid));
                // A value waits for room; of a PUT or RPC the answer is in its place.
                let most = usize::from(!late || ![GET, READBACK].contains(&ioid));
                assert!(answers.count() <= most, "{by:?} {late} {ioid}: {came:?}");
            }
            if whole {
                served.late = served.client.create(LATE_CID, "late");
            }
            served.get_again(by != By::Cancel);
        }
    }
}

/// The value is sent if the source has given it by then, and ahead of the
/// channel's end.
fn a_channel_its_server_closes_sends_the_value_it_was_given<S>(
    serve: impl Fn(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    const MONITOR: u32 = 90;
    for given in [true, false] {
        large::wait_for_none();
        let (post, updates) = ::tokio::sync::mpsc::channel(8);
        let mut served = Late::start(&serve, Some(updates));
        let (codec, dut, late) = (PvaCodec::new(), served.client.sid, served.late);
        let request = build_pv_request_value_only(false);
        let monitor = codec.build_monitor_init(dut, MONITOR, &request, None);
        served.client.send(&monitor);
        assert!(op_reply(&served.client.reply(Command::Monitor)).2);
        served.stop_reading();
        served.client.send(&codec.build_monitor_start(dut, MONITOR));
        served.client.send(&codec.build_get(late, GET));
        served.fill_line();
        post.try_send(image().1).expect("post");
        if given {
            served.source.open();
            served.wait_for(Told::Late, 1);
        }
        served.source.late.lock().take().expect("open").close();
        post.try_send(image().1).expect("post");
        served.put(KNOB_PUTS[2]);
        served.wait_for(Told::KnobPut, 1);
        let came = served.read(true);
        assert_eq!(gets(&came), Vec::from_iter(ASKED..ASKED + MORE));
        let value = |&frame: &(u8, u32)| frame == (Command::Get.code(), GET);
        assert_eq!(came.iter().filter(|f| value(f)).count(), usize::from(given));
        let closed = served.closed_at(&came);
        assert!(came.iter().position(value) < closed, "{came:?}");
        if !given {
            served.source.open();
        }
        served.late = served.client.create(LATE_CID, "late");
        served.get_again(true);
        drop((served.client, post));
        large::wait_for_none();
    }
}

macro_rules! on_every_driver {
    ($($scene:ident)*) => {
        mod blocking {
            use crate::server_native::{driver::DriverKind::Blocking, read_race::driven_with_buffers};
            $(#[test]
            fn $scene() {
                super::$scene(driven_with_buffers(Blocking));
            })*
        }

        #[cfg(unix)]
        mod reactor {
            use crate::server_native::{driver::DriverKind::Reactor, read_race::driven_with_buffers};
            $(#[test]
            fn $scene() {
                super::$scene(driven_with_buffers(Reactor));
            })*
        }

        #[cfg(tokio_backend)]
        mod tokio {
            use crate::server_native::read_race::driven_by_tokio_with_buffers;
            $(#[test]
            fn $scene() {
                super::$scene(driven_by_tokio_with_buffers);
            })*
        }
    };
}

on_every_driver! {
    a_slow_reader_keeps_its_line
    a_put_runs_while_nothing_is_read
    a_silent_client_is_dropped
    a_client_that_never_reads_is_dropped
    a_flood_of_echoes_holds_one_answer
    a_channel_ends_while_nothing_is_read
    a_client_outlives_a_source_that_blocks
    a_get_takes_its_value_when_there_is_room
    a_get_that_is_next_can_be_given_up
    a_get_that_waited_comes_behind_the_updates_of_then
    a_get_has_its_turn_beside_answers_that_keep_coming
    an_op_its_client_ends_holds_up_nothing
    a_channel_its_server_closes_sends_the_value_it_was_given
}
