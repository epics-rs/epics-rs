//! A client that takes nothing from the server, or takes it slowly, is still
//! read, and only a client that has gone silent is taken for gone.

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, RecvTimeoutError, channel};
use std::time::Duration;

use std::io::{Read, Write};

use fact_budget::FACT_BUDGET;

use super::blocking::tests::isolated_config;
use super::read_race::{Client, nt_scalar, op_reply};
use super::source::DynSource;
use super::{PvaServerConfig, SharedPV, SharedSource};
use crate::codec::PvaCodec;
use crate::liveness_clock::{LivenessClock, ManualClock};
use crate::proto::{ByteOrder, Command, PvaHeader};
use crate::pv_request::{build_pv_request_fields, build_pv_request_value_only};
use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, TypedScalarArray};
use crate::test_alloc::large;

/// Far more than the sockets of one connection hold.
const LARGE: usize = 8 << 20;
const CHUNKS: usize = 200;

const GET: u32 = 7;
const PUT: u32 = 8;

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
        let mut client = Client::connect_small(self.addr);
        let codec = PvaCodec::new();
        let (dut, knob) = (client.sid, client.create(2, "knob"));
        client.create(3, "end");
        client.send(&codec.build_put_init(knob, PUT, &build_pv_request_value_only(false)));
        assert_eq!(op_reply(&client.reply(Command::Put)), (PUT, 0x08, true));
        let request = build_pv_request_fields(&["value"], false);
        client.send(&codec.build_get_init(dut, GET, &request));
        assert_eq!(op_reply(&client.reply(Command::Get)), (GET, 0x08, true));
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
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let served = Served::start(serve, |_| ());
    let mut reader = served.reader();
    // not-a-wait: the client's own standstill.
    std::thread::sleep(STANDSTILL);
    reader.put();
    assert_eq!(served.puts.recv_timeout(FACT_BUDGET), Ok(()));
    assert!(reader.finish(&[Command::Put]).is_empty());
    assert_eq!(served.puts.try_iter().count(), 0, "the PUT ran once");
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
    serve: impl FnOnce(DynSource, PvaServerConfig, Option<usize>) -> (S, SocketAddr),
) {
    let served = Served::start(serve, |config| config.send_timeout = Duration::from_secs(1));
    let reader = served.reader();
    let _alive = reader.keep_alive(ALIVE);
    assert_eq!(served.gone.recv_timeout(FACT_BUDGET), Ok(()));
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
}
