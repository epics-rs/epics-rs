//! A program's handler holds its own client, and nobody else.

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;

use super::slow_roles::{BLOCKING_THREADS, Driver, blocking};
#[cfg(tokio_backend)]
use super::slow_roles::{reactor_on, tokio_on};
use super::*;
use crate::pv_request::build_pv_request_pipeline;
use crate::server_native::{SharedPV, SharedSource};

pub(super) fn desc() -> FieldDesc {
    FieldDesc::Structure {
        struct_id: "epics:nt/NTScalar:1.0".into(),
        fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
    }
}

fn pv(source: &SharedSource, name: &str) -> SharedPV {
    let pv = SharedPV::new();
    pv.open(desc(), nt_scalar(1.0)).expect("open pv");
    source.add(name, pv.clone());
    pv
}

/// Posts to `news`, then works until the test has heard the news.
#[derive(Clone)]
struct Work {
    news: SharedPV,
    began: mpsc::Sender<()>,
    heard: Arc<Mutex<mpsc::Receiver<()>>>,
    alone: Arc<Mutex<Option<bool>>>,
}

impl Work {
    fn post(&self) {
        self.news.try_post(nt_scalar(2.0));
    }

    fn wait(&self) {
        self.began.send(()).unwrap();
        let heard = self.heard.lock().unwrap();
        let heard = heard.recv_timeout(fact_budget::FACT_BUDGET).is_ok();
        *self.alone.lock().unwrap() = Some(heard);
    }

    fn run(&self) {
        self.post();
        self.wait();
    }
}

fn holds_nobody_else(driver: Driver, install: fn(&SharedPV, Work), ask: fn(&mut TcpStream)) {
    let install = |pv: &SharedPV, work| {
        install(pv, work);
        isolated_config()
    };
    others_are_served(driver, install, ask);
}

/// While the handler works, another client hears what it posted and reads.
fn others_are_served(
    driver: Driver,
    install: impl FnOnce(&SharedPV, Work) -> PvaServerConfig,
    ask: fn(&mut TcpStream),
) {
    let source = SharedSource::new();
    let news = pv(&source, "news");
    let (began, begins) = mpsc::channel();
    let (hear, heard) = mpsc::channel();
    let work = Work {
        news,
        began,
        heard: Arc::new(Mutex::new(heard)),
        alone: Arc::default(),
    };
    let alone = work.alone.clone();
    let config = install(&pv(&source, "dut"), work);
    let (_server, mut other) = (driver.serve)(Arc::new(source), config);

    let codec = PvaCodec::new();
    let req = build_pv_request_value_only(false);
    other
        .write_all(&codec.build_create_channel(1, "news"))
        .unwrap();
    let (hdr, body) = next(&mut other, Command::CreateChannel);
    let sid = u32_at(&hdr, &body, 4);
    other
        .write_all(&codec.build_get_init(sid, 2, &req))
        .unwrap();
    next(&mut other, Command::Get);
    other
        .write_all(&codec.build_monitor_init(sid, 1, &req, None))
        .unwrap();
    next(&mut other, Command::Monitor);
    other.write_all(&codec.build_monitor_start(sid, 1)).unwrap();
    next(&mut other, Command::Monitor);

    let mut asking = connect(other.peer_addr().unwrap());
    ask(&mut asking);
    begins
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("the handler runs");

    next(&mut other, Command::Monitor);
    assert_eq!(*alone.lock().unwrap(), None, "the news waited");
    other.write_all(&codec.build_get(sid, 2)).unwrap();
    next(&mut other, Command::Get);
    assert_eq!(*alone.lock().unwrap(), None, "a GET waited");
    hear.send(()).unwrap();
}

fn on_put(pv: &SharedPV, work: Work) {
    pv.on_put(move |_, _| {
        work.run();
        Ok(())
    });
}

fn whole_put(sid: u32, ioid: u32) -> Vec<u8> {
    let codec = PvaCodec::new();
    let init = codec.build_put_init(sid, ioid, &build_pv_request_value_only(false));
    let value = [1, 0b10, 0, 0, 0, 0, 0, 0, 0, 0];
    [init, codec.build_put(sid, ioid, &value)].concat()
}

fn put(stream: &mut TcpStream) {
    let sid = create_channel(stream);
    stream.write_all(&whole_put(sid, 1)).unwrap();
}

fn on_rpc(pv: &SharedPV, work: Work) {
    pv.on_rpc(move |_, desc, value| {
        work.run();
        Ok::<_, String>((desc, value))
    });
}

fn rpc(stream: &mut TcpStream) {
    use crate::proto::WriteExt;
    use crate::pvdata::encode::{encode_pv_field, encode_type_desc};
    let order = ByteOrder::Little;
    let sid = create_channel(stream);
    let mut arg = Vec::new();
    encode_type_desc(&desc(), order, &mut arg);
    encode_pv_field(&nt_scalar(3.0), &desc(), order, &mut arg).unwrap();
    for (subcmd, rest) in [(0x08, build_pv_request_value_only(false)), (0, arg)] {
        let mut p = Vec::new();
        p.put_u32(sid, order);
        p.put_u32(1, order);
        p.put_u8(subcmd);
        p.put_bytes(&rest);
        let mut frame = Vec::new();
        PvaHeader::application(false, order, Command::Rpc.code(), p.len() as u32)
            .write_into(&mut frame);
        frame.extend(p);
        stream.write_all(&frame).unwrap();
    }
}

fn on_first_connect(pv: &SharedPV, work: Work) {
    pv.on_first_connect(move |_| work.run());
}

fn begin_channel(stream: &mut TcpStream) {
    stream
        .write_all(&PvaCodec::new().build_create_channel(1, "dut"))
        .unwrap();
}

fn on_last_disconnect(pv: &SharedPV, work: Work) {
    pv.on_last_disconnect(move |_| work.run());
}

fn end_channel(stream: &mut TcpStream) -> u32 {
    let sid = create_channel(stream);
    stream
        .write_all(&PvaCodec::new().build_destroy_channel(sid, 1))
        .unwrap();
    sid
}

fn on_start(pv: &SharedPV, work: Work) {
    pv.set_on_start(Arc::new(move |_, start| {
        if start {
            work.run();
        }
    }));
}

fn on_low_mark(pv: &SharedPV, work: Work) {
    pv.set_on_low_mark(Arc::new(move |_| work.run()));
}

/// A monitor that may be sent one update before it acknowledges.
fn monitor(stream: &mut TcpStream) -> u32 {
    let codec = PvaCodec::new();
    let sid = create_channel(stream);
    let req = build_pv_request_pipeline(&["value"], 4, false);
    stream
        .write_all(&codec.build_monitor_init(sid, 1, &req, Some(1)))
        .unwrap();
    next(stream, Command::Monitor);
    stream
        .write_all(&codec.build_monitor_start(sid, 1))
        .unwrap();
    sid
}

fn on_high_mark(pv: &SharedPV, work: Work) {
    pv.set_on_high_mark(Arc::new(move |_| work.run()));
}

fn acknowledge(stream: &mut TcpStream) -> u32 {
    let sid = monitor(stream);
    next(stream, Command::Monitor);
    stream
        .write_all(&PvaCodec::new().build_monitor_ack(sid, 1, 1))
        .unwrap();
    sid
}

fn log_in(stream: &mut TcpStream) {
    use crate::proto::{WriteExt, encode_string_into};
    let order = ByteOrder::Little;
    let mut p = Vec::new();
    p.put_u32(0x10000, order);
    p.put_u16(0x7fff, order);
    p.put_u16(0, order);
    encode_string_into("anonymous", order, &mut p);
    let mut frame = Vec::new();
    PvaHeader::application(
        false,
        order,
        Command::ConnectionValidation.code(),
        p.len() as u32,
    )
    .write_into(&mut frame);
    frame.extend(p);
    stream.write_all(&frame).unwrap();
}

fn an_auth_hook_holds_nobody_else(driver: Driver) {
    let install = |_: &SharedPV, work: Work| PvaServerConfig {
        auth_complete: Some(Arc::new(move |_, _| work.run())),
        ..isolated_config()
    };
    others_are_served(driver, install, log_in);
}

/// A connection's second put begins when its first has ended.
fn puts_keep_their_order(driver: Driver) {
    let source = SharedSource::new();
    let (began, begins) = mpsc::channel();
    let (end, ends) = mpsc::channel::<()>();
    let (ends, running) = (Mutex::new(ends), AtomicBool::new(false));
    pv(&source, "dut").on_put(move |_, _| {
        let beside = running.swap(true, Ordering::SeqCst);
        began.send(beside).unwrap();
        let _ = ends.lock().unwrap().recv_timeout(fact_budget::FACT_BUDGET);
        running.store(false, Ordering::SeqCst);
        Ok(())
    });
    let (_server, mut stream) = (driver.serve)(Arc::new(source), isolated_config());
    let sid = create_channel(&mut stream);
    let both = [whole_put(sid, 1), whole_put(sid, 2)].concat();
    stream.write_all(&both).unwrap();
    for _ in 0..2 {
        let beside = begins.recv_timeout(fact_budget::FACT_BUDGET);
        assert_eq!(beside, Ok(false), "another put was running");
        end.send(()).unwrap();
    }
    let answers: Vec<_> = (0..4)
        .map(|_| {
            let (hdr, body) = next(&mut stream, Command::Put);
            let (_, ioid, subcmd, ok) = op_reply(&hdr, &body);
            (ioid, subcmd, ok)
        })
        .collect();
    assert_eq!(
        answers,
        [(1, 0x08, true), (1, 0, true), (2, 0x08, true), (2, 0, true)]
    );
}

/// A handler whose client has gone ends, and the channel's end is told.
fn a_client_that_leaves(driver: Driver) {
    let source = SharedSource::new();
    let (told, tells) = mpsc::channel();
    let (end, ends) = mpsc::channel::<()>();
    let ends = Mutex::new(ends);
    let dut = pv(&source, "dut");
    let step = told.clone();
    dut.on_put(move |_, _| {
        step.send("put began").unwrap();
        let _ = ends.lock().unwrap().recv_timeout(fact_budget::FACT_BUDGET);
        step.send("put ended").unwrap();
        Ok(())
    });
    dut.on_last_disconnect(move |_| told.send("disconnected").unwrap());
    let (_server, mut stream) = (driver.serve)(Arc::new(source), isolated_config());
    put(&mut stream);
    let told = || tells.recv_timeout(fact_budget::FACT_BUDGET);
    assert_eq!(told(), Ok("put began"));
    drop(stream);
    end.send(()).unwrap();
    assert_eq!(told(), Ok("put ended"));
    assert_eq!(told(), Ok("disconnected"));
}

/// What a program's callbacks were told; one that works ends when the test
/// says so.
#[derive(Clone)]
struct Told {
    say: mpsc::Sender<&'static str>,
    end: Arc<Mutex<mpsc::Receiver<()>>>,
}

impl Told {
    fn say(&self, what: &'static str) {
        self.say.send(what).unwrap();
    }

    fn work(&self, began: &'static str, ended: &'static str) {
        self.say(began);
        let end = self.end.lock().unwrap();
        let _ = end.recv_timeout(fact_budget::FACT_BUDGET);
        self.say(ended);
    }
}

/// While the callback that says `told[0]` works, `meanwhile` lets the next
/// one fall due: the program hears of it after the first has ended.
fn told_in_turn(
    driver: Driver,
    install: fn(&SharedPV, Told),
    ask: fn(&mut TcpStream) -> u32,
    meanwhile: fn(&mut TcpStream, u32, &SharedPV, &mut TcpStream),
    told: [&str; 3],
) {
    let source = SharedSource::new();
    let (say, says) = mpsc::channel();
    let (end, ends) = mpsc::channel();
    let dut = pv(&source, "dut");
    let end_of = Arc::new(Mutex::new(ends));
    install(&dut, Told { say, end: end_of });
    let (_server, mut stream) = (driver.serve)(Arc::new(source), isolated_config());
    let mut other = connect(stream.peer_addr().unwrap());
    let sid = ask(&mut stream);
    let heard = || says.recv_timeout(fact_budget::FACT_BUDGET);
    while heard().expect("the first callback runs") != told[0] {}
    meanwhile(&mut stream, sid, &dut, &mut other);
    end.send(()).unwrap();
    drop(end);
    assert_eq!([heard(), heard()], [Ok(told[1]), Ok(told[2])]);
}

fn low_then_high(driver: Driver) {
    let install = |pv: &SharedPV, told: Told| {
        let high = told.clone();
        pv.set_on_low_mark(Arc::new(move |_| told.work("low", "low ended")));
        pv.set_on_high_mark(Arc::new(move |_| high.say("high")));
    };
    let meanwhile = |stream: &mut TcpStream, sid, _: &SharedPV, _: &mut TcpStream| {
        stream
            .write_all(&PvaCodec::new().build_monitor_ack(sid, 1, 1))
            .unwrap();
    };
    let told = ["low", "low ended", "high"];
    told_in_turn(driver, install, monitor, meanwhile, told);
}

fn high_then_low(driver: Driver) {
    let install = |pv: &SharedPV, told: Told| {
        let low = told.clone();
        pv.set_on_high_mark(Arc::new(move |_| told.work("high", "high ended")));
        pv.set_on_low_mark(Arc::new(move |_| low.say("low")));
    };
    let meanwhile = |stream: &mut TcpStream, _, pv: &SharedPV, _: &mut TcpStream| {
        pv.try_post(nt_scalar(2.0));
        next(stream, Command::Monitor);
    };
    let told = ["high", "high ended", "low"];
    told_in_turn(driver, install, acknowledge, meanwhile, told);
}

fn last_then_first(driver: Driver) {
    let install = |pv: &SharedPV, told: Told| {
        let first = told.clone();
        pv.on_last_disconnect(move |_| told.work("last", "last ended"));
        pv.on_first_connect(move |_| first.say("first"));
    };
    // The answer to the first says that the server is at the second.
    let meanwhile = |_: &mut TcpStream, _, _: &SharedPV, other: &mut TcpStream| {
        let codec = PvaCodec::new();
        let create = |cid, name| codec.build_create_channel(cid, name);
        other
            .write_all(&[create(1, "none"), create(2, "dut")].concat())
            .unwrap();
        next(other, Command::CreateChannel);
    };
    let told = ["last", "last ended", "first"];
    told_in_turn(driver, install, end_channel, meanwhile, told);
}

fn start_then_stop(driver: Driver) {
    let install = |pv: &SharedPV, told: Told| {
        pv.set_on_start(Arc::new(move |_, start| match start {
            true => told.work("start", "start ended"),
            false => told.say("stop"),
        }));
    };
    let meanwhile = |stream: &mut TcpStream, sid, _: &SharedPV, _: &mut TcpStream| {
        stream
            .write_all(&PvaCodec::new().build_monitor_pause(sid, 1))
            .unwrap();
    };
    let told = ["start", "start ended", "stop"];
    told_in_turn(driver, install, monitor, meanwhile, told);
}

/// `dut`, whose first client is at its first-connect callback, and `news`.
struct Opening {
    dut: SharedPV,
    server: Server,
    _first: TcpStream,
    says: mpsc::Receiver<&'static str>,
    end: mpsc::Sender<()>,
}

impl Opening {
    fn begin(driver: &Driver) -> Self {
        let source = SharedSource::new();
        pv(&source, "news").on_put(|_, _| Ok(()));
        let dut = pv(&source, "dut");
        let (say, says) = mpsc::channel();
        let (end, ends) = mpsc::channel();
        let end_of = Arc::new(Mutex::new(ends));
        let told = Told { say, end: end_of };
        let last = told.clone();
        dut.on_first_connect(move |_| told.work("first", "first ended"));
        dut.on_last_disconnect(move |_| last.say("last"));
        let (server, mut first) = (driver.serve)(Arc::new(source), isolated_config());
        begin_channel(&mut first);
        let opening = Self {
            dut,
            server,
            _first: first,
            says,
            end,
        };
        assert_eq!(opening.hear(), "first");
        opening
    }

    fn hear(&self) -> &'static str {
        let said = self.says.recv_timeout(fact_budget::FACT_BUDGET);
        said.expect("the next callback runs")
    }

    fn client(&self) -> TcpStream {
        connect(self._first.peer_addr().unwrap())
    }

    /// One more client, whose open of `dut`, its channel 2, has arrived.
    fn opener(&self) -> TcpStream {
        let (mut opener, attached) = (self.client(), self.dut.channel_count());
        opener
            .write_all(&PvaCodec::new().build_create_channel(2, "dut"))
            .unwrap();
        self.until("an open", || self.dut.channel_count() > attached);
        opener
    }

    fn assert_works(&self, what: &str) {
        assert!(self.says.try_recv().is_err(), "{what} waited");
    }

    fn until(&self, what: &str, done: impl Fn() -> bool) {
        while !done() {
            self.assert_works(what);
            std::thread::sleep(Duration::from_millis(10));
        }
        self.assert_works(what);
    }

    fn end(&self) {
        self.end.send(()).unwrap();
    }
}

/// The sid of channel `cid`, which the next answer opens.
fn opened(stream: &mut TcpStream, cid: u32) -> u32 {
    let (hdr, body) = next(stream, Command::CreateChannel);
    assert_eq!((u32_at(&hdr, &body, 0), body[8]), (cid, 0xFF));
    u32_at(&hdr, &body, 4)
}

fn search(stream: &mut TcpStream) {
    let search = PvaCodec::new().build_search(1, 1, "news", [0; 4], 5076, false);
    stream.write_all(&search).unwrap();
    next(stream, Command::SearchResponse);
}

fn get(stream: &mut TcpStream, sid: u32, ioid: u32) {
    let codec = PvaCodec::new();
    let init = codec.build_get_init(sid, ioid, &build_pv_request_value_only(false));
    stream
        .write_all(&[init, codec.build_get(sid, ioid)].concat())
        .unwrap();
    for _ in 0..2 {
        let (hdr, body) = next(stream, Command::Get);
        assert!(op_reply(&hdr, &body).3);
    }
}

fn open_news(stream: &mut TcpStream) -> u32 {
    stream
        .write_all(&PvaCodec::new().build_create_channel(3, "news"))
        .unwrap();
    opened(stream, 3)
}

/// An open waits for the first-connect callback, its client's other requests
/// do not.
fn an_open_waits_alone(driver: Driver) {
    let opening = Opening::begin(&driver);
    let mut stream = opening.client();
    stream
        .write_all(&PvaCodec::new().build_create_channel(2, "dut"))
        .unwrap();
    let news = open_news(&mut stream);
    get(&mut stream, news, 1);
    opening.assert_works("a GET");
    stream.write_all(&whole_put(news, 2)).unwrap();
    for _ in 0..2 {
        let (hdr, body) = next(&mut stream, Command::Put);
        assert!(op_reply(&hdr, &body).3);
    }
    opening.assert_works("a PUT");

    opening.end();
    let dut = opened(&mut stream, 2);
    assert_eq!(opening.says.try_recv(), Ok("first ended"));
    get(&mut stream, dut, 3);
}

/// More clients than the runtime has threads to wait with open a PV whose
/// first-connect callback works: the others are served.
fn many_opens_wait(driver: Driver) {
    let opening = Opening::begin(&driver);
    let mut openers: Vec<_> = (0..BLOCKING_THREADS + 4)
        .map(|_| opening.opener())
        .collect();
    let mut other = opening.client();
    search(&mut other);
    let news = open_news(&mut other);
    get(&mut other, news, 1);
    opening.assert_works("another client");

    opening.end();
    for opener in &mut openers {
        let dut = opened(opener, 2);
        get(opener, dut, 1);
    }
}

/// An open that waits keeps neither its client, nor the server, nor the PV.
fn an_open_that_waits_leaves(driver: Driver) {
    let opening = Opening::begin(&driver);
    drop(opening.opener());
    let one_left = || (driver.live)(&opening.server) == 1;
    opening.until("a client's end", one_left);
    let _opener = opening.opener();
    (driver.stop)(&opening.server);
    opening.until("the server's stop", one_left);

    opening.end();
    assert_eq!(opening.hear(), "first ended");
    assert_eq!(opening.hear(), "last");
}

/// A PV closed while an open waits ends that channel, which its client has to
/// know to open it again.
fn a_close_ends_an_open_that_waits(driver: Driver) {
    let opening = Opening::begin(&driver);
    let mut opener = opening.opener();
    opening.dut.close();
    let dut = opened(&mut opener, 2);
    let (hdr, body) = next(&mut opener, Command::DestroyChannel);
    assert_eq!(u32_at(&hdr, &body, 0), dut);
    opening.assert_works("the channel's end");

    opening.end();
    assert_eq!(opening.hear(), "first ended");
    assert_eq!(opening.hear(), "last");
}

/// The post is the program's own, right before the put that runs the handler.
#[cfg(tokio_backend)]
fn a_task_s_put(pv: &SharedPV, work: Work) {
    pv.on_put(move |_, _| {
        let work = work.clone();
        tokio::spawn(async move {
            let inner = SharedPV::new();
            inner.open(desc(), nt_scalar(1.0)).expect("open pv");
            let waits = work.clone();
            inner.on_put(move |_, _| {
                waits.wait();
                Ok(())
            });
            work.post();
            inner.put(nt_scalar(3.0))
        });
        Ok(())
    });
}

#[cfg(tokio_backend)]
#[test]
fn a_task_s_put_on_one_worker() {
    holds_nobody_else(tokio_on::<1, _>(), a_task_s_put, put);
}

#[cfg(tokio_backend)]
#[test]
fn a_task_s_put_on_four_workers() {
    holds_nobody_else(tokio_on::<4, _>(), a_task_s_put, put);
}

macro_rules! on_every_driver {
    ($($(#[$on:meta])* $name:ident: $test:expr;)*) => {$(
        $(#[$on])*
        mod $name {
            use super::*;

            const TEST: fn(Driver) = $test;

            #[test]
            fn blocking_driver() {
                TEST(blocking());
            }

            #[cfg(tokio_backend)]
            #[test]
            fn reactor_one_worker() {
                TEST(reactor_on::<1, _>());
            }

            #[cfg(tokio_backend)]
            #[test]
            fn reactor_four_workers() {
                TEST(reactor_on::<4, _>());
            }

            #[cfg(tokio_backend)]
            #[test]
            fn tokio_one_worker() {
                TEST(tokio_on::<1, _>());
            }

            #[cfg(tokio_backend)]
            #[test]
            fn tokio_four_workers() {
                TEST(tokio_on::<4, _>());
            }
        }
    )*};
}
pub(super) use on_every_driver;

on_every_driver! {
    a_put_handler: |driver| holds_nobody_else(driver, on_put, put);
    an_rpc_handler: |driver| holds_nobody_else(driver, on_rpc, rpc);
    a_first_connect_handler: |driver| holds_nobody_else(driver, on_first_connect, begin_channel);
    a_last_disconnect_handler: |driver| holds_nobody_else(driver, on_last_disconnect, |s| _ = end_channel(s));
    a_start_handler: |driver| holds_nobody_else(driver, on_start, |s| _ = monitor(s));
    a_low_mark_handler: |driver| holds_nobody_else(driver, on_low_mark, |s| _ = monitor(s));
    a_high_mark_handler: |driver| holds_nobody_else(driver, on_high_mark, |s| _ = acknowledge(s));
    an_auth_hook: an_auth_hook_holds_nobody_else;
    two_puts: puts_keep_their_order;
    a_low_mark_then_a_high: low_then_high;
    a_high_mark_then_a_low: high_then_low;
    a_last_disconnect_then_a_first_connect: last_then_first;
    a_start_then_a_stop: start_then_stop;
    a_disconnect: a_client_that_leaves;
    an_open: an_open_waits_alone;
    many_opens: many_opens_wait;
    an_open_that_leaves: an_open_that_waits_leaves;
    an_open_of_a_closed_pv: a_close_ends_an_open_that_waits;
}
