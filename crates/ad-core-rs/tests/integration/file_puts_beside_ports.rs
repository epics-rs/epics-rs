//! A file put leaves its port's thread, so neither the disk nor a blocking
//! plugin downstream holds up what else the port serves. C lets the port lock
//! go around each write (NDPluginFile.cpp:62-68, :158-164, :247-251).

use std::sync::atomic::{AtomicIsize, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, Weak};

use ad_core_rs::plugin::file_base::NDFileMode;
use ad_core_rs::plugin::runtime::{PluginPortDriver, wire_downstream};
use asyn_rs::error::AsynResult;
use asyn_rs::interrupt::{InterruptFilter, SyncCallbackSubscription};
use asyn_rs::param::ParamValue;
use asyn_rs::port::PortDriver;
use asyn_rs::request::{CellBody, PortCalls, RequestOp, Unrun};
use asyn_rs::trace::TraceFile;
use asyn_rs::user::AsynUser;

use crate::capture_put_beside_a_frame::{Port, wait_for};

impl Port {
    /// Where its files go, in `mode`; frames are saved as they come with
    /// `auto_save`.
    fn files(&self, mode: NDFileMode, auto_save: bool) {
        let p = self.ctrl.lock().params;
        self.put_octet(p.file_path, env!("CARGO_TARGET_TMPDIR"));
        self.put_octet(p.file_name, "f");
        self.put_octet(p.file_template, "%s%s_%d");
        self.put(p.write_mode.unwrap(), mode as i32);
        self.put(p.auto_save.unwrap(), auto_save as i32);
        self.put(p.auto_increment.unwrap(), 1);
        self.put(p.num_capture.unwrap(), 100);
        self.put(self.plugin.ndarray_params.array_callbacks, 1);
        assert!(self.plugin.wait_params_applied(fact_budget::FACT_BUDGET));
    }

    /// The readbacks a file put and a frame both post are the ones of
    /// whichever had the port last.
    fn assert_readbacks(&self, what: &str) {
        let [read, state] = self.readbacks();
        assert_eq!(read, state, "{what}");
        let write_status = self.ctrl.lock().params.write_status;
        assert_eq!(self.int(write_status), 0, "{what}");
    }

    /// Capture, NumCaptured, FileNumber and FullFileName as the port has them
    /// and as the plugin does.
    fn readbacks(&self) -> [(i32, i32, i32, Vec<u8>); 2] {
        let c = self.ctrl.lock();
        let p = c.params;
        let state = (
            c.capture_active as i32,
            c.file_base.num_captured() as i32,
            c.file_base.file_number,
            c.file_base.full_file_name().to_owned(),
        );
        drop(c);
        let read = (
            self.int(p.capture),
            self.int(p.num_captured),
            self.int(p.file_number),
            self.octet(p.full_file_name),
        );
        [read, state]
    }

    /// What the port posts of `reason` from here on.
    fn posts(&self, reason: usize) -> (SyncCallbackSubscription, Arc<Mutex<Vec<i32>>>) {
        let posts = Arc::<Mutex<Vec<i32>>>::default();
        let log = Arc::clone(&posts);
        let filter = InterruptFilter {
            reason: Some(reason),
            ..Default::default()
        };
        let port = self.plugin.port_runtime().port_handle();
        let sub = port.interrupts().register_sync_callback(filter, move |iv| {
            if let ParamValue::Int32(value) = iv.value {
                log.lock().unwrap().push(value);
            }
        });
        (sub.unwrap(), posts)
    }

    fn on_port_thread(&self, work: impl Fn() + Send + Sync + 'static) -> SyncCallbackSubscription {
        let filter = InterruptFilter {
            reason: self.ctrl.lock().params.full_file_name,
            ..Default::default()
        };
        let port = self.plugin.port_runtime().port_handle();
        port.interrupts()
            .register_sync_callback(filter, move |_| work())
            .unwrap()
    }
}

/// `work` on a thread of its own, and where its end is told.
fn started(work: impl FnOnce() + Send + 'static) -> Receiver<()> {
    let (done, ended) = channel();
    std::thread::spawn(move || {
        work();
        let _ = done.send(());
    });
    ended
}

fn ends(of: &Receiver<()>, what: &str) {
    of.recv_timeout(fact_budget::FACT_BUDGET)
        .unwrap_or_else(|_| panic!("{what} never ended"));
}

fn puts(port: &Arc<Port>, reason: usize, value: i32) -> Receiver<()> {
    let port = Arc::clone(port);
    started(move || port.put(reason, value))
}

/// The source of a blocking plugin does not wait for the plugin's disk.
#[test]
fn a_frame_ends_beside_a_slow_file_put() {
    let port = Arc::new(Port::new("FPB_SLOW", true));
    port.files(NDFileMode::Single, false);
    port.settled(port.frame());
    let write_file = port.ctrl.lock().params.write_file.unwrap();
    let hold = port.in_write.arm();
    let put = puts(&port, write_file, 1);
    hold.wait();
    let frame = port.frame();
    wait_for("frame's end beside the write", || frame.is_finished());
    assert!(put.try_recv().is_err(), "answered inside its write");
    hold.wait();
    ends(&put, "the put");
    port.settled(frame);
    assert_eq!(port.int(Some(write_file)), 0);
    port.assert_readbacks("slow put");
}

/// A frame that comes while a put writes has its section of the port lock
/// after the put's first and before its last.
#[test]
fn the_readbacks_tell_the_later_of_a_file_put_and_a_frame_beside_it() {
    for mode in [NDFileMode::Single, NDFileMode::Capture, NDFileMode::Stream] {
        for blocking in [false, true] {
            let what = format!("{mode:?}, blocking {blocking}");
            let port = Arc::new(Port::new(&format!("FPB_{mode:?}_{blocking}"), blocking));
            port.settled(port.frame());
            port.files(mode, mode == NDFileMode::Single);
            let p = port.ctrl.lock().params;
            if mode != NDFileMode::Single {
                port.put(p.capture.unwrap(), 1);
            }
            for _ in 0..2 {
                port.settled(port.frame());
            }
            let hold = port.in_write.arm();
            let put = puts(&port, p.write_file.unwrap(), 1);
            hold.wait();
            let frame = port.frame();
            if mode == NDFileMode::Capture {
                wait_for("the frame's place in the next buffer", || {
                    port.ctrl.lock().file_base.num_captured() == 1
                });
            }
            hold.wait();
            ends(&put, &what);
            port.settled(frame);
            port.assert_readbacks(&what);
        }
    }
}

/// Another port's work starts a capture during the close of the one a put
/// ends: a stop leaves the new capture alone, a change of mode ends it too.
#[test]
fn a_capture_started_during_a_puts_close_reads_as_it_runs() {
    let other = Port::new("FPC_OTHER", false);
    for op in ["capture", "write_mode"] {
        let port = Arc::new(Port::new(&format!("FPC_{op}"), false));
        port.files(NDFileMode::Stream, false);
        let p = port.ctrl.lock().params;
        port.put(p.lazy_open.unwrap(), 1);
        port.put(p.capture.unwrap(), 1);
        port.settled(port.frame());
        let hold = port.in_close.arm();
        let (reason, value) = match op {
            "capture" => (p.capture, 0),
            _ => (p.write_mode, NDFileMode::Capture as i32),
        };
        let put = puts(&port, reason.unwrap(), value);
        hold.wait();
        std::thread::scope(|s| {
            s.spawn(|| {
                let _serving = other.plugin.port_runtime().port_handle().serve();
                port.put(p.capture.unwrap(), 1);
            });
        });
        assert!(port.ctrl.lock().capture_active, "{op}: the start");
        hold.wait();
        ends(&put, op);
        assert_eq!(port.ctrl.lock().capture_active, op == "capture", "{op}");
        port.assert_readbacks(op);
        assert_eq!(port.int(reason), if op == "capture" { 1 } else { value });
    }
}

/// Another port's work ends a capture whose start is still at its open, or
/// starts the next one: what came last stands, whether the open fails or not.
#[test]
fn a_start_overtaken_during_its_open_leaves_the_capture_alone() {
    let other = Port::new("FPO_OTHER", false);
    for op in ["capture", "write_mode", "restart"] {
        for fails in [false, true] {
            let what = format!("{op}, open fails {fails}");
            let port = Arc::new(Port::new(&format!("FPO_{op}_{fails}"), false));
            port.files(NDFileMode::Stream, false);
            port.settled(port.frame());
            let p = port.ctrl.lock().params;
            let handle = port.plugin.port_runtime().port_handle().clone();
            port.put_octet(p.file_name, if fails { "refused" } else { "first" });
            let hold = port.in_open.arm();
            let (start, open) = (handle.clone(), p.capture.unwrap());
            let start = started(move || {
                assert_eq!(start.write_int32_blocking(open, 0, 1).is_err(), fails);
            });
            hold.wait();
            let serving = other.plugin.port_runtime().port_handle().clone();
            let overtakes = started({
                let port = Arc::clone(&port);
                move || {
                    let _serving = serving.serve();
                    port.put_octet(p.file_name, "next");
                    let (reason, value) = match op {
                        "capture" => (p.capture, 0),
                        "write_mode" => (p.write_mode, NDFileMode::Single as i32),
                        _ => (p.capture, 1),
                    };
                    port.put(reason.unwrap(), value);
                }
            });
            wait_for(&format!("{what}: its close"), || {
                !port.ctrl.lock().file_base.is_open()
            });
            hold.wait();
            ends(&start, &what);
            ends(&overtakes, &what);
            let c = port.ctrl.lock();
            let state = (c.capture_active, c.file_base.is_open());
            drop(c);
            let runs = op == "restart";
            assert_eq!(state, (runs, runs), "{what}");
            assert_eq!(port.int(p.write_file), runs as i32, "{what}");
            let [read, state] = port.readbacks();
            assert_eq!(read, state, "{what}");
        }
    }
}

/// A start closes the file of the capture it ends before it opens its own:
/// one that another port's work stops meanwhile opens none.
#[test]
fn a_start_stopped_during_its_close_opens_no_file() {
    let other = Port::new("FPS_OTHER", false);
    let port = Arc::new(Port::new("FPS", false));
    port.files(NDFileMode::Stream, false);
    port.settled(port.frame());
    let p = port.ctrl.lock().params;
    port.put(p.capture.unwrap(), 1);
    let files = port.opened.lock().len();
    let hold = port.in_close.arm();
    let start = puts(&port, p.capture.unwrap(), 1);
    hold.wait();
    std::thread::scope(|s| {
        s.spawn(|| {
            let _serving = other.plugin.port_runtime().port_handle().serve();
            port.put(p.capture.unwrap(), 0);
        });
    });
    hold.wait();
    ends(&start, "the start");
    assert!(!port.ctrl.lock().capture_active);
    assert_eq!(port.opened.lock().len(), files);
    port.assert_readbacks("stopped start");
}

/// A put that waits for the writer a frame has leaves the plugin's lock free:
/// the port still takes what another port's work puts on it.
#[test]
fn a_put_waiting_for_a_frames_write_leaves_the_port_free() {
    let other = Port::new("FPT_OTHER", false);
    let port = Arc::new(Port::new("FPT", false));
    port.files(NDFileMode::Single, true);
    port.settled(port.frame());
    let p = port.ctrl.lock().params;
    let hold = port.in_write.arm();
    let frame = port.frame();
    hold.wait();
    let file_number = || Some(port.ctrl.try_lock()?.file_base.file_number);
    let frames = file_number().unwrap();
    let put = puts(&port, p.write_file.unwrap(), 1);
    wait_for("put with its file name", || {
        file_number() == Some(frames + 1)
    });
    let passing = started({
        let port = Arc::clone(&port);
        move || {
            let _serving = other.plugin.port_runtime().port_handle().serve();
            port.put(p.file_number.unwrap(), 41);
        }
    });
    ends(&passing, "the other port's put");
    assert!(put.try_recv().is_err(), "answered before its write");
    hold.wait();
    ends(&put, "the put");
    port.settled(frame);
    port.assert_readbacks("waiting put");
}

/// P hands on to D and D to E, all blocking, and E's own work puts a file
/// operation on P for the frame a put on P sent down.
#[test]
fn a_file_put_from_the_end_of_its_chain_ends() {
    for op in ["write_file", "read_file", "capture", "auto_save"] {
        let [p, d, e] =
            ["P", "D", "E"].map(|n| Arc::new(Port::new(&format!("FPB_{op}_{n}"), true)));
        wire_downstream(&p.plugin, d.plugin.array_sender().clone());
        wire_downstream(&d.plugin, e.plugin.array_sender().clone());
        p.files(NDFileMode::Single, false);
        d.files(NDFileMode::Single, true);
        p.settled(p.frame());
        let params = p.ctrl.lock().params;
        let reason = match op {
            "write_file" => params.write_file,
            "read_file" => params.read_file,
            "capture" => params.capture,
            _ => params.auto_save,
        }
        .unwrap();
        let (up, seen) = (Arc::downgrade(&p), AtomicIsize::new(0));
        let (tell, told) = channel();
        let tell = Mutex::new(tell);
        let _ = e.in_frame.set(Box::new(move |_| {
            if seen.fetch_add(1, Ordering::Relaxed) == 0 {
                let up = up.upgrade().unwrap();
                let port = up.plugin.port_runtime().port_handle();
                // Single mode refuses the capture, and the writer the read.
                let _ = port.write_int32_blocking(reason, 0, 1);
                let _ = tell.lock().unwrap().send(());
            }
        }));
        let put = puts(&p, params.write_file.unwrap(), 1);
        ends(&told, &format!("{op}: the put from the chain's end"));
        ends(&put, &format!("{op}: the first put"));
    }
}

/// D's own work puts on P while P, flushing a capture, waits for D with its
/// file open: what would open that file's writer again is refused.
#[test]
fn a_file_put_from_below_a_capture_flush_ends() {
    for op in [
        "write_file",
        "read_file",
        "capture",
        "capture_off",
        "stream",
        "write_mode",
    ] {
        for by_frame in [false, true] {
            let what = format!("{op}, by_frame {by_frame}");
            let [p, d] =
                ["P", "D"].map(|n| Arc::new(Port::new(&format!("FPF_{op}_{by_frame}_{n}"), true)));
            wire_downstream(&p.plugin, d.plugin.array_sender().clone());
            p.settled(p.frame());
            p.files(NDFileMode::Capture, by_frame);
            let params = p.ctrl.lock().params;
            let (reason, value, refused) = match op {
                "write_file" => (params.write_file, 1, true),
                "read_file" => (params.read_file, 1, true),
                "capture" => (params.capture, 1, false),
                "capture_off" => (params.capture, 0, false),
                "stream" => (params.capture, 1, true),
                _ => (params.write_mode, NDFileMode::Single as i32, false),
            };
            let up = Arc::downgrade(&p);
            let (tell, told) = channel();
            let tell = Mutex::new(Some(tell));
            let _ = d.in_frame.set(Box::new(move |_| {
                if let Some(tell) = tell.lock().unwrap().take() {
                    let up = up.upgrade().unwrap();
                    if refused && reason == params.capture {
                        up.put(params.write_mode.unwrap(), NDFileMode::Stream as i32);
                    }
                    let port = up.plugin.port_runtime().port_handle();
                    let put = port.write_int32_blocking(reason.unwrap(), 0, value);
                    let _ = tell.send(put.is_err());
                }
            }));
            p.put(params.num_capture.unwrap(), 2);
            p.put(params.capture.unwrap(), 1);
            let flush = started({
                let p = Arc::clone(&p);
                move || {
                    for _ in 0..2 {
                        p.settled(p.frame());
                    }
                    if !by_frame {
                        p.put(params.write_file.unwrap(), 1);
                    }
                }
            });
            let was_refused = told
                .recv_timeout(fact_budget::FACT_BUDGET)
                .unwrap_or_else(|_| panic!("{what}: the put from below never ended"));
            assert_eq!(was_refused, refused, "{what}");
            ends(&flush, &format!("{what}: the flush"));
        }
    }
}

/// While P flushes a capture and waits for D, a client starts a stream on P,
/// whose open waits for the flush. A WriteMode that D's own work then puts on
/// P has that file to close: it is refused, and the stream runs on.
#[test]
fn a_write_mode_put_from_below_a_flush_with_a_stream_waiting_ends() {
    let [p, d] = ["P", "D"].map(|n| Arc::new(Port::new(&format!("FPW_{n}"), true)));
    wire_downstream(&p.plugin, d.plugin.array_sender().clone());
    p.settled(p.frame());
    p.files(NDFileMode::Capture, true);
    let log = std::env::temp_dir().join(format!("FPW_{}.log", std::process::id()));
    let file = Arc::new(Mutex::new(std::fs::File::create(&log).unwrap()));
    let port = p.plugin.port_runtime().port_handle();
    port.trace()
        .set_trace_file(Some(port.port_name()), TraceFile::File(file));
    let params = p.ctrl.lock().params;
    let up = Arc::downgrade(&p);
    let (tell, told) = channel();
    let tell = Mutex::new(Some(tell));
    let _ = d.in_frame.set(Box::new(move |_| {
        if let Some(tell) = tell.lock().unwrap().take() {
            let up = up.upgrade().unwrap();
            let mode = params.write_mode.unwrap();
            up.put(mode, NDFileMode::Stream as i32);
            let start = puts(&up, params.capture.unwrap(), 1);
            wait_for("the stream's open", || up.ctrl.lock().file_base.is_open());
            let port = up.plugin.port_runtime().port_handle();
            let put = port.write_int32_blocking(mode, 0, NDFileMode::Single as i32);
            let _ = tell.send((put.is_err(), start));
        }
    }));
    p.put(params.num_capture.unwrap(), 2);
    p.put(params.capture.unwrap(), 1);
    let flush = started({
        let p = Arc::clone(&p);
        move || (0..2).for_each(|_| p.settled(p.frame()))
    });
    let (refused, start) = told
        .recv_timeout(fact_budget::FACT_BUDGET)
        .expect("the put from below never ended");
    assert!(refused);
    ends(&start, "the client's start");
    ends(&flush, "the flush");
    let stream = NDFileMode::Stream as i32;
    assert_eq!(
        (p.int(params.write_mode), p.int(params.capture)),
        (stream, 1)
    );
    let c = p.ctrl.lock();
    assert_eq!(c.file_base.mode(), NDFileMode::Stream);
    assert!(c.capture_active && c.file_base.is_open());
    drop(c);
    let printed = std::fs::read_to_string(&log).unwrap();
    std::fs::remove_file(&log).unwrap();
    let line = "NDPluginFile::writeInt32: ERROR, a capture file is being written";
    assert_eq!(printed.matches(line).count(), 1, "{printed}");
}

type Way<'a> = &'a dyn Fn(&Port, usize) -> AsynResult<()>;

/// The put, made by code that already has the driver: in its own call, or by
/// a request queued for something else.
struct FromInside {
    put: usize,
    answer: Sender<AsynResult<()>>,
}

impl CellBody for FromInside {
    fn process(&self, port: &mut dyn PortCalls) {
        let done = port.call(
            &mut RequestOp::Int32Write { value: 1 },
            AsynUser::new(self.put),
        );
        self.answer.send(done.map(drop)).unwrap();
    }
    fn unrun(&self, why: Unrun) {
        panic!("{why:?}");
    }
    fn done(self: Arc<Self>) {}
}

/// Whoever makes a file put gets its error, and the port its readbacks.
#[test]
fn a_file_put_that_fails_says_so_to_code_that_has_the_driver() {
    let (answered, answers) = channel();
    let within = |port: &Port, put: usize| {
        let handle = port.plugin.port_runtime().port_handle();
        handle
            .with_driver_blocking(move |d: &mut PluginPortDriver| {
                d.io_write_int32(&mut AsynUser::new(put), 1)
            })
            .unwrap()
    };
    let queued = move |port: &Port, put: usize| {
        let handle = port.plugin.port_runtime().port_handle();
        let answer = answered.clone();
        let cell = handle.new_cell(Arc::new(FromInside { put, answer }));
        let other = AsynUser::new(port.plugin.ndarray_params.array_counter);
        handle.queue_request(&cell, &other).unwrap();
        answers.recv_timeout(fact_budget::FACT_BUDGET).unwrap()
    };
    let client = |port: &Port, put: usize| {
        let handle = port.plugin.port_runtime().port_handle();
        handle.write_int32_blocking(put, 0, 1)
    };
    let ways: [(&str, Way<'_>); 3] = [
        ("PUTCLIENT", &client),
        ("PUTWITHIN", &within),
        ("PUTQUEUED", &queued),
    ];
    for (name, make) in ways {
        let port = Port::new(name, false);
        port.files(NDFileMode::Single, false);
        port.settled(port.frame());
        let p = port.ctrl.lock().params;
        port.put_octet(p.file_name, "refused");

        assert!(make(&port, p.write_file.unwrap()).is_err(), "{name}");
        assert_eq!(port.int(p.write_file), 0, "{name}");
        assert_eq!(port.int(p.write_status), 1, "{name}");
        assert!(!port.octet(p.write_message).is_empty(), "{name}");

        port.put_octet(p.file_name, "f");
        make(&port, p.write_file.unwrap()).expect(name);
        assert_eq!(port.int(p.write_status), 0, "{name}");
    }
}

/// splitmix64: every run draws the same.
struct Dice(u64);

impl Dice {
    fn below(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) % n as u64) as usize
    }
}

/// A port and the puts, as param and value, that may be drawn for it.
type Reach = (Weak<Port>, Vec<(usize, i32)>);

/// Puts drawn for the ports in reach, as many as the test's budget has left:
/// what the work of one port, or a client, does to others.
struct Putter {
    reach: Vec<Reach>,
    dice: Mutex<Dice>,
    budget: Arc<AtomicIsize>,
}

impl Putter {
    fn new(reach: &[Arc<Port>], seed: u64, budget: &Arc<AtomicIsize>) -> Self {
        let puts = |port: &Arc<Port>| {
            let p = port.ctrl.lock().params;
            [
                (p.write_file, 1),
                (p.read_file, 1),
                (p.capture, 1),
                (p.capture, 0),
                (p.write_mode, NDFileMode::Single as i32),
                (p.write_mode, NDFileMode::Capture as i32),
                (p.write_mode, NDFileMode::Stream as i32),
                (p.auto_save, 0),
                (p.auto_save, 1),
                (p.num_capture, 1),
                (p.num_capture, 3),
            ]
            .map(|(reason, value)| (reason.unwrap(), value))
            .to_vec()
        };
        Self {
            reach: reach
                .iter()
                .map(|port| (Arc::downgrade(port), puts(port)))
                .collect(),
            dice: Mutex::new(Dice(seed)),
            budget: Arc::clone(budget),
        }
    }

    fn put(&self) {
        if self.reach.is_empty() || self.budget.fetch_sub(1, Ordering::Relaxed) <= 0 {
            return;
        }
        let mut dice = self.dice.lock().unwrap();
        let (port, puts) = &self.reach[dice.below(self.reach.len())];
        let (reason, value) = puts[dice.below(puts.len())];
        drop(dice);
        if let Some(port) = port.upgrade() {
            // Many are refused, a capture in Single mode say.
            let port = port.plugin.port_runtime().port_handle();
            let _ = port.write_int32_blocking(reason, 0, value);
        }
    }
}

/// Three to five ports in a tree, blocking or not, in any file mode. The
/// frames' work puts on any port, a port thread's callback on those above it
/// (two that put on each other stop in C as well), and two clients on all,
/// each with a param of its own that must follow its puts one by one. Files
/// are opened in the order they were named.
fn come_to_rest(seeds: std::ops::Range<u64>) {
    for seed in seeds {
        let mut dice = Dice(seed);
        let count = 3 + dice.below(3);
        let ports: Vec<_> = (0..count)
            .map(|i| {
                let blocking = dice.below(4) > 0;
                let port = Arc::new(Port::new(&format!("FPT_{seed}_{i}"), blocking));
                port.files(
                    NDFileMode::from_i32(dice.below(3) as i32),
                    dice.below(2) == 0,
                );
                port
            })
            .collect();
        let budget = Arc::new(AtomicIsize::new(60));
        let mut callbacks = Vec::new();
        let mut above: Vec<Vec<Arc<Port>>> = vec![Vec::new()];
        for (i, port) in ports.iter().enumerate() {
            if i > 0 {
                let parent = dice.below(i);
                wire_downstream(&ports[parent].plugin, port.plugin.array_sender().clone());
                let mut line = above[parent].clone();
                line.push(Arc::clone(&ports[parent]));
                above.push(line);
            }
            let seed = (seed << 8) | ((i as u64) << 4);
            let in_frame = Putter::new(&ports, seed, &budget);
            let _ = port.in_frame.set(Box::new(move |_| in_frame.put()));
            let up = Putter::new(&above[i], seed | 1, &budget);
            callbacks.push(port.on_port_thread(move || up.put()));
        }
        drop(above);
        let mut posted = Vec::new();
        let mut running = Vec::new();
        for client in 0..2 {
            let puts = Putter::new(&ports, (seed << 8) | (client + 2), &Arc::new(20.into()));
            let own: Vec<_> = ports
                .iter()
                .map(|port| {
                    let delete = port.ctrl.lock().params.delete_driver_file.unwrap();
                    let own = [port.plugin.plugin_params.sort_size, delete][client as usize];
                    posted.push(port.posts(own));
                    (Arc::clone(port), own)
                })
                .collect();
            running.push(started(move || {
                for n in 1..=20 {
                    puts.put();
                    let (port, own) = &own[n % own.len()];
                    port.put(*own, n as i32);
                    assert_eq!(port.int(Some(*own)), n as i32);
                }
            }));
        }
        let source = Arc::clone(&ports[0]);
        running.push(started(move || {
            (0..20).for_each(|_| source.frame().join().unwrap());
        }));
        for (i, work) in running.iter().enumerate() {
            ends(work, &format!("seed {seed}: client {i}"));
        }
        for (i, (_sub, posts)) in posted.iter().enumerate() {
            let puts = (1..=20).filter(|n| n % count == i % count);
            let puts: Vec<_> = puts.map(|n| n as i32).collect();
            assert_eq!(
                *posts.lock().unwrap(),
                puts,
                "seed {seed}: client {}",
                i / count
            );
        }
        for (i, port) in ports.iter().enumerate() {
            wait_for(&format!("rest of port {i} for seed {seed}"), || {
                let [read, mut state] = port.readbacks();
                // A refused capture empties the readback alone, as in C
                // (NDPluginFile.cpp:847).
                if read.3.is_empty() {
                    state.3.clear();
                }
                read == state
            });
            let opened = port.opened.lock();
            assert!(
                opened.is_sorted_by(|a, b| a < b),
                "seed {seed}, port {i}: {opened:?}"
            );
        }
    }
}

/// In parts: a loaded machine takes over a second for a tree, and nextest
/// ends a test at 120 s.
mod random_trees_of_file_ports_come_to_rest {
    use super::come_to_rest;

    #[test]
    fn seeds_from_0() {
        come_to_rest(0..20);
    }

    #[test]
    fn seeds_from_20() {
        come_to_rest(20..40);
    }

    #[test]
    fn seeds_from_40() {
        come_to_rest(40..60);
    }

    #[test]
    fn seeds_from_60() {
        come_to_rest(60..80);
    }

    #[test]
    fn seeds_from_80() {
        come_to_rest(80..100);
    }
}
