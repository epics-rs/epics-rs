//! `PortDriverBase::leave_port`: the work a write leaves runs without the
//! port, as C's plugins write a file between `unlock()` and `lock()`
//! (NDPluginFile.cpp:158-184), while the port keeps every other client's
//! request waiting, as C's port thread in its callback does.

use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex};

use asyn_rs::error::{AsynError, AsynResult, AsynStatus};
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, LeftFinish, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{CellBody, ParamSetValue, PortCalls, RequestOp, SectionScope, Unrun};
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use fact_budget::FACT_BUDGET;

const PUT: usize = 0;
const VAL: usize = 1;

type Job = Box<dyn FnOnce() -> LeftFinish + Send + Sync>;

struct Device {
    base: PortDriverBase,
    jobs: Arc<Mutex<VecDeque<Job>>>,
}

impl PortDriver for Device {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }
    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }
    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        if user.reason == PUT {
            let job = self.jobs.lock().unwrap().pop_front().unwrap();
            if let Some(pass) = self.base.may_leave_port(user) {
                self.base.leave_port(pass, job);
                return Ok(());
            }
            return job()(self);
        }
        self.base.write_int32_param(user, value)
    }
}

struct Port {
    handle: PortHandle,
    runtime: PortRuntimeHandle,
    jobs: Arc<Mutex<VecDeque<Job>>>,
}

/// Where a put runs: a port with ASYN_CANBLOCK queues it for its thread, one
/// without runs it on the caller's.
const BOTH: [bool; 2] = [true, false];

fn port(name: &str, can_block: bool) -> Port {
    let mut base = PortDriverBase::new(
        name,
        1,
        PortFlags {
            can_block,
            ..PortFlags::default()
        },
        InterfaceMask::INT32 | InterfaceMask::DRV_USER,
        InterfaceMask::INT32,
    );
    assert_eq!(base.create_param("PUT", ParamType::Int32).unwrap(), PUT);
    assert_eq!(base.create_param("VAL", ParamType::Int32).unwrap(), VAL);
    base.set_int32_param(VAL, 0, 0).unwrap();
    base.run_off_port(&[PUT]);
    let jobs = Arc::default();
    let device = Device {
        base,
        jobs: Arc::clone(&jobs),
    };
    let (runtime, _thread) =
        create_port_runtime_unclaimed(device, RuntimeConfig::default()).unwrap();
    Port {
        handle: runtime.port_handle().clone(),
        runtime,
        jobs,
    }
}

fn error(message: &str) -> AsynError {
    AsynError::Status {
        status: AsynStatus::Error,
        message: message.into(),
    }
}

fn stores(value: i32) -> LeftFinish {
    Box::new(move |driver| driver.base_mut().set_int32_param(VAL, 0, value))
}

fn set(value: i32) -> Vec<ParamSetValue> {
    vec![ParamSetValue::Value {
        reason: VAL,
        addr: 0,
        value: ParamValue::Int32(value),
    }]
}

/// A put whose work says it runs and waits to be let go.
struct Parked {
    go: Sender<()>,
    answer: Receiver<AsynResult<()>>,
}

impl Port {
    fn next(&self, job: impl FnOnce() -> LeftFinish + Send + Sync + 'static) {
        self.jobs.lock().unwrap().push_back(Box::new(job));
    }

    /// The next put, asked for by a thread that `marks` itself first.
    fn put_by<M>(
        &self,
        marks: impl FnOnce() -> M + Send + 'static,
        job: impl FnOnce() -> LeftFinish + Send + Sync + 'static,
    ) -> Receiver<AsynResult<()>> {
        self.next(job);
        let (answered, answer) = channel();
        let handle = self.handle.clone();
        std::thread::spawn(move || {
            let _marks = marks();
            let _ = answered.send(handle.write_int32_blocking(PUT, 0, 1));
        });
        answer
    }

    fn put(
        &self,
        job: impl FnOnce() -> LeftFinish + Send + Sync + 'static,
    ) -> Receiver<AsynResult<()>> {
        self.put_by(|| (), job)
    }

    /// A put that is out when this returns.
    fn park_by<M>(
        &self,
        marks: impl FnOnce() -> M + Send + 'static,
        then: impl FnOnce() -> LeftFinish + Send + Sync + 'static,
    ) -> Parked {
        let (running, runs) = channel();
        let (go, gone) = channel();
        let gone = Mutex::new(gone);
        let answer = self.put_by(marks, move || {
            running.send(()).unwrap();
            let _ = gone.lock().unwrap().recv();
            then()
        });
        runs.recv_timeout(FACT_BUDGET).expect("the work never ran");
        Parked { go, answer }
    }

    fn park(&self, then: impl FnOnce() -> LeftFinish + Send + Sync + 'static) -> Parked {
        self.park_by(|| (), then)
    }

    /// A plain client's read, on a thread of its own.
    fn read(&self) -> Receiver<AsynResult<i32>> {
        let (tx, rx) = channel();
        let handle = self.handle.clone();
        std::thread::spawn(move || tx.send(handle.read_int32_blocking(VAL, 0)));
        rx
    }

    fn serves(&self, value: i32) {
        assert_eq!(answer(&self.read()).unwrap(), value);
    }
}

fn answer<T>(of: &Receiver<T>) -> T {
    of.recv_timeout(FACT_BUDGET).expect("no answer")
}

fn waits<T>(of: &Receiver<T>) -> bool {
    matches!(of.try_recv(), Err(TryRecvError::Empty))
}

#[test]
fn a_plain_client_waits_until_the_put_has_the_port_again() {
    for can_block in BOTH {
        let port = port("PUTWAITS", can_block);
        let put = port.park(|| stores(7));

        let read = port
            .handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(VAL))
            .unwrap();
        let waiting = port.read();
        // Passed by: a manager call C makes without the port's lock.
        assert!(port.handle.is_enabled_blocking(0).unwrap());
        assert!(waits(&waiting));
        assert!(waits(&put.answer));

        put.go.send(()).unwrap();
        answer(&put.answer).unwrap();
        assert_eq!(read.wait_blocking(FACT_BUDGET).unwrap().int_val, Some(7));
        assert_eq!(answer(&waiting).unwrap(), 7);
    }
}

/// C's plugin thread takes the driver lock the put let go.
#[test]
fn the_ports_own_threads_run_beside_the_put() {
    for can_block in BOTH {
        let port = port("PUTOWN", can_block);
        let put = port.park(|| stores(9));
        {
            let _serving = port.handle.serve();
            let mut gate = port.handle.callbacks_gate();
            let frame = gate.open(0, None, set(3), SectionScope::current()).unwrap();
            assert_eq!(port.handle.read_int32_blocking(VAL, 0).unwrap(), 3);
            frame.end().unwrap();
        }
        assert!(waits(&put.answer));
        put.go.send(()).unwrap();
        answer(&put.answer).unwrap();
        port.serves(9);
    }
}

/// What the work asks of its own port gets in, but not into a frame of the
/// port's own that is open: that one ends without waiting for the put.
#[test]
fn the_work_posts_to_its_own_port() {
    for can_block in BOTH {
        let port = port("PUTPOSTS", can_block);
        let own = port.handle.clone();
        let (asks, asking) = channel();
        let put = port.park(move || {
            asks.send(()).unwrap();
            let before = own.read_int32_blocking(VAL, 0).unwrap();
            own.set_params_and_notify_blocking(0, set(before + 1))
                .unwrap();
            let after = own.read_int32_blocking(VAL, 0).unwrap();
            stores(after * 10)
        });

        let _serving = port.handle.serve();
        let mut gate = port.handle.callbacks_gate();
        let frame = gate.open(0, None, set(4), SectionScope::current()).unwrap();
        put.go.send(()).unwrap();
        answer(&asking);
        assert_eq!(port.handle.read_int32_blocking(VAL, 0).unwrap(), 4);
        assert!(waits(&put.answer));
        frame.end().unwrap();
        answer(&put.answer).unwrap();
        port.serves(50);
    }
}

/// What the work sent its port is stored when the finish runs.
#[test]
fn the_finish_finds_what_the_work_sent() {
    for can_block in BOTH {
        let port = port("PUTORDER", can_block);
        for value in 1..5_000 {
            let own = port.handle.clone();
            port.next(move || {
                own.set_params_blocking(0, set(value)).unwrap();
                Box::new(move |driver| match driver.base().get_int32_param(VAL, 0) {
                    Ok(stored) if stored == value => Ok(()),
                    stored => Err(error(&format!("{stored:?} for {value}"))),
                })
            });
            port.handle.write_int32_blocking(PUT, 0, 1).unwrap();
        }
    }
}

/// The work waits for another port, whose thread asks this one.
#[test]
fn the_port_answers_another_ports_thread_the_put_waits_for() {
    for can_block in BOTH {
        let source = port("PUTSOURCE", can_block);
        let other = port("PUTOTHER", true);
        let asked = source.handle.clone();
        let (read, reads) = channel();
        let consumer = other.handle.clone();
        let consumer = Mutex::new(Some(move || {
            consumer.with_driver_blocking(move |_: &mut Device| {
                read.send(asked.read_int32_blocking(VAL, 0)).unwrap();
            })
        }));
        let put = source.put(move || {
            consumer.lock().unwrap().take().unwrap()().unwrap();
            stores(1)
        });
        assert_eq!(answer(&reads).unwrap(), 0);
        answer(&put).unwrap();
        source.serves(1);
    }
}

/// A second put comes in beside the first only from a thread the first may
/// wait for, and neither then waits for the other.
#[test]
fn a_put_from_another_ports_thread_runs_beside_the_first() {
    for can_block in BOTH {
        for first_ends_first in [true, false] {
            let port_ = port("PUTTWICE", can_block);
            let other = port("PUTTWICEOTHER", true);
            let first = port_.park(|| stores(1));
            let marks = other.handle.clone();
            let second = port_.park_by(move || marks.serve(), || stores(2));
            let outside = port_.read();

            let (a, b, last) = if first_ends_first {
                (&first, &second, 2)
            } else {
                (&second, &first, 1)
            };
            a.go.send(()).unwrap();
            answer(&a.answer).unwrap();
            assert!(waits(&b.answer));
            assert!(waits(&outside));
            b.go.send(()).unwrap();
            answer(&b.answer).unwrap();
            assert_eq!(answer(&outside).unwrap(), last);
        }
    }
}

#[test]
fn a_put_that_fails_or_panics_is_answered_and_gives_the_port_back() {
    for can_block in BOTH {
        let port = port("PUTFAILS", can_block);
        let ends: [(Job, &str); 3] = [
            (
                Box::new(|| Box::new(|_| Err(error("disk full")))),
                "disk full",
            ),
            (Box::new(|| panic!("in the work")), "panicked"),
            (Box::new(|| Box::new(|_| panic!("at the end"))), "panicked"),
        ];
        for (job, says) in ends {
            let refused = answer(&port.put(job)).unwrap_err().to_string();
            assert!(refused.contains(says), "{refused}");
            port.serves(0);
        }
        answer(&port.put(|| stores(5))).unwrap();
        port.serves(5);
    }
}

/// A stop waits for the put, which is answered; what waited behind it is
/// refused.
#[test]
fn a_stop_waits_for_the_put() {
    for can_block in BOTH {
        let port = port("PUTSTOP", can_block);
        let own = port.handle.clone();
        let (post, posted) = channel();
        let put = port.park(move || {
            post.send(own.set_params_and_notify_blocking(0, set(1)).is_ok())
                .unwrap();
            stores(2)
        });
        let behind = port
            .handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(VAL))
            .unwrap();
        let (stopped, stop) = channel();
        let (runtime, handle) = (port.runtime, port.handle);
        std::thread::spawn(move || {
            runtime.shutdown_and_wait();
            stopped.send(()).unwrap();
        });
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
        while handle.is_enabled_blocking(0).is_ok_and(|enabled| enabled) {
            assert!(std::time::Instant::now() < deadline);
            std::thread::yield_now();
        }
        assert!(waits(&stop));
        put.go.send(()).unwrap();
        answer(&posted);
        answer(&put.answer).unwrap();
        answer(&stop);
        behind.wait_blocking(FACT_BUDGET).unwrap_err();
    }
}

/// A thread that holds the port around its put keeps it, as C's one
/// `unlock()` of a lock taken twice does.
#[test]
fn a_put_under_a_hold_of_the_port_keeps_it() {
    let port = port("PUTHELD", false);
    let mut hold = port.handle.hold_driver_blocking::<Device>().unwrap();
    let outside = Mutex::new(None);
    let outside = Arc::new(outside);
    let (seen, handle) = (Arc::clone(&outside), port.handle.clone());
    port.next(move || {
        let read = handle
            .try_submit(RequestOp::Int32Read, AsynUser::new(VAL))
            .unwrap();
        *seen.lock().unwrap() = Some(read);
        stores(6)
    });
    hold.run(|driver| {
        driver.base_mut().set_int32_param(VAL, 0, 5).unwrap();
    })
    .unwrap();
    port.handle.write_int32_blocking(PUT, 0, 1).unwrap();
    drop(hold);
    let read = outside.lock().unwrap().take().unwrap();
    assert_eq!(read.wait_blocking(FACT_BUDGET).unwrap().int_val, Some(6));
}

/// Two puts in one request, the second failing.
struct TwoPuts(Mutex<Sender<Vec<AsynResult<()>>>>);

impl CellBody for TwoPuts {
    fn process(&self, port: &mut dyn PortCalls) {
        let mut put = || {
            port.call(&mut RequestOp::Int32Write { value: 1 }, AsynUser::new(PUT))
                .map(drop)
        };
        let results = vec![put(), put()];
        self.0.lock().unwrap().send(results).unwrap();
    }
    fn unrun(&self, why: Unrun) {
        panic!("{why:?}");
    }
    fn done(self: Arc<Self>) {}
}

/// Whoever makes the put has the result of all of its work when the call
/// returns, also where the port cannot be let go.
#[test]
fn code_that_has_the_driver_gets_the_puts_result() {
    fn puts(driver: &mut dyn PortDriver) -> Vec<AsynResult<()>> {
        let mut put = || driver.io_write_int32(&mut AsynUser::new(PUT), 1);
        vec![put(), put()]
    }
    fn queued(port: &Port, reason: usize) -> Vec<AsynResult<()>> {
        let (tx, results) = channel();
        let cell = port.handle.new_cell(Arc::new(TwoPuts(Mutex::new(tx))));
        let user = AsynUser::new(reason);
        port.handle.queue_request(&cell, &user).unwrap();
        answer(&results)
    }
    type Way = fn(&Port) -> Vec<AsynResult<()>>;
    let ways: [(&str, Way); 5] = [
        ("with_driver", |port| {
            let sent = port.handle.with_driver_blocking(|d: &mut Device| puts(d));
            sent.unwrap()
        }),
        ("lent_driver", |port| {
            port.handle.lent_driver_blocking(puts).unwrap()
        }),
        ("hold_driver", |port| {
            let mut hold = port.handle.hold_driver_blocking::<Device>().unwrap();
            hold.run(|d| puts(d)).unwrap()
        }),
        ("a request for VAL", |port| queued(port, VAL)),
        ("a request for PUT", |port| queued(port, PUT)),
    ];
    for can_block in BOTH {
        let port = port("PUTWITHIN", can_block);
        for (value, (name, way)) in ways.iter().enumerate() {
            port.next(move || stores(value as i32 + 1));
            port.next(|| Box::new(|_| Err(error("no"))));
            let results = way(&port);
            assert!(results[0].is_ok(), "{name}: {results:?}");
            assert!(results[1].is_err(), "{name}: {results:?}");
            port.serves(value as i32 + 1);
        }
    }
}
