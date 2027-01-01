//! C's `drvUserCreate` takes the driver's lock and nothing else
//! (asynPortDriver.cpp:3547-3549), on its caller's thread: it waits for the
//! driver call the port's thread is in, never for the code of the request that
//! makes the calls. That code may itself wait for the caller, a record under
//! the lock the code is after.

use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex, OnceLock};

use asyn_rs::error::{AsynError, AsynResult};
use asyn_rs::interrupt::InterruptFilter;
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{
    DrvUserInfo, DrvUserRequest, InterfaceMask, LeftFinish, PortDriver, PortDriverBase, PortFlags,
};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{AnswerHold, CellBody, PortCalls, RequestCell, RequestOp, Unrun};
use asyn_rs::runtime::{PortRuntimeHandle, RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;
use fact_budget::FACT_BUDGET;

/// A write to it leaves its work to do without the port.
const PUT: usize = 0;
const VAL: usize = 1;
/// A write to it keeps its answer until the test drops it.
const KEEP: usize = 2;

struct Device {
    base: PortDriverBase,
    own: Arc<OnceLock<PortHandle>>,
    keeps: Sender<AnswerHold>,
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
            let work = move || -> LeftFinish {
                Box::new(move |driver| driver.base_mut().set_int32_param(VAL, 0, value))
            };
            if let Some(pass) = self.base.may_leave_port(user) {
                self.base.leave_port(pass, work);
                return Ok(());
            }
            return work()(self);
        }
        if user.reason == KEEP {
            self.keeps.send(self.base.hold_answer()).unwrap();
            return Ok(());
        }
        self.base.write_int32_param(user, value)
    }
    /// A name not known yet is made a parameter of the value 5, as an
    /// Autoparam driver does.
    fn drv_user_create(&mut self, req: &DrvUserRequest) -> AsynResult<DrvUserInfo> {
        match req.drv_info.as_str() {
            "UNKNOWN" => {}
            "PANIC" => panic!("the driver panics"),
            "OWN" => {
                self.own.get().unwrap().read_int32_blocking(VAL, 0)?;
            }
            name => {
                if self.base.find_param(name).is_none() {
                    let reason = self.base.create_param(name, ParamType::Int32)?;
                    self.base.set_int32_param(reason, 0, 5)?;
                }
            }
        }
        self.base.drv_user_create(req)
    }
}

struct Port {
    handle: PortHandle,
    runtime: PortRuntimeHandle,
    kept: Receiver<AnswerHold>,
}

fn port(name: &str, flags: PortFlags) -> Port {
    let mut base = PortDriverBase::new(
        name,
        2,
        flags,
        InterfaceMask::INT32 | InterfaceMask::DRV_USER,
        InterfaceMask::INT32,
    );
    assert_eq!(base.create_param("PUT", ParamType::Int32).unwrap(), PUT);
    assert_eq!(base.create_param("VAL", ParamType::Int32).unwrap(), VAL);
    assert_eq!(base.create_param("KEEP", ParamType::Int32).unwrap(), KEEP);
    base.set_int32_param(VAL, 0, 0).unwrap();
    base.run_off_port(&[PUT]);
    // Callbacks fire, as after iocInit.
    base.own_interrupts(InterruptGate::opened());
    let own = Arc::new(OnceLock::new());
    let (keeps, kept) = channel();
    let device = Device {
        base,
        own: Arc::clone(&own),
        keeps,
    };
    let (runtime, _thread) =
        create_port_runtime_unclaimed(device, RuntimeConfig::default()).unwrap();
    let handle = runtime.port_handle().clone();
    assert!(own.set(handle.clone()).is_ok());
    Port {
        handle,
        runtime,
        kept,
    }
}

fn blocking(name: &str) -> Port {
    port(
        name,
        PortFlags {
            can_block: true,
            ..PortFlags::default()
        },
    )
}

type Process = Box<dyn FnOnce(&mut dyn PortCalls) + Send>;
type NotRun = Box<dyn FnOnce(Unrun) + Send>;

/// A request whose code is given to it, run once.
struct Body {
    process: Mutex<Option<Process>>,
    unrun: Mutex<Option<NotRun>>,
    done: Mutex<Sender<()>>,
}

impl CellBody for Body {
    fn process(&self, port: &mut dyn PortCalls) {
        let process = self.process.lock().unwrap().take();
        process.expect("it runs once")(port);
    }
    fn unrun(&self, why: Unrun) {
        let unrun = self.unrun.lock().unwrap().take();
        unrun.expect("it ends once")(why);
    }
    fn done(self: Arc<Self>) {
        let _ = self.done.lock().unwrap().send(());
    }
}

impl Port {
    /// Queues the code, for `user`'s parameter and address.
    fn queue(
        &self,
        user: AsynUser,
        process: impl FnOnce(&mut dyn PortCalls) + Send + 'static,
        unrun: impl FnOnce(Unrun) + Send + 'static,
    ) -> (Arc<RequestCell>, Receiver<()>) {
        let (done, ended) = channel();
        let cell = self.handle.new_cell(Arc::new(Body {
            process: Mutex::new(Some(Box::new(process))),
            unrun: Mutex::new(Some(Box::new(unrun))),
            done: Mutex::new(done),
        }));
        self.handle.queue_request(&cell, &user).unwrap();
        (cell, ended)
    }

    /// Runs `process` as one request and returns what it does.
    fn run<R: Send + 'static>(
        &self,
        user: AsynUser,
        process: impl FnOnce(&mut dyn PortCalls) -> R + Send + 'static,
    ) -> R {
        let (tx, result) = channel();
        let (_cell, ended) = self.queue(
            user,
            move |port| drop(tx.send(process(port))),
            |why| panic!("the request did not run: {why:?}"),
        );
        ended.recv_timeout(FACT_BUDGET).expect("no end of the run");
        result.try_recv().expect("the run panicked")
    }
}

/// `drvUserCreate` as a record's put calls it, on a thread of its own.
fn create(handle: &PortHandle, name: &str, addr: i32) -> Receiver<AsynResult<DrvUserInfo>> {
    let (tx, created) = channel();
    let handle = handle.clone();
    let req = DrvUserRequest::new(name, addr);
    std::thread::spawn(move || tx.send(handle.drv_user_create_blocking(&req)));
    created
}

fn answer<T>(of: &Receiver<T>) -> T {
    of.recv_timeout(FACT_BUDGET).expect("no answer")
}

fn read(port: &mut dyn PortCalls, reason: usize) -> i32 {
    let result = port.call(&mut RequestOp::Int32Read, AsynUser::new(reason));
    result.unwrap().int_val.unwrap()
}

fn write(port: &mut dyn PortCalls, reason: usize, value: i32) -> AsynResult<()> {
    let mut op = RequestOp::Int32Write { value };
    port.call(&mut op, AsynUser::new(reason)).map(drop)
}

#[test]
fn a_run_waits_for_a_creator_and_goes_on_with_what_it_made() {
    let port = blocking("CREATES");
    let handle = port.handle.clone();
    let values = port.run(AsynUser::new(VAL), move |port| {
        write(port, VAL, 3).unwrap();
        let first = answer(&create(&handle, "FIRST", 0)).unwrap().reason;
        let made = read(port, first);
        // Two at once, one of them for a parameter that is there by now.
        let two = [create(&handle, "FIRST", 0), create(&handle, "SECOND", 0)];
        let [again, second] = two.map(|created| answer(&created).unwrap().reason);
        assert_eq!(again, first);
        [made, read(port, second), read(port, VAL)]
    });
    assert_eq!(values, [5, 5, 3]);
}

/// The caller has the driver's own refusal at once, and the run goes on.
#[test]
fn a_creator_that_fails_leaves_the_run_as_it_was() {
    let port = blocking("CREATEFAILS");
    let handle = port.handle.clone();
    let (errors, value) = port.run(AsynUser::new(VAL), move |port| {
        write(port, VAL, 3).unwrap();
        let errors = [("UNKNOWN", 0), ("PANIC", 0), ("OWN", 0)]
            .map(|(name, addr)| answer(&create(&handle, name, addr)).unwrap_err());
        (errors, read(port, VAL))
    });
    let [unknown, panic, own] = errors.map(|e| e.to_string());
    assert!(unknown.contains("UNKNOWN"), "{unknown}");
    assert!(panic.contains("panicked"), "{panic}");
    assert!(own.contains("holding its driver"), "{own}");
    assert_eq!(value, 3);
}

/// Nothing else that waits for the port has it before the run's end: C keeps
/// `synchronousLock` over the whole callback (asynManager.c:909, :1800).
#[test]
fn only_a_creator_comes_between() {
    let port = blocking("CREATEONLY");
    let handle = port.handle.clone();
    let (tx, order) = channel();
    let (queued, runs) = (tx.clone(), tx.clone());
    let (other, other_ended) = {
        let (done, ended) = channel();
        let body = Body {
            process: Mutex::new(Some(Box::new(move |_| queued.send("request").unwrap()))),
            unrun: Mutex::new(None),
            done: Mutex::new(done),
        };
        (port.handle.new_cell(Arc::new(body)), ended)
    };
    let (locks, locked) = channel();
    port.run(AsynUser::new(VAL), move |port| {
        read(port, VAL);
        handle.queue_request(&other, &AsynUser::new(VAL)).unwrap();
        let asked = handle.try_submit(RequestOp::Int32Read, AsynUser::new(VAL));
        let (locker, tx) = (handle.clone(), runs.clone());
        std::thread::spawn(move || {
            let held = locker.lock_port_blocking(AsynUser::default(), move |_| {
                tx.send("lockPort").unwrap();
            });
            let _ = locks.send((held, asked));
        });
        for name in ["A", "B", "C"] {
            answer(&create(&handle, name, 0)).unwrap();
            read(port, VAL);
        }
        runs.send("run").unwrap();
    });
    let (held, asked) = answer(&locked);
    held.unwrap();
    asked.unwrap().wait_blocking(FACT_BUDGET).unwrap();
    answer(&other_ended);
    drop(tx);
    let order: Vec<_> = order.iter().collect();
    assert_eq!(order[0], "run", "{order:?}");
    assert_eq!(order.len(), 3);
}

/// A device that is not connected: the port's thread tells the request so,
/// and what it does then may wait for a creator too.
#[test]
fn a_refused_request_waits_for_a_creator() {
    let port = port(
        "CREATEREFUSED",
        PortFlags {
            can_block: true,
            multi_device: true,
            ..PortFlags::default()
        },
    );
    port.handle.set_auto_connect(1, false).unwrap();
    port.handle.disconnect_addr_blocking(1).unwrap();
    let handle = port.handle.clone();
    let (tx, told) = channel();
    let (_cell, ended) = port.queue(
        AsynUser::new(VAL).with_addr(1),
        |_| panic!("the device is not connected"),
        move |why| {
            let created = create(&handle, "FIRST", 0).recv_timeout(FACT_BUDGET);
            let _ = tx.send((format!("{why:?}"), created));
        },
    );
    ended
        .recv_timeout(FACT_BUDGET * 2)
        .expect("no end of the request");
    let (why, created) = told.try_recv().unwrap();
    assert_eq!(why, "TimedOut");
    assert!(created.expect("the creator waits").is_ok());
}

/// The port ends with a request queued: what that does when it is told may
/// wait for a creator, whom the port refuses.
#[test]
fn a_port_that_ends_refuses_a_creator_first() {
    let port = blocking("CREATEENDS");
    let (go, gone) = channel::<()>();
    let (runs, running) = channel();
    let (_first, _) = port.queue(
        AsynUser::new(VAL),
        move |_| {
            runs.send(()).unwrap();
            let _ = gone.recv();
        },
        |_| (),
    );
    answer(&running);
    let handle = port.handle.clone();
    let (tx, told) = channel();
    let (_cell, _ended) = port.queue(
        AsynUser::new(VAL),
        |_| panic!("the port ends before it"),
        move |why| {
            let created = create(&handle, "FIRST", 0).recv_timeout(FACT_BUDGET);
            let _ = tx.send((format!("{why:?}"), created));
        },
    );
    port.runtime.shutdown();
    drop(go);
    let (why, created) = told.recv_timeout(FACT_BUDGET * 2).expect("never told");
    assert!(why.starts_with("Refused"), "{why}");
    assert!(created.expect("the creator waits").is_err());
}

/// A write that leaves its work, in the middle of a run: the work and its
/// finish are the write's, whoever creates between two of them.
#[test]
fn a_write_that_leaves_the_port_is_done_before_the_next_call() {
    let port = blocking("CREATELEAVES");
    // On the port's own thread, and on a helper's.
    for reason in [VAL, PUT] {
        let read_back = port.run(AsynUser::new(reason), |port| {
            [7, 8].map(|value| {
                write(port, PUT, value).unwrap();
                read(port, VAL)
            })
        });
        assert_eq!(read_back, [7, 8], "for reason {reason}");
    }
}

/// The same with a creator between the write and the read.
#[test]
fn a_creator_leaves_a_writes_work_to_it() {
    let port = blocking("CREATEWORK");
    for reason in [VAL, PUT] {
        let handle = port.handle.clone();
        let read_back = port.run(AsynUser::new(reason), move |port| {
            [7, 8].map(|value| {
                let before = create(&handle, "BEFORE", 0);
                write(port, PUT, value).unwrap();
                answer(&before).unwrap();
                answer(&create(&handle, "AFTER", 0)).unwrap();
                read(port, VAL)
            })
        });
        assert_eq!(read_back, [7, 8], "for reason {reason}");
    }
}

/// An answer kept for work another thread still does stays the write's, past a
/// creator: it goes out once that work, here VAL's callbacks, is done.
#[test]
fn a_creator_leaves_a_writes_kept_answer_to_it() {
    let port = blocking("CREATEKEPT");
    let (tx, fired) = channel();
    let of_val = InterruptFilter {
        reason: Some(VAL),
        ..InterruptFilter::default()
    };
    let _listens = port
        .handle
        .interrupts()
        .register_sync_callback(of_val, move |heard| drop(tx.send(heard.value.clone())))
        .unwrap();
    // On the port's own thread, and on a helper's.
    for (reason, value) in [(VAL, 7), (PUT, 8)] {
        let handle = port.handle.clone();
        let (_cell, ended) = port.queue(
            AsynUser::new(reason),
            move |port| {
                write(port, KEEP, value).unwrap();
                answer(&create(&handle, "AFTER", 0)).unwrap();
            },
            |why| panic!("the request did not run: {why:?}"),
        );
        let kept = answer(&port.kept);
        // It has the port after the whole request, creator included.
        port.handle.write_int32_blocking(VAL, 0, value).unwrap();
        let heard = fired.try_recv();
        assert!(
            matches!(heard, Ok(ParamValue::Int32(v)) if v == value),
            "{heard:?}"
        );
        let early = ended.try_recv();
        assert_eq!(early, Err(TryRecvError::Empty), "for reason {reason}");
        drop(kept);
        answer(&ended);
        port.handle.read_int32_blocking(VAL, 0).unwrap();
        let again = ended.try_recv();
        assert_eq!(again, Err(TryRecvError::Empty), "for reason {reason}");
    }
}

/// A port without ASYN_CANBLOCK runs the request on its caller's thread, and
/// a creator there is a caller as any other: it has the port after the run.
#[test]
fn on_a_port_that_cannot_block_a_creator_waits_for_the_run() {
    let port = port("CREATESYNC", PortFlags::default());
    let handle = port.handle.clone();
    let (value, created) = port.run(AsynUser::new(VAL), move |port| {
        write(port, VAL, 3).unwrap();
        let created = create(&handle, "FIRST", 0);
        (read(port, VAL), created)
    });
    assert_eq!(value, 3);
    assert!(answer(&created).is_ok());
}

#[test]
fn a_creator_on_a_port_that_is_gone_is_refused() {
    let port = blocking("CREATEGONE");
    port.runtime.shutdown_and_wait();
    let error: AsynError = answer(&create(&port.handle, "FIRST", 0)).unwrap_err();
    assert!(error.to_string().contains("CREATEGONE"), "{error}");
}
