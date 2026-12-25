//! C simDetector's `simTask` (simDetector.cpp:729-880): the acquire, exposure,
//! readout and period states a simulated detector's thread walks through,
//! with what computes a frame supplied by a [`FrameSource`].

use std::future::Future;
use std::sync::Arc;
use std::time::Instant;

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamValue;
use asyn_rs::port_handle::{CallbacksAfter, CallbacksGate, PortHandle};
use asyn_rs::request::{DriverCall, ParamSetValue, RequestOp, SectionScope};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::time::duration_from_secs;

use crate::driver::{ADStatus, ImageMode};
use crate::ndarray_pool::{DriverPool, PublishedArray};
use crate::params::ADBaseParams;
use crate::plugin::channel::ArrayPublisher;
use crate::runtime as rt;
use crate::timestamp::EpicsTimestamp;

/// simDetector.cpp's `MIN_DELAY`, the exposure wait when the frame took
/// longer than AcquireTime.
pub const MIN_DELAY_SECS: f64 = 1e-5;

/// What the driver's `writeInt32(ADAcquire)` signals: C's `startEventId_`
/// and `stopEventId_`.
pub enum AcqCommand {
    Start,
    Stop,
}

/// What ended a wait before its time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interrupt {
    /// Acquire was set to 0; the port is still up.
    Stop,
    /// The command channel closed: the port is being torn down, so nothing
    /// more is written to it.
    Shutdown,
}

/// The commands the driver accepted. A start accepted during a run is kept
/// for its end; a stop takes back every start accepted before it.
struct Commands {
    rx: rt::CommandReceiver<AcqCommand>,
    start: bool,
}

impl Commands {
    /// The next start.
    async fn started(&mut self) -> Result<(), Interrupt> {
        while !std::mem::take(&mut self.start) {
            match self.rx.recv().await {
                Some(command) => self.start = matches!(command, AcqCommand::Start),
                None => return Err(Interrupt::Shutdown),
            }
        }
        Ok(())
    }

    /// Takes every command accepted so far.
    fn poll(&mut self) -> Result<(), Interrupt> {
        let mut seen = Ok(());
        loop {
            match self.rx.try_recv() {
                Ok(AcqCommand::Start) => self.start = true,
                Ok(AcqCommand::Stop) => {
                    self.start = false;
                    seen = Err(Interrupt::Stop);
                }
                Err(rt::TryRecvError::Empty) => return seen,
                Err(rt::TryRecvError::Disconnected) => return Err(Interrupt::Shutdown),
            }
        }
    }

    /// Waits `secs` for the stop.
    async fn wait(&mut self, secs: f64) -> Result<(), Interrupt> {
        let stop = async {
            loop {
                match self.rx.recv().await {
                    Some(AcqCommand::Start) => self.start = true,
                    Some(AcqCommand::Stop) => {
                        self.start = false;
                        return Interrupt::Stop;
                    }
                    None => return Interrupt::Shutdown,
                }
            }
        };
        rt::timeout(duration_from_secs(secs), stop)
            .await
            .map_or(Ok(()), Err)
    }
}

/// The parameters `simTask` reads at the top of a frame (:762-765).
#[derive(Debug, Clone, Copy)]
pub struct FrameTiming {
    pub image_mode: ImageMode,
    pub acquire_time: f64,
    pub acquire_period: f64,
}

/// The outcome of [`FrameSource::compute`].
pub enum Computed {
    /// The image, left in `pArrays[0]`.
    Frame(PublishedArray),
    /// The pool refused a buffer. The frame is not read out; it is computed
    /// again once its AcquireTime and AcquirePeriod are out.
    Refused,
    /// A frame whose computing is the exposure saw the stop.
    Interrupted(Interrupt),
}

/// What a frame computes with: the driver's pool and port, and the stop
/// channel for a source whose computing spans the exposure.
pub struct FrameIo<'a> {
    pub pool: &'a DriverPool,
    pub port_handle: &'a PortHandle,
    /// The frame's start, which AcquireTime is counted from.
    pub start: Instant,
    commands: &'a mut Commands,
}

impl FrameIo<'_> {
    /// A stop written since the frame began, without waiting for one.
    pub fn poll_stop(&mut self) -> Option<Interrupt> {
        self.commands.poll().err()
    }
}

/// A detector's `computeImage` and the parameters it reads.
pub trait FrameSource {
    type Config;

    /// The frame's parameters, read under one hold of the port.
    fn read_config(
        &mut self,
        port_handle: &PortHandle,
    ) -> impl Future<Output = AsynResult<Self::Config>>;

    fn timing(config: &Self::Config) -> FrameTiming;

    /// Computes the image into `pArrays[0]`.
    fn compute(
        &mut self,
        config: &mut Self::Config,
        io: &mut FrameIo<'_>,
    ) -> impl Future<Output = Computed>;

    /// Parameters the driver posts with the readout counters.
    fn readout_params(&self, _params: &mut Vec<ParamSetValue>) {}
}

/// The task's half of the port: where it posts and what it publishes to.
pub struct AcquireTask {
    pub acq_rx: rt::CommandReceiver<AcqCommand>,
    pub port_handle: PortHandle,
    pub publisher: ArrayPublisher,
    pub ad: ADBaseParams,
    pub pool: DriverPool,
}

fn int32(reason: usize, value: i32) -> ParamSetValue {
    ParamSetValue::new(reason, 0, ParamValue::Int32(value))
}

/// What `simTask` reads at readout (:813-816).
struct Counters {
    image_counter: i32,
    num_images_counter: i32,
    num_images: i32,
    array_callbacks: bool,
}

/// C's `lock()`: until the hold drops, the port runs only what its scope
/// asks, and every other request waits its turn.
fn hold(gate: &mut CallbacksGate) -> Result<CallbacksAfter<'_>, Interrupt> {
    let updates = gate.updates();
    gate.open(0, None, updates, SectionScope::default())
        .map_err(|_| Interrupt::Shutdown)
}

impl AcquireTask {
    /// `simTask`: runs until the command channel closes.
    pub async fn run<S: FrameSource>(self, mut source: S) {
        let mut gate = self.port_handle.callbacks_gate();
        let mut task = Task {
            commands: Commands {
                rx: self.acq_rx,
                start: false,
            },
            port_handle: self.port_handle,
            publisher: self.publisher,
            ad: self.ad,
            pool: self.pool,
        };
        while task.commands.started().await.is_ok() {
            if task.acquire(&mut gate, &mut source).await == Err(Interrupt::Shutdown) {
                return;
            }
        }
    }
}

struct Task {
    commands: Commands,
    port_handle: PortHandle,
    publisher: ArrayPublisher,
    ad: ADBaseParams,
    pool: DriverPool,
}

impl Task {
    /// `setIntegerParam`s followed by `callParamCallbacks`.
    async fn post(&self, what: &str, params: Vec<ParamSetValue>) {
        if let Err(e) = self.port_handle.set_params_and_notify(0, params).await {
            epics_libcom_rs::stderr_println!("set_params_and_notify error ({what}): {e}");
        }
    }

    async fn post_status(&self, status: ADStatus) {
        self.post("status", vec![int32(self.ad.status, status as i32)])
            .await;
    }

    fn message(&self, text: &str) -> ParamSetValue {
        ParamSetValue::new(
            self.ad.status_message,
            0,
            ParamValue::Octet(Arc::from(text.as_bytes())),
        )
    }

    /// Ends the run on a stop, with the status it leaves (:792-800,
    /// :867-875). The driver has stored Acquire 0 already.
    async fn unless_stopped(
        &self,
        seen: Result<(), Interrupt>,
        image_mode: ImageMode,
    ) -> Result<(), Interrupt> {
        if seen == Err(Interrupt::Stop) {
            self.post_status(if image_mode == ImageMode::Continuous {
                ADStatus::Idle
            } else {
                ADStatus::Aborted
            })
            .await;
        }
        seen
    }

    /// Waits `secs` for the stop.
    async fn wait(&mut self, secs: f64, image_mode: ImageMode) -> Result<(), Interrupt> {
        let seen = self.commands.wait(secs).await;
        self.unless_stopped(seen, image_mode).await
    }

    /// The first request of a hold: once the port answers it, every command
    /// the driver accepted is in the channel, and no client's follows.
    async fn counters(&self) -> Result<Counters, Interrupt> {
        let ad = self.ad;
        let slot = Arc::new(parking_lot::Mutex::new(None));
        let read = slot.clone();
        let call = DriverCall::new(move |driver| {
            let base = driver.base_mut();
            let get = |reason| base.get_int32_param(reason, 0).unwrap_or(0);
            *read.lock() = Some(Counters {
                image_counter: get(ad.base.array_counter),
                num_images_counter: get(ad.num_images_counter),
                num_images: get(ad.num_images),
                array_callbacks: get(ad.base.array_callbacks) != 0,
            });
        });
        let ran = self
            .port_handle
            .submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await;
        match (ran, slot.lock().take()) {
            (Ok(_), Some(counters)) => Ok(counters),
            _ => Err(Interrupt::Shutdown),
        }
    }

    /// Ends the run, in a hold: Acquire 0, unless a start waits, whose run
    /// then follows this one.
    async fn finish(&mut self, status: ADStatus, message: &str) -> Result<(), Interrupt> {
        if self.commands.poll() == Err(Interrupt::Shutdown) {
            return Err(Interrupt::Shutdown);
        }
        if !self.commands.start {
            // The status has its callbacks before Acquire (:845-851).
            self.post(
                "acquisition done",
                vec![self.message(message), int32(self.ad.status, status as i32)],
            )
            .await;
            self.post("acquisition done", vec![int32(self.ad.acquire, 0)])
                .await;
        }
        Ok(())
    }

    /// One run, from the start to its last frame or the stop.
    async fn acquire<S: FrameSource>(
        &mut self,
        gate: &mut CallbacksGate,
        source: &mut S,
    ) -> Result<(), Interrupt> {
        self.post(
            "acquire start",
            vec![
                self.message("Acquiring data"),
                int32(self.ad.num_images_counter, 0),
            ],
        )
        .await;
        let mut config = None;

        loop {
            let start = Instant::now();
            if let Ok(fresh) = source.read_config(&self.port_handle).await {
                config = Some(fresh);
            }
            let Some(config) = config.as_mut() else {
                let hold = hold(gate)?;
                return hold.scope().run(self.give_up()).await;
            };
            let timing = S::timing(config);
            self.post_status(ADStatus::Acquire).await;

            let mut io = FrameIo {
                pool: &self.pool,
                port_handle: &self.port_handle,
                start,
                commands: &mut self.commands,
            };
            let frame = match source.compute(config, &mut io).await {
                Computed::Frame(frame) => frame,
                // simTask tries the frame again, still in Acquire (:776-777);
                // the retry waits out the frame's time, so a stop ends it.
                Computed::Refused => {
                    let slot = timing.acquire_time.max(timing.acquire_period);
                    let delay = slot - start.elapsed().as_secs_f64();
                    self.wait(delay.max(MIN_DELAY_SECS), timing.image_mode)
                        .await?;
                    continue;
                }
                Computed::Interrupted(interrupt) => {
                    return self.unless_stopped(Err(interrupt), timing.image_mode).await;
                }
            };

            let delay = timing.acquire_time - start.elapsed().as_secs_f64();
            self.wait(delay.max(MIN_DELAY_SECS), timing.image_mode)
                .await?;

            // simTask's lock, from the exposure's end to the next wait
            // (:791, :865), blocking plugins included.
            let hold = hold(gate)?;
            let more = hold
                .scope()
                .run(self.read_out(source, frame, timing.image_mode))
                .await?;
            drop(hold);
            if !more {
                return Ok(());
            }

            let delay = timing.acquire_period - start.elapsed().as_secs_f64();
            if delay >= 0.0 {
                self.post_status(ADStatus::Waiting).await;
                self.wait(delay, timing.image_mode).await?;
            }
        }
    }

    /// The run has no parameters to acquire with.
    async fn give_up(&mut self) -> Result<(), Interrupt> {
        self.counters().await?;
        self.finish(ADStatus::Error, "Error reading the acquisition parameters")
            .await
    }

    /// Reads the exposed frame out and delivers it, in a hold, and ends the
    /// run after its last one. Whether another frame follows.
    async fn read_out<S: FrameSource>(
        &mut self,
        source: &S,
        frame: PublishedArray,
        image_mode: ImageMode,
    ) -> Result<bool, Interrupt> {
        let counters = self.counters().await?;
        // The driver has stored Acquire 0 with the stop: no image after it.
        let seen = self.commands.poll();
        self.unless_stopped(seen, image_mode).await?;
        let image_counter = counters.image_counter.wrapping_add(1);
        let num_images_counter = counters.num_images_counter.wrapping_add(1);

        self.post_status(ADStatus::Readout).await;
        // C updateTimeStamps (asynNDArrayDriver.cpp:832-836): the frame
        // and the callbacks after it carry the port's updated stamp.
        let stamp: EpicsTimestamp = self
            .port_handle
            .update_time_stamp()
            .await
            .unwrap_or_else(|_| std::time::SystemTime::now())
            .into();
        // computeImage posts the converted array's size beside it
        // (simDetector.cpp:709-712).
        let info = frame.info();
        let base = &self.ad.base;
        let mut params = vec![
            int32(base.array_counter, image_counter),
            int32(self.ad.num_images_counter, num_images_counter),
            int32(base.array_size_x, info.x_size as i32),
            int32(base.array_size_y, info.y_size as i32),
            int32(base.array_size, info.total_bytes as i32),
            ParamSetValue::new(base.timestamp_rbv, 0, ParamValue::Float64(stamp.as_f64())),
            int32(base.epics_ts_sec, stamp.sec as i32),
            int32(base.epics_ts_nsec, stamp.nsec as i32),
        ];
        source.readout_params(&mut params);
        self.post("frame update", params).await;

        let attributes = self
            .pool
            .owner()
            .evaluate_attributes()
            .await
            .unwrap_or_else(|e| {
                epics_libcom_rs::stderr_println!("getAttributes error: {e}");
                None
            });
        // simTask stamps pArrays[0] in place (:822-828). A copy the pool
        // refused leaves the counted frame unpublished.
        let stamped = self.pool.owner().refill(0, frame, |frame| {
            frame.set_unique_id(image_counter);
            frame.update_time_stamps(stamp);
            if let Some(attributes) = &attributes {
                frame.attributes_mut().copy_from(attributes);
            }
        });
        if let Ok(frame) = stamped
            && counters.array_callbacks
        {
            self.publisher.publish(frame).await;
        }

        if image_mode == ImageMode::Single
            || (image_mode == ImageMode::Multiple && num_images_counter >= counters.num_images)
        {
            self.finish(ADStatus::Idle, "Waiting for acquisition")
                .await?;
            return Ok(false);
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::mpsc;
    use std::time::Duration;

    use asyn_rs::error::AsynError;
    use asyn_rs::interfaces::InterfaceMask;
    use asyn_rs::port::{PortDriver, PortDriverBase};
    use asyn_rs::port_handle::AsyncCompletionHandle;
    use asyn_rs::registry::PortRegistry;
    use asyn_rs::runtime::config::RuntimeConfig;
    use asyn_rs::runtime::port::{PortRuntimeHandle, create_port_runtime};
    use fact_budget::FACT_BUDGET;

    use crate::driver::ADDriverBase;
    use crate::ndarray::{NDDataType, NDDimension};
    use crate::plugin::channel::{NDArrayOutput, ndarray_channel};
    use crate::plugin::runtime::ASYN_CANBLOCK;

    /// An exposure or period only a stop ends.
    const FOREVER: f64 = 1000.0;
    const STOPS_AND_STARTS: [&[i32]; 4] = [&[0], &[1], &[0, 1], &[1, 0]];

    struct Det {
        ad: ADDriverBase,
        commands: rt::CommandSender<AcqCommand>,
    }

    impl PortDriver for Det {
        fn base(&self) -> &PortDriverBase {
            &self.ad.port_base
        }

        fn base_mut(&mut self) -> &mut PortDriverBase {
            &mut self.ad.port_base
        }

        /// Acquire as simDetector.cpp:905-920.
        fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
            let acquire = self.ad.params.acquire;
            assert_eq!(user.reason, acquire);
            let base = &mut self.ad.port_base;
            let acquiring = base.get_int32_param(acquire, 0)?;
            base.set_int32_param(acquire, 0, value)?;
            let command = match (value != 0, acquiring != 0) {
                (true, false) => Some(AcqCommand::Start),
                (false, true) => Some(AcqCommand::Stop),
                _ => None,
            };
            if let Some(command) = command {
                let _ = self.commands.try_send(command);
            }
            base.call_param_callbacks(0)
        }
    }

    /// Holds whoever passes `at` for the `nth` time until the test lets go.
    struct Gate {
        at: At,
        nth: AtomicUsize,
        reached: mpsc::Sender<()>,
        go: parking_lot::Mutex<mpsc::Receiver<()>>,
    }

    impl Gate {
        fn new(at: At, nth: usize) -> (Self, mpsc::Receiver<()>, mpsc::Sender<()>) {
            let (reached, reaches) = mpsc::channel();
            let (let_go, go) = mpsc::channel();
            let gate = Self {
                at,
                nth: AtomicUsize::new(nth),
                reached,
                go: parking_lot::Mutex::new(go),
            };
            (gate, reaches, let_go)
        }

        fn pass(&self, here: At) {
            if self.at == here && self.nth.fetch_sub(1, Ordering::Relaxed) == 1 {
                self.reached.send(()).unwrap();
                let _ = self.go.lock().recv();
            }
        }
    }

    /// The parameters of the frames that begin from now on; `None` cannot be
    /// read.
    #[derive(Clone)]
    struct Timing(Arc<parking_lot::Mutex<Option<FrameTiming>>>);

    impl Timing {
        fn set(&self, acquire_time: f64) {
            self.0.lock().as_mut().unwrap().acquire_time = acquire_time;
        }
    }

    struct Frames {
        timing: Timing,
        gate: Arc<Gate>,
        panics: Arc<AtomicBool>,
    }

    impl FrameSource for Frames {
        type Config = FrameTiming;

        async fn read_config(&mut self, _: &PortHandle) -> AsynResult<FrameTiming> {
            (*self.timing.0.lock()).ok_or(AsynError::ParamUndefined(0))
        }

        fn timing(config: &FrameTiming) -> FrameTiming {
            *config
        }

        async fn compute(&mut self, _: &mut FrameTiming, io: &mut FrameIo<'_>) -> Computed {
            self.gate.pass(At::Exposure);
            let pool = io.pool;
            let frame = pool.owner().replace_array(0, || {
                pool.alloc(vec![NDDimension::new(4)], NDDataType::UInt8)
                    .ok()
            });
            Computed::Frame(frame.unwrap())
        }

        fn readout_params(&self, _: &mut Vec<ParamSetValue>) {
            self.gate.pass(At::Readout);
            assert!(!self.panics.load(Ordering::Relaxed), "a driver's bug");
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    enum At {
        Exposure,
        Readout,
        Plugin,
        /// Just after the last frame; the period of a Continuous run.
        After,
    }

    /// A detector with one blocking plugin.
    struct Rig {
        runtime: PortRuntimeHandle,
        port: PortHandle,
        ad: ADBaseParams,
        timing: Timing,
        panics: Arc<AtomicBool>,
        /// Each delivered image's id and the Acquire it was delivered with.
        images: Arc<parking_lot::Mutex<Vec<(i32, i32)>>>,
        reached: mpsc::Receiver<()>,
        let_go: mpsc::Sender<()>,
        task: Option<std::thread::JoinHandle<()>>,
    }

    impl Rig {
        /// The gate stands `at` the `nth` frame.
        fn new(name: &str, image_mode: ImageMode, at: At, nth: usize) -> Self {
            let (commands, acq_rx) = rt::command_channel(16);
            let none = InterfaceMask::NONE;
            let mut ad = ADDriverBase::new(name, 1, 1_000_000, ASYN_CANBLOCK, none, none).unwrap();
            let p = ad.params;
            let pool = ad.pool.clone();
            for (param, value) in [(p.num_images, 2), (p.base.array_callbacks, 1)] {
                ad.port_base.set_int32_param(param, 0, value).unwrap();
            }
            let claim = PortRegistry::new().claim(name).unwrap();
            let (runtime, _actor) =
                create_port_runtime(&claim, Det { ad, commands }, RuntimeConfig::default())
                    .unwrap();
            let port = runtime.port_handle().clone();

            let (gate, reached, let_go) = Gate::new(at, nth);
            let gate = Arc::new(gate);
            let (mut sender, mut plugin) = ndarray_channel("PLUGIN", 1);
            sender.set_mode_flags(
                Arc::new(AtomicBool::new(true)),
                Arc::new(AtomicBool::new(true)),
            );
            let mut output = NDArrayOutput::new();
            output.add(sender);
            let images = Arc::new(parking_lot::Mutex::new(Vec::new()));
            let (delivered, driver, busy) = (images.clone(), port.clone(), gate.clone());
            std::thread::spawn(move || {
                rt::block_on_for_thread(async move {
                    while let Some(message) = plugin.recv_msg().await {
                        busy.pass(At::Plugin);
                        let acquire = message.scope.run(driver.read_int32(p.acquire, 0)).await;
                        let id = message.array.array().unique_id;
                        delivered.lock().push((id, acquire.unwrap_or(-1)));
                    }
                })
            });

            let timing = Timing(Arc::new(parking_lot::Mutex::new(Some(FrameTiming {
                image_mode,
                acquire_time: 0.0,
                acquire_period: if at == At::After && image_mode == ImageMode::Continuous {
                    FOREVER
                } else {
                    0.0
                },
            }))));
            let panics = Arc::new(AtomicBool::new(false));
            let frames = Frames {
                timing: timing.clone(),
                gate,
                panics: panics.clone(),
            };
            let task = AcquireTask {
                acq_rx,
                port_handle: port.clone(),
                publisher: ArrayPublisher::new(Arc::new(parking_lot::Mutex::new(output))),
                ad: p,
                pool,
            };
            let task = std::thread::spawn(move || rt::block_on_for_thread(task.run(frames)));
            Self {
                runtime,
                port,
                ad: p,
                timing,
                panics,
                images,
                reached,
                let_go,
                task: Some(task),
            }
        }

        /// Queues the writes as clients do, waiting for none.
        fn queue(&self, values: &[i32]) -> Vec<AsyncCompletionHandle> {
            let write = |&value| {
                let user = AsynUser::new(self.ad.acquire);
                self.port
                    .try_submit(RequestOp::Int32Write { value }, user)
                    .unwrap()
            };
            values.iter().map(write).collect()
        }

        /// The driver has run the writes.
        fn accepted(&self, writes: Vec<AsyncCompletionHandle>) {
            for write in writes {
                write.wait_blocking(FACT_BUDGET).unwrap();
            }
        }

        fn read(&self, param: usize) -> i32 {
            self.port.read_int32_blocking(param, 0).unwrap()
        }

        /// Acquire, AcquireBusy and the status, under one hold.
        fn state(&self) -> (i32, i32, i32) {
            let ad = self.ad;
            self.port
                .with_driver_blocking(move |det: &mut Det| {
                    let get = |param| det.ad.port_base.get_int32_param(param, 0).unwrap();
                    (get(ad.acquire), get(ad.acquire_busy), get(ad.status))
                })
                .unwrap()
        }

        fn wait_until(&self, what: &str, done: impl Fn() -> bool) {
            let deadline = epics_libcom_rs::runtime::time::deadline_from_now(FACT_BUDGET);
            while !done() {
                assert!(
                    Instant::now() < deadline,
                    "{what}: {:?}, images {:?}",
                    self.state(),
                    self.images.lock()
                );
                std::thread::sleep(Duration::from_millis(1));
            }
        }

        fn ends(&self, what: &str, status: ADStatus, images: usize) {
            self.wait_until(what, || {
                self.state() == (0, 0, status as i32) && self.images.lock().len() >= images
            });
            let ids: Vec<_> = self.images.lock().iter().map(|image| image.0).collect();
            assert_eq!(ids, (1..=images as i32).collect::<Vec<_>>(), "{what}");
        }
    }

    /// A run ends in one hold that sees every command accepted before it:
    /// what a client writes during the last readout, or its plugins' work, is
    /// served after the run's Acquire 0, and no image comes with Acquire 0.
    #[test]
    fn a_stop_or_start_is_served_before_the_run_s_end_or_after_it() {
        let modes = [
            (ImageMode::Single, 1),
            (ImageMode::Multiple, 2),
            (ImageMode::Continuous, 1),
        ];
        let places = [At::Exposure, At::Readout, At::Plugin, At::After];
        std::thread::scope(|cases| {
            for (mode, frames) in modes {
                for at in places {
                    cases.spawn(move || {
                        for values in STOPS_AND_STARTS {
                            one_case(mode, frames, at, values);
                        }
                    });
                }
            }
        });
    }

    fn one_case(mode: ImageMode, frames: usize, at: At, values: &[i32]) {
        let what = format!("{mode:?}, {values:?} at the {at:?}");
        let rig = Rig::new("ACQEND", mode, at, frames);
        let continuous = mode == ImageMode::Continuous;
        let (stops, restarts) = (values.contains(&0), values == [0, 1]);
        rig.write_start();
        match at {
            At::Exposure | At::Readout | At::Plugin => {
                rig.reached.recv_timeout(FACT_BUDGET).unwrap();
            }
            At::After if continuous => {
                rig.wait_until(&what, || rig.state() == (1, 1, ADStatus::Waiting as i32))
            }
            At::After => rig.ends(&what, ADStatus::Idle, frames),
        }
        // A run the last stop ends is ended by nothing else.
        let ends_stopped = values.last() == Some(&0);
        rig.timing.set(if ends_stopped { FOREVER } else { 0.0 });
        let writes = rig.queue(values);
        if at == At::Exposure {
            rig.accepted(writes);
            rig.let_go.send(()).unwrap();
        } else {
            let _ = rig.let_go.send(());
            rig.accepted(writes);
        }

        // The images of the run the commands found, and of the one they start.
        let first = match (at, stops) {
            (At::Exposure, true) => frames - 1,
            _ => frames,
        };
        let mut images = first;
        let idle_before = !continuous && at != At::Exposure;
        let mut status = ADStatus::Idle;
        if ends_stopped {
            let aborted = match at {
                At::Exposure => true,
                _ => values == [1, 0],
            };
            if aborted && !continuous {
                status = ADStatus::Aborted;
            }
        } else if continuous {
            // A start leaves the period it came in as it is.
            if at != At::After || restarts {
                rig.wait_until(&what, || {
                    rig.images.lock().len() > images && rig.state().0 == 1
                });
            }
            rig.timing.set(FOREVER);
            rig.accepted(rig.queue(&[0]));
            rig.wait_until(&what, || rig.state() == (0, 0, ADStatus::Idle as i32));
            images = rig.images.lock().len();
        } else if restarts || idle_before {
            images += frames;
        }
        rig.ends(&what, status, images);

        // No command is left behind: the next start gives one run.
        rig.timing.set(0.0);
        rig.timing.0.lock().as_mut().unwrap().image_mode = ImageMode::Single;
        rig.write_start();
        rig.ends(&what, ADStatus::Idle, images + 1);
        assert!(
            rig.images.lock().iter().all(|image| image.1 == 1),
            "{what}: an image came with Acquire 0: {:?}",
            rig.images.lock()
        );
    }

    impl Rig {
        fn write_start(&self) {
            self.port
                .write_int32_blocking(self.ad.acquire, 0, 1)
                .unwrap();
        }
    }

    /// Whatever ends the task in a readout, the port answers again.
    #[test]
    fn a_task_that_ends_in_the_readout_lets_the_port_go() {
        let mut rig = Rig::new("ACQPANIC", ImageMode::Single, At::Readout, 1);
        rig.panics.store(true, Ordering::Relaxed);
        rig.write_start();
        rig.reached.recv_timeout(FACT_BUDGET).unwrap();
        rig.let_go.send(()).unwrap();
        assert!(rig.task.take().unwrap().join().is_err());
        assert_eq!(rig.read(rig.ad.acquire), 1);

        let mut rig = Rig::new("ACQDOWN", ImageMode::Continuous, At::Readout, 1);
        rig.write_start();
        rig.reached.recv_timeout(FACT_BUDGET).unwrap();
        rig.runtime.shutdown_and_wait();
        rig.let_go.send(()).unwrap();
        rig.task.take().unwrap().join().unwrap();
    }

    /// A run that never read its parameters ends as any other.
    #[test]
    fn a_run_without_parameters_ends_with_acquire_0() {
        let rig = Rig::new("ACQCONFIG", ImageMode::Single, At::After, 1);
        let timing = rig.timing.0.lock().take();
        rig.write_start();
        rig.ends("no parameters", ADStatus::Error, 0);
        *rig.timing.0.lock() = timing;
        rig.write_start();
        rig.ends("the parameters are back", ADStatus::Idle, 1);
    }

    /// A start is no stop: a wait goes on over it, and the run it asks for
    /// follows, unless a later stop takes it back.
    #[test]
    fn a_start_outlives_the_wait_it_came_in() {
        rt::block_on_for_thread(start_in_a_wait());
    }

    async fn start_in_a_wait() {
        use AcqCommand::{Start, Stop};
        let (tx, rx) = rt::command_channel(4);
        let mut commands = Commands { rx, start: false };
        for (sent, seen, start) in [
            (vec![Start], Ok(()), true),
            (vec![Stop, Start], Err(Interrupt::Stop), true),
            (vec![Start, Stop], Err(Interrupt::Stop), false),
        ] {
            for command in sent {
                tx.try_send(command).ok().unwrap();
            }
            assert_eq!(commands.poll(), seen);
            assert_eq!(std::mem::take(&mut commands.start), start);
        }

        tx.try_send(Start).ok().unwrap();
        let begun = Instant::now();
        assert_eq!(commands.wait(0.02).await, Ok(()));
        assert!(begun.elapsed() >= Duration::from_millis(20));
        assert_eq!(commands.started().await, Ok(()));
        drop(tx);
        assert_eq!(commands.started().await, Err(Interrupt::Shutdown));
    }
}
