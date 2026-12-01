//! C simDetector's `simTask` (simDetector.cpp:729-880): the acquire, exposure,
//! readout and period states a simulated detector's thread walks through,
//! with what computes a frame supplied by a [`FrameSource`].

use std::future::Future;
use std::sync::Arc;
use std::time::Instant;

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{DriverCall, ParamSetValue, RequestOp};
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

/// The parameters `simTask` reads at the top of a frame (:762-765).
#[derive(Debug, Clone, Copy)]
pub struct FrameTiming {
    pub image_mode: ImageMode,
    pub num_images: i32,
    pub acquire_time: f64,
    pub acquire_period: f64,
    pub array_callbacks: bool,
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
    acq_rx: &'a mut rt::CommandReceiver<AcqCommand>,
}

impl FrameIo<'_> {
    /// A stop written since the frame began, without waiting for one.
    pub fn poll_stop(&mut self) -> Option<Interrupt> {
        match self.acq_rx.try_recv() {
            Ok(AcqCommand::Stop) => Some(Interrupt::Stop),
            Ok(AcqCommand::Start) | Err(rt::TryRecvError::Empty) => None,
            Err(rt::TryRecvError::Disconnected) => Some(Interrupt::Shutdown),
        }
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

/// What `simTask` reads and counts at readout (:813-820).
struct Readout {
    image_counter: i32,
    num_images_counter: i32,
    num_images: i32,
    array_callbacks: bool,
}

impl AcquireTask {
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

    /// A stop during a wait (:792-800, :867-875). The driver has stored
    /// Acquire 0 already, so only the status is posted.
    async fn stopped(&self, image_mode: ImageMode) {
        self.post_status(if image_mode == ImageMode::Continuous {
            ADStatus::Idle
        } else {
            ADStatus::Aborted
        })
        .await;
    }

    /// Waits `secs` for the stop, posting the status a stop leaves.
    async fn wait(&mut self, secs: f64, image_mode: ImageMode) -> Result<(), Interrupt> {
        match rt::timeout(duration_from_secs(secs), self.acq_rx.recv()).await {
            Ok(Some(AcqCommand::Stop)) => {
                self.stopped(image_mode).await;
                Err(Interrupt::Stop)
            }
            Ok(None) => Err(Interrupt::Shutdown),
            Ok(Some(AcqCommand::Start)) | Err(_) => Ok(()),
        }
    }

    /// The readout's counters, read and stored back under one hold of the
    /// port; they are posted by the next callbacks.
    async fn count(&self) -> Result<Readout, Interrupt> {
        let ad = self.ad;
        let slot = Arc::new(parking_lot::Mutex::new(None));
        let counted = slot.clone();
        let call = DriverCall::new(move |driver| {
            let base = driver.base_mut();
            let get = |reason| base.get_int32_param(reason, 0).unwrap_or(0);
            let readout = Readout {
                image_counter: get(ad.base.array_counter).wrapping_add(1),
                num_images_counter: get(ad.num_images_counter).wrapping_add(1),
                num_images: get(ad.num_images),
                array_callbacks: get(ad.base.array_callbacks) != 0,
            };
            let _ = base.set_int32_param(ad.base.array_counter, 0, readout.image_counter);
            let _ = base.set_int32_param(ad.num_images_counter, 0, readout.num_images_counter);
            *counted.lock() = Some(readout);
        });
        let ran = self
            .port_handle
            .submit_async(RequestOp::WithDriver(call), AsynUser::default())
            .await;
        match (ran, slot.lock().take()) {
            (Ok(_), Some(readout)) => Ok(readout),
            _ => Err(Interrupt::Shutdown),
        }
    }

    /// `simTask`: runs until the command channel closes.
    pub async fn run<S: FrameSource>(mut self, mut source: S) {
        loop {
            match self.acq_rx.recv().await {
                Some(AcqCommand::Start) => {}
                Some(AcqCommand::Stop) => continue,
                None => return,
            }
            if self.acquire(&mut source).await == Err(Interrupt::Shutdown) {
                return;
            }
        }
    }

    /// One run, from the start to its last frame or the stop.
    async fn acquire<S: FrameSource>(&mut self, source: &mut S) -> Result<(), Interrupt> {
        let message = self.ad.status_message;
        self.post(
            "acquire start",
            vec![
                ParamSetValue::new(
                    message,
                    0,
                    ParamValue::Octet(Arc::from(&b"Acquiring data"[..])),
                ),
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
                return Ok(());
            };
            let timing = S::timing(config);
            self.post_status(ADStatus::Acquire).await;

            let mut io = FrameIo {
                pool: &self.pool,
                port_handle: &self.port_handle,
                start,
                acq_rx: &mut self.acq_rx,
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
                    if interrupt == Interrupt::Stop {
                        self.stopped(timing.image_mode).await;
                    }
                    return Err(interrupt);
                }
            };

            let delay = timing.acquire_time - start.elapsed().as_secs_f64();
            self.wait(delay.max(MIN_DELAY_SECS), timing.image_mode)
                .await?;

            self.post_status(ADStatus::Readout).await;
            let readout = self.count().await?;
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
                frame.set_unique_id(readout.image_counter);
                frame.update_time_stamps(stamp);
                if let Some(attributes) = &attributes {
                    frame.attributes_mut().copy_from(attributes);
                }
            });
            if let Ok(frame) = stamped
                && readout.array_callbacks
            {
                self.publisher.publish(frame).await;
            }

            if timing.image_mode == ImageMode::Single
                || (timing.image_mode == ImageMode::Multiple
                    && readout.num_images_counter >= readout.num_images)
            {
                self.post(
                    "acquisition done",
                    vec![
                        ParamSetValue::new(
                            message,
                            0,
                            ParamValue::Octet(Arc::from(&b"Waiting for acquisition"[..])),
                        ),
                        int32(self.ad.status, ADStatus::Idle as i32),
                    ],
                )
                .await;
                self.post("acquisition done", vec![int32(self.ad.acquire, 0)])
                    .await;
                return Ok(());
            }

            let delay = timing.acquire_period - start.elapsed().as_secs_f64();
            if delay >= 0.0 {
                self.post_status(ADStatus::Waiting).await;
                self.wait(delay, timing.image_mode).await?;
            }
        }
    }
}
