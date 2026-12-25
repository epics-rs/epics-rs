//! A put to a plugin that is busy with a frame. C holds the port lock over
//! the frame, so the two run one after the other: whatever the timing, every
//! parameter reads what one of these two orders gives, and the next frame
//! finds the plugin in that state.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
use ad_core_rs::ndarray::{NDArray, NDDataBuffer, NDDimension};
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool, NDArrayPool};
use ad_core_rs::plugin::channel::{NDArrayReceiver, ndarray_channel};
use ad_core_rs::plugin::runtime::{
    ArrayCallbacks, DEFAULT_PLUGIN_THREADS, NDPluginProcess, ParamChangeResult, PluginAttributes,
    PluginParamSnapshot, PluginPool, PluginPortDriver, PluginRuntimeHandle, ProcessResult,
    WriteEpilogue, WriteOutcome, WritePort, WriteVerdict, create_plugin_runtime,
};
use ad_core_rs::plugin::wiring::WiringRegistry;
use ad_plugins_rs::attr_plot::AttrPlotProcessor;
use ad_plugins_rs::circular_buff::{CircularBuffProcessor, TriggerCondition};
use ad_plugins_rs::codec::{CodecMode, CodecProcessor, compress_lz4hdf5};
use ad_plugins_rs::fft::FFTProcessor;
use ad_plugins_rs::pos_plugin::{PosMode, PosPluginProcessor};
use ad_plugins_rs::process::{ProcessConfig, ProcessProcessor};
use ad_plugins_rs::roi::{ROIConfig, ROIProcessor};
use ad_plugins_rs::roi_stat::{ROIStatProcessor, ROIStatROI};
use ad_plugins_rs::time_series_plugin::TimeSeriesProcessor;
use asyn_rs::asyn_record::claim_port;
use asyn_rs::interrupt::{InterruptFilter, SyncCallbackSubscription};
use asyn_rs::param::ParamValue;
use asyn_rs::port::{DrvUserRequest, InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::AsyncCompletionHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::interrupt_accept::InterruptGate;
use epics_libcom_rs::runtime::task::Period;
use epics_libcom_rs::runtime::time::deadline_from_now;

/// Where a frame is in its plugin.
#[derive(Default)]
struct Frame {
    /// Keep the next one at the door.
    held: bool,
    inside: bool,
    done: usize,
    /// The unique id of a frame to keep once the plugin is through with it.
    kept: Option<i32>,
    through: Option<i32>,
    /// The next put lets the held frame in once it has changed the plugin.
    let_in: bool,
    /// Keep a tick's posts back.
    tick_kept: bool,
    ticked: bool,
}

#[derive(Default)]
struct Stage {
    frame: Mutex<Frame>,
    moved: Condvar,
}

impl Stage {
    fn set(&self, change: impl FnOnce(&mut Frame)) {
        change(&mut self.frame.lock().unwrap());
        self.moved.notify_all();
    }

    fn wait(&self, reached: impl Fn(&Frame) -> bool) {
        let frame = self.frame.lock().unwrap();
        let waited = self
            .moved
            .wait_timeout_while(frame, fact_budget::FACT_BUDGET, |f| !reached(f))
            .unwrap();
        assert!(!waited.1.timed_out(), "the frame did not get there");
    }

    /// The plugin is through with a put, the port is not.
    fn written(&self) {
        if std::mem::take(&mut self.frame.lock().unwrap().let_in) {
            self.set(|f| f.held = false);
            self.wait(|f| !f.inside);
        }
    }
}

/// `inner`, with its frames under the test's hand.
struct Staged<P> {
    inner: P,
    stage: Arc<Stage>,
}

impl<P: NDPluginProcess> NDPluginProcess for Staged<P> {
    const ASYN_FLAGS: PortFlags = P::ASYN_FLAGS;
    const INTERFACE_MASK: InterfaceMask = P::INTERFACE_MASK;
    const INTERRUPT_MASK: InterfaceMask = P::INTERRUPT_MASK;
    const WRITE_INT32_EPILOGUE: WriteEpilogue = P::WRITE_INT32_EPILOGUE;
    const WRITE_FLOAT64_EPILOGUE: WriteEpilogue = P::WRITE_FLOAT64_EPILOGUE;
    const HOLDS_PORT_LOCK: bool = P::HOLDS_PORT_LOCK;
    const READ_ATTRIBUTES: bool = P::READ_ATTRIBUTES;

    fn process_array(&self, array: &Arc<NDArray>, pool: &NDArrayPool) -> ProcessResult {
        self.stage.set(|f| f.inside = true);
        self.stage.wait(|f| !f.held);
        let result = self.inner.process_array(array, pool);
        self.stage.set(|f| f.through = Some(array.unique_id));
        self.stage.wait(|f| f.kept != Some(array.unique_id));
        self.stage.set(|f| {
            f.inside = false;
            f.done += 1;
        });
        result
    }

    fn on_param_change(&self, reason: usize, params: &PluginParamSnapshot) -> ParamChangeResult {
        self.inner.on_param_change(reason, params)
    }

    fn tick_period(&self) -> Option<Period> {
        self.inner.tick_period()
    }

    fn on_tick(&self) -> ParamChangeResult {
        let result = self.inner.on_tick();
        self.stage.set(|f| f.ticked = true);
        self.stage.wait(|f| !f.tick_kept);
        result
    }

    fn plugin_type(&self) -> &str {
        self.inner.plugin_type()
    }
    fn compression_aware(&self) -> bool {
        self.inner.compression_aware()
    }
    fn processing_required(&self, array: &NDArray) -> bool {
        self.inner.processing_required(array)
    }
    fn array_callbacks_seed(&self) -> Option<bool> {
        self.inner.array_callbacks_seed()
    }
    fn bind_array_callbacks(&mut self, array_callbacks: ArrayCallbacks) {
        self.inner.bind_array_callbacks(array_callbacks)
    }
    fn bind_attributes(&mut self, attributes: PluginAttributes) {
        self.inner.bind_attributes(attributes)
    }
    fn bind_pool(&mut self, pool: PluginPool) {
        self.inner.bind_pool(pool)
    }
    fn num_array_sources(&self) -> usize {
        self.inner.num_array_sources()
    }
    fn max_addr(&self) -> usize {
        self.inner.max_addr()
    }
    fn register_params(
        &mut self,
        base: &mut PortDriverBase,
    ) -> Result<(), asyn_rs::error::AsynError> {
        self.inner.register_params(base)
    }
    fn validate_int32(
        &self,
        reason: usize,
        addr: i32,
        value: i32,
        verdict: WriteVerdict<i32>,
        params: &mut WritePort<'_>,
    ) -> WriteOutcome<i32> {
        let out = self
            .inner
            .validate_int32(reason, addr, value, verdict, params);
        self.stage.written();
        out
    }
    fn validate_float64(
        &self,
        reason: usize,
        addr: i32,
        value: f64,
        verdict: WriteVerdict<f64>,
        params: &PortDriverBase,
    ) -> WriteOutcome<f64> {
        let out = self
            .inner
            .validate_float64(reason, addr, value, verdict, params);
        self.stage.written();
        out
    }
    fn validate_octet(
        &self,
        reason: usize,
        addr: i32,
        value: &[u8],
        verdict: WriteVerdict<Vec<u8>>,
        params: &PortDriverBase,
    ) -> WriteOutcome<Vec<u8>> {
        let out = self
            .inner
            .validate_octet(reason, addr, value, verdict, params);
        self.stage.written();
        out
    }
    fn posts_before_write(&self, reason: usize, value: i32) -> bool {
        self.inner.posts_before_write(reason, value)
    }
}

#[derive(Clone, Copy, Debug)]
enum Value {
    Int(i32),
    Float(f64),
    Text(&'static str),
}
use Value::{Float, Int, Text};

type Put = (&'static str, i32, Value);

/// When the puts reach the port.
#[derive(Clone, Copy, Debug)]
enum Puts {
    First,
    /// Stored while the frame is on its way to the plugin's state.
    BesideTheFrame,
    /// The frame runs between the last put's change of the plugin's state and
    /// the end of that put.
    AheadOfTheFrame,
    /// Stored once the frame has left the plugin, before its posts.
    BeforeThePosts,
    Last,
}

struct Port {
    handle: PluginRuntimeHandle,
    stage: Arc<Stage>,
    /// The array posted last on each parameter and address.
    posted: Arc<Mutex<BTreeMap<(usize, i32), String>>>,
    /// The arrays a plugin downstream got, in their order.
    down: Mutex<(NDArrayReceiver, Vec<String>)>,
    /// `None` for a plugin that posts no arrays.
    _arrays: Option<SyncCallbackSubscription>,
}

type Params = BTreeMap<(String, i32), String>;

impl Port {
    fn new(processor: impl NDPluginProcess, max_memory: usize) -> Self {
        static PORTS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let n = PORTS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let name = format!("BESIDE{n}");
        let stage = Arc::new(Stage::default());
        let claim = claim_port(&name).unwrap();
        let wiring = Arc::new(WiringRegistry::new());
        let addresses = processor.max_addr().max(1) as i32;
        let (handle, _data) = create_plugin_runtime(
            &claim,
            Staged {
                inner: processor,
                stage: stage.clone(),
            },
            max_memory,
            10,
            0,
            "",
            wiring.clone(),
            DEFAULT_PLUGIN_THREADS.with_max_threads(2),
        );
        let (sender, down) = ndarray_channel(&format!("{name}_DOWN"), 100);
        for addr in 0..addresses {
            wiring.subscribe(&sender, &name, addr).unwrap();
        }
        let port = handle.port_runtime().port_handle();
        claim
            .publish(port.clone(), &InterruptGate::opened())
            .unwrap();
        let posted = Arc::new(Mutex::new(BTreeMap::new()));
        let last = posted.clone();
        let arrays = port
            .interrupts()
            .register_sync_callback(InterruptFilter::default(), move |post| {
                let array = match &post.value {
                    ParamValue::Float64Array(array) => format!("{array:?}"),
                    ParamValue::Int32Array(array) => format!("{array:?}"),
                    _ => return,
                };
                last.lock().unwrap().insert((post.reason, post.addr), array);
            })
            .ok();
        let down = Mutex::new((down, Vec::new()));
        let port = Self {
            handle,
            stage,
            posted,
            down,
            _arrays: arrays,
        };
        port.put(&("ENABLE_CALLBACKS", 0, Int(1)));
        port.put(&("ARRAY_CALLBACKS", 0, Int(1)));
        port
    }

    fn request(&self, &(name, addr, value): &Put) -> (RequestOp, AsynUser) {
        let port = self.handle.port_runtime().port_handle();
        let reason = port
            .drv_user_create_blocking(&DrvUserRequest::new(name, addr))
            .unwrap()
            .reason;
        let op = match value {
            Int(value) => RequestOp::Int32Write { value },
            Float(value) => RequestOp::Float64Write { value },
            Text(text) => RequestOp::OctetWrite {
                data: text.as_bytes().to_vec(),
            },
        };
        (op, AsynUser::new(reason).with_addr(addr))
    }

    fn store(&self, put: &Put) {
        let (op, user) = self.request(put);
        let port = self.handle.port_runtime().port_handle();
        port.submit_blocking(op, user).unwrap();
    }

    fn settle(&self) {
        assert!(self.handle.wait_params_applied(fact_budget::FACT_BUDGET));
    }

    fn put(&self, put: &Put) {
        self.store(put);
        self.settle();
    }

    /// `puts` stored, their answers to come: one may wait for a frame.
    fn submit(&self, puts: &[Put]) -> Vec<AsyncCompletionHandle> {
        let port = self.handle.port_runtime().port_handle();
        let puts = puts
            .iter()
            .map(|put| self.request(put))
            .map(|(op, user)| port.try_submit(op, user).unwrap())
            .collect();
        port.with_driver_blocking(|_: &mut PluginPortDriver| ())
            .unwrap();
        puts
    }

    fn answered(&self, puts: Vec<AsyncCompletionHandle>) {
        for put in puts {
            put.wait_blocking(fact_budget::FACT_BUDGET).unwrap();
        }
        self.settle();
    }

    fn publish(&self, frame: &NDArray) {
        self.send(DriverPool::standalone(0).alloc_copy(frame).unwrap());
    }

    // RTEMS-EXEC-MODEL-ALLOW(1): checked, not waived — its 23 tests ran and
    // passed on the exec backend; the runtime only drives one publish.
    fn send(&self, frame: DriverArray) {
        let sender = self.handle.array_sender().clone();
        tokio::runtime::Builder::new_current_thread()
            .build()
            .unwrap()
            .block_on(sender.publish(frame));
    }

    fn frame(&self, frame: &NDArray) {
        self.publish(frame);
        self.settle();
    }

    fn run(&self, when: Puts, puts: &[Put], frame: &NDArray) {
        match when {
            Puts::First => {
                puts.iter().for_each(|put| self.put(put));
                self.frame(frame);
            }
            Puts::Last => {
                self.frame(frame);
                puts.iter().for_each(|put| self.put(put));
            }
            Puts::BesideTheFrame => {
                self.stage.set(|f| f.held = true);
                self.publish(frame);
                self.stage.wait(|f| f.inside);
                let puts = self.submit(puts);
                self.stage.set(|f| f.held = false);
                self.answered(puts);
            }
            Puts::AheadOfTheFrame => {
                self.stage.set(|f| f.held = true);
                self.publish(frame);
                self.stage.wait(|f| f.inside);
                let (last, before) = puts.split_last().unwrap();
                let mut puts = self.submit(before);
                self.stage.set(|f| f.let_in = true);
                puts.extend(self.submit(std::slice::from_ref(last)));
                self.answered(puts);
            }
            Puts::BeforeThePosts => {
                let port = self.handle.port_runtime().port_handle();
                let requests: Vec<_> = puts.iter().map(|put| self.request(put)).collect();
                let before = self.stage.frame.lock().unwrap().done;
                let held = port.hold_driver_blocking::<PluginPortDriver>().unwrap();
                let puts: Vec<_> = requests
                    .into_iter()
                    .map(|(op, user)| port.try_submit(op, user).unwrap())
                    .collect();
                self.publish(frame);
                self.stage.wait(|f| f.done > before);
                drop(held);
                self.answered(puts);
            }
        }
    }

    /// 0 before the first post.
    fn read(&self, name: &str) -> i32 {
        let port = self.handle.port_runtime().port_handle();
        let user = DrvUserRequest::new(name, 0);
        let reason = port.drv_user_create_blocking(&user).unwrap().reason;
        port.read_int32_blocking(reason, 0).unwrap_or(0)
    }

    /// The arrays posted last, once the port has applied what it was sent.
    fn posted(&self) -> BTreeMap<(usize, i32), String> {
        let port = self.handle.port_runtime().port_handle();
        port.with_driver_blocking(|_: &mut PluginPortDriver| ())
            .unwrap();
        self.posted.lock().unwrap().clone()
    }

    /// Every parameter with a value, the run's own times and name aside, the
    /// arrays posted last and those sent on.
    fn params(&self) -> Params {
        const OF_THE_RUN: [&str; 6] = [
            "EXECUTION_TIME",
            "EPICS_TS_SEC",
            "EPICS_TS_NSEC",
            "TIME_STAMP",
            "PORT_NAME_SELF",
            "TS_ELAPSED_TIME",
        ];
        let port = self.handle.port_runtime().port_handle();
        let sent = {
            let (down, sent) = &mut *self.down.lock().unwrap();
            while down.pending() > 0 {
                let array = down.blocking_recv().unwrap();
                sent.push(format!("{}: {:?}", array.unique_id, array.data()));
            }
            sent.join(" ")
        };
        let posted = self.posted();
        port.with_driver_blocking(|driver: &mut PluginPortDriver| {
            let base = driver.base();
            let mut all = Params::from([(("sent".to_owned(), 0), sent)]);
            for reason in 0..base.params.len() {
                let name = base.params.param_name(reason).unwrap();
                for addr in 0..base.max_addr as i32 {
                    if !OF_THE_RUN.contains(&name)
                        && let Ok(value) = base.params.get_value(reason, addr)
                    {
                        let mut text = String::new();
                        write!(text, "{value:?}").unwrap();
                        all.insert((name.to_owned(), addr), text);
                    }
                }
            }
            for ((reason, addr), array) in posted {
                let name = base.params.param_name(reason).unwrap();
                all.insert((name.to_owned(), addr), array);
            }
            all
        })
        .unwrap()
    }
}

fn until(what: &str, mut reached: impl FnMut() -> bool) {
    let late = deadline_from_now(fact_budget::FACT_BUDGET);
    while !reached() {
        assert!(Instant::now() < late, "no {what}");
        std::thread::yield_now();
    }
}

fn differing(got: &Params, want: &Params) -> String {
    let mut out = String::new();
    for key in got
        .keys()
        .chain(want.keys().filter(|k| !got.contains_key(k)))
    {
        let (g, w) = (got.get(key), want.get(key));
        if g != w {
            writeln!(out, "    {}[{}]: {g:?}, not {w:?}", key.0, key.1).unwrap();
        }
    }
    out
}

/// `puts` beside a frame give what they give before it or what they give
/// after it: right away, and once `next` has gone through too. What does not
/// goes to `wrong`.
fn one_after_the_other<P: NDPluginProcess>(
    wrong: &mut String,
    processor: impl Fn() -> P,
    max_memory: usize,
    setup: impl Fn(&Port),
    frame: &NDArray,
    puts: &[Put],
    next: &NDArray,
) {
    let run = |when| {
        let port = Port::new(processor(), max_memory);
        setup(&port);
        port.run(when, puts, frame);
        let then = port.params();
        port.frame(next);
        (then, port.params())
    };
    let (first, last) = (run(Puts::First), run(Puts::Last));
    for when in [
        Puts::BesideTheFrame,
        Puts::AheadOfTheFrame,
        Puts::BeforeThePosts,
    ] {
        let got = run(when);
        if got != first && got != last {
            writeln!(
                wrong,
                "{puts:?} {when:?}, against Last:\n{}  a frame later:\n{}",
                differing(&got.0, &last.0),
                differing(&got.1, &last.1)
            )
            .unwrap();
        }
    }
}

fn frame(id: i32, dims: &[usize], value: f64) -> NDArray {
    frame_of(id, dims, vec![value; dims.iter().product()])
}

fn frame_of(id: i32, dims: &[usize], values: Vec<f64>) -> NDArray {
    let mut array = NDArray::with_data(
        dims.iter().map(|&d| NDDimension::new(d)).collect(),
        NDDataBuffer::from_vec(values),
    );
    array.unique_id = id;
    array.attributes.append(NDAttribute::new_static(
        "ID",
        "",
        NDAttrSource::Driver,
        NDAttrValue::Int32(id),
    ));
    array
}

const RESTARTS: [&[i32]; 4] = [&[1], &[0], &[0, 1], &[1, 0, 1]];

fn puts(name: &'static str, values: &[i32]) -> Vec<Put> {
    values.iter().map(|&v| (name, 0, Int(v))).collect()
}

/// The second point ends the acquisition of two.
#[test]
fn time_series_acquire() {
    let mut wrong = String::new();
    for values in RESTARTS {
        one_after_the_other(
            &mut wrong,
            || TimeSeriesProcessor::new(1),
            0,
            |port| {
                port.put(&("TS_NUM_POINTS", 0, Int(2)));
                port.put(&("TS_ACQUIRE", 0, Int(1)));
                port.frame(&frame(1, &[1], 1.0));
            },
            &frame(2, &[1], 2.0),
            &puts("TS_ACQUIRE", values),
            &frame(3, &[1], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// A read posts the series as it stands, and the frame that ends the
/// acquisition posts it whole.
#[test]
fn time_series_read() {
    let mut wrong = String::new();
    for name in ["TS_READ", "TS_ACQUIRE"] {
        one_after_the_other(
            &mut wrong,
            || TimeSeriesProcessor::new(1),
            0,
            |port| {
                port.put(&("TS_NUM_POINTS", 0, Int(2)));
                port.put(&("TS_ACQUIRE", 0, Int(1)));
                port.frame(&frame(1, &[1], 1.0));
            },
            &frame(2, &[1], 2.0),
            &[(name, 0, Int(i32::from(name == "TS_READ")))],
            &frame(3, &[1], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The first frame allocates the series and posts the time axis.
#[test]
fn time_series_axis() {
    let mut wrong = String::new();
    for put in [
        ("TS_NUM_POINTS", 0, Int(3)),
        ("TS_TIME_PER_POINT", 0, Float(0.5)),
        ("TS_ACQUIRE_MODE", 0, Int(1)),
    ] {
        one_after_the_other(
            &mut wrong,
            || TimeSeriesProcessor::new(1),
            0,
            |port| {
                port.put(&("TS_NUM_POINTS", 0, Int(2)));
                port.put(&("TS_ACQUIRE", 0, Int(1)));
            },
            &frame(1, &[2], 1.0),
            &[put],
            &frame(2, &[2], 2.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

const ERASE_START: i32 = 0;
const START: i32 = 1;
const STOP: i32 = 2;

fn roi_stat() -> ROIStatProcessor {
    let roi = ROIStatROI {
        enabled: true,
        size: [2, 2],
        ..ROIStatROI::default()
    };
    ROIStatProcessor::new(vec![roi], 2)
}

#[test]
fn roi_stat_control() {
    let mut wrong = String::new();
    for values in [
        &[ERASE_START][..],
        &[START],
        &[STOP],
        &[STOP, ERASE_START],
        &[ERASE_START, STOP, ERASE_START],
    ] {
        one_after_the_other(
            &mut wrong,
            roi_stat,
            0,
            |port| {
                port.put(&("ROISTAT_TS_CONTROL", 0, Int(ERASE_START)));
                port.frame(&frame(1, &[4, 4], 1.0));
            },
            &frame(2, &[4, 4], 2.0),
            &puts("ROISTAT_TS_CONTROL", values),
            &frame(3, &[4, 4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

#[test]
fn roi_stat_geometry() {
    let mut wrong = String::new();
    for put in [
        ("ROISTAT_USE", 0, Int(0)),
        ("ROISTAT_DIM0_MIN", 0, Int(1)),
        ("ROISTAT_DIM0_SIZE", 0, Int(1)),
        ("ROISTAT_DIM1_MIN", 0, Int(1)),
        ("ROISTAT_DIM1_SIZE", 0, Int(1)),
        ("ROISTAT_BGD_WIDTH", 0, Int(1)),
        ("ROISTAT_RESET", 0, Int(1)),
    ] {
        one_after_the_other(
            &mut wrong,
            roi_stat,
            0,
            |port| port.frame(&frame(1, &[4, 4], 1.0)),
            &frame(2, &[4, 4], 2.0),
            &[put],
            &frame(3, &[4, 4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

fn circular_buff() -> CircularBuffProcessor {
    CircularBuffProcessor::new(1, 1, TriggerCondition::default(), 10)
}

/// One frame after the soft trigger ends the run.
#[test]
fn circular_buff_control() {
    let mut wrong = String::new();
    for values in RESTARTS {
        one_after_the_other(
            &mut wrong,
            circular_buff,
            0,
            |port| {
                port.put(&("CIRC_BUFF_PRE_TRIGGER", 0, Int(1)));
                port.put(&("CIRC_BUFF_POST_TRIGGER", 0, Int(1)));
                port.put(&("CIRC_BUFF_PRESET_TRIGGER_COUNT", 0, Int(1)));
                port.put(&("CIRC_BUFF_CONTROL", 0, Int(1)));
                port.frame(&frame(1, &[4], 1.0));
                port.put(&("CIRC_BUFF_SOFT_TRIGGER", 0, Int(1)));
            },
            &frame(2, &[4], 2.0),
            &puts("CIRC_BUFF_CONTROL", values),
            &frame(3, &[4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

#[test]
fn circular_buff_settings() {
    let mut wrong = String::new();
    for put in [
        ("CIRC_BUFF_SOFT_TRIGGER", 0, Int(1)),
        ("CIRC_BUFF_PRE_TRIGGER", 0, Int(3)),
        ("CIRC_BUFF_POST_TRIGGER", 0, Int(3)),
        ("CIRC_BUFF_PRESET_TRIGGER_COUNT", 0, Int(3)),
        ("CIRC_BUFF_FLUSH_ON_SOFTTRIGGER", 0, Int(1)),
        ("CIRC_BUFF_TRIGGER_A", 0, Text("ID")),
        ("CIRC_BUFF_TRIGGER_CALC", 0, Text("1")),
    ] {
        one_after_the_other(
            &mut wrong,
            circular_buff,
            0,
            |port| {
                port.put(&("CIRC_BUFF_POST_TRIGGER", 0, Int(1)));
                port.put(&("CIRC_BUFF_PRESET_TRIGGER_COUNT", 0, Int(1)));
                port.put(&("CIRC_BUFF_CONTROL", 0, Int(1)));
            },
            &frame(2, &[4], 2.0),
            &[put],
            &frame(3, &[4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The ring goes out ahead of the frame that follows the trigger.
#[test]
fn circular_buff_flush() {
    let mut wrong = String::new();
    one_after_the_other(
        &mut wrong,
        circular_buff,
        0,
        |port| {
            port.put(&("CIRC_BUFF_PRE_TRIGGER", 0, Int(3)));
            port.put(&("CIRC_BUFF_POST_TRIGGER", 0, Int(5)));
            port.put(&("CIRC_BUFF_FLUSH_ON_SOFTTRIGGER", 0, Int(1)));
            port.put(&("CIRC_BUFF_CONTROL", 0, Int(1)));
            for id in 1..4 {
                port.frame(&frame(id, &[4], 1.0));
            }
        },
        &frame(4, &[4], 2.0),
        &[("CIRC_BUFF_SOFT_TRIGGER", 0, Int(1))],
        &frame(5, &[4], 3.0),
    );
    assert!(wrong.is_empty(), "\n{wrong}");
}

const POSITIONS: &str = r#"<pos_layout><dimensions><dimension name="x"/></dimensions>
<positions><position x="1"/><position x="2"/></positions></pos_layout>"#;

/// The second frame takes the last position; one without its ID attribute, or
/// one that is late, ends the run as an error.
#[test]
fn pos_running() {
    let mut wrong = String::new();
    let mut no_id = frame(2, &[4], 2.0);
    no_id.attributes = Default::default();
    for last in [&frame(2, &[4], 2.0), &no_id, &frame(9, &[4], 2.0)] {
        for puts in [
            &[("NDPos_Running", 0, Int(1))][..],
            &[("NDPos_Running", 0, Int(0))],
            &[
                ("NDPos_Filename", 0, Text(POSITIONS)),
                ("NDPos_Running", 0, Int(1)),
            ],
            &[("NDPos_Delete", 0, Int(1))],
            &[("NDPos_Restart", 0, Int(1))],
            &[("NDPos_ExpectedID", 0, Int(7))],
        ] {
            one_after_the_other(
                &mut wrong,
                || PosPluginProcessor::new(PosMode::Discard),
                0,
                |port| {
                    port.put(&("NDPos_IDName", 0, Text("ID")));
                    port.put(&("NDPos_IDStart", 0, Int(1)));
                    port.put(&("NDPos_IDDifference", 0, Int(1)));
                    port.put(&("NDPos_Filename", 0, Text(POSITIONS)));
                    port.put(&("NDPos_Running", 0, Int(1)));
                    port.frame(&frame(1, &[4], 1.0));
                },
                last,
                puts,
                &frame(1, &[4], 3.0),
            );
        }
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The frame posts the geometry it used, also when there is no memory for
/// its output.
#[test]
fn roi_geometry() {
    let mut wrong = String::new();
    for max_memory in [0, 1] {
        for put in [
            ("DIM0_MIN", 0, Int(1)),
            ("DIM0_SIZE", 0, Int(2)),
            ("DIM0_BIN", 0, Int(2)),
            ("DIM0_ENABLE", 0, Int(0)),
            ("DIM0_AUTO_SIZE", 0, Int(1)),
            ("DIM0_REVERSE", 0, Int(1)),
            ("ENABLE_SCALE", 0, Int(1)),
            ("SCALE_VALUE", 0, Float(2.0)),
            ("COLLAPSE_DIMS", 0, Int(1)),
        ] {
            one_after_the_other(
                &mut wrong,
                || ROIProcessor::new(ROIConfig::default()),
                max_memory,
                |port| {
                    for (name, value) in [
                        ("DIM0_ENABLE", 1),
                        ("DIM0_MIN", 0),
                        ("DIM0_SIZE", 3),
                        ("DIM0_BIN", 1),
                    ] {
                        port.put(&(name, 0, Int(value)));
                    }
                    port.frame(&frame(1, &[4, 4], 1.0));
                },
                &frame(2, &[4, 4], 2.0),
                &[put],
                &frame(3, &[4, 4], 3.0),
            );
        }
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

#[test]
fn process_filter_and_scale() {
    let mut wrong = String::new();
    for puts in [
        &[("RESET_FILTER", 0, Int(1))][..],
        &[("NUM_FILTER", 0, Int(2))],
        &[("ENABLE_FILTER", 0, Int(0))],
        &[("AUTO_OFFSET_SCALE", 0, Int(1))],
        &[("SCALE", 0, Float(5.0))],
        &[("OFFSET", 0, Float(5.0))],
        &[("ENABLE_OFFSET_SCALE", 0, Int(0))],
        &[("ENABLE_HIGH_CLIP", 0, Int(0))],
        &[("HIGH_CLIP_THRESH", 0, Float(7.0))],
        &[("SAVE_BACKGROUND", 0, Int(1))],
    ] {
        one_after_the_other(
            &mut wrong,
            || ProcessProcessor::new(ProcessConfig::default()),
            0,
            |port| {
                port.put(&("ENABLE_FILTER", 0, Int(1)));
                port.put(&("NUM_FILTER", 0, Int(10)));
                port.frame(&frame(1, &[4, 4], 1.0));
                port.frame(&frame(2, &[4, 4], 1.0));
                port.put(&("AUTO_OFFSET_SCALE", 0, Int(1)));
            },
            &frame(3, &[4, 4], 2.0),
            puts,
            &frame(4, &[4, 4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// A frame that decompresses posts the compressor and block size it found.
#[test]
fn codec_settings() {
    let mut wrong = String::new();
    let compressed = |id| {
        let mut array = compress_lz4hdf5(&frame(id, &[64], 2.0), 128).unwrap();
        array.unique_id = id;
        array
    };
    for puts in [
        &[("COMPRESSOR", 0, Int(1))][..],
        &[("LZ4HDF5_BLOCKSIZE", 0, Int(64))],
        &[("MODE", 0, Int(0))],
        &[("MODE", 0, Int(0)), ("COMPRESSOR", 0, Int(2))],
    ] {
        one_after_the_other(
            &mut wrong,
            || CodecProcessor::new(CodecMode::Decompress),
            0,
            |port| port.put(&("MODE", 0, Int(1))),
            &compressed(1),
            puts,
            &frame(2, &[64], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

#[test]
fn fft_average() {
    let mut wrong = String::new();
    for puts in [
        &[("FFT_RESET_AVERAGE", 0, Int(1))][..],
        &[("FFT_NUM_AVERAGE", 0, Int(3))],
        &[("FFT_SUPPRESS_DC", 0, Int(1))],
        &[("FFT_TIME_PER_POINT", 0, Float(2.0))],
    ] {
        one_after_the_other(
            &mut wrong,
            FFTProcessor::new,
            0,
            |port| {
                port.put(&("FFT_NUM_AVERAGE", 0, Int(10)));
                port.frame(&frame(1, &[8], 1.0));
                port.frame(&frame(2, &[8], 1.0));
                port.put(&("FFT_RESET_AVERAGE", 0, Int(1)));
            },
            &frame(3, &[8], 2.0),
            puts,
            &frame(4, &[8], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

#[test]
fn attr_plot_reset_and_select() {
    let mut wrong = String::new();
    for puts in [
        &[("AP_Reset", 0, Int(1))][..],
        &[("AP_DataSelect", 0, Int(0))],
        &[("AP_DataSelect", 0, Int(-1)), ("AP_Reset", 0, Int(1))],
    ] {
        one_after_the_other(
            &mut wrong,
            || AttrPlotProcessor::new(2, 10, 1),
            0,
            |port| {
                port.frame(&frame(1, &[4], 1.0));
                port.frame(&frame(2, &[4], 1.0));
            },
            &frame(3, &[4], 2.0),
            puts,
            &frame(4, &[4], 3.0),
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The tick posts what is selected, not what was as it began.
#[test]
fn attr_plot_tick() {
    let port = Port::new(AttrPlotProcessor::new(2, 10, 1), 0);
    port.frame(&frame(1, &[4], 1.0));
    port.stage.set(|f| (f.tick_kept, f.ticked) = (true, false));
    port.stage.wait(|f| f.ticked);
    port.store(&("AP_DataSelect", 0, Int(0)));
    let selected = port.posted();
    port.stage.set(|f| f.tick_kept = false);
    port.settle();
    assert_eq!(port.posted(), selected);
}

/// Two threads, and the frame the plugin is through with first posts last:
/// `state` reads as when it posts first.
fn posted_out_of_order<P: NDPluginProcess>(
    processor: impl Fn() -> P,
    setup: impl Fn(&Port),
    frames: [&NDArray; 2],
    between: &[Put],
    state: &[&str],
) {
    let run = |kept: Option<i32>| {
        let port = Port::new(processor(), 0);
        port.put(&("NUM_THREADS", 0, Int(2)));
        setup(&port);
        port.stage.set(|f| f.kept = kept);
        port.publish(frames[0]);
        port.stage.wait(|f| f.through == Some(1));
        between.iter().for_each(|put| port.store(put));
        port.publish(frames[1]);
        until("the second frame's posts", || port.read("UNIQUE_ID") == 2);
        port.stage.set(|f| f.kept = None);
        port.settle();
        let mut params = port.params();
        params.retain(|(name, _), _| state.contains(&name.as_str()));
        params
    };
    let (got, want) = (run(Some(1)), run(None));
    assert_eq!(want.len(), state.len(), "{want:?}");
    assert!(got == want, "\n{}", differing(&got, &want));
}

/// The second frame has fewer dimensions, or no ROI in use.
#[test]
fn roi_stat_of_two_threads() {
    let roi = ROIStatROI {
        enabled: true,
        size: [6, 6],
        ..ROIStatROI::default()
    };
    let unused = [("ROISTAT_USE", 0, Int(0))];
    for (second, between) in [(&[4, 4][..], &[][..]), (&[4], &[]), (&[4, 4], &unused)] {
        posted_out_of_order(
            || ROIStatProcessor::new(vec![roi.clone()], 4),
            |port| port.put(&("ROISTAT_TS_CONTROL", 0, Int(ERASE_START))),
            [&frame(1, &[8, 8], 1.0), &frame(2, second, 3.0)],
            between,
            &[
                "ROISTAT_TS_CURRENT_POINT",
                "ARRAY_SIZE_X",
                "ARRAY_SIZE_Y",
                "ROISTAT_MIN_VALUE",
                "ROISTAT_MAX_VALUE",
                "ROISTAT_MEAN_VALUE",
                "ROISTAT_TOTAL",
                "ROISTAT_NET",
                "ROISTAT_DIM0_MIN",
                "ROISTAT_DIM0_SIZE",
                "ROISTAT_DIM0_MAX_SIZE",
                "ROISTAT_DIM1_MIN",
                "ROISTAT_DIM1_SIZE",
                "ROISTAT_DIM1_MAX_SIZE",
            ],
        );
    }
}

/// C stores these as a frame begins.
#[test]
fn a_frames_own_params_of_two_threads() {
    posted_out_of_order(
        || ROIProcessor::new(ROIConfig::default()),
        |_| (),
        [&frame(1, &[8], 1.0), &frame(2, &[4, 4], 3.0)],
        &[],
        &["UNIQUE_ID", "ARRAY_NDIMENSIONS", "ARRAY_DIMENSIONS"],
    );
}

/// With the port behind by three frames, each one's spectrum goes out.
#[test]
fn fft_ahead_of_its_port() {
    for threads in [1, 2] {
        let port = Port::new(FFTProcessor::new(), 0);
        port.put(&("NUM_THREADS", 0, Int(threads)));
        port.put(&("FFT_NUM_AVERAGE", 0, Int(1)));
        let handle = port.handle.port_runtime().port_handle();
        let user = DrvUserRequest::new("FFT_ABS_VALUE", 0);
        let spectra = InterruptFilter {
            reason: Some(handle.drv_user_create_blocking(&user).unwrap().reason),
            ..Default::default()
        };
        let got = Arc::new(Mutex::new(Vec::new()));
        let all = got.clone();
        let _spectra = handle
            .interrupts()
            .register_sync_callback(spectra, move |post| {
                if let ParamValue::Float64Array(array) = &post.value {
                    all.lock().unwrap().push(array[0]);
                }
            })
            .unwrap();
        let held = handle.hold_driver_blocking::<PluginPortDriver>().unwrap();
        for id in 1..=3 {
            port.publish(&frame(id, &[8], f64::from(id)));
            port.stage.wait(|f| f.done == id as usize);
        }
        drop(held);
        port.settle();
        port.posted();
        let got = got.lock().unwrap().clone();
        assert_eq!(got.len(), 3, "{threads} threads: {got:?}");
    }
}

#[test]
fn fft_of_two_threads() {
    posted_out_of_order(
        FFTProcessor::new,
        |port| {
            port.put(&("FFT_NUM_AVERAGE", 0, Int(10)));
            port.put(&("FFT_RESET_AVERAGE", 0, Int(1)));
        },
        [&frame(1, &[8], 1.0), &frame(2, &[16], 2.0)],
        &[],
        &[
            "FFT_NUM_AVERAGED",
            "FFT_TIME_AXIS",
            "FFT_FREQ_AXIS",
            "FFT_TIME_SERIES",
            "FFT_REAL",
            "FFT_IMAGINARY",
            "FFT_ABS_VALUE",
        ],
    );
}

/// Each frame arms the scale, and the second fits the background no more.
#[test]
fn process_of_two_threads() {
    let ramp = |id, n: usize| frame_of(id, &[n], (1..=n).map(|v| v as f64).collect());
    posted_out_of_order(
        || ProcessProcessor::new(ProcessConfig::default()),
        |port| {
            port.frame(&ramp(0, 8));
            port.put(&("SAVE_BACKGROUND", 0, Int(1)));
            port.put(&("NUM_FILTER", 0, Int(10)));
            port.put(&("ENABLE_FILTER", 0, Int(1)));
            port.put(&("AUTO_OFFSET_SCALE", 0, Int(1)));
        },
        [&ramp(1, 8), &ramp(2, 16)],
        &[("AUTO_OFFSET_SCALE", 0, Int(1))],
        &["NUM_FILTERED", "SCALE", "OFFSET", "VALID_BACKGROUND"],
    );
}

/// `state` after `last` and then `puts`, the frame still out of its plugin
/// when the port runs them, is `state` with the frame settled first.
fn after_the_frame_out<P: NDPluginProcess>(
    wrong: &mut String,
    processor: impl Fn() -> P,
    setup: impl Fn(&Port),
    last: &NDArray,
    puts: &[Put],
) {
    let id = last.unique_id;
    let run = |kept: Option<i32>| {
        let port = Port::new(processor(), 0);
        setup(&port);
        port.stage.set(|f| f.kept = kept);
        port.publish(last);
        port.stage.wait(|f| f.through == Some(id));
        if kept.is_none() {
            port.settle();
        }
        let puts = port.submit(puts);
        port.stage.set(|f| f.kept = None);
        port.answered(puts);
        let mut params = port.params();
        // Posted by the tick, at its own time.
        params.retain(|(name, _), _| *name != "AP_Data");
        params
    };
    let (got, want) = (run(Some(id)), run(None));
    if got != want {
        let plugin = processor().plugin_type().to_owned();
        writeln!(wrong, "{plugin} {puts:?}:\n{}", differing(&got, &want)).unwrap();
    }
}

/// ProcessPlugin with BlockingCallbacks runs its frame in the data loop.
#[test]
fn process_plugin_past_a_frame_out() {
    let mut wrong = String::new();
    let again = [
        ("BLOCKING_CALLBACKS", 0, Int(1)),
        ("PROCESS_PLUGIN", 0, Int(1)),
    ];
    after_the_frame_out(
        &mut wrong,
        || CircularBuffProcessor::new(1, 2, TriggerCondition::default(), 10),
        |port| {
            port.put(&("CIRC_BUFF_PRE_TRIGGER", 0, Int(1)));
            port.put(&("CIRC_BUFF_POST_TRIGGER", 0, Int(2)));
            port.put(&("CIRC_BUFF_PRESET_TRIGGER_COUNT", 0, Int(1)));
            port.put(&("CIRC_BUFF_CONTROL", 0, Int(START)));
            port.frame(&frame(1, &[4], 1.0));
            port.put(&("CIRC_BUFF_SOFT_TRIGGER", 0, Int(1)));
        },
        &frame(2, &[4], 2.0),
        &again,
    );
    after_the_frame_out(
        &mut wrong,
        || TimeSeriesProcessor::new(1),
        |port| {
            port.put(&("TS_NUM_POINTS", 0, Int(3)));
            port.put(&("TS_ACQUIRE", 0, Int(1)));
            port.frame(&frame(1, &[1], 1.0));
        },
        &frame(2, &[1], 2.0),
        &again,
    );
    after_the_frame_out(
        &mut wrong,
        || AttrPlotProcessor::new(2, 10, 1),
        |port| port.frame(&frame(1, &[4], 1.0)),
        &frame(2, &[4], 2.0),
        &again,
    );
    after_the_frame_out(
        &mut wrong,
        || PosPluginProcessor::new(PosMode::Keep),
        |port| {
            port.put(&("NDPos_IDName", 0, Text("ID")));
            port.put(&("NDPos_IDStart", 0, Int(1)));
            port.put(&("NDPos_IDDifference", 0, Int(0)));
            port.put(&("NDPos_Filename", 0, Text(POSITIONS)));
            port.put(&("NDPos_Running", 0, Int(1)));
        },
        &frame(1, &[4], 1.0),
        &again,
    );
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The frame that ends the series has its arrays still to send.
#[test]
fn time_series_read_past_the_last_frame() {
    let mut wrong = String::new();
    for puts in [
        &[("TS_READ", 0, Int(1))][..],
        &[("TS_NUM_POINTS", 0, Int(3))],
        &[("TS_NUM_POINTS", 0, Int(3)), ("TS_READ", 0, Int(1))],
    ] {
        after_the_frame_out(
            &mut wrong,
            || TimeSeriesProcessor::new(1),
            |port| {
                port.put(&("TS_NUM_POINTS", 0, Int(2)));
                port.put(&("TS_ACQUIRE", 0, Int(1)));
                port.frame(&frame(1, &[1], 1.0));
            },
            &frame(2, &[1], 2.0),
            puts,
        );
    }
    assert!(wrong.is_empty(), "\n{wrong}");
}

/// The port evaluates them, behind the put it is on.
#[test]
fn pos_attributes_beside_a_put() {
    const RUNS: &str = r#"<Attributes><Attribute name="Runs" type="PARAM"
        source="NDPos_Running" datatype="INT" description=""/></Attributes>"#;
    for put in [("NDPos_Restart", 0, Int(1)), ("NDPos_Running", 0, Int(0))] {
        let port = Port::new(PosPluginProcessor::new(PosMode::Keep), 0);
        port.put(&("NDPos_Filename", 0, Text(POSITIONS)));
        port.put(&("ND_ATTRIBUTES_FILE", 0, Text(RUNS)));
        port.put(&("NDPos_Running", 0, Int(1)));
        let source = DriverPool::standalone(0);
        let array = source.alloc_copy(&frame(1, &[4], 1.0)).unwrap();
        let (op, user) = port.request(&put);
        let handle = port.handle.port_runtime().port_handle();
        let held = handle.hold_driver_blocking::<PluginPortDriver>().unwrap();
        let answer = handle.try_submit(op, user).unwrap();
        port.send(array);
        until("copy of the frame", || {
            source.pool().num_alloc_buffers() == 2
        });
        drop(held);
        if let Err(e) = answer.wait_blocking(fact_budget::FACT_BUDGET) {
            // Its threads wait for each other, a drop would for them.
            std::mem::forget(port);
            panic!("{put:?}: {e}");
        }
        port.settle();
        let sent = port.down.lock().unwrap().0.blocking_recv().unwrap();
        let runs = sent.attributes.get("Runs").map(|a| a.value.clone());
        assert_eq!(runs, Some(NDAttrValue::Int32(1)), "{put:?}");
    }
}
