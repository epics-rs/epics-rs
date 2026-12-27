//! What C `endProcessCallbacks` works on (NDPluginDriver.cpp:265-328): the
//! output pool, the `pArrays[0]` cache, the MaxByteRate throttle, the sort
//! buffer and the downstream outputs.
//!
//! Every method locks, works and returns what it made, so no guard leaves
//! this module: the lock is a leaf that no other lock or wait is taken under,
//! and a frame can be handed on from any thread holding any lock.

use std::future::Future;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::task::{Context, Poll};

use asyn_rs::interrupt::InterruptValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::{AnswerHold, AsOf, CancelToken, RequestOp, SectionScope};
use asyn_rs::trace::TraceMask;
use asyn_rs::user::AsynUser;
use parking_lot::Mutex;

use epics_libcom_rs::runtime::task::ThreadDrive;

use crate::attributes::NDAttributeList;
use crate::ndarray::NDArray;
use crate::ndarray_pool::{DriverPool, NDArrayPool, PublishedArray};

use super::super::channel::{NDArrayOutput, NDArraySender, PublishOutcome, publish_each};
use super::super::throttler::Throttler;
use super::{
    ArrayCallbacks, CopyArray, Frame, PluginPool, SortBuffer, StdArrayPost, StdArrayPosts, counted,
};
use smallvec::smallvec;

pub(super) struct Delivery {
    /// One output per port address: what C's asynGenericPointer interrupt
    /// list is per address. Index 0 is the `endProcessCallbacks` output.
    outputs: Vec<Arc<Mutex<NDArrayOutput>>>,
    array_callbacks: ArrayCallbacks,
    /// NDPluginStdArrays' STD_ARRAY_DATA reason: it posts its waveforms
    /// with NDArrayCallbacks 0.
    std_array_data: Option<usize>,
    port_handle: PortHandle,
    /// The processor allocates from this same pool ([`super::NDPluginProcess::bind_pool`]).
    pool: PluginPool,
    state: Mutex<State>,
    /// The arrays refused by a plugin that had closed its input.
    refused: AtomicUsize,
}

struct State {
    /// Output byte-rate limit (C++ `MaxByteRate`); 0 disables throttling.
    max_byte_rate: f64,
    /// Token-bucket throttler enforcing `max_byte_rate` on the output path (G7).
    throttler: Throttler,
    /// Sort mode: 0 = disabled, 1 = sorted output.
    sort_mode: i32,
    /// C `sortingThreadId_ != 0`: SortMode has been Sorted at least once.
    /// Only the sort path writes SortFree (NDPluginDriver.cpp:301, :667), so
    /// until then it stays undefined.
    sorting_started: bool,
    /// Sort time: seconds — per-element staleness deadline for the sort buffer.
    sort_time: f64,
    /// Sort size: maximum number of uniqueId entries in the sort buffer.
    sort_size: i32,
    /// Sort buffer for reordering output arrays by uniqueId.
    sort_buffer: SortBuffer,
    /// Last array the plugin handed to `endProcessCallbacks` (C++
    /// `pArrays[0]`), cached whatever NDArrayCallbacks, the MaxByteRate
    /// throttle or the sort buffer then decide about it
    /// (NDPluginDriver.cpp:259-264, :275-278). It is the dimensions template
    /// `NDPoolPreAllocBuffers` allocates from.
    last_output_array: Option<Arc<NDArray>>,
    /// The last param change the counters are in step with.
    applied: AsOf,
}

/// What [`Delivery::end_process`] made of a frame.
#[derive(Default)]
pub(super) struct Routed {
    /// NDPluginStdArrays' STD_ARRAY_DATA posts, one per interface a client
    /// is bound to. C posts them inside `processCallbacks`, ahead of
    /// `endProcessCallbacks` and its sort buffer (NDPluginStdArrays.cpp:
    /// 58-72, :202), so they never wait for a drain.
    pub waveforms: Vec<StdArrayPost>,
    /// The deliveries ready now; the rest wait in the sort buffer.
    pub ready: Frame<PublishedArray>,
    /// Deliveries not yet throttled or sorted, because `waveforms` pay the
    /// MaxByteRate bucket first: C's StdArrays posts before it calls
    /// `endProcessCallbacks` (NDPluginStdArrays.cpp:59, :202).
    pub deferred: Frame<PublishedArray>,
}

impl Routed {
    /// Deliveries that serve no waveform: a sort drain's, say.
    pub(super) fn ready(ready: Frame<PublishedArray>) -> Self {
        Self {
            ready,
            ..Self::default()
        }
    }
}

/// The counters C's sort path sets.
#[derive(Clone, Copy, PartialEq)]
pub(super) struct SortCounters {
    pub disordered_arrays: i32,
    pub dropped_output_arrays: i32,
    /// SortFree, once SortMode has been Sorted.
    pub sort_free: Option<i32>,
}

impl Delivery {
    pub(super) fn new(
        outputs: Vec<Arc<Mutex<NDArrayOutput>>>,
        pool: PluginPool,
        array_callbacks: ArrayCallbacks,
        std_array_data: Option<usize>,
        port_handle: PortHandle,
        applied: AsOf,
    ) -> Self {
        Self {
            outputs,
            array_callbacks,
            std_array_data,
            port_handle,
            pool,
            state: Mutex::new(State {
                max_byte_rate: 0.0,
                throttler: Throttler::new(0.0),
                sort_mode: 0,
                sorting_started: false,
                sort_time: 0.0,
                sort_size: 10,
                sort_buffer: SortBuffer::new(),
                last_output_array: None,
                applied,
            }),
            refused: AtomicUsize::new(0),
        }
    }

    /// C `endProcessCallbacks` up to its delivery (NDPluginDriver.cpp:
    /// 265-328), for a processed frame and for the frames NDPluginFile
    /// writes (NDPluginFile.cpp:252, :301, :349). `pArrays[0]` is cached
    /// before the throttle and the sort buffer see the array: the array
    /// itself with NDArrayCallbacks 0 (:273-280), otherwise its copy once
    /// the copy succeeded (:285-299).
    pub(super) fn end_process(
        &self,
        arrays: Frame<Arc<NDArray>>,
        attributes: Option<&NDAttributeList>,
        copy: CopyArray<'_>,
    ) -> Routed {
        self.end(arrays, attributes, copy, true)
    }

    /// NDPluginScatter's output (NDPluginScatter.cpp:35-50): with
    /// NDArrayCallbacks on, a pool copy of the frame becomes `pArrays[0]` and
    /// goes to one client. It never reaches `endProcessCallbacks`, so neither
    /// the MaxByteRate throttle nor the sort buffer nor DisorderedArrays sees
    /// it, and with NDArrayCallbacks off nothing is cached.
    pub(super) fn scatter(
        &self,
        arrays: Frame<Arc<NDArray>>,
        attributes: Option<&NDAttributeList>,
    ) -> Frame<PublishedArray> {
        if !self.array_callbacks.get() {
            return Frame::new();
        }
        let ready = self.publishable(arrays, attributes, CopyArray::Always);
        if let Some(last) = ready.last() {
            self.state.lock().last_output_array = Some(Arc::clone(last.array()));
        }
        ready
    }

    /// `pArrays[0] = pArray` of the `endProcessCallbacks(pArray, false, ..)`
    /// a ReadFile write runs inside `writeInt32` (NDPluginFile.cpp:190-193),
    /// so the write's next one, a PoolPreAllocBuffers say, finds it. Set on
    /// the writing thread: the rest waits for the data thread, which a write
    /// must not wait for.
    pub(super) fn cache_written(&self, array: &Arc<NDArray>) {
        self.state.lock().last_output_array = Some(Arc::clone(array));
    }

    /// [`Self::end_process`] for what a write published, whose `pArrays[0]`
    /// [`Self::cache_written`] set in the write.
    pub(super) fn end_written(
        &self,
        arrays: Frame<Arc<NDArray>>,
        attributes: Option<&NDAttributeList>,
    ) -> Routed {
        self.end(arrays, attributes, CopyArray::Never, false)
    }

    fn end(
        &self,
        arrays: Frame<Arc<NDArray>>,
        attributes: Option<&NDAttributeList>,
        copy: CopyArray<'_>,
        cache: bool,
    ) -> Routed {
        let callbacks = self.array_callbacks.get();
        // Read off the registry before the leaf lock is taken.
        let waveforms = match (self.std_array_data, arrays.first()) {
            (Some(param), Some(first)) => {
                super::std_array_waveforms(self.port_handle.interrupts(), param, first)
            }
            _ => Vec::new(),
        };
        let mut state = self.state.lock();
        if cache
            && !callbacks
            && let Some(last) = arrays.last()
        {
            state.last_output_array = Some(Arc::clone(last));
        }
        let mut routed = Routed {
            waveforms,
            ..Routed::default()
        };
        if !callbacks {
            return routed;
        }
        let arrays = self.publishable(arrays, attributes, copy);
        if cache && let Some(last) = arrays.last() {
            state.last_output_array = Some(Arc::clone(last.array()));
        }
        if routed.waveforms.is_empty() {
            routed.ready = state.route_output_arrays(arrays);
        } else {
            routed.deferred = arrays;
        }
        routed
    }

    /// C `arrayInterruptCallback`'s walk of each interface's clients
    /// (NDPluginStdArrays.cpp:35-72): every receiver of a post pays its
    /// converted size, one by one in delivery order, and gets the post only
    /// when the MaxByteRate bucket held it; each one refused counts in
    /// DroppedOutputArrays. Returns C `wasThrottled`, after posting from
    /// `scope` the ArrayCounter that nets the frame back out and the
    /// DroppedOutputArrays the walk left (`:202-210`).
    ///
    /// The walk waits for the port to have run the frame's stored params, so
    /// the dims post `beginProcessCallbacks` makes goes out first (C
    /// NDPluginDriver.cpp:245-247), and runs in `scope`, so a receiver that
    /// calls the port is served inside the section, as C unlocks the port for
    /// it (NDPluginStdArrays.cpp:166).
    ///
    /// A mailbox whose record is not accepting interrupts is neither posted
    /// nor charged; C charges it and the record drops the value. The
    /// downstream copy, [`Routed::deferred`], is throttled and sorted after
    /// the walk, as C's `endProcessCallbacks` follows the posts
    /// (NDPluginStdArrays.cpp:59, :202), so the waveforms take a bucket too
    /// small for both; it is returned for delivery.
    pub(super) async fn post_std_arrays(
        &self,
        frame: StdArrayPosts,
        scope: SectionScope,
    ) -> (bool, Frame<PublishedArray>) {
        let Some(param) = self.std_array_data else {
            return (false, self.route(frame.deferred));
        };
        let stored = {
            let _in = scope.enter();
            self.port_handle.try_submit_cancellable(
                RequestOp::SetParams {
                    updates: Vec::new(),
                },
                AsynUser::new(0).with_addr(0),
                CancelToken::new(),
            )
        };
        if let Ok(stored) = stored {
            // A port that cannot answer has posted no dims to come after.
            let _ = stored.await;
        }
        let _in = scope.enter();
        let interrupts = self.port_handle.interrupts();
        let mut throttled = false;
        for post in frame.posts {
            let value = InterruptValue {
                reason: param,
                addr: 0,
                value: post.value,
                timestamp: frame.time_stamp,
                iface: Some(post.iface),
                ..InterruptValue::default()
            };
            interrupts.notify_admitted(value, || {
                let mut state = self.state.lock();
                let admitted = state.take(post.bytes as f64);
                if !admitted {
                    state.sort_buffer.dropped_output_arrays += 1;
                    throttled = true;
                }
                admitted
            });
        }
        let (ready, before, after, applied) = {
            let mut state = self.state.lock();
            let before = state.sort_counters();
            let ready = state.route_output_arrays(frame.deferred);
            let applied = state.applied.clone();
            (ready, before, state.sort_counters(), applied)
        };
        if throttled || before != after {
            let mut updates = Vec::new();
            if throttled {
                let (counter, value, as_of) = &frame.array_counter;
                updates.push(counted(*counter, value - 1, as_of));
            }
            frame.sort_params.sets(after, &applied, &mut updates);
            let sent = self.port_handle.submit_unanswered(
                RequestOp::SetParams { updates },
                AsynUser::new(0).with_addr(0),
            );
            super::flush_failed(sent);
        }
        (throttled, ready)
    }

    /// NDArrayCallbacks.
    pub(super) fn delivers(&self) -> bool {
        self.array_callbacks.get()
    }

    /// [`Self::end_process`] for one frame NDPluginFile wrote, copied with
    /// `attributes`, for [`Self::deliver`] (NDPluginFile.cpp:252, :301,
    /// :349).
    pub(super) fn hand_on(
        &self,
        array: &Arc<NDArray>,
        attributes: Option<&NDAttributeList>,
    ) -> Frame<PublishedArray> {
        self.end_process(smallvec![Arc::clone(array)], attributes, CopyArray::Always)
            .ready
    }

    /// Deliver what [`Self::hand_on`] made ready before this returns, for the
    /// write of `answer`. A
    /// blocking downstream runs it on this thread's behalf meanwhile, as C's
    /// `doCallbacksGenericPointer` runs it inline (NDPluginDriver.cpp:419).
    pub(super) fn deliver(&self, ready: Frame<PublishedArray>, answer: Option<&AnswerHold>) {
        if ready.is_empty() || !self.delivers() {
            return;
        }
        let Some(senders) = self.senders(0) else {
            return;
        };
        let scope = SectionScope::current();
        park_on(async {
            for array in &ready {
                self.publish(&senders, array.clone(), scope, answer).await;
            }
        });
    }

    /// Hand `array` to each of `senders`; a blocking one holds `answer`.
    pub(super) async fn publish(
        &self,
        senders: &[NDArraySender],
        array: PublishedArray,
        scope: SectionScope,
        answer: Option<&AnswerHold>,
    ) {
        self.count_refused(publish_each(senders, array, scope, answer).await);
    }

    /// Hand `arrays` to every plugin fed, each at the pace its queue has room,
    /// so that one that hangs keeps nothing from the others. Returns which
    /// ones had not taken how many of them at the `limit`.
    pub(super) async fn hand_over(
        &self,
        arrays: &[PublishedArray],
        limit: impl Future<Output = ()>,
    ) -> Vec<(String, usize)> {
        let senders = self.senders(0).unwrap_or_default();
        let mut left: Vec<_> = (senders.iter().filter(|sender| sender.is_enabled()))
            .map(|sender| (sender, arrays.len()))
            .collect();
        let mut open: Vec<_> = (left.iter_mut())
            .map(|(sender, left)| {
                Box::pin(async move {
                    for array in arrays {
                        let outcome = sender.publish_waiting(array.clone()).await;
                        self.count_refused(usize::from(outcome == PublishOutcome::ChannelClosed));
                        *left -= 1;
                    }
                })
            })
            .collect();
        let all = std::future::poll_fn(|cx| {
            open.retain_mut(|to_one| to_one.as_mut().poll(cx).is_pending());
            if open.is_empty() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        });
        tokio::select! {
            biased;
            () = limit => {}
            () = all => {}
        }
        drop(open);
        left.retain(|&(_, left)| left > 0);
        left.into_iter()
            .map(|(sender, left)| (sender.port_name().to_owned(), left))
            .collect()
    }

    pub(super) fn count_refused(&self, refused: usize) {
        if refused > 0 {
            self.refused.fetch_add(refused, Ordering::Relaxed);
        }
    }

    pub(super) fn refused(&self) -> usize {
        self.refused.load(Ordering::Relaxed)
    }

    /// C `endProcessCallbacks` copies an output into the pool when it must;
    /// a refused copy prints its line and ends the frame's output there with
    /// `return asynError` (NDPluginDriver.cpp:285-299).
    pub(super) fn publishable(
        &self,
        arrays: Frame<Arc<NDArray>>,
        attributes: Option<&NDAttributeList>,
        copy: CopyArray<'_>,
    ) -> Frame<PublishedArray> {
        let pool = self.pool.current();
        let mut published = Frame::new();
        for array in arrays {
            let copied = match copy {
                CopyArray::IfInput(input) => std::ptr::eq(&*array, input),
                CopyArray::Always => true,
                CopyArray::Never => false,
            };
            let Ok(array) = pool.publishable(array, attributes, copied) else {
                self.port_handle.trace().output(
                    self.port_handle.port_name(),
                    TraceMask::ERROR,
                    "NDPluginDriver::endProcessCallbacks: Couldn't allocate output array. Further processing terminated.\n",
                );
                break;
            };
            published.push(array);
        }
        published
    }

    /// An addressed post is C's own `pNDArrayPool->alloc` (e.g.
    /// NDPluginTimeSeries.cpp:374), not `endProcessCallbacks`: a refusal
    /// prints only the pool's line and skips that post.
    pub(super) fn publishable_addressed(
        &self,
        arrays: Vec<(usize, Arc<NDArray>)>,
    ) -> Frame<(usize, PublishedArray)> {
        let pool = self.pool.current();
        arrays
            .into_iter()
            .filter_map(|(addr, arr)| Some((addr, pool.publishable(arr, None, false).ok()?)))
            .collect()
    }

    /// C `this->pNDArrayPool = pArray->pNDArrayPool` (NDPluginDriver.cpp:
    /// 419): the plugin allocates from the pool its frame came from.
    pub(super) fn adopt_pool(&self, pool: &DriverPool) -> Arc<NDArrayPool> {
        self.pool.adopt(pool);
        Arc::clone(pool.pool())
    }

    /// C `pArrays[0]`, the array `preAllocateBuffers` copies
    /// (asynNDArrayDriver.cpp:715-725).
    pub(super) fn last_output_array(&self) -> Option<Arc<NDArray>> {
        self.state.lock().last_output_array.clone()
    }

    /// The senders registered at `addr` as they stand, used with no lock
    /// held, as C's `doCallbacksGenericPointer` walks its list
    /// (asynPortDriver.cpp:3353).
    pub(super) fn senders(&self, addr: usize) -> Option<Arc<Vec<NDArraySender>>> {
        Some(self.outputs.get(addr)?.lock().senders())
    }

    /// C `throttled(pArray)` for an output that is not an NDArray
    /// (NDPluginPva.cpp:99-108): takes the array's bytes from the same
    /// bucket `endProcessCallbacks` uses, and counts a refusal in
    /// DroppedOutputArrays.
    pub(super) fn throttled(&self, array: &NDArray) -> bool {
        !self.state.lock().throttle_ok(array)
    }

    /// G7: a MaxByteRate change resets the output throttler (C++
    /// writeFloat64 NDPluginDriver.cpp:788-790).
    pub(super) fn set_max_byte_rate(&self, rate: f64) {
        let mut state = self.state.lock();
        state.max_byte_rate = rate;
        state.throttler.reset(rate);
    }

    /// Set SortMode; returns SortTime.
    pub(super) fn set_sort_mode(&self, mode: i32) -> f64 {
        let mut state = self.state.lock();
        state.sort_mode = mode;
        state.sorting_started |= mode == 1;
        state.sort_time
    }

    /// Set SortTime; returns SortMode.
    pub(super) fn set_sort_time(&self, time: f64) -> i32 {
        let mut state = self.state.lock();
        state.sort_time = time;
        state.sort_mode
    }

    pub(super) fn set_sort_size(&self, size: i32) {
        self.state.lock().sort_size = size;
    }

    /// The sort buffer head-first while contiguous or stale (C++
    /// sortingTask periodic tick).
    pub(super) fn drain_ready(&self) -> Vec<(i32, Vec<PublishedArray>)> {
        let mut state = self.state.lock();
        let sort_time = state.sort_time;
        state
            .sort_buffer
            .drain_ready(sort_time, std::time::Instant::now())
    }

    /// The entire sort buffer in uniqueId order (sort mode turned off).
    pub(super) fn drain_all(&self) -> Vec<(i32, Vec<PublishedArray>)> {
        self.state.lock().sort_buffer.drain_all()
    }

    /// The counters, and the date of the last change they are in step with.
    pub(super) fn sort_counters(&self) -> (SortCounters, AsOf) {
        let state = self.state.lock();
        (state.sort_counters(), state.applied.clone())
    }

    pub(super) fn applied(&self) -> AsOf {
        self.state.lock().applied.clone()
    }

    /// Throttle and sort what [`Routed::deferred`] held.
    pub(super) fn route(&self, arrays: Frame<PublishedArray>) -> Frame<PublishedArray> {
        if arrays.is_empty() {
            return arrays;
        }
        self.state.lock().route_output_arrays(arrays)
    }

    /// The param change of `as_of`, with what it does to the counters.
    pub(super) fn resync(&self, as_of: &AsOf, counters: impl FnOnce(&mut SortBuffer)) {
        let mut state = self.state.lock();
        counters(&mut state.sort_buffer);
        state.applied = as_of.clone();
    }
}

impl State {
    /// Takes `cost` bytes from the MaxByteRate bucket; always passes with the
    /// throttle off.
    fn take(&mut self, cost: f64) -> bool {
        self.max_byte_rate == 0.0 || self.throttler.try_take(cost)
    }

    /// Apply the output throttle to one array. Returns `true` if the array
    /// should be emitted, `false` if it was dropped (and counts the drop).
    fn throttle_ok(&mut self, array: &NDArray) -> bool {
        if self.take(array.compressed_size() as f64) {
            true
        } else {
            self.sort_buffer.dropped_output_arrays += 1;
            false
        }
    }

    /// Route output arrays through the throttle, then the in-order fast path
    /// and the sort buffer.
    ///
    /// Port of C++ `endProcessCallbacks` (NDPluginDriver.cpp:295-328): an
    /// array whose uniqueId is contiguous with `prevUniqueId_` is emitted
    /// immediately (B2); only out-of-order arrays enter the sort buffer.
    /// Disordered arrays are counted at emission time in both modes (B4).
    fn sort_counters(&self) -> SortCounters {
        SortCounters {
            disordered_arrays: self.sort_buffer.disordered_arrays,
            dropped_output_arrays: self.sort_buffer.dropped_output_arrays,
            sort_free: self
                .sorting_started
                .then(|| self.sort_size - self.sort_buffer.len()),
        }
    }

    fn route_output_arrays(&mut self, arrays: Frame<PublishedArray>) -> Frame<PublishedArray> {
        let mut ready = Frame::new();
        for arr in arrays {
            if !self.throttle_ok(&arr) {
                continue; // G7: dropped by MaxByteRate throttle
            }
            let uid = arr.unique_id;
            if self.sort_mode != 0 && !self.sort_buffer.order_ok(uid) {
                // Out of order with sort mode on: buffer it (B2/B3).
                self.sort_buffer.insert(uid, vec![arr], self.sort_size);
            } else {
                // In order (or sort mode off): emit immediately, count disorder.
                self.sort_buffer.note_emitted(uid);
                ready.push(arr);
            }
        }
        // After emitting in-order arrays, the sort buffer head may now be
        // contiguous — release any newly-ready run (C++ sortingTask).
        if self.sort_mode != 0 {
            for (_id, bucket) in self
                .sort_buffer
                .drain_ready(self.sort_time, std::time::Instant::now())
            {
                ready.extend(bucket);
            }
        }
        ready
    }
}

/// Drive `fut` on this thread, parking between polls: a hand-on runs on a
/// callback thread, the data loop or the port actor, none of which may
/// enter a runtime. The futures are `tokio::sync` sends, woken by the
/// downstream's own thread.
fn park_on<F: Future>(fut: F) -> F::Output {
    let mut fut = std::pin::pin!(tokio::task::unconstrained(fut));
    let drive = ThreadDrive::enter();
    let mut cx = Context::from_waker(drive.waker());
    loop {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
        drive.park(None);
    }
}
