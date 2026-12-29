//! A libca client running inside the IOC, as a record that holds its own
//! CA channels (sscan's `recDynLink`) uses libca: `ca_create_channel` on a
//! context `dbServiceIOInit` gave `dbContext` (`dbContext.cpp:59-66`), so a
//! name this database serves opens an in-process channel and any other one
//! goes to the network context.
//!
//! [`CaClientContext::create_channel`] is that first try. The network half
//! is the [`CaClientService`] the lset registered as `ca` offers
//! ([`LinkSet::ca_client_service`](super::LinkSet::ca_client_service)).
//! [`CaClientContext::create_in_process`] is the first try alone, run as
//! `dbContext` runs it: on the calling thread.

use std::cell::Cell;
use std::collections::{BTreeMap, VecDeque};
use std::future::Future;
use std::ops::Bound;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock, RwLock, Weak};
use std::task::{Context, Poll, Wake, Waker};

use super::ca_link::StateNotify;
use super::db_access::GetFailed;
use super::record_lock::holds_a_lock_set;
use super::{PvDatabase, PvDatabaseInner};
use crate::error::eca::{ECA_EVDISALLOW, ECA_GETFAIL, eca_message};
use crate::error::{CaError, CaResult};
use crate::runtime::sync::oneshot;
use crate::runtime::task::{
    BlockingBridge, CallbackPriority, NotBlockable, Reactor, StackSizeClass, TaskHandle,
    ThreadPriority, block_on_sync, current_thread_id, on_plain_thread, spawn_background,
    spawn_dedicated_thread, thread_by_id,
};
use crate::server::event_queue::{CircuitEvent, DeliveryContext, EventReader, EventUser};
use crate::server::pv::MonitorEvent;
use crate::server::recgbl::EventMask;
use crate::server::snapshot::Snapshot;
use crate::types::{DbFieldType, EpicsValue};
use context_channel::ContextChannel;

/// A boxed future the client hands back, run wherever the caller spawns it.
pub type ClientFuture<T> = Pin<Box<dyn Future<Output = T> + Send + 'static>>;

/// The completion of a `ca_array_put_callback`: resolves when the server
/// reports the put done, with libca's error text when it did not
/// complete. No timeout: a positioner move completes when it completes.
pub type PutCompletion = ClientFuture<Result<(), String>>;

/// Called once with the answer of a get or a put callback, as libca calls
/// the user's.
pub type AnswerCallback<T> = Box<dyn FnOnce(Result<T, String>) + Send>;

/// A channel's connection state, as libca's connection handler reports it
/// (`cs_conn` / `cs_prev_conn`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Connection {
    Connected(Connect),
    Disconnected,
}

/// What a connect found, as libca's connection handler reads it with
/// `ca_field_type`, `ca_element_count` and `ca_read_access` /
/// `ca_write_access` under the callback lock, where the connection it is
/// called for still holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Connect {
    pub native_type: DbFieldType,
    pub element_count: u32,
    pub access: (bool, bool),
}

/// One `chid`.
#[async_trait::async_trait]
pub trait ClientChannel: Send + Sync {
    /// `ca_field_type`; `None` while the channel is not connected.
    fn native_type(&self) -> Option<DbFieldType>;

    /// `ca_element_count`; `None` while the channel is not connected.
    fn element_count(&self) -> Option<u32>;

    /// `ca_read_access` / `ca_write_access`.
    fn access(&self) -> (bool, bool);

    /// `ca_create_channel`'s connection handler: called with each connect
    /// and disconnect, from the channel's connect (at once when it is
    /// connected now), until the returned subscription drops. A
    /// network channel calls it on the thread its subscriptions are called
    /// on, one call at a time with theirs and in its place among their
    /// events, as libca calls both from its receive thread: no event after
    /// a change reaches a subscription before the handler hears of it, nor
    /// the change before the events ahead of it. A connect is reported with
    /// what it found, which the channel's own reads may no longer show by
    /// the time the handler runs: a connection that came and went while
    /// another callback ran is reported up, then down. An in-process channel
    /// calls it once, `Connected`, on the calling thread, as `dbChannelIO`
    /// connects (`dbChannelIO.cpp:43-47`).
    fn subscribe_connection(
        &self,
        handler: Box<dyn Fn(Connection) + Send + Sync>,
    ) -> Result<ClientSubscription, String>;

    /// `ca_replace_access_rights_event`: `handler` is called with the
    /// [`access`](Self::access) a connected channel has now each time it
    /// changes, until the returned subscription drops, where and in the order
    /// [`subscribe_connection`](Self::subscribe_connection)'s is called. That
    /// one is told what a connect found; subscribed first, this one misses no
    /// change behind it. This default is for a channel whose rights are for
    /// good.
    fn subscribe_access(
        &self,
        _handler: Box<dyn Fn((bool, bool)) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        Ok(ClientSubscription::new(()))
    }

    /// Until the channel connects, as `ca_pend_io` waits for a search: what
    /// the connect found, `None` when the channel refuses the handler or
    /// drops it unconnected. A channel that never connects is waited on for
    /// good; the caller bounds it. This default is for a channel whose
    /// handlers wait behind no other callback.
    async fn connected(&self) -> Option<Connect> {
        let (connects, mut connected) = tokio::sync::watch::channel(None);
        let handler = self.subscribe_connection(Box::new(move |c| {
            if let Connection::Connected(connect) = c {
                connects.send_replace(Some(connect));
            }
        }));
        let Ok(_handler) = handler else {
            return None;
        };
        *connected.wait_for(Option::is_some).await.ok()?
    }

    /// `ca_array_get_callback` of `count` elements of `dbr_type`, issued
    /// when this resolves: a channel with a send queue first waits, without
    /// blocking the calling thread, for the room libca's
    /// `eliminateExcessiveSendBacklog` waits for (`oldChannelNotify.cpp:289-291`).
    /// An answer made on the calling thread (`iosSynch`, as an in-process
    /// channel reads it) lands in `slot`.
    async fn issue_get<'s>(
        &self,
        dbr_type: u16,
        count: u32,
        slot: &'s mut GetSlot,
    ) -> IssuedGet<'s>;

    /// `ca_add_masked_array_event` of `count` elements of `dbr_type`: each
    /// value reaches `callback` until the subscription drops, one callback
    /// at a time with the context's others of the channel's kind, in-process
    /// or network; neither kind waits on the other. An `Err` is an event
    /// whose status is not `ECA_NORMAL`, in its place among the values; a
    /// network channel's disconnect is one, `ECA_DISCONN`, which libca's
    /// `oldSubscription::exception` keeps from C's callback.
    async fn subscribe(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String>;

    /// [`Self::subscribe`] whose callback also takes each read
    /// [`OrderedSubscription::read`] makes, in its place among the events,
    /// then that read's end. A channel that cannot place a read there makes
    /// none: its subscription's `read` returns `None`.
    async fn subscribe_ordered(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(Ordered) + Send + Sync>,
    ) -> Result<OrderedSubscription, String> {
        let callback = Box::new(move |event| callback(Ordered::Event(event)));
        let subscription = self.subscribe(dbr_type, count, mask, callback).await?;
        Ok(OrderedSubscription::new(subscription, None))
    }

    /// `ca_array_put` (`callback == false`) or `ca_array_put_callback` of
    /// `value` under its own type, which the server or database converts to
    /// the channel's: the put is issued when this resolves, past a send
    /// backlog as [`Self::issue_get`] is, and its completion is the returned
    /// future, `None` for a plain put done. An in-process put runs on the
    /// calling thread, as `dbContext` runs it; one that must wait there (a put
    /// callback behind the channel's in flight) waits on a plain thread, and
    /// on any other is queued on the caller's executor in the channel's
    /// order, its completion then returned for a plain put too.
    async fn put(&self, value: EpicsValue, callback: bool)
    -> Result<Option<PutCompletion>, String>;

    /// [`Self::issue_get`] with its answer given to `done`, which a network
    /// channel calls where it calls its handler and its subscriptions, in the
    /// answer's place among everything the circuit delivers: a get that a
    /// disconnect ends hears of it before the handler does. `Err` is a get
    /// never sent, and one whose answer comes after the channel dropped is
    /// answered to nobody; `done` is then not called. This form is of a
    /// channel with no circuit: it answers in no order among the events.
    async fn get_callback(
        &self,
        dbr_type: u16,
        count: u32,
        done: AnswerCallback<Snapshot>,
    ) -> Result<(), String> {
        let mut slot = GetSlot::default();
        match self.issue_get(dbr_type, count, &mut slot).await {
            IssuedGet::Ready(got) => done(got.take()),
            IssuedGet::Pending(reply) => answer_when_done(reply, done),
        }
        Ok(())
    }

    /// [`Self::put`] with a callback, its completion given to `done` as
    /// [`Self::get_callback`]'s answer is.
    async fn put_callback(
        &self,
        value: EpicsValue,
        done: AnswerCallback<()>,
    ) -> Result<(), String> {
        match self.put(value, true).await? {
            None => done(Ok(())),
            Some(completion) => answer_when_done(completion, done),
        }
        Ok(())
    }
}

/// On the caller's executor, or on the background's when it has none.
fn answer_when_done<T: Send + 'static>(
    answer: ClientFuture<Result<T, String>>,
    done: AnswerCallback<T>,
) {
    let answer = async move { done(answer.await) };
    match Reactor::current() {
        Some(reactor) => drop(reactor.spawn(answer)),
        None => drop(spawn_background(CallbackPriority::Medium, answer)),
    }
}

/// The caller's place for an answer [`ClientChannel::issue_get`] makes on
/// the calling thread, kept out of [`IssuedGet`] so a pending get does not
/// carry its size.
#[derive(Default)]
pub struct GetSlot(Option<Result<Snapshot, String>>);

impl GetSlot {
    /// The get answered with `got` on the calling thread.
    pub fn ready(&mut self, got: Result<Snapshot, String>) -> IssuedGet<'_> {
        IssuedGet::Ready(Answered(self.0.insert(got)))
    }
}

/// An issued `ca_array_get_callback`.
pub enum IssuedGet<'s> {
    /// `iosSynch`: answered on the calling thread.
    Ready(Answered<'s>),
    /// The reply.
    Pending(ClientFuture<Result<Snapshot, String>>),
}

/// A [`GetSlot`]'s answer; only [`GetSlot::ready`] makes one.
pub struct Answered<'s>(&'s mut Result<Snapshot, String>);

impl Answered<'_> {
    pub fn take(self) -> Result<Snapshot, String> {
        std::mem::replace(self.0, Err(String::new()))
    }
}

impl dyn ClientChannel + '_ {
    /// [`issue_get`](ClientChannel::issue_get), its answer awaited.
    pub async fn get(&self, dbr_type: u16, count: u32) -> Result<Snapshot, String> {
        let mut slot = GetSlot::default();
        match self.issue_get(dbr_type, count, &mut slot).await {
            IssuedGet::Ready(got) => got.take(),
            IssuedGet::Pending(reply) => reply.await,
        }
    }
}

/// One `evid`: dropping it is `ca_clear_subscription`. Outside every
/// subscription's callback the drop waits for this one's running callback,
/// and none runs after it. Inside a callback, of any context, it waits for
/// none: a callback whose delivery had begun may still run after it, and
/// no later delivery reaches one.
pub struct ClientSubscription {
    _held: Box<dyn Send>,
}

impl ClientSubscription {
    /// A subscription that ends when `held` drops, which keeps that rule.
    pub fn new(held: impl Send + 'static) -> Self {
        Self {
            _held: Box::new(held),
        }
    }
}

/// What an ordered subscription's callback takes, in the order its target
/// saw it.
pub enum Ordered {
    /// A monitor event, as [`ClientChannel::subscribe`]'s callback takes it.
    Event(CaResult<Snapshot>),
    /// The value a read of the subscription read.
    Read(Snapshot),
    /// A read's end: after its value, or its failure instead.
    ReadDone(Result<(), String>),
}

/// Issues a read of an [`OrderedSubscription`]: issued when the future it
/// returns resolves, as [`ClientChannel::issue_get`] is.
pub type OrderedReads = Box<dyn Fn(u32) -> ClientFuture<()> + Send + Sync>;

/// A [`ClientSubscription`] and the reads it places among its events.
pub struct OrderedSubscription {
    _subscription: ClientSubscription,
    reads: Option<OrderedReads>,
}

impl OrderedSubscription {
    /// `reads` issues a read of `count` elements whose value and end reach
    /// `subscription`'s callback in their place; `None` when none can.
    pub fn new(subscription: ClientSubscription, reads: Option<OrderedReads>) -> Self {
        Self {
            _subscription: subscription,
            reads,
        }
    }

    /// A read of `count` elements, answered through the callback and issued
    /// when the returned future resolves; `None` when this subscription
    /// makes no reads. The future holds nothing of the subscription.
    pub fn read(&self, count: u32) -> Option<ClientFuture<()>> {
        self.reads.as_ref().map(|read| read(count))
    }
}

/// The network context's half of [`CaClientContext::create_channel`].
#[async_trait::async_trait]
pub trait CaClientService: Send + Sync {
    /// `ca_create_channel` of a name this database does not serve, for the
    /// context whose event context is `events`; `None` when the client
    /// cannot start.
    async fn create_channel(
        &self,
        name: &[u8],
        events: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>>;
}

/// libca's context with `dbContext` installed as its service. Its clones
/// are the same context.
#[derive(Clone)]
pub struct CaClientContext {
    db: Weak<PvDatabaseInner>,
    /// `dbContext`'s event context: every in-process subscription of this
    /// context queues here.
    events: InProcessEvents,
}

/// libca's default service (`caInstallDefaultService`,
/// `dbContext.cpp:59-66`), and the work that waits for one.
struct DefaultService {
    /// The context of the database whose [`PvDatabase::ca_link_init`] ran
    /// last. C installs its one database once; here each database's
    /// `dbCaLinkInit` installs its own, the latest winning.
    context: Option<CaClientContext>,
    waiting: Vec<Weak<Mutex<Work>>>,
}

static DEFAULT_SERVICE: RwLock<DefaultService> = RwLock::new(DefaultService {
    context: None,
    waiting: Vec::new(),
});

impl DefaultService {
    /// The context work starts on. `None` also while its database is being
    /// built: a record not yet initialised has no value to monitor.
    fn serving(&self) -> Option<(CaClientContext, PvDatabase)> {
        let ctx = self.context.as_ref()?;
        let db = ctx.db().filter(|db| !db.is_building())?;
        Some((ctx.clone(), db))
    }
}

/// Work on the default service's context, from
/// [`CaClientContext::on_default_service`]. Dropping it ends the work, begun
/// or not.
#[must_use = "dropping it ends the work"]
pub struct DefaultServiceTask(Arc<Mutex<Work>>);

type Start = Box<dyn FnOnce(&CaClientContext) -> Option<TaskHandle<()>> + Send>;

enum Work {
    Waiting(Start),
    Begun(TaskHandle<()>),
    Ended,
}

impl Work {
    fn begin(work: &Mutex<Self>, ctx: &CaClientContext) {
        let mut work = work.lock().unwrap_or_else(|e| e.into_inner());
        if let Self::Waiting(start) = std::mem::replace(&mut *work, Self::Ended)
            && let Some(task) = start(ctx)
        {
            *work = Self::Begun(task);
        }
    }
}

impl Drop for DefaultServiceTask {
    fn drop(&mut self) {
        let mut work = self.0.lock().unwrap_or_else(|e| e.into_inner());
        if let Work::Begun(task) = std::mem::replace(&mut *work, Work::Ended) {
            task.abort();
        }
    }
}

impl PvDatabase {
    /// A new CA client context (`ca_context_create`) records of this
    /// database open channels on.
    pub fn ca_client(&self) -> CaClientContext {
        CaClientContext::from_weak(Arc::downgrade(&self.inner))
    }

    /// C `dbServiceIOInit`: this database serves every context
    /// [`CaClientContext::create`] makes from now on, and its context is
    /// [`CaClientContext::of_default_service`].
    pub(super) fn install_default_ca_service(&self) {
        let ctx = self.ca_client();
        let mut service = DEFAULT_SERVICE.write().unwrap_or_else(|e| e.into_inner());
        service.context = Some(ctx);
        drop(service);
        Self::start_on_default_service();
    }

    /// Start what waits for a default service, if there is one by now: after
    /// one was installed, and at the end of a build.
    pub(super) fn start_on_default_service() {
        let ((ctx, _db), waiting) = {
            let mut service = DEFAULT_SERVICE.write().unwrap_or_else(|e| e.into_inner());
            let Some(serving) = service.serving() else {
                return;
            };
            (serving, std::mem::take(&mut service.waiting))
        };
        for work in waiting.iter().filter_map(Weak::upgrade) {
            Work::begin(&work, &ctx);
        }
    }
}

impl CaClientContext {
    pub(super) fn from_weak(db: Weak<PvDatabaseInner>) -> Self {
        Self {
            db,
            events: InProcessEvents::default(),
        }
    }

    /// `ca_context_create` inside an IOC, for code that holds no
    /// [`PvDatabase`]: a new context on the database installed as libca's
    /// default service. `None` before any database ran
    /// [`PvDatabase::ca_link_init`], or once that one is gone, where C's
    /// context has no `dbContext` and reaches only the network.
    pub fn create() -> Option<Self> {
        let db = DEFAULT_SERVICE
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .context
            .as_ref()?
            .db
            .clone();
        (db.strong_count() > 0).then(|| Self::from_weak(db))
    }

    /// The one context, shared by every caller, of the database whose
    /// `dbCaLinkInit` installed `dbContext` as the default service: what C
    /// code outside any record creates once with `ca_context_create`, as
    /// `PVAttribute`'s static `pCaInputContext` (`PVAttribute.cpp:47-51`).
    /// `None` before any database's `dbCaLinkInit`, or once it is gone.
    pub fn of_default_service() -> Option<Self> {
        DEFAULT_SERVICE
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .context
            .as_ref()
            .filter(|ctx| ctx.db.strong_count() > 0)
            .cloned()
    }

    /// Run `start` on [`Self::of_default_service`]'s context: now, or, when
    /// no database is installed or the installed one is still being built,
    /// once one is and its build is over. What waits starts in the order it
    /// came. `None` when `start` ran and made no task.
    pub fn on_default_service(
        start: impl FnOnce(&Self) -> Option<TaskHandle<()>> + Send + 'static,
    ) -> Option<DefaultServiceTask> {
        let mut service = DEFAULT_SERVICE.write().unwrap_or_else(|e| e.into_inner());
        let work = if let Some((ctx, _db)) = service.serving() {
            drop(service);
            Arc::new(Mutex::new(Work::Begun(start(&ctx)?)))
        } else {
            let work = Arc::new(Mutex::new(Work::Waiting(Box::new(start))));
            service.waiting.retain(|work| work.strong_count() > 0);
            service.waiting.push(Arc::downgrade(&work));
            work
        };
        Some(DefaultServiceTask(work))
    }

    /// The event context this context's in-process subscriptions deliver
    /// on, and its puts run as.
    pub fn events(&self) -> &InProcessEvents {
        &self.events
    }

    fn db(&self) -> Option<PvDatabase> {
        self.db.upgrade().map(|inner| PvDatabase { inner })
    }

    /// `ca_create_channel`: `dbChannel_create` first, then the network
    /// context. `None` when neither exists — the database is gone, or the
    /// name is not served here and no network half is registered, a channel
    /// whose search nobody answers.
    pub async fn create_channel(&self, name: impl AsRef<[u8]>) -> Option<Arc<dyn ClientChannel>> {
        let name = name.as_ref();
        let db = self.db()?;
        if let Some(chan) = ContextChannel::create(&db, name, &self.events).await {
            return Some(Arc::new(LocalClientChannel {
                local: Arc::new(LocalPuts {
                    chan,
                    queue: Default::default(),
                    queued: AtomicBool::new(false),
                }),
                bridge: db.inner.link_puts.network().cloned(),
            }));
        }
        let service = db.inner.ca_links.client_service()?;
        service.create_channel(name, &self.events).await
    }

    /// `dbContext::createChannel`'s `dbChannel_create`, on the calling
    /// thread: `None` when the database does not serve `name`, is gone, or
    /// captured no reactor.
    pub fn create_in_process(&self, name: &str) -> Option<InProcessChannel> {
        let db = self.db()?;
        let bridge = db.inner.link_puts.network()?.clone();
        let chan = in_caller(
            &bridge,
            ContextChannel::create(&db, name.as_bytes(), &self.events),
        )
        .ok()??;
        Some(InProcessChannel { chan, bridge })
    }

    /// `dbContext::createChannel`'s network context alone, for a name
    /// [`Self::create_in_process`] did not find.
    pub async fn create_network(&self, name: &str) -> Option<Arc<dyn ClientChannel>> {
        let service = self.db()?.inner.ca_links.client_service()?;
        service.create_channel(name.as_bytes(), &self.events).await
    }

    /// Until the program's CA client is installed, which
    /// [`Self::create_network`] makes no channel without, or can no longer
    /// come: the database is isolated or gone.
    pub async fn client_installed(&self) {
        let changes = self.db().map(|db| db.inner.ca_links.network_changes());
        let Some(mut changes) = changes else { return };
        while self.db().is_some_and(|db| db.lacks_ca_client()) {
            if changes.changed().await.is_err() {
                return;
            }
        }
    }

    /// Run `future` on the reactor the database's CA links run on. `None`
    /// when the database is gone or captured no reactor.
    pub fn spawn<F>(&self, future: F) -> Option<TaskHandle<F::Output>>
    where
        F: Future + Send + 'static,
        F::Output: Send + 'static,
    {
        let db = self.db()?;
        let bridge = db.inner.link_puts.network()?;
        Some(bridge.spawn(future))
    }

    /// Run `request`, one to a channel of this context, to its end on the
    /// calling thread, which waits out the channel's own circuit as libca's
    /// caller does (`ca_client_context.cpp:798-820`). `None` when the
    /// database is gone or captured no reactor, `Err` on a thread that cannot
    /// wait.
    pub fn on_caller<F: Future>(&self, request: F) -> Option<Result<F::Output, NotBlockable>> {
        let bridge = self.db()?.inner.link_puts.network()?.clone();
        Some(in_caller(&bridge, request))
    }
}

/// Run `fut` to its end on the calling thread, as `dbContext` runs a request
/// on its caller's. A thread no runtime runs on waits with the database's
/// reactor entered; a runtime's own thread polls it once and waits only
/// where [`block_on_sync`] may.
fn in_caller<F: Future>(bridge: &BlockingBridge, fut: F) -> Result<F::Output, NotBlockable> {
    #[cfg(tokio_backend)]
    if tokio::runtime::Handle::try_current().is_err() {
        return Ok(bridge.block_on(fut));
    }
    #[cfg(exec_backend)]
    let _ = bridge;
    let mut fut = std::pin::pin!(fut);
    if let Poll::Ready(out) = fut.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
        return Ok(out);
    }
    block_on_sync(fut)
}

/// `dbChannelIO` as `dbContext` runs it: connected from creation, never
/// disconnected, full access, and each request made on the calling thread,
/// which waits there as C's caller does.
pub struct InProcessChannel {
    chan: ContextChannel,
    bridge: BlockingBridge,
}

impl InProcessChannel {
    /// `dbChannelIO::nativeType`.
    pub fn native_type(&self) -> DbFieldType {
        self.chan.native_type()
    }

    /// `dbChannelIO::nativeElementCount`.
    pub fn element_count(&self) -> u32 {
        self.chan.element_count()
    }

    /// `dbChannelIO::read`: `count` elements of `dbr_type`.
    pub fn get(&self, dbr_type: u16, count: u32) -> Result<Snapshot, String> {
        self.chan.get(dbr_type, count)
    }

    /// `dbChannelIO::subscribe` on its context's event context: the first
    /// event is queued, not delivered, and each reaches `callback` as
    /// `count` elements of `dbr_type`, or as `ECA_GETFAIL` when it cannot
    /// be read as those.
    pub fn subscribe(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: impl Fn(CaResult<Snapshot>) + Send + Sync + 'static,
    ) -> Result<InProcessSubscription, String> {
        self.chan
            .subscribe(dbr_type, count, mask, Call::Events(Box::new(callback)))
    }

    /// [`Self::subscribe`] whose callback also takes each
    /// [`Self::read_in_order`] of the subscription.
    pub fn subscribe_ordered(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: impl Fn(Ordered) + Send + Sync + 'static,
    ) -> Result<InProcessOrderedSubscription, String> {
        self.chan
            .subscribe(dbr_type, count, mask, Call::Ordered(Box::new(callback)))
            .map(InProcessOrderedSubscription)
    }

    /// `dbChannelIO::read` queued on `sub`, a subscription of this channel,
    /// among its events: its value reaches the callback as
    /// [`Ordered::Read`] after every event posted before it and before any
    /// posted after, then [`Ordered::ReadDone`]. A read merged into an
    /// event still queued is delivered as that event. `Err` when nothing
    /// was queued: the subscription is gone or the target cannot be read.
    pub fn read_in_order(&self, sub: &InProcessOrderedSubscription) -> Result<(), String> {
        self.chan.read_in_order(&sub.0)
    }

    /// `dbChannelIO::write`: `dbChannel_put`, done when this returns, run
    /// as a put of its context.
    pub fn put(&self, value: EpicsValue) -> Result<(), String> {
        in_caller(&self.bridge, self.chan.put(value, false))
            .map_err(|e| e.to_string())?
            .map(drop)
    }

    /// `dbChannelIO::write` with a notify, run as a put of its context:
    /// issued when this returns, and `issued` takes its completion
    /// while the put still runs, as C's `callDone` runs inside it for a
    /// record done at once. [`CaError::Timeout`] is `dbPutNotifyBlocker`'s
    /// wait for the put in flight running out.
    pub fn put_callback<R>(
        &self,
        value: EpicsValue,
        issued: impl FnOnce(PutCompletion) -> R,
    ) -> Result<R, CaError> {
        in_caller(&self.bridge, self.chan.put_callback(value, issued))
            .map_err(|e| CaError::Protocol(e.to_string()))?
    }
}

/// C `dbContext`'s event context (`dbContext.cpp:213-241`): the one queue
/// every in-process subscription of a client context attaches to, and
/// `CAC-event`, its consumer, which the first subscription starts at the
/// lowest priority above its own thread's. Entries reach their callbacks
/// one at a time in post order, on that thread or in [`Self::deliver`],
/// each after the runs of the context's puts on its record going when it
/// is taken (`Running`). The context's network callbacks
/// ([`Self::network_callback`]) are called apart, on their own thread.
/// The threads return when the last clone drops (`db_close_events`).
#[derive(Clone, Default)]
pub struct InProcessEvents(Arc<EventsOwner>);

impl InProcessEvents {
    /// The in-process entries queued now, delivered on the calling thread
    /// in their turn with what `CAC-event` delivers. The caller holds no
    /// lock a callback takes. Inside a subscription's callback, of any
    /// context, it is refused, as libca refuses `ca_pend_event` on a
    /// callback thread (`ca_client_context.cpp:529-532`): a callback
    /// delivering another context could wait on one delivering its own.
    /// Under a record's lock, or inside a put of any client context, in its
    /// record's processing or [`InProcessChannel::put_callback`]'s `issued`,
    /// it does nothing: `CAC-event` may be waiting for that lock or put, and
    /// delivers after it.
    pub fn deliver(&self) -> Result<(), EvDisallow> {
        if IN_CALLBACK.get() {
            return Err(EvDisallow);
        }
        self.0.0.deliver();
        Ok(())
    }

    /// A network callback of this context, called on the context's
    /// `CAC-callback` thread with each call queued through the returned
    /// [`NetworkCalls`], one at a time with its other network callbacks, as
    /// libca's receive threads call them under the context's `cbMutex`
    /// (`tcpiiu.cpp:498-519`). The thread starts at the highest priority
    /// below the first network subscriber's, as the receive thread is below
    /// the context creator's (`tcpiiu.cpp:676-678`). A callback that waits
    /// holds up the context's network callbacks only.
    pub fn network_callback<T: Send + 'static>(
        &self,
        callback: Box<dyn Fn(T) + Send + Sync>,
    ) -> Result<(ClientSubscription, NetworkCalls<T>), String> {
        let events = &self.0.0;
        events.start_network()?;
        let waiting = Arc::new(parking_lot::Mutex::new(Some(Calls::default())));
        let target = Arc::new(NetworkTarget {
            waiting: waiting.clone(),
            callback: Callback::new(callback),
        });
        let calls = NetworkCalls {
            network: events.network.clone(),
            target: Arc::<NetworkTarget<T>>::downgrade(&target),
            waiting,
        };
        Ok((ClientSubscription::new(NetworkSubscription(target)), calls))
    }
}

/// `ECA_EVDISALLOW`: [`InProcessEvents::deliver`] inside a subscription's
/// callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
#[error("{}", eca_message(ECA_EVDISALLOW))]
pub struct EvDisallow;

#[derive(Default)]
struct EventsOwner(Arc<Events>);

impl Drop for EventsOwner {
    fn drop(&mut self) {
        self.0.cac_event.stop();
        self.0.network.stop();
    }
}

#[derive(Default)]
struct Events {
    user: EventUser,
    /// Held across an entry's take and its callback, so entries reach their
    /// callbacks in post order whichever thread takes them.
    consumer: parking_lot::Mutex<()>,
    running: Running,
    cac_event: Deliverer,
    network: Arc<Network>,
}

/// The context's network calls, which only their own thread makes.
#[derive(Default)]
struct Network {
    queue: parking_lot::Mutex<NetworkQueue>,
    thread: Deliverer,
}

/// The calls waiting, each circuit's in the order queued. The circuits take
/// turns of one call, so a circuit waits for none of another's but where a
/// callback has calls on both: those too are made in the order queued.
#[derive(Default)]
struct NetworkQueue {
    /// The circuits with a call waiting.
    circuits: BTreeMap<u64, CircuitCalls>,
    /// The number of the call queued last.
    queued: u64,
    /// The circuit whose turn was last.
    turn: u64,
    /// The context is gone: no call waits, and none is taken in.
    ended: bool,
}

#[derive(Default)]
struct CircuitCalls {
    waiting: VecDeque<QueuedCall>,
    /// The number of the last one that is no update.
    call: u64,
}

struct QueuedCall {
    number: u64,
    /// The circuit and number of the callback's call before this one, when
    /// that is on another circuit.
    after: Option<(u64, u64)>,
    target: Weak<dyn NetworkTargetCalls>,
}

impl NetworkQueue {
    /// The callback whose call is next.
    fn next(&mut self) -> Option<Weak<dyn NetworkTargetCalls>> {
        // A call waits only for one queued before it, so the oldest of the
        // circuits' first calls never waits.
        let ready = |calls: &CircuitCalls| {
            calls.waiting.front().is_some_and(|call| {
                call.after.is_none_or(|(circuit, number)| {
                    let ahead = (self.circuits.get(&circuit)).and_then(|c| c.waiting.front());
                    ahead.is_none_or(|ahead| ahead.number > number)
                })
            })
        };
        let later = (Bound::Excluded(self.turn), Bound::Unbounded);
        let circuit = (self.circuits.range(later))
            .chain(self.circuits.range(..=self.turn))
            .find(|(_, calls)| ready(calls))
            .map(|(&circuit, _)| circuit)?;
        self.turn = circuit;
        let calls = self.circuits.get_mut(&circuit)?;
        let call = calls.waiting.pop_front();
        if calls.waiting.is_empty() {
            self.circuits.remove(&circuit);
        }
        call.map(|call| call.target)
    }
}

/// One of a context's delivery threads, started by the first subscription
/// it delivers and parked between passes.
#[derive(Default)]
struct Deliverer {
    starting: parking_lot::Mutex<()>,
    /// The waker every take the thread delivers parks on: the event chain has
    /// one `ppendsem`, so a take with any other waker would leave the thread
    /// asleep on the next post.
    waker: OnceLock<Waker>,
    asked: Arc<Asked>,
}

/// What a [`Deliverer`]'s thread is asked for, apart from its park token: a
/// callback that parks, as `block_on_sync` does, takes that.
#[derive(Default)]
struct Asked {
    pass: AtomicBool,
    stop: AtomicBool,
}

impl Deliverer {
    /// `name` at `priority`, each pass `pass`, unless it is started.
    fn start(
        &self,
        name: &str,
        priority: u32,
        stack: StackSizeClass,
        pass: impl Fn() + Send + 'static,
    ) -> Result<(), String> {
        let _starting = self.starting.lock();
        if self.waker.get().is_some() {
            return Ok(());
        }
        let asked = self.asked.clone();
        let handle = spawn_dedicated_thread(
            name.into(),
            ThreadPriority::Custom(priority),
            stack,
            move || {
                loop {
                    while !asked.pass.swap(false, Ordering::Acquire) {
                        std::thread::park();
                    }
                    if asked.stop.load(Ordering::Acquire) {
                        return;
                    }
                    pass();
                }
            },
        )
        .map_err(|e| format!("{name} thread could not be created: {e}"))?;
        let _ = self.waker.set(Waker::from(Arc::new(Ask {
            asked: self.asked.clone(),
            thread: handle.thread().clone(),
        })));
        self.wake();
        Ok(())
    }

    fn wake(&self) {
        if let Some(waker) = self.waker.get() {
            waker.wake_by_ref();
        }
    }

    fn stop(&self) {
        self.asked.stop.store(true, Ordering::Release);
        self.wake();
    }
}

/// The calling thread's EPICS priority.
fn own_priority() -> u32 {
    thread_by_id(current_thread_id()).map_or(ThreadPriority::Medium.value(), |t| t.epics_priority())
}

/// Asks a [`Deliverer`]'s thread for a pass.
struct Ask {
    asked: Arc<Asked>,
    thread: std::thread::Thread,
}

impl Wake for Ask {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.asked.pass.store(true, Ordering::Release);
        self.thread.unpark();
    }
}

thread_local! {
    /// The event context whose callbacks, of either kind, this thread is
    /// delivering.
    static DELIVERING: Cell<*const Events> = const { Cell::new(std::ptr::null()) };

    /// How many runs of client contexts' puts this thread is in.
    static IN_RUNS: Cell<usize> = const { Cell::new(0) };

    /// Whether this thread is inside a subscription's callback, where no
    /// drop of a subscription waits and [`InProcessEvents::deliver`] is
    /// refused.
    static IN_CALLBACK: Cell<bool> = const { Cell::new(false) };
}

thread_local! {
    static ON_CLIENT_CALLBACK_THREAD: Cell<bool> = const { Cell::new(false) };
}

/// Whether the calling thread is the one a context calls its network
/// callbacks on, C `caClientCallbackThreadId`: a request made there never
/// waits for its circuit, which would hold up every other circuit's
/// callbacks (`tcpiiu.cpp:1719`). The in-process callbacks' thread waits, as
/// `dbContext`'s event task does.
pub fn on_client_callback_thread() -> bool {
    ON_CLIENT_CALLBACK_THREAD.get()
}

/// [`IN_CALLBACK`] across one callback, restored on every exit.
struct InCallback(bool);

impl InCallback {
    fn enter() -> Self {
        Self(IN_CALLBACK.replace(true))
    }
}

impl Drop for InCallback {
    fn drop(&mut self) {
        IN_CALLBACK.set(self.0);
    }
}

/// [`DELIVERING`] for one delivery pass, restored on every exit.
struct Delivering(*const Events);

impl Delivering {
    fn enter(events: &Events) -> Self {
        Self(DELIVERING.replace(events))
    }
}

impl Drop for Delivering {
    fn drop(&mut self) {
        DELIVERING.set(self.0);
    }
}

impl Events {
    /// `db_start_events` for `dbContext::subscribe`'s first call.
    fn start(self: &Arc<Self>) -> Result<(), String> {
        let own = own_priority();
        // `epicsThreadLowestPriorityLevelAbove`, or the caller's own at 99.
        let above = if own < 99 { own + 1 } else { own };
        let events = self.clone();
        self.cac_event
            .start("CAC-event", above, StackSizeClass::Medium, move || {
                events.deliver()
            })
    }

    /// The network thread, for the first network subscription.
    fn start_network(self: &Arc<Self>) -> Result<(), String> {
        // `cac::highestPriorityLevelBelow`, or the caller's own at 0.
        let below = own_priority().saturating_sub(1);
        let events = self.clone();
        self.network
            .thread
            .start("CAC-callback", below, StackSizeClass::Big, move || {
                ON_CLIENT_CALLBACK_THREAD.set(true);
                let _delivering = Delivering::enter(&events);
                events.network.make_calls();
            })
    }

    fn deliver(&self) {
        let Some(waker) = self.cac_event.waker.get() else {
            return;
        };
        // A thread in a run or holding a lock set never waits for the turn:
        // its holder may be waiting on that run, or for that set to read an
        // event. Nor does it take a free one: an event of another set, read
        // here, would take its lock out of order.
        if std::ptr::eq(DELIVERING.get(), self) || IN_RUNS.get() > 0 || holds_a_lock_set() {
            return;
        }
        let mut cx = Context::from_waker(waker);
        let mut last = Vec::new();
        // The last owner of a route drops the client's closure, which may
        // wait on another context's callback: never in the turn.
        while self.deliver_turn(&mut cx, &mut last) {
            last.clear();
        }
    }

    /// Entries to their callbacks in the consumer's turn, until none is
    /// ready or the turn lets go of the last owner of a context, which goes
    /// to `last` for the caller to drop after the turn; whether entries may
    /// remain.
    fn deliver_turn(&self, cx: &mut Context<'_>, last: &mut Vec<Box<dyn Send>>) -> bool {
        let _consumer = self.consumer.lock();
        let _delivering = Delivering::enter(self);
        loop {
            let mut entry = None;
            let ready = self.user.poll_next_into(cx, &mut entry).is_ready();
            // An ended producer's subscription ends when the client drops it.
            let taken: Option<DeliveryContext> = match entry {
                Some(CircuitEvent::Event { context, event, .. }) => {
                    if let Some(route) = context.downcast_ref::<Route>() {
                        self.running.wait(route.record);
                        route.deliver(event);
                    }
                    Some(context)
                }
                Some(CircuitEvent::Reply {
                    hold: Some(hold), ..
                }) => match hold.downcast::<ReadDone>() {
                    Ok(read) => {
                        read.0.read_done();
                        Some(read.0)
                    }
                    Err(_) => None,
                },
                _ => None,
            };
            last.extend(taken.and_then(let_go));
            if !ready || !last.is_empty() {
                return ready;
            }
        }
    }
}

/// A context the delivery turn took, let go of in the turn: `None` when
/// another owner remains, which then drops it, so nothing of it runs here;
/// else the whole of it, for after the turn.
fn let_go(context: DeliveryContext) -> Option<Box<dyn Send>> {
    match context.downcast::<Route>() {
        Ok(route) => Arc::into_inner(route).map(|route| Box::new(route) as Box<dyn Send>),
        Err(context) => Some(Box::new(context)),
    }
}

impl Network {
    /// Every call waiting, on the network thread.
    fn make_calls(&self) {
        loop {
            let next = self.queue.lock().next();
            let Some(target) = next else { return };
            if let Some(target) = target.upgrade() {
                target.call();
            }
        }
    }

    fn stop(&self) {
        let waiting = {
            let mut queue = self.queue.lock();
            queue.ended = true;
            std::mem::take(&mut queue.circuits)
        };
        drop(waiting);
        self.thread.stop();
    }
}

/// The puts of a client context while they run on their callers, each poll
/// of one a run; what a run posts on its own record reaches its callback
/// after the run. C's `CAC-event` must be woken and scheduled before it
/// delivers, so `dbChannelIO::write` is ordinarily back in the poster first
/// (MM4005_trajectoryScan's `pvPut(motorMDVS[j])` then
/// `efClear(motorMDVSMon)` sees the event after the clear on 287 of 300 C
/// boots). An entry waits only for runs on its own record, whose value is
/// the one still changing, and a network value, on its own thread, for
/// none; C's `CAC-event` waits on the record's whole lockset only because
/// it reads under `dbScanLock` (`db_access.c:158`). A put parked between
/// polls (`dbPutNotifyBlocker`, a postponed write) runs nothing and holds up
/// no one, as C's blocked caller does not, and no put waits for another.
#[derive(Default)]
struct Running {
    /// The next run's number, and the number and record of each run not
    /// ended.
    runs: parking_lot::Mutex<(u64, Vec<(u64, RecordKey)>)>,
    ended: parking_lot::Condvar,
}

impl Running {
    /// The put `start` makes to `record`, each poll of it a run. Made here,
    /// the put is stored once, not once as an argument and again as a local.
    async fn run<F: Future>(&self, record: RecordKey, start: impl FnOnce() -> F) -> F::Output {
        let mut put = std::pin::pin!(start());
        std::future::poll_fn(|cx| {
            let _run = Run::start(self, record);
            put.as_mut().poll(cx)
        })
        .await
    }

    /// Until each run on `record` going now has ended; one started later is
    /// not waited for.
    fn wait(&self, record: RecordKey) {
        let mut runs = self.runs.lock();
        let now = runs.0;
        while runs.1.iter().any(|&(run, on)| run < now && on == record) {
            self.ended.wait(&mut runs);
        }
    }
}

/// The record a channel addresses. The run's channel and the entry's
/// subscription each hold it, so while both live, equal keys are one record.
#[derive(Clone, Copy, PartialEq, Eq)]
struct RecordKey(usize);

/// One poll of a put, ended on every exit.
struct Run<'a> {
    running: &'a Running,
    number: u64,
}

impl<'a> Run<'a> {
    fn start(running: &'a Running, record: RecordKey) -> Self {
        let mut runs = running.runs.lock();
        let number = runs.0;
        runs.0 += 1;
        runs.1.push((number, record));
        IN_RUNS.set(IN_RUNS.get() + 1);
        Run { running, number }
    }
}

impl Drop for Run<'_> {
    fn drop(&mut self) {
        IN_RUNS.set(IN_RUNS.get() - 1);
        let mut runs = self.running.runs.lock();
        if let Some(at) = runs.1.iter().position(|&(run, _)| run == self.number) {
            runs.1.swap_remove(at);
        }
        self.running.ended.notify_all();
    }
}

/// A subscription's callback, which its drop cancels: the cancel waits for
/// one running, and none runs after. Inside a callback it waits for none,
/// so a waiter holds no callback's lock and nothing waits on it; C's
/// `db_cancel_event` skips the wait only on its own event task.
struct Callback<C> {
    /// Held across each call, and taken by the cancel.
    running: parking_lot::ReentrantMutex<()>,
    canceled: AtomicBool,
    call: C,
}

impl<C> Callback<C> {
    fn new(call: C) -> Self {
        Self {
            running: parking_lot::ReentrantMutex::new(()),
            canceled: AtomicBool::new(false),
            call,
        }
    }

    fn canceled(&self) -> bool {
        self.canceled.load(Ordering::Acquire)
    }

    fn call(&self, with: impl FnOnce(&C)) {
        let _running = self.running.lock();
        if !self.canceled() {
            let _in = InCallback::enter();
            with(&self.call);
        }
    }

    /// Returns only once no call can pass its check.
    fn cancel(&self) {
        let _running = (!IN_CALLBACK.get()).then(|| self.running.lock());
        self.canceled.store(true, Ordering::Release);
    }
}

/// An in-process subscription's callback: of its events alone, or of the
/// reads queued among them too.
enum Call {
    Events(Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>),
    Ordered(Box<dyn Fn(Ordered) + Send + Sync>),
}

/// One subscription's way from an entry to its callback.
struct Route {
    record: RecordKey,
    notify: StateNotify,
    count: u32,
    callback: Callback<Call>,
    /// A read failed since the last read's end.
    read_failed: AtomicBool,
}

impl Route {
    fn deliver(&self, event: MonitorEvent) {
        if self.callback.canceled() {
            return;
        }
        let read = event.mask() == EventMask::READ;
        match self.notify.state_notify(event, self.count) {
            Some(Ok(snapshot)) if read => self.read(Ordered::Read(snapshot)),
            _ if read => self.read_failed.store(true, Ordering::Relaxed),
            Some(event) => {
                let event = event.map_err(|GetFailed| CaError::ServerError(ECA_GETFAIL));
                self.callback.call(|call| match call {
                    Call::Events(call) => call(event),
                    Call::Ordered(call) => call(Ordered::Event(event)),
                })
            }
            None => {}
        }
    }

    fn read_done(&self) {
        let done = match self.read_failed.swap(false, Ordering::Relaxed) {
            true => Err("dbChannel_get failed".to_string()),
            false => Ok(()),
        };
        self.read(Ordered::ReadDone(done));
    }

    /// Only an [`InProcessOrderedSubscription`] is read.
    fn read(&self, read: Ordered) {
        self.callback.call(|call| {
            if let Call::Ordered(call) = call {
                call(read)
            }
        })
    }
}

/// The hold of a read's reply: its subscription's route.
struct ReadDone(Arc<Route>);

/// The calls waiting for one network callback, oldest first.
struct Calls<T> {
    waiting: VecDeque<T>,
    newest: Option<Newest>,
}

/// The call queued last, waiting or made.
#[derive(Clone, Copy)]
struct Newest {
    circuit: u64,
    number: u64,
    update: bool,
}

impl<T> Default for Calls<T> {
    fn default() -> Self {
        Self {
            waiting: VecDeque::new(),
            newest: None,
        }
    }
}

/// `None` once the subscription dropped.
type Waiting<T> = parking_lot::Mutex<Option<Calls<T>>>;

/// Queues the calls of a network callback
/// ([`InProcessEvents::network_callback`]). None is made once the callback's
/// subscription drops.
pub struct NetworkCalls<T> {
    network: Arc<Network>,
    /// Never upgraded here: a client's receive path must not become the last
    /// owner of a callback.
    target: Weak<dyn NetworkTargetCalls>,
    waiting: Arc<Waiting<T>>,
}

impl<T> Clone for NetworkCalls<T> {
    fn clone(&self) -> Self {
        Self {
            network: self.network.clone(),
            target: self.target.clone(),
            waiting: self.waiting.clone(),
        }
    }
}

impl<T> NetworkCalls<T> {
    /// The calls waiting past which an update takes the place of the update
    /// behind it.
    const UPDATES: usize = 256;

    /// Queue a call for what `circuit` delivered, behind everything queued
    /// for the context's callbacks on that circuit and behind every call of
    /// this one. `circuit` is any number of the connection's own.
    pub fn call(&self, circuit: u64, with: T) {
        self.queue(circuit, with, false);
    }

    /// [`Self::call`] with a subscription update. When 256 calls of this
    /// callback wait and the newest is an update of `circuit` too, behind
    /// every other callback's [`Self::call`] of that circuit, this one takes
    /// its place: an update may pass the updates of the context's other
    /// callbacks, and never an answer or a connection.
    pub fn update(&self, circuit: u64, with: T) {
        self.queue(circuit, with, true);
    }

    /// Whether the callback's subscription dropped.
    pub fn ended(&self) -> bool {
        self.waiting.lock().is_none()
    }

    fn queue(&self, circuit: u64, with: T, update: bool) {
        let mut queue = self.network.queue.lock();
        let mut waiting = self.waiting.lock();
        let Some(calls) = waiting.as_mut() else {
            return;
        };
        if queue.ended {
            return;
        }
        if update
            && calls.waiting.len() >= Self::UPDATES
            && calls.newest.is_some_and(|n| {
                let call = queue.circuits.get(&circuit).map_or(0, |c| c.call);
                n.update && n.circuit == circuit && n.number > call
            })
            && let Some(newest) = calls.waiting.back_mut()
        {
            let replaced = std::mem::replace(newest, with);
            drop((waiting, queue));
            drop(replaced);
            return;
        }
        let idle = queue.circuits.is_empty();
        queue.queued += 1;
        let number = queue.queued;
        let newest = Newest {
            circuit,
            number,
            update,
        };
        let before = calls.newest.replace(newest);
        calls.waiting.push_back(with);
        let on_circuit = queue.circuits.entry(circuit).or_default();
        if !update {
            on_circuit.call = number;
        }
        on_circuit.waiting.push_back(QueuedCall {
            number,
            after: before
                .filter(|before| before.circuit != circuit)
                .map(|before| (before.circuit, before.number)),
            target: self.target.clone(),
        });
        drop((waiting, queue));
        if idle {
            self.network.thread.wake();
        }
    }
}

/// A network callback and the calls waiting for it.
struct NetworkTarget<T> {
    waiting: Arc<Waiting<T>>,
    callback: Callback<Box<dyn Fn(T) + Send + Sync>>,
}

/// A [`NetworkTarget`], whatever it is called with.
trait NetworkTargetCalls: Send + Sync {
    /// Make its oldest call.
    fn call(&self);

    /// Cancels its callback and drops its calls.
    fn end(&self);
}

impl<T: Send> NetworkTargetCalls for NetworkTarget<T> {
    fn call(&self) {
        let next = (self.waiting.lock().as_mut()).and_then(|calls| calls.waiting.pop_front());
        if let Some(with) = next {
            self.callback.call(|call| call(with));
        }
    }

    fn end(&self) {
        self.callback.cancel();
        let waiting = self.waiting.lock().take();
        drop(waiting);
    }
}

/// Dropping it cancels its callback and drops its calls.
struct NetworkSubscription(Arc<dyn NetworkTargetCalls>);

impl Drop for NetworkSubscription {
    fn drop(&mut self) {
        self.0.end();
    }
}

/// A subscription on a context's [`InProcessEvents`]. Dropping it cancels
/// the event (`db_cancel_event`) as dropping a [`ClientSubscription`] does.
pub struct InProcessSubscription {
    reader: EventReader,
    route: Arc<Route>,
}

impl Drop for InProcessSubscription {
    fn drop(&mut self) {
        self.route.callback.cancel();
    }
}

/// An [`InProcessSubscription`] whose callback takes its reads
/// ([`InProcessChannel::read_in_order`]) among its events.
pub struct InProcessOrderedSubscription(InProcessSubscription);

/// The context's way to its database's channels: no channel type reaches
/// their put but through [`ContextChannel::run`].
mod context_channel {
    use super::*;
    use crate::server::database::ca_link::LocalChannel;
    use crate::server::database::channel_io::ChannelTarget;

    /// `dbChannelIO` on its context's event context.
    pub(super) struct ContextChannel {
        channel: LocalChannel,
        /// Its context's.
        events: InProcessEvents,
    }

    impl ContextChannel {
        /// `dbContext::createChannel`'s `dbChannel_create`: `None` when the
        /// database does not serve `name`.
        pub(super) async fn create(
            db: &PvDatabase,
            name: &[u8],
            events: &InProcessEvents,
        ) -> Option<Self> {
            let channel = LocalChannel::create(db, name).await?;
            Some(Self {
                channel,
                events: events.clone(),
            })
        }

        /// `dbChannelIO::nativeType`.
        pub(super) fn native_type(&self) -> DbFieldType {
            self.channel.native_type()
        }

        /// `dbChannelIO::nativeElementCount`.
        pub(super) fn element_count(&self) -> u32 {
            self.channel.element_count()
        }

        /// `dbChannelIO::read`.
        pub(super) fn get(&self, dbr_type: u16, count: u32) -> Result<Snapshot, String> {
            self.channel
                .read(dbr_type, count)
                .ok_or_else(|| "dbChannel_get failed".to_string())
        }

        /// `dbChannelIO::subscribe` on its context's event context: the
        /// first event is queued, not delivered, and each reaches `callback`
        /// as `count` elements of `dbr_type`.
        pub(super) fn subscribe(
            &self,
            dbr_type: u16,
            count: u32,
            mask: u16,
            callback: Call,
        ) -> Result<InProcessSubscription, String> {
            let events = &self.events.0.0;
            events.start()?;
            let db = self.channel.db().ok_or("database gone")?;
            let (pre_chain, notify) = self.channel.state_notify(dbr_type);
            let route = Arc::new(Route {
                record: RecordKey::of(&self.channel),
                notify,
                count,
                callback: Callback::new(callback),
                read_failed: AtomicBool::new(false),
            });
            let context: DeliveryContext = route.clone();
            let reader = self
                .channel
                .add_event(&db, &events.user, mask, &context, pre_chain)
                .map_err(|e| format!("{e:?}"))?;
            Ok(InProcessSubscription { reader, route })
        }

        /// A read of the target queued on `sub` among its events, and its
        /// end as a reply due once the read is taken.
        pub(super) fn read_in_order(&self, sub: &InProcessSubscription) -> Result<(), String> {
            let db = self.channel.db().ok_or("database gone")?;
            if !self.channel.post_read(&db, sub.reader.id()) {
                return Err("dbChannel_get failed".to_string());
            }
            let done = ReadDone(sub.route.clone());
            self.events
                .0
                .0
                .user
                .post_reply(Vec::new(), Some(Box::new(done)));
            Ok(())
        }

        /// `dbChannelIO::write`, run as a put of its context: a plain put is
        /// done when the future ends (`None`); a put callback ends with its
        /// completion.
        pub(super) fn put(
            &self,
            value: EpicsValue,
            callback: bool,
        ) -> impl Future<Output = Result<Option<PutCompletion>, String>> + '_ {
            let value = self.put_value(value);
            self.run(move || self.channel.issue_put(value, callback))
        }

        /// `dbChannelIO::write` with a notify, run as a put of its context,
        /// `issued` taking its completion while the put still runs. `Err` is
        /// `dbPutNotifyBlocker`'s wait for the put in flight running out.
        pub(super) async fn put_callback<R>(
            &self,
            value: EpicsValue,
            issued: impl FnOnce(PutCompletion) -> R,
        ) -> Result<R, CaError> {
            let value = self.put_value(value);
            self.run(|| async { self.channel.put_callback(value).await.map(issued) })
                .await
        }

        /// The put `start` makes as a put of the context, each poll of it a
        /// run.
        fn run<F: Future>(&self, start: impl FnOnce() -> F) -> impl Future<Output = F::Output> {
            let record = RecordKey::of(&self.channel);
            self.events.0.0.running.run(record, start)
        }

        /// `value` in its own type, a char the unsigned byte of CA's, cut to the
        /// channel's elements as `dbPut` cuts it, which `dbPutField` does not
        /// call for a link field.
        fn put_value(&self, mut value: EpicsValue) -> EpicsValue {
            let elements = self.channel.element_count();
            if value.count() > elements && !self.is_link_field() {
                value.truncate(elements as usize);
            }
            let carrier = value.db_field_type().wire_carrier();
            value.into_type(carrier)
        }

        fn is_link_field(&self) -> bool {
            match self.channel.target() {
                ChannelTarget::SimplePv(_) => false,
                ChannelTarget::RecordField { record, field } => {
                    crate::types::dbf_link_class(record.rdes().record_type, field).is_some()
                }
            }
        }
    }

    impl RecordKey {
        fn of(channel: &LocalChannel) -> Self {
            let record = match channel.target() {
                ChannelTarget::SimplePv(pv) => Arc::as_ptr(pv).cast::<()>(),
                ChannelTarget::RecordField { record, .. } => Arc::as_ptr(record).cast::<()>(),
            };
            Self(record as usize)
        }
    }
}

/// An in-process channel: connected from creation, never disconnected,
/// full access (`dbChannelIO`).
struct LocalClientChannel {
    local: Arc<LocalPuts>,
    /// The database's reactor, `None` when it captured none.
    bridge: Option<BlockingBridge>,
}

struct LocalPuts {
    chan: ContextChannel,
    /// Puts from threads that cannot wait, in the channel's order: C's caller
    /// blocks in `dbPutNotifyBlocker` (`dbPutNotifyBlocker.cpp:135-161`)
    /// before its next put, so none is issued ahead of one queued before it.
    queue: parking_lot::Mutex<PutQueue>,
    /// Whether `queue` holds an unissued put; written only under its lock.
    queued: AtomicBool,
}

#[derive(Default)]
struct PutQueue {
    unissued: usize,
    /// Told when the last queued put and those before it are issued.
    last: Option<oneshot::Receiver<()>>,
}

impl LocalPuts {
    /// The next place in the channel's order.
    fn take_turn(self: &Arc<Self>) -> Turn {
        let (issued, last) = oneshot::channel();
        let mut queue = self.queue.lock();
        queue.unissued += 1;
        let before = queue.last.replace(last);
        self.queued.store(true, Ordering::Release);
        Turn {
            local: Arc::clone(self),
            before,
            _issued: issued,
        }
    }

    /// Run `put` on the caller's executor, as base awaited it in the caller's
    /// task: what a first poll bound (a timer) belongs to that executor.
    fn queue(
        put: impl Future<Output = Result<Option<PutCompletion>, String>> + Send + 'static,
    ) -> PutCompletion {
        match Reactor::current() {
            Some(reactor) => Box::pin(queued_put(reactor.spawn(put))),
            None => Box::pin(queued_put(spawn_background(CallbackPriority::Medium, put))),
        }
    }
}

/// A queued put's place in its channel's order. Dropping it tells the next
/// one, so it is dropped once its put and those before it are issued.
struct Turn {
    local: Arc<LocalPuts>,
    before: Option<oneshot::Receiver<()>>,
    _issued: oneshot::Sender<()>,
}

impl Turn {
    /// Until the puts queued before this one are issued.
    async fn wait_before(&mut self) {
        if let Some(before) = self.before.take() {
            let _ = before.await;
        }
    }
}

impl Drop for Turn {
    fn drop(&mut self) {
        let mut queue = self.local.queue.lock();
        queue.unissued -= 1;
        if queue.unissued == 0 {
            queue.last = None;
            self.local.queued.store(false, Ordering::Release);
        }
    }
}

/// A queued put's completion: the issue, then what it returned.
async fn queued_put<E: std::fmt::Display>(
    task: impl Future<Output = Result<Result<Option<PutCompletion>, String>, E>>,
) -> Result<(), String> {
    match task.await.map_err(|e| e.to_string())?? {
        Some(done) => done.await,
        None => Ok(()),
    }
}

#[async_trait::async_trait]
impl ClientChannel for LocalClientChannel {
    fn native_type(&self) -> Option<DbFieldType> {
        Some(self.local.chan.native_type())
    }

    fn element_count(&self) -> Option<u32> {
        Some(self.local.chan.element_count())
    }

    fn access(&self) -> (bool, bool) {
        (true, true)
    }

    fn subscribe_connection(
        &self,
        handler: Box<dyn Fn(Connection) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        handler(Connection::Connected(Connect {
            native_type: self.local.chan.native_type(),
            element_count: self.local.chan.element_count(),
            access: (true, true),
        }));
        Ok(ClientSubscription::new(handler))
    }

    async fn issue_get<'s>(
        &self,
        dbr_type: u16,
        count: u32,
        slot: &'s mut GetSlot,
    ) -> IssuedGet<'s> {
        slot.ready(self.local.chan.get(dbr_type, count))
    }

    async fn subscribe(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        self.local
            .chan
            .subscribe(dbr_type, count, mask, Call::Events(callback))
            .map(ClientSubscription::new)
    }

    async fn put(
        &self,
        value: EpicsValue,
        callback: bool,
    ) -> Result<Option<PutCompletion>, String> {
        if on_plain_thread() {
            let put = self.local.chan.put(value, callback);
            return match &self.bridge {
                Some(bridge) => bridge.block_on(put),
                None => block_on_sync(put).map_err(|e| e.to_string())?,
            };
        }
        if self.local.queued.load(Ordering::Acquire) {
            let mut turn = self.local.take_turn();
            return Ok(Some(LocalPuts::queue(async move {
                turn.wait_before().await;
                turn.local.chan.put(value, callback).await
            })));
        }
        let local = Arc::clone(&self.local);
        let mut put = Box::pin(async move { local.chan.put(value, callback).await });
        if let Poll::Ready(issued) = put.as_mut().poll(&mut Context::from_waker(Waker::noop())) {
            return issued;
        }
        let mut turn = self.local.take_turn();
        Ok(Some(LocalPuts::queue(async move {
            let issued = put.await;
            turn.wait_before().await;
            issued
        })))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;
    use std::time::Duration;

    const RECORD: RecordKey = RecordKey(1);

    /// [`Running::wait`] for [`RECORD`] on another thread; the receiver
    /// hears when it ends.
    fn waiting(running: &Arc<Running>) -> mpsc::Receiver<()> {
        let (ended, waited) = mpsc::channel();
        let running = Arc::clone(running);
        std::thread::spawn(move || {
            running.wait(RECORD);
            ended.send(()).unwrap();
        });
        waited
    }

    const SETTLE: Duration = Duration::from_millis(50);

    /// An entry waits for the runs going when it is taken, not for one
    /// started after.
    #[test]
    fn a_wait_is_for_the_runs_going_when_it_starts() {
        let running = Arc::new(Running::default());
        let going = Run::start(&running, RECORD);
        let waited = waiting(&running);
        let deadline = crate::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        // A wake that finds the waiter: it has read which runs are going.
        while running.ended.notify_all() == 0 {
            assert!(std::time::Instant::now() < deadline, "never waited");
            std::thread::sleep(Duration::from_millis(1));
        }
        let later = Run::start(&running, RECORD);
        assert!(waited.recv_timeout(SETTLE).is_err(), "before the run ends");
        drop(going);
        waited.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
        drop(later);
    }

    /// A put parked between polls, as one in `dbPutNotifyBlocker` is, holds
    /// up no entry.
    #[test]
    fn a_put_parked_between_polls_is_no_run() {
        let running = Arc::new(Running::default());
        let mut put = std::pin::pin!(running.run(RECORD, std::future::pending::<()>));
        let polled = put.as_mut().poll(&mut Context::from_waker(Waker::noop()));
        assert!(polled.is_pending());
        waiting(&running)
            .recv_timeout(fact_budget::FACT_BUDGET)
            .unwrap();
    }

    /// What a context's network callbacks were called with, its thread held
    /// in a callback of another circuit until [`Made::next`].
    struct Made {
        events: InProcessEvents,
        send: mpsc::Sender<(&'static str, usize)>,
        made: mpsc::Receiver<(&'static str, usize)>,
        go: Option<mpsc::Sender<()>>,
        /// Its drop waits for the held callback, so it is behind `go`.
        _hold: ClientSubscription,
    }

    impl Made {
        fn held() -> Self {
            let events = InProcessEvents::default();
            let (send, made) = mpsc::channel();
            let (go, going) = mpsc::channel::<()>();
            let going = parking_lot::Mutex::new(going);
            let (held, holding) = mpsc::channel();
            let hold = move |()| {
                held.send(()).unwrap();
                let _ = going.lock().recv();
            };
            let (_hold, calls) = events.network_callback(Box::new(hold)).unwrap();
            calls.call(0, ());
            holding.recv_timeout(fact_budget::FACT_BUDGET).unwrap();
            Self {
                events,
                send,
                made,
                go: Some(go),
                _hold,
            }
        }

        fn callback(&self, name: &'static str) -> (ClientSubscription, NetworkCalls<usize>) {
            let send = self.send.clone();
            let callback = move |with| send.send((name, with)).unwrap();
            self.events.network_callback(Box::new(callback)).unwrap()
        }

        fn take(&self) -> (&'static str, usize) {
            self.made.recv_timeout(fact_budget::FACT_BUDGET).unwrap()
        }

        /// The next `n` calls, with those waiting let go.
        fn next(&mut self, n: usize) -> Vec<(&'static str, usize)> {
            self.go.take();
            (0..n).map(|_| self.take()).collect()
        }
    }

    /// The calls of one circuit are made in the order it delivered what they
    /// are for, whichever callback came first.
    #[test]
    fn a_circuits_calls_are_made_in_the_order_it_delivered_them() {
        for b_first in [false, true] {
            let mut made = Made::held();
            let (a, b);
            if b_first {
                b = made.callback("b");
                a = made.callback("a");
            } else {
                a = made.callback("a");
                b = made.callback("b");
            }
            a.1.update(1, 1);
            a.1.update(1, 2);
            b.1.call(1, 3);
            b.1.update(1, 4);
            a.1.update(1, 5);
            assert_eq!(
                made.next(5),
                [("a", 1), ("a", 2), ("b", 3), ("b", 4), ("a", 5)]
            );
        }
    }

    /// Two circuits take turns, so neither waits for the other's backlog.
    #[test]
    fn circuits_take_turns_of_one_call() {
        let mut made = Made::held();
        let (a, b) = (made.callback("a"), made.callback("b"));
        for n in 0..3 {
            a.1.update(1, n);
        }
        b.1.update(2, 0);
        b.1.update(2, 1);
        assert_eq!(
            made.next(5),
            [("a", 0), ("b", 0), ("a", 1), ("b", 1), ("a", 2)]
        );
    }

    /// A callback that waits holds its own context's calls, no other's.
    #[test]
    fn a_waiting_callback_holds_its_own_context_only() {
        let mut made = Made::held();
        let own = made.callback("own");
        own.1.update(1, 1);
        let send = made.send.clone();
        let events = InProcessEvents::default();
        let other = move |with| send.send(("other", with)).unwrap();
        let other = events.network_callback(Box::new(other)).unwrap();
        other.1.update(1, 2);
        assert_eq!(made.take(), ("other", 2));
        assert_eq!(made.next(1), [("own", 1)]);
    }

    /// A callback whose channel changed circuits has the old circuit's calls
    /// first, and the new circuit's others wait behind its own there.
    #[test]
    fn a_callbacks_calls_keep_their_order_from_circuit_to_circuit() {
        let mut made = Made::held();
        let (a, b, up) = (
            made.callback("a"),
            made.callback("b"),
            made.callback("handler"),
        );
        a.1.update(2, 1);
        a.1.update(2, 2);
        up.1.call(2, 3);
        up.1.call(1, 4);
        b.1.update(1, 5);
        assert_eq!(
            made.next(5),
            [("a", 1), ("a", 2), ("handler", 3), ("handler", 4), ("b", 5)]
        );
    }

    /// A dropped subscription's waiting calls are not made and hold up none,
    /// not on the circuit they wait on nor behind it on the next.
    #[test]
    fn a_dropped_subscriptions_waiting_calls_are_not_made() {
        let mut made = Made::held();
        let (a, b) = (made.callback("a"), made.callback("b"));
        a.1.update(1, 1);
        b.1.update(1, 2);
        a.1.update(1, 3);
        a.1.update(2, 4);
        b.1.update(2, 5);
        drop(a.0);
        assert!(a.1.ended());
        a.1.update(1, 6);
        a.1.call(1, 7);
        b.1.update(2, 8);
        assert_eq!(made.next(3), [("b", 2), ("b", 5), ("b", 8)]);
    }

    /// Past [`NetworkCalls::UPDATES`] an update takes the place of the newest
    /// one waiting, so what the circuit delivered before another callback's
    /// call is still called before it, and each callback's last value comes.
    #[test]
    fn an_update_past_the_bound_takes_the_place_of_the_newest() {
        const BOUND: usize = NetworkCalls::<usize>::UPDATES;
        let mut made = Made::held();
        let (a, b) = (made.callback("a"), made.callback("b"));
        for n in 1..=BOUND {
            a.1.update(1, n);
        }
        b.1.update(1, 0);
        a.1.update(1, BOUND + 1);
        a.1.update(1, BOUND + 2);
        let mut calls = made.next(BOUND + 1);
        let last = calls.split_off(BOUND - 1);
        assert!(calls.into_iter().eq((1..BOUND).map(|n| ("a", n))));
        assert_eq!(last, [("a", BOUND + 2), ("b", 0)]);
    }

    /// Nor does an update pass another callback's call: a get's answer read
    /// after the events ahead of it is called before those behind it, so its
    /// value is not the last one stored.
    #[test]
    fn past_the_bound_no_update_passes_another_callbacks_call() {
        const BOUND: usize = NetworkCalls::<usize>::UPDATES;
        let mut made = Made::held();
        let (a, get, other) = (
            made.callback("a"),
            made.callback("get"),
            made.callback("other"),
        );
        for n in 1..=BOUND {
            a.1.update(1, n);
        }
        get.1.call(1, 0);
        a.1.update(1, BOUND + 1);
        // One on another circuit is passed by none of this one's.
        other.1.call(2, 0);
        a.1.update(1, BOUND + 2);
        let mut calls = made.next(BOUND + 3);
        assert_eq!(calls.remove(1), ("other", 0), "the circuits take turns");
        let last = calls.split_off(BOUND);
        assert!(calls.into_iter().eq((1..=BOUND).map(|n| ("a", n))));
        assert_eq!(last, [("get", 0), ("a", BOUND + 2)]);
    }

    /// Only an update of the same circuit is replaced: an outage is called
    /// however many updates wait, and nothing merges across it.
    #[test]
    fn past_the_bound_no_call_and_no_other_circuits_update_is_replaced() {
        const BOUND: usize = NetworkCalls::<usize>::UPDATES;
        let mut made = Made::held();
        let a = made.callback("a");
        for n in 1..=BOUND {
            a.1.update(1, n);
        }
        a.1.call(1, 1001);
        a.1.update(1, 1002);
        a.1.update(2, 1003);
        a.1.update(2, 1004);
        let mut calls = made.next(BOUND + 3);
        let last = calls.split_off(BOUND - 1);
        assert!(calls.into_iter().eq((1..BOUND).map(|n| ("a", n))));
        assert_eq!(last, [("a", BOUND), ("a", 1001), ("a", 1002), ("a", 1004)]);
    }

    /// The calls waiting when the context goes are dropped, and it takes in
    /// no more.
    #[test]
    fn a_dropped_context_makes_no_waiting_call() {
        let mut made = Made::held();
        let (a, calls) = made.callback("a");
        calls.update(1, 1);
        drop(std::mem::take(&mut made.events));
        calls.update(1, 2);
        calls.call(1, 3);
        assert!(calls.network.queue.lock().circuits.is_empty());
        let Made { send, made, go, .. } = made;
        drop((go, send));
        drop(a);
        let ended = made.recv_timeout(fact_budget::FACT_BUDGET);
        assert_eq!(ended, Err(mpsc::RecvTimeoutError::Disconnected));
    }

    /// A callback that parks takes its thread's park token, and with it no
    /// pass and no stop the thread was asked for meanwhile.
    #[test]
    fn a_deliverer_hears_what_it_is_asked_while_a_callback_parks() {
        let deliverer = Deliverer::default();
        let (begin, begun) = mpsc::channel();
        let asked = Arc::new(std::sync::Barrier::new(2));
        let pass = {
            let asked = asked.clone();
            move || {
                begin.send(()).unwrap();
                asked.wait();
                std::thread::park_timeout(Duration::ZERO);
            }
        };
        let (priority, stack) = (own_priority(), StackSizeClass::Medium);
        deliverer.start("test", priority, stack, pass).unwrap();
        let next = || begun.recv_timeout(fact_budget::FACT_BUDGET);
        assert_eq!(next(), Ok(()));
        deliverer.wake();
        asked.wait();
        assert_eq!(next(), Ok(()), "the wake");
        deliverer.stop();
        asked.wait();
        assert_eq!(next(), Err(mpsc::RecvTimeoutError::Disconnected));
    }

    /// The default service is the database whose `ca_link_init` ran last,
    /// and none once that one is gone.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn create_opens_on_the_last_database_ca_link_init_installed() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        async fn opens(name: &str) -> bool {
            let ctx = CaClientContext::create().expect("an installed service");
            ctx.create_channel(name).await.is_some()
        }
        assert!(CaClientContext::create().is_none(), "nothing installed yet");
        let a = PvDatabase::new();
        a.add_pv("A:ONLY", EpicsValue::Double(1.0)).await.unwrap();
        assert!(a.ca_link_init());
        assert!(opens("A:ONLY").await);
        let b = PvDatabase::new();
        b.add_pv("B:ONLY", EpicsValue::Double(2.0)).await.unwrap();
        assert!(b.ca_link_init());
        assert!(opens("B:ONLY").await);
        assert!(!opens("A:ONLY").await, "the first database still serves");
        b.ca_link_shutdown();
        drop(b);
        assert!(
            CaClientContext::create().is_none(),
            "a gone database still serves"
        );
        drop(a);
    }

    /// Work on the default service starts once there is one and its build is
    /// over, whichever of the two comes last, in the order it came; what was
    /// dropped before never starts.
    #[epics_macros_rs::epics_test]
    async fn work_waits_for_a_built_default_service() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (begun, starts) = std::sync::mpsc::channel();
        let work = |name: &'static str| {
            let begun = begun.clone();
            CaClientContext::on_default_service(move |ctx| {
                begun.send(name).unwrap();
                ctx.spawn(std::future::pending())
            })
            .expect("work that waits, or its task")
        };
        let started = || starts.try_iter().collect::<Vec<_>>();

        let _first = work("first");
        let replaced = work("replaced");
        drop(replaced);
        let _second = work("second");
        assert_eq!(DEFAULT_SERVICE.read().unwrap().waiting.len(), 2);
        let db = Arc::new(PvDatabase::new());
        let build = crate::server::scan::BuildHold::of(&db);
        assert!(db.ca_link_init());
        let _during = work("during the build");
        assert_eq!(started(), [""; 0]);
        drop(build);
        assert_eq!(started(), ["first", "second", "during the build"]);
        let _after = work("after");
        assert_eq!(started(), ["after"]);

        db.ca_link_shutdown();
        drop(db);
        let _late = work("no database");
        assert_eq!(started(), [""; 0]);
        let unbuilt = PvDatabase::new();
        assert!(unbuilt.ca_link_init());
        assert_eq!(started(), ["no database"]);
    }

    /// Dropping begun work ends its task, whether it began at once or waited
    /// and saw a second service installed; work that made none is `None`.
    #[epics_macros_rs::epics_test]
    async fn dropped_work_ends_its_task() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let work = || {
            let (held, ended) = oneshot::channel::<()>();
            let work = CaClientContext::on_default_service(|ctx| {
                ctx.spawn(async move {
                    let _held = held;
                    std::future::pending().await
                })
            });
            (work.expect("work that waits, or its task"), ended)
        };

        let waited = work();
        let [one, other] = [PvDatabase::new(), PvDatabase::new()];
        assert!(one.ca_link_init());
        assert!(other.ca_link_init());
        let at_once = work();
        assert!(CaClientContext::on_default_service(|_| None).is_none());
        for (work, ended) in [waited, at_once] {
            drop(work);
            assert!(ended.await.is_err());
        }
    }

    /// A database whose `ca_link_init` refused (no reactor) is not installed.
    #[cfg(tokio_backend)]
    #[test]
    fn a_refused_ca_link_init_installs_nothing() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let db = PvDatabase::new();
        assert!(!db.ca_link_init());
        assert!(CaClientContext::create().is_none());
    }

    /// The wait for a client ends when one is installed, and when none can
    /// come: the database was isolated or is gone.
    #[epics_macros_rs::epics_test]
    async fn the_wait_for_a_client_ends_with_it_or_the_chance_of_it() {
        use crate::server::database::{LinkRef, LinkSet};

        /// Whether the link set has a client.
        #[derive(Clone)]
        struct Client(bool);

        #[async_trait::async_trait]
        impl LinkSet for Client {
            fn is_connected(&self, _: LinkRef<'_>) -> bool {
                false
            }

            async fn get_value(&self, _: LinkRef<'_>) -> Option<EpicsValue> {
                None
            }

            fn ca_client_service(&self) -> Option<Arc<dyn CaClientService>> {
                self.0.then(|| Arc::new(self.clone()) as _)
            }
        }

        #[async_trait::async_trait]
        impl CaClientService for Client {
            async fn create_channel(
                &self,
                _: &[u8],
                _: &InProcessEvents,
            ) -> Option<Arc<dyn ClientChannel>> {
                None
            }
        }

        fn ended(wait: std::pin::Pin<&mut impl Future>) -> bool {
            let mut cx = Context::from_waker(Waker::noop());
            wait.poll(&mut cx).is_ready()
        }

        let [installed, isolated, gone] = [(); 3].map(|()| PvDatabase::new());
        let contexts = [&installed, &isolated, &gone].map(PvDatabase::ca_client);
        let mut waits = contexts.each_ref().map(|c| Box::pin(c.client_installed()));
        for wait in &mut waits {
            assert!(!ended(wait.as_mut()));
        }
        installed
            .register_link_set("ca", Arc::new(Client(false)))
            .await;
        assert!(!ended(waits[0].as_mut()), "a link set without a client");
        installed
            .register_link_set("ca", Arc::new(Client(true)))
            .await;
        isolated.ca_link_isolate();
        drop(gone);
        for (wait, end) in waits.iter_mut().zip(["installed", "isolated", "gone"]) {
            assert!(ended(wait.as_mut()), "{end}");
        }
        for ctx in &contexts {
            assert!(ended(std::pin::pin!(ctx.client_installed())));
        }
    }
}
