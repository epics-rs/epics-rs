//! The network context of the IOC's CA client
//! ([`epics_base_rs::server::database::CaClientContext`]): the channels a
//! record opens itself on a name its own database does not serve, run on
//! the CA links' shared client.

use std::collections::{HashMap, VecDeque};
use std::sync::Arc;
use std::task::{Context, Poll, Waker};

use futures_util::StreamExt;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::sync::broadcast;
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientSubscription, Connect, Connection, GetSlot,
    InProcessEvents, IssuedGet, Ordered, OrderedReads, OrderedSubscription, PutCompletion,
};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};

use super::CaLinkResolver;
use crate::client::{CaChannel, ConnState, ConnectionEvent, DbrType};

#[async_trait::async_trait]
impl CaClientService for CaLinkResolver {
    async fn create_channel(
        &self,
        name: &[u8],
        events: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let client = self.client().await.ok()?;
        let channel = client.create_channel(name);
        let sent = channel.clone();
        Some(Arc::new(NetChannel {
            events: events.clone(),
            turns: Turns::new(move || Sent::from(sent.conn_sent())),
            channel,
        }))
    }
}

struct NetChannel {
    /// Its context's: its handlers and monitors are called there.
    events: InProcessEvents,
    /// What its handlers and monitors are called with, in turn.
    turns: Arc<Turns>,
    channel: CaChannel,
}

/// What a channel's callbacks were last sent: its outages, and what the
/// connect of the connection it holds found.
#[derive(Clone, Copy)]
struct Sent {
    outages: u64,
    connection: Option<Connect>,
}

impl From<ConnState> for Sent {
    fn from(state: ConnState) -> Self {
        let (read, write) = (state.fold.read, state.fold.write);
        Self {
            outages: state.fold.outages,
            connection: state
                .connection()
                .map(|(native_type, element_count)| Connect {
                    native_type,
                    element_count,
                    access: (read, write),
                }),
        }
    }
}

/// The next connection-handler call that brings `reported` (whether the
/// handler was last told connected, and the outages it was told of) to
/// `sent`. A handler told connected is told of any outage since, the
/// connection back or not; a `Connected` is made only for the connection
/// `sent` holds, with what its connect found, so a connection that came
/// and went between two reads is not reported, as nothing read from it
/// would still hold. The first call is the state the channel is in, a
/// disconnected one waiting for its connect.
fn next_edge(reported: &mut Option<(bool, u64)>, sent: Sent) -> Option<Connection> {
    let (connected, outages) = reported.unwrap_or((false, sent.outages));
    let (next, call) = match sent.connection {
        _ if connected && sent.outages > outages => {
            ((false, sent.outages), Some(Connection::Disconnected))
        }
        Some(connect) if !connected => ((true, sent.outages), Some(Connection::Connected(connect))),
        _ => ((connected, sent.outages.max(outages)), None),
    };
    *reported = Some(next);
    call
}

/// The base DBF of a CA `DBR_*` request type.
fn dbr_base(dbr_type: u16) -> Option<DbFieldType> {
    DbFieldType::from_u16(dbr_type % 7).ok()
}

/// A get's answer as [`ClientChannel::issue_get`] gives it.
fn got_as(dbr_type: u16, got: CaResult<Snapshot>) -> Result<Snapshot, String> {
    let mut snapshot = got.map_err(|e| e.to_string())?;
    if let Some(base) = dbr_base(dbr_type) {
        snapshot.value = snapshot.value.convert_to(base);
    }
    Ok(snapshot)
}

/// A channel's calls on its context's network thread, of its connection
/// handlers and its subscriptions, queued in the order the client's callback
/// thread makes them. Each target's route takes its next call only when that
/// call is the channel's next, so the thread makes them in that order
/// whichever route it polls first, as libca makes them all on its receive
/// thread.
///
/// A connection change is queued from the state the channel's callbacks
/// were sent whenever the turns are locked: that state moves only on the
/// callback thread, between the calls queued there, so every call made
/// before a change is queued before the lock that reads it.
struct Turns {
    sent: Box<dyn Fn() -> Sent + Send + Sync>,
    state: parking_lot::Mutex<TurnState>,
}

#[derive(Default)]
struct TurnState {
    order: Order,
    handlers: HashMap<u64, Handler>,
    events: HashMap<u64, Calls<CaResult<Snapshot>>>,
    ordered: HashMap<u64, Calls<Ordered>>,
    next_target: u64,
    /// The network thread's, from a route that found nothing to take.
    waker: Option<Waker>,
}

/// The targets of the queued calls, oldest first.
#[derive(Default)]
struct Order {
    targets: VecDeque<u64>,
    /// The calls queued so far, each numbered by it.
    queued: u64,
    /// The number of the newest connection change.
    last_change: u64,
}

impl Order {
    fn next(&mut self, target: u64) -> u64 {
        self.targets.push_back(target);
        self.queued += 1;
        self.queued
    }
}

#[derive(Default)]
struct Handler {
    /// What [`next_edge`] last queued.
    reported: Option<(bool, u64)>,
    calls: VecDeque<Connection>,
}

/// One subscription's queued calls.
struct Calls<T> {
    calls: VecDeque<T>,
    /// The number of its newest call when that is an update.
    newest_update: Option<u64>,
}

impl<T> Default for Calls<T> {
    fn default() -> Self {
        Self {
            calls: VecDeque::new(),
            newest_update: None,
        }
    }
}

impl<T> Calls<T> {
    /// The bound past which an update replaces the update behind it.
    const UPDATES: usize = 256;

    /// Queue `call`. An `update` past [`Self::UPDATES`] replaces this
    /// subscription's newest when that is an update no connection change
    /// was queued after.
    fn push(&mut self, order: &mut Order, target: u64, call: T, update: bool) {
        let merge = update
            && self.calls.len() >= Self::UPDATES
            && self.newest_update.is_some_and(|n| n > order.last_change);
        match self.calls.back_mut() {
            Some(newest) if merge => *newest = call,
            _ => {
                let n = order.next(target);
                self.calls.push_back(call);
                self.newest_update = update.then_some(n);
            }
        }
    }
}

impl TurnState {
    /// Queue each handler's calls up to `sent`; whether any was.
    fn catch_up(&mut self, sent: Sent) -> bool {
        let queued = self.order.queued;
        let Self {
            order, handlers, ..
        } = self;
        for (&target, handler) in handlers.iter_mut() {
            while let Some(edge) = next_edge(&mut handler.reported, sent) {
                order.last_change = order.next(target);
                handler.calls.push_back(edge);
            }
        }
        self.order.queued != queued
    }

    fn target(&mut self) -> u64 {
        self.next_target += 1;
        self.next_target
    }

    fn remove(&mut self, target: u64) {
        self.order.targets.retain(|&t| t != target);
        self.handlers.remove(&target);
        self.events.remove(&target);
        self.ordered.remove(&target);
    }
}

impl Turns {
    fn new(sent: impl Fn() -> Sent + Send + Sync + 'static) -> Arc<Self> {
        Arc::new(Self {
            sent: Box::new(sent),
            state: parking_lot::Mutex::default(),
        })
    }

    /// Make `change` once the handlers are caught up, and wake the network
    /// thread to what it queued.
    fn change<R>(&self, change: impl FnOnce(&mut TurnState) -> R) -> R {
        let mut state = self.state.lock();
        state.catch_up((self.sent)());
        let made = change(&mut state);
        let waker = state.waker.take();
        drop(state);
        if let Some(waker) = waker {
            waker.wake();
        }
        made
    }

    /// A new target, which `add` files, its calls ending with the returned
    /// [`Target`].
    fn add(self: &Arc<Self>, add: impl FnOnce(&mut TurnState, u64)) -> Target {
        let target = self.change(|state| {
            let target = state.target();
            add(state, target);
            target
        });
        Target {
            turns: self.clone(),
            target,
        }
    }

    /// `target`'s next call, once it is the channel's next.
    fn take<T>(
        &self,
        target: u64,
        cx: &mut Context<'_>,
        calls: impl FnOnce(&mut TurnState) -> Option<&mut VecDeque<T>>,
    ) -> Poll<Option<T>> {
        let mut state = self.state.lock();
        if state.catch_up((self.sent)()) {
            // Another route may have been passed over before its call was.
            cx.waker().wake_by_ref();
        }
        if state.order.targets.front() == Some(&target)
            && let Some(call) = calls(&mut state).and_then(VecDeque::pop_front)
        {
            state.order.targets.pop_front();
            return Poll::Ready(Some(call));
        }
        state.waker = Some(cx.waker().clone());
        Poll::Pending
    }

    /// `target`'s subscription event.
    fn event(&self, target: u64, event: CaResult<Snapshot>) {
        let update = event.is_ok();
        self.change(|state| {
            let TurnState { order, events, .. } = state;
            if let Some(calls) = events.get_mut(&target) {
                calls.push(order, target, event, update);
            }
        })
    }

    /// `target`'s ordered subscription event.
    fn ordered_event(&self, target: u64, event: CaResult<Snapshot>) {
        let update = event.is_ok();
        self.change(|state| {
            let TurnState { order, ordered, .. } = state;
            if let Some(calls) = ordered.get_mut(&target) {
                calls.push(order, target, Ordered::Event(event), update);
            }
        })
    }

    /// The answer of a read `target` made.
    fn read(&self, target: u64, dbr_type: u16, got: CaResult<Snapshot>) {
        let got = got_as(dbr_type, got);
        self.change(|state| {
            let TurnState { order, ordered, .. } = state;
            let Some(calls) = ordered.get_mut(&target) else {
                return;
            };
            match got {
                Ok(snapshot) => {
                    calls.push(order, target, Ordered::Read(snapshot), false);
                    calls.push(order, target, Ordered::ReadDone(Ok(())), false);
                }
                Err(e) => calls.push(order, target, Ordered::ReadDone(Err(e)), false),
            }
        })
    }
}

/// A handler's or subscription's place in [`Turns`]: dropped, its calls
/// still queued go, so they hold up no other target's.
struct Target {
    turns: Arc<Turns>,
    target: u64,
}

impl Drop for Target {
    fn drop(&mut self) {
        let target = self.target;
        self.turns.change(|state| state.remove(target));
    }
}

/// Each change of `events`, as a wake only.
fn wakes(
    events: broadcast::Receiver<ConnectionEvent>,
) -> impl futures_util::Stream<Item = ()> + Send {
    futures_util::stream::unfold(events, |mut events| async move {
        use broadcast::error::RecvError;
        match events.recv().await {
            Ok(_) | Err(RecvError::Lagged(_)) => Some(((), events)),
            Err(RecvError::Closed) => None,
        }
    })
    .fuse()
}

#[async_trait::async_trait]
impl ClientChannel for NetChannel {
    fn native_type(&self) -> Option<DbFieldType> {
        self.channel.native_field_type().ok()
    }

    fn element_count(&self) -> Option<u32> {
        self.channel.element_count().ok()
    }

    fn access(&self) -> (bool, bool) {
        let rights = self.channel.access_rights();
        (rights.read, rights.write)
    }

    fn subscribe_connection(
        &self,
        handler: Box<dyn Fn(Connection) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        let place = self.turns.add(|state, target| {
            state.handlers.insert(target, Handler::default());
        });
        let (turns, target) = (self.turns.clone(), place.target);
        let mut wakes = Box::pin(wakes(self.channel.connection_events()));
        let changes = Box::new(move |cx: &mut Context<'_>| {
            while let Poll::Ready(Some(())) = wakes.poll_next_unpin(cx) {}
            turns.take(target, cx, |state| {
                state.handlers.get_mut(&target).map(|h| &mut h.calls)
            })
        });
        let route = self.events.subscribe_network_connection(changes, handler)?;
        Ok(ClientSubscription::new((route, place)))
    }

    /// Until the channel takes requests, read from the client's own state: a
    /// handler would wait its turn behind the context's network callbacks.
    async fn connected(&self) -> Option<Connect> {
        let mut changes = self.channel.connection_events();
        loop {
            let found = self.channel.with_snapshot(|found| {
                Ok(Connect {
                    native_type: found.native_type,
                    element_count: found.element_count,
                    access: (found.access_rights.read, found.access_rights.write),
                })
            });
            if found.is_ok() {
                return found.ok();
            }
            if let Err(broadcast::error::RecvError::Closed) = changes.recv().await {
                return None;
            }
        }
    }

    async fn issue_get<'s>(
        &self,
        dbr_type: u16,
        count: u32,
        slot: &'s mut GetSlot,
    ) -> IssuedGet<'s> {
        let reply = match self.channel.get_with_completion(dbr_type, count).await {
            Ok(reply) => reply,
            Err(e) => return slot.ready(Err(e.to_string())),
        };
        IssuedGet::Pending(Box::pin(async move {
            let mut snapshot = reply.await.map_err(|e| e.to_string())?;
            if let Some(base) = dbr_base(dbr_type) {
                snapshot.value = snapshot.value.convert_to(base);
            }
            Ok(snapshot)
        }))
    }

    async fn subscribe(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        let wire_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let place = self.turns.add(|state, target| {
            state.events.insert(target, Calls::default());
        });
        let (turns, target) = (self.turns.clone(), place.target);
        let monitor = self
            .channel
            .subscribe_callback_dbr_type(mask, wire_type, count, move |event| {
                turns.event(target, event)
            })
            .await
            .map_err(|e| e.to_string())?;
        let turns = self.turns.clone();
        let values = Box::new(move |cx: &mut Context<'_>| {
            turns.take(target, cx, |state| {
                state.events.get_mut(&target).map(|c| &mut c.calls)
            })
        });
        let route = self.events.subscribe_network(values, callback)?;
        Ok(ClientSubscription::new((route, monitor, place)))
    }

    /// The updates arrive through a callback subscription and the reads
    /// through [`crate::client::CaChannel::get_ordered`]: both are called
    /// on the client's callback thread in the circuit's order, into the
    /// channel's [`Turns`].
    async fn subscribe_ordered(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(Ordered) + Send + Sync>,
    ) -> Result<OrderedSubscription, String> {
        let wire_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let place = self.turns.add(|state, target| {
            state.ordered.insert(target, Calls::default());
        });
        let (turns, target) = (self.turns.clone(), place.target);
        let monitor = self
            .channel
            .subscribe_callback_dbr_type(mask, wire_type, count, move |event| {
                turns.ordered_event(target, event)
            })
            .await
            .map_err(|e| e.to_string())?;
        let turns = self.turns.clone();
        let values = Box::new(move |cx: &mut Context<'_>| {
            turns.take(target, cx, |state| {
                state.ordered.get_mut(&target).map(|c| &mut c.calls)
            })
        });
        let subscription = self.events.subscribe_network_ordered(values, callback)?;
        let (channel, turns) = (self.channel.clone(), self.turns.clone());
        let reads: OrderedReads = Box::new(move |count: u32| {
            let (channel, turns) = (channel.clone(), turns.clone());
            Box::pin(async move {
                channel
                    .get_ordered(dbr_type, count, move |got| {
                        turns.read(target, dbr_type, got)
                    })
                    .await
            })
        });
        let held = ClientSubscription::new((subscription, monitor, place));
        Ok(OrderedSubscription::new(held, Some(reads)))
    }

    async fn put(
        &self,
        value: EpicsValue,
        callback: bool,
    ) -> Result<Option<PutCompletion>, String> {
        // CA has no type for these: as doubles they lose digits, and 5 is
        // "5.000000" to a string.
        let typed = !matches!(
            value.db_field_type(),
            DbFieldType::Int64 | DbFieldType::UInt64 | DbFieldType::ULong
        );
        let dbr_type = value.dbr_type() as u16;
        let channel = &self.channel;
        let sent = match (callback, typed) {
            (false, true) => channel
                .put_as_dbr_nowait(dbr_type, &value)
                .await
                .map(|()| None),
            (false, false) => channel.put_nowait(&value).await.map(|()| None),
            (true, true) => channel
                .put_as_dbr_with_completion(dbr_type, &value)
                .await
                .map(|done| Some(completion(done))),
            (true, false) => channel
                .put_with_completion(&value)
                .await
                .map(|done| Some(completion(done))),
        };
        sent.map_err(|e| e.to_string())
    }
}

fn completion(done: impl Future<Output = CaResult<()>> + Send + 'static) -> PutCompletion {
    Box::pin(async move { done.await.map_err(|e| e.to_string()) })
}

#[cfg(test)]
mod tests {
    use super::*;

    const CONNECT: Connect = Connect {
        native_type: DbFieldType::Double,
        element_count: 1,
        access: (true, true),
    };

    fn sent(connected: bool, outages: u64) -> Sent {
        Sent {
            outages,
            connection: connected.then_some(CONNECT),
        }
    }

    fn edges(reported: &mut Option<(bool, u64)>, now: Sent) -> Vec<Connection> {
        std::iter::from_fn(|| next_edge(reported, now)).collect()
    }

    /// An outage over before the state is read is still a `Disconnected`
    /// then a `Connected`.
    #[test]
    fn an_outage_over_before_the_state_is_read_is_two_calls() {
        use Connection::{Connected, Disconnected};
        let mut reported = None;
        assert_eq!(edges(&mut reported, sent(false, 0)), []);
        assert_eq!(edges(&mut reported, sent(true, 0)), [Connected(CONNECT)]);
        assert_eq!(
            edges(&mut reported, sent(true, 2)),
            [Disconnected, Connected(CONNECT)]
        );
        assert_eq!(edges(&mut reported, sent(false, 3)), [Disconnected]);
        assert_eq!(edges(&mut reported, sent(false, 3)), []);
    }

    /// A connection that came and went before the state is read is not
    /// reported: the handler reads what its connect found from the call,
    /// and an ended connection has nothing left to read.
    #[test]
    fn a_connection_ended_before_the_state_is_read_is_not_reported() {
        use Connection::{Connected, Disconnected};
        let mut reported = None;
        assert_eq!(edges(&mut reported, sent(false, 0)), []);
        assert_eq!(edges(&mut reported, sent(false, 1)), []);
        assert_eq!(edges(&mut reported, sent(true, 1)), [Connected(CONNECT)]);
        assert_eq!(edges(&mut reported, sent(false, 3)), [Disconnected]);
        let array = Connect {
            element_count: 8,
            ..CONNECT
        };
        let now = Sent {
            outages: 3,
            connection: Some(array),
        };
        assert_eq!(edges(&mut reported, now), [Connected(array)]);
    }

    /// The first call is the state the channel is in when first asked, not
    /// the outages before it.
    #[test]
    fn the_first_call_is_the_state_when_asked() {
        let connected = Connection::Connected(CONNECT);
        let mut reported = None;
        assert_eq!(edges(&mut reported, sent(true, 2)), [connected]);
        let mut reported = None;
        assert_eq!(edges(&mut reported, sent(false, 2)), []);
        assert_eq!(edges(&mut reported, sent(true, 2)), [connected]);
    }
    mod turns {
        use super::*;
        use Connection::{Connected, Disconnected};
        use epics_base_rs::types::EpicsValue;

        #[derive(Debug, PartialEq)]
        enum Call {
            Conn(Connection),
            Value(f64),
        }

        /// A channel's turns, its sent state moved by the test as the
        /// callback thread moves it, with a handler and a subscription.
        struct Channel {
            turns: Arc<Turns>,
            sent: Arc<parking_lot::Mutex<Sent>>,
            handler: Target,
            sub: Option<Target>,
        }

        fn channel() -> Channel {
            let sent = Arc::new(parking_lot::Mutex::new(super::sent(true, 0)));
            let read = sent.clone();
            let turns = Turns::new(move || *read.lock());
            let handler = turns.add(|state, target| {
                state.handlers.insert(target, Handler::default());
            });
            let sub = turns.add(|state, target| {
                state.events.insert(target, Calls::default());
            });
            Channel {
                turns,
                sent,
                handler,
                sub: Some(sub),
            }
        }

        fn value(v: f64) -> CaResult<Snapshot> {
            let at = std::time::SystemTime::UNIX_EPOCH;
            Ok(Snapshot::new(EpicsValue::Double(v), 0, 0, at))
        }

        impl Channel {
            /// The callback thread: the sent state moves, then `v` is called.
            fn event(&self, sent: Sent, v: f64) {
                *self.sent.lock() = sent;
                self.turns.event(self.sub().target, value(v));
            }

            fn take_conn(&self) -> Option<Call> {
                let target = self.handler.target;
                let mut cx = Context::from_waker(Waker::noop());
                match self.turns.take(target, &mut cx, |state| {
                    state.handlers.get_mut(&target).map(|h| &mut h.calls)
                }) {
                    Poll::Ready(Some(c)) => Some(Call::Conn(c)),
                    _ => None,
                }
            }

            fn sub(&self) -> &Target {
                self.sub.as_ref().expect("the subscription")
            }

            fn take_value(&self) -> Option<Call> {
                let target = self.sub().target;
                let mut cx = Context::from_waker(Waker::noop());
                match self.turns.take(target, &mut cx, |state| {
                    state.events.get_mut(&target).map(|c| &mut c.calls)
                }) {
                    Poll::Ready(Some(Ok(s))) => match s.value {
                        EpicsValue::Double(v) => Some(Call::Value(v)),
                        other => panic!("{other:?}"),
                    },
                    _ => None,
                }
            }

            /// The network thread: each pass polls the routes in the order
            /// given, until a pass takes nothing.
            fn network(&self, handler_first: bool) -> Vec<Call> {
                let mut made = Vec::new();
                loop {
                    let pass = if handler_first {
                        [self.take_conn(), self.take_value()]
                    } else {
                        [self.take_value(), self.take_conn()]
                    };
                    let took = pass.into_iter().flatten().collect::<Vec<_>>();
                    if took.is_empty() {
                        return made;
                    }
                    made.extend(took);
                }
            }
        }

        /// An outage the callback thread went through between two values
        /// reaches the handler between them, whichever route the network
        /// thread polls first.
        #[test]
        fn a_change_is_called_in_its_place_among_the_values() {
            for handler_first in [false, true] {
                let ch = channel();
                ch.event(sent(true, 0), 1.0);
                ch.event(sent(true, 1), 2.0);
                assert_eq!(
                    ch.network(handler_first),
                    [
                        Call::Conn(Connected(CONNECT)),
                        Call::Value(1.0),
                        Call::Conn(Disconnected),
                        Call::Conn(Connected(CONNECT)),
                        Call::Value(2.0),
                    ],
                    "handler first: {handler_first}"
                );
            }
        }

        /// A change the network thread reads before any value follows it is
        /// queued behind the values the callback thread made before it.
        #[test]
        fn a_change_read_by_the_network_thread_waits_for_the_values_before_it() {
            let ch = channel();
            assert_eq!(ch.take_conn(), Some(Call::Conn(Connected(CONNECT))));
            ch.event(sent(true, 0), 1.0);
            *ch.sent.lock() = sent(false, 1);
            assert_eq!(ch.take_conn(), None, "called before the value ahead of it");
            assert_eq!(
                ch.network(true),
                [Call::Value(1.0), Call::Conn(Disconnected)]
            );
        }

        /// A target's calls go with it, so they hold up no other target's.
        #[test]
        fn a_dropped_targets_calls_hold_up_no_other() {
            let mut ch = channel();
            assert_eq!(ch.take_conn(), Some(Call::Conn(Connected(CONNECT))));
            ch.event(sent(true, 0), 1.0);
            *ch.sent.lock() = sent(false, 1);
            assert_eq!(ch.take_conn(), None);
            drop(ch.sub.take());
            assert_eq!(ch.take_conn(), Some(Call::Conn(Disconnected)));
        }

        /// Past [`Calls::UPDATES`] an update replaces the subscription's
        /// newest, unless a connection change was queued after it.
        #[test]
        fn an_update_past_the_bound_merges_only_up_to_a_change() {
            let fill = || {
                let (mut order, mut calls) = (Order::default(), Calls::<u32>::default());
                for v in 0..Calls::<u32>::UPDATES as u32 {
                    calls.push(&mut order, 1, v, true);
                }
                (order, calls)
            };
            let (mut order, mut calls) = fill();
            calls.push(&mut order, 1, 999, true);
            assert_eq!(calls.calls.len(), Calls::<u32>::UPDATES);
            assert_eq!(calls.calls.back(), Some(&999));
            assert_eq!(order.targets.len(), Calls::<u32>::UPDATES);

            let (mut order, mut calls) = fill();
            order.last_change = order.next(2);
            calls.push(&mut order, 1, 999, true);
            assert_eq!(calls.calls.len(), Calls::<u32>::UPDATES + 1);
            assert_eq!(order.targets.back(), Some(&1));
        }
    }
}
