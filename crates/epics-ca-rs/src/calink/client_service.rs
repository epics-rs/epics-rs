//! The network context of the IOC's CA client
//! ([`epics_base_rs::server::database::CaClientContext`]): the channels a
//! record opens itself on a name its own database does not serve, run on
//! the CA links' shared client.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};

use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::sync::broadcast;
use epics_base_rs::server::database::{
    AnswerCallback, CaClientService, ClientChannel, ClientSubscription, Connect, Connection,
    GetSlot, InProcessEvents, IssuedGet, NetworkCalls, Ordered, OrderedReads, OrderedSubscription,
    PutCompletion,
};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};

use super::CaLinkResolver;
use crate::client::{CaChannel, ConnState, DbrType};

#[async_trait::async_trait]
impl CaClientService for CaLinkResolver {
    async fn create_channel(
        &self,
        name: &[u8],
        events: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let client = self.client().await.ok()?;
        let intake = Arc::new(ChannelIntake::default());
        let shown = intake.clone();
        let channel = client.create_context_channel(
            name,
            Box::new(move |state, circuit| shown.connection(state, circuit)),
        );
        Some(Arc::new(NetChannel {
            events: events.clone(),
            intake,
            channel,
            answers: OnceLock::new(),
        }))
    }
}

struct NetChannel {
    /// Its context's: its handlers and monitors are called there.
    events: InProcessEvents,
    intake: Arc<ChannelIntake>,
    channel: CaChannel,
    /// Calls the callbacks of its gets and puts. Its drop, as
    /// `ca_clear_channel`, calls none of those outstanding.
    answers: OnceLock<Result<Answers, String>>,
}

/// The callback of a get or a put, with its answer.
type Answer = Box<dyn FnOnce() + Send>;

struct Answers {
    calls: NetworkCalls<Answer>,
    _held: parking_lot::Mutex<ClientSubscription>,
}

impl NetChannel {
    /// Queues an answer where the circuit delivers it, for `done`.
    fn answer<T: Send + 'static, U: 'static>(
        &self,
        done: AnswerCallback<U>,
        take: impl FnOnce(CaResult<T>) -> Result<U, String> + Send + 'static,
    ) -> Result<impl FnOnce(CaResult<T>) + Send + 'static, String> {
        let answers = (self.answers).get_or_init(|| {
            let answered = Box::new(|answer: Answer| answer());
            let (held, calls) = self.events.network_callback(answered)?;
            Ok(Answers {
                calls,
                _held: held.into(),
            })
        });
        let calls = (answers.as_ref().map_err(String::clone)?).calls.clone();
        let intake = self.intake.clone();
        Ok(move |answer| calls.call(intake.circuit(), Box::new(move || done(take(answer)))))
    }
}

/// Takes what a channel's circuit delivers where it delivers it, connects
/// and disconnects on the client's coordinator and all else on the circuit's
/// read loop, which waits for the coordinator ([`crate::client`]'s
/// `ConnObserver` and `DirectSink`). Each event is queued as a call there,
/// so the context's calls stand in the circuit's order whichever of its
/// channels they are for.
#[derive(Default)]
struct ChannelIntake {
    /// Of the last state.
    circuit: AtomicU64,
    shown: parking_lot::Mutex<Shown>,
}

#[derive(Default)]
struct Shown {
    connection: Option<Connect>,
    handlers: Vec<NetworkCalls<Connection>>,
    access: Vec<NetworkCalls<(bool, bool)>>,
}

impl ChannelIntake {
    fn circuit(&self) -> u64 {
        self.circuit.load(Ordering::Acquire)
    }

    /// The state the channel takes, on `circuit`.
    fn connection(&self, state: ConnState, circuit: u64) {
        let mut shown = self.shown.lock();
        self.circuit.store(circuit, Ordering::Release);
        let now = state
            .connection()
            .map(|(native_type, element_count)| Connect {
                native_type,
                element_count,
                access: (state.fold.read, state.fold.write),
            });
        let change = match (std::mem::replace(&mut shown.connection, now), now) {
            (None, Some(connect)) => Connection::Connected(connect),
            (Some(_), None) => Connection::Disconnected,
            (Some(was), Some(now)) if was.access != now.access => {
                shown.access.retain(|handler| !handler.ended());
                for handler in &shown.access {
                    handler.call(circuit, now.access);
                }
                return;
            }
            _ => return,
        };
        shown.handlers.retain(|handler| !handler.ended());
        for handler in &shown.handlers {
            handler.call(circuit, change);
        }
    }

    /// A handler's first call is the connection the channel holds, or its
    /// next connect.
    fn add_handler(&self, handler: NetworkCalls<Connection>) {
        let mut shown = self.shown.lock();
        if let Some(connect) = shown.connection {
            handler.call(self.circuit(), Connection::Connected(connect));
        }
        shown.handlers.retain(|handler| !handler.ended());
        shown.handlers.push(handler);
    }

    /// A subscription's event. Its outages are each called; the newest of
    /// anything else is what counts when its callback lags.
    fn event<T>(
        &self,
        calls: &NetworkCalls<T>,
        event: CaResult<Snapshot>,
        with: impl FnOnce(CaResult<Snapshot>) -> T,
    ) {
        let circuit = self.circuit();
        match event {
            Err(CaError::Disconnected) => calls.call(circuit, with(event)),
            _ => calls.update(circuit, with(event)),
        }
    }

    /// The answer of an ordered subscription's read.
    fn read(&self, calls: &NetworkCalls<Ordered>, dbr_type: u16, got: CaResult<Snapshot>) {
        let circuit = self.circuit();
        let done = got_as(dbr_type, got).map(|snapshot| {
            calls.call(circuit, Ordered::Read(snapshot));
        });
        calls.call(circuit, Ordered::ReadDone(done));
    }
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
        let (subscription, calls) = self.events.network_callback(handler)?;
        self.intake.add_handler(calls);
        let channel = self.channel.clone();
        Ok(ClientSubscription::new((subscription, channel)))
    }

    fn subscribe_access(
        &self,
        handler: Box<dyn Fn((bool, bool)) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        let (subscription, calls) = self.events.network_callback(handler)?;
        self.intake.shown.lock().access.push(calls);
        let channel = self.channel.clone();
        Ok(ClientSubscription::new((subscription, channel)))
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
        IssuedGet::Pending(Box::pin(async move { got_as(dbr_type, reply.await) }))
    }

    async fn get_callback(
        &self,
        dbr_type: u16,
        count: u32,
        done: AnswerCallback<Snapshot>,
    ) -> Result<(), String> {
        let done = self.answer(done, move |got| got_as(dbr_type, got))?;
        let sent = self.channel.get_direct(dbr_type, count, done).await;
        sent.map_err(|e| e.to_string())
    }

    async fn subscribe(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(CaResult<Snapshot>) + Send + Sync>,
    ) -> Result<ClientSubscription, String> {
        let wire_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let (subscription, calls) = self.events.network_callback(callback)?;
        let intake = self.intake.clone();
        let sink = Box::new(move |event| intake.event(&calls, event, |event| event));
        let monitor = (self.channel)
            .subscribe_direct_dbr_type(mask, wire_type, count, sink)
            .await
            .map_err(|e| e.to_string())?;
        Ok(ClientSubscription::new((subscription, monitor)))
    }

    async fn subscribe_ordered(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(Ordered) + Send + Sync>,
    ) -> Result<OrderedSubscription, String> {
        let wire_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let (subscription, calls) = self.events.network_callback(callback)?;
        let (intake, events) = (self.intake.clone(), calls.clone());
        let sink = Box::new(move |event| intake.event(&events, event, Ordered::Event));
        let monitor = (self.channel)
            .subscribe_direct_dbr_type(mask, wire_type, count, sink)
            .await
            .map_err(|e| e.to_string())?;
        let (channel, intake) = (self.channel.clone(), self.intake.clone());
        let reads: OrderedReads = Box::new(move |count: u32| {
            let (channel, intake, calls) = (channel.clone(), intake.clone(), calls.clone());
            Box::pin(async move {
                let (answered, answers) = (intake.clone(), calls.clone());
                let done = move |got| answered.read(&answers, dbr_type, got);
                if let Err(e) = channel.get_direct(dbr_type, count, done).await {
                    intake.read(&calls, dbr_type, Err(e));
                }
            })
        });
        let held = ClientSubscription::new((subscription, monitor));
        Ok(OrderedSubscription::new(held, Some(reads)))
    }

    async fn put(
        &self,
        value: EpicsValue,
        callback: bool,
    ) -> Result<Option<PutCompletion>, String> {
        let channel = &self.channel;
        let sent = match (callback, put_type(&value)) {
            (false, Some(dbr_type)) => channel
                .put_as_dbr_nowait(dbr_type, &value)
                .await
                .map(|()| None),
            (false, None) => channel.put_nowait(&value).await.map(|()| None),
            (true, Some(dbr_type)) => channel
                .put_as_dbr_with_completion(dbr_type, &value)
                .await
                .map(|done| Some(completion(done))),
            (true, None) => channel
                .put_with_completion(&value)
                .await
                .map(|done| Some(completion(done))),
        };
        sent.map_err(|e| e.to_string())
    }

    async fn put_callback(
        &self,
        value: EpicsValue,
        done: AnswerCallback<()>,
    ) -> Result<(), String> {
        let done = self.answer(done, |put| put.map_err(|e: CaError| e.to_string()))?;
        let sent = self
            .channel
            .put_direct(put_type(&value), &value, None, done);
        sent.await.map_err(|e| e.to_string())
    }
}

/// The `DBR_*` type `value` is put as, its own; `None` for one CA has no type
/// for, which goes in the channel's: as doubles they lose digits, and 5 is
/// "5.000000" to a string.
fn put_type(value: &EpicsValue) -> Option<u16> {
    let typed = !matches!(
        value.db_field_type(),
        DbFieldType::Int64 | DbFieldType::UInt64 | DbFieldType::ULong
    );
    typed.then(|| value.dbr_type() as u16)
}

fn completion(done: impl Future<Output = CaResult<()>> + Send + 'static) -> PutCompletion {
    Box::pin(async move { done.await.map_err(|e| e.to_string()) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::client::AccessRights;

    const RIGHTS: AccessRights = AccessRights {
        read: true,
        write: true,
    };

    fn connected(state: ConnState, count: u32) -> ConnState {
        state.connected(RIGHTS, Some(DbFieldType::Double), count)
    }

    /// Every connect and disconnect behind the one the handler finds, and no
    /// call for new rights.
    #[test]
    fn a_handler_is_called_with_each_change_from_the_connection_it_finds() {
        let events = InProcessEvents::default();
        let intake = ChannelIntake::default();
        let handler = || {
            let (send, made) = std::sync::mpsc::channel();
            let callback = move |connection| {
                send.send(match connection {
                    Connection::Connected(connect) => Some(connect.element_count),
                    Connection::Disconnected => None,
                })
                .unwrap()
            };
            let (sub, calls) = events.network_callback(Box::new(callback)).unwrap();
            intake.add_handler(calls);
            (sub, made)
        };
        let next = |made: &std::sync::mpsc::Receiver<_>| {
            made.recv_timeout(fact_budget::FACT_BUDGET).expect("a call")
        };

        let (_early, from_none) = handler();
        intake.connection(ConnState::INITIAL, 1);
        let mut state = connected(ConnState::INITIAL, 1);
        intake.connection(state, 1);
        assert_eq!(next(&from_none), Some(1));
        let (dropped, _made) = handler();
        drop(dropped);

        let (_late, from_connected) = handler();
        state.fold.write = false;
        intake.connection(state, 1);
        state.fold.connected = false;
        intake.connection(state, 1);
        intake.connection(connected(state, 8), 2);
        assert_eq!(intake.shown.lock().handlers.len(), 2);
        for expected in [None, Some(8)] {
            assert_eq!(next(&from_none), expected);
        }
        for expected in [Some(1), None, Some(8)] {
            assert_eq!(next(&from_connected), expected);
        }
    }
}
