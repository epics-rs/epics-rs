//! The network context of the IOC's CA client
//! ([`epics_base_rs::server::database::CaClientContext`]): the channels a
//! record opens itself on a name its own database does not serve, run on
//! the CA links' shared client.

use std::collections::VecDeque;
use std::sync::Arc;
use std::task::{Context, Poll, Waker};

use futures_util::StreamExt;

use epics_base_rs::error::CaResult;
use epics_base_rs::runtime::sync::broadcast;
use epics_base_rs::server::database::{
    CaClientService, ClientChannel, ClientFuture, ClientSubscription, Connection, GetSlot,
    InProcessEvents, IssuedGet, Ordered, OrderedSubscription, PutCompletion,
};
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};

use super::CaLinkResolver;
use crate::client::{CaChannel, ConnectionEvent, DbrType, MonitorHandle};

#[async_trait::async_trait]
impl CaClientService for CaLinkResolver {
    async fn create_channel(
        &self,
        name: &[u8],
        events: &InProcessEvents,
    ) -> Option<Arc<dyn ClientChannel>> {
        let client = self.client().await.ok()?;
        let channel = client.create_channel(name);
        let connection = channel.connection_events();
        Some(Arc::new(NetChannel {
            events: events.clone(),
            channel,
            watch: tokio::sync::Mutex::new(Watch {
                events: connection,
                reported: None,
            }),
        }))
    }
}

struct NetChannel {
    /// Its context's: its monitors deliver there.
    events: InProcessEvents,
    channel: CaChannel,
    watch: tokio::sync::Mutex<Watch>,
}

struct Watch {
    events: broadcast::Receiver<ConnectionEvent>,
    /// The state the connection handler last reported: libca calls it per
    /// edge.
    reported: Option<Connection>,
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

/// One subscription's updates and ordered gets, pushed by the client's
/// callback thread in its circuit's order and taken by the context's network
/// thread.
#[derive(Default)]
struct OrderedQueue(parking_lot::Mutex<(VecDeque<Ordered>, Option<Waker>)>);

impl OrderedQueue {
    /// The bound past which an update replaces the update behind it.
    const UPDATES: usize = 256;

    fn push_event(&self, event: CaResult<Snapshot>) {
        let mut queue = self.0.lock();
        let (events, waker) = &mut *queue;
        let full = events.len() >= Self::UPDATES && event.is_ok();
        match events.back_mut() {
            Some(last @ Ordered::Event(Ok(_))) if full => *last = Ordered::Event(event),
            _ => events.push_back(Ordered::Event(event)),
        }
        if let Some(waker) = waker.take() {
            waker.wake();
        }
    }

    fn push_read(&self, dbr_type: u16, got: CaResult<Snapshot>) {
        let mut queue = self.0.lock();
        let (events, waker) = &mut *queue;
        match got_as(dbr_type, got) {
            Ok(snapshot) => {
                events.push_back(Ordered::Read(snapshot));
                events.push_back(Ordered::ReadDone(Ok(())));
            }
            Err(e) => events.push_back(Ordered::ReadDone(Err(e))),
        }
        if let Some(waker) = waker.take() {
            waker.wake();
        }
    }

    fn poll_next(&self, cx: &mut Context<'_>) -> Poll<Option<Ordered>> {
        let mut queue = self.0.lock();
        let (events, waker) = &mut *queue;
        match events.pop_front() {
            Some(event) => Poll::Ready(Some(event)),
            None => {
                *waker = Some(cx.waker().clone());
                Poll::Pending
            }
        }
    }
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

    async fn next_connection(&self) -> Option<Connection> {
        use broadcast::error::RecvError;
        let mut watch = self.watch.lock().await;
        loop {
            // The fold, not the event, is the state: an event is only the
            // wake, and a lag wakes the same way.
            let now = if self.channel.conn_fold().connected {
                Connection::Connected
            } else {
                Connection::Disconnected
            };
            let first_disconnected = watch.reported.is_none() && now == Connection::Disconnected;
            if watch.reported != Some(now) && !first_disconnected {
                watch.reported = Some(now);
                return Some(now);
            }
            match watch.events.recv().await {
                Ok(_) | Err(RecvError::Lagged(_)) => {}
                Err(RecvError::Closed) => return None,
            }
        }
    }

    fn send_backlog(&self) -> Option<ClientFuture<()>> {
        let channel = self.channel.clone();
        Some(Box::pin(async move {
            // The request's own wait gives the verdict on a lost circuit.
            let _ = channel.send_backlog_drained().await;
        }))
    }

    fn issue_get<'s>(&self, dbr_type: u16, count: u32, slot: &'s mut GetSlot) -> IssuedGet<'s> {
        let reply = match self.channel.get_callback(dbr_type, count) {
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
        let dbr_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let handle = self
            .channel
            .subscribe_with_mask_dbr_type(mask, dbr_type, count)
            .await
            .map_err(|e| e.to_string())?;
        let mut values = Box::pin(values(handle));
        self.events
            .subscribe_network(Box::new(move |cx| values.poll_next_unpin(cx)), callback)
    }

    /// The updates arrive through a callback subscription and the reads
    /// through [`crate::client::CaChannel::get_ordered`]: both are called
    /// on the client's callback thread in the circuit's order, into one
    /// queue.
    async fn subscribe_ordered(
        &self,
        dbr_type: u16,
        count: u32,
        mask: u16,
        callback: Box<dyn Fn(Ordered) + Send + Sync>,
    ) -> Result<OrderedSubscription, String> {
        let wire_type = DbrType::new(dbr_type).map_err(|e| e.to_string())?;
        let queue = Arc::new(OrderedQueue::default());
        let updates = queue.clone();
        let monitor = self
            .channel
            .subscribe_callback_dbr_type(mask, wire_type, count, move |event| {
                updates.push_event(event)
            })
            .await
            .map_err(|e| e.to_string())?;
        let values = queue.clone();
        let subscription = self
            .events
            .subscribe_network_ordered(Box::new(move |cx| values.poll_next(cx)), callback)?;
        let channel = self.channel.clone();
        let reads = Box::new(move |count: u32| {
            let queue = queue.clone();
            channel.get_ordered(dbr_type, count, move |got| queue.push_read(dbr_type, got));
        });
        let held = ClientSubscription::new((subscription, monitor));
        Ok(OrderedSubscription::new(held, Some(reads)))
    }

    fn put(&self, value: EpicsValue, callback: bool) -> Result<Option<PutCompletion>, String> {
        if !callback {
            return self
                .channel
                .put_no_callback(&value)
                .map(|()| None)
                .map_err(|e| e.to_string());
        }
        let done = self
            .channel
            .put_callback(&value)
            .map_err(|e| e.to_string())?;
        Ok(Some(Box::pin(async move {
            done.await.map_err(|e| e.to_string())
        })))
    }
}

/// Each event of `handle`, its disconnect's `Disconnected` among them.
fn values(handle: MonitorHandle) -> impl futures_util::Stream<Item = CaResult<Snapshot>> + Send {
    futures_util::stream::unfold(handle, |mut handle| async move {
        handle.recv().await.map(|event| (event, handle))
    })
}
