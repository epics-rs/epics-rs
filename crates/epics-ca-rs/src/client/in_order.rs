//! Unstable, for the programs of this workspace and for repics: one sink
//! that is given the updates of many channels in the order their circuit
//! carried them. It may change in any release.

use std::panic::AssertUnwindSafe;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use super::subscription::{MonitorDeliveryOutcome, NewSubscription, OwnedSink, SubscribeType};
use super::{
    AccessRights, CaChannel, CoordRequest, DbrType, EnumReadback, ReqCount, mpsc, subscription,
};
use epics_base_rs::error::{CaError, CaResult};
use epics_base_rs::runtime::background::facility::contain;
use epics_base_rs::server::snapshot::Snapshot;
use epics_base_rs::types::{DbFieldType, EpicsValue};

/// The monitor a subscription opens on the wire.
pub struct Values {
    pub form: Form,
    /// `DBE_*`.
    pub mask: u16,
    /// As [`CaChannel::subscribe_with_deadband`]'s; `0.0` hands over every
    /// update.
    pub deadband: f64,
}

/// What the values are asked for as.
pub enum Form {
    /// From the native type, as
    /// [`CaChannel::subscribe_with_mask_readback_count`] does.
    Derived {
        enum_readback: EnumReadback,
        float_as_string: bool,
        max_count: Option<u32>,
    },
    /// What this answers for the native type and the element count, asked
    /// behind each `Connected` that finds no monitor open and ahead of the
    /// monitor; `None` opens none until the next one. Rules as the sink's. A
    /// panic in it is contained: an `Error` and, as for `None`, no monitor.
    OnConnect(OnConnect),
}

pub type OnConnect = Box<dyn FnMut(DbFieldType, u32) -> Option<(DbrType, ReqCount)> + Send>;

/// What a sink is given.
#[derive(Debug)]
pub enum Event {
    Value(Box<Snapshot>),
    /// A status the server sent in the place of a value, or a value that
    /// could not be decoded. The subscription goes on. Behind `Connected`,
    /// at every connect, also a monitor this circuit cannot carry
    /// (`TooLarge`): none is open then on that connection.
    Error(CaError),
    /// With the type, the count and the rights of this connection; a PV may
    /// come back with others. Its monitor is asked for behind this, so no
    /// value of an earlier connection follows. Also told when an unresponsive
    /// circuit answers again, whose monitor is still there.
    Connected {
        native: DbFieldType,
        count: u32,
        rights: AccessRights,
    },
    /// Changed while connected, behind every value read before the change
    /// and ahead of every later one.
    Rights(AccessRights),
    /// The channel is gone or its circuit does not answer; there are no
    /// rights until the next `Connected`, whatever
    /// [`CaChannel::access_rights`] still gives inside the sink. Told once,
    /// and never as an `Error`, behind the `done` of each GET and put the loss
    /// ends. Also the first event of a subscription on a channel that is
    /// either. A circuit that answers again may bring what it had queued ahead
    /// of its `Connected`.
    Disconnected,
    /// The last event: the client was shut down, or this sink panicked. A
    /// subscription its owner drops gets none. At a shutdown the `done` of an
    /// open GET or put may come after it.
    End,
}

/// One subscription; dropping it ends it. `Send + Sync`.
///
/// The drop waits for nothing, not for the circuit, not for the client's
/// coordinator and not for a call of the sink under way, so it may be made
/// under a lock the sink takes. That one call may therefore still be made
/// after the drop: the owner gives each subscription a generation and the
/// sink drops what carries an old one.
///
/// It keeps its channel alive.
#[must_use = "dropping it ends the subscription"]
pub struct Subscription {
    subid: u32,
    gone: Arc<AtomicBool>,
    coord_tx: mpsc::UnboundedSender<CoordRequest>,
    _channel: CaChannel,
}

impl Drop for Subscription {
    fn drop(&mut self) {
        self.gone.store(true, Ordering::Release);
        let _ = self
            .coord_tx
            .send(CoordRequest::Unsubscribe { subid: self.subid });
    }
}

/// What a channel's connection brought.
pub(super) struct Connection {
    pub native: DbFieldType,
    pub count: u32,
    pub rights: AccessRights,
}

#[derive(PartialEq)]
enum Told {
    Nothing,
    Connected,
    Disconnected,
}

/// A [`Subscription`]'s sink, in its record. Only this calls it, and what it
/// was told last decides what it is told of its channel.
pub(super) struct Key {
    sink: Box<dyn FnMut(Event) + Send>,
    on_connect: Option<OnConnect>,
    /// Dropped by its owner, or given its `End`.
    gone: Arc<AtomicBool>,
    told: Told,
}

impl Key {
    pub(super) fn is_gone(&self) -> bool {
        self.gone.load(Ordering::Acquire)
    }

    pub(super) fn tell(&mut self, event: Event) -> MonitorDeliveryOutcome {
        match contain(AssertUnwindSafe(|| (self.sink)(event))) {
            Ok(()) => MonitorDeliveryOutcome::Delivered,
            Err(_) => {
                self.end();
                MonitorDeliveryOutcome::ConsumerGone
            }
        }
    }

    pub(super) fn channel_is(&mut self, connected: Option<Connection>) {
        let event = match connected {
            Some(Connection {
                native,
                count,
                rights,
            }) => {
                self.told = Told::Connected;
                Event::Connected {
                    native,
                    count,
                    rights,
                }
            }
            None if self.told == Told::Disconnected => return,
            None => {
                self.told = Told::Disconnected;
                Event::Disconnected
            }
        };
        self.tell(event);
    }

    pub(super) fn rights_are(&mut self, rights: AccessRights) {
        if self.told == Told::Connected {
            self.tell(Event::Rights(rights));
        }
    }

    pub(super) fn choose(
        &mut self,
        native: DbFieldType,
        count: u32,
    ) -> Option<(DbrType, ReqCount)> {
        let on_connect = self.on_connect.as_mut()?;
        contain(AssertUnwindSafe(|| on_connect(native, count))).unwrap_or_else(|_| {
            self.tell(Event::Error(CaError::InvalidValue(
                "no type to ask for: OnConnect panicked".into(),
            )));
            None
        })
    }

    pub(super) fn end(&mut self) {
        if !self.gone.swap(true, Ordering::AcqRel) {
            let _ = contain(AssertUnwindSafe(|| (self.sink)(Event::End)));
        }
    }
}

/// Count an update that a newer one of its key replaced before its consumer
/// took it, where the client counts those of a `MonitorHandle`.
#[doc(hidden)]
pub fn count_left_out_unstable() {
    metrics::counter!("ca_client_coalesced_monitors_total").increment(1);
}

impl CaChannel {
    /// Give `sink` everything this channel's circuit brings for one
    /// subscription. Channels whose sinks feed one queue have their updates
    /// there in the order the circuit carried them, whatever the channel;
    /// channels of different circuits have no order among each other.
    ///
    /// The circuit's read loop calls the sink with values and errors. What is
    /// told of the connection comes from the client's coordinator, ahead of
    /// the monitor at the registration and later while the read loop stands
    /// still for it, so `Connected` is ahead of the first
    /// value and `Disconnected` behind the last. The first event is
    /// `Connected` or `Disconnected`, what the channel is when the
    /// coordinator registers the subscription, told in the same step: no
    /// change after it is missed. The monitor is asked for only then. With
    /// `values` `None` none is asked for, and such a subscription, as one on
    /// a channel without the right to read, is told of the connection all
    /// the same. One subscription serves for the channel's life, whatever
    /// type it comes back with.
    ///
    /// The `done` of [`CaChannel::get_arrival`] and of
    /// [`CaChannel::put_in_order_unstable`] is called by the same read loop,
    /// so an answer has its place among the updates too.
    ///
    /// What the sink may do: take a short plain lock, decide, hand on. While
    /// it runs the whole circuit waits, and for `Connected`, `Rights`,
    /// `Disconnected` and `End` the whole client. Nothing done under a lock
    /// the sink takes may therefore wait for the circuit or for the client's
    /// coordinator, and this method must not be awaited under one.
    ///
    /// The sink is called by one thread at a time, and may be called before
    /// this returns: its owner has registered it by then. A panic in it is
    /// contained: the subscription gets `End` and the circuit goes on.
    ///
    /// `Err` is a client that was shut down, and the sink is never called; one
    /// that shuts down meanwhile gives it `End` alone. A channel that is not
    /// connected is no error. This waits for nothing, not for the circuit's
    /// send backlog either, and dropping its future drops the subscription.
    #[doc(hidden)]
    pub async fn subscribe_in_order_unstable(
        &self,
        values: Option<Values>,
        sink: impl FnMut(Event) + Send + 'static,
    ) -> CaResult<Subscription> {
        let (kind, mask, deadband, on_connect) = match values {
            None => (SubscribeType::NoValues, 0, 0.0, None),
            Some(Values {
                form,
                mask,
                deadband,
            }) => match form {
                Form::Derived {
                    enum_readback,
                    float_as_string,
                    max_count,
                } => (
                    SubscribeType::derived(enum_readback, float_as_string, max_count),
                    mask,
                    deadband,
                    None,
                ),
                Form::OnConnect(ask) => (
                    SubscribeType::OnConnect { chosen: None },
                    mask,
                    deadband,
                    Some(ask),
                ),
            },
        };
        let subid = self.subids.take()?;
        let gone = Arc::new(AtomicBool::new(false));
        let key = Key {
            sink: Box::new(sink),
            on_connect,
            gone: gone.clone(),
            told: Told::Nothing,
        };
        let id = subid.get();
        let registered = self.coord_tx.send(CoordRequest::Subscribe(NewSubscription {
            subid,
            cid: self.cid,
            kind,
            mask,
            sink: OwnedSink::new(subscription::Consumer::InOrder(key), deadband),
            processes_record: false,
            begun: None,
        }));
        if registered.is_err() {
            // Ahead of the drop of what was not sent, which would tell `End`.
            gone.store(true, Ordering::Release);
            return Err(CaError::Shutdown);
        }
        Ok(Subscription {
            subid: id,
            gone,
            coord_tx: self.coord_tx.clone(),
            _channel: self.clone(),
        })
    }

    /// Put `value` with completion, under `dbr_type` or the channel's own
    /// type, and have `done` called in the completion's place among
    /// everything the circuit brings: behind each update and each answer read
    /// before it, ahead of each read after it.
    ///
    /// The circuit's read loop calls `done`, so the sink's rules are its too,
    /// and it must not panic; it may be called before this returns. A circuit
    /// that is lost calls it with `Disconnected`, ahead of the subscriptions'
    /// own.
    ///
    /// `Ok` is a put that was accepted, and `done` hears one end of it, an
    /// error when it could not be sent after all: its circuit was lost while
    /// it waited there, or its text turned out to name no state of an ENUM.
    /// `Err` is a put never sent, of which `done` hears nothing. The put has
    /// its place in the circuit's send order from the first poll. Dropped
    /// while it waits there for the send backlog, it is not sent, and `done`
    /// is dropped uncalled unless the circuit ended first; dropped later, it
    /// is sent, and `done` hears its end.
    ///
    /// Which of the two it was `sent` tells, given as false and final once
    /// this has returned or has been dropped: true if the put is queued on its
    /// circuit, to be sent, and false if it never is, as with an `Ok` whose
    /// circuit was lost first. Text that waits for an ENUM's states, as only
    /// text under `None` does, leaves it false though it may be sent later.
    #[doc(hidden)]
    pub async fn put_in_order_unstable(
        &self,
        dbr_type: Option<u16>,
        value: &EpicsValue,
        sent: &AtomicBool,
        done: impl FnOnce(CaResult<()>) + Send + 'static,
    ) -> CaResult<()> {
        self.put_direct(dbr_type, value, Some(sent), done).await
    }
}
