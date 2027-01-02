//! Unstable, for the programs of this workspace and for repics: one sink
//! that is given the updates of many channels in the order their circuit
//! carried them. It may change in any release.

use super::{AccessRights, CaChannel, DbrType, EnumReadback, ReqCount};
use epics_base_rs::error::{CaError, CaResult};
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
    /// What this answers for the native type and the element count, asked at
    /// each connect behind its `Connected` and ahead of the monitor; `None`
    /// opens no monitor on that connection. Rules as the sink's. A panic in
    /// it is contained: an `Error` and no monitor on that connection.
    OnConnect(OnConnect),
}

pub type OnConnect = Box<dyn FnMut(DbFieldType, u32) -> Option<(DbrType, ReqCount)> + Send>;

/// What a sink is given.
#[derive(Debug)]
pub enum Event {
    Value(Box<Snapshot>),
    /// A status the server sent in the place of a value, or a value that
    /// could not be decoded. The subscription goes on.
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
    /// Changed while connected.
    Rights(AccessRights),
    /// The channel is gone or its circuit does not answer; there are no
    /// rights until the next `Connected`. Also the first event of a
    /// subscription on a channel that is either.
    Disconnected,
    /// The last event: the client was shut down, or this sink panicked. A
    /// subscription its owner drops gets none.
    End,
}

/// One subscription; dropping it ends it. `Send + Sync`.
///
/// The drop waits for nothing, not for the circuit, not for the client's
/// coordinator and not for a call of the sink under way, so it may be made
/// under a lock the sink takes. That one call may therefore still be made
/// after the drop: the owner gives each subscription a generation and the
/// sink drops what carries an old one.
#[must_use = "dropping it ends the subscription"]
pub struct Subscription {
    _private: (),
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
    /// told of the connection comes from the client's coordinator while the
    /// read loop stands still for it, so `Connected` is ahead of the first
    /// value and `Disconnected` behind the last. The first event is
    /// `Connected` or `Disconnected`, what the channel is when the
    /// coordinator registers the subscription, told in the same step: no
    /// change after it is missed. The monitor is asked for only then. With
    /// `values` `None` none is asked for, and such a subscription, as one on
    /// a channel without the right to read, is told of the connection all
    /// the same. One subscription serves for the channel's life, whatever
    /// type it comes back with.
    ///
    /// The `done` of [`CaChannel::get_arrival`] is called by the same read
    /// loop, so an answer has its place among the updates too.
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
    /// `Err` is a client that was shut down, and the sink is never called. A
    /// channel that is not connected is none.
    #[doc(hidden)]
    pub async fn subscribe_in_order_unstable(
        &self,
        values: Option<Values>,
        sink: impl FnMut(Event) + Send + 'static,
    ) -> CaResult<Subscription> {
        let _ = (values, sink);
        todo!()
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
    #[doc(hidden)]
    pub async fn put_in_order_unstable(
        &self,
        dbr_type: Option<u16>,
        value: &EpicsValue,
        done: impl FnOnce(CaResult<()>) + Send + 'static,
    ) -> CaResult<()> {
        self.put_direct(dbr_type, value, done).await
    }
}
