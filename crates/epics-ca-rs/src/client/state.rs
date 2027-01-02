use std::fmt;
use std::net::SocketAddr;
use std::num::NonZeroU64;
use std::sync::Arc;
use std::time::Instant;

use epics_base_rs::runtime::sync::broadcast;

use crate::channel::AccessRights;
use crate::client::callbacks::{CallbackLane, ChannelLane, LaneQueue};
use crate::client::types::{ChannelSnapshotPublic, ChannelSnapshots, CircuitIo};
use epics_base_rs::types::{DbFieldType, PvString};

/// Channel lifecycle states
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChannelState {
    /// UDP search in progress
    Searching,
    /// Server found, TCP handshake + CREATE_CHAN in progress
    Connecting,
    /// Channel established, ready for read/write/subscribe
    Connected,
    /// Echo timeout, TCP still up but server may be hung (C EPICS ECA_UNRESPTMO)
    Unresponsive,
    /// Connection lost, automatic re-search triggered
    Disconnected,
    /// User dropped channel, or its name was refused at create: never
    /// searched or connected again
    Shutdown,
}

impl ChannelState {
    /// Whether the channel accepts reads and writes: C
    /// `channelNode::isConnected` (`nciu.h:362-368`). A channel on an
    /// unresponsive circuit is not, so `nciu::read` and `nciu::write` refuse
    /// it with ECA_DISCONN (`nciu.cpp:279,326,348`) rather than queue a
    /// request the server applies when it resumes.
    pub fn is_operational(self) -> bool {
        matches!(self, Self::Connected)
    }

    /// Whether the channel is installed in its server, on a live or an
    /// unresponsive circuit (`channelNode::isInstalledInServer`,
    /// `nciu.h:370-377`): it keeps its sid, native type and count.
    pub(crate) fn is_installed(self) -> bool {
        matches!(self, Self::Connected | Self::Unresponsive)
    }
}

impl fmt::Display for ChannelState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Searching => write!(f, "Searching"),
            Self::Connecting => write!(f, "Connecting"),
            Self::Connected => write!(f, "Connected"),
            Self::Unresponsive => write!(f, "Unresponsive"),
            Self::Disconnected => write!(f, "Disconnected"),
            Self::Shutdown => write!(f, "Shutdown"),
        }
    }
}

/// Where a channel is in its lifecycle, as the coordinator holds it. A
/// channel installed in its server carries the native type the server
/// announced and the circuit it was installed on, so no installed channel
/// is without either.
pub(crate) enum Link {
    /// A name `ca_create_channel` refuses, for which libca creates no
    /// channel (`cac.cpp:523-525`): no search, rescan or reply moves it.
    Refused,
    Searching,
    /// Its CreateChannel went to the transport, which has not yet said
    /// which circuit carries it.
    Creating,
    /// Its CREATE_CHAN rides this circuit, as C's `tcpiiu::installChannel`
    /// puts it on that iiu's create-pending list. The circuit's close sends
    /// the channel back to search, so the circuit is open.
    Connecting(Arc<CircuitIo>),
    Connected(Installed),
    Unresponsive(Installed),
    Disconnected,
}

/// A channel's installation in its server, counted in the
/// `ca_client_channels_connected` gauge for as long as it lasts, whichever
/// way it ends.
pub(crate) struct Installed {
    native: DbFieldType,
    circuit: Arc<CircuitIo>,
}

impl Installed {
    pub fn new(native: DbFieldType, circuit: Arc<CircuitIo>) -> Self {
        metrics::gauge!("ca_client_channels_connected").increment(1.0);
        Self { native, circuit }
    }
}

impl Drop for Installed {
    fn drop(&mut self) {
        metrics::gauge!("ca_client_channels_connected").decrement(1.0);
    }
}

impl Link {
    pub fn connected(native: DbFieldType, circuit: Arc<CircuitIo>) -> Self {
        Self::Connected(Installed::new(native, circuit))
    }

    pub fn state(&self) -> ChannelState {
        match self {
            Self::Refused => ChannelState::Shutdown,
            Self::Searching => ChannelState::Searching,
            Self::Creating | Self::Connecting(_) => ChannelState::Connecting,
            Self::Connected(_) => ChannelState::Connected,
            Self::Unresponsive(_) => ChannelState::Unresponsive,
            Self::Disconnected => ChannelState::Disconnected,
        }
    }

    /// The circuit a channel installed in its server rides on.
    pub fn circuit(&self) -> Option<&Arc<CircuitIo>> {
        self.circuit_and_type().map(|(_, circuit)| circuit)
    }

    /// The native type and circuit of a channel installed in its server.
    pub fn circuit_and_type(&self) -> Option<(DbFieldType, &Arc<CircuitIo>)> {
        match self {
            Self::Connected(on) | Self::Unresponsive(on) => Some((on.native, &on.circuit)),
            Self::Refused
            | Self::Searching
            | Self::Creating
            | Self::Connecting(_)
            | Self::Disconnected => None,
        }
    }

    /// The circuit whose close takes this channel down: the one it is
    /// installed on, or the one carrying its CREATE_CHAN (C counts both in
    /// `tcpiiu::channelCount`).
    pub fn carrier(&self) -> Option<&Arc<CircuitIo>> {
        match self {
            Self::Connecting(circuit) => Some(circuit),
            _ => self.circuit(),
        }
    }

    /// Whether this channel is installed on `io`.
    pub fn installed_on(&self, io: &Arc<CircuitIo>) -> bool {
        self.circuit().is_some_and(|on| Arc::ptr_eq(on, io))
    }

    /// Take an unresponsive channel on `io` back to connected. Returns
    /// whether it was one.
    pub fn respond_on(&mut self, io: &Arc<CircuitIo>) -> bool {
        match std::mem::replace(self, Self::Disconnected) {
            Self::Unresponsive(on) if Arc::ptr_eq(&on.circuit, io) => {
                *self = Self::Connected(on);
                true
            }
            other => {
                *self = other;
                false
            }
        }
    }

    /// Whether a create reply read on `io` answers this channel, as C's
    /// `tcpiiu::connectNotify` accepts only a channel on that iiu's
    /// create-pending list. A channel still `Creating` has no circuit to
    /// compare and takes the reply of any open one, whose server did
    /// allocate the channel.
    pub fn awaits_reply_on(&self, io: &Arc<CircuitIo>) -> bool {
        match self {
            Self::Creating => io.is_open(),
            Self::Connecting(on) => Arc::ptr_eq(on, io),
            _ => false,
        }
    }
}

/// Shared inner state of a channel, owned by coordinator
pub(crate) struct ChannelInner {
    pub cid: u32,
    pub pv_name: PvString,
    /// CA priority (0..=99) this channel was created at. Fixed
    /// for the channel's lifetime; combined with `server_addr` it forms
    /// the [`crate::client::types::CircuitKey`] the channel rides on, so
    /// every `TransportCommand` the coordinator builds for this channel
    /// targets `(server_addr, priority)`.
    pub priority: u8,
    pub link: Link,
    /// Server-assigned SID (valid only when Connected)
    pub sid: u32,
    /// The native type of the last accepted connect, kept across a
    /// disconnect so the next connect can tell whether it changed.
    pub last_native: Option<DbFieldType>,
    /// Element count (valid only when Connected)
    pub element_count: u32,
    /// Server address (known after search)
    pub server_addr: Option<SocketAddr>,
    /// The rights the server granted on the circuit the channel is
    /// installed on. Callers read the snapshot's, which are the rights of
    /// the last `AccessRightsChanged` announced.
    pub access_rights: AccessRights,
    /// Connection event broadcaster
    pub conn_tx: ConnEvents,
    /// How many connects it has announced.
    pub connections: u64,
    /// When the last successful connection was established
    pub last_connected_at: Option<Instant>,
}

impl ChannelInner {
    pub fn state(&self) -> ChannelState {
        self.link.state()
    }

    /// `None` while it is in no server or its circuit does not answer.
    pub fn connection(&self) -> Option<super::in_order::Connection> {
        match &self.link {
            Link::Connected(on) => Some(super::in_order::Connection {
                native: on.native,
                count: self.element_count,
                rights: self.access_rights,
            }),
            _ => None,
        }
    }

    /// Where its subscriptions are asked for outside its connects, `None`
    /// while it is in no server.
    pub fn ask_on(&self, held: bool) -> Option<super::subscription::AskOn<'_>> {
        let (native_type, circuit) = self.link.circuit_and_type()?;
        Some(super::subscription::AskOn {
            sid: self.sid,
            native_type,
            element_count: self.element_count,
            native_changed: false,
            server_addr: self.server_addr?,
            circuit,
            held,
        })
    }

    /// The only way a disconnect or a rights change leaves the coordinator.
    /// The snapshot `CaChannel` reads takes this channel's state first, and
    /// the rights of a rights change, so a receiver woken by the event, on
    /// any thread, reads what it announces or newer; the event itself goes
    /// out on the client's lane. This and [`Self::announce_connected`] are
    /// the only writers of the snapshot's rights, so `access_rights()`
    /// reports what the last rights event said, whatever the circuit's
    /// state.
    pub fn announce(&mut self, snapshots: &ChannelSnapshots, what: Announce) {
        let rights = match what {
            Announce::Rights(rights) => Some(rights),
            Announce::Disconnected => None,
        };
        self.publish(snapshots, rights);
        self.conn_tx.send(what);
    }

    /// The one place a channel becomes connected to its callers — first
    /// connect and unresponsive-circuit recovery alike: rights ahead of
    /// `Connected` (`nciu.cpp:145-158`), which also wakes every
    /// `wait_connected`, then `NativeTypeChanged` when the native type is
    /// not the one the last connect announced. A first connect publishes its
    /// `fresh` snapshot here, holding the rights announced with it.
    pub fn announce_connected(
        &mut self,
        snapshots: &ChannelSnapshots,
        fresh: Option<ChannelSnapshotPublic>,
    ) {
        self.connections += 1;
        if let Some(mut snap) = fresh {
            snap.connection = NonZeroU64::new(self.connections);
            snapshots.insert(self.cid, snap);
        }
        self.publish(snapshots, Some(self.access_rights));
        if let Some(circuit) = self.link.circuit() {
            self.conn_tx.on(circuit.queue().clone());
        }
        self.conn_tx
            .connected(self.access_rights, self.last_native, self.element_count);
    }

    pub fn publish(&self, snapshots: &ChannelSnapshots, rights: Option<AccessRights>) {
        if self.state().is_installed() {
            if let Some(mut snap) = snapshots.get_mut(&self.cid) {
                snap.state = self.state();
                snap.connection = NonZeroU64::new(self.connections);
                if let Some(rights) = rights {
                    snap.access_rights = rights;
                }
            }
        } else {
            snapshots.remove(&self.cid);
        }
    }
}

/// What the coordinator announces of a channel besides its connect, which
/// goes through [`ChannelInner::announce_connected`].
#[derive(Clone, Copy, Debug)]
pub(crate) enum Announce {
    Disconnected,
    Rights(AccessRights),
}

/// A channel's connection announcements, owned by the coordinator (their
/// only writer). Each is queued among the channel's deliveries on the
/// client's [`CallbackLane`], after the callbacks queued before it, as
/// libca runs the connection handler under the callback lock with the
/// subscription and get callbacks (`nciu.cpp:168-177`): a callback still
/// running the disconnect it was handed sees no reconnect announced ahead
/// of it. What a receiver is sent is the fewest events from the state it
/// was last sent to the state announced ([`ConnState::events_to`]), so a
/// channel whose callbacks lag holds a state, not a backlog of events.
pub(crate) struct ConnEvents {
    lane: Arc<ChannelLane>,
    pub(crate) observer: Option<ConnObserver>,
    /// The [`LaneQueue::id`] of the circuit the channel is on, or was last.
    circuit: u64,
}

/// Called by the coordinator with every state it announces of a channel, in
/// the place the circuit gave it: before the circuit's read loop delivers
/// anything it read after it. With it comes the [`LaneQueue::id`] of that
/// circuit. Must not block. The end of the channel is its last call, a
/// disconnect if it was connected.
pub(crate) type ConnObserver = Box<dyn FnMut(ConnState, u64) + Send>;

/// The receiving side of [`ConnEvents`], held by every `CaChannel`: its
/// events, their fold, and the channel's deliveries.
#[derive(Clone)]
pub(crate) struct ConnEventsView {
    lane: Arc<ChannelLane>,
}

/// The fold of every event a channel's receivers have been sent, so a
/// receiver that lagged can take the state it would hold had it lost
/// nothing — an outage it never saw included — rather than a guess from
/// the channel's current state, which cannot show an outage that is over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ConnFold {
    pub connected: bool,
    /// The rights of the last `AccessRightsChanged` sent, `true`/`true`
    /// before the first. Every connect sends its rights ahead of
    /// `Connected`, so a connected fold holds that connection's rights.
    pub read: bool,
    pub write: bool,
    /// Connected → `Disconnected` edges sent.
    pub outages: u64,
}

impl ConnFold {
    const CONNECTED: u64 = 1;
    const READ: u64 = 2;
    const WRITE: u64 = 4;
    const OUTAGE: u64 = 8;

    const INITIAL: Self = Self {
        connected: false,
        read: true,
        write: true,
        outages: 0,
    };

    pub(crate) fn unpack(v: u64) -> Self {
        Self {
            connected: v & Self::CONNECTED != 0,
            read: v & Self::READ != 0,
            write: v & Self::WRITE != 0,
            outages: v / Self::OUTAGE,
        }
    }

    pub(crate) fn pack(self) -> u64 {
        (self.outages * Self::OUTAGE)
            | if self.connected { Self::CONNECTED } else { 0 }
            | if self.read { Self::READ } else { 0 }
            | if self.write { Self::WRITE } else { 0 }
    }

    pub(crate) fn after(mut self, evt: &ConnectionEvent) -> Self {
        match *evt {
            ConnectionEvent::Connected => self.connected = true,
            ConnectionEvent::Disconnected => {
                if self.connected {
                    self.outages += 1;
                }
                self.connected = false;
            }
            ConnectionEvent::AccessRightsChanged { read, write } => {
                self.read = read;
                self.write = write;
            }
            ConnectionEvent::NativeTypeChanged { .. } => {}
        }
        self
    }
}

/// A channel's connection as its events describe it: the state the
/// coordinator announced last, or the state a channel's receivers have been
/// sent to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ConnState {
    pub fold: ConnFold,
    /// The native type of the last connect, `None` before the first.
    native: Option<DbFieldType>,
    /// The element count of the last connect.
    count: u32,
    /// The rights the last connect was announced with.
    connected_with: (bool, bool),
    /// How often the read right went since that connect, and the write right
    /// the last time left.
    read_lost: (u32, bool),
}

impl ConnState {
    pub(crate) const INITIAL: Self = Self {
        fold: ConnFold::INITIAL,
        native: None,
        count: 0,
        connected_with: (true, true),
        read_lost: (0, false),
    };

    /// The native type and element count of the connection this state
    /// holds, `None` while it holds none.
    pub(crate) fn connection(&self) -> Option<(DbFieldType, u32)> {
        if !self.fold.connected {
            return None;
        }
        Some((self.native?, self.count))
    }

    pub(crate) fn after(mut self, what: Announce) -> Self {
        match what {
            // An outage takes the rights with it, as libca follows
            // `disconnectNotify` with `accessRightsNotify(noRights)`
            // (`nciu.cpp:169-176`) and [`Self::events_to`] sends it.
            Announce::Disconnected if self.fold.connected => {
                self.fold = self.fold.after(&ConnectionEvent::Disconnected).after(
                    &ConnectionEvent::AccessRightsChanged {
                        read: false,
                        write: false,
                    },
                );
            }
            Announce::Disconnected => {}
            Announce::Rights(AccessRights { read, write }) => {
                if self.fold.connected && self.fold.read && !read {
                    self.read_lost = (self.read_lost.0.wrapping_add(1), write);
                }
                self.fold = self
                    .fold
                    .after(&ConnectionEvent::AccessRightsChanged { read, write });
            }
        }
        self
    }

    pub(crate) fn connected(
        mut self,
        rights: AccessRights,
        native: Option<DbFieldType>,
        count: u32,
    ) -> Self {
        self.fold.read = rights.read;
        self.fold.write = rights.write;
        self.fold.connected = true;
        self.connected_with = (rights.read, rights.write);
        self.read_lost = Self::INITIAL.read_lost;
        self.native = native;
        self.count = count;
        self
    }

    /// The fewest events that take a receiver from this state to `target`,
    /// every outage between them once: a connection that came and went in
    /// between is sent as a connect with the rights and type of the last
    /// one announced. A read right that went and came back is sent as gone
    /// and back, however often it did: `read_lost` moved with it
    /// ([`super::callbacks::ChannelLane::read_lost`]), and what waits for the
    /// return hears of it here alone. A disconnect announced while not
    /// connected changes nothing and sends nothing.
    pub(crate) fn events_to(self, target: Self) -> Vec<ConnectionEvent> {
        let mut path = Path {
            at: self,
            events: Vec::new(),
        };
        while path.at.fold.outages < target.fold.outages {
            if !path.at.fold.connected {
                path.connect(target);
            }
            path.send(ConnectionEvent::Disconnected);
            path.send(ConnectionEvent::AccessRightsChanged {
                read: false,
                write: false,
            });
        }
        if target.fold.connected && !path.at.fold.connected {
            path.connect(target);
        }
        let (read, write) = (target.fold.read, target.fold.write);
        if path.at.fold.read && read && path.at.read_lost != target.read_lost {
            let (_, write) = target.read_lost;
            path.send(ConnectionEvent::AccessRightsChanged { read: false, write });
        }
        if (path.at.fold.read, path.at.fold.write) != (read, write) {
            path.send(ConnectionEvent::AccessRightsChanged { read, write });
        }
        path.events
    }
}

struct Path {
    at: ConnState,
    events: Vec<ConnectionEvent>,
}

impl Path {
    fn send(&mut self, evt: ConnectionEvent) {
        self.at.fold = self.at.fold.after(&evt);
        self.events.push(evt);
    }

    /// Rights, `Connected`, then the type change a consumer rebuilds its
    /// decoders on (`nciu.cpp:145-158`).
    fn connect(&mut self, target: ConnState) {
        let (read, write) = target.connected_with;
        self.at.read_lost = ConnState::INITIAL.read_lost;
        self.send(ConnectionEvent::AccessRightsChanged { read, write });
        self.send(ConnectionEvent::Connected);
        if let (Some(previous), Some(current)) = (self.at.native, target.native)
            && previous != current
        {
            self.send(ConnectionEvent::NativeTypeChanged {
                previous: Some(previous),
                current,
            });
        }
        self.at.native = target.native;
    }
}

impl ConnEvents {
    pub fn new(
        events: usize,
        capacity: usize,
        lane: CallbackLane,
    ) -> (Self, broadcast::Receiver<ConnectionEvent>) {
        let (lane, rx) = ChannelLane::new(events, capacity, lane);
        let events = Self {
            lane,
            observer: None,
            circuit: 0,
        };
        (events, rx)
    }

    pub fn view(&self) -> ConnEventsView {
        ConnEventsView {
            lane: self.lane.clone(),
        }
    }

    /// Answer `reply` once the channel is connected and its receivers
    /// were sent everything announced up to now.
    pub fn wait_connected(&self, reply: epics_base_rs::runtime::sync::oneshot::Sender<()>) {
        self.lane.wait_connected(reply);
    }

    /// Private: the coordinator announces through [`ChannelInner`].
    fn send(&mut self, what: Announce) {
        let announced = self.lane.announce(|state| state.after(what));
        self.show(announced);
    }

    fn connected(&mut self, rights: AccessRights, native: Option<DbFieldType>, count: u32) {
        let announced = self
            .lane
            .announce(|state| state.connected(rights, native, count));
        self.show(announced);
    }

    fn show(&mut self, announced: Option<ConnState>) {
        if let (Some(observer), Some(state)) = (&mut self.observer, announced) {
            observer(state, self.circuit);
        }
    }

    /// The circuit whose lane queue the channel's deliveries go to.
    fn on(&mut self, queue: Arc<LaneQueue>) {
        self.circuit = queue.id();
        self.lane.on(queue);
    }
}

/// The coordinator dropped the channel, or ended: its `wait_connected`
/// callers fail with `Shutdown` rather than wait for a connect.
impl Drop for ConnEvents {
    fn drop(&mut self) {
        self.lane.end_waits();
        let end = self.lane.announced().after(Announce::Disconnected);
        self.show(Some(end));
    }
}

impl ConnEventsView {
    pub fn subscribe(&self) -> broadcast::Receiver<ConnectionEvent> {
        self.lane.subscribe()
    }

    pub fn fold(&self) -> ConnFold {
        self.lane.fold()
    }

    /// The channel's deliveries, where its subscription callbacks and
    /// ordered gets queue theirs.
    pub(crate) fn lane(&self) -> &Arc<ChannelLane> {
        &self.lane
    }
}

/// Connection state change events
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnectionEvent {
    Connected,
    /// The channel left the connected set. CA has exactly two connection
    /// states on the application side: `nciu::unresponsiveCircuitNotify`
    /// (`nciu.cpp:161-181`) — the echo-timeout path — calls the very same
    /// `disconnectNotify()` (`CA_OP_CONN_DOWN`) as a socket close, so an
    /// unresponsive circuit *is* a disconnect for every consumer. The
    /// distinction survives only internally, in [`ChannelState`], because
    /// it selects the recovery path (re-subscribe on the live socket vs.
    /// re-search).
    Disconnected,
    AccessRightsChanged {
        read: bool,
        write: bool,
    },
    /// epics-base `16877577` parity (PR #503-adjacent): the channel
    /// just (re)connected with a native DBR type different from the
    /// previously observed one. Records on the IOC side were
    /// redefined (e.g. `mbbi` replaced with `ai`), or the channel
    /// reconnected to a different IOC entirely. Consumers that cache
    /// per-type decoders (camonitor, archiver, archiver-appliance)
    /// should re-subscribe with the new type / re-build display
    /// metadata. `previous` is `None` for a first-time connection
    /// where the change check is vacuous.
    NativeTypeChanged {
        previous: Option<DbFieldType>,
        current: DbFieldType,
    },
}

#[cfg(test)]
mod conn_fold_tests {
    use super::*;

    const NONE: AccessRights = AccessRights {
        read: false,
        write: false,
    };
    const READ: AccessRights = AccessRights {
        read: true,
        write: false,
    };
    const ALL: AccessRights = AccessRights {
        read: true,
        write: true,
    };

    fn at(connected: bool, read: bool, write: bool, outages: u64) -> ConnFold {
        ConnFold {
            connected,
            read,
            write,
            outages,
        }
    }

    /// A `wait_connected` caller still waiting when its channel's announcer
    /// drops, as it does when the client shuts down, is answered with
    /// nothing rather than left waiting.
    #[test]
    fn dropping_the_announcer_ends_its_waits() {
        let (tx, _rx) = ConnEvents::new(4, 256, CallbackLane::inline());
        let (reply, mut waiting) = epics_base_rs::runtime::sync::oneshot::channel();
        tx.wait_connected(reply);
        assert!(matches!(
            waiting.try_recv(),
            Err(tokio::sync::oneshot::error::TryRecvError::Empty)
        ));
        let view = tx.view();
        drop(tx);
        assert!(matches!(
            waiting.try_recv(),
            Err(tokio::sync::oneshot::error::TryRecvError::Closed)
        ));
        drop(view);
    }

    /// One case per boundary of the fold: a disconnect counts only from
    /// connected, and the rights are the last ones sent, which for a
    /// connected fold are the ones its connect sent ahead of `Connected`.
    #[test]
    fn the_fold_counts_edges_and_connected_rights() {
        let (mut tx, _rx) = ConnEvents::new(4, 256, CallbackLane::inline());
        let view = tx.view();
        assert_eq!(view.fold(), at(false, true, true, 0));

        tx.send(Announce::Disconnected);
        assert_eq!(view.fold().outages, 0, "never connected: no edge");

        let read_only = AccessRights {
            read: true,
            write: false,
        };
        tx.connected(read_only, Some(DbFieldType::Double), 1);
        assert_eq!(view.fold(), at(true, true, false, 0));

        tx.send(Announce::Disconnected);
        tx.send(Announce::Rights(NONE));
        tx.send(Announce::Disconnected);
        assert_eq!(view.fold(), at(false, false, false, 1), "one edge");

        tx.connected(ALL, Some(DbFieldType::Double), 1);
        assert_eq!(view.fold(), at(true, true, true, 1));
    }

    /// Two outages merged into one state still send two edges, the type
    /// change of the connection between them once, and end on the last
    /// connect's rights.
    #[test]
    fn a_merged_state_sends_every_outage_once() {
        let connected = ConnState::INITIAL.connected(ALL, Some(DbFieldType::Double), 1);
        let target = connected
            .after(Announce::Disconnected)
            .after(Announce::Rights(NONE))
            .connected(ALL, Some(DbFieldType::Long), 1)
            .after(Announce::Disconnected)
            .after(Announce::Rights(NONE))
            .connected(ALL, Some(DbFieldType::Long), 1);
        use ConnectionEvent::{AccessRightsChanged as Rights, Connected, Disconnected};
        let none = Rights {
            read: false,
            write: false,
        };
        let all = Rights {
            read: true,
            write: true,
        };
        assert_eq!(
            connected.events_to(target),
            vec![
                Disconnected,
                none,
                all,
                Connected,
                ConnectionEvent::NativeTypeChanged {
                    previous: Some(DbFieldType::Double),
                    current: DbFieldType::Long,
                },
                Disconnected,
                none,
                all,
                Connected,
            ]
        );
    }

    /// An outage sent before the no-rights announced after it is not sent
    /// back to the rights it took: the outage holds them, as libca's
    /// disconnect is `disconnectNotify` then `accessRightsNotify(noRights)`.
    #[test]
    fn an_outage_takes_the_rights_with_it() {
        let connected = ConnState::INITIAL.connected(ALL, Some(DbFieldType::Double), 1);
        let down = connected.after(Announce::Disconnected);
        assert_eq!(
            connected.events_to(down),
            [
                ConnectionEvent::Disconnected,
                ConnectionEvent::AccessRightsChanged {
                    read: false,
                    write: false,
                },
            ]
        );
        assert_eq!(down.after(Announce::Rights(NONE)), down);
    }

    /// A read right lost and back since the last events is sent as one loss
    /// and one return, however often it went: what the channel read behind a
    /// loss has its place there, and a receiver is told of both.
    #[test]
    fn a_read_right_lost_and_back_is_sent() {
        let rights = |read, write| ConnectionEvent::AccessRightsChanged { read, write };
        let turns = |state: ConnState, turns| {
            (0..turns).fold(state, |state, _| {
                state
                    .after(Announce::Rights(NONE))
                    .after(Announce::Rights(ALL))
            })
        };
        let native = Some(DbFieldType::Double);
        let connected = ConnState::INITIAL.connected(ALL, native, 1);
        let lost = connected.after(Announce::Rights(NONE));
        let told = [rights(false, false), rights(true, true)];
        assert_eq!(connected.events_to(turns(connected, 1)), told);
        assert_eq!(connected.events_to(turns(connected, 3)), told);
        assert_eq!(lost.events_to(turns(lost, 3)), told[1..]);
        assert_eq!(
            connected.events_to(turns(connected, 1).after(Announce::Rights(NONE))),
            [rights(false, false)]
        );

        let again = connected
            .after(Announce::Disconnected)
            .connected(ALL, native, 1);
        let outage = connected.events_to(again);
        assert_eq!(
            connected.events_to(
                turns(connected, 1)
                    .after(Announce::Disconnected)
                    .connected(ALL, native, 1)
            ),
            outage
        );
        assert_eq!(
            connected.events_to(turns(again, 2)),
            [outage.as_slice(), &told].concat()
        );
        let unreadable = connected
            .after(Announce::Disconnected)
            .connected(NONE, native, 1);
        assert_eq!(
            connected.events_to(turns(unreadable, 2)),
            [connected.events_to(unreadable).as_slice(), &told[1..]].concat()
        );
    }

    /// A disconnect announced while not connected, and anything else that
    /// returns to the state a receiver holds, sends nothing.
    #[test]
    fn a_state_already_held_sends_nothing() {
        let initial = ConnState::INITIAL;
        assert!(
            initial
                .events_to(initial.after(Announce::Disconnected))
                .is_empty()
        );
        let connected = initial.connected(ALL, Some(DbFieldType::Double), 1);
        let back = connected
            .after(Announce::Rights(READ))
            .after(Announce::Rights(ALL));
        assert!(connected.events_to(back).is_empty());
    }
}

#[cfg(test)]
mod announce_tests {
    use super::*;
    use crate::client::types::ChannelSnapshotPublic;
    use std::time::Duration;

    const GRANTED: AccessRights = AccessRights {
        read: true,
        write: true,
    };

    /// A channel whose receivers were last sent `Connected`.
    fn channel(link: Link, access_rights: AccessRights) -> ChannelInner {
        let mut conn_tx = ConnEvents::new(4, 256, CallbackLane::inline()).0;
        conn_tx.connected(GRANTED, Some(DbFieldType::Double), 1);
        ChannelInner {
            cid: 1,
            pv_name: "TEST:PV".into(),
            priority: 0,
            link,
            sid: 7,
            last_native: Some(DbFieldType::Double),
            element_count: 1,
            server_addr: Some("127.0.0.1:5064".parse().unwrap()),
            access_rights,
            conn_tx,
            connections: 0,
            last_connected_at: None,
        }
    }

    fn snapshot_of(ch: &ChannelInner, state: ChannelState) -> ChannelSnapshotPublic {
        ChannelSnapshotPublic {
            sid: ch.sid,
            native_type: DbFieldType::Double,
            element_count: 1,
            server_addr: ch.server_addr.unwrap(),
            access_rights: GRANTED,
            state,
            connection: None,
            writer: crate::client::types::DirectServerWriter::new(
                epics_base_rs::runtime::sync::mpsc::unbounded_channel().0,
                crate::client::types::CircuitIo::new(),
            ),
            server_minor: 13,
        }
    }

    /// What a caller on another thread could see before the snapshot was
    /// let go, and the `(state, read, write)` the snapshot then holds.
    struct Seen {
        event: Option<ConnectionEvent>,
        waiter_woke: bool,
        after: Option<(ChannelState, bool, bool)>,
    }

    /// Run `announce` on another thread while this one holds the channel's
    /// snapshot entry, which reads `held_state` with `GRANTED`, and a
    /// `wait_connected` is pending on a channel not connected. Published
    /// first, nothing is seen early.
    fn announce_under_a_held_snapshot(
        mut ch: ChannelInner,
        held_state: ChannelState,
        announce: impl FnOnce(&mut ChannelInner, &ChannelSnapshots) + Send + 'static,
    ) -> Seen {
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        snapshots.insert(ch.cid, snapshot_of(&ch, held_state));
        let cid = ch.cid;
        let mut rx = ch.conn_tx.view().subscribe();
        let (reply, mut woke) = epics_base_rs::runtime::sync::oneshot::channel();
        if !ch.conn_tx.view().fold().connected {
            ch.conn_tx.wait_connected(reply);
        }
        let held = snapshots.get(&cid).unwrap();
        let announcer = std::thread::spawn({
            let snapshots = snapshots.clone();
            move || announce(&mut ch, &snapshots)
        });
        let deadline =
            epics_libcom_rs::runtime::time::deadline_from_now(Duration::from_millis(200));
        let (mut event, mut waiter_woke) = (None, false);
        while event.is_none() && !waiter_woke && Instant::now() < deadline {
            event = rx.try_recv().ok();
            waiter_woke = woke.try_recv().is_ok();
            std::thread::sleep(Duration::from_millis(1));
        }
        drop(held);
        announcer.join().unwrap();
        let after = snapshots
            .get(&cid)
            .map(|s| (s.state, s.access_rights.read, s.access_rights.write));
        Seen {
            event,
            waiter_woke,
            after,
        }
    }

    /// A rights change on a connected channel: the case the gateway's
    /// watcher reads back through `CaChannel::access_rights`.
    #[test]
    fn a_rights_change_is_published_before_it_is_announced() {
        let revoked = AccessRights {
            read: true,
            write: false,
        };
        let seen = announce_under_a_held_snapshot(
            channel(
                Link::connected(DbFieldType::Double, CircuitIo::new()),
                revoked,
            ),
            ChannelState::Connected,
            |ch, snapshots| {
                ch.announce(
                    snapshots,
                    Announce::Rights(AccessRights {
                        read: true,
                        write: false,
                    }),
                )
            },
        );
        assert_eq!(
            seen.event, None,
            "announced while the old rights were readable"
        );
        assert_eq!(seen.after, Some((ChannelState::Connected, true, false)));
    }

    /// An unresponsive circuit keeps the channel's snapshot, with the
    /// no-rights its down edge reports.
    #[test]
    fn an_unresponsive_edge_is_published_before_it_is_announced() {
        let seen = announce_under_a_held_snapshot(
            channel(
                Link::Unresponsive(Installed::new(DbFieldType::Double, CircuitIo::new())),
                GRANTED,
            ),
            ChannelState::Connected,
            |ch, snapshots| {
                ch.announce(snapshots, Announce::Disconnected);
                ch.announce(
                    snapshots,
                    Announce::Rights(AccessRights {
                        read: false,
                        write: false,
                    }),
                );
            },
        );
        assert_eq!(
            seen.event, None,
            "announced while the channel read connected"
        );
        assert_eq!(seen.after, Some((ChannelState::Unresponsive, false, false)));
    }

    /// A circuit that is gone takes the snapshot with it.
    #[test]
    fn a_lost_circuit_is_published_before_it_is_announced() {
        let none = AccessRights {
            read: false,
            write: false,
        };
        let seen = announce_under_a_held_snapshot(
            channel(Link::Disconnected, none),
            ChannelState::Connected,
            |ch, snapshots| ch.announce(snapshots, Announce::Disconnected),
        );
        assert_eq!(
            seen.event, None,
            "announced while the channel read connected"
        );
        assert_eq!(seen.after, None);
    }

    /// A connect, also of a circuit that only stopped answering, and also one
    /// nothing looked at before the next, publishes a number of its own; a
    /// change of the rights keeps it.
    #[test]
    fn each_connect_is_a_connection_of_its_own() {
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        let mut ch = channel(Link::Disconnected, GRANTED);
        let mut seen = Vec::new();
        for connects in [vec![false], vec![false, true], vec![true, false, false]] {
            for recovers in connects {
                let circuit = CircuitIo::new();
                ch.link = Link::Unresponsive(Installed::new(DbFieldType::Double, circuit.clone()));
                let fresh = (!recovers).then(|| {
                    ch.link = Link::Disconnected;
                    ch.announce(&snapshots, Announce::Disconnected);
                    snapshot_of(&ch, ChannelState::Connected)
                });
                if recovers {
                    ch.announce(&snapshots, Announce::Disconnected);
                }
                ch.link = Link::connected(DbFieldType::Double, circuit);
                ch.announce_connected(&snapshots, fresh);
            }
            let connection = |snapshots: &ChannelSnapshots| snapshots.get(&1).unwrap().connection;
            let now = connection(&snapshots);
            assert!(now.is_some() && !seen.contains(&now), "{now:?} again");
            let rights = AccessRights {
                read: true,
                write: false,
            };
            ch.announce(&snapshots, Announce::Rights(rights));
            assert_eq!(connection(&snapshots), now, "a change of the rights");
            seen.push(now);
        }
        assert_eq!(seen, [1, 3, 6].map(NonZeroU64::new));
    }

    /// Recovery from an unresponsive circuit: a `wait_connected` caller is
    /// woken like any receiver, so it must not return while the snapshot
    /// still reads Unresponsive (and `access_rights()` none).
    #[test]
    fn recovery_is_published_before_a_waiter_wakes() {
        let mut ch = channel(
            Link::connected(DbFieldType::Double, CircuitIo::new()),
            GRANTED,
        );
        // Its receivers were sent the unresponsive edge.
        ch.conn_tx.send(Announce::Disconnected);
        ch.conn_tx.send(Announce::Rights(AccessRights {
            read: false,
            write: false,
        }));
        let seen =
            announce_under_a_held_snapshot(ch, ChannelState::Unresponsive, |ch, snapshots| {
                ch.announce_connected(snapshots, None)
            });
        assert!(
            !seen.waiter_woke,
            "waiter woke while the snapshot read Unresponsive"
        );
        assert_eq!(
            seen.event, None,
            "announced while the snapshot read Unresponsive"
        );
        assert_eq!(seen.after, Some((ChannelState::Connected, true, true)));
    }

    /// A rights frame read while the circuit is unresponsive is announced
    /// with the server's rights, so the channel reports those rights too,
    /// as libca's `ca_read_access` does after `accessRightsStateChange`.
    #[test]
    fn rights_announced_while_unresponsive_are_the_rights_reported() {
        let mut ch = channel(
            Link::Unresponsive(Installed::new(DbFieldType::Double, CircuitIo::new())),
            GRANTED,
        );
        let snapshots: ChannelSnapshots = Arc::new(dashmap::DashMap::new());
        snapshots.insert(
            ch.cid,
            ChannelSnapshotPublic {
                sid: ch.sid,
                native_type: DbFieldType::Double,
                element_count: 1,
                server_addr: ch.server_addr.unwrap(),
                access_rights: AccessRights::from_u32(0),
                state: ChannelState::Unresponsive,
                connection: NonZeroU64::new(1),
                writer: crate::client::types::DirectServerWriter::new(
                    epics_base_rs::runtime::sync::mpsc::unbounded_channel().0,
                    crate::client::types::CircuitIo::new(),
                ),
                server_minor: 13,
            },
        );
        ch.announce(
            &snapshots,
            Announce::Rights(AccessRights {
                read: true,
                write: true,
            }),
        );
        let snap = snapshots.get(&ch.cid).unwrap();
        assert_eq!(snap.state, ChannelState::Unresponsive);
        assert!(snap.access_rights.read && snap.access_rights.write);
    }
}
