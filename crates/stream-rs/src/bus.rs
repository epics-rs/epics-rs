//! `StreamBusInterface.h` / `StreamBusInterface.cc`: the boundary between a
//! stream (the client) and the bus driver that moves its bytes.
//!
//! The client asks; the bus answers through the client's callbacks:
//!
//! | request              | answer                                  |
//! |----------------------|-----------------------------------------|
//! | `lock_request`       | `lock_callback`                         |
//! | `write_request`      | `write_callback`                        |
//! | `read_request`       | `read_callback` (repeatedly)            |
//! | `accept_event`       | `event_callback`                        |
//! | `connect_request`    | `connect_callback`                      |
//! | `disconnect_request` | `disconnect_callback`                   |
//!
//! A request returns false when it cannot be started; the callback then never
//! comes. A callback may come from another thread, or from inside the
//! request call itself, so callbacks take `&self` and the client does its
//! own locking (StreamCore's recursive `lockMutex`), and a bus holds only a
//! [`Weak`] reference to its client. `read_callback` returns how many more
//! bytes the client expects: 0 when it is done, a positive count, or -1 for
//! "unknown, keep reading".

use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Weak};
use std::time::Instant;

use parking_lot::RwLock;

use crate::buffer::StreamBuffer;
use crate::core::Entry;

/// `ENUM (StreamIoStatus, ...)`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StreamIoStatus {
    StreamIoSuccess,
    StreamIoTimeout,
    StreamIoNoReply,
    StreamIoEnd,
    StreamIoFault,
}

impl StreamIoStatus {
    /// `toStr`
    pub fn to_str(self) -> &'static str {
        match self {
            Self::StreamIoSuccess => "StreamIoSuccess",
            Self::StreamIoTimeout => "StreamIoTimeout",
            Self::StreamIoNoReply => "StreamIoNoReply",
            Self::StreamIoEnd => "StreamIoEnd",
            Self::StreamIoFault => "StreamIoFault",
        }
    }
}

/// What a read hands its client: C's `(input, size)` of `readCallback`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReadInput<'a> {
    /// `size` bytes at `input`, none when there is no data (timeout, fault).
    Bytes(&'a [u8]),
    /// A negative `size`: that many bytes an earlier call delivered are taken
    /// back, and `input` is not read. asyn's EOS layer sends -1 when a
    /// two-byte terminator straddles reads (asynInterposeEos.c:201-204).
    TakeBack(usize),
}

impl<'a> ReadInput<'a> {
    /// C's signed `size`.
    pub fn size(self) -> isize {
        match self {
            Self::Bytes(b) => b.len() as isize,
            Self::TakeBack(n) => -(n as isize),
        }
    }

    /// The bytes C's `StreamBuffer(input, size)` holds: none for a take-back.
    pub fn bytes(self) -> &'a [u8] {
        match self {
            Self::Bytes(b) => b,
            Self::TakeBack(_) => &[],
        }
    }

    /// A copy that outlives the bus's buffer.
    pub fn to_owned(self) -> OwnedReadInput {
        match self {
            Self::Bytes(b) => OwnedReadInput::Bytes(b.to_vec()),
            Self::TakeBack(n) => OwnedReadInput::TakeBack(n),
        }
    }
}

/// [`ReadInput`] holding its bytes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OwnedReadInput {
    Bytes(Vec<u8>),
    TakeBack(usize),
}

impl OwnedReadInput {
    pub fn as_input(&self) -> ReadInput<'_> {
        match self {
            Self::Bytes(b) => ReadInput::Bytes(b),
            Self::TakeBack(n) => ReadInput::TakeBack(*n),
        }
    }
}

/// The expiry of a bus's own timer, which its [`Client`] runs as an entry
/// ([`Client::timer_expired`]).
#[derive(Clone)]
pub struct Expiry(Arc<dyn Fn() + Send + Sync>);

impl Expiry {
    pub fn new(expire: impl Fn() + Send + Sync + 'static) -> Self {
        Self(Arc::new(expire))
    }

    pub fn run(&self) {
        (self.0)()
    }
}

impl std::fmt::Debug for Expiry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Expiry")
    }
}

/// What a bus does for its driver's callback, made on the driver's thread,
/// which may hold the port: taken in there, and run by the [`Client`] where
/// it waits for nothing the driver may be waited for with
/// ([`Client::driver_callback`]).
pub struct DriverCallback {
    step: Box<dyn FnMut() -> Option<bool> + Send>,
    pub(crate) kind: DriverCallbackKind,
    /// The bytes it takes while it waits.
    pub(crate) size: usize,
    /// When the driver called back, if it has waited since.
    pub(crate) called: Option<Instant>,
    /// The output asked for was still to be written then.
    pub(crate) unsent: bool,
    /// The port was asked behind the input before, and had nothing.
    pub(crate) silence: bool,
    /// So it is behind this input, once that is proven.
    pub(crate) silent: Option<Arc<AtomicBool>>,
    /// It came while an owed `@init` kept the record from its input.
    pub(crate) paused: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DriverCallbackKind {
    Input,
    /// Tells of input that was lost.
    Gap,
    /// The last of what was lost, behind a [`Self::Gap`].
    GapEnd,
    Event,
    Connect,
}

impl DriverCallback {
    /// `step`, which calls [`Client::read_callback`] at most once and answers
    /// whether it is to be called again. Any number of them may come.
    pub fn input(mut step: impl FnMut() -> bool + Send + 'static) -> Self {
        Self::new(DriverCallbackKind::Input, move || Some(step()))
    }

    /// `self`, whose step keeps `bytes` outside itself: a client bounds what
    /// waits by its size.
    pub fn holding(mut self, bytes: usize) -> Self {
        self.size += bytes;
        self
    }

    pub(crate) fn unsent(mut self, unsent: bool) -> Self {
        self.unsent = unsent;
        self
    }

    pub(crate) fn paused(mut self, paused: bool) -> Self {
        self.paused = paused;
        self
    }

    pub(crate) fn silence(mut self, before: bool, behind: Option<Arc<AtomicBool>>) -> Self {
        self.silence = before;
        self.silent = behind;
        self
    }

    /// `call`, of which one at most waits for each request of the client's:
    /// [`Client::event_callback`] for [`StreamBusInterface::accept_event`].
    pub fn event(call: impl FnMut() + Send + 'static) -> Self {
        Self::once(DriverCallbackKind::Event, call)
    }

    /// `call`, for a connection that opened or was lost:
    /// [`Client::input_ends`] and [`Client::async_connect_callback`], or
    /// [`Client::async_disconnect_callback`]. The last of those that come one
    /// after another stands for all.
    pub fn connect(call: impl FnMut() + Send + 'static) -> Self {
        Self::once(DriverCallbackKind::Connect, call)
    }

    fn once(kind: DriverCallbackKind, mut call: impl FnMut() + Send + 'static) -> Self {
        Self::new(kind, move || {
            call();
            Some(false)
        })
    }

    pub(crate) fn new(
        kind: DriverCallbackKind,
        step: impl FnMut() -> Option<bool> + Send + 'static,
    ) -> Self {
        Self {
            kind,
            size: size_of::<Self>() + size_of_val(&step),
            step: Box::new(step),
            called: None,
            unsent: false,
            silence: false,
            silent: None,
            paused: false,
        }
    }

    /// One step: whether another is left.
    pub fn run(&mut self) -> bool {
        self.take_step() == Some(true)
    }

    /// [`Self::run`], `None` if it is not to run yet.
    pub(crate) fn take_step(&mut self) -> Option<bool> {
        (self.step)()
    }
}

/// `StreamBusInterface::Client`
pub trait Client: Send + Sync {
    /// The bus's driver called it back: `callback`, to run as an entry once
    /// the driver's thread need not wait for it. The default runs it at
    /// once.
    fn driver_callback(&self, mut callback: DriverCallback) {
        while callback.run() {}
    }
    /// Whether [`Self::driver_callback`] runs one at once: the default, or
    /// this thread is in an entry already.
    fn in_entry(&self) -> bool {
        true
    }
    /// A new connection's `@init` is owed and nothing runs: its start is
    /// still to come.
    fn init_waits(&self) -> bool {
        false
    }
    /// Whether a [`Self::driver_callback`] that is not done keeps the ones
    /// behind it waiting.
    fn keeps_input(&self) -> bool {
        false
    }
    /// The bus's timer expired: `expire`, run behind the gate the other
    /// callbacks pass, holding what [`Self::hold`] holds. The default runs
    /// it at once.
    fn timer_expired(&self, expire: &Expiry) {
        expire.run()
    }
    /// `f`, holding what every entry holds. A bus cancels its timer in it,
    /// so the expiry [`Self::timer_expired`] runs has ended or finds the
    /// cancel, as C's cancel waits it out (timer.cpp:154-167) without
    /// C's deadlock on a cancel made holding the client. The default runs
    /// it at once.
    fn hold(&self, f: &mut dyn FnMut()) {
        f()
    }
    fn lock_callback(&self, status: StreamIoStatus);
    fn write_callback(&self, _status: StreamIoStatus) {}
    fn read_callback(&self, _status: StreamIoStatus, _input: ReadInput<'_>) -> isize {
        0
    }
    fn event_callback(&self, _status: StreamIoStatus) {}
    /// The connection is a new one: input that came by the last gets no rest.
    /// True when the read asked for has some, which a timeout is then to end.
    fn input_ends(&self) -> bool {
        false
    }
    /// What comes before an output is written is kept as input: the output does
    /// not wait for a device that sends without pause.
    fn keeps_old_input(&self) -> bool {
        false
    }
    /// The port called back with the end of a line and no byte: whether that is
    /// input of the run.
    fn hears_end(&self) -> bool {
        false
    }
    fn connect_callback(&self, _status: StreamIoStatus) {}
    /// `connectCallback()` for a connect the run did not ask for
    /// (AsynDriverInterface.cc:1283-1284), whether one is under way or not.
    fn async_connect_callback(&self, status: StreamIoStatus) {
        self.connect_callback(status)
    }
    /// The connection was lost, the run did not ask for it.
    fn async_disconnect_callback(&self) {}
    fn disconnect_callback(&self, _status: StreamIoStatus) {}
    /// The bus's answer to a request, as the callback for it: nothing once
    /// `current` says that the run which made the request has ended
    /// ([`StreamBusInterface::finish`]).
    fn answer(&self, entry: Entry<'_>, current: &dyn Fn() -> bool) -> isize {
        if !current() {
            return 0;
        }
        match entry {
            Entry::Lock(status) => self.lock_callback(status),
            Entry::Write(status) => self.write_callback(status),
            Entry::Read(status, input) => return self.read_callback(status, input),
            Entry::Event(status) => self.event_callback(status),
            Entry::Connect(status) => self.connect_callback(status),
            Entry::Disconnect(status) => self.disconnect_callback(status),
            Entry::AsyncConnect(status) => self.async_connect_callback(status),
            Entry::AsyncDisconnect => self.async_disconnect_callback(),
            Entry::Timer | Entry::Exec(_) | Entry::LinkPut(_) | Entry::BusTimer(_) => {}
        }
        0
    }
    fn priority(&self) -> i64 {
        0
    }
    /// The IOC's `interruptAccept`, before which asynchronous input is
    /// dropped (AsynDriverInterface.cc:1110). Asked on the driver's thread:
    /// it must not wait for the client's lock.
    fn interrupt_accept(&self) -> bool;
    /// `getInTerminator`: `None` when no terminator is defined.
    fn get_in_terminator(&self) -> Option<Vec<u8>>;
    /// Whether [`Self::get_in_terminator`] has one. Asked on the driver's
    /// thread, as [`Self::interrupt_accept`] is.
    fn in_terminator_defined(&self) -> bool {
        self.get_in_terminator().is_some()
    }
    /// Whether the port may be read for the client beside its own reads. Asked
    /// as [`Self::in_terminator_defined`] is.
    fn accepts_input(&self) -> bool {
        false
    }
    /// `getOutTerminator`: `None` when no terminator is defined.
    fn get_out_terminator(&self) -> Option<Vec<u8>>;
    fn name(&self) -> String;
}

/// `StreamBusInterface`: what a bus driver implements. The defaults are
/// the C base class's: nothing supported.
pub trait StreamBusInterface: Send + Sync {
    fn write_request(&self, _output: &[u8], _timeout_ms: u64) -> bool {
        false
    }
    fn read_request(
        &self,
        _replytimeout_ms: u64,
        _readtimeout_ms: u64,
        _expected_length: isize,
        _async_: bool,
    ) -> bool {
        false
    }
    /// An asynchronous [`Self::read_request`] for the rest of input that has
    /// begun: it times out `readtimeout_ms` from now. Unless the
    /// `timeout_ends` the input, for want of a terminator of the bus too, the
    /// bus is first looked at once more, however long it is busy.
    fn read_more_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        _timeout_ends: bool,
    ) -> bool {
        self.read_request(replytimeout_ms, readtimeout_ms, expected_length, true)
    }
    fn supports_event(&self) -> bool {
        false
    }
    fn supports_async_read(&self) -> bool {
        false
    }
    /// The bus's own terminator as the client's last input came, whatever its
    /// user had set; empty for none.
    fn input_terminator(&self) -> Arc<[u8]> {
        Arc::default()
    }
    /// The input that comes for an asynchronous read was there before it was
    /// asked for: the first look at the port finds it.
    fn found_at_once(&self) -> bool {
        false
    }
    /// The protocol's `ReadTimeout`, whatever a request asks for: how long
    /// nothing comes between two inputs that are not one.
    fn set_silence(&self, _readtimeout_ms: u64) {}
    /// Implement when `supports_event` returns true.
    fn accept_event(&self, _mask: u64, _replytimeout_ms: u64) -> bool {
        false
    }
    /// `release`: the client is done with the bus, which calls it back no
    /// more. C deletes the object; here the [`BusInterface`] may be
    /// dropped later, once the client has let its record go, with the
    /// waits for its callbacks in progress this hands back. Called, as
    /// `finish` is, holding what [`Client::hold`] holds.
    fn release(&self) -> Released {
        Released::default()
    }
    fn connect_request(&self, _connecttimeout_ms: u64) -> bool {
        false
    }
    fn disconnect_request(&self) -> bool {
        false
    }
    fn finish(&self) {}
    /// The client starts an `@init`.
    fn init_started(&self) {}
    fn print_status(&self, _buffer: &mut StreamBuffer) {}
    fn lock_request(&self, timeout_ms: u64) -> bool;
    fn unlock(&self) -> bool;
}

/// What a released bus leaves for its client to drop once it holds neither
/// its record nor its core: drops that wait for a callback of the bus in
/// progress, which may be waiting for either. C's release deletes the bus
/// holding neither (StreamEpics.cc:193).
#[derive(Default)]
#[must_use = "dropping it waits for the bus's callbacks in progress"]
pub struct Released(Vec<Box<dyn Send>>);

impl Released {
    /// Drop `value` with the rest, after what was kept before it.
    pub fn keep(&mut self, value: impl Send + 'static) {
        self.0.push(Box::new(value));
    }
}

/// A bus attached to a client by [`find`], with the name C sets on it:
/// `"<busname> <addr>"`, or `"<busname>"` for a negative address.
pub struct BusInterface {
    name: String,
    bus: Box<dyn StreamBusInterface>,
}

impl BusInterface {
    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn bus(&self) -> &dyn StreamBusInterface {
        &*self.bus
    }
}

/// `C::getBusInterface(client, busname, addr, param)`: a bus driver's
/// constructor, returning `None` when the bus is not one of its own.
pub type GetBusInterface =
    fn(Weak<dyn Client>, &str, i32, &str) -> Option<Box<dyn StreamBusInterface>>;

struct Registrar {
    name: &'static str,
    find: GetBusInterface,
}

static REGISTRARS: RwLock<Vec<Registrar>> = RwLock::new(Vec::new());

/// `RegisterStreamBusInterface(interface)`: registrars are asked in
/// registration order.
pub fn register_stream_bus_interface(name: &'static str, find: GetBusInterface) {
    REGISTRARS.write().push(Registrar { name, find });
}

/// `StreamBusInterfaceClass`: the registered interface names, in order.
pub fn stream_bus_interface_names() -> Vec<&'static str> {
    REGISTRARS.read().iter().map(|r| r.name).collect()
}

/// `StreamBusInterface::find`: the first registered bus driver that takes
/// `busname`.
pub fn find(
    client: &Arc<dyn Client>,
    busname: &str,
    addr: i32,
    param: &str,
) -> Option<BusInterface> {
    crate::debug!(format!(
        "StreamBusInterface::find({}, {}, {}, \"{}\")\n",
        client.name(),
        busname,
        addr,
        param
    ));
    let registrars: Vec<(&'static str, GetBusInterface)> =
        REGISTRARS.read().iter().map(|r| (r.name, r.find)).collect();
    for (name, get) in registrars {
        crate::debug!(format!(
            "StreamBusInterface::find {} check {}\n",
            client.name(),
            name
        ));
        let bus = get(Arc::downgrade(client), busname, addr, param);
        crate::debug!(format!(
            "StreamBusInterface::find {} {}\n",
            name,
            if bus.is_some() {
                "matches"
            } else {
                "does not match"
            }
        ));
        if let Some(bus) = bus {
            let name = if addr >= 0 {
                format!("{busname} {addr}")
            } else {
                busname.to_string()
            };
            return Some(BusInterface { name, bus });
        }
    }
    None
}

/// The client side helpers (`busSupportsEvent` ...), on the client's
/// optional bus: each is false / a no-op while no bus is attached. The
/// client calls them on its own reference to the bus, so a callback that
/// comes from inside the request finds the client's bus slot unborrowed.
pub trait ClientBus {
    fn bus_supports_event(&self) -> bool;
    fn bus_supports_async_read(&self) -> bool;
    fn bus_input_terminator(&self) -> Arc<[u8]> {
        Arc::default()
    }
    fn bus_found_at_once(&self) -> bool {
        false
    }
    fn bus_set_silence(&self, _readtimeout_ms: u64) {}
    fn bus_accept_event(&self, mask: u64, replytimeout_ms: u64) -> bool;
    /// `busRelease`: release the bus, handing it back to drop.
    fn bus_release(&mut self) -> Released;
    fn bus_lock_request(&self, timeout_ms: u64) -> bool;
    fn bus_unlock(&self) -> bool;
    fn bus_write_request(&self, output: &[u8], timeout_ms: u64) -> bool;
    fn bus_read_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        async_: bool,
    ) -> bool;
    fn bus_read_more_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        _timeout_ends: bool,
    ) -> bool {
        self.bus_read_request(replytimeout_ms, readtimeout_ms, expected_length, true)
    }
    fn bus_finish(&self);
    fn bus_init_started(&self);
    fn bus_connect_request(&self, timeout_ms: u64) -> bool;
    fn bus_disconnect(&self) -> bool;
    fn bus_print_status(&self, buffer: &mut StreamBuffer);
}

impl ClientBus for Option<Arc<BusInterface>> {
    fn bus_supports_event(&self) -> bool {
        self.as_ref().is_some_and(|b| b.bus.supports_event())
    }
    fn bus_supports_async_read(&self) -> bool {
        self.as_ref().is_some_and(|b| b.bus.supports_async_read())
    }
    fn bus_input_terminator(&self) -> Arc<[u8]> {
        self.as_ref()
            .map_or_else(Arc::default, |b| b.bus.input_terminator())
    }
    fn bus_found_at_once(&self) -> bool {
        self.as_ref().is_some_and(|b| b.bus.found_at_once())
    }
    fn bus_set_silence(&self, readtimeout_ms: u64) {
        if let Some(b) = self {
            b.bus.set_silence(readtimeout_ms);
        }
    }
    fn bus_accept_event(&self, mask: u64, replytimeout_ms: u64) -> bool {
        self.as_ref()
            .is_some_and(|b| b.bus.accept_event(mask, replytimeout_ms))
    }
    fn bus_release(&mut self) -> Released {
        let Some(b) = self.take() else {
            return Released::default();
        };
        let mut released = b.bus.release();
        released.keep(b);
        released
    }
    fn bus_lock_request(&self, timeout_ms: u64) -> bool {
        self.as_ref()
            .is_some_and(|b| b.bus.lock_request(timeout_ms))
    }
    fn bus_unlock(&self) -> bool {
        self.as_ref().is_some_and(|b| b.bus.unlock())
    }
    fn bus_write_request(&self, output: &[u8], timeout_ms: u64) -> bool {
        self.as_ref()
            .is_some_and(|b| b.bus.write_request(output, timeout_ms))
    }
    fn bus_read_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        async_: bool,
    ) -> bool {
        self.as_ref().is_some_and(|b| {
            b.bus
                .read_request(replytimeout_ms, readtimeout_ms, expected_length, async_)
        })
    }
    fn bus_read_more_request(
        &self,
        replytimeout_ms: u64,
        readtimeout_ms: u64,
        expected_length: isize,
        timeout_ends: bool,
    ) -> bool {
        self.as_ref().is_some_and(|b| {
            b.bus.read_more_request(
                replytimeout_ms,
                readtimeout_ms,
                expected_length,
                timeout_ends,
            )
        })
    }
    fn bus_finish(&self) {
        if let Some(b) = self {
            b.bus.finish();
        }
    }
    fn bus_init_started(&self) {
        if let Some(b) = self {
            b.bus.init_started();
        }
    }
    fn bus_connect_request(&self, timeout_ms: u64) -> bool {
        self.as_ref()
            .is_some_and(|b| b.bus.connect_request(timeout_ms))
    }
    fn bus_disconnect(&self) -> bool {
        self.as_ref().is_some_and(|b| b.bus.disconnect_request())
    }
    fn bus_print_status(&self, buffer: &mut StreamBuffer) {
        if let Some(b) = self {
            b.bus.print_status(buffer);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parking_lot::Mutex;

    struct Rec {
        log: Mutex<Vec<String>>,
    }

    impl Client for Rec {
        fn lock_callback(&self, status: StreamIoStatus) {
            self.log.lock().push(format!("lock {}", status.to_str()));
        }
        fn interrupt_accept(&self) -> bool {
            true
        }
        fn get_in_terminator(&self) -> Option<Vec<u8>> {
            None
        }
        fn get_out_terminator(&self) -> Option<Vec<u8>> {
            Some(b"\r\n".to_vec())
        }
        fn name(&self) -> String {
            "rec".into()
        }
    }

    /// Answers the lock from inside the request, as a synchronous bus may.
    struct SyncBus {
        client: Weak<dyn Client>,
    }

    impl StreamBusInterface for SyncBus {
        fn lock_request(&self, _timeout_ms: u64) -> bool {
            if let Some(c) = self.client.upgrade() {
                c.lock_callback(StreamIoStatus::StreamIoSuccess);
            }
            true
        }
        fn unlock(&self) -> bool {
            true
        }
    }

    fn get_sync(
        client: Weak<dyn Client>,
        busname: &str,
        _addr: i32,
        _param: &str,
    ) -> Option<Box<dyn StreamBusInterface>> {
        (busname == "sync").then(|| Box::new(SyncBus { client }) as Box<dyn StreamBusInterface>)
    }

    fn get_none(
        _client: Weak<dyn Client>,
        _busname: &str,
        _addr: i32,
        _param: &str,
    ) -> Option<Box<dyn StreamBusInterface>> {
        None
    }

    #[test]
    fn find_asks_registrars_in_order_and_names_the_bus() {
        register_stream_bus_interface("None", get_none);
        register_stream_bus_interface("Sync", get_sync);
        assert_eq!(stream_bus_interface_names(), ["None", "Sync"]);
        let rec = Arc::new(Rec {
            log: Mutex::new(Vec::new()),
        });
        let client: Arc<dyn Client> = rec.clone();
        assert!(find(&client, "other", 0, "").is_none());
        let mut bus = find(&client, "sync", 3, "").map(Arc::new);
        assert_eq!(bus.as_ref().unwrap().name(), "sync 3");
        assert_eq!(find(&client, "sync", -1, "").unwrap().name(), "sync");
        assert!(bus.bus_lock_request(100));
        assert_eq!(*rec.log.lock(), ["lock StreamIoSuccess"]);
        // The base class supports none of the optional requests.
        assert!(!bus.bus_write_request(b"x", 100));
        assert!(!bus.bus_supports_event());
        drop(bus.bus_release());
        assert!(!bus.bus_lock_request(100));
    }

    #[test]
    fn a_take_back_is_cs_negative_size_and_no_bytes() {
        let back = ReadInput::TakeBack(1);
        assert_eq!((back.size(), back.bytes()), (-1, &[][..]));
        assert_eq!(back.to_owned().as_input(), back);
        let bytes = ReadInput::Bytes(b"\r");
        assert_eq!((bytes.size(), bytes.bytes()), (1, &b"\r"[..]));
        assert_eq!(bytes.to_owned().as_input(), bytes);
    }
}
