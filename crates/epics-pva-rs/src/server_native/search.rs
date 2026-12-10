//! SEARCH request parsing, name matching and SEARCH_RESPONSE framing.
//!
//! The protocol half of the discovery exchange: decode a SEARCH frame,
//! decide which CIDs this server answers for a given requester, and build
//! the reply frame. No socket, no async I/O — the bytes arrive from
//! `super::udp` on a datagram and from [`super::tcp`] on an established
//! circuit, and both hand them here.
//!
//! It lives beside the sources rather than inside `super::udp` because
//! the TCP-circuit SEARCH handler needs exactly these three entry points
//! (`parse_search_request`, `Claims`, `build_search_response_proto`) while `udp` itself is host-only —
//! `tokio::net::UdpSocket`, `socket2`. Keeping the protocol
//! here is what lets `tcp` compile for `armv7-rtems-eabihf`; `udp`
//! re-exports every item so its own call sites are unchanged.
//!
//! The transport-protocol gate is deliberately NOT here: a broadcast
//! SEARCH must be filtered by the requested protocol list, an established
//! circuit must not be (pvxs `serverchan.cpp:184-244`). That policy
//! differs per transport, so `udp::search_matched_cids` wraps
//! `Claims::of` with it and `tcp` calls it directly.

use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap};
use std::future::Future;
use std::io::Cursor;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{CallbackPriority, Reactor, spawn_background};
use futures_util::future::{AbortHandle, AbortRegistration, Abortable};
use parking_lot::Mutex;

use crate::proto::{
    ByteOrder, Command, PvaHeader, ReadExt, WriteExt, decode_size, decode_string_bytes,
    encode_string_into, ip_from_bytes, ip_to_bytes,
};

use super::source::DynSource;
use epics_base_rs::types::RecordName;

// exposed pub(crate) so the TCP-circuit SEARCH handler in
// tcp.rs can reuse this struct + the parser below. The fields are
// read-only after parse. The TCP-circuit handler consults `queries` (through
// [`Claims::of`]), `must_reply`, `seq` and `byte_order`.
//
// It does NOT consult `protocols`, and that is upstream parity rather than an
// omission: pvxs `serverchan.cpp:185-192` decodes the TCP circuit's protocol
// list into a local `foundtcp` and then never reads it — `onSearch` is called
// unconditionally at `:216` and the reply always names "tcp" at `:242`. The
// protocol gate is a *broadcast* rule (see the module doc above), so wiring
// one in here would make us answer strictly fewer TCP-circuit SEARCHes than
// pvxs does. `tcp.rs` states the same conclusion at its call site.
//
// `protocols`, `reply_addr`, `reply_port` and `consumed` are read
// only on the UDP paths. The parser fills them for every caller because it is
// one parser, not two — which is also why an RTEMS build that has no UDP
// responder wired yet reports them as never read.
#[derive(Debug)]
pub(crate) struct SearchRequest {
    pub(crate) seq: u32,
    pub(crate) byte_order: ByteOrder,
    pub(crate) queries: Vec<(u32, RecordName)>,
    /// Reply destination announced inside the SEARCH payload (the
    /// 16-byte address + 2-byte port fields). `None` means the address
    /// was the unspecified sentinel (`0.0.0.0` / `::`), in which case
    /// pvxs falls back to the UDP source address. The port is always
    /// populated, even when `reply_addr` is `None`.
    ///
    /// Stored as a full [`IpAddr`] (not IPv4-only) so the IPv6 responder
    /// can honour an advertised v6 reply address; pvxs decodes the field
    /// into a full `SockAddr` regardless of family
    /// (`udp_collector.cpp:367-370`).
    pub(crate) reply_addr: Option<IpAddr>,
    pub(crate) reply_port: u16,
    /// True when the SEARCH header had the `MustReply` flag (`0x01`,
    /// `pva_search_flags::MustReply`) set — pvlist-style discovery
    /// probes set this so every reachable server answers even with
    /// `nreply==0`. pvxs honours it at `src/server.cpp:715-717`
    /// (`if(nreply==0 && !msg.mustReply) return;`).
    pub(crate) must_reply: bool,
    /// the transport protocols the client requested in this
    /// SEARCH, stored as RAW BYTES. pvxs `udp_collector.cpp:411-421`
    /// reads each as a `std::string` without UTF-8 validation and only
    /// equality-checks it against "tcp"; `:424-441` queues matches only
    /// when "tcp" appeared. Keeping bytes (not `String`) mirrors that: an
    /// invalid-UTF-8 protocol is a non-"tcp" entry. An empty list
    /// (`nproto==0`) never raises pvxs `protoTCP`, so on the UDP
    /// responders `udp::search_matched_cids` matches nothing for it — it is
    /// not a wildcard.
    pub(crate) protocols: Vec<Vec<u8>>,
    /// Total bytes consumed from the input slice (header + payload),
    /// used by the multi-message drain loop to advance to the next
    /// chained message in the same datagram.
    pub(crate) consumed: usize,
}

pub(crate) fn parse_search_request(frame: &[u8]) -> Option<SearchRequest> {
    if frame.len() < PvaHeader::SIZE {
        return None;
    }
    let mut cur = Cursor::new(frame);
    let header = PvaHeader::decode(&mut cur).ok()?;
    // UDP datagrams can carry neither control messages nor segmentation —
    // segment bits are a TCP reassembly feature only. pvxs drops such a
    // datagram before SEARCH matching (udp_collector.cpp:329-340).
    if header.command != Command::Search.code()
        || header.flags.is_control()
        || !header.flags.unsegmented()
    {
        return None;
    }
    let order = header.flags.byte_order();
    let payload_len = header.payload_length as usize;
    let avail = frame.len().saturating_sub(PvaHeader::SIZE);
    if avail < payload_len {
        return None;
    }
    let payload = &frame[PvaHeader::SIZE..PvaHeader::SIZE + payload_len];
    let mut p = Cursor::new(payload);
    let seq = p.get_u32(order).ok()?;
    let flags = p.get_u8().ok()?;
    // The Unicast flag (`0x80`) is not read: pvxs decides forwarding by
    // destination and only clears the flag on the way (`udp_collector.cpp:391`).
    // `pva_search_flags::MustReply = 0x01`. pvxs `udp_collector.cpp:363`
    // mirrors the field into `SearchMsg::mustReply`; pvlist relies on
    // this to enumerate reachable servers regardless of name matches.
    let must_reply = flags & 0x01 != 0;
    let _ = p.get_bytes(3).ok()?;
    let addr_bytes = p.get_bytes(16).ok()?;
    let mut addr16 = [0u8; 16];
    addr16.copy_from_slice(&addr_bytes);
    // pvxs `udp_collector.cpp:351-360`: `server.isAny()` means "reply
    // to UDP source"; otherwise the SEARCH carries a specific reply
    // destination. Keep any concrete address (v4 or v6); fold only the
    // wildcard sentinel (`0.0.0.0` / `::`, in either raw or v4-mapped
    // form) to `None`. pvxs decodes a full `SockAddr` here
    // (`udp_collector.cpp:367-370`), so an IPv6 reply address must
    // survive rather than being dropped by an IPv4-only filter.
    let reply_addr = match ip_from_bytes(&addr16) {
        Some(ip) if !ip.is_unspecified() => Some(ip),
        _ => None,
    };
    let reply_port = p.get_u16(order).ok()?;
    let n_proto = decode_size(&mut p, order).ok().flatten()? as usize;
    // collect the requested protocol list so the responder
    // can filter to PVs whose transport matches. pvxs
    // `udp_collector.cpp:408-421` records whether the SEARCH
    // included "tcp" and `:424-443` only queues matches when it
    // did. Pre-fix Rust read-and-discarded the list, then answered
    // every SEARCH regardless of the protocols the client asked
    // for.
    let mut protocols: Vec<Vec<u8>> = Vec::with_capacity(n_proto.min(8));
    for _ in 0..n_proto {
        // Read each protocol as a length-prefixed RAW byte string. pvxs
        // does not UTF-8-validate (`from_wire` into std::string), so an
        // invalid-UTF-8 protocol is preserved as a non-"tcp" entry rather
        // than being silently swallowed into an empty (wildcard) list.
        // A truncated length or body, by contrast, is a malformed frame:
        // the `?` aborts the whole parse (UDP drops it; the TCP circuit
        // treats the `None` as a decode fault and closes).
        let len = match decode_size(&mut p, order) {
            Ok(Some(n)) => n as usize,
            Ok(None) | Err(_) => return None,
        };
        protocols.push(p.get_bytes(len).ok()?);
    }
    let n = p.get_u16(order).ok()? as usize;
    // cap pre-alloc against attacker-announced
    // count. Each (cid u32, name) consumes >= 5 wire bytes; in
    // practice n is u16-bounded so the worst case is ~1.5MB but
    // capping at remaining-bytes keeps the small-datagram common
    // case tight.
    let remaining = p.get_ref().len().saturating_sub(p.position() as usize);
    let mut queries = Vec::with_capacity(n.min(remaining));
    for _ in 0..n {
        let cid = p.get_u32(order).ok()?;
        let name = decode_string_bytes(&mut p, order).ok().flatten()?;
        queries.push((cid, RecordName::from(name)));
    }
    Some(SearchRequest {
        seq,
        byte_order: order,
        queries,
        reply_addr,
        reply_port,
        must_reply,
        protocols,
        consumed: PvaHeader::SIZE + payload_len,
    })
}

/// How long a lookup runs in the background: the longest a pvxs client waits
/// between two searches of a channel, 30 buckets of 1 s (`client.cpp:40,45`).
/// Its requester has searched again by then, and found it still running.
const LOOKUP_LIMIT: Duration = Duration::from_secs(30);

/// The most lookups one [`Claims`] keeps going in the background.
pub(crate) const LOOKUPS_IN_BACKGROUND: usize = 4096;

/// Who a background lookup is charged to: the host a UDP SEARCH came from,
/// or the circuit a TCP one came on. Not its requester, the reply address a
/// UDP SEARCH names for itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Asker {
    Host(IpAddr),
    Circuit(SocketAddr),
}

/// What a server claims in answer to a SEARCH, decided while handling the
/// SEARCH, as pvxs decides it (`server.cpp:654-748`, `serverchan.cpp:184-244`):
/// the source is asked for each requester, and what it answers on the spot
/// is claimed or not. A name it cannot answer at once is looked up in the
/// background, once per name, and nothing is claimed for it; the requester's
/// next SEARCH asks the source again, which answers then from what that
/// lookup left it, as p4p's gateway answers from its channel cache. No
/// answer is kept here, so the reply address a UDP requester names keys
/// nothing.
///
/// The requester is the SEARCH's resolved reply destination for UDP and the
/// established peer for a TCP circuit; pvxs fills `Search::source` with it
/// (`server.cpp:674-704`, `serverchan.cpp:197-222`), and a source may scope
/// its answer by it through `searchable_from`.
pub(crate) struct Claims {
    source: DynSource,
    lookups: Arc<Mutex<Lookups>>,
    spawn: Spawn,
}

/// Runs a [`Claims`]'s background lookups.
type Spawn = Box<dyn Fn(Pin<Box<dyn Future<Output = ()> + Send>>) + Send + Sync>;

impl Claims {
    /// Background lookups on `reactor`.
    #[cfg(tokio_backend)]
    pub(crate) fn on(source: DynSource, reactor: Reactor) -> Self {
        Self::with(source, spawn_on(reactor))
    }

    /// These claims, their lookups shared, starting their background
    /// lookups on `reactor`: the one serving the SEARCHes they answer, whose
    /// timers and sockets a source's lookup may wait on.
    pub(crate) fn lookups_on(&self, reactor: Reactor) -> Self {
        Self {
            source: self.source.clone(),
            lookups: self.lookups.clone(),
            spawn: spawn_on(reactor),
        }
    }

    /// Background lookups on the callback pool's middle band, where an
    /// exec-backend [`Reactor`] puts them: for a blocking driver, which
    /// enters no runtime.
    pub(crate) fn on_callbacks(source: DynSource) -> Self {
        Self::with(
            source,
            Box::new(|lookup| {
                spawn_background(CallbackPriority::Medium, lookup);
            }),
        )
    }

    fn with(source: DynSource, spawn: Spawn) -> Self {
        Self::bounded(source, spawn, LOOKUPS_IN_BACKGROUND)
    }

    fn bounded(source: DynSource, spawn: Spawn, cap: usize) -> Self {
        Self {
            source,
            lookups: Arc::new(Mutex::new(Lookups::new(cap))),
            spawn,
        }
    }

    #[cfg(tokio_backend)]
    pub(crate) fn source(&self) -> &DynSource {
        &self.source
    }

    /// The CIDs of `req` from `asker` claimed for `requester` now, in
    /// request order. A name listed under several CIDs is decided once, for
    /// all of them.
    pub(crate) fn of(&self, req: &SearchRequest, requester: SocketAddr, asker: Asker) -> Vec<u32> {
        self.of_at(req, requester, asker, Instant::now())
    }

    fn of_at(
        &self,
        req: &SearchRequest,
        requester: SocketAddr,
        asker: Asker,
        now: Instant,
    ) -> Vec<u32> {
        let mut decided: HashMap<&RecordName, bool> = HashMap::new();
        req.queries
            .iter()
            .filter(|(_, name)| {
                *decided
                    .entry(name)
                    .or_insert_with(|| self.claims(name, requester, asker, now))
            })
            .map(|(cid, _)| *cid)
            .collect()
    }

    fn claims(&self, name: &RecordName, requester: SocketAddr, asker: Asker, now: Instant) -> bool {
        if self.lookups.lock().running(name, now) {
            return false;
        }
        let mut lookup = {
            let (source, name) = (self.source.clone(), name.clone());
            Box::pin(async move { source.searchable_from(&name, requester).await })
        };
        match poll_now(lookup.as_mut()) {
            Poll::Ready(claimed) => claimed,
            Poll::Pending => {
                if let Some((looking, registration)) =
                    Looking::start(&self.lookups, name, asker, now)
                {
                    (self.spawn)(Box::pin(async move {
                        let _looking = looking;
                        let _ = Abortable::new(lookup, registration).await;
                    }));
                }
                false
            }
        }
    }
}

fn spawn_on(reactor: Reactor) -> Spawn {
    Box::new(move |lookup| {
        reactor.spawn(lookup);
    })
}

/// Poll `lookup` once, outside tokio's coop budget: a spent budget would make
/// an answer that is ready read as one still to come.
#[cfg(tokio_backend)]
fn poll_now<F: Future<Output = bool> + ?Sized>(lookup: Pin<&mut F>) -> Poll<bool> {
    std::pin::pin!(tokio::task::unconstrained(lookup)).poll(&mut Context::from_waker(Waker::noop()))
}

#[cfg(exec_backend)]
fn poll_now<F: Future<Output = bool> + ?Sized>(lookup: Pin<&mut F>) -> Poll<bool> {
    lookup.poll(&mut Context::from_waker(Waker::noop()))
}

/// The lookups running in the background, one per name, each charged to the
/// asker that started it. Every count here is of lookups running now: one
/// enters by [`Self::start`] and leaves by [`Self::end`] or, once
/// [`LOOKUP_LIMIT`] old, by [`Self::expire`], which stops it.
struct Lookups {
    cap: usize,
    running: HashMap<RecordName, Lookup>,
    by_age: BTreeMap<(Instant, u64), RecordName>,
    held: HashMap<Asker, usize>,
    started: u64,
}

struct Lookup {
    id: u64,
    asker: Asker,
    since: Instant,
    abort: AbortHandle,
}

impl Lookups {
    fn new(cap: usize) -> Self {
        Self {
            cap,
            running: HashMap::new(),
            by_age: BTreeMap::new(),
            held: HashMap::new(),
            started: 0,
        }
    }

    /// Whether a lookup of `name` runs at `now`.
    fn running(&mut self, name: &RecordName, now: Instant) -> bool {
        self.expire(now);
        self.running.contains_key(name)
    }

    /// Start a lookup of `name` for `asker` at `now`, stopped through
    /// `abort`, unless one runs, `cap` do, or `asker` holds its share.
    fn start(
        &mut self,
        name: &RecordName,
        asker: Asker,
        now: Instant,
        abort: AbortHandle,
    ) -> Option<u64> {
        self.expire(now);
        if self.running.contains_key(name)
            || self.running.len() >= self.cap
            || self.held.get(&asker).copied().unwrap_or(0) >= self.share(asker)
        {
            return None;
        }
        let id = self.started;
        self.started += 1;
        self.running.insert(
            name.clone(),
            Lookup {
                id,
                asker,
                since: now,
                abort,
            },
        );
        self.by_age.insert((now, id), name.clone());
        *self.held.entry(asker).or_default() += 1;
        Some(id)
    }

    /// The lookups `asker` may hold: the bound over one more than the askers
    /// holding lookups, itself among them. No asker holds more than half,
    /// and one holding none finds room while fewer than two others hold any.
    fn share(&self, asker: Asker) -> usize {
        let askers = self.held.len() + usize::from(!self.held.contains_key(&asker));
        self.cap / (askers + 1)
    }

    /// The `id`th lookup has ended, unless it was expired already.
    fn end(&mut self, name: &RecordName, id: u64) {
        if self.running.get(name).is_some_and(|lookup| lookup.id == id) {
            self.remove(name);
        }
    }

    /// Stop every lookup [`LOOKUP_LIMIT`] old at `now`.
    fn expire(&mut self, now: Instant) {
        while let Some(oldest) = self.by_age.first_entry()
            && now.saturating_duration_since(oldest.key().0) >= LOOKUP_LIMIT
        {
            let name = oldest.get().clone();
            self.remove(&name);
        }
    }

    fn remove(&mut self, name: &RecordName) {
        let Some(lookup) = self.running.remove(name) else {
            return;
        };
        self.by_age.remove(&(lookup.since, lookup.id));
        if let Entry::Occupied(mut held) = self.held.entry(lookup.asker) {
            *held.get_mut() -= 1;
            if *held.get() == 0 {
                held.remove();
            }
        }
        lookup.abort.abort();
    }
}

/// A background lookup's place in its [`Lookups`], given back when the
/// lookup ends, however it ends.
struct Looking {
    lookups: Arc<Mutex<Lookups>>,
    name: RecordName,
    id: u64,
}

impl Looking {
    fn start(
        lookups: &Arc<Mutex<Lookups>>,
        name: &RecordName,
        asker: Asker,
        now: Instant,
    ) -> Option<(Self, AbortRegistration)> {
        let (abort, registration) = AbortHandle::new_pair();
        let id = lookups.lock().start(name, asker, now, abort)?;
        let looking = Self {
            lookups: lookups.clone(),
            name: name.clone(),
            id,
        };
        Some((looking, registration))
    }
}

impl Drop for Looking {
    fn drop(&mut self) {
        self.lookups.lock().end(&self.name, self.id);
    }
}

/// Build a SEARCH_RESPONSE frame with explicit protocol name.
///
/// pvxs `src/server.cpp:728-729`: when `nreply==0`, the `found` byte is set to
/// `0` (clients see "this server has none of those names" rather than
/// "this server has empty matches"). When `cids` is empty the response is
/// still a valid frame — used as an answer to `MustReply`-flagged
/// SEARCHes (pvlist-style discovery probes) so the requester can build
/// its server list.
// exposed for tcp.rs so the TCP-circuit SEARCH handler
// reuses the same wire shape the UDP responder emits.
pub(crate) fn build_search_response_proto(
    guid: [u8; 12],
    seq: u32,
    tcp_port: u16,
    cids: &[u32],
    order: ByteOrder,
    protocol: &str,
) -> Vec<u8> {
    let mut payload = Vec::new();
    payload.extend_from_slice(&guid);
    payload.put_u32(seq, order);
    let addr = ip_to_bytes(IpAddr::V4(Ipv4Addr::UNSPECIFIED));
    payload.extend_from_slice(&addr);
    payload.put_u16(tcp_port, order);
    encode_string_into(protocol, order, &mut payload);
    payload.put_u8(if cids.is_empty() { 0 } else { 1 }); // found
    payload.put_u16(cids.len() as u16, order);
    for &cid in cids {
        payload.put_u32(cid, order);
    }
    let header = PvaHeader::application(
        true,
        order,
        Command::SearchResponse.code(),
        payload.len() as u32,
    );
    let mut out = Vec::new();
    header.write_into(&mut out);
    out.extend_from_slice(&payload);
    out
}

#[cfg(test)]
mod tests {
    use super::held::HeldSource;
    use super::*;

    type Started = Arc<Mutex<Vec<Pin<Box<dyn Future<Output = ()> + Send>>>>>;

    fn held_claims(source: Arc<HeldSource>, cap: usize) -> (Claims, Started) {
        let started: Started = Arc::default();
        let claims = Claims::bounded(
            source,
            {
                let started = started.clone();
                Box::new(move |lookup| started.lock().push(lookup))
            },
            cap,
        );
        (claims, started)
    }

    fn request(names: &[&str]) -> SearchRequest {
        SearchRequest {
            seq: 1,
            byte_order: ByteOrder::Little,
            queries: (1..).zip(names.iter().map(|&name| name.into())).collect(),
            reply_addr: None,
            reply_port: 0,
            must_reply: false,
            protocols: vec![b"tcp".to_vec()],
            consumed: 0,
        }
    }

    fn poll(lookup: &mut Pin<Box<dyn Future<Output = ()> + Send>>) -> Poll<()> {
        lookup
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
    }

    /// A name listed under two CIDs gets one answer for both, from the one
    /// lookup.
    #[test]
    fn a_name_under_two_cids_is_decided_once() {
        let source = Arc::new(HeldSource::default());
        let (claims, started) = held_claims(source.clone(), LOOKUPS_IN_BACKGROUND);
        let req = request(&["HOLD:a", "HOLD:a"]);
        let requester = SocketAddr::from((Ipv4Addr::LOCALHOST, 5075));
        let asker = Asker::Host(requester.ip());

        assert_eq!(claims.of(&req, requester, asker), Vec::<u32>::new());
        source.release.send_replace(true);
        for mut lookup in started.lock().drain(..) {
            assert!(poll(&mut lookup).is_ready());
        }
        source.release.send_replace(false);

        assert_eq!(claims.of(&req, requester, asker), [1, 2]);
        assert_eq!(source.lookups(b"HOLD:a"), 1);
    }

    /// A lookup runs until [`LOOKUP_LIMIT`]: up to then a SEARCH of its name
    /// starts no other; from then it is stopped, and a SEARCH starts the
    /// next in its slot.
    #[test]
    fn a_lookup_past_its_limit_is_stopped_and_frees_its_slot() {
        let source = Arc::new(HeldSource::default());
        let (claims, started) = held_claims(source.clone(), 4);
        let requester = SocketAddr::from((Ipv4Addr::LOCALHOST, 5075));
        let asker = Asker::Host(requester.ip());
        let search = |name, at| claims.of_at(&request(&[name]), requester, asker, at);
        let t0 = Instant::now();

        assert_eq!(search("HOLD:a", t0), Vec::<u32>::new());
        assert_eq!(search("HOLD:b", t0), Vec::<u32>::new());
        assert_eq!(source.lookups(b"HOLD:a"), 1);
        let limit = epics_base_rs::runtime::time::deadline_after(t0, LOOKUP_LIMIT);

        assert_eq!(
            search("HOLD:a", limit - Duration::from_nanos(1)),
            Vec::<u32>::new()
        );
        assert_eq!(source.lookups(b"HOLD:a"), 1);
        assert_eq!(
            search("HOLD:c", limit - Duration::from_nanos(1)),
            Vec::<u32>::new()
        );
        assert_eq!(started.lock().len(), 2);

        assert_eq!(search("HOLD:c", limit), Vec::<u32>::new());
        assert_eq!(started.lock().len(), 3);
        let mut first = started.lock().remove(0);
        assert!(poll(&mut first).is_ready());
        assert_eq!(search("HOLD:a", limit), Vec::<u32>::new());
        assert_eq!(source.lookups(b"HOLD:a"), 2);
    }

    mod rules {
        use super::*;
        use crate::server_native::source::{ChannelSource, MonitorStream, OpError};
        use proptest::prelude::*;
        use std::collections::HashSet;

        const CAP: usize = 6;
        const LIMIT: u64 = LOOKUP_LIMIT.as_secs();

        /// What a SEARCH of a name no lookup holds must get. `Fair`: an asker
        /// holding no lookup is refused one only while two others hold some.
        /// `Kept`: a name whose lookup ended is answered to its requester's
        /// next SEARCH. `Bounded`: a lookup past `LIMIT` holds its name no
        /// longer.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        enum Rule {
            Fair,
            Kept,
            Bounded,
        }

        #[derive(Clone, Debug)]
        enum Event {
            Search { asker: u8, requester: u8, name: u8 },
            Finish { name: u8 },
            Advance { secs: u8 },
        }

        fn event() -> impl Strategy<Value = Event> {
            prop_oneof![
                8 => (0..4u8, 0..16u8, 0..10u8)
                    .prop_map(|(asker, requester, name)| Event::Search { asker, requester, name }),
                2 => (0..10u8).prop_map(|name| Event::Finish { name }),
                1 => (1..20u8).prop_map(|secs| Event::Advance { secs }),
            ]
        }

        fn events() -> impl Strategy<Value = Vec<Event>> {
            proptest::collection::vec(event(), 0..64)
        }

        /// Claims a name once it is released, and after that at once when
        /// it `keeps` what it found, as a caching source does.
        #[derive(Default)]
        struct ModelSource {
            keeps: bool,
            warm: Mutex<HashSet<Vec<u8>>>,
            release: Mutex<HashSet<Vec<u8>>>,
        }

        impl ChannelSource for ModelSource {
            fn list_pvs(&self) -> Vec<RecordName> {
                Vec::new()
            }
            async fn has_pv(&self, _name: &[u8]) -> bool {
                false
            }
            async fn searchable_from(&self, name: &[u8], _requester: SocketAddr) -> bool {
                std::future::poll_fn(|_| {
                    if self.warm.lock().contains(name) {
                        return Poll::Ready(true);
                    }
                    if self.release.lock().contains(name) {
                        if self.keeps {
                            self.warm.lock().insert(name.to_vec());
                        }
                        return Poll::Ready(true);
                    }
                    Poll::Pending
                })
                .await
            }
            async fn get_introspection(&self, _name: &[u8]) -> Option<crate::pvdata::FieldDesc> {
                None
            }
            async fn get_value(&self, _name: &[u8]) -> Option<crate::pvdata::PvField> {
                None
            }
            async fn put_value(
                &self,
                _name: &[u8],
                _value: crate::pvdata::PvField,
            ) -> Result<(), OpError> {
                Err("read-only".into())
            }
            async fn is_writable(&self, _name: &[u8]) -> bool {
                false
            }
            async fn subscribe(
                &self,
                _name: &[u8],
            ) -> Option<MonitorStream<crate::pvdata::PvField>> {
                None
            }
        }

        /// A lookup the model holds running.
        struct Live {
            asker: u8,
            requester: u8,
            name: u8,
            since: u64,
        }

        /// The model: the lookups running, the names whose lookup passed
        /// `LIMIT`, and the (requester, name) pairs whose lookup ended,
        /// beside the [`Claims`] it judges.
        struct World {
            claims: Claims,
            source: Arc<ModelSource>,
            started: Started,
            base: Instant,
            secs: u64,
            live: Vec<Live>,
            lapsed: HashSet<u8>,
            fresh: HashMap<(u8, u8), u64>,
        }

        fn name_of(name: u8) -> Vec<u8> {
            format!("N{name}").into_bytes()
        }

        fn asker_of(asker: u8) -> Asker {
            Asker::Host(IpAddr::from([10, 2, 0, asker]))
        }

        fn requester_of(requester: u8) -> SocketAddr {
            SocketAddr::from((Ipv4Addr::new(10, 1, 0, requester), 5075))
        }

        impl World {
            fn new(keeps: bool) -> Self {
                let source = Arc::new(ModelSource {
                    keeps,
                    ..ModelSource::default()
                });
                let started: Started = Arc::default();
                let claims = Claims::bounded(
                    source.clone(),
                    {
                        let started = started.clone();
                        Box::new(move |lookup| started.lock().push(lookup))
                    },
                    CAP,
                );
                Self {
                    claims,
                    source,
                    started,
                    base: Instant::now(),
                    secs: 0,
                    live: Vec::new(),
                    lapsed: HashSet::new(),
                    fresh: HashMap::new(),
                }
            }

            fn held(&self, asker: u8) -> usize {
                self.live.iter().filter(|l| l.asker == asker).count()
            }

            fn others_holding(&self, asker: u8) -> usize {
                let holders: HashSet<u8> = self
                    .live
                    .iter()
                    .map(|l| l.asker)
                    .filter(|&a| a != asker)
                    .collect();
                holders.len()
            }

            fn share_spent(&self, asker: u8) -> bool {
                let askers = self.others_holding(asker) + 1;
                self.live.len() >= CAP || self.held(asker) >= CAP / (askers + 1)
            }

            fn poll_all(&self) {
                self.started
                    .lock()
                    .retain_mut(|lookup| poll(lookup).is_pending());
            }

            fn step(&mut self, event: &Event, rules: &[Rule]) -> Result<(), String> {
                match *event {
                    Event::Advance { secs } => self.secs += u64::from(secs),
                    Event::Finish { name } => {
                        self.source.release.lock().insert(name_of(name));
                        self.poll_all();
                        self.source.release.lock().remove(&name_of(name));
                        let secs = self.secs;
                        for l in self.live.extract_if(.., |l| l.name == name) {
                            self.fresh.insert((l.requester, name), secs);
                        }
                    }
                    Event::Search {
                        asker,
                        requester,
                        name,
                    } => {
                        let secs = self.secs;
                        for l in self.live.extract_if(.., |l| secs - l.since >= LIMIT) {
                            self.lapsed.insert(l.name);
                        }
                        let now = epics_base_rs::runtime::time::deadline_after(
                            self.base,
                            Duration::from_secs(secs),
                        );
                        let before = self.started.lock().len();
                        let req = SearchRequest {
                            queries: vec![(1, RecordName::from(name_of(name).as_slice()))],
                            ..request(&[])
                        };
                        let claimed = !self
                            .claims
                            .of_at(&req, requester_of(requester), asker_of(asker), now)
                            .is_empty();
                        let started = self.started.lock().len() > before;
                        let fresh = self.fresh.remove(&(requester, name));
                        if claimed {
                            return Ok(());
                        }
                        if rules.contains(&Rule::Kept)
                            && let Some(at) = fresh.filter(|&at| secs - at < LIMIT)
                        {
                            return Err(format!(
                                "Kept: N{name}'s lookup for requester {requester} ended at \
                                 {at}s; its next SEARCH at {secs}s was not answered"
                            ));
                        }
                        if started {
                            self.lapsed.remove(&name);
                            self.live.push(Live {
                                asker,
                                requester,
                                name,
                                since: secs,
                            });
                            return Ok(());
                        }
                        if self.live.iter().any(|l| l.name == name) {
                            return Ok(());
                        }
                        if rules.contains(&Rule::Bounded)
                            && self.lapsed.contains(&name)
                            && !self.share_spent(asker)
                        {
                            return Err(format!(
                                "Bounded: N{name}'s lookup passed {LIMIT}s at {secs}s, yet its \
                                 SEARCH by asker {asker} started none"
                            ));
                        }
                        if rules.contains(&Rule::Fair)
                            && self.held(asker) == 0
                            && self.others_holding(asker) < 2
                        {
                            return Err(format!(
                                "Fair: asker {asker} holds no lookup and {} other askers hold \
                                 {} between them, yet N{name} was refused at {secs}s",
                                self.others_holding(asker),
                                self.live.len()
                            ));
                        }
                    }
                }
                Ok(())
            }

            /// The [`Lookups`] count exactly the lookups the model holds
            /// running.
            fn counts_live_only(&self) -> Result<(), String> {
                let lookups = self.claims.lookups.lock();
                let running: HashSet<Vec<u8>> = lookups
                    .running
                    .keys()
                    .map(|name| name.as_bytes().to_vec())
                    .collect();
                let live: HashSet<Vec<u8>> = self.live.iter().map(|l| name_of(l.name)).collect();
                let mut held: HashMap<Asker, usize> = HashMap::new();
                for l in &self.live {
                    *held.entry(asker_of(l.asker)).or_default() += 1;
                }
                if running != live || lookups.held != held || lookups.by_age.len() != live.len() {
                    return Err(format!(
                        "Live: lookups run {running:?} held {:?}, the model {live:?} {held:?}",
                        lookups.held
                    ));
                }
                Ok(())
            }
        }

        fn run(keeps: bool, events: &[Event], rules: &[Rule]) -> Result<(), String> {
            let mut world = World::new(keeps);
            for event in events {
                world.step(event, rules)?;
                world.counts_live_only()?;
            }
            Ok(())
        }

        proptest! {
            #![proptest_config(ProptestConfig::with_cases(4096))]

            #[test]
            fn one_asker_cannot_starve_the_rest(keeps in any::<bool>(), events in events()) {
                run(keeps, &events, &[Rule::Fair]).map_err(TestCaseError::fail)?;
            }

            #[test]
            fn an_ended_lookup_answers_its_next_search(events in events()) {
                run(true, &events, &[Rule::Kept]).map_err(TestCaseError::fail)?;
            }

            #[test]
            fn a_lookup_holds_its_name_no_longer_than_its_limit(
                keeps in any::<bool>(),
                events in events(),
            ) {
                run(keeps, &events, &[Rule::Bounded]).map_err(TestCaseError::fail)?;
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod held {
    use super::*;
    use crate::server_native::source::{ChannelSource, MonitorStream, OpError};
    use std::collections::HashSet;

    /// Claims every name: one starting "HOLD:" once `release` holds true,
    /// any other on the first poll, and either at once after that, as a
    /// caching source does. Counts each name's lookups not answered so.
    #[derive(Default)]
    pub(crate) struct HeldSource {
        pub(crate) release: tokio::sync::watch::Sender<bool>,
        lookups: Mutex<HashMap<Vec<u8>, usize>>,
        found: Mutex<HashSet<Vec<u8>>>,
    }

    impl HeldSource {
        pub(crate) fn lookups(&self, prefix: &[u8]) -> usize {
            let lookups = self.lookups.lock();
            lookups
                .iter()
                .filter(|(name, _)| name.starts_with(prefix))
                .map(|(_, n)| n)
                .sum()
        }
    }

    impl ChannelSource for HeldSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            Vec::new()
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            false
        }
        async fn searchable_from(&self, name: &[u8], _requester: SocketAddr) -> bool {
            if self.found.lock().contains(name) {
                return true;
            }
            *self.lookups.lock().entry(name.to_vec()).or_default() += 1;
            if name.starts_with(b"HOLD:") {
                let mut release = self.release.subscribe();
                let _ = release.wait_for(|released| *released).await;
            }
            self.found.lock().insert(name.to_vec());
            true
        }
        async fn get_introspection(&self, _name: &[u8]) -> Option<crate::pvdata::FieldDesc> {
            None
        }
        async fn get_value(&self, _name: &[u8]) -> Option<crate::pvdata::PvField> {
            None
        }
        async fn put_value(
            &self,
            _name: &[u8],
            _value: crate::pvdata::PvField,
        ) -> Result<(), OpError> {
            Err("read-only".into())
        }
        async fn is_writable(&self, _name: &[u8]) -> bool {
            false
        }
        async fn subscribe(&self, _name: &[u8]) -> Option<MonitorStream<crate::pvdata::PvField>> {
            None
        }
    }
}
