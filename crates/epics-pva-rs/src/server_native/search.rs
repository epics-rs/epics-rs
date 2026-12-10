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
use std::collections::{HashMap, VecDeque};
use std::future::Future;
use std::io::Cursor;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll, Waker};
use std::time::{Duration, Instant};

use epics_base_rs::runtime::task::{CallbackPriority, Reactor, spawn_background};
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

/// How long an answer found in the background is kept for its requester's
/// next SEARCH of the name: the longest a pvxs client waits between two
/// searches of a channel, 30 buckets of 1 s (`client.cpp:40,45`).
const ANSWER_KEPT: Duration = Duration::from_secs(30);

/// The most lookups one [`Claims`] keeps going in the background.
pub(crate) const LOOKUPS_IN_BACKGROUND: usize = 4096;

/// The most answers one [`Claims`] keeps; past it the oldest is forgotten.
/// A UDP requester names its own reply address, so answers kept for
/// requesters that never search again are bounded by this, not by time.
const ANSWERS_HELD: usize = 4096;

/// What a server claims in answer to a SEARCH, decided while handling the
/// SEARCH, as pvxs decides it (`server.cpp:654-748`, `serverchan.cpp:184-244`).
/// A name the source answers on the spot is claimed or not at once. For any
/// other the lookup goes on in the background, one per requester and name,
/// nothing is claimed for it, and its answer is kept for that requester's
/// next SEARCH of the name, which takes it. A lookup serves only while the
/// source's access gate stands at the version it began at: a policy change
/// since, such as a gateway's pvlist reload, may answer the name otherwise.
///
/// The requester is the SEARCH's resolved reply destination for UDP and the
/// established peer for a TCP circuit; pvxs fills `Search::source` with it
/// (`server.cpp:674-704`, `serverchan.cpp:197-222`), and a source may scope
/// its answer by it through `searchable_from`.
pub(crate) struct Claims {
    source: DynSource,
    book: Arc<Mutex<Book>>,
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

    /// These claims, their bound and answers shared, starting their
    /// background lookups on `reactor`: the one serving the SEARCHes they
    /// answer, whose timers and sockets a source's lookup may wait on.
    pub(crate) fn lookups_on(&self, reactor: Reactor) -> Self {
        Self {
            source: self.source.clone(),
            book: self.book.clone(),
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
        Self {
            source,
            book: Arc::new(Mutex::new(Book::default())),
            spawn,
        }
    }

    #[cfg(tokio_backend)]
    pub(crate) fn source(&self) -> &DynSource {
        &self.source
    }

    /// The CIDs of `req` claimed for `requester` now, in request order. A
    /// name listed under several CIDs is decided once, for all of them.
    pub(crate) fn of(&self, req: &SearchRequest, requester: SocketAddr) -> Vec<u32> {
        let mut decided: HashMap<&RecordName, bool> = HashMap::new();
        req.queries
            .iter()
            .filter(|(_, name)| {
                *decided
                    .entry(name)
                    .or_insert_with(|| self.claims(name, requester))
            })
            .map(|(cid, _)| *cid)
            .collect()
    }

    fn claims(&self, name: &RecordName, requester: SocketAddr) -> bool {
        let key = (requester, name.clone());
        let policy = self.source.access_gate().acl_version();
        if let Some(claimed) = self.book.lock().answer(&key, policy) {
            return claimed;
        }
        let mut lookup = {
            let (source, name) = (self.source.clone(), name.clone());
            Box::pin(async move { source.searchable_from(&name, requester).await })
        };
        match poll_now(lookup.as_mut()) {
            Poll::Ready(claimed) => claimed,
            Poll::Pending => {
                if let Some(running) = Running::start(&self.book, key, policy) {
                    (self.spawn)(Box::pin(async move { running.done(lookup.await) }));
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

/// A requester's lookup of a name.
type LookupKey = (SocketAddr, RecordName);

/// Every answer in `lookups` has one entry in `answered`, which holds at
/// most [`ANSWERS_HELD`] in the order they were answered; an entry whose
/// answer was taken or replaced stays until it reaches the front.
#[derive(Default)]
struct Book {
    lookups: HashMap<LookupKey, Lookup>,
    running: usize,
    answered: VecDeque<Kept>,
    answers: u64,
}

/// A background lookup and the access-gate version it began at.
struct Lookup {
    policy: u64,
    stage: Stage,
}

enum Stage {
    Running,
    Answered {
        claimed: bool,
        at: Instant,
        nth: u64,
    },
}

/// The `nth` answer, to `key`, at `at`.
struct Kept {
    key: LookupKey,
    nth: u64,
    at: Instant,
}

impl Book {
    /// What a SEARCH of `key` under access-gate version `policy` is told from
    /// the background: the answer kept for it, taken; not claimed while its
    /// lookup runs; `None` when there is neither, or only one begun under
    /// another version, which is forgotten.
    fn answer(&mut self, key: &LookupKey, policy: u64) -> Option<bool> {
        let lookup = self.lookups.get(key)?;
        if lookup.policy != policy {
            self.lookups.remove(key);
            return None;
        }
        match lookup.stage {
            Stage::Running => Some(false),
            Stage::Answered { claimed, at, .. } => {
                self.lookups.remove(key);
                (at.elapsed() < ANSWER_KEPT).then_some(claimed)
            }
        }
    }

    /// Forget the answers kept past [`ANSWER_KEPT`] at `now` and, past
    /// [`ANSWERS_HELD`], the oldest.
    fn forget_past(&mut self, now: Instant) {
        loop {
            let full = self.answered.len() > ANSWERS_HELD;
            let Some(oldest) = self
                .answered
                .pop_front_if(|oldest| full || now - oldest.at >= ANSWER_KEPT)
            else {
                return;
            };
            if let Entry::Occupied(lookup) = self.lookups.entry(oldest.key)
                && matches!(lookup.get().stage, Stage::Answered { nth, .. } if nth == oldest.nth)
            {
                lookup.remove();
            }
        }
    }
}

/// A background lookup's place in its [`Book`], which its end writes: the
/// answer when it finished, nothing when it was dropped first or its place
/// was forgotten for a later policy.
struct Running {
    book: Arc<Mutex<Book>>,
    key: LookupKey,
    policy: u64,
    claimed: Option<bool>,
}

impl Running {
    /// `key`'s place under access-gate version `policy`, unless
    /// [`LOOKUPS_IN_BACKGROUND`] lookups run.
    fn start(book: &Arc<Mutex<Book>>, key: LookupKey, policy: u64) -> Option<Self> {
        let mut entries = book.lock();
        if entries.running >= LOOKUPS_IN_BACKGROUND {
            return None;
        }
        entries.running += 1;
        entries.lookups.insert(
            key.clone(),
            Lookup {
                policy,
                stage: Stage::Running,
            },
        );
        Some(Self {
            book: book.clone(),
            key,
            policy,
            claimed: None,
        })
    }

    fn done(mut self, claimed: bool) {
        self.claimed = Some(claimed);
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        let mut book = self.book.lock();
        let book = &mut *book;
        book.running -= 1;
        let Some(place) = book.lookups.get_mut(&self.key).filter(|lookup| {
            lookup.policy == self.policy && matches!(lookup.stage, Stage::Running)
        }) else {
            return;
        };
        match self.claimed {
            Some(claimed) => {
                let (at, nth) = (Instant::now(), book.answers);
                book.answers += 1;
                place.stage = Stage::Answered { claimed, at, nth };
                book.answered.push_back(Kept {
                    key: self.key.clone(),
                    nth,
                    at,
                });
                book.forget_past(at);
            }
            None => {
                book.lookups.remove(&self.key);
            }
        }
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

    /// A name listed under two CIDs gets one answer for both: the one kept
    /// from the background, which the first would otherwise take from the
    /// second.
    #[test]
    fn a_name_under_two_cids_is_decided_once() {
        type Lookup = Pin<Box<dyn Future<Output = ()> + Send>>;
        let source = Arc::new(HeldSource::default());
        let started: Arc<Mutex<Vec<Lookup>>> = Arc::default();
        let claims = Claims::with(source.clone(), {
            let started = started.clone();
            Box::new(move |lookup| started.lock().push(lookup))
        });
        let req = SearchRequest {
            seq: 1,
            byte_order: ByteOrder::Little,
            queries: vec![(1, "HOLD:a".into()), (2, "HOLD:a".into())],
            reply_addr: None,
            reply_port: 0,
            must_reply: false,
            protocols: vec![b"tcp".to_vec()],
            consumed: 0,
        };
        let requester = SocketAddr::from((Ipv4Addr::LOCALHOST, 5075));

        assert_eq!(claims.of(&req, requester), Vec::<u32>::new());
        source.release.send_replace(true);
        for mut lookup in started.lock().drain(..) {
            assert!(
                lookup
                    .as_mut()
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_ready()
            );
        }
        source.release.send_replace(false);

        assert_eq!(claims.of(&req, requester), [1, 2]);
        assert_eq!(source.lookups(b"HOLD:a"), 1);
    }

    /// Requesters that never search again, as spoofed reply addresses do,
    /// leave at most [`ANSWERS_HELD`] answers kept, the oldest forgotten
    /// first.
    #[test]
    fn answers_kept_are_bounded_oldest_forgotten_first() {
        type Lookup = Pin<Box<dyn Future<Output = ()> + Send>>;
        const PAST: usize = 16;
        let source = Arc::new(HeldSource::default());
        let started: Arc<Mutex<Vec<Lookup>>> = Arc::default();
        let claims = Claims::with(source.clone(), {
            let started = started.clone();
            Box::new(move |lookup| started.lock().push(lookup))
        });
        let req = SearchRequest {
            seq: 1,
            byte_order: ByteOrder::Little,
            queries: vec![(1, "HOLD:a".into())],
            reply_addr: None,
            reply_port: 0,
            must_reply: false,
            protocols: vec![b"tcp".to_vec()],
            consumed: 0,
        };
        let requester = |i: usize| SocketAddr::from((Ipv4Addr::from(0x0a00_0000 + i as u32), 5075));
        let total = ANSWERS_HELD + PAST;

        for batch in [0..total / 2, total / 2..total] {
            source.release.send_replace(false);
            for i in batch {
                assert_eq!(claims.of(&req, requester(i)), Vec::<u32>::new());
            }
            source.release.send_replace(true);
            for mut lookup in started.lock().drain(..) {
                assert!(
                    lookup
                        .as_mut()
                        .poll(&mut Context::from_waker(Waker::noop()))
                        .is_ready()
                );
            }
        }
        assert_eq!(claims.book.lock().lookups.len(), ANSWERS_HELD);
        assert_eq!(source.lookups(b"HOLD:a"), total);

        assert_eq!(claims.of(&req, requester(total - 1)), [1]);
        assert_eq!(source.lookups(b"HOLD:a"), total);
        assert_eq!(claims.of(&req, requester(PAST)), [1]);
        assert_eq!(source.lookups(b"HOLD:a"), total);
        assert_eq!(claims.of(&req, requester(PAST - 1)), [1]);
        assert_eq!(source.lookups(b"HOLD:a"), total + 1);
    }
}

#[cfg(test)]
pub(crate) mod held {
    use super::*;
    use crate::server_native::source::{ChannelSource, MonitorStream, OpError};

    /// Claims every name: one starting "HOLD:" once `release` holds true, any
    /// other on the first poll. Counts each name's lookups.
    #[derive(Default)]
    pub(crate) struct HeldSource {
        pub(crate) release: tokio::sync::watch::Sender<bool>,
        lookups: Mutex<HashMap<Vec<u8>, usize>>,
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
            *self.lookups.lock().entry(name.to_vec()).or_default() += 1;
            if name.starts_with(b"HOLD:") {
                let mut release = self.release.subscribe();
                let _ = release.wait_for(|released| *released).await;
            }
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
