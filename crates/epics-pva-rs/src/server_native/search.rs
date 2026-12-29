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

use std::collections::HashMap;
use std::io::Cursor;
use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::sync::{Arc, PoisonError};

use crate::proto::{
    ByteOrder, Command, PvaHeader, ReadExt, WriteExt, decode_size, decode_string_bytes,
    encode_string_into, ip_from_bytes, ip_to_bytes,
};

use super::search_work::{AskAgain, SEARCH_WORK_LIMIT, SearchContext};
use super::source::DynSource;
use epics_base_rs::runtime::task::Reactor;
use epics_base_rs::types::RecordName;
use futures_util::future::{BoxFuture, Shared};
use futures_util::stream::FuturesUnordered;
use futures_util::{FutureExt, StreamExt};
use tokio::sync::Semaphore;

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
    let mut queries = Vec::new();
    for _ in 0..n {
        crate::proto::room_for_next(&mut queries, n);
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

/// What a server claims in answer to a SEARCH, decided while handling the
/// SEARCH, as pvxs decides it (`server.cpp:654-748`, `serverchan.cpp:184-244`):
/// the source's [`ChannelSource::claims`](super::ChannelSource::claims) is
/// asked once for each requester and name, on the reactor the server serves
/// on. A name it does not claim is left to the requester's next SEARCH, as
/// p4p's gateway claims a name only once its upstream channel is connected
/// (`pvxs_gw.cpp:849-881`), unless the source says when to ask it again.
pub(crate) struct Claims {
    source: DynSource,
    /// Places for the names kept to be asked again, of all who ask.
    pub(crate) room: Arc<Semaphore>,
}

/// What the source said of a name.
pub(crate) enum Claim {
    Yes,
    No,
    Later(Again),
}

/// Gives `true` once the source is to be asked again.
pub(crate) type Again = Shared<BoxFuture<'static, bool>>;

/// A name of a SEARCH its source is to be asked `again` for.
pub(crate) struct Open {
    pub(crate) cid: u32,
    pub(crate) name: RecordName,
    pub(crate) again: Again,
}

impl Claims {
    pub(crate) fn new(source: DynSource) -> Self {
        Self {
            source,
            room: Arc::new(Semaphore::new(SEARCH_WORK_LIMIT)),
        }
    }

    #[cfg(tokio_backend)]
    pub(crate) fn source(&self) -> &DynSource {
        &self.source
    }

    /// The CIDs of `req` claimed for `requester` now, in request order.
    pub(crate) fn of(
        &self,
        req: &SearchRequest,
        requester: SocketAddr,
        reactor: &Reactor,
    ) -> Vec<u32> {
        self.decide(req, requester, reactor).0
    }

    /// The CIDs of `req` claimed for `requester` now, in request order, and
    /// the names left open, with what the answers leave behind spawned on
    /// `reactor`. A name listed under several CIDs is asked once, for all of
    /// them.
    pub(crate) fn decide(
        &self,
        req: &SearchRequest,
        requester: SocketAddr,
        reactor: &Reactor,
    ) -> (Vec<u32>, Vec<Open>) {
        let mut decided: HashMap<&RecordName, Claim> = HashMap::new();
        let (mut claimed, mut open) = (Vec::new(), Vec::new());
        for &(cid, ref name) in &req.queries {
            let claim = decided.entry(name);
            match claim.or_insert_with(|| self.ask(name, requester, reactor)) {
                Claim::Yes => claimed.push(cid),
                Claim::No => {}
                Claim::Later(again) => open.push(Open {
                    cid,
                    name: name.clone(),
                    again: again.clone(),
                }),
            }
        }
        (claimed, open)
    }

    pub(crate) fn ask(&self, name: &[u8], requester: SocketAddr, reactor: &Reactor) -> Claim {
        let again = AskAgain::default();
        let mut search = SearchContext::new(requester, reactor);
        search.again = Some(&again);
        if self.source.claims(name, &search) {
            return Claim::Yes;
        }
        let again = again.into_inner().unwrap_or_else(PoisonError::into_inner);
        if again.is_empty() {
            return Claim::No;
        }
        let again: FuturesUnordered<_> = again.into_iter().collect();
        let again = async move { again.any(std::future::ready).await };
        Claim::Later(again.boxed().shared())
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
    use std::sync::Arc;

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

    /// A name listed under two CIDs is asked of the source once, and both
    /// get its answer.
    #[test]
    fn a_name_under_two_cids_is_decided_once() {
        let source = Arc::new(HeldSource::default());
        let claims = Claims::new(source.clone());
        let req = request(&["HOLD:a", "HOLD:a"]);
        let requester = SocketAddr::from((Ipv4Addr::LOCALHOST, 5075));
        let reactor = super::super::blocking::tests::harness_reactor();

        assert_eq!(claims.of(&req, requester, &reactor), Vec::<u32>::new());
        assert_eq!(source.asks(b"HOLD:a"), 1);
        source.release.send_replace(true);
        assert_eq!(claims.of(&req, requester, &reactor), [1, 2]);
        assert_eq!(source.asks(b"HOLD:a"), 2);
    }

    /// An answer still to come is not claimed, and the server keeps nothing
    /// of it: the asking is dropped at once, and the next SEARCH asks anew.
    #[test]
    fn an_answer_still_to_come_is_dropped_and_asked_again() {
        let source = Arc::new(HeldSource::default());
        let claims = Claims::new(source.clone());
        let requester = SocketAddr::from((Ipv4Addr::LOCALHOST, 5075));
        let reactor = super::super::blocking::tests::harness_reactor();

        for asked in 1..=2 {
            assert_eq!(
                claims.of(&request(&["HOLD:a"]), requester, &reactor),
                Vec::<u32>::new()
            );
            assert_eq!(source.asks(b"HOLD:a"), asked);
            assert_eq!(source.waiting(), 0);
        }
    }
}

#[cfg(test)]
pub(crate) mod held {
    use super::*;
    use crate::server_native::source::{ChannelSource, MonitorStream, OpError};
    use parking_lot::Mutex;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Claims every name: one starting "HOLD:" once `release` holds true, one
    /// starting "LATER:" once `known` holds true for it, any other at once. A
    /// "LATER:" name `known` does not hold is to be asked again when `known`
    /// changes, and one starting "READY:" at once, each time; one starting
    /// "GONE:" is given up at once, and for one starting "PANIC:" that panics.
    /// Counts each name's asks, and the asks still waiting.
    #[derive(Default)]
    pub(crate) struct HeldSource {
        pub(crate) release: tokio::sync::watch::Sender<bool>,
        pub(crate) known: tokio::sync::watch::Sender<HashMap<Vec<u8>, bool>>,
        asks: Mutex<HashMap<Vec<u8>, usize>>,
        panics: bool,
        waiting: Arc<AtomicUsize>,
        at_ask: Mutex<HashMap<Vec<u8>, Box<dyn FnOnce() + Send>>>,
    }

    impl HeldSource {
        /// One that panics as for "PANIC:" whatever the name.
        pub(crate) fn panicking() -> Self {
            Self {
                panics: true,
                ..Self::default()
            }
        }

        /// Run `then` in the next ask for `name`, one starting "LATER:".
        pub(crate) fn at_ask(&self, name: &[u8], then: impl FnOnce() + Send + 'static) {
            self.at_ask.lock().insert(name.to_vec(), Box::new(then));
        }

        pub(crate) fn asks(&self, prefix: &[u8]) -> usize {
            let asks = self.asks.lock();
            asks.iter()
                .filter(|(name, _)| name.starts_with(prefix))
                .map(|(_, n)| n)
                .sum()
        }

        pub(crate) fn waiting(&self) -> usize {
            self.waiting.load(Ordering::Relaxed)
        }

        /// What became of looking `names` up.
        pub(crate) fn looked_up(&self, names: &[&str], found: bool) {
            self.known.send_modify(|known| {
                known.extend(names.iter().map(|name| (name.as_bytes().to_vec(), found)));
            });
        }
    }

    /// One ask waiting on `release`, counted until it is dropped.
    struct Waiting(Arc<AtomicUsize>);

    impl Waiting {
        fn new(waiting: &Arc<AtomicUsize>) -> Self {
            waiting.fetch_add(1, Ordering::Relaxed);
            Self(waiting.clone())
        }
    }

    impl Drop for Waiting {
        fn drop(&mut self) {
            self.0.fetch_sub(1, Ordering::Relaxed);
        }
    }

    impl ChannelSource for HeldSource {
        fn list_pvs(&self) -> Vec<RecordName> {
            Vec::new()
        }
        fn claims(&self, name: &[u8], search: &SearchContext<'_>) -> bool {
            let ready = name.starts_with(b"READY:");
            if ready || name.starts_with(b"GONE:") {
                *self.asks.lock().entry(name.to_vec()).or_default() += 1;
                search.ask_again(std::future::ready(ready));
                return false;
            }
            if self.panics || name.starts_with(b"PANIC:") {
                let waiting = Waiting::new(&self.waiting);
                search.ask_again(async move {
                    let _waiting = waiting;
                    panic!("the source's own fault")
                });
                return false;
            }
            if !name.starts_with(b"LATER:") {
                let mut answer = std::pin::pin!(self.searchable_from(name, search.requester()));
                return crate::server_native::search_work::poll_now(&mut answer)
                    == std::task::Poll::Ready(true);
            }
            *self.asks.lock().entry(name.to_vec()).or_default() += 1;
            let then = self.at_ask.lock().remove(name);
            if let Some(then) = then {
                then();
            }
            let mut known = self.known.subscribe();
            let found = known.borrow_and_update().get(name).copied();
            if found.is_none() {
                search.ask_again(async move { known.changed().await.is_ok() });
            }
            found == Some(true)
        }
        async fn has_pv(&self, _name: &[u8]) -> bool {
            false
        }
        async fn searchable(&self, name: &[u8]) -> bool {
            <Self as ChannelSource>::searchable_from(self, name, SocketAddr::from(([0; 4], 0)))
                .await
        }
        async fn searchable_from(&self, name: &[u8], _requester: SocketAddr) -> bool {
            *self.asks.lock().entry(name.to_vec()).or_default() += 1;
            if name.starts_with(b"HOLD:") {
                let _waiting = Waiting::new(&self.waiting);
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
