//! Public `PvaClient` facade.
//!
//! Built on top of:
//!
//! - [`super::search_engine::SearchEngine`] — single background task,
//!   handles SEARCH retry backoff + beacon listening.
//! - [`super::channel::ConnectionPool`] — shared `ServerConn` per server
//!   address, with full handshake + heartbeat + auto-shutdown.
//! - [`super::channel::Channel`] — per-PV state machine (Searching →
//!   Connecting → Active → Reconnecting). Multiple ops share a single
//!   channel instance.
//! - [`super::ops_v2`] — GET / PUT / MONITOR / RPC; MONITOR transparently
//!   re-issues INIT + START on every reconnect.

// (1 search-timeout test gated out on the exec backend below; §4.2 UDP search,
// stage 3.)

use std::collections::HashMap;
use std::net::SocketAddr;
use std::num::NonZeroU64;
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::task::{Period, Reactor};

use parking_lot::{Mutex, RwLock};

use crate::auth::{ClientTls, TlsClientConfig, TlsConfigError};
use crate::error::{PvaError, PvaResult};
use crate::pvdata::{FieldDesc, PvField, RpcReply};

use super::channel::{
    Channel, ClientThread, ConnectCb, ConnectionPool, Connector, OwedPut, Resolver,
};
use super::login::Login;
use super::ops_v2::{
    self, MonitorConnEvent, MonitorEvent, MonitorEventMask, OneShotOp, PutClaim, PutEnd, PutOp,
    PutSession, RpcArg, RpcOp, SubscriptionHandle, monitor_values, op_get_value, op_monitor_events,
    op_monitor_handle, op_monitor_raw_frames_handle, op_monitor_raw_frames_handle_with_request,
    op_put, op_rpc, op_rpc_open, op_rpc_with_request_value, run_in_place, sentinel_all_fields,
    take_cached_get, warm_exec_reply,
};
use super::put_line::{PutLines, PutPlace, Taken};
use super::search_engine::{ClientSearchConfig, IgnoreGuids, NameServerConfig, SearchEngine};

/// The empty pvRequest pvxs sends by default for a parameterless RPC
/// (`pvRequest()` — an empty top-level structure). Used as the RPC
/// INIT payload when the caller expresses a top-level null DATA
/// argument; an empty pvRequest selects all fields server-side and is
/// inert for RPC, which projects no fields.
fn empty_pv_request() -> (FieldDesc, PvField) {
    (
        FieldDesc::Structure {
            struct_id: String::new(),
            fields: Vec::new().into(),
        },
        PvField::Structure(crate::pvdata::PvStructure::new("")),
    )
}

#[derive(Debug, Clone)]
pub struct PvGetResult {
    pub pv_name: String,
    pub value: PvField,
    pub introspection: FieldDesc,
    pub server_addr: SocketAddr,
}

impl PvGetResult {
    fn of(pv_name: &str, read: super::ops_v2::MarkedRead) -> Self {
        Self {
            pv_name: pv_name.to_string(),
            value: read.value,
            introspection: Arc::unwrap_or_clone(read.desc),
            server_addr: read.server_addr,
        }
    }
}

/// A single `pvinfo` describe result: the channel's introspection, the
/// server that replied, and the server's verified X.509 identity (the
/// credentials pvxs `pvxinfo -v` prints; `None` for a plain `pva://`
/// connection). Names the shape returned per-PV by the concurrent
/// [`PvaClient::pvinfo_many_full_with_credentials`] batch.
pub type PvInfoResult = (FieldDesc, SocketAddr, Option<crate::auth::X509Credentials>);

/// Records that this `PvaClient`'s upstream credentials are a
/// gateway-asserted identity derived from a *downstream* connection
/// that authenticated with a method this client cannot forward
/// verbatim on the wire.
///
/// the pvAccess CONNECTION_VALIDATION handshake only carries
/// the `ca` / `anonymous` auth methods (pvxs `clientconn.cpp:217-305`
/// — `handle_CONNECTION_VALIDATION` selects only `"ca"` / `"anonymous"`
/// and the `ca` credential carries solely `user` + `host`). There is
/// no wire method that forwards an `x509` method or its certificate
/// `AUTHORITY` upstream. A PVA-to-PVA gateway therefore cannot be
/// transparent for those: it converts the downstream identity into a
/// CA-style assertion (`user` = downstream account).
///
/// This struct makes that conversion *explicit and visible* instead
/// of silently indistinguishable from a native `ca` client: it pins
/// the original downstream `method` and certificate `authority` to
/// the client so audit/diagnostic output records that the upstream
/// `ca` credentials are a gateway assertion, not a first-party `ca`
/// login.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AssertedIdentity {
    /// The auth method the downstream peer actually used
    /// (`"x509"`, `"ca"`, `"anonymous"`, ...). When this differs
    /// from `"ca"` the upstream `ca` credential is an assertion,
    /// not a verbatim forward.
    pub downstream_method: String,
    /// The certificate authority CommonName for an `x509` downstream
    /// method (ACF `AUTHORITY(...)` scope). Empty for non-TLS
    /// downstream methods.
    pub downstream_authority: String,
}

/// Builder for [`PvaClient`].
#[derive(Clone)]
pub struct PvaClientBuilder {
    timeout: Duration,
    server_addr: Option<SocketAddr>,
    /// Shared with every circuit of the client built from it.
    login: Arc<Login>,
    /// Default monitor pipeline window. `0` (the default) means the
    /// default monitor is **non-pipelined**, matching pvxs
    /// `MonitorBuilder` (`clientmon.cpp:50` — `pipeline=false`): the INIT
    /// is a plain `0x08` with no credit trailer and the server free-flows
    /// (squashing on overrun). Pipelining is opt-in, either via
    /// [`PvaClientBuilder::pipeline_size`] or a pvRequest carrying
    /// `record._options.pipeline` (honored by
    /// `MonitorFlow::from_record_options`). A non-zero value here turns
    /// every default monitor into a credit-windowed pipelined subscription.
    pipeline_size: u32,
    /// An error when the environment names a keychain that cannot be loaded:
    /// the client then connects nowhere.
    tls: Result<ClientTls, Arc<TlsConfigError>>,
    name_servers: Vec<SocketAddr>,
    /// See [`Self::priority`]: nothing reads it.
    priority: u8,
    /// TCP idle timeout for client-side connections. After this long
    /// without traffic the client closes the virtual circuit. pvxs
    /// `Config::tcpTimeout = 40s` (client.h:1040).
    tcp_timeout: Duration,
    /// optional opt-in cap on a single inbound message's
    /// payload length. `None` (the default) is **unbounded**, matching
    /// pvxs, which keeps no client-side RX message-size limit. `Some(n)`
    /// drops any connection whose server announces a payload over `n`.
    max_message_size: Option<usize>,
    /// Per-client UDP SEARCH config (address list / auto-addr-list /
    /// broadcast & server ports, beacon sharing). Defaults to the
    /// `EPICS_PVA_*` environment (pvxs `Config::fromEnv`); a caller can
    /// override any field via [`PvaClientBuilder::addr_list`] et al. pva2pva
    /// treats these as UDP SEARCH targets on the broadcast port, distinct
    /// from the TCP [`Self::name_servers`].
    search_config: ClientSearchConfig,
}

impl PvaClientBuilder {
    pub fn new() -> Self {
        // pvxs `Config::fromEnv`: one read, so its warnings print once.
        let env = crate::config::env::Config::from_client_env();
        Self {
            timeout: Duration::from_secs(5),
            server_addr: None,
            login: Arc::new(Login::own(
                crate::auth::authnz_default_user(),
                crate::auth::authnz_default_host(),
            )),
            // pvxs default monitor is non-pipelined (clientmon.cpp:50
            // `pipeline=false`); pipelining is opt-in via the builder or
            // a pvRequest `record._options.pipeline`. See the field doc.
            pipeline_size: 0,
            tls: match crate::auth::load_client_config() {
                Ok(None) => Ok(ClientTls::Off),
                Ok(Some(tls)) => Ok(ClientTls::Offered(Arc::new(tls))),
                Err(e) => Err(Arc::new(e)),
            },
            name_servers: env.name_servers.clone(),
            priority: 0,
            tcp_timeout: env.enforced_tcp_timeout(),
            max_message_size: None,
            search_config: ClientSearchConfig::from_config(&env),
        }
    }

    /// Has no effect, as pvxs `CommonBuilder::priority(int)` (client.h:692)
    /// has none: the value is kept, clamped to 0..7, and neither the wire nor
    /// the socket's TOS byte carries it.
    pub fn priority(mut self, p: u8) -> Self {
        self.priority = p.min(7);
        self
    }

    /// Client-side TCP idle timeout. Mirrors pvxs `Config::tcpTimeout`.
    /// Default 40s. [`Self::build`] takes zero as 40 s and raises anything
    /// under 2 s to 2 s, as pvxs `Config::expand` does.
    pub fn tcp_timeout(mut self, d: Duration) -> Self {
        self.tcp_timeout = d;
        self
    }

    /// opt in to a hard cap on a single inbound message's
    /// payload length. By default the client is **unbounded** (pvxs
    /// parity — pvxs keeps no client-side RX message-size limit), since
    /// the streaming reader reserves memory only in step with the bytes
    /// that arrive, under the heartbeat/operation deadlines. Call this only for a
    /// hardened client that should reject (and drop) any server header
    /// announcing more than `cap` bytes.
    pub fn max_message_size(mut self, cap: usize) -> Self {
        self.max_message_size = Some(cap);
        self
    }

    /// Receive beacons through the process's shared collectors, pvxs
    /// `Config::overrideShareUDP` (client.h:1085), which shares the UDP
    /// manager (`udp_collector.cpp:618-637`) and nothing else: the client
    /// keeps its own search sockets, search ring and name servers.
    pub fn share_udp(mut self, share: bool) -> Self {
        self.search_config.share_udp = share;
        self
    }

    /// Configure TCP name servers — pvxs `EPICS_PVA_NAME_SERVERS`
    /// equivalent. The client maintains a persistent TCP connection to each
    /// entry and sends SEARCH frames over it; SEARCH_RESPONSE can redirect
    /// to a different server (gateway redirect case) or to the NS itself
    /// (gateway self-serve case). Replaces any list parsed from env at
    /// `new()` time.
    pub fn name_servers(mut self, servers: Vec<SocketAddr>) -> Self {
        self.name_servers = servers;
        self
    }

    /// Per-client UDP SEARCH destinations — pvxs `Config::addressList`
    /// ("addresses to which search requests will be sent", client.h:1011-1017).
    /// A client's address list is the set of targets that SEARCH datagrams are
    /// sent to on the broadcast port, NOT TCP name servers (those are a
    /// separate `Config::nameServers`, client.h:1024-1027 → [`Self::name_servers`]).
    /// Each [`crate::config::Endpoint`] keeps any `@iface` multicast modifier
    /// so a `224.0.2.3@eth0` group is joined on the right interface. Replaces
    /// the list parsed from `EPICS_PVA_ADDR_LIST` at `new()`.
    pub fn addr_list(mut self, addr_list: Vec<crate::config::Endpoint>) -> Self {
        self.search_config.addr_list = addr_list;
        self
    }

    /// Toggle auto-address-list expansion — pvxs `Config::autoAddrList`
    /// (client.h:1035-1036, "extend the addressList with local interface
    /// broadcast addresses"). When true (the default from
    /// `EPICS_PVA_AUTO_ADDR_LIST`), per-NIC directed broadcasts are added to
    /// the SEARCH targets.
    pub fn auto_addr_list(mut self, enabled: bool) -> Self {
        self.search_config.auto_addr_list = enabled;
        self
    }

    /// UDP SEARCH / beacon port — pvxs `Config::udp_port` (client.h:1029-1030,
    /// `EPICS_PVA_BROADCAST_PORT`, default 5076). The port SEARCH datagrams are
    /// sent to and beacons received on.
    pub fn broadcast_port(mut self, port: u16) -> Self {
        self.search_config.broadcast_port = port;
        self
    }

    /// The server TCP port [`PvaClient::config`] reports, pvxs
    /// `Config::tcp_port` (client.h:1031-1033, `EPICS_PVA_SERVER_PORT`, default
    /// 5075). Neither a search nor a connect reads it: a UDP reply that names
    /// no port is dialled at port 0, as pvxs `procSearchReply` does, and an
    /// `EPICS_PVA_NAME_SERVERS` entry without a port has taken the
    /// environment's.
    pub fn server_port(mut self, port: u16) -> Self {
        self.search_config.server_port = port;
        self
    }

    /// Enable TLS for every connection. Pass an `Arc<TlsClientConfig>`
    /// from `crate::auth::load_client_config()` (or built from
    /// scratch via `rustls`). Replaces what [`Self::new`] loaded from the
    /// environment, which only offers TLS: a server that answers with plain
    /// `tcp` is still reached. TLS sessions are not resumed, whatever the
    /// config's `resumption` says, so every circuit verifies its server.
    pub fn with_tls(mut self, tls: Arc<TlsClientConfig>) -> Self {
        self.tls = Ok(ClientTls::Required(tls));
        self
    }

    pub fn timeout(mut self, t: Duration) -> Self {
        self.timeout = t;
        self
    }

    pub fn server_addr(mut self, addr: SocketAddr) -> Self {
        self.server_addr = Some(addr);
        self
    }

    pub fn user(mut self, user: impl Into<epics_base_rs::types::PvString>) -> Self {
        if let Some(account) = Arc::make_mut(&mut self.login).account_mut() {
            account.user = user.into();
        }
        self
    }

    pub fn host(mut self, host: impl Into<epics_base_rs::types::PvString>) -> Self {
        if let Some(account) = Arc::make_mut(&mut self.login).account_mut() {
            account.host = host.into();
        }
        self
    }

    /// declare that this client's `user`/`host` credentials are
    /// a gateway assertion derived from a downstream peer that
    /// authenticated with `downstream_method`. When the downstream
    /// method is not `"ca"` the upstream `ca` credential cannot be a
    /// verbatim forward — the pvAccess wire has no method for `x509`
    /// or its certificate `AUTHORITY` (pvxs `clientconn.cpp:217-305`).
    /// The recorded identity is surfaced through
    /// [`PvaClient::asserted_identity`] for audit/diagnostic output so
    /// the conversion is explicit, not silently indistinguishable from
    /// a first-party `ca` login.
    ///
    /// Over TLS the client presents no certificate, as a server would take
    /// that certificate's name over `user`. A server that requires one
    /// (`client_cert=require`) refuses the client.
    pub fn asserted_identity(mut self, id: AssertedIdentity) -> Self {
        self.login = Arc::new(Arc::unwrap_or_clone(self.login).asserted_by(id));
        self
    }

    /// Opt into pipelined (credit-windowed) monitors with window `n`
    /// (one ACK per `n/2` events). Default `0` = non-pipelined, matching
    /// pvxs; a pvRequest `record._options.pipeline` opts in per-request.
    pub fn pipeline_size(mut self, n: u32) -> Self {
        self.pipeline_size = n;
        self
    }

    /// When the environment names a TLS keychain that cannot be loaded, every
    /// operation of the client fails with the reason; [`Self::try_build`]
    /// reports it at once.
    pub fn build(self) -> PvaClient {
        self.build_on(None, IgnoreGuids::default())
    }

    /// [`Self::build`], or why the client could connect to nothing.
    pub fn try_build(self) -> PvaResult<PvaClient> {
        let client = self.build();
        client.inner.config.client_tls()?;
        Ok(client)
    }

    /// Builds a client that searches with `search`, or with an engine of its
    /// own that reads `ignore_guids`.
    fn build_on(
        mut self,
        search: Option<Arc<SharedSearch>>,
        ignore_guids: IgnoreGuids,
    ) -> PvaClient {
        self.tcp_timeout = crate::config::env::enforced_timeout(self.tcp_timeout.as_secs_f64());
        // pvxs `ContextImpl`'s `SockAttach` (`clientimpl.h:234`).
        crate::sock_attach::can_ipv6();
        let pool = ConnectionPool::new();
        self.tls = self.tls.map(|tls| self.login.tls(tls));
        if let Ok(tls) = &self.tls {
            pool.set_client_tls(tls.clone());
        }
        // thread the opt-in cap into the pool so every dialed
        // connection enforces it (default `None` = unbounded).
        pool.set_max_message_size(self.max_message_size);
        let threads = Arc::new(ClientThreads(pool.clone()));
        let search = search.unwrap_or_else(|| {
            Arc::new(SharedSearch {
                engine: tokio::sync::OnceCell::new(),
                config: self.clone(),
                ignore_guids: ignore_guids.clone(),
                threads: threads.clone(),
            })
        });
        PvaClient {
            inner: Arc::new(ClientInner {
                pool,
                channels: RwLock::new(HashMap::new()),
                put_lines: Arc::default(),
                ignore_guids,
                search: Mutex::new(Some(search)),
                threads: Mutex::new(Some(threads)),
                cache_cleaner: std::sync::Once::new(),
                closing: std::sync::Once::new(),
                config: self,
            }),
        }
    }
}

impl PvaClientBuilder {
    /// What the client does about TLS. Every path that opens a socket asks
    /// first, so a keychain that cannot be loaded never means plaintext.
    fn client_tls(&self) -> PvaResult<&ClientTls> {
        self.tls
            .as_ref()
            .map_err(|e| PvaError::InvalidValue(format!("TLS configuration: {e}")))
    }
}

impl Default for PvaClientBuilder {
    fn default() -> Self {
        Self::new()
    }
}

/// What a client and every client derived from it search with: one engine,
/// started by the first of them to search and ended with the last, so that a
/// gateway's client per user costs no search sockets.
struct SharedSearch {
    engine: tokio::sync::OnceCell<SearchEngine>,
    /// Of the client the others derive from: its name-server connections carry
    /// that client's login and certificate, whoever searches.
    config: PvaClientBuilder,
    /// [`PvaClient::ignore_server_guids`]'s list, which `engine` reads from
    /// its start.
    ignore_guids: IgnoreGuids,
    /// Of the same client: `engine` runs on its task thread, which so outlives
    /// its close.
    threads: Arc<ClientThreads>,
}

impl SharedSearch {
    /// One spawn for all, as pvxs's one `ContextImpl`: concurrent first
    /// callers wait on it rather than each binding sockets.
    async fn engine(&self) -> PvaResult<SearchEngine> {
        let tls = self.config.client_tls()?;
        // The engine's ring, its UDP receive loop and its name-server
        // connections are reactor-bound tasks that outlive this call, and the
        // builder that produced the client is a plain `fn` with no executor to
        // take the capability from.
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("the search engine is built on the client's executor");
        let reactor = self.threads.0.bind(reactor)?;
        // The engine carries the CA credentials, as TCP name-server handshakes
        // authenticate (pvxs has no name-server auth exception,
        // clientconn.cpp:215-263), and the client's UDP-search config, so a
        // caller's `addr_list` / ports drive the SEARCH path instead of the
        // process environment.
        self.engine
            .get_or_try_init(|| {
                SearchEngine::spawn_for_client(
                    &reactor,
                    self.config.search_config.clone(),
                    NameServerConfig {
                        addrs: self.config.name_servers.clone(),
                        login: self.config.login.clone(),
                        tcp_timeout: self.config.tcp_timeout,
                    },
                    tls.clone(),
                    self.ignore_guids.clone(),
                )
            })
            .await
            .cloned()
    }
}

impl Drop for SharedSearch {
    fn drop(&mut self) {
        if let Some(engine) = self.engine.get() {
            engine.close();
        }
    }
}

/// A hold on a client's threads, released once the client has closed and the
/// engine they run for the clients derived from it has ended.
struct ClientThreads(Arc<ConnectionPool>);

impl Drop for ClientThreads {
    fn drop(&mut self) {
        self.0.release_threads();
    }
}

struct ClientInner {
    /// The builder this client was built from, whole: what a client derived
    /// from this one (`with_asserted_identity`) starts from, so it carries
    /// every setting, one added later included.
    config: PvaClientBuilder,
    pool: Arc<ConnectionPool>,
    channels: RwLock<HashMap<String, CacheEntry>>,
    /// Never locked around `channels`, as a channel's end locks it.
    put_lines: Arc<PutLines>,
    /// None once closed.
    search: Mutex<Option<Arc<SharedSearch>>>,
    /// None once closed.
    threads: Mutex<Option<Arc<ClientThreads>>>,
    /// [`SharedSearch::ignore_guids`], for a call after close too.
    ignore_guids: IgnoreGuids,
    /// Spawns the periodic [`cache_clean_loop`] exactly once, on the first
    /// channel cached. Deferred to the first cache insert (rather than
    /// `build()`) so the sync builder never requires a Tokio runtime, mirroring
    /// the lazy `search` engine spawn above; there is nothing to clean until a
    /// channel exists.
    cache_cleaner: std::sync::Once,
    /// Runs the teardown once, a concurrent close waiting for it to end, as
    /// pvxs runs close on its loop thread and blocks every caller on it
    /// (`client.cpp:698-700`).
    closing: std::sync::Once,
}

impl ClientInner {
    /// [`PvaClient::close`]'s teardown, run once. A teardown that panicked runs
    /// again rather than poisoning every later close, `Drop`'s included.
    fn close(&self) {
        self.closing.call_once_force(|_| self.teardown());
    }

    fn teardown(&self) {
        // pvxs `ContextImpl::close` (src/client.cpp:693-718) is the single
        // owner of terminal teardown: it moves out the channel and
        // connection maps and runs `Connection::cleanup()` on each
        // connection, which resets the socket and disconnects every channel
        // — existing operations are orphaned, not left running on a hidden
        // circuit. Clearing the maps alone is not enough: a live monitor
        // handle holds an `Arc<Channel>` and its subscription state holds
        // `(Arc<ServerConn>, sid, ioid)`, so dropping the maps leaves the
        // monitor receiving data and the TCP circuit alive until that handle
        // is separately dropped or the peer disconnects.
        //
        // Collect the cached channels under the lock, release it, then
        // `close()` each so the `set_state(Closed)` transition (which
        // touches the connection router) never runs while the channel-map
        // lock is held.
        let mut channels: Vec<Arc<Channel>> = {
            let mut map = self.channels.write();
            map.drain().map(|(_, e)| e.chan).collect()
        };
        // `pool.clear()` closes every pooled connection (waking active
        // monitor streams via the router drain) before dropping the map and
        // setting the shutdown gate. It goes first, as pvxs cleans up each
        // connection before it drops the channels, so no channel sends a
        // DESTROY_CHANNEL on a circuit about to close.
        self.pool.clear();
        // The last client to let go of the engine ends it.
        drop(self.search.lock().take());
        // A forced-server channel a `connect()` holds is not in the map. Each
        // channel's close tells its connectors it is down.
        channels.extend(self.pool.take_watched());
        for ch in channels {
            ch.close();
        }
    }

    /// Lets go of the client's threads, which run on for a search engine that
    /// a client derived from this one still uses.
    fn release_threads(&self) {
        drop(self.threads.lock().take());
    }
}

impl Drop for ClientInner {
    fn drop(&mut self) {
        self.close();
        self.release_threads();
    }
}

/// Interval between automatic channel-cache sweeps. pvxs enables a
/// per-`ContextImpl` `cacheCleaner` timer at `channelCacheCleanInterval{10,0}`
/// (src/client.cpp:57, 666) that runs `cacheClean("", Context::Clean)` over the
/// whole channel map so a long-lived client probing many PV names does not
/// retain every idle channel until the context is closed.
const CHANNEL_CACHE_CLEAN_INTERVAL: Period = Period::from_secs(NonZeroU64::new(10).unwrap());

/// How long [`PvaClient::close`] waits with none of the client's callbacks
/// returning.
const STALLED_CALLBACK: Duration = Duration::from_secs(10);

/// One channel-cache entry: the cached channel plus the GC's mark bit.
///
/// INVARIANT: `garbage` means "a `Clean` sweep has already seen this entry
/// unused". It is written in exactly two places — [`apply_cache_action`] sets
/// it, [`PvaClient::channel`] clears it on a cache hit — and the field is
/// private to this module, so no holder of an `Arc<Channel>` can reach it.
///
/// pvxs keeps the same bit on the `Channel` itself (`clientimpl.h:194`), where
/// every channel holder can write it, and the bug `928d572` fixed was a write
/// in the wrong place: `cacheClean` set `garbage` *before* testing it, so the
/// mark always read as already-set and every idle channel was swept on the
/// first pass that saw it rather than the second. Keeping the bit with the
/// cache entry is why that shape cannot be written here.
struct CacheEntry {
    chan: Arc<Channel>,
    garbage: bool,
}

impl CacheEntry {
    /// A freshly cached channel is never born marked — it is in use by the
    /// caller that just built it.
    fn new(chan: Arc<Channel>) -> Self {
        Self {
            chan,
            garbage: false,
        }
    }
}

/// Apply a [`CacheAction`] to the channel map, returning the channels that were
/// removed so the caller can disconnect `Disconnect`ed ones after releasing the
/// map lock. An empty `pv_name` is the pvxs wildcard over every cached name
/// (src/client.cpp:1341-1348). `Clean` keeps channels that still have a live
/// external reference (`Arc::strong_count > 1`, the analog of pvxs
/// `use_count > 1`); `Drop`/`Disconnect` remove unconditionally
/// (src/client.cpp:1350-1366).
fn apply_cache_action(
    chans: &mut HashMap<String, CacheEntry>,
    pv_name: &str,
    action: CacheAction,
) -> Vec<Arc<Channel>> {
    let names: Vec<String> = if pv_name.is_empty() {
        chans.keys().cloned().collect()
    } else {
        vec![pv_name.to_string()]
    };
    let mut removed = Vec::new();
    for name in names {
        if action == CacheAction::Clean {
            if let Some(e) = chans.get_mut(&name) {
                // The map's own `Arc` is the single expected reference; any
                // extra clone means an in-use channel that `Clean` preserves.
                if Arc::strong_count(&e.chan) > 1 {
                    continue;
                }
                // Unused, but this is only the first sweep to see it that way:
                // mark and let the next one collect it. The grace is what makes
                // a reconnect-in-a-loop client reuse its channel instead of
                // re-searching for it, since `channel()` clears the mark on the
                // way out of the cache.
                if !e.garbage {
                    e.garbage = true;
                    continue;
                }
            }
        }
        if let Some(e) = chans.remove(&name) {
            removed.push(e.chan);
        }
    }
    removed
}

/// Cache-maintenance action for [`PvaClient::cache_clear_action`]. Mirrors
/// pvxs `Context::cacheAction` (client.h:576-591), which distinguishes three
/// behaviors that a single string-only `cache_clear` could not express.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CacheAction {
    /// Remove only channels that are no longer in use (no live external
    /// `Arc<Channel>` beyond the cache's own, i.e. `use_count <= 1`), leaving
    /// in-use channels connected and reusable. pvxs default (src/client.cpp:1350-1357).
    #[default]
    Clean,
    /// Remove channels unconditionally so they will not be reused, but leave
    /// any in-progress operations running on the detached channel
    /// (src/client.cpp:1358-1366).
    Drop,
    /// Like [`CacheAction::Drop`], and additionally disconnect each removed
    /// channel, as pvxs `trash->disconnect(trash)` does (src/client.cpp:1367-1369):
    /// its operations see the disconnect and run again on that channel, which
    /// connects anew; a monitor resubscribes.
    Disconnect,
}

/// Background channel-cache GC. Mirrors the pvxs `cacheCleaner` timer callback
/// `cacheClean("", Context::Clean)` (src/client.cpp:666, 1339-1383): every `period`
/// it removes cached channels whose only owner is the cache itself
/// (`Arc::strong_count == 1`, the analog of pvxs `use_count <= 1`), leaving
/// in-use channels connected and reusable.
///
/// Lifetime: the task holds a `Weak<ClientInner>`, so it never keeps the
/// context alive. It exits when the last [`PvaClient`] clone is dropped
/// (`upgrade()` fails) or after [`PvaClient::close`] sets the `ConnectionPool`
/// shutdown gate. Unlike pvxs, which removes the timer synchronously in
/// `ContextImpl::close` (src/client.cpp:693-725), the Rust task exits on its next
/// tick — the same idle-until-observed divergence already documented for the
/// search-engine timer in [`PvaClient::close`]; it does no work in the interim
/// (the shutdown gate short-circuits the sweep and `close()` already drained
/// the map).
///
/// It never spawns the search engine: pvxs `cacheClean` touches only the
/// channel map, so a direct-server client that never resolves a name keeps no
/// engine. A `Clean`-removed channel has `strong_count == 1`, so no in-flight
/// op holds it; dropping it drops its search, which the engine reaps at its
/// next tick, as pvxs's `~Channel` leaves its bucket entry to `tickSearch`
/// (src/client.cpp:115-118, :205-207).
async fn cache_clean_loop(inner: std::sync::Weak<ClientInner>, period: Period) {
    // Through the seam so this loop runs on the RTEMS callback band as well as
    // the tokio runtime (stage 3). The seam ticker is `MissedTickBehavior::
    // Burst`, not `Delay`; for a periodic cache sweeper the two differ only in
    // how a *missed* deadline is made up (Burst fires the backlog immediately,
    // Delay spreads it) and the work is idempotent — an extra sweep removes
    // nothing a later one would have — so the distinction is immaterial here.
    let mut tick = epics_base_rs::runtime::task::interval(period);
    // pvxs arms the timer with `event_add(cacheCleaner, &channelCacheCleanInterval)`
    // (src/client.cpp:666), i.e. the first sweep fires after one interval, not at
    // startup. Consume the immediate first tick so the first real sweep is one
    // `period` away.
    tick.tick().await;
    loop {
        tick.tick().await;
        let Some(inner) = inner.upgrade() else {
            return; // last PvaClient clone dropped — nothing left to clean
        };
        if inner.pool.is_shutdown() {
            return; // close()d — terminal teardown already drained the cache
        }
        // Clean removes only channels whose sole reference is the map's own
        // Arc; the returned channels are dropped here. Clean never closes
        // in-use channels (src/client.cpp:1350-1357), so there is nothing to
        // close after releasing the lock.
        let _removed = {
            let mut chans = inner.channels.write();
            apply_cache_action(&mut chans, "", CacheAction::Clean)
        };
    }
}

#[derive(Clone)]
pub struct PvaClient {
    inner: Arc<ClientInner>,
}

impl std::fmt::Debug for PvaClient {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PvaClient")
            .field("timeout", &self.inner.config.timeout)
            .field("login", &self.inner.config.login)
            .finish()
    }
}

impl PvaClient {
    pub fn builder() -> PvaClientBuilder {
        PvaClientBuilder::new()
    }

    pub fn new() -> PvaResult<Self> {
        Self::builder().try_build()
    }

    /// the gateway-asserted downstream identity behind this
    /// client's credentials, if any. `None` for a first-party client.
    /// `Some` means the client's `ca` `user`/`host` are an assertion
    /// the gateway made on behalf of a downstream peer whose auth
    /// method could not be forwarded verbatim on the pvAccess wire.
    pub fn asserted_identity(&self) -> Option<&AssertedIdentity> {
        self.inner.config.login.asserted()
    }

    /// Derive a new client that reaches the **same upstream server over
    /// the same transport** as `self`, but presents a different
    /// (gateway-asserted) identity.
    ///
    /// A PVA gateway keeps one upstream client per
    /// distinct downstream credential so the upstream IOC's access
    /// security sees the real identity. Every such client must still
    /// resolve the *same* upstream — only `user` / `host` /
    /// `asserted_identity` change. Building a fresh
    /// `PvaClient::builder()` instead would drop the gateway's
    /// `server_addr` (and timeout / TLS / name-server config), so the
    /// derived client would fall back to UDP search and never reach a
    /// pinned or discovery-isolated upstream. This one starts from the
    /// builder `self` was built from, so every setting but the TLS
    /// certificate carries across
    /// ([`PvaClientBuilder::asserted_identity`]).
    ///
    /// It searches with `self`'s search engine, which lasts until the last
    /// client using it closes: it opens no search socket, shares `self`'s
    /// [`Self::ignore_server_guids`] list, and a connection to a TCP name
    /// server keeps `self`'s login and certificate, naming neither `user` nor
    /// `host`.
    pub fn with_asserted_identity(
        &self,
        user: impl Into<epics_base_rs::types::PvString>,
        host: impl Into<epics_base_rs::types::PvString>,
        asserted: AssertedIdentity,
    ) -> PvaClient {
        self.logging_in_as(Login::own(user, host).asserted_by(asserted))
    }

    /// [`Self::with_asserted_identity`] for a downstream peer that has no
    /// account: the client logs in to the servers of its channels with the
    /// `anonymous` method and presents no TLS certificate. A server
    /// that offers only `ca` is sent `anonymous` all the same: a `ca` login
    /// would claim an account.
    pub fn with_anonymous_identity(&self, asserted: AssertedIdentity) -> PvaClient {
        self.logging_in_as(Login::Anonymous(asserted))
    }

    fn logging_in_as(&self, login: Login) -> PvaClient {
        let config = PvaClientBuilder {
            login: Arc::new(login),
            ..self.inner.config.clone()
        };
        // A closed client has no engine left to share.
        let search = self.inner.search.lock().clone();
        config.build_on(search, self.inner.ignore_guids.clone())
    }

    /// Backwards-compatible: targets a specific TCP port (UDP ignored —
    /// search uses the standard port machinery).
    pub fn with_ports(_udp_port: u16, tcp_port: u16) -> Self {
        let server_addr = SocketAddr::new(
            std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST),
            tcp_port,
        );
        Self::builder().server_addr(server_addr).build()
    }

    /// This client's effective configuration, pvxs `Context::config()`
    /// (`client.cpp:418-421`): the values it was built with, `expand()`ed as
    /// `ContextImpl::effective` is (`client.cpp:543-547`). Built from the
    /// client's own fields, so a readback never re-reads the environment.
    pub fn config(&self) -> crate::config::env::Config {
        let search = &self.inner.config.search_config;
        let mut cfg = crate::config::env::Config {
            udp_port: search.broadcast_port,
            tcp_port: search.server_port,
            auto_addr_list: search.auto_addr_list,
            auto_beacon: false,
            interfaces: search.interfaces.clone(),
            address_list: search.addr_list.clone(),
            name_servers: self.inner.config.name_servers.clone(),
            beacon_destinations: Vec::new(),
            ignore_addrs: Vec::new(),
            tcp_timeout: self.inner.config.tcp_timeout.as_secs_f64(),
        };
        cfg.expand_client();
        cfg
    }

    /// The engine this client searches with, started on first use. A client
    /// bound to one server (`server_addr`) searches for nothing and has none.
    async fn search_engine(&self) -> PvaResult<Option<SearchEngine>> {
        self.inner.config.client_tls()?;
        if self.inner.config.server_addr.is_some() {
            return Ok(None);
        }
        // Held to the end: the engine started by a call that raced `close`
        // stops as this is dropped.
        let search = self.inner.search.lock().clone();
        let search = search.ok_or_else(super::channel::context_closed)?;
        search.engine().await.map(Some)
    }

    pub(crate) async fn channel(&self, pv_name: &str) -> PvaResult<Arc<Channel>> {
        self.channel_with_forced(pv_name, None).await
    }

    /// [`Channel::is_found`] of the client's channel to `pv_name`; false with
    /// none.
    pub(crate) fn is_found(&self, pv_name: &str) -> bool {
        let channels = self.inner.channels.read();
        channels.get(pv_name).is_some_and(|e| e.chan.is_found())
    }

    /// The client's channel to `pv_name`, if it has one.
    fn cached_channel(&self, pv_name: &str) -> Option<Arc<Channel>> {
        // A hit is use, so it clears the GC mark — pvxs `Channel::build`
        // does the same on its cache hit (`client.cpp:364-367`). Taking the
        // write lock for the read is what keeps the clear and the lookup one
        // operation: a `Clean` sweep cannot land between them and collect
        // the entry this caller is about to return.
        let mut chans = self.inner.channels.write();
        let entry = chans.get_mut(pv_name)?;
        entry.garbage = false;
        Some(entry.chan.clone())
    }

    /// The one-call put `op`: in the future of a put, as its place among the
    /// puts to `pv_name` is taken in this call, before anything is awaited.
    fn put(
        &self,
        pv_name: &str,
        op: impl OneShotOp<Out = ()>,
    ) -> impl Future<Output = PvaResult<()>> {
        let (ch, place) = self.take_place(pv_name, Taken::AtFirstPoll);
        self.put_in(pv_name, ch, place, op)
    }

    /// A place among the puts to `pv_name`, and its channel if there is one.
    fn take_place(&self, pv_name: &str, taken: Taken) -> (Option<Arc<Channel>>, PutPlace) {
        let ch = self.cached_channel(pv_name);
        let take = |line| PutPlace::take(line, self.inner.config.timeout, taken);
        let place = match &ch {
            Some(ch) => take(&ch.put_line),
            None => take(&self.inner.put_lines.of(pv_name)),
        };
        (ch, place)
    }

    async fn put_in(
        &self,
        pv_name: &str,
        ch: Option<Arc<Channel>>,
        place: PutPlace,
        op: impl OneShotOp<Out = ()>,
    ) -> PvaResult<()> {
        let ch = match ch {
            Some(ch) => {
                self.may_use_channel(pv_name)?;
                ch
            }
            None => self.channel(pv_name).await?,
        };
        run_in_place(&ch, self.inner.config.timeout, op, &place).await
    }

    /// The gate of every channel this client hands out, new or not, and the
    /// reactor a new one is built on.
    fn may_use_channel(&self, pv_name: &str) -> PvaResult<Reactor> {
        // pvxs adab53e (2025-10): reject empty PV names at the
        // builder boundary instead of letting them flow through
        // SEARCH and surface as a confusing late-stage timeout.
        if pv_name.is_empty() {
            return Err(PvaError::InvalidValue("empty channel name".into()));
        }
        self.inner.config.client_tls()?;
        // Closed-context gate. pvxs `Channel::build()` refuses to
        // construct a channel once the context has left `Running`,
        // throwing "Context close()d" (src/client.cpp:349-352). `close()`
        // sets the single owner of that state — the per-client
        // `ConnectionPool` shutdown flag (via `pool.clear()`); every
        // channel factory routes through here, so this one gate makes
        // post-close GET/PUT/MONITOR/CONNECT all fail rather than
        // silently re-resolving and opening fresh sockets.
        if self.inner.pool.is_shutdown() {
            return Err(super::channel::context_closed());
        }
        // The one mint on the client path. `PvaClientBuilder::build` is a
        // plain `fn` that may run before any executor exists, so the client
        // cannot hold the capability; every channel is built from here,
        // inside `async`, and carries it from then on.
        self.inner.pool.bind(
            Reactor::current().expect("channel construction is awaited on the client's executor"),
        )
    }

    async fn channel_with_forced(
        &self,
        pv_name: &str,
        forced: Option<SocketAddr>,
    ) -> PvaResult<Arc<Channel>> {
        let reactor = self.may_use_channel(pv_name)?;
        // Forced-server channels skip the cache entirely — pinning is a
        // per-call request, not a global property of the PV name.
        if forced.is_none() {
            if let Some(ch) = self.cached_channel(pv_name) {
                return Ok(ch);
            }
        }

        let direct = forced.or(self.inner.config.server_addr);
        let resolver = if let Some(addr) = direct {
            // Direct-server mode: no UDP search at all. Channel will go
            // straight to Connecting → Active using `addr`. Used for
            // both PvaClient-wide `server_addr` and per-channel
            // `forced_server` overrides (pvxs ConnectBuilder::server).
            Resolver::Direct(addr)
        } else {
            let search = self
                .search_engine()
                .await?
                .expect("a client with no server_addr searches");
            Resolver::Search(search)
        };
        let put_line = match forced {
            Some(_) => Arc::default(),
            None => self.inner.put_lines.of(pv_name),
        };
        let ch = Arc::new(Channel::with_login(
            reactor.clone(),
            pv_name.to_string(),
            self.inner.config.login.clone(),
            self.inner.config.tcp_timeout,
            self.inner.pool.clone(),
            resolver,
            put_line,
        ));

        if forced.is_some() {
            return Ok(ch);
        }

        // First channel about to enter the cache: arm the periodic cache
        // cleaner (pvxs starts `cacheCleaner` at context construction,
        // src/client.cpp:666). Deferred to here so the cleaner holds a
        // `Weak<ClientInner>` and is spawned inside the Tokio runtime that
        // every channel op already runs in; `Once` guarantees a single task.
        self.inner.cache_cleaner.call_once(|| {
            reactor.spawn(cache_clean_loop(
                Arc::downgrade(&self.inner),
                CHANNEL_CACHE_CLEAN_INTERVAL,
            ));
        });

        let mut map = self.inner.channels.write();
        if let Some(existing) = map.get_mut(pv_name) {
            existing.garbage = false;
            return Ok(existing.chan.clone());
        }
        map.insert(pv_name.to_string(), CacheEntry::new(ch.clone()));
        Ok(ch)
    }

    /// Resolve `pv_name` against a specific server, bypassing UDP
    /// search and any cached search results. Mirrors pvxs
    /// `ConnectBuilder::server` (src/client.cpp:208) — the returned future
    /// performs a one-shot operation against the pinned server. Useful
    /// when a gateway or testing harness wants to direct an op to a
    /// known endpoint without affecting the cache for that PV name.
    pub async fn pvget_from(&self, pv_name: &str, server: SocketAddr) -> PvaResult<PvField> {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        op_get_value(&ch, self.inner.config.timeout).await
    }

    /// Same as [`Self::pvput`] but pins the operation to `server`.
    pub async fn pvput_to(
        &self,
        pv_name: &str,
        server: SocketAddr,
        value_str: &str,
    ) -> PvaResult<()> {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        op_put(&ch, value_str, self.inner.config.timeout).await
    }

    pub async fn pvget(&self, pv_name: &str) -> PvaResult<PvField> {
        let ch = self.channel(pv_name).await?;
        op_get_value(&ch, self.inner.config.timeout).await
    }

    /// [`Self::pvget`] keeping the reply's marked leaves — the GET a PVA
    /// gateway forwards, which must re-frame the readback downstream with
    /// the leaves the UPSTREAM assigned rather than a synthesised full mask
    /// (the decoder zero-fills one the op was never sent). See
    /// [`crate::client_native::ops_v2::MarkedRead`].
    pub async fn pvget_marked(
        &self,
        pv_name: &str,
    ) -> PvaResult<crate::client_native::ops_v2::MarkedRead> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_get_marked(&ch, &[], self.inner.config.timeout).await
    }

    /// [`Self::pvget_pv_field_with_request_value`] keeping the reply's marked
    /// leaves. See [`Self::pvget_marked`].
    pub async fn pvget_pv_field_with_request_value_marked(
        &self,
        pv_name: &str,
        pv_request: &crate::pvdata::PvField,
    ) -> PvaResult<crate::client_native::ops_v2::MarkedRead> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_get_raw_marked(&ch, pv_request, self.inner.config.timeout)
            .await
    }

    /// GET carrying the caller's decoded pvRequest (e.g. a PVA gateway's
    /// preserved `ChannelContext.pv_request`) rather than the default
    /// value-only request, returning `(introspection, value)`. The
    /// GET-side counterpart of [`Self::pvput_pv_field_with_request_value`]:
    /// the pvRequest — carrying field selection and provider create-time
    /// options such as `record._options.atomic` — is serialized in the
    /// connection's negotiated byte order and sent at GET INIT.
    ///
    /// pva2pva forwards the exact downstream pvRequest into
    /// `createChannelGet(..., pvRequest)` (`p2pApp/channel.cpp:109-115`), so
    /// upstream providers that interpret GET pvRequest options (e.g. pvxs
    /// QSRV group GET reading `record._options.atomic` from
    /// `getOperation->pvRequest()`, `groupsource.cpp:479-481`) see the
    /// downstream request; the default [`Self::pvget`] would drop it.
    pub async fn pvget_pv_field_with_request_value(
        &self,
        pv_name: &str,
        pv_request: &crate::pvdata::PvField,
    ) -> PvaResult<(FieldDesc, PvField)> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_get_raw(&ch, pv_request, self.inner.config.timeout).await
    }

    /// I-3: explicit "connect, then return" — wait for the named
    /// channel to reach `Active` state without issuing a GET/PUT/
    /// MONITOR. Mirrors pvxs `Context::connect(pvname)`. Useful
    /// when an application wants to validate that a PV resolves
    /// before kicking off real ops, or to pre-warm the connection
    /// pool. Returns the resolved server address.
    pub async fn pvconnect(&self, pv_name: &str) -> PvaResult<SocketAddr> {
        let ch = self.channel(pv_name).await?;
        // pvconnect is a one-shot user op (pvxs
        // `Context::connect(name)` waits up to the caller's timeout),
        // so bound the resolve through the single op-timeout owner —
        // never bare `ensure_active`, which would hang forever against
        // a never-existed PV now that the 200 ms inner cap is gone.
        let (server, _sid) = crate::client_native::ops_v2::ensure_active_with_op_timeout(
            &ch,
            self.inner.config.timeout,
        )
        .await?;
        Ok(server.addr)
    }

    /// I-3: same as [`Self::pvconnect`] but pinned to a specific
    /// upstream server (skips UDP search). Mirrors pvxs
    /// `ConnectBuilder::server(addr).exec()`.
    pub async fn pvconnect_from(&self, pv_name: &str, server: SocketAddr) -> PvaResult<SocketAddr> {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        // one-shot user op — bound through the op-timeout
        // owner (see `pvconnect`); a pinned-but-dead server must fail at
        // `op_timeout`, not hang.
        let (sc, _sid) = crate::client_native::ops_v2::ensure_active_with_op_timeout(
            &ch,
            self.inner.config.timeout,
        )
        .await?;
        Ok(sc.addr)
    }

    /// Typed `pvget` — returns the value already decoded into a Rust
    /// type that implements [`crate::nt::TypedNT`]. Most users get
    /// `T` from `#[derive(NTScalar)]` on their own struct.
    ///
    /// ```
    /// # use epics_pva_rs::{client_native::context::PvaClient, error::PvaResult};
    /// use epics_pva_rs::nt::{Alarm, TimeStamp, derive::NTScalar};
    ///
    /// #[derive(NTScalar)]
    /// struct MotorPos {
    ///     value: f64,
    ///     #[nt(meta)] alarm: Alarm,
    ///     #[nt(meta)] timestamp: TimeStamp,
    /// }
    ///
    /// # async fn example(client: PvaClient) -> PvaResult<()> {
    /// let pos: MotorPos = client.pvget_typed("MOTOR:VAL").await?;
    /// // built-in types work without a derive
    /// let temp: f64 = client.pvget_typed("OVEN:TEMP").await?;
    /// # Ok(())
    /// # }
    /// # use epics_pva_rs::{nt::{self, TypedNT}, pvdata::ScalarType};
    /// # let standard = nt::NTScalar::new(ScalarType::Double);
    /// # assert_eq!(MotorPos::descriptor(), standard.build());
    /// # MotorPos::from_pv_field(&standard.create()).unwrap();
    /// ```
    pub async fn pvget_typed<T: crate::nt::TypedNT>(&self, pv_name: &str) -> PvaResult<T> {
        let ch = self.channel(pv_name).await?;
        let v = op_get_value(&ch, self.inner.config.timeout).await?;
        T::from_pv_field(&v).map_err(|e| crate::error::PvaError::InvalidValue(e.to_string()))
    }

    /// Typed `pvput` — encodes the value via [`crate::nt::TypedNT`]
    /// and writes it to the target PV. Skips the string-form
    /// round-trip entirely; the typed shape is sent as-is, so a
    /// `f64` ends up on the wire as 8 bytes regardless of locale or
    /// Display formatting.
    pub async fn pvput_typed<T: crate::nt::TypedNT>(
        &self,
        pv_name: &str,
        value: &T,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::value_put(&value.to_pv_field()))
            .await
    }

    /// Like [`Self::pvput`] but takes a pre-built [`PvField`]. Skips
    /// the string-form round-trip — the value travels as-is on the
    /// wire, so a 1 M-element `ScalarArray<Double>` is one 8 MB
    /// memcpy rather than ~25 MB of `Display` allocations + 25 MB of
    /// pvput's parse-back. Used by pvalink OUT links where the
    /// EpicsValue → PvField shape is already known.
    pub async fn pvput_pv_field(
        &self,
        pv_name: &str,
        value: &crate::pvdata::PvField,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::value_put(value)).await
    }

    /// Typed `pvmonitor` — every wire event is decoded into `T`
    /// before the callback fires. Decode failures surface as
    /// [`crate::error::PvaError::InvalidValue`] and end the monitor.
    #[deprecated(
        note = "reports no disconnect, so a server that goes away leaves its last value standing; use `pvmonitor_events` and decode `MonitorEvent::Data`'s value with `T::from_pv_field`, whose request must select whole structures (`field(value,alarm)`, not `field(value,alarm.severity)`)"
    )]
    pub async fn pvmonitor_typed<T, F>(&self, pv_name: &str, callback: F) -> PvaResult<()>
    where
        T: crate::nt::TypedNT,
        F: FnMut(T) + Send + 'static,
    {
        self.monitor_typed(pv_name, callback).await
    }

    /// [`Self::pvmonitor_typed`]'s body, which its test calls.
    async fn monitor_typed<T, F>(&self, pv_name: &str, mut callback: F) -> PvaResult<()>
    where
        T: crate::nt::TypedNT,
        F: FnMut(T) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        let (failed, decode_error) = tokio::sync::oneshot::channel();
        let mut failed = Some(failed);
        let monitor = monitor_values(
            &ch,
            Vec::new(),
            None,
            crate::client_native::ops_v2::MonitorFlow::window(self.inner.config.pipeline_size),
            move |_desc, value| {
                let Some(tx) = failed.take() else {
                    return;
                };
                match T::from_pv_field(value) {
                    Ok(typed) => {
                        failed = Some(tx);
                        callback(typed);
                    }
                    Err(e) => {
                        let _ = tx.send(PvaError::InvalidValue(e.to_string()));
                    }
                }
            },
        );
        tokio::select! {
            biased;
            Ok(e) = decode_error => Err(e),
            end = monitor => end,
        }
    }

    /// Start a GET and return a [`PvaOperation`](crate::client_native::PvaOperation) handle the caller can
    /// `wait()` on or `cancel()`; another task interrupts that wait through
    /// [`interrupter()`](crate::client_native::PvaOperation::interrupter).
    /// pvxs `Operation` parity for callers that need to start now and
    /// wait later from a different context, or be able to cancel from
    /// outside the awaiting task.
    ///
    /// Drop semantics: dropping the handle aborts the spawned op.
    /// Wrap in `Arc<Mutex<>>` (or share via a channel) if you need to
    /// keep the op alive past the handle's local scope.
    pub fn start_get(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        pv_name: &str,
    ) -> crate::client_native::operation::PvaOperation<PvField> {
        let client = self.clone();
        let name = pv_name.to_string();
        crate::client_native::operation::PvaOperation::spawn(reactor, async move {
            client.pvget(&name).await
        })
    }

    /// Start a PUT and return a [`PvaOperation`](crate::client_native::PvaOperation) handle.
    ///
    /// It sends its value in the order of the calls, as [`Self::pvput`] says.
    pub fn start_put(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        pv_name: &str,
        value_str: &str,
    ) -> crate::client_native::operation::PvaOperation<()> {
        let client = self.clone();
        let name = pv_name.to_string();
        let val = value_str.to_string();
        let (ch, place) = self.take_place(pv_name, Taken::InCall);
        crate::client_native::operation::PvaOperation::spawn(reactor, async move {
            let op = ops_v2::plain_put(&val, None);
            client.put_in(&name, ch, place, op).await
        })
    }

    /// Start an RPC and return a [`PvaOperation`](crate::client_native::PvaOperation) handle.
    pub fn start_rpc(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        pv_name: &str,
        request_desc: FieldDesc,
        request_value: PvField,
    ) -> crate::client_native::operation::PvaOperation<RpcReply> {
        let client = self.clone();
        let name = pv_name.to_string();
        crate::client_native::operation::PvaOperation::spawn(reactor, async move {
            client.pvrpc(&name, &request_desc, &request_value).await
        })
    }

    /// `pvget` with a custom pvRequest (field selection + record
    /// options). Mirrors pvxs `Context::get(name).pvRequest(expr)`:
    ///
    /// ```ignore
    /// use epics_pva_rs::pv_request::PvRequestBuilder;
    ///
    /// let req = PvRequestBuilder::new()
    ///     .field("value")
    ///     .field("alarm.severity")
    ///     .record("queueSize", "8")
    ///     .build();
    /// let v = client.pvget_with_request("MY:PV", &req).await?;
    /// ```
    pub async fn pvget_with_request(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
    ) -> PvaResult<PvField> {
        Ok(self.pvget_with_request_full(pv_name, request).await?.value)
    }

    /// Like [`Self::pvget_with_request`] but returns the full
    /// [`PvGetResult`] (value **plus** the response introspection and
    /// the answering server) so callers can format the result with the
    /// descriptor the GET actually negotiated — the parity-correct path
    /// for `pvget -r '<pvRequest>'`, where `record[...]` options and
    /// server-side `_filter` chains must reach the server verbatim
    /// rather than being reduced to a field-name list. pvxs
    /// `pvget.cpp:375-380` passes the whole `-r` string to
    /// `createRequest`.
    pub async fn pvget_with_request_full(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
    ) -> PvaResult<PvGetResult> {
        let ch = self.channel(pv_name).await?;
        let read = crate::client_native::ops_v2::op_get_raw_marked(
            &ch,
            request,
            self.inner.config.timeout,
        )
        .await?;
        Ok(PvGetResult::of(pv_name, read))
    }

    /// Force the search engine into fast-tick mode for one revolution
    /// and reset every pending search's retry deadline. Mirrors pvxs
    /// `Context::hurryUp` (src/client.cpp:430). Useful when the application
    /// has out-of-band evidence that the network state changed (link
    /// bounce, new IOC announced via side channel) and wants pending
    /// searches to retry immediately rather than wait for their
    /// scheduled bucket.
    ///
    /// No-op in direct-server mode (no SearchEngine).
    pub async fn hurry_up(&self) {
        if let Ok(Some(engine)) = self.search_engine().await {
            engine.hurry_up().await;
        }
    }

    /// Drop cached state for `pv_name` using the default pvxs `Clean` action:
    /// channels with no live external reference are removed by this call, and
    /// in-use channels are preserved and keep searching. Mirrors pvxs
    /// `Context::cacheClear` (src/client.cpp:441-451), whose default
    /// `cacheAction` is `Clean`.
    ///
    /// Pass an empty `pv_name` to sweep every cached name (the pvxs wildcard).
    /// For `Drop`/`Disconnect` semantics use [`PvaClient::cache_clear_action`].
    pub async fn cache_clear(&self, pv_name: &str) {
        self.cache_clear_action(pv_name, CacheAction::Clean).await;
    }

    /// Cache maintenance with explicit pvxs [`CacheAction`] semantics.
    ///
    /// `pv_name` empty is a wildcard over the whole channel map and pending
    /// search map (pvxs `cacheClean` skips the name filter when `name.empty()`,
    /// src/client.cpp:1341-1348). The channel-map effect is governed by `action`:
    /// `Clean` keeps in-use channels, `Drop` removes unconditionally, and
    /// `Disconnect` additionally disconnects each removed channel so in-progress
    /// operations observe the disconnect and run again (src/client.cpp:1350-1369). No
    /// search an operation still awaits is cancelled: on a shared search
    /// engine it may be another client's.
    pub async fn cache_clear_action(&self, pv_name: &str, action: CacheAction) {
        // Collect the channels to remove under the map lock, then release it
        // before disconnecting any of them: that takes the channel's own state
        // lock, and we must not hold the map write-lock across it.
        let removed: Vec<Arc<Channel>> = {
            let mut chans = self.inner.channels.write();
            // Two passes, as pvxs `cacheClear` runs: `Clean`'s first pass only
            // marks an unused entry, and the second sweeps it.
            let mut removed = apply_cache_action(&mut chans, pv_name, action);
            removed.extend(apply_cache_action(&mut chans, pv_name, action));
            removed
        };
        if action == CacheAction::Disconnect {
            for ch in &removed {
                ch.disconnect();
            }
        }
        if let Ok(Some(engine)) = self.search_engine().await {
            engine.cache_clear(pv_name).await;
        }
    }

    /// Open the search sockets now rather than at the first search: pvxs
    /// does it in the `Context` constructor (`src/client.cpp:560-690`),
    /// where an empty search list is reported. A failure here is met again,
    /// and returned, by the first operation that searches. A client bound to
    /// one server opens none.
    pub async fn start(&self) -> PvaResult<()> {
        self.search_engine().await.map(|_| ())
    }

    /// Send a DISCOVER ping (empty SEARCH) to broadcast targets so
    /// reachable servers reply immediately. Pair with the discovery
    /// stream from the search engine to learn about servers without
    /// waiting for the next beacon. Mirrors pvxs
    /// `Context::discover().pingAll(true)`. A client bound to one server
    /// sends none and fails, as [`Self::discover`] does.
    pub async fn ping_all(&self) -> PvaResult<()> {
        self.searching_engine().await?.ping_all().await;
        Ok(())
    }

    /// Replace the server-GUID blocklist used by the search engine.
    /// SEARCH_RESPONSE frames (including discovery pongs) from a listed
    /// GUID are silently dropped; BEACONs from that server are still
    /// reported through `discover()` and still drive reconnect pokes.
    /// Mirrors pvxs `Context::ignoreServerGUIDs` — "Ignore any search
    /// replies with these GUIDs" (client.h:593-595, src/client.cpp:880).
    /// Pass an empty `Vec` to clear the list.
    ///
    /// Every reply read after this returns is judged by the new list, as
    /// pvxs's returns once the list is stored (src/client.cpp:454-462),
    /// whether or not this client has searched yet. A client derived from
    /// this one ([`Self::with_asserted_identity`]) shares the list.
    pub fn ignore_server_guids(&self, guids: Vec<[u8; 12]>) {
        *self.inner.ignore_guids.write() = guids.into_iter().collect();
    }

    /// Subscribe to server-discovery events: every beacon (or active
    /// DISCOVER reply) for a previously-unknown server / restarted
    /// GUID surfaces as a [`crate::client_native::search_engine::Discovered`]
    /// on the returned receiver. Combine with [`Self::ping_all`] to
    /// drive an active scan instead of waiting for the next beacon
    /// cycle. Mirrors pvxs `Context::discover(fn).exec()` minus the
    /// pingAll flag — call ping_all() yourself when you want both.
    /// Multiple concurrent subscribers are supported (each gets its
    /// own receiver). Drop the receiver to unsubscribe. A client bound to one
    /// server listens for no beacons, so it fails.
    pub async fn discover(
        &self,
    ) -> PvaResult<
        epics_base_rs::runtime::sync::mpsc::UnboundedReceiver<
            crate::client_native::search_engine::Discovered,
        >,
    > {
        let mut heard = self.searching_engine().await?.discover().await?;
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("discovery is awaited on the client's executor");
        let reactor = self.inner.pool.bind(reactor)?;
        let (events, stream) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let pool = self.inner.pool.clone();
        // The engine may outlive this client, whose close ends the stream.
        reactor.spawn(async move {
            loop {
                tokio::select! {
                    biased;
                    () = events.closed() => return,
                    event = heard.recv() => match event {
                        Some(event) => drop(events.send(event)),
                        None => return,
                    },
                    () = pool.until_shutdown() => return,
                }
            }
        });
        Ok(stream)
    }

    /// [`Self::search_engine`] for a call that cannot be served without one.
    async fn searching_engine(&self) -> PvaResult<SearchEngine> {
        self.search_engine().await?.ok_or_else(|| {
            PvaError::Protocol("a client bound to one server does not search".into())
        })
    }

    /// Resolves once [`Self::close`] has run: no channel of this client
    /// connects again.
    pub async fn closed(&self) {
        self.inner.pool.until_shutdown().await;
    }

    /// Terminal shutdown: move the context to a Stopped state. Drops the
    /// channel cache and closes pooled connections, and **refuses** all
    /// subsequent operations rather than transparently re-resolving. After `close()`, every
    /// `pvget` / `pvput` / `monitor` / `connect` fails with
    /// `Protocol("context closed")` and no new socket is opened, matching
    /// pvxs `Channel::build()`'s refusal once the context has left
    /// `Running` (src/client.cpp:349-352). `close()` is the single owner of
    /// that Stopped state: it sets the `ConnectionPool` shutdown flag
    /// (via `clear()`), which is enforced at both the channel-factory
    /// boundary (`channel_with_forced`) and the dial boundary
    /// (`ConnectionPool::get_or_connect`).
    ///
    /// No channel of this client searches again, one a handle holds outside the
    /// cache included. The last client to close of this one and those derived
    /// from it stops the search engine they share, as pvxs `ContextImpl::close`
    /// cancels its search timer (src/client.cpp:693-725).
    ///
    /// It returns once every `connect()`'s `on_disconnect` for the close, and
    /// every monitor's last callback, have run, as pvxs runs them during close
    /// and then syncs its callback worker (src/client.cpp:718-733). A callback
    /// that blocks holds it only until none has returned for 10 s, which pvxs
    /// does not bound; that is logged. Called from one of this client's
    /// callbacks it does not wait: those run after the caller's. Then it lets
    /// go of the client's threads, which an operation outliving the client does
    /// not keep, though the search engine does while a client derived from this
    /// one uses it; the callback thread ends once the monitors and connects on it
    /// have.
    ///
    /// Mirrors pvxs `Context::close` (src/client.cpp:422). Idempotent. Dropping
    /// the last clone of the client runs it too, as pvxs `~Pvt` does
    /// (src/client.cpp:1390-1393), but without the wait.
    pub fn close(&self) {
        self.inner.close();
        if !self.inner.pool.sync_callbacks(STALLED_CALLBACK) {
            tracing::warn!(
                "PVA client closed with a callback still running: none returned for {} s",
                STALLED_CALLBACK.as_secs()
            );
        }
        self.inner.release_threads();
    }

    pub async fn pvget_full(&self, pv_name: &str) -> PvaResult<PvGetResult> {
        self.pvget_fields(pv_name, &[]).await
    }

    pub async fn pvget_fields(&self, pv_name: &str, fields: &[&str]) -> PvaResult<PvGetResult> {
        let ch = self.channel(pv_name).await?;
        let read =
            crate::client_native::ops_v2::op_get_marked(&ch, fields, self.inner.config.timeout)
                .await?;
        Ok(PvGetResult::of(pv_name, read))
    }

    /// A one-call PUT. Like the others (`pvput_*`) it sends its value at most
    /// once: a channel lost before that is waited for again, one lost after it
    /// is [`PvaError::Disconnected`], the put executed or not.
    ///
    /// The one-call puts of one task to one PV (`join!`, `join_all`) send their
    /// values in the order they were first polled in, and those of
    /// [`Self::start_put`] in the order of the calls, from any thread. Tasks
    /// spawned back to back start in no set order, so their puts and calls have
    /// none either. A put that is ready to be sent waits for an earlier one for
    /// 1 s, or for half of its time left if that is less, and once more so if the
    /// earlier one is then ready too and waits for a still earlier one. Then it
    /// goes ahead, and once it is sent the earlier one fails and sends nothing,
    /// whichever fields the two write.
    pub async fn pvput(&self, pv_name: &str, value_str: &str) -> PvaResult<()> {
        self.put(pv_name, ops_v2::plain_put(value_str, None)).await
    }

    /// PUT the legacy pvAccessCPP positional bare-token form
    /// (`pvput <PV> <size/ignored> <value> [<value>...]`), optionally
    /// with a custom pvRequest. The token list is carried verbatim and
    /// classified against the PUT prototype the server returns: a
    /// scalar-array `.value` drops the leading compatibility length and
    /// writes the rest, a lone `[...]` token is the JSON-array
    /// shortcut, and a scalar `.value` takes exactly one token. pvxs /
    /// pvAccessCPP `pvtoolsSrc/pvput.cpp:144-178` parity.
    pub async fn pvput_tokens(
        &self,
        pv_name: &str,
        tokens: &[String],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> PvaResult<()> {
        let tokens: Vec<&[u8]> = tokens.iter().map(String::as_bytes).collect();
        let op = ops_v2::tokens_put(&tokens, request.map(|r| r as _));
        self.put(pv_name, op).await
    }

    /// PUT the raw `pvput` CLI value tokens, deferring every
    /// field-vs-bare classification to the server PUT prototype instead
    /// of guessing at parse time. A `field=value` token is a field
    /// assignment only when `field` exists in the prototype; otherwise
    /// it is a bare string value (when `.value` is a `string`) or warned
    /// and ignored — matching pvAccessCPP `pvtoolsSrc/pvput.cpp:109-235`.
    /// So `pvput STR:PV a=b` writes the literal `"a=b"` to a string PV,
    /// and an unknown field warns rather than failing the command.
    /// `request` supplies the INIT pvRequest (`-r`); when `None` the
    /// request selects all fields so the full writable prototype is
    /// available for classification.
    pub async fn pvput_args(
        &self,
        pv_name: &str,
        tokens: &[String],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> PvaResult<()> {
        let op = ops_v2::args_put(tokens, request.map(|r| r as _));
        self.put(pv_name, op).await
    }

    /// [`pvput_args`](Self::pvput_args) of tokens as the shell gave them,
    /// which need not be UTF-8: a string takes a token's bytes as they are,
    /// and a value that has to be parsed is refused when it is not UTF-8.
    pub async fn pvput_args_bytes(
        &self,
        pv_name: &str,
        tokens: &[impl AsRef<[u8]>],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> PvaResult<()> {
        let op = ops_v2::args_put(tokens, request.map(|r| r as _));
        self.put(pv_name, op).await
    }

    /// Value-only read-modify-write — fetch the channel's `.value`
    /// subfield, hand it to `build` as a mutable [`PvField`], then PUT
    /// the modified value back. Mirrors pvxs
    /// `PutBuilder::fetchPresent(true).build(cb)` (PVA-065). Returns
    /// the closure's error wrapped in [`PvaError::InvalidValue`] when
    /// the user signals a problem.
    ///
    /// Use this when the put depends on the current value (toggle a
    /// bit, increment a counter, splice into an array) — the read +
    /// the write share the same channel handle so reconnect-mid-RMW
    /// is the only edge case the caller has to think about (it's
    /// reported the same way as any other transient PvaError).
    ///
    /// **Scope**: closure sees and round-trips the `.value` field
    /// only. Modifications to `alarm`, `timeStamp`, `display`, or
    /// any other structure subfield are NOT persisted — the PUT
    /// pvRequest is `field(value)` to match pvxs `Put` semantics
    /// (and avoid silently writing back stale alarm/severity).
    /// Use [`Self::pvput_field`] if you need to put non-value
    /// subfields.
    pub async fn pvput_build<F>(&self, pv_name: &str, build: F) -> PvaResult<()>
    where
        F: Fn(&mut crate::pvdata::PvField) -> Result<(), String>,
    {
        // The readback rides the put's own op (`GetOPut`), under the same
        // `field(value)` request the DATA phase writes through, so the
        // closure sees exactly what round-trips. `build` is `Fn` because a
        // put lost to a reconnect is rebuilt against the new channel's
        // prototype and readback (pvxs `GPROp::disconnected`).
        let op = ops_v2::built_put(
            None,
            |_| true,
            |intro: &FieldDesc, previous: Option<&PvField>| {
                let mut value = match previous {
                    Some(p) => p.clone(),
                    None => crate::pvdata::encode::default_value_for(intro),
                };
                build(&mut value).map_err(crate::error::PvaError::InvalidValue)?;
                let mut changed = crate::proto::BitSet::new();
                match intro.bit_for_path("value") {
                    Some(bit) => changed.set(bit),
                    None => changed.set(0),
                }
                Ok((value, changed))
            },
        );
        self.put(pv_name, op).await
    }

    /// PUT a single dotted-path field of the channel's structure.
    /// pvxs `Context::put(name).set(field_path, value).exec()`
    /// parity. Examples:
    ///
    /// ```ignore
    /// client.pvput_field("MY:PV", "value", "42").await?;
    /// client.pvput_field("MY:PV", "alarm.severity", "2").await?;
    /// client.pvput_field("MY:PV", "display.units", "ms").await?;
    /// ```
    ///
    /// The server receives a value where only the named field carries
    /// the parsed string and the changed bitset has only that field's
    /// bit set; every other field is left untouched. Use
    /// [`Self::pvput`] for the common "PUT to .value" shortcut.
    pub async fn pvput_field(
        &self,
        pv_name: &str,
        field_path: &str,
        value_str: &str,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::field_put(field_path, value_str))
            .await
    }

    /// `pvput` with a custom pvRequest. The most common use is
    /// `record[process=true]` to request a synchronous PROC after the
    /// PUT — RPC-like semantics for IOCs that have side effects on
    /// process. pvxs `Context::put(name).pvRequest(...)` parity.
    pub async fn pvput_with_request(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
        value_str: &str,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::plain_put(value_str, Some(request)))
            .await
    }

    /// PUT that writes no field — an empty changed bitset under
    /// `request`'s `record._options`. The interoperable form of "make the
    /// remote record process": pvxs implements no CMD_PROCESS handler
    /// (`src/conn.cpp:249-276` drains the frame at `default:`), and its own
    /// pvalink forward link is exactly this PUT
    /// (`ioc/pvalink_lset.cpp:691` -> `ioc/pvalink_channel.cpp:225-263`).
    pub async fn pvput_empty_with_request(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::empty_put(request)).await
    }

    /// PUT a dotted-path sub-field using a custom pvRequest. Combines
    /// the record-options of `pvput_with_request` with the field-targeting
    /// of `pvput_field`. `field_path` must be non-empty.
    ///
    /// pvxs `pvxs/ioc/pvalink_channel.cpp:31-38 + 138` parity: INIT carries
    /// `field() record[process=..,block=..]`, DATA targets `field_path`.
    pub async fn pvput_field_with_request(
        &self,
        pv_name: &str,
        field_path: &str,
        request: &crate::pv_request::PvRequestExpr,
        value_str: &str,
    ) -> PvaResult<()> {
        let op = ops_v2::field_put_with_request(field_path, request, value_str);
        self.put(pv_name, op).await
    }

    /// PUT multiple `field=value` assignments as one prototype-based
    /// delta. Each `(field_path, value_str)` is applied by
    /// dotted path and only the assigned fields are marked. `request`
    /// supplies the INIT pvRequest (e.g. `record[process=true]`); when
    /// `None` the request selects exactly the assigned paths. Mirrors
    /// pvxs `pvxput`'s multi-field form.
    pub async fn pvput_fields(
        &self,
        pv_name: &str,
        assignments: &[(String, String)],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> PvaResult<()> {
        let typed = ops_v2::text_leaves(assignments);
        let op = ops_v2::fields_put(&typed, request.map(|r| r as _))?;
        self.put(pv_name, op).await
    }

    /// Typed multi-field PUT: assign each `(path, PutLeaf)` into the PUT
    /// prototype and send one combined delta. Unlike [`Self::pvput_fields`],
    /// a [`crate::client_native::ops_v2::PutLeaf::Typed`] value is placed
    /// into the selected descriptor leaf as pvData with no `Display`/parse
    /// round trip — so a typed scalar array travels as its original payload
    /// rather than a bracketed string that the field parser would split on
    /// commas. [`crate::client_native::ops_v2::PutLeaf::Str`] leaves still
    /// lower through the CLI parser.
    ///
    /// Used by pvalink OUT links that coalesce sibling fields into one
    /// shared PUT carrying typed staged values — pvxs `linkBuildPut`
    /// (`pvxs/ioc/pvalink_channel.cpp:127-184`) parity for the combined path.
    pub async fn pvput_fields_typed(
        &self,
        pv_name: &str,
        assignments: &[(String, crate::client_native::ops_v2::PutLeaf)],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> PvaResult<()> {
        let op = ops_v2::fields_put(assignments, request.map(|r| r as _))?;
        self.put(pv_name, op).await
    }

    /// Open a two-phase PUT: INIT (with `request`, or every field when
    /// `None`) and, when `fetch_present`, the current value read on the
    /// put's own op (`GetOPut`). The returned [`PutOp`] carries the
    /// server's type and that value; the caller builds the delta and
    /// [`PutOp::commit`]s it, or drops the op to destroy it. pvxs
    /// `PutBuilder::fetchPresent` + `build` parity for a caller whose
    /// builder cannot run inside the library.
    ///
    /// The value goes out at the commit, in no order with other puts:
    /// [`Self::pvput_build`] builds it in the order [`Self::pvput`] has.
    pub async fn pvput_begin(
        &self,
        pv_name: &str,
        request: Option<&crate::pv_request::PvRequestExpr>,
        fetch_present: bool,
    ) -> PvaResult<PutOp> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_put_begin(
            &ch,
            request,
            fetch_present,
            self.inner.config.timeout,
        )
        .await
    }

    /// [`Self::pvput_begin`] for a caller that keeps its own puts in order.
    /// It is `told(true)` as the circuit's reader has the last reply the value
    /// is built from: the readback, or without one the INIT's. So a put with a
    /// readback may be told of behind a later one without.
    /// `told(false)` takes that back unless the value was sent: the circuit is
    /// lost, be it before the future returned, which still gives the [`PutOp`]
    /// that fails to send then; the put fails; or the future or its `PutOp` is
    /// dropped, and then within that drop. `true` comes once an attempt: a last
    /// reply that does not decode ends the circuit, and the put is begun
    /// anew: `true`, `false`, `true`. Nothing is told behind the put's end.
    ///
    /// `told` may run in the circuit's reader, under a lock of this put: it
    /// must not wait, call into the client or drop anything of it, nor take a
    /// lock that is held around any of these. It may wake a task. The client
    /// drops it, maybe in the reader under a lock of its tables: it may hold
    /// plain data and an `Arc` of the caller's table only, no Python object,
    /// no sender and nothing of the client.
    #[doc(hidden)]
    pub async fn pvput_begin_told(
        &self,
        pv_name: &str,
        request: Option<&crate::pv_request::PvRequestExpr>,
        fetch_present: bool,
        told: Arc<dyn Fn(bool) + Send + Sync>,
    ) -> PvaResult<PutOp> {
        let ch = self.channel(pv_name).await?;
        let bound = self.inner.config.timeout;
        super::ops_v2::op_put_begin_told(&ch, request, fetch_present, bound, Some(&told)).await
    }

    /// [`Self::pvput_begin`] with no deadline on the put
    /// (`op_put_begin_unbounded`),
    /// for a caller that ends it at the channel's disconnect.
    /// The client's `timeout` bounds neither the INIT nor the
    /// [`PutOp::commit`]: a `record[block=true]` put lasts as long as the
    /// record's processing, and its deadline, if any, is the caller's.
    pub async fn pvput_begin_unbounded(
        &self,
        pv_name: &str,
        request: Option<&crate::pv_request::PvRequestExpr>,
        fetch_present: bool,
    ) -> PvaResult<PutOp> {
        let ch = self.channel(pv_name).await?;
        Ok(super::ops_v2::op_put_begin_unbounded(&ch, request, fetch_present).await?)
    }

    /// How long an op may take.
    pub(crate) fn op_timeout(&self) -> Duration {
        self.inner.config.timeout
    }

    /// The op of a link's put starting now, if its channel is connected. Puts
    /// claimed one after another on one circuit reach the server in that
    /// order: each request in the place its op claimed here or got with the
    /// reply before, though the ops' tasks make them in any other. The put
    /// `owed` of a channel that is away gets its place as that comes back.
    pub(crate) fn pvput_claim(&self, pv_name: &str, owed: &OwedPut) -> Option<PutClaim> {
        let ch = self.cached_channel(pv_name)?;
        let bound = self.inner.config.timeout;
        let Some(at) = ch.try_get_active() else {
            owed.enter(&ch, bound);
            return None;
        };
        Some(owed.claim(ch, at, bound))
    }

    /// [`Self::pvput_begin_unbounded`] with the readback, of the op `claimed`
    /// or one claimed once the channel is connected, saying of a put that
    /// failed whether it was answered. `reads` runs right before the request
    /// for the readback goes out.
    pub(crate) async fn pvput_begin_claimed(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
        owed: &OwedPut,
        claimed: Option<PutClaim>,
        reads: impl FnOnce(),
    ) -> Result<PutOp, PutEnd> {
        let claimed = match claimed {
            Some(claimed) => claimed,
            None => {
                let ch = self.channel(pv_name).await?;
                let bound = self.inner.config.timeout;
                owed.enter(&ch, bound);
                let at = ch.ensure_active().await?;
                owed.claim(ch, at, bound)
            }
        };
        claimed.begin(Some(request), true, None, reads).await
    }

    /// Open a PUT op that stays open across puts ([`PutSession`]), pvxs's
    /// `reExecPut`. `pv_request` is a pvRequest VALUE sent as it is — a
    /// server forwarding its client's PUT passes the value it decoded from
    /// that client's INIT (`ChannelContext::pv_request`); `None` selects
    /// every field. The client's `timeout` bounds the INIT only.
    pub async fn pvput_open(
        &self,
        pv_name: &str,
        pv_request: Option<&PvField>,
    ) -> PvaResult<PutSession> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_put_open(&ch, pv_request, self.inner.config.timeout).await
    }

    /// PUT a pre-built [`PvField`] with a custom pvRequest. Like
    /// `pvput_pv_field` but INIT carries the caller's record options
    /// (`process`, `block`). DATA still targets `"value"`.
    ///
    /// pvxs `pvxs/ioc/pvalink_channel.cpp:268` parity for typed OUT arrays.
    pub async fn pvput_pv_field_with_request(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
        value: &crate::pvdata::PvField,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::value_put_with_request(request, value))
            .await
    }

    /// Like [`Self::pvput_pv_field_with_request`] but takes the PUT INIT
    /// pvRequest as a decoded [`PvField`] value (e.g. the request a PVA
    /// gateway preserved into `ChannelContext.pv_request`) rather than a
    /// [`crate::pv_request::PvRequestExpr`]. The pvRequest — carrying
    /// `record._options.process`/`block` — is serialized in the
    /// connection's negotiated byte order and sent at PUT INIT, while the
    /// value targets the `value` bit as in
    /// [`Self::pvput_pv_field_with_request`].
    pub async fn pvput_pv_field_with_request_value(
        &self,
        pv_name: &str,
        pv_request: &crate::pvdata::PvField,
        value: &crate::pvdata::PvField,
    ) -> PvaResult<()> {
        self.put(pv_name, ops_v2::value_put_with_request(pv_request, value))
            .await
    }

    /// PUT a pre-built [`PvField`] into a single dotted-path sub-field
    /// using a caller-provided pvRequest. Combines the typed-value
    /// path of [`Self::pvput_pv_field_with_request`] with the
    /// field-targeting of [`Self::pvput_field_with_request`]: the
    /// typed value is placed at `field_path` (drilling into a leaf
    /// `value` sub-field when the target is an NT-style struct), and
    /// only that path's bit is marked changed. `field_path` must be
    /// non-empty.
    ///
    /// Used by pvalink OUT links carrying `field=<subfield>` together
    /// with a typed array/scalar value. pvxs `pvxs/ioc/pvalink_channel.cpp:127`
    /// (`linkBuildPut`) parity for typed PUTs into the link's
    /// `fieldName` target.
    pub async fn pvput_pv_field_field_with_request(
        &self,
        pv_name: &str,
        field_path: &str,
        request: &crate::pv_request::PvRequestExpr,
        value: &crate::pvdata::PvField,
    ) -> PvaResult<()> {
        let op = ops_v2::value_field_put(field_path, request, value);
        self.put(pv_name, op).await
    }

    #[deprecated(
        note = "reports no disconnect, so a server that goes away leaves its last value standing; use `pvmonitor_events`, whose `MonitorEvent::Data` carries the value"
    )]
    pub async fn pvmonitor<F>(&self, pv_name: &str, mut callback: F) -> PvaResult<()>
    where
        F: FnMut(&PvField) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        monitor_values(
            &ch,
            Vec::new(),
            None,
            crate::client_native::ops_v2::MonitorFlow::window(self.inner.config.pipeline_size),
            move |_desc, value| callback(value),
        )
        .await
    }

    /// monitor that surfaces **raw MONITOR DATA body bytes**
    /// (`changed | value | overrun` triplet from the wire) instead of
    /// a decoded [`PvField`]. Used by bridge `pva_gateway` upstream
    /// task to skip the decode-and-re-encode round-trip when fanning
    /// events out to many downstream subscribers.
    ///
    /// Every frame of one INIT cycle carries the same descriptor `Arc`,
    /// and each INIT (the first and every reopen) allocates a new one.
    #[deprecated(
        note = "reports no disconnect, so a server that goes away leaves its last value standing; use `pvmonitor_raw_frames_handle`, whose `on_conn` reports it"
    )]
    pub async fn pvmonitor_raw_frames<F>(&self, pv_name: &str, mut callback: F) -> PvaResult<()>
    where
        F: FnMut(&Arc<FieldDesc>, bytes::Bytes, crate::proto::ByteOrder) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::monitor_raw_frame_values(
            &ch,
            &[],
            self.inner.config.pipeline_size,
            move |desc, body, order| callback(desc, body, order),
        )
        .await
    }

    /// Like [`Self::pvmonitor_raw_frames`] but returns
    /// a [`SubscriptionHandle`] for pause/resume/stats. The bridge
    /// `pva_gateway` uses this to forward downstream watermark events
    /// into upstream pipeline-pause control msgs without an
    /// intermediate decode/encode cycle.
    ///
    /// `on_conn` carries the subscription's connection-state transitions —
    /// the only sanctioned source of upstream connect/disconnect for a
    /// handle monitor (see [`MonitorConnEvent`]).
    ///
    /// Every frame of one INIT cycle carries the same descriptor `Arc`,
    /// and each INIT (the first and every reopen) allocates a new one.
    pub async fn pvmonitor_raw_frames_handle<F, C>(
        &self,
        pv_name: &str,
        callback: F,
        on_conn: C,
    ) -> PvaResult<SubscriptionHandle>
    where
        F: FnMut(&Arc<FieldDesc>, bytes::Bytes, crate::proto::ByteOrder) + Send + 'static,
        C: FnMut(MonitorConnEvent) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        op_monitor_raw_frames_handle(ch, &[], self.inner.config.pipeline_size, callback, on_conn)
    }

    /// Like [`Self::pvmonitor_raw_frames_handle`] but opens the upstream
    /// monitor with a caller-supplied pvRequest VALUE rather than the
    /// default all-fields request. The PVA gateway forwards a downstream
    /// client's decoded MONITOR INIT pvRequest here so the upstream
    /// server applies the same field projection / `record._options.
    /// _filter` chain the client requested. The request value is
    /// re-encoded in the upstream connection's byte order on every
    /// (re)connect (so a reconnect to an opposite-endian peer stays
    /// correct). pva2pva `p2pApp/channel.cpp:157-193` forwards the
    /// serialized downstream pvRequest; `moncache.cpp:34-37` caches one
    /// upstream monitor per distinct request.
    ///
    /// Every frame of one INIT cycle carries the same descriptor `Arc`,
    /// and each INIT (the first and every reopen) allocates a new one.
    pub async fn pvmonitor_raw_frames_handle_with_request<F, C>(
        &self,
        pv_name: &str,
        pv_request: crate::pvdata::PvField,
        callback: F,
        on_conn: C,
    ) -> PvaResult<SubscriptionHandle>
    where
        F: FnMut(&Arc<FieldDesc>, bytes::Bytes, crate::proto::ByteOrder) + Send + 'static,
        C: FnMut(MonitorConnEvent) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        op_monitor_raw_frames_handle_with_request(
            ch,
            pv_request,
            self.inner.config.pipeline_size,
            callback,
            on_conn,
        )
    }

    /// [`Self::pvmonitor_raw_frames_handle_with_request`] for a callback that
    /// queues and merges on its own: while it is behind, up to `local_depth`
    /// updates wait for it instead of merging at the request's `queueSize`,
    /// as long as they take at most 1 MiB together and the client's monitors
    /// have at most 1,024 past their `queueSize` in all. The server never
    /// learns it, and `SubscriptionStat::limit_queue` stays at `queueSize`.
    #[doc(hidden)]
    pub async fn pvmonitor_raw_frames_handle_with_local_depth<F, C>(
        &self,
        pv_name: &str,
        pv_request: crate::pvdata::PvField,
        local_depth: usize,
        callback: F,
        on_conn: C,
    ) -> PvaResult<SubscriptionHandle>
    where
        F: FnMut(&Arc<FieldDesc>, bytes::Bytes, crate::proto::ByteOrder) + Send + 'static,
        C: FnMut(MonitorConnEvent) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::spawn_raw_frames_handle(
            ch,
            Vec::new(),
            Some(pv_request),
            self.inner.config.pipeline_size,
            local_depth,
            callback,
            on_conn,
        )
    }

    /// `pvmonitor` with a custom pvRequest. Common uses:
    ///   `record[queueSize=N]` — pipeline window size.
    ///   `record[pipeline=true]` — flow-control mode.
    ///   `field(value,alarm.severity)` — projection.
    /// The custom request is reused on every reconnect cycle, so the
    /// queueSize / pipeline negotiation is preserved across server
    /// restarts. pvxs `Context::monitor(name).pvRequest(...)` parity.
    #[deprecated(
        note = "reports no disconnect, so a server that goes away leaves its last value standing; use `pvmonitor_events` with `Some(request)`"
    )]
    pub async fn pvmonitor_with_request<F>(
        &self,
        pv_name: &str,
        request: &crate::pv_request::PvRequestExpr,
        mut callback: F,
    ) -> PvaResult<()>
    where
        F: FnMut(&PvField) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        // Flow control comes from the SAME request the wire bytes are
        // built from: `record._options.{pipeline,queueSize,ackAny}`
        // drive the INIT pipeline bit / `nack` trailer and the ACK
        // cadence, not the client's fixed builder window. pvxs
        // `MonitorBuilder::exec()` (clientmon.cpp:761-808). The builder
        // `pipeline_size` is only the queueSize fallback when the
        // request enables pipelining without naming a window.
        let flow = crate::client_native::ops_v2::MonitorFlow::from_record_options(
            &request.record_options,
            self.inner.config.pipeline_size,
        );
        monitor_values(
            &ch,
            Vec::new(),
            Some(Box::new(request.clone())),
            flow,
            move |_desc, value| callback(value),
        )
        .await
    }

    /// `pvmonitor` variant whose callback also receives the field
    /// descriptor. Useful for clients that want to introspect the
    /// shape on every event (e.g. for adaptive UI). For typed
    /// access against a known `T: TypedNT` shape, prefer
    /// [`Self::pvmonitor_typed`] which decodes into the Rust type
    /// directly.
    #[deprecated(
        note = "reports no disconnect, so a server that goes away leaves its last value standing; use `pvmonitor_events`, whose `MonitorEvent::Data` carries the descriptor and the value"
    )]
    pub async fn pvmonitor_with_descriptor<F>(&self, pv_name: &str, callback: F) -> PvaResult<()>
    where
        F: FnMut(&FieldDesc, &PvField) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        monitor_values(
            &ch,
            Vec::new(),
            None,
            crate::client_native::ops_v2::MonitorFlow::window(self.inner.config.pipeline_size),
            callback,
        )
        .await
    }

    /// Begin a pausable monitor that can be paused/resumed and queried
    /// for stats. Mirrors pvxs `Context::monitor(name).exec()` →
    /// `Subscription`. The returned handle owns the inner task; call
    /// `stop()` to terminate or drop after `stop()` returns.
    ///
    /// `on_conn` carries the subscription's connection-state transitions —
    /// the only sanctioned source of upstream connect/disconnect for a
    /// handle monitor (see [`MonitorConnEvent`]).
    pub async fn pvmonitor_handle<F, C>(
        &self,
        pv_name: &str,
        callback: F,
        on_conn: C,
    ) -> PvaResult<SubscriptionHandle>
    where
        F: FnMut(&FieldDesc, &PvField) + Send + 'static,
        C: FnMut(MonitorConnEvent) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        op_monitor_handle(ch, &[], self.inner.config.pipeline_size, callback, on_conn)
    }

    /// Like [`Self::pvmonitor_handle`] but pinned to `server`. Mirrors
    /// pvxs `MonitorBuilder::server(addr).exec()`. The handle owns its
    /// own per-call channel — it does not affect the shared cache for
    /// `pv_name`.
    pub async fn pvmonitor_handle_from<F, C>(
        &self,
        pv_name: &str,
        server: SocketAddr,
        callback: F,
        on_conn: C,
    ) -> PvaResult<SubscriptionHandle>
    where
        F: FnMut(&FieldDesc, &PvField) + Send + 'static,
        C: FnMut(MonitorConnEvent) + Send + 'static,
    {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        op_monitor_handle(ch, &[], self.inner.config.pipeline_size, callback, on_conn)
    }

    /// Monitor with typed events (`Connected`/`Data`/`Disconnected`/
    /// `Finished`). Mirrors pvxs's MonitorBuilder + Subscription
    /// exception-based stream API. `mask` defaults are
    /// pvxs-compatible: `maskConnected=true`, `maskDisconnected=false`.
    ///
    /// `request` is an optional custom pvRequest (`None` = the default
    /// all-fields request) applied at MONITOR INIT, so the descriptor in
    /// each [`MonitorEvent::Data`] reflects exactly the requested
    /// projection / filter shape — the same request reused across
    /// reconnects, and its `record._options.{pipeline,queueSize}` driving
    /// the flow window (pvxs `MonitorBuilder::pvRequest`).
    pub async fn pvmonitor_events<F>(
        &self,
        pv_name: &str,
        request: Option<&crate::pv_request::PvRequestExpr>,
        mask: MonitorEventMask,
        callback: F,
    ) -> PvaResult<()>
    where
        F: FnMut(MonitorEvent) + Send + 'static,
    {
        let ch = self.channel(pv_name).await?;
        let (request, flow): (
            Option<Box<dyn crate::client_native::ops_v2::EncodePvRequest>>,
            _,
        ) = match request {
            Some(req) => {
                let flow = crate::client_native::ops_v2::MonitorFlow::from_record_options(
                    &req.record_options,
                    self.inner.config.pipeline_size,
                );
                (Some(Box::new(req.clone())), flow)
            }
            None => (
                None,
                crate::client_native::ops_v2::MonitorFlow::window(self.inner.config.pipeline_size),
            ),
        };
        op_monitor_events(&ch, request, flow, mask, callback).await
    }

    /// Fetch the channel's introspection (FieldDesc) using PVA's
    /// dedicated GET_FIELD message — cheaper than [`Self::pvget`]
    /// because no value bytes are transferred, which matters for large
    /// NTNDArray / NTTable PVs. Matches pvxs `Context::info(name).exec()`.
    pub async fn pvinfo(&self, pv_name: &str) -> PvaResult<FieldDesc> {
        self.pvinfo_timeout(pv_name, self.inner.config.timeout)
            .await
    }

    /// [`Self::pvinfo`] with `op_timeout` in place of the client's timeout.
    /// `Duration::MAX` waits until the server answers, across reconnects.
    pub async fn pvinfo_timeout(
        &self,
        pv_name: &str,
        op_timeout: Duration,
    ) -> PvaResult<FieldDesc> {
        let ch = self.channel(pv_name).await?;
        crate::client_native::ops_v2::op_get_field(&ch, "", op_timeout).await
    }

    /// Like [`Self::pvinfo`] but also reports which server replied —
    /// useful for diagnostics on multi-source / failover deployments.
    pub async fn pvinfo_full(&self, pv_name: &str) -> PvaResult<(FieldDesc, SocketAddr)> {
        let (intro, addr, _cred) = self.pvinfo_full_with_credentials(pv_name).await?;
        Ok((intro, addr))
    }

    /// Like [`Self::pvinfo_full`] but additionally reports the
    /// server's verified X.509 identity (`pvas://` only) — the
    /// credentials pvxs `pvxinfo -v` prints. The third tuple element
    /// is `None` for a plain `pva://` connection or a TLS server that
    /// presented no usable certificate.
    pub async fn pvinfo_full_with_credentials(
        &self,
        pv_name: &str,
    ) -> PvaResult<(FieldDesc, SocketAddr, Option<crate::auth::X509Credentials>)> {
        let ch = self.channel(pv_name).await?;
        let info =
            crate::client_native::ops_v2::op_get_field_info(&ch, "", self.inner.config.timeout)
                .await?;
        Ok((info.desc, info.server_addr, info.server_identity))
    }

    /// A one-call RPC. Like the others (`pvrpc_*`) it sends its argument at
    /// most once: a channel lost before that is waited for again, one lost
    /// after it is [`PvaError::Disconnected`], the call made or not.
    pub async fn pvrpc(
        &self,
        pv_name: &str,
        request_desc: &FieldDesc,
        request_value: &PvField,
    ) -> PvaResult<RpcReply> {
        let ch = self.channel(pv_name).await?;
        // The RPC INIT pvRequest and the RPC DATA argument are distinct
        // wire values: pvxs `clientget.cpp:350-352` serializes the
        // operation pvRequest at INIT and `:325-329` the argument at
        // EXEC. Send the default empty pvRequest at INIT and carry
        // `(request_desc, request_value)` as the DATA argument; do NOT
        // also send the argument as the INIT pvRequest, which would make
        // an upstream `createChannelRPC(..., pvRequest)` provider see the
        // argument where it expected the operation request.
        let (req_desc, req_value) = empty_pv_request();
        op_rpc(
            &ch,
            &req_desc,
            &req_value,
            RpcArg::Typed {
                desc: request_desc,
                value: request_value,
            },
            self.inner.config.timeout,
        )
        .await
    }

    /// Like [`Self::pvrpc`] but sends a caller-provided RPC INIT
    /// pvRequest, kept distinct from the RPC DATA argument. A PVA-to-PVA
    /// gateway uses this to forward the downstream
    /// `createChannelRPC(..., pvRequest)` create-time request upstream
    /// (pva2pva `channel.cpp:140-149`) while carrying the downstream
    /// argument as the DATA value. pvxs `clientget.cpp:350-352` serializes
    /// the pvRequest at INIT and `:325-329` the argument at EXEC.
    pub async fn pvrpc_with_request(
        &self,
        pv_name: &str,
        pv_request_desc: &FieldDesc,
        pv_request_value: &PvField,
        arg_desc: &FieldDesc,
        arg_value: &PvField,
    ) -> PvaResult<RpcReply> {
        let ch = self.channel(pv_name).await?;
        op_rpc(
            &ch,
            pv_request_desc,
            pv_request_value,
            RpcArg::Typed {
                desc: arg_desc,
                value: arg_value,
            },
            self.inner.config.timeout,
        )
        .await
    }

    /// [`Self::pvrpc_with_request`] for a pvRequest given without a type, as
    /// a gateway holds the downstream one: it goes out under the type its own
    /// value has. `timeout` limits the whole call, connecting the channel
    /// included, in place of the client's operation timeout.
    pub async fn pvrpc_with_request_value(
        &self,
        pv_name: &str,
        pv_request: &PvField,
        arg_desc: &FieldDesc,
        arg_value: &PvField,
        timeout: Duration,
    ) -> PvaResult<RpcReply> {
        let ch = self.channel(pv_name).await?;
        op_rpc_with_request_value(
            &ch,
            pv_request,
            RpcArg::Typed {
                desc: arg_desc,
                value: arg_value,
            },
            timeout,
        )
        .await
    }

    /// Open an RPC for [`RpcOp::execute`] to call: `timeout` bounds the
    /// channel and the INIT. `None` sends [`Self::pvrpc`]'s empty pvRequest.
    pub async fn pvrpc_open(
        &self,
        pv_name: &str,
        pv_request: Option<&PvField>,
        timeout: Duration,
    ) -> PvaResult<RpcOp> {
        let ch = self.channel(pv_name).await?;
        let (_, empty) = empty_pv_request();
        op_rpc_open(&ch, pv_request.unwrap_or(&empty), timeout).await
    }

    /// RPC with pvxs's **top-level null** argument
    /// (`Context::rpc(name, Value())`): the DATA phase carries the
    /// single `0xff` null-type tag with no value body, not an `any`
    /// carrying null. Providers that use a null query object to mean
    /// "no argument" require this exact wire shape; a present `any`
    /// (the only shape [`Self::pvrpc`] can express) is distinguishable
    /// from it. The INIT pvRequest is the empty pvRequest pvxs sends by
    /// default for a parameterless RPC.
    pub async fn pvrpc_null(&self, pv_name: &str) -> PvaResult<RpcReply> {
        let ch = self.channel(pv_name).await?;
        let (req_desc, req_value) = empty_pv_request();
        op_rpc(
            &ch,
            &req_desc,
            &req_value,
            RpcArg::Null,
            self.inner.config.timeout,
        )
        .await
    }

    /// Same as [`Self::pvrpc`] but pins the operation to a specific
    /// server, bypassing UDP search. Mirrors pvxs
    /// `ctxt.rpc(name).server(addr)` (`tools/list.cpp`). Required for
    /// querying server-internal PVs (e.g. the special `server` PV used
    /// by `pvlist <ip>`) which are not announced via search.
    pub async fn pvrpc_from(
        &self,
        pv_name: &str,
        server: SocketAddr,
        request_desc: &FieldDesc,
        request_value: &PvField,
    ) -> PvaResult<RpcReply> {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        // See [`Self::pvrpc`]: default empty pvRequest at INIT, the
        // caller's value as the DATA argument (no INIT/DATA conflation).
        let (req_desc, req_value) = empty_pv_request();
        op_rpc(
            &ch,
            &req_desc,
            &req_value,
            RpcArg::Typed {
                desc: request_desc,
                value: request_value,
            },
            self.inner.config.timeout,
        )
        .await
    }

    /// Like [`Self::pvrpc_null`] but pins the operation to a specific
    /// server, bypassing UDP search (mirrors [`Self::pvrpc_from`]).
    pub async fn pvrpc_from_null(&self, pv_name: &str, server: SocketAddr) -> PvaResult<RpcReply> {
        let ch = self.channel_with_forced(pv_name, Some(server)).await?;
        let (req_desc, req_value) = empty_pv_request();
        op_rpc(
            &ch,
            &req_desc,
            &req_value,
            RpcArg::Null,
            self.inner.config.timeout,
        )
        .await
    }

    /// Snapshot of the client's current state — channel cache size,
    /// connection-pool peers, name-server count, and per-connection /
    /// per-channel byte counters. Mirrors pvxs `Context::report`
    /// (client.h:597-599 / src/client.cpp:464-501): each [`ConnReport`] carries
    /// its [`ConnReport::channels`] list with per-channel RX/TX counters.
    ///
    /// Like pvxs `Report report(bool zero=true)`, the no-argument form
    /// **zeros** the byte counters after snapshotting, so periodic
    /// `report()` calls yield per-interval deltas rather than ever-growing
    /// cumulative totals (src/client.cpp:464-500 resets `statTx`/`statRx` when
    /// `zero`). Use [`Self::report_zeroed`]`(false)` for a non-resetting
    /// cumulative snapshot.
    pub fn report(&self) -> ClientReport {
        self.report_zeroed(true)
    }

    /// like [`Self::report`] but, when `zero` is true, resets
    /// each connection's byte counters after the snapshot — pvxs
    /// `Context::report(bool zero)`, so a subsequent report returns the
    /// per-connection deltas since this one.
    pub fn report_zeroed(&self, zero: bool) -> ClientReport {
        let channels = self.inner.channels.read();
        let mut active = 0usize;
        let mut searching = 0usize;
        let mut connecting = 0usize;
        let mut closed = 0usize;
        for ch in channels.values().map(|e| &e.chan) {
            // Use `is_active()` so server-destroyed channels (whose
            // raw state is still `Active` until the next
            // ensure_active runs) don't get counted as live. The
            // raw-state pattern matches in the rest of the branches
            // are only reached when is_active() is false.
            if ch.is_active() {
                active += 1;
                continue;
            }
            match ch.current_state() {
                super::channel::ChannelState::Active { .. } => {
                    // is_active() returned false → conn dead OR
                    // destroyed. Treat as searching for reporting:
                    // the next ensure_active will move it for real.
                    searching += 1;
                }
                super::channel::ChannelState::Searching => searching += 1,
                super::channel::ChannelState::Connecting => connecting += 1,
                super::channel::ChannelState::Closed => closed += 1,
                super::channel::ChannelState::Idle => {}
            }
        }
        let connections = self
            .inner
            .pool
            .connection_byte_reports(zero)
            .into_iter()
            .map(|(peer, bytes_rx, bytes_tx, alive, channels)| ConnReport {
                peer,
                bytes_rx,
                bytes_tx,
                alive,
                channels: channels
                    .into_iter()
                    .map(|(name, sid, bytes_rx, bytes_tx)| ChanReport {
                        name,
                        sid,
                        bytes_rx,
                        bytes_tx,
                    })
                    .collect(),
            })
            .collect();
        ClientReport {
            channels_total: channels.len(),
            channels_active: active,
            channels_searching: searching,
            channels_connecting: connecting,
            channels_closed: closed,
            name_servers: self.inner.config.name_servers.len(),
            direct_mode: self.inner.config.server_addr.is_some(),
            connections,
        }
    }

    /// Begin building a custom pvRequest. Returns a fresh
    /// [`crate::pv_request::PvRequestBuilder`] that callers can chain
    /// `field()` / `record()` / `pv_request(str)` on, then materialize
    /// with `.build()`. Mirrors pvxs `Context::request()` (client.h:553)
    /// — included on the context for parity even though the builder is
    /// stateless and could be constructed standalone.
    pub fn request(&self) -> crate::pv_request::PvRequestBuilder {
        crate::pv_request::PvRequestBuilder::new()
    }

    /// Begin a `connect` builder for `pv_name`. Use this to attach
    /// onConnect/onDisconnect callbacks that fire whenever the channel
    /// transitions across the Active boundary. Mirrors pvxs's
    /// `Context::connect(name).onConnect(...).exec()`.
    pub fn connect(&self, pv_name: &str) -> ConnectBuilder<'_> {
        ConnectBuilder {
            client: self,
            pv_name: pv_name.to_string(),
            on_connect: None,
            on_disconnect: None,
            server: None,
            sync_cancel: true,
        }
    }

    /// Concurrent multi-PV GET. Resolves channels and issues GET ops
    /// in parallel. Returns results in the same order as the input PV
    /// names. Failed PVs map to `Err`.
    ///
    /// PVA's GET is a stateful 3-frame exchange (INIT → DATA → DESTROY),
    /// so true wire-level batching (like CA's caget_many) isn't possible.
    /// Instead we dispatch N independent GETs concurrently — channels
    /// are cached, so PVs on the same server share one TCP connection.
    /// One timeout bounds the whole batch.
    ///
    /// ```ignore
    /// let results = client.pvget_many(&["PV:A", "PV:B", "PV:C"]).await;
    /// for (i, r) in results.iter().enumerate() {
    ///     match r {
    ///         Ok(field) => println!("PV[{i}] = {field}"),
    ///         Err(e)    => println!("PV[{i}] failed: {e}"),
    ///     }
    /// }
    /// ```
    pub async fn pvget_many(&self, pv_names: &[&str]) -> Vec<PvaResult<PvField>> {
        use epics_base_rs::runtime::task::{Instant, deadline_from_now, timeout_at};

        struct WarmReq {
            channel: Arc<Channel>,
            warm: super::channel::CachedGet,
            // oneshot the writer-task signal will fulfil
            rx: tokio::sync::oneshot::Receiver<super::server_conn::Reply>,
            server: Arc<super::server_conn::ServerConn>,
        }
        enum Get {
            Failed(PvaError),
            /// No warm op to reuse: a full GET, which leaves one behind.
            Cold(Arc<Channel>),
            Warm(WarmReq),
        }

        // One deadline bounds the whole batch: every wait below runs at once.
        let op_timeout = self.inner.config.timeout;
        let deadline = deadline_from_now(op_timeout);
        let remaining = move || deadline.saturating_duration_since(Instant::now());

        // Phase 1: resolve each channel and arm its warm GET, an op opened
        // with the default request, if it has one.
        let mut gets: Vec<Get> = Vec::with_capacity(pv_names.len());
        for name in pv_names {
            let channel = match self.channel(name).await {
                Ok(c) => c,
                Err(e) => {
                    gets.push(Get::Failed(e));
                    continue;
                }
            };
            let Some(warm) = take_cached_get(&channel, sentinel_all_fields()) else {
                gets.push(Get::Cold(channel));
                continue;
            };
            let armed = match warm.server.upgrade() {
                Some(s) if s.is_alive() => {
                    let (tx, rx) = tokio::sync::oneshot::channel();
                    s.arm_ioid_reusable(warm.ioid, tx).map(|()| (s, rx))
                }
                _ => Err(PvaError::Disconnected),
            };
            gets.push(match armed {
                Ok((server, rx)) => Get::Warm(WarmReq {
                    channel,
                    warm,
                    rx,
                    server,
                }),
                // Stale, or its op went with its channel: run it fresh.
                Err(_) => Get::Cold(channel),
            });
        }

        // Phase 2: queue the GETs back to back, each through its channel's
        // send gate; a circuit's writer drains what is queued into one
        // write, and the reader routes each reply to its ioid's armed
        // slot. A refused send closes its receiver, so Phase 3 runs that
        // GET again.
        for get in &mut gets {
            let Get::Warm(req) = get else { continue };
            let codec = crate::codec::PvaCodec {
                big_endian: matches!(req.server.byte_order(), crate::proto::ByteOrder::Big),
            };
            let get = codec.build_get(req.warm.sid, req.warm.ioid);
            if req.server.send_for_channel_sync(req.warm.sid, get).is_err() {
                req.rx.close();
            }
        }

        // Phase 3: await every reply, cold GET and fallback together.
        epics_base_rs::runtime::task::join_all(gets.into_iter().map(|get| async move {
            let end = timeout_at(deadline, async move {
                let WarmReq {
                    channel,
                    mut warm,
                    rx,
                    server,
                } = match get {
                    Get::Failed(e) => return Err(e),
                    Get::Cold(channel) => {
                        return op_get_value(&channel, remaining()).await;
                    }
                    Get::Warm(req) => req,
                };
                let reply = match rx.await {
                    Ok(reply) => {
                        let frame = reply.settle().await;
                        warm_exec_reply(&server, &mut warm, &frame)
                    }
                    Err(_) => Err(PvaError::Disconnected),
                };
                match reply {
                    Ok(Ok(Some(d))) => {
                        channel.cached_get.lock().keep(warm);
                        Ok(d.value)
                    }
                    // A refusal is the GET's answer, as pvxs hands a refused
                    // re-exec its RemoteError (clientget.cpp:520-526); the op
                    // is not kept, and its drop ends it as `_cancel`.
                    Ok(Err(e)) => Err(e),
                    // A reply the op's earlier ones cannot complete, or its
                    // op went with its channel or circuit (a fault
                    // included): drop the warm GET, which
                    // ends its op, and run the GET again as a fresh one, which
                    // re-queues as pvxs puts a GET back on its channel
                    // (clientget.cpp:380-404).
                    Ok(Ok(None)) | Err(PvaError::Disconnected) => {
                        drop(warm);
                        op_get_value(&channel, remaining()).await
                    }
                    Err(e) => Err(e),
                }
            })
            .await;
            end.unwrap_or(Err(PvaError::Timeout))
        }))
        .await
    }

    /// Streaming multi-PV `pvget`: every GET is *started* before any is
    /// awaited (one tokio task per PV), the client's UDP search is hurried
    /// so siblings discover in parallel, and then each PV's result is
    /// handed to `on_result(idx, result)` the instant *its* task
    /// completes — in completion order, not after the whole batch joins.
    /// `idx` is the PV's position in `pv_names` so the caller can recover
    /// the name. A slow or missing PV does not block its siblings from
    /// starting *or* from being reported, and the batch is bounded by one
    /// timeout instead of N.
    ///
    /// This is the per-operation `.result()` callback shape of pvxs
    /// `pvxget` (`tools/get.cpp:102-133`): the tool `exec()`s every op,
    /// installs a result callback that prints the PV the moment its op
    /// finishes, calls `ctxt.hurryUp()`, and waits once on the shared
    /// completion event. A fast PV is therefore visible before a slow or
    /// missing sibling's timeout expires.
    ///
    /// [`Self::pvget_many_full`] is the ordered-collection wrapper over
    /// this for library callers that need an input-order `Vec`; CLIs that
    /// surface partial progress must call this directly so a completed PV
    /// is printed immediately instead of buffered behind a slow sibling.
    pub async fn pvget_many_full_streaming<F>(
        &self,
        pv_names: &[&str],
        request: Option<&crate::pv_request::PvRequestExpr>,
        mut on_result: F,
    ) where
        F: FnMut(usize, PvaResult<PvGetResult>),
    {
        // The fan-out goes through the executor seam, not `tokio::task`. Every
        // future below is a wait on the client's own channels — the sockets
        // belong to the connection tasks — so it is placeable on any executor
        // and goes on the client's own, as its other tasks do; `JoinSet::spawn` would instead
        // reach for a tokio runtime that a callback-band caller does not have.
        let reactor = match self.inner.pool.bind(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("pvget_many_full_streaming is awaited on an executor"),
        ) {
            Ok(reactor) => reactor,
            Err(e) => {
                for idx in 0..pv_names.len() {
                    on_result(idx, Err(super::channel::copy_of(&e)));
                }
                return;
            }
        };
        let mut set = epics_base_rs::runtime::task::TaskSet::new();
        for (idx, name) in pv_names.iter().enumerate() {
            let client = self.clone();
            let name = name.to_string();
            let request = request.cloned();
            set.spawn(&reactor, async move {
                let r = match &request {
                    Some(req) => client.pvget_with_request_full(&name, req).await,
                    None => client.pvget_full(&name).await,
                };
                (idx, r)
            });
        }
        // All ops started — hurry discovery so the spawned channels
        // search immediately instead of waiting for the periodic tick
        // (pvxs `ctxt.hurryUp()` after the exec loop).
        self.hurry_up().await;
        while let Some(join_result) = set.join_next().await {
            if let Ok((idx, pva_result)) = join_result {
                on_result(idx, pva_result);
            }
        }
    }

    /// Same as [`Self::pvget_many`] but returns full introspection +
    /// server address for each PV, and applies an optional custom
    /// pvRequest (`None` = the default all-fields GET) to every PV.
    /// Results are in input order; a failed PV maps to `Err`.
    ///
    /// Ordered-collection wrapper over
    /// [`Self::pvget_many_full_streaming`] for library callers that want
    /// the whole batch as one `Vec`. CLIs that print partial progress must
    /// call the streaming method directly so a fast PV is reported as soon
    /// as it completes rather than buffered behind the slowest sibling.
    pub async fn pvget_many_full(
        &self,
        pv_names: &[&str],
        request: Option<&crate::pv_request::PvRequestExpr>,
    ) -> Vec<PvaResult<PvGetResult>> {
        let mut results: Vec<PvaResult<PvGetResult>> = (0..pv_names.len())
            .map(|_| Err(PvaError::Timeout))
            .collect();
        self.pvget_many_full_streaming(pv_names, request, |idx, r| {
            results[idx] = r;
        })
        .await;
        results
    }

    /// Streaming multi-PV `pvinfo`: starts a GET_FIELD describe op for
    /// every PV at once, hurries discovery, then hands each PV's result to
    /// `on_result(idx, result)` the instant its task completes — the same
    /// start-all, report-at-completion structure as
    /// [`Self::pvget_many_full_streaming`], mirroring pvxs
    /// `tools/info.cpp:83-112` (`exec()` every op, install a per-op
    /// `.result()` callback, `hurryUp()`, one shared wait). A slow or
    /// missing PV does not block its siblings from being reported, and the
    /// batch is bounded by one timeout. `idx` is the PV's position in
    /// `pv_names`. [`Self::pvinfo_many_full_with_credentials`] is the
    /// ordered-collection wrapper over this.
    pub async fn pvinfo_many_full_streaming<F>(&self, pv_names: &[&str], mut on_result: F)
    where
        F: FnMut(usize, PvaResult<PvInfoResult>),
    {
        // Same seam as `pvget_many_full_streaming`, for the same reason.
        let reactor = match self.inner.pool.bind(
            epics_base_rs::runtime::task::Reactor::current()
                .expect("pvinfo_many_full_streaming is awaited on an executor"),
        ) {
            Ok(reactor) => reactor,
            Err(e) => {
                for idx in 0..pv_names.len() {
                    on_result(idx, Err(super::channel::copy_of(&e)));
                }
                return;
            }
        };
        let mut set = epics_base_rs::runtime::task::TaskSet::new();
        for (idx, name) in pv_names.iter().enumerate() {
            let client = self.clone();
            let name = name.to_string();
            set.spawn(&reactor, async move {
                (idx, client.pvinfo_full_with_credentials(&name).await)
            });
        }
        self.hurry_up().await;
        while let Some(join_result) = set.join_next().await {
            if let Ok((idx, r)) = join_result {
                on_result(idx, r);
            }
        }
    }

    /// Concurrent multi-PV `pvinfo`, input-order collection. Ordered
    /// wrapper over [`Self::pvinfo_many_full_streaming`]; a failed PV maps
    /// to `Err`. CLIs that print partial progress must call the streaming
    /// method directly.
    pub async fn pvinfo_many_full_with_credentials(
        &self,
        pv_names: &[&str],
    ) -> Vec<PvaResult<PvInfoResult>> {
        let mut results: Vec<PvaResult<PvInfoResult>> = (0..pv_names.len())
            .map(|_| Err(PvaError::Timeout))
            .collect();
        self.pvinfo_many_full_streaming(pv_names, |idx, r| {
            results[idx] = r;
        })
        .await;
        results
    }
}

/// Snapshot returned by [`PvaClient::report`]. pvxs Report
/// counterpart, summary-only.
#[derive(Debug, Clone)]
pub struct ClientReport {
    /// Channels currently registered in the local cache (any state).
    pub channels_total: usize,
    /// Channels that have a live `ServerConn` and a server-assigned sid.
    pub channels_active: usize,
    /// Channels currently issuing UDP search requests.
    pub channels_searching: usize,
    /// Channels mid-TCP-handshake / mid-CREATE_CHANNEL.
    pub channels_connecting: usize,
    /// Channels explicitly closed via `pvclient.close()`.
    pub channels_closed: usize,
    /// Configured TCP name-server count.
    pub name_servers: usize,
    /// True when the client is in direct-server mode (no UDP search).
    pub direct_mode: bool,
    /// live per-server-connection byte counters. pvxs
    /// `Context::report` parity at the "connection list" level.
    pub connections: Vec<ConnReport>,
}

/// one entry in [`ClientReport::connections`] — a live
/// connection to a PVA server with its byte counters and the channels it
/// carries. Mirrors pvxs `Report::Connection` (netcommon.h:54-68).
#[derive(Debug, Clone)]
pub struct ConnReport {
    /// Server endpoint this connection talks to.
    pub peer: std::net::SocketAddr,
    /// Bytes read off this connection's socket (since the last zeroing
    /// report — `report()` or `report_zeroed(true)`).
    pub bytes_rx: u64,
    /// Bytes written to this connection's socket.
    pub bytes_tx: u64,
    /// Whether the connection is currently alive.
    pub alive: bool,
    /// The channels currently bound to this connection, each with its own
    /// byte counters. pvxs `Report::Connection::channels`
    /// (src/client.cpp:495-496).
    pub channels: Vec<ChanReport>,
}

/// one channel entry in [`ConnReport::channels`]. Mirrors pvxs
/// `Report::Channel` (netcommon.h:43-52): the PV name plus the channel's
/// own transmit/receive byte counters.
#[derive(Debug, Clone)]
pub struct ChanReport {
    /// PV name of the channel.
    pub name: String,
    /// Server-assigned channel id (SID).
    pub sid: u32,
    /// Bytes received for this channel's operations (since the last
    /// zeroing report — `report()` or `report_zeroed(true)`).
    pub bytes_rx: u64,
    /// Bytes transmitted for this channel's operations.
    pub bytes_tx: u64,
}

/// Builder for a connect operation. Configure callbacks then call `exec()`
/// to register them on the channel. The returned [`ConnectHandle`] owns the
/// registration — drop it to stop watching.
pub struct ConnectBuilder<'a> {
    client: &'a PvaClient,
    pv_name: String,
    on_connect: Option<ConnectCb>,
    on_disconnect: Option<ConnectCb>,
    /// Per-call forced server pinning. Mirrors pvxs
    /// `ConnectBuilder::server(s)` (client.h:952).
    server: Option<SocketAddr>,
    /// Whether dropping the returned [`ConnectHandle`] also drops the edges
    /// it has not delivered yet. Modeled on pvxs `syncCancel(bool)`
    /// (client.h:950), but unlike pvxs this flag does NOT make `Drop` block;
    /// the synchronous teardown boundary is [`ConnectHandle::wait`]. See the
    /// [`ConnectHandle`] docs.
    sync_cancel: bool,
}

impl<'a> ConnectBuilder<'a> {
    /// Register a callback that fires every time the channel becomes
    /// Active (initial connect + every reconnect).
    pub fn on_connect<F>(mut self, f: F) -> Self
    where
        F: Fn() + Send + Sync + 'static,
    {
        self.on_connect = Some(Box::new(f));
        self
    }

    /// Register a callback that fires every time the channel leaves
    /// Active (disconnect + close).
    pub fn on_disconnect<F>(mut self, f: F) -> Self
    where
        F: Fn() + Send + Sync + 'static,
    {
        self.on_disconnect = Some(Box::new(f));
        self
    }

    /// Pin the channel to a specific server, bypassing UDP search.
    /// Mirrors pvxs `ConnectBuilder::server(s)`.
    pub fn server(mut self, addr: SocketAddr) -> Self {
        self.server = Some(addr);
        self
    }

    /// Select what dropping the returned [`ConnectHandle`] does with the
    /// edges it has not delivered yet: `true` (the default) drops them,
    /// `false` still delivers them. Modeled on pvxs
    /// `ConnectBuilder::syncCancel(b)` (client.h:950), but — unlike pvxs's
    /// blocking destructor — neither value makes `Drop` synchronous. Use
    /// [`ConnectHandle::wait`] for a synchronous teardown boundary. See the
    /// [`ConnectHandle`] docs.
    pub fn sync_cancel(mut self, sync: bool) -> Self {
        self.sync_cancel = sync;
        self
    }

    /// Register the connect operation on the channel, as pvxs
    /// `ConnectBuilder::exec` adds a connector to the channel it builds
    /// (src/client.cpp:268-283). The callbacks run on the client's callback
    /// thread, as pvxs runs them on its worker, one edge at a time in the
    /// order the channel made them: first the state the channel is in now
    /// (`on_disconnect` for a channel not yet connected, `on_connect` for an
    /// already-active shared one), then each connect and disconnect. A lost
    /// circuit fires `on_disconnect` once, and the channel searches and
    /// reconnects itself for as long as a connect holds it, without any
    /// GET/PUT/MONITOR, as pvxs keeps a built channel in its search ring.
    /// The channel stays in the client's channel map so other ops can keep
    /// using it.
    pub async fn exec(self) -> PvaResult<ConnectHandle> {
        let ch = match self.server {
            Some(addr) => {
                self.client
                    .channel_with_forced(&self.pv_name, Some(addr))
                    .await?
            }
            None => self.client.channel(&self.pv_name).await?,
        };
        let connector = Arc::new(Connector::new(self.on_connect, self.on_disconnect));
        let callbacks = Arc::downgrade(&ch.add_connector(&connector)?);
        Ok(ConnectHandle {
            ch,
            connector,
            callbacks,
            sync_cancel: self.sync_cancel,
        })
    }
}

/// Handle returned by [`ConnectBuilder::exec`]. Drop it to remove the
/// connect from its channel; the channel itself is unaffected.
///
/// **The synchronous teardown boundary is [`ConnectHandle::wait`], never
/// `Drop`.** pvxs `~Connect()` runs `loop.tryInvoke(syncCancel, ...)`
/// (src/client.cpp:255-267) and, with the default `syncCancel(true)`, *blocks
/// the destructor* until the worker has removed the connector and any
/// in-progress callback has completed. Async Rust cannot block in `Drop`, so
/// `wait()` is the explicit, awaitable equivalent and the only teardown after
/// which no further callback can fire. (Rust callbacks are `'static`, so they
/// cannot borrow a caller stack frame the way a pvxs lambda can.)
///
/// `Drop` removes the connect at once, so the channel records no edge for it
/// after, but it never waits for a callback already running:
///
/// - `sync_cancel(true)` (the builder default): edges recorded but not yet
///   delivered are dropped.
/// - `sync_cancel(false)`: they are still delivered.
pub struct ConnectHandle {
    ch: Arc<Channel>,
    connector: Arc<Connector>,
    /// The thread its callbacks run on, which each run holds: gone, none is
    /// queued or running. Weak, so a handle kept past its client's close
    /// does not keep the thread, as a pvxs `Connect` does not keep its
    /// context's worker.
    callbacks: std::sync::Weak<ClientThread>,
    sync_cancel: bool,
}

impl ConnectHandle {
    /// Resolves once the channel can never connect again: it, or its client,
    /// was closed. Until then it keeps searching and reconnecting itself.
    pub async fn closed(&self) {
        self.ch.until_closed().await;
    }

    /// Remove the connect and await the callback thread past any callback of
    /// it already queued or running. This is the guaranteed-synchronous
    /// teardown — after it returns no further callback can fire (pvxs
    /// `syncCancel(true)` semantics, exposed explicitly so the caller chooses
    /// when to await). Independent of the builder flag.
    pub async fn wait(self) {
        self.connector.stop();
        self.ch.remove_connector(&self.connector);
        // One worker runs the callback thread's queue in order, so this runs
        // after any run of the connector queued before it.
        if let Some(callbacks) = self.callbacks.upgrade() {
            let _ = callbacks.spawn(self.ch.reactor(), async {}).await;
        }
    }
}

impl Drop for ConnectHandle {
    fn drop(&mut self) {
        if self.sync_cancel {
            self.connector.stop();
        }
        self.ch.remove_connector(&self.connector);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // The default monitor must be non-pipelined, matching pvxs
    // `MonitorBuilder` (`clientmon.cpp:50` `pipeline=false`). The builder
    // default `pipeline_size` is the single origin of the default-path
    // `MonitorFlow::window(..)` decision, so pinning it to 0 keeps every
    // default monitor INIT a plain `0x08` (no credit trailer / ACKs).
    #[test]
    fn default_monitor_is_non_pipelined() {
        let b = PvaClientBuilder::new();
        assert_eq!(b.pipeline_size, 0, "default monitor must be non-pipelined");
        let flow = super::super::ops_v2::MonitorFlow::window(b.pipeline_size);
        assert!(!flow.pipeline, "window(default) must yield a plain monitor");
        // Opt-in still works: a non-zero builder window pipelines.
        assert!(PvaClientBuilder::new().pipeline_size(4).pipeline_size > 0);
    }

    /// A zero or sub-round-trip TCP timeout is held to pvxs's bounds, so the
    /// client still connects.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_tcp_timeout_under_the_floor_still_connects() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, PvaServerConfig, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("TMO:FLOOR:PV", pv);
        let server = PvaServer::start(Arc::new(source), PvaServerConfig::isolated()).unwrap();
        for tmo in [Duration::ZERO, Duration::from_micros(1)] {
            let client = PvaClient::builder()
                .server_addr(server.tcp_addr())
                .timeout(fact_budget::FACT_BUDGET)
                .tcp_timeout(tmo)
                .build();
            client
                .pvget("TMO:FLOOR:PV")
                .await
                .unwrap_or_else(|e| panic!("tcp_timeout {tmo:?}: {e}"));
        }
    }

    /// Whether the engine `client` searches with has been started.
    fn searches(client: &PvaClient) -> bool {
        let search = client.inner.search.lock();
        search.as_ref().is_some_and(|s| s.engine.get().is_some())
    }

    /// Deriving a client starts no engine; its first search starts the one its
    /// parent searches with too.
    #[epics_macros_rs::epics_test]
    async fn a_derived_client_starts_the_engine_it_shares() {
        let beacons = named_port::HeldPort::udp();
        let parent = PvaClient::builder()
            .addr_list(Vec::new())
            .auto_addr_list(false)
            .name_servers(Vec::new())
            .broadcast_port(beacons.port)
            .build();
        let alice = parent.with_asserted_identity(
            "alice",
            "peer-host",
            AssertedIdentity {
                downstream_method: "ca".into(),
                downstream_authority: String::new(),
            },
        );
        assert!(!searches(&parent) && !searches(&alice));
        alice.start().await.expect("the engine starts");
        assert!(searches(&parent), "alice started an engine of its own");
    }

    /// A client bound to one server searches for nothing, so no call starts
    /// a search engine for it.
    #[epics_macros_rs::epics_test]
    async fn a_client_bound_to_one_server_starts_no_search_engine() {
        let client = PvaClient::builder()
            .server_addr("127.0.0.1:5075".parse().unwrap())
            .build();
        client.hurry_up().await;
        client.cache_clear("").await;
        client.ignore_server_guids(Vec::new());
        client.pvget_many_full(&[], None).await;
        client.pvinfo_many_full_streaming(&[], |_, _| ()).await;
        assert!(!searches(&client), "a cache or hurry call started one");
        client.start().await.unwrap();
        let ping = client.ping_all().await.err().map(|e| e.to_string());
        let discover = client.discover().await.err().map(|e| e.to_string());
        assert!(ping.is_some(), "ping_all sent nothing yet returned Ok");
        assert_eq!(ping, discover, "ping_all fails as discover does");
        assert!(!searches(&client), "a search call started one");
    }

    // ── cache_clear CacheAction policy (pvxs Clean/Drop/Disconnect) ─────────

    /// Must be called from an async test body — see `channel.rs`'s
    /// `make_channel`: the executor is part of a `Channel`, not of its caller.
    fn cache_test_channel(name: &str) -> Arc<Channel> {
        let addr: SocketAddr = "127.0.0.1:5075".parse().unwrap();
        Arc::new(Channel::new_direct(
            crate::test_reactor(),
            name.to_string(),
            "user".into(),
            "host".into(),
            std::time::Duration::from_secs(1),
            ConnectionPool::new(),
            addr,
        ))
    }

    /// One cached entry, as the cache holds it.
    fn cache_test_entry(name: &str) -> CacheEntry {
        CacheEntry::new(cache_test_channel(name))
    }

    /// Boundary: the sweep that first sees an entry unused, versus the one
    /// after it. `Clean` is mark-then-sweep, so an unused entry survives its
    /// first pass and is collected on the second — pvxs `928d572`, whose bug
    /// was that the mark was set before it was tested and so every pass acted
    /// as the second one.
    #[epics_macros_rs::epics_test]
    async fn cache_action_clean_marks_before_it_sweeps() {
        let mut chans: HashMap<String, CacheEntry> = HashMap::new();
        chans.insert("unused".into(), cache_test_entry("unused"));
        let in_use = cache_test_channel("in_use");
        chans.insert("in_use".into(), CacheEntry::new(Arc::clone(&in_use))); // extra live ref

        // First pass: unused but unmarked, so it is marked and kept.
        let removed = apply_cache_action(&mut chans, "", CacheAction::Clean);
        assert!(
            chans.contains_key("unused"),
            "the first Clean to see an entry unused only marks it"
        );
        assert!(removed.is_empty(), "and removes nothing");

        // Second pass: already marked, so it is collected.
        let removed = apply_cache_action(&mut chans, "", CacheAction::Clean);
        assert!(
            !chans.contains_key("unused"),
            "the next Clean sweeps the marked entry"
        );
        assert_eq!(removed.len(), 1, "only the unused channel is removed");
        assert!(
            chans.contains_key("in_use"),
            "Clean preserves an in-use channel (use_count > 1) on every pass"
        );

        // And an in-use entry is never marked, however many passes run — so it
        // is not one sweep away from collection the moment its last op ends.
        apply_cache_action(&mut chans, "", CacheAction::Clean);
        assert!(
            !chans.get("in_use").expect("in_use entry").garbage,
            "an in-use entry carries no mark"
        );
        drop(in_use);
        let removed = apply_cache_action(&mut chans, "", CacheAction::Clean);
        assert!(
            chans.contains_key("in_use"),
            "the pass that first finds it unused marks it rather than sweeping it"
        );
        assert!(removed.is_empty());
    }

    /// Boundary: a cache hit between the mark and the sweep. Use clears the
    /// mark, so a client that keeps re-opening the same PV name never loses its
    /// cached channel to the GC — the point of the grace period.
    #[epics_macros_rs::epics_test]
    async fn a_cache_hit_clears_the_gc_mark() {
        let client = PvaClient::builder().build();
        // Direct-server so `channel()` needs no UDP search.
        client
            .inner
            .channels
            .write()
            .insert("pv".into(), cache_test_entry("pv"));

        // One pass marks it.
        {
            let mut chans = client.inner.channels.write();
            apply_cache_action(&mut chans, "", CacheAction::Clean);
            assert!(chans.get("pv").expect("entry").garbage, "marked");
        }
        // A hit is use.
        let held = client.channel("pv").await.expect("cache hit");
        assert!(
            !client
                .inner
                .channels
                .read()
                .get("pv")
                .expect("entry")
                .garbage,
            "a cache hit clears the mark"
        );
        drop(held);
        // So the next pass is a first pass again, and marks rather than sweeps.
        let removed = {
            let mut chans = client.inner.channels.write();
            apply_cache_action(&mut chans, "", CacheAction::Clean)
        };
        assert!(removed.is_empty(), "the grace period restarted");
        assert!(client.inner.channels.read().contains_key("pv"));
    }

    /// Dropping the last clone of a client closes it, as `close()` does, so a
    /// channel a handle still holds stops searching and reconnecting.
    #[epics_macros_rs::epics_test]
    async fn dropping_the_last_client_clone_closes_it() {
        let client = PvaClient::builder()
            .server_addr("127.0.0.1:5075".parse().unwrap())
            .build();
        let held = client.channel("pv").await.expect("channel");
        let clone = client.clone();
        drop(client);
        assert!(!held.is_closed(), "a clone still holds the client");
        drop(clone);
        assert!(held.is_closed(), "the last drop closed it");
    }

    /// `cache_clear` evicts an unused channel in one call, whether or not a
    /// periodic sweep has marked it, and still keeps an in-use one.
    #[epics_macros_rs::epics_test]
    async fn one_cache_clear_evicts_an_unused_channel() {
        let client = PvaClient::builder()
            .server_addr("127.0.0.1:5075".parse().unwrap())
            .build();
        let held = cache_test_channel("held");
        {
            let mut chans = client.inner.channels.write();
            chans.insert("unused".into(), cache_test_entry("unused"));
            chans.insert("held".into(), CacheEntry::new(Arc::clone(&held)));
        }
        client.cache_clear("").await;
        let chans = client.inner.channels.read();
        assert!(!chans.contains_key("unused"), "one call evicts it");
        assert!(chans.contains_key("held"), "an in-use channel stays");
    }

    #[epics_macros_rs::epics_test]
    async fn cache_action_drop_removes_in_use_unconditionally() {
        let mut chans: HashMap<String, CacheEntry> = HashMap::new();
        let in_use = cache_test_channel("pv");
        chans.insert("pv".into(), CacheEntry::new(Arc::clone(&in_use)));

        let removed = apply_cache_action(&mut chans, "pv", CacheAction::Drop);
        assert!(
            !chans.contains_key("pv"),
            "Drop removes an in-use channel unconditionally"
        );
        assert_eq!(removed.len(), 1);
    }

    #[epics_macros_rs::epics_test]
    async fn cache_action_disconnect_removes_the_channel() {
        let mut chans: HashMap<String, CacheEntry> = HashMap::new();
        let in_use = cache_test_channel("pv");
        chans.insert("pv".into(), CacheEntry::new(Arc::clone(&in_use)));

        let removed = apply_cache_action(&mut chans, "pv", CacheAction::Disconnect);
        assert!(!chans.contains_key("pv"), "Disconnect removes the channel");
        assert_eq!(removed.len(), 1);
    }

    #[epics_macros_rs::epics_test]
    async fn cache_action_empty_name_is_wildcard() {
        let mut chans: HashMap<String, CacheEntry> = HashMap::new();
        chans.insert("a".into(), cache_test_entry("a"));
        chans.insert("b".into(), cache_test_entry("b"));

        let removed = apply_cache_action(&mut chans, "", CacheAction::Drop);
        assert!(chans.is_empty(), "empty name sweeps every cached channel");
        assert_eq!(removed.len(), 2);
    }

    #[epics_macros_rs::epics_test]
    async fn periodic_cache_cleaner_sweeps_only_unreferenced_channels() {
        // Drive the same loop the client arms on its first cached channel.
        // `tokio`'s "full" feature excludes "test-util", so paused time is
        // unavailable here; a short real interval plus bounded polling keeps the
        // test deterministic without depending on one sleep landing on a tick.
        let client = PvaClient::builder().build();
        let period = Period::from_millis(NonZeroU64::new(25).unwrap());
        crate::test_reactor().spawn(cache_clean_loop(Arc::downgrade(&client.inner), period));

        // (a) a cached channel with no external Arc is swept within a few ticks.
        client
            .inner
            .channels
            .write()
            .insert("unused".into(), cache_test_entry("unused"));
        let mut swept = false;
        for _ in 0..200 {
            if !client.inner.channels.read().contains_key("unused") {
                swept = true;
                break;
            }
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            swept,
            "cleaner removes a cached channel with no live external reference"
        );

        // (b) a channel with an extra live Arc survives repeated sweeps.
        let held = cache_test_channel("held");
        client
            .inner
            .channels
            .write()
            .insert("held".into(), CacheEntry::new(Arc::clone(&held)));
        epics_base_rs::runtime::task::sleep(period.get() * 5).await;
        assert!(
            client.inner.channels.read().contains_key("held"),
            "cleaner preserves a channel that still has a live external reference"
        );

        // (c) once that extra reference drops, a later sweep removes it.
        drop(held);
        let mut swept = false;
        for _ in 0..200 {
            if !client.inner.channels.read().contains_key("held") {
                swept = true;
                break;
            }
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            swept,
            "cleaner removes the channel on a sweep after its last external ref drops"
        );
    }

    #[epics_macros_rs::epics_test]
    async fn periodic_cache_cleaner_exits_when_client_dropped() {
        let client = PvaClient::builder().build();
        let weak = Arc::downgrade(&client.inner);
        let handle = crate::test_reactor().spawn(cache_clean_loop(
            weak.clone(),
            Period::from_millis(NonZeroU64::new(25).unwrap()),
        ));

        // Dropping the only PvaClient clone releases the last strong ref; the
        // cleaner's next `Weak::upgrade` fails and the task returns.
        drop(client);
        assert_eq!(weak.strong_count(), 0, "no strong ClientInner ref remains");
        let mut finished = false;
        for _ in 0..200 {
            if handle.is_finished() {
                finished = true;
                break;
            }
            epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            finished,
            "cleaner task exits once the last PvaClient clone is dropped"
        );
    }

    // A client built with both `share_udp(true)` and a
    // non-empty `name_servers` list must keep its name servers, which only
    // its own engine carries.
    #[epics_macros_rs::epics_test]
    async fn mr_r9_share_udp_with_name_servers_uses_per_client_engine() {
        let ns: SocketAddr = "127.0.0.1:5099".parse().unwrap();
        let client = PvaClient::builder()
            .share_udp(true)
            .name_servers(vec![ns])
            .build();

        // Resolving the engine must spawn a per-client engine.
        let engine = client.search_engine().await.expect("engine spawn");
        assert!(engine.is_some());
        assert!(searches(&client), "per-client engine must be populated");
    }

    /// Concurrent first callers get one per-client engine: each spawn binds
    /// sockets and, with nowhere to search, logs the empty-destination line.
    /// Workers in parallel, as pvget's op task and `hurry_up` are; a
    /// current-thread executor never interleaves the two spawns.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn concurrent_first_callers_spawn_one_engine() {
        // Any client with nowhere to search logs the same line to the
        // process's errlog.
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let client = PvaClient::builder()
            .auto_addr_list(false)
            .addr_list(Vec::new())
            .build();
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let reactor = epics_base_rs::runtime::task::Reactor::current().expect("executor");
        let mut set = epics_base_rs::runtime::task::TaskSet::new();
        for _ in 0..8 {
            let client = client.clone();
            set.spawn(&reactor, async move {
                client
                    .search_engine()
                    .await
                    .map(|e| assert!(e.is_some(), "a searching client"))
            });
        }
        while let Some(r) = set.join_next().await {
            r.expect("task").expect("engine");
        }
        let heard = errlog
            .finish()
            .iter()
            .filter(|m| m.contains("no search destinations"))
            .count();
        assert_eq!(heard, 1);
    }

    /// `share_udp` shares beacon receive and nothing else, as pvxs's
    /// `shareUDP` shares only the UDP manager: each sharing client runs its
    /// own engine, and one beacon on the shared port reaches every one.
    #[epics_macros_rs::epics_test]
    async fn sharing_clients_run_their_own_engines_and_all_hear_one_beacon() {
        two_clients_hear_one_beacon(|b| b.share_udp(true)).await;
    }

    /// pvxs shares by default (`Config::UDP = true`, client.h:1044).
    #[epics_macros_rs::epics_test]
    async fn default_clients_share_beacon_receive() {
        two_clients_hear_one_beacon(|b| b).await;
    }

    async fn two_clients_hear_one_beacon(share: fn(PvaClientBuilder) -> PvaClientBuilder) {
        use crate::proto::{ByteOrder, Command, PvaHeader, WriteExt};
        use fact_budget::FACT_BUDGET;

        let held = named_port::HeldPort::udp();
        let port = held.port;
        let client = || {
            share(PvaClient::builder())
                .addr_list(Vec::new())
                .auto_addr_list(false)
                .broadcast_port(port)
                .name_servers(Vec::new())
                .build()
        };
        let (a, b) = (client(), client());
        let (ea, eb) = (
            a.search_engine().await.expect("engine").expect("searching"),
            b.search_engine().await.expect("engine").expect("searching"),
        );
        let engine_of = |c: &PvaClient| c.inner.search.lock().clone().expect("open");
        assert!(
            !Arc::ptr_eq(&engine_of(&a), &engine_of(&b)),
            "each sharing client has its own engine"
        );

        let guid = [0x5au8; 12];
        let tcp_port = 5098u16;
        let order = ByteOrder::Little;
        let mut payload = Vec::new();
        payload.extend_from_slice(&guid);
        payload.put_u8(0); // flags
        payload.put_u8(1); // seq
        payload.put_u16(0, order); // change count
        payload.extend_from_slice(&[0u8; 16]); // wildcard: the source stands in
        payload.put_u16(tcp_port, order);
        crate::proto::encode_string_into("tcp", order, &mut payload);
        payload.put_u8(0xFF); // no server status
        let mut frame = Vec::new();
        PvaHeader::application(true, order, Command::Beacon.code(), payload.len() as u32)
            .write_into(&mut frame);
        frame.extend_from_slice(&payload);

        let tx = std::net::UdpSocket::bind("127.0.0.1:0").expect("tx bind");
        let server = SocketAddr::from(([127, 0, 0, 1], tcp_port));
        let deadline = epics_base_rs::runtime::task::deadline_from_now(FACT_BUDGET);
        // Re-sent each round: one loopback datagram may be dropped.
        while ea.beacon_guid_for(server) != Some(guid) || eb.beacon_guid_for(server) != Some(guid) {
            assert!(
                epics_base_rs::runtime::task::Instant::now() < deadline,
                "one beacon must reach every sharing client: a={:?} b={:?}",
                ea.beacon_guid_for(server),
                eb.beacon_guid_for(server)
            );
            tx.send_to(&frame, ("127.0.0.1", port))
                .expect("send beacon");
            epics_base_rs::runtime::task::sleep(Duration::from_millis(20)).await;
        }
    }

    /// At the *context* layer: a one-shot client op against a
    /// never-resolving server must fail at the operation-level timeout, NOT
    /// hang. `ensure_active()` has no timeout of its own, so `pvconnect`
    /// and `pvget*`/`pvput*` resolve through
    /// `ops_v2::ensure_active_with_op_timeout`.
    ///
    /// Companion to `channel::tests::initial_search_failure_is_owned_by_op_timeout_not_200ms`,
    /// which guards the same invariant at the `ensure_active` layer; this
    /// guards that the public `context.rs` one-shot APIs actually route
    /// through the op-timeout owner rather than bare `ensure_active`.
    // Drives a search that never resolves and asserts the op-timeout owner
    // fires; the search engine's spawned tick `interval` now runs on the
    // reactor-less callback pool under `exec_backend` (§4.2 UDP search is
    // deferred). Reactor-dependent — gated out on the exec backend (stage
    // 3).
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "current_thread")]
    async fn pva_fr_12_one_shot_ops_fail_at_op_timeout_not_hang() {
        use std::time::Duration;
        // Suppress broadcast so no LAN server resolves the channel out
        // from under the test.
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_AUTO_ADDR_LIST", "NO"),
            ("EPICS_PVA_ADDR_LIST", ""),
        ]) {
            return;
        }
        let op_timeout = Duration::from_millis(400);
        // The client's own engine has no broadcast targets
        // (AUTO_ADDR_LIST=NO), so searches never resolve.
        let client = PvaClient::builder().timeout(op_timeout).build();

        // 20 s outer guard: if the one-shot op hangs (bypass reintroduced)
        // the guard fires and `.expect` panics with the diagnostic; a
        // bounded op resolves (with an error) at ~op_timeout, well inside.
        let guard = Duration::from_secs(20);

        // 1) connect-and-return path (was bare `ensure_active` in pvconnect).
        let t0 = std::time::Instant::now();
        let connect = tokio::time::timeout(guard, client.pvconnect("PVAFR12:CTX:MISSING:1"))
            .await
            .expect(
                "pvconnect hung past 20 s — one-shot resolve is not bounded \
                 by op_timeout (bypass reintroduced in context.rs)",
            );
        let connect_elapsed = t0.elapsed();
        assert!(connect.is_err(), "pvconnect to a missing PV must error");
        assert!(
            connect_elapsed >= op_timeout,
            "pvconnect must wait the op timeout, got {connect_elapsed:?}"
        );

        // 2) a request-carrying GET.
        let req = crate::pv_request::PvRequestBuilder::new()
            .field("value")
            .build();
        let t1 = std::time::Instant::now();
        let get = tokio::time::timeout(
            guard,
            client.pvget_with_request("PVAFR12:CTX:MISSING:2", &req),
        )
        .await
        .expect(
            "pvget_with_request hung past 20 s — the request-carrying GET \
             bypassed the op-timeout owner",
        );
        let get_elapsed = t1.elapsed();
        assert!(
            get.is_err(),
            "pvget_with_request to a missing PV must error"
        );
        assert!(
            get_elapsed >= op_timeout,
            "pvget_with_request must wait the op timeout, got {get_elapsed:?}"
        );
    }

    /// `ConnectBuilder::exec()`
    /// must fire the pvxs initial callback for the not-yet-connected
    /// channel WITHOUT depending on a separate GET/PUT/MONITOR
    /// operation. pvxs fires `onDisconnect` right after `Channel::build`
    /// when the channel is not yet active (src/client.cpp:274-282); the old
    /// passive watcher fired nothing for the initial idle state and only
    /// produced events if some other op happened to resolve the channel.
    ///
    /// A forced-server connect to an address with no server keeps the
    /// channel Idle, so no `on_connect` can race in — the only callback
    /// expected is the initial `on_disconnect`, and it must arrive with
    /// no other operation issued on the client.
    #[epics_macros_rs::epics_test]
    async fn pva_rs_48_connect_fires_initial_on_disconnect_without_other_op() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::time::Duration;

        let dead: SocketAddr = "127.0.0.1:1".parse().unwrap();
        let client = PvaClient::builder()
            .timeout(Duration::from_millis(300))
            .build();

        let fired = std::sync::Arc::new(AtomicUsize::new(0));
        let f = fired.clone();
        let handle = client
            .connect("PVA48:NOOP")
            .server(dead)
            .on_disconnect(move || {
                f.fetch_add(1, Ordering::SeqCst);
            })
            .exec()
            .await
            .expect("connect builder");

        // No pvget/pvput/monitor is issued. The initial on_disconnect
        // must still fire promptly.
        epics_base_rs::runtime::task::timeout(Duration::from_secs(2), async {
            loop {
                if fired.load(Ordering::SeqCst) >= 1 {
                    break;
                }
                epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
            }
        })
        .await
        .expect("initial on_disconnect must fire without a separate operation");

        drop(handle);
    }

    /// Holds the client's callback thread until the returned sender is
    /// dropped or sent to, so what is queued behind it waits there.
    async fn hold_callback_thread(ch: &Arc<Channel>) -> std::sync::mpsc::Sender<()> {
        let (release, held) = std::sync::mpsc::channel::<()>();
        let (started, running) = tokio::sync::oneshot::channel();
        drop(ch.callbacks().unwrap().spawn(ch.reactor(), async move {
            let _ = started.send(());
            let _ = held.recv();
        }));
        epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, running)
            .await
            .expect("the callback thread never ran the hold")
            .unwrap();
        release
    }

    /// Runs on the client's callback thread behind everything queued there.
    async fn callback_thread_drained(ch: &Arc<Channel>) {
        epics_base_rs::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            ch.callbacks().unwrap().spawn(ch.reactor(), async {}),
        )
        .await
        .expect("the callback thread never drained")
        .unwrap();
    }

    /// A client that closes after a monitor's channel passed its shutdown
    /// gate and before the monitor starts refuses it as that gate does: the
    /// callback thread it would start on is released with the client.
    #[epics_macros_rs::epics_test]
    async fn a_monitor_starting_as_its_client_closes_is_refused_as_closed() {
        let client = PvaClient::builder()
            .server_addr(SocketAddr::from(([127, 0, 0, 1], 9)))
            .build();
        let ch = client
            .channel("CLOSING:PV")
            .await
            .expect("the channel builds before the close");
        client.close();
        let started = crate::client_native::ops_v2::op_monitor_raw_frames_handle(
            ch,
            &[],
            4,
            |_, _, _| {},
            |_| {},
        );
        let refused = started.err().expect("a closed client starts no monitor");
        assert!(
            matches!(&refused, PvaError::Protocol(m) if m == "context closed"),
            "{refused}"
        );
    }

    /// Every teardown of a handle `exec` built removes its connect: `Drop` in
    /// either `sync_cancel` mode, and `wait()`. Its callbacks are dropped, and
    /// the channel stops resolving itself at once: it makes no further connect
    /// attempt, and nothing else then holds it.
    #[epics_macros_rs::epics_test]
    async fn every_connect_handle_teardown_removes_its_connect() {
        use fact_budget::FACT_BUDGET;

        /// Lives in the connect's callback, so it drops with the connect.
        struct Watched {
            called: epics_base_rs::runtime::sync::mpsc::UnboundedSender<()>,
            gone: epics_base_rs::runtime::sync::mpsc::UnboundedSender<()>,
        }
        impl Watched {
            fn call(&self) {
                let _ = self.called.send(());
            }
        }
        impl Drop for Watched {
            fn drop(&mut self) {
                let _ = self.gone.send(());
            }
        }

        // Each connect attempt is accepted and dropped, so the channel keeps
        // retrying until it is released.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let dead = listener.local_addr().unwrap();
        let (attempt, attempts) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for sock in listener.incoming() {
                // Before the drop, which ends the attempt for the client.
                if attempt.send(()).is_err() {
                    break;
                }
                drop(sock);
            }
        });
        let client = PvaClient::builder().timeout(FACT_BUDGET).build();
        for (n, (sync_cancel, wait)) in [(true, false), (false, false), (true, true)]
            .into_iter()
            .enumerate()
        {
            let (called, mut calls) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let (gone, mut gone_rx) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
            let watched = Watched { called, gone };
            let handle = client
                .connect(&format!("TEARDOWN:{n}"))
                .server(dead)
                .sync_cancel(sync_cancel)
                .on_disconnect(move || watched.call())
                .exec()
                .await
                .expect("connect builder");
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, calls.recv())
                .await
                .expect("the connect never fired its initial on_disconnect");
            // Torn down while the channel waits out the holdoff its failed
            // attempt armed, so only stopping it keeps it from trying again.
            let tried = std::time::Instant::now();
            while !handle.ch.holdoff_armed() {
                assert!(tried.elapsed() < FACT_BUDGET, "no attempt failed");
                epics_base_rs::runtime::task::yield_now().await;
            }
            while attempts.try_recv().is_ok() {}
            let channel = Arc::downgrade(&handle.ch);
            let mode = format!("sync_cancel({sync_cancel}), wait: {wait}");
            if wait {
                handle.wait().await;
            } else {
                drop(handle);
            }
            epics_base_rs::runtime::task::timeout(FACT_BUDGET, gone_rx.recv())
                .await
                .unwrap_or_else(|_| panic!("{mode}: the callbacks outlived the handle"));
            #[derive(Debug)]
            enum After {
                Attempt,
                Released,
            }
            fact_budget::barrier::until_async(
                "the channel is released, with no attempt, once its connect is gone",
                |a| matches!(a, After::Attempt),
                |a| matches!(a, After::Released),
                async |remaining| {
                    let end = epics_base_rs::runtime::time::deadline_from_now(remaining);
                    while std::time::Instant::now() < end {
                        if attempts.try_recv().is_ok() {
                            return Some(After::Attempt);
                        }
                        if channel.upgrade().is_none() {
                            return Some(After::Released);
                        }
                        epics_base_rs::runtime::task::yield_now().await;
                    }
                    None
                },
            )
            .await;
        }
    }

    /// `sync_cancel` selects what `Drop` does with the edges recorded but not
    /// yet delivered: `true` drops them, `false` still delivers them. The
    /// callback thread is held, so the initial edge is queued at the drop.
    #[epics_macros_rs::epics_test]
    async fn sync_cancel_selects_whether_drop_delivers_queued_edges() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let dead: SocketAddr = "127.0.0.1:1".parse().unwrap();
        let client = PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        let ch = client
            .channel_with_forced("SYNC:HOLD", Some(dead))
            .await
            .unwrap();
        for sync_cancel in [true, false] {
            let fired = Arc::new(AtomicUsize::new(0));
            let release = hold_callback_thread(&ch).await;
            let handle = client
                .connect("SYNC:PV")
                .server(dead)
                .sync_cancel(sync_cancel)
                .on_disconnect({
                    let fired = fired.clone();
                    move || {
                        fired.fetch_add(1, Ordering::SeqCst);
                    }
                })
                .exec()
                .await
                .expect("connect builder");
            drop(handle);
            drop(release);
            callback_thread_drained(&ch).await;
            assert_eq!(
                fired.load(Ordering::SeqCst),
                usize::from(!sync_cancel),
                "sync_cancel({sync_cancel}): the queued initial on_disconnect"
            );
        }
    }

    /// A string PV holds a put argument's bytes, UTF-8 or not.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn an_argument_that_is_not_utf8_is_put_as_its_bytes() {
        use crate::pvdata::{FieldDesc, PvField, ScalarType, ScalarValue, Value};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open_value(Value::create_from(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::String))].into(),
        }))
        .unwrap();
        let source = SharedSource::new();
        source.add("BYTES:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();

        client
            .pvput_args_bytes("BYTES:PV", &[b"a\xe9 b"], None)
            .await
            .expect("put");
        let PvField::Structure(got) = client.pvget("BYTES:PV").await.expect("get") else {
            panic!("a structure was put");
        };
        assert_eq!(
            got.get_field("value"),
            Some(&PvField::Scalar(ScalarValue::String(b"a\xe9 b"[..].into())))
        );
    }

    /// `close()` returns once each connect's `on_disconnect` for it has run,
    /// a forced-server connect's included, so dropping the handles at once
    /// loses neither. The callback thread is held while `close()` starts.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn close_runs_on_disconnect_before_it_returns() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        use std::sync::atomic::{AtomicUsize, Ordering};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("CLOSE:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let mut watched = Vec::new();
        for forced in [None, Some(server.tcp_addr())] {
            let ups = Arc::new(AtomicUsize::new(0));
            let downs = Arc::new(AtomicUsize::new(0));
            let mut builder = client
                .connect("CLOSE:PV")
                .on_connect({
                    let ups = ups.clone();
                    move || {
                        ups.fetch_add(1, Ordering::SeqCst);
                    }
                })
                .on_disconnect({
                    let downs = downs.clone();
                    move || {
                        downs.fetch_add(1, Ordering::SeqCst);
                    }
                });
            if let Some(addr) = forced {
                builder = builder.server(addr);
            }
            let handle = builder.exec().await.expect("connect builder");
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, async {
                while ups.load(Ordering::SeqCst) == 0 {
                    epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
                }
            })
            .await
            .expect("the connect never connected");
            watched.push((forced, handle, downs));
        }
        let release = hold_callback_thread(&watched[0].1.ch).await;
        let releaser = std::thread::spawn(move || {
            // absence-window: close returning while its on_disconnects wait
            // behind the held callback thread.
            std::thread::sleep(Duration::from_millis(200));
            drop(release);
        });
        client.close();
        for (forced, handle, downs) in watched {
            drop(handle);
            assert_eq!(
                downs.load(Ordering::SeqCst),
                2,
                "forced server {forced:?}: the initial on_disconnect and the close's"
            );
        }
        releaser.join().unwrap();
    }

    /// `close()` returns behind a monitor's last callback, also when it starts
    /// while an earlier one runs, before the monitor waits for its updates, and
    /// when that one has itself closed the client.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn close_returns_behind_a_monitors_last_callback() {
        use crate::client_native::ops_v2::MonitorConnEvent as Event;
        use crate::pvdata::{FieldDesc, ScalarType, Value};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        use std::sync::atomic::{AtomicBool, Ordering};

        let pv = SharedPV::build_mailbox();
        pv.open_value(Value::create_from(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        }))
        .unwrap();
        let source = SharedSource::new();
        source.add("CLOSE:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        for (initialized, closes_itself) in
            [(true, false), (true, true), (false, false), (false, true)]
        {
            let client = server.client_config();
            let ended = Arc::new(AtomicBool::new(false));
            let (up, connected) = tokio::sync::oneshot::channel();
            let mut up = Some(up);
            let _handle = client
                .pvmonitor_handle("CLOSE:PV", |_, _| {}, {
                    let (client, ended) = (client.clone(), ended.clone());
                    move |e: Event| {
                        let last = matches!(e, Event::Disconnected);
                        if !last {
                            if initialized != matches!(e, Event::Initialized { .. }) {
                                return;
                            }
                            if closes_itself {
                                client.close();
                            }
                            let _ = up.take().unwrap().send(());
                        }
                        // absence-window: the outer close returning while
                        // this callback runs.
                        std::thread::sleep(Duration::from_millis(200));
                        ended.fetch_or(last, Ordering::SeqCst);
                    }
                })
                .await
                .expect("the monitor starts");
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, connected)
                .await
                .expect("the monitor never connected")
                .unwrap();
            client.close();
            assert!(
                ended.load(Ordering::SeqCst),
                "initialized({initialized}), closes_itself({closes_itself}): \
                 close() returned before the Disconnected callback"
            );
        }
    }

    /// `pvget_many` bounds the whole batch by one timeout: GETs against a
    /// server that accepts but never answers end together, not one after
    /// another.
    #[epics_macros_rs::epics_test]
    async fn pvget_many_waits_once_for_the_whole_batch() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let mut held = Vec::new();
            for sock in listener.incoming() {
                held.push(sock);
            }
        });
        let tmo = Duration::from_millis(500);
        let client = PvaClient::builder().server_addr(addr).timeout(tmo).build();
        let names: Vec<String> = (0..40).map(|i| format!("MANY:{i}")).collect();
        let names: Vec<&str> = names.iter().map(String::as_str).collect();
        let started = std::time::Instant::now();
        let results = client.pvget_many(&names).await;
        let took = started.elapsed();
        assert!(results.iter().all(|r| r.is_err()), "{results:?}");
        assert!(
            took < tmo * 20,
            "{} GETs took {took:?} against a {tmo:?} timeout",
            names.len()
        );
    }

    /// A GET's and a GET_FIELD's result name the server that answered, cold
    /// and warm, and keep naming it after the channel has moved on.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn an_op_result_names_the_server_that_answered_it() {
        use crate::client_native::ops_v2::{op_get_field_info, op_get_marked};
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};
        use fact_budget::FACT_BUDGET;
        const NAME: &str = "ANSWER:PV";

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add(NAME, pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let addr = server.tcp_addr();
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(FACT_BUDGET)
            .build();

        for pass in ["cold", "warm"] {
            let got = client.pvget_full(NAME).await.unwrap();
            assert_eq!(got.server_addr, addr, "{pass} pvget_full");
            let got = client.pvget_fields(NAME, &["value"]).await.unwrap();
            assert_eq!(got.server_addr, addr, "{pass} pvget_fields");
            let request = crate::pv_request::PvRequestExpr::parse("field(value)").unwrap();
            let got = client
                .pvget_with_request_full(NAME, &request)
                .await
                .unwrap();
            assert_eq!(got.server_addr, addr, "{pass} pvget_with_request_full");
        }
        let (_, info_addr, identity) = client.pvinfo_full_with_credentials(NAME).await.unwrap();
        assert_eq!(info_addr, addr, "pvinfo_full_with_credentials");
        assert!(identity.is_none(), "a pva:// server has no X.509 identity");

        let ch = client.channel(NAME).await.unwrap();
        let read = op_get_marked(&ch, &[], FACT_BUDGET).await.unwrap();
        let info = op_get_field_info(&ch, "", FACT_BUDGET).await.unwrap();
        ch.close();
        assert_eq!(read.server_addr, addr);
        assert_eq!(info.server_addr, addr);
    }

    /// The typed monitor ends with `InvalidValue` on the first value that does
    /// not decode into `T`, and hands the callback nothing.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_typed_monitor_ends_on_a_value_it_cannot_decode() {
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("TYPED:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let end = epics_base_rs::runtime::task::timeout(
            fact_budget::FACT_BUDGET,
            client.monitor_typed::<i32, _>("TYPED:PV", |v| {
                panic!("a Double value decoded as i32: {v}")
            }),
        )
        .await
        .expect("the monitor ran on past a value it could not decode");
        assert!(matches!(end, Err(PvaError::InvalidValue(_))), "{end:?}");
    }

    /// A monitor whose value callback panics tells its connection observer
    /// `Disconnected` after its `Connected`, as any other end of the cycle.
    #[cfg(tokio_backend)]
    #[epics_macros_rs::epics_test]
    async fn a_panicking_monitor_callback_ends_the_connection_it_announced() {
        use crate::client_native::ops_v2::MonitorConnEvent;
        use crate::pvdata::{FieldDesc, PvField, PvStructure, ScalarType, ScalarValue};
        use crate::server_native::{PvaServer, SharedPV, SharedSource};

        let pv = SharedPV::build_mailbox();
        pv.open(
            FieldDesc::Structure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
            },
            PvField::Structure(PvStructure {
                struct_id: "epics:nt/NTScalar:1.0".into(),
                fields: vec![("value".into(), PvField::Scalar(ScalarValue::Double(1.0)))],
            }),
        )
        .unwrap();
        let source = SharedSource::new();
        source.add("PANIC:PV", pv);
        let server = PvaServer::isolated(Arc::new(source)).expect("test PVA server must start");
        let client = server.client_config();
        let (seen, mut events) = epics_base_rs::runtime::sync::mpsc::unbounded_channel();
        let _handle = client
            .pvmonitor_handle(
                "PANIC:PV",
                |_, _| panic!("the subscriber's value callback"),
                move |event| {
                    let _ = seen.send(event);
                },
            )
            .await
            .expect("monitor");
        let mut told = Vec::new();
        while !matches!(told.last(), Some(MonitorConnEvent::Disconnected)) {
            let event =
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, events.recv())
                    .await
                    .ok()
                    .flatten()
                    .unwrap_or_else(|| panic!("no Disconnected after {told:?}"));
            told.push(event);
        }
        assert!(
            matches!(told[0], MonitorConnEvent::Connected { .. }),
            "{told:?}"
        );
    }

    /// A connect handle is not closed while its channel retries a refused
    /// server, and is once the client closes the channel under it.
    #[epics_macros_rs::epics_test]
    async fn a_connect_handle_is_closed_with_its_client() {
        use fact_budget::FACT_BUDGET;
        // Each connect attempt is accepted and dropped, so it fails.
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let (attempt, attempts) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for sock in listener.incoming() {
                drop(sock);
                if attempt.send(()).is_err() {
                    break;
                }
            }
        });
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(FACT_BUDGET)
            .build();
        let handle = client.connect("CLOSED:PV").exec().await.unwrap();
        let mut closed = std::pin::pin!(handle.closed());
        // A second attempt is the channel retrying after a failed one.
        let deadline = epics_libcom_rs::runtime::task::deadline_from_now(FACT_BUDGET);
        let mut seen = 0;
        while seen < 2 {
            assert!(
                epics_libcom_rs::runtime::task::Instant::now() < deadline,
                "the channel made {seen} connect attempts"
            );
            if attempts.try_recv().is_ok() {
                seen += 1;
            } else {
                epics_base_rs::runtime::task::sleep(Duration::from_millis(10)).await;
            }
        }
        tokio::select! {
            biased;
            () = &mut closed => panic!("closed while the channel still retries"),
            () = std::future::ready(()) => {}
        }
        client.close();
        epics_base_rs::runtime::task::timeout(FACT_BUDGET, closed)
            .await
            .expect("closed with its client");
    }

    /// pvxs `syncCancel(true)` blocks the destructor until any in-progress
    /// callback completes; async Rust cannot block in `Drop`, so only
    /// `wait()` provides that boundary. With a callback held mid-run, dropping
    /// a default (`sync_cancel(true)`) handle returns before it finishes,
    /// while `wait()` returns only after.
    #[epics_macros_rs::epics_test]
    async fn connect_handle_only_wait_bounds_callback_completion() {
        use std::sync::atomic::{AtomicBool, Ordering};
        let dead: SocketAddr = "127.0.0.1:1".parse().unwrap();
        let client = PvaClient::builder()
            .timeout(fact_budget::FACT_BUDGET)
            .build();
        for wait in [false, true] {
            let (entered, running) = tokio::sync::oneshot::channel::<()>();
            let entered = std::sync::Mutex::new(Some(entered));
            let (open, gate) = std::sync::mpsc::channel::<()>();
            let gate = std::sync::Mutex::new(gate);
            let finished = Arc::new(AtomicBool::new(false));
            let handle = client
                .connect("WAIT:PV")
                .server(dead)
                .on_disconnect({
                    let finished = finished.clone();
                    move || {
                        if let Some(entered) = entered.lock().unwrap().take() {
                            let _ = entered.send(());
                            let _ = gate.lock().unwrap().recv();
                            finished.store(true, Ordering::SeqCst);
                        }
                    }
                })
                .exec()
                .await
                .expect("connect builder");
            epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, running)
                .await
                .expect("the initial on_disconnect never ran")
                .unwrap();
            if wait {
                let mut waited = std::pin::pin!(handle.wait());
                let first =
                    std::future::poll_fn(|cx| std::task::Poll::Ready(waited.as_mut().poll(cx)))
                        .await;
                assert!(
                    first.is_pending(),
                    "wait() returned with its callback running"
                );
                open.send(()).unwrap();
                epics_base_rs::runtime::task::timeout(fact_budget::FACT_BUDGET, waited)
                    .await
                    .expect("wait() never returned");
                assert!(
                    finished.load(Ordering::SeqCst),
                    "wait() returned before its running callback finished"
                );
            } else {
                drop(handle);
                assert!(
                    !finished.load(Ordering::SeqCst),
                    "Drop waited for the running callback"
                );
                open.send(()).unwrap();
            }
        }
    }

    /// `wait()` is the guaranteed-synchronous teardown regardless of the
    /// builder flag: after it returns its connector is removed and no further
    /// callbacks fire. Exercised against an unreachable forced server so the
    /// connect only fires its initial `on_disconnect`.
    #[epics_macros_rs::epics_test]
    async fn pva_rs_49_wait_is_synchronous_teardown() {
        use std::sync::atomic::{AtomicUsize, Ordering};

        let addr: SocketAddr = "127.0.0.1:1".parse().unwrap(); // nothing listens
        let client = PvaClient::builder()
            .server_addr(addr)
            .timeout(Duration::from_secs(3))
            .build();
        let calls = Arc::new(AtomicUsize::new(0));
        let c2 = calls.clone();
        let handle = client
            .connect("dut")
            .server(addr)
            .sync_cancel(true)
            .on_disconnect(move || {
                c2.fetch_add(1, Ordering::Relaxed);
            })
            .exec()
            .await
            .expect("exec");

        epics_base_rs::runtime::task::timeout(Duration::from_secs(2), handle.wait())
            .await
            .expect("wait() must terminate synchronously, not hang");

        let after = calls.load(Ordering::Relaxed);
        epics_base_rs::runtime::task::sleep(Duration::from_millis(50)).await;
        assert_eq!(
            calls.load(Ordering::Relaxed),
            after,
            "no callbacks may fire after a synchronous wait() teardown"
        );
    }
}
