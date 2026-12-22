//! TCP accept loop — the host socket driver in front of the connection
//! handler.
//!
//! This module is the **entire** socket surface of the native PVA server's
//! TCP side: `tokio::net::TcpListener`, the `socket2` keepalive options, the
//! TLS-vs-plaintext first-byte dispatch and its two deadlines, and the
//! accept-error backoff all live here and nowhere else. Everything past the
//! accept — `handle_connection_io` in [`super::tcp`] and the ~19,000 lines of
//! protocol behind it — speaks only `AsyncRead`/`AsyncWrite` trait objects
//! and never names a socket type.
//!
//! The split is drawn here because a second, blocking driver is coming (RTEMS
//! phase 6 item 7, stage A): a thread-per-client accept loop over
//! `std::net::TcpListener` that hands `handle_connection_io` the same two
//! boxes this one does. Keeping the sockets in one small module means that
//! driver is an addition beside this file rather than a set of `cfg`s threaded
//! through the protocol code.
//!
//! Moved verbatim from `tcp.rs:2428-2727`; no behaviour changed.

#[cfg(feature = "tls")]
use std::io;
use std::net::SocketAddr;
#[cfg(feature = "tls")]
use std::pin::Pin;
use std::sync::Arc;
use std::sync::atomic::AtomicUsize;
#[cfg(feature = "tls")]
use std::task::{Context, Poll};
use std::time::Duration;

use epics_base_rs::runtime::accept::AcceptBackoff;
use epics_libcom_rs::runtime::socket::server_listener;
use parking_lot::Mutex;
#[cfg(feature = "tls")]
use tokio::io::{AsyncRead, AsyncWrite};
use tokio::net::{TcpListener, TcpStream};
use tracing::{debug, error, warn};

#[cfg(feature = "tls")]
use crate::error::PvaError;
use crate::error::PvaResult;

use super::peers::ConnSlot;
use super::runtime::PvaServerConfig;
use super::search::Claims;
use super::serv_iface::bind_tls;
use super::source::{ChannelInvalidator, DynSource};
#[cfg(feature = "tls")]
use super::tcp::SinceProgress;
use super::tcp::{ConnInit, handle_connection_io};
use crate::liveness_clock::LivenessClock;

/// The write half of an accepted TLS stream. Its stall is judged beneath
/// TLS, by the [`SinceProgress`] its type requires, so the writer task above
/// judges none.
#[cfg(feature = "tls")]
pub(super) struct TlsWriteHalf<S>(
    tokio::io::WriteHalf<tokio_rustls::server::TlsStream<SinceProgress<S>>>,
);

#[cfg(feature = "tls")]
pub(super) fn split_tls<S>(
    tls: tokio_rustls::server::TlsStream<SinceProgress<S>>,
) -> (
    tokio::io::ReadHalf<tokio_rustls::server::TlsStream<SinceProgress<S>>>,
    TlsWriteHalf<S>,
)
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let (r, w) = tokio::io::split(tls);
    (r, TlsWriteHalf(w))
}

#[cfg(feature = "tls")]
impl<S: AsyncRead + AsyncWrite + Unpin + Send> crate::frame_tx::CircuitWrite for TlsWriteHalf<S> {
    fn writer_owns_stall(&self) -> bool {
        false
    }

    #[cfg(feature = "client")]
    fn try_write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.try_write(buf)
    }
}

#[cfg(feature = "tls")]
impl<S: AsyncRead + AsyncWrite + Unpin> AsyncWrite for TlsWriteHalf<S> {
    fn poll_write(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<io::Result<usize>> {
        Pin::new(&mut self.0).poll_write(cx, buf)
    }

    fn poll_write_vectored(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        bufs: &[io::IoSlice<'_>],
    ) -> Poll<io::Result<usize>> {
        Pin::new(&mut self.0).poll_write_vectored(cx, bufs)
    }

    fn is_write_vectored(&self) -> bool {
        self.0.is_write_vectored()
    }

    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.0).poll_flush(cx)
    }

    fn poll_shutdown(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<io::Result<()>> {
        Pin::new(&mut self.0).poll_shutdown(cx)
    }
}

/// Serve on `bind_addr` forever, and with TLS on `config.tls_port` of the same
/// interface too, as [`run_tcp_server_on_listener`] does. Wrapper that
/// drops per-peer stats — equivalent to calling
/// [`run_tcp_server_with_peers`] with an empty registry the caller
/// can never read.
pub async fn run_tcp_server(
    source: DynSource,
    bind_addr: SocketAddr,
    config: PvaServerConfig,
) -> PvaResult<()> {
    run_tcp_server_with_peers(
        source,
        bind_addr,
        config,
        crate::server_native::peers::PeerRegistry::new(),
    )
    .await
}

/// Run the TCP listener with an externally-shared
/// [`PeerRegistry`](crate::server_native::PeerRegistry). lets [`crate::server_native::PvaServer::report`]
/// observe per-connection stats.
pub async fn run_tcp_server_with_peers(
    source: DynSource,
    bind_addr: SocketAddr,
    config: PvaServerConfig,
    peers: Arc<crate::server_native::peers::PeerRegistry>,
) -> PvaResult<()> {
    let listener = server_listener(bind_addr)?;
    listener.set_nonblocking(true)?;
    let listener = TcpListener::from_std(listener)?;
    // Standalone single-listener path (not driven by `PvaServer`): create
    // and wire the channel invalidator here so a source served this way —
    // e.g. a PVA gateway — still force-disconnects downstream channels on an
    // operator `:drop`/`:flush`. `PvaServer`'s multi-listener path creates it
    // once in `run_pva_server` and shares the one handle across every TCP/UDP
    // listener; here there is a single listener, so a local handle suffices.
    let channel_invalidator = ChannelInvalidator::new();
    source.set_channel_invalidator(channel_invalidator.clone());
    run_tcp_server_on_listener(source, listener, config, peers, channel_invalidator).await
}

/// Variant that takes a pre-bound [`TcpListener`]. Lets
/// [`crate::server_native::PvaServer::start`] perform the bind
/// synchronously (so the bound port is observable to callers) and
/// then hand the listener to the spawned accept task. Eliminates
/// the bind-race window that existed when the spawn-and-bind happened
/// inside the spawned task — concurrent isolated tests can no longer
/// have their picked-then-dropped ephemeral ports stolen by a peer.
///
/// `listener` serves plaintext and TLS. When `config.tls_port` is not its
/// port, that one is bound beside it for TLS, or a free one if it is taken.
pub async fn run_tcp_server_on_listener(
    source: DynSource,
    listener: TcpListener,
    mut config: PvaServerConfig,
    peers: Arc<crate::server_native::peers::PeerRegistry>,
    // Server-wide channel invalidator. Each accepted connection holds a
    // receiver; a source publishes the PV name(s) of any channel that must
    // be force-disconnected out of band (PVA gateway operator `:drop`/`:flush`).
    // See [`ChannelSource::set_channel_invalidator`].
    channel_invalidator: ChannelInvalidator,
) -> PvaResult<()> {
    config.check_tls_is_served(true)?;
    let addr = listener.local_addr()?;
    config.tcp_port = addr.port();
    let mut listeners = vec![HeldListener::new(listener, Role::Plaintext)];
    if config.tls.is_some() {
        let (tls, port) = bind_tls(&[addr], config.tls_port)?;
        config.tls_port = port;
        for listener in tls {
            listeners.push(HeldListener::from_std(listener, Role::Tls)?);
        }
    }
    let claims = Arc::new(Claims::new(source.clone()));
    let server = Serving {
        source,
        config,
        peers,
        channel_invalidator,
        claims,
        active: Arc::default(),
    };
    let serving = listeners
        .into_iter()
        .map(|listener| serve_listener(listener, server.clone()));
    futures_util::future::try_join_all(serving).await?;
    Ok(())
}

/// What a listener was bound for.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Role {
    /// Plaintext clients, and TLS ones too on a server with TLS.
    Plaintext,
    /// The server's TLS port, on an interface without a plaintext listener
    /// there.
    Tls,
}

/// A bound listener, held by its accept loop and by the server's handle. The
/// first of them to drop its part closes it, so a stop frees the port without
/// waiting for the loop's task; the loop is not woken, only aborted.
pub(crate) struct HeldListener {
    socket: Arc<Mutex<Option<TcpListener>>>,
    role: Role,
}

impl HeldListener {
    fn new(listener: TcpListener, role: Role) -> Self {
        Self {
            socket: Arc::new(Mutex::new(Some(listener))),
            role,
        }
    }

    pub(crate) fn from_std(listener: std::net::TcpListener, role: Role) -> std::io::Result<Self> {
        listener.set_nonblocking(true)?;
        Ok(Self::new(TcpListener::from_std(listener)?, role))
    }

    pub(crate) fn part(&self) -> Self {
        Self {
            socket: Arc::clone(&self.socket),
            role: self.role,
        }
    }

    /// The next connection, or `None` once closed.
    async fn accept(&self) -> Option<std::io::Result<(TcpStream, SocketAddr)>> {
        std::future::poll_fn(|cx| match &*self.socket.lock() {
            Some(listener) => listener.poll_accept(cx).map(Some),
            None => std::task::Poll::Ready(None),
        })
        .await
    }
}

impl Drop for HeldListener {
    fn drop(&mut self) {
        *self.socket.lock() = None;
    }
}

/// What all the listeners of one server share.
#[derive(Clone)]
pub(crate) struct Serving {
    pub(crate) source: DynSource,
    pub(crate) config: PvaServerConfig,
    pub(crate) peers: Arc<crate::server_native::peers::PeerRegistry>,
    pub(crate) channel_invalidator: ChannelInvalidator,
    /// Shared with the UDP responder too.
    pub(crate) claims: Arc<Claims>,
    /// Open connections, over every listener: `max_connections` is the
    /// server's limit, not an interface's.
    pub(crate) active: Arc<AtomicUsize>,
}

/// [`run_tcp_server_on_listener`] for one listener of `server`.
pub(crate) async fn serve_listener(listener: HeldListener, server: Serving) -> PvaResult<()> {
    let Serving {
        source,
        config,
        peers,
        channel_invalidator,
        claims,
        active,
    } = server;
    // The accept loop is the server's connection owner, so it is where the
    // capability every per-connection task needs is taken: each task gets a
    // clone, and `handle_connection_io` states the requirement in its
    // signature instead of re-deriving it from the task's thread.
    let reactor = epics_base_rs::runtime::task::Reactor::current()
        .expect("the PVA accept loop is awaited on the server's reactor");

    #[cfg(feature = "tls")]
    let tls_acceptor = config
        .tls
        .as_ref()
        .map(|cfg| tokio_rustls::TlsAcceptor::from(cfg.config.clone()));
    // Without the `tls` feature there is no rustls type to build an acceptor
    // from — and none is needed: `TlsServerConfig` is uninhabited, so
    // `config.tls` is provably `None` and the config handle itself stands in
    // as the acceptor slot. Same `Option` shape, so everything downstream
    // (`acceptor.as_ref()`, `.is_some()`, the peek, the match) is untouched.
    #[cfg(not(feature = "tls"))]
    let tls_acceptor = config.tls.clone();

    // track per-connection tasks in a JoinSet so they're
    // aborted as a unit when this accept-loop future is dropped (e.g.
    // PvaServer::stop() → tcp_handle.abort()). Without this, every
    // per-conn task ran detached and lingered until its internal
    // idle_timeout (~40 s). The select! arm on `conn_tasks.join_next()`
    // also reaps completed tasks so the set doesn't accumulate
    // finished JoinHandles.
    let mut conn_tasks: tokio::task::JoinSet<()> = tokio::task::JoinSet::new();

    // Searches name `tcp_port` to plaintext clients on every interface, so a
    // TLS listener on that number serves them too.
    let role = listener.role;
    let serves_plaintext = !config.disable_plaintext
        && (role == Role::Plaintext || config.tls_port == config.tcp_port);

    let mut backoff = AcceptBackoff::new();
    loop {
        let accept_result = tokio::select! {
            biased;
            res = listener.accept() => match res {
                Some(res) => res,
                None => return Ok(()),
            },
            // Drain finished connection tasks. Returns None when the
            // set is empty — that branch resolves immediately, but
            // `biased` makes the listener arm preferred so we never
            // starve incoming accepts.
            Some(_) = conn_tasks.join_next() => continue,
        };
        match accept_result {
            Ok((stream, peer)) => {
                backoff.accepted();
                // pvxs scopes `ignoreAddrs` to the UDP SEARCH admission
                // path (`Server::Pvt::onSearch`, src/server.cpp:654-670); the
                // TCP accept callback registers a `ServerConn` with no
                // ignore-list check (serverconn.cpp:461-467). Applying it
                // to TCP accepts here turned a discovery filter into a
                // transport ACL, blocking direct clients that reach the
                // endpoint via a name server / cached beacon / static
                // address. The UDP path keeps the filter (`filter_inbound`).
                // Single owner of the release from here on: the guard hands
                // back both the slot and the peer entry on every exit path,
                // including an unwind out of a source callback deep in the
                // connection body. No arm below touches `active` by hand.
                let limit = config.max_connections;
                let Some(slot) = ConnSlot::within(limit, peers.clone(), active.clone()) else {
                    warn!(?peer, "rejecting connection: max_connections={limit}");
                    drop(stream);
                    continue;
                };
                let src = source.clone();
                let cfg = config.clone();
                let acceptor = tls_acceptor.clone();
                let conn_invalidator = channel_invalidator.clone();
                let conn_claims = claims.clone();
                let conn_reactor = reactor.clone();
                let writer_reactor = reactor.clone();
                conn_tasks.spawn(async move {
                    // declared first so it drops last: every `return` below
                    // and any panic unwinding out of the connection body
                    // passes through this drop.
                    let mut slot = slot;
                    let tx_limit = super::accepted::set_options(&stream);
                    let tcp_port = match stream.local_addr() {
                        Ok(local) if role == Role::Plaintext => local.port(),
                        Ok(_) => cfg.tcp_port,
                        Err(e) => {
                            debug!(?peer, "local_addr failed, dropping connection: {e}");
                            return;
                        }
                    };

                    // Where nothing but TLS is served, every client has
                    // `tls_handshake_timeout` to begin. A port that serves
                    // plaintext too has to guess, for a name server names one
                    // address for both: peek the first byte.
                    //
                    // TLS ClientHello record type = 0x16 — the TLS
                    // client sends this IMMEDIATELY after TCP connect
                    // (client-initiates). Plain PVA clients NEVER send
                    // a first byte; the server sends SET_BYTE_ORDER first.
                    //
                    // Dispatch rule:
                    //   peek Ok(1) && byte == 0x16 → TLS path
                    //   peek timeout (≤ 100 ms)    → plain PVA path
                    //   peek Ok(1) && byte != 0x16  → plain PVA path
                    //   peek Ok(0) / IO error       → drop (peer gone)
                    //
                    // 100 ms is enough for ClientHello to arrive (sent
                    // immediately by TLS stack) while adding negligible
                    // latency to plain PVA connections.
                    const PEEK_WINDOW: Duration = Duration::from_millis(100);
                    let is_tls_client = match acceptor.as_ref() {
                        None => false,
                        Some(_) if !serves_plaintext => true,
                        Some(_) => {
                            let mut b = [0u8; 1];
                            match tokio::time::timeout(PEEK_WINDOW, stream.peek(&mut b)).await {
                                Ok(Ok(1)) => b[0] == 0x16,
                                Ok(Ok(_)) => {
                                    debug!(?peer, "peer closed before first byte");
                                    return;
                                }
                                Ok(Err(e)) => {
                                    debug!(?peer, "first-byte peek error: {e}");
                                    return;
                                }
                                // Timeout → plain PVA client (server initiates).
                                Err(_) => false,
                            }
                        }
                    };

                    // register this connection in the peer registry
                    // so PvaServer::report() can surface it. Deferred to
                    // here (post-peek) so the `tls` flag reflects the
                    // actual protocol, not the server config.
                    let peer_entry = slot.register(peer, is_tls_client);

                    let result = match (acceptor, is_tls_client) {
                        // cap the TLS handshake — a peer
                        // that completes TCP but stalls during ClientHello
                        // would otherwise hold a `max_connections` slot
                        // until OS keepalive reaps it (~30s).
                        //
                        // The only arm that names a rustls type. Without the
                        // `tls` feature the acceptor is `Option<Infallible>`
                        // and the `_` arm below is already exhaustive.
                        #[cfg(feature = "tls")]
                        (Some(a), true) => {
                            let stream = SinceProgress::new(stream, cfg.send_timeout);
                            match tokio::time::timeout(cfg.tls_handshake_timeout, a.accept(stream))
                                .await
                            {
                                Ok(Ok(tls_stream)) => {
                                    let x509_id = cfg.tls.as_ref().and_then(|tls| {
                                        let chain = tls_stream.get_ref().1.peer_certificates()?;
                                        tls.peer_credentials(chain)
                                    });
                                    let (r, w) = split_tls(tls_stream);
                                    handle_connection_io(
                                        conn_reactor,
                                        src,
                                        Box::new(r),
                                        Box::new(w),
                                        peer,
                                        cfg,
                                        ConnInit {
                                            peer_entry: peer_entry.clone(),
                                            x509_identity: x509_id,
                                            channel_invalidator: conn_invalidator,
                                            tx_limit,
                                            writer_reactor,
                                            liveness_clock: LivenessClock::System,
                                            tcp_port,
                                            claims: conn_claims,
                                        },
                                    )
                                    .await
                                }
                                Ok(Err(e)) => {
                                    debug!(?peer, "TLS handshake failed: {e}");
                                    Err(PvaError::Io(e))
                                }
                                Err(_) => {
                                    debug!(
                                        ?peer,
                                        timeout = ?cfg.tls_handshake_timeout,
                                        "TLS handshake timed out"
                                    );
                                    Err(PvaError::Protocol("TLS handshake timeout".into()))
                                }
                            }
                        }
                        _ => {
                            // Plain PVA: no TLS configured, or client sent
                            // non-TLS bytes (name-server, plain pvxs peer).
                            let (r, w) = stream.into_split();
                            handle_connection_io(
                                conn_reactor,
                                src,
                                Box::new(r),
                                Box::new(w),
                                peer,
                                cfg,
                                ConnInit {
                                    peer_entry: peer_entry.clone(),
                                    x509_identity: None,
                                    channel_invalidator: conn_invalidator,
                                    tx_limit,
                                    writer_reactor,
                                    liveness_clock: LivenessClock::System,
                                    tcp_port,
                                    claims: conn_claims,
                                },
                            )
                            .await
                        }
                    };
                    if let Err(e) = result {
                        debug!(?peer, "connection ended: {e}");
                    }
                });
            }
            Err(e) => {
                error!("accept error: {e}");
                // Was a flat 50 ms with no way out: a listener that could never
                // accept again spun at 20 Hz for the life of the process. Same
                // primitive as the two blocking loops now — see
                // `runtime::accept` for why the decision cannot come from `e`.
                tokio::time::sleep(backoff.failed()).await;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use source_guard::{Comments, production};

    #[cfg(all(tokio_backend, target_os = "linux"))]
    use crate::server_native::blocking::tests::eventually;

    /// The invariant as source inspection: the accept loop releases a
    /// connection's slot and peer entry ONLY through [`ConnSlot::drop`].
    ///
    /// Six hand-written releases used to be spread over the refusal, the two
    /// peek failures, the plaintext refusal and the tail — and a seventh path
    /// (an unwind out of the connection body) released nothing, so a panicking
    /// source callback burned a `max_connections` slot for the life of the
    /// process. Counting them is what stops the next exit path from being
    /// added with its own copy.
    #[test]
    fn the_accept_loop_releases_a_slot_only_through_the_guard() {
        let prod = production(include_str!("accept.rs"), Comments::Strip);
        assert!(
            prod.contains("ConnSlot::within"),
            "production slice no longer covers the slot guard"
        );
        for token in ["fetch_", "peers.remove", "peers.insert"] {
            assert_eq!(
                prod.matches(token).count(),
                0,
                "the accept loop must not take or release a connection's place by hand; \
                 found `{token}`. Both halves belong to `ConnSlot`."
            );
        }
    }

    /// Connect and report whether the server served the connection.
    /// A served peer gets SET_BYTE_ORDER immediately (the server speaks
    /// first); a refused one gets EOF.
    #[cfg(tokio_backend)]
    fn connect(addr: SocketAddr) -> (std::net::TcpStream, bool) {
        use std::io::Read;
        let mut sock = std::net::TcpStream::connect(addr).expect("connect");
        sock.set_read_timeout(Some(Duration::from_secs(5)))
            .expect("read timeout");
        let mut byte = [0u8; 1];
        let served = match sock.read(&mut byte) {
            Ok(0) => false,
            Ok(_) => true,
            Err(e) => panic!("neither served nor refused: {e}"),
        };
        (sock, served)
    }

    /// The limit is the server's: a place taken on one interface is taken on
    /// the others.
    #[cfg(all(tokio_backend, target_os = "linux"))]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn max_connections_spans_the_interfaces() {
        let addrs = [[127, 0, 0, 1], [127, 0, 0, 2]].map(|ip| SocketAddr::from((ip, 0)));
        let config = PvaServerConfig {
            max_connections: 2,
            interfaces: addrs.map(Into::into).to_vec(),
            ..PvaServerConfig::isolated()
        };
        let source = Arc::new(crate::server_native::SharedSource::new());
        let server = crate::server_native::PvaServer::start(source, config).expect("start");
        let [a, b] = addrs.map(|at| SocketAddr::new(at.ip(), server.report().tcp_port));

        let (_first, served) = connect(a);
        assert!(served, "one of two");
        let (_second, served) = connect(b);
        assert!(served, "the second of two, on the other interface");
        for at in [a, b] {
            let (_, served) = connect(at);
            assert!(!served, "a third connection was served at {at}");
        }
        server.stop();
    }

    /// One client port may hold a connection to each interface.
    #[cfg(all(tokio_backend, target_os = "linux"))]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn one_client_port_on_two_interfaces_is_two_connections() {
        use std::io::Read;

        let addrs = [[127, 0, 0, 1], [127, 0, 0, 2]].map(|ip| SocketAddr::from((ip, 0)));
        let config = PvaServerConfig {
            interfaces: addrs.map(Into::into).to_vec(),
            ..PvaServerConfig::isolated()
        };
        let source = Arc::new(crate::server_native::SharedSource::new());
        let server = crate::server_native::PvaServer::start(source, config).expect("start");
        let port = server.report().tcp_port;
        let connect_from = |from: SocketAddr, to: SocketAddr| {
            let sock = socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)
                .expect("socket");
            sock.set_reuse_address(true).expect("SO_REUSEADDR");
            sock.bind(&from.into()).expect("bind");
            sock.connect(&SocketAddr::new(to.ip(), port).into())
                .expect("connect");
            let mut sock = std::net::TcpStream::from(sock);
            sock.set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .expect("read timeout");
            sock.read_exact(&mut [0]).expect("served");
            sock
        };
        let first = connect_from(addrs[0], addrs[0]);
        let from = first.local_addr().expect("local_addr");
        let second = connect_from(from, addrs[1]);
        let peers = || server.report().peers.into_iter().map(|(peer, _)| peer);
        assert_eq!(peers().collect::<Vec<_>>(), [from, from]);

        drop(first);
        eventually("the first is out of the report", || peers().count() < 2);
        assert_eq!(peers().collect::<Vec<_>>(), [from], "the second is not");
        drop(second);
        eventually("the second is out too", || peers().count() == 0);
        server.stop();
    }

    /// Boundary: at the limit. A refused connection must not consume the place
    /// it was refused for, and a served one must give its place back — so the
    /// limit is a limit and not a latch.
    ///
    /// A refusal takes no place, so it has nothing to give back.
    // The whole module is `#[cfg(tokio_backend)]` in `mod.rs`, but the
    // exec-backend census reads this file on its own, so the gate is stated
    // here too: this test drives a real listener and needs the reactor.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn a_refused_connection_leaves_the_limit_where_it_was() {
        use std::net::Ipv4Addr;

        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
            .await
            .expect("bind");
        let addr = listener.local_addr().expect("addr");
        let peers = crate::server_native::peers::PeerRegistry::new();
        let config = PvaServerConfig {
            max_connections: 1,
            ..PvaServerConfig::default()
        };
        let source: DynSource = Arc::new(crate::server_native::SharedSource::new());
        let serving = peers.clone();
        let accept = tokio::spawn(async move {
            let _ = run_tcp_server_on_listener(
                source,
                listener,
                config,
                serving,
                ChannelInvalidator::new(),
            )
            .await;
        });

        let (first, served) = connect(addr);
        assert!(served, "the first connection is within the limit");

        let (_refused, served) = connect(addr);
        assert!(
            !served,
            "over the limit the server must close the socket, not hold it open"
        );

        drop(first);
        // Teardown finishes on the connection's own task, so this is an
        // eventually — and it must be a bounded one.
        let mut released = false;
        for _ in 0..500 {
            if peers.is_empty() {
                released = true;
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(released, "the served connection's peer entry is removed");

        let (_third, served) = connect(addr);
        assert!(
            served,
            "the refusal must not have consumed the slot it was refused for"
        );

        accept.abort();
    }
    /// Stage A's invariant, stated as source inspection: the TCP protocol
    /// module names no socket type. That is what makes a second, blocking
    /// driver an addition beside this file rather than a `cfg` threaded
    /// through 21,000 lines of protocol — and it is worth pinning because
    /// nothing else stops a `tokio::net::TcpStream` from drifting back in
    /// one convenience at a time.
    #[test]
    fn the_protocol_scope_owns_no_socket() {
        let prod = production(include_str!("tcp.rs"), Comments::Strip);
        // Fail closed: if the connection handler is no longer in the slice,
        // the slice is wrong and the assertion below would pass vacuously.
        assert!(
            prod.contains("async fn handle_connection_io"),
            "production slice no longer covers the connection handler"
        );
        for token in ["tokio::net", "socket2", "tokio_rustls", "TcpListener"] {
            assert_eq!(
                prod.matches(token).count(),
                0,
                "`tcp.rs` production scope must name no socket type; found `{token}`. \
                 Socket-bearing code belongs in `accept.rs`."
            );
        }
    }

    /// The companion to `tcp::tests::connection_scope_spawns_go_through_the_
    /// runtime_seam`: moving the accept loop out of `tcp.rs` must not create a
    /// place where a bare `tokio::spawn` is unexamined. The rule is the same
    /// here — the one task this module starts per connection is a `JoinSet`
    /// method (`conn_tasks.spawn`), not this literal, and item 7 replaces it
    /// with a thread rather than a seam spawn.
    ///
    /// What this module IS allowed, and `tcp.rs` is not, is the non-spawn
    /// socket surface a host driver needs; that is asserted positively above
    /// by its absence from `tcp.rs`, not by a ceiling here.
    #[test]
    fn the_accept_driver_spawns_no_bare_task_either() {
        let prod = production(include_str!("accept.rs"), Comments::Strip);
        assert!(
            prod.contains("pub async fn run_tcp_server_on_listener"),
            "production slice no longer covers the accept loop"
        );
        // Written split so this assertion cannot match its own source text.
        let literal = concat!("tokio", "::spawn(");
        let hits = prod.matches(literal).count();
        assert_eq!(
            hits, 0,
            "the accept driver must not spawn bare tasks; found {hits} `{literal}`"
        );
    }
}
