// The responder binder below is the one both drivers serve from: it binds
// `std::net` sockets through `runtime::socket`, which builds on every target.
// The async front-end wraps them for its `tokio::net` recv loops; the blocking
// driver (`server::blocking_serving`) runs a thread per socket. The
// decode/shape logic (`SearchReplyBatch`, `parse_search_datagram`,
// `shape_search_reply_dg`) further down is shared the same way.
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Arc;
#[cfg(tokio_backend)]
use tokio::net::UdpSocket;

use crate::protocol::*;
#[cfg(tokio_backend)]
use crate::server::pause;
use epics_base_rs::error::CaResult;
use epics_base_rs::net::{PortOrigin, PortUse, port_held};
#[cfg(tokio_backend)]
use epics_base_rs::net::{enable_so_rxq_ovfl_for_socket, recv_from_with_drop_count_socket};
use epics_base_rs::server::database::{NameSearch, PvDatabase};

/// Decide the UDP responder sockets to open: one `(bind_ip,
/// mcast_groups)` spec per CA `casIntfAddrList` interface entry.
///
/// **Invariant.** C `caservertask.c:622-669` opens exactly
/// ONE UDP socket per `casIntfAddrList` entry — `conf->udp`, bound
/// to that entry's address (a specific IP *or* `INADDR_ANY`) — and
/// joins every `casMCastAddrList` group on THAT SAME socket via
/// `IP_ADD_MEMBERSHIP`. C never opens a separate per-multicast-group
/// socket.
///
/// Pre-fix Rust kept C parity for specific interfaces but, for a
/// wildcard (`0.0.0.0`) interface, emptied the interface's group
/// list and spawned one EXTRA `0.0.0.0:port` socket per multicast
/// group. With `SO_REUSEADDR`/`SO_REUSEPORT` datagram fanout, an
/// ordinary broadcast (and, on stacks without reuseport
/// load-balancing, unicast) CA SEARCH reached the primary wildcard
/// responder AND every extra multicast responder — each emitting
/// its own `send_to(reply, src)`, so one request got duplicate
/// replies. `IP_MULTICAST_ALL=0` filters only multicast group
/// cross-talk, not unicast/broadcast.
///
/// This function enforces the invariant structurally: every
/// returned spec carries the FULL multicast group list, and there
/// is exactly one spec per interface entry — there is no code path
/// that produces an extra group-only responder. A wildcard
/// interface is therefore the single owner of ordinary
/// unicast/broadcast SEARCH traffic, matching C's `conf->udp`.
fn plan_responder_specs(
    intf_addrs: Vec<Ipv4Addr>,
    mcast_addrs: &[Ipv4Addr],
) -> Vec<(Ipv4Addr, Vec<Ipv4Addr>)> {
    let intfs = if intf_addrs.is_empty() {
        vec![Ipv4Addr::UNSPECIFIED]
    } else {
        intf_addrs
    };
    intfs
        .into_iter()
        .map(|bind_ip| (bind_ip, mcast_addrs.to_vec()))
        .collect()
}

/// The ports a server got, when the caller asked for an ephemeral one.
///
/// C's RSRV announces nothing, so a configured port stays silent and stderr
/// carries only C's own lines. `--port 0` has no C counterpart and a caller
/// must be able to read the ports it got; the report goes through the errlog
/// so `eltc 0` silences it. Each pair is `(requested, bound)`.
pub(crate) fn announce_requested_ephemeral(udp: (u16, u16), tcp: (u16, u16), beacons: usize) {
    if udp.0 == 0 || tcp.0 == 0 {
        epics_base_rs::runtime::log::errlog_vprintf(format_args!(
            "CA server: UDP search on port {}, TCP on port {}, beacons → {beacons} address(es)\n",
            udp.1, tcp.1
        ));
    }
}

/// A UDP search responder whose sockets are already bound (and whose
/// multicast groups are already joined): C's `rsrv_iface_config` UDP half.
///
/// Counterpart of the bound TCP listener set: only [`bind_udp_responders`]
/// can produce one, and every server start does so before serving. A bound
/// UDP socket already queues datagrams in the kernel, so a SEARCH that
/// arrives before the recv loop starts is answered once it does rather
/// than dropped.
#[derive(Clone)]
pub struct BoundResponder {
    pub(crate) bind_ip: Ipv4Addr,
    /// Primary socket, bound to the interface entry's address: `conf->udp`,
    /// which also sends every reply, the broadcast socket's included
    /// (`cast_server.c:127`).
    pub(crate) socket: Arc<std::net::UdpSocket>,
    /// Secondary socket bound to the interface's broadcast address —
    /// see the comment in [`bind_single_responder`]. `None` without
    /// `ca_udp_bcast` (Windows, Cygwin), for wildcard interfaces, and for
    /// loopback on a chosen number ([`companion`]).
    pub(crate) bcast: Option<Arc<std::net::UdpSocket>>,
}

/// The UDP search responders of one server, all bound to one port.
#[derive(Clone)]
pub struct BoundUdp {
    responders: Vec<BoundResponder>,
    port: u16,
}

impl BoundUdp {
    /// The UDP port every responder is bound to. With a requested port
    /// of 0 this is the ephemeral port the kernel chose — the value a
    /// client must put in `EPICS_CA_ADDR_LIST` to reach this server.
    pub fn port(&self) -> u16 {
        self.port
    }

    /// The interfaces a responder is bound on.
    pub(crate) fn interfaces(&self) -> Vec<Ipv4Addr> {
        self.responders.iter().map(|r| r.bind_ip).collect()
    }

    /// The responders, in interface-list order.
    #[cfg(tokio_backend)]
    pub(crate) fn responders(&self) -> &[BoundResponder] {
        &self.responders
    }

    /// [`Self::responders`], given up.
    pub(crate) fn into_responders(self) -> Vec<BoundResponder> {
        self.responders
    }
}

/// Bind one UDP search responder per `EPICS_CAS_INTF_ADDR_LIST`
/// interface, joining every configured multicast group on it.
///
/// Each interface gets its own socket — having a dedicated socket per
/// interface lets the OS keep the broadcast routing straight on multi-NIC
/// hosts (matching C EPICS osiSockDiscoverInterfaces behaviour).
///
/// A requested `port` of 0 means "any free UDP port": the first
/// responder's kernel-assigned port is then imposed on the remaining
/// interfaces, since a CA server answers SEARCHes on one port and its
/// clients are pointed at exactly one. This is the race-free way to
/// take a port — a caller that probes for a free port first and passes
/// the number can still lose it to another socket in between.
pub fn bind_udp_responders(
    port: u16,
    intf_addrs: Vec<Ipv4Addr>,
    mcast_addrs: &[Ipv4Addr],
) -> CaResult<BoundUdp> {
    bind_udp_responders_with(port, intf_addrs, mcast_addrs, 0, &responder_broadcast_for)
}

/// `osiSockDiscoverBroadcastAddresses` for one responder interface: 127.0.0.1
/// is answered with itself (`osdNetIfAddrs.c:41-52`), so rsrv binds a second
/// socket on it; any other address gets its broadcast address, if it has one.
pub(crate) fn responder_broadcast_for(interface: Ipv4Addr) -> Option<Ipv4Addr> {
    if interface == Ipv4Addr::LOCALHOST {
        Some(interface)
    } else {
        super::addr_list::broadcast_for_ip(interface)
    }
}

/// [`bind_udp_responders`] with the interface-to-broadcast-address lookup
/// (`osiSockDiscoverBroadcastAddresses`, `caservertask.c:680`) supplied, so a
/// test can name a broadcast address on a host that has none. `tcp_port` is
/// only the number C's interface name carries in its warnings (`:615`).
pub(crate) fn bind_udp_responders_with(
    port: u16,
    intf_addrs: Vec<Ipv4Addr>,
    mcast_addrs: &[Ipv4Addr],
    tcp_port: u16,
    broadcast_of: &dyn Fn(Ipv4Addr) -> Option<Ipv4Addr>,
) -> CaResult<BoundUdp> {
    let specs = plan_responder_specs(intf_addrs, mcast_addrs);
    if port != 0 {
        return match bind_responder_set(
            port,
            PortOrigin::Configured,
            &specs,
            tcp_port,
            broadcast_of,
        )? {
            SetBind::Bound(b) => Ok(b),
            SetBind::NumberHeld(..) => unreachable!("a configured number is never refused whole"),
        };
    }
    // deliberate deviation (`docs/differences.md`): the number is ours. On
    // unix no stranger can join it (`SetPlan::role_at`), and a later socket
    // that finds a stranger on it restarts the set on a fresh one rather than
    // joining the stranger or dropping the interface. Refused sets stay bound
    // until the end, so `bind(0)` cannot hand the same number back. On
    // Windows a stranger that set `SO_REUSEADDR` is joined, as rsrv joins it
    // there (`bind_fanout` sets the option first); only a refusal, WSAEACCES,
    // restarts the set.
    let mut refused = Vec::new();
    let mut last = None;
    for _ in 0..16 {
        match bind_responder_set(0, PortOrigin::Chosen, &specs, tcp_port, broadcast_of)? {
            SetBind::Bound(b) => return Ok(b),
            SetBind::NumberHeld(partial, e) => {
                refused.push(partial);
                last = Some(e);
            }
        }
    }
    Err(last.expect("sixteen refused sets"))
}

/// What one pass over the interface list bound.
enum SetBind {
    Bound(BoundUdp),
    /// A [`PortOrigin::Chosen`] number was held by another fanout socket on
    /// a later interface or broadcast address; the responders bound so far
    /// are returned to keep it.
    NumberHeld(Vec<BoundResponder>, epics_base_rs::error::CaError),
}

fn bind_responder_set(
    port: u16,
    origin: PortOrigin,
    specs: &[(Ipv4Addr, Vec<Ipv4Addr>)],
    tcp_port: u16,
    broadcast_of: &dyn Fn(Ipv4Addr) -> Option<Ipv4Addr>,
) -> CaResult<SetBind> {
    let mut responders = Vec::new();
    let mut actual_port = if port == 0 { None } else { Some(port) };
    let mut held: Option<epics_base_rs::error::CaError> = None;
    let mut own = Vec::new();
    // What `osiSockDiscoverBroadcastAddresses` finds for each interface
    // (`caservertask.c:680`), and every address the set binds.
    let found: Vec<Option<Ipv4Addr>> = specs
        .iter()
        .map(|(ip, _)| {
            if cfg!(ca_udp_bcast) {
                broadcast_of(*ip)
            } else {
                None
            }
        })
        .collect();
    let set: Vec<Ipv4Addr> = specs
        .iter()
        .zip(&found)
        .flat_map(|((ip, _), f)| std::iter::once(*ip).chain(companion(*ip, *f, origin)))
        .collect();
    // Wildcards first: a clean bind there proves the number free on every
    // address, so whatever follows is covered (`SetPlan::origin_at`). Bound
    // in this order, reported in list order.
    let mut order: Vec<usize> = (0..specs.len()).collect();
    order.sort_by_key(|&i| !specs[i].0.is_unspecified());
    for i in order {
        let (bind_ip, mcast_groups) = &specs[i];
        let plan = SetPlan {
            origin,
            own: &own,
            set: &set,
        };
        let responder = match bind_single_responder(
            *bind_ip,
            actual_port.unwrap_or(0),
            plan,
            mcast_groups,
            tcp_port,
            found[i],
        ) {
            Ok(r) => r,
            Err(epics_base_rs::error::CaError::Io(e))
                if bind_was_held(&e) && origin == PortOrigin::Chosen =>
            {
                return Ok(SetBind::NumberHeld(
                    responders.into_iter().map(|(_, r)| r).collect(),
                    epics_base_rs::error::CaError::Io(e),
                ));
            }
            // `tryBind` returns -1 without a word on EADDRINUSE and
            // `rsrv_init` drops that interface alone
            // (`caservertask.c:136`, `:630`, `:745-750`); the others serve.
            // Winsock reports a held number as WSAEACCES to a `SO_REUSEADDR`
            // bind, which C on WIN32 takes as fatal; here it is held too.
            Err(epics_base_rs::error::CaError::Io(e)) if bind_was_held(&e) => {
                held = Some(epics_base_rs::error::CaError::Io(e));
                continue;
            }
            Err(e) => return Err(e),
        };
        if actual_port.is_none() {
            actual_port = Some(responder.socket.local_addr()?.port());
        }
        own.push(responder.bind_ip);
        if let Some(b) = &responder.bcast {
            if let std::net::SocketAddr::V4(a) = b.local_addr()? {
                own.push(*a.ip());
            }
        }
        responders.push((i, responder));
    }
    responders.sort_by_key(|&(i, _)| i);
    let responders: Vec<BoundResponder> = responders.into_iter().map(|(_, r)| r).collect();
    // `plan_responder_specs` always yields at least one spec (an empty
    // interface list becomes the wildcard entry).
    // `cantProceed("CAS: No TCP server started")` only when none is left
    // (`caservertask.c:752`); here that is the error the last interface gave.
    if responders.is_empty() {
        return Err(held.expect("a spec that bound nothing was held"));
    }
    let port = actual_port.expect("a bound responder fixed the port");
    Ok(SetBind::Bound(BoundUdp { responders, port }))
}

/// Run the recv loops of responders already bound by
/// [`bind_udp_responders`].
///
/// `ignore_addrs` filters out source addresses that should never receive
/// search replies (EPICS_CAS_IGNORE_ADDR_LIST).
///
/// Ends when any responder does, with its error: a server that went on
/// without one would be unreachable from that interface's network and not say
/// so.
#[cfg(tokio_backend)]
pub async fn run_udp_search_responder(
    reactor: &epics_base_rs::runtime::task::Reactor,
    db: Arc<PvDatabase>,
    bound: BoundUdp,
    tcp_port: u16,
    ignore_addrs: Vec<Ipv4Addr>,
) -> CaResult<()> {
    // Every interface's responder, aborted with the call's future: C ends
    // `cast_server` with the thread.
    let mut responders = epics_base_rs::runtime::task::TaskSet::new();
    for responder in bound.responders {
        responders.spawn(
            reactor,
            run_single_responder(db.clone(), responder, tcp_port, ignore_addrs.clone()),
        );
    }
    // None returns while it serves, so the first to end has failed.
    match responders.join_next().await {
        Some(Ok(result)) => result,
        Some(Err(e)) => Err(epics_base_rs::error::CaError::Io(std::io::Error::other(
            e.to_string(),
        ))),
        None => Ok(()),
    }
}

/// What `rsrv_init` prints when an interface bound to a specific address has
/// no broadcast address (`caservertask.c:683-685`); `ifaceName` is the TCP
/// address `a.b.c.d:port` (`:615`). Not without `ca_udp_bcast`, which opens no broadcast
/// socket.
#[cfg(ca_udp_bcast)]
fn missing_broadcast_warning(
    bind_ip: Ipv4Addr,
    tcp_port: u16,
    found: Option<Ipv4Addr>,
) -> Option<String> {
    (found.is_none() && !bind_ip.is_unspecified()).then(|| {
        format!(
            "Warning: Can't find broadcast address of interface {bind_ip}:{tcp_port}\n         \
             Name lookup may not work on this interface\n"
        )
    })
}

/// `tryBind`'s line for a bind error other than `EADDRINUSE`
/// (`caservertask.c:138-139`): `CAS: %s bind ERL_ERROR: %s`, the text being
/// `epicsSocketConvertErrnoToString`, which is `strerror` alone. Its only
/// caller is the broadcast socket, which only `ca_udp_bcast` opens.
#[cfg(ca_udp_bcast)]
fn try_bind_error_line(name: &str, e: &std::io::Error) -> String {
    let os = bind_source(e);
    format!(
        "CAS: {name} bind {}: {}",
        epics_base_rs::runtime::log::erl_error(),
        epics_base_rs::net::sock_err_string(os)
    )
}

/// `found` is what `osiSockDiscoverBroadcastAddresses` found for `bind_ip`.
fn bind_single_responder(
    bind_ip: Ipv4Addr,
    port: u16,
    plan: SetPlan<'_>,
    mcast_groups: &[Ipv4Addr],
    tcp_port: u16,
    found: Option<Ipv4Addr>,
) -> CaResult<BoundResponder> {
    let socket = bind_responder_socket(
        bind_ip,
        port,
        plan.origin_at(bind_ip),
        plan.role_at(bind_ip),
    )?;
    // The port the primary actually took — identical to `port`, except
    // for an ephemeral (0) request, where the kernel chose it. The only
    // consumer of the resolved port is the broadcast secondary responder
    // below, which exists only under `ca_udp_bcast`, so resolve it under
    // the same gate — otherwise the binding is unused without it.
    #[cfg(ca_udp_bcast)]
    let port = socket.local_addr()?.port();
    // Join each multicast group on this
    // responder's own socket via `IP_ADD_MEMBERSHIP` with
    // `imr_interface = bind_ip`. C `caservertask.c:634-666` joins
    // every `casMCastAddrList` group on the single `conf->udp`
    // socket of each `casIntfAddrList` entry, regardless of whether
    // that entry is a specific IP or `INADDR_ANY` — there is no
    // separate per-group socket. A wildcard `0.0.0.0` `bind_ip`
    // joins on the kernel default interface (matching C's
    // `imr_interface = INADDR_ANY` for a wildcard `conf->udpAddr`).
    // Joining here, on the one responder socket, keeps a single
    // owner for ordinary unicast/broadcast SEARCH traffic so a
    // request is answered exactly once. Per-(intf, group) failures
    // are logged and skipped — `caservertask.c:659-660`
    // `errlogPrintf`s and continues; the IOC stays up.
    for group in mcast_groups {
        match socket.join_multicast_v4(group, &bind_ip) {
            Ok(()) => tracing::debug!(
                target: "epics_ca_rs::server::udp",
                %bind_ip,
                group = %group,
                "joined multicast group on responder socket"
            ),
            Err(e) => tracing::warn!(
                target: "epics_ca_rs::server::udp",
                %bind_ip,
                group = %group,
                error = %e,
                "CA server IP_ADD_MEMBERSHIP failed — \
                 SEARCH on this group will not reach this NIC"
            ),
        }
    }
    let socket = Arc::new(socket);

    // C `caservertask.c::start_tcp_server_tasks` (lines 670-708) opens a
    // *second* UDP responder bound to the interface's broadcast address
    // whenever the primary socket is bound to a specific (non-INADDR_ANY)
    // interface IP. The comment at line 671 documents the BSD-sockets
    // oddity: a unicast-bound socket on POSIX does NOT receive UDP
    // datagrams whose destination is the interface's broadcast addr —
    // only the secondary socket bound to the broadcast addr will.
    // Without this second responder, every libca client SEARCH that
    // targets the broadcast network address (the default
    // `EPICS_CA_ADDR_LIST` fan-out shape) goes unanswered on a Rust IOC
    // configured with a specific `EPICS_CAS_INTF_ADDR_LIST` entry —
    // PVs become invisible to broadcast clients despite the server
    // running and accepting unicast searches.
    //
    // On Windows the kernel behaviour differs (a specific-IP-bound
    // socket receives broadcasts), so C `caservertask.c:671, 728`
    // guards the secondary socket with `#if !(_WIN32 || __CYGWIN__)`,
    // which is `ca_udp_bcast` (build.rs).
    let bcast: Option<Arc<std::net::UdpSocket>> = {
        #[cfg(not(ca_udp_bcast))]
        {
            let _ = (found, tcp_port);
            None
        }
        #[cfg(ca_udp_bcast)]
        {
            if let Some(w) = missing_broadcast_warning(bind_ip, tcp_port, found) {
                epics_libcom_rs::stderr_print!("{w}");
            }
            let with_primary = [plan.own, &[bind_ip]].concat();
            let plan = SetPlan {
                own: &with_primary,
                ..plan
            };
            match companion(bind_ip, found, plan.origin).map(|bcast_ip| {
                (
                    bcast_ip,
                    bind_responder_socket(
                        bcast_ip,
                        port,
                        plan.origin_at(bcast_ip),
                        plan.role_at(bcast_ip),
                    ),
                )
            }) {
                None => None,
                Some((_, Ok(s))) => Some(Arc::new(s)),
                // `tryBind` on `udpbcast` failing with EADDRINUSE reaches
                // `goto cleanup` (`caservertask.c:703`): the interface is
                // dropped whole, as for its primary socket.
                Some((_, Err(epics_base_rs::error::CaError::Io(e)))) if bind_was_held(&e) => {
                    return Err(epics_base_rs::error::CaError::Io(e));
                }
                // Any other error: `tryBind` prints and suspends the init
                // thread (`:135-141`). Under the signed-off deviation of
                // 2026-10-14 the start returns the error instead.
                Some((_, Err(e))) => {
                    if let epics_base_rs::error::CaError::Io(io) = &e {
                        epics_libcom_rs::stderr_println!(
                            "{}",
                            try_bind_error_line("UDP Socket bcast", io)
                        );
                    }
                    return Err(e);
                }
            }
        }
    };

    Ok(BoundResponder {
        bind_ip,
        socket,
        bcast,
    })
}

#[cfg(tokio_backend)]
async fn run_single_responder(
    db: Arc<PvDatabase>,
    responder: BoundResponder,
    tcp_port: u16,
    ignore_addrs: Vec<Ipv4Addr>,
) -> CaResult<()> {
    let BoundResponder {
        bind_ip,
        socket,
        bcast,
    } = responder;
    let socket = reactor_socket(&socket, bind_ip)?;
    let bcast = bcast.map(|b| reactor_socket(&b, bind_ip)).transpose()?;
    let responder = SearchResponder {
        reply: socket.clone(),
        db,
        bind_ip,
        tcp_port,
        ignore_addrs,
        udp_rl: UdpRateLimiter::from_env(),
    };
    let primary = responder.recv_loop(&socket, "CAS-UDP");

    match bcast {
        Some(bsock) => {
            let secondary = responder.recv_loop(&bsock, "CAS-UDP2");
            // First task to error wins; the other is dropped when this
            // future returns. tokio::try_join is `Drop` on cancel, so the
            // surviving loop's recv() future cancels cleanly.
            tokio::try_join!(primary, secondary).map(|_| ())
        }
        None => primary.await,
    }
}

/// What the two receive loops of one interface share.
#[cfg(tokio_backend)]
struct SearchResponder {
    /// The interface's own socket, which answers whichever of the two was
    /// read (C `reply_sock = conf->udp`, `cast_server.c:127`).
    reply: Arc<UdpSocket>,
    db: Arc<PvDatabase>,
    bind_ip: Ipv4Addr,
    tcp_port: u16,
    ignore_addrs: Vec<Ipv4Addr>,
    udp_rl: UdpRateLimiter,
}

/// A bound responder socket on the reactor: a descriptor of its own, since
/// `run` may start more than once over the same [`BoundUdp`].
#[cfg(tokio_backend)]
fn reactor_socket(socket: &std::net::UdpSocket, bind_ip: Ipv4Addr) -> CaResult<Arc<UdpSocket>> {
    let own = socket.try_clone()?;
    own.set_nonblocking(true)?;
    let socket = UdpSocket::from_std(own)?;
    // pvxs `udp_collector.cpp::UDPCollector::UDPCollector` parity
    // (commit a064677e3625): opt the kernel into SO_RXQ_OVFL so each
    // recvmsg surfaces the per-socket dropped-datagram counter as a
    // cmsg. No-op on non-Linux. Diagnostic-only; failure to enable
    // is logged at trace and the responder continues normally.
    if let Err(e) = enable_so_rxq_ovfl_for_socket(&socket) {
        tracing::trace!(
            target: "epics_ca_rs::server::udp",
            %bind_ip,
            error = %e,
            "SO_RXQ_OVFL enable failed (non-fatal)"
        );
    }
    Ok(Arc::new(socket))
}

/// Build and configure the per-bind UDP socket. Centralised so the
/// primary (interface IP) and secondary (interface broadcast addr)
/// sockets share identical socket-option setup.
/// A bind error with the address it was for. Displays as `<what>: <source>`;
/// the source stays reachable so `tryBind`'s line can print `strerror` alone.
#[derive(Debug)]
struct BindContext {
    what: String,
    source: std::io::Error,
}

impl std::fmt::Display for BindContext {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.what, self.source)
    }
}

impl std::error::Error for BindContext {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.source)
    }
}

/// The socket's own error under the [`BindContext`] it travels in, which
/// keeps only the kind: Winsock's `WSAEACCES` is a raw code.
fn bind_source(e: &std::io::Error) -> &std::io::Error {
    e.get_ref()
        .and_then(|inner| inner.downcast_ref::<BindContext>())
        .map_or(e, |ctx| &ctx.source)
}

/// `tryBind`'s EADDRINUSE: another socket holds the number.
fn bind_was_held(e: &std::io::Error) -> bool {
    port_held(bind_source(e))
}

/// One pass of `bind_responder_set` on one number.
struct SetPlan<'a> {
    /// Whose number the pass binds.
    origin: PortOrigin,
    /// The addresses an earlier bind of this pass holds.
    own: &'a [Ipv4Addr],
    /// Every address this pass binds, companions included.
    set: &'a [Ipv4Addr],
}

impl SetPlan<'_> {
    /// The origin of a bind on the set's number at `addr`. Only an address an
    /// earlier clean bind of the set covers — the same address, or the
    /// wildcard — co-binds, as an interface listed twice, or the broadcast
    /// address two interfaces share, does; anywhere else the number must be
    /// free. An earlier specific address
    /// proves nothing about another, which is why `bind_responder_set` binds
    /// wildcards first.
    fn origin_at(&self, addr: Ipv4Addr) -> PortOrigin {
        if self.own.iter().any(|h| *h == addr || h.is_unspecified()) {
            PortOrigin::Configured
        } else {
            self.origin
        }
    }

    /// The reuse role of the socket at `addr`. On unix a number this server
    /// chose takes none, so no stranger can be handed it by `bind(0)` or
    /// join it: nothing outside co-binds a CA server's chosen number, as C
    /// never chooses one. Only a socket the set itself overlaps — the
    /// wildcard and a specific address, the same address twice — needs the
    /// options to co-bind its sibling.
    fn role_at(&self, addr: Ipv4Addr) -> PortUse {
        let overlaps = |b: &&Ipv4Addr| **b == addr || b.is_unspecified() || addr.is_unspecified();
        if cfg!(unix)
            && self.origin == PortOrigin::Chosen
            && self.set.iter().filter(overlaps).count() < 2
        {
            PortUse::Exclusive
        } else {
            PortUse::Shared
        }
    }
}

/// The broadcast companion bound beside `bind_ip`, from what discovery
/// `found` for it. On a chosen number a companion on the primary's own
/// address — loopback's, which C binds at 127.0.0.1 twice
/// (`osdNetIfAddrs.c:41-52`) — is not bound: it takes nothing its primary
/// does not, and it would make the pair co-bind with the reuse options a
/// chosen number goes without (`SetPlan::role_at`).
fn companion(bind_ip: Ipv4Addr, found: Option<Ipv4Addr>, origin: PortOrigin) -> Option<Ipv4Addr> {
    found.filter(|b| !(origin == PortOrigin::Chosen && *b == bind_ip))
}

fn bind_responder_socket(
    bind_ip: Ipv4Addr,
    port: u16,
    origin: PortOrigin,
    role: PortUse,
) -> CaResult<std::net::UdpSocket> {
    use epics_base_rs::runtime::socket::{SocketOptions, udp_socket_on};
    // This is a *datagram fanout* socket: libcom's
    // `epicsSocketEnableAddressUseForDatagramFanout` (osdSockAddrReuse.cpp),
    // which the C CA server applies to exactly these sockets — the UDP name
    // receiver and its broadcast companion (caservertask.c:629, :698). It sets
    // SO_REUSEPORT (where it exists) followed by SO_REUSEADDR on *every*
    // platform, Windows included, or a second IOC on the host cannot bind the
    // CA port and never receives a broadcast SEARCH. Not to be confused with
    // the TCP time-wait helper, a Windows no-op.
    //
    // `role` is `Exclusive` on unix on a number this server chooses, which C
    // never does (`envGetInetPortConfigParam` refuses a port <= 5000): with
    // the options, Linux may hand `bind(0)` a number a same-user fanout
    // socket holds, or let one join ours, and that socket's SO_REUSEPORT group
    // then takes every SEARCH from a given client port (`SetPlan::role_at`).
    let opts = SocketOptions {
        broadcast: true,
        datagram_fanout: role == PortUse::Shared,
        ..SocketOptions::default()
    };
    // Name the socket in the error: a CA server binds several, and
    // "Address already in use" with no address is unactionable for an
    // operator whose UDP search port is taken by another process.
    let socket = udp_socket_on(SocketAddr::from((bind_ip, port)), opts, origin).map_err(|e| {
        std::io::Error::new(
            e.error.kind(),
            BindContext {
                what: format!("CA server UDP search responder bind {bind_ip}:{port}"),
                source: e.error,
            },
        )
    })?;
    // libcom commit 51191e6: Linux defaults IP_MULTICAST_ALL=1, which makes
    // a socket bound to 0.0.0.0 receive multicast for groups joined on ANY
    // socket on this host. Clear it so per-NIC search responders don't see
    // foreign multicast traffic.
    #[cfg(target_os = "linux")]
    {
        let _ = socket2::SockRef::from(&socket).set_multicast_all_v4(false);
    }
    // EPICS_CA_MCAST_TTL (epics-base 3.16, f2a1834d). Only consulted by
    // the OS for multicast destinations; safe to apply unconditionally.
    let _ = socket.set_multicast_ttl_v4(epics_base_rs::runtime::net::ca_mcast_ttl());
    Ok(socket)
}

// the standalone `run_multicast_responder` was
// removed. It bound a *second* `0.0.0.0:port` socket per multicast
// group; with `SO_REUSEADDR`/`SO_REUSEPORT` datagram fanout that
// extra socket also caught ordinary unicast/broadcast CA SEARCH
// traffic and emitted duplicate replies. C `caservertask.c:634-666`
// has no such per-group socket — it joins every `casMCastAddrList`
// group on the single `conf->udp` socket of each interface entry.
// `run_single_responder` now owns the joins for both specific and
// wildcard interfaces, matching C.

/// Cross-datagram accumulator for the UDP SEARCH responder: the reply
/// batch under construction plus the per-datagram VERSION-echo state
/// ([`shape_search_reply_dg`] consults both at flush time). Persisting it
/// across [`parse_search_datagram`] calls lets a caller coalesce several
/// same-source datagrams into one reply — C `cast_server.c:266-281` drains
/// the recv queue (FIONREAD) into a single `cas_send_dg_msg`.
#[derive(Default)]
pub(crate) struct SearchReplyBatch {
    /// One outbound datagram in progress. Byte 0 holds the seeded VERSION
    /// placeholder; SEARCH replies are appended after it.
    send_buf: Vec<u8>,
    /// The minor and `m_cid` of this batch's last VERSION, unsupported ones
    /// included: C `udp_version_action` stores both before refusing
    /// (`camessage.c:2096-2107`), and the flush keeps the header, echoing
    /// the `m_cid`, only for a CA_V411 minor. C also resets them per
    /// datagram, before flushing the old peer's batch (`cast_server.c:197-212`),
    /// so a batch ending in a VERSION-less datagram or flushed by another
    /// peer's loses its VERSION header. That ordering is a C defect and is
    /// not copied.
    last_version: Option<(u16, u32)>,
}

impl SearchReplyBatch {
    /// Shape the trailing (post-last-flush) batch into its on-wire bytes,
    /// or `None` when empty. The blocking responder
    /// (`crate::server::blocking`) calls this to emit the final datagram
    /// after [`parse_search_datagram`] returns; the async responder does the
    /// equivalent through `flush_send_buf`. Encapsulates the private batch
    /// fields so the shaping stays in one place.
    pub(crate) fn shape_trailing(&self) -> Option<Vec<u8>> {
        shape_search_reply_dg(&self.send_buf, self.last_version)
    }

    /// Shape the current batch into its on-wire datagram (or `None` when
    /// empty), then reset the batch to empty. The blocking responder
    /// (`crate::server::blocking`) calls this to flush at a coalescing-group
    /// boundary — a recv-queue drain (FIONREAD == 0), a peer change, or
    /// shutdown — which is byte-equivalent to the async responder's
    /// `flush_send_buf` (shape + `send_buf.clear()`) followed by the
    /// peer-change `last_version` reset (`recv_loop`,
    /// udp.rs:846-849). Resetting the whole batch keeps the invariant "a
    /// non-empty batch's `client_*` echo state belongs to its own replies"
    /// true by construction for the next group.
    pub(crate) fn take_reply(&mut self) -> Option<Vec<u8>> {
        let dg = self.shape_trailing();
        *self = SearchReplyBatch::default();
        dg
    }
}

/// `log_header`'s context at each of C's three empty-name refusals,
/// `claim_ciu_action`, `search_reply_udp` and `search_reply_tcp`.
pub(crate) const EMPTY_PV_NAME: &str = "empty PV name in UDP search request?";

/// C `MAX_UDP_RECV` (`caProto.h:65`), a UDP client's `recv.maxstk`.
const MAX_UDP_RECV: usize = 0xffff + 16;

/// C `cast_server.c:228-240`: `camessage` returned OK short of the end.
fn log_partial_datagram(peer: SocketAddr, left: usize) {
    use epics_base_rs::runtime::log::errlog_vprintf;
    errlog_vprintf(format_args!(
        "CAS: partial (damaged?) UDP msg of {left} bytes from {peer} ?\n"
    ));
    errlog_vprintf(format_args!(
        "CAS: message received at {}\n",
        chrono::Local::now().format("%Y-%m-%d %H:%M:%S")
    ));
}

/// One SEARCH reply's bytes, header and payload.
const SEARCH_REPLY_LEN: usize = CaHeader::SIZE + 8;

/// The SEARCH reply to the client's `cid`. Its `sid` is `~0U`, as C
/// `search_reply_udp` sets it (`rsrv/camessage.c:2193-2197`): the client
/// takes the server's IP from the reply's source address, which is right
/// by construction on a multi-homed host where a probe-derived address
/// may name the wrong interface.
fn search_reply(tcp_port: u16, cid: u32) -> [u8; SEARCH_REPLY_LEN] {
    let mut resp = CaHeader::new(CA_PROTO_SEARCH);
    resp.postsize = 8;
    resp.data_type = tcp_port;
    resp.count = 0;
    resp.cid = u32::MAX;
    resp.available = cid;
    let mut reply = [0u8; SEARCH_REPLY_LEN];
    reply[..CaHeader::SIZE].copy_from_slice(&resp.to_bytes());
    reply[CaHeader::SIZE..CaHeader::SIZE + 2].copy_from_slice(&CA_MINOR_VERSION.to_be_bytes());
    reply
}

/// The VERSION a reply batch starts with; [`shape_search_reply_dg`] fills
/// in its `cid` and `data_type`, or strips it, at flush.
fn version_placeholder() -> [u8; CaHeader::SIZE] {
    let mut ver = CaHeader::new(CA_PROTO_VERSION);
    ver.count = CA_MINOR_VERSION;
    ver.to_bytes()
}

/// A datagram of the one reply to `cid`, under the VERSION last seen.
fn one_search_reply(tcp_port: u16, cid: u32, last_version: Option<(u16, u32)>) -> Vec<u8> {
    let mut batch = version_placeholder().to_vec();
    batch.extend_from_slice(&search_reply(tcp_port, cid));
    shape_search_reply_dg(&batch, last_version).expect("a batch with a reply in it is sent")
}

/// The lookup's answer when it gives one without waiting. Unconstrained,
/// since tokio's task budget would make a free lock look held to it.
pub(crate) fn answer_now(lookup: impl std::future::Future<Output = bool>) -> Option<bool> {
    let mut lookup = std::pin::pin!(tokio::task::unconstrained(lookup));
    match lookup
        .as_mut()
        .poll(&mut std::task::Context::from_waker(std::task::Waker::noop()))
    {
        std::task::Poll::Ready(found) => Some(found),
        std::task::Poll::Pending => None,
    }
}

/// A SEARCH whose name lookup did not answer on its first poll, a gateway
/// connecting the name upstream: cas's `pverAsyncCompletion`
/// (`casDGClient.cc:197-235`). It is looked up again on its own and, if the
/// name exists, answered with a datagram of a VERSION and its reply, as cas
/// answers on completion (`casDGClient.cc:511-547`), the VERSION being the
/// one the client sent before it (`casAsyncPVExistIOI.cpp:21-33`).
pub(crate) struct DeferredSearch {
    lookup: NameSearch,
    peer: SocketAddr,
    reply: Vec<u8>,
}

impl DeferredSearch {
    /// Waits the lookup out: the client and its reply when the name exists.
    pub(crate) async fn resolve(self) -> Option<(SocketAddr, Vec<u8>)> {
        self.lookup.await.then_some((self.peer, self.reply))
    }
}

/// Parse one inbound UDP datagram's CA messages (VERSION + SEARCH),
/// appending SEARCH-reply bytes to `batch`. This is the shared
/// decode/respond core of the CA UDP name-search responder: the async
/// reactor front-end (`recv_loop`) and the blocking thread-per-client
/// front-end (`crate::server::blocking`, the embedded-target server) both
/// call it, so a search reply is byte-identical on either path.
///
/// `batch` persists across calls so the caller can coalesce several
/// same-source datagrams into one reply datagram (C FIONREAD drain). When
/// the accumulated batch would exceed the ~1 KB UDP flush threshold, the
/// current batch is shaped ([`shape_search_reply_dg`]) and pushed to
/// `ready`, and a fresh batch is begun — mirroring `cas_copy_in_header`'s
/// mid-batch flush (`caserverio.c:280-294`). The caller sends each `ready`
/// datagram; the trailing `batch.send_buf` is shaped and sent when the
/// caller's recv queue drains or the peer changes.
///
/// `lookup_src` is the datagram source threaded into `has_name_from` for
/// host-scoped gateway `.pvlist` admission (C `pvExistTest`).
///
/// A name whose lookup does not answer on its first poll goes to
/// `deferred`, for the caller to resolve on its own ([`DeferredSearch`]),
/// so it delays no other name. A local record answers at once, so the
/// parse never waits and needs no runtime.
///
/// C: `search_reply_udp` / `udp_version_action` (`rsrv/camessage.c`).
pub(crate) fn parse_search_datagram(
    input: &[u8],
    db: &PvDatabase,
    tcp_port: u16,
    lookup_src: SocketAddr,
    batch: &mut SearchReplyBatch,
    ready: &mut Vec<Vec<u8>>,
    deferred: &mut Vec<DeferredSearch>,
) {
    // match C's `MAX_UDP_SEND = 1024` (`caProto.h:66`).
    // `cas_copy_in_header` (`caserverio.c:280-294`) flushes when the next
    // message would push `stk > maxstk`, so C never builds a UDP reply
    // datagram larger than ~1024 bytes. Third-party CA implementations
    // (Java CAJ, asyncio-ca, embedded ports) may assume that contract and
    // truncate the tail of larger replies. libca peers pre-allocate
    // `recvBuf[MAX_UDP_RECV]` so they tolerate larger, but the wire-byte
    // parity argument favors matching the C constant.
    const UDP_FLUSH_THRESHOLD: usize = 1024;
    let SearchReplyBatch {
        send_buf,
        last_version,
    } = batch;
    // C `cast_server.c:197` resets it for every datagram.
    let mut minor = 0;
    let mut offset = 0;
    loop {
        // `camessage` (`camessage.c:2389-2532`) in its order. Every refusal
        // ends the datagram silently; an unfinished message ends it with the
        // partial line.
        let left = input.len() - offset;
        if left < CaHeader::SIZE {
            if left > 0 {
                log_partial_datagram(lookup_src, left);
            }
            return;
        }
        let Ok((hdr, hdr_len)) = CaHeader::from_bytes_for_peer(&input[offset..], minor) else {
            // The extended annex is cut short.
            log_partial_datagram(lookup_src, left);
            return;
        };
        // The UDP half of `camessage.c:2427-2446`: until this datagram's
        // VERSION, its client is too old to answer.
        if hdr.cmmd != CA_PROTO_VERSION && minor < CA_MINIMUM_SUPPORTED_VERSION {
            return;
        }
        // Saturating: an extended body of `0xFFFFFFE8` bytes or more wraps
        // the sum where `usize` is 32 bits, and is over `MAX_UDP_RECV` anyway.
        let msg_len = hdr_len.saturating_add(hdr.actual_postsize());
        if msg_len & 0x7 != 0 {
            return;
        }
        // A UDP buffer never grows (`caservertask.c:1334`). C also drains
        // the excess from the datagrams that follow, which are not this
        // message's; that is not copied.
        if msg_len > MAX_UDP_RECV {
            return;
        }
        if msg_len > left {
            log_partial_datagram(lookup_src, left);
            return;
        }
        let payload = &input[offset + hdr_len..offset + msg_len];

        // C UDP dispatcher (camessage.c:2505-2516) allows only
        // udp_version_action (cmd 0) and search_reply_udp (cmd 6)
        // to succeed. Every other cmd index in the udpJumpTable
        // is bound to bad_udp_cmd_action which returns RSRV_ERROR
        // — the dispatcher loop then `break`s out, dropping the
        // rest of this datagram. Pre-fix Rust just advanced
        // `offset` and parsed the next message regardless;
        // a peer could chain a junk cmd before a SEARCH and the
        // chained SEARCH would still be processed even though
        // C IOC would have stopped parsing at the junk cmd.
        //
        // VERSION's UDP handler (udp_version_action, camessage.c:
        // 2094-2110) is a no-op for the stateless Rust responder:
        // it only stored per-client minor_version_number +
        // seqNoOfReq in C; Rust doesn't track UDP-per-datagram
        // state, so we just allow the VERSION header to pass and
        // continue.
        if hdr.cmmd != CA_PROTO_VERSION && hdr.cmmd != CA_PROTO_SEARCH {
            break;
        }
        if hdr.cmmd == CA_PROTO_VERSION {
            minor = crate::protocol::declared_minor(&hdr);
            *last_version = Some((minor, hdr.cid));
            // C `udp_version_action` returns RSRV_ERROR on
            // `!CA_VSUPPORTED(m_count)` and the UDP dispatcher
            // breaks out of the current datagram on any non-OK
            // status. Pre-fix Rust accepted any VERSION and
            // happily kept parsing later messages in the same
            // datagram — a malformed VERSION-first datagram could
            // still elicit a Rust SEARCH reply where rsrv would
            // have dropped the rest. Mirror C: bad version
            // breaks the per-datagram parse.
            if !crate::protocol::declares_supported_version(&hdr) {
                break;
            }
        }
        if hdr.cmmd == CA_PROTO_SEARCH {
            // C `search_reply_udp` (rsrv/camessage.c:2151-2153)
            // rejects unsupported minor versions BEFORE the
            // empty-name check. `CA_VSUPPORTED(minor) = minor >= 4`
            // (CA_MINIMUM_SUPPORTED_VERSION in caProto.h:34). C
            // returns RSRV_ERROR which skips the reply. Ancient
            // libca clients (pre-V4.4) parse search replies with a
            // different layout; emitting our V4.13 reply confuses
            // them or worse, fabricates a usable channel they
            // can't actually open.
            // C `search_reply_udp` (camessage.c:2151-2153)
            // returns RSRV_ERROR on unsupported minor version and
            // the UDP dispatcher breaks out of the datagram. Pre-
            // fix Rust skipped only the offending SEARCH and kept
            // parsing later messages in the same datagram, so a
            // malformed SEARCH-first datagram could still elicit
            // a Rust reply for a later message where rsrv would
            // have dropped the rest. Match C: bad-version SEARCH
            // ends the per-datagram parse.
            if !crate::protocol::declares_supported_version(&hdr) {
                break;
            }
            // C `search_reply_udp` (rsrv/camessage.c:2159-2163) rejects
            // SEARCH whose `m_postsize <= 1` with `log_header` ("empty PV
            // name in UDP search request?") and returns RSRV_OK. The
            // null-terminator alone is 1 byte; a usable PV name
            // needs at least one non-null byte plus the terminator
            // (postsize >= 2). Without this guard the Rust path
            // would parse `pv_name = ""` from an attacker's empty-
            // postsize SEARCH burst and call `db.has_name("")` on
            // every datagram — wasted lookups + a non-trivial
            // amplification vector if a record happened to be
            // named "" (impossible in practice, but the C side
            // documents the reject and we match it).
            if payload.len() <= 1 {
                crate::server::tcp::print_log_header(lookup_src, &hdr, EMPTY_PV_NAME, 0, None);
                offset += msg_len;
                continue;
            }

            // Extract PV name (null-terminated)
            // C `search_reply_udp` forces
            // `pName[mp->m_postsize - 1] = '\0'`. Cap the
            // NUL search at `postsize - 1` so an unterminated
            // peer name is treated as a `postsize - 1` byte
            // name (matching rsrv) rather than the full
            // payload (Rust pre-fix).
            let scan_end = payload.len().saturating_sub(1);
            let pv_name_end = payload[..scan_end]
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(scan_end);
            {
                let pv_name = &payload[..pv_name_end];
                // thread the datagram source address
                // into the search resolver so the CA gateway can
                // apply host-scoped `.pvlist` `DENY FROM host`
                // admission at search time (parity with C
                // `pvExistTest` passing the client host to
                // `gateAs::findEntry`).
                let mut lookup = db.search(pv_name, Some(lookup_src));
                match answer_now(&mut lookup) {
                    Some(false) => {}
                    None => deferred.push(DeferredSearch {
                        lookup,
                        peer: lookup_src,
                        reply: one_search_reply(tcp_port, hdr.available, *last_version),
                    }),
                    Some(true) => {
                        // accumulate into send_buf
                        // and ALWAYS pre-seed a VERSION placeholder
                        // at byte 0 of a fresh batch — matching
                        // `rsrv_version_reply`'s up-front seed.
                        // `cas_send_dg_msg` decides at flush time
                        // whether to keep (CA_V411 peer) or strip
                        // (pre-V4.11 peer) those 16 bytes. The
                        // placeholder always being present means a
                        // chained inbound that puts SEARCH before
                        // VERSION still gets a VERSION-led reply.
                        // Flush before append if the next reply
                        // would push us over the MTU; the post-
                        // flush re-seed (handled below) mirrors C's
                        // per-flush re-seed.
                        if !send_buf.is_empty()
                            && send_buf.len() + SEARCH_REPLY_LEN > UDP_FLUSH_THRESHOLD
                        {
                            // Over the ~1 KB MTU: shape the current batch, hand it
                            // to the caller to send, and begin a fresh batch. C
                            // `cas_copy_in_header` flushes mid-build the same way
                            // (`caserverio.c:280-294`).
                            if let Some(dg) = shape_search_reply_dg(&send_buf[..], *last_version) {
                                ready.push(dg);
                            }
                            send_buf.clear();
                        }
                        if send_buf.is_empty() {
                            send_buf.extend_from_slice(&version_placeholder());
                        }
                        send_buf.extend_from_slice(&search_reply(tcp_port, hdr.available));
                    }
                }
                // C parity: `search_reply_udp` (rsrv/camessage.c:2167-2170)
                // silently returns on `dbChannelTest` failure for ALL
                // UDP searches — there is no DO_REPLY branch on the
                // UDP path. Only `search_reply_tcp` honours the flag
                // and emits CA_PROTO_NOT_FOUND. Emitting NOT_FOUND
                // here surprised C libca clients running through a
                // name-server-list iteration: a UDP NOT_FOUND from a
                // peer would short-circuit the broadcast search,
                // missing IOCs that hadn't responded yet.
            }
        }

        offset += msg_len;
    }
}

#[cfg(tokio_backend)]
impl SearchResponder {
    /// Whether a datagram from `src` is read at all: not while the IOC is
    /// paused (`cast_server.c:192`), not from an
    /// `EPICS_CAS_IGNORE_ADDR_LIST` address, and within its source's rate.
    fn admits(&self, src: &SocketAddr) -> bool {
        if pause::paused()
            || matches!(src, SocketAddr::V4(v4) if self.ignore_addrs.contains(v4.ip()))
        {
            return false;
        }
        let allowed = self.udp_rl.allow(src);
        if !allowed {
            metrics::counter!("ca_server_udp_search_drops_total").increment(1);
        }
        allowed
    }

    /// `role` is C's own name for the thread this loop replaces: `CAS-UDP`
    /// for an interface's primary socket, `CAS-UDP2` for its broadcast
    /// secondary (`caservertask.c:723`, `:733`). It is the watchdog row's
    /// name, so the two sockets of one interface are told apart in the report.
    async fn recv_loop(&self, socket: &UdpSocket, role: &'static str) -> CaResult<()> {
        let Self {
            reply,
            db,
            bind_ip,
            tcp_port,
            ..
        } = self;
        // C's UDP name-search thread registers with the watchdog through the same
        // `casAttachThreadToClient` its TCP siblings use — `cast_server.c:151`
        // builds a `client` for the datagram socket and attaches this thread to
        // it. Unbounded: the loop parks in `recv_from`, and an IOC nobody is
        // searching for is quiet rather than wedged.
        let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
            format!("{role} {bind_ip}"),
            epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
            None,
        );
        // 64 KB receive buffer — IPv4 maximum datagram size. The previous
        // 4 KB cap silently truncated bursts of multi-PV searches in
        // active facilities (each search message is ~24 bytes inc. PV
        // name; 4 KB held ~150 PVs while a typical site burst is many
        // hundreds, especially during gateway restart storms). 64 KB
        // matches the kernel ceiling without risking truncation.
        // Heap-allocated because 64 KB on the per-task stack is large
        // and the `Box<[u8]>` cost is amortized over the listener's
        // lifetime — one allocation, reused on every recv.
        let mut buf = vec![0u8; 64 * 1024];

        // Tracks the previously-observed SO_RXQ_OVFL counter for this
        // socket. Logged on transitions only — pvxs `udp_collector.cpp:55-67`.
        let mut prev_drops: u32 = 0;

        // secondary buffer for peek-and-drain across queued
        // inbounds. Heap-allocated once and reused on every iteration.
        let mut peek_buf = vec![0u8; 64 * 1024];

        // The searches resolving on their own ([`DeferredSearch`]), ended with
        // this loop so none replies from a responder that stopped.
        let mut resolving = tokio::task::JoinSet::new();

        loop {
            while resolving.try_join_next().is_some() {}
            // C `cast_server.c:171-179`: a UDP recv error never exits the cast
            // server thread — it logs and sleeps 1 s, then keeps receiving. On
            // Windows, `WSAECONNRESET` (os error 10054) surfaces here whenever an
            // earlier send from this socket drew an ICMP port-unreachable
            // (KB263823); on Linux a connected-socket ICMP shows as
            // `ECONNREFUSED`. Propagating the error instead killed the SEARCH
            // responder for the rest of the server's life.
            let (len, src, drops) = match recv_from_with_drop_count_socket(socket, &mut buf).await {
                Ok(v) => v,
                Err(e) => {
                    tracing::warn!(
                        target: "epics_ca_rs::server::udp",
                        %bind_ip,
                        "CAS: UDP recv error: {e}"
                    );
                    tokio::time::sleep(std::time::Duration::from_secs(1)).await;
                    continue;
                }
            };
            if drops != 0 && drops != prev_drops {
                tracing::debug!(
                    target: "epics_ca_rs::server::udp",
                    %bind_ip,
                    prev = prev_drops,
                    drops,
                    "CA server UDP search responder buffer overflow"
                );
            }
            prev_drops = drops;

            if !self.admits(&src) {
                continue;
            }

            // per-(src, batch) state that survives across queued
            // same-src inbounds. Pre-fix Rust created a fresh send_buf
            // per inbound and flushed immediately, so a search storm of
            // N small datagrams from the same client yielded N reply
            // datagrams. C `cast_server.c:266-281` only flushes when
            // FIONREAD reports the recv queue is drained OR the peer
            // changes. Mirror that: accumulate same-src replies across
            // peeked inbounds; flush on peer change or queue drain.
            let mut current_src = src;
            // Owned copy of the current inbound so subsequent
            // `try_recv_from(&mut peek_buf)` peeks don't conflict with
            // the parse borrow. Reused via `clear()` + `extend_from_slice`.
            let mut current_buf: Vec<u8> = Vec::with_capacity(64 * 1024);
            current_buf.extend_from_slice(&buf[..len]);
            // Reply batch + per-datagram VERSION-echo state, persisted across
            // this inbound and any same-source datagrams drained below, so a
            // search storm of N same-peer datagrams yields ONE outbound — C
            // `cast_server.c:266-281` accumulates into one `cas_send_dg_msg`.
            let mut batch = SearchReplyBatch::default();
            'parse: loop {
                let mut ready: Vec<Vec<u8>> = Vec::new();
                let mut deferred = Vec::new();
                parse_search_datagram(
                    &current_buf,
                    db,
                    *tcp_port,
                    current_src,
                    &mut batch,
                    &mut ready,
                    &mut deferred,
                );
                // Send this datagram's over-threshold batches to its peer. C
                // `cas_send_dg_msg` flushes each full batch as it is built
                // (`caserverio.c:280-294`); the trailing partial batch is flushed
                // by the peer-change / queue-drain logic below.
                for dg in ready.drain(..) {
                    send_reply_dg(reply, current_src, &dg, bind_ip).await;
                }
                for search in deferred {
                    let (reply, bind_ip) = (reply.clone(), *bind_ip);
                    resolving.spawn(async move {
                        if let Some((peer, dg)) = search.resolve().await {
                            send_reply_dg(&reply, peer, &dg, &bind_ip).await;
                        }
                    });
                }
                // peek for queued inbounds. C `cast_server.c:266-281`
                // calls `socket_ioctl(FIONREAD, &nchars)` after each
                // `camessage()` and ONLY flushes `cas_send_dg_msg` when
                // `nchars == 0` or the peer changes. Mirror that — drain
                // queued same-src inbounds into the same `send_buf` so a
                // search storm of N small same-peer datagrams yields ONE
                // outbound, not N. Different-src peeks flush the current
                // batch and start a fresh one for the new src.
                //
                // a queued datagram that is rejected (ignore-list,
                // rate limit) must NOT restart the parser
                // over the *previous* datagram's bytes still sitting in
                // `current_buf`, and must NOT leave `current_src` pointing
                // at the rejected peer. C `cast_server.c` always overwrites
                // `client->recv.buf` with `recvfrom` before `camessage()`
                // runs, and an ignored datagram sets `status = -1` so the
                // whole parse + `client->addr` update is skipped. Mirror
                // that: drain-and-discard rejected datagrams in this inner
                // loop without touching `current_src` / `current_buf`;
                // only an accepted datagram performs the peer-change flush,
                // replaces `current_buf`, and re-enters `'parse`.
                let next_datagram = loop {
                    match socket.try_recv_from(&mut peek_buf) {
                        Ok((peek_len, peek_src)) => {
                            // A rejection discards the datagram without
                            // changing peer state — C skips `camessage()`
                            // for `casIgnoreAddrs` hits via `status = -1`.
                            if !self.admits(&peek_src) {
                                continue;
                            }
                            break Some((peek_len, peek_src));
                        }
                        Err(_) => break None, // recv queue drained
                    }
                };
                match next_datagram {
                    Some((peek_len, peek_src)) => {
                        if peek_src != current_src {
                            // Peer change: flush current batch to the old
                            // src, then reset batch state for the new src.
                            flush_send_buf(reply, current_src, &mut batch, bind_ip).await;
                            current_src = peek_src;
                            batch.last_version = None;
                        }
                        // Replace `current_buf` with the accepted
                        // datagram's bytes BEFORE re-entering `'parse` so
                        // the parser never reprocesses the previous
                        // datagram under a new `current_src`.
                        current_buf.clear();
                        current_buf.extend_from_slice(&peek_buf[..peek_len]);
                        continue 'parse;
                    }
                    None => break 'parse, // recv queue drained
                }
            } // 'parse
            // flush the accumulated SEARCH replies as a single outbound
            // datagram. `cas_send_dg_msg` does the same after each batch is
            // fully parsed.
            if !batch.send_buf.is_empty() {
                flush_send_buf(reply, current_src, &mut batch, bind_ip).await;
            }
        }
    }
}

/// Shape the final on-wire bytes of one accumulated SEARCH-reply batch —
/// the pure, I/O-free core of `cas_send_dg_msg` (`caserverio.c:185-201`).
/// Shared by the async responder (`flush_send_buf`) and the blocking
/// thread-per-client responder (`crate::server::blocking`), so a reply is
/// byte-identical on either front-end.
///
/// If the last VERSION's minor is CA_V411, the seeded VERSION placeholder
/// at bytes 0..16 is patched with the final header (cid = its `m_cid`,
/// data_type = `sequenceNoIsValid`). Otherwise the 16-byte placeholder
/// is stripped — pre-V4.11 peers must not see the VERSION header. Returns
/// `None` when there is nothing to send. Does not mutate `send_buf`; the
/// caller clears it after a flush.
pub(crate) fn shape_search_reply_dg(
    send_buf: &[u8],
    last_version: Option<(u16, u32)>,
) -> Option<Vec<u8>> {
    if send_buf.is_empty() {
        return None;
    }
    if let Some((11.., client_seq)) = last_version {
        // Patch placeholder at bytes 0..16 with final seq/data_type.
        // The placeholder was seeded with cid=0, data_type=0.
        let mut out = send_buf.to_vec();
        if out.len() >= CaHeader::SIZE {
            let mut ver = CaHeader::new(CA_PROTO_VERSION);
            ver.count = CA_MINOR_VERSION;
            ver.cid = client_seq;
            ver.data_type = 1;
            out[..CaHeader::SIZE].copy_from_slice(&ver.to_bytes());
        }
        Some(out)
    } else if send_buf.len() >= CaHeader::SIZE {
        // Pre-V4.11 peer: strip the placeholder.
        Some(send_buf[CaHeader::SIZE..].to_vec())
    } else {
        // Defensive: nothing past the placeholder, nothing to send.
        None
    }
}

/// Send one already-shaped reply datagram to `src`. On failure, log at warn
/// level instead of silently discarding (`caserverio.c:214-222`
/// `errlogPrintf` parity).
#[cfg(tokio_backend)]
async fn send_reply_dg(socket: &UdpSocket, src: SocketAddr, payload: &[u8], bind_ip: &Ipv4Addr) {
    if let Err(e) = socket.send_to(payload, src).await {
        tracing::warn!(
            target: "epics_ca_rs::server::udp",
            %bind_ip,
            dst = %src,
            payload_len = payload.len(),
            error = %e,
            "CA server UDP SEARCH-reply batch send failed"
        );
        metrics::counter!("ca_server_udp_search_reply_send_failures_total").increment(1);
    }
}

/// Shape the batch's trailing `send_buf` and send it as one datagram, then
/// clear the batch buffer. The async responder's flush path.
#[cfg(tokio_backend)]
async fn flush_send_buf(
    socket: &UdpSocket,
    src: SocketAddr,
    batch: &mut SearchReplyBatch,
    bind_ip: &Ipv4Addr,
) {
    if let Some(payload) = shape_search_reply_dg(&batch.send_buf, batch.last_version) {
        send_reply_dg(socket, src, &payload, bind_ip).await;
    }
    batch.send_buf.clear();
}

/// Per-source-IP cap on the UDP search responder. Mitigates
/// amplification (a tiny SEARCH eliciting a much larger SEARCH_REPLY
/// across many records) and absurd loops from misconfigured clients.
///
/// A fixed one-second window: coarse but cheap; replace with per-IP
/// token buckets if a finer policy is ever needed.
#[cfg(tokio_backend)]
struct UdpRateLimiter {
    /// 0 is no limit.
    cap_per_sec: u32,
    window: std::sync::Mutex<SearchWindow>,
}

/// The searches admitted from each source since the window opened. One window
/// for all sources, so that dropping the old counts is one step a second and
/// never a scan per packet, however many addresses a flood comes from.
#[cfg(tokio_backend)]
struct SearchWindow {
    since: std::time::Instant,
    counts: std::collections::HashMap<std::net::IpAddr, u32>,
}

#[cfg(tokio_backend)]
impl UdpRateLimiter {
    fn from_env() -> Self {
        let cap = epics_base_rs::runtime::env::get_lossy("EPICS_CAS_UDP_SEARCH_RATE_LIMIT")
            .and_then(|s| s.parse().ok())
            .unwrap_or(0u32);
        Self::new(cap)
    }

    fn new(cap_per_sec: u32) -> Self {
        Self {
            cap_per_sec,
            window: std::sync::Mutex::new(SearchWindow {
                since: std::time::Instant::now(),
                counts: std::collections::HashMap::new(),
            }),
        }
    }

    fn allow(&self, src: &SocketAddr) -> bool {
        self.cap_per_sec == 0 || self.allow_at(src.ip(), std::time::Instant::now())
    }

    fn allow_at(&self, src: std::net::IpAddr, now: std::time::Instant) -> bool {
        let mut window = self.window.lock().unwrap();
        if now.saturating_duration_since(window.since) >= std::time::Duration::from_secs(1) {
            window.since = now;
            window.counts = std::collections::HashMap::new();
        }
        let admitted = window.counts.entry(src).or_insert(0);
        let allowed = *admitted < self.cap_per_sec;
        *admitted += u32::from(allowed);
        allowed
    }
}

#[cfg(all(test, tokio_backend))]
mod search_rate_limit_tests {
    use super::*;
    use epics_base_rs::runtime::time::deadline_after;
    use std::net::IpAddr;
    use std::time::{Duration, Instant};

    #[test]
    fn a_source_gets_its_cap_in_each_second() {
        let limiter = UdpRateLimiter::new(2);
        let (a, b): (IpAddr, IpAddr) = ([10, 0, 0, 1].into(), [10, 0, 0, 2].into());
        let start = limiter.window.lock().unwrap().since;
        assert!(limiter.allow_at(a, start));
        assert!(limiter.allow_at(a, start));
        assert!(!limiter.allow_at(a, start));
        assert!(limiter.allow_at(b, start), "one source spent another's cap");
        assert!(!limiter.allow_at(a, deadline_after(start, Duration::from_millis(999))));
        assert!(limiter.allow_at(a, deadline_after(start, Duration::from_secs(1))));

        let off = UdpRateLimiter::new(0);
        assert!((0..100).all(|_| off.allow(&SocketAddr::new(a, 1))));
    }

    /// Every packet of a flood from changing addresses once scanned the counts
    /// of all the others: 200 000 of them took minutes.
    #[test]
    fn a_flood_of_sources_costs_each_packet_the_same() {
        let limiter = UdpRateLimiter::new(1);
        let start = limiter.window.lock().unwrap().since;
        let deadline = epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        for n in 0..200_000u32 {
            assert!(limiter.allow_at(IpAddr::V4(n.into()), start));
            assert!(Instant::now() < deadline, "at source {n}");
        }
    }
}

#[cfg(test)]
mod per_datagram_minor_tests {
    use super::*;
    use epics_base_rs::runtime::task::block_on_sync;
    use epics_base_rs::types::EpicsValue;

    fn search(cid: u32) -> Vec<u8> {
        let mut h = CaHeader::new(CA_PROTO_SEARCH);
        h.postsize = 8;
        h.data_type = 10;
        h.count = CA_MINOR_VERSION;
        h.cid = cid;
        h.available = cid;
        let mut f = h.to_bytes().to_vec();
        f.extend_from_slice(b"LO\0\0\0\0\0\0");
        f
    }

    /// `cast_server.c:197` resets the version before each datagram, so a
    /// VERSION-less SEARCH drained into the batch behind its own source's
    /// VERSION datagram is still unidentified and dropped
    /// (`camessage.c:2427-2446`).
    #[test]
    fn a_drained_datagram_does_not_inherit_the_last_version() {
        let db = PvDatabase::new();
        block_on_sync(db.add_pv("LO", EpicsValue::Long(0)))
            .expect("no runtime on this thread")
            .expect("add_pv");
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let src = SocketAddr::from(([127, 0, 0, 1], 40000));
        let (mut batch, mut ready) = (SearchReplyBatch::default(), Vec::new());
        for dg in [[version.to_bytes().to_vec(), search(1)].concat(), search(2)] {
            parse_search_datagram(&dg, &db, 5064, src, &mut batch, &mut ready, &mut Vec::new());
        }
        ready.extend(batch.take_reply());
        let mut replies = Vec::new();
        for dg in &ready {
            let mut at = 0;
            while at < dg.len() {
                let h = CaHeader::from_bytes(&dg[at..]).expect("a reply header");
                if h.cmmd == CA_PROTO_SEARCH {
                    replies.push(h.available);
                }
                at += CaHeader::SIZE + h.postsize as usize;
            }
        }
        assert_eq!(replies, [1]);
    }
}

#[cfg(test)]
mod mr_r8_responder_plan_tests {
    //! a wildcard interface configuration must produce exactly
    //! one responder socket — the single owner of ordinary
    //! unicast/broadcast SEARCH traffic — even when multicast groups
    //! are configured. No extra per-multicast-group `0.0.0.0:port`
    //! socket may be created.
    use super::plan_responder_specs;
    use std::net::Ipv4Addr;

    /// Pre-fix, a wildcard interface plus N multicast groups spawned
    /// 1 primary + N group-only responders, all bound `0.0.0.0:port`
    /// — duplicate-reply fanout. The plan must now be a single
    /// wildcard responder that itself carries every multicast group.
    #[test]
    fn mr_r8_wildcard_with_mcast_groups_yields_one_responder() {
        let groups = vec![Ipv4Addr::new(224, 0, 0, 100), Ipv4Addr::new(224, 0, 0, 101)];
        // Empty intf list → default wildcard interface.
        let specs = plan_responder_specs(Vec::new(), &groups);
        assert_eq!(
            specs.len(),
            1,
            "wildcard config must produce exactly ONE responder \
             socket, not one-per-multicast-group"
        );
        let (bind_ip, mcast) = &specs[0];
        assert_eq!(*bind_ip, Ipv4Addr::UNSPECIFIED);
        assert_eq!(
            mcast, &groups,
            "the single wildcard responder must own ALL multicast \
             group joins (C `conf->udp` parity)"
        );

        // An explicit `0.0.0.0` entry behaves identically.
        let specs2 = plan_responder_specs(vec![Ipv4Addr::UNSPECIFIED], &groups);
        assert_eq!(specs2.len(), 1);
        assert_eq!(specs2[0].1, groups);
    }

    /// A specific-interface configuration keeps one responder per
    /// interface entry, each carrying the full multicast group list.
    #[test]
    fn mr_r8_specific_intfs_each_own_all_mcast_groups() {
        let groups = vec![Ipv4Addr::new(224, 0, 0, 200)];
        let intfs = vec![Ipv4Addr::new(10, 0, 0, 1), Ipv4Addr::new(10, 0, 0, 2)];
        let specs = plan_responder_specs(intfs.clone(), &groups);
        assert_eq!(specs.len(), 2, "one responder per interface entry");
        for (i, (bind_ip, mcast)) in specs.iter().enumerate() {
            assert_eq!(*bind_ip, intfs[i]);
            assert_eq!(
                mcast, &groups,
                "each interface responder joins every multicast group \
                 on its own socket (C `conf->udp` parity)"
            );
        }
    }

    /// No multicast groups: exactly one wildcard responder with an
    /// empty group list — no spurious extra sockets.
    #[test]
    fn mr_r8_no_mcast_groups_yields_single_plain_responder() {
        let specs = plan_responder_specs(Vec::new(), &[]);
        assert_eq!(specs.len(), 1);
        assert_eq!(specs[0].0, Ipv4Addr::UNSPECIFIED);
        assert!(specs[0].1.is_empty());
    }
}

#[cfg(test)]
pub(in crate::server) mod responder_bind_tests {
    use super::*;
    use socket2::{Domain, Protocol, Socket, Type};

    /// The bundle-bind error path itself: a port another socket holds
    /// exclusively fails the bind, naming the address. Windows answers a
    /// `SO_REUSEADDR` bind on a held specific address with WSAEACCES, never
    /// WSAEADDRINUSE.
    #[test]
    fn a_held_port_fails_the_responder_bind() {
        let held = std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("hold a port");
        let port = held.local_addr().expect("held addr").port();
        match bind_udp_responders(port, vec![Ipv4Addr::LOCALHOST], &[]) {
            Err(epics_base_rs::error::CaError::Io(e)) => {
                let held = if cfg!(windows) {
                    std::io::ErrorKind::PermissionDenied
                } else {
                    std::io::ErrorKind::AddrInUse
                };
                assert_eq!(e.kind(), held, "{e}");
                assert!(
                    e.to_string().contains(&format!("127.0.0.1:{port}")),
                    "the error names the address: {e}"
                );
            }
            Err(e) => panic!("expected an I/O error, got {e}"),
            Ok(_) => panic!("a port held exclusively must not bind"),
        }
    }

    /// A leased number, so 127.0.0.1 is free on it, held on `ip` by a socket
    /// with no reuse option.
    fn held_on(ip: Ipv4Addr) -> (named_port::HeldPort, std::net::UdpSocket) {
        named_port::on_a_named_port_from(named_port::HeldPort::udp, |port| {
            std::net::UdpSocket::bind((ip, port))
                .map_err(|e| assert!(port_held(&e), "hold {ip}:{port}: {e}"))
                .ok()
        })
    }

    /// `tryBind` drops one held interface and `rsrv_init` serves on the rest
    /// (`caservertask.c:136`, `:630`, `:745-752`); only an empty set fails.
    #[test]
    fn a_held_interface_is_dropped_and_the_others_serve() {
        let lo2 = Ipv4Addr::new(127, 0, 0, 2);
        let (lease, _held) = held_on(lo2);
        let bound = bind_udp_responders(lease.port, vec![Ipv4Addr::LOCALHOST, lo2], &[])
            .expect("the free interface serves");
        assert_eq!(bound.port(), lease.port);
        assert_eq!(bound.responders.len(), 1);
    }

    /// A held broadcast-address socket drops the interface whole, as `tryBind`
    /// on `udpbcast` failing with EADDRINUSE does (`caservertask.c:703`).
    #[cfg(ca_udp_bcast)]
    #[test]
    fn a_held_broadcast_socket_drops_the_interface() {
        // 127.0.0.2 stands in for the broadcast address, which loopback has
        // none of; plain std sockets set no reuse option, so ours cannot
        // co-bind it. Darwin's lo0 holds only what CI aliases, .2 and .4.
        let (ip, bcast) = (Ipv4Addr::new(127, 0, 0, 4), Ipv4Addr::new(127, 0, 0, 2));
        let lookup = |i: Ipv4Addr| (i == ip).then_some(bcast);

        let (lease, _held) = held_on(bcast);
        let port = lease.port;
        let bound = bind_udp_responders_with(port, vec![Ipv4Addr::LOCALHOST, ip], &[], 0, &lookup)
            .expect("the other interface serves");
        assert_eq!(bound.interfaces(), [Ipv4Addr::LOCALHOST]);
        assert!(bind_udp_responders_with(port, vec![ip], &[], 0, &lookup).is_err());
    }

    /// A broadcast-socket bind error other than EADDRINUSE is `tryBind`'s
    /// print-and-suspend path (`caservertask.c:135-141`); here the start
    /// returns the error, and the line is C's.
    #[cfg(ca_udp_bcast)]
    #[test]
    fn a_broadcast_bind_error_other_than_addr_in_use_fails_the_start() {
        // 192.0.2.1 (TEST-NET-1) is no address of this host: EADDRNOTAVAIL.
        // The interface must bind, or its own EADDRNOTAVAIL passes this.
        let lookup = |_: Ipv4Addr| Some(Ipv4Addr::new(192, 0, 2, 1));
        match bind_udp_responders_with(0, vec![Ipv4Addr::new(127, 0, 0, 4)], &[], 0, &lookup) {
            Err(epics_base_rs::error::CaError::Io(e)) => {
                assert_eq!(e.kind(), std::io::ErrorKind::AddrNotAvailable, "{e}");
                // strerror alone, not the address-carrying chain.
                #[cfg(target_os = "linux")]
                assert_eq!(
                    try_bind_error_line("UDP Socket bcast", &e),
                    "CAS: UDP Socket bcast bind ERROR: Cannot assign requested address"
                );
            }
            Err(e) => panic!("expected EADDRNOTAVAIL, got {e}"),
            Ok(_) => panic!("an unbindable broadcast address must fail the start"),
        }
    }

    #[cfg(ca_udp_bcast)]
    #[test]
    fn an_interface_without_a_broadcast_address_is_warned_about_as_c_does() {
        let ip = Ipv4Addr::new(192, 0, 2, 1);
        assert_eq!(
            missing_broadcast_warning(ip, 5064, None).as_deref(),
            Some(
                "Warning: Can't find broadcast address of interface 192.0.2.1:5064\n         \
                 Name lookup may not work on this interface\n"
            )
        );
        assert_eq!(missing_broadcast_warning(ip, 5064, Some(ip)), None);
        assert_eq!(
            missing_broadcast_warning(Ipv4Addr::UNSPECIFIED, 5064, None),
            None,
            "a wildcard bind has no second socket (`:663`)"
        );
    }

    /// Boundary — port 0: on unix the number is the server's own, so a
    /// same-user socket that sets the fanout options before its bind, as a
    /// pvxs `Config::isolated()` server's does, can neither be handed it nor
    /// join it and split the SEARCHes sent there. Windows joins it, as rsrv
    /// does on every port (`caservertask.c:628`).
    #[test]
    fn a_chosen_responder_port_refuses_a_fanout_socket() {
        let (any, lo) = (Ipv4Addr::UNSPECIFIED, Ipv4Addr::LOCALHOST);
        for ip in [any, lo] {
            let bound = bind_udp_responders(0, vec![ip], &[]).expect("bind ephemeral");
            assert_ne!(bound.port(), 0, "an ephemeral bind reports its real port");

            let peer = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
            peer.set_reuse_address(true).expect("reuse addr");
            #[cfg(unix)]
            peer.set_reuse_port(true).expect("reuse port");
            let addr = std::net::SocketAddrV4::new(ip, bound.port());
            let joined = peer.bind(&addr.into());
            if cfg!(unix) {
                let err = joined.expect_err("a fanout socket joined a chosen number");
                assert_eq!(err.kind(), std::io::ErrorKind::AddrInUse, "{ip}");
            } else {
                joined
                    .unwrap_or_else(|e| panic!("{ip}: a fanout socket co-binds, as in rsrv: {e}"));
            }
        }
    }

    /// The companion C binds at 127.0.0.1 beside a loopback primary
    /// (`osdNetIfAddrs.c:41-52`) takes nothing the primary does not; on a
    /// chosen number it is left out rather than co-bound with the fanout
    /// options. A configured number keeps it, as C.
    #[cfg(ca_udp_bcast)]
    #[test]
    fn a_chosen_loopback_responder_binds_no_companion() {
        let lo = Ipv4Addr::LOCALHOST;
        let bound = bind_udp_responders(0, vec![lo], &[]).expect("bind ephemeral");
        assert!(bound.into_responders()[0].bcast.is_none());

        let held = named_port::HeldPort::udp();
        let bound = bind_udp_responders(held.port, vec![lo], &[]).expect("bind configured");
        assert!(bound.into_responders()[0].bcast.is_some());
    }

    /// An ephemeral responder's number is never one a same-user fanout socket
    /// already holds. With the reuse options set before `bind(0)`, Linux hands
    /// out such a number about one bind in fifteen against 2000 holders, and
    /// the stranger's `SO_REUSEPORT` group then takes every SEARCH from one
    /// client source port — a client that never connects.
    #[cfg(unix)]
    #[test]
    fn an_ephemeral_responder_never_takes_a_strangers_port() {
        let mut held = Vec::new();
        let mut theirs = std::collections::HashSet::new();
        for _ in 0..2000 {
            let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
            s.set_reuse_address(true).expect("reuse addr");
            s.set_reuse_port(true).expect("reuse port");
            s.bind(&std::net::SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0).into())
                .expect("stranger bind");
            theirs.insert(s.local_addr().unwrap().as_socket().unwrap().port());
            held.push(s);
        }
        for _ in 0..200 {
            let bound =
                bind_udp_responders(0, vec![Ipv4Addr::UNSPECIFIED], &[]).expect("bind ephemeral");
            assert!(
                !theirs.contains(&bound.port()),
                "the responder took {}, a stranger's port",
                bound.port()
            );
        }
    }

    /// The number an ephemeral set chose is ours on every interface: a fanout
    /// stranger holding it on a later one restarts the set on a fresh number
    /// instead of being joined. `bind(0)` on 127.0.0.1 ignores sockets on
    /// 127.0.0.4, so about one set in fifteen meets one of 2000 there.
    #[cfg(unix)]
    #[test]
    fn a_stranger_on_a_later_interface_restarts_an_ephemeral_set() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let later = Ipv4Addr::new(127, 0, 0, 4);
        let mut held = Vec::new();
        let mut theirs = std::collections::HashSet::new();
        for _ in 0..2000 {
            let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
            s.set_reuse_address(true).expect("reuse addr");
            s.set_reuse_port(true).expect("reuse port");
            s.bind(&std::net::SocketAddrV4::new(later, 0).into())
                .expect("stranger bind");
            theirs.insert(s.local_addr().unwrap().as_socket().unwrap().port());
            held.push(s);
        }
        let no_bcast = |_: Ipv4Addr| None;
        for _ in 0..200 {
            let bound =
                bind_udp_responders_with(0, vec![Ipv4Addr::LOCALHOST, later], &[], 0, &no_bcast)
                    .expect("bind ephemeral set");
            assert_eq!(bound.interfaces(), [Ipv4Addr::LOCALHOST, later]);
            assert!(
                !theirs.contains(&bound.port()),
                "the set joined a stranger on {later}:{}",
                bound.port()
            );
        }
        // Every restarted set released what it bound: on a stranger's number
        // the only sockets of this process are the strangers.
        #[cfg(target_os = "linux")]
        {
            use std::os::fd::AsRawFd;
            let link = |fd: i32| {
                std::fs::read_link(format!("/proc/self/fd/{fd}"))
                    .map(|l| l.to_string_lossy().into_owned())
                    .ok()
            };
            let strangers: std::collections::HashSet<String> =
                held.iter().filter_map(|s| link(s.as_raw_fd())).collect();
            let ours: std::collections::HashSet<String> = std::fs::read_dir("/proc/self/fd")
                .expect("list own fds")
                .filter_map(|e| std::fs::read_link(e.ok()?.path()).ok())
                .map(|l| l.to_string_lossy().into_owned())
                .collect();
            for port in &theirs {
                let left: Vec<_> = named_port::port_holders::udp_holders(*port)
                    .expect("sock_diag dump")
                    .into_iter()
                    .map(|h| h.fd_link())
                    .filter(|l| ours.contains(l) && !strangers.contains(l))
                    .collect();
                assert!(
                    left.is_empty(),
                    "a refused set still holds {port}: {left:?}"
                );
            }
        }
    }

    /// Boundary — an ephemeral set whose interfaces overlap (the same address,
    /// or either one the wildcard) co-binds its own number, as rsrv's
    /// flags-first binds do; only a stranger's socket restarts the set.
    #[test]
    fn an_ephemeral_set_co_binds_its_own_overlapping_sockets() {
        let (any, lo) = (Ipv4Addr::UNSPECIFIED, Ipv4Addr::LOCALHOST);
        for list in [vec![any, lo], vec![lo, any], vec![lo, lo], vec![any, any]] {
            let bound = bind_udp_responders(0, list.clone(), &[])
                .unwrap_or_else(|e| panic!("{list:?} failed to start: {e}"));
            assert_eq!(bound.interfaces(), list);
        }
    }

    /// A clean bind on 127.0.0.1 says nothing about 127.0.0.4, so a wildcard
    /// listed after it must not co-bind on that strength: a stranger holding
    /// 127.0.0.4 on the number would take every SEARCH sent there. The wildcard
    /// binds first and clean, which proves the number free on every address.
    #[cfg(unix)]
    #[test]
    fn a_wildcard_after_a_specific_interface_never_shares_a_strangers_port() {
        let stranger_ip = Ipv4Addr::new(127, 0, 0, 4);
        let mut held = Vec::new();
        let mut theirs = std::collections::HashSet::new();
        for _ in 0..2000 {
            let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
            s.set_reuse_address(true).expect("reuse addr");
            s.set_reuse_port(true).expect("reuse port");
            s.bind(&std::net::SocketAddrV4::new(stranger_ip, 0).into())
                .expect("stranger bind");
            theirs.insert(s.local_addr().unwrap().as_socket().unwrap().port());
            held.push(s);
        }
        let list = vec![Ipv4Addr::LOCALHOST, Ipv4Addr::UNSPECIFIED];
        for _ in 0..400 {
            let bound = bind_udp_responders(0, list.clone(), &[]).expect("bind ephemeral set");
            assert_eq!(bound.interfaces(), list);
            assert!(
                !theirs.contains(&bound.port()),
                "the wildcard shares {}, a stranger's port on {stranger_ip}",
                bound.port()
            );
        }
    }

    /// C reaches the watchdog for its UDP name-search thread through the same
    /// `casAttachThreadToClient` the TCP side uses (`cast_server.c:151`), so a
    /// `taskwdShow` on a C IOC lists `CAS-UDP` beside `CAS-TCP`. This port
    /// wired only the TCP caller and the name server ran unwatched.
    ///
    /// Asserted through `taskwd_show`'s own output, because that report is
    /// what an operator compares against C, and it is the thing that was
    /// missing a row.
    #[cfg(tokio_backend)]
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn the_udp_name_server_is_listed_by_the_task_watchdog() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        fn table() -> String {
            let out = std::cell::RefCell::new(String::new());
            epics_base_rs::runtime::taskwd::taskwd_show(1, &|line| {
                out.borrow_mut().push_str(line);
                out.borrow_mut().push('\n');
            });
            out.into_inner()
        }

        assert!(
            !table().contains("CAS-UDP"),
            "a name server was registered before this test started one"
        );

        let bound = bind_udp_responders(0, vec![Ipv4Addr::LOCALHOST], &[]).expect("bind ephemeral");
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a tokio test always has a reactor");
        let db = Arc::new(PvDatabase::new());
        let task = reactor.spawn({
            let reactor = reactor.clone();
            async move { run_udp_search_responder(&reactor, db, bound, 5064, Vec::new()).await }
        });

        let deadline =
            epics_libcom_rs::runtime::time::deadline_from_now(std::time::Duration::from_secs(10));
        while !table().contains("CAS-UDP") {
            assert!(
                std::time::Instant::now() < deadline,
                "the name server never reached the watchdog table:\n{}",
                table()
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }

        task.abort();
        let deadline =
            epics_libcom_rs::runtime::time::deadline_from_now(std::time::Duration::from_secs(10));
        while table().contains("CAS-UDP") {
            assert!(
                std::time::Instant::now() < deadline,
                "an aborted name server stayed registered:\n{}",
                table()
            );
            tokio::time::sleep(std::time::Duration::from_millis(10)).await;
        }
    }

    /// A client's search for `name`, of at most seven characters.
    pub(in crate::server) fn search_datagram(name: &str) -> Vec<u8> {
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let mut search = CaHeader::new(CA_PROTO_SEARCH);
        search.postsize = 8;
        search.count = CA_MINOR_VERSION;
        let mut dg = [version.to_bytes(), search.to_bytes()].concat();
        dg.extend_from_slice(name.as_bytes());
        dg.resize(2 * CaHeader::SIZE + 8, 0);
        dg
    }

    /// A SEARCH read off the broadcast socket is answered from the
    /// interface's own socket, as `cast_server` does (`cast_server.c:127`),
    /// whatever address the kernel would pick for the other: libca takes the
    /// server's address from the reply's source, both servers sending `~0U` in
    /// its address field (`udpiiu.cpp:714`). A lookup that answers late
    /// replies the same way.
    #[cfg(all(tokio_backend, ca_udp_bcast))]
    #[tokio::test]
    async fn a_broadcast_search_is_answered_from_the_interface_socket() {
        let db = Arc::new(PvDatabase::new());
        db.add_pv("LO", epics_base_rs::types::EpicsValue::Long(0))
            .await
            .expect("add_pv");
        let gateway = Arc::downgrade(&db);
        db.set_search_resolver(Arc::new(move |_name, _peer, _lookup| {
            let db = gateway.upgrade().expect("the server's database");
            Box::pin(async move {
                tokio::task::yield_now().await;
                db.add_pv("LATE", epics_base_rs::types::EpicsValue::Long(0))
                    .await
                    .is_ok()
            })
        }))
        .await;
        let (ip, bcast) = (Ipv4Addr::new(127, 0, 0, 4), Ipv4Addr::new(127, 0, 0, 2));
        let bound = bind_udp_responders_with(0, vec![ip], &[], 0, &|_| Some(bcast)).expect("bind");
        let (own, bcast_addr) = (
            SocketAddr::from((ip, bound.port())),
            SocketAddr::from((bcast, bound.port())),
        );
        let reactor = epics_base_rs::runtime::task::Reactor::current()
            .expect("a tokio test always has a reactor");
        let serving = reactor.spawn({
            let reactor = reactor.clone();
            async move { run_udp_search_responder(&reactor, db, bound, 5064, Vec::new()).await }
        });

        let client = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).await.unwrap();
        for name in ["LO", "LATE"] {
            client
                .send_to(&search_datagram(name), bcast_addr)
                .await
                .unwrap();
            let mut buf = [0u8; 1024];
            let (_, from) =
                tokio::time::timeout(fact_budget::FACT_BUDGET, client.recv_from(&mut buf))
                    .await
                    .expect("a reply")
                    .unwrap();
            assert_eq!(from, own, "{name}");
        }
        serving.abort();
    }

    /// The search of an interface that stops ends the call with its error,
    /// whichever interface it was.
    #[cfg(tokio_backend)]
    #[tokio::test]
    async fn a_responder_that_dies_ends_the_search_service() {
        for dying in [0, 1] {
            let db = Arc::new(PvDatabase::new());
            db.set_search_resolver(Arc::new(|_name, _peer, _lookup| {
                panic!("a broken resolver")
            }))
            .await;
            let responders: Vec<BoundResponder> = (0..2)
                .map(|_| BoundResponder {
                    bind_ip: Ipv4Addr::LOCALHOST,
                    socket: Arc::new(
                        std::net::UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind"),
                    ),
                    bcast: None,
                })
                .collect();
            let target = responders[dying].socket.local_addr().unwrap();
            let bound = BoundUdp {
                port: target.port(),
                responders,
            };
            let reactor = epics_base_rs::runtime::task::Reactor::current()
                .expect("a tokio test always has a reactor");
            let serving = run_udp_search_responder(&reactor, db, bound, 5064, Vec::new());

            let client = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).await.unwrap();
            client
                .send_to(&search_datagram("NONE"), target)
                .await
                .unwrap();
            tokio::time::timeout(fact_budget::FACT_BUDGET, serving)
                .await
                .unwrap_or_else(|_| panic!("interface {dying} died unnoticed"))
                .expect_err("its error");
        }
    }

    /// Boundary — a fixed port keeps the datagram-fanout reuse flags, so
    /// the well-known CA port can still be co-bound (multiple IOCs on one
    /// host must all receive a broadcast SEARCH).
    ///
    /// Runs on Windows too: libcom's fanout helper sets SO_REUSEADDR on
    /// every platform, so the co-bind must work there as well. This test
    /// is what pins that — it failed on Windows while
    /// `bind_responder_socket` was (wrongly) applying the TCP time-wait
    /// helper's Windows carve-out.
    #[test]
    fn fixed_responder_port_still_allows_datagram_fanout() {
        // A number held for the test, re-bound as a *fixed* port beside the
        // hold, so the test never guesses at a free one.
        let held = named_port::HeldPort::udp();
        let port = held.port;
        let bound =
            bind_udp_responders(port, vec![Ipv4Addr::LOCALHOST], &[]).expect("bind responders");
        assert_eq!(bound.port(), port);

        let peer = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).expect("socket");
        peer.set_reuse_address(true).expect("reuse addr");
        #[cfg(unix)]
        peer.set_reuse_port(true).expect("reuse port");
        let addr = std::net::SocketAddrV4::new(Ipv4Addr::LOCALHOST, port);
        assert!(
            peer.bind(&addr.into()).is_ok(),
            "a well-known CA port must stay co-bindable (caRepeater fanout)"
        );
    }
}
