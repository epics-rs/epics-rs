//! One rule for every test that has to NAME the port its subject binds.
//!
//! Most tests do not: the process that binds can ask the kernel for `0` and
//! report back what it got, and then no number was ever guessed. A few
//! cannot, and they are the ones this crate is for — the property under test
//! *is* that a named number is honoured (an st.cmd line, an
//! `EPICS_CAS_SERVER_PORT` boot assignment), or the child is C's `softIoc`,
//! which takes its port from the environment and says nothing about what it
//! bound.
//!
//! For those, a candidate port is a hint and never a reservation: the probe
//! that found it has closed its socket by the time the subject binds, so
//! between the two the number belongs to whoever asks the kernel next. Under
//! a parallel suite that happens often enough to turn a test red — measured
//! as a 0.055 s failure of a boot test while a second full-workspace run was
//! on the same box.
//!
//! # The rule
//!
//! *A test that must name a port treats "the subject did not get the port it
//! was told to use" as a retry with a fresh candidate, never as a failure.*
//!
//! The assertion the test is making is untouched by that: the boot line still
//! has to be honoured, the st.cmd line still has to bind. What changes is the
//! verdict on losing a race the test never meant to enter.
//!
//! # The dangerous half
//!
//! A retry is only safe when the evidence is specific to *somebody else owns
//! this number*. Retrying on a general failure — "the client could not
//! connect", "no value came back" — silently converts a real regression into
//! [`ATTEMPTS`] slow attempts and then a confusing panic, which is worse than
//! the flake it replaces. So [`on_a_named_port`]'s closure returns `None`
//! only on evidence naming the port, and every caller here names its own:
//!
//! * the asyn port object is absent after `drvAsynIPServerPortConfigure`,
//!   which the handler unregisters *only* on a failed bind;
//! * `realtime-ca-ioc` prints `cannot start the CA TCP server on port <p>:
//!   Address already in use` and exits 1;
//! * C `softIoc` prints `cas WARNING: Configured TCP port was unavailable.`
//!   and then `CAS: No TCP server started` (measured against R7.0.10 —
//!   `rsrv_init` reaches `cantProceed` and the process suspends rather than
//!   exiting, so "the child is gone" is *not* the discriminator there).
//!
//! Anything else the subject does is a failure and must reach the test as
//! one.
//!
//! [`verdict`] reads the two IOC consoles for that evidence.

#[cfg(target_os = "linux")]
pub mod port_holders;
pub mod verdict;

use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpListener};

use epics_libcom_rs::net::port_held;
use epics_libcom_rs::runtime::socket::{Readiness, poll_ready};
use socket2::{Domain, Socket, Type};

/// Build `shim/getsockname_einval.c` into `dir` and return the `.so`: under
/// `LD_PRELOAD` it fails `getsockname` with EINVAL on a listening socket, as
/// RTEMS does on the CA listener, so a host run reaches the console
/// [`verdict::LOCAL_ADDR_FAILED`] records. Panics when `cc` cannot build it.
pub fn getsockname_einval_shim(dir: &std::path::Path) -> std::path::PathBuf {
    let src = concat!(env!("CARGO_MANIFEST_DIR"), "/shim/getsockname_einval.c");
    let so = dir.join("getsockname_einval.so");
    let out = std::process::Command::new("cc")
        .args(["-shared", "-fPIC", "-o"])
        .arg(&so)
        .arg(src)
        .arg("-ldl")
        .output()
        .expect("run cc");
    assert!(
        out.status.success(),
        "cc could not build {src}:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    so
}

/// How many candidates a test may burn before the run is called broken.
///
/// A steal is a coincidence of timing; sixteen of them in a row is a box
/// where something is systematically taking the numbers, and reporting that
/// is more useful than trying forever.
pub const ATTEMPTS: usize = 16;

/// Run `attempt` on candidate ports until one of them survives to the bind,
/// never on the same number twice ([`Candidates`]).
///
/// `attempt` returns `Some(value)` when the subject came up on the number it
/// was given, and `None` **only** on evidence that this particular number was
/// taken by somebody else — see the crate docs. Panics with the whole
/// candidate list when [`ATTEMPTS`] have been lost, because at that point the
/// number is not the problem.
pub fn on_a_named_port<T>(attempt: impl FnMut(u16) -> Option<T>) -> T {
    on_a_named_port_from(free_for_tcp_and_udp, attempt)
}

/// [`on_a_named_port`] with the candidate drawn by `pick`, for a subject
/// that needs more of the number than the same value free on TCP and UDP
/// (see [`free_tcp_with_udp_successor`]).
pub fn on_a_named_port_from<T>(
    pick: impl FnMut() -> u16,
    mut attempt: impl FnMut(u16) -> Option<T>,
) -> T {
    let mut candidates = Candidates::new(pick);
    for port in candidates.by_ref() {
        if let Some(won) = attempt(port) {
            return won;
        }
    }
    candidates.exhausted()
}

/// How many times [`Candidates`] re-draws a number the search already tried
/// before it calls the pick broken.
const REPICKS: usize = 64;

/// The candidates of one search, each a number no earlier attempt of the
/// search was given. A probe closes its socket before it returns, so the
/// kernel can hand the same number back to the next probe; a repeat is
/// drawn again here rather than retried.
pub struct Candidates<P> {
    pick: P,
    tried: Vec<u16>,
}

impl<P: FnMut() -> u16> Candidates<P> {
    pub fn new(pick: P) -> Self {
        Self {
            pick,
            tried: Vec::with_capacity(ATTEMPTS),
        }
    }

    /// Panic with every candidate given out: the search lost them all.
    pub fn exhausted(&self) -> ! {
        panic!(
            "every one of {ATTEMPTS} candidate ports was taken before the subject \
             could bind it: {:?}. That is no longer a lost race — something \
             on this host is taking the numbers, or the subject is refusing every \
             port for a reason its retry evidence is misreporting as a steal.",
            self.tried
        );
    }
}

impl<P: FnMut() -> u16> Iterator for Candidates<P> {
    type Item = u16;

    /// The next untried candidate, `None` once [`ATTEMPTS`] have been given
    /// out. Panics when `pick` returns only tried numbers 64 times
    /// in a row.
    fn next(&mut self) -> Option<u16> {
        if self.tried.len() == ATTEMPTS {
            return None;
        }
        for _ in 0..REPICKS {
            let port = (self.pick)();
            if !self.tried.contains(&port) {
                self.tried.push(port);
                return Some(port);
            }
        }
        panic!(
            "the candidate source returned only already-tried ports {REPICKS} times \
             in a row; tried: {:?}",
            self.tried
        );
    }
}

/// A port number that was free for both TCP and UDP a moment ago.
///
/// Both, because a CA server binds its TCP listener and its UDP search
/// socket on the same number, so probing one leaves the other free to
/// collide. A hint, never a reservation — both probe sockets are closed
/// before this returns, and they must be, or the subject could not bind.
///
/// Probed on the wildcard: a subject binds every NIC, and a number free on
/// 127.0.0.1 can already be held on one of them.
pub fn free_for_tcp_and_udp() -> u16 {
    free_where(|port| {
        probe_bind(Type::STREAM, port).is_ok() && probe_bind(Type::DGRAM, port).is_ok()
    })
    .expect("no port was free for both TCP and UDP after 64 attempts")
}

/// A port number free on TCP whose successor is free on UDP: a PVA server
/// started with only `EPICS_PVAS_SERVER_PORT` searches on `port + 1`
/// whatever `EPICS_PVAS_BROADCAST_PORT` says. A hint, as
/// [`free_for_tcp_and_udp`] is.
pub fn free_tcp_with_udp_successor() -> u16 {
    free_where(|port| {
        port < u16::MAX
            && probe_bind(Type::STREAM, port).is_ok()
            && probe_bind(Type::DGRAM, port + 1).is_ok()
    })
    .expect("no TCP port with a free UDP successor after 64 attempts")
}

/// The first of 64 random numbers in the IANA dynamic range that `fits`.
///
/// Drawn, not taken from `bind(0)`: Windows hands ephemeral ports out in
/// sequence, so a `bind(0)` walk steps through a block that other tests'
/// sockets hold on the other protocol, and missed 64 times in a row under
/// the CI suite (run 39804498678).
fn free_where(fits: impl Fn(u16) -> bool) -> Option<u16> {
    (0..64).map(|_| draw_dynamic()).find(|&port| fits(port))
}

fn random() -> u64 {
    use std::hash::BuildHasher;
    std::collections::hash_map::RandomState::new().hash_one(())
}

/// A random number in the IANA dynamic range.
fn draw_dynamic() -> u16 {
    49152 + (random() % 16384) as u16
}

/// Whether another socket holds `port` on TCP now, or on Windows an excluded
/// port range covers it ([`port_held`]): the kernel's own answer, which is
/// the evidence a test needs before it calls a missing bind a lost race and
/// not a regression. On every interface, as [`udp_port_is_held`].
pub fn tcp_port_is_held(port: u16) -> bool {
    port_is_held(Type::STREAM, port)
}

/// [`tcp_port_is_held`] for UDP, on every interface as a PVA search socket
/// binds it.
pub fn udp_port_is_held(port: u16) -> bool {
    port_is_held(Type::DGRAM, port)
}

/// A wildcard bind of `port` that only another socket on the number, or on
/// Windows an excluded port range, refuses.
fn port_is_held(ty: Type, port: u16) -> bool {
    matches!(probe_bind(ty, port), Err(r) if port_held(&r.error))
}

/// The probe's wildcard bind; `Ok` is a number free on `ty`.
///
/// Linux: `SO_REUSEADDR` on TCP, as std's `TcpListener` sets it, so a port
/// left in TIME_WAIT reads free; Linux still refuses it beside a listener on
/// any address. Darwin and the BSDs: none, because there `SO_REUSEADDR` lets
/// a wildcard bind share the number with a socket on one address
/// (`in_pcbbind`). Windows: `SO_EXCLUSIVEADDRUSE`, because a plain Winsock
/// wildcard bind succeeds beside such a socket. Off Linux a port with
/// connections left in TIME_WAIT may therefore read held.
fn probe_bind(ty: Type, port: u16) -> Result<(), Refusal> {
    let sock = Socket::new(Domain::IPV4, ty, None).expect("open a probe socket");
    #[cfg(target_os = "linux")]
    if ty == Type::STREAM {
        sock.set_reuse_address(true)
            .expect("SO_REUSEADDR on the probe");
    }
    #[cfg(windows)]
    exclusive_address_use(&sock);
    bind_as(
        &sock,
        "probe",
        SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)),
    )
}

/// A port a test holds from first bind to last, for a subject that binds or
/// dials the number itself. Probed, released and rebound, the number is free
/// for any socket on the box in between — under load an outgoing connect's
/// source port — and the subject then falls back, fails, or reaches a
/// stranger. The hold never listens and is never handed out by a plain
/// `bind(0)` or by `connect()`; what else may bind beside it is the
/// constructor's choice, and [`HeldPort::tcp_for_wildcard`] on Windows holds
/// nothing.
pub struct HeldPort {
    /// The holds on the number, and any socket that keeps one in place (its
    /// peer).
    holds: Vec<Socket>,
    pub port: u16,
}

/// Darwin and the BSDs deliver to an unconnected hold what Linux keeps from
/// it: a SYN for the number to a bound socket that is not listening, which
/// drops it (`tcp_input`: `TCPS_CLOSED`) so a connect times out instead of
/// being refused, and UDP unicast to the oldest wildcard bind
/// (`in_pcblookup_hash` keeps the last match of a head-inserted chain).
/// Both lookups skip a connected socket.
const BSD_PCB_LOOKUP: bool = cfg!(all(unix, not(target_os = "linux")));

impl HeldPort {
    /// A TCP number for a listener under test, which binds beside the hold:
    /// on unix both sides set `SO_REUSEADDR` and the hold is not listening;
    /// on Windows a specific bind over an unoptioned wildcard succeeds. A
    /// connect while no subject listens is refused, as on a free number:
    /// Darwin and the BSDs would drop its SYN, so there the hold is
    /// connected to a loopback peer it keeps (`BSD_PCB_LOOKUP`). A listener
    /// on the wildcard takes [`HeldPort::tcp_for_wildcard`].
    pub fn tcp() -> Self {
        Self::tcp_on(0).expect("bind the TCP hold")
    }

    /// [`HeldPort::tcp`] for a listener on the wildcard. Windows holds
    /// nothing: the wildcard bind std's `TcpListener` and pvxs make there
    /// sets no option, so Winsock refuses it beside every socket on the
    /// number but one on a specific address, and a hold that admits it
    /// admits any stranger's plain bind. There the number is a candidate,
    /// and the caller takes losing it as a retry (the crate's rule).
    pub fn tcp_for_wildcard() -> Self {
        if cfg!(windows) {
            let port = free_where(|port| probe_bind(Type::STREAM, port).is_ok())
                .expect("no port was free for TCP after 64 attempts");
            return Self {
                holds: Vec::new(),
                port,
            };
        }
        Self::tcp()
    }

    /// [`HeldPort::tcp`] on `port` (0: the kernel's pick).
    fn tcp_on(port: u16) -> Result<Self, Refusal> {
        let hold = listener_socket();
        bind_as(
            &hold,
            "hold",
            SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)),
        )?;
        let held = Self::of(vec![hold]);
        Ok(if BSD_PCB_LOOKUP {
            held.connected()
        } else {
            held
        })
    }

    /// A number for C's CA server, which binds it on TCP and UDP and
    /// restarts on it: [`HeldPort::tcp`] and [`HeldPort::udp`] on one
    /// number. rsrv binds its listener beside them, with `SO_REUSEADDR` on
    /// unix and no option on Windows
    /// (`epicsSocketEnableAddressReuseDuringTimeWaitState`), and its UDP
    /// name server with the datagram fanout options
    /// (`epicsSocketEnableAddressUseForDatagramFanout`), both on its
    /// interface address, which a search sent there matches before the
    /// wildcard hold.
    ///
    /// The number is drawn and both holds bind it by name. A `bind(0)` pick
    /// is free only on its own protocol, and Windows hands out the next one
    /// beside it, inside the block the other protocol refused, an excluded
    /// port range (`WSAEACCES`) included.
    ///
    /// The number is first probed on both protocols as
    /// [`free_for_tcp_and_udp`] probes it, which a socket on any address
    /// refuses, on Windows a connection's local end too. Once the holds are
    /// bound, rsrv's two binds on 127.0.0.1 are made once beside them, so a
    /// socket that came in between redraws the number instead of failing
    /// the server. A refusal names its step, protocol, address and options.
    pub fn tcp_and_udp() -> Self {
        let mut refused = Vec::with_capacity(ATTEMPTS);
        for port in Candidates::new(drawn_number) {
            match Self::tcp_and_udp_on(port) {
                Ok(held) => return held,
                Err(r) if port_held(&r.error) => refused.push(r.to_string()),
                Err(r) => panic!("{r}"),
            }
        }
        panic!(
            "each of {ATTEMPTS} drawn numbers was refused:\n{}",
            refused.join("\n")
        );
    }

    fn tcp_and_udp_on(port: u16) -> Result<Self, Refusal> {
        probe_bind(Type::STREAM, port)?;
        probe_bind(Type::DGRAM, port)?;
        let udp = fanout_udp_on(port, fanout_options)?;
        if BSD_PCB_LOOKUP {
            connect_to_discard(&udp).map_err(Refusal::of(&udp, "hold", "connect", DISCARD))?;
        }
        let mut held = Self::tcp_on(port)?;
        held.holds.push(udp);
        let lo = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        let listener = listener_socket();
        bind_as(&listener, "rsrv's listener", lo)?;
        listener
            .listen(20)
            .map_err(Refusal::of(&listener, "rsrv's listener", "listen", lo))?;
        bind_as(&name_server_socket(), "rsrv's name server", lo)?;
        Ok(held)
    }

    /// A UDP number for a socket under test that sets the datagram fanout
    /// options (`SO_REUSEADDR`, and `SO_REUSEPORT` on unix). On the wildcard,
    /// so a plain bind on any address is refused, which would otherwise fail
    /// the subject's wildcard bind. Linux: `SO_REUSEADDR` alone, outside the
    /// subject's `SO_REUSEPORT` group, so unicast goes to the later-bound
    /// subject and none is hashed to the hold; on a number outside
    /// `ip_local_port_range`, which no `bind(0)` is handed. Darwin and the
    /// BSDs share a UDP address only when both sides set `SO_REUSEPORT`, and
    /// the hold is connected (`BSD_PCB_LOOKUP`); a plain bind on another
    /// address then binds there, and cannot fail the subject's: their
    /// `SO_REUSEADDR` bind looks only at unconnected sockets on its own
    /// address. Windows hands unicast to the older of two `SO_REUSEADDR`
    /// wildcard binds, and to a connected hold as the better match for its
    /// local address, so there the hold is only for a subject that is sent
    /// nothing.
    pub fn udp() -> Self {
        let held = Self::fanout_udp(fanout_options);
        if BSD_PCB_LOOKUP {
            connect_to_discard(&held.holds[0]).expect("connect the hold");
        }
        held
    }

    /// A UDP number for asyn's `udp&`, which sets `SO_REUSEPORT` alone
    /// before its bind (`SO_REUSEADDR` where the platform has no
    /// `SO_REUSEPORT`), so the hold has to be a member of that group. It is
    /// unconnected and so takes a share of the group's unicast: only for a
    /// test that binds the number and sends nothing to it. On Linux, on a
    /// number outside `ip_local_port_range`, which no `bind(0)` is handed.
    pub fn reuse_port_udp() -> Self {
        Self::fanout_udp(|hold| {
            #[cfg(unix)]
            hold.set_reuse_port(true)?;
            #[cfg(not(unix))]
            hold.set_reuse_address(true)?;
            Ok(())
        })
    }

    /// A UDP hold on the wildcard with the reuse options `share` sets.
    ///
    /// Linux hands a `bind(0)` that sets reuse options first a number held
    /// only by sockets that share with it (`udp_lib_lport_inuse`), and binds
    /// it into a same-user `SO_REUSEPORT` group there, which then takes a
    /// hashed share of the subject's unicast — whichever of the hold and the
    /// stranger bound first, and options set after a `bind(0)` still read as
    /// shared. So there the hold binds plain, by name, on a number outside
    /// `ip_local_port_range`, which no `bind(0)` on the host is handed, and
    /// only then takes the options: a plain bind first is refused by another
    /// hold on the number.
    fn fanout_udp(share: impl Fn(&Socket) -> std::io::Result<()>) -> Self {
        if !cfg!(target_os = "linux") {
            let hold = Socket::new(Domain::IPV4, Type::DGRAM, None).expect("open a UDP hold");
            share(&hold).expect("the reuse options on the hold");
            return Self::bind(hold);
        }
        for _ in 0..64 {
            let port = draw_outside_autobind_range();
            match fanout_udp_on(port, &share) {
                Ok(hold) => return Self::of(vec![hold]),
                Err(r) if port_held(&r.error) => {}
                Err(r) => panic!("{r}"),
            }
        }
        panic!("64 numbers drawn outside ip_local_port_range were all held");
    }

    /// A TCP number nothing answers on: a connect is refused, and no plain
    /// bind takes it (unix: the hold sets no reuse option; Windows:
    /// `SO_EXCLUSIVEADDRUSE`, which refuses every other bind). Darwin and
    /// the BSDs: connected to a loopback peer it keeps
    /// (`BSD_PCB_LOOKUP`), so there an `SO_REUSEADDR` bind, whose
    /// lookup sees only unconnected sockets, is not refused.
    pub fn closed_tcp() -> Self {
        let held = Self::closed(Type::STREAM);
        if BSD_PCB_LOOKUP {
            held.connected()
        } else {
            held
        }
    }

    /// [`HeldPort::closed_tcp`] for UDP: a datagram sent to it is absorbed
    /// and never answered, and no other socket binds it on loopback or the
    /// wildcard. Darwin and the BSDs: an `SO_REUSEADDR` bind there conflicts
    /// only with a socket on its own address, so the hold is a plain socket
    /// on loopback and, beside it, one on the wildcard with `SO_REUSEADDR`
    /// alone, which refuses every bind short of both sides setting
    /// `SO_REUSEPORT`.
    pub fn closed_udp() -> Self {
        if !BSD_PCB_LOOKUP {
            return Self::closed(Type::DGRAM);
        }
        let lo = Socket::new(Domain::IPV4, Type::DGRAM, None).expect("open a closed hold");
        let mut held = Self::bind_on(lo, Ipv4Addr::LOCALHOST);
        let any = Socket::new(Domain::IPV4, Type::DGRAM, None).expect("open a closed hold");
        any.set_reuse_address(true)
            .expect("SO_REUSEADDR on the hold");
        any.bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, held.port)).into())
            .expect("bind the wildcard hold");
        held.holds.push(any);
        held
    }

    /// A TCP number on loopback that a connect to stays in progress for 2 s
    /// or more, so a shorter deadline of the connector's own is what ends
    /// it. Linux: a `listen(0)` hold whose one queued connection fills the
    /// accept queue, which drops every later SYN (`tcp_conn_request`).
    /// Darwin and the BSDs: the closed hold left unconnected, which drops
    /// the SYN (`BSD_PCB_LOOKUP`). Windows: the closed hold, refused only
    /// after the connector has retried its SYN for 2 s (2.00-2.05 s on
    /// windows-latest and windows-11-arm).
    pub fn unanswered_tcp() -> Self {
        Self::of(unanswered_on(Ipv4Addr::LOCALHOST.into(), 0).expect("open an unanswered hold"))
    }

    /// [`HeldPort::unanswered_tcp`] on `::1` as well, one number for both,
    /// so each address of a dual-stack `localhost` leaves a connect in
    /// progress.
    pub fn unanswered_tcp_dual_stack() -> Self {
        for _ in 0..ATTEMPTS {
            let mut held = Self::unanswered_tcp();
            match unanswered_on(Ipv6Addr::LOCALHOST.into(), held.port) {
                Ok(v6) => {
                    held.holds.extend(v6);
                    return held;
                }
                Err(e) if port_held(&e) => {}
                Err(e) => panic!("open the IPv6 unanswered hold: {e}"),
            }
        }
        panic!("the number of each of {ATTEMPTS} unanswered holds was taken on IPv6");
    }

    fn closed(ty: Type) -> Self {
        let hold = Socket::new(Domain::IPV4, ty, None).expect("open a closed hold");
        #[cfg(windows)]
        exclusive_address_use(&hold);
        Self::bind(hold)
    }

    fn bind(hold: Socket) -> Self {
        Self::bind_on(hold, Ipv4Addr::UNSPECIFIED)
    }

    fn bind_on(hold: Socket, ip: Ipv4Addr) -> Self {
        let at = SocketAddr::from((ip, 0));
        hold.bind(&at.into()).expect("bind the hold");
        Self::of(vec![hold])
    }

    /// The holds, the first of them bound to the number.
    fn of(holds: Vec<Socket>) -> Self {
        let port = holds[0]
            .local_addr()
            .expect("read the held port")
            .as_socket()
            .expect("an inet address")
            .port();
        Self { holds, port }
    }

    /// The TCP hold connected to a loopback peer, which is kept beside it.
    fn connected(mut self) -> Self {
        let peer = TcpListener::bind("127.0.0.1:0").expect("bind the hold's peer");
        let at = peer.local_addr().expect("read the peer's port");
        self.holds[0].connect(&at.into()).expect("connect the hold");
        let (accepted, _) = peer.accept().expect("accept the hold");
        self.holds.push(accepted.into());
        self
    }
}

/// The sockets of [`HeldPort::unanswered_tcp`] on `lo`'s family, on `port`
/// (0: the kernel's pick). Off Linux the closed hold is on the family's
/// wildcard, as [`HeldPort::closed`] binds it.
fn unanswered_on(lo: IpAddr, port: u16) -> std::io::Result<Vec<Socket>> {
    let domain = Domain::for_address(SocketAddr::new(lo, port));
    let hold = Socket::new(domain, Type::STREAM, None)?;
    if lo.is_ipv6() {
        hold.set_only_v6(true)?;
    }
    if !cfg!(target_os = "linux") {
        #[cfg(windows)]
        exclusive_address_use(&hold);
        let any: IpAddr = match lo {
            IpAddr::V4(_) => Ipv4Addr::UNSPECIFIED.into(),
            IpAddr::V6(_) => Ipv6Addr::UNSPECIFIED.into(),
        };
        hold.bind(&SocketAddr::new(any, port).into())?;
        return Ok(vec![hold]);
    }
    hold.bind(&SocketAddr::new(lo, port).into())?;
    hold.listen(0)?;
    let filler = Socket::new(domain, Type::STREAM, None)?;
    filler.connect(&hold.local_addr()?)?;
    // The queue is full once the listener has the filler, which can be
    // after the filler's connect returns.
    let queued = poll_ready(
        &hold,
        Readiness::Readable,
        Some(std::time::Duration::from_secs(10)),
    )?;
    assert!(queued, "the filler never reached the accept queue");
    Ok(vec![hold, filler])
}

/// The number of a hold of more than one socket, which each socket binds by
/// name: no protocol's `bind(0)` pick. On Linux outside
/// `ip_local_port_range`, as [`HeldPort::udp`]'s.
fn drawn_number() -> u16 {
    if cfg!(target_os = "linux") {
        draw_outside_autobind_range()
    } else {
        draw_dynamic()
    }
}

/// A TCP socket with a listener's options: `SO_REUSEADDR` on unix, as
/// std's `TcpListener` and rsrv set it; none on Windows, where both set none
/// (`epicsSocketEnableAddressReuseDuringTimeWaitState` is empty there).
fn listener_socket() -> Socket {
    let sock = Socket::new(Domain::IPV4, Type::STREAM, None).expect("open a TCP socket");
    #[cfg(unix)]
    sock.set_reuse_address(true)
        .expect("SO_REUSEADDR on a listener");
    sock
}

/// A UDP socket with rsrv's name-server options
/// (`epicsSocketEnableAddressUseForDatagramFanout`): `SO_REUSEPORT` where
/// the platform has it, and `SO_REUSEADDR`.
fn name_server_socket() -> Socket {
    let sock = Socket::new(Domain::IPV4, Type::DGRAM, None).expect("open a UDP socket");
    #[cfg(unix)]
    sock.set_reuse_port(true)
        .expect("SO_REUSEPORT on a name server");
    sock.set_reuse_address(true)
        .expect("SO_REUSEADDR on a name server");
    sock
}

/// [`HeldPort::udp`]'s reuse options: `SO_REUSEADDR`, and `SO_REUSEPORT` on
/// Darwin and the BSDs.
fn fanout_options(hold: &Socket) -> std::io::Result<()> {
    hold.set_reuse_address(true)?;
    #[cfg(all(unix, not(target_os = "linux")))]
    hold.set_reuse_port(true)?;
    Ok(())
}

/// The discard port: a peer nothing sends from.
const DISCARD: SocketAddr = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), 9);

fn connect_to_discard(hold: &Socket) -> std::io::Result<()> {
    hold.connect(&DISCARD.into())
}

/// A UDP hold on `port` on the IPv4 wildcard with the options `share` sets.
/// Unix reads a holder's options at the next bind, so the hold binds plain,
/// refused by any socket already there, and then takes them (FreeBSD
/// `in_pcbbind_setup`). Winsock reads them at the binder's own bind and
/// refuses an `SO_REUSEADDR` bind beside a plain socket on the wildcard
/// (`WSAEACCES`, even for the same user), so there the hold takes them
/// first and admits a stranger that set them too: the caller probes the
/// number before ([`probe_bind`]).
fn fanout_udp_on(
    port: u16,
    share: impl Fn(&Socket) -> std::io::Result<()>,
) -> Result<Socket, Refusal> {
    let at = SocketAddr::from((Ipv4Addr::UNSPECIFIED, port));
    let hold = Socket::new(Domain::IPV4, Type::DGRAM, None).expect("open a UDP hold");
    let share = || share(&hold).expect("the reuse options on the hold");
    if cfg!(windows) {
        share();
        bind_as(&hold, "hold", at)?;
    } else {
        bind_as(&hold, "hold", at)?;
        share();
    }
    Ok(hold)
}

/// A step of a hold the kernel refused: the step, and the socket's
/// protocol, address and reuse options as the kernel reports them.
#[derive(Debug)]
struct Refusal {
    step: String,
    error: std::io::Error,
}

impl Refusal {
    fn of<'a>(
        sock: &'a Socket,
        role: &'a str,
        op: &'a str,
        at: SocketAddr,
    ) -> impl FnOnce(std::io::Error) -> Self + 'a {
        move |error| Self {
            step: format!(
                "{role}: {} {op} on {at} with {}",
                if sock.r#type().expect("read the socket type") == Type::STREAM {
                    "TCP"
                } else {
                    "UDP"
                },
                reuse_options(sock)
            ),
            error,
        }
    }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.step, self.error)
    }
}

fn bind_as(sock: &Socket, role: &str, at: SocketAddr) -> Result<(), Refusal> {
    sock.bind(&at.into())
        .map_err(Refusal::of(sock, role, "bind", at))
}

/// The reuse options set on `sock`.
fn reuse_options(sock: &Socket) -> String {
    let mut set = Vec::new();
    if sock.reuse_address().expect("read SO_REUSEADDR") {
        set.push("SO_REUSEADDR");
    }
    #[cfg(unix)]
    if sock.reuse_port().expect("read SO_REUSEPORT") {
        set.push("SO_REUSEPORT");
    }
    #[cfg(windows)]
    if exclusive_address_use_is_set(sock) {
        set.push("SO_EXCLUSIVEADDRUSE");
    }
    if set.is_empty() {
        "no reuse option".to_owned()
    } else {
        set.join("+")
    }
}

/// A random number in the IANA dynamic range outside Linux's
/// `ip_local_port_range`, which no `bind(0)` on the host is handed.
fn draw_outside_autobind_range() -> u16 {
    const RANGE: &str = "/proc/sys/net/ipv4/ip_local_port_range";
    let text = std::fs::read_to_string(RANGE).unwrap_or_else(|e| panic!("read {RANGE}: {e}"));
    let [lo, hi]: [u16; 2] = text
        .split_whitespace()
        .map(|n| n.parse().unwrap_or_else(|e| panic!("{RANGE}: {n:?}: {e}")))
        .collect::<Vec<_>>()
        .try_into()
        .unwrap_or_else(|v| panic!("{RANGE}: {v:?}"));
    let outside: Vec<u16> = (49152..=u16::MAX)
        .filter(|p| !(lo..=hi).contains(p))
        .collect();
    assert!(
        !outside.is_empty(),
        "{RANGE} is {lo}-{hi}: a bind(0) can be handed every number in 49152-65535"
    );
    outside[(random() % outside.len() as u64) as usize]
}

#[cfg(windows)]
fn exclusive_address_use(sock: &Socket) {
    use std::os::windows::io::AsRawSocket;
    use windows_sys::Win32::Networking::WinSock::{SO_EXCLUSIVEADDRUSE, SOL_SOCKET, setsockopt};
    let on: i32 = 1;
    // SAFETY: a live socket handle, and `on` outlives the call.
    let rc = unsafe {
        setsockopt(
            sock.as_raw_socket() as _,
            SOL_SOCKET,
            SO_EXCLUSIVEADDRUSE,
            (&on as *const i32).cast(),
            size_of::<i32>() as i32,
        )
    };
    assert_eq!(
        rc,
        0,
        "SO_EXCLUSIVEADDRUSE on the probe: {}",
        std::io::Error::last_os_error()
    );
}

#[cfg(windows)]
fn exclusive_address_use_is_set(sock: &Socket) -> bool {
    use std::os::windows::io::AsRawSocket;
    use windows_sys::Win32::Networking::WinSock::{SO_EXCLUSIVEADDRUSE, SOL_SOCKET, getsockopt};
    let mut on: i32 = 0;
    let mut len = size_of::<i32>() as i32;
    // SAFETY: a live socket handle, and `on` and `len` outlive the call.
    let rc = unsafe {
        getsockopt(
            sock.as_raw_socket() as _,
            SOL_SOCKET,
            SO_EXCLUSIVEADDRUSE,
            (&mut on as *mut i32).cast(),
            &mut len,
        )
    };
    assert_eq!(
        rc,
        0,
        "read SO_EXCLUSIVEADDRUSE: {}",
        std::io::Error::last_os_error()
    );
    on != 0
}

/// Carries [`rerun_holding_ports`]' numbers from the parent to the child.
const HELD: &str = "NAMED_PORT_HELD";

/// Reruns the calling test in a process of its own, as
/// [`own_process::rerun_holding`] does, on a port of each kind `holds` names:
/// the parent makes them and keeps them until the child is done, and the
/// child starts with `vars` of their numbers in its environment, so nothing
/// in it sets a variable once its subject runs. Returns the numbers in the
/// child, and `None` in the parent once the child passed.
#[must_use = "the test returns on None: its body already ran in the child"]
pub fn rerun_holding_ports<const N: usize>(
    holds: [fn() -> HeldPort; N],
    vars: impl FnOnce([u16; N]) -> Vec<(&'static str, String)>,
) -> Option<[u16; N]> {
    let in_parent = own_process::rerun_holding(|| {
        let held = holds.map(|hold| hold());
        let ports = held.each_ref().map(|held| held.port);
        let mut vars = vars(ports);
        vars.push((HELD, ports.map(|port| port.to_string()).join(" ")));
        (held, vars)
    });
    if in_parent {
        return None;
    }
    let held = std::env::var(HELD).expect("a child rerun_holding_ports started");
    let ports: Vec<u16> = held
        .split_whitespace()
        .map(|port| port.parse().expect("a held number"))
        .collect();
    Some(ports.try_into().expect("one number per hold"))
}

/// A UDP socket on `ip:port` that shares the number with a [`HeldPort::udp`]
/// hold, as a fanout subject does: the hold's reuse options, then the bind.
/// Unicast to `ip:port` reaches it, not the hold on the wildcard.
pub fn bind_udp_beside(ip: Ipv4Addr, port: u16) -> std::io::Result<std::net::UdpSocket> {
    let sock = Socket::new(Domain::IPV4, Type::DGRAM, None)?;
    fanout_options(&sock)?;
    sock.bind(&SocketAddr::from((ip, port)).into())?;
    Ok(sock.into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::UdpSocket;

    /// UDP held on the numbers Windows' sequential `bind(0)` hands TCP next
    /// does not starve the pick, as it did run 39804498678. A number a
    /// parallel test holds is as much the block as one this test holds.
    #[cfg(windows)]
    #[test]
    fn a_udp_block_on_the_next_tcp_numbers_does_not_starve_the_pick() {
        let next = TcpListener::bind("0.0.0.0:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port()
            + 1;
        let _block: Vec<UdpSocket> = (next..next.saturating_add(256))
            .filter_map(|p| match UdpSocket::bind(("0.0.0.0", p)) {
                Ok(s) => Some(s),
                Err(e) => {
                    assert!(port_held(&e), "UDP {p} refused but not held: {e}");
                    None
                }
            })
            .collect();
        free_for_tcp_and_udp();
    }

    /// TCP held on the numbers Windows' UDP `bind(0)` hands out next, as an
    /// excluded port range refuses them, does not starve the TCP and UDP
    /// hold.
    #[cfg(windows)]
    #[test]
    fn a_tcp_block_on_the_next_udp_numbers_does_not_starve_a_tcp_and_udp_hold() {
        let next = UdpSocket::bind("0.0.0.0:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port()
            .saturating_add(1);
        let _block: Vec<Socket> = (next..next.saturating_add(256))
            .filter_map(|p| match plain_bind(Type::STREAM, [0, 0, 0, 0], p) {
                Ok(s) => Some(s),
                Err(e) => {
                    assert!(port_held(&e), "TCP {p} refused but not held: {e}");
                    None
                }
            })
            .collect();
        HeldPort::tcp_and_udp();
    }

    /// The held/free boundary: a bound socket reads held, the number it
    /// leaves behind reads free. A released number any socket may take, so
    /// one that reads held is drawn again; a probe that reads every
    /// released number held fails after [`ATTEMPTS`].
    #[test]
    fn a_bound_port_reads_held_and_a_released_one_free() {
        on_a_named_port(|port| {
            let bound = |e: std::io::Error| {
                assert!(port_held(&e), "{port} refused but not held: {e}");
            };
            let tcp = TcpListener::bind(("127.0.0.1", port)).map_err(bound).ok()?;
            let udp = UdpSocket::bind(("0.0.0.0", port)).map_err(bound).ok()?;
            assert!(tcp_port_is_held(port) && udp_port_is_held(port));
            drop((tcp, udp));
            (!tcp_port_is_held(port) && !udp_port_is_held(port)).then_some(())
        });
    }

    fn plain_bind(ty: Type, ip: [u8; 4], port: u16) -> std::io::Result<Socket> {
        let s = Socket::new(Domain::IPV4, ty, None).unwrap();
        s.bind(&SocketAddr::from((ip, port)).into()).map(|()| s)
    }

    /// A dialer is refused on the TCP hold as on a free number, before the
    /// subject listens and after it is gone, and reaches the subject between.
    #[test]
    fn a_tcp_hold_refuses_a_connect_while_no_subject_listens() {
        let held = HeldPort::tcp();
        let at = SocketAddr::from(([127, 0, 0, 1], held.port));
        // Bounded: a dropped SYN would leave the connect in progress.
        let dial = || std::net::TcpStream::connect_timeout(&at, std::time::Duration::from_secs(10));
        let refused = || dial().unwrap_err().kind();
        assert_eq!(refused(), std::io::ErrorKind::ConnectionRefused);
        let subject = TcpListener::bind(at).unwrap();
        dial().unwrap();
        drop(subject);
        assert_eq!(refused(), std::io::ErrorKind::ConnectionRefused);
    }

    /// A wildcard listener with std's options binds beside its hold, and a
    /// dial on loopback reaches it.
    #[test]
    fn a_wildcard_listener_binds_beside_its_hold() {
        let held = HeldPort::tcp_for_wildcard();
        let listener = TcpListener::bind((Ipv4Addr::UNSPECIFIED, held.port)).unwrap();
        std::net::TcpStream::connect((Ipv4Addr::LOCALHOST, held.port)).unwrap();
        listener.accept().unwrap();
    }

    /// The hold keeps a plain bind off the number and lets the subject's on.
    #[test]
    fn a_held_port_refuses_a_plain_bind_and_takes_the_subjects() {
        let tcp = HeldPort::tcp();
        assert!(plain_bind(Type::STREAM, [0, 0, 0, 0], tcp.port).is_err());
        let listener = TcpListener::bind(("127.0.0.1", tcp.port)).unwrap();
        assert_eq!(listener.local_addr().unwrap().port(), tcp.port);

        let udp = HeldPort::udp();
        assert!(plain_bind(Type::DGRAM, [0, 0, 0, 0], udp.port).is_err());
        let search = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
        search.set_reuse_address(true).unwrap();
        #[cfg(unix)]
        search.set_reuse_port(true).unwrap();
        search
            .bind(&SocketAddr::from(([0, 0, 0, 0], udp.port)).into())
            .unwrap();
    }

    /// A plain bind on another loopback address cannot fail the subject's
    /// wildcard fanout bind: Linux would, so the hold refuses it there.
    #[test]
    fn a_plain_bind_on_another_address_leaves_the_subject_its_bind() {
        let held = HeldPort::udp();
        let stranger = plain_bind(Type::DGRAM, [127, 0, 0, 2], held.port);
        if cfg!(target_os = "linux") {
            assert!(stranger.is_err());
        }
        let subject = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
        subject.set_reuse_address(true).unwrap();
        #[cfg(unix)]
        subject.set_reuse_port(true).unwrap();
        subject
            .bind(&SocketAddr::from(([0, 0, 0, 0], held.port)).into())
            .unwrap();
    }

    /// Every datagram to the number reaches the subject's fanout socket, none
    /// the hold: one client socket per datagram, so each is hashed afresh.
    /// Windows gives the first to the hold ([`HeldPort::udp`]).
    #[test]
    fn a_udp_hold_takes_none_of_the_subjects_unicast() {
        let held = HeldPort::udp();
        let subject = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
        subject.set_reuse_address(true).unwrap();
        #[cfg(unix)]
        subject.set_reuse_port(true).unwrap();
        subject
            .bind(&SocketAddr::from(([0, 0, 0, 0], held.port)).into())
            .unwrap();
        let subject = UdpSocket::from(subject);
        let wait = if cfg!(windows) {
            // absence-window: Windows hands the datagram to the hold, and the
            // subject's read proves it got none.
            std::time::Duration::from_secs(2)
        } else {
            fact_budget::FACT_BUDGET
        };
        subject.set_read_timeout(Some(wait)).unwrap();
        for _ in 0..if cfg!(windows) { 1 } else { 64 } {
            UdpSocket::bind("127.0.0.1:0")
                .unwrap()
                .send_to(b"x", ("127.0.0.1", held.port))
                .unwrap();
            let got = subject.recv(&mut [0; 1]);
            assert_eq!(got.is_ok(), !cfg!(windows), "{got:?}");
        }
    }

    /// A fanout `bind(0)` elsewhere on the host is never handed a UDP hold's
    /// number, where it would join the subject's `SO_REUSEPORT` group and
    /// take a hashed share of its unicast. `IP_LOCAL_PORT_RANGE` (Linux 6.3)
    /// steers the stranger's draw at the number.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_fanout_bind_0_is_never_handed_a_udp_holds_number() {
        use std::os::fd::AsRawFd;
        /// `include/uapi/linux/in.h`; the libc crate lacks it.
        const IP_LOCAL_PORT_RANGE: libc::c_int = 51;
        for held in [HeldPort::udp(), HeldPort::reuse_port_udp()] {
            let stranger = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
            stranger.set_reuse_address(true).unwrap();
            stranger.set_reuse_port(true).unwrap();
            let only_the_held = u32::from(held.port) * 0x1_0001;
            // SAFETY: a live socket, and the value outlives the call.
            let rc = unsafe {
                libc::setsockopt(
                    stranger.as_raw_fd(),
                    libc::IPPROTO_IP,
                    IP_LOCAL_PORT_RANGE,
                    (&only_the_held as *const u32).cast(),
                    size_of::<u32>() as libc::socklen_t,
                )
            };
            assert_eq!(rc, 0, "{}", std::io::Error::last_os_error());
            stranger
                .bind(&SocketAddr::from(([0, 0, 0, 0], 0)).into())
                .unwrap();
            let got = stranger.local_addr().unwrap().as_socket().unwrap().port();
            assert_ne!(
                got, held.port,
                "a stranger's bind(0) took the hold's number"
            );
        }
    }

    /// The `udp&` hold lets a second `SO_REUSEPORT`-only bind on, and still
    /// refuses a plain one.
    #[test]
    fn a_reuse_port_hold_takes_a_reuse_port_bind_only() {
        let held = HeldPort::reuse_port_udp();
        let member = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
        #[cfg(unix)]
        member.set_reuse_port(true).unwrap();
        #[cfg(not(unix))]
        member.set_reuse_address(true).unwrap();
        member
            .bind(&SocketAddr::from(([127, 0, 0, 1], held.port)).into())
            .unwrap();
        assert!(plain_bind(Type::DGRAM, [0, 0, 0, 0], held.port).is_err());
    }

    /// A CA server binds both its sockets beside the hold each time it
    /// starts on the number and is reached there, and while none runs a
    /// plain bind takes the number on neither protocol.
    #[test]
    fn a_tcp_and_udp_hold_keeps_the_number_across_a_ca_server_restart() {
        let held = HeldPort::tcp_and_udp();
        let at = SocketAddr::from(([127, 0, 0, 1], held.port));
        for _ in 0..2 {
            for ty in [Type::STREAM, Type::DGRAM] {
                assert!(plain_bind(ty, [0, 0, 0, 0], held.port).is_err(), "{ty:?}");
            }
            // As caservertask.c binds them on EPICS_CAS_INTF_ADDR_LIST.
            let listener = Socket::new(Domain::IPV4, Type::STREAM, None).unwrap();
            #[cfg(unix)]
            listener.set_reuse_address(true).unwrap();
            listener.bind(&at.into()).unwrap();
            listener.listen(20).unwrap();
            let search = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
            #[cfg(unix)]
            search.set_reuse_port(true).unwrap();
            search.set_reuse_address(true).unwrap();
            search.bind(&at.into()).unwrap();

            std::net::TcpStream::connect(at).unwrap();
            let search = UdpSocket::from(search);
            search
                .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                .unwrap();
            UdpSocket::bind("127.0.0.1:0")
                .unwrap()
                .send_to(b"x", at)
                .unwrap();
            search.recv(&mut [0; 1]).unwrap();
        }
    }

    /// A connection whose local end is 127.0.0.1 and the number either
    /// refuses the TCP and UDP hold or leaves the server's listener its
    /// start there. Unix: the connection sets `SO_REUSEADDR`, so the
    /// wildcard hold binds beside it as Winsock's does beside a plain one.
    #[test]
    fn a_connection_on_the_servers_address_never_fails_its_listener() {
        let peer = TcpListener::bind("127.0.0.1:0").unwrap();
        let conn = Socket::new(Domain::IPV4, Type::STREAM, None).unwrap();
        #[cfg(unix)]
        conn.set_reuse_address(true).unwrap();
        let port = Candidates::new(drawn_number)
            .find(|&p| {
                conn.bind(&SocketAddr::from(([127, 0, 0, 1], p)).into())
                    .is_ok()
            })
            .expect("a number for the connection");
        conn.connect(&peer.local_addr().unwrap().into()).unwrap();
        match HeldPort::tcp_and_udp_on(port) {
            Ok(_held) => {
                let server = listener_socket();
                server
                    .bind(&SocketAddr::from(([127, 0, 0, 1], port)).into())
                    .unwrap();
                server.listen(20).unwrap();
            }
            Err(r) => assert!(port_held(&r.error), "{r}"),
        }
    }

    /// A refused step names itself: the probe, TCP, the wildcard address
    /// with the number, and the options it carried.
    #[test]
    fn a_refusal_names_the_step_that_was_refused() {
        let held = HeldPort::closed_tcp();
        let refused = HeldPort::tcp_and_udp_on(held.port)
            .err()
            .expect("a closed TCP hold refuses the probe");
        let named = format!("probe: TCP bind on 0.0.0.0:{} with ", held.port);
        assert!(refused.to_string().starts_with(&named), "{refused}");
    }

    /// A closed hold refuses a connect and every plain bind; a listener's
    /// `SO_REUSEADDR` one too, except beside Darwin's connected hold.
    #[test]
    fn a_closed_hold_answers_nothing_and_shares_with_nobody() {
        let tcp = HeldPort::closed_tcp();
        let refused = std::net::TcpStream::connect(("127.0.0.1", tcp.port)).unwrap_err();
        assert_eq!(refused.kind(), std::io::ErrorKind::ConnectionRefused);
        assert_eq!(
            TcpListener::bind(("127.0.0.1", tcp.port)).is_err(),
            !BSD_PCB_LOOKUP
        );
        assert!(plain_bind(Type::STREAM, [0, 0, 0, 0], tcp.port).is_err());
        assert!(plain_bind(Type::STREAM, [127, 0, 0, 1], tcp.port).is_err());

        let udp = HeldPort::closed_udp();
        assert!(UdpSocket::bind(("127.0.0.1", udp.port)).is_err());
        for ip in [[127, 0, 0, 1], [0, 0, 0, 0]] {
            let fanout = Socket::new(Domain::IPV4, Type::DGRAM, None).unwrap();
            fanout.set_reuse_address(true).unwrap();
            #[cfg(unix)]
            fanout.set_reuse_port(true).unwrap();
            assert!(
                fanout
                    .bind(&SocketAddr::from((ip, udp.port)).into())
                    .is_err(),
                "{ip:?}"
            );
        }
    }

    /// A connect to the unanswered hold is still in progress at its own
    /// deadline, a second one too, on either loopback of the dual-stack one.
    #[test]
    fn an_unanswered_hold_leaves_a_connect_in_progress() {
        let held = HeldPort::unanswered_tcp_dual_stack();
        for lo in [
            IpAddr::from(Ipv4Addr::LOCALHOST),
            Ipv6Addr::LOCALHOST.into(),
        ] {
            let at = SocketAddr::new(lo, held.port);
            for _ in 0..2 {
                let e = std::net::TcpStream::connect_timeout(
                    &at,
                    std::time::Duration::from_millis(300),
                )
                .unwrap_err();
                assert_eq!(e.kind(), std::io::ErrorKind::TimedOut, "{at}: {e}");
            }
        }
    }

    /// The winning attempt's value comes back, and no further candidate is
    /// burned after it.
    #[test]
    fn a_win_ends_the_search() {
        let mut seen = Vec::new();
        let port = on_a_named_port(|p| {
            seen.push(p);
            (seen.len() == 2).then_some(p)
        });
        assert_eq!(seen.len(), 2, "the search stops at the first win");
        assert_eq!(port, seen[1]);
    }

    /// Every candidate is a fresh number, so a retry is not a retry of the
    /// same losing bet.
    #[test]
    fn each_attempt_gets_its_own_candidate() {
        let mut seen = Vec::new();
        on_a_named_port(|p| {
            seen.push(p);
            (seen.len() == 4).then_some(())
        });
        let mut unique = seen.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), seen.len(), "candidates repeated: {seen:?}");
    }

    /// A pick that hands back a number already tried — a closed probe's port
    /// the kernel gave out again — is drawn again, never retried.
    #[test]
    fn a_repeated_pick_never_reaches_attempt_twice() {
        let mut picks = [5, 5, 6, 5, 6, 7, 7, 8].into_iter();
        let mut seen = Vec::new();
        on_a_named_port_from(
            || picks.next().unwrap(),
            |p| {
                seen.push(p);
                (seen.len() == 4).then_some(())
            },
        );
        assert_eq!(seen, [5, 6, 7, 8]);
    }

    /// A pick that only ever repeats is reported, not looped on.
    #[test]
    #[should_panic(expected = "returned only already-tried ports")]
    fn a_pick_stuck_on_one_number_is_reached_loudly() {
        on_a_named_port_from(|| 5, |_| -> Option<()> { None });
    }

    #[test]
    fn a_child_starts_with_the_numbers_held_for_it() {
        let Some([udp, tcp]) = rerun_holding_ports([HeldPort::udp, HeldPort::tcp], |[udp, _]| {
            vec![("NAMED_PORT_PROBE", udp.to_string())]
        }) else {
            return;
        };
        assert_eq!(std::env::var("NAMED_PORT_PROBE"), Ok(udp.to_string()));
        assert!(udp_port_is_held(udp));
        TcpListener::bind((Ipv4Addr::LOCALHOST, tcp)).expect("listen beside the TCP hold");
        let subject = bind_udp_beside(Ipv4Addr::LOCALHOST, udp).expect("bind beside the hold");
        subject
            .set_read_timeout(Some(fact_budget::FACT_BUDGET))
            .unwrap();
        let peer = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        peer.send_to(b"held", (Ipv4Addr::LOCALHOST, udp)).unwrap();
        let mut buf = [0; 8];
        let (n, _) = subject
            .recv_from(&mut buf)
            .expect("the subject gets the datagram");
        assert_eq!(&buf[..n], b"held");
    }

    /// A subject that never wins is a failure, not an infinite loop — and the
    /// panic names what was tried.
    #[test]
    #[should_panic(expected = "was taken before the subject could bind it")]
    fn a_cap_is_reached_loudly() {
        on_a_named_port(|_| -> Option<()> { None });
    }
}

#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
