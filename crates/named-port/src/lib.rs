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
//! So a new test whose server runs in the test's own process binds port `0`
//! and reads the port the server bound, as pvxs's `server::Config::isolated`
//! and `Server::clientConfig` do; a [`HeldPort`] is for a number that must be
//! chosen before another process starts.
//!
//! # The lease
//!
//! Every number this crate hands out is a [`HeldPort`]: a number from
//! [`DRAWN`] leased to that value alone, across every process of the user,
//! until it drops. The lease is an exclusive lock on the number's file in the
//! user's one lease directory, `/tmp/named-port-leases-<uid>` (Windows: under
//! [`std::env::temp_dir`]), so it outlives the subject's sockets and its
//! restarts, and the OS releases it when the holder dies. No `bind(0)` or
//! `connect()` is handed a number in [`DRAWN`], so the only other takers are
//! programs that bind one by name, another user's tests among them, and the
//! draw skips a number a probe bind finds held.
//!
//! The lease is not a socket: the subject binds its number with whatever
//! options it sets. A test that needs a refusal takes a hold that binds one
//! on a leased number ([`HeldPort::closed_tcp`] and the others that say so).
//!
//! # Retries
//!
//! [`on_a_named_port`] treats "the subject did not get the port it was told
//! to use" as a retry with a fresh candidate, never as a failure. A retry is
//! only safe when the evidence is specific to *somebody else owns this
//! number*. Retrying on a general failure — "the client could not connect",
//! "no value came back" — silently converts a real regression into
//! [`ATTEMPTS`] slow attempts and then a confusing panic. So its closure
//! returns `None` only on evidence naming the port, and every caller here
//! names its own:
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

pub mod ca_relay;
#[cfg(target_os = "linux")]
pub mod port_holders;
pub mod verdict;

use std::fs::{File, OpenOptions, TryLockError};
use std::io;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr, TcpListener};
use std::ops::RangeInclusive;
use std::path::{Path, PathBuf};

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

/// Run `attempt` on leased candidates until one of them survives to the
/// bind ([`Candidates`]), and return the winner's lease with its value, for
/// the caller to keep while the subject uses the number: a
/// `let (_lease, subject)` drops the subject first.
///
/// `attempt` returns `Some(value)` when the subject came up on the number it
/// was given, and `None` **only** on evidence that this particular number was
/// taken by somebody else — see the crate docs. Panics with the whole
/// candidate list when [`ATTEMPTS`] have been lost, because at that point the
/// number is not the problem.
pub fn on_a_named_port<T>(attempt: impl FnMut(u16) -> Option<T>) -> (HeldPort, T) {
    on_a_named_port_from(HeldPort::tcp_and_udp, attempt)
}

/// [`on_a_named_port`] with the candidates drawn by `pick`, for a subject
/// that needs more of the number than one leased number
/// ([`HeldPort::with_udp_successor`]), or a first candidate the test made.
pub fn on_a_named_port_from<T>(
    pick: impl FnMut() -> HeldPort,
    mut attempt: impl FnMut(u16) -> Option<T>,
) -> (HeldPort, T) {
    let mut candidates = Candidates::new(pick);
    while let Some(port) = candidates.next() {
        if let Some(won) = attempt(port) {
            return (candidates.tried.pop().expect("the winner was drawn"), won);
        }
    }
    candidates.exhausted()
}

/// The candidates of one search. Each stays leased until the search is
/// dropped, so no two attempts are given one number.
pub struct Candidates<P> {
    pick: P,
    tried: Vec<HeldPort>,
}

impl<P: FnMut() -> HeldPort> Candidates<P> {
    pub fn new(pick: P) -> Self {
        Self {
            pick,
            tried: Vec::with_capacity(ATTEMPTS),
        }
    }

    /// Panic with every candidate given out: the search lost them all.
    pub fn exhausted(&self) -> ! {
        let tried: Vec<u16> = self.tried.iter().map(|held| held.port).collect();
        panic!(
            "every one of {ATTEMPTS} candidate ports was taken before the subject \
             could bind it: {tried:?}. That is no longer a lost race — something \
             on this host is taking the numbers, or the subject is refusing every \
             port for a reason its retry evidence is misreporting as a steal."
        );
    }
}

impl<P: FnMut() -> HeldPort> Iterator for Candidates<P> {
    type Item = u16;

    /// The next candidate, `None` once [`ATTEMPTS`] have been given out.
    fn next(&mut self) -> Option<u16> {
        if self.tried.len() == ATTEMPTS {
            return None;
        }
        let held = (self.pick)();
        let port = held.port;
        self.tried.push(held);
        Some(port)
    }
}

/// The numbers [`HeldPort`] leases: below the automatic port range of every
/// CI OS (Linux 32768-60999, macOS and Windows 49152-65535), so no `bind(0)`
/// or `connect()` is handed one, and apart from the oracle's 20000-29999.
pub const DRAWN: RangeInclusive<u16> = 10000..=19999;

fn random() -> u64 {
    use std::hash::BuildHasher;
    std::collections::hash_map::RandomState::new().hash_one(())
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
    let probe = own_process::between_spawns(|| probe_bind(ty, port));
    matches!(probe, Err(e) if port_held(&e))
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
fn probe_bind(ty: Type, port: u16) -> io::Result<()> {
    let sock = Socket::new(Domain::IPV4, ty, None).expect("open a probe socket");
    #[cfg(target_os = "linux")]
    if ty == Type::STREAM {
        sock.set_reuse_address(true)
            .expect("SO_REUSEADDR on the probe");
    }
    #[cfg(windows)]
    exclusive_address_use(&sock);
    sock.bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)).into())
}

/// Where every process of this user keeps its leases, one file a number.
///
/// On unix not under `TMPDIR`: two runs that set one each would lease one
/// number twice. Per user, as the temp dir already is on Windows: the draw
/// makes it 0700, so one another user made refuses this one's files.
fn lease_dir() -> PathBuf {
    #[cfg(test)]
    if let Some(dir) = std::env::var_os(tests::LEASE_DIR) {
        return dir.into();
    }
    #[cfg(unix)]
    // SAFETY: getuid cannot fail.
    let (temp, name) = (
        "/tmp",
        format!("named-port-leases-{}", unsafe { libc::getuid() }),
    );
    #[cfg(not(unix))]
    let (temp, name) = (std::env::temp_dir(), "named-port-leases");
    Path::new(&temp).join(name)
}

/// An exclusive lock on a number's file, released when it drops.
struct Lease(File);

impl Drop for Lease {
    /// Before the close: Windows frees a closed handle's lock only "depending
    /// upon available system resources" (`LockFileEx`).
    fn drop(&mut self) {
        let _ = self.0.unlock();
    }
}

/// The lease on `port`, which no other open of the file, in this process or
/// another, takes until it drops. `None` while another holds it.
fn try_lease(port: u16) -> Option<Lease> {
    let path = lease_dir().join(port.to_string());
    let file = match OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(&path)
    {
        Ok(file) => file,
        Err(e) => panic!("open {}: {e}", path.display()),
    };
    match file.try_lock() {
        // An age-based temp cleaner must not delete a held lease's file.
        Ok(()) => match file.set_modified(std::time::SystemTime::now()) {
            Ok(()) => Some(Lease(file)),
            Err(e) => panic!("touch {}: {e}", path.display()),
        },
        Err(TryLockError::WouldBlock) => None,
        Err(TryLockError::Error(e)) => panic!("lock {}: {e}", path.display()),
    }
}

/// Panics on a Linux host whose `ip_local_port_range` reaches into
/// [`DRAWN`], where a `bind(0)` anywhere could be handed a leased number.
fn assert_autobind_range_clear() {
    if !cfg!(target_os = "linux") {
        return;
    }
    static CLEAR: std::sync::Once = std::sync::Once::new();
    CLEAR.call_once(|| {
        const RANGE: &str = "/proc/sys/net/ipv4/ip_local_port_range";
        let text = std::fs::read_to_string(RANGE).unwrap_or_else(|e| panic!("read {RANGE}: {e}"));
        let [lo, hi]: [u16; 2] = text
            .split_whitespace()
            .map(|n| n.parse().unwrap_or_else(|e| panic!("{RANGE}: {n:?}: {e}")))
            .collect::<Vec<_>>()
            .try_into()
            .unwrap_or_else(|v| panic!("{RANGE}: {v:?}"));
        assert!(
            !overlaps_drawn(lo, hi),
            "{RANGE} is {lo}-{hi}, which reaches into the numbers named-port leases, \
             {}-{}: a bind(0) or connect() anywhere on the host could be handed one",
            DRAWN.start(),
            DRAWN.end()
        );
    });
}

fn overlaps_drawn(lo: u16, hi: u16) -> bool {
    lo <= *DRAWN.end() && hi >= *DRAWN.start()
}

/// A number from [`DRAWN`] leased to this value until it drops: no other
/// `HeldPort`, in this process or any other of the user, is given it
/// meanwhile, across the subject's restarts and after its sockets close.
/// The lease binds nothing, so the subject binds the number with its own
/// options; the constructors that say so also bind refusal holds on it.
pub struct HeldPort {
    _holds: Vec<Socket>,
    _leases: Vec<Lease>,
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
    /// A leased number for a subject that binds it on TCP.
    pub fn tcp() -> Self {
        Self::draw(1, |_| Ok(Vec::new()))
    }

    /// [`HeldPort::tcp`], for a listener on the wildcard.
    pub fn tcp_for_wildcard() -> Self {
        Self::tcp()
    }

    /// [`HeldPort::tcp`], for a subject that binds TCP and UDP on it, as a
    /// CA server does.
    pub fn tcp_and_udp() -> Self {
        Self::tcp()
    }

    /// [`HeldPort::tcp`], for a subject that binds it on UDP.
    pub fn udp() -> Self {
        Self::tcp()
    }

    /// [`HeldPort::tcp`], for asyn's `udp&`, which binds it with
    /// `SO_REUSEPORT` alone.
    pub fn reuse_port_udp() -> Self {
        Self::tcp()
    }

    /// A leased number whose successor is leased too: a PVA server started
    /// with only `EPICS_PVAS_SERVER_PORT` searches on `port + 1` whatever
    /// `EPICS_PVAS_BROADCAST_PORT` says.
    pub fn with_udp_successor() -> Self {
        Self::draw(2, |_| Ok(Vec::new()))
    }

    /// A TCP number a listener on 127.0.0.1 holds from the draw on, which
    /// refuses a subject's bind there.
    pub fn listening_tcp() -> Self {
        Self::draw(1, |port| {
            Ok(vec![TcpListener::bind((Ipv4Addr::LOCALHOST, port))?.into()])
        })
    }

    /// A TCP number nothing answers on: a connect is refused, and no plain
    /// bind takes it (unix: the hold sets no reuse option; Windows:
    /// `SO_EXCLUSIVEADDRUSE`, which refuses every other bind). Darwin and
    /// the BSDs: connected to a loopback peer it keeps
    /// (`BSD_PCB_LOOKUP`), so there an `SO_REUSEADDR` bind, whose
    /// lookup sees only unconnected sockets, is not refused.
    pub fn closed_tcp() -> Self {
        Self::draw(1, |port| {
            let hold = closed(Type::STREAM, port)?;
            if BSD_PCB_LOOKUP {
                connected(hold)
            } else {
                Ok(vec![hold])
            }
        })
    }

    /// [`HeldPort::closed_tcp`] for UDP: a datagram sent to it is absorbed
    /// and never answered, and no other socket binds it on loopback or the
    /// wildcard. Darwin and the BSDs: an `SO_REUSEADDR` bind there conflicts
    /// only with a socket on its own address, so the hold is a plain socket
    /// on loopback and, beside it, one on the wildcard with `SO_REUSEADDR`
    /// alone, which refuses every bind short of both sides setting
    /// `SO_REUSEPORT`.
    pub fn closed_udp() -> Self {
        Self::draw(1, |port| {
            if !BSD_PCB_LOOKUP {
                return Ok(vec![closed(Type::DGRAM, port)?]);
            }
            let lo = Socket::new(Domain::IPV4, Type::DGRAM, None)?;
            lo.bind(&SocketAddr::from((Ipv4Addr::LOCALHOST, port)).into())?;
            let any = Socket::new(Domain::IPV4, Type::DGRAM, None)?;
            any.set_reuse_address(true)?;
            any.bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)).into())?;
            Ok(vec![lo, any])
        })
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
        Self::draw(1, |port| unanswered_on(Ipv4Addr::LOCALHOST.into(), port))
    }

    /// [`HeldPort::unanswered_tcp`] on `::1` as well, one number for both,
    /// so each address of a dual-stack `localhost` leaves a connect in
    /// progress.
    pub fn unanswered_tcp_dual_stack() -> Self {
        Self::draw(1, |port| {
            let mut holds = unanswered_on(Ipv4Addr::LOCALHOST.into(), port)?;
            holds.extend(unanswered_on(Ipv6Addr::LOCALHOST.into(), port)?);
            Ok(holds)
        })
    }

    /// The one draw: `width` consecutive numbers of [`DRAWN`] from a random
    /// start, each leased and free on TCP and UDP, the first the hold's
    /// number, with the sockets `hold` binds on it.
    fn draw(width: u16, hold: impl Fn(u16) -> io::Result<Vec<Socket>>) -> Self {
        assert_autobind_range_clear();
        let dir = lease_dir();
        let mut builder = std::fs::DirBuilder::new();
        builder.recursive(true);
        #[cfg(unix)]
        std::os::unix::fs::DirBuilderExt::mode(&mut builder, 0o700);
        builder
            .create(&dir)
            .unwrap_or_else(|e| panic!("create {}: {e}", dir.display()));
        // One an earlier draw made under another umask is narrowed too.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let meta = std::fs::symlink_metadata(&dir)
                .unwrap_or_else(|e| panic!("stat {}: {e}", dir.display()));
            assert!(meta.is_dir(), "{} is not a directory", dir.display());
            if meta.permissions().mode() & 0o077 != 0 {
                std::fs::set_permissions(&dir, PermissionsExt::from_mode(0o700))
                    .unwrap_or_else(|e| panic!("chmod 0700 {}: {e}", dir.display()));
            }
        }
        let starts = DRAWN.end() - DRAWN.start() + 2 - width;
        let first = (random() % u64::from(starts)) as u16;
        let order = (0..starts).map(|i| DRAWN.start() + (first + i) % starts);
        Self::draw_from(order, width, hold).unwrap_or_else(|| {
            panic!(
                "every number in {}-{} is leased, or held on TCP or UDP",
                DRAWN.start(),
                DRAWN.end()
            )
        })
    }

    /// [`HeldPort::draw`] over `ports`: a number another lease holds, or
    /// that a probe or `hold` finds held, is skipped.
    fn draw_from(
        ports: impl IntoIterator<Item = u16>,
        width: u16,
        hold: impl Fn(u16) -> io::Result<Vec<Socket>>,
    ) -> Option<Self> {
        ports.into_iter().find_map(|port| {
            let run = port..port + width;
            let leases = run.clone().map(try_lease).collect::<Option<Vec<_>>>()?;
            let free = |ty| run.clone().try_for_each(|p| probe_bind(ty, p));
            let hold = || {
                free(Type::STREAM)
                    .and_then(|()| free(Type::DGRAM))
                    .and_then(|()| hold(port))
            };
            match own_process::between_spawns(hold) {
                Ok(holds) => Some(Self {
                    _holds: holds,
                    _leases: leases,
                    port,
                }),
                Err(e) if port_held(&e) => None,
                Err(e) => panic!("hold {port}: {e}"),
            }
        })
    }
}

/// A socket on `port` on the wildcard that sets no reuse option (Windows:
/// `SO_EXCLUSIVEADDRUSE`), so it refuses every other bind of the number.
fn closed(ty: Type, port: u16) -> io::Result<Socket> {
    let hold = Socket::new(Domain::IPV4, ty, None)?;
    #[cfg(windows)]
    exclusive_address_use(&hold);
    hold.bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)).into())?;
    Ok(hold)
}

/// The TCP `hold` connected to a loopback peer, which is kept beside it.
fn connected(hold: Socket) -> io::Result<Vec<Socket>> {
    let peer = TcpListener::bind("127.0.0.1:0")?;
    hold.connect(&peer.local_addr()?.into())?;
    let (accepted, _) = peer.accept()?;
    Ok(vec![hold, accepted.into()])
}

/// The sockets of [`HeldPort::unanswered_tcp`] on `lo`'s family, on `port`.
/// Off Linux the closed hold is on the family's wildcard, as [`closed`]
/// binds it.
fn unanswered_on(lo: IpAddr, port: u16) -> io::Result<Vec<Socket>> {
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

/// Carries [`rerun_holding_ports`]' numbers from the parent to the child.
const HELD: &str = "NAMED_PORT_HELD";

/// Reruns the calling test in a process of its own, as
/// [`own_process::rerun_holding`] does, on a port of each kind `holds` names:
/// the parent leases them and keeps them until the child is done, and the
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::BufRead;
    use std::net::UdpSocket;
    use std::time::{Duration, Instant};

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

    /// A lease outlives its subject's sockets and a restart on the number:
    /// the subject binds it each time, no other lease is given it while it
    /// is held, and one is once it drops.
    #[test]
    fn a_lease_outlives_its_socket_and_a_restart() {
        if in_a_private_lease_dir() {
            return;
        }
        let held = HeldPort::tcp_and_udp();
        let port = held.port;
        for _ in 0..2 {
            let tcp = TcpListener::bind((Ipv4Addr::UNSPECIFIED, port)).unwrap();
            let udp = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, port)).unwrap();
            assert!(try_lease(port).is_none(), "{port} leased beside its socket");
            drop((tcp, udp));
            assert!(
                try_lease(port).is_none(),
                "{port} leased once its socket closed"
            );
        }
        drop(held);
        assert!(
            try_lease(port).is_some(),
            "{port} still leased once dropped"
        );
    }

    /// A draw passes over a number another lease holds and one a probe finds
    /// held, and takes the next.
    #[test]
    fn a_draw_skips_a_leased_number_and_a_refused_one() {
        if in_a_private_lease_dir() {
            return;
        }
        let mut run = HeldPort::draw(3, |_| Ok(Vec::new()));
        let p = run.port;
        let refusing = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, p + 1)).unwrap();
        drop(run._leases.split_off(1));
        let drawn = HeldPort::draw_from([p, p + 1, p + 2], 1, |_| Ok(Vec::new()))
            .expect("the third number is unleased and free");
        assert_eq!(drawn.port, p + 2);
        drop(refusing);
    }

    /// Every candidate of a search is leased while its attempt runs, and is
    /// a number no other attempt of the search was given.
    #[test]
    fn each_attempt_gets_its_own_leased_candidate() {
        let mut seen = Vec::new();
        on_a_named_port(|p| {
            assert!(DRAWN.contains(&p), "{p} was not drawn");
            assert!(try_lease(p).is_none(), "candidate {p} is not leased");
            seen.push(p);
            (seen.len() == 4).then_some(())
        });
        let mut unique = seen.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), seen.len(), "candidates repeated: {seen:?}");
    }

    /// The autobind range may end just below the drawn numbers or start just
    /// above them; one more number either way overlaps.
    #[test]
    fn an_autobind_range_touching_the_drawn_numbers_overlaps() {
        let (lo, hi) = (*DRAWN.start(), *DRAWN.end());
        assert!(!overlaps_drawn(1024, lo - 1));
        assert!(!overlaps_drawn(hi + 1, 60999));
        assert!(overlaps_drawn(1024, lo));
        assert!(overlaps_drawn(hi, 60999));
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

    /// The draw opens a socket as macOS does, not close-on-exec at first.
    #[cfg(unix)]
    #[test]
    fn a_child_started_in_a_draw_keeps_no_port_of_it() {
        use std::os::fd::AsRawFd;
        if own_process::is_child() {
            // It lives until the parent has bound the number.
            std::io::stdin().read_line(&mut String::new()).unwrap();
            return;
        }
        let mut child = own_process::Child::of_this_test();
        child.command().stdin(std::process::Stdio::piped());
        let (opened, open) = std::sync::mpsc::channel();
        let (spawns, spawn) = std::sync::mpsc::channel();
        let starts = std::thread::spawn(move || {
            open.recv().unwrap();
            let _ = spawns.send(());
            let child = child.spawn();
            let _ = spawns.send(());
            child
        });
        let drawn = HeldPort::draw(1, |port| {
            let sock = Socket::new(Domain::IPV4, Type::DGRAM, None)?;
            // SAFETY: the descriptor is `sock`'s, and no pointer goes in.
            let rc = unsafe { libc::fcntl(sock.as_raw_fd(), libc::F_SETFD, 0) };
            assert_eq!(rc, 0, "{}", io::Error::last_os_error());
            // Bound first: the wait below is for the one number the draw keeps.
            sock.bind(&SocketAddr::from((Ipv4Addr::UNSPECIFIED, port)).into())?;
            let _ = opened.send(());
            let _ = spawn.recv();
            // absence-window: a child that does not wait for the draw starts at once.
            let _ = spawn.recv_timeout(Duration::from_millis(500));
            Ok(Vec::new())
        });
        let mut child = starts.join().unwrap();
        let bound = UdpSocket::bind((Ipv4Addr::LOCALHOST, drawn.port));
        drop(child.process().stdin.take());
        assert!(child.wait_with_output().status.success());
        bound.unwrap();
    }

    /// The winning attempt's value comes back, and no further candidate is
    /// burned after it.
    #[test]
    fn a_win_ends_the_search() {
        let mut seen = Vec::new();
        let (lease, port) = on_a_named_port(|p| {
            seen.push(p);
            (seen.len() == 2).then_some(p)
        });
        assert_eq!(seen.len(), 2, "the search stops at the first win");
        assert_eq!((port, lease.port), (seen[1], seen[1]));
    }

    /// A lease directory this user cannot write is a panic naming it, not
    /// every number read as leased.
    #[cfg(unix)]
    #[test]
    fn an_unusable_lease_dir_panics_naming_it() {
        use std::os::unix::fs::PermissionsExt;
        let Some(dir) = own_process::rerun_in_temp_dir(LEASE_DIR) else {
            return;
        };
        // SAFETY: geteuid cannot fail.
        if unsafe { libc::geteuid() } == 0 {
            return; // root writes a 0500 directory; nothing to check there.
        }
        std::fs::set_permissions(&dir, PermissionsExt::from_mode(0o500)).unwrap();
        let caught = epics_libcom_rs::runtime::background::facility::contain(HeldPort::tcp);
        std::fs::set_permissions(&dir, PermissionsExt::from_mode(0o700)).unwrap();
        let text = *caught.err().unwrap().downcast::<String>().unwrap();
        assert!(text.contains(&dir.display().to_string()), "{text}");
    }

    /// The lease directory a draw makes, or finds looser, is this user's
    /// alone, whatever the umask lets a plain one be.
    #[cfg(unix)]
    #[test]
    fn a_draw_makes_the_lease_dir_this_users_alone() {
        use std::os::unix::fs::PermissionsExt;
        let Some(dir) = own_process::rerun_in_temp_dir(LEASE_DIR) else {
            return;
        };
        std::fs::remove_dir(&dir).unwrap();
        let mode = || std::fs::metadata(lease_dir()).unwrap().permissions().mode() & 0o777;
        drop(HeldPort::tcp());
        let made = mode();
        std::fs::set_permissions(lease_dir(), PermissionsExt::from_mode(0o775)).unwrap();
        drop(HeldPort::tcp());
        let found = mode();
        assert_eq!((made, found), (0o700, 0o700), "{made:o} {found:o}");
    }

    /// A lease's file is no older than its draw, whatever age it had.
    #[test]
    fn a_lease_dates_its_file() {
        if in_a_private_lease_dir() {
            return;
        }
        let held = HeldPort::tcp();
        let path = lease_dir().join(held.port.to_string());
        let old = std::time::UNIX_EPOCH + Duration::from_secs(86_400);
        File::options()
            .write(true)
            .open(&path)
            .unwrap()
            .set_modified(old)
            .unwrap();
        let port = held.port;
        drop(held);
        let drawn = std::time::SystemTime::now() - Duration::from_secs(1);
        let _lease = try_lease(port).expect("the number just released");
        let modified = std::fs::metadata(&path).unwrap().modified().unwrap();
        assert!(modified >= drawn, "{path:?} still dated {modified:?}");
    }

    /// A dropped lease frees its number at once, whether or not its handle
    /// is closed yet: a duplicate that outlives it keeps no lock.
    #[test]
    fn a_dropped_lease_frees_its_number_before_its_handle_closes() {
        if in_a_private_lease_dir() {
            return;
        }
        let held = HeldPort::tcp();
        let port = held.port;
        let open = held._leases[0].0.try_clone().unwrap();
        drop(held);
        assert!(try_lease(port).is_some(), "{port} still leased");
        drop(open);
    }

    /// A listening hold is up when the draw returns: a connect reaches it
    /// and a subject's bind is refused.
    #[test]
    fn a_listening_hold_refuses_the_subjects_bind() {
        let held = HeldPort::listening_tcp();
        std::net::TcpStream::connect((Ipv4Addr::LOCALHOST, held.port)).unwrap();
        let bind = TcpListener::bind((Ipv4Addr::LOCALHOST, held.port)).unwrap_err();
        assert!(port_held(&bind), "{bind}");
    }

    /// The winner's lease is the caller's once the search returns, and a
    /// `let` that keeps both drops the subject before it.
    #[test]
    fn the_winners_lease_outlives_its_subject() {
        struct Subject(u16, std::rc::Rc<std::cell::Cell<bool>>);
        impl Drop for Subject {
            fn drop(&mut self) {
                self.1.set(try_lease(self.0).is_none());
            }
        }
        let leased_at_drop = std::rc::Rc::new(std::cell::Cell::new(false));
        {
            let (_lease, subject) =
                on_a_named_port(|port| Some(Subject(port, leased_at_drop.clone())));
            assert!(
                try_lease(subject.0).is_none(),
                "{} unleased once the search returned",
                subject.0
            );
        }
        assert!(leased_at_drop.get(), "the lease ended before its subject");
    }

    /// A fanout `bind(0)` elsewhere on the host is never handed a leased
    /// number, where it would join the subject's `SO_REUSEPORT` group and
    /// take a hashed share of its unicast. `IP_LOCAL_PORT_RANGE` (Linux 6.3)
    /// steers the stranger's draw at the number.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_fanout_bind_0_is_never_handed_a_leased_number() {
        use std::os::fd::AsRawFd;
        /// `include/uapi/linux/in.h`; the libc crate lacks it.
        const IP_LOCAL_PORT_RANGE: libc::c_int = 51;
        let held = HeldPort::udp();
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
            "a stranger's bind(0) took the leased number"
        );
    }

    /// A child process is refused every number its parent leased, and its
    /// subject binds them: the lease is not a socket.
    #[test]
    fn a_child_cannot_lease_its_parents_numbers() {
        let Some([udp, tcp]) = rerun_holding_ports([HeldPort::udp, HeldPort::tcp], |[udp, _]| {
            vec![("NAMED_PORT_PROBE", udp.to_string())]
        }) else {
            return;
        };
        assert_eq!(std::env::var("NAMED_PORT_PROBE"), Ok(udp.to_string()));
        for port in [udp, tcp] {
            assert!(try_lease(port).is_none(), "{port} leased by two processes");
        }
        TcpListener::bind((Ipv4Addr::LOCALHOST, tcp)).expect("listen on the leased number");
        let subject = UdpSocket::bind((Ipv4Addr::LOCALHOST, udp)).expect("bind the leased number");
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

    /// A process on another temp dir is refused the number too, or two runs
    /// with a `TMPDIR` each would give one number to two subjects.
    #[cfg(unix)]
    #[test]
    fn a_lease_holds_for_a_process_on_another_temp_dir() {
        let Some([port]) = rerun_holding_ports([HeldPort::tcp], |_| Vec::new()) else {
            return;
        };
        let temp = std::env::temp_dir().join(format!("named-port-temp-{}", std::process::id()));
        std::fs::create_dir_all(&temp).unwrap();
        // SAFETY: the child runs this test alone, and nothing else reads TMPDIR.
        unsafe { own_process::set_in_own_process("TMPDIR", &temp) };
        // Makes the lease directory, wherever this process looks for it.
        drop(HeldPort::tcp());
        let lease = try_lease(port);
        std::fs::remove_dir_all(&temp).unwrap();
        assert!(lease.is_none(), "{port} leased by two processes");
    }

    /// Names the lease directory of a test that needs one of its own.
    pub(super) const LEASE_DIR: &str = "NAMED_PORT_LEASE_DIR";

    /// Reruns the calling test in a child whose lease directory no other draw
    /// shares: a number it releases stays free until it leases it again.
    /// `true` in the parent, which returns.
    fn in_a_private_lease_dir() -> bool {
        own_process::rerun_in_temp_dir(LEASE_DIR).is_none()
    }

    /// A lease ends with its holder's process, however that ends.
    #[test]
    fn a_killed_holders_lease_frees() {
        const HOLDER: &str = "NAMED_PORT_HOLDER";
        if own_process::is_child() && std::env::var_os(HOLDER).is_some() {
            let held = HeldPort::udp();
            println!("leased {}", held.port);
            loop {
                std::thread::park();
            }
        }
        if in_a_private_lease_dir() {
            return;
        }
        struct Killed(own_process::Running);
        impl Drop for Killed {
            fn drop(&mut self) {
                let _ = self.0.process().kill();
                let _ = self.0.process().wait();
            }
        }
        let mut holder = own_process::Child::of_this_test();
        holder
            .command()
            .env(HOLDER, "1")
            .stderr(std::process::Stdio::inherit());
        let mut holder = Killed(holder.spawn());
        let stdout = holder.0.stdout();
        let (named, port) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let port = std::io::BufReader::new(stdout)
                .lines()
                .map_while(Result::ok)
                .find_map(|line| line.strip_prefix("leased ")?.trim().parse::<u16>().ok());
            let _ = named.send(port);
        });
        let port = port
            .recv_timeout(fact_budget::FACT_BUDGET)
            .ok()
            .flatten()
            .expect("the holder names its number");
        assert!(try_lease(port).is_none(), "{port} leased beside its holder");
        drop(holder);
        // Windows releases a dead process's locks "depending upon available
        // system resources" (LockFileEx).
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while try_lease(port).is_none() {
            assert!(
                Instant::now() < deadline,
                "{port} still leased by a dead holder"
            );
            std::thread::sleep(Duration::from_millis(10));
        }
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
