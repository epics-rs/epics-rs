use std::collections::HashMap;
use std::convert::Infallible;
use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket as StdUdpSocket};

use tokio::net::UdpSocket;
use tokio::sync::oneshot;

use crate::protocol::*;

use crate::repeater_clients::*;

/// Run the CA repeater daemon. Equivalent to
/// `run_repeater_with_debug(0)`.
pub async fn run_repeater() -> io::Result<()> {
    run_repeater_with_debug(0).await
}

/// Run the CA repeater daemon with an explicit debug level.
///
/// C `ca_repeater` takes no argument at the R7.0.10 pin; the level is
/// `e271752158dd` ("Added -d option to caRepeater, sets debug level"),
/// which gives it a `setDebug` parameter assigning a file-static
/// `debug`:
/// - level 0: nothing. Every `debugPrintf` in `repeater.cpp` is silent
///   in a stock C repeater — compiled out at the pin, and post-tag
///   sent to `/dev/null` by `caRepeater.cpp` unless `-d`/`-v` — so
///   `DebugGate` has no variant for it.
/// - level 1: "CA Repeater: Attached and initialized", "New client",
///   "Verified N active clients", "Client on port N refused message",
///   "Deleted client on port N" — the sites C guards with `if (debug)`
///   plus the four it leaves unguarded, which reach a terminal only
///   with `-d` anyway.
/// - level 2: also per-beacon "Sent to port N" and per-client
///   "Client on port N is alive" verification, C `if (debug > 1)`.
///
/// Which stream a line takes is `Diag`'s business, not this level's:
/// `debugPrintf` is stdout, `fprintf(stderr, …)` is stderr, and
/// `errlogPrintf` is the errlog queue. `ca-repeater-rs -v` keeps all
/// three connected; without `-v` fds 0/1/2 are `dup2`'d to `/dev/null`
/// and the stream ones are discarded, as C `caRepeater` does.
///
/// Binds to UDP 5065, accepts client registrations, and fans out beacons.
///
/// `Ok(())` is C `ca_repeater`'s `return` from a `void` function: the
/// daemon stopped after saying why. A socket it could not create or bind
/// is reported here, not handed to the caller to re-interpret.
pub async fn run_repeater_with_debug(debug: u8) -> io::Result<()> {
    run(debug, beacon_multicast_groups).await
}

/// [`run_repeater_with_debug`], with what reads the groups of an address list
/// ([`beacon_multicast_groups`]).
async fn run(
    debug: u8,
    groups_of: impl FnOnce(&str, &str, u16) -> Vec<SocketAddrV4> + Send + 'static,
) -> io::Result<()> {
    use socket2::{Domain, Protocol, Socket, Type};
    let diag = Diag::new(debug);
    // C folds socket creation and bind into one `makeSocket` errno
    // (`repeater.cpp:91-126`), so a failure at either step reaches the same
    // pair of diagnostics at `:513-531`.
    let sock = match Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)) {
        Ok(s) => s,
        Err(e) => {
            diag.stderr(format_args!(
                "{C_FILE}: Unable to create repeater socket because \"{}\" - fatal",
                sock_err_string(&e)
            ));
            return Ok(());
        }
    };
    // libcom commit 51191e6: Linux defaults IP_MULTICAST_ALL=1, which would
    // give the repeater multicast traffic for groups it never joined.
    // No-op on non-Linux.
    #[cfg(target_os = "linux")]
    {
        let _ = sock.set_multicast_all_v4(false);
    }
    sock.set_nonblocking(true)?;
    // libca `repeater.cpp:499` resolves the bind port through
    // `envGetInetPortConfigParam(&EPICS_CA_REPEATER_PORT, …)`. Mirror
    // that so sites that override the port via env (e.g. to coexist
    // with a parallel C caRepeater on the default 5065) reach our
    // daemon. The default remains 5065 when the env var is unset.
    let port = repeater_port();
    let bind_addr = SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port);
    // Singleton-per-host bind. libca `repeater.cpp` makeSocket() binds
    // with NO reuse option set, so a second repeater process gets
    // EADDRINUSE and exits (`repeater.cpp:505-510`); ca-repeater-rs
    // treats that error as "another repeater is already running". The
    // bind must therefore be exclusive — do not enable SO_REUSEPORT
    // here: `epicsSocketEnableAddressUseForDatagramFanout` (the
    // SO_REUSEPORT fanout helper) is never called for the repeater, and
    // enabling it would let two repeaters join the kernel UDP fanout
    // group and split client registration / beacon delivery between
    // them. CA server UDP sockets keep fanout (server/udp.rs) so
    // multiple IOCs share the CA port; the repeater daemon port does not.
    //
    // C `ca_repeater` decides what a bind failure MEANS right here and
    // returns from its void function either way (`repeater.cpp:501-519`):
    // EADDRINUSE is the ordinary "someone else got there first" and prints
    // on stdout, anything else is fatal and prints on stderr. Handing the
    // bare `io::Error` up made the caller re-derive that — and `caget-rs`,
    // whose in-process fallback discards the result entirely, derived
    // nothing. Reporting here and returning `Ok(())` is C's `return`.
    let bind_sa: socket2::SockAddr = bind_addr.into();
    if let Err(e) = sock.bind(&bind_sa) {
        if e.kind() == io::ErrorKind::AddrInUse {
            diag.printf(
                DebugGate::Debug,
                format_args!("CA Repeater: Exiting, a repeater is already running"),
            );
        } else {
            diag.stderr(format_args!(
                "{C_FILE}: Unable to create repeater socket because \"{}\" - fatal",
                sock_err_string(&e)
            ));
        }
        return Ok(());
    }
    // Only after a successful exclusive bind does C enable SO_REUSEADDR
    // (`epicsSocketEnableAddressReuseDuringTimeWaitState`) so THIS daemon
    // can rebind across a restart. POSIX-only — WINSOCK SO_REUSEADDR has
    // different (port-hijack) semantics, so the C helper is a no-op on
    // Windows.
    #[cfg(not(windows))]
    let _ = sock.set_reuse_address(true);

    let std_sock: StdUdpSocket = sock.into();
    let socket = UdpSocket::from_std(std_sock)?;
    // pvxs `udp_collector.cpp` parity: opt the kernel into
    // SO_RXQ_OVFL so a sustained beacon-fanout backlog surfaces as
    // a debug log instead of silent loss. No-op on non-Linux.
    if let Err(e) = epics_base_rs::net::enable_so_rxq_ovfl_for_socket(&socket) {
        tracing::trace!(
            target: "epics_ca_rs::repeater",
            error = %e,
            "SO_RXQ_OVFL enable failed (non-fatal)"
        );
    }

    // C `repeater.cpp:571`, a `debugPrintf` inside no `if (debug)`.
    // Unguarded is not the same as printed: at the pin `repeater.cpp`
    // defines no `DEBUG`, so the macro expands to nothing, and after
    // `e271752158dd` adds `#define DEBUG` the line still goes to
    // `caRepeater.cpp`'s `/dev/null` unless `-d`/`-v`. This port ran it
    // in-process on a CA client's own stdout, so it needs the gate more
    // than C does, not less.
    diag.printf(
        DebugGate::Debug,
        format_args!("CA Repeater: Attached and initialized"),
    );

    // ca commit 97bf917: join every multicast (224.0.0.0/4) beacon address
    // from EPICS_CAS_BEACON_ADDR_LIST (or EPICS_CA_ADDR_LIST as fallback) so
    // multicast-configured sites actually receive the beacons they fan out.
    // Errors are reported but non-fatal — broadcast/unicast beacons still work.
    let groups = beacon_addr_list()
        .and_then(|(list, name)| look_up_groups(list, name, port, groups_of, diag));
    let join_groups = async {
        if let Some(groups) = groups
            && let Ok(groups) = groups.await
        {
            join_beacon_multicast_groups(&socket2::SockRef::from(&socket), &groups, diag);
        }
    };
    let ((), never) = tokio::join!(join_groups, serve(&socket, diag));
    match never {}
}

/// The groups of `list`, read on a thread of its own: a name in it can keep a
/// blocking lookup waiting for as long as its DNS server takes, and the
/// repeater serves its clients meanwhile. Not a `spawn_blocking` task, which a
/// runtime waits for when it shuts down.
fn look_up_groups(
    list: String,
    name: &'static str,
    port: u16,
    groups_of: impl FnOnce(&str, &str, u16) -> Vec<SocketAddrV4> + Send + 'static,
    diag: Diag,
) -> Option<oneshot::Receiver<Vec<SocketAddrV4>>> {
    use epics_base_rs::runtime::task::{StackSizeClass, ThreadPriority, spawn_dedicated_thread};
    let (tx, rx) = oneshot::channel();
    let started = spawn_dedicated_thread(
        "CAC-beacon-list".to_string(),
        ThreadPriority::Low,
        StackSizeClass::Medium,
        move || {
            let _ = tx.send(groups_of(&list, name, port));
        },
    );
    if let Err(e) = started {
        diag.stderr(format_args!(
            "CA Repeater: no multicast group of {name} is joined, unable to create the thread \
             that reads it because \"{}\"",
            sock_err_string(&e)
        ));
        return None;
    }
    Some(rx)
}

/// Register clients and fan beacons out to them, for as long as it is polled.
async fn serve(socket: &UdpSocket, diag: Diag) -> Infallible {
    let mut clients: HashMap<u16, RepeaterClient> = HashMap::new();
    let mut buf = [0u8; 4096];
    let mut prev_drops: u32 = 0;

    loop {
        // C `repeater.cpp:577-593`: a recv error never exits the repeater —
        // `ECONNREFUSED` (Linux ICMP bug) and `ECONNRESET` (Windows KB263823)
        // are silently skipped, anything else is logged, and the loop always
        // continues. A repeater client that vanished between our fan-out send
        // and this recv otherwise killed the whole repeater.
        let (len, src, drops) =
            match epics_base_rs::net::recv_from_with_drop_count_socket(socket, &mut buf).await {
                Ok(v) => v,
                Err(e) => {
                    if !matches!(
                        e.kind(),
                        std::io::ErrorKind::ConnectionRefused | std::io::ErrorKind::ConnectionReset
                    ) {
                        // C `repeater.cpp:590` is `fprintf(stderr, …)`, and
                        // stderr is where `caRepeater -v` leaves it. A
                        // `tracing::warn!` reached nobody in a daemon that
                        // installs no subscriber.
                        diag.stderr(format_args!(
                            "CA Repeater: unexpected UDP recv err: {}",
                            sock_err_string(&e)
                        ));
                    }
                    continue;
                }
            };
        if drops != 0 && drops != prev_drops {
            tracing::debug!(
                target: "epics_ca_rs::repeater",
                prev = prev_drops,
                drops,
                "CA repeater UDP socket buffer overflow"
            );
        }
        prev_drops = drops;

        // C CA clients send a zero-length UDP packet for repeater
        // registration (backward compat with pre-3.12 repeaters).
        //
        // C `register_new_client` (`repeater.cpp:364-366` the
        // non-AF_INET reject, `:371-414` the non-loopback bind test)
        // applies the same locality gate to BOTH the zero-length
        // legacy form and `CA_PROTO_REPEATER_REGISTER`. Pre-fix
        // Rust registered any zero-length datagram regardless of
        // source.
        //
        // C accepts loopback OR any source IP that belongs
        // to a local interface (the bind-test compatibility quirk
        // for clients alternating between loopback and the first
        // non-loopback interface). Use the same `is_local_source`
        // helper as `CA_PROTO_REPEATER_REGISTER` so a site-local
        // legacy client registering from e.g. `192.168.x.y` is
        // accepted, matching C.
        if len == 0 {
            if !is_local_source(src, diag) {
                tracing::warn!(
                    src = %src,
                    "caRepeater: zero-length registration from non-local source rejected"
                );
                metrics::counter!("ca_repeater_register_non_loopback_rejects_total").increment(1);
                continue;
            }
            register_client(&mut clients, src, diag);
            continue;
        }

        // Intentional divergence from C: `repeater.cpp:601-625` only
        // special-cases `size >= sizeof(caHdr)` (16) and `size == 0`, so
        // a 1–15-byte sub-header datagram falls through to `fanOut` and
        // is forwarded verbatim. We drop it instead — a runt datagram
        // carries no decodable CA header, every registered (loopback)
        // client would discard it on receipt anyway, and no legitimate
        // sender emits one; dropping here avoids waking every client
        // with an undecodable packet.
        if len < CaHeader::SIZE {
            continue;
        }

        let Ok(hdr) = CaHeader::from_bytes(&buf[..len]) else {
            continue;
        };

        let action = decode_datagram(&buf[..len], &hdr, src);
        if action.register {
            // C `register_new_client` rejects REPEATER_REGISTER from
            // non-AF_INET peers (repeater.cpp:364-366) and, for
            // non-loopback sources, requires `bind()` to the source
            // address to succeed (repeater.cpp:371-414, proving the
            // IP belongs to a local interface). The intent: the
            // repeater and its clients must be on the same host —
            // beacon fan-out from a remote peer would silently
            // expose PV existence to unauthorised observers via the
            // registered-clients list.
            //
            // We accept loopback OR any source IP that belongs to a
            // local interface (C bind-test compatibility,
            // `repeater.cpp::register_new_client` accepts a
            // non-loopback source if `bind()` to that address
            // succeeds locally). C still needs that second arm: at
            // R7.0.10 `caRepeaterRegistrationMessage` alternates the
            // registration destination by attempt number — loopback
            // on even attempts, `osiLocalAddr` (the first
            // non-loopback local address) on odd ones
            // (`udpiiu.cpp:494-515`) — so a registration legitimately
            // arrives from a non-loopback local address.
            if !is_local_source(src, diag) {
                tracing::warn!(
                    src = %src,
                    "caRepeater: REPEATER_REGISTER from non-local source rejected"
                );
                metrics::counter!("ca_repeater_register_non_loopback_rejects_total").increment(1);
                continue;
            }
            register_client(&mut clients, src, diag);
        }
        if let Some(data) = action.fanout {
            fan_out(&mut clients, src, &data);
        }
    }
}

/// Register with the repeater, first starting one as a background process,
/// the `ca-repeater-rs` beside the executable or on `PATH` (`spawn_daemon`),
/// when nothing holds its port (C `caStartRepeaterIfNotInstalled`,
/// `udpiiu.cpp:590-645`). A port held by anything, answering or not, starts
/// nothing. `repeater_port` is the client's single resolution of
/// `EPICS_CA_REPEATER_PORT` (C `udpiiu::repeaterPort`, `udpiiu.cpp:168`).
pub async fn ensure_repeater(repeater_port: u16) {
    if !repeater_installed(repeater_port) {
        // Off the reactor: the fork and the exec block.
        let _ = epics_base_rs::runtime::task::spawn_blocking(spawn_repeater).await;
        // Give it a moment to start, then register
        epics_base_rs::runtime::task::sleep(std::time::Duration::from_millis(50)).await;
    }
    let _ = try_register(repeater_port).await;
}

/// C's bind test (`udpiiu.cpp:600-615`): the port is taken only when a bind
/// to it fails with EADDRINUSE. A socket that cannot be made says nothing,
/// another bind failure is reported, and neither is a repeater.
fn repeater_installed(port: u16) -> bool {
    use socket2::{Domain, Protocol, Socket, Type};
    let Ok(sock) = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)) else {
        return false;
    };
    let any: socket2::SockAddr = SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, port).into();
    match sock.bind(&any) {
        Ok(()) => false,
        Err(e) if e.kind() == io::ErrorKind::AddrInUse => true,
        Err(_) => {
            epics_base_rs::stderr_println!("caStartRepeaterIfNotInstalled () : bind failed");
            false
        }
    }
}

/// Send a REPEATER_REGISTER to localhost:5065 and wait for CONFIRM.
async fn try_register(repeater_port: u16) -> Result<(), ()> {
    let socket = UdpSocket::bind("0.0.0.0:0").await.map_err(|_| ())?;
    // SO_RXQ_OVFL opt-in for diagnostic parity with the long-running
    // repeater; the brief CONFIRM wait below ignores the counter
    // (just one packet expected) but enables it so any future reuse
    // of this socket inherits the same diagnostic surface. No-op
    // on non-Linux.
    let _ = epics_base_rs::net::enable_so_rxq_ovfl_for_socket(&socket);

    let local_ip = match socket.local_addr().ok() {
        Some(SocketAddr::V4(v4)) => *v4.ip(),
        _ => Ipv4Addr::LOCALHOST,
    };

    let mut hdr = CaHeader::new(CA_PROTO_REPEATER_REGISTER);
    hdr.available = u32::from_be_bytes(local_ip.octets());

    // Client REGISTER target: the port the caller resolved once (C
    // `udpiiu::repeaterPort`, `udpiiu.cpp:168`), so the register attempt
    // and the daemon bind agree and a misconfigured value is diagnosed
    // once per process rather than once per attempt.
    let repeater_addr = SocketAddrV4::new(Ipv4Addr::LOCALHOST, repeater_port);
    socket
        .send_to(&hdr.to_bytes(), repeater_addr)
        .await
        .map_err(|_| ())?;

    // Wait for confirm with short timeout
    let mut buf = [0u8; 64];
    let result = tokio::time::timeout(std::time::Duration::from_millis(200), async {
        loop {
            let (len, _, _drops) =
                epics_base_rs::net::recv_from_with_drop_count_socket(&socket, &mut buf)
                    .await
                    .map_err(|_| ())?;
            if len >= CaHeader::SIZE {
                if let Ok(resp) = CaHeader::from_bytes(&buf[..len]) {
                    if resp.cmmd == CA_PROTO_REPEATER_CONFIRM {
                        return Ok::<(), ()>(());
                    }
                }
            }
        }
    })
    .await;

    match result {
        Ok(Ok(())) => Ok(()),
        _ => Err(()),
    }
}

/// Spawn the repeater as a detached background process (C
/// `caStartRepeaterIfNotInstalled`, `udpiiu.cpp:634-645`), falling back to an
/// in-process repeater thread only when no daemon could be started.
fn spawn_repeater() {
    if spawn_daemon() {
        return;
    }

    // Fallback: run repeater in-process on a background thread.
    // This ensures beacon reception works even without the external binary.
    // C `udpiiu.cpp:639`: its own name and band, not the calling thread's.
    use epics_base_rs::runtime::task::{StackSizeClass, ThreadPriority, spawn_dedicated_thread};
    let started = spawn_dedicated_thread(
        "CAC-repeater".to_string(),
        ThreadPriority::Low,
        StackSizeClass::Medium,
        || {
            // C's in-process fallback is `caRepeaterThread` (`repeater.cpp:632`),
            // which registers with the watchdog before entering `ca_repeater()`.
            // Unbounded: the loop parks on `recv_from`, and a host with no CA
            // traffic is quiet rather than wedged.
            let _watched = epics_base_rs::runtime::taskwd::taskwd_insert(
                "CAC-repeater",
                epics_base_rs::runtime::taskwd::CheckIn::Unbounded,
                None,
            );
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .expect("repeater runtime");
            let _ = rt.block_on(run_repeater());
        },
    );
    if started.is_err() {
        epics_base_rs::stderr_println!(
            "caStartRepeaterIfNotInstalled : unable to create CA repeater daemon thread"
        );
    }
}

/// Start the first [`repeater_candidates`] daemon that starts; false when
/// none does.
fn spawn_daemon() -> bool {
    let exe = std::env::current_exe().unwrap_or_default();
    repeater_candidates(&exe, epics_base_rs::runtime::env::get("PATH").as_deref())
        .iter()
        .any(|bin| spawn_detached(bin))
}

/// The `ca-repeater-rs` daemons a client tries, in order: the one beside its
/// executable, then each on `path`, as C's `osiSpawnDetachedProcess` runs
/// `caRepeater` from `PATH` (`execlp`, posix/osdProcess.c:143). The name
/// carries the platform executable suffix, `ca-repeater-rs.exe` on Windows.
fn repeater_candidates(
    exe: &std::path::Path,
    path: Option<&std::ffi::OsStr>,
) -> Vec<std::path::PathBuf> {
    let name = format!("ca-repeater-rs{}", std::env::consts::EXE_SUFFIX);
    exe.parent()
        .map(|dir| dir.join(&name))
        .into_iter()
        .chain(
            path.into_iter()
                .flat_map(std::env::split_paths)
                .map(|dir| dir.join(&name)),
        )
        .filter(|bin| bin.is_file())
        .collect()
}

/// The daemon `osiSpawnDetachedProcess` starts, with null stdio. It outlives
/// us, so a capturing ancestor's pipe it held (a shell `$(caput …)`, nextest)
/// would see no EOF until it exits.
///
/// Windows: no handle inherited, as C (WIN32/osdProcess.c:67-79). `Command`
/// passes every inheritable handle we hold, among them a pipe our own parent
/// gave us that is not our stdio.
#[cfg(windows)]
fn spawn_detached(bin: &std::path::Path) -> bool {
    use std::os::windows::ffi::OsStrExt;
    use std::ptr::null;
    use windows_sys::Win32::Foundation::{CloseHandle, FALSE};
    use windows_sys::Win32::System::Threading::{
        CREATE_NEW_PROCESS_GROUP, CreateProcessW, DETACHED_PROCESS, PROCESS_INFORMATION,
        STARTF_USESTDHANDLES, STARTUPINFOW,
    };

    let app: Vec<u16> = bin.as_os_str().encode_wide().chain([0]).collect();
    // argv[0], quoted for a path with spaces; CreateProcessW may write to it.
    let mut cmdline: Vec<u16> = "\""
        .encode_utf16()
        .chain(bin.as_os_str().encode_wide())
        .chain("\"\0".encode_utf16())
        .collect();
    // SAFETY: both are plain C structs, valid all-zero.
    let mut startup: STARTUPINFOW = unsafe { std::mem::zeroed() };
    let mut info: PROCESS_INFORMATION = unsafe { std::mem::zeroed() };
    startup.cb = std::mem::size_of::<STARTUPINFOW>() as u32;
    // Null standard handles, not our handle values copied unopened.
    startup.dwFlags = STARTF_USESTDHANDLES;
    // SAFETY: `app` and `cmdline` are NUL-terminated and outlive the call,
    // which reads `startup` and writes `info`.
    let created = unsafe {
        CreateProcessW(
            app.as_ptr(),
            cmdline.as_mut_ptr(),
            null(),
            null(),
            FALSE,
            CREATE_NEW_PROCESS_GROUP | DETACHED_PROCESS,
            null(),
            null(),
            &startup,
            &mut info,
        )
    };
    if created == 0 {
        return false;
    }
    // SAFETY: the call returned both handles to us; each is closed once.
    unsafe {
        CloseHandle(info.hProcess);
        CloseHandle(info.hThread);
    }
    true
}

/// Unix: every descriptor past stdio closes at exec, as C closes them
/// (posix/osdProcess.c:110-126); std marks its own CLOEXEC, not those our
/// parent left us. Marked rather than closed, so std's exec-error pipe works.
/// C walks every number up to the descriptor limit, which can be 2^30 and
/// which an older descriptor can be above; here only the open ones are marked.
/// On Linux the daemon starts on SCHED_OTHER, as C drops a client's
/// SCHED_FIFO before exec (posix/osdProcess.c:128-137).
///
/// The daemon is a grandchild: the child forks it and exits, and is reaped
/// here, so one that exits, as a daemon that loses the race for the port
/// does, is never left a zombie of ours. C forks once (posix/osdProcess.c:78)
/// and never waits.
#[cfg(not(windows))]
fn spawn_detached(bin: &std::path::Path) -> bool {
    use std::os::unix::process::CommandExt;
    use std::process::{Command, Stdio};
    let open: Vec<libc::c_int> = std::fs::read_dir(if cfg!(target_os = "linux") {
        "/proc/self/fd"
    } else {
        "/dev/fd"
    })
    .into_iter()
    .flatten()
    .filter_map(|entry| entry.ok()?.file_name().to_str()?.parse().ok())
    .filter(|&fd| fd > libc::STDERR_FILENO)
    .collect();
    let mut cmd = Command::new(bin);
    cmd.stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    // SAFETY: the hook runs in the single-threaded child and calls only
    // fork, _exit, close_range, fcntl and sched_setscheduler, on a list and
    // a parameter built before the fork.
    unsafe {
        #[cfg(target_os = "linux")]
        let other: libc::sched_param = std::mem::zeroed();
        cmd.pre_exec(move || {
            match libc::fork() {
                -1 => return Err(io::Error::last_os_error()),
                0 => {}
                _ => libc::_exit(0),
            }
            // Marks one that another thread opened after the listing too.
            // Linux before 5.11 refuses it.
            #[cfg(target_os = "linux")]
            libc::syscall(
                libc::SYS_close_range,
                libc::STDERR_FILENO as libc::c_uint + 1,
                libc::c_uint::MAX,
                libc::CLOSE_RANGE_CLOEXEC,
            );
            for &fd in &open {
                libc::fcntl(fd, libc::F_SETFD, libc::FD_CLOEXEC);
            }
            #[cfg(target_os = "linux")]
            libc::sched_setscheduler(0, libc::SCHED_OTHER, &other);
            Ok(())
        });
    }
    match cmd.spawn() {
        Ok(mut child) => {
            let _ = child.wait();
            true
        }
        Err(_) => false,
    }
}

/// C reports a bind-test socket it cannot create exactly once
/// (`repeater.cpp:372-388`, the `static bool init`), so an exhausted fd
/// table gives one line rather than one per registration datagram.
static BIND_TEST_SOCKET_REPORTED: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);

/// C `repeater.cpp::register_new_client` accepts a registration
/// when the source IP is loopback OR when `bind()` to that address
/// succeeds locally (the 3.13-era compatibility quirk that allows
/// clients which alternate between loopback and the first non-
/// loopback interface). Pre-fix Rust simplified to loopback-only.
///
/// C splits the probe into two steps that mean different things: making
/// the test socket (`makeSocket(PORT_ANY, true, …)` — a failure is
/// reported on stderr, `:388-393`) and binding it to the source address
/// (a failure is the answer "not a local address", and is silent,
/// `:416-419`). The port had one `StdUdpSocket::bind(…).is_ok()`, so a
/// host out of file descriptors rejected every registration and said
/// nothing. Keep C's two steps — but a socket per probe, not C's single
/// re-bound `static testSock`, which cannot take a second distinct
/// non-loopback source.
pub(crate) fn is_local_source(src: SocketAddr, diag: Diag) -> bool {
    use std::sync::atomic::Ordering;

    if src.ip().is_loopback() {
        return true;
    }
    // C `register_new_client` rejects non-AF_INET (IPv6) explicitly.
    let SocketAddr::V4(v4) = src else {
        return false;
    };

    // `makeSocket(PORT_ANY, …)` returns before its `reuseAddr` block, so
    // C sets no reuse option on this socket either.
    let sock = match socket2::Socket::new(
        socket2::Domain::IPV4,
        socket2::Type::DGRAM,
        Some(socket2::Protocol::UDP),
    ) {
        Ok(sock) => sock,
        Err(e) => {
            if !BIND_TEST_SOCKET_REPORTED.swap(true, Ordering::Relaxed) {
                diag.stderr(format_args!(
                    "{C_FILE}: Unable to create repeater bind test socket because \"{}\"",
                    sock_err_string(&e)
                ));
            }
            return false;
        }
    };
    let probe: socket2::SockAddr = SocketAddrV4::new(*v4.ip(), 0).into();
    sock.bind(&probe).is_ok()
}

#[cfg(all(test, windows))]
mod windows_tests {
    /// A start that fails falls back to the in-process repeater, which no
    /// leak check tells apart from the daemon.
    #[test]
    fn a_detached_start_with_no_inherited_handle_runs_the_program() {
        let root = std::env::var_os("SystemRoot").expect("SystemRoot");
        let whoami = std::path::Path::new(&root).join(r"System32\whoami.exe");
        assert!(super::spawn_detached(&whoami));
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    /// fd 1 / fd 2 capture for the two daemon tests below.
    ///
    /// It sits beside its callers.  It lived in `repeater_clients` while both
    /// modules carried the same target gate; once `repeater` narrowed to
    /// `tokio_backend` the borrow ran the wrong way — the module that compiles
    /// away first is this one, so a helper left over there is stranded with no
    /// caller at all.
    ///
    /// Gated once, on the tests module. `capture_streams` redirects this
    /// process's fds 1 and 2, so it is unix-only, and every test here goes
    /// through it. Carrying the `#[cfg]` on the function instead left the
    /// module inhabited on Windows and an ungated `use` of a name that was
    /// configured out (E0432); carrying it per item left the module's
    /// `use super::*` with nothing to feed there.
    mod stream_capture {
        /// Run `f` with fd 1 and fd 2 sent to files, and return what each
        /// received. The caller runs in a process of its own
        /// ([`own_process::rerun_with_env`]): the fds are the process's.
        ///
        /// WHICH stream a `repeater.cpp` diagnostic takes is half of what this
        /// module got wrong: `debugPrintf` is `::printf` (stdout) wherever the
        /// facility is compiled in — `#define DEBUG` before `iocinf.h`, added
        /// post-R7.0.10 in `e271752158dd` — while the port emitted every line
        /// on stderr. Asserting the bytes alone would not have caught that, so
        /// the tests assert the stream too. The other half was WHETHER it takes
        /// one at all; `repeater_is_silent_at_debug_zero` covers that.
        pub(crate) fn capture_streams<F: FnOnce() -> R, R>(f: F) -> (R, String, String) {
            let out = own_process::FdCapture::new(1);
            let err = own_process::FdCapture::new(2);
            let value = f();
            (value, out.finish(), err.finish())
        }
    }

    /// C `repeater.cpp:505-510`: a repeater that loses the race for the
    /// port says so with a `debugPrintf` — stdout — and then returns. The
    /// port propagated a bare `AddrInUse` instead, which `caget-rs`'s
    /// in-process fallback discards with `let _ =`. The line needs `-d`:
    /// C leaves this site outside any `if (debug)`, but the facility is
    /// shut at level 0 either way, so the test asserts both halves.
    // RTEMS-EXEC-MODEL-ALLOW(1): builds and enters its own current-thread
    // runtime rather than taking an ambient one; green on the exec
    // backend.
    #[test]
    fn second_repeater_says_one_is_already_running_on_stdout() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        // Hold the port so the daemon's exclusive bind must fail.
        let held = StdUdpSocket::bind("0.0.0.0:0").expect("hold bind");
        let port = held.local_addr().expect("hold addr").port();
        // SAFETY: nothing that reads the environment has started yet.
        unsafe { own_process::set_in_own_process("EPICS_CA_REPEATER_PORT", port.to_string()) };

        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("test runtime");

        let (quiet, quiet_out, _) =
            stream_capture::capture_streams(|| rt.block_on(run_repeater_with_debug(0)));
        assert!(quiet.is_ok(), "a lost bind race is not an error: {quiet:?}");
        assert!(
            quiet_out.is_empty(),
            "the `debugPrintf` facility is shut at debug 0 — a CA client tool \
             runs this repeater in-process, so its stdout must stay clean; \
             got {quiet_out:?}"
        );

        let (result, out, err) =
            stream_capture::capture_streams(|| rt.block_on(run_repeater_with_debug(1)));

        assert!(
            result.is_ok(),
            "C returns from its void `ca_repeater` after reporting; the port \
             must not hand the bind error up instead: {result:?}"
        );
        let line = "CA Repeater: Exiting, a repeater is already running";
        assert!(
            out.lines().any(|l| l == line),
            "stdout must carry {line:?} verbatim; got {out:?}"
        );
        assert!(
            !err.contains(line),
            "the line is a `debugPrintf`, i.e. C `::printf`; got stderr {err:?}"
        );
        drop(held);
    }

    /// A `run_repeater_with_debug(debug)` on a port nothing else holds, sent
    /// REGISTERs until it CONFIRMs, with the streams that one daemon wrote and
    /// the registered client's port.
    ///
    /// The daemon's port is leased, but a program can still bind it by name,
    /// after which the daemon's exclusive bind loses and it returns
    /// (`repeater.cpp:505-510`). That daemon finishing before any CONFIRM is
    /// the lost bind, and the attempt is made again on a fresh port.
    ///
    /// `verifyClients` bind-tests the client's port, and C's order is
    /// confirm-then-sweep (`repeater.cpp:443-476`) — so the socket stays open
    /// past the CONFIRM, for 250 ms in which the sweep prints its line.
    // RTEMS-EXEC-MODEL-ALLOW(1): the runtime both callers share; the
    // module is tokio_backend-only (lib.rs), so it never builds on the
    // exec backend.
    fn registered_repeater(debug: u8) -> (bool, String, String, u16) {
        use std::sync::Arc;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::time::{Duration, Instant};

        let client = Arc::new(StdUdpSocket::bind("0.0.0.0:0").expect("client bind"));
        client
            .set_read_timeout(Some(Duration::from_millis(200)))
            .expect("client read timeout");
        let client_port = client.local_addr().expect("client addr").port();

        for _ in 0..5 {
            let held = named_port::HeldPort::udp();
            let free_port = held.port;
            // `run_repeater_with_debug` binds `repeater_port()`, C
            // `envGetInetPortConfigParam(&EPICS_CA_REPEATER_PORT, …)`, so this
            // is the only way to keep the test off a host repeater on 5065.
            // SAFETY: no other thread runs: the last attempt's runtime was
            // dropped, which joined its threads, and this one is built below.
            unsafe {
                own_process::set_in_own_process("EPICS_CA_REPEATER_PORT", free_port.to_string())
            };
            let rt = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("test runtime");

            let (attempt, out, err) = stream_capture::capture_streams(|| {
                let client = Arc::clone(&client);
                rt.block_on(async move {
                    let mut repeater = tokio::spawn(run_repeater_with_debug(debug));
                    let stop = Arc::new(AtomicBool::new(false));
                    let stopped = Arc::clone(&stop);
                    // Re-send until the CONFIRM arrives: the first REGISTER
                    // can predate the daemon's bind, and a lost datagram must
                    // not turn into a flake.
                    let mut confirm = tokio::task::spawn_blocking(move || {
                        let register = CaHeader::new(CA_PROTO_REPEATER_REGISTER).to_bytes();
                        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(
                            Duration::from_secs(5),
                        );
                        let mut buf = [0u8; 64];
                        while Instant::now() < deadline && !stopped.load(Ordering::Relaxed) {
                            let _ = client.send_to(&register, ("127.0.0.1", free_port));
                            if let Ok((n, _)) = client.recv_from(&mut buf)
                                && n >= CaHeader::SIZE
                                && let Ok(h) = CaHeader::from_bytes(&buf[..n])
                                && h.cmmd == CA_PROTO_REPEATER_CONFIRM
                            {
                                return true;
                            }
                        }
                        false
                    });
                    tokio::select! {
                        // Stopped before the next attempt, whose CONFIRM it
                        // would otherwise read off the shared client.
                        _ = &mut repeater => {
                            stop.store(true, Ordering::Relaxed);
                            let _ = confirm.await;
                            None
                        }
                        confirmed = &mut confirm => {
                            tokio::time::sleep(Duration::from_millis(250)).await;
                            repeater.abort();
                            Some(confirmed.unwrap_or(false))
                        }
                    }
                })
            });
            if let Some(confirmed) = attempt {
                return (confirmed, out, err, client_port);
            }
        }
        panic!("the repeater lost its port bind five times");
    }

    /// A lookup of the beacon list that never ends holds back its multicast
    /// groups and no client; once it ends, the groups are joined.
    #[test]
    fn a_client_is_confirmed_while_the_beacon_list_is_looked_up() {
        // The name is not looked up: the test gives the groups.
        if own_process::rerun_with_env(&[("EPICS_CAS_BEACON_ADDR_LIST", "slow.invalid")]) {
            return;
        }
        use std::sync::mpsc;
        use std::time::{Duration, Instant};
        let deadline =
            || epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);

        let client = StdUdpSocket::bind("0.0.0.0:0").expect("client bind");
        let (_lease, (_rt, answer, port)) =
            named_port::on_a_named_port_from(named_port::HeldPort::udp, |port| {
                // SAFETY: no other thread runs: a daemon that lost its bind
                // started none, and its runtime was dropped.
                unsafe {
                    own_process::set_in_own_process("EPICS_CA_REPEATER_PORT", port.to_string())
                };
                // RTEMS-EXEC-MODEL-ALLOW(1): the module is tokio_backend-only
                // (lib.rs), so it never builds on the exec backend.
                let rt = tokio::runtime::Builder::new_multi_thread()
                    .worker_threads(1)
                    .enable_all()
                    .build()
                    .expect("test runtime");
                let (answer, answered) = mpsc::channel::<Vec<SocketAddrV4>>();
                let daemon = rt.spawn(run(0, move |_, _, _| answered.recv().unwrap_or_default()));

                let register = CaHeader::new(CA_PROTO_REPEATER_REGISTER).to_bytes();
                let mut buf = [0u8; 64];
                let deadline = deadline();
                while Instant::now() < deadline {
                    client
                        .set_read_timeout(Some(Duration::from_millis(50)))
                        .expect("client read timeout");
                    let _ = client.send_to(&register, ("127.0.0.1", port));
                    if let Ok((n, _)) = client.recv_from(&mut buf)
                        && CaHeader::from_bytes(&buf[..n])
                            .is_ok_and(|h| h.cmmd == CA_PROTO_REPEATER_CONFIRM)
                    {
                        return Some((rt, answer, port));
                    }
                    if daemon.is_finished() {
                        return None;
                    }
                }
                panic!("no CONFIRM while the beacon list is looked up");
            });

        // Joined twice, so that the second join tells of the first.
        let mut errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let group = SocketAddrV4::new(Ipv4Addr::new(224, 0, 2, 9), port);
        answer.send(vec![group, group]).expect("the lookup waits");
        let joined = format!("caR: Socket mcast join to {group} failed: ");
        let deadline = deadline();
        while !errlog.lines().iter().any(|l| l.starts_with(&joined)) {
            assert!(Instant::now() < deadline, "the group was not joined");
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    /// The `debugPrintf` facility is shut at debug 0, on the path where
    /// that matters: a full registration, which fires the banner, `New
    /// client on port %u` and `Verified %u active clients` — the three
    /// lines the sibling test reads at `-d 1`.
    ///
    /// `ensure_repeater` runs this daemon on a background thread inside
    /// whichever CA client tool could not find a `caRepeater` binary, so
    /// anything it writes to stdout is written into that tool's data
    /// channel. C never does: at R7.0.10 `repeater.cpp` defines no
    /// `DEBUG` and the macro expands to nothing, and after
    /// `e271752158dd` `caRepeater.cpp` `dup2`s stdout to `/dev/null`
    /// unless `-d`/`-v`. C's `fprintf(stderr, …)` sites are ungated and
    /// stay ungated here, so only stdout is asserted.
    #[test]
    fn repeater_is_silent_at_debug_zero() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (confirmed, out, err, _) = registered_repeater(0);

        assert!(
            confirmed,
            "the repeater never confirmed the registration; captured stdout \
             {out:?} stderr {err:?}"
        );
        assert!(
            out.is_empty(),
            "a repeater at debug 0 must write nothing to stdout — it shares \
             one with the CA client tool that started it; got {out:?}"
        );
    }

    /// The bytes and the stream of three `repeater.cpp` diagnostics, taken
    /// off a live `run_repeater_with_debug` at `-d 1` — at level 0 the
    /// facility is shut, which `repeater_is_silent_at_debug_zero` covers.
    ///
    /// * `CA Repeater: Attached and initialized` — `repeater.cpp:571`, a
    ///   `debugPrintf` inside no `if (debug)`. The port put it on stderr.
    /// * `New client on port %u` — `repeater.cpp:133`, the `repeaterClient`
    ///   constructor, `#ifdef DEBUG` at the pin and `if (debug)` after
    ///   `e271752158dd`.
    /// * `Verified %u active clients` — post-pin, added by `e271752158dd`
    ///   at the tail of `verifyClients` (`repeater.cpp:310-325` at
    ///   R7.0.10), and that is the only function in the file that prints
    ///   it; the port also printed it from `fanOut` and from a
    ///   registration wrapper.
    #[test]
    fn repeater_diagnostics_carry_c_bytes_on_c_streams() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let (confirmed, out, err, client_port) = registered_repeater(1);

        assert!(
            confirmed,
            "the repeater never confirmed the registration; captured stdout {out:?} stderr {err:?}"
        );

        let banner = "CA Repeater: Attached and initialized";
        let new_client = format!("New client on port {client_port}");
        let verified = "Verified 1 active clients";

        for line in [banner, new_client.as_str(), verified] {
            assert!(
                out.lines().any(|l| l == line),
                "stdout must carry {line:?} verbatim; got {out:?}"
            );
            assert!(
                !err.contains(line),
                "{line:?} is a `debugPrintf`, i.e. C `::printf` — it must not \
                 reach stderr; got {err:?}"
            );
        }
    }

    /// Whether a daemon started while this process holds a pipe's write end,
    /// inheritable and at `lowest` or above, keeps it from reading EOF once
    /// this process has closed it.
    fn a_daemon_holds_a_pipe_from(lowest: libc::c_int, limit: Option<libc::rlim_t>) -> bool {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let daemon = dir.path().join("daemon");
        std::fs::write(&daemon, "#!/bin/sh\nexec sleep 3\n").unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();

        let mut fds = [0; 2];
        // SAFETY: `fds` has room for both ends; pipe(2) leaves them
        // inheritable, as F_DUPFD does. `nofile` is a plain C struct, valid
        // all-zero.
        let write = unsafe {
            assert_eq!(libc::pipe(fds.as_mut_ptr()), 0);
            let write = libc::fcntl(fds[1], libc::F_DUPFD, lowest);
            assert!(write >= lowest, "{}", io::Error::last_os_error());
            libc::close(fds[1]);
            if let Some(limit) = limit {
                let mut nofile: libc::rlimit = std::mem::zeroed();
                assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut nofile), 0);
                nofile.rlim_cur = limit;
                assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &nofile), 0);
            }
            write
        };
        assert!(spawn_detached(&daemon));
        let mut hup = libc::pollfd {
            fd: fds[0],
            events: libc::POLLIN,
            revents: 0,
        };
        // SAFETY: both fds are ours; `hup` is one valid pollfd.
        unsafe {
            libc::close(write);
            let ready = libc::poll(&mut hup, 1, 1000);
            assert!(ready >= 0, "{}", io::Error::last_os_error());
            libc::close(fds[0]);
            ready == 0
        }
    }

    /// A pipe our parent left us without CLOEXEC reads EOF once we close it,
    /// though the daemon outlives us. In a process of its own, where no
    /// other test's child can inherit the write end.
    #[test]
    fn a_detached_daemon_holds_no_descriptor_past_stdio() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        assert!(!a_daemon_holds_a_pipe_from(3, None));
    }

    /// Nor one above the descriptor limit, which was lowered after it opened.
    #[test]
    fn a_detached_daemon_holds_no_descriptor_above_the_limit() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        assert!(!a_daemon_holds_a_pipe_from(200, Some(100)));
    }

    /// A daemon that exits at once, as one that loses the race for a free
    /// port does, leaves no child of ours to reap once `spawn_detached`
    /// returns. In a process of its own, where no other test has a child.
    #[test]
    fn a_detached_daemon_leaves_no_child_to_reap() {
        use std::os::unix::fs::PermissionsExt;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let daemon = dir.path().join("daemon");
        std::fs::write(&daemon, "#!/bin/sh\n").unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();

        assert!(spawn_detached(&daemon));
        // SAFETY: waitpid accepts a null status pointer.
        let left = unsafe { libc::waitpid(-1, std::ptr::null_mut(), libc::WNOHANG) };
        assert!(
            left == -1 && io::Error::last_os_error().raw_os_error() == Some(libc::ECHILD),
            "spawn_detached left a child to reap ({left})"
        );
    }

    /// A repeater port something holds starts no daemon, though nothing there
    /// confirms a registration: C's bind test finds it taken
    /// (`udpiiu.cpp:600-626`). A daemon `ensure_repeater` starts has been
    /// exec'd when it returns, so its command line is listed by then; it
    /// stays, reading a FIFO this process holds open, until the test ends.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_held_repeater_port_starts_no_daemon() {
        use std::os::unix::ffi::OsStrExt;
        use std::os::unix::fs::PermissionsExt;
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let exe = std::env::current_exe().unwrap();
        assert!(
            !exe.with_file_name("ca-repeater-rs").exists(),
            "a sibling would take the daemon arm"
        );
        let dir = tempfile::tempdir().unwrap();
        let fifo = dir.path().join("hold");
        let c_fifo = std::ffi::CString::new(fifo.as_os_str().as_bytes()).unwrap();
        // SAFETY: a NUL-terminated path.
        assert_eq!(unsafe { libc::mkfifo(c_fifo.as_ptr(), 0o600) }, 0);
        let hold = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&fifo)
            .unwrap();
        let daemon = dir.path().join("ca-repeater-rs");
        std::fs::write(
            &daemon,
            format!("#!/bin/sh\nread _ < '{}'\n", fifo.display()),
        )
        .unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("PATH", dir.path()) };

        let held = StdUdpSocket::bind("127.0.0.1:0").expect("hold a port");
        let port = held.local_addr().unwrap().port();
        // RTEMS-EXEC-MODEL-ALLOW(1): the module is tokio_backend-only
        // (lib.rs), so it never builds on the exec backend.
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("client runtime");
        rt.block_on(ensure_repeater(port));

        let started: Vec<_> = std::fs::read_dir("/proc")
            .unwrap()
            .filter_map(|entry| {
                let entry = entry.ok()?;
                let cmdline = std::fs::read(entry.path().join("cmdline")).ok()?;
                cmdline
                    .split(|&b| b == 0)
                    .any(|arg| arg == daemon.as_os_str().as_bytes())
                    .then(|| entry.file_name())
            })
            .collect();
        drop(hold);
        assert!(started.is_empty(), "a held port started daemon {started:?}");
    }

    /// With no daemon binary that starts, C starts the repeater on a thread
    /// `epicsThreadShowAll` lists as `CAC-repeater` at `epicsThreadPriorityLow`,
    /// 10 (`udpiiu.cpp:639`), whatever thread the client called from. The
    /// `ca-repeater-rs` on `PATH` here is one that cannot start.
    #[test]
    fn the_in_process_repeater_is_listed_as_cac_repeater_at_low() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use std::time::{Duration, Instant};
        let exe = std::env::current_exe().unwrap();
        let daemon = exe.with_file_name(format!("ca-repeater-rs{}", std::env::consts::EXE_SUFFIX));
        assert!(
            !daemon.exists(),
            "a sibling {daemon:?} would take the daemon arm"
        );
        let path = tempfile::tempdir().unwrap();
        std::fs::write(path.path().join("ca-repeater-rs"), "#!/bin/sh\n").unwrap();
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("PATH", path.path()) };
        assert_eq!(
            repeater_candidates(&exe, Some(path.path().as_os_str())).len(),
            1
        );
        // A program can bind, or answer on, the leased port by name before
        // this one's repeater binds it; a fresh port is a fresh attempt.
        for _ in 0..5 {
            let held = named_port::HeldPort::udp();
            let port = held.port;
            // SAFETY: besides libtest's, the only threads are ones an earlier
            // attempt left, which read no environment: taskwd's watchdog,
            // from its CAC-repeater, and the callback bands and cbTimer, from
            // the wall-clock leg of ensure_repeater's sleep. The last
            // attempt's runtime was dropped, which joined its threads, and
            // its repeater thread ended.
            unsafe { own_process::set_in_own_process("EPICS_CA_REPEATER_PORT", port.to_string()) };
            // RTEMS-EXEC-MODEL-ALLOW(1): the module is tokio_backend-only
            // (lib.rs), so it never builds on the exec backend.
            let rt = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("client runtime");

            rt.block_on(ensure_repeater(port));

            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while Instant::now() < deadline {
                if let Some(row) = epics_base_rs::runtime::task::thread_by_name("CAC-repeater")
                    && rt.block_on(try_register(port)).is_ok()
                {
                    assert_eq!(row.epics_priority(), 10, "epicsThreadPriorityLow");
                    return;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            drop(rt);
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            while epics_base_rs::runtime::task::thread_by_name("CAC-repeater").is_some() {
                assert!(
                    Instant::now() < deadline,
                    "the last attempt's CAC-repeater thread still runs"
                );
                std::thread::sleep(Duration::from_millis(10));
            }
        }
        panic!("no CAC-repeater thread is listed and serving registrations");
    }

    /// The daemons tried are the one beside the executable, then each on
    /// `PATH` in order, skipping a directory without one.
    #[test]
    fn the_sibling_daemon_comes_before_the_ones_on_path() {
        let root = tempfile::tempdir().unwrap();
        let [bin, empty, first, second] =
            ["bin", "empty", "first", "second"].map(|d| root.path().join(d));
        for dir in [&bin, &empty, &first, &second] {
            std::fs::create_dir(dir).unwrap();
        }
        for dir in [&bin, &first, &second] {
            std::fs::write(dir.join("ca-repeater-rs"), "").unwrap();
        }
        let exe = bin.join("client");
        let path = std::env::join_paths([&empty, &first, &second]).unwrap();
        let daemon = |dir: &std::path::Path| dir.join("ca-repeater-rs");
        assert_eq!(
            repeater_candidates(&exe, Some(&path)),
            [daemon(&bin), daemon(&first), daemon(&second)]
        );
        assert_eq!(
            repeater_candidates(&empty.join("client"), Some(&path)),
            [daemon(&first), daemon(&second)]
        );
        assert!(repeater_candidates(&empty.join("client"), None).is_empty());
    }

    /// C runs `caRepeater` from `PATH`: with none beside the executable, the
    /// client starts the `ca-repeater-rs` on `PATH`, not its thread.
    #[test]
    fn a_client_starts_the_daemon_on_path() {
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        use std::os::unix::fs::PermissionsExt;
        let exe = std::env::current_exe().unwrap();
        assert!(
            !exe.with_file_name("ca-repeater-rs").exists(),
            "a sibling would take the daemon arm"
        );
        let empty = tempfile::tempdir().unwrap();
        let dir = tempfile::tempdir().unwrap();
        let started = dir.path().join("started");
        let daemon = dir.path().join("ca-repeater-rs");
        std::fs::write(&daemon, format!("#!/bin/sh\n: > '{}'\n", started.display())).unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();
        let path = std::env::join_paths([empty.path(), dir.path()]).unwrap();
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe { own_process::set_in_own_process("PATH", &path) };

        assert!(spawn_daemon(), "the daemon on PATH did not start");
        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        while !started.exists() {
            assert!(
                std::time::Instant::now() < deadline,
                "the daemon on PATH never ran"
            );
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }

    /// A client thread on SCHED_FIFO starts the daemon on SCHED_OTHER.
    /// Excluded from `profile.ci` by name: it fails, not skips, where the
    /// process may not have SCHED_FIFO.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_daemon_started_from_a_fifo_thread_runs_sched_other() {
        use std::os::unix::fs::PermissionsExt;
        let dir = tempfile::tempdir().unwrap();
        let out = dir.path().join("policy");
        let daemon = dir.path().join("daemon");
        // Field 41 of /proc/<pid>/stat is the policy: 0 SCHED_OTHER, 1 SCHED_FIFO.
        std::fs::write(
            &daemon,
            format!(
                "#!/bin/sh\ncut -d' ' -f41 /proc/$$/stat > '{0}.tmp' && mv '{0}.tmp' '{0}'\n",
                out.display()
            ),
        )
        .unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();

        let (fifo, spawned) = std::thread::spawn(move || {
            // SAFETY: a plain C struct, valid all-zero.
            let mut param: libc::sched_param = unsafe { std::mem::zeroed() };
            param.sched_priority = 1;
            // SAFETY: this thread, with a stack-local param.
            let fifo = unsafe {
                libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param)
            };
            (fifo, fifo == 0 && spawn_detached(&daemon))
        })
        .join()
        .unwrap();
        assert_eq!(
            fifo, 0,
            "this pin needs root or a non-zero RLIMIT_RTPRIO; without it the reset is unverified"
        );
        assert!(spawned);

        let deadline = epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
        let policy = loop {
            if let Ok(policy) = std::fs::read_to_string(&out) {
                break policy;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the daemon never reported its policy"
            );
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        assert_eq!(
            policy.trim(),
            "0",
            "the daemon must run SCHED_OTHER (0), not the client's SCHED_FIFO (1)"
        );
    }

    /// A client created on a current-thread runtime starts the repeater
    /// daemon while that runtime's other tasks keep running. The daemon's
    /// exec waits for the lease this process holds on its file, which one of
    /// those tasks gives up; the kernel takes it by itself only after 45 s
    /// (`/proc/sys/fs/lease-break-time`). Linux only, as leases are.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_client_runtime_keeps_running_while_the_daemon_starts() {
        use std::os::fd::AsRawFd;
        use std::os::unix::fs::PermissionsExt;
        use std::time::{Duration, Instant};
        if own_process::rerun_with_env::<&str>(&[]) {
            return;
        }
        let exe = std::env::current_exe().unwrap();
        assert!(
            !exe.with_file_name("ca-repeater-rs").exists(),
            "a sibling would take the daemon arm"
        );
        let dir = tempfile::tempdir().unwrap();
        let daemon = dir.path().join("ca-repeater-rs");
        std::fs::write(&daemon, "#!/bin/sh\n").unwrap();
        std::fs::set_permissions(&daemon, std::fs::Permissions::from_mode(0o755)).unwrap();
        let leased = std::fs::File::open(&daemon).unwrap();
        // SAFETY: a descriptor `leased` owns. SIGIO, which asks for the lease
        // back, would end this process.
        unsafe {
            libc::signal(libc::SIGIO, libc::SIG_IGN);
            let took = libc::fcntl(leased.as_raw_fd(), libc::F_SETLEASE, libc::F_WRLCK);
            assert_eq!(took, 0, "{}", io::Error::last_os_error());
        }

        let held = named_port::HeldPort::udp();
        let port = held.port;
        // SAFETY: the only other thread is libtest's, waiting for this test.
        unsafe {
            own_process::set_in_own_process("PATH", dir.path());
            own_process::set_in_own_process("EPICS_CA_REPEATER_PORT", port.to_string());
            own_process::set_in_own_process("EPICS_CA_ADDR_LIST", "");
            own_process::set_in_own_process("EPICS_CA_AUTO_ADDR_LIST", "NO");
        }
        // RTEMS-EXEC-MODEL-ALLOW(1): the module is tokio_backend-only
        // (lib.rs), so it never builds on the exec backend.
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("client runtime");
        let longest = rt.block_on(async {
            let deadline =
                epics_libcom_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let mut longest = Duration::ZERO;
            let mut last = Instant::now();
            let _client = crate::client::CaClient::new().await.expect("CA client");
            loop {
                // SAFETY: a descriptor `leased` owns.
                let lease = unsafe { libc::fcntl(leased.as_raw_fd(), libc::F_GETLEASE) };
                if lease != libc::F_WRLCK {
                    break;
                }
                assert!(last < deadline, "the client never started the daemon");
                tokio::time::sleep(Duration::from_millis(1)).await;
                longest = longest.max(last.elapsed());
                last = Instant::now();
            }
            // SAFETY: the same.
            unsafe { libc::fcntl(leased.as_raw_fd(), libc::F_SETLEASE, libc::F_UNLCK) };
            longest
        });
        assert!(
            longest < Duration::from_secs(20),
            "the client's runtime stood still for {longest:?} while the daemon started"
        );
    }
}
