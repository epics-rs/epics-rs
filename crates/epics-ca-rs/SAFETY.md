# Unsafe Code Audit

Every `unsafe` in `epics-ca-rs` (`src/`, `tests/`, `benches/`), with the
invariant it relies on and how that invariant is upheld. Audited
2026-12-02 against `rg 'unsafe' crates/epics-ca-rs`.

## Scope

This crate only. The `unsafe` of the crates it builds on
(`epics-base-rs`, `epics-libcom-rs`, `epics-rtems-boot`, `own-process`)
is theirs to account for; where a site here calls an `unsafe fn` of
theirs, the contract that fn states is given with the site. Third-party
`unsafe` is covered at the end.

## Category 1 — environment writes

Rust 2024 marks `std::env::set_var` and `remove_var` `unsafe`. Reads
and writes through `std::env` are ordered by std's environment lock; a
`getenv` inside the C library on another thread (glibc's resolver reads
`RES_OPTIONS`, `tzset` reads `TZ`) is not, and that race is the
unsafety.

No production write goes through a helper: each site below calls
`std::env::set_var` itself, and its context is what keeps it sound.

| Site | Writes | Context |
|------|--------|---------|
| `server::tcp::announce_tcp_port` | `RSRV_SERVER_PORT` | Server startup, from `bind_tcp_listeners` and `BlockingRsrvSockets::bind` once the listeners are bound. Other threads may already run (runtime workers, a client or database in the same process); only their `std::env` reads are ordered with the write. C's `rsrv_init` writes the variable at the same point with `epicsEnvSet` (`caservertask.c:594` at R7.0.10). |
| `bin/realtime-ca-ioc.rs`, `ioc::main` | `EPICS_CA_NAME_SERVERS`, `EPICS_CA_ADDR_LIST`, `EPICS_CA_AUTO_ADDR_LIST`, each only when unset; `bringup-probes` builds booted with no arguments | Entry thread, before the IOC build starts a thread. |
| `bin/realtime-ca-ioc.rs`, `ioc::main`, calling `epics_rtems_boot::boot_args::apply_boot_env` | the boot command line's assignments | Same thread and point. The `unsafe fn` requires that it run on the entry thread before anything has been spawned. |

Test code writes the environment through
`own_process::set_in_own_process`, which panics in any process other
than the one `own_process::rerun_with_env` started for the calling test
alone; its contract is that no thread of that process reads the
environment meanwhile except through `std::env`. Every `unsafe` call of
it in this crate's `#[cfg(test)]` modules and `tests/` relies on that
and nothing else. `own-process` is a dev-dependency, so production code
cannot reach it. One test-side write does not use it:

| Site | Writes | Context |
|------|--------|---------|
| `benches/end_to_end_bench.rs::point_addr_list_at` | `EPICS_CA_ADDR_LIST`, `EPICS_CA_AUTO_ADDR_LIST`, `EPICS_CA_SERVER_PORT` | After the bench's server runs on a multi-thread runtime and before its client is built; criterion runs one bench at a time in the process. Only `std::env` reads of the server are ordered with the write. |

## Category 2 — socket and process FFI

| Site | Calls | Invariant |
|------|-------|-----------|
| `client::transport::set_circuit_keepalive::set_opt` (RTEMS) | `setsockopt` | The fd is the caller's open `TcpStream`'s for the whole call; the value is a `c_int` that outlives it, passed with its size. |
| `server::blocking::set_reuse_opt` (unix) | `setsockopt` | The same, on the search socket being bound. |
| `server::blocking::bind_udp_search_socket` (unix) | `mem::zeroed::<sockaddr_in>`, `bind` | All-zero is a valid `sockaddr_in`; the length passed is its size. |
| `hostname::resolve_ptr` (unix and Windows) | `getnameinfo`, `CStr::from_ptr` | The `SockAddr` reports its own length; the buffer is 256 writable bytes; the name is read only after a 0 return, which leaves it NUL-terminated in the buffer. |
| `repeater::spawn_detached` (Windows) | `mem::zeroed` of `STARTUPINFOW` and `PROCESS_INFORMATION`, `CreateProcessW`, `CloseHandle` | Both structs are valid all-zero; the application name and command line are NUL-terminated and outlive the call; each returned handle is closed once. |
| `repeater::spawn_detached` (unix) | `CommandExt::pre_exec` | The hook runs in the forked child and calls only `fork`, `_exit`, `fcntl` on descriptors listed before the fork and, on Linux, `close_range` and `sched_setscheduler` with a `sched_param` built before the fork: no allocation, no lock. |
| `bin/ca-repeater-rs.rs::detach_stdio` (unix) | `open`, `dup2`, `close` | The path is NUL-terminated; the fd `open` returned is the one duplicated onto 0, 1 and 2, and is closed unless it is one of them. Called from `main` before the runtime starts. |

## Category 3 — thread-local client pointers

`server::current_client::client_initiating_current_thread` dereferences
the `*const [u8]` pair in the thread-local `CURRENT`. Only an `Attach`
writes it: `Attach::new` stores borrows of the `'a` that the
`Attach<'a>` cannot outlive, and its drop puts the previous pair back
on the same thread. `attached` makes one per poll. The slices are copied into
the returned `String` before the closure ends.

## Category 4 — test-only FFI

| Site | Calls | Invariant |
|------|-------|-----------|
| `client::transport::circuit_keepalive_tests::keepalive_of` (Linux) | `BorrowedFd::borrow_raw` on each `/proc/self/fd` entry | Only getsockname, getpeername and getsockopt are issued; an fd closed during the scan fails them, a reused one fails the address match. The borrow is not kept. |
| `tests/integration/the_ca_servers_set_tcp_nodelay_on_the_accepted_socket.rs::server_end_nodelay` | `BorrowedFd::borrow_raw` | Borrowed only for `try_clone_to_owned`; an fd that closed meanwhile fails the duplicate and is skipped. |
| `repeater_clients::tests::sock_err_string_renders_what_c_strerror_renders` | `CStr::from_ptr(strerror(..))` | Copied before anything else can call `strerror`. |
| `repeater::tests::a_daemon_holds_a_pipe_from` | `pipe`, `fcntl(F_DUPFD)`, `close`, `poll`, `getrlimit`, `setrlimit` | The test's own fds and one `pollfd`. Lowers the soft `RLIMIT_NOFILE`, process-wide, in a process `own_process::rerun_with_env` started for the test alone. |
| `repeater::tests::a_daemon_started_from_a_fifo_thread_runs_sched_other` | `mem::zeroed::<sched_param>`, `pthread_setschedparam` | The calling thread, with a stack-local param. |
| `repeater::tests::a_client_runtime_keeps_running_while_the_daemon_starts` | `signal(SIGIO, SIG_IGN)`, `fcntl(F_SETLEASE)`, `fcntl(F_GETLEASE)` | A lease on a file the test owns, through its open `File`; the signal disposition is process-wide, in a process `own_process::rerun_with_env` started for this test alone. |
| `server::blocking::tests::a_stop_with_no_descriptor_left_frees_the_port` | `setrlimit` | Lowers `RLIMIT_NOFILE` to 64 in a process `own_process::rerun_on_loopback` started for this test alone. |
| `server::delivery_alloc_tests::Counting` | `unsafe impl GlobalAlloc` | Every call is forwarded to `System` unchanged; the per-thread counter is a const-initialised `Cell`, which never allocates. It is the lib test binary's `#[global_allocator]`. |
| `tests/integration/ca_signal_exit.rs::spawn_child` and `::kill` | `CommandExt::pre_exec` running `signal(.., SIG_IGN)`; `kill` | `signal` is async-signal-safe; `kill` targets the test's own child. |
| `tests/integration/softioc_errlog_reports_lost_messages.rs::console_of_a_stalled_pass`, `tests/integration/softioc_a_ca_put_never_waits_on_the_console.rs::puts_past_a_stalled_console` | `fcntl(F_SETPIPE_SZ)` | On a pipe the test owns. |

## Out-of-scope third-party `unsafe`

These crates contain `unsafe` we trust without re-auditing:

- `tokio`, `tokio-rustls`, `rustls`, `socket2` — heavily used,
  audited by their maintainers, in lockstep with the Rust async
  ecosystem
- `hickory-resolver` / `hickory-client` — DNS plumbing
- `mdns-sd` — discovery primitives
- `ed25519-dalek` — Ed25519 crypto for cap_tokens / signed beacons
- `ring` (transitive via `rustls` and `hickory-proto`) — cryptographic
  primitives

If a CVE lands against any of these we treat it like any other dep
upgrade. No CI job runs `cargo audit`, so an advisory is caught only by
running it by hand.

## Maintenance

When adding new `unsafe`:

1. Add a `// SAFETY: …` comment at the call site explaining what
   invariants make the operation sound.
2. Add the site to its category above so this file remains a complete
   inventory of the crate.
3. Ask whether the unsafety can be avoided. If a safe equivalent
   exists (e.g. `std::os::fd::AsFd` instead of a raw fd dance), use
   it.
