# epics-tools-rs

Operational tooling for EPICS deployments — process supervisors, log/audit
dumpers, config validators.

First tenant: **`procserv`** — a pure-Rust port of
[`epics-modules/procServ`](https://github.com/epics-modules/procServ)
at `v2.8.0-50-ge106eb8`. PTY-based process supervisor with a multi-client
telnet console. It reads a command line as C `procServ` does, so wrapper
scripts and systemd units run with only the name of the binary changed.

Host platforms only, and `build.rs` owns that decision as an allowlist
(`PROCSERV_HOST_TARGETS`: linux, macos, the four BSDs, solaris, illumos,
cygwin) emitting one `cfg(procserv_host_platform)` — `cfg(unix)` cannot
tell "`libc` and `nix` are linked" from "there is a second process to
supervise behind `forkpty(3)`, with a controlling terminal on fd 0".
The two failures therefore differ:

- A unix target off the list (RTEMS — `fork(2)` is an `ENOSYS` stub
  there) is **refused at build time** with a `cargo::error` naming
  the reason. An image where the IOC *is* the system has no second
  process to supervise, so compiling the module away would hand an
  embedded consumer an empty API and imply the port is merely missing.
- On non-unix the module does compile away, so workspace builds keep
  succeeding, and `procserv-rs` exits 2 saying no Windows (ConPTY)
  backend exists yet — there the port is unwritten, not impossible.

C states the same restriction outside its code, as
`PROD_HOST = procServ` in its makefile.

## Modules

| module | C counterpart | what it is |
|---|---|---|
| `supervisor` | `procServ.cc` main loop + `SendToAll` | the client roster, the child handle and the restart tracker; every byte crosses it |
| `child` | `processFactory.cc` | the `forkpty(3)` child — `RLIMIT_CORE`, the `argv[0]`-vs-`--exec` split, the PTY master |
| `listener` | `acceptFactory.cc` | one accept task per bound listener, TCP and UNIX |
| `endpoint` | `acceptFactory.cc` spec parsing | one `-P`/`-l` spec string → one `Endpoint` |
| `client` | `clientFactory.cc` | a connected peer, its `readonly` flag and its mpsc |
| `console` | `procServ.cc:566-569` | the launching terminal joined to the party line in foreground mode |
| `outlet` | — | what waits for a terminal that does not read, and this process's stderr behind it |
| `telnet` | libtelnet | `IAC WILL ECHO` / `IAC DO LINEMODE`, and nothing else |
| `menu` | `clientItem::processInput` | the stateless command-key cascade |
| `messages` | procServ's `@@@` console text | every string ported byte-for-byte, so `manage-procs` and telnet front-ends still recognise the output |
| `restart` | `processFactoryNeedsRestart` | the 3-state restart mode; the sliding-window limiter itself is `epics_base_rs::runtime::supervise`, shared with `ca-gateway-rs` |
| `daemon` | `forkAndGo` | daemonize, and the signal handlers |
| `sidecar` | `openLogFile`, `writeInfoFile`, `writePidFile`, `setEnvVar` | the log, pid and info files, and the `PROCSERV_INFO` env contract |
| `config` | the flag set | `ProcServConfig` and its construction-time validation |
| `error` | — | `ProcServError` |

## Build

From the workspace root:

```bash
cargo build -p epics-tools-rs --release --bin procserv-rs
# binary: target/release/procserv-rs
```

The default features (`procserv`, `procserv-bin`) already pull in the
binary; no extra `--features` flag is needed. To use the library only
without the CLI dependency (`tracing-subscriber`):

```toml
[dependencies]
epics-tools-rs = { version = "0.36", default-features = false, features = ["procserv"] }
```

## Run

The command line is C's: `procserv-rs [options] -P <endpoint>... <command>
<args...>`, or `procserv-rs [options] <endpoint> <command> <args...>` when no
option names a control endpoint. Common shapes:

```bash
# Foreground, port 4051, supervising a softIoc
procserv-rs -f 4051 softIoc -d my.db

# Daemonized with log/pid/info files
procserv-rs -P 4051 \
    --logfile /var/log/ioc.log \
    --pidfile /var/run/ioc.pid \
    --info-file /var/run/ioc.info \
    --name myioc \
    -- softIoc -d my.db

# Bind to all interfaces (default is localhost only)
procserv-rs -f -P 4051 --allow -- softIoc -d my.db

# UNIX domain socket instead of TCP
procserv-rs -f --unixpath /tmp/ioc.sock -- softIoc -d my.db
```

The options end at the first argument that is not one, or at a `--`: what
follows, options included, is the child's. A long option may be shortened to
any beginning no other option shares, and the last of a repeated option holds,
except that each `-P` adds an endpoint. A usage error exits 1, and an endpoint
that cannot be bound exits with its errno (98 for a port in use).

### Flags

| Flag | Description | Default |
|---|---|---|
| `-P, --port <ENDPOINT>` | Control listener, **repeatable** (C `ctlSpecs`). A bare port (`4051`), an interface bind (`192.168.1.5:4051`, honored only with `--allow`), or a socket — `unix:/run/ioc.sock`, `unix:user:grp:0660:/run/ioc.sock`, abstract `unix:@name` (note: uppercase `-P`) | — |
| `--allow` | Bind the control port to 0.0.0.0 instead of 127.0.0.1 | off |
| `-l, --logport <ENDPOINT>` | Read-only viewer/log listener, same spec grammar. Binds **all interfaces** by default — the inverse of the control port | — |
| `--restrict` | Restrict the log port to localhost | off |
| `--unixpath <PATH>` | UNIX-domain socket path (`-P unix:<path>` reaches the same listener) | — |
| `-f, --foreground` | Do not daemonize | off |
| `-d, --debug` | Stay in the foreground, without a console unless `-f` is given: what the clients see goes to stdout as well, debug-level messages to stderr (also `PROCSERV_DEBUG` env) | off |
| `-q, --quiet` | Suppress the no-log-file warning when daemonizing | off |
| `-L, --logfile <PATH>` | Log file (`-` logs to stdout) | — |
| `-S, --logstamp[=FMT]` | Timestamp each log line (FMT attached with `=`) | off |
| `-F, --timefmt <FMT>` | strftime for banner / start-time lines | `%c` |
| `-p, --pidfile <PATH>` | PID file (note: lowercase `-p`); falls back to `PROCSERV_PID` | — |
| `-I, --info-file <PATH>` | `PROCSERV_INFO` info file | — |
| `--holdoff <SEC>` | Shortest time from one start of the child to the next, or to the end of `--oneshot` | 15 |
| `-w, --wait` | Do not start child until first console request | off |
| `-N, --noautorestart` | Start with auto-restart disabled (server stays up) | off |
| `-o, --oneshot` | Run the child once, then exit with its status | off |
| `-c, --chdir <DIR>` | `chdir` before exec'ing child | — |
| `-n, --name <NAME>` | Display name in banners | command |
| `-e, --exec <PATH>` | Executable to run with the command and its arguments as arguments | the command |
| `--max-restarts <N>` | Max restarts inside `--restart-window` | unlimited |
| `--restart-window <SEC>` | Sliding window for `--max-restarts` | 600 |
| `-C, --coresize <BYTES>` | Child `RLIMIT_CORE` soft limit | inherit |
| `-K, --killsig <SIGNUM>` | Signal for the kill key / shutdown teardown | 9 (SIGKILL) |
| `-i, --ignore <CHARS>` | Extra bytes to strip from child stdin (caret notation) | — |
| `-k, --killcmd <CHAR>` | Kill key, caret notation (`^X`; empty disables) | `^X` |
| `-T, --autorestartcmd <CHAR>` | Toggle restart-mode key (caret notation) | `^T` |
| `-x, --logoutcmd <CHAR>` | Per-client logout key (caret notation; disabled by default) | none |

Not in C: `--unixpath`, `--max-restarts` and `--restart-window`, and the
short forms `-S`, `-F`, `-N`, `-T`, `-C` and `-K`, which C spells long only.
A shortened long option means what it means in C, so `--rest` is `--restrict`.

### Connecting to the console

```bash
telnet localhost 4051
# or, for UNIX-socket listeners:
nc -U /tmp/ioc.sock
```

Multiple clients may connect simultaneously and share the child's stdout
in a party-line fashion. The command keys:

- `Ctrl-X` — force-kill the child (`SIGKILL` unless `-K` says otherwise).
  Rebind with `-k`, disable with an empty value.
- `Ctrl-T` — cycle the restart mode, `OnExit` → `Disabled` → `OneShot`
  (C `restart` → `norestart` → `oneshot`); `-T` rebinds it. It counts at
  once, also during the hold-off of a dead child.
- `Ctrl-R` — manually restart the child when it is dead.
- `Ctrl-Q` — shut the supervisor down. Always enabled and never exposed
  on the CLI (C `quitChar`, `procServ.cc:69`); it fires only while the
  child is already down.
- Per-client logout is **disabled** until `-x/--logoutcmd` gives it a
  key. `Ctrl-]` is what the C docs suggest for it, and caret notation
  cannot express it — the escape covers `^A`..`^Z` alone, so `^]` parses
  to a literal `^`. Pass the raw byte: `--logoutcmd=$'\x1d'`.

With `-f` the launching terminal is a client too. When it stops reading (`^S`,
a stalled ssh session) the child, the other clients and the log go on without
it: 1 MiB waits for it, and what is over that is missing on this terminal. In its
place stands `@@@ N bytes of output are missing here`. C `procServ` waits for the
terminal, and with it the child and all clients.

### Signals and exit status

The launching command ends when the server handles signals and its pid file is
there, so `kill $(cat ioc.pid)` works from then on. It exits with 1 if the server
ends before that.

`SIGTERM` sends the child the kill signal, closes the ports, removes the Unix
sockets and the info and pid files, waits for the child, which gets `SIGKILL` if
it is still there half a second later, says so to the clients and the log and
exits. A client or a terminal that does not read delays the exit by 10 s at most.
The next server can start on the same ports and files as soon as the pid file is
gone, although a child that does not end at once on its `--killsig` can still run
for that half second; what the next server has put there by then stays. The pid and info files are written in
place: a file that is there keeps its owner and mode, a link is followed, and
the server needs no right to write to the directory, except to remove them. As with C `procServ`, the exit status is
that of the last child that ended before the signal, 0 if none did, and what the
child prints after the signal is not logged. `Ctrl-Q` and the end of `--oneshot`
exit with the status of the last child too. When no child can be started, because
there is no pty or no process left, the clients and the log get the reason, and
the restart mode holds as for a child that ended; `--oneshot` exits with 1. `SIGHUP` opens the log file anew,
for log rotation. `SIGINT` does what `SIGTERM` does, except with `-f`, where the
console has it.

### Logging

`procserv-rs` writes its own diagnostics to stderr, from warnings up, or from
debug up with `-d` or `PROCSERV_DEBUG` set. `RUST_LOG` overrides either:

```bash
RUST_LOG=debug procserv-rs -f -P 4051 -- softIoc -d my.db
RUST_LOG=epics_tools_rs::procserv=trace procserv-rs ...
```

## Use as a library

```rust
use epics_tools_rs::procserv::{ProcServ, ProcServConfig};

# async fn run(cfg: ProcServConfig) -> Result<(), Box<dyn std::error::Error>> {
let server = ProcServ::new(cfg)?;
server.run().await?;
# Ok(()) }
```

The end-to-end test at `tests/integration/procserv_e2e.rs` shows a complete
config literal with TCP listener, key bindings, restart policy and a `/bin/cat`
child — useful as a copy-paste starting point. It binds the listeners itself and
hands them over with `ProcServ::with_prebound`, which is what the binary does so
a bind failure fail-fasts before `fork_and_go`; library use as above lets `run`
bind them.

`cargo nextest run -p epics-tools-rs` runs its tests, the e2e ones over
a real socket against a real `/bin/cat`.

## Architecture

The C → Rust mapping is documented at the crate root in
[`src/lib.rs`](src/lib.rs). High-level points:

- Hub-and-spoke fan-out via a single supervisor task forwarding
  per-connection mpsc messages, matching C `SendToAll`'s
  exclude-the-sender semantics without `tokio::sync::broadcast`
  re-delivery.
- Per-connection `readonly` flag instead of a master role.
- Stateless command-key dispatch (no menu FSM); keys are still echoed
  to other connections.
- Narrow telnet usage — only `IAC WILL ECHO` and `IAC DO LINEMODE` are
  negotiated, so a small in-crate parser replaces vendoring
  `libtelnet.c`.

## License

See [`LICENSE`](LICENSE).
