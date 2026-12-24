# named-port

Test-only. A port number leased to one test at a time across the user, for
every test that has to **name** the port its subject binds.

Never published (`publish = false`). The published crates that use it take it
as a `path`-only dev-dependency, which `cargo package` drops from the uploaded
manifest; the unpublished `c-ca-tools` and `epics-oracle-rs` take it as a
plain one.

## Why a test would name a port at all

Most tests do not have to. The process that binds asks the kernel for `0` and
reports back what it got, so no number was ever guessed — the workspace's
in-process servers work that way, and they need nothing from this crate.

A few cannot, and they are the callers here: either the property under test
*is* that a named number is honoured (an st.cmd line, an
`EPICS_CAS_SERVER_PORT` boot assignment), or the child is C's `softIoc`, which
takes its port from the environment and says nothing about what it bound.

So a new test whose server runs in the test's own process binds port `0` and
reads the port the server bound, as pvxs's `server::Config::isolated` and
`Server::clientConfig` do; a `HeldPort` is for a number that must be chosen
before another process starts.

For those, every number this crate hands out is a `HeldPort`: a number from
10000-19999 leased to that value alone, across every process of the user
(all worktrees, all test runs), until it drops. The lease is an exclusive
`File::try_lock` on the number's file in `/tmp/named-port-leases-<uid>`,
whatever `TMPDIR` says (Windows: `named-port-leases` in the temp dir), so it
outlives the subject's sockets and its restarts, and the OS releases it when
the holder dies. The range is below every CI OS's automatic port range (Linux
32768-60999, macOS and Windows 49152-65535), so no `bind(0)` or `connect()`
is handed one, and apart from the oracle's 20000-29999; on Linux the draw
panics if `ip_local_port_range` reaches into it. A number a probe bind finds
held (a program that binds it by name, another user's test among them, a
Windows excluded range) is skipped.

The lease is not a socket: the subject binds its number with its own options.
A test that needs a refusal takes `closed_tcp`, `closed_udp` or
`unanswered_tcp`, which bind sockets on a leased number.

## Retries

`on_a_named_port` treats "the subject did not get the port it was told to
use" as a retry with a fresh leased candidate, never as a failure, and hands
back the winner's lease ahead of the value, so the `let` below drops the
subject first:

```rust
let (_lease, server) = named_port::on_a_named_port(|port| {
    // start the subject on `port`; return None ONLY on evidence that
    // this number was taken by somebody else
    boot(port).ok()
});
```

## The dangerous half

A retry is only safe on evidence specific to *somebody else owns this number*.
Retrying on a general failure — "the client could not connect", "no value came
back" — converts a real regression into 16 slow attempts and a confusing
panic, which is worse than the flake it replaces. So the closure returns `None`
only on evidence that names the port, and each caller names its own:

- the asyn port object is absent after `drvAsynIPServerPortConfigure`, which
  the handler unregisters *only* on a failed bind;
- `softioc-rs` and `realtime-ca-ioc` print C's `cas WARNING: Configured TCP
  port was unavailable.` when they fall back from a taken TCP port, or name the
  port and the held-port error when a bind they cannot fall back from fails
  (`verdict::rs_ioc_port_was_taken`);
- `qsrv-rs` warns `Server unable to bind port <p>, falling back to …`, or exits
  with the held-port error for its UDP search port
  (`verdict::qsrv_rs_port_was_taken`);
- C `softIoc` prints `cas WARNING: Configured TCP port was unavailable.` and
  then `CAS: No TCP server started` — measured against R7.0.10, where
  `rsrv_init` reaches `cantProceed` and the process *suspends* rather than
  exiting, so "the child is gone" is not the discriminator.

Anything else the subject does is a failure and must reach the test as one.

## What else is here

- `on_a_named_port_from(pick, attempt)`, with `HeldPort::with_udp_successor`
  for a PVA server that searches on `port + 1`, or a first candidate the test
  made.
- `rerun_holding_ports`: the parent leases the numbers its child is named.
- `tcp_port_is_held` / `udp_port_is_held`: the kernel's answer, the evidence a
  closure needs before it returns `None`.
- `verdict`: the console readers for the evidence listed above, and
  `softioc_verdict` for C `softIoc`.
- `port_holders` (Linux): the UDP sockets bound to a port and the TCP sockets
  listening on it, read with one `sock_diag` dump rather than `/proc/net`.
- `getsockname_einval_shim`: builds an `LD_PRELOAD` shim that fails
  `getsockname` with `EINVAL` on a listening socket, as RTEMS does, so a host
  run reaches `verdict::LOCAL_ADDR_FAILED`.

## Consumers

`epics-ca-rs` (`softioc_spawn_verdict`, `realtime_ca_ioc_boots` and the other
`softioc_*` tests), `epics-pva-rs` (`server_lifecycle` and the pvxs interop
tests), `epics-bridge-rs` (`qsrv_rs_resolves_a_pva_link`), `c-ca-tools`,
`asyn-rs` (`ip_server_port_accepts`) and `epics-oracle-rs` (`port_holders`).

## Testing

```bash
cargo nextest run -p named-port
```

## License

[EPICS Open License](LICENSE)
