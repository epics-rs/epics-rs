# 08 — Environment variables

Complete reference of every `EPICS_CA_*` and `EPICS_CAS_*` variable
the implementation honours. Variables marked **(libca)** are also
honoured by the C reference implementation; **(rust-only)** are
unique to `epics-ca-rs`.

## Client variables

### `EPICS_CA_ADDR_LIST` (libca)

Whitespace-separated list of `host[:port]` entries to send UDP
SEARCH datagrams to.

- Unqualified entries (`host` only) use the port from
  `EPICS_CA_SERVER_PORT`.
- IPv6 not supported.
- DNS resolution attempted on non-numeric hosts.

Default: empty (auto-discovery only, see next variable).

```bash
EPICS_CA_ADDR_LIST="10.0.0.1 10.0.0.2:5064 ioc.example.com"
```

### `EPICS_CA_AUTO_ADDR_LIST` (libca)

`YES` (default) → also include the broadcast address of every up,
non-loopback IPv4 interface, or the loopback address when there is
none, as libca does. A running client looks at the interfaces again
when it searches, at most every 15 s, so one started before the network
is up finds its servers without a restart; libca reads them once.

`NO` → use **only** what's in `EPICS_CA_ADDR_LIST`. When that is empty
too, only `EPICS_CA_NAME_SERVERS` and `EPICS_CA_DISCOVERY` find servers;
no message says so.

### `EPICS_CA_SERVER_PORT` (libca)

UDP server port. Used as default when `EPICS_CA_ADDR_LIST` entries
omit a port. Default: 5064.

### `EPICS_CA_REPEATER_PORT` (libca)

UDP port the local CA repeater listens on. Default: 5065. The
repeater binary `ca-repeater-rs` reads this; the client beacon
monitor registers with `localhost:<EPICS_CA_REPEATER_PORT>`.

### `EPICS_CA_CONN_TMO` (libca)

Echo idle timeout in seconds. After this much idle time on a TCP
circuit, the client sends `CA_PROTO_ECHO` to verify liveness.
Default: 30. Minimum: 1.

The echo response timeout (5 s) is not configurable.

### `EPICS_CA_MAX_ARRAY_BYTES` (libca)

Largest array a client or server takes in, in bytes. Default: 16384.
Counts only when `EPICS_CA_AUTO_ARRAY_BYTES` is not `YES`: a client then
skips a larger reply and a server refuses a larger request with
`ECA_TOLARGE`. The circuit stays open in both cases.

### `EPICS_CA_AUTO_ARRAY_BYTES` (libca)

`YES` (default) → the receive buffer grows with the array, and
`EPICS_CA_MAX_ARRAY_BYTES` does not limit it. A server still refuses a
request over 16 MiB (`MAX_FRAME_BODY_BYTES`) with `ECA_TOLARGE`; C has no
such limit. A client takes a reply of any size.

Any other value → `EPICS_CA_MAX_ARRAY_BYTES` is the limit.

### `EPICS_CA_MAX_SEARCH_PERIOD` (libca)

Upper bound on the per-channel search retry period in seconds.
Default: 300. Minimum: 60.

A search is first retried on libca's RTT ladder, whose steps double
from the search round-trip estimate to 128 times it, 4.096 s at the
32 ms floor, and then every 4.1 s until 16.4 s have passed (many names
lost at once take turns), as far as
those steps are below the ring's tick; a longer round trip makes no step
longer than the last, or than one round trip where that is longer.
Left unanswered there, it moves to a 30-bucket ring whose tick is this
value / 30 (`normal_tick_for`; 10 s at the default, 2 s at the minimum),
and moves one more bucket ahead per attempt, so its retry interval grows
to at most this value. Sites with very long-lived disconnect periods may
want this lower to shorten reconnect time after the IOC returns.

### `EPICS_CA_NAME_SERVERS` (libca)

Whitespace-separated `host[:port]` entries for TCP-based PV name
resolution (libca's `registerSearchDest` mechanism). Each entry
spawns a long-lived TCP connection that:

- Runs the same VERSION + CLIENT_NAME + HOST_NAME handshake as a
  regular CA circuit
- Receives outgoing search payloads from the engine and forwards them
  to TCP
- Reads incoming bytes and feeds them back through
  `handle_tcp_response` for parsing

Used to traverse firewalls or NAT where UDP broadcast can't reach
the IOC. Default: empty (no nameserver connections).

```bash
EPICS_CA_NAME_SERVERS="ns1.facility.org:5064 ns2.facility.org:5064"
```

### `EPICS_CA_MCAST_TTL` (libca)

Time to live of searches and beacons sent to a multicast address.
Default: 1 (the local network), also for a value outside 1..255.

### `EPICS_CA_DISCOVERY` (rust-only)

Whitespace-separated other ways to find servers, added to the address
list. Default: none.

- `static:<addr>[,<addr>…]`: fixed addresses
- `dnssd:<zone>`: DNS-SD in this zone; needs the `discovery` feature

See `12-discovery.md`.

### `EPICS_CA_DNS_REFRESH_SECS` (rust-only)

How often, in seconds, the host names in `EPICS_CA_ADDR_LIST` are looked
up again. Default: 60, also for 0.

### `EPICS_CA_NAMESERVER_QUEUE_DEPTH` (rust-only)

Search frames held for each server of `EPICS_CA_NAME_SERVERS`.
Default: 256. Minimum: 8.

### `EPICS_CA_BEACON_REQUIRE_SIGNED` (rust-only)

`NO` → a client that verifies signed beacons (`cap-tokens` feature) counts
unsigned ones but still uses them. Default: they are dropped.

### `EPICS_CA_TLS_*` (rust-only)

Client side of TLS, in a build with the `experimental-rust-tls` feature. A
build without it refuses to start a client when one of the first four is set.
See `11-tls-design.md`.

- `EPICS_CA_TLS_ROOTS_FILE`: CA certificates that sign the servers. Turns
  TLS on
- `EPICS_CA_TLS_CLIENT_CERT`, `EPICS_CA_TLS_CLIENT_KEY`: the client's own
  certificate and key (mTLS); set both or neither
- `EPICS_CA_TLS_SERVER_NAME`: name expected in every server certificate
- `EPICS_CA_TLS_SNI_MAP`: `addr[:port]=hostname` entries, the name expected
  from single servers
- `EPICS_CA_TLS_HANDSHAKE_TMO`: seconds. Default: 10. Minimum: 1

### `EPICS_CA_MONITOR_QUEUE` (rust-only)

Per-subscription mpsc capacity on the **client** side. Default: 256.
Minimum: 10 (`MIN_MONITOR_QUEUE_SIZE`).

When the queue fills (the application is calling `MonitorHandle::recv`
slower than events arrive), the newest update replaces the one held in
the subscription's coalesce slot, so the consumer still gets the latest
value but not every intermediate one; raise the queue to keep more.

### `EPICS_CA_USE_SHELL_VARS` (rust-only)

`YES` → expand `${VAR}` and `$(VAR)` references in PV names against
the process environment (`expand_shell_vars` in `client/mod.rs`).
Default: `NO`.

```bash
export DETECTOR=DET01
EPICS_CA_USE_SHELL_VARS=YES caget-rs '${DETECTOR}:VAL'
# resolves to "DET01:VAL"
```

## Server variables

### `EPICS_CAS_INTF_ADDR_LIST` (libca)

Whitespace-separated IPv4 addresses the server listens on, TCP and UDP.
Default: `0.0.0.0` (one socket on all interfaces). Each entry gets
UDP responder threads of its own — use this on multi-NIC IOCs that need
to answer searches from multiple subnets reliably. A multicast address
is joined as a group.

```bash
EPICS_CAS_INTF_ADDR_LIST="10.0.1.5 10.0.2.5"
```

### `EPICS_CAS_BEACON_ADDR_LIST` (libca)

Whitespace-separated `host[:port]` destinations for beacons. An entry
without a port uses `EPICS_CAS_BEACON_PORT`. Default: empty.
`EPICS_CA_ADDR_LIST` is not used instead, as in C.

When this list is empty and `EPICS_CAS_AUTO_BEACON_ADDR_LIST` is `NO`,
the server prints `Warning: RSRV has empty beacon address list` and
sends no beacons.

### `EPICS_CAS_AUTO_BEACON_ADDR_LIST` (libca)

`YES` (default) → also include auto-discovered NIC broadcasts: those of
the interfaces in `EPICS_CAS_INTF_ADDR_LIST` when it is set, of every
interface otherwise.

### `EPICS_CAS_BEACON_PORT` (libca)

UDP port beacons are sent to. Default: `EPICS_CA_REPEATER_PORT`.

### `EPICS_CAS_IGNORE_ADDR_LIST` (libca)

Source IPs whose UDP datagrams should be silently dropped by the
search responder. Useful for filtering test or rogue clients.

### `EPICS_CAS_BEACON_PERIOD` (libca)

Steady-state beacon period in seconds. Default: 15. When unset,
`EPICS_CA_BEACON_PERIOD` (libca), its old name, is read. A value that is
not a positive number is reported, and 15 used.

The beacon emitter starts at 20 ms when the server starts, and again
after each `CaServer::trigger_beacon_anomaly`, and doubles up to this
value, as RSRV's ramp does (`online_notify.c:66`). Client accept and
disconnect do not restart it.

### `EPICS_CAS_SERVER_PORT` (libca)

TCP and UDP port of the server. When unset, `EPICS_CA_SERVER_PORT` is
used, then 5064. `softioc-rs --port` comes before both.

### `asCheckClientIP` — an iocsh knob, not an environment variable

There is **no** `EPICS_CAS_USE_HOST_NAMES` variable. Earlier revisions of
this document and `04-server.md` described one and claimed it matched C's
default; it exists nowhere in epics-base and the port no longer reads it
(R7-16).

What C actually has is the global `asCheckClientIP`
(`asLibRoutines.c:34`), default `0`, set from the shell:

* **`0` (default)** — rsrv stores the hostname the client sends in
  `CA_PROTO_HOST_NAME` unconditionally (`camessage.c:797-878`) and
  `HAG` entries are host *names* (`asHagAddHost` lowercases them). This
  is what a `HOST(node)` rule in a facility `.acf` is written against.
  rsrv does not verify the claim — the trust model assumes a controlled
  subnet.
* **`1`** — rsrv fills the client's host with the peer's dotted-quad IP
  at accept time (`caservertask.c:1425-1439`), ignores
  `CA_PROTO_HOST_NAME`, and resolves every `HAG` entry to an IP when the
  ACF is loaded. Use this when the network is not trusted.

C sets it with an iocsh *variable* (`var asCheckClientIP 1`), and so does
this port:

```
var asCheckClientIP 1 # before asInit — the HAG storage form is chosen at parse time
asSetFilename /path/to/facility.acf
asInit
```

`var asCheckClientIP` with no value prints `int asCheckClientIP = 0`, and
setting it prints nothing, exactly as in C. Both halves — HAG storage and
client identity — read the one flag, so they can never disagree.

Under mTLS the identity comes from the verified client certificate and
neither mode applies; see `11-tls-design.md`.

### `EPICS_CAS_INACTIVITY_TMO` (rust-only)

Force a TCP client disconnect after this many seconds with no byte read
or written on the circuit. Default: off, as C rsrv has no such cap.
Minimum: 30. 0 (or a negative value) disables it.

OS-level keepalive (15 s/5 s) detects half-open connections within
~30 s; set this only where keepalive is disabled or unreliable.

### `EPICS_CAS_MAX_CHANNELS` (rust-only)

Maximum number of channels per client connection. **Default:
unbounded** (opt-in) — C rsrv `claim_ciu_action` imposes no per-client
channel count limit, refusing only on genuine memory exhaustion, so a
single legitimate client (e.g. `caget` over thousands of PVs on one
circuit) is never refused at a fixed boundary. A fixed default
diverged from this and produced a latency cliff at the cap boundary.
Minimum (when set): 1.

When the variable is set and a client tries to create the (N+1)st
channel, the server replies `ECA_ALLOCMEM` and closes the connection
(matching C `claim_ciu_action`'s `send_err(ECA_ALLOCMEM)` + RSRV_ERROR).

### `EPICS_CAS_MAX_SUBS_PER_CHAN` (rust-only)

Maximum number of subscriptions per channel. **Default: unbounded**
(opt-in) — C rsrv `event_add_action` imposes no per-channel
subscription count limit, refusing only on genuine memory exhaustion.
Minimum (when set): 1. When the variable is set, excess `EVENT_ADD`
requests get `ECA_ALLOCMEM`.

### `EPICS_CAS_MAX_SUBSCRIBERS_PER_PV` (rust-only)

Maximum number of subscriptions to one PV, over all clients.
Default: 1024. Minimum: 8.

### `EPICS_CAS_MAX_EVENTS_PER_CHAN` (rust-only)

Size of the event queues a client's subscriptions share, C's fixed
`EVENTSPERQUE`. A queue holds four times as many updates; once only this
much room is left, a subscription's newest update replaces its last one,
and until the client has caught up each has an equal share of the queue
(`07-flow-control.md`).
Default: 36. Range: 4..65535; the server reports a value outside it.

### `EPICS_CAS_SEND_TMO` (rust-only)

Seconds after which a client that does not read is disconnected.
Default: 5. Minimum: 0.1.

### `EPICS_CAS_AUDIT_FILE` (rust-only)

Path to a JSON-Lines audit log. When set, the server appends one
line per security-relevant event (connect, disconnect,
create_chan, caput, ACF deny). Pair with `logrotate` for retention:
each line goes to the file that has the path then, so no `postrotate`
step is needed. The console says when lines cannot be written and when
they can again, with the number lost; `ca_server_audit_drops_total`
counts them. A put a gateway forwards is logged once upstream answers it,
`ok` or `fail`, even when the client has left by then; `unknown` means that
the server stopped first and the value may have been written. A disconnect
the server decided names its reason. Unset disables audit.

### `EPICS_CAS_AUDIT` (rust-only)

Alternative sink. `stderr` mirrors audit lines to standard error
(useful under systemd-journald). No client waits for it: when it takes no
output, a bounded number of lines waits, and the rest are lost, counted by
`ca_server_audit_drops_total` and by an `errlog: lost N messages` line on
standard error once it takes output again. Ignored when
`EPICS_CAS_AUDIT_FILE` is also set.

### `EPICS_CAS_RATE_LIMIT_MSGS_PER_SEC` (rust-only)

Per-client steady-state rate cap (CA messages per second). Default:
0 (disabled). When set, every accepted CA message draws one token
from a bucket; when the bucket is empty the message is dropped and a
strike is recorded.

### `EPICS_CAS_RATE_LIMIT_BURST` (rust-only)

Per-client burst capacity. Default: four times
`EPICS_CAS_RATE_LIMIT_MSGS_PER_SEC` (`RateLimitConfig::from_env`). Sized to
absorb short bursts (channel-create storm at IOC startup) without
penalizing the well-behaved.

### `EPICS_CAS_RATE_LIMIT_STRIKES` (rust-only)

How many consecutive dropped messages cause the connection to be
torn down. Default: 100. Set to 0 to never disconnect (drop-only
mode).

### `EPICS_CAS_UDP_SEARCH_RATE_LIMIT` (rust-only)

UDP searches answered per second for one client address; the rest are
dropped. Default: 0 (no limit).

### `EPICS_CAS_INTROSPECTION_ADDR` (rust-only)

Numeric `address:port` to bind the HTTP introspection endpoint; with a
host name it is not opened, and nothing says so. When set, the
server exposes `/healthz`, `/info`, `/clients`, `/queues` (GET) and
`/drain`, `/reload-acf`, `/reload-tls` (POST) for external supervisors (Kubernetes
probes, oncall dashboards). Plain JSON, no auth — bind to
`127.0.0.1:<port>` for IOC-local access or to a private interface
for facility tooling.

### `EPICS_CAS_DRAIN_GRACE_SECS` (rust-only)

Opt-in SIGTERM drain. When set, a SIGTERM stops new CA connections
and keeps the existing ones for this many seconds; the process then
runs its exit callbacks and ends killed by SIGTERM. Unset or empty (the
default), SIGTERM ends the IOC at once, as it does a C IOC. A value
that does not parse means 30. POST /drain only stops new connections.
Set to bracket your Kubernetes `terminationGracePeriodSeconds`.

### `EPICS_CAS_TLS_*` (rust-only)

Server side of TLS, in a build with the `experimental-rust-tls` feature. A
build without it refuses to start a server when one of the files is set.
See `11-tls-design.md`.

- `EPICS_CAS_TLS_CERT_FILE`, `EPICS_CAS_TLS_KEY_FILE`: the server's
  certificate and key. Both together turn TLS on
- `EPICS_CAS_TLS_CLIENT_CA_FILE`: CA certificates that sign the clients;
  every client must then show a certificate (mTLS)
- `EPICS_CAS_TLS_HANDSHAKE_TMO`: seconds. Default: 10. Minimum: 1

### `EPICS_CAS_TLS_MODE` (rust-only)

Meant to select the wire-level TLS negotiation mode. It has no effect
yet: the server always works as `rust-only`.

- `rust-only`: the entire TCP stream is wrapped in TLS
  from byte zero — interoperable with other `epics-ca-rs` peers, not
  with C tooling.
- `ca-secure-draft`: placeholder for upstream `epics-base` 7
  ca-secure spec interop; see `crates/epics-ca-rs/doc/11-tls-design.md`
  and `src/tls/ca_secure.rs` for the design path.

### `EPICS_CA_RS_CHAOS` (rust-only)

Comma-separated fault-injection directives: `drop:5%`, `stall:50ms`,
`seed:42`; `reorder:1%` is accepted but has no effect yet. Wired into
the TCP server read path for soak / chaos testing. Default: unset (no
overhead). See `src/chaos.rs` for the full grammar.

## Compatibility notes

The **rust-only** variables are no-ops if observed by libca/rsrv.
They were chosen to mirror libca's variable-naming convention so
operators don't need to learn a separate vocabulary.

The default values for all libca-compatible variables match the
documented libca defaults.

## Verification

- `ca-lint-rs --env` checks the `EPICS_CA*` variables that are set, and
  names those that do not exist.
- `casr 1` in the shell of an IOC lists the addresses it listens on and
  the ones it sends beacons to.
- `CaClient::diagnostics()` gives a client's counters and its last
  connects, disconnects and beacon events.
