# 04 — Server internals

This document covers the server side under `src/server/`. The server
is responsible for hosting PVs (process variables) and answering CA
clients. It is built around a `tokio` task model parallel to the
client (see [`03-client.md`](03-client.md)).

## Module map

```
src/server/
├── mod.rs              run_ca_ioc entrypoint, public re-exports
├── ca_server.rs        CaServer + CaServerBuilder, run() and what it starts
├── server_tls.rs       the server's TLS setup, resolved once when serving starts
├── acf_reload.rs       replacing the access-security policy while serving
├── tcp.rs              TCP listeners, handle_client, dispatch shared by both drivers
├── recv.rs             a client's receive buffer and the per-message gates
├── send.rs             a client socket's transient-failure policy
├── outbox.rs           a client's replies waiting for its writer
├── frame.rs            DBR reply frames
├── monitor.rs          monitor framing (deliver_monitor_event, send_event)
├── udp.rs              UDP search responder, one per interface
├── beacon.rs           beacon emitter
├── signed_beacon.rs    Ed25519 signatures for beacons
├── addr_list.rs        EPICS_CAS_* address lists + broadcast discovery
├── pause.rs            whether iocPause has suspended the server
├── rate_limit.rs       per-client request limit
├── access_token.rs     typed proof that an ACF check was made
├── current_client.rs   the client whose request is being served
├── stats.rs            counters behind casr and introspection
├── introspection.rs    HTTP introspection endpoint
├── iocsh.rs            the casr command
├── blocking.rs         thread-per-client driver (RTEMS)
├── blocking_serving.rs what starts it: RsrvServing
└── ioc_app.rs          re-export shim for IocApplication consumers
```

## Top level: `CaServer`

`CaServer` (`server/ca_server.rs`) bundles the runtime state for an IOC:

```rust
pub struct CaServer {
    db:                 Arc<PvDatabase>,
    port:               u16,               // UDP search port, as bound
    tcp_port:           u16,               // TCP port, as bound
    tcp:                BoundTcp,          // sockets, bound by build()
    udp:                BoundUdp,
    stats:              Arc<ServerStats>,
    acf_reload:         AcfReload,         // the policy in force and its file
    acf_reload_tx:      broadcast::Sender<()>,
    autosave_config:    Option<(SaveSetConfig, SaveStrategy)>,
    autosave_manager:   Option<Arc<AutosaveManager>>,
    conn_events:        Option<broadcast::Sender<ServerConnectionEvent>>,
    tls:                Arc<ServerTls>,    // feature experimental-rust-tls
    audit:              Option<AuditLogger>,
    introspection_addr: Option<SocketAddr>,
    drain_grace_secs:   Option<u64>,
    beacon_reset:       Arc<Notify>,
    // ... dynamic DNS and capability-token settings
}
```

### Builder pattern

`CaServerBuilder` (`server/ca_server.rs`) wraps an internal
`epics_base_rs::server::ioc_builder::IocBuilder` so most IOC-level
methods (`pv`, `record`, `db_file`, `register_device_support`, etc.)
delegate to the IOC builder. CA-specific knobs:

- `port(u16)` — server UDP/TCP port (default 5064, 0 for any free port);
  `tcp_port(u16)` splits the TCP port off
- `acf(...)`, `acf_file(path)` — access security configuration
- `register_subroutine(name, fn)` — for `sub` records

`CaServerBuilder::build()` binds the TCP and UDP sockets and returns a
`CaServer` ready to run: a client that connects or searches before
`run()` waits in the kernel's queue.

### Running

`CaServer::run()` (`server/ca_server.rs`) is the top-level lifecycle:

1. Resolve the TLS setup. One that cannot serve is an error here, never a
   plaintext server.
2. Run autosave for as long as the rest runs (`autosave::with_autosave`),
   and finish the save under way at the end, for 10 s at most. Dropping the
   future waits for that save too.
3. Start the parts, each a task owned by `Started`: the TCP listeners, the
   optional HAG name refresh, the optional HTTP introspection endpoint, and
   the UDP responders. The dynamic DNS registration is sent here too.
4. Announce that the server is serving, which lets `iocInit` return, and run
   the beacon emitter.

`run()` ends when the TCP or the UDP part ends, with that part's error, on
SIGTERM or SIGINT when no `IocApplication` owns those signals, or when the
process runs its exit callbacks. Each of these ways out, and dropping the
future, goes through `Going::end`: it stops every part, closes the clients,
withdraws the announcements and writes the last audit lines. Each way out waits
for the DNS withdrawal, which gives up after 2 seconds: it has a thread and a
runtime of its own, `CAS-DNS`, started only for a server that registers. The
exit callbacks and `run()` itself wait for the audit lines too, at the same
time. Two ways out may lose the last audit lines: an exit called on the only
thread of the current-thread runtime that runs the server, which cannot wait for
work of that runtime, and a `main` that drops the future and returns without
running the exit callbacks.

Once a thread has called `runtime::exit::exit(status)`, neither `run()` nor
`run_with_shell` returns, so `main` cannot end the process with another status
or before the exit callbacks are done. A SIGTERM or SIGINT that comes while
they run does not cut them short either.

A program that holds the future without polling it is ended by the signal too,
3 seconds after it, or after the end of the drain. Within that time it may poll
the future again, or drop it and go on.

Once a SIGTERM or SIGINT has told an `IocApplication` to stop, its startup
script, the lines queued by `afterIocRunning` and its prompt run no further
line, also while a drain goes on. A line that is running goes on until the
process ends. A shell that a program or an exit callback opens by itself is not
held.

Record scanning is not the server's: the IOC core runs it
(`epics_base_rs::server::scan::ScanOwner`).

`run_with_shell` is the same plus an iocsh REPL on a separate thread for
interactive control. It ends with the shell, or with the server's error if
the server ends before it is serving.

The server reports through `tracing`, so a program without a subscriber shows
none of it. `softioc-rs` prints WARN and ERROR on stderr. A client can cause
some of these lines, so each place in the code that prints one has 200 lines at
once and then one a second; the console says when lines are held back and how
many.

## TCP listener (`tcp.rs::serve_tcp`)

`bind_tcp_listeners` binds one listener per `EPICS_CAS_INTF_ADDR_LIST`
interface (default `0.0.0.0`), all on one port. If any interface finds the
configured port in use, all of them take one ephemeral port instead.
`accept_loop` serves one listener. On each accepted connection:

1. Hold it while the IOC is paused; the ones behind it wait in the backlog
2. Close it if the server is draining
3. Create its `ServedClient`, which takes the client's slot in the counts and
   broadcasts `ServerConnectionEvent::Connected(peer)` (used by ca-gateway)
4. Enable OS-level TCP keepalive (15 s idle / 5 s probe) and `TCP_NODELAY`
5. Spawn the client's task, which owns the `ServedClient`, does the TLS
   handshake if the server has TLS, and runs `handle_client`

When that task ends, however it ends, the `ServedClient`'s drop releases the
slot and broadcasts `ServerConnectionEvent::Disconnected(peer)`.

## Per-client dispatch (`tcp.rs::handle_client`)

This is where one TCP virtual circuit lives.

`handle_client` takes any byte stream, plain TCP or TLS, with the peer's
address, the identity and issuer of its verified certificate if it presented
one, and what the server's circuits share: the database, the resource caps,
the audit log, the counters and the ACF reload signal.

### State

```rust
struct ClientState {
    channels:           HashMap<sid, ChannelEntry>,  // each with its subscriptions
    advertised_access:  HashMap<sid, AccessLevel>,   // what ACCESS_RIGHTS last said
    retired:            HashMap<sid, element count>, // never reissued while a request can name it
    rights:             Arc<CircuitRights>,  // the peer's identity and the ACF in force
    db:                 Arc<PvDatabase>,
    tcp_port:           u16,
    caps:               ServerCaps,
    minor:              CircuitMinor,        // read as each frame is built
    event_user:         Arc<EventUser>,      // the circuit's event queue, C client->evuser
    parked_reads:       ParkedReads,         // GETs that could not answer at once
    write_notify_queue: Option<WriteNotifyQueue>,  // put-callback completion owner
    circuit_monitors:   Option<CircuitMonitors>,   // monitor consumer
    left_writes:        Arc<LeftWrites>,     // writes that outlive their channel
    // ... audit log, counters, capability-token verifier
}
```

Reads, writes and monitors check the channel's own `ChannelRights`, which
computes the access level from `rights`. `advertised_access` only tells
which channels need a new `ACCESS_RIGHTS` after a change, and whether their
monitors are enabled.

A sid comes from one process-wide counter, C's `bucketID++`
(`camessage.c:997-1011`), which skips a sid this circuit holds or has
retired.

The identity in `rights` has a user and a `hostname`. The *source* of
`hostname`, the circuit's access-security host, is
decided once, at the start of the handler — exactly where C decides it, in
`create_tcp_client` (`caservertask.c:1425-1439`). The two variants encode
whether the client may still set it, so the illegal transition is not
representable rather than guarded at the write site:

* `Claimed(name)` — C's default (`asCheckClientIP == 0`): empty until the
  client sends `CA_PROTO_HOST_NAME`, then whatever it claimed, stored
  unconditionally (`camessage.c:797-878`). `HAG` entries are host names in
  this mode, so this is what a `HOST(node)` rule matches.
* `Pinned(value)` — the peer's dotted-quad IP under `asCheckClientIP = 1`
  (`CA_PROTO_HOST_NAME` is then ignored, `camessage.c:839-843`), or an
  mTLS-verified certificate identity, which outranks both C modes.

Set the mode with the `asCheckClientIP` iocsh command *before* `asInit` —
the HAG storage form is chosen when the ACF is parsed. See
`08-environment.md`. An earlier revision of this document claimed the port
primed `hostname` from the peer IP "to match C rsrv default"; that was
backwards, and the `EPICS_CAS_USE_HOST_NAMES` variable it named exists
nowhere in epics-base (R7-16).

### Read loop

```rust
loop {
    let read = select! {
        ACF reload              => { re-send changed ACCESS_RIGHTS; continue }
        a PV left the database  => { retire its channels; continue }
        a parked read settled   => { answer it; continue }
        a postponed request can go on => None,
        read = reader.read(&mut buf)  => Some(read?), // or EPICS_CAS_INACTIVITY_TMO passed
        the writer failed       => break,
    };
    if let Some(n) = read {
        if n == 0 { break }                     // EOF
        match accumulated.accept(&buf[..n]) {   // the only growth point
            Admit::Parse | Admit::Draining => {}
            Admit::Overflow(_) => break,        // DoS guard
        }
        if a request is postponed { continue }  // it is served first
    }

    // Gate and dispatch as many full messages as we can.
    loop {
        writer.make_room(&outbox).await?;       // room for the reply first
        match accumulated.next_message(client_minor) {
            Gate::NeedMore => break,
            Gate::Deliver { hdr, payload } => dispatch_message(...).await?,
            Gate::Refuse(err) => report_gate_error(...),  // circuit kept
            Gate::TearDown { .. } => /* reply if any, then close */,
            ...
        }
    }
    // flush the replies; a paused IOC ends the circuit here, once nothing
    // is postponed
}
```

Replies are staged in the circuit's `Outbox` and written by
`run_circuit_writer`. `make_room` waits while the staged replies are at
their bound, so a client that sends requests without reading the answers
stops being served until it reads.

`accumulated` is a `RecvAccumulator` (`server/recv.rs`), which the
blocking driver's loop uses too. `accept` will not grow the buffer past
`accumulation_ceiling()` — one maximum body
(`RecvAccumulator::body_ceiling`) plus the 24-byte extended header and
64 KiB of slack — so a client that streams without ever completing a
message cannot grow it without bound, and a legal large waveform never
trips it. `next_message` runs C's `camessage.c` gates in C's order; a
declared body over `body_ceiling` is answered `ECA_TOLARGE` and its
bytes drained with the circuit kept, as C does. `body_ceiling` is
`protocol::max_frame_body_bytes`: `EPICS_CA_MAX_ARRAY_BYTES` plus
header room with `EPICS_CA_AUTO_ARRAY_BYTES` off, and
`MAX_FRAME_BODY_BYTES` (16 MiB) with it on, C's default.

`inactivity_timeout()` reads `EPICS_CAS_INACTIVITY_TMO` (off by
default, minimum 30 s when set). 0 disables it.

### Cleanup on exit

When the read loop ends, `CircuitEnd` or the error says why:

1. Stop the writer at the next frame boundary
2. `cancel_all_subscriptions` drops every `ChannelMonitor`; its
   `ProducerRow` removes the subscriber from the PV or record, so no
   `EventSink` outlives the circuit
3. Drop the put-callback completion owner (`write_notify_queue`) and
   the monitor consumer (`circuit_monitors`); each drop aborts its task.
   A write that has not ended goes to `left_writes`, which logs its result
4. Audit `disconnect` with the reason

### Per-opcode handlers

`dispatch_message` (`server/tcp.rs`) is a big `match` on `hdr.cmmd`.
Highlights:

| Opcode | Behaviour |
|--------|-----------|
| `VERSION` | Set `state.minor`. No reply: the server's one VERSION is the greeting sent at connect. |
| `HOST_NAME` | Claim the name for the identity's `hostname` — taken unless the identity is `Pinned` (C `host_name_action`). Re-evaluate access rights. |
| `CLIENT_NAME` | Replace the identity's `user` whole: a verified token's subject and issuer, or a claimed name, whose METHOD/AUTHORITY are the certificate's. Re-evaluate access rights. |
| `CREATE_CHAN` | DoS guard: at `EPICS_CAS_MAX_CHANNELS`, answer `CA_PROTO_ERROR(ECA_ALLOCMEM)` and close. Look up PV in `db`, allocate sid, build `ChannelEntry`, send `ACCESS_RIGHTS` + `CREATE_CHAN` response (or `CREATE_CH_FAIL` on miss). |
| `READ` / `READ_NOTIFY` | Same data path; only the response header differs (deprecated `READ` puts sid in `cid`, while `READ_NOTIFY` puts ECA status in `cid`). |
| `WRITE` / `WRITE_NOTIFY` | Check access, decode the payload, and put it through `channel_io::put`, which serves simple PVs and record fields. `DBR_PUT_ACKT` / `DBR_PUT_ACKS` acknowledge the record's alarm instead. `WRITE_NOTIFY` is always answered; `WRITE` only when it is denied or fails, with `CA_PROTO_ERROR`. |
| `EVENT_ADD` | `on_event_add`: start the circuit's monitor consumer if needed, then `register_subscription` (DoS guard on per-channel sub count, attach to the circuit's event queue, post the initial snapshot). Without read access the monitor is installed disabled and the client gets one `ECA_NORDACCESS` event. |
| `EVENT_CANCEL` | `on_event_cancel` → `cancel_subscription_reply`: drop the monitor, then echo its stored EVENT_ADD header with an empty payload (C `event_cancel_reply`). |
| `EVENTS_OFF` / `EVENTS_ON` | `flow_ctrl_on()` / `flow_ctrl_off()` on the circuit's `EventUser` (see `07-flow-control.md`). |
| `READ_SYNC` | Flush buffered output (legacy echo). |
| `ECHO` | Echo back. |
| `SEARCH` | (TCP path) v4.4+ only. PV lookup. Reply with TCP search response or NOT_FOUND if `CA_DO_REPLY`. |
| `CLEAR_CHANNEL` | Cancel all child subs, drop the channel, reply CLEAR_CHANNEL. |
| _other_ | Reply CA_PROTO_ERROR with ECA_INTERNAL, then close. |

### WRITE_NOTIFY async path

When a record's processing is asynchronous (e.g. motor records that
schedule a move and complete later), `serve_write_head` returns
`WriteHeadOutcome::AsyncPending` instead of replying, so a slow record
does not block the per-client read loop or freeze the monitors on that
connection. `finish_write` hands the pending put to
`hand_off_write_completion`, which gives it to the circuit's single
completion owner: on the async server, the queue
`ClientState::write_notify_queue` starts on first use
(`run_write_notify_queue`); on the blocking backend, the event thread
via `EventTaskControl::WriteComplete`. One owner per circuit keeps two
completions on the wire in completion order, as C's FIFO does.

Every reply goes through `finish_write_notify`, which also closes the
put's trap-write guard. `CompletionRoute` picks where it lands: a
record's reply is staged behind the monitor updates the put posted
(`EventUser::post_reply`, C `camessage.c:1342-1346`); a simple PV's
goes straight to the outbox, as pcas answers on the stream.

## UDP search responder (`udp.rs`)

`bind_udp_responders` binds one responder per interface in
`EPICS_CAS_INTF_ADDR_LIST` (default: `0.0.0.0`): a socket on the
interface's own address and, for a listed address, a second one on its
broadcast address, except on Windows. Multicast groups in the list are
joined on the interface sockets. `run_udp_search_responder` runs one thread
per socket, C's `CAS-UDP` and `CAS-UDP2`: a search storm then costs the
circuits no worker of the runtime. A lookup that has to wait goes on as a
task there and hands its answer back. A reply always leaves through the
interface's own socket, as C's does (`cast_server.c:127`), so it carries an
address the server listens on. The first thread to end ends the server.

```rust
loop {
    let (len, src) = socket.recv_from(&mut buf)?;
    if ignore_addrs.contains(src.ip()) { continue; }
    for each framed CA_PROTO_SEARCH in buf {
        let pv_name = parse_payload(...);
        if db.has_name(&pv_name) {
            send_search_reply(...);                  // VERSION + SEARCH + 8B
        } else if hdr.data_type == CA_DO_REPLY {
            send_not_found(...);                     // NOT_FOUND header
        }
    }
}
```

### Server address in a SEARCH reply

The reply's `cid` field, which can carry the server's IP, is always
`~0` (`INADDR_BROADCAST`): the client takes the server's address from
the reply datagram's source, which is the address it reached. C's
`search_reply_udp` sends the same (`camessage.c:2193-2197` at R7.0.10).

## Beacon emitter (`beacon.rs`)

`run_beacon_emitter` (`run_blocking_beacon_emitter` on the blocking
backend) sends on the socket `beacon_socket` opened before serving
started (`SO_BROADCAST`, multicast TTL and loop):

```rust
pub async fn run_beacon_emitter(
    socket: UdpSocket,
    server_port: u16,
    beacon_addrs: Vec<SocketAddr>,
    max_period: Duration,
    reset: Arc<Notify>,
    #[cfg(feature = "cap-tokens")] signer: Option<Arc<SignedBeaconEmitter>>,
) -> std::convert::Infallible
```

Each cycle (`BeaconCycle`, C `rsrv_online_notify_task`):

- Send `RSRV_IS_UP` to every entry in `beacon_addrs`, with `m_available`
  left 0 so clients use the packet's source address
- Sleep `interval`, or wake early on `reset.notified()`
- `advance`: sleep elapsed → `interval = min(interval * 2, max_period)`;
  reset → `interval = 20 ms` (`INITIAL_INTERVAL`); then latch the wire
  id, which lags the counter by one cycle as in C
  `online_notify.c:124`

The 20 ms initial period mirrors RSRV's ramp (`online_notify.c:66`) —
bursts of beacons make beacon-anomaly detection on receivers reliable.
After ~10 doublings the period reaches `EPICS_CAS_BEACON_PERIOD`
(default 15 s).

`reset` is pulsed only by `CaServer::trigger_beacon_anomaly` (or the
`beacon_anomaly_handle` a caller holds), which the bridge ca_gateway
pulses when it adds a PV (C++ `gateServer::generateBeaconAnomaly`). Client accept and disconnect
do not reset the ramp, as RSRV does not
(`tests/integration/beacon_ramp_connect.rs`).

`beacon_addrs` is `EPICS_CAS_BEACON_ADDR_LIST` plus, unless
`EPICS_CAS_AUTO_BEACON_ADDR_LIST` is set to something other than `YES`,
the broadcast addresses of the served interfaces. See the next section.

While `iocPause` holds the server no beacon is sent, and the ramp starts
again when `iocRun` ends it.

## Address-list parser (`addr_list.rs`)

```rust
pub struct CasUdpConfig {
    pub intf_addrs:    Vec<Ipv4Addr>,
    pub beacon_addrs:  Vec<SocketAddr>,
    pub ignore_addrs:  Vec<Ipv4Addr>,
    pub beacon_period: Duration,
    pub mcast_addrs:   Vec<Ipv4Addr>,
}

pub fn from_env() -> CaResult<CasUdpConfig>
```

The environment is read once per process, at the first call. A list that
mixes `0.0.0.0` with interface addresses is an error.

Honoured environment variables:

| Variable | Effect |
|----------|--------|
| `EPICS_CAS_INTF_ADDR_LIST` | Interfaces TCP and UDP bind to (default `0.0.0.0`), and multicast groups to join |
| `EPICS_CAS_BEACON_ADDR_LIST` | Explicit beacon destinations |
| `EPICS_CAS_AUTO_BEACON_ADDR_LIST` | `YES` (default) → also the broadcasts of the listed interfaces, or of every NIC |
| `EPICS_CAS_IGNORE_ADDR_LIST` | UDP source IPs to drop |
| `EPICS_CAS_BEACON_PERIOD` | Steady-state beacon period (sec, default 15) |
| `EPICS_CAS_BEACON_PORT` | Beacon destination port |
| `EPICS_CA_REPEATER_PORT` | The same when `EPICS_CAS_BEACON_PORT` is unset (default 5065) |

`EPICS_CA_ADDR_LIST` is not a fallback for the beacon list; EPICS base
removed that in 3.15.

`discover_broadcast_addrs()` walks `epics_base_rs::net::iface_v4` and
returns every IPv4 broadcast on every up, non-loopback interface, or
nothing when the walk fails. An empty beacon list stays empty, with C's
warning, and no beacon is sent.

## Monitor delivery

Each circuit has one event user (`ClientState::event_user`, C
`client->evuser`) whose ring every monitor on the circuit posts into
through its `Subscriber::sink` (`EventSink::post`). One consumer per
circuit drains it in post order: `run_circuit_monitors` on the async
server, `run_event_task` on the blocking backend, both C `event_task`.
They frame each update with `monitor::send_event`.

EVENTS_OFF / EVENTS_ON switch the queue's flow-control mode. While it
is on, a monitor's new update replaces its last queued entry instead of
adding one, so no monitor's backlog grows, and the queue suspends the
consumer once no monitor has more than one entry left; on EVENTS_ON the client receives the queued backlog,
the last entry per monitor carrying the newest value. Under
producer overload the same replace-last rule bounds the ring once its
free space falls to `EVENTSPERQUE`, so a slow client always converges
on the current value. `07-flow-control.md` gives both rules.

## Per-client DoS guards

| Guard | Default | Variable |
|-------|---------|----------|
| Inactivity timeout | off (opt-in) | `EPICS_CAS_INACTIVITY_TMO` |
| Accumulated buffer cap | `RecvAccumulator::accumulation_ceiling` (16 MiB + 24 B + 64 KiB) | `EPICS_CA_AUTO_ARRAY_BYTES`, `EPICS_CA_MAX_ARRAY_BYTES` |
| Max channels per client | unbounded (opt-in) | `EPICS_CAS_MAX_CHANNELS` |
| Max subscriptions per channel | unbounded (opt-in) | `EPICS_CAS_MAX_SUBS_PER_CHAN` |

The channel and subscription caps are **unbounded by default** to match
C rsrv, which imposes no per-client channel count limit
(`claim_ciu_action`) and no per-channel subscription count limit
(`event_add_action`) — both refuse only on genuine memory exhaustion.
Set the corresponding variable to opt into a fixed cap. A client that
exceeds a *configured* cap gets `CA_PROTO_ERROR(ECA_ALLOCMEM)` and its
circuit is closed, as C does when it runs out of memory; the buffer and
timeout guards close the circuit.

## Connection event broadcast

`CaServer::connection_events()` returns a
`broadcast::Receiver<ServerConnectionEvent>` so external components
(e.g. ca-gateway) can react to every accepted client. Its `ServedClient`
publishes `Connected(peer)` on accept and `Disconnected(peer)` when the
client's task ends, a failed TLS handshake, a panic and an aborted server
included.

The broadcast channel has capacity 64; slow consumers will see
`RecvError::Lagged(n)` rather than backpressure the listener.

## Environment summary

The server-relevant env vars are documented exhaustively in
[`08-environment.md`](08-environment.md). The most consequential ones
for operational behaviour:

- `EPICS_CAS_INTF_ADDR_LIST`, `EPICS_CAS_BEACON_ADDR_LIST` — multi-NIC
  topology
- `EPICS_CAS_BEACON_PERIOD` — beacon cadence
- `asCheckClientIP` (iocsh command, not an env var) — ACF host-identity source
- `EPICS_CAS_INACTIVITY_TMO` — half-open client cleanup horizon
- `EPICS_CAS_MAX_CHANNELS`, `EPICS_CAS_MAX_SUBS_PER_CHAN` — DoS caps
