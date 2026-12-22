# 03 — Client internals

This document walks through the client-side modules in `src/client/`.
For a higher-level overview see [`01-overview.md`](01-overview.md). For
state-machine details see [`05-state-machines.md`](05-state-machines.md).

## Module map

```
src/client/
├── mod.rs              CaClient, CaChannel, MonitorHandle, coordinator
├── search.rs           UDP search engine + nameserver TCP fan-out
├── transport.rs        Per-server TCP connection: read/write loop, echo
├── subscription.rs     SubscriptionRegistry, MonitorDeliveryOutcome
├── beacon_monitor.rs   Repeater-side beacon receiver, anomaly detection
├── state.rs            ChannelState enum, ChannelInner struct, events
└── types.rs            Internal Request/Event message enums
```

## Top-level: `CaClient` and `CaChannel`

`CaClient::new()` (`client/mod.rs`) bootstraps four long-lived tasks and
returns a handle to them. The returned struct holds:

```rust
pub struct CaClient {
    search_tx:        mpsc::UnboundedSender<SearchRequest>,
    transport_tx:     mpsc::UnboundedSender<TransportCommand>,
    coord_tx:         mpsc::UnboundedSender<CoordRequest>,
    diagnostics:      Arc<CaDiagnostics>,
    _search_task:     JoinHandle<()>,
    _beacon_task:     JoinHandle<()>,
    circuits:         watch::Receiver<()>,
}
```

Dropping the `CaClient` aborts the search and beacon tasks through the
`_*` handles and tells the coordinator to end. The transport manager ends
after it, once every circuit has sent what was queued on it, and closes
`circuits`. Tasks communicate strictly through the named channels.

`CaClient::create_channel(name)` (`client/mod.rs`) is non-blocking: it
allocates a `cid`, registers it with the coordinator, schedules an
initial search, and returns a `CaChannel` immediately. Connection
state lives behind `CaChannel::wait_connected(timeout)`.

`CaChannel` exposes:

- `wait_connected(Duration)` — block until the channel is connected and
  the callback thread has sent its connect to the channel's receivers;
  from a callback, answer at once (ECA_EVDISALLOW unless connected)
- `connection_events()` — `broadcast::Receiver<ConnectionEvent>` for
  reactive consumers
- `info() -> Option<ChannelInfo>` — current snapshot (no IO)
- `get_with_timeout(timeout)`, `get_callback(dbr_type, count)` — READ_NOTIFY
  under the caller's bound, or with no deadline (`ca_array_get_callback`)
- `put_with_timeout(value, timeout)`, `put_callback(value)`,
  `put_with_completion(value)`, `put_nowait(value)` — WRITE_NOTIFY under
  the caller's bound, WRITE_NOTIFY with no deadline
  (`ca_array_put_callback`) sent once the send backlog allows, blocking
  or awaiting, or WRITE
- `subscribe()`, `subscribe_with_deadband(f64)` — EVENT_ADD

Drop semantics: `CaChannel::drop` sends `CoordRequest::DropChannel`,
which fans out `Unsubscribe` for each child subscription, then
`ClearChannel` to the server, then removes the channel.

## The coordinator

`run_coordinator` (`client/mod.rs`) is the heart of the client. It owns:

```rust
let mut channels:        HashMap<u32, ChannelInner> = HashMap::new();
let mut subscriptions:   SubscriptionRegistry      = ...;
let mut flow_control:    HashMap<SocketAddr, FlowControlState> = ...;
let mut pending_wait_connected: HashMap<u32, Vec<oneshot::Sender<()>>> = ...;
let mut pending_found:   HashMap<u32, SocketAddr> = ...;
```

A single `tokio::select!` multiplexes three input streams:

1. `coord_rx` — `CoordRequest` from `CaClient` / `CaChannel`
2. `search_rx` — `SearchResponse::Found` from search engine
3. `transport_rx` — `TransportEvent` from transport manager

### `CoordRequest` variants

| Variant | Producer | Effect |
|---------|----------|--------|
| `RegisterChannel` | `create_channel` | Insert `ChannelInner`, drain any early `pending_*` |
| `WaitConnected` | `wait_connected` | Hand the reply to the channel's connection sender, which resolves it once its receivers hold the connect; stash it until `RegisterChannel` |
| `Subscribe` | `subscribe_with_deadband` | Insert into `SubscriptionRegistry`; if Connected, send `TransportCommand::Subscribe` |
| `Unsubscribe` | `MonitorHandle::drop` | Send EVENT_CANCEL, remove from registry |
| `DropChannel` | `CaChannel::drop` | Cancel subs + ClearChannel + remove |
| `Shutdown` | `CaClient::shutdown`, `CaClient::drop` | Exit loop, which ends the transport manager |
| `ForceRescanServer` | beacon monitor | Re-search every `Disconnected`/`Searching` channel |

Gets and puts send no `CoordRequest`: they read the channel's
`ChannelSnapshotPublic` from the `ChannelSnapshots` map the coordinator
publishes (`CaChannel::with_snapshot`) and write to its circuit.

### Which circuit a channel rides

A channel belongs to one circuit from the moment its `CreateChannel` is
routed: the transport manager sends `TransportEvent::CreateQueued { cid,
circuit }` before the CREATE_CHAN frame, and the channel moves from
`Link::Creating` to `Link::Connecting(circuit)` (libca
`tcpiiu::installChannel`). A close, a create reply or a create failure
acts on a channel only through that circuit's identity, never through
its address, so the close of an old circuit at the same address leaves a
channel creating on the new one alone.

### Disconnect handling

`handle_disconnect` (`client/mod.rs`) is the centerpiece of reconnection.
On `TransportEvent::TcpClosed { server_addr, priority, circuit }`, which
each circuit's close owner, the transport manager, emits exactly once:

0. Close the circuit's IO table (`CircuitIo::close`): every get and
   put-callback pending on it fails with `CaError::Disconnected`, and one
   that reaches it later fails at once (libca `tcpiiu::disconnectAllIO`)
1. Raise ECA_DISCONN if any channel is installed or creating on
   `circuit` (libca `cac::destroyIIU` gates it on `channelCount`), before
   any channel callback.
2. Every channel creating on `circuit` goes back to search with no
   callback (libca `tcpiiu::disconnectAllChannels` hands it to
   `installDisconnectedChannel` alone), on the disconnect governor's
   tick if this process could not build the circuit
   (`Resume::Govern`).
3. For every channel installed on `circuit` (libca `cac::destroyIIU`
   takes only the dying iiu's channels):
   - Mark `state = Disconnected`
   - Broadcast `ConnectionEvent::Disconnected`
   - Send `SearchRequest::Schedule { reason: Reconnect }`; the search
     engine puts it on the first early rung, sent at that rung's next
     expiry (see `05-state-machines.md`, "Reconnection backoff")
4. Mark all subscriptions for the affected cids as `needs_restore = true`

A dial the server failed reports its close first, then one `DialFailed`,
however many creates it carried, which only puts the server in the
penalty box. A dial this process failed (no socket, a poller that
refused it, a connect this host ran short for or refused, no pump
thread, its own TLS setup, a panic) reports its close alone, and its
creates wait for the disconnect governor (`SearchReason::Undialable`);
libca leaves such a channel in no search list at all
(`cac.cpp:647-660`).

On reconnection (`TransportEvent::ChannelCreated`), a reply whose
circuit is already closed is ignored: the close sent the channel back
to search, and nothing installs on a dead circuit. A reply from a
circuit that does not carry the channel's create is ignored as a
duplicate (libca `tcpiiu::connectNotify`). Otherwise:

1. Update sid, native_type, element_count, server_addr,
   access_rights, last_connected_at
2. Queue `AccessRightsChanged` + `Connected` on the channel's
   `ChannelLane` (`ChannelInner::announce_connected`), behind the
   circuit's callbacks queued before; the `wait_connected` callers wake
   once the lane has sent `Connected`
3. `subscriptions.restore_for_channel(cid, sid, ...)` re-issues
   EVENT_ADD for every subscription whose receiver is still alive,
   purges the rest as stale

## Search engine (`search.rs`)

### Algorithm

The search engine combines several layered policies:

1. **Early rungs** — an `Initial` or `Reconnect` search starts on the
   first `EarlyRung`. The early rungs are libca's
   search timers (`searchTimer.cpp`) whose period, `(1 << i)` times the
   round-trip estimate (`rung_period`), is below the ring's tick, up to
   rung 8, 8.192 s at the 32 ms floor (`early_rung_count`). Each keeps
   C's request and response lists: the rung's expiry (`expire`) sends
   the waiting cids, and its next expiry moves a cid still unanswered
   one rung up (`climb_to`), or into the ring past the top rung or a
   rung whose period has grown to the tick. The estimate
   (`RoundTripEstimate`, C `rtteMean` + 4 `rtteMeanDev`) starts at
   32 ms, and each timed reply (`take_found`) updates it.
2. **Frames per try** — a rung's expiry packs its waiting cids into at
   most `frames_per_try` datagrams, or as many as `RequestLine::floor`
   needs, and leaves the rest in line. The floor is worked out afresh
   at each expiry from the cids then in line: enough, at the rung's
   current period, to send each within `RING_SPILL_WINDOW` (15) ticks
   of joining the rung, whatever the round-trip estimate does; a cid
   leaves a rung's line only when sent.
   `rate_last_round` doubles that figure after a fully answered round,
   up to the congestion threshold and then by `1 / frames_per_try` a
   round while below `MAX_TRIES_PER_FRAME` (64); after any loss it
   halves the threshold and restarts from one frame, as C
   `searchTimer::expire` does. A reply that completes a fully answered
   round expires its rung at once when cids are still waiting.
3. **Bucket ring** — a search the top rung leaves unanswered moves to
   the current bucket of a ring of
   `N_SEARCH_BUCKETS` (30), after pvxs `tickSearch`. Each tick sends
   the current bucket; each search sent bumps its `attempt`, and
   `escalated_due` makes it due `min(attempt, 30)` buckets ahead. `SearchRing::insert` spills a
   search due in a bucket that holds a fifteenth of the ring, or 100,
   to the next, whether it enters the ring or is re-armed. The tick is
   `normal_tick_for`: `EPICS_CA_MAX_SEARCH_PERIOD / 30` (default 300 s
   → 10 s, floor `MIN_NORMAL_TICK` 2 s). The ring stands in for libca's
   slower timers; the design note on `normal_tick_for` gives the trade.
4. **Beacon anomaly** — one `SearchRequest::BeaconAnomaly` for the
   engine (`SearchEngineState::beacon_anomaly`) moves the ring's
   searches to the tail of rung 8 (`BEACON_ANOMALY_RUNG`) in the order
   the ring would send them, each `attempt` reset, as libca's
   `beaconAnomalyNotify` moves the channels of its timers above
   `beaconAnomalyTimerIndex`; while rung 8 is not below the tick, they
   enter the ring again. A search an earlier anomaly moved that nothing
   has sent since stays in the ring, so recurring anomalies cannot keep
   it from being sent. A search on an early rung and a governed one stay
   where they are, so new channels on the first rung go first. Once the
   server answers, rung 8 doubles its datagrams each round trip and
   sends the next round at once.
5. **Disconnect governor** — a `Refused` or `Undialable` search waits in
   `Slot::Governed`, in no rung or bucket, until the free-running
   `DISCONNECT_GOVERNOR_PERIOD` (10 s) tick puts it back on the first
   rung (`release_governed`), as C's `disconnectGovernorTimer` does. A
   governed search stays governed whatever re-schedules it.
6. **Penalty box and breaker** — after a dial the server failed,
   the server address is in penalty for `PENALTY_DURATION` (30 s);
   repeated failures trip its `CircuitBreakerRegistry` entry open with
   a doubling cooldown. `handle_search_response` ignores replies from a
   penalised or blocking server so the channel can find another one.
7. **Datagram sequence number** — outgoing VERSION header carries
   `data_type = 1` (sequenceNoIsValid) plus `cid = seq_no`, which the
   server echoes. The echo times the round trip for the estimate above;
   resolution never depends on it, so every SEARCH response resolves,
   as libca `searchRespAction` does.

### Send loop

`run_engine` sleeps until the earliest expiry of a rung holding a cid
(`next_due`) and sends what `expire_due` packs, earliest rung first as
C's timer queue runs them. A new search waits for the first rung's next
expiry, at most one round-trip estimate away; a rung idle until then
first catches up the expiries C would have run on it (`catch_up`).

The ring's tick calls `process_bucket`, which expires penalties, takes
the cids in the current bucket, re-arms each through `SearchRing::insert`
at its `escalated_due` bucket, advances `current_bucket` and hands the cids
to `fire_searches`, which sends them all, with no frames-per-try bound.

Both pack SEARCH payloads behind one VERSION header per datagram under
`MAX_UDP_SEND` (1024 B; an oversized payload goes alone), bump the
cid's `CaChannel::search_attempts` counter, and send each datagram
to:

- Every `EPICS_CA_ADDR_LIST` destination (`SearchTransport::fanout`,
  per-interface for the limited broadcast and multicast)
- Every TCP nameserver connection, through a bounded mpsc per
  connection (`ns_try_send`; a full queue drops the frame and counts
  it in `ca_client_nameserver_queue_drops_total`)

### Nameserver connections (P4)

When `EPICS_CA_NAME_SERVERS` is set, `run_engine` spawns one
`run_nameserver_connection` task per entry, each with an mpsc of
`EPICS_CA_NAMESERVER_QUEUE_DEPTH` frames (default 256, minimum 8).
Each task:

1. Looks the entry's hostname up again, keeping the last address when
   that fails or takes over 5 s, dials it with
   `transport::dial_ca`, and after a failed dial or a retired circuit
   waits `EPICS_CA_CONN_TMO` before the next attempt, as libca
   `tcpRecvThread::connect` does
2. Sends the VERSION, CLIENT_NAME, HOST_NAME handshake
3. Receives outgoing search bytes via mpsc, writes them to TCP
4. Reads incoming bytes, forwards them via `tcp_response_tx` to the
   main search loop where the same `handle_udp_response` parser
   processes them
5. Retires the circuit through the data circuit's
   `transport::CircuitWatchdog`: an ECHO after `EPICS_CA_CONN_TMO` of
   silence, and retirement if it goes unanswered for
   `ECHO_TIMEOUT_SECS`

Source: `search.rs::run_nameserver_connection` and
`search.rs::serve_nameserver_circuit`.

## Transport manager (`transport.rs`)

### `connect_server`

Establishes a new TCP connection (`client/transport.rs::connect_server`):

1. `dial_ca`: `TcpStream::connect` with no application deadline, as C
   `tcpRecvThread::connect` issues a blocking `connect()` the OS bounds
2. `set_nodelay(true)`
3. OS keepalive: 15 s idle, 5 s probe interval (`set_circuit_keepalive`)
4. Build initial handshake frame: VERSION + CLIENT_NAME + HOST_NAME
5. Build the read and write pumps (`close::Pumps`)
6. Return `DialedCircuit { writer, close, pumps, ... }`;
   `close::store` starts the pumps and files the circuit as a
   `ServerConnection`

### Read loop (`read_loop`)

Source: `client/transport.rs::read_loop`. Implements:

- **30-second idle timeout** (`EPICS_CA_CONN_TMO`) → send ECHO; the
  deadline is now 5 s away
- **5-second echo timeout** → emit `TransportEvent::CircuitUnresponsive`,
  send one more ECHO and disarm the watchdog. The socket is kept, as in
  C `tcpiiu::unresponsiveCircuitNotify` (`tcpiiu.cpp:899-941`); an ECHO
  answered in time re-arms the watchdog and emits `CircuitResponsive`,
  and only EOF or a socket error closes the circuit
- **Beacon anomaly** → set a sticky flag so beacons stop refreshing the
  deadline; the watchdog still probes on its own schedule (C
  `tcpRecvWatchdog::beaconAnomalyNotify`)
- Reassemble framed messages, dispatch by `cmmd`
- 1 MB cap on accumulated buffer (DoS guard)
- On EOF, an I/O error or a malformed frame it returns; it never emits
  `TcpClosed` itself (see the write loop)

Per-opcode handling. Gets, put-callbacks and monitor updates complete
here, claimed from the circuit's `CircuitIo` (a subscription's
`SubscriptionSink` is installed there); the rest go to the coordinator
as a `TransportEvent`, and a connection-state one is applied before the
loop reads on:

| In | Out |
|----|-----|
| VERSION | (sets the circuit's minor, `CircuitIo::set_server_minor`, read by every request framed for it and by ECHO vs READ_SYNC) |
| ACCESS_RIGHTS | `AccessRightsChanged` |
| CREATE_CHAN | `ChannelCreated` |
| READ_NOTIFY | Completes the get `io.claim_read(ioid)` returns, with the value or `CaError::ServerError(cid)` (`Disconnected` for ECA_DISCONN); a subscription's recovery re-read goes to its `SubscriptionSink` |
| WRITE_NOTIFY | Completes the put-callback `io.claim_write(ioid)` returns |
| EVENT_ADD | The subscription's `SubscriptionSink` (`SubscriptionGone` if its consumer is gone) |
| ECHO / READ_SYNC | (just resets liveness, no event) |
| CREATE_CH_FAIL | `CreateChFail` |
| ERROR | Fails the echoed request's get or put-callback, or fails the subscription's `SubscriptionSink` for an EVENT_ADD; then `raise_server_exception` |
| SERVER_DISCONN | `ServerDisconnect` |

### Write loop (`write_loop`)

Drains outgoing frames from mpsc, batches them into a single
`writer.write_all`, under the `EPICS_CA_CONN_TMO` send watchdog. On
any I/O error it returns. However a pump ends,
returning or panicking, its death guard reports the circuit to the
transport manager, which retires it and emits its one `TcpClosed`
(`close::retire`); only that module can make the event. A circuit ends
once, closed or abandoned, whichever comes first: a pump cancelled while
the circuit is live, or the circuit table dropped whole, is the client's
teardown and abandons it, and an abandoned circuit emits no `TcpClosed`.

### Backpressure

`DirectServerWriter::send_frame` counts every queued byte in the
circuit's `CircuitIo` and `write_loop` subtracts what reaches the
wire. An async request finding more than `0x58000` bytes queued waits
until 256 KiB remain, as libca's `eliminateExcessiveSendBacklog` does;
see `07-flow-control.md`.

## Subscription registry (`subscription.rs`)

```rust
pub(crate) struct SubscriptionRegistry {
    subscriptions: HashMap<u32, SubscriptionRecord>,
    next_subid: AtomicU32,
}

pub(crate) struct SubscriptionRecord {
    pub subid: u32,
    pub cid: u32,
    pub kind: SubscribeType,
    pub mask: u16,
    pub server_addr: SocketAddr,
    pub priority: u8,
    pub consumer: Consumer,   // Handle { tx (bounded), slot } or Callback
    pub needs_restore: bool,
    pub deadband: f64,
    pub last_value: Option<f64>,
    pub nreplace: u64,
}
```

A `Consumer::Handle`'s `tx` capacity is `EPICS_CA_MONITOR_QUEUE`
(default 256). `on_monitor_data` does a `try_send`; on `Full` the value
goes to the coalesce slot (`Slotted`), and on `Closed` (the application
dropped its `MonitorHandle`) it returns `ConsumerGone` and the
coordinator cancels the subscription.

Client-side deadband (`deadband > 0`) suppresses scalar updates whose
absolute change from the last update the consumer was given is below the
threshold; the first one after an error or a disconnect always passes.
Disabled (0.0) by default.

`mark_disconnected(&[cid])` sets `needs_restore = true` and hands each
record's consumer the disconnect (`Consumer::disconnected`).
`restore_for_channel(cid, sid, ...)` re-issues EVENT_ADD for every
still-live subscription on that cid; entries whose consumer is gone
are purged as stale.

## Beacon monitor (`beacon_monitor.rs`)

`run_beacon_monitor` registers a UDP socket with the local repeater
(`localhost:5065`, retried 3× with 200 ms / 400 ms backoff). It then
reads 4 KB datagrams, walks every framed beacon, and updates a
`HashMap<SocketAddr, BeaconState>`.

Every 5 minutes of silence triggers a re-registration with the
repeater (in case the repeater was restarted).

`BeaconState` tracks `last_id`, `last_seen`, `period_estimate` (EWMA
α=0.25), and `count`. Anomaly when `beacon_id != last_id + 1` OR
`actual_interval < period_estimate / 3 && count > 3`.

Anomaly action: send `CoordRequest::ForceRescanServer` to the
coordinator, which sends the search engine one
`SearchRequest::BeaconAnomaly` (regardless of which server triggered
the anomaly — beacons may use INADDR_ANY): see "Beacon anomaly" above.
The circuit watchdog hears of the beacon separately:
`CoordRequest::BeaconArrival` reaches each circuit to that server as
`TransportCommand::BeaconArrivalNotify`, and an anomalous one sets the
sticky flag that stops beacons refreshing its deadline. No echo is sent
early (libca `tcpRecvWatchdog::beaconAnomalyNotify`).

## State module (`state.rs`)

```rust
pub enum ChannelState {
    Searching,    // UDP search ongoing
    Connecting,   // Found, TCP CREATE_CHAN in flight
    Connected,    // Ready for IO
    Unresponsive, // Echo timed out once; TCP still up
    Disconnected, // Connection lost; auto-research scheduled
    Shutdown,     // User dropped, no more reconnect
}
```

`ChannelInner` is the coordinator-private record:

```rust
pub(crate) struct ChannelInner {
    pub cid: u32,
    pub pv_name: PvString,
    pub priority: u8,
    pub link: Link,            // state() derives ChannelState from it
    pub sid: u32,
    pub last_native: Option<DbFieldType>,
    pub element_count: u32,
    pub server_addr: Option<SocketAddr>,
    pub access_rights: AccessRights,
    pub conn_tx: ConnEvents,   // event broadcast + wait_connected callers
    pub last_connected_at: Option<Instant>,
}
```

`ConnectionEvent` is broadcast to every `connection_events()`
subscriber:

```rust
pub enum ConnectionEvent {
    Connected,
    Disconnected,
    Unresponsive,
    AccessRightsChanged { read: bool, write: bool },
}
```

## Diagnostics (`mod.rs::CaDiagnostics`)

```rust
pub struct CaDiagnostics {
    pub connections:           AtomicU64,
    pub disconnections:        AtomicU64,
    pub reconnections:         AtomicU64,
    pub unresponsive_events:   AtomicU64,
    pub subscriptions_restored:AtomicU64,
    pub subscriptions_stale:   AtomicU64,
    pub beacon_anomalies:      AtomicU64,
    pub search_requests:       AtomicU64,
    history: Mutex<Vec<DiagRecord>>, // ring buffer, capacity 256
}
```

`CaClient::diagnostics()` returns `DiagnosticsSnapshot` (a Display'able
struct). The history ring carries timestamped `DiagEvent` enums:
`Connected`, `Disconnected`, `Reconnected`, `Unresponsive`,
`Responsive`, `BeaconAnomaly`. Used by `ca-soak` and as the basis for
post-mortem analysis.

## Public API summary

```rust
let client = CaClient::new().await?;

// Channel ops
let ch = client.create_channel("PV:NAME");
ch.wait_connected(Duration::from_secs(5)).await?;
let info = ch.info();                          // current snapshot
let (typ, val) = ch.get_with_timeout(t).await?;
ch.put_with_timeout(&EpicsValue::Long(42), t).await?;
ch.put_nowait(&value).await?;                  // CA_PROTO_WRITE (no ack)

// Subscriptions
let mut mon = ch.subscribe().await?;            // DBE_VALUE | DBE_LOG | DBE_ALARM
let mut mon = ch.subscribe_with_deadband(0.5).await?;
while let Some(ev) = mon.recv().await { ... }

// Reactive connection state
let mut events = ch.connection_events();
while let Ok(ev) = events.recv().await { ... }

// Diagnostics
let snap = client.diagnostics();
println!("{}", snap);

// Convenience one-shots
client.caget("PV:NAME").await?;        // create+connect+get+drop
client.caput("PV:NAME", "42").await?;  // create+connect+put+read back+drop
```

## Common pitfalls

- **Don't put without `wait_connected` first.** A put checks
  `state.is_operational()` and returns `Disconnected` if the channel
  hasn't reached `Connected` yet.
- **`MonitorHandle` is RAII.** Dropping it sends EVENT_CANCEL; if you
  want a long-lived monitor, hold the handle.
- **`CaClient::drop` does not wait.** Its tasks go on sending the puts it
  accepted, but only while their runtime runs. Before ending the runtime
  or the process, `client.shutdown().await`: it returns once each circuit
  has sent its puts, closed its sending side and waited up to 2 s for the
  server's close. A server that takes nothing is given up after
  `EPICS_CA_CONN_TMO`, up to twice that on the thread backend, and one
  already unresponsive at once. `client.shutdown_bound()` is the longest
  of these waits together, for a caller that puts a limit on them.
- **`EPICS_CA_AUTO_ADDR_LIST=NO` without an explicit address list**
  results in the search engine sending no UDP traffic. Set
  `EPICS_CA_ADDR_LIST` explicitly in that case.
