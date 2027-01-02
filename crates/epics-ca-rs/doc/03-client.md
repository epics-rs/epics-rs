# 03 — Client internals

This document walks through the client-side modules in `src/client/`.
For a higher-level overview see [`01-overview.md`](01-overview.md). For
state-machine details see [`05-state-machines.md`](05-state-machines.md).

## Module map

```
src/client/
├── mod.rs              CaClient, CaChannel, MonitorHandle, coordinator
├── search.rs           UDP search engine + nameserver TCP fan-out
├── search_dests.rs     SearchDests: where the UDP searches go
├── circuit_breaker.rs  Breaker for servers whose dials keep failing
├── transport.rs        Per-server TCP connection: read/write loop, echo
├── subscription.rs     SubscriptionRegistry, MonitorDeliveryOutcome
├── callbacks.rs        The thread that runs the application's callbacks
├── sync_group.rs       SyncGroup, libca's ca_sg_* calls
├── beacon_monitor.rs   Repeater-side beacon receiver, anomaly detection
├── context.rs          The thread the client's tasks run on (exec backend)
├── state.rs            ChannelState enum, ChannelInner struct, events
└── types.rs            Internal Request/Event message enums
```

## Top-level: `CaClient` and `CaChannel`

`CaClient::new()` (`client/mod.rs`) starts the search engine, the
transport manager, the coordinator, the beacon monitor and the callback
thread, and returns a handle to them. The returned struct holds, among
others:

```rust
pub struct CaClient {
    search_tx:             mpsc::UnboundedSender<SearchRequest>,
    coord_tx:              mpsc::UnboundedSender<CoordRequest>,
    snapshots:             ChannelSnapshots,
    diagnostics:           Arc<CaDiagnostics>,
    callbacks:             callbacks::CallbackLane,
    _search_task:          TaskHandle<()>,
    circuits:              watch::Receiver<()>,
    _beacon_task:          TaskHandle<()>,
    _discovery_forwarders: Vec<TaskHandle<()>>,
}
```

Dropping the `CaClient` aborts the search, beacon and discovery tasks
through the `_*` handles and tells the coordinator to end. The transport
manager ends after it, once every circuit has sent what was queued on it,
and closes `circuits`. Tasks communicate strictly through the named
channels.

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
- `info().await -> CaResult<ChannelInfo>` — current snapshot (no IO)
- `get_with_timeout(timeout)`, `get_callback(dbr_type, count)` — READ_NOTIFY
  under the caller's bound, or with no deadline (`ca_array_get_callback`)
- `put_with_timeout(value, timeout)`, `put_callback(value)`,
  `put_with_completion(value)`, `put_nowait(value)` — WRITE_NOTIFY under
  the caller's bound, WRITE_NOTIFY with no deadline
  (`ca_array_put_callback`) sent once the send backlog allows, blocking
  or awaiting, or WRITE
- `subscribe()`, `subscribe_with_deadband(f64)`,
  `subscribe_with_mask(f64, mask)`, `subscribe_callback(...)` — EVENT_ADD

Drop semantics: dropping the last clone of a `CaChannel` sends
`CoordRequest::DropChannel`. The coordinator cancels each subscription of
the channel, sends `ClearChannel` if it has a circuit or withdraws its
search if not, fails its pending IO and removes it.

## The coordinator

`run_coordinator` (`client/mod.rs`) is the heart of the client. It owns:

```rust
let mut channels: HashMap<u32, ChannelInner> = HashMap::new();
let mut subscriptions = SubscriptionRegistry::new();
```

Flow control is not here: each circuit's read loop decides EVENTS_OFF and
EVENTS_ON for itself.

A single `tokio::select!` multiplexes three input streams:

1. `coord_rx` — `CoordRequest` from `CaClient` / `CaChannel`
2. `search_rx` — `SearchResponse::Found` from search engine, or
   `MultiplyDefined` (ECA_DBLCHNL)
3. `transport_rx` — `TransportEvent` from transport manager

### `CoordRequest` variants

| Variant | Producer | Effect |
|---------|----------|--------|
| `RegisterChannel` | `create_channel` | Insert `ChannelInner`, schedule its search |
| `WaitConnected` | `wait_connected` | Hand the reply to the channel's connection sender, which resolves it once its receivers hold the connect |
| `Subscribe` | every `subscribe*` | Insert into `SubscriptionRegistry`; if Connected, send `TransportCommand::Subscribe` |
| `Unsubscribe` | drop of a `MonitorHandle` or `CallbackMonitor` | Send EVENT_CANCEL, remove from registry |
| `DropChannel` | drop of a channel's last `CaChannel` | Cancel subs + ClearChannel + remove |
| `Shutdown` | `CaClient::shutdown`, `CaClient::drop` | Exit loop, which ends the transport manager |
| `ForceRescanServer` | beacon monitor | Count the anomaly unless it is a first sighting, send the search engine one `SearchRequest::BeaconAnomaly` |
| `BeaconArrival` | beacon monitor | Tell each circuit to that server |
| `GetWatchdogDelay`, `GetIocConnectionCount`, `GetHostMinorProtocol` | `receive_watchdog_delay`, `ioc_connection_count`, `host_minor_protocol` | Answer from the circuits |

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

1. Raise ECA_DISCONN if any channel is installed or creating on
   `circuit` (libca `cac::destroyIIU` gates it on `channelCount`), before
   any channel callback.
2. Close the circuit's IO table (`CircuitIo::close`): every get and
   put-callback pending on it fails with `CaError::Disconnected`, and one
   that reaches it later fails at once (libca `tcpiiu::disconnectAllIO`)
3. Every channel creating on `circuit` goes back to search with no
   callback (libca `tcpiiu::disconnectAllChannels` hands it to
   `installDisconnectedChannel` alone), on the disconnect governor's
   tick if this process could not build the circuit
   (`Resume::Govern`).
4. Mark all subscriptions of the channels installed on `circuit`
   `needs_restore = true` and hand their consumers the disconnect
5. For every channel installed on `circuit` (libca `cac::destroyIIU`
   takes only the dying iiu's channels):
   - Mark `state = Disconnected` and clear its access rights
   - Broadcast `ConnectionEvent::Disconnected`, then
     `AccessRightsChanged { read: false, write: false }`
   - Send `SearchRequest::Schedule { reason: Reconnect }`; the search
     engine puts it on the first early rung (see `05-state-machines.md`,
     "Reconnection backoff")

An unresponsive circuit raises ECA_UNRESPTMO instead, fails the same IO
and broadcasts `Disconnected`, but its channels stay on it with the
rights the server granted, for when it answers again. SERVER_DISCONN
takes one channel through steps 4 and 5.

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
   search timers (`searchTimer.cpp`): their periods (`EARLY_PERIODS`,
   `rung_period`) double from the round-trip estimate to 128 times it,
   4.096 s at the 32 ms floor, and then repeat that three times, as far
   as they are below the ring's tick (`early_rung_count`). A longer
   round trip stretches no step past the last one's 4.096 s, or past
   one round trip where that is longer. So a name nothing answers is
   searched every 4.1 s, or every round trip, for 16.4 s, unless so
   many are lost at once that they wait in a rung's line. Each
   rung keeps C's request and response lists: its expiry (`expire`)
   sends the waiting cids, and its next expiry moves a cid still
   unanswered one rung up (`climb_to`), or into the ring past the last
   rung. The estimate
   (`RoundTripEstimate`, C `rtteMean` + 4 `rtteMeanDev`) starts at
   32 ms, and each timed reply (`take_found`) updates it.
2. **Frames per try** — a rung's expiry packs its waiting cids into at
   most `frames_per_try` datagrams, those of item 5 beside them, or as
   many as `RequestLine::floor` needs, and leaves the rest in line. The
   floor is worked out afresh at each expiry from the cids then in line:
   enough, at the rung's current period, to send each within
   `RING_SPILL_WINDOW` (15) ticks of joining the rung, whatever the
   round-trip estimate does; a cid leaves a rung's line only when sent.
   `EarlyRung::end_round` doubles that figure after a fully answered round,
   up to the congestion threshold and then by `1 / frames_per_try` a
   round while below `MAX_TRIES_PER_FRAME` (64); after any loss it
   halves the threshold and restarts from one frame, as C
   `searchTimer::expire` does. The searches of item 5 count for neither.
   A search taken out of a round unanswered, because its channel is
   cancelled or searched elsewhere, is as if never sent in it (`Round`):
   the rest alone rate the round and end it. libca does so only for a
   channel that changes its timer (`moveChannels`). A paced one whose
   channel the reply to an earlier search finds counts as lost.
   A reply that completes a fully answered round expires its rung at once
   when cids are still waiting.
3. **Bucket ring** — a search still unanswered on the last rung moves to
   the current bucket of a ring of
   `N_SEARCH_BUCKETS` (30), after pvxs `tickSearch`. A tick a round trip
   or more after the last rung sent expires that rung early
   (`expire_into_the_ring`), so its searches wait for the tick alone,
   not for the expiry and then a tick. Each tick sends
   the current bucket; each search sent bumps its `attempt`, and
   `escalated_due` makes it due `min(attempt, 30)` buckets ahead. `SearchRing::insert` spills a
   search due in a bucket that holds a fifteenth of the ring, or 100,
   to the next, whether it enters the ring or is re-armed. The tick is
   `normal_tick_for`: `EPICS_CA_MAX_SEARCH_PERIOD / 30` (default 300 s
   → 10 s, floor `MIN_NORMAL_TICK` 2 s). The ring stands in for libca's
   slower timers; the design note on `normal_tick_for` gives the trade.
4. **Beacon anomaly** — one `SearchRequest::BeaconAnomaly` for the
   engine (`SearchEngineState::beacon_anomaly`) moves the ring's
   searches to the tail of the recall rung in the order their channels
   were made, each `attempt` reset, as libca's `beaconAnomalyNotify`
   moves the channels of its timers above `beaconAnomalyTimerIndex`.
   The recall rung has a period of 32 round trips, 1 s at the floor, and
   is of its own, so that a search on an early rung does not queue behind
   the ring's dead names. Searches on the early rungs and governed ones stay where
   they are. The rounds of the last early rung and of the recall rung go
   on, for a booting server raises several anomalies within its first
   seconds; what they leave unanswered goes to the recall rung, not to the
   ring: the last early rung's to its head, sent as soon as the recall
   rung's round has had a round trip, so that no name climbing to the
   last early rung waits behind it. Once the
   server answers, the rung doubles its datagrams each round trip and
   sends the next round at once.
5. **Lost circuit** — the first answer for any channel lost with a
   circuit puts the others lost with it back on the first rung
   (`LinkSets::found` → `SearchRequest::Seek`), and the rung sends each
   once without pacing it, beside its own `frames_per_try` datagrams, up
   to `MAX_TRIES_PER_FRAME` a round in all. Rungs due together send a
   round each, and IOCs that restart one after another draw up to two
   within 32 ms. The group is the circuit that was lost, not the address
   that answers, and its first answer uses it up. Their `Place` in the
   rung's line is ahead of names nobody may have, and those a CP/CPP
   link's set awaits go first, of several circuits in the order they were
   answered. The set waits 1 s and 0.25 ms for each CA link of the client
   at most, which paced rounds outlast over a long round trip, so these
   are not paced on the first three rungs (`SOUGHT_RUNGS`). The second and
   the third ask again once no lower rung waits for a search that is not
   paced, if one round takes them all; what the third leaves counts as
   unanswered. More than a round takes are paced and count as unanswered
   at once (`may_ask_again`). Those sent less than a
   round trip ago go to the head of the second rung's line instead, which
   waits until they have had one; those in the first rung's round and
   governed ones stay where they are. The first answer for a link of one
   opening pass asks for the pass's other links the same way.
6. **Boost** — an answer to a search in the ring, or on the last early
   rung or the recall rung before it, puts the ring's searches in the
   recall rung's line once (`SearchEngineState::boost_ring`), as libca's
   later timers boost what they hold when one of their searches was
   answered. A boosted search stays in its bucket with its `attempt`: the
   bucket's tick sends it if it comes first, and one that the recall rung
   sends in vain goes on in the ring as if not boosted, or stays in the
   line if the ring was answered since. It takes no place at the bucket's
   cap meanwhile; what the bucket's tick has no room for under the cap
   stays boosted, due in the next bucket. A search sent within a round
   trip is not boosted, and neither is the ring a second time within one:
   it is boosted again a round trip later, for those searches so left that
   were sent before the last answer.
7. **Disconnect governor** — a `Refused` or `Undialable` search waits in
   `Slot::Governed`, in no rung or bucket, until the free-running
   `DISCONNECT_GOVERNOR_PERIOD` (10 s) tick puts it back on the first
   rung (`release_governed`), as C's `disconnectGovernorTimer` does. A
   governed search stays governed whatever re-schedules it.
8. **Penalty box and breaker** — after a dial the server failed,
   the server address is in penalty for `PENALTY_DURATION` (30 s);
   repeated failures trip its `CircuitBreakerRegistry` entry open with
   a doubling cooldown. `handle_search_response` ignores replies from a
   penalised or blocking server so the channel can find another one.
9. **Datagram sequence number** — outgoing VERSION header carries
   `data_type = 1` (sequenceNoIsValid) plus `cid = seq_no`, which the
   server echoes. The echo times the round trip for the estimate above
   and tells a reply to the rung's last round (`count_reply`) from one to
   an earlier; a server answering several datagrams at once echoes the
   last one's number, so any number from the round's first on counts,
   and one of the round's own times the round trip;
   resolution never depends on it, so every SEARCH response resolves,
   as libca `searchRespAction` does.

### Send loop

`run_engine` sleeps until the ring's tick or the earliest expiry of a rung
holding a cid, whichever comes first (`next_run`), and sends what `run_due`
packs: the ring's bucket first, then the rungs from the last down, for their
channels have searched longer. An IOC has its channels opened in the order it
is asked for them, and a C one sends the values of more than 35 monitors in
that order. A search joining a rung whose last round was
answered in full, or that sent none, goes out at once
(`restart_if_answered`); any other waits for the rung's next expiry. The
channels of a program so come one alone and then the rest: what a round sent
at once in one datagram leaves unanswered waits for those behind it
(`has_room_for_the_next`) and goes on with them, in one datagram and into one
bucket. A round
that a search left unanswered holds the next until the search has had a round
trip (`Round::hold_next`), as a name just sent does the rung it moves to: the
reply may be on the way, and a caller creating and clearing names nobody has
sends no datagram for each.

The ring's tick (`run_tick`) expires penalties and then
the last early rung and the recall rung if their rounds have had a round
trip to be answered in, and `send_bucket` takes
the cids in the current bucket, sends them all, with no frames-per-try bound,
re-arms each through `SearchRing::insert`
at its `escalated_due` bucket and advances `current_bucket`.

Both pack SEARCH payloads behind one VERSION header per datagram under
`MAX_UDP_SEND` (1024 B; an oversized payload goes alone), bump the
cid's `CaChannel::search_attempts` counter, and send each datagram
to:

- Every address of `SearchDests`, each once (`SearchTransport::fanout`,
  per-interface for the limited broadcast and multicast): the broadcast
  address of each interface that is up unless
  `EPICS_CA_AUTO_ADDR_LIST=NO`, read again every 15 s;
  `EPICS_CA_ADDR_LIST`; and the servers discovery found.
  `set_address_list` replaces all three for good
- Every TCP nameserver connection, through a bounded mpsc per
  connection (`ns_try_send`; a full queue drops the frame and counts
  it in `ca_client_nameserver_queue_drops_total`)

### Nameserver connections (P4)

When `EPICS_CA_NAME_SERVERS` is set, `run_engine` spawns one
`run_nameserver_connection` task per entry, each with an mpsc of
`EPICS_CA_NAMESERVER_QUEUE_DEPTH` frames (default 256, minimum 8).
Each task:

1. Looks the entry's hostname up again, keeping the last address when
   that fails or takes over 5 s, and dials it with
   `transport::dial_ca`: at the start, and, while a channel is
   searching, after a pause whenever a dial failed or its circuit
   ended. The pause is 1 s, doubles up to `EPICS_CA_CONN_TMO`, and
   starts over once the name server answers (its unasked VERSION is no
   answer)
2. Sends the VERSION, CLIENT_NAME, HOST_NAME handshake, and an ECHO at
   the name server's VERSION, so that a circuit nothing is searched on
   gets an answer too
3. Receives outgoing search bytes via mpsc, writes them to TCP; the
   ones made during a dial, or since a circuit it answered on, wait for
   the next circuit. The ones made in the pause after a dial without an
   answer are dropped; at its next answer every waiting channel is
   searched anew from the first early rung
4. Reads incoming bytes, forwards them via `tcp_response_tx` to the
   main search loop, where `handle_tcp_response` reads them
5. Retires the circuit through the data circuit's
   `transport::CircuitWatchdog`: an ECHO after `EPICS_CA_CONN_TMO` of
   silence, and retirement if it goes unanswered for
   `ECHO_TIMEOUT_SECS`

Source: `search.rs::run_nameserver_connection` and
`search.rs::serve_nameserver_circuit`.

## Transport manager (`transport.rs`)

### `connect_server`

Establishes a new TCP connection (`client/transport.rs::connect_server`):

1. `dial_ca`: a TCP connect with no application deadline, as C
   `tcpRecvThread::connect` issues a blocking `connect()` the OS bounds;
   it sets nodelay and keepalive (15 s idle, 5 s probe interval)
2. Queue the handshake frame: VERSION + CLIENT_NAME + HOST_NAME
3. With TLS configured, run the TLS handshake, bounded by
   `EPICS_CA_TLS_HANDSHAKE_TMO` (default 10 s)
4. Build the read and write pumps (`close::Pumps`)
5. Return `DialedCircuit { writer, close, pumps, ... }`;
   `close::store` starts the pumps and files the circuit as a
   `ServerConnection`

### Read loop (`read_loop`)

Source: `client/transport.rs::read_loop`. Implements:

- **30-second idle timeout** (`EPICS_CA_CONN_TMO`, at least 1 s) → send
  ECHO; the deadline is now 5 s away
- **5-second echo timeout** → emit `TransportEvent::CircuitUnresponsive`,
  send one more ECHO and disarm the watchdog. The socket is kept, as in
  C `tcpiiu::unresponsiveCircuitNotify` (`tcpiiu.cpp:899-941`); an ECHO
  answered in time re-arms the watchdog and emits `CircuitResponsive`,
  and a late answer earns another ECHO. A send that times out in the
  write loop belongs to the same episode, which emits one
  `CircuitUnresponsive` (`UnresponsiveGate`)
- **Beacon anomaly** → set a sticky flag so beacons stop refreshing the
  deadline; the watchdog still probes on its own schedule (C
  `tcpRecvWatchdog::beaconAnomalyNotify`)
- **Flow control** → EVENTS_OFF once `max_contiguous_frames()` reads in
  a row left bytes in the OS receive buffer, EVENTS_ON at the first read
  that leaves none; see `07-flow-control.md`
- Reassemble framed messages, dispatch by `cmmd`
- **Body limit** (`RecvBodyPolicy`) → none by default. With
  `EPICS_CA_AUTO_ARRAY_BYTES=NO`, a body over `EPICS_CA_MAX_ARRAY_BYTES`
  is drained and ignored, logged once per circuit, and the circuit is
  kept. The buffer grows with the bytes that arrived, not with the
  length a header announces
- On EOF, an I/O error, a malformed frame or an unknown opcode it
  returns; it never emits `TcpClosed` itself (see the write loop)

Per-opcode handling. Gets, put-callbacks and monitor updates complete
here, claimed from the circuit's `CircuitIo` (a subscription's
`SubscriptionSink` is installed there); the rest go to the coordinator
as a `TransportEvent`, and a connection-state one is applied before the
loop delivers anything itself:

| In | Out |
|----|-----|
| VERSION | (sets the circuit's minor, `CircuitIo::set_server_minor`, read by every request framed for it and by ECHO vs READ_SYNC) |
| ACCESS_RIGHTS | `AccessRightsChanged`; before the channel's create reply it is kept and folded into `ChannelCreated` |
| CREATE_CHAN | `ChannelCreated`, or `ChannelRefused` for a native type that is no DBF type |
| READ_NOTIFY | Completes the get `io.claim_read(ioid)` returns, with the value or `CaError::ServerError(cid)` (`Disconnected` for ECA_DISCONN); a subscription's recovery re-read goes to its `SubscriptionSink` |
| WRITE_NOTIFY | Completes the put-callback `io.claim_write(ioid)` returns, with `CaError::WriteFailed(status)` on a failure |
| EVENT_ADD | The subscription's `SubscriptionSink` (`SubscriptionGone` if its consumer is gone); an empty body is a cancel's acknowledgement, dropped |
| ECHO / READ_SYNC | (answers the watchdog's probe: `CircuitResponsive` if the circuit was unresponsive) |
| CREATE_CH_FAIL | `CreateChFail` |
| ERROR | Fails the echoed request's get or put-callback, or hands the status to the subscription's `SubscriptionSink` for an EVENT_ADD, which stays installed; then `raise_server_exception` |
| SERVER_DISCONN | `ServerDisconnect` |
| CLEAR_CHANNEL | (forgets the cid) |

### Write loop (`write_loop`)

Drains outgoing frames from mpsc, batches them up to `WRITE_BATCH` (a
longer frame goes alone) and sends them in 16 KiB chunks. Each chunk is
under the `EPICS_CA_CONN_TMO` send watchdog, whose expiry marks the
circuit unresponsive and never closes it. At the client's end the loop
closes the sending side and waits up to 30 s for the server's close. On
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
    by_cid: HashMap<u32, Vec<u32>>,
    next_subid: AtomicU32,
}

pub(crate) struct SubscriptionRecord {
    pub subid: u32,
    pub cid: u32,
    pub kind: SubscribeType,
    pub mask: u16,
    pub server_addr: SocketAddr,
    pub priority: u8,
    pub sink: OwnedSink,
    pub installed: Option<Installation>, // the circuit its EVENT_ADD went out on
    pub needs_restore: bool,
}
```

The `SubscriptionSink` behind `sink` holds the consumer, the deadband and
the last value given. It is installed in the circuit's `CircuitIo`, and
the read loop delivers each update through it, without the coordinator.

A `Consumer::Handle` has a queue of `EPICS_CA_MONITOR_QUEUE` updates
(default 256, at least 10); once it is full, a new update replaces the
newest one (`Slotted`). A `Consumer::Callback` runs on the callback
thread. When the application has dropped its `MonitorHandle`, delivery
returns `ConsumerGone`, the read loop sends
`TransportEvent::SubscriptionGone`, and the coordinator cancels the
subscription.

Client-side deadband (`deadband > 0`) suppresses scalar updates whose
absolute change from the last update the consumer was given is below the
threshold; the first one after an error or a disconnect always passes.
Disabled (0.0) by default.

`mark_disconnected(&[cid])` sets `needs_restore = true` and hands each
record's consumer the disconnect (`SubscriptionSink::disconnected`).
`restore_for_channel(cid, sid, ...)` re-issues EVENT_ADD for every
still-live subscription on that cid; entries whose consumer is gone
are purged as stale.

## Beacon monitor (`beacon_monitor.rs`)

`run_beacon_monitor` registers a UDP socket with the local repeater
(`EPICS_CA_REPEATER_PORT`): CA_PROTO_REPEATER_REGISTER every second until
the repeater confirms, by turns to loopback and to the first non-loopback
interface's address, with one message after 50 tries. It then reads 4 KB
datagrams, walks every framed beacon, and updates a
`HashMap<SocketAddr, BeaconState>` of at most 4096 servers. Servers in
`EPICS_RS_CLIENT_IGNORE` are skipped.

Five minutes without a datagram trigger a re-registration with the
repeater (in case the repeater was restarted).

`BeaconState` tracks `last_id`, `last_seen`, `period_estimate` (EWMA
α=0.125, seeded by the first measured interval) and `count`. A beacon
that repeats the last id is dropped, and so is one 1-4 ids behind it or
2-3 ahead, which came by a second route. The others:

| Beacon | Wakes searches | Marks the circuit's watchdog |
|--------|----------------|------------------------------|
| First from the server, or first after 180 s of silence | yes | no |
| Any other id than the next | yes | yes |
| Next id, interval at most 0.80 or at least 3.25 times the average | yes | yes |
| Next id, interval at least 1.25 times the average | no | yes |
| Next id, any other interval | no | no, it counts as liveness |

A new connection to a server clears its average and count
(`BeaconControl::ResetServer`).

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
    Shutdown,     // Dropped, or its create was refused; never searched again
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

pub enum ConnectionEvent {
    Connected,
    Disconnected,  // the circuit closed, or stopped answering
    AccessRightsChanged { read: bool, write: bool },
    NativeTypeChanged { previous: Option<DbFieldType>, current: DbFieldType },
}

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
let info = ch.info().await?;                   // current snapshot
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

- **Don't put without `wait_connected` first.** A get or put checks
  `state.is_operational()` and returns `Disconnected` while the channel
  is not `Connected`, on an unresponsive circuit too.
- **`MonitorHandle` is RAII.** Dropping it sends EVENT_CANCEL; if you
  want a long-lived monitor, hold the handle.
- **`CaClient::drop` does not wait.** Its tasks go on sending the puts it
  accepted, but only while their runtime runs. Before ending the runtime
  or the process, `client.shutdown().await`: it returns once each circuit
  has sent its puts, closed its sending side and waited up to 30 s for the
  server's close. A server that takes nothing is given up after
  `EPICS_CA_CONN_TMO`, up to twice that on the thread backend, and one
  already unresponsive at once. `client.shutdown_bound()` is the longest
  of these waits together, for a caller that puts a limit on them.
- **`EPICS_CA_AUTO_ADDR_LIST=NO` without an explicit address list**
  leaves the search engine no UDP destination. Set `EPICS_CA_ADDR_LIST`,
  or give it name servers, a discovery backend or `set_address_list`.
