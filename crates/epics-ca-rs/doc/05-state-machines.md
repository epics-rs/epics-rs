# 05 — State machines and lifecycles

This document describes the behavioural contracts of the CA client and
server in terms of state transitions and message sequences. It
complements the structural docs ([`03-client.md`](03-client.md),
[`04-server.md`](04-server.md)).

## Channel lifecycle (client)

```
                       ┌────────────┐
   create_channel() ──▶│ Searching  │
                       └─────┬──────┘
                             │ SearchResponse::Found
                             ▼
                       ┌────────────┐
                       │ Connecting │
                       └─────┬──────┘
                             │ TransportEvent::ChannelCreated
                             ▼
                       ┌────────────┐  echo timeout
                       │ Connected  │ ─────────────────┐
                       └─────┬──────┘                  ▼
                             │                  ┌──────────────┐
                             │                  │ Unresponsive │
                             │                  └──────┬───────┘
                             │                         │ ECHO answered
                             │ ◀───────────────────────┘
                             │
   ┌─────────────────────────┼─────────────────────────┐
   │                         │                         │
   │ TcpClosed               │ ServerDisconnect        │ DropChannel (user)
   ▼                         ▼                         ▼
┌──────────────┐       ┌──────────────┐         ┌──────────────┐
│ Disconnected │       │ Disconnected │         │   Shutdown   │
└──────┬───────┘       └──────┬───────┘         └──────────────┘
       │  re-search                              (terminal — channel removed)
       │
       └─▶ Searching ─▶ Connecting ─▶ Connected (subscriptions auto-restored)
```

Source: `client/state.rs::ChannelState`, plus the transitions in
`client/mod.rs::run_coordinator`.

### Properties

- `state.is_operational() == matches!(state, Connected | Unresponsive)`.
  IO operations require this.
- `Searching → Connecting → Connected` on first connect.
- `Connected → Unresponsive → Connected` is reversible and keeps the
  socket: when an ECHO is answered inside its window, the read loop
  emits `CircuitResponsive`.
- Disconnect always re-searches, never gives up; the search engine's
  early rungs and bucket ring pace the retries (see "Reconnection
  backoff").
- `Shutdown` is a terminal state set when the user drops the channel;
  the coordinator removes the entry shortly after.

### Reconnection backoff

`handle_disconnect` (`client/mod.rs`) sends every channel of the lost
circuit back to search through `schedule_search_again` as
`SearchRequest::Schedule { reason: SearchReason::Reconnect }`, or
`Undialable` for a circuit this process could not build.
A `Reconnect` search starts on the first early rung with no holdoff,
after pvxs `Channel::disconnect` (libca's `installDisconnectedChannel`
holds it on the disconnect governor instead), climbs the rungs while
unanswered and then follows `escalated_due` in the bucket ring
like any other search. A `Refused` search (the server's
`CA_PROTO_CREATE_CH_FAIL`, or a create reply with a bad native type)
and an `Undialable` one wait on the disconnect governor
(`Slot::Governed`, released onto the first rung every
`DISCONNECT_GOVERNOR_PERIOD`).

## Search lifecycle

```
              ┌──────────────────────┐
              │  Schedule (reason)   │
              └──────────┬───────────┘
                         │ enlist_from(0)
                         ▼
              ┌──────────────────────┐ no response by the
              │  early rung i        │◀──┐ next expiry
              │  expire → req, resp  │───┘ → climb_to(i + 1)
              └──────────┬───────────┘
                         │ the last rung unanswered
                         ▼
              ┌──────────────────────┐
              │  buckets[slot]       │◀──┐ no response
              │  process_bucket →    │───┘ → attempt += 1
              │  fire_searches       │     → escalated_due
              └──────────┬───────────┘
                         │ SEARCH response (from a rung or the ring,
                         │ UDP or nameserver)
                         ▼
              ┌──────────────────────┐
              │handle_search_response│ → emit Found
              └──────────────────────┘
```

Sources:
- Initial: `CaClient::create_channel_expanded` →
  `SearchRequest::Schedule { reason: Initial }`
- Reconnect: `handle_disconnect` / `requeue_create` →
  `schedule_search_again` → `SearchRequest::Schedule { reason: Reconnect }`
- Beacon anomaly: `CoordRequest::ForceRescanServer` →
  `SearchRequest::BeaconAnomaly`, one for the engine; the ring's
  searches move to the tail of the recall rung in the order the ring
  would send them (`SearchEngineState::beacon_anomaly`); that rung
  resends them at its frames per try, or faster where
  `RequestLine::floor` must to send every one within the ring's 15-tick
  window; every other search keeps its place, and one that would enter
  the ring when its round ends unanswered goes to the recall rung,
  there ahead of the ring's
- Lost circuit answered: the first `Found` for a channel lost with a
  circuit → `SearchRequest::Seek`, once per loss: the others lost with
  it go back to the first early rung, those sent less than a round trip
  ago to the second
- Ring search answered, or one on the two rungs before the ring: every
  search of the ring joins the recall rung's line too and keeps its
  bucket and `attempt` (`SearchEngineState::boost_ring`); it leaves the
  rung sent in vain, or when its bucket's tick sends it
- Refused: the server's `CA_PROTO_CREATE_CH_FAIL` for one channel
  (`handle_create_ch_fail`), or a create reply with a bad native type →
  `SearchRequest::Schedule { reason: Refused }` → `Slot::Governed`
  until the next governor tick
- Undialable: a dial this process failed →
  `SearchRequest::Schedule { reason: Undialable }` → `Slot::Governed`
  until the next governor tick

## Connect sequence (client + server, success path)

```
Client                                    Server
──────                                    ──────
create_channel(cid)                       (idle)
SearchRequest::Schedule
   │
   ▼ UDP broadcast
SEARCH(cid, name)                ─────▶  parse, db.has_name? yes
                                          build VERSION + SEARCH reply
                                          (address field ~0)
SEARCH reply (server = source)   ◀─────  unicast UDP
   │
   ▼ Found
TransportCommand::CreateChannel
   │
   ▼ TCP connect to server_addr
TcpStream::connect              ─────▶   accept(), keepalive on
VERSION                          ◀─────  greeting, sent unasked
VERSION+HOST+CLIENT_NAME         ─────▶  set the circuit minor
                                          host = the name claimed; the peer's
                                          IP under asCheckClientIP = 1, the
                                          certificate's identity over mTLS
CREATE_CHAN(cid, pvname)         ─────▶  look up PV, alloc sid
                                          insert ChannelEntry
                                          send ACCESS_RIGHTS, CREATE_CHAN
ACCESS_RIGHTS(cid, bits)         ◀─────
CREATE_CHAN(cid, sid, type, n)   ◀─────
   │
   ▼ ChannelCreated event
ChannelInner.state = Connected
broadcast AccessRightsChanged
broadcast ConnectionEvent::Connected
restore_for_channel(cid, sid)
   │  (re-issue EVENT_ADD for each
   │   live subscription — no-op on
   │   first connect)
```

## Read sequence

```
Client                                    Server
──────                                    ──────
ch.get_with_timeout(t)
   │
   ▼ with_snapshot → ChannelSnapshotPublic {sid, native_type, writer, ...}
   │ writer.io.register_read(...) → ioid
   ▼
READ_NOTIFY(sid, dbr, n, ioid)   ─────▶  the channel's access level
                                          (ChannelRights) grants read?
                                          encode_dbr_into(frame, snapshot)
READ_NOTIFY(ECA_NORMAL, payload) ◀─────
   │
   ▼ circuit read_loop: io.claim_read(ioid)
   │ waiter.send(Ok(...))
   ▼
ch.get_with_timeout returns Ok((dtype, value))
```

On an error path the server answers `READ_NOTIFY` with the ECA status
in `cid`. The read loop claims the ioid the same way and `fail_read`
hands the waiter `Err(CaError::ServerError(eca_status))`, or
`Err(CaError::Disconnected)` for ECA_DISCONN.

## Write sequence

Identical structure with `WRITE_NOTIFY` replacing `READ_NOTIFY`.
Special cases:

- `put_nowait` uses `CA_PROTO_WRITE` (cmd=4). The server sends nothing
  back for a write that succeeds, and `CA_PROTO_ERROR` for one that is
  denied (`ECA_NOWTACCESS`) or fails (`ECA_PUTFAIL`); the client
  registers nothing in the circuit's `CircuitIo`.
- `put` with `data_type ∈ {DBR_PUT_ACKT, DBR_PUT_ACKS}` passes the same
  access check and put log as any other write. The server then
  acknowledges the record's alarm (`channel_io::put_alarm_ack`, C
  `putAckt`/`putAcks`) instead of writing the channel's field; a simple
  PV refuses it.

## Subscribe sequence

```
Client                                    Server
──────                                    ──────
ch.subscribe()
   │
   ▼ CoordRequest::Subscribe
   │ subscriptions.add(...)
   │ if connected: TransportCommand::Subscribe
   │ else: needs_restore=true (will be sent after reconnect)
   ▼
EVENT_ADD(sid, dbr, n, sub_id, mask) ──▶ on_event_add
                                         register_subscription: attach to
                                         the circuit's EventUser, post the
                                         initial snapshot
EVENT_ADD(ECA_NORMAL, payload)     ◀──── (initial, run_circuit_monitors)
   │
   │ ... time passes ...                  pv.set(...) → notify_subscribers
                                         → EventSink::post
EVENT_ADD(ECA_NORMAL, payload)     ◀──── (per change)

ch.unsubscribe (drop MonitorHandle)
   │
   ▼ CoordRequest::Unsubscribe
   ▼ TransportCommand::Unsubscribe
EVENT_CANCEL(sid, sub_id)          ────▶ cancel_subscription_reply
EVENT_ADD(empty payload)            ◀──── (stored EVENT_ADD header echoed)
```

On a channel the client may not read, the monitor is installed but
disabled: the client gets one `EVENT_ADD` with `ECA_NORDACCESS`, and
values once an access change grants read.

### Coalescing under load

If the producer (record processing) outpaces the consumer (TCP write),
the circuit's event ring fills. Each monitor reserves `EVENT_ENTRIES`
slots, and once free space falls to `EVENTSPERQUE` a post replaces
the monitor's last queued entry instead of appending. Until the
consumer has caught up, so does a post to a monitor that has its share
of the ring queued (`07-flow-control.md`, Layer 2):

```
producer notify_subscribers → EventSink::post:
    if monitor has an entry queued && (flow control on || space <= EVENTSPERQUE
                                       || circuit behind && monitor at its share):
        replace that entry in place
    else:
        append

consumer run_circuit_monitors (run_event_task on the blocking backend):
    loop: EventUser::poll_next → frame → outbox
```

This guarantees the **most recent value is always delivered**, at the
cost of intermediate values being dropped under sustained overload.

## EVENTS_OFF / EVENTS_ON (TCP-level flow control)

Both client and server participate. The client keys on OS socket-buffer
occupancy, as libca does (`tcpiiu.cpp:543-572`): after each received
frame `client/transport.rs::read_loop` checks for bytes still pending in
the socket. Pending bytes raise `contig_recv_msg_count`, and reaching
`protocol::max_contiguous_frames()` sends `EVENTS_OFF`; a clean socket
resets the count and, if flow control is on, sends `EVENTS_ON` at once.
Application backlog never counts.

On the server, `EVENTS_OFF` calls `flow_ctrl_on()` on the circuit's
`EventUser`. While it is on, a post replaces its monitor's last queued
entry when it has one, and `EventUser::poll_next` suspends the
circuit's consumer once no monitor has more than one entry queued (C
`event_read`, `dbEvent.c:947`). `EVENTS_ON` (`flow_ctrl_off()`) wakes the
consumer, which sends the queued backlog, the last entry per monitor
carrying the newest value.

The combined effect: under EVENTS_OFF the server's monitor updates stop
while its replies go on, and no events are lost from the perspective of
"the next delivered value will be current". This matches libca behaviour.

## Beacon anomaly path

```
Client                                    Server
──────                                    ──────
                                          (server starts up after restart)
                                          beacon_id = 0, 0, 1, 2 ... while the
                                          period doubles, 20 ms → 15 s
                                          (again after an iocPause ends)
                                          UDP to each beacon address, port 5065
            ┌─────────────────────────┐
            │ local CA repeater       │ ◀── beacon
            │ fan-out to subscribers  │
            └────────┬────────────────┘
                     │
                     ▼
              beacon_monitor task
                     │
                     │  beacon_id != last_id+1 OR period < estimate/3
                     ▼
              CoordRequest::ForceRescanServer
                     │
                     ▼
   coordinator:
     diag.beacon_anomalies++
     SearchRequest::BeaconAnomaly

   transport, per circuit to that server:
     WatchdogNotice::BeaconAnomaly → sticky flag; beacons stop
     refreshing the deadline, which expires on its own schedule
     idle expiry → ECHO; unanswered in 5 s → CircuitUnresponsive
```

Net effect: an IOC restart is detected within tens of milliseconds via
the fast beacon ramp, and the ring's searches are re-sent from the recall
rung, whose next expiry is at most 1.024 s away at the round-trip floor;
once the IOC answers, each answered round sends the next at once with
twice the datagrams. A surviving TCP circuit is not closed by the anomaly
or by an echo timeout: an unanswered ECHO marks it Unresponsive, and
only EOF or a socket error closes it.

## Disconnection paths

Two paths take channels off their circuit:

1. **TCP error** (read returns 0 or Err) → `TcpClosed` event.
2. **Server-initiated single-channel disconnect** (`SERVER_DISCONN`
   opcode) → only the named cid moves to Disconnected; other channels
   on the same TCP circuit stay alive.

An echo timeout ends no circuit. `CircuitUnresponsive` runs the same
`disconnect_channels` transition as those two, but leaves the channels
Unresponsive on the kept socket with no re-search, as C
`tcpiiu::unresponsiveCircuitNotify` does (`tcpiiu.cpp:899-941`).

`handle_disconnect` always:

- Fails the circuit's in-flight gets and put-callbacks
  (`CircuitIo::close`)
- Marks affected channels as Disconnected, broadcasts events
- Marks each affected subscription `needs_restore`
  (`SubscriptionRegistry::mark_disconnected`)
- Schedules re-search with backoff

Code: `client/mod.rs::handle_disconnect`.

## Server-side connection lifecycle

```
TCP listener.accept()
     │  IOC paused: held until iocRun
     │  draining:   closed
     ▼ ServedClient::new: takes the client's slot and gauge,
     │                    broadcast ServerConnectionEvent::Connected(peer)
     ▼ TCP_NODELAY, keepalive (15 s idle, 5 s probe interval)
spawn the client's task
     │
     ▼ TLS handshake, when the server has TLS (EPICS_CAS_TLS_HANDSHAKE_TMO)
     ▼ handle_client: fix the host identity, audit "connect",
     │                queue the VERSION greeting, start run_circuit_writer
     ▼
loop: wait for the first of
     │   an ACF reload              → re-send ACCESS_RIGHTS that changed
     │   a destroyed PV             → SERVER_DISCONN
     │   a parked read or a postponed request that can go on
     │   the writer failing
     │   received bytes (EPICS_CAS_INACTIVITY_TMO, only when set)
     │
     │  received, unparsed bytes: capped at accumulation_ceiling(), one
     │     largest body (16 MiB by default) + 24 B + 64 KiB
     │  per request: room for its reply first, then gates, then dispatch
     │  CREATE_CHAN check: < EPICS_CAS_MAX_CHANNELS      (only when set)
     │  EVENT_ADD check:   < EPICS_CAS_MAX_SUBS_PER_CHAN (only when set)
     │     over either: CA_PROTO_ERROR(ECA_ALLOCMEM), circuit closed
     │
     ▼ peer closed / error / inactivity / overflow / rate limit, or the IOC
     │ paused with every request received so far served
cleanup:
   stop the writer
   cancel_all_subscriptions: each ChannelMonitor's drop takes its
      subscriber off the PV or record
   drop the circuit's event consumer, with the answers still queued
   audit "disconnect" with the reason (CircuitEnd)
     ▼
ServedClient's drop: frees the slot and gauge, then
broadcast ServerConnectionEvent::Disconnected(peer)
```

`ServedClient` belongs to the client's task, so a failed TLS handshake, a
panic and an aborted server send `Disconnected` too. Neither an accept nor
a disconnect touches the beacon period; only
`CaServer::trigger_beacon_anomaly` and `beacon_anomaly_handle` restart it.

## Reasoning about correctness

A few invariants worth explicitly stating:

1. **Coordinator ownership**: only the coordinator task mutates
   `channels` and `subscriptions`. In-flight gets and put-callbacks
   live in each circuit's `CircuitIo`, which the caller registers into
   and that circuit's read loop claims from.

2. **Bounded memory**: every per-channel structure has a fixed
   upper bound. Per-subscription mpsc is bounded (256). A request that
   waits finds at most `0x58000` bytes queued on its circuit; one that
   cannot wait is refused with `ECA_ALLOCMEM` once the queue is past the
   circuit's cap, twice the sum of `0x58000` and one largest frame.
   Diagnostic history is bounded (256 events). There is no growth path
   on long-running soak.

3. **In-flight failure**: every operation that produces a future
   (read/write/subscribe/wait_connected) returns `Err(Disconnected)`
   or `Err(Timeout)` rather than hanging. This is enforced by
   `CircuitIo::close` for gets and put-callbacks; subscriptions emit no
   events while disconnected.

4. **Reconnection idempotency**: re-search after disconnect uses the
   same `cid`. The new `sid` from CREATE_CHAN replaces the old one in
   `ChannelInner.sid`. Subscription restore uses the new sid.
   Outstanding `ioid` from the disconnected period are aborted, so
   there's no risk of an old reply being misrouted to a fresh
   waiter.

5. **No leaks across IOC restart**: `c_ca_tools::ManagedIoc`'s `Drop`
   (test harness) plus the drop of each `ChannelMonitor`, which removes
   its subscriber, ensures both sides release resources promptly.
   Observable as `Disconnections == Reconnections` in `CaDiagnostics`
   after a soak run.

These invariants are exercised by the `stress_load` and
`interop_rust_client_c_ioc` test suites (see
[`../TESTING.md`](../TESTING.md)).
