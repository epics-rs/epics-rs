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
                         │ the top rung unanswered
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
  searches move to the tail of rung 8 in the order the ring would send
  them (`SearchEngineState::beacon_anomaly`), but one an earlier anomaly
  moved that nothing has sent since; that rung resends them at its
  frames per try, or faster where `RequestLine::floor` must to send every
  one within the ring's 15-tick window; every other search keeps its
  place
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
VERSION+HOST+CLIENT_NAME         ─────▶  set the circuit minor
                                          state.hostname = peer.ip()
                                          (or client-supplied if env)
CREATE_CHAN(cid, pvname)         ─────▶  alloc sid, look up PV
                                          send ACCESS_RIGHTS, CREATE_CHAN
                                          insert ChannelEntry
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
READ_NOTIFY(sid, dbr, n, ioid)   ─────▶  channel_access[sid] check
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

- `put_nowait` uses `CA_PROTO_WRITE` (cmd=4). Server does **not** send
  any reply; the client registers nothing in the circuit's `CircuitIo`.
- `put` with `data_type ∈ {DBR_PUT_ACKT, DBR_PUT_ACKS}` is routed by
  the server to the record's ACKT/ACKS field via
  `db.put_record_field_from_ca` — never to the channel's normal write
  path.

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

### Coalescing under load

If the producer (record processing) outpaces the consumer (TCP write),
the circuit's event ring fills. Each monitor reserves `EVENT_ENTRIES`
slots, and once free space falls to `EVENTSPERQUE` a post replaces
the monitor's last queued entry instead of appending:

```
producer notify_subscribers → EventSink::post:
    if monitor has an entry queued && (flow control on || space <= EVENTSPERQUE):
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
`EventUser`. While it is on, `EventUser::poll_next` suspends the
circuit's consumer, and a post replaces its monitor's last queued
entry when it has one. `EVENTS_ON` (`flow_ctrl_off()`) wakes the consumer, which sends
the queued backlog, the last entry per monitor carrying the newest
value.

The combined effect: under EVENTS_OFF the server's TCP write rate goes
to zero, but no events are lost from the perspective of "the next
delivered value will be current". This matches libca behaviour.

## Beacon anomaly path

```
Client                                    Server
──────                                    ──────
                                          (server starts up after restart)
                                          beacon_id = 0..1..2..  fast ramp 20ms→15s
                                          UDP broadcast to 5065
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
the fast beacon ramp, and the ring's searches are re-sent from rung 8,
whose next expiry is at most 8.192 s away at the round-trip floor; once
the IOC answers, each answered round sends the next at once with twice
the datagrams. A surviving TCP circuit is not closed by the anomaly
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
     │
     ▼ enable keepalive(15/5/3)
     ▼ broadcast ServerConnectionEvent::Connected(peer)
     ▼
spawn handle_client(stream, peer)
     │
     │  inactivity timeout: read with EPICS_CAS_INACTIVITY_TMO (only when set)
     │  accumulated buffer: capped at 1 MB
     │
     │  CREATE_CHAN check: < EPICS_CAS_MAX_CHANNELS    (only when set)
     │  EVENT_ADD check:   < EPICS_CAS_MAX_SUBS_PER_CHAN (only when set)
     │
     ▼
loop: read frame → dispatch → reply
     │
     ▼ on EOF / error / inactivity / overflow
cleanup:
   for each subscription: task.abort(); pv.remove_subscriber
broadcast ServerConnectionEvent::Disconnected(peer)
beacon_reset.notify_one()    ← so clients see departure quickly
```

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
   (test harness) plus `pv.remove_subscriber` in cleanup ensures both
   sides release resources promptly. Observable as `Disconnections == Reconnections`
   in `CaDiagnostics` after a soak run.

These invariants are exercised by the `stress_load` and
`interop_rust_client_c_ioc` test suites (see
[`../TESTING.md`](../TESTING.md)).
