# 07 — Flow control and backpressure

CA has flow control at two layers: a TCP-level pause/resume protocol
(`EVENTS_OFF` / `EVENTS_ON`) and per-subscription buffering with
"drop-oldest, keep-newest" coalescing. `epics-ca-rs` implements both
on both ends of the wire.

## Layer 1 — TCP-level flow control (EVENTS_OFF / ON)

### Protocol

The client sends `CA_PROTO_EVENTS_OFF` (cmd 8) to ask the server to
stop emitting any monitor updates. `CA_PROTO_EVENTS_ON` (cmd 9)
resumes. Both are payloadless headers.

The signal is **per virtual circuit** (per TCP connection), not per
subscription. While EVENTS_OFF is in effect, the server pauses every
subscription tied to that client.

### Client side: when do we send EVENTS_OFF?

Keyed on **OS socket-buffer occupancy**, never on how far behind the
application is — this is libca's rule verbatim (`tcpiiu.cpp:543-572`).

After each received frame is processed, `client/transport.rs::read_loop`
asks the OS whether unread bytes are *still* sitting in the socket
receive buffer (C `bytesArePendingInOS()`, an `ioctl(FIONREAD)`):

- **Bytes still pending** → increment `contig_recv_msg_count`. Once it
  reaches `protocol::max_contiguous_frames()`, the circuit is busy: send
  `EVENTS_OFF`.
- **Socket read clean** → reset `contig_recv_msg_count` to 0 and, if
  flow control is active, send `EVENTS_ON` *immediately*. C's comment:
  "if no bytes are pending then we must immediately switch off flow
  control w/o waiting for more data to arrive" (`tcpiiu.cpp:559-561`).

`max_contiguous_frames()` is C `cac.cpp:233-237`: the base trigger is
`contiguousMsgCountWhichTriggersFlowControl` = 10 (`iocinf.h:62`), scaled
by how many 16 KiB receive buffers one max-size array occupies, so a
circuit configured for large waveforms tolerates proportionally more
contiguous frames before tripping.

There is **no consumer-queue counter and no hysteresis**. libca has
neither, and a counter keyed on consumer backlog would let one
application that stops polling its `MonitorHandle` hold `EVENTS_OFF` down
for every *other* subscription on the same circuit — a state libca cannot
reach, because the moment the socket drains it emits `EVENTS_ON`.

Per-subscription buffering (the bounded channel plus the coalesce slot,
layer 2 below) is entirely separate and never reaches the wire.

### Server side: how do we honour it?

There is no gate object of its own. The flag lives on the circuit's
event user — `ClientState::event_user` (`server/tcp.rs`), C's
`client->evuser` — and the `EVENTS_OFF` / `EVENTS_ON` dispatch arm
in `server/tcp.rs::dispatch_message` does nothing but call `flow_ctrl_on()` /
`flow_ctrl_off()` on it
(`EventUser`, `crates/epics-base-rs/src/server/event_queue.rs`).

The event queue owns both rules that follow from the flag, so no
monitor task has to test it:

1. **Suspend.** The circuit's one monitor consumer,
   `server/tcp.rs::run_circuit_monitors` (`run_event_task` on the
   blocking backend), awaits `EventUser::poll_next`
   (`crates/epics-base-rs/src/server/event_queue.rs`), C
   `event_task`, which takes entries in ring order across every
   monitor on the circuit. It suspends on exactly C's `event_read`
   condition — `flowCtrlMode && nDuplicates == 0`, no drain pass in
   flight (`QueInner::may_drain`) — so the consumer has no pause branch
   of its own; `flow_ctrl_off` wakes every suspended reader on the
   circuit.
2. **Coalesce.** `EventSink::post`, C `db_queue_event_log`, replaces
   the monitor's *last* queued entry in place when it already has one
   queued and the queue is in flow control or within `EVENTSPERQUE`
   of full, or the monitor has its share of a circuit that is behind
   (Layer 2, server side), leaving ring occupancy and `nDuplicates`
   untouched; otherwise it appends.

So EVENTS_OFF stops writes to the TCP socket without losing state, and
on EVENTS_ON the client receives the queued **backlog** — each earlier
distinct entry as its own frame — with only the newest entry per
monitor collapsed to the latest value. It is not a latest-value-only
resume; that was the pre-R8-21 / R8-22 behaviour, replaced by
`f057dc49` and `c45e60a8`.

## Layer 2 — Bounded monitor queues

CA has no on-wire contract for "the server's per-subscription queue
overflowed" — that's an internal property of each end. Both
`epics-ca-rs` ends bound their monitor queues and, at the bound,
replace the newest held value instead of growing.

### Client side

`CaChannel::subscribe_handle` (`client/mod.rs`) creates a bounded
mpsc of `resolve_monitor_queue_size(EPICS_CA_MONITOR_QUEUE)` entries
(default 256, floor `MIN_MONITOR_QUEUE_SIZE` = 10) and pairs it with a
`CoalesceSlot` in a `Consumer::Handle`.

When an EVENT_ADD arrives, the circuit's read loop calls
`SubscriptionSink::data`, which decodes the payload to a `Snapshot` and
hands it to `Consumer::value` (`client/subscription.rs`). A paused subscription's value goes to the
slot (`CoalesceSlot::route_value`); otherwise it is `try_send` to the
channel: `Delivered` on success, `Slotted` when the channel is full,
`ConsumerGone` when it is closed.

A full queue puts the newest value in the coalesce slot, replacing the
one there, as C `db_queue_event_log` replaces its last entry. A closed
one means the application dropped its `MonitorHandle`, and the
coordinator cancels the subscription. The read loop never waits on a
consumer, so a slow application slows no circuit; the pressure reaches
the server as `EVENTS_OFF` and server-side merging, as in C libca.

If your application needs lossless delivery, increase
`EPICS_CA_MONITOR_QUEUE` and ensure `MonitorHandle::recv` is called
in a tight loop.

### Server side

Each circuit has one event user (`EventUser`, C `event_user`) and its
ring (`EvQue`, C `event_que`); a monitor attaches to it, and the PV or
record holds the producer half as `Subscriber::sink`, an `EventSink`.
`notify_subscribers` posts through the sink (`EventSink::post` and its
`post_in` / `post_parts` forms), the only way into the ring, and the
circuit's consumer (`run_circuit_monitors`, or `run_event_task` on the
blocking backend) is the only way out. The ring is bounded by
construction: each attached monitor reserves `EVENT_ENTRIES` slots,
and once ring space falls to `EVENTSPERQUE`
(`EPICS_CAS_MAX_EVENTS_PER_CHAN`) a post replaces the monitor's last
queued entry instead of appending. From then until the consumer finds
nothing left to take, the circuit is behind, and a post also replaces
once its monitor has an equal share of the ring's places queued
(`QueInner::limit`). A `LogKind::Ref` monitor (a field C
does not copy into the queue) queues at most one entry, which reads
the field at delivery.

This guarantees the **most recent value is always delivered**, even
under sustained producer overload, at the cost of intermediate values
being dropped.

## Send-side backpressure (transport)

Distinct from the EVENTS flow control above: a request waits for its
circuit's outgoing queue, as libca's `eliminateExcessiveSendBacklog`
waits in `tcpiiu::flush`.

Every frame a circuit sends is queued through
`DirectServerWriter::send_frame`, which counts its bytes in the
circuit's `CircuitIo`; `write_loop` subtracts each batch once it is on
the wire. An async request (`get_with_timeout`, `put_with_completion`,
`put_nowait`, `subscribe`, ...) that finds more than `0x58000` bytes queued
(`ca_client_context::flushBlockThreshold`) waits until the queue is
back at 256 KiB (`comQueSend::flushBlockThreshold`), and fails with
`Disconnected` only if the circuit turns unresponsive or closes, or with
`Timeout`, unsent, once the wait outlasts a timeout the request takes; a
subscribe goes ahead either way, as `ca_create_subscription` does. The
circuit itself queues the requests that wait, in the order made, as it
drains (`CircuitIo::advance`): one whose future is kept without being
polled is sent in its turn and holds up none behind it, and one dropped
before its turn is not sent. A
request its caller cannot await (`put_no_callback`, `put_callback`,
`get_callback`) blocks its thread for the same wait, as
libca's `ca_array_put` does (`oldChannelNotify.cpp:498`). One made from a
client callback, or from a thread whose executor cannot hand its tasks
over, queues at once, as a request from libca's callback thread does,
unless the queue is already past the circuit's cap, twice the sum of
`0x58000` and the largest frame: one of `EPICS_CA_MAX_ARRAY_BYTES`, or a
larger one the circuit has queued, as nothing bounds a send by that
variable. Past it the request is refused with `ECA_ALLOCMEM`, unsent,
libca's answer to a request it cannot allocate
(`oldChannelNotify.cpp:530-532`), or with `Disconnected` if the circuit
is unresponsive or closed. Clears, cancels, echoes and subscriptions are
never refused. A stalled queue never closes the circuit.

Each batch the write loop sends goes through `send_on_circuit`, which
carries the `EPICS_CA_CONN_TMO` send watchdog (C `tcpSendWatchdog`). A
stalled write does not end the circuit: on expiry the data circuit's
`CircuitSendWatch` either restarts the watchdog while the read side is
mid-message, or marks the circuit unresponsive (`UnresponsiveGate`,
`TransportEvent::CircuitUnresponsive`) and waits, keeping the batch
and resuming from the byte it stopped at. Only the read-side echo
watchdog declares the circuit dead; a 0-byte write or a socket error
ends it at once.

## Producer rate limiting (search engine)

A separate kind of "flow control" applies to UDP search, in two
stages (`client/search.rs`).

A new or reconnecting search climbs the early rungs, libca's search
timers below the ring's tick, and there the rate adapts
to responses as in C `searchTimer::expire`: a rung's expiry sends at
most `frames_per_try` datagrams and leaves the rest of its waiting
cids in line, but sends at least `RequestLine::floor`, worked out at
each expiry from the cids then in line: enough, at the rung's current
period, to send each within the ring's `RING_SPILL_WINDOW` (15) ticks
of joining, whatever the round-trip estimate does, the ring's own pace.
While rounds are answered in full, the rung sends each next round at
once; a round that lost a reply costs it a period, as in C. A fully
answered round doubles `frames_per_try` up to the
congestion threshold, then raises it by `1 / frames_per_try` a round
while below 64; any loss halves the threshold and restarts
from one datagram (`EarlyRung::end_round`). A search that leaves its
round unanswered does not count in it (`Round::take_out`). A burst of new
channels, or of the ring's searches a beacon anomaly or an answer sends to
the recall rung, is paced this way. The channels lost with a circuit,
or opened in one pass of links, are not once one of them is answered
(`RequestLine::push_owed`): each is sent once in datagrams beside those
of the first rung's `frames_per_try`, or of the second's if it was sent less
than a round trip ago, 64 a round with them, and changes no rating; only
`expire` ends a round. Those a link's record waits for are sent this way on
each of the first three rungs, on the second and third only if one round
takes them all (`may_ask_again`). The 64 bound one rung's round: two rungs
due together send 65 to 67, IOCs restarting one after another draw up to
128 within 32 ms.

A search still unanswered on the last rung at a tick moves to a fixed
`N_SEARCH_BUCKETS = 30` ring that advances one bucket per tick, each
pending cid in exactly one bucket, so the per-tick datagram count is
O(N / 30) rather than O(N): there the load shaping is
structural rather than a response-rate feedback loop
(`client/search.rs::process_bucket`). The tick is derived so one full
revolution equals the resolved `EPICS_CA_MAX_SEARCH_PERIOD`:
`tick = period / N_SEARCH_BUCKETS` (`client/search.rs::normal_tick_for`),
which is 10 s at the 300 s default and never below 2 s.

## Inactivity / liveness watchdogs

Not flow control per se, but related — they bound how long
unresponsive ends can pin resources:

| Layer | Watchdog | Default |
|-------|----------|---------|
| Client TCP | echo idle timeout | 30 s (`EPICS_CA_CONN_TMO`) |
| Client TCP | echo response timeout | 5 s |
| Client TCP | send watchdog (marks unresponsive, does not close) | 30 s (`EPICS_CA_CONN_TMO`) |
| Server TCP | inactivity timeout | off (`EPICS_CAS_INACTIVITY_TMO` opts in) |
| Server TCP | OS keepalive | 15 s idle / 5 s probe |
| Beacon monitor | re-register interval | 5 min |

When any other watchdog fires, the affected connection is closed, which
funnels into the disconnect → re-search → reconnect path documented
in [`05-state-machines.md`](05-state-machines.md).

## Tuning summary

For a high-throughput consumer (many monitors at high rates):

```bash
EPICS_CA_MONITOR_QUEUE=2048           # bigger client queue
EPICS_CA_MAX_SEARCH_PERIOD=60         # faster search recovery
```

For a server expecting many slow clients:

```bash
EPICS_CAS_MAX_CHANNELS=16384          # opt into a per-client channel cap (default: unbounded)
EPICS_CAS_INACTIVITY_TMO=300          # opt into an idle cap (default: off)
EPICS_CAS_BEACON_PERIOD=15            # default
```

For a write-heavy, low-monitor workload:

```bash
# defaults are fine; the bottleneck is record processing not CA
```

For diagnostics:

```bash
# inspect at runtime via CaClient::diagnostics()
# or at the end of a soak with `ca-soak`
```
