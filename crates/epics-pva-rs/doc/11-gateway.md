# 11 — PVA gateway

`epics-bridge-rs::pva_gateway` is the Rust port of the legacy C++
PVA gateway `pva2pva/p2pApp`. It runs an upstream `PvaClient` and a
downstream `PvaServer` in the same process, deduplicating monitor
subscriptions across many downstream clients.

This page is the architectural reference. End-user usage is in
`crates/epics-bridge-rs/src/pva_gateway/mod.rs` (rustdoc) and the
`pva-gateway-rs` binary `--help`.

## Topology

```text
   downstream PVA clients
            │
            ▼
   ┌──────────────────┐         ┌────────────────────────┐
   │ PvaServer (DS)   │  uses   │ GatewayChannelSource   │
   │ in pva-rs        │────────▶│ (impl ChannelSource)   │
   └──────────────────┘         └──────────┬─────────────┘
                                           │ lookup / get / put
                                           ▼
                                ┌────────────────────────┐
                                │ ChannelCache           │
                                │  PV → ChannelEntry     │
                                │   ├ held channel       │  (one per PV)
                                │   └ UpstreamEntry      │  fan-out (one per
                                │      └ monitor task    │   PV and pvRequest)
                                └──────────┬─────────────┘
                                           │ pvmonitor / pvput
                                           ▼
                                ┌────────────────────────┐
                                │ PvaClient (US)         │
                                │ in pva-rs              │
                                └──────────┬─────────────┘
                                           ▼
                                  upstream PVA servers
```

## Components

| File | Type / function |
|------|-----------------|
| `channel_cache.rs` | `ChannelCache` — PV name → `ChannelEntry` (the held upstream channel and its `UpstreamEntry`s) behind one mutex, periodic 30s cleanup. |
| `channel_cache.rs` | `UpstreamEntry` — one upstream monitor task + cached snapshot + the queues of the downstream monitors it feeds. |
| `source.rs` | `GatewayChannelSource` — implements `ChannelSource`; bridges downstream ops to the cache. |
| `gateway.rs` | `PvaGateway` / `PvaGatewayConfig` — builds + owns the cache + downstream server. |
| `status.rs` | `GatewayStatus` — the status PVs. |
| `control.rs` | `ControlSource` — the control PVs. |
| `error.rs` | `GwError` — typed gateway-side errors. |
| `bin/pva_gateway_rs.rs` | `pva-gateway-rs` daemon binary. |

## Lifecycle of a downstream op

### Search (`claims`)

1. Downstream PVA client UDP-broadcasts `SEARCH name`.
2. The gateway's downstream `PvaServer` UDP responder calls
   `GatewayChannelSource::claims(name)`.
3. `claims` calls `ChannelCache::search(name)`. The first search for a PV
   opens its upstream channel, without a monitor, and the cache holds it.
4. Channel connected → server emits SEARCH_RESPONSE.
5. Not connected yet → no response now. The server asks once more when the
   channel connects, for up to 30s, and responds then.
6. The downstream client opens TCP and creates its channel, which waits up
   to `connect_timeout` (default 5s) for the upstream channel
   (`ChannelCache::admit_connection`), and starts ops.

The cache looks up and inserts under one lock, so two concurrent searches
for the same PV never open two upstream channels, and two concurrent
monitors with the same pvRequest never start two upstream monitor tasks.

### Get (`read_checked`)

1. `GatewayChannelSource::read_checked` forwards a GET to the upstream
   server, on the upstream channel the cache holds.
2. The cached monitor snapshot never answers a GET, as in p2pApp.
3. Each server of a `pva-gateway-rs` JSON config makes one upstream GET per
   PV at a time, as p4p: a GET made while one is under way gets that one's
   answer. With `getholdoff` (seconds, default 0) in the `servers` entry, a
   GET made less than that after the last upstream GET waits `getholdoff`,
   and one upstream GET then answers all that wait.

### Monitor (`subscribe_seeded`)

1. The source finds or creates the `UpstreamEntry` for the PV and the
   client's pvRequest.
2. It registers the downstream monitor's own queue there, sized by the
   monitor's `queueSize`:
   - the cached snapshot comes first (so the downstream client
     immediately sees the current value, matching pvxs),
   - the entry then posts each upstream event into every queue,
   - an event for a full queue merges into the queue's newest one, with
     the changed and overrun bits of both, as p2pApp's overflow element
     does; the upstream is never slowed down.
3. The downstream server's monitor pipeline drains the queue and
   serializes each event into a `MonitorElement` frame.

One upstream subscription serves N downstream subscribers. Mirrors
p2pApp `MonitorCacheEntry` / `MonitorUser` fan-out.

### Put (`open_put`)

1. The downstream PUT op opens one upstream PUT op with the same
   pvRequest, under the downstream user's own identity, so the upstream
   IOC's access security sees that user.
2. Each put forwards the value typed, with the changed bits the client
   sent, once the gateway's ACF grants it.
3. The upstream server's answer goes back to the client.

Named users' PUTs and RPCs go upstream on connections of their own, for all
users together at most half the process's soft open-file limit (512 of
1024; `ulimit -n` or systemd's `LimitNOFILE` raises it). At that number the
user idle longest loses theirs, and if none is idle the PUT or RPC fails at
once with "no upstream connection to spare for this user".

## Cache cleanup

A 30s tick (matches p2pApp `cacheClean`) scans every entry:

- `drop_poke == true` → reset to false and keep ("recently used").
- `drop_poke == false && subscriber_count == 0` → evict.

`drop_poke` is bumped by every `lookup` / `subscribe`. So an entry
that's been completely idle for one full tick AND has no live
downstream monitors is dropped; the upstream monitor task is
aborted via `AbortOnDrop`. A held upstream channel ages the same way,
bumped by searches and channel creations, and stays while a downstream
channel is open on it.

## Quick start

```rust
use std::time::Duration;
use epics_base_rs::runtime::task::{Period, Reactor};
use epics_bridge_rs::pva_gateway::{PvaGateway, PvaGatewayConfig};
use epics_pva_rs::server_native::PvaServerConfig;

# async fn run() -> epics_bridge_rs::pva_gateway::error::GwResult<()> {
let cfg = PvaGatewayConfig {
    upstream_client: None,                                  // builds default
    server_config: PvaServerConfig {
        tcp_port: 5076,                                     // downstream listen
        udp_port: 5077,
        ..PvaServerConfig::default()
    },
    cleanup_interval: Period::new(Duration::from_secs(30)).unwrap(),
    connect_timeout: Duration::from_secs(5),
    ..PvaGatewayConfig::default()
};
let reactor = Reactor::current().expect("called on a runtime");
let gw = PvaGateway::start(&reactor, cfg)?;
gw.run().await?;
# Ok(())
# }
```

Or via the binary:

```bash
pva-gateway-rs --tcp-port 5076 --udp-port 5077 -vv
```

## Access control

Access control follows p4p's gateway. Each `servers` entry of the
`pva-gateway-rs` JSON config takes these keys, with paths relative to
the config file:

| key | meaning |
|-----|---------|
| `access` | ACF for the proxied PVs. Without it the gateway checks nothing and leaves access to the upstream IOCs, as pva2pva does. |
| `pvlist` | Which names each client is answered for, the upstream name each one forwards to, and the ASG and ASL of its ACF check. Without it every name is served unchanged. |
| `putlog` | gateway-rs extension: the file for the put log below. Servers naming one path share one writer. |
| `acf_client` | The client the ACF's `INP` channels are read through, by default the server's first client. A name that is no configured client fails validation. |

`dual-gateway-rs` takes `access`, `pvlist` and `putlog` in its `[pva]`
section or as `--pva-access`, `--pva-pvlist` and `--pva-putlog`, and
reads `INP` channels through its PVA upstream client. In code these are
`PvaGatewayConfig::policy` (`GatewayPolicy::load`), `putlog` and
`inp_client`.

The pvlist is read in p4p's syntax (`PvListSyntax::P4P`): patterns
are Python `re`, matched against the whole name read as UTF-8, and an
`ALIAS` target expands as p4p's does, `\N` being the rule's group N,
`\g<0>` the name and `\g<name>` the group of that name, empty when
another grant's pattern defines it.
p4p numbers the rule's group N as the groups of the
grants below it, plus one for the group it wraps the rule in, plus N, and
Python reads at most two digits of that number as a group, so once it
passes 99, `\N` reads as p4p reads it: as an
octal escape, as another rule's group, which is empty, or as the whole
name, with the remaining digits after it. A target Python's template
parser refuses (a bad escape, an octal escape past `\377`, a group name
no grant defines) loads, as in p4p, which raises expanding it: a name its
rule wins is refused, with a warning naming the line when the file loads.
p4p then also bans the client's host for a while; this gateway bans
nothing. A line without an ASL gets 0, and an ACF rule of a lower level than
its name's grants nothing, as in C; p4p compares no levels. A malformed line
refuses the file, as in p4p. So does a pattern the `regex` crate cannot match as Python does:
lookaround, backreferences, conditional and atomic
groups, possessive repeats, `\N{...}`, `\b`/`\B` outside `(?a:...)`,
`(?a:...)` ignoring case, a global `(?flags)` (p4p's joined pattern
refuses those on Python 3.11 and later) and, ignoring case, a range past
U+FFFF. So does a group name two patterns p4p joins into one define:
every `ALLOW` and `ALIAS` pattern, or the `DENY` patterns of one address
with those of every host. So does an `ALIAS` target the `regex` crate
cannot expand as p4p does, unless Python's template parser refuses it
too: one naming a group of p4p's joined pattern (`\g<N>`, or `\N` after a backslash), or
one naming a group inside a repeat that can run more than once, or any
group or the whole match of a pattern that repeats more than once
something that can match nothing: there Python and the `regex` crate can
capture different text.
A pattern or `ALIAS` target spelling `\(` `\)` `\|` `\{` `\}` `\+` or `\?`
loads, as in p4p, with a warning naming the line: ca-gateway groups and
alternates with the first three, and in p4p syntax each matches the
character itself (a target keeps the backslash), so a `DENY` copied from
a ca-gateway pvlist stops denying what it meant to. A name an `ALIAS`
target expands to nothing for is refused, as p4p refuses an empty
upstream name.
As in p4p, only a `#` first on a line starts a comment, and an ASL
Python's `int` cannot read refuses the file (one past 32 bits takes the
bound). `EVALUATION ORDER DENY, ALLOW` logs p4p's warning and changes
nothing, so a matching `DENY` always refuses; `EVALUATION ORDER` takes
p4p's spelling only, capitals with `, ` between the two. p4p reads the
file bottom up and skips a line whose pattern text an `ALLOW` or `ALIAS`
line below it has, so a `DENY` above such a line denies nothing.
`PATTERN` and `PV`, ca-gateway's synonyms of `ALLOW`, are unknown
commands, as in p4p. The file is read as UTF-8, as p4p reads it, so
one that is not refuses to load. Lines and words break as Python's `str` breaks
them: any Unicode line break ends a line, Unicode whitespace separates
words, and a comma stays in its word, so `DENY FROM h1,h2` names one
host; a command is read in `str.upper`'s capitals, so `alıas` is
`ALIAS`. A file with no bytes in it serves every name, as p4p reads it
as `.* ALLOW`. A `DENY FROM` host resolves as p4p's
`socket.gethostbyname` resolves it, so `010.0.0.1` is `8.0.0.1`, and one
that does not resolve, `1.2.3.4:5` among them, refuses the file, as in
p4p. A `$` matches before a name's final newline as Python's does; one
that something able to read a newline follows refuses the file, where
p4p loads it, as the `regex` crate cannot match it as Python does. Search
and channel
creation match against the client's address, so `DENY FROM host`
withholds a name from that host only; host names resolve when the file
loads. A name there stands for the first IPv4 address `gethostbyname`
gives, as in p4p: a client on another IPv4 address of that host or over
IPv6 is not refused, and an IPv6 address there refuses the file. To keep
every address of a host out, let in the hosts you want by a `HAG` in the
ACF instead. `ALIAS` maps the downstream name to the upstream name for every
operation, and the upstream cache is keyed by the upstream name. A
refused name never opens an upstream channel. Before any pvlist reads a
name, with a pvlist or without, the gateway refuses an empty name and one
holding a newline, a deliberate deviation: no EPICS name carries either,
and p4p's answers for them turn on its regex quirks (the pattern it joins
from no `DENY`, a single grant's empty match, `$` before a final newline).

The ACF is C's, and its rules also take p4p's words:

| rule | grants |
|------|--------|
| `READ` | GET and MONITOR |
| `PUT` | PUT, and reads |
| `RPC` | RPC, and reads |
| `WRITE` | PUT and RPC, and reads |
| `UNCACHED` | nothing by itself: `asTest` reports it, but `record._options.cache` false still shares the upstream subscription |

What the matching rules grant adds up. The `control_acf` takes the same
words, a control RPC needing `RPC` or `WRITE`. Every other server and the
CA gateway ignore a rule with `PUT`, `RPC` or `UNCACHED`, as C does.

In a rule with `PUT`, `RPC` or `UNCACHED` every clause must hold, as in
p4p: `UAG(ops) UAG(beamline)` asks for a user in both groups,
`UAG(ops,beamline)` for one in either. A rule with one of C's words takes
the names of all its `UAG`s as one list, and so of its `HAG`s, and only
its last `CALC`, as C does.

A `CALC` in a rule with `PUT`, `RPC` or `UNCACHED` is a Python expression,
as in p4p, and holds from 0.5 up; `CALC("0<A<10")` is true between the two.
It may have numbers, `A` to `U`, `+ - * / // % **`, `& | ^ ~ << >>`,
comparisons, `and`, `or`, `not`, parentheses, `True`, `False`, `abs`, `min`,
`max` and `round` of one number. One with anything else, C's `&&` and `=`
among them, or longer than 4096 bytes grants nothing and is logged; so does
one for which Python would raise or whose whole numbers pass 64 bits,
unlogged. An input counts with its
last value whatever its alarm, and as 0 while it is not connected or its
value is no number. In a rule with one of C's words `CALC` is C's: a result
of 1 holds, and an input that is `INVALID`, not connected or no number makes
it false.

A `UAG` or `HAG` must be defined above a rule with one of C's words that
names it, as in C. A rule with `PUT`, `RPC` or `UNCACHED` takes groups from
anywhere in the file, as p4p does; one that is defined nowhere has no
members, which is logged.

A `HAG` lists hosts by address or by name, and a client matches by the
address it connects from, never by a name it claims. The gateway resolves
the names when it loads the file, at start and at `<prefix>:reload`, and not
again until the next load, as p4p does. A name stands for the host's IPv4
addresses alone, as in p4p and C, and matches each of them. To let in a
client that connects over IPv6, write its address in the `HAG`. The load
waits 10 s for the names; one without an IPv4 address by then matches
nobody, which is logged, and the file still loads.

Reads differ from p4p, whose gateway lets every client read each name the
pvlist admits and accepts `READ` for compatibility alone. Here a client no
rule lets read gets no GET or MONITOR, as from an IOC with that ACF. To
have p4p's reads, add this line to each ASG:

```text
RULE(1,READ)
```

A load logs one line naming the groups without a rule that lets every
client read.

A PUT granted by an ACF `TRAPWRITE` rule writes one line in p4p's
format (`pvxs_gw.cpp`) before it is forwarded, with `-> value` when the
PUT carries a scalar or array `value`:

```text
2026-12-04 10:15:02.123456789 ca/alice@10.0.0.5:51234 GW:PV as US:PV -> 1.5
```

The ACF's `INPA`…`INPU` channels are monitored through `acf_client`,
and each update re-evaluates `CALC` rules for live monitors and the next
operation. A new load reaches the access check only once every input has
its first reading or 4 s have passed, as C `gateAsCa` waits. Until then
searches and channel creations wait and existing channels keep the
previous policy, so no client is refused by a `CALC` rule over an input
not yet read. A `control_acf` has no client: no `CALC` that reads an input
holds there.

`<prefix>:reload`, writable when `control_acf` is set, re-reads the ACF
and the pvlist together; a `path` argument replaces the ACF path. Both
files load before either is swapped in, so a failed reload keeps the
running policy.

## Status PVs

A `servers` entry of the `pva-gateway-rs` JSON config with `statusprefix`
serves p4p's status PVs, each named by the prefix as it is written
(`"GW:"` gives `GW:clients`) and this suffix:

| suffix | content |
|--------|---------|
| `clients` | the upstream servers connected |
| `cache` | the upstream PVs cached |
| `stats` | the number of cached channels (`ccacheSize`) and monitors (`mcacheSize`) |
| `refs` | client contexts, connections, channels, servers and monitors: the number and its change, only of the types whose number changed at the last update |
| `StatsTime` | how long the last update took, in seconds |
| `us:bypv:tx`, `us:bypv:rx`, `ds:bypv:tx`, `ds:bypv:rx` | the ten PVs with the highest byte rate, to and from the upstream servers (`us`) and the downstream clients (`ds`) |
| `us:byhost:tx`, `us:byhost:rx`, `ds:byhost:tx`, `ds:byhost:rx` | the same by server or client |
| `poke` | a PUT updates all but the rates now; it needs `WRITE` in the server's ACF, if there is one, and `readOnly` refuses it |
| `threads` | RPC: the gateway's threads |
| `asTest` | RPC `pv=`, with `user=`, `peer=` and `roles=` for another client than the caller: what the ACF grants |
| `asDebug` | RPC: the ACF's inputs and their values |

They are updated every 30s. Every client may read them: the pvlist does not
apply to them, nor the ACF, `poke` apart. One gateway has one set of values,
over all its clients and servers, whichever prefix it is read by. The
top-level key `statsdb` names an sqlite file for the rate tables.
`dual-gateway-rs` serves no status PVs.

`control_prefix`, which `dual-gateway-rs` has too, serves a few more:
`<prefix>:cacheSize`, `:upstreamCount`, `:liveSubscribers` and `:report`,
and the RPCs `:flush`, `:drop` and `:reload`, refused without `control_acf`.

## Gaps vs pvxs / p2pApp

The current implementation covers the read / monitor / put / RPC paths.
Open work:

- **No GUID-based server tracking** — relies on `PvaClient`'s own
  beacon-driven reconnect. pvxs gateway tracks upstream GUIDs to
  detect IOC restarts; we get the same effect via the underlying
  client.
