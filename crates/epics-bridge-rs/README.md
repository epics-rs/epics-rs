# epics-bridge-rs

EPICS protocol bridge/adapter hub for [epics-rs](https://github.com/epics-rs/epics-rs).

Hosts multiple bridge implementations as feature-gated sub-modules:

- **`qsrv`** (default) — Record ↔ pvAccess channels (C++ QSRV equivalent)
- **`ca_gateway`** (default) — CA fan-out gateway (C++ ca-gateway equivalent)
- **`pvalink`** — `{pva:…}` links for record INP/OUT, pulled in by `qsrv`
- **`pva_gateway`** — PVA-to-PVA proxy, with tower-style middleware and a
  multi-tenant variant
- **`pvlist`**, **`putlog`**, **`acf_inp`** — the pvlist parser, the put-log
  writer and the ACF `INP` channel watcher, shared by both gateways

## Feature levers

Every bridge is its own feature, and each has a `-bin` companion that adds
only the CLI (`clap`, `tracing-subscriber`) for its binary:

| feature | what it selects |
|---|---|
| `qsrv-core` | the QSRV bridge without the client stack — the configuration an RTEMS IOC builds, and the twin of `epics-ca-rs/client-core` |
| `qsrv` (default) | `qsrv-core` plus `pvalink`, `calink-core` with the full CA client, and the PVA client/TLS stack |
| `calink-core` | the network half of the `ca` link set over `epics-ca-rs/client-core`; a link to a local record resolves in `epics-base-rs` without it |
| `ca-gateway` (default) | the CA fan-out gateway |
| `ca-gateway-tls` | the gateway over `epics-ca-rs/experimental-rust-tls` |
| `pvalink` | `{pva:…}` record links on their own |
| `pva-gateway` | the PVA-to-PVA proxy |
| `dual-ioc` | one IOC serving CA and PVA together |
| `dual-gateway` | the CA and PVA gateways in one process, TOML-configured |
| `all-bridges` | every bridge and every binary |
| `bringup-probes` | forwards `epics-pva-rs/bringup-probes` to the RTEMS measurement image |

No C dependencies. Just `cargo build`.

**Repository:** <https://github.com/epics-rs/epics-rs>

## qsrv — Record ↔ PVA bridge

Corresponds to C++ EPICS QSRV (`modules/pva2pva/pdbApp/`). Translates between `epics-base-rs` record state and `epics-pva-rs` PVA data structures, allowing pvAccess clients to read, write, and monitor EPICS database records.

```
PVA Client <--> [epics-pva-rs server] <--> BridgeProvider <--> PvDatabase
```

## ca_gateway — CA fan-out gateway

Pure Rust port of [EPICS ca-gateway](https://github.com/epics-modules/ca-gateway). A Channel Access proxy that:

- Accepts downstream client connections (CA server side, via `epics-ca-rs`)
- Connects to upstream IOCs (CA client side, via `epics-ca-rs`)
- Caches PV values and fans out monitor events to multiple clients
- Applies access security rules from `.pvlist` (regex-based, with alias backreferences)
  and the `.access` ACF, whose `INP`/`CALC` rules read their channels through the
  upstream CA client
- Tracks per-PV statistics and exposes them as PVs (`gateway:totalPvs`, etc.)
- Supports auto-restart supervisor (NRESTARTS pattern)
- Logs put events to a configurable putlog file

```
Upstream IOCs                Gateway                 Downstream Clients
┌─────────┐                ┌─────────┐               ┌─────────┐
│ IOC #1  │ ◄── CaClient ──┤         ├── CaServer ──►│ caget   │
└─────────┘                │ PvCache │               └─────────┘
┌─────────┐                │  + ACL  │               ┌─────────┐
│ IOC #2  │ ◄── CaClient ──┤  + Stats├── CaServer ──►│  CSS    │
└─────────┘                │         │               └─────────┘
                           └─────────┘                  (~1000)
```

### Modules

- `cache` — `PvCache`, `GwPvEntry`, `PvState` (5-state FSM: Dead/Connecting/Inactive/Active/Disconnect), timeout-based cleanup
- `access` — `.access` ACF parser adapter (via `epics-base-rs`)
- `acf_inp` — `CaInpClient`, the ACF `INP` channels on the upstream CA client
- `upstream` — CaClient adapter, manages per-PV monitor tasks
- `downstream` — CaServer adapter, hosts shadow `PvDatabase`
- `stats` — gateway runtime statistics + PV publication
- `beacon` — beacon anomaly throttle (5-min reconnect inhibit)
- `command` — runtime command interface (R1/R2/R3/AS/PVL/V)
- `master` — auto-restart supervisor (NRESTARTS=10, RESTART_INTERVAL=10min)
- `server` — `GatewayServer` top-level + main event loop
- `routing` — split downstream/upstream network routing
- `report` — C-compatible R1/R2/R3 report rendering and file append
- `control` — the gateway's own command/control PVs

`pvlist` (ALLOW/DENY/DENY FROM/ALIAS, regex backreferences, EVALUATION ORDER)
and `putlog` (put-event audit log) live at the crate root, shared with
`pva_gateway`, and are re-exported here.

### Binary

```bash
cargo build --release -p epics-bridge-rs --bin ca-gateway-rs
./target/release/ca-gateway-rs \
    --pvlist  example/gateway.pvlist \
    --access  example/gateway.access \
    --preload example/preload.txt \
    --putlog  /var/log/ca-gateway.log
```

CLI options:

| Option | Description |
|--------|-------------|
| `--pvlist <FILE>` | Path to `.pvlist` access list (default: `gateway.pvlist` in the working directory, if there is one) |
| `--access <FILE>` | Path to `.access` ACF file (default: `gateway.access` in the working directory, if there is one), which governs the served PVs and the gateway's own stat and control PVs; without one every read is allowed and every put refused |
| `--preload <FILE>` | Pre-subscribe upstream PVs (one per line) |
| `--putlog <FILE>` | Put-event audit log file |
| `--putlog-all` | Log every write attempt with its outcome; a client is told it may write each PV it may read, and a refused put ends `ECA_PUTFAIL` |
| `--port <N>` | CA server port; omitted takes `EPICS_CAS_SERVER_PORT`, then `EPICS_CA_SERVER_PORT`, then 5064; 0 binds an ephemeral port |
| `--read-only` | Reject all client puts, those to the control PVs too |
| `--no-stats` | Disable `gateway:*` stats PVs |
| `--stats-prefix <S>` | Stats PV namespace, `:` added (default the host name, falling back to `gateway`) |
| `--heartbeat-interval <N>` | Heartbeat counter period (s; 0 = disable) |
| `--cleanup-interval <N>` | Cache eviction sweep period (s) |
| `--stats-interval <N>` | Stats refresh period (s) |
| `--supervised` | Run under NRESTARTS auto-restart supervisor: a put to `quitFlag` starts the next gateway, `quitServerFlag` ends the supervisor too |
| `--max-restarts <N>` | Max restarts in window (default 10) |
| `--restart-window <N>` | Restart window in seconds (default 600) |
| `--restart-delay <N>` | Delay between restarts in seconds (default 10) |

Under `EVALUATION ORDER DENY, ALLOW` an `ALLOW` or `ALIAS` overrides a `DENY`
if it matches the shortest spelling of the channel (`X.VAL`, `X.VAL$`,
`X.VAL$[0:1]`) that the `DENY` matches, or a longer one, so `.* DENY` with
`X\.VAL ALLOW` serves `X.VAL` and `X.VAL[0:1]`. A `DENY` of a longer spelling
than any `ALLOW` or `ALIAS` matches keeps that one refused, and a name with a
`$` always needs a rule that matches the `$`.

### Status

Working skeleton with:
- ✅ Full `.pvlist` parser (ALLOW/DENY/ALIAS, regex backreferences)
- ✅ ACF integration via `epics-base-rs`, including `INP`/`CALC` rules: startup
  and `AS` reloads wait until each input has its first reading or 4 s pass, as
  `gateAsCa` does. `AS` puts the access file and the `.pvlist` in force as
  one: with either unreadable or broken, both stay as they were
- ✅ 5-state FSM PV cache with timeout-based cleanup
- ✅ Upstream client (subscribe/get/put) wired to `epics-ca-rs`
- ✅ Downstream server hosting a shadow `PvDatabase`
- ✅ Lazy on-demand search resolution via `PvDatabase::set_whole_name_resolver` hook (no preload required)
- ✅ Per-host connection tracking via `CaServer::connection_events` broadcast
- ✅ SIGUSR1 signal handler for runtime command file processing (Unix)
- ✅ Statistics PVs published by the gateway itself
- ✅ Heartbeat, cleanup, stats refresh timers
- ✅ Beacon anomaly throttle
- ✅ Put-event logger
- ✅ Runtime command interface (R1/R2/R3/AS/PVL/V)
- ✅ Auto-restart supervisor

The `--preload` file is still supported as an optional warm-cache mechanism but is no longer required: any name that matches an `ALLOW`/`ALIAS` rule in `.pvlist` is resolved on first downstream search.

## pva_gateway — PVA-to-PVA gateway

Port of pva2pva `p2pApp`, configured by its JSON schema (`pva-gateway-rs
<CONFIG>`), with access control following p4p's gateway. Each `servers` entry
takes:

| key | meaning |
|-----|---------|
| `access` | ACF for the proxied PVs; absent, nothing is checked here |
| `pvlist` | p4p's: names served per client by Python `re` patterns, ALIAS upstream names, ASG and ASL (default 0; the CA gateway reads C ca-gateway's, default 1) |
| `putlog` | file for one p4p-format line per PUT a `TRAPWRITE` rule grants |
| `acf_client` | client the ACF's `INP` channels are read through; default the server's first client |

`dual-gateway-rs` takes `access`, `pvlist` and `putlog` in its `[pva]` section,
or `--pva-access`, `--pva-pvlist` and `--pva-putlog`; the CA and PVA put logs
must be different files. `<prefix>:reload` re-reads the ACF and the pvlist
together. Details are in `crates/epics-pva-rs/doc/11-gateway.md`.

## Features

### Single Record Channels
- **NTScalar** — ai, ao, longin, longout, stringin, stringout, calc, calcout
- **NTEnum** — bi, bo, mbbi, mbbo (with enum choices)
- **NTScalarArray** — waveform, compress, histogram
- Full metadata: alarm, timeStamp (with userTag), display (units, precision, form, description), control limits, valueAlarm thresholds
- pvRequest field selection (`field.value`, `field.alarm`, etc.)
- Process control via `record._options.process` (true/false/passive) and `record._options.block`

### Group PV Channels
- Composite PvStructure from multiple records (C++ QSRV JSON format compatible)
- 7 field mapping types: Scalar, Plain, Meta, Any, Proc, Structure, Const
- Trigger rules: `"*"` (all), `"field1,field2"` (selective), `""` (none),
  and no `+trigger` (the member's own field only)
- Atomic put mode (sequential write without yielding)
- Per-member `+id`, `+putorder`, `+type` configuration
- info(Q:group, ...) parsing from record definitions + external JSON file merging
- Nested field paths (`a.b.c` dot notation)

### Monitor Bridge
- Full Snapshot on every update (alarm, display, control, enums — not just value)
- Initial complete snapshot on start (C++ BaseMonitor::connect pattern)
- Group monitor: fan-in channel across all members with trigger rule evaluation
- Partial updates for `TriggerDef::Fields` (only re-read triggered members)
- On queue overflow the newest update replaces the tail (latest-value coalescing)

### Infrastructure
- **ChannelProvider** trait — channel search, list, create
- **Channel** trait — get, put, get_field
- **PvaMonitor** trait — start, poll, stop
- Per-record NT type / DBF type cache (`BridgeProvider::clear_cache`)
- Pluggable AccessControl trait (default: AllowAllAccess)
- Enum index <-> string bidirectional conversion
- DBF type-aware value conversion (`scalar_to_epics_typed`)

## Architecture

```
epics-bridge-rs/src/
  lib.rs                  # module re-exports + public API
  error.rs                # BridgeError, BridgeResult
  convert.rs              # EpicsValue <-> ScalarValue (Enum=UShort, DBF-aware)
  qsrv/
    pvif.rs               # Snapshot -> NTScalar/NTEnum/NTScalarArray + pvRequest filter
    provider.rs           # ChannelProvider/Channel/PvaMonitor traits + BridgeProvider
    channel.rs            # BridgeChannel (single record) + PutOptions (process/block)
    group.rs              # GroupChannel + GroupMonitor + nested field paths
    group_config.rs       # group JSON parser (C++ QSRV format) + info(Q:group)
    group_pump.rs         # the server-wide group drain (pvxs's single pump)
    put_status.rs         # the one owner of a PUT rejection's Status.message
    trap_write.rs         # asTrapWrite emission on PUT
    pva_adapter.rs        # BridgeProvider -> the native PVA ChannelSource
    iocsh.rs              # dbpr-style QSRV commands
  pvlist.rs               # .pvlist parser, shared by both gateways
  putlog.rs               # put-log writer, shared by both gateways
  acf_inp.rs              # ACF INP watcher, InpClient trait, PvaInpClient
  ca_gateway/             # see the module list above
  pvalink/                # link.rs, registry.rs, config.rs, iocsh.rs, integration.rs
  pva_gateway/            # gateway.rs, channel_cache.rs, source.rs, middleware.rs,
                          #   multi_gateway.rs, control.rs, policy.rs, error.rs
  bin/                    # ca-gateway-rs, qsrv-rs, pva-gateway-rs, dual-ioc-rs,
                          #   dual-gateway-rs, realtime-pva-ioc
```

### Type Mapping

| Record Type | NormativeType | Value Type |
|-------------|---------------|------------|
| ai, ao, calc, calcout | NTScalar | Double |
| longin, longout | NTScalar | Int |
| stringin, stringout | NTScalar | String |
| bi, bo, mbbi, mbbo | NTEnum | UShort (index) + choices[] |
| waveform, compress, histogram | NTScalarArray | element type from record |

### C++ QSRV Correspondence

| C++ QSRV | Rust epics-bridge-rs |
|-----------|---------------------|
| PDBProvider | BridgeProvider |
| PDBSinglePV / PDBSingleChannel | BridgeChannel |
| PDBGroupPV / PDBGroupChannel | GroupChannel |
| PDBSingleMonitor / BaseMonitor | epics-pva-rs PvDatabaseSource (qsrvSingle) |
| PDBGroupMonitor | GroupMonitor |
| PVIF / PVIFBuilder / ScalarBuilder | pvif module (snapshot_to_nt_*, filter_by_request) |
| configparse.cpp | group_config module |
| dbf_copy.cpp | convert module |

## Usage

```toml
[dependencies]
epics-rs = { version = "0.36", features = ["bridge"] }
```

Or directly:

```toml
[dependencies]
epics-bridge-rs = "0.36"
```

### Example

```rust
use epics_bridge_rs::{BridgeProvider, ChannelProvider, Channel};

// Create bridge from an existing Arc<PvDatabase>
let bridge = BridgeProvider::new(db.clone());

// Load group PV definitions
bridge.load_group_file("groups.json")?;

// Or from record info tags
bridge.load_info_group(b"TEMP:sensor", r#"{
    "TEMP:group": {
        "temperature": {"+channel": "VAL", "+type": "plain", "+trigger": "*"}
    }
}"#)?;

// Search and create channels
if bridge.channel_find(b"TEMP:ai").await {
    let ch = bridge.create_channel(b"TEMP:ai").await?;
    let value = ch.get(&request).await?;
}
```

## Testing

```bash
cargo nextest run -p epics-bridge-rs
```

Tests cover: type conversion roundtrips, NormativeType structure building, pvRequest field filtering, group JSON parsing, info(Q:group) parsing with prefix, group merging, PutOptions parsing (process/block), nested field path operations, NTEnum UShort index.

## Dependencies

- epics-base-rs — Record trait, PvDatabase, Snapshot, DbSubscription, and the
  `runtime` layer
- tokio — the full runtime on a host; RTEMS drops `net`, `signal` and
  `process`
- epics-pva-rs — PvStructure, ScalarValue, FieldDesc (`qsrv-core`, `pvalink`,
  `pva-gateway`)
- epics-ca-rs — the gateway's two CA sides (`ca-gateway`), the network half
  of `ca` links (`calink-core`), and `dual-ioc`
- serde / serde_json — group config JSON parsing; toml — `dual-gateway`
- regex — `.pvlist` rules and the PVA gateway's name matching
- thiserror, parking_lot, arc-swap, bytes, chrono, async-trait, tracing

## Requirements

- Rust 1.99.1 (`rust-toolchain.toml`), edition 2024

## License

[EPICS Open License](../../LICENSE)
