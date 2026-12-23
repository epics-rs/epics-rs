# epics-pva-rs

Pure Rust implementation of the [pvAccess](https://docs.epics-controls.org/projects/pvaccess/en/latest/) protocol — modern EPICS structured data transport.

No C dependencies. Just `cargo build`.

**Repository:** <https://github.com/epics-rs/epics-rs>

## Overview

pvAccess is the next-generation EPICS protocol that supersedes Channel Access for structured data. Where CA carries primitive scalars and 1D arrays, PVA carries arbitrary nested structures (NormativeTypes like NTScalar, NTEnum, NTTable, NTNDArray, ...) — making it the natural choice for areaDetector images, MASAR snapshots, structured machine state, and any data richer than a single scalar.

```
PVA Client (pvget-rs, OPI, Python)
       │
       │  UDP search (port 5076)
       │  TCP virtual circuit (port 5075)
       │  pvData wire format (FieldDesc + values, BitSet deltas)
       │
       ▼
PVA Server (epics-pva-rs server)
       │
       ▼
ChannelSource (epics-bridge-rs BridgeProvider)
       │
       ▼
PvDatabase (epics-base-rs records)
```

## Architecture

The crate is layered: a byte-level protocol foundation (`proto`), a pvData
runtime/codec model (`pvdata`), NormativeTypes builders (`nt`), native client
and server runtimes (`client_native` / `server_native`), and the CLI
binaries.

```
epics-pva-rs/src/
├── lib.rs
├── error.rs            # PvaError, PvaResult
├── proto/              # byte-level wire primitives (no epics-base-rs dep)
│   ├── buffer.rs       #   endian-aware read/write over bytes::{Buf,BufMut}
│   ├── size.rs         #   variable-length size encoding (Size)
│   ├── string.rs       #   length-prefixed UTF-8 strings
│   ├── status.rs       #   operation status codes
│   ├── header.rs       #   8-byte PVA frame header (PvaHeader)
│   ├── command.rs      #   command codes + QoS subcommand flags
│   ├── bitset.rs       #   BitSet for monitor delta encoding
│   ├── selector.rs     #   field selectors used by pvRequest
│   └── ip.rs           #   IPv4/IPv6 <-> 16-byte PVA address conversion
├── pvdata/             # pvData runtime model + wire encoding
│   ├── scalar.rs       #   ScalarType, ScalarValue
│   ├── structure.rs    #   PvField, PvStructure, UnionItem, VariantValue
│   ├── field.rs        #   FieldDesc, Member, TypeDef introspection
│   ├── typed_array.rs  #   TypedScalarArray
│   ├── value.rs        #   typed Value <-> ScalarValue conversion
│   └── encode.rs       #   FieldDesc + value wire encode/decode
├── nt/                 # NormativeTypes builders (NTScalar, NTEnum, ...)
├── codec.rs            # application-level message builders over proto
├── pv_request.rs       # pvRequest builders (field-selection structs)
├── client.rs           # thin re-export of client_native (PvaClient)
├── client_native/      # native pvAccess client runtime
│   ├── server_conn.rs  #   persistent TCP virtual circuit
│   ├── search.rs       #   UDP search broadcast / reply
│   ├── search_engine.rs#   beacon-driven discovery
│   ├── beacon_throttle.rs # beacon rate limiting
│   ├── channel.rs      #   per-PV state machine + connection pool
│   ├── operation.rs    #   operation primitives
│   ├── ops_v2.rs       #   GET / PUT / MONITOR / RPC / GET_FIELD drivers
│   └── context.rs      #   public PvaClient facade
├── server/             # IOC-facing server entry points
│   ├── pva_server.rs   #   PvaServer / PvaServerBuilder wrapper
│   └── native_source.rs#   PvDatabaseSource (PvDatabase -> ChannelSource)
├── server_native/      # native pvAccess server runtime
│   ├── runtime.rs      #   PvaServer, run_pva_server
│   ├── config.rs       #   PvaServerConfig
│   ├── tcp.rs / udp.rs #   TCP virtual circuits / UDP search responder
│   ├── source.rs       #   ChannelSource trait
│   ├── composite.rs    #   CompositeSource (multi-source fan-in)
│   ├── shared_pv.rs    #   SharedPV / SharedSource
│   └── peers.rs        #   PeerRegistry connection tracking
├── auth/               # AuthZ / transport security
│   ├── plain.rs        #   username/host "ca" AuthZ
│   └── tls.rs          #   rustls-backed TLS (pvas://, opt-in)
├── config/             # EPICS_PVA_* / EPICS_PVAS_* env config
│   ├── env.rs
│   └── mod.rs
├── service/            # axum-style PVA RPC service framework
├── decode.rs           # the server→client response decoder (always compiled,
│                       #   not part of the `client` feature)
├── leaf_convert.rs     # the one owner of EpicsValue <-> PVA leaf types
├── channel_shape.rs    # the one owner of pvxs's scalar-vs-array decision
├── peer_buf.rs         # fallible growth for buffers a peer sizes
├── util.rs             # the Rust analogues of pvxs `util.h`
├── cli.rs / format.rs / log.rs   # CLI helpers, output formatting, logging
└── bin/                # the 8 command-line binaries (see below)
```

## Modules

### Wire protocol (`proto/`)
Byte-level foundation with zero dependency on `epics-base-rs` or higher-level
types, so protocol code can be exercised with raw fixtures. Layered after
pvxs `src/pvaproto.h`: endian-aware buffers, variable-length size encoding,
length-prefixed strings, status codes, the 8-byte PVA frame header, command
codes + QoS subcommand flags, the monitor-delta `BitSet`, field selectors,
and IPv4/IPv6 address conversion.

### pvData (`pvdata/`)
The pvData runtime model and its wire codec:

- **ScalarType** — Boolean, Byte/UByte, Short/UShort, Int/UInt, Long/ULong,
  Float, Double, String
- **ScalarValue** — runtime value of any scalar type
- **PvField** — recursive runtime field (scalar, scalar array, structure,
  union)
- **PvStructure** — composite with `struct_id` (e.g. `"epics:nt/NTScalar:1.0"`)
  and ordered named fields
- **FieldDesc / Member / TypeDef** — type description (no values) for
  `getField` introspection
- **encode** — `FieldDesc` and value wire encoding/decoding

### NormativeTypes (`nt/`)
Wire-compatible builders for the standard PVA structure IDs: NTScalar /
NTScalarArray, NTEnum, NTTable, NTURI (RPC argument passing), NTAttribute
(used by NTNDArray), and NTNDArray (areaDetector images). Each module
produces both the `FieldDesc` introspection and a `PvField` value.

### Codec (`codec.rs`)
Application-level message builders — a thin layer over `proto` that produces
the byte sequences expected by clients (`build_search`, `build_get_init`, ...)
and servers (`build_connection_validated`).

### Client (`client_native/`, re-exported as `client`)
Native pvAccess client runtime with no external client dependency. Frame
decode, a persistent TCP virtual circuit, UDP search + beacon-driven
discovery, a per-PV state machine with connection pooling, GET / PUT /
MONITOR / RPC / GET_FIELD operation drivers (with automatic monitor
reconnect), and the public `PvaClient` facade. `crate::client` is a thin
re-export so callers can use `crate::client::PvaClient`.

### Server (`server/`, `server_native/`)
`server_native` is the native pvAccess server runtime: `PvaServer` /
`PvaServerConfig`, TCP virtual circuits, the UDP search responder, the
`ChannelSource` trait, `CompositeSource` for multi-source fan-in, `SharedPV`,
and a `PeerRegistry`. `server/` provides the IOC-facing wrapper
(`PvaServer` / `PvaServerBuilder`) and `PvDatabaseSource`, which adapts an
`epics-base-rs` `PvDatabase` into a `ChannelSource`.

### Auth (`auth/`)
`plain` implements the username/host "ca" AuthZ of a connection without a
client certificate. `tls` adds opt-in rustls-backed TLS for `pvas://`:
`PvaServerConfig::with_env` and `PvaClient::builder` load the keychains
`EPICS_PVAS_TLS_KEYCHAIN` and `EPICS_PVA_TLS_KEYCHAIN` name, and one that
cannot be loaded is an error, never plaintext, except the second on a server
that has no TLS.

### Config (`config/`)
Mirrors pvxs's `Config::fromEnv()` for the standard `EPICS_PVA_*` (client) and
`EPICS_PVAS_*` (server) environment variables.

### Service (`service/`)
An axum-style PVA RPC service framework. The `PvaService` trait plus the
`#[pva_service]` attribute macro (from `epics-macros-rs`) hide request
decoding and response encoding so service authors write plain typed
`async fn`s.

## CLI Tools

The crate builds 8 binaries, declared in `Cargo.toml` and gated on the
`client` feature. They mirror the pvxs `tools/` set:

- **pvget-rs** — read PVA channel values (single shot)
- **pvput-rs** — write a PVA channel value
- **pvmonitor-rs** — subscribe to PVA channel updates
- **pvinfo-rs** — display PVA channel structure metadata
- **pvcall-rs** — RPC client; builds an NTURI request from `field=value`
  pairs (mirrors pvxs `pvcall`)
- **pvlist-rs** — server discovery via passive beacon listen or active ping
  (mirrors pvxs `pvlist`)
- **pvxvct-rs** — PV Access Virtual Cable Tester; decodes SEARCH/BEACON UDP
  frames for network diagnostics (mirrors pvxs `pvxvct`)
- **mshim-rs** — beacon multicast shim; forwards UDP datagrams between
  endpoints to bridge IPv4 multicast (mirrors pvxs `mshim`)

## Feature levers

| feature | what it does |
|---|---|
| `client` (default) | the native client — `client_native`, the `client` re-export, `PvaServer::client_config()`, and the `pv*` binaries. Off leaves a server-only build; the wire decoder the server needs is `crate::decode`, which is always compiled |
| `tls` (default) | `pvas://` over rustls. Off drops rustls and with it `ring`/`getrandom 0.2`, which do not build for RTEMS — and `auth::TlsServerConfig`/`TlsClientConfig` become uninhabited, so the `tls` config fields still compile and are provably `None`; a keychain the environment names is then an error, except for a server whose `EPICS_PVA_TLS_KEYCHAIN` is shared with clients, which warns and serves plaintext |
| `pkcs12` (default) | PKCS#12 keychains in `auth::tls` (implies `tls`). Off is PEM-only. Closes the second `getrandom 0.2` path |
| `bringup-probes` | the client-side dial-attempt counter and `client_native::server_conn::dial_attempts()` the RTEMS bring-up measurements read |

An RTEMS target build is `--no-default-features`, which is why each of the
three defaults states what it costs that target.

## Quick Start

```bash
# Read a PVA channel
pvget-rs MY:PV

# Subscribe
pvmonitor-rs MY:PV

# Get field type info
pvinfo-rs MY:PV

# Put
pvput-rs MY:PV 42.5

# Call an RPC method
pvcall-rs MY:RPC gain=2.5

# Discover servers
pvlist-rs -w 5
```

### Library

```rust
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::pvdata::PvField;

let client = PvaClient::new()?;
if let PvField::Structure(s) = client.pvget("MY:PV").await? {
    if let Some(val) = s.get_value() {
        println!("{val}");
    }
}
```

## Environment Variables

`config/mod.rs` mirrors pvxs `Config::fromEnv()`. The common variables:

| Variable | Default | Purpose |
|----------|---------|---------|
| `EPICS_PVA_ADDR_LIST` | (empty) | Comma/whitespace-separated unicast SEARCH targets |
| `EPICS_PVA_AUTO_ADDR_LIST` | `YES` | Append per-NIC broadcast addresses |
| `EPICS_PVA_INTF_ADDR_LIST` | (all) | Interfaces to bind to |
| `EPICS_PVA_SERVER_PORT` | `5075` | Server TCP port |
| `EPICS_PVA_BROADCAST_PORT` | `5076` | UDP search/beacon port |
| `EPICS_PVA_NAME_SERVERS` | (empty) | TCP-based name servers (`host:port` list) |
| `EPICS_PVA_CONN_TMO` | `30` | Connection idle timeout (seconds) |

Server-side `EPICS_PVAS_*` variables (e.g. `EPICS_PVAS_INTF_ADDR_LIST`,
`EPICS_PVAS_BEACON_ADDR_LIST`) fall back to their `EPICS_PVA_*` counterparts.
The TLS variables, `EPICS_PVA{,S}_TLS_*`, are listed in
[`doc/08-environment.md`](doc/08-environment.md#tls).

## Server

A PVA server is built from a `PvDatabase` via `PvaServerBuilder` and run with
`PvaServer::run`, or with a custom `ChannelSource` via `run_with_source`:

```rust
use epics_base_rs::types::EpicsValue;
use epics_pva_rs::server::PvaServer;

let server = PvaServer::builder()
    .port(5075)
    .pv("MY:PV", EpicsValue::Double(0.0))
    .build()        // async, returns CaResult<PvaServer>
    .await?;
server.run().await?;
```

To serve an existing `epics-base-rs` `PvDatabase`, drive `run_with_source`
with a `PvDatabaseSource`; an IOC running CA and PVA together selects over
both server futures.

## Testing

```bash
cargo test -p epics-pva-rs
```

## Dependencies

- epics-base-rs — `EpicsValue`, `PvDatabase`, and the `runtime`/`net` layer
- tokio — the full runtime on a host; RTEMS drops `net`, `signal` and
  `process`
- epics-macros-rs — `#[pva_service]`, `#[derive(NTScalar)]`, `#[derive(NTTable)]`
- bytes — refcounted byte buffers for zero-copy monitor fan-out
- chrono, thiserror, parking_lot, dashmap, futures-util, tokio-util
- clap — CLI argument parsing
- rustls / tokio-rustls / x509-parser — `tls`
- p12 / pkcs5 / der / spki / sha2 / sha1 / hmac — `pkcs12`

## Requirements

- Rust 1.99.1 (`rust-toolchain.toml`), edition 2024

## License

[EPICS Open License](../../LICENSE)
