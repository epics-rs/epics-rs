# 08 — Environment variables

`pva-rs` reads the same environment variables as pvxs / pvAccessCPP.
This page is a reference: name, default, and where the value is
consulted in the source tree.

## Network

| Variable | Default | Where |
|----------|---------|-------|
| `EPICS_PVA_BROADCAST_PORT` | 5076 | UDP search + beacon port (`client_native/search_engine.rs::DEFAULT_BROADCAST_PORT`, `server_native/runtime.rs::PvaServerConfig::default`) |
| `EPICS_PVA_SERVER_PORT` | 5075 | downstream TCP port (`PvaServerConfig::default`) |
| `EPICS_PVAS_INTF_ADDR_LIST` | `""` (auto) | server bind / multicast join list (`config/env.rs::list_intf_addrs`) |
| `EPICS_PVA_ADDR_LIST` | `""` (auto-broadcast) | client unicast/broadcast targets (`SearchEngine::extra_targets`) |
| `EPICS_PVA_AUTO_ADDR_LIST` | `YES` | when `NO`, suppress per-NIC broadcast fan-out (server beacon + client search) |
| `EPICS_PVA_NAME_SERVERS` | `""` | space-separated `host:port` list for TCP-via-name-server search (`PvaClientBuilder::name_servers`) |
| `EPICS_PVA_BEACON_PERIOD` | 15 (s) | server-side beacon period (`PvaServerConfig::beacon_period`) |
| `EPICS_PVAS_IGNORE_ADDR_LIST` | `""` | server search-ignore list (`PvaServerConfig::ignore_addrs`) |
| `EPICS_PVAS_BEACON_ADDR_LIST` | `""` | explicit beacon destinations (`PvaServerConfig::beacon_destinations`) |

## Auth

`PvaServerConfig::with_env` and `PvaClient::builder` load these through
`auth::load_server_config` and `auth::load_client_config`. A keychain is a PEM
or PKCS#12 file. One that is named but cannot be loaded is an error, never a
plaintext server or client; so is any named keychain in a build without the
`tls` feature, and a server keychain where the server has no TLS (RTEMS).

| Variable | Default | Meaning |
|----------|---------|---------|
| `EPICS_PVA_TLS_KEYCHAIN` | unset | client: the root CAs to trust and, when the file holds a private key, the certificate to present. Append `;password` for an encrypted PKCS#12 file |
| `EPICS_PVA_TLS_CA_KEYCHAIN` | unset | client: further root CAs to trust; a private key beside them is not used |
| `EPICS_PVA_TLS_KEYCHAIN_PASSWORD` | unset | password for a client keychain named without `;password` |
| `EPICS_PVAS_TLS_KEYCHAIN` | `EPICS_PVA_TLS_KEYCHAIN` | server: certificate, private key, and the root CAs its clients' certificates must lead to |
| `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD` | `EPICS_PVA_TLS_KEYCHAIN_PASSWORD` | password for a server keychain named without `;password` |
| `EPICS_PVAS_TLS_OPTIONS` | `EPICS_PVA_TLS_OPTIONS` | server options, separated by whitespace: `client_cert=optional` (default) or `client_cert=require`; `disable_plaintext=true` refuses connections without TLS |
| `EPICS_PVAS_TLS_PORT` | `EPICS_PVA_TLS_PORT`, else 5076 | server TLS port, besides the TCP port, which serves TLS too |
| `EPICS_PVAS_TLS_HANDSHAKE_TMO` | 10 (s) | server limit for one TLS handshake |
| `EPICS_PVA_TLS_DISABLE` | `NO` | `YES`, `1` or `TRUE`: ignore every keychain above, server and client |
| `SSLKEYLOGFILE` | unset | file that receives the TLS session secrets, for debugging |

An empty value counts as set: `EPICS_PVAS_TLS_KEYCHAIN=` runs a server without
TLS on a host whose `EPICS_PVA_TLS_KEYCHAIN` is meant for clients only.

## Tracing / log

| Variable | Default | Where |
|----------|---------|-------|
| `PVXS_LOG` | unset | highest-precedence log filter spec, read directly by `crate::log::init_filter` for pvxs `logger_config_env` parity; applied verbatim as a `tracing_subscriber::EnvFilter` |
| `EPICS_PVA_LOG` | unset | retained Rust-only alias for the filter spec; used only when `PVXS_LOG` is unset |
| `RUST_LOG` | unset | standard `tracing-subscriber` filter; used only when neither `PVXS_LOG` nor `EPICS_PVA_LOG` is set |

## Operational

| Variable | Default | Where |
|----------|---------|-------|
| `EPICS_PVA_CONN_TMO` | 30 (s) | client-side TCP idle timeout (`PvaClientBuilder::tcp_timeout` default) |
| `EPICS_PVA_PIPELINE_SIZE` | 4 | monitor pipeline depth (`ops_v2.rs::DEFAULT_PIPELINE_SIZE`) |
| `EPICS_PVAS_MAX_CONNECTIONS` | 1024 | server hard cap (`PvaServerConfig::max_connections`) |
| `EPICS_PVAS_OP_TIMEOUT` | 60 (s) | server per-connection idle timeout (`PvaServerConfig::op_timeout`) |
| `EPICS_PVAS_MONITOR_QUEUE_DEPTH` | 4 | server monitor squash threshold (`PvaServerConfig::monitor_queue_depth`) |
| `EPICS_PVAS_MONITOR_HIGH_WATERMARK` | 64 | server monitor backpressure warning threshold |

## Diagnostic / experimental

| Variable | Default | Where |
|----------|---------|-------|
| `EPICS_PVAS_EMIT_TYPE_CACHE` | `NO` | when `YES`, server emits 0xFD/0xFE markers (incompat. with pvAccessCPP — see `07-introspection-cache.md`) |
| `EPICS_PVA_RS_CHAOS` | unset | hidden test knob — when set, server randomly stalls / drops reads (`crate::chaos`) |
| `EPICS_PVA_RS_FORCE_INLINE_TYPE` | `YES` | client preference: when `YES`, never request `OPT_TYPECACHE` from server |

## How variables are consumed

The crate goes through `epics_base_rs::runtime::env::get(name)` to
read every variable, so a process running the test runtime in
isolation (`run_in_isolated_env`) sees its own env without affecting
peers. Production binaries fall through to `std::env::var`.
