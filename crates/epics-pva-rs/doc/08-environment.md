# 08 — Environment variables

`pva-rs` reads the same environment variables as pvxs / pvAccessCPP.
This page is a reference: name, default, and where the value is
consulted in the source tree.

## Network

| Variable | Default | Where |
|----------|---------|-------|
| `EPICS_PVA_BROADCAST_PORT` | 5076 | UDP search + beacon port (`client_native/search_engine.rs::DEFAULT_BROADCAST_PORT`, `server_native/config.rs::PvaServerConfig::default`) |
| `EPICS_PVA_SERVER_PORT` | 5075 | server TCP port, and the port of a name server given without one (`PvaServerConfig::default`, `config/env.rs::server_port`) |
| `EPICS_PVAS_BROADCAST_PORT` | `EPICS_PVA_BROADCAST_PORT` | UDP port of a server alone (`config/env.rs::server_broadcast_port`) |
| `EPICS_PVAS_SERVER_PORT` | `EPICS_PVA_SERVER_PORT` | TCP port of a server alone (`config/env.rs::pvas_server_port`) |
| `EPICS_PVA_INTF_ADDR_LIST` | `""` (all) | interfaces the client searches from (`config/env.rs::client_intf_endpoints`); a server does not read it |
| `EPICS_PVAS_INTF_ADDR_LIST` | `""` (auto) | server bind / multicast join list (`config/env.rs::server_intf_addr_list`). A group is joined on the interface it names, and where no other entry accepts them the server also listens for connections to the address of its `@name`, or to every address if it has none or a `%scope` (`[ff02::42:1%eth1]`). A group whose `@address` no interface holds (`224.0.2.3@10.0.0.5`) is joined on the interface the system picks and opens the server on all, which the start warns of; an `@name` that no interface has fails the start |
| `EPICS_PVA_ADDR_LIST` | `""` (auto-broadcast) | client unicast/broadcast targets (`client_native/search_engine.rs::SearchAddrList`) |
| `EPICS_PVA_AUTO_ADDR_LIST` | `YES` | when `NO`, suppress per-NIC broadcast fan-out (server beacon + client search) |
| `EPICS_PVAS_AUTO_BEACON_ADDR_LIST` | `EPICS_PVA_AUTO_ADDR_LIST` | the same for the server's beacons alone (`PvaServerConfig::auto_beacon`) |
| `EPICS_PVA_NAME_SERVERS` | `""` | space-separated `host[:port]` list for TCP-via-name-server search (`PvaClientBuilder::name_servers`) |
| `EPICS_PVAS_BEACON_PERIOD` | 15 (s) | server beacon period of the first burst (`PvaServerConfig::beacon_period`) |
| `EPICS_PVAS_BEACON_PERIOD_LONG` | 12 × the period above | server beacon period after the burst (`PvaServerConfig::beacon_period_long`) |
| `EPICS_PVAS_IGNORE_ADDR_LIST` | `""` | peers whose UDP searches the server ignores (`PvaServerConfig::ignore_addrs`), TCP connections not included; `[fe80::1]@eth0` or `[fe80::1%eth0]` is that address on `eth0` alone |
| `EPICS_PVAS_BEACON_ADDR_LIST` | `EPICS_PVA_ADDR_LIST` | explicit beacon destinations (`PvaServerConfig::beacon_destinations`) |
| `PVXS_ENABLE_IPV6` | `YES` where the host has `[::1]` | `NO` turns IPv6 off (`sock_attach.rs::can_ipv6`) |

A search or beacon to an entry on an interface (`224.0.2.3@eth1`,
`[fe80::1%eth1]`) goes out of that interface or not at all: while it is down
nothing is sent and one warning is logged, and sending goes on when it is back,
also with another index or address. A name server on an interface is connected
to with the index the interface had at the start; one on an interface that does
not exist is ignored with a warning.

An interface is given by its name or by an address it has (`224.0.2.3@10.0.0.5`).
Given by address it is the one that has the address at the moment, whatever its
name is by then.

## TLS

`PvaServerConfig::with_env` and `PvaClient::builder` load these through
`auth::load_server_config` and `auth::load_client_config`. A keychain is a PEM
or PKCS#12 file. One that is named but cannot be loaded is an error, never a
plaintext server or client. That includes a private key in a form this build
cannot read, such as the encrypted PEM key `openssl pkcs12` writes without
`-nodes`, and any named keychain in a build without the `tls` feature. A server
whose driver has no TLS (RTEMS, or a host build on the thread backend) does not
start with a server keychain. From the shared `EPICS_PVA_TLS_KEYCHAIN` it is
not an error for a server without TLS, by its driver or its build, even where
the file is missing or cannot be loaded: it serves plaintext and logs one
warning, unless the server options say `client_cert=require` or
`disable_plaintext=true`.

`EPICS_PVA_TLS_KEYCHAIN` is shared by the clients and servers of a host. When a
server takes its keychain from there, and the file loads but has no certificate
and key a server can use (only CAs, or a certificate for clients only), the
server runs without TLS, as if no keychain were named, and logs one warning.
The same file is an error when `EPICS_PVAS_TLS_KEYCHAIN` names it or the server
options say `client_cert=require`.

A server needs a root CA in its keychain to ask clients for a certificate.
Without one it serves TLS and asks none, or, with `client_cert=require`, serves
plaintext; `client_cert=require` without a keychain does the same. An error on
the console says so. With `disable_plaintext=true` a server that would serve
plaintext does not start.

A client does likewise when the file loads but has no root CA to verify a server
with, and `EPICS_PVA_TLS_CA_KEYCHAIN` names none. That variable is for root CAs
alone, so a file without one is an error there.

Each server setting is what the environment says, else what the program set in
code, else the default below. A server does not start where the keychain's root
CAs or `client_cert` would change how a `tls` set in code verifies clients and
lose a part of it that cannot be copied, such as its revocation lists: name a
keychain without a root CA then, and leave `client_cert` unset.

| Variable | Default | Meaning |
|----------|---------|---------|
| `EPICS_PVA_TLS_KEYCHAIN` | unset | client: the root CAs to trust and, when the file holds a private key, the certificate to present, unless it is a CA's or its `extendedKeyUsage` is for servers only. Append `;password` for an encrypted PKCS#12 file |
| `EPICS_PVA_TLS_CA_KEYCHAIN` | unset | client: further root CAs to trust; a private key beside them is not read, whatever its form |
| `EPICS_PVA_TLS_KEYCHAIN_PASSWORD` | unset | password for a client keychain named without `;password` |
| `EPICS_PVAS_TLS_KEYCHAIN` | `EPICS_PVA_TLS_KEYCHAIN` | server: certificate, private key, and the root CAs its clients' certificates must lead to |
| `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD` | `EPICS_PVA_TLS_KEYCHAIN_PASSWORD` | password for a server keychain named without `;password` |
| `EPICS_PVAS_TLS_OPTIONS` | `EPICS_PVA_TLS_OPTIONS` | server options, separated by whitespace: `client_cert=optional` (default) or `client_cert=require`; `disable_plaintext=true` (or `YES`, `1`; off with `false`, `NO`, `0`) refuses connections without TLS, and a server with no TLS to serve does not start. Case and `-` for `_` do not matter in an option's name, nor do quotes around the name or the value. A value that is none of these is an error at the start, as are unknown options that, read together, stand for one of these: at most two letters off, with anything or nothing for the `_` and the `=`, such as `client cert = require`, with `client_cert` or `disable_plaintext` anywhere in them, such as `a=b,disable_plaintext=true`, or with `plain` in them. The rest are logged and ignored |
| `EPICS_PVAS_TLS_PORT` | `EPICS_PVA_TLS_PORT`, else 5076 | server TLS port, besides the TCP port, which serves TLS too; may be the TCP port; a free port if another program has it |
| `EPICS_PVAS_TLS_HANDSHAKE_TMO` | 10 (s) | server limit for one TLS handshake |
| `EPICS_PVA_TLS_DISABLE` | `NO` | `YES`, `1` or `TRUE`: ignore every keychain above, server and client |
| `SSLKEYLOGFILE` | unset | file that receives the TLS session secrets, for debugging |

An empty value counts as set: `EPICS_PVAS_TLS_KEYCHAIN=` runs a server without
TLS, and without the warning, on a host whose `EPICS_PVA_TLS_KEYCHAIN` is meant
for clients only.

## Tracing / log

| Variable | Default | Where |
|----------|---------|-------|
| `PVXS_LOG` | unset | comma-separated entries. One that names pvxs loggers (`pvxs.*=DEBUG`, `*=ERR`) sets the levels of `crate::pvxs_log`, as in pvxs, and in `crate::log::init_filter` a pattern over the whole `pvxs.` tree also sets `epics_pva_rs`. Any other entry (`epics_pva_rs=debug`) is a `tracing_subscriber::EnvFilter` directive, ahead of the two variables below |
| `EPICS_PVA_LOG` | unset | Rust-only alias for the `EnvFilter` spec; used only when `PVXS_LOG` holds no `EnvFilter` directive |
| `RUST_LOG` | unset | standard `tracing-subscriber` filter; used only when neither of the above gives one |

## Operational

| Variable | Default | Where |
|----------|---------|-------|
| `EPICS_PVA_CONN_TMO` | 30 (s) | TCP idle timeout of client and server; a connection ends after 4/3 of it, at least 2 s, as in pvxs (`PvaClientBuilder::tcp_timeout`, `PvaServerConfig::idle_timeout`) |
| `EPICS_PVAS_MAX_CONNECTIONS` | 1024 | server hard cap (`PvaServerConfig::max_connections`) |
| `EPICS_PVAS_SEND_TMO` | the effective `EPICS_PVA_CONN_TMO` | server write timeout (`PvaServerConfig::send_timeout`) |
| `EPICS_PVA_RS_DRIVER` | `reactor`; `blocking` on Windows | how a server without tokio (RTEMS, or the thread backend) serves: one poller for all connections, or `blocking`, one thread for each (`server_native/driver.rs::DriverKind`) |
| `PVXS_QSRV_ENABLE` | `YES` | `NO` leaves out an IOC's commands `dbLoadGroup`, `pvxsl`, `pvxgl` and `dbpvar` and its variable `pvaLinkNWorkers`; records, `info(Q:group)` groups and pva links are served all the same (`server/iocsh.rs::qsrv2_enabled`) |

The PVA gateway also reads `EPICS_PVA_GW_*` (`PvaGatewayConfig::with_env` in
`epics-bridge-rs`).

## How variables are consumed

`config/env.rs` reads the variables from the process environment through
`epics_base_rs::runtime::env`. `PvaClient::builder` applies the client's.
A server applies its own with `PvaServerConfig::with_env`;
`PvaServerConfig::default` and `PvaServerConfig::isolated` read none.
