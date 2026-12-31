# epics-ca-rs

EPICS Channel Access client, server and command-line tools in Rust, without
libca. They work with C clients and servers on the same network.

## Command line

```bash
cargo install epics-ca-rs

softioc-rs --pv TEMP:double:25.0        # or: --db my.db, or a st.cmd
caget-rs TEMP                           # in another terminal
caput-rs TEMP 30.5
camonitor-rs TEMP
```

| Tool | Purpose |
|---|---|
| `caget-rs`, `caput-rs`, `camonitor-rs`, `cainfo-rs` | the C tools of the same names, with their options |
| `softioc-rs` | soft IOC with softIoc's options; `--help` lists those it adds |
| `ca-repeater-rs` | CA repeater |
| `ca-lint-rs` | checks `EPICS_CA*` variables, `.db` and `.acf` files |
| `ca-admin-rs` | queries a server started with `EPICS_CAS_INTROSPECTION_ADDR` |

`softioc-rs` serves from one worker thread. For many clients at high rates
`TOKIO_WORKER_THREADS` raises the count; on a host with four or more CPUs leave
one CPU free.

## Library

```toml
[dependencies]
epics-ca-rs = "0.38"
tokio = { version = "1", features = ["full"] }
```

```rust
use epics_ca_rs::CaResult;
use epics_ca_rs::client::CaClient;

#[tokio::main]
async fn main() -> CaResult<()> {
    let client = CaClient::new().await?;
    client.caput("TEMP", "42.0").await?;
    let (_dbf_type, value) = client.caget("TEMP").await?;
    println!("{value:?}");

    let mut monitor = client.create_channel("TEMP").subscribe().await?;
    while let Some(update) = monitor.recv().await {
        println!("{:?}", update?.value);
    }
    Ok(())
}
```

An IOC serves its records over CA with `server::run_ca_ioc_app(app)`, where
`app` is an `epics-base-rs` `IocApplication`.

## Features

| Feature | Adds |
|---|---|
| `client` (default) | the client with UDP discovery: beacons, repeater, host names |
| `client-core` | only the client that record links need; the RTEMS build uses it |
| `discovery` | finding servers through DNS-SD ([doc](doc/12-discovery.md)) |
| `discovery-dns-update` | an IOC registers itself in DNS (RFC 2136) |
| `experimental-rust-tls` | CA over TLS, between epics-ca-rs peers only: C clients cannot connect ([doc](doc/11-tls-design.md)) |
| `cap-tokens` | signed client identity (Ed25519) for access rules |
| `observability`, `otlp` | Prometheus and OpenTelemetry export ([doc](doc/10-observability.md)) |

## Environment variables

Lists are separated by spaces.

| Variable | Default | Purpose |
|---|---|---|
| `EPICS_CA_ADDR_LIST` | empty | addresses to search |
| `EPICS_CA_AUTO_ADDR_LIST` | `YES` | search the broadcast address of every interface too |
| `EPICS_CA_NAME_SERVERS` | empty | servers to search over TCP |
| `EPICS_CA_DISCOVERY` | unset | `static:<addr>,…`, or `dnssd:<zone>` with the `discovery` feature |
| `EPICS_CA_SERVER_PORT`, `EPICS_CA_REPEATER_PORT` | `5064`, `5065` | ports |
| `EPICS_CA_MAX_ARRAY_BYTES` | `16384` | array limit; only with `EPICS_CA_AUTO_ARRAY_BYTES=NO` |
| `EPICS_CA_MONITOR_QUEUE` | `256` | updates kept per subscription; when full, a newer update replaces the last one |
| `EPICS_CAS_SEND_TMO` | `5` | seconds after which a server drops a client that does not read |

The other `EPICS_CA_*` and `EPICS_CAS_*` variables (server addresses, limits,
audit log, HTTP introspection) are in [doc/08-environment.md](doc/08-environment.md).

## More

[API](https://docs.rs/epics-ca-rs) · [internals](doc/README.md) ·
[testing](TESTING.md)
