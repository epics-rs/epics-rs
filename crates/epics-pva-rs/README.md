# epics-pva-rs

EPICS pvAccess client, server and command-line tools in Rust, without pvxs or
pvAccessCPP. They work with C++ clients and servers on the same network.

## Command line

```bash
cargo install epics-pva-rs

pvget-rs MY:PV
pvput-rs MY:PV 42.5
pvmonitor-rs MY:PV
pvinfo-rs MY:PV                 # type of the channel
pvcall-rs MY:RPC gain=2.5       # RPC
pvlist-rs                       # servers on the network
```

`pvxvct-rs` prints the search and beacon packets it hears, `mshim-rs` forwards
them to other addresses. The names are those of the pvAccessCPP and pvxs tools
with `-rs` added; `--help` lists the options.

## Library

```toml
[dependencies]
epics-pva-rs = "0.38"
tokio = { version = "1", features = ["full"] }
```

```rust
use epics_pva_rs::client::PvaClient;
use epics_pva_rs::error::PvaResult;
use epics_pva_rs::pvdata::PvField;

#[tokio::main]
async fn main() -> PvaResult<()> {
    let client = PvaClient::new()?;
    client.pvput("MY:PV", "42.5").await?;
    if let PvField::Structure(s) = client.pvget("MY:PV").await? {
        println!("{:?}", s.get_value());
    }
    Ok(())
}
```

| To serve | Use |
|---|---|
| single PVs | `server::PvaServer::builder()` |
| structures of your own | `server_native::SharedPV` or a `ChannelSource` |
| RPC methods | the `service::pva_service` attribute |
| the records of an IOC | [epics-bridge-rs](../epics-bridge-rs) (QSRV) |

## Features

| Feature | Adds |
|---|---|
| `client` (default) | the client and the `pv*` tools |
| `tls` (default) | `pvas://` with rustls |
| `pkcs12` (default) | PKCS#12 keychains; without it only PEM |

RTEMS builds use `default-features = false`: a server without TLS.

## Environment variables

Lists are separated by spaces.

| Variable | Default | Purpose |
|---|---|---|
| `EPICS_PVA_ADDR_LIST` | empty | addresses to search |
| `EPICS_PVA_AUTO_ADDR_LIST` | `YES` | search the broadcast address of every interface too |
| `EPICS_PVA_NAME_SERVERS` | empty | `host:port` of servers to search over TCP |
| `EPICS_PVA_SERVER_PORT`, `EPICS_PVA_BROADCAST_PORT` | `5075`, `5076` | TCP and UDP port |
| `EPICS_PVA_TLS_KEYCHAIN` | unset | PEM or PKCS#12 file; one that cannot be loaded is an error, not a plaintext connection |

A server reads `EPICS_PVAS_*` first and most of the `EPICS_PVA_*` names after
them. The other variables, for servers, TLS, timeouts and logging, are in
[doc/08-environment.md](doc/08-environment.md).

## More

[API](https://docs.rs/epics-pva-rs) · [internals](doc/README.md)
