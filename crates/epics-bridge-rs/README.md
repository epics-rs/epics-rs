# epics-bridge-rs

Serves EPICS records and groups of records over pvAccess (QSRV), and provides
a Channel Access gateway and a pvAccess gateway.

## Command line

```bash
cargo install epics-bridge-rs                                   # qsrv-rs, ca-gateway-rs
cargo install epics-bridge-rs --features pva-gateway-bin        # and pva-gateway-rs
cargo install epics-bridge-rs --features dual-gateway-bin       # and dual-gateway-rs
cargo install epics-bridge-rs --features dual-ioc-bin           # and dual-ioc-rs

qsrv-rs --db-file records.db --group-file groups.json           # records and groups over PVA
dual-ioc-rs --db records.db                                     # records over CA and PVA
ca-gateway-rs --sip 10.0.0.1 --cip 10.1.0.255                   # clients on 10.0.0.1, IOCs behind 10.1.0.255
pva-gateway-rs gateway.json
dual-gateway-rs --config gateway.toml                           # both gateways in one process
```

`--help` lists the options of each command.

`qsrv-rs` and `dual-ioc-rs` each serve from one worker thread. For many clients
at high rates `TOKIO_WORKER_THREADS` raises the count; on a host with four or
more CPUs leave one CPU free.

## IOC with CA, PVA and QSRV

```toml
[dependencies]
epics-base-rs = "0.38"
epics-bridge-rs = "0.38"
```

```rust
use epics_base_rs::error::CaResult;
use epics_base_rs::server::ioc_app::IocApplication;
use epics_bridge_rs::qsrv::run_ca_pva_qsrv_ioc_app;

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    run_ca_pva_qsrv_ioc_app(IocApplication::new().startup_script("st.cmd")).await
}
```

Groups are defined as for pvxs: in a record's `info(Q:group, {...})` or in a
JSON file. `{pva:...}` links work in such an IOC.

| iocsh command | |
|---|---|
| `dbLoadGroup file, macros` | load a group file, before `iocInit` |
| `pvxsl detail` | list the records served over PVA |
| `pvxgl level, pattern` | list the groups |

## CA gateway

- `gateway.pvlist`, `gateway.access` and `gateway.command` are read from the
  working directory if they are there; `--pvlist`, `--access` and `--command`
  name others.
- Without an access file every read is allowed and every put is refused.
- Patterns in the pvlist are GNU basic regular expressions, as in the C
  gateway: a group is `\(...\)`.
- `SIGUSR1` runs the command file, `SIGUSR2` writes a report to
  `gateway.report`.
- `--putlog` records the puts that a `TRAPWRITE` rule grants.

## PVA gateway

The config file is that of pva2pva or p4p; `-C` checks it and exits.

```json
{
  "version": 2,
  "clients": [{ "name": "iocs", "provider": "pva", "addrlist": "10.1.0.255", "autoaddrlist": false }],
  "servers": [{ "name": "office", "clients": ["iocs"], "interface": ["10.0.0.1"],
                "access": "gateway.acf", "pvlist": "gateway.pvlist", "statusprefix": "GW:" }]
}
```

Without `access` the gateway checks nothing itself and leaves access to the
IOCs. Patterns in its pvlist are Python regular expressions, as in p4p.

## Features

| Feature | |
|---|---|
| `qsrv`, `ca-gateway` (default) | the libraries; `qsrv-bin` and `ca-gateway-bin` (default) add the commands |
| `qsrv-core` | QSRV without a PVA client and TLS |
| `pvalink` | `{pva:...}` links, part of `qsrv` |
| `ca-gateway-tls` | experimental TLS for the CA gateway |
| `pva-gateway`, `dual-gateway`, `dual-ioc` | the libraries; each with `-bin` for its command |
| `pva-gateway-statsdb` | the gateway's status tables in an sqlite file, part of `pva-gateway-bin` |

## More

[API](https://docs.rs/epics-bridge-rs) ·
[example gateway files](example) ·
[PVA gateway access control](../epics-pva-rs/doc/11-gateway.md#access-control) ·
[example IOC](../../examples/qsrv-ioc)
