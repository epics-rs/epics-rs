# epics-modbus-rs

Modbus TCP, RTU, ASCII and UDP driver for EPICS records: a port of the EPICS
[modbus](https://github.com/epics-modules/modbus) module onto asyn-rs. The
library name is `modbus_rs`.

## Usage

```toml
[dependencies]
asyn-rs = { version = "0.38", features = ["epics"] }
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
epics-modbus-rs = { version = "0.38", features = ["ioc"] }
```

`ioc` (off by default) adds the port driver and the st.cmd commands; without it
the crate is the protocol alone. An IOC with them:

```rust
use epics_ca_rs::server::{ioc_app::IocApplication, run_ca_ioc_app};

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let handle = epics_base_rs::runtime::task::runtime_handle();
    let mut app = IocApplication::new();
    app = asyn_rs::adapter::register_asyn_device_support(app);
    app = modbus_rs::ioc::register_modbus_commands(app, handle);
    run_ca_ioc_app(app.startup_script("st.cmd")).await
}
```

`st.cmd`, as in C, with the crate's [db/](db/) folder copied beside it, since
cargo installs no templates:

```
drvAsynIPPortConfigure("PLC", "192.168.1.10:502")
modbusInterposeConfig("PLC", 0, 1000, 0)
drvModbusAsynConfigure("PLC:HR", "PLC", 0, 3, 0, 10, "UINT16", 100, "")
dbLoadRecords("db/longin.template", "P=IOC:,R=Level,PORT=PLC:HR,OFFSET=0,SCAN=I/O Intr")
iocInit()
```

## Commands

`modbusInterposeConfig portName linkType timeoutMsec writeDelayMsec`, before the
ports that use `portName`

- `linkType`: 0 TCP, 1 RTU, 2 ASCII, 3 UDP
- `timeoutMsec`: 0 means 2000

`drvModbusAsynConfigure portName octetPort slave function startAddr length
dataType pollMsec plcType`

- `function`: 1–6, 15, 16, 17, and 123 or 223 for a read or a write with
  Modbus function 23
- `startAddr`: -1 makes the records' offsets absolute addresses
- `dataType`: a name from the list in [db/README.md](db/README.md)

Not ported: `testModbusSyncIOConfigure` and the `testClient` program.

## Links

- [Record templates](db/) of the C module, with their macros
- [modbus-ioc](../../examples/modbus-ioc/), an example IOC
- [API documentation](https://docs.rs/epics-modbus-rs)
