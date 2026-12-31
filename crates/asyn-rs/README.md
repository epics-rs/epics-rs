# asyn-rs

The EPICS [asyn](https://github.com/epics-modules/asyn) module (R4-46) in
Rust: port drivers, asyn device support for records, the `asyn` record and the
asyn iocsh commands.

## Usage

```toml
[dependencies]
asyn-rs = "0.38"    # or epics-rs with the feature `asyn`: `epics_rs::asyn`
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
```

An IOC with a driver of its own:

```rust
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::param::{ParamType, ParamValue};
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::request::ParamSetValue;
use epics_base_rs::server::{ioc_app::IocApplication, iocsh::registry::*};
use std::{error::Error, thread, time::Duration};

struct Thermometer(PortDriverBase);

impl PortDriver for Thermometer {
    fn base(&self) -> &PortDriverBase { &self.0 }
    fn base_mut(&mut self) -> &mut PortDriverBase { &mut self.0 }
}

fn start(ctx: &CommandContext) -> Result<(), Box<dyn Error>> {
    let claim = claim_port_driver("TEMP1")?;
    let mask = InterfaceMask::DRV_USER | InterfaceMask::FLOAT64;
    let mut base = PortDriverBase::new("TEMP1", 1, PortFlags::default(), mask, mask);
    let temperature = base.create_param("TEMPERATURE", ParamType::Float64)?;
    let gate = ctx.db().scan_control().interrupt_gate();
    let runtime = PortManager::global().register_port(claim, Thermometer(base), gate)?;
    let port = runtime.port_handle().clone();
    thread::spawn(move || loop {
        let value = ParamValue::Float64(21.5); // read the hardware here
        let _ = port.set_params_and_notify_blocking(0, vec![ParamSetValue::new(temperature, 0, value)]);
        thread::sleep(Duration::from_secs(1));
    });
    Ok(())
}

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let (name, factory) = asyn_rs::asyn_record::asyn_record_factory();
    let app = IocApplication::new()
        .register_record_type(name, factory)
        .register_startup_command(CommandDef::new(
            "thermometerStart", vec![], "thermometerStart",
            |_: &[ArgValue], ctx: &CommandContext| match start(ctx) {
                Ok(()) => Ok(CommandOutcome::Continue),
                Err(e) => Err(e.to_string()),
            },
        ))
        .startup_script("st.cmd");
    epics_ca_rs::server::run_ca_ioc_app(asyn_rs::adapter::register_asyn_device_support(app)).await
}
```

`st.cmd`:

```
thermometerStart
dbLoadRecords("temp.db")
dbLoadRecords("$(ASYN)/db/asynRecord.db", "P=temp:,R=asyn,PORT=TEMP1,ADDR=0,OMAX=80,IMAX=80")
iocInit
```

`temp.db`:

```
record(ai, "temp") {
    field(DTYP, "asynFloat64")
    field(INP,  "@asyn(TEMP1,0)TEMPERATURE")
    field(SCAN, "I/O Intr")
}
```

## What to know

- `register_asyn_device_support(app)` registers the asyn `DTYP`s and the asyn
  iocsh commands, under their C names: `asynReport`, `asynSetOption`,
  `asynOctetSetInputEos`, `asynSetTraceMask` and so on. Not ported are the
  `devGpib` commands, the GPIB board drivers and the `…Reboot` helpers.
- The ports a startup script can create:

  | Command | Port |
  |---|---|
  | `drvAsynIPPortConfigure(port, "host:port [protocol]", priority, noAutoConnect, noProcessEos)` | TCP or UDP client |
  | `drvAsynIPServerPortConfigure(port, serverInfo, maxClients, priority, noAutoConnect, noProcessEos)` | TCP or UDP server |
  | `drvAsynSerialPortConfigure(port, tty, priority, noAutoConnect, noProcessEos)` | serial line |
  | `prologixGPIBConfigure(port, host, priority, noAutoConnect)` | Prologix GPIB-Ethernet controller |

- `drvAsynFTDIPortConfigure`, `usbtmcConfigure` and `vxi11Configure` only
  parse their arguments: the transport is not written yet, and the port never
  connects, with or without the features `ftdi-mpsse`, `usbtmc` and `vxi11`.
- `asyn_record_factory()` sets `$(ASYN)` to this crate's folder unless it is
  already set. It holds `db/asynRecord.db` and, in `opi/`, the MEDM and PyDM
  screens.
- `default-features = false` leaves out records, device support and iocsh, and
  with them `epics-base-rs`.

## Links

[docs.rs](https://docs.rs/asyn-rs) · example IOC
[scope-ioc](../../examples/scope-ioc) · serial and TCP devices without a
driver of your own: [stream-rs](../stream-rs)
