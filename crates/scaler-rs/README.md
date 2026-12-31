# scaler-rs

The synApps [scaler](https://github.com/epics-modules/scaler) module (4.1) in
Rust: the `scaler` record for up to 64 channels, its asyn device support, a
software scaler, and the module's databases.

## Usage

```toml
[dependencies]
asyn-rs = "0.38"
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
scaler-rs = "0.38"   # or epics-rs with the feature `scaler`: `epics_rs::scaler`
```

An IOC with a software scaler, which counts what other records hold:

```rust
use epics_base_rs::server::{ioc_app::IocApplication, records::transform::TransformRecord};
use epics_ca_rs::server::run_ca_ioc_app;
use scaler_rs::device_support::{scaler_asyn::ASYN_SCALER_DEVICE, soft_port::SoftScalerPorts};
use std::{slice, sync::Arc};

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let scaler_dir = scaler_rs::SCALER_DB_DIR.trim_end_matches("/db");
    epics_base_rs::runtime::env::set_default_path("SCALER", scaler_dir);
    let ports = Arc::new(SoftScalerPorts::default());
    let (name, factory) = scaler_rs::scaler_record_factory();
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(name, factory)
            .register_record_type("transform", || Box::new(TransformRecord::default()))
            .register_startup_command(ports.configure_command())
            .register_dynamic_device_support(
                &[("scaler", slice::from_ref(&ASYN_SCALER_DEVICE))],
                move |ctx| {
                    let link = asyn_rs::adapter::parse_asyn_link(ctx.out).ok()?;
                    Some(Box::new(ports.device_support(&link.port_name)?))
                },
            )
            .startup_script("st.cmd"),
    )
    .await
}
```

`st.cmd`, where channel 1 reads `BL1:count1`, channel 2 `BL1:count2` and so on
to `BL1:count8`. All eight records must exist, or the scaler never counts.
Channel 1 is the clock, here a record that counts up by 10 in a second (`FREQ`):

```
drvScalerSoftConfigure("SCALER1", 8, "BL1:count%d")
dbLoadRecords("$(SCALER)/db/scaler.db", "P=BL1:,S=scaler1,OUT=@asyn(SCALER1),DTYP=Asyn Scaler,FREQ=10")
iocInit
```

`caput BL1:scaler1.TP 2` sets the counting time to 2 s, `caput BL1:scaler1.CNT 1`
starts a count, which first sets the counted records to 0.

## What to know

- `drvScalerSoftConfigure(port, channels, template)`: `%d` in the template is the
  channel number. Call it before `dbLoadRecords`. Record names are cut to 39
  characters.
- The databases (`scaler.db` for 8 channels, `scaler16.db`, `scaler16m.db`,
  `scaler32.db`, `scalerSoftCtrl.db`) use the `transform` record, which an IOC
  registers itself.
- For your own hardware, implement `device_support::scaler_asyn::ScalerDriver`
  (reset, read, preset, arm, done) and give it to `ScalerAsynDeviceSupport::new`.
- `ui/` has the operator screens, for PyDM.

## Links

[docs.rs](https://docs.rs/scaler-rs)
