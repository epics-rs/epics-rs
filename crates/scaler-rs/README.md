# scaler-rs

Pure Rust port of the EPICS [scaler](https://github.com/epics-modules/scaler) module (scaler 4.1) — multi-channel counter/timer record with preset and auto-count support.

No C dependencies. Just `cargo build`.

**Repository:** <https://github.com/epics-rs/epics-rs>

## Overview

The scaler record represents a multi-channel counter (typically a VME or PCI scaler card) with up to 64 input channels. Each channel counts pulses, with one channel often dedicated to a time-base that gates the others. The record supports two modes:

- **OneShot** — count for a configurable time then stop
- **AutoCount** — periodically count with display refresh, often used while idle

scaler-rs is a faithful Rust port of the C++ scalerRecord, including the full state machine, preset/gate/direction/name per-channel configuration, periodic display update during counting, and device support over a
`ScalerDriver` trait.

## Features

### scaler Record
- **64-channel 32-bit counters** — `S1`–`S64` (counts), `PR1`–`PR64` (presets), `G1`–`G64` (gates), `D1`–`D64` (directions), `NM1`–`NM64` (names)
- **Time base** — channel 1 typically scales TP (time preset) for fixed-time counting
- **Two count modes** — OneShot (CNT=1 → count then stop) and AutoCount (continuous with rate-limited display)
- **Delayed start** — DLY (OneShot delay) and DLY1 (AutoCount delay) for synchronizing with external events
- **Display rate** — RATE/RAT1 control how often counts are read while counting
- **Output links** — COUT ("CNT Output") and COUTP ("CNT Output Prompt") write CNT out when counting starts or stops
- **Per-channel naming** — NMx fields populate display labels in OPI screens
- **Status fields** — CNT (count enable), CONT (OneShot/AutoCount select), T and VAL (elapsed time)

### Device Support
- **Device support** (`scaler_asyn.rs`) — bridges the scaler record to a `ScalerDriver` trait with `reset`, `read`, `write_preset`, `arm` operations and a `SCALER_DONE` interrupt registration (`DoneInterrupt`, with `DoneParam` for an `asynPortDriver`-style driver and its boot replay), and exports the seven asyn `drvInfo` strings (`SCALER_RESET`, `SCALER_READ`, …) a port driver would match on. It implements `epics_base_rs`'s `DeviceSupport` directly; the crate does not depend on `asyn-rs`
- **Software scaler** (`scaler_soft.rs`) — `SoftScalerDriver`, C `drvScalerSoft.c` over a `CountSource`: the input PVs, or an in-process array (`SharedCounts`) a test writes
- **Soft scaler ports** (`soft_port.rs`) — `SoftScalerPorts::configure(port, max_chans, pv_template)`, and the iocsh command `drvScalerSoftConfigure`: counters read from the database PVs the template names, served to `Asyn Scaler` device support
- **Synchronous dset** — device support binds the driver to the record at init; `process()` calls `arm`/`reset`/`write_preset`/`read` at the points C's `scalerRecord.c` does; completion arrives as the driver's done interrupt, which processes the record (`deviceCallbackFunc`)

### Database Templates (bundled)
- `scaler.db` — base scaler record (64-channel)
- `scaler16.db` / `scaler32.db` / `scaler16m.db` — sized variants
- `scalerSoftCtrl.db` — software-only test scaler
- `scaler*_settings.req` — autosave request files for the 8/16/32/64-channel
  variants, plus the per-channel `scaler_channelN_settings.req`

### PyDM Screens (bundled in `ui/`)
- 16-channel: full, more, calc variants
- 32-channel: full, more, calc variants
- 64-channel: split into two halves with main + 33–64 sub-screens

## Architecture

```
scaler-rs/
├── src/
│   ├── lib.rs                  # public API + factory
│   ├── records/
│   │   ├── mod.rs              # re-exports
│   │   └── scaler.rs           # ScalerRecord (Record trait + state machine)
│   ├── records/dbd_generated.rs # the field table generated from scalerRecord.dbd
│   └── device_support/
│       ├── mod.rs              # module list
│       ├── scaler_asyn.rs      # ScalerDriver trait, DeviceSupport impl, asyn drvInfo strings
│       ├── scaler_soft.rs      # SoftScalerDriver (drvScalerSoft.c)
│       └── soft_port.rs        # SoftScalerPorts (drvScalerSoftConfigure)
├── db/                         # database templates + autosave .req files
└── ui/                         # PyDM .ui screens (16/32/64 channel)
```

## Usage

```toml
[dependencies]
epics-rs = { version = "0.36", features = ["scaler"] }
```

### Register the Record Type

```rust
use epics_base_rs::server::ioc_app::IocApplication;
use epics_ca_rs::server::run_ca_ioc_app;
use scaler_rs::scaler_record_factory;

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let (name, factory) = scaler_record_factory();

    // `run_ca_ioc_app` runs C's `rsrvRegistrar` first, so `casr` and the
    // `dbsr` server layer exist before `iocInit` rather than after it.
    // The database loads through the shell, as in C: `db_file` is
    // `IocBuilder`'s, and an `IocApplication` has no second loader.
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(name, factory)
            .startup_line(r#"dbLoadRecords("db/scaler16.db")"#),
    )
    .await
}
```

### Software Driver (Simulation)

```rust
use scaler_rs::device_support::scaler_soft::SoftScalerDriver;

// The channel count alone; it is clamped to MAX_SCALER_CHANNELS (64).
// Its counts are an in-process array: `driver.shared_counts()`.
let driver = SoftScalerDriver::new(16);
```

### Soft Scaler Port (`drvScalerSoftConfigure`)

```rust
use std::sync::Arc;

use scaler_rs::device_support::scaler_asyn::ASYN_SCALER_DEVICE;
use scaler_rs::device_support::soft_port::SoftScalerPorts;

let ports = Arc::new(SoftScalerPorts::default());
let command = ports.configure_command();
let app = app
    .register_dynamic_device_support(
        &[("scaler", std::slice::from_ref(&ASYN_SCALER_DEVICE))],
        move |ctx| {
            let link = asyn_rs::adapter::parse_asyn_link(ctx.out).ok()?;
            Some(Box::new(ports.device_support(&link.port_name)?))
        },
    )
    .register_startup_command(command);
```

The startup script then configures a port as C's does, before `dbLoadRecords`:

```
drvScalerSoftConfigure("SCALER1", 8, "$(P)count%d")
```

### Operating the Scaler (CA)

```bash
# Set up
caput SCALER:TP 1.0       # 1 second count time
caput SCALER:PR1 1000000  # channel 1 preset (time base)
caput SCALER:CNT 1        # start counting

# Watch results
camonitor SCALER:S1 SCALER:S2 SCALER:S3
```

## Testing

```bash
cargo nextest run -p scaler-rs
```

Test coverage: state machine transitions (OneShot → arm → counting → done), AutoCount periodic refresh, preset writing, gate/direction handling, COUT/COUTP link firing, soft driver count generation, the device-support bridge.

## Dependencies

- epics-base-rs — Record trait, DeviceSupport, ProcessAction (the record's
  `Record` impl is hand-written, not derived)
- epics-ca-rs — the `run_ca_ioc_app` entry point the example uses
- tokio, tracing

## Requirements

- Rust 1.99.1 (`rust-toolchain.toml`), edition 2024

## License

[EPICS Open License](../../LICENSE)
