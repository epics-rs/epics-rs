# motor-rs

The EPICS [motor](https://github.com/epics-modules/motor) record (R7-4-5) in
Rust, with its asyn and soft device support, a simulated motor, and the base a
motor driver is built on.

## Usage

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
motor-rs = "0.38"   # or epics-rs with the feature `motor`: `epics_rs::motor`
```

An IOC with simulated motors:

```rust
use epics_base_rs::server::ioc_app::IocApplication;
use epics_ca_rs::server::run_ca_ioc_app;
use motor_rs::{devices, ioc::SimMotorHolder};

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let (name, factory) = motor_rs::motor_record_factory();
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(name, factory)
            .register_dynamic_device_support(
                &devices::devices(),
                devices::device_support_factory(),
            )
            .register_startup_command(SimMotorHolder::new().sim_motor_create_command())
            .startup_script("st.cmd"),
    )
    .await
}
```

`st.cmd`:

```
simMotorCreate("SIM1", -100000, 100000)
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=sim:,M=m1,PORT=SIM1")
iocInit
```

## st.cmd commands

A command exists only in an IOC that registers it with
`register_startup_command`.

| Command | From |
|---|---|
| `simMotorCreate(port, lowLimit, highLimit, [pollMs=100], [start=0])`, limits and start in steps | `ioc::SimMotorHolder::sim_motor_create_command()` |
| `setMovingPollPeriod(port, seconds)`, `setIdlePollPeriod(port, seconds)`, `asynMotorEnableMoveToHome(port, axis, distance)` | `ioc::asyn_motor_controller_commands()` |
| `motorUtilInit(prefix)`, `printChIDlist`, `listMovingMotors` | `motor_util::motor_util_commands()` |

## Databases and screens

`motor_record_factory()` sets `$(MOTOR)` to this crate's folder unless it is
already set. `$(MOTOR)/db` holds the motor module's databases and autosave
request files, `$(MOTOR)/ioc/motor.template` a single motor, and `opi/` the
MEDM and PyDM screens.

A record's `DTYP` is `asynMotor` with `OUT "@asyn(PORT,ADDR)"`, or
`Soft Channel` for a motor made of links.

## Writing a driver

Implement `asyn_rs::interfaces::motor::AsynMotor`. Positions are in steps and
velocities in steps/s; the record does the `MRES` conversion. The driver's
create command then calls `devices::register_controller_port`, builds the axes
with `builder::MotorBuilder` (one axis) or `builder::ControllerBuilder`
(several), and hands each to `devices::register_axis`. Vendor drivers are in
[epics-rs-iocs](https://github.com/epics-rs/epics-rs-iocs).

## Links

[docs.rs](https://docs.rs/motor-rs) · example IOCs
[mini-beamline](../../examples/mini-beamline) and
[ophyd-test-ioc](../../examples/ophyd-test-ioc)
