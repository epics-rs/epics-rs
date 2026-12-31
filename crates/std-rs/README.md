# std-rs

The synApps [std](https://github.com/epics-modules/std) module (R3-6-4) in
Rust: the `epid`, `throttle` and `timestamp` records, their device support, the
sequence programs `delayDo` and `femto`, and the module's databases.

## Usage

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
std-rs = "0.38"   # or epics-rs with the feature `std`: `epics_rs::std_mod`
```

An IOC with a PID loop and `delayDo`:

```rust
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::records::{sseq::SseqRecord, transform::TransformRecord};
use epics_ca_rs::server::run_ca_ioc_app;

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let std_dir = std_rs::STD_DB_DIR.trim_end_matches("/db");
    epics_base_rs::runtime::env::set_default_path("STD", std_dir);
    let mut app = IocApplication::new()
        .register_record_type("sseq", || Box::new(SseqRecord::default()))
        .register_record_type("transform", || Box::new(TransformRecord::default()));
    for (name, factory) in std_rs::std_record_factories() {
        app = app.register_record_type(name, factory);
    }
    for (record, support, factory) in std_rs::std_device_supports() {
        app = app.register_device_support(record, support, factory);
    }
    std_rs::snl::delay_do::delayDoRegistrar(); // adds `seq delayDo`
    run_ca_ioc_app(app.startup_script("st.cmd")).await
}
```

`st.cmd`, with your own records as INP and OUT:

```
dbLoadRecords("$(STD)/db/pid_control.db", "P=BL1:,PID=pid1,INP=BL1:temp,OUT=BL1:heater")
dbLoadRecords("$(STD)/db/delayDo.db", "P=BL1:,R=delayDo1")
iocInit
seq delayDo, "P=BL1:,R=delayDo1"
```

`caput BL1:pid1.FBON 1` closes the loop.

## What it has

| | |
|---|---|
| Records | `epid`, `throttle`, `timestamp` |
| `DTYP` of epid | `Soft Channel`, `Async Soft Channel`, `Fast Epid` (over asyn) |
| `DTYP` of others | `Time of Day` (stringin), `Sec Past Epoch` (ai) |
| Programs | `delayDo` (P, R), registrar `snl::delay_do::delayDoRegistrar`; `femto` (P, H, F, G1, G2, G3, NO), registrar `snl::femto::femtoRegistrar` |
| Databases | `db/`, with autosave `.req` files |
| Screens | `ui/`, for PyDM |

- The databases use record types that an IOC registers itself: `busy`,
  `scalcout`, `sseq`, `swait` and `transform` from
  `epics_base_rs::server::records`, `motor` from motor-rs, `sscan` from
  sscan-rs.
- Not in this crate: the subroutine that `pvHistory.db` names, the command
  `doAfterIocInit`, and the VxWorks-only parts.

## Links

[docs.rs](https://docs.rs/std-rs)
