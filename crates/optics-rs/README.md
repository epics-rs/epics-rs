# optics-rs

The synApps [optics](https://github.com/epics-modules/optics) module
(`3def19d`, after R2-14) in Rust: the optical table record, the sequence
programs for monochromators, slits, filters and beam position monitors, and the
module's databases.

## Usage

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
optics-rs = "0.38"   # or epics-rs with the feature `optics`: `epics_rs::optics`
```

An IOC that runs the filter program:

```rust
use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::records::{busy::BusyRecord, scalcout::ScalcoutRecord};
use epics_ca_rs::server::run_ca_ioc_app;

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let optics = optics_rs::OPTICS_DB_DIR.trim_end_matches("/db");
    epics_base_rs::runtime::env::set_default_path("OPTICS", optics);
    optics_rs::snl::filter_drive::filterDriveRegistrar(); // adds `seq filterDrive`
    let (table, table_factory) = optics_rs::table_record_factory();
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(table, table_factory)
            .register_record_type("busy", || Box::new(BusyRecord::default()))
            .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
            .startup_script("st.cmd"),
    )
    .await
}
```

`st.cmd`, with your own records: `BL1:energy`, the photon energy in keV, and
`BL1:out1` and `BL1:out2`, the `bo` records that move the two filters, whose
states are named `Out` and `In`:

```
dbLoadRecords("$(OPTICS)/db/filterDrive.db", "P=BL1:,R=filter:,DESC=filters,KEV=BL1:energy")
dbLoadRecords("$(OPTICS)/db/filterBladeNoSensor.db", "P=BL1:,R=filter:,N=1,DESC=Al,OUT=BL1:out1,OUT_STRING=Out,IN_STRING=In")
dbLoadRecords("$(OPTICS)/db/filterBladeNoSensor.db", "P=BL1:,R=filter:,N=2,DESC=Cu,OUT=BL1:out2,OUT_STRING=Out,IN_STRING=In")
iocInit
seq filterDrive, "NAME=filters,P=BL1:,R=filter:,NUM_FILTERS=2"
```

## Sequence programs

Each program has a registrar in its module of `optics_rs::snl`; after it, the
shell has the program and `seq`, `seqShow`, `seqStop`. A macro left out of `seq`
takes the default of the `.st` file. `optics_rs::seq_runner::seq_start` starts a
program by name from Rust.

| Program | Registrar in `snl::` | For | Macros |
|---|---|---|---|
| `kohzuCtl` | `kohzu_ctl` | Kohzu monochromator | P, M_THETA, M_Y, M_Z, GEOM |
| `kohzuCtl_soft` | `kohzu_ctl_soft` | the same with soft motors | P, MONO, M_THETA, M_Y, M_Z, GEOM |
| `hrCtl` | `hr_ctl` | high-resolution monochromator | P, N, M_PHI1, M_PHI2 |
| `ml_monoCtl` | `ml_mono_ctl` | multilayer monochromator | P, M_THETA, M_THETA2, M_Y, M_Z, Y_OFF, GEOM |
| `orient` | `orient` | 4-circle diffractometer | P, PM, mTTH, mTH, mCHI, mPHI |
| `filterDrive` | `filter_drive` | filter selection | NAME, P, R, NUM_FILTERS |
| `pf4` | `pf4` | XIA PF4 filters | name, P, H, B, BP, B1 to B4, M |
| `Io` | `io` | ion chamber | P, MONO, VSC |
| `flexCombinedMotion` | `flex_combined_motion` | coarse and fine stage | name, P, M, C, FM, CM |
| `xiahsc` | `xiahsc` | XIA HSC-1 slit | name, S, P, HSC |
| `xia_slit` | `xia_slit` | XIA HSC-1 slit, for scans | name, P, HSC, S |
| `sncqxbpm` | `qxbpm` | quad beam position monitor | name, P, S |

`S` is the name of an asyn record on the device's serial port.

## What to know

- The databases use record types that an IOC registers itself: `busy`, `sseq`,
  `swait`, `transform` and `scalcout` from `epics_base_rs::server::records`,
  `motor` from motor-rs, `epid` from std-rs, `asyn` from asyn-rs.
- `drivers::hsc` and `drivers::qxbpm` hold a simulated HSC-1 and beam position
  monitor, with the st.cmd commands `simHscCreate(port, [pollMs=100])` and
  `simQxbpmCreate(port, [x=0], [y=0], [pollMs=100])`. The IOC registers them,
  `HscHolder::sim_hsc_create_command()` and
  `QxbpmHolder::sim_qxbpm_create_command()`, with `register_startup_command`, and
  calls each holder's `start_all_polling()` in `register_after_init`: until then
  no readback changes.
- `ui/` has the PyDM screens.

## Links

[docs.rs](https://docs.rs/optics-rs) ·
[mini-beamline](../../examples/mini-beamline), an IOC with a simulated Kohzu
monochromator, slit and beam position monitor
