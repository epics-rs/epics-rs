# mca-rs

The `mca` record of the synApps [mca](https://github.com/epics-modules/mca)
module (record version 6.01) in Rust: a multichannel analyzer spectrum with 32
regions of interest and acquisition presets, and its soft device support.

## Usage

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
mca-rs = "0.38"   # or epics-rs with the feature `mca`: `epics_rs::mca`
```

```rust
use epics_base_rs::server::ioc_app::IocApplication;
use epics_ca_rs::server::run_ca_ioc_app;
use mca_rs::{DEV_MCA_SOFT, SoftMca};

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let (name, factory) = mca_rs::mca_record_factory();
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(name, factory)
            .register_device_support("mca", &DEV_MCA_SOFT, || Box::new(SoftMca))
            .startup_line(r#"dbLoadRecords("my-mca.db")"#),
    )
    .await
}
```

`my-mca.db`:

```
record(mca, "BL1:mca1") {
    field(DTYP, "Soft Channel")
    field(NMAX, "2048")
    field(NUSE, "2048")
    field(FTVL, "LONG")
    field(R0LO, "100")
    field(R0HI, "200")
}
```

A client puts a spectrum into `VAL` and then 1 into `READ`: `R0` holds the counts
of region 0 and `R0N` its net counts.

## What to know

- `Soft Channel` is the only device support here. It has no hardware behind it
  and never acquires: it serves the spectrum that a client or the database puts
  into `VAL`, up to channel `NUSE`, which is 0 unless you set it. The hardware
  drivers of the upstream module are not in this crate.
- Region sums exist for `FTVL` SHORT, USHORT, LONG, ULONG, FLOAT and DOUBLE.
- Processing a soft mca leaves `DWEL` as it is; C sets it to 0.
- `register_sis38xx_dbd()` adds the sequence program `SIS38XX_SNL` (macros P, R,
  NUM_SIGNALS, FIELD) to the st.cmd command `seq`.

## Links

[docs.rs](https://docs.rs/mca-rs)
