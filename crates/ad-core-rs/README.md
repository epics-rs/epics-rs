# ad-core-rs

The core of EPICS [areaDetector](https://github.com/areaDetector/ADCore)
(ADCore R3-14) in Rust: `NDArray` and its pool, the detector and plugin base
types, and ADCore's databases and screens. The plugins themselves are in
[ad-plugins-rs](../ad-plugins-rs/).

## Usage

```toml
[dependencies]
ad-core-rs = "0.38"    # or epics-rs with the feature `ad`: `epics_rs::ad_core`
asyn-rs = "0.38"
```

A detector driver holds an `ADDriverBase` and sends each frame to the plugins:

```rust
use ad_core_rs::driver::ad_driver::ADDriverBase;
use ad_core_rs::ndarray::{NDDataType, NDDimension};
use ad_core_rs::plugin::runtime::ASYN_NONE;
use asyn_rs::{error::AsynResult, port::InterfaceMask};
use std::error::Error;

fn new_driver() -> AsynResult<ADDriverBase> {
    // port name, addresses, maxMemory in bytes (0: no limit)
    ADDriverBase::new("CAM1", 1, 50_000_000, ASYN_NONE, InterfaceMask::NONE, InterfaceMask::NONE)
}

async fn send_frame(driver: &mut ADDriverBase) -> Result<(), Box<dyn Error>> {
    let size = vec![NDDimension::new(640), NDDimension::new(480)];
    let mut frame = driver.pool.alloc(size, NDDataType::UInt8)?;
    frame.fill().data_mut().as_u8_slice_mut().fill(1); // read the detector here
    // `None` while ArrayCallbacks is 0
    if let Some(frame) = driver.prepare_array(frame)? {
        driver.array_output.publish(frame).await;
    }
    Ok(())
}
```

[sim-detector](../../examples/sim-detector/) is a whole driver with its IOC:

```bash
cargo run -p sim-detector --features ioc --bin sim-ioc -- examples/sim-detector/ioc/st.cmd
```

## What to know

| Feature | Adds |
|---|---|
| `simd` (default) | the SIMD kernels |
| `ioc` | the iocsh side: plugin manager and argument helpers for `*Configure` commands; `EPICS_PV` attributes, which stay undefined without it |

- `db/`, `iocBoot/commonPlugins.cmd` and the screens in `opi/` (MEDM, PyDM) are
  part of the crate. st.cmd reaches them as `$(ADCORE)`, which the `AdIoc` of
  ad-plugins-rs sets. An IOC without `AdIoc` sets it to `ad_core_rs::AD_CORE_DIR`.
- `commonPlugins.cmd` needs `PREFIX`, `PORT`, `QSIZE`, `XSIZE`, `YSIZE` and
  `NCHANS`. As in C, st.cmd creates `image1` itself.
  `epicsEnvSet("ZSTD", "")` before it adds the zstd codecs to the HDF5 and codec
  menus, which are C's otherwise.
- A plugin of your own implements `plugin::runtime::NDPluginProcess`.
  `process_array` takes `&self`, as `NumThreads` threads call it at once.

## Links

[docs.rs](https://docs.rs/ad-core-rs) · [sim-detector](../../examples/sim-detector/)
