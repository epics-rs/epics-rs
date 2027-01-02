# ad-plugins-rs

The plugins of EPICS [areaDetector](https://github.com/areaDetector/ADCore)
(ADCore R3-14) in Rust, and `AdIoc`, an IOC program with all of them
registered. Drivers and plugins of your own are built on
[ad-core-rs](../ad-core-rs/).

## Usage

```toml
[dependencies]
ad-plugins-rs = { version = "0.38", features = ["pva"] }
epics-base-rs = "0.38"
```

With CA only it is also in epics-rs, feature `ioc`, as `epics_rs::ad_plugins`.

A detector IOC, here with the simulated detector:

```rust
use ad_plugins_rs::ioc::AdIoc;

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    let mut ioc = AdIoc::new();
    // for a detector of your own: ioc.register_startup_command(...)
    sim_detector::ioc_support::register(&mut ioc);
    ioc.run_from_args_with_pva().await // CA and PVA; run_from_args() for CA only
}
```

[sim-detector](../../examples/sim-detector/) is not published, so this program
runs from a checkout of the repository, where it is `sim-ioc`. The argument is
the st.cmd:

```bash
cargo run -p sim-detector --features ioc --bin sim-ioc -- st.cmd
```

`st.cmd`:

```
epicsEnvSet("PREFIX", "SIM1:")
epicsEnvSet("PORT",   "SIM1")
epicsEnvSet("QSIZE",  "20")
epicsEnvSet("XSIZE",  "1024")
epicsEnvSet("YSIZE",  "1024")
epicsEnvSet("NCHANS", "2048")
epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(ADCORE)/db")

simDetectorConfig("$(PORT)", 1024, 1024, 1, 0, 50000000)
dbLoadRecords("$(ADSIMDETECTOR)/db/simDetector.template", "P=$(PREFIX),R=cam1:,PORT=$(PORT),ADDR=0,TIMEOUT=1")

NDStdArraysConfigure("IMAGE1", $(QSIZE), 0, "$(PORT)", 0)
dbLoadRecords("NDStdArrays.template", "P=$(PREFIX),R=image1:,PORT=IMAGE1,NDARRAY_PORT=$(PORT),TYPE=Int8,FTVL=UCHAR,NELEMENTS=1048576")
< $(ADCORE)/iocBoot/commonPlugins.cmd
iocInit()
```

## Plugins

The commands take ADCore's arguments, `(portName, queueSize, blockingCallbacks,
NDArrayPort, NDArrayAddr, ...)`, and the databases are ADCore's.

| | Commands |
|---|---|
| Statistics | `NDStatsConfigure`, `NDROIStatConfigure`, `NDTimeSeriesConfigure`, `NDAttrConfigure`, `NDAttrPlotConfig` |
| Images | `NDROIConfigure`, `NDTransformConfigure`, `NDColorConvertConfigure`, `NDOverlayConfigure`, `NDProcessConfigure`, `NDFFTConfigure`, `NDBadPixelConfigure`, `NDCodecConfigure` |
| Flow | `NDCircularBuffConfigure`, `NDGatherConfigure`, `NDScatterConfigure`, `NDPosPluginConfigure` |
| Clients | `NDStdArraysConfigure`, `NDPvaConfigure`, `NDPvxsConfigure` |
| Files | `NDFileHDF5Configure`, `NDFileNexusConfigure`, `NDFileNetCDFConfigure`, `NDFileTIFFConfigure`, `NDFileJPEGConfigure`, `NDFileMagickConfigure`, `NDFileNullConfigure` |

Different from C:

- `NDFileNetCDF` writes netCDF-4, not the classic format.
- `NDFileMagick` writes PNG, JPEG, BMP, GIF, TIFF, TGA and PNM, chosen by the
  file extension. ImageMagick's other formats are not there.
- The HDF5 and codec plugins can compress with zstd. The menus name it only
  where the template is loaded with `ZSTD=`, or after
  `epicsEnvSet("ZSTD", "")` in front of `commonPlugins.cmd`, because a client
  such as ophyd-async refuses a menu with more choices than C's. By number
  (`Compression` 8 and 9, `Compressor` 7 and 8) it is always taken.
- `startPVAServer` is accepted and does nothing: `run_from_args_with_pva`
  starts the server.

## Features

| Feature | Adds |
|---|---|
| `parallel` (default) | plugins with much arithmetic split large frames over threads, at most the number of CPUs minus 2; `par_util::set_num_threads(n)` before the first frame sets the number |
| `simd` (default) | the SIMD kernels |
| `ioc` | `AdIoc` and the st.cmd commands |
| `pva` | `ioc`, the PVA server and the image PV of `NDPvaConfigure`; without it that plugin serves nothing |

`AD_HDF5_FSYNC_ON_CLOSE=1` in the environment makes the HDF5 plugin sync a file
to disk as it closes it.

## Links

[docs.rs](https://docs.rs/ad-plugins-rs) · [sim-detector](../../examples/sim-detector/)
