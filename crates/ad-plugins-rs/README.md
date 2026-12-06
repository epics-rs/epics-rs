# ad-plugins-rs

NDPlugin implementations for [ad-core-rs](../ad-core-rs/). 27 image processing
and data handling plugins for real-time detector data pipelines.

No C dependencies. Pure Rust with real encoding libraries (JPEG, TIFF, LZ4, FFT).

**Repository:** <https://github.com/epics-rs/epics-rs>

## Plugins

### Statistical Analysis

| Plugin | Description |
|--------|-------------|
| **NDStats** | Min/max/mean/sigma/total, centroid with threshold, histogram, row/column profiles, higher-order moments |
| **NDROIStat** | Multi-ROI statistics with background subtraction and time series |
| **NDAttrPlot** | Circular buffer tracking of numeric NDArray attributes |
| **NDAttribute** | Single attribute extraction with cumulative sum |

### Image Transformation

| Plugin | Description |
|--------|-------------|
| **NDROIPlugin** | Region-of-interest extraction with auto-center (CoM/Peak), binning, per-dimension enable |
| **NDTransform** | 8 geometric transforms: rotations (90/180/270), flips (H/V/diagonal) |
| **NDColorConvert** | RGB/Mono conversion, Bayer demosaic (bilinear), false-color Rainbow and Iron maps (ADCore `colorMaps.h`) |
| **NDOverlay** | Draw shapes (cross, rectangle, ellipse, text) with 5x7 bitmap font |

### Array Processing

| Plugin | Description |
|--------|-------------|
| **NDProcess** | 4-tap recursive filter, background/flatfield save, offset/scale, clipping |
| **NDFFT** | 1D (rows) and 2D (separable) FFT via rustfft, DC suppression, frame averaging |

### Data Buffering

| Plugin | Description |
|--------|-------------|
| **NDCircularBuff** | Pre/post-trigger ring buffer with Calc expression evaluator |
| **NDTimeSeries** | Fixed/Circular (C `TSAcquireMode`) accumulation for statistics channels |
| **NDStdArrays** | Latest array storage (passthrough with caching) |

### File I/O

| Plugin | Description |
|--------|-------------|
| **NDFileHDF5** | HDF5 file writer via `rust-hdf5`, with the custom-layout XML engine of C's `NDFileHDF5` |
| **NDFileJPEG** | JPEG encoding via jpeg-encoder |
| **NDFileTIFF** | TIFF encoding/decoding via the `image` crate |
| **NDFileNetCDF** | netCDF-4 writer, through `rust-hdf5` |
| **NDFileNexus** | NeXus file writer |
| **NDFileMagick** | the ImageMagick-style format set, via the `image` crate |
| **NDFileNull** | writes nothing, so `DeleteDriverFile` can delete a driver's own files |

### Codec

| Plugin | Description |
|--------|-------------|
| **NDCodec** | Compression and decompression: JPEG, Zlib, LZ4 (lz4_flex), LZ4HDF5, Blosc, BSLZ4; preserves original data type |

### Position & Pixel Correction

| Plugin | Description |
|--------|-------------|
| **NDPos** | Attach position metadata from an XML (C `pos_layout`) or JSON list (Discard/Keep modes) |
| **NDBadPixel** | Bad pixel correction: Set (fixed value), Replace (neighbor), Median (kernel). JSON config |

### Multiplexing

| Plugin | Description |
|--------|-------------|
| **NDGather** | Passthrough multiplexer (many → one) |
| **NDScatter** | Round-robin splitter (one → many) |
| **Passthrough** | No-op stand-in for NDPluginPva / NDPluginPvxs without the `pva` feature |

### Serving

| Plugin | Description |
|--------|-------------|
| **NDPluginPva** | serves the latest NDArray as an NTNDArray over pvAccess (`pva` feature); `NDPvaConfigure` and `NDPvxsConfigure` |

## Features

```toml
[features]
default   = ["parallel", "simd"]
parallel  = ["rayon"]       # rayon data-parallelism for CPU-heavy plugins
simd      = ["dep:fearless_simd", "dep:fearless_simd_macros", "ad-core-rs/simd"]  # the SIMD kernels
ioc       = ["dep:epics-ca-rs", "ad-core-rs/ioc"]  # IOC startup commands (NDStatsConfigure, etc.)
pva       = ["ioc", "dep:epics-pva-rs", "dep:epics-bridge-rs"]   # NDPluginPva, AdIoc::run_with_pva
```

HDF5 is not feature-gated: `rust-hdf5` is an unconditional dependency, built
with `threadsafe`, `all_filters` and `parallel`.

### Parallel Processing

The `parallel` feature (enabled by default) uses [rayon](https://docs.rs/rayon) to parallelize CPU-heavy image processing in 4 plugins:

| Plugin | Parallelized Operations |
|--------|------------------------|
| **NDROIStat** | Per-ROI stats computation (one ROI per claim) |
| **NDStats** | Basic stats, centroid and histogram (chunks, merged in order) |
| **NDColorConvert** | Bayer demosaic (`bayer_to_rgb1`, one row per claim) |
| **NDProcess** | Stages 1–4: background, flat field, offset/scale, clipping (element-wise chunks) |

Not parallelized: FFT (rustfft internal SIMD), recursive filter (IIR dependency chain), profiles (memory access pattern), Overlay/Transform (lightweight).

**Thread pool management:**

All plugins share one rayon `ThreadPool` per L3 cache domain, to avoid over-subscription when multiple plugins process data concurrently, and a pass runs on the pool of the domain its caller runs in, whose cache holds the frame. A domain's pool has one worker per physical core the process may use there (its CPUs in sysfs within the process's affinity mask), at most `available_cores - 2`, reserving headroom for port driver data threads, autoconnect tasks, and the async runtime; its workers are pinned to those CPUs. With one domain, or no topology in sysfs (and off Linux), there is one unpinned pool of `available_cores - 2` workers (minimum 1).

To override the thread count, which gives one unpinned pool of that many workers, call `set_num_threads()` before the first array is processed:

```rust
ad_plugins_rs::par_util::set_num_threads(4);
```

A pass is split only when it has at least two chunks and its estimated serial time reaches the point from which the split measured faster at that site (`par_util::pool_wins`); below that, the sequential path is used, as C does for every frame. A split pass runs on the calling thread as well: it claims chunks from the first, and pool workers join as they wake, so a pass never waits for a sleeping worker (`par_util::map_indices`).

To disable parallelism entirely:

```toml
ad-plugins-rs = { version = "0.36", default-features = false }
```

## Usage

Each plugin implements `NDPluginProcess`:

```rust
use ad_core_rs::plugin::runtime::NDPluginProcess;
use ad_plugins_rs::stats::StatsProcessor;

let stats = StatsProcessor::new();
// `&self`, not `&mut self`: the runtime runs one processor on NumThreads
// callback threads at once, so a stateful plugin owns its own locking.
let result = stats.process_array(&array, &pool);
// result.output_arrays carries the processed frames, result.param_updates
// the parameter writes the runtime posts.
```

With the `ioc` feature, plugins register as st.cmd startup commands:

```bash
# In st.cmd
# portName, queueSize, blockingCallbacks, NDArrayPort, NDArrayAddr
NDStatsConfigure("STATS1", 5, 0, "SIM1", 0)
NDROIConfigure("ROI1", 5, 0, "SIM1", 0)
NDStdArraysConfigure("IMAGE1", 5, 0, "SIM1", 0)
```

## Build

```bash
cargo build -p ad-plugins-rs                        # plugins only
cargo build -p ad-plugins-rs --features ioc,pva     # with IOC commands and NDPluginPva
cargo nextest run -p ad-plugins-rs
```

## License

[EPICS Open License](../../LICENSE)
