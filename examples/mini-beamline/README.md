# Mini Beamline IOC

A beamline simulation IOC for epics-rs, inspired by
[caproto](https://github.com/caproto/caproto)'s
[`ioc_examples/mini_beamline.py`](https://github.com/caproto/caproto/blob/master/caproto/ioc_examples/mini_beamline.py).

Provides a simulated beam current, three 1D point detectors, one 2D area detector (MovingDot), a Kohzu double-crystal monochromator (DCM), an HSC-1 slit controller, a quad BPM, and eight simulation motors.

## Devices

### Beam Current

Simulates a sinusoidal beam current:

```
I(t) = OFFSET + AMPLITUDE * sin(2*pi*t / PERIOD)
```

Updated periodically by a background thread and delivered to clients via I/O Intr scanning.

### Point Detectors

Each point detector takes motor position and beam current as inputs and computes a scalar detector value. Three modes are available:

| Name | Mode | Formula | Default sigma | Default center |
|------|------|---------|---------------|----------------|
| PinHole | Gaussian peak | `N * I * exp * e^(-(mtr-center)^2 / 2*sigma^2)` | 5.0 | 0.0 |
| Edge | Error function | `N * I * exp * erfc((center-mtr) / sigma) / 2` | 2.5 | 5.0 |
| Slit | Double error function | `N * I * exp * (erfc((mtr-center)/sigma) - erfc((mtr+center)/sigma)) / 2` | 2.5 | 7.5 |

The detector value is automatically recomputed whenever the motor RBV changes via CP links.

### MovingDot (2D Area Detector)

An area detector that produces images with a 2D Gaussian spot that moves according to two motor axes (X, Y).
Follows the ADDriver pattern and supports Single/Multiple/Continuous image modes.

- Gaussian spot: `sigma_x=50, sigma_y=25` (pixels, configurable)
- Background noise: `Poisson(lambda=1000)`
- When the shutter is closed, only background noise is produced (dark frame)

The MovingDot acquisition task is fully async. A driver author only needs three types:

| Type | Purpose |
|------|---------|
| `asyn_rs::port_handle::PortHandle` | Read/write parameters via `read_int32().await`, `set_params_and_notify().await` |
| `ad_core_rs::plugin::channel::ArrayPublisher` | Publish a generated frame to downstream plugins: `publisher.publish(frame).await` |
| `ad_core_rs::ndarray_pool::DriverPool` | Frames plugins receive; their queued count holds ADAcquireBusy under WaitForPlugins |

The acquisition loop runs inside a `current_thread` tokio runtime created by the task thread (`ad_core_rs::runtime::run_thread_named`). All I/O is async and reliable — there are no lossy or blocking APIs in the data path.

### Kohzu DCM (Double Crystal Monochromator)

Simulates a Kohzu-style double-crystal monochromator with optics' `kohzuCtl.st`, compiled by snc-rs and run on `epics-seq-rs` (`seqStart("kohzuCtl", ...)` in `st.cmd`). Three `SimMotor` axes (Theta, Y, Z) are driven by the program from the energy setpoint.

| PV | Type | Description |
|----|------|-------------|
| `mini:BraggEAO` | ao | Energy setpoint (keV) |
| `mini:BraggERdbkAO` | ao | Energy readback (keV) |
| `mini:BraggLambdaRdbkAO` | ao | Wavelength readback (A) |
| `mini:BraggThetaRdbkAO` | ao | Theta readback (deg) |
| `mini:KohzuMoving` | busy | Moving indicator |
| `mini:KohzuModeBO` | bo | Manual(0) / Auto(1) |

The motors boot at 0, and `kohzuCtl` refuses a theta, Y or Z readback of 0
(`mini:KohzuSeqMsg1SI` reads "Theta Readback of 0 not reasonable"), so move them
off zero first. The program then finishes its init and sets Manual once more
(`mini:KohzuSeqMsg1SI` reads "y offset changed to 17.500000", about 3 s later).
After that, switch to Auto and set the energy; the program calculates the Bragg
angle and drives the motors:

```bash
caput -w 10 mini:dcm:theta 10
caput -w 10 mini:dcm:y 10
caput -w 10 mini:dcm:z 50
sleep 5
caput mini:KohzuModeBO 1
caput mini:BraggEAO 8.0
caget mini:BraggThetaRdbkAO
camonitor mini:dcm:theta.RBV
```

### HSC-1 Slit Controller

Simulated XIA HSC-1 four-blade slit using `SimHsc` from `optics-rs`. Supports gap/center and individual blade control.

Record names follow optics' `xiahsc.db`, so a display built for the real module
finds them; only the parameters `HscDriver` implements appear.

| PV | Description |
|----|-------------|
| `mini:hsc1:width` / `widthRB` | Horizontal gap setpoint / readback (mm) |
| `mini:hsc1:h0` / `h0RB` | Horizontal center setpoint / readback (mm) |
| `mini:hsc1:height` / `heightRB` | Vertical gap setpoint / readback (mm) |
| `mini:hsc1:v0` / `v0RB` | Vertical center setpoint / readback (mm) |
| `mini:hsc1:t` / `tRB` | Top blade setpoint / readback (mm) |
| `mini:hsc1:b` / `bRB` | Bottom blade setpoint / readback (mm) |
| `mini:hsc1:l` / `lRB` | Left blade setpoint / readback (mm) |
| `mini:hsc1:r` / `rRB` | Right blade setpoint / readback (mm) |
| `mini:hsc1:busy` | Done / Moving — any blade in motion |
| `mini:hsc1:power` / `powerRB` | Drive power level 0-2 |
| `mini:hsc1:error` / `errMsg` | Error code / message — 15 and "H/V soft limits exceeded" on a refused move, 0 and "no error" on an accepted one |

### Quad BPM

Simulated Oxford quad X-ray beam position monitor using `SimQxbpm`. Reports X/Y beam position from four simulated diode currents.

Record names follow optics' `qxbpm.db`. The beam position is read-only: the
driver computes it from the diode currents, which the simulation generates from
the position given to `simQxbpmCreate`.

| PV | Description |
|----|-------------|
| `mini:bpm1:pos:x` / `pos:y` | Beam position (mm) |
| `mini:bpm1:current:a` … `:d` | Diode currents (A) |
| `mini:bpm1:current:total` | Summed diode current (A) |
| `mini:bpm1:current:low` | Ok / Low — below the current limit |
| `mini:bpm1:gain` / `gainRB` | Current range: 350 nA, 700 nA, 1400 nA, 7 uA, 70 uA, 700 uA |
| `mini:bpm1:mode` / `modeRB` | Signal mode: Single, Average, Window |

### Motors

Eight full MotorRecords using `SimMotor` from `motor-rs`:

| PV | Description |
|----|-------------|
| `mini:ph:mtr` | PinHole detector motor |
| `mini:edge:mtr` | Edge detector motor |
| `mini:slit:mtr` | Slit detector motor |
| `mini:dot:mtrx` | MovingDot X-axis motor |
| `mini:dot:mtry` | MovingDot Y-axis motor |
| `mini:dcm:theta` | DCM Theta motor (-10 to 90 deg) |
| `mini:dcm:y` | DCM Y motor |
| `mini:dcm:z` | DCM Z motor |

## PV Reference

### Beam Current

| PV | Type | Description |
|----|------|-------------|
| `mini:current` | ai | Beam current (mA, I/O Intr) |

### Random Waveform Benchmark PVs

| PV | Type | Description |
|----|------|-------------|
| `mini:wf1` ... `mini:wf10` | waveform | 10000-element DOUBLE arrays refreshed once per second |
| `mini:wf:bundle` | native PVA structure | Aggregate PVA PV containing `wf1` ... `wf10` as once-per-second `double[]` fields |

### Point Detectors

For each `R` = `ph:`, `edge:`, `slit:`:

| PV | Type | Description |
|----|------|-------------|
| `mini:{R}MotorPos` | ao | Motor position (CP link from motor RBV) |
| `mini:{R}BeamCurrent` | ao | Beam current (CP link from mini:current) |
| `mini:{R}ExposureTime` | ao | Exposure time (s, user-settable) |
| `mini:{R}ExposureTime_RBV` | ai | Exposure time readback |
| `mini:{R}DetValue_RBV` | ai | Detector value (I/O Intr) |
| `mini:{R}DetSigma` | ao | Detector sigma (user-settable) |
| `mini:{R}DetSigma_RBV` | ai | Sigma readback |
| `mini:{R}DetCenter` | ao | Detector center (user-settable) |
| `mini:{R}DetCenter_RBV` | ai | Center readback |

### MovingDot Area Detector

Uses the standard areaDetector PV convention: `P=mini:dot:, R=cam1:` for the driver,
with plugins under the same prefix (`mini:dot:image1:`, `mini:dot:Stats1:`, etc.).

| PV | Type | Description |
|----|------|-------------|
| `mini:dot:cam1:Acquire` | bo | Start/stop acquisition |
| `mini:dot:cam1:Acquire_RBV` | bi | Acquisition status readback |
| `mini:dot:cam1:ImageMode` | mbbo | Single / Multiple / Continuous |
| `mini:dot:cam1:ImageMode_RBV` | mbbi | Image mode readback |
| `mini:dot:cam1:NumImages` | longout | Number of images (Multiple mode) |
| `mini:dot:cam1:NumImages_RBV` | longin | Number of images readback |
| `mini:dot:cam1:NumImagesCounter_RBV` | longin | Images acquired so far |
| `mini:dot:cam1:AcquireTime` | ao | Exposure time (s) |
| `mini:dot:cam1:AcquireTime_RBV` | ai | Exposure time readback |
| `mini:dot:cam1:AcquirePeriod` | ao | Acquisition period (s) |
| `mini:dot:cam1:AcquirePeriod_RBV` | ai | Acquisition period readback |
| `mini:dot:cam1:DetectorState_RBV` | mbbi | Detector state (Idle/Acquire/...) |
| `mini:dot:cam1:AcquireBusy` | busy | Whether acquisition is in progress |
| `mini:dot:cam1:ArrayCounter` | longout | Frame counter (resettable) |
| `mini:dot:cam1:ArrayCounter_RBV` | longin | Frame counter readback |
| `mini:dot:cam1:ArrayCallbacks` | bo | Enable/disable NDArray callbacks |
| `mini:dot:cam1:ArrayCallbacks_RBV` | bi | Callback status readback |
| `mini:dot:cam1:MaxSizeX_RBV` | longin | Maximum image width |
| `mini:dot:cam1:MaxSizeY_RBV` | longin | Maximum image height |
| `mini:dot:cam1:SizeX` | longout | Image width |
| `mini:dot:cam1:SizeX_RBV` | longin | Width readback |
| `mini:dot:cam1:SizeY` | longout | Image height |
| `mini:dot:cam1:SizeY_RBV` | longin | Height readback |
| `mini:dot:cam1:MotorXPos` | ao | X motor position (CP from mtrx RBV) |
| `mini:dot:cam1:MotorXPos_RBV` | ai | X motor position readback |
| `mini:dot:cam1:MotorYPos` | ao | Y motor position (CP from mtry RBV) |
| `mini:dot:cam1:MotorYPos_RBV` | ai | Y motor position readback |
| `mini:dot:cam1:BeamCurrent` | ao | Beam current (CP from mini:current) |
| `mini:dot:cam1:BeamCurrent_RBV` | ai | Beam current readback |
| `mini:dot:cam1:ShutterOpen` | bo | Shutter open/closed |
| `mini:dot:cam1:ShutterOpen_RBV` | bi | Shutter status readback |
| `mini:dot:cam1:Manufacturer_RBV` | stringin | Manufacturer ("Mini Beamline") |
| `mini:dot:cam1:Model_RBV` | stringin | Model name ("Moving Dot") |
| `mini:dot:image1:ArrayData` | waveform | Image data (FTVL=SHORT, NELM=307200) |

## Quick Start

```bash
# Build
cargo build --release -p mini-beamline --features ioc

# Run
./target/release/mini-ioc examples/mini-beamline/ioc/st.cmd
```

### Acquire an image and display with Python

```bash
# 1. Enable callbacks on the driver AND on the plugin that serves ArrayData.
#    NDPluginBase.template defaults EnableCallbacks to Disable, and
#    the st.cmd's image1 does not override it, so without this ArrayData
#    stays at its .db value however many frames the driver produces.
caput mini:dot:cam1:ArrayCallbacks 1
caput mini:dot:image1:EnableCallbacks 1

# 2. Acquire a single image
caput mini:dot:cam1:ImageMode 0          # Single
caput mini:dot:cam1:AcquireTime 0.1
caput mini:dot:cam1:Acquire 1

# 3. Read the image data
caget mini:dot:image1:ArrayData
```

```python
# Display with Python + pyepics + matplotlib
import epics
import numpy as np
import matplotlib.pyplot as plt

# Acquire
epics.caput('mini:dot:cam1:ArrayCallbacks', 1)
epics.caput('mini:dot:image1:EnableCallbacks', 1)
epics.caput('mini:dot:cam1:ImageMode', 0)
epics.caput('mini:dot:cam1:AcquireTime', 0.1)
epics.caput('mini:dot:cam1:Acquire', 1, wait=True)

# Read image (16-bit waveform, 640x480 pixels)
data = epics.caget('mini:dot:image1:ArrayData')
sx = epics.caget('mini:dot:cam1:SizeX_RBV')
sy = epics.caget('mini:dot:cam1:SizeY_RBV')
img = np.array(data).reshape(sy, sx)

plt.imshow(img, origin='lower')
plt.colorbar(label='counts')
plt.title('MovingDot')
plt.show()
```

### Move the beam spot

The Gaussian spot center tracks the motor positions (pixel units):

```bash
# Move spot to the right
caput mini:dot:mtrx 200

# Move spot down
caput mini:dot:mtry -150

# Acquire and see the shifted spot
caput mini:dot:cam1:Acquire 1
```

### Continuous acquisition

```bash
caput mini:dot:cam1:ImageMode 2          # Continuous
caput mini:dot:cam1:AcquirePeriod 0.2    # 5 Hz
caput mini:dot:cam1:Acquire 1

# Monitor frame counter
camonitor mini:dot:cam1:ArrayCounter_RBV

# Stop
caput mini:dot:cam1:Acquire 0
```

### Point detector scan (motor sweep)

```bash
# Monitor the pinhole detector value while moving the motor
camonitor mini:ph:DetValue_RBV &
for pos in $(seq -20 1 20); do
  caput -w 1 mini:ph:mtr $pos
  sleep 0.2
done

# The detector value traces a Gaussian peak centered at 0
```

### Dark frame (shutter closed)

```bash
caput mini:dot:cam1:ShutterOpen 0        # Close shutter
caput mini:dot:cam1:Acquire 1            # Only Poisson background noise
caput mini:dot:cam1:ShutterOpen 1        # Re-open
```

## Configuration

All simulation parameters can be changed in `ioc/st.cmd` via `epicsEnvSet` before IOC startup.
Values must be set before the `miniBeamlineConfig()` call.

### Beam Current

| Variable | Default | Description |
|----------|---------|-------------|
| `BEAM_OFFSET` | 500.0 | DC offset (mA) |
| `BEAM_AMPLITUDE` | 25.0 | Oscillation amplitude (mA) |
| `BEAM_PERIOD` | 4.0 | Oscillation period (s) |
| `BEAM_UPDATE_MS` | 100 | Update interval (ms) |

### Motors

Motors are configured in `st.cmd` using `simMotorCreate` and `dbLoadRecords`:

```
# simMotorCreate(port, lowLimit, highLimit, [pollMs]), limits in steps
simMotorCreate("ph_mtr", -100000, 100000, 100)

# dbLoadRecords(template, macros)
#   VELO, ACCL, HLM, LLM, MRES, PREC have defaults in motor.template
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=mini:,M=ph:mtr,PORT=ph_mtr")
```

### MovingDot

| Variable | Default | Description |
|----------|---------|-------------|
| `DOT_SIZE_X` | 640 | Image width (px) |
| `DOT_SIZE_Y` | 480 | Image height (px) |
| `DOT_MAX_MEMORY` | 50000000 | NDArray pool max memory (bytes) |
| `DOT_SIGMA_X` | 50.0 | Gaussian spot X sigma (px) |
| `DOT_SIGMA_Y` | 25.0 | Gaussian spot Y sigma (px) |
| `DOT_BACKGROUND` | 1000.0 | Background noise (Poisson lambda) |
| `DOT_N_PER_I_PER_S` | 200.0 | Photons per mA per second |

### Optics Devices

Optics devices are configured in `st.cmd`:

```bash
# Kohzu DCM: 3 SimMotors + kohzuSeq.db + kohzuCtl state machine
simMotorCreate("dcm_theta", -10000, 90000, 100)
simMotorCreate("dcm_y", -250000, 250000, 100)
simMotorCreate("dcm_z", -250000, 250000, 100)
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=mini:,M=dcm:theta,PORT=dcm_theta,VELO=5,ACCL=0.2")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=mini:,M=dcm:y,PORT=dcm_y,VELO=10,ACCL=0.2,HLM=250,LLM=-250")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=mini:,M=dcm:z,PORT=dcm_z,VELO=50,ACCL=0.2,HLM=250,LLM=-250")
dbLoadRecords("$(OPTICS)/db/kohzuSeq.db", "P=mini:,M_THETA=dcm:theta,M_Y=dcm:y,M_Z=dcm:z,yOffHi=50,yOffLo=-50")
seqStart("kohzuCtl", "P=mini:,M_THETA=dcm:theta,M_Y=dcm:y,M_Z=dcm:z")

# HSC-1 slit: SimHsc port driver
simHscCreate("HSC1", 100)

# Quad BPM: SimQxbpm port driver (beam at center)
simQxbpmCreate("QXBPM1", 0.0, 0.0, 100)
```

Only the simulated `simHscCreate` / `simQxbpmCreate` ports exist as iocsh
commands.

### Example

```
# ioc/st.cmd — fast beam, small image for testing
epicsEnvSet("BEAM_PERIOD",    "1.0")
epicsEnvSet("BEAM_AMPLITUDE", "50.0")
epicsEnvSet("DOT_SIZE_X",     "128")
epicsEnvSet("DOT_SIZE_Y",     "96")
```

## Architecture

### IOC startup phases

The IOC follows the standard C EPICS startup sequence:

1. **Phase 1 (st.cmd):** A blocking thread executes the startup script. Commands like `miniBeamlineConfig()`, `simMotorCreate()`, and `dbLoadRecords()` create drivers and load record definitions.
2. **Phase 2 (iocInit):** The framework wires device support to records by matching each record's DTYP field to a registered factory, then calls `DeviceSupport::init()` and sets up I/O Intr scanning.
3. **Phase 3 (shell):** An interactive iocsh REPL for runtime inspection (`dbl`, `dbgf`, `dbpf`, etc.).

### Record, DeviceSupport, and Driver

The IOC uses a three-layer architecture. Each layer has a single responsibility and communicates only with its immediate neighbors:

```
Record  <-->  DeviceSupport  <-->  Driver
(data)        (translation)        (hardware)
```

**Record** — holds PV fields (VAL, RBV, DTYP, SCAN, ...) and runs the process cycle. Created by `dbLoadRecords()` from `.template` files. This is what Channel Access clients see and interact with.

**DeviceSupport** — translates between records and drivers. On `read()`, it fetches a value from the driver and writes it into the record. On `write()`, it reads the record's value and sends a command to the driver. Each DeviceSupport instance is bound to exactly one record during iocInit.

**Driver** — controls the actual hardware (or simulator). It knows nothing about EPICS records. It exposes a domain-specific interface (`AsynMotor::move_absolute()`, `PortDriver::write_int32()`, etc.).

| Layer | This IOC's instances | Trait |
|-------|---------------------|-------|
| Record | MotorRecord, AiRecord, AoRecord, ... | `Record` |
| DeviceSupport | `AsynDeviceSupport` (universal), `MotorDeviceSupport`, `BeamCurrentDeviceSupport` | `DeviceSupport` |
| Driver | `SimMotor`, beam current thread, `PointDetectorRuntime`, `MovingDotRuntime` | `AsynMotor`, `PortDriver`, ... |

Swapping the driver changes the hardware; swapping the device support changes how records map to the driver. The record layer stays the same either way.

### Universal asyn device support

Records with standard asyn DTYPs (`asynInt32`, `asynFloat64`, `asynOctet`, etc.) and `@asyn(PORT,ADDR,TIMEOUT)DRVINFO` links are handled by the universal asyn device support factory. During `init()`, `drv_user_create(drvInfo)` resolves the drvInfo string to a param index via `find_param()` — matching C EPICS asyn behavior exactly. No per-driver device support or param registry is needed.

### CP link separation (2-stage pattern)

Records that receive values from other PVs via CP links use a 2-stage pattern matching C ADCore's `NDOverlayN.template`:

```
                    CP link                  DB PP link
Motor RBV -------> MotorXPosLink -------> MotorXPos -------> Driver
                   (Soft Channel)          (asynFloat64)
```

**Stage 1 — Link receiver** (`MotorXPosLink`): A Soft Channel record with `OMSL "closed_loop"` and `DOL "...RBV CP"`. Processes via DB access only (no port I/O). Forwards the value to the asyn record via `OUT "...MotorXPos PP"`.

**Stage 2 — Asyn record** (`MotorXPos`): A standard `asynFloat64` record that writes to the driver port. Triggered by the PP link from the receiver, not directly by the CP link.

This separation prevents CP link storms — rapid motor position updates stay in the DB access layer and don't cascade through the asyn port actor.

### Phase bridge (BeamlineHolder)

Drivers are created during Phase 1 (st.cmd thread), but device support factories run during Phase 2 (async runtime thread). `BeamlineHolder` bridges this gap — the config command stores driver handles into it, and the factories read them back out. This is the Rust equivalent of the global variables that C EPICS IOCs use to pass driver handles from `xxxConfigure()` to device support `init()`.

### Template-based motors

Motors use the `simMotorCreate` + `dbLoadRecords("motor.template", ...)` pattern instead of hardcoded Rust. The `simMotorCreate` command creates a `SimMotor` driver and spawns its poll loop. The template creates a `MotorRecord` with a matching DTYP. During iocInit, `DeviceSupport::init()` injects the `SharedDeviceState` into the record via `as_any_mut()` downcast, completing the wiring.

## Build and Run

```bash
# Release build (optimized)
cargo build --release -p mini-beamline --features ioc

# Run
./target/release/mini-ioc examples/mini-beamline/ioc/st.cmd
```

The CA server port can be changed with the `EPICS_CA_SERVER_PORT` environment variable (default: 5064).

### Verify

```bash
# Move the DCM motors off 0 (kohzuCtl refuses a 0 readback), wait for its
# init to set Manual, then Auto mode (required — Manual mode ignores energy
# setpoints)
caput -w 10 mini:dcm:theta 10
caput -w 10 mini:dcm:y 10
caput -w 10 mini:dcm:z 50
sleep 5
caput mini:KohzuModeBO 1

# Set DCM energy and watch the theta motor move
caput mini:BraggEAO 8.0
camonitor mini:dcm:theta.RBV
caget mini:BraggThetaRdbkAO

# Monitor beam current
camonitor mini:current

# Move motor and check detector value
caput mini:ph:mtr 0
camonitor mini:ph:DetValue_RBV

# Move motor away from center — detector value decreases
caput mini:ph:mtr 20

# Acquire a MovingDot image
caput mini:dot:cam1:ArrayCallbacks 1
caput mini:dot:image1:EnableCallbacks 1
caput mini:dot:cam1:ImageMode 0        # Single
caput mini:dot:cam1:AcquireTime 0.1
caput mini:dot:cam1:Acquire 1
caget mini:dot:cam1:ArrayCounter_RBV
caget mini:dot:image1:ArrayData
```
