# epics-rs

[EPICS](https://epics-controls.org/) in Rust: IOCs, Channel Access and
pvAccess clients and servers, gateways, and ports of asyn, motor, areaDetector
and other synApps modules. It does not link against the C libraries. `.db`,
`.substitutions`, `st.cmd`, access security and autosave files are used as they
are, and C clients and servers work with it over the network. How it differs
from C: [`docs/differences.md`](docs/differences.md).

It runs on Linux, macOS and Windows (x86_64 and arm64) and on RTEMS 6 and 7.

## Command-line programs

```bash
cargo install epics-ca-rs epics-pva-rs

softioc-rs --pv TEMP:double:25.0          # a soft IOC with one PV
softioc-rs -m "P=TEST:" -d my.db          # or with a database; -m comes first
caget-rs TEMP                             # in a second terminal
```

| Crate | Main programs |
|-------|----------|
| `epics-ca-rs` | `softioc-rs`, `caget-rs`, `caput-rs`, `camonitor-rs`, `cainfo-rs`, `ca-repeater-rs` |
| `epics-pva-rs` | `pvget-rs`, `pvput-rs`, `pvmonitor-rs`, `pvinfo-rs`, `pvcall-rs`, `pvlist-rs` |
| `epics-bridge-rs` | `qsrv-rs` (soft IOC over pvAccess), `ca-gateway-rs`; with `--features pva-gateway-bin` `pva-gateway-rs`, with `--features dual-gateway-bin` `dual-gateway-rs` |
| `epics-tools-rs` | `procserv-rs` |
| `epics-seq-rs` | `snc-rs`, with `--features snc` |

`softioc-rs` serves Channel Access only.

## Writing a client

`epics-rs = "0.38"` in `Cargo.toml`, and:

```rust
use epics_rs::ca::client::CaClient;

#[epics_rs::base::epics_main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let client = CaClient::new().await?;
    let (_type, value) = client.caget("TEMP").await?;
    println!("{value:?}");
    client.caput("TEMP", "42.0").await?;
    client.camonitor("TEMP", |update| println!("{update:?}")).await?;
    Ok(())
}
```

For pvAccess use `epics_rs::pva::client::PvaClient` (feature `pva`). Both read
the usual variables, such as `EPICS_CA_ADDR_LIST` and `EPICS_PVA_ADDR_LIST`.

## Writing an IOC

`epics-rs = { version = "0.38", features = ["bridge"] }` in `Cargo.toml`, and:

```rust
use epics_rs::base::error::CaResult;
use epics_rs::base::server::ioc_app::IocApplication;
use epics_rs::bridge::qsrv::run_ca_pva_qsrv_ioc_app;

// Serves the records of st.cmd over Channel Access and pvAccess.
#[epics_rs::base::epics_main]
async fn main() -> CaResult<()> {
    run_ca_pva_qsrv_ioc_app(IocApplication::new().startup_script("st.cmd")).await
}
```

Device support, drivers and iocsh commands are added on `IocApplication`;
[`examples/scope-ioc`](examples/scope-ioc) shows a small driver. From a clone,
`./scripts/run-ioc.sh scope-ioc` runs it and `./scripts/run-ioc.sh --list` names
the others it runs. [`qsrv-ioc`](examples/qsrv-ioc) (group PVs),
[`regression-ioc`](examples/regression-ioc) and [`rt-probe`](examples/rt-probe)
(real-time measurements) start as their READMEs say. PyDM screens are in
[`opi/`](opi), `crates/*/opi` and `examples/*/opi`.

## Crates

`epics-rs` re-exports the crates that have a feature here; `full` selects all
of them. The others are used directly.

| Crate | Feature | Contents |
|-------|---------|----------|
| [`epics-base-rs`](crates/epics-base-rs) | always | Records, database, links, iocsh, access security, calc, autosave, busy |
| [`epics-ca-rs`](crates/epics-ca-rs) | `ca` (default) | Channel Access client and server |
| [`epics-pva-rs`](crates/epics-pva-rs) | `pva` | pvAccess client and server |
| [`epics-bridge-rs`](crates/epics-bridge-rs) | `bridge` | QSRV with group PVs, pvAccess links, CA and PVA gateways |
| [`asyn-rs`](crates/asyn-rs) | `asyn` | asyn port drivers and device support |
| [`motor-rs`](crates/motor-rs) | `motor` | Motor record, simulated motor |
| [`ad-core-rs`](crates/ad-core-rs), [`ad-plugins-rs`](crates/ad-plugins-rs) | `ad` | areaDetector; `ioc` adds its iocsh commands |
| [`std-rs`](crates/std-rs) | `std` | epid, throttle and timestamp records |
| [`scaler-rs`](crates/scaler-rs) | `scaler` | Scaler record |
| [`optics-rs`](crates/optics-rs) | `optics` | Table record, monochromators, slits, filters |
| [`mca-rs`](crates/mca-rs) | `mca` | mca record |
| [`caputlog-rs`](crates/caputlog-rs) | `caputlog` | caPutLog |
| [`sscan-rs`](crates/sscan-rs) | – | sscan and scanparm records, saveData |
| [`epics-stream-rs`](crates/stream-rs) | – | StreamDevice |
| [`epics-seq-rs`](crates/epics-seq-rs) | – | Sequencer; compiles `.st` programs to Rust at build time |
| [`mqtt-rs`](crates/mqtt-rs) | – | MQTT topics as records |
| [`epics-modbus-rs`](crates/modbus-rs) | – | Modbus TCP, RTU and ASCII |
| [`epics-tools-rs`](crates/epics-tools-rs) | – | procServ |
| [`epics-libcom-rs`](crates/epics-libcom-rs), [`epics-macros-rs`](crates/epics-macros-rs), [`epics-rtems-boot`](crates/epics-rtems-boot) | – | Runtime and sockets, macros, RTEMS boot code; used by the crates above |

API documentation: [docs.rs/epics-rs](https://docs.rs/epics-rs).

## Building from source

```bash
cargo build --release --workspace
```

`rustup` installs the toolchain named in
[`rust-toolchain.toml`](rust-toolchain.toml). A C compiler is needed too.

- **Real-time Linux**: the same build. Threads take `SCHED_FIFO` priorities if
  the process may (rtprio limit or `CAP_SYS_NICE`);
  `EPICS_ALLOW_POSIX_THREAD_PRIORITY_SCHEDULING=NO` turns this off.
- **RTEMS** (`armv7-rtems-eabihf`): needs a nightly toolchain and a BSP built by
  `scripts/rtems-bsp.sh`; see
  [`crates/epics-rtems-boot`](crates/epics-rtems-boot).
- **PGO builds** and the other scripts: [`scripts/README.md`](scripts/README.md).

## Testing

With [cargo-nextest](https://nexte.st) installed:

```bash
cargo nextest run --profile ci --workspace --exclude epics-oracle-rs
```

Without `--profile ci`, tests that compare with the C modules run too. They
look for built checkouts in `EPICS_BASE`, `EPICS_MODULES` and `PVXS_HOME` or
beside this repository, and fail without them.

[`epics-oracle-rs`](crates/epics-oracle-rs) compares an IOC with a built C
`softIoc`. Run it before you send a change to record, CA or PVA behaviour.
See [`CONTRIBUTING.md`](CONTRIBUTING.md) and [`CHANGELOG.md`](CHANGELOG.md).

## Related projects

- [epics-rs-iocs](https://github.com/epics-rs/epics-rs-iocs): IOCs and drivers for devices
- [repics](https://github.com/epics-rs/repics): Python binding, `pip install repics`
- [ophyd-epicsrs](https://github.com/physwkim/ophyd-epicsrs): backend for ophyd and ophyd-async
- [bsrs](https://github.com/physwkim/bsrs): bluesky RunEngine in Rust
- [archiver-rs](https://github.com/physwkim/archiver-rs): Channel Access archiver
- [rsplot](https://github.com/physwkim/rsplot): scientific plots for egui
- [tomoxide](https://github.com/physwkim/tomoxide): tomographic reconstruction

## Development Note

AI-assisted tools were used in parts of this project.
All changes are reviewed and tested by human maintainers.
Final responsibility for correctness of the port remains with the maintainers.

## License

[EPICS Open License](LICENSE), except:

- `epics-seq-rs`, and `seq-validate` (test-only, not published): the
  [EPICS Sequencer license](crates/epics-seq-rs/LICENSE)
- `sscan-rs`: the [synApps license](crates/sscan-rs/LICENSE)
- `epics-stream-rs`: LGPL-3.0-or-later
- `stream-pcre-sys`: BSD-3-Clause

Bundled and ported upstream material:
[`THIRD_PARTY_LICENSES`](THIRD_PARTY_LICENSES).
