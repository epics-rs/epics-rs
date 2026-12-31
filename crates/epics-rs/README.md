# epics-rs

[EPICS](https://epics-controls.org/) in Rust: IOCs, Channel Access and
pvAccess, asyn, motor, areaDetector and other modules. This crate re-exports
the workspace's library crates, one feature for each.

```toml
[dependencies]
epics-rs = { version = "0.38", features = ["pva"] }
```

```rust
use epics_rs::ca::client::CaClient;
use epics_rs::pva::client::PvaClient;

#[epics_rs::base::epics_main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (_type, value) = CaClient::new().await?.caget("TEMP").await?;
    println!("Channel Access: {value:?}");
    let value = PvaClient::new()?.pvget("TEMP").await?;
    println!("pvAccess: {value}");
    Ok(())
}
```

| Feature | Module | Contents |
|---------|--------|----------|
| always | `base`, `calc`, `autosave`, `busy` | IOC, records, database, iocsh |
| `ca` (default) | `ca` | Channel Access client and server |
| `pva` | `pva` | pvAccess client and server |
| `bridge` | `bridge` | Records over pvAccess (QSRV), gateways; implies `pva` |
| `asyn` | `asyn` | asyn port drivers |
| `motor` | `motor` | Motor record; add `asyn` to write a driver |
| `ad` | `ad_core`, `ad_plugins` | areaDetector; add `asyn` to write a driver |
| `ioc` | | areaDetector iocsh commands; implies `ad` |
| `std` | `std_mod` | epid, throttle and timestamp records |
| `caputlog` | `caputlog` | caPutLog |
| `scaler` | `scaler` | Scaler record |
| `optics` | `optics` | Table record, monochromators, slits, filters |
| `mca` | `mca` | mca record |
| `full` | | All of these |

`sscan-rs`, `epics-stream-rs`, `epics-seq-rs`, `mqtt-rs` and `epics-modbus-rs`
are not re-exported; depend on them directly.

- API documentation: [docs.rs/epics-rs](https://docs.rs/epics-rs)
- Writing an IOC, programs, examples: the [main README](https://github.com/epics-rs/epics-rs)
