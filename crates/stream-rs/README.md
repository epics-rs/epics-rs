# epics-stream-rs

Rust port of PSI [StreamDevice](https://github.com/paulscherrerinstitute/StreamDevice)
2.8.26. An IOC built on it loads the same `.proto` files and `DTYP "stream"`
records as a C StreamDevice IOC. The library name is `stream_rs`.

## Use

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
epics-stream-rs = "0.38"
```

```rust
use epics_base_rs::error::CaResult;
use epics_base_rs::server::ioc_app::IocApplication;

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    let app = stream_rs::dev::register_app(IocApplication::new());
    epics_ca_rs::server::run_ca_ioc_app(app.startup_script("st.cmd")).await
}
```

`register_app` also brings asyn device support and its port commands.

```
epicsEnvSet("STREAM_PROTOCOL_PATH", "db")
drvAsynIPPortConfigure("L0", "10.6.28.17:23", 0, 0, 0)
dbLoadRecords("db/xxCapaNCDT6200.template", "dev=MMS:S27:MMD1,Link=L0")
```

```
record(mbbi, "$(dev):sampleTimeM") {
  field(DTYP, "stream")
  field(INP, "@capaNCDT6200.proto querySampleTime($(dev)) $(Link) 0")
}
```

## What is there

| | |
|---|---|
| Record types | ai, ao, bi, bo, mbbi, mbbo, mbbiDirect, mbboDirect, longin, longout, int64in, int64out, stringin, stringout, lsi, lso, waveform, aai, aao, calcout, scalcout |
| Commands | `streamReload [record]`, `streamReportRecord [record]`, `streamSetLogfile [file]`, `streamReinit port [addr]` |
| For `SNAM` of sub and aSub | `streamReload`, `streamReloadSub` |
| Environment | `STREAM_PROTOCOL_PATH`: directories of the `.proto` files, separated by `:` or `;` |

There are no feature flags. `%/regexp/` needs no C library.

## Differences from C

- The iocsh variables `streamDebug`, `streamError` and `streamMsgTimeStamped`
  do not exist; `var streamDebug 1` is refused.
- The bytes 0x01, 0x02 and 0x1b in a `Separator`, such as `STX`, stand for
  themselves. Write `\_` for blanks and `\?` for any byte.
- `@init` runs after every reconnect, also for `I/O Intr` records.
- A processed or scanned record on a UDP server port goes TIMEOUT when nothing
  comes within `ReplyTimeout`. Use `SCAN "I/O Intr"` on a port that only listens.

## Links

[API documentation](https://docs.rs/epics-stream-rs),
[protocol file reference](https://paulscherrerinstitute.github.io/StreamDevice/).
License: LGPL-3.0-or-later, as StreamDevice.
