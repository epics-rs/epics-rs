# caputlog-rs

A port of EPICS [caPutLog](https://github.com/epics-modules/caPutLog) R4.2: an
IOC sends each put that an access security rule marks with `TRAPWRITE`, with
the old and the new value, to log servers.

## Use

```toml
[dependencies]
caputlog-rs = "0.38"
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
```

```rust
use epics_base_rs::error::CaResult;
use epics_base_rs::server::ioc_app::IocApplication;
use epics_ca_rs::server::run_ca_ioc_app;

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    caputlog_rs::register_caputlog_dbd();
    run_ca_ioc_app(IocApplication::new().startup_script("st.cmd")).await
}
```

```
# st.cmd
asSetFilename("access.acf")
dbLoadRecords("my.db")
iocInit
caPutLogInit("loghost:7011", 0)
```

```
# access.acf
ASG(DEFAULT) { RULE(1, READ) RULE(1, WRITE, TRAPWRITE) }
```

For JSON objects instead of text lines call `register_caputjsonlog_dbd()`. An
IOC has one of the two; the second call is skipped with a warning.

## Commands

| Text | JSON | |
|---|---|---|
| `caPutLogInit addresses, config, burstTimeout` | `caPutJsonLogInit` | start, after `iocInit` |
| `caPutLogReconf config, burstTimeout` | `caPutJsonLogReconf` | change the settings |
| `caPutLogShow level` | `caPutJsonLogShow` | show the state |
| `caPutLogSetBurstTimeout seconds` | `caPutJsonLogSetBurstTimeout` | default 5 |
| `caPutLogSetTimeFmt format` | | `strftime` format, default `%d-%b-%y %H:%M:%S` |
| | `caPutJsonLogAddMetadata property, value` | add a property to each object |

Addresses are `host[:port]`, separated by spaces; the default port is 7011.

A text line is `<time> <client host> <user> <PV> new=<value> old=<value>`, for a
burst with ` min=<value> max=<value>`.

| `config` | logs |
|---|---|
| -1 | nothing |
| 0 | puts that change the value; a burst of puts to one PV gives one line |
| 1 | also puts that do not change the value; a burst gives one line |
| 2 | every put, one line each |

## Environment variables

| Text | JSON | |
|---|---|---|
| `EPICS_CA_PUT_LOG_ADDR` | `EPICS_CA_JSON_PUT_LOG_ADDR` | addresses, when the command names none |
| `EPICS_AS_PUT_LOG_PV` | `EPICS_AS_PUT_JSON_LOG_PV` | a record of the IOC that also gets each line |

[API](https://docs.rs/caputlog-rs)
