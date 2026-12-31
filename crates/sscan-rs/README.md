# sscan-rs

The synApps [sscan](https://github.com/epics-modules/sscan) module (R2-12) in
Rust: the `sscan` and `scanparm` records, `saveData`, which writes scans to MDA
files, the `scanProgress` program, and the module's databases.

## Usage

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
sscan-rs = "0.38"
```

```rust
use epics_base_rs::server::{ioc_app::IocApplication, records::scalcout::ScalcoutRecord};
use epics_ca_rs::server::run_ca_ioc_app;

#[epics_base_rs::epics_main]
async fn main() -> epics_base_rs::error::CaResult<()> {
    epics_base_rs::runtime::env::set_default_path("SSCAN", sscan_rs::SSCAN_DIR);
    let (sscan, sscan_factory) = sscan_rs::sscan_record_factory();
    let (scanparm, scanparm_factory) = sscan_rs::scanparm_record_factory();
    sscan_rs::scan_prog::scanProgressRegistrar(); // adds `seq scanProgress`
    run_ca_ioc_app(
        IocApplication::new()
            .register_record_type(sscan, sscan_factory)
            .register_record_type(scanparm, scanparm_factory)
            // standardScans.db holds scalcout records
            .register_record_type("scalcout", || Box::new(ScalcoutRecord::default()))
            .startup_script("st.cmd"),
    )
    .await
}
```

`st.cmd`:

```
dbLoadRecords("$(SSCAN)/db/standardScans.db", "P=BL1:,MAXPTS1=1000,MAXPTS2=1000,MAXPTS3=1000,MAXPTS4=1000,MAXPTSH=1000")
dbLoadRecords("$(SSCAN)/db/saveData.db", "P=BL1:")
dbLoadRecords("$(SSCAN)/db/scanProgress.db", "P=BL1:scanProgress:")
iocInit
saveData_Init("saveData.req", "P=BL1:")
seq scanProgress, "S=BL1:,P=BL1:scanProgress:"
```

`saveData.req` names the scan records to save and the PVs to save with them;
start from the
[upstream file](https://github.com/epics-modules/sscan/blob/R2-12/docs/saveData.req)
and take out the PVs that your IOC does not have. The files go into the folder
that `BL1:saveData_fileSystem` names.

## st.cmd commands

`sscan_record_factory()` and `scanparm_record_factory()` add them.

| Command | |
|---|---|
| `saveData_Init(file, macros)` | start saving, after `iocInit` |
| `saveData_Info` | settings and state |
| `saveData_PrintScanInfo(name)` | what is known of one scan record |
| `saveData_Priority(priority)` | priority of the saving thread |
| `saveData_SetCptWait_ms(ms)` | shortest time between two progress messages of a scan (100), for `saveData_MessagePolicy` 2 and 3 |
| `saveData_Version`, `saveData_CVS` | version |

Variables for `var`: `saveData_MessagePolicy` (progress messages while the queue is
full: 0 and 3 wait, 1 and 2 drop; 2 and 3 with the shortest time above),
`debug_saveData`, `debug_saveDataMsg`, `recDynLinkDebug`, `recDynLinkQsize`,
`scanparmRecordDebug`,
`sscanRecordDebug`, `sscanRecordViewPos`, `sscanRecordDontCheckLimits`,
`sscanRecordLookupTime`, `sscanRecordConnectWaitSeconds`.

## What to know

- `alignParms.db` also needs the `transform` record, registered as `scalcout` is
  above.
- Not in this crate: the display screens, `sscan.iocsh` and the programs that
  read MDA files.

## Links

[docs.rs](https://docs.rs/sscan-rs). License: the synApps software license,
[LICENSE](LICENSE).
