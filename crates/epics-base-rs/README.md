# epics-base-rs

The IOC core of [epics-rs](https://github.com/epics-rs/epics-rs): records,
database, links, scanning, `.db` loader, iocsh, access security, autosave and
the calc engines. It follows EPICS Base R7.0.10. Channel Access and pvAccess
are in `epics-ca-rs` and `epics-pva-rs`.

```toml
[dependencies]
epics-base-rs = "0.38"
```

```rust
use epics_base_rs::error::CaResult;
use epics_base_rs::server::database::db_access::DbChannel;
use epics_base_rs::server::ioc_builder::IocBuilder;
use epics_base_rs::server::records::ai::AiRecord;

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    let (db, _autosave) = IocBuilder::new()
        .record("TEMP", AiRecord::new(20.0))
        .build()
        .await?;

    let temp = DbChannel::new(&db, "TEMP");
    temp.put_f64_process(25.0).await?;
    println!("{}", temp.get_f64().await);
    Ok(())
}
```

`IocBuilder` builds a database in code; `server::ioc_app::IocApplication` runs
an IOC from an `st.cmd`.

## Record types

- The 34 record types of EPICS Base load by name.
- `acalcout`, `busy`, `scalcout`, `sseq`, `swait` and `transform` are in this
  crate too, but an IOC has to register the ones its `.db` files use:
  `.register_record_type("busy", || Box::new(BusyRecord::default()))`.
- A record type of your own implements `server::record::Record` and names its
  fields in `declared_fields`; [`std-rs`](../std-rs) has examples.

## Real-time deployment (Linux PREEMPT_RT)

| Variable | Effect |
|----------|--------|
| `EPICS_ALLOW_POSIX_THREAD_PRIORITY_SCHEDULING` | `YES` by default: IOC threads ask for `SCHED_FIFO`. Any other value turns it off |
| `EPICS_RS_BUILD_EXEC_BACKEND=thread` | Set for the build, not at run time: OS threads in place of the tokio runtime; not on Windows |

`SCHED_FIFO` needs an rtprio limit or `CAP_SYS_NICE`; without it the threads
keep the default scheduling and nothing is printed.

- API documentation: [docs.rs/epics-base-rs](https://docs.rs/epics-base-rs)
- Differences from C: [`docs/differences.md`](../../docs/differences.md)
