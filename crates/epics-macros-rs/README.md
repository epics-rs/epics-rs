# epics-macros-rs

The procedural macros of [epics-rs](https://github.com/epics-rs/epics-rs). Use
them through the crates that re-export them; a dependency on this crate is
needed only for the record macros.

| Macro | Use it as | For |
|-------|-----------|-----|
| `#[epics_main]` | `epics_base_rs::epics_main` | `async fn main`, in place of `#[tokio::main]`; takes `worker_threads = N`, the count while `TOKIO_WORKER_THREADS` is not set |
| `#[epics_test]` | `epics_base_rs::epics_test` | An async test, in place of `#[tokio::test]` |
| `#[derive(NTScalar)]`, `#[derive(NTTable)]` | `epics_pva_rs::nt::derive::…` | A struct as a pvAccess normative type |
| `#[pva_service]` | `epics_pva_rs::service::pva_service` | An `impl` block of async methods as pvAccess RPCs |
| `#[derive(EpicsRecord)]` | `epics_macros_rs::EpicsRecord` | The `Record` trait for a struct |
| `#[derive(RecordFields)]`, `#[record_impl]` | `epics_macros_rs::…` | The field access of a `Record` written by hand |

With `epics-rs` as the dependency, the paths start with `epics_rs::base` and
`epics_rs::pva`.

```rust
use epics_pva_rs::nt::{Alarm, TimeStamp, derive::NTScalar};

#[derive(NTScalar)]
struct MotorPos {
    value: f64,
    #[nt(meta)]
    alarm: Alarm,
    #[nt(meta)]
    timestamp: TimeStamp,
}
```

`EpicsRecord` works only for record types whose `.dbd` is in `epics-base-rs`.
Each member is the field of its name in upper case, and a member that the
`.dbd` does not have, or that has another type there, does not compile.

Its arguments go into `#[record(type = "seq", crate_path = "epics_base_rs", ...)]`.
docs.rs describes them, except these three:

| Argument | What it does |
|----------|--------------|
| `constant_init = "SELL:SELN,DOL0:DO0"` | When the record initializes, a constant in the link field `SELL` is loaded into `SELN`, one in `DOL0` into `DO0` |
| `metadata_override = some_fn` | `fn(&Self, &str) -> Option<FieldMetadataOverride>` gives the units, precision and limits of the named field; `None` keeps the usual ones |
| `link_metadata_field = some_fn` | `fn(&Self, &str) -> Option<String>` names the link field whose target gives the units, precision, display and alarm limits of the named field; `None` for no link |

Attributes of each macro: [docs.rs/epics-macros-rs](https://docs.rs/epics-macros-rs)
