# epics-libcom-rs

EPICS `libCom` for Rust: the layer below the record system of
[epics-rs](https://github.com/epics-rs/epics-rs). `epics-base-rs` re-exports
`runtime` and `net`, so depend on this crate only for a client or a tool
without a database.

```toml
[dependencies]
epics-libcom-rs = "0.38"
tokio = { version = "1", features = ["macros", "rt-multi-thread"] }
```

```rust
use epics_libcom_rs::runtime::{env, task};
use std::time::Duration;

#[tokio::main]
async fn main() {
    let addresses = env::get_lossy("EPICS_CA_ADDR_LIST");
    println!("{addresses:?}");
    let nap = task::sleep(Duration::from_secs(5));
    if task::timeout(Duration::from_secs(1), nap).await.is_err() {
        println!("timed out");
    }
}
```

| Module | Contents |
|--------|----------|
| `runtime` | Tasks, threads and their EPICS priorities, locks, time, errlog, environment, macro expansion |
| `net` | UDP per network interface, interface list, multicast |
| `shared_array` | Array payload shared without copying |
| `walltime` | Time stamp with nanoseconds |
| `cfmt` | Number formatting as C's `printf` |

The crate has no features. `EPICS_RS_BUILD_EXEC_BACKEND=thread`, set for the
build, runs tasks on OS threads instead of tokio; RTEMS always does, Windows
cannot. The parts of `net` that need `socket2` are not there on RTEMS.

API documentation: [docs.rs/epics-libcom-rs](https://docs.rs/epics-libcom-rs)
