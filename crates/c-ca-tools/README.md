# c-ca-tools

Test-only, not published: runs the `softIoc`, `caget` and `caput` of EPICS base
from a test. The three must be on `PATH`; a missing tool fails the test.

```rust
use c_ca_tools::{require_tool, run_caget, spawn_softioc};

#[test]
fn caget_reads_the_c_ioc() {
    require_tool("softIoc");
    require_tool("caget");
    let ioc = spawn_softioc(r#"record(ai, "T:AI") { field(VAL, "1.5") field(PINI, "YES") }"#);
    let out = run_caget(&ioc.ca_addr_list(), ioc.udp_port, "T:AI").expect("caget failed");
    assert!(out.ends_with("1.5"), "{out}");
}
```

The IOC serves on loopback and ends when `ioc` drops. `spawn_softioc_with_acf`
adds an access security file; the `_on` forms take a port that the caller holds.
Tests of this kind run with `cargo nextest run --profile interop`.
