# epics-seq-rs

Rust port of the EPICS sequencer R2-2-9. The SNL compiler turns a `.st`
program into Rust when the crate is built, and the run-time runs it in the
IOC.

## Use

```toml
[dependencies]
epics-base-rs = "0.38"
epics-ca-rs = "0.38"
epics-seq-rs = "0.38"

[build-dependencies]
epics-seq-rs = { version = "0.38", default-features = false, features = ["snc"] }
```

`src/snl/blink.st`:

```c
program blink("P=xxx:")

int led;
assign led to "{P}led";

%%static double period(void) { return 0.5; }

ss toggle {
    state off {
        when (delay(period())) { led = 1; pvPut(led); } state on
    }
    state on {
        when (delay(period())) { led = 0; pvPut(led); } state off
    }
}
```

`build.rs` compiles every `.st` file of the directory. Headers a program
includes stand beside it.

```rust
fn main() {
    epics_seq_rs::snc::build::compile_dir("src/snl");
}
```

`src/main.rs`:

```rust
use epics_base_rs::error::CaResult;
use epics_base_rs::server::ioc_app::IocApplication;

pub mod blink {
    // One arm for each piece of escaped C, with its exact text.
    macro_rules! seqg_escaped {
        (r#"static double period(void) { return 0.5; }"#) => {};
    }

    fn period() -> f64 {
        0.5
    }

    epics_seq_rs::include_program!("blink");
}

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    blink::blinkRegistrar();
    let app = IocApplication::new().startup_script("st.cmd");
    epics_ca_rs::server::run_ca_ioc_app(app).await
}
```

`st.cmd`, after `iocInit`:

```
seq blink, "P=xxx:"
```

## Good to know

- Escaped C (`%{ }%`, `%%`) is not translated. The module that includes the
  program supplies it in Rust, as `period` above. A piece without an arm in
  `seqg_escaped!` fails the build. A program without escaped C needs no macro.
- `epics_seq_rs::c` has the C library functions; a module whose program calls
  them begins with `use epics_seq_rs::c::*;`.
- snc-rs names the line and stops at what it has no Rust form for, among them
  struct definitions, function pointers, casts between pointer types, and
  array and `string` parameters of a function.
- `snc::build::Build` takes a module's `USR_CPPFLAGS` and `USR_INCLUDES`, with
  `define` and `include`.
- The shell commands are `seq`, `seqShow`, `seqChanShow`, `seqQueueShow`,
  `seqStop` and `seqcar`. The registrar adds them.
- PVs that the IOC serves itself connect in the process, all others over
  Channel Access.

| Feature | |
|---|---|
| `runtime` (default) | the run-time |
| `snc` | the compiler, and the program `snc-rs <options> <infile>`, which takes C snc's options and a preprocessed file |

The [API documentation](https://docs.rs/epics-seq-rs) has the rules the
generated code follows. std-rs, optics-rs and sscan-rs carry programs built
this way.
