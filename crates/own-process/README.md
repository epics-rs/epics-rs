# own-process

Test-only. `rerun_with_env`, the way a test whose subject reads the process
environment gets that environment: at the spawn of a process of its own, never
from `std::env::set_var`. It ports no C module.

Never published (`publish = false`). Every crate with a test takes it as a
`path`-only dev-dependency, which `cargo package` drops from the uploaded
manifest. No feature flags; on unix it depends on `libc` and
`tempfile` for the fd guards.

## Why

C reads `EPICS_CAS_*` once per IOC process (`rsrv/caservertask.c:491-535`). A
test that sets one with `set_var` changes it for every later test in its
process, and `cargo test` runs a whole binary in one process: a subscription
cap one test set was still in force for the next test in name order. A restore
guard does not close it, since parallel tests read the one environment while
it is set.

## Every lib, bin and test target's tests start on loopback

The root source of every lib, bin and test target with a test, as `cargo
metadata` lists them, carries this hook, and
`every_target_with_a_test_installs_the_loopback_env_in_its_root` fails on one
without it:

```rust
#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
```

Before `main`, `install_loopback_env` replaces the shell's `EPICS_*` variables
with `LOOPBACK`, except the paths and build settings in `KEPT`. A program a
test starts inherits the result and keeps what the test set on it.

Doctests have no hook: rustdoc builds them without `cfg(test)`. Those that run
use no network; `cargo test --doc --workspace --all-features` under a hook on
`bind`, `connect` and `sendto` saw no call off loopback.

## Use

```rust
#[test]
fn the_channel_limit_names_the_record() {
    if own_process::rerun_with_env(&[("EPICS_CAS_MAX_CHANNELS", "1")]) {
        return;
    }
    // runs in a child of the test binary started for this one test,
    // with EPICS_CAS_MAX_CHANNELS=1 in its environment
}
```

The call goes first, on the test's own thread (an async test's first line):
libtest names that thread after the test, and the child is filtered by that
name with `--exact`, and runs with `--nocapture`, since the parent holds its
streams. A value of `None` removes the variable from the child. The
parent panics with the child's output when the child fails or runs no test.

A value only the child can know, such as the address of a socket it bound at
port 0, the child sets with `unsafe { set_in_own_process(key, value) }` before
its subject starts. It panics in any process that is not the child started for
the calling test, so the variable cannot outlive that test.

A helper that changes or counts what every test of a process shares, such as
its fds 1 and 2, calls `assert_alone("what")`, which panics in any process
`rerun_with_env` did not start.

## Fd 1 and fd 2

A test that reads what its subject prints redirects a descriptor of the
process, which in a shared process takes every other test's output and
libtest's report. On unix, `FdRedirect::new(fd, target)` points `fd` at a file,
a pipe's write end or a pty, and `FdCapture::new(fd)` at a temp file; each puts
`fd` back when it drops, a panic included, and keeps the old descriptor in a
close-on-exec duplicate. Both panic outside the child, so they go after
`rerun_with_env`:

```rust
#[test]
fn dbl_prints_every_record() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let stdout = own_process::FdCapture::new(1);
    // the subject prints
    let out = stdout.finish(); // fd 1 is back
}
```

The child runs with `--nocapture`, so `print!` and `eprint!` reach fds 1 and 2;
the parent pipes both and shows them when the child fails.

## Testing

```bash
cargo nextest run -p own-process
cargo test -p own-process
```

## License

[EPICS Open License](LICENSE)
