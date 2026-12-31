# own-process

Test-only, not published: runs a test in a process of its own, for code that
reads the environment or a test that redirects stdout or stderr.

```rust
#[test]
fn takes_the_port_from_the_environment() {
    if own_process::rerun_with_env(&[("EPICS_CA_SERVER_PORT", Some("15064"))]) {
        return;
    }
    assert_eq!(std::env::var("EPICS_CA_SERVER_PORT").unwrap(), "15064");
}
```

It is the first line of the test; `None` as the value removes the variable. The
shell's other `EPICS_*` variables are replaced by ones that keep to loopback;
those that name reference trees stay.

Every target with tests installs that loopback environment in its root file:

```rust
#[cfg(test)]
#[ctor::ctor(unsafe)]
fn loopback_env() {
    unsafe { own_process::install_loopback_env() }
}
```

`rerun_on_loopback`, `rerun_in_temp_dir` and `rerun_holding` are other forms of
the rerun; `FdRedirect` and `FdCapture` (Unix) take over fd 1 or 2.
