# Unsafe Code Audit

A complete inventory of every `unsafe` block / impl in the EPICS Rust
crates this repository ships, with the invariants each one relies on
and how those invariants are upheld. Audited 2026-04-28.

## Scope

`epics-ca-rs` and `epics-base-rs`. Other crates in the workspace
(`epics-pva-rs`, `epics-bridge-rs`, `optics-rs`, etc.) inherit safety
from these and from third-party `unsafe` in `tokio` / `rustls` /
`hickory` / `socket2`, which we trust transitively.

`grep -rn 'unsafe ' crates/{epics-ca-rs,epics-base-rs}/src/` returns
~23 hits at audit time. They cluster into three categories described
below.

## Category 1 — `std::env::set_var` / `remove_var` (Rust 2024 edition)

Rust 2024 marked these `unsafe` because POSIX `setenv` is not safe to
call from one thread while another reads `getenv`. The race is real
but we side-step it by only calling these helpers from one of two
contexts:

- **IOC startup**, before any worker thread exists. Setting defaults
  via `runtime::env::set_default` happens on the main thread before
  `tokio::main` starts the runtime.
- **The IOC shell** (`epicsEnvSet`, `iocsh::commands::cmd_epics_env_set`),
  which is a single reader-writer thread interacting with the user.

Every call site:

| Site | What | Context |
|------|------|---------|
| `epics-libcom-rs/src/runtime/env.rs::set_default` | startup default helper | Single-thread startup |
| `epics-libcom-rs/src/runtime/net.rs::tests` | port tests | `#[cfg(test)]` only |
| `epics-libcom-rs/src/runtime/env.rs::tests` | env unit tests | `#[cfg(test)]` only |
| `epics-libcom-rs/src/runtime/env.rs::set` | `epicsEnvSet`, called from `cmd_epics_env_set` | Single shell thread |

The runtime lives in `epics-libcom-rs` and is re-exported as
`epics_base_rs::runtime`. The registry tests no longer set the
environment.

Tests that mutate the environment are `#[serial(epics_env)]`, so the
unsafety doesn't materialize. Production uses are documented and fenced to startup /
shell.

The risk we accept: a future contributor adding a `set_var` call
inside an async task. Mitigation: all production set sites go through
`runtime::env::set_default`, which has a SAFETY comment explaining the
"call before threads spawn" requirement. CI reviewers must reject any
new direct `std::env::set_var` calls in non-test code.

## Category 2 — Raw FD borrow for socket-option tweaks

`epics-ca-rs` no longer borrows a raw fd for socket options in
production: those sites take `socket2::SockRef::from(&socket)` through
`AsFd`, which is safe. The remaining `BorrowedFd::borrow_raw` calls
are `epics-libcom-rs/src/runtime/socket.rs::sys::OwnedFd::as_fd`
(the fd stays open until the `OwnedFd` drops, which the borrow cannot
outlive) and the Linux test helper
`client/transport.rs::circuit_keepalive_tests::keepalive_of`, which
issues only getsockname/getpeername/getsockopt on fds it finds in
`/proc/self/fd`. The unsafety is that the borrowed fd must not outlive
the owning socket; neither site stores or returns the borrow.

## Category 3 — `unsafe impl Send` + raw pointer Drop guard in record processing

Gone. `ProcessGuard` lived in
`epics-base-rs/src/server/record/record_instance.rs` and was deleted
with `RecordInstance::process_local` (5b36da4b79); no raw-pointer
guard remains in record processing.

## Out-of-scope third-party `unsafe`

These crates contain `unsafe` we trust without re-auditing:

- `tokio`, `tokio-rustls`, `rustls`, `socket2` — heavily used,
  audited by their maintainers, in lockstep with the Rust async
  ecosystem
- `hickory-resolver` / `hickory-client` — DNS plumbing
- `mdns-sd` — discovery primitives
- `ed25519-dalek` — Ed25519 crypto for cap_tokens / signed beacons
- `ring` (transitive via `rustls`) — cryptographic primitives

If a CVE lands against any of these we treat it like any other dep
upgrade. Cargo `audit` (run in CI) flags advisories.

## Maintenance

When adding new `unsafe`:

1. Add a `// SAFETY: …` comment at the call site explaining what
   invariants make the operation sound.
2. Update the "Category" table above so this file remains a complete
   inventory.
3. Ask whether the unsafety can be avoided. If a safe equivalent
   exists (e.g. `std::os::fd::AsFd` instead of a raw fd dance), use
   it.
