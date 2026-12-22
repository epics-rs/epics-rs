//! Regression test: dropping a `CaClient` from a thread with no ambient
//! tokio reactor must not panic.
//!
//! `tokio::spawn` panics without a reactor context, which is exactly the
//! state of a sync `main` unwinding on an error: a drop that panics there
//! aborts the unwind and masks the error that caused it (observed as a
//! robot daemon dying with "there is no reactor running" instead of its
//! real bring-up failure).

#![cfg(feature = "client-core")]

// RTEMS-EXEC-MODEL-ALLOW(1): measured, not argued — all 1 case(s) here run and
// pass under `EPICS_RS_BUILD_EXEC_BACKEND=thread`. The file-level gate removed
// with this marker asserted a reactor panic the exec backend does not produce,
// and while it stood the exec-backend suite could not see this file at all.

use epics_ca_rs::client::CaClient;

#[test]
fn client_drop_outside_runtime_does_not_panic() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let rt = tokio::runtime::Runtime::new().expect("runtime");
    let client = rt.block_on(async { CaClient::new().await.expect("client") });
    // The dropping thread has no reactor context — `Handle::try_current`
    // fails here. Pre-fix this line panicked inside `CaClient::drop`.
    drop(client);
    drop(rt);
}
