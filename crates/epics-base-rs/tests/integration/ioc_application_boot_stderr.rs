//! `IocApplication::run`'s boot console against
//! `$EPICS_BASE/bin/linux-x86_64/softIoc -d x.db` on one `ai`, whose
//! stderr is `Starting iocInit` then `iocRun: All initialization complete`.
//!
//! Unix only: what is asserted is the process console.

#![cfg(unix)]

use epics_base_rs::server::ioc_app::IocApplication;
use epics_base_rs::server::records::ai::AiRecord;

#[epics_macros_rs::epics_test]
async fn boot_stderr_is_what_softioc_prints() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let err_sink = own_process::FdCapture::new(2);
    let ran = IocApplication::new()
        .port(0)
        .record("X", AiRecord::default())
        .run(|_| async { Ok(()) })
        .await;
    let stderr = err_sink.finish();
    ran.expect("the IOC booted");
    assert_eq!(
        own_process::without_exit_waits(&stderr),
        "Starting iocInit\niocRun: All initialization complete\n"
    );
}
