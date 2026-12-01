//! `spawn_blocking` from a thread with no runtime entered (a callback band,
//! the autosave task) runs on the seam's own `blockingRt`, never on a runtime
//! a program or an IOC run started: that runtime is dropped while such threads
//! go on, and tokio cancels every job still queued on it.

#![cfg(tokio_backend)]

use epics_base_rs::runtime::task::{
    CallbackPriority, block_on_sync, spawn_background, spawn_blocking,
};
use epics_base_rs::server::ioc_app::{IocApplication, RunOutcome};

fn thread_name() -> String {
    std::thread::current().name().unwrap_or("").to_owned()
}

/// The name of the thread a band's `spawn_blocking` ran on.
async fn blocking_thread_from_a_band() -> String {
    spawn_background(CallbackPriority::Medium, async {
        spawn_blocking(thread_name).await.unwrap()
    })
    .await
    .unwrap()
}

mod program {
    #[epics_base_rs::epics_main]
    pub async fn main() {
        assert_eq!(super::blocking_thread_from_a_band().await, "blockingRt");
    }
}

#[test]
fn an_epics_main_programs_band_blocks_on_the_seams_own_runtime() {
    program::main();
}

#[test]
fn a_dropped_iocs_runtime_takes_no_later_job_with_it() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .thread_name("iocRt")
        .enable_all()
        .build()
        .unwrap();
    let outcome = runtime
        .block_on(IocApplication::new().run_outcome(|_config| async move {
            assert_eq!(blocking_thread_from_a_band().await, "blockingRt");
            Ok(())
        }))
        .unwrap();
    assert_eq!(outcome, RunOutcome::Served);
    drop(runtime);
    let after = block_on_sync(spawn_blocking(thread_name)).unwrap();
    assert_eq!(after.expect("the job ran"), "blockingRt");
}
