//! `IocBuilder::build_served` starts the `dbCaLink` worker before any
//! `init_record`, as `iocBuild`'s `dbCaLinkInit` precedes `initDatabase`.

use crate::ca_link_init_precedes_init_record_probe as probe;

#[epics_macros_rs::epics_test]
async fn build_served_starts_the_worker_before_init_record() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let _ = probe::builder().build_served().await.unwrap();
    assert_eq!(*probe::SEEN.lock().unwrap(), [true]);
}
