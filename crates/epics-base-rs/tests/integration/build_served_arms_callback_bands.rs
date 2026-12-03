//! `IocBuilder::build_served` arms the callback bands, as `iocBuild`'s
//! `callbackInit` does.

use crate::build_arms_callback_bands_probe as probe;

use epics_base_rs::runtime::background::CallbackError;
use epics_base_rs::server::ioc_builder::IocBuilder;

#[epics_macros_rs::epics_test]
async fn build_served_arms_the_callback_bands() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    assert_eq!(probe::request(), Err(CallbackError::NotInit));
    let _ = IocBuilder::new().build_served().await.unwrap();
    assert_eq!(probe::request(), Ok(()));
}
