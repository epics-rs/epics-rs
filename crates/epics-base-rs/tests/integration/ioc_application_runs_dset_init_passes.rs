//! `IocApplication`'s `iocBuild` runs every dset's `init(0)` and `init(1)`,
//! used or not, as C `initDevSup` and `finishDevSup` do
//! (`iocInit.c:441-480`).

use crate::dset_init_pass_probe as probe;

use epics_base_rs::server::ioc_app::{IocApplication, IocInitDecision};

#[test]
fn unused_dsets_init_in_record_type_order() {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    epics_base_rs::runtime::task::test_block_on(async {
        probe::register();
        IocApplication::new()
            .port(0)
            .before_ioc_init(|| IocInitDecision::run(false))
            .run(|_config| async { Ok(()) })
            .await
            .unwrap();
        probe::assert_logged(true);
    });
}
