//! `$` on `VAL` or `BG` is a database link for `FTVL "STRING"` alone, and its
//! record then shares the mca's lock set. C cbMcaAmptek with the records
//! below, `dblsr "" 1`: `3 members`, `rb rd arr`.

// RTEMS-EXEC-MODEL-ALLOW(1): no CA server is built; the reactor is
// `#[tokio::test]`'s own, which the exec backend does not remove.

use std::collections::HashMap;

use epics_base_rs::server::ioc_builder::IocBuilder;

#[tokio::test]
async fn a_long_string_link_joins_by_the_loaded_ftvl() {
    for (ftvl, sets) in [("STRING", 1), ("CHAR", 3)] {
        let (name, factory) = mca_rs::mca_record_factory();
        let db = IocBuilder::new()
            .register_record_type(name, factory)
            .register_device_support("mca", &mca_rs::DEV_MCA_SOFT, || Box::new(mca_rs::SoftMca))
            .db_string(
                &format!(
                    r#"
record(mca, "arr") {{ field(DTYP, "Soft Channel") field(NMAX, "4") field(FTVL, "{ftvl}") }}
record(stringin, "rd") {{ field(INP, "arr.VAL$") }}
record(stringin, "rb") {{ field(INP, "arr.BG$") }}
"#
                ),
                &HashMap::new(),
            )
            .unwrap()
            .build()
            .await
            .unwrap()
            .0;
        assert_eq!(db.lock_set_report().active.len(), sets, "{ftvl}");
    }
}
