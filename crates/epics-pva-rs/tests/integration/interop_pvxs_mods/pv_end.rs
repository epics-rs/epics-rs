//! A plain PV that is reopened as another type or removed and added again, and
//! a record that is deleted and loaded again, under a pvxmonitor, on every
//! server driver: pvxmonitor connects again and prints the new value, and no
//! error.

#![cfg(tokio_backend)]

use super::interop_helpers::{
    DropChild, PVXMONITOR, PvxsLogs, pvxs_command, require_pvxs, rerun_pvxs,
};
use crate::a_pv_s_end_ends_its_channels::{Driver, End, NEW, PV};

use epics_base_rs::server::database::PvDatabase;
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// What pvxmonitor prints of `end`: stdout, stderr.
fn monitored(pvxmonitor: &Path, dir: &Path, driver: Driver, end: End) -> (String, String) {
    let logs = PvxsLogs::in_dir(dir, &format!("{driver:?}-{end:?}"));
    let read = |path: &Path| std::fs::read_to_string(path).unwrap_or_default();
    let shown = |text: &str| {
        let deadline = deadline_from_now(FACT_BUDGET);
        while !read(&logs.out).contains(text) && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    let on = tokio::runtime::Handle::current();
    rerun_pvxs(
        || {
            let db = Arc::new(PvDatabase::new());
            on.block_on(end.first(&db));
            let server = driver.serve(&db);
            let child = pvxs_command(Path::new("stdbuf"))
                .arg("-oL")
                .arg(pvxmonitor)
                .args(["-F", "delta", PV])
                .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
                .env("EPICS_PVA_ADDR_LIST", "")
                .env("EPICS_PVA_NAME_SERVERS", server.addr.to_string())
                .stdout(File::create(&logs.out).expect("stdout log"))
                .stderr(File::create(&logs.err).expect("stderr log"))
                .spawn()
                .expect("spawn pvxmonitor");
            let _monitor = DropChild {
                child,
                ports: Vec::new(),
            };
            shown("value double = 1");
            on.block_on(async {
                end.end(&db).await;
                end.second(&db).await;
            });
            shown(&format!("\"{NEW}\""));
            (read(&logs.out), read(&logs.err))
        },
        |(_, err)| err.clone(),
    )
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxmonitor_follows_a_pv_past_its_end() {
    let pvxmonitor = require_pvxs(PVXMONITOR);
    let dir = tempfile::tempdir().expect("tempdir");
    for &driver in Driver::ALL {
        for end in [End::Reopened, End::Removed, End::Deleted] {
            let (out, err) =
                tokio::task::block_in_place(|| monitored(&pvxmonitor, dir.path(), driver, end));
            let values: Vec<&str> = out
                .lines()
                .map(str::trim)
                .filter(|l| l.starts_with("value "))
                .collect();
            assert_eq!(
                values,
                [
                    "value double = 1".to_string(),
                    format!("value string = \"{NEW}\"")
                ],
                "{driver:?} {end:?}\n{out}\n{err}"
            );
            assert!(!err.contains("rror"), "{driver:?} {end:?}\n{out}\n{err}");
        }
    }
}
