//! A PV that takes another type while pvxmonitor creates its channel or opens
//! its monitor: pvxmonitor prints values of the new type only, and no error.
//! A refused INIT is final for it (`clientmon.cpp:628-630,667-675`), so the
//! server leaves that INIT to the DESTROY_CHANNEL, after which pvxs connects
//! again.

#![cfg(tokio_backend)]

use super::interop_helpers::{
    DropChild, PVXMONITOR, PvxsLogs, pvxs_command, require_pvxs, rerun_pvxs,
};
use crate::a_channel_speaks_the_type_it_attached_to::{Changing, During, How, NEW, PV};

use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_pva_rs::server_native::PvaServer;
use fact_budget::FACT_BUDGET;

use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// What pvxmonitor prints until it shows [`NEW`]: stdout, stderr.
fn monitored(pvxmonitor: &Path, dir: &Path, during: During, how: How) -> (String, String) {
    let logs = PvxsLogs::in_dir(dir, &format!("{during:?}-{how:?}"));
    let read = |path: &Path| std::fs::read_to_string(path).unwrap_or_default();
    rerun_pvxs(
        || {
            let server = PvaServer::isolated(Arc::new(Changing::new(during, how))).expect("server");
            let child = pvxs_command(Path::new("stdbuf"))
                .arg("-oL")
                .arg(pvxmonitor)
                .args(["-F", "delta", PV])
                .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
                .env("EPICS_PVA_ADDR_LIST", "")
                .env(
                    "EPICS_PVA_NAME_SERVERS",
                    format!("127.0.0.1:{}", server.tcp_addr().port()),
                )
                .stdout(File::create(&logs.out).expect("stdout log"))
                .stderr(File::create(&logs.err).expect("stderr log"))
                .spawn()
                .expect("spawn pvxmonitor");
            let _monitor = DropChild {
                child,
                ports: Vec::new(),
            };
            let deadline = deadline_from_now(FACT_BUDGET);
            while !read(&logs.out).contains(NEW) && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(20));
            }
            (read(&logs.out), read(&logs.err))
        },
        |(_, err)| err.clone(),
    )
}

async fn pvxmonitor_shows_only_the_new_type(during: During) {
    let pvxmonitor = require_pvxs(PVXMONITOR);
    let dir = tempfile::tempdir().expect("tempdir");
    for how in [How::Reopened, How::Replaced] {
        let (out, err) =
            tokio::task::block_in_place(|| monitored(&pvxmonitor, dir.path(), during, how));
        let values: Vec<&str> = out
            .lines()
            .map(str::trim)
            .filter(|l| l.starts_with("value "))
            .collect();
        assert_eq!(
            values,
            [format!("value string = \"{NEW}\"")],
            "{how:?}\n{out}\n{err}"
        );
        assert!(!err.contains("rror"), "{how:?}\n{out}\n{err}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxmonitor_follows_a_type_changed_during_the_create() {
    pvxmonitor_shows_only_the_new_type(During::Create).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxmonitor_follows_a_type_changed_before_its_open() {
    pvxmonitor_shows_only_the_new_type(During::BeforeOpen).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_pvxmonitor_follows_a_type_changed_around_its_open() {
    pvxmonitor_shows_only_the_new_type(During::AroundOpen).await;
}
