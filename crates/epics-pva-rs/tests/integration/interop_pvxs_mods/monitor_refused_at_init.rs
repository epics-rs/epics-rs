//! A monitor its source refuses reaches pvxmonitor as the INIT reply's
//! error: a `RemoteError` and no `Finished`, so pvxmonitor keeps waiting
//! rather than ending as it does for a FINISH (`tools/monitor.cpp:166-185`).

#![cfg(tokio_backend)]

use super::interop_helpers::{PVXMONITOR, PvxsLogs, pvxs_command, require_pvxs, rerun_pvxs};

use epics_base_rs::types::RecordName;
use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_pva_rs::proto::Status;
use epics_pva_rs::pvdata::{FieldDesc, PvField, ScalarType};
use epics_pva_rs::server_native::source::{
    AccessChecked, ChannelContext, MonitorOpen, MonitorOptions, MonitorUpdate, OpError,
};
use epics_pva_rs::server_native::{ChannelSource, MonitorStream, PvaServer};
use fact_budget::FACT_BUDGET;

use std::fs::File;
use std::process::Child;
use std::sync::Arc;
use std::time::{Duration, Instant};

const PV: &str = "M:REFUSED";

struct Refusing;

impl ChannelSource for Refusing {
    fn list_pvs(&self) -> Vec<RecordName> {
        vec![PV.into()]
    }
    async fn has_pv(&self, name: &[u8]) -> bool {
        name == PV.as_bytes()
    }
    async fn get_introspection(&self, _: &[u8]) -> Option<FieldDesc> {
        Some(FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Int))].into(),
        })
    }
    async fn get_value(&self, _: &[u8]) -> Option<PvField> {
        None
    }
    async fn put_value(&self, _: &[u8], _: PvField) -> Result<(), OpError> {
        Err(OpError::failed("read-only"))
    }
    async fn is_writable(&self, _: &[u8]) -> bool {
        false
    }
    async fn subscribe(&self, _: &[u8]) -> Option<MonitorStream<PvField>> {
        None
    }
    async fn subscribe_seeded(
        &self,
        _: AccessChecked,
        _: ChannelContext,
        _: MonitorOptions,
    ) -> MonitorOpen<MonitorUpdate> {
        Err(OpError::remote(Status::error("monitor refused upstream")))
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn interop_a_refused_monitor_leaves_pvxmonitor_waiting() {
    let pvxmonitor = require_pvxs(PVXMONITOR);
    let server = PvaServer::isolated(Arc::new(Refusing)).expect("server start");
    let server_str = format!("127.0.0.1:{}", server.tcp_addr().port());

    let dir = tempfile::tempdir().expect("tempdir");
    let logs = PvxsLogs::in_dir(dir.path(), "pvxmonitor");
    let (still_running, stderr) = tokio::task::spawn_blocking(move || {
        let stderr = || std::fs::read_to_string(&logs.err).unwrap_or_default();
        // Killed rather than ended, so `pvxs_output` cannot run it.
        rerun_pvxs(
            || {
                let mut child = pvxs_command(&pvxmonitor)
                    .arg("-v")
                    .arg(PV)
                    .env("EPICS_PVA_AUTO_ADDR_LIST", "NO")
                    .env("EPICS_PVA_NAME_SERVERS", &server_str)
                    .stdout(File::create(&logs.out).expect("create stdout log"))
                    .stderr(File::create(&logs.err).expect("create stderr log"))
                    .spawn()
                    .expect("pvxmonitor spawn");
                let exited = |child: &mut Child| child.try_wait().expect("pvxmonitor state");
                let deadline = deadline_from_now(FACT_BUDGET);
                while !stderr().contains("RemoteError")
                    && exited(&mut child).is_none()
                    && Instant::now() < deadline
                {
                    std::thread::sleep(Duration::from_millis(20));
                }
                // absence-window: pvxmonitor ending on, or printing Finished after, the refusal.
                std::thread::sleep(Duration::from_millis(500));
                let still_running = exited(&mut child).is_none();
                // std::cerr is unit-buffered, so the log already holds what it printed.
                let _ = child.kill();
                let _ = child.wait();
                (still_running, stderr())
            },
            |(_, stderr)| stderr.clone(),
        )
    })
    .await
    .expect("join");
    server.stop();

    assert!(
        stderr.contains("RemoteError") && stderr.contains("monitor refused upstream"),
        "pvxmonitor did not show the refusal as a RemoteError:\n{stderr}"
    );
    assert!(
        !stderr.contains("Finished"),
        "the refusal was followed by a Finished:\n{stderr}"
    );
    assert!(still_running, "pvxmonitor ended on the refusal:\n{stderr}");
}
