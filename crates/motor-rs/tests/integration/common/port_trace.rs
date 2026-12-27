use std::sync::{Arc, Mutex};

use asyn_rs::manager::PortManager;
use asyn_rs::trace::TraceFile;

/// `port`'s trace and that of its `devices`, which C keeps apart, written to a
/// fresh file from now on.
pub struct PortTrace(std::path::PathBuf);

impl PortTrace {
    pub fn of(port: &str, devices: &[i32]) -> Self {
        let path = std::env::temp_dir().join(format!("motor-out-{port}-{}", std::process::id()));
        let file = Arc::new(Mutex::new(std::fs::File::create(&path).unwrap()));
        let ports = PortManager::global();
        let manager = ports.trace_manager();
        for &addr in devices {
            manager.set_device_trace_file(port, addr, TraceFile::File(file.clone()));
        }
        manager.set_trace_file(Some(port), TraceFile::File(file));
        PortTrace(path)
    }

    pub fn text(&self) -> String {
        std::fs::read_to_string(&self.0).unwrap()
    }

    pub fn lines(&self) -> Vec<String> {
        self.text().lines().map(str::to_owned).collect()
    }

    /// The lines once one ends with `want`; the io_intr pass that prints it
    /// runs after the boot returns.
    pub async fn until(&self, want: &str) -> Vec<String> {
        let mut lines = Vec::new();
        super::wait_until(|| {
            lines = self.lines();
            lines.iter().any(|l| l.ends_with(want))
        })
        .await;
        lines
    }
}

impl Drop for PortTrace {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}
