//! The errlog and asyn's global trace file are the process's, as C's are: a
//! capture reads every line any test posts, and the file takes every line an
//! unconnected asynUser prints. Only the [`OwnProcess`] a test rerun in a
//! process of its own holds reads either.

use asyn_rs::manager::PortManager;
use asyn_rs::trace::TraceFile;
use epics_base_rs::runtime::log::ErrlogCapture;

pub struct OwnProcess(());

impl OwnProcess {
    /// The token in the rerun child; `None` in the parent, once the child
    /// passed. Call it first, on the test's own thread.
    #[must_use = "the test returns on None: its body already ran in the child"]
    pub fn rerun() -> Option<OwnProcess> {
        (!own_process::rerun_with_env::<&str>(&[])).then_some(OwnProcess(()))
    }

    pub fn errlog(&self) -> ErrlogCapture {
        ErrlogCapture::start()
    }

    /// `asynSetTraceFile` with no port.
    pub fn set_global_trace_file(&self, file: TraceFile) {
        PortManager::global()
            .trace_manager()
            .set_trace_file(None, file);
    }
}
