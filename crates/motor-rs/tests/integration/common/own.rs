//! The errlog is the process's, as C's is: a capture reads every line any
//! test posts. Only the [`OwnProcess`] a test rerun in a process of its own
//! holds starts one.

use epics_base_rs::runtime::log::ErrlogCapture;

pub struct OwnProcess(());

impl OwnProcess {
    /// The token in the rerun child; `None` in the parent, once the child
    /// passed. Call it first, on the test's own thread.
    pub fn rerun() -> Option<OwnProcess> {
        (!own_process::rerun_with_env::<&str>(&[])).then_some(OwnProcess(()))
    }

    pub fn errlog(&self) -> ErrlogCapture {
        ErrlogCapture::start()
    }
}
