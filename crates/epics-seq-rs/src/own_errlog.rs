//! The errlog is the process's, as C's is, so a test that reads it sees the
//! lines of every test running beside it. A test reads it only in a process
//! of its own, which [`OwnErrlog`] stands for.

use epics_base_rs::runtime::log::ErrlogCapture;

pub(crate) struct OwnErrlog(());

impl OwnErrlog {
    /// Runs the calling test again in a process of its own: `None` once it
    /// passed there, `Some` in that process. Call it first in the test.
    #[must_use = "the test returns on None: its body already ran in the child"]
    pub(crate) fn rerun() -> Option<OwnErrlog> {
        (!own_process::rerun_with_env::<&str>(&[])).then_some(OwnErrlog(()))
    }

    /// The errlog lines containing `needle` that `f` logs.
    pub(crate) fn logged(&self, needle: &str, f: impl FnOnce()) -> Vec<String> {
        let errlog = ErrlogCapture::start();
        f();
        let mut seen = errlog.finish();
        seen.retain(|m| m.contains(needle));
        seen
    }
}
