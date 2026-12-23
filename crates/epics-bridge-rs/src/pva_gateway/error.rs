//! Errors raised by the PVA gateway internals.

use epics_pva_rs::server_native::source::OpError;
use thiserror::Error;

#[derive(Debug, Error)]
#[non_exhaustive]
pub enum GwError {
    #[error("upstream PV {0:?} did not answer before the connect timeout")]
    UpstreamTimeout(String),
    /// The upstream monitor ended before its INIT was accepted, with this
    /// error: at once when the upstream refused it for good, else once the
    /// limit of a lookup waiting through its retries ran out.
    #[error("upstream monitor failed to start: {0}")]
    UpstreamSetup(OpError),
    // No `#[from]`: a `PvaError` comes from either side, and only its call
    // site knows which.
    #[error("upstream PVA error: {0}")]
    Upstream(epics_pva_rs::error::PvaError),
    #[error("downstream PVA server error: {0}")]
    Downstream(epics_pva_rs::error::PvaError),
    #[error("gateway not running")]
    NotRunning,
    #[error("channel cache full (cap = {0})")]
    CacheFull(usize),
    #[error("{0}")]
    Other(String),
}

pub type GwResult<T> = Result<T, GwError>;

/// p4p `GWChan::onPut` (`pvxs_gw.cpp:543`): the one refusal p4p sends for a
/// downstream PUT the gateway does not permit, whether by `readOnly` or by
/// the ACF; who was refused on what stays in the gateway's log.
pub(crate) fn put_denied() -> OpError {
    OpError::denied("Put permission denied by gateway")
}

/// p4p `GWChan::onRPC` (`pvxs_gw.cpp:172`), as [`put_denied`].
pub(crate) fn rpc_denied() -> OpError {
    OpError::denied("RPC permission denied by gateway")
}
