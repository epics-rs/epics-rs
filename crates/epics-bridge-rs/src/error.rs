use thiserror::Error;

#[derive(Debug, Error)]
pub enum BridgeError {
    #[error("channel not found: {0}")]
    ChannelNotFound(String),

    #[error("record not found: {0}")]
    RecordNotFound(String),

    #[error("field not found: {field} on record {record}")]
    FieldNotFound { record: String, field: String },

    #[error("type mismatch: expected {expected}, got {got}")]
    TypeMismatch { expected: String, got: String },

    #[error("put rejected: {0}")]
    PutRejected(String),

    #[error("monitor not started")]
    MonitorNotStarted,

    /// pvxs's text for a `db_add_event` that returned NULL
    /// (subscriptionctx.h:48).
    #[error("Failed to create db subscription")]
    SubscriptionFailed,

    #[error("group config parse error: {0}")]
    GroupConfigError(String),

    #[error("channel filter parse error: {0}")]
    ChannelFilterError(String),

    #[error("io error: {0}")]
    Io(#[from] std::io::Error),

    /// A Channel Access error surfaced by the embedded CA client or
    /// server — e.g. the downstream `CaServer` failing to bind its
    /// port when the gateway starts.
    #[error("channel access error: {0}")]
    Ca(#[from] epics_base_rs::error::CaError),
}

pub type BridgeResult<T> = Result<T, BridgeError>;

/// `error`, naming the file it is about.
#[cfg(any(feature = "ca-gateway", feature = "pva-gateway", feature = "qsrv-core"))]
pub(crate) fn file_error(path: &std::path::Path, error: std::io::Error) -> std::io::Error {
    std::io::Error::new(error.kind(), format!("{}: {error}", path.display()))
}

/// `std::fs::read` whose error names the file.
#[cfg(any(feature = "ca-gateway", feature = "pva-gateway"))]
pub(crate) fn read_file(path: &std::path::Path) -> std::io::Result<Vec<u8>> {
    std::fs::read(path).map_err(|e| file_error(path, e))
}
