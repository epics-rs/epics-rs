//! What stands in for [`super`]'s `tls` module in a build without that
//! feature: no configuration can exist, and a keychain the environment names
//! is an error rather than a plaintext connection.

use std::ffi::OsString;
use std::path::PathBuf;

use crate::config::env;

/// Server-side TLS configuration, uninhabited without the `tls` feature.
///
/// Not a stub: it is deliberately impossible to construct, which is what
/// makes `PvaServerConfig::tls` provably `None` on a no-TLS build and lets the
/// non-TLS server path compile with no `#[cfg]` at all.
#[derive(Debug)]
pub enum TlsServerConfig {}

/// Client-side TLS configuration, uninhabited without the `tls` feature.
/// See [`TlsServerConfig`].
#[derive(Debug)]
pub enum TlsClientConfig {}

#[derive(Debug, thiserror::Error)]
#[error("keychain {0:?} is named, but this build has no TLS support (the `tls` feature)")]
pub struct TlsConfigError(PathBuf);

/// `Ok(None)` when the environment names no server keychain, an error when it
/// does.
pub fn load_server_config() -> Result<Option<TlsServerConfig>, TlsConfigError> {
    refuse(env::server_tls_keychain())
}

pub(crate) fn load_server_config_with(
    _options: &env::ServerTlsOptions,
) -> Result<Option<TlsServerConfig>, TlsConfigError> {
    load_server_config()
}

/// `Ok(None)` when the environment names no client keychain, an error when it
/// does.
pub fn load_client_config() -> Result<Option<TlsClientConfig>, TlsConfigError> {
    refuse(env::client_tls_keychain().or_else(env::client_tls_ca_keychain))
}

fn refuse<T>(keychain: Option<OsString>) -> Result<Option<T>, TlsConfigError> {
    match keychain {
        Some(spec) => Err(TlsConfigError(env::split_keychain_spec(spec).0)),
        None => Ok(None),
    }
}
