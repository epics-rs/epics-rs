//! What stands in for [`super`]'s `tls` module in a build without that
//! feature: no configuration can exist, and a keychain the environment names
//! is an error rather than a plaintext connection, save the one a server
//! shares with the clients of its host.

use std::ffi::OsString;
use std::path::PathBuf;

use crate::config::env::{self, SHARED_TLS_KEYCHAIN, ServerTlsOptions};
use crate::pvxs_log;

/// Server-side TLS configuration, uninhabited without the `tls` feature.
///
/// Not a stub: it is deliberately impossible to construct, which is what
/// makes `PvaServerConfig::tls` provably `None` on a no-TLS build and lets the
/// non-TLS server path compile with no `#[cfg]` at all.
#[derive(Debug)]
pub enum TlsServerConfig {}

#[cfg(not(feature = "tls"))]
impl TlsServerConfig {
    pub(crate) fn requires_client_cert(&self) -> bool {
        match *self {}
    }
}

/// Client-side TLS configuration, uninhabited without the `tls` feature.
/// See [`TlsServerConfig`].
#[derive(Debug)]
pub enum TlsClientConfig {}

#[derive(Debug, thiserror::Error)]
#[error("keychain {0:?} is named, but this build has no TLS support (the `tls` feature)")]
pub struct TlsConfigError(PathBuf);

/// `Ok(None)` when the environment names no server keychain, an error when it
/// does. A shared `EPICS_PVA_TLS_KEYCHAIN` is an error only where the server
/// options say `client_cert=require` or `disable_plaintext=true`, or cannot be
/// read, and a warning else. `client_cert=require` without a keychain is an
/// error on the console.
pub fn load_server_config() -> Result<Option<TlsServerConfig>, TlsConfigError> {
    let options = ServerTlsOptions::from_env().unwrap_or(ServerTlsOptions {
        require_client_cert: Some(true),
        disable_plaintext: Some(true),
    });
    load_server_config_with(None, options, options)
}

pub(crate) fn load_server_config_with(
    _in_code: Option<&TlsServerConfig>,
    said: ServerTlsOptions,
    options: ServerTlsOptions,
) -> Result<Option<TlsServerConfig>, TlsConfigError> {
    let Some((keychain, variable)) = env::server_tls_keychain_and_variable() else {
        super::no_keychain_to_require_with(options);
        return Ok(None);
    };
    let asks_for_tls =
        said.require_client_cert == Some(true) || options.disable_plaintext == Some(true);
    match refuse(Some(keychain)) {
        Err(e) if variable == SHARED_TLS_KEYCHAIN && !asks_for_tls => {
            pvxs_log::log(
                pvxs_log::SERVER_SETUP,
                pvxs_log::Level::Warn,
                format_args!("Unable to setup TLS.  Disabled for server : {variable}: {e}"),
            );
            Ok(None)
        }
        refused => refused,
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use epics_base_rs::runtime::log::ErrlogCapture;

    #[test]
    fn only_a_shared_keychain_is_left_out() {
        if own_process::rerun_with_env(&[
            (SHARED_TLS_KEYCHAIN, Some("/no-such-dir/host.p12;secret")),
            ("EPICS_PVAS_TLS_KEYCHAIN", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let refused = |what: TlsConfigError| {
            let what = what.to_string();
            assert!(what.contains("/no-such-dir/"), "{what}");
            assert!(what.contains("no TLS support"), "{what}");
        };
        let errlog = ErrlogCapture::start();
        assert!(load_server_config().unwrap().is_none());
        let said = errlog.finish();
        let [line] = &said[..] else {
            panic!("{said:?}")
        };
        assert!(line.contains("Disabled for server : EPICS_PVA_TLS_KEYCHAIN: keychain"));
        assert!(line.contains("no TLS support") && !line.contains("secret"));
        refused(load_client_config().unwrap_err());

        // SAFETY: no other thread of this process reads the environment.
        let set = |variable, value| unsafe { own_process::set_in_own_process(variable, value) };
        for options in [
            "client_cert=require",
            "disable_plaintext=true",
            "client_cert=sometimes",
        ] {
            set("EPICS_PVAS_TLS_OPTIONS", options);
            refused(load_server_config().unwrap_err());
        }
        set("EPICS_PVAS_TLS_OPTIONS", "client_cert=optional");
        assert!(load_server_config().unwrap().is_none());
        set("EPICS_PVAS_TLS_KEYCHAIN", "/no-such-dir/ioc.p12");
        refused(load_server_config().unwrap_err());
        set("EPICS_PVAS_TLS_KEYCHAIN", "");
        assert!(load_server_config().unwrap().is_none());

        for (options, lines) in [("client_cert=require", 1), ("client_cert=optional", 0)] {
            set("EPICS_PVAS_TLS_OPTIONS", options);
            let errlog = ErrlogCapture::start();
            assert!(load_server_config().unwrap().is_none());
            let said = errlog.finish();
            assert_eq!(said.len(), lines, "{said:?}");
            for line in said {
                assert!(line.contains("no client is asked for a certificate"));
                assert!(line.contains("no keychain is named"), "{line}");
            }
        }
    }
}
