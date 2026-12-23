//! Authentication / transport-security helpers for pvAccess.
//!
//! - [`plain`] — username/host AuthZ ("ca" mode); used over plain TCP. What
//!   a connection without a client certificate negotiates.
//! - [`x509`] — the X.509 credential type, free of any TLS stack.
//! - `tls` — TLS-secured TCP via `rustls`, behind the `tls` feature (ON by
//!   default). [`load_server_config`] and [`load_client_config`] read the
//!   keychains the `EPICS_PVA{,S}_TLS_*` environment variables name.
//!
//! TLS is opt-in: it is used when the environment names a keychain, which
//! `PvaServerConfig::with_env` and `PvaClient::builder` load, or when a caller
//! sets `PvaServerConfig::tls` or `PvaClientBuilder::with_tls`. A keychain
//! that is named but cannot be loaded is an error, never plaintext.
//!
//! # Building without the `tls` feature
//!
//! An RTEMS server build drops rustls (and with it `ring` → `getrandom 0.2`,
//! which does not compile for `armv7-rtems-eabihf` — design doc §8.2). To
//! keep that from turning into `#[cfg]` noise across the server, the two
//! config handle types stay *nameable* in both configurations:
//! [`TlsServerConfig`] and [`TlsClientConfig`] are the real rustls-backed
//! structs with the feature on, and **uninhabited** placeholders with it off.
//!
//! That is the whole seam. `PvaServerConfig::tls: Option<Arc<TlsServerConfig>>`,
//! `PvaClientBuilder::with_tls`, `ConnectionPool::set_tls` and every
//! `config.tls.is_some()` decision compile untouched either way — but with
//! the feature off no value of the config type can exist, so the option is
//! provably `None` and the accept/connect upgrade paths (the only code that
//! actually touches a rustls type) are the only things that need gating.

// Tests too, as their dependencies turn `tls` on.
#[cfg(any(test, not(feature = "tls")))]
mod no_tls;
pub mod plain;
mod roles;
#[cfg(all(test, local_account_db))]
pub(crate) mod staged;
#[cfg(feature = "tls")]
pub mod tls;
pub mod x509;

use std::sync::Arc;

use crate::config::env::{self, ServerTlsOptions};
use crate::pvxs_log;

pub use plain::{authnz_default_host, authnz_default_user, osd_get_roles, posix_groups};
pub(crate) use roles::roles_of;
pub use x509::X509Credentials;

#[cfg(not(feature = "tls"))]
pub(crate) use no_tls::load_server_config_with;
#[cfg(not(feature = "tls"))]
pub use no_tls::{
    TlsClientConfig, TlsConfigError, TlsServerConfig, load_client_config, load_server_config,
};
#[cfg(feature = "tls")]
pub(crate) use tls::load_server_config_with;
#[cfg(feature = "tls")]
pub use tls::{
    TlsClientConfig, TlsConfigError, TlsServerConfig, load_client_config, load_server_config,
};

/// The console error for a server that starts without TLS, and so without the
/// client certificates that `client_cert=require` asks for.
fn requires_in_vain(why: impl std::fmt::Display) {
    pvxs_log::log(
        pvxs_log::SERVER_SETUP,
        pvxs_log::Level::Err,
        format_args!(
            "Unable to setup TLS.  Disabled for server, \
             so no client is asked for a certificate : {why}"
        ),
    );
}

/// [`requires_in_vain`] for a server that has no keychain. With
/// `disable_plaintext=true` it does not start, and says so there.
fn no_keychain_to_require_with(options: ServerTlsOptions) {
    if options.require_client_cert != Some(true) || options.disable_plaintext == Some(true) {
        return;
    }
    requires_in_vain(if env::tls_disabled() {
        "client_cert=require, but EPICS_PVA_TLS_DISABLE turns TLS off"
    } else {
        "client_cert=require, but no keychain is named"
    });
}

/// What a client does about TLS.
#[derive(Clone, Default)]
pub enum ClientTls {
    /// Every connection is plaintext.
    #[default]
    Off,
    /// The environment names a keychain, as pvxs reads it: TLS is offered, and
    /// a server that answers with plain `tcp` is still reached.
    Offered(Arc<TlsClientConfig>),
    /// `PvaClientBuilder::with_tls`: every connection is TLS.
    Required(Arc<TlsClientConfig>),
}
