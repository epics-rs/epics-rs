//! TLS configuration for `pvas://` (TLS-secured pvAccess).
//!
//! Wraps `rustls` with the conventions pvxs uses for cert distribution:
//!
//! - `EPICS_PVAS_TLS_KEYCHAIN`  — server cert + private key. Accepts a
//!   PEM bundle *or* a PKCS#12 (`.p12`/`.pfx`) keychain — the format is
//!   auto-detected from the file content, not the extension.
//! - `EPICS_PVAS_TLS_KEYCHAIN_PASSWORD` — password used to decrypt a
//!   PKCS#12 keychain (also accepted on the client side as
//!   `EPICS_PVA_TLS_KEYCHAIN_PASSWORD`). PEM keys in our pipeline are
//!   unencrypted, so the password is only consulted for PKCS#12 input.
//! - `EPICS_PVA_TLS_KEYCHAIN`   — the root CAs a client trusts and, with a
//!   private key, its own cert (mutual TLS); PEM or PKCS#12. Also a server's
//!   keychain when `EPICS_PVAS_TLS_KEYCHAIN` is unset.
//! - `EPICS_PVA_TLS_CA_KEYCHAIN` — further root CAs for a client.
//! - `EPICS_PVAS_TLS_OPTIONS`, else `EPICS_PVA_TLS_OPTIONS` — a server's
//!   options: `client_cert=optional` / `client_cert=require`,
//!   `disable_plaintext=true`
//! - `EPICS_PVA_TLS_DISABLE`    — set to `YES` to disable TLS even when
//!   configured
//!
//! `PvaServerConfig::with_env` and `PvaClient::builder` load them.
//!
//! ## PKCS#12 parity with pvxs
//!
//! Every `ossl.cpp` citation in this module names pvxs `tls` `b3a10bf0` beside
//! its line span: `src/ossl.cpp` is on no default-branch revision of pvxs, so
//! the crate's pin table — *no settled pin* for `pvxs` — cannot resolve them.
//! `tls` is the unmerged upstream x509 branch on `epics-base/pvxs`.
//!
//! pvxs (`src/ossl.cpp:252`) calls OpenSSL `PKCS12_parse`, which splits a
//! keychain into a leaf certificate, its private key, and a stack of CA
//! certificates. The `pkcs12` feature, on by default, reproduces that split,
//! and a PEM bundle, in whatever order, is split the same way:
//!
//! - the certificate for the private key is the leaf, presented on the wire;
//!   of several for that key it is the one with the key's `localKeyID`, else
//!   the first, unless that is not valid now and another one can be shown;
//! - of the others, as in `ossl_setup_common`, a self-signed CA is
//!   *trusted* (added to the verifier root store), any other CA is only
//!   sent along so that a peer can build the path to the leaf, and a
//!   certificate that is no CA is ignored.
//!
//! The MAC, each `SafeContents` and each key bag name their own algorithm,
//! and any combination of these loads, whichever OpenSSL wrote it:
//!
//! - MAC: HMAC with SHA-1, SHA-224, SHA-256, SHA-384 or SHA-512, or none;
//! - encryption: `pbeWithSHA1And3-KeyTripleDES-CBC`,
//!   `pbeWithSHA1And40BitRC2-CBC`, PBES2 (PBKDF2 + AES-CBC), or none.
//!
//! The file also names what deriving their keys costs, and is refused when
//! scrypt would need more than OpenSSL's 32 MiB, or all of them together
//! more than 10,000,000 steps.
//!
//! ## Sessions
//!
//! Every circuit is a full handshake, because rustls resumes a session without
//! asking its verifier: a certificate that has expired since, was revoked or
//! came from a CA that is trusted no more would still be let in. So
//! `TlsServerConfig::acceptor` and `TlsClientConfig::connector`, which alone
//! make what a circuit is accepted or dialled with, turn resumption off, in a
//! config set in code too. pvxs's server refuses every resumed session as well.
//!
//! This module produces ready-to-use `rustls::ClientConfig` / `ServerConfig`
//! values; the client/server runtime layers take a `TlsConnector`/
//! `TlsAcceptor` from them. We deliberately *don't* spin up a TLS connection
//! here — that work belongs in `client_native::server_conn` / `server_native::accept`,
//! which can decide per-target whether to upgrade the socket.

use std::cmp::Reverse;
use std::ffi::{OsStr, OsString};
use std::fs::File;
use std::io::Read;
use std::net::IpAddr;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::time::{SystemTime, UNIX_EPOCH};

use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::client::{Resumption, verify_server_cert_signed_by_trust_anchor, verify_server_name};
use rustls::crypto::{
    CryptoProvider, WebPkiSupportedAlgorithms, verify_tls12_signature, verify_tls13_signature,
};
use rustls::pki_types::{CertificateDer, PrivateKeyDer, ServerName, TrustAnchor, UnixTime};
use rustls::server::{
    NoServerSessionStorage, ParsedCertificate, ProducesTickets, ResolvesServerCert,
    ResolvesServerCertUsingSni, WebPkiClientVerifier,
};
use rustls::{
    CertificateError, ClientConfig, DigitallySignedStruct, RootCertStore, ServerConfig,
    SignatureScheme,
};
use webpki::{EndEntityCert, KeyUsage};
use x509_parser::der_parser::oid::Oid;
use x509_parser::oid_registry::{
    OID_X509_EXT_AUTHORITY_KEY_IDENTIFIER, OID_X509_EXT_SUBJECT_KEY_IDENTIFIER,
};
use x509_parser::prelude::{
    ASN1Time, FromDer as _, GeneralName, ParsedExtension, X509Certificate, X509Version,
};

use crate::config::env::{SHARED_TLS_KEYCHAIN, ServerTlsOptions};
use crate::pvxs_log;

#[derive(Debug, thiserror::Error)]
pub enum TlsConfigError {
    #[error("env var {0} not set")]
    MissingEnv(&'static str),
    #[error("I/O error reading \"{path}\": {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("PEM parse error in \"{path}\": {source}")]
    Pem {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("no certificate found in \"{0}\"")]
    NoCert(PathBuf),
    #[error("no private key found in \"{0}\"")]
    NoKey(PathBuf),
    #[error("rustls error: {0}")]
    Rustls(#[from] rustls::Error),
    #[error("verifier error: {0}")]
    Verifier(String),
    /// What `client_cert` says of clients needs a root CA to verify them with,
    /// and there is none.
    #[error("{0}")]
    NoRootCa(String),
    /// PKCS#12 keychain failed to parse or decrypt. Most commonly a
    /// wrong/missing `EPICS_PVA*_TLS_KEYCHAIN_PASSWORD`, or a MAC or bag
    /// encryption the [module](self) does not list.
    #[error("PKCS#12 parse error in \"{path}\": {reason}")]
    Pkcs12 { path: PathBuf, reason: String },
    /// The crate was built without the `pkcs12` feature but the keychain
    /// content is not PEM (no `-----BEGIN` marker).
    #[error(
        "\"{0}\" is not a PEM bundle and PKCS#12 support is disabled (enable the `pkcs12` feature)"
    )]
    Pkcs12Disabled(PathBuf),
    /// The loaded keychain leaf is a CA certificate, but an end-entity
    /// certificate is required for the local TLS identity. Mirrors pvxs
    /// `ossl.cpp:260` (`tls` `b3a10bf0`): `flags & EXFLAG_CA` → "Found CA
    /// Certificate when End Entity expected".
    #[error("keychain \"{0}\" leaf is a CA certificate; an end-entity certificate is required")]
    LeafIsCa(PathBuf),
    /// The loaded keychain leaf's `extendedKeyUsage` does not permit the
    /// required SSL role. Mirrors pvxs `ossl.cpp:263-266` (`tls` `b3a10bf0`)
    /// ("extendedKeyUsage does not permit usage by SSL Client/Server").
    #[error("keychain \"{path}\" leaf extendedKeyUsage does not permit usage by {role}")]
    LeafEkuForbidsRole { path: PathBuf, role: &'static str },
    /// The keychain has a private key but no certificate for it, or one that
    /// failed to parse for the config-time role/CA sanity check.
    #[error("keychain \"{path}\" has no valid leaf certificate: {reason}")]
    LeafInvalid { path: PathBuf, reason: String },
    /// The keychain's own certificate has expired, so that every peer refuses
    /// it.
    #[error("{variable}: keychain \"{path}\": {reason}")]
    OutOfDate {
        variable: &'static str,
        path: PathBuf,
        reason: String,
    },
}

/// Server-side TLS configuration.
pub struct TlsServerConfig {
    /// A server resumes no TLS session, whatever this says of its session
    /// storage and tickets: a client is verified for every circuit.
    pub config: Arc<ServerConfig>,
    /// Whether `config` refuses a client without a certificate. This must say
    /// what `config` does: [`PvaServerConfig::with_tls_env`] goes by it where
    /// the environment changes how clients are verified.
    ///
    /// [`PvaServerConfig::with_tls_env`]: crate::server_native::PvaServerConfig::with_tls_env
    pub require_client_cert: bool,
    /// The roots `config` verifies clients against. A client's `authority`
    /// is the one its certificate leads to; with none here it stays empty, and
    /// the environment cannot change `require_client_cert`.
    pub trust_roots: Arc<RootCertStore>,
}

impl TlsServerConfig {
    pub(crate) fn requires_client_cert(&self) -> bool {
        self.require_client_cert
    }

    #[cfg(tokio_backend)]
    pub(crate) fn acceptor(&self) -> tokio_rustls::TlsAcceptor {
        let mut config = ServerConfig::clone(&self.config);
        resume_nothing(&mut config);
        Arc::new(config).into()
    }

    /// Whether [`plain_config`] and [`keep_settings`] can make `config` again.
    /// rustls shows a verifier and the TLS versions only in its `Debug` text,
    /// where a cache or a store reads differently while another thread uses
    /// it. So whatever is carried over or left behind is not compared: `rest`
    /// takes it from `plain`, which no other thread has.
    fn is_plain(&self) -> Result<bool, TlsConfigError> {
        let mut plain = plain_config(
            self.config.crypto_provider().clone(),
            Arc::new(ResolvesServerCertUsingSni::new()),
            &self.trust_roots,
            self.require_client_cert,
        )?;
        let mut rest = ServerConfig::clone(&self.config);
        keep_settings(&mut rest, &plain);
        resume_nothing(&mut plain);
        resume_nothing(&mut rest);
        rest.cert_resolver = plain.cert_resolver.clone();
        Ok(format!("{plain:?}") == format!("{rest:?}"))
    }
}

/// Leaves a server no session to resume and no ticket to hand out.
fn resume_nothing(config: &mut ServerConfig) {
    /// What rustls has by default, and does not export.
    #[derive(Debug)]
    struct NoTickets;
    impl ProducesTickets for NoTickets {
        fn enabled(&self) -> bool {
            false
        }
        fn lifetime(&self) -> u32 {
            0
        }
        fn encrypt(&self, _plain: &[u8]) -> Option<Vec<u8>> {
            None
        }
        fn decrypt(&self, _cipher: &[u8]) -> Option<Vec<u8>> {
            None
        }
    }
    config.session_storage = Arc::new(NoServerSessionStorage {});
    config.ticketer = Arc::new(NoTickets);
    config.send_tls13_tickets = 0;
}

/// Client-side TLS configuration.
pub struct TlsClientConfig {
    /// A client offers no TLS session to resume, whatever this says of
    /// `resumption`: a server is verified for every circuit.
    pub config: Arc<ClientConfig>,
    /// The roots `config` verifies servers against. A server's `authority`
    /// is the one its certificate leads to; with none here it stays empty.
    pub trust_roots: Arc<RootCertStore>,
}

impl TlsClientConfig {
    pub(crate) fn connector(&self) -> tokio_rustls::TlsConnector {
        let mut config = ClientConfig::clone(&self.config);
        config.resumption = Resumption::disabled();
        Arc::new(config).into()
    }
}

pub use crate::config::env::tls_disabled;

/// Resolve the shared TLS key-logger from `$SSLKEYLOGFILE`.
///
/// pvxs honours `$SSLKEYLOGFILE` (`ossl.cpp:139-151`, `:212-214`; `tls`
/// `b3a10bf0`): when the env var names a writable file, it installs an
/// OpenSSL keylog callback on the shared `SSL_CTX` so the per-session
/// pre-master secrets are appended there for Wireshark / `tshark` decryption. rustls exposes the identical hook via
/// `Config::key_log`, and `rustls::KeyLogFile` reads the same `SSLKEYLOGFILE`
/// env var. Resolved once so the security-sensitive NOTICE is emitted a single
/// time, mirroring pvxs's one-shot `commonSetup` message; `None` when unset so
/// the rustls default (`NoKeyLog`) stays in place.
fn ssl_key_log() -> Option<Arc<dyn rustls::KeyLog>> {
    static KEYLOG: OnceLock<Option<Arc<dyn rustls::KeyLog>>> = OnceLock::new();
    KEYLOG
        .get_or_init(
            || match epics_libcom_rs::runtime::env::get("SSLKEYLOGFILE") {
                Some(path) if !path.is_empty() => {
                    epics_libcom_rs::stderr_println!(
                        "NOTICE: debug logging TLS SECRETS to SSLKEYLOGFILE={}",
                        path.to_string_lossy()
                    );
                    Some(Arc::new(rustls::KeyLogFile::new()) as Arc<dyn rustls::KeyLog>)
                }
                _ => None,
            },
        )
        .clone()
}

/// The provider the application installed, or ring. rustls's own default,
/// which its `builder()`s take, installs one for the whole process, and
/// panics where another crate links a second provider in.
fn crypto_provider() -> Arc<CryptoProvider> {
    CryptoProvider::get_default()
        .cloned()
        .unwrap_or_else(|| Arc::new(rustls::crypto::ring::default_provider()))
}

/// Load a server-side TLS configuration from environment variables.
///
/// Returns `Ok(None)` when TLS is not configured (neither
/// `EPICS_PVAS_TLS_KEYCHAIN` nor `EPICS_PVA_TLS_KEYCHAIN` set, or the first
/// one set is empty) or explicitly disabled. So it does, with a warning, for
/// an `EPICS_PVA_TLS_KEYCHAIN` that loads but holds no certificate and key a
/// server can use, unless the options say `client_cert=require`; and, with an
/// error on the console, for a certificate from either variable that has
/// expired, unless they say that or `disable_plaintext=true`.
///
/// Where no client will be asked for a certificate, though a keychain is named
/// or the options say `client_cert=require`, an error on the console says why.
/// `require` without a keychain gives `Ok(None)`, and so it does with one that
/// has no root CA, unless the options say `disable_plaintext=true` too.
pub fn load_server_config() -> Result<Option<TlsServerConfig>, TlsConfigError> {
    let options = ServerTlsOptions::from_env().map_err(TlsConfigError::Verifier)?;
    load_server_config_with(None, options, options)
}

/// [`load_server_config`] over the `tls` a program set: `said` are the options
/// of the environment, and `options` those with the program's where it says
/// nothing. `Ok(None)` where the environment changes nothing about `in_code`.
pub(crate) fn load_server_config_with(
    in_code: Option<&TlsServerConfig>,
    said: ServerTlsOptions,
    options: ServerTlsOptions,
) -> Result<Option<TlsServerConfig>, TlsConfigError> {
    let named = load_server_keychain(in_code, said, options)?;
    let require_client_cert = options.require_client_cert == Some(true);
    match in_code {
        Some(tls) if named.is_none() && tls.require_client_cert != require_client_cert => serve(
            in_code,
            tls.config.cert_resolver.clone(),
            tls.trust_roots.clone(),
            require_client_cert,
            "the `trust_roots` set in code have no root CA certificate to verify a client with",
        )
        .map(Some),
        _ => Ok(named),
    }
}

fn load_server_keychain(
    in_code: Option<&TlsServerConfig>,
    said: ServerTlsOptions,
    options: ServerTlsOptions,
) -> Result<Option<TlsServerConfig>, TlsConfigError> {
    // PVAS-priority fallback (pvxs `config.cpp:479`, `tls` `b3a10bf0`):
    // server reads `EPICS_PVAS_TLS_KEYCHAIN` first, then shared
    // `EPICS_PVA_TLS_KEYCHAIN`. Reading only the server-specific form left a
    // server configured with the shared keychain with TLS silently disabled.
    // `$(VAR)` is expanded inside the helper (PVA-466 parity).
    let Some((keychain, variable)) = crate::config::env::server_tls_keychain_and_variable() else {
        if in_code.is_none() {
            super::no_keychain_to_require_with(options);
        }
        return Ok(None);
    };
    let (path, password) =
        keychain_spec(keychain, crate::config::env::server_tls_keychain_password);
    let asks_for_certs = said.require_client_cert == Some(true);
    let plaintext_will_do = !asks_for_certs && options.disable_plaintext != Some(true);

    let require_client_cert = options.require_client_cert == Some(true);
    let password = password.as_deref();
    match server_config(in_code, variable, &path, password, require_client_cert) {
        // The normal keychain of a host's clients, which must not keep the
        // IOC beside them from starting.
        Err(
            e @ (TlsConfigError::NoKey(_)
            | TlsConfigError::LeafIsCa(_)
            | TlsConfigError::LeafEkuForbidsRole { .. }),
        ) if variable == SHARED_TLS_KEYCHAIN && !asks_for_certs => {
            pvxs_log::log(
                pvxs_log::SERVER_SETUP,
                pvxs_log::Level::Warn,
                format_args!("Unable to setup TLS.  Disabled for server : {variable}: {e}"),
            );
            Ok(None)
        }
        // The date passes without anybody touching the setup, and the IOC
        // must still start.
        Err(e @ TlsConfigError::OutOfDate { .. }) if plaintext_will_do => {
            pvxs_log::log(
                pvxs_log::SERVER_SETUP,
                pvxs_log::Level::Err,
                format_args!("Unable to setup TLS.  Disabled for server : {e}"),
            );
            Ok(None)
        }
        // As pvxs, and never TLS that lets in whom `require` keeps out.
        Err(e @ TlsConfigError::NoRootCa(_))
            if in_code.is_none() && options.disable_plaintext != Some(true) =>
        {
            super::requires_in_vain(&e);
            Ok(None)
        }
        loaded => loaded.map(Some),
    }
}

fn server_config(
    in_code: Option<&TlsServerConfig>,
    variable: &'static str,
    path: &Path,
    password: Option<&OsStr>,
    require_client_cert: bool,
) -> Result<TlsServerConfig, TlsConfigError> {
    let Keychain { identity, others } = load_keychain(path, password, false)?;
    let Identity { leaf, key } =
        identity.ok_or_else(|| TlsConfigError::NoKey(path.to_path_buf()))?;
    validate_leaf_cert(&leaf, path, false)?;
    let ca_certs = CaCerts::sort(path, others);
    ca_certs.admit(&leaf, variable, path, pvxs_log::SERVER_SETUP)?;
    let no_root = ca_certs.no_root(path, "client");
    let CaCerts { all, roots, .. } = ca_certs;
    let trust_roots = match in_code {
        Some(tls) if roots.is_empty() => tls.trust_roots.clone(),
        _ => Arc::new(roots),
    };
    let chain = std::iter::once(leaf).chain(all).collect();
    let cert_resolver = ServerConfig::builder_with_provider(provider_of(in_code))
        .with_safe_default_protocol_versions()?
        .with_no_client_auth()
        .with_single_cert(chain, key)?
        .cert_resolver;
    serve(
        in_code,
        cert_resolver,
        trust_roots,
        require_client_cert,
        &no_root,
    )
}

fn provider_of(in_code: Option<&TlsServerConfig>) -> Arc<CryptoProvider> {
    in_code.map_or_else(crypto_provider, |tls| tls.config.crypto_provider().clone())
}

/// Serves the certificate of `cert_resolver`, verifies clients against
/// `trust_roots`, and leaves the rest as `in_code` has it.
fn serve(
    in_code: Option<&TlsServerConfig>,
    cert_resolver: Arc<dyn ResolvesServerCert>,
    trust_roots: Arc<RootCertStore>,
    require_client_cert: bool,
    no_root: &str,
) -> Result<TlsServerConfig, TlsConfigError> {
    let option = if require_client_cert {
        "client_cert=require"
    } else {
        "client_cert=optional"
    };
    let required = in_code.is_some_and(|tls| tls.require_client_cert);
    let mut config = match in_code {
        Some(tls)
            if required == require_client_cert && same_roots(&tls.trust_roots, &trust_roots) =>
        {
            let mut config = ServerConfig::clone(&tls.config);
            config.cert_resolver = cert_resolver;
            config
        }
        _ if trust_roots.is_empty() && required != require_client_cert => {
            return Err(TlsConfigError::NoRootCa(format!("{option}, but {no_root}")));
        }
        _ => {
            let provider = provider_of(in_code);
            let mut config =
                plain_config(provider, cert_resolver, &trust_roots, require_client_cert)?;
            if let Some(tls) = in_code {
                if !tls.is_plain()? {
                    return Err(TlsConfigError::Verifier(format!(
                        "{option} against {} root CA(s) would lose something set in code that \
                         rustls does not let us copy: a client verifier of its own, such as one \
                         with revocation lists, the TLS versions, max_tls13_tickets or \
                         require_ems.  Set `tls` after the environment is read, or name a \
                         keychain without a root CA and no other client_cert",
                        trust_roots.len()
                    )));
                }
                keep_settings(&mut config, &tls.config);
                pvxs_log::log(
                    pvxs_log::SERVER_SETUP,
                    pvxs_log::Level::Warn,
                    format_args!(
                        "The environment changes how the TLS set in code verifies clients: \
                         {option}, against {} root CA(s)",
                        trust_roots.len()
                    ),
                );
            } else if trust_roots.is_empty() {
                pvxs_log::log(
                    pvxs_log::SERVER_SETUP,
                    pvxs_log::Level::Err,
                    format_args!("No client is asked for a certificate : {no_root}"),
                );
            }
            config
        }
    };
    if let Some(key_log) = ssl_key_log() {
        config.key_log = key_log;
    }
    Ok(TlsServerConfig {
        config: Arc::new(config),
        require_client_cert,
        trust_roots,
    })
}

fn same_roots(a: &RootCertStore, b: &RootCertStore) -> bool {
    let holds = |all: &RootCertStore, of: &RootCertStore| {
        of.roots.iter().all(|root| all.roots.contains(root))
    };
    holds(a, b) && holds(b, a)
}

fn plain_config(
    provider: Arc<CryptoProvider>,
    cert_resolver: Arc<dyn ResolvesServerCert>,
    trust_roots: &Arc<RootCertStore>,
    require_client_cert: bool,
) -> Result<ServerConfig, TlsConfigError> {
    let builder = ServerConfig::builder_with_provider(provider.clone())
        .with_safe_default_protocol_versions()?;
    let builder = if trust_roots.is_empty() {
        // Nothing could be verified, so nothing is asked for.
        builder.with_no_client_auth()
    } else {
        // As pvxs `ossl.cpp:346` (`tls` `b3a10bf0`), a client is always asked
        // for a certificate and one it gives is verified; `require` only
        // decides what happens to a client that gives none.
        let verifier = WebPkiClientVerifier::builder_with_provider(trust_roots.clone(), provider);
        let verifier = if require_client_cert {
            verifier
        } else {
            verifier.allow_unauthenticated()
        };
        builder.with_client_cert_verifier(
            verifier
                .build()
                .map_err(|e| TlsConfigError::Verifier(e.to_string()))?,
        )
    };
    Ok(builder.with_cert_resolver(cert_resolver))
}

/// Takes over what `from` says of anything but certificates, except the two
/// fields our oldest rustls or our features lack, `max_tls13_tickets` and
/// `require_ems`: [`TlsServerConfig::is_plain`] finds those. What it says of
/// sessions has no effect ([`resume_nothing`]) and stays behind.
fn keep_settings(config: &mut ServerConfig, from: &ServerConfig) {
    config.ignore_client_order = from.ignore_client_order;
    config.max_fragment_size = from.max_fragment_size;
    config.alpn_protocols = from.alpn_protocols.clone();
    config.key_log = from.key_log.clone();
    config.enable_secret_extraction = from.enable_secret_extraction;
    config.max_early_data_size = from.max_early_data_size;
    config.send_half_rtt_data = from.send_half_rtt_data;
    config.time_provider = from.time_provider.clone();
    config.cert_compressors = from.cert_compressors.clone();
    config.cert_compression_cache = from.cert_compression_cache.clone();
    config.cert_decompressors = from.cert_decompressors.clone();
}

/// The file a keychain variable names and the password to open it with.
///
/// pvxs `ossl.cpp:223-229` (`tls` `b3a10bf0`) takes the password from the
/// value itself; the `*_TLS_KEYCHAIN_PASSWORD` variables are ours, for a value
/// that has none.
fn keychain_spec(
    value: impl AsRef<OsStr>,
    password_variable: fn() -> Option<OsString>,
) -> (PathBuf, Option<OsString>) {
    let (path, inline_password) = crate::config::env::split_keychain_spec(value);
    (path, inline_password.or_else(password_variable))
}

/// Load a client-side TLS configuration from environment variables.
///
/// `EPICS_PVA_TLS_KEYCHAIN` gives the root CAs to verify servers with and, if
/// it holds a private key, the certificate to show a server that asks for
/// one. If that certificate is a CA's, or for servers only, a warning says so
/// and none is shown; one that has expired is not shown either, with an error
/// on the console. `EPICS_PVA_TLS_CA_KEYCHAIN`, which pvxs does not
/// have, names further root CAs.
///
/// Returns `Ok(None)` when both are unset or empty, or TLS is explicitly
/// disabled. So it does, with a warning, for an `EPICS_PVA_TLS_KEYCHAIN` that
/// loads but leaves the client without a root CA to verify a server with.
pub fn load_client_config() -> Result<Option<TlsClientConfig>, TlsConfigError> {
    let spec = |value| keychain_spec(value, crate::config::env::client_tls_keychain_password);
    let keychain = crate::config::env::client_tls_keychain().map(spec);
    let ca_keychain = crate::config::env::client_tls_ca_keychain().map(spec);
    if keychain.is_none() && ca_keychain.is_none() {
        return Ok(None);
    }
    client_config(keychain, ca_keychain)
}

fn client_config(
    keychain: Option<(PathBuf, Option<OsString>)>,
    ca_keychain: Option<(PathBuf, Option<OsString>)>,
) -> Result<Option<TlsClientConfig>, TlsConfigError> {
    let mut trust_roots = RootCertStore::empty();
    if let Some((path, password)) = ca_keychain {
        let certs = load_ca_certs(&path, password.as_deref())?;
        let ca_certs = CaCerts::sort(&path, certs);
        if ca_certs.roots.is_empty() {
            return Err(TlsConfigError::Verifier(ca_certs.no_root(&path, "server")));
        }
        trust_roots.roots.extend(ca_certs.roots.roots);
    }
    let mut identity = None;
    let mut sent_along = Vec::new();
    if let Some((path, password)) = keychain {
        // The keychain of everything on a host. It must not keep the clients
        // from the servers without TLS.
        let warn = |what: &str, why: std::fmt::Arguments<'_>| {
            pvxs_log::log(
                pvxs_log::CLIENT_SETUP,
                pvxs_log::Level::Warn,
                format_args!("{what} : {SHARED_TLS_KEYCHAIN}: {why}"),
            );
        };
        let Keychain {
            identity: own,
            mut others,
        } = load_keychain(&path, password.as_deref(), true)?;
        let mut not_shown = None;
        if let Some(own) = own {
            match validate_leaf_cert(&own.leaf, &path, true) {
                Ok(()) => identity = Some(own),
                Err(e @ TlsConfigError::LeafEkuForbidsRole { .. }) => not_shown = Some(e),
                Err(e @ TlsConfigError::LeafIsCa(_)) => {
                    not_shown = Some(e);
                    others.push(own.leaf);
                }
                Err(e) => return Err(e),
            }
        }
        let ca_certs = CaCerts::sort(&path, others);
        if trust_roots.is_empty() && ca_certs.roots.is_empty() {
            warn(
                "Unable to setup TLS.  Disabled for client",
                format_args!("{}", ca_certs.no_root(&path, "server")),
            );
            return Ok(None);
        }
        if let Some(e) = not_shown {
            warn(
                "Servers are shown no client certificate",
                format_args!("{e}"),
            );
        }
        if let Some(own) = &identity
            && let Err(e) = ca_certs.admit(
                &own.leaf,
                SHARED_TLS_KEYCHAIN,
                &path,
                pvxs_log::CLIENT_SETUP,
            )
        {
            pvxs_log::log(
                pvxs_log::CLIENT_SETUP,
                pvxs_log::Level::Err,
                format_args!("Servers are shown no client certificate : {e}"),
            );
            identity = None;
        }
        sent_along = ca_certs.all;
        trust_roots.roots.extend(ca_certs.roots.roots);
    }

    let trust_roots = Arc::new(trust_roots);
    let provider = crypto_provider();
    let verifier = SiteServerVerifier {
        trust_roots: trust_roots.clone(),
        supported: provider.signature_verification_algorithms,
    };
    let builder = ClientConfig::builder_with_provider(provider)
        .with_safe_default_protocol_versions()?
        .dangerous()
        .with_custom_certificate_verifier(Arc::new(verifier));
    let mut config = match identity {
        Some(Identity { leaf, key }) => {
            let chain = std::iter::once(leaf).chain(sent_along).collect();
            builder.with_client_auth_cert(chain, key)?
        }
        None => builder.with_no_client_auth(),
    };
    if let Some(key_log) = ssl_key_log() {
        config.key_log = key_log;
    }

    Ok(Some(TlsClientConfig {
        config: Arc::new(config),
        trust_roots,
    }))
}

/// Verifies a server for a client on the environment's keychain. As in pvxs,
/// the chain to a trusted root decides, because a site's certificates need
/// not say where their server runs. One that lists IP addresses is held to
/// them.
#[derive(Debug)]
struct SiteServerVerifier {
    trust_roots: Arc<RootCertStore>,
    supported: WebPkiSupportedAlgorithms,
}

impl ServerCertVerifier for SiteServerVerifier {
    fn verify_server_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        intermediates: &[CertificateDer<'_>],
        server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        now: UnixTime,
    ) -> Result<ServerCertVerified, rustls::Error> {
        let cert = ParsedCertificate::try_from(end_entity)?;
        verify_server_cert_signed_by_trust_anchor(
            &cert,
            &self.trust_roots,
            intermediates,
            now,
            self.supported.all,
        )?;
        match server_name {
            ServerName::IpAddress(dialled) => {
                let dialled = IpAddr::from(*dialled).to_canonical();
                let listed = listed_ips(end_entity)?;
                if !listed.is_empty() && !listed.contains(&Ok(dialled)) {
                    return Err(CertificateError::NotValidForNameContext {
                        expected: ServerName::IpAddress(dialled.into()),
                        presented: listed
                            .into_iter()
                            .map(|ip| {
                                ip.map_or_else(|raw| format!("{raw:02x?}"), |ip| ip.to_string())
                            })
                            .collect(),
                    }
                    .into());
                }
            }
            name => verify_server_name(&cert, name)?,
        }
        Ok(ServerCertVerified::assertion())
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls12_signature(message, cert, dss, &self.supported)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls13_signature(message, cert, dss, &self.supported)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.supported.supported_schemes()
    }
}

/// The IP addresses in a certificate's subjectAltName, `Err` for one that is
/// neither IPv4 nor IPv6.
fn listed_ips(cert: &CertificateDer<'_>) -> Result<Vec<Result<IpAddr, Vec<u8>>>, CertificateError> {
    let (_, cert) =
        x509_parser::parse_x509_certificate(cert).map_err(|_| CertificateError::BadEncoding)?;
    let names = cert
        .subject_alternative_name()
        .map_err(|_| CertificateError::BadEncoding)?;
    let names = names.iter().flat_map(|names| &names.value.general_names);
    Ok(names
        .filter_map(|name| match name {
            GeneralName::IPAddress(raw) => Some(
                <[u8; 4]>::try_from(*raw)
                    .map(IpAddr::from)
                    .or_else(|_| <[u8; 16]>::try_from(*raw).map(IpAddr::from))
                    .map(|ip| ip.to_canonical())
                    .map_err(|_| raw.to_vec()),
            ),
            _ => None,
        })
        .collect())
}

// ─── Keychain loading (PEM or PKCS#12) ──────────────────────────────────

/// A loaded keychain, split the way pvxs's `PKCS12_parse` splits one.
#[derive(Debug)]
struct Keychain {
    /// `None` for a keychain without a private key: a list of CAs to trust.
    identity: Option<Identity>,
    /// Every certificate but the leaf.
    others: Vec<CertificateDer<'static>>,
}

#[derive(Debug)]
struct Identity {
    /// The certificate `key` belongs to.
    leaf: CertificateDer<'static>,
    key: PrivateKeyDer<'static>,
}

/// A PKCS#12 `localKeyID`, which a certificate shares with its private key.
type LocalKeyId = Option<Vec<u8>>;

/// What a keychain file holds, in its order.
#[derive(Default)]
struct Contents {
    certs: Vec<(CertificateDer<'static>, LocalKeyId)>,
    /// The first key; there is one identity to a keychain.
    key: Option<(PrivateKeyDer<'static>, LocalKeyId)>,
}

impl Contents {
    fn into_keychain(self, path: &Path, is_client: bool) -> Result<Keychain, TlsConfigError> {
        let Contents { certs, key } = self;
        if certs.is_empty() {
            return Err(TlsConfigError::NoCert(path.to_path_buf()));
        }
        let leaf = match &key {
            Some((key, id)) => {
                // rustls makes no configuration with one that it cannot parse,
                // such as one of X.509 version 1.
                let usable = |cert: &CertificateDer<'_>| {
                    validate_leaf_cert(cert, path, is_client).is_ok()
                        && ParsedCertificate::try_from(cert).is_ok()
                };
                let leaf = leaf_index(&certs, &public_key(key)?, id, usable, unix_now());
                Some(leaf.ok_or_else(|| TlsConfigError::LeafInvalid {
                    path: path.to_path_buf(),
                    reason: "no certificate is for its private key".to_string(),
                })?)
            }
            None => None,
        };
        let mut others: Vec<_> = certs.into_iter().map(|(cert, _)| cert).collect();
        let identity = leaf.zip(key).map(|(leaf, (key, _))| Identity {
            leaf: others.remove(leaf),
            key,
        });
        Ok(Keychain { identity, others })
    }
}

/// The DER `SubjectPublicKeyInfo` of a private key.
fn public_key(key: &PrivateKeyDer<'static>) -> Result<Vec<u8>, rustls::Error> {
    let key = crypto_provider()
        .key_provider
        .load_private_key(key.clone_key())?;
    key.public_key()
        .map(|spki| spki.to_vec())
        .ok_or_else(|| rustls::Error::General("private key without a public key".to_string()))
}

/// The first certificate for the public key, as `PKCS12_parse` takes it
/// (`X509_check_private_key`), unless another one for that key has the key's
/// `localKeyID`.
///
/// If that one has expired at `now`, another takes its place that is valid, as
/// after a renewal: one that is `usable` and leads to a root in the file or,
/// since who trusted the first one trusts it, has the same issuer. Of several,
/// one that leads to a root, then one with the key's `localKeyID`, then the one
/// that ends last. One that is not valid yet keeps its place: `now` may be
/// behind, and the choice lasts beyond it.
fn leaf_index(
    certs: &[(CertificateDer<'static>, LocalKeyId)],
    public_key: &[u8],
    key_id: &LocalKeyId,
    usable: impl Fn(&CertificateDer<'_>) -> bool,
    now: i64,
) -> Option<usize> {
    let parsed = |index: usize| Some(X509Certificate::from_der(&certs[index].0).ok()?.1);
    let has_id = |index: usize| key_id.is_some() && certs[index].1 == *key_id;
    let for_key: Vec<_> = (0..certs.len())
        .filter_map(|index| Some((index, parsed(index)?)))
        .filter(|(_, cert)| cert.public_key().raw == public_key)
        .collect();
    let (first, cert) = for_key
        .iter()
        .find(|(index, _)| has_id(*index))
        .or(for_key.first())?;
    if expired_on(cert, now).is_none() {
        return Some(*first);
    }
    let renewed = for_key.iter().filter_map(|(index, renewed)| {
        let is_valid =
            expired_on(renewed, now).is_none() && not_valid_before(renewed, now).is_none();
        if !is_valid || !usable(&certs[*index].0) {
            return None;
        }
        let cas: Vec<_> = (0..certs.len())
            .filter(|ca| ca != index)
            .filter_map(parsed)
            .filter(|ca| is_ca(ca, is_self_signed(ca)))
            .collect();
        let has_root = Chain::of(renewed, &cas, now).root;
        let end = renewed.validity().not_after.timestamp();
        (has_root || have_one_issuer(renewed, cert))
            .then(|| (has_root, has_id(*index), end, Reverse(*index)))
    });
    let renewed = renewed.max().map(|(.., Reverse(index))| index);
    Some(renewed.unwrap_or(*first))
}

/// The certificates a keychain holds beside its leaf, sorted as pvxs
/// `ossl.cpp:287-326` (`tls` `b3a10bf0`) sorts them.
struct CaCerts {
    /// Every CA, for the chain sent to the peer.
    all: Vec<CertificateDer<'static>>,
    /// The self-signed ones. An intermediate must not be here: whoever it
    /// signed would be let in without the root's owner having a say.
    roots: RootCertStore,
    /// Which certificates are not in `roots`, and why.
    not_roots: Vec<String>,
}

impl CaCerts {
    fn sort(path: &Path, certs: Vec<CertificateDer<'static>>) -> Self {
        let mut all = Vec::new();
        let mut roots = RootCertStore::empty();
        let mut not_roots = Vec::new();
        for der in certs {
            let Ok((_, cert)) = x509_parser::parse_x509_certificate(&der) else {
                tracing::warn!(?path, "ignoring a certificate that does not parse");
                not_roots.push("one certificate does not parse".to_string());
                continue;
            };
            let (subject, issuer) = (cert.subject(), cert.issuer());
            let self_signed = is_self_signed(&cert);
            if !is_ca(&cert, self_signed) {
                tracing::warn!(?path, %subject, "ignoring a non-CA certificate");
                let but = if self_signed { "self-signed, but " } else { "" };
                not_roots.push(format!("{subject} is {but}not a CA certificate"));
                continue;
            }
            if !self_signed {
                not_roots.push(format!("{subject} is a CA certificate signed by {issuer}"));
            } else if let Err(error) = roots.add(der.clone()) {
                tracing::warn!(?path, %subject, %error, "root CA not usable");
                not_roots.push(format!("{subject} is not usable: {error}"));
            }
            all.push(der);
        }
        Self {
            all,
            roots,
            not_roots,
        }
    }

    /// What is wrong with `path` for whoever needs a root to verify `peer`.
    fn no_root(&self, path: &Path, peer: &str) -> String {
        let mut wrong = format!(
            "\"{}\" has no root CA certificate to verify a {peer} with",
            path.display()
        );
        if !self.not_roots.is_empty() {
            wrong += &format!(": {}", self.not_roots.join("; "));
        }
        wrong
    }

    /// The one gate between an own certificate and the peers it is shown to.
    /// An error for one that every peer refuses; a line on the console for one
    /// that some do.
    fn admit(
        &self,
        leaf: &CertificateDer<'_>,
        variable: &'static str,
        path: &Path,
        log: &'static str,
    ) -> Result<(), TlsConfigError> {
        match self.standing(leaf, unix_now()) {
            Standing::Good => Ok(()),
            Standing::Doubtful(why) => {
                pvxs_log::log(
                    log,
                    pvxs_log::Level::Err,
                    format_args!("{variable}: keychain \"{}\": {why}", path.display()),
                );
                Ok(())
            }
            Standing::OutOfDate(reason) => Err(TlsConfigError::OutOfDate {
                variable,
                path: path.to_path_buf(),
                reason,
            }),
        }
    }

    /// What peers make of `leaf`, judged by dates, names and key ids alone:
    /// webpki also refuses certificates that OpenSSL's peers accept.
    fn standing(&self, leaf: &CertificateDer<'_>, now: i64) -> Standing {
        let Ok((_, leaf)) = x509_parser::parse_x509_certificate(leaf) else {
            return Standing::Good;
        };
        let own = format!("its certificate {}", leaf.subject());
        if let Some(when) = expired_on(&leaf, now) {
            return Standing::OutOfDate(format!("{own} {when}"));
        }
        // Ahead of its issuers: a clock that is not set makes them early too.
        if let Some(when) = not_valid_before(&leaf, now) {
            return Standing::Doubtful(format!(
                "{own} {when}: only peers whose clock is past that date accept it"
            ));
        }
        // It is its own root, which a peer has or has not.
        if is_self_signed(&leaf) {
            return Standing::Good;
        }
        let certs: Vec<_> = self
            .all
            .iter()
            .filter_map(|der| Some(x509_parser::parse_x509_certificate(der).ok()?.1))
            .collect();
        let chain = Chain::of(&leaf, &certs, now);
        if chain.root {
            return Standing::Good;
        }
        if !chain.old_roots.is_empty() {
            return Standing::Doubtful(format!(
                "{own} leads to {}: pvxs refuses it, and only peers that hold a newer root \
                 of that name, or do not look at a root's dates, accept it",
                chain.old_roots.join(" and ")
            ));
        }
        if !chain.missing.is_empty() {
            // Without a root in the file it is the usual one, whose root the
            // peers have. With one, it may be an intermediate left out, or a
            // site with one CA for its servers and another for its clients.
            if self.roots.is_empty() {
                return Standing::Good;
            }
            let issuer = chain.missing.join(" or ");
            return Standing::Doubtful(format!(
                "{own} leads to no root in the file, which has no CA certificate of {issuer}: \
                 only peers that already hold {issuer} accept this certificate; \
                 add the certificate of {issuer} to the file if it is an intermediate"
            ));
        }
        if chain.out_of_date.is_empty() {
            return Standing::Good;
        }
        Standing::Doubtful(format!(
            "{own} leads to its root through {}: only peers that already hold another \
             certificate of that CA accept this certificate",
            chain.out_of_date.join(" and ")
        ))
    }
}

/// What the peers will make of an own certificate, as far as its keychain
/// tells.
#[derive(Debug, PartialEq)]
enum Standing {
    Good,
    /// Accepted only by peers that hold more of its chain than the keychain,
    /// or have another time.
    Doubtful(String),
    /// Expired, so that every peer refuses it.
    OutOfDate(String),
}

/// Where the ways up from a certificate end.
#[derive(Default)]
struct Chain {
    /// One at a root.
    root: bool,
    /// Roots that are out of date, and since when. webpki does not look at
    /// that, OpenSSL does.
    old_roots: Vec<String>,
    /// Issuers that are not among the certificates.
    missing: Vec<String>,
    /// Certificates that are out of date, and since when.
    out_of_date: Vec<String>,
}

impl Chain {
    fn of(leaf: &X509Certificate<'_>, certs: &[X509Certificate<'_>], now: i64) -> Self {
        let mut ends = Self::default();
        let mut seen = vec![false; certs.len()];
        let mut below = vec![leaf];
        while let Some(cert) = below.pop() {
            let mut issuers = (0..certs.len())
                .filter(|&i| may_have_issued(&certs[i], cert))
                .peekable();
            let issuer = cert.issuer().to_string();
            if issuers.peek().is_none() && !ends.missing.contains(&issuer) {
                ends.missing.push(issuer);
            }
            for i in issuers {
                let issuer = &certs[i];
                if std::mem::replace(&mut seen[i], true) {
                    continue;
                }
                let old = expired_on(issuer, now)
                    .or_else(|| not_valid_before(issuer, now))
                    .map(|when| format!("{}, which {when}", issuer.subject()));
                match (is_self_signed(issuer), old) {
                    (true, None) => ends.root = true,
                    (true, Some(old)) => ends.old_roots.push(old),
                    (false, None) => below.push(issuer),
                    (false, Some(old)) => ends.out_of_date.push(old),
                }
            }
        }
        ends
    }
}

/// The time as rustls takes it to a certificate's dates. A clock before 1970
/// has not been set yet.
fn unix_now() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |now| now.as_secs() as i64)
}

fn expired_on(cert: &X509Certificate<'_>, now: i64) -> Option<String> {
    let end = cert.validity().not_after;
    (now > end.timestamp()).then(|| format!("expired on {}", date(end)))
}

fn not_valid_before(cert: &X509Certificate<'_>, now: i64) -> Option<String> {
    let start = cert.validity().not_before;
    (now < start.timestamp()).then(|| {
        let clock = ASN1Time::from_timestamp(now).map_or_else(|_| now.to_string(), date);
        format!(
            "is not valid before {}, and this host's clock, which may be wrong, says {clock}",
            date(start)
        )
    })
}

fn date(time: ASN1Time) -> String {
    time.to_rfc2822().unwrap_or_else(|_| time.to_string())
}

/// OpenSSL's `EXFLAG_SS`. The key ids tell a root from a rollover
/// certificate, which has the root's name on both ends but another signer.
fn is_self_signed(cert: &X509Certificate<'_>) -> bool {
    may_have_issued(cert, cert)
}

/// OpenSSL's `X509_check_issued`, less its key usage: by the names and, where
/// both certificates have one, the key id.
fn may_have_issued(issuer: &X509Certificate<'_>, cert: &X509Certificate<'_>) -> bool {
    let own = key_id(issuer, &OID_X509_EXT_SUBJECT_KEY_IDENTIFIER);
    let signer = key_id(cert, &OID_X509_EXT_AUTHORITY_KEY_IDENTIFIER);
    issuer.subject().as_raw() == cert.issuer().as_raw()
        && (own.is_none() || signer.is_none() || own == signer)
}

/// By the name and, where both certificates have one, the key id.
fn have_one_issuer(a: &X509Certificate<'_>, b: &X509Certificate<'_>) -> bool {
    let [of_a, of_b] = [a, b].map(|cert| key_id(cert, &OID_X509_EXT_AUTHORITY_KEY_IDENTIFIER));
    a.issuer().as_raw() == b.issuer().as_raw() && (of_a.is_none() || of_b.is_none() || of_a == of_b)
}

fn key_id<'a>(cert: &'a X509Certificate<'_>, oid: &Oid<'_>) -> Option<&'a [u8]> {
    let ext = cert.get_extension_unique(oid).ok().flatten()?;
    match ext.parsed_extension() {
        ParsedExtension::SubjectKeyIdentifier(id) => Some(id.0),
        ParsedExtension::AuthorityKeyIdentifier(id) => id.key_identifier.as_ref().map(|id| id.0),
        _ => None,
    }
}

/// OpenSSL's `X509_check_ca`, less its Netscape extension.
fn is_ca(cert: &X509Certificate<'_>, self_signed: bool) -> bool {
    let may_sign = cert
        .key_usage()
        .ok()
        .flatten()
        .map(|usage| usage.value.key_cert_sign());
    match cert.basic_constraints() {
        Ok(Some(basic)) => basic.value.ca && may_sign != Some(false),
        Ok(None) => may_sign.unwrap_or(self_signed && cert.version() == X509Version::V1),
        Err(_) => false,
    }
}

/// `is_client` says whom the keychain is to identify.
fn load_keychain(
    path: &Path,
    password: Option<&OsStr>,
    is_client: bool,
) -> Result<Keychain, TlsConfigError> {
    read_keychain(path, password, true)?.into_keychain(path, is_client)
}

/// The certificates of a keychain that identifies nobody.
fn load_ca_certs(
    path: &Path,
    password: Option<&OsStr>,
) -> Result<Vec<CertificateDer<'static>>, TlsConfigError> {
    let contents = read_keychain(path, password, false)?;
    Ok(contents.certs.into_iter().map(|(cert, _)| cert).collect())
}

/// Read `path` and parse it as either a PEM bundle or a PKCS#12
/// keychain. The format is auto-detected from the content: a file
/// containing a `-----BEGIN` marker is treated as PEM, anything else
/// is handed to the PKCS#12 parser. `password` is only consulted for
/// PKCS#12 input. Without `with_key` a private key is passed over, whether
/// or not it could be read.
fn read_keychain(
    path: &Path,
    password: Option<&OsStr>,
    with_key: bool,
) -> Result<Contents, TlsConfigError> {
    let mut file = File::open(path).map_err(|source| TlsConfigError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes)
        .map_err(|source| TlsConfigError::Io {
            path: path.to_path_buf(),
            source,
        })?;

    if is_pem(&bytes) {
        pem_contents(path, &bytes, with_key)
    } else {
        pkcs12_contents(path, &bytes, password, with_key)
    }
}

/// True iff `bytes` looks like PEM — i.e. contains a `-----BEGIN`
/// armour header. PKCS#12 / DER input is binary and never does.
fn is_pem(bytes: &[u8]) -> bool {
    // Scan for the literal marker; a PEM file may be prefixed with
    // comments or blank lines before the first block.
    bytes.windows(11).any(|w| w == b"-----BEGIN ")
}

fn pem_contents(path: &Path, bytes: &[u8], with_key: bool) -> Result<Contents, TlsConfigError> {
    use rustls_pemfile::Item;

    let refuse = |source| TlsConfigError::Pem {
        path: path.to_path_buf(),
        source,
    };
    let mut contents = Contents::default();
    let mut unread_key = None;
    for (label, section) in pem_sections(bytes) {
        let is_key = label.contains("PRIVATE KEY");
        if is_key && !with_key {
            continue;
        }
        let item = rustls_pemfile::read_one_from_slice(section).map_err(|e| refuse(e.into()))?;
        let key: PrivateKeyDer<'static> = match item.map(|(item, _)| item) {
            Some(Item::X509Certificate(cert)) => {
                contents.certs.push((cert, None));
                continue;
            }
            Some(Item::Pkcs1Key(key)) => key.into(),
            Some(Item::Pkcs8Key(key)) => key.into(),
            Some(Item::Sec1Key(key)) => key.into(),
            // `rustls_pemfile` has no name for the label, such as
            // `ENCRYPTED PRIVATE KEY`.
            None if is_key => {
                unread_key.get_or_insert(label);
                continue;
            }
            _ => continue,
        };
        contents.key.get_or_insert((key, None));
    }
    match unread_key {
        Some(label) if contents.key.is_none() => Err(refuse(std::io::Error::other(format!(
            "a key in the form {label:?} cannot be read"
        )))),
        _ => Ok(contents),
    }
}

/// The label of each section of a PEM file, and the file from there to the
/// next section.
fn pem_sections(bytes: &[u8]) -> Vec<(String, &[u8])> {
    const BEGIN: &[u8] = b"-----BEGIN ";
    let starts: Vec<usize> = (0..bytes.len())
        .filter(|&at| at == 0 || matches!(bytes[at - 1], b'\n' | b'\r'))
        .filter(|&at| bytes[at..].starts_with(BEGIN))
        .collect();
    let ends = starts.iter().skip(1).copied().chain([bytes.len()]);
    starts
        .iter()
        .zip(ends)
        .map(|(&start, end)| {
            let section = &bytes[start..end];
            let line = section[BEGIN.len()..]
                .split(|byte| matches!(byte, b'\n' | b'\r'))
                .next()
                .unwrap_or_default();
            let label = String::from_utf8_lossy(line);
            let label = label.trim_end_matches(|c: char| c == '-' || c.is_whitespace());
            (label.to_string(), section)
        })
        .collect()
}

/// PKCS#12 keychains, read as OpenSSL's `PKCS12_parse` does. The digest of
/// the MAC, the encryption of each `SafeContents` and that of each key bag
/// are each named by their own algorithm identifier, and a file may combine
/// them in any way.
#[cfg(feature = "pkcs12")]
mod pkcs12 {
    use std::ffi::OsStr;
    use std::path::Path;

    use der::asn1::{Any, ObjectIdentifier, OctetString, SetOfVec};
    use der::{Decode, Encode, Sequence};
    use rc_hmac::{EagerHash, Hmac, KeyInit as _, Mac as _};
    use rustls::pki_types::PrivateKeyDer;
    use spki::AlgorithmIdentifierOwned;

    use super::{Contents, LocalKeyId, TlsConfigError};

    const fn oid(dotted: &str) -> ObjectIdentifier {
        ObjectIdentifier::new_unwrap(dotted)
    }

    // RFC 5652
    const DATA: ObjectIdentifier = oid("1.2.840.113549.1.7.1");
    const ENCRYPTED_DATA: ObjectIdentifier = oid("1.2.840.113549.1.7.6");

    // RFC 7292 section 4.2 and PKCS#9
    const KEY_BAG: ObjectIdentifier = oid("1.2.840.113549.1.12.10.1.1");
    const SHROUDED_KEY_BAG: ObjectIdentifier = oid("1.2.840.113549.1.12.10.1.2");
    const CERT_BAG: ObjectIdentifier = oid("1.2.840.113549.1.12.10.1.3");
    const SAFE_CONTENTS_BAG: ObjectIdentifier = oid("1.2.840.113549.1.12.10.1.6");
    const X509_CERTIFICATE: ObjectIdentifier = oid("1.2.840.113549.1.9.22.1");
    const LOCAL_KEY_ID: ObjectIdentifier = oid("1.2.840.113549.1.9.21");

    const SHA1: ObjectIdentifier = oid("1.3.14.3.2.26");
    const SHA224: ObjectIdentifier = oid("2.16.840.1.101.3.4.2.4");
    const SHA256: ObjectIdentifier = oid("2.16.840.1.101.3.4.2.1");
    const SHA384: ObjectIdentifier = oid("2.16.840.1.101.3.4.2.2");
    const SHA512: ObjectIdentifier = oid("2.16.840.1.101.3.4.2.3");

    const PBE_SHA1_3DES: ObjectIdentifier = oid("1.2.840.113549.1.12.1.3");
    const PBE_SHA1_RC2_40: ObjectIdentifier = oid("1.2.840.113549.1.12.1.6");
    const PBES2: ObjectIdentifier = oid("1.2.840.113549.1.5.13");

    /// RFC 7292 section 4
    #[derive(Sequence)]
    struct Pfx {
        version: u8,
        auth_safe: ContentInfo,
        #[asn1(optional = "true")]
        mac_data: Option<MacData>,
    }

    /// RFC 5652 section 3
    #[derive(Sequence)]
    struct ContentInfo {
        content_type: ObjectIdentifier,
        #[asn1(context_specific = "0", tag_mode = "EXPLICIT", optional = "true")]
        content: Option<Any>,
    }

    #[derive(Sequence)]
    struct MacData {
        mac: DigestInfo,
        mac_salt: OctetString,
        /// `DEFAULT 1`
        #[asn1(optional = "true")]
        iterations: Option<u32>,
    }

    #[derive(Sequence)]
    struct DigestInfo {
        digest_algorithm: AlgorithmIdentifierOwned,
        digest: OctetString,
    }

    /// RFC 5652 section 8
    #[derive(Sequence)]
    struct EncryptedData {
        version: u8,
        enc_content_info: EncryptedContentInfo,
    }

    #[derive(Sequence)]
    struct EncryptedContentInfo {
        content_type: ObjectIdentifier,
        content_enc_alg: AlgorithmIdentifierOwned,
        #[asn1(context_specific = "0", tag_mode = "IMPLICIT", optional = "true")]
        encrypted_content: Option<OctetString>,
    }

    #[derive(Sequence)]
    struct SafeBag {
        bag_id: ObjectIdentifier,
        #[asn1(context_specific = "0", tag_mode = "EXPLICIT")]
        bag_value: Any,
        #[asn1(optional = "true")]
        bag_attributes: Option<SetOfVec<Attribute>>,
    }

    #[derive(Sequence, der::ValueOrd)]
    struct Attribute {
        oid: ObjectIdentifier,
        values: SetOfVec<Any>,
    }

    #[derive(Sequence)]
    struct CertBag {
        cert_id: ObjectIdentifier,
        #[asn1(context_specific = "0", tag_mode = "EXPLICIT")]
        cert_value: Any,
    }

    /// RFC 5958 section 3
    #[derive(Sequence)]
    struct EncryptedPrivateKeyInfo {
        encryption_algorithm: AlgorithmIdentifierOwned,
        encrypted_data: OctetString,
    }

    /// RFC 7292 appendix C, `pkcs-12PbeParams`
    #[derive(Sequence)]
    struct PbeParams {
        salt: OctetString,
        iterations: u32,
    }

    /// How a file has a key derived from the password.
    pub(super) enum Kdf {
        /// For what, and the iteration count.
        Iterated(&'static str, u32),
        Scrypt {
            n: u64,
            r: u16,
            p: u16,
        },
    }

    /// The steps the key derivations of one file take: iterations, and
    /// N * r * p of scrypt. The file sets them, and whoever wrote it need not
    /// have known the password.
    #[derive(Default)]
    pub(super) struct KdfSteps(u64);

    impl KdfSteps {
        const MAX: u64 = 10_000_000;
        /// OpenSSL's `SCRYPT_MAX_MEM`.
        const MAX_SCRYPT_MEMORY: u128 = 32 << 20;

        /// Count a derivation, or refuse it.
        pub(super) fn add(&mut self, kdf: Kdf) -> Result<(), String> {
            let (asked, steps) = match kdf {
                Kdf::Iterated(what, count) => {
                    (format!("{what} iteration count {count}"), count.into())
                }
                Kdf::Scrypt { n, r, p } => {
                    let asked = format!("scrypt N={n} r={r} p={p}");
                    let (r, p) = (u64::from(r), u64::from(p));
                    // As OpenSSL's `scrypt_alg`.
                    if r == 0
                        || p == 0
                        || n < 2
                        || !n.is_power_of_two()
                        || (r < 4 && n >= 1 << (16 * r))
                    {
                        return Err(format!("{asked} is not valid"));
                    }
                    let blocks = u128::from(n) + 2 + u128::from(p);
                    if 128 * u128::from(r) * blocks > Self::MAX_SCRYPT_MEMORY {
                        return Err(format!("{asked} needs more than 32 MiB of memory"));
                    }
                    (asked, n * r * p)
                }
            };
            self.0 += steps;
            if self.0 > Self::MAX {
                return Err(format!(
                    "{asked} brings the key derivation of the file to {} steps, over the {} allowed",
                    self.0,
                    Self::MAX
                ));
            }
            Ok(())
        }
    }

    /// A password in the two forms OpenSSL 3 reads it in. It is given out for
    /// one key derivation at a time, against what that costs.
    struct Password<'a> {
        /// The bytes PBES2 hands PBKDF2 (`PKCS5_v2_PBKDF2_keyivgen`).
        raw: &'a [u8],
        /// The BMPString the MAC and the PKCS#12 ciphers derive their keys
        /// from (`PKCS12_key_gen_utf8_ex`); `None` where `OPENSSL_utf82uni`
        /// fails.
        bmp: Option<Vec<u8>>,
        steps: KdfSteps,
    }

    impl Password<'_> {
        fn raw_for(&mut self, kdf: Kdf) -> Result<&[u8], String> {
            self.steps.add(kdf)?;
            Ok(self.raw)
        }

        fn bmp_for(&mut self, kdf: Kdf) -> Result<&[u8], String> {
            self.steps.add(kdf)?;
            self.bmp.as_deref().ok_or_else(|| {
                "keychain password has a code point above U+10FFFF, which has \
                 no PKCS#12 BMPString"
                    .to_string()
            })
        }
    }

    pub(super) fn load(
        path: &Path,
        bytes: &[u8],
        password: Option<&OsStr>,
        with_key: bool,
    ) -> Result<Contents, TlsConfigError> {
        let raw = password.unwrap_or_default().as_encoded_bytes();
        open(bytes, raw, with_key).map_err(|reason| TlsConfigError::Pkcs12 {
            path: path.to_path_buf(),
            reason,
        })
    }

    fn open(bytes: &[u8], raw_password: &[u8], with_key: bool) -> Result<Contents, String> {
        let pfx =
            Pfx::from_der(bytes).map_err(|e| format!("not a valid PKCS#12 structure: {e}"))?;
        if pfx.auth_safe.content_type != DATA {
            return Err(format!(
                "PKCS#12 authSafe is not id-data ({}): public-key protected \
                 keychains are not supported",
                pfx.auth_safe.content_type
            ));
        }
        let auth_safe = pfx
            .auth_safe
            .content
            .ok_or("PKCS#12 authSafe has no content")?
            .decode_as::<OctetString>()
            .map_err(|e| format!("authSafe content decode failed: {e}"))?;
        let mut password = authenticate(pfx.mac_data.as_ref(), auth_safe.as_bytes(), raw_password)?;

        let safes = Vec::<ContentInfo>::from_der(auth_safe.as_bytes())
            .map_err(|e| format!("AuthenticatedSafe decode failed: {e}"))?;
        let mut contents = Contents::default();
        for safe in &safes {
            let Some(content) = &safe.content else {
                continue;
            };
            let safe_contents = match safe.content_type {
                DATA => content
                    .decode_as::<OctetString>()
                    .map_err(|e| format!("data SafeContents decode failed: {e}"))?
                    .into_bytes()
                    .into_vec(),
                ENCRYPTED_DATA => {
                    let encrypted = content
                        .decode_as::<EncryptedData>()
                        .map_err(|e| format!("EncryptedData decode failed: {e}"))?
                        .enc_content_info;
                    let ciphertext = encrypted
                        .encrypted_content
                        .ok_or("EncryptedData has no encryptedContent")?;
                    decrypt(
                        &encrypted.content_enc_alg,
                        ciphertext.as_bytes(),
                        &mut password,
                    )?
                }
                other => return Err(format!("unsupported PKCS#12 SafeContents type {other}")),
            };
            for bag in Vec::<SafeBag>::from_der(&safe_contents)
                .map_err(|e| format!("SafeContents decode failed: {e}"))?
            {
                if !with_key && matches!(bag.bag_id, KEY_BAG | SHROUDED_KEY_BAG) {
                    continue;
                }
                contents.take(&bag, &mut password)?;
            }
        }
        Ok(contents)
    }

    impl Contents {
        fn take(&mut self, bag: &SafeBag, password: &mut Password<'_>) -> Result<(), String> {
            let pkcs8 = match bag.bag_id {
                CERT_BAG => {
                    let cert = bag
                        .bag_value
                        .decode_as::<CertBag>()
                        .map_err(|e| format!("certBag decode failed: {e}"))?;
                    if cert.cert_id == X509_CERTIFICATE {
                        let der = cert
                            .cert_value
                            .decode_as::<OctetString>()
                            .map_err(|e| format!("certBag decode failed: {e}"))?;
                        self.certs
                            .push((der.into_bytes().into_vec().into(), local_key_id(bag)));
                    }
                    return Ok(());
                }
                KEY_BAG | SHROUDED_KEY_BAG if self.key.is_some() => return Ok(()),
                KEY_BAG => bag
                    .bag_value
                    .to_der()
                    .map_err(|e| format!("keyBag re-encode failed: {e}"))?,
                SHROUDED_KEY_BAG => {
                    let shrouded = bag
                        .bag_value
                        .decode_as::<EncryptedPrivateKeyInfo>()
                        .map_err(|e| format!("EncryptedPrivateKeyInfo decode failed: {e}"))?;
                    decrypt(
                        &shrouded.encryption_algorithm,
                        shrouded.encrypted_data.as_bytes(),
                        password,
                    )?
                }
                SAFE_CONTENTS_BAG => {
                    return Err("nested PKCS#12 SafeContents are not supported".to_string());
                }
                _ => return Ok(()),
            };
            self.key = Some((PrivateKeyDer::Pkcs8(pkcs8.into()), local_key_id(bag)));
            Ok(())
        }
    }

    fn local_key_id(bag: &SafeBag) -> LocalKeyId {
        let attributes = bag.bag_attributes.as_ref()?;
        let attribute = attributes.iter().find(|a| a.oid == LOCAL_KEY_ID)?;
        let id = attribute.values.iter().next()?.decode_as::<OctetString>();
        Some(id.ok()?.into_bytes().into_vec())
    }

    /// The password, in the form the MAC proves. To the PKCS#12 KDF an empty
    /// password and none are two passwords, and `PKCS12_parse` tries both.
    fn authenticate<'a>(
        mac: Option<&MacData>,
        auth_safe: &[u8],
        raw: &'a [u8],
    ) -> Result<Password<'a>, String> {
        let mut password = Password {
            raw,
            bmp: utf82uni_text(raw).map(|text| bmp_password(&text)),
            steps: KdfSteps::default(),
        };
        let Some(mac) = mac else {
            return Ok(password);
        };
        if mac_matches(mac, auth_safe, &mut password)? {
            return Ok(password);
        }
        if raw.is_empty() {
            password.bmp = Some(Vec::new());
            if mac_matches(mac, auth_safe, &mut password)? {
                return Ok(password);
            }
        }
        Err("MAC verification failed (wrong EPICS_PVA*_TLS_KEYCHAIN_PASSWORD?)".to_string())
    }

    fn mac_matches(
        mac: &MacData,
        data: &[u8],
        password: &mut Password<'_>,
    ) -> Result<bool, String> {
        let matches = match mac.mac.digest_algorithm.oid {
            SHA1 => hmac_matches::<rc_sha1::Sha1>,
            SHA224 => hmac_matches::<rc_sha2::Sha224>,
            SHA256 => hmac_matches::<rc_sha2::Sha256>,
            SHA384 => hmac_matches::<rc_sha2::Sha384>,
            SHA512 => hmac_matches::<rc_sha2::Sha512>,
            other => return Err(format!("unsupported PKCS#12 MAC digest {other}")),
        };
        let iterations = mac.iterations.unwrap_or(1);
        let password = password.bmp_for(Kdf::Iterated("MAC", iterations))?;
        Ok(matches(mac, iterations, data, password))
    }

    /// The HMAC under a key from RFC 7292 appendix B.2. That key is as long
    /// as the digest, so the KDF's first block is all of it.
    fn hmac_matches<D: EagerHash>(
        mac: &MacData,
        iterations: u32,
        data: &[u8],
        password: &[u8],
    ) -> bool {
        const MAC_KEY: u8 = 3;
        let block = D::block_size();
        let fill = |bytes: &[u8]| -> Vec<u8> {
            let len = bytes.len().next_multiple_of(block);
            bytes.iter().copied().cycle().take(len).collect()
        };
        let mut key = D::new()
            .chain_update(vec![MAC_KEY; block])
            .chain_update(fill(mac.mac_salt.as_bytes()))
            .chain_update(fill(password))
            .finalize();
        for _ in 1..iterations {
            key = D::digest(&key);
        }
        let mut hmac = Hmac::<D>::new_from_slice(&key).expect("HMAC takes a key of any length");
        hmac.update(data);
        hmac.verify_slice(mac.mac.digest.as_bytes()).is_ok()
    }

    fn decrypt(
        algorithm: &AlgorithmIdentifierOwned,
        ciphertext: &[u8],
        password: &mut Password<'_>,
    ) -> Result<Vec<u8>, String> {
        let cipher = match algorithm.oid {
            PBES2 => return decrypt_pbes2(algorithm, ciphertext, password),
            PBE_SHA1_3DES => p12::AlgorithmIdentifier::PbeWithSHAAnd3KeyTripleDESCBC,
            PBE_SHA1_RC2_40 => p12::AlgorithmIdentifier::PbewithSHAAnd40BitRC2CBC,
            other => return Err(format!("unsupported PKCS#12 bag encryption {other}")),
        };
        let params = algorithm
            .parameters
            .as_ref()
            .ok_or("PKCS#12 bag encryption without parameters")?
            .decode_as::<PbeParams>()
            .map_err(|e| format!("PKCS#12 bag encryption parameters decode failed: {e}"))?;
        let password = password.bmp_for(Kdf::Iterated("bag encryption", params.iterations))?;
        cipher(p12::Pkcs12PbeParams {
            salt: params.salt.into_bytes().into_vec(),
            iterations: params.iterations.into(),
        })
        .decrypt_pbe(ciphertext, password)
        .ok_or_else(|| "PKCS#12 bag decryption failed (wrong password?)".to_string())
    }

    fn decrypt_pbes2(
        algorithm: &AlgorithmIdentifierOwned,
        ciphertext: &[u8],
        password: &mut Password<'_>,
    ) -> Result<Vec<u8>, String> {
        let scheme = algorithm
            .to_der()
            .and_then(|der| pkcs5::EncryptionScheme::from_der(&der))
            .map_err(|e| format!("unsupported PBES2 bag encryption: {e}"))?;
        let kdf = match scheme.pbes2().map(|params| &params.kdf) {
            Some(pkcs5::pbes2::Kdf::Pbkdf2(params)) => {
                Kdf::Iterated("PBKDF2", params.iteration_count)
            }
            Some(pkcs5::pbes2::Kdf::Scrypt(params)) => Kdf::Scrypt {
                n: params.cost_parameter,
                r: params.block_size,
                p: params.parallelization,
            },
            _ => return Err("unsupported PBES2 key derivation".to_string()),
        };
        scheme
            .decrypt(password.raw_for(kdf)?, ciphertext)
            .map_err(|e| format!("PBES2 bag decryption failed (wrong password?): {e}"))
    }

    /// The text `OPENSSL_utf82uni` (`p12_utl.c:81-111`) makes the BMPString
    /// of: bytes that are not UTF-8 are Latin-1, one character per byte
    /// (`OPENSSL_asc2uni`). `UTF8_getc` decodes any F0-F7 lead with three
    /// continuation bytes, and above U+10FFFF `utf82uni` returns NULL instead
    /// of falling back.
    pub(super) fn utf82uni_text(bytes: &[u8]) -> Option<String> {
        let e = match std::str::from_utf8(bytes) {
            Ok(text) => return Some(text.to_owned()),
            Err(e) => e,
        };
        let beyond_utf16 = match bytes[e.valid_up_to()..] {
            [lead @ 0xf4..=0xf7, b1, b2, b3, ..] => {
                [b1, b2, b3].iter().all(|b| b & 0xc0 == 0x80) && (lead > 0xf4 || b1 >= 0x90)
            }
            _ => false,
        };
        (!beyond_utf16).then(|| bytes.iter().map(|&b| char::from(b)).collect())
    }

    /// UTF-16BE with a NUL terminator.
    pub(super) fn bmp_password(password: &str) -> Vec<u8> {
        let mut bytes: Vec<u8> = password
            .encode_utf16()
            .flat_map(|c| c.to_be_bytes())
            .collect();
        bytes.push(0);
        bytes.push(0);
        bytes
    }
}

#[cfg(feature = "pkcs12")]
use pkcs12::load as pkcs12_contents;

#[cfg(not(feature = "pkcs12"))]
fn pkcs12_contents(
    path: &Path,
    _bytes: &[u8],
    _password: Option<&OsStr>,
    _with_key: bool,
) -> Result<Contents, TlsConfigError> {
    Err(TlsConfigError::Pkcs12Disabled(path.to_path_buf()))
}

// ─── X.509 identity → authorization credentials ─────────────────────────

/// The credential type itself lives in [`crate::auth::x509`] so that a build
/// without the `tls` feature can still name a peer's authorization identity
/// without linking rustls. Only the *chain → credentials* mapping below
/// needs the TLS types, and so only that stays here.
pub use crate::auth::x509::X509Credentials;

/// Extract the subject CommonName from a DER-encoded X.509 certificate.
/// Returns `None` when the cert fails to parse, carries no CN RDN, or the
/// CN is not a usable account name (empty or containing an embedded NUL).
///
/// The usability rejection mirrors pvxs `SSLContext::commonName()`
/// (pvxs @b16b945), which rejects BOTH an embedded NUL and a
/// `len <= 0` CN. `attr.as_str()` returns the CN's raw `ASN1_STRING`
/// bytes and a NUL is valid UTF-8, so a CN such as `admin\0.evil` would
/// otherwise become a Rust `String` that downstream ACF matching/logging
/// treats inconsistently — the NUL-prefix identity-confusion class
/// (CVE-2009-2408); an empty CN would map to an empty account. Neither is
/// a legitimate account, so we drop it (leaving the credential unset)
/// rather than map it to an account. The leaf `account` and the root-CA
/// `authority` both take [`usable_common_name`], so the rejection holds for
/// both by construction.
fn subject_common_name(der: &[u8]) -> Option<String> {
    let (_, cert) = x509_parser::parse_x509_certificate(der).ok()?;
    usable_common_name(cert.subject())
}

fn usable_common_name(name: &x509_parser::x509::X509Name<'_>) -> Option<String> {
    name.iter_common_name()
        .next()
        .and_then(|attr| attr.as_str().ok())
        .filter(|s| !s.is_empty() && !s.contains('\0'))
        .map(|s| s.to_string())
}

/// Validate a freshly-loaded keychain leaf certificate the way pvxs
/// `ossl.cpp:255-266` (`tls` `b3a10bf0`) does before installing it as the
/// local TLS identity, a config-time fail-fast sanity check:
///
/// - **Reject a CA certificate** presented as the end-entity (pvxs
///   `flags & EXFLAG_CA` → "Found CA Certificate when End Entity
///   expected"). x509-parser surfaces this as `basicConstraints.ca`.
/// - **Require `extendedKeyUsage` to permit the SSL role** (pvxs reads
///   `X509_get_extended_key_usage` and rejects when the role bit is
///   absent: `XKU_SSL_SERVER` for a server identity, `XKU_SSL_CLIENT`
///   for a client identity). Two OpenSSL semantics matched exactly:
///   - An **absent** EKU extension is ACCEPTED. OpenSSL's
///     `X509_get_extended_key_usage` returns `UINT32_MAX` (all usages)
///     when the extension is missing, so `kusage & XKU_SSL_*` is
///     non-zero. Here `extended_key_usage()` returns `Ok(None)` for that
///     case, which we treat as "no restriction → accept".
///   - `anyExtendedKeyUsage` does NOT satisfy the role. OpenSSL maps it
///     to `XKU_ANYEKU` only, never to the SSL_CLIENT/SSL_SERVER bits, so
///     pvxs rejects an any-only EKU. We check `server_auth`/`client_auth`
///     alone, not `any`.
///
/// `is_client` selects the required role (`true` = client identity).
/// rustls/webpki validates the PEER's certificate at handshake but never
/// the locally-loaded own leaf, so without this check a misissued CA or
/// wrong-EKU cert installed as the local identity is silently accepted at
/// config time and only fails (if at all) as a peer-side handshake error.
fn validate_leaf_cert(
    leaf: &CertificateDer<'_>,
    path: &Path,
    is_client: bool,
) -> Result<(), TlsConfigError> {
    let (_, cert) = x509_parser::parse_x509_certificate(leaf.as_ref()).map_err(|e| {
        TlsConfigError::LeafInvalid {
            path: path.to_path_buf(),
            reason: e.to_string(),
        }
    })?;

    // pvxs `ossl.cpp:260` (`tls` `b3a10bf0`) — EXFLAG_CA: a CA cert is not a
    // valid end-entity identity. Absent basicConstraints ⇒ not a CA.
    let is_ca = cert
        .basic_constraints()
        .ok()
        .flatten()
        .map(|bc| bc.value.ca)
        .unwrap_or(false);
    if is_ca {
        return Err(TlsConfigError::LeafIsCa(path.to_path_buf()));
    }

    // pvxs `ossl.cpp:263-266` (`tls` `b3a10bf0`) — extendedKeyUsage must
    // permit the SSL role.
    // Absent EKU (`Ok(None)`) ⇒ accept (OpenSSL UINT32_MAX). A present
    // EKU must carry the specific role bit; anyExtendedKeyUsage alone
    // does not count (matches pvxs's literal XKU_SSL_* check).
    if let Some(eku) = cert.extended_key_usage().ok().flatten() {
        let permitted = if is_client {
            eku.value.client_auth
        } else {
            eku.value.server_auth
        };
        if !permitted {
            return Err(TlsConfigError::LeafEkuForbidsRole {
                path: path.to_path_buf(),
                role: if is_client {
                    "SSL Client"
                } else {
                    "SSL Server"
                },
            });
        }
    }
    Ok(())
}

impl TlsServerConfig {
    /// The identity a client's certificates prove, or `None` when they name
    /// no usable account. `chain` is what rustls's `peer_certificates()`
    /// gives once the handshake has verified it.
    pub fn peer_credentials(&self, chain: &[CertificateDer<'_>]) -> Option<X509Credentials> {
        credentials_of(
            chain,
            &self.trust_roots,
            self.config.crypto_provider(),
            KeyUsage::client_auth(),
        )
    }
}

impl TlsClientConfig {
    /// The identity a server's certificates prove; see
    /// [`TlsServerConfig::peer_credentials`].
    pub fn peer_credentials(&self, chain: &[CertificateDer<'_>]) -> Option<X509Credentials> {
        credentials_of(
            chain,
            &self.trust_roots,
            self.config.crypto_provider(),
            KeyUsage::server_auth(),
        )
    }
}

/// pvxs `SSLContext::fill_credentials`: the account is the leaf's
/// CommonName, the authority that of the root the leaf was verified
/// against.
///
/// rustls tells only which certificates the peer sent, and a peer may send
/// any it likes. The verified path is therefore built again, as rustls's own
/// verifier builds it; without one there is no authority.
fn credentials_of(
    chain: &[CertificateDer<'_>],
    trust_roots: &RootCertStore,
    provider: &CryptoProvider,
    usage: KeyUsage,
) -> Option<X509Credentials> {
    let (leaf, sent_along) = chain.split_first()?;
    let account = subject_common_name(leaf)?;
    let authority = EndEntityCert::try_from(leaf)
        .and_then(|leaf| {
            let path = leaf.verify_for_usage(
                provider.signature_verification_algorithms.all,
                &trust_roots.roots,
                sent_along,
                UnixTime::now(),
                usage,
                None,
                None,
            )?;
            Ok(anchor_common_name(path.anchor()))
        })
        .ok()
        .flatten()
        .unwrap_or_default();
    Some(X509Credentials { account, authority })
}

fn anchor_common_name(anchor: &TrustAnchor<'_>) -> Option<String> {
    let subject = der_sequence_wrap(&anchor.subject);
    let (_, name) = x509_parser::x509::X509Name::from_der(&subject).ok()?;
    usable_common_name(&name)
}

/// Wrap raw DER content bytes in a SEQUENCE TLV (tag 0x30 + length encoding).
/// Used to reconstruct a parsable Name from a `TrustAnchor::subject` content
/// slice, which rustls/webpki stores without the outer tag+length header.
fn der_sequence_wrap(content: &[u8]) -> Vec<u8> {
    let n = content.len();
    let mut out = Vec::with_capacity(n + 4);
    out.push(0x30); // SEQUENCE tag
    if n < 0x80 {
        out.push(n as u8);
    } else if n < 0x100 {
        out.push(0x81);
        out.push(n as u8);
    } else {
        out.push(0x82);
        out.push((n >> 8) as u8);
        out.push(n as u8);
    }
    out.extend_from_slice(content);
    out
}

#[cfg(test)]
pub(crate) mod tests {
    #[cfg(feature = "pkcs12")]
    use super::pkcs12::{bmp_password, utf82uni_text};
    use super::*;

    fn tls_disabled_is(raw: &str, want: bool) {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_DISABLE", raw)]) {
            return;
        }
        assert_eq!(tls_disabled(), want, "EPICS_PVA_TLS_DISABLE={raw}");
    }

    #[test]
    fn tls_disable_yes_disables() {
        tls_disabled_is("YES", true);
    }

    #[test]
    fn tls_disable_no_enables() {
        tls_disabled_is("NO", false);
    }

    /// The server keychain falls back to the shared `EPICS_PVA_TLS_KEYCHAIN`
    /// (pvxs config.cpp:479, `tls` `b3a10bf0`), so both are unset.
    #[test]
    fn unset_env_yields_none() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", None::<&str>),
            ("EPICS_PVA_TLS_KEYCHAIN", None),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        assert!(load_server_config().unwrap().is_none());
    }

    fn no_client_keychain_is_no_client_tls(value: Option<&str>) {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_TLS_KEYCHAIN", value),
            ("EPICS_PVA_TLS_CA_KEYCHAIN", value),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        assert!(load_client_config().unwrap().is_none());
    }

    #[test]
    fn unset_client_keychains_yield_none() {
        no_client_keychain_is_no_client_tls(None);
    }

    #[test]
    fn empty_client_keychains_yield_none() {
        no_client_keychain_is_no_client_tls(Some(""));
    }

    #[test]
    fn an_empty_server_keychain_yields_none() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", Some("")),
            ("EPICS_PVA_TLS_KEYCHAIN", Some("/nonexistent.pem")),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        assert!(load_server_config().unwrap().is_none());
    }

    #[test]
    fn a_ca_keychain_alone_is_client_tls() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVA_TLS_KEYCHAIN", None::<&str>),
            ("EPICS_PVA_TLS_CA_KEYCHAIN", Some("/nonexistent.pem")),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        assert!(matches!(
            load_client_config(),
            Err(TlsConfigError::Io { .. })
        ));
    }

    // ─── format auto-detection ──────────────────────────────────────

    #[test]
    fn is_pem_detects_armour() {
        assert!(is_pem(b"-----BEGIN CERTIFICATE-----\nMII...\n"));
        assert!(is_pem(b"# leading comment\n-----BEGIN PRIVATE KEY-----\n"));
        // Binary DER (PKCS#12 starts with a SEQUENCE tag 0x30) is not PEM.
        assert!(!is_pem(&[0x30, 0x82, 0x0a, 0x00, 0x02, 0x01, 0x03]));
        assert!(!is_pem(b""));
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    fn bmp_password_is_utf16be_nul_terminated() {
        assert_eq!(bmp_password("ab"), vec![0x00, 0x61, 0x00, 0x62, 0, 0]);
        assert_eq!(bmp_password(""), vec![0, 0]);
    }

    /// OpenSSL's `asc2uni` fallback: a byte that is not UTF-8 is one BMP
    /// character, so `p\xff` keys the PKCS#12 KDF as U+0070 U+00FF.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_non_utf8_password_is_latin1_for_the_kdf() {
        let pw = utf82uni_text(b"p\xff").unwrap();
        assert_eq!(bmp_password(&pw), vec![0x00, 0x70, 0x00, 0xff, 0, 0]);
        assert_eq!(utf82uni_text("pé".as_bytes()).unwrap(), "pé");
    }

    /// `utf82uni` returns NULL for a decodable sequence above U+10FFFF and
    /// falls back to Latin-1 only for undecodable bytes, whichever the
    /// left-to-right scan meets first.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_code_point_above_u10ffff_has_no_bmpstring() {
        assert_eq!(utf82uni_text(b"p\xf4\x90\x80\x80"), None);
        assert_eq!(utf82uni_text(b"\xf5\x80\x80\x80"), None);
        assert_eq!(utf82uni_text(b"\xf7\xbf\xbf\xbf\xff"), None);
        assert_eq!(utf82uni_text(b"\xf4\x8f\xbf\xbf").unwrap(), "\u{10ffff}");
        assert_eq!(utf82uni_text(b"\xf5\x80").unwrap(), "\u{f5}\u{80}");
        assert_eq!(
            utf82uni_text(b"\xf4\x90\x80\x7f").unwrap().chars().count(),
            4
        );
        assert_eq!(
            utf82uni_text(b"\xff\xf4\x90\x80\x80")
                .unwrap()
                .chars()
                .count(),
            5
        );
    }

    #[cfg(all(unix, feature = "pkcs12"))]
    #[test]
    fn a_keychain_password_above_u10ffff_is_refused() {
        use std::os::unix::ffi::OsStrExt;
        let fixture =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/pbes2-raw-pass.p12");
        let Err(err) = load_keychain(&fixture, Some(OsStr::from_bytes(b"\xf4\x90\x80\x80"))) else {
            panic!("OpenSSL's KDF fails on this password");
        };
        assert!(err.to_string().contains("above U+10FFFF"), "{err}");
    }

    /// `openssl pkcs12 -export -passout env:PW` with `PW=$'p\xff'`
    /// (OpenSSL 3.0.13: PBES2 AES-256-CBC bags, HMAC-SHA256 MAC). The
    /// UTF-8 `pÿ` has the same BMPString, so it passes the MAC and must
    /// fail the bags, as it does in OpenSSL.
    #[cfg(all(unix, feature = "pkcs12"))]
    #[test]
    fn a_pbes2_keychain_takes_the_raw_password_bytes() {
        use std::os::unix::ffi::OsStrExt;
        let fixture =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/pbes2-raw-pass.p12");
        let kc = load_keychain(&fixture, Some(OsStr::from_bytes(b"p\xff")))
            .expect("raw-byte password opens the PBES2 bags");
        assert!(kc.identity.is_some() && kc.others.is_empty());
        let Err(err) = load_keychain(&fixture, Some(OsStr::new("pÿ"))) else {
            panic!("the Latin-1 text must not open the PBES2 bags");
        };
        assert!(
            err.to_string().contains("PBES2 bag decryption failed"),
            "{err}"
        );
    }

    /// `openssl pkcs12 -export -passout pass:pw -certfile ca.pem` (3.0.13)
    /// of one leaf and its root, with the options beside each name. The bag
    /// encryption and the MAC are independent of each other.
    #[cfg(feature = "pkcs12")]
    const FIXTURES: [&str; 9] = [
        // -legacy -certpbe PBE-SHA1-RC2-40, and:
        "legacy-plainkey", // -keypbe NONE -macalg sha1
        "legacy-sha256",   // -keypbe PBE-SHA1-3DES -macalg sha256
        "legacy-sha512",   // -keypbe PBE-SHA1-3DES -macalg sha512
        "legacy-nomac",    // -keypbe PBE-SHA1-3DES -nomac
        // The PBES2 default, and:
        "aes-sha224", // -macalg sha224
        "aes-sha384", // -macalg sha384
        "aes-sha512", // -macalg sha512
        // -legacy -macalg sha1, and:
        "mixed-aeskey",  // -certpbe PBE-SHA1-3DES -keypbe AES-256-CBC
        "mixed-aescert", // -certpbe AES-256-CBC -keypbe PBE-SHA1-3DES
    ];

    #[cfg(feature = "pkcs12")]
    fn fixture(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/pkcs12/{name}.p12"))
    }

    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_keychain_loads_whatever_its_encryption_and_mac() {
        let refused: Vec<String> = FIXTURES
            .iter()
            .filter_map(|name| {
                let keychain = match load_keychain(&fixture(name), Some(OsStr::new("pw"))) {
                    Ok(keychain) => keychain,
                    Err(e) => return Some(format!("{name}: {e}")),
                };
                let identity = keychain.identity.expect(name);
                assert_eq!(
                    subject_common_name(&identity.leaf).as_deref(),
                    Some("p12-leaf"),
                    "{name}"
                );
                let others: Vec<_> = keychain
                    .others
                    .iter()
                    .map(|cert| subject_common_name(cert).unwrap())
                    .collect();
                assert_eq!(others, ["p12-root"], "{name}");
                None
            })
            .collect();
        assert!(refused.is_empty(), "{refused:#?}");
    }

    /// Only the MAC can tell a wrong password from a damaged file.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_wrong_password_fails_the_mac_whatever_its_digest() {
        for name in FIXTURES {
            let Err(e) = load_keychain(&fixture(name), Some(OsStr::new("wrong"))) else {
                panic!("{name} opened with a wrong password");
            };
            assert_eq!(
                e.to_string().contains("MAC verification failed"),
                name != "legacy-nomac",
                "{name}: {e}"
            );
        }
    }

    /// `X509_check_private_key`, which is how `PKCS12_parse` pairs them: a
    /// `localKeyID` is only an attribute, and some writers leave it out.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_key_finds_its_certificate_without_a_local_key_id() {
        let root = Party::root("root");
        let leaf = root.leaf("leaf");
        let bags = [
            cert_bag(&root.der(), None),
            cert_bag(&leaf.der(), None),
            key_bag(&leaf.key, None),
        ];
        let (_dir, path) = write_temp(&legacy_p12(&bags, &bmp_password("")));
        let keychain = load_keychain(&path, None).unwrap();
        assert_eq!(keychain.identity.unwrap().leaf, leaf.der());
        assert_eq!(keychain.others, [root.der()]);
    }

    #[test]
    fn a_key_without_its_certificate_is_refused() {
        let root = Party::root("root");
        let (leaf, stranger) = (root.leaf("leaf"), root.leaf("stranger"));
        let pem = root.cert.pem() + &stranger.cert.pem() + &leaf.key.serialize_pem();
        let mut files = vec![write_temp(pem.as_bytes())];
        #[cfg(feature = "pkcs12")]
        {
            let bags = [
                cert_bag(&root.der(), None),
                cert_bag(&stranger.der(), Some(b"id")),
                key_bag(&leaf.key, Some(b"id")),
            ];
            files.push(write_temp(&legacy_p12(&bags, &bmp_password(""))));
        }
        for (_dir, path) in &files {
            let refused = load_keychain(path, None).unwrap_err().to_string();
            assert!(
                refused.contains("no certificate is for its private key"),
                "{refused}"
            );
            assert!(refused.contains(path.to_str().unwrap()), "{refused}");
        }
    }

    /// `cat ca.pem server.pem server.key`, in every order.
    #[test]
    fn the_leaf_of_a_pem_bundle_is_the_certificate_of_its_key() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let (ioc, alice) = (issuing.leaf("ioc"), issuing.leaf("alice"));
        let bundle = |own: &Party, order: [usize; 4]| {
            let parts = [
                own.cert.pem(),
                own.key.serialize_pem(),
                issuing.cert.pem(),
                site.cert.pem(),
            ];
            write_temp(order.map(|part| parts[part].as_str()).concat().as_bytes())
        };
        for order in [[0, 1, 2, 3], [2, 3, 0, 1], [1, 3, 2, 0], [3, 0, 2, 1]] {
            let (_dir, path) = bundle(&ioc, order);
            let server = server_config(&path, None, true).unwrap();
            let (_dir, path) = bundle(&alice, order);
            let client = client_config(Some((path, None)), None).unwrap().unwrap();
            let chain = handshake(&server.config, (*client.config).clone()).unwrap();
            let creds = server.peer_credentials(&chain.unwrap()).unwrap();
            assert_eq!((&*creds.account, &*creds.authority), ("alice", "Site Root"));
        }
    }

    /// Two certificates for one key, as after a renewal.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_local_key_id_chooses_between_certificates_for_one_key() {
        let root = Party::root("root");
        let old = root.leaf("old");
        let new = named("new", rcgen::IsCa::ExplicitNoCa)
            .signed_by(&old.key, &root.cert, &root.key)
            .unwrap();
        let bags = [
            cert_bag(&old.der(), None),
            cert_bag(new.der(), Some(b"id")),
            key_bag(&old.key, Some(b"id")),
        ];
        let (_dir, path) = write_temp(&legacy_p12(&bags, &bmp_password("")));
        let keychain = load_keychain(&path, None).unwrap();
        assert_eq!(&keychain.identity.unwrap().leaf, new.der());
    }

    #[test]
    fn another_certificate_for_the_key_is_taken_only_for_one_that_has_expired() {
        let root = Party::root("root");
        let key = rcgen::KeyPair::generate().unwrap();
        let start_of = |year| rcgen::date_time_ymd(year, 1, 1);
        let of_years = |(from, to)| {
            let mut params = named("ioc", rcgen::IsCa::ExplicitNoCa);
            (params.not_before, params.not_after) = (start_of(from), start_of(to));
            let cert = params.signed_by(&key, &root.cert, &root.key).unwrap();
            cert.der().clone()
        };
        let taken = |year, with_id: &[usize], years: &[(i32, i32)]| {
            let id = Some(b"id".to_vec());
            let mut certs = vec![(root.der(), None)];
            certs.extend(years.iter().map(|&years| (of_years(years), None)));
            for index in with_id {
                certs[index + 1].1 = id.clone();
            }
            let now = start_of(year).unix_timestamp();
            leaf_index(&certs, &key.public_key_der(), &id, |_| true, now).unwrap() - 1
        };
        let (old, renewal, later) = ((2020, 2021), (2021, 2100), (2100, 2200));
        for with_id in [&[][..], &[0], &[1], &[0, 1]] {
            assert_eq!(taken(2026, with_id, &[old, renewal]), 1);
            assert_eq!(taken(2026, with_id, &[renewal, old]), 0);
            // Neither has expired, so the clock makes no difference.
            let first = usize::from(with_id == [1]);
            assert_eq!(taken(2026, with_id, &[renewal, later]), first);
            assert_eq!(taken(2026, with_id, &[later, renewal]), first);
            assert_eq!(taken(2020, with_id, &[renewal, old]), first);
            assert_eq!(taken(2020, with_id, &[old, renewal]), first);
        }
        // While the first one is valid, no other takes its place.
        assert_eq!(taken(2026, &[], &[(2020, 2030), renewal]), 0);
        assert_eq!(taken(2026, &[1], &[renewal, (2020, 2030)]), 1);
        let three = [old, (2020, 2030), renewal];
        assert_eq!(taken(2026, &[], &three), 2);
        assert_eq!(taken(2026, &[0], &three), 2);
        assert_eq!(taken(2026, &[0, 1], &three), 1);
        assert_eq!(taken(2026, &[], &[old, renewal, renewal]), 1);
        // None is valid: the first one, also where the clock is not set.
        assert_eq!(taken(2026, &[], &[old, (2020, 2022)]), 0);
        assert_eq!(taken(2026, &[], &[old, later]), 0);
        assert_eq!(taken(2026, &[], &[later, old]), 0);
        for years in [[old, renewal], [renewal, old], [renewal, later]] {
            assert_eq!(taken(1970, &[], &years), 0);
            assert_eq!(taken(1970, &[1], &years), 1);
        }
    }

    /// No password and an empty one are two passwords to the KDF, and the
    /// MAC tells which the file was written with.
    #[cfg(feature = "pkcs12")]
    #[test]
    fn a_keychain_written_without_a_password_needs_none() {
        let leaf = Party::root("root").leaf("leaf");
        let bags = [cert_bag(&leaf.der(), None), key_bag(&leaf.key, None)];
        for written_with in [Vec::new(), bmp_password("")] {
            let (_dir, path) = write_temp(&legacy_p12(&bags, &written_with));
            let keychain = load_keychain(&path, None).unwrap();
            assert_eq!(keychain.identity.unwrap().leaf, leaf.der());
        }
    }

    // ─── PKCS#12 keychain loading ───────────────────────────────────
    //
    // These tests generate fixtures with the `openssl` CLI. If it is not on
    // PATH, or lacks the legacy provider, the test fails: an early return
    // would score as a pass.

    #[cfg(feature = "pkcs12")]
    struct Pem {
        cert: String,
        key: String,
    }

    /// Generate a self-signed leaf cert+key as PEM via `rcgen`.
    #[cfg(feature = "pkcs12")]
    fn gen_self_signed(cn: &str) -> Pem {
        let mut params = rcgen::CertificateParams::new(vec![cn.to_string()]).unwrap();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        let key = rcgen::KeyPair::generate().unwrap();
        let cert = params.self_signed(&key).unwrap();
        Pem {
            cert: cert.pem(),
            key: key.serialize_pem(),
        }
    }

    /// Build a legacy-PBE PKCS#12 from PEM cert+key using `openssl`.
    ///
    /// Panics when `openssl` is absent or its build refuses the classic
    /// algorithms: a `None` that callers turn into an early return is a
    /// pass in nextest's report.
    #[cfg(feature = "pkcs12")]
    fn make_p12(pem: &Pem, ca_pem: Option<&str>, password: &str) -> Vec<u8> {
        use std::io::Write;
        let dir = tempfile::tempdir().expect("temp dir for the PKCS#12 fixture");
        let cert_path = dir.path().join("cert.pem");
        let key_path = dir.path().join("key.pem");
        let p12_path = dir.path().join("out.p12");
        std::fs::File::create(&cert_path)
            .expect("create the fixture certificate")
            .write_all(pem.cert.as_bytes())
            .expect("write the fixture certificate");
        std::fs::File::create(&key_path)
            .expect("create the fixture key")
            .write_all(pem.key.as_bytes())
            .expect("write the fixture key");

        let mut cmd = std::process::Command::new("openssl");
        cmd.arg("pkcs12")
            .arg("-export")
            // `-legacy` selects the classic PKCS#12 PBE algorithms
            // (3DES for keys, RC2-40 for certs) *and* loads OpenSSL's
            // legacy provider so those algorithms are available.
            .arg("-legacy")
            .arg("-macalg")
            .arg("sha1")
            .arg("-in")
            .arg(&cert_path)
            .arg("-inkey")
            .arg(&key_path)
            .arg("-out")
            .arg(&p12_path)
            .arg("-passout")
            .arg(format!("pass:{password}"));
        if let Some(ca) = ca_pem {
            let ca_path = dir.path().join("ca.pem");
            std::fs::File::create(&ca_path)
                .expect("create the fixture CA chain")
                .write_all(ca.as_bytes())
                .expect("write the fixture CA chain");
            cmd.arg("-certfile").arg(&ca_path);
        }
        let status = match cmd.status() {
            Ok(s) => s,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                panic!("`openssl` is not on PATH, so the PKCS#12 fixture cannot be generated")
            }
            Err(e) => panic!("`openssl` was found on PATH but would not run: {e}"),
        };
        assert!(
            status.success(),
            "`openssl pkcs12 -export -legacy` exited {status}; this build has \
             no legacy provider, so the classic fixture cannot be generated"
        );
        std::fs::read(&p12_path).expect("read the generated PKCS#12")
    }

    fn write_temp(bytes: &[u8]) -> (tempfile::TempDir, PathBuf) {
        use std::io::Write;
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("keychain");
        std::fs::File::create(&path)
            .unwrap()
            .write_all(bytes)
            .unwrap();
        (dir, path)
    }

    /// Build a PBES2 PKCS#12 from PEM cert+key using `openssl` with NO
    /// `-legacy` flag — exactly what OpenSSL 3.x emits by default
    /// (PBKDF2 + AES-256-CBC bags, HMAC-SHA256 MAC).
    ///
    /// Panics, like [`make_p12`], when `openssl` is absent or an OpenSSL 1.x
    /// build, which writes the classic algorithms instead.
    #[cfg(feature = "pkcs12")]
    fn make_p12_pbes2(pem: &Pem, ca_pem: Option<&str>, password: &str) -> Vec<u8> {
        use std::io::Write;
        let dir = tempfile::tempdir().expect("temp dir for the PBES2 fixture");
        let cert_path = dir.path().join("cert.pem");
        let key_path = dir.path().join("key.pem");
        let p12_path = dir.path().join("out.p12");
        std::fs::File::create(&cert_path)
            .expect("create the fixture certificate")
            .write_all(pem.cert.as_bytes())
            .expect("write the fixture certificate");
        std::fs::File::create(&key_path)
            .expect("create the fixture key")
            .write_all(pem.key.as_bytes())
            .expect("write the fixture key");

        let mut cmd = std::process::Command::new("openssl");
        // No `-legacy`: OpenSSL 3.x then uses PBES2 (PBKDF2 + AES) for
        // both key and cert bags and an HMAC-SHA256 keychain MAC.
        cmd.arg("pkcs12")
            .arg("-export")
            .arg("-in")
            .arg(&cert_path)
            .arg("-inkey")
            .arg(&key_path)
            .arg("-out")
            .arg(&p12_path)
            .arg("-passout")
            .arg(format!("pass:{password}"));
        if let Some(ca) = ca_pem {
            let ca_path = dir.path().join("ca.pem");
            std::fs::File::create(&ca_path)
                .expect("create the fixture CA chain")
                .write_all(ca.as_bytes())
                .expect("write the fixture CA chain");
            cmd.arg("-certfile").arg(&ca_path);
        }
        let status = match cmd.status() {
            Ok(s) => s,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                panic!("`openssl` is not on PATH, so the PKCS#12 fixture cannot be generated")
            }
            Err(e) => panic!("`openssl` was found on PATH but would not run: {e}"),
        };
        assert!(
            status.success(),
            "`openssl pkcs12 -export` exited {status}; this build cannot \
             generate the PBES2 fixture"
        );
        let bytes = std::fs::read(&p12_path).expect("read the generated PKCS#12");
        let pbes2 = [0x2a, 0x86, 0x48, 0x86, 0xf7, 0x0d, 0x01, 0x05, 0x0d];
        assert!(
            bytes.windows(pbes2.len()).any(|oid| oid == pbes2),
            "this `openssl` wrote no PBES2 bag, so it is an OpenSSL 1.x build"
        );
        bytes
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_loads_leaf_and_key_with_password() {
        let pem = gen_self_signed("epics-pkcs12-leaf");
        let p12 = make_p12(&pem, None, "secret123");
        let (_dir, path) = write_temp(&p12);

        // Correct password -> leaf cert + key extracted.
        let kc = load_keychain(&path, Some(OsStr::new("secret123"))).expect("load p12");
        let identity = kc.identity.expect("private key must be extracted");
        assert!(matches!(identity.key, PrivateKeyDer::Pkcs8(_)));
        // Self-signed leaf, no separate CA chain.
        assert!(kc.others.is_empty());
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_wrong_password_is_rejected() {
        let pem = gen_self_signed("epics-pkcs12-leaf");
        let p12 = make_p12(&pem, None, "secret123");
        let (_dir, path) = write_temp(&p12);

        let err = load_keychain(&path, Some(OsStr::new("wrong-password"))).unwrap_err();
        match err {
            TlsConfigError::Pkcs12 { reason, .. } => {
                assert!(reason.contains("MAC"), "got: {reason}");
            }
            other => panic!("expected Pkcs12 MAC error, got {other:?}"),
        }
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_with_ca_chain_splits_leaf_from_ca() {
        // A CA + a leaf signed by it; pack both into one PKCS#12 and
        // confirm the loader puts the leaf in `certs` and the CA in
        // `ca_certs`, matching pvxs `PKCS12_parse` semantics.
        let mut ca_params = rcgen::CertificateParams::new(vec![]).unwrap();
        ca_params
            .distinguished_name
            .push(rcgen::DnType::CommonName, "epics-test-ca");
        ca_params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        let ca_key = rcgen::KeyPair::generate().unwrap();
        let ca_cert = ca_params.self_signed(&ca_key).unwrap();

        let mut leaf_params =
            rcgen::CertificateParams::new(vec!["epics-leaf".to_string()]).unwrap();
        leaf_params
            .distinguished_name
            .push(rcgen::DnType::CommonName, "epics-leaf");
        let leaf_key = rcgen::KeyPair::generate().unwrap();
        let leaf_cert = leaf_params.signed_by(&leaf_key, &ca_cert, &ca_key).unwrap();

        let pem = Pem {
            cert: leaf_cert.pem(),
            key: leaf_key.serialize_pem(),
        };
        let p12 = make_p12(&pem, Some(&ca_cert.pem()), "pw");
        let (_dir, path) = write_temp(&p12);

        let kc = load_keychain(&path, Some(OsStr::new("pw"))).expect("load p12 w/ CA");
        assert_eq!(kc.others.len(), 1, "exactly one CA cert");
        assert_ne!(kc.identity.unwrap().leaf, kc.others[0]);
    }

    /// PVA item #3: a PKCS#12 written with OpenSSL 3.x defaults (PBES2
    /// = PBKDF2 + AES-256-CBC bags, HMAC-SHA256 MAC, no `-legacy`)
    /// must load.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_pbes2_openssl3_default_loads_leaf_and_key() {
        let pem = gen_self_signed("epics-pbes2-leaf");
        let p12 = make_p12_pbes2(&pem, None, "pbes2-pw");
        let (_dir, path) = write_temp(&p12);

        let kc = load_keychain(&path, Some(OsStr::new("pbes2-pw"))).expect("load PBES2 p12");
        let identity = kc
            .identity
            .expect("PBES2-shrouded private key must decrypt");
        assert!(matches!(identity.key, PrivateKeyDer::Pkcs8(_)));
        assert!(kc.others.is_empty(), "self-signed leaf — no CA stack");
    }

    /// PBES2 keychain with a CA: the leaf goes to `identity`, the CA to
    /// `others`.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_pbes2_with_ca_chain_splits_leaf_from_ca() {
        let mut ca_params = rcgen::CertificateParams::new(vec![]).unwrap();
        ca_params
            .distinguished_name
            .push(rcgen::DnType::CommonName, "epics-pbes2-ca");
        ca_params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        let ca_key = rcgen::KeyPair::generate().unwrap();
        let ca_cert = ca_params.self_signed(&ca_key).unwrap();

        let mut leaf_params =
            rcgen::CertificateParams::new(vec!["epics-pbes2-svc".to_string()]).unwrap();
        leaf_params
            .distinguished_name
            .push(rcgen::DnType::CommonName, "epics-pbes2-svc");
        let leaf_key = rcgen::KeyPair::generate().unwrap();
        let leaf_cert = leaf_params.signed_by(&leaf_key, &ca_cert, &ca_key).unwrap();

        let pem = Pem {
            cert: leaf_cert.pem(),
            key: leaf_key.serialize_pem(),
        };
        let p12 = make_p12_pbes2(&pem, Some(&ca_cert.pem()), "pw");
        let (_dir, path) = write_temp(&p12);

        let kc = load_keychain(&path, Some(OsStr::new("pw"))).expect("load PBES2 p12 w/ CA");
        assert_eq!(kc.others.len(), 1, "exactly one CA cert");
        assert_ne!(kc.identity.unwrap().leaf, kc.others[0]);
    }

    /// A wrong password on a PBES2 keychain must be rejected with a
    /// clear MAC error — the SHA-256 keychain MAC catches it before
    /// any bag is decrypted.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn pkcs12_pbes2_wrong_password_is_rejected() {
        let pem = gen_self_signed("epics-pbes2-leaf");
        let p12 = make_p12_pbes2(&pem, None, "right-pw");
        let (_dir, path) = write_temp(&p12);

        let err = load_keychain(&path, Some(OsStr::new("wrong-pw"))).unwrap_err();
        match err {
            TlsConfigError::Pkcs12 { reason, .. } => {
                assert!(reason.contains("MAC"), "got: {reason}");
            }
            other => panic!("expected Pkcs12 MAC error, got {other:?}"),
        }
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_config_loads_from_pkcs12_env() {
        // Drive the full env-var path: keychain + password env vars.
        // Clear both TLS_OPTIONS forms (server now reads PVAS-first).
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", Some("kc-pw")),
            ("EPICS_PVA_TLS_DISABLE", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, None, "kc-pw");
        let (_dir, path) = write_temp(&p12);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };
        let cfg = load_server_config()
            .expect("load_server_config")
            .expect("Some(config)");
        assert!(!cfg.require_client_cert);
    }

    /// Without a `client_cert=` option a client certificate is still asked
    /// for and verified, but none is needed.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_default_requests_client_cert() {
        // No client_cert option set → the pvxs `Default` mode.
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", Some("kc-pw")),
            ("EPICS_PVA_TLS_DISABLE", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, Some(&Party::root("Site Root").cert.pem()), "kc-pw");
        let (_dir, path) = write_temp(&p12);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };
        let cfg = load_server_config()
            .expect("load_server_config")
            .expect("Some(config)");
        assert!(
            !cfg.require_client_cert,
            "default (no client_cert option) must not require a client cert"
        );
        assert!(
            !cfg.trust_roots.is_empty(),
            "the keychain's root must verify the clients that give a certificate"
        );
    }

    /// Regression: pvxs (`ossl.cpp:223-229`, `tls` `b3a10bf0`) sources the
    /// PKCS#12 password from the `;password` suffix of the keychain spec. A
    /// pvxs-style `EPICS_PVAS_TLS_KEYCHAIN=<path>;<password>` with NO
    /// separate `_PASSWORD` env var must open. Pre-fix the whole `<path>;<password>`
    /// string was fed to `PathBuf::from`, so the file never opened.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_config_inline_keychain_password_splits_at_semicolon() {
        // Inline `;password`, NO separate _PASSWORD env var.
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", None::<&str>),
            ("EPICS_PVA_TLS_KEYCHAIN_PASSWORD", None),
            ("EPICS_PVA_TLS_DISABLE", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, None, "kc-pw");
        let (_dir, path) = write_temp(&p12);
        let spec = format!("{};kc-pw", path.to_str().unwrap());
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", spec) };
        let cfg = load_server_config()
            .expect(
                "inline `;password` keychain spec must open \
                 (pvxs ossl.cpp:223-229, tls b3a10bf0)",
            )
            .expect("Some(config)");
        assert!(!cfg.require_client_cert);
    }

    /// The inline `;password` suffix is the pvxs source of truth and takes
    /// precedence over the non-pvxs `_PASSWORD` env fallback: a correct
    /// inline password opens even when a WRONG `_PASSWORD` env var is set.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_config_inline_keychain_password_beats_env_fallback() {
        if own_process::rerun_with_env(&[
            // Wrong env-var password: inline must win, so this is ignored.
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", Some("not-the-password")),
            ("EPICS_PVA_TLS_KEYCHAIN_PASSWORD", None),
            ("EPICS_PVA_TLS_DISABLE", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, None, "kc-pw");
        let (_dir, path) = write_temp(&p12);
        let spec = format!("{};kc-pw", path.to_str().unwrap());
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", spec) };
        let cfg = load_server_config()
            .expect("inline password must take precedence over the env fallback")
            .expect("Some(config)");
        assert!(!cfg.require_client_cert);
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_config_pkcs12_wrong_password_env_errors() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", Some("not-the-password")),
            ("EPICS_PVA_TLS_DISABLE", None),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, None, "kc-pw");
        let (_dir, path) = write_temp(&p12);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };
        match load_server_config() {
            Err(TlsConfigError::Pkcs12 { .. }) => {}
            Err(other) => panic!("expected Pkcs12 error, got {other:?}"),
            Ok(_) => panic!("expected error for wrong PKCS#12 password"),
        }
    }

    /// Fail-open regression: a server-only
    /// `EPICS_PVAS_TLS_OPTIONS=client_cert=require` must be honoured even
    /// when the shared `EPICS_PVA_TLS_OPTIONS` is unset (pvxs PVAS-first
    /// `pickone`, config.cpp:483, `tls` `b3a10bf0`). Reading only the shared
    /// form dropped the requirement and let the server accept certless
    /// clients.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_honors_pvas_only_tls_options_require() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", Some("kc-pw")),
            ("EPICS_PVAS_TLS_OPTIONS", Some("client_cert=require")),
            ("EPICS_PVA_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, Some(&Party::root("Site Root").cert.pem()), "kc-pw");
        let (_dir, path) = write_temp(&p12);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVAS_TLS_KEYCHAIN", &path) };
        let cfg = load_server_config()
            .expect("load_server_config")
            .expect("Some(config)");
        assert!(
            cfg.require_client_cert,
            "server-only EPICS_PVAS_TLS_OPTIONS=client_cert=require must be honoured"
        );
    }

    /// pvxs `Config::server()` resolves the keychain via `pickone({PVAS,
    /// PVA})` (config.cpp:479, `tls` `b3a10bf0`), so a server configured with
    /// only the shared `EPICS_PVA_TLS_KEYCHAIN` must still enable TLS.
    /// Reading the server-specific form alone left it silently disabled.
    #[test]
    #[cfg(feature = "pkcs12")]
    #[ignore = "needs the openssl CLI (3.x, with the legacy provider); runs in --profile interop"]
    fn server_falls_back_to_shared_pva_keychain() {
        if own_process::rerun_with_env(&[
            ("EPICS_PVAS_TLS_KEYCHAIN", None),
            ("EPICS_PVAS_TLS_KEYCHAIN_PASSWORD", None),
            ("EPICS_PVA_TLS_KEYCHAIN_PASSWORD", Some("kc-pw")),
            ("EPICS_PVAS_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_OPTIONS", None),
            ("EPICS_PVA_TLS_DISABLE", None),
        ]) {
            return;
        }
        let pem = gen_self_signed("epics-pkcs12-server");
        let p12 = make_p12(&pem, None, "kc-pw");
        let (_dir, path) = write_temp(&p12);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVA_TLS_KEYCHAIN", &path) };
        load_server_config()
            .expect("load_server_config")
            .expect("Some(config) — server must fall back to shared EPICS_PVA_TLS_KEYCHAIN");
    }

    // ─── X.509 credential extraction ────────────────────────────────

    /// Build a self-signed root CA cert with the given CommonName.
    fn make_ca(cn: &str) -> (rcgen::Certificate, rcgen::KeyPair) {
        let mut params = rcgen::CertificateParams::new(Vec::new()).expect("ca params");
        params.distinguished_name = rcgen::DistinguishedName::new();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        params.is_ca = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);
        let key = rcgen::KeyPair::generate().expect("ca key");
        let cert = params.self_signed(&key).expect("ca self-signed");
        (cert, key)
    }

    /// Build a leaf (end-entity) cert with the given CN, signed by `ca`.
    fn make_leaf(
        cn: &str,
        ca: &rcgen::Certificate,
        ca_key: &rcgen::KeyPair,
    ) -> CertificateDer<'static> {
        let mut params =
            rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).expect("leaf params");
        params.distinguished_name = rcgen::DistinguishedName::new();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        params.is_ca = rcgen::IsCa::ExplicitNoCa;
        let key = rcgen::KeyPair::generate().expect("leaf key");
        let cert = params.signed_by(&key, ca, ca_key).expect("leaf signed");
        CertificateDer::from(cert.der().to_vec())
    }

    /// A server verifying clients against `cas`.
    fn server_trusting(cas: &[&rcgen::Certificate]) -> TlsServerConfig {
        let own = rcgen::generate_simple_self_signed(vec!["localhost".to_string()]).unwrap();
        let key = rustls::pki_types::PrivatePkcs8KeyDer::from(own.key_pair.serialize_der());
        let config = ServerConfig::builder()
            .with_no_client_auth()
            .with_single_cert(vec![own.cert.der().clone()], key.into())
            .unwrap();
        let mut roots = RootCertStore::empty();
        for ca in cas {
            roots.add(ca.der().clone()).unwrap();
        }
        TlsServerConfig {
            config: Arc::new(config),
            require_client_cert: false,
            trust_roots: Arc::new(roots),
        }
    }

    /// The root names the authority whether or not the peer sends it along.
    #[test]
    fn peer_authority_is_the_trusted_root_sent_or_not() {
        let (ca, ca_key) = make_ca("EPICS Root CA");
        let leaf = make_leaf("operator-alice", &ca, &ca_key);
        let server = server_trusting(&[&ca]);
        for chain in [vec![leaf.clone(), ca.der().clone()], vec![leaf]] {
            let creds = server.peer_credentials(&chain).expect("credentials");
            assert_eq!(creds.account, "operator-alice");
            assert_eq!(creds.authority, "EPICS Root CA");
        }
    }

    /// A root nobody here trusts vouches for nobody, though the peer sends
    /// it along.
    #[test]
    fn peer_authority_is_empty_without_a_trusted_root() {
        let (ca, ca_key) = make_ca("Some CA");
        let (other, _) = make_ca("Other CA");
        let chain = [make_leaf("svc-readonly", &ca, &ca_key), ca.der().clone()];
        for server in [server_trusting(&[]), server_trusting(&[&other])] {
            let creds = server.peer_credentials(&chain).expect("credentials");
            assert_eq!(creds.account, "svc-readonly");
            assert_eq!(creds.authority, "");
        }
    }

    #[test]
    fn peer_credentials_of_an_empty_chain_is_none() {
        assert!(server_trusting(&[]).peer_credentials(&[]).is_none());
    }

    // ─── What a keychain's certificates are trusted for ──────────────

    /// A certificate and its key, and the means to issue more under it.
    pub(crate) struct Party {
        pub(crate) cert: rcgen::Certificate,
        pub(crate) key: rcgen::KeyPair,
    }

    fn server_config(
        path: &Path,
        password: Option<&OsStr>,
        require_client_cert: bool,
    ) -> Result<TlsServerConfig, TlsConfigError> {
        super::server_config(
            None,
            SHARED_TLS_KEYCHAIN,
            path,
            password,
            require_client_cert,
        )
    }

    fn load_keychain(path: &Path, password: Option<&OsStr>) -> Result<Keychain, TlsConfigError> {
        super::load_keychain(path, password, false)
    }

    fn named(cn: &str, is_ca: rcgen::IsCa) -> rcgen::CertificateParams {
        let mut params = rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).unwrap();
        params.distinguished_name = rcgen::DistinguishedName::new();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        params.is_ca = is_ca;
        params.use_authority_key_identifier_extension = true;
        params
    }

    const CA: rcgen::IsCa = rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained);

    impl Party {
        pub(crate) fn root(cn: &str) -> Self {
            let (cert, key) = make_ca(cn);
            Self { cert, key }
        }

        fn self_signed(params: rcgen::CertificateParams) -> Self {
            let key = rcgen::KeyPair::generate().unwrap();
            let cert = params.self_signed(&key).unwrap();
            Self { cert, key }
        }

        fn issue(&self, params: rcgen::CertificateParams) -> Self {
            let key = rcgen::KeyPair::generate().unwrap();
            let cert = params.signed_by(&key, &self.cert, &self.key).unwrap();
            Self { cert, key }
        }

        fn intermediate(&self, cn: &str) -> Self {
            self.issue(named(cn, CA))
        }

        pub(crate) fn leaf(&self, cn: &str) -> Self {
            self.issue(named(cn, rcgen::IsCa::ExplicitNoCa))
        }

        /// Another certificate for the name and key of `ca`.
        fn certify(&self, ca: &Self, params: rcgen::CertificateParams) -> Self {
            let key = rcgen::KeyPair::try_from(ca.key.serialize_der()).unwrap();
            let cert = params.signed_by(&key, &self.cert, &self.key).unwrap();
            Self { cert, key }
        }

        pub(crate) fn revocation_list(
            &self,
            revoked: &[&Party],
        ) -> rustls::pki_types::CertificateRevocationListDer<'static> {
            let revoked = revoked.iter().map(|party| {
                let der = party.der();
                let (_, cert) = x509_parser::parse_x509_certificate(&der).unwrap();
                rcgen::RevokedCertParams {
                    serial_number: rcgen::SerialNumber::from_slice(cert.raw_serial()),
                    revocation_time: rcgen::date_time_ymd(2020, 1, 1),
                    reason_code: None,
                    invalidity_date: None,
                }
            });
            rcgen::CertificateRevocationListParams {
                this_update: rcgen::date_time_ymd(2020, 1, 1),
                next_update: rcgen::date_time_ymd(2100, 1, 1),
                crl_number: rcgen::SerialNumber::from(1),
                issuing_distribution_point: None,
                revoked_certs: revoked.collect(),
                key_identifier_method: rcgen::KeyIdMethod::Sha256,
            }
            .signed_by(&self.cert, &self.key)
            .unwrap()
            .into()
        }

        pub(crate) fn der(&self) -> CertificateDer<'static> {
            self.cert.der().clone()
        }

        pub(crate) fn private_key(&self) -> PrivateKeyDer<'static> {
            PrivateKeyDer::Pkcs8(self.key.serialize_der().into())
        }
    }

    /// The same keychain in each format this build reads: `leaf` with its
    /// key, and `others`.
    fn keychains(leaf: &Party, others: &[&Party]) -> Vec<(tempfile::TempDir, PathBuf)> {
        let mut pem = leaf.cert.pem() + &leaf.key.serialize_pem();
        pem.extend(others.iter().map(|other| other.cert.pem()));
        let mut files = vec![pem.into_bytes()];
        #[cfg(feature = "pkcs12")]
        {
            let others: Vec<&[u8]> = others
                .iter()
                .map(|other| other.cert.der().as_ref())
                .collect();
            let key = leaf.key.serialize_der();
            let pfx = p12::PFX::new_with_cas(leaf.cert.der(), &key, &others, "", "leaf").unwrap();
            files.push(pfx.to_der());
        }
        files.iter().map(|bytes| write_temp(bytes)).collect()
    }

    /// A keychain without a key, in each format this build reads.
    fn ca_keychains(cas: &[&Party]) -> Vec<(tempfile::TempDir, PathBuf)> {
        let pem: String = cas.iter().map(|ca| ca.cert.pem()).collect();
        let mut files = vec![pem.into_bytes()];
        #[cfg(feature = "pkcs12")]
        files.push(keyless_p12(cas));
        files.iter().map(|bytes| write_temp(bytes)).collect()
    }

    /// What `openssl pkcs12 -export -legacy -nokeys` writes.
    #[cfg(feature = "pkcs12")]
    fn keyless_p12(cas: &[&Party]) -> Vec<u8> {
        let bags: Vec<_> = cas.iter().map(|ca| cert_bag(&ca.der(), None)).collect();
        legacy_p12(&bags, &bmp_password(""))
    }

    #[cfg(feature = "pkcs12")]
    fn cert_bag(cert: &CertificateDer<'_>, local_key_id: Option<&[u8]>) -> p12::SafeBag {
        safe_bag(
            p12::SafeBagKind::CertBag(p12::CertBag::X509(cert.to_vec())),
            local_key_id,
        )
    }

    #[cfg(feature = "pkcs12")]
    fn key_bag(key: &rcgen::KeyPair, local_key_id: Option<&[u8]>) -> p12::SafeBag {
        let bag = p12::OtherBag {
            bag_id: "1.2.840.113549.1.12.10.1.1".parse().unwrap(),
            bag_value: key.serialize_der(),
        };
        safe_bag(p12::SafeBagKind::OtherBagKind(bag), local_key_id)
    }

    #[cfg(feature = "pkcs12")]
    fn safe_bag(bag: p12::SafeBagKind, local_key_id: Option<&[u8]>) -> p12::SafeBag {
        let attributes = local_key_id
            .map(|id| p12::PKCS12Attribute::LocalKeyId(id.to_vec()))
            .into_iter()
            .collect();
        p12::SafeBag { bag, attributes }
    }

    /// `bags` under RC2-40 and a SHA-1 MAC, both keyed by the BMPString
    /// `password`.
    #[cfg(feature = "pkcs12")]
    fn legacy_p12(bags: &[p12::SafeBag], password: &[u8]) -> Vec<u8> {
        use der::{Decode, Encode};

        let safe = p12::EncryptedData::from_safe_bags(bags, password).unwrap();
        let safe = p12::ContentInfo::EncryptedData(safe).to_der();
        let auth_safe = vec![der::asn1::Any::from_der(&safe).unwrap()]
            .to_der()
            .unwrap();
        p12::PFX {
            version: 3,
            mac_data: Some(p12::MacData::new(&auth_safe, password)),
            auth_safe: p12::ContentInfo::Data(auth_safe),
        }
        .to_der()
    }

    /// Why a keychain with no MAC, or `mac`, and a bag under `encryption` is
    /// refused.
    #[cfg(feature = "pkcs12")]
    fn refusal_of(encryption: p12::AlgorithmIdentifier, mac: Option<p12::MacData>) -> String {
        use der::{Decode, Encode};

        let safe = p12::ContentInfo::EncryptedData(p12::EncryptedData {
            encrypted_content_info: p12::EncryptedContentInfo {
                content_encryption_algorithm: encryption,
                encrypted_content: vec![0; 32],
            },
        });
        let auth_safe = vec![der::asn1::Any::from_der(&safe.to_der()).unwrap()];
        let pfx = p12::PFX {
            version: 3,
            auth_safe: p12::ContentInfo::Data(auth_safe.to_der().unwrap()),
            mac_data: mac,
        };
        let (_dir, path) = write_temp(&pfx.to_der());
        let err = load_keychain(&path, None).unwrap_err().to_string();
        assert!(err.contains(path.to_str().unwrap()), "{err}");
        err
    }

    #[cfg(feature = "pkcs12")]
    fn pbes2(kdf: pkcs5::pbes2::Kdf) -> p12::AlgorithmIdentifier {
        use der::Encode;

        let params = pkcs5::pbes2::Parameters {
            kdf,
            encryption: pkcs5::pbes2::EncryptionScheme::Aes256Cbc { iv: [1; 16] },
        };
        p12::AlgorithmIdentifier::OtherAlg(p12::OtherAlgorithmIdentifier {
            algorithm_type: "1.2.840.113549.1.5.13".parse().unwrap(),
            params: Some(params.to_der().unwrap()),
        })
    }

    #[cfg(feature = "pkcs12")]
    fn pbkdf2(iteration_count: u32) -> p12::AlgorithmIdentifier {
        pbes2(pkcs5::pbes2::Kdf::Pbkdf2(pkcs5::pbes2::Pbkdf2Params {
            salt: pkcs5::pbes2::Salt::new(b"saltsalt").unwrap(),
            iteration_count,
            key_length: None,
            prf: pkcs5::pbes2::Pbkdf2Prf::HmacWithSha256,
        }))
    }

    #[cfg(feature = "pkcs12")]
    fn scrypt(n: u64, r: u16, p: u16) -> p12::AlgorithmIdentifier {
        pbes2(pkcs5::pbes2::Kdf::Scrypt(pkcs5::pbes2::ScryptParams {
            salt: pkcs5::pbes2::Salt::new(b"saltsalt").unwrap(),
            cost_parameter: n,
            block_size: r,
            parallelization: p,
            key_length: None,
        }))
    }

    /// OpenSSL refuses each of these too (`scrypt_alg`), whose memory limit
    /// is 32 MiB.
    #[test]
    #[cfg(feature = "pkcs12")]
    fn a_keychain_may_not_ask_scrypt_for_what_openssl_refuses() {
        for (n, r, p) in [
            (0, 8, 1),
            (1, 8, 1),
            (3, 8, 1),
            (1024, 0, 1),
            (1024, 8, 0),
            (1 << 16, 1, 1),
        ] {
            let err = refusal_of(scrypt(n, r, p), None);
            let named = format!("scrypt N={n} r={r} p={p} is not valid");
            assert!(err.contains(&named), "{err}");
        }
        for (n, r, p) in [
            (1 << 15, 8, 1),
            (1 << 24, 8, 1),
            (1 << 40, 8, 1),
            (1 << 63, u16::MAX, u16::MAX),
            (2, 8, 1 << 15),
        ] {
            let err = refusal_of(scrypt(n, r, p), None);
            let named = format!("scrypt N={n} r={r} p={p} needs more than 32 MiB");
            assert!(err.contains(&named), "{err}");
        }
        // The largest N at r=8 that OpenSSL takes, and the largest at r=1.
        for (n, r) in [(1 << 14, 8), (1 << 15, 1)] {
            let err = refusal_of(scrypt(n, r, 1), None);
            assert!(err.contains("bag decryption failed"), "{err}");
        }
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    fn a_keychain_may_not_ask_for_endless_key_derivation() {
        let three_des = |iterations: u32| {
            p12::AlgorithmIdentifier::PbeWithSHAAnd3KeyTripleDESCBC(p12::Pkcs12PbeParams {
                salt: b"saltsalt".to_vec(),
                iterations: iterations.into(),
            })
        };
        let mac = |iterations| p12::MacData {
            iterations,
            ..p12::MacData::new(b"", b"")
        };
        for count in [10_000_001, u32::MAX] {
            for (err, named) in [
                (refusal_of(pbkdf2(count), None), "PBKDF2"),
                (refusal_of(three_des(count), None), "bag encryption"),
                (refusal_of(three_des(1), Some(mac(count))), "MAC"),
            ] {
                let named = format!("{named} iteration count {count} ");
                assert!(err.contains(&named), "{err}");
            }
        }
        // 16 MiB is little memory, but 77 times over is too much work.
        let err = refusal_of(scrypt(1 << 14, 8, 77), None);
        assert!(err.contains("scrypt N=16384 r=8 p=77 brings"), "{err}");
    }

    /// Any number of cheap enough bags is as slow as one that is not.
    #[test]
    #[cfg(feature = "pkcs12")]
    fn the_key_derivations_of_a_keychain_are_counted_together() {
        let ioc = Party::root("Site Root").leaf("ioc");
        let shrouded = |encryption_algorithm| {
            let key = p12::EncryptedPrivateKeyInfo {
                encryption_algorithm,
                encrypted_data: vec![0; 32],
            };
            safe_bag(p12::SafeBagKind::Pkcs8ShroudedKeyBag(key), None)
        };
        let none = bmp_password("");
        // The MAC and the encryption around the bags take 2048 each.
        let bags = [cert_bag(&ioc.der(), None), shrouded(pbkdf2(9_995_905))];
        let (_dir, path) = write_temp(&legacy_p12(&bags, &none));
        let err = load_keychain(&path, None).unwrap_err().to_string();
        assert!(err.contains("PBKDF2 iteration count 9995905 "), "{err}");
        assert!(err.contains("to 10000001 steps"), "{err}");
    }

    #[test]
    #[cfg(feature = "pkcs12")]
    fn ten_million_key_derivation_steps_are_the_most() {
        use super::pkcs12::{Kdf, KdfSteps};

        let mut steps = KdfSteps::default();
        steps.add(Kdf::Iterated("MAC", 9_868_928)).unwrap();
        let (n, r, p) = (1 << 14, 8, 1);
        steps.add(Kdf::Scrypt { n, r, p }).unwrap();
        steps.add(Kdf::Iterated("PBKDF2", 1)).unwrap_err();
    }

    /// A client that trusts `server_root` and answers a request for a
    /// certificate with `identity` and the certificates `sent_along`.
    pub(crate) fn client_of(
        server_root: &Party,
        identity: &Party,
        sent_along: &[&Party],
    ) -> ClientConfig {
        let mut roots = RootCertStore::empty();
        roots.add(server_root.der()).unwrap();
        let mut chain = vec![identity.der()];
        chain.extend(sent_along.iter().map(|cert| cert.der()));
        ClientConfig::builder()
            .with_root_certificates(roots)
            .with_client_auth_cert(chain, identity.private_key())
            .unwrap()
    }

    /// Shake hands in memory. `Ok` has the client certificate the server
    /// accepted, if it took one.
    pub(crate) fn handshake(
        server: &ServerConfig,
        client: ClientConfig,
    ) -> Result<Option<Vec<CertificateDer<'static>>>, rustls::Error> {
        let name = rustls::pki_types::ServerName::try_from("127.0.0.1").unwrap();
        let mut client = rustls::ClientConnection::new(Arc::new(client), name)?;
        let mut server = rustls::ServerConnection::new(Arc::new(server.clone()))?;
        while client.wants_write() || server.wants_write() {
            let mut wire = Vec::new();
            while client.wants_write() {
                client.write_tls(&mut wire).unwrap();
            }
            let mut rest = wire.as_slice();
            while !rest.is_empty() {
                server.read_tls(&mut rest).unwrap();
                server.process_new_packets()?;
            }
            wire.clear();
            while server.wants_write() {
                server.write_tls(&mut wire).unwrap();
            }
            let mut rest = wire.as_slice();
            while !rest.is_empty() {
                client.read_tls(&mut rest).unwrap();
                client.process_new_packets()?;
            }
        }
        assert!(!client.is_handshaking() && !server.is_handshaking());
        Ok(server
            .peer_certificates()
            .map(|chain| chain.iter().map(|cert| cert.clone().into_owned()).collect()))
    }

    #[test]
    fn a_dialled_ipv4_address_is_the_same_mapped_into_ipv6() {
        let site = Party::root("Site Root");
        let verify = |listed: &str, dialled: &str| {
            let mut leaf = named("ioc", rcgen::IsCa::ExplicitNoCa);
            leaf.subject_alt_names = vec![rcgen::SanType::IpAddress(listed.parse().unwrap())];
            let mut trust_roots = RootCertStore::empty();
            trust_roots.add(site.der()).unwrap();
            SiteServerVerifier {
                trust_roots: Arc::new(trust_roots),
                supported: crypto_provider().signature_verification_algorithms,
            }
            .verify_server_cert(
                &site.issue(leaf).der(),
                &[],
                &ServerName::try_from(dialled).unwrap(),
                &[],
                UnixTime::now(),
            )
        };
        for (listed, dialled) in [
            ("192.0.2.1", "::ffff:192.0.2.1"),
            ("::ffff:192.0.2.1", "192.0.2.1"),
            ("2001:db8::1", "2001:db8::1"),
        ] {
            verify(listed, dialled).unwrap();
        }
        let refusal = verify("192.0.2.1", "::ffff:192.0.2.2").unwrap_err();
        assert!(refusal.to_string().contains("\"192.0.2.2\""), "{refusal}");
    }

    /// A server whose certificate comes from a public CA does not let in
    /// everyone else that CA has issued to.
    #[test]
    fn an_intermediate_in_the_server_keychain_vouches_for_no_client() {
        let public_root = Party::root("Public Root");
        let public = public_root.intermediate("Public Intermediate");
        let site = Party::root("Site Root");
        let own = public.leaf("our-server");
        let stranger = public.leaf("stranger");

        for (_dir, path) in keychains(&own, &[&public]) {
            let server = server_config(&path, None, false).unwrap();
            let client = client_of(&public_root, &stranger, &[&public]);
            assert_eq!(handshake(&server.config, client), Ok(None), "{path:?}");
        }
        for (_dir, path) in keychains(&own, &[&public, &site]) {
            let server = server_config(&path, None, false).unwrap();
            let client = client_of(&public_root, &stranger, &[&public]);
            handshake(&server.config, client).expect_err("only Site Root vouches for clients");
        }
    }

    #[test]
    fn a_root_in_the_server_keychain_vouches_for_its_clients() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let own = issuing.leaf("our-server");
        let alice = issuing.leaf("alice");

        for (_dir, path) in keychains(&own, &[&issuing, &site]) {
            for require in [false, true] {
                let server = server_config(&path, None, require).unwrap();
                let client = client_of(&site, &alice, &[&issuing]);
                let chain = handshake(&server.config, client).unwrap().unwrap();
                let creds = server.peer_credentials(&chain).unwrap();
                assert_eq!(creds.account, "alice");
                assert_eq!(creds.authority, "Site Root");
            }
        }
    }

    #[test]
    fn requiring_client_certificates_without_a_root_is_no_server_config() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let own = issuing.leaf("our-server");
        for (_dir, path) in keychains(&own, &[&issuing]) {
            let Err(err) = server_config(&path, None, true) else {
                panic!("no client could ever connect");
            };
            assert!(err.to_string().contains("no root CA certificate"), "{err}");
        }
    }

    const NO_CLIENT_IS_ASKED: &str = "No client is asked for a certificate : ";

    /// The one line on the console says it and names the file, unless the
    /// clients are asked.
    #[test]
    fn a_server_that_asks_no_client_for_a_certificate_says_so() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let own = issuing.leaf("our-server");
        let alone = Party::self_signed(named("alone", rcgen::IsCa::ExplicitNoCa));
        let why_none = "CN=Site Issuing CA is a CA certificate signed by CN=Site Root";
        for (own, others, asked, why) in [
            (&own, &[&issuing, &site][..], true, ""),
            (&own, &[&issuing], false, why_none),
            (&own, &[], false, ""),
            (&alone, &[], false, ""),
        ] {
            for (_dir, path) in keychains(own, others) {
                let said = epics_base_rs::runtime::log::ErrlogCapture::start();
                let server = server_config(&path, None, false).unwrap();
                let said = said.finish();
                assert_eq!(server.trust_roots.is_empty(), !asked);
                assert_eq!(said.len(), usize::from(!asked), "{said:?}");
                for line in said {
                    assert!(line.contains(NO_CLIENT_IS_ASKED), "{line}");
                    assert!(line.contains(path.to_str().unwrap()), "{line}");
                    assert!(line.contains("no root CA certificate"), "{line}");
                    assert!(line.contains(why), "{line}");
                }
            }
        }
    }

    /// pvxs trusts no such certificate either, so whoever made one has to be
    /// told what is wrong with it.
    #[test]
    fn a_keychain_without_a_root_says_why_each_certificate_is_none() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let own = Party::self_signed(named("lonely", rcgen::IsCa::ExplicitNoCa));
        let own_reason = "CN=lonely is self-signed, but not a CA certificate";
        let issuing_reason = "CN=Site Issuing CA is a CA certificate signed by CN=Site Root";
        for (_dir, path) in ca_keychains(&[&own, &issuing]) {
            let Err(refused) = client_config(None, Some((path, None))) else {
                panic!("no server could ever be verified");
            };
            let refused = refused.to_string();
            assert!(refused.contains(own_reason), "{refused}");
            assert!(refused.contains(issuing_reason), "{refused}");
        }
        for (_dir, path) in keychains(&site.leaf("ioc"), &[&own]) {
            let Err(refused) = server_config(&path, None, true) else {
                panic!("no client could ever connect");
            };
            assert!(refused.to_string().contains(own_reason), "{refused}");
        }
    }

    /// The keychain `pvxcert` writes, and any with its CA in it: the client
    /// needs no second file to trust the servers under the same root.
    #[test]
    fn a_client_trusts_the_root_in_its_own_keychain() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let own = issuing.leaf("ioc");
        let alice = issuing.leaf("alice");
        let (_dir, server) = keychains(&own, &[&issuing, &site]).remove(0);
        let server = server_config(&server, None, true).unwrap();

        for (_dir, path) in keychains(&alice, &[&issuing, &site]) {
            let client = client_config(Some((path, None)), None).unwrap().unwrap();
            let chain = handshake(&server.config, (*client.config).clone()).unwrap();
            assert_eq!(
                server.peer_credentials(&chain.unwrap()).unwrap().account,
                "alice"
            );
        }
    }

    fn expired(mut params: rcgen::CertificateParams) -> rcgen::CertificateParams {
        params.not_before = rcgen::date_time_ymd(2020, 1, 1);
        params.not_after = rcgen::date_time_ymd(2021, 1, 1);
        params
    }

    fn not_yet_valid(mut params: rcgen::CertificateParams) -> rcgen::CertificateParams {
        params.not_before = rcgen::date_time_ymd(2200, 1, 1);
        params.not_after = rcgen::date_time_ymd(2201, 1, 1);
        params
    }

    /// A peer's clock.
    #[derive(Debug)]
    struct Clock(i64);

    impl rustls::time_provider::TimeProvider for Clock {
        fn current_time(&self) -> Option<UnixTime> {
            let now = std::time::Duration::from_secs(self.0 as u64);
            Some(UnixTime::since_unix_epoch(now))
        }
    }

    /// What becomes of a server and of a client whose keychain holds `leaf`,
    /// its key and `others`. One that shows `leaf` is accepted by whoever
    /// trusts any of `by` and has the time `clock`; one that does not is a
    /// client without a certificate or no TLS server. Returns what was said on
    /// the console.
    fn shown_at(
        clock: i64,
        leaf: &Party,
        others: &[&Party],
        by: &[&Party],
        is_shown: bool,
    ) -> Vec<String> {
        let said = epics_base_rs::runtime::log::ErrlogCapture::start();
        for (_dir, path) in keychains(leaf, others) {
            for peer in by {
                let (_peer_dir, peer_path) = keychains(&peer.leaf("peer"), &[peer]).remove(0);
                let (_ca_dir, peer_ca) = ca_keychains(&[peer]).remove(0);
                let server = server_config(&path, None, false);
                assert_eq!(server.is_ok(), is_shown, "{:?}", server.err());
                match server {
                    Ok(server) => {
                        let client = client_config(None, Some((peer_ca.clone(), None)));
                        let mut client = (*client.unwrap().unwrap().config).clone();
                        client.time_provider = Arc::new(Clock(clock));
                        handshake(&server.config, client).unwrap();
                    }
                    Err(e) => assert!(matches!(e, TlsConfigError::OutOfDate { .. }), "{e}"),
                }
                let client = client_config(Some((path.clone(), None)), Some((peer_ca, None)));
                let client = (*client.unwrap().unwrap().config).clone();
                let server = server_config(&peer_path, None, false).unwrap();
                let mut server = (*server.config).clone();
                server.time_provider = Arc::new(Clock(clock));
                let took = handshake(&server, client).unwrap();
                assert_eq!(took.is_some(), is_shown);
            }
        }
        let mut said = said.finish();
        said.retain(|line| !line.contains("CN=peer") && !line.contains(NO_CLIENT_IS_ASKED));
        said
    }

    /// `leaf` is shown, accepted by those who trust any of `by`, and nothing
    /// is said about it.
    fn shown_in_silence(leaf: &Party, others: &[&Party], by: &[&Party]) {
        let said = shown_at(unix_now(), leaf, others, by, true);
        assert!(said.is_empty(), "{said:?}");
    }

    fn shown_with_an_error(leaf: &Party, others: &[&Party], by: &[&Party], words: &[&str]) {
        shown_with_an_error_at(unix_now(), leaf, others, by, words);
    }

    /// It is one line for each server and each client.
    fn shown_with_an_error_at(
        clock: i64,
        leaf: &Party,
        others: &[&Party],
        by: &[&Party],
        words: &[&str],
    ) {
        let said = shown_at(clock, leaf, others, by, true);
        let formats = if cfg!(feature = "pkcs12") { 2 } else { 1 };
        assert_eq!(said.len(), 2 * formats * by.len(), "{said:?}");
        for line in said {
            assert!(line.contains("EPICS_PVA_TLS_KEYCHAIN: keychain"), "{line}");
            assert!(words.iter().all(|words| line.contains(words)), "{line}");
        }
    }

    fn not_shown(leaf: &Party, others: &[&Party], root: &Party, words: &[&str]) {
        let said = shown_at(unix_now(), leaf, others, &[root], false);
        assert!(!said.is_empty());
        for line in said {
            assert!(line.contains("Servers are shown no client"), "{line}");
            assert!(line.contains("EPICS_PVA_TLS_KEYCHAIN: keychain"), "{line}");
            assert!(words.iter().all(|words| line.contains(words)), "{line}");
        }
        // Nor would the peer have taken it.
        let mut chain = vec![leaf.der()];
        chain.extend(others.iter().map(|other| other.der()));
        let server = ServerConfig::builder()
            .with_no_client_auth()
            .with_single_cert(chain, leaf.private_key())
            .unwrap();
        let (_dir, ca) = ca_keychains(&[root]).remove(0);
        let client = client_config(None, Some((ca, None))).unwrap().unwrap();
        handshake(&server, (*client.config).clone()).expect_err("it has expired");
    }

    #[test]
    fn an_expired_certificate_is_not_shown() {
        let site = Party::root("Site Root");
        let dated = expired(named("ioc", rcgen::IsCa::ExplicitNoCa));
        let words = ["its certificate CN=ioc expired on Fri, 01 Jan 2021 00:00:00 +0000"];
        let leaf = site.issue(dated.clone());
        for others in [&[&site][..], &[]] {
            not_shown(&leaf, others, &site, &words);
        }
        not_shown(&Party::self_signed(dated.clone()), &[], &site, &words);
        // The root it names is not its own.
        not_shown(&leaf, &[&Party::root("Other Root")], &site, &words);
        let issuing = site.issue(expired(named("Issuing CA", CA)));
        not_shown(&issuing.issue(dated), &[&issuing, &site], &site, &words);
    }

    const EXPIRED: [&str; 1] = ["its certificate CN=ioc expired on Fri, 01 Jan 2021"];

    #[test]
    fn a_renewed_certificate_is_shown_before_or_after_the_expired_one() {
        let site = Party::root("Site Root");
        let ioc = || named("ioc", rcgen::IsCa::ExplicitNoCa);
        let old = site.issue(expired(ioc()));
        let renewed = site.certify(&old, ioc());
        shown_in_silence(&old, &[&renewed, &site], &[&site]);
        shown_in_silence(&renewed, &[&old, &site], &[&site]);
        // Without a root in the file, the peers have it.
        shown_in_silence(&old, &[&renewed], &[&site]);

        let next = site.certify(&old, not_yet_valid(ioc()));
        not_shown(&old, &[&next, &site], &site, &EXPIRED);
        shown_in_silence(&renewed, &[&next, &site], &[&site]);
    }

    /// A clock that is behind makes the old one look valid.
    #[test]
    fn a_certificate_that_is_not_valid_yet_keeps_its_place_before_an_older_one() {
        let site = Party::root("Site Root");
        let ioc = || named("ioc", rcgen::IsCa::ExplicitNoCa);
        let current = site.issue(not_yet_valid(ioc()));
        let mut dated = ioc();
        dated.not_after = rcgen::date_time_ymd(2100, 1, 1);
        let old = site.certify(&current, dated);
        let start = rcgen::date_time_ymd(2200, 1, 1).unix_timestamp();
        let words = ["its certificate CN=ioc is not valid before Wed, 01 Jan 2200"];
        for others in [&[&old, &site][..], &[&old]] {
            shown_with_an_error_at(start, &current, others, &[&site], &words);
        }
    }

    #[test]
    fn a_renewed_certificate_of_the_same_issuer_is_shown_without_its_root() {
        let [site, other] = ["Site Root", "Other Root"].map(Party::root);
        let ioc = || named("ioc", rcgen::IsCa::ExplicitNoCa);
        let old = site.issue(expired(ioc()));
        let renewed = site.certify(&old, ioc());
        let words = ["to no root in the file", "of CN=Site Root"];
        shown_with_an_error(&old, &[&renewed, &other], &[&site], &words);
        let mut dated = ioc();
        dated.not_after = rcgen::date_time_ymd(2100, 1, 1);
        let rooted = other.certify(&old, dated);
        shown_in_silence(&old, &[&renewed, &rooted, &other], &[&other]);

        // Another CA of the same name, told apart only by the key id.
        let site_2 = Party::root("Site Root");
        let renewed = site_2.certify(&old, ioc());
        not_shown(&old, &[&renewed], &site, &EXPIRED);
        shown_in_silence(&old, &[&renewed, &site_2], &[&site_2]);
        let mut without_key_id = ioc();
        without_key_id.use_authority_key_identifier_extension = false;
        let renewed = site_2.certify(&old, without_key_id);
        shown_in_silence(&old, &[&renewed], &[&site_2]);

        // The CA was renewed too, but the file has its expired certificate.
        let old_root = Party::self_signed(expired(named("Site Root", CA)));
        let key = rcgen::KeyPair::try_from(old_root.key.serialize_der()).unwrap();
        let cert = named("Site Root", CA).self_signed(&key).unwrap();
        let new_root = Party { cert, key };
        let old = old_root.issue(expired(ioc()));
        let renewed = new_root.certify(&old, ioc());
        let words = ["leads to CN=Site Root", "expired"];
        shown_with_an_error(&old, &[&renewed, &old_root], &[&new_root], &words);
    }

    /// Certificates for the key of `ioc` that peers of `site` refuse, or that
    /// identify no server and no client. All end in 4096, as rcgen has it.
    fn not_to_be_shown(ioc: &Party) -> [Party; 4] {
        let no_ca = rcgen::IsCa::ExplicitNoCa;
        let self_signed = |is_ca| {
            let key = rcgen::KeyPair::try_from(ioc.key.serialize_der()).unwrap();
            let cert = named("ioc", is_ca).self_signed(&key).unwrap();
            Party { cert, key }
        };
        let other = Party::root("Other Root");
        [
            self_signed(CA),
            self_signed(no_ca.clone()),
            other.certify(ioc, named("ioc", no_ca.clone())),
            other
                .intermediate("Other CA")
                .certify(ioc, named("ioc", no_ca)),
        ]
    }

    #[test]
    fn a_later_certificate_for_the_key_takes_no_place_that_it_cannot_fill() {
        let site = Party::root("Site Root");
        let mut dated = named("ioc", rcgen::IsCa::ExplicitNoCa);
        dated.not_after = rcgen::date_time_ymd(2100, 1, 1);
        let ioc = site.issue(dated.clone());
        for later in &not_to_be_shown(&ioc) {
            shown_in_silence(&ioc, &[later, &site], &[&site]);
        }
        let old = site.issue(expired(dated.clone()));
        let renewed = site.certify(&old, dated);
        for later in &not_to_be_shown(&old) {
            not_shown(&old, &[later, &site], &site, &EXPIRED);
            shown_in_silence(&old, &[later, &renewed, &site], &[&site]);
        }
        let [a_ca, no_cas @ ..] = &not_to_be_shown(&old);
        not_shown(&old, &[a_ca], &site, &EXPIRED);
        for later in no_cas {
            not_shown(&old, &[later], &site, &EXPIRED);
            shown_in_silence(&old, &[later, &renewed], &[&site]);
        }
        // Most peers refuse one that leads to an expired root, or to its root
        // through an expired intermediate.
        let old_root = Party::self_signed(expired(named("Site Root", CA)));
        let renewed = old_root.certify(&old, named("ioc", rcgen::IsCa::ExplicitNoCa));
        not_shown(&old, &[&renewed, &old_root], &old_root, &EXPIRED);
        let issuing = site.issue(expired(named("Issuing CA", CA)));
        let renewed = issuing.certify(&old, named("ioc", rcgen::IsCa::ExplicitNoCa));
        for others in [&[&renewed, &issuing, &site][..], &[&renewed, &issuing]] {
            not_shown(&old, others, &site, &EXPIRED);
        }
    }

    /// `cert` as `openssl x509 -req` makes it without `-extfile`.
    fn of_version_1(cert: &CertificateDer<'_>, issuer: &Party) -> CertificateDer<'static> {
        const VERSION_3: [u8; 5] = [0xA0, 3, 2, 1, 2];
        const ECDSA_WITH_SHA256: [u8; 12] = [0x30, 10, 6, 8, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 4, 3, 2];
        let (_, cert) = X509Certificate::from_der(cert).unwrap();
        let (tbs, key) = (cert.tbs_certificate.as_ref(), cert.public_key().raw);
        let at = |part: &[u8]| tbs.windows(part.len()).position(|at| at == part).unwrap();
        let tbs = der_sequence_wrap(&tbs[at(&VERSION_3) + VERSION_3.len()..at(key) + key.len()]);
        let provider = ServerConfig::builder().crypto_provider().clone();
        let signer = provider.key_provider.load_private_key(issuer.private_key());
        let signer = signer.unwrap();
        let signer = signer.choose_scheme(&[rustls::SignatureScheme::ECDSA_NISTP256_SHA256]);
        let signature = signer.unwrap().sign(&tbs).unwrap();
        let bits = [&[3, signature.len() as u8 + 1, 0], &signature[..]].concat();
        der_sequence_wrap(&[&tbs[..], &ECDSA_WITH_SHA256, &bits].concat()).into()
    }

    /// rustls makes no configuration with a certificate of version 1.
    #[test]
    fn a_renewed_certificate_of_version_1_does_not_take_the_place_of_the_expired_one() {
        let site = Party::root("Site Root");
        let ioc = || named("ioc", rcgen::IsCa::ExplicitNoCa);
        let old = site.issue(expired(ioc()));
        let renewed = of_version_1(&site.certify(&old, ioc()).der(), &site);
        for is_client in [false, true] {
            let contents = Contents {
                certs: [old.der(), renewed.clone(), site.der()]
                    .map(|cert| (cert, None))
                    .into(),
                key: Some((old.private_key(), None)),
            };
            let keychain = contents.into_keychain(Path::new("keychain"), is_client);
            assert_eq!(keychain.unwrap().identity.unwrap().leaf, old.der());
        }
    }

    /// Two certificates for one key, one for servers and one for clients.
    #[test]
    fn a_certificate_for_the_other_role_does_not_take_the_place_of_an_expired_one() {
        use rcgen::ExtendedKeyUsagePurpose::{ClientAuth, ServerAuth};
        let site = Party::root("Site Root");
        let of_role = |role| {
            let mut params = named("ioc", rcgen::IsCa::ExplicitNoCa);
            params.extended_key_usages = vec![role];
            params
        };
        let peer = site.leaf("peer");
        let (_dir, peer) = keychains(&peer, &[&site]).remove(0);
        // Whether a server serves TLS and whether a client shows a certificate.
        let shown = |first: &Party, second: &Party| {
            let shown: Vec<_> = keychains(first, &[second, &site])
                .into_iter()
                .map(|(_dir, path)| {
                    let client = client_config(Some((path.clone(), None)), None);
                    let client = (*client.unwrap().unwrap().config).clone();
                    let by = server_config(&peer, None, false).unwrap();
                    let is_shown = handshake(&by.config, client).unwrap().is_some();
                    let server = server_config(&path, None, false).map(|server| {
                        let client = client_config(Some((peer.clone(), None)), None);
                        let client = (*client.unwrap().unwrap().config).clone();
                        handshake(&server.config, client).unwrap();
                    });
                    let server = server.map_err(|e| match e {
                        TlsConfigError::OutOfDate { .. } => "expired",
                        TlsConfigError::LeafEkuForbidsRole { .. } => "for clients",
                        e => panic!("{e}"),
                    });
                    (server, is_shown)
                })
                .collect();
            assert!(shown.iter().all(|each| *each == shown[0]), "{shown:?}");
            shown.into_iter().next().unwrap()
        };

        let (server, client) = (of_role(ServerAuth), of_role(ClientAuth));
        let own = site.issue(server.clone());
        let second = site.certify(&own, client.clone());
        assert_eq!(shown(&own, &second), (Ok(()), false));
        assert_eq!(shown(&second, &own), (Err("for clients"), true));

        let old = site.issue(expired(server.clone()));
        let second = site.certify(&old, client.clone());
        assert_eq!(shown(&old, &second), (Err("expired"), true));
        let old = site.issue(expired(client));
        let second = site.certify(&old, server);
        assert_eq!(shown(&old, &second), (Ok(()), false));
    }

    /// The clock of this host may be the wrong one, whatever else it makes
    /// look early.
    #[test]
    fn a_certificate_that_is_not_valid_yet_is_shown() {
        let site = Party::root("Site Root");
        let other = Party::root("Other Root");
        let early = |cn, is_ca| not_yet_valid(named(cn, is_ca));
        let leaf = site.issue(early("ioc", rcgen::IsCa::ExplicitNoCa));
        let words = [
            "its certificate CN=ioc is not valid before Wed, 01 Jan 2200 00:00:00 +0000, \
             and this host's clock, which may be wrong, says ",
            "only peers whose clock is past that date accept it",
        ];
        let start = rcgen::date_time_ymd(2200, 1, 1).unix_timestamp();
        for others in [&[&site][..], &[], &[&other]] {
            shown_with_an_error_at(start, &leaf, others, &[&site], &words);
        }
        let issuing = site.issue(early("Issuing CA", CA));
        let leaf = issuing.issue(early("ioc", rcgen::IsCa::ExplicitNoCa));
        shown_with_an_error_at(start, &leaf, &[&issuing, &site], &[&site], &words);
    }

    /// What this host makes of a keychain at the time `now`.
    fn standing_at(now: i64, leaf: &Party, others: &[&Party]) -> Standing {
        let others = others.iter().map(|other| other.der()).collect();
        CaCerts::sort(Path::new("keychain"), others).standing(&leaf.der(), now)
    }

    #[test]
    fn a_certificate_is_held_back_from_the_second_that_every_peer_refuses_it() {
        let site = Party::root("Site Root");
        let mut dated = named("ioc", rcgen::IsCa::ExplicitNoCa);
        dated.not_before = rcgen::date_time_ymd(2020, 1, 1);
        dated.not_after = rcgen::date_time_ymd(2021, 1, 1);
        let (start, end) = (
            dated.not_before.unix_timestamp(),
            dated.not_after.unix_timestamp(),
        );
        let leaf = site.issue(dated);
        let peer = site.leaf("peer");
        let accepted_at = |now: i64| {
            let own = ServerConfig::builder()
                .with_no_client_auth()
                .with_single_cert(vec![leaf.der()], leaf.private_key())
                .unwrap();
            let (_dir, ca) = ca_keychains(&[&site]).remove(0);
            let client = client_config(None, Some((ca, None))).unwrap().unwrap();
            let mut client = (*client.config).clone();
            client.time_provider = Arc::new(Clock(now));
            let as_server = handshake(&own, client).is_ok();

            let (_dir, path) = keychains(&peer, &[&site]).remove(0);
            let server = server_config(&path, None, true).unwrap();
            let mut server = (*server.config).clone();
            server.time_provider = Arc::new(Clock(now));
            let as_client = handshake(&server, client_of(&site, &leaf, &[])).is_ok();
            assert_eq!(as_server, as_client);
            as_server
        };
        for now in [start, end - 1, end] {
            assert_eq!(standing_at(now, &leaf, &[&site]), Standing::Good);
            assert!(accepted_at(now));
        }
        for now in [end + 1, end + 2] {
            let standing = standing_at(now, &leaf, &[&site]);
            assert!(matches!(standing, Standing::OutOfDate(_)), "{standing:?}");
            assert!(!accepted_at(now));
        }
        // Refused for now, and accepted once the date is past.
        let standing = standing_at(start - 1, &leaf, &[&site]);
        assert!(matches!(standing, Standing::Doubtful(_)), "{standing:?}");
        assert!(!accepted_at(start - 1));
    }

    #[test]
    fn a_clock_that_is_not_set_holds_no_certificate_back() {
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Issuing CA");
        let leaf = issuing.leaf("ioc");
        let own_root = Party::self_signed(named("ioc", rcgen::IsCa::ExplicitNoCa));
        let said = "its certificate CN=ioc is not valid before Wed, 01 Jan 1975 00:00:00 +0000, \
                    and this host's clock, which may be wrong, says Thu, 01 Jan 1970 00:00:00 \
                    +0000: only peers whose clock is past that date accept it";
        for (leaf, others) in [
            (&leaf, &[&issuing, &site][..]),
            (&leaf, &[&issuing]),
            (&leaf, &[&site]),
            (&own_root, &[]),
        ] {
            let standing = standing_at(0, leaf, others);
            assert_eq!(standing, Standing::Doubtful(said.to_string()));
        }
    }

    #[test]
    fn an_expired_intermediate_is_an_error_where_the_file_has_no_other_way_to_a_root() {
        let site = Party::root("Site Root");
        let issuing = site.issue(expired(named("Issuing CA", CA)));
        let leaf = issuing.leaf("ioc");
        let renewed = site.certify(&issuing, named("Issuing CA", CA));
        shown_in_silence(&leaf, &[&issuing, &renewed, &site], &[&site]);
        shown_in_silence(&leaf, &[&renewed, &issuing], &[&site]);

        let words = [
            "its certificate CN=ioc leads to its root through CN=Issuing CA, \
             which expired on Fri, 01 Jan 2021 00:00:00 +0000",
            "only peers that already hold another certificate of that CA accept",
        ];
        // Its CA is a root by now, whose certificate under an older one has
        // run out.
        let itself = Party::self_signed(named("Issuing CA", CA));
        let under_older = site.certify(&itself, expired(named("Issuing CA", CA)));
        let leaf = itself.leaf("ioc");
        for others in [
            &[&under_older, &site][..],
            &[&site, &under_older],
            &[&under_older],
        ] {
            shown_with_an_error(&leaf, others, &[&itself], &words);
        }
        let early = site.certify(&itself, not_yet_valid(named("Issuing CA", CA)));
        let words = [
            "through CN=Issuing CA, which is not valid before Wed, 01 Jan 2200 00:00:00 +0000",
            "this host's clock, which may be wrong",
        ];
        shown_with_an_error(&leaf, &[&early, &site], &[&itself], &words);
    }

    #[test]
    fn a_certificate_some_peers_accept_is_shown() {
        let site = Party::root("Site Root");
        let other = Party::root("Other Root");
        let issuing = site.intermediate("Issuing CA");
        let leaf = issuing.leaf("ioc");
        shown_in_silence(&leaf, &[&issuing, &site], &[&site]);
        shown_in_silence(&leaf, &[&issuing, &site, &other], &[&site]);
        shown_in_silence(&leaf, &[&other, &site, &issuing], &[&site]);
        shown_in_silence(&leaf, &[&issuing], &[&site]);
        shown_in_silence(&site.leaf("ioc"), &[], &[&site]);

        let words = [
            "no CA certificate of CN=Site Root",
            "already hold CN=Site Root",
        ];
        shown_with_an_error(&site.leaf("ioc"), &[&other], &[&site], &words);
        shown_with_an_error(&leaf, &[&issuing, &other], &[&site], &words);

        let crossed = other.certify(&issuing, named("Issuing CA", CA));
        shown_in_silence(&leaf, &[&issuing, &crossed, &site], &[&site, &other]);
        shown_in_silence(&leaf, &[&crossed, &issuing, &site], &[&site, &other]);
        let old = site.certify(&issuing, expired(named("Issuing CA", CA)));
        let words = ["no CA certificate of CN=Other Root"];
        shown_with_an_error(&leaf, &[&old, &crossed, &site], &[&other], &words);

        let old_root = Party::self_signed(expired(named("Old Root", CA)));
        let words = ["CN=Old Root, which expired", "pvxs refuses it"];
        shown_with_an_error(&old_root.leaf("ioc"), &[&old_root], &[&old_root], &words);
    }

    #[test]
    fn an_intermediate_left_out_beside_its_root_is_an_error_on_the_console() {
        let site = Party::root("Site Root");
        let leaf = site.intermediate("Issuing CA").leaf("ioc");
        for (_dir, path) in keychains(&leaf, &[&site]) {
            for load in [
                (|path| server_config(path, None, true).map(drop)) as fn(&Path) -> _,
                |path| client_config(Some((path.to_path_buf(), None)), None).map(drop),
            ] {
                let said = epics_base_rs::runtime::log::ErrlogCapture::start();
                load(&path).unwrap();
                let said = said.finish();
                assert_eq!(said.len(), 1, "{said:?}");
                assert!(said[0].contains("no CA certificate of CN=Issuing CA"));
                assert!(said[0].contains("if it is an intermediate"));
            }
        }
    }

    #[test]
    fn a_self_signed_certificate_is_its_own_root() {
        let leaf = Party::self_signed(named("ioc", rcgen::IsCa::ExplicitNoCa));
        let other = Party::root("Other Root");
        let said = epics_base_rs::runtime::log::ErrlogCapture::start();
        for others in [&[][..], &[&other]] {
            for (_dir, path) in keychains(&leaf, others) {
                let server = server_config(&path, None, false).unwrap();
                handshake(&server.config, client_of(&leaf, &other.leaf("peer"), &[])).unwrap();
            }
        }
        let mut said = said.finish();
        said.retain(|line| !line.contains(NO_CLIENT_IS_ASKED));
        assert!(said.is_empty(), "{said:?}");
    }

    #[test]
    fn a_client_keychain_of_cas_only_authenticates_servers() {
        let site = Party::root("Site Root");
        let other = Party::root("Other Root");
        let own = site.leaf("ioc");
        let (_dir, server) = keychains(&own, &[&site]).remove(0);
        let server = server_config(&server, None, false).unwrap();

        for trusted in [&[&site][..], &[&other, &site]] {
            for (_dir, path) in ca_keychains(trusted) {
                let client = client_config(Some((path, None)), None).unwrap().unwrap();
                let shown = handshake(&server.config, (*client.config).clone());
                assert_eq!(shown, Ok(None), "no key, so no client certificate");
            }
        }
        for (_dir, path) in ca_keychains(&[&other]) {
            let client = client_config(Some((path, None)), None).unwrap().unwrap();
            handshake(&server.config, (*client.config).clone())
                .expect_err("Other Root did not issue this server");
        }
    }

    #[test]
    fn the_ca_keychain_adds_to_the_client_keychain() {
        let site = Party::root("Site Root");
        let other = Party::root("Other Root");
        let alice = other.leaf("alice");
        let servers = [&site, &other].map(|root| {
            let (_dir, path) = keychains(&root.leaf("ioc"), &[root]).remove(0);
            server_config(&path, None, false).unwrap()
        });
        for (_dir, path) in keychains(&alice, &[&other]) {
            let (_ca_dir, ca_path) = ca_keychains(&[&site]).remove(0);
            let client = client_config(Some((path, None)), Some((ca_path, None)))
                .unwrap()
                .unwrap();
            assert_eq!(client.trust_roots.len(), 2);
            for server in &servers {
                let config = ClientConfig::builder()
                    .with_root_certificates(client.trust_roots.clone())
                    .with_no_client_auth();
                handshake(&server.config, config).unwrap();
            }
        }
    }

    /// rustls's own default is chosen once for the whole process, and is a
    /// panic where a second provider is linked in.
    #[test]
    fn the_application_chooses_the_crypto_provider() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_DISABLE", None::<&str>)]) {
            return;
        }
        let site = Party::root("Site Root");
        let files = keychains(&site.leaf("ioc"), &[&site]);
        let suites = || {
            files.iter().flat_map(|(_dir, path)| {
                let server = server_config(path, None, true).unwrap().config;
                let client = client_config(Some((path.clone(), None)), None)
                    .unwrap()
                    .unwrap();
                [server.crypto_provider(), client.config.crypto_provider()]
                    .map(|provider| provider.cipher_suites.len())
            })
        };
        let mut chosen = rustls::crypto::ring::default_provider();
        assert!(suites().all(|count| count == chosen.cipher_suites.len()));

        chosen.cipher_suites.truncate(1);
        chosen
            .install_default()
            .expect("loading a keychain has chosen for the application");
        assert!(suites().all(|count| count == 1));
    }

    #[test]
    fn the_ca_keychain_may_hold_the_key_of_its_root() {
        let site = Party::root("Site Root");
        let (_dir, server) = keychains(&site.leaf("ioc"), &[&site]).remove(0);
        let server = server_config(&server, None, false).unwrap();
        for (_dir, path) in keychains(&site, &[]) {
            let client = client_config(None, Some((path, None))).unwrap().unwrap();
            let shown = handshake(&server.config, (*client.config).clone());
            assert_eq!(shown, Ok(None), "a CA is no client certificate");
        }
    }

    #[test]
    fn a_key_in_the_ca_keychain_is_not_read() {
        // An X25519 key, which signs nothing.
        const NO_SIGNER: &str = "-----BEGIN PRIVATE KEY-----\n\
            MC4CAQAwBQYDK2VuBCIEIAcHBwcHBwcHBwcHBwcHBwcHBwcHBwcHBwcHBwcHBwcH\n\
            -----END PRIVATE KEY-----\n";
        const WITH_HEADERS: &str = "-----BEGIN RSA PRIVATE KEY-----\n\
            Proc-Type: 4,ENCRYPTED\nDEK-Info: AES-256-CBC,00\n\nAAAA\n\
            -----END RSA PRIVATE KEY-----\n";
        let site = Party::root("Site Root");
        let another = rcgen::KeyPair::generate().unwrap();
        let mut files: Vec<_> = [
            another.serialize_pem(),
            another
                .serialize_pem()
                .replace("PRIVATE KEY", "ENCRYPTED PRIVATE KEY"),
            WITH_HEADERS.to_string(),
            NO_SIGNER.to_string(),
        ]
        .iter()
        .map(|key| write_temp((key.clone() + &site.cert.pem()).as_bytes()))
        .collect();
        #[cfg(feature = "pkcs12")]
        {
            let no_signer = rustls_pemfile::private_key(&mut NO_SIGNER.as_bytes());
            for (bag_id, bag_value) in [
                (
                    "1.2.840.113549.1.12.10.1.1",
                    no_signer.unwrap().unwrap().secret_der().to_vec(),
                ),
                ("1.2.840.113549.1.12.10.1.2", vec![0x30, 0]),
            ] {
                let bag = p12::OtherBag {
                    bag_id: bag_id.parse().unwrap(),
                    bag_value,
                };
                let key = safe_bag(p12::SafeBagKind::OtherBagKind(bag), None);
                let bags = [key, cert_bag(&site.der(), None)];
                files.push(write_temp(&legacy_p12(&bags, &bmp_password(""))));
            }
        }
        let (_dir, server) = keychains(&site.leaf("ioc"), &[&site]).remove(0);
        let server = server_config(&server, None, false).unwrap();
        for (_dir, path) in files {
            let client = client_config(None, Some((path, None))).unwrap().unwrap();
            let shown = handshake(&server.config, (*client.config).clone());
            assert_eq!(shown, Ok(None));
        }
    }

    /// Keychains with a root whose own certificate cannot be a client's: that
    /// of an IOC host's server, and a CA with its key.
    fn keychains_of_no_client(site: &Party) -> Vec<(tempfile::TempDir, PathBuf)> {
        let mut params = named("ioc", rcgen::IsCa::ExplicitNoCa);
        params.extended_key_usages = vec![rcgen::ExtendedKeyUsagePurpose::ServerAuth];
        let mut files = keychains(&site.issue(params), &[site]);
        files.extend(keychains(&site.intermediate("Site Issuing CA"), &[site]));
        files.extend(keychains(site, &[]));
        files
    }

    #[test]
    fn a_client_shows_no_certificate_that_cannot_be_its_own() {
        let site = Party::root("Site Root");
        let (_dir, server) = keychains(&site.leaf("ioc"), &[&site]).remove(0);
        let server = |require| server_config(&server, None, require).unwrap().config;
        for (_dir, path) in keychains_of_no_client(&site) {
            let client = client_config(Some((path, None)), None).unwrap().unwrap();
            let shown = handshake(&server(false), (*client.config).clone());
            assert_eq!(shown, Ok(None));
            handshake(&server(true), (*client.config).clone())
                .expect_err("the server wants a client certificate");
        }
    }

    /// What `load` makes of `path`: whether there is TLS, and the warnings
    /// about it.
    fn tls_on<T>(
        load: fn() -> Result<Option<T>, TlsConfigError>,
        variable: &str,
        path: &Path,
    ) -> (Result<bool, TlsConfigError>, Vec<String>) {
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process(variable, path) };
        let errlog = epics_base_rs::runtime::log::ErrlogCapture::start();
        let loaded = load().map(|config| config.is_some());
        (loaded, errlog.finish())
    }

    fn server_on(variable: &str, path: &Path) -> (Result<bool, TlsConfigError>, Vec<String>) {
        tls_on(load_server_config, variable, path)
    }

    fn client_on(variable: &str, path: &Path) -> (Result<bool, TlsConfigError>, Vec<String>) {
        tls_on(load_client_config, variable, path)
    }

    /// Keychains that load but have nothing to identify a server with: CAs
    /// only, a CA and its key, and a certificate for clients only.
    fn keychains_of_no_server(site: &Party) -> Vec<(tempfile::TempDir, PathBuf)> {
        let mut params = named("alice", rcgen::IsCa::ExplicitNoCa);
        params.extended_key_usages = vec![rcgen::ExtendedKeyUsagePurpose::ClientAuth];
        let alice = site.issue(params);
        let mut files = ca_keychains(&[site]);
        files.extend(keychains(site, &[]));
        files.extend(keychains(&alice, &[site]));
        files
    }

    #[test]
    fn a_shared_keychain_of_no_server_leaves_the_server_without_tls() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", "client_cert=optional")]) {
            return;
        }
        let site = Party::root("Site Root");
        for (_dir, path) in keychains_of_no_server(&site) {
            let (loaded, warned) = server_on("EPICS_PVA_TLS_KEYCHAIN", &path);
            assert!(!loaded.unwrap(), "{path:?}");
            let [line] = &warned[..] else {
                panic!("one warning, not {warned:?}");
            };
            assert!(line.contains("Disabled for server"), "{line}");
            assert!(line.contains("EPICS_PVA_TLS_KEYCHAIN"), "{line}");
        }
        for (_dir, path) in keychains(&site.leaf("ioc"), &[&site]) {
            let (loaded, warned) = server_on("EPICS_PVA_TLS_KEYCHAIN", &path);
            assert!(loaded.unwrap(), "{path:?}");
            assert_eq!(warned, [""; 0]);
        }
    }

    #[test]
    fn a_shared_keychain_that_does_not_load_is_refused() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", None::<&str>)]) {
            return;
        }
        let (_dir, garbage) = write_temp(b"no keychain");
        for path in [Path::new("/no-such-dir/shared.p12"), &garbage] {
            let (loaded, warned) = server_on("EPICS_PVA_TLS_KEYCHAIN", path);
            loaded.expect_err("not a client's keychain either");
            assert_eq!(warned, [""; 0]);
        }
    }

    /// `leaf` with its key and `root`, the key under a label that this build
    /// has no reader for.
    fn with_unread_key(leaf: &Party, root: &Party, label: &str) -> (tempfile::TempDir, PathBuf) {
        let key = leaf.key.serialize_pem().replace("PRIVATE KEY", label);
        write_temp((leaf.cert.pem() + &key + &root.cert.pem()).as_bytes())
    }

    /// Whoever reads an error can copy the path out of it: a backslash, of which
    /// Windows' paths are full, stands there once.
    #[test]
    fn an_error_shows_the_path_as_it_was_given() {
        let given = r"C:\Users\ioc\keychain.p12";
        let path = || PathBuf::from(given);
        let source = || std::io::Error::other("why");
        let reason = || "why".to_string();
        for error in [
            TlsConfigError::Io {
                path: path(),
                source: source(),
            },
            TlsConfigError::Pem {
                path: path(),
                source: source(),
            },
            TlsConfigError::NoCert(path()),
            TlsConfigError::NoKey(path()),
            TlsConfigError::Pkcs12 {
                path: path(),
                reason: reason(),
            },
            TlsConfigError::Pkcs12Disabled(path()),
            TlsConfigError::LeafIsCa(path()),
            TlsConfigError::LeafEkuForbidsRole {
                path: path(),
                role: "SSL Client",
            },
            TlsConfigError::LeafInvalid {
                path: path(),
                reason: reason(),
            },
            TlsConfigError::OutOfDate {
                variable: "EPICS_PVA_TLS_KEYCHAIN",
                path: path(),
                reason: reason(),
            },
        ] {
            let shown = error.to_string();
            assert!(shown.contains(&format!("\"{given}\"")), "{shown}");
        }
    }

    #[test]
    fn a_key_that_cannot_be_read_is_not_a_missing_key() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", None::<&str>)]) {
            return;
        }
        let site = Party::root("Site Root");
        let ioc = site.leaf("ioc");
        let mut files = Vec::new();
        for label in [
            "ENCRYPTED PRIVATE KEY",
            "DSA PRIVATE KEY",
            "OPENSSH PRIVATE KEY",
        ] {
            files.push((label, with_unread_key(&ioc, &site, label)));
        }
        #[cfg(feature = "pkcs12")]
        {
            let bag = p12::OtherBag {
                bag_id: "1.2.840.113549.1.12.10.1.6".parse().unwrap(),
                bag_value: vec![0x30, 0],
            };
            let nested = safe_bag(p12::SafeBagKind::OtherBagKind(bag), None);
            let bags = [cert_bag(&site.der(), None), nested];
            let file = write_temp(&legacy_p12(&bags, &bmp_password("")));
            files.push(("nested PKCS#12 SafeContents", file));
        }
        let refused = |what: &str, path: &Path, on: (Result<bool, TlsConfigError>, Vec<String>)| {
            let refused = on.0.unwrap_err().to_string();
            assert!(refused.contains(what), "{refused}");
            assert!(refused.contains(path.to_str().unwrap()), "{refused}");
            assert_eq!(on.1, [""; 0]);
        };
        for (what, (_dir, path)) in &files {
            refused(what, path, server_on("EPICS_PVA_TLS_KEYCHAIN", path));
            refused(what, path, client_on("EPICS_PVA_TLS_KEYCHAIN", path));
        }
        for (what, (_dir, path)) in &files {
            refused(what, path, server_on("EPICS_PVAS_TLS_KEYCHAIN", path));
        }
    }

    /// What `openssl ecparam -genkey` writes before the key.
    #[test]
    fn a_pem_section_that_is_no_key_is_passed_over() {
        let params =
            "-----BEGIN EC PARAMETERS-----\nBggqhkjOPQMBBw==\n-----END EC PARAMETERS-----\n";
        let site = Party::root("Site Root");
        let ioc = site.leaf("ioc");
        let (_dir, path) =
            write_temp((ioc.cert.pem() + params + &ioc.key.serialize_pem()).as_bytes());
        server_config(&path, None, false).unwrap();
        let (_dir, path) = write_temp((site.cert.pem() + params).as_bytes());
        client_config(Some((path, None)), None).unwrap().unwrap();
    }

    fn a_keychain_of_no_server_is_refused(variable: &str) {
        let site = Party::root("Site Root");
        for (_dir, path) in keychains_of_no_server(&site) {
            let (loaded, _) = server_on(variable, &path);
            assert!(
                matches!(
                    loaded,
                    Err(TlsConfigError::NoKey(_)
                        | TlsConfigError::LeafIsCa(_)
                        | TlsConfigError::LeafEkuForbidsRole { .. })
                ),
                "{loaded:?}"
            );
        }
        for (_dir, path) in keychains(&site.leaf("ioc"), &[&site]) {
            assert!(server_on(variable, &path).0.unwrap(), "{path:?}");
        }
    }

    #[test]
    fn a_servers_own_keychain_must_identify_it() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", None::<&str>)]) {
            return;
        }
        a_keychain_of_no_server_is_refused("EPICS_PVAS_TLS_KEYCHAIN");
    }

    #[test]
    fn requiring_client_certificates_needs_a_server_certificate() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_OPTIONS", "client_cert=require")]) {
            return;
        }
        a_keychain_of_no_server_is_refused("EPICS_PVA_TLS_KEYCHAIN");
        a_keychain_of_no_server_is_refused("EPICS_PVAS_TLS_KEYCHAIN");
    }

    #[test]
    fn a_shared_keychain_of_no_client_leaves_the_client_without_a_certificate() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_CA_KEYCHAIN", None::<&str>)]) {
            return;
        }
        let one_warning = |on: (Result<bool, TlsConfigError>, Vec<String>)| {
            assert!(on.0.unwrap());
            let [line] = &on.1[..] else {
                panic!("one warning, not {:?}", on.1);
            };
            assert!(line.contains("no client certificate"), "{line}");
            assert!(line.contains("EPICS_PVA_TLS_KEYCHAIN"), "{line}");
        };
        let site = Party::root("Site Root");
        for (_dir, path) in keychains_of_no_client(&site) {
            one_warning(client_on("EPICS_PVA_TLS_KEYCHAIN", &path));
        }
        let (_ca_dir, ca_path) = ca_keychains(&[&site]).remove(0);
        // SAFETY: no other thread of the child reads the environment.
        unsafe { own_process::set_in_own_process("EPICS_PVA_TLS_CA_KEYCHAIN", &ca_path) };
        for (_dir, path) in keychains(&site.intermediate("Site Issuing CA"), &[]) {
            one_warning(client_on("EPICS_PVA_TLS_KEYCHAIN", &path));
        }
    }

    #[test]
    fn a_shared_keychain_without_a_root_leaves_the_client_without_tls() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_CA_KEYCHAIN", None::<&str>)]) {
            return;
        }
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let mut files = keychains(&issuing.leaf("alice"), &[&issuing]);
        files.extend(ca_keychains(&[&issuing]));
        let of_no_client = keychains(&issuing, &[]);
        for (_dir, path) in files.iter().chain(&of_no_client) {
            let (loaded, warned) = client_on("EPICS_PVA_TLS_KEYCHAIN", path);
            assert!(!loaded.unwrap(), "{path:?}");
            let [line] = &warned[..] else {
                panic!("one warning, not {warned:?}");
            };
            assert!(line.contains("Disabled for client"), "{line}");
            assert!(line.contains("EPICS_PVA_TLS_KEYCHAIN"), "{line}");
            assert!(line.contains("signed by CN=Site Root"), "{line}");
        }
        let (_ca_dir, ca_path) = ca_keychains(&[&site]).remove(0);
        for (_dir, path) in &files {
            client_on("EPICS_PVA_TLS_KEYCHAIN", path).0.unwrap();
            let (loaded, warned) = client_on("EPICS_PVA_TLS_CA_KEYCHAIN", &ca_path);
            assert!(loaded.unwrap(), "{path:?}");
            assert_eq!(warned, [""; 0]);
        }
    }

    #[test]
    fn a_ca_keychain_without_a_root_is_refused() {
        if own_process::rerun_with_env(&[("EPICS_PVA_TLS_KEYCHAIN", None::<&str>)]) {
            return;
        }
        let site = Party::root("Site Root");
        let issuing = site.intermediate("Site Issuing CA");
        let (_dir, with_root) = ca_keychains(&[&site]).remove(0);
        for (_dir, path) in ca_keychains(&[&issuing]) {
            for shared in [Path::new(""), &with_root] {
                // SAFETY: no other thread of the child reads the environment.
                unsafe { own_process::set_in_own_process("EPICS_PVA_TLS_KEYCHAIN", shared) };
                let (loaded, warned) = client_on("EPICS_PVA_TLS_CA_KEYCHAIN", &path);
                let refused = loaded.unwrap_err().to_string();
                assert!(refused.contains("no root CA certificate"), "{refused}");
                assert_eq!(warned, [""; 0]);
            }
        }
    }

    /// Subjects of the certificates `CaCerts::sort` sends along and trusts.
    fn sorted(certs: &[&Party]) -> (Vec<String>, Vec<String>) {
        let sorted = CaCerts::sort(
            Path::new("keychain"),
            certs.iter().map(|cert| cert.der()).collect(),
        );
        (
            sorted
                .all
                .iter()
                .filter_map(|der| subject_common_name(der))
                .collect(),
            sorted
                .roots
                .roots
                .iter()
                .filter_map(anchor_common_name)
                .collect(),
        )
    }

    #[test]
    fn only_a_self_signed_ca_is_a_trust_anchor() {
        let root = Party::root("Root");
        let none = Vec::<String>::new();
        let one = |cn: &str| vec![cn.to_string()];

        assert_eq!(sorted(&[&root]), (one("Root"), one("Root")));
        let intermediate = root.intermediate("Intermediate");
        assert_eq!(
            sorted(&[&intermediate]),
            (one("Intermediate"), none.clone())
        );
        // The root's name on both ends, and the old root's signature.
        let rollover = root.issue(named("Root", CA));
        assert_eq!(sorted(&[&rollover]), (one("Root"), none.clone()));
        assert_eq!(sorted(&[&root.leaf("leaf")]), (none.clone(), none.clone()));

        let no_ca = Party::self_signed(named("no-ca", rcgen::IsCa::ExplicitNoCa));
        assert_eq!(sorted(&[&no_ca]), (none.clone(), none.clone()));
        let mut params = named("crl-only", CA);
        params.key_usages = vec![rcgen::KeyUsagePurpose::CrlSign];
        assert_eq!(sorted(&[&Party::self_signed(params)]), (none.clone(), none));
        let mut params = named("signer", CA);
        params.key_usages = vec![rcgen::KeyUsagePurpose::KeyCertSign];
        assert_eq!(
            sorted(&[&Party::self_signed(params)]),
            (one("signer"), one("signer"))
        );
    }

    /// Build a self-signed DER cert with explicit CA flag and EKU set,
    /// for the `validate_leaf_cert` boundary tests.
    fn leaf_with(
        cn: &str,
        is_ca: bool,
        ekus: &[rcgen::ExtendedKeyUsagePurpose],
    ) -> CertificateDer<'static> {
        let mut params =
            rcgen::CertificateParams::new(vec!["127.0.0.1".to_string()]).expect("leaf params");
        params.distinguished_name = rcgen::DistinguishedName::new();
        params
            .distinguished_name
            .push(rcgen::DnType::CommonName, cn);
        params.is_ca = if is_ca {
            rcgen::IsCa::Ca(rcgen::BasicConstraints::Unconstrained)
        } else {
            rcgen::IsCa::ExplicitNoCa
        };
        params.extended_key_usages = ekus.to_vec();
        let key = rcgen::KeyPair::generate().expect("leaf key");
        let cert = params.self_signed(&key).expect("self-signed leaf");
        CertificateDer::from(cert.der().to_vec())
    }

    /// pvxs `ossl.cpp:260` (`tls` `b3a10bf0`) — a CA certificate is rejected
    /// as the local end-entity identity (EXFLAG_CA), regardless of role.
    #[test]
    fn validate_leaf_rejects_ca_certificate() {
        let leaf = leaf_with("ca-as-identity", true, &[]);
        let p = Path::new("ca.p12");
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, false),
                Err(TlsConfigError::LeafIsCa(_))
            ),
            "CA cert must be rejected as a server identity"
        );
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, true),
                Err(TlsConfigError::LeafIsCa(_))
            ),
            "CA cert must be rejected as a client identity"
        );
    }

    /// pvxs/OpenSSL: an ABSENT extendedKeyUsage is accepted
    /// (`X509_get_extended_key_usage` returns UINT32_MAX = all usages).
    #[test]
    fn validate_leaf_absent_eku_is_accepted() {
        let leaf = leaf_with("no-eku", false, &[]);
        let p = Path::new("noeku.p12");
        assert!(validate_leaf_cert(&leaf, p, false).is_ok(), "server");
        assert!(validate_leaf_cert(&leaf, p, true).is_ok(), "client");
    }

    /// pvxs `ossl.cpp:263-266` (`tls` `b3a10bf0`) — a present EKU must carry
    /// the role bit: serverAuth-only is valid as a server identity, rejected
    /// as client.
    #[test]
    fn validate_leaf_server_auth_eku_role_gated() {
        let leaf = leaf_with(
            "server-only",
            false,
            &[rcgen::ExtendedKeyUsagePurpose::ServerAuth],
        );
        let p = Path::new("srv.p12");
        assert!(
            validate_leaf_cert(&leaf, p, false).is_ok(),
            "server accepts"
        );
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, true),
                Err(TlsConfigError::LeafEkuForbidsRole {
                    role: "SSL Client",
                    ..
                })
            ),
            "serverAuth-only must be rejected as a client identity"
        );
    }

    /// Symmetric: clientAuth-only is valid as a client identity, rejected
    /// as a server identity.
    #[test]
    fn validate_leaf_client_auth_eku_role_gated() {
        let leaf = leaf_with(
            "client-only",
            false,
            &[rcgen::ExtendedKeyUsagePurpose::ClientAuth],
        );
        let p = Path::new("cli.p12");
        assert!(validate_leaf_cert(&leaf, p, true).is_ok(), "client accepts");
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, false),
                Err(TlsConfigError::LeafEkuForbidsRole {
                    role: "SSL Server",
                    ..
                })
            ),
            "clientAuth-only must be rejected as a server identity"
        );
    }

    /// A cert carrying both serverAuth and clientAuth is valid for both
    /// roles.
    #[test]
    fn validate_leaf_both_eku_accepted_for_both_roles() {
        let leaf = leaf_with(
            "dual",
            false,
            &[
                rcgen::ExtendedKeyUsagePurpose::ServerAuth,
                rcgen::ExtendedKeyUsagePurpose::ClientAuth,
            ],
        );
        let p = Path::new("dual.p12");
        assert!(validate_leaf_cert(&leaf, p, false).is_ok(), "server");
        assert!(validate_leaf_cert(&leaf, p, true).is_ok(), "client");
    }

    /// pvxs/OpenSSL: `anyExtendedKeyUsage` maps to `XKU_ANYEKU` only, never
    /// the SSL_CLIENT/SSL_SERVER bits, so an any-only EKU is REJECTED for
    /// both roles (we match the literal pvxs `XKU_SSL_*` check, not "any").
    #[test]
    fn validate_leaf_any_eku_only_is_rejected() {
        let leaf = leaf_with("any-only", false, &[rcgen::ExtendedKeyUsagePurpose::Any]);
        let p = Path::new("any.p12");
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, false),
                Err(TlsConfigError::LeafEkuForbidsRole {
                    role: "SSL Server",
                    ..
                })
            ),
            "anyExtendedKeyUsage alone must not satisfy the server role"
        );
        assert!(
            matches!(
                validate_leaf_cert(&leaf, p, true),
                Err(TlsConfigError::LeafEkuForbidsRole {
                    role: "SSL Client",
                    ..
                })
            ),
            "anyExtendedKeyUsage alone must not satisfy the client role"
        );
    }

    #[test]
    fn subject_common_name_extracts_cn() {
        let (ca_cert, ca_key) = make_ca("CA");
        let leaf = make_leaf("my-account", &ca_cert, &ca_key);
        assert_eq!(subject_common_name(&leaf).as_deref(), Some("my-account"));
    }

    /// a peer-certificate CN with an embedded NUL must not be
    /// mapped to an ACF account. Without the rejection `subject_common_name`
    /// returns the full `"admin\0.evil"` string and the credential is built
    /// as that confused identity; the guard drops it so no `x509` credential
    /// is produced (matching pvxs leaving `method`/`account` at default).
    #[test]
    fn subject_common_name_rejects_embedded_nul_cn() {
        let (ca_cert, ca_key) = make_ca("CA");
        let leaf = make_leaf("admin\0.evil", &ca_cert, &ca_key);
        // Sanity: the CN really is the NUL-bearing one (the cert encodes it).
        assert_eq!(subject_common_name(&leaf), None);
        // And no credential is built from a NUL-bearing leaf CN.
        let server = server_trusting(&[&ca_cert]);
        assert!(server.peer_credentials(&[leaf]).is_none());
    }

    /// The same single helper guards the root-CA `authority`: a self-signed
    /// CA whose CN embeds a NUL yields a clean account from the leaf but an
    /// empty authority, never the truncated/confused authority string.
    #[test]
    fn nul_in_root_ca_cn_leaves_authority_empty() {
        let (ca_cert, ca_key) = make_ca("evil\0.ca");
        let leaf = make_leaf("svc-ok", &ca_cert, &ca_key);
        let server = server_trusting(&[&ca_cert]);
        let creds = server.peer_credentials(&[leaf]).expect("credentials");
        assert_eq!(creds.account, "svc-ok");
        assert_eq!(creds.authority, "");
    }

    /// The `len <= 0` arm: an empty CN is not a usable account
    /// either — pvxs `commonName()` rejects `len <= 0`, so the Rust port
    /// must drop it rather than build an empty-account credential.
    #[test]
    fn subject_common_name_rejects_empty_cn() {
        let (ca_cert, ca_key) = make_ca("CA");
        let leaf = make_leaf("", &ca_cert, &ca_key);
        assert_eq!(subject_common_name(&leaf), None);
        let server = server_trusting(&[&ca_cert]);
        assert!(server.peer_credentials(&[leaf]).is_none());
    }
}
