//! What a client's [`ClientTls`] means on the wire: the one place that decides
//! which protocols a SEARCH offers, which replies are taken and which servers are
//! dialled over TLS.

use std::sync::Arc;

use crate::auth::{ClientTls, TlsClientConfig};
use crate::error::PvaError;

/// The protocols a SEARCH offers, the preferred one first. `tcp` always, as
/// pvxs `tls` drops the names of a UDP SEARCH without it
/// (`udp_collector.cpp:443`).
pub(super) fn offered(tls: &ClientTls) -> &'static [&'static str] {
    match tls {
        ClientTls::Off => &["tcp"],
        ClientTls::Offered(_) | ClientTls::Required(_) => &["tls", "tcp"],
    }
}

/// The protocols a SEARCH reply is taken for: without the `tcp` that is
/// [`offered`] where every connection is TLS.
pub(super) fn accepted(tls: &ClientTls) -> &'static [&'static str] {
    match tls {
        ClientTls::Off => &["tcp"],
        ClientTls::Offered(_) => &["tls", "tcp"],
        ClientTls::Required(_) => &["tls"],
    }
}

/// What to dial a server over TLS with, `None` for plaintext. `answered_tls`:
/// the server's SEARCH reply was for `tls`. False too for a server nobody
/// searched for, one the caller names or a name server: nothing says it has
/// TLS, so it is dialled over TLS only where every connection is.
pub(super) fn dial_with(tls: &ClientTls, answered_tls: bool) -> Option<Arc<TlsClientConfig>> {
    match tls {
        ClientTls::Off => None,
        ClientTls::Offered(config) => answered_tls.then(|| config.clone()),
        ClientTls::Required(config) => Some(config.clone()),
    }
}

/// `tls` with no certificate of the client's own to present. A server takes a
/// certificate's name over the user a client claims.
pub(super) fn without_certificate(tls: &ClientTls) -> ClientTls {
    match tls {
        ClientTls::Off => ClientTls::Off,
        ClientTls::Offered(config) => ClientTls::Offered(presenting_none(config)),
        ClientTls::Required(config) => ClientTls::Required(presenting_none(config)),
    }
}

/// Whether `e` is a server refusing a client that presented no certificate,
/// which TLS 1.3 reports on the client's first read, its own handshake done.
#[cfg(feature = "tls")]
pub(super) fn asks_for_certificate(e: &PvaError) -> bool {
    let PvaError::Io(io) = e else {
        return false;
    };
    matches!(
        io.get_ref().and_then(|e| e.downcast_ref()),
        Some(rustls::Error::AlertReceived(
            rustls::AlertDescription::CertificateRequired
        ))
    )
}

#[cfg(not(feature = "tls"))]
pub(super) fn asks_for_certificate(_: &PvaError) -> bool {
    false
}

#[cfg(feature = "tls")]
fn presenting_none(tls: &TlsClientConfig) -> Arc<TlsClientConfig> {
    let mut config = rustls::ClientConfig::clone(&tls.config);
    config.client_auth_cert_resolver = Arc::new(NoCertificate);
    Arc::new(TlsClientConfig {
        config: Arc::new(config),
        trust_roots: tls.trust_roots.clone(),
    })
}

#[cfg(not(feature = "tls"))]
fn presenting_none(tls: &TlsClientConfig) -> Arc<TlsClientConfig> {
    match *tls {}
}

#[cfg(feature = "tls")]
#[derive(Debug)]
struct NoCertificate;

#[cfg(feature = "tls")]
impl rustls::client::ResolvesClientCert for NoCertificate {
    fn resolve(
        &self,
        _root_hint_subjects: &[&[u8]],
        _sigschemes: &[rustls::SignatureScheme],
    ) -> Option<Arc<rustls::sign::CertifiedKey>> {
        None
    }

    fn has_certs(&self) -> bool {
        false
    }
}
