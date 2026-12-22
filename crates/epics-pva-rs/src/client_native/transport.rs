//! What a client's [`ClientTls`] means on the wire: the one place that decides
//! which protocols a SEARCH offers and which servers are dialled over TLS.

use std::sync::Arc;

use crate::auth::{ClientTls, TlsClientConfig};

/// The protocols a SEARCH offers, the preferred one first. A reply is taken
/// for one of these only.
pub(super) fn offered(tls: &ClientTls) -> &'static [&'static str] {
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
