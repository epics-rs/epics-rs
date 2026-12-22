//! The TLS setup of one [`CaServer`](super::ca_server::CaServer).

use crate::tls::{TlsConfig, TlsError, TlsPaths};
use epics_base_rs::error::{CaError, CaResult};
use std::path::PathBuf;
use std::sync::{Arc, RwLock};
use tokio_rustls::rustls::ServerConfig;

/// The config every accept reads; a reload swaps it.
pub(crate) type TlsSlot = Arc<RwLock<Arc<ServerConfig>>>;

/// What a server serves with, settled once, when it starts serving: a
/// startup script may set the environment until then.
enum Setup {
    /// The files given, each other one from its variable
    /// ([`TlsPaths::or_env`]). Not read yet.
    Files {
        cert: Option<PathBuf>,
        key: Option<PathBuf>,
        client_ca: Option<PathBuf>,
    },
    /// Settled, by a given config or by [`ServerTls::resolve`]. `None` is
    /// plaintext, which nothing but an empty setup resolves to.
    Settled(Option<TlsSlot>),
}

struct State {
    setup: Setup,
    /// What [`ServerTls::reload`] reads.
    paths: Option<TlsPaths>,
}

pub(crate) struct ServerTls(parking_lot::Mutex<State>);

impl ServerTls {
    /// The environment's setup.
    pub(crate) fn from_env() -> Self {
        Self::files(None, None, None)
    }

    /// See [`Setup::Files`].
    pub(crate) fn files(
        cert: Option<PathBuf>,
        key: Option<PathBuf>,
        client_ca: Option<PathBuf>,
    ) -> Self {
        Self::new(Setup::Files {
            cert,
            key,
            client_ca,
        })
    }

    /// `config`, whatever the environment says.
    pub(crate) fn config(config: TlsConfig) -> CaResult<Self> {
        let config = config.into_server().map_err(setup_error)?;
        Ok(Self::new(settled(config)))
    }

    fn new(setup: Setup) -> Self {
        Self(parking_lot::Mutex::new(State { setup, paths: None }))
    }

    /// Serve `config`, whatever was set up before.
    pub(crate) fn set(&self, config: Arc<ServerConfig>) {
        let mut state = self.0.lock();
        if matches!(
            std::mem::replace(&mut state.setup, settled(config)),
            Setup::Settled(Some(_))
        ) {
            state.paths = None;
        }
    }

    pub(crate) fn set_paths(&self, paths: TlsPaths) {
        self.0.lock().paths = Some(paths);
    }

    /// The config to serve with, `None` for plaintext. The first call that
    /// succeeds settles it.
    pub(crate) fn resolve(&self) -> CaResult<Option<TlsSlot>> {
        let mut state = self.0.lock();
        let paths = match &state.setup {
            Setup::Settled(slot) => return Ok(slot.clone()),
            Setup::Files {
                cert,
                key,
                client_ca,
            } => TlsPaths::or_env(cert.clone(), key.clone(), client_ca.clone()),
        };
        let slot = match paths.map_err(setup_error)? {
            None => None,
            Some(paths) => {
                let config = paths.load().map_err(setup_error)?;
                state.paths.get_or_insert(paths);
                Some(Arc::new(RwLock::new(config)))
            }
        };
        state.setup = Setup::Settled(slot.clone());
        Ok(slot)
    }

    /// Read the files again and swap the result in: `reload_tls` and
    /// POST /reload-tls.
    pub(crate) fn reload(&self) -> Result<(), String> {
        let state = self.0.lock();
        let Setup::Settled(Some(slot)) = &state.setup else {
            return Err("TLS was never enabled on this server".into());
        };
        let paths = state.paths.as_ref();
        let config = paths
            .ok_or("no TLS source paths registered")?
            .load()
            .map_err(|e| e.to_string())?;
        *slot
            .write()
            .map_err(|e| format!("tls slot poisoned: {e}"))? = config;
        metrics::counter!("ca_server_tls_reload_total").increment(1);
        Ok(())
    }
}

fn settled(config: Arc<ServerConfig>) -> Setup {
    Setup::Settled(Some(Arc::new(RwLock::new(config))))
}

fn setup_error(e: TlsError) -> CaError {
    CaError::InvalidValue(format!("CA server TLS setup: {e}"))
}
