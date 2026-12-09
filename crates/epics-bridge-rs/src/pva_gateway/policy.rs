//! p4p's per-server `access` (ACF) and `pvlist` files, loaded together.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use epics_base_rs::server::access_security::{AccessSecurityConfig, parse_acf};

use super::channel_cache::ChannelCache;
use super::error::{GwError, GwResult};
use super::source::GatewayChannelSource;
use crate::acf_inp::InpClient;
use crate::pvlist::{PvList, PvListSyntax, parse_pvlist};

/// The PVA gateway reads p4p's pvlist files.
pub(crate) const PVLIST_SYNTAX: PvListSyntax = PvListSyntax::P4P;

/// The files a gateway's policy is read from; `<prefix>:reload` re-reads them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PolicyFiles {
    pub access: Option<PathBuf>,
    pub pvlist: Option<PathBuf>,
}

/// The ACF and pvlist read from [`PolicyFiles`]. A part is present iff its
/// file was given, and [`Self::install`] replaces only present parts, so the
/// default (no files) leaves a source serving every name unchanged.
#[derive(Clone, Debug, Default)]
pub struct GatewayPolicy {
    files: PolicyFiles,
    acf: Option<Arc<AccessSecurityConfig>>,
    pvlist: Option<Arc<PvList>>,
}

impl GatewayPolicy {
    /// Read and parse every given file, resolving `DENY FROM` hosts.
    pub async fn load(files: PolicyFiles) -> GwResult<Self> {
        let acf = match &files.access {
            Some(path) => {
                let fail = |e: &dyn std::fmt::Display| {
                    GwError::Other(format!("ACF '{}': {e}", path.display()))
                };
                let text = String::from_utf8(read(path, "ACF").await?).map_err(|e| fail(&e))?;
                let cfg = parse_acf(&text).map_err(|e| fail(&e))?;
                Some(Arc::new(cfg))
            }
            None => None,
        };
        let pvlist = match &files.pvlist {
            Some(path) => {
                let mut list = parse_pvlist(read(path, "pvlist").await?, PVLIST_SYNTAX)
                    .map_err(|e| GwError::Other(format!("pvlist '{}': {e}", path.display())))?;
                list.resolve_hosts().await;
                Some(Arc::new(list))
            }
            None => None,
        };
        Ok(Self { files, acf, pvlist })
    }

    pub fn files(&self) -> &PolicyFiles {
        &self.files
    }

    /// A source enforcing this policy from its first operation, the ACF's
    /// `INP*` inputs read through `inputs`.
    pub fn source(
        &self,
        cache: Arc<ChannelCache>,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> GatewayChannelSource {
        self.warn_if_ungated();
        GatewayChannelSource::enforcing(cache, self.acf.clone(), self.pvlist.clone(), inputs)
    }

    /// The policy one server enforces, whether or not it proxies an
    /// upstream, the ACF's `INP*` inputs read through `inputs`.
    #[cfg(tokio_backend)]
    pub(crate) fn server_policy(
        &self,
        reactor: &epics_base_rs::runtime::task::Reactor,
        inputs: Option<Arc<dyn InpClient>>,
    ) -> super::source::ServerPolicy {
        super::source::ServerPolicy::new(reactor, self.acf.clone(), self.pvlist.clone(), inputs)
    }

    /// Warn, for a server proxying an upstream, that with no ACF the upstream
    /// cannot refuse one peer a read.
    pub(crate) fn warn_if_ungated(&self) {
        if self.acf.is_none() {
            tracing::warn!(
                "pva-gateway: no gateway ACF; every peer's reads reach the upstream \
                 under the gateway's identity, so the upstream ACF cannot refuse \
                 one peer a read"
            );
        }
    }

    /// Replace the present parts on `source`. A new ACF reaches its gate,
    /// together with the new pvlist, only once its `INP*` inputs hold their
    /// first readings.
    pub async fn install(&self, source: &GatewayChannelSource) {
        match &self.acf {
            Some(acf) => {
                source
                    .store_policy(Some(Arc::clone(acf)), self.pvlist.clone())
                    .await
            }
            None => {
                if let Some(pvlist) = &self.pvlist {
                    source.set_pvlist(Some(Arc::clone(pvlist)));
                }
            }
        }
    }
}

async fn read(path: &Path, what: &str) -> GwResult<Vec<u8>> {
    tokio::fs::read(path)
        .await
        .map_err(|e| GwError::Other(format!("{what} '{}': {e}", path.display())))
}

// RTEMS-EXEC-MODEL-ALLOW(1): checked to pass on the exec backend under
// `EPICS_RS_BUILD_EXEC_BACKEND=thread cargo nextest run -p epics-bridge-rs
// --features pva-gateway`.
#[cfg(test)]
mod tests {
    use super::*;

    /// The log lines `run` writes on this thread.
    fn logged(run: impl FnOnce()) -> String {
        #[derive(Clone, Default)]
        struct Lines(Arc<parking_lot::Mutex<Vec<u8>>>);
        impl std::io::Write for Lines {
            fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
                self.0.lock().extend_from_slice(b);
                Ok(b.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let lines = Lines::default();
        let sink = lines.clone();
        let subscriber = tracing_subscriber::fmt()
            .with_writer(move || sink.clone())
            .with_ansi(false)
            .finish();
        tracing::subscriber::with_default(subscriber, run);
        String::from_utf8(lines.0.lock().clone()).unwrap()
    }

    fn cache() -> Arc<ChannelCache> {
        ChannelCache::new(
            crate::test_reactor(),
            Arc::new(epics_pva_rs::client::PvaClient::builder().build()),
            epics_base_rs::runtime::task::Period::new(std::time::Duration::from_secs(60)).unwrap(),
        )
    }

    /// A gateway serving with no ACF says at startup that its reads pass
    /// the upstream's ACF under its own identity; one with an ACF does not.
    #[tokio::test]
    async fn a_policy_without_an_acf_warns_at_startup() {
        let open = logged(|| {
            GatewayPolicy::default().source(cache(), None);
        });
        assert!(
            open.contains("WARN") && open.contains("no gateway ACF"),
            "{open}"
        );
        let gated = GatewayPolicy {
            acf: Some(Arc::new(
                parse_acf("ASG(DEFAULT) { RULE(1, READ) }").unwrap(),
            )),
            ..Default::default()
        };
        let quiet = logged(|| {
            gated.source(cache(), None);
        });
        assert!(!quiet.contains("no gateway ACF"), "{quiet}");
    }
}
