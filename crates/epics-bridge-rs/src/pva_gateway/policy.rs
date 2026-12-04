//! p4p's per-server `access` (ACF) and `pvlist` files, loaded together.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use epics_base_rs::server::access_security::{AccessSecurityConfig, parse_acf};

use super::channel_cache::ChannelCache;
use super::error::{GwError, GwResult};
use super::source::GatewayChannelSource;
use crate::acf_inp::InpClient;
use crate::pvlist::{PvList, parse_pvlist};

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
                let mut list = parse_pvlist(read(path, "pvlist").await?)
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
        GatewayChannelSource::enforcing(cache, self.acf.clone(), self.pvlist.clone(), inputs)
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
