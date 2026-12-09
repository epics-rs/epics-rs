//! Where a gateway matches names against its pvlist.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::ThreadPriority;

use crate::pvlist::{PolicyHost, PvList, PvListMatch};

#[cfg(all(feature = "ca-gateway", tokio_backend))]
static CA_GATEWAY: OffloadPool =
    OffloadPool::with_max_workers("caGwPvlist", ThreadPriority::Low, 1);

#[cfg(feature = "pva-gateway")]
static PVA_GATEWAY: OffloadPool =
    OffloadPool::with_max_workers("pvaGwPvlist", ThreadPriority::Low, 1);

/// A gateway's pvlist matches, one at a time on a thread of their own, so a
/// long pvlist never holds the threads that read search datagrams, and each
/// pattern's regex cache stays on the one thread that uses it.
#[derive(Clone, Copy)]
pub(crate) struct MatchLane(&'static OffloadPool);

impl MatchLane {
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) fn ca_gateway() -> Self {
        Self(&CA_GATEWAY)
    }

    #[cfg(feature = "pva-gateway")]
    pub(crate) fn pva_gateway() -> Self {
        Self(&PVA_GATEWAY)
    }

    /// `pvlist`'s match of `name` for `peer`, host-less when `peer` is
    /// `None`.
    pub(crate) async fn match_name(
        &self,
        pvlist: Arc<PvList>,
        name: impl AsRef<[u8]>,
        peer: Option<SocketAddr>,
    ) -> Option<PvListMatch> {
        let name = name.as_ref().to_vec();
        let matched = self.0.run(move || match peer {
            Some(addr) => pvlist.match_name_for_host(&name, &PolicyHost::from_peer(addr)),
            None => pvlist.match_name(&name),
        });
        match matched {
            Ok(m) => m.await,
            Err(e) => {
                tracing::error!(error = %e, "pvlist match thread did not start");
                None
            }
        }
    }
}
