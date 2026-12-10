//! Where a gateway matches names against its pvlist.

use std::net::SocketAddr;
use std::sync::Arc;

use epics_base_rs::runtime::offload::OffloadPool;
use epics_base_rs::runtime::task::ThreadPriority;

use crate::pvlist::{PolicyHost, PvList, PvListMatch};

/// The band of the runtime workers a gateway serves from
/// (`ioc_runtime_builder`), which wait on this thread to admit a name: on a
/// FIFO policy a thread below them runs only while every worker idles.
const BAND: ThreadPriority = ThreadPriority::CaServerLow;

#[cfg(all(feature = "ca-gateway", tokio_backend))]
static CA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("caGwPvlist", BAND, 1);

#[cfg(feature = "pva-gateway")]
static PVA_GATEWAY: OffloadPool = OffloadPool::with_max_workers("pvaGwPvlist", BAND, 1);

/// A gateway's pvlist matches, one at a time on a thread of their own, so a
/// long pvlist never holds the threads that read search datagrams, and each
/// pattern's regex cache stays on the one thread that uses it. A name the
/// pvlist has decided already is answered at once, without the thread: the
/// search responder polls a lookup once and answers it on the spot only if
/// it is ready.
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

    /// [`Self::match_name`]'s answer when `pvlist` has decided `name`
    /// already, which needs no thread; `None` when only a match decides.
    #[cfg(all(feature = "ca-gateway", tokio_backend))]
    pub(crate) fn decided(
        pvlist: &PvList,
        name: &[u8],
        peer: Option<SocketAddr>,
    ) -> Option<Option<PvListMatch>> {
        pvlist.decided(name, peer.map(PolicyHost::from_peer).as_ref())
    }

    /// `pvlist`'s match of `name` for `peer`, host-less when `peer` is
    /// `None`.
    pub(crate) async fn match_name(
        &self,
        pvlist: Arc<PvList>,
        name: impl AsRef<[u8]>,
        peer: Option<SocketAddr>,
    ) -> Option<PvListMatch> {
        let host = peer.map(PolicyHost::from_peer);
        if let Some(decided) = pvlist.decided(name.as_ref(), host.as_ref()) {
            return decided;
        }
        let name = name.as_ref().to_vec();
        let matched = self.0.run(move || match host {
            Some(host) => pvlist.match_name_for_host(&name, &host),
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

    /// Keep the lane's thread until the returned [`Held`] drops, so a match
    /// asked for meanwhile waits behind it.
    #[cfg(all(test, tokio_backend))]
    pub(crate) fn hold(&self) -> Held {
        let (release, held) = std::sync::mpsc::channel::<()>();
        let (started, holding) = std::sync::mpsc::channel::<()>();
        self.0
            .spawn(move || {
                let _ = started.send(());
                let _ = held.recv();
            })
            .expect("the lane's thread starts");
        holding.recv().expect("the hold runs");
        Held {
            _release: release,
            lane: self.0,
        }
    }
}

/// A test's hold on a [`MatchLane`]'s thread, released when dropped.
#[cfg(all(test, tokio_backend))]
pub(crate) struct Held {
    _release: std::sync::mpsc::Sender<()>,
    lane: &'static OffloadPool,
}

#[cfg(all(test, tokio_backend))]
impl Held {
    /// The matches waiting behind the hold.
    pub(crate) fn waiting(&self) -> usize {
        self.lane.queue_depth().0
    }
}

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;
    use crate::pvlist::{PvListSyntax, parse_pvlist};
    use epics_base_rs::runtime::task::{ioc_runtime_builder, thread_by_name};

    /// `lane`'s thread, `thread`, runs at or above the band of the workers
    /// that wait on it.
    fn assert_at_the_workers_band(lane: MatchLane, thread: &str) {
        let rt = ioc_runtime_builder()
            .worker_threads(1)
            .thread_name("gwLaneBand")
            .build()
            .unwrap();
        rt.block_on(rt.spawn(async {})).unwrap();
        let workers = thread_by_name("gwLaneBand")
            .expect("the worker is listed")
            .epics_priority();
        let list = Arc::new(parse_pvlist(".* ALLOW\n", PvListSyntax::P4P).unwrap());
        rt.block_on(lane.match_name(list, "LANE:BAND", None));
        let band = thread_by_name(thread)
            .expect("the lane's thread is listed")
            .epics_priority();
        assert!(
            band >= workers,
            "{thread} at {band}, its workers at {workers}"
        );
    }

    #[cfg(feature = "ca-gateway")]
    #[test]
    fn the_ca_lane_runs_at_the_workers_band() {
        assert_at_the_workers_band(MatchLane::ca_gateway(), "caGwPvlist 0");
    }

    #[cfg(feature = "pva-gateway")]
    #[test]
    fn the_pva_lane_runs_at_the_workers_band() {
        assert_at_the_workers_band(MatchLane::pva_gateway(), "pvaGwPvlist 0");
    }
}
