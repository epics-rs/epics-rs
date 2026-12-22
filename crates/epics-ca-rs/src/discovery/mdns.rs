//! mDNS-based discovery — link-local subnet only.
//!
//! Uses the `mdns-sd` crate. Server side announces itself with a
//! self-describing TXT record; client side runs a continuous browser
//! and exposes both an initial snapshot and a subscription stream.

#![cfg(feature = "discovery")]

use std::collections::{HashMap, HashSet};
use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use std::sync::Mutex;
use std::time::Duration;

use mdns_sd::{ServiceDaemon, ServiceEvent, ServiceInfo};
use tokio::sync::mpsc;

use super::{Backend, CA_SERVICE_TYPE, DiscoveryEvent};

/// Suffix appended to `CA_SERVICE_TYPE` for mDNS browse/announce.
/// `mdns-sd` requires the trailing `.local.` for link-local domain.
const MDNS_TYPE: &str = "_epics-ca._tcp.local.";

/// Cap on tracked mDNS service instances. mDNS is unauthenticated, so
/// without a cap a hostile LAN responder could flood unique instance
/// names and grow the browser's [`Known`] map — and the search engine's
/// address list after it — without bound. Mirrors the DNS-SD
/// `MAX_INSTANCES`.
const MAX_MDNS_INSTANCES: usize = 256;

/// The addresses each instance last advertised, by its mDNS fullname. A
/// `ServiceResolved` carries an instance's complete current set, so what it
/// adds and withdraws is the difference from the last one; the goodbye packet
/// carries none, so its withdrawals are what is held here.
#[derive(Default)]
struct Known(HashMap<String, HashSet<SocketAddr>>);

impl Known {
    /// `None` for an instance that would be past [`MAX_MDNS_INSTANCES`].
    fn resolved(
        &mut self,
        fullname: &str,
        now: HashSet<SocketAddr>,
    ) -> Option<Vec<DiscoveryEvent>> {
        if !self.0.contains_key(fullname) && self.0.len() >= MAX_MDNS_INSTANCES {
            return None;
        }
        let before = self.0.insert(fullname.into(), now).unwrap_or_default();
        let now = &self.0[fullname];
        let added = now.difference(&before).map(|&addr| DiscoveryEvent::Added {
            instance: fullname.into(),
            addr,
        });
        let withdrawn = before.difference(now).map(|&addr| removed(fullname, addr));
        Some(added.chain(withdrawn).collect())
    }

    fn gone(&mut self, fullname: &str) -> Vec<DiscoveryEvent> {
        let held = self.0.remove(fullname).unwrap_or_default();
        held.into_iter()
            .map(|addr| removed(fullname, addr))
            .collect()
    }

    /// Every address some instance advertises, once.
    fn addresses(&self) -> Vec<SocketAddr> {
        let all: HashSet<SocketAddr> = self.0.values().flatten().copied().collect();
        all.into_iter().collect()
    }
}

fn removed(fullname: &str, addr: SocketAddr) -> DiscoveryEvent {
    DiscoveryEvent::Removed {
        instance: fullname.into(),
        addr,
    }
}

/// Client-side mDNS discovery backend.
///
/// Spawns an `mdns-sd` `ServiceDaemon` (which runs its own OS thread)
/// and a background browser task. Discovered IOCs are pushed into both
/// an internal snapshot (for `discover()`) and a subscriber channel
/// (for `subscribe()`). Dropping the backend runs [`Drop`], which
/// calls `ServiceDaemon::shutdown()` and aborts the browser task —
/// dropping the `ServiceDaemon` handle alone does NOT stop its thread.
pub struct MdnsBackend {
    daemon: ServiceDaemon,
    browser: tokio::task::JoinHandle<()>,
    snapshot: Arc<Mutex<Vec<SocketAddr>>>,
    event_rx: Mutex<Option<mpsc::UnboundedReceiver<DiscoveryEvent>>>,
}

impl Drop for MdnsBackend {
    fn drop(&mut self) {
        // The mdns-sd daemon runs on its own OS thread that exits ONLY
        // on an explicit Exit command — dropping the `ServiceDaemon`
        // (just a Sender clone) leaves the thread, its sockets, and the
        // browser task running forever. `shutdown()` sends Exit, which
        // also closes the `ServiceEvent` channel so the browser task
        // falls out of its recv loop; `abort()` is belt-and-suspenders.
        let _ = self.daemon.shutdown();
        self.browser.abort();
    }
}

impl MdnsBackend {
    pub fn new() -> Result<Self, mdns_sd::Error> {
        let daemon = ServiceDaemon::new()?;
        let receiver = daemon.browse(MDNS_TYPE)?;
        let snapshot: Arc<Mutex<Vec<SocketAddr>>> = Arc::new(Mutex::new(Vec::new()));
        let (event_tx, event_rx) = mpsc::unbounded_channel();

        let snap_clone = snapshot.clone();
        let browser = tokio::spawn(async move {
            let mut known = Known::default();
            while let Ok(event) = receiver.recv_async().await {
                let deltas = match event {
                    ServiceEvent::ServiceResolved(info) => {
                        let fullname = info.get_fullname();
                        let now = resolve_addresses(&info).into_iter().collect();
                        let Some(deltas) = known.resolved(fullname, now) else {
                            tracing::warn!(instance = %fullname,
                                cap = MAX_MDNS_INSTANCES,
                                "mDNS: instance cap reached; ignoring new instance");
                            continue;
                        };
                        deltas
                    }
                    ServiceEvent::ServiceRemoved(_, fullname) => known.gone(&fullname),
                    _ => continue,
                };
                if let Ok(mut snapshot) = snap_clone.lock() {
                    *snapshot = known.addresses();
                }
                for delta in deltas {
                    match &delta {
                        DiscoveryEvent::Added { instance, addr } => {
                            tracing::info!(%addr, %instance, "mDNS discovered IOC");
                        }
                        DiscoveryEvent::Removed { instance, addr } => {
                            tracing::info!(%addr, %instance, "mDNS IOC address withdrawn");
                        }
                    }
                    let _ = event_tx.send(delta);
                }
            }
        });

        Ok(Self {
            daemon,
            browser,
            snapshot,
            event_rx: Mutex::new(Some(event_rx)),
        })
    }
}

#[async_trait::async_trait]
impl Backend for MdnsBackend {
    async fn discover(&self) -> Vec<SocketAddr> {
        // Give the browser a brief window to populate before the first
        // call returns (otherwise CaClient::new returns instantly with
        // an empty list).
        tokio::time::sleep(Duration::from_millis(500)).await;
        self.snapshot.lock().map(|s| s.clone()).unwrap_or_default()
    }

    fn subscribe(&self) -> Option<mpsc::UnboundedReceiver<DiscoveryEvent>> {
        self.event_rx.lock().ok().and_then(|mut g| g.take())
    }
}

/// Server-side: announce this IOC on the local mDNS responder.
///
/// Hold the returned guard for the IOC's lifetime; dropping it
/// unregisters the service.
pub struct MdnsAnnouncer {
    daemon: ServiceDaemon,
    fullname: String,
}

impl MdnsAnnouncer {
    /// Register `<instance>._epics-ca._tcp.local.` pointing at this
    /// host's local IP and the UDP search `port` a client sends SEARCH to.
    pub fn announce(
        instance: &str,
        port: u16,
        txt: Vec<(String, String)>,
    ) -> Result<Self, mdns_sd::Error> {
        let daemon = ServiceDaemon::new()?;
        // mDNS has no C counterpart and its records are text.
        let hostname = epics_base_rs::runtime::env::hostname().map_or_else(
            || "localhost".into(),
            |h| String::from_utf8_lossy(&h).into_owned(),
        );
        let host_target = format!("{hostname}.local.");

        // Discover routable IPv4 addresses on every up, non-loopback
        // interface so multi-homed IOCs announce all paths.
        let ips: Vec<IpAddr> = epics_base_rs::net::iface_v4::enumerate()
            .unwrap_or_default()
            .into_iter()
            .filter(|iface| iface.is_eligible())
            .map(|iface| IpAddr::V4(iface.ip))
            .collect();

        let info = ServiceInfo::new(MDNS_TYPE, instance, &host_target, &ips[..], port, &txt[..])?;
        let fullname = info.get_fullname().to_string();
        daemon.register(info)?;
        tracing::info!(instance = %instance, port,
            "mDNS announce registered ({fullname})");
        Ok(Self { daemon, fullname })
    }
}

impl Drop for MdnsAnnouncer {
    fn drop(&mut self) {
        // Send the goodbye packet, then stop the daemon. Without
        // `shutdown()` the mdns-sd OS thread (and its sockets) outlives
        // the announcer forever — same leak as `MdnsBackend`. Commands
        // run in FIFO order, so the unregister's first goodbye is sent
        // before the Exit; the redundant ~120 ms goodbye resend
        // mdns-sd schedules is dropped when the thread exits — an
        // acceptable trade for not leaking the thread.
        let _ = self.daemon.unregister(&self.fullname);
        let _ = self.daemon.shutdown();
    }
}

impl MdnsBackend {
    /// Convenience entry point used by `CaServer::run()` so callers
    /// don't need to import `MdnsAnnouncer`.
    pub fn announce_helper(
        instance: &str,
        port: u16,
        txt: Vec<(String, String)>,
    ) -> Result<MdnsAnnouncer, mdns_sd::Error> {
        MdnsAnnouncer::announce(instance, port, txt)
    }
}

fn resolve_addresses(info: &ServiceInfo) -> Vec<SocketAddr> {
    let port = info.get_port();
    info.get_addresses_v4()
        .iter()
        .map(|ip| SocketAddr::new(IpAddr::V4(**ip), port))
        .collect()
}

#[allow(dead_code)]
const _: fn() = || {
    let _ = CA_SERVICE_TYPE;
};

#[cfg(all(test, tokio_backend))]
mod tests {
    use super::*;

    /// `+addr` and `-addr`, sorted.
    fn shown(deltas: Vec<DiscoveryEvent>) -> Vec<String> {
        let mut shown: Vec<_> = deltas
            .iter()
            .map(|delta| match delta {
                DiscoveryEvent::Added { addr, .. } => format!("+{addr}"),
                DiscoveryEvent::Removed { addr, .. } => format!("-{addr}"),
            })
            .collect();
        shown.sort();
        shown
    }

    /// Two IOCs of one host answer SEARCH at one address: the scan has it
    /// until both are gone.
    #[test]
    fn an_address_two_instances_share_outlives_one_of_them() {
        let shared: SocketAddr = "127.0.0.1:5000".parse().unwrap();
        let other: SocketAddr = "127.0.0.1:5001".parse().unwrap();
        let mut known = Known::default();
        for ioc in ["a", "b"] {
            let deltas = known.resolved(ioc, HashSet::from([shared])).unwrap();
            assert_eq!(shown(deltas), ["+127.0.0.1:5000"], "{ioc}");
        }
        let moved = known.resolved("a", HashSet::from([other])).unwrap();
        assert_eq!(shown(moved), ["+127.0.0.1:5001", "-127.0.0.1:5000"]);
        let mut held = known.addresses();
        held.sort();
        assert_eq!(held, [shared, other]);

        assert_eq!(shown(known.gone("a")), ["-127.0.0.1:5001"]);
        assert_eq!(known.addresses(), [shared]);
        assert_eq!(shown(known.gone("b")), ["-127.0.0.1:5000"]);
        assert_eq!(known.addresses(), []);
    }

    /// Past the cap a new instance is refused and a known one still updates.
    #[test]
    fn the_instance_cap_refuses_only_new_instances() {
        let at = |port: usize| SocketAddr::from(([127, 0, 0, 1], port as u16));
        let mut known = Known::default();
        for i in 0..MAX_MDNS_INSTANCES {
            assert!(known.resolved(&i.to_string(), [at(i)].into()).is_some());
        }
        assert!(known.resolved("new", [at(9999)].into()).is_none());
        assert!(known.resolved("0", [at(9999)].into()).is_some());
        known.gone("0");
        assert!(known.resolved("new", [at(9999)].into()).is_some());
    }
}
