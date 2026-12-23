//! Live server telemetry counters, shared by the async server front-end and
//! the `std::net` blocking driver's monitor path.
//!
//! [`ServerStats`] has no runtime dependency, so it lives in its own module
//! rather than the host-only `super::ca_server` orchestrator — the RTEMS
//! blocking driver (`server::blocking`) threads the same counters through the
//! shared `tcp`/`monitor` delivery logic.

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::Ordering;

/// Lightweight live-connection counters surfaced by `CaServer::stats`
/// and the `casr` iocsh command. Mirrors RSRV's `casr` output at the
/// summary level — total connects / disconnects since startup, plus
/// the running active count derived from their delta.
#[derive(Debug, Default)]
pub struct ServerStats {
    pub connects_total: std::sync::atomic::AtomicU64,
    pub disconnects_total: std::sync::atomic::AtomicU64,
    pub started_at: std::sync::OnceLock<std::time::Instant>,
    /// Total bytes received from clients since startup, counted on every
    /// TCP read by the circuit's `CircuitActivity` on both drivers. Mirrors
    /// the `caServerBytes_in` counter from PR #592's `dbServerStats`.
    pub bytes_in: std::sync::atomic::AtomicU64,
    /// Total bytes sent to clients since startup. Mirrors
    /// `caServerBytes_out`. Updated by each write to a client socket;
    /// CA over TLS counts post-decrypt plaintext (the rustls handshake
    /// bytes are not surfaced).
    pub bytes_out: std::sync::atomic::AtomicU64,
    /// Total CREATE_CHAN successes across the server lifetime.
    /// PR #592's `caServerChannelCount` minus the closes (which we
    /// track separately so the open-channel count is computable).
    /// This and the three below count the circuit's channel table on
    /// both drivers.
    pub channels_opened_total: std::sync::atomic::AtomicU64,
    /// Total channels closed, by CLEAR_CHANNEL, destruction or
    /// disconnect. Subtract from `channels_opened_total` for the live
    /// channel count.
    pub channels_closed_total: std::sync::atomic::AtomicU64,
    /// Total successful EVENT_ADD setups. Mirrors
    /// `caServerSubscriptionCount`.
    pub subscriptions_opened_total: std::sync::atomic::AtomicU64,
    /// Total subscriptions closed, by EVENT_CANCEL or with their
    /// channel. Subtract from opened for the live subscription count.
    pub subscriptions_closed_total: std::sync::atomic::AtomicU64,
    /// Cumulative monitor events posted to client subscriptions since
    /// startup — counted once per subscription update the server
    /// dequeues for delivery (the initial value post plus every later
    /// monitor event). The PCAS `caServer::subscriptionEventsPosted()`
    /// counter; the CA gateway derives `serverPostRate` from its delta
    /// (ca-gateway `gateServer.cc:2147-2148`). RSRV has no equivalent —
    /// this is a portable-CA-server (gateway) concept.
    pub subscription_events_posted: std::sync::atomic::AtomicU64,
    /// Cumulative monitor events processed (successfully written to a
    /// client) since startup. Trails `subscription_events_posted` when a
    /// dequeued event is suppressed before the wire (read access denied)
    /// or the client write fails mid-delivery. The PCAS
    /// `caServer::subscriptionEventsProcessed()` counter; the CA gateway
    /// derives `serverEventRate` from its delta (same C site).
    pub subscription_events_processed: std::sync::atomic::AtomicU64,
    /// The clients [`Self::active_clients`] counts.
    peers: parking_lot::Mutex<Vec<SocketAddr>>,
}

impl ServerStats {
    pub fn active_clients(&self) -> u64 {
        let c = self
            .connects_total
            .load(std::sync::atomic::Ordering::Relaxed);
        let d = self
            .disconnects_total
            .load(std::sync::atomic::Ordering::Relaxed);
        c.saturating_sub(d)
    }

    /// The address of every client being served, in no particular order.
    pub fn peers(&self) -> Vec<SocketAddr> {
        self.peers.lock().clone()
    }

    /// Number of channels currently open across all clients.
    /// Mirrors PR #592's `caServerChannelCount`.
    pub fn active_channels(&self) -> u64 {
        let o = self
            .channels_opened_total
            .load(std::sync::atomic::Ordering::Relaxed);
        let c = self
            .channels_closed_total
            .load(std::sync::atomic::Ordering::Relaxed);
        o.saturating_sub(c)
    }

    /// Number of subscriptions currently active across all clients.
    /// Mirrors PR #592's `caServerSubscriptionCount`.
    pub fn active_subscriptions(&self) -> u64 {
        let o = self
            .subscriptions_opened_total
            .load(std::sync::atomic::Ordering::Relaxed);
        let c = self
            .subscriptions_closed_total
            .load(std::sync::atomic::Ordering::Relaxed);
        o.saturating_sub(c)
    }

    pub fn uptime(&self) -> std::time::Duration {
        self.started_at
            .get()
            .map(|t| t.elapsed())
            .unwrap_or_default()
    }
}

/// One served client's place in [`ServerStats::active_clients`], returned
/// however its task or thread ends.
///
/// Held by the task or thread that serves the client, and that placement is
/// the whole design: a client that was refused because its thread could not be
/// created was never served and must not be counted, and one whose thread
/// panics or whose task is aborted must still give the slot back.
pub(crate) struct ClientSlot {
    stats: Arc<ServerStats>,
    peer: SocketAddr,
}

impl ClientSlot {
    pub(crate) fn take(stats: Arc<ServerStats>, peer: SocketAddr) -> Self {
        stats.peers.lock().push(peer);
        stats.connects_total.fetch_add(1, Ordering::AcqRel);
        Self { stats, peer }
    }
}

impl Drop for ClientSlot {
    fn drop(&mut self) {
        let mut peers = self.stats.peers.lock();
        if let Some(at) = peers.iter().position(|p| *p == self.peer) {
            peers.swap_remove(at);
        }
        drop(peers);
        self.stats.disconnects_total.fetch_add(1, Ordering::AcqRel);
    }
}
