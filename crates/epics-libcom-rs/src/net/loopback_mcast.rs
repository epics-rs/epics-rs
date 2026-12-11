//! Loopback IPv4 multicast options — pvxs CMD_ORIGIN_TAG forwarding channel.
//!
//! pvxs `UDPCollector` (udp_collector.cpp:127) opens its UDP socket
//! wildcard-bound and joins `224.0.0.128` on the loopback interface so
//! that any local PVA peer (including itself) can forward "originated"
//! packets back to all local listeners. The destination IP of the
//! original packet is preserved in a CMD_ORIGIN_TAG prefix; on receive
//! the listener peels it and processes the inner SEARCH/etc. packet
//! as if it had arrived directly.
//!
//! Reference: pvxs `udp_collector.cpp:140-167` (bind + mcast join),
//! `udp_collector.cpp:561-567` (forward send), `evhelper.cpp:519-592`
//! (the mcast option setters: `mcast_join`, `mcast_leave`, `mcast_prep_sendto`).
//!
//! PIN-ONLY: the `evhelper.cpp` span resolves at the pvxs pin `b568e93`
//! (1.5.1-42), where `mcast_join` opens at `:519`. It does NOT resolve at
//! this machine's pvxs HEAD `bd2243d` (1.5.2-26), which adds five lines
//! ahead of it — there the same three are `:524-597`, with `mcast_join` at
//! `:524`, `mcast_leave` `:547`, `mcast_prep_sendto` `:561`, and `:519` an
//! `#endif`. A repin to HEAD must add 5; leaving the number is what makes it
//! wrong.

use std::net::Ipv4Addr;

use socket2::SockRef;

// The group literal itself is wire data, not a socket, and lives in
// [`super::ORIGIN_TAG_MCAST_GROUP`] so RTEMS builds — which drop this
// module — can still name it.
pub use super::ORIGIN_TAG_MCAST_GROUP;

/// Linux: take only the groups this socket joined. The kernel default
/// `IP_MULTICAST_ALL=1` would also hand a wildcard socket every datagram for a
/// group some other socket on the host holds, and per-NIC routing relies on
/// the opposite (libcom 51191e6155). Call it on the new socket *before* the
/// bind, as libcom does, so no datagram is queued under the default.
/// A no-op elsewhere.
pub fn deny_unjoined_multicast(sock: SockRef<'_>) {
    #[cfg(target_os = "linux")]
    {
        let _ = sock.set_multicast_all_v4(false);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = sock;
}

/// Make a bound wildcard UDP socket a member of the ORIGIN_TAG channel:
/// joined to `224.0.0.128` on loopback, with its multicast sends looped back
/// and kept on the host. [`super::CollectorUdpSocket`]'s v4 socket is the
/// channel, as pvxs's `UDPCollector` is both at once. The caller has already
/// called [`deny_unjoined_multicast`], before the bind.
///
/// Only a failed join or option is logged and the socket kept, as pvxs's
/// `evsocket::mcast_join`/`mcast_loop` do (`evhelper.cpp:536-545`,
/// `:611-620` at 1.5.3).
pub fn enable_loopback_mcast(sock: SockRef<'_>) {
    // Receive side: join 224.0.0.128 on the loopback interface so the
    // kernel delivers forwarded packets to us.
    if let Err(e) = sock.join_multicast_v4(&ORIGIN_TAG_MCAST_GROUP, &Ipv4Addr::LOCALHOST) {
        tracing::error!("Unable to join mcast4 group {ORIGIN_TAG_MCAST_GROUP}: {e}");
    }

    // Send side: any send to 224.0.0.128 from this socket goes out
    // via loopback (TTL=1 so it stays on this host) and loops back
    // into our own and any peer's listeners.
    //
    // TTL is intentionally hard-coded to 1 and does NOT honour
    // `runtime::net::ca_mcast_ttl()` / `EPICS_CA_MCAST_TTL`: this is
    // the host-local pvxs ORIGIN_TAG channel (udp_collector.cpp),
    // which is TTL=1 by design. `EPICS_CA_MCAST_TTL` governs routed
    // CA multicast only and must not leak this loopback channel onto
    // the wire.
    for (what, set) in [
        ("loopback", sock.set_multicast_loop_v4(true)),
        ("TTL", sock.set_multicast_ttl_v4(1)),
        ("interface", sock.set_multicast_if_v4(&Ipv4Addr::LOCALHOST)),
    ] {
        if let Err(e) = set {
            tracing::error!("Unable to set mcast {what}4: {e}");
        }
    }
}
