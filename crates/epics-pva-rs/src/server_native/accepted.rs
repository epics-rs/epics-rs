//! What every driver does to a client's socket before it serves it.

use std::io;

#[cfg(not(target_os = "rtems"))]
type Socket<'s> = socket2::SockRef<'s>;
/// `socket2` does not build for RTEMS.
#[cfg(target_os = "rtems")]
type Socket<'s> = &'s std::net::TcpStream;

/// The byte cap on a connection's queued-but-unwritten TX, pvxs
/// `tcp_tx_limit` (`serverconn.cpp:20,61`). Only [`set_options`] makes one, so
/// no connection is served on a socket that went past it.
#[derive(Debug, Clone, Copy)]
pub(super) struct TxLimit(usize);

impl TxLimit {
    /// pvxs `tcp_tx_limit_mult`.
    const SNDBUF_MULT: usize = 2;
    /// Where `SO_SNDBUF` cannot be read. pvxs refuses the connection there.
    const FALLBACK: usize = Self::SNDBUF_MULT * 256 * 1024;

    pub(super) fn bytes(self) -> usize {
        self.0
    }

    /// For a connection a test serves over no socket.
    #[cfg(test)]
    pub(super) fn without_socket() -> Self {
        Self(Self::FALLBACK)
    }
}

/// Give an accepted `stream` the options a server's connection has, whichever
/// driver accepted it. An option the host refuses costs no client.
///
/// The send and receive buffers stay the host's, and no read or write timeout
/// is set: `handle_connection_io` alone judges a silent or a stalled peer.
pub(super) fn set_options<'s>(stream: impl Into<Socket<'s>>) -> TxLimit {
    let socket = stream.into();
    // Without it a small frame waits for the client's delayed ACK of the one
    // before (pvxs `serverconn.cpp:67`).
    let _ = socket.set_nodelay(true);
    keep_alive(&socket);
    TxLimit(match send_buffer(&socket) {
        Ok(size) if size > 0 => size.saturating_mul(TxLimit::SNDBUF_MULT),
        _ => TxLimit::FALLBACK,
    })
}

/// For a server whose `idle_timeout` is longer than a dead peer should last.
#[cfg(not(target_os = "rtems"))]
fn keep_alive(socket: &Socket<'_>) {
    use std::time::Duration;
    let _ = socket.set_keepalive(true);
    let _ = socket.set_tcp_keepalive(
        &socket2::TcpKeepalive::new()
            .with_time(Duration::from_secs(15))
            .with_interval(Duration::from_secs(5)),
    );
}

/// The stack's own first probe is hours away and no option to change that has
/// been measured there.
#[cfg(target_os = "rtems")]
fn keep_alive(_: &Socket<'_>) {}

#[cfg(not(target_os = "rtems"))]
fn send_buffer(socket: &Socket<'_>) -> io::Result<usize> {
    socket.send_buffer_size()
}

#[cfg(target_os = "rtems")]
fn send_buffer(socket: &Socket<'_>) -> io::Result<usize> {
    use std::os::fd::AsRawFd;
    let mut size: libc::c_int = 0;
    let mut len = std::mem::size_of::<libc::c_int>() as libc::socklen_t;
    // SAFETY: the fd is open for the borrow of `socket`; `size` and `len`
    // outlive the call and `len` is `size`'s size.
    let rc = unsafe {
        libc::getsockopt(
            socket.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_SNDBUF,
            (&raw mut size).cast(),
            &mut len,
        )
    };
    if rc == 0 {
        Ok(size.max(0) as usize)
    } else {
        Err(io::Error::last_os_error())
    }
}

/// Linux is where a client can say when it acknowledges.
#[cfg(all(test, target_os = "linux"))]
mod tests {
    use std::net::SocketAddr;
    use std::os::fd::AsRawFd;
    use std::sync::Arc;
    use std::time::{Duration, Instant};

    use crate::codec::PvaCodec;
    use crate::proto::Command;
    use crate::pv_request::build_pv_request_value_only;
    use crate::pvdata::{FieldDesc, ScalarType};
    use crate::server_native::driver::DriverKind;
    use crate::server_native::read_race::{Client, driven_by, nt_scalar};
    use crate::server_native::source::DynSource;
    use crate::server_native::{SharedPV, SharedSource};

    /// The kernel's shortest delayed ACK, `TCP_DELACK_MIN`.
    const DELAYED_ACK: Duration = Duration::from_millis(40);

    /// Have the kernel put off the ACK of what `client` reads next.
    fn delay_acks(client: &Client) {
        let off: libc::c_int = 0;
        // SAFETY: the fd is open for the borrow and `off` outlives the call.
        let rc = unsafe {
            libc::setsockopt(
                client.stream.as_raw_fd(),
                libc::IPPROTO_TCP,
                libc::TCP_QUICKACK,
                (&raw const off).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            )
        };
        assert_eq!(rc, 0, "{}", std::io::Error::last_os_error());
    }

    /// An update posted once its client has the one before, and before the
    /// client's kernel has acknowledged that one, goes out at once.
    fn an_update_waits_for_no_ack<S>(serve: impl FnOnce(DynSource) -> (S, SocketAddr)) {
        let pv = SharedPV::build_mailbox();
        let desc = FieldDesc::Structure {
            struct_id: "epics:nt/NTScalar:1.0".into(),
            fields: vec![("value".into(), FieldDesc::Scalar(ScalarType::Double))].into(),
        };
        pv.open(desc, nt_scalar(0.0)).expect("open");
        let source = SharedSource::new();
        source.add("dut", pv.clone());
        let (_server, addr) = serve(Arc::new(source));
        let mut client = Client::connect(addr);
        let codec = PvaCodec::new();
        let (sid, req) = (client.sid, build_pv_request_value_only(false));
        client.send(&codec.build_monitor_init(sid, 7, &req, None));
        client.reply(Command::Monitor);
        client.send(&codec.build_monitor_start(sid, 7));
        client.reply(Command::Monitor);
        let mut post = |v: u32| {
            delay_acks(&client);
            pv.try_post(nt_scalar(v.into()));
            client.reply(Command::Monitor);
        };
        // Of two updates in a row a server that waits for ACKs holds one. A
        // loaded host delays any pair; no pair with a held update is early.
        let fastest = (1..=8)
            .map(|pair| {
                let posted = Instant::now();
                post(2 * pair);
                post(2 * pair + 1);
                posted.elapsed()
            })
            .min();
        assert!(
            fastest < Some(DELAYED_ACK / 2),
            "every pair waited for an ACK, the fastest {fastest:?}"
        );
    }

    #[test]
    fn a_blocking_driver_holds_no_update_for_an_ack() {
        an_update_waits_for_no_ack(driven_by(DriverKind::Blocking));
    }

    #[test]
    fn a_reactor_driver_holds_no_update_for_an_ack() {
        an_update_waits_for_no_ack(driven_by(DriverKind::Reactor));
    }

    #[cfg(tokio_backend)]
    #[test]
    fn a_tokio_driver_holds_no_update_for_an_ack() {
        an_update_waits_for_no_ack(crate::server_native::read_race::driven_by_tokio);
    }
}
