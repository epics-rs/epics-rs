//! Every SEARCH burst sends to all its groups from one socket, whose TTL
//! stays as the group before left it.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(all(feature = "client", target_os = "linux"))]

use std::io;
use std::net::{Ipv4Addr, UdpSocket};
use std::os::fd::AsRawFd;

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::config::parse_endpoints_with_port;
use fact_budget::FACT_BUDGET;

/// A receiver of `group` on loopback, and its port.
fn receiver(group: Ipv4Addr) -> (UdpSocket, u16) {
    let rx = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).expect("bind a receiver");
    rx.join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
        .expect("join on loopback");
    rx.set_read_timeout(Some(FACT_BUDGET))
        .expect("read timeout");
    let on: libc::c_int = 1;
    // SAFETY: a live fd, and an int with its own size.
    let rc = unsafe {
        libc::setsockopt(
            rx.as_raw_fd(),
            libc::IPPROTO_IP,
            libc::IP_RECVTTL,
            (&raw const on).cast(),
            size_of_val(&on) as libc::socklen_t,
        )
    };
    assert_eq!(rc, 0, "IP_RECVTTL: {}", io::Error::last_os_error());
    let port = rx.local_addr().expect("local address").port();
    (rx, port)
}

/// The TTL the next datagram arrived with.
fn arriving_ttl(rx: &UdpSocket) -> i32 {
    let mut body = [0u8; 2048];
    let mut control = [0u64; 8];
    let mut iov = libc::iovec {
        iov_base: body.as_mut_ptr().cast(),
        iov_len: body.len(),
    };
    // SAFETY: an all-zero `msghdr` is a valid one.
    let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
    msg.msg_iov = &raw mut iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control.as_mut_ptr().cast();
    msg.msg_controllen = size_of_val(&control) as _;
    // SAFETY: `msg` names live buffers with their own lengths, and the control
    // headers are walked as the kernel wrote them.
    unsafe {
        let n = libc::recvmsg(rx.as_raw_fd(), &raw mut msg, 0);
        assert!(n > 0, "no SEARCH arrived: {}", io::Error::last_os_error());
        let mut header = libc::CMSG_FIRSTHDR(&raw const msg);
        while !header.is_null() {
            if ((*header).cmsg_level, (*header).cmsg_type) == (libc::IPPROTO_IP, libc::IP_TTL) {
                return libc::CMSG_DATA(header).cast::<i32>().read_unaligned();
            }
            header = libc::CMSG_NXTHDR(&raw const msg, header);
        }
    }
    panic!("the datagram came without its TTL");
}

/// 300 is a TTL no socket takes: the group is searched all the same, at the
/// default 1 and not at the 32 of the group before it.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_group_listed_with_an_unusable_ttl_is_searched_at_the_default() {
    let (near, near_port) = receiver(Ipv4Addr::new(224, 0, 9, 43));
    let (far, far_port) = receiver(Ipv4Addr::new(224, 0, 9, 44));
    let list = format!("224.0.9.43:{near_port},32@127.0.0.1 224.0.9.44:{far_port},300@127.0.0.1");
    let broadcast = named_port::HeldPort::udp();
    let client = PvaClient::builder()
        .addr_list(parse_endpoints_with_port(&list, broadcast.port))
        .auto_addr_list(false)
        .broadcast_port(broadcast.port)
        .timeout(FACT_BUDGET)
        .build();
    let get = tokio::spawn(async move { client.pvget("TTL:MISSING").await.map(drop) });
    let ttls = tokio::task::spawn_blocking(move || {
        [0; 2].map(|_| (arriving_ttl(&near), arriving_ttl(&far)))
    });
    let ttls = ttls.await.expect("read two bursts");
    get.abort();
    assert_eq!(ttls, [(32, 1); 2]);
}
