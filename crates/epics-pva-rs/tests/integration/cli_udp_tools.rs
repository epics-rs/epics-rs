//! What `pvxvct-rs` prints and `mshim-rs` forwards, for datagrams sent to
//! them on loopback.
#![cfg(tokio_backend)]

use std::io::{BufRead, BufReader};
use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::process::{Child, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use epics_libcom_rs::runtime::time::deadline_from_now;
use epics_pva_rs::codec::PvaCodec;

/// A tool that runs until dropped, with the lines of both its streams.
struct Tool {
    child: Child,
    lines: Receiver<String>,
}

impl Tool {
    /// Starts `bin` and waits for the line that says it listens.
    fn listening(bin: &str, args: &[&str]) -> Self {
        Self::listening_with_env(bin, args, &[])
    }

    fn listening_with_env(bin: &str, args: &[&str], env: &[(&str, &str)]) -> Self {
        let mut child = own_process::command(bin)
            .args(args)
            .envs(env.iter().copied())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn the tool");
        let (tx, lines) = channel();
        let out = BufReader::new(child.stdout.take().expect("piped"));
        let err = BufReader::new(child.stderr.take().expect("piped"));
        let also = tx.clone();
        std::thread::spawn(move || {
            out.lines()
                .map_while(Result::ok)
                .try_for_each(|l| tx.send(l))
        });
        std::thread::spawn(move || {
            err.lines()
                .map_while(Result::ok)
                .try_for_each(|l| also.send(l))
        });
        let tool = Self { child, lines };
        let line = tool.lines.recv_timeout(fact_budget::FACT_BUDGET);
        assert!(
            line.as_ref().is_ok_and(|l| l.contains("listening on")),
            "{bin}: {line:?}"
        );
        tool
    }
}

impl Drop for Tool {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// A socket whose multicast stays on loopback.
fn client() -> UdpSocket {
    let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind a client");
    socket2::SockRef::from(&socket)
        .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
        .expect("send multicast on loopback");
    socket
}

fn search(name: &str) -> Vec<u8> {
    PvaCodec { big_endian: false }.build_search(1, 1, name, [127, 0, 0, 1], 9, false)
}

/// A SEARCH that announces 2^32-1 protocols and ends there.
fn endless_search() -> Vec<u8> {
    let mut frame = search("");
    let after_reply_port = 8 + 4 + 4 + 16 + 2;
    frame.truncate(after_reply_port);
    frame.extend([0xfe, 0xff, 0xff, 0xff, 0xff]);
    let payload = (frame.len() - 8) as u32;
    frame[4..8].copy_from_slice(&payload.to_le_bytes());
    frame
}

#[test]
fn pvxvct_goes_on_after_a_search_shorter_than_its_counts() {
    let port = named_port::HeldPort::udp();
    let group = Ipv4Addr::new(239, 255, 76, 1);
    let tool = Tool::listening(
        env!("CARGO_BIN_EXE_pvxvct-rs"),
        &[
            "-C",
            "-p",
            &port.port.to_string(),
            "-B",
            &format!("{group}@127.0.0.1"),
        ],
    );
    let client = client();
    let to = SocketAddr::from((group, port.port));
    client.send_to(&endless_search(), to).expect("send");
    let until = deadline_from_now(fact_budget::FACT_BUDGET);
    loop {
        client.send_to(&search("VCT:AFTER"), to).expect("send");
        match tool.lines.recv_timeout(Duration::from_millis(200)) {
            Ok(line) => {
                assert!(line.contains(r#"pvs=["VCT:AFTER"]"#), "{line}");
                break;
            }
            Err(_) => assert!(Instant::now() < until, "the next SEARCH was never shown"),
        }
    }
}

fn beacon(guid: u8) -> Vec<u8> {
    let mut frame = vec![0xca, 2, 0, 0, 38, 0, 0, 0];
    frame.extend([guid; 12]);
    frame.extend([0; 4 + 16]);
    frame.extend(5075u16.to_le_bytes());
    frame.extend(b"\x03tcp");
    frame
}

/// The next datagram a `-F` destination is sent.
fn forwarded(destination: &UdpSocket) -> Vec<u8> {
    destination
        .set_read_timeout(Some(fact_budget::FACT_BUDGET))
        .expect("set the timeout");
    let mut buf = [0; 1500];
    let n = destination.recv(&mut buf).expect("a forwarded datagram");
    buf[..n].to_vec()
}

fn is_search_for(frame: &[u8], name: &str) -> bool {
    frame[3] == 3 && frame.windows(name.len()).any(|w| w == name.as_bytes())
}

#[test]
fn mshim_forwards_only_what_was_sent_to_its_listen_address() {
    use epics_pva_rs::udp_collector::{Dests, Family, UdpManager};

    let port = named_port::HeldPort::udp();
    let group = Ipv4Addr::new(239, 255, 76, 2);
    let mut server = UdpManager::instance(false)
        .on_search(
            Family::V4,
            port.port,
            Dests::Only(vec![Ipv4Addr::LOCALHOST.into()]),
            &[],
        )
        .expect("a local server's listener");
    let destination = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind the destination");
    let _tool = Tool::listening(
        env!("CARGO_BIN_EXE_mshim-rs"),
        &[
            "-L",
            &format!("{group}:{}@127.0.0.1", port.port),
            "-F",
            &destination.local_addr().expect("bound").to_string(),
        ],
    );
    let client = client();
    let send = |frame: &[u8], ip: Ipv4Addr| {
        client.send_to(frame, (ip, port.port)).expect("send");
    };
    send(&search("TO:HOST"), Ipv4Addr::LOCALHOST);
    #[cfg(target_os = "linux")]
    {
        client.set_broadcast(true).expect("allow broadcast");
        send(&search("TO:ALL"), Ipv4Addr::new(127, 255, 255, 255));
    }
    send(&search("TO:GROUP"), group);
    let first = forwarded(&destination);
    assert!(is_search_for(&first, "TO:GROUP"), "{first:x?}");
    send(&beacon(0xaa), Ipv4Addr::LOCALHOST);
    send(&beacon(0xbb), group);
    let second = forwarded(&destination);
    assert_eq!((second[3], second[8]), (0, 0xbb), "{second:x?}");
    let answered = server.blocking_recv().expect("the listener is open");
    assert!(is_search_for(&answered.frame, "TO:HOST"));
}

#[test]
fn mshim_forwards_what_was_sent_to_its_unicast_listen_address() {
    let port = named_port::HeldPort::udp();
    let destination = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind the destination");
    let _tool = Tool::listening(
        env!("CARGO_BIN_EXE_mshim-rs"),
        &[
            "-L",
            &format!("127.0.0.1:{}", port.port),
            "-F",
            &destination.local_addr().expect("bound").to_string(),
        ],
    );
    let client = client();
    let to = SocketAddr::from((Ipv4Addr::LOCALHOST, port.port));
    client.send_to(&search("TO:HOST"), to).expect("send");
    let first = forwarded(&destination);
    assert!(is_search_for(&first, "TO:HOST"), "{first:x?}");
    client.send_to(&beacon(0xaa), to).expect("send");
    assert_eq!(forwarded(&destination)[3], 0, "the beacon");
}

/// A SEARCH that a collector of this host was sent and passes on, as one sent
/// to a unicast address is, comes from that collector's port.
#[test]
fn mshim_forwards_to_a_server_on_the_port_the_search_came_from() {
    use epics_base_rs::net::{PortOrigin, PortUse};

    let port = named_port::HeldPort::udp();
    let at = SocketAddr::from((Ipv4Addr::LOCALHOST, port.port));
    let _tool = Tool::listening(
        env!("CARGO_BIN_EXE_mshim-rs"),
        &["-L", &at.to_string(), "-F", &at.to_string()],
    );
    let server =
        socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::DGRAM, None).expect("a socket");
    PortUse::Shared
        .bind(&server, at, PortOrigin::Configured)
        .expect("bind the server");
    server
        .set_multicast_if_v4(&Ipv4Addr::LOCALHOST)
        .expect("send multicast on loopback");
    let server = UdpSocket::from(server);

    let mut passed_on = PvaCodec::build_origin_tag_prefix(Ipv4Addr::LOCALHOST).to_vec();
    passed_on.extend(search("TO:HOST"));
    let group = (Ipv4Addr::new(224, 0, 0, 128), port.port);
    server.send_to(&passed_on, group).expect("send");
    let first = forwarded(&server);
    assert!(is_search_for(&first, "TO:HOST"), "{first:x?}");
}

/// The multicast TTL of the next datagram `socket` receives.
#[cfg(target_os = "linux")]
fn next_ttl(socket: &UdpSocket) -> libc::c_int {
    use std::os::fd::AsRawFd;

    let mut data = [0u8; 1500];
    let mut control = [0u64; 8];
    let mut iov = libc::iovec {
        iov_base: data.as_mut_ptr().cast(),
        iov_len: data.len(),
    };
    // SAFETY: all-zero is a valid msghdr, and each pointer in it is to a
    // local that outlives the call, given with its size.
    unsafe {
        let mut msg: libc::msghdr = std::mem::zeroed();
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control.as_mut_ptr().cast();
        msg.msg_controllen = std::mem::size_of_val(&control);
        let n = libc::recvmsg(socket.as_raw_fd(), &mut msg, 0);
        assert!(n >= 0, "{}", std::io::Error::last_os_error());
        let header = libc::CMSG_FIRSTHDR(&msg);
        assert!(!header.is_null() && (*header).cmsg_type == libc::IP_TTL);
        libc::CMSG_DATA(header)
            .cast::<libc::c_int>()
            .read_unaligned()
    }
}

#[cfg(target_os = "linux")]
#[test]
fn mshim_sends_each_group_with_its_own_ttl() {
    use std::os::fd::AsRawFd;

    const SENT_PER_LISTENER: usize = 10_000;
    let listens = [named_port::HeldPort::udp(), named_port::HeldPort::udp()];
    let to = [
        (Ipv4Addr::new(239, 255, 76, 3), 1),
        (Ipv4Addr::new(239, 255, 76, 4), 8),
    ];
    let destinations = to.map(|(group, _)| {
        let socket = UdpSocket::bind((group, 0)).expect("bind the group");
        socket
            .join_multicast_v4(&group, &Ipv4Addr::LOCALHOST)
            .expect("join on loopback");
        let on: libc::c_int = 1;
        // SAFETY: `on` is the int the option takes, given with its size.
        let set = unsafe {
            libc::setsockopt(
                socket.as_raw_fd(),
                libc::IPPROTO_IP,
                libc::IP_RECVTTL,
                (&raw const on).cast(),
                std::mem::size_of_val(&on) as libc::socklen_t,
            )
        };
        assert_eq!(set, 0, "{}", std::io::Error::last_os_error());
        socket
    });
    let mut args = Vec::new();
    for listen in &listens {
        args.extend(["-L".to_string(), format!("127.0.0.1:{}", listen.port)]);
    }
    for (socket, (group, ttl)) in destinations.iter().zip(to) {
        let port = socket.local_addr().expect("bound").port();
        args.extend(["-F".into(), format!("{group}:{port},{ttl}@127.0.0.1")]);
    }
    let args: Vec<&str> = args.iter().map(String::as_str).collect();
    let _tool = Tool::listening(env!("CARGO_BIN_EXE_mshim-rs"), &args);

    let done = std::sync::atomic::AtomicBool::new(false);
    let done = &done;
    std::thread::scope(|scope| {
        let readers = [0, 1].map(|i| {
            let (socket, (group, ttl)) = (&destinations[i], to[i]);
            scope.spawn(move || {
                socket
                    .set_read_timeout(Some(fact_budget::FACT_BUDGET))
                    .expect("set the timeout");
                while !done.load(std::sync::atomic::Ordering::Relaxed) {
                    assert_eq!(next_ttl(socket), ttl, "sent to {group}");
                }
            })
        });
        let senders = [0, 1].map(|i| {
            let port = listens[i].port;
            scope.spawn(move || {
                let client = client();
                let frame = beacon(0xaa);
                for _ in 0..SENT_PER_LISTENER {
                    client
                        .send_to(&frame, (Ipv4Addr::LOCALHOST, port))
                        .expect("send");
                }
            })
        });
        for sender in senders {
            sender.join().expect("a sender");
        }
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        // Wakes a reader that waits for one more.
        let client = client();
        for reader in readers {
            while !reader.is_finished() {
                client
                    .send_to(&beacon(0xbb), (Ipv4Addr::LOCALHOST, listens[0].port))
                    .expect("send");
                std::thread::yield_now();
            }
            reader.join().expect("every datagram has its group's TTL");
        }
    });
}

#[test]
fn mshim_tells_once_that_a_destinations_interface_is_down() {
    let listen = named_port::HeldPort::udp();
    let after = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).expect("bind the last destination");
    let after_port = after.local_addr().expect("bound").port();
    let mut tool = Tool::listening(
        env!("CARGO_BIN_EXE_mshim-rs"),
        &[
            "-L",
            &format!("127.0.0.1:{}", listen.port),
            "-F",
            "239.255.76.5:9@192.0.2.7",
            "-F",
            "239.255.76.6:9@192.0.2.8",
            "-F",
            &format!("127.0.0.1:{after_port}"),
        ],
    );
    let client = client();
    for guid in 0..3 {
        client
            .send_to(&beacon(guid), (Ipv4Addr::LOCALHOST, listen.port))
            .expect("send");
        forwarded(&after);
    }
    tool.child.kill().expect("end the tool");
    let lines: Vec<String> = tool.lines.iter().collect();
    for (group, iface) in [("239.255.76.5", "192.0.2.7"), ("239.255.76.6", "192.0.2.8")] {
        let told = format!("forward to {group}:9: not by interface {iface}: ");
        let told = lines.iter().filter(|l| l.contains(&told)).count();
        assert_eq!(told, 1, "{lines:#?}");
    }
}

#[test]
fn mshim_takes_the_servers_broadcast_port_before_the_clients() {
    let first_listen = |env: &[(&str, &str)]| {
        let tool = Tool::listening_with_env(
            env!("CARGO_BIN_EXE_mshim-rs"),
            &["-L", "127.0.0.1", "-F", "127.0.0.1:9"],
            env,
        );
        tool.lines
            .recv_timeout(fact_budget::FACT_BUDGET)
            .expect("the endpoint it listens on")
    };
    let ports = [named_port::HeldPort::udp(), named_port::HeldPort::udp()];
    let [servers, clients] = ports.each_ref().map(|p| p.port.to_string());
    let clients_only = [("EPICS_PVA_BROADCAST_PORT", clients.as_str())];
    let both = [
        ("EPICS_PVAS_BROADCAST_PORT", servers.as_str()),
        clients_only[0],
    ];
    assert_eq!(first_listen(&both), format!("  listen 127.0.0.1:{servers}"));
    assert_eq!(
        first_listen(&clients_only),
        format!("  listen 127.0.0.1:{clients}")
    );
}

/// `pvxmshim` traps both signals and returns 0 from `main`.
#[cfg(unix)]
#[test]
fn mshim_exits_0_on_sigterm_as_on_sigint() {
    for signal in [libc::SIGTERM, libc::SIGINT] {
        let port = named_port::HeldPort::udp();
        let mut tool = Tool::listening(
            env!("CARGO_BIN_EXE_mshim-rs"),
            &[
                "-L",
                &format!("127.0.0.1:{}", port.port),
                "-F",
                "127.0.0.1:9",
            ],
        );
        // SAFETY: the child is not reaped yet, so the pid is its own.
        assert_eq!(unsafe { libc::kill(tool.child.id() as i32, signal) }, 0);
        let status = tool.child.wait().expect("wait for the tool");
        assert_eq!(status.code(), Some(0), "signal {signal}: {status}");
    }
}
