//! Regression test (R9-18): a post-put readback timeout is NOT fatal in
//! `caput`.
//!
//! C `caput.c:583` calls `caget()` after the put and returns its status as
//! the process exit code (`caput.c:589`). Inside that `caget()` only
//! `if (!nConn) return 1` (`caput.c:181`) yields a non-zero return — a
//! `ca_pend_io` TIMEOUT merely prints "Read operation timed out: PV data was
//! not read." on stderr (`caput.c:186-188`, no `return`) and falls through to
//! the print loop, which renders the `calloc`'d, never-filled buffer
//! (`caput.c:167,201-209`) and returns 0 (`caput.c:239`). So C emits a
//! `New : <name> <zeroed value>` line and exits 0.
//!
//! Pre-fix `caput-rs` classified the readback timeout as fatal: it printed
//! the same stderr warning and then `exit(1)` with NO `New :` line — which
//! breaks scripts keying on caput's exit status.
//!
//! The scenario needs a PV that CONNECTS and accepts the write but never
//! answers a get. A framing proxy in front of a real `CaServer` provides
//! exactly that: it relays everything except `CA_PROTO_READ_NOTIFY`, which
//! it swallows, so every `ca_array_get` runs out its `-w` window.

#![cfg(tokio_backend)]
#![cfg(feature = "client-core")]

use std::net::SocketAddr;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use epics_base_rs::server::records::ai::AiRecord;
use epics_base_rs::server::records::bo::BoRecord;
use epics_ca_rs::client::CaClient;
use epics_ca_rs::protocol::{CA_PROTO_READ_NOTIFY, CA_PROTO_SEARCH, CaHeader};
use epics_ca_rs::server::CaServer;
use epics_ca_rs::{CaError, CaResult};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream, UdpSocket};
use tokio::process::Command;
/// Bind the proxy's TCP circuit listener beside `udp`, its search socket, on
/// an ephemeral number of its own — a port is TAKEN by binding it, never
/// probed and handed on.
///
/// The two numbers are deliberately unrelated. A CA client learns the data
/// circuit's port from the SEARCH reply header's `data_type` field, never from
/// where it sent the search — C `udpiiu.cpp:1077-1090` ("the type field is
/// abused to carry the port number so that we can have multiple servers on one
/// host"), Rust `client/search.rs:1841`. The proxy rewrites that field below,
/// so one number on both protocols buys nothing, and insisting on it is what
/// broke this test on Windows CI: Hyper-V's administered port exclusions are
/// per-protocol and both ephemeral allocators are sequential, so an anchor
/// that lands in a block excluded on the *other* protocol stays inside it for
/// every retry — whichever protocol anchors the pair.
async fn bind_proxy_sockets(udp: UdpSocket) -> (UdpSocket, TcpListener, u16, u16) {
    let tcp = TcpListener::bind(("127.0.0.1", 0))
        .await
        .expect("bind proxy TCP");
    let search_port = udp.local_addr().expect("proxy UDP addr").port();
    let circuit_port = tcp.local_addr().expect("proxy TCP addr").port();
    (udp, tcp, search_port, circuit_port)
}

/// Relay one direction of a CA circuit, frame by frame, dropping and counting
/// every `CA_PROTO_READ_NOTIFY`. Frames are 16-byte header + payload; the PV
/// under test is a scalar, so no extended (0xffff) header can appear.
async fn relay(
    mut from: tokio::net::tcp::OwnedReadHalf,
    mut to: tokio::net::tcp::OwnedWriteHalf,
    swallowed: Arc<AtomicUsize>,
) {
    let mut buf = Vec::new();
    let mut chunk = [0u8; 4096];
    loop {
        let n = match from.read(&mut chunk).await {
            Ok(0) | Err(_) => return,
            Ok(n) => n,
        };
        buf.extend_from_slice(&chunk[..n]);

        while buf.len() >= CaHeader::SIZE {
            let cmmd = u16::from_be_bytes([buf[0], buf[1]]);
            let postsize = u16::from_be_bytes([buf[2], buf[3]]) as usize;
            let total = CaHeader::SIZE + postsize;
            if buf.len() < total {
                break;
            }
            let frame: Vec<u8> = buf.drain(..total).collect();
            // Swallow the get — request or response, whichever direction this
            // relay carries. The peer never sees it, so the client's
            // `ca_array_get` times out on a fully connected channel.
            if cmmd == CA_PROTO_READ_NOTIFY {
                swallowed.fetch_add(1, Ordering::SeqCst);
                continue;
            }
            if to.write_all(&frame).await.is_err() {
                return;
            }
        }
    }
}

/// Stand a UDP+TCP proxy searched on `udp` in front of the server. The UDP
/// half relays the
/// name search to `server_udp` and rewrites the TCP port the server
/// advertises in its SEARCH reply (header `data_type`) to the proxy's own,
/// so the client's data circuit lands here and is relayed to `server_tcp`.
/// Returns the proxy's UDP search port, the one the client is pointed at,
/// and the count of reads it has swallowed.
///
/// The two server ports are distinct: the server bound them itself from
/// `.port(0)`, so the UDP search port and the TCP data port are separate
/// ephemerals.
async fn read_dropping_proxy(
    udp: UdpSocket,
    server_udp: u16,
    server_tcp: u16,
) -> (u16, Arc<AtomicUsize>) {
    let (udp, tcp, search_port, circuit_port) = bind_proxy_sockets(udp).await;
    let search: SocketAddr = format!("127.0.0.1:{server_udp}").parse().unwrap();
    let circuit: SocketAddr = format!("127.0.0.1:{server_tcp}").parse().unwrap();

    tokio::spawn(async move {
        let upstream = UdpSocket::bind(("127.0.0.1", 0))
            .await
            .expect("bind proxy upstream UDP");
        let mut buf = [0u8; 4096];
        loop {
            let Ok((n, client)) = udp.recv_from(&mut buf).await else {
                return;
            };
            if upstream.send_to(&buf[..n], search).await.is_err() {
                continue;
            }
            let mut reply = [0u8; 4096];
            let Ok(Ok((rn, _))) =
                tokio::time::timeout(Duration::from_secs(2), upstream.recv_from(&mut reply)).await
            else {
                continue;
            };
            // Patch every SEARCH reply's advertised TCP port (m_dataType) to
            // the proxy's, so the client opens its data circuit through us.
            let mut off = 0usize;
            while off + CaHeader::SIZE <= rn {
                let cmmd = u16::from_be_bytes([reply[off], reply[off + 1]]);
                let postsize = u16::from_be_bytes([reply[off + 2], reply[off + 3]]) as usize;
                if cmmd == CA_PROTO_SEARCH {
                    reply[off + 4..off + 6].copy_from_slice(&circuit_port.to_be_bytes());
                }
                off += CaHeader::SIZE + postsize;
            }
            let _ = udp.send_to(&reply[..rn], client).await;
        }
    });

    let swallowed = Arc::new(AtomicUsize::new(0));
    let count = swallowed.clone();
    tokio::spawn(async move {
        loop {
            let Ok((client, _)) = tcp.accept().await else {
                return;
            };
            let Ok(upstream) = TcpStream::connect(circuit).await else {
                continue;
            };
            let (cr, cw) = client.into_split();
            let (sr, sw) = upstream.into_split();
            tokio::spawn(relay(cr, sw, count.clone()));
            tokio::spawn(relay(sr, cw, count.clone()));
        }
    });

    (search_port, swallowed)
}

/// `caput` against a PV whose get never answers: C warns on stderr, prints
/// the zeroed readback as `New :`, and exits 0.
#[tokio::test(flavor = "multi_thread")]
async fn caput_readback_timeout_prints_the_new_line_and_exits_zero() {
    let server = CaServer::builder()
        .port(0)
        .record("R918:PUT", AiRecord::new(1.0))
        .build()
        .await
        .expect("build CA server");
    let (server_udp, server_tcp) = (server.udp_port(), server.tcp_port());
    tokio::spawn(async move { server.run().await });

    let (search_port, _) = read_dropping_proxy(proxy_udp().await, server_udp, server_tcp).await;

    // `-w` is the single pend_io window covering BOTH the connect (search +
    // data circuit, relayed through this test's UDP+TCP proxy) and the readback
    // get. Only the readback is under test, and it is DETERMINISTIC: the proxy
    // swallows every CA_PROTO_READ_NOTIFY, so the get times out no matter how
    // long the window is. A too-tight window instead makes the load-sensitive
    // path — the proxy-relayed connect — race the clock, so under load caput
    // aborts with "Channel connect timed out" and never reaches the readback
    // this test asserts on. 2 s matches the sibling `caput_old_read_never_aborts`
    // (same proxy shape, same deterministically-denied read).
    let out = Command::from(own_process::command(env!("CARGO_BIN_EXE_caput-rs")))
        .args(["-w", "2", "R918:PUT", "42"])
        .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search_port}"))
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_SERVER_PORT", search_port.to_string())
        .output()
        .await
        .expect("run caput-rs");

    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);

    assert!(
        stderr.contains("Read operation timed out: PV data was not read."),
        "C warns on the readback timeout (caput.c:188), got stderr: {stderr:?}"
    );
    assert!(
        stdout.contains("New : R918:PUT"),
        "C still prints the New line after a readback timeout (caput.c:581-583); got: {stdout:?}"
    );
    // C prints the calloc'd, never-filled DBR_TIME_DOUBLE buffer: a zeroed
    // double renders as `0` (caput.c:201-209 + val2str).
    let new_line = stdout
        .lines()
        .find(|l| l.starts_with("New : "))
        .expect("a New line");
    assert!(
        new_line.trim_end().ends_with(" 0"),
        "the timed-out readback renders C's zeroed buffer; got: {new_line:?}"
    );
    assert_eq!(
        out.status.code(),
        Some(0),
        "a readback timeout does NOT change caput's exit status (caput.c:239); \
         stderr: {stderr:?}"
    );
}

/// Serve `record` as `name` behind the read-dropping proxy; the proxy's
/// search port.
async fn served_without_reads(
    name: &str,
    record: impl epics_base_rs::server::record::Record,
) -> u16 {
    let server = CaServer::builder()
        .port(0)
        .record(name, record)
        .build()
        .await
        .expect("build CA server");
    let (server_udp, server_tcp) = (server.udp_port(), server.tcp_port());
    tokio::spawn(async move { server.run().await });
    read_dropping_proxy(proxy_udp().await, server_udp, server_tcp)
        .await
        .0
}

/// The search socket of a proxy whose port is handed to a child process.
async fn proxy_udp() -> UdpSocket {
    UdpSocket::bind(("127.0.0.1", 0))
        .await
        .expect("bind proxy UDP")
}

/// Run `caput-rs args` against the proxy: its output and how long it took.
async fn caput(search_port: u16, args: &[&str]) -> (std::process::Output, Duration) {
    let started = std::time::Instant::now();
    let out = Command::from(own_process::command(env!("CARGO_BIN_EXE_caput-rs")))
        .args(args)
        .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{search_port}"))
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_SERVER_PORT", search_port.to_string())
        .output()
        .await
        .expect("run caput-rs");
    (out, started.elapsed())
}

/// `-l`'s TIME-class readbacks are gets under the same
/// `ca_pend_io(caTimeout)` as the plain one (caput.c:172, 186): unanswered,
/// each ends at the `-w` window, not at a deadline of the client's own.
#[tokio::test(flavor = "multi_thread")]
async fn caput_long_readback_times_out_at_its_w() {
    let search_port = served_without_reads("R918:LONG", AiRecord::new(1.0)).await;
    let (out, took) = caput(search_port, &["-l", "-w", "2", "R918:LONG", "42"]).await;
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        stderr.contains("Read operation timed out: PV data was not read."),
        "got stderr: {stderr:?}"
    );
    assert_eq!(out.status.code(), Some(0), "stderr: {stderr:?}");
    assert!(
        took < Duration::from_secs(20),
        "two 2 s readbacks took {took:?}"
    );
}

/// An ENUM field's menu read is `ca_array_get(DBR_GR_ENUM)` +
/// `ca_pend_io(caTimeout)` (caput.c:459-465): unanswered, it aborts the put
/// at the `-w` window.
#[tokio::test(flavor = "multi_thread")]
async fn caput_enum_menu_read_times_out_at_its_w() {
    let search_port = served_without_reads("R918:ENUM", BoRecord::new(0)).await;
    let (out, took) = caput(search_port, &["-w", "2", "R918:ENUM", "1"]).await;
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        stderr.contains("Read operation timed out: ENUM data was not read."),
        "got stderr: {stderr:?}"
    );
    assert_eq!(out.status.code(), Some(1), "stderr: {stderr:?}");
    assert!(
        took < Duration::from_secs(20),
        "a 2 s menu read took {took:?}"
    );
}

/// `op` ends `Timeout` after the proxy swallowed its read, and well before
/// the 30 s the client once gave every get.
async fn read_ends_at_its_bound<T: std::fmt::Debug>(
    what: &str,
    swallowed: &AtomicUsize,
    op: impl std::future::Future<Output = CaResult<T>>,
) {
    let before = swallowed.load(Ordering::SeqCst);
    let started = Instant::now();
    let got = tokio::time::timeout(fact_budget::FACT_BUDGET, op)
        .await
        .unwrap_or_else(|_| panic!("{what} still waits on its unanswered read"));
    let took = started.elapsed();
    assert!(matches!(got, Err(CaError::Timeout)), "{what}: {got:?}");
    assert!(
        swallowed.load(Ordering::SeqCst) > before,
        "{what} timed out before it read"
    );
    assert!(took < Duration::from_secs(20), "{what} took {took:?}");
}

/// `CaClient`'s by-name one-shots give each read the bound C's tools give it,
/// their one `ca_pend_io(caTimeout)` (`caget.c:234`, `caput.c:460`): the
/// `caget` read, and the ENUM menu read of `caput` and `caput_callback`.
#[tokio::test(flavor = "multi_thread")]
async fn ca_client_one_shot_reads_end_at_their_bound() {
    let Some([port]) =
        named_port::rerun_holding_ports([named_port::HeldPort::udp], own_process::ca_search)
    else {
        return;
    };
    let server = CaServer::builder()
        .port(0)
        .record("R918:CLI:AI", AiRecord::new(1.0))
        .record("R918:CLI:BO", BoRecord::new(0))
        .build()
        .await
        .expect("build CA server");
    let (server_udp, server_tcp) = (server.udp_port(), server.tcp_port());
    tokio::spawn(async move { server.run().await });
    let udp = named_port::bind_udp_beside(std::net::Ipv4Addr::LOCALHOST, port)
        .expect("bind proxy UDP beside the hold");
    udp.set_nonblocking(true).expect("nonblocking proxy UDP");
    let udp = UdpSocket::from_std(udp).expect("proxy UDP");
    let (_, swallowed) = read_dropping_proxy(udp, server_udp, server_tcp).await;
    let client = CaClient::new().await.expect("CA client");
    // Held open so each one-shot connects over a circuit already up.
    let mut warm = Vec::new();
    for name in ["R918:CLI:AI", "R918:CLI:BO"] {
        let ch = client.create_channel(name);
        ch.wait_connected(fact_budget::FACT_BUDGET)
            .await
            .unwrap_or_else(|e| panic!("{name} connects through the proxy: {e:?}"));
        warm.push(ch);
    }

    read_ends_at_its_bound("caget", &swallowed, client.caget("R918:CLI:AI")).await;
    read_ends_at_its_bound("caput", &swallowed, client.caput("R918:CLI:BO", "1")).await;
    read_ends_at_its_bound(
        "caput_callback",
        &swallowed,
        client.caput_callback("R918:CLI:BO", "1", 2.0),
    )
    .await;
}
