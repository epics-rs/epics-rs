//! **No peer, and no shortage of descriptors, takes the introspection
//! endpoint down.**
//!
//! A refused `accept` was retried without a pause, and a request line was read
//! to its end however long it was.

#![cfg(tokio_backend)]

use std::io::{Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::time::{Duration, Instant};

use epics_ca_rs::server::introspection::{IntrospectionState, run_introspection};
use epics_libcom_rs::runtime::time::deadline_from_now;
use fact_budget::FACT_BUDGET;

/// What the endpoint takes for a request line and its headers together.
const MAX_HEAD: usize = 16 * 1024;

/// An endpoint on `port`, answering.
fn serve(port: u16) -> (tokio::runtime::Runtime, SocketAddr) {
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .expect("runtime");
    let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
    rt.spawn(run_introspection(addr, IntrospectionState::new(0)));
    let deadline = deadline_from_now(FACT_BUDGET);
    while let Err(e) = TcpStream::connect(addr) {
        assert!(Instant::now() < deadline, "no endpoint: {e}");
        std::thread::sleep(Duration::from_millis(5));
    }
    (rt, addr)
}

fn connect(addr: SocketAddr) -> TcpStream {
    let c = TcpStream::connect(addr).expect("connect");
    c.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    c.set_write_timeout(Some(FACT_BUDGET)).unwrap();
    c
}

/// The reply to `request`; empty when the endpoint hung up without one.
fn ask(addr: SocketAddr, request: &[u8]) -> String {
    let mut c = connect(addr);
    let mut reply = String::new();
    let _ = c.write_all(request);
    let _ = c.read_to_string(&mut reply);
    reply
}

/// A `/healthz` request of `len` bytes.
fn request_of(len: usize) -> Vec<u8> {
    let (head, end) = ("GET /healthz HTTP/1.1\r\nx-pad: ", "\r\n\r\n");
    let pad = "a".repeat(len - head.len() - end.len());
    format!("{head}{pad}{end}").into_bytes()
}

#[test]
fn a_request_head_is_read_up_to_its_limit_and_no_further() {
    let held = named_port::HeldPort::tcp();
    let (_rt, addr) = serve(held.port);

    let reply = ask(addr, &request_of(MAX_HEAD));
    assert!(reply.starts_with("HTTP/1.1 200 "), "at the limit: {reply}");
    assert_eq!(ask(addr, &request_of(MAX_HEAD + 1)), "", "past the limit");

    let mut endless = connect(addr);
    let chunk = [b'a'; 64 * 1024];
    let refused = (0..1024).any(|_| endless.write_all(&chunk).is_err());
    assert!(refused, "the endpoint took a request line of 64 MiB");
    let reply = ask(addr, b"GET /healthz HTTP/1.1\r\n\r\n");
    assert!(reply.starts_with("HTTP/1.1 200 "), "afterwards: {reply}");
}

#[cfg(unix)]
#[test]
fn an_endpoint_out_of_descriptors_says_so_and_recovers() {
    let Some([port]) = named_port::rerun_holding_ports([named_port::HeldPort::tcp], |_| {
        Vec::<(&str, String)>::new()
    }) else {
        return;
    };
    let (_rt, addr) = serve(port);
    let mut console = epics_base_rs::runtime::log::ErrlogCapture::start();
    // Two, as macOS closes a connection it has no descriptor for, where
    // others keep it for the next accept.
    let waiting = [(); 2].map(|()| {
        socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)
            .map(TcpStream::from)
            .expect("socket")
    });
    let mut said = Vec::new();
    {
        let _held = own_process::NoFdLeft::hold();
        for waiting in &waiting {
            socket2::SockRef::from(waiting)
                .connect(&addr.into())
                .expect("connect");
        }
        let deadline = deadline_from_now(FACT_BUDGET);
        while !said
            .iter()
            .any(|l: &String| l.contains("accept failed 2 time(s) in a row"))
        {
            assert!(Instant::now() < deadline, "console: {said:?}");
            std::thread::sleep(Duration::from_millis(5));
            said.extend(console.take());
        }
    }
    const HEALTH: &[u8] = b"GET /healthz HTTP/1.1\r\n\r\n";
    #[cfg(not(target_vendor = "apple"))]
    for mut waiting in waiting {
        waiting.set_read_timeout(Some(FACT_BUDGET)).unwrap();
        waiting.write_all(HEALTH).expect("request");
        let mut reply = String::new();
        waiting.read_to_string(&mut reply).expect("reply");
        assert!(reply.starts_with("HTTP/1.1 200 "), "waiting: {reply}");
    }
    let reply = ask(addr, HEALTH);
    assert!(reply.starts_with("HTTP/1.1 200 "), "afterwards: {reply}");
}
