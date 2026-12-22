//! What `pvxvct-rs` prints and `mshim-rs` forwards, for datagrams sent to
//! them on loopback.
#![cfg(tokio_backend)]

use std::io::{BufRead, BufReader};
use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::process::{Child, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use epics_pva_rs::codec::PvaCodec;

/// A tool that runs until dropped, with the lines of both its streams.
struct Tool {
    child: Child,
    lines: Receiver<String>,
}

impl Tool {
    /// Starts `bin` and waits for the line that says it listens.
    fn listening(bin: &str, args: &[&str]) -> Self {
        let mut child = own_process::command(bin)
            .args(args)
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
    let until = Instant::now() + fact_budget::FACT_BUDGET;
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
