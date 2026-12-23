//! A `caput` whose `-w` runs out while the server still takes the put ends
//! only once the server has all of it: C's exit does not cut it short either.

// Elsewhere a command line is too short to hold a put no socket buffers whole.
#![cfg(target_os = "linux")]

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, TcpListener, UdpSocket};
use std::process::Stdio;
use std::sync::mpsc;
use std::time::Duration;

use epics_ca_rs::protocol::{
    CA_PROTO_ACCESS_RIGHTS, CA_PROTO_CREATE_CHAN, CA_PROTO_SEARCH, CA_PROTO_VERSION,
    CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY, CaHeader,
};

const MINOR: u16 = 13;
const DBR_DOUBLE: u16 = 6;
const ELEMENTS: usize = 110_000;
/// Each goes as a `DBR_STRING`: more than Linux's largest default send buffer.
const PUT: usize = 40 * ELEMENTS;
/// How long a caput that has told of its timeout is left to end before the
/// server reads on: one that does not wait for its put is gone by then, and
/// the server gets what the kernel held.
const UNREAD: Duration = Duration::from_millis(500);

/// Serves one client its one channel, and reads its put [`UNREAD`] after the
/// first message on `caput`, or once `caput` closes. The size of the put, or
/// what kept it from being read whole.
fn serve(udp: UdpSocket, caput: mpsc::Receiver<()>) -> std::io::Result<usize> {
    let tcp = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))?;
    let mut datagram = [0; 2048];
    'search: loop {
        let (len, client) = udp.recv_from(&mut datagram)?;
        let mut rest = &datagram[..len];
        while let Ok(asked) = CaHeader::from_bytes(rest) {
            if asked.cmmd == CA_PROTO_SEARCH {
                let mut reply = CaHeader::new(CA_PROTO_SEARCH);
                reply.postsize = 8;
                reply.data_type = tcp.local_addr()?.port();
                reply.cid = u32::MAX;
                reply.available = asked.available;
                let mut reply = reply.to_bytes().to_vec();
                reply.extend_from_slice(&MINOR.to_be_bytes());
                reply.extend_from_slice(&[0; 6]);
                udp.send_to(&reply, client)?;
                break 'search;
            }
            rest = &rest[CaHeader::SIZE + usize::from(asked.postsize)..];
        }
    }
    let (mut circuit, _) = tcp.accept()?;
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = MINOR;
    circuit.write_all(&version.to_bytes())?;
    loop {
        let mut header = [0; CaHeader::SIZE];
        circuit.read_exact(&mut header)?;
        let asked = CaHeader::from_bytes(&header).expect("a CA header");
        let mut size = usize::from(asked.postsize);
        if asked.postsize == u16::MAX {
            let mut long = [0; 8];
            circuit.read_exact(&mut long)?;
            size = u32::from_be_bytes(long[..4].try_into().unwrap()) as usize;
        }
        let put = [CA_PROTO_WRITE, CA_PROTO_WRITE_NOTIFY].contains(&asked.cmmd);
        if put {
            caput.recv().expect("caput tells of its timeout");
            let _ = caput.recv_timeout(UNREAD);
        }
        circuit.read_exact(&mut vec![0; size])?;
        if put {
            circuit.read_to_end(&mut Vec::new())?;
            return Ok(size);
        }
        if asked.cmmd == CA_PROTO_CREATE_CHAN {
            let mut rights = CaHeader::new(CA_PROTO_ACCESS_RIGHTS);
            rights.cid = asked.cid;
            rights.available = 3;
            let mut created = CaHeader::new(CA_PROTO_CREATE_CHAN);
            created.data_type = DBR_DOUBLE;
            created.cid = asked.cid;
            created.available = 1;
            created
                .set_payload_size(0, ELEMENTS as u32, MINOR)
                .expect("this minor has long arrays");
            circuit.write_all(&rights.to_bytes())?;
            circuit.write_all(&created.to_bytes_extended())?;
        }
    }
}

/// The server has the whole put of a `caput-rs option` that tells by `line`
/// that `-w` ran out and exits with `code`.
fn a_put_is_sent_whole(option: &str, line: &str, code: i32) {
    let udp = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let port = udp.local_addr().unwrap().port().to_string();
    let (timed_out, caput_state) = mpsc::channel();
    let server = std::thread::spawn(move || serve(udp, caput_state));

    let mut caput = own_process::command(env!("CARGO_BIN_EXE_caput-rs"))
        .args(["-w", "2", option, "-a", "SENT:WHOLE", &ELEMENTS.to_string()])
        .args(std::iter::repeat_n("1", ELEMENTS))
        .env("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{port}"))
        .env("EPICS_CA_AUTO_ADDR_LIST", "NO")
        .env("EPICS_CA_SERVER_PORT", port)
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut told = String::new();
    let mut stderr = BufReader::new(caput.stderr.take().unwrap());
    stderr.read_line(&mut told).unwrap();
    assert_eq!(told.trim_end(), line);
    timed_out.send(()).unwrap();
    let ended = caput.wait().unwrap();
    drop(timed_out);

    let sent = server.join().unwrap();
    assert!(matches!(sent, Ok(PUT)), "{sent:?}");
    assert_eq!(ended.code(), Some(code));
}

#[test]
fn a_put_whose_readback_times_out_is_sent_whole() {
    let line = "Read operation timed out: PV data was not read.";
    a_put_is_sent_whole("-t", line, 0);
}

#[test]
fn a_put_whose_callback_times_out_is_sent_whole() {
    a_put_is_sent_whole("-tc", "Write callback operation timed out", 1);
}
