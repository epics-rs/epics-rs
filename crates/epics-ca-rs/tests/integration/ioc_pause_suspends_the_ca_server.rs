//! `iocPause` suspends the CA server as C's `rsrv_pause` does and `iocRun`
//! resumes it (`caservertask.c:766-780`): a search goes unanswered, a circuit
//! ends with its next request answered, and a new client waits.
#![cfg(target_os = "linux")]

use std::net::{Ipv4Addr, SocketAddr, TcpStream, UdpSocket};
use std::sync::Arc;
use std::time::Duration;

use epics_base_rs::runtime::time::deadline_from_now;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::ioc_app::{InitHookState, init_hook_announce};
use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{
    CA_MINOR_VERSION, CA_PROTO_ECHO, CA_PROTO_SEARCH, CA_PROTO_VERSION, CaHeader, pad_string,
};
use epics_ca_rs::server::blocking_serving::BlockingCaServing;
use epics_ca_rs::server::stats::ServerStats;
use fact_budget::FACT_BUDGET;
use named_port::port_holders::{PortHolder, tcp_listeners, udp_holders};
use raw_ca::{Circuit, connect_and_handshake, create_channel};

const PV: &str = "PAUSE:PV";

/// A server under test, and how its IOC is paused and run.
trait Ioc {
    fn pause(&mut self);
    fn run(&mut self);
}

fn search(cid: u32) -> Vec<u8> {
    let name = pad_string(PV);
    let mut h = CaHeader::new(CA_PROTO_SEARCH);
    h.data_type = 5;
    h.cid = cid;
    h.available = cid;
    h.set_payload_size(name.len(), CA_MINOR_VERSION as u32, CA_MINOR_VERSION)
        .unwrap();
    let mut version = CaHeader::new(CA_PROTO_VERSION);
    version.count = CA_MINOR_VERSION;
    [version.to_bytes().to_vec(), h.to_bytes().to_vec(), name].concat()
}

/// The search ids answered until `last` is.
fn answered(client: &UdpSocket, last: u32) -> Vec<u32> {
    let mut buf = [0u8; 1024];
    let mut ids = Vec::new();
    while !ids.contains(&last) {
        let n = client.recv(&mut buf).expect("a search reply");
        let mut reply = &buf[..n];
        while !reply.is_empty() {
            let h = CaHeader::from_bytes(reply).unwrap();
            if h.cmmd == CA_PROTO_SEARCH {
                ids.push(h.available);
            }
            reply = &reply[CaHeader::SIZE + usize::from(h.postsize)..];
        }
    }
    ids
}

/// Wait until the server has taken what is queued on the sockets `on` lists
/// for `port`: every one, since Linux picks which of the two that a loopback
/// interface binds for UDP gets a client's datagrams.
fn until_taken(on: fn(u16) -> std::io::Result<Vec<PortHolder>>, port: u16) {
    let deadline = deadline_from_now(FACT_BUDGET);
    loop {
        let mut sockets = on(port).expect("sock_diag dump of the port");
        // The number may be another process's at another address.
        let served = SocketAddr::from((Ipv4Addr::LOCALHOST, port));
        sockets.retain(|socket| socket.local == served);
        assert!(!sockets.is_empty(), "nothing serves port {port}");
        if sockets.iter().all(|socket| socket.queued == 0) {
            return;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "port {port} is not served: {sockets:?}"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

fn pause_suspends(ioc: &mut dyn Ioc, tcp: u16, udp: u16) {
    let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, tcp));
    let client = UdpSocket::bind("127.0.0.1:0").unwrap();
    client.connect((Ipv4Addr::LOCALHOST, udp)).unwrap();
    client.set_read_timeout(Some(FACT_BUDGET)).unwrap();

    client.send(&search(1)).unwrap();
    assert_eq!(answered(&client, 1), [1]);
    let mut circuit = connect_and_handshake(addr);
    create_channel(&mut circuit, 1, PV);

    ioc.pause();
    client.send(&search(2)).unwrap();
    // The server looks for the pause after it took a datagram. With this one
    // taken too, it has looked for 2; this one may be answered after the pause.
    client.send(&search(3)).unwrap();
    until_taken(udp_holders, udp);
    circuit.send(&CaHeader::new(CA_PROTO_ECHO).to_bytes());
    circuit.expect(CA_PROTO_ECHO, "the request read while pausing");
    circuit.expect_closed("a circuit past its request on a paused IOC");
    let waiting = TcpStream::connect(addr).expect("the port still listens");

    ioc.run();
    client.send(&search(4)).unwrap();
    let answered = answered(&client, 4);
    assert!(
        !answered.contains(&2),
        "a search of the pause was answered: {answered:?}"
    );
    Circuit::new(waiting).expect(CA_PROTO_VERSION, "the greeting of the client that waited");
    let mut circuit = connect_and_handshake(addr);
    create_channel(&mut circuit, 1, PV);
}

struct Hooks;

impl Ioc for Hooks {
    fn pause(&mut self) {
        init_hook_announce(InitHookState::AfterCaServerPaused);
    }
    fn run(&mut self) {
        init_hook_announce(InitHookState::AfterCaServerRunning);
    }
}

#[test]
fn a_paused_blocking_server() {
    if own_process::rerun_on_loopback() {
        return;
    }
    epics_ca_rs::server::iocsh::register_ca_db_server();
    let db = Arc::new(PvDatabase::new());
    epics_base_rs::runtime::task::block_on_sync(db.add_pv(PV, EpicsValue::Double(1.0)))
        .unwrap()
        .unwrap();
    let serving = BlockingCaServing::start(0, 0, db, Arc::new(ServerStats::default()))
        .expect("bind an ephemeral server");
    pause_suspends(&mut Hooks, serving.tcp_port(), serving.udp_port());
    serving.shutdown();
    serving.join().expect("every serving thread ends");
}

/// A pause does not hold back the end of a server.
#[test]
fn a_paused_blocking_server_stops() {
    if own_process::rerun_on_loopback() {
        return;
    }
    epics_ca_rs::server::iocsh::register_ca_db_server();
    let serving = BlockingCaServing::start(
        0,
        0,
        Arc::new(PvDatabase::new()),
        Arc::new(ServerStats::default()),
    )
    .expect("bind an ephemeral server");
    Hooks.pause();
    let _waiting = TcpStream::connect((Ipv4Addr::LOCALHOST, serving.tcp_port()))
        .expect("the port still listens");
    until_taken(tcp_listeners, serving.tcp_port());
    serving.shutdown();
    serving.join().expect("every serving thread ends");
}

#[cfg(tokio_backend)]
mod softioc {
    use super::*;
    use std::io::{BufRead, BufReader, PipeReader, Write};
    use std::process::{Child, ChildStdin, Command, Stdio};

    struct Softioc {
        child: Child,
        stdin: ChildStdin,
        console: std::io::Lines<BufReader<PipeReader>>,
    }

    impl Softioc {
        fn start(mut command: Command) -> Self {
            let (out, writer) = std::io::pipe().unwrap();
            let mut child = command
                .stdin(Stdio::piped())
                .stdout(writer.try_clone().unwrap())
                .stderr(writer)
                .spawn()
                .expect("spawn softioc-rs");
            // Its writers would keep the pipe open past the child's end.
            drop(command);
            let mut ioc = Self {
                stdin: child.stdin.take().unwrap(),
                child,
                console: BufReader::new(out).lines(),
            };
            ioc.until("iocRun: All initialization complete");
            ioc
        }

        fn until(&mut self, said: &str) {
            assert!(
                self.console
                    .by_ref()
                    .map_while(Result::ok)
                    .any(|line| line.contains(said)),
                "softioc-rs ended before {said:?}"
            );
        }
    }

    impl Ioc for Softioc {
        fn pause(&mut self) {
            writeln!(self.stdin, "iocPause").unwrap();
            self.until("iocPause: IOC suspended");
        }
        fn run(&mut self) {
            writeln!(self.stdin, "iocRun").unwrap();
            self.until("iocRun: IOC restarted");
        }
    }

    impl Drop for Softioc {
        fn drop(&mut self) {
            let _ = self.child.kill();
            let _ = self.child.wait();
        }
    }

    #[test]
    fn a_paused_softioc() {
        let Some([port]) = named_port::rerun_holding_ports(
            [named_port::HeldPort::tcp_and_udp],
            own_process::ca_search,
        ) else {
            return;
        };
        let mut db = tempfile::NamedTempFile::new().unwrap();
        writeln!(db, "record(ai, \"{PV}\") {{}}").unwrap();
        let mut command = own_process::command(env!("CARGO_BIN_EXE_softioc-rs"));
        command
            .envs(own_process::ca_search([port]))
            .arg("-d")
            .arg(db.path());
        let mut ioc = Softioc::start(command);
        pause_suspends(&mut ioc, port, port);
    }
}
