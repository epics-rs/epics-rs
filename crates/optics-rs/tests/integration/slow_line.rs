//! A line between a CA client and a server on this host, on which what the
//! server says takes [`LAG`] to arrive.

use epics_ca_rs::protocol::{CA_PROTO_SEARCH, CaHeader};
use std::net::Ipv4Addr;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream, UdpSocket};
use tokio::task::JoinSet;
use tokio::time::{Instant, sleep_until};

/// More than any pass of a program takes.
const LAG: Duration = Duration::from_millis(200);
const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;

pub struct SlowLine {
    ends: JoinSet<()>,
}

/// The line's port, on which the client searches, and the server's.
pub fn rerun() -> Option<[u16; 2]> {
    let port = named_port::HeldPort::tcp_and_udp;
    named_port::rerun_holding_ports([port, port], |[line, _]| own_process::ca_search([line]))
}

impl SlowLine {
    pub async fn lay([line, server]: [u16; 2]) -> Self {
        let mut ends = JoinSet::new();
        let near = UdpSocket::bind((HOST, line)).await.unwrap();
        ends.spawn(searches(near, line, server));
        let listener = TcpListener::bind((HOST, line)).await.unwrap();
        ends.spawn(async move {
            let mut circuits = JoinSet::new();
            loop {
                let (near, _) = listener.accept().await.unwrap();
                circuits.spawn(circuit(near, server));
            }
        });
        Self { ends }
    }

    pub async fn cut(mut self) {
        self.ends.shutdown().await;
    }
}

/// Passes on the searches of one client, and the replies as this line's.
async fn searches(near: UdpSocket, line: u16, server: u16) {
    let far = UdpSocket::bind((HOST, 0)).await.unwrap();
    far.connect((HOST, server)).await.unwrap();
    let (mut asked, mut said) = ([0; 0x10000], [0; 0x10000]);
    let mut client = None;
    loop {
        tokio::select! {
            got = near.recv_from(&mut asked) => {
                let (n, from) = got.unwrap();
                client = Some(from);
                let _ = far.send(&asked[..n]).await;
            }
            got = far.recv(&mut said) => {
                let (Ok(n), Some(client)) = (got, client) else {
                    continue;
                };
                let mut at = 0;
                while at + CaHeader::SIZE <= n {
                    let mut header = CaHeader::from_bytes(&said[at..n]).unwrap();
                    if header.cmmd == CA_PROTO_SEARCH {
                        header.data_type = line;
                        said[at..at + CaHeader::SIZE].copy_from_slice(&header.to_bytes());
                    }
                    at += CaHeader::SIZE + usize::from(header.postsize);
                }
                near.send_to(&said[..n], client).await.unwrap();
            }
        }
    }
}

async fn circuit(near: TcpStream, server: u16) {
    let Ok(far) = TcpStream::connect((HOST, server)).await else {
        return;
    };
    let (mut from_client, mut to_client) = near.into_split();
    let (mut from_server, mut to_server) = far.into_split();
    let (late, mut due) = tokio::sync::mpsc::unbounded_channel();
    let hear = async {
        let mut said = vec![0; 0x10000];
        while let Ok(n @ 1..) = from_server.read(&mut said).await {
            let _ = late.send((Instant::now() + LAG, said[..n].to_vec()));
        }
    };
    let tell = async {
        while let Some((at, said)) = due.recv().await {
            sleep_until(at).await;
            if to_client.write_all(&said).await.is_err() {
                break;
            }
        }
    };
    tokio::select! {
        _ = tokio::io::copy(&mut from_client, &mut to_server) => {}
        _ = hear => {}
        _ = tell => {}
    }
}
