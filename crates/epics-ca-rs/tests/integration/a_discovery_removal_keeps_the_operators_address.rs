//! An address in `EPICS_CA_ADDR_LIST` is searched for the client's life,
//! also after a discovery backend that had found it too reports it gone.

#![cfg(all(feature = "client", tokio_backend))]

use std::net::{Ipv4Addr, SocketAddr};
use std::sync::Mutex;

use epics_base_rs::runtime::sync::mpsc::{UnboundedReceiver, unbounded_channel};
use epics_ca_rs::client::{CaClient, CaClientConfig};
use epics_ca_rs::discovery::{Backend, DiscoveryEvent};
use tokio::net::UdpSocket;

use fact_budget::FACT_BUDGET;

const PV: &str = "NOBODY:SERVES:THIS";

struct Registry {
    scan: Vec<SocketAddr>,
    live: Mutex<Option<UnboundedReceiver<DiscoveryEvent>>>,
}

#[async_trait::async_trait]
impl Backend for Registry {
    async fn discover(&self) -> Vec<SocketAddr> {
        self.scan.clone()
    }

    fn subscribe(&self) -> Option<UnboundedReceiver<DiscoveryEvent>> {
        self.live.lock().unwrap().take()
    }
}

/// The next SEARCH `client` sends to `server`.
async fn searched(server: &UdpSocket, name: &str) {
    let search = async {
        let mut datagram = [0u8; 2048];
        loop {
            let n = server.recv(&mut datagram).await.unwrap();
            if datagram[..n].windows(PV.len()).any(|w| w == PV.as_bytes()) {
                return;
            }
        }
    };
    tokio::time::timeout(FACT_BUDGET, search)
        .await
        .unwrap_or_else(|_| panic!("no SEARCH reached {name}"));
}

#[epics_macros_rs::epics_test]
async fn a_discovery_removal_keeps_the_operators_address() {
    let Some([operator, repeater]) = named_port::rerun_holding_ports(
        [named_port::HeldPort::udp, named_port::HeldPort::udp],
        |[operator, repeater]| {
            vec![
                ("EPICS_CA_AUTO_ADDR_LIST", "NO".to_string()),
                ("EPICS_CA_ADDR_LIST", format!("127.0.0.1:{operator}")),
                ("EPICS_CA_REPEATER_PORT", repeater.to_string()),
            ]
        },
    ) else {
        return;
    };
    // Taken, so the client starts no repeater process.
    let _repeater = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, repeater))
        .await
        .unwrap();
    let named = UdpSocket::bind((Ipv4Addr::LOCALHOST, operator))
        .await
        .unwrap();
    let found = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).await.unwrap();

    let addr = named.local_addr().unwrap();
    let (events, live) = unbounded_channel();
    let registry = Registry {
        scan: vec![addr],
        live: Mutex::new(Some(live)),
    };
    let client = CaClient::new_with_config(CaClientConfig {
        extra_backends: vec![Box::new(registry)],
        ..CaClientConfig::default()
    })
    .await
    .unwrap();
    let _channel = client.create_channel(PV);
    searched(&named, "the operator's address").await;

    let instance = || "ioc".to_string();
    for event in [
        DiscoveryEvent::Added {
            instance: instance(),
            addr,
        },
        DiscoveryEvent::Removed {
            instance: instance(),
            addr,
        },
        DiscoveryEvent::Added {
            instance: instance(),
            addr: found.local_addr().unwrap(),
        },
    ] {
        events.send(event).unwrap();
    }
    // A SEARCH here is of a round that came after the removal.
    searched(&found, "the address discovered last").await;
    // macOS delivers on loopback after the send returned, in order.
    found.send_to(b"end", addr).await.unwrap();
    let mut earlier = [0u8; 2048];
    while named.recv(&mut earlier).await.unwrap() != b"end".len() {}
    searched(&named, "the operator's address after the removal").await;
}
