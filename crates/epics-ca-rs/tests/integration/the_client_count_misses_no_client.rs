//! **`CaServer::stats` counts each client while it is served.**
//!
//! The counts were read off the `connection_events` broadcast, which drops the
//! oldest events of a burst: a client that opened more channels at once than
//! the broadcast holds ended the counting for good.

#![cfg(tokio_backend)]

use std::net::Ipv4Addr;
use std::pin::pin;
use std::sync::{Arc, Mutex};
use std::task::{Context, Wake, Waker};

use epics_base_rs::types::EpicsValue;
use epics_ca_rs::protocol::{CA_MINOR_VERSION, CA_PROTO_CREATE_CHAN, CA_PROTO_VERSION, CaHeader};
use epics_ca_rs::server::{CaServer, ServerConnectionEvent, ServerStats};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

/// A client the server has greeted, so one it is serving.
async fn greeted(port: u16) -> TcpStream {
    let mut c = TcpStream::connect((Ipv4Addr::LOCALHOST, port))
        .await
        .expect("connect");
    let mut greeting = [0; 16];
    c.read_exact(&mut greeting).await.expect("the greeting");
    c
}

async fn all_gone(stats: &ServerStats) {
    tokio::time::timeout(fact_budget::FACT_BUDGET, async {
        while stats.active_clients() != 0 {
            tokio::task::yield_now().await;
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{} clients still counted", stats.active_clients()));
}

#[test]
fn a_burst_of_channels_and_an_abort_miss_no_client() {
    const CHANNELS: u32 = 200;
    if own_process::rerun_on_loopback() {
        return;
    }
    // One thread, so nothing else runs while the circuit serves the burst.
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .expect("build runtime");
    rt.block_on(async {
        let server = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .pv("COUNTED:PV", EpicsValue::Double(1.0))
            .build()
            .await
            .expect("build CA server");
        let (port, stats) = (server.tcp_port(), server.stats());
        let run = tokio::spawn(async move { server.run().await });

        let mut first = greeted(port).await;
        let mut version = CaHeader::new(CA_PROTO_VERSION);
        version.count = CA_MINOR_VERSION;
        let mut burst = version.to_bytes().to_vec();
        for cid in 1..=CHANNELS {
            burst.extend(raw_ca::create_chan_frame(cid, "COUNTED:PV"));
        }
        first.write_all(&burst).await.expect("write the burst");
        let mut created = 0;
        while created < CHANNELS {
            let mut hdr = [0; 16];
            first.read_exact(&mut hdr).await.expect("a reply");
            let hdr = CaHeader::from_bytes(&hdr).expect("a header");
            assert_eq!(hdr.postsize, 0, "no reply to a CREATE_CHAN has a body");
            created += u32::from(hdr.cmmd == CA_PROTO_CREATE_CHAN);
        }

        let second = greeted(port).await;
        assert_eq!(stats.active_clients(), 2);
        drop((first, second));
        all_gone(&stats).await;

        let _served = greeted(port).await;
        assert_eq!(stats.active_clients(), 1);
        run.abort();
        all_gone(&stats).await;
    });
}

/// Reads the client count the moment it is woken.
struct CountWhenWoken {
    stats: Arc<ServerStats>,
    seen: Mutex<Option<u64>>,
}

impl Wake for CountWhenWoken {
    fn wake(self: Arc<Self>) {
        *self.seen.lock().unwrap() = Some(self.stats.active_clients());
    }
}

/// A subscriber of the connection events reads the counts with the event's
/// client already in or out of them.
#[test]
fn a_connection_event_finds_the_count_that_goes_with_it() {
    if own_process::rerun_on_loopback() {
        return;
    }
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .expect("build runtime");
    rt.block_on(async {
        let mut server = CaServer::builder()
            .port(0)
            .tcp_port(0)
            .build()
            .await
            .expect("build CA server");
        let (port, stats) = (server.tcp_port(), server.stats());
        let mut events = server.connection_events();
        let _run = tokio::spawn(async move { server.run().await });

        let mut client = None;
        for counted in [1, 0] {
            let count = Arc::new(CountWhenWoken {
                stats: stats.clone(),
                seen: Mutex::default(),
            });
            let waker = Waker::from(count.clone());
            let mut next = pin!(events.recv());
            assert!(
                next.as_mut()
                    .poll(&mut Context::from_waker(&waker))
                    .is_pending()
            );
            client = match client.take() {
                None => Some(greeted(port).await),
                Some(_leaves) => None,
            };
            let deadline =
                epics_base_rs::runtime::time::deadline_from_now(fact_budget::FACT_BUDGET);
            let seen = loop {
                if let Some(seen) = *count.seen.lock().unwrap() {
                    break seen;
                }
                assert!(std::time::Instant::now() < deadline, "no event");
                tokio::task::yield_now().await;
            };
            assert_eq!(seen, counted);
            let event = next.await.expect("the event");
            let connected = matches!(event, ServerConnectionEvent::Connected(_));
            assert_eq!(connected, counted == 1, "{event:?}");
        }
    });
}
