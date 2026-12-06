//! A one-shot operation on a missing PV waits on its channel's search and
//! leaves it, backoff and all, to the next operation, as pvxs keeps the
//! backoff on the channel in its search ring (`client.cpp:209-214`,
//! `:1141-1160`): a loop of puts searches no more often than a monitor.

// RTEMS-EXEC-MODEL-ALLOW(1): checked - this runs under
// EPICS_RS_BUILD_EXEC_BACKEND=thread, as on tokio.
#![cfg(test)]
#![cfg(feature = "client")]

use std::time::{Duration, Instant};

use epics_pva_rs::client_native::context::PvaClient;
use epics_pva_rs::client_native::ops_v2::MonitorEventMask;
use epics_pva_rs::config::Endpoint;

const MONITORED: &[u8] = b"BACKOFF:MONITORED";
const POLLED: &[u8] = b"BACKOFF:POLLED";
/// Long enough for the ring to back a search off past the 200 ms op timeout
/// the poller retries at: sends at 0, then about 1, 2 and 4 s.
const WINDOW: Duration = Duration::from_secs(5);

fn free_port() -> u16 {
    std::net::UdpSocket::bind("127.0.0.1:0")
        .and_then(|s| s.local_addr())
        .expect("a free UDP port")
        .port()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_polling_loop_on_a_missing_pv_backs_off_like_a_monitor() {
    // Stands where a server would, so it sees every SEARCH and answers none.
    let sniffer = std::net::UdpSocket::bind("127.0.0.1:0").expect("bind the sniffer");
    sniffer
        // not-a-wait: the poll interval of the counting loop, which WINDOW bounds
        .set_read_timeout(Some(Duration::from_millis(50)))
        .expect("read timeout");
    let port = sniffer.local_addr().expect("sniffer addr").port();
    let client = PvaClient::builder()
        .addr_list(vec![Endpoint::parse("127.0.0.1", port).expect("endpoint")])
        .auto_addr_list(false)
        .broadcast_port(free_port())
        // not-a-wait: the op timeout the put loop retries at, under test
        .timeout(Duration::from_millis(200))
        .build();

    let counted = tokio::task::spawn_blocking(move || {
        let names = |d: &[u8], name: &[u8]| d.windows(name.len()).filter(|w| *w == name).count();
        let (mut monitored, mut polled) = (0, 0);
        let mut buf = vec![0u8; 64 * 1024];
        let end = epics_libcom_rs::runtime::time::deadline_from_now(WINDOW);
        while Instant::now() < end {
            if let Ok(n) = sniffer.recv(&mut buf) {
                monitored += names(&buf[..n], MONITORED);
                polled += names(&buf[..n], POLLED);
            }
        }
        (monitored, polled)
    });
    let monitor = {
        let client = client.clone();
        let name = std::str::from_utf8(MONITORED).unwrap();
        tokio::spawn(async move {
            client
                .pvmonitor_events(name, None, MonitorEventMask::default(), |_| {})
                .await
        })
    };
    let poller = {
        let client = client.clone();
        let name = std::str::from_utf8(POLLED).unwrap();
        tokio::spawn(async move {
            loop {
                let _ = client.pvput(name, "1").await;
            }
        })
    };

    let (monitored, polled) = counted.await.expect("count the searches");
    monitor.abort();
    poller.abort();
    assert!(monitored >= 2, "the monitor searched {monitored} times");
    assert!(
        polled <= monitored + 1,
        "the put loop searched {polled} times to the monitor's {monitored}"
    );
}
