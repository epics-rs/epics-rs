//! A UDP server port has no time-out: its read of nothing is a success after
//! 1 ms, as C's. An `in` there ends by its own times, so its record is done
//! and the port is free for the others; C's looks for ever.

use std::net::UdpSocket;
use std::time::{Duration, Instant};

use asyn_rs::drivers::ip_server_port::DrvAsynIPServerPort;
use asyn_rs::manager::{PortManager, claim_port_driver};
use asyn_rs::registry::open_owner;
use epics_base_rs::runtime::task::test_block_on;
use epics_libcom_rs::runtime::exit;
use named_port::HeldPort;

use super::a_driver_callback_waits_for_no_record::{Ioc, ioc, wait_until};

const TIMEOUT: &str = "10";
const RECORDS: &str = r#"
record(longin, "A") { field(DTYP, "stream") field(INP, "@p.proto a UDP") field(FLNK, "AN") }
record(calc, "AN") { field(CALC, "VAL+1") }
record(longin, "B") { field(DTYP, "stream") field(INP, "@p.proto b UDP") field(FLNK, "BN") }
record(calc, "BN") { field(CALC, "VAL+1") }
"#;
const SHORT: Duration = Duration::from_millis(500);

struct Device {
    socket: UdpSocket,
    port: HeldPort,
}

impl Device {
    fn sends(&self, datagram: &str) {
        let to = ("127.0.0.1", self.port.port);
        self.socket.send_to(datagram.as_bytes(), to).unwrap();
    }
}

async fn with_device(a: &str, b: &str) -> (Ioc, Device) {
    let port = HeldPort::udp();
    let info = format!("127.0.0.1:{} UDP", port.port);
    let protocol = format!("a {{ {a} in \"%d\"; }} b {{ {b} in \"%d\"; }}");
    let ioc = ioc(&protocol, RECORDS, true, |_| {
        let driver = DrvAsynIPServerPort::new("UDP", &info).unwrap();
        PortManager::new()
            .register_port(claim_port_driver("UDP").unwrap(), driver, &open_owner())
            .unwrap();
    })
    .await;
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    (ioc, Device { socket, port })
}

fn with_udp(a: &str, b: &str, go: impl AsyncFnOnce(&Ioc, &Device)) {
    test_block_on(async {
        let (ioc, device) = with_device(a, b).await;
        go(&ioc, &device).await;
    });
}

fn waits(ioc: &Ioc, record: &str) {
    wait_until("its `in`", || ioc.report(record, "active command=in "));
}

#[test]
fn ends_by_its_reply_timeout() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp(
        "ReplyTimeout = 500;",
        "ReplyTimeout = 500;",
        async |ioc, _| {
            let begun = Instant::now();
            ioc.put("A", "PROC", "1");
            ioc.until("AN", "1").await;
            assert!(begun.elapsed() >= SHORT);
            assert_eq!(ioc.get("A.STAT"), TIMEOUT);
            ioc.put("B", "PROC", "1");
            ioc.until("BN", "1").await;
            assert_eq!(ioc.get("B.STAT"), TIMEOUT);
        },
    );
}

#[test]
fn takes_a_datagram_in_its_time() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp(
        "ReplyTimeout = 100000; ReadTimeout = 0;",
        "",
        async |ioc, device| {
            ioc.put("A", "PROC", "1");
            waits(ioc, "A");
            device.sends("7");
            ioc.until("AN", "1").await;
            assert_eq!((ioc.get("A"), ioc.get("A.SEVR")), ("7".into(), "0".into()));
        },
    );
}

/// Without any time it still takes what is there.
#[test]
fn takes_a_datagram_that_came_before_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp("ReplyTimeout = 0;", "", async |ioc, device| {
        ioc.put("A", "PROC", "1");
        ioc.until("AN", "1").await;
        assert_eq!(ioc.get("A.STAT"), TIMEOUT);
        device.sends("7");
        let mut runs = 1;
        while ioc.get("A.SEVR") != "0" {
            assert_eq!(ioc.get("A"), "0");
            ioc.put("A", "PROC", "1");
            runs += 1;
            ioc.until("AN", &runs.to_string()).await;
        }
        assert_eq!(ioc.get("A"), "7");
    });
}

#[test]
fn processed_twice() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp("ReplyTimeout = 500;", "", async |ioc, _| {
        ioc.put("A", "PROC", "1");
        ioc.put("A", "PROC", "1");
        ioc.until("AN", "2").await;
        assert_eq!(ioc.get("A.STAT"), TIMEOUT);
    });
}

#[test]
fn scanned_faster_than_its_datagrams_come() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp(
        "ReplyTimeout = 150;",
        "ReplyTimeout = 1000; LockTimeout = 100000;",
        async |ioc, device| {
            ioc.put("A", "SCAN", ".1 second");
            let cycles = |ioc: &Ioc| ioc.get("AN").parse::<u32>().unwrap();
            wait_until("cycles", || cycles(ioc) >= 3);
            ioc.put("B", "PROC", "1");
            ioc.until("BN", "1").await;
            assert_eq!(ioc.get("B.STAT"), TIMEOUT);
            device.sends("7");
            ioc.until("A", "7").await;
            ioc.until("A.STAT", TIMEOUT).await;
            assert_eq!(ioc.get("A"), "7");
        },
    );
}

/// It has its input by callback and no end between two datagrams.
#[test]
fn an_io_intr_record_only_listens() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_udp(
        "ReplyTimeout = 20; PollPeriod = 20;",
        "ReplyTimeout = 500;",
        async |ioc, device| {
            ioc.put("A", "SCAN", "I/O Intr");
            waits(ioc, "A");
            device.sends("1");
            ioc.until("A", "1").await;
            for cycles in ["1", "2"] {
                ioc.put("B", "PROC", "1");
                ioc.until("BN", cycles).await;
            }
            assert_eq!((ioc.get("AN"), ioc.get("A.SEVR")), ("1".into(), "0".into()));
            device.sends("2");
            ioc.until("A", "2").await;
        },
    );
}

#[test]
fn an_exit_does_not_wait_for_its_end() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let _ioc = test_block_on(async {
        let (ioc, device) = with_device("ReplyTimeout = 100000;", "").await;
        ioc.put("A", "PROC", "1");
        waits(&ioc, "A");
        (ioc, device)
    });
    let begun = Instant::now();
    exit::call_at_exits();
    assert!(begun.elapsed() < exit::CALL_LIMIT / 2);
}
