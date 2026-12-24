//! A port in a driver call that does not return is named and left when the
//! IOC ends; the ports after it get their time all the same.

use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamType;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::exit::{self, CALL_LIMIT};

/// Its write takes `takes`, its shutdown `closes_for`.
struct Slow {
    base: PortDriverBase,
    takes: Duration,
    closes_for: Duration,
    called: mpsc::Sender<()>,
}

impl PortDriver for Slow {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn write_int32(&mut self, _: &mut AsynUser, _: i32) -> AsynResult<()> {
        let _ = self.called.send(());
        // not-a-wait: the driver's own time
        thread::sleep(self.takes);
        Ok(())
    }

    fn shutdown(&mut self) -> AsynResult<()> {
        // absence-window: the end must not come in it
        thread::sleep(self.closes_for);
        println!("{} is down", self.base.port_name);
        Ok(())
    }
}

/// The port, and what its driver says when a write has begun.
fn port(name: &str, takes: Duration, closes_for: Duration) -> (PortHandle, mpsc::Receiver<()>) {
    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let mask = InterfaceMask::INT32;
    let mut base = PortDriverBase::new(name, 1, flags, mask, mask);
    base.create_param("VAL", ParamType::Int32).unwrap();
    let (called, calls) = mpsc::channel();
    let driver = Slow {
        base,
        takes,
        closes_for,
        called,
    };
    let (port, _) = create_port_runtime_unclaimed(driver, RuntimeConfig::default()).unwrap();
    (port.port_handle().clone(), calls)
}

/// `port` in its write by the time this returns.
fn write((port, calls): &(PortHandle, mpsc::Receiver<()>)) {
    let port = port.clone();
    thread::spawn(move || port.write_int32_blocking(0, 0, 1));
    calls.recv().unwrap();
}

/// They end last made first: STUCK takes the ten seconds of the calls that
/// ran before, then come LATE, in a call begun since, CLOSES, whose own
/// shutdown is long, and IDLE.
#[test]
fn each_port_after_it_has_its_own_time() {
    const NONE: Duration = Duration::ZERO;
    let late_ends = CALL_LIMIT + Duration::from_secs(4);
    let closes_for = CALL_LIMIT + Duration::from_secs(2);
    if own_process::is_child() {
        let _idle = port("IDLE", NONE, NONE);
        let _closes = port("CLOSES", NONE, closes_for);
        let late = port("LATE", late_ends, NONE);
        let stuck = port("STUCK", Duration::MAX, NONE);
        write(&stuck);
        exit::begin();
        write(&late);
        exit::call_at_exits();
        println!("over");
        return;
    }
    let begun = Instant::now();
    let output = own_process::Child::of_this_test().output();
    let took = begun.elapsed();
    let [stdout, stderr] =
        [output.stdout, output.stderr].map(|out| String::from_utf8_lossy(&out).into_owned());
    let down: Vec<_> = (stdout.lines())
        .filter(|l| l.ends_with(" is down") || *l == "over")
        .collect();
    assert_eq!(
        down,
        ["LATE is down", "CLOSES is down", "IDLE is down", "over"],
        "{stdout}{stderr}"
    );
    let left: Vec<_> = (stderr.lines())
        .filter(|l| l.contains("not waiting"))
        .collect();
    assert_eq!(
        left,
        ["exit: port 'STUCK' has not ended, not waiting for it"],
        "{stderr}"
    );
    let waited: Vec<_> = (stderr.lines())
        .filter(|l| l.contains("waiting for port") && !left.contains(l))
        .map(|l| l.split("; ").next().unwrap())
        .collect();
    assert_eq!(
        waited,
        [
            "exit: waiting for port 'STUCK', 9 s at most, \
             then 10 s at most for each of 3 exit callbacks",
            "exit: waiting for port 'LATE', 9 s at most, \
             then 10 s at most for each of 2 exit callbacks",
            "exit: still waiting for port 'CLOSES' to close",
            "exit: still waiting for port 'CLOSES' to close",
        ],
        "{stderr}"
    );
    assert!(took >= late_ends + closes_for, "{took:?}");
}
