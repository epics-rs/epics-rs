//! A port in a driver call that does not return is named and left when the
//! IOC ends; the ports after it get their time all the same.

use std::sync::{Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamType;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::exit::{self, CALL_LIMIT};

/// Its write returns `takes` after `returns` says so, its shutdown takes
/// `closes_for` and says goodbye over the port below, if it has one.
struct Slow {
    base: PortDriverBase,
    returns: Mutex<mpsc::Receiver<()>>,
    takes: Duration,
    closes_for: Duration,
    called: mpsc::Sender<()>,
    below: Option<PortHandle>,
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
        let _ = self.returns.get_mut().unwrap().recv();
        // not-a-wait: the driver's own time
        thread::sleep(self.takes);
        Ok(())
    }

    fn shutdown(&mut self) -> AsynResult<()> {
        // absence-window: the end must not come in it
        thread::sleep(self.closes_for);
        let goodbye = (self.below.as_ref()).map(|below| below.write_int32_blocking(0, 0, 1));
        println!("{} is down", self.base.port_name);
        if let Some(goodbye) = goodbye {
            println!("goodbye: {goodbye:?}");
        }
        Ok(())
    }
}

struct Port {
    handle: PortHandle,
    /// What its driver says when a write has begun.
    called: mpsc::Receiver<()>,
    /// What lets a write return.
    returns: mpsc::Sender<()>,
}

const SOON: Duration = Duration::from_millis(500);

fn port(name: &str, takes: Duration, closes_for: Duration) -> Port {
    port_over(None, name, takes, closes_for)
}

fn port_over(below: Option<&Port>, name: &str, takes: Duration, closes_for: Duration) -> Port {
    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let mask = InterfaceMask::INT32;
    let mut base = PortDriverBase::new(name, 1, flags, mask, mask);
    base.create_param("VAL", ParamType::Int32).unwrap();
    let (called, calls) = mpsc::channel();
    let (returns, may_return) = mpsc::channel();
    let driver = Slow {
        base,
        returns: Mutex::new(may_return),
        takes,
        closes_for,
        called,
        below: below.map(|below| below.handle.clone()),
    };
    let (port, _) = create_port_runtime_unclaimed(driver, RuntimeConfig::default()).unwrap();
    Port {
        handle: port.port_handle().clone(),
        called: calls,
        returns,
    }
}

/// `port` in its write by the time this returns.
fn write(port: &Port) {
    let handle = port.handle.clone();
    thread::spawn(move || handle.write_int32_blocking(0, 0, 1));
    port.called.recv().unwrap();
}

/// `port` lets its write return just before it is asked to end.
fn returns_at_the_exit(port: &Port) {
    let returns = port.returns.clone();
    exit::at_exit("just before", move || returns.send(()).unwrap());
}

/// After STUCK come LATE, whose call returns only then, CLOSES, whose own
/// shutdown is long, and IDLE.
#[test]
fn each_port_after_it_has_its_time() {
    let closes_for = CALL_LIMIT + Duration::from_secs(2);
    if own_process::is_child() {
        let _idle = port("IDLE", SOON, Duration::ZERO);
        let _closes = port("CLOSES", SOON, closes_for);
        let late = port("LATE", SOON, Duration::ZERO);
        returns_at_the_exit(&late);
        let stuck = port("STUCK", SOON, Duration::ZERO);
        write(&stuck);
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
    let mut waited: Vec<_> = (stderr.lines())
        .filter(|l| l.contains("waiting for port") && !left.contains(l))
        .map(|l| l.split("; ").next().unwrap())
        .collect();
    waited.dedup();
    // Of the eight seconds, those CLOSES closes for are not taken.
    let for_all = |line: &str| -> Option<u64> {
        let left = line.strip_prefix("exit: waiting for port 'STUCK' and all other calls, ")?;
        left.strip_suffix(" s at most")?.parse().ok()
    };
    assert!(
        matches!(waited[..], [before, closes, after]
            if closes == "exit: still waiting for port 'CLOSES' to close"
                && for_all(before) <= Some(8)
                && for_all(after).is_some_and(|after| Some(after) < for_all(before))),
        "{stderr}"
    );
    assert!(took >= closes_for, "{took:?}");
}

/// `docker stop` kills after ten seconds.
#[test]
fn eight_that_are_stuck_are_left_before_ten_seconds() {
    if own_process::is_child() {
        let ports: Vec<_> = (1..=8)
            .map(|nr| port(&format!("STUCK{nr}"), SOON, Duration::ZERO))
            .collect();
        ports.iter().for_each(write);
        let begun = Instant::now();
        exit::call_at_exits();
        let took = begun.elapsed();
        assert!(took < Duration::from_secs(10), "{took:?}");
        return;
    }
    let output = own_process::Child::of_this_test().output();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.success(), "{stderr}");
    let left = stderr.lines().filter(|l| l.contains("not waiting"));
    let ports = (1..=8).rev();
    let named = ports.map(|nr| format!("exit: port 'STUCK{nr}' has not ended, not waiting for it"));
    assert_eq!(left.collect::<Vec<_>>(), named.collect::<Vec<_>>());
}

/// WORKS, made over BELOW and before `slow` others, so asked to end after them
/// and before BELOW, has said its goodbye once the process has ended. Its write
/// takes `works_for`.
fn the_goodbye_arrives(idle: usize, works_for: Duration, slow: usize, takes: Option<Duration>) {
    if own_process::is_child() {
        let _idle: Vec<_> = (0..idle)
            .map(|nr| port(&format!("IDLE{nr}"), Duration::ZERO, Duration::ZERO))
            .collect();
        let below = port("BELOW", Duration::ZERO, Duration::ZERO);
        below.returns.send(()).unwrap();
        let works = port_over(Some(&below), "WORKS", works_for, Duration::ZERO);
        returns_at_the_exit(&works);
        write(&works);
        let ports: Vec<_> = (0..slow)
            .map(|nr| {
                let port = port(
                    &format!("SLOW{nr}"),
                    takes.unwrap_or_default(),
                    Duration::ZERO,
                );
                if takes.is_some() {
                    returns_at_the_exit(&port);
                }
                write(&port);
                port
            })
            .collect();
        let begun = Instant::now();
        exit::call_at_exits();
        let took = begun.elapsed();
        assert!(took < Duration::from_secs(10), "{took:?}");
        drop(ports);
        return;
    }
    let output = own_process::Child::of_this_test().output();
    let [stdout, stderr] =
        [output.stdout, output.stderr].map(|out| String::from_utf8_lossy(&out).into_owned());
    assert!(output.status.success(), "{stdout}{stderr}");
    let said: Vec<_> = (stdout.lines())
        .filter(|l| {
            ["goodbye", "WORKS", "BELOW"]
                .iter()
                .any(|s| l.starts_with(s))
        })
        .collect();
    assert_eq!(
        said,
        ["WORKS is down", "goodbye: Ok(())", "BELOW is down"],
        "{stdout}{stderr}"
    );
}

#[test]
fn a_port_that_works_ends_after_three_that_are_stuck() {
    the_goodbye_arrives(0, Duration::from_millis(100), 3, None);
}

/// No call is stuck, but together they take longer than the exit waits.
#[test]
fn a_port_that_works_ends_after_six_that_are_slow() {
    the_goodbye_arrives(
        0,
        Duration::from_millis(100),
        6,
        Some(Duration::from_secs(3)),
    );
}

#[test]
fn a_port_that_works_ends_after_forty_that_are_stuck() {
    the_goodbye_arrives(0, Duration::from_millis(20), 40, None);
}

/// None is stuck: how many are to end after it does not cut its call.
#[test]
fn a_slow_call_of_one_port_of_many_ends_before_the_port_below() {
    the_goodbye_arrives(40, Duration::from_secs(1), 0, None);
}
