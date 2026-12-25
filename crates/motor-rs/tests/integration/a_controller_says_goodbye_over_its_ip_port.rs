//! A controller whose driver ends its session over the IP port it was made
//! on: the end of the IOC stops the controller first, so the goodbye arrives,
//! behind a port in a call that does not return too.

use std::io::Read;
use std::net::TcpListener;
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use asyn_rs::drivers::ip_port::DrvAsynIPPort;
use asyn_rs::error::AsynResult;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::param::ParamType;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::registry::{claim_port, open_owner};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime};
use asyn_rs::sync_io::SyncIOHandle;
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::exit::call_at_exits;
use fact_budget::FACT_BUDGET;
use motor_rs::controller_port::ControllerParams;
use motor_rs::devices::register_controller_port;

const HELLO: &[u8] = b"HELLO\r";
const GOODBYE: &[u8] = b"BYE\r";

struct Session {
    port: SyncIOHandle,
    /// How long its end takes before the goodbye.
    ends_in: Duration,
}

impl Session {
    fn say(&self, what: &[u8]) {
        assert_eq!(self.port.write_octet(0, what).unwrap(), what.len());
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        // not-a-wait: the driver's own time
        thread::sleep(self.ends_in);
        self.say(GOODBYE);
    }
}

impl ControllerParams for Session {
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
    const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;
}

/// Its write says that it has begun and does not return.
struct Hangs {
    base: PortDriverBase,
    called: mpsc::Sender<()>,
}

impl PortDriver for Hangs {
    fn base(&self) -> &PortDriverBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.base
    }

    fn write_int32(&mut self, _: &mut AsynUser, _: i32) -> AsynResult<()> {
        self.called.send(()).unwrap();
        loop {
            thread::park();
        }
    }
}

/// A port in a call that does not return by the time this returns.
fn a_stuck_port() {
    let flags = PortFlags {
        can_block: true,
        ..PortFlags::default()
    };
    let mask = InterfaceMask::INT32;
    let mut base = PortDriverBase::new("STUCK", 1, flags, mask, mask);
    base.create_param("VAL", ParamType::Int32).unwrap();
    let (called, calls) = mpsc::channel();
    let claim = claim_port("STUCK").unwrap();
    let driver = Hangs { base, called };
    let (port, _) = create_port_runtime(&claim, driver, RuntimeConfig::default()).unwrap();
    let handle = port.port_handle().clone();
    thread::spawn(move || handle.write_int32_blocking(0, 0, 1));
    calls.recv().unwrap();
}

#[test]
fn the_goodbye_arrives_when_the_ioc_ends() {
    the_goodbye_arrives(Duration::ZERO, || {});
}

#[test]
fn the_goodbye_arrives_after_a_stuck_port() {
    the_goodbye_arrives(Duration::ZERO, a_stuck_port);
}

#[test]
fn a_goodbye_that_takes_its_time_arrives_after_a_stuck_port() {
    the_goodbye_arrives(Duration::from_millis(20), a_stuck_port);
}

fn the_goodbye_arrives(ends_in: Duration, made_after_it: fn()) {
    if own_process::rerun_with_env::<&str>(&[]) {
        return;
    }
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap().to_string();
    let ip = claim_port("BYE:IP").unwrap();
    let driver = DrvAsynIPPort::new("BYE:IP", &address).unwrap();
    let (port, _) = create_port_runtime(&ip, driver, RuntimeConfig::default()).unwrap();
    ip.publish(port.port_handle().clone(), &open_owner())
        .unwrap();
    let limit = Duration::from_secs(5);
    let (session, connected) = SyncIOHandle::connect_port("BYE:IP", 0, limit, InterfaceType::Octet);
    connected.unwrap();
    let session = Session {
        port: session,
        ends_in,
    };
    session.say(HELLO);
    let (mut controller, _) = listener.accept().unwrap();
    controller.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    register_controller_port(&open_owner(), "BYE:MOTOR", 1, session).unwrap();
    made_after_it();

    call_at_exits();

    let mut heard = Vec::new();
    controller.read_to_end(&mut heard).unwrap();
    assert_eq!(heard, [HELLO, GOODBYE].concat());
}
