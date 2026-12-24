//! A controller whose driver ends its session over the IP port it was made
//! on: the end of the IOC stops the controller first, so the goodbye arrives.

use std::io::Read;
use std::net::TcpListener;
use std::time::Duration;

use asyn_rs::drivers::ip_port::DrvAsynIPPort;
use asyn_rs::interfaces::InterfaceType;
use asyn_rs::port::InterfaceMask;
use asyn_rs::registry::{claim_port, open_owner};
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime};
use asyn_rs::sync_io::SyncIOHandle;
use epics_libcom_rs::runtime::exit::call_at_exits;
use fact_budget::FACT_BUDGET;
use motor_rs::controller_port::ControllerParams;
use motor_rs::devices::register_controller_port;

const HELLO: &[u8] = b"HELLO\r";
const GOODBYE: &[u8] = b"BYE\r";

struct Session(SyncIOHandle);

impl Session {
    fn say(&self, what: &[u8]) {
        assert_eq!(self.0.write_octet(0, what).unwrap(), what.len());
    }
}

impl Drop for Session {
    fn drop(&mut self) {
        self.say(GOODBYE);
    }
}

impl ControllerParams for Session {
    const INTERFACE_MASK: InterfaceMask = InterfaceMask::NONE;
    const INTERRUPT_MASK: InterfaceMask = InterfaceMask::NONE;
}

#[test]
fn the_goodbye_arrives_when_the_ioc_ends() {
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
    let session = Session(session);
    session.say(HELLO);
    let (mut controller, _) = listener.accept().unwrap();
    controller.set_read_timeout(Some(FACT_BUDGET)).unwrap();
    register_controller_port(&open_owner(), "BYE:MOTOR", 1, session).unwrap();

    call_at_exits();

    let mut heard = Vec::new();
    controller.read_to_end(&mut heard).unwrap();
    assert_eq!(heard, [HELLO, GOODBYE].concat());
}
