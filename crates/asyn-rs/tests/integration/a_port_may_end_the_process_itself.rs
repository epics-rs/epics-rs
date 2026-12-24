//! The exit called on a port's own thread names the port and does not wait
//! for it.

use std::thread;
use std::time::Instant;

use asyn_rs::error::AsynResult;
use asyn_rs::param::ParamType;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase, PortFlags};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::runtime::{RuntimeConfig, create_port_runtime_unclaimed};
use asyn_rs::user::AsynUser;
use epics_libcom_rs::runtime::exit::{self, CALL_LIMIT};

struct Ends(PortDriverBase);

impl PortDriver for Ends {
    fn base(&self) -> &PortDriverBase {
        &self.0
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.0
    }

    fn write_int32(&mut self, _: &mut AsynUser, _: i32) -> AsynResult<()> {
        exit::exit(3)
    }

    fn shutdown(&mut self) -> AsynResult<()> {
        exit::exit(3)
    }
}

fn ends_the_process(by: fn(PortHandle)) {
    if own_process::is_child() {
        let flags = PortFlags {
            can_block: true,
            ..PortFlags::default()
        };
        let mask = InterfaceMask::INT32;
        let mut base = PortDriverBase::new("ENDS", 1, flags, mask, mask);
        base.create_param("VAL", ParamType::Int32).unwrap();
        let (port, _) =
            create_port_runtime_unclaimed(Ends(base), RuntimeConfig::default()).unwrap();
        let handle = port.port_handle().clone();
        drop(port);
        by(handle);
        loop {
            thread::park();
        }
    }
    let begun = Instant::now();
    let output = own_process::Child::of_this_test().output();
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert_eq!(output.status.code(), Some(3), "{stderr}");
    assert!(
        stderr.contains("exit: port 'ENDS' has not ended, not waiting for it"),
        "{stderr}"
    );
    assert!(begun.elapsed() < CALL_LIMIT, "{stderr}");
}

#[test]
fn from_its_shutdown_once_nobody_has_it() {
    ends_the_process(drop);
}

#[test]
fn from_a_write() {
    ends_the_process(|port| {
        let _ = port.write_int32_blocking(0, 0, 1);
    });
}
