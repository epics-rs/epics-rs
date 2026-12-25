//! The exit called on a thread a port waits for names the port and does not
//! wait for it.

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

    fn write_int32(&mut self, user: &mut AsynUser, _: i32) -> AsynResult<()> {
        let Some(pass) = self.0.may_leave_port(user) else {
            exit::exit(3)
        };
        self.0.leave_port(pass, || exit::exit(3));
        Ok(())
    }

    fn shutdown(&mut self) -> AsynResult<()> {
        exit::exit(3)
    }
}

const HERE: usize = 0;
const BESIDE: usize = 1;

fn ends_the_process(can_block: bool, by: fn(PortHandle)) {
    if own_process::is_child() {
        let flags = PortFlags {
            can_block,
            ..PortFlags::default()
        };
        let mask = InterfaceMask::INT32;
        let mut base = PortDriverBase::new("ENDS", 1, flags, mask, mask);
        base.create_param("HERE", ParamType::Int32).unwrap();
        base.create_param("BESIDE", ParamType::Int32).unwrap();
        base.run_off_port(&[BESIDE]);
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
    ends_the_process(true, drop);
}

#[test]
fn from_a_write() {
    ends_the_process(true, |port| {
        let _ = port.write_int32_blocking(HERE, 0, 1);
    });
}

#[test]
fn from_a_write_its_caller_runs() {
    ends_the_process(false, |port| {
        let _ = port.write_int32_blocking(HERE, 0, 1);
    });
}

#[test]
fn from_a_write_that_has_let_the_port_go() {
    ends_the_process(true, |port| {
        let _ = port.write_int32_blocking(BESIDE, 0, 1);
    });
}
