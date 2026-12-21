//! `simMotorCreate` does what C's `motorSimCreateController` and
//! `motorSimConfigAxis` do together, and prints only what they print.
//!
//! libtest captures `println!` inside the test process, so the command runs
//! in a child copy of this binary and the parent reads the child's stdout.

use std::sync::Arc;

use epics_base_rs::runtime::task::BlockingBridge;
use epics_base_rs::server::database::PvDatabase;
use epics_base_rs::server::iocsh::registry::{ArgValue, CommandContext};
use motor_rs::ioc::SimMotorHolder;

/// The child's entry: runs only as the child the parent starts.
#[test]
fn create_child() {
    if !own_process::is_child() {
        return;
    }
    let rt = tokio::runtime::Runtime::new().unwrap();
    let _rt = rt.enter();
    let ctx = CommandContext::new(Arc::new(PvDatabase::new()), BlockingBridge::capture());
    let args = [
        ArgValue::String("SIMCREATE".into()),
        ArgValue::Double(-100.0),
        ArgValue::Double(100.0),
        ArgValue::Missing,
        ArgValue::Missing,
    ];
    let cmd = SimMotorHolder::new().sim_motor_create_command();
    cmd.handler.call(&args, &ctx).unwrap();
}

/// motorSimCreateController prints nothing and motorSimConfigAxis prints
/// its `configuring` line (motorSimDriver.cpp:482-486, :502-503).
#[test]
fn creating_a_sim_motor_prints_the_config_axis_line() {
    let out = own_process::Child::new("sim_motor_create::create_child").output();
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(out.status.success(), "{stdout}");
    let lines: Vec<_> = stdout
        .lines()
        .map(|l| l.trim_start_matches("test sim_motor_create::create_child ... "))
        .filter(|l| l.contains("SIMCREATE"))
        .collect();
    assert_eq!(
        lines,
        ["motorSimDriver:motorSimConfigAxis: configuring controller SIMCREATE axis 0"]
    );
}
