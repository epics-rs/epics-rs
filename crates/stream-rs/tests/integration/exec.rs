//! `exec` runs its line through the IOC shell on the record's callback
//! thread (StreamEpics.cc:1505-1523), with neither the record nor the core
//! held; a line that fails ends the protocol as a fault.

use crate::redirect;

use epics_base_rs::runtime::task::test_block_on;
use epics_base_rs::server::database::PvDatabase;
use redirect::{get, ioc, process};

fn n(db: &PvDatabase, pv: &str) -> f64 {
    get(db, pv).to_f64().unwrap()
}

fn x(protocol: &str, bus: &str) -> String {
    format!(
        r#"
record(longin, "t") {{ }}
record(longout, "x") {{ field(DTYP, "stream") field(VAL, "3") field(OUT, "@redirect.proto {protocol} {bus}") }}
"#
    )
}

#[test]
fn a_line_runs_and_the_protocol_goes_on() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let db = ioc(&x("exec_only", "R")).await;
        assert_eq!(process(&db, "x").await, [""; 0]);
        assert_eq!(n(&db, "t"), 3.0);
        assert_eq!(n(&db, "x.SEVR"), 0.0);
    });
}

async fn between(bus: &str) {
    let db = ioc(&x("exec_between", bus)).await;
    assert_eq!(process(&db, "x").await, ["a", "7"]);
    assert_eq!(n(&db, "x.SEVR"), 0.0);
}

#[test]
fn the_line_is_done_before_the_next_command() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(between("R"));
}

#[test]
fn the_line_is_done_before_the_next_command_on_an_inline_bus() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(between("RI"));
}

#[test]
fn a_line_may_put_to_the_record_that_runs_it() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let db = ioc(&x("exec_own", "R")).await;
        assert_eq!(process(&db, "x").await, ["own"]);
        assert_eq!(n(&db, "x.SEVR"), 0.0);
    });
}

async fn fault(protocol: &str, line: &str) {
    let db = ioc(&x(protocol, "R")).await;
    let capture = stream_rs::error::capture_process_stderr();
    assert_eq!(process(&db, "x").await, [""; 0]);
    let out = String::from_utf8_lossy(&capture.take()).into_owned();
    assert!(
        out.contains(&format!("x: Shell command \"{line}\" failed\n")),
        "{out}"
    );
    assert_eq!(n(&db, "x.SEVR"), 3.0);
}

#[test]
fn an_unknown_command_is_a_fault() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(fault("exec_unknown", "nosuchcommand 1"));
}

#[test]
fn a_command_that_fails_is_a_fault() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(fault("exec_failing", "dbpf nosuchrecord 1"));
}

#[test]
fn ioc_init_waits_for_the_line_of_an_init_handler() {
    if redirect::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let db = ioc(&x("exec_init", "R")).await;
        assert_eq!(std::env::var("EXEC_INIT").as_deref(), Ok("3"));
        assert_eq!(process(&db, "x").await, ["after"]);
        assert_eq!(n(&db, "x.SEVR"), 0.0);
    });
}
