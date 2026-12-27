//! A connection that no run of the record made owes the record one `@init`: it
//! runs before any other run starts, and what was to start instead follows at
//! its end.
//!
//! `F` has its event at once the first time only, so an `@init` with it lets
//! iocInit through, and after a reconnect it waits for [`go_on`].

use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::channel;

use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::{CallbackPriority, spawn_background, test_block_on};
use epics_base_rs::server::iocsh::register_command;
use epics_base_rs::server::iocsh::registry::*;

use super::a_bus_lock_has_one_owner::Debug;
use super::a_driver_callback_waits_for_no_record::{
    Ioc, event, ioc, octet, reconnect, suspended_at_a_link_put, wait_until,
};
use super::an_owed_cycle_comes_first::LowBand;

/// Records of protocol `p`; `N` counts the cycles of `REC`.
const IO_INTR: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(ai, "T") { }
record(ao, "TO") { }
"#;
const PASSIVE: &str = r#"
record(stringin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
const OUTPUT: &str = r#"
record(longout, "REC") { field(DTYP, "stream") field(OUT, "@p.proto p DEV 0")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
record(ai, "T") { }
"#;

const WAITS: &str = "@init { out \"F\"; event(4) 100000; }";

fn with_ioc(records: &str, protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    test_block_on(async {
        go(&ioc(&with_settings(protocol), records, true, |_| {}).await).await;
    });
}

fn with_settings(protocol: &str) -> String {
    format!("Terminator = LF; PollPeriod = 100000; {protocol}")
}

/// What the device has got.
fn wire(ioc: &Ioc) -> String {
    let writes = ioc.writes.lock().unwrap().concat();
    String::from_utf8(writes).unwrap().replace('\n', " ")
}

fn sent(ioc: &Ioc, what: &str) {
    let what = format!("{what} ");
    wait_until(&what, || {
        let now = wire(ioc);
        assert!(what.starts_with(&now), "sent {now}, not {what}");
        now == what
    });
}

fn piece(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| port.interrupts().notify(octet(text)));
}

/// The I/O Intr run is at its `in`.
fn polls(ioc: &Ioc) {
    wait_until("the poll", || ioc.report("REC", "AsyncMode"));
}

/// `what` in one hold of the record, whose run waits for the port no more.
fn held(ioc: &Ioc, what: impl FnOnce()) {
    wait_until("the answer to the output", || {
        !ioc.report("REC", "WritePending")
    });
    ioc.while_held("REC", what);
}

fn go_on(ioc: &Ioc) {
    ioc.driver(|port| port.interrupts().notify(event(4)));
}

fn asks(ioc: &Ioc, ops: impl IntoIterator<Item = RequestOp>) {
    for op in ops {
        ioc.port.submit_blocking(op, AsynUser::new(0)).unwrap();
    }
}

/// The device closes the idle connection, which the next output finds.
fn closes_idle(ioc: &Ioc) {
    asks(ioc, [RequestOp::Int32Write { value: 7 }]);
}

fn no_auto_connect(ioc: &Ioc) {
    asks(ioc, [RequestOp::SetAutoConnect { yes: false }]);
}

#[test]
fn a_run_that_only_reads() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        IO_INTR,
        "p { in \"%s\"; @init { out \"I\"; } }",
        async |ioc| {
            sent(ioc, "I");
            ioc.driver(reconnect);
            sent(ioc, "I I");
            piece(ioc, "5\n");
            ioc.until("REC", "5").await;
            ioc.until("N", "1").await;
            sent(ioc, "I I");
        },
    );
}

/// The run's output is sent once more, behind the `@init`.
#[test]
fn a_run_that_waits_for_its_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I S");
        ioc.driver(reconnect);
        sent(ioc, "I S I S");
        piece(ioc, "5\n");
        sent(ioc, "I S I S S");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// It keeps its wait, as in C.
#[test]
fn a_run_of_a_record_without_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(IO_INTR, "p { out \"S\"; in \"%s\"; }", async |ioc| {
        sent(ioc, "S");
        polls(ioc);
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.driver(reconnect);
        assert_eq!(debug.count("startProtocol(REC"), 0);
        piece(ioc, "5\n");
        sent(ioc, "S S");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

#[test]
fn a_run_that_has_read_its_first_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%(T)f\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I");
        piece(ioc, "3\n");
        ioc.until("T", "3").await;
        ioc.driver(reconnect);
        sent(ioc, "I");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
        sent(ioc, "I I");
    });
}

/// A run stopped at a link's put has read its input.
#[test]
fn a_run_stopped_at_a_link_put() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%(T.FLNK)s\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        let put = suspended_at_a_link_put(ioc);
        ioc.driver(reconnect);
        sent(ioc, "I");
        drop(put);
        ioc.until("T.FLNK", "TO").await;
        sent(ioc, "I");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
        sent(ioc, "I I");
    });
}

#[test]
fn a_loss_while_the_output_is_sent() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"LOST\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I LOST I LOST");
        assert_eq!(ioc.get("REC.SEVR"), "3");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("REC.SEVR", "0").await;
    });
}

/// Lines that came before the `@init` are read before it, those that come
/// during it are its own.
#[test]
fn lines_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        held(ioc, || {
            piece(ioc, "1\n2\n");
            ioc.driver(reconnect);
        });
        ioc.until("N", "2").await;
        ioc.until("REC", "2").await;
        sent(ioc, "F F");
        go_on(ioc);
        polls(ioc);
        piece(ioc, "4\n");
        ioc.until("REC", "4").await;
        ioc.until("N", "3").await;
    });
}

/// Its output would drop them, so they do not go ahead of the `@init`.
#[test]
fn lines_before_the_init_of_a_run_that_sends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "F S");
        polls(ioc);
        held(ioc, || {
            piece(ioc, "1\n2\n");
            ioc.driver(reconnect);
        });
        ioc.until("N", "1").await;
        sent(ioc, "F S F");
        go_on(ioc);
        sent(ioc, "F S F S");
    });
}

/// `SCAN` becomes I/O Intr while the `@init` has input left: at a terminator of
/// three bytes the port reads on.
#[test]
fn a_poll_behind_an_init_with_input_left() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"P1;;;2;;;\"; in \"%*d\"; event(4) 100000; }";
    with_ioc(PASSIVE, "p { in \"%s\"; }", async |ioc| {
        let protocol = with_settings(&format!(
            "InTerminator = \";;;\"; OutTerminator = \"\"; p {{ in \"%s\"; {init} }}"
        ));
        let reload = ioc.reload("REC", &protocol, "AcceptEvent");
        go_on(ioc);
        reload.output();
        ioc.driver(reconnect);
        wait_until("the event", || ioc.report("REC", "AcceptEvent"));
        ioc.db_put("REC", "SCAN", "I/O Intr");
        assert!(!ioc.report("REC", "AsyncMode"));
        go_on(ioc);
        polls(ioc);
    });
}

/// The reload's `@init` has the bus only for the new connection.
#[test]
fn a_reconnect_while_an_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"G\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        sent(ioc, "I");
        let (go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let port = ioc.port.clone();
        let reconnects = std::thread::spawn(move || port.write_int32_blocking(0, 0, 6));
        wait_until("the port busy", || ioc.go.lock().unwrap().is_none());
        let reload = ioc.reload("REC", &with_settings(protocol), "LockPending");
        drop(go);
        reconnects.join().unwrap().unwrap();
        reload.output();
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        sent(ioc, "I I G");
    });
}

#[test]
fn a_reconnect_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.driver(reconnect);
        sent(ioc, "F S F F");
        go_on(ioc);
        sent(ioc, "F S F F S");
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
    });
}

#[test]
fn two_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I S");
        held(ioc, || {
            ioc.driver(reconnect);
            ioc.driver(reconnect);
        });
        sent(ioc, "I S I S");
        piece(ioc, "5\n");
        sent(ioc, "I S I S S");
        ioc.until("N", "1").await;
    });
}

/// A record behind the `@init` of a connection that is lost shows it once, and
/// the next connection has its own.
#[test]
fn a_loss_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"P5\"; in \"%s\"; {WAITS} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.driver(reconnect);
        sent(ioc, "F F");
        ioc.put("REC", "PROC", "1");
        assert_eq!(ioc.get("REC.PACT"), "1");
        asks(ioc, [RequestOp::Disconnect]);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        asks(ioc, [RequestOp::Connect]);
        sent(ioc, "F F F");
        assert_eq!(ioc.get("N"), "1");
        ioc.put("REC", "PROC", "1");
        go_on(ioc);
        ioc.until("REC", "5").await;
        ioc.until("N", "2").await;
        ioc.until("REC.SEVR", "0").await;
        sent(ioc, "F F F P5");
    });
}

/// A scanned run ends first, and not as good: the `@init` behind it undoes what
/// it sent. That of a connection lost before the end keeps nothing waiting.
fn a_reconnect_during_a_scanned_run(lost: bool) {
    let protocol = "p { out \"G\"; event(4) 100000; out \"E\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        no_auto_connect(ioc);
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        if lost {
            asks(ioc, [RequestOp::Disconnect]);
        }
        sent(ioc, "I G");
        go_on(ioc);
        ioc.until("N", "1").await;
        if lost {
            assert_eq!(ioc.get("REC.SEVR"), "3");
            ioc.put("REC", "PROC", "1");
            ioc.until("N", "2").await;
            assert_eq!(debug.count("startMode=StartInit"), 0);
            asks(ioc, [RequestOp::Connect]);
            sent(ioc, "I G I");
        } else {
            assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
            sent(ioc, "I G E I");
            ioc.put("REC", "PROC", "1");
            sent(ioc, "I G E I G");
            go_on(ioc);
            ioc.until("N", "2").await;
            assert_eq!(ioc.get("REC.SEVR"), "0");
        }
    });
}

#[test]
fn a_reconnect_during_a_scanned_run_that_goes_on() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_reconnect_during_a_scanned_run(false);
}

#[test]
fn a_reconnect_and_a_loss_during_a_scanned_run() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_reconnect_during_a_scanned_run(true);
}

/// A new value put during an `@init` that ends in `init` is sent once, ahead
/// of an `@init` that reads into the record and behind any other.
fn a_new_value(init: &str, reply: &str, order: &str, value: &str) {
    let protocol = format!(
        "p {{ out \"S%d\"; {reply} @init {{ out \"F\"; event(4) 100000; out \"P7\"; {init} }} }}"
    );
    with_ioc(OUTPUT, &protocol, async |ioc| {
        sent(ioc, "F P7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        if order.starts_with("S9") {
            sent(ioc, "F P7 F S9 F");
            ioc.until("N", "1").await;
            let sevr = if reply.is_empty() { "0" } else { "3" };
            ioc.until("REC.SEVR", sevr).await;
        }
        go_on(ioc);
        sent(ioc, &format!("F P7 F {order}"));
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.until("REC", value).await;
        assert_eq!(wire(ioc), format!("F P7 F {order} "));
    });
}

#[test]
fn a_new_value_and_an_init_that_reads_it() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%d\";", "", "S9 F P7", "7");
}

#[test]
fn a_new_value_and_an_init_that_reads_its_field() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%(VAL)d\";", "", "S9 F P7", "7");
}

#[test]
fn a_new_value_whose_run_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%d\";", "in \"OK\";", "S9 F P7", "7");
}

#[test]
fn a_new_value_and_an_init_that_skips_its_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%*d\";", "", "P7 S9", "9");
}

#[test]
fn a_new_value_and_an_init_that_reads_another_record() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_value("in \"%(T)f\";", "", "P7 S9", "9");
}

/// A connection the `@init` itself makes owes nothing.
#[test]
fn an_init_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"I\"; disconnect; connect 1000; out \"J\"; }";
    with_ioc(
        IO_INTR,
        &format!("p {{ in \"%s\"; {init} }}"),
        async |ioc| {
            sent(ioc, "I J");
            ioc.driver(reconnect);
            sent(ioc, "I J I J");
            polls(ioc);
            piece(ioc, "5\n");
            ioc.until("REC", "5").await;
            sent(ioc, "I J I J");
        },
    );
}

/// A run that reconnects before the `@init` was run leaves it owed, and one
/// that leaves the port closed has nothing wait for it.
/// `autoConnect` answers its `disconnect`.
#[test]
fn an_init_that_disconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"I\"; disconnect; wait 200; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I J");
        ioc.driver(reconnect);
        sent(ioc, "I J I J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "I J I J");
    });
}

#[test]
fn a_run_that_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "connect 1000; out \"G\"; event(4) 100000; disconnect;";
    let closed = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &closed, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G");
        let open = format!("p {{ {run} connect 1000; out \"E\"; @init {{ out \"I\"; }} }}");
        ioc.reload("REC", &with_settings(&open), "").output();
        sent(ioc, "I G I G I");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G I G");
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I G I G I G E I");
    });
}

#[test]
fn an_init_that_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F");
        ioc.driver(reconnect);
        sent(ioc, "F F");
        shows_timeout(ioc, "1").await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("REC.SEVR", "0").await;
        ioc.until("N", "2").await;
        sent(ioc, "F F");
    });
}

/// streamReload and `PROC` = 2 run the `@init` the connection is owed.
#[test]
fn an_init_run_for_another_reason() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"G\"; event(4) 100000; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        ioc.reload("REC", &with_settings(protocol), "").output();
        sent(ioc, "I G I");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G I G");
        go_on(ioc);
        ioc.until("REC.PACT", "0").await;
        sent(ioc, "I G I G");
        let waits = format!("p {{ out \"G\"; {WAITS} }}");
        ioc.reload("REC", &with_settings(&waits), "").output();
        ioc.driver(reconnect);
        sent(ioc, "I G I G F F");
        ioc.db_put("N", "VAL", "0");
        ioc.put("REC", "PROC", "2");
        sent(ioc, "I G I G F F F");
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        sent(ioc, "I G I G F F F");
    });
}

/// SCAN set aside and back during the `@init`: the connection still owes it.
/// The reload ends the run that waits as well.
#[test]
fn a_reload_with_a_new_value_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S%d\"; {WAITS} }}");
    with_ioc(OUTPUT, &protocol, async |ioc| {
        sent(ioc, "F");
        ioc.driver(reconnect);
        sent(ioc, "F F");
        ioc.put("REC", "VAL", "7");
        assert_eq!(ioc.get("REC.PACT"), "1");
        let reload = ioc.reload("REC", &with_settings(&protocol), "");
        sent(ioc, "F F F");
        go_on(ioc);
        reload.output();
        ioc.until("REC.PACT", "0").await;
        ioc.put("REC", "VAL", "8");
        sent(ioc, "F F F S8");
    });
}

#[test]
fn an_init_stopped_by_a_scan_change() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.db_put("REC", "SCAN", "Passive");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        sent(ioc, "F S F F");
        go_on(ioc);
        sent(ioc, "F S F F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F F S F");
        // lost while the record is set aside: its process waits for nothing
        ioc.db_put("REC", "SCAN", "Passive");
        asks(ioc, [RequestOp::Disconnect]);
        ioc.until("REC.PACT", "0").await;
        ioc.db_put("N", "VAL", "0");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "3");
    });
}

#[test]
fn a_scan_change_back_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        ioc.db_put("REC", "SCAN", "Passive");
        // of the process that shows the end of the run
        sent(ioc, "F S F F");
        ioc.db_put("REC", "SCAN", "I/O Intr");
        go_on(ioc);
        sent(ioc, "F S F F S");
        piece(ioc, "x\n");
        ioc.until("REC", "x").await;
        sent(ioc, "F S F F S S");
    });
}

#[test]
fn a_device_that_comes_after_ioc_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = with_settings("p { out \"G\"; @init { out \"I\"; } }");
        let ioc = ioc(&protocol, PASSIVE, true, |port| {
            for op in [
                RequestOp::SetAutoConnect { yes: false },
                RequestOp::Disconnect,
            ] {
                port.submit_blocking(op, AsynUser::new(0)).unwrap();
            }
        })
        .await;
        assert_eq!(wire(&ioc), "");
        asks(&ioc, [RequestOp::Connect]);
        sent(&ioc, "I");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!(wire(&ioc), "I G ");
    });
}

/// The record's own value is there for the `@init` behind its run.
#[test]
fn an_init_that_sends_the_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; event(4) 100000; @init { out \"I%d\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I0 S9");
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I0 S9 I9");
    });
}

/// `REC` with `H`, whose run has the bus until [`release`].
fn with_h(protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    let records = format!(
        "{PASSIVE} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let holds = "h { out \"H\"; event(5) 100000; }";
    with_ioc(&records, &format!("{holds} {protocol}"), async |ioc| {
        no_auto_connect(ioc);
        go(ioc).await;
    });
}

fn beside_a_bus_owner(protocol: &str, go: impl AsyncFnOnce(&Ioc)) {
    with_h(protocol, async |ioc| {
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.driver(reconnect);
        wait_until("the @init", || ioc.report("REC", "LockPending"));
        go(ioc).await;
    });
}

fn release(ioc: &Ioc) {
    ioc.driver(|port| port.interrupts().notify(event(5)));
}

#[test]
fn a_loss_while_the_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    beside_a_bus_owner("p { out \"G\"; @init { out \"I\"; } }", async |ioc| {
        asks(ioc, [RequestOp::Disconnect]);
        wait_until("the loss", || !ioc.report("REC", "LockPending"));
        asks(ioc, [RequestOp::Connect]);
        release(ioc);
        sent(ioc, "I H I");
    });
}

/// The `@init` gave the bus back for its `exec` and waits for it once more:
/// the new device has got nothing of it.
#[test]
fn a_loss_while_a_begun_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"A\"; exec \"epicsEnvSet A 1\"; out \"B\"; }";
    with_h(&format!("p {{ out \"G\"; {init} }}"), async |ioc| {
        sent(ioc, "A B");
        let band = LowBand::all(1);
        ioc.driver(reconnect);
        wait_until("the exec", || ioc.report("REC", "active command=exec "));
        ioc.put("H", "PROC", "1");
        sent(ioc, "A B A H");
        drop(band);
        wait_until("the second wait", || ioc.report("REC", "LockPending"));
        held(ioc, || ioc.driver(reconnect));
        release(ioc);
        sent(ioc, "A B A H A B");
    });
}

/// A process behind the `@init` is told that the bus is busy, and the `@init`
/// is still owed.
#[test]
fn a_process_while_the_init_waits_for_the_bus() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { LockTimeout = 100; out \"G\"; @init { out \"I\"; } }";
    beside_a_bus_owner(protocol, async |ioc| {
        for cycle in ["1", "2"] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", cycle).await;
            ioc.until("REC.PACT", "0").await;
            assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "10"));
        }
        release(ioc);
        sent(ioc, "I H I");
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "3").await;
        assert_eq!(wire(ioc), "I H I G ");
    });
}

/// It waits its LockTimeout once, and its value is not sent ahead of the
/// `@init` when the bus is free soon after.
#[test]
fn a_process_whose_lock_timeout_ends_behind_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { LockTimeout = 300; out \"G\"; @init { out \"I\"; } }";
    beside_a_bus_owner(protocol, async |ioc| {
        let debug = Debug::on();
        stream_rs::error::set_stream_debug(2);
        ioc.put("REC", "PROC", "1");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "10"));
        assert_eq!(debug.count("lockRequest(300)"), 1);
        assert_eq!(debug.count("startMode=StartNormal"), 0);
        release(ioc);
        sent(ioc, "I H I");
    });
}

/// `autoConnect` answers the run's `disconnect` before the `@init` was run.
#[test]
fn a_run_that_disconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "out \"G\"; event(4) 100000; disconnect; wait 300; out \"E\";";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I G");
        ioc.driver(reconnect);
        go_on(ioc);
        sent(ioc, "I G E I");
    });
}

/// A connection lost before the record could be told of it owes nothing.
#[test]
fn a_connection_that_did_not_last() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { connect 1000; out \"G\"; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        held(ioc, || {
            ioc.driver(reconnect);
            ioc.driver(|port| {
                let user = AsynUser::new(0);
                port.submit_blocking(RequestOp::Disconnect, user).unwrap();
            });
        });
        for cycle in ["1", "2"] {
            ioc.put("REC", "PROC", "1");
            ioc.until("N", cycle).await;
        }
        assert_eq!(wire(ioc), "I G G ");
    });
}

/// The record hears of the loss and of the next connection at once.
#[test]
fn a_loss_and_a_reconnect_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    with_ioc(
        IO_INTR,
        &format!("p {{ in \"%s\"; {WAITS} }}"),
        async |ioc| {
            sent(ioc, "F");
            ioc.driver(reconnect);
            sent(ioc, "F F");
            held(ioc, || ioc.driver(reconnect));
            sent(ioc, "F F F");
        },
    );
}

/// The record hears of each only after the last: what it starts for the first
/// runs on the last connection already.
#[test]
fn two_reconnects_with_input_between() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F J");
        polls(ioc);
        held(ioc, || {
            for text in ["1\n", "2\n"] {
                ioc.driver(reconnect);
                piece(ioc, text);
            }
        });
        sent(ioc, "F J F");
        go_on(ioc);
        sent(ioc, "F J F J");
        polls(ioc);
    });
}

/// The record hears of the loss only with the new connection up: a process that
/// waits for the cut `@init` goes on waiting for the next.
#[test]
fn a_process_behind_a_loss_heard_late() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = format!("p {{ out \"S\"; in \"%s\"; {WAITS} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F S");
        // it still hears a piece that no read of its own has asked for
        ioc.db_put("REC", "SCAN", "Passive");
        sent(ioc, "F S S");
        shows_timeout(ioc, "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.driver(reconnect);
        sent(ioc, "F S S F");
        ioc.put("REC", "PROC", "1");
        held(ioc, || {
            ioc.driver(|port| {
                let ask = |op| port.submit_blocking(op, AsynUser::new(0)).unwrap();
                ask(RequestOp::Disconnect);
                port.interrupts().notify(octet("1\n"));
                ask(RequestOp::Connect);
            });
        });
        sent(ioc, "F S S F F");
        go_on(ioc);
        sent(ioc, "F S S F F S");
    });
}

/// The device drops the link for what the `@init` sends: it is not reset for
/// ever.
#[test]
fn an_init_that_resets_the_device() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"DROP\"; wait 300; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "DROP J DROP J");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "DROP J DROP J DROP DROP J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "DROP J DROP J DROP DROP J");
    });
}

/// Nor when the rest of that `@init` always fails.
#[test]
fn an_init_that_resets_the_device_and_fails() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let init = "@init { out \"DROP\"; wait 300; out \"F\"; event(4) 300; }";
    let protocol = format!("p {{ PollPeriod = 50; in \"%s\"; {init} }}");
    with_ioc(IO_INTR, &protocol, async |ioc| {
        sent(ioc, "DROP F DROP F");
        shows_timeout(ioc, "1").await;
        polls_for_seconds(ioc);
        assert_eq!(wire(ioc), "DROP F DROP F ");
        assert_eq!(ioc.get("N"), "1");
        ioc.driver(reconnect);
        sent(ioc, "DROP F DROP F DROP DROP F");
        shows_timeout(ioc, "2").await;
        polls_for_seconds(ioc);
        assert_eq!(wire(ioc), "DROP F DROP F DROP DROP F ");
        assert_eq!(ioc.get("N"), "2");
    });
}

/// 50 ms are between two polls.
fn polls_for_seconds(ioc: &Ioc) {
    polls(ioc);
    let polled = ioc.reads.load(Ordering::Relaxed);
    wait_until("the polls", || {
        ioc.reads.load(Ordering::Relaxed) >= polled + 60
    });
}

async fn shows_timeout(ioc: &Ioc, cycle: &str) {
    ioc.until("N", cycle).await;
    ioc.until("REC.STAT", "10").await;
    ioc.until("REC.SEVR", "3").await;
}

/// The `@init` after a cut one goes on when its connection is lost as well, and
/// a later connection has a whole one.
#[test]
fn two_losses_during_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 100000; out \"J\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        for wire in ["F J", "F J F", "F J F F"] {
            sent(ioc, wire);
            ioc.driver(reconnect);
        }
        go_on(ioc);
        sent(ioc, "F J F F J");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "F J F F J F");
        go_on(ioc);
        sent(ioc, "F J F F J F J");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// A new value ends it: the next connection has a whole one.
#[test]
fn a_new_value_after_two_losses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { event(4) 100000; out \"S%d\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%d\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "F P7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F F");
        asks(ioc, [RequestOp::Disconnect]);
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        ioc.until("REC.PACT", "1").await;
        asks(ioc, [RequestOp::Connect]);
        go_on(ioc);
        sent(ioc, "F P7 F F S9 F");
        ioc.until("N", "1").await;
        go_on(ioc);
        ioc.until("REC", "7").await;
        sent(ioc, "F P7 F F S9 F P7");
    });
}

/// It fails: the record shows it, and the next connection has its own.
#[test]
fn an_init_that_fails_after_two_losses() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%s\"; @init { out \"F\"; event(4) 1500; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        for wire in ["F", "F F", "F F F"] {
            sent(ioc, wire);
            ioc.driver(reconnect);
        }
        shows_timeout(ioc, "1").await;
        polls(ioc);
        sent(ioc, "F F F");
        ioc.driver(reconnect);
        sent(ioc, "F F F F");
        shows_timeout(ioc, "2").await;
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "F F F F");
    });
}

/// An I/O Intr record whose run sends first shows the failed `@init`, and then
/// its run goes on.
#[test]
fn an_init_that_fails_before_a_run_that_sends() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.driver(reconnect);
        sent(ioc, "F S F S");
        shows_timeout(ioc, "1").await;
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        sent(ioc, "F S F S S");
        piece(ioc, "6\n");
        ioc.until("REC", "6").await;
        ioc.until("N", "3").await;
        ioc.until("REC.SEVR", "0").await;
        sent(ioc, "F S F S S S");
    });
}

/// The process that shows the failed `@init` starts the run, nothing before it.
#[test]
fn a_process_that_shows_a_failed_init_late() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; in \"%s\"; @init { out \"F\"; event(4) 100; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "F S");
        ioc.db_put("REC", "PRIO", "HIGH");
        let (let_go, held) = channel::<()>();
        drop(spawn_background(CallbackPriority::High, async move {
            let _ = held.recv();
        }));
        ioc.driver(reconnect);
        sent(ioc, "F S F");
        let port_is_through = || asks(ioc, [RequestOp::SetAutoConnect { yes: true }]);
        port_is_through();
        wait_until("the end of @init", || !ioc.report("REC", "AcceptEvent"));
        for _ in 0..4 {
            port_is_through();
        }
        drop(let_go);
        shows_timeout(ioc, "1").await;
        sent(ioc, "F S F S");
        piece(ioc, "5\n");
        ioc.until("N", "2").await;
        sent(ioc, "F S F S S");
    });
}

fn ai(fields: &str) -> String {
    format!(
        r#"
record(ai, "REC") {{ field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    {fields} field(FLNK, "N") }}
record(calc, "N") {{ field(CALC, "VAL+1") }}
"#
    )
}

/// An I/O Intr run without a value leaves the one its `@init` read.
#[test]
fn a_run_without_a_value_behind_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { in \"%*d\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%f\"; } }";
    with_ioc(&ai("field(SCAN, \"I/O Intr\")"), protocol, async |ioc| {
        polls(ioc);
        assert_eq!(ioc.get("REC"), "7");
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        go_on(ioc);
        sent(ioc, "F P7 F P7");
        polls(ioc);
        piece(ioc, "5\n");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "7");
    });
}

/// A process converts, whatever the `@init` it waited for has read.
#[test]
fn a_process_without_a_value_behind_an_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S\"; \
                    @init { out \"F\"; event(4) 100000; out \"P7\"; in \"%f\"; } }";
    with_ioc(&ai(""), protocol, async |ioc| {
        sent(ioc, "F P7");
        ioc.until("REC", "7").await;
        ioc.driver(reconnect);
        sent(ioc, "F P7 F");
        ioc.put("REC", "PROC", "1");
        go_on(ioc);
        sent(ioc, "F P7 F P7 S");
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC"), "0");
    });
}

/// The `@init` behind a run that is over at once has the record too.
#[test]
fn an_init_behind_a_run_with_nothing_to_do() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { @init { out \"P%d\"; in \"%d\"; out \"F\"; event(4) 100000; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "P0 F");
        ioc.driver(reconnect);
        sent(ioc, "P0 F P0 F");
        ioc.db_put("REC", "VAL", "9");
        ioc.put("REC", "PROC", "1");
        sent(ioc, "P0 F P0 F P9 F");
        ioc.until("N", "1").await;
    });
}

/// As in C: the device would get its `@init` before every value otherwise.
#[test]
fn an_output_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "I");
        let mut wire = "I".to_string();
        for value in ["4", "5"] {
            closes_idle(ioc);
            ioc.put("REC", "VAL", value);
            wire += &format!(" S{value}");
            sent(ioc, &wire);
            ioc.until("REC.PACT", "0").await;
            assert_eq!(ioc.get("REC.SEVR"), "0");
        }
        ioc.put("REC", "VAL", "6");
        sent(ioc, "I S4 S5 S6");
        ioc.until("N", "3").await;
        ioc.driver(reconnect);
        sent(ioc, "I S4 S5 S6 I");
    });
}

/// The value stays the reply to its own output, not to the `@init`'s.
#[test]
fn an_output_with_a_reply_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"Q5\"; in \"%s\"; @init { out \"Q7\"; in \"%s\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        ioc.until("REC", "7").await;
        for (cycle, wire) in [("1", "Q7 Q5"), ("2", "Q7 Q5 Q5")] {
            closes_idle(ioc);
            ioc.put("REC", "PROC", "1");
            sent(ioc, wire);
            ioc.until("N", cycle).await;
            ioc.until("REC.PACT", "0").await;
            assert_eq!((&*ioc.get("REC"), &*ioc.get("REC.SEVR")), ("5", "0"));
        }
        ioc.driver(reconnect);
        sent(ioc, "Q7 Q5 Q5 Q7");
        ioc.until("REC", "7").await;
    });
}

/// `QEOF|` has the device close the connection, which the next output finds.
/// With `owed`, on a connection made by others before.
fn a_second_output_that_reconnects(owed: bool) {
    let run = "out \"QEOF|\"; event(4) 100000; out \"H\"; event(4) 100000; out \"E\";";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(PASSIVE, &protocol, async |ioc| {
        ioc.put("REC", "PROC", "1");
        sent(ioc, "I QEOF|");
        if owed {
            ioc.driver(reconnect);
        }
        go_on(ioc);
        sent(ioc, "I QEOF| H");
        wait_until("the event", || ioc.report("REC", "AcceptEvent"));
        go_on(ioc);
        ioc.until("N", "1").await;
        let (init, sevr) = if owed { (" I", "3") } else { ("", "0") };
        assert_eq!(ioc.get("REC.SEVR"), sevr);
        sent(ioc, &format!("I QEOF| H E{init}"));
        ioc.put("REC", "PROC", "1");
        sent(ioc, &format!("I QEOF| H E{init} QEOF|"));
    });
}

#[test]
fn the_second_output_of_a_run_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_second_output_that_reconnects(false);
}

#[test]
fn an_output_that_reconnects_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_second_output_that_reconnects(true);
}

/// The next connection is not the run's.
#[test]
fn an_output_that_does_not_reconnect() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        asks(ioc, [RequestOp::Int32Write { value: 8 }]);
        ioc.put("REC", "VAL", "4");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        sent(ioc, "I");
        asks(ioc, [RequestOp::Connect]);
        sent(ioc, "I I");
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I I S5");
    });
}

/// It goes on there, as in C.
#[test]
fn an_init_whose_output_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"S%d\"; @init { out \"QEOF|\"; out \"J\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "QEOF| J");
        ioc.driver(reconnect);
        sent(ioc, "QEOF| J QEOF| J");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "QEOF| J QEOF| J S4");
    });
}

/// The connection is none of `H`'s runs.
#[test]
fn an_output_of_another_record_that_reconnects() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        "{PASSIVE} record(longout, \"H\") {{ field(DTYP, \"stream\")
            field(OUT, \"@p.proto h DEV 0\") }}"
    );
    let protocol = "h { out \"S%d\"; } p { out \"G\"; @init { out \"I\"; } }";
    with_ioc(&records, protocol, async |ioc| {
        sent(ioc, "I");
        closes_idle(ioc);
        ioc.put("H", "VAL", "4");
        sent(ioc, "I S4 I");
    });
}

/// A value whose output waits for the bus as the connection comes up goes
/// behind an `@init` that could wipe it, one the `@init` reads over ahead.
/// `value` is what the device has at the end.
fn a_new_connection_before_the_first_output(reply: &str, init: &str, order: &str, value: &str) {
    let sends = format!("out \"Q%d\"; {reply}");
    a_new_connection_before_the_first_output_of(&sends, init, order, value);
}

fn a_new_connection_before_the_first_output_of(sends: &str, init: &str, order: &str, value: &str) {
    let records = format!(
        "{OUTPUT} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let protocol = format!(
        "h {{ out \"H\"; event(5) 100000; }}
         p {{ LockTimeout = 100000; {sends} @init {{ out \"Q7\"; {init} }} }}"
    );
    with_ioc(&records, &protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "Q7 H");
        ioc.put("REC", "VAL", "4");
        wait_until("the output", || ioc.report("REC", "LockPending"));
        ioc.driver(reconnect);
        release(ioc);
        sent(ioc, &format!("Q7 H {order}"));
        ioc.until("N", "1").await;
        ioc.until("REC", value).await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), format!("Q7 H {order} "));
    });
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("", "", "Q7 Q4", "4");
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value_with_a_reply() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("in \"%*d\";", "in \"%*d\";", "Q7 Q4", "4");
}

#[test]
fn a_new_connection_before_the_first_output_of_a_value_that_is_read_over() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("", "in \"%d\";", "Q4 Q7", "7");
}

#[test]
fn a_new_connection_before_the_first_output_with_a_reply_that_is_read_over() {
    if crate::common::ran_in_own_process() {
        return;
    }
    a_new_connection_before_the_first_output("in \"%*d\";", "in \"%d\";", "Q4 Q7", "7");
}

/// The shell commands `count` run so far, by a protocol's `exec`.
fn counted() -> impl Fn() -> usize {
    let runs = Arc::new(AtomicUsize::new(0));
    register_command(CommandDef::new("count", vec![], "count", {
        let runs = runs.clone();
        move |_: &[ArgValue], _: &CommandContext| {
            runs.fetch_add(1, Ordering::Relaxed);
            Ok(CommandOutcome::Continue)
        }
    }));
    move || runs.load(Ordering::Relaxed)
}

/// The run goes on behind the `@init` where it waited: a command before that
/// runs once.
#[test]
fn a_new_connection_before_the_first_output_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    a_new_connection_before_the_first_output_of("exec \"count\"; out \"Q%d\";", "", "Q7 Q4", "4");
    assert_eq!(count(), 1);
}

#[test]
fn a_new_connection_before_the_first_input_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; in \"%s\"; @init { out \"I\"; } }";
    with_h(protocol, async |ioc| {
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.put("REC", "PROC", "1");
        wait_until("the input", || ioc.report("REC", "active command=in "));
        ioc.driver(reconnect);
        release(ioc);
        sent(ioc, "I H I");
        ioc.until("N", "1").await;
        assert_eq!(count(), 1);
    });
}

#[test]
fn a_new_connection_before_the_first_event_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; event(5) 100000; @init { out \"I\"; } }";
    with_ioc(PASSIVE, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "PROC", "1");
        wait_until("the event", || ioc.report("REC", "AcceptEvent"));
        ioc.driver(reconnect);
        sent(ioc, "I I");
        wait_until("the event again", || ioc.report("REC", "AcceptEvent"));
        release(ioc);
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(count(), 1);
    });
}

#[test]
fn a_new_connection_before_an_io_intr_input_behind_an_exec() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let count = counted();
    let protocol = "p { exec \"count\"; in \"%s\"; @init { out \"I\"; } }";
    with_ioc(IO_INTR, protocol, async |ioc| {
        sent(ioc, "I");
        polls(ioc);
        ioc.driver(reconnect);
        sent(ioc, "I I");
        polls(ioc);
        assert_eq!(count(), 1);
        piece(ioc, "5\n");
        ioc.until("REC", "5").await;
        ioc.until("N", "1").await;
    });
}

/// A value sent on the old connection is not good, though the device answers on
/// the new one: the `@init` of that wipes it.
#[test]
fn a_new_connection_before_the_reply_to_a_value() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { out \"Q%(D)s%d|\"; in \"%*d\"; @init { out \"I\"; } }";
    let records = format!("{OUTPUT} record(stringin, \"D\") {{ field(VAL, \"AGAIN\") }}");
    with_ioc(&records, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "I QAGAIN4| I");
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        ioc.db_put("D", "VAL", "");
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I QAGAIN4| I Q5|");
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I QAGAIN4| I Q5| ");
    });
}

/// A run that has sent nothing goes behind the `@init` while it waits, too.
#[test]
fn a_new_connection_before_the_event_ahead_of_the_first_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let protocol = "p { event(4) 100000; out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(OUTPUT, protocol, async |ioc| {
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        ioc.driver(reconnect);
        sent(ioc, "I I");
        wait_until("the event", || ioc.report("REC", "active command=event "));
        go_on(ioc);
        ioc.until("N", "1").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I I S4 ");
    });
}

/// A run that has had an event does not start over.
#[test]
fn a_new_connection_between_an_event_and_the_first_output() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = format!(
        "{OUTPUT} record(stringin, \"H\") {{ field(DTYP, \"stream\")
            field(INP, \"@p.proto h DEV 0\") }}"
    );
    let protocol = "h { out \"H\"; event(1) 100000; }
         p { LockTimeout = 100000; event(4) 100000; out \"S%d\"; @init { out \"I\"; } }";
    with_ioc(&records, protocol, async |ioc| {
        no_auto_connect(ioc);
        ioc.put("H", "PROC", "1");
        sent(ioc, "I H");
        ioc.put("REC", "VAL", "4");
        wait_until("the event", || ioc.report("REC", "AcceptEvent"));
        go_on(ioc);
        wait_until("the output", || ioc.report("REC", "LockPending"));
        ioc.driver(reconnect);
        release(ioc);
        ioc.until("N", "1").await;
        assert_eq!((&*ioc.get("REC.SEVR"), &*ioc.get("REC.STAT")), ("3", "9"));
        sent(ioc, "I H S4 I");
    });
}

/// A connection of the record's own pays what a lost one of others left owed.
#[test]
fn a_run_that_connects_after_a_loss_before_the_init() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let run = "connect 1000; out \"S%d\"; event(4) 100000;";
    let protocol = format!("p {{ {run} @init {{ out \"I\"; }} }}");
    with_ioc(OUTPUT, &protocol, async |ioc| {
        no_auto_connect(ioc);
        sent(ioc, "I");
        ioc.put("REC", "VAL", "4");
        sent(ioc, "I S4");
        ioc.driver(reconnect);
        asks(ioc, [RequestOp::Disconnect]);
        go_on(ioc);
        ioc.until("N", "1").await;
        ioc.until("REC.PACT", "0").await;
        ioc.put("REC", "VAL", "5");
        sent(ioc, "I S4 I S5");
        wait_until("the event", || ioc.report("REC", "AcceptEvent"));
        go_on(ioc);
        ioc.until("N", "2").await;
        assert_eq!(ioc.get("REC.SEVR"), "0");
        assert_eq!(wire(ioc), "I S4 I S5 ");
    });
}

/// A pass that takes SCAN away and back has the next run started once, and no
/// other pass behind it.
#[test]
fn a_pass_that_changes_scan() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let records = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") field(FLNK, "OFF") }
record(stringout, "OFF") { field(VAL, "Passive") field(OUT, "REC.SCAN")
    field(SDIS, "N") field(FLNK, "ON") }
record(stringout, "ON") { field(VAL, "I/O Intr") field(OUT, "REC.SCAN")
    field(FLNK, "N") }
record(calc, "N") { field(CALC, "VAL+1") }
"#;
    with_ioc(records, "p { out \"S\"; in \"%d\"; }", async |ioc| {
        sent(ioc, "S");
        let debug = Debug::on();
        piece(ioc, "1\n");
        ioc.until("N", "1").await;
        wait_until("the restart", || ioc.report("REC", "active command=in "));
        piece(ioc, "2\n");
        ioc.until("REC", "2").await;
        let done = "processing record done";
        wait_until(done, || debug.count(done) > 1);
        assert_eq!(debug.count(done), 2);
        assert_eq!(ioc.get("N"), "1");
    });
}
