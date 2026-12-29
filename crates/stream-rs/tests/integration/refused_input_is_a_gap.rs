//! Input refused while no `in` accepts any is a gap: the piece of a line kept
//! from before it is not joined with what comes after it.

use std::time::Duration;

use std::sync::Arc;
use std::sync::mpsc::channel;

use asyn_rs::port::PortFlags;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::RequestOp;
use asyn_rs::user::AsynUser;
use epics_base_rs::runtime::task::test_block_on;
use epics_base_rs::server::ioc_app::{self, InitHookState};
use stream_rs::bus::StreamIoStatus::{StreamIoEnd, StreamIoSuccess, StreamIoTimeout};
use stream_rs::bus::{Client, ReadInput, StreamIoStatus};
use stream_rs::core::{ProtocolResult, StartMode};
use stream_rs::protocol;

use super::a_driver_callback_waits_for_no_record::{Ioc, event, ioc, ioc_on, octet, wait_until};
use super::a_loss_of_input_waits_its_turn::{held, too_much};
use super::a_reconnect_owes_an_init::silence_of;
use super::common::{self, Core, MOCK};

const RECORD: &str = r#"
record(longin, "REC") { field(DTYP, "stream") field(INP, "@p.proto p DEV 0")
    field(SCAN, "I/O Intr") }
"#;

/// The lines end as the port's own terminator says, the protocol names none.
const OF_PORT: &str = "the port's";

const WAITS: &str = "active command=event ";
const READS: &str = "active command=in ";

/// The run `REC` waits in has its event, then `text`.
fn takes(ioc: &Ioc, text: &'static str) {
    ioc.driver(move |port| {
        port.interrupts().notify(event(4));
        port.interrupts().notify(octet(text));
    });
}

/// `REC` keeps the piece `1` behind its line `7`. The `pieces` come while it
/// waits for its next event, `8` with that event.
async fn kept_then(terminator: &str, pieces: (usize, &'static str), go: impl AsyncFnOnce(&Ioc)) {
    let (times, text) = pieces;
    let refused = move |port: &PortHandle| {
        for _ in 0..times {
            port.interrupts().notify(octet(text));
        }
    };
    let around = ["7\n1", "8\n"];
    ended_by(terminator, around, |ioc| ioc.driver(refused), go).await;
}

async fn ended_by(
    terminator: &str,
    texts: [&'static str; 2],
    refuse: impl FnOnce(&Ioc),
    go: impl AsyncFnOnce(&Ioc),
) {
    ended_by_with(100000, terminator, texts, refuse, go).await;
}

async fn ended_by_with(
    read_timeout: u32,
    terminator: &str,
    [before, after]: [&'static str; 2],
    refuse: impl FnOnce(&Ioc),
    go: impl AsyncFnOnce(&Ioc),
) {
    let of_port = terminator == OF_PORT;
    let (ends, waits_on) = match of_port {
        true => ("OutTerminator = LF".into(), "event(4);"),
        false => (format!("Terminator = {terminator}"), ""),
    };
    let protocol =
        format!("{ends}; ReadTimeout = {read_timeout}; p {{ event(4); in \"%d\"; {waits_on} }}");
    let ioc = ioc(&protocol, RECORD, false, |port| {
        if of_port {
            let eos = b"\n".into();
            let set = RequestOp::SetInputEos { eos };
            port.submit_blocking(set, AsynUser::new(0)).unwrap();
        }
    })
    .await;
    let waits = || {
        wait_until("the event's wait", || {
            ioc.report("REC", WAITS) && !ioc.report("REC", "AcceptInput")
        })
    };
    waits();
    if of_port {
        // a line begun is kept from behind an `in` that has its line
        let (line, begun) = before.split_at(before.find('\n').unwrap() + 1);
        takes(&ioc, line);
        ioc.until("REC", "7").await;
        wait_until("the event behind the `in`", || ioc.report("REC", WAITS));
        piece(begun)(&ioc);
        ioc.driver(|port| port.interrupts().notify(event(4)));
    } else {
        takes(&ioc, before);
        ioc.until("REC", "7").await;
    }
    waits();
    refuse(&ioc);
    ioc.driver(|port| port.interrupts().notify(event(4)));
    wait_until("the read behind the event", || {
        ioc.get("REC") != "7" || ioc.report("REC", READS)
    });
    ioc.driver(move |port| port.interrupts().notify(octet(after)));
    go(&ioc).await;
}

/// The `8` ends a line whose start is lost: no value.
async fn ends_no_line(terminator: &str, pieces: (usize, &'static str)) {
    kept_then(terminator, pieces, async |ioc| {
        let ended = || ioc.get("REC") != "7" || ioc.get("REC.SEVR") != "0";
        wait_until("what the 8 does", || ended() || ioc.report("REC", READS));
        assert_eq!(ioc.get("REC"), "7", "the end of a cut line is read");
        if ioc.report("REC", READS) {
            ioc.driver(|port| {
                port.interrupts().notify(octet("9\n"));
            });
        } else {
            wait_until("the event's wait", || ioc.report("REC", WAITS));
            takes(ioc, "9\n");
        }
        ioc.until("REC", "9").await;
        ioc.until("REC.SEVR", "0").await;
    })
    .await;
}

#[test]
fn nothing_refused_joins_the_pieces() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(kept_then("LF", (0, ""), async |ioc| {
        ioc.until("REC", "18").await;
        ioc.until("REC.SEVR", "0").await;
    }));
}

#[test]
fn nothing_refused_joins_the_pieces_where_the_port_ends_lines() {
    reads(OF_PORT, ["7\n1", "8\n"], |_| {}, "18");
}

#[test]
fn a_few_bytes_refused() {
    if !crate::common::ran_in_own_process() {
        test_block_on(ends_no_line("LF", (2, "1")));
    }
}

#[test]
fn a_few_bytes_refused_where_the_port_ends_lines() {
    if !crate::common::ran_in_own_process() {
        test_block_on(ends_no_line(OF_PORT, (2, "1")));
    }
}

#[test]
fn more_refused_than_is_kept_for_a_hold() {
    if !crate::common::ran_in_own_process() {
        const PIECE: &str = match std::str::from_utf8(&[b'1'; 1 << 16]) {
            Ok(piece) => piece,
            Err(_) => unreachable!(),
        };
        test_block_on(ends_no_line("LF", (17, PIECE)));
    }
}

/// The line that was cut has ended in what was refused.
#[test]
fn a_line_behind_a_refused_terminator_is_whole() {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(kept_then("LF", (1, "1\n"), async |ioc| {
        wait_until("a value", || ioc.get("REC") != "7");
        assert_eq!(ioc.get("REC"), "8");
        ioc.until("REC.SEVR", "0").await;
    }));
}

fn piece(text: &'static str) -> impl FnOnce(&Ioc) {
    move |ioc| ioc.driver(move |port| port.interrupts().notify(octet(text)))
}

/// The value `after` gives with the event behind what was refused.
fn reads(
    terminator: &'static str,
    [before, after]: [&'static str; 2],
    refuse: impl FnOnce(&Ioc),
    value: &'static str,
) {
    if crate::common::ran_in_own_process() {
        return;
    }
    test_block_on(ended_by(terminator, [before, after], refuse, async |ioc| {
        wait_until("a value", || ioc.get("REC") != "7");
        assert_eq!(ioc.get("REC"), value);
        ioc.until("REC.SEVR", "0").await;
    }));
}

#[test]
fn a_line_behind_a_refused_terminator_of_the_port() {
    reads(OF_PORT, ["7\n1", "8\n"], piece("1\n"), "8");
}

#[test]
fn a_terminator_refused_in_part() {
    reads("CR LF", ["7\r\n1\r", "8\r\n"], piece("\n"), "8");
}

/// What a line begins with is never the end of one that was cut.
#[test]
fn a_line_begun_behind_a_refused_terminator() {
    reads("LF", ["7\n1", "8\n"], piece("1\n5\n2"), "28");
}

#[test]
fn a_line_begun_behind_a_refused_terminator_of_the_port() {
    reads(OF_PORT, ["7\n1", "8\n"], piece("0\n2"), "28");
}

/// The cut line ended in the silence, as nothing names its end.
#[test]
fn a_line_begun_behind_a_cut_one_and_silence() {
    if crate::common::ran_in_own_process() {
        return;
    }
    let refused = |ioc: &Ioc| {
        piece("2")(ioc);
        silence_of(Duration::from_millis(1100));
        piece("3")(ioc);
    };
    let value = async |ioc: &Ioc| ioc.until("REC", "3").await;
    test_block_on(ended_by_with(1000, OF_PORT, ["7\n1", ""], refused, value));
}

/// The whole line before it is an input of its own.
#[test]
fn a_line_kept_before_a_cut_one() {
    reads(OF_PORT, ["7\n3\n1", "8\n"], piece("0\n2"), "3");
}

/// A device that ends its lines with CR LF where the protocol names CR.
#[test]
fn a_terminator_that_is_a_byte_short() {
    reads("CR", ["7\r\n1", "8\r\n"], piece("1\r\n"), "8");
}

/// Nothing of a line was kept: what is refused is not missing from one.
#[test]
fn nothing_kept_before_the_refused_input() {
    reads("LF", ["7\n", "8\n"], piece("1"), "8");
}

/// Of what is lost in a hold the last piece tells where the cut line ends.
#[test]
fn lost_and_refused() {
    let lost = |ioc: &Ioc| held(ioc, |port| too_much(port, "1", "1\n"));
    reads("LF", ["7\n1", "8\n"], lost, "8");
}

#[test]
fn lost_and_refused_where_the_port_ends_lines() {
    let lost = |ioc: &Ioc| held(ioc, |port| too_much(port, "1", "1\n"));
    reads(OF_PORT, ["7\n1", "8\n"], lost, "8");
}

#[test]
fn nothing_kept_before_the_lost_input() {
    let lost = |ioc: &Ioc| held(ioc, |port| too_much(port, "1", "1"));
    reads("LF", ["7\n", "8\n"], lost, "8");
}

#[test]
fn a_frame_that_may_have_a_terminator() {
    reads("LF; MaxInput = 2", ["071", "34"], piece("2"), "34");
}

#[test]
fn a_frame_without_a_terminator() {
    reads("''; MaxInput = 2", ["071", "34"], piece("2"), "34");
}

/// Bytes behind the end of the frame that was cut begin the next one.
#[test]
fn a_frame_ends_inside_the_refused_piece() {
    reads("''; MaxInput = 2", ["071", "4"], piece("23"), "34");
}

#[test]
fn a_frame_ends_inside_the_next_piece() {
    reads("''; MaxInput = 3", ["0071", "3045"], piece("2"), "45");
}

#[test]
fn a_frame_ends_before_a_terminator() {
    reads("LF; MaxInput = 3", ["0071", "345\n"], piece("2"), "45");
}

/// What comes in a pause no record hears.
#[test]
fn a_pause_behind_the_refused_input() {
    let pause = |ioc: &Ioc| {
        piece("2")(ioc);
        assert_eq!(ioc_app::ioc_pause(), 0);
        piece("3\n")(ioc);
        assert_eq!(ioc_app::ioc_run(), 0);
        wait_until("the event's wait", || ioc.report("REC", WAITS));
    };
    reads("LF", ["7\n1", "8\n"], pause, "8");
}

/// The gate for input closes behind the hooks of the pause.
#[test]
fn refused_as_a_pause_begins() {
    if common::ran_in_own_process() {
        return;
    }
    test_block_on(async {
        let protocol = "Terminator = LF; ReplyTimeout = 100000; p { event(4); in \"%d\"; }";
        let flags = PortFlags {
            can_block: true,
            ..PortFlags::default()
        };
        let ioc = Arc::new(ioc_on(flags, protocol, RECORD, |_| {}).await);
        let waits = || wait_until("the event's wait", || ioc.report("REC", WAITS));
        waits();
        // it still hears the port
        ioc.db_put("REC", "SCAN", "Passive");
        wait_until("the run of the change", || {
            !ioc.report("REC", "AsyncMode") && ioc.report("REC", WAITS)
        });
        // its reads stay behind this one
        let (_go, wait) = channel();
        *ioc.go.lock().unwrap() = Some(wait);
        let port = ioc.port.clone();
        std::thread::spawn(move || port.write_int32_blocking(0, 0, 3));
        ioc.in_a_read();
        takes(&ioc, "7\n1");
        ioc.until("REC", "7").await;
        ioc.put("REC", "PROC", "1");
        waits();
        let paused = Arc::downgrade(&ioc);
        ioc_app::init_hook_register(Arc::new(move |state| {
            if state == InitHookState::AtIocPause {
                piece("2")(&paused.upgrade().unwrap());
            }
        }));
        assert_eq!(ioc_app::ioc_pause(), 0);
        piece("3\n")(&ioc);
        assert_eq!(ioc_app::ioc_run(), 0);
        takes(&ioc, "8\n");
        wait_until("the 8", || ioc.get("REC") != "7");
        assert_eq!(ioc.get("REC"), "8");
    });
}

type Pieces<'a> = &'a [(&'a str, StreamIoStatus)];

fn come(core: &Core, pieces: Pieces) {
    for (piece, status) in pieces {
        core.read_callback(*status, ReadInput::Bytes(piece.as_bytes()));
    }
}

/// A run reads `7` and has a piece left; `refused` comes before the next one's
/// event, `then` behind it, and that run reads `reads`.
fn between_two_runs(terminator: &str, left: Pieces, refused: Pieces, then: Pieces, reads: &str) {
    let ends = [ProtocolResult::Success; 2];
    two_runs(
        terminator,
        left,
        |core| come(core, refused),
        then,
        reads,
        &ends,
    );
}

fn two_runs(
    terminator: &str,
    left: Pieces,
    refuse: impl FnOnce(&Core),
    then: Pieces,
    reads: &str,
    ends: &[ProtocolResult],
) {
    if common::ran_in_own_process() {
        return;
    }
    common::setup();
    let dir = tempfile::tempdir().unwrap();
    protocol::set_path(Some(dir.path().to_str().unwrap()));
    MOCK.lock().events = true;
    MOCK.lock().async_read = true;
    let (settings, mode) = if terminator == OF_PORT {
        MOCK.lock().input_terminator = "\n";
        (String::new(), StartMode::StartAsync)
    } else {
        let settings = format!("Terminator = {terminator};");
        (settings, StartMode::StartNormal)
    };
    let protocol = format!("{settings} p {{ event(4); in '%*{{7|{reads}}}'; event(4); }}");
    std::fs::write(dir.path().join("p.proto"), protocol).unwrap();
    let (core, _) = common::load("p.proto", "p", "rec", &[]);
    assert!(core.attach_bus("P", 0, "").0);
    assert!(common::parse(&core, "p.proto", b"p"));
    let events = |pieces: Pieces| {
        core.event_callback(StreamIoSuccess);
        come(&core, pieces);
        core.event_callback(StreamIoSuccess);
    };
    core.start_protocol(StartMode::StartAsync);
    events(left);
    core.start_protocol(mode);
    refuse(&core);
    events(then);
    assert_eq!(*core.lock().hooks.ends.borrow(), ends);
}

/// The first run of a protocol with `Terminator = LF`.
const CUT: Pieces = &[("7\n1", StreamIoSuccess)];

/// A timeout that no `in` waits for brings nothing that could be missing.
#[test]
fn nothing_refused() {
    between_two_runs(
        "LF",
        CUT,
        &[("", StreamIoTimeout)],
        &[("8\n", StreamIoSuccess)],
        "18",
    );
}

#[test]
fn a_whole_line_refused_behind_the_cut_one() {
    between_two_runs(
        "LF",
        CUT,
        &[("2\n5", StreamIoEnd)],
        &[("8\n", StreamIoSuccess)],
        "8",
    );
}

#[test]
fn a_whole_line_kept_before_the_refused_input() {
    let left = &[("7\n1", StreamIoEnd)];
    between_two_runs("LF", left, &[("2", StreamIoSuccess)], &[], "1");
}

/// A pause has ended the `1`.
#[test]
fn a_line_ended_by_time_before_the_refused_input() {
    let left = &[("7\n1", StreamIoTimeout)];
    between_two_runs(OF_PORT, left, &[("5", StreamIoEnd)], &[], "1");
}

/// As ever, where only its terminator ends a line.
#[test]
fn a_line_cut_by_time_before_the_refused_input() {
    let left = &[("7\n1", StreamIoTimeout)];
    let refused = &[("5\n", StreamIoSuccess)];
    between_two_runs("LF", left, refused, &[("8\n", StreamIoSuccess)], "8");
}

/// The device has ended each itself, and sends no terminator.
#[test]
fn messages_with_an_end() {
    let left = &[("7", StreamIoEnd), ("1", StreamIoEnd), ("2", StreamIoEnd)];
    between_two_runs("LF", left, &[], &[], "1");
}

#[test]
fn a_message_with_an_end_before_the_refused_one() {
    let left = &[("7", StreamIoEnd), ("1", StreamIoEnd)];
    between_two_runs("LF", left, &[("2", StreamIoEnd)], &[], "1");
}

#[test]
fn a_line_begun_in_the_second_refused_piece() {
    let refused = &[("5", StreamIoSuccess), ("5\n2", StreamIoSuccess)];
    between_two_runs("LF", CUT, refused, &[("8\n", StreamIoSuccess)], "28");
}

/// Nothing tells the end of the cut message, as in C.
#[test]
fn without_a_terminator() {
    let left = &[
        ("7", StreamIoSuccess),
        ("", StreamIoTimeout),
        ("1", StreamIoSuccess),
    ];
    let then = &[("8", StreamIoSuccess), ("", StreamIoTimeout)];
    between_two_runs("''", left, &[("5", StreamIoSuccess)], then, "18");
}

/// A piece without bytes that only tells the end, the port's own terminator.
#[test]
fn the_end_alone_is_refused() {
    between_two_runs(
        "''; MaxInput = 9",
        &[("7", StreamIoEnd), ("1", StreamIoSuccess)],
        &[("2", StreamIoSuccess), ("", StreamIoEnd)],
        &[("8", StreamIoEnd)],
        "8",
    );
}

/// The end of the cut line comes while no run hears it.
#[test]
fn an_abort_behind_the_refused_input() {
    let refuse = |core: &Core| {
        come(core, &[("2", StreamIoSuccess)]);
        core.lock().finish_protocol(ProtocolResult::Abort);
        come(core, &[("3\n", StreamIoSuccess)]);
        core.start_protocol(StartMode::StartNormal);
    };
    let ends = [
        ProtocolResult::Success,
        ProtocolResult::Abort,
        ProtocolResult::Success,
    ];
    two_runs("LF", CUT, refuse, &[("8\n", StreamIoSuccess)], "8", &ends);
}
